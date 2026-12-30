#!/usr/bin/env python3
"""T29 thor-pad: proof that ThorPad.o makes only guarded device stores and no SPMI access. Fails closed. Blocking step of gate5.

Facts used: ThorPad.cpp maps its device windows only through mapWindow (ThorPad.h thor_pad_win_phys: TLMM 12/74/75/99, GCC 0x152000,
GCC 0x11e000, SE7 0x89c000; GCC 0x123000 read-only), and every device store goes through thor_pad_store, which calls thor_pad_guard
(ThorPad.h thor_pad_store_ok + thor_pad_tx_take) and stores only when it returns true.

Checks on the compiled object (llvm-objdump --macho -d -r):
  1. no SPMI arbiter immediate (spmi-gate.py's pattern) anywhere;
  2. _thor_pad_store: exactly one store to a non-stack base, a 32-bit `str wN, [xM, ...]`, preceded by `bl _thor_pad_guard` and a
     conditional branch on its result (tbz/tbnz w0 / cbz/cbnz w0) that skips the store;
  3. outside _thor_pad_store and _thor_pad_guard no store has a base loaded from the window table (gWin): stores into the table itself
     (mapWindow records map/va/phys) are object data; a base loaded from it is a device pointer and fails (register flow in each
     function over its control flow graph, union at joins, calls clear x0..x18);
  4. one IODeviceMemory::withRange call site, whose map options are kIOMapAnywhere|InhibitCache (0x101) or that | ReadOnly (0x1101);
     in source it is mapWindow's, on thor_pad_win_phys[w], read-only unless thor_pad_win_rw(w);
  5. source ThorPad.cpp: the only assignment through a device pointer is thor_pad_store's
     `*reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;`; every `st(`/`thor_pad_store(` names a THOR_PAD_W_* window;
     no 0xc4..0xc8 arbiter literal; no `thor_fan_arb_phys`, `spmi`, `pmic`, `remoteproc`, `adsp` identifiers in code; the only physical
     addresses are ThorPad.h's window table;
  6. ThorPad.h: the window table is exactly the seven pages of the report and the read-write ones are the first seven entries less HALT.
Prints PASS/FAIL per check and exits 1 on any FAIL.

  thor-pad-no-write.py --objdump llvm-objdump OBJECT SOURCE HEADER
"""
import argparse, re, subprocess, sys
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('obj'); p.add_argument('src'); p.add_argument('hdr')
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

dis = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', a.obj], capture_output=True, text=True)
if dis.returncode:
    raise SystemExit(f'objdump failed: {dis.stderr[-400:]}')
funcs, where, relocs, in_rel = {}, None, {}, False
INSN = re.compile(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$')
for line in dis.stdout.splitlines():
    if line.startswith('Relocation information'):
        in_rel = True; continue
    if in_rel:
        m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
        if m and m.group(4) != 'ADDEND':
            relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
        continue
    m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
    if m:
        where = m.group(1); funcs[where] = []; continue
    m = INSN.match(line)
    if m and where:
        funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
n_insn = sum(len(v) for v in funcs.values())
report(n_insn > 300 and len(relocs) > 20, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')

# 1
imms = [(f, op, args) for f, ins in funcs.items() for _, op, args in ins
        if (op in ('mov', 'movz') and re.search(r', #0xc[4-8][0-9a-f]{5}\b', args)) or (op == 'movk' and re.search(r', #0xc[4-8][0-9a-f], lsl #16\b', args))]
report(not imms, f'1 no SPMI arbiter immediate ({len(imms)}: {imms[:4]})')

STORE = re.compile(r'^(str|strb|strh|stp|stur|sturb|sturh|stlr|stlrb|stlrh|stxr|stlxr|stnp|st1|stadd|stset|stclr|swp|cas|ldadd|ldset|ldclr)\w*$')
def base_of(args):
    m = re.search(r'\[(\w+)', args); return m.group(1) if m else None
def rel_at(addr): return relocs.get(addr, [])

# 2
sf = '_thor_pad_store'
ins = funcs.get(sf, [])
dev = [(i, ad, op, ar) for i, (ad, op, ar) in enumerate(ins) if STORE.match(op) and base_of(ar) not in ('sp', 'x29')]
call = [i for i, (ad, op, ar) in enumerate(ins) if op == 'bl' and ('_thor_pad_guard' in ar or any('_thor_pad_guard' in r for r in rel_at(ad)))]
ok2 = len(dev) == 1 and dev[0][2] == 'str' and re.match(r'w\d+, \[x\d+', dev[0][3]) is not None and len(call) == 1 and call[0] < dev[0][0]
br_ok = False
if ok2:
    for j in range(call[0] + 1, dev[0][0]):
        _, op, ar = ins[j]
        if op in ('tbz', 'tbnz', 'cbz', 'cbnz') and re.match(r'w0\b', ar):
            tgt = re.search(r'0x([0-9a-f]+)$', ar)
            if tgt and int(tgt.group(1), 16) > ins[dev[0][0]][0] or op in ('tbnz', 'cbnz'):
                br_ok = True
report(ok2 and br_ok, f'2 _thor_pad_store: one 32-bit device store {dev[:1]} after bl _thor_pad_guard (insn {call}) and a branch on w0')
for ad, op, ar in ins: print(f'      {ad:5x}: {op} {ar}')

# 3: no store elsewhere through a pointer loaded from gWin. Two register classes, tracked in straight-line order per function:
#    gaddr  = the address of the window table (adrp/add relocated to gWin, or add/mov of a gaddr): stores through it are the table's own
#             words (mapWindow, inlined into padThread, records map/va/phys there) and are object data;
#    device = a value loaded from the table (ldr/ldp from a gaddr base, or an ldr relocated to gWin directly), and anything computed from
#             a device register (add/mov/orr...). A store whose base is a device register fails.
# Forward may-analysis over each function's control flow graph (union at joins, to a fixpoint); a register is cleared when redefined by
# anything else; a call clears x0..x18.
gwin_syms = {r for rs in relocs.values() for r in rs if 'gWin' in r}
report(bool(gwin_syms), f'3a window table symbol(s) found: {sorted(gwin_syms)}')
def xr(r): return 'x' + r[1:] if r[:1] in 'wx' and r[1:].isdigit() else r
CALLS = ('bl', 'blr', 'blraa', 'blraaz', 'blrab', 'blrabz')
def transfer(state, ad, op, ar):
    """Return the new (gaddr, device) state after one instruction; stores are handled by the caller."""
    gaddr, device = set(state[0]), set(state[1])
    if STORE.match(op) or op in ('cmp', 'cmn', 'tst', 'ccmp', 'ccmn', 'cbz', 'cbnz', 'tbz', 'tbnz', 'b', 'ret', 'retab', 'nop', 'pacibsp',
                                 'autibsp', 'br', 'braa') or op.startswith('b.') or not ar:
        if STORE.match(op) and '!' in ar or (STORE.match(op) and re.search(r'\], #', ar)):
            pass   # pre/post-index writeback keeps the base's class
        return gaddr, device
    if op in CALLS:
        for n in range(19): gaddr.discard(f'x{n}'); device.discard(f'x{n}')
        return gaddr, device
    if op in ('movk', 'autda', 'autdb', 'xpacd', 'pacda', 'pacdb'): return gaddr, device   # in place: class kept
    ops = [x.strip() for x in re.split(r',(?![^\[]*\])', ar)]
    base = base_of(ar); bx = xr(base) if base else None
    dsts = [xr(ops[0])] + ([xr(ops[1])] if op in ('ldp', 'ldpsw') else [])
    srcs = {xr(x) for x in re.findall(r'\b[xw]\d+\b', ','.join(ops[1:] if op not in ('ldp', 'ldpsw') else ops[2:]))}
    is_load = op.startswith('ld')
    rs = rel_at(ad)
    new_g = new_d = False
    if any('gWin' in r for r in rs):
        if op in ('adrp', 'add'): new_g = True
        else: new_d = True                                   # ldr x, [xN, gWin@PAGEOFF]: a table word
    elif is_load and (bx in gaddr or bx in device): new_d = True
    elif not is_load and srcs & gaddr and op in ('add', 'mov', 'sub'): new_g = True
    elif not is_load and srcs & (device | gaddr): new_d = True   # anything else computed from them: treat as a device value
    for d_ in dsts:
        gaddr.discard(d_); device.discard(d_)
        if new_g: gaddr.add(d_)
        if new_d: device.add(d_)
    if is_load and ('!' in ar or re.search(r'\], #', ar)) and bx:   # writeback: base keeps its class
        pass
    return gaddr, device
def succs(fins, i, idx):
    ad, op, ar = fins[i]
    tgt = re.search(r'0x([0-9a-f]+)$', ar or '')
    t = int(tgt.group(1), 16) if tgt else None
    out = []
    if op in ('ret', 'retab', 'br', 'braa', 'braaz'): return out
    if op == 'b':
        return [idx[t]] if t in idx else []
    if (op.startswith('b.') or op in ('cbz', 'cbnz', 'tbz', 'tbnz')) and t in idx: out.append(idx[t])
    if i + 1 < len(fins): out.append(i + 1)
    return out
bad, table_stores = [], set()
for f, fins in funcs.items():
    if f in (sf, '_thor_pad_guard') or not fins: continue
    IN = {0: (frozenset(), frozenset())}
    work = [0]
    idx = {a_: j for j, (a_, _, _) in enumerate(fins)}
    succ = [succs(fins, i, idx) for i in range(len(fins))]
    seen = 0
    while work and seen < 200000:
        seen += 1
        i = work.pop()
        st = IN[i]
        ad, op, ar = fins[i]
        if STORE.match(op):
            b = base_of(ar); bx = xr(b) if b else None
            if bx in st[1]: bad.append((f, hex(ad), op, ar))
            elif bx in st[0]: table_stores.add((f, hex(ad)))
        g, d = transfer(st, ad, op, ar)
        for j in succ[i]:
            old = IN.get(j)
            nw = (frozenset(g) | (old[0] if old else frozenset()), frozenset(d) | (old[1] if old else frozenset()))
            if old != nw:
                IN[j] = nw; work.append(j)
    report(seen < 200000, f'3 dataflow converged in {f} ({seen} steps)') if seen >= 200000 else None
bad = sorted(set(bad)); table_stores = sorted(table_stores)
print(f'      stores into the window table (object data, mapWindow): {len(table_stores)} {table_stores[:6]}')
print(f'      stores through a device pointer outside store/guard: {bad}')
report(not bad, '3b no store through a window pointer (a value loaded from gWin) outside _thor_pad_store')

# 4: IODeviceMemory::withRange: one call site; the map call after it (a blraa within 16 instructions) takes options in w1 from a csel of
#    two registers set to 0x101 (kIOMapAnywhere | kIOMapInhibitCache) and 0x1101 (| kIOMapReadOnly), or one of those immediates.
wr_sites = [(f, i) for f, fins in funcs.items() for i, (ad, op, ar) in enumerate(fins)
            if op == 'bl' and ('withRange' in ar or any('withRange' in r for r in rel_at(ad)))]
ok4 = len(wr_sites) == 1
detail = []
if ok4:
    f, i = wr_sites[0]
    fins = funcs[f]
    nxt = next((j for j in range(i + 1, min(i + 17, len(fins))) if fins[j][1].startswith('blraa')), None)
    imm = {}
    for ad, op, ar in fins[:i + 1]:
        m = re.match(r'(w\d+), #0x([0-9a-f]+)$', ar)
        if op == 'mov' and m: imm[m.group(1)] = int(m.group(2), 16)
    w1 = None
    if nxt is not None:
        for ad, op, ar in fins[i + 1:nxt]:
            if ar.startswith('w1, '):
                if op == 'csel':
                    a1, a2 = [x.strip() for x in ar.split(',')[1:3]]
                    w1 = {imm.get(a1), imm.get(a2)}
                elif op == 'mov':
                    m = re.search(r'#0x([0-9a-f]+)', ar); w1 = {int(m.group(1), 16)} if m else None
    detail = [f, w1]
    ok4 = nxt is not None and w1 is not None and w1 <= {0x101, 0x1101} and len(w1) >= 1
report(ok4, f'4 one IODeviceMemory::withRange site, its map options {detail} within {{0x101 rw, 0x1101 ro}}')
m = re.search(r'bool mapWindow\(unsigned w\) \{(.*?)\n\}', open(a.src).read(), re.S)
report(m is not None and 'thor_pad_win_phys[w]' in m.group(1) and '(thor_pad_win_rw(w) ? 0 : kIOMapReadOnly)' in m.group(1) and
       open(a.src).read().count('IODeviceMemory::withRange') == 1, '4b source: the one withRange is mapWindow\'s, on thor_pad_win_phys[w], read-only unless thor_pad_win_rw(w)')

# 5: source.
src = open(a.src).read()
code = re.sub(r'//[^\n]*', '', src)
dev_assign = [l.strip() for l in code.splitlines() if re.search(r'reinterpret_cast<volatile uint32_t \*>\([^)]*\)\s*=[^=]', l)]
report(dev_assign == ['*reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;'], f'5a the only device assignment is thor_pad_store\'s: {dev_assign}')
calls = re.findall(r'\b(?:st|thor_pad_store)\(\s*([A-Za-z_][\w]*)', code)
calls = [c for c in calls if c not in ('unsigned',)]
report(calls and all(c.startswith('THOR_PAD_W_') or c == 'w' for c in calls), f'5b every st()/thor_pad_store() names a THOR_PAD_W_ window: {sorted(set(calls))}')
report(not re.search(r'0x0*c[4-8][0-9a-f]{5}\b', code, re.I), '5c no arbiter literal in ThorPad.cpp')
forbidden = [w for w in ('thor_fan_arb_phys', 'spmi', 'pmic', 'remoteproc', 'adsp', 'rpmh', 'IODeviceMemory::withRange(0x') if w.lower() in code.lower()]
report(not forbidden, f'5d no SPMI/PMIC/ADSP/RPMh identifiers or literal mappings in ThorPad.cpp code: {forbidden}')
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', code)))
report(not lits, f'5e no physical address literal in ThorPad.cpp (windows come from ThorPad.h): {lits}')

# 6: header window table.
hdr = open(a.hdr).read()
m = re.search(r'thor_pad_win_phys\[THOR_PAD_NWIN\] = \{(.*?)\};', hdr, re.S)
want = ['0x0f10c000', '0x0f14a000', '0x0f14b000', '0x0f163000', '0x00152000', '0x0011e000', '0x0089c000', '0x00123000']
got = []
if m:
    for part in m.group(1).split(','):
        part = part.strip()
        if not part: continue
        mm = re.match(r'THOR_PAD_TLMM_BASE \+ (\d+)u \* 0x1000u', part)
        got.append(f'{0x0f100000 + int(mm.group(1)) * 0x1000:#010x}' if mm else part.replace('ULL', '').lower())
report(got == want, f'6a window table {got}')
report('THOR_PAD_W_HALT = THOR_PAD_W_RW' in hdr and re.search(r'return w < THOR_PAD_W_RW;', hdr) is not None,
       '6b read-write windows are the seven before HALT; HALT (0x123000) read-only')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
