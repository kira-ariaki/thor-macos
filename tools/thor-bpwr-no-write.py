#!/usr/bin/env python3
"""T35 thor-bdisp=2 (round B2): proof that ThorBpwr.o makes only guarded device stores, maps only its five windows and holds no SPMI,
DSI, DPU or DISPCC address. Fails closed. Blocking step of gate5.

Facts used: ThorBpwr.cpp maps its windows only in mapWindow (ThorBpwr.h thor_bpwr_win_phys/bytes: TLMM 70/143/133 pages and the apps
RSC DRV 2 window read-write, the cmd-db read-only), and every device store goes through thor_bpwr_store, which calls thor_bpwr_guard
(ThorBpwr.h thor_bpwr_seq_take for TLMM, thor_bpwr_rsc_store_ok for the RSC) and stores only when it returns true.

Checks on the compiled object (llvm-objdump --macho -d -r):
  1. no SPMI arbiter immediate (0xc400000..0xc8fffff) and no MDSS/DSI/DPU/DISPCC immediate (0xae00000..0xaffffff) anywhere;
  2. _thor_bpwr_store: exactly one store to a non-stack base, a 32-bit `str wN, [xM, ...]`, after `bl _thor_bpwr_guard` and a
     conditional branch on its result that skips the store;
  3. outside _thor_bpwr_store and _thor_bpwr_guard no store, atomic or exclusive access has a base loaded from the window table
     (gWin) (dataflow over each function's control flow graph, as tools/thor-btm-no-write.py);
  4. exactly one IODeviceMemory::withRange call site, and the map options after it are within {0x101 rw, 0x1101 ro}; no other
     physical mapper; no msr/dc/ic/at/tlbi/sys;
Checks on the source:
  5. ThorBpwr.cpp: the only device assignment is thor_bpwr_store's; every st()/thor_bpwr_store() names THOR_BPWR_W_RSC or the
     opStore pass-through `w`; no physical address literal; no SPMI/PMIC/DSI/MDSS/DPU/DISPCC/regulator identifiers (only the word
     "rpmh" of QcomRpmh's API); no HID; mapWindow is the only withRange and maps read-only unless thor_bpwr_win_rw(w);
  6. ThorBpwr.h: the window table is exactly TLMM 70/143/133, RSC 0x17a20000 (0x10000), cmd-db 0x81c60000 (0x20000); read-write = the
     four before the cmd-db; ldob13 = 0x41700; the store list is exactly the 15 entries of docs/thor-bottom-display-plan.md B2 (written
     out below independently); thor_bpwr_vote_ok admits only (0x41700, 3000), (0x41704, 1), (0x41704, 0); TCS 2 only.
Prints PASS/FAIL per check and exits 1 on any FAIL.

  thor-bpwr-no-write.py --objdump llvm-objdump OBJECT SOURCE HEADER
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
def imm_hits(lo_hi_movz, movk_hi):
    return [(f, op, args) for f, ins in funcs.items() for _, op, args in ins
            if (op in ('mov', 'movz') and re.search(lo_hi_movz, args)) or (op == 'movk' and re.search(movk_hi, args))]
spmi = imm_hits(r', #0xc[4-8][0-9a-f]{5}\b', r', #0xc[4-8][0-9a-f], lsl #16\b')
mdss = imm_hits(r', #0xa[ef][0-9a-f]{5}\b', r', #0xa[ef][0-9a-f], lsl #16\b')
report(not spmi, f'1a no SPMI arbiter immediate ({len(spmi)}: {spmi[:4]})')
report(not mdss, f'1b no MDSS/DSI/DPU/DISPCC immediate ({len(mdss)}: {mdss[:4]})')

STORE = re.compile(r'^(str|strb|strh|stp|stur|sturb|sturh|stlr|stlrb|stlrh|stlur\w*|stxr|stlxr|stxp|stlxp|stnp|stgp|st1|st2|st3|st4|stadd\w*|'
                   r'stset\w*|stclr\w*|steor\w*|stsmax\w*|stsmin\w*|stumax\w*|stumin\w*|swp\w*|cas\w*|ldadd\w*|ldset\w*|ldclr\w*|ldeor\w*|'
                   r'ldsmax\w*|ldsmin\w*|ldumax\w*|ldumin\w*|ldxr\w*|ldaxr\w*|ldxp|ldaxp)$')
def base_of(args):
    m = re.search(r'\[(\w+)', args); return m.group(1) if m else None
def rel_at(addr): return relocs.get(addr, [])

# 2
sf = '_thor_bpwr_store'
ins = funcs.get(sf, [])
dev = [(i, ad, op, ar) for i, (ad, op, ar) in enumerate(ins) if STORE.match(op) and base_of(ar) not in ('sp', 'x29')]
call = [i for i, (ad, op, ar) in enumerate(ins) if op == 'bl' and ('_thor_bpwr_guard' in ar or any('_thor_bpwr_guard' in r for r in rel_at(ad)))]
ok2 = len(dev) == 1 and dev[0][2] == 'str' and re.match(r'w\d+, \[x\d+', dev[0][3]) is not None and len(call) == 1 and call[0] < dev[0][0]
br_ok = False
if ok2:
    for j in range(call[0] + 1, dev[0][0]):
        _, op, ar = ins[j]
        if op in ('tbz', 'tbnz', 'cbz', 'cbnz') and re.match(r'w0\b', ar):
            tgt = re.search(r'0x([0-9a-f]+)$', ar)
            if tgt and int(tgt.group(1), 16) > ins[dev[0][0]][0] or op in ('tbnz', 'cbnz'):
                br_ok = True
report(ok2 and br_ok, f'2 _thor_bpwr_store: one 32-bit device store {dev[:1]} after bl _thor_bpwr_guard (insn {call}) and a branch on w0')
for ad, op, ar in ins: print(f'      {ad:5x}: {op} {ar}')

# 3
gwin_syms = {r for rs in relocs.values() for r in rs if 'gWin' in r}
report(bool(gwin_syms), f'3a window table symbol(s) found: {sorted(gwin_syms)}')
def xr(r): return 'x' + r[1:] if r[:1] in 'wx' and r[1:].isdigit() else r
CALLS = ('bl', 'blr', 'blraa', 'blraaz', 'blrab', 'blrabz')
def transfer(state, ad, op, ar):
    gaddr, device = set(state[0]), set(state[1])
    if STORE.match(op) and not op.startswith(('ld', 'cas', 'swp')) or op in ('cmp', 'cmn', 'tst', 'ccmp', 'ccmn', 'cbz', 'cbnz', 'tbz', 'tbnz',
                                                                         'b', 'ret', 'retab', 'nop', 'pacibsp', 'autibsp', 'br', 'braa') \
            or op.startswith('b.') or not ar:
        return gaddr, device
    if op in CALLS:
        for n in range(19): gaddr.discard(f'x{n}'); device.discard(f'x{n}')
        return gaddr, device
    if op in ('movk', 'autda', 'autdb', 'xpacd', 'pacda', 'pacdb'): return gaddr, device
    ops = [x.strip() for x in re.split(r',(?![^\[]*\])', ar)]
    base = base_of(ar); bx = xr(base) if base else None
    dsts = [xr(ops[0])] + ([xr(ops[1])] if op in ('ldp', 'ldpsw') else [])
    srcs = {xr(x) for x in re.findall(r'\b[xw]\d+\b', ','.join(ops[1:] if op not in ('ldp', 'ldpsw') else ops[2:]))}
    is_load = op.startswith('ld')
    rs = rel_at(ad)
    new_g = new_d = False
    if any('gWin' in r for r in rs):
        if op in ('adrp', 'add'): new_g = True
        else: new_d = True
    elif is_load and (bx in gaddr or bx in device): new_d = True
    elif not is_load and srcs & gaddr and op in ('add', 'mov', 'sub', 'madd', 'orr'): new_g = True
    elif not is_load and srcs & (device | gaddr): new_d = True
    for d_ in dsts:
        gaddr.discard(d_); device.discard(d_)
        if new_g: gaddr.add(d_)
        if new_d: device.add(d_)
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
bad, table_stores, nonconv = [], set(), []
for f, fins in funcs.items():
    if f in (sf, '_thor_bpwr_guard') or not fins: continue
    IN = {0: (frozenset(), frozenset())}
    work = [0]
    idx = {a_: j for j, (a_, _, _) in enumerate(fins)}
    succ = [succs(fins, i, idx) for i in range(len(fins))]
    seen = 0
    while work and seen < 400000:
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
    if seen >= 400000: nonconv.append(f)
report(not nonconv, f'3b dataflow converged in every function {nonconv}')
bad = sorted(set(bad)); table_stores = sorted(table_stores)
print(f'      stores into the window table (mapWindow/unmapWindow filling gWin): {len(table_stores)} {table_stores[:8]}')
print(f'      stores through a device pointer outside store/guard: {bad}')
report(not bad, '3c no store, atomic or exclusive access through a window pointer (a value loaded from gWin) outside _thor_bpwr_store')

# 4
wr_sites = [(f, i) for f, fins in funcs.items() for i, (ad, op, ar) in enumerate(fins)
            if op == 'bl' and ('withRange' in ar or any('withRange' in r for r in rel_at(ad)))]
ok4 = len(wr_sites) == 1
detail = []
if ok4:
    f, i = wr_sites[0]
    fins = funcs[f]
    nxt = next((j for j in range(i + 1, min(i + 24, len(fins))) if fins[j][1].startswith('blr')), None)
    imm = {}
    for ad, op, ar in fins:
        m = re.match(r'(w\d+), #0x([0-9a-f]+)$', ar)
        if op in ('mov', 'movz') and m: imm.setdefault(m.group(1), set()).add(int(m.group(2), 16))
    w1 = None
    if nxt is not None:
        for ad, op, ar in fins[i + 1:nxt]:
            if re.match(r'[wx]1, ', ar):
                if op == 'csel':
                    a1, a2 = [x.strip() for x in ar.split(',')[1:3]]
                    s1, s2 = imm.get(a1), imm.get(a2)
                    w1 = (s1 | s2) if s1 and s2 and len(s1) == 1 and len(s2) == 1 else {('csel', ar)}
                elif op in ('mov', 'movz'):
                    m = re.search(r'#0x([0-9a-f]+)', ar); w1 = {int(m.group(1), 16)} if m else {('mov', ar)}
                else:
                    w1 = {(op, ar)}
    detail = [f, w1]
    ok4 = nxt is not None and w1 is not None and w1 <= {0x101, 0x1101} and len(w1) >= 1
others = sorted({r for rs in relocs.values() for r in rs if re.search(r'withPhysicalAddress|withAddressRange|IOMemoryDescriptor\w*with|'
                                                                       r'ml_io_map|IOMapPages|pmap_enter|ml_phys_write|ml_io_write', r)})
report(ok4 and not others, f'4a one IODeviceMemory::withRange site, its map options {detail} within {{0x101 rw, 0x1101 ro}}; other mappers {others}')
sysw = [(f, op, ar) for f, ins_ in funcs.items() for _, op, ar in ins_ if op in ('msr', 'dc', 'ic', 'at', 'tlbi', 'sys')]
report(not sysw, f'4b no msr/dc/ic/at/tlbi/sys in ThorBpwr.o ({sysw[:4]})')

# 5
srctext = open(a.src).read()
code = re.sub(r'//[^\n]*', '', srctext)
dev_assign = [l.strip() for l in code.splitlines() if re.search(r'reinterpret_cast<[^>]*\*>\([^)]*\)\s*(\[[^]]*\])?\s*[-+|&^]?=[^=]', l)]
report(dev_assign == ['*reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;'], f'5a the only device assignment is thor_bpwr_store\'s: {dev_assign}')
calls = re.findall(r'\b(?:st|thor_bpwr_store)\(\s*\w+\s*,\s*([A-Za-z_][\w]*)', code)
calls = [c for c in calls if c not in ('unsigned',)]
report(calls and all(c in ('THOR_BPWR_W_RSC', 'w') for c in calls) and code.count('st(step, w, off, value)') == 1,
       f'5b every st()/thor_bpwr_store() names THOR_BPWR_W_RSC or opStore\'s pass-through w: {sorted(set(calls))}')
m = re.search(r'bool mapWindow\(unsigned w\) \{(.*?)\n\}', srctext, re.S)
report(m is not None and 'IODeviceMemory::withRange(thor_bpwr_win_phys[w], thor_bpwr_win_bytes[w])' in m.group(1) and
       '(thor_bpwr_win_rw(w) ? 0 : kIOMapReadOnly)' in m.group(1) and code.count('IODeviceMemory::withRange') == 1,
       '5c the one withRange is mapWindow\'s, on thor_bpwr_win_phys/bytes[w], read-only unless thor_bpwr_win_rw(w)')
report(not re.search(r'0x0*c[4-8][0-9a-f]{5}\b', code, re.I), '5d no arbiter literal in ThorBpwr.cpp')
forbidden = [w for w in ('thor_fan_arb_phys', 'spmi', 'pmic', 'dsi', 'mdss', 'dpu', 'dispcc', 'intf', 'regulator', 'IODeviceMemory::withRange(0x',
                         'native_touch_publish', 'IOHID', 'sheng_buttons', 'ml_io_map', 'ml_phys_write') if w.lower() in code.lower()]
report(not forbidden, f'5e no SPMI/PMIC/DSI/MDSS/DPU/DISPCC/regulator identifiers, literal mappings or HID in ThorBpwr.cpp code: {forbidden}')
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', code)))
report(not lits, f'5f no physical address literal in ThorBpwr.cpp (windows come from ThorBpwr.h): {lits}')
report(code.count('thor_bpwr_guard(step, w, off, value)') == 1 and 'gMode != 2u' in code, '5g thor_bpwr_store calls the guard once; the guard requires mode 2')

# 6
hdr = open(a.hdr).read()
pins = re.search(r'#define THOR_BPWR_PIN_LIST ([0-9u, ]+)', hdr)
m = re.search(r'thor_bpwr_win_phys\[THOR_BPWR_NWIN\][^{]*\{(.*?)\};', hdr, re.S)
mb = re.search(r'thor_bpwr_win_bytes\[THOR_BPWR_NWIN\][^{]*\{(.*?)\};', hdr, re.S)
got = []
if m:
    for part in m.group(1).split(','):
        part = part.strip()
        if not part: continue
        mm = re.match(r'THOR_BPWR_PIN_PAGE\((\d+)u\)', part)
        got.append(0x0f100000 + int(mm.group(1)) * 0x1000 if mm else int(part.replace('ULL', ''), 16))
size = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]+)u', mb.group(1))] if mb else []
want = [(0x0f146000, 0x1000), (0x0f18f000, 0x1000), (0x0f185000, 0x1000), (0x17a20000, 0x10000), (0x81c60000, 0x20000)]
report(pins is not None and pins.group(1).replace(' ', '') == '70u,143u,133u' and list(zip(got, size)) == want and
       '#define THOR_BPWR_TLMM_BASE 0x0f100000ULL' in hdr, f'6a window table {[(hex(x), hex(y)) for x, y in zip(got, size)]}')
report(re.search(r'enum \{THOR_BPWR_W_T70, THOR_BPWR_W_T143, THOR_BPWR_W_T133, THOR_BPWR_W_RSC, THOR_BPWR_W_RW, THOR_BPWR_W_DB = THOR_BPWR_W_RW, '
                 r'THOR_BPWR_NWIN\};', hdr) is not None and 'static inline int thor_bpwr_win_rw(unsigned w) {return w < THOR_BPWR_W_RW;}' in hdr,
       '6b read-write windows are the three pins and the RSC; the cmd-db read-only')
report('#define THOR_BPWR_L13_ADDR 0x41700u' in hdr and '#define THOR_BPWR_L13_MV 3000u' in hdr and '#define THOR_BPWR_TCS 2u' in hdr and
       re.search(r'return \(cmd_address == THOR_BPWR_L13_ADDR \+ THOR_BPWR_VOLTAGE && cmd_value == THOR_BPWR_L13_MV\) \|\|\s*'
                 r'\(cmd_address == THOR_BPWR_L13_ADDR \+ THOR_BPWR_ENABLE && \(cmd_value == 1u \|\| cmd_value == 0u\)\);', hdr) is not None,
       '6c votes: ldob13 0x41700 only, 3000 mV, enable 1, enable 0; TCS 2')
LIST = [('TLMM', 'T133', 'IO', 'IO_LOW'), ('TLMM', 'T133', 'CTL', 'CTL_RESET'), ('TLMM', 'T70', 'IO', 'IO_HIGH'), ('TLMM', 'T70', 'CTL', 'CTL_RAIL'),
        ('RPMH', 'RSC', 'VOLTAGE', 'L13_MV'), ('RPMH', 'RSC', 'ENABLE', '1u'), ('TLMM', 'T143', 'IO', 'IO_HIGH'), ('TLMM', 'T143', 'CTL', 'CTL_RAIL'),
        ('TLMM', 'T133', 'IO', 'IO_HIGH'), ('TLMM', 'T133', 'IO', 'IO_LOW'), ('TLMM', 'T133', 'IO', 'IO_HIGH'),
        ('TLMM', 'T133', 'IO', 'IO_LOW'), ('RPMH', 'RSC', 'ENABLE', '0u'), ('TLMM', 'T143', 'IO', 'IO_LOW'), ('TLMM', 'T70', 'IO', 'IO_LOW')]
ms = re.search(r'thor_bpwr_seq\[THOR_BPWR_NSTEP\][^{]*\{(.*?)\n\};', hdr, re.S)
rows = re.findall(r'\{THOR_BPWR_K_(\w+), THOR_BPWR_W_(\w+), THOR_BPWR_(\w+), -?\d+, (?:THOR_BPWR_)?(\w+), \d+u\}', ms.group(1)) if ms else []
report(rows == LIST and '#define THOR_BPWR_NSTEP 15u' in hdr, f'6d the store list is exactly the 15 B2 entries ({len(rows)} parsed)')
consts = {'CTL_RAIL': '0x201u', 'CTL_RESET': '0x2c0u', 'IO_HIGH': '0x2u', 'IO_LOW': '0x0u', 'CTL': '0x0u', 'IO': '0x4u', 'VOLTAGE': '0x0u', 'ENABLE': '0x4u'}
report(all(re.search(rf'#define THOR_BPWR_{k} {v}\b', hdr) for k, v in consts.items()), '6e CTL 0x201 (70/143), 0x2c0 (133), IO 2/0, CTL +0, IO +4, VRM +0/+4')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
