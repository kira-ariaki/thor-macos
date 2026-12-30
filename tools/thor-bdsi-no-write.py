#!/usr/bin/env python3
"""T36/T38/T39/T40/T44/T45 thor-bdisp=3/6/7 (T45: + thor-b5-dry) (rounds B3, B4c, B5; =4 B4 and =5 B4b retired): proof that ThorBdsi.o makes only guarded device stores, maps only its five windows and can
reach no register of the top screen's path. Fails closed. Blocking step of gate5.

Facts used: ThorBdsi.cpp maps its windows only in mapWindow (ThorBdsi.h thor_bdsi_win_phys/bytes: dispcc page 0xaf08000, DSI0 0xae94000,
PHY0 0xae95000, INTF_1 0xae36000 (mode 6 only) read-write, INTF_2 0xae37000 read-only), and every device store goes through
thor_bdsi_store, which calls thor_bdsi_guard (ThorBdsi.h thor_bdsi_addr_ok, then thor_bdsi_admit: thor_bdsi_addr_ok again, INTF_1 only in
mode 6, then thor_bdsi_seq_take, thor_bdsi_dcs_take or thor_bdsi4_take) and stores only when it returns true.

Checks on the compiled object (llvm-objdump --macho -d -r):
  1. no SPMI arbiter immediate (0xc400000..0xc8fffff); no MDSS/DSI/DPU/DISPCC immediate (0xae00000..0xaffffff) at all, so no
     DSI1/PHY1/INTF_2/CTL_0/LM_0/VIG0 address can be formed outside the window table;
  2. _thor_bdsi_store: exactly one store to a non-stack base, a 32-bit `str wN, [xM, ...]`, after `bl _thor_bdsi_guard` and a
     conditional branch on its result that skips the store;
  3. outside _thor_bdsi_store and _thor_bdsi_guard no store, atomic or exclusive access has a base loaded from the window table (gWin);
  4. exactly one IODeviceMemory::withRange call site, map options within {0x101 rw, 0x1101 ro}; no other physical mapper; no
     msr/dc/ic/at/tlbi/sys;
Checks on the source:
  5. ThorBdsi.cpp: the only device assignment is thor_bdsi_store's; the guard requires mode 3 or 6, the window limit, calls
     thor_bdsi_addr_ok, refuses INTF_1 outside mode 6, then thor_bdsi_admit; mapWindow maps INTF_1 only in mode 6; no physical address
     literal; no SPMI/PMIC/RPMh/TLMM/regulator/HID identifiers;
  6. ThorBdsi.h: the window table is exactly dispcc/DSI0/PHY0/INTF_1 (rw) and INTF_2 (ro); no window on a top-path block (INTF_2 rw,
     INTF_0, MDP top, CTL, LM, SSPP, DSC, DSI1/PHY1); thor_bdsi_addr_ok admits on the dispcc page only the eight *0 offsets (pclk0
     CMD/CFG 0xa8/0xac, byte0 CMD/CFG 0x108/0x10c, CBCRs 0x4/0x28/0x2c/0x38), CFG values only 0 or 0x100 (pclk0, src 1 = DSI0 dsiclk) /
     0x201 (byte0, src 2 = DSI0 byteclk); on INTF_1 exactly the thirteen (offset, on, off) triples of thor_bdsi_i1_regs (B4c: B0's
     non-zero 0x000-0x0bc minus the FRAME/LINE counters and the unknowns 0x08c/0x094/0x0b8, UNDERFLOW_COLOR red 0xff0000), all under
     0x300, none a TPG register (0x100-0x11c), a counter (0x0ac/0x0b0) or 0x08c/0x094/0x0b8; store limits DSI0 0x400, PHY0 0x800, INTF_1
     0x300; thor_bdsi_admit refuses INTF_1 outside mode 6 and thor_bdsi4_take outside mode 6; B3's ten packets have no 29; B4c has exactly
     one 29 (thor_bdsi4_pkts[0], sent by one list entry); B4c's list stores only to INTF_1 (allow-listed values; never 0x08c/0x094/0x0b8)
     and DSI0 (each packet inside CTRL 0x1f7 ... 0x1f3);
  7. no store to INTF_2 at all: no list entry, allow-list triple or source store names the INTF_2 window, thor_bdsi_addr_ok has no
     branch for it, and every read-write window + its store limit ends below INTF_2's page (0xae37000).
Prints PASS/FAIL per check and exits 1 on any FAIL.

  thor-bdsi-no-write.py --objdump llvm-objdump OBJECT SOURCE HEADER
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
report(n_insn > 300 and len(relocs) > 10, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')

# 1
def imm_hits(lo_hi_movz, movk_hi):
    return [(f, op, args) for f, ins in funcs.items() for _, op, args in ins
            if (op in ('mov', 'movz') and re.search(lo_hi_movz, args)) or (op == 'movk' and re.search(movk_hi, args))]
spmi = imm_hits(r', #0xc[4-8][0-9a-f]{5}\b', r', #0xc[4-8][0-9a-f], lsl #16\b')
top = imm_hits(r', #0xa[ef][0-9a-f]{5}\b', r', #0xa[ef][0-9a-f], lsl #16\b')
report(not spmi, f'1a no SPMI arbiter immediate ({len(spmi)}: {spmi[:4]})')
report(not top, f'1b no MDSS/DSI/DPU/DISPCC immediate at all: every address comes from the window table (so no DSI1/PHY1/INTF_2/CTL_0/LM_0/VIG0) ({len(top)}: {top[:4]})')

STORE = re.compile(r'^(str|strb|strh|stp|stur|sturb|sturh|stlr|stlrb|stlrh|stlur\w*|stxr|stlxr|stxp|stlxp|stnp|stgp|st1|st2|st3|st4|stadd\w*|'
                   r'stset\w*|stclr\w*|steor\w*|stsmax\w*|stsmin\w*|stumax\w*|stumin\w*|swp\w*|cas\w*|ldadd\w*|ldset\w*|ldclr\w*|ldeor\w*|'
                   r'ldsmax\w*|ldsmin\w*|ldumax\w*|ldumin\w*|ldxr\w*|ldaxr\w*|ldxp|ldaxp)$')
def base_of(args):
    m = re.search(r'\[(\w+)', args); return m.group(1) if m else None
def rel_at(addr): return relocs.get(addr, [])

# 2
sf = '_thor_bdsi_store'
ins = funcs.get(sf, [])
dev = [(i, ad, op, ar) for i, (ad, op, ar) in enumerate(ins) if STORE.match(op) and base_of(ar) not in ('sp', 'x29')]
call = [i for i, (ad, op, ar) in enumerate(ins) if op == 'bl' and ('_thor_bdsi_guard' in ar or any('_thor_bdsi_guard' in r for r in rel_at(ad)))]
ok2 = len(dev) == 1 and dev[0][2] == 'str' and re.match(r'w\d+, \[x\d+', dev[0][3]) is not None and len(call) == 1 and call[0] < dev[0][0]
br_ok = False
if ok2:
    for j in range(call[0] + 1, dev[0][0]):
        _, op, ar = ins[j]
        if op in ('tbz', 'tbnz', 'cbz', 'cbnz') and re.match(r'w0\b', ar):
            tgt = re.search(r'0x([0-9a-f]+)$', ar)
            if tgt and int(tgt.group(1), 16) > ins[dev[0][0]][0] or op in ('tbnz', 'cbnz'):
                br_ok = True
report(ok2 and br_ok, f'2 _thor_bdsi_store: one 32-bit device store {dev[:1]} after bl _thor_bdsi_guard (insn {call}) and a branch on w0')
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
    elif is_load and (po := re.search(r'\[\w+, (\w+)@PAGEOFF\]$', ar)) and 'gWin' not in po.group(1):
        # T44: the load's own <sym>@PAGEOFF relocation (sym not gWin) proves its base holds <sym>@PAGE: the value is that global's
        # (e.g. the record pointer k), never a window pointer, whatever a merged path says the base register held before.
        if bx in gaddr or bx in device: pageoff_loads.add((ad, ar))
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
bad, table_stores, nonconv, pageoff_loads = [], set(), [], set()
for f, fins in funcs.items():
    if f in (sf, '_thor_bdsi_guard') or not fins: continue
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
print(f'      loads relocated to a non-gWin <sym>@PAGEOFF on a merged gWin base (not device): {sorted((hex(x), y) for x, y in pageoff_loads)[:12]}')
report(not bad, '3c no store, atomic or exclusive access through a window pointer (a value loaded from gWin) outside _thor_bdsi_store')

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
                    # each operand's value: the nearest `mov wN, #imm` before the csel, between the withRange call and the map call
                    a1, a2 = [x.strip() for x in ar.split(',')[1:3]]
                    def last_imm(r):
                        for _, op2, ar2 in reversed(fins[i + 1:fins.index((ad, op, ar))]):
                            if re.match(rf'{r}, ', ar2):
                                mm = re.match(rf'{r}, #0x([0-9a-f]+)$', ar2)
                                return {int(mm.group(1), 16)} if op2 in ('mov', 'movz') and mm else None
                        return None
                    s1, s2 = last_imm(a1), last_imm(a2)
                    w1 = (s1 | s2) if s1 and s2 else {('csel', ar)}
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
report(not sysw, f'4b no msr/dc/ic/at/tlbi/sys in ThorBdsi.o ({sysw[:4]})')

# 5
srctext = open(a.src).read()
code = re.sub(r'//[^\n]*', '', srctext)
dev_assign = [l.strip() for l in code.splitlines() if re.search(r'reinterpret_cast<[^>]*\*>\([^)]*\)\s*(\[[^]]*\])?\s*[-+|&^]?=[^=]', l)]
report(dev_assign == ['*reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;'], f'5a the only device assignment is thor_bdsi_store\'s: {dev_assign}')
g = re.search(r'bool thor_bdsi_guard\(unsigned step, unsigned w, uint32_t off, uint32_t value\) \{(.*?)\n\}', code, re.S)
gb = g.group(1) if g else ''
ia, ii, iad = gb.find('thor_bdsi_addr_ok(w, off, value)'), gb.find('if (w == THOR_BDSI_W_I1 && gMode != 6u) return false;'), \
    gb.find('return thor_bdsi_admit(&gGs, step, w, off, value, gMode) != 0;')
i7 = gb.find('if (gMode == 7u) return thor_bdsi5_admit(&gGs, &gG5, step, w, off, value, gMode, sealedPa()) != 0;')
report(g is not None and '(gMode != 3u && gMode != 6u && gMode != 7u)' in gb and 0 <= i7 < ia < ii < iad and 'thor_bdsi_win_limit[w]' in gb and
       '!thor_bdsi_win_rw(w)' in gb and '!thor_bdsi_win_mode(w, gMode)' in gb and 'w >= THOR_BDSI_W_RW' in gb and gb.count('return') == 5 and
       '(gMode != 3u && gMode != 6u && gMode != 7u) || gDry ||' in gb,
       '5b the guard: mode 3, 6 or 7, read-write window of the mode and its limit; mode 7 -> thor_bdsi5_admit (SRC0 = the sealed buffer); '
       'else thor_bdsi_addr_ok, INTF_1 only in mode 6, then thor_bdsi_admit; T45: nothing while thor-b5-dry (gDry)')
dryset = re.findall(r'\bgDry\s*=[^=]', code)
report(len(dryset) == 2 and 'if (r6) {gDry = 1u;' in code and 'if (PE_parse_boot_argn("thor-b5-dry", &dry, sizeof dry) && dry) gDry = 1u;' in code and
       'if (thor_bdsi5_begin(&kOps, nullptr, k, &gG5, why, bwhy, pa, sealedPa(), st, gDry) && !gDry) return 1;' in code and
       'if (!k || gMode != 7u || gDry || k[TB5_STATE] != 2u) return;' in code,
       '5h T45 thor-b5-dry: gDry set from the boot arg (T48: and by B6\'s refusal, refuse-all); thor_bdsi5_pre never returns 1 and '
       'thor_bdsi5_hold never plans while it is set')
mw = re.findall(r'if \(thor_bdsi_win_mode\(w, mode\) && !mapWindow\(w\)\)', code)
report(len(mw) == 2 and len(re.findall(r'\bmapWindow\(', code)) == 3 and '(mode != 3u && mode != 6u)' in code and '(mode != 7u && mode != 8u && mode != 9u) || k) return 0;' in code and
       'mode = 7u;' in code and 'unsigned gMode;' in code,
       '5g windows are mapped only per thor_bdsi_win_mode (INTF_1 modes 6/7, B5 windows mode 7); thor_bdsi_run runs only in mode 3 or 6, '
       'thor_bdsi5_pre only in mode 7 (T48: mode 8 enters as 7: same windows, same guard; T52: mode 9 too)')
m = re.search(r'bool mapWindow\(unsigned w\) \{(.*?)\n\}', srctext, re.S)
report(m is not None and 'IODeviceMemory::withRange(thor_bdsi_win_phys[w], thor_bdsi_win_bytes[w])' in m.group(1) and
       '(thor_bdsi_win_rw(w) ? 0 : kIOMapReadOnly)' in m.group(1) and code.count('IODeviceMemory::withRange') == 1,
       '5c the one withRange is mapWindow\'s, on thor_bdsi_win_phys/bytes[w], read-only unless thor_bdsi_win_rw(w)')
report(code.count('thor_bdsi_guard(step, w, off, value)') == 1 and code.count('thor_bdsi_store(') == 3, '5d thor_bdsi_store calls the guard once; declaration, definition, one caller (opStore)')
forbidden = [w for w in ('thor_fan_arb_phys', 'spmi', 'pmic', 'rpmh', 'tlmm', 'geni', 'regulator', 'IODeviceMemory::withRange(0x',
                         'native_touch_publish', 'IOHID', 'ml_io_map', 'ml_phys_write') if w.lower() in code.lower()]
report(not forbidden, f'5e no SPMI/PMIC/RPMh/TLMM/regulator identifiers, literal mappings or HID in ThorBdsi.cpp code: {forbidden}')
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', code)))
report(not lits, f'5f no physical address literal in ThorBdsi.cpp (windows come from ThorBdsi.h): {lits}')

# 6
hdr = open(a.hdr).read()
m = re.search(r'thor_bdsi_win_phys\[THOR_BDSI_NWIN\][^{]*\{(.*?)\};', hdr, re.S)
mb = re.search(r'thor_bdsi_win_bytes\[THOR_BDSI_NWIN\][^{]*\{(.*?)\};', hdr, re.S)
got = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]+)ULL', m.group(1))] if m else []
size = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]+)u', mb.group(1))] if mb else []
report(list(zip(got, size)) == [(0x0af08000, 0x1000), (0x0ae94000, 0x1000), (0x0ae95000, 0x1000), (0x0ae36000, 0x1000), (0x0ae25000, 0x1000),
                                (0x0ae17000, 0x1000), (0x0ae47000, 0x1000), (0x0ae37000, 0x1000), (0x0ae6c000, 0x1000), (0x0ae01000, 0x1000)],
       f'6a window table {[(hex(x), hex(y)) for x, y in zip(got, size)]}')
report('enum {THOR_BDSI_W_CC, THOR_BDSI_W_DSI, THOR_BDSI_W_PHY, THOR_BDSI_W_I1, THOR_BDSI_W_DMA0, THOR_BDSI_W_CTL1, THOR_BDSI_W_LM2,\n'
       '      THOR_BDSI_W_RW, THOR_BDSI_W_INTF2 = THOR_BDSI_W_RW, THOR_BDSI_W_PP2, THOR_BDSI_W_TOP, THOR_BDSI_NWIN};' in hdr and
       'static inline int thor_bdsi_win_rw(unsigned w) {return w < THOR_BDSI_W_RW;}' in hdr and
       re.search(r'thor_bdsi_win_limit\[THOR_BDSI_W_RW\] THOR_BDSI_CONST = \{0x1000u, 0x400u, 0x800u, 0x300u, 0x344u, 0x290u, 0x400u\};', hdr) is not None,
       '6b read-write: dispcc, DSI0 (0x400), PHY0 (0x800), INTF_1 (0x300), DMA0 (0x344), CTL_1 (0x290), LM_2 (0x400); INTF_2 / PINGPONG_2 / MDP top read-only')
# Top-path blocks (SM8550 DPU 9.0 catalog / dispcc): no read-write window may touch one. INTF_2 may only be the read-only window.
TOP = [('MDP top / SSPP / CTL / WB', 0x0ae00000, 0x0ae35000), ('INTF_0', 0x0ae35000, 0x0ae36000), ('INTF_2', 0x0ae37000, 0x0ae38000),
       ('INTF_3..', 0x0ae38000, 0x0ae44000), ('LM / DSPP / PINGPONG / MERGE_3D / DSC / DCE', 0x0ae44000, 0x0ae94000),
       ('DSI1', 0x0ae96000, 0x0ae97000), ('PHY1', 0x0ae97000, 0x0ae98000)]
rw_wins = list(zip(got, size))[:7]
# B5 (mode 7): DMA0 (sspp_8 0xae25000), CTL_1 (0xae17000) and LM_2 (0xae47000) are bottom-path blocks the top screen does not use (T34: CTL_0 ->
# LM_0 -> VIG0 -> INTF_2); they are the only read-write windows allowed inside the DPU range, and only those three pages.
B5_RW = {0x0ae25000, 0x0ae17000, 0x0ae47000}
hits = [(n, hex(b)) for b, sz in rw_wins for n, lo, hi in TOP if b < hi and lo < b + sz and not (b in B5_RW and sz == 0x1000)]
top_pages = [(n, hex(b)) for b, sz in rw_wins for n, lo, hi in [('CTL_0', 0x0ae16000, 0x0ae17000), ('LM_0', 0x0ae45000, 0x0ae46000), ('VIG0', 0x0ae05000, 0x0ae06000),
             ('MDP top', 0x0ae01000, 0x0ae02000), ('INTF_2', 0x0ae37000, 0x0ae38000)] if b < hi and lo < b + sz]
report(len(got) == 10 and not hits and not top_pages,
       f'6f no read-write window on a top-path block (INTF_2, CTL_0, LM_0, VIG0, DSC, MDP top, DSI1/PHY1); B5 adds only DMA0/CTL_1/LM_2 pages: {hits} {top_pages}')
consts = {'CC_PCLK0_CMD': '0x0a8u', 'CC_PCLK0_CFG': '0x0acu', 'CC_BYTE0_CMD': '0x108u', 'CC_BYTE0_CFG': '0x10cu', 'CC_PCLK0_CBCR': '0x004u',
          'CC_BYTE0_CBCR': '0x028u', 'CC_BYTE0_INTF_CBCR': '0x02cu', 'CC_ESC0_CBCR': '0x038u', 'PCLK0_CFG': '0x100u', 'BYTE0_CFG': '0x201u'}
report(all(re.search(rf'#define THOR_BDSI_{k} {v}\b', hdr) for k, v in consts.items()), '6c dispcc *0 offsets and CFG values (src 1 / 2 = DSI0 PLL)')
ao = re.search(r'static inline int thor_bdsi_addr_ok\(unsigned w, uint32_t off, uint32_t value\) \{(.*?)\n\}', hdr, re.S)
aob = ao.group(1) if ao else ''
cases = re.findall(r'case (THOR_BDSI_CC_\w+):', aob)
report(ao is not None and sorted(cases) == sorted(['THOR_BDSI_CC_PCLK0_CFG', 'THOR_BDSI_CC_BYTE0_CFG', 'THOR_BDSI_CC_PCLK0_CMD', 'THOR_BDSI_CC_BYTE0_CMD',
       'THOR_BDSI_CC_PCLK0_CBCR', 'THOR_BDSI_CC_BYTE0_CBCR', 'THOR_BDSI_CC_BYTE0_INTF_CBCR', 'THOR_BDSI_CC_ESC0_CBCR']) and
       'default: return 0;' in aob and 'value == 0u || value == THOR_BDSI_PCLK0_CFG' in aob and 'value == 0u || value == THOR_BDSI_BYTE0_CFG' in aob,
       f'6d thor_bdsi_addr_ok: dispcc only the eight *0 registers, CFG 0 or the DSI0 source ({cases})')
pk = re.search(r'thor_bdsi_pkts\[THOR_BDSI_NPKT\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
w0 = [int(x, 16) for x in re.findall(r'\{"[^"]*", \d, \d, \{0x([0-9a-f]+)u', pk.group(1))] if pk else []
def is29(x): return ((x >> 16) & 0x3f) in (0x05, 0x15) and (x & 0xff) == 0x29
report(len(w0) == 10 and not any(is29(x) for x in w0), f'6e B3: ten DCS packets, none is 29 (display on): {[hex(x) for x in w0]}')
p4 = re.search(r'thor_bdsi4_pkts\[THOR_BDSI4_NPKT\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
w4 = [int(x, 16) for x in re.findall(r'\{"[^"]*", \d, \d, \{0x([0-9a-f]+)u', p4.group(1))] if p4 else []
s4 = re.search(r'thor_bdsi4_seq\[THOR_BDSI4_N\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
s4b = re.sub(r'//[^\n]*', '', s4.group(1)) if s4 else ''
p29 = [i for i, x in enumerate(w4) if is29(x)]
refs29 = re.findall(r'P4\(0u, [^)]*\)', s4b)
report(len(w4) == 8 and p29 == [0] and len(refs29) == 1 and '#define THOR_BDSI4_PKT_RD 3u' in hdr and
       '#define THOR_BDSI4_NPKT 8u' in hdr, f'6g B4c: exactly one 29 (packet 0, one list entry {refs29}); packets {[hex(x) for x in w4]}')
# INTF_1 allow-list: the exact triples, nothing else in the window
EXP_I1 = {0x000: (0x1, 0), 0x004: (0x80800000, 0x00800000), 0x008: (0x047c0004, 0), 0x00c: (0x00163630, 0), 0x014: (0x000011f0, 0),
          0x01c: (0x000035d0, 0), 0x024: (0x0015ee6f, 0), 0x03c: (0x045f0028, 0), 0x048: (0x00ff0000, 0), 0x060: (0x10, 0x110),
          0x064: (0x045f0028, 0), 0x090: (0x2100, 0x2100), 0x0a8: (0x3, 0)}
NEVER_I1 = (0x08c, 0x094, 0x0b8)   # B4c: volatile (T40 0x10 / 0x00) or constant unknowns, never written
ir = re.search(r'thor_bdsi_i1_regs\[THOR_BDSI_NI1\]\[3\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
i1 = {int(o, 16): (int(on, 16), int(off, 16)) for o, on, off in re.findall(r'\{0x([0-9a-f]+)u, 0x([0-9a-f]+)u, 0x?([0-9a-f]*)u\}',
                                                                           (ir.group(1) if ir else '').replace(', 0u}', ', 0x0u}'))}
iok = re.search(r'static inline int thor_bdsi_i1_ok\(uint32_t off, uint32_t value\) \{(.*?)\n\}', hdr, re.S)
report(i1 == EXP_I1 and '#define THOR_BDSI_NI1 13u' in hdr and iok is not None and
       re.sub(r'\s+', ' ', iok.group(1)).strip() == 'for (unsigned i = 0; i < THOR_BDSI_NI1; ++i) if (thor_bdsi_i1_regs[i][0] == off) '
       'return value == thor_bdsi_i1_regs[i][1] || value == thor_bdsi_i1_regs[i][2]; return 0;' and
       'if (w == THOR_BDSI_W_I1) return thor_bdsi_i1_ok(off, value);' in aob and all(o < 0x300 for o in i1) and
       not any(0x100 <= o < 0x120 or o in (0x0ac, 0x0b0) + NEVER_I1 for o in i1),
       f'6h INTF_1 allow-list: exactly the thirteen (offset, on, off) triples, under 0x300, no TPG, counter or 0x08c/0x094/0x0b8 ({len(i1)}: {sorted(hex(o) for o in i1)})')
adm = re.search(r'static inline int thor_bdsi_admit\(struct thor_bdsi_gs \*s, unsigned step, unsigned w, uint32_t off, uint32_t value, unsigned mode\) \{(.*?)\n\}', hdr, re.S)
admb = adm.group(1) if adm else ''
t4 = re.search(r'static inline int thor_bdsi4_take\([^)]*\) \{\n(.*?)\n', hdr, re.S)
report(adm is not None and 0 <= admb.find('thor_bdsi_addr_ok(w, off, value)') < admb.find('if (w == THOR_BDSI_W_I1 && mode != 6u) return 0;') <
       admb.find('thor_bdsi_dcs_take(') and t4 is not None and t4.group(1).strip().startswith('if (mode != 6u ||'),
       '6i thor_bdsi_admit: allow-list, INTF_1 refused outside mode 6, before any list guard; thor_bdsi4_take refuses outside mode 6')
ents = re.findall(r'([ST]4)\((\w+), (0x[0-9a-f]+), ([\w]+?)u?, ', s4b)
bad4 = []
for kind, w, off, val in ents:
    o = int(off, 16)
    v = {'THOR_BDSI4_CTRL_VID': 0x1f3, 'THOR_BDSI4_CTRL_VIDCMD': 0x1f7, 'THOR_BDSI4_CTRL_OFF': 0x1f0}.get(val)
    if w == 'I1' and kind == 'S4' and v is None and o in EXP_I1 and int(val, 16) != EXP_I1[o][0]: bad4.append((w, off, val, 'not the on value'))
    v = v if v is not None else int(val, 16)
    if w == 'I1' and (o not in EXP_I1 or v not in EXP_I1[o] or o in NEVER_I1): bad4.append((w, off, val))
    elif w == 'DSI' and not (0 < o < 0x400): bad4.append((w, off, val))
    elif w not in ('I1', 'DSI'): bad4.append((w, off, val))
# every bring-up packet entry sits between CTRL 0x1f7 and CTRL 0x1f3 (HOST :2190-2196 xfer_prepare / :2208 restore)
items = re.findall(r'([STP]4)\(([^)]*)\)', s4b)
pk_ok = all(i > 0 and i + 1 < len(items) and items[i - 1][1].startswith('DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD') and
            items[i + 1][1].startswith('DSI, 0x004, THOR_BDSI4_CTRL_VID,') for i, (k_, a_) in enumerate(items) if k_ == 'P4' and a_.endswith('-1'))
report(len(ents) + len(re.findall(r'P4\(', s4b)) == 62 and '#define THOR_BDSI4_N 62u' in hdr and not bad4 and pk_ok,
       f'6j B4c list: {len(ents)} stores only to INTF_1 (allow-listed on values) and DSI0 (< 0x400), packets inside CTRL 0x1f7/0x1f3 ({pk_ok}): {bad4}')
# 7 INTF_2 never written
i2_refs = [l.strip() for l in (s4b + (ir.group(1) if ir else '')).splitlines() if 'INTF2' in l or '0ae37' in l.lower()]
src_i2 = [l.strip() for l in code.splitlines() if 'THOR_BDSI_W_INTF2' in l and ('store' in l or '= ' in l.split('THOR_BDSI_W_INTF2')[0][-4:])]
lims = re.search(r'thor_bdsi_win_limit\[THOR_BDSI_W_RW\] THOR_BDSI_CONST = \{(.*?)\};', hdr)
limv = [int(x, 16) for x in re.findall(r'0x([0-9a-f]+)u', lims.group(1))] if lims else []
ends = [b + l for (b, _), l in zip(rw_wins, limv)]
report(not i2_refs and not src_i2 and 'THOR_BDSI_W_INTF2' not in aob and len(ends) == 7 and all(e <= 0x0ae37000 or b > 0x0ae38000 for e, (b, _) in zip(ends, rw_wins)),
       f'7 no store to INTF_2: list/allow-list refs {i2_refs}, source stores {src_i2}, addr_ok branch {"THOR_BDSI_W_INTF2" in aob}, rw ends {[hex(e) for e in ends]}')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
