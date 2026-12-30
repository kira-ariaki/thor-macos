#!/usr/bin/env python3
"""T34 thor-bdisp: proof that ThorBdisp.o stores to no device register and maps only read-only. Fails closed. Blocking step of gate5.

Facts used: ThorBdisp.cpp maps its windows only in mapWindow (the eight ranges of ThorBdisp.h thor_bdisp_win_phys/bytes, and one 4 KiB
page of the apps SMMU above its global space), always with kIOMapReadOnly; every device access is the load in winRead.

Checks on the compiled object (llvm-objdump --macho -d -r):
  1. no SPMI arbiter immediate anywhere;
  2. no store has a base derived from the window table gWin (a value loaded from it, or a pointer computed from one) in any function:
     dataflow over each function's control flow graph as tools/thor-btm-no-write.py, with no function exempt; stores into gWin itself
     (mapWindow filling the table) are listed, not refused;
  3. every IODeviceMemory::withRange call site (mapWindow inlines into its two callers) is followed by map options 0x1101
     (kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) and nothing else; no other physical mapper is referenced;
  4. no device access instruction other than loads: no exclusive, atomic, DC (cache maintenance by address) or system register write
     names a window address;
Checks on the source:
  5. ThorBdisp.cpp: no assignment through a reinterpret_cast/volatile pointer; one withRange, its map call carries kIOMapReadOnly and no
     other option set; the only device load is winRead's; no SPMI/PMIC/RPMh/TLMM/GENI identifiers; no physical address literal (all from
     ThorBdisp.h);
  6. ThorBdisp.h: the fixed windows are exactly GCC 0x127000, DISPCC 0xaf08000 (one page: no GDSC 0x9000, no PLL 0x0/0x1000), MDP
     0xae01000 (0x8f000), DSI0/PHY0/DSI1/PHY1 one page each, SMMU 0x15000000 (0x2000); the bank page bound is the DT's 1 MiB; and the
     header contains no store through a pointer it was handed except to out-parameters (words/state/out/v/count/real/addr/nread/off/ok).
Prints PASS/FAIL per check and exits 1 on any FAIL.

  thor-bdisp-no-write.py --objdump llvm-objdump OBJECT SOURCE HEADER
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
report(n_insn > 200 and len(relocs) > 10, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')

# 1
imms = [(f, op, args) for f, ins in funcs.items() for _, op, args in ins
        if (op in ('mov', 'movz') and re.search(r', #0xc[4-8][0-9a-f]{5}\b', args)) or (op == 'movk' and re.search(r', #0xc[4-8][0-9a-f], lsl #16\b', args))]
report(not imms, f'1 no SPMI arbiter immediate ({len(imms)}: {imms[:4]})')

STORE = re.compile(r'^(str|strb|strh|stp|stur|sturb|sturh|stlr|stlrb|stlrh|stlur\w*|stxr|stlxr|stxp|stlxp|stnp|stgp|st1|st2|st3|st4|stadd\w*|'
                   r'stset\w*|stclr\w*|steor\w*|stsmax\w*|stsmin\w*|stumax\w*|stumin\w*|swp\w*|cas\w*|ldadd\w*|ldset\w*|ldclr\w*|ldeor\w*|'
                   r'ldsmax\w*|ldsmin\w*|ldumax\w*|ldumin\w*|ldxr\w*|ldaxr\w*|ldxp|ldaxp)$')
def base_of(args):
    m = re.search(r'\[(\w+)', args); return m.group(1) if m else None
def rel_at(addr): return relocs.get(addr, [])
def xr(r): return 'x' + r[1:] if r[:1] in 'wx' and r[1:].isdigit() else r
CALLS = ('bl', 'blr', 'blraa', 'blraaz', 'blrab', 'blrabz')

# 2 dataflow: gaddr = registers holding an address inside gWin; device = registers holding a value loaded from gWin (a window VA) or
# derived from one.
gwin_syms = {r for rs in relocs.values() for r in rs if 'gWin' in r}
report(bool(gwin_syms), f'2a window table symbol(s) found: {sorted(gwin_syms)}')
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
    elif is_load and bx in gaddr: new_d = True
    elif is_load and bx in device: new_d = False        # a register value read from the device is data, not an address
    elif not is_load and srcs & gaddr and op in ('add', 'mov', 'sub', 'madd', 'orr'): new_g = True
    elif not is_load and srcs & device: new_d = True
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
bad, table_stores, dev_loads, nonconv = [], set(), [], []
for f, fins in funcs.items():
    if not fins: continue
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
        b = base_of(ar); bx = xr(b) if b else None
        if STORE.match(op):
            if bx in st[1]: bad.append((f, hex(ad), op, ar))
            elif bx in st[0]: table_stores.add((f, hex(ad)))
        elif op.startswith('ld') and bx in st[1]:
            dev_loads.append((f, hex(ad), op, ar))
        g, d = transfer(st, ad, op, ar)
        for j in succ[i]:
            old = IN.get(j)
            nw = (frozenset(g) | (old[0] if old else frozenset()), frozenset(d) | (old[1] if old else frozenset()))
            if old != nw:
                IN[j] = nw; work.append(j)
    if seen >= 200000: nonconv.append(f)
report(not nonconv, f'2b dataflow converged in every function {nonconv}')
bad = sorted(set(bad)); table_stores = sorted(table_stores); dev_loads = sorted(set(dev_loads))
print(f'      stores into the window table (mapWindow filling gWin): {len(table_stores)} {table_stores[:8]}')
print(f'      loads through a window pointer: {len(dev_loads)} {dev_loads[:8]}')
print(f'      stores/atomics through a window pointer: {bad}')
report(not bad, '2c no store, atomic or exclusive access through a window pointer (a value loaded from gWin), in any function')
report(dev_loads and all(op in ('ldr', 'ldur') and re.match(r'w\d+, \[', ar) for _, _, op, ar in dev_loads),
       f'2d every device access is a 32-bit ldr/ldur ({len(dev_loads)} sites in {sorted({f for f, *_ in dev_loads})})')

# 3 every IODeviceMemory::withRange site (mapWindow may be inlined into its callers) is followed, before the next indirect call (the map
# call through the vtable), by w1 = 0x1101 and nothing else; and there is no other IOMemoryDescriptor/IOMemoryMap creation.
wr_sites = [(f, i) for f, fins in funcs.items() for i, (ad, op, ar) in enumerate(fins)
            if op == 'bl' and ('withRange' in ar or any('withRange' in r for r in rel_at(ad)))]
detail, ok3 = [], bool(wr_sites)
for f, i in wr_sites:
    fins = funcs[f]
    nxt = next((j for j in range(i + 1, min(i + 24, len(fins))) if fins[j][1].startswith('blr')), None)
    w1 = set()
    if nxt is not None:
        for ad, op, ar in fins[i + 1:nxt]:
            if re.match(r'[wx]1, ', ar):
                m = re.search(r'#0x([0-9a-f]+)$', ar)
                w1.add(int(m.group(1), 16) if (op in ('mov', 'movz') and m) else f'{op} {ar}')
    detail.append((f, hex(fins[i][0]), sorted(map(str, w1))))
    ok3 &= nxt is not None and w1 == {0x1101}
others = sorted({r for rs in relocs.values() for r in rs if re.search(r'withPhysicalAddress|withAddressRange|IOMemoryDescriptor\w*with|'
                                                                       r'ml_io_map|IOMapPages|pmap_enter', r)})
report(ok3 and not others, f'3 every IODeviceMemory::withRange site maps with options 0x1101 (read-only): {detail}; other mappers: {others}')
srcmaps = len(re.findall(r'IODeviceMemory::withRange', re.sub(r'//[^\n]*', '', open(a.src).read())))
report(srcmaps == 1, f'3b one withRange in the source (mapWindow), {len(wr_sites)} inlined site(s) in the object')

# 4 system register writes / DC by address naming a device pointer: none expected at all in this object
sysw = [(f, op, ar) for f, ins in funcs.items() for _, op, ar in ins if op in ('msr', 'dc', 'ic', 'at', 'tlbi', 'sys')]
report(not sysw, f'4 no msr/dc/ic/at/tlbi/sys in ThorBdisp.o ({sysw[:4]})')

# 5
srctext = open(a.src).read()
code = re.sub(r'//[^\n]*', '', srctext)
assign = [l.strip() for l in code.splitlines() if re.search(r'reinterpret_cast<[^>]*\*>\([^)]*\)\s*(\[[^]]*\])?\s*[-+|&^]?=[^=]', l)]
report(not assign, f'5a no assignment through a cast pointer in ThorBdisp.cpp: {assign}')
maps = re.findall(r'->map\(([^)]*)\)', code)
report(code.count('IODeviceMemory::withRange') == 1 and maps == ['kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly'],
       f'5b one withRange; its map options {maps}')
loads = re.findall(r'reinterpret_cast<const volatile uint32_t \*>\(([^)]*)\)', code)
report(loads == ['gWin[w].va + off'] and 'volatile uint32_t *>(' not in code.replace('const volatile uint32_t *>(', ''),
       f'5c one device load, winRead\'s: {loads}')
forbidden = [w for w in ('thor_fan_arb_phys', 'spmi', 'pmic', 'rpmh', 'tlmm', 'geni', 'regulator', 'IODeviceMemory::withRange(0x', 'IOHID',
                         'ml_io_map', 'ml_phys_write', 'ml_io_write') if w.lower() in code.lower()]
report(not forbidden, f'5d no SPMI/PMIC/RPMh/TLMM/GENI/regulator identifiers or raw phys writers in ThorBdisp.cpp code: {forbidden}')
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', code)))
report(not lits, f'5e no physical address literal in ThorBdisp.cpp (windows come from ThorBdisp.h): {lits}')
report('kIOMapReadOnly' in code and not re.search(r'kIOMap(Default|ReadWrite)|thor_bdisp_win_rw', code), '5f no read-write map option in the source')

# 6
hdr = open(a.hdr).read()
m1 = re.search(r'thor_bdisp_win_phys\[THOR_BDISP_NFIXED\][^{]*\{(.*?)\};', hdr, re.S)
m2 = re.search(r'thor_bdisp_win_bytes\[THOR_BDISP_NFIXED\][^{]*\{(.*?)\};', hdr, re.S)
phys = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]+)ULL', m1.group(1))] if m1 else []
size = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]+)u', m2.group(1))] if m2 else []
want = [(0x127000, 0x1000), (0xaf08000, 0x1000), (0xae01000, 0x8f000), (0xae94000, 0x1000), (0xae95000, 0x1000), (0xae96000, 0x1000),
        (0xae97000, 0x1000), (0x15000000, 0x2000)]
report(list(zip(phys, size)) == want, f'6a window table {[(hex(x), hex(y)) for x, y in zip(phys, size)]}')
report(re.search(r'#define THOR_BDISP_SMMU_BYTES 0x100000ULL', hdr) is not None and
       re.search(r'if \(off < 0x2000u \|\| off \+ 0x1000u > THOR_BDISP_SMMU_BYTES\) return 0;', hdr) is not None,
       '6b the SMMU bank page stays inside apps_smmu\'s 1 MiB DT range, above the global space')
hcode = re.sub(r'//[^\n]*', '', hdr)
OUTS = r'(words|state|out|v|count|real|addr|nread|off|ok|nr|packed|cb|row|l|m|back)'
stores = [l.strip() for l in hcode.splitlines()
          if re.search(r'(\*\s*\w+|\w+\s*\[[^]]*\])\s*(\|=|&=|\+=|-=|=)(?!=)', l) and not re.match(r'\s*(static|const|unsigned|uint|int|char|#|enum|struct)', l)]
foreign = [l for l in stores if not re.match(rf'(if \(.*\) )?(\*?{OUTS}\b|for \(|.*\b{OUTS}\s*\[)', l.lstrip('{ ').replace('else ', ''))]
report(not foreign, f'6c ThorBdisp.h stores only to its out-parameters ({len(stores)} store lines; others: {foreign[:4]})')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
