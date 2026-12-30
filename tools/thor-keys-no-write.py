#!/usr/bin/env python3
"""T27 thor-keys: proof that ThorKeys.o makes no SPMI write and holds no arbiter address. Fails closed. Blocking step of gate5.

Facts used: a PMIC register write needs a command on an APID's read/write channel in the arbiter's "chnls" window (ARB
pmic_arb_offset: CHANNEL_RW = chnls + 0x1000 * apid); the "obsrvr" window's channels are what mainline uses for reads
(CHANNEL_OBS). ThorKeys.cpp gets window bases only from thor_fan_arb_phys (ThorFan.cpp; 0 core, 1 cnfg, 2 obsrvr, 3 chnls).

Checks on the compiled object (llvm-objdump --macho -d -r):
  1. no arbiter immediate anywhere (spmi-gate.py's pattern, no allowance);
  2. _thor_fan_arb_phys is referenced (instruction or relocation) only inside _thor_keys_arb_phys, and that function compares its
     argument with 2 (cmp w0, #0x2 / #0x3) and branches before the call, so window 3 (chnls) is never returned;
  3. every IODeviceMemory::map call site's options (mov w1, #imm right before the call): kIOMapReadOnly (0x1000) set on all but one
     kind of site; the read-write sites are counted and printed (expected: the observer channel page only, 1 site);
  4. in obsRead (the function holding the observer channel pointer) the stores are classified: stack (sp/x29), object data
     (base from adrp with a relocation to a symbol of this object: native_thor_keys counters), the out-parameter (base = x2's copy),
     and the rest. "The rest" must be exactly one `str wN, [xM]` whose value register was built by `orr wN, wK, #0x8000000`
     (EXT_READL = 1 << 27; EXT_WRITEL is 0 << 27): the observer command word, a read;
  5. source ThorKeys.cpp: the only assignment through a channel pointer is `ch[THOR_FAN_ARB_CMD / 4] = cmd;`, the one read-write
     mapWin is the observer page, no window 3 request, no arbiter literal in code.
Prints PASS/FAIL per check, the stores per function, and exits 1 on any FAIL.

  thor-keys-no-write.py --objdump llvm-objdump OBJECT SOURCE
"""
import argparse, re, subprocess, sys
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('obj'); p.add_argument('src')
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

dis = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', a.obj], capture_output=True, text=True)
if dis.returncode:
    raise SystemExit(f'objdump failed: {dis.stderr[-400:]}')
funcs, order, where, relocs, in_rel = {}, [], None, {}, False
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
        where = m.group(1); funcs[where] = []; order.append(where); continue
    m = INSN.match(line)
    if m and where:
        funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
n_insn = sum(len(v) for v in funcs.values())
report(n_insn > 200 and len(relocs) > 20, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')

IMM = re.compile(r'^(mov|movz)$|^movk$', re.I)
imms = []
for f, ins in funcs.items():
    for addr, op, args in ins:
        if op in ('mov', 'movz') and re.search(r', #0xc[4-8][0-9a-f]{5}\b', args): imms.append((f, op, args))
        if op == 'movk' and re.search(r', #0xc[4-8][0-9a-f], lsl #16\b', args): imms.append((f, op, args))
report(not imms, f'1 no arbiter immediate in the object ({len(imms)}: {imms[:4]})')

def refs(f, sym):
    return [(addr, op, args) for addr, op, args in funcs[f] if sym in args or any(sym in r for r in relocs.get(addr, []))]
users = sorted(f for f in funcs if refs(f, '_thor_fan_arb_phys') or refs(f, 'l_thor_fan_arb_phys'))
report(users == ['_thor_keys_arb_phys'], f'2a _thor_fan_arb_phys referenced only in _thor_keys_arb_phys: {users}')
kap = funcs.get('_thor_keys_arb_phys', [])
# which <= 2 means: `cmp w0, #0x2` then `b.hi <skip>`, or `cmp w0, #0x3` then `b.hs <skip>`; the skip target must be after the call
# (the return-0 path). Any other bound (b.hi after #3 lets 3 = chnls through) fails.
cmp_i = next((i for i, (_, op, args) in enumerate(kap) if op == 'cmp' and re.match(r'w0, #0x[23]$', args)), None)
br_i = cmp_i + 1 if cmp_i is not None and cmp_i + 1 < len(kap) else None
call_i = next((i for i, (addr, op, args) in enumerate(kap) if op == 'bl' and '_thor_fan_arb_phys' in args), None)
bound_ok = False
if None not in (cmp_i, br_i, call_i):
    imm = kap[cmp_i][2].split('#')[1]
    cond = kap[br_i][1]
    tgt = re.match(r'0x([0-9a-f]+)$', kap[br_i][2])
    bound_ok = ((imm == '0x2' and cond == 'b.hi') or (imm == '0x3' and cond == 'b.hs')) and tgt is not None and \
        int(tgt.group(1), 16) > kap[call_i][0] and cmp_i < call_i
report(bound_ok, f'2b _thor_keys_arb_phys: which <= 2 enforced (cmp insn {cmp_i}: {kap[cmp_i][2] if cmp_i is not None else None}, '
                 f'branch {kap[br_i][1] if br_i is not None else None}) before bl _thor_fan_arb_phys (insn {call_i}); window 3 (chnls) unreachable')
for i, (addr, op, args) in enumerate(kap):
    print(f'      {addr:5x}: {op} {args}')

# 3: IODeviceMemory::map options. The call is virtual (blraa) right after `mov w1, #imm` within a few instructions of withRange's result.
sites = []
for f, ins in funcs.items():
    for i, (addr, op, args) in enumerate(ins):
        if op == 'mov' and re.match(r'w1, #0x(1101|101|1001|1|100)$', args):
            nxt = [o for _, o, _ in ins[i + 1:i + 4]]
            if any(o.startswith('blraa') or o == 'blr' for o in nxt):
                sites.append((f, addr, int(args.split('#')[1], 16)))
ro = [s for s in sites if s[2] & 0x1000]
rw = [s for s in sites if not s[2] & 0x1000]
print(f'      map sites: {[(f, hex(ad), hex(o)) for f, ad, o in sites]}')
report(len(sites) >= 3 and len(rw) == 1, f'3 IODeviceMemory::map sites: {len(ro)} read-only (core, cnfg, TLMM 17), {len(rw)} read-write: {rw}')

# 4: obsRead's stores.
ob = next((f for f in funcs if 'obsRead' in f), None)
report(ob is not None, f'4a obsRead present: {ob}')
STORE = re.compile(r'^(str|strb|strh|stp|stur|sturb|sturh|stlr|stlrb|stlrh|stxr|stlxr|stnp|st1|stadd|stset|stclr|swp|cas|ldadd)\w*$')
own_syms = {s for rs in relocs.values() for s in rs if s.startswith('_native_thor_keys') or s.startswith('__ZN12_GLOBAL__N_1')}
if ob:
    ins = funcs[ob]
    def base_of(args):
        m = re.search(r'\[(\w+)', args); return m.group(1) if m else None
    def def_of(reg, i):
        """The instruction (index) that last wrote reg (x/w alias) before i, scanning back in straight-line order."""
        alias = {reg, 'w' + reg[1:], 'x' + reg[1:]}
        for j in range(i - 1, -1, -1):
            _, op, args = ins[j]
            dst = args.split(',')[0].strip()
            if dst in alias and not STORE.match(op) and op not in ('cmp', 'tst', 'ccmp', 'cbz', 'cbnz', 'tbz', 'tbnz', 'b', 'bl') and not op.startswith('b.'):
                return j
        return None
    out_param = set()
    for j, (_, op, args) in enumerate(ins):
        if op == 'mov' and re.match(r'x\d+, x2$', args): out_param.add(args.split(',')[0])
    classes, device = {}, []
    for i, (addr, op, args) in enumerate(ins):
        if not STORE.match(op): continue
        b = base_of(args)
        if b in ('sp', 'x29'): classes.setdefault('stack', []).append(hex(addr)); continue
        if b in out_param: classes.setdefault('out-param', []).append(hex(addr)); continue
        d = def_of(b, i)
        rel = relocs.get(ins[d][0], []) if d is not None else []
        if d is not None and ins[d][1] == 'adrp' and (any(r in own_syms for r in rel) or not rel):
            # adrp to this object's data (counter words); an adrp without an extern relocation is a local data page (section-relative)
            classes.setdefault('object data', []).append(hex(addr)); continue
        device.append((i, addr, op, args))
    print(f'      obsRead stores by class: {classes}; other: {[(hex(a_), o, g) for _, a_, o, g in device]}')
    ok = len(device) == 1 and device[0][2] == 'str' and re.match(r'w\d+, \[x\d+\]$', device[0][3])
    if ok:
        i, addr, op, args = device[0]
        val = args.split(',')[0].strip()
        d = def_of(val, i)
        ok = d is not None and ins[d][1] == 'orr' and re.search(r', #0x8000000$', ins[d][2]) is not None
        print(f'      the device store {addr:x}: {op} {args}; its value from {ins[d][0]:x}: {ins[d][1]} {ins[d][2]}' if d is not None else '      value source not found')
    report(bool(ok), '4b obsRead: exactly one device store, 32-bit, offset 0 (CMD word), value = ... | 0x8000000 (EXT_READL opcode 1 << 27)')
print('      stores per function:', {f: sum(1 for _, op, _ in v if STORE.match(op)) for f, v in funcs.items()})

src = open(a.src).read()
code = re.sub(r'//[^\n]*', '', src)
dev_assign = [l.strip() for l in code.splitlines() if re.search(r'\bch\[[^\]]*\]\s*=[^=]', l) or re.search(r'reinterpret_cast<volatile uint32_t \*>\([^)]*\)\s*=[^=]', l)]
report(dev_assign == ['ch[THOR_FAN_ARB_CMD / 4] = cmd;'], f'5a source: the only store through a device pointer is the CMD word: {dev_assign}')
calls = [l.strip() for l in code.splitlines() if 'mapWin(' in l and 'bool mapWin' not in l]
rws = [c for c in calls if re.search(r',\s*true,', c)]
report(len(rws) == 1 and 'gArb.obs[kind]' in rws[0], f'5b source: the one read-write mapping is the observer channel page: {rws}')
report(not re.search(r'thor_keys_arb_phys\(\s*3\s*\)', code) and code.count('thor_fan_arb_phys(') == 2,
       '5c source: no window 3 request; thor_fan_arb_phys named only in its declaration and thor_keys_arb_phys')
report(not re.search(r'0x0*c[4-8][0-9a-f]{5}\b', code, re.I), '5d source: no arbiter address literal in ThorKeys.cpp code')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
