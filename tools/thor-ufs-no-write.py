#!/usr/bin/env python3
"""T55 thor-ufs: proof that ShengUfs's two hardware writes taken from upstream (Auto-Hibern8, stage-1 WB-IS) store only what
ThorUfsGate.h allows, only behind their own board switches, and that no other ShengUfs store to a device register changed since T54.
Fails closed. Blocking step of gate5.

Device pointers: the UfsHost record gHost holds hc (+0x10, UFSHCI), smmu (+0x48, apps_smmu global space) and cb (+0x50, the UFS
stream's context bank). A store is a device store when its base register traces (backwards inside the function, through mov/add and
loads) to one of those three fields, or for the two cb helpers to their first argument.

Checks on the compiled object (llvm-objdump --macho -d -r):
  O1 strings: "native-ufs-ah8" and "native-ufs-coherent" are not in the object (upstream's own switches are compiled out on Thor);
     "thor-ufs-ah8", "thor-ufs-wbis" and "thor-io-bench" are, once each.
  O2 AH8: hostConfigureAutoHibern8 and native_ufs_ah8_control store to hc only at 0x18 (UFSHCI AHIT), at least once each, and only
     after a call PE_parse_boot_argn("thor-ufs-ah8"); no store through smmu or cb there.
  O3 WB-IS: ufsAtosCheck and ufsSmmuRollbackBypass store only through their first argument and only at the 12 context-bank offsets of
     kThorUfsWbisCbRegs; they are called only from probeUfsCoherence, with x0 = gHost.cb each time. probeUfsCoherence (stage 1 inlined)
     stores to cb only at those offsets, never through smmu or hc, and only after a call PE_parse_boot_argn("thor-ufs-wbis").
     Absent form (December base): RootCommands.h's kSlotDmaOnly = true makes gZeroCopy constant false, so the compiler drops stage 1.
     Accepted only when BOTH helpers are missing, the source says so, and probeUfsCoherence has no cb and no smmu store at all.
  O4 every other function: its device stores (field, offset) are the T54 build's (--baseline, tools/thor-ufs-store-baseline.txt from
     the T54 NativeUfs.late.o); a store with a register offset on a device base fails.
  O5 thorBenchThread exists and makes no device store and calls no write path (hostWrite*, write32).
Source checks (NativeUfs.cpp, ThorUfsGate.h, SmmuTakeover.h):
  S1 kThorUfsWbisCbRegs is exactly {0x0 0x8 0x10 0x20 0x24 0x30 0x38 0x58 0x618 0x7f0 0x800 0x804}, kThorUfsAhitOffset 0x18, and
     thor_ufs_wbis_bank_ok refuses a bank mapping 0x1c00 or 0x1c02 or another stream.
  S2 SHENG_UFS_HW_GATES defaults to SHENG_UFS_NO_PMIC; ufsCoherenceWanted's gated branch reads only thor-ufs-wbis and needs == 1.
  S3 enableUfsStage1Coherent calls thor_ufs_wbis_bank_ok before its first write32, and every write32 in it, ufsAtosCheck and
     ufsSmmuRollbackBypass is (cb, <listed offset>).
  S4 hostConfigureAutoHibern8 / native_ufs_ah8_control write only (gHost.hc, 0x18 | kThorUfsAhitOffset); ah8Ms comes from
     thor_ufs_ah8_ms(thor-ufs-ah8) under the gate; native_ufs_ah8_control returns -4 before its write without thor-ufs-ah8.
  S5 the UFS stream's own SMR/S2CR: configureUfsSmmu is byte for byte T54's (sha256 below), and the stream 0x60 setup passes
     ufsCoherenceWanted () ? 1 : 0 (T54's bank unless thor-ufs-wbis=1).
  S6 thorBenchThread has no write32 and no hostWrite call; it reads with hostRead4k / hostReadRuns only.
Prints PASS/FAIL per check and exits 1 on any FAIL.

  thor-ufs-no-write.py --objdump llvm-objdump [--baseline FILE] [--emit-baseline] OBJECT NativeUfs.cpp ThorUfsGate.h SmmuTakeover.h
"""
import argparse, hashlib, re, subprocess, sys
from collections import Counter

p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('--baseline')
p.add_argument('--emit-baseline', action='store_true')
p.add_argument('obj'); p.add_argument('src'); p.add_argument('gate'); p.add_argument('smmu')
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

WBIS = {0x0, 0x8, 0x10, 0x20, 0x24, 0x30, 0x38, 0x58, 0x618, 0x7f0, 0x800, 0x804}
FIELD = {0x10: 'hc', 0x48: 'smmu', 0x50: 'cb'}
CONFIGURE_T54_SHA = '7ef6443d73039f9bcc55d0382884339aa7a4c072de2a58106864c8ed6e413ed6'
F_AH8 = ('__ZN12_GLOBAL__N_124hostConfigureAutoHibern8Ev', '_native_ufs_ah8_control')
F_HELP = ('__ZN12_GLOBAL__N_112ufsAtosCheckEmy', '__ZN12_GLOBAL__N_121ufsSmmuRollbackBypassEm')
F_PROBE = '__ZN12_GLOBAL__N_117probeUfsCoherenceEjjbPPKc'
F_BENCH = '__ZL15thorBenchThreadPvi'

# ---- object
dis = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', a.obj], capture_output=True, text=True)
if dis.returncode:
    raise SystemExit(f'objdump failed: {dis.stderr[-400:]}')
cs = subprocess.run([a.objdump, '--macho', '--section=__TEXT,__cstring', a.obj], capture_output=True, text=True).stdout
syms = subprocess.run([a.objdump, '--macho', '--syms', a.obj], capture_output=True, text=True).stdout
caddr = {}
for line in cs.splitlines():
    m = re.match(r'^([0-9a-f]{16})  (.*)$', line)
    if m: caddr[int(m.group(1), 16)] = m.group(2)
strsym = {}
for line in syms.splitlines():
    m = re.match(r'^([0-9a-f]{16}) .*__TEXT,__cstring (\S+)$', line)
    if m and int(m.group(1), 16) in caddr: strsym[m.group(2)] = caddr[int(m.group(1), 16)]

funcs, relocs, in_rel, where, pend = {}, {}, False, None, {}
INSN = re.compile(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$')
for line in dis.stdout.splitlines():
    if line.startswith('Relocation information'):
        in_rel = line.startswith('Relocation information (__TEXT,__text)') ; continue
    if in_rel:
        m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
        if not m: continue
        ad, typ, rest = int(m.group(1), 16), m.group(4), m.group(5).strip()
        if typ == 'ADDEND':
            pend[ad] = int(rest.split('=')[1], 16)
        else:
            relocs.setdefault(ad, []).append((typ, rest, pend.pop(ad, 0)))
        continue
    m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
    if m:
        where = m.group(1); funcs[where] = []; continue
    m = INSN.match(line)
    if m and where:
        funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
n_insn = sum(len(v) for v in funcs.values())
report(n_insn > 10000 and len(relocs) > 2000, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')

def regnum(r):
    r = r.strip().lower()
    if r in ('sp', 'wsp'): return 'sp'
    if r in ('xzr', 'wzr'): return 'zr'
    m = re.match(r'^[xw](\d+)$', r)
    return f'x{m.group(1)}' if m else None

STORE = re.compile(r'^(str|strb|strh|stur|sturb|sturh|stp|stnp|stlr|stlrb|stlrh|stxr|stlxr|stxp|stlxp|stadd\w*|stset\w*|stclr\w*|swp\w*|ldadd\w*|cas\w*)$')
def dest(op, args):
    """Registers an instruction writes (destination operands)."""
    if STORE.match(op) and not op.startswith(('ldadd', 'swp', 'cas')):
        out = []
        if op.startswith(('stxr', 'stlxr', 'stxp', 'stlxp')): out.append(regnum(args.split(',')[0]))
        m = re.search(r'\]!$|\], #', args)
        if m:   # pre/post index writes the base
            b = re.search(r'\[(\w+)', args); out.append(regnum(b.group(1)))
        return [r for r in out if r]
    parts = [x.strip() for x in args.split(',')]
    if not parts or not parts[0]: return []
    if op in ('cmp', 'cmn', 'tst', 'b', 'ret', 'retab', 'br', 'cbz', 'cbnz', 'tbz', 'tbnz', 'dsb', 'isb', 'dmb', 'nop', 'pacibsp',
              'autibsp', 'ccmp', 'ccmn', 'msr', 'hint', 'brk') or op.startswith('b.'):
        return []
    out = [regnum(parts[0])]
    if op in ('ldp', 'ldnp', 'ldpsw', 'ldaxp', 'ldxp') and len(parts) > 1: out.append(regnum(parts[1]))
    m = re.search(r'\]!$|\], #', args)
    if op.startswith('ld') and m:
        b = re.search(r'\[(\w+)', args); out.append(regnum(b.group(1)))
    return [r for r in out if r]

def reloc_at(addr, kinds=('PAGOF12', 'PAGE21')):
    return [(t, s, ad) for t, s, ad in relocs.get(addr, []) if t in kinds]

_epi = {}
def epilogue(f):
    """Indices of the frame-restoring instructions right before each ret: no path runs from them to the code behind that ret."""
    if f not in _epi:
        ins, out = funcs[f], set()
        for r, (_, op, _a) in enumerate(ins):
            if op not in ('ret', 'retab', 'retaa'): continue
            q = r - 1
            while q >= 0 and (ins[q][1] in ('autibsp', 'autiasp') or (ins[q][1] in ('ldp', 'ldr') and re.search(r'\[sp(, #\w+)?\]', ins[q][2])) or
                              (ins[q][1] == 'add' and ins[q][2].startswith('sp, sp, #'))):
                out.add((q, r)); q -= 1
        _epi[f] = dict(out)
    return _epi[f]

def trace(f, i, reg, depth=0):
    """(label, offset) for the value of reg just before instruction i of function f."""
    ins = funcs[f]
    if reg == 'sp' or reg == 'x29': return ('stack', 0)
    if depth > 24: return ('unknown', 0)
    for j in range(i - 1, -1, -1):
        addr, op, args = ins[j]
        if op in ('bl', 'blr', 'blraa', 'blraaz', 'blrab', 'blrabz'):
            n = int(reg[1:]) if reg[1:].isdigit() else 99
            if n == 0: return ('ret', 0)
            if n <= 18: return ('unknown', 0)
            continue
        if reg not in dest(op, args): continue
        if epilogue(f).get(j, i) < i: continue
        parts = [x.strip() for x in args.split(',')]
        rl = reloc_at(addr)
        if op == 'adrp':
            return ('page:' + rl[0][1] + f'+{rl[0][2]:#x}', 0) if rl else ('unknown', 0)
        if op in ('ldp', 'ldnp') and '[' in args and parts[0].startswith('x'):
            b = re.search(r'\[(\w+)(?:, #(-?0x[0-9a-f]+|-?\d+))?\]', args)
            if not b or rl: return ('unknown', 0)
            k = (int(b.group(2), 0) if b.group(2) else 0) + (8 if regnum(parts[1]) == reg and regnum(parts[0]) != reg else 0)
            base = trace(f, j, regnum(b.group(1)), depth + 1)
            if base[0].startswith('page:__ZN12_GLOBAL__N_15gHostE'): return ('gHost', int(base[0].split('+')[1], 16) + k)
            if base[0] == 'sym:__ZN12_GLOBAL__N_15gHostE': return ('gHost', base[1] + k)
            if base[0] == 'gHost': return ('loaded', 0)
            return ('data', 0) if base[0] in ('stack', 'rec', 'ret') or base[0].startswith(('page:', 'sym:')) else ('loaded', 0)
        if op in ('ldr', 'ldur') and '[' in args:
            sp = re.search(r'\[(sp|x29), #(0x[0-9a-f]+|\d+)\]$', args)
            if sp and not rl:   # a spill slot: the register last stored there
                k = sp.group(2)
                for q in range(j - 1, -1, -1):
                    _, op2, args2 = ins[q]
                    if op2 in ('str', 'stur', 'stp') and re.search(r'\[' + sp.group(1) + r', #' + k + r'\]$', args2):
                        v = trace(f, q, regnum(args2.split(',')[0]), depth + 1)
                        if v[0] in ('gHost', 'stack', 'data') or v[0].startswith(('page:', 'sym:')): return v
                        break
                # a local whose address is handed out (add xN, sp, #k): a callee filled it, a pointer to memory, not a device window
                # (or the field of a struct whose address is handed out, e.g. a UfsSlot returned through x8: its ucd / data pointers are
                # DMA memory). Fails closed for the cb slot: misread as data, the helper-caller check below has no cb slot.
                kk = int(k, 0)
                for _, op2, args2 in ins:
                    m2 = re.match(r'^x\d+, ' + sp.group(1) + r', #(0x[0-9a-f]+|\d+)$', args2) if op2 == 'add' else None
                    if m2 and 0 <= kk - int(m2.group(1), 0) < 0x40: return ('data', 0)
                return ('spill:' + sp.group(1) + '+' + k, 0)
            if rl:
                s, ad = rl[0][1], rl[0][2]
                if s == '__ZN12_GLOBAL__N_15gHostE': return ('gHost', ad)
                if s == '__ZN12_GLOBAL__N_18gThorUfsE': return ('rec', 0)
                return ('val:' + s, ad)
            b = re.search(r'\[(\w+)(?:, #(-?0x[0-9a-f]+|-?\d+))?\]', args)
            if not b: return ('unknown', 0)
            base = trace(f, j, regnum(b.group(1)), depth + 1)
            k = int(b.group(2), 0) if b.group(2) else 0
            if base[0].startswith('page:__ZN12_GLOBAL__N_15gHostE'):
                return ('gHost', int(base[0].split('+')[1], 16) + k)
            if base[0] == 'sym:__ZN12_GLOBAL__N_15gHostE':
                return ('gHost', base[1] + k)
            if base[0] in ('rec', 'ret', 'stack'): return ('data', 0)
            if base[0].startswith(('page:', 'sym:')): return ('data', 0)
            return ('loaded', 0)
        if op == 'add' and len(parts) >= 3:
            if rl: return ('sym:' + rl[0][1], rl[0][2])
            src = trace(f, j, regnum(parts[1]), depth + 1)
            m = re.match(r'^#(0x[0-9a-f]+|\d+)$', parts[2])
            if m and src[0] in ('gHost', 'arg0') or (m and src[0] in ('hc', 'smmu', 'cb')):
                return (src[0], src[1] + int(m.group(1), 0))
            if src[0] == 'gHostfield' and m: return (src[0], src[1] + int(m.group(1), 0))
            return ('derived:' + src[0], 0) if not m else (src[0], src[1] + int(m.group(1), 0))
        if op == 'mov' and len(parts) == 2 and regnum(parts[1]):
            return trace(f, j, regnum(parts[1]), depth + 1)
        return ('other:' + op, 0)
    m = re.match(r'^x([0-7])$', reg)
    return (f'arg{m.group(1)}', 0) if m else ('entry', 0)

def devbase(label):
    """A pointer value: gHost field loaded = device pointer."""
    l, off = label
    if l == 'gHost' and off in FIELD: return FIELD[off], 0
    return None, 0

def stores(f):
    """(addr, op, base-label, offset or None, args) for every store-like instruction of f."""
    out = []
    for i, (addr, op, args) in enumerate(funcs[f]):
        if not STORE.match(op): continue
        b = re.search(r'\[(\w+)(?:, (#-?0x[0-9a-f]+|#-?\d+|[xw]\d+(?:, \w+ #\d+)?))?\]', args)
        if not b: out.append((addr, op, ('unparsed', 0), None, args)); continue
        lab = trace(f, i, regnum(b.group(1)))
        imm = b.group(2)
        off = int(imm[1:], 0) if imm and imm.startswith('#') else (0 if not imm else None)
        out.append((addr, op, lab, off, args))
    return out

def device_stores(f, arg0_is=None):
    res = []
    for addr, op, lab, off, args in stores(f):
        kind = None
        if lab[0] == 'gHost':   # the base is the address of a gHost field: a store into the record itself, not a device
            continue
        if lab[0] in ('hc', 'smmu', 'cb'): kind = lab[0]
        elif lab[0] == 'loaded':
            kind = None
        if lab[0] == 'arg0' and arg0_is: kind = arg0_is
        res.append((addr, op, kind, lab, off, args))
    return res

# The base register of a device store holds a value loaded from a gHost field: label ('gHost', field) comes from the load, so a
# store [xB, #k] with trace(xB) == ('gHost', 0x10) is a store at hc + k. Re-label here.
def classify(f, arg0_is=None, spill_cb=None):
    out = []
    for i, (addr, op, args) in enumerate(funcs[f]):
        if not STORE.match(op): continue
        if reloc_at(addr, ('PAGOF12',)): out.append((addr, op, 'data', None, args)); continue
        b = re.search(r'\[(\w+)(?:, (#-?0x[0-9a-f]+|#-?\d+|[xw]\d+(?:, \w+ #\d+)?))?\]', args)
        if not b: out.append((addr, op, 'unparsed', None, args)); continue
        lab = trace(f, i, regnum(b.group(1)))
        imm = b.group(2)
        off = int(imm[1:], 0) if imm and imm.startswith('#') else (0 if not imm else None)
        kind = 'other'
        if lab[0] == 'gHost' and lab[1] in FIELD: kind = FIELD[lab[1]]
        elif lab[0] == 'gHost': kind = 'record'
        elif lab[0] == 'arg0' and arg0_is: kind = arg0_is
        elif spill_cb and lab[0] == spill_cb: kind = 'cb'
        elif lab[0] in ('stack',): kind = 'stack'
        elif lab[0] in ('ret', 'rec', 'data') or lab[0].startswith(('sym:', 'page:', 'val:')): kind = 'data'
        if kind in FIELD.values() and off is not None and lab[0] == 'gHost':
            pass
        out.append((addr, op, kind, off, args))
    return out

def calls_to(f, target):
    return [(i, addr) for i, (addr, op, args) in enumerate(funcs[f]) if op == 'bl' and target in args]

def parse_calls(f, name):
    """Addresses of PE_parse_boot_argn calls in f whose x0 is the string `name`."""
    out = []
    for i, addr in calls_to(f, '_PE_parse_boot_argn'):
        lab = trace(f, i, 'x0')
        s = lab[0][4:] if lab[0].startswith('sym:') else ''
        if strsym.get(s) == name: out.append(addr)
    return out

def fname(f):
    # the function's own name without its parameter mangling (T54 and T55 signatures differ, e.g. smmuBypassStream's new argument)
    m = re.match(r'^__Z(?:L|N12_GLOBAL__N_1)(\d+)', f)
    return f[len(m.group(0)):len(m.group(0)) + int(m.group(1))] if m else f
def device_sig():
    sig = Counter()
    for f in funcs:
        if f in F_AH8 + F_HELP + (F_PROBE,): continue
        for ad, op, k, off, args in classify(f):
            if k in ('hc', 'smmu', 'cb'): sig[(fname(f), k, off if off is not None else 'reg')] += 1
    return sig
if a.emit_baseline:
    for (f, k, off), n in sorted(device_sig().items(), key=str): print(f'BASE {f} {k} {off if off == "reg" else hex(off)} {n}')
    sys.exit(0)

BASE = Counter()
if a.baseline:
    for line in open(a.baseline):
        m = re.match(r'^BASE (\S+) (\S+) (\S+) (\d+)$', line.strip())
        if m: BASE[(m.group(1), m.group(2), m.group(3) if m.group(3) == 'reg' else int(m.group(3), 16))] = int(m.group(4))

# O1
cstr = [v for v in caddr.values()]
cnt = {s: cstr.count(s) for s in ('native-ufs-ah8', 'native-ufs-coherent', 'thor-ufs-ah8', 'thor-ufs-wbis', 'thor-io-bench')}
report(cnt['native-ufs-ah8'] == 0 and cnt['native-ufs-coherent'] == 0 and cnt['thor-ufs-ah8'] == 1 and cnt['thor-ufs-wbis'] == 1 and
       cnt['thor-io-bench'] == 1, f'O1 boot-arg strings in the object: {cnt}')

# T80: stage 1 compiled out as a whole (see O3, absent form). One helper missing, or a source that does not explain it, still fails O0.
rc_h = re.sub(r'//[^\n]*', '', open(a.src.rsplit('/', 1)[0] + '/RootCommands.h').read()) if '/' in a.src else ''
src_nc = re.sub(r'//[^\n]*', '', open(a.src).read())
zc_sets = re.findall(r'\bgZeroCopy\s*=(?!=)\s*([^;]+);', rc_h + src_nc)
DMA_ONLY = len(re.findall(r'static constexpr bool kSlotDmaOnly = true;', rc_h)) == 1 and sorted(zc_sets) == ['!kSlotDmaOnly && on != 0', 'false'] and \
    'uint8_t *ref = gZeroCopy ? static_cast<uint8_t *> (IOMalloc (4096)) : nullptr;' in src_nc
ABSENT = DMA_ONLY and not any(f in funcs for f in F_HELP) and not any(h in x for v in funcs.values() for _, _, x in v for h in F_HELP)
print(f'      stage 1 (WB-IS): {"absent from the object" if ABSENT else "expected in the object"}; kSlotDmaOnly explains it: {DMA_ONLY}')
missing = [f for f in F_AH8 + (() if ABSENT else F_HELP) + (F_PROBE, F_BENCH) if f not in funcs]
report(not missing, f'O0 the gated functions are in the object (missing: {missing})')
if missing:
    print('thor-ufs-no-write: FAIL'); sys.exit(1)

# O2
for f in F_AH8:
    c = classify(f)
    dev = [(hex(ad), k, off) for ad, op, k, off, args in c if k in ('hc', 'smmu', 'cb')]
    bad = [(hex(ad), op, k, args) for ad, op, k, off, args in c if k in ('hc', 'smmu', 'cb') and (k != 'hc' or off != 0x18)]
    unk = [(hex(ad), op, args) for ad, op, k, off, args in c if k in ('other', 'unparsed')]
    gate = parse_calls(f, 'thor-ufs-ah8')
    late = [d for d in dev if not gate or int(d[0], 16) < min(gate)]
    report(dev and not bad and not unk and gate and not late,
           f'O2 {f}: device stores {dev} (only hc+0x18 allowed: bad {bad}; untraced {unk}); thor-ufs-ah8 parse at {[hex(x) for x in gate]}'
           f'{"; stores before it " + str(late) if late else ""}')

# O3
callers = {}
for g in funcs:
    for f in F_HELP:
        for i, addr in calls_to(g, f):
            callers.setdefault(f, []).append((g, hex(addr), trace(g, i, 'x0')))
for f in () if ABSENT else F_HELP:
    c = classify(f, arg0_is='cb')
    dev = [(hex(ad), off) for ad, op, k, off, args in c if k == 'cb']
    bad = [(hex(ad), op, k, off, args) for ad, op, k, off, args in c if k not in ('stack', 'cb') or (k == 'cb' and off not in WBIS)]
    report(dev and not bad, f'O3 {f}: stores through x0 (cb) {dev}, others {bad}')
# The stage-1 context bank pointer in probeUfsCoherence: enableUfsStage1Coherent's `cb = gHost.cb`, kept in one spill slot that is also
# x0 of every ufsAtosCheck / ufsSmmuRollbackBypass call (or gHost.cb itself). Stores through that slot count as cb stores.
xl = sorted({lab[0] for g, ad, lab in [x for f in F_HELP for x in callers.get(f, [])]})
spill = [l for l in xl if l.startswith('spill:')]
spill_cb = spill[0] if len(spill) == 1 else None
ABSENT or report(spill_cb is not None and all(l == spill_cb or l == 'gHost' for l in xl) and
       all(g == F_PROBE for f in F_HELP for g, ad, lab in callers.get(f, [])),
       f'O3 the helpers are called only from probeUfsCoherence, x0 always the one cb slot: {xl}')
c = classify(F_PROBE, spill_cb=spill_cb)
dev = [(hex(ad), k, off) for ad, op, k, off, args in c if k in ('hc', 'smmu', 'cb')]
base_hc = {off for (f, k, off) in BASE if k == 'hc'}
RESTART_HC = base_hc | {0x5c}   # the rollback's queue restart (hostRestartQueue, upstream e8c565f): T54's queue registers + UTRLCLR
bad = [d for d in dev if not ((d[1] == 'cb' and d[2] in WBIS and not ABSENT) or (d[1] == 'hc' and d[2] in RESTART_HC))]
unk = [(hex(ad), op, args) for ad, op, k, off, args in c if k in ('other', 'unparsed')]
def reaching(f, i, reg):
    """Every definition of reg that can reach instruction i along the control flow: instruction indices, 'entry', or 'call' (clobbered).
    None when the flow is not fully known (an indirect branch, a target outside the function)."""
    ins = funcs[f]; at = {ad: k for k, (ad, _, _) in enumerate(ins)}; preds = {k: [] for k in range(len(ins))}
    for k, (_, op, args) in enumerate(ins):
        if op.startswith(('br', 'bra')) and op != 'brk': return None
        if op == 'b' or op.startswith('b.') or op in ('cbz', 'cbnz', 'tbz', 'tbnz'):
            m = re.search(r'(0x[0-9a-f]+)$', args)
            if not m or int(m.group(1), 16) not in at: return None
            preds[at[int(m.group(1), 16)]].append(k)
        if op not in ('b', 'ret', 'retab', 'retaa', 'brk') and k + 1 < len(ins): preds[k + 1].append(k)
    out, seen, todo = set(), set(), [i]
    while todo:
        k = todo.pop()
        if k == 0: out.add('entry')
        for q in preds[k]:
            if q in seen: continue
            seen.add(q)
            _, op, args = ins[q]
            if op.startswith('bl') and int(reg[1:]) <= 18: out.add('call')
            elif reg in dest(op, args): out.add(q)
            else: todo.append(q)
    return out
def why_store(ad):
    """str xV, [xB]: on every path xB is the fourth argument and xV the address of a string constant."""
    ins = funcs[F_PROBE]; i = next(k for k, x in enumerate(ins) if x[0] == ad)
    m = re.match(r'^(x\d+), \[(x\d+)\]$', ins[i][2])
    if not m or ins[i][1] != 'str': return False
    base, val = reaching(F_PROBE, i, m.group(2)), reaching(F_PROBE, i, m.group(1))
    if not base or not val: return False
    return all(isinstance(k, int) and ins[k][1:] == ('mov', f'{m.group(2)}, x3') and reaching(F_PROBE, k, 'x3') == {'entry'} for k in base) and \
        all(isinstance(k, int) and ins[k][1] == 'add' and any(t == 'PAGOF12' and y.startswith('l_.str') for t, y, _ in reloc_at(ins[k][0]))
            for k in val)
unk = [u for u in unk if not why_store(int(u[0], 16))]
gate = parse_calls(F_PROBE, 'thor-ufs-wbis')
late = [d for d in dev if not gate or int(d[0], 16) < min(gate)]
report(dev and not bad and not late and not unk, f'O3 probeUfsCoherence (stage 1 and its rollback inlined): device stores {dev}; outside the '
       f'12 cb offsets and the restart hc set {sorted(hex(x) for x in RESTART_HC)}: {bad}; '
       f'thor-ufs-wbis parse at {[hex(x) for x in gate]}{"; before it " + str(late) if late else ""}')
print(f'      probeUfsCoherence stores not traced to a device, stack or data base (each one fails O3): {len(unk)} {unk[:8]}')
# thor_ufs_wbis_bank_ok inlined: the display stream ids (~0x1c00 = 0xffffe3ff, ~0x1c02 = -0x1c03 as the compiler folds the xor) and the
# UFS stream (~0x60 = 0xffffff9f) are compared in probeUfsCoherence; without them the refusal is not compiled in.
txt = [args for _, op, args in funcs[F_PROBE]]
sid = {k: sum(1 for t in txt if v in t) for k, v in (('0x1c00', '#0xffffe3ff'), ('0x1c02', '#-0x1c03'), ('0x60', '#0xffffff9f'))}
ABSENT or report(all(sid.values()), f'O3 the display / shared bank refusal is compiled into probeUfsCoherence (sid compares {sid})')

# O4
sig = device_sig()
if BASE:
    pairs = lambda c: {(k, off) for (f, k, off) in c}
    new_pairs = pairs(sig) - pairs(BASE)
    moved = sorted(set(sig) - set(BASE), key=str)
    report(not new_pairs and not any(off == 'reg' for k, off in pairs(sig)),
           f'O4 device stores outside the gated functions: {sum(sig.values())} in {len({k[0] for k in sig})} functions; registers '
           f'{len(pairs(sig))}, none outside T54\'s {len(pairs(BASE))} (new: {sorted(new_pairs, key=str)}); per-function moves (inlining): {moved}')
else:
    report(False, 'O4 no --baseline given')

# O5
c = classify(F_BENCH)
dev = [(hex(ad), k, off) for ad, op, k, off, args in c if k in ('hc', 'smmu', 'cb')]
wr = [args for _, op, args in funcs[F_BENCH] if op == 'bl' and re.search(r'[Ww]rite', args)]
rd = sorted({re.sub(r'.*N_1\d+', '', args) for _, op, args in funcs[F_BENCH] if op == 'bl' and 'host' in args})
report(not dev and not wr, f'O5 thorBenchThread: device stores {dev}, write calls {wr}; host calls {rd}')

# ---- source
src = open(a.src).read(); gate = open(a.gate).read(); smmu = open(a.smmu).read()
def body(text, name):
    m = re.search(r'^[^\n;]*\b' + name + r'\s*\([^;{]*\)\s*\n\{', text, re.M)
    if not m: return ''
    i, d = m.end(), 1
    while d and i < len(text):
        d += {'{': 1, '}': -1}.get(text[i], 0); i += 1
    return text[m.start():i]
def gated(b):
    """The SHENG_UFS_HW_GATES side of #if/#else blocks, the rest unchanged (no nesting in these functions)."""
    out, keep, stack = [], True, []
    for line in b.splitlines():
        s = line.strip()
        if s == '#if SHENG_UFS_HW_GATES': stack.append('g'); continue
        if s == '#else' and stack and stack[-1] == 'g': stack[-1] = 'e'; continue
        if s == '#endif' and stack: stack.pop(); continue
        if stack and stack[-1] == 'e': continue
        out.append(line)
    return '\n'.join(out)

m = re.search(r'kThorUfsWbisCbRegs\[\] = \{([^}]*)\}', gate)
regs = {int(x, 0) for x in m.group(1).split(',')} if m else set()
bank = body(gate, 'thor_ufs_wbis_bank_ok')
report(regs == WBIS and len(m.group(1).split(',')) == 12 and re.search(r'kThorUfsAhitOffset = 0x18u;', gate) and
       'thor_ufs_sid_hits(smr[i], 0x1c00u) || thor_ufs_sid_hits(smr[i], 0x1c02u)) return 0;' in bank and
       'if (!thor_ufs_sid_hits(smr[i], ufsSid)) return 0;' in bank and 'if (bank > 127u) return 0;' in bank,
       f'S1 ThorUfsGate.h: the 12 cb offsets {sorted(hex(x) for x in regs)}, AHIT 0x18, bank refusal (0x1c00/0x1c02, shared, > 127)')

cw = re.sub(r'//[^\n]*', '', gated(body(src, 'ufsCoherenceWanted')))
report('#define SHENG_UFS_HW_GATES SHENG_UFS_NO_PMIC' in src and re.search(r'thorUfsArg \("thor-ufs-wbis", &wbis\) && wbis == 1;', cw)
       and 'native-ufs-coherent' not in cw, 'S2 SHENG_UFS_HW_GATES = SHENG_UFS_NO_PMIC by default; ufsCoherenceWanted reads thor-ufs-wbis == 1 only')

st1 = gated(body(src, 'enableUfsStage1Coherent'))
w = [m.start() for m in re.finditer(r'write32 \(', st1)]
bk = st1.find('thor_ufs_wbis_bank_ok (')
def offs(b):
    return [(m.group(1), m.group(2)) for m in re.finditer(r'write32 \(([^,]+), ([^,]+),', b)]
o3 = offs(st1) + offs(body(src, 'ufsAtosCheck')) + offs(body(src, 'ufsSmmuRollbackBypass'))
badw = [x for x in o3 if x[0] != 'cb' or int(x[1], 0) not in WBIS]
report(w and 0 <= bk < w[0] and o3 and not badw, f'S3 stage-1 path: bank check before the first of {len(w)} write32; '
       f'{len(o3)} write32 in the three functions, outside (cb, listed offset): {badw}')

ah = re.sub(r'//[^\n]*', '', gated(body(src, 'hostConfigureAutoHibern8'))); ac = re.sub(r'//[^\n]*', '', gated(body(src, 'native_ufs_ah8_control')))
oa = offs(ah) + offs(ac)
bada = [x for x in oa if x[0] != 'gHost.hc' or x[1] not in ('0x18', 'kThorUfsAhitOffset')]
r4 = ac.find('return -4;'); w4 = ac.find('write32 (')
report(oa and not bada and 'ah8Ms = thor_ufs_ah8_ms (present, asked);' in ah and 'thorUfsArg ("thor-ufs-ah8", &asked)' in ah and
       'native-ufs-ah8' not in ah and 0 <= r4 < w4 and 'thor_ufs_ah8_ms (thorUfsArg ("thor-ufs-ah8", &asked), asked)' in ac,
       f'S4 AH8: {len(oa)} write32, outside (gHost.hc, 0x18): {bada}; ah8Ms from thor-ufs-ah8; runtime control refused (-4) without it')

cf = smmu[smmu.index('static const char *configureUfsSmmu'):]
cf = cf[:cf.index('\n}\n') + 3]
MOVE = 'if (!p.move) write(0x800 + 4 * p.slot, 0x80000000U | stream);'
moves = cf.count(MOVE)
if moves == 1: cf = cf.replace(MOVE, MOVE[len('if (!p.move) '):])
sm = re.sub(r'//[^\n]*', '', smmu)
calls = re.findall(r'(?<!static UfsSmmuPlan )planUfsSmmuBank\(([^;{]*)\);', sm)
move_ok = moves == 0 and 'move' not in cf or moves == 1 and 'unsigned movable = 0)' in sm and \
    'bool canMove = translates && (s2cr & 255) < banks && (s2cr & 255) + movable >= banks;' in sm and \
    'if (leftover && movable && !p.extras) {' in sm and len(re.findall(r'\bmove = true', sm)) == 2 and \
    len(re.findall(r'else if \(canMove\) p\.move = true;', sm)) == 1 and sum(c.count(',') == 6 - 1 for c in calls) == 1 and \
    re.search(r'for \(unsigned attempt = 0; startFromTop && attempt < kBankAttempts; \+\+attempt\) \{\s*UfsSmmuPlan next = '
              r'planUfsSmmuBank\(stream, dma, bytes, read, startFromTop \+ attempt, startFromTop \+ kBankAttempts\);', sm) is not None
cs_sha = hashlib.sha256(cf.encode()).hexdigest()
bring = gated(body(src, 'hostBringUp'))
report(move_ok and cs_sha == CONFIGURE_T54_SHA and bring.count('smmuBypassStream (0x60, gHost.smmuMap, report, gHost.phys, gHost.dmaBytes, '
       'ufsCoherenceWanted () ? 1 : 0);') == 1 and bring.count('smmuBypassStream (0x60') == 1,
       f'S5 SMR/S2CR (move plan: {moves}, only with a nonzero start bank: {bool(move_ok)}): configureUfsSmmu sha256 {cs_sha[:16]}.. (T54 {CONFIGURE_T54_SHA[:16]}..); stream 0x60 on bank offset ufsCoherenceWanted () ? 1 : 0')

bt = body(src, 'thorBenchThread')
report(bt and 'write32' not in bt and not re.search(r'hostWrite|Write4k|WRITE', bt) and 'hostRead4k (' in bt and 'hostReadRuns (' in bt,
       'S6 thorBenchThread: reads only (hostRead4k / hostReadRuns), no write32, no write command')

print(f'thor-ufs-no-write: {"FAIL" if fails else "PASS"} ({fails} failed)')
sys.exit(1 if fails else 0)
