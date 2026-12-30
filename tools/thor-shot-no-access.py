#!/usr/bin/env python3
"""thor-shot=1 (kern.thor_shot_top, kern.thor_shot_bottom): proof that ThorShot.o only reads memory and only for root. Fails closed. Blocking step
of gate5.

On ThorShot.o (llvm-objdump --macho -d -r):
  1. no msr/mrs/dc/ic/at/tlbi/sys/smc/hvc instruction and no MMIO-window immediate;
  2. every relocated external symbol is on the allow-list: the boot argument, credential, clock, allocation and sysctl calls and the seven board
     words it reads. No lock, no library copy (unaligned loads fault on the top screen's device mapping), no display function;
  3. in the handler, the result of kauth_cred_getuid is tested by the next instruction, and by the handler's control flow no indirect call (the
     copy-out) and no call of copyRows can be reached around that test or when the uid is not 0; the one indirect call outside the handler is in
     copyRows.
On the sources (ThorShot.cpp, ThorShot.h):
  4. no device identifier, register accessor, lock or cache call, no address literal, one pointer cast from an integer (the picture, const
     volatile), no store to a native_* word or through the second display's record;
  5. the handler begins with: write EPERM, not root EPERM, off ENOENT; geometry check, size reply, short buffer ENOMEM, EBUSY follow in this order,
     before the only copy; three copy-outs, of the size, the header and the bounce buffer;
  6. both sysctls CTLFLAG_RD without WR / ANYBODY / KERN, with OID2, oid_descr and oid_version;
  7. the tick asks once and returns unless thor-shot is 1, before the allocation and the registration; BootLog.c calls it once.
  thor-shot-no-access.py --objdump llvm-objdump THORSHOT_O PACKAGE_DIR      (--source-only PACKAGE_DIR: 4 to 7; --object-only THORSHOT_O: 1 to 3)
"""
import argparse, pathlib, re, subprocess
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump'); p.add_argument('--source-only', action='store_true'); p.add_argument('--object-only', action='store_true')
p.add_argument('paths', nargs='+')
a = p.parse_args()
if len(a.paths) != (1 if a.source_only or a.object_only else 2) or a.source_only and a.object_only:
    raise SystemExit('usage: OBJECT PACKAGE_DIR | --source-only PACKAGE_DIR | --object-only OBJECT')
fails = 0


def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')


SYS = ('msr', 'mrs', 'dc', 'ic', 'at', 'tlbi', 'sys', 'sysl', 'smc', 'hvc')
# As thor-telemetry-no-access.py
IMM = re.compile(r'#0x(c[4-8][0-9a-f]|ae[0-9a-f]|af[0-9a-f]|f1[0-9a-f]|150[0-9a-f]|17a[0-9a-f]|3d[0-9a-f]|1[0-2]), lsl #16\b|'
                 r'#0x(c[4-8][0-9a-f]{5}|ae[0-9a-f]{5}|af[0-9a-f]{5}|f1[0-9a-f]{5}|150[0-9a-f]{5}|17a[0-9a-f]{5}|3d[0-9a-f]{5}|1[0-2][0-9a-f]{4})\b')
WORDS = 'native_legacy_stage native_legacy_gop_virtual native_legacy_gop_bytes native_legacy_copy_n native_legacy_gop_width native_legacy_gop_height native_thor_second'.split()
CALLS = ('PE_parse_boot_argn kauth_cred_get kauth_cred_getuid absolutetime_to_nanoseconds mach_absolute_time IOMalloc_internal IOFreeData '
         'KHEAP_DEFAULT KHEAP_DATA_PRIVATE bzero memset __stack_chk_fail __stack_chk_guard sysctl_register_oid sysctl__kern_children thor_shot_tick').split()
ALLOW = {'_' + w for w in WORDS + CALLS}

if not a.source_only:
    obj = a.paths[0]
    d = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', obj], capture_output=True, text=True)
    if d.returncode:
        raise SystemExit(f'objdump failed on {obj}: {d.stderr[-400:]}')
    funcs, syms, in_rel, cur = {}, set(), False, None
    for line in d.stdout.splitlines():
        if line.startswith('Relocation information'):
            in_rel = True; continue
        if in_rel:
            m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
            if m and m.group(4) != 'ADDEND':
                syms.add(m.group(5).strip())
            continue
        if m := re.match(r'^(\w+):$', line):
            cur = funcs.setdefault(m.group(1), [])
        elif (m := re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)) and cur is not None:
            cur.append((m.group(2), m.group(3), int(m.group(1), 16)))
    insns = [i[:2] for f in funcs.values() for i in f]
    ext = set()
    for s in syms:
        m = re.match(r'^l_(\w+)\$auth_ptr\$', s)
        s = '_' + m.group(1) if m else s
        if not re.match(r'^(ltmp\d+|l_\.str(\.\d+)?|lCPI\d+_\d+|l_\w*|__ZN12_GLOBAL__N_1\w*|__ZZ14thor_shot_tickE\w+|__TEXT\S*|__DATA\S*|\d+ \(.*\)|\(__\w+,__\w+\))$', s):
            ext.add(s)
    report(len(insns) > 200 and {'_sysctl_register_oid', '_kauth_cred_getuid', '_native_legacy_gop_virtual', '_native_thor_second'} <= ext, f'0 {obj}: {len(insns)} instructions, {len(ext)} symbols')
    bad = [(o, x) for o, x in insns if o in SYS]
    report(not bad, f'1a no system instruction: {bad[:4]}')
    bad = [(o, x) for o, x in insns if o in ('mov', 'movz', 'movk', 'movn') and IMM.search(x)]
    report(not bad, f'1b no MMIO-window immediate: {bad[:4]}')
    report(not ext - ALLOW, f'2 relocated symbols all allow-listed; refused: {sorted(ext - ALLOW)}')
    find = lambda part: [f for f in funcs if part in f]
    handler, rows = find('shotSysctl'), find('copyRows')
    h = funcs[handler[0]] if len(handler) == 1 else []
    uid = [i for i, (o, x, _) in enumerate(h) if o == 'bl' and x == '_kauth_cred_getuid']
    INDIRECT = ('blr', 'blraa', 'blrab', 'blraaz', 'blrabz', 'br', 'braa', 'brab', 'braaz', 'brabz')
    out = {i for i, (o, x, _) in enumerate(h) if o in INDIRECT or o in ('b', 'bl') and 'copyRows' in x}
    index = {at: i for i, (_, _, at) in enumerate(h)}

    def target(i):
        m = re.search(r'(?:^|\s)0x([0-9a-f]+)$', h[i][1])
        return index.get(int(m.group(1), 16)) if m else None

    def reach(start, stop=None):
        """Instructions that can run from start on; those behind stop only when another way leads there. The compiler's block order is not the
        order of execution, so addresses alone prove nothing."""
        seen, todo = set(), [start]
        while todo:
            i = todo.pop()
            if i is None or i >= len(h):
                raise SystemExit('FAIL: 3a a branch of the handler leaves it')
            if i in seen: continue
            seen.add(i); o, x, _ = h[i]
            if i == stop or o.startswith('ret') or o in INDIRECT and not o.startswith('bl') or o == 'b' and target(i) is None: continue
            if o == 'b' or o.startswith('b.') or o in ('cbz', 'cbnz', 'tbz', 'tbnz'): todo.append(target(i))
            if o != 'b': todo.append(i + 1)
        return seen
    ok, early, refused = False, None, None
    if len(uid) == 1 and h[uid[0] + 1][0] in ('cbz', 'cbnz') and h[uid[0] + 1][1].startswith('w0,'):
        test = uid[0] + 1
        early = reach(0, test) & out
        refused = reach(test + 1 if h[test][0] == 'cbz' else target(test)) & out   # the way taken when the uid is not 0
        ok = len(out) >= 3 and not early and not refused
    report(ok, f'3a handler: no copy-out on a way around the uid test ({early}) or after it failed ({refused}); copy-outs at {sorted(out)}')
    other = {f: n for f, c in funcs.items() if f not in handler and (n := sum(o in INDIRECT for o, x, _ in c))}
    report(len(rows) == 1 and other == {rows[0]: 1}, f'3b indirect calls outside the handler: {other}')

if not a.object_only:
    pkg = pathlib.Path(a.paths[-1])
    strip = lambda s: re.sub(r'//[^\n]*', '', re.sub(r'/\*.*?\*/', '', s, flags=re.S))
    cpp, head, log = (strip((pkg / n).read_text()) for n in ('ThorShot.cpp', 'ThorShot.h', 'BootLog.c'))
    code = cpp + head
    flat = ' '.join(code.split())
    words = ('IODeviceMemory', 'mapDeviceMemory', 'withPhysicalAddress', 'withAddressRange', 'IOMemoryDescriptor', 'IOMemoryMap', 'ml_io', 'ml_phys', 'pmap',
             'phystokv', 'IOMapPages', 'read32', 'write32', 'thor_fan_arb_phys', 'spmi', 'rpmh', 'tlmm', 'asm', 'dcache', '_physical', 'IOLock', 'lck_', 'b7_lock',
             'direct_snapshot', 'prepare_scanout', 'gSealed', 'sealed', 'memcpy', 'memmove', 'bcopy', 'copyout', 'EAGAIN', 'vm_offset_t', '%p', 'IOLog', 'printf')
    hits = [w for w in words if w.lower() in code.lower()]
    report(not hits, f'4a no device identifier, register accessor, lock, cache or library copy call: {hits}')
    lits = set(re.findall(r'0x[0-9a-fA-F]{5,}', code)) - {'0x544f4853', '0x41524742'}
    LOAD = 'thor_shot_load(bounce, reinterpret_cast<const volatile uint64_t *>(static_cast<uintptr_t>(s.va + at)), n);'
    rest = flat.replace(LOAD, '', 1)
    casts = re.findall(r'reinterpret_cast|const_cast|uintptr_t|\(\s*(?:const\s+)?(?:volatile\s+)?\w+\s*\*\s*\)', rest)
    report(LOAD in flat and not lits and not casts, f'4b one pointer from an integer, the picture, const volatile: {sorted(lits)} {casts}')
    stores = re.findall(r'\bnative_\w+(?:\[[^\]]*\])*\s*(?:=(?!=)|[-+|&^]=|\+\+|--)[^\n]*', cpp) + re.findall(r'(?:\+\+|--)\s*native_\w+', cpp)
    stores += re.findall(r'\brec->\w+(?:\[[^\]]*\])*\s*(?:=(?!=)|[-+|&^]=|\+\+|--)[^\n]*', cpp)
    # the record's pointer is named three times: declared, tested for presence, loaded into the const pointer
    stores += ['native_thor_second'] * (cpp.count('native_thor_second') != 3 or '&native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr' not in cpp)
    stores += [x for x in re.findall(r'__atomic_(?!load_n)\w+\([^;]*', cpp) if not re.match(r'__atomic_(exchange_n\(&state->busy, 1u|store_n\(&state->busy, 0u|store_n\(&gState, state),', x)]
    report(not stores and 'const thor_second_rec *rec = ' in cpp and cpp.count('thor_second_rec *') == 2, f'4c no store to a board word: {stores}')

    at = cpp.find('int shotSysctl('); body = ' '.join(cpp[cpp.find('{', at) + 1:cpp.find('\n}\n', at)].split())
    START = ('if (req->newptr) return EPERM; if (kauth_cred_getuid(kauth_cred_get()) != 0) return EPERM; '
             'State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE); if (!state) return ENOENT; ')
    report(at > 0 and body.startswith(START), '5a the handler refuses writes, then everyone but root, then the off state')
    ORDER = (START, '!thor_shot_source_ok(&s)) return ENXIO;', 'if (!req->oldptr) return SYSCTL_OUT(req, nullptr, thor_shot_total(&s));',
             'if (req->oldlen < req->oldidx || req->oldlen - req->oldidx < thor_shot_total(&s)) return ENOMEM;',
             'if (__atomic_exchange_n(&state->busy, 1u, __ATOMIC_ACQUIRE)) return EBUSY;', 'int error = SYSCTL_OUT(req, &h, sizeof h);',
             'if (!error) error = copyRows(req, s);', '__atomic_store_n(&state->busy, 0u, __ATOMIC_RELEASE); return error;')
    where = [body.find(x) for x in ORDER]
    report(-1 not in where and where == sorted(where) and all(body.count(x) == 1 for x in ORDER) and body.endswith(ORDER[-1]) and body.count('return') == 8,
           f'5b geometry, size reply, short buffer, busy, copy, release in order: {where}')
    outs = re.findall(r'SYSCTL_OUT\((?:[^()]|\([^()]*\))*\)', cpp)
    report(sorted(outs) == sorted(['SYSCTL_OUT(req, nullptr, thor_shot_total(&s))', 'SYSCTL_OUT(req, &h, sizeof h)', 'SYSCTL_OUT(req, bounce, n)']) and
           'oldfunc' not in code and code.count('copyRows(') == 2 and code.count('thor_shot_load(') == 2, f'5c the copy-outs: {outs}')
    OKBODY = ('if (!s->va || (s->va & 7u) || !s->width || !s->height || s->width > THOR_SHOT_MAX_SIDE || s->height > THOR_SHOT_MAX_SIDE) return 0; '
              'if (s->stride > THOR_SHOT_MAX_STRIDE || (s->stride & 7u) || s->stride < s->width * 4u) return 0; '
              'const uint64_t need = (uint64_t)s->stride * s->height; return need <= s->bytes && need <= UINT64_MAX - s->va; }')
    report(OKBODY in flat and '#define THOR_SHOT_MAX_SIDE 16384u' in head and '#define THOR_SHOT_MAX_STRIDE 65536u' in head and
           '#define THOR_SHOT_CHUNK 32768u' in head, '5d the geometry check and its limits')
    fill = re.search(r'thor_shot_fill\(.*?\{(.*?)\n\}', head, re.S)
    report(fill is not None and not re.search(r'\bva\b', fill.group(1)), '5e the header is filled without the address')

    kinds = re.findall(r'oid_kind = [^;]*', cpp)
    report(kinds == ['oid_kind = static_cast<int>(CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_MASKED | CTLFLAG_OID2)'] and
           not re.search(r'CTLFLAG_(WR|RW|ANYBODY|KERN)', code) and cpp.count('oid_descr = SHOT_STR(') == 2 and 'oid_version = SYSCTL_OID_VERSION' in cpp and
           cpp.count('sysctl_register_oid(') == 1 and 'for (int i = 0; i < 2; ++i) sysctl_register_oid(&o[i]);' in cpp, f'6 two read-only OID2 sysctls: {kinds}')
    t = cpp.find('extern "C" void thor_shot_tick(void) {'); tick = ' '.join(cpp[t:].split())
    GATE = ('extern "C" void thor_shot_tick(void) { if (gAsked) return; gAsked = true; uint64_t on = 0; '
            'if (!PE_parse_boot_argn("thor-shot", &on, sizeof on) || on != 1u) return; ')
    args = re.findall(r'PE_parse_boot_argn\("([^"]*)"', cpp)
    before = cpp[:t] if t > 0 else cpp
    report(tick.startswith(GATE) and args == ['thor-shot', 'sheng-fb-rotate'] and cpp.count('PE_parse_boot_argn') == 2 and
           'IOMallocZero' not in before and 'sysctl_register_oid' not in before and code.count('IOMallocZero(') == 1 and code.count('IOMallocData(') == 1 and
           'IOMallocData(THOR_SHOT_CHUNK)' in cpp, f'7a nothing without thor-shot=1: {args}')
    report(log.count('thor_shot_tick();') == 1 and '    if (&thor_shot_tick) thor_shot_tick();' in log, '7b BootLog.c calls the tick once')
print('thor-shot-no-access:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
raise SystemExit(1 if fails else 0)
