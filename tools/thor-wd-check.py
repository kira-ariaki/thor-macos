#!/usr/bin/env python3
"""T60 thor-wd, kernel side (blocking step of gate5). thor-wd-check.py --objdump O THORWATCHDOG_O NATIVEUFS_LATE_O PACKAGE_DIR NATIVEUFS_CPP PATCH
  1 ThorWatchdog.o: no smc/hvc and no system-register, cache or TLB instruction; no MMIO-window immediate; symbols allow-listed; no ubsan call
  2 ThorWatchdog.cpp: one mapping, after thor_wd_page_bad; one store through it, the heartbeat word, after the magic and nonce test
  3 the default path: native_thor_wd_hold has two callers, each only able to drop a limit when it returns nonzero; it returns nonzero only
    after limits(1) or limits(thor_wd_hold(..)); no limit constant changed; the guard, the fan and the power-off do not name thor-wd
  4 the loader patch carries this ThorWd.h
"""
import argparse, pathlib, re, subprocess, sys
p = argparse.ArgumentParser(); p.add_argument('--objdump', default='llvm-objdump'); p.add_argument('paths', nargs=5)
a = p.parse_args()
obj, ufs, pkg, ucpp, patch = a.paths
pkg = pathlib.Path(pkg); fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print('PASS' if ok else 'FAIL', text)
def dis(o):
    d = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', o], capture_output=True, text=True)
    if d.returncode: raise SystemExit(d.stderr[-300:])
    return d.stdout
t = dis(obj)
ins = re.findall(r'^\s+[0-9a-f]+:\t(\S+)\t?(.*)$', t, re.M)
bad = [(o, x) for o, x in ins if o in ('smc', 'hvc', 'msr', 'dc', 'ic', 'at', 'tlbi', 'sys', 'sysl') or (o == 'mrs' and not x.upper().endswith('TPIDR_EL1'))]
report(len(ins) > 150 and not bad, f'1a {len(ins)} instructions, no smc or system instruction: {bad[:3]}')
IMM = re.compile(r'#0x(c[4-8][0-9a-f]|ae[0-9a-f]|af[0-9a-f]|f1[0-9a-f]|150[0-9a-f]|17a[0-9a-f]|3d[0-9a-f]|1[0-2]), lsl #16\b|#0x(c[4-8]|ae|af|f1|3d)[0-9a-f]{5}\b')
bad = [(o, x) for o, x in ins if o.startswith('mov') and IMM.search(x)]
report(not bad, f'1b no MMIO-window immediate: {bad[:3]}')
syms = {s.strip() for s in re.findall(r'^[0-9a-f]{8} (?:True|False) +\S+ +(?:True|False) +\S+ +\S+ +(.*)$', t, re.M)}
syms = {re.sub(r'^l_(\w+)\$auth_ptr\$.*', r'_\1', s) for s in syms}
ext = {s for s in syms if s.startswith('_') and not re.match(r'__ZL|__ZN12_GLOBAL__N_1|__ZZN12_GLOBAL__N_1|__ZZL\d+thor_wd_in_(?:dram|carveout)y|__TEXT|__DATA', s)}
ALLOW = set('''_native_thor_wd _native_thor_wd_hold _thor_wd_probe _gPhysBase _arm_vm_outside_range _pmap_valid_page _boot_progress_panic_text _boot_log_state
 _boot_log_rounds _PE_boot_args _PE_parse_boot_argn _absolutetime_to_nanoseconds _mach_absolute_time _thread_set_thread_name _current_thread _thread_deallocate
 _kernel_thread_start _IOLog _IOSleep _PAGE_SHIFT_CONST _memset _bzero ___stack_chk_fail ___stack_chk_guard _kernel_task __ZN18IOMemoryDescriptor16withAddressRangeEyyjP4task
 __ZN18IOMemoryDescriptor3mapEj'''.split())
report(bool(ext) and not ext - ALLOW, f'1c {len(ext)} external symbols, refused: {sorted(ext - ALLOW)}')
report('ubsan' not in t, '1d no ubsan call')
# The compiler compares both names byte by byte (no string in the payload for thor-wdl): the letters appear in order as cmp immediates.
i = t.index('_thor_wd_probe:'); probe = t[i:t.index('wdThread', i)]
seq = ''.join(chr(int(x, 16)) if 32 <= int(x, 16) < 127 else '.' for x in re.findall(r'cmp\tw\d+, #(0x[0-9a-f]+)', probe))
report('thor-wd.' in seq and 'thor-wdl.' in seq or b'thor-wdl\0' in pathlib.Path(obj).read_bytes(), f'1e thor_wd_probe looks for thor-wd and thor-wdl: {seq[:24]!r}')
strip = lambda s: re.sub(r'//[^\n]*', '', s)
src = strip((pkg / 'ThorWatchdog.cpp').read_text())
st = re.findall(r'\*word\([^)]*\) = [^;=]*;', src)
order = [src.find(x) for x in ('thor_wd_page_bad(', 'withAddressRange(', '!= THOR_WD_MAGIC', '!= gNonce', 'if (bad) {', '*word(THOR_WD_P_HB) = hb;')]
report(st == ['*word(THOR_WD_P_HB) = hb;'] and src.count('withAddressRange(') == 1 and src.count('->map(') == 1 and 'if (!bad) {' in src and order == sorted(order) and order[0] > 0,
       f'2 one mapping, one store after the checks: {st}')
n = strip(pathlib.Path(ucpp).read_text()); b = strip((pkg / 'ThorBdsi.cpp').read_text())
users = sorted(f.name for f in pkg.iterdir() if f.suffix in ('.c', '.cpp', '.h') and 'native_thor_wd_hold' in strip(f.read_text(errors='replace')))
report(users == ['ThorBdsi.cpp', 'ThorWatchdog.cpp'] and n.count('native_thor_wd_hold ()') == 1 and b.count('native_thor_wd_hold()') == 1, f'3a callers: {users} and NativeUfs.cpp')
report('if (gBs48Published && native_thor_wd_hold && native_thor_wd_hold ()) {' in n and n.count('gBs48Hold = 1') == 2 and
       'kBs48Limit = 1000, kBs48LimitPublished = 1300,' in n and '_native_thor_wd_hold' in dis(ufs), '3b bs48: 1000 s / 1300 s, held only when published and native_thor_wd_hold() != 0')
report('if (!gUndoGiven && k[TB6_UNDO_AT] && &native_thor_wd_hold && native_thor_wd_hold()) k[TB6_UNDO_AT] = 0u;' in b and b.count('gUndoAt = 570u;') == 1 and
       b.count('k[TB6_UNDO_AT] = ') == 2, '3c bottom panel: 570 s, dropped only when native_thor_wd_hold() != 0 and thor-b6-undo-at is absent')
report(re.findall(r'\blimits\(([^;]*)\);', src) == ['1', 'thor_wd_hold(b.loader, 0u)'] and 'if (!w[TW_HOLD] && thor_wd_hold(THOR_WD_HB, w[TW_SEEN])) {' in src and
       src.count('TW_HOLD]') == 3, '3d the hold word follows thor_wd_hold only')
named = [f for f in ('ThorThermalGuard.cpp', 'ThorThermalGuard.h', 'ThorFan.cpp', 'ThorFan.h', 'ThermalProbe.cpp', 'ThermalLevel.cpp') if re.search('thor.?wd', (pkg / f).read_text(), re.I)]
report(not named, f'3e thermal guard, fan and thermal probe do not name thor-wd: {named}')
want = (pkg / 'ThorWd.h').read_text()
m = re.search(r'^\+\+\+ b/DarwinBootPkg/Driver/ThorWd\.h\n@@[^\n]*\n((?:\+[^\n]*\n)+)', pathlib.Path(patch).read_text(), re.M)
report(bool(m) and ''.join(l[1:] + '\n' for l in m[1].splitlines()) == want, '4 the loader patch has the same ThorWd.h')
print('thor-wd-check:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
sys.exit(1 if fails else 0)
