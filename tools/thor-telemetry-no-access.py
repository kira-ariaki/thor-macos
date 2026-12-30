#!/usr/bin/env python3
"""T59 kern.thor_telemetry: proof that ThorTelemetry.o touches no device. Fails closed. Blocking step of gate5.

On ThorTelemetry.o (llvm-objdump --macho -d -r):
  1. no msr/dc/ic/at/tlbi/sys instruction, no mrs except TPIDR_EL1 (current_thread) and no MMIO-window immediate;
  2. every relocated external symbol is on the allow-list: kernel time, lock, thread, sysctl and copy calls, the board's record words, and
     three read-only accessors (native_adreno_fences, native_legacy_frame_times, native_thermal_level_published).
On the sources (ThorTelemetry.cpp, ThorTelemetryFill.h, ThorTelemetryBatt.h, ThorTelemetry.h):
  3. no device identifier, no register accessor, no boot argument, no integer cast to a pointer, no hex literal of 5+ digits but the
     header's constants; no store to a native_* word;
  4. the sysctl is CTLFLAG_RD without CTLFLAG_WR / ANYBODY, has OID2, oid_descr and oid_version, refuses newptr first; every copy-out is
     SYSCTL_OUT of the whole structure; no %p; the tick returns before THOR_TELE_START_MS (60000) ahead of any allocation.
GPU registers: none is read (the owner's approval of 2026-12-21 for thor-tele-gpu=1 is not used: the busy counter needs register writes first).
  thor-telemetry-no-access.py --objdump llvm-objdump THORTELEMETRY_O PACKAGE_DIR      (--source-only PACKAGE_DIR: 3 and 4 alone)
"""
import argparse, pathlib, re, subprocess
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump'); p.add_argument('--source-only', action='store_true'); p.add_argument('paths', nargs='+')
a = p.parse_args()
fails = 0


def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')


SYS = ('msr', 'dc', 'ic', 'at', 'tlbi', 'sys', 'sysl')
# As thor-second-no-write.py, with the GPU / GMU window 0x03d00000-0x03dfffff.
IMM = re.compile(r'#0x(c[4-8][0-9a-f]|ae[0-9a-f]|af[0-9a-f]|f1[0-9a-f]|150[0-9a-f]|17a[0-9a-f]|3d[0-9a-f]|1[0-2]), lsl #16\b|'
                 r'#0x(c[4-8][0-9a-f]{5}|ae[0-9a-f]{5}|af[0-9a-f]{5}|f1[0-9a-f]{5}|150[0-9a-f]{5}|17a[0-9a-f]{5}|3d[0-9a-f]{5}|1[0-2][0-9a-f]{4})\b')
WORDS = ('native_thermal_info native_thermal_mc native_thermal_now native_thermal_peak native_thermal_lmh native_thermal_limit native_cpufreq_gov '
         'native_thor_perf native_gpu_power_stage native_gpu_perf_vote native_gpu_restart native_gpu_dcvs native_gpu_dcvs_windows native_thor_fan '
         'native_thor_guard native_legacy_swapstat native_thor_second native_battery_stats native_battery_raw native_charger_stats '
         'native_thor_batt').split()
CALLS = ('native_thermal_level_published native_adreno_fences native_legacy_frame_times sheng_cpu_idle_mach ml_get_cpu_number '
         'kernel_thread_start_priority thread_deallocate thread_set_thread_name current_thread absolutetime_to_nanoseconds mach_absolute_time '
         'IOSleep IOLockAlloc IOLockLock IOLockUnlock IOLockSleep IOLockWakeup lck_mtx_lock lck_mtx_unlock lck_mtx_sleep thread_wakeup_prim '
         'IOMalloc_internal IOFree_internal IOMallocZero IOFree IOFree_external IOMalloc_external KHEAP_DEFAULT kalloc_ext kfree_ext memset memcpy '
         'bzero __stack_chk_fail __stack_chk_guard sysctl_register_oid sysctl__kern_children thor_telemetry_tick').split()
ALLOW = {'_' + w for w in WORDS + CALLS}

if not a.source_only:
    if len(a.paths) != 2:
        raise SystemExit('usage: OBJECT PACKAGE_DIR')
    obj = a.paths[0]
    d = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', obj], capture_output=True, text=True)
    if d.returncode:
        raise SystemExit(f'objdump failed on {obj}: {d.stderr[-400:]}')
    insns, syms, in_rel = [], set(), False
    for line in d.stdout.splitlines():
        if line.startswith('Relocation information'):
            in_rel = True; continue
        if in_rel:
            m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
            if m and m.group(4) != 'ADDEND':
                syms.add(m.group(5).strip())
            continue
        m = re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)
        if m:
            insns.append((m.group(2), m.group(3)))
    ext = set()
    for s in syms:
        m = re.match(r'^l_(\w+)\$auth_ptr\$', s)
        s = '_' + m.group(1) if m else s
        if not re.match(r'^(ltmp\d+|l_\.str(\.\d+)?|lCPI\d+_\d+|l_\w*|__ZN12_GLOBAL__N_1\w*|__ZL\w+|__TEXT\S*|__DATA\S*|\d+ \(.*\))$', s):
            ext.add(s)
    report(len(insns) > 300 and '_native_adreno_fences' in ext and '_sysctl_register_oid' in ext, f'0 {obj}: {len(insns)} instructions, {len(ext)} symbols')
    bad = [(o, x) for o, x in insns if o in SYS or (o == 'mrs' and not x.upper().endswith('TPIDR_EL1'))]
    report(not bad, f'1a no system instruction: {bad[:4]}')
    bad = [(o, x) for o, x in insns if o in ('mov', 'movz', 'movk', 'movn') and IMM.search(x)]
    report(not bad, f'1b no MMIO-window immediate: {bad[:4]}')
    report(not ext - ALLOW, f'2 relocated symbols all allow-listed; refused: {sorted(ext - ALLOW)}')

pkg = pathlib.Path(a.paths[-1])
strip = lambda s: re.sub(r'//[^\n]*', '', re.sub(r'/\*.*?\*/', '', s, flags=re.S))
cpp, fill, batt, head = (strip((pkg / n).read_text()) for n in ('ThorTelemetry.cpp', 'ThorTelemetryFill.h', 'ThorTelemetryBatt.h', 'ThorTelemetry.h'))
code = cpp + fill + batt + head
words = ('IODeviceMemory', 'mapDeviceMemory', 'withPhysicalAddress', 'withAddressRange', 'IOMemoryDescriptor', 'IOMemoryMap', 'ml_io', 'ml_phys',
         'pmap', 'phystokv', 'IOMapPages', 'read32', 'write32', 'gpuRd', 'gmuWr', 'gColdDevice', 'kGmuReg', 'thor_fan_arb_phys', 'spmi', 'rpmh',
         'tlmm(', 'asm', 'PE_parse_boot_argn', 'thor-tele-gpu', 'uintptr_t', 'vm_offset_t', '%p')
# The one permitted 'spmi': ThorFan's error word in memory (T57), read once by this exact statement.
FAN_ERR = 'in.fan.err = f[TF_SPMI_ERR];'
named = code.replace(FAN_ERR, '', 1)
hits = [w for w in words if w.lower() in named.lower()]
report(not hits, f'3a no device identifier, register accessor or boot argument: {hits}')
lits = set(re.findall(r'0x[0-9a-fA-F]{5,}', code)) - {'0x544c4554', '0xffffffff', '0xffffffffffffffff'}
casts = re.findall(r'reinterpret_cast|\(\s*(?:const\s+)?volatile[^)]*\*\s*\)', code)
report(not lits and not casts, f'3b no address literal or pointer cast: {sorted(lits)} {casts}')
stores = re.findall(r'\bnative_\w+(?:\[[^\]]*\])*\s*(?:=(?!=)|[-+|&^]=|\+\+|--)[^\n]*', cpp) + re.findall(r'__atomic_store_n\(&native\w*', cpp)
stores += [m for m in re.findall(r'volatile u?int32_t \*(?!f = native_thor_fan;|g = native_thor_guard;)\w+ = [^;]*', cpp)]
report(not stores, f'3c no store to a board word: {stores}')
kinds = re.findall(r'oid_kind = [^;]*', cpp)
report(len(kinds) == 1 and 'CTLFLAG_RD ' in kinds[0] and 'CTLFLAG_OID2' in kinds[0] and not re.search(r'CTLFLAG_(WR|RW|ANYBODY)', code) and
       'oid_descr = ' in cpp and 'oid_version = SYSCTL_OID_VERSION' in cpp and cpp.count('sysctl_register_oid(') == 1, f'4a read-only OID2 sysctl: {kinds}')
h = cpp.find('int teleSysctl('); body = cpp[cpp.find('{', h) + 1:cpp.find('\n}\n', h)]
outs = re.findall(r'SYSCTL_OUT\([^)]*\)', cpp)
report(h > 0 and body.lstrip().startswith('if (req->newptr) return EPERM;') and len(outs) == 2 and set(outs) == {'SYSCTL_OUT(req, &t, sizeof t)'} and
       'if (plan < 0) return ENOMEM;' in body and 'copyout' not in cpp, f'4b writes refused first, whole-structure copy-out only: {outs}')
t = cpp.find('extern "C" void thor_telemetry_tick(void) {'); tick = cpp[t:]
report(t > 0 and '#define THOR_TELE_START_MS 60000u' in fill and
       0 < tick.find('if (now < THOR_TELE_START_MS) return;') < tick.find('IOMallocZero') and cpp.count('IOMallocZero(') == 1, '4c nothing before uptime 60 s')
print('thor-telemetry-no-access:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
raise SystemExit(1 if fails else 0)
