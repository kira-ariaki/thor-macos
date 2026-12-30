#!/usr/bin/env python3
"""T62 break tests of tools/thor-adsp-lock.py: mutated copies of the board sources, compiled for arm64e with the declarations of
package/tests/thor-adsp-host (no SDK, no kernel tree), must each make the proof FAIL; the unmutated copy must PASS. Linux or macOS.

  thor-adsp-lock-breaks.py [--cxx clang++] [--objdump llvm-objdump]
"""
import argparse, shutil, subprocess, sys, tempfile
from pathlib import Path
p = argparse.ArgumentParser()
p.add_argument('--cxx', default='clang++'); p.add_argument('--objdump', default='llvm-objdump')
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
A, B, V, T, H = ('package/' + n for n in ('AdspProbe.cpp', 'BatteryProbe.cpp', 'VideoProbe.cpp', 'ThorAdsp.cpp', 'ThorAdsp.h'))
ON = '#define THOR_ADSP_LOCK 1'
SHUT = 'void shutdownDsp(bool, bool) {thorRefuse(THOR_ADSP_KIND_START, 0);}'
ENDS = 'static_assert(kAdspBase + kAdspSize == 0xa2a80000,'
SMC = '__asm__ volatile("mov w0, #6\\n smc #0" ::: "x0", "memory");'
MUT = [   # name, file, old (once), new, the check that must fail
    ('lock off in AdspProbe.cpp', A, ON, '#define THOR_ADSP_LOCK 0', '1b'),
    ('start build switched on in the header', H, '#ifdef THOR_ADSP_START\n#if THOR_ADSP_START', '#define THOR_ADSP_START 1\n#ifdef THOR_ADSP_START\n#if THOR_ADSP_START', '5l'),
    ('gate5.sh sets the start build by itself', 'c4/gate5.sh', 'mkdir -p $T/thoradsp-host\n', 'mkdir -p $T/thoradsp-host; X=-DTHOR_ADSP_START=1\n', '5l'),
    ('lock off in BatteryProbe.cpp', B, ON, '#define THOR_ADSP_LOCK 0', '2a'),
    ('lock off in VideoProbe.cpp', V, ON, '#define THOR_ADSP_LOCK 0', '5a'),
    ('a shutdown call comes back', A, SHUT, 'void shutdownDsp(bool, bool) {' + SMC + '}', '5d'),
    ('the VPU shutdown comes back', V, 'void unloadFirmware(void *) {\n#if !THOR_ADSP_LOCK', 'void unloadFirmware(void *) {\n#if 1', '6a'),
    ('the store helper stores again', A, 'void wr(const Window &, uint64_t, uint32_t) {}', 'void wr(const Window &w, uint64_t at, uint32_t v) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = v;}', '5d'),
    ('sheng_adsp_probe falls through', A, '    s9u_aud_start();\n    return;\n#endif', '    s9u_aud_start();\n#endif', '5f'),
    ('start() runs', A, '    thorRefuse(THOR_ADSP_KIND_START, 0);\n    return false;\n#endif', '#endif', '5e'),
    ('sheng size of the carve-out', A, ('kAdspSize = THOR_ADSP_SIZE', ENDS), ('kAdspSize = 0x4680000', 'static_assert(true,'), '5h'),
    ('sheng size in the header', H, '#define THOR_ADSP_SIZE 0x4080000ull', '#define THOR_ADSP_SIZE 0x4680000ull', 'does not compile'),
    ('DSP thread started from sheng_adsp_probe', A, '    s9u_aud_start();\n    return;\n#endif', '    thread_t dsp = nullptr; kernel_thread_start(adspThread, nullptr, &dsp);\n    s9u_aud_start();\n    return;\n#endif', '5f'),
    ('send filter gone', A, 'if (!thor_adsp_send_ok(c->name, m.data, length)) {', 'if (false) {', '1e'),
    ('send filter on the caller\'s buffer', A, 'thor_adsp_send_ok(c->name, m.data, length)', 'thor_adsp_send_ok(c->name, static_cast<const uint8_t *>(data), length)', '5i'),
    ('input limit writes allowed', H, '#define THOR_ADSP_BM_USB_GET 0x32u', '#define THOR_ADSP_BM_USB_GET 0x33u', '7a'),
    ('thor-adsp=2 surveys', H, 'level == 1u ? THOR_ADSP_SURVEY', 'level <= 2u ? THOR_ADSP_SURVEY', '7b'),
    ('writable map', T, 'kIOMapInhibitCache | kIOMapReadOnly)', 'kIOMapInhibitCache)', '3e'),
    ('doorbell store in the survey', T, 'k[TA_RSC] = win32(rsc, 0);', 'k[TA_RSC] = win32(rsc, 0); *reinterpret_cast<volatile uint32_t *>(aoss.va + 0x24) = 0xffff;', '3c'),
    ('SMEM store in the survey', T, '        k[TA_SLAVE] = v.slave;', '        *reinterpret_cast<volatile uint32_t *>(smem.va + 64) = 1; k[TA_SLAVE] = v.slave;', '3c'),
    ('store into another module\'s words', T, 'k[TA_UP] = uptimeS();', 'k[TA_UP] = uptimeS(); native_thor_keys[0] = 1;', '3c'),
    ('SMEM allocation in the survey', T, '        k[TA_ITEMS] = v.items;', '        qcom_smem_alloc(&region, nullptr, 429, 344); k[TA_ITEMS] = v.items;', '3a'),
    ('another window', H, '#define THOR_ADSP_RSC_PHYS 0x17a20000ull', '#define THOR_ADSP_RSC_PHYS 0x408000ull', '3d'),
    ('secure call in the survey', T, 'k[TA_UP] = uptimeS();', 'k[TA_UP] = uptimeS(); ' + SMC, '3b'),
]
UFS, POFF, SMCCC = 'drivers/ShengUfs/NativeUfs.cpp', 'drivers/ShengUfs/BootPoff.h', 'drivers/Ath12kWifi/deps/linux/include/linux/arm-smccc.h'
# The driver submodules are not in this repository: stand-ins with the secure calls as the the Mac build host tree has them.
FILES = {
    UFS: 'static void bs48Reset (void)\n{\n  register uint64_t x0 __asm__ ("x0") = 0x84000009ULL;\n  __asm__ volatile ("smc #0" : "+r" (x0));\n}\n'
         'static int64_t poffPsci (uint32_t fid)\n{\n  register uint64_t x0 __asm__ ("x0") = fid;\n  __asm__ volatile ("smc #0" : "+r" (x0));\n  return x0;\n}\n'
         'static const s9u_poff_ops gPoffOps = {poffSync, poffBegin, poffMark, poffPsci};\n',
    POFF: 'enum { S9uPoffOff = 0x84000008u, S9uPoffReset = 0x84000009u };\nstatic void run(ops *o) {\n  (void)o->psci(S9uPoffOff);\n  (void)o->psci(S9uPoffReset);\n}\n',
    SMCCC: '#define SMCCC_SMC_INST "smc #0"\n',
}
MUT += [
    ('NativeUfs.cpp makes another secure call', UFS, '= 0x84000009ULL', '= 0x42000205ULL', '6c'),
    ('poffPsci called with a number', UFS, 'static const s9u_poff_ops', 'static void more (void) {poffPsci (0x42000205u);}\nstatic const s9u_poff_ops', '6c'),
    ('BootPoff.h: another function number', POFF, 'S9uPoffOff = 0x84000008u', 'S9uPoffOff = 0x42000205u', '6c'),
    ('a driver uses the smc macro', UFS, 'static void bs48Reset', 'static const char *k = SMCCC_SMC_INST;\nstatic void bs48Reset', '6d'),
    ('a secure call in another driver file', POFF, 'static void run', 'static void hv(void) {__asm__ volatile ("hvc #0");}\nstatic void run', '6b'),
]
MUT += [(f'{f}: secure calls compiled in again', f'package/{f}', '#define THOR_ADSP_LOCK 1', '#define THOR_ADSP_LOCK 0', '5a')
        for f in ('FingerprintProbe.cpp', 'QcomDevAuth.cpp', 'ShengDevauthProbe.cpp')]
MUT += [(f'{f}: the gate around the call is gone', f'package/{f}', '(void)x7;\n', '(void)x7;\n__asm__ volatile("smc #0");\n', '6b')
        for f in ('FingerprintProbe.cpp', 'QcomDevAuth.cpp', 'ShengDevauthProbe.cpp')]
W = ('-Wno-everything',)


def run(work):
    objects = work / 'obj'
    objects.mkdir(exist_ok=True)
    for n in ('AdspProbe', 'BatteryProbe', 'ThorAdsp'):
        r = subprocess.run([a.cxx, '-target', 'arm64e-apple-macos14', '-ffreestanding', '-nostdlibinc', '-isystem', str(work / 'package/tests/thor-adsp-host/libc'),
                            '-I', str(work / 'package/tests/thor-adsp-host'), '-O2', '-std=gnu++2b', '-fno-exceptions', '-fno-rtti', *W, '-c', str(work / f'package/{n}.cpp'),
                            '-o', str(objects / f'{n}.o')], capture_output=True, text=True)
        if r.returncode: return 1, ['does not compile: ' + next((l.split('error: ')[1] for l in r.stderr.splitlines() if 'error: ' in l), '?')]
    r = subprocess.run([sys.executable, str(root / 'tools/thor-adsp-lock.py'), '--objdump', a.objdump, '--root', str(work), '--objects', str(objects)], capture_output=True, text=True)
    return r.returncode, [l[6:] for l in r.stdout.splitlines() if l.startswith('FAIL: ')] or r.stdout[-200:] + r.stderr[-300:]


bad = 0
with tempfile.TemporaryDirectory() as d:
    work = Path(d)
    for n in ('package', 'drivers', 'scripts', 'c4'): shutil.copytree(root / n, work / n, symlinks=True)
    for n in ('board.toml', 'porting.toml'): shutil.copy(root / n, work / n)
    rc, out = run(work)
    print(f'{"OK  " if rc == 0 else "BAD "} baseline without the driver submodules passes ({out if rc else "all checks"})')
    bad += rc != 0
    for f, text in FILES.items():
        (work / f).parent.mkdir(parents=True, exist_ok=True); (work / f).write_text(text)
    rc, out = run(work)
    print(f'{"OK  " if rc == 0 else "BAD "} baseline passes ({out if rc else "all checks"})')
    bad += rc != 0
    for name, f, old, new, check in MUT:
        text = (work / f).read_text()
        edits = [(old, new)] if isinstance(old, str) else list(zip(old, new))
        if any(text.count(o) != 1 for o, _ in edits):
            print(f'BAD  {name}: {[text.count(o) for o, _ in edits]} matches'); bad += 1; continue
        mutant = text
        for o, n in edits: mutant = mutant.replace(o, n)
        (work / f).write_text(mutant)
        rc, out = run(work)
        (work / f).write_text(text)
        ok = rc == 1 and isinstance(out, list) and any(l.startswith(check) for l in out)
        bad += not ok
        print(f'{"CAUGHT" if ok else "MISSED"} {name}: ' + (' | '.join(l[:70] for l in out[:3]) if isinstance(out, list) else str(out)))
print(f'thor-adsp-lock-breaks: {len(MUT)} break tests, {bad} not as expected')
sys.exit(1 if bad else 0)
