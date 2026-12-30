#!/usr/bin/env python3
"""T63: build and run package/ThorSyncTests.cpp with the second instance's own methods cut out of NativeLegacyDisplay.cpp, and check in the
source that kickSecond asks readySecond before it touches the buffer and lets go of the buffer's gate on every way out.
  tools/thor-sync-test.py --gop <GopFramebuffer dir> [--board .] [--cxx g++] [--std c++17]"""
import argparse, os, re, subprocess, sys, tempfile
ap = argparse.ArgumentParser()
ap.add_argument('--gop', required=True); ap.add_argument('--board', default='.'); ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17')
a = ap.parse_args()
s = open(os.path.join(a.gop, 'NativeLegacyDisplay.cpp')).read()


def cut(start, end):
    i = s.index(start); return s[i:s.index(end, i)].replace('__attribute__((noinline)) ', '')


inc = (cut("    // T63: the fence wait and the buffer's gate", '    __attribute__((noinline)) void startSecondKick() {') + cut('    void stopSecondKick() {', '    __attribute__((noinline)) void kickSecond() {') +
       cut('    __attribute__((noinline)) void cancelSecond() {', 'public:'))
k = re.sub(r'//[^\n]*', '', cut('    __attribute__((noinline)) void kickSecond() {', '    // T50: the second instance\'s surface check (validateSwap'))
r = k.find('if(!readySecond(request,surface!=nullptr))return;')
after = k[r + 50:k.find('secondObserved(NLS_EV_COPY,stored,kind);')]
bad = [l.strip() for l in after.splitlines() if 'return' in l and 'secondObserved(NLS_EV_FAIL,' not in l]
v = cut('bool validateSecondRequest(', '    // T54: the request\'s dirty region')
ev = re.sub(r'//[^\n]*', '', open(os.path.join(a.board, 'package/ThorSecond.cpp')).read())
t74 = ev[ev.index('int fenceMsSysctl('):ev.index('\n}  \n', ev.index('int fenceMsSysctl('))]   # the two handlers and their registration
leave = 'if (event == THOR_SECOND_EV_COPY || event == THOR_SECOND_EV_FAIL) thor_second_gate_leave(rec->sy, THOR_SECOND_IN_COPY);'
cop = ev.find('thor_second_apply(rec->k, event, a, b);')
bm = open(os.path.join(a.board, 'package/ThorBmem.cpp')).read()
checks = {
    'kickSecond asks readySecond once, before any store, map or copy': r > 0 and k.count('readySecond(') == 1 and not re.search(r'fill_pixels|->map\(|nls_copy_rect|nls_clear|flush_dcache', k[:r]),
    f'every return between the gate and the copy event reports a failure {bad}': r > 0 and not bad and after.count('return') == 4,
    'a swap taken at validation captures its fence there': "if(!ok)secondCurrent=false;else captureSecond(bytes);return ok;" in v,
    'the board counts the copy, lets go of the gate, then wakes the blit': 0 < cop < ev.find(leave) < ev.find('if (event == THOR_SECOND_EV_COPY) thor_bmem_b7_notify();'),
    'the blit thread uses the gate': 'b7Wait, b7Enter, b7Leave};' in bm and 'thor_second_gate_try(rec->sy, THOR_SECOND_IN_BLIT, TSY_BHOLD, TSY_BMAX, waited, force)' in bm,
    'legacy-second-excl defaults to 1': 'uint32_t excl = 1u;' in ev and 'PE_parse_boot_argn("legacy-second-excl", &excl, sizeof excl);' in ev and 'rec->sy[TSY_EXCL] = excl != 0u;' in ev,
    'T74, T75: the board passes the limit, probe and recheck events on': 'if (event >= THOR_SECOND_EV_GATE && event <= THOR_SECOND_EV_RECHECK) {' in ev,
    'T75: the source is hashed once, after the map and before any row is read or stored; the copied swap is kept or retired, once, last':
        re.search(r'\n +armRecheck\(source,surface,fk==NLS_FMT_B3A8\?pl\.off0:0,fk==NLS_FMT_B3A8\?pl\.st0:sourceStride,plan\.src,fk==NLS_FMT_HALF\?8u:4u\);', k) is not None and k.count('armRecheck(') == 1 and k.find('memory->map(') < k.find('armRecheck(') < min(k.find(x) for x in ('flush_dcache64(', 'convertHalfRows(', 'nls_blit_scaled(', 'nls_copy_rect(', 'nls_clear_outside(')) and
        re.search(r'nls_fnv1a\(out,outBytes,secondStride,width,height\),secondCopies\);\s*if\(surface && holdSecond\(request\)\)return;\s*retireSecond\(request\);\s*\}\s*$', k) is not None and k.count('retireSecond(') == 1,
    'T74: the sysctls are registered once, after the display runs': ev.count('registerSysctls(rec);') == 1 and ev.find('__atomic_store_n(&k[TS_STATE], 2u, __ATOMIC_RELEASE);') < ev.find('registerSysctls(rec);') < ev.find('} while (false);'),
}
fail = 0
for n, ok in checks.items():
    print('PASS:' if ok else 'FAIL:', n); fail += not ok
with tempfile.TemporaryDirectory() as d:
    open(os.path.join(d, 'second-sync-methods.inc'), 'w').write(inc)
    open(os.path.join(d, 'second-sysctl.inc'), 'w').write(t74)
    exe = os.path.join(d, 't')
    c = subprocess.run([a.cxx, '-std=' + a.std, '-O2', '-Wall', '-Wextra', '-Werror', '-Wno-address', '-pthread', '-I', d, '-I', os.path.join(a.board, 'package'), '-I', a.gop,
                        os.path.join(a.board, 'package/ThorSyncTests.cpp'), '-o', exe], capture_output=True, text=True)
    if c.returncode:
        print(c.stderr[-3500:]); print('thor-sync-test: COMPILE FAIL'); sys.exit(2)
    t = subprocess.run([exe], capture_output=True, text=True, timeout=300)
    print(t.stdout, end=''); fail += t.returncode != 0
print('thor-sync-test:', 'FAIL' if fail else 'PASS'); sys.exit(1 if fail else 0)
