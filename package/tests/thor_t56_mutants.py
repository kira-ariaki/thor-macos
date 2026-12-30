#!/usr/bin/env python3
"""T56 hand mutants: each one edit in a header the host tests include; every mutant must make its test binary fail (killed).
Run from the board root:  python3 package/tests/thor_t56_mutants.py [--gop <GopFramebuffer dir>] [--cxx g++] [--cc gcc]
"""
import argparse, os, shutil, subprocess, sys, tempfile
ap = argparse.ArgumentParser()
ap.add_argument('--gop', default=None)
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++'))
ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
a = ap.parse_args()
ROOT = os.path.abspath('.')
P = os.path.join(ROOT, 'package')

# (file, old, new, test)   test: btm / bmem / second / gop
M = [
    # part 4: touch map, HID packing and descriptor
    ('ThorBtm.h', 'unsigned a = y, b = THOR_BTM_NAT_W - 1u - x;', 'unsigned a = x, b = THOR_BTM_NAT_W - 1u - y;', 'btm'),
    ('ThorBtm.h', 'unsigned a = y, b = THOR_BTM_NAT_W - 1u - x;', 'unsigned a = y, b = x;', 'btm'),
    ('ThorBtm.h', 'if (map & 1u) a = THOR_BTM_VIEW_W - 1u - a;', 'if (map & 1u) a = THOR_BTM_VIEW_H - 1u - a;', 'btm'),
    ('ThorBtm.h', 'if (y >= THOR_BTM_NAT_H) y = THOR_BTM_NAT_H - 1u;', '', 'btm'),
    ('ThorBtm.h', 'return v >= size - 1u ? THOR_BTM_HID_MAX : (v * THOR_BTM_HID_MAX + (size - 1u) / 2u) / (size - 1u);',
     'return v >= size - 1u ? THOR_BTM_HID_MAX : (v * THOR_BTM_HID_MAX) / size;', 'btm'),
    ('ThorBtm.h', 'f[0] = (uint8_t)(pass ? 2u : 3u);', 'f[0] = (uint8_t)(pass ? 0u : 3u);', 'btm'),
    ('ThorBtm.h', 'const unsigned down = s->active & 0x1fu, lifted = *prev_mask & ~down & 0x1fu;', 'const unsigned down = s->active & 0x1fu, lifted = 0u;', 'btm'),
    ('ThorBtm.h', 'f[4] = (uint8_t)Y; f[5] = (uint8_t)(Y >> 8);', 'f[4] = (uint8_t)(Y >> 8); f[5] = (uint8_t)Y;', 'btm'),
    ('ThorBtm.h', '    THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC\n',
     '    THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC\n', 'btm'),
    ('ThorBtm.h', 'static inline unsigned thor_btm_hw_mode(unsigned mode) {return mode == 4u ? 3u : mode;}',
     'static inline unsigned thor_btm_hw_mode(unsigned mode) {return mode;}', 'btm'),
    # part 3: cap, event wait, timeout
    ('ThorBmem.h', 'if (hz > THOR_BMEM_B7_HZ_MAX) hz = THOR_BMEM_B7_HZ_MAX;', '', 'bmem'),
    ('ThorBmem.h', 'return (1000000u + hz - 1u) / hz;', 'return 1000000u / hz;', 'bmem'),
    ('ThorBmem.h', 'if (n == last_n || !n) return THOR_BMEM_B7_IDLE_MS;', 'if (n == last_n || !n) return 1000u;', 'bmem'),
    ('ThorBmem.h', 'return ms ? ms : 1u;', 'return ms;', 'bmem'),
    ('ThorBmem.h', 'if (woken) {w[B7W_WAKES] = w[B7W_WAKES] + 1u; if (lat > w[B7W_MAX_LAT]) w[B7W_MAX_LAT] = lat;} else w[B7W_TMOS] = w[B7W_TMOS] + 1u;',
     'if (woken) {w[B7W_WAKES] = w[B7W_WAKES] + 1u;} else w[B7W_TMOS] = w[B7W_TMOS] + 1u;', 'bmem'),
    ('ThorBmem.h', '            if (!io->wait) {slept_at = t0;', '            if (io->wait) {slept_at = t0;', 'bmem'),
    ('ThorBmem.h', 'return n != 0u && n != last_n && (!blitted || now_us - last_us >= (min_us ? min_us : THOR_BMEM_B7_MIN_US));',
     'return n != 0u && n != last_n;', 'bmem'),
    # part 2: pacing
    ('ThorSecond.h', 'if (us < 64000u) return (unsigned)(us / 2000u);', 'if (us < 64000u) return (unsigned)(us / 2048u);', 'second'),
    ('ThorSecond.h', '    if (!n) return 0u;\n    const uint64_t want = ((uint64_t)n * pct + 99u) / 100u;', '    if (!n) return 0u;\n    const uint64_t want = ((uint64_t)n * pct) / 100u;', 'second'),
    ('ThorSecond.h', '    } else if (event == THOR_SECOND_EV_RETIRE && a) {', '    } else if (event == THOR_SECOND_EV_RETIRE) {', 'second'),
    ('ThorSecond.h', 'p[TSP_W_MAX] = p[TSP_MAXI] / 1000u; p[TSP_MAXI] = 0u;', 'p[TSP_W_MAX] = p[TSP_MAXI] / 1000u;', 'second'),
    ('ThorSecond.h', '        if (b) {p[TSP_SYNC] = p[TSP_SYNC] + 1u; return;}', '        if (b) {p[TSP_SYNC] = p[TSP_SYNC] + 1u;}', 'second'),
    ('ThorSecond.h', '    if (!p || !win_n || !p[TSP_W_SEQ]) return;', '    if (!p || !win_n) return;', 'second'),
]
GM = [
    # part 1: the defer gate (NativeLegacySecond.h, second-instance.c); T58 removed the HiDPI entry and its four mutants
    ('NativeLegacySecond.h', 'static inline int nls_defer_ok(int secondary, unsigned arg, int has_timer) {return secondary && arg != 0u && has_timer;}',
     'static inline int nls_defer_ok(int secondary, unsigned arg, int has_timer) {return arg != 0u && has_timer;}', 'gop'),
]

def build_run(kind, src_root, gop_root):
    exe = os.path.join(tempfile.gettempdir(), f't56mut-{kind}-{os.getpid()}')
    if kind == 'gop':
        cmd = [a.cc, '-std=c11', '-Wall', '-Wextra', '-Werror', os.path.join(gop_root, 'Test/second-instance.c'), '-o', exe]
        run = [exe]
    else:
        t = {'btm': 'ThorBtmTests.cpp', 'bmem': 'ThorBmemTests.cpp', 'second': 'ThorSecondTests.cpp'}[kind]
        cmd = [a.cxx, '-std=c++17', '-O1', '-Wall', '-Wextra', '-Werror', '-I', os.path.join(src_root, 'package'), os.path.join(src_root, 'package', t), '-o', exe]
        run = [exe, '--root', src_root] + (['--gop', gop_root] if kind == 'second' and gop_root else [])
    if subprocess.run(cmd, capture_output=True).returncode:
        return 'compile-fail'
    r = subprocess.run(run, capture_output=True, cwd=src_root, timeout=900)
    return 'pass' if r.returncode == 0 else 'fail'

work = tempfile.mkdtemp(prefix='t56mut-')
shutil.copytree(P, os.path.join(work, 'package'))
for d in ('scripts',):
    if os.path.isdir(os.path.join(ROOT, d)): shutil.copytree(os.path.join(ROOT, d), os.path.join(work, d))
gw = None
if a.gop:
    gw = os.path.join(work, 'gop'); shutil.copytree(a.gop, gw, ignore=shutil.ignore_patterns('.git'))
killed = survived = 0
base = {k: build_run(k, work, gw) for k in (['btm', 'bmem', 'second'] + (['gop'] if gw else []))}
if any(v != 'pass' for v in base.values()):
    print('baseline not green:', base); sys.exit(2)
for f, old, new, kind in M + (GM if gw else []):
    path = os.path.join(gw if kind == 'gop' else os.path.join(work, 'package'), f)
    text = open(path).read()
    if text.count(old) != 1:
        print(f'MUTANT-ANCHOR-MISSING {f}: {old[:60]!r}'); survived += 1; continue
    open(path, 'w').write(text.replace(old, new))
    res = build_run(kind, work, gw)
    open(path, 'w').write(text)
    ok = res in ('fail', 'compile-fail')
    killed += ok; survived += not ok
    print(f'{"KILLED " if ok else "SURVIVED"} [{kind}] {f}: {old[:70]!r} ({res})')
shutil.rmtree(work, ignore_errors=True)
print(f'thor-t56-mutants: {killed} killed, {survived} survived of {killed + survived}')
sys.exit(1 if survived else 0)
