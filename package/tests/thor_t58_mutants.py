#!/usr/bin/env python3
"""T58 hand mutants: each one edit in a header the host tests include; every mutant must compile and make its test fail (killed).
Run from the board root:  python3 package/tests/thor_t58_mutants.py [--gop <GopFramebuffer dir>] [--cxx g++] [--cc gcc]
"""
import argparse, os, shutil, subprocess, sys, tempfile
ap = argparse.ArgumentParser()
ap.add_argument('--gop', default=None)
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++'))
ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
a = ap.parse_args()
ROOT = os.path.abspath('.')
P = os.path.join(ROOT, 'package')

# (file, old, new, test)   test: btm / second / gop / equiv
M = [
    ('ThorBtm.h', 'unsigned a = y, b = THOR_BTM_NAT_W - 1u - x;', 'unsigned a = y, b = THOR_BTM_NAT_W - x;', 'btm'),
    ('ThorBtm.h', 'return arg > 3u ? THOR_BTM_BIND_DEFAULT : arg;', 'return arg;', 'btm'),
    ('ThorBtm.h', '#define THOR_BTM_BIND_DEFAULT 1u', '#define THOR_BTM_BIND_DEFAULT 0u', 'btm'),
    ('ThorBtm.h', 'static inline int thor_btm_bind_publish(unsigned bind) {return bind != 0u;}', 'static inline int thor_btm_bind_publish(unsigned bind) {return bind != 3u;}', 'btm'),
    ('ThorBtm.h', 'return bind == 2u;', 'return bind >= 2u;', 'btm'),
    ('ThorBtm.h', 'text[i] && i + 1u < 4u * n; ++i)', 'text[i] && i < 4u * n; ++i)', 'btm'),
    ('ThorBtm.h', "c < 0x20u || c > 0x7eu ? '?' : c", 'c', 'btm'),
    ('ThorBtm.h', "c - 'a' + 10u : 16u;", "c - 'a' : 16u;", 'btm'),
    ('ThorBtm.h', 'return v > 0xffffffffu ? 0xffffffffu : (uint32_t)v;', 'return (uint32_t)v;', 'btm'),
]
GM = [
    ('NativeLegacySecond.h', '*w = rect0[0] + rect0[2]; *h = rect0[1] + rect0[3];', '*w = rect0[2]; *h = rect0[3];', 'gop'),
    ('NativeLegacySecond.h', '*w = rect0[0] + rect0[2]; *h = rect0[1] + rect0[3];', '*w = rect0[0] + rect0[2]; *h = rect0[1] + rect0[2];', 'gop'),
    ('NativeLegacySecond.h', 'if (!w || !h || !nls_rect_ok(rect0, 16384u, 16384u)) return 0;', 'if (!w || !h || !rect0) return 0;', 'gop'),
    ('NativeLegacySecond.h', 'return secondary && btm == 4u && (bind == 1u || bind > 3u);', 'return btm == 4u && (bind == 1u || bind > 3u);', 'gop'),
    ('NativeLegacySecond.h', 'return secondary && btm == 4u && (bind == 1u || bind > 3u);', 'return secondary && btm == 4u && bind != 0u;', 'gop'),
    ('NativeLegacySecond.h', 'return secondary && mapped && !running && arg <= 240u ? arg : 0u;', 'return mapped && !running && arg <= 240u ? arg : 0u;', 'gop'),
    ('NativeLegacySecond.h', 'return secondary && mapped && !running && arg <= 240u ? arg : 0u;', 'return secondary && mapped && arg <= 240u ? arg : 0u;', 'gop'),
    ('NativeLegacySecond.h', 'for (uint32_t x = dx1; x < dw; ++x) out[x] = 0xff000000u;', '', 'gop'),
    ('NativeLegacySecond.h', 'if (y < dy0 || y >= dy1) {for (uint32_t x = 0; x < dw; ++x) out[x] = 0xff000000u; continue;}', 'if (y < dy0) {for (uint32_t x = 0; x < dw; ++x) out[x] = 0xff000000u; continue;}', 'gop'),
    ('NativeLegacySecond.h', '    if (sw < dw || sh < dh) mask |= NLS_SUB_WH;\n    if (kind == NLS_FMT_NONE)', '    if (sw < dw) mask |= NLS_SUB_WH;\n    if (kind == NLS_FMT_NONE)', 'gop'),
    ('NativeLegacyDisplay.cpp', '*reason=4;const bool ok=validateSecondSurface(surface,ew,eh,reason);', '*reason=4;const bool ok=validateSecondSurface(surface,ew>width?ew:width,eh>height?eh:height,reason);', 'equiv'),
    ('NativeLegacyDisplay.cpp', '*reason=4;const bool ok=validateSecondSurface(surface,ew,eh,reason);', '*reason=4;const bool ok=validateSecondSurface(surface,1,1,reason);', 'equiv'),
    ('NativeLegacyDisplay.cpp', 'const int extent=nls_src_extent(r0,&ew,&eh);', 'const int extent=1;ew=width;eh=height;', 'second'),
]

def build_run(kind, src_root, gop_root):
    exe = os.path.join(tempfile.gettempdir(), f't58mut-{kind}-{os.getpid()}')
    if kind == 'equiv':
        r = subprocess.run([sys.executable, os.path.join(gop_root, 'Test/second-validate-equiv.py')], capture_output=True, env=dict(os.environ, CXX=a.cxx))
        return 'pass' if r.returncode == 0 else 'fail'
    if kind == 'gop':
        cmd = [a.cc, '-std=c11', '-w', os.path.join(gop_root, 'Test/second-instance.c'), '-o', exe]
        run = [exe]
    else:
        t = {'btm': 'ThorBtmTests.cpp', 'bmem': 'ThorBmemTests.cpp', 'second': 'ThorSecondTests.cpp'}[kind]
        cmd = [a.cxx, '-std=c++17', '-O1', '-w', '-I', os.path.join(src_root, 'package'), os.path.join(src_root, 'package', t), '-o', exe]
        run = [exe, '--root', src_root] + (['--gop', gop_root] if kind == 'second' and gop_root else [])
    if subprocess.run(cmd, capture_output=True).returncode:
        return 'compile-fail'
    r = subprocess.run(run, capture_output=True, cwd=src_root, timeout=900)
    return 'pass' if r.returncode == 0 else 'fail'

work = tempfile.mkdtemp(prefix='t58mut-')
shutil.copytree(P, os.path.join(work, 'package'))
for d in ('scripts',):
    if os.path.isdir(os.path.join(ROOT, d)): shutil.copytree(os.path.join(ROOT, d), os.path.join(work, d))
gw = None
if a.gop:
    gw = os.path.join(work, 'gop'); shutil.copytree(a.gop, gw, ignore=shutil.ignore_patterns('.git'))
killed = survived = 0
base = {k: build_run(k, work, gw) for k in (['btm', 'second'] + (['gop', 'equiv'] if gw else []))}
if any(v != 'pass' for v in base.values()):
    print('baseline not green:', base); sys.exit(2)
for f, old, new, kind in M + (GM if gw else []):
    path = os.path.join(gw if f.startswith('NativeLegacy') else os.path.join(work, 'package'), f)
    text = open(path).read()
    if text.count(old) != 1:
        print(f'MUTANT-ANCHOR-MISSING {f}: {old[:60]!r}'); survived += 1; continue
    open(path, 'w').write(text.replace(old, new))
    res = build_run(kind, work, gw)
    open(path, 'w').write(text)
    ok = res == 'fail'   # a mutant that does not compile proves nothing
    killed += ok; survived += not ok
    print(f'{"KILLED " if ok else "SURVIVED"} [{kind}] {f}: {old[:70]!r} ({res})')
shutil.rmtree(work, ignore_errors=True)
print(f'thor-t58-mutants: {killed} killed, {survived} survived of {killed + survived}')
sys.exit(1 if survived else 0)
