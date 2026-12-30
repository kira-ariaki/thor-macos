#!/usr/bin/env python3
"""Build and run package/ThorTopPaceTests.cpp with the driver's own refresh tick, retirement and pacing methods cut out of NativeLegacyDisplay.cpp.
  tools/thor-top-pace-test.py --gop <GopFramebuffer dir> [--board .] [--cxx c++] [--std c++17] [--san | --tsan]
Twice: with mach time at 24 MHz over the 19.2 MHz counter (timebase-hz=24000000), and with both at 19.2 MHz. --tsan runs the readers beside the writer under ThreadSanitizer."""
import argparse, os, re, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--gop', required=True); ap.add_argument('--board', default='.')
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17'); ap.add_argument('--san', action='store_true'); ap.add_argument('--tsan', action='store_true')
a = ap.parse_args()
s = open(os.path.join(a.gop, 'NativeLegacyDisplay.cpp')).read()


def cut(start, end):
    i = s.index(start); return s[i:s.index(end, i)]


text = (cut('    void vsyncTick() {', '    void startVsync() {') + cut('    bool retireSwap(', '    // Separately gated retirement') +
        cut("    // ---- The top display's pacing (", "    // ---- The top display's pacing, end"))
if 'asm' in text: print('FAIL: unknown asm in the cut code'); sys.exit(1)
with tempfile.TemporaryDirectory() as d:
    open(os.path.join(d, 'pace-methods.inc'), 'w').write(text)
    exe, bad = os.path.join(d, 't'), 0
    san = ['-fsanitize=address,undefined', '-fno-sanitize-recover=all'] if a.san else ['-fsanitize=thread'] if a.tsan else []
    for mach in ('24000000', '19200000'):
        c = subprocess.run([a.cxx, '-std=' + a.std, '-O1', '-Wall', '-Wextra', '-Werror', '-Wno-tsan', '-Wno-unknown-warning-option', '-pthread', '-DNATIVE_LEGACY_MACOS=1', '-DMACH_HZ=' + mach, *san, '-I', d,
                            '-I', os.path.join(a.board, 'package'), '-I', a.gop, os.path.join(a.board, 'package/ThorTopPaceTests.cpp'), '-o', exe], capture_output=True, text=True)
        if c.returncode: print(c.stderr[-3500:]); print('thor-top-pace-test: COMPILE FAIL'); sys.exit(2)
        t = subprocess.run([exe] + (['threads'] if a.tsan else []), capture_output=True, text=True, timeout=100)
        print(t.stdout, end=''); print(t.stderr[-2500:], end=''); bad += t.returncode != 0
print('thor-top-pace-test:', 'FAIL' if bad else 'PASS'); sys.exit(1 if bad else 0)
