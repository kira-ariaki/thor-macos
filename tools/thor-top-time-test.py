#!/usr/bin/env python3
"""Build and run package/ThorTopTimeTests.cpp with the driver's own workers, turn, timeline and flush code cut out of NativeLegacyDisplay.cpp.
  tools/thor-top-time-test.py --gop <GopFramebuffer dir> [--board .] [--cxx c++] [--std c++17] [--san | --tsan]
--tsan runs the part with real threads (the flush split and the turn) under ThreadSanitizer."""
import argparse, os, re, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--gop', required=True); ap.add_argument('--board', default='.')
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17'); ap.add_argument('--san', action='store_true'); ap.add_argument('--tsan', action='store_true')
a = ap.parse_args()
s = open(os.path.join(a.gop, 'NativeLegacyDisplay.cpp')).read()


def cut(start, end):
    i = s.index(start); return s[i:s.index(end, i)]


BARRIER = '__asm__ volatile("dsb sy" ::: "memory")'
inc = {'rot-workers.inc': cut('struct RotBandJob {', '#else\n#define NLR_ROT_WORKERS 0').replace(BARRIER, '__atomic_thread_fence(__ATOMIC_SEQ_CST)'),
       'turn.inc': cut('    void *turned;uint64_t turnedBytes;   // no init', '    bool primary=false;'),
       'time-methods.inc': cut("    // ---- The top display's timeline and flush switch (", "    // ---- The top display's timeline and flush switch, end")}
if 'asm' in ''.join(inc.values()): print('FAIL: unknown asm in the cut code'); sys.exit(1)
with tempfile.TemporaryDirectory() as d:
    for n, text in inc.items(): open(os.path.join(d, n), 'w').write(text)
    exe = os.path.join(d, 't')
    san = ['-fsanitize=address,undefined', '-fno-sanitize-recover=all'] if a.san else ['-fsanitize=thread'] if a.tsan else []
    c = subprocess.run([a.cxx, '-std=' + a.std, '-O1', '-Wall', '-Wextra', '-Werror', '-Wno-address', '-Wno-tsan', '-Wno-unknown-warning-option', '-pthread', '-DNLR_ROT_WORKERS=1', *san, '-I', d,
                        '-I', os.path.join(a.board, 'package'), '-I', a.gop, os.path.join(a.board, 'package/ThorTopTimeTests.cpp'), '-o', exe], capture_output=True, text=True)
    if c.returncode: print(c.stderr[-3500:]); print('thor-top-time-test: COMPILE FAIL'); sys.exit(2)
    t = subprocess.run([exe] + (['threads'] if a.tsan else []), capture_output=True, text=True, timeout=100)
    print(t.stdout, end=''); print(t.stderr[-2500:], end='')
print('thor-top-time-test:', 'FAIL' if t.returncode else 'PASS'); sys.exit(1 if t.returncode else 0)
