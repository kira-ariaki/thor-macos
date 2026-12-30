#!/usr/bin/env python3
"""Build and run package/ThorTopGpuTests.cpp with the driver's own GPU turn, fence wait, timeline and completion (NativeLegacyDisplay.cpp) and the
presenter's own hand-off methods (NativeGOPPresenter.cpp).
  tools/thor-top-gpu-test.py --gop <GopFramebuffer dir> [--board .] [--cxx c++] [--std c++17] [--san | --tsan]
--tsan runs the part with real threads under ThreadSanitizer."""
import argparse, os, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--gop', required=True); ap.add_argument('--board', default='.')
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17'); ap.add_argument('--san', action='store_true'); ap.add_argument('--tsan', action='store_true')
a = ap.parse_args()
s, p = (open(os.path.join(a.gop, n)).read() for n in ('NativeLegacyDisplay.cpp', 'NativeGOPPresenter.cpp'))


def cut(text, start, end):
    i = text.index(start); return text[i:text.index(end, i)]


BARRIER = '__asm__ volatile("dsb sy" ::: "memory")'
inc = {'display.inc': ''.join(cut(s, f"    // ---- The top display's {n}", f"    // ---- The top display's {e}, end") for n, e in
                              (('fence wait (', 'fence wait'), ('timeline and flush switch (', 'timeline and flush switch'), ('GPU turn (', 'GPU turn'))).replace(BARRIER, '__atomic_thread_fence(__ATOMIC_SEQ_CST)') +
                      cut(s, '    static unsigned secondFences(', '    // The swap arrived: its fence. Kicks') + cut(s, '    void gpuComplete(int status', '    void free() override'),
       'presenter-state.inc': cut(p, '    // GPU hand-off (fb-gpu=1): one offered frame', '    void dropKept();'),
       'presenter.inc': cut(p, 'bool NativeGOPPresenter::offer(', 'extern "C" void native_gop_presenter_set_source') + cut(p, 'extern "C" uint32_t native_gop_gpu_turn_state(void) {', '// Entry points for the GPU client that reaches')}
if 'asm' in ''.join(inc.values()): print('FAIL: unknown asm in the cut code'); sys.exit(1)
with tempfile.TemporaryDirectory() as d:
    for n, text in inc.items(): open(os.path.join(d, n), 'w').write(text)
    exe = os.path.join(d, 't')
    san = ['-fsanitize=address,undefined', '-fno-sanitize-recover=all'] if a.san else ['-fsanitize=thread'] if a.tsan else []
    c = subprocess.run([a.cxx, '-std=' + a.std, '-O1', '-Wall', '-Wextra', '-Werror', '-Wno-address', '-Wno-tsan', '-Wno-unknown-warning-option', '-Wno-misleading-indentation', '-pthread', '-DNLR_ROT_WORKERS=1', *san, '-I', d,
                        '-I', os.path.join(a.board, 'package'), '-I', a.gop, os.path.join(a.board, 'package/ThorTopGpuTests.cpp'), '-o', exe], capture_output=True, text=True)
    if c.returncode: print(c.stderr[-3500:]); print('thor-top-gpu-test: COMPILE FAIL'); sys.exit(2)
    t = subprocess.run([exe] + (['threads'] if a.tsan else []), capture_output=True, text=True, timeout=110)
    print(t.stdout, end=''); print(t.stderr[-2500:], end='')
print('thor-top-gpu-test:', 'FAIL' if t.returncode else 'PASS'); sys.exit(1 if t.returncode else 0)
