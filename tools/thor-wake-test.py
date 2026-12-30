#!/usr/bin/env python3
"""Host test of the Metal plugin's ca-free-wakeup answer and the wake-now file (patches-external/AdrenoMetal.patch): cuts the clock, the switch, the
answer and the bodies of both hooks out of NativeAdrenoMetalPlugin.mm and runs patches-external/AdrenoMetal/tests/ThorWakeTests.cpp over them.
  tools/thor-wake-test.py --plugin <AdrenoMetal dir with 0006> [--base <AdrenoMetal dir without it>] [--breaks] [--cxx g++] [--std c++17]
--base: the old rule in the test must be the text of that source. --breaks: each deliberate fault below must build and fail."""
import argparse, os, re, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--plugin', required=True); ap.add_argument('--base'); ap.add_argument('--breaks', action='store_true')
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17'); a = ap.parse_args()
test = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../patches-external/AdrenoMetal/tests/ThorWakeTests.cpp')
read = lambda d: open(os.path.join(d, 'NativeAdrenoMetalPlugin.mm')).read()


def cut(s, start, end):
    assert s.count(start) == 1, start
    i = s.index(start) + len(start); return s[i:s.index(end, i)]


def run(s):
    first = 'static std::atomic<uint64_t> gUpdateBegan{0}'
    core = first + cut(s, first, '__attribute__((constructor)) static void freeWakeupFromBootArgs() {')
    hooks = ('static uint64_t beginHook(id self, void *update, uint64_t software) {' + cut(s, '^uint64_t(id self, void *update, uint64_t software) {', '    }));') + '}\n' +
             'static double wakeHook(id self) {' + cut(s, '^double(id self) {', '    }));') + '}\n')
    with tempfile.TemporaryDirectory() as d:
        open(os.path.join(d, 'wake-core.inc'), 'w').write(core); open(os.path.join(d, 'wake-hooks.inc'), 'w').write(hooks)
        exe = os.path.join(d, 't')
        c = subprocess.run([a.cxx, '-std=' + a.std, '-O1', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-I', d, test, '-o', exe], capture_output=True, text=True)
        if c.returncode: return 2, c.stderr[-3500:]
        t = subprocess.run([exe], capture_output=True, text=True, timeout=120); return t.returncode != 0, t.stdout + t.stderr[-1500:]


s = read(a.plugin); rc, out = run(s); print(out, end='')
if a.base:
    rule = cut(open(test).read(), '        // old begin\n', '        // old end')
    ok = read(a.base).count(rule) == 1; rc = rc or not ok
    print('PASS:' if ok else 'FAIL:', "the test's old rule is the text of the base source")
if a.breaks and not rc:
    faults = (('no margin after 1.25 T', '1.25 * refresh + 0.001;', '1.25 * refresh;'), ('due 0.5 ms later', 'refresh - 0.0005,', 'refresh,'),
              ('the switch does nothing', 'wakeNow || now > ahead', '(wakeNow && false) || now > ahead'), ('always now', 'wakeNow || now > ahead', 'true || wakeNow || now > ahead'),
              ('now before the due time too', 'if (now < due) return', 'if (now < due && !wakeNow) return'), ('an answer in the past', 'now > ahead ? now : ahead;', 'now > ahead ? (wakeNow ? due : now) : ahead;'),
              ('no limit of one second', 'if (now - start > 1.0) return grid;', ''), ('the grid is not kept', 'due < grid ? due : grid', 'due'),
              ('a look at every ask', '% 256 == 0', '% 1 == 0'), ('one look only', '% 256 == 0', '== 0'), ('the file means off', 'F_OK) == 0', 'F_OK) != 0'),
              ('another file', 'debug/wake-now"', 'debug/no-family-cache"'), ('the hook drops the switch', 'refresh, wakeNow);', 'refresh, wakeNow && false);'),
              ('no grid answer without an update', 'if (grid <= 0 || !began) return grid;', ''))
    killed = 0
    for name, old, new in faults:
        n = s.count(old); r, text = run(s.replace(old, new)) if n == 1 else (3, '')
        killed += r == 1; why = re.search(r'^FAIL: .*|runtime error.*', text, re.M)
        print('KILLED  ' if r == 1 else f'SURVIVED (rc {r}, anchor x{n})', name, '|', why.group(0)[:110] if why else '')
    print(f'breaks: {killed}/{len(faults)} killed'); rc = killed != len(faults)
print('thor-wake-test:', 'FAIL' if rc else 'PASS'); sys.exit(int(rc))
