#!/usr/bin/env python3
"""T75, T76 hand mutants of the Metal plugin's submit-ahead switch (thor_t75_ahead_mutants.json, or --muts thor_t76_ahead_mutants.json for the
default: file, old, new): each must make tools/thor-ahead-test.py
fail. One that does not compile, or whose text is not there exactly once, counts as survived.
  python3 package/tests/thor_t75_ahead_mutants.py --plugin <patched AdrenoMetal dir> [--cxx g++] [--muts LIST]   (from the board root)"""
import argparse, json, os, shutil, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--plugin', required=True); ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--muts', default='package/tests/thor_t75_ahead_mutants.json'); a = ap.parse_args()
bad = 0; muts = json.load(open(a.muts))
with tempfile.TemporaryDirectory(prefix='t75mut-') as w:
    for n in ('NativeBridgeMetalFrontend.mm', 'NativeAdrenoMetalPlugin.mm'): shutil.copy(os.path.join(a.plugin, n), w)
    def run(): return subprocess.run([sys.executable, 'tools/thor-ahead-test.py', '--plugin', w, '--cxx', a.cxx], capture_output=True, text=True).returncode
    if run(): print('baseline not green'); sys.exit(2)
    for i, (f, old, new) in enumerate(muts, 1):
        p = os.path.join(w, f); text = open(p).read(); n = text.count(old); r = None
        if n == 1: open(p, 'w').write(text.replace(old, new)); r = run(); open(p, 'w').write(text)
        res = f'anchor x{n}' if n != 1 else {0: 'pass', 1: 'fail', 2: 'compile'}[r]; bad += res != 'fail'
        print(f'M{i:02d} {"KILLED" if res == "fail" else "SURVIVED"} ({res}) {f}: {old[:70]!r}')
print(f'{os.path.basename(a.muts)[:-5]}: {len(muts) - bad}/{len(muts)} killed'); sys.exit(1 if bad else 0)
