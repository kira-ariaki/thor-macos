#!/usr/bin/env python3
"""T63 hand mutants (thor_t63_mutants.json: file, old, new; b: board, g: GopFramebuffer): each must build and make tools/thor-sync-test.py fail.
T74: thor_t74_mutants.json with --muts, the same way. The top display: --test tools/thor-top-test.py --muts package/tests/thor_top_mutants.json. A mutant that does not compile, or whose text is not there exactly once, counts as survived.
  python3 package/tests/thor_t63_mutants.py --gop <GopFramebuffer dir> [--cxx g++]   (from the board root)"""
import argparse, json, os, shutil, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--gop', required=True); ap.add_argument('--muts', default='package/tests/thor_t63_mutants.json'); ap.add_argument('--test', default='tools/thor-sync-test.py'); ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); a = ap.parse_args()
work = tempfile.mkdtemp(prefix='t63mut-'); b, g = os.path.join(work, 'b'), os.path.join(work, 'g')
shutil.copytree('package', os.path.join(b, 'package')); shutil.copytree(a.gop, g, ignore=shutil.ignore_patterns('.git'))
def run():
    try:
        return subprocess.run([sys.executable, a.test, '--gop', g, '--board', b, '--cxx', a.cxx], capture_output=True, text=True, timeout=120)
    except subprocess.TimeoutExpired:
        return None
r = run()
if r is None or r.returncode: print('baseline not green'); sys.exit(2)
killed = 0; muts = json.load(open(a.muts))
for i, (f, old, new) in enumerate(muts, 1):
    p = os.path.join(b if f[0] == 'b' else g, f[2:]); text = open(p).read(); n = text.count(old)
    if n == 1:
        open(p, 'w').write(text.replace(old, new)); r = run(); open(p, 'w').write(text)
        res = 'timeout' if r is None else 'compile' if r.returncode == 2 else 'fail' if r.returncode else 'pass'
    else: res = f'anchor x{n}'
    ok = res in ('fail', 'timeout'); killed += ok
    print(f'M{i:02d} {"KILLED" if ok else "SURVIVED"} ({res}) {f}: {old[:70]!r}')
shutil.rmtree(work, ignore_errors=True)
print(f'{os.path.basename(a.muts)}: {killed}/{len(muts)} killed'); sys.exit(0 if killed == len(muts) else 1)
