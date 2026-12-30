#!/usr/bin/env python3
"""T55 hand mutants: apply each (old, new) pair to HEADER, build and run TEST, require a non-zero result (killed). argv: dir header test mutants.json [cc]
  package/tests/thor_hand_mutants.py package ThorPerf.h ThorPerfTests.c package/tests/thor_perf_mutants.json "cc -std=c11 -I. -w"
  package/tests/thor_hand_mutants.py <ShengUfs> ThorUfsGate.h tests/ThorUfsGate.cpp package/tests/thor_ufs_gate_mutants.json"""
import os, subprocess, sys, pathlib, json
d = pathlib.Path(sys.argv[1]); hdr = d / sys.argv[2]; test = sys.argv[3]
muts = json.loads(pathlib.Path(sys.argv[4]).read_text())
cc = sys.argv[5] if len(sys.argv) > 5 else 'g++ -std=c++17 -I. -w'
orig = hdr.read_text(); killed = 0
for i, (old, new) in enumerate(muts):
    assert orig.count(old) == 1, (i, old)
    hdr.write_text(orig.replace(old, new))
    try:
        b = subprocess.run(f'{cc} {test} -o ' + os.environ.get('TMPDIR', '/tmp') + '/thor_hand_mut_bin', shell=True, cwd=d, capture_output=True)
        r = subprocess.run('' + os.environ.get('TMPDIR', '/tmp') + '/thor_hand_mut_bin', cwd=d, capture_output=True, timeout=20) if b.returncode == 0 else None
        k = b.returncode != 0 or r.returncode != 0
    except subprocess.TimeoutExpired:   # an endless loop fails the test too
        k = True
    finally:
        hdr.write_text(orig)
    killed += k
    print(f'M{i+1:02d} {"KILLED" if k else "SURVIVED"} {"(build)" if b.returncode else ""} {old[:50]!r} -> {new[:40]!r}')
print(f'{killed}/{len(muts)} killed')
sys.exit(0 if killed == len(muts) else 1)
