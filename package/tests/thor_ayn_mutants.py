#!/usr/bin/env python3
"""Mutants of the thor-ayn code: each must make a host test fail. Run from the board tree; work files go to argv[1]."""
import os, shutil, subprocess, sys

W = sys.argv[1]
A = 'ThorInputBoard.h'
M = [
    ('hold limit never cuts', A, 'now_ms - a->since >= THOR_AYN_HOLD_MAX_MS;', '0;'),
    ('up without a down', A, 'if (!a->down) return 0;', ''),
    ('second down while held', A, 'if (pressed && !a->down)', 'if (pressed)'),
    ('press counter not followed', A, 'a->presses = k->presses;', ''),
    ('cut not counted', A, 'a->cuts += cut ? 1u : 0u;', ''),
    ('up bit equals the chord bit', A, '#define THOR_AYN_UP (1u << 5)', '#define THOR_AYN_UP (1u << 7)'),
    ('row text differs from BootLog.c', A, '[thor ayn] A down=%u up=%u', '[thor ayn] A dn=%u up=%u'),
]
shutil.rmtree(W, ignore_errors=True)
shutil.copytree('package', W + '/package', ignore=shutil.ignore_patterns('tests'))
objs = []
for c in ('QcomRpmh', 'GeniI2c'):
    subprocess.run(['gcc', '-std=c11', '-c', f'package/{c}.c', '-o', f'{W}/{c}.o'], check=True)
    objs.append(f'{W}/{c}.o')

def run():
    b = subprocess.run(['g++', '-std=c++17', 'package/ThorInputProbeTests.cpp', *objs, '-o', 't'], cwd=W, capture_output=True, text=True)
    if b.returncode:
        return 'build'
    try:
        return 'pass' if subprocess.run(['./t'], cwd=W, capture_output=True, timeout=120).returncode == 0 else 'fail'
    except subprocess.TimeoutExpired:
        return 'timeout'

assert run() == 'pass', 'unmutated tree must pass'
alive = 0
for name, f, old, new in M:
    p = os.path.join(W, 'package', f)
    s = open(p).read()
    assert s.count(old) == 1, (name, s.count(old))
    open(p, 'w').write(s.replace(old, new))
    r = run()
    open(p, 'w').write(s)
    print(f'{r:8} {name}')
    alive += r != 'fail'
print(f'{len(M) - alive}/{len(M)} caught')
sys.exit(alive != 0)
