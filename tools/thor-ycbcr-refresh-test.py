"""Host test of decide_refresh: cuts the state, the function and its two tests out of NativeMetalYCbCr.rs, compiles them with rustc --test
(argv[1]: rustc), then does the same with deliberate faults, each of which must fail. argv[2]: the .rs file."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

rustc, src = sys.argv[1], Path(sys.argv[2]).read_text()


def one(s, a, c):
    assert s.count(a) == 1, (a, s.count(a))
    return s.replace(a, c)


def block(s, start):
    at = s.index(start)
    i = s.index('{', at)
    depth = 0
    while True:
        depth += {'{': 1, '}': -1}.get(s[i], 0)
        i += 1
        if depth == 0:
            return s[at:i]


state = '#[derive(Clone, Copy, Debug, PartialEq, Eq)]\n' + block(src, 'struct RefreshState {')
func = block(src, 'fn decide_refresh(')
tests = ['#[test]\n' + block(src, 'fn ' + n) for n in (
    'refresh_policy_handles_create_dedup_seed_bump_and_reuse', 'a_new_generation_converts_again_with_the_seed_unchanged')]


def run(f):
    with tempfile.TemporaryDirectory() as t:
        p = Path(t) / 't.rs'
        p.write_text('\n'.join([state, f] + tests))
        c = subprocess.run([rustc, '--edition', '2024', '--test', '-o', t + '/t', str(p)], capture_output=True, text=True)
        if c.returncode:
            return 'BUILD', c.stderr[-1500:]
        r = subprocess.run([t + '/t'], capture_output=True, text=True)
        return ('PASS' if r.returncode == 0 else 'FAIL'), r.stdout[-600:]


got, out = run(func)
print('as written:', got, re.findall(r'test result.*', out) or out)
faults = (('generation ignored', 'prev != curr || written', 'prev != curr'),
          ('generation not kept', 'next.last_gen = current_gen;', ''),
          ('unknown generation counts', 'current_gen != 0 && ', ''),
          ('always converts', 'prev != curr || written', 'true'))
caught = 0
for name, a, c in faults:
    g, _ = run(one(func, a, c))
    caught += g == 'FAIL'
    print(name + ':', 'caught' if g == 'FAIL' else 'NOT CAUGHT (' + g + ')')
print('faults caught', caught, 'of', len(faults))
sys.exit(got != 'PASS' or caught != len(faults))
