#!/usr/bin/env python3
"""T62: with -DTHOR_ADSP_LOCK=0 the gated files are, after preprocessing, the token stream of the files before T62 (S9U / sheng behaviour
unchanged). Own headers real, other includes dropped. Linux / macOS with cpp and the board's git history.

  thor-adsp-s9u-same.py [BASE_REV]      (default 22b5043, the December tree T80 is based on; before T80: 233b5c4, T57)
"""
import re, subprocess, sys, tempfile
from pathlib import Path
root = Path(__file__).resolve().parents[1]
base = sys.argv[1] if len(sys.argv) > 1 else '22b5043'
show = lambda f: subprocess.run(['git', '-C', str(root), 'show', f'{base}:package/{f}'], capture_output=True, text=True, check=True).stdout
names = subprocess.run(['git', '-C', str(root), 'ls-tree', '--name-only', f'{base}:package'], capture_output=True, text=True, check=True).stdout.split()


def tokens(name, text, headers, defines):
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        for n, t in list(headers.items()) + [(name, text)]:
            (d / n).write_text(re.sub(r'^\s*#\s*include\s*<[^>]*>.*$', '', t, flags=re.M))
        for _ in range(60):
            r = subprocess.run(['cpp', '-x', 'c++', '-std=gnu++17', '-nostdinc', '-undef', '-P', '-DXNU_TARGET_OS_OSX=1', *defines, '-I', str(d), str(d / name)],
                               capture_output=True, text=True)
            m = re.search(r"fatal error: '?([\w./-]+)'?(?:: | file not found)", r.stderr)
            if not (r.returncode and m): break
            (d / m.group(1)).parent.mkdir(parents=True, exist_ok=True); (d / m.group(1)).write_text('')
        if r.returncode: raise SystemExit(r.stderr[-800:])
        return re.findall(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|[\w.]+|[^\w\s]', r.stdout)


old = {n: show(n) for n in names if n.endswith('.h')}
new = {f.name: f.read_text() for f in (root / 'package').glob('*.h')}
fails = 0
for f in ('AdspProbe.cpp', 'BatteryProbe.cpp', 'VideoProbe.cpp', 'FingerprintProbe.cpp', 'QcomDevAuth.cpp', 'ShengDevauthProbe.cpp'):
    a, b = tokens(f, show(f), old, []), tokens(f, (root / 'package' / f).read_text(), new, ['-DTHOR_ADSP_LOCK=0'])
    on = tokens(f, (root / 'package' / f).read_text(), new, [])
    ok = a == b and on != a
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {f}: THOR_ADSP_LOCK=0 is {base} token for token ({len(a)} tokens; Thor: {len(on)})')
sys.exit(1 if fails else 0)
