#!/usr/bin/env python3
"""thor-sleep.sh against fake sysctl / pmset / caffeinate / sleep / date. python3 tools/thor-sleep/test.py"""
import os, subprocess as sp, sys, tempfile
from pathlib import Path
S = Path(__file__).with_name('thor-sleep.sh'); bad = 0
def run(rows, conf=None):
    """rows: one kern.thor_panel value per loop; the clock moves 2 s per sleep. Returns (exit code, [action@loop])."""
    with tempfile.TemporaryDirectory() as t:
        t = Path(t); (t / 'rows').write_text('\n'.join(rows) + '\n'); (t / 'n').write_text('0')
        if conf: (t / 'conf').write_text(conf)
        def fake(name, body): (t / name).write_text('#!/bin/sh\n' + body); (t / name).chmod(0o755)
        fake('sysctl', f'n=$(($(cat {t}/n)+1)); echo $n > {t}/n; r=$(sed -n "${{n}}p" {t}/rows); [ "$r" = none ] && exit 1; echo "$r"\n')
        fake('sleep', f'[ $(cat {t}/n) -ge {len(rows)} ] && kill -9 $PPID; exit 0\n')
        fake('date', f'echo $((1000 + 2 * $(cat {t}/n)))\n')
        # The held caffeinate logs HOLD, and RELEASE when it is ended. The others wait up to 1 s for that, so the order in the log is fixed.
        fake('caffeinate', f'''if [ "$1" = -d ]; then trap 'echo RELEASE >> {t}/log; exit 0' TERM; echo "HOLD $2" >> {t}/log
  while kill -0 $3 2>/dev/null; do /bin/sleep 0.02; done; exit 0; fi
i=0; while [ $i -lt 50 ] && ! tail -1 {t}/log | grep -q HOLD; do /bin/sleep 0.02; i=$((i+1)); done
echo "caffeinate $*@$(cat {t}/n)" >> {t}/log
''')
        fake('pmset', f'''i=0; while [ $i -lt 50 ] && [ "$(grep -c HOLD {t}/log 2>/dev/null)" != "$(grep -c RELEASE {t}/log 2>/dev/null)" ]; do /bin/sleep 0.02; i=$((i+1)); done
echo "pmset $*@$(cat {t}/n)" >> {t}/log
''')
        p = sp.run(['sh', str(S)], env={'PATH': os.environ['PATH'], 'THOR_SLEEP_PATH': str(t), 'THOR_SLEEP_CONF': str(t / 'conf')}, stdout=sp.PIPE, stderr=sp.PIPE, text=True, timeout=60)
        return p.returncode, (t / 'log').read_text().split('\n')[:-1] if (t / 'log').exists() else [], p.stderr
def row(want, lv=6, st=2): return f'[thor pwr] v1 st={st} lv={lv} want={want} dark=0'
def check(name, got, want):
    global bad
    if got != want: bad += 1; print('FAIL', name, got, want)
P, W = 'pmset displaysleepnow@', 'caffeinate -u -t 2@'; H = 'HOLD -w'
first = [row(0)]
check('press, wait, press', run(first + [row(0)] + [row(1)] * 6 + [row(0)] * 3)[1], [P + '6', H, W + '9'])
check('macOS bit follows', run(first + [row(1)] * 4 + [row(3)] * 5 + [row(2)] * 3)[1], [P + '5', H, W + '11'])
check('released before the next display sleep', run(first + [row(1)] * 5 + [row(0)] * 3 + [row(1)] * 5 + [row(0)] * 2)[1], [P + '5', H, W + '7', 'RELEASE', P + '13', H, W + '15'])
check('short dark: nothing', run(first + [row(1)] * 2 + [row(0)] * 4)[1], [])
check('macOS alone: nothing', run(first + [row(2)] * 8)[1], [])
check('off', run(first + [row(1)] * 8 + [row(0)] * 2, 'DELAY=off\n')[1], [])
check('DELAY=0', run(first + [row(1)] * 3, 'DELAY=0\n')[1], [P + '2'])
check('bad setting is 5 s', run(first + [row(1)] * 6, 'DELAY=;reboot\n')[1], [P + '5'])
check('row lost in the dark: no action', run(first + [row(1)] * 5 + ['none'] * 4)[1], [P + '5'])
check('level 5 exits 0', run([row(0, lv=5)])[:2], (0, []))
check('waits for st=2', run(['none', row(0, st=1), row(0)] + [row(1)] * 5)[1], [P + '7'])
check('absent exits 0', run(['none'] * 70)[:2], (0, []))
print('PASS' if not bad else f'{bad} failed'); sys.exit(bool(bad))
