#!/usr/bin/env python3
"""Deliberate faults in VideoProbe.cpp and ThorVideo.h; each must turn at least one case of run.sh red. Same environment as run.sh.
usage: python3 package/tests/thor_video/mutants.py"""
import subprocess
import sys
import tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
pkg = here.parents[1]
P, H = 'VideoProbe.cpp', 'ThorVideo.h'
ONCE = [('if (tv.pasUsed) return -EPERM;', ''), ('if (tv.blocked || !vote()) return -EIO;', 'if (!vote()) return -EIO;')]
RELOAD = ('            else thorEnd();', '            else {v.recoveryAt = 0; qcom_iris_core_recover(&v.core);}')
# (name, file, old, new) or (name, file, [(old, new), ...]): two guards stand before a second start, so both go to show the tests see one.
FAULTS = [
    ('second image allowed', P, ONCE),
    ('crash reloads the firmware', P, ONCE + [RELOAD]),
    ('firmware digest ignored', P, 'if (memcmp(digest, kThorVideoFwSha256, sizeof digest)) rc = -EINVAL;', ''),
    ('power-on after a block', P, 'if (tv.blocked || !vote()) return -EIO;', 'if (!vote()) return -EIO;'),
    ('divider not checked', P, 'if (!configured || tv.div != kThorVideoMvs0Div) {', 'if (!configured) {'),
    ('no reset before power off', P, 'if (tv.running && v.core.powered) (void)scm(kSvcBoot, kBootSetRemoteState, 2, 0, 0, 0, 0);', ''),
    ('no reset after a late load failure', P, 'if (rc && tv.running) (void)scm(kSvcBoot, kBootSetRemoteState, 2, 0, 0, 0, 0);', ''),
    ('partial hardware start left on', P, '    v.cc.hardware_on = true;', '    v.cc.hardware_on = false;'),
    ('buffers given back after a fault', P, 'if (!tv.faults && !tv.notOff && !(v.core.powered && v.core.state != QcomIrisCoreInit) &&', 'if ('),
    ('off not read back', P, 'if (!thorOff()) {tv.notOff = true; return;}', ''),
    ('silent close taken for closed', P, 'if (open()) thorDistrust(0, "no answer to a stop or close");', ''),
    ('slot 9 used', P, 'if (i != 9 && ', 'if ('),
    ('kit address range kept', P, 'if (!rc) qcom_iris_iova_init(&v.mmu.iova, kThorVideoIova, kThorVideoIovaEnd);', ''),
    ('published at level 3', P, 'if (!rc && tv.level >= 4)', 'if (!rc && tv.level >= 3)'),
    ('firmware at level 2', P, 'if (!rc && tv.level >= 3)', 'if (!rc && tv.level >= 2)'),
    ('survey findings ignored', P, 'return tv.bad ? -EINVAL : 0;', 'return 0;'),
    ('vote without the lock', P, '    AppsSmmuLock guard;\n    if (!guard.ready() || !v.rsc.va)', '    if (!v.rsc.va)'),
    ('kernel window not compared', H, 'if (overlap(window, window + size)) bad |= 2u;', ''),
    ('adopted runs not compared', H, 'if (end > base && overlap(base, end)) bad |= 4u;', ';'),
    ('nearest MXC level taken', H, ' || mxc.levels[index] != kThorVideoMxcLevel', ''),
    ('busy TCS used', H, 'if (!thorVideoRscIdle(io, l)) return ThorVoteBusy;', ''),
    ('vote timeout taken as done', H, 'int rc = ThorVoteTimeout;', 'int rc = ThorVoteOk;'),
    ('interrupt bit only', H, ' || (cleared && (status & 1u << 16))', ' || (cleared && false)'),
    ('old completion bit taken', H, '(cleared && (status & 1u << 16))', '((cleared || true) && (status & 1u << 16))'),
    ('MM1 after a failed MXC', H, '    if (rc) return rc;\n    *done = 1;', '    *done = 1;'),
]
missed = 0
with tempfile.TemporaryDirectory() as d:
    for name, file, *change in FAULTS:
        pairs = change[0] if len(change) == 1 else [tuple(change)]
        text = {n: (pkg / n).read_text() for n in (P, H)}
        if any(text[file].count(old) != 1 for old, _ in pairs):
            print(f'NOT APPLIED {name}')
            missed += 1
            continue
        for old, new in pairs:
            text[file] = text[file].replace(old, new)
        for n in (P, H):
            (Path(d) / n).write_text(text[n])
        r = subprocess.run(['bash', str(here / 'run.sh'), f'{d}/{P}', f'{d}/{H}'], capture_output=True, text=True)
        red = [line.split()[1] for line in r.stdout.splitlines() if line.startswith('FAIL')]
        if red:
            print(f'caught {name}: {", ".join(red[:3])}')
        else:
            missed += 1
            print(f'{"NOT BUILT" if "cases passed" not in r.stdout else "MISSED"} {name} {r.stderr[-300:]}')
        sys.stdout.flush()
print(f'{len(FAULTS) - missed} of {len(FAULTS)} faults caught')
sys.exit(1 if missed else 0)
