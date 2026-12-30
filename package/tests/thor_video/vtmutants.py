#!/usr/bin/env python3
"""Deliberate faults in QcomIris' VtHost.cpp and IrisMedia.cpp; each must turn vthost.sh red. Same environment as vthost.sh.
usage: python3 package/tests/thor_video/vtmutants.py"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
iris = Path(os.environ['QCOM_IRIS_DIR'])
V, M = 'kernel/VtHost.cpp', 'kernel/IrisMedia.cpp'
FAULTS = [
    ('no room looked for at the start', M, '        if (!roomFor(m, need)) r = Enomem;\n        else {', '        {'),
    ('other sessions not counted', M, 'bytes += gTable[i].reserved;', ';'),
    ('idle session not let go for room', V, 'if (r == 12 && makeRoom(s, false, true))', 'if (false)'),
    ('session in use let go for room', V, 'space && !any ? oldestIdle :', 'space && !any ? oldest :'),
    ('failed capture start ignored', V, 'if (!s->evict) die(s, "capture", vt_host_error_value);', ''),
    ('dead session takes frames', V, [('    if (dead) return dead;\n', ''), ('    if (s->dead) {   // since the look above', '    if (false) {')]),
    ('frames of a dead session dropped, not failed', V, 'dropOutstanding(s, error ? "session dead" : "let go", error);', 'dropOutstanding(s, "let go");'),
    ('dead session keeps its device', V, 'if (idle || (s->dead && !s->stopping) ||', 'if (idle ||'),
    ('lost input passed over', V, 'else die(s, "input", r);', ''),
    ('drops without end', V, 'if (++s->resyncDrops > ResyncDrops) {', 'if (false) {'),
    ('device errors without end', V, 'if (++s->errorRuns >= ErrorRuns)', 'if (false)'),
    ('a picture does not clear the errors', V, '                s->errorRuns = 0;\n', ''),
    ('stall not seen', V, 'if (stalled(s)) {', 'if (false) {'),
    ('pictures back before the device is closed', V, '        iris_media_close(s->device, s->v4l2);\n        unregisterSession(s);\n        for (Mapped &m : s->output) unmapBuffer(s, m);\n        if (s->direct) giveSurfacesBack(s);',
     '        for (Mapped &m : s->output) unmapBuffer(s, m);\n        if (s->direct) giveSurfacesBack(s);\n        iris_media_close(s->device, s->v4l2);\n        unregisterSession(s);'),
    ('dfin at the close not answered', V, 'while (s->finishWanted && !s->stopping) {', 'while (false) {'),
    ('device never busy', V, 'if (!s->spent.inDevice++) s->spent.busySince = s->progressAt;', ''),
    ('pause counted as busy', V, 'if (s->spent.inDevice && !--s->spent.inDevice) s->spent.busy', 'if (s->spent.inDevice) s->spent.busy'),
    ('first picture told again and again', V, '    s->first.logged = true;\n', ''),
    ('first picture counted from the last one given', V, 'if (!s->first.given) s->first.given = s->progressAt;', 's->first.given = s->progressAt;'),
]
missed = 0
for name, file, *change in FAULTS:
    pairs = change[0] if len(change) == 1 else [tuple(change)]
    text = (iris / file).read_text()
    if any(text.count(old) != 1 for old, _ in pairs):
        print(f'NOT APPLIED {name}')
        missed += 1
        continue
    for old, new in pairs:
        text = text.replace(old, new)
    with tempfile.TemporaryDirectory() as d:
        (Path(d) / 'kernel').mkdir()
        (Path(d) / file).write_text(text)
        r = subprocess.run(['bash', str(here / 'vthost.sh'), d], capture_output=True, text=True)
    lines = [x for x in r.stdout.splitlines() if x.startswith('vtspace: ')]
    if r.returncode and 'error:' not in r.stderr:
        print(f'caught {name}: {lines[-1][9:] if lines else "vthost_host"}')
    else:
        missed += 1
        print(f'MISSED {name}' + (' (does not build)' if r.returncode else ''))
print(f'{len(FAULTS) - missed} of {len(FAULTS)} faults caught')
sys.exit(missed != 0)
