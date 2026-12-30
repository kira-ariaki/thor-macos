#!/usr/bin/env python3
"""T57 hand mutants: one edit each in ThorFan.h (arbiter command templates, verified read, identity, retry), ThorThermalGuard.h (nostart
rule) or BootLog.c (Q row); every mutant must compile and make its host test fail. Run from anywhere:
  python3 package/tests/thor_t57_mutants.py [CXX]
"""
import shutil, subprocess, sys, tempfile
from pathlib import Path
PKG = Path(__file__).resolve().parents[1]
CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
F, G, B = 'ThorFan.h', 'ThorThermalGuard.h', 'BootLog.c'
M = [   # (name, file, old, new, test): old occurs once
    ('A1 read_once without the lock', F,
     '    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;\n    const int rc = thor_spmi_read_locked(io, cmd, value, note);\n    io.unlock();',
     '    const int rc = thor_spmi_read_locked(io, cmd, value, note);', 'fan'),
    ('A2 write_once without the lock', F,
     '    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;\n    io.wdata(value);\n    io.command(cmd);\n    const int rc = thor_spmi_wait(io, note);\n    io.unlock();',
     '    io.wdata(value);\n    io.command(cmd);\n    const int rc = thor_spmi_wait(io, note);', 'fan'),
    ('A3 lock dropped between status and data', F, '    const int rc = thor_spmi_wait(io, note);\n    if (!rc) *value',
     '    const int rc = thor_spmi_wait(io, note);\n    io.unlock(); io.lock();\n    if (!rc) *value', 'fan'),
    ('A4 error status ignored', F, 'return (s & THOR_FAN_ARB_ERRORS) ? THOR_SPMI_RC_STATUS : 0;', 'return 0;', 'fan'),
    ('A5 status loaded before the first delay', F,
     '        io.delay();\n        const uint32_t s = io.status();\n        if (!(s & THOR_FAN_ARB_DONE)) continue;',
     '        const uint32_t s = io.status();\n        if (!(s & THOR_FAN_ARB_DONE)) {io.delay(); continue;}', 'fan'),
    ('A6 data stored after the command', F, '    io.wdata(value);\n    io.command(cmd);', '    io.command(cmd);\n    io.wdata(value);', 'fan'),
    ('A7 early DONE not counted', F, 'note->early = n == 0 ? 1u : 0u;', 'note->early = 0u;', 'fan'),
    ('V1 one read is enough when it is 0', F, 'else if (n && v == last) same = true;', 'else if (v == last) same = true;', 'fan'),
    ('V2 the value is handed out unverified', F, 'if (same) {*value = v; return 0;}', '*value = v;\n        if (same) return 0;', 'fan'),
    ('V3 two reads per group', F, '#define THOR_SPMI_GROUP 3u', '#define THOR_SPMI_GROUP 2u', 'fan'),
    ('V4 five groups', F, '#define THOR_SPMI_GROUPS 4u', '#define THOR_SPMI_GROUPS 5u', 'fan'),
    ('V5 sleeps with the lock held', F, '        if (g) pause();\n        if (!io.lock()) return THOR_SPMI_RC_NOTREADY;',
     '        if (!io.lock()) return THOR_SPMI_RC_NOTREADY;\n        if (g) pause();', 'fan'),
    ('V6 error code lost', F, '{st->errors = st->errors + 1u; err = rc;}', '{st->errors = st->errors + 1u;}', 'fan'),
    ('V7 lock leaked', F, '        io.unlock();\n        if (same)', '        if (same)', 'fan'),
    ('I1 GPIO SUBTYPE not checked (T43, T46)', F, ' &&\n           gpio[5] == THOR_FAN_ID_GPIO_SUBTYPE;', ';', 'fan'),
    ('I2 LPG SUBTYPE not checked (T27, T53)', F, 'lpg[5] == THOR_FAN_ID_LPG_SUBTYPE && ', '', 'fan'),
    ('S1 a pair write needs only its low byte', F, '(len == 2u ? 3u : 1u) << (off - 0x40u)', '1u << (off - 0x40u)', 'fan'),
    ('S2 any verified byte is enough', F, '(seen & need) == need;', '(seen & need) != 0u;', 'fan'),
    ('R1 one retry fewer', F, 'tries <= THOR_FAN_RETRIES && now_ms', 'tries < THOR_FAN_RETRIES && now_ms', 'fan'),
    ('R2 retry a tick late', F, 'now_ms - last_ms >= THOR_FAN_RETRY_MS', 'now_ms - last_ms > THOR_FAN_RETRY_MS', 'fan'),
    ('R3 HELD not retried', F, '(flags & (THOR_FAN_F_NOPLAN | THOR_FAN_F_HELD)) != 0u', '(flags & THOR_FAN_F_NOPLAN) != 0u', 'fan'),
    ('R4 a configured fan is retried', F, 'mode >= 2u && !(flags & THOR_FAN_F_LPG) && ', 'mode >= 2u && ', 'fan'),
    ('R5 gives up one attempt early', F, '&& tries > THOR_FAN_RETRIES;', '&& tries >= THOR_FAN_RETRIES;', 'fan'),
    ('G1 nostart in mode 1', G, 'in->mode >= 2u && ', 'in->mode >= 1u && ', 'guard'),
    ('G2 nostart although configured', G, ' && !(in->flags & THOR_GUARD_FAN_F_LPG) &&', ' &&', 'guard'),
    ('G3 GAVEUP ignored', G, '((in->flags & THOR_GUARD_FAN_F_GAVEUP) || now_ms', '(now_ms', 'guard'),
    ('G4 own timer ignored', G, ' || now_ms - s->fan_first_ms >= THOR_GUARD_FAN_START_MS)', ')', 'guard'),
    ('G5 own timer inside the retries', G, '#define THOR_GUARD_FAN_START_MS 110000u', '#define THOR_GUARD_FAN_START_MS 60000u', 'guard'),
    ('G6 own timer restarts every tick', G, 'if (!s->fan_present) {s->fan_present = 1;', '{s->fan_present = 1;', 'guard'),
    ('B1 Q row not printed through its format', B, 'BL_SN(row, sizeof row, THOR_FAN_Q_FMT, ', 'BL_SN(row, sizeof row, "%u %u %x %x %u %u %u %x %u/%u", ', 'fan'),
]
TEST = {'fan': 'ThorFanTests.cpp', 'guard': 'ThorThermalGuardTests.cpp'}


def run(d, kind):
    exe = d / f't-{kind}'
    c = subprocess.run([CXX, '-std=c++17', '-O1', '-w', '-pthread', '-I', str(d / 'package'), str(d / 'package' / TEST[kind]), '-o', str(exe)],
                       capture_output=True, text=True)
    if c.returncode:
        return 'COMPILE', c.stderr[-300:]
    try:
        r = subprocess.run([str(exe)], capture_output=True, text=True, cwd=d, timeout=120)
    except subprocess.TimeoutExpired:
        return 'FAIL', 'timeout'
    return ('PASS' if r.returncode == 0 else 'FAIL'), (r.stdout.strip().splitlines() or ['no output'])[0][:110]


tmp = Path(tempfile.mkdtemp(prefix='t57mut-'))
try:
    shutil.copytree(PKG, tmp / 'package')
    for k in TEST:
        st, last = run(tmp, k)
        if st != 'PASS':
            print('BASELINE', k, st, last)
            sys.exit(2)
    killed = 0
    for name, f, old, new, kind in M:
        p = tmp / 'package' / f
        text = p.read_text()
        if text.count(old) != 1:
            print(f'BADMUT   {name}: {text.count(old)} matches')
            continue
        p.write_text(text.replace(old, new))
        st, last = run(tmp, kind)
        p.write_text(text)
        killed += st == 'FAIL'
        print(f'{"KILLED  " if st == "FAIL" else "SURVIVED"} {name} ({st}: {last})')
    print(f'thor-t57-mutants: {killed}/{len(M)} killed')
    sys.exit(0 if killed == len(M) else 1)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
