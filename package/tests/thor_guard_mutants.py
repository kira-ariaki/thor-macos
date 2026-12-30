#!/usr/bin/env python3
"""T23 package/tests/thor_guard_mutants.py: mutants of ThorThermalGuard.h, ThermalLevel.h (floor rule) and ThorThermalGuard.cpp (fakefan
token); each must make ThorThermalGuardTests.cpp fail. The unmutated base must pass. A mutant that does not compile counts as a failure of
this script (a -Werror mutant proves nothing). Works on a copy in a temporary directory; the package is never written.
Prints MUT_GUARD_OK k/n.   Usage: python3 package/tests/thor_guard_mutants.py [CXX]"""
import shutil, subprocess, sys, tempfile
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
FILES = ['ThorThermalGuard.h', 'ThermalLevel.h', 'ThermalProbe.h', 'ThorFan.h', 'ThorThermalGuardTests.cpp', 'BootLog.c', 'ThermalLevel.cpp',
         'ThorThermalGuard.cpp']
H, TL, K = 'ThorThermalGuard.h', 'ThermalLevel.h', 'ThorThermalGuard.cpp'
MUTANTS = [   # (name, file, old, new): old occurs once in file
    ('K1 token check removed (fake without thor-thermal-guard-fakefan)', H,
     'if (c->fake_s != 0 && now_ms >= (uint64_t)c->fake_s * 1000u)', 'if (now_ms >= (uint64_t)c->fake_s * 1000u)'),
    ('K2 kernel: fake set without the token', K,
     'if (PE_parse_boot_argn("thor-thermal-guard-fakefan", &v, sizeof v) && v > 0) fake = v;',
     'PE_parse_boot_argn("thor-thermal-guard-fakefan", &v, sizeof v); fake = v ? v : 1;'),
    ('K3 fake reaches the power-off decision', H,
     '    if (!ready || (s->have_samples && samples == s->last_samples))',
     '    if (c->fake_s && now_ms >= (uint64_t)c->fake_s * 1000u) {s->fired = 1; return THOR_GUARD_ACT_FIRE;}\n'
     '    if (!ready || (s->have_samples && samples == s->last_samples))'),
    ('T1 threshold exclusive', H, 'hot < (int32_t)c->mc)', 'hot <= (int32_t)c->mc)'),
    ('T2 hold one tick short', H, 'if (s->above_ms < c->hold_ms) return', 'if (s->above_ms + THOR_GUARD_TICK_MS < c->hold_ms) return'),
    ('T3 stale gap never ends the run', H, '    if (s->above && (!s->have_good || now_ms - s->last_good_ms > THOR_GUARD_GAP_MS))',
     '    if (0 && s->above && (!s->have_good || now_ms - s->last_good_ms > THOR_GUARD_GAP_MS))'),
    ('T4 gap 2 s', H, '#define THOR_GUARD_GAP_MS 1000u', '#define THOR_GUARD_GAP_MS 2000u'),
    ('T5 repeated sample count used', H, '(s->have_samples && samples == s->last_samples)', '(0 && samples == s->last_samples)'),
    ('T6 not-ready used', H, '    if (!ready || (s->have_samples', '    if (ready < 0 || (s->have_samples'),
    ('T7 255000 valid (upper bound widened)', H, '#define THOR_GUARD_VALID_MAX 150000', '#define THOR_GUARD_VALID_MAX 300000'),
    ('T8 lower bound not checked', H, 'return v <= THOR_GUARD_VALID_MAX && v >= THOR_GUARD_VALID_MIN;', 'return v <= THOR_GUARD_VALID_MAX;'),
    ('T9 invalid not counted', H, '{s->invalid++; continue;}', '{continue;}'),
    ('T10 none counted as invalid', H, '        if (v == THOR_GUARD_TEMP_NONE) continue;\n', ''),
    ('T11 after gate removed', H, 'if (now_ms < (uint64_t)c->after_s * 1000u || hot < (int32_t)c->mc)', 'if (hot < (int32_t)c->mc)'),
    ('T12 after in ms instead of s', H, 'if (now_ms < (uint64_t)c->after_s * 1000u ||', 'if (now_ms < (uint64_t)c->after_s ||'),
    ('T13 no latch', H, '    if (s->fired) return THOR_GUARD_ACT_NONE;\n', ''),
    ('T14 a sample below does not end the run', H, '|| hot < (int32_t)c->mc) {s->above = 0; s->above_ms = 0; return THOR_GUARD_ACT_NONE;}',
     '|| hot < (int32_t)c->mc) {return THOR_GUARD_ACT_NONE;}'),
    ('T15 first group not the hottest (min)', H, 'if (group < 0 || v > hot)', 'if (group < 0 || v < hot)'),
    ('T16 clamp max 120000', H, '#define THOR_GUARD_MC_MAX 110000u', '#define THOR_GUARD_MC_MAX 120000u'),
    ('T17 empty tick refreshes the gap clock', H, "    if (group < 0) {s->empty++; thor_guard_gap(s, now_ms); return THOR_GUARD_ACT_NONE;}",
     "    if (group < 0) {s->empty++; s->last_good_ms = now_ms; return THOR_GUARD_ACT_NONE;}"),
    ('F1 duty threshold 30', H, '#define THOR_GUARD_FAN_DUTY_MIN 45u', '#define THOR_GUARD_FAN_DUTY_MIN 30u'),
    ('F2 duty 0 counts', H, 'if (in->duty >= THOR_GUARD_FAN_DUTY_MIN && in->rpm == 0)', 'if (in->rpm == 0)'),
    ('F3 every tick a new window', H, 'if (in->tn != 0 && (!s->fan_have_tn || in->tn != s->fan_last_tn))', 'if (in->tn != 0)'),
    ('F4 two zero windows', H, '#define THOR_GUARD_FAN_ZERO_WINDOWS 3u', '#define THOR_GUARD_FAN_ZERO_WINDOWS 2u'),
    ('F5 spin does not reset the count', H, '                else s->fan_zero_run = 0;\n', ''),
    ('F6 F_HELD ignored', H, '        if (in->flags & THOR_GUARD_FAN_F_HELD) why |= THOR_GUARD_WHY_HELD;\n', ''),
    ('F7 negative state ignored', H, '        if (in->state < 0) why |= THOR_GUARD_WHY_STATE;\n', ''),
    ('F8 no stall rule', H, '            } else if (now_ms - s->fan_tn_ms > THOR_GUARD_FAN_STALL_MS) why |= THOR_GUARD_WHY_STALL;\n', '            }\n'),
    ('F9 stall during state 1', H, '        if (in->state == 2) {\n            if (!s->fan_seen_run)', '        if (in->state > 0) {\n            if (!s->fan_seen_run)'),
    ('F10 floor cleared after 200 ms', H, '#define THOR_GUARD_FLOOR_CLEAR_MS 10000u', '#define THOR_GUARD_FLOOR_CLEAR_MS 200u'),
    ('F11 a new fault does not restart the clear delay', H, '        s->fan_clearing = 0;\n        s->floor = THOR_GUARD_FLOOR_LEVEL;',
     '        s->floor = THOR_GUARD_FLOOR_LEVEL;'),
    ('F12 floor level 1', H, '#define THOR_GUARD_FLOOR_LEVEL 2u', '#define THOR_GUARD_FLOOR_LEVEL 1u'),
    ('L1 floor lowers the level', TL, '    return f > level ? f : level;', '    return f > level ? f : (f ? f : level);'),
    ('L2 floor not clamped to trapping', TL, 'f = floor > top ? top : (unsigned)floor;', 'f = floor > top + 100u ? top : (unsigned)floor;'),
]


def build_and_run(d):
    exe = d / 'tg'
    c = subprocess.run([CXX, '-std=c++17', '-Wall', '-Wextra', '-Werror', str(d / 'ThorThermalGuardTests.cpp'), '-o', str(exe)],
                       capture_output=True, text=True)
    if c.returncode:
        return 'COMPILE', c.stderr[-400:]
    r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=600)
    last = (r.stdout.strip().splitlines() or ['?'])[-1]
    return ('PASS' if r.returncode == 0 else 'FAIL'), last


def copy_tree(d):
    for f in FILES:
        shutil.copy2(PKG / f, d / f)
    shutil.copytree(PKG / 'tests/thor-guard-replay', d / 'tests/thor-guard-replay')


tmp = Path(tempfile.mkdtemp(prefix='thorguard-mut-'))
try:
    base = tmp / 'base'; base.mkdir(); copy_tree(base)
    st, last = build_and_run(base)
    print(f'BASE {st} {last}')
    if st != 'PASS':
        sys.exit(2)
    killed = 0
    for i, (name, f, old, new) in enumerate(MUTANTS):
        d = tmp / f'm{i}'; d.mkdir(); copy_tree(d)
        text = (d / f).read_text()
        if text.count(old) != 1:
            print(f'BADMUT   {name}: pattern found {text.count(old)} times'); continue
        (d / f).write_text(text.replace(old, new))
        st, last = build_and_run(d)
        ok = st == 'FAIL'
        killed += ok
        print(f'{"KILLED  " if ok else "SURVIVED"} {name} -> {st} {last if st != "COMPILE" else last.splitlines()[-1] if last else ""}')
    print(f'MUT_GUARD_{"OK" if killed == len(MUTANTS) else "BAD"} {killed}/{len(MUTANTS)}')
    sys.exit(0 if killed == len(MUTANTS) else 1)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
