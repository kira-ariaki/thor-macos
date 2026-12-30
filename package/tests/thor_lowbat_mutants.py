#!/usr/bin/env python3
"""Mutants of the low-battery power-off (ThorLowBat.h, ThorLowBat.cpp, its hand-over in ThorBattery.cpp, its rows): one edit each; every one must
compile and make a test fail. First the quick tests (rules, thread), then for those marked B the simulated boots, for R the rows. Linux.
  python3 package/tests/thor_lowbat_mutants.py [CXX CC]
"""
import os, shutil, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
PKG = Path(__file__).resolve().parents[1]
CXX, CC = sys.argv[1:3] if len(sys.argv) > 2 else ('g++', 'gcc')
H, C, B, L = 'ThorLowBat.h', 'ThorLowBat.cpp', 'ThorBattery.cpp', 'BootLog.c'
IN6, IN7 = (f'lowbat, good again during the wait, the wrong value in look {n}' for n in (6, 7))
ONE = 'lowbat, good again during the wait, one disturbance from look 6 on'
SAMPLED = 'lowbat, good again during the wait, voltage sampled every'
M = [   # name, file, old (once), new, where it has to be found: Q quick, B boots, R rows, else the name of the boot that has to fail, without the quick tests; a second old and new in the same file
    ('A1 4 %', H, '#define THOR_LOWBAT_SOC 500 ', '#define THOR_LOWBAT_SOC 499 ', 'Q'),
    ('A2 CHARGE/FULL up to 8.01 %', H, '#define THOR_LOWBAT_RAW 800 ', '#define THOR_LOWBAT_RAW 801 ', 'Q'),
    ('A3 CHARGE/FULL not looked at', H, 'v[TBF_CAPACITY] <= THOR_LOWBAT_SOC && (int64_t)v[TBF_CHARGE] * 10000 <= (int64_t)THOR_LOWBAT_RAW * v[TBF_FULL];', 'v[TBF_CAPACITY] <= THOR_LOWBAT_SOC;', 'Q'),
    ('A4 voltage limit 3401 mV', H, '#define THOR_LOWBAT_UV 3400000', '#define THOR_LOWBAT_UV 3401000', 'Q'),
    ('A5 voltage alone is not enough', H, 'return external ? THOR_LOWBAT_DRAINED : THOR_LOWBAT_VOLTAGE;', 'return external ? THOR_LOWBAT_DRAINED : THOR_LOWBAT_HIGH;', 'Q'),
    ('A6 a charger in is always safe', H, 'if (external && v[TBF_CURRENT] >= 0)', 'if (external)', 'Q'),
    ('A7 drain not looked at', H, 'if (external && v[TBF_CURRENT] >= 0)', 'if (false)', 'Q'),
    ('A8 the sign of the current the other way', H, 'v[TBF_CURRENT] >= 0', 'v[TBF_CURRENT] <= 0', 'Q'),
    ('A9 the charge counts with external power', H, '    if (external) return THOR_LOWBAT_HIGH;\n', '', 'Q'),
    ('A10 0 % next to a healthy voltage counts', H, '    if (v[TBF_CAPACITY] == 0 && v[TBF_VOLTAGE] > THOR_LOWBAT_UV_HEALTHY) return THOR_LOWBAT_BAD;\n', '', 'Q'),
    ('A11 no battery counts', H, '    if (v[TBF_PRESENT] != 1) return THOR_LOWBAT_BAD;\n', '', 'Q'),
    ('A12 any voltage counts', H, '    if (v[TBF_VOLTAGE] < THOR_LOWBAT_UV_LEAST) return THOR_LOWBAT_BAD;\n', '', 'Q'),
    ('B1 four looks', H, '#define THOR_LOWBAT_LOOKS 5u', '#define THOR_LOWBAT_LOOKS 4u', 'Q'),
    ('B2 no look after the wait', H, '#define THOR_LOWBAT_LAST 2u', '#define THOR_LOWBAT_LAST 0u', 'Q', '    if (s->looks == THOR_LOWBAT_LOOKS) return THOR_LOWBAT_ROW;\n', ''),
    ('B9 one look after the wait', H, '#define THOR_LOWBAT_LAST 2u', '#define THOR_LOWBAT_LAST 1u', IN6),
    ('B12 no time between the two last looks', H, '#define THOR_LOWBAT_LAST_GAP_MS 5000u', '#define THOR_LOWBAT_LAST_GAP_MS 0u', ONE),
    ('B14 2 s between the two last looks', H, '#define THOR_LOWBAT_LAST_GAP_MS 5000u', '#define THOR_LOWBAT_LAST_GAP_MS 2000u', SAMPLED),
    ('B13 the time between the two last looks counts from the start of the first', C, 'nowMs() - began_ms + THOR_LOWBAT_LAST_GAP_MS', 'THOR_LOWBAT_LAST_GAP_MS', SAMPLED),
    ('B10 the first of the two last looks is not judged', H, '    if (s->why <= 0 || s->done) {', '    if ((s->why <= 0 && s->looks != THOR_LOWBAT_LOOKS + 1u) || s->done) {', IN7),
    ('B11 the second of the two last looks is not judged', H, '    if (s->why <= 0 || s->done) {', '    if ((s->why <= 0 && s->looks != THOR_LOWBAT_LOOKS + 2u) || s->done) {', IN6),
    ('B3 a look that is late counts', H, '!pass || now_ms - began_ms > THOR_LOWBAT_LOOK_MS', '((void)began_ms, !pass)', 'Q'),
    ('B4 a look that is not low is passed over', H, '    if (s->why <= 0 || s->done) {', '    if (s->why < 0 || s->done) {', 'Q'),
    ('B5 the first pass of a start counts', H, 's->ups != ups || thor', 'thor', 'Q'),
    ('B6 the defaults count', H, 's->ups != ups || thor_batt_defaults(pass)', 's->ups != ups', 'Q'),
    ('B7 a look without a verdict is passed over', H, '    if (s->why <= 0 || s->done) {', '    if (!s->why || s->done) {', 'Q'),
    ('B8 looks of an ended check count in the next one', H, 's->ended = s->looks; s->looks = 0; return', 's->ended = s->looks; s->looks--; return', 'Q', '    s->looks = 0;\n    if (thor', '    if (thor'),
    ('C3 not once', H, '    s->done = 1;\n', '', 'Q'),
    ('C4 the time between looks 1 s', H, '#define THOR_LOWBAT_GAP_MS 5000u', '#define THOR_LOWBAT_GAP_MS 1000u', 'Q'),
    ('F1 the fake without its argument', H, 's->faked = s->fake_s && now_ms', 's->faked = now_ms', 'Q'),
    ('F2 the fake from the start on', H, 'now_ms >= (uint64_t)s->fake_s * 1000u', 'now_ms >= (uint64_t)s->fake_s', 'Q'),
    ('F3 the fake set without its argument', C, 'sizeof fake) ? fake : 0u;', 'sizeof fake) ? fake : 60u;', 'Q'),
    ('F4 the fake reaches macOS', B, '    const uint64_t next = publish(', '    if (low_fake()) {s.value[TBF_CAPACITY] = 300; s.value[TBF_CHARGE] = s.value[TBF_FULL] / 100 * 3;}\n    const uint64_t next = publish(', 'B', 'uint64_t passDone(', 'bool low_fake() {uint32_t s = 0; return PE_parse_boot_argn("thor-lowbat-fake", &s, sizeof s) && nowMs() >= s * 1000ull;}\nuint64_t passDone('),
    ('F5 the fake does not feed the looks', H, '    else thor_lowbat_see(s, pass, now_ms);', '    else {s->last = *pass; s->why = thor_lowbat_judge(pass);}', 'Q'),
    ('P1 on by itself', C, '!PE_parse_boot_argn("thor-lowbat", &level, sizeof level) || !level) return;', '(void(PE_parse_boot_argn("thor-lowbat", &level, sizeof level)), false)) return;\n    if (!level) level = 2;', 'Q'),
    ('P2 4 allowed', H, 'level > 2u || batt != 2', 'level > 4u || batt != 2', 'Q'),
    ('P3 without the battery client', H, 'level > 2u || batt != 2 ?', '((void)batt, level > 2u) ?', 'Q'),
    ('P4 1 acts', C, '        if (k[TLOW_MODE] == THOR_LOWBAT_ACT) __atomic', '        __atomic', 'Q', '    if (mode == THOR_LOWBAT_ACT) {', '    {'),
    ('P5 the argument cut to 32 bits', C, 'thor_lowbat_policy(level,', 'thor_lowbat_policy(static_cast<uint32_t>(level),', 'Q'),
    ('P6 1 and 2 with thor-batt=1', H, 'batt != 2 ?', '(batt != 1 && batt != 2) ?', 'Q'),
    ('D1 no time for the log', C, 'nowMs() - now < THOR_LOWBAT_LOG_MS &&', 'false && nowMs() - now < THOR_LOWBAT_LOG_MS &&', 'Q'),
    ('D2 no message before the act', C, '        show(3, true);\n', '        show(3, false);\n', 'Q'),
    ('D3 no fallback after an error', C, '    k[TLOW_STATE] = 5;\n', '    if (k[TLOW_FB_WHY] == 1) return;\n    k[TLOW_STATE] = 5;\n', 'Q'),
    ('D4 fallback at once', C, '            IOSleep(THOR_LOWBAT_OFF_MS);\n', '', 'Q'),
    ('D5 the thread does not wait for the go', C, 'while (!__atomic_load_n(&gGo, __ATOMIC_ACQUIRE)) IOSleep(1000);', 'IOSleep(1000);', 'Q'),
    ('D6 the go before the last looks', C, '        const uint32_t seq = ', '        if (k[TLOW_MODE] == THOR_LOWBAT_ACT) __atomic_store_n(&gGo, true, __ATOMIC_RELEASE);\n        const uint32_t seq = ', 'B'),
    ('G1 a pass that is not whole is used', B, 'const int low = whole ? thor_lowbat_pass(&s, ups) : 0;', 'const int low = thor_lowbat_pass(&s, ups);', 'B'),
    ('G3 a look over two starts of the channel is used', B, '    return locked([=] {return gUps == ups;});', '    return locked([=] {return ups != 0;});', 'B'),
    ('G4 only what macOS is told', B, 'whole ? thor_lowbat_pass(&s, ups) : 0;', 'whole && thor_batt_fits(&s) ? thor_lowbat_pass(&s, ups) : 0;', 'B'),
    ('G5 only when macOS can be told', B, 'whole ? thor_lowbat_pass(&s, ups) : 0;', 'gTell && whole ? thor_lowbat_pass(&s, ups) : 0;', 'B'),
    ('G6 the next pass 30 s after a check', B, 'return nowMs() + THOR_LOWBAT_AGAIN_MS;', 'return nowMs() + THOR_BATT_PASS_MS;', 'B'),
    ('G7 a look that failed is used', B, 'look(&s, ups) ? &s : nullptr', '(look(&s, ups), &s)', 'B'),
    ('G8 the looks are the pass again', B, '        s->value[i] = static_cast<int32_t>(k[TBAT_VALUE + i]);\n        lookAge();', '        lookAge();', 'B'),
    ('G9 the voltage is not asked again', H, ' | 1u << TBF_VOLTAGE', '', 'B'),
    ('G10 the current is not asked again', H, ' | 1u << TBF_CURRENT', '', 'B'),
    ('G11 USB is not asked again', H, ' | 1u << TBF_USB_ONLINE', '', 'B'),
    ('G12 no time between the looks', B, '        if (gap > 0) rest(', '        if (false) rest(', 'B'),
    ('G13 the capacity is not asked again', H, '(1u << TBF_CAPACITY | ', '(', 'B'),
    ('G14 the charge is not asked again', H, ' | 1u << TBF_CHARGE', '', 'B'),
    ('G15 the full charge is not asked again', H, ' | 1u << TBF_FULL', '', 'B'),
    ('N1 an answer from before the channel was lost counts', B, '    else if (gPublish && gField != TBF_FIELDS) timedOut();', '    else if (false) timedOut();', 'B'),
    ('W1 row with thor-lowbat=0', L, 'if (&native_thor_lowbat && native_thor_lowbat[TLOW_STATE]) {', 'if (&native_thor_lowbat && native_thor_lowbat[TLOW_STATE] < ~0u) {', 'R'),
    ('W2 no log group', L, ' {"thor lowbat", LogPower},', '', 'R'),
    ('W3 checks and ended swapped', H, '(k)[TLOW_CHECKS], (k)[TLOW_ENDED], __', '(k)[TLOW_ENDED], (k)[TLOW_CHECKS], __', 'R'),
    ('T1 the end is taken back, the row not', C, '        k[TLOW_OFF_AT] = 0;\n', '', 'Q'),
    ('T5 does not wait for the word of BootLog but always the limit', C, ' && __atomic_load_n(&k[TLOW_LOGGED], __ATOMIC_ACQUIRE) != seq)', ')', 'Q'),
    ('T6 waits 20 s for the log', H, '#define THOR_LOWBAT_LOG_MS 10000u ', '#define THOR_LOWBAT_LOG_MS 20000u ', 'Q'),
    ('T7 the word for an older row is enough', C, '__ATOMIC_ACQUIRE) != seq)', '__ATOMIC_ACQUIRE) + 1u != seq)', 'Q'),
    ('T8 the fake does not show', H, 'k[TLOW_FAKED] = (uint32_t)s->faked;', 'k[TLOW_FAKED] = 0;', 'Q'),
    ('T9 sleeps are counted, not the time', C, 'while (nowMs() - now < THOR_LOWBAT_LOG_MS &&', 'for (uint32_t ms = 0; ms < THOR_LOWBAT_LOG_MS &&', 'Q', '!= seq) IOSleep(', '!= seq; ms += THOR_LOWBAT_LOG_LOOK_MS) IOSleep('),
    ('Q1 late answers not kept out without the class', B, '        gPublish = true;\n', '        gPublish = native_thor_batt_class == 2;\n', 'B'),
    ('Q2 late answers not kept out without the object', B, '            gTell = false;\n', '            gTell = false; locked([] {return gPublish = false;});\n', 'B'),
    ('M1 a pass that contradicts itself is as any other', H, '    return (int)(THOR_LOWBAT_AGAIN_MS + s->passes % 31u * 1100u % (THOR_LOWBAT_SHIFT_MS + 1u));', '    return 0;', 'Q'),
    ('M2 only its voltage is looked at', H, '(!thor_lowbat_charge(s->last.value) && ', '(', 'Q'),
    ('M3 only its charge is looked at', H, '(!thor_lowbat_charge(s->last.value) && s->last.value[TBF_VOLTAGE] > THOR_LOWBAT_UV)', '!thor_lowbat_charge(s->last.value)', 'Q'),
    ('M4 always 10 s after it', H, 's->passes % 31u * 1100u %', '0u * s->passes %', 'Q'),
    ('M5 the client does not change the time', B, 'return low && began + static_cast<unsigned>(low) < next ?', 'return false ?', 'B'),
    ('K1 the word without a look at the slot', L, 'lowbat_seq && thor_lowbat_log_has((const char *)boot_log_buffer, text, lowbat_seq) ? lowbat_seq : 0;', 'lowbat_seq;', 'R'),
    ('K2 the row of any number', H, "'/' && n == seq;", "'/' && n;", 'Q'),
    ('K3 without the row of the values', H, 'int decision = 0;', 'int decision = 1;', 'Q'),
    ('K5 a last word that is cut', H, '        if (strncmp(text + end - (sizeof last - 1), last, sizeof last - 1)) return 0;\n', '', 'Q'),
    ('K4 a row without its end', H, '        if (end == length) return 0;\n', '', 'Q'),
    ('W4 the word also after an error', L, 'if (ok && &native_thor_lowbat)', 'if (&native_thor_lowbat)', 'R'),
    ('W5 the number read at the end of the round', L, 'if (ok && &native_thor_lowbat) thor_lowbat_log_end(native_thor_lowbat, lowbat_row);', 'if (ok && &native_thor_lowbat) thor_lowbat_log_end(native_thor_lowbat, thor_lowbat_log_begin(native_thor_lowbat));', 'R'),
]


def sh(cmd, env=None, name='FAIL'):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=1500, env={**os.environ, **(env or {})})
    text = r.stdout + r.stderr
    return r.returncode, ': error: ' in text or 'undefined reference' in text, next((l for l in text.splitlines() if l.startswith('FAIL') and name in l), (text.strip().splitlines() or ['?'])[-1])[:150]


def run(pkg, where):
    if len(where) > 1:
        r = sh(['bash', str(pkg / 'tests/thor_adsp_start_host.sh'), CXX, CC, str(pkg)], {'STDS': 'gnu++2b', 'THOR_BATT_RUNS': '40', 'THOR_LOWBAT_RUNS': '40', 'THOR_BOOTS_ONLY': '1'}, where)
        return r if r[2].startswith('FAIL ' + where) else (0, r[1], 'not found by that boot: ' + r[2])
    if where == 'R': return sh(['bash', str(pkg / 'tests/thor_adsp_host.sh'), CXX, CC, str(pkg)], {'STDS': 'gnu++2b'})
    if where == 'B': return sh(['bash', str(pkg / 'tests/thor_adsp_start_host.sh'), CXX, CC, str(pkg)], {'STDS': 'gnu++2b', 'THOR_BATT_RUNS': '40', 'THOR_LOWBAT_RUNS': '400'})
    w = ['-std=gnu++2b', '-O1', '-Wall', '-Wextra', '-Werror', '-DTHOR_ADSP_START=1', '-I', str(pkg)]
    for name, extra in (('ThorBattTests.cpp', []), ('tests/thor_lowbat_alone.cpp', ['-Dweak_import=weak', '-I', str(pkg / 'tests/thor-adsp-host'), '-Wno-unused-parameter', '-Wno-missing-field-initializers'])):
        exe = pkg / 'mutant.bin'
        rc = sh([CXX, *w, *extra, str(pkg / name), '-o', str(exe)])
        if rc[0]: return rc[0], True, rc[2]
        rc = sh(['timeout', '60', str(exe)])
        if rc[0]: return rc
    return rc


with tempfile.TemporaryDirectory() as d:
    pkg = Path(d) / 'package'
    shutil.copytree(PKG, pkg)
    for where in 'QBR':
        rc, _, last = run(pkg, where)
        if rc: raise SystemExit(f'BASELINE {where} fails: {last}')
    def one(m):
        name, f, old, new, where, *more = m
        text = (pkg / f).read_text()
        for a, b in [(old, new)] + ([tuple(more)] if more else []):
            if text.count(a) != 1:
                print(f'BADMUT   {name}: {text.count(a)} matches', flush=True); return 0
            text = text.replace(a, b)
        with tempfile.TemporaryDirectory(dir=d) as own:
            mine = Path(own) / 'package'
            shutil.copytree(PKG, mine)
            (mine / f).write_text(text)
            rc, compile_error, last = run(mine, where)
        ok = rc != 0 and not compile_error
        print(f'{"KILLED  " if ok else "COMPILE " if compile_error else "SURVIVED"} {name}: {last}', flush=True)
        return ok
    with ThreadPoolExecutor(int(os.environ.get('MUTANT_JOBS', '4'))) as pool: killed = sum(pool.map(one, M))
print(f'thor-lowbat-mutants: {killed}/{len(M)} killed')
sys.exit(0 if killed == len(M) else 1)
