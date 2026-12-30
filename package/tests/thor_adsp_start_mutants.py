#!/usr/bin/env python3
"""Hand mutants of the start build: one edit each; every mutant must compile and make a test of package/tests/thor_adsp_start_host.sh fail
(BootLog.c: of thor_adsp_host.sh, which runs its rows).
The first four are the ones the task names. Linux.
  python3 package/tests/thor_adsp_start_mutants.py [CXX CC]
"""
import os, shutil, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
PKG = Path(__file__).resolve().parents[1]
CXX, CC = sys.argv[1:3] if len(sys.argv) > 2 else ('g++', 'gcc')
H, S, R, A, B, C = 'ThorAdsp.h', 'ThorAdspStart.h', 'ThorAdspRun.inc', 'AdspProbe.cpp', 'ThorBatt.h', 'ThorBattery.cpp'
P, T, L = 'ThorBattPub.h', 'ThorAdsp.cpp', 'BootLog.c'
M = [   # name, file, old (once), new
    ('N1 opcode 0x33 allowed', H, '#define THOR_ADSP_BM_USB_GET 0x32u', '#define THOR_ADSP_BM_USB_GET 0x33u'),
    ('N2 length check dropped', H, 'if (length != THOR_ADSP_BM_BYTES || ', '(void)length; if ('),
    ('N3 one property shifted by one', B, '{0x30, 12, -4000, 12000}', '{0x30, 13, -4000, 12000}'),
    ('N4 shutdown called on failure', R, '    if (gSlave & kFatal) return -5;\n', '    if (gSlave & kFatal) {shutdownDsp(true, true); return -5;}\n'),
    ('N4b secure stop on failure', R, '    if (!(gSlave & kReady)) return -60;\n', '    if (!(gSlave & kReady)) {thorSmc(6, 1, 1, 0, 0); return -60;}\n'),
    ('R1 running DSP not refused', S, '    if (items & (1u | 1u << 4)) return THOR_ADSP_E_RUNNING;\n', ''),
    ('R2 memory verdict ignored', S, '    if (mem) return THOR_ADSP_E_MEM;\n', ''),
    ('R3 second look dropped', S, '        if (w.refuse) return THOR_ADSP_E_RUNNING;\n', '        if (w.refuse) continue;\n'),
    ('R4 span not checked', S, 'qcom_mdt_span(dsp) != THOR_ADSP_SIZE ||', ''),
    ('R5 firmware hash ignored', S, 'return !differ;', '(void)differ; return 1;'),
    ('R6 stop passes the secure allow-list', S, 'return command == QCOM_SCM_PAS_AUTH_AND_RESET &&', 'return (command == QCOM_SCM_PAS_AUTH_AND_RESET || command == 6u) &&'),
    ('R7 votes kept before the release', R, '    if (voted) thorNote(TA_HVOTE, (uint32_t)thorVote(0, 0));\n', '    (void)voted;\n'),
    ('R8 sends go on after a fatal error', A, '__atomic_load_n(&gThorHold, __ATOMIC_ACQUIRE) || ', ''),
    ('C1 client does not wait for the answer', C, 'THOR_BATT_TIMEOUT_MS, [] {return', 'THOR_BATT_TIMEOUT_MS, [] {return true ||'),
    ('C2 late answer taken', B, "        thor_adsp_le32(m + 12) != f.property) {", "        false) {"),
    ('C3 range not checked', B, 'if (value < f.least || value > f.most) {', 'if (false) {'),
    ('C4 a pass every 3 s', B, '#define THOR_BATT_PASS_MS 30000u', '#define THOR_BATT_PASS_MS 3000u'),
    ('C5 current negated', B, 'k[TBAT_VALUE + field] = (uint32_t)value;', 'k[TBAT_VALUE + field] = field == TBF_CURRENT ? 0u - (uint32_t)value : (uint32_t)value;'),
    ('P1 item size without upper limit', S, ' || bytes > w.most', ''),
    ('P4 old completed bit accepted', R, 'clear[c] = !(rd(gRsc, state[c]) & kCompleted);', 'clear[c] = true;'),
    ('P15 interrupt bit not looked at', R, 'done = done || (irqClear &&', 'done = done || (false && irqClear &&'),
    ('P19 old interrupt bit not waited for', R, 'look < 20 &&', 'look < 1 &&'),
    ('P20 queue looked at too rarely', A, 'pending ? 250 : 5000', 'pending ? 5000 : 5000'),
    ('P16 length of 478 not looked at', A, 'descSize < 32 || ', ''),
    ('P17 length of 443 not looked at', A, 'bytes < QCOM_SMP2P_ITEM_BYTES || ', ''),
    ('P18 old request stays queued', A, 'if (age >= THOR_ADSP_SEND_MS * 1000000ull)', 'if (false)'),
    ('P10 doorbells left on after a failure', R, 'for (uint32_t id : ids) wr(gIpcc, QCOM_IPCC_RECV_DISABLE, id);', '(void)ids;'),
    ('P13 cached item may cross the free mark', 'QcomSmem.c', 'bytes > e - last', 'bytes > e'),
    ('P14 lock taken after the wait is registered', C, '        IOLockUnlock(gLock);\n        thread_block(THREAD_CONTINUE_NULL);', '        IOLockUnlock(gLock);\n        IOLockLock(gLock); IOLockUnlock(gLock);\n        thread_block(THREAD_CONTINUE_NULL);'),
    # thor-batt=2: which passes count and when macOS is told
    ('S1 first pass counts', P, 'p->run = 0; return THOR_BATT_W_SETTLE;}', 'p->run = 0;}'),
    ('S2 two passes are enough for the first time', P, '#define THOR_BATT_FIRST_PASSES 3u', '#define THOR_BATT_FIRST_PASSES 2u'),
    ('S3 two passes are enough after unknown', P, 'p->run < (p->known ? 2u', 'p->run < (p->ever ? 2u'),
    ('S4 one pass is enough', P, '(p->known ? 2u', '(p->known ? 1u'),
    ('S5 external power needed the first time', P, '    if (!p->ever && s->value[TBF_CAPACITY] < THOR_BATT_FIRST_PCT) return THOR_BATT_W_LOW;\n', '    if (!p->ever && s->value[TBF_USB_ONLINE] != 1) return THOR_BATT_W_NO_POWER;\n    if (!p->ever && s->value[TBF_CAPACITY] < THOR_BATT_FIRST_PCT) return THOR_BATT_W_LOW;\n'),
    ('S6 published from 19 %', P, '#define THOR_BATT_FIRST_PCT 2000 ', '#define THOR_BATT_FIRST_PCT 1900 '),
    ('S7 a pass without a battery counts', P, '    if (s->value[TBF_PRESENT] != 1) return THOR_BATT_W_ABSENT;\n', ''),
    ('S8 external power needed after unknown', P, '    if (!p->ever && s->value[TBF_CAPACITY] < THOR_BATT_FIRST_PCT) return THOR_BATT_W_LOW;\n', '    if (!p->known && s->value[TBF_USB_ONLINE] != 1) return THOR_BATT_W_NO_POWER;\n    if (!p->ever && s->value[TBF_CAPACITY] < THOR_BATT_FIRST_PCT) return THOR_BATT_W_LOW;\n'),
    ('S9 20 % needed after unknown', P, 'if (!p->ever && s->value[TBF_CAPACITY] <', 'if (!p->known && s->value[TBF_CAPACITY] <'),
    ('S10 unknown after 121 s', P, '#define THOR_BATT_UNKNOWN_MS 120000u', '#define THOR_BATT_UNKNOWN_MS 121000u'),
    ('S11 never unknown', P, 'now_ms - p->told_ms <= THOR_BATT_UNKNOWN_MS) return 0;', 'now_ms) return 0;'),
    ('S12 the age counts from the later pass', P, 'p->told_ms = older_ms;', '(void)older_ms; p->told_ms = began_ms;'),
    ('S17 passes of before unknown count', P, '    p->run = 0;\n    return 1;', '    return 1;'),
    ('S18 a pass alone keeps the state', P, 'THOR_BATT_FIRST_PASSES)) return THOR_BATT_W_SETTLE;', 'THOR_BATT_FIRST_PASSES)) {p->told_ms = began_ms; return THOR_BATT_W_SETTLE;}'),
    ('S13 percent cut, not rounded', P, '(hundredths + 50) / 100', 'hundredths / 100'),
    ('S14 wrong unit', P, 'return micro / 1000;', 'return micro / 100;'),
    ('S15 unknown status told as no', P, 'status > 4 ? -1 :', 'status > 4 ? 0 :'),
    ('S16 charging without external power', P, 'if (s->value[TBF_USB_ONLINE] != 1) return 0;', 'if (false) return 0;'),
    ('V1 external power need not agree', P, 'a->value[TBF_USB_ONLINE] == b->value[TBF_USB_ONLINE] &&', ''),
    ('V2 charge need not agree', P, '(d < 0 ? -d : d) <= THOR_BATT_NEAR &&', '(void(d), true) &&'),
    ('V3 charge within 3 points', P, '#define THOR_BATT_NEAR 200 ', '#define THOR_BATT_NEAR 300 '),
    ('V4 passes any time apart', P, 'now_ms - p->last_ms <= THOR_BATT_PAIR_MS &&', '(void(now_ms), true) &&'),
    ('V5 the final warning after one pass there', P, '(thor_batt_low(a) && thor_batt_low(b))', 'thor_batt_low(b)'),
    ('V6 the final warning without CHARGE/FULL', P, 's->value[TBF_CAPACITY] < THOR_BATT_LOW && (int64_t)s->value[TBF_CHARGE] * 10000 < (int64_t)THOR_BATT_LOW * s->value[TBF_FULL];', 's->value[TBF_CAPACITY] < THOR_BATT_LOW;'),
    ('V7 no rule for the final warning', P, 'b->value[TBF_CAPACITY] >= THOR_BATT_LOW ||', 'true ||'),
    ('Q1 charge not checked against CHARGE/FULL', P, '    if (!thor_batt_fits(s)) return THOR_BATT_W_CHARGE;\n', ''),
    ('Q2 checked with 4 points', P, '#define THOR_BATT_FIT 300 ', '#define THOR_BATT_FIT 400 '),
    ('D1 defaults not known', P, '    if (thor_batt_defaults(s)) return THOR_BATT_W_SETTLE;\n', ''),
    ('D2 one number is enough for the defaults', P, 's->value[TBF_FULL] == 3500000 && s->value[TBF_CHARGE] == 3497000 && s->value[TBF_CYCLES] == 0', 's->value[TBF_CHARGE] == 3497000'),
    ('D3 cycles not looked at', P, ' && s->value[TBF_CYCLES] == 0', ''),
    ('L1 thor-batt=1 uses an old answer', C, 'if (gLate >> gField & 1u) {', 'if (gPublish && (gLate >> gField & 1u)) {'),
    ('L2 a failed read does not end the pass', C, 'return gField == TBF_FIELDS && (k[TBAT_VALID] >> field & 1u);', 'return gField == TBF_FIELDS;'),
    ('L3 a pass that is not whole is used', C, 'return whole && gUps == ups;', 'return gUps == ups;'),
    ('L4 a pass over two starts of the channel', C, 'return whole && gUps == ups;', 'return whole;'),
    ('L5 no quiet time', C, '        rest(gQuiet, [] {return gField == TBF_FIELDS;});\n', ''),
    ('L6 quiet for 60 s only', B, '#define THOR_BATT_QUIET_MS 95000u', '#define THOR_BATT_QUIET_MS 60000u'),
    ('L7 quiet although the answer came', C, 'rest(gQuiet, [] {return gField == TBF_FIELDS;});', 'if (gField != TBF_FIELDS) rest(gQuiet, [] {return false;});'),
    ('L8 always quick', C, 'else if (gQuick < THOR_BATT_QUICK) {', 'else {'),
    ('L9 never quick', C, 'else if (gQuick < THOR_BATT_QUICK) {', 'else if (false) {'),
    ('L10 quick tries not given back', C, ' gQuick = 0;\n', ' {}\n'),
    ('L11 a change not looked at again at once', C, '(verdict == THOR_BATT_PUBLISHED || !gPub.ever)) gQuick', 'true) gQuick'),
    ('L12 the answer after a quiet time without one is thrown away', C, 'gField = TBF_FIELDS; gLate = 0; return true;', 'gField = TBF_FIELDS; return true;'),
    ('L13 a late answer is used when the client runs late', C, 'gField != TBF_FIELDS && arrived >= gUntil) timedOut();', 'gField != TBF_FIELDS && (void(arrived), false)) timedOut();'),
    ('L14 a timeout is counted by both threads', C, '    if (gPublish && (gLate >> gField & 1u)) return;\n', ''),
    ('L15 a timeout is not kept', C, '    gLate |= 1u << gField;\n', ''),
    ('L16 the deadline is set after sending', C, '    if (!waitFor(gPublish ? gUntil :', '    locked([] {gUntil = nowMs() + THOR_BATT_TIMEOUT_MS; return true;});\n    if (!waitFor(gPublish ? gUntil :'),
    ('U1 unknown told as no battery', C, 'setBatteryInstalled(true);', 'setBatteryInstalled(s != nullptr);'),
    ('U2 unknown keeps a full scale', C, 'setMaxCapacity(s ? 100u : 0u);', 'setMaxCapacity(100u);'),
    ('U3 unknown without external power', C, 'const bool external = !s || ', 'const bool external = s && '),
    ('U4 unknown keeps the raw charge', C, '            drop("AppleRawCurrentCapacity");\n', ''),
    ('U5 unknown keeps IsCharging', C, 'flag(kIOPMPSIsChargingKey, s ? thor_batt_charging(s) : -1);', 'if (s) flag(kIOPMPSIsChargingKey, thor_batt_charging(s));'),
    ('U6 the error stays when the state is known again', C, '            drop(kIOPMPSErrorConditionKey);\n', ''),
    ('U7 unknown without the error', C, '            put(kIOPMPSErrorConditionKey, text);\n', ''),
    ('G6 AppleRawExternalConnected missing', C, 'flag("AppleRawExternalConnected", external);', ''),
    ('G7 warning level', C, 'setAtWarnLevel(false);', 'setAtWarnLevel(true);'),
    ('G8 critical level', C, 'setAtCriticalLevel(false);', 'setAtCriticalLevel(true);'),
    ('G9 lock held while macOS is told', C, '    gSource->tell(s);\n', '    IOLockLock(gLock); gSource->tell(s); IOLockUnlock(gLock);\n'),
    ('G10 registered before its values are there', C, '    source->tell(&gPub.last);\n    source->registerService();\n', '    source->registerService();\n    source->tell(&gPub.last);\n'),
    ('G11 made without its class', C, 'gTell = native_thor_batt_class == 2;', 'gTell = true;'),
    ('G12 thor-batt=1 publishes', A, 'thor_battery_start(batt == THOR_BATT_PUBLISH)', 'thor_battery_start(batt)'),
    ('G13 thor-batt=2 without thor-adsp=2', H, 'if (batt > 2u || thor_adsp_policy_start(level) != THOR_ADSP_DSP)', 'if (batt > 2u || (batt != 2u && thor_adsp_policy_start(level) != THOR_ADSP_DSP))'),
    ('G14 refused thor-batt kept', T, 'gBatt = policy == THOR_BATT_REFUSED ? THOR_BATT_OFF : policy;', 'gBatt = policy;'),
    ('G16 age looked at only between passes', C, '{++field; lookAge();}', '++field;'),
    ('G17 age not looked at while the channel is down', C, '[] {return gUp;})) lookAge();', '[] {return gUp;})) {}'),
    ('G18 age not looked at between passes', C, 'until, done);) lookAge();', 'until, done);) {}'),
    ('W1 p row with thor-batt=1', L, '    if (b[TBAT_PUB_ON]) {', '    {'),
    ('W2 p row: ext and chg swapped', B, '(int)(k)[TBAT_PUB_EXT], (int)(k)[TBAT_PUB_CHG]', '(int)(k)[TBAT_PUB_CHG], (int)(k)[TBAT_PUB_EXT]'),
]


def run(pkg, script='thor_adsp_start_host.sh'):
    r = subprocess.run(['bash', str(pkg / 'tests' / script), CXX, CC, str(pkg)], capture_output=True, text=True, timeout=900, env={**os.environ, 'STDS': 'gnu++2b', 'THOR_BATT_RUNS': '100'})
    text = r.stdout + r.stderr
    return r.returncode, ': error: ' in text or 'undefined reference' in text, next((l for l in text.splitlines() if 'FAIL' in l), (text.strip().splitlines() or ['?'])[-1])[:150]


with tempfile.TemporaryDirectory() as d:
    pkg = Path(d) / 'package'
    shutil.copytree(PKG, pkg)
    ROWS = 'thor_adsp_host.sh'
    for script in ('thor_adsp_start_host.sh', ROWS):
        rc, _, last = run(pkg, script)
        if rc: raise SystemExit(f'BASELINE {script} fails: {last}')
    def one(m):   # in a copy of its own
        name, f, old, new = m
        text = (pkg / f).read_text()
        if text.count(old) != 1:
            print(f'BADMUT   {name}: {text.count(old)} matches', flush=True); return 0
        with tempfile.TemporaryDirectory(dir=d) as own:
            mine = Path(own) / 'package'
            shutil.copytree(PKG, mine)
            (mine / f).write_text(text.replace(old, new))
            rc, compile_error, last = run(mine, ROWS if name.startswith('W') else 'thor_adsp_start_host.sh')
        ok = rc != 0 and not compile_error
        print(f'{"KILLED  " if ok else "COMPILE " if compile_error else "SURVIVED"} {name}: {last}', flush=True)
        return ok
    with ThreadPoolExecutor(int(os.environ.get('MUTANT_JOBS', '4'))) as pool: killed = sum(pool.map(one, M))
print(f'thor-adsp-start-mutants: {killed}/{len(M)} killed')
sys.exit(0 if killed == len(M) else 1)
