#!/usr/bin/env python3
"""T62 hand mutants: one edit each in ThorAdsp.h, ThorAdsp.cpp, AdspProbe.cpp, BatteryProbe.cpp or BootLog.c; every mutant must compile and
make package/tests/thor_adsp_host.sh fail. Linux.
  python3 package/tests/thor_adsp_mutants.py [CXX CC]
"""
import os, shutil, subprocess, sys, tempfile
from pathlib import Path
PKG = Path(__file__).resolve().parents[1]
CXX, CC = sys.argv[1:3] if len(sys.argv) > 2 else ('g++', 'gcc')
H, T, A, B, L = 'ThorAdsp.h', 'ThorAdsp.cpp', 'AdspProbe.cpp', 'BatteryProbe.cpp', 'BootLog.c'
M = [   # name, file, old (once), new
    ('P1 thor-adsp=2 surveys', H, 'level == 1u ? THOR_ADSP_SURVEY', 'level <= 2u ? THOR_ADSP_SURVEY'),
    ('P2 argument cut to 32 bits', H, 'return !level ? THOR_ADSP_OFF : level == 1u', 'return !level ? THOR_ADSP_OFF : (uint32_t)level == 1u'),
    ('P3 survey time not bounded', H, 'present && at && at <= THOR_ADSP_AT_MAX_S', 'present && at'),
    ('P4 default time', H, '#define THOR_ADSP_AT_S 120u', '#define THOR_ADSP_AT_S 12u'),
    ('M1 sheng size', H, '#define THOR_ADSP_SIZE 0x4080000ull', '#define THOR_ADSP_SIZE 0x4680000ull'),
    ('M2 overlap off by one', H, 'return a < b + bsize && b < a + asize;', 'return a <= b + bsize && b < a + asize;'),
    ('M3 only the first run compared', H, 'run && i < THOR_ADSP_MAX_RUNS && run(', 'run && i < 1u && run('),
    ('M4 missing table passes', H, 'if (!run || i == THOR_ADSP_MAX_RUNS) bad |= THOR_ADSP_MEM_NO_TABLE;', ''),
    ('S1 broken partition reads as absent', H, '(items & (THOR_ADSP_I_PART | THOR_ADSP_I_BROKEN | 1u)) == THOR_ADSP_I_PART', '!(items & 1u)'),
    ('S2 short item 443 read', H, '!(at & 3u) && bytes >= QCOM_SMP2P_ITEM_BYTES', '!(at & 3u)'),
    ('S3 another item', H, '{THOR_ADSP_ITEM_IN, 429, 478, 479, 480}', '{THOR_ADSP_ITEM_IN, 429, 478, 480, 479}'),
    ('S4 survey stores into SMEM', H, '        view.remote_pid = THOR_ADSP_PID;', '        view.remote_pid = THOR_ADSP_PID; view.in[0] = view.in[0];'),
    ('Q1 mailbox bits swapped', H, 'w24 == 0xffffu ? 1u << 9', 'w24 == 0xffffu ? 1u << 10'),
    ('L1 lid from an unread word', H, 'if (keys_taken && keys_io != 0xffffffffu)', 'if (keys_taken)'),
    ('A1 0x33 allowed', H, '#define THOR_ADSP_BM_USB_GET 0x32u', '#define THOR_ADSP_BM_USB_GET 0x33u'),
    ('A2 temperature 13 instead of 12', H, '#define THOR_ADSP_BM_BATTERY_PROPS 0x3d69du', '#define THOR_ADSP_BM_BATTERY_PROPS 0x3e69du'),
    ('A3 value not checked', H, ' || thor_adsp_le32(m + 20) != 0u', ''),
    ('A4 owner not checked', H, ' || thor_adsp_le32(m) != THOR_ADSP_BM_OWNER', ''),
    ('A5 longer messages pass', H, 'length != THOR_ADSP_BM_BYTES', 'length < THOR_ADSP_BM_BYTES'),
    ('A6 property wraps at 32', H, 'return property < 32u && ((props >> property) & 1u);', 'return (props >> (property & 31u)) & 1u;'),
    ('A7 unknown channels pass', H, 'return thor_adsp_same(channel, "IPCRTR") || thor_adsp_same(channel, "adsp_apps");', 'return 1;'),
    ('A8 channel compared by prefix', H, 'return *a == *b;\n}', 'return !*a;\n}'),
    ('G1 refused level leaves adsp= active', T, '    if (policy == THOR_ADSP_REFUSED) {', '    if (policy == THOR_ADSP_REFUSED && value > 2u) return 0;\n    if (policy == THOR_ADSP_REFUSED) {'),
    ('G2 surveys twice', T, '    if (k[TA_STATE]) return 1;   // once\n', ''),
    ('G3 writable map', T, 'kIOMapInhibitCache | kIOMapReadOnly)', 'kIOMapInhibitCache)'),
    ('G4 a map is leaked', T, 'unmap(smem); unmap(aoss); unmap(rsc);', 'unmap(smem); unmap(aoss);'),
    ('G5 mailbox store', T, '        k[TA_RSC] = win32(rsc, 0);', '        *reinterpret_cast<volatile uint32_t *>(aoss.va + 0x24) = 0xffff; k[TA_RSC] = win32(rsc, 0);'),
    ('G6 survey at once', T, '    while (uptimeS() < at) IOSleep(1000);\n', '    (void)at;\n'),
    ('G7 32-bit argument read', T, '    uint64_t value = 0;   // 64 bits: a longer number or a text is not cut down to 1', '    uint32_t value = 0;'),
    ('D1 filter dropped from sheng_adsp_send', A, 'if (!thor_adsp_send_ok(c->name, m.data, length)) {', 'if (false) {'),
    ('D2 lock kept on refusal', A, '        IOLockUnlock(gClientLock);\n        thorRefuse(THOR_ADSP_KIND_SEND, opcode);', '        thorRefuse(THOR_ADSP_KIND_SEND, opcode);'),
    ('D3 secure call reports success', A, 'thorRefuse(THOR_ADSP_KIND_START, command); return {-1, 0};', 'thorRefuse(THOR_ADSP_KIND_START, command); return {0, 0};'),
    ('D4 s9adsp= not refused', A, ' && given) refused = THOR_ADSP_R_S9ADSP;', ' && given) refused = 0;'),
    ('D5 audio probes run with thor-adsp', A, 'if (thor_adsp_probe()) return;', 'thor_adsp_probe();'),
    ('B1 battery=1 starts ShengBattery', B, 'thor_adsp_refuse(THOR_ADSP_KIND_ARG, THOR_ADSP_R_BATTERY);\n    return;', 'thor_adsp_refuse(THOR_ADSP_KIND_ARG, THOR_ADSP_R_BATTERY);\n    if (asked) {sheng_battery_start(); return;}\n    return;'),
    ('B2 fg=1 with thor-adsp', B, '    if (thor_adsp_claims()) return;\n', ''),
    ('W1 x row hides refused sends', L, 'if (t[TA_ARGS] || t[TA_SENDS] || t[TA_SCMS]) {', 'if (t[TA_ARGS] || t[TA_SCMS]) {'),
]


def run(pkg):
    r = subprocess.run(['bash', str(pkg / 'tests/thor_adsp_host.sh'), CXX, CC, str(pkg)], capture_output=True, text=True, timeout=300, env={**os.environ, 'STDS': 'gnu++2b'})
    text = r.stdout + r.stderr
    return r.returncode, 'error:' in text or 'undefined reference' in text, next((l for l in text.splitlines() if 'FAIL' in l), (text.strip().splitlines() or ['?'])[-1])[:130]


with tempfile.TemporaryDirectory() as d:
    pkg = Path(d) / 'package'
    shutil.copytree(PKG, pkg)
    rc, _, last = run(pkg)
    if rc: raise SystemExit(f'BASELINE fails: {last}')
    killed = 0
    for name, f, old, new in M:
        text = (pkg / f).read_text()
        if text.count(old) != 1:
            print(f'BADMUT   {name}: {text.count(old)} matches'); continue
        (pkg / f).write_text(text.replace(old, new))
        rc, compile_error, last = run(pkg)
        (pkg / f).write_text(text)
        ok = rc != 0 and not compile_error
        killed += ok
        print(f'{"KILLED  " if ok else "COMPILE " if compile_error else "SURVIVED"} {name}: {last}')
print(f'thor-adsp-mutants: {killed}/{len(M)} killed')
sys.exit(0 if killed == len(M) else 1)
