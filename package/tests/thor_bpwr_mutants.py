#!/usr/bin/env python3
"""Mutation check for package/ThorBpwrTests.cpp: each mutant is a copy of package/ThorBpwr.h (or BootLog.c) with one literal edit (old
text must occur exactly once); the tests must FAIL on every mutant. Not in gate5 (about 20 s).
  package/tests/thor_bpwr_mutants.py [c++]
"""
import os, shutil, subprocess, sys, tempfile

CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
H, B = 'ThorBpwr.h', 'BootLog.c'
MUTANTS = [
    # values and windows
    (H, 'rail CTL 0x203 (pull-up)', '#define THOR_BPWR_CTL_RAIL 0x201u', '#define THOR_BPWR_CTL_RAIL 0x203u'),
    (H, 'reset CTL with pull-up (0x2c3)', '#define THOR_BPWR_CTL_RESET 0x2c0u', '#define THOR_BPWR_CTL_RESET 0x2c3u'),
    (H, 'reset CTL without OE', '#define THOR_BPWR_CTL_RESET 0x2c0u', '#define THOR_BPWR_CTL_RESET 0x0c0u'),
    (H, 'pin 142 (top panel rail) instead of 143', '#define THOR_BPWR_PIN_LIST 70u, 143u, 133u', '#define THOR_BPWR_PIN_LIST 70u, 142u, 133u'),
    (H, 'pin 137 (top panel reset) instead of 133', '#define THOR_BPWR_PIN_LIST 70u, 143u, 133u', '#define THOR_BPWR_PIN_LIST 70u, 143u, 137u'),
    (H, 'cmd-db window writable', 'static inline int thor_bpwr_win_rw(unsigned w) {return w < THOR_BPWR_W_RW;}',
     'static inline int thor_bpwr_win_rw(unsigned w) {return w <= THOR_BPWR_W_RW;}'),
    (H, 'RSC window at DRV 0', 'THOR_BPWR_PIN_PAGE(133u), 0x17a20000ULL, 0x81c60000ULL}', 'THOR_BPWR_PIN_PAGE(133u), 0x17a00000ULL, 0x81c60000ULL}'),
    (H, 'ldob14 address', '#define THOR_BPWR_L13_ADDR 0x41700u', '#define THOR_BPWR_L13_ADDR 0x41800u'),
    (H, 'L13B 3200 mV', '#define THOR_BPWR_L13_MV 3000u', '#define THOR_BPWR_L13_MV 3200u'),
    (H, 'TCS 1', '#define THOR_BPWR_TCS 2u', '#define THOR_BPWR_TCS 1u'),
    (H, 'start at 30 s', '#define THOR_BPWR_START_MS 40000u', '#define THOR_BPWR_START_MS 30000u'),
    # list
    (H, '143 before L13B', '''    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_VOLTAGE, -1, THOR_BPWR_L13_MV, 0u},      //  4 vdd (L13B) 3000 mV
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, -1, 1u, 1000u},                  //  5 L13B enable
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 0u},         //  6 avdd (vdd_disp2_2v8)
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RAIL, 10000u},   //  7 then 10 ms''',
     '''    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 0u},         //  6 avdd (vdd_disp2_2v8)
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RAIL, 10000u},   //  7 then 10 ms
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_VOLTAGE, -1, THOR_BPWR_L13_MV, 0u},      //  4 vdd (L13B) 3000 mV
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, -1, 1u, 1000u},                  //  5 L13B enable'''),
    (H, 'enable before voltage', '''    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_VOLTAGE, -1, THOR_BPWR_L13_MV, 0u},      //  4 vdd (L13B) 3000 mV
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, -1, 1u, 1000u},                  //  5 L13B enable''',
     '''    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, -1, 1u, 1000u},                  //  5 L13B enable
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_VOLTAGE, -1, THOR_BPWR_L13_MV, 0u},      //  4 vdd (L13B) 3000 mV'''),
    (H, 'reset pulse L/H/L', '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_LOW, 10000u},      //  9 L, 10 ms',
     '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 10000u},      //  9 L, 10 ms'),
    (H, 'reset edge 1 ms', '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 10000u},     //  8 reset H',
     '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 1000u},     //  8 reset H'),
    (H, 'no 10 ms after 143', '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RAIL, 10000u},   //  7',
     '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RAIL, 0u},   //  7'),
    (H, 'teardown: rails before reset', '''    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 1, THOR_BPWR_IO_LOW, 1000u},        // 11 reset asserted (low)
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, 5, 0u, 1000u},                   // 12 L13B disable''',
     '''    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, 5, 0u, 1000u},                   // 12 L13B disable
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 1, THOR_BPWR_IO_LOW, 1000u},        // 11 reset asserted (low)'''),
    (H, 'teardown: 70 before 143', '''    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 6, THOR_BPWR_IO_LOW, 1000u},        // 13 avdd off
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 2, THOR_BPWR_IO_LOW, 10000u},        // 14 vddio off; 10 ms before the readback''',
     '''    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 2, THOR_BPWR_IO_LOW, 10000u},        // 14 vddio off; 10 ms before the readback
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 6, THOR_BPWR_IO_LOW, 1000u},        // 13 avdd off'''),
    (H, 'L13B disable dropped', '{THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, 5, 0u, 1000u},',
     '{THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_VOLTAGE, 5, THOR_BPWR_L13_MV, 1000u},'),
    (H, '143 off depends on 70', '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 6, THOR_BPWR_IO_LOW, 1000u},',
     '{THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 2, THOR_BPWR_IO_LOW, 1000u},'),
    (H, 'hold 200 ms', '#define THOR_BPWR_HOLD_MS 2000u', '#define THOR_BPWR_HOLD_MS 200u'),
    # guard
    (H, 'guard ignores the step index', 'if (mode != 2u || step >= THOR_BPWR_NSTEP || step < *next) return 0;',
     'if (mode != 2u || step >= THOR_BPWR_NSTEP) return 0;'),
    (H, 'guard allows on-phase skips', 'if (step != *next && step < THOR_BPWR_TEAR) return 0;', 'if (0) return 0;'),
    (H, 'guard lets a raised rail stay up', "if (thor_bpwr_seq[j].kind == THOR_BPWR_K_TLMM && thor_bpwr_seq[j].needs >= 0 && ((*done >> (unsigned)thor_bpwr_seq[j].needs) & 1u)) return 0;",
     "if (0) return 0;"),
    (H, 'guard admits any mode', 'if (mode != 2u || step >= THOR_BPWR_NSTEP', 'if (mode == 0u || step >= THOR_BPWR_NSTEP'),
    (H, 'guard checks value loosely', 'if (s->kind != kind || s->w != w || s->off != off || s->value != value) return 0;',
     'if (s->kind != kind || s->w != w || s->off != off) return 0;'),
    (H, 'vote admits 1800 mV', '(cmd_address == THOR_BPWR_L13_ADDR + THOR_BPWR_VOLTAGE && cmd_value == THOR_BPWR_L13_MV)',
     '(cmd_address == THOR_BPWR_L13_ADDR + THOR_BPWR_VOLTAGE && (cmd_value == THOR_BPWR_L13_MV || cmd_value == 1800u))'),
    (H, 'vote admits enable 2', '(cmd_value == 1u || cmd_value == 0u)', '(cmd_value <= 2u)'),
    (H, 'RSC guard: any address', 'if (off == base + l->cmd_addr) return value == cmd_address;', 'if (off == base + l->cmd_addr) return 1;'),
    (H, 'RSC guard: any data', 'if (off == base + l->cmd_data) return value == cmd_value;', 'if (off == base + l->cmd_data) return 1;'),
    # (Dropping the "win_off < THOR_BPWR_RSC_TCS_BLOCK" bound is an equivalent mutant: the unsigned difference wraps and matches no
    # register, so it is not listed.)
    (H, 'RSC guard: irq_clear any', 'if (off == l->irq_clear) return value == (1u << THOR_BPWR_TCS);', 'if (off == l->irq_clear) return value != 0;'),
    (H, 'RSC guard: msgid any', 'if (off == base + l->cmd_msgid) return value == THOR_BPWR_RSC_MSGID;', 'if (off == base + l->cmd_msgid) return 1;'),
    (H, 'RSC guard: control any', 'if (off == base + l->control) return value == 0 ||', 'if (off == base + l->control) return 1 ||'),
    (H, 'RSC guard: wait_for_cmpl any', 'if (off == base + l->wait_for_cmpl) return value == 1u;', 'if (off == base + l->wait_for_cmpl) return 1;'),
    (H, 'request word without the stale bit', '(status_before_trigger & THOR_BPWR_RSC_CMD_COMPL ? THOR_BPWR_RQ_STALE : 0)', '0'),
    (H, 'done trusts a stale completion', 'return (word & THOR_BPWR_RQ_IRQ) || ((word & THOR_BPWR_RQ_COMPL) && !(word & THOR_BPWR_RQ_STALE));',
     'return (word & THOR_BPWR_RQ_IRQ) || (word & THOR_BPWR_RQ_COMPL);'),
    # plan
    (H, 'plan continues after a failure', '        if (!ok) {failed = (int)i; break;}', '        if (!ok) {failed = (int)i;}'),
    (H, 'plan skips the GPIO check', 'if (thor_bpwr_func(k[TBP_PIN + 2u * p]) != 0u) {', 'if (0) {'),
    (H, 'plan tears down everything', '        if (!went[(unsigned)thor_bpwr_seq[i].needs]) continue;', '        (void)went;'),
    (H, 'hold not from the release', '        if (i == THOR_BPWR_RELEASE) release = k[TBP_STEP + 2u * i];', '        if (i == 0) release = k[TBP_STEP + 2u * i];'),
    (H, 'no hold snapshot', '        o->hold(ctx);\n', '\n'),
    (H, 'no 1 s touch sample', '    o->sleep_us(ctx, THOR_BPWR_AFTER_MS * 1000u);\n', '\n'),
    # verdict
    (H, 'on ignores IO', "if ((h[0] & 0x3ffu) != ctl[p] || (h[1] & 3u) != 3u) on = 0;", "if ((h[0] & 0x3ffu) != ctl[p]) on = 0;"),
    (H, 'off ignores IO', "if ((e[0] & 0x3ffu) != ctl[p] || (e[1] & 3u) != 0u) off = 0;", "if ((e[0] & 0x3ffu) != ctl[p]) off = 0;"),
    (H, 'ack ignores the disable', 'static const unsigned req[3] THOR_BPWR_CONST = {4u, 5u, 12u};', 'static const unsigned req[3] THOR_BPWR_CONST = {4u, 5u, 5u};'),
    (H, 'touch ignores failed frames', '            if ((s != 2u && b[2] == a[2]) || b[3] != a[3]) touch = 0;', '            if (s != 2u && b[2] == a[2]) touch = 0;'),
    (H, 'pass with touch not running', 'k[TBP_REF] == 0 && touch == 1u;', 'k[TBP_REF] == 0 && touch != 0u;'),
    (H, 'pass ignores refusals', 'on && off && ack == 7u && k[TBP_REF] == 0 && touch == 1u;', 'on && off && ack == 7u && touch == 1u;'),
    # rows
    (H, 'E row wider than 240', '#define THOR_BPWR_E_FMT "[thor bdisp] B2 E%02u t=%u.%06u %s r=%x"',
     '#define THOR_BPWR_E_FMT "[thor bdisp] B2 E%02u t=%u.%06u %s r=%x ' + 'x' * 200 + '"'),
    (H, 'rows without the B2 tag', '#define THOR_BPWR_V_FMT "[thor bdisp] B2 V', '#define THOR_BPWR_V_FMT "[thor bdisp] V'),
    (B, 'rows not emitted', '    thor_bpwr_rows(native_thor_bpwr, thor_bdisp_put, &c);\n', '\n'),
    (B, 'tables not in __DATA_CONST', '#define THOR_BPWR_CONST __attribute__((section("__DATA_CONST,__const")))', '#define THOR_BPWR_CONST'),
]


def build(d, exe):
    return subprocess.run([CXX, '-std=c++17', '-O1', '-w', '-I', d, '-o', exe, os.path.join(d, 'ThorBpwrTests.cpp')],
                          capture_output=True).returncode == 0


def main():
    work = tempfile.mkdtemp(prefix='tbpmut.', dir=os.environ.get('TMPDIR'))
    try:
        base = os.path.join(work, 'base')
        os.makedirs(base)
        for f in (H, B, 'ThorBpwrTests.cpp', 'ThorInputBoard.h', 'ThorBtm.h', 'GeniI2c.h', 'QcomRpmh.h', 'QcomRpmh.c'):
            shutil.copy(os.path.join(root, 'package', f), base)
        if not build(base, os.path.join(work, 't0')) or subprocess.run([os.path.join(work, 't0')], capture_output=True).returncode:
            print('BASELINE FAILS'); return 2
        print('baseline passes')
        killed = bad = 0
        for f, name, old, new in MUTANTS:
            d = os.path.join(work, 'm')
            shutil.rmtree(d, ignore_errors=True)
            shutil.copytree(base, d)
            text = open(os.path.join(d, f)).read()
            if text.count(old) != 1:
                print(f'NOT APPLIED ({text.count(old)} matches): {name}'); bad += 1; continue
            open(os.path.join(d, f), 'w').write(text.replace(old, new))
            exe = os.path.join(d, 't')
            if build(d, exe) and subprocess.run([exe], capture_output=True).returncode == 0:
                print(f'SURVIVED: {name}'); bad += 1
            else:
                print(f'killed:   {name}'); killed += 1
        print(f'mutants: {killed} killed, {bad} survived or not applied, of {len(MUTANTS)}')
        return 1 if bad else 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
