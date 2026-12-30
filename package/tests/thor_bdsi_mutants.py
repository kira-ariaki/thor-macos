#!/usr/bin/env python3
"""Mutation check for package/ThorBdsiTests.cpp: each mutant is a copy of package/ThorBdsi.h (or BootLog.c) with one literal edit (old
text must occur exactly once); the tests must FAIL on every mutant. Not in gate5 (about 1 min).
  package/tests/thor_bdsi_mutants.py [c++]
"""
import os, shutil, subprocess, sys, tempfile

CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
H, B, CPP = 'ThorBdsi.h', 'BootLog.c', 'ThorBdsi.cpp'
MUTANTS = [
    # relight (thor-pwr >= 7)
    (H, 'relight after a power-off request', 'if (thor_bdsi6_req(k) & ~THOR_BDSI8_AGAIN) why |= 1u;', ''),
    (H, 'relight although B2 did not end clean', 'if (b2 != 5) why |= 2u;', ''),
    (H, 'relight while asleep', 'return lit && !__atomic_load_n((uint32_t *)(uintptr_t)(k + TBR_ASLEEP), __ATOMIC_ACQUIRE) &&', 'return lit &&'),
    (H, 'relight after a faulty undo', 'if (k[TB5_TERR] || (k[TB5_FLAGS]', 'if ((k[TB5_FLAGS]'),
    (H, 'any pending CTL_1 FLUSH accepted', '(off == 0x018u && v == 0x80020900u)', 'off == 0x018u'),
    (H, 'leftovers accepted on the first start', 'if (!k[TBR_N]) return v;', ''),
    (H, 'the undo stays claimed', '    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), 0u, __ATOMIC_RELEASE);\n', ''),
    (H, 'the blit thread words stay', 'i < TB7_WORDS_USED; ++i) k[i] = 0;', 'i < TB7; ++i) k[i] = 0;'),
    (H, 'a trigger before the start is not taken back', 'if (!thor_bdsi6_req(k)) return 0;\n    k[TB5_STATE] = 5u;', 'return 0;\n    k[TB5_STATE] = 5u;'),
    (CPP, 'heat not looked at while down', '        (void)b6Why(nullptr);', '        //'),
    # windows and allow-list
    (H, 'DSI1 window instead of DSI0', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae36000ULL,\n    0x0ae25000ULL', '{0x0af08000ULL, 0x0ae96000ULL, 0x0ae95000ULL, 0x0ae36000ULL,\n    0x0ae25000ULL'),
    (H, 'PHY1 window instead of PHY0', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae36000ULL,\n    0x0ae25000ULL', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae97000ULL, 0x0ae36000ULL,\n    0x0ae25000ULL'),
    (H, 'INTF_2 writable', 'static inline int thor_bdsi_win_rw(unsigned w) {return w < THOR_BDSI_W_RW;}',
     'static inline int thor_bdsi_win_rw(unsigned w) {return w <= THOR_BDSI_W_RW;}'),
    (H, 'pclk0 source 3 (DSI1 dsiclk)', '#define THOR_BDSI_PCLK0_CFG 0x100u', '#define THOR_BDSI_PCLK0_CFG 0x300u'),
    (H, 'byte0 source 4 (DSI1 byteclk)', '#define THOR_BDSI_BYTE0_CFG 0x201u', '#define THOR_BDSI_BYTE0_CFG 0x401u'),
    (H, 'pclk0 CFG offset = pclk1 CFG', '#define THOR_BDSI_CC_PCLK0_CFG 0x0acu', '#define THOR_BDSI_CC_PCLK0_CFG 0x0c4u'),
    (H, 'byte0 CBCR offset = byte1 CBCR', '#define THOR_BDSI_CC_BYTE0_CBCR 0x028u', '#define THOR_BDSI_CC_BYTE0_CBCR 0x030u'),
    (H, 'allow-list admits any CFG value', 'case THOR_BDSI_CC_PCLK0_CFG: return value == 0u || value == THOR_BDSI_PCLK0_CFG;', 'case THOR_BDSI_CC_PCLK0_CFG: return 1;'),
    (H, 'allow-list admits any dispcc offset', '        default: return 0;\n        }', '        default: return 1;\n        }'),
    (H, 'DSI0 limit 0x1000', 'THOR_BDSI_CONST = {0x1000u, 0x400u, 0x800u, 0x300u, 0x344u', 'THOR_BDSI_CONST = {0x1000u, 0x1000u, 0x800u, 0x300u, 0x344u'),
    # values
    (H, 'PLL decimal 0x1c', 'ST(PHY, 0x5e0, 0x1bu, 0u, PLL)', 'ST(PHY, 0x5e0, 0x1cu, 0u, PLL)'),
    (H, 'PLL outdiv /1', 'ST(PHY, 0x654, 0x1u, 0u, PLL)', 'ST(PHY, 0x654, 0x0u, 0u, PLL)'),
    (H, 'pixel divider 5', 'ST(PHY, 0x010, 0x61u, 0u, PLL)', 'ST(PHY, 0x010, 0x51u, 0u, PLL)'),
    (H, 'PHY timing byte changed', 'ST(PHY, 0x0b8, 0x13u, 0u, PHY)', 'ST(PHY, 0x0b8, 0x14u, 0u, PHY)'),
    (H, 'VREG_CTRL_0 0x53 (pre-V5_2)', 'ST(PHY, 0x020, 0x44u, 0u, PHY)', 'ST(PHY, 0x020, 0x53u, 0u, PHY)'),
    (H, 'lane 3 TX_DCTRL 0x40', 'ST(PHY, 0x398, 0x46u, 0u, LANES)', 'ST(PHY, 0x398, 0x40u, 0u, LANES)'),
    (H, 'CTRL video mode (0x1f3)', 'ST(DSI, 0x004, 0x1f5u, 1000u, CTRL)', 'ST(DSI, 0x004, 0x1f3u, 1000u, CTRL)'),
    (H, 'DMA not low power', 'ST(DSI, 0x03c, 0x14000000u, 0u, CTRL)', 'ST(DSI, 0x03c, 0x10000000u, 0u, CTRL)'),
    (H, 'CLK_CTRL 0x3f', 'ST(DSI, 0x11c, 0x23fu, 0u, RST)', 'ST(DSI, 0x11c, 0x3fu, 0u, RST)'),
    # order and polls
    (H, 'lock poll unbounded-ish (50 ms)', 'PL(PHY, 0x6b0, 0x1u, 0x1u, 5000u, LOCK)', 'PL(PHY, 0x6b0, 0x1u, 0x1u, 50000u, LOCK)'),
    (H, 'lock poll on the wrong register', 'PL(PHY, 0x6b0, 0x1u, 0x1u, 5000u, LOCK)', 'PL(PHY, 0x6b4, 0x1u, 0x1u, 5000u, LOCK)'),
    (H, 'teardown leaves CTRL on', 'TST(DSI, 0x004, 0x0u, 0u, TCTRL, 133)', 'TST(DSI, 0x004, 0x1u, 0u, TCTRL, 133)'),
    (H, 'teardown leaves PLL running', 'TST(PHY, 0x03c, 0x0u, 0u, TPLL, 106)', 'TST(PHY, 0x03c, 0x1u, 0u, TPLL, 106)'),
    (H, 'teardown keyed to the wrong step', 'TST(CC, 0x038, 0x0u, 0u, TESC, 0)', 'TST(CC, 0x038, 0x0u, 0u, TESC, 1)'),
    (H, 'teardown keeps esc0', 'TST(CC, 0x038, 0x0u, 0u, TESC, 0)', 'TST(CC, 0x038, 0x1u, 0u, TESC, 0)'),
    # dcs
    (H, '29 instead of 11', '{"11", 1, 0, {0x80050011u, 0}, 120000u}', '{"11", 1, 0, {0x80050029u, 0}, 120000u}'),
    (H, 'brightness 0xff', '{"51 40", 2, 0, {0xc0390003u, 0xff004051u}, 0u}, // 5', '{"51 40", 2, 0, {0xc0390003u, 0xff00ff51u}, 0u}, // 5'),
    (H, 'no wait after 11', '{"11", 1, 0, {0x80050011u, 0}, 120000u}', '{"11", 1, 0, {0x80050011u, 0}, 0u}'),
    (H, 'generic write as DCS 0x15', '{"f0 50", 1, 0, {0x802350f0u, 0}, 0u},          // 2', '{"f0 50", 1, 0, {0x801550f0u, 0}, 0u},          // 2'),
    (H, 'B4c f0 50 as DCS 0x15', '{"f0 50", 1, 0, {0x802350f0u, 0}, 0u},          // 4', '{"f0 50", 1, 0, {0x801550f0u, 0}, 0u},          // 4'),
    (H, 'read flag missing', '{"rd 0a", 1, 1, {0xa006000au, 0}, 0u},          // 1', '{"rd 0a", 1, 1, {0x8006000au, 0}, 0u},          // 1'),
    (H, 'odd FIFO not padded', '    const unsigned fw = k->words + (k->words & 1u);\n    if (i == 0u)', '    const unsigned fw = k->words;\n    if (i == 0u)'),
    (H, 'DMA_LEN in words', 'const uint32_t tail_val[6] = {4u * k->words,', 'const uint32_t tail_val[6] = {k->words,'),
    # guards
    (H, 'guard admits any mode', 'if ((mode != 3u && mode != 6u) || step >= THOR_BDSI_NSTEP || step < *next) return 0;', 'if (step >= THOR_BDSI_NSTEP || step < *next) return 0;'),
    (H, 'guard ignores the value', 'if (s->kind != THOR_BDSI_K_ST || s->w != w || s->off != off || s->value != value) return 0;',
     'if (s->kind != THOR_BDSI_K_ST || s->w != w || s->off != off) return 0;'),
    (H, 'guard allows skipping stores', '        for (unsigned j = *next; j < step; ++j) if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST) return 0;\n', ''),
    (H, 'teardown without its bring-up', '        if (!thor_bdsi_done(done, s->needs)) return 0;\n', ''),
    (H, 'dcs before the bring-up', '    for (unsigned j = 0; j < THOR_BDSI_TEAR; ++j) if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST && !thor_bdsi_done(done, (int)j)) return 0;\n', ''),
    (H, 'dcs any value', '    if (!thor_bdsi_pkt_store(*pkt, *idx, &o, &v) || o != off || v != value) return 0;', '    if (!thor_bdsi_pkt_store(*pkt, *idx, &o, &v) || o != off) return 0;'),
    # plan
    (H, 'no teardown after a failure', '    uint32_t refBefore = k[TBD_REF];\n    const int tf = thor_bdsi_run_list(o, ctx, k, THOR_BDSI_TEAR, THOR_BDSI_NSTEP, went, 1);',
     '    uint32_t refBefore = k[TBD_REF];\n    const int tf = failed >= 0 ? -1 : thor_bdsi_run_list(o, ctx, k, THOR_BDSI_TEAR, THOR_BDSI_NSTEP, went, 1);'),
    (H, 'B5: no B3 teardown after a B5 failure', '    const uint32_t refBefore = k[TBD_REF];\n    const int tf = thor_bdsi_run_list(o, ctx, k, THOR_BDSI_TEAR, THOR_BDSI_NSTEP, went, 1);',
     '    const uint32_t refBefore = k[TBD_REF];\n    const int tf = failed ? -1 : thor_bdsi_run_list(o, ctx, k, THOR_BDSI_TEAR, THOR_BDSI_NSTEP, went, 1);'),
    (H, 'bring-up continues after a failure', 'else {e[1] = (e[1] & ~THOR_BDSI_R_OK) | THOR_BDSI_R_REF; if (failed < 0) failed = (int)i; if (!tear) break;}',
     'else {e[1] = (e[1] & ~THOR_BDSI_R_OK) | THOR_BDSI_R_REF; if (failed < 0) failed = (int)i;}'),
    (H, 'DCS continues after a failed packet', 'for (; p < npkt; ++p) if (!thor_bdsi_send(o, ctx, k, p)) {dcs = 0; break;}',
     'for (; p < npkt; ++p) if (!thor_bdsi_send(o, ctx, k, p)) dcs = 0;'),
    (H, 'precondition ignores CTRL', 'return hw == THOR_BDSI_HW_6G_V2_7 && ctrl == 0u &&', 'return hw == THOR_BDSI_HW_6G_V2_7 &&'),
    (H, 'precondition ignores the RCG', 'pclk_cfg == 0u && byte_cfg == 0u &&', 'byte_cfg == 0u &&'),
    (H, 'INTF_2 sample skipped after', '    o->intf(ctx, 1);\n', '\n'),
    (H, 'INTF_2 slowdown not flagged', 'if (r1 == 0 || r1 * 10u < r0 * 9u)', 'if (r1 == 0 && r0 == 0)'),
    # verdict
    (H, 'pm ignores display-on', ': dcs && !(b & THOR_BDSI_PM_SLEEP_OUT) && (a & THOR_BDSI_PM_SLEEP_OUT) && !(a & THOR_BDSI_PM_DISPLAY_ON);', ': dcs && !(b & THOR_BDSI_PM_SLEEP_OUT) && (a & THOR_BDSI_PM_SLEEP_OUT);'),
    (H, 'pm ignores the before read', ': dcs && !(b & THOR_BDSI_PM_SLEEP_OUT) && (a &', ': dcs && (b | 1u) && (a &'),
    (H, 'mode 5 pm ignores the before read', '? dcs && !(b & THOR_BDSI_PM_SLEEP_OUT) && !(b & THOR_BDSI_PM_DISPLAY_ON)', '? dcs'),
    (H, 'pass ignores intf', 'v[TBDV_INTF] == 1u && touch == 1u', 'touch == 1u'),
    (H, 'pass ignores touch', 'v[TBDV_INTF] == 1u && touch == 1u', 'v[TBDV_INTF] == 1u'),
    (H, 'touch ignores failed frames', 'else if (t1[2] == t0[2] || t1[3] != t0[3]) touch = 0;', 'else if (t1[2] == t0[2]) touch = 0;'),
    (H, 'read response DI not checked', 'if ((d[THOR_BDSI_DR_RDBK] >> 24) == THOR_BDSI_DI_READ1) res |= THOR_BDSI_DR_READ;', 'res |= THOR_BDSI_DR_READ;'),
    (H, 'ACK error ignored', 'if (d[THOR_BDSI_DR_ACK] || (d[THOR_BDSI_DR_PHY] & THOR_BDSI_PHY_ERR_MASK)) res |= THOR_BDSI_DR_ERR;', 'if ((d[THOR_BDSI_DR_PHY] & THOR_BDSI_PHY_ERR_MASK)) res |= THOR_BDSI_DR_ERR;'),
    (H, 'PHY error mask dropped', '#define THOR_BDSI_PHY_ERR_MASK 0x11111u', '#define THOR_BDSI_PHY_ERR_MASK 0x0u'),
    # B4c (thor-bdisp=6): windows, allow-list, list values and order, guard, run, hold, verdict, precondition why bits
    (H, 'INTF_1 window = INTF_2', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae36000ULL,\n    0x0ae25000ULL', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae37000ULL,\n    0x0ae25000ULL'),
    (H, 'INTF_1 window = INTF_0', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae36000ULL,\n    0x0ae25000ULL', '{0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae35000ULL,\n    0x0ae25000ULL'),
    (H, 'INTF_1 limit 0x1000', 'THOR_BDSI_CONST = {0x1000u, 0x400u, 0x800u, 0x300u, 0x344u', 'THOR_BDSI_CONST = {0x1000u, 0x400u, 0x800u, 0x1000u, 0x344u'),
    (H, 'INTF_1 allow-list admits any value', 'if (thor_bdsi_i1_regs[i][0] == off) return value == thor_bdsi_i1_regs[i][1] || value == thor_bdsi_i1_regs[i][2];',
     'if (thor_bdsi_i1_regs[i][0] == off) return 1;'),
    (H, 'INTF_1 allow-list admits any offset', '        if (thor_bdsi_i1_regs[i][0] == off) return value == thor_bdsi_i1_regs[i][1] || value == thor_bdsi_i1_regs[i][2];\n    return 0;',
     '        if (thor_bdsi_i1_regs[i][0] == off) return value == thor_bdsi_i1_regs[i][1] || value == thor_bdsi_i1_regs[i][2];\n    return 1;'),
    (H, 'INTF_1 allow-list admits TPG_ENABLE', '    {0x064u, 0x045f0028u, 0u},', '    {0x064u, 0x045f0028u, 0u}, {0x100u, 0x1u, 0x0u},'),
    (H, 'INTF_1 allow-list admits 0x08c again', '    {0x064u, 0x045f0028u, 0u},', '    {0x064u, 0x045f0028u, 0u}, {0x08cu, 0x11u, 0x10u},'),
    (H, 'INTF_1 allow-list admits 0x0b8 again', '    {0x064u, 0x045f0028u, 0u},', '    {0x064u, 0x045f0028u, 0u}, {0x0b8u, 0x10u, 0x10u},'),
    (H, 'B4c guard admits mode 3', 'if (mode != 6u || b3next != THOR_BDSI_UP_NEXT ||', 'if (b3next != THOR_BDSI_UP_NEXT ||'),
    (H, 'B4c guard admits retired mode 5', 'if (mode != 6u || b3next != THOR_BDSI_UP_NEXT ||', 'if ((mode != 6u && mode != 5u) || b3next != THOR_BDSI_UP_NEXT ||'),
    (H, 'retired mode 4 admitted by the B3 list guard', 'if ((mode != 3u && mode != 6u) || step >= THOR_BDSI_NSTEP', 'if ((mode != 3u && mode != 6u && mode != 4u) || step >= THOR_BDSI_NSTEP'),
    (H, 'retired mode 5 admitted by the B3 list guard', 'if ((mode != 3u && mode != 6u) || step >= THOR_BDSI_NSTEP', 'if ((mode != 3u && mode != 6u && mode != 5u) || step >= THOR_BDSI_NSTEP'),
    # (INTF_1 admitted in retired mode 5 by thor_bdsi_admit's I1 line alone is an equivalent mutant: thor_bdsi4_take, thor_bdsi_seq_take
    #  and thor_bdsi_dcs_take each refuse mode 5 themselves, and ThorBdsi.cpp's guard refuses gMode 5 before admit.)
    (H, 'mode 5 B3 sends the init itself (old B4)', '#define THOR_BDSI_PKT_B4B 2u', '#define THOR_BDSI_PKT_B4B 7u'),
    (H, 'HSYNC period 1149', 'S4(I1, 0x008, 0x047c0004u, 0u)', 'S4(I1, 0x008, 0x047d0004u, 0u)'),
    (H, 'INTF_CONFIG as T34 (B4)', 'S4(I1, 0x004, 0x80800000u, 0u)', 'S4(I1, 0x004, 0x00800000u, 0u)'),
    (H, 'PANEL_FORMAT 0x213f', '    {0x090u, 0x2100u, 0x2100u},', '    {0x090u, 0x213fu, 0x2100u},'),
    (H, 'UNDERFLOW_COLOR B0 0xff', '#define THOR_BDSI_UNDERFLOW_RED 0x00ff0000u', '#define THOR_BDSI_UNDERFLOW_RED 0x000000ffu'),
    (H, 'UNDERFLOW_COLOR back to B4b grey (allow-list)', "    {0x048u, 0x00ff0000u, 0u},", "    {0x048u, 0x00404040u, 0u},"),
    (H, 'UNDERFLOW_COLOR grey in the list', 'S4(I1, 0x048, 0x00ff0000u, 0u)', 'S4(I1, 0x048, 0x00404040u, 0u)'),
    (H, 'UNDERFLOW_COLOR red at half', "    {0x048u, 0x00ff0000u, 0u},", "    {0x048u, 0x00800000u, 0u},"),
    (H, 'INTF_1 setup out of upstream order (CONFIG first)',
     'S4(I1, 0x008, 0x047c0004u, 0u), S4(I1, 0x00c, 0x00163630u, 0u), S4(I1, 0x014, 0x000011f0u, 0u), S4(I1, 0x03c, 0x045f0028u, 0u),  // 22-25\n'
     '    S4(I1, 0x01c, 0x000035d0u, 0u), S4(I1, 0x024, 0x0015ee6fu, 0u), S4(I1, 0x048, 0x00ff0000u, 0u), S4(I1, 0x0a8, 0x3u, 0u),          // 26-29\n'
     '    S4(I1, 0x004, 0x80800000u, 0u),',
     'S4(I1, 0x004, 0x80800000u, 0u), S4(I1, 0x00c, 0x00163630u, 0u), S4(I1, 0x014, 0x000011f0u, 0u), S4(I1, 0x03c, 0x045f0028u, 0u),  // 22-25\n'
     '    S4(I1, 0x01c, 0x000035d0u, 0u), S4(I1, 0x024, 0x0015ee6fu, 0u), S4(I1, 0x048, 0x00ff0000u, 0u), S4(I1, 0x0a8, 0x3u, 0u),          // 26-29\n'
     '    S4(I1, 0x008, 0x047c0004u, 0u),'),
    (H, 'timing engine before DISPLAY_DATA_HCTL',
     'S4(I1, 0x064, 0x045f0028u, 0u),            // 30-33\n    S4(I1, 0x000, 0x1u, 0u),',
     'S4(I1, 0x000, 0x1u, 0u),            // 30-33\n    S4(I1, 0x064, 0x045f0028u, 0u),'),
    (H, 'VID_CFG0 changed', 'S4(DSI, 0x010, 0x9130u, 0u)', 'S4(DSI, 0x010, 0x9131u, 0u)'),
    (H, 'ACTIVE_H changed', 'S4(DSI, 0x024, 0x04600028u, 0u)', 'S4(DSI, 0x024, 0x04610028u, 0u)'),
    (H, '29 before 11 (init order)', 'P4(6u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 120000u),     // 13-15 11, 120 ms\n'
     '    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(7u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),          // 16-18 51 40 00\n'
     '    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(0u, -1),',
     'P4(0u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 120000u),     // 13-15 11, 120 ms\n'
     '    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(7u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),          // 16-18 51 40 00\n'
     '    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(6u, -1),'),
    (H, 'panel init before video mode (B4 order)', '    S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),     // 6 CTRL 0x1f3', '    S4(DSI, 0x004, 0x1f5u, 0u),     // 6 CTRL 0x1f3'),
    (H, 'packet without the command engine opened', 'S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(4u, -1)', 'S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u), P4(4u, -1)'),
    (H, '29 replaced by 28 in the bring-up', '{"29", 1, 0, {0x80050029u, 0}, 0u}', '{"29", 1, 0, {0x80050028u, 0}, 0u}'),
    (H, 'brightness 0xff in B4c', '{"51 40", 2, 0, {0xc0390003u, 0xff004051u}, 0u}, // 7', '{"51 40", 2, 0, {0xc0390003u, 0xff00ff51u}, 0u}, // 7'),
    (H, 'no 120 ms after 11', 'THOR_BDSI4_CTRL_VID, 120000u),     // 13-15', 'THOR_BDSI4_CTRL_VID, 0u),     // 13-15'),
    (H, 'no 28 ms after 29', 'THOR_BDSI4_CTRL_VID, 28000u),      // 19-21', 'THOR_BDSI4_CTRL_VID, 0u),      // 19-21'),
    (H, 'CTRL video 0x1f5', '#define THOR_BDSI4_CTRL_VID 0x1f3u', '#define THOR_BDSI4_CTRL_VID 0x1f5u'),
    (H, 'teardown leaves the timing engine on', 'T4(I1, 0x000, 0x0u, 20000u, 34)', 'T4(I1, 0x000, 0x1u, 20000u, 34)'),
    (H, 'teardown leaves CONFIG2 off T34', 'T4(I1, 0x060, 0x110u, 0u, 32)', 'T4(I1, 0x060, 0x0u, 0u, 32)'),
    (H, 'teardown leaves CONFIG 0x80800000', 'T4(I1, 0x004, 0x00800000u, 0u, 30)', 'T4(I1, 0x004, 0x80800000u, 0u, 30)'),
    (H, 'teardown leaves UNDERFLOW_COLOR red', 'T4(I1, 0x048, 0x0u, 0u, 28)', 'T4(I1, 0x048, 0x00ff0000u, 0u, 28)'),
    (H, 'teardown leaves VID_CFG0', 'T4(DSI, 0x010, 0x20008000u, 0u, 0)', 'T4(DSI, 0x010, 0x9130u, 0u, 0)'),
    (H, 'no 10 after B4c', 'P4(2u, -2),', 'P4(2u, 99),'),
    (H, 'hold 3 s', '#define THOR_BDSI4_HOLD_US 30000000u', '#define THOR_BDSI4_HOLD_US 3000000u'),
    (H, 'lit cap 90 s', '#define THOR_BDSI4_LIT_CAP_US 55000000u', '#define THOR_BDSI4_LIT_CAP_US 90000000u'),
    (H, 'B4c guard skips ahead', '        if (i != g->next) return 0;\n', ''),
    (H, 'B4c guard ignores the value', '} else if (s->w != w || s->off != off || s->value != value) return 0;', '} else if (s->w != w || s->off != off) return 0;'),
    (H, 'B4c guard before B3 packets 0..1', 'b3pkt != THOR_BDSI_PKT_B4B || b3idx != 0u) return 0;', 'b3idx != 0u) return 0;'),
    (H, 'B4c guard admits extra hold reads', 'if (g->next != THOR_BDSI4_NUP || g->holds >= THOR_BDSI4_MAXHOLD) return 0;', 'if (g->next != THOR_BDSI4_NUP) return 0;'),
    (H, 'B3 teardown under the lit panel', '    if (mode == 6u && step >= THOR_BDSI_TEAR && !thor_bdsi4_closed(&s->g4)) return 0;\n', ''),
    (H, 'B4c starts without the 0A precondition', 'thor_bdsi4_run(o, ctx, k, pm && k[TB4_PRE_WHY] == 0u);', 'thor_bdsi4_run(o, ctx, k, k[TB4_PRE_WHY] == 0u);'),
    (H, 'B4c starts with INTF_1 precondition failed', 'thor_bdsi4_run(o, ctx, k, pm && k[TB4_PRE_WHY] == 0u);', 'thor_bdsi4_run(o, ctx, k, pm);'),
    (H, 'B4c precondition not recorded', '            if (pm) k[TB4_PRE_WHY] = thor_bdsi4_pre_why(o, ctx, k);\n', ''),
    (H, 'B4c precondition ignores INTF_2 sample', '    if (!k[TBD_I + 3u]) why |= THOR_BDSI4_PRE_INTF2;\n', ''),
    (H, 'B4c precondition ignores the MDP clock', '    if (o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_MDP_CBCR) & THOR_BDSI_CBCR_OFF) return why | THOR_BDSI4_PRE_MDPCLK;\n', ''),
    (H, 'B4c precondition ignores TE', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_TE) != 0u) why |= THOR_BDSI4_PRE_TE;\n', ''),
    (H, 'B4c precondition ignores a running INTF_1', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_STATUS) & 1u) why |= THOR_BDSI4_PRE_RUN;\n', ''),
    (H, 'B4c precondition ignores TPG_EN', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_TPG_EN) != 0u) why |= THOR_BDSI4_PRE_TPG;\n', ''),
    (H, 'B4c precondition ignores CONFIG2', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_CONFIG2) != 0x110u) why |= THOR_BDSI4_PRE_CFG2;\n', ''),
    (H, 'B4c precondition ignores CONFIG', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_CONFIG) != 0x00800000u) why |= THOR_BDSI4_PRE_CFG;\n', ''),
    (H, 'B4c precondition ignores PANEL_FORMAT', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_PANEL_FORMAT) != 0x2100u) why |= THOR_BDSI4_PRE_FMT;\n', ''),
    (H, 'B4c precondition stops at the first failure', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_TE) != 0u) why |= THOR_BDSI4_PRE_TE;',
     '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_TE) != 0u) return why | THOR_BDSI4_PRE_TE;'),
    (H, 'B4c precondition checks 0x08c again (B4b)', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_PANEL_FORMAT) != 0x2100u) why |= THOR_BDSI4_PRE_FMT;',
     '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_PANEL_FORMAT) != 0x2100u) why |= THOR_BDSI4_PRE_FMT;\n    if (o->read(ctx, THOR_BDSI_W_I1, 0x08cu) != 0x10u) why |= THOR_BDSI4_PRE_FMT;'),
    (H, 'B4c precondition checks 0x0b8 again (B4b)', '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_PANEL_FORMAT) != 0x2100u) why |= THOR_BDSI4_PRE_FMT;',
     '    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_PANEL_FORMAT) != 0x2100u) why |= THOR_BDSI4_PRE_FMT;\n    if (o->read(ctx, THOR_BDSI_W_I1, 0x0b8u) != 0x10u) why |= THOR_BDSI4_PRE_FMT;'),
    (H, 'why bits TE and RUN swapped', '#define THOR_BDSI4_PRE_TE 0x004u', '#define THOR_BDSI4_PRE_TE 0x008u'),
    (H, 'why bit CFG2 = CFG', '#define THOR_BDSI4_PRE_CFG2 0x020u', '#define THOR_BDSI4_PRE_CFG2 0x040u'),
    (H, 'S row drops why', '                 k[TB4_PRE_WHY]);', '                 0u);'),
    (H, 'bad sample does not stop the hold', 'if (!thor_bdsi4_sample(o, ctx, k, h)) {k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_BAD; break;}',
     'if (!thor_bdsi4_sample(o, ctx, k, h)) {k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_BAD;}'),
    (H, 'hold aborts on 0A != 0x9c (B4)', '    return x[TB4H_WHY] == 0u;', '    return x[TB4H_WHY] == 0u && ((d[THOR_BDSI_DR_RDBK] >> 16) & 0xffu) == THOR_BDSI4_PM_LIT;'),
    (H, 'hold aborts on a FIFO status bit', '    if (x[TB4H_ACK] || d[THOR_BDSI_DR_ACK]) why |= THOR_BDSI4_WHY_ACK;',
     '    if (x[TB4H_ACK] || d[THOR_BDSI_DR_ACK] || (x[TB4H_FIFO] & THOR_BDSI_FIFO_ERR_MASK)) why |= THOR_BDSI4_WHY_ACK;'),
    (H, 'hold ignores ACK_ERR', '    if (x[TB4H_ACK] || d[THOR_BDSI_DR_ACK]) why |= THOR_BDSI4_WHY_ACK;\n', ''),
    (H, 'hold ignores DLN0_PHY_ERR', '    if ((x[TB4H_PHY] | d[THOR_BDSI_DR_PHY]) & THOR_BDSI_PHY_ERR_MASK) why |= THOR_BDSI4_WHY_PHY;\n', ''),
    (H, 'hold ignores INTF_2 slowing', '(r2 == 0u || (uint64_t)r2 * 10u < (uint64_t)r0 * 9u)) why |= THOR_BDSI4_WHY_INTF2;', '(r2 == 0u)) why |= THOR_BDSI4_WHY_INTF2;'),
    (H, 'hold ignores touch', '    if (thor_bdsi4_touch_bad(k, h)) why |= THOR_BDSI4_WHY_TOUCH;\n', ''),
    (H, 'touch ignores new failed frames in the hold', '    return t[1] != THOR_BDSI_BTM_LOOP || t[2] == t0[2] || t[3] != t0[3];', '    return t[1] != THOR_BDSI_BTM_LOOP || t[2] == t0[2];'),
    (H, 'hz1 window 25-65', '#define THOR_BDSI4_HZ_LO 55000u', '#define THOR_BDSI4_HZ_LO 25000u'),
    (H, 'lit 0A 0x98 accepted as pm', '#define THOR_BDSI4_PM_LIT 0x9cu', '#define THOR_BDSI4_PM_LIT 0x98u'),
    (H, 'B4c pass requires pm', 'v[TB4V_PASS] = b3[TBDV_PASS] && dcs && hz1 &&', 'v[TB4V_PASS] = b3[TBDV_PASS] && dcs && pm && hz1 &&'),
    (H, 'B4c pass ignores dcs', 'v[TB4V_PASS] = b3[TBDV_PASS] && dcs && hz1 &&', 'v[TB4V_PASS] = b3[TBDV_PASS] && hz1 &&'),
    (H, 'B4c dcs ignores the init packets', 'for (unsigned p = 0; p < THOR_BDSI4_NPKT; ++p)\n        if (!thor_bdsi_pkt_ok_x(', 'for (unsigned p = 0; p < 4u; ++p)\n        if (!thor_bdsi_pkt_ok_x('),
    (H, 'B4c pass ignores INTF_2', 'hz1 && i2 == 1u && err && touch == 1u &&', 'hz1 && err && touch == 1u &&'),
    (H, 'B4c pass ignores err', 'hz1 && i2 == 1u && err && touch == 1u &&', 'hz1 && i2 == 1u && touch == 1u &&'),
    (H, 'B4c pass ignores touch', 'hz1 && i2 == 1u && err && touch == 1u &&', 'hz1 && i2 == 1u && err &&'),
    (H, 'B4c touch ignores the hold samples', '        if (touch == 1u && thor_bdsi4_touch_bad(k, h)) touch = 0;\n', ''),
    (H, 'B4c pass ignores the B4c state', 'v[TB4V_LIT] && k[TB4_STATE] == 4u &&', 'v[TB4V_LIT] &&'),
    # B5 (thor-bdisp=7): guards, ordering, retention (T44 hand mutants; each must be killed by the b5 tests)
    (H, 'B5: SRC0 admitted by the static allow-list', '    if (w == THOR_BDSI_W_DMA0 && off == THOR_BDSI5_SRC0) return 0;   // both directions need the buffer\'s phase (thor_bdsi5_guard)\n',
     ''),
    (H, 'B5: SRC0 any value (not the armed pa)', 'if (!g->pa || g->src || value != g->pa || cur != (uint64_t)g->pa) return 0;',
     'if (!g->pa || g->src || cur != (uint64_t)g->pa) return 0;'),
    (H, 'B5: SRC0 not checked against the sealed buffer now', 'if (!g->pa || g->src || value != g->pa || cur != (uint64_t)g->pa) return 0;',
     'if (!g->pa || g->src || value != g->pa) return 0;'),
    (H, 'B5: arm accepts any pa', '    g->pa = thor_bmem_map_ok(pa, THOR_BMEM_SIZE, pa, 0u) ? (uint32_t)pa : 0u;', '    g->pa = (uint32_t)pa;'),
    (H, 'B5: begin ignores the buffer why', '    if (!why && (bwhy || !pa || pa != sealed)) why |= THOR_BDSI5_WHY_BUF;',
     '    if (!why && (!pa || pa != sealed)) why |= THOR_BDSI5_WHY_BUF;'),
    (H, 'B5: begin skips the precheck', '    if (!why && !thor_bdsi5_check(o, ctx, k) && !dry) {k[TB5_STATE] = 2; return 1;}',
     '    if (!why && !dry) {thor_bdsi5_check(o, ctx, k); k[TB5_STATE] = 2; return 1;}'),
    (H, 'B5: DPU pipe after INTF_1 setup (pipe positions at TE only)', 'if (s->g4.next != (g->up < THOR_BDSI5_NUP1 ? THOR_BDSI4_I1_FIRST : THOR_BDSI4_TE) || s->g4.pidx) return 0;',
     'if (s->g4.next != THOR_BDSI4_TE || s->g4.pidx) return 0;'),
    (H, 'B5: FLUSH before INTF_MUX (order swapped)', '18, 19, 22, 23, 20, 21};', '18, 19, 20, 21, 22, 23};'),
    (H, 'B5: TE before the pipe is complete', '(i == THOR_BDSI4_TE && g->up != THOR_BDSI5_NUP)) return 0;', '(i == THOR_BDSI4_TE && g->up < THOR_BDSI5_NUP1)) return 0;'),
    (H, 'B5: SRC0 undo skipped when its store was refused', '                        if (r == 0u) up5[0] = 1;   // SRC0 refused: its outcome is unknown, so its undo (SRC0 = 0) is still issued\n', ''),
    (H, 'B5: undo stops at the first failure', '        if (!ok) ++terr;\n        thor_bdsi5_undo_set(k, d->u, ok ? 1u : 2u);', '        if (!ok) {++terr; thor_bdsi5_undo_set(k, d->u, 2u); break;}\n        thor_bdsi5_undo_set(k, d->u, 1u);'),
    (H, 'B5: TE off after the CTL_1 clear', '    {0, 35, 0}, {0, 36, 1}, {0, 40, 2},                                                  // CTRL 0x1f7, 28, TE off\n    {1, THOR_BDSI5_R_LAYER, 3},',
     '    {0, 35, 0}, {0, 36, 1}, {1, THOR_BDSI5_R_LAYER, 3}, {0, 40, 2},'),
    (H, 'B5: no fresh FLUSH at the undo', "    {2, THOR_BDSI5_R_IFLUSH, 4}, {2, THOR_BDSI5_R_FLUSH, 4},                             // INTF_FLUSH, FLUSH (a fresh command pair)\n", ''),
    (H, 'B5: B3 teardown while the pipe is still up', '    for (unsigned j = g->word ? g->down + 1u : g->down; j < THOR_BDSI5_DOWN_B4; ++j) if (thor_bdsi5_slot_due(s, g, j)) return 0;\n', ''),
    (H, 'B5: hold not capped at 55 s', '                if (o->now_us(ctx) - lit0 >= THOR_BDSI4_LIT_CAP_US) {cap = 1; step = 0x4000u; failed = 1; break;}\n            } else {',
     '            } else {'),
    (H, 'B5: inherited underrun level stops the hold', "b[6] = x[TB4H_WHY] | ((b[1] & ~prev & (1u << 28)) ? 0x10u : 0u);", "b[6] = x[TB4H_WHY] | ((b[1] & (1u << 28)) ? 0x10u : 0u);"),
    (H, 'B5: CTL_1 +0xe4 admitted', '    {THOR_BDSI_W_CTL1, 0x0f4u, 0x2u, 0u},          // INTF_ACTIVE', '    {THOR_BDSI_W_CTL1, 0x0e4u, 0x2u, 0u},          // INTF_ACTIVE'),
    (H, 'B5: PINGPONG_2 read-write', 'THOR_BDSI_W_RW, THOR_BDSI_W_INTF2 = THOR_BDSI_W_RW, THOR_BDSI_W_PP2, THOR_BDSI_W_TOP, THOR_BDSI_NWIN};',
     'THOR_BDSI_W_PP2, THOR_BDSI_W_RW, THOR_BDSI_W_INTF2 = THOR_BDSI_W_RW, THOR_BDSI_W_TOP, THOR_BDSI_NWIN};'),
    (H, 'B5: B5 windows in mode 6', '    return !thor_bdsi5_win(w) || mode == 7u;', '    return !thor_bdsi5_win(w) || mode >= 6u;'),
    (H, 'B5: unknown mode 8 accepted', '    if (w >= THOR_BDSI_NWIN || (mode != 3u && mode != 6u && mode != 7u)) return 0;', '    if (w >= THOR_BDSI_NWIN || mode < 3u) return 0;'),
    (H, 'B5: precheck skips the DMA0 synthetic idle reads', '    for (unsigned i = 0; i < 9u; ++i) thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, D, thor_bdsi5_dma_zero[i]) == 0u, 0x400u);\n', ''),
    (H, 'B5: late 0A not checked', '        if ((a & THOR_BDSI_PM_SLEEP_OUT) || (a & THOR_BDSI_PM_DISPLAY_ON)) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_PM; step = THOR_BDSI_DCS_STEP; failed = 1; break;}\n', ''),
    (H, 'B5: modes 3/6 plan accepts mode 7', '    if (k[TBD_MODE] != 3u && k[TBD_MODE] != 6u) return -20;', '    if (k[TBD_MODE] != 3u && k[TBD_MODE] != 6u && k[TBD_MODE] != 7u) return -20;'),
    # T45 thor-b5-dry and the raw precheck values (hand mutants; each must be killed by the b5 raw tests)
    (H, 'T45: dry ignored by begin (power-up allowed)', 'if (!why && !thor_bdsi5_check(o, ctx, k) && !dry) {k[TB5_STATE] = 2; return 1;}',
     'if (!why && !thor_bdsi5_check(o, ctx, k)) {k[TB5_STATE] = 2; return 1;}'),
    (H, 'T45: dry skips the precheck reads', 'if (!why && !thor_bdsi5_check(o, ctx, k) && !dry) {k[TB5_STATE] = 2; return 1;}',
     'if (!why && !dry && !thor_bdsi5_check(o, ctx, k)) {k[TB5_STATE] = 2; return 1;}'),
    (H, 'T45: dry sets no DRY why bit', 'if (dry) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_DRY; thor_bdsi5_arm(g, 0u);}', 'if (dry) {thor_bdsi5_arm(g, 0u);}'),
    (H, 'T45: dry leaves the guard armed', 'if (dry) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_DRY; thor_bdsi5_arm(g, 0u);}',
     'if (dry) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_DRY;}'),
    (CPP, 'T45: thor_bdsi5_pre returns 1 in dry mode (B2 runs)', 'sealedPa(), st, gDry) && !gDry) return 1;', 'sealedPa(), st, gDry)) return 1;'),
    (CPP, 'T45: thor_bdsi5_hold plans in dry mode', 'if (!k || gMode != 7u || gDry || k[TB5_STATE] != 2u) return;', 'if (!k || gMode != 7u || k[TB5_STATE] != 2u) return;'),
    (CPP, 'T45: guard admits stores in dry mode', '(gMode != 3u && gMode != 6u && gMode != 7u) || gDry || w', '(gMode != 3u && gMode != 6u && gMode != 7u) || w'),
    (CPP, 'T45: boot arg not read', 'if (PE_parse_boot_argn("thor-b5-dry", &dry, sizeof dry) && dry) gDry = 1u;', '(void)dry;'),
    (H, 'T45: raw value not recorded', '    if (n < THOR_BDSI5_NRAW) {k[TB5_RAW + n] = v; k[TB5_RN] = n + 1u;}', '    if (n < THOR_BDSI5_NRAW) {k[TB5_RN] = n + 1u;}'),
    (H, 'T45: raw values shifted by one slot', '{k[TB5_RAW + n] = v; k[TB5_RN] = n + 1u;}', '{k[TB5_RAW + n + 1u] = v; k[TB5_RN] = n + 1u;}'),
    (H, 'T45: raw count not reset per check', '    unsigned bit = 0;\n    k[TB5_RN] = 0;\n', '    unsigned bit = 0;\n'),
    (H, 'T45: raw value is the compare result, not the read', '    const uint32_t v = o->read(ctx, w, off);\n    const uint32_t n = k[TB5_RN];',
     '    const uint32_t v = o->read(ctx, w, off) != 0u;\n    const uint32_t n = k[TB5_RN];'),
    (H, 'T45: index map has two entries swapped (DMA0 0x128 / 0x030)', '{THOR_BDSI_W_DMA0, 0x128}, {THOR_BDSI_W_DMA0, 0x030}', '{THOR_BDSI_W_DMA0, 0x030}, {THOR_BDSI_W_DMA0, 0x128}'),
    (H, 'T45: index map names a new offset (DMA0 0x13c)', '{THOR_BDSI_W_DMA0, 0x134}, {THOR_BDSI_W_LM2, 0x004}', '{THOR_BDSI_W_DMA0, 0x13c}, {THOR_BDSI_W_LM2, 0x004}'),
    (H, 'T45: R row drops its last value', 'r < r0 + THOR_BDSI5_R_PER && r < rn && n > 0', 'r < r0 + THOR_BDSI5_R_PER && r + 1u < rn && n > 0'),
    (H, 'T45: R row wider than 240 (40 values)', '#define THOR_BDSI5_R_PER 16u', '#define THOR_BDSI5_R_PER 40u'),
    (H, 'T45: gated stop not marked', 'rn == THOR_BDSI5_RAW_CLK ? " gated" : ""', 'rn == THOR_BDSI5_RAW_CLK ? "" : ""'),
    (H, 'T45: M row detail bit off by one', 'static inline unsigned thor_bdsi5_raw_bit(unsigned r) {return r < 2u ? r : r + 2u;}',
     'static inline unsigned thor_bdsi5_raw_bit(unsigned r) {return r < 2u ? r : r + 1u;}'),
    (H, 'T45: M row window letters shifted', '"ASPIDCLNQT";   // per window', '"SPIDCLNQTA";   // per window'),
    (H, 'T45: no M row on a failure', '            if (m) emit(ctx, row, sizeof row);\n        }', '        }'),
    # T46 DMA0 +0x134 CDP_CNTL idle 0xf (T45 measured; hand mutants, each must be killed by b5 good / raw / faults)
    (H, 'T46: CDP_CNTL on value 0xb (UBWC_META added)', '    {THOR_BDSI_W_DMA0, 0x134u, 0x9u, 0xfu},', '    {THOR_BDSI_W_DMA0, 0x134u, 0xbu, 0xfu},'),
    (H, 'T46: CDP_CNTL off value back to the synthetic 0', '    {THOR_BDSI_W_DMA0, 0x134u, 0x9u, 0xfu},', '    {THOR_BDSI_W_DMA0, 0x134u, 0x9u, 0u},'),
    (H, 'T46: CDP_CNTL off value 0x9 (on = off)', '    {THOR_BDSI_W_DMA0, 0x134u, 0x9u, 0xfu},', '    {THOR_BDSI_W_DMA0, 0x134u, 0x9u, 0x9u},'),
    (H, 'T46: precheck expects 0 at +0x134', 'thor_bdsi5_rr(o, ctx, k, w, thor_bdsi5_regs[i][1]) == thor_bdsi5_regs[i][3],',
     'thor_bdsi5_rr(o, ctx, k, w, thor_bdsi5_regs[i][1]) == (thor_bdsi5_regs[i][1] == 0x134u ? 0u : thor_bdsi5_regs[i][3]),'),
    (H, 'T46: precheck accepts any +0x134 value', 'thor_bdsi5_rr(o, ctx, k, w, thor_bdsi5_regs[i][1]) == thor_bdsi5_regs[i][3],',
     '(thor_bdsi5_rr(o, ctx, k, w, thor_bdsi5_regs[i][1]) == thor_bdsi5_regs[i][3] || thor_bdsi5_regs[i][1] == 0x134u),'),
    (H, 'T46: undo restores 0 at +0x134 (plan)', '            const uint32_t v = d->kind == 2u ? thor_bdsi5_regs[d->arg][2] : thor_bdsi5_regs[d->arg][3];',
     '            const uint32_t v = d->kind == 2u ? thor_bdsi5_regs[d->arg][2] : d->arg == 11u ? 0u : thor_bdsi5_regs[d->arg][3];'),
    (H, 'T46: undo slot admits 0 at +0x134 (guard)', '        *value = d->kind == 2u ? thor_bdsi5_regs[d->arg][2] : thor_bdsi5_regs[d->arg][3];',
     '        *value = d->kind == 2u ? thor_bdsi5_regs[d->arg][2] : d->arg == 11u ? 0u : thor_bdsi5_regs[d->arg][3];'),
    (H, 'T46: undo skips +0x134', '        } else due = d->kind == 2u ? up5[THOR_BDSI5_R_FLUSH] : up5[d->arg] && d->arg != THOR_BDSI5_R_CLEAR;',
     '        } else due = d->kind == 2u ? up5[THOR_BDSI5_R_FLUSH] : up5[d->arg] && d->arg != THOR_BDSI5_R_CLEAR && d->arg != 11u;'),
    (H, 'T46: allow-list admits 0 at +0x134 too', 'return value == thor_bdsi5_regs[i][2] || value == thor_bdsi5_regs[i][3];',
     'return value == thor_bdsi5_regs[i][2] || value == thor_bdsi5_regs[i][3] || (off == 0x134u && !value);'),
    # (a mode check mutant on thor_bdsi4_verdict is equivalent: B3's verdict already fails every non-mode-6 record, packets 2..9 missing)
    (H, 'B4c pass ignores B3 pass', 'v[TB4V_PASS] = b3[TBDV_PASS] && dcs && hz1 &&', 'v[TB4V_PASS] = dcs && hz1 &&'),
    # rows
    (H, 'D row wider than 240', '#define THOR_BDSI_D_FMT "[thor bdisp] B3 D%u', '#define THOR_BDSI_D_FMT "[thor bdisp] B3 ' + 'x' * 150 + ' D%u'),
    (H, 'B4c rows say B4b', '#define THOR_BDSI4_S_FMT "[thor bdisp] B4c S', '#define THOR_BDSI4_S_FMT "[thor bdisp] B4b S'),
    (H, 'STOPPED not printed', '" STOPPED: TOP PATH DISTURBED"', '""'),
    (B, 'rows not emitted', '    thor_bdsi_rows(thor_bdsi_rec, thor_bdisp_put, &c);\n', '\n'),
    (B, 'record pointer read without acquire', '__atomic_load_n(&native_thor_bdsi, __ATOMIC_ACQUIRE)', 'native_thor_bdsi'),
    (B, 'tables not in __DATA_CONST', '#define THOR_BDSI_CONST __attribute__((section("__DATA_CONST,__const")))', '#define THOR_BDSI_CONST'),
    # T48 round B6 (thor-bdisp=8)
    (H, 'B6: undo not once (no compare-exchange)', 'if (!__atomic_compare_exchange_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), &zero, 1u, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {',
     'if (0 && !__atomic_compare_exchange_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), &zero, 1u, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {'),
    (H, 'B6: hook fallback never runs the undo', '    if (!thor_bdsi6_once(k) && thor_bdsi6_state(k) == 2u) thor_bdsi6_undo(r, k, thor_bdsi6_req(k) | THOR_BDSI6_R_FALLBACK);\n', '\n'),
    (H, 'B6: hook undoes at once, even mid bring-up', '    if (!thor_bdsi6_once(k) && thor_bdsi6_state(k) == 2u) thor_bdsi6_undo(',
     '    if (!thor_bdsi6_once(k)) thor_bdsi6_undo('),
    (H, 'cap removed in mode 7 too (the 55 s cap check)', '            if (capped) {\n                if (el < thor_bdsi4_sample_at_us[h] && o->now_us(ctx) - lit0 < THOR_BDSI4_LIT_CAP_US)',
     '            if (0) {\n                if (el < thor_bdsi4_sample_at_us[h] && o->now_us(ctx) - lit0 < THOR_BDSI4_LIT_CAP_US)'),
    (H, 'B6 keeps the 30 s hold (plan passes capped 1)', 'const int lit = thor_bdsi5_lit(r, io, ioctx, k, pa, 0u);', 'const int lit = thor_bdsi5_lit(r, io, ioctx, k, pa, 1u);'),
    (H, 'B6: thermal guard fired ignored', '    if (g[TGW_FIRED] || g[TGW_STATE] >= 3) why |= THOR_BDSI6_R_TRIP;\n', '\n'),
    (H, 'B6: hottest >= limit off by one (>)', 'g[TGW_HOT] >= g[TGW_MC]) why |= THOR_BDSI6_R_HOT;', 'g[TGW_HOT] > g[TGW_MC]) why |= THOR_BDSI6_R_HOT;'),
    (H, 'B6: snapshot stores (a hold read)', '                   f1 = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_FRAMES), fifo = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_FIFO);',
     '                   f1 = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_FRAMES), fifo = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_FIFO);\n    o->store(ctx, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, THOR_BDSI4_CTRL_VIDCMD);'),
    (H, 'B6: snapshot row cap gone (overwrites slot 0)', '        const uint32_t slot = k[TB6_KEPT] < THOR_BDSI6_NROW ? k[TB6_KEPT] : THOR_BDSI6_NROW - 1u;', '        const uint32_t slot = k[TB6_KEPT] % THOR_BDSI6_NROW;'),
    (H, 'B6: every snapshot kept (no every-10th thinning)', 'if (n < THOR_BDSI6_KEEP_FIRST || n % THOR_BDSI6_KEEP_EVERY == 0u) {', 'if (1) {'),
    (H, 'B6: log flush wait skipped', '    for (uint32_t t = 0; t < 5000u && e->rounds(e->ctx) - r0 < 2u; t += THOR_BDSI6_HOOK_STEP_MS) e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);\n', '\n'),
    (H, 'B6: B2 teardown not waited for', '        if (b == 5 || b <= -30) break;\n        e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);', '        break;\n        e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);'),
    (H, 'B6: undo loop stops at the first failed slot', '        if (!ok) ++terr;\n        thor_bdsi5_undo_set(k, d->u, ok ? 1u : 2u);\n    }',
     '        if (!ok) ++terr;\n        thor_bdsi5_undo_set(k, d->u, ok ? 1u : 2u);\n        if (!ok) break;\n    }'),
    (H, 'B6: request ignored by the lit loop (hook only)', '    uint32_t w = thor_bdsi6_req(k) | thor_bdsi6_guard_why(guard);', '    uint32_t w = thor_bdsi6_guard_why(guard);'),
    (CPP, 'B6: accepted with thor-bmem', "const uint32_t r6 = (gDry ? 1u : 0u) | (PE_parse_boot_argn(\"thor-bmem\", &bmem, sizeof bmem) && bmem ? 2u : 0u) |",
     "const uint32_t r6 = (gDry ? 1u : 0u) |"),
    (CPP, 'B6: hook not registered', 'gNotifier = registerPrioritySleepWakeInterest(b6Message, nullptr, nullptr);', 'gNotifier = nullptr;'),
    # T52 round B7b (thor-bdisp=9)
    (H, 'B7: blit started in mode 8 too', '    if (lit && k[TB6_MODE] == 9u) THOR_BDSI7_START(k);', '    if (lit) THOR_BDSI7_START(k);'),
    (H, 'B7: blit started before the panel is lit', '    if (lit && k[TB6_MODE] == 9u) THOR_BDSI7_START(k);', '    if (k[TB6_MODE] == 9u) THOR_BDSI7_START(k);'),
    (H, 'B7: blit never started', '    if (lit && k[TB6_MODE] == 9u) THOR_BDSI7_START(k);   // T52 B7b: lit and healthy: the blit thread starts\n', ''),
    (H, 'B7: blit not stopped by the undo', '    if (k[TB6_MODE] == 9u) THOR_BDSI7_STOP(k);   // T52 B7b: the blit ends for good before the first undo store\n', ''),
    (H, 'B7: stop after the undo stores', '    if (k[TB6_MODE] == 9u) THOR_BDSI7_STOP(k);   // T52 B7b: the blit ends for good before the first undo store\n    thor_bdsi5_finish(r, k);',
     '    thor_bdsi5_finish(r, k);\n    if (k[TB6_MODE] == 9u) THOR_BDSI7_STOP(k);'),
    (H, 'B7: stop in mode 8 too', '    if (k[TB6_MODE] == 9u) THOR_BDSI7_STOP(k);', '    THOR_BDSI7_STOP(k);'),
    (H, 'B7: row in mode 8 too', '        if (k[TB6_MODE] == 9u) {\n            const volatile uint32_t *b = k + TB7;', '        if (k[TB6_MODE] >= 8u) {\n            const volatile uint32_t *b = k + TB7;'),
    (H, 'B7: row never printed', 'b[B7W_WAIT_SECOND]);\n            emit(ctx, row, sizeof row);', 'b[B7W_WAIT_SECOND]);'),
    (H, 'B7: words overlap the B6 rows', '    TB7 = TB6_WORDS_USED,', '    TB7 = TB6_WORDS_USED - 4,'),
    (CPP, 'B7: accepted without legacy-second', '(b7 && !(PE_parse_boot_argn(\"legacy-second\", &second, sizeof second) && second == 1u) ? THOR_BDSI6_WHY_B7ARG : 0u);', '0u);'),
    (CPP, 'B7: legacy-second=2 accepted', '&& second == 1u) ? THOR_BDSI6_WHY_B7ARG', '&& second != 0u) ? THOR_BDSI6_WHY_B7ARG'),
    (CPP, 'B7: mode 9 recorded as 8', 'k[TB6_MODE] = b7 ? 9u : 8u;', 'k[TB6_MODE] = 8u;'),
    (CPP, 'B7: start hook not wired', '#define THOR_BDSI7_START(k) do {if (thor_bmem_b7_start) thor_bmem_b7_start((k) + TB7);} while (0)', '#define THOR_BDSI7_START(k) ((void)(k))'),
]


def build(d, exe):
    return subprocess.run([CXX, '-std=c++17', '-O1', '-w', '-I', d, '-o', exe, os.path.join(d, 'ThorBdsiTests.cpp')],
                          capture_output=True).returncode == 0


def main():
    work = tempfile.mkdtemp(prefix='tbdmut.', dir=os.environ.get('TMPDIR'))
    try:
        base = os.path.join(work, 'base')
        os.makedirs(os.path.join(base, 'package'))
        for f in (H, B, CPP, 'ThorBdsiTests.cpp', 'ThorBmem.h', 'ThorBcard.h', 'ThorThermalGuard.h', 'ThorBdisp.cpp'):   # B5 / T45 / T48 (B6)
            shutil.copy(os.path.join(root, 'package', f), os.path.join(base, 'package'))
        b0 = os.path.join(root, 'package', 'tests', 'thor-bdisp', 'b0-dsi0.txt')
        i1 = os.path.join(root, 'package', 'tests', 'thor-bdisp', 'b0-intf1.txt')
        def run(d, exe):   # a test that hangs (T48: a mutant can loop in the model's lit loop) counts as failing
            try:
                return subprocess.run([exe, '--root', d, '--intf1', i1, b0], capture_output=True, timeout=300).returncode
            except subprocess.TimeoutExpired:
                return 124
        if not build(os.path.join(base, 'package'), os.path.join(work, 't0')) or run(base, os.path.join(work, 't0')):
            print('BASELINE FAILS'); return 2
        print('baseline passes')
        killed = bad = 0
        for f, name, old, new in MUTANTS:
            d = os.path.join(work, 'm')
            shutil.rmtree(d, ignore_errors=True)
            shutil.copytree(base, d)
            path = os.path.join(d, 'package', f)
            text = open(path).read()
            if text.count(old) != 1:
                print(f'NOT APPLIED ({text.count(old)} matches): {name}'); bad += 1; continue
            open(path, 'w').write(text.replace(old, new))
            exe = os.path.join(d, 't')
            if build(os.path.join(d, 'package'), exe) and run(d, exe) == 0:
                print(f'SURVIVED: {name}'); bad += 1
            else:
                print(f'killed:   {name}'); killed += 1
        print(f'mutants: {killed} killed, {bad} survived or not applied, of {len(MUTANTS)}')
        return 1 if bad else 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
