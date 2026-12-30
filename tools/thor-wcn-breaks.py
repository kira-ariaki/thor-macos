#!/usr/bin/env python3
"""T61, T66 break tests for tools/thor-wcn-no-write.py: compile mutated copies of ThorWcn.cpp / ThorWcnUp.cpp / WifiProbe.cpp / BluetoothProbe.cpp, run the gate on
the objects and require it to FAIL (the unmutated sources must PASS). A mutant that does not apply or does not compile is a problem, not a catch.
On the Mac build host from the build directory (the board build's own kernel C++ flags, as thor-keys-breaks.py):
  python3 board/tools/thor-wcn-breaks.py --tree out/thor/macos-27.3-26C5035r/thor_macos/tree --ufs board/drivers/ShengUfs
Elsewhere: --cc 'CMD {src} {dst} {inc}' --objdump PATH --ufs DIR --cxx g++
"""
import argparse, json, shutil, subprocess, sys, tempfile
from pathlib import Path
p = argparse.ArgumentParser()
p.add_argument('--tree'); p.add_argument('--cc'); p.add_argument('--ufs', required=True)
p.add_argument('--objdump', default='/opt/homebrew/opt/llvm/bin/llvm-objdump'); p.add_argument('--tmp'); p.add_argument('--cxx', default='clang++'); p.add_argument('--only', help='run the breaks whose name contains this')
a = p.parse_args()
board = Path(__file__).resolve().parents[1]; pkg = board / 'package'
def compile_cpp(src, dst):
    if a.cc: return subprocess.run(a.cc.format(src=src, dst=dst, inc=src.parent), shell=True, capture_output=True, text=True)
    tree = Path(a.tree).resolve()
    r = json.loads((tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
    cmd, args, i = [], r['arguments'], 0
    while i < len(args):
        v = args[i]
        if v == r['file']: cmd.append(str(src))
        elif v == '-o': cmd += ['-o', str(dst)]; i += 1
        elif v in ('-MF', '-MT', '-MJ'): i += 1
        elif v == '-Xclang' and args[i + 1].startswith('-W'): i += 1
        elif not v.startswith('-W'): cmd.append(v)
        i += 1
    # The include directories build-gop-legacy-display-27.py adds for WifiProbe and BluetoothProbe.
    cmd += ['-w', '-I', str(tree / '.cache/xnu-work/osfmk'), '-I', str(src.parent), '-I', str(board / 'drivers/Ath12kWifi/include'),
            '-I', str(board / 'drivers/QcaBluetooth/include'), '-I', str(tree / 'kits/Sm8550Platform')]
    return subprocess.run(cmd, cwd=r['directory'], capture_output=True, text=True)
P, Q = 'ThorWcnUp.cpp', 'ThorWcnUp.h'
K, KH = 'ThorWcnClk.cpp', 'ThorWcnClk.h'
W, H, F, B, U, G = 'ThorWcn.cpp', 'ThorWcn.h', 'WifiProbe.cpp', 'BluetoothProbe.cpp', 'NativeUfs.cpp', 'ThorUfsGate.h'
MUT = [
    ('rail-off path reintroduced: WifiProbe compiles powerRails and the old get/put again', '8a', F, [('#include "WcnPower.h"\n', '#include "WcnPower.h"\n#undef SHENG_BOARD_NO_PMIC\n#define SHENG_BOARD_NO_PMIC 0\n')]),
    ('get votes through the RPMh helper', '2', W, [('    count(TW_GETS); return ENOTSUP;',
        '    count(TW_GETS); QcomRpmhWrite q[16]; QcomRscLayout l = qcom_rsc_layout(3); uint32_t ad = 4, v = 0; return static_cast<int>(qcom_rpmh_active_request(&l, 2, &ad, &v, 1, q, 16));')]),
    ('put maps the RSC and stores (disable vote by hand)', '1', W, [('    count(TW_PUTS); return 0;',
        '    count(TW_PUTS); Win r; if (mapRead(0x17a20000ull, 0x1000, r)) *reinterpret_cast<volatile uint32_t *>(r.va + 0xd14) = 0; return 0;')]),
    ('a shared rail name in ThorWcn.o', '7', W, [('"smpg2", &r)', '"smpg4", &r)')]),
    ('the SPMI write window requested (check removed)', '3', W, [('if (!thor_wcn_win_ok(which)) return 0;', '')]),
    ('the window limit widened to 3', '3', H, [('return which <= 2u;', 'return which <= 3u;')]),
    ('EXT_WRITEL instead of READL', '5', W, [('thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);', 'thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, off, 0);'),
        ('!thor_wcn_read_ok(kind, apid, apids, rd32(core, THOR_FAN_ARB_MAP_OFF + 4u * apid), cmd)', 'apid >= apids')]),
    ('a data word stored beside the command', '5', W, [('        ch[THOR_FAN_ARB_CMD / 4] = cmd;\n', '        ch[THOR_FAN_ARB_WDATA0 / 4] = 0;\n        ch[THOR_FAN_ARB_CMD / 4] = cmd;\n')]),
    ('the lock not taken', '5', W, [('bool lock() {return thor_spmi_lock();}', 'bool lock() {return true;}')]),
    ('core and cnfg mapped writable', '4', W, [('kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly', 'kIOMapAnywhere | kIOMapInhibitCache')]),
    ('allow-list widened by one PPID', '10', H, [('#define THOR_WCN_PPID_S5G 0x6a7u', '#define THOR_WCN_PPID_S5G 0x6a1u')]),
    ('allow-list widened by one offset (MODE 0x45)', '10', H, [('off == 0x08u || off == 0x40u', 'off == 0x08u || off == 0x45u || off == 0x40u')]),
    ('wifi>=2 not asked: the gate removed from sheng_wifi_probe', '8b', F, [('if (stage >= 2) {if (!thor_wcn_wifi_allowed(stage))', 'if (false) {if (!thor_wcn_wifi_allowed(stage))')]),
    ('the thread starts for wifi>=2', '8b', F, [('native_wifi_stats[0] = static_cast<uint32_t>(-9); return;}', 'native_wifi_stats[0] = static_cast<uint32_t>(-9);}')]),
    ('wifi=2 slips past the question', '8b', F, [('if (stage >= 2) {if (!thor_wcn_wifi_allowed', 'if (stage >= 4) {if (!thor_wcn_wifi_allowed')]),
    ('Bluetooth votes for itself', '9', B, [('e=sheng_wcn_power_get(SHENG_WCN_BLUETOOTH);if(e)return -e;', '{extern int qcom_rpmh_vote_again(unsigned);e=qcom_rpmh_vote_again(1);}if(e)return -e;')]),
    ('built level raised without the level', '10', H, [('#define THOR_WCN_BUILT 6u', '#define THOR_WCN_BUILT 7u')]),
    ('storage: stream 0x1401 on wifi>=2 alone', '12', U, [('thor_ufs_wifi_stream_ok (wifi, thorUfsArg ("thor-wcn", &wcn), wcn);', 'wifi >= 2;')]),
    ('storage: the level rule loosened', '12', G, [('return wifi >= 2u && level >= kThorUfsWcnStream;', 'return wifi >= 2u;')]),
    # T73, thor-wd=2
    ('wd: the heartbeat words written', '2b', W, [('    for (unsigned s = 0;; ++s) {\n        const int r', '    const_cast<volatile uint32_t *>(d)[TW_SEEN] = 1;\n    for (unsigned s = 0;; ++s) {\n        const int r')]),
    ('wd: the words used elsewhere', '2b', W, [('    w[TWU_RUN] = w[TW_ARG];', '    native_thor_wd[TW_HOLD] = 1; w[TWU_RUN] = w[TW_ARG];')]),
    ('wd: the hold function called', '2', W, [('    const bool timed = resetArmed(wd);', '    extern int native_thor_wd_hold_(void) __asm__("_native_thor_wd_hold"); const bool timed = resetArmed(wd) && !native_thor_wd_hold_();')]),
    # T66a, level 2
    ('up: a store beside the guarded one', '14', P, [('    u.w = w; u.level = level;', '    *reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(w[TWU_T1])) = 0; u.w = w; u.level = level;')]),
    ('up: the guard result ignored', '14', P, [('if (win == THOR_WCN_W_VOTE || !thor_wcn_up_guard(u, win, off, value)) return false;', '(void)thor_wcn_up_guard(u, win, off, value);')]),
    ('up: a second mapping by address', '15', P, [('    u.w = w; u.level = level;', '    if (IODeviceMemory *m = IODeviceMemory::withRange(thor_wcn_windows[0].phys + 0x10000, 4096)) m->release();\n    u.w = w; u.level = level;')]),
    ('up: an SPMI helper called', '13', P, [('    u.w = w; u.level = level;', '    {extern int thor_spmi_write_once(unsigned); thor_spmi_write_once(1);} u.w = w; u.level = level;')]),
    ('up: static data', '13', P, [('    u.w = w; u.level = level;', '    static volatile uint32_t runs = 7; runs = runs + 1; u.w = w; u.level = level;')]),
    ('up: an address literal', '17', P, [('IOSleep(THOR_WCN_HOLD_MS);', 'IOSleep(THOR_WCN_HOLD_MS + (u.level == 0xf0052008u));')]),
    ('up: off vote for L15B in the list', '16', Q, [('{THOR_WCN_R_S5G, THOR_WCN_VRM_ENABLE, 5}', '{THOR_WCN_R_L15B, THOR_WCN_VRM_ENABLE, 2}')]),
    ('up: off vote for L15B admitted by the rule', '16', Q, [('(data == 0u && r != THOR_WCN_R_L15B)', 'data == 0u')]),
    ('up: another address approved for S2G', '16', Q, [('{0x44000u, 0x40400u,', '{0x44000u, 0x40500u,')]),
    ('up: S5G above the DT maximum', '16', H, [('set == 2u ? 1000u : 0u;\n    if (kind == THOR_WCN_S2G)', 'set == 2u ? 1008u : 0u;\n    if (kind == THOR_WCN_S2G)')]),
    ('up: the database window writable', '16', Q, [('THOR_WCN_DB_BYTES, 0, 2}', 'THOR_WCN_DB_BYTES, 1, 2}')]),
    ('up: a shared supply name', '7', Q, [('{"smpg5", "smpg2",', '{"smpg5", "smpg4",')]),
    # T66b, level 3
    ('clk: shared vote word without the guard', '14b', P, [('        if (thor_wcn_up_guard(u, THOR_WCN_W_VOTE, off, (thor_wcn_up_read(u, THOR_WCN_W_VOTE, off) & ~clear) | set))', '        if (thor_wcn_up_read(u, THOR_WCN_W_VOTE, off) != 7u)')]),
    ('clk: a second update of a vote word', '14b', P, [('    if (!steps(u, THOR_WCN_S_MUX, THOR_WCN_S_TCSR)) return false;', '    sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(u.win[THOR_WCN_W_VOTE].va + 8), 0, 0x7f); if (!steps(u, THOR_WCN_S_MUX, THOR_WCN_S_TCSR)) return false;')]),
    ('clk: a bit of the bottom touch in the vote', '16', Q, [('#define THOR_WCN_OWN_V8 0x7fu', '#define THOR_WCN_OWN_V8 0xffu')]),
    ('clk: PCIe1 GDSC in the collapse vote', '16', Q, [('#define THOR_WCN_OWN_COLLAPSE 0x9u', '#define THOR_WCN_OWN_COLLAPSE 0xbu')]),
    ('clk: another register admitted', '16', Q, [('return off == 0x01cu ? 1u : 0u;', 'return off == 0x01cu || off == 0x000u ? 1u : 0u;')]),
    ('clk: collapse votes not in the undo', '16', Q, [('THOR_WCN_NOSV, THOR_WCN_SV_COLLAPSE, THOR_WCN_S_COLLAPSE', 'THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_COLLAPSE')]),
    ('clk: PARF writable at level 3', '16', Q, [('{0x01c00000ull, 0x2000u, 4, 3}', '{0x01c00000ull, 0x2000u, 3, 3}')]),
    ('clk: the bottom touch record written', '14', P, [('    snapshot(u, 0);\n', '    snapshot(u, 0); native_thor_btm[TB_STATE] = 0;\n')]),
    # T66c, level 4
    ('link: bus master in the command store', '16', Q, [('-1, 2, 0x004, 0, 2},                     // memory space', '-1, 2, 0x004, 0, 6},                     // memory space')]),
    ('link: another root port command bit admitted by the rule', '16', Q, [('off == 0x018u ? 0xffffffu : off == 0x004u ? 6u :', 'off == 0x018u ? 0xffffffu : off == 0x004u ? 7u :')]),
    ('link: a fourth pin instead of WLAN_EN (81 BT_EN)', '16', Q, [('{0x0f150000ull,', '{0x0f151000ull,')]),
    ('link: the whole TLMM pin block', '16', Q, [('{0x0f15e000ull, 0x1000u,', '{0x0f15e000ull, 0x3000u,')]),
    ('link: configuration space writable at level 4', '16', Q, [('{0x60100000ull, 0x1000u, 5, 4}', '{0x60100000ull, 0x1000u, 4, 4}')]),
    ('link: the requester id table of PARF admitted', '16', Q, [('case 0x1000u: return ~0u;', 'case 0x1000u: case 0x1c00u: return ~0u;')]),
    ('link: another PHY value', '16', 'WifiPcieTables.h', [('{0x00cc, 0x62}', '{0x00cc, 0x63}')]),
    ('link: a pin not restored', '16', Q, [('THOR_WCN_NOSV, THOR_WCN_SV_T80, THOR_WCN_S_T80', 'THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_T80')]),
    ('link: PHY left out of the undo', '16', Q, [('THOR_WCN_S_PHY_PWR, 2, wifi_phy::kPowerDownControl, 3, 0}', 'THOR_WCN_S_PHY_PWR, 2, wifi_phy::kPowerDownControl, 0, 3}')]),
    ('link: a direct store to the root port', '14', P, [('    note(u, TWL_ID, id);\n', '    note(u, TWL_ID, id); *reinterpret_cast<volatile uint32_t *>(u.win[THOR_WCN_W_DBI].va + 4) = 6;\n')]),
    # T69a, level 5
    ('ep: bus master in the command store', '16', Q, [('{THOR_WCN_W_CFG, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x004, 0, 2}', '{THOR_WCN_W_CFG, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x004, 0, 6}')]),
    ('ep: another command bit admitted by the rule', '16', Q, [('off == 0x010u || off == 0x014u ? ~0u : off == 0x004u ? 6u : 0u;', 'off == 0x010u || off == 0x014u ? ~0u : off == 0x004u ? 7u : 0u;')]),
    ('ep: BAR0 writable', '16', Q, [('{0x60400000ull, 0x200000u, 6, 5}', '{0x60400000ull, 0x200000u, 5, 5}')]),
    ('ep: another requester in the table', '16', Q, [('#define THOR_WCN_SID_VALUE 0x01000100u', '#define THOR_WCN_SID_VALUE 0x02000100u')]),
    ('ep: another stream offset', '16', Q, [('#define THOR_WCN_SID_VALUE 0x01000100u', '#define THOR_WCN_SID_VALUE 0x01000200u')]),
    ('ep: bypass not put back', '16', Q, [('THOR_WCN_NOSV, THOR_WCN_SV_BYPASS, THOR_WCN_S_BYPASS', 'THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_BYPASS')]),
    ('ep: region 1 wider than the window', '16', Q, [('0x210, ~0u, 0x63ffffff}', '0x210, ~0u, 0x6fffffff}')]),
    ('ep: a direct store to the BAR', '14', P, [('    note(u, TWE_ST, 6);\n', '    note(u, TWE_ST, 6); *reinterpret_cast<volatile uint32_t *>(u.win[THOR_WCN_W_BAR].va + 0x38) = 2;\n')]),
    ('ep: the SMMU written', '13', P, [('    u.w = w; u.level = level;', '    {extern int sm8550_apps_smmu_write(unsigned); sm8550_apps_smmu_write(1);} u.w = w; u.level = level;')]),
    ('ep: WifiProbe endpointProbe compiled again', '8c', F, [('#if !SHENG_BOARD_NO_PMIC   // T69: AYN Thor: ThorWcnUp.cpp does these steps through its guarded lists', '#if 1'), ('#if !SHENG_BOARD_NO_PMIC   // T69\n#line 1680\n', '#if 1\n#line 1680\n')]),
    ('ep: a second switch', '17', P, [('    note(u, TWE_ST, 6);\n', '    switch (u.w[TWE_EE]) {case 0: IOSleep(3); break; case 1: IODelay(7); break; case 2: note(u, 5, 9); break; case 3: IOSleep(11); break; case 4: IODelay(5); break; case 5: note(u, 6, 1); break; case 6: IOSleep(17); break; case 7: note(u, 8, 2); break;}\n    note(u, TWE_ST, 6);\n')]),
    ('storage: built level apart from this one', '12', G, [('kThorUfsWcnBuilt = 6u', 'kThorUfsWcnBuilt = 5u')]),
    # T69b, level 6
    ('drv: another MSI address', '16', Q, [('return value == THOR_WCN_MSI_ADDR;', 'return !(value & 0xfffu);')]),
    ('drv: BAR0 open to the driver', '16', Q, [('    if (!u->cap || !u->msi) return false;\n', '    if (!u->cap || !u->msi) return false;\n    if (off == 0x10u) return true;\n')]),
    ('drv: the MSI vector mask open to the driver', '16', Q, [('(u->msi64 && off == u->msi + 0x0cu)', 'off == u->msi + 0x0cu')]),
    ('drv: any link control bit', '16', Q, [('return !(value >> 16) && !(diff & 0xfffcu);', 'return !(value >> 16);')]),
    ('drv: PERST# left out of the undo', '16', Q, [('THOR_WCN_S_RP_MASTER, 1, 4, 2, 0}', 'THOR_WCN_S_RP_MASTER, 1, 4, 0, 2}')]),
    ('drv: bus master off after PERST#', '16', Q, [('THOR_WCN_S_EP_MASTER, 1, 0x004, 4, 0}', 'THOR_WCN_S_EP_MASTER, 1, 0x004, 0, 4}')]),
    ('drv: configuration store past the guard', '14', P, [('    const bool ok = thor_wcn_up_store(u, THOR_WCN_W_CFG, off, value);\n', '    const bool ok = thor_wcn_up_store(u, THOR_WCN_W_CFG, off, value); if (!ok) *reinterpret_cast<volatile uint32_t *>(u->win[THOR_WCN_W_CFG].va + off) = value;\n')]),
    ('drv: MSI receiver compiled again', '8c', F, [('#if !SHENG_BOARD_NO_PMIC   // T69: the Thor polls;', '#if 1   // T69: the Thor polls;'), ('    const int msi = -1;  ', '    const int msi = msiAttach();  ')]),
    ('drv: driver thread started by the probe', '8d', F, [('if (!thor_wcn_wifi_allowed(stage)) native_wifi_stats[0] = static_cast<uint32_t>(-9); return;}', 'if (!thor_wcn_wifi_allowed(stage)) native_wifi_stats[0] = static_cast<uint32_t>(-9); else {thread_t t = nullptr; kernel_thread_start(thorThread, nullptr, &t);} return;}')]),
    # T72a, wmsi=1
    ('msi: another vector set', '16', Q, [('#define THOR_WCN_MSI_VECTORS 0xffffu', '#define THOR_WCN_MSI_VECTORS 0x1ffffu')]),
    ('msi: another message address', '16', Q, [('#define THOR_WCN_MSI_ADDR 0x10000000u', '#define THOR_WCN_MSI_ADDR 0x10001000u')]),
    ('msi: receiver not switched off by the undo', '16', Q, [('THOR_WCN_S_MSI_ON, 1, THOR_WCN_MSI_EN, ~0u, 0}', 'THOR_WCN_S_MSI_ON, 1, THOR_WCN_MSI_EN, ~0u, 0xffffu}')]),
    ('msi: status register open to the steps', '16', Q, [('off <= THOR_WCN_MSI_MASK) ? ~0u', 'off <= THOR_WCN_MSI_STATUS) ? ~0u')]),
    ('msi: acknowledges bits it has not seen', '16', Q, [('&& value && !(value & ~(live & THOR_WCN_MSI_VECTORS));', '&& value && !(value & ~THOR_WCN_MSI_VECTORS);')]),
    ('msi: acknowledges after the undo began', '16', Q, [('u->up > THOR_WCN_S_MSI_ON && !u->down && value', 'u->up > THOR_WCN_S_MSI_ON && value')]),
    ('msi: another line attached (msi1)', '18', Q, [('#define THOR_WCN_MSI_INTID (32u + 141u)', '#define THOR_WCN_MSI_INTID (32u + 142u)')]),
    ('msi: attached edge-triggered', '18', P, [('THOR_WCN_MSI_INTID, false, thor_wcn_msi_irq', 'THOR_WCN_MSI_INTID, true, thor_wcn_msi_irq')]),
    ('msi: handler sleeps', '18', P, [('            sheng_wifi_thor_irq(0);\n        }\n', '            sheng_wifi_thor_irq(0); IOSleep(1);\n        }\n')]),
    ('msi: handler stores past the guard', '14', P, [('    if (status && !thor_wcn_up_store(u, THOR_WCN_W_DBI, THOR_WCN_MSI_STATUS, status)) return THOR_WCN_MW_ACK;', '    if (status) *reinterpret_cast<volatile uint32_t *>(u->win[THOR_WCN_W_DBI].va + THOR_WCN_MSI_STATUS) = status;')]),
    ('msi: configuration stores from the handler', '18', P, [('    if (status) sheng_wifi_thor_irq(status);\n', '    if (status) {sheng_wifi_thor_irq(status); thor_wcn_cfg_write(const_cast<thor_wcn_up *>(u), 0x58, 0);}\n')]),
    # T72b, w32k=1
    ('w32k: another PPID (gpio5, the backlight)', '20', KH, [('#define THOR_WCN_CLK_PPID 0x0bau', '#define THOR_WCN_CLK_PPID 0x0bcu')]),
    ('w32k: PPID not compared for the write', '20', KH, [('apid < apids && thor_fan_map_ppid(map) == THOR_WCN_CLK_PPID && (owner', 'apid < apids && (owner')]),
    ('w32k: another owner', '20', KH, [(' && (owner & 7u) == THOR_FAN_ARB_EE;', ' && owner < 8u;')]),
    ('w32k: another offset (0x45, output strength)', '20', KH, [('{0x40, 1, 0}', '{0x45, 1, 0}')]),
    ('w32k: a sixth write', '20', KH, [('#define THOR_WCN_CLK_N 5u', '#define THOR_WCN_CLK_N 6u'), ('{0x46, 0x80, 0x80}}', '{0x46, 0x80, 0x80}, {0x43, 0, 0}}')]),
    ('w32k: another value (func2)', '20', KH, [('{0x44, 2, 0}', '{0x44, 3, 0}')]),
    ('w32k: the value not compared', '20', KH, [(' && value == thor_wcn_clk_steps[i].value;', ' && value < 0x100u;')]),
    ('w32k: the offset not compared', '20', KH, [('cmd == thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, thor_wcn_clk_steps[i].off, 0)', '(cmd >> 27) == THOR_FAN_ARB_OP_WRITEL')]),
    ('w32k: any subtype', '20', KH, [('subtype == THOR_WCN_CLK_SUBTYPE && ', '')]),
    ('w32k: any register state', '20', KH, [('thor_wcn_clk_known(i, live) &&', 'i < THOR_WCN_CLK_N &&')]),
    ('w32k: a read beyond the list', '20', KH, [('return off == 4u || off == 5u;', 'return off == 4u || off == 5u || off == 0x10u;')]),
    ('w32k: the guard skipped', '21', K, [('    if (!thor_wcn_clk_write_ok(', '    if (p.apid > 1024u && !thor_wcn_clk_write_ok(')]),
    ('w32k: written without the lock', '19', K, [('    bool lock() {return thor_spmi_lock();}\n    void unlock() {thor_spmi_unlock();}', '    bool lock() {return true;}\n    void unlock() {}')]),
    ('w32k: a second writer', '19', K, [('    *at = 0;\n    return THOR_WCN_CW_NONE;', '    *at = 0;\n    Io io = {reinterpret_cast<volatile uint32_t *>(p.win[3].va)}; io.wdata(0); io.command(0x460);\n    return THOR_WCN_CW_NONE;')]),
    ('w32k: an arbiter address of its own', '19', K, [('    const uint64_t base = thor_fan_arb_phys(which);', '    const uint64_t base = which == 3u ? 0x0c500000ull : thor_fan_arb_phys(which);')]),
    ('w32k: static data', '19', K, [('    p.apid = 0;\n', '    static volatile uint32_t runs = 7; runs = runs + 1;\n    p.apid = 0;\n')]),
    ('w32k: a store through a mapped window', '19', K, [('    *at = 0;\n    return THOR_WCN_CW_NONE;', '    *at = 0;\n    *reinterpret_cast<volatile uint32_t *>(p.win[1].va) = 0;\n    return THOR_WCN_CW_NONE;')]),
    ('w32k: at level 5', '21', P, [('level >= 6u && w[TWC_ARG]', 'level >= 5u && w[TWC_ARG]')]),
    ('w32k: without the argument', '21', P, [('level >= 6u && w[TWC_ARG] && ', 'level >= 6u && ')]),
    ('w32k: the result ignored', '21', P, [('thor_wcn_sleep_clock(w)) ok = fail(', 'thor_wcn_sleep_clock(w)) fail(')]),
    ('w32k: on by default', '21', W, [('&& clk == 1u ? 1u : 0u;', '&& clk != 1u ? 0u : 1u;')]),
    ('w32k: the observer file writes as well', '11', W, [('    const int rc = thor_spmi_read_verified(io, [] {IOSleep(THOR_SPMI_PAUSE_MS);}, cmd, value, st);\n', '    if (off == 0x100u) {thor_spmi_note q = {0, 0}; thor_spmi_write_once(io, 0, 0, &q);}\n    const int rc = thor_spmi_read_verified(io, [] {IOSleep(THOR_SPMI_PAUSE_MS);}, cmd, value, st);\n'), ('    uint32_t status() {', '    void wdata(uint32_t v) {ch[4] = v;}\n    uint32_t status() {')]),
]
if a.only: MUT = [m for m in MUT if a.only in m[0]]
problems = 0
with tempfile.TemporaryDirectory(dir=a.tmp or str(board.parent)) as tmp:
    d = Path(tmp); base = d / 'base'; src = d / 'package'; ufs = d / 'ufs'
    shutil.copytree(pkg, src); ufs.mkdir()
    for n in (U, G): shutil.copy(Path(a.ufs) / n, ufs / n)
    base.mkdir()
    for n in (W, P, F, B, K):
        c = compile_cpp(src / n, base / (n[:-4] + '.o'))
        if c.returncode: raise SystemExit(f'baseline {n} does not compile: {c.stderr[-600:]}')
    def gate(objs):
        r = subprocess.run([sys.executable, str(board / 'tools/thor-wcn-no-write.py'), '--objdump', a.objdump, '--cxx', a.cxx, '--clk', str(objs[K])] + [str(objs[n]) for n in (W, P, F, B)] + [str(src), str(ufs)], capture_output=True, text=True)
        return r.returncode, [l.split()[1].rstrip(':') for l in r.stdout.splitlines() if l.startswith('FAIL')], r.stdout + r.stderr
    objs = {n: base / (n[:-4] + '.o') for n in (W, P, F, B, K)}
    rc, f, out = gate(objs)
    print(f'baseline (must PASS): rc={rc}'); problems += rc != 0
    if rc: print(out)
    for i, (name, want, file, edits) in enumerate(MUT, 1):
        where = (ufs if file in (U, G) else src) / file; orig = where.read_text(); text = orig
        applied = all(text.count(o) == 1 for o, _ in edits)
        for o, n in edits: text = text.replace(o, n)
        if not applied or text == orig: print(f'B{i:02d} NOT APPLIED: {name}'); problems += 1; continue
        where.write_text(text); mine = dict(objs)
        todo = [file] if file in (W, P, F, B, K) else [K] if file == KH else [W, P, K] if file == H else [P] if file == Q else [P, F] if file == 'WifiPcieTables.h' else []
        ok = True
        for n in todo:
            o = d / f'm{i}{n[:-4]}.o'; c = compile_cpp(src / n, o); mine[n] = o
            if c.returncode: print(f'B{i:02d} DOES NOT COMPILE: {name}: {[l for l in c.stderr.splitlines() if "error" in l][:2]}'); problems += 1; ok = False
        if ok:
            rc, f, out = gate(mine); hit = rc != 0 and want in f
            print(f'B{i:02d} {"caught" if hit else "SURVIVED" if rc == 0 else "caught by another check"}: {name}: checks {f}, expected {want}'); problems += not hit
        where.write_text(orig)
print(f'{len(MUT)} breaks: ALL CAUGHT' if not problems else f'{problems} PROBLEMS')
sys.exit(1 if problems else 0)
