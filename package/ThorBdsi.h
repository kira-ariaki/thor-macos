// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom panel link, round B3 (thor-bdisp=3, ThorBdsi.cpp): the pure part. Window table, the ordered store list (dispcc
// byte0/pclk0/esc0, DSI0 PHY/PLL, DSI0 controller in LP command mode, then the teardown), the DCS packets sent through the controller's
// TPG DMA FIFO, both store guards, the plan that runs it over callbacks, the native_thor_bdsi[] layout, the verdict and the
// "[thor bdisp] B3" rows. No kernel headers, no device access. Host-tested by ThorBdsiTests.cpp. C and C++ (BootLog.c includes it with
// THOR_BDSI_ROWS for the row writer).
// Approval: the device owner 2026-12-17 Q6-3 (docs/thor-bottom-display-plan.md section 4, round B3): write dispcc byte0/pclk0/esc0, the DSI0
// PHY/PLL/controller, send the panel init. B3 sends F0 50, B9 00, 11, 51 40 00, then 28, 10, with DCS 0A read before 11, after 51 and
// after 10. DCS 29 (display on) is NOT sent: the panel is a video-mode panel (PANEL :281 MIPI_DSI_MODE_VIDEO) and B3 runs no pixel
// stream, so what it would scan out after display-on is undefined; without 29 the panel stays display-off (black).
// The B2 rails and reset (ThorBpwr.h, unchanged list) are up around this round: ThorBdisp.cpp runs it inside B2's hold.
// Sources (file:line; notes docs/thor-b3-notes.md):
//   B0    = hw/thor/probe2/btmdisp/linux-btmdisp-ON-probe-btm4-20261217.txt (lit bottom panel, Armada): dsi0_ctrl :6-70 (dump offset
//           o = REG o = window offset 4 + o), dsi0_phy :71-103 (PHY window +0), dsi0_pll :104-168 (+0x500), dsi0_lane :169-209 (+0x200).
//           Copy for the host test: tests/thor-bdisp/b0-dsi0.txt.
//   T34   = hw/thor/probe2/T34/bdisp-diff-vs-B0.txt (macOS at handover): DSI0 :785-835, PHY0 :836-877, DISPCC :1018-1056.
//   PHY   = ref/thor-bottom/dsi_phy_7nm.c (V5_2 for sm8550 :1476-1498): vco_set_rate :347-376, commit :326-345, hzindep :262-324,
//           prepare :494-540, unprepare :548-566, bias :398-442, global clk :468-479, dig reset :481-492, phy enable :960-1192,
//           lane settings :927-958, phy disable :1210-1251. Register offsets dsi_phy_7nm.xml.
//   HOST  = ref/thor-bottom/dsi_host.c: ctrl enable :820-929, sw reset :1131-1159, cmd DMA packet layout :1356-1371, cmd rx :2228-2300,
//           reset phy :2387-2398, xfer prepare :2167-2200. Register offsets dsi.xml :96-388.
//   CC    = ref/thor-bottom/dispcc-sm8550.c parent_map_2 :164-170 (1 DSI0 dsiclk, 2 DSI0 byteclk, 3/4 DSI1), byte0 RCG 0x8108 :302,
//           pclk0 RCG 0x80a8 :630, esc0 0x8140, branches pclk0 0x8004, byte0 0x8028, byte0_intf 0x802c, esc0 0x8038 (plan 1.5).
//           clk-rcg2.c: CMD_UPDATE bit 0 :27, CFG +4 src_sel bits 8..10, hid div bits 0..4 :35-40, update poll :114-138.
//   FIFO  = ref/thor-bottom/QcomDsi.c :39-61 (T733 board; window offsets): TPG_CTRL 0x15c = 0x30006, FIFO 0x17c, DMA_LEN 0x04c,
//           TRIG_DMA 0x090, INTR 0x110, FIFO reset 0x1ec.
//   PANEL = ref/thor-bottom/panel-chipwealth-ch13726a.c: on :61-74 (F0 50, B9 00, 11, 29), disable :76-88 (28, 50 ms, 10).
//   DSI   = ref/thor-bottom/drm_mipi_dsi.c: brightness payload {lo, hi} :1455, DCS short read :1091, max return size :640.
// Round B4 (thor-bdisp=4; approval the device owner 2026-12-17 Q6-4 + Q6-5): the B3 bring-up and init packets 0..6 unchanged, then INTF_1's timing
// engine with its test-pattern generator feeding DSI0 in video mode for 30 s at brightness 0x40, then the teardown (B4 section below). Only
// INTF_1 (0xae36000) is added; no MDP top, CTL, LM, SSPP or INTF_2 register is written (INTF_1 -> DSI0 is fixed: LDPU :316-319).
//   LDPU  = ref/linux-dpu/dpu_9_0_sm8550.h (intf_1 base 0x35000 len 0x300, controller DSI0, :316-323).
//   INTF  = ref/thor-bottom/dpu_hw_intf.c: offsets :17-75, timing engine :103-273, enable :275-281, STATUS :326-340.
//   VID   = ref/thor-bottom/dpu_encoder_phys_vid.c: border 0 / underflow 0xff :88-89, timing before enable :257-327, enable after flush :665.
//   TPG   = INTF_TPG_* offsets INTF :56-63 (no upstream DPU writer); fields from the same MDSS general TPG in DSI and DP: dsi.xml :318-324
//           (MAIN_CONTROL bit 8 checkered rectangle, VIDEO_CONFIG BPP 1 = 24 bpp | RGB bit 2), dsi_host.c :2653-2660, dp_reg.h :358-364,
//           dp_panel.c :483-489 (main 0x100, video 0x5, then the enable).
//   B0I   = B0 intf_1 :2287-2335 (window offset = dump offset); copy for the host test: tests/thor-bdisp/b0-intf1.txt.
// Round B4b (thor-bdisp=5; T38/T39 showed B4 at 59.9 Hz with 29 acked but 0A = 0x98 and the TPG reading 0, bottom black; thor-bdisp=4
// is retired: no file runs it any more). Changes against B4, everything else kept:
//   1. INTF_1 programmed like B0: every non-zero B0I register at 0x000-0x0bc in INTF :243-271 order (CONFIG 0x80800000, PANEL_FORMAT
//      0x2100 included), then the B0-copied unknowns 0x08c/0x094/0x0b8, TIMING_ENGINE_EN last. FRAME_COUNT 0x0ac and LINE_COUNT 0x0b0
//      are counters upstream only reads (INTF :339-340, :356, :491): not written.
//   2. No TPG register is written. UNDERFLOW_COLOR 0x048 = 0x00404040: with no CTL/LM feeding INTF_1, the INTF sends this colour.
//   3. Enable order as upstream: DSI video registers, host video mode on (DSM :294-300 power on then msm_dsi_host_enable, HOST :2443),
//      then the panel prepare in video mode (PANEL :286 prepare_prev_first; :93-116 prepare: F0 50, B9 00, 11, 29 at :61-74, then
//      28 ms :113), each packet with the command engine opened and closed as HOST :2190-2196 / :2208, then the INTF timing setup and the
//      timing engine (VID :446-502 enable, :661-665 timing engine after the flush). 11 therefore moves out of B3 (mode 5 sends B3 packets
//      0..1 only). One deviation: 51 40 00 goes right after 11 and before 29 (upstream sets brightness later through the backlight,
//      PANEL :212-217), so the panel never lights above Q6-5's 1/4.
//   4. The 30 s hold stops early only on a real error: ACK_ERR, a DLN0_PHY_ERR error bit (HOST :1620-1624), INTF_2 more than 10 % slower,
//      or a bottom touch failure. 0A, INTF_1 rate and FIFO_STATUS are logged, not acted on. The 55 s lit cap stays.
//   DSM   = ref/thor-bottom/dsi_manager.c.
// Round B4c (thor-bdisp=6; T40 ran B4b: "B4b S st=-2 fl=28", the INTF_1 precondition refused and nothing lit; tools/thor-bdisp-diff.py
// on the T40 slots shows INTF_1 0x08c reading 0x10 in one snapshot and 0x00 in another, T34 0x10, B0 lit 0x11: a volatile status-type
// register. thor-bdisp=5 is retired: no file runs it any more). Changes against B4b, everything else kept:
//   1. The INTF_1 precondition (thor_bdsi4_pre_why) returns one bit per failed condition, logged as why= in the B4c S row. The 0x08c and
//      0x0b8 checks are gone (B0-copied unknowns); kept: INTF_2 sample taken, MDP CBCR on, TE 0, STATUS bit 0 clear, TPG_EN 0, CONFIG2
//      0x110, CONFIG 0x00800000, PANEL_FORMAT 0x2100.
//   2. 0x08c, 0x094 and 0x0b8 (unknown or constant) are never written: out of the bring-up, the teardown and the INTF_1 allow-list.
//   3. UNDERFLOW_COLOR 0x00ff0000 (red asked by the device owner; grey 0x404040 at brightness 0x40 was too dim to judge). The field layout is not
//      documented in ref/ (INTF :35, :254 write p->underflow_clr = VID :89 0xff as a plain word); 0x00ff0000 puts 0xff in bits 16..23,
//      which is C2 = R if the register follows PANEL_FORMAT's C0 G / C1 B / C2 R order (INTF :232-234). Unverified: the panel may show
//      blue or green instead. Brightness stays 0x40.
//   4. Rows "[thor bdisp] B4c".
#ifndef THOR_BDSI_H
#define THOR_BDSI_H
#include <stdint.h>
#ifndef THOR_BDSI_CONST
#define THOR_BDSI_CONST
#endif
// B5 (mode 7): thor_bmem_map_ok, THOR_BMEM_SIZE (the DarwinBoot buffer, T43). ThorBmem.h's THOR_BMEM_CONST default is dropped again
// so a file that includes ThorBmem.h later with its own THOR_BMEM_CONST (BootLog.c) does not redefine it.
#ifndef THOR_BMEM_CONST
#define THOR_BDSI_BMEM_CONST_LOCAL
#endif
#include "ThorThermalGuard.h"   // TGW_* (round B6 reads the guard's published words, never a thermal sensor)
#include "ThorBmem.h"
#ifdef THOR_BDSI_BMEM_CONST_LOCAL
#undef THOR_BMEM_CONST
#undef THOR_BDSI_BMEM_CONST_LOCAL
#endif
#include "ThorBcard.h"        // B5 (mode 7): the test card (layout, pixel words) and THOR_BCARD_MAP_BYTES = ThorBmem.h THOR_BMEM_SIZE

// ---- Windows. Read-write: the dispcc page, DSI0, PHY0 (with its lanes and PLL), INTF_1 (B4c and B5: mapped and admitted in modes 6
// and 7), and for B5 alone (mode 7) DMA0 (sspp_8), CTL_1 and LM_2 (MDP 0xae01000 + catalog .base, dpu_9_0_sm8550.h :35-36, :87-88,
// :149-150). Read-only: INTF_2's page (frame counter), and for B5 alone PINGPONG_2 (catalog :214-215; +0xe0 DITHER checked, never
// written) and the MDP top page (INTR_STATUS 0x014, read only). The B5 card buffer is not a window: it is DarwinBoot's
// /chosen/darwinboot-bdisp-buffer record (ThorBmem.h, T43), mapped by ThorBdsi.cpp after thor_bmem_validate / thor_bmem_map_ok. ----
enum {THOR_BDSI_W_CC, THOR_BDSI_W_DSI, THOR_BDSI_W_PHY, THOR_BDSI_W_I1, THOR_BDSI_W_DMA0, THOR_BDSI_W_CTL1, THOR_BDSI_W_LM2,
      THOR_BDSI_W_RW, THOR_BDSI_W_INTF2 = THOR_BDSI_W_RW, THOR_BDSI_W_PP2, THOR_BDSI_W_TOP, THOR_BDSI_NWIN};
static const uint64_t thor_bdsi_win_phys[THOR_BDSI_NWIN] THOR_BDSI_CONST = {0x0af08000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae36000ULL,
    0x0ae25000ULL, 0x0ae17000ULL, 0x0ae47000ULL, 0x0ae37000ULL, 0x0ae6c000ULL, 0x0ae01000ULL};
static const uint32_t thor_bdsi_win_bytes[THOR_BDSI_NWIN] THOR_BDSI_CONST = {0x1000u, 0x1000u, 0x1000u, 0x1000u, 0x1000u, 0x1000u, 0x1000u,
    0x1000u, 0x1000u, 0x1000u};
static inline int thor_bdsi_win_rw(unsigned w) {return w < THOR_BDSI_W_RW;}
// The B5 windows: mapped, read and stored in mode 7 only. INTF_1: modes 6 and 7. The rest: modes 3, 6 and 7. Any other mode: none.
static inline int thor_bdsi5_win(unsigned w) {
    return w == THOR_BDSI_W_DMA0 || w == THOR_BDSI_W_CTL1 || w == THOR_BDSI_W_LM2 || w == THOR_BDSI_W_PP2 || w == THOR_BDSI_W_TOP;
}
static inline int thor_bdsi_win_mode(unsigned w, unsigned mode) {
    if (w >= THOR_BDSI_NWIN || (mode != 3u && mode != 6u && mode != 7u)) return 0;
    if (w == THOR_BDSI_W_I1) return mode == 6u || mode == 7u;
    return !thor_bdsi5_win(w) || mode == 7u;
}
// Store limits inside the read-write windows: DSI0's DT range is 0x400 (B0 :6-70), PHY0 0x800 (CMN, lanes +0x200, PLL +0x500), INTF_1
// 0x300 (LDPU len), DMA0 0x344, CTL_1 0x290, LM_2 0x400 (catalog .len).
static const uint32_t thor_bdsi_win_limit[THOR_BDSI_W_RW] THOR_BDSI_CONST = {0x1000u, 0x400u, 0x800u, 0x300u, 0x344u, 0x290u, 0x400u};
#define THOR_BDSI_INTF2_FRAMES 0x0acu     // INTF_FRAME_COUNT (ThorBdisp.h THOR_BDISP_INTF_FRAMES)

// The dispcc offsets B3 may store to (plan 1.5): the *0 RCGs and branches only. Never 0x80c0/0x80c4 (pclk1), 0x8124/0x8128 (byte1),
// 0x8158 (esc1), 0x80d8/0x800c (mdp), 0x80a4 (ahb), 0x8008/0x8030/0x8034/0x803c (*1 branches).
#define THOR_BDSI_CC_PCLK0_CMD 0x0a8u
#define THOR_BDSI_CC_PCLK0_CFG 0x0acu
#define THOR_BDSI_CC_BYTE0_CMD 0x108u
#define THOR_BDSI_CC_BYTE0_CFG 0x10cu
#define THOR_BDSI_CC_PCLK0_CBCR 0x004u
#define THOR_BDSI_CC_BYTE0_CBCR 0x028u
#define THOR_BDSI_CC_BYTE0_INTF_CBCR 0x02cu
#define THOR_BDSI_CC_ESC0_CBCR 0x038u
#define THOR_BDSI_CC_AHB_CBCR 0x0a4u      // read only (gate)
#define THOR_BDSI_CC_MDP_CBCR 0x00cu      // read only (gate for the INTF_2 read)
#define THOR_BDSI_CBCR_OFF 0x80000000u
// RCG CFG: src 1 = DSI0 dsiclk (pclk0), 2 = DSI0 byteclk (byte0), CC :164-170. The divider fields are the macOS-live DSI1 twins with
// the DSI1 source replaced: T34 0af080c4 pclk1 CFG 0x300 (src 3, bypass), 0af08128 byte1 CFG 0x401 (src 4, hid 1 = /1). Rates =
// parent (CLK: pclk0 87.34 MHz = dsiclk, byte0 65.50 MHz = byteclk).
#define THOR_BDSI_PCLK0_CFG 0x100u
#define THOR_BDSI_BYTE0_CFG 0x201u
static inline unsigned thor_bdsi_rcg_src(uint32_t cfg) {return (cfg >> 8) & 7u;}

// DSI0 window offsets (window = REG + 4, HOST io_offset).
#define THOR_BDSI_D_HW 0x000u             // 6G_HW_VERSION (T34 0ae94000 = 0x20070000)
#define THOR_BDSI_D_CTRL 0x004u
#define THOR_BDSI_D_STATUS0 0x008u
#define THOR_BDSI_D_FIFO 0x00cu
#define THOR_BDSI_D_DMA_CTRL 0x03cu
#define THOR_BDSI_D_DMA_LEN 0x04cu
#define THOR_BDSI_D_ACK_ERR 0x068u
#define THOR_BDSI_D_RDBK0 0x06cu
#define THOR_BDSI_D_TRIG_CTRL 0x084u
#define THOR_BDSI_D_TRIG_DMA 0x090u
#define THOR_BDSI_D_LANE_STATUS 0x0a8u
#define THOR_BDSI_D_PHY_ERR 0x0b4u
// DLN0_PHY_ERR error bits as dsi_host.c:1620-1624 checks them (ESC, SYNC_ESC, CONTROL, CONTENTION_LP0/LP1 = bits 0/4/8/12/16).
// Bits 3/7/11/15/19 are not errors: B0 (Armada, panel lit) reads 0x00088888 here (btm4 dump :18), and T36 read the same.
#define THOR_BDSI_PHY_ERR_MASK 0x11111u
#define THOR_BDSI_D_TIMEOUT 0x0c0u
#define THOR_BDSI_D_CLKOUT 0x0c4u
#define THOR_BDSI_D_EOT 0x0ccu
#define THOR_BDSI_D_INTR 0x110u
#define THOR_BDSI_D_RESET 0x118u
#define THOR_BDSI_D_CLK_CTRL 0x11cu
#define THOR_BDSI_D_CLK_STATUS 0x120u
#define THOR_BDSI_D_PHY_RESET 0x12cu
#define THOR_BDSI_D_TPG_CTRL 0x15cu
#define THOR_BDSI_D_TPG_FIFO 0x17cu
#define THOR_BDSI_D_RDBK_CTRL 0x1d4u
#define THOR_BDSI_D_FIFO_RESET 0x1ecu
#define THOR_BDSI_HW_6G_V2_7 0x20070000u
// INTR_CTRL: the enables macOS inherits on DSI0 (T34 0ae94110 = aa20aa02, both snapshots); B3 keeps them and only clears status bit 0
// (CMD_DMA_DONE) and 24 (ERROR). Nothing else is ever written there.
#define THOR_BDSI_INTR_INHERITED 0xaa20aa02u
#define THOR_BDSI_INTR_ACK (THOR_BDSI_INTR_INHERITED | 0x01000001u)
#define THOR_BDSI_INTR_DMA_DONE 0x1u
// PHY window offsets: CMN +0 (PLL_CNTRL 0x3c, CTRL_0 0x24, PHY_STATUS 0x140, LANE_STATUS0 0x148), PLL +0x500.
#define THOR_BDSI_P_CTRL0 0x024u
#define THOR_BDSI_P_PLL_CNTRL 0x03cu
#define THOR_BDSI_P_STATUS 0x140u
#define THOR_BDSI_P_LANE_STATUS0 0x148u
#define THOR_BDSI_PLL 0x500u
#define THOR_BDSI_PLL_STATUS (THOR_BDSI_PLL + 0x1b0u)   // COMMON_STATUS_ONE bit 0 locked (B0 :148 0x51)

// ---- The ordered list. K_ST: a store (us = delay after). K_POLL: read (w, off) until (v & mask) == value, at most us. Entries
// 0..THOR_BDSI_TEAR-1 bring the link up in order; THOR_BDSI_TEAR.. tear it down, each only when entry `needs` went out (a store
// stored, a poll satisfied counts for nothing: needs names stores). grp: the E row the entry belongs to. ----
enum {THOR_BDSI_K_ST, THOR_BDSI_K_POLL};
struct thor_bdsi_step {uint8_t kind, w, grp; int16_t needs; uint16_t off; uint32_t value, mask, us;};
enum {THOR_BDSI_G_ESC, THOR_BDSI_G_PHYRST, THOR_BDSI_G_REFGEN, THOR_BDSI_G_PHY, THOR_BDSI_G_LANES, THOR_BDSI_G_PLL,
      THOR_BDSI_G_LOCK, THOR_BDSI_G_GCLK, THOR_BDSI_G_RCG, THOR_BDSI_G_LINK, THOR_BDSI_G_RST, THOR_BDSI_G_CTRL, THOR_BDSI_G_STOP,
      THOR_BDSI_G_TCTRL, THOR_BDSI_G_TPARK, THOR_BDSI_G_TLINK, THOR_BDSI_G_TPLL, THOR_BDSI_G_TPHY, THOR_BDSI_G_TESC, THOR_BDSI_NGRP};
#define THOR_BDSI_G_FIRST_TEAR THOR_BDSI_G_TCTRL
static const char thor_bdsi_grp_name[THOR_BDSI_NGRP][8] THOR_BDSI_CONST = {
    "esc0", "phyrst", "refgen", "phy", "lanes", "pll", "lock", "gclk", "rcg", "link", "rst", "ctrl", "stop",
    "t-ctrl", "t-park", "t-link", "t-pll", "t-phy", "t-esc0"};
#define ST(w, off, v, us, g) {THOR_BDSI_K_ST, THOR_BDSI_W_##w, THOR_BDSI_G_##g, -1, off, v, 0u, us}
#define PL(w, off, mask, v, us, g) {THOR_BDSI_K_POLL, THOR_BDSI_W_##w, THOR_BDSI_G_##g, -1, off, v, mask, us}
#define TST(w, off, v, us, g, n) {THOR_BDSI_K_ST, THOR_BDSI_W_##w, THOR_BDSI_G_##g, n, off, v, 0u, us}
#define TPL(w, off, mask, v, us, g, n) {THOR_BDSI_K_POLL, THOR_BDSI_W_##w, THOR_BDSI_G_##g, n, off, v, mask, us}
#define THOR_BDSI_NSTEP 159u
#define THOR_BDSI_TEAR 136u
#define THOR_BDSI_LOCK_POLL 107u      // COMMON_STATUS_ONE poll (after PLL_CNTRL 1, entry 106)
#define THOR_BDSI_STOP_POLL 134u      // LANE_STATUS poll, then PHY LANE_STATUS0 (135)
#define THOR_BDSI_UP_NEXT 134u        // one past the last bring-up store (133 CTRL)
static const struct thor_bdsi_step thor_bdsi_seq[THOR_BDSI_NSTEP] THOR_BDSI_CONST = {
    // esc0 from XO: CFG 0x8144 already 0 (XO, T34), 19.2 MHz (CLK). Branch enable, CLK_OFF clear.
    ST(CC, 0x038, 0x1u, 0u, ESC),                //   0 esc0 CBCR
    PL(CC, 0x038, 0x80000000u, 0x0u, 1000u, ESC), //   1
    // HOST reset_phy :2387-2398 (DSI PHY_RESET, REG 0x128).
    ST(DSI, 0x12c, 0x1u, 1000u, PHYRST),         //   2
    ST(DSI, 0x12c, 0x0u, 100u, PHYRST),          //   3
    // PHY enable (PHY :960-1192, V5_2, D-PHY, bit clock 524 MHz <= 1.5 GHz). Every value = B0 dsi0_phy.
    ST(PHY, 0x1ac, 0x1u, 500u, REFGEN),          //   4 GLBL_DIGTOP_SPARE10 = 1 (refgen request; B0 :97 0x1ac = 1)
    PL(PHY, 0x140, 0x1u, 0x1u, 1000u, REFGEN),   //   5 PHY_STATUS bit 0 (B0 :91 0x1f)
    ST(PHY, 0x024, 0x60u, 0u, PHY),              //   6 CTRL_0 = DIGTOP_PWRDN_B | PLL_SHUTDOWNB
    ST(PHY, 0x03c, 0x0u, 0u, PHY),               //   7 PLL_CNTRL 0 (PLL core reset)
    ST(PHY, 0x01c, 0x0u, 0u, PHY),               //   8 RBUF_CTRL 0
    ST(PHY, 0x114, 0x4u, 0u, PHY),               //   9 CTRL_4 = 4 (B0 :88 0x114 = 4)
    ST(PHY, 0x034, 0x21u, 0u, PHY),              //  10 LANE_CFG0 (B0 :75 0x34 = 0x21)
    ST(PHY, 0x038, 0x84u, 0u, PHY),              //  11 LANE_CFG1 (B0 :75 0x38 = 0x84)
    ST(PHY, 0x020, 0x44u, 0u, PHY),              //  12 VREG_CTRL_0 0x44 (V5_2 D-PHY; B0 :74)
    ST(PHY, 0x110, 0x19u, 0u, PHY),              //  13 VREG_CTRL_1 0x19 (B0 :88)
    ST(PHY, 0x030, 0x0u, 0u, PHY),               //  14 CTRL_3 0
    ST(PHY, 0x10c, 0x0u, 0u, PHY),               //  15 GLBL_STR_SWI_CAL_SEL_CTRL 0 (B0 :87)
    ST(PHY, 0x0ec, 0x88u, 0u, PHY),              //  16 GLBL_HSTX_STR_CTRL_0 0x88 (B0 :85)
    ST(PHY, 0x104, 0x0u, 0u, PHY),               //  17 GLBL_PEMPH_CTRL_0 0 (B0 :87)
    ST(PHY, 0x0f4, 0x3cu, 0u, PHY),              //  18 RESCODE_OFFSET_TOP 0x3c (B0 :86)
    ST(PHY, 0x0f8, 0x38u, 0u, PHY),              //  19 RESCODE_OFFSET_BOT 0x38 (B0 :86)
    ST(PHY, 0x100, 0x55u, 0u, PHY),              //  20 GLBL_LPTX_STR_CTRL 0x55 (B0 :87)
    ST(PHY, 0x024, 0x7fu, 0u, PHY),              //  21 CTRL_0 0x7f, all blocks up (B0 :74)
    ST(PHY, 0x0a0, 0x1fu, 0u, PHY),              //  22 LANE_CTRL0 0x1f (B0 :81)
    ST(PHY, 0x02c, 0x40u, 0u, PHY),              //  23 CTRL_2 0x40 full rate (B0 :74)
    ST(PHY, 0x014, 0x10u, 0u, PHY),              //  24 CLK_CFG1: BITCLK_SEL 0 standalone (set_usecase), DSICLK_SEL 0, EN_SEL as macOS (T34 0ae95014 = 0x10)
    // PHY timings TIMING_CTRL_0..13 (0xb4..0xe8): B0 :83-85 (B0-copied: the msm_dsi_dphy_timing_calc_v4 inputs are not reproduced here).
    ST(PHY, 0x0b4, 0x00u, 0u, PHY), ST(PHY, 0x0b8, 0x13u, 0u, PHY), ST(PHY, 0x0bc, 0x05u, 0u, PHY), ST(PHY, 0x0c0, 0x06u, 0u, PHY),  // 25-28
    ST(PHY, 0x0c4, 0x1fu, 0u, PHY), ST(PHY, 0x0c8, 0x1eu, 0u, PHY), ST(PHY, 0x0cc, 0x05u, 0u, PHY), ST(PHY, 0x0d0, 0x05u, 0u, PHY),  // 29-32
    ST(PHY, 0x0d4, 0x03u, 0u, PHY), ST(PHY, 0x0d8, 0x02u, 0u, PHY), ST(PHY, 0x0dc, 0x04u, 0u, PHY), ST(PHY, 0x0e0, 0x00u, 0u, PHY),  // 33-36
    ST(PHY, 0x0e4, 0x12u, 0u, PHY), ST(PHY, 0x0e8, 0x15u, 0u, PHY),                                                                // 37-38
    // Lanes (PHY :927-958, lane i at +0x200 + 0x80 i): LPRX and PIN_SWAP 0, LPRX lane 0 = 3, CFG0/1 0, CFG2 0x0a (lane 4 0x8a),
    // TX_DCTRL 40 40 40 46 41. All = B0 dsi0_lane :170-209.
    ST(PHY, 0x214, 0u, 0u, LANES), ST(PHY, 0x210, 0u, 0u, LANES), ST(PHY, 0x294, 0u, 0u, LANES), ST(PHY, 0x290, 0u, 0u, LANES),    // 39-42
    ST(PHY, 0x314, 0u, 0u, LANES), ST(PHY, 0x310, 0u, 0u, LANES), ST(PHY, 0x394, 0u, 0u, LANES), ST(PHY, 0x390, 0u, 0u, LANES),    // 43-46
    ST(PHY, 0x414, 0u, 0u, LANES), ST(PHY, 0x410, 0u, 0u, LANES), ST(PHY, 0x214, 3u, 0u, LANES),                                    // 47-49
    ST(PHY, 0x200, 0u, 0u, LANES), ST(PHY, 0x204, 0u, 0u, LANES), ST(PHY, 0x208, 0x0au, 0u, LANES), ST(PHY, 0x218, 0x40u, 0u, LANES), // 50-53
    ST(PHY, 0x280, 0u, 0u, LANES), ST(PHY, 0x284, 0u, 0u, LANES), ST(PHY, 0x288, 0x0au, 0u, LANES), ST(PHY, 0x298, 0x40u, 0u, LANES), // 54-57
    ST(PHY, 0x300, 0u, 0u, LANES), ST(PHY, 0x304, 0u, 0u, LANES), ST(PHY, 0x308, 0x0au, 0u, LANES), ST(PHY, 0x318, 0x40u, 0u, LANES), // 58-61
    ST(PHY, 0x380, 0u, 0u, LANES), ST(PHY, 0x384, 0u, 0u, LANES), ST(PHY, 0x388, 0x0au, 0u, LANES), ST(PHY, 0x398, 0x46u, 0u, LANES), // 62-65
    ST(PHY, 0x400, 0u, 0u, LANES), ST(PHY, 0x404, 0u, 0u, LANES), ST(PHY, 0x408, 0x8au, 0u, LANES), ST(PHY, 0x418, 0x41u, 0u, LANES), // 66-69
    // PLL for VCO 1048.067871 MHz (CLK; B0 :104-168). Post dividers first (B0-copied): CLK_CFG0 0x61 = bit /1, pix /6 (524.03 / 6 =
    // 87.34 MHz), PLL_OUTDIV_RATE 1 = /2 (1048.07 / 2 = 524.03 MHz bit clock).
    ST(PHY, 0x010, 0x61u, 0u, PLL),              //  70 CMN CLK_CFG0 (B0 :75)
    ST(PHY, 0x654, 0x1u, 0u, PLL),               //  71 PLL_OUTDIV_RATE (B0 :126 0x154)
    ST(PHY, 0x528, 0xc0u, 0u, PLL),              //  72 SYSTEM_MUXES 0xc0 (bias on, PHY :436; B0 :107)
    // dsi_pll_commit (PHY :326-345): dec 0x1b, frac 0x12c79 (1048067871 / 38.4 MHz = 27.29343; B0 :160), V5_2 inverters 0xa0.
    ST(PHY, 0x5bc, 0x12u, 0u, PLL), ST(PHY, 0x5e0, 0x1bu, 0u, PLL), ST(PHY, 0x5e4, 0x79u, 0u, PLL), ST(PHY, 0x5e8, 0x2cu, 0u, PLL), // 73-76
    ST(PHY, 0x5ec, 0x01u, 0u, PLL), ST(PHY, 0x658, 0x40u, 0u, PLL), ST(PHY, 0x694, 0x06u, 0u, PLL), ST(PHY, 0x750, 0x10u, 0u, PLL), // 77-80
    ST(PHY, 0x748, 0xa0u, 0u, PLL),                                                                                                  //  81
    // dsi_pll_config_hzindep_reg (PHY :262-324), V5_2 at 1.048 GHz: five_1 1, vco_config_1 8.
    ST(PHY, 0x758, 0x01u, 0u, PLL), ST(PHY, 0x740, 0x08u, 0u, PLL), ST(PHY, 0x518, 0x01u, 0u, PLL), ST(PHY, 0x504, 0x03u, 0u, PLL), // 82-85
    ST(PHY, 0x510, 0x00u, 0u, PLL), ST(PHY, 0x520, 0x00u, 0u, PLL), ST(PHY, 0x524, 0x4eu, 0u, PLL), ST(PHY, 0x544, 0x40u, 0u, PLL), // 86-89
    ST(PHY, 0x568, 0xbau, 0u, PLL), ST(PHY, 0x578, 0x0cu, 0u, PLL), ST(PHY, 0x5a8, 0x00u, 0u, PLL), ST(PHY, 0x5b8, 0x00u, 0u, PLL), // 90-93
    ST(PHY, 0x5c8, 0x08u, 0u, PLL), ST(PHY, 0x660, 0x0au, 0u, PLL), ST(PHY, 0x668, 0xc0u, 0u, PLL), ST(PHY, 0x670, 0x84u, 0u, PLL), // 94-97
    ST(PHY, 0x670, 0x82u, 0u, PLL), ST(PHY, 0x678, 0x4cu, 0u, PLL), ST(PHY, 0x690, 0x80u, 0u, PLL), ST(PHY, 0x590, 0x29u, 0u, PLL), // 98-101
    ST(PHY, 0x590, 0x2fu, 0u, PLL), ST(PHY, 0x594, 0x2au, 0u, PLL), ST(PHY, 0x594, 0x3fu, 0u, PLL), ST(PHY, 0x760, 0x22u, 0u, PLL), // 102-105
    // vco_prepare (PHY :494-540): start, lock poll 5 ms (PHY :378-396).
    ST(PHY, 0x03c, 0x1u, 0u, LOCK),              // 106 PLL_CNTRL 1 (B0 :75)
    PL(PHY, 0x6b0, 0x1u, 0x1u, 5000u, LOCK),     // 107 COMMON_STATUS_ONE bit 0
    ST(PHY, 0x128, 0x1u, 0u, GCLK),              // 108 GLBL_DIGTOP_SPARE4 1, 0 (digital reset)
    ST(PHY, 0x128, 0x0u, 0u, GCLK),              // 109
    ST(PHY, 0x030, 0x4u, 0u, GCLK),              // 110 CTRL_3 4 (B0 :74)
    ST(PHY, 0x014, 0x30u, 0u, GCLK),             // 111 CLK_CFG1 CLK_EN | CLK_EN_SEL (B0 :73 0x14 = 0x30)
    ST(PHY, 0x01c, 0x1u, 0u, GCLK),              // 112 RBUF_CTRL 1 (B0 :73)
    // dispcc RCGs onto the DSI0 PLL outputs (HOST link_clk_set_rate). After the lock: an RCG switches only when the new source runs
    // (clk-rcg2.c update_config :114-138 polls CMD_UPDATE clear). CFG, then CMD_UPDATE and wait for it to clear.
    ST(CC, 0x0ac, 0x100u, 0u, RCG),              // 113 pclk0 CFG: src 1 DSI0 dsiclk
    ST(CC, 0x10c, 0x201u, 0u, RCG),              // 114 byte0 CFG: src 2 DSI0 byteclk, /1
    ST(CC, 0x0a8, 0x1u, 0u, RCG),                // 115 pclk0 CMD update
    PL(CC, 0x0a8, 0x1u, 0x0u, 500u, RCG),        // 116
    ST(CC, 0x108, 0x1u, 0u, RCG),                // 117 byte0 CMD update
    PL(CC, 0x108, 0x1u, 0x0u, 500u, RCG),        // 118
    // Branches fed by the running PLL (HOST link_clk_enable): byte0, byte0_intf, pclk0; CLK_OFF must clear.
    ST(CC, 0x028, 0x1u, 0u, LINK),               // 119
    PL(CC, 0x028, 0x80000000u, 0x0u, 1000u, LINK), // 120
    ST(CC, 0x02c, 0x1u, 0u, LINK),               // 121
    PL(CC, 0x02c, 0x80000000u, 0x0u, 1000u, LINK), // 122
    ST(CC, 0x004, 0x1u, 0u, LINK),               // 123
    PL(CC, 0x004, 0x80000000u, 0x0u, 1000u, LINK), // 124
    // DSI0 controller: clocks on, soft reset (HOST :1131-1159, 20 ms), then command mode (HOST :820-929 without the video branch).
    ST(DSI, 0x11c, 0x23fu, 0u, RST),             // 125 CLK_CTRL 0x23f (B0 :24 REG 0x118)
    ST(DSI, 0x118, 0x1u, 20000u, RST),           // 126 RESET 1, 20 ms
    ST(DSI, 0x118, 0x0u, 0u, RST),               // 127 RESET 0 (B0 :24 REG 0x114 = 0)
    ST(DSI, 0x03c, 0x14000000u, 0u, CTRL),       // 128 CMD_DMA_CTRL FROM_FRAME_BUFFER | LOW_POWER (B0 :10 REG 0x38)
    ST(DSI, 0x084, 0x80001004u, 0u, CTRL),       // 129 TRIG_CTRL TE | BLOCK_DMA_WITHIN_FRAME | DMA sw (B0 :15 REG 0x80)
    ST(DSI, 0x0c4, 0x1512u, 0u, CTRL),           // 130 CLKOUT_TIMING clk_post 0x15, clk_pre 0x12 (B0 :19 REG 0xc0)
    ST(DSI, 0x0cc, 0x1u, 0u, CTRL),              // 131 EOT_PACKET_CTRL TX_EOT_APPEND (B0 :19 REG 0xc8)
    ST(DSI, 0x110, THOR_BDSI_INTR_ACK, 0u, CTRL), // 132 INTR_CTRL: inherited enables, clear DMA_DONE / ERROR
    ST(DSI, 0x004, 0x1f5u, 1000u, CTRL),         // 133 CTRL ENABLE | CMD_MODE_EN | LANE0..3 | CLK_EN (B0 :7 0x1f3 is the video twin)
    PL(DSI, 0x0a8, 0xfu, 0xfu, 10000u, STOP),    // 134 LANE_STATUS DLN0..3 stop state (LP-11)
    PL(PHY, 0x148, 0x1fu, 0x1fu, 10000u, STOP),  // 135 PHY LANE_STATUS0, all five lanes (B0 :91 0x148 = 0x1f)
    // ---- teardown (THOR_BDSI_TEAR): reverse order. ----
    TST(DSI, 0x004, 0x0u, 0u, TCTRL, 133),       // 136 CTRL 0 (T34 0ae94004 = 0)
    TST(DSI, 0x110, THOR_BDSI_INTR_INHERITED, 0u, TCTRL, 132), // 137 INTR_CTRL back to the inherited enables
    TST(DSI, 0x11c, 0x0u, 0u, TCTRL, 125),       // 138 CLK_CTRL 0 (T34 0ae9411c = 0)
    // Park both RCGs on XO (CFG 0, T34) while the PLL and the branches still run (clk-rcg2 shared_disable's reasoning), then branches off.
    TST(CC, 0x0ac, 0x0u, 0u, TPARK, 113),          // 139
    TST(CC, 0x0a8, 0x1u, 0u, TPARK, 113),          // 140
    TPL(CC, 0x0a8, 0x1u, 0x0u, 500u, TPARK, 113),  // 141
    TST(CC, 0x10c, 0x0u, 0u, TPARK, 114),          // 142
    TST(CC, 0x108, 0x1u, 0u, TPARK, 114),          // 143
    TPL(CC, 0x108, 0x1u, 0x0u, 500u, TPARK, 114),  // 144
    TST(CC, 0x004, 0x0u, 0u, TLINK, 123),        // 145 pclk0 CBCR off
    TST(CC, 0x02c, 0x0u, 0u, TLINK, 121),        // 146 byte0_intf
    TST(CC, 0x028, 0x0u, 0u, TLINK, 119),        // 147 byte0
    // vco_unprepare (PHY :548-566): global clock off, PLL off, RBUF 0, bias off (SYSTEM_MUXES 0, CTRL_0 without PLL_SHUTDOWNB).
    TST(PHY, 0x014, 0x10u, 0u, TPLL, 111),       // 148 CLK_CFG1 0x10 (T34 value)
    TST(PHY, 0x03c, 0x0u, 0u, TPLL, 106),        // 149 PLL_CNTRL 0
    TST(PHY, 0x01c, 0x0u, 0u, TPLL, 112),        // 150 RBUF_CTRL 0
    TST(PHY, 0x528, 0x0u, 0u, TPLL, 72),         // 151 SYSTEM_MUXES 0
    TST(PHY, 0x024, 0x5fu, 0u, TPLL, 21),        // 152 CTRL_0 0x7f & ~PLL_SHUTDOWNB
    // dsi_7nm_phy_disable (PHY :1210-1251).
    TST(PHY, 0x214, 0x0u, 0u, TPHY, 49),         // 153 LPRX lane 0 off
    TST(PHY, 0x1ac, 0x0u, 2u, TPHY, 4),         // 154 refgen vote off, 2 us
    TST(PHY, 0x024, 0x40u, 0u, TPHY, 21),        // 155 CTRL_0 lanes off (0x5f & ~0x1f)
    TST(PHY, 0x0a0, 0x0u, 0u, TPHY, 22),         // 156 LANE_CTRL0 0
    TST(PHY, 0x024, 0x0u, 0u, TPHY, 6),         // 157 CTRL_0 0 (T34 0ae95024 = 0)
    TST(CC, 0x038, 0x0u, 0u, TESC, 0),           // 158 esc0 CBCR off
};
#undef ST
#undef PL
#undef TST
#undef TPL

// ---- DCS packets, in order, through the TPG DMA FIFO (FIFO). Words in the HOST :1356-1371 layout: byte 0 header[1], 1 header[2],
// 2 header[0] (data id), 3 flags (bit 7 last, 6 long, 5 read). ----
#define THOR_BDSI_NPKT 10u
struct thor_bdsi_pkt {char name[6]; uint8_t words, read; uint32_t w[2]; uint32_t after_us;};
static const struct thor_bdsi_pkt thor_bdsi_pkts[THOR_BDSI_NPKT] THOR_BDSI_CONST = {
    {"37 01", 1, 0, {0x80370001u, 0}, 0u},          // 0 set maximum return packet size 1 (DSI :640, HOST :2250)
    {"rd 0a", 1, 1, {0xa006000au, 0}, 0u},          // 1 DCS read 0A (power mode), before
    {"f0 50", 1, 0, {0x802350f0u, 0}, 0u},          // 2 generic short write 2 (PANEL :67)
    {"b9 00", 1, 0, {0x802300b9u, 0}, 0u},          // 3 (PANEL :68)
    {"11", 1, 0, {0x80050011u, 0}, 120000u},        // 4 exit sleep, 120 ms (0057 :108)
    {"51 40", 2, 0, {0xc0390003u, 0xff004051u}, 0u}, // 5 brightness 0x40 = 1/4 (Q6-5), payload {lo, hi} (DSI :1455)
    {"rd 0a", 1, 1, {0xa006000au, 0}, 0u},          // 6 DCS read 0A, after 11 (no 29)
    {"28", 1, 0, {0x80050028u, 0}, 50000u},         // 7 display off, 50 ms (PANEL :84-85)
    {"10", 1, 0, {0x80050010u, 0}, 120000u},        // 8 enter sleep, 120 ms
    {"rd 0a", 1, 1, {0xa006000au, 0}, 0u},          // 9 DCS read 0A, after 10
};
#define THOR_BDSI_PKT_BEFORE 1u
#define THOR_BDSI_PKT_AFTER 6u
#define THOR_BDSI_PKT_OFF 9u
#define THOR_BDSI_PKT_B4B 2u              // mode 6 sends packets 0..1 (37 01, 0A before) from this table; the panel init goes out in
                                          // video mode from B4c's list (thor_bdsi4_pkts), as upstream (header: Round B4b 3)
#define THOR_BDSI_PM_SLEEP_OUT 0x10u      // DCS 0A bit 4
#define THOR_BDSI_PM_DISPLAY_ON 0x04u     // DCS 0A bit 2
#define THOR_BDSI_DI_READ1 0x21u          // DCS short read response, 1 byte
#define THOR_BDSI_DMA_MS 200u             // HOST dsi_cmd_dma_tx wait
// The stores of packet p, in order; index i. The trigger is THOR_BDSI_D_TRIG_DMA; the done poll and the status reads follow it.
static inline unsigned thor_bdsi_pkt_stores_x(const struct thor_bdsi_pkt *k) {
    const unsigned fw = k->words + (k->words & 1u);
    return (k->read ? 2u : 0u) + 2u + fw + 2u + 4u;
}
static inline unsigned thor_bdsi_pkt_stores(unsigned p) {return p < THOR_BDSI_NPKT ? thor_bdsi_pkt_stores_x(&thor_bdsi_pkts[p]) : 0u;}
static inline int thor_bdsi_pkt_store_x(const struct thor_bdsi_pkt *k, unsigned i, uint32_t *off, uint32_t *value) {
    if (i >= thor_bdsi_pkt_stores_x(k)) return 0;
    if (k->read) {
        if (i < 2u) {*off = THOR_BDSI_D_RDBK_CTRL; *value = i == 0u ? 1u : 0u; return 1;}   // HOST :2263-2269
        i -= 2u;
    }
    const unsigned fw = k->words + (k->words & 1u);
    if (i == 0u) {*off = THOR_BDSI_D_INTR; *value = THOR_BDSI_INTR_ACK; return 1;}
    if (i == 1u) {*off = THOR_BDSI_D_TPG_CTRL; *value = 0x30006u; return 1;}
    if (i < 2u + fw) {*off = THOR_BDSI_D_TPG_FIFO; *value = i - 2u < k->words ? k->w[i - 2u] : 0u; return 1;}   // odd: one 0 word
    i -= 2u + fw;
    static const uint32_t tail_off[6] THOR_BDSI_CONST = {THOR_BDSI_D_DMA_LEN, THOR_BDSI_D_TRIG_DMA, THOR_BDSI_D_INTR, THOR_BDSI_D_TPG_CTRL,
                                                        THOR_BDSI_D_FIFO_RESET, THOR_BDSI_D_FIFO_RESET};
    const uint32_t tail_val[6] = {4u * k->words, 1u, THOR_BDSI_INTR_ACK, 0u, 1u, 0u};
    *off = tail_off[i]; *value = tail_val[i];
    return 1;
}
static inline int thor_bdsi_pkt_store(unsigned p, unsigned i, uint32_t *off, uint32_t *value) {
    return p < THOR_BDSI_NPKT && thor_bdsi_pkt_store_x(&thor_bdsi_pkts[p], i, off, value);
}

// ---- The guards. ----
// The ordered list: entry step, exactly its (w, off, value), only when it is entry *next (bring-up), or a teardown entry at or after
// *next. Between *next and a teardown step, a teardown store may be passed over only when the entry it undoes never went out (done).
// Bring-up entries are taken in order, each at most once; nothing goes back. mode must be 3 or 6. Polls are not stores: never admitted.
#define THOR_BDSI_DONE_WORDS ((THOR_BDSI_NSTEP + 31u) / 32u)
static inline int thor_bdsi_done(const uint32_t *done, int i) {return i >= 0 && ((done[(unsigned)i / 32u] >> ((unsigned)i % 32u)) & 1u);}
static inline int thor_bdsi_seq_take(unsigned *next, uint32_t *done, unsigned step, unsigned w, uint32_t off, uint32_t value, unsigned mode) {
    if ((mode != 3u && mode != 6u) || step >= THOR_BDSI_NSTEP || step < *next) return 0;
    const struct thor_bdsi_step *s = &thor_bdsi_seq[step];
    if (s->kind != THOR_BDSI_K_ST || s->w != w || s->off != off || s->value != value) return 0;
    if (step < THOR_BDSI_TEAR) {
        // Polls between *next and step may be passed (the plan does not call the guard for them), stores may not.
        for (unsigned j = *next; j < step; ++j) if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST) return 0;
    } else {
        if (!thor_bdsi_done(done, s->needs)) return 0;
        for (unsigned j = *next > THOR_BDSI_TEAR ? *next : THOR_BDSI_TEAR; j < step; ++j)
            if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST && thor_bdsi_done(done, thor_bdsi_seq[j].needs)) return 0;
    }
    *next = step + 1u;
    done[step / 32u] |= 1u << (step % 32u);
    return 1;
}
// The DCS stores: only after every bring-up store went out and nothing was torn down (next == THOR_BDSI_UP_NEXT, one past the last
// bring-up store; the lane polls follow it), in packet order, each
// packet's stores in thor_bdsi_pkt_store order. *pkt / *idx advance; a finished packet moves to the next one.
static inline int thor_bdsi_dcs_take(unsigned next, const uint32_t *done, unsigned *pkt, unsigned *idx, unsigned w, uint32_t off, uint32_t value,
                                     unsigned mode) {
    uint32_t o = 0, v = 0;
    if ((mode != 3u && mode != 6u) || next != THOR_BDSI_UP_NEXT || w != THOR_BDSI_W_DSI || *pkt >= (mode == 6u ? THOR_BDSI_PKT_B4B : THOR_BDSI_NPKT))
        return 0;
    for (unsigned j = 0; j < THOR_BDSI_TEAR; ++j) if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST && !thor_bdsi_done(done, (int)j)) return 0;
    if (!thor_bdsi_pkt_store(*pkt, *idx, &o, &v) || o != off || v != value) return 0;
    if (++*idx == thor_bdsi_pkt_stores(*pkt)) {++*pkt; *idx = 0;}
    return 1;
}

// INTF_1 (B4c): the exact (offset, on value, off value) triples; nothing else in the window. On = B0 intf_1 (B0I, window offset = dump
// offset) unless noted; off = T34 (macOS at handover, bdisp-diff-vs-B0.txt intf_1 rows :509-552). INTF = ref/thor-bottom/dpu_hw_intf.c.
// Every non-zero B0I register at 0x000-0x0bc that INTF names, except the counters FRAME_COUNT 0x0ac and LINE_COUNT 0x0b0 (INTF :49-50;
// upstream only reads them, :339-340, :356, :491; B0 values 0x90f / 0x118 are the live frame and line). In INTF :243-271 order,
// TIMING_ENGINE_EN last (INTF :281). No TPG register (0x100-0x11c) is admitted. Zero B0I registers (ACTIVE_*, BORDER, SKEW, POLARITY,
// ACTIVE_DATA_HCTL) are 0 in T34 too: not written. The registers INTF does not name are never written (B4c, header Round B4c 2):
// 0x08c (B0 0x11, T34 0x10, T40 0x10 and 0x00: volatile, a status-type register), 0x094 (0x01234567 everywhere: a constant), 0x0b8
// (0x10 in every B0 INTF).
#define THOR_BDSI_I_TE 0x000u             // TIMING_ENGINE_EN (INTF :17, :281)
#define THOR_BDSI_I_CONFIG 0x004u         // INTF_CONFIG (INTF :18, :258)
#define THOR_BDSI_I_UNDERFLOW 0x048u      // UNDERFLOW_COLOR (INTF :35, :254)
#define THOR_BDSI_I_CONFIG2 0x060u        // INTF_CONFIG2 (INTF :41, :269)
#define THOR_BDSI_I_PANEL_FORMAT 0x090u   // PANEL_FORMAT (INTF :45, :259)
#define THOR_BDSI_I_FRAMES 0x0acu         // FRAME_COUNT (INTF :49), read only
#define THOR_BDSI_I_TPG_EN 0x100u         // TPG_ENABLE (INTF :56): read only (pre-check), never written
#define THOR_BDSI_I_STATUS 0x26cu         // STATUS bit 0 = timing engine running (INTF :75, :332)
// UNDERFLOW_COLOR: what the INTF sends when nothing feeds it (no CTL/LM/pipe on INTF_1). Upstream writes p->underflow_clr = 0xff (VID :89,
// INTF :254, B0I 0x48); nothing under ref/ documents its field layout. B4c: 0x00ff0000, 0xff in bits 16..23 (C2 = R if the register
// follows PANEL_FORMAT's C0 G / C1 B / C2 R packing, INTF :232-234; unverified: the panel may show blue or green instead). B4b's grey
// 0x404040 was too dim to judge at brightness 0x40. INTF_2 has its own UNDERFLOW_COLOR at 0xae37048 (B0 :2341 intf_2 0x48 = 0 while
// intf_1 0x48 = 0xff: separate per-INTF registers); every INTF_1 store is < 0xae36300 (limit 0x300), a whole page below INTF_2's 0xae37000.
#define THOR_BDSI_UNDERFLOW_RED 0x00ff0000u
#define THOR_BDSI_NI1 13u
static const uint32_t thor_bdsi_i1_regs[THOR_BDSI_NI1][3] THOR_BDSI_CONST = {
    {0x008u, 0x047c0004u, 0u},   // HSYNC_CTL period 1148 | pulse 4 (INTF :243; B0I 0x8)
    {0x00cu, 0x00163630u, 0u},   // VSYNC_PERIOD_F0 1268 x 1148 (INTF :244; B0I 0xc)
    {0x014u, 0x000011f0u, 0u},   // VSYNC_PULSE_WIDTH_F0 4 x 1148 (INTF :245; B0I 0x14)
    {0x03cu, 0x045f0028u, 0u},   // DISPLAY_HCTL end 1119 | start 40 (INTF :247; B0I 0x3c)
    {0x01cu, 0x000035d0u, 0u},   // DISPLAY_V_START_F0 12 x 1148 (INTF :248; B0I 0x1c)
    {0x024u, 0x0015ee6fu, 0u},   // DISPLAY_V_END_F0 1264 x 1148 - 1 (INTF :249; B0I 0x24)
    {0x048u, 0x00ff0000u, 0u},   // UNDERFLOW_COLOR red, channel order unverified (INTF :254; B0I 0xff, deliberately changed: see above)
    {0x0a8u, 0x3u, 0u},          // FRAME_LINE_COUNT_EN 3 (INTF :257; B0I reads 0 here: write-only or self-clearing)
    {0x004u, 0x80800000u, 0x00800000u}, // INTF_CONFIG (INTF :258; B0I 0x4; T34 0x00800000). Bit 31 = PROG_FETCH enable (INTF :296-305)
    {0x090u, 0x2100u, 0x2100u},  // PANEL_FORMAT 0x21 << 8 (INTF :252-259; B0I 0x90 = T34: a write of the value already there)
    {0x060u, 0x10u, 0x110u},     // CONFIG2 DATA_HCTL_EN (INTF :266-269; B0I 0x60 = 0x10; T34 0x110)
    {0x064u, 0x045f0028u, 0u},   // DISPLAY_DATA_HCTL (INTF :270; B0I 0x64)
    {0x000u, 0x1u, 0u},          // TIMING_ENGINE_EN (INTF :281; B0I 0x0 = 1)
};
static inline int thor_bdsi_i1_ok(uint32_t off, uint32_t value) {
    for (unsigned i = 0; i < THOR_BDSI_NI1; ++i)
        if (thor_bdsi_i1_regs[i][0] == off) return value == thor_bdsi_i1_regs[i][1] || value == thor_bdsi_i1_regs[i][2];
    return 0;
}

// The static allow-list, independent of the list: (window, offset, value) any B3 store may have. dispcc: only the *0 registers named
// above; the pclk0/byte0 CFG source only XO (0) or DSI0's own PLL output (1 dsiclk for pclk0, 2 byteclk for byte0; never 3/4 = DSI1,
// CC :164-170); CMD only CMD_UPDATE; CBCR only 0/1. DSI0: inside its 0x400 DT range. PHY0: inside 0x800 (CMN, lanes, PLL). Nothing else.
static inline int thor_bdsi_addr_ok(unsigned w, uint32_t off, uint32_t value) {
    if (off & 3u) return 0;
    if (w == THOR_BDSI_W_CC) {
        switch (off) {
        case THOR_BDSI_CC_PCLK0_CFG: return value == 0u || value == THOR_BDSI_PCLK0_CFG;
        case THOR_BDSI_CC_BYTE0_CFG: return value == 0u || value == THOR_BDSI_BYTE0_CFG;
        case THOR_BDSI_CC_PCLK0_CMD: case THOR_BDSI_CC_BYTE0_CMD: return value == 1u;
        case THOR_BDSI_CC_PCLK0_CBCR: case THOR_BDSI_CC_BYTE0_CBCR: case THOR_BDSI_CC_BYTE0_INTF_CBCR: case THOR_BDSI_CC_ESC0_CBCR:
            return value <= 1u;
        default: return 0;
        }
    }
    if (w == THOR_BDSI_W_DSI) return off < thor_bdsi_win_limit[THOR_BDSI_W_DSI] && off != THOR_BDSI_D_HW;
    if (w == THOR_BDSI_W_PHY) return off < thor_bdsi_win_limit[THOR_BDSI_W_PHY];
    if (w == THOR_BDSI_W_I1) return thor_bdsi_i1_ok(off, value);
    return 0;
}

// ==== Round B5 (thor-bdisp=7): the B4c path with a real picture. DMA0 (sspp_8) fetches the CPU-drawn test card (ThorBcard.h) from
// DarwinBoot's buffer (/chosen/darwinboot-bdisp-buffer, ThorBmem.h; T43 proved CPU write / clean / uncached readback there), LM_2 blends
// it at stage 0, CTL_1 binds DMA0 -> LM_2 -> PINGPONG_2 -> INTF_1, INTF_1's timing engine last. ====
// The exact (window, offset, on value, off value) of every DPU store B5 may make; nothing else in DMA0, CTL_1 or LM_2, and on INTF_1 only
// INTF_MUX and PROG_FETCH_START besides B4c's thirteen. On = docs/thor-b5-notes.md section 3 (ThorBcard.h THOR_B5_*), off = T34 (macOS at
// handover, bdisp-diff-vs-B0.txt ctl_1 :121-171, sspp_8 :376-408, intf_1 :550-556, lm_2 :692-716) where T34 covers the offset; DMA0
// 0x108/0x118/0x128/0x134/0x138 are outside T34's sspp_8 spans (0x000-0x07c, 0x330-0x33c): their idle 0 is an unverified expectation
// (the precheck refuses unless they read 0). T45 (thor-b5-dry=1, raw rows r 28-30) measured 0x108/0x118/0x128 = 0 at idle, matching;
// 0x138 is an action the precheck does not read (still unverified). 0x134 CDP_CNTL is no longer synthetic: T45 measured 0xf (B5 M n=1
// 36=D134:0000000f, r 34), so its off word is 0xf (precheck expectation and undo restore). Equal on and off: a clear, or the value macOS already holds. SRC0 (DMA0 0x014) has on = off =
// 0 here and thor_bdsi5_reg_ok refuses it: its only non-zero value is the validated buffer address (ThorBdsi.cpp thor_bdsi5_guard), never
// a literal. CTL_1 +0xe4 (T34 :161 0) and +0xe0 (T34 1) are never written. SSPP = ref/thor-bottom/dpu_hw_sspp.c, LM = dpu_hw_lm.c, CTL =
// dpu_hw_ctl.c, INTF = dpu_hw_intf.c.
#define THOR_BDSI5_NREG 24u
#define THOR_BDSI5_SRC0 0x014u
static const uint32_t thor_bdsi5_regs[THOR_BDSI5_NREG][4] THOR_BDSI_CONST = {
    {THOR_BDSI_W_DMA0, 0x014u, 0u, 0u},            // SRC0_ADDR: the validated buffer (ThorBdsi.cpp), never from this table (SSPP :25, :484)
    {THOR_BDSI_W_DMA0, 0x024u, 0x000010e0u, 0u},   // SRC_YSTRIDE0 4320 = 1080 x 4 (SSPP :29, :500-525)
    {THOR_BDSI_W_DMA0, 0x000u, 0x04d80438u, 0u},   // SRC_SIZE 1240 << 16 | 1080 (SSPP :21; B0 equal)
    {THOR_BDSI_W_DMA0, 0x00cu, 0x04d80438u, 0u},   // OUT_SIZE (SSPP :23; B0 equal)
    {THOR_BDSI_W_DMA0, 0x108u, 0x04d80438u, 0u},   // SW_PIX_EXT_C0_REQ_PIXELS (SSPP :48, :403-408; off unverified)
    {THOR_BDSI_W_DMA0, 0x118u, 0x04d80438u, 0u},   // SW_PIX_EXT_C1C2_REQ_PIXELS (SSPP :51, :417-420; off unverified)
    {THOR_BDSI_W_DMA0, 0x128u, 0x04d80438u, 0u},   // SW_PIX_EXT_C3_REQ_PIXELS (SSPP :54, :423-426; off unverified)
    {THOR_BDSI_W_DMA0, 0x030u, 0x000236ffu, 0u},   // SRC_FORMAT XBGR8888 (SSPP :291-307, mdp_format.c:358-360)
    {THOR_BDSI_W_DMA0, 0x034u, 0x03010002u, 0u},   // SRC_UNPACK_PATTERN C3 C1 C0 C2 (byte 0 = R; B0 equal)
    {THOR_BDSI_W_DMA0, 0x038u, 0x80000000u, 0x80000000u},   // SRC_OP_MODE PE_OVERRIDE (SSPP :348); T34 holds it
    {THOR_BDSI_W_DMA0, 0x138u, 0x80000000u, 0x80000000u},   // UBWC_ERROR_STATUS clear (SSPP :57, :370; an action, not a restore word)
    // CDP_CNTL on 0x9 = PRELOAD_AHEAD_64 | ENABLE: dpu_hw_util.c:545 (PRELOAD_AHEAD_64 always), :547-548 (ENABLE); UBWC_META :549-550 and
    // TILE_AMORTIZE :551-553 only for UBWC / tiled formats, and XBGR8888 linear is neither. Off 0xf measured T45 (r 34), not synthetic.
    {THOR_BDSI_W_DMA0, 0x134u, 0x9u, 0xfu},
    {THOR_BDSI_W_LM2, 0x004u, 0x04d80438u, 0u},    // LM OUT_SIZE (LM :72-83)
    {THOR_BDSI_W_LM2, 0x024u, 0x00ff0000u, 0u},    // BLEND0_CONST_ALPHA fg 0xff, bg 0 (LM :142-146; B0 equal)
    {THOR_BDSI_W_LM2, 0x020u, 0x100u, 0u},         // BLEND0_OP FG_CONST | BG_CONST, opaque (dpu_crtc.c:330-336)
    {THOR_BDSI_W_LM2, 0x000u, 0x2u, 0u},           // OP_MODE 1 << DPU_STAGE_0 (LM :200, dpu_crtc.c:497; B0 equal)
    {THOR_BDSI_W_CTL1, 0x0fcu, 0x1u, 0u},          // FETCH_PIPE_ACTIVE DMA0 = bit 0 (CTL :65-67, :738-752; B0 equal)
    {THOR_BDSI_W_CTL1, 0x008u, 0x01080000u, 0u},   // LAYER(LM_2) BORDER_OUT | DMA0 stage 1 << 18 (CTL :498, :529-562; B0 equal)
    {THOR_BDSI_W_CTL1, 0x014u, 0xf0000000u, 0xf0000000u},   // CTL_TOP group 0xf, video mode (CTL :587); T34 holds it
    {THOR_BDSI_W_CTL1, 0x0f4u, 0x2u, 0u},          // INTF_ACTIVE BIT(INTF_1 - INTF_0) (CTL :597-614; B0 equal)
    {THOR_BDSI_W_CTL1, 0x110u, 0x2u, 0x2u},        // INTF_FLUSH BIT(1) (CTL :151-152, :339-342; a command, re-issued at undo)
    {THOR_BDSI_W_CTL1, 0x018u, 0x80020900u, 0x80020900u},   // FLUSH INTF 31 | CTL 17 | DMA0 11 | LM_2 8 (CTL :180, :218, :257, :279)
    {THOR_BDSI_W_I1, 0x25cu, 0x000f0002u, 0x000f000fu},     // INTF_MUX PINGPONG_2 (INTF :308-323; B0 equal); T34 0x000f000f
    {THOR_BDSI_W_I1, 0x170u, 0x00160061u, 0u},     // PROG_FETCH_START (dpu_encoder_phys_vid.c:171-200; B0 equal)
};
static inline int thor_bdsi5_reg_ok(unsigned w, uint32_t off, uint32_t value) {
    if (w == THOR_BDSI_W_DMA0 && off == THOR_BDSI5_SRC0) return 0;   // both directions need the buffer's phase (thor_bdsi5_guard)
    for (unsigned i = 0; i < THOR_BDSI5_NREG; ++i)
        if (thor_bdsi5_regs[i][0] == w && thor_bdsi5_regs[i][1] == off) return value == thor_bdsi5_regs[i][2] || value == thor_bdsi5_regs[i][3];
    return 0;
}
// The static allow-list of mode m: the window exists in m and is read-write, the offset is word-aligned and under the store limit, and
// (w, off, value) is in thor_bdsi_addr_ok (B3/B4c) or, in mode 7 alone, thor_bdsi5_reg_ok. Necessary, never sufficient: the ordered
// lists (B3/B4c, thor_bdsi_admit) and the B5 plan's sequence decide when. INTF_2, PINGPONG_2 and MDP top are never read-write.
static inline int thor_bdsi_addr_mode(unsigned w, uint32_t off, uint32_t value, unsigned mode) {
    if (!thor_bdsi_win_mode(w, mode) || !thor_bdsi_win_rw(w) || (off & 3u) || off >= thor_bdsi_win_limit[w]) return 0;
    if (thor_bdsi_addr_ok(w, off, value)) return 1;
    return mode == 7u && thor_bdsi5_reg_ok(w, off, value);
}

// ==== Round B4c (thor-bdisp=6; B4b's list without 0x08c/0x094/0x0b8, UNDERFLOW_COLOR red): DSI0 video mode, panel init in video mode,
// INTF_1 timing engine as B0 with its underflow colour as the picture, 30 s lit at 0x40, then off. ====
// Runs after B3's bring-up and B3 packets 0..1 (37 01, 0A before = 0x08), only when that 0A shows sleep-out and display-on clear (the
// panel answers, asleep after B2's reset). Its own ordered list (entries below), its own guard (thor_bdsi4_take), DCS through the same
// TPG DMA FIFO path. Order as upstream (header Round B4b 3): DSI timing / VID_CFG0 (HOST :1087-1104, :828-851), host video mode on
// (DSM :294-300 dsi_mgr_bridge_pre_enable: power on, then msm_dsi_host_enable, HOST :2439-2445 op_mode_config, CTRL 0x1f3 = B0 :7),
// the panel prepare after it (PANEL :286 prepare_prev_first; :93-116: F0 50, B9 00, 11, 29, 28 ms; 120 ms after 11 per 0057 :108), each
// packet with CTRL | CMD_MODE_EN before and CTRL restored after (HOST :2190-2196 xfer_prepare, :2208 xfer_restore), then the INTF timing
// setup (VID :446-502 -> INTF :243-271) and the timing engine last (VID :661-665). Teardown as upstream's disable path: 28 / 50 ms / 10 in
// video mode with the command engine opened (HOST :2190-2197), then the timing engine off, INTF_1 back to T34, the host's video mode off
// and its soft reset (HOST :2459-2471: "Since we have disabled INTF, the video engine won't stop so that the cmd engine will be
// blocked"), then B3's own teardown.
// No MDP top register: INTF_1 is wired to DSI0 (LDPU :316-319 controller_id DSI0); DISP_INTF_SEL (top 0x004, dpu_hwio.h:13) reads 0 in
// both B0 and T34 (bdisp-diff-vs-B0.txt top rows), so neither Linux nor macOS uses it. No CTL, LM, PINGPONG or INTF_MUX write: with nothing
// feeding INTF_1 (INTF_MUX stays 0xf = no pingpong, T34) the INTF sends UNDERFLOW_COLOR. No TPG register. [inf: the INTF timing engine runs
// without a CTL flush; T38/T39 measured it at 59.9 Hz.]
#define THOR_BDSI_DCS_STEP 0xffffu        // store(step = this): a DCS store (thor_bdsi_dcs_take)
#define THOR_BDSI_K_PKT 2u                // a B4c list entry that sends thor_bdsi4_pkts[value]
#define THOR_BDSI4_STEP 0x1000u           // store(step = this + i): B4c list entry i
#define THOR_BDSI4_HOLD_STEP 0xfffeu      // store(step = this): a hold-time 0A read (CTRL 0x1f7, the read packet, CTRL 0x1f3)
#define THOR_BDSI4_NPKT 8u
#define THOR_BDSI4_PKT_RD 3u
static const struct thor_bdsi_pkt thor_bdsi4_pkts[THOR_BDSI4_NPKT] THOR_BDSI_CONST = {
    {"29", 1, 0, {0x80050029u, 0}, 0u},             // 0 display on (PANEL :72); its 28 ms (PANEL :113) is on the CTRL restore entry
    {"28", 1, 0, {0x80050028u, 0}, 50000u},         // 1 display off, 50 ms (PANEL :84-85)
    {"10", 1, 0, {0x80050010u, 0}, 120000u},        // 2 enter sleep, 120 ms (0057 :108, as B3)
    {"rd 0a", 1, 1, {0xa006000au, 0}, 0u},          // 3 DCS read 0A (after 10; the hold samples use it too)
    {"f0 50", 1, 0, {0x802350f0u, 0}, 0u},          // 4 generic short write 2 (PANEL :67)
    {"b9 00", 1, 0, {0x802300b9u, 0}, 0u},          // 5 (PANEL :68)
    {"11", 1, 0, {0x80050011u, 0}, 0u},             // 6 exit sleep (PANEL :70); its 120 ms (0057 :108) is on the CTRL restore entry
    {"51 40", 2, 0, {0xc0390003u, 0xff004051u}, 0u}, // 7 brightness 0x40 = 1/4 (Q6-5), before 29 (deviation: header Round B4b 3)
};
// D row slot of B4c packet p: 0..3 the packets 29/28/10/0A, 4..6 the hold reads, 7..10 the init packets f0 50 / b9 00 / 11 / 51.
#define THOR_BDSI4_ND 11u
static inline unsigned thor_bdsi4_dslot(unsigned p) {return p < 4u ? p : p + 3u;}
#define THOR_BDSI4_CTRL_VID 0x1f3u        // CTRL ENABLE | VID_MODE_EN | LANE0..3 | CLK_EN (B0 :7)
#define THOR_BDSI4_CTRL_VIDCMD 0x1f7u     // the same | CMD_MODE_EN while a DCS packet goes out in video mode (HOST :2193-2196)
#define THOR_BDSI4_CTRL_OFF 0x1f0u        // op_mode_config(false): ENABLE | VID | CMD cleared (HOST :1167-1171)
#define S4(w, off, v, us) {THOR_BDSI_K_ST, THOR_BDSI_W_##w, 0, -1, off, v, 0u, us}
#define T4(w, off, v, us, n) {THOR_BDSI_K_ST, THOR_BDSI_W_##w, 0, n, off, v, 0u, us}
#define P4(pkt, n) {THOR_BDSI_K_PKT, THOR_BDSI_W_DSI, 0, n, 0, pkt, 0u, 0u}
#define THOR_BDSI4_N 62u
#define THOR_BDSI4_NUP 35u                // entries 0..34 bring the picture up; 35.. tear it down (needs: entry, or -2 always)
#define THOR_BDSI4_VIDEO 6u
#define THOR_BDSI4_PKT11 14u
#define THOR_BDSI4_PKT29 20u
#define THOR_BDSI4_I1_FIRST 22u
#define THOR_BDSI4_TE 34u
static const struct thor_bdsi_step thor_bdsi4_seq[THOR_BDSI4_N] THOR_BDSI_CONST = {
    // DSI0 video: VID_CFG0 / ACTIVE_H / ACTIVE_V / TOTAL / ACTIVE_HSYNC / ACTIVE_VSYNC_VPOS = B0 :7-9 (REG 0x0c, 0x20-0x2c, 0x34; window
    // = REG + 4). VID_CFG1 and ACTIVE_VSYNC_HPOS are 0 in B0 and T34: not written.
    S4(DSI, 0x010, 0x9130u, 0u), S4(DSI, 0x024, 0x04600028u, 0u), S4(DSI, 0x028, 0x04e4000cu, 0u), S4(DSI, 0x02c, 0x04f3047bu, 0u),   // 0-3
    S4(DSI, 0x030, 0x00040000u, 0u), S4(DSI, 0x038, 0x00040000u, 0u),                                                               // 4-5
    S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),     // 6 CTRL 0x1f3: host video mode on (HOST :2443), before the panel prepare (DSM :300)
    // Panel prepare in video mode (PANEL :61-74, :93-116), each packet in CTRL 0x1f7 ... 0x1f3 (HOST :2193-2196, :2208).
    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(4u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),          // 7-9 F0 50
    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(5u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),          // 10-12 B9 00
    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(6u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 120000u),     // 13-15 11, 120 ms
    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(7u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u),          // 16-18 51 40 00
    S4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u), P4(0u, -1), S4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 28000u),      // 19-21 29, 28 ms
    // INTF_1 timing setup in INTF :243-271 order (thor_bdsi_i1_regs values), the timing engine last. No 0x08c/0x094/0x0b8 (B4c).
    S4(I1, 0x008, 0x047c0004u, 0u), S4(I1, 0x00c, 0x00163630u, 0u), S4(I1, 0x014, 0x000011f0u, 0u), S4(I1, 0x03c, 0x045f0028u, 0u),  // 22-25
    S4(I1, 0x01c, 0x000035d0u, 0u), S4(I1, 0x024, 0x0015ee6fu, 0u), S4(I1, 0x048, 0x00ff0000u, 0u), S4(I1, 0x0a8, 0x3u, 0u),          // 26-29
    S4(I1, 0x004, 0x80800000u, 0u), S4(I1, 0x090, 0x2100u, 0u), S4(I1, 0x060, 0x10u, 0u), S4(I1, 0x064, 0x045f0028u, 0u),            // 30-33
    S4(I1, 0x000, 0x1u, 0u),                     // 34 TIMING_ENGINE_EN 1: frames flow (the hold starts here)
    // ---- teardown ----
    T4(DSI, 0x004, THOR_BDSI4_CTRL_VIDCMD, 0u, 6), // 35 command engine open in video mode
    P4(1u, 20),                                  // 36 28, 50 ms (only after 29 went out)
    P4(2u, -2),                                  // 37 10, 120 ms
    P4(3u, -2),                                  // 38 0A read after 10
    T4(DSI, 0x004, THOR_BDSI4_CTRL_VID, 0u, 6),  // 39
    T4(I1, 0x000, 0x0u, 20000u, 34),             // 40 timing engine off, then one frame (16.7 ms) and margin
    // INTF_1 back to T34 (macOS handover; PANEL_FORMAT already held this value).
    T4(I1, 0x008, 0x0u, 0u, 22), T4(I1, 0x00c, 0x0u, 0u, 23), T4(I1, 0x014, 0x0u, 0u, 24), T4(I1, 0x03c, 0x0u, 0u, 25),              // 41-44
    T4(I1, 0x01c, 0x0u, 0u, 26), T4(I1, 0x024, 0x0u, 0u, 27), T4(I1, 0x048, 0x0u, 0u, 28), T4(I1, 0x0a8, 0x0u, 0u, 29),              // 45-48
    T4(I1, 0x004, 0x00800000u, 0u, 30), T4(I1, 0x090, 0x2100u, 0u, 31), T4(I1, 0x060, 0x110u, 0u, 32), T4(I1, 0x064, 0x0u, 0u, 33),  // 49-52
    T4(DSI, 0x004, THOR_BDSI4_CTRL_OFF, 0u, 6),  // 53 video mode off
    T4(DSI, 0x118, 0x1u, 20000u, 6),             // 54 soft reset (HOST :1146-1153; CLK_CTRL 0x23f from B3 entry 125), 20 ms
    T4(DSI, 0x118, 0x0u, 0u, 6),                 // 55
    // DSI0 video registers back to T34 (VID_CFG0 0x20008000, the rest 0).
    T4(DSI, 0x010, 0x20008000u, 0u, 0), T4(DSI, 0x024, 0x0u, 0u, 1), T4(DSI, 0x028, 0x0u, 0u, 2), T4(DSI, 0x02c, 0x0u, 0u, 3),        // 56-59
    T4(DSI, 0x030, 0x0u, 0u, 4), T4(DSI, 0x038, 0x0u, 0u, 5),                                                                       // 60-61
};
#undef S4
#undef T4
#undef P4
#define THOR_BDSI4_MAXHOLD 3u
struct thor_bdsi4_g {unsigned next, cur, pidx, hidx, holds; uint32_t done[(THOR_BDSI4_N + 31u) / 32u];};
static inline int thor_bdsi4_due(const struct thor_bdsi4_g *g, unsigned i) {
    const int n = thor_bdsi4_seq[i].needs;
    return n == -2 || (n >= 0 && ((g->done[(unsigned)n / 32u] >> ((unsigned)n % 32u)) & 1u));
}
// B4c is closed for B3's teardown: never started, or in its own teardown (an entry past THOR_BDSI4_NUP was taken: 10 is always due) with
// no packet or hold read half sent. B3's teardown is refused before that (thor_bdsi_admit), so the link cannot go down under the lit
// panel or a DCS packet; a later refused B4 teardown store does not block B3's teardown.
static inline int thor_bdsi4_closed(const struct thor_bdsi4_g *g) {
    return !g->next || (!g->pidx && !g->hidx && g->next > THOR_BDSI4_NUP);
}
// The B4c guard. Mode 6 only, and only once B3's whole bring-up went out, nothing of B3 was torn down and B3 sent exactly packets 0..1.
// List entry i: bring-up strictly in order; teardown entries only when due (their needs went out, or always for -2), never passing a
// due one; a packet entry admits its stores in thor_bdsi_pkt_store_x order. Hold reads: only between the last bring-up entry and the
// first teardown entry, at most THOR_BDSI4_MAXHOLD, each exactly CTRL 0x1f7, the 0A read packet, CTRL 0x1f3.
static inline int thor_bdsi4_take(struct thor_bdsi4_g *g, unsigned b3next, const uint32_t *b3done, unsigned b3pkt, unsigned b3idx, unsigned step,
                                  unsigned w, uint32_t off, uint32_t value, unsigned mode) {
    if (mode != 6u || b3next != THOR_BDSI_UP_NEXT || b3pkt != THOR_BDSI_PKT_B4B || b3idx != 0u) return 0;
    for (unsigned j = 0; j < THOR_BDSI_TEAR; ++j) if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST && !thor_bdsi_done(b3done, (int)j)) return 0;
    uint32_t o = 0, v = 0;
    if (step == THOR_BDSI4_HOLD_STEP) {
        if (g->next != THOR_BDSI4_NUP || g->holds >= THOR_BDSI4_MAXHOLD) return 0;
        const struct thor_bdsi_pkt *rd = &thor_bdsi4_pkts[THOR_BDSI4_PKT_RD];
        const unsigned n = thor_bdsi_pkt_stores_x(rd);
        if (g->hidx == 0u) {o = THOR_BDSI_D_CTRL; v = THOR_BDSI4_CTRL_VIDCMD;}
        else if (g->hidx <= n) thor_bdsi_pkt_store_x(rd, g->hidx - 1u, &o, &v);
        else {o = THOR_BDSI_D_CTRL; v = THOR_BDSI4_CTRL_VID;}
        if (w != THOR_BDSI_W_DSI || o != off || v != value) return 0;
        if (++g->hidx == n + 2u) {g->hidx = 0; ++g->holds;}
        return 1;
    }
    if (step < THOR_BDSI4_STEP || step - THOR_BDSI4_STEP >= THOR_BDSI4_N) return 0;
    const unsigned i = step - THOR_BDSI4_STEP;
    const struct thor_bdsi_step *s = &thor_bdsi4_seq[i];
    if (g->pidx && i == g->cur) {
        const struct thor_bdsi_pkt *pk = &thor_bdsi4_pkts[thor_bdsi4_seq[g->cur].value];
        if (w != THOR_BDSI_W_DSI || !thor_bdsi_pkt_store_x(pk, g->pidx, &o, &v) || o != off || v != value) return 0;
        if (++g->pidx == thor_bdsi_pkt_stores_x(pk)) g->pidx = 0;
        return 1;
    }
    if (i < g->next) return 0;
    if (i < THOR_BDSI4_NUP) {
        if (i != g->next) return 0;
    } else {
        if (!thor_bdsi4_due(g, i)) return 0;
        for (unsigned j = g->next > THOR_BDSI4_NUP ? g->next : THOR_BDSI4_NUP; j < i; ++j) if (thor_bdsi4_due(g, j)) return 0;
    }
    if (s->kind == THOR_BDSI_K_PKT) {
        if (w != THOR_BDSI_W_DSI || !thor_bdsi_pkt_store_x(&thor_bdsi4_pkts[s->value], 0, &o, &v) || o != off || v != value) return 0;
    } else if (s->w != w || s->off != off || s->value != value) return 0;
    g->hidx = 0;                          // a later list entry abandons an unfinished hold read or packet (it never goes back)
    g->pidx = 0;
    g->next = i + 1u;
    g->done[i / 32u] |= 1u << (i % 32u);
    if (s->kind == THOR_BDSI_K_PKT && thor_bdsi_pkt_stores_x(&thor_bdsi4_pkts[s->value]) > 1u) {g->cur = i; g->pidx = 1;}
    return 1;
}
// Every guard state, and the one admit both ThorBdsi.cpp's guard and the host model call: the static allow-list, INTF_1 only in mode 6,
// then the DCS sequence, the B4c list, or B3's list (its teardown only once B4c is closed).
struct thor_bdsi_gs {unsigned next; uint32_t done[THOR_BDSI_DONE_WORDS]; unsigned pkt, idx; struct thor_bdsi4_g g4;};
static inline int thor_bdsi_admit(struct thor_bdsi_gs *s, unsigned step, unsigned w, uint32_t off, uint32_t value, unsigned mode) {
    if (!thor_bdsi_addr_ok(w, off, value)) return 0;
    if (w == THOR_BDSI_W_I1 && mode != 6u) return 0;
    if (step == THOR_BDSI_DCS_STEP) return thor_bdsi_dcs_take(s->next, s->done, &s->pkt, &s->idx, w, off, value, mode);
    if (step >= THOR_BDSI4_STEP) return thor_bdsi4_take(&s->g4, s->next, s->done, s->pkt, s->idx, step, w, off, value, mode);
    if (mode == 6u && step >= THOR_BDSI_TEAR && !thor_bdsi4_closed(&s->g4)) return 0;
    return thor_bdsi_seq_take(&s->next, s->done, step, w, off, value, mode);
}

// ---- B5 guard (mode 7 only). Bring-up: B3's list, DCS packets 0..1 and B4c's entries 0..34 under mode 6's grammar (thor_bdsi_seq_take,
// thor_bdsi_dcs_take, thor_bdsi4_take), with the DPU stores (step THOR_BDSI5_UP + i, i = thor_bdsi5_regs index) in the fixed order
// thor_bdsi5_up_order: positions 0..17 (SRC0 first, then DMA0 / LM_2 / CTL_1 layer) only once B4c entries 0..21 went out (29 sent, g4.next
// == THOR_BDSI4_I1_FIRST), positions 18..23 (CTL top / INTF_ACTIVE / INTF_MUX / PROG_FETCH / INTF_FLUSH / FLUSH) only at g4.next ==
// THOR_BDSI4_TE. B4c entry THOR_BDSI4_I1_FIRST needs positions 0..17 done, THOR_BDSI4_TE all 24. SRC0's value must equal the buffer the
// guard was armed with (thor_bdsi5_arm: ThorBmem sealed it after its uncached verify) and the buffer ThorBmem holds sealed now (cur).
// Undo: the fixed slot order thor_bdsi5_down (28, TE off, CTL_1 clear + a fresh INTF_FLUSH / FLUSH, INTF_MUX / PROG_FETCH, LM_2, DMA0,
// SRC0 = 0 last of the pipe, then B4c's 10 / 0A / CTRL / INTF_1 / DSI0 video teardown), never back; a slot is due when what it undoes went
// out; a due slot may be passed (a refused undo store does not stop the next one: each undo step is attempted). B3's teardown only once
// the B5 undo reached its B4c part with no packet half sent (or B4c / B5 never started); B3's teardown entries may be passed likewise.
#define THOR_BDSI5_UP 0x2000u
#define THOR_BDSI5_DOWN 0x3000u
#define THOR_BDSI5_NUP 24u
#define THOR_BDSI5_NUP1 18u                 // positions 0..17 before INTF_1's setup
static const uint8_t thor_bdsi5_up_order[THOR_BDSI5_NUP] THOR_BDSI_CONST = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17,
                                                                              18, 19, 22, 23, 20, 21};
enum {THOR_BDSI5_R_CLEAR = 10, THOR_BDSI5_R_FETCH = 16, THOR_BDSI5_R_LAYER, THOR_BDSI5_R_TOP, THOR_BDSI5_R_ACTIVE, THOR_BDSI5_R_IFLUSH,
      THOR_BDSI5_R_FLUSH, THOR_BDSI5_R_MUX, THOR_BDSI5_R_PROG};
// Undo slots: kind 0 = B4c entry (arg = entry), 1 = DPU restore (arg = regs index; value the T34 off word), 2 = a fresh flush command
// (arg = THOR_BDSI5_R_IFLUSH / R_FLUSH; due when FLUSH went up). u = the undo group logged (THOR_BDSI5_NUNDO).
struct thor_bdsi5_slot {uint8_t kind, arg, u;};
#define THOR_BDSI5_NDOWN 50u
#define THOR_BDSI5_DOWN_B4 26u              // first slot of B4c's own teardown (entry 37, the 10); B3's teardown waits for it
static const struct thor_bdsi5_slot thor_bdsi5_down[THOR_BDSI5_NDOWN] THOR_BDSI_CONST = {
    {0, 35, 0}, {0, 36, 1}, {0, 40, 2},                                                  // CTRL 0x1f7, 28, TE off
    {1, THOR_BDSI5_R_LAYER, 3}, {1, THOR_BDSI5_R_FETCH, 3}, {1, THOR_BDSI5_R_ACTIVE, 3}, {1, THOR_BDSI5_R_TOP, 3},   // CTL_1 clear
    {2, THOR_BDSI5_R_IFLUSH, 4}, {2, THOR_BDSI5_R_FLUSH, 4},                             // INTF_FLUSH, FLUSH (a fresh command pair)
    {1, THOR_BDSI5_R_MUX, 5}, {1, THOR_BDSI5_R_PROG, 5},                                 // INTF_1 MUX back to 0xf, PROG_FETCH 0
    {1, 15, 6}, {1, 14, 6}, {1, 13, 6}, {1, 12, 6},                                      // LM_2
    {1, 11, 7}, {1, 9, 7}, {1, 8, 7}, {1, 7, 7}, {1, 6, 7}, {1, 5, 7}, {1, 4, 7}, {1, 3, 7}, {1, 2, 7}, {1, 1, 7},   // DMA0
    {1, 0, 8},                                                                           // SRC0 = 0 (the buffer stays sealed)
    {0, 37, 9}, {0, 38, 10}, {0, 39, 11},                                                // 10, 0A read, CTRL 0x1f3
    {0, 41, 12}, {0, 42, 12}, {0, 43, 12}, {0, 44, 12}, {0, 45, 12}, {0, 46, 12}, {0, 47, 12}, {0, 48, 12}, {0, 49, 12}, {0, 50, 12},
    {0, 51, 12}, {0, 52, 12},                                                            // INTF_1 back to T34
    {0, 53, 13}, {0, 54, 13}, {0, 55, 13},                                               // DSI0 video off, soft reset
    {0, 56, 14}, {0, 57, 14}, {0, 58, 14}, {0, 59, 14}, {0, 60, 14}, {0, 61, 14},        // DSI0 video registers back to T34
};
struct thor_bdsi5_g {unsigned up, down, word, started; uint32_t upd, pa, src;};   // src: 1 once SRC0's store was admitted (issued)
static inline void thor_bdsi5_arm(struct thor_bdsi5_g *g, uint64_t pa) {
    g->up = g->down = g->word = g->started = 0; g->upd = 0; g->src = 0;
    g->pa = thor_bmem_map_ok(pa, THOR_BMEM_SIZE, pa, 0u) ? (uint32_t)pa : 0u;
}
static inline int thor_bdsi5_done5(const struct thor_bdsi5_g *g, unsigned i) {return i < THOR_BDSI5_NREG && ((g->upd >> i) & 1u);}
static inline int thor_bdsi5_slot_due(const struct thor_bdsi_gs *s, const struct thor_bdsi5_g *g, unsigned j) {
    const struct thor_bdsi5_slot *d = &thor_bdsi5_down[j];
    if (d->kind == 1u) return thor_bdsi5_done5(g, d->arg);
    if (d->kind == 2u) return thor_bdsi5_done5(g, THOR_BDSI5_R_FLUSH);
    const int n = thor_bdsi4_seq[d->arg].needs;
    const unsigned e = n == -2 ? THOR_BDSI4_PKT11 : (unsigned)n;
    return n != -1 && ((s->g4.done[e / 32u] >> (e % 32u)) & 1u);
}
// The (offset, value) slot j admits as its word-th store; 0 when it has no such store.
static inline int thor_bdsi5_slot_store(const struct thor_bdsi5_slot *d, unsigned word, unsigned *w, uint32_t *off, uint32_t *value) {
    if (d->kind != 0u) {
        if (word) return 0;
        *w = thor_bdsi5_regs[d->arg][0]; *off = thor_bdsi5_regs[d->arg][1];
        *value = d->kind == 2u ? thor_bdsi5_regs[d->arg][2] : thor_bdsi5_regs[d->arg][3];
        return 1;
    }
    const struct thor_bdsi_step *e = &thor_bdsi4_seq[d->arg];
    *w = e->w;
    if (e->kind == THOR_BDSI_K_PKT) return thor_bdsi_pkt_store_x(&thor_bdsi4_pkts[e->value], word, off, value);
    if (word) return 0;
    *off = e->off; *value = e->value;
    return 1;
}
// B5 is closed for B3's teardown when B4c / B5 never started, or when no undo slot before B4c's own teardown (THOR_BDSI5_DOWN_B4) is still
// due at or after the cursor: the pipe, 28 and TE off are done or were never up. A packet whose word was refused is abandoned (never
// resumed), so it does not hold B3's teardown back.
static inline int thor_bdsi5_closed(const struct thor_bdsi_gs *s, const struct thor_bdsi5_g *g) {
    if (!s->g4.next && !g->started) return 1;
    for (unsigned j = g->word ? g->down + 1u : g->down; j < THOR_BDSI5_DOWN_B4; ++j) if (thor_bdsi5_slot_due(s, g, j)) return 0;
    return 1;
}
// B3 teardown in mode 7: exact entry, not before *next, only when what it undoes went out; a due entry may be passed (attempt every one).
static inline int thor_bdsi5_b3_tear(unsigned *next, const uint32_t *done, unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (step < THOR_BDSI_TEAR || step >= THOR_BDSI_NSTEP || step < *next) return 0;
    const struct thor_bdsi_step *e = &thor_bdsi_seq[step];
    if (e->kind != THOR_BDSI_K_ST || e->w != w || e->off != off || e->value != value || !thor_bdsi_done(done, e->needs)) return 0;
    *next = step + 1u;
    return 1;
}
// cur: the buffer ThorBmem holds sealed now (0 none).
static inline int thor_bdsi5_admit(struct thor_bdsi_gs *s, struct thor_bdsi5_g *g, unsigned step, unsigned w, uint32_t off, uint32_t value,
                                   unsigned mode, uint64_t cur) {
    if (mode != 7u) return 0;
    const int src = w == THOR_BDSI_W_DMA0 && off == THOR_BDSI5_SRC0;
    if (!src && !thor_bdsi_addr_mode(w, off, value, 7u)) return 0;
    if (src && (step != THOR_BDSI5_UP && step != THOR_BDSI5_DOWN)) return 0;
    if (step >= THOR_BDSI5_UP && step < THOR_BDSI5_UP + THOR_BDSI5_NREG) {
        const unsigned i = step - THOR_BDSI5_UP;
        if (s->next != THOR_BDSI_UP_NEXT || g->up >= THOR_BDSI5_NUP || thor_bdsi5_up_order[g->up] != i || g->down || g->word) return 0;
        if (s->g4.next != (g->up < THOR_BDSI5_NUP1 ? THOR_BDSI4_I1_FIRST : THOR_BDSI4_TE) || s->g4.pidx) return 0;
        if (thor_bdsi5_regs[i][0] != w || thor_bdsi5_regs[i][1] != off) return 0;
        if (src) {
            if (!g->pa || g->src || value != g->pa || cur != (uint64_t)g->pa) return 0;
            g->src = 1;
        } else if (value != thor_bdsi5_regs[i][2]) return 0;
        g->upd |= 1u << i; ++g->up; g->started = 1;
        return 1;
    }
    const int b4 = step >= THOR_BDSI4_STEP && step < THOR_BDSI4_STEP + THOR_BDSI4_N;
    if ((step >= THOR_BDSI5_DOWN && step < THOR_BDSI5_DOWN + THOR_BDSI5_NREG) || (b4 && step - THOR_BDSI4_STEP >= THOR_BDSI4_NUP)) {
        // the undo slot this store names: the current one (a further word of its packet) or a later one (its first word). Never once
        // B3's teardown began.
        unsigned w2 = 0; uint32_t o = 0, v = 0;
        if (s->next != THOR_BDSI_UP_NEXT) return 0;
        if (g->word && g->down < THOR_BDSI5_NDOWN) {
            const struct thor_bdsi5_slot *d = &thor_bdsi5_down[g->down];
            if (d->kind == 0u && b4 && step - THOR_BDSI4_STEP == d->arg && thor_bdsi5_slot_store(d, g->word, &w2, &o, &v) && w2 == w &&
                o == off && v == value) {
                ++g->word;
                if (!thor_bdsi5_slot_store(d, g->word, &w2, &o, &v)) {g->word = 0; ++g->down;}
                return 1;
            }
        }
        for (unsigned j = g->word ? g->down + 1u : g->down; j < THOR_BDSI5_NDOWN; ++j) {
            const struct thor_bdsi5_slot *d = &thor_bdsi5_down[j];
            const int names = d->kind == 0u ? b4 && step - THOR_BDSI4_STEP == d->arg : !b4 && step - THOR_BDSI5_DOWN == d->arg;
            if (!names) continue;
            if (!thor_bdsi5_slot_due(s, g, j) || !thor_bdsi5_slot_store(d, 0, &w2, &o, &v) || w2 != w || o != off || v != value) return 0;
            if (src && !g->src) return 0;
            g->down = j; g->word = 1;
            s->g4.pidx = 0; s->g4.hidx = 0;                       // an abandoned bring-up packet or hold read is never resumed
            if (!thor_bdsi5_slot_store(d, 1, &w2, &o, &v)) {g->word = 0; g->down = j + 1u;}
            return 1;
        }
        return 0;
    }
    if (src) return 0;
    if (step == THOR_BDSI_DCS_STEP) return g->down || g->word || g->started || s->g4.next ? 0 : thor_bdsi_admit(s, step, w, off, value, 6u);
    if (step == THOR_BDSI4_HOLD_STEP) return g->up == THOR_BDSI5_NUP && !g->down && !g->word && thor_bdsi_admit(s, step, w, off, value, 6u);
    if (b4) {
        const unsigned i = step - THOR_BDSI4_STEP;
        if (g->down || g->word || (i == THOR_BDSI4_I1_FIRST && g->up != THOR_BDSI5_NUP1) || (i == THOR_BDSI4_TE && g->up != THOR_BDSI5_NUP)) return 0;
        if (i == s->g4.next && !s->g4.pidx && i > THOR_BDSI4_I1_FIRST && g->up < THOR_BDSI5_NUP1) return 0;
        if (!thor_bdsi_admit(s, step, w, off, value, 6u)) return 0;
        g->started = 1;
        return 1;
    }
    if (step < THOR_BDSI_TEAR) return !g->started && !s->g4.next && thor_bdsi_admit(s, step, w, off, value, 6u);
    if (step < THOR_BDSI_NSTEP) return thor_bdsi5_closed(s, g) && thor_bdsi_addr_ok(w, off, value) && thor_bdsi5_b3_tear(&s->next, s->done, step, w, off, value);
    return 0;
}

// ---- native_thor_bdsi[] layout ([thor bdisp] B3 rows, BootLog.c). ----
#define THOR_BDSI_RB 3u                   // readbacks per E row
static const uint16_t thor_bdsi_rb[THOR_BDSI_NGRP][THOR_BDSI_RB][2] THOR_BDSI_CONST = {   // {window, offset} per group, read after it
    {{THOR_BDSI_W_CC, 0x038}, {THOR_BDSI_W_CC, 0x140}, {THOR_BDSI_W_CC, 0x144}},           // esc0 CBCR, esc0 CMD/CFG
    {{THOR_BDSI_W_DSI, 0x12c}, {THOR_BDSI_W_PHY, 0x024}, {THOR_BDSI_W_PHY, 0x140}},        // phyrst
    {{THOR_BDSI_W_PHY, 0x140}, {THOR_BDSI_W_PHY, 0x1ac}, {THOR_BDSI_W_PHY, 0x024}},        // refgen
    {{THOR_BDSI_W_PHY, 0x024}, {THOR_BDSI_W_PHY, 0x0a0}, {THOR_BDSI_W_PHY, 0x020}},        // phy
    {{THOR_BDSI_W_PHY, 0x214}, {THOR_BDSI_W_PHY, 0x398}, {THOR_BDSI_W_PHY, 0x408}},        // lanes
    {{THOR_BDSI_W_PHY, 0x5e0}, {THOR_BDSI_W_PHY, 0x5e4}, {THOR_BDSI_W_PHY, 0x010}},        // pll
    {{THOR_BDSI_W_PHY, 0x6b0}, {THOR_BDSI_W_PHY, 0x03c}, {THOR_BDSI_W_PHY, 0x6b4}},        // lock
    {{THOR_BDSI_W_PHY, 0x014}, {THOR_BDSI_W_PHY, 0x01c}, {THOR_BDSI_W_PHY, 0x6b0}},        // gclk
    {{THOR_BDSI_W_CC, 0x0a8}, {THOR_BDSI_W_CC, 0x0ac}, {THOR_BDSI_W_CC, 0x10c}},           // rcg: pclk0 CMD/CFG, byte0 CFG
    {{THOR_BDSI_W_CC, 0x028}, {THOR_BDSI_W_CC, 0x02c}, {THOR_BDSI_W_CC, 0x004}},           // link
    {{THOR_BDSI_W_DSI, 0x120}, {THOR_BDSI_W_DSI, 0x11c}, {THOR_BDSI_W_DSI, 0x118}},        // rst: CLK_STATUS, CLK_CTRL, RESET
    {{THOR_BDSI_W_DSI, 0x004}, {THOR_BDSI_W_DSI, 0x008}, {THOR_BDSI_W_DSI, 0x110}},        // ctrl
    {{THOR_BDSI_W_DSI, 0x0a8}, {THOR_BDSI_W_PHY, 0x148}, {THOR_BDSI_W_DSI, 0x120}},        // stop
    {{THOR_BDSI_W_DSI, 0x004}, {THOR_BDSI_W_DSI, 0x110}, {THOR_BDSI_W_DSI, 0x11c}},        // t-ctrl
    {{THOR_BDSI_W_CC, 0x0a8}, {THOR_BDSI_W_CC, 0x0ac}, {THOR_BDSI_W_CC, 0x10c}},           // t-park
    {{THOR_BDSI_W_CC, 0x004}, {THOR_BDSI_W_CC, 0x02c}, {THOR_BDSI_W_CC, 0x028}},           // t-link
    {{THOR_BDSI_W_PHY, 0x03c}, {THOR_BDSI_W_PHY, 0x014}, {THOR_BDSI_W_PHY, 0x024}},        // t-pll (CMN only: the PLL is going down)
    {{THOR_BDSI_W_PHY, 0x024}, {THOR_BDSI_W_PHY, 0x0a0}, {THOR_BDSI_W_PHY, 0x1ac}},        // t-phy
    {{THOR_BDSI_W_CC, 0x038}, {THOR_BDSI_W_CC, 0x0a8}, {THOR_BDSI_W_CC, 0x108}},           // t-esc0
};
#define THOR_BDSI_E_WORDS (2u + THOR_BDSI_RB)          // uptime us (0 not run), result, readbacks
#define THOR_BDSI_D_WORDS 9u                           // uptime us, result, poll us, INTR, ACK_ERR, TIMEOUT, DLN0_PHY_ERR, FIFO, RDBK0
enum {THOR_BDSI_DR_T, THOR_BDSI_DR_RES, THOR_BDSI_DR_US, THOR_BDSI_DR_INTR, THOR_BDSI_DR_ACK, THOR_BDSI_DR_TO, THOR_BDSI_DR_PHY,
      THOR_BDSI_DR_FIFO, THOR_BDSI_DR_RDBK};
#define THOR_BDSI_I_WORDS 4u                           // INTF_2 sample: uptime ms, frames a, frames b, us between
#define THOR_BDSI_T_WORDS 5u                           // touch sample: uptime ms, thor-btm state, frames, failed frames, timeouts
enum {
    TBD_STATE,       // 0 never ran; 1 started; 2 checks passed; 3 link up (bring-up done); 4 DCS done; 5 done; negative: stopped (S row)
    TBD_T_MS, TBD_FLAGS, TBD_REF, TBD_REF_LAST, TBD_NEXT, TBD_FAIL_STEP, TBD_GATES, TBD_PRE_HW, TBD_PRE_CTRL, TBD_PRE_INTR, TBD_PRE_PHY,
    TBD_PRE_CC, TBD_LOCK_US, TBD_STOP_US, TBD_DCS_N, TBD_TEAR_FAIL,
    TBD_E,                                                         // THOR_BDSI_NGRP x THOR_BDSI_E_WORDS
    TBD_D = TBD_E + THOR_BDSI_NGRP * THOR_BDSI_E_WORDS,            // THOR_BDSI_NPKT x THOR_BDSI_D_WORDS
    TBD_I = TBD_D + THOR_BDSI_NPKT * THOR_BDSI_D_WORDS,            // 2 x THOR_BDSI_I_WORDS (before, after)
    TBD_T = TBD_I + 2u * THOR_BDSI_I_WORDS,                        // 2 x THOR_BDSI_T_WORDS (before, after)
    TBD_MODE = TBD_T + 2u * THOR_BDSI_T_WORDS,                     // thor-bdisp (3 or 6)
    TB4_STATE,       // 0 not run; -1 0A before not asleep (B4c skipped); 1 started; 2 lit; 3 hold done; 4 torn down; -(100 + i) entry i failed;
                     // -2 INTF_1 precondition failed; -3 the hold stopped early (a real error, or the cap)
    TB4_FLAGS, TB4_NEXT, TB4_FAIL, TB4_TFAIL, TB4_HOLDS, TB4_LIT_US, TB4_LIT_MS, TB4_PRE_WHY,   // TB4_PRE_WHY: thor_bdsi4_pre_why bits
    TB4_R,                                                         // 2 x THOR_BDSI4_R_WORDS (after the bring-up, after the teardown)
    TB4_D = TB4_R + 2u * 11u,                                      // THOR_BDSI4_ND x THOR_BDSI_D_WORDS (thor_bdsi4_dslot)
    TB4_H = TB4_D + 11u * THOR_BDSI_D_WORDS,                       // 3 x THOR_BDSI4_H_WORDS
    TB4_T = TB4_H + 3u * 14u,                                      // 3 x THOR_BDSI_T_WORDS: touch at H0..H2 (ops touch stage 2..4)
    TBD_WORDS_USED = TB4_T + 3u * THOR_BDSI_T_WORDS
};
// B5 (mode 7) fields, after B4c's (TB4_* stay unused in mode 7 except the D slots of the B4c packets and the H samples).
#define THOR_BDSI5_NUNDO 16u
#define THOR_BDSI5_S_WORDS 7u
#define THOR_BDSI5_NRAW 65u      // T45: thor_bdsi5_check reads (thor_bdsi5_raw_map)
enum {
    TB5_STATE = TBD_WORDS_USED,   // 0 not run; 1 started; 2 precheck passed; 3 lit (TE on); 4 hold done; 5 torn down; -1 refused (TB5_WHY);
                                  // -2 the run stopped early (TB5_STEP), torn down; -3 teardown incomplete
    TB5_WHY, TB5_BWHY, TB5_STEP, TB5_LIT_US, TB5_PA_HI, TB5_PA_LO, TB5_SRC_RB, TB5_SAMPLES, TB5_BAD, TB5_CBAD, TB5_HOLDS, TB5_TERR,
    TB5_FLAGS,                    // 1 pass, 2 a store failed, 4 the 55 s cap, 8 SRC0 store issued
    TB5_FL_AFTER, TB5_SRC_AFTER,  // CTL_1 FLUSH and DMA0 SRC0 read after the undo (logged only: neither proves the fetch stopped)
    TB5_DETAIL,                   // 4 words: the failed precheck comparisons in check order (2 x 64 bits)
    TB5_UNDO = TB5_DETAIL + 4u,   // THOR_BDSI5_NUNDO bytes in 4 words: 0 not due, 1 ok, 2 failed
    TB5_S = TB5_UNDO + 4u,        // 3 x THOR_BDSI5_S_WORDS hold samples: FLUSH, INTR_STATUS, UBWC_ERROR, MISR_CTRL, MISR, INTF_1 STATUS, why
    TB5_RN = TB5_S + 3u * THOR_BDSI5_S_WORDS,   // T45: raw precheck reads recorded (0 not run, THOR_BDSI5_RAW_CLK clock-gated stop, else NRAW)
    TB5_RAW,                      // THOR_BDSI5_NRAW words: the raw value of every thor_bdsi5_check read, in read order (thor_bdsi5_raw_map)
    TB5_WORDS_USED = TB5_RAW + THOR_BDSI5_NRAW
};
#define THOR_BDSI4_R_WORDS 11u
#define THOR_BDSI4_H_WORDS 14u   // uptime us, f1 a, f1 b, f2 a, f2 b, us between, FIFO, ACK_ERR, TIMEOUT, DLN0_PHY_ERR, INTF_1 STATUS, stop reason
enum {TB4H_T, TB4H_F1A, TB4H_F1B, TB4H_F2A, TB4H_F2B, TB4H_US, TB4H_FIFO, TB4H_ACK, TB4H_TO, TB4H_PHY, TB4H_ST1, TB4H_WHY};
// TB4H_WHY: the real errors that stop the hold (bits): 1 ACK_ERR, 2 DLN0_PHY_ERR error bit, 4 INTF_2 > 10 % slower, 8 touch failed.
#define THOR_BDSI4_WHY_ACK 0x1u
#define THOR_BDSI4_WHY_PHY 0x2u
#define THOR_BDSI4_WHY_INTF2 0x4u
#define THOR_BDSI4_WHY_TOUCH 0x8u
// The touch sample slot of ops touch stage s: 0 before, 1 after (B3's T rows), 2..4 at hold samples H0..H2.
static inline unsigned thor_bdsi_touch_at(unsigned s) {return s < 2u ? TBD_T + THOR_BDSI_T_WORDS * s : TB4_T + THOR_BDSI_T_WORDS * (s - 2u);}
// Relight (thor-pwr >= 7): the bottom panel lit again after an undo by system sleep or a long dark time. Words past every other round's.
enum {
    TBR_ON = 960,   // 1: thor-pwr >= 7
    TBR_N,          // relights started this boot; nonzero: the registers are as an undo left them, not as the loader did
    TBR_WHY,        // why no relight comes any more: 1 another trigger, 2 B2 did not end clean, 4 no complete B6 run, 8 the undo had errors,
                    // 10 the precheck or B2's re-arm refused
    TBR_ASLEEP,     // 1 from SystemWillSleep to SystemHasPoweredOn
    TBR_WAKES, TBR_T_GO_MS,
    TBR_WORDS_USED
};
#define THOR_BDSI_WORDS 1024u   // >= TB5_WORDS_USED (T45: 512 -> 1024 for TB5_RAW; IOMallocZero'd, never static) (static_assert in ThorBdsi.cpp and the tests)
// TBD_FLAGS.
#define THOR_BDSI_F_MAPPED 0x001u
#define THOR_BDSI_F_GATES 0x002u          // ThorBdisp snapshot a: DSI0 and MDP clocks measured on, not assumed
#define THOR_BDSI_F_PRE 0x004u            // a precondition failed: stopped before any store
#define THOR_BDSI_F_LOCK 0x008u           // PLL locked
#define THOR_BDSI_F_UP 0x010u             // the whole bring-up went out (link in LP-11)
#define THOR_BDSI_F_DCS 0x020u            // every packet sent and done without error
#define THOR_BDSI_F_OFF 0x040u            // every due teardown store went out
#define THOR_BDSI_F_EARLY 0x080u          // a bring-up entry failed: teardown at once
#define THOR_BDSI_F_INTF2_STOP 0x100u     // INTF_2's frame counter stopped or slowed after B3 (top path disturbed)
#define THOR_BDSI_F_NOINTF 0x200u         // INTF_2 not readable (MDP clock gate off): not judged
// TB4_FLAGS.
#define THOR_BDSI4_F_UP 0x01u             // every B4 bring-up entry went out (timing engine on)
#define THOR_BDSI4_F_HOLD 0x02u           // all three hold samples taken with no real error
#define THOR_BDSI4_F_BAD 0x04u            // a hold sample found a real error (TB4H_WHY): teardown at once
#define THOR_BDSI4_F_OFF 0x08u            // every due B4 teardown entry went out
#define THOR_BDSI4_F_CAP 0x10u            // the 55 s lit cap stopped the hold
#define THOR_BDSI4_F_PRE 0x20u            // INTF_1 not as macOS hands it over (or MDP clock off): B4c not started (TB4_PRE_WHY says why)
// DSI FIFO_STATUS error bits, the overflow/underflow fields of dsi.xml :119-143 (bits 0 3 7 10 14 18 19 22 23 26 27 30 31). The EMPTY /
// FULL / watermark bits are state, not errors: B0 (lit) reads 0x00001010 here (btm4 dump :7, REG 0x08) and T37 0x11111010. TIMEOUT_STATUS
// is recorded, not judged: B0 (lit) reads 1 there (btm4 dump :18, REG 0xbc).
#define THOR_BDSI_FIFO_ERR_MASK 0xcccc4489u
// E row result: bit 0 every store of the group went out, bit 1 a poll timed out, bit 2 a store refused; bits 8.. polls' us of the last.
#define THOR_BDSI_R_OK 0x1u
#define THOR_BDSI_R_TMO 0x2u
#define THOR_BDSI_R_REF 0x4u
// D row result: bit 0 all stores went out, bit 1 DMA done, bit 2 read response valid (DI 0x21), bit 3 error (ACK_ERR or DLN0_PHY_ERR).
#define THOR_BDSI_DR_SENT 0x1u
#define THOR_BDSI_DR_DONE 0x2u
#define THOR_BDSI_DR_READ 0x4u
#define THOR_BDSI_DR_ERR 0x8u
#define THOR_BDSI_DR_STARTED 0x10u        // the packet's first store went out
static inline int thor_bdsi_pkt_ok_x(const volatile uint32_t *d, const struct thor_bdsi_pkt *pk) {
    const uint32_t r = d[THOR_BDSI_DR_RES];
    if (!d[THOR_BDSI_DR_T] || !(r & THOR_BDSI_DR_SENT) || !(r & THOR_BDSI_DR_DONE) || (r & THOR_BDSI_DR_ERR)) return 0;
    return !pk->read || (r & THOR_BDSI_DR_READ);
}
static inline int thor_bdsi_pkt_ok(const volatile uint32_t *d, unsigned p) {return thor_bdsi_pkt_ok_x(d, &thor_bdsi_pkts[p]);}
static inline uint32_t thor_bdsi_pm(const volatile uint32_t *k, unsigned p) {return (k[TBD_D + THOR_BDSI_D_WORDS * p + THOR_BDSI_DR_RDBK] >> 16) & 0xffu;}

// ---- The plan over callbacks (ThorBdsi.cpp: guarded stores, window reads, IOSleep/IODelay, INTF_2 and touch samples). ----
struct thor_bdsi_ops {
    int (*store)(void *ctx, unsigned step, unsigned w, uint32_t off, uint32_t value);
    uint32_t (*read)(void *ctx, unsigned w, uint32_t off);
    uint32_t (*now_us)(void *ctx);
    void (*sleep_us)(void *ctx, uint32_t us);
    void (*intf)(void *ctx, unsigned stage);    // INTF_2 frame counter twice, THOR_BDSI_INTF_MS apart: 0 before, 1 after
    void (*touch)(void *ctx, unsigned stage);   // native_thor_btm sample into k + thor_bdsi_touch_at(stage): 0 before, 1 after, 2..4 hold
};
#define THOR_BDSI_INTF_MS 200u
// Poll (w, off) until (v & mask) == want, at most tmo_us, in 10 us steps. Returns 1 when satisfied; *us the time taken, *last the value.
static inline int thor_bdsi_poll(const struct thor_bdsi_ops *o, void *ctx, unsigned w, uint32_t off, uint32_t mask, uint32_t want, uint32_t tmo_us,
                                 uint32_t step_us, uint32_t *us, uint32_t *last) {
    const uint32_t t0 = o->now_us(ctx);
    for (;;) {
        const uint32_t v = o->read(ctx, w, off), t = o->now_us(ctx) - t0;
        *last = v; *us = t;
        if ((v & mask) == want) return 1;
        if (t >= tmo_us) return 0;
        o->sleep_us(ctx, step_us);
    }
}
static inline void thor_bdsi_readback(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned g) {
    volatile uint32_t *e = k + TBD_E + THOR_BDSI_E_WORDS * g;
    for (unsigned r = 0; r < THOR_BDSI_RB; ++r) e[2u + r] = o->read(ctx, thor_bdsi_rb[g][r][0], thor_bdsi_rb[g][r][1]);
}
// Runs entries [from, to) (teardown: only those whose needs went out). Records E rows (time of the group's first entry, result,
// readbacks after its last). Returns the first failing entry or -1. went[]: stores that went out.
static inline int thor_bdsi_run_list(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned from, unsigned to, uint8_t *went, int tear) {
    int failed = -1;
    for (unsigned i = from; i < to; ++i) {
        const struct thor_bdsi_step *s = &thor_bdsi_seq[i];
        if (tear && (s->needs < 0 || !went[s->needs])) continue;
        volatile uint32_t *e = k + TBD_E + THOR_BDSI_E_WORDS * s->grp;
        if (!e[0]) {const uint32_t t = o->now_us(ctx); e[0] = t ? t : 1u; e[1] = THOR_BDSI_R_OK;}
        if (s->kind == THOR_BDSI_K_ST) {
            if (o->store(ctx, i, s->w, s->off, s->value)) went[i] = 1;
            else {e[1] = (e[1] & ~THOR_BDSI_R_OK) | THOR_BDSI_R_REF; if (failed < 0) failed = (int)i; if (!tear) break;}
            if (s->us) o->sleep_us(ctx, s->us);
        } else {
            uint32_t us = 0, last = 0;
            const int ok = thor_bdsi_poll(o, ctx, s->w, s->off, s->mask, s->value, s->us, 10u, &us, &last);
            e[1] = (e[1] & 0xffu) | (us > 0xffffffu ? 0xffffffu : us) << 8;
            if (i == THOR_BDSI_LOCK_POLL) k[TBD_LOCK_US] = us;
            if (i == THOR_BDSI_STOP_POLL || i == THOR_BDSI_STOP_POLL + 1u) k[TBD_STOP_US] = k[TBD_STOP_US] > us ? k[TBD_STOP_US] : us;
            if (!ok) {e[1] = (e[1] & ~THOR_BDSI_R_OK) | THOR_BDSI_R_TMO; if (failed < 0) failed = (int)i; if (!tear) break;}
        }
        if (i + 1u == to || thor_bdsi_seq[i + 1u].grp != s->grp) thor_bdsi_readback(o, ctx, k, s->grp);
    }
    if (failed >= 0 && !tear) thor_bdsi_readback(o, ctx, k, thor_bdsi_seq[failed].grp);
    return failed;
}
// One packet: its stores up to and including the trigger, the done poll (200 ms), the status reads, the clean-up stores. Returns 1 when
// the packet is ok (thor_bdsi_pkt_ok).
static inline int thor_bdsi_send_x(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *d, const struct thor_bdsi_pkt *pk, unsigned step) {
    const uint32_t t = o->now_us(ctx);
    d[THOR_BDSI_DR_T] = t ? t : 1u;
    uint32_t res = THOR_BDSI_DR_SENT;
    const unsigned n = thor_bdsi_pkt_stores_x(pk);
    for (unsigned i = 0; i < n; ++i) {
        uint32_t off = 0, v = 0;
        thor_bdsi_pkt_store_x(pk, i, &off, &v);
        if (!o->store(ctx, step, THOR_BDSI_W_DSI, off, v)) {res &= ~THOR_BDSI_DR_SENT; break;}
        if (i == 0u) res |= THOR_BDSI_DR_STARTED;
        if (off == THOR_BDSI_D_TRIG_DMA) {
            uint32_t us = 0, intr = 0;
            if (thor_bdsi_poll(o, ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_INTR, THOR_BDSI_INTR_DMA_DONE, THOR_BDSI_INTR_DMA_DONE, THOR_BDSI_DMA_MS * 1000u, 50u, &us, &intr))
                res |= THOR_BDSI_DR_DONE;
            d[THOR_BDSI_DR_US] = us; d[THOR_BDSI_DR_INTR] = intr;
            d[THOR_BDSI_DR_ACK] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_ACK_ERR);
            d[THOR_BDSI_DR_TO] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_TIMEOUT);
            d[THOR_BDSI_DR_PHY] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_PHY_ERR);
            d[THOR_BDSI_DR_FIFO] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_FIFO);
            if (pk->read) {
                d[THOR_BDSI_DR_RDBK] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_RDBK0);
                if ((d[THOR_BDSI_DR_RDBK] >> 24) == THOR_BDSI_DI_READ1) res |= THOR_BDSI_DR_READ;
            }
            if (d[THOR_BDSI_DR_ACK] || (d[THOR_BDSI_DR_PHY] & THOR_BDSI_PHY_ERR_MASK)) res |= THOR_BDSI_DR_ERR;
        }
    }
    d[THOR_BDSI_DR_RES] = res;
    const int ok = thor_bdsi_pkt_ok_x(d, pk);
    if (ok && pk->after_us) o->sleep_us(ctx, pk->after_us);
    return ok;
}
static inline int thor_bdsi_send(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned p) {
    return thor_bdsi_send_x(o, ctx, k + TBD_D + THOR_BDSI_D_WORDS * p, &thor_bdsi_pkts[p], THOR_BDSI_DCS_STEP);
}

// ---- B4c run (called by thor_bdsi_plan in mode 6 after B3 packets 0..1). ----
#define THOR_BDSI4_LIT_CAP_US 55000000u   // Q6-5: at most 60 s lit; 29 -> 28 is held under 55 s
#define THOR_BDSI4_HOLD_US 30000000u      // timing engine on -> teardown
#define THOR_BDSI4_SAMPLE_MS 200u         // frame counters read twice this far apart
static const uint32_t thor_bdsi4_sample_at_us[3] THOR_BDSI_CONST = {1000000u, 10000000u, 29000000u};
#define THOR_BDSI4_HZ_LO 55000u           // INTF_1 frames/s x 1000: 87.34 MHz / (1148 x 1268) = 60.0 Hz
#define THOR_BDSI4_HZ_HI 65000u
#define THOR_BDSI4_PM_LIT 0x9cu           // 0A with display on: 0x98 (T37 after 11) | display-on bit 2
static const uint16_t thor_bdsi4_rb[THOR_BDSI4_R_WORDS - 1u][2] THOR_BDSI_CONST = {
    {THOR_BDSI_W_I1, THOR_BDSI_I_TE}, {THOR_BDSI_W_I1, THOR_BDSI_I_STATUS}, {THOR_BDSI_W_I1, THOR_BDSI_I_CONFIG}, {THOR_BDSI_W_I1, THOR_BDSI_I_UNDERFLOW},
    {THOR_BDSI_W_I1, THOR_BDSI_I_CONFIG2}, {THOR_BDSI_W_I1, THOR_BDSI_I_FRAMES}, {THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL}, {THOR_BDSI_W_DSI, 0x010},
    {THOR_BDSI_W_DSI, 0x02c}, {THOR_BDSI_W_DSI, THOR_BDSI_D_STATUS0}};
static inline void thor_bdsi4_readback(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned r) {
    volatile uint32_t *e = k + TB4_R + THOR_BDSI4_R_WORDS * r;
    const uint32_t t = o->now_us(ctx);
    e[0] = t ? t : 1u;
    for (unsigned i = 0; i + 1u < THOR_BDSI4_R_WORDS; ++i) e[1u + i] = o->read(ctx, thor_bdsi4_rb[i][0], thor_bdsi4_rb[i][1]);
}
static inline uint32_t thor_bdsi_rate(uint32_t a, uint32_t b, uint32_t us) {return us ? (uint32_t)((uint64_t)(b - a) * 1000000000ull / us) : 0u;}
static inline uint32_t thor_bdsi_i0_rate(const volatile uint32_t *k) {const volatile uint32_t *i = k + TBD_I; return thor_bdsi_rate(i[1], i[2], i[3]);}
// The bottom touch at hold sample h against the one before B3: judged only when it ran its frame loop before (else B3's touch field
// says 2, not running); a failure is leaving the loop, frames not advancing, or a new failed frame.
#define THOR_BDSI_BTM_LOOP 4u
static inline int thor_bdsi4_touch_bad(const volatile uint32_t *k, unsigned h) {
    const volatile uint32_t *t0 = k + thor_bdsi_touch_at(0), *t = k + thor_bdsi_touch_at(2u + h);
    if (t0[1] != THOR_BDSI_BTM_LOOP) return 0;
    return t[1] != THOR_BDSI_BTM_LOOP || t[2] == t0[2] || t[3] != t0[3];
}
// The real errors at hold sample h (TB4H_WHY bits): ACK_ERR or a DLN0_PHY_ERR error bit (HOST :1620-1624) in the sample's status
// reads or its 0A read, INTF_2 under 90 % of its rate before B3 (when it was read), the bottom touch failing. 0A, INTF_1's rate and
// FIFO_STATUS are recorded for the verdict, never a reason to stop.
static inline uint32_t thor_bdsi4_sample_why(const volatile uint32_t *k, unsigned h) {
    const volatile uint32_t *x = k + TB4_H + THOR_BDSI4_H_WORDS * h, *d = k + TB4_D + THOR_BDSI_D_WORDS * (4u + h);
    uint32_t why = 0;
    if (x[TB4H_ACK] || d[THOR_BDSI_DR_ACK]) why |= THOR_BDSI4_WHY_ACK;
    if ((x[TB4H_PHY] | d[THOR_BDSI_DR_PHY]) & THOR_BDSI_PHY_ERR_MASK) why |= THOR_BDSI4_WHY_PHY;
    const uint32_t r0 = thor_bdsi_i0_rate(k), r2 = thor_bdsi_rate(x[TB4H_F2A], x[TB4H_F2B], x[TB4H_US]);
    if (k[TBD_I + 3u] && (r2 == 0u || (uint64_t)r2 * 10u < (uint64_t)r0 * 9u)) why |= THOR_BDSI4_WHY_INTF2;
    if (thor_bdsi4_touch_bad(k, h)) why |= THOR_BDSI4_WHY_TOUCH;
    return why;
}
// One hold sample: frame counters, DSI status, 0A through a video-mode read, touch. Returns 1 when no real error was seen.
static inline int thor_bdsi4_sample(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned h) {
    volatile uint32_t *x = k + TB4_H + THOR_BDSI4_H_WORDS * h;
    const uint32_t t = o->now_us(ctx);
    x[TB4H_T] = t ? t : 1u;
    x[TB4H_F1A] = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_FRAMES);
    x[TB4H_F2A] = o->read(ctx, THOR_BDSI_W_INTF2, THOR_BDSI_INTF2_FRAMES);
    const uint32_t t0 = o->now_us(ctx);
    o->sleep_us(ctx, THOR_BDSI4_SAMPLE_MS * 1000u);
    x[TB4H_F1B] = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_FRAMES);
    x[TB4H_F2B] = o->read(ctx, THOR_BDSI_W_INTF2, THOR_BDSI_INTF2_FRAMES);
    x[TB4H_US] = o->now_us(ctx) - t0;
    x[TB4H_FIFO] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_FIFO);
    x[TB4H_ACK] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_ACK_ERR);
    x[TB4H_TO] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_TIMEOUT);
    x[TB4H_PHY] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_PHY_ERR);
    x[TB4H_ST1] = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_STATUS);
    // 0A: CTRL | CMD_MODE_EN, the read packet (DMA held to the blanking: TRIG_CTRL BLOCK_DMA_WITHIN_FRAME, B3 entry 129), CTRL back.
    volatile uint32_t *d = k + TB4_D + THOR_BDSI_D_WORDS * (4u + h);
    if (o->store(ctx, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, THOR_BDSI4_CTRL_VIDCMD))
        thor_bdsi_send_x(o, ctx, d, &thor_bdsi4_pkts[THOR_BDSI4_PKT_RD], THOR_BDSI4_HOLD_STEP);
    o->store(ctx, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, THOR_BDSI4_CTRL_VID);
    o->touch(ctx, 2u + h);
    x[TB4H_WHY] = thor_bdsi4_sample_why(k, h);
    return x[TB4H_WHY] == 0u;
}

// INTF_1 as macOS hands it over (T34 bdisp-diff-vs-B0.txt :509-552, both snapshots): timing engine off and not running, TPG off,
// CONFIG 0x00800000, CONFIG2 0x110, PANEL_FORMAT 0x2100, so the teardown restores exactly what was there; and the MDP clock measured on
// (the INTF_2 sample before B3 was taken, ThorBdsi.cpp opIntf) and on now. Returns one bit per failed condition (0 = all hold; logged
// as why= in the B4c S row); nonzero: B4c stores nothing on INTF_1. Every condition is evaluated, so why= names all that failed (the
// INTF_1 reads are made only with the MDP clock on: bits 0x04.. stay clear when bit 0x02 is set). 0x08c (volatile: T40 read 0x10 and
// 0x00) and 0x0b8 / 0x094 (B0-copied unknowns) are not checked and not written.
#define THOR_BDSI4_PRE_INTF2 0x001u       // no INTF_2 sample before B3 (MDP clock gate not measured on)
#define THOR_BDSI4_PRE_MDPCLK 0x002u      // dispcc MDP CBCR off now
#define THOR_BDSI4_PRE_TE 0x004u          // TIMING_ENGINE_EN != 0
#define THOR_BDSI4_PRE_RUN 0x008u         // STATUS bit 0 set (timing engine running)
#define THOR_BDSI4_PRE_TPG 0x010u         // TPG_ENABLE != 0
#define THOR_BDSI4_PRE_CFG2 0x020u        // CONFIG2 != 0x110
#define THOR_BDSI4_PRE_CFG 0x040u         // CONFIG != 0x00800000
#define THOR_BDSI4_PRE_FMT 0x080u         // PANEL_FORMAT != 0x2100
static inline uint32_t thor_bdsi4_pre_why(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k) {
    uint32_t why = 0;
    if (!k[TBD_I + 3u]) why |= THOR_BDSI4_PRE_INTF2;
    if (o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_MDP_CBCR) & THOR_BDSI_CBCR_OFF) return why | THOR_BDSI4_PRE_MDPCLK;
    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_TE) != 0u) why |= THOR_BDSI4_PRE_TE;
    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_STATUS) & 1u) why |= THOR_BDSI4_PRE_RUN;
    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_TPG_EN) != 0u) why |= THOR_BDSI4_PRE_TPG;
    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_CONFIG2) != 0x110u) why |= THOR_BDSI4_PRE_CFG2;
    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_CONFIG) != 0x00800000u) why |= THOR_BDSI4_PRE_CFG;
    if (o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_PANEL_FORMAT) != 0x2100u) why |= THOR_BDSI4_PRE_FMT;
    return why;
}
static inline int thor_bdsi4_entry(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned i, int *started) {
    const struct thor_bdsi_step *s = &thor_bdsi4_seq[i];
    if (s->kind == THOR_BDSI_K_PKT) {
        volatile uint32_t *d = k + TB4_D + THOR_BDSI_D_WORDS * thor_bdsi4_dslot(s->value);
        const int ok = thor_bdsi_send_x(o, ctx, d, &thor_bdsi4_pkts[s->value], THOR_BDSI4_STEP + i);
        *started = (d[THOR_BDSI_DR_RES] & THOR_BDSI_DR_STARTED) != 0;
        return ok;
    }
    *started = o->store(ctx, THOR_BDSI4_STEP + i, s->w, s->off, s->value);
    if (*started && s->us) o->sleep_us(ctx, s->us);
    return *started;
}
// pre: thor_bdsi4_pre_why == 0. Bring-up 0..34 (stop at the first failure), the hold with three samples (stop at the first real error or the
// lit cap), then every due teardown entry (failures recorded, the rest still runs).
static inline void thor_bdsi4_run(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, int pre) {
    uint8_t went[THOR_BDSI4_N] = {0};
    int failed = -1;
    uint32_t lit0 = 0;
    k[TB4_STATE] = 1;
    if (!pre) {k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_PRE; failed = 0;}
    for (unsigned i = 0; failed < 0 && i < THOR_BDSI4_NUP; ++i) {
        int st = 0;
        const int ok = thor_bdsi4_entry(o, ctx, k, i, &st);
        went[i] = (uint8_t)st;
        if (i == THOR_BDSI4_PKT29 && st) lit0 = k[TB4_D];
        if (!ok) failed = (int)i;
    }
    if (failed < 0) {
        k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_UP;
        k[TB4_STATE] = 2;
        thor_bdsi4_readback(o, ctx, k, 0);
        const uint32_t on = o->now_us(ctx);
        unsigned h = 0;
        for (; h < 3u; ++h) {
            const uint32_t el = o->now_us(ctx) - on;
            if (el < thor_bdsi4_sample_at_us[h]) o->sleep_us(ctx, thor_bdsi4_sample_at_us[h] - el);
            if (o->now_us(ctx) - lit0 > THOR_BDSI4_LIT_CAP_US) {k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_CAP; break;}
            k[TB4_HOLDS] = h + 1u;
            if (!thor_bdsi4_sample(o, ctx, k, h)) {k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_BAD; break;}
        }
        if (h == 3u) {
            k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_HOLD;
            const uint32_t el = o->now_us(ctx) - on;
            if (el < THOR_BDSI4_HOLD_US) o->sleep_us(ctx, THOR_BDSI4_HOLD_US - el);
            k[TB4_STATE] = 3;
        }
    } else k[TB4_FAIL] = (uint32_t)failed;
    // Teardown.
    int tf = -1;
    for (unsigned i = THOR_BDSI4_NUP; i < THOR_BDSI4_N; ++i) {
        const int n = thor_bdsi4_seq[i].needs;
        if (n != -2 && (n < 0 || !went[n])) continue;
        int st = 0;
        const int ok = thor_bdsi4_entry(o, ctx, k, i, &st);
        went[i] = (uint8_t)st;
        // The 10 and the read after it judge the panel, not the teardown: only refused stores count as teardown failures here.
        if (!st || (!ok && thor_bdsi4_seq[i].kind != THOR_BDSI_K_PKT)) {if (tf < 0) tf = (int)i;}
    }
    if (lit0 && k[TB4_D + THOR_BDSI_D_WORDS]) k[TB4_LIT_US] = k[TB4_D + THOR_BDSI_D_WORDS] - lit0;
    k[TB4_LIT_MS] = k[TB4_LIT_US] / 1000u;
    k[TB4_TFAIL] = tf < 0 ? 0u : (uint32_t)tf + 1u;
    if (tf < 0) k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_OFF;
    if (pre) thor_bdsi4_readback(o, ctx, k, 1);
    if (failed >= 0) k[TB4_STATE] = pre ? (uint32_t)(-100 - failed) : (uint32_t)-2;
    else if (k[TB4_STATE] == 3u) k[TB4_STATE] = 4;
    else k[TB4_STATE] = (uint32_t)-3;    // the hold stopped early (a real error or the cap)
}
// Preconditions from the state macOS hands over (T34): DSI0 a 6G v2.7 controller, off, INTR_CTRL as inherited; PHY0 and its PLL off;
// pclk0/byte0 RCGs off at XO; mdss_ahb on. Anything else: nothing is stored.
static inline int thor_bdsi_pre_ok(uint32_t hw, uint32_t ctrl, uint32_t intr, uint32_t phy_ctrl0, uint32_t pll_cntrl, uint32_t pclk_cfg,
                                   uint32_t byte_cfg, uint32_t ahb_cbcr) {
    return hw == THOR_BDSI_HW_6G_V2_7 && ctrl == 0u && intr == THOR_BDSI_INTR_INHERITED && phy_ctrl0 == 0u && (pll_cntrl & 1u) == 0u &&
           pclk_cfg == 0u && byte_cfg == 0u && !(ahb_cbcr & THOR_BDSI_CBCR_OFF);
}
// The whole round (modes 3 and 6; B5 = mode 7 is thor_bdsi5_begin / thor_bdsi5_plan). Returns k[TBD_STATE].
static inline int thor_bdsi_plan(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k) {
    if (k[TBD_MODE] != 3u && k[TBD_MODE] != 6u) return -20;   // no read, no store, the record untouched
    const int mode6 = k[TBD_MODE] == 6u;
    o->touch(ctx, 0);
    o->intf(ctx, 0);
    k[TBD_PRE_HW] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_HW);
    k[TBD_PRE_CTRL] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL);
    k[TBD_PRE_INTR] = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_INTR);
    k[TBD_PRE_PHY] = o->read(ctx, THOR_BDSI_W_PHY, THOR_BDSI_P_CTRL0) | (o->read(ctx, THOR_BDSI_W_PHY, THOR_BDSI_P_PLL_CNTRL) & 1u) << 8;
    const uint32_t pc = o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_PCLK0_CFG), bc = o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_BYTE0_CFG),
                   ahb = o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_AHB_CBCR);
    k[TBD_PRE_CC] = (pc & 0xfffu) | (bc & 0xfffu) << 12 | (ahb >> 31) << 24;
    if (!thor_bdsi_pre_ok(k[TBD_PRE_HW], k[TBD_PRE_CTRL], k[TBD_PRE_INTR], k[TBD_PRE_PHY] & 0xffu, k[TBD_PRE_PHY] >> 8, pc, bc, ahb)) {
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_PRE;
        k[TBD_STATE] = (uint32_t)-20;
        return -20;
    }
    k[TBD_STATE] = 2;
    uint8_t went[THOR_BDSI_NSTEP] = {0};
    const int failed = thor_bdsi_run_list(o, ctx, k, 0, THOR_BDSI_TEAR, went, 0);
    if (went[THOR_BDSI_LOCK_POLL - 1u] && k[TBD_E + THOR_BDSI_E_WORDS * THOR_BDSI_G_LOCK + 1u] & THOR_BDSI_R_OK) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_LOCK;
    int dcs = 0;
    if (failed < 0) {
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_UP;
        k[TBD_STATE] = 3;
        dcs = 1;
        unsigned p = 0;
        const unsigned npkt = mode6 ? THOR_BDSI_PKT_B4B : THOR_BDSI_NPKT;
        for (; p < npkt; ++p) if (!thor_bdsi_send(o, ctx, k, p)) {dcs = 0; break;}
        k[TBD_DCS_N] = p;
        if (dcs) {k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_DCS; k[TBD_STATE] = 4;}
        // B4c: only from the state B3 proved (the panel answered 0A asleep and display off after B2's reset); else only its always-due
        // 10 + read go out.
        if (mode6 && dcs) {
            const uint32_t a = thor_bdsi_pm(k, THOR_BDSI_PKT_BEFORE);
            const int pm = !(a & THOR_BDSI_PM_SLEEP_OUT) && !(a & THOR_BDSI_PM_DISPLAY_ON);
            if (pm) k[TB4_PRE_WHY] = thor_bdsi4_pre_why(o, ctx, k);
            thor_bdsi4_run(o, ctx, k, pm && k[TB4_PRE_WHY] == 0u);
            if (!pm) k[TB4_STATE] = (uint32_t)-1;
        }
    } else {
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_EARLY;
        k[TBD_FAIL_STEP] = (uint32_t)failed;
    }
    // Teardown: every entry whose bring-up store went out, in list order; failures are recorded and the rest still runs.
    uint32_t refBefore = k[TBD_REF];
    const int tf = thor_bdsi_run_list(o, ctx, k, THOR_BDSI_TEAR, THOR_BDSI_NSTEP, went, 1);
    k[TBD_TEAR_FAIL] = tf < 0 ? 0u : (uint32_t)tf;
    if (k[TBD_REF] == refBefore && !(tf >= 0 && thor_bdsi_seq[tf].kind == THOR_BDSI_K_ST)) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_OFF;
    o->intf(ctx, 1);
    o->touch(ctx, 1);
    const volatile uint32_t *i0 = k + TBD_I, *i1 = i0 + THOR_BDSI_I_WORDS;
    if (!i0[3] || !i1[3]) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_NOINTF;
    else {
        // Frames per second x 1000 before and after; after must be > 0 and >= 90 % of before.
        const uint64_t r0 = (uint64_t)(i0[2] - i0[1]) * 1000000000ull / i0[3], r1 = (uint64_t)(i1[2] - i1[1]) * 1000000000ull / i1[3];
        if (r1 == 0 || r1 * 10u < r0 * 9u) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_INTF2_STOP;
    }
    k[TBD_STATE] = failed >= 0 ? (uint32_t)(-30 - failed) : dcs ? 5u : (uint32_t)(-200 - (int)k[TBD_DCS_N]);
    return (int)k[TBD_STATE];
}

// ---- Round B5 (thor-bdisp=7). Before any device store and before B2 powers the panel (ThorBdisp.cpp calls ThorBdsi.cpp
// thor_bdsi5_pre first): ThorBmem validates DarwinBoot's record (thor_bmem_validate), maps it cacheable through thor_bmem_map_ok, writes
// the card, cleans it to PoC, unmaps that view, verifies the samples through an uncached view and seals the buffer (thor_bmem_b5_run);
// then thor_bdsi5_check reads (never writes) the clocks, INTF_2's rate, the touch loop, DSI0/PHY0 off, INTF_1 / CTL_1 / LM_2 / DMA0 /
// PINGPONG_2 idle as T34. Any failure: why bits, no store anywhere, no panel power. Then B2, and in its hold thor_bdsi5_plan: B3's
// bring-up, packets 0..1, 0A asleep, B4c's panel wake / 51 / 29 in video mode, the DPU pipe (SRC0 = the sealed buffer) before INTF_1's
// setup, CTL top / INTF_ACTIVE / MUX / PROG_FETCH / flush, INTF_1's timing engine last; the 30 s hold (55 s cap) with three samples;
// the undo (thor_bdsi5_down, every due slot attempted even after a failure); B3's teardown. SRC0 is never written again after its
// undo store, and the buffer stays sealed (mapped, never written, never released) until reboot whatever happened: FLUSH and TE off do
// not prove the fetch stopped. ----
// TB5_WHY bits (precheck, in check order; the low 8 bits as B4c's THOR_BDSI4_PRE_*): 1 INTF_2 rate 0 / unsampled, 2 MDP clock off, 4 TE,
// 8 running, 10 TPG, 20 CONFIG2, 40 CONFIG, 80 PANEL_FORMAT; 100 CTL_1, 200 LM_2, 400 DMA0, 800 INTF_1 MUX / PROG_FETCH not as T34,
// 8000 PINGPONG_2 dither on, 10000 B3 (DSI0/PHY0/dispcc not off, AHB off), 20000 touch not in its loop, 40000 another INTF_1 register,
// 80000 0A not asleep after packet 1 (late: the link goes down, nothing on the pipe), 100000 buffer refused (TB5_BWHY: ThorBmem.h bits),
// 200000 not run in mode 7 / record busy, 400000 window map failed, 800000 snapshot-a gates not measured on, 1000000 dry run
// (thor-b5-dry, T45: the buffer and the precheck ran and were logged, then refused whatever they found; never B2, never a store).
#define THOR_BDSI5_WHY_DRY 0x1000000u
#define THOR_BDSI5_WHY_BUF 0x100000u
#define THOR_BDSI5_WHY_MODE 0x200000u
#define THOR_BDSI5_WHY_MAP 0x400000u
#define THOR_BDSI5_WHY_GATES 0x800000u
#define THOR_BDSI5_WHY_PM 0x80000u
static const uint16_t thor_bdsi5_ctl_zero[10] THOR_BDSI_CONST = {0x018, 0x110, 0x048, 0x078, 0x0a8, 0x0c0, 0x0e4, 0x0e8, 0x0ec, 0x0f0};
// DMA0 offsets read for 0 (not written): SRC_XY, OUT_XY, the PE LR/TB words, MULTIRECT_OPMODE. T34 covers 0x008/0x010 only (= 0); the
// others, and PINGPONG_2 +0xe0, are outside T34's spans: synthetic expectations until a device read confirms them. T45's raw rows read
// all of them 0 at idle (r 55-63 DMA0, r 64 PINGPONG_2 +0xe0), matching.
static const uint16_t thor_bdsi5_dma_zero[9] THOR_BDSI_CONST = {0x008, 0x010, 0x100, 0x104, 0x110, 0x114, 0x120, 0x124, 0x170};
// T45 raw values. thor_bdsi5_check records the value of every read it makes, in read order, at k[TB5_RAW + r] (k[TB5_RN] = count); the
// fixed index map below is that order (ThorBdsiTests.cpp b5 raw: the model's read trace equals it). No read is added, moved or dropped:
// the reads are the comparisons' own. Window letters in rows: A dispcc, S DSI0, P PHY0, I INTF_1, D DMA0, C CTL_1, L LM_2, Q PINGPONG_2.
//   r  0 A 0a4 AHB_CBCR    1 A 00c MDP_CBCR    (gated: the check stops here, k[TB5_RN] = THOR_BDSI5_RAW_CLK)
//   r  2 S 000 HW          3 S 004 CTRL        4 S 110 INTR        5 P 024 CTRL0       6 P 03c PLL_CNTRL   7 A 0ac PCLK0_CFG
//   r  8 A 10c BYTE0_CFG   9 I 000 TE         10 I 26c STATUS     11 I 100 TPG_EN     12 I 060 CONFIG2    13 I 004 CONFIG
//   r 14 I 090 PANEL_FMT  15..23 I thor_bdsi_i1_regs order minus 000/004/060/090: 008 00c 014 03c 01c 024 048 0a8 064
//   r 24..44 thor_bdsi5_regs order minus R_CLEAR / R_IFLUSH / R_FLUSH (compared with the off word): D 014 024 000 00c 108 118 128 030 034
//            038 134, L 004 024 020 000, C 0fc 008 014 0f4, I 25c 170
//   r 45..54 C thor_bdsi5_ctl_zero: 018 110 048 078 0a8 0c0 0e4 0e8 0ec 0f0      r 55..63 D thor_bdsi5_dma_zero: 008 010 100 104 110 114
//            120 124 170      r 64 Q 0e0 (DITHER)
// TB5_DETAIL bit b of a read is b = r for r < 2, b = r + 2 for r >= 2 (bits 2 INTF_2 rate and 3 touch read no register): T44's bit 36 =
// r 34 = DMA0 +0x134 CDP_CNTL.
#define THOR_BDSI5_RAW_CLK 2u
static const uint16_t thor_bdsi5_raw_map[THOR_BDSI5_NRAW][2] THOR_BDSI_CONST = {
    {THOR_BDSI_W_CC, 0x0a4}, {THOR_BDSI_W_CC, 0x00c}, {THOR_BDSI_W_DSI, 0x000}, {THOR_BDSI_W_DSI, 0x004}, {THOR_BDSI_W_DSI, 0x110},
    {THOR_BDSI_W_PHY, 0x024}, {THOR_BDSI_W_PHY, 0x03c}, {THOR_BDSI_W_CC, 0x0ac}, {THOR_BDSI_W_CC, 0x10c},
    {THOR_BDSI_W_I1, 0x000}, {THOR_BDSI_W_I1, 0x26c}, {THOR_BDSI_W_I1, 0x100}, {THOR_BDSI_W_I1, 0x060}, {THOR_BDSI_W_I1, 0x004},
    {THOR_BDSI_W_I1, 0x090}, {THOR_BDSI_W_I1, 0x008}, {THOR_BDSI_W_I1, 0x00c}, {THOR_BDSI_W_I1, 0x014}, {THOR_BDSI_W_I1, 0x03c},
    {THOR_BDSI_W_I1, 0x01c}, {THOR_BDSI_W_I1, 0x024}, {THOR_BDSI_W_I1, 0x048}, {THOR_BDSI_W_I1, 0x0a8}, {THOR_BDSI_W_I1, 0x064},
    {THOR_BDSI_W_DMA0, 0x014}, {THOR_BDSI_W_DMA0, 0x024}, {THOR_BDSI_W_DMA0, 0x000}, {THOR_BDSI_W_DMA0, 0x00c}, {THOR_BDSI_W_DMA0, 0x108},
    {THOR_BDSI_W_DMA0, 0x118}, {THOR_BDSI_W_DMA0, 0x128}, {THOR_BDSI_W_DMA0, 0x030}, {THOR_BDSI_W_DMA0, 0x034}, {THOR_BDSI_W_DMA0, 0x038},
    {THOR_BDSI_W_DMA0, 0x134}, {THOR_BDSI_W_LM2, 0x004}, {THOR_BDSI_W_LM2, 0x024}, {THOR_BDSI_W_LM2, 0x020}, {THOR_BDSI_W_LM2, 0x000},
    {THOR_BDSI_W_CTL1, 0x0fc}, {THOR_BDSI_W_CTL1, 0x008}, {THOR_BDSI_W_CTL1, 0x014}, {THOR_BDSI_W_CTL1, 0x0f4}, {THOR_BDSI_W_I1, 0x25c},
    {THOR_BDSI_W_I1, 0x170}, {THOR_BDSI_W_CTL1, 0x018}, {THOR_BDSI_W_CTL1, 0x110}, {THOR_BDSI_W_CTL1, 0x048}, {THOR_BDSI_W_CTL1, 0x078},
    {THOR_BDSI_W_CTL1, 0x0a8}, {THOR_BDSI_W_CTL1, 0x0c0}, {THOR_BDSI_W_CTL1, 0x0e4}, {THOR_BDSI_W_CTL1, 0x0e8}, {THOR_BDSI_W_CTL1, 0x0ec},
    {THOR_BDSI_W_CTL1, 0x0f0}, {THOR_BDSI_W_DMA0, 0x008}, {THOR_BDSI_W_DMA0, 0x010}, {THOR_BDSI_W_DMA0, 0x100}, {THOR_BDSI_W_DMA0, 0x104},
    {THOR_BDSI_W_DMA0, 0x110}, {THOR_BDSI_W_DMA0, 0x114}, {THOR_BDSI_W_DMA0, 0x120}, {THOR_BDSI_W_DMA0, 0x124}, {THOR_BDSI_W_DMA0, 0x170},
    {THOR_BDSI_W_PP2, 0x0e0},
};
static inline unsigned thor_bdsi5_raw_bit(unsigned r) {return r < 2u ? r : r + 2u;}   // the TB5_DETAIL bit of raw index r
static const char thor_bdsi5_raw_letter[THOR_BDSI_NWIN + 1u] THOR_BDSI_CONST = "ASPIDCLNQT";   // per window, in enum order
static inline char thor_bdsi5_raw_win(unsigned r) {   // the row letter of raw index r ('?' out of range)
    return r < THOR_BDSI5_NRAW && thor_bdsi5_raw_map[r][0] < THOR_BDSI_NWIN ? thor_bdsi5_raw_letter[thor_bdsi5_raw_map[r][0]] : '?';
}
// The precheck's one read: the device read, its raw value appended to the record (a record word, never a device store).
static inline uint32_t thor_bdsi5_rr(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, unsigned w, uint32_t off) {
    const uint32_t v = o->read(ctx, w, off);
    const uint32_t n = k[TB5_RN];
    if (n < THOR_BDSI5_NRAW) {k[TB5_RAW + n] = v; k[TB5_RN] = n + 1u;}
    return v;
}
static inline void thor_bdsi5_bit(volatile uint32_t *k, unsigned *bit, int good, uint32_t group) {
    if (!good) {k[TB5_DETAIL + *bit / 32u] = k[TB5_DETAIL + *bit / 32u] | 1u << (*bit % 32u); k[TB5_WHY] = k[TB5_WHY] | group;}
    ++*bit;
}
// What an undo leaves behind (Db dumps of 190 rounds, all other words are the loader's): DSI0 interrupt status bits, and CTL_1's own flush
// pair still pending because INTF_1 no longer runs. Read as the idle word on a relight only, and only these exact words.
static inline uint32_t thor_bdsi5_left(const volatile uint32_t *k, unsigned w, uint32_t off, uint32_t v) {
    if (!k[TBR_N]) return v;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_INTR) return v & 0xaaaaaaaau;
    if (w == THOR_BDSI_W_CTL1 && ((off == 0x018u && v == 0x80020900u) || (off == 0x110u && v == 0x2u))) return 0u;
    return v;
}
// Read only. Returns k[TB5_WHY] (0: every condition holds).
static inline uint32_t thor_bdsi5_check(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k) {
    const unsigned A = THOR_BDSI_W_CC, S = THOR_BDSI_W_DSI, P = THOR_BDSI_W_PHY, I = THOR_BDSI_W_I1, C = THOR_BDSI_W_CTL1, D = THOR_BDSI_W_DMA0;
    unsigned bit = 0;
    k[TB5_RN] = 0;
    thor_bdsi5_bit(k, &bit, !(thor_bdsi5_rr(o, ctx, k, A, THOR_BDSI_CC_AHB_CBCR) & THOR_BDSI_CBCR_OFF), 0x10000u);
    thor_bdsi5_bit(k, &bit, !(thor_bdsi5_rr(o, ctx, k, A, THOR_BDSI_CC_MDP_CBCR) & THOR_BDSI_CBCR_OFF), THOR_BDSI4_PRE_MDPCLK);
    if (k[TB5_WHY]) return k[TB5_WHY];   // never read a clock-gated block
    o->intf(ctx, 0); o->touch(ctx, 0);
    thor_bdsi5_bit(k, &bit, k[TBD_I + 3u] && thor_bdsi_i0_rate(k) != 0u, THOR_BDSI4_PRE_INTF2);
    thor_bdsi5_bit(k, &bit, k[TBD_T + 1u] == THOR_BDSI_BTM_LOOP, 0x20000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, S, THOR_BDSI_D_HW) == THOR_BDSI_HW_6G_V2_7, 0x10000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, S, THOR_BDSI_D_CTRL) == 0u, 0x10000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_left(k, S, THOR_BDSI_D_INTR, thor_bdsi5_rr(o, ctx, k, S, THOR_BDSI_D_INTR)) == THOR_BDSI_INTR_INHERITED, 0x10000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, P, THOR_BDSI_P_CTRL0) == 0u, 0x10000u);
    thor_bdsi5_bit(k, &bit, !(thor_bdsi5_rr(o, ctx, k, P, THOR_BDSI_P_PLL_CNTRL) & 1u), 0x10000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, A, THOR_BDSI_CC_PCLK0_CFG) == 0u, 0x10000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, A, THOR_BDSI_CC_BYTE0_CFG) == 0u, 0x10000u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, I, THOR_BDSI_I_TE) == 0u, THOR_BDSI4_PRE_TE);
    thor_bdsi5_bit(k, &bit, !(thor_bdsi5_rr(o, ctx, k, I, THOR_BDSI_I_STATUS) & 1u), THOR_BDSI4_PRE_RUN);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, I, THOR_BDSI_I_TPG_EN) == 0u, THOR_BDSI4_PRE_TPG);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, I, THOR_BDSI_I_CONFIG2) == 0x110u, THOR_BDSI4_PRE_CFG2);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, I, THOR_BDSI_I_CONFIG) == 0x00800000u, THOR_BDSI4_PRE_CFG);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, I, THOR_BDSI_I_PANEL_FORMAT) == 0x2100u, THOR_BDSI4_PRE_FMT);
    for (unsigned i = 0; i < THOR_BDSI_NI1; ++i) {
        const uint32_t off = thor_bdsi_i1_regs[i][0];
        if (off && off != THOR_BDSI_I_CONFIG && off != THOR_BDSI_I_CONFIG2 && off != THOR_BDSI_I_PANEL_FORMAT)
            thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, I, off) == thor_bdsi_i1_regs[i][2], 0x40000u);
    }
    for (unsigned i = 0; i < THOR_BDSI5_NREG; ++i) {
        if (i == THOR_BDSI5_R_CLEAR || i == THOR_BDSI5_R_IFLUSH || i == THOR_BDSI5_R_FLUSH) continue;   // actions, not state
        const unsigned w = thor_bdsi5_regs[i][0];
        thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, w, thor_bdsi5_regs[i][1]) == thor_bdsi5_regs[i][3],
                       w == C ? 0x100u : w == THOR_BDSI_W_LM2 ? 0x200u : w == D ? 0x400u : 0x800u);
    }
    for (unsigned i = 0; i < 10u; ++i) thor_bdsi5_bit(k, &bit, thor_bdsi5_left(k, C, thor_bdsi5_ctl_zero[i], thor_bdsi5_rr(o, ctx, k, C, thor_bdsi5_ctl_zero[i])) == 0u, 0x100u);
    for (unsigned i = 0; i < 9u; ++i) thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, D, thor_bdsi5_dma_zero[i]) == 0u, 0x400u);
    thor_bdsi5_bit(k, &bit, thor_bdsi5_rr(o, ctx, k, THOR_BDSI_W_PP2, 0x0e0u) == 0u, 0x8000u);
    return k[TB5_WHY];
}
#define THOR_BDSI5_F_PASS 0x1u
#define THOR_BDSI5_F_STORE 0x2u
#define THOR_BDSI5_F_CAP 0x4u
#define THOR_BDSI5_F_SRC 0x8u
#define THOR_BDSI5_NGRP 15u   // undo groups logged in TB5_UNDO (thor_bdsi5_slot u)
static inline unsigned thor_bdsi5_undo(const volatile uint32_t *k, unsigned u) {return (k[TB5_UNDO + u / 4u] >> (8u * (u % 4u))) & 0xffu;}
static inline void thor_bdsi5_undo_set(volatile uint32_t *k, unsigned u, unsigned r) {
    const unsigned sh = 8u * (u % 4u);
    if (thor_bdsi5_undo(k, u) == 2u) return;   // a failed step stays failed in its group
    k[TB5_UNDO + u / 4u] = (k[TB5_UNDO + u / 4u] & ~(0xffu << sh)) | (r & 0xffu) << sh;
}
// The pure part of ThorBdsi.cpp thor_bdsi5_pre, after the windows were mapped (why: THOR_BDSI5_WHY_GATES / _MAP already found) and ThorBmem
// ran (bwhy, pa, st): records the buffer result, arms the guard with pa only when it is the buffer ThorBmem holds sealed now (sealed) and
// passes thor_bmem_map_ok, then the read-only precheck. Returns 1 (TB5_STATE 2: B2 may power the panel) or 0 (TB5_STATE -1, no store).
// dry (thor-b5-dry, T45): the same buffer result and the same precheck reads (raw values in TB5_RAW), then always 0 with
// THOR_BDSI5_WHY_DRY and the guard disarmed: no store, no B2. dry 0: T44's behaviour unchanged.
static inline int thor_bdsi5_begin(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, struct thor_bdsi5_g *g, uint32_t why,
                                   uint32_t bwhy, uint64_t pa, uint64_t sealed, const uint32_t *st, unsigned dry) {
    k[TB5_STATE] = 1;
    k[TB5_BWHY] = bwhy;
    if (st) {k[TB5_SAMPLES] = st[THOR_BMEM_B5_SAMPLES]; k[TB5_BAD] = st[THOR_BMEM_B5_BAD]; k[TB5_CBAD] = st[THOR_BMEM_B5_CBAD];}
    k[TB5_PA_HI] = (uint32_t)(pa >> 32); k[TB5_PA_LO] = (uint32_t)pa;
    thor_bdsi5_arm(g, 0u);
    if (!why && (bwhy || !pa || pa != sealed)) why |= THOR_BDSI5_WHY_BUF;
    if (!why) {thor_bdsi5_arm(g, pa); if (!g->pa) why |= THOR_BDSI5_WHY_BUF;}
    k[TB5_WHY] = k[TB5_WHY] | why;
    if (!why && !thor_bdsi5_check(o, ctx, k) && !dry) {k[TB5_STATE] = 2; return 1;}
    if (dry) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_DRY; thor_bdsi5_arm(g, 0u);}
    k[TB5_STATE] = (uint32_t)-1;
    return 0;
}
// Every store of the plan goes through this pass-through, which counts refusals (TB5_FLAGS store bit; the plan's pass needs none).
struct thor_bdsi5_wrap {const struct thor_bdsi_ops *o; void *ctx; uint32_t refused;};
static inline int thor_bdsi5_wst(void *c, unsigned step, unsigned w, uint32_t off, uint32_t v) {
    struct thor_bdsi5_wrap *x = (struct thor_bdsi5_wrap *)c;
    if (x->o->store(x->ctx, step, w, off, v)) return 1;
    ++x->refused;
    return 0;
}
static inline uint32_t thor_bdsi5_wrd(void *c, unsigned w, uint32_t off) {struct thor_bdsi5_wrap *x = (struct thor_bdsi5_wrap *)c; return x->o->read(x->ctx, w, off);}
static inline uint32_t thor_bdsi5_wnow(void *c) {struct thor_bdsi5_wrap *x = (struct thor_bdsi5_wrap *)c; return x->o->now_us(x->ctx);}
static inline void thor_bdsi5_wsl(void *c, uint32_t us) {struct thor_bdsi5_wrap *x = (struct thor_bdsi5_wrap *)c; x->o->sleep_us(x->ctx, us);}
static inline void thor_bdsi5_wif(void *c, unsigned st) {struct thor_bdsi5_wrap *x = (struct thor_bdsi5_wrap *)c; x->o->intf(x->ctx, st);}
static inline void thor_bdsi5_wto(void *c, unsigned st) {struct thor_bdsi5_wrap *x = (struct thor_bdsi5_wrap *)c; x->o->touch(x->ctx, st);}
// The plan's state between the lit phase and the undo. Mode 7 keeps it on the stack for one call (thor_bdsi5_plan); round B6 (thor-bdisp=8)
// keeps it until the undo trigger (ThorBdsi.cpp gRun). wops/ctx point into the struct itself: it must not move once thor_bdsi5_lit ran.
struct thor_bdsi5_run {
    struct thor_bdsi5_wrap wrap;
    struct thor_bdsi_ops wops;
    uint8_t went[THOR_BDSI_NSTEP], video[THOR_BDSI4_N], up5[THOR_BDSI5_NREG];
    int failed, cap;
    uint32_t step, holds, prev, lit0;
    unsigned capped;                      // 1 mode 7 (30 s hold, 55 s cap); 0 round B6 (no hold end, no cap; stop() instead)
    uint32_t (*stop)(void *sctx);         // B6 only: nonzero = an undo trigger arrived during the lit phase (THOR_BDSI6_R_* bits)
    void *sctx;
};
// T52 round B7b (thor-bdisp=9, record TB6_MODE 9 only): THOR_BDSI7_START(k) once the panel is lit and healthy (before the lit loop),
// THOR_BDSI7_STOP(k) when the undo starts (before its first store; returns once the blit made its last store). ThorBdsi.cpp defines them
// as ThorBmem's blit thread (thor_bmem_b7_start / _stop on the record's TB7 words); the host tests define their model. Macros, not run
// fields or statics: the kernel's __DATA has no room (the run struct is a static of ThorBdsi.cpp).
#ifndef THOR_BDSI7_START
#define THOR_BDSI7_START(k) ((void)(k))
#endif
#ifndef THOR_BDSI7_STOP
#define THOR_BDSI7_STOP(k) ((void)(k))
#endif
#define THOR_BDSI6_POLL_US 250000u        // B6: the lit loop (and the lit phase's waits) look at the undo triggers this often
// A wait of the lit phase: mode 7 one sleep (unchanged); B6 in THOR_BDSI6_POLL_US pieces, cut short by a trigger.
static inline void thor_bdsi5_nap(const struct thor_bdsi5_run *r, uint32_t us) {
    const struct thor_bdsi_ops *o = &r->wops;
    void *ctx = (void *)&r->wrap;
    if (r->capped || !r->stop) {o->sleep_us(ctx, us); return;}
    while (us && !r->stop(r->sctx)) {const uint32_t d = us < THOR_BDSI6_POLL_US ? us : THOR_BDSI6_POLL_US; o->sleep_us(ctx, d); us -= d;}
}
static inline int thor_bdsi5_stopped(const struct thor_bdsi5_run *r) {return !r->capped && r->stop && r->stop(r->sctx) != 0u;}
// After thor_bdsi5_check passed (TB5_STATE 2) and B2 powered the panel. pa: the sealed buffer (thor_bmem_b5_sealed_pa). The bring-up and
// the three samples. Returns -1 refused before any store (no undo due), 0 the run stopped (r->failed; the undo is due now), 1 lit and
// healthy (mode 7: the 30 s hold ran; B6: the panel stays lit until the undo trigger).
static inline int thor_bdsi5_lit(struct thor_bdsi5_run *R, const struct thor_bdsi_ops *io, void *ioctx, volatile uint32_t *k, uint64_t pa,
                                 unsigned capped) {
    R->wrap.o = io; R->wrap.ctx = ioctx; R->wrap.refused = 0u;
    R->wops.store = thor_bdsi5_wst; R->wops.read = thor_bdsi5_wrd; R->wops.now_us = thor_bdsi5_wnow; R->wops.sleep_us = thor_bdsi5_wsl;
    R->wops.intf = thor_bdsi5_wif; R->wops.touch = thor_bdsi5_wto;
    R->capped = capped;
    const struct thor_bdsi_ops *o = &R->wops;
    void *ctx = &R->wrap;
    const unsigned C = THOR_BDSI_W_CTL1, D = THOR_BDSI_W_DMA0, I = THOR_BDSI_W_I1;
    k[TB5_PA_HI] = (uint32_t)(pa >> 32); k[TB5_PA_LO] = (uint32_t)pa;
    if (k[TB5_STATE] != 2u || !thor_bmem_map_ok(pa, THOR_BMEM_SIZE, pa, 0u)) {
        k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_BUF; k[TB5_STATE] = (uint32_t)-1; return -1;
    }
    // B3's own precondition again, now inside B2's hold (as modes 3/6).
    const uint32_t hw = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_HW), ctrl = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL),
                   intr = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_INTR), pc0 = o->read(ctx, THOR_BDSI_W_PHY, THOR_BDSI_P_CTRL0),
                   pll = o->read(ctx, THOR_BDSI_W_PHY, THOR_BDSI_P_PLL_CNTRL), pcf = o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_PCLK0_CFG),
                   bcf = o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_BYTE0_CFG), ahb = o->read(ctx, THOR_BDSI_W_CC, THOR_BDSI_CC_AHB_CBCR);
    k[TBD_PRE_HW] = hw; k[TBD_PRE_CTRL] = ctrl; k[TBD_PRE_INTR] = intr; k[TBD_PRE_PHY] = pc0 | (pll & 1u) << 8;
    k[TBD_PRE_CC] = (pcf & 0xfffu) | (bcf & 0xfffu) << 12 | (ahb >> 31) << 24;
    if (!thor_bdsi_pre_ok(hw, ctrl, thor_bdsi5_left(k, THOR_BDSI_W_DSI, THOR_BDSI_D_INTR, intr), pc0, pll, pcf, bcf, ahb)) {
        k[TB5_WHY] = k[TB5_WHY] | 0x10000u; k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_PRE; k[TB5_STATE] = (uint32_t)-1; return -1;
    }
    k[TBD_STATE] = 2;
    for (unsigned i = 0; i < THOR_BDSI_NSTEP; ++i) R->went[i] = 0;
    for (unsigned i = 0; i < THOR_BDSI4_N; ++i) R->video[i] = 0;
    for (unsigned i = 0; i < THOR_BDSI5_NREG; ++i) R->up5[i] = 0;
    R->failed = -1; R->cap = 0; R->step = 0; R->holds = 0; R->prev = 0; R->lit0 = 0;
    uint8_t *went = R->went, *video = R->video, *up5 = R->up5;
    int failed = -1, cap = 0;
    uint32_t step = 0, holds = 0, prev = 0, lit0 = 0;
    // The run, as one block that stops at the first failure (step names it: B3 list entry, 0xffff DCS packet, 0x1000 + B4c entry,
    // 0x2000 + DPU register, 0xfffe hold sample h, 0x4000 the 30 s hold cut short; B6: 0x4002 an undo trigger during the lit phase).
    do {
        failed = thor_bdsi_run_list(o, ctx, k, 0, THOR_BDSI_TEAR, went, 0);
        if (went[THOR_BDSI_LOCK_POLL - 1u] && k[TBD_E + THOR_BDSI_E_WORDS * THOR_BDSI_G_LOCK + 1u] & THOR_BDSI_R_OK) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_LOCK;
        if (failed >= 0) {step = (uint32_t)failed; k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_EARLY; k[TBD_FAIL_STEP] = (uint32_t)failed; break;}
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_UP; k[TBD_STATE] = 3;
        unsigned p = 0;
        for (; p < THOR_BDSI_PKT_B4B; ++p) if (!thor_bdsi_send(o, ctx, k, p)) break;
        k[TBD_DCS_N] = p;
        if (p < THOR_BDSI_PKT_B4B) {step = THOR_BDSI_DCS_STEP; failed = 1; break;}
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_DCS; k[TBD_STATE] = 4;
        const uint32_t a = thor_bdsi_pm(k, THOR_BDSI_PKT_BEFORE);
        if ((a & THOR_BDSI_PM_SLEEP_OUT) || (a & THOR_BDSI_PM_DISPLAY_ON)) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_PM; step = THOR_BDSI_DCS_STEP; failed = 1; break;}
        k[TB4_STATE] = 1;
        for (unsigned i = 0; i < THOR_BDSI4_NUP && failed < 0; ++i) {
            if (i == THOR_BDSI4_I1_FIRST || i == THOR_BDSI4_TE) {
                const unsigned from = i == THOR_BDSI4_TE ? THOR_BDSI5_NUP1 : 0u, to = i == THOR_BDSI4_TE ? THOR_BDSI5_NUP : THOR_BDSI5_NUP1;
                if (capped && i == THOR_BDSI4_TE && lit0 && o->now_us(ctx) - lit0 >= THOR_BDSI4_LIT_CAP_US) {cap = 1; step = 0x4000u; failed = 1; break;}
                if (i == THOR_BDSI4_TE && thor_bdsi5_stopped(R)) {step = 0x4002u; failed = 1; break;}
                for (unsigned j = from; j < to; ++j) {
                    const unsigned r = thor_bdsi5_up_order[j];
                    const uint32_t v = r == 0u ? (uint32_t)pa : thor_bdsi5_regs[r][2];
                    if (r == 0u) k[TB5_FLAGS] = k[TB5_FLAGS] | THOR_BDSI5_F_SRC;
                    if (!o->store(ctx, THOR_BDSI5_UP + r, thor_bdsi5_regs[r][0], thor_bdsi5_regs[r][1], v)) {
                        if (r == 0u) up5[0] = 1;   // SRC0 refused: its outcome is unknown, so its undo (SRC0 = 0) is still issued
                        step = THOR_BDSI5_UP + r; failed = 1; break;
                    }
                    up5[r] = 1;
                }
                if (failed >= 0) break;
            }
            int st = 0;
            const int ok = thor_bdsi4_entry(o, ctx, k, i, &st);
            video[i] = (uint8_t)st;
            if (i == THOR_BDSI4_PKT29 && st) lit0 = k[TB4_D];
            if (!ok) {step = THOR_BDSI4_STEP + i; failed = 1; break;}
        }
        if (failed >= 0) break;
        k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_UP; k[TB4_STATE] = 2; k[TB5_STATE] = 3;
        thor_bdsi4_readback(o, ctx, k, 0);
        const uint32_t on = o->now_us(ctx);
        prev = o->read(ctx, THOR_BDSI_W_TOP, 0x014u);
        int healthy = 1;
        const unsigned nh = k[TBR_N] ? 1u : 3u;   // a relight takes the 1 s sample only, so the picture runs again after about 2 s
        for (unsigned h = 0; h < nh && failed < 0; ++h) {
            const uint32_t el = o->now_us(ctx) - on;
            if (capped) {
                if (el < thor_bdsi4_sample_at_us[h] && o->now_us(ctx) - lit0 < THOR_BDSI4_LIT_CAP_US) o->sleep_us(ctx, thor_bdsi4_sample_at_us[h] - el);
                if (o->now_us(ctx) - lit0 >= THOR_BDSI4_LIT_CAP_US) {cap = 1; step = 0x4000u; failed = 1; break;}
            } else {
                if (el < thor_bdsi4_sample_at_us[h]) thor_bdsi5_nap(R, thor_bdsi4_sample_at_us[h] - el);
                if (thor_bdsi5_stopped(R)) {step = 0x4002u; failed = 1; break;}
            }
            const int ok = thor_bdsi4_sample(o, ctx, k, h);
            volatile uint32_t *x = k + TB4_H + THOR_BDSI4_H_WORDS * h, *b = k + TB5_S + THOR_BDSI5_S_WORDS * h;
            b[0] = o->read(ctx, C, 0x018u); b[1] = o->read(ctx, THOR_BDSI_W_TOP, 0x014u); b[2] = o->read(ctx, D, 0x138u);
            b[3] = o->read(ctx, I, 0x180u); b[4] = o->read(ctx, I, 0x184u); b[5] = x[TB4H_ST1];
            b[6] = x[TB4H_WHY] | ((b[1] & ~prev & (1u << 28)) ? 0x10u : 0u);   // a new upper underrun (bit 28), not an inherited level
            prev = b[1];
            holds = h + 1u; k[TB4_HOLDS] = holds;
            if (!ok || b[6] || R->wrap.refused) {step = THOR_BDSI4_HOLD_STEP + 0x10000u * h; failed = 1; break;}
            const uint32_t hz = thor_bdsi_rate(x[TB4H_F1A], x[TB4H_F1B], x[TB4H_US]);
            if (!(x[TB4H_ST1] & 1u) || hz < THOR_BDSI4_HZ_LO || hz > THOR_BDSI4_HZ_HI || (x[TB4H_FIFO] & THOR_BDSI_FIFO_ERR_MASK) ||
                !thor_bdsi_pkt_ok_x(k + TB4_D + THOR_BDSI_D_WORDS * (4u + h), &thor_bdsi4_pkts[THOR_BDSI4_PKT_RD])) healthy = 0;
        }
        if (failed >= 0) break;
        k[TB4_FLAGS] = k[TB4_FLAGS] | THOR_BDSI4_F_HOLD;
        if (capped) {
            const uint32_t el = o->now_us(ctx) - on;
            if (el < THOR_BDSI4_HOLD_US && o->now_us(ctx) - lit0 < THOR_BDSI4_LIT_CAP_US) o->sleep_us(ctx, THOR_BDSI4_HOLD_US - el);
            if (o->now_us(ctx) - lit0 >= THOR_BDSI4_LIT_CAP_US) {cap = 1; step = 0x4000u; failed = 1; break;}
        }
        if (!healthy) {step = 0x4001u; failed = 1; break;}   // logged; mode 7: the 30 s ran in full; B6: undo at once
        if (capped) k[TB5_STATE] = 4;
    } while (0);
    if (failed >= 0) k[TB5_STEP] = step;
    R->failed = failed; R->cap = cap; R->step = step; R->holds = holds; R->prev = prev; R->lit0 = lit0;
    return failed >= 0 ? 0 : 1;
}
// The undo: every slot whose bring-up went out, in thor_bdsi5_down order; a failed slot is recorded and the next one still runs. Then
// B3's teardown and the result. Returns TB5_STATE.
static inline int thor_bdsi5_finish(struct thor_bdsi5_run *r, volatile uint32_t *k) {
    const struct thor_bdsi_ops *o = &r->wops;
    void *ctx = &r->wrap;
    const unsigned C = THOR_BDSI_W_CTL1, D = THOR_BDSI_W_DMA0;
    uint8_t *went = r->went, *video = r->video, *up5 = r->up5;
    const int failed = r->failed, cap = r->cap;
    const uint32_t step = r->step, holds = r->holds, lit0 = r->lit0;
    uint32_t terr = 0;
    for (unsigned j = 0; j < THOR_BDSI5_NDOWN; ++j) {
        const struct thor_bdsi5_slot *d = &thor_bdsi5_down[j];
        int due, ok;
        if (d->kind == 0u) {
            const int n = thor_bdsi4_seq[d->arg].needs;
            due = n == -2 ? video[THOR_BDSI4_PKT11] : n >= 0 && video[n];
        } else due = d->kind == 2u ? up5[THOR_BDSI5_R_FLUSH] : up5[d->arg] && d->arg != THOR_BDSI5_R_CLEAR;
        if (!due) continue;
        if (d->kind == 0u) {
            int st = 0;
            ok = thor_bdsi4_entry(o, ctx, k, d->arg, &st);
            video[d->arg] = (uint8_t)st;
            if (thor_bdsi4_seq[d->arg].kind == THOR_BDSI_K_PKT) ok = st && (k[TB4_D + THOR_BDSI_D_WORDS * thor_bdsi4_dslot(thor_bdsi4_seq[d->arg].value) + THOR_BDSI_DR_RES] & THOR_BDSI_DR_SENT);
        } else {
            const uint32_t v = d->kind == 2u ? thor_bdsi5_regs[d->arg][2] : thor_bdsi5_regs[d->arg][3];
            ok = o->store(ctx, THOR_BDSI5_DOWN + d->arg, thor_bdsi5_regs[d->arg][0], thor_bdsi5_regs[d->arg][1], v);
        }
        if (!ok) ++terr;
        thor_bdsi5_undo_set(k, d->u, ok ? 1u : 2u);
    }
    if (lit0 && k[TB4_D + THOR_BDSI_D_WORDS]) k[TB4_LIT_US] = k[TB4_D + THOR_BDSI_D_WORDS] - lit0;
    k[TB4_LIT_MS] = k[TB4_LIT_US] / 1000u; k[TB5_LIT_US] = k[TB4_LIT_US];
    const uint32_t refBefore = k[TBD_REF];
    const int tf = thor_bdsi_run_list(o, ctx, k, THOR_BDSI_TEAR, THOR_BDSI_NSTEP, went, 1);
    if (tf >= 0 && thor_bdsi_seq[tf].kind == THOR_BDSI_K_ST) ++terr;
    k[TBD_TEAR_FAIL] = tf < 0 ? 0u : (uint32_t)tf;
    if (k[TBD_REF] == refBefore && !(tf >= 0 && thor_bdsi_seq[tf].kind == THOR_BDSI_K_ST)) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_OFF;
    // Logged after the undo: what FLUSH and SRC0 read back. Neither proves the fetch stopped; the buffer stays sealed.
    k[TB5_FL_AFTER] = o->read(ctx, C, 0x018u); k[TB5_SRC_AFTER] = o->read(ctx, D, THOR_BDSI5_SRC0);
    k[TB5_SRC_RB] = up5[0] ? 1u : 0u;
    o->intf(ctx, 1); o->touch(ctx, 1);
    const volatile uint32_t *end = k + TBD_I + THOR_BDSI_I_WORDS, *t1 = k + thor_bdsi_touch_at(1);
    if (!end[3] || 10ull * thor_bdsi_rate(end[1], end[2], end[3]) < 9ull * thor_bdsi_i0_rate(k)) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_INTF2_STOP;
    k[TB5_HOLDS] = holds; k[TB5_TERR] = terr;
    const int store = r->wrap.refused != 0;
    if (store) k[TB5_FLAGS] = k[TB5_FLAGS] | THOR_BDSI5_F_STORE;
    if (cap) k[TB5_FLAGS] = k[TB5_FLAGS] | THOR_BDSI5_F_CAP;
    const int litok = r->capped ? k[TB5_LIT_US] && k[TB5_LIT_US] <= THOR_BDSI4_LIT_CAP_US : lit0 != 0u;   // B6: no cap (lit_us may wrap)
    const int pass = failed < 0 && !store && !terr && litok &&
                     !(k[TBD_FLAGS] & THOR_BDSI_F_INTF2_STOP) && t1[1] == THOR_BDSI_BTM_LOOP && t1[2] != k[TBD_T + 2u] && t1[3] == k[TBD_T + 3u];
    if (pass) k[TB5_FLAGS] = k[TB5_FLAGS] | THOR_BDSI5_F_PASS;
    k[TBD_STATE] = failed >= 0 && step < THOR_BDSI_TEAR ? (uint32_t)(-30 - (int)step) : 5u;
    k[TB5_STATE] = terr ? (uint32_t)-3 : failed >= 0 ? (uint32_t)-2 : 5u;
    return (int)k[TB5_STATE];
}
// Mode 7 (round B5): the lit phase with the 30 s hold and the 55 s cap, then at once the undo. Returns TB5_STATE.
static inline int thor_bdsi5_plan(const struct thor_bdsi_ops *io, void *ioctx, volatile uint32_t *k, uint64_t pa) {
    struct thor_bdsi5_run r;
    r.stop = 0; r.sctx = 0;
    if (thor_bdsi5_lit(&r, io, ioctx, k, pa, 1u) < 0) return -1;
    return thor_bdsi5_finish(&r, k);
}

// ---- Round B6 (thor-bdisp=8; approval the device owner 2026-12-20: bottom panel on with no time cap, the kernel powers it down at shutdown /
// restart / sleep). Everything of mode 7 (precheck, buffer, register list and values, undo order) with the record's TBD_MODE 7 and the guard
// in mode 7; only: no 30 s hold end and no 55 s cap (thor_bdsi5_lit capped 0), and the undo runs once (thor_bdsi6_undo, a compare-exchange
// on TB6_ONCE) when a trigger arrives: TB6_REQ bits set by the shutdown/restart/sleep hook (ThorBdsi.cpp b6Message, registered with
// registerPrioritySleepWakeInterest), the thermal guard's published words (thor_bdsi6_guard_why: fired, or its hottest >= its limit), or
// the round deadline thor-b6-undo-at. While lit, every 60 s a read-only snapshot (thor_bdsi6_snap: the reads H0..H2 make, no store),
// first 10 kept, then every 10th, at most THOR_BDSI6_NROW (the last slot keeps the newest kept one). ----
#define THOR_BDSI6_R_OFF 0x01u            // kIOMessageSystemWillPowerOff (priority interest)
#define THOR_BDSI6_R_RESTART 0x02u        // kIOMessageSystemWillRestart
#define THOR_BDSI6_R_SLEEP 0x04u          // kIOMessageSystemWillSleep (unverified: never seen on Thor, macOS has not slept there)
#define THOR_BDSI6_R_TRIP 0x08u           // thermal guard fired (TGW_FIRED / TGW_STATE >= 3)
#define THOR_BDSI6_R_HOT 0x10u            // thermal guard ticking and its hottest >= its limit (TGW_HOT >= TGW_MC)
#define THOR_BDSI6_R_DEADLINE 0x20u       // uptime >= thor-b6-undo-at (default 570 s: before the loader watchdog's reset at ~600 s)
#define THOR_BDSI6_R_FAIL 0x40u           // the lit phase stopped on its own (real error / unhealthy / refused store): undo at once
#define THOR_BDSI6_R_FALLBACK 0x80u       // the hook ran the undo itself (the lit loop had not claimed it)
#define THOR_BDSI6_R_DARK 0x100u          // thor-pwr >= 7: the panels have been dark for a minute (ThorPanel.cpp)
#define THOR_BDSI6_SNAP_US 60000000u
#define THOR_BDSI6_NROW 16u
#define THOR_BDSI6_ROW_WORDS 10u          // n, s lit, FLUSH, INTR_STATUS, UBWC_ERROR, MISR_CTRL, MISR, INTF_1 STATUS, INTF_1 frames, DSI FIFO
#define THOR_BDSI6_KEEP_FIRST 10u
#define THOR_BDSI6_KEEP_EVERY 10u
enum {
    TB6_STATE = TB5_WORDS_USED,   // 0 not run; 1 lit phase; 2 lit, waiting for a trigger; 3 undo running; 4 undo and B3 teardown done;
                                  // 5 (hook) B2 down seen and the log flushed; -1 refused (TB6_WHY: 1 thor-b5-dry, 2 thor-bmem, 4 B5 refused)
    TB6_MODE, TB6_REQ, TB6_ONCE, TB6_WHY, TB6_DUP, TB6_HOOK, TB6_NOTIFIER, TB6_UNDO_AT, TB6_T_LIT_MS, TB6_T_REQ_MS, TB6_T_UNDO_MS,
    TB6_LIT_S, TB6_SNAPS, TB6_KEPT, TB6_UNDER, TB6_B2, TB6_FLUSH, TB6_TERR,
    TB6_ROW,                      // THOR_BDSI6_NROW x THOR_BDSI6_ROW_WORDS
    TB6_WORDS_USED = TB6_ROW + THOR_BDSI6_NROW * THOR_BDSI6_ROW_WORDS,
    // T52 round B7b (thor-bdisp=9): ThorBmem.h B7W_* words of the blit thread (THOR_BMEM_B7_WORDS), in this IOMallocZero'd record.
    TB7 = TB6_WORDS_USED,
    TB7_WORDS_USED = TB7 + THOR_BMEM_B7_WORDS
};
#define THOR_BDSI6_WHY_B7ARG 0x8u         // TB6_WHY at refusal: thor-bdisp=9 without legacy-second=1
static inline volatile uint32_t *thor_bdsi6_word(volatile uint32_t *k, unsigned i) {return k + i;}
static inline void thor_bdsi6_request(volatile uint32_t *k, uint32_t bit) {__atomic_fetch_or((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_REQ), bit, __ATOMIC_ACQ_REL);}
static inline uint32_t thor_bdsi6_req(volatile uint32_t *k) {return __atomic_load_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_REQ), __ATOMIC_ACQUIRE);}
// The thermal guard's own published words (native_thor_guard, ThorThermalGuard.h TGW_*): no thermal read here.
static inline uint32_t thor_bdsi6_guard_why(const volatile int32_t *g) {
    if (!g) return 0u;
    uint32_t why = 0;
    if (g[TGW_FIRED] || g[TGW_STATE] >= 3) why |= THOR_BDSI6_R_TRIP;
    if (g[TGW_STATE] == 2 && g[TGW_MC] > 0 && g[TGW_HOT] >= g[TGW_MC]) why |= THOR_BDSI6_R_HOT;
    return why;
}
// One read-only snapshot while lit: the reads H0..H2 already make (CTL_1 FLUSH, MDP INTR_STATUS, DMA0 UBWC_ERROR, INTF_1 MISR_CTRL /
// MISR / STATUS / frame count, DSI FIFO_STATUS), no store. Returns the underflow bits (1 new INTR bit 28, 2 a FIFO error bit, 4 INTF_1
// not running, 8 INTF_1 frames did not advance since the last snapshot).
static inline uint32_t thor_bdsi6_snap(const struct thor_bdsi_ops *o, void *ctx, volatile uint32_t *k, uint32_t *prev, uint32_t *f1prev, uint32_t lit_s) {
    const uint32_t fl = o->read(ctx, THOR_BDSI_W_CTL1, 0x018u), intr = o->read(ctx, THOR_BDSI_W_TOP, 0x014u), ubwc = o->read(ctx, THOR_BDSI_W_DMA0, 0x138u),
                   mc = o->read(ctx, THOR_BDSI_W_I1, 0x180u), misr = o->read(ctx, THOR_BDSI_W_I1, 0x184u), st1 = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_STATUS),
                   f1 = o->read(ctx, THOR_BDSI_W_I1, THOR_BDSI_I_FRAMES), fifo = o->read(ctx, THOR_BDSI_W_DSI, THOR_BDSI_D_FIFO);
    uint32_t u = 0;
    if (intr & ~*prev & (1u << 28)) u |= 1u;
    if (fifo & THOR_BDSI_FIFO_ERR_MASK) u |= 2u;
    if (!(st1 & 1u)) u |= 4u;
    if (k[TB6_SNAPS] && f1 == *f1prev) u |= 8u;
    *prev = intr; *f1prev = f1;
    const uint32_t n = k[TB6_SNAPS];
    k[TB6_SNAPS] = n + 1u;
    if (u) k[TB6_UNDER] = k[TB6_UNDER] + 1u;
    if (n < THOR_BDSI6_KEEP_FIRST || n % THOR_BDSI6_KEEP_EVERY == 0u) {
        const uint32_t slot = k[TB6_KEPT] < THOR_BDSI6_NROW ? k[TB6_KEPT] : THOR_BDSI6_NROW - 1u;
        volatile uint32_t *e = k + TB6_ROW + THOR_BDSI6_ROW_WORDS * slot;
        e[0] = n + 1u; e[1] = lit_s; e[2] = fl; e[3] = intr; e[4] = ubwc; e[5] = mc; e[6] = misr; e[7] = st1 | u << 16; e[8] = f1; e[9] = fifo;
        if (k[TB6_KEPT] < THOR_BDSI6_NROW) k[TB6_KEPT] = k[TB6_KEPT] + 1u;
    }
    return u;
}
// The lit loop (B6, after thor_bdsi5_lit returned 1): every THOR_BDSI6_POLL_US look at the triggers (why), every 60 s a snapshot. Reads
// only. Returns the trigger bits; max_polls (host tests) bounds the loop (0 = until a trigger).
typedef uint32_t (*thor_bdsi6_why_fn)(void *ctx);
static inline uint32_t thor_bdsi6_wait(struct thor_bdsi5_run *r, volatile uint32_t *k, thor_bdsi6_why_fn why, void *wctx, uint32_t max_polls) {
    const struct thor_bdsi_ops *o = &r->wops;
    void *ctx = &r->wrap;
    uint64_t lit_us = 0;
    uint32_t since = 0, last = o->now_us(ctx), prev = r->prev, f1prev = 0;
    k[TB6_STATE] = 2;
    for (uint32_t n = 0;; ++n) {
        const uint32_t w = why(wctx);
        if (w) return w;
        if (max_polls && n >= max_polls) return 0u;
        o->sleep_us(ctx, THOR_BDSI6_POLL_US);
        const uint32_t now = o->now_us(ctx), d = now - last;
        last = now; lit_us += d; since += d;
        k[TB6_LIT_S] = (uint32_t)(lit_us / 1000000u);
        if (since >= THOR_BDSI6_SNAP_US) {since -= THOR_BDSI6_SNAP_US; thor_bdsi6_snap(o, ctx, k, &prev, &f1prev, k[TB6_LIT_S]);}
    }
}
// The undo, exactly once whoever calls it (the lit loop, or the hook's fallback): compare-exchange on TB6_ONCE; a second caller counts in
// TB6_DUP and returns 0.
static inline int thor_bdsi6_undo(struct thor_bdsi5_run *r, volatile uint32_t *k, uint32_t why) {
    uint32_t zero = 0;
    if (!__atomic_compare_exchange_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), &zero, 1u, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_add((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_DUP), 1u, __ATOMIC_ACQ_REL);
        return 0;
    }
    k[TB6_WHY] = why;
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), 3u, __ATOMIC_RELEASE);
    if (k[TB6_MODE] == 9u) THOR_BDSI7_STOP(k);   // T52 B7b: the blit ends for good before the first undo store
    thor_bdsi5_finish(r, k);
    k[TB6_TERR] = k[TB5_TERR];
    {const uint32_t t = r->wops.now_us((void *)&r->wrap) / 1000u; k[TB6_T_UNDO_MS] = t ? t : 1u;}
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), 4u, __ATOMIC_RELEASE);
    return 1;
}
// The trigger bits now (pure): the hook's requests, the thermal guard's words, the deadline (now_s: seconds of the architectural counter,
// which counts from power-on, so it is never behind the loader watchdog core's clock). Every bit seen is kept in TB6_REQ.
static inline uint32_t thor_bdsi6_why(volatile uint32_t *k, const volatile int32_t *guard, uint32_t now_s, uint32_t now_ms) {
    uint32_t w = thor_bdsi6_req(k) | thor_bdsi6_guard_why(guard);
    if (k[TB6_UNDO_AT] && now_s >= k[TB6_UNDO_AT]) w |= THOR_BDSI6_R_DEADLINE;
    if (w) {thor_bdsi6_request(k, w); if (!k[TB6_T_REQ_MS]) k[TB6_T_REQ_MS] = now_ms ? now_ms : 1u;}
    return w;
}
// The shutdown / restart / sleep hook (priority interest, PM thread). It asks the lit thread for the undo (that thread looks every
// THOR_BDSI6_POLL_US); only when the lit thread sits in its read-only loop (TB6_STATE 2) and has not taken it within 1 s does the hook run
// the undo itself (never during the bring-up or the samples). Then it waits for the undo end, B2's teardown (its TBP_STATE 5, or <= -30
// after a failure) and two BootLog rounds, so the undo and B2 rows are on the medium before the platform restarts. Bounded: about 1 + 6
// + 4 + 3 + 5 s, under the 30 s shutdown timeout (IOPlatformExpert.cpp kShutdownTimeout). Returns TB6_STATE.
struct thor_bdsi6_env {
    void (*sleep_ms)(void *ctx, uint32_t ms);
    uint32_t (*now_ms)(void *ctx);
    int32_t (*b2)(void *ctx);         // B2's TBP_STATE now (0 when ThorBpwr is absent)
    uint32_t (*rounds)(void *ctx);    // BootLog rounds written so far (0 when there is no log)
    void *ctx;
};
#define THOR_BDSI6_HOOK_STEP_MS 50u
static inline int thor_bdsi6_once(volatile uint32_t *k) {return __atomic_load_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), __ATOMIC_ACQUIRE) != 0u;}
static inline uint32_t thor_bdsi6_state(volatile uint32_t *k) {return __atomic_load_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), __ATOMIC_ACQUIRE);}
static inline int thor_bdsi6_hook(struct thor_bdsi5_run *r, volatile uint32_t *k, uint32_t bit, const struct thor_bdsi6_env *e) {
    __atomic_fetch_add((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_HOOK), 1u, __ATOMIC_ACQ_REL);
    thor_bdsi6_request(k, bit);
    if (!k[TB6_T_REQ_MS]) {const uint32_t t = e->now_ms(e->ctx); k[TB6_T_REQ_MS] = t ? t : 1u;}
    for (uint32_t t = 0; t < 6000u && !thor_bdsi6_once(k); t += THOR_BDSI6_HOOK_STEP_MS) {
        if (thor_bdsi6_state(k) == 2u && t >= 1000u) break;
        e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);
    }
    if (!thor_bdsi6_once(k) && thor_bdsi6_state(k) == 2u) thor_bdsi6_undo(r, k, thor_bdsi6_req(k) | THOR_BDSI6_R_FALLBACK);
    for (uint32_t t = 0; t < 4000u && thor_bdsi6_state(k) == 3u; t += THOR_BDSI6_HOOK_STEP_MS) e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);
    int32_t b = 0;
    for (uint32_t t = 0; t < 3000u; t += THOR_BDSI6_HOOK_STEP_MS) {
        b = e->b2(e->ctx);
        if (b == 5 || b <= -30) break;
        e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);
    }
    if (b == 5 || b <= -30) k[TB6_B2] = 0x100u | ((uint32_t)b & 0xffu);
    if (thor_bdsi6_state(k) == 4u) k[TB6_STATE] = 5;
    const uint32_t r0 = e->rounds(e->ctx);
    for (uint32_t t = 0; t < 5000u && e->rounds(e->ctx) - r0 < 2u; t += THOR_BDSI6_HOOK_STEP_MS) e->sleep_ms(e->ctx, THOR_BDSI6_HOOK_STEP_MS);
    k[TB6_FLUSH] = e->rounds(e->ctx) - r0;
    return (int)thor_bdsi6_state(k);
}
// The whole B6 run on the caller's thread (ThorBdisp's, inside B2's hold): lit phase, lit loop, undo. stop/why: the trigger source.
// Returns TB5_STATE (-1 refused before any store: nothing to undo).
static inline int thor_bdsi6_plan(struct thor_bdsi5_run *r, const struct thor_bdsi_ops *io, void *ioctx, volatile uint32_t *k, uint64_t pa,
                                  thor_bdsi6_why_fn why, void *wctx, uint32_t max_polls) {
    k[TB6_STATE] = 1;
    r->stop = why; r->sctx = wctx;
    const int lit = thor_bdsi5_lit(r, io, ioctx, k, pa, 0u);
    if (lit < 0) {k[TB6_STATE] = (uint32_t)-1; k[TB6_WHY] = 4u; return -1;}
    if (lit) {const uint32_t t = r->wops.now_us((void *)&r->wrap) / 1000u; k[TB6_T_LIT_MS] = t ? t : 1u;}
    if (lit && k[TB6_MODE] == 9u) THOR_BDSI7_START(k);   // T52 B7b: lit and healthy: the blit thread starts
    uint32_t w = lit ? thor_bdsi6_wait(r, k, why, wctx, max_polls) : 0u;
    if (!lit) w = THOR_BDSI6_R_FAIL | why(wctx);
    if (!w) return (int)k[TB5_STATE];          // host tests only (max_polls ran out): still lit
    thor_bdsi6_undo(r, k, w);
    // The hook may hold the undo (its fallback): wait for its end before the caller releases the register windows.
    for (unsigned n = 0; n < 2000u && thor_bdsi6_state(k) == 3u; ++n) r->wops.sleep_us((void *)&r->wrap, 10000u);
    return (int)k[TB5_STATE];
}

// ---- Relight (thor-pwr >= 7). Once B6's undo (system sleep, or a minute of dark panels) and B2's teardown are complete, everything that runs
// once per boot is re-armed and the same start runs again: precheck, B2, lit phase. Power-off, restart, the thermal guard, the deadline and
// every error end it: the panel then stays off, as without this level. ----
#define THOR_BDSI8_AGAIN (THOR_BDSI6_R_SLEEP | THOR_BDSI6_R_DARK | THOR_BDSI6_R_FALLBACK)
// b2: TBP_STATE after thor_bpwr_run returned. lit: the panels are wanted on and the top one refreshes. 1 go, 0 look again, -1 never.
static inline int thor_bdsi8_next(volatile uint32_t *k, int32_t b2, int lit) {
    if (!k[TBR_ON]) return -1;
    const uint32_t st = thor_bdsi6_state(k);
    uint32_t why = 0;
    if (thor_bdsi6_req(k) & ~THOR_BDSI8_AGAIN) why |= 1u;
    if (b2 != 5) why |= 2u;
    if (st == 3u && !why) return 0;
    if (st != 4u && st != 5u) why |= 4u;
    if (k[TB5_TERR] || (k[TB5_FLAGS] & THOR_BDSI5_F_STORE) || !(k[TB5_STATE] == 5u || (k[TB5_STATE] == (uint32_t)-2 && k[TB5_STEP] == 0x4002u))) why |= 8u;
    if (why) {
        k[TBR_WHY] = why;
        if (st == 1u) {   // B2 failed before its hold: nothing of ours is up, and nobody may wait for this start
            __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), 1u, __ATOMIC_RELEASE);
            __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), (uint32_t)-1, __ATOMIC_RELEASE);
        }
        return -1;
    }
    return lit && !__atomic_load_n((uint32_t *)(uintptr_t)(k + TBR_ASLEEP), __ATOMIC_ACQUIRE) && (k + TB7)[B7W_STATE] != 1u;
}
// The record as thor_bdsi5_pre leaves it. 0: a trigger came meanwhile, nothing changed; ask thor_bdsi8_next again.
static inline int thor_bdsi8_rearm(volatile uint32_t *k, uint32_t now_ms) {
    __atomic_fetch_and((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_REQ), ~THOR_BDSI8_AGAIN, __ATOMIC_ACQ_REL);
    if (__atomic_load_n((uint32_t *)(uintptr_t)(k + TBR_ASLEEP), __ATOMIC_ACQUIRE)) thor_bdsi6_request(k, THOR_BDSI6_R_SLEEP);   // set before its request
    if (thor_bdsi6_req(k)) return 0;
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), 1u, __ATOMIC_RELEASE);
    const uint32_t gates = k[TBD_GATES], t = k[TBD_T_MS], flags = k[TBD_FLAGS] & (THOR_BDSI_F_GATES | THOR_BDSI_F_MAPPED);
    for (unsigned i = 0; i < TB6_STATE; ++i) k[i] = 0;
    k[TBD_STATE] = 1; k[TBD_MODE] = 7u; k[TBD_GATES] = gates; k[TBD_T_MS] = t; k[TBD_FLAGS] = flags;
    k[TB6_WHY] = 0;
    for (unsigned i = TB6_T_LIT_MS; i < TB7_WORDS_USED; ++i) k[i] = 0;   // times, snapshots and the blit thread's words (it has ended)
    k[TBR_N] = k[TBR_N] + 1u; k[TBR_T_GO_MS] = now_ms;
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), 0u, __ATOMIC_RELEASE);
    return 1;
}
// A trigger came after the re-arm and before anything was powered: back to "undone", so thor_bdsi8_next decides again (sleep: after the wake;
// power-off, heat: never) and the hook does not wait for an undo. 1: taken back.
static inline int thor_bdsi8_cancel(volatile uint32_t *k) {
    if (!thor_bdsi6_req(k)) return 0;
    k[TB5_STATE] = 5u;
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), 1u, __ATOMIC_RELEASE);
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), 4u, __ATOMIC_RELEASE);
    return 1;
}
// The precheck or B2's re-arm refused: nothing was stored, nothing is due.
static inline void thor_bdsi8_refused(volatile uint32_t *k) {
    k[TBR_WHY] = 0x10u;
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), 1u, __ATOMIC_RELEASE);
    __atomic_store_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_STATE), (uint32_t)-1, __ATOMIC_RELEASE);
}

// ---- Verdict: lock, dcs (all 10 packets ok), pm (0A before: sleep-out clear; after 11: sleep-out set, display-on clear since 29 is not
// sent), off (every due teardown store went out), intf (INTF_2 kept running: 1 yes, 0 stopped/slowed, 2 not readable), touch (thor-btm in
// its frame loop at both samples, frames advanced, no new failed frames: 1, 0 no, 2 not running). pass = all of them, intf == 1,
// touch == 1, no refused store. ----
enum {TBDV_PASS, TBDV_LOCK, TBDV_DCS, TBDV_PM, TBDV_OFF, TBDV_INTF, TBDV_TOUCH, TBDV_WORDS};
static inline void thor_bdsi_verdict(const volatile uint32_t *k, uint32_t *v) {
    v[TBDV_LOCK] = (k[TBD_FLAGS] & THOR_BDSI_F_LOCK) != 0;
    uint32_t dcs = (k[TBD_FLAGS] & THOR_BDSI_F_DCS) != 0;
    const unsigned npkt = k[TBD_MODE] == 6u || k[TBD_MODE] == 7u ? THOR_BDSI_PKT_B4B : THOR_BDSI_NPKT;   // modes 6/7: B3 sends 0..1, B4c the panel init
    for (unsigned p = 0; p < npkt; ++p) if (!thor_bdsi_pkt_ok(k + TBD_D + THOR_BDSI_D_WORDS * p, p)) dcs = 0;
    v[TBDV_DCS] = dcs;
    const uint32_t b = thor_bdsi_pm(k, THOR_BDSI_PKT_BEFORE), a = thor_bdsi_pm(k, THOR_BDSI_PKT_AFTER);
    v[TBDV_PM] = k[TBD_MODE] == 6u || k[TBD_MODE] == 7u ? dcs && !(b & THOR_BDSI_PM_SLEEP_OUT) && !(b & THOR_BDSI_PM_DISPLAY_ON)   // mode 6: asleep before
                                   : dcs && !(b & THOR_BDSI_PM_SLEEP_OUT) && (a & THOR_BDSI_PM_SLEEP_OUT) && !(a & THOR_BDSI_PM_DISPLAY_ON);
    v[TBDV_OFF] = (k[TBD_FLAGS] & THOR_BDSI_F_OFF) != 0 && (k[TBD_STATE] == 5u || (int32_t)k[TBD_STATE] <= -30);
    v[TBDV_INTF] = (k[TBD_FLAGS] & THOR_BDSI_F_NOINTF) ? 2u : (k[TBD_FLAGS] & THOR_BDSI_F_INTF2_STOP) ? 0u : 1u;
    const volatile uint32_t *t0 = k + TBD_T, *t1 = t0 + THOR_BDSI_T_WORDS;
    uint32_t touch = 1;
    if (t0[1] != THOR_BDSI_BTM_LOOP || t1[1] != THOR_BDSI_BTM_LOOP) touch = 2;
    else if (t1[2] == t0[2] || t1[3] != t0[3]) touch = 0;
    v[TBDV_TOUCH] = touch;
    v[TBDV_PASS] = v[TBDV_LOCK] && dcs && v[TBDV_PM] && v[TBDV_OFF] && v[TBDV_INTF] == 1u && touch == 1u && k[TBD_REF] == 0 && k[TBD_STATE] == 5u;
}

// ---- B4c verdict: dcs (the init packets f0 50 / b9 00 / 11 / 51, 29, 28, 10, 0A after 10 and the three hold reads ok), pm (0x9c at
// H0..H2 and sleep-out clear after 10: informational, not in pass), hz1 (INTF_1 55-65 Hz and running at every sample), intf2 (INTF_2 at
// >= 90 % of its pre-B3 rate at every sample and after: 1, 0 no, 2 unread), err (no DSI FIFO overflow/underflow, ACK or DLN0_PHY_ERR
// error bit at any sample), touch (B3's, and no touch failure at any hold sample), off (B4c and B3 teardown complete), lit (29 -> 28
// under the 55 s cap). pass = dcs, hz1, intf2 1, err, touch 1, off, lit, B3's pass, B4c state 4, mode 6. ----
enum {TB4V_PASS, TB4V_DCS, TB4V_PM, TB4V_HZ1, TB4V_INTF2, TB4V_ERR, TB4V_TOUCH, TB4V_OFF, TB4V_LIT, TB4V_WORDS};
static inline void thor_bdsi4_verdict(const volatile uint32_t *k, uint32_t *v) {
    uint32_t b3[TBDV_WORDS];
    thor_bdsi_verdict(k, b3);
    uint32_t dcs = 1, pm = 1, hz1 = 1, i2 = 1, err = 1, touch = b3[TBDV_TOUCH];
    for (unsigned p = 0; p < THOR_BDSI4_NPKT; ++p)
        if (!thor_bdsi_pkt_ok_x(k + TB4_D + THOR_BDSI_D_WORDS * thor_bdsi4_dslot(p), &thor_bdsi4_pkts[p])) dcs = 0;
    if (((k[TB4_D + THOR_BDSI_D_WORDS * 3u + THOR_BDSI_DR_RDBK] >> 16) & THOR_BDSI_PM_SLEEP_OUT)) pm = 0;
    if (!k[TBD_I + 3u]) i2 = 2;
    for (unsigned h = 0; h < 3u; ++h) {
        const volatile uint32_t *x = k + TB4_H + THOR_BDSI4_H_WORDS * h, *d = k + TB4_D + THOR_BDSI_D_WORDS * (4u + h);
        if (!x[TB4H_T]) {dcs = pm = hz1 = err = 0; if (i2 == 1u) i2 = 0; if (touch == 1u) touch = 0; continue;}
        if (!thor_bdsi_pkt_ok_x(d, &thor_bdsi4_pkts[THOR_BDSI4_PKT_RD])) dcs = 0;
        if (((d[THOR_BDSI_DR_RDBK] >> 16) & 0xffu) != THOR_BDSI4_PM_LIT) pm = 0;
        const uint32_t r1 = thor_bdsi_rate(x[TB4H_F1A], x[TB4H_F1B], x[TB4H_US]), r2 = thor_bdsi_rate(x[TB4H_F2A], x[TB4H_F2B], x[TB4H_US]);
        if (r1 < THOR_BDSI4_HZ_LO || r1 > THOR_BDSI4_HZ_HI || !(x[TB4H_ST1] & 1u)) hz1 = 0;
        if (i2 == 1u && (r2 == 0u || (uint64_t)r2 * 10u < (uint64_t)thor_bdsi_i0_rate(k) * 9u)) i2 = 0;
        if ((x[TB4H_FIFO] & THOR_BDSI_FIFO_ERR_MASK) || x[TB4H_ACK] || (x[TB4H_PHY] & THOR_BDSI_PHY_ERR_MASK)) err = 0;
        if (touch == 1u && thor_bdsi4_touch_bad(k, h)) touch = 0;
    }
    if (i2 == 1u && b3[TBDV_INTF] != 1u) i2 = b3[TBDV_INTF];
    v[TB4V_DCS] = dcs; v[TB4V_PM] = pm; v[TB4V_HZ1] = hz1; v[TB4V_INTF2] = i2; v[TB4V_ERR] = err; v[TB4V_TOUCH] = touch;
    v[TB4V_OFF] = (k[TB4_FLAGS] & THOR_BDSI4_F_OFF) && b3[TBDV_OFF];
    v[TB4V_LIT] = k[TB4_LIT_US] > 0u && k[TB4_LIT_US] <= THOR_BDSI4_LIT_CAP_US;
    v[TB4V_PASS] = b3[TBDV_PASS] && dcs && hz1 && i2 == 1u && err && touch == 1u && v[TB4V_OFF] && v[TB4V_LIT] && k[TB4_STATE] == 4u &&
                   k[TBD_MODE] == 6u;
}

// ---- Rows ("[thor bdisp] B3 ...", tag "thor bdisp"). Every row under 240 characters (ThorBdsiTests.cpp). ----
// S: state, start ms, flags (THOR_BDSI_F_*), refused stores / last (window << 16 | offset), list position reached, failed entry (-1),
//    snapshot-a gates, before any store: DSI0 hw version, CTRL, INTR_CTRL, PHY CTRL_0 (| PLL_CNTRL bit 0 << 8), pclk0/byte0 CFG + ahb off.
// L: PLL lock poll us, lane stop-state poll us, DSI LANE_STATUS and PHY LANE_STATUS0 (E12 readbacks), DSI CLK_STATUS.
// E00..E18: uptime s.us of the group's first entry (or "--"), name, result (THOR_BDSI_R_*; bits 8.. last poll us), three readbacks.
// D0..D9: uptime s.us, packet, result (1 sent 2 done 4 read ok 8 error), done poll us, INTR_CTRL, ACK_ERR, TIMEOUT, DLN0_PHY_ERR, FIFO,
//    RDBK0 (reads: bits 31..24 data id, 23..16 the 0A power mode).
// P: DCS 0A before / after 11 / after 10, and its sleep-out (bit 4) and display-on (bit 2) bits. 29 not sent.
// I0/I1: INTF_2 (top) frame counter before B3 and after its teardown: uptime s.ms, a>b, us, frames/s; "STOPPED" when it stopped or slowed.
// T0/T1: bottom touch (native_thor_btm): uptime s.ms, state, frames, failed frames, timeouts.
// V: pass, lock, dcs, pm, off, intf (1 ran, 0 stopped, 2 unread), touch (1 ok, 0 stopped/failed, 2 not running).
#define THOR_BDSI_S_FMT "[thor bdisp] B3 S st=%d t=%u fl=%x ref=%u/%x next=%u fail=%d gates=%x hw=%x ctrl=%x intr=%x phy=%x cc=%x"
#define THOR_BDSI_L_FMT "[thor bdisp] B3 L lock=%u lock_us=%u stop_us=%u lane=%x phylane=%x clkst=%x"
#define THOR_BDSI_E_FMT "[thor bdisp] B3 E%02u t=%u.%06u %s r=%x rb=%x/%x/%x"
#define THOR_BDSI_E_SKIP "[thor bdisp] B3 E%02u -- %s"
#define THOR_BDSI_D_FMT "[thor bdisp] B3 D%u t=%u.%06u %s r=%x us=%u intr=%x ack=%x to=%x phy=%x fifo=%x rd=%x"
#define THOR_BDSI_D_SKIP "[thor bdisp] B3 D%u -- %s"
#define THOR_BDSI_P_FMT "[thor bdisp] B3 P 0a=%02x>%02x>%02x sleepout=%u>%u>%u dispon=%u>%u>%u no29"
#define THOR_BDSI_I_FMT "[thor bdisp] B3 I%u t=%u.%03u f2=%u>%u us=%u hz2=%u.%03u%s"
#define THOR_BDSI_T_FMT "[thor bdisp] B3 T%u t=%u.%03u st=%d fr=%u fail=%u tmo=%u"
#define THOR_BDSI_V_FMT "[thor bdisp] B3 V pass=%u lock=%u dcs=%u pm=%u off=%u intf=%u touch=%u"
// B4c rows (mode 6 only). S: B4c state, flags (THOR_BDSI4_F_*), list position, failed entry, teardown failure (entry + 1, 0 none),
//    hold samples taken, lit ms (29 -> 28), why = the failed INTF_1 preconditions (THOR_BDSI4_PRE_*: 1 INTF_2 unsampled, 2 MDP clock off,
//    4 TE on, 8 running, 10 TPG on, 20 CONFIG2, 40 CONFIG, 80 PANEL_FORMAT; 0 all held or not checked). R0/R1 after the bring-up / after the teardown: INTF_1 TIMING_ENGINE_EN,
//    STATUS, CONFIG, UNDERFLOW_COLOR, CONFIG2, FRAME_COUNT; DSI0 CTRL, VID_CFG0, TOTAL, STATUS0. D0..D10: 29, 28, 10, 0A after 10, 0A at
//    H0/H1/H2, f0 50, b9 00, 11, 51 40 (as B3's D rows). H0..H2 (1 s, 10 s, 29 s after the timing engine started): INTF_1 and INTF_2
//    frames over us and their rates, FIFO, ACK_ERR, TIMEOUT (recorded only), DLN0_PHY_ERR, INTF_1 STATUS, 0A, touch frames / failed,
//    why (TB4H_WHY: 1 ACK, 2 PHY, 4 INTF_2, 8 touch; nonzero stopped the hold). V: pass and the B4c verdict fields (pm informational).
#define THOR_BDSI4_S_FMT "[thor bdisp] B4c S st=%d fl=%x next=%u fail=%u tfail=%u holds=%u lit_ms=%u why=%x"
#define THOR_BDSI4_R_FMT "[thor bdisp] B4c R%u t=%u.%06u te=%x st=%x cfg=%x ufl=%x cfg2=%x f1=%u ctrl=%x vid=%x tot=%x st0=%x"
#define THOR_BDSI4_D_FMT "[thor bdisp] B4c D%u t=%u.%06u %s r=%x us=%u intr=%x ack=%x to=%x phy=%x fifo=%x rd=%x"
#define THOR_BDSI4_D_SKIP "[thor bdisp] B4c D%u -- %s"
#define THOR_BDSI4_H_FMT "[thor bdisp] B4c H%u t=%u.%06u f1=%u>%u f2=%u>%u us=%u hz1=%u.%03u hz2=%u.%03u fifo=%x ack=%x to=%x phy=%x st1=%x 0a=%02x tf=%u/%u why=%x"
#define THOR_BDSI4_V_FMT "[thor bdisp] B4c V pass=%u dcs=%u pm=%u hz1=%u intf2=%u err=%u touch=%u off=%u lit=%u"
// B5 rows (mode 7 only). S: B5 state (TB5_STATE), why (TB5_WHY; 100000 = the buffer: bwhy has ThorBmem.h's bits), the step that stopped the
//    run (TB5_STEP: B3 entry, ffff DCS, 1000 + B4c entry, 2000 + DPU register, fffe + 10000 x h hold sample h, 4000 cap, 4001 hold
//    unhealthy), lit_ms (29 -> 28), SRC0 pa (the sealed DarwinBoot buffer), rb = the card readback samples / bad (uncached) / cbad (cacheable),
//    hold samples, undo failures, flags (1 pass, 2 a store refused, 4 cap, 8 SRC0 store issued). U: each undo group's result (0 not due, 1 ok,
//    2 failed) and what CTL_1 FLUSH / DMA0 SRC0 read after it (neither proves the fetch stopped: the buffer stays sealed). P: the failed
//    precheck comparisons. H0..H2: CTL_1 FLUSH, MDP INTR_STATUS, DMA0 UBWC_ERROR, INTF_1 MISR_CTRL / MISR, STATUS, why (B4c bits | 10 new
//    upper underrun).
#define THOR_BDSI5_S_FMT "[thor bdisp] B5 S st=%d why=%x bwhy=%x step=%x lit_ms=%u pa=%x%08x rb=%u/%u/%u holds=%u terr=%u fl=%x"
#define THOR_BDSI5_U_FMT "[thor bdisp] B5 U cmd=%u 28=%u te=%u ctl=%u flush=%u mux=%u lm=%u dma=%u src0=%u 10=%u 0a=%u vid=%u i1=%u dsi=%u dsiv=%u fl=%x src=%x"
#define THOR_BDSI5_P_FMT "[thor bdisp] B5 P detail=%08x%08x/%08x%08x"
#define THOR_BDSI5_H_FMT "[thor bdisp] B5 H%u flush=%x intr=%x ubwc=%x misr=%x/%x st1=%x why=%x"
// T45 R: the raw precheck reads (TB5_RAW), THOR_BDSI5_R_PER per row: i=<first raw index>/<count recorded> (\" gated\" when the check
//    stopped at the clocks: count THOR_BDSI5_RAW_CLK, only the two CBCRs), then the values in thor_bdsi5_raw_map order. M (only when a
//    comparison failed): n = failed reads, then each as <detail bit>=<window letter><offset>:<raw value>, THOR_BDSI5_M_PER per row.
#define THOR_BDSI5_R_PER 16u
#define THOR_BDSI5_M_PER 12u
#define THOR_BDSI5_R_FMT "[thor bdisp] B5 R i=%u/%u%s"
#define THOR_BDSI5_R_VAL " %08x"
#define THOR_BDSI5_M_FMT "[thor bdisp] B5 M n=%u"
#define THOR_BDSI5_M_VAL " %u=%c%03x:%08x"
// B6 rows (thor-bdisp=8 only, after the B5 rows). S: B6 state (TB6_STATE), why (the trigger bits that ran the undo: 1 power-off, 2 restart,
//    4 sleep, 8 thermal guard fired, 10 guard hottest >= limit, 20 deadline thor-b6-undo-at, 40 the lit phase stopped itself, 80 the hook's
//    fallback ran it), req (every trigger bit seen), hook calls, dup (undo calls refused because it already ran), ntf (1 the priority
//    interest was registered), at (deadline s, 0 off), lit_s, t = lit / first trigger / undo end (uptime ms), snaps (60 s snapshots taken),
//    kept (H rows), under (snapshots with an underflow bit), b2 (100 | B2's result once its teardown ran), flush (log rounds the hook saw
//    after B2's teardown), terr. H: snapshot n, lit s, CTL_1 FLUSH, MDP INTR_STATUS, DMA0 UBWC_ERROR, INTF_1 MISR_CTRL / MISR, INTF_1 STATUS
//    | underflow bits << 16 (1 new INTR bit 28, 2 FIFO error, 4 INTF_1 stopped, 8 frames did not advance), INTF_1 frames, DSI FIFO_STATUS.
#define THOR_BDSI6_S_FMT "[thor bdisp] B6 S st=%d why=%x req=%x hook=%u dup=%u ntf=%u at=%u lit=%u t=%u/%u/%u snap=%u/%u/%u b2=%x fl=%u terr=%u"
// B8 row (thor-pwr >= 7): relights started, TBR_WHY, asleep, wakes, start of the last one and its first good second (uptime ms), its step, terr.
#define THOR_BDSI8_FMT "[thor bdisp] B8 n=%u why=%x asleep=%u wakes=%u go=%u lit=%u st=%d/%d step=%x terr=%u"
#define THOR_BDSI6_H_FMT "[thor bdisp] B6 H%u n=%u s=%u flush=%x intr=%x ubwc=%x misr=%x/%x st1=%x f1=%u fifo=%x"
// T52 B7 row (thor-bdisp=9 only, after the B6 rows): blit thread state (B7W_STATE: 1 running, 2 stopped by the undo, -1 refused), why
// (ThorBmem.h THOR_BMEM_B7_WHY_*), n = whole-frame blits, skipped copies (throttle: at most 30 blits/s), part (blits cut short by the undo),
// the last and the longest blit in us (rotation + clean to PoC), cl = the last clean in us, clean errors, the FNV-1a of the card's bytes
// of the scanout buffer after blit @ (every 60th; 0 = none yet), copies seen (the second instance's copy count at the last blit), t =
// first blit / undo request (uptime ms), w = ms the undo waited for the thread's last store, sec = polls while the second display was
// not up.
// T54: B7P = dirty blits (a part of the frame) / damage-empty copies, blitted pixels (hi:lo), blit us summed, then the longest blit:
// us = copy + clean, its longest 16-row tile, native rows written; wait = the longest from a copy's arrival to its blit's start; over =
// the longest poll overshoot (IOSleep late).
#define THOR_BDSI7_P_FMT "[thor bdisp] B7P dirty=%u noop=%u px=%x:%08x sum=%u max=%u copy=%u clean=%u tile=%u rows=%u wait=%u over=%u"
// T56: B7E = the cap (blits/s and its us), the wait (1: woken by the second display's copy, IOLockSleepDeadline; 0: IOSleep polling),
// waits that ended by a wake-up / by the timeout, the longest wake-up latency (us from the copy's signal to the thread running), the
// thread's priority.
#define THOR_BDSI7_E_FMT "[thor bdisp] B7E hz=%u min=%u ev=%u wakes=%u tmo=%u lat=%u pri=%u"
#define THOR_BDSI7_FMT "[thor bdisp] B7 st=%d why=%x n=%u skip=%u part=%u us=%u max=%u cl=%u cerr=%u fnv=%08x@%u seen=%u t=%u/%u w=%u sec=%u"

#ifdef THOR_BDSI_ROWS
#ifndef THOR_BDSI_SN
#define THOR_BDSI_SN snprintf
#endif
typedef void (*thor_bdsi_emit_fn)(void *ctx, const char *row, unsigned size);
static inline void thor_bdsi_rows(const volatile uint32_t *k, thor_bdsi_emit_fn emit, void *ctx) {
    char row[240];
    if (!k[TBD_STATE]) return;
    THOR_BDSI_SN(row, sizeof row, THOR_BDSI_S_FMT, (int)k[TBD_STATE], k[TBD_T_MS], k[TBD_FLAGS], k[TBD_REF], k[TBD_REF_LAST], k[TBD_NEXT],
                 k[TBD_FLAGS] & THOR_BDSI_F_EARLY ? (int)k[TBD_FAIL_STEP] : -1, k[TBD_GATES], k[TBD_PRE_HW], k[TBD_PRE_CTRL], k[TBD_PRE_INTR],
                 k[TBD_PRE_PHY], k[TBD_PRE_CC]);
    emit(ctx, row, sizeof row);
    const volatile uint32_t *st = k + TBD_E + THOR_BDSI_E_WORDS * THOR_BDSI_G_STOP;
    THOR_BDSI_SN(row, sizeof row, THOR_BDSI_L_FMT, (k[TBD_FLAGS] & THOR_BDSI_F_LOCK) ? 1u : 0u, k[TBD_LOCK_US], k[TBD_STOP_US], st[2], st[3], st[4]);
    emit(ctx, row, sizeof row);
    for (unsigned g = 0; g < THOR_BDSI_NGRP; ++g) {
        const volatile uint32_t *e = k + TBD_E + THOR_BDSI_E_WORDS * g;
        if (e[0]) THOR_BDSI_SN(row, sizeof row, THOR_BDSI_E_FMT, g, e[0] / 1000000u, e[0] % 1000000u, thor_bdsi_grp_name[g], e[1], e[2], e[3], e[4]);
        else THOR_BDSI_SN(row, sizeof row, THOR_BDSI_E_SKIP, g, thor_bdsi_grp_name[g]);
        emit(ctx, row, sizeof row);
    }
    for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p) {
        const volatile uint32_t *d = k + TBD_D + THOR_BDSI_D_WORDS * p;
        if (d[0]) THOR_BDSI_SN(row, sizeof row, THOR_BDSI_D_FMT, p, d[0] / 1000000u, d[0] % 1000000u, thor_bdsi_pkts[p].name, d[1], d[2], d[3],
                               d[4], d[5], d[6], d[7], d[8]);
        else THOR_BDSI_SN(row, sizeof row, THOR_BDSI_D_SKIP, p, thor_bdsi_pkts[p].name);
        emit(ctx, row, sizeof row);
    }
    {
        const uint32_t a = thor_bdsi_pm(k, THOR_BDSI_PKT_BEFORE), b = thor_bdsi_pm(k, THOR_BDSI_PKT_AFTER), c = thor_bdsi_pm(k, THOR_BDSI_PKT_OFF);
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI_P_FMT, a, b, c, (a >> 4) & 1u, (b >> 4) & 1u, (c >> 4) & 1u, (a >> 2) & 1u, (b >> 2) & 1u, (c >> 2) & 1u);
        emit(ctx, row, sizeof row);
    }
    for (unsigned s = 0; s < 2u; ++s) {
        const volatile uint32_t *i = k + TBD_I + THOR_BDSI_I_WORDS * s;
        if (!i[0]) continue;
        const uint32_t hz = i[3] ? (uint32_t)((uint64_t)(i[2] - i[1]) * 1000000000ull / i[3]) : 0u;
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI_I_FMT, s, i[0] / 1000u, i[0] % 1000u, i[1], i[2], i[3], hz / 1000u, hz % 1000u,
                     s == 1u && (k[TBD_FLAGS] & THOR_BDSI_F_INTF2_STOP) ? " STOPPED: TOP PATH DISTURBED" : "");
        emit(ctx, row, sizeof row);
    }
    for (unsigned s = 0; s < 2u; ++s) {
        const volatile uint32_t *t = k + TBD_T + THOR_BDSI_T_WORDS * s;
        if (!t[0]) continue;
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI_T_FMT, s, t[0] / 1000u, t[0] % 1000u, (int)t[1], t[2], t[3], t[4]);
        emit(ctx, row, sizeof row);
    }
    uint32_t v[TBDV_WORDS];
    thor_bdsi_verdict(k, v);
    THOR_BDSI_SN(row, sizeof row, THOR_BDSI_V_FMT, v[TBDV_PASS], v[TBDV_LOCK], v[TBDV_DCS], v[TBDV_PM], v[TBDV_OFF], v[TBDV_INTF], v[TBDV_TOUCH]);
    emit(ctx, row, sizeof row);
    if (k[TBD_MODE] == 7u) {
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI5_S_FMT, (int)k[TB5_STATE], k[TB5_WHY], k[TB5_BWHY], k[TB5_STEP], k[TB5_LIT_US] / 1000u, k[TB5_PA_HI],
                     k[TB5_PA_LO], k[TB5_SAMPLES], k[TB5_BAD], k[TB5_CBAD], k[TB5_HOLDS], k[TB5_TERR], k[TB5_FLAGS]);
        emit(ctx, row, sizeof row);
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI5_U_FMT, thor_bdsi5_undo(k, 0), thor_bdsi5_undo(k, 1), thor_bdsi5_undo(k, 2), thor_bdsi5_undo(k, 3),
                     thor_bdsi5_undo(k, 4), thor_bdsi5_undo(k, 5), thor_bdsi5_undo(k, 6), thor_bdsi5_undo(k, 7), thor_bdsi5_undo(k, 8),
                     thor_bdsi5_undo(k, 9), thor_bdsi5_undo(k, 10), thor_bdsi5_undo(k, 11), thor_bdsi5_undo(k, 12), thor_bdsi5_undo(k, 13),
                     thor_bdsi5_undo(k, 14), k[TB5_FL_AFTER], k[TB5_SRC_AFTER]);
        emit(ctx, row, sizeof row);
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI5_P_FMT, k[TB5_DETAIL + 1u], k[TB5_DETAIL], k[TB5_DETAIL + 3u], k[TB5_DETAIL + 2u]);
        emit(ctx, row, sizeof row);
        {   // T45 R / M rows (one call site per format: each string is in the kernel once)
            const uint32_t rn = k[TB5_RN] < THOR_BDSI5_NRAW ? k[TB5_RN] : THOR_BDSI5_NRAW;
            for (uint32_t r0 = 0; r0 < rn; r0 += THOR_BDSI5_R_PER) {
                int n = THOR_BDSI_SN(row, sizeof row, THOR_BDSI5_R_FMT, r0, rn, rn == THOR_BDSI5_RAW_CLK ? " gated" : "");
                for (uint32_t r = r0; r < r0 + THOR_BDSI5_R_PER && r < rn && n > 0 && n < (int)sizeof row; ++r)
                    n += THOR_BDSI_SN(row + n, sizeof row - (unsigned)n, THOR_BDSI5_R_VAL, k[TB5_RAW + r]);
                emit(ctx, row, sizeof row);
            }
            unsigned nbad = 0, m = 0;
            for (uint32_t r = 0; r < rn; ++r) nbad += (k[TB5_DETAIL + thor_bdsi5_raw_bit(r) / 32u] >> (thor_bdsi5_raw_bit(r) % 32u)) & 1u;
            int n = 0;
            for (uint32_t r = 0; r < rn; ++r) {
                const unsigned b = thor_bdsi5_raw_bit(r);
                if (!((k[TB5_DETAIL + b / 32u] >> (b % 32u)) & 1u)) continue;
                if (m % THOR_BDSI5_M_PER == 0u) {
                    if (m) emit(ctx, row, sizeof row);
                    n = THOR_BDSI_SN(row, sizeof row, THOR_BDSI5_M_FMT, nbad);
                }
                if (n > 0 && n < (int)sizeof row)
                    n += THOR_BDSI_SN(row + n, sizeof row - (unsigned)n, THOR_BDSI5_M_VAL, b, thor_bdsi5_raw_win(r), (unsigned)thor_bdsi5_raw_map[r][1],
                                      k[TB5_RAW + r]);
                ++m;
            }
            if (m) emit(ctx, row, sizeof row);
        }
        for (unsigned h = 0; h < 3u; ++h) {
            const volatile uint32_t *b = k + TB5_S + THOR_BDSI5_S_WORDS * h;
            if (h >= k[TB5_HOLDS]) continue;
            THOR_BDSI_SN(row, sizeof row, THOR_BDSI5_H_FMT, h, b[0], b[1], b[2], b[3], b[4], b[5], b[6]);
            emit(ctx, row, sizeof row);
        }
        if (k[TB6_MODE] == 8u || k[TB6_MODE] == 9u) {
            THOR_BDSI_SN(row, sizeof row, THOR_BDSI6_S_FMT, (int)k[TB6_STATE], k[TB6_WHY], k[TB6_REQ], k[TB6_HOOK], k[TB6_DUP], k[TB6_NOTIFIER],
                         k[TB6_UNDO_AT], k[TB6_LIT_S], k[TB6_T_LIT_MS], k[TB6_T_REQ_MS], k[TB6_T_UNDO_MS], k[TB6_SNAPS], k[TB6_KEPT], k[TB6_UNDER],
                         k[TB6_B2], k[TB6_FLUSH], k[TB6_TERR]);
            emit(ctx, row, sizeof row);
            for (unsigned i = 0; i < k[TB6_KEPT] && i < THOR_BDSI6_NROW; ++i) {
                const volatile uint32_t *e = k + TB6_ROW + THOR_BDSI6_ROW_WORDS * i;
                THOR_BDSI_SN(row, sizeof row, THOR_BDSI6_H_FMT, i, e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9]);
                emit(ctx, row, sizeof row);
            }
        }
        if (k[TBR_ON]) {
            THOR_BDSI_SN(row, sizeof row, THOR_BDSI8_FMT, k[TBR_N], k[TBR_WHY], k[TBR_ASLEEP], k[TBR_WAKES], k[TBR_T_GO_MS], k[TB6_T_LIT_MS],
                         (int)k[TB6_STATE], (int)k[TB5_STATE], k[TB5_STEP], k[TB5_TERR]);
            emit(ctx, row, sizeof row);
        }
        if (k[TB6_MODE] == 9u) {
            const volatile uint32_t *b = k + TB7;
            THOR_BDSI_SN(row, sizeof row, THOR_BDSI7_FMT, (int)b[B7W_STATE], b[B7W_WHY], b[B7W_BLITS], b[B7W_SKIP], b[B7W_PART], b[B7W_LAST_US],
                         b[B7W_MAX_US], b[B7W_CLEAN_US], b[B7W_CERR], b[B7W_FNV], b[B7W_FNV_AT], b[B7W_SEEN], b[B7W_T_FIRST_MS],
                         b[B7W_T_STOP_MS], b[B7W_STOP_WAIT_MS], b[B7W_WAIT_SECOND]);
            emit(ctx, row, sizeof row);
            // T54: the blit's load and the phases of its longest blit (ThorBmem.h B7W_*)
            THOR_BDSI_SN(row, sizeof row, THOR_BDSI7_P_FMT, b[B7W_DIRTY], b[B7W_NOOP], b[B7W_PX_HI], b[B7W_PX_LO], b[B7W_SUM_US], b[B7W_MAX_US], b[B7W_MAX_COPY],
                         b[B7W_MAX_CLEAN], b[B7W_MAX_TILE], b[B7W_MAX_ROWS], b[B7W_MAX_WAIT], b[B7W_SLEEP_OVER]);
            emit(ctx, row, sizeof row);
            THOR_BDSI_SN(row, sizeof row, THOR_BDSI7_E_FMT, b[B7W_HZ], b[B7W_MIN_US], b[B7W_EVENT], b[B7W_WAKES], b[B7W_TMOS], b[B7W_MAX_LAT], b[B7W_PRI]);
            emit(ctx, row, sizeof row);
        }
    }
    if (k[TBD_MODE] != 6u && k[TBD_MODE] != 7u) return;
    if (k[TBD_MODE] == 6u) {
    THOR_BDSI_SN(row, sizeof row, THOR_BDSI4_S_FMT, (int)k[TB4_STATE], k[TB4_FLAGS], k[TB4_NEXT], k[TB4_FAIL], k[TB4_TFAIL], k[TB4_HOLDS], k[TB4_LIT_MS],
                 k[TB4_PRE_WHY]);
    emit(ctx, row, sizeof row);
    }
    for (unsigned r = 0; r < 2u; ++r) {
        const volatile uint32_t *e = k + TB4_R + THOR_BDSI4_R_WORDS * r;
        if (!e[0]) continue;
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI4_R_FMT, r, e[0] / 1000000u, e[0] % 1000000u, e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9], e[10]);
        emit(ctx, row, sizeof row);
    }
    for (unsigned p = 0; p < THOR_BDSI4_ND; ++p) {
        const volatile uint32_t *d = k + TB4_D + THOR_BDSI_D_WORDS * p;
        const char *name = thor_bdsi4_pkts[p < 4u ? p : p < 7u ? THOR_BDSI4_PKT_RD : p - 3u].name;
        if (d[0]) THOR_BDSI_SN(row, sizeof row, THOR_BDSI4_D_FMT, p, d[0] / 1000000u, d[0] % 1000000u, name, d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8]);
        else THOR_BDSI_SN(row, sizeof row, THOR_BDSI4_D_SKIP, p, name);
        emit(ctx, row, sizeof row);
    }
    for (unsigned h = 0; h < 3u; ++h) {
        const volatile uint32_t *x = k + TB4_H + THOR_BDSI4_H_WORDS * h;
        if (!x[TB4H_T]) continue;
        const uint32_t r1 = thor_bdsi_rate(x[TB4H_F1A], x[TB4H_F1B], x[TB4H_US]), r2 = thor_bdsi_rate(x[TB4H_F2A], x[TB4H_F2B], x[TB4H_US]);
        THOR_BDSI_SN(row, sizeof row, THOR_BDSI4_H_FMT, h, x[TB4H_T] / 1000000u, x[TB4H_T] % 1000000u, x[TB4H_F1A], x[TB4H_F1B], x[TB4H_F2A],
                     x[TB4H_F2B], x[TB4H_US], r1 / 1000u, r1 % 1000u, r2 / 1000u, r2 % 1000u, x[TB4H_FIFO], x[TB4H_ACK], x[TB4H_TO], x[TB4H_PHY],
                     x[TB4H_ST1], (k[TB4_D + THOR_BDSI_D_WORDS * (4u + h) + THOR_BDSI_DR_RDBK] >> 16) & 0xffu, k[thor_bdsi_touch_at(2u + h) + 2u],
                     k[thor_bdsi_touch_at(2u + h) + 3u], x[TB4H_WHY]);
        emit(ctx, row, sizeof row);
    }
    if (k[TBD_MODE] != 6u) return;
    uint32_t w[TB4V_WORDS];
    thor_bdsi4_verdict(k, w);
    THOR_BDSI_SN(row, sizeof row, THOR_BDSI4_V_FMT, w[TB4V_PASS], w[TB4V_DCS], w[TB4V_PM], w[TB4V_HZ1], w[TB4V_INTF2], w[TB4V_ERR], w[TB4V_TOUCH],
                 w[TB4V_OFF], w[TB4V_LIT]);
    emit(ctx, row, sizeof row);
}
#endif
#endif
