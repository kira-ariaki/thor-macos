// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor display hardware as macOS inherits it, thor-bdisp=1 and 2 (ThorBdisp.cpp; =2 adds round B2, ThorBpwr.h): the pure part. Read-only by construction: the window
// table (every window mapped kIOMapReadOnly), the register span table, the clock gates that decide which spans may be read, the
// snapshot driver over a read callback, the apps-SMMU walk for the MDP stream, the verdict (who drives the top screen, what is free for
// the bottom one, SMMU bypass, refresh rate), the native_thor_bdisp[] layout and the [thor bdisp] rows. No kernel headers, no device
// access. Host-tested by ThorBdispTests.cpp. C and C++ (BootLog.c includes it with THOR_BDISP_ROWS for the row writer).
// Approval: the device owner 2026-12-17 Q6-1 (docs/thor-bottom-display-plan.md, round B1): the first read-only access to DPU/DSI/DISPCC under
// macOS. Nothing here or in ThorBdisp.cpp stores to a device register (gate5: tools/thor-bdisp-no-write.py).
// Sources:
//   PLAN = projects/s9-unixnu/docs/thor-bottom-display-plan.md sections 1.4, 1.5, 2, 4 (B1).
//   B0   = hw/thor/probe2/btmdisp/linux-btmdisp-ON-probe-btm4-20261217.txt (Armada, bottom lit: msm kms devcoredump), -raw4.txt (bottom
//          off), linux-btmdisp-ON-clk-20261217.txt (clk_summary lit).
//   DT   = hw/thor/thor-live.dts: mdss 0xae00000 iommus <&apps_smmu 0x1c00 0x2> :3512-3524; mdp 0xae01000 len 0x8f000 :3533; dsi0
//          0xae94000 :3670 (clocks byte/byte_intf/pixel/core/iface=disp_cc 2 (mdss_ahb)/bus); phy0 0xae95000 (+0x200 lane, +0x500 pll)
//          :3756; dsi1 0xae96000, phy1 0xae97000; dispcc 0xaf00000 len 0x20000 :3852; apps_smmu 0x15000000 len 0x100000 :5701.
//   DCC  = ref/thor-bottom/dispcc-sm8550.c (CBCRs pclk0 0x8004 pclk1 0x8008 mdp 0x800c mdp_lut 0x8018 vsync 0x8024 byte0 0x8028
//          byte0_intf 0x802c byte1 0x8030 byte1_intf 0x8034 esc0 0x8038 esc1 0x803c ahb 0x80a4; RCGs pclk0 0x80a8 pclk1 0x80c0 mdp
//          0x80d8 vsync 0x80f0 byte0 0x8108 byte1 0x8124 esc0 0x8140 esc1 0x8158 ahb 0x82e8; dividers 0x8120 0x813c; mdss_gdsc 0x9000).
//   GCC  = ref/pogo/gcc-sm8550.c critical CBCRs GCC_DISP_AHB 0x27004 (dispcc's own interface clock), GCC_DISP_XO 0x27018;
//          gcc_disp_hf_axi 0x2700c (BRANCH_HALT_SKIP, logged only).
//   DSI  = ref/thor-bottom/dsi.xml + dsi_host.c:2046 (controller registers sit at base + 4: CTRL 0x004, STATUS0 0x008, CLK_STATUS
//          0x120, VERSION 0x1f4, VID_CFG0 0x010, CMD_CFG0 0x040, compression 0x2a0/0x2a8); dsi_cfg.c sm8550: bus clocks "iface" + "bus".
//   PHY  = linux dsi_phy_7nm.xml (CMN CTRL_0 0x24 bit 5 PLL_SHUTDOWNB, PHY_STATUS 0x140; PLL COMMON_STATUS_ONE 0x1b0 bit 0 lock,
//          DECIMAL/FRAC_DIV_START_1 0xe0..0xec); dsi_phy.c msm_dsi_phy_snapshot: "Do not try accessing PLL registers if it is switched
//          off" (B0 -raw4 has no dsi0_pll block for that reason).
//   DPU  = ref/linux-dpu/dpu_9_0_sm8550.h (CTL 0x15000 + 0x1000 n, VIG0 0x4000, DMA0..3 0x24000 + 0x2000 n, INTF 0x34000 + 0x1000 n,
//          LM 0x44000 + 0x1000 n, DSC 0x80000/0x81000 enc +0x100/+0x200 ctl +0xf00/+0xf80); dpu_hw_ctl.c (TOP 0x14 bit 17 cmd, FLUSH 0x18,
//          INTF_ACTIVE 0xf4, FETCH_PIPE_ACTIVE 0xfc: VIG0..3 bits 16..19, DMA0..5 bits 0..5; DSC_ACTIVE 0xe8; LAYER(lm) 0x4 lm, LM_5 0x24);
//          dpu_hw_intf.c (TIMING_ENGINE_EN 0x000 on DPU 9: B0 intf_1 lit reads 1 there; FRAME_COUNT 0xac, LINE_COUNT 0xb0, MUX 0x25c,
//          AUTOREFRESH 0x2b4).
//   SMMU = ARM SMMUv2 / MMU-500: sCR0 0x0 (bit 10 USFCFG, bit 3 EXIDENABLE), IDR0 0x20 (NUMSMRG 7:0), IDR1 0x24 (NUMCB 7:0, NUMPAGENDXB
//          30:28, PAGESIZE 31), SMR 0x800 + 4 n (VALID 31, MASK 30:16, ID 14:0), S2CR 0xc00 + 4 n (TYPE 17:16: 0 translate, 1 bypass,
//          2 fault; CBNDX 7:0; EXIDVALID 10), GR1 CBAR 0x1000 + 4 n, CBA2R 0x1800 + 4 n; bank n at (2^(NUMPAGENDXB+1) + n) pages: SCTLR
//          0x0 (M bit 0), TTBR0 0x20, TCR 0x30, FSR 0x58. Same walk as NativeUfs.cpp's dpu=2 reader (S9U measured SCTLR 0xe0, M clear).
#ifndef THOR_BDISP_H
#define THOR_BDISP_H
#include <stdint.h>
// BootLog.c defines this as a __DATA_CONST section so the tables stay out of the prelinked __TEXT budget (BL_FMT's reason).
#ifndef THOR_BDISP_CONST
#define THOR_BDISP_CONST
#endif

// ---- Windows: every one mapped read-only. ----
enum {THOR_BDISP_W_GCC, THOR_BDISP_W_DISPCC, THOR_BDISP_W_MDP, THOR_BDISP_W_DSI0, THOR_BDISP_W_PHY0, THOR_BDISP_W_DSI1, THOR_BDISP_W_PHY1,
      THOR_BDISP_W_SMMU, THOR_BDISP_NFIXED, THOR_BDISP_W_CB = THOR_BDISP_NFIXED, THOR_BDISP_NWIN};
static const uint64_t thor_bdisp_win_phys[THOR_BDISP_NFIXED] THOR_BDISP_CONST = {
    0x00127000ULL, 0x0af08000ULL, 0x0ae01000ULL, 0x0ae94000ULL, 0x0ae95000ULL, 0x0ae96000ULL, 0x0ae97000ULL, 0x15000000ULL};
static const uint32_t thor_bdisp_win_bytes[THOR_BDISP_NFIXED] THOR_BDISP_CONST = {0x1000u, 0x1000u, 0x8f000u, 0x1000u, 0x1000u, 0x1000u, 0x1000u, 0x2000u};
// The context bank page of the apps SMMU (window W_CB) is computed from IDR1 and the bank: inside apps_smmu's DT range, above the global
// space, 4 KiB pages only. 0: not mapped.
#define THOR_BDISP_SMMU_BASE 0x15000000ULL
#define THOR_BDISP_SMMU_BYTES 0x100000ULL
static inline uint64_t thor_bdisp_cb_phys(uint32_t idr1, uint32_t bank) {
    if (idr1 & 0x80000000u) return 0;                                   // 64 KiB pages: not handled
    const uint32_t pages = 1u << (((idr1 >> 28) & 7u) + 1u), banks = idr1 & 0xffu;
    if (bank >= banks) return 0;
    const uint64_t off = (uint64_t)(pages + bank) * 0x1000u;
    if (off < 0x2000u || off + 0x1000u > THOR_BDISP_SMMU_BYTES) return 0;
    return THOR_BDISP_SMMU_BASE + off;
}

// ---- Register spans (physical address, words, gate class). Snapshot order = table order: each class's gate depends only on classes
// read before it. ----
enum {THOR_BDISP_C_GCC, THOR_BDISP_C_DISPCC, THOR_BDISP_C_DSI0, THOR_BDISP_C_PHY0, THOR_BDISP_C_PLL0, THOR_BDISP_C_DSI1, THOR_BDISP_C_PHY1,
      THOR_BDISP_C_PLL1, THOR_BDISP_C_MDP, THOR_BDISP_NCLASS};
struct thor_bdisp_span {uint32_t phys; uint8_t words, cls;};
#define THOR_BDISP_NSPANS 120u
static const struct thor_bdisp_span thor_bdisp_spans[THOR_BDISP_NSPANS] THOR_BDISP_CONST = {
    {0x00127004u,  6u, THOR_BDISP_C_GCC},      // gcc disp_ahb 0x27004, (0x27008), hf_axi 0x2700c, .., xo 0x27018
    {0x0af08004u,  3u, THOR_BDISP_C_DISPCC},   // CBCR pclk0 pclk1 mdp
    {0x0af08018u,  1u, THOR_BDISP_C_DISPCC},   // CBCR mdp_lut
    {0x0af08024u,  7u, THOR_BDISP_C_DISPCC},   // CBCR vsync byte0 byte0_intf byte1 byte1_intf esc0 esc1
    {0x0af080a4u,  1u, THOR_BDISP_C_DISPCC},   // CBCR ahb (the DSI/PHY/MDP interface clock)
    {0x0af080a8u,  5u, THOR_BDISP_C_DISPCC},   // RCG pclk0 CMD CFG M N D
    {0x0af080c0u,  5u, THOR_BDISP_C_DISPCC},   // RCG pclk1 CMD CFG M N D
    {0x0af080d8u,  2u, THOR_BDISP_C_DISPCC},   // RCG mdp CMD CFG
    {0x0af080f0u,  2u, THOR_BDISP_C_DISPCC},   // RCG vsync CMD CFG
    {0x0af08108u,  2u, THOR_BDISP_C_DISPCC},   // RCG byte0 CMD CFG
    {0x0af08120u,  1u, THOR_BDISP_C_DISPCC},   // byte0_div
    {0x0af08124u,  2u, THOR_BDISP_C_DISPCC},   // RCG byte1 CMD CFG
    {0x0af0813cu,  1u, THOR_BDISP_C_DISPCC},   // byte1_div
    {0x0af08140u,  2u, THOR_BDISP_C_DISPCC},   // RCG esc0 CMD CFG
    {0x0af08158u,  2u, THOR_BDISP_C_DISPCC},   // RCG esc1 CMD CFG
    {0x0af082e8u,  2u, THOR_BDISP_C_DISPCC},   // RCG ahb CMD CFG
    {0x0ae94000u, 27u, THOR_BDISP_C_DSI0},     // 6G_HW_VERSION, CTRL STATUS0 FIFO VID_CFG0 .. CMD_CFG0/1 .. ACK_ERR_STATUS
    {0x0ae940a8u, 10u, THOR_BDISP_C_DSI0},     // LANE_STATUS LANE_CTRL .. EOT_PACKET_CTRL
    {0x0ae9410cu,  6u, THOR_BDISP_C_DSI0},     // ERR_INT_MASK0 INTR_CTRL .. RESET CLK_CTRL CLK_STATUS
    {0x0ae941b8u,  1u, THOR_BDISP_C_DSI0},     // CMD_MODE_MDP_CTRL2
    {0x0ae941f4u,  1u, THOR_BDISP_C_DSI0},     // VERSION
    {0x0ae942a0u,  4u, THOR_BDISP_C_DSI0},     // VIDEO / COMMAND(2)_COMPRESSION_MODE_CTRL
    {0x0ae95000u, 17u, THOR_BDISP_C_PHY0},     // CMN REVISION_ID0..3 CLK_CFG0/1 GLBL RBUF VREG CTRL_0..3 LANE_CFG PLL_CNTRL DPHY_SOT
    {0x0ae950a0u, 20u, THOR_BDISP_C_PHY0},     // CMN LANE_CTRL0..4 TIMING_CTRL_0..13 HSTX_STR_CTRL_0
    {0x0ae95140u,  4u, THOR_BDISP_C_PHY0},     // CMN PHY_STATUS .. LANE_STATUS0/1
    {0x0ae95528u,  1u, THOR_BDISP_C_PLL0},     // PLL SYSTEM_MUXES
    {0x0ae955a8u,  1u, THOR_BDISP_C_PLL0},     // PLL OUTDIV
    {0x0ae955ccu,  9u, THOR_BDISP_C_PLL0},     // PLL DECIMAL_DIV_START, FRAC_DIV_START_*, DEC_FRAC_MUXES, *_1
    {0x0ae95650u,  4u, THOR_BDISP_C_PLL0},     // PLL OUTDIV_RATE, LOCKDET_RATE_1/2
    {0x0ae9569cu,  8u, THOR_BDISP_C_PLL0},     // PLL CLOCK_INVERTERS .. COMMON_STATUS_ONE (lock bit 0) / TWO
    {0x0ae96000u, 27u, THOR_BDISP_C_DSI1},
    {0x0ae960a8u, 10u, THOR_BDISP_C_DSI1},
    {0x0ae9610cu,  6u, THOR_BDISP_C_DSI1},
    {0x0ae961b8u,  1u, THOR_BDISP_C_DSI1},
    {0x0ae961f4u,  1u, THOR_BDISP_C_DSI1},
    {0x0ae962a0u,  4u, THOR_BDISP_C_DSI1},
    {0x0ae97000u, 17u, THOR_BDISP_C_PHY1},
    {0x0ae970a0u, 20u, THOR_BDISP_C_PHY1},
    {0x0ae97140u,  4u, THOR_BDISP_C_PHY1},
    {0x0ae97528u,  1u, THOR_BDISP_C_PLL1},
    {0x0ae975a8u,  1u, THOR_BDISP_C_PLL1},
    {0x0ae975ccu,  9u, THOR_BDISP_C_PLL1},
    {0x0ae97650u,  4u, THOR_BDISP_C_PLL1},
    {0x0ae9769cu,  8u, THOR_BDISP_C_PLL1},
    {0x0ae01000u,  8u, THOR_BDISP_C_MDP},      // top: HW_VERSION ..
    {0x0ae012b0u,  4u, THOR_BDISP_C_MDP},      // top: 0x2b0..0x2bc clock control
    {0x0ae05000u, 20u, THOR_BDISP_C_MDP},      // VIG0 SRC_SIZE SRC_XY OUT_SIZE OUT_XY SRC0..3_ADDR YSTRIDE0/1 FORMAT .. FETCH_CONFIG
    {0x0ae05060u,  8u, THOR_BDISP_C_MDP},      // VIG0 DANGER/SAFE/CREQ LUT QOS ADDR_SW_STATUS
    {0x0ae05330u,  4u, THOR_BDISP_C_MDP},      // VIG0 CLK_CTRL
    {0x0ae16000u, 10u, THOR_BDISP_C_MDP},      // CTL_0 LAYER(LM0..4) TOP FLUSH START . LAYER(LM5)
    {0x0ae16040u,  6u, THOR_BDISP_C_MDP},      // CTL_0 LAYER_EXT
    {0x0ae16070u,  6u, THOR_BDISP_C_MDP},      // CTL_0 LAYER_EXT2
    {0x0ae160a0u, 24u, THOR_BDISP_C_MDP},      // CTL_0 LAYER_EXT3/4 PREPARE .. MERGE_3D DSC WB CWB INTF CDM FETCH_PIPE ACTIVE
    {0x0ae16110u,  1u, THOR_BDISP_C_MDP},      // CTL_0 INTF_FLUSH
    {0x0ae1612cu,  3u, THOR_BDISP_C_MDP},      // CTL_0 PIPE_ACTIVE LAYER_ACTIVE INTF_MASTER
    {0x0ae17000u, 10u, THOR_BDISP_C_MDP},      // CTL_1 ..
    {0x0ae17040u,  6u, THOR_BDISP_C_MDP},
    {0x0ae17070u,  6u, THOR_BDISP_C_MDP},
    {0x0ae170a0u, 24u, THOR_BDISP_C_MDP},
    {0x0ae17110u,  1u, THOR_BDISP_C_MDP},
    {0x0ae1712cu,  3u, THOR_BDISP_C_MDP},
    {0x0ae18000u, 10u, THOR_BDISP_C_MDP},      // CTL_2 ..
    {0x0ae18040u,  6u, THOR_BDISP_C_MDP},
    {0x0ae18070u,  6u, THOR_BDISP_C_MDP},
    {0x0ae180a0u, 24u, THOR_BDISP_C_MDP},
    {0x0ae18110u,  1u, THOR_BDISP_C_MDP},
    {0x0ae1812cu,  3u, THOR_BDISP_C_MDP},
    {0x0ae19000u, 10u, THOR_BDISP_C_MDP},      // CTL_3 ..
    {0x0ae19040u,  6u, THOR_BDISP_C_MDP},
    {0x0ae19070u,  6u, THOR_BDISP_C_MDP},
    {0x0ae190a0u, 24u, THOR_BDISP_C_MDP},
    {0x0ae19110u,  1u, THOR_BDISP_C_MDP},
    {0x0ae1912cu,  3u, THOR_BDISP_C_MDP},
    {0x0ae1a000u, 10u, THOR_BDISP_C_MDP},      // CTL_4 ..
    {0x0ae1a040u,  6u, THOR_BDISP_C_MDP},
    {0x0ae1a070u,  6u, THOR_BDISP_C_MDP},
    {0x0ae1a0a0u, 24u, THOR_BDISP_C_MDP},
    {0x0ae1a110u,  1u, THOR_BDISP_C_MDP},
    {0x0ae1a12cu,  3u, THOR_BDISP_C_MDP},
    {0x0ae1b000u, 10u, THOR_BDISP_C_MDP},      // CTL_5 ..
    {0x0ae1b040u,  6u, THOR_BDISP_C_MDP},
    {0x0ae1b070u,  6u, THOR_BDISP_C_MDP},
    {0x0ae1b0a0u, 24u, THOR_BDISP_C_MDP},
    {0x0ae1b110u,  1u, THOR_BDISP_C_MDP},
    {0x0ae1b12cu,  3u, THOR_BDISP_C_MDP},
    {0x0ae25000u, 20u, THOR_BDISP_C_MDP},      // DMA0 (sspp_8) as VIG0
    {0x0ae25060u,  8u, THOR_BDISP_C_MDP},
    {0x0ae25330u,  4u, THOR_BDISP_C_MDP},
    {0x0ae27000u, 20u, THOR_BDISP_C_MDP},      // DMA1 (sspp_9)
    {0x0ae27060u,  8u, THOR_BDISP_C_MDP},
    {0x0ae27330u,  4u, THOR_BDISP_C_MDP},
    {0x0ae29000u, 20u, THOR_BDISP_C_MDP},      // DMA2 (sspp_10)
    {0x0ae29060u,  8u, THOR_BDISP_C_MDP},
    {0x0ae29330u,  4u, THOR_BDISP_C_MDP},
    {0x0ae2b000u, 20u, THOR_BDISP_C_MDP},      // DMA3 (sspp_11)
    {0x0ae2b060u,  8u, THOR_BDISP_C_MDP},
    {0x0ae2b330u,  4u, THOR_BDISP_C_MDP},
    {0x0ae36000u, 28u, THOR_BDISP_C_MDP},      // INTF_1 TIMING_ENGINE_EN CONFIG HSYNC_CTL VSYNC_PERIOD .. CONFIG2 DATA_HCTL
    {0x0ae36084u, 13u, THOR_BDISP_C_MDP},      // INTF_1 CMD_MODE_TRIGGER_EN .. PANEL_FORMAT .. FRAME_LINE_COUNT_EN FRAME_COUNT LINE_COUNT
    {0x0ae36170u,  6u, THOR_BDISP_C_MDP},      // INTF_1 PROG_FETCH_START .. MISR_CTRL MISR_SIGNATURE
    {0x0ae3625cu,  5u, THOR_BDISP_C_MDP},      // INTF_1 MUX .. STATUS
    {0x0ae36280u, 14u, THOR_BDISP_C_MDP},      // INTF_1 TEAR_MDP_VSYNC_SEL .. TEAR_LINE_COUNT AUTOREFRESH_CONFIG
    {0x0ae37000u, 28u, THOR_BDISP_C_MDP},      // INTF_2 ..
    {0x0ae37084u, 13u, THOR_BDISP_C_MDP},
    {0x0ae37170u,  6u, THOR_BDISP_C_MDP},
    {0x0ae3725cu,  5u, THOR_BDISP_C_MDP},
    {0x0ae37280u, 14u, THOR_BDISP_C_MDP},
    {0x0ae45000u, 24u, THOR_BDISP_C_MDP},      // LM_0 OP_MODE OUT_SIZE BORDER .. BLEND stages 0..2
    {0x0ae46000u, 24u, THOR_BDISP_C_MDP},      // LM_1
    {0x0ae47000u, 24u, THOR_BDISP_C_MDP},      // LM_2
    {0x0ae81000u,  1u, THOR_BDISP_C_MDP},      // DCE_0 (DSC_0/1) common
    {0x0ae81100u, 16u, THOR_BDISP_C_MDP},      // DSC_0 enc
    {0x0ae81200u, 16u, THOR_BDISP_C_MDP},      // DSC_1 enc
    {0x0ae81f00u,  4u, THOR_BDISP_C_MDP},      // DSC_0 ctl
    {0x0ae81f80u,  4u, THOR_BDISP_C_MDP},      // DSC_1 ctl
    {0x0ae82000u,  1u, THOR_BDISP_C_MDP},      // DCE_1 (DSC_2/3) common
    {0x0ae82100u,  4u, THOR_BDISP_C_MDP},      // DSC_2 enc
    {0x0ae82200u,  4u, THOR_BDISP_C_MDP},      // DSC_3 enc
    {0x0ae82f00u,  4u, THOR_BDISP_C_MDP},      // DSC_2 ctl
    {0x0ae82f80u,  4u, THOR_BDISP_C_MDP},      // DSC_3 ctl
};
#define THOR_BDISP_NWORDS 1004u
static inline unsigned thor_bdisp_class_win(unsigned cls) {
    static const uint8_t w[THOR_BDISP_NCLASS] THOR_BDISP_CONST = {THOR_BDISP_W_GCC, THOR_BDISP_W_DISPCC, THOR_BDISP_W_DSI0, THOR_BDISP_W_PHY0, THOR_BDISP_W_PHY0,
                                                 THOR_BDISP_W_DSI1, THOR_BDISP_W_PHY1, THOR_BDISP_W_PHY1, THOR_BDISP_W_MDP};
    return cls < THOR_BDISP_NCLASS ? (unsigned)w[cls] : (unsigned)THOR_BDISP_NWIN;
}
// The window holding a physical word, or THOR_BDISP_NWIN. *off: its offset in the window.
static inline unsigned thor_bdisp_win_of(uint64_t phys, uint32_t *off) {
    for (unsigned w = 0; w < THOR_BDISP_NFIXED; ++w)
        if (phys >= thor_bdisp_win_phys[w] && phys + 4u <= thor_bdisp_win_phys[w] + thor_bdisp_win_bytes[w] && !(phys & 3u)) {
            if (off) *off = (uint32_t)(phys - thor_bdisp_win_phys[w]);
            return w;
        }
    return THOR_BDISP_NWIN;
}

// ---- Clock gates (bits of TDS_GATES). An unclocked read can hang the bus, so a class is read only when its gate is set.
// GCC is always readable. dispcc's own interface clock is gcc disp_ahb (critical, hardware-gated: on S9U, same SoC, UEFI round db56 read
// it CLK_OFF while dispcc answered, and db62 read the 0xaf08xxx page safely at every driver mark, hw/sdam/BS57-RESULT.md:559,598), so
// dispcc is read when that CBCR has CLK_OFF clear or EN set. The DSI/PHY register clock is dispcc mdss_ahb ("iface"; DCC gives it no
// hwcg). DSI0/PHY0 and DSI1/PHY1 only with dispcc read and mdss_ahb CLK_OFF clear: measured, never assumed. A PLL only when its PHY's
// CMN CTRL_0 PLL_SHUTDOWNB is set (msm_dsi_phy_snapshot reads the PLL only when pll_on). MDP: with dispcc read, mdss_ahb and mdp CBCR
// CLK_OFF clear; with dispcc not readable, read anyway, because the console scanout is fetching through it (G_ASSUMED; the task's rule
// for the blocks the GOP scanout uses). mdss_gdsc and the dispcc PLLs are not read (S9U UEFI db61 hung on a set that included them,
// BS57-RESULT.md:593-594).
#define THOR_BDISP_CLK_OFF 0x80000000u
#define THOR_BDISP_CBCR_EN 0x1u
#define THOR_BDISP_G_DISPCC 0x001u  // gcc disp_ahb CBCR (0x127004) CLK_OFF clear or EN set
#define THOR_BDISP_G_AHB 0x002u     // dispcc mdss_ahb CBCR (0xaf080a4) CLK_OFF clear
#define THOR_BDISP_G_MDPCLK 0x004u  // dispcc mdp CBCR (0xaf0800c) CLK_OFF clear
#define THOR_BDISP_G_MDP 0x008u     // MDP read
#define THOR_BDISP_G_DSI0 0x010u    // DSI0/PHY0 read: G_DISPCC and G_AHB, both measured
#define THOR_BDISP_G_PLL0 0x020u    // PLL0 read: G_DSI0 and PHY0 CMN CTRL_0 PLL_SHUTDOWNB (bit 5)
#define THOR_BDISP_G_PLL1 0x040u    // PLL1 read: G_DSI1 and PHY1 CMN CTRL_0 PLL_SHUTDOWNB
#define THOR_BDISP_G_ASSUMED 0x080u // G_MDP from the running console scanout (dispcc not readable)
#define THOR_BDISP_G_DSI1 0x100u    // DSI1/PHY1 read
#define THOR_BDISP_PHY_CTRL0 0x24u
#define THOR_BDISP_PLL_SHUTDOWNB 0x20u
#define THOR_BDISP_GCC_DISP_AHB 0x00127004u
#define THOR_BDISP_DCC_AHB 0x0af080a4u
#define THOR_BDISP_DCC_MDP 0x0af0800cu
#define THOR_BDISP_PHY0_CTRL0 (0x0ae95000u + THOR_BDISP_PHY_CTRL0)
#define THOR_BDISP_PHY1_CTRL0 (0x0ae97000u + THOR_BDISP_PHY_CTRL0)
// Per span state in a snapshot.
enum {THOR_BDISP_S_NONE, THOR_BDISP_S_READ, THOR_BDISP_S_CLKOFF, THOR_BDISP_S_PLLOFF, THOR_BDISP_S_NOWIN};
static inline int thor_bdisp_class_ok(unsigned cls, uint32_t gates) {
    switch (cls) {
    case THOR_BDISP_C_GCC: return 1;
    case THOR_BDISP_C_DISPCC: return (gates & THOR_BDISP_G_DISPCC) != 0;
    case THOR_BDISP_C_DSI0: case THOR_BDISP_C_PHY0: return (gates & THOR_BDISP_G_DSI0) != 0;
    case THOR_BDISP_C_DSI1: case THOR_BDISP_C_PHY1: return (gates & THOR_BDISP_G_DSI1) != 0;
    case THOR_BDISP_C_PLL0: return (gates & THOR_BDISP_G_PLL0) != 0;
    case THOR_BDISP_C_PLL1: return (gates & THOR_BDISP_G_PLL1) != 0;
    case THOR_BDISP_C_MDP: return (gates & THOR_BDISP_G_MDP) != 0;
    default: return 0;
    }
}
static inline int thor_bdisp_branch_on(uint32_t cbcr) {return !(cbcr & THOR_BDISP_CLK_OFF);}
static inline int thor_bdisp_gcc_ahb_ok(uint32_t cbcr) {return thor_bdisp_branch_on(cbcr) || (cbcr & THOR_BDISP_CBCR_EN);}
// The word for phys in a snapshot (words in table order), or 0 with *ok 0 when its span was not read.
static inline uint32_t thor_bdisp_get(const uint32_t *words, const uint8_t *state, uint32_t phys, int *ok) {
    unsigned at = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
        const struct thor_bdisp_span *p = &thor_bdisp_spans[s];
        if (phys >= p->phys && phys < p->phys + 4u * p->words && !(phys & 3u)) {
            if (state[s] != THOR_BDISP_S_READ) break;
            if (ok) *ok = 1;
            return words[at + (phys - p->phys) / 4u];
        }
        at += p->words;
    }
    if (ok) *ok = 0;
    return 0;
}
// Gates from what has been read so far (classes not read yet count as unread, so they open nothing; G_ASSUMED needs the GCC word read).
static inline uint32_t thor_bdisp_gates(const uint32_t *words, const uint8_t *state) {
    uint32_t g = 0;
    int ok = 0, okA = 0, okM = 0, ok0 = 0, ok1 = 0;
    const uint32_t gcc = thor_bdisp_get(words, state, THOR_BDISP_GCC_DISP_AHB, &ok);
    if (!ok) return 0;
    if (!thor_bdisp_gcc_ahb_ok(gcc)) g = THOR_BDISP_G_MDP | THOR_BDISP_G_ASSUMED;
    else {
        g |= THOR_BDISP_G_DISPCC;
        const uint32_t ahb = thor_bdisp_get(words, state, THOR_BDISP_DCC_AHB, &okA), mdp = thor_bdisp_get(words, state, THOR_BDISP_DCC_MDP, &okM);
        if (okA && thor_bdisp_branch_on(ahb)) g |= THOR_BDISP_G_AHB | THOR_BDISP_G_DSI0 | THOR_BDISP_G_DSI1;
        if (okM && thor_bdisp_branch_on(mdp)) g |= THOR_BDISP_G_MDPCLK;
        if ((g & THOR_BDISP_G_AHB) && (g & THOR_BDISP_G_MDPCLK)) g |= THOR_BDISP_G_MDP;
    }
    const uint32_t c0 = thor_bdisp_get(words, state, THOR_BDISP_PHY0_CTRL0, &ok0), c1 = thor_bdisp_get(words, state, THOR_BDISP_PHY1_CTRL0, &ok1);
    if ((g & THOR_BDISP_G_DSI0) && ok0 && (c0 & THOR_BDISP_PLL_SHUTDOWNB)) g |= THOR_BDISP_G_PLL0;
    if ((g & THOR_BDISP_G_DSI1) && ok1 && (c1 & THOR_BDISP_PLL_SHUTDOWNB)) g |= THOR_BDISP_G_PLL1;
    return g;
}
// One snapshot through rd (a 32-bit read of a physical word; ThorBdisp.cpp: a load from a read-only window). Spans in table order; a
// class's gate is computed from the words read before it, and rd is never called for a span whose class gate is clear. Returns the final
// gates; words[] in table order (0 where not read), state[] per span, *nread words read.
typedef uint32_t (*thor_bdisp_rd_fn)(void *ctx, uint32_t phys, int *ok);
static inline uint32_t thor_bdisp_snapshot(thor_bdisp_rd_fn rd, void *ctx, uint32_t *words, uint8_t *state, uint32_t *nread) {
    unsigned at = 0, cls = THOR_BDISP_NCLASS;
    uint32_t gates = 0, n = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) state[s] = THOR_BDISP_S_NONE;
    for (unsigned i = 0; i < THOR_BDISP_NWORDS; ++i) words[i] = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
        const struct thor_bdisp_span *p = &thor_bdisp_spans[s];
        if (p->cls != cls) {cls = p->cls; gates = thor_bdisp_gates(words, state);}
        if (!thor_bdisp_class_ok(p->cls, gates)) {
            const int pll = p->cls == THOR_BDISP_C_PLL0 || p->cls == THOR_BDISP_C_PLL1;
            const int phyRead = thor_bdisp_class_ok(p->cls == THOR_BDISP_C_PLL0 ? THOR_BDISP_C_PHY0 : THOR_BDISP_C_PHY1, gates);
            state[s] = pll && phyRead ? THOR_BDISP_S_PLLOFF : THOR_BDISP_S_CLKOFF;
            at += p->words;
            continue;
        }
        int all = 1;
        for (unsigned i = 0; i < p->words; ++i) {
            int ok = 0;
            const uint32_t v = rd(ctx, p->phys + 4u * i, &ok);
            words[at + i] = ok ? v : 0u;
            if (!ok) all = 0;
        }
        if (all) {state[s] = THOR_BDISP_S_READ; n += p->words;}
        else {state[s] = THOR_BDISP_S_NOWIN; for (unsigned i = 0; i < p->words; ++i) words[at + i] = 0;}
        at += p->words;
    }
    if (nread) *nread = n;
    return thor_bdisp_gates(words, state);
}

// ---- Apps SMMU walk for the MDP stream (iommus <&apps_smmu 0x1c00 0x2>: SIDs 0x1c00 and 0x1c02). ----
#define THOR_BDISP_SID0 0x1c00u
#define THOR_BDISP_SID1 0x1c02u
#define THOR_BDISP_SMR_MAX 128u
enum {TSM_SCR0, TSM_IDR0, TSM_IDR1, TSM_NSMR, TSM_VALID,
      TSM_M0, TSM_SMR0, TSM_S2CR0, TSM_M1, TSM_SMR1, TSM_S2CR1,   // M: group index | 0x8000 matched (0 none) for SID0 / SID1
      TSM_CBAR, TSM_CBA2R, TSM_CBPHYS, TSM_SCTLR, TSM_TTBR0L, TSM_TTBR0H, TSM_TCR, TSM_FSR, TSM_CLASS, TSM_WORDS};
// Verdict classes for the MDP stream.
enum {THOR_BDISP_SMMU_UNREAD, THOR_BDISP_SMMU_BYPASS, THOR_BDISP_SMMU_XLATE_OFF, THOR_BDISP_SMMU_XLATE_ON, THOR_BDISP_SMMU_FAULT,
      THOR_BDISP_SMMU_NOMATCH_BYPASS, THOR_BDISP_SMMU_NOMATCH_FAULT, THOR_BDISP_SMMU_NCLASS};
// SMR match. Without extended IDs: VALID bit 31, MASK 30:16, ID 14:0. With sCR0.EXIDENABLE: MASK 31:16, ID 15:0, valid = S2CR.EXIDVALID.
static inline int thor_bdisp_smr_match(uint32_t smr, uint32_t sid, int exids) {
    const uint32_t width = exids ? 0xffffu : 0x7fffu, mask = (smr >> 16) & width, id = smr & width;
    return ((sid ^ id) & ~mask & width) == 0;
}
// gr(ctx, off, &ok): a read in the global space (pages 0 and 1); cb(ctx, phys, off, &ok): a read in the context bank page at phys.
// The bank page is read only when cbphys(idr1, bank) accepts it. out[TSM_*].
typedef uint32_t (*thor_bdisp_smmu_fn)(void *ctx, uint32_t off, int *ok);
typedef uint32_t (*thor_bdisp_cb_fn)(void *ctx, uint64_t phys, uint32_t off, int *ok);
static inline void thor_bdisp_smmu(thor_bdisp_smmu_fn gr, thor_bdisp_cb_fn cbrd, void *ctx, uint32_t *out) {
    for (unsigned i = 0; i < TSM_WORDS; ++i) out[i] = 0;
    int ok = 0;
    out[TSM_SCR0] = gr(ctx, 0x0u, &ok); if (!ok) return;
    out[TSM_IDR0] = gr(ctx, 0x20u, &ok); if (!ok) return;
    out[TSM_IDR1] = gr(ctx, 0x24u, &ok); if (!ok) return;
    const int exids = (out[TSM_SCR0] >> 3) & 1u;
    unsigned n = out[TSM_IDR0] & 0xffu;
    if (n > THOR_BDISP_SMR_MAX) n = THOR_BDISP_SMR_MAX;
    out[TSM_NSMR] = n;
    for (unsigned i = 0; i < n; ++i) {
        const uint32_t smr = gr(ctx, 0x800u + 4u * i, &ok);
        if (!ok) return;
        uint32_t s2cr = 0;
        int valid = (smr & 0x80000000u) != 0;
        if (exids) {s2cr = gr(ctx, 0xc00u + 4u * i, &ok); if (!ok) return; valid = (s2cr >> 10) & 1u;}
        if (!valid) continue;
        ++out[TSM_VALID];
        for (unsigned k = 0; k < 2; ++k) {
            if (out[TSM_M0 + 3u * k]) continue;
            if (!thor_bdisp_smr_match(smr, k ? THOR_BDISP_SID1 : THOR_BDISP_SID0, exids)) continue;
            if (!exids) {s2cr = gr(ctx, 0xc00u + 4u * i, &ok); if (!ok) return;}
            out[TSM_M0 + 3u * k] = 0x8000u | i; out[TSM_SMR0 + 3u * k] = smr; out[TSM_S2CR0 + 3u * k] = s2cr;
        }
    }
    uint32_t cls;
    if (!out[TSM_M0]) cls = (out[TSM_SCR0] >> 10) & 1u ? THOR_BDISP_SMMU_NOMATCH_FAULT : THOR_BDISP_SMMU_NOMATCH_BYPASS;
    else {
        const uint32_t s2cr = out[TSM_S2CR0], type = (s2cr >> 16) & 3u, bank = s2cr & 0xffu;
        if (type == 1u) cls = THOR_BDISP_SMMU_BYPASS;
        else if (type != 0u) cls = THOR_BDISP_SMMU_FAULT;
        else {
            cls = THOR_BDISP_SMMU_XLATE_ON;   // until the bank's SCTLR says otherwise
            out[TSM_CBAR] = gr(ctx, 0x1000u + 4u * bank, &ok); if (!ok) {out[TSM_CLASS] = cls; return;}
            out[TSM_CBA2R] = gr(ctx, 0x1800u + 4u * bank, &ok); if (!ok) {out[TSM_CLASS] = cls; return;}
            const uint64_t phys = thor_bdisp_cb_phys(out[TSM_IDR1], bank);
            out[TSM_CBPHYS] = (uint32_t)phys;
            if (phys) {
                int a = 0, b = 0;
                out[TSM_SCTLR] = cbrd(ctx, phys, 0x0u, &a);
                out[TSM_TTBR0L] = cbrd(ctx, phys, 0x20u, &b); out[TSM_TTBR0H] = cbrd(ctx, phys, 0x24u, &b);
                out[TSM_TCR] = cbrd(ctx, phys, 0x30u, &b); out[TSM_FSR] = cbrd(ctx, phys, 0x58u, &b);
                if (a && !(out[TSM_SCTLR] & 1u)) cls = THOR_BDISP_SMMU_XLATE_OFF;
            }
        }
    }
    out[TSM_CLASS] = cls;
}

// ---- Verdict over one snapshot. ----
#define THOR_BDISP_CTL(n) (0x0ae16000u + 0x1000u * (n))
#define THOR_BDISP_CTL_TOP 0x14u
#define THOR_BDISP_CTL_FLUSH 0x18u
#define THOR_BDISP_CTL_DSC 0xe8u
#define THOR_BDISP_CTL_INTF 0xf4u
#define THOR_BDISP_CTL_FETCH 0xfcu
#define THOR_BDISP_CTL_CMD 0x20000u              // CTL_TOP bit 17: command mode
#define THOR_BDISP_INTF(n) (0x0ae35000u + 0x1000u * (n))
#define THOR_BDISP_INTF_TG 0x000u                // TIMING_ENGINE_EN (DPU 9: offset 0)
#define THOR_BDISP_INTF_FRAMES 0x0acu
#define THOR_BDISP_INTF_LINES 0x0b0u
#define THOR_BDISP_INTF_MUX 0x25cu
#define THOR_BDISP_INTF_TEAR_COUNT 0x298u        // TEAR_INT_COUNT_VAL: TE interrupts (command mode; B0 lit intf_2 0x69490b78)
#define THOR_BDISP_LM(n) (0x0ae45000u + 0x1000u * (n))
#define THOR_BDISP_DMA0 0x0ae25000u
#define THOR_BDISP_DSI0_CTRL 0x0ae94004u
#define THOR_BDISP_DSI1_CTRL 0x0ae96004u
// CTL_LAYER(lm) and its EXT words (dpu_hw_ctl.c CTL_LAYER/_EXT/_EXT2/_EXT3/_EXT4).
static inline uint32_t thor_bdisp_layer_off(unsigned lm, unsigned ext) {
    switch (ext) {
    case 0: return lm == 5u ? 0x24u : 4u * lm;
    case 1: return 0x40u + 4u * lm;
    case 2: return 0x70u + 4u * lm;
    case 3: return 0xa0u + 4u * lm;
    default: return 0xb8u + 4u * lm;
    }
}
// Pipes staged in one LM's five CTL_LAYER words (dpu_hw_ctl.c ctl_blend_config, rect 0 and rect 1): bit 0..3 VIG0..3, bit 8..13 DMA0..5.
static inline uint32_t thor_bdisp_lm_pipes(const uint32_t *l) {
    uint32_t p = 0;
    if (((l[0] >> 0) & 7u) || ((l[1] >> 0) & 1u) || ((l[3] >> 0) & 0xfu)) p |= 1u << 0;
    if (((l[0] >> 3) & 7u) || ((l[1] >> 2) & 1u) || ((l[3] >> 4) & 0xfu)) p |= 1u << 1;
    if (((l[0] >> 6) & 7u) || ((l[1] >> 4) & 1u) || ((l[3] >> 8) & 0xfu)) p |= 1u << 2;
    if (((l[0] >> 26) & 7u) || ((l[1] >> 6) & 1u) || ((l[3] >> 12) & 0xfu)) p |= 1u << 3;
    if (((l[0] >> 18) & 7u) || ((l[1] >> 16) & 1u) || ((l[2] >> 8) & 0xfu)) p |= 1u << 8;
    if (((l[0] >> 21) & 7u) || ((l[1] >> 18) & 1u) || ((l[2] >> 12) & 0xfu)) p |= 1u << 9;
    if (((l[2] >> 0) & 0xfu) || ((l[2] >> 16) & 0xfu)) p |= 1u << 10;
    if (((l[2] >> 4) & 0xfu) || ((l[2] >> 20) & 0xfu)) p |= 1u << 11;
    if (((l[4] >> 0) & 0xfu) || ((l[4] >> 8) & 0xfu)) p |= 1u << 12;
    if (((l[4] >> 4) & 0xfu) || ((l[4] >> 12) & 0xfu)) p |= 1u << 13;
    return p;
}
// Free bits (THOR_BDISP_F_*): the bottom path's blocks (PLAN 2.2: CTL_1, LM_2, DMA0 = sspp_8, INTF_1, DSI0); unknown bits: not read.
#define THOR_BDISP_F_DSI0 0x01u
#define THOR_BDISP_F_INTF1 0x02u
#define THOR_BDISP_F_CTL1 0x04u
#define THOR_BDISP_F_LM2 0x08u
#define THOR_BDISP_F_DMA0 0x10u
#define THOR_BDISP_F_ALL 0x1fu
enum {TV_TOPCTL, TV_TOPINTF, TV_TOPCMD, TV_TOPDSC, TV_TOPFETCH, TV_TOPLM, TV_TOPPIPE, TV_TOPFLUSH, TV_CTLUSED, TV_FREE, TV_UNKNOWN,
      TV_DSI0CTRL, TV_DSI1CTRL, TV_INTF1TG, TV_INTF2TG, TV_INTF1MUX, TV_INTF2MUX, TV_WORDS};
// The verdict: the CTL whose INTF_ACTIVE has INTF_2 (the top panel's interface) drives the top screen; its mode, DSC, fetch pipes, LMs
// and staged pipes. A bottom block is free when nothing points at it: DSI0 CTRL 0; INTF_1 timing engine off, no PP muxed (low nibble
// 0xf) and in no CTL's INTF_ACTIVE; CTL_1 with no INTF/fetch/layer/flush/DSC; LM_2 with OP_MODE and OUT_SIZE 0 and staged by no CTL;
// DMA0 with SRC_SIZE and SRC0_ADDR 0, fetched and staged by no CTL. A block whose registers were not read is unknown, never free.
static inline void thor_bdisp_verdict(const uint32_t *words, const uint8_t *state, uint32_t *v) {
    for (unsigned i = 0; i < TV_WORDS; ++i) v[i] = 0;
    v[TV_TOPCTL] = 0xfu;
    int ok = 0, mdp = 1;
    uint32_t anyFetch = 0, anyPipe = 0, lm2Used = 0, intf1Used = 0;
    for (unsigned c = 0; c < 6; ++c) {
        const uint32_t b = THOR_BDISP_CTL(c);
        const uint32_t intf = thor_bdisp_get(words, state, b + THOR_BDISP_CTL_INTF, &ok); mdp &= ok;
        const uint32_t fetch = thor_bdisp_get(words, state, b + THOR_BDISP_CTL_FETCH, &ok); mdp &= ok;
        uint32_t lms = 0, pipes = 0;
        for (unsigned lm = 0; lm < 6; ++lm) {
            uint32_t l[5];
            for (unsigned e = 0; e < 5; ++e) {l[e] = thor_bdisp_get(words, state, b + thor_bdisp_layer_off(lm, e), &ok); mdp &= ok;}
            const uint32_t p = thor_bdisp_lm_pipes(l);
            if (p) lms |= 1u << lm;
            pipes |= p;
        }
        if (intf || fetch || lms) v[TV_CTLUSED] |= 1u << c;
        anyFetch |= fetch; anyPipe |= pipes;
        if (lms & 4u) lm2Used = 1;
        if (intf & 2u) intf1Used = 1;
        if ((intf & 4u) && v[TV_TOPCTL] == 0xfu) {
            v[TV_TOPCTL] = c; v[TV_TOPINTF] = intf; v[TV_TOPFETCH] = fetch; v[TV_TOPLM] = lms; v[TV_TOPPIPE] = pipes;
            v[TV_TOPCMD] = (thor_bdisp_get(words, state, b + THOR_BDISP_CTL_TOP, &ok) & THOR_BDISP_CTL_CMD) ? 1u : 0u;
            v[TV_TOPDSC] = thor_bdisp_get(words, state, b + THOR_BDISP_CTL_DSC, &ok);
            v[TV_TOPFLUSH] = thor_bdisp_get(words, state, b + THOR_BDISP_CTL_FLUSH, &ok);
        }
    }
    int okA = 0, okB = 0, okC = 0, okD = 0, okE = 0, okF = 0;
    v[TV_INTF1TG] = thor_bdisp_get(words, state, THOR_BDISP_INTF(1) + THOR_BDISP_INTF_TG, &okA);
    v[TV_INTF2TG] = thor_bdisp_get(words, state, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_TG, &okB);
    v[TV_INTF1MUX] = thor_bdisp_get(words, state, THOR_BDISP_INTF(1) + THOR_BDISP_INTF_MUX, &okC);
    v[TV_INTF2MUX] = thor_bdisp_get(words, state, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_MUX, &okD);
    v[TV_DSI0CTRL] = thor_bdisp_get(words, state, THOR_BDISP_DSI0_CTRL, &okE);
    v[TV_DSI1CTRL] = thor_bdisp_get(words, state, THOR_BDISP_DSI1_CTRL, &okF);
    if (!mdp) v[TV_TOPCTL] = 0xeu;   // CTLs not read
    if (!okE) v[TV_UNKNOWN] |= THOR_BDISP_F_DSI0; else if (v[TV_DSI0CTRL] == 0) v[TV_FREE] |= THOR_BDISP_F_DSI0;
    if (!(mdp && okA && okC)) v[TV_UNKNOWN] |= THOR_BDISP_F_INTF1;
    else if (v[TV_INTF1TG] == 0 && (v[TV_INTF1MUX] & 0xfu) == 0xfu && !intf1Used) v[TV_FREE] |= THOR_BDISP_F_INTF1;
    if (!mdp) v[TV_UNKNOWN] |= THOR_BDISP_F_CTL1;
    else if (!(v[TV_CTLUSED] & 2u) && thor_bdisp_get(words, state, THOR_BDISP_CTL(1) + THOR_BDISP_CTL_FLUSH, &ok) == 0 &&
             thor_bdisp_get(words, state, THOR_BDISP_CTL(1) + THOR_BDISP_CTL_DSC, &ok) == 0) v[TV_FREE] |= THOR_BDISP_F_CTL1;
    int okL = 0, okO = 0;
    const uint32_t lmOp = thor_bdisp_get(words, state, THOR_BDISP_LM(2), &okL), lmSize = thor_bdisp_get(words, state, THOR_BDISP_LM(2) + 4u, &okO);
    if (!(mdp && okL && okO)) v[TV_UNKNOWN] |= THOR_BDISP_F_LM2;
    else if (!lm2Used && lmOp == 0 && lmSize == 0) v[TV_FREE] |= THOR_BDISP_F_LM2;
    int okS = 0, okR = 0;
    const uint32_t dmaSize = thor_bdisp_get(words, state, THOR_BDISP_DMA0, &okS), dmaAddr = thor_bdisp_get(words, state, THOR_BDISP_DMA0 + 0x14u, &okR);
    if (!(mdp && okS && okR)) v[TV_UNKNOWN] |= THOR_BDISP_F_DMA0;
    else if (!(anyFetch & 1u) && !(anyPipe & (1u << 8)) && dmaSize == 0 && dmaAddr == 0) v[TV_FREE] |= THOR_BDISP_F_DMA0;
}
// Refresh rate in thousandths of a hertz from two frame counts us microseconds apart (the counter is 32 bits and wraps).
static inline uint32_t thor_bdisp_mhz(uint32_t f0, uint32_t f1, uint32_t us) {
    return us ? (uint32_t)((uint64_t)(uint32_t)(f1 - f0) * 1000000000ull / us) : 0u;
}

// ---- native_thor_bdisp[] layout. Per snapshot (a at about 35 s, b at about 300 s, and with thor-bdisp=2 h during round B2's rail hold
// at about 41 s, ThorBpwr.h) a TDS block; the words and span states live in the dump buffer native_thor_bdisp_dump (allocated by
// ThorBdisp.cpp: THOR_BDISP_NSNAP x THOR_BDISP_SNAP_WORDS). Index 0 a, 1 b, 2 h. ----
#define THOR_BDISP_NSNAP 3u
#define THOR_BDISP_START_MS 35000u
#define THOR_BDISP_B_MS 300000u
#define THOR_BDISP_RATE_MS 1000u
#define THOR_BDISP_STATE_WORDS ((THOR_BDISP_NSPANS + 3u) / 4u)
#define THOR_BDISP_SNAP_WORDS (THOR_BDISP_NWORDS + THOR_BDISP_STATE_WORDS)
enum {TDS_STATE, TDS_MS, TDS_GATES, TDS_READ, TDS_SKIP, TDS_F1A, TDS_F1B, TDS_F2A, TDS_F2B, TDS_T2A, TDS_T2B, TDS_US, TDS_L1, TDS_L2, TDS_DIFF,
      TDS_DIFF1, TDS_SMMU, TDS_V = TDS_SMMU + TSM_WORDS, TDS_WORDS = TDS_V + TV_WORDS};
#define THOR_BDISP_NDIFF 8u   // b and h: words that differ from a (TDS_DIFF count; TDS_DIFF1 the count without counters; the first
                             // THOR_BDISP_NDIFF non-counter addresses at TD_DIFFA for b, TD_DIFFH for h)
enum {TD_STATE, TD_MODE, TD_T_MS, TD_ERR, TD_FLAGS, TD_MAPPED, TD_FB, TD_SNAP, TD_DIFFA = TD_SNAP + THOR_BDISP_NSNAP * TDS_WORDS,
      TD_DIFFH = TD_DIFFA + THOR_BDISP_NDIFF, TD_WORDS_USED = TD_DIFFH + THOR_BDISP_NDIFF};
static const char thor_bdisp_snap_letter[THOR_BDISP_NSNAP + 1u] THOR_BDISP_CONST = "abh";
static inline unsigned thor_bdisp_diff_at(unsigned g) {return g == 2u ? (unsigned)TD_DIFFH : (unsigned)TD_DIFFA;}
// Words that move on their own (INTF frame/line counters, MISR, tear counters), left out of the C row's address list and TDS_DIFF1.
static inline int thor_bdisp_counter(uint32_t phys) {
    if (phys >= 0x0ae36000u && phys < 0x0ae38000u) {
        const uint32_t o = phys & 0xfffu;
        return o == 0x0acu || o == 0x0b0u || o == 0x184u || o == 0x290u || o == 0x298u || o == 0x2acu || o == 0x2b0u || o == 0x26cu;
    }
    return 0;
}
// Differences of b against a over spans read in both: count, count without counters, and the first non-counter addresses.
static inline void thor_bdisp_diff(const uint32_t *a, const uint8_t *sa, const uint32_t *b, const uint8_t *sb, uint32_t *count, uint32_t *real,
                                   uint32_t *addr, unsigned naddr) {
    unsigned at = 0, n = 0, r = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
        const struct thor_bdisp_span *p = &thor_bdisp_spans[s];
        if (sa[s] == THOR_BDISP_S_READ && sb[s] == THOR_BDISP_S_READ)
            for (unsigned i = 0; i < p->words; ++i) {
                if (a[at + i] == b[at + i]) continue;
                ++n;
                const uint32_t phys = p->phys + 4u * i;
                if (thor_bdisp_counter(phys)) continue;
                if (r < naddr) addr[r] = phys;
                ++r;
            }
        at += p->words;
    }
    *count = n; *real = r;
}
#define THOR_BDISP_WORDS 192u
// TD_STATE: 0 never ran; 1 thread started; 2 snapshot a; 3 snapshot b (done; h does not change it); negative: stopped (-10 - window map,
// -9 thread, -8 memory).
#define THOR_BDISP_F_MAPPED 0x1u
#define THOR_BDISP_F_CB 0x2u      // the SMMU context bank page was mapped
// Span states are packed 4 per word (8 bits each) after the snapshot's words.
static inline void thor_bdisp_pack_state(const uint8_t *state, uint32_t *out) {
    for (unsigned w = 0; w < THOR_BDISP_STATE_WORDS; ++w) {
        uint32_t v = 0;
        for (unsigned k = 0; k < 4 && 4u * w + k < THOR_BDISP_NSPANS; ++k) v |= (uint32_t)state[4u * w + k] << (8u * k);
        out[w] = v;
    }
}
static inline unsigned thor_bdisp_state_of(const volatile uint32_t *snap, unsigned span) {
    return (snap[THOR_BDISP_NWORDS + span / 4u] >> (8u * (span % 4u))) & 0xffu;
}

// ---- Rows. S, then per snapshot G (gates and the clocks behind them), R (rates), M and N (SMMU), V (verdict), C (b and h: words that
// differ from a), then one page of D rows (the dump): THOR_BDISP_PAGE_ROWS rows per slot, the page chosen by the slot number, so consecutive
// slots carry every page (tools/thor-bdisp-diff.py merges them). D: "D<a|b|h> <physical address>:" and up to 16 words, or " clk off" /
// " pll off" / " --" (window not mapped) for a span that was not read. Every row under 240 characters (ThorBdispTests.cpp).
// S: mode, state, start ms, error, flags (1 windows mapped, 2 SMMU bank page mapped), mapped windows mask, GOP framebuffer (PE_current_console).
// G: snapshot uptime, gates (THOR_BDISP_G_*), words read, spans skipped; cbcr: gcc disp_ahb, gcc hf_axi, gcc disp_xo | dispcc ahb, mdp,
//    byte0, pclk0, esc0, byte1, pclk1; phy: PHY0, PHY1 CMN CTRL_0; pll: PLL0, PLL1 COMMON_STATUS_ONE (bit 0 lock). ffffffff: not read.
// R: INTF_1 and INTF_2 frame counts and INTF_2's TE count (TEAR_INT_COUNT_VAL, the command-mode clock), us between the two samples,
//    the rates they give (thousandths in the fraction), line counts at the second sample.
// M: SMMU class (0 unread 1 bypass 2 translate with the bank's MMU off 3 translate 4 fault 5 no SMR, unmatched bypass 6 no SMR, unmatched
//    fault), sCR0 IDR0 IDR1, valid/scanned SMRs, per SID 0x1c00 and 0x1c02 group|0x8000 (0: no match):SMR/S2CR.
// N: the SID 0x1c00 bank: CBAR, CBA2R, page (physical, low 32 bits; 0 not mapped), SCTLR (bit 0 M), TTBR0, TCR, FSR.
// V: the CTL driving INTF_2 (15: none, 14: CTLs not read), its INTF_ACTIVE, cmd/video, DSC_ACTIVE, FETCH_PIPE_ACTIVE (VIG0..3 bits
//    16..19, DMA0..5 bits 0..5), LMs staged, pipes staged (VIG0..3 bits 0..3, DMA0..5 bits 8..13), FLUSH; CTLs in use; free and unknown bottom blocks (THOR_BDISP_F_*: 1 DSI0 2 INTF_1 4 CTL_1 8 LM_2 10 DMA0); DSI0
//    and DSI1 CTRL; INTF_1/2 TIMING_ENGINE_EN and MUX.
#define THOR_BDISP_ROW_WORDS 16u
#define THOR_BDISP_PAGE_ROWS 40u
#define THOR_BDISP_S_FMT "[thor bdisp] S mode=%u st=%d t=%u err=%d fl=%x map=%x fb=%x"
#define THOR_BDISP_G_FMT "[thor bdisp] G%c t=%u.%03u gates=%x read=%u skip=%u cbcr %x %x %x | %x %x %x %x %x %x %x phy %x %x pll %x %x"
#define THOR_BDISP_R_FMT "[thor bdisp] R%c f1=%u>%u f2=%u>%u te2=%u>%u us=%u hz1=%u.%03u hz2=%u.%03u te=%u.%03u l1=%u l2=%u"
#define THOR_BDISP_M_FMT "[thor bdisp] M%c c=%u scr0=%x idr=%x/%x smr=%u/%u 1c00=%x:%x/%x 1c02=%x:%x/%x"
#define THOR_BDISP_N_FMT "[thor bdisp] N%c cbar=%x/%x page=%x sctlr=%x ttbr0=%x%08x tcr=%x fsr=%x"
#define THOR_BDISP_V_FMT "[thor bdisp] V%c ctl=%u intf=%x %s dsc=%x fe=%x lm=%x pipe=%x fl=%x used=%x free=%x unk=%x dsi=%x/%x tg=%x/%x mux=%x/%x"
#define THOR_BDISP_C_FMT "[thor bdisp] C%c diff=%u real=%u"
#define THOR_BDISP_C_ITEM " %08x"
#define THOR_BDISP_P_FMT "[thor bdisp] P %u/%u rows=%u"
#define THOR_BDISP_D_HEAD "[thor bdisp] D%c %08x:"
#define THOR_BDISP_D_WORD " %08x"
#define THOR_BDISP_NCB 14u
static const uint32_t thor_bdisp_cb_addr[THOR_BDISP_NCB] THOR_BDISP_CONST = {
    0x00127004u, 0x0012700cu, 0x00127018u, 0x0af080a4u, 0x0af0800cu, 0x0af08028u, 0x0af08004u, 0x0af08038u, 0x0af08030u, 0x0af08008u,
    THOR_BDISP_PHY0_CTRL0, THOR_BDISP_PHY1_CTRL0, 0x0ae956b0u, 0x0ae976b0u};
static const char thor_bdisp_skip_text[5][10] THOR_BDISP_CONST = {" ?", "", " clk off", " pll off", " --"};
static const char thor_bdisp_mode_text[2][6] THOR_BDISP_CONST = {"video", "cmd"};
// Rows of the dump for one snapshot: one per span chunk of up to THOR_BDISP_ROW_WORDS words.
static inline unsigned thor_bdisp_dump_rows(void) {
    unsigned n = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) n += (thor_bdisp_spans[s].words + THOR_BDISP_ROW_WORDS - 1u) / THOR_BDISP_ROW_WORDS;
    return n;
}

#ifdef THOR_BDISP_ROWS
// The row writer, shared by BootLog.c compose (THOR_BDISP_SN = BL_SN) and ThorBdispTests.cpp (snprintf). k = native_thor_bdisp, dump =
// the dump buffer (THOR_BDISP_NSNAP x THOR_BDISP_SNAP_WORDS, may be 0), slot = the log slot number (selects the dump page).
#ifndef THOR_BDISP_SN
#define THOR_BDISP_SN snprintf
#endif
typedef void (*thor_bdisp_emit_fn)(void *ctx, const char *row, unsigned size);
static inline void thor_bdisp_rows(const volatile uint32_t *k, const volatile uint32_t *dump, uint32_t slot, thor_bdisp_emit_fn emit, void *ctx) {
    char row[240];
    if (!k[TD_STATE]) return;
    THOR_BDISP_SN(row, sizeof row, THOR_BDISP_S_FMT, k[TD_MODE], (int)k[TD_STATE], k[TD_T_MS], (int)k[TD_ERR], k[TD_FLAGS], k[TD_MAPPED], k[TD_FB]);
    emit(ctx, row, sizeof row);
    unsigned have = 0;
    for (unsigned g = 0; g < THOR_BDISP_NSNAP; ++g) {
        const volatile uint32_t *m = k + TD_SNAP + g * TDS_WORDS;
        if (!m[TDS_STATE]) continue;
        ++have;
        const char letter = thor_bdisp_snap_letter[g];
        const volatile uint32_t *snap = dump ? dump + g * THOR_BDISP_SNAP_WORDS : 0;
        uint32_t cb[THOR_BDISP_NCB];
        for (unsigned i = 0; i < THOR_BDISP_NCB; ++i) cb[i] = 0xffffffffu;
        if (snap) {
            unsigned at = 0;
            for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
                const struct thor_bdisp_span *p = &thor_bdisp_spans[s];
                if (thor_bdisp_state_of(snap, s) == THOR_BDISP_S_READ)
                    for (unsigned i = 0; i < THOR_BDISP_NCB; ++i)
                        if (thor_bdisp_cb_addr[i] >= p->phys && thor_bdisp_cb_addr[i] < p->phys + 4u * p->words)
                            cb[i] = snap[at + (thor_bdisp_cb_addr[i] - p->phys) / 4u];
                at += p->words;
            }
        }
        THOR_BDISP_SN(row, sizeof row, THOR_BDISP_G_FMT, letter, m[TDS_MS] / 1000u, m[TDS_MS] % 1000u, m[TDS_GATES], m[TDS_READ], m[TDS_SKIP],
                      cb[0], cb[1], cb[2], cb[3], cb[4], cb[5], cb[6], cb[7], cb[8], cb[9], cb[10], cb[11], cb[12], cb[13]);
        emit(ctx, row, sizeof row);
        const uint32_t r1 = thor_bdisp_mhz(m[TDS_F1A], m[TDS_F1B], m[TDS_US]), r2 = thor_bdisp_mhz(m[TDS_F2A], m[TDS_F2B], m[TDS_US]);
        const uint32_t rt = thor_bdisp_mhz(m[TDS_T2A], m[TDS_T2B], m[TDS_US]);
        THOR_BDISP_SN(row, sizeof row, THOR_BDISP_R_FMT, letter, m[TDS_F1A], m[TDS_F1B], m[TDS_F2A], m[TDS_F2B], m[TDS_T2A], m[TDS_T2B], m[TDS_US],
                      r1 / 1000u, r1 % 1000u, r2 / 1000u, r2 % 1000u, rt / 1000u, rt % 1000u, m[TDS_L1], m[TDS_L2]);
        emit(ctx, row, sizeof row);
        const volatile uint32_t *s = m + TDS_SMMU;
        THOR_BDISP_SN(row, sizeof row, THOR_BDISP_M_FMT, letter, s[TSM_CLASS], s[TSM_SCR0], s[TSM_IDR0], s[TSM_IDR1], s[TSM_VALID], s[TSM_NSMR],
                      s[TSM_M0], s[TSM_SMR0], s[TSM_S2CR0], s[TSM_M1], s[TSM_SMR1], s[TSM_S2CR1]);
        emit(ctx, row, sizeof row);
        THOR_BDISP_SN(row, sizeof row, THOR_BDISP_N_FMT, letter, s[TSM_CBAR], s[TSM_CBA2R], s[TSM_CBPHYS], s[TSM_SCTLR], s[TSM_TTBR0H], s[TSM_TTBR0L],
                      s[TSM_TCR], s[TSM_FSR]);
        emit(ctx, row, sizeof row);
        const volatile uint32_t *v = m + TDS_V;
        THOR_BDISP_SN(row, sizeof row, THOR_BDISP_V_FMT, letter, v[TV_TOPCTL], v[TV_TOPINTF], thor_bdisp_mode_text[v[TV_TOPCMD] ? 1 : 0], v[TV_TOPDSC],
                      v[TV_TOPFETCH], v[TV_TOPLM], v[TV_TOPPIPE], v[TV_TOPFLUSH], v[TV_CTLUSED], v[TV_FREE], v[TV_UNKNOWN], v[TV_DSI0CTRL], v[TV_DSI1CTRL],
                      v[TV_INTF1TG], v[TV_INTF2TG], v[TV_INTF1MUX], v[TV_INTF2MUX]);
        emit(ctx, row, sizeof row);
        if (g >= 1) {
            int n = THOR_BDISP_SN(row, sizeof row, THOR_BDISP_C_FMT, letter, m[TDS_DIFF], m[TDS_DIFF1]);
            for (unsigned i = 0; i < THOR_BDISP_NDIFF && i < m[TDS_DIFF1] && n > 0 && n < (int)sizeof row; ++i)
                n += THOR_BDISP_SN(row + n, sizeof row - (unsigned)n, THOR_BDISP_C_ITEM, k[thor_bdisp_diff_at(g) + i]);
            emit(ctx, row, sizeof row);
        }
    }
    if (!dump || !have) return;
    const unsigned total = thor_bdisp_dump_rows() * have, pages = (total + THOR_BDISP_PAGE_ROWS - 1u) / THOR_BDISP_PAGE_ROWS;
    const unsigned page = slot % pages;
    THOR_BDISP_SN(row, sizeof row, THOR_BDISP_P_FMT, page, pages, total);
    emit(ctx, row, sizeof row);
    unsigned index = 0;
    for (unsigned g = 0; g < THOR_BDISP_NSNAP; ++g) {
        const volatile uint32_t *m = k + TD_SNAP + g * TDS_WORDS;
        if (!m[TDS_STATE]) continue;
        const volatile uint32_t *snap = dump + g * THOR_BDISP_SNAP_WORDS;
        unsigned at = 0;
        for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
            const struct thor_bdisp_span *p = &thor_bdisp_spans[s];
            const unsigned st = thor_bdisp_state_of(snap, s);
            for (unsigned c = 0; c < p->words; c += THOR_BDISP_ROW_WORDS, ++index) {
                if (index / THOR_BDISP_PAGE_ROWS != page) continue;
                int n = THOR_BDISP_SN(row, sizeof row, THOR_BDISP_D_HEAD, thor_bdisp_snap_letter[g], p->phys + 4u * c);
                if (st != THOR_BDISP_S_READ) n += THOR_BDISP_SN(row + n, sizeof row - (unsigned)n, "%s", thor_bdisp_skip_text[st < 5u ? st : 0u]);
                else for (unsigned i = c; i < p->words && i < c + THOR_BDISP_ROW_WORDS && n > 0 && n < (int)sizeof row; ++i)
                    n += THOR_BDISP_SN(row + n, sizeof row - (unsigned)n, THOR_BDISP_D_WORD, snap[at + i]);
                emit(ctx, row, sizeof row);
            }
            at += p->words;
        }
    }
}
#endif
#endif
