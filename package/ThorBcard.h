// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom panel, round B5 (thor-bdisp=7, docs/thor-b5-notes.md): the CPU-drawn test card and the DPU register words B5 will
// program, as pure functions and constants. No device access, no kernel headers; host-tested by ThorBcardTests.cpp. Not yet included by
// any kernel file (B5's guarded pipe, its checker windows and gate5 are the next step; the notes say what is missing).
// Sources (file:line under ref/thor-bottom/, upstream msm DPU):
//   FMT  = mdp_format.c:358-360 INTERLEAVED_RGBX_FMT(XBGR8888, 4, BPC8A, BPC8, BPC8, BPC8, C2_R_Cr, C0_G_Y, C1_B_Cb, C3_ALPHA),
//          macro :107-124 (alpha off, unpack_count 4, UNPACK_TIGHT, linear); enums mdp_common.xml.h:57/64/100/107, mdp_format.h:31-34.
//   SSPP = dpu_hw_sspp.c:291-307 SRC_FORMAT / UNPACK words, :348 PE_OVERRIDE, :365-370 the format writes; offsets :21-66.
//   CTL  = dpu_hw_ctl.c:15-63 offsets and bits, :218 DMA0 flush BIT(11), :257 LM_2 BIT(8), :279 CTL BIT(17), :339-342 INTF flush,
//          :498 ctl_blend_config[SSPP_DMA0] = {0, 18}, :529-562 setup_blendstage (mix = stage + 1, BORDER_OUT), :587-614 intf_cfg_v1,
//          :65-67 fetch_tbl (DMA0 -> bit 0).
//   LM   = dpu_hw_lm.c:15-21 offsets, :72-83 setup_out, :145-146 blend config, :200 alpha out; dpu_hw_catalog.c:380-385 stage 0 base 0x20.
//   CRTC = dpu_crtc.c:330-336 opaque blend (FG_CONST | BG_CONST, bg = 0xff - fg), :497 mixer_op_mode |= 1 << stage.
//   VID  = dpu_encoder_phys_vid.c:171-200 programmable fetch (prog_fetch_lines_worst_case 24, dpu_9_0_sm8550.h:320).
#ifndef THOR_BCARD_H_INCLUDED
#define THOR_BCARD_H_INCLUDED
#include <stdint.h>

// Historical layout fixture for the standalone card arithmetic test ONLY.
// Firmware BSData is forbidden; no scanout address comes from this header.
#if defined(THOR_BCARD_LAYOUT_TEST) && !defined(THOR_BDSI5_HOST)
#define THOR_BCARD_PHYS 0xB8800000ull
#endif
#define THOR_BCARD_W 1080u
#define THOR_BCARD_H 1240u
#define THOR_BCARD_STRIDE (THOR_BCARD_W * 4u)                  // 4320 B, no padding (B0 Armada used 0x1100 = 4352: open question)
#define THOR_BCARD_BYTES (THOR_BCARD_STRIDE * THOR_BCARD_H)      // 0x51BD00
#define THOR_BCARD_MAP_BYTES ((THOR_BCARD_BYTES + 0xfffu) & ~0xfffu)   // 0x51C000
#define THOR_BCARD_SPLASH_BASE 0xB8000000ull
#define THOR_BCARD_SPLASH_BYTES 0x2B00000ull
#define THOR_BCARD_GOP_END 0xB87E9000ull                        // 0xB8000000 + 1080 x 1920 x 4 (R01 GOP; MEMMAP Reserved run)

// ---- Pixels. The CPU stores bytes R, G, B, X at increasing addresses: little-endian word X<<24 | B<<16 | G<<8 | R = DRM XBGR8888.
#define THOR_BCARD_RED 0x000000ffu
#define THOR_BCARD_GREEN 0x0000ff00u
#define THOR_BCARD_BLUE 0x00ff0000u
#define THOR_BCARD_WHITE 0x00ffffffu
#define THOR_BCARD_BLACK 0x00000000u
#define THOR_BCARD_BORDER 16u
// ---- Orientation (T47). The panel scans portrait, 1080 wide x 1240 tall (native x, y; stride 0x10e0). T46 (thor-bdisp=7, photo
// 2026-12-20 20:34) showed the T44 card, drawn in native coordinates (red TL, green TR, blue BL, white BR, up arrow in TL), correctly
// coloured but turned: seen in the device's landscape orientation (1240 wide x 1080 tall) it read green TL, white TR, red BL, blue BR,
// arrow in BL pointing left. So the viewer sees native rotated 90 deg counter-clockwise: viewed (vx, vy) = (y, 1079 - x), inverse
// native x = 1079 - vy, native y = vx. The card is therefore defined in the viewer's landscape coordinates (thor_bcard_view_pixel) and
// each native pixel takes the logical pixel it will be seen as: that pre-rotates the image 90 deg clockwise and cancels the mounting.
// A later macOS second-display path that composes landscape content into this portrait scanout reuses thor_bcard_native_to_view.
#define THOR_BCARD_VIEW_W THOR_BCARD_H   // 1240: viewed width = native height
#define THOR_BCARD_VIEW_H THOR_BCARD_W   // 1080: viewed height = native width
static inline void thor_bcard_native_to_view(uint32_t x, uint32_t y, uint32_t *vx, uint32_t *vy) {
    *vx = y;
    *vy = THOR_BCARD_W - 1u - x;
}
// The 'up' marker in the viewed top-left (red) quadrant, black: a triangle with its apex up (toward vy = 0) and a stem under it.
#define THOR_BCARD_ARROW_CX 200u
#define THOR_BCARD_ARROW_TOP 60u
#define THOR_BCARD_ARROW_BASE 260u      // triangle rows TOP..BASE-1, half width grows from 0 to 120
#define THOR_BCARD_ARROW_HALF 120u
#define THOR_BCARD_STEM_HALF 40u
#define THOR_BCARD_STEM_END 480u        // stem rows BASE..STEM_END-1 (inside the 540-row top half)
static inline int thor_bcard_arrow(uint32_t vx, uint32_t vy) {
    if (vy >= THOR_BCARD_ARROW_TOP && vy < THOR_BCARD_ARROW_BASE) {
        const uint32_t half = (vy - THOR_BCARD_ARROW_TOP) * THOR_BCARD_ARROW_HALF / (THOR_BCARD_ARROW_BASE - THOR_BCARD_ARROW_TOP);
        return vx + half >= THOR_BCARD_ARROW_CX && vx <= THOR_BCARD_ARROW_CX + half;
    }
    return vy >= THOR_BCARD_ARROW_BASE && vy < THOR_BCARD_STEM_END && vx + THOR_BCARD_STEM_HALF >= THOR_BCARD_ARROW_CX &&
           vx <= THOR_BCARD_ARROW_CX + THOR_BCARD_STEM_HALF;
}
// The card as the viewer sees it (1240 x 1080): red TL, green TR, blue BL, white BR, 16 px white border, black up arrow in TL.
static inline uint32_t thor_bcard_view_pixel(uint32_t vx, uint32_t vy) {
    if (vx < THOR_BCARD_BORDER || vy < THOR_BCARD_BORDER || vx >= THOR_BCARD_VIEW_W - THOR_BCARD_BORDER || vy >= THOR_BCARD_VIEW_H - THOR_BCARD_BORDER)
        return THOR_BCARD_WHITE;
    if (thor_bcard_arrow(vx, vy)) return THOR_BCARD_BLACK;
    const int right = vx >= THOR_BCARD_VIEW_W / 2u, bottom = vy >= THOR_BCARD_VIEW_H / 2u;
    return bottom ? (right ? THOR_BCARD_WHITE : THOR_BCARD_BLUE) : (right ? THOR_BCARD_GREEN : THOR_BCARD_RED);
}
// The word for native pixel (x, y) (x < 1080, y < 1240): what fill writes and ThorBmem.h verifies.
static inline uint32_t thor_bcard_pixel(uint32_t x, uint32_t y) {
    uint32_t vx, vy;
    thor_bcard_native_to_view(x, y, &vx, &vy);
    return thor_bcard_view_pixel(vx, vy);
}
// Fill rows of stride_words 32-bit words (the kernel caller then cleans the range to PoC through IOKit, not dc in ThorBdsi.o).
static inline void thor_bcard_fill(volatile uint32_t *buf, uint32_t stride_words) {
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y)
        for (uint32_t x = 0; x < THOR_BCARD_W; ++x) buf[y * stride_words + x] = thor_bcard_pixel(x, y);
}

// ---- DPU words (B5 pipe DMA0 -> LM_2 -> PP_2 -> INTF_1 under CTL_1). Bases: MDP 0xae01000 + catalog (dpu_9_0_sm8550.h). ----
#define THOR_B5_DMA0 0x0ae25000u          // sspp_8 .base 0x24000
#define THOR_B5_CTL1 0x0ae17000u          // ctl_1 .base 0x16000
#define THOR_B5_LM2 0x0ae47000u           // lm_2 .base 0x46000
#define THOR_B5_PP2 0x0ae6c000u           // pingpong_2 .base 0x6b000 (dither sub-block +0xe0)
// SRC_FORMAT (SSPP :291-307): chroma 0 << 23 | fetch 0 << 19 | bpc_a 3 << 6 | r 3 << 4 | b 3 << 2 | g 3 | (4 - 1) << 12 | TIGHT << 17 |
// (bpp 4 - 1) << 9; no SRCC3_EN (alpha off). UNPACK: element[3..0] = C3, C1, C0, C2.
#define THOR_B5_SRC_FORMAT 0x000236ffu
#define THOR_B5_UNPACK 0x03010002u
#define THOR_B5_OP_MODE 0x80000000u       // PE_OVERRIDE (SSPP :348); T34 0x80000000 already
#define THOR_B5_SIZE ((THOR_BCARD_H << 16) | THOR_BCARD_W)   // 0x04d80438: SRC_SIZE, OUT_SIZE, LM OUT_SIZE, PE REQ_PIXELS
#define THOR_B5_CDP 0x9u                  // CDP_PRELOAD_AHEAD_64 | CDP_ENABLE (dpu_hw_util.c:537-555, rd_enable 1 sm8550.h:367)
#define THOR_B5_LM_BLEND_OP 0x100u        // FG_ALPHA_FG_CONST | BG_ALPHA_BG_CONST (dpu_hw_mdss.h:44, :53)
#define THOR_B5_LM_CONST_ALPHA 0x00ff0000u   // (bg 0 >> 8) | (fg 0xffff >> 8) << 16
#define THOR_B5_LM_OP_MODE 0x2u           // 1 << DPU_STAGE_0
#define THOR_B5_CTL_LAYER 0x01080000u     // BORDER_OUT | (stage 1 + 1) << 18 (DMA0 shift 18)
#define THOR_B5_CTL_TOP 0xf0000000u       // CTL_DEFAULT_GROUP_ID << 28, video (bit 17 clear)
#define THOR_B5_CTL_INTF_ACTIVE 0x2u      // BIT(INTF_1 - INTF_0)
#define THOR_B5_CTL_FETCH_ACTIVE 0x1u     // BIT(fetch_tbl[SSPP_DMA0] = 0)
#define THOR_B5_CTL_INTF_FLUSH 0x2u
#define THOR_B5_CTL_FLUSH 0x80020900u     // INTF BIT(31) | CTL BIT(17) | DMA0 BIT(11) | LM_2 BIT(8)
#define THOR_B5_INTF_MUX 0x000f0002u      // INTF_1 0x25c: (T34 0x000f000f & ~0xf) | PINGPONG_2 - PINGPONG_0
#define THOR_B5_PROG_FETCH 0x00160061u    // INTF_1 0x170: (1268 - 12) x 1148 + 1 (VID :171-200; B0 0x170 equal)
#endif
