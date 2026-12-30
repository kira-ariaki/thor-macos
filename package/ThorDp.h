// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor, external screen on the USB-C port: the pure part (ShengDp.cpp and ShengExternalDisplay.cpp use it, tests/thor_dp_host.cpp tests it).
// Boot argument thor-dp (default 0: nothing is mapped, no thread, no display object), then sysctl kern.thor_dp=1 (root) starts it:
//   1 reads only (TLMM 11/140/141, DISPCC, the DPU blocks below), 2 also SBU switch, QMP PHY, AUX: EDID, 3 also link and the DP block's own
//   colour bars, 4 also the DPU path and a macOS display.
// Board facts, hw/thor/thor-live.dts: orientation TLMM 11 active high (:8139), SBU switch enable TLMM 140 active low, select TLMM 141 (:8271),
// data-lanes 0 1 2 3, no redriver. Linux leaves 140 at 3c0/3 and 141 at 3c0/0 (probe2/linux-tlmm-20261215.txt).
#ifndef THOR_DP_H
#define THOR_DP_H
#include <stdint.h>
#define THOR_DP_TLMM(pin) (0x0f100000ull + 0x1000ull * (pin))
#define THOR_DP_PIN_ORI 11u
#define THOR_DP_PIN_OE 140u
#define THOR_DP_PIN_SEL 141u
#define THOR_DP_PIN_CTL 0x3c0u      // GPIO, output, 16 mA, no pull
// A pin nobody uses for something else: function 0, and an input or already as Linux sets it.
static inline int thor_dp_pin_ok(uint32_t ctl) {return !(ctl & 0x3cu) && (!(ctl & 0x200u) || (ctl & 0x3ffu) == THOR_DP_PIN_CTL);}

// Limits. The display rail's vote is the loader's (MDP at 325 MHz, two panels): a link above 2.7 Gbit/s asks for a higher level
// (dts opp-540000000: level 192), so it is not used. 1920x1080 at 60 Hz fits two lanes at 2.7.
#define THOR_DP_MAX_LINK_KHZ 270000u
#define THOR_DP_MAX_PCLK_KHZ 148500u
#define THOR_DP_MAX_W 1920u
#define THOR_DP_MAX_H 1080u

// DPU: top panel CTL_0 VIG0 LM_0/1 INTF_2, bottom panel CTL_1 DMA0 LM_2 INTF_1. This path: CTL_2 DMA4 LM_4 PP_4 INTF_0.
#define THOR_DP_CTL2 0x18000u       // from 0xae00000
// Free before the first store: read(ctx, offset from 0xae00000). 0 free, else which test failed.
static inline unsigned thor_dp_dpu_busy(uint32_t (*read)(void *, uint32_t), void *ctx) {
    static const uint16_t own[] = {0x00, 0x04, 0x08, 0x0c, 0x10, 0x24, 0xe4, 0xe8, 0xf4, 0xfc};
    for (unsigned i = 0; i < sizeof own / sizeof own[0]; ++i) if (read(ctx, THOR_DP_CTL2 + own[i])) return 1;
    if (read(ctx, 0x35000u) & 1u) return 2;                                      // INTF_0 timing engine
    if (read(ctx, 0x2d000u) || read(ctx, 0x2d014u)) return 3;                    // DMA4 SRC_SIZE, SRC0_ADDR
    if (read(ctx, 0x49004u)) return 4;                                           // LM_4 OUT_SIZE
    for (unsigned n = 0; n < 6; ++n)
        if ((read(ctx, 0x160f4u + 0x1000u * n) & 1u) || (read(ctx, 0x160fcu + 0x1000u * n) & 0x10u)) return 5;   // INTF_0 or DMA4 in any CTL
    return 0;
}

// The picture's memory. The MDP stream is not translated on Thor (context bank 31, SCTLR.M 0), so it needs contiguous memory below 4 GiB:
// 16 MiB under the splash region that board.toml keeps out of the kernel (owned_memory_outside_reserved), two 1920x1080 buffers.
#define THOR_DP_FB_BASE 0xb7000000ull
#define THOR_DP_FB_SIZE 0x1000000ull
#define THOR_DP_FB_HALF 0x800000ull
#define THOR_DP_FB_STRIDE(w) (((w) * 4u + 63u) & ~63u)
static inline uint64_t thor_dp_u64(const uint8_t *p) {uint64_t v = 0; for (unsigned i = 8; i--;) v = v << 8 | p[i]; return v;}
static inline int thor_dp_inside(const uint8_t *t, uint32_t len) {   // (base, size) pairs: the whole range lies in one of them
    for (uint32_t i = 0; t && len % 16u == 0 && i + 16u <= len; i += 16u) {
        const uint64_t b = thor_dp_u64(t + i), s = thor_dp_u64(t + i + 8);
        if (b <= THOR_DP_FB_BASE && s >= THOR_DP_FB_SIZE && THOR_DP_FB_BASE - b <= s - THOR_DP_FB_SIZE) return 1;
    }
    return 0;
}
static inline int thor_dp_hits(uint64_t b, uint64_t e) {return e > b && b < THOR_DP_FB_BASE + THOR_DP_FB_SIZE && e > THOR_DP_FB_BASE;}
// 0: ours. 1 the loader did not list it free, 2 the kernel was not told to keep out, 3 the bottom panel's buffer, 4 the kernel's window.
static inline unsigned thor_dp_fb_why(const uint8_t *outside, uint32_t outside_len, const uint8_t *kept, uint32_t kept_len,
                                      uint64_t bdisp, uint64_t bdisp_size, uint64_t win, uint64_t win_size) {
    if (!thor_dp_inside(outside, outside_len)) return 1;
    if (!thor_dp_inside(kept, kept_len)) return 2;
    if (thor_dp_hits(bdisp, bdisp + bdisp_size)) return 3;
    if (!win || !win_size || thor_dp_hits(win, win + win_size)) return 4;
    return 0;
}

// The port without USB-C messages, once a second. on: wanted; power: USB online (or not known); alive: the screen answered on AUX.
enum {THOR_DP_NONE, THOR_DP_PLUG, THOR_DP_UNPLUG};
struct thor_dp_port {uint8_t up, tries, miss; uint16_t age, wait;};
static inline int thor_dp_step(struct thor_dp_port *p, int on, int power, int alive) {
    if (!on || !power) {
        const int was = p->up;
        p->up = p->tries = p->miss = 0; p->age = p->wait = 0;
        return was ? THOR_DP_UNPLUG : THOR_DP_NONE;
    }
    if (!p->up) {
        if (p->wait) {--p->wait; return THOR_DP_NONE;}
        p->up = 1; p->miss = 0; p->age = 0;
        if (p->tries < 3) ++p->tries;
        return THOR_DP_PLUG;
    }
    if (p->age < 5) ++p->age;
    if (alive) {p->miss = 0; p->tries = 0; return THOR_DP_NONE;}
    if (p->age < 5 || ++p->miss < 3) return THOR_DP_NONE;
    p->up = 0; p->wait = p->tries < 3 ? 5 : 30;   // three looks close together, then one every half minute
    return THOR_DP_UNPLUG;
}
#endif
