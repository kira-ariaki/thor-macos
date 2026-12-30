// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor input survey (ThorInputProbe.cpp, boot argument thor-input=1): board facts and the pure logic around them.
// Nothing here touches hardware. Host-tested by ThorInputProbeTests.cpp. C and C++.
// Sources:
//   MN = projects/s9-unixnu/ref/pogo/gcc-sm8550.c (mainline), DT = hw/thor/thor-openabl.dts (OpenABL's tree, matches live Thor),
//   AU = projects/s9-unixnu/docs/thor-input-audit.md.
#ifndef THOR_INPUT_BOARD_H
#define THOR_INPUT_BOARD_H
#include <stdint.h>

// GCC, DT clock-controller@100000 reg <0x100000 0x1f4200> (DT:1093-1095).
#define THOR_IN_GCC_BASE 0x00100000ULL
#define THOR_IN_GCC_VOTE1 0x52008          // enable_reg of the QUP1, I2C-hub branches below (MN:2275 etc.)
#define THOR_IN_GCC_VOTE2 0x52010          // enable_reg of the QUP2 branches below (MN:2499 etc.)
// QUP1 SE4 (top touch, i2c@a90000), AU 1.4. All BRANCH_HALT_VOTED on THOR_IN_GCC_VOTE1.
#define THOR_IN_S4_CBCR 0x184e4            // gcc_qupv3_wrap1_s4_clk       bit 26 (MN:2271-2276)
#define THOR_IN_W1_CORE2X 0x23294          // gcc_qupv3_wrap1_core_2x_clk  bit 18 (MN:2173-2178)
#define THOR_IN_W1_CORE 0x23284            // gcc_qupv3_wrap1_core_clk     bit 19 (MN:2186-2191)
#define THOR_IN_W1_MAHB 0x2327c            // gcc_qupv3_wrap_1_m_ahb_clk   bit 20 (MN:2513-2520)
#define THOR_IN_W1_SAHB 0x23280            // gcc_qupv3_wrap_1_s_ahb_clk   bit 21 (MN:2528-2535)
#define THOR_IN_S4_RCG 0x184f0             // gcc_qupv3_wrap1_s4_clk_src cmd_rcgr, DFS (MN:790-791, 3289)
#define THOR_IN_V1_S4 (1u << 26)
#define THOR_IN_V1_W1_CORE2X (1u << 18)
#define THOR_IN_V1_W1_CORE (1u << 19)
#define THOR_IN_V1_W1_MAHB (1u << 20)
#define THOR_IN_V1_W1_SAHB (1u << 21)
// QUP2 SE7 (gamepad UART, serial@89c000), AU 2.1. All BRANCH_HALT_VOTED on THOR_IN_GCC_VOTE2.
#define THOR_IN_S7_CBCR 0x1e88c            // gcc_qupv3_wrap2_s7_clk       bit 17 (MN:2495-2500)
#define THOR_IN_W2_CORE2X 0x23004          // gcc_qupv3_wrap2_core_2x_clk  bit 3  (MN:2343-2348)
#define THOR_IN_W2_CORE 0x233d4            // gcc_qupv3_wrap2_core_clk     bit 0  (MN:2356-2361)
#define THOR_IN_W2_MAHB 0x233cc            // gcc_qupv3_wrap_2_m_ahb_clk   bit 2  (MN:2543-2550)
#define THOR_IN_W2_SAHB 0x233d0            // gcc_qupv3_wrap_2_s_ahb_clk   bit 1  (MN:2558-2565)
#define THOR_IN_S7_RCG 0x1e898             // gcc_qupv3_wrap2_s7_clk_src cmd_rcgr, DFS (MN:998-999, 3300)
#define THOR_IN_V2_S7 (1u << 17)
#define THOR_IN_V2_W2_CORE2X (1u << 3)
#define THOR_IN_V2_W2_CORE (1u << 0)
#define THOR_IN_V2_W2_MAHB (1u << 2)
#define THOR_IN_V2_W2_SAHB (1u << 1)
// I2C hub SE3 (bottom touch, i2c@98c000), AU 4. All BRANCH_HALT_VOTED on THOR_IN_GCC_VOTE1.
#define THOR_IN_S3_CBCR 0x17058            // gcc_qupv3_i2c_s3_clk         bit 13 (MN:2032-2037)
#define THOR_IN_HUB_CORE 0x23144           // gcc_qupv3_i2c_core_clk       bit 8  (MN:1965-1970)
#define THOR_IN_HUB_SAHB 0x23140           // gcc_qupv3_i2c_s_ahb_clk      bit 7  (MN:2158-2165)
#define THOR_IN_S3_RCG 0x1705c             // gcc_qupv3_i2c_s3_clk_src cmd_rcgr, clk_rcg2_ops, not DFS (MN:573-583)
#define THOR_IN_V1_S3 (1u << 13)
#define THOR_IN_V1_HUB_CORE (1u << 8)
#define THOR_IN_V1_HUB_SAHB (1u << 7)
// RCG registers read: CMD_RCGR +0, CFG_RCGR +4, and for the two DFS sources SE_CMD_DFSR +0x14 (clk-rcg2.c SE_CMD_DFSR_OFFSET).
#define THOR_IN_RCG_CMD 0x0
#define THOR_IN_RCG_CFG 0x4
#define THOR_IN_RCG_DFSR 0x14
#define THOR_IN_CBCR_CLK_OFF (1u << 31)

// TLMM, DT pinctrl@f100000 reg <0xf100000 0x300000> (DT:4566-4568); pinctrl-sm8550.c ctl_reg = 0x1000*gpio, io_reg = +4.
#define THOR_IN_TLMM_BASE 0x0f100000ULL
#define THOR_IN_TLMM_STRIDE 0x1000u
#define THOR_IN_TLMM_CTL 0x0
#define THOR_IN_TLMM_IO 0x4
// DT:4576 gpio-reserved-ranges = <0x20 0x08>: GPIO 32..39 are never mapped or read.
#define THOR_IN_RESERVED_FIRST 32u
#define THOR_IN_RESERVED_LAST 39u
// Pins surveyed (AU 6 step 1): MCU enable 12, bottom touch reset/irq 14/15, lid 17, hub SE3 SDA/SCL 22/23, top touch reset/irq
// 24/25, AYN key 41, QUP1 SE4 SDA/SCL 44/45, QUP2 SE7 UART 74/75, MCU 3V3 enable 99, bottom touch rails 102/144.
#define THOR_IN_PIN_LIST 12u, 14u, 15u, 17u, 22u, 23u, 24u, 25u, 41u, 44u, 45u, 74u, 75u, 99u, 102u, 144u
#define THOR_IN_NPINS 16u
#define THOR_IN_PIN_KEY 41u                // gpio-keys-ayn "AYN Key", gpios <&tlmm 0x29 ACTIVE_LOW> (DT:8410-8421)
#define THOR_IN_PIN_LID 17u                // gpio-keys-lid "Hall Lid Sensor", gpios <&tlmm 0x11 ACTIVE_LOW> (DT:8423-8436)
#define THOR_IN_PIN_LIMIT 210u             // DT gpio-ranges <... 0 0 0xd3>: GPIO 0..210

// Serial engines (DT reg): i2c@a90000 (DT:2055), serial@89c000 (DT:1528), i2c@98c000 (DT:1642). One 4 KiB page each is mapped.
#define THOR_IN_SE4_BASE 0x00a90000ULL
#define THOR_IN_SE7_BASE 0x0089c000ULL
#define THOR_IN_SE3_BASE 0x0098c000ULL
// GENI registers read (qcom-geni-se.h, i2c-qcom-geni.c), all inside the first page.
#define THOR_IN_GENI_STATUS 0x40           // SE_GENI_STATUS
#define THOR_IN_GENI_CLK_CFG 0x48          // GENI_SER_M_CLK_CFG
#define THOR_IN_GENI_IF_DISABLE 0x64       // GENI_IF_DISABLE_RO
#define THOR_IN_GENI_FW_REV 0x68           // GENI_FW_REVISION_RO, protocol in 15:8
#define THOR_IN_GENI_SCL 0x278             // SE_I2C_SCL_COUNTERS
#define THOR_IN_GENI_DMA_IF_EN 0xE20       // SE_DMA_IF_EN_RO

// Debounce and poll (task: 16 ms poll, 32 ms on both edges).
#define THOR_IN_POLL_MS 16u
#define THOR_IN_DEBOUNCE_MS 32u
#define THOR_IN_SURVEY_AT_MS 20000u
#define THOR_IN_HOME_MASK (1u << 0)        // NativeHidInput report 2 bit 0: Consumer Menu (Home)
#define THOR_IN_HOME_MS 80u
// thor-input=3: the AYN key sends Mission Control (Left Ctrl + Up Arrow on report 1). NativeHidInput takes mask bit 0x80 as that
// keyboard chord (patches-external/ShengHidInput.patch, NATIVE_HID_CHORD_BIT); it never enters report 2, whose
// bits are 0..3 (0x0f).
#define THOR_IN_CHORD_MASK (1u << 7)
#define THOR_IN_CHORD_MS 80u
#define THOR_IN_REPORT2_BITS 0x0fu
// thor-ayn=1 (with thor-input=3..6, default 0): instead of the 80 ms chord above, the key's own edges. Each mask is one event, not a
// level: NativeHidInput (patches-external/ShengHidInput.patch, NATIVE_HID_AYN_DOWN/_UP) presses or releases
// Ctrl+Opt+Cmd+F13 on report 1 and leaves report 2 alone, so a volume press during the hold does not release the chord. PocketDeck's
// Host tells a short from a long press.
#define THOR_AYN_DOWN (1u << 6)
#define THOR_AYN_UP (1u << 5)
#define THOR_AYN_HOLD_MAX_MS 2000u         // released by itself after this long: a stuck pin must not hold three modifiers down

// native_thor_input_survey[] layout.
enum {
    TIS_STATE,      // 0 not started, 1 thread started, 2 waiting for 20 s, 3 survey done; negative: failed step
    TIS_T_MS,       // uptime (ms) at the survey
    TIS_VOTE1, TIS_VOTE2,
    TIS_S4, TIS_W1_CORE2X, TIS_W1_CORE, TIS_W1_MAHB, TIS_W1_SAHB, TIS_S4_RCG_CMD, TIS_S4_RCG_CFG, TIS_S4_RCG_DFSR,
    TIS_S7, TIS_W2_CORE2X, TIS_W2_CORE, TIS_W2_MAHB, TIS_W2_SAHB, TIS_S7_RCG_CMD, TIS_S7_RCG_CFG, TIS_S7_RCG_DFSR,
    TIS_S3, TIS_HUB_CORE, TIS_HUB_SAHB, TIS_S3_RCG_CMD, TIS_S3_RCG_CFG,
    TIS_PINS,                               // THOR_IN_NPINS pairs: CTL, IO, in THOR_IN_PIN_LIST order
    TIS_SE = TIS_PINS + 2 * THOR_IN_NPINS,  // 3 engines (SE4, SE7, SE3) x TIS_SE_WORDS
    TIS_SE_WORDS = 7,                       // gate word, FW_REVISION, IF_DISABLE, GENI_STATUS, CLK_CFG, SCL_COUNTERS, DMA_IF_EN_RO
    TIS_MAPFAIL = TIS_SE + 3 * TIS_SE_WORDS,// bit per window that did not map
    TIS_WORDS
};
// Gate word: bit i = branch i of the engine on (branch order as in the enum), THOR_IN_GATE_* below.
#define THOR_IN_GATE_READ (1u << 8)        // every branch on: the six registers were read
#define THOR_IN_GATE_GATED (1u << 9)       // some branch off: the engine window was not touched
#define THOR_IN_GATE_NOMAP (1u << 10)      // the engine page did not map
// native_thor_input_keys[] layout.
enum {
    TIK_STATE,      // 0 off, 1 polling; negative: failed step
    TIK_POLLS, TIK_PRESSES, TIK_RELEASES, TIK_LID_CHANGES,
    TIK_KEY_LEVEL,  // debounced IO level (1 released, 0 pressed)
    TIK_LID_LEVEL,  // debounced IO level (1 open, 0 closed)
    TIK_SINK_TRUE, TIK_SINK_FALSE,           // sheng_buttons_press returns
    TIK_SPAWN_FAIL, // sender thread could not start
    TIK_DROPPED,    // presses not sent because THOR_IN_MAX_INFLIGHT senders were still running
    TIK_INFLIGHT_MAX,// most sender threads alive at once
    TIK_RING_NEXT,  // next slot of the ring below
    TIK_RING,       // 8 uptimes (ms) of the last presses
    TIK_AYN = TIK_RING + 8,  // thor-ayn: 0 off, else 1 | holds cut at THOR_AYN_HOLD_MAX_MS << 8 | edges without a HID sink << 16
    TIK_AYN_DOWNS, TIK_AYN_UPS,
    TIK_WORDS
};

#define THOR_IN_MAX_INFLIGHT 4u
#define THOR_IN_SURVEY_WORDS 80u           // declared size of native_thor_input_survey (>= TIS_WORDS)
#define THOR_IN_KEYS_WORDS 24u             // declared size of native_thor_input_keys (>= TIK_WORDS)

// A pin may be mapped and read: inside the TLMM and not one of the reserved 32..39. A macro so C++ can use it in a static_assert.
#define THOR_IN_PIN_ALLOWED(pin) ((pin) <= THOR_IN_PIN_LIMIT && !((pin) >= THOR_IN_RESERVED_FIRST && (pin) <= THOR_IN_RESERVED_LAST))
static inline int thor_in_pin_allowed(unsigned pin) {return THOR_IN_PIN_ALLOWED(pin);}
#ifdef __cplusplus
template <unsigned N> constexpr bool thor_in_pins_ok_ce(const unsigned (&pins)[N]) {
    for (unsigned i = 0; i < N; ++i) if (!THOR_IN_PIN_ALLOWED(pins[i])) return false;
    return true;
}
#endif
static inline int thor_in_pins_ok(const unsigned *pins, unsigned n) {
    for (unsigned i = 0; i < n; ++i) if (!thor_in_pin_allowed(pins[i])) return 0;
    return 1;
}
static inline uint64_t thor_in_tlmm_page(unsigned pin) {return THOR_IN_TLMM_BASE + (uint64_t)pin * THOR_IN_TLMM_STRIDE;}
// A voted branch runs when CLK_OFF is clear, or when it is hardware-gated (bit 1) and its vote bit is set (Gt9916Probe.cpp branchOn).
static inline int thor_in_branch_on(uint32_t cbcr, uint32_t vote, uint32_t bit) {
    return !(cbcr & THOR_IN_CBCR_CLK_OFF) || ((cbcr & 2u) && (vote & bit));
}

// The engine gate: bit i set when branch i (cbcr[i] against vote[i] & bit[i]) runs; THOR_IN_GATE_READ only when all n run.
// The probe reads an engine's registers only with THOR_IN_GATE_READ set.
static inline uint32_t thor_in_engine_gate(const uint32_t *cbcr, const uint32_t *vote, const uint32_t *bit, unsigned n) {
    uint32_t g = 0;
    for (unsigned i = 0; i < n; ++i) if (thor_in_branch_on(cbcr[i], vote[i], bit[i])) g |= 1u << i;
    return g | (g == (1u << n) - 1u ? THOR_IN_GATE_READ : THOR_IN_GATE_GATED);
}

// Debounce: a level replaces the stable one only after it has been seen continuously for THOR_IN_DEBOUNCE_MS.
struct thor_in_deb {uint32_t since; uint8_t stable, cand, init;};
// Returns 1 when the stable level changed (new level in d->stable).
static inline int thor_in_deb_step(struct thor_in_deb *d, unsigned level, uint32_t now_ms) {
    level &= 1u;
    if (!d->init) {d->init = 1; d->stable = d->cand = (uint8_t)level; d->since = now_ms; return 0;}
    if (level == d->stable) {d->cand = d->stable; return 0;}
    if (level != d->cand) {d->cand = (uint8_t)level; d->since = now_ms; return 0;}
    if (now_ms - d->since >= THOR_IN_DEBOUNCE_MS) {d->stable = (uint8_t)level; return 1;}
    return 0;
}
struct thor_in_keys {
    struct thor_in_deb key, lid;
    uint32_t polls, presses, releases, lid_changes, ring_next, ring[8];
};
// One poll: raw IO bit 0 of the AYN key and the lid (both active low). Returns 1 on a debounced key press (send Home).
static inline int thor_in_poll(struct thor_in_keys *k, unsigned key_io, unsigned lid_io, uint32_t now_ms) {
    int press = 0;
    ++k->polls;
    if (thor_in_deb_step(&k->key, key_io, now_ms)) {
        if (k->key.stable == 0) {
            ++k->presses; press = 1;
            k->ring[k->ring_next & 7u] = now_ms; k->ring_next = (k->ring_next + 1) & 7u;
        } else ++k->releases;
    }
    if (thor_in_deb_step(&k->lid, lid_io, now_ms)) ++k->lid_changes;
    return press;
}

// thor-ayn=1: the debounced key as edges. Fed after every thor_in_poll with its counters; returns THOR_AYN_DOWN, THOR_AYN_UP or 0.
// A release without a press before it (key held when the poll started) sends nothing; every DOWN is followed by exactly one UP.
struct thor_ayn {uint32_t presses, since, downs, ups, cuts; uint8_t down;};
static inline uint32_t thor_ayn_step(struct thor_ayn *a, const struct thor_in_keys *k, uint32_t now_ms) {
    const int pressed = k->presses != a->presses;
    a->presses = k->presses;
    if (pressed && !a->down) {a->down = 1; a->since = now_ms; ++a->downs; return THOR_AYN_DOWN;}
    if (!a->down) return 0;
    const int cut = k->key.stable == 0 && now_ms - a->since >= THOR_AYN_HOLD_MAX_MS;
    if (k->key.stable == 0 && !cut) return 0;
    a->down = 0; ++a->ups; a->cuts += cut ? 1u : 0u;
    return THOR_AYN_UP;
}
static inline uint32_t thor_ayn_word(uint32_t cuts, uint32_t lost) {
    return 1u | (cuts > 0xffu ? 0xffu : cuts) << 8 | (lost > 0xffffu ? 0xffffu : lost) << 16;
}
// The [thor ayn] row (BootLog.c, LogPower; only with thor-ayn=1): rep = keyboard reports sent (2 per edge) and the last result.
#define THOR_AYN_FMT "[thor ayn] A down=%u up=%u cut=%u lost=%u rep=%u/%x"

// ---- thor-input=2 (docs/thor-port-plan.md, T9 result; the device owner 2026-12-15 12:07): three TLMM writes, then SE4 I2C setup and the
// FT5426 identity reads. thor-input=1 never reaches any of this.
// TLMM CTL fields (MN2 = ref/pogo/pinctrl-sm8550.c:38-46): pull bits 1:0, func 5:2, drive 8:6, oe 9, i2c_pull 13. IO: in 0, out 1.
#define THOR_IN_CTL_PULL_MASK 3u
#define THOR_IN_CTL_FUNC_MASK (15u << 2)
#define THOR_IN_CTL_OE (1u << 9)
#define THOR_IN_IO_IN 1u
#define THOR_IN_IO_OUT 2u
#define THOR_IN_PULL_NONE 0u               // pinctrl-msm.c:326-330 MSM_NO_PULL .. MSM_PULL_UP
#define THOR_IN_PULL_DOWN 1u
#define THOR_IN_PULL_UP 3u
#define THOR_IN_PIN_TS_RESET 24u           // touchscreen@38 reset-gpios <&tlmm 0x18 ACTIVE_LOW> (DT:2079)
#define THOR_IN_PIN_TS_IRQ 25u             // interrupts <0x19 0x02> (DT:2077-2078)
#define THOR_IN_PIN_SDA 44u                // qup-i2c4-data-clk-state, qup1_se4 (DT:5080-5086)
#define THOR_IN_PIN_SCL 45u
// Pin 24's pull while it drives: pull-up, the DT's ts-p-rst-default-state (DT:5567-5572, bias-pull-up), which the driver core applies
// as the "default" pinctrl state before edt_ft5x06_ts_probe requests the reset GPIO. Its drive-strength 8 mA is not applied (not in the
// approved write set); the field keeps the handover value.
#define THOR_IN_TS_RESET_PULL THOR_IN_PULL_UP
// The write allow-list: the only TLMM pins whose CTL/IO the probe may store to. Anything else is refused at compile time (static_assert
// on every write site's pin) and again at run time (thor_in_write_pin_allowed before every store).
// thor-input=3 adds SDA/SCL 44/45 (device owner 2026-12-15, docs/thor-port-plan.md "T10 result"), but only for the mux test: their stores go
// through one function whose only accepted values are thor_in_mux_value_ok's two (the CTL read at the start of the test with func
// cleared, and that exact CTL). The plain store (W1/W2/W3) refuses them: thor_in_plain_write_pin_allowed.
#define THOR_IN_WRITE_PIN_LIST THOR_IN_PIN_KEY, THOR_IN_PIN_LID, THOR_IN_PIN_TS_RESET, THOR_IN_PIN_SDA, THOR_IN_PIN_SCL
#define THOR_IN_NWRITE_PINS 5u
#define THOR_IN_NMUX_PINS 2u
#define THOR_IN_MUX_PIN(pin) ((pin) == THOR_IN_PIN_SDA || (pin) == THOR_IN_PIN_SCL)
#define THOR_IN_WRITE_PIN_ALLOWED(pin) ((pin) == THOR_IN_PIN_KEY || (pin) == THOR_IN_PIN_LID || (pin) == THOR_IN_PIN_TS_RESET || \
                                        THOR_IN_MUX_PIN(pin))
#define THOR_IN_PLAIN_WRITE_PIN_ALLOWED(pin) (THOR_IN_WRITE_PIN_ALLOWED(pin) && !THOR_IN_MUX_PIN(pin))
static inline int thor_in_write_pin_allowed(unsigned pin) {return THOR_IN_WRITE_PIN_ALLOWED(pin) && THOR_IN_PIN_ALLOWED(pin);}
static inline int thor_in_plain_write_pin_allowed(unsigned pin) {return THOR_IN_PLAIN_WRITE_PIN_ALLOWED(pin) && THOR_IN_PIN_ALLOWED(pin);}
static inline int thor_in_mux_pin_allowed(unsigned pin) {return THOR_IN_MUX_PIN(pin) && thor_in_write_pin_allowed(pin);}
#ifdef __cplusplus
constexpr bool thor_in_write_list_ok_ce() {
    constexpr unsigned list[] = {THOR_IN_WRITE_PIN_LIST};
    for (unsigned p : list) if (!THOR_IN_WRITE_PIN_ALLOWED(p) || !THOR_IN_PIN_ALLOWED(p)) return false;
    for (unsigned p = THOR_IN_RESERVED_FIRST; p <= THOR_IN_RESERVED_LAST; ++p) if (THOR_IN_WRITE_PIN_ALLOWED(p)) return false;
    unsigned n = 0, m = 0, plain = 0;
    for (unsigned p = 0; p <= THOR_IN_PIN_LIMIT; ++p) {
        n += THOR_IN_WRITE_PIN_ALLOWED(p) ? 1u : 0u;
        m += THOR_IN_MUX_PIN(p) ? 1u : 0u;
        plain += THOR_IN_PLAIN_WRITE_PIN_ALLOWED(p) ? 1u : 0u;
        if (THOR_IN_MUX_PIN(p) && !THOR_IN_WRITE_PIN_ALLOWED(p)) return false;
    }
    return n == THOR_IN_NWRITE_PINS && m == THOR_IN_NMUX_PINS && plain == THOR_IN_NWRITE_PINS - THOR_IN_NMUX_PINS &&
           sizeof list / sizeof list[0] == THOR_IN_NWRITE_PINS;
}
static_assert(thor_in_write_list_ok_ce(), "TLMM write allow-list is exactly 41, 17, 24, 44, 45 (44/45 mux only) and none of 32..39");
#endif

// Read-modify-write values. Each changes only the named field of the value read.
static inline uint32_t thor_in_ctl_with_pull(uint32_t ctl, unsigned pull) {
    return (ctl & ~THOR_IN_CTL_PULL_MASK) | (pull & THOR_IN_CTL_PULL_MASK);
}
// msm_gpio_direction_output (pinctrl-msm.c:576-601) sets only oe in CTL; the pull goes in the same store (see THOR_IN_TS_RESET_PULL).
static inline uint32_t thor_in_ctl_output(uint32_t ctl, unsigned pull) {return thor_in_ctl_with_pull(ctl, pull) | THOR_IN_CTL_OE;}
static inline uint32_t thor_in_io_out(uint32_t io, unsigned level) {return level ? (io | THOR_IN_IO_OUT) : (io & ~THOR_IN_IO_OUT);}
// Preconditions, against the T9 handover values: a key/lid pin must be a GPIO input (func 0, oe 0); the reset pin must be func 0.
static inline int thor_in_is_gpio_input(uint32_t ctl) {return !(ctl & THOR_IN_CTL_FUNC_MASK) && !(ctl & THOR_IN_CTL_OE);}
static inline int thor_in_is_gpio(uint32_t ctl) {return !(ctl & THOR_IN_CTL_FUNC_MASK);}

// The touch reset release as edt_ft5x06 does it (LX/edt-ft5x06.c:1197-1238): devm_gpiod_get_optional(GPIOD_OUT_HIGH) on an ACTIVE_LOW
// line drives it physically low through msm_gpio_direction_output, which writes IO out first and then sets CTL oe
// (pinctrl-msm.c:587-596); usleep_range(5000, 6000); gpiod_set_value(0) drives it physically high; msleep(300).
enum {THOR_IN_OP_IO = 1, THOR_IN_OP_CTL = 2, THOR_IN_OP_SLEEP = 3};
struct thor_in_op {uint32_t kind, value;};
#define THOR_IN_RESET_ASSERT_MS 5u
#define THOR_IN_RESET_SETTLE_MS 300u
#define THOR_IN_RESET_OPS 5u
static inline unsigned thor_in_reset_plan(uint32_t ctl, uint32_t io, struct thor_in_op *ops) {
    ops[0].kind = THOR_IN_OP_IO; ops[0].value = thor_in_io_out(io, 0);
    ops[1].kind = THOR_IN_OP_CTL; ops[1].value = thor_in_ctl_output(ctl, THOR_IN_TS_RESET_PULL);
    ops[2].kind = THOR_IN_OP_SLEEP; ops[2].value = THOR_IN_RESET_ASSERT_MS;
    ops[3].kind = THOR_IN_OP_IO; ops[3].value = thor_in_io_out(io, 1);
    ops[4].kind = THOR_IN_OP_SLEEP; ops[4].value = THOR_IN_RESET_SETTLE_MS;
    return THOR_IN_RESET_OPS;
}

// SE4 setup. Offsets: LX2 = linux include/linux/soc/qcom/geni-se.h, LX3 = drivers/soc/qcom/qcom-geni-se.c (torvalds master 9e74372f).
#define THOR_IN_GENI_FORCE_DEFAULT 0x20    // LX2:85, FORCE_DEFAULT bit 0 (LX2:162)
#define THOR_IN_GENI_OUTPUT_CTRL 0x24      // LX2:86, DEFAULT_IO_OUTPUT_CTRL_MSK GENMASK(6,0) (LX3:247)
#define THOR_IN_GENI_CGC_CTRL 0x28         // LX3:205, DEFAULT_CGC_EN GENMASK(6,0) (LX3:259)
#define THOR_IN_GENI_CLK_SEL 0x7c          // LX2:94, CLK_SEL_MSK GENMASK(2,0) (LX2:184)
#define THOR_IN_GENI_GSI_EVENT_EN 0xe18    // LX3:233
#define THOR_IN_GENI_SE_IRQ_EN 0xe1c       // LX3:234
#define THOR_IN_GENI_DMA_GENERAL_CFG 0xe30 // LX3:235, AHB_SEC/DMA_AHB/DMA_TX/DMA_RX CGC_ON bits 3..0 (LX3:274-277)
// 400 kHz from a 19.2 MHz source: i2c-qcom-geni.c geni_i2c_clk_map_19p2mhz (torvalds master 9e74372f, :191-196)
// { I2C_MAX_FAST_MODE_FREQ, 2, 5, 11, 22 } = clk_div, t_high, t_low, t_cycle; written by qcom_geni_i2c_conf (:255-271) as
// clk_div << CLK_DIV_SHFT(4) | SER_CLK_EN and t_high << 20 | t_low << 10 | t_cycle. Same constants as KeyboardProbe.cpp:300-301.
#define THOR_IN_I2C_CLK_DIV 2u
#define THOR_IN_I2C_CLK_CFG ((THOR_IN_I2C_CLK_DIV << 4) | 1u)
#define THOR_IN_I2C_SCL ((5u << 20) | (11u << 10) | 22u)
#define THOR_IN_SRC_HZ 19200000ULL
// DFS: SE_CMD_DFSR bit 0 = DFS on, bits 4:1 = current level (clk-rcg2.c:1694-1699, :1755). -1 when DFS is off or the level is
// outside the 8 perf registers.
static inline int thor_in_dfs_level(uint32_t dfsr) {
    if (!(dfsr & 1u)) return -1;
    const unsigned level = (dfsr >> 1) & 15u;
    return level < 8u ? (int)level : -1;
}
// FT5426 at 0x38 (DT:2072-2074). Identity registers as edt_ft5x06_ts_identify reads them (LX/edt-ft5x06.c:845-936); 0x00 = device mode.
#define THOR_IN_FT_ADDR 0x38u
#define THOR_IN_FT_REG_LIST 0xA3u, 0x9Fu, 0xA6u, 0xA8u, 0x00u
#define THOR_IN_FT_NREGS 5u
#define THOR_IN_FT_FW_INDEX 2u             // 0xA6 in the list
#define THOR_IN_FT_FW_EXPECT 0x21u         // AU 1.2: fw_version reads 21 0a under Linux on this unit
#define THOR_IN_I2C_XFER_MS 20u            // whole cancel/abort ladder included
#define THOR_IN_I2C_TOTAL_MS 1000u
// The bus counts as stuck when SDA or SCL read low before the reset release and the same line still reads low after it.
static inline int thor_in_bus_stuck(uint32_t sda_before, uint32_t scl_before, uint32_t sda_after, uint32_t scl_after) {
    return (!(sda_before & THOR_IN_IO_IN) && !(sda_after & THOR_IN_IO_IN)) || (!(scl_before & THOR_IN_IO_IN) && !(scl_after & THOR_IN_IO_IN));
}
static inline unsigned thor_in_i2c_budget(int stuck) {return stuck ? 1u : THOR_IN_FT_NREGS;}

// native_thor_input_writes[] layout (W row).
enum {
    TIW_STATE,      // 0 not run, 1 running, 2 done; negative: failed step
    TIW_T_MS,
    TIW_FLAGS,      // THOR_IN_W_* below
    TIW_PULL24,     // pull written to pin 24 with oe
    TIW_41,         // CTL before, IO before, CTL after, IO after
    TIW_17 = TIW_41 + 4,
    TIW_24 = TIW_17 + 4,
    TIW_24_IO_LOW = TIW_24 + 4,   // pin 24 IO read back while driven low
    TIW_SDA0, TIW_SCL0,            // IO of 44/45 just before the reset release
    TIW_SDA1, TIW_SCL1, TIW_IRQ1,  // IO of 44/45/25 after it
    TIW_REFUSED,    // TLMM stores refused by the run-time allow-list check (expected 0)
    TIW_WORDS
};
#define THOR_IN_W_41 (1u << 0)
#define THOR_IN_W_17 (1u << 1)
#define THOR_IN_W_24 (1u << 2)
#define THOR_IN_W_41_REFUSED (1u << 4)
#define THOR_IN_W_17_REFUSED (1u << 5)
#define THOR_IN_W_24_REFUSED (1u << 6)
#define THOR_IN_W_STUCK (1u << 8)
// native_thor_input_i2c[] layout (L and I rows).
enum {
    TII_STATE,      // 0 not run, 1 running, 2 done; negative: the step that stopped it (ThorInputProbe.cpp i2cPart)
    TII_MS,         // duration of the I2C part
    TII_DFSR, TII_DFSR1,           // S4 SE_CMD_DFSR before and after
    TII_LEVEL,      // current DFS level (0xff: none)
    TII_KHZ,        // 8 DFS levels in kHz
    TII_SEL0 = TII_KHZ + 8,        // SE CLK_SEL before (not written)
    TII_IRQEN0,     // SE_IRQ_EN before; restored after geni_i2c_prepare
    TII_CLK1, TII_SCL1,            // CLK_CFG and SCL_COUNTERS read back after the setup
    TII_SDA2, TII_SCL2,            // TLMM IO of 44/45 after the SE io init, before the first transfer
    TII_PREP, TII_CONFIG,          // geni_i2c_prepare rc and config word
    TII_N,          // transfers started
    TII_VAL,        // 5 values (0x100: not read)
    TII_ERR = TII_VAL + THOR_IN_FT_NREGS,     // 5: result << 8 | GeniI2c error
    TII_ESTAT = TII_ERR + THOR_IN_FT_NREGS,   // 5: GeniI2c error_status
    TII_PASS = TII_ESTAT + THOR_IN_FT_NREGS,  // 1 when 0xA6 read 0x21
    TII_SE_REFUSED, // SE accesses outside the mapped page refused (expected 0)
    TII_WORDS
};
#define THOR_IN_W_WORDS 24u                // declared size of native_thor_input_writes (>= TIW_WORDS)
#define THOR_IN_I_WORDS 40u                // declared size of native_thor_input_i2c (>= TII_WORDS)
#define THOR_IN_NOT_READ 0x100u

// ---- thor-input=3: the SDA/SCL discriminator (device owner 2026-12-15, docs/thor-port-plan.md "T10 result"). After W3 and before any SE4
// store, with SE4 idle and 44/45 still at their survey CTL (func 1 qup1_se4, pull-up, oe 0): both pads to GPIO (func 0, every other
// CTL bit as read), IO of both read at once, after 100 us, 1 ms and 10 ms, then the exact original CTL back. Low as GPIO inputs with
// the pull-up -> something outside the SoC holds them; high -> SE4 was driving them.
#define THOR_IN_FUNC_SHIFT 2u
#define THOR_IN_FUNC_QUP1_SE4 1u           // DT qup-i2c4-data-clk-state function "qup1_se4"; T9/T10 read 0x2007 (func 1)
static inline unsigned thor_in_ctl_func(uint32_t ctl) {return (ctl & THOR_IN_CTL_FUNC_MASK) >> THOR_IN_FUNC_SHIFT;}
// The GPIO value: the original with the func field (bits 5:2) cleared, nothing else changed.
static inline uint32_t thor_in_ctl_gpio(uint32_t original) {return original & ~THOR_IN_CTL_FUNC_MASK;}
// The test may start only from func 1, pull-up and oe 0: then the GPIO value is an input with the pull-up, never a driver.
static inline int thor_in_mux_start_ok(uint32_t ctl) {
    return thor_in_ctl_func(ctl) == THOR_IN_FUNC_QUP1_SE4 && (ctl & THOR_IN_CTL_PULL_MASK) == THOR_IN_PULL_UP && !(ctl & THOR_IN_CTL_OE);
}
// The only two values a mux-pin store may carry: the original with func cleared, or the exact original. Anything else is refused.
// The original itself must pass thor_in_mux_start_ok, so neither value can enable the output.
static inline int thor_in_mux_value_ok(uint32_t original, uint32_t value) {
    return thor_in_mux_start_ok(original) && (value == thor_in_ctl_gpio(original) || value == original);
}
#define THOR_IN_MUX_NSAMPLES 4u            // at once, +100 us, +1 ms, +10 ms
#define THOR_IN_MUX_DELAY_US 100u
#define THOR_IN_MUX_SLEEP1_MS 1u
#define THOR_IN_MUX_SLEEP2_MS 10u
#define THOR_IN_MUX_LIMIT_US 20000u        // the pads stay in GPIO mode for less than this
#define THOR_IN_MUX_CUT_US 5000u           // the 10 ms sample is skipped (restore at once) when this much has already passed
// Sample word: bit i = IO bit 0 of 44 at sample i, bit 4+i = the same for 45; bit 8+i set when sample i was taken.
static inline uint32_t thor_in_mux_sample_bits(unsigned i, uint32_t io44, uint32_t io45) {
    return ((io44 & 1u) << i) | ((io45 & 1u) << (4u + i)) | (1u << (8u + i));
}
// native_thor_input_mux[] layout (M row).
enum {
    TIM_STATE,      // 0 not run, 1 running, 2 done; negative: the step that stopped it
    TIM_T_MS,
    TIM_FLAGS,      // THOR_IN_M_* below
    TIM_SE_STATUS,  // SE4 GENI_STATUS read just before (read only)
    TIM_CTL44, TIM_IO44, TIM_CTL45, TIM_IO45,           // at the start of the test
    TIM_SAMPLES,    // thor_in_mux_sample_bits, ORed
    TIM_BACK44, TIM_BIO44, TIM_BACK45, TIM_BIO45,       // CTL/IO read back after the restore
    TIM_GPIO_US,    // from the first GPIO store to the last restore store
    TIM_REFUSED,    // mux stores refused by muxStore (expected 0)
    TIM_WORDS
};
#define THOR_IN_M_WORDS 16u                // declared size of native_thor_input_mux (>= TIM_WORDS)
#define THOR_IN_M_RAN (1u << 0)            // pads went to GPIO and back
#define THOR_IN_M_SKIP_GATE (1u << 1)      // SE4 not readable per the survey
#define THOR_IN_M_SKIP_BUSY (1u << 2)      // GENI_STATUS not idle
#define THOR_IN_M_SKIP_CTL (1u << 3)       // CTL differs from the survey, or not func 1 / pull-up / oe 0
#define THOR_IN_M_MAPFAIL (1u << 4)
#define THOR_IN_M_REWRITE (1u << 5)        // a readback differed from the original: written once more
#define THOR_IN_M_STILL_BAD (1u << 6)      // and still differed after that
#define THOR_IN_M_CUT (1u << 7)            // a sample was skipped because THOR_IN_MUX_CUT_US had passed
#define THOR_IN_M_OVER (1u << 8)           // GPIO time reached THOR_IN_MUX_LIMIT_US
#define THOR_IN_M_REFUSED (1u << 9)        // a mux store was refused

// ---- thor-input=4: 1.8 V rail votes (device owner 2026-12-15 ~15:0x, docs/thor-port-plan.md "T11 result"). After W1/W2 and before W3:
// R1 votes ldob15 (vreg_l15b_1p8) on through active TCS 2 of the apps RSC, as AudioProbe.cpp micRail does on S9U; R2 votes ldob12
// (vreg_l12b_1p8) the same way, only when SDA, SCL or the lid still read low after R1. Each vote is the three requests of
// qcom-rpmh-regulator.c for a PMIC5 LDO turned on at its DT voltage: mode (+8) 7 = high power, voltage (+0) 1800 mV, enable (+4) 1.
// No off vote, no other resource, no other value. The PMIC is written by the AOP, never by this code (no SPMI, no PMIC window).
// Resources are looked up by name in the AOP command DB at run time (Thor DT aop-cmd-db-region@81c60000, 0x20000, DT:883-887).
#include "QcomRpmh.h"
#define THOR_IN_CMD_DB_BASE 0x81c60000ULL
#define THOR_IN_CMD_DB_BYTES 0x20000u
#define THOR_IN_RSC_DRV 0x17a20000ULL      // apps_rsc drv-2 (DT:5808-5816: reg drv-0..3, qcom,drv-id 2, qcom,tcs-offset 0xd00)
#define THOR_IN_RSC_BYTES 0x10000u
#define THOR_IN_RSC_TCS_BLOCK 0xd00u
#define THOR_IN_RAIL_TCS 2u                // active TCS 2, as micRail (TCS 0: WiFi, 1: ADSP proxy votes; both off on Thor)
#define THOR_IN_RAIL_POLL_MS 100u          // per request
#define THOR_IN_RAIL_SETTLE_MS 10u
#define THOR_IN_RAIL_IDLE_US 5000u         // TCS 2 must read idle within this before each request
#define THOR_IN_VRM_SLAVE 4u               // cmd-db.h CMD_DB_HW_VRM: address bits 18:16 of a regulator resource
#define THOR_IN_RSC_MSGID 0x10108u         // QcomRpmh.c MSGID_WRITE_RESPONSE: 4-byte payload, response requested, write
#define THOR_IN_RSC_CTL_ACTIVE (1u << 16)  // QcomRpmh.c CONTROL_ACTIVE_MODE
#define THOR_IN_RSC_CTL_TRIGGER (1u << 24)
#define THOR_IN_RSC_CMD_ISSUED (1u << 8)   // rpmh-rsc.c CMD_STATUS_ISSUED / CMD_STATUS_COMPL
#define THOR_IN_RSC_CMD_COMPL (1u << 16)
#define THOR_IN_NRAILS 2u
#define THOR_IN_NRAIL_REQS 3u
// The rails, in the order they may be voted (R1, R2). Each name is compared byte for byte including its terminating NUL.
static const char thor_in_rail_names[THOR_IN_NRAILS][8] = {"ldob15", "ldob12"};
// The requests of one vote, in the order they are sent (qcom-rpmh-regulator.c: mode, voltage, enable).
struct thor_in_rail_req {uint32_t offset, value;};
static const struct thor_in_rail_req thor_in_rail_reqs[THOR_IN_NRAIL_REQS] = {{8u, 7u}, {0u, 1800u}, {4u, 1u}};
// Index of name in thor_in_rail_names, -1 when it is not exactly one of them.
static inline int thor_in_rail_index(const char *name) {
    if (!name) return -1;
    for (unsigned r = 0; r < THOR_IN_NRAILS; ++r) {
        unsigned same = 1;
        for (unsigned i = 0; i < 8 && same; ++i) {
            same = name[i] == thor_in_rail_names[r][i];
            if (same && !name[i]) break;   // both ended here
        }
        if (same) return (int)r;
    }
    return -1;
}
// The allow-table: every rail the probe may vote, each with its own three requests. Entries 0 and 1 are thor-input=4's
// thor_in_rail_names x thor_in_rail_reqs (host test: identical). Entry 2, ldob14 (vreg_l14b_3p2, the FT5426 vcc in both upstream DTs:
// 3200000 uV, regulator-initial-mode HPM), is thor-input=5's (device owner 2026-12-15, docs/thor-port-plan.md "Upstream check").
#define THOR_IN_NRAIL_ALLOW 3u
#define THOR_IN_RAIL_L14 2u                // index of ldob14 in thor_in_rail_allow
#define THOR_IN_L14_ADDR 0x41800u          // Thor cmd-db ldob14 (Linux debugfs); thor-input=5 sends nothing when the lookup differs
#define THOR_IN_RAIL14_EXTRA_MS 50u        // thor-input=5: second IO read this long after the first (after THOR_IN_RAIL_SETTLE_MS)
struct thor_in_rail_allow_entry {char name[8]; struct thor_in_rail_req reqs[THOR_IN_NRAIL_REQS];};
static const struct thor_in_rail_allow_entry thor_in_rail_allow[THOR_IN_NRAIL_ALLOW] = {
    {"ldob15", {{8u, 7u}, {0u, 1800u}, {4u, 1u}}},
    {"ldob12", {{8u, 7u}, {0u, 1800u}, {4u, 1u}}},
    {"ldob14", {{8u, 7u}, {0u, 3200u}, {4u, 1u}}},
};
// Index of name in thor_in_rail_allow, -1 when it is not exactly one of them (same byte compare as thor_in_rail_index).
static inline int thor_in_rail_allow_index(const char *name) {
    if (!name) return -1;
    for (unsigned r = 0; r < THOR_IN_NRAIL_ALLOW; ++r) {
        unsigned same = 1;
        for (unsigned i = 0; i < 8 && same; ++i) {
            same = name[i] == thor_in_rail_allow[r].name[i];
            if (same && !name[i]) break;   // both ended here
        }
        if (same) return (int)r;
    }
    return -1;
}
// The only requests the probe may send: one of the allow-table names, with exactly one of that entry's three (offset, value) pairs.
static inline int thor_in_rail_request_ok(const char *name, uint32_t offset, uint32_t value) {
    const int e = thor_in_rail_allow_index(name);
    if (e < 0) return 0;
    for (unsigned q = 0; q < THOR_IN_NRAIL_REQS; ++q)
        if (thor_in_rail_allow[e].reqs[q].offset == offset && thor_in_rail_allow[e].reqs[q].value == value) return 1;
    return 0;
}
// A cmd-db address the vote may go to: a VRM resource (slave id 4 in bits 18:16), 256-byte aligned, no bits above 18.
static inline int thor_in_rail_address_ok(uint32_t address) {
    return address && ((address >> 16) & 7u) == THOR_IN_VRM_SLAVE && !(address & 0xffu) && address < 0x80000u;
}
// R2 runs only when R1 went out and SDA (44), SCL (45) or the lid (17) still reads low (TLMM IO bit 0).
static inline int thor_in_rail_r2_needed(int r1_sent, uint32_t io44, uint32_t io45, uint32_t io17) {
    return r1_sent && (!(io44 & THOR_IN_IO_IN) || !(io45 & THOR_IN_IO_IN) || !(io17 & THOR_IN_IO_IN));
}
// Every RSC store, as an offset from the TCS block and a value: only what qcom_rpmh_active_request (one command) and
// qcom_rpmh_finish produce for TCS THOR_IN_RAIL_TCS, with the command's address and data equal to the vote being sent.
// The caller adds THOR_IN_RSC_TCS_BLOCK; the result must lie inside the DRV window.
static inline int thor_in_rsc_store_ok(const QcomRscLayout *l, unsigned tcs, uint32_t off, uint32_t value, uint32_t cmd_address,
                                       uint32_t cmd_value) {
    if (tcs != THOR_IN_RAIL_TCS) return 0;
    if ((uint64_t)THOR_IN_RSC_TCS_BLOCK + off + 4u > THOR_IN_RSC_BYTES || (off & 3u)) return 0;
    const uint32_t base = l->tcs_stride * THOR_IN_RAIL_TCS;
    if (off == l->irq_clear) return value == (1u << THOR_IN_RAIL_TCS);
    if (off == base + l->control) return value == 0 || value == THOR_IN_RSC_CTL_ACTIVE || value == (THOR_IN_RSC_CTL_ACTIVE | THOR_IN_RSC_CTL_TRIGGER);
    if (off == base + l->wait_for_cmpl) return value == 1u;
    if (off == base + l->cmd_enable) return value == 0 || value == 1u;
    if (off == base + l->cmd_msgid) return value == THOR_IN_RSC_MSGID;
    // The command's address and data: a VRM resource plus one of the three request offsets, carrying that request's value.
    int pair = 0;
    if ((cmd_address & ~0xffu) == THOR_IN_L14_ADDR) {
        // thor-input=5: at ldob14's address only the ldob14 entry's pairs (1800 refused there; 3200 refused at any other address).
        for (unsigned q = 0; q < THOR_IN_NRAIL_REQS; ++q)
            if (thor_in_rail_allow[THOR_IN_RAIL_L14].reqs[q].offset == (cmd_address & 0xffu) &&
                thor_in_rail_allow[THOR_IN_RAIL_L14].reqs[q].value == cmd_value) pair = 1;
    } else
        for (unsigned q = 0; q < THOR_IN_NRAIL_REQS; ++q)
            if (thor_in_rail_reqs[q].offset == (cmd_address & 0xffu) && thor_in_rail_reqs[q].value == cmd_value) pair = 1;
    if (!pair || !thor_in_rail_address_ok(cmd_address & ~0xffu)) return 0;
    if (off == base + l->cmd_addr) return value == cmd_address;
    if (off == base + l->cmd_data) return value == cmd_value;
    return 0;
}
// CMD_STATUS of command 0 (read only): rpmh-rsc.c RSC_DRV_CMD_STATUS = CMD_DATA + 4 in both register layouts (0x3c / 0x40).
static inline uint32_t thor_in_rsc_cmd_status_off(const QcomRscLayout *l) {return l->tcs_stride * THOR_IN_RAIL_TCS + l->cmd_data + 4u;}
// One request's result word: tenths of a millisecond polled (capped at 0xfff), bit 12 IRQ_STATUS bit of TCS 2 seen, bit 13 command
// completed, bit 14 issued, bit 15 sent (all writes of the request stored), bit 16 the completed bit was already set just before the
// trigger store and never read clear afterwards (stale; then bit 13 alone does not prove this request). Done = bit 12, or bit 13
// without bit 16. The caller passes status_before_trigger 0 once it has seen the bit clear.
#define THOR_IN_RQ_IRQ (1u << 12)
#define THOR_IN_RQ_COMPL (1u << 13)
#define THOR_IN_RQ_ISSUED (1u << 14)
#define THOR_IN_RQ_SENT (1u << 15)
#define THOR_IN_RQ_STALE (1u << 16)
static inline uint32_t thor_in_rail_req_word(uint32_t us, int irq, uint32_t cmd_status, int sent, uint32_t status_before_trigger) {
    const uint32_t t = us / 100u > 0xfffu ? 0xfffu : us / 100u;
    return t | (irq ? THOR_IN_RQ_IRQ : 0) | (cmd_status & THOR_IN_RSC_CMD_COMPL ? THOR_IN_RQ_COMPL : 0) |
           (cmd_status & THOR_IN_RSC_CMD_ISSUED ? THOR_IN_RQ_ISSUED : 0) | (sent ? THOR_IN_RQ_SENT : 0) |
           (status_before_trigger & THOR_IN_RSC_CMD_COMPL ? THOR_IN_RQ_STALE : 0);
}
static inline int thor_in_rail_req_done(uint32_t word) {
    return (word & THOR_IN_RQ_IRQ) || ((word & THOR_IN_RQ_COMPL) && !(word & THOR_IN_RQ_STALE));
}
// IO of 44, 45, 17, 25 packed one nibble each (bits 1:0 of each IO register: in, out).
static inline uint32_t thor_in_rail_io_word(uint32_t io44, uint32_t io45, uint32_t io17, uint32_t io25) {
    return (io44 & 3u) | (io45 & 3u) << 4 | (io17 & 3u) << 8 | (io25 & 3u) << 12;
}
// native_thor_input_rail[] layout (R row).
enum {
    TIR_STATE,      // 0 not run, 1 running, 2 done; negative: the step that stopped it
    TIR_T_MS,
    TIR_FLAGS,      // THOR_IN_R_* below
    TIR_MAGIC,      // cmd-db word 1
    TIR_DRV_ID,     // RSC DRV id register (read)
    TIR_TCS_PRE,    // TCS 2 before R1: RSC_DRV_STATUS & 0xff | control & 0xff << 8 | cmd_enable & 0xffff << 16 (read)
    TIR_IRQ_EN,     // DRV IRQ_ENABLE (read only; never written)
    TIR_IO0,        // thor_in_rail_io_word before R1
    TIR_REFUSED,    // requests or RSC stores refused (expected 0)
    TIR_STEP,       // 2 steps x TIR_STEP_WORDS: cmd-db address, the 3 request words, thor_in_rail_io_word after the step
    TIR_STEP_WORDS = 5,
    TIR_WORDS = TIR_STEP + THOR_IN_NRAILS * TIR_STEP_WORDS,
    // thor-input=5 uses step 0 for ldob14 (address as found in cmd-db, 3 request words, IO THOR_IN_RAIL_SETTLE_MS after) plus:
    TIR_IO50 = TIR_WORDS,  // thor_in_rail_io_word another THOR_IN_RAIL14_EXTRA_MS later
    TIR_X_WORDS
};
#define THOR_IN_R_WORDS 24u                // declared size of native_thor_input_rail (>= TIR_WORDS)
#define THOR_IN_R_R1 (1u << 0)             // R1's three requests went out
#define THOR_IN_R_R2 (1u << 1)             // R2's three requests went out
#define THOR_IN_R_R2_SKIPPED (1u << 2)     // R2 not needed: 44, 45 and 17 all read high after R1
#define THOR_IN_R_NO_DB (1u << 3)          // cmd-db copy could not be allocated or mapped
#define THOR_IN_R_BAD_MAGIC (1u << 4)      // cmd-db magic != 0x0c0330db: no rail step
#define THOR_IN_R_NO_L15 (1u << 5)         // ldob15 lookup failed (or not a VRM address): no rail step at all
#define THOR_IN_R_NO_L12 (1u << 6)         // ldob12 lookup failed (or not a VRM address): no rail step at all
#define THOR_IN_R_NO_RSC (1u << 7)         // RSC window did not map
#define THOR_IN_R_BUSY (1u << 8)           // TCS 2 RSC_DRV_STATUS not idle (bit 0 clear) before a request: no further request
#define THOR_IN_R_REFUSED (1u << 9)        // a request or store was refused
#define THOR_IN_R_NO_LOCK (1u << 10)       // AppsSmmuLock not held
#define THOR_IN_R_PIN_MAP (1u << 11)       // a read-only pin page did not map
#define THOR_IN_R_R2_NOT_RUN (1u << 12)    // R1 did not go out, so R2 was not considered
#define THOR_IN_R_NOT_DONE (1u << 13)      // a request sent but not seen done within THOR_IN_RAIL_POLL_MS (it still counts as sent)
// thor-input=5 only (never set by thor-input=4):
#define THOR_IN_R_L14 (1u << 14)           // ldob14's three requests went out
#define THOR_IN_R_NO_L14 (1u << 15)        // ldob14 lookup failed (or not a VRM address): nothing sent
#define THOR_IN_R_L14_ADDR (1u << 16)      // ldob14 found at an address other than THOR_IN_L14_ADDR (logged in step 0): nothing sent
#define THOR_IN_R_MODE5 (1u << 17)         // the rail words are thor-input=5's (BootLog prints R5 instead of R)
// The R5 row (BootLog.c; host test checks it is the string BootLog prints and its worst-case length).
#define THOR_IN_R5_FMT "[thor input] R5 st=%d fl=%x ref=%u a=%x d=%s q=%x,%x,%x io10=%x io60=%x"
#endif
