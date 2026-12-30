// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorInputBoard.h (ThorInputProbe.cpp, thor-input=1 and 2): the key/lid debounce, the pin-list guard, the engine gate,
// the survey layout BootLog.c prints by index, and for thor-input=2 the TLMM write allow-list, the CTL/IO read-modify-write values, the
// touch-reset sequence, the I2C timing constants, the DFS level decode and the stuck-bus budget; for thor-input=3 the mux-test store
// values (only "original with func cleared" and "exact original" pass), the mux pins' place on the allow-lists, the sample bits, the
// M row layout and the chord mask; for thor-input=4 the rail allow-list (only ldob15/ldob12 x (+8,7) (+0,1800) (+4,1) pass), the RSC
// store allow-list against every write qcom_rpmh_active_request/finish produce for TCS 2 in both register layouts, the R2 rule (only when
// 44, 45 or 17 still reads low), the request word and the R row layout; for thor-input=5 the ldob14 allow-table entry ((+8,7) (+0,3200)
// (+4,1) only; 3200 refused for ldob15/ldob12 and 1800 for ldob14, also in the RSC store guard by address), its cmd-db lookup, and the
// R5 row (same text as BootLog.c, worst case under 240); for thor-tlmm-dump (ThorTlmmDump.h) the pin walk (exactly 202
// pins, never 32..39 or >= 210) and the DA/DB row formatter (every row under 240 bytes, parsed back to the same pin:ctl/io list for
// random data, missing pins as "?"); for thor-input=6 (ThorTouch.h) the frame decode against an edt-ft5x06 isr transcription (known
// bytes incl. reserved/up/id, and 200k random frames), the contact rules, the map for all 8 values on the four corners and the
// rotate=3 derivation over every system pixel, the HID bounds through NativeHidInput's transformCoordinate, the retry policy, the
// real GeniI2c.c buffered read against an engine model with every SE4 store checked by thor_touch_store_ok, and the [thor touch]
// rows (texts used once in BootLog.c, worst cases under 240); T17: TD_STATUS nibble 0xF decoded (Linux idle frame -> nothing, a down
// record -> its contact), 11..14 dropped, the store guard's TX_FIFO/RX_LEN sets and the read pairs, the 0x80..0xBF snapshot through
// GeniI2c.c against the Linux register file, the G rows equal to that file's lines, and the raw capture (C/H/F).
// Build: cc -std=c11 -Wall -Wextra -Werror -c package/QcomRpmh.c -o QcomRpmh.o &&
//        cc -std=c11 -Wall -Wextra -Werror -c package/GeniI2c.c -o GeniI2c.o &&
//        c++ -std=c++17 -Wall -Wextra -Werror package/ThorInputProbeTests.cpp QcomRpmh.o GeniI2c.o
#include "ThorInputBoard.h"
#include "ThorTlmmDump.h"
#include "ThorTouch.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>

static int failures;
#define CHECK(cond) do {if (!(cond)) {printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++failures;}} while (0)

// Runs a level trace through thor_in_poll at the probe's 16 ms period. trace: one char per poll, 'H' released/open, 'L' pressed.
struct run {unsigned presses, releases, lid, sends;};
static run feed(const char *key, const char *lid, thor_in_keys *k) {
    run r = {0, 0, 0, 0};
    uint32_t t = 1000;
    for (unsigned i = 0; key[i]; ++i, t += THOR_IN_POLL_MS) {
        const unsigned l = lid ? (lid[i] == 'L' ? 0u : 1u) : 1u;
        r.sends += (unsigned)thor_in_poll(k, key[i] == 'L' ? 0u : 1u, l, t);
    }
    r.presses = k->presses; r.releases = k->releases; r.lid = k->lid_changes;
    return r;
}

static void test_debounce() {
    // 1. Idle released: nothing.
    {thor_in_keys k = {}; run r = feed("HHHHHHHHHH", nullptr, &k); CHECK(r.presses == 0 && r.releases == 0 && r.sends == 0);}
    // 2. Bounces shorter than 32 ms (one or two low samples = 16 ms span) are ignored.
    {thor_in_keys k = {}; run r = feed("HHHLHHHLLHHHLHLHLHHH", nullptr, &k); CHECK(r.presses == 0 && r.releases == 0 && r.sends == 0);}
    // 3. A clean press (held 160 ms) then release: one press, one release, one send.
    {thor_in_keys k = {}; run r = feed("HHHLLLLLLLLLLHHHHHH", nullptr, &k);
     CHECK(r.presses == 1 && r.releases == 1 && r.sends == 1); CHECK(k.key.stable == 1);}
    // 4. Press with contact bounce on both edges: still counted once each.
    {thor_in_keys k = {}; run r = feed("HHLHLLHLLLLLLLLHLHLHHHHHH", nullptr, &k); CHECK(r.presses == 1 && r.releases == 1 && r.sends == 1);}
    // 5. A release glitch shorter than 32 ms in the middle of a hold does not split it into two presses.
    {thor_in_keys k = {}; run r = feed("HHLLLLLLHHLLLLLLHHHHH", nullptr, &k); CHECK(r.presses == 1 && r.releases == 1 && r.sends == 1);}
    // 6. Exactly 32 ms (three samples 0, 16, 32 ms) is accepted; the next level needs its own 32 ms.
    {thor_in_keys k = {}; run r = feed("HHLLLHHH", nullptr, &k); CHECK(r.presses == 1 && r.releases == 1);}
    // 7. Three presses: counted 3 times, the ring holds their press times in order.
    {thor_in_keys k = {}; run r = feed("HHLLLLHHHHLLLLHHHHLLLLHHHH", nullptr, &k);
     CHECK(r.presses == 3 && r.releases == 3 && r.sends == 3 && k.ring_next == 3);
     CHECK(k.ring[0] < k.ring[1] && k.ring[1] < k.ring[2] && k.ring[1] - k.ring[0] == 8 * THOR_IN_POLL_MS);
     CHECK(k.ring[0] == 1000 + 4 * THOR_IN_POLL_MS);}   // accepted on the third low sample (index 4), 32 ms after the first
    // 8. Ring wraps after 8.
    {thor_in_keys k = {};
     char trace[400] = {0}; unsigned n = 0;
     for (unsigned p = 0; p < 10; ++p) {for (unsigned i = 0; i < 4; ++i) trace[n++] = 'H'; for (unsigned i = 0; i < 4; ++i) trace[n++] = 'L';}
     trace[n++] = 'H'; trace[n++] = 'H'; trace[n++] = 'H'; trace[n++] = 'H';
     run r = feed(trace, nullptr, &k); CHECK(r.presses == 10 && k.ring_next == 2);}
    // 9. Lid: active low, changes counted on both edges after 32 ms, its bounces ignored, and it never sends.
    {thor_in_keys k = {}; run r = feed("HHHHHHHHHHHHHHHH", "HHLHLLLLLLLHLHHH", &k);
     CHECK(r.lid == 2 && r.sends == 0 && r.presses == 0 && k.lid.stable == 1);}
    // 10. Starting with the key held (low at the first poll) takes that as the stable level: no press until it is released and pressed.
    {thor_in_keys k = {}; run r = feed("LLLLLHHHHLLLL", nullptr, &k); CHECK(r.presses == 1 && r.releases == 1);}
}

static void test_pins() {
    constexpr unsigned list[] = {THOR_IN_PIN_LIST};
    CHECK(sizeof list / sizeof list[0] == THOR_IN_NPINS);
    CHECK(thor_in_pins_ok(list, THOR_IN_NPINS));
    static_assert(thor_in_pins_ok_ce(list), "survey pin list must avoid 32..39");
    for (unsigned p = 32; p <= 39; ++p) CHECK(!thor_in_pin_allowed(p));
    CHECK(thor_in_pin_allowed(31) && thor_in_pin_allowed(40) && thor_in_pin_allowed(210) && !thor_in_pin_allowed(211));
    for (unsigned bad = 32; bad <= 39; ++bad) {
        unsigned with[THOR_IN_NPINS + 1];
        for (unsigned i = 0; i < THOR_IN_NPINS; ++i) with[i] = list[i];
        with[THOR_IN_NPINS] = bad;
        CHECK(!thor_in_pins_ok(with, THOR_IN_NPINS + 1));
    }
    constexpr unsigned withReserved[] = {12, 35, 41};
    static_assert(!thor_in_pins_ok_ce(withReserved), "the guard rejects a reserved pin");
    CHECK(thor_in_tlmm_page(41) == 0xf129000ULL && thor_in_tlmm_page(144) == 0xf190000ULL);
}

static void test_gate() {
    const uint32_t vote[5] = {THOR_IN_V1_S4 | THOR_IN_V1_W1_CORE2X | THOR_IN_V1_W1_CORE | THOR_IN_V1_W1_MAHB | THOR_IN_V1_W1_SAHB,
                              0, 0, 0, 0};
    uint32_t v[5]; for (unsigned i = 0; i < 5; ++i) v[i] = vote[0];
    const uint32_t bit[5] = {THOR_IN_V1_S4, THOR_IN_V1_W1_CORE2X, THOR_IN_V1_W1_CORE, THOR_IN_V1_W1_MAHB, THOR_IN_V1_W1_SAHB};
    uint32_t on[5] = {0, 0, 0, 0, 0};                                 // CLK_OFF clear: running
    CHECK(thor_in_engine_gate(on, v, bit, 5) == (0x1fu | THOR_IN_GATE_READ));
    uint32_t off[5] = {0, 0, THOR_IN_CBCR_CLK_OFF, 0, 0};             // one branch off, no hw gating: gated
    CHECK(thor_in_engine_gate(off, v, bit, 5) == (0x1bu | THOR_IN_GATE_GATED));
    uint32_t hw[5] = {THOR_IN_CBCR_CLK_OFF | 2u, 0, 0, 0, 0};         // hw-gated and voted: counts as on
    CHECK(thor_in_engine_gate(hw, v, bit, 5) & THOR_IN_GATE_READ);
    uint32_t nov[5]; for (unsigned i = 0; i < 5; ++i) nov[i] = vote[0] & ~THOR_IN_V1_S4;   // hw-gated but not voted: off
    CHECK(thor_in_engine_gate(hw, nov, bit, 5) & THOR_IN_GATE_GATED);
    CHECK(!(thor_in_engine_gate(hw, nov, bit, 5) & THOR_IN_GATE_READ));
}

static void test_layout() {
    // BootLog.c prints by these indices.
    CHECK(TIS_PINS == 25 && TIS_SE == 57 && TIS_MAPFAIL == 78 && TIS_WORDS <= THOR_IN_SURVEY_WORDS && THOR_IN_SURVEY_WORDS == 80);
    CHECK(TIK_RING == 13 && TIK_AYN == 21 && TIK_AYN_DOWNS == 22 && TIK_AYN_UPS == 23 && TIK_WORDS == 24 && TIK_WORDS <= THOR_IN_KEYS_WORDS && THOR_IN_KEYS_WORDS == 24);
    // Every address the survey forms stays out of the SPMI arbiter range 0xc400000..0xc8fffff.
    const uint64_t addrs[] = {THOR_IN_GCC_BASE + 0x52000, THOR_IN_GCC_BASE + 0x17000, THOR_IN_GCC_BASE + 0x18000,
                              THOR_IN_GCC_BASE + 0x1e000, THOR_IN_GCC_BASE + 0x23000, THOR_IN_SE4_BASE, THOR_IN_SE7_BASE, THOR_IN_SE3_BASE,
                              thor_in_tlmm_page(0), thor_in_tlmm_page(210)};
    for (uint64_t a : addrs) CHECK(!(a >= 0xc400000ULL && a < 0xc900000ULL));
}

// thor-input=2/3: the plain store (tlmmStore) only 41, 17 and 24; the mux store only 44 and 45; together exactly those five. Never 32..39,
// never any other surveyed pin.
static void test_write_allow_list() {
    static_assert(thor_in_write_list_ok_ce(), "allow-list");
    unsigned n = 0, plain = 0, mux = 0;
    for (unsigned p = 0; p <= 255; ++p) {
        const int ok = thor_in_write_pin_allowed(p), pl = thor_in_plain_write_pin_allowed(p), mx = thor_in_mux_pin_allowed(p);
        n += ok ? 1u : 0u; plain += pl ? 1u : 0u; mux += mx ? 1u : 0u;
        CHECK(ok == (p == 41 || p == 17 || p == 24 || p == 44 || p == 45));
        CHECK(pl == (p == 41 || p == 17 || p == 24));
        CHECK(mx == (p == 44 || p == 45));
        CHECK(!(pl && mx));
    }
    CHECK(n == 5 && plain == 3 && mux == 2);
    for (unsigned p = 32; p <= 39; ++p) CHECK(!thor_in_write_pin_allowed(p) && !thor_in_plain_write_pin_allowed(p) && !thor_in_mux_pin_allowed(p));
    constexpr unsigned surveyed[] = {THOR_IN_PIN_LIST};
    for (unsigned p : surveyed) CHECK(thor_in_write_pin_allowed(p) == (p == 41 || p == 17 || p == 24 || p == 44 || p == 45));
    CHECK(!thor_in_write_pin_allowed(12) && !thor_in_write_pin_allowed(25) && !thor_in_write_pin_allowed(99) &&
          !thor_in_write_pin_allowed(22) && !thor_in_write_pin_allowed(23));
    CHECK(thor_in_tlmm_page(24) == 0xf118000ULL && thor_in_tlmm_page(17) == 0xf111000ULL);
    CHECK(thor_in_tlmm_page(44) == 0xf12c000ULL && thor_in_tlmm_page(45) == 0xf12d000ULL);
}

// The CTL read-modify-writes change only the pull field (W1/W2) or the pull field and oe (W3); IO writes change only the out bit.
static uint32_t lcg(uint32_t &x) {x = x * 1664525u + 1013904223u; return x;}
static void test_rmw() {
    // The T9 handover values: 41 CTL=1 (pull-down), 17 CTL=0, 24 CTL=1, IO=0.
    CHECK(thor_in_ctl_with_pull(1, THOR_IN_PULL_UP) == 3);
    CHECK(thor_in_ctl_with_pull(0, THOR_IN_PULL_UP) == 3);
    CHECK(thor_in_ctl_output(1, THOR_IN_TS_RESET_PULL) == (0x200u | 3u));
    CHECK(thor_in_is_gpio_input(1) && thor_in_is_gpio_input(0) && thor_in_is_gpio(1));
    CHECK(!thor_in_is_gpio_input(0x2007) && !thor_in_is_gpio(0x2007));       // 44/45: func qup1_se4
    CHECK(!thor_in_is_gpio_input(0x200));                                      // already an output
    uint32_t x = 12345;
    unsigned bad = 0;
    for (unsigned i = 0; i < 100000; ++i) {
        const uint32_t ctl = lcg(x), io = lcg(x);
        for (unsigned pull = 0; pull < 4; ++pull) {
            const uint32_t a = thor_in_ctl_with_pull(ctl, pull), b = thor_in_ctl_output(ctl, pull);
            if ((a ^ ctl) & ~THOR_IN_CTL_PULL_MASK) ++bad;
            if ((a & THOR_IN_CTL_PULL_MASK) != pull) ++bad;
            if ((b ^ ctl) & ~(THOR_IN_CTL_PULL_MASK | THOR_IN_CTL_OE)) ++bad;
            if (!(b & THOR_IN_CTL_OE) || (b & THOR_IN_CTL_PULL_MASK) != pull) ++bad;
        }
        const uint32_t lo = thor_in_io_out(io, 0), hi = thor_in_io_out(io, 1);
        if (((lo ^ io) & ~THOR_IN_IO_OUT) || (lo & THOR_IN_IO_OUT)) ++bad;
        if (((hi ^ io) & ~THOR_IN_IO_OUT) || !(hi & THOR_IN_IO_OUT)) ++bad;
    }
    CHECK(bad == 0);
    // Every field other than pull survives a W1 store: func, drive, oe, i2c_pull, egpio bits.
    const uint32_t full = 0xfffffffcu;
    CHECK(thor_in_ctl_with_pull(full, THOR_IN_PULL_UP) == 0xffffffffu);
    CHECK(thor_in_ctl_with_pull(0x2007u | (7u << 6), THOR_IN_PULL_NONE) == (0x2004u | (7u << 6)));
}

// W3 order: IO out low, then CTL oe (IO before OE, as msm_gpio_direction_output), 5 ms, IO out high, 300 ms.
static void test_reset_sequence() {
    const uint32_t ctl = 1, io = 0;   // T9 handover
    thor_in_op ops[THOR_IN_RESET_OPS];
    const unsigned n = thor_in_reset_plan(ctl, io, ops);
    CHECK(n == 5);
    CHECK(ops[0].kind == THOR_IN_OP_IO && !(ops[0].value & THOR_IN_IO_OUT));
    CHECK(ops[1].kind == THOR_IN_OP_CTL && (ops[1].value & THOR_IN_CTL_OE) && (ops[1].value & 3u) == THOR_IN_PULL_UP);
    CHECK(ops[2].kind == THOR_IN_OP_SLEEP && ops[2].value == 5);
    CHECK(ops[3].kind == THOR_IN_OP_IO && (ops[3].value & THOR_IN_IO_OUT));
    CHECK(ops[4].kind == THOR_IN_OP_SLEEP && ops[4].value == 300);
    // Run the plan on a pad model: the pin must never drive high before it has driven low for 5 ms, and must end driving high.
    uint32_t c = ctl, o = io, t = 0, lowSince = ~0u, firstDrive = ~0u;
    bool drivenHighEarly = false;
    for (unsigned i = 0; i < n; ++i) {
        if (ops[i].kind == THOR_IN_OP_SLEEP) t += ops[i].value;
        else if (ops[i].kind == THOR_IN_OP_IO) o = ops[i].value;
        else c = ops[i].value;
        const bool driving = c & THOR_IN_CTL_OE;
        if (driving && firstDrive == ~0u) firstDrive = i;
        if (driving && !(o & THOR_IN_IO_OUT) && lowSince == ~0u) lowSince = t;
        if (driving && (o & THOR_IN_IO_OUT) && (lowSince == ~0u || t - lowSince < 5)) drivenHighEarly = true;
    }
    CHECK(firstDrive == 1 && lowSince == 0 && !drivenHighEarly);
    CHECK((c & THOR_IN_CTL_OE) && (o & THOR_IN_IO_OUT) && t == 305);
    CHECK((c & ~(THOR_IN_CTL_PULL_MASK | THOR_IN_CTL_OE)) == (ctl & ~(THOR_IN_CTL_PULL_MASK | THOR_IN_CTL_OE)));
    // A handover with IO out already high: the first store still drives low (Linux writes the value before enabling the output).
    const unsigned n2 = thor_in_reset_plan(1, THOR_IN_IO_OUT | THOR_IN_IO_IN, ops);
    CHECK(n2 == 5 && ops[0].value == THOR_IN_IO_IN && ops[3].value == (THOR_IN_IO_OUT | THOR_IN_IO_IN));
}

static void test_i2c_constants() {
    // i2c-qcom-geni.c geni_i2c_clk_map_19p2mhz, 400 kHz: { 2, 5, 11, 22 }.
    CHECK(THOR_IN_I2C_CLK_CFG == 0x21u);
    CHECK(THOR_IN_I2C_SCL == 0x502c16u);
    CHECK(((THOR_IN_I2C_SCL >> 20) & 0x3ff) == 5 && ((THOR_IN_I2C_SCL >> 10) & 0x3ff) == 11 && (THOR_IN_I2C_SCL & 0x3ff) == 22);
    // 19.2 MHz / (2 * 22) = 436 kHz nominal before the firmware's extra cycles; within fast mode with the driver's margin.
    CHECK(THOR_IN_SRC_HZ / (THOR_IN_I2C_CLK_DIV * 22u) == 436363u);
    // DFS level decode (clk-rcg2.c: bit 0 enable, bits 4:1 level). T9 read DFSR 0x21: DFS on, level 0.
    CHECK(thor_in_dfs_level(0x21) == 0);
    CHECK(thor_in_dfs_level(0x20) == -1 && thor_in_dfs_level(0) == -1);
    CHECK(thor_in_dfs_level(0x1 | (3u << 1)) == 3 && thor_in_dfs_level(0x1 | (9u << 1)) == -1);
    // Stuck bus: low before and still low after on the same line -> one transfer.
    CHECK(!thor_in_bus_stuck(1, 1, 1, 1) && !thor_in_bus_stuck(0, 0, 1, 1) && thor_in_bus_stuck(0, 1, 0, 1) && thor_in_bus_stuck(1, 0, 1, 0));
    CHECK(!thor_in_bus_stuck(0, 1, 1, 0));   // a line that only went low after the release was high before
    CHECK(thor_in_i2c_budget(1) == 1 && thor_in_i2c_budget(0) == 5);
    constexpr unsigned regs[] = {THOR_IN_FT_REG_LIST};
    CHECK(sizeof regs / sizeof regs[0] == THOR_IN_FT_NREGS && regs[THOR_IN_FT_FW_INDEX] == 0xA6 && THOR_IN_FT_FW_EXPECT == 0x21);
    CHECK(THOR_IN_I2C_XFER_MS <= 20 && THOR_IN_I2C_TOTAL_MS <= 1000);
    // Every SE offset the setup stores to sits in SE4's first page; none of the addresses is in the SPMI range.
    const uint32_t offs[] = {THOR_IN_GENI_FORCE_DEFAULT, THOR_IN_GENI_OUTPUT_CTRL, THOR_IN_GENI_CGC_CTRL, THOR_IN_GENI_GSI_EVENT_EN,
                             THOR_IN_GENI_SE_IRQ_EN, THOR_IN_GENI_DMA_GENERAL_CFG, 0x48, 0x278};
    for (uint32_t o : offs) CHECK(o < 0x1000 && !((THOR_IN_SE4_BASE + o) >= 0xc400000ULL && (THOR_IN_SE4_BASE + o) < 0xc900000ULL));
}

static void test_layout2() {
    // BootLog.c prints the W/W2/I/L/V rows by these indices.
    CHECK(TIW_41 == 4 && TIW_17 == 8 && TIW_24 == 12 && TIW_24_IO_LOW == 16 && TIW_SDA0 == 17 && TIW_SCL0 == 18 && TIW_SDA1 == 19 &&
          TIW_SCL1 == 20 && TIW_IRQ1 == 21 && TIW_REFUSED == 22 && TIW_WORDS <= THOR_IN_W_WORDS && THOR_IN_W_WORDS == 24);
    CHECK(TII_LEVEL == 4 && TII_KHZ == 5 && TII_SEL0 == 13 && TII_IRQEN0 == 14 && TII_CLK1 == 15 && TII_SCL1 == 16 && TII_SDA2 == 17 &&
          TII_SCL2 == 18 && TII_PREP == 19 && TII_CONFIG == 20 && TII_N == 21 && TII_VAL == 22 && TII_ERR == 27 && TII_ESTAT == 32 &&
          TII_PASS == 37 && TII_SE_REFUSED == 38 && TII_WORDS <= THOR_IN_I_WORDS && THOR_IN_I_WORDS == 40);
}

// thor-input=3 mux test: a mux-pin store may only carry "original with func cleared" or "exact original"; the GPIO value differs from
// the original only in bits 5:2; the restore is the original byte for byte; the start CTL must be func 1, pull-up, oe 0.
static void test_mux() {
    const uint32_t t10 = 0x2007;   // T9/T10 handover of 44/45: func 1 qup1_se4, pull-up, i2c_pull (bit 13)
    CHECK(thor_in_mux_start_ok(t10));
    CHECK(thor_in_ctl_gpio(t10) == 0x2003);   // func 0, pull-up kept, i2c_pull kept, oe 0
    CHECK(thor_in_mux_value_ok(t10, 0x2003) && thor_in_mux_value_ok(t10, 0x2007));
    // Every other 32-bit value with the T10 original is refused: exhaustive over the low 16 bits, sampled above.
    unsigned passed = 0;
    for (uint32_t v = 0; v < 0x10000u; ++v) if (thor_in_mux_value_ok(t10, v)) {++passed; CHECK(v == 0x2003 || v == 0x2007);}
    CHECK(passed == 2);
    for (uint32_t hi = 1; hi < 0x10000u; hi += 0x101u) CHECK(!thor_in_mux_value_ok(t10, (hi << 16) | 0x2003u) && !thor_in_mux_value_ok(t10, (hi << 16) | 0x2007u));
    // Neighbours that a wrong helper would produce: pull cleared, pull-down, oe set, i2c_pull cleared, another func, drive changed.
    const uint32_t wrong[] = {0x2000, 0x2001, 0x2203, 0x0003, 0x2007 & ~3u, 0x2004, 0x200b, 0x2043, 0x2207, 0x0007, 0x2003 | (1u << 6)};
    for (uint32_t w : wrong) CHECK(!thor_in_mux_value_ok(t10, w));
    // Start conditions: not func 1, not pull-up, or oe set -> nothing passes, not even the original.
    const uint32_t badStart[] = {0x2003, 0x200b, 0x2005, 0x2004, 0x2006, 0x2207, 0x0001, 0x2027};
    for (uint32_t o : badStart) {
        CHECK(!thor_in_mux_start_ok(o));
        CHECK(!thor_in_mux_value_ok(o, o) && !thor_in_mux_value_ok(o, thor_in_ctl_gpio(o)));
    }
    // Random originals with func 1, pull-up, oe 0: the GPIO value clears exactly bits 5:2 and keeps every other bit; the two values pass,
    // random others do not; the restore is byte-exact.
    uint32_t x = 777;
    unsigned bad = 0, starts = 0;
    for (unsigned i = 0; i < 200000; ++i) {
        uint32_t o = lcg(x);
        o = (o & ~(THOR_IN_CTL_FUNC_MASK | THOR_IN_CTL_PULL_MASK | THOR_IN_CTL_OE)) | (1u << 2) | THOR_IN_PULL_UP;
        if (!thor_in_mux_start_ok(o)) {++bad; continue;}
        ++starts;
        const uint32_t g = thor_in_ctl_gpio(o);
        if ((g ^ o) != (1u << 2)) ++bad;                                  // only the func field changed (func 1 -> 0)
        if (g & THOR_IN_CTL_FUNC_MASK) ++bad;
        if ((g & THOR_IN_CTL_PULL_MASK) != THOR_IN_PULL_UP || (g & THOR_IN_CTL_OE)) ++bad;
        if (!thor_in_mux_value_ok(o, g) || !thor_in_mux_value_ok(o, o)) ++bad;
        const uint32_t r = lcg(x);
        if (r != g && r != o && thor_in_mux_value_ok(o, r)) ++bad;
        if (thor_in_mux_value_ok(o, g ^ 1u) || thor_in_mux_value_ok(o, o ^ (1u << 13)) || thor_in_mux_value_ok(o, o | THOR_IN_CTL_OE)) ++bad;
        // The pad model: GPIO, then restore -> the CTL is the original, byte for byte.
        uint32_t pad = o;
        if (thor_in_mux_value_ok(o, g)) pad = g;
        if (thor_in_mux_value_ok(o, o)) pad = o;
        unsigned char a[4], b[4];
        for (unsigned k = 0; k < 4; ++k) {a[k] = (unsigned char)(pad >> (8 * k)); b[k] = (unsigned char)(o >> (8 * k));}
        for (unsigned k = 0; k < 4; ++k) if (a[k] != b[k]) ++bad;
    }
    CHECK(bad == 0 && starts == 200000);
    // Timing constants: the four samples fit in the 20 ms limit; the 10 ms sample is cut once 5 ms have passed.
    CHECK(THOR_IN_MUX_NSAMPLES == 4 && THOR_IN_MUX_DELAY_US == 100 && THOR_IN_MUX_SLEEP1_MS == 1 && THOR_IN_MUX_SLEEP2_MS == 10);
    CHECK(THOR_IN_MUX_CUT_US + THOR_IN_MUX_SLEEP2_MS * 1000u < THOR_IN_MUX_LIMIT_US && THOR_IN_MUX_LIMIT_US == 20000);
    // Sample bits: 44 in 3:0, 45 in 7:4, taken in 11:8; only IO bit 0 counts.
    CHECK(thor_in_mux_sample_bits(0, 1, 0) == 0x101 && thor_in_mux_sample_bits(3, 0, 1) == 0x880 && thor_in_mux_sample_bits(2, 3, 3) == 0x444);
    uint32_t all = 0; for (unsigned i = 0; i < 4; ++i) all |= thor_in_mux_sample_bits(i, 1, 1);
    CHECK(all == 0xfff);
    // M row indices (BootLog.c prints by index).
    CHECK(TIM_STATE == 0 && TIM_T_MS == 1 && TIM_FLAGS == 2 && TIM_SE_STATUS == 3 && TIM_CTL44 == 4 && TIM_IO44 == 5 && TIM_CTL45 == 6 &&
          TIM_IO45 == 7 && TIM_SAMPLES == 8 && TIM_BACK44 == 9 && TIM_BIO44 == 10 && TIM_BACK45 == 11 && TIM_BIO45 == 12 &&
          TIM_GPIO_US == 13 && TIM_REFUSED == 14 && TIM_WORDS <= THOR_IN_M_WORDS && THOR_IN_M_WORDS == 16);
    // The two pages are outside the SPMI range.
    for (unsigned p = 44; p <= 45; ++p) CHECK(!(thor_in_tlmm_page(p) >= 0xc400000ULL && thor_in_tlmm_page(p) < 0xc900000ULL));
}

// thor-ayn=1: the edges of a key trace, one char per 16 ms poll as in feed(). Returned as a string: D at a down event, U at an up event.
struct ayn_run {char ev[64]; uint32_t at[64]; unsigned n; thor_ayn a;};
static ayn_run ayn_feed(const char *key, unsigned repeatLast = 0, uint32_t t = 1000) {
    ayn_run r = {}; thor_in_keys k = {};
    const size_t len = strlen(key);
    for (size_t i = 0; i < len + repeatLast; ++i, t += THOR_IN_POLL_MS) {
        thor_in_poll(&k, key[i < len ? i : len - 1] == 'L' ? 0u : 1u, 1u, t);
        const uint32_t e = thor_ayn_step(&r.a, &k, t);
        if (e && r.n < 63) {CHECK(e == THOR_AYN_DOWN || e == THOR_AYN_UP); r.at[r.n] = t; r.ev[r.n++] = e == THOR_AYN_DOWN ? 'D' : 'U';}
    }
    return r;
}
static void test_ayn() {
    CHECK(THOR_AYN_DOWN == 0x40u && THOR_AYN_UP == 0x20u && !((THOR_AYN_DOWN | THOR_AYN_UP) & (THOR_IN_CHORD_MASK | THOR_IN_REPORT2_BITS)));
    {ayn_run r = ayn_feed("HHHHHH"); CHECK(!strcmp(r.ev, ""));}
    {ayn_run r = ayn_feed("HHLHHLLHHH"); CHECK(!strcmp(r.ev, ""));}                       // bounces
    // The distance between the events is the time the key was held (both edges are delayed by the same debounce).
    {ayn_run r = ayn_feed("HHLLLLLLLLLLHHHHH"); CHECK(!strcmp(r.ev, "DU") && r.at[1] - r.at[0] == 10 * THOR_IN_POLL_MS && r.a.cuts == 0);}
    {ayn_run r = ayn_feed("HHLLLLHHHHLLLLHHHH"); CHECK(!strcmp(r.ev, "DUDU"));}
    {ayn_run r = ayn_feed("LLLLLHHHHLLLLHHHH"); CHECK(!strcmp(r.ev, "DU"));}               // held at the first poll: that release is not sent
    // A stuck key: one down, one up at the limit, nothing after it; the late real release sends nothing.
    {ayn_run r = ayn_feed("HHL", 1000); CHECK(!strcmp(r.ev, "DU") && r.a.cuts == 1 && r.at[1] - r.at[0] >= THOR_AYN_HOLD_MAX_MS &&
                                             r.at[1] - r.at[0] < THOR_AYN_HOLD_MAX_MS + THOR_IN_POLL_MS);}
    {char s[400] = "HH"; memset(s + 2, 'L', 200); strcat(s, "HHHHHLLLLHHHH"); ayn_run r = ayn_feed(s);
     CHECK(!strcmp(r.ev, "DUDU") && r.a.cuts == 1);}
    {ayn_run r = ayn_feed("HHLLLLLLHHHHH", 0, 0xffffffc0u); CHECK(!strcmp(r.ev, "DU") && r.a.cuts == 0);}   // the ms counter wraps in the hold
    // A press counted while the key is already down (the poll cannot produce it, the step must still not send it twice).
    {thor_ayn a = {}; thor_in_keys k = {}; k.presses = 1; k.key.stable = 0;
     CHECK(thor_ayn_step(&a, &k, 0) == THOR_AYN_DOWN); k.presses = 2; CHECK(thor_ayn_step(&a, &k, 16) == 0 && a.downs == 1);}
    // Random traces: events alternate, start with down, and none is open at the end of a released trace.
    uint32_t x = 7; unsigned bad = 0, events = 0;
    for (unsigned n = 0; n < 20000; ++n) {
        char s[80]; unsigned i = 0, lvl = lcg(x) >> 31;
        while (i < 70) {unsigned run = 1 + (lcg(x) >> 24) % 9; while (run-- && i < 70) s[i++] = lvl ? 'L' : 'H'; lvl ^= 1u;}
        for (; i < 75; ++i) s[i] = 'H';
        s[i] = 0;
        ayn_run r = ayn_feed(s);
        for (unsigned j = 0; j < r.n; ++j) if (r.ev[j] != (j & 1 ? 'U' : 'D')) ++bad;
        if ((r.n & 1) || r.a.downs != r.a.ups) ++bad;
        events += r.n;
    }
    CHECK(bad == 0 && events > 20000);
    CHECK(thor_ayn_word(0, 0) == 1u && thor_ayn_word(3, 5) == 0x50301u && thor_ayn_word(300, 70000) == 0xffffff01u);
    char row[240];
    CHECK(snprintf(row, sizeof row, THOR_AYN_FMT, ~0u, ~0u, 255u, 65535u, ~0u, ~0u) < 120);
    FILE *f = fopen("package/BootLog.c", "r");
    if (!f) f = fopen("BootLog.c", "r");
    CHECK(f);
    if (f) {
        static char src[1 << 20]; const size_t got = fread(src, 1, sizeof src - 1, f); src[got] = 0; fclose(f);
        const char *at = strstr(src, "\"" THOR_AYN_FMT "\"");
        CHECK(at && !strstr(at + 2, THOR_AYN_FMT) && strstr(src, "{\"thor ayn\", LogPower}"));
    }
}

// thor-input=3 key: the chord bit, outside report 2's bits 0..3, not Home.
static void test_chord_mask() {
    CHECK(THOR_IN_CHORD_MASK == 0x80u);
    CHECK(!(THOR_IN_CHORD_MASK & THOR_IN_REPORT2_BITS) && THOR_IN_REPORT2_BITS == 0x0fu);
    CHECK(THOR_IN_HOME_MASK == 1u && THOR_IN_CHORD_MASK != THOR_IN_HOME_MASK);
    CHECK(THOR_IN_CHORD_MS == 80u);
}


// thor-input=4: which rail requests may go out.
static void test_rail_allow_list() {
    // Exactly the 6 tuples pass.
    const char *names[] = {"ldob15", "ldob12"};
    const uint32_t pairs[3][2] = {{8, 7}, {0, 1800}, {4, 1}};
    unsigned pass = 0;
    for (const char *n : names) for (auto &p : pairs) {CHECK(thor_in_rail_request_ok(n, p[0], p[1])); pass += thor_in_rail_request_ok(n, p[0], p[1]);}
    CHECK(pass == 6);
    // Named refusals: 3.2 V, enable 0 (off), mode other than HPM, ldob14 (3.2 V rail), other names and near-misses.
    CHECK(!thor_in_rail_request_ok("ldob15", 0, 3200) && !thor_in_rail_request_ok("ldob12", 0, 3200));
    CHECK(!thor_in_rail_request_ok("ldob15", 4, 0) && !thor_in_rail_request_ok("ldob12", 4, 0));
    CHECK(!thor_in_rail_request_ok("ldob15", 8, 1) && !thor_in_rail_request_ok("ldob15", 8, 5) && !thor_in_rail_request_ok("ldob12", 8, 6));
    CHECK(!thor_in_rail_request_ok("ldob15", 0, 1200) && !thor_in_rail_request_ok("ldob15", 0, 1856) && !thor_in_rail_request_ok("ldob15", 0, 0));
    for (auto &p : pairs) {
        for (const char *bad : {"ldob11", "ldob13", "ldob1", "ldob150", "ldob15 ", "LDOB15", "smpb6", "ldog15", "ldob12x", ""})
            CHECK(!thor_in_rail_request_ok(bad, p[0], p[1]));
        CHECK(!thor_in_rail_request_ok(nullptr, p[0], p[1]));
    }
    // Swapped pairs (right values on the wrong offset).
    CHECK(!thor_in_rail_request_ok("ldob15", 0, 7) && !thor_in_rail_request_ok("ldob15", 8, 1800) && !thor_in_rail_request_ok("ldob15", 4, 7) &&
          !thor_in_rail_request_ok("ldob15", 0, 1) && !thor_in_rail_request_ok("ldob12", 4, 1800) && !thor_in_rail_request_ok("ldob12", 8, 1));
    // Exhaustive over offsets 0..64 and values 0..4096 for the three names plus a neighbour: only the 6 + ldob14's 3.
    unsigned n = 0;
    for (const char *nm : {"ldob15", "ldob12", "ldob14", "ldob13"})
        for (uint32_t o = 0; o <= 64; ++o) for (uint32_t v = 0; v <= 4096; ++v) n += thor_in_rail_request_ok(nm, o, v) ? 1u : 0u;
    CHECK(n == 9);
    // thor-input=5: ldob14 passes exactly (+8,7) (+0,3200) (+4,1); 1800 is refused for ldob14 and 3200 for ldob15/ldob12.
    CHECK(thor_in_rail_request_ok("ldob14", 8, 7) && thor_in_rail_request_ok("ldob14", 0, 3200) && thor_in_rail_request_ok("ldob14", 4, 1));
    CHECK(!thor_in_rail_request_ok("ldob14", 0, 1800) && !thor_in_rail_request_ok("ldob14", 0, 3300) && !thor_in_rail_request_ok("ldob14", 0, 3008) &&
          !thor_in_rail_request_ok("ldob14", 4, 0) && !thor_in_rail_request_ok("ldob14", 8, 1800) && !thor_in_rail_request_ok("ldob14", 8, 3200));
    for (const char *nm : {"ldob15", "ldob12"}) {
        unsigned v32 = 0;
        for (uint32_t o = 0; o <= 64; ++o) v32 += thor_in_rail_request_ok(nm, o, 3200) ? 1u : 0u;
        CHECK(v32 == 0);
    }
    {
        unsigned v18 = 0;
        for (uint32_t o = 0; o <= 64; ++o) v18 += thor_in_rail_request_ok("ldob14", o, 1800) ? 1u : 0u;
        CHECK(v18 == 0);
    }
    for (const char *bad : {"ldob14 ", "ldob140", "LDOB14", "ldob1", "ldoa14", "ldob4"}) CHECK(!thor_in_rail_request_ok(bad, 0, 3200));
    // The allow-table: exactly three entries; 0/1 are byte-identical to thor-input=4's names x requests; 2 is ldob14 at 3200.
    CHECK(THOR_IN_NRAIL_ALLOW == 3 && THOR_IN_RAIL_L14 == 2 && THOR_IN_L14_ADDR == 0x41800u && THOR_IN_RAIL14_EXTRA_MS == 50u);
    for (unsigned r = 0; r < THOR_IN_NRAILS; ++r) {
        CHECK(!memcmp(thor_in_rail_allow[r].name, thor_in_rail_names[r], 8));
        for (unsigned q = 0; q < 3; ++q)
            CHECK(thor_in_rail_allow[r].reqs[q].offset == thor_in_rail_reqs[q].offset && thor_in_rail_allow[r].reqs[q].value == thor_in_rail_reqs[q].value);
    }
    {
        static const char l14[8] = "ldob14";
        CHECK(!memcmp(thor_in_rail_allow[2].name, l14, 8) && thor_in_rail_allow_index("ldob14") == 2 && thor_in_rail_allow_index("ldob15") == 0 &&
              thor_in_rail_allow_index("ldob12") == 1 && thor_in_rail_allow_index("ldob13") == -1 && thor_in_rail_allow_index(nullptr) == -1);
        CHECK(thor_in_rail_allow[2].reqs[0].offset == 8 && thor_in_rail_allow[2].reqs[0].value == 7 && thor_in_rail_allow[2].reqs[1].offset == 0 &&
              thor_in_rail_allow[2].reqs[1].value == 3200 && thor_in_rail_allow[2].reqs[2].offset == 4 && thor_in_rail_allow[2].reqs[2].value == 1);
    }
    CHECK(thor_in_rail_address_ok(THOR_IN_L14_ADDR));
    // Names table: exactly two, R1 = ldob15, R2 = ldob12.
    CHECK(THOR_IN_NRAILS == 2 && !strcmp(thor_in_rail_names[0], "ldob15") && !strcmp(thor_in_rail_names[1], "ldob12"));
    CHECK(thor_in_rail_index("ldob15") == 0 && thor_in_rail_index("ldob12") == 1 && thor_in_rail_index("ldob14") == -1);
    CHECK(THOR_IN_NRAIL_REQS == 3 && thor_in_rail_reqs[0].offset == 8 && thor_in_rail_reqs[0].value == 7 && thor_in_rail_reqs[1].offset == 0 &&
          thor_in_rail_reqs[1].value == 1800 && thor_in_rail_reqs[2].offset == 4 && thor_in_rail_reqs[2].value == 1);
    // Thor's live cmd-db addresses (Linux debugfs): ldob12 0x40a00, ldob15 0x40b00, ldob14 0x41800 are VRM resources.
    CHECK(thor_in_rail_address_ok(0x40a00) && thor_in_rail_address_ok(0x40b00));
    CHECK(!thor_in_rail_address_ok(0) && !thor_in_rail_address_ok(0x30000) && !thor_in_rail_address_ok(0x50000) && !thor_in_rail_address_ok(0x40b08) &&
          !thor_in_rail_address_ok(0xc0b00));
}

// A cmd-db image with one slave (VRM) and the given entries, in the layout QcomRpmh.c parses.
static void put_le(uint8_t *p, uint32_t v, unsigned n) {for (unsigned i = 0; i < n; ++i) p[i] = (uint8_t)(v >> (8 * i));}
static void make_db(uint8_t *db, size_t size, uint32_t magic, const char *const *names, const uint32_t *addrs, unsigned count) {
    memset(db, 0, size);
    put_le(db + 4, magic, 4);
    put_le(db + 8, 4, 2);         // slave id VRM
    put_le(db + 10, 0, 2);        // header offset
    put_le(db + 12, 0x400, 2);    // data offset
    put_le(db + 14, count, 2);
    for (unsigned e = 0; e < count; ++e) {
        uint8_t *entry = db + 144 + 24 * e;
        for (unsigned i = 0; i < 8 && names[e][i]; ++i) entry[i] = (uint8_t)names[e][i];
        put_le(entry + 16, addrs[e], 4);
    }
}

// thor-input=4: every RSC store the vote makes, both layouts.
static void test_rsc_stores() {
    for (uint32_t drv : {0x20000u, 0x30000u}) {
        const QcomRscLayout l = qcom_rsc_layout(drv);
        for (uint32_t res : {0x40b00u, 0x40a00u}) for (unsigned q = 0; q < 3; ++q) {
            uint32_t a = res + thor_in_rail_reqs[q].offset, d = thor_in_rail_reqs[q].value;
            QcomRpmhWrite w[16];
            const unsigned n = qcom_rpmh_active_request(&l, 2, &a, &d, 1, w, 16);
            CHECK(n == 9);
            for (unsigned i = 0; i < n; ++i) {
                CHECK(thor_in_rsc_store_ok(&l, 2, w[i].offset, w[i].value, a, d));
                CHECK(THOR_IN_RSC_TCS_BLOCK + w[i].offset + 4 <= THOR_IN_RSC_BYTES);
                // Any other value at that offset is refused, except the other values the allow-list admits at control/cmd_enable.
                CHECK(!thor_in_rsc_store_ok(&l, 2, w[i].offset, w[i].value ^ 0x40000000u, a, d));
                // Same write for another TCS: refused.
                for (unsigned t : {0u, 1u, 3u}) CHECK(!thor_in_rsc_store_ok(&l, t, w[i].offset, w[i].value, a, d));
            }
            const unsigned m = qcom_rpmh_finish(&l, 2, w, 16);
            CHECK(m == 3);
            for (unsigned i = 0; i < m; ++i) CHECK(thor_in_rsc_store_ok(&l, 2, w[i].offset, w[i].value, a, d));
            // The TCS 1 / TCS 0 versions of the same request: every store whose offset differs from TCS 2's is refused.
            for (unsigned t : {0u, 1u}) {
                QcomRpmhWrite o[16];
                const unsigned k = qcom_rpmh_active_request(&l, t, &a, &d, 1, o, 16);
                for (unsigned i = 0; i < k; ++i) if (o[i].offset != l.irq_clear) CHECK(!thor_in_rsc_store_ok(&l, 2, o[i].offset, o[i].value, a, d));
            }
            // A command with a refused vote (off, 3.2 V) cannot be stored even through the right offsets.
            CHECK(!thor_in_rsc_store_ok(&l, 2, l.tcs_stride * 2 + l.cmd_data, 0, res + 4, 0));
            CHECK(!thor_in_rsc_store_ok(&l, 2, l.tcs_stride * 2 + l.cmd_addr, res + 4, res + 4, 0));
            CHECK(!thor_in_rsc_store_ok(&l, 2, l.tcs_stride * 2 + l.cmd_data, 3200, res, 3200));
            CHECK(!thor_in_rsc_store_ok(&l, 2, l.tcs_stride * 2 + l.cmd_addr, 0x30000, 0x30000, 1800));   // not a VRM address
        }
        // Exhaustive: the stores the allow-list admits for one vote are exactly the 9 + 3 above (as a set of (offset, value)).
        uint32_t a = 0x40b00 + 4, d = 1;
        unsigned admitted = 0;
        const uint32_t vals[] = {0, 1, 2, 4, 7, 1800, 0x10108, 1u << 16, (1u << 16) | (1u << 24), a, 3200, 0x40b00, 0xffffffffu};   // d = 1 is in it
        for (uint32_t off = 0; off + 4 + THOR_IN_RSC_TCS_BLOCK <= THOR_IN_RSC_BYTES + 64; off += 4)
            for (uint32_t v : vals) admitted += thor_in_rsc_store_ok(&l, 2, off, v, a, d) ? 1u : 0u;
        // irq_clear 4, control {0, active, active|trigger}, wait_for_cmpl 1, cmd_enable {0, 1}, msgid, addr, data(=1).
        CHECK(admitted == 1 + 3 + 1 + 2 + 1 + 1 + 1);
        // Status offset for the poll: CMD_STATUS = data + 4 (0x3c in v2, 0x40 in v3 relative to the TCS).
        CHECK(thor_in_rsc_cmd_status_off(&l) - l.tcs_stride * 2 == (drv >= 0x30000u ? 0x40u : 0x3cu));
    }
    // thor-input=5: every store of the ldob14 vote (0x41800 + (8,7) (0,3200) (4,1)) passes, both layouts; the admitted set per
    // request is the same 1+3+1+2+1+1+1 = 10; 1800 at 0x41800 and 3200 at ldob15/ldob12 (or any other VRM address) are refused.
    for (uint32_t drv : {0x20000u, 0x30000u}) {
        const QcomRscLayout l = qcom_rsc_layout(drv);
        const uint32_t cmdA = l.tcs_stride * 2 + l.cmd_addr, cmdD = l.tcs_stride * 2 + l.cmd_data;
        for (unsigned q = 0; q < 3; ++q) {
            uint32_t a = THOR_IN_L14_ADDR + thor_in_rail_allow[2].reqs[q].offset, d = thor_in_rail_allow[2].reqs[q].value;
            QcomRpmhWrite w[16];
            const unsigned n = qcom_rpmh_active_request(&l, 2, &a, &d, 1, w, 16);
            CHECK(n == 9);
            for (unsigned i = 0; i < n; ++i) {
                CHECK(thor_in_rsc_store_ok(&l, 2, w[i].offset, w[i].value, a, d));
                CHECK(!thor_in_rsc_store_ok(&l, 2, w[i].offset, w[i].value ^ 0x40000000u, a, d));
                for (unsigned t : {0u, 1u, 3u}) CHECK(!thor_in_rsc_store_ok(&l, t, w[i].offset, w[i].value, a, d));
            }
            const unsigned m = qcom_rpmh_finish(&l, 2, w, 16);
            CHECK(m == 3);
            for (unsigned i = 0; i < m; ++i) CHECK(thor_in_rsc_store_ok(&l, 2, w[i].offset, w[i].value, a, d));
            unsigned admitted = 0;
            // Candidate values, each once (for q = 1 the address a is 0x41800 itself, so it is not listed twice).
            const uint32_t vals[] = {0, 1, 2, 4, 7, 1800, 3200, 0x10108, 1u << 16, (1u << 16) | (1u << 24), 0x41800, 0x41804, 0x41808, 0xffffffffu};
            for (uint32_t off = 0; off + 4 + THOR_IN_RSC_TCS_BLOCK <= THOR_IN_RSC_BYTES + 64; off += 4)
                for (uint32_t v : vals) admitted += thor_in_rsc_store_ok(&l, 2, off, v, a, d) ? 1u : 0u;
            CHECK(admitted == 10);
        }
        CHECK(thor_in_rsc_store_ok(&l, 2, cmdD, 3200, 0x41800, 3200) && thor_in_rsc_store_ok(&l, 2, cmdA, 0x41800, 0x41800, 3200));
        CHECK(!thor_in_rsc_store_ok(&l, 2, cmdD, 1800, 0x41800, 1800) && !thor_in_rsc_store_ok(&l, 2, cmdA, 0x41800, 0x41800, 1800));
        for (uint32_t res : {0x40b00u, 0x40a00u, 0x41d00u, 0x41900u, 0x41700u})
            CHECK(!thor_in_rsc_store_ok(&l, 2, cmdD, 3200, res, 3200) && !thor_in_rsc_store_ok(&l, 2, cmdA, res, res, 3200));
        // ldob15/ldob12 1800 stores unchanged.
        CHECK(thor_in_rsc_store_ok(&l, 2, cmdD, 1800, 0x40b00, 1800) && thor_in_rsc_store_ok(&l, 2, cmdD, 1800, 0x40a00, 1800));
        // Exhaustive: voltage (+0) data stores admitted over every VRM address 0x40000..0x4ff00 and values 0..4096: 1800 at every
        // address except 0x41800, 3200 only at 0x41800, nothing else.
        unsigned v18 = 0, v32 = 0, other = 0;
        for (uint32_t res = 0x40000; res < 0x50000; res += 0x100)
            for (uint32_t v = 0; v <= 4096; ++v) {
                const int ok = thor_in_rsc_store_ok(&l, 2, cmdD, v, res, v);
                if (!ok) continue;
                if (v == 1800) ++v18; else if (v == 3200) {++v32; CHECK(res == 0x41800);} else ++other;
            }
        CHECK(v18 == 255 && v32 == 1 && other == 0);
    }
    // The DRV window and the cmd-db window are outside the SPMI range, and the TCS block fits.
    CHECK(!(THOR_IN_RSC_DRV >= 0xc400000ULL && THOR_IN_RSC_DRV < 0xc900000ULL) && !(THOR_IN_CMD_DB_BASE >= 0xc400000ULL && THOR_IN_CMD_DB_BASE < 0xc900000ULL));
    CHECK(THOR_IN_RSC_DRV == 0x17a20000ULL && THOR_IN_RSC_BYTES == 0x10000u && THOR_IN_RSC_TCS_BLOCK == 0xd00u && THOR_IN_RAIL_TCS == 2u);
    // cmd-db lookups: magic and names, as railPart uses them.
    static uint8_t db[0x20000];
    const char *nm[] = {"ldob11", "ldob12", "ldob14", "ldob15"};
    const uint32_t ad[] = {0x41d00, 0x40a00, 0x41800, 0x40b00};
    make_db(db, sizeof db, QCOM_CMD_DB_MAGIC, nm, ad, 4);
    QcomRpmhResource r;
    CHECK(!qcom_cmd_db_find(db, sizeof db, thor_in_rail_names[0], &r) && r.address == 0x40b00 && thor_in_rail_address_ok(r.address));
    CHECK(!qcom_cmd_db_find(db, sizeof db, thor_in_rail_names[1], &r) && r.address == 0x40a00 && thor_in_rail_address_ok(r.address));
    // thor-input=5's lookup: ldob14 is a VRM address equal to THOR_IN_L14_ADDR; a different address is caught by the equality check.
    CHECK(!qcom_cmd_db_find(db, sizeof db, thor_in_rail_allow[THOR_IN_RAIL_L14].name, &r) && r.address == 0x41800 &&
          thor_in_rail_address_ok(r.address) && ((r.address >> 16) & 7u) == 4u && r.address == THOR_IN_L14_ADDR);
    {
        const uint32_t ad2[] = {0x41d00, 0x40a00, 0x41900, 0x40b00};
        make_db(db, sizeof db, QCOM_CMD_DB_MAGIC, nm, ad2, 4);
        CHECK(!qcom_cmd_db_find(db, sizeof db, "ldob14", &r) && r.address == 0x41900 && thor_in_rail_address_ok(r.address) && r.address != THOR_IN_L14_ADDR);
        make_db(db, sizeof db, QCOM_CMD_DB_MAGIC, nm, ad, 4);
    }
    make_db(db, sizeof db, 0x0c0330dc, nm, ad, 4);
    CHECK(qcom_cmd_db_find(db, sizeof db, "ldob15", &r) == QcomRpmhNoDb);
    make_db(db, sizeof db, QCOM_CMD_DB_MAGIC, nm, ad, 3);   // ldob15 missing
    CHECK(qcom_cmd_db_find(db, sizeof db, "ldob15", &r) == QcomRpmhMissing);
}

// thor-input=4: R2 only when R1 went out and a line is still low; the request word; the R row layout.
static void test_rail_order() {
    unsigned runs = 0;
    for (unsigned sent = 0; sent < 2; ++sent)
        for (uint32_t a = 0; a < 4; ++a) for (uint32_t b = 0; b < 4; ++b) for (uint32_t c = 0; c < 4; ++c) {
            const int need = thor_in_rail_r2_needed((int)sent, a, b, c);
            const int low = !(a & 1u) || !(b & 1u) || !(c & 1u);
            CHECK(need == (sent && low));
            runs += (unsigned)need;
        }
    CHECK(runs == 64 - 8);   // all high (bit 0 set on all three: 2*2*2 = 8 combos) -> skip
    CHECK(!thor_in_rail_r2_needed(1, 1, 1, 1) && !thor_in_rail_r2_needed(1, 3, 3, 3));
    CHECK(thor_in_rail_r2_needed(1, 0, 1, 1) && thor_in_rail_r2_needed(1, 1, 0, 1) && thor_in_rail_r2_needed(1, 1, 1, 0));
    CHECK(!thor_in_rail_r2_needed(0, 0, 0, 0));   // T11 state, but R1 did not go out: no R2
    // The io word as railPart packs it and decodes it for the rule.
    const uint32_t io = thor_in_rail_io_word(1, 1, 0, 1);
    CHECK(io == 0x1011 && thor_in_rail_r2_needed(1, io & 0xfu, (io >> 4) & 0xfu, (io >> 8) & 0xfu));
    CHECK(!thor_in_rail_r2_needed(1, thor_in_rail_io_word(1, 1, 1, 0) & 0xfu, (thor_in_rail_io_word(1, 1, 1, 0) >> 4) & 0xfu,
                                  (thor_in_rail_io_word(1, 1, 1, 0) >> 8) & 0xfu));   // 25 low does not matter
    // Request words.
    CHECK(thor_in_rail_req_word(250, 1, 0, 1, 0) == (2u | THOR_IN_RQ_IRQ | THOR_IN_RQ_SENT));
    CHECK(thor_in_rail_req_done(thor_in_rail_req_word(10, 1, 0, 1, 0)));
    CHECK(thor_in_rail_req_done(thor_in_rail_req_word(10, 0, 0x10100, 1, 0)));
    CHECK(!thor_in_rail_req_done(thor_in_rail_req_word(10, 0, 0x10100, 1, 0x10000)));   // stale completed bit
    CHECK(!thor_in_rail_req_done(thor_in_rail_req_word(100000, 0, 0x100, 1, 0)));        // issued only, 100 ms
    CHECK((thor_in_rail_req_word(10000000, 0, 0, 1, 0) & 0xfffu) == 0xfffu);
    // R row indices (BootLog.c prints by index: r[0..8], step k at 9 + 5k).
    CHECK(TIR_STATE == 0 && TIR_T_MS == 1 && TIR_FLAGS == 2 && TIR_MAGIC == 3 && TIR_DRV_ID == 4 && TIR_TCS_PRE == 5 && TIR_IRQ_EN == 6 &&
          TIR_IO0 == 7 && TIR_REFUSED == 8 && TIR_STEP == 9 && TIR_STEP_WORDS == 5 && TIR_WORDS == 19 && TIR_WORDS <= THOR_IN_R_WORDS &&
          THOR_IN_R_WORDS == 24);
    CHECK(THOR_IN_R_R1 == 1 && THOR_IN_R_R2 == 2 && THOR_IN_R_R2_SKIPPED == 4 && THOR_IN_RQ_SENT == 0x8000 && THOR_IN_RQ_IRQ == 0x1000 &&
          THOR_IN_RQ_COMPL == 0x2000 && THOR_IN_RQ_STALE == 0x10000);
    // thor-input=5: TIR_IO50 = r[19], inside the 24 words; mode-5 flags clear of every thor-input=4 flag; BootLog tests 0x20000.
    CHECK(TIR_IO50 == 19 && TIR_X_WORDS == 20 && TIR_X_WORDS <= (int)THOR_IN_R_WORDS);
    CHECK(THOR_IN_R_L14 == 0x4000 && THOR_IN_R_NO_L14 == 0x8000 && THOR_IN_R_L14_ADDR == 0x10000 && THOR_IN_R_MODE5 == 0x20000);
    CHECK(!((THOR_IN_R_L14 | THOR_IN_R_NO_L14 | THOR_IN_R_L14_ADDR | THOR_IN_R_MODE5) & 0x3fffu));
}

// thor-input=5: the R5 row BootLog.c prints is THOR_IN_R5_FMT byte for byte, and its worst case stays under the 240-byte row
// (put() adds a newline). Also the R0 row worst case.
static unsigned r5_worst, r0_worst;
static void test_r5_row() {
    // The format text in BootLog.c (path from this file's own, as the build comment compiles it from the repo root).
    char path[512];
    snprintf(path, sizeof path, "%s", __FILE__);
    char *slash = strrchr(path, '/');
    snprintf(slash ? slash + 1 : path, sizeof path - (size_t)(slash ? slash + 1 - path : 0), "BootLog.c");
    FILE *f = fopen(path, "rb");
    CHECK(f != nullptr);
    if (f) {
        static char text[1 << 20];
        const size_t len = fread(text, 1, sizeof text - 1, f);
        fclose(f);
        text[len] = 0;
        char quoted[256];
        snprintf(quoted, sizeof quoted, "\"%s\"", THOR_IN_R5_FMT);
        unsigned count = 0;
        for (const char *p = strstr(text, quoted); p; p = strstr(p + 1, quoted)) ++count;
        CHECK(count == 1);
        CHECK(strstr(text, "r[2] & 0x20000u") != nullptr);   // the R/R5 switch tests THOR_IN_R_MODE5
    }
    char row[512];
    const int n = snprintf(row, sizeof row, THOR_IN_R5_FMT, (int)0x80000000u, 0xffffffffu, 0xffffffffu, 0xffffffffu, "---", 0xffffffffu, 0xffffffffu,
                           0xffffffffu, 0xffffffffu, 0xffffffffu);
    CHECK(n > 0 && n + 1 < 240);
    r5_worst = (unsigned)n;
    // A T12-like case: all done, 44/45/17 low.
    const int t = snprintf(row, sizeof row, THOR_IN_R5_FMT, 2, 0x24000u, 0u, 0x41800u, "111", 0xe000u, 0xe001u, 0xe000u, 0x1000u, 0x1000u);
    CHECK(t > 0 && !strcmp(row, "[thor input] R5 st=2 fl=24000 ref=0 a=41800 d=111 q=e000,e001,e000 io10=1000 io60=1000"));
    const int z = snprintf(row, sizeof row, "[thor input] R0 st=%d t=%u mg=%x drv=%x pre=%x ie=%x io=%x", (int)0x80000000u, 0xffffffffu, 0xffffffffu,
                           0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu);
    CHECK(z > 0 && z + 1 < 240);
    r0_worst = (unsigned)z;
    printf("rail rows: R5 worst %u chars, R0 worst %u chars (row 240 incl. newline)\n", r5_worst, r0_worst);
}

// ---- thor-tlmm-dump ----
static void test_tlmm_walk() {
    unsigned n = 0, seen[256] = {};
    int last = -1;
    for (int p = thor_tlmm_next(-1); p >= 0; p = thor_tlmm_next(p)) {
        CHECK(p > last); last = p;
        CHECK(p < (int)THOR_TLMM_NPINS);
        CHECK(!(p >= 32 && p <= 39));
        CHECK(thor_in_pin_allowed((unsigned)p));   // the probe's own guard agrees
        if (p >= 0 && p < 256) ++seen[p];
        ++n;
        if (n > 300) break;
    }
    CHECK(n == 202u && n == THOR_TLMM_NREAD);
    for (unsigned p = 0; p < 210; ++p) CHECK(seen[p] == ((p >= 32 && p <= 39) ? 0u : 1u));
    CHECK(last == 209);
    for (unsigned p = 32; p <= 39; ++p) CHECK(!thor_tlmm_readable(p));
    CHECK(thor_tlmm_readable(31) && thor_tlmm_readable(40) && thor_tlmm_readable(209) && !thor_tlmm_readable(210));
    CHECK(thor_tlmm_next(31) == 40 && thor_tlmm_next(209) == -1);
    // Pages: the last read pin's page ends inside the DT reg window, base + 0x300000.
    CHECK(thor_in_tlmm_page(209) + 0x1000 <= THOR_IN_TLMM_BASE + 0x300000ull);
    // Layout BootLog.c indexes through the enums.
    CHECK(TTD_FLAGS == 0 && TTD_SNAP == 1 && TTD_SNAP_WORDS == 11 && TTD_WORDS == 23 && TTD_WORDS <= (int)THOR_TLMM_META_WORDS);
    CHECK(THOR_TLMM_DUMP_WORDS == 840u);
    CHECK(thor_tlmm_pu_low(0x2007, 0) && thor_tlmm_pu_low(3, 2) && !thor_tlmm_pu_low(0x2007, 1) && !thor_tlmm_pu_low(1, 0));
}

// Parses "[thor input] D<snap><n> pin:ctl/io ..." rows; fills ctl/io/state (0 absent, 1 value, 2 '-', 3 '?'). Returns 0 on a bad row.
static int parse_rows(const char *text, char snap, uint32_t *ctl, uint32_t *io, int *state) {
    const char *line = text;
    unsigned expect_index = 0;
    while (*line) {
        const char *end = strchr(line, '\n');
        if (!end) return 0;
        char head[40];
        snprintf(head, sizeof head, "[thor input] D%c%u", snap, expect_index);
        const size_t hl = strlen(head);
        if (strncmp(line, head, hl) || (line[hl] != ' ' && line + hl != end)) return 0;
        ++expect_index;
        const char *q = line + hl;
        while (q < end) {
            if (*q != ' ') return 0;
            ++q;
            char *after;
            const unsigned long pin = strtoul(q, &after, 10);
            if (after == q || *after != ':' || pin >= 210) return 0;
            q = after + 1;
            if (state[pin]) return 0;   // duplicate
            if (*q == '-' || *q == '?') {state[pin] = *q == '-' ? 2 : 3; ++q; continue;}
            const unsigned long c = strtoul(q, &after, 16);
            if (after == q || *after != '/') return 0;
            q = after + 1;
            const unsigned long v = strtoul(q, &after, 16);
            if (after == q) return 0;
            q = after;
            ctl[pin] = (uint32_t)c; io[pin] = (uint32_t)v; state[pin] = 1;
        }
        line = end + 1;
    }
    return 1;
}
static uint32_t rng_state = 0x12345678u;
static uint32_t rnd() {rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5; return rng_state;}
static void test_tlmm_rows() {
    unsigned worst = 0, trials = 0, maxrows = 0;
    for (unsigned trial = 0; trial < 3000; ++trial) {
        uint32_t words[THOR_TLMM_NPINS * 2] = {}, valid[THOR_TLMM_VALID_WORDS] = {};
        for (unsigned p = 0; p < THOR_TLMM_NPINS; ++p) {
            if (!thor_tlmm_readable(p)) continue;
            // Mix: full 32-bit words (worst case), realistic CTL/IO, zeros; ~3% unread.
            const unsigned kind = trial == 0 ? 0 : rnd() % 3;
            words[2 * p] = kind == 0 ? 0xffffffffu - (rnd() & 1) : kind == 1 ? rnd() & 0x3fff : 0;
            words[2 * p + 1] = kind == 0 ? 0xfffffffeu | (rnd() & 1) : kind == 1 ? rnd() & 3 : 0;
            if (trial == 0 || rnd() % 32) valid[p / 32] |= 1u << (p % 32);
        }
        char text[16384]; size_t len = 0;
        unsigned pin = 0, rows = 0;
        for (unsigned index = 0; pin < THOR_TLMM_NPINS && index < 32; ++index) {
            // A buffer larger than BootLog's row, so the formatter's own limit is what keeps the row short: BootLog's row is 240 bytes
            // and put() adds a newline, so text + newline must stay under 240.
            char row[512];
            const unsigned before = pin;
            const unsigned n = thor_tlmm_row(row, sizeof row, "[thor input] D", trial & 1 ? 'B' : 'A', index, &pin, words, valid);
            CHECK(n == strlen(row) && n + 1u < 240u && pin > before);
            if (n > worst) worst = n;
            memcpy(text + len, row, n); len += n; text[len++] = '\n';
            ++rows;
        }
        text[len] = 0;
        CHECK(pin == THOR_TLMM_NPINS);
        if (rows > maxrows) maxrows = rows;
        uint32_t ctl[210] = {}, io[210] = {};
        int state[210] = {};
        CHECK(parse_rows(text, trial & 1 ? 'B' : 'A', ctl, io, state));
        unsigned bad = 0;
        for (unsigned p = 0; p < 210; ++p) {
            if (!thor_tlmm_readable(p)) bad += state[p] != 2;
            else if (!thor_tlmm_valid(valid, p)) bad += state[p] != 3;
            else bad += state[p] != 1 || ctl[p] != words[2 * p] || io[p] != words[2 * p + 1];
        }
        CHECK(bad == 0);
        ++trials;
    }
    // The Linux file's own text for a few known pins (hw/thor/probe2/linux-tlmm-20261215.txt).
    {
        uint32_t words[THOR_TLMM_NPINS * 2] = {}, valid[THOR_TLMM_VALID_WORDS] = {};
        words[2 * 31] = 1; words[2 * 40] = 1; words[2 * 41] = 3; words[2 * 41 + 1] = 1; words[2 * 44] = 0x2007; words[2 * 44 + 1] = 1;
        for (unsigned p : {31u, 40u, 41u, 44u}) valid[p / 32] |= 1u << (p % 32);
        char item[24];
        unsigned n = thor_tlmm_item(item, 44, words, valid); item[n] = 0; CHECK(!strcmp(item, " 44:2007/1"));
        n = thor_tlmm_item(item, 31, words, valid); item[n] = 0; CHECK(!strcmp(item, " 31:1/0"));
        n = thor_tlmm_item(item, 35, words, valid); item[n] = 0; CHECK(!strcmp(item, " 35:-"));
        n = thor_tlmm_item(item, 45, words, valid); item[n] = 0; CHECK(!strcmp(item, " 45:?"));
        n = thor_tlmm_item(item, 0, words, valid); item[n] = 0; CHECK(!strcmp(item, " 0:?"));
    }
    printf("tlmm rows: %u random dumps round-tripped, longest row %u bytes, at most %u rows per snapshot\n", trials, worst, maxrows);
}


// ---- thor-input=6: touch ----
// The edt-ft5x06 isr loop body (EDT:315-341) for GENERIC_FT, transcribed independently of thor_touch_record: returns 0 for a skipped
// record (reserved or id >= max), else 1 with type/x/y/id.
static int edt_ref(const uint8_t *rdbuf, unsigned i, unsigned *type, unsigned *x, unsigned *y, unsigned *id) {
    const uint8_t *buf = &rdbuf[i * 6 + 3];
    *type = buf[0] >> 6;
    if (*type == 3) return 0;
    *x = ((unsigned)buf[0] << 8 | buf[1]) & 0x0fff;   // get_unaligned_be16(buf) & 0x0fff
    *y = ((unsigned)buf[2] << 8 | buf[3]) & 0x0fff;
    *id = (buf[2] >> 4) & 0x0f;
    if (*id >= 10) return 0;
    return 1;
}
static void test_touch_decode() {
    // Known frame: TD_STATUS 2; record 0 type 2 (on) x 0x11c = 284, id 1, y 0x345 = 837; record 1 type 0 (down) x 0x437 = 1079, id 0,
    // y 0x77f = 1919.
    const uint8_t f1[15] = {0x00, 0x00, 0x02, 0x81, 0x1c, 0x13, 0x45, 0x00, 0x00, 0x04, 0x37, 0x07, 0x7f, 0x00, 0x00};
    thor_touch_point p[2];
    thor_touch_decode(f1, p);
    CHECK(p[0].type == 2 && p[0].x == 284 && p[0].y == 837 && p[0].id == 1);
    CHECK(p[1].type == 0 && p[1].x == 1079 && p[1].y == 1919 && p[1].id == 0);
    thor_touch_state st = {};
    CHECK(thor_touch_apply(&st, f1) == 0x3 && st.active == 0x3 && st.x[1] == 284 && st.y[1] == 837 && st.x[0] == 1079 && st.y[0] == 1919);
    // Record 0 up for id 1 (type 1: 0x40 in byte 0), record 1 reserved (0xff...): TD_STATUS 1. id 1 ends; id 0 is not in a down/on
    // record of a frame whose count (1) is <= 2, so it ends too (its up was lost).
    const uint8_t f2[15] = {0x00, 0x00, 0x01, 0x41, 0x1c, 0x13, 0x45, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    thor_touch_decode(f2, p);
    CHECK(p[0].type == 1 && p[0].id == 1 && p[1].type == 3);
    CHECK(thor_touch_apply(&st, f2) == 0 && st.active == 0);
    // id >= 10 is skipped (0xa in the id nibble), TD_STATUS 3: EDT semantics only, earlier ids kept.
    thor_touch_state s2 = {};
    const uint8_t f3[15] = {0, 0, 0x01, 0x80, 0x10, 0x20, 0x30, 0, 0, 0xff, 0, 0, 0, 0, 0};
    CHECK(thor_touch_apply(&s2, f3) == 0x4 && s2.active == 0x4 && s2.x[2] == 0x10 && s2.y[2] == 0x30);
    const uint8_t f4[15] = {0, 0, 0x03, 0x80, 0x11, 0xa0, 0x31, 0, 0, 0x80, 0x22, 0x50, 0x44, 0, 0};
    CHECK(thor_touch_apply(&s2, f4) == 0x20 && s2.active == (0x4 | 0x20) && s2.x[2] == 0x10 && s2.x[5] == 0x22 && s2.y[5] == 0x44);
    // TD_STATUS 0 ends everything; TD_STATUS > 10 drops the frame and changes nothing.
    const uint8_t bad[15] = {0, 0, 0x0b, 0x80, 0x11, 0x10, 0x31, 0, 0, 0xff, 0, 0, 0, 0, 0};
    CHECK(thor_touch_apply(&s2, bad) == THOR_TOUCH_APPLY_BAD && s2.active == (0x4 | 0x20));
    const uint8_t none[15] = {0, 0, 0x00, 0xff, 0xff, 0xff, 0xff, 0, 0, 0xff, 0xff, 0xff, 0xff, 0, 0};
    CHECK(thor_touch_apply(&s2, none) == 0 && s2.active == 0 && thor_touch_count(s2.active) == 0);
    CHECK(thor_touch_count(0x3ff) == 10 && thor_touch_count(0x21) == 2);
    // T17: TD_STATUS low nibble 11..14 drops, 15 is "count unknown" (EDT semantics, no <= 2 rule).
    for (unsigned nib = 11; nib <= 14; ++nib) {
        thor_touch_state s3 = {};
        uint8_t f[15] = {0, 0, (uint8_t)(0xf0u | nib), 0x80, 0x11, 0x10, 0x31, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        CHECK(thor_touch_apply(&s3, f) == THOR_TOUCH_APPLY_BAD && s3.active == 0);
    }
    {
        // The Linux idle frame (reg 0x00 read 3 times on the Thor, hw/thor/probe2): no contact, not bad, nothing to publish.
        const uint8_t idle[15] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        thor_touch_state s3 = {};
        CHECK(thor_touch_idle(idle) && thor_touch_apply(&s3, idle) == 0 && s3.active == 0 && !thor_touch_publish_needed(0, s3.active));
        thor_touch_decode(idle, p);
        CHECK(p[0].type == THOR_TOUCH_EVENT_RESERVED && p[1].type == THOR_TOUCH_EVENT_RESERVED);
        // Nibble 0xF with a valid down record (id 3 at 0x123,0x456; record 1 reserved): the contact is taken.
        const uint8_t fdown[15] = {0x00, 0xff, 0xff, 0x01, 0x23, 0x34, 0x56, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        CHECK(!thor_touch_idle(fdown));
        CHECK(thor_touch_apply(&s3, fdown) == 0x8 && s3.active == 0x8 && s3.x[3] == 0x123 && s3.y[3] == 0x456);
        // An idle frame after it does not end the contact (count unknown: no <= 2 rule, EDT keeps the slot until an up record).
        CHECK(thor_touch_apply(&s3, idle) == 0 && s3.active == 0x8);
        // Nibble 0xF with an on record for id 3 (moved) and a down for id 1.
        const uint8_t fon[15] = {0x00, 0xff, 0xff, 0x81, 0x00, 0x30, 0x10, 0xff, 0xff, 0x00, 0x05, 0x10, 0x07, 0xff, 0xff};
        CHECK(thor_touch_apply(&s3, fon) == 0x2 && s3.active == 0xa && s3.x[3] == 0x100 && s3.y[3] == 0x10 && s3.x[1] == 5 && s3.y[1] == 7);
        // Nibble 0xF with an up record for id 3: id 3 ends, id 1 (not mentioned) stays.
        const uint8_t fup[15] = {0x00, 0xff, 0xff, 0x41, 0x00, 0x30, 0x10, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        CHECK(thor_touch_apply(&s3, fup) == 0 && s3.active == 0x2);
        // Same up record with nibble 1: the <= 2 rule also ends id 1.
        uint8_t fup1[15]; memcpy(fup1, fup, 15); fup1[2] = 0x01;
        CHECK(thor_touch_apply(&s3, fup1) == 0 && s3.active == 0 && thor_touch_publish_needed(0x2, s3.active));   // the count-0 report
        CHECK(thor_touch_apply(&s3, idle) == 0 && s3.active == 0 && !thor_touch_publish_needed(0, s3.active));
        // Idle detection ignores byte 0 only.
        uint8_t idle2[15]; memcpy(idle2, idle, 15); idle2[0] = 0x40; CHECK(thor_touch_idle(idle2));
        for (unsigned i = 1; i < 15; ++i) {memcpy(idle2, idle, 15); idle2[i] = 0xfe; CHECK(!thor_touch_idle(idle2));}
    }
    // Random frames against the transcription.
    uint32_t x = 0xc0ffee;
    unsigned compared = 0;
    for (unsigned n = 0; n < 200000; ++n) {
        uint8_t f[15];
        for (unsigned i = 0; i < 15; ++i) f[i] = (uint8_t)(lcg(x) >> 24);
        thor_touch_decode(f, p);
        for (unsigned i = 0; i < 2; ++i) {
            unsigned type, rx, ry, id;
            const int use = edt_ref(f, i, &type, &rx, &ry, &id);
            CHECK(p[i].type == (f[3 + 6 * i] >> 6));
            if (use) {CHECK(p[i].x == rx && p[i].y == ry && p[i].id == id && p[i].type == type); ++compared;}
            else CHECK(p[i].type == 3 || p[i].id >= 10);
        }
    }
    printf("touch decode: known frames + %u random records equal to the edt-ft5x06 isr transcription\n", compared);
}
// Expected corner mapping, written out by hand from the bit definitions (invert X, invert Y, then swap), corners in raw order
// (0,0) (1079,0) (0,1919) (1079,1919); H = 30479 / 20319 full scale.
static void test_touch_map() {
    const unsigned cx[4] = {0, 1079, 0, 1079}, cy[4] = {0, 0, 1919, 1919};
    const int X = THOR_TOUCH_HID_X_MAX, Y = THOR_TOUCH_HID_Y_MAX;
    const int expect[8][4][2] = {
        {{0, 0}, {X, 0}, {0, Y}, {X, Y}},   // 0: as is
        {{0, 0}, {0, Y}, {X, 0}, {X, Y}},   // 1: swap
        {{X, 0}, {0, 0}, {X, Y}, {0, Y}},   // 2: invert X
        {{0, Y}, {0, 0}, {X, Y}, {X, 0}},   // 3: invert X, swap (default for rotate=3)
        {{0, Y}, {X, Y}, {0, 0}, {X, 0}},   // 4: invert Y
        {{X, 0}, {X, Y}, {0, 0}, {0, Y}},   // 5: invert Y, swap
        {{X, Y}, {0, Y}, {X, 0}, {0, 0}},   // 6: invert both
        {{X, Y}, {X, 0}, {0, Y}, {0, 0}},   // 7: invert both, swap
    };
    for (unsigned m = 0; m < 8; ++m)
        for (unsigned c = 0; c < 4; ++c) {
            int hx = -1, hy = -1;
            CHECK(thor_touch_map(m, cx[c], cy[c], &hx, &hy) == 0);
            if (hx != expect[m][c][0] || hy != expect[m][c][1]) printf("  map %u corner %u: got %d,%d\n", m, c, hx, hy);
            CHECK(hx == expect[m][c][0] && hy == expect[m][c][1]);
        }
    CHECK(THOR_TOUCH_MAP_DEFAULT == 3u);
    // Boot-arg handling.
    int bad = 0;
    CHECK(thor_touch_map_arg(0, 5, &bad) == 3 && !bad);
    CHECK(thor_touch_map_arg(1, 0, &bad) == 0 && !bad);
    CHECK(thor_touch_map_arg(1, 7, &bad) == 7 && !bad);
    CHECK(thor_touch_map_arg(1, 8, &bad) == 3 && bad);
    // The rotate=3 derivation: native_legacy_rotate_pixels mode 3 (NativeLegacyRequest.h:79-80) puts system pixel (sx, sy) of the
    // 1920x1080 landscape frame at panel (dx, dy) = (height-1-sy, sx). A touch at that panel point (raw = panel axes) must map to the
    // HID point of (sx, sy): hx = sx * 30479 / 1919, hy = sy * 20319 / 1079. Every pixel.
    unsigned bad3 = 0;
    for (unsigned sy = 0; sy < 1080; ++sy)
        for (unsigned sx = 0; sx < 1920; ++sx) {
            const unsigned width = 1920, height = 1080;
            const unsigned dx = height - 1 - sy, dy = sx;   // mode 3
            (void)width;
            int hx, hy;
            thor_touch_map(THOR_TOUCH_MAP_DEFAULT, dx, dy, &hx, &hy);
            bad3 += hx != (int)(sx * 30479u / 1919u) || hy != (int)(sy * 20319u / 1079u);
        }
    CHECK(bad3 == 0);
    // HID bounds: every raw point (and out-of-range ones, clamped) for every map stays in 0..30479 x 0..20319, and NativeHidInput's
    // transformCoordinate (HID:270-273, maxima 30480/20320) then spans 0..32767 exactly.
    auto transform = [](int value, int maximum) -> unsigned {
        if (value < 0) value = 0;
        if (value >= maximum) value = maximum - 1;
        return (unsigned)((long long)value * 32767 / (maximum - 1));
    };
    unsigned out = 0, oor = 0;
    int minx = 1 << 30, maxx = -1, miny = 1 << 30, maxy = -1;
    for (unsigned m = 0; m < 8; ++m)
        for (unsigned ry = 0; ry < 1920 + 64; ry += (ry < 1900 ? 7 : 1))
            for (unsigned rx = 0; rx < 1080 + 64; rx += (rx < 1060 ? 3 : 1)) {
                int hx, hy;
                const int c = thor_touch_map(m, rx, ry, &hx, &hy);
                oor += (unsigned)c;
                CHECK(c == (rx > 1079 || ry > 1919));
                out += hx < 0 || hx > 30479 || hy < 0 || hy > 20319;
                if (hx < minx) minx = hx;
                if (hx > maxx) maxx = hx;
                if (hy < miny) miny = hy;
                if (hy > maxy) maxy = hy;
            }
    {int hx, hy; thor_touch_map(3, 0xfff, 0xfff, &hx, &hy); CHECK(hx == 30479 && hy == 0);}
    CHECK(out == 0 && oor > 0 && minx == 0 && maxx == 30479 && miny == 0 && maxy == 20319);
    CHECK(transform(0, 30480) == 0 && transform(30479, 30480) == 32767 && transform(0, 20320) == 0 && transform(20319, 20320) == 32767);
    printf("touch map: 8 maps x 4 corners, rotate=3 derivation over 1920x1080 pixels, HID x 0..%d y 0..%d (descriptor 0..32767)\n", maxx, maxy);
}
// Retry policy.
struct fake_bus {unsigned fail_first, calls; unsigned sleeps[8], nsleep;};
static int fake_xfer(void *c) {fake_bus *b = static_cast<fake_bus *>(c); return b->calls++ < b->fail_first ? GeniFailed : GeniDone;}
static void fake_sleep(void *c, unsigned ms) {fake_bus *b = static_cast<fake_bus *>(c); if (b->nsleep < 8) b->sleeps[b->nsleep] = ms; ++b->nsleep;}
static void test_touch_retry() {
    for (unsigned k = 0; k <= 6; ++k) {
        fake_bus fb = {k, 0, {}, 0};
        thor_touch_bus bus = {};
        const int ok = thor_touch_read(&bus, fake_xfer, fake_sleep, &fb);
        const unsigned attempts = k < 5 ? k + 1 : 5;
        CHECK(ok == (k < 5 ? 1 : 0) && fb.calls == attempts && bus.transfers == attempts && bus.errors == (k < 5 ? k : 5));
        CHECK(bus.retries == attempts - 1 && bus.giveups == (k < 5 ? 0u : 1u) && fb.nsleep == attempts - 1);
        unsigned total = 0;
        for (unsigned i = 0; i < fb.nsleep; ++i) {CHECK(fb.sleeps[i] == (1u << i)); total += fb.sleeps[i];}
        CHECK(total <= 15);
    }
    CHECK(THOR_TOUCH_RETRIES == 4 && THOR_TOUCH_FRAME_BYTES == 15 && THOR_TOUCH_POLL_MS == 8);
}
// A GENI engine model for one slave (the FT5426 at 0x38, register file + frame at 0x00), enough for GeniI2c.c's single-byte and
// buffered paths. Every store is recorded; after the hand-over every store must pass thor_touch_store_ok.
struct geni_model {
    uint32_t reg[0x1000 / 4];
    uint32_t status;
    int active, op, hold;
    uint8_t slave[256], ptr;
    uint32_t rxq[16], rx_head, rx_level, rx_len;
    int nack, mute;
    int guarded;
    unsigned stores, refused, guarded_stores, regs_seen[0x1000 / 4];
};
static geni_model gm;
static uint32_t gm_read(void *, uint32_t r) {
    if (r == GENI_M_IRQ_STATUS) return gm.status;
    if (r == GENI_RX_FIFO_STATUS) return gm.rx_level;
    if (r == GENI_TX_FIFO_STATUS) return 0;
    if (r == GENI_RX_FIFO) {if (!gm.rx_level) return 0; --gm.rx_level; return gm.rxq[gm.rx_head++ % 16];}
    return gm.reg[(r & 0xfff) / 4];
}
static void gm_write(void *, uint32_t r, uint32_t v) {
    ++gm.stores;
    if (gm.guarded) {++gm.guarded_stores; gm.regs_seen[(r & 0xfff) / 4]++; if (!thor_touch_store_ok(r, v)) ++gm.refused;}
    switch (r) {
    case GENI_M_IRQ_CLEAR: gm.status &= ~v; return;
    case GENI_M_CMD_CTRL:
        if (v == GENI_CMD_CTRL_CANCEL && !gm.mute) gm.status |= GENI_M_CMD_CANCEL;
        if (v == GENI_CMD_CTRL_ABORT && !gm.mute) gm.status |= GENI_M_CMD_ABORT;
        gm.active = 0;
        return;
    case GENI_M_CMD0:
        gm.op = (int)(v >> 27); gm.hold = (v & GENI_STOP_STRETCH) != 0; gm.active = 1;
        if (gm.mute) return;
        if (((v >> 9) & 0x7f) != 0x38 || gm.nack) {gm.status |= (1u << 10) | GENI_M_CMD_DONE; gm.active = 0; return;}   // NACK (GP_IRQ)
        if (gm.op == GENI_OP_WRITE) {if (gm.reg[GENI_TX_WATERMARK / 4]) gm.status |= GENI_M_TX_WATERMARK;}
        else {
            gm.rx_head = 0; gm.rx_level = 0;
            for (uint32_t i = 0; i < gm.rx_len; i += 4) {
                uint32_t w = 0;
                for (uint32_t k = 0; k < 4 && i + k < gm.rx_len; ++k) w |= (uint32_t)gm.slave[(uint8_t)(gm.ptr + i + k)] << (8 * k);
                gm.rxq[gm.rx_level++] = w;
            }
            gm.status |= GENI_M_RX_LAST | GENI_M_CMD_DONE; gm.active = 0;
        }
        break;
    case GENI_TX_FIFO: gm.ptr = (uint8_t)v; if (gm.active && gm.op == GENI_OP_WRITE) {gm.status |= GENI_M_CMD_DONE; gm.active = 0;} break;
    case GENI_RX_LEN: gm.rx_len = v; break;
    case GENI_TX_WATERMARK: if (v && gm.active && gm.op == GENI_OP_WRITE) gm.status |= GENI_M_TX_WATERMARK; break;
    default: break;
    }
    gm.reg[(r & 0xfff) / 4] = v;
}
static GeniI2c g_touch;
static int gm_xfer(void *ctx) {
    uint8_t *frame = static_cast<uint8_t *>(ctx);
    static const uint8_t reg = THOR_TOUCH_REG;
    if (geni_i2c_start_read_buffer(&g_touch, &reg, 1, frame, THOR_TOUCH_FRAME_BYTES)) return -1;
    for (unsigned stage = 0;; ++stage) {
        for (unsigned i = 0; i < 50; ++i) {const int r = geni_i2c_poll(&g_touch); if (r != GeniPending) return r;}
        const int r = geni_i2c_timeout(&g_touch);
        if (r != GeniPending) return r;
        if (stage >= 2) return GeniFailed;
    }
}
static void gm_sleep(void *, unsigned) {}
static uint8_t snap_reg, *snap_buf;
static int gm_snap_xfer(void *) {
    if (!thor_touch_read_ok(snap_reg, 16) || geni_i2c_start_read_buffer(&g_touch, &snap_reg, 1, snap_buf, 16)) return -1;
    for (unsigned stage = 0;; ++stage) {
        for (unsigned i = 0; i < 50; ++i) {const int r = geni_i2c_poll(&g_touch); if (r != GeniPending) return r;}
        const int r = geni_i2c_timeout(&g_touch);
        if (r != GeniPending) return r;
        if (stage >= 2) return GeniFailed;
    }
}
static void test_touch_geni() {
    memset(&gm, 0, sizeof gm);
    gm.reg[GENI_FW_REVISION / 4] = GENI_PROTO_I2C << 8;
    gm.reg[GENI_CLK_CFG / 4] = THOR_IN_I2C_CLK_CFG;
    gm.reg[GENI_SCL_COUNTERS / 4] = THOR_IN_I2C_SCL;
    gm.reg[GENI_HW_PARAM_1 / 4] = 16u << 16;
    gm.slave[0xa6] = 0x21;
    const uint8_t frame0[15] = {0x00, 0x00, 0x02, 0x81, 0x1c, 0x13, 0x45, 0x00, 0x00, 0x04, 0x37, 0x07, 0x7f, 0x00, 0x00};
    memcpy(gm.slave, frame0, 15);
    const GeniIo io = {gm_read, gm_write, nullptr};
    uint32_t config = 0;
    // The identity read as i2cPart does it (unguarded): prepare, one single-byte read of 0xA6.
    CHECK(geni_i2c_prepare(&g_touch, &io, THOR_IN_FT_ADDR, &config) == 0);
    CHECK(geni_i2c_start_read(&g_touch, 0xa6) == 0);
    {int r = GeniPending; for (unsigned i = 0; r == GeniPending && i < 50; ++i) r = geni_i2c_poll(&g_touch); CHECK(r == GeniDone && g_touch.data == 0x21);}
    // Hand-over: from here every store is checked.
    gm.guarded = 1;
    thor_touch_bus bus = {};
    uint8_t frame[15];
    CHECK(thor_touch_read(&bus, gm_xfer, gm_sleep, frame) == 1 && !memcmp(frame, frame0, 15) && bus.retries == 0);
    thor_touch_state st = {};
    CHECK(thor_touch_apply(&st, frame) == 0x3);
    // NACK on every attempt: 5 transfers, give-up; then a good one.
    gm.nack = 1;
    CHECK(thor_touch_read(&bus, gm_xfer, gm_sleep, frame) == 0 && bus.giveups == 1 && bus.retries == 4 && bus.errors == 5);
    gm.nack = 0;
    CHECK(thor_touch_read(&bus, gm_xfer, gm_sleep, frame) == 1 && !memcmp(frame, frame0, 15));
    // A silent engine: the cancel/abort ladder (M_CMD_CTRL cancel then abort), still only admitted stores.
    gm.mute = 1;
    CHECK(thor_touch_read(&bus, gm_xfer, gm_sleep, frame) == 0 && bus.giveups == 2);
    gm.mute = 0;
    gm.status = 0;
    CHECK(thor_touch_read(&bus, gm_xfer, gm_sleep, frame) == 1 && !memcmp(frame, frame0, 15));
    CHECK(gm.refused == 0 && gm.guarded_stores > 0);
    // The registers stored after the hand-over are exactly the ThorTouch.h list.
    const uint32_t allowed[] = {GENI_TX_LEN, GENI_M_CMD0, GENI_TX_WATERMARK, GENI_TX_FIFO, GENI_RX_WATERMARK, GENI_RX_RFR_WATERMARK,
                                GENI_M_IRQ_EN, GENI_RX_LEN, GENI_M_IRQ_CLEAR, GENI_M_CMD_CTRL};
    unsigned distinct = 0, outside = 0;
    for (unsigned i = 0; i < 0x1000 / 4; ++i) {
        if (!gm.regs_seen[i]) continue;
        ++distinct;
        bool ok = false;
        for (uint32_t a : allowed) ok = ok || a == i * 4u;
        outside += !ok;
        if (!ok) printf("  store to 0x%x outside the list\n", i * 4u);
    }
    CHECK(outside == 0 && distinct == sizeof allowed / sizeof allowed[0]);
    // The guard itself: configuration stores of prepare, other addresses, other lengths and SE_IRQ_EN are refused.
    CHECK(!thor_touch_store_ok(GENI_DMA_MODE, 0) && !thor_touch_store_ok(GENI_TX_PACK0, 0x7f8fe) && !thor_touch_store_ok(GENI_SE_IRQ_EN, 0));
    CHECK(!thor_touch_store_ok(GENI_CLK_CFG, THOR_IN_I2C_CLK_CFG) && !thor_touch_store_ok(GENI_SCL_COUNTERS, THOR_IN_I2C_SCL));
    CHECK(!thor_touch_store_ok(GENI_M_CMD0, (GENI_OP_READ << 27) | (0x39u << 9)) && !thor_touch_store_ok(GENI_M_CMD0, (GENI_OP_WRITE << 27) | (0x38u << 9)));
    CHECK(!thor_touch_store_ok(GENI_RX_LEN, 63) && thor_touch_store_ok(GENI_RX_LEN, 16) && thor_touch_store_ok(GENI_RX_LEN, 15));
    CHECK(!thor_touch_store_ok(GENI_TX_LEN, 2) && !thor_touch_store_ok(GENI_TX_FIFO, 0xa6) && !thor_touch_store_ok(0x1000u, 0));
    // T17: TX_FIFO admits exactly 0x00/0x80/0x90/0xA0/0xB0, RX_LEN exactly 15/16 (every 32-bit value of the low 2^20 and high bits).
    {
        unsigned fifo = 0, rxlen = 0;
        for (uint32_t v = 0; v < (1u << 20); ++v) {
            for (uint32_t hi : {0u, 0x100u, 0x80000000u, 0xffffff00u}) {
                const uint32_t w = v | hi;
                if (thor_touch_store_ok(GENI_TX_FIFO, w)) {++fifo; CHECK(w == 0 || w == 0x80 || w == 0x90 || w == 0xa0 || w == 0xb0);}
                if (thor_touch_store_ok(GENI_RX_LEN, w)) {++rxlen; CHECK(w == 15 || w == 16);}
            }
        }
        CHECK(fifo == 5 && rxlen == 2);
        // Read pairs: (0x00, 15) and (0x80..0xB0 step 0x10, 16) only.
        unsigned pairs = 0;
        for (unsigned r = 0; r < 256; ++r) for (unsigned l = 0; l < 64; ++l) if (thor_touch_read_ok(r, l)) {
            ++pairs; CHECK((r == 0 && l == 15) || ((r == 0x80 || r == 0x90 || r == 0xa0 || r == 0xb0) && l == 16));
        }
        CHECK(pairs == 5 && !thor_touch_read_ok(0x00, 16) && !thor_touch_read_ok(0x80, 15) && !thor_touch_read_ok(0xa6, 16));
        printf("touch store guard: TX_FIFO {00,80,90,a0,b0}, RX_LEN {15,16}, read pairs %u\n", pairs);
    }
    // T17 snapshot reads through the real GeniI2c.c, guarded: the Linux register file comes back byte for byte, 0 refused.
    {
        static const uint8_t linux_regs[64] = {
            0x70, 0x4b, 0x0d, 0x09, 0x09, 0x80, 0x01, 0x05, 0x0c, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x52,
            0x3c, 0x00, 0x01, 0x54, 0x01, 0x01, 0x21, 0x01, 0x8d, 0x01, 0x02, 0x00, 0x5a, 0x01, 0x01, 0x01,
            0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x55};
        memcpy(gm.slave + 0x80, linux_regs, 64);
        const unsigned refused0 = gm.refused;
        for (unsigned blk = 0; blk < THOR_TOUCH_SNAP_BLOCKS; ++blk) {
            snap_reg = thor_touch_snap_base(blk);
            uint8_t buf[16];
            snap_buf = buf;
            CHECK(thor_touch_read(&bus, gm_snap_xfer, gm_sleep, nullptr) == 1 && !memcmp(buf, linux_regs + 16 * blk, 16));
            volatile uint32_t words[4];
            thor_touch_pack(buf, 16, words);
            for (unsigned i = 0; i < 16; ++i) CHECK(thor_touch_byte(words, i) == linux_regs[16 * blk + i]);
        }
        CHECK(gm.refused == refused0 && gm.refused == 0);
        // A frame still reads after the snapshot (register pointer back at 0x00).
        CHECK(thor_touch_read(&bus, gm_xfer, gm_sleep, frame) == 1 && !memcmp(frame, frame0, 15) && gm.refused == 0);
    }
    CHECK(!thor_touch_store_ok(THOR_IN_GENI_CGC_CTRL, 0x7f) && !thor_touch_store_ok(THOR_IN_GENI_FORCE_DEFAULT, 1));
    printf("touch GENI: real GeniI2c.c buffered reads (ok, 5x NACK give-up, silent engine cancel/abort), %u guarded stores to %u registers, 0 refused\n",
           gm.guarded_stores, distinct);
}
// The [thor touch] rows: each format text is used exactly once in BootLog.c, the tag is in log_tags, and the worst cases fit.
static void test_touch_rows() {
    char path[512];
    snprintf(path, sizeof path, "%s", __FILE__);
    char *slash = strrchr(path, '/');
    snprintf(slash ? slash + 1 : path, sizeof path - (size_t)(slash ? slash + 1 - path : 0), "BootLog.c");
    FILE *f = fopen(path, "rb");
    CHECK(f != nullptr);
    if (f) {
        static char text[1 << 20];
        const size_t len = fread(text, 1, sizeof text - 1, f);
        fclose(f);
        text[len] = 0;
        for (const char *name : {"THOR_TOUCH_S_FMT,", "THOR_TOUCH_P_FMT,", "THOR_TOUCH_X_FMT,", "THOR_TOUCH_D_HEAD)", "THOR_TOUCH_D_ITEM,",
                                 "THOR_TOUCH_C_FMT,", "THOR_TOUCH_H_HEAD)", "THOR_TOUCH_H_ITEM,", "THOR_TOUCH_F_HEAD,", "THOR_TOUCH_GS_FMT,",
                                 "THOR_TOUCH_G_HEAD,", "THOR_TOUCH_G_FAIL)"}) {
            unsigned count = 0;
            for (const char *p = strstr(text, name); p; p = strstr(p + 1, name)) ++count;
            if (count != 1) printf("  %s used %u times in BootLog.c\n", name, count);
            CHECK(count == 1);
        }
        CHECK(strstr(text, "{\"thor touch\", LogInput}") != nullptr && strstr(text, "#include \"ThorTouch.h\"") != nullptr);
    }
    char row[512];
    const unsigned U = 0xffffffffu;
    const int s = snprintf(row, sizeof row, THOR_TOUCH_S_FMT, (int)0x80000000u, U, U, U, U, U, U, U, U, U);
    const int pp = snprintf(row, sizeof row, THOR_TOUCH_P_FMT, U, U, U, U, U, U, U, U);
    const int x = snprintf(row, sizeof row, THOR_TOUCH_X_FMT, U, U, U, U, U, (int)0x80000000u, (int)0x80000000u, U);
    int d = snprintf(row, sizeof row, "%s", THOR_TOUCH_D_HEAD);
    for (unsigned i = 0; i < THOR_TOUCH_NDOWN; ++i) d += snprintf(row + d, sizeof row - (size_t)d, THOR_TOUCH_D_ITEM, 0xffffu, 0xffffu, U / 1000u, 999u);
    CHECK(s > 0 && s + 1 < 240 && pp > 0 && pp + 1 < 240 && x > 0 && x + 1 < 240 && d > 0 && d + 1 < 240);
    const int dworst = d;
    // A typical run.
    snprintf(row, sizeof row, THOR_TOUCH_S_FMT, 2, 21500u, 3u, 0u, 70000u, 900u, 905u, 3u, 3u, 0u);
    CHECK(!strcmp(row, "[thor touch] S st=2 t=21500 map=3 poll=0 loops=70000 intlo=900 fr=905 err=3 rty=3 gup=0"));
    d = snprintf(row, sizeof row, "%s", THOR_TOUCH_D_HEAD);
    d += snprintf(row + d, sizeof row - (size_t)d, THOR_TOUCH_D_ITEM, 12u, 1907u, 312u, 45u);
    CHECK(!strcmp(row, "[thor touch] D 12,1907@312.045"));
    // T17 rows, worst cases.
    const int c = snprintf(row, sizeof row, THOR_TOUCH_C_FMT, U, U, U);
    int h = snprintf(row, sizeof row, "%s", THOR_TOUCH_H_HEAD);
    for (unsigned i = 0; i < 16; ++i) h += snprintf(row + h, sizeof row - (size_t)h, THOR_TOUCH_H_ITEM, U);
    int fw = snprintf(row, sizeof row, THOR_TOUCH_F_HEAD, THOR_TOUCH_NRAW, U / 1000u, 999u);
    for (unsigned i = 0; i < THOR_TOUCH_FRAME_BYTES; ++i) fw += snprintf(row + fw, sizeof row - (size_t)fw, THOR_TOUCH_BYTE, 0xffu);
    const int gs = snprintf(row, sizeof row, THOR_TOUCH_GS_FMT, 'b', U / 1000u, 999u, U, U);
    int gw = snprintf(row, sizeof row, THOR_TOUCH_G_HEAD, 'b', 0xb0u);
    for (unsigned i = 0; i < THOR_TOUCH_SNAP_BYTES; ++i) gw += snprintf(row + gw, sizeof row - (size_t)gw, THOR_TOUCH_BYTE, 0xffu);
    CHECK(c + 1 < 240 && h + 1 < 240 && fw + 1 < 240 && gs + 1 < 240 && gw + 1 < 240);
    // G rows read like the Linux file's lines (hw/thor/probe2/linux-ft5426-regs-20261215.txt) with "0x" removed.
    {
        static const char *linux_lines[4] = {
            "0x80: 0x70 0x4b 0x0d 0x09 0x09 0x80 0x01 0x05 0x0c 0x1e 0x00 0x00 0x00 0x00 0x00 0x00",
            "0x90: 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x52",
            "0xa0: 0x3c 0x00 0x01 0x54 0x01 0x01 0x21 0x01 0x8d 0x01 0x02 0x00 0x5a 0x01 0x01 0x01",
            "0xb0: 0x00 0x0a 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x00 0x55"};
        for (unsigned blk = 0; blk < 4; ++blk) {
            uint8_t bytes[16];
            unsigned base = 0;
            const char *lp = linux_lines[blk];
            sscanf(lp, "0x%x:", &base);
            lp = strchr(lp, ':') + 1;
            for (unsigned i = 0; i < 16; ++i) {unsigned v; int used = 0; sscanf(lp, " 0x%x%n", &v, &used); bytes[i] = (uint8_t)v; lp += used;}
            CHECK(base == thor_touch_snap_base(blk));
            volatile uint32_t words[4];
            thor_touch_pack(bytes, 16, words);
            int n = snprintf(row, sizeof row, THOR_TOUCH_G_HEAD, 'a', (unsigned)thor_touch_snap_base(blk));
            for (unsigned i = 0; i < 16; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_TOUCH_BYTE, thor_touch_byte(words, i));
            char expect[128] = "[thor touch] Ga ";
            size_t e = strlen(expect);
            for (const char *q = linux_lines[blk]; *q; ++q) {if (q[0] == '0' && q[1] == 'x') {++q; continue;} expect[e++] = *q;}
            expect[e] = 0;
            if (strcmp(row, expect)) printf("  G row '%s' != '%s'\n", row, expect);
            CHECK(!strcmp(row, expect));
        }
    }
    printf("touch rows: S worst %d, P %d, X %d, D %d, C %d, H %d, F %d, GS %d, G %d chars (row 240 incl. newline)\n", s, pp, x, dworst,
           c, h, fw, gs, gw);
}
// T17 raw capture: idle/non-idle counts, histogram, first 8 non-idle frames and the latest.
static void test_touch_capture() {
    static volatile uint32_t t[THOR_TOUCH_WORDS];
    const uint8_t idle[15] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    for (unsigned i = 0; i < 1000; ++i) thor_touch_log_frame(t, idle, 20000 + 8 * i);
    CHECK(t[TT_IDLE] == 1000 && t[TT_NONIDLE] == 0 && t[TT_RAW_N] == 0 && t[TT_HIST + 15] == 1000 && t[TT_LAST_RAW] == 0);
    uint8_t f[15];
    for (unsigned k = 0; k < 20; ++k) {
        for (unsigned i = 0; i < 15; ++i) f[i] = (uint8_t)(k * 16 + i);
        f[2] = (uint8_t)(k % 16);
        thor_touch_log_frame(t, f, 30000 + k);
        thor_touch_log_frame(t, idle, 30500 + k);
    }
    CHECK(t[TT_IDLE] == 1020 && t[TT_NONIDLE] == 20 && t[TT_RAW_N] == THOR_TOUCH_NRAW);
    unsigned hist = 0;
    for (unsigned n = 0; n < 16; ++n) hist += t[TT_HIST + n];
    CHECK(hist == 1040 && t[TT_HIST + 0] == 2 && t[TT_HIST + 3] == 2 && t[TT_HIST + 15] == 1020 + 1);
    for (unsigned k = 0; k < THOR_TOUCH_NRAW; ++k) {
        CHECK(t[TT_RAW + 5 * k] == 30000 + k);
        for (unsigned i = 0; i < 15; ++i) CHECK(thor_touch_byte(t + TT_RAW + 5 * k + 1, i) == (i == 2 ? k % 16 : (k * 16 + i) & 0xff));
    }
    CHECK(t[TT_LAST_RAW] == 30019);
    for (unsigned i = 0; i < 15; ++i) CHECK(thor_touch_byte(t + TT_LAST_RAW + 1, i) == (i == 2 ? 19 % 16 : (19 * 16 + i) & 0xff));
    CHECK(TT_WORDS <= THOR_TOUCH_WORDS && TT_RAW + 5 * THOR_TOUCH_NRAW == TT_LAST_RAW && TT_SNAP + 2 * TT_SNAP_WORDS == TT_WORDS);
    printf("touch capture: 1040 frames, 20 non-idle, 8 kept + latest, histogram sums; layout %u of %u words\n", (unsigned)TT_WORDS,
           THOR_TOUCH_WORDS);
}

int main() {
    test_debounce();
    test_pins();
    test_gate();
    test_layout();
    test_write_allow_list();
    test_rmw();
    test_reset_sequence();
    test_i2c_constants();
    test_layout2();
    test_mux();
    test_chord_mask();
    test_ayn();
    test_rail_allow_list();
    test_rsc_stores();
    test_rail_order();
    test_r5_row();
    test_tlmm_walk();
    test_tlmm_rows();
    test_touch_decode();
    test_touch_map();
    test_touch_retry();
    test_touch_geni();
    test_touch_rows();
    test_touch_capture();
    if (failures) {printf("ThorInputProbeTests: %d FAILED\n", failures); return 1;}
    printf("ThorInputProbeTests: all passed (debounce 10 traces, pin guard, engine gate, layout, write allow-list, CTL/IO RMW 400k cases, "
           "reset sequence, I2C constants, layout2, mux values 65536+200k cases, chord mask, rail allow-list 6+3/1065k, RSC stores incl. ldob14, R2 rule, R5 row, tlmm walk 202, tlmm rows, touch decode/map/retry/GENI stores/rows, T17 0xF decode/guard/snapshot/capture)\n");
    return 0;
}
