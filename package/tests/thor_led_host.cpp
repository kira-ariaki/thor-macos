// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorLed.h with the real GeniI2c.c on a model of the pins, clocks, two serial engines and two HTR3212.
//   package/tests/thor_led_host.sh
#include <map>
#include <vector>
#include <stdio.h>
#include <string.h>
#include "../ThorLed.h"
static unsigned long checks, failures;
#define CHECK(x) do {++checks; if (!(x)) {++failures; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x);}} while (0)

struct Chip {uint8_t r[256] = {}, pwm[12] = {}, ctl[12] = {}; unsigned writes = 0;};
struct Board {
    std::map<uint32_t, uint32_t> reg[TL_NWIN];
    Chip chip[2];
    uint32_t irq[2] = {}; int cmd[2] = {};
    unsigned hangs = 0, stores = 0, votes = 0, bright = 0;
    int nack = -1, silent = -1;                      // side
    bool vote_bad = false, clock_dead = false;
    std::vector<uint32_t> wire;                      // side << 16 | value << 8 | register
};
static bool clocked(Board &b, unsigned i) {return (b.reg[TL_W_VOTE][i ? 0x10 : 0x08] & (i ? 0x106u : 0x700000u)) == (i ? 0x106u : 0x700000u) && !b.clock_dead;}
static bool lit(Board &b, unsigned i) {
    const unsigned w = i ? TL_W_SDB1 : TL_W_SDB0;
    if (!((b.reg[w][0] & 0x200) && (b.reg[w][4] & 2)) || !(b.chip[i].r[0] & 1) || (b.chip[i].r[0x4a] & 1)) return false;
    for (unsigned c = 0; c < 12; ++c) if (b.chip[i].pwm[c] && (b.chip[i].ctl[c] & 1)) return true;
    return false;
}
static uint32_t rd(void *c, unsigned w, uint32_t off) {
    Board &b = *(Board *)c;
    if (w == TL_W_SE0 || w == TL_W_SE1) {
        const unsigned i = w - TL_W_SE0;
        if (!clocked(b, i)) ++b.hangs;               // on the device this read never returns
        if (off == GENI_M_IRQ_STATUS) return b.irq[i] | (b.cmd[i] && b.reg[w][GENI_TX_WATERMARK] ? GENI_M_TX_WATERMARK : 0);
    }
    if (w == TL_W_S0 && off == 0x004) return clocked(b, 0) ? 0 : 0x80000000u;
    if (w == TL_W_S4 && off == 0x4e4) return clocked(b, 1) ? 0 : 0x80000000u;
    return b.reg[w][off];
}
static void wr(void *c, unsigned w, uint32_t off, uint32_t v) {
    Board &b = *(Board *)c;
    ++b.stores;
    CHECK(w < TL_W_RW);
    if (w != TL_W_SE0 && w != TL_W_SE1) {b.reg[w][off] = v; return;}
    const unsigned i = w - TL_W_SE0;
    if (!clocked(b, i)) ++b.hangs;
    b.reg[w][off] = v;
    if (off == GENI_M_IRQ_CLEAR) b.irq[i] &= ~v;
    if (off == GENI_M_CMD_CTRL) {b.irq[i] |= v & 4 ? GENI_M_CMD_CANCEL : GENI_M_CMD_ABORT; b.cmd[i] = 0;}
    if (off == GENI_M_CMD0) {
        CHECK(v == (1u << 27 | 0x3cu << 9));         // a write to 0x3c with a stop
        b.cmd[i] = b.silent != (int)i;
    }
    if (off != GENI_TX_FIFO || !b.cmd[i]) return;
    b.cmd[i] = 0;
    CHECK(b.reg[w][GENI_TX_LEN] == 2 && (b.reg[i ? TL_W_SDA1 : TL_W_SDA0][0] == 0x2007) && (b.reg[i ? TL_W_SCL1 : TL_W_SCL0][0] == 0x2007));
    if (b.nack == (int)i || (b.reg[TL_W_T99][4] & 2) == 0) {b.irq[i] |= 1u << 10 | GENI_M_CMD_DONE; return;}
    const uint8_t r = (uint8_t)v, x = (uint8_t)(v >> 8);
    Chip &h = b.chip[i];
    ++h.writes; b.wire.push_back(i << 16 | (v & 0xffff));
    if (r == 0x4f) {h = Chip();} else h.r[r] = x;
    if (r == 0x25) {memcpy(h.pwm, h.r + 0x0d, 12); memcpy(h.ctl, h.r + 0x32, 12);}
    if (lit(b, i)) ++b.bright;
    b.irq[i] |= GENI_M_CMD_DONE;
}
static int vote(void *c, uint32_t off, uint32_t bits) {
    Board &b = *(Board *)c; ++b.votes;
    CHECK((off == 0x08 && bits == 0x700000) || (off == 0x10 && bits == 0x106));
    if (b.vote_bad) return -1;
    b.reg[TL_W_VOTE][off] |= bits; return 0;
}
static void waitUs(void *, unsigned) {}
struct Run {Board b; uint32_t k[TL_WORDS] = {}; ThorLed s = {};};
static void setup(Run &r, unsigned level) {
    r = Run();
    Board &b = r.b;
    b.reg[TL_W_VOTE][0x08] = 0x443c2380; b.reg[TL_W_VOTE][0x10] = 0x30006;   // T204T, without the S4 bit
    b.reg[TL_W_T99][0] = 0x201; b.reg[TL_W_T99][4] = 3;
    for (unsigned w : {TL_W_SDA0, TL_W_SCL0, TL_W_SDA1, TL_W_SCL1}) {b.reg[w][0] = 1; b.reg[w][4] = 1;}
    for (unsigned w : {TL_W_SDB0, TL_W_SDB1}) b.reg[w][0] = 1;
    for (unsigned w : {TL_W_SE0, TL_W_SE1}) {b.reg[w][GENI_FW_REVISION] = 0x303; b.reg[w][GENI_SE_IRQ_EN] = 0xf; b.reg[w][GENI_HW_PARAM_0] = 0x20102864;}
    r.s.io = {&r.b, rd, wr, vote, waitUs}; r.s.k = r.k; r.s.level = level;
}
static int state(Run &r, unsigned i) {return (int)r.k[TL_SIDE + i * TLS_WORDS + TLS_STATE];}

static void levels() {
    Run r;
    setup(r, 1); tl_start(&r.s);
    CHECK(state(r, 0) == 1 && state(r, 1) == 1 && !r.b.stores && !r.b.votes && !r.b.hangs);
    setup(r, 2); tl_start(&r.s);
    CHECK(state(r, 0) == 2 && state(r, 1) == 2 && !r.b.hangs && !r.k[TL_REFUSED]);
    CHECK((r.b.wire == std::vector<uint32_t>{0, 0x10000}));                    // one write per chip: register 0 = 0
    CHECK(r.b.reg[TL_W_SDB0][0] == 1 && r.b.reg[TL_W_SDB1][0] == 1 && !(r.b.reg[TL_W_SE0][GENI_SE_IRQ_EN] & 4));
    tl_tick(&r.s, 0x64ffffff, 0);
    CHECK(r.b.wire.size() == 2);
    setup(r, 3); tl_start(&r.s);
    CHECK(state(r, 0) == 3 && state(r, 1) == 3 && !r.b.hangs && !r.k[TL_REFUSED] && !r.b.bright);   // on, and still dark
    CHECK(r.b.chip[0].r[0] == 1 && r.b.chip[1].r[0x4b] == 1 && r.b.reg[TL_W_SDB1][0] == 0x201 && r.b.reg[TL_W_SDB1][4] == 2);
    const size_t before = r.b.wire.size();
    tl_tick(&r.s, 0, 0); CHECK(r.b.wire.size() == before);                     // nothing changed, nothing sent
    tl_tick(&r.s, 0x32ff8001, 0);
    for (unsigned i = 0; i < 2; ++i) for (unsigned c = 0; c < 12; ++c)
        CHECK(r.b.chip[i].pwm[c] == (c % 3 == 0 ? 127 : c % 3 == 1 ? 64 : 0) && r.b.chip[i].ctl[c] == 3);
    CHECK(lit(r.b, 0) && lit(r.b, 1));
    tl_tick(&r.s, 0x32ff8001, 1); CHECK(!lit(r.b, 0) && !lit(r.b, 1));         // panels dark
    tl_tick(&r.s, 0x32ff8001, 0); CHECK(lit(r.b, 0));
    tl_tick(&r.s, 0, 0); CHECK(!lit(r.b, 0) && !lit(r.b, 1) && !r.k[TL_REFUSED]);
}
static void stops() {
    struct Case {const char *name; int want; void (*edit)(Board &);};
    static const Case cases[] = {
        {"rail off", -11, [](Board &b) {b.reg[TL_W_T99][4] = 0;}},
        {"SDB already high", -12, [](Board &b) {b.reg[TL_W_SDB0][0] = 0x201; b.reg[TL_W_SDB0][4] = 3;}},
        {"pad is an output", -13, [](Board &b) {b.reg[TL_W_SDA0][0] = 0x201;}},
        {"pad has function 2", -13, [](Board &b) {b.reg[TL_W_SCL0][0] = 0x9;}},
        {"clock source GPLL0", -21, [](Board &b) {b.reg[TL_W_S0][0x14] = 0x105;}},
        {"clock level not XO", -21, [](Board &b) {b.reg[TL_W_S0][0x24] = 3; b.reg[TL_W_S0][0x30] = 0x601;}},
        {"vote lost", -22, [](Board &b) {b.vote_bad = true;}},
        {"clock stays off", -23, [](Board &b) {b.clock_dead = true;}},
        {"core clock off", -23, [](Board &b) {b.reg[TL_W_HALT][0x284] = 0x80004000;}},
        {"UART firmware", -31, [](Board &b) {b.reg[TL_W_SE0][GENI_FW_REVISION] = 0x204;}},
        {"engine busy", -32, [](Board &b) {b.reg[TL_W_SE0][GENI_STATUS] = 1;}},
        {"clock level differs", -33, [](Board &b) {b.reg[TL_W_S0][0x24] = 3;}},
        {"SDA held low", -42, [](Board &b) {b.reg[TL_W_SDA0][4] = 0;}},
        {"no chip", -43, [](Board &b) {b.nack = 0;}},
        {"bus silent", -43, [](Board &b) {b.silent = 0;}},
    };
    for (const Case &c : cases) {
        Run r; setup(r, 3); c.edit(r.b); tl_start(&r.s);
        tl_tick(&r.s, 0x64ffffff, 0);
        const bool ok = state(r, 0) == c.want && !r.b.hangs && !r.b.chip[0].writes;
        if (!ok) printf("  %s: state %d hangs %u writes %u\n", c.name, state(r, 0), r.b.hangs, r.b.chip[0].writes);
        CHECK(state(r, 0) == c.want && !r.b.hangs && !r.b.chip[0].writes);
        if (strcmp(c.name, "SDB already high")) CHECK(!(r.b.reg[TL_W_SDB0][4] & 2));
        const bool both = c.want == -11 || c.want == -22 || !strcmp(c.name, "clock stays off");
        CHECK(both || (state(r, 1) == 3 && lit(r.b, 1)));                      // the other stick is not affected
    }
    // running, then the chip goes away: three tries, then SDB low for good
    Run r; setup(r, 3); tl_start(&r.s); tl_tick(&r.s, 0x64ffffff, 0); CHECK(lit(r.b, 0));
    r.b.nack = 0;
    for (unsigned n = 0; n < 3; ++n) tl_tick(&r.s, 0x640000ff, 0);
    CHECK(state(r, 0) == -61 && !(r.b.reg[TL_W_SDB0][4] & 2) && !lit(r.b, 0) && lit(r.b, 1));
    r.b.nack = -1; tl_tick(&r.s, 0x64ffffff, 0); CHECK(!lit(r.b, 0));
}
// The guard against a list written out here, over every window, register and a set of values.
static void guard() {
    const uint32_t values[] = {0, 1, 2, 3, 0x7f, 0x71, 0x201, 0x2007, 0x203, 0xb, 0x7f8fe, 0xffefe, 0x00a0301a, 0x08007800, 0x08007804, 0x10007800, 0x08007000, 0xffffffff};
    unsigned long admitted = 0;
    for (unsigned level = 0; level <= 4; ++level) for (unsigned st = 0; st < 8; ++st) {
        Run r; setup(r, level);
        r.s.clocked[0] = st & 1; r.s.ready[0] = (st & 3) == 3; r.s.answered[0] = (st & 7) == 7;
        for (unsigned w = 0; w < TL_NWIN; ++w) for (uint32_t off = 0; off < 0x1000; off += 4) for (uint32_t v : values) {
            const bool ok = tl_store_ok(&r.s, w, off, v, 0);
            admitted += ok;
            if (!ok) continue;
            CHECK(level == 2 || level == 3);
            CHECK(w < TL_W_RW && w != TL_W_SE1 && w != TL_W_SDA1 && w != TL_W_SCL1 && w != TL_W_SDB1);   // side 1 has no clock here
            if (w == TL_W_SDA0 || w == TL_W_SCL0) CHECK((st & 3) == 3 && off == 0 && v == 0x2007);
            if (w == TL_W_SDB0) CHECK(level == 3 && st == 7 && ((off == 4 && (v == 0 || v == 2)) || (off == 0 && v == 0x201)));
            if (w == TL_W_SE0) {
                CHECK(st & 1);
                CHECK(off != GENI_RX_LEN && off != 0x7c && off < 0x1000);
                if (off == GENI_M_CMD0) CHECK(v == 0x08007800);
                if (off == GENI_DMA_MODE) CHECK(v == 0 && (st & 3) != 3);
            }
        }
    }
    CHECK(admitted > 100);
    for (uint32_t v = 0; v < 0x20000; ++v) {
        const unsigned reg = v & 0xff, x = v >> 8;
        CHECK(tl_wire_ok(2, v) == (v == 0) && !tl_wire_ok(1, v));
        const bool want = x < 256 && ((reg >= 0x0d && reg <= 0x18) || (reg >= 0x32 && reg <= 0x3d && x == 3) || (reg == 0 && x < 2) || (reg == 0x4b && x == 1) ||
                                      ((reg == 0x25 || reg == 0x4a || reg == 0x4f) && x == 0));
        CHECK(tl_wire_ok(3, v) == want);
    }
    CHECK(tl_value_ok(0) && tl_value_ok(0x64ffffff) && !tl_value_ok(0x65000000) && !tl_value_ok(-1));
    CHECK(tl_pwm(0x64ff8001, 0) == 255 && tl_pwm(0x64ff8001, 4) == 128 && tl_pwm(0x64ff8001, 11) == 1 && tl_pwm(0x00ffffff, 0) == 0);
}
static void windows() {
    const uint64_t want[TL_NWIN] = {0xf100000 + 28 * 4096, 0xf100000 + 29 * 4096, 0xf100000 + 55 * 4096, 0xf100000 + 2 * 4096, 0xf100000 + 3 * 4096,
                                    0xf100000 + 56 * 4096, 0xa80000, 0x890000, 0xf100000 + 99 * 4096, 0x152000, 0x118000, 0x11e000, 0x123000};
    CHECK(!memcmp(want, tl_win_phys, sizeof want));
}
static void rows() {
    char b[400]; const unsigned U = ~0u; const int I = (int)0x80000000u;
    const int n[4] = {snprintf(b, sizeof b, TL_S_FMT, U, U, U, U, U, U, U, U), snprintf(b, sizeof b, TL_C_FMT, 'L', I, U, U, U, U, U, U, U, U, U, U, U, U),
                      snprintf(b, sizeof b, TL_P_FMT, 'L', U, U, U, U, U, U, U, U, U, U, U, U), snprintf(b, sizeof b, TL_X_FMT, 'L', U, U, U, U, U, U)};
    for (int x : n) CHECK(x > 0 && x < 239);
    printf("rows: %d %d %d %d of 239\n", n[0], n[1], n[2], n[3]);
}
int main() {
    windows(); levels(); stops(); guard(); rows();
    printf("thor_led_host: %lu checks, %lu failures\n", checks, failures);
    return failures != 0;
}
