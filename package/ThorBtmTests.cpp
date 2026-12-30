// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorBtm.h (ThorBtm.cpp, thor-btm=1/2/3):
//   values  pin/CTL/IO values against the Armada readback (LNX) and the DT; vote bits 7/8/13 = 0x2180; 100 kHz SCL/M_CLK from GENI's
//           19.2 MHz table; window pages; SE3 is not SE4 (top touch) or SE7 (gamepad); no reserved pin (32..39);
//   seq     thor_btm_seq_take against an independent model of the write list: order, once each, per mode, the vote read-modify-write;
//   se      thor_btm_se_ok over every SE3 word offset x candidate values x live x mode x phase against an independent model;
//   geni    GeniI2c.c driven through thor_btm_store_ok against an engine model: prepare + single-register reads of every allowed
//           register store nothing the guard refuses, and the wire carries only the 0x38 address and the register byte as writes;
//           a frame register in mode 2, a write transfer, a two-byte write are refused;
//   decode  thor_btm_apply against a copy of edt_ft5x06_ts_isr + input_mt slot state (random and edge frames, GENERIC and EV_FT);
//           thor_btm_version against the identify switch;
//   bus     thor_btm_read_reg: 3 tries, a 2 ms sleep only after a timeout (no-regmap-bulk-read edt_bulk_read);
//   rows    each row text used once in BootLog.c, tag in log_tags, worst cases under 240; layout fits.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorBtmTests.cpp -o thorbtm-tests && ./thorbtm-tests
#define THOR_BTM_HID_DESCRIPTOR 1
#include "ThorBtm.h"
#include "GeniI2c.c"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <initializer_list>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)
static uint32_t rng = 2026121u;
static uint32_t rnd() {rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng;}

// ---- values ----
static void test_values() {
    // LNX ctl/io: 14:2c3/3 15:c3/1 22:7/1 23:7/1 102:201/3 144:201/3.
    CHECK(THOR_BTM_CTL_RAIL == 0x201u && THOR_BTM_CTL_INT == 0xc3u && THOR_BTM_CTL_RST == 0x2c3u && THOR_BTM_CTL_I2C == 0x7u);
    // Decoded: 0x201 = OE, func 0, 2 mA (drive 0), pull-down; 0x2c3 / 0xc3 = func 0, 8 mA (drive 3), pull-up (DT ts-s-*-default).
    CHECK(((THOR_BTM_CTL_RAIL >> 9) & 1u) == 1 && ((THOR_BTM_CTL_RAIL >> 2) & 0xfu) == 0 && (THOR_BTM_CTL_RAIL & 3u) == 1);
    CHECK(((THOR_BTM_CTL_RST >> 9) & 1u) == 1 && ((THOR_BTM_CTL_RST >> 6) & 7u) == 3 && (THOR_BTM_CTL_RST & 3u) == 3 && ((THOR_BTM_CTL_RST >> 2) & 0xfu) == 0);
    CHECK(((THOR_BTM_CTL_INT >> 9) & 1u) == 0 && ((THOR_BTM_CTL_INT >> 6) & 7u) == 3 && (THOR_BTM_CTL_INT & 3u) == 3);
    CHECK(((THOR_BTM_CTL_I2C >> 2) & 0xfu) == 1 && (THOR_BTM_CTL_I2C & 3u) == 3 && ((THOR_BTM_CTL_I2C >> 6) & 7u) == 0 && !((THOR_BTM_CTL_I2C >> 9) & 1u));
    CHECK(THOR_BTM_VOTE_BITS == ((1u << 7) | (1u << 8) | (1u << 13)) && THOR_BTM_VOTE_OFF == 0x008u);
    // GENI 19.2 MHz table, 100 kHz: {7, 10, 12, 26}: M_CLK_CFG div << 4 | SER_CLK_EN; SCL t_high << 20 | t_low << 10 | t_cycle.
    CHECK(THOR_BTM_CLK_CFG == 0x71u && THOR_BTM_SCL == 0x00a0301au);
    CHECK(19200000u / (THOR_BTM_I2C_DIV * 26u) >= 100000u && 19200000u / (THOR_BTM_I2C_DIV * 26u) < 106000u);
    const uint64_t want[THOR_BTM_NWIN] = {0x0f166000, 0x0f190000, 0x0f10e000, 0x0f10f000, 0x0f116000, 0x0f117000, 0x152000, 0x98c000, 0x117000, 0x123000};
    for (unsigned w = 0; w < THOR_BTM_NWIN; ++w) CHECK(thor_btm_win_phys[w] == want[w]);
    for (unsigned i = 0; i < THOR_BTM_NPINS; ++i) {
        CHECK(thor_btm_win_phys[i] == THOR_BTM_TLMM_BASE + 0x1000ull * thor_btm_pin[i]);
        CHECK(!(thor_btm_pin[i] >= 32u && thor_btm_pin[i] <= 39u));
        CHECK(thor_btm_pin[i] != 24u && thor_btm_pin[i] != 25u && thor_btm_pin[i] != 44u && thor_btm_pin[i] != 45u);   // top touch
        CHECK(thor_btm_pin[i] != 12u && thor_btm_pin[i] != 99u && thor_btm_pin[i] != 74u && thor_btm_pin[i] != 75u);   // gamepad
        CHECK(thor_btm_pin[i] != 70u && thor_btm_pin[i] != 133u && thor_btm_pin[i] != 143u && thor_btm_pin[i] != 86u); // bottom panel
    }
    CHECK(THOR_BTM_SE3_BASE != THOR_BTM_SE4_BASE && THOR_BTM_SE3_BASE != THOR_BTM_SE7_BASE);
    for (unsigned w = 0; w < THOR_BTM_NWIN; ++w) {
        CHECK(thor_btm_win_phys[w] != THOR_BTM_SE4_BASE && thor_btm_win_phys[w] != THOR_BTM_SE7_BASE);
        CHECK(!(thor_btm_win_phys[w] >= 0x0c400000ull && thor_btm_win_phys[w] < 0x0c900000ull));        // SPMI arbiter
        CHECK(!(thor_btm_win_phys[w] >= 0x0ae00000ull && thor_btm_win_phys[w] < 0x0b000000ull));        // MDSS / DSI
    }
    CHECK(thor_btm_win_rw(THOR_BTM_W_SE3) && thor_btm_win_rw(THOR_BTM_W_VOTE) && !thor_btm_win_rw(THOR_BTM_W_S3) && !thor_btm_win_rw(THOR_BTM_W_HALT));
    CHECK(THOR_BTM_FRAME_BYTES == 33u && THOR_BTM_FRAME_LAST == 0x20u);
    CHECK(thor_btm_rcg_xo(0x100000u) && thor_btm_rcg_xo(0x0u) && thor_btm_rcg_xo(0x1u) && !thor_btm_rcg_xo(0x101u) && !thor_btm_rcg_xo(0x103u) && !thor_btm_rcg_xo(0x2u));
}

// ---- seq: independent model (the write list of the report) ----
struct MStep {unsigned w, mode; uint32_t off, value; bool rmw;};
static const MStep kModel[] = {
    {0, 1, 4, 2, false}, {0, 1, 0, 0x201, false}, {1, 1, 4, 2, false}, {1, 1, 0, 0x201, false}, {3, 1, 0, 0xc3, false},
    {2, 1, 4, 0, false}, {2, 1, 0, 0x2c3, false}, {2, 1, 4, 2, false}, {6, 2, 8, 0x2180, true}, {4, 2, 0, 7, false}, {5, 2, 0, 7, false}};
static void test_seq() {
    CHECK(sizeof kModel / sizeof kModel[0] == THOR_BTM_NSEQ);
    for (unsigned mode = 0; mode <= 4; ++mode) {
        // The list in order: accepted while the mode allows the entry; then nothing more.
        unsigned next = 0;
        for (unsigned i = 0; i < THOR_BTM_NSEQ; ++i) {
            const MStep &s = kModel[i];
            const uint32_t live = 0x443c0200u;
            const uint32_t v = s.rmw ? (live | s.value) : s.value;
            const bool want = mode >= 1 && mode <= 3 && mode >= s.mode;
            CHECK(thor_btm_seq_take(&next, s.w, s.off, v, live, mode) == (int)want);
            if (!want) break;
            CHECK(next == i + 1);
        }
        unsigned n2 = THOR_BTM_NSEQ;
        for (unsigned w = 0; w < THOR_BTM_NWIN; ++w) for (uint32_t off = 0; off < 0x1000; off += 4) CHECK(!thor_btm_seq_take(&n2, w, off, 0x201, 0, 3));
    }
    // Each entry checked at its own position for each mode (an entry after a refused one must not be admitted by a lower mode either).
    for (unsigned pos = 0; pos < THOR_BTM_NSEQ; ++pos) for (unsigned mode = 0; mode <= 4; ++mode) {
        unsigned next = pos;
        const MStep &s = kModel[pos];
        const uint32_t v = s.rmw ? (0x10u | s.value) : s.value;
        CHECK(thor_btm_seq_take(&next, s.w, s.off, v, 0x10u, mode) == (int)(mode >= s.mode && mode <= 3));
    }
    // Every store out of order, or any other value/offset/window, is refused at every position.
    std::vector<uint32_t> values = {0, 1, 2, 3, 7, 0xb, 0xc3, 0x201, 0x2c3, 0x203, 0x2180, 0x443c0200u | 0x2180u, 0x443c0200u, 0xffffffffu};
    for (unsigned pos = 0; pos < THOR_BTM_NSEQ; ++pos)
        for (unsigned w = 0; w <= THOR_BTM_NWIN; ++w) for (uint32_t off = 0; off < 0x1000; off += 4) for (uint32_t v : values) {
            unsigned next = pos;
            const MStep &s = kModel[pos];
            const uint32_t live = 0x443c0200u;
            const bool want = w == s.w && off == s.off && v == (s.rmw ? (live | s.value) : s.value) && 3 >= s.mode;
            CHECK(thor_btm_seq_take(&next, w, off, v, live, 3) == (int)want);
            CHECK(next == pos + (want ? 1u : 0u));
        }
    // The vote: only the live word plus the three bits (a dropped bit someone else set, or SE6/SE4 bits, refused).
    unsigned n = THOR_BTM_SEQ_VOTE;
    CHECK(!thor_btm_seq_take(&n, THOR_BTM_W_VOTE, 8, 0x2180, 0x443c0200u, 2));
    CHECK(!thor_btm_seq_take(&n, THOR_BTM_W_VOTE, 8, 0x443c0200u | 0x2180u | (1u << 16), 0x443c0200u, 2));
    CHECK(!thor_btm_seq_take(&n, THOR_BTM_W_VOTE, 0x10, 0x443c0200u | 0x2180u, 0x443c0200u, 2));
    CHECK(thor_btm_seq_take(&n, THOR_BTM_W_VOTE, 8, 0x443c0200u | 0x2180u, 0x443c0200u, 2));
    // Full guard: SE3 is refused until the vote is in; read-only windows never.
    unsigned g = 0;
    CHECK(!thor_btm_store_ok(&g, THOR_BTM_W_SE3, GENI_TX_LEN, 1, 0, 2, 0));
    g = THOR_BTM_SEQ_VOTE;
    CHECK(!thor_btm_store_ok(&g, THOR_BTM_W_SE3, GENI_TX_LEN, 1, 0, 2, 0));
    g = THOR_BTM_SEQ_VOTE + 1;
    CHECK(thor_btm_store_ok(&g, THOR_BTM_W_SE3, GENI_TX_LEN, 1, 0, 2, 0));
    CHECK(!thor_btm_store_ok(&g, THOR_BTM_W_SE3, GENI_TX_LEN, 1, 0, 1, 0));   // mode 1 never touches SE3
    for (uint32_t off = 0; off < 0x1000; off += 4) for (uint32_t v : values) {
        unsigned x = THOR_BTM_NSEQ;
        CHECK(!thor_btm_store_ok(&x, THOR_BTM_W_S3, off, v, 0, 3, 0) && !thor_btm_store_ok(&x, THOR_BTM_W_HALT, off, v, 0, 3, 0));
        CHECK(!thor_btm_store_ok(&x, THOR_BTM_NWIN, off, v, 0, 3, 0));
    }
}

// ---- se: independent model ----
static int model_reg(unsigned r, unsigned mode) {return mode >= 2 && mode <= 3 && ((r >= 0x80 && r <= 0xbf) || (mode == 3 && r <= 0x20));}
static int model_se(uint32_t off, uint32_t v, uint32_t live, unsigned mode, unsigned phase) {
    if (mode < 2 || mode > 3 || phase > 1) return 0;
    if (off == 0x26c || off == 0x270) return v == 1;
    if (off == 0x600) return v == ((1u << 27) | (0x38u << 9) | 4u) || v == ((2u << 27) | (0x38u << 9));
    if (off == 0x604) return v == 2 || v == 4;
    if (off == 0x618) return 1;
    if (off == 0x700) return v < 256 && model_reg(v, mode);
    if (off == 0x80c) return v == 0 || v == 1;
    if (phase) return 0;
    switch (off) {
    case 0x028: return v == (live | 0x7f);
    case 0xe30: return v == (live | 0xf);
    case 0x024: return v == 0x7f;
    case 0x020: return v == 1;
    case 0xe18: return v == 0;
    case 0x048: return v == 0x71;
    case 0x278: return v == 0x00a0301a;
    case 0x258: case 0x254: return v == 0;
    case 0x260: case 0x284: return v == 0x7f8fe;
    case 0x264: case 0x288: return v == 0xffefe;
    case 0x614: return v == (1u | 2u | 4u | 8u | (0x3fu << 9) | 16u | 32u | (1u << 30));
    case 0xe1c: return (v & ~4u) == (live & ~4u);
    default: return 0;
    }
}
static void test_se() {
    std::vector<uint32_t> values = {0, 1, 2, 3, 4, 7, 0xf, 0x1f, 0x20, 0x21, 0x38, 0x7f, 0x80, 0x9f, 0xa3, 0xa6, 0xbf, 0xc0, 0xff, 0x100, 0x71,
                                    0x11, 0x00a0301a, 0x0050b416, 0x7f8fe, 0xffefe, 0x8000000u | (0x38u << 9) | 4u, 0x10000000u | (0x38u << 9),
                                    0x8000000u | (0x38u << 9), 0x10000000u | (0x39u << 9), GENI_M_IRQ_WANTED, 0xffffffffu, 0x80, 0x7e};
    for (unsigned r = 0; r < 30; ++r) values.push_back(rnd());
    unsigned cases = 0, admitted = 0;
    for (unsigned mode = 0; mode <= 4; ++mode) for (unsigned phase = 0; phase <= 2; ++phase)
        for (uint32_t off = 0; off < 0x1000; off += 4) for (uint32_t v : values) for (uint32_t live : {0u, 0x7fu, 0x3u, 0x4u, 0xcu, 0x80000000u}) {
            const int want = model_se(off, v, live, mode, phase), got = thor_btm_se_ok(off, v, live, mode, phase);
            ++cases; admitted += (unsigned)got;
            if (want != got) {printf("  se off=%x v=%x live=%x mode=%u phase=%u want %d got %d\n", off, v, live, mode, phase, want, got); CHECK(want == got); return;}
        }
    // No write to the controller: TX_FIFO admits only register bytes the mode reads (a would-be data byte after a register is the
    // same value space, so the wire check in test_geni carries the proof that only 1-byte writes happen).
    for (unsigned r = 0; r < 256; ++r) CHECK(thor_btm_se_ok(GENI_TX_FIFO, r, 0, 3, 1) == model_reg(r, 3));
    CHECK(!thor_btm_se_ok(GENI_TX_LEN, 2, 0, 3, 1) && !thor_btm_se_ok(GENI_TX_LEN, 2, 0, 3, 0));          // a {reg, value} write
    CHECK(!thor_btm_se_ok(GENI_M_CMD0, (1u << 27) | (0x38u << 9), 0, 3, 1));                            // write without the stop stretch
    CHECK(!thor_btm_se_ok(THOR_BTM_SE_CLK_SEL, 0, 0, 3, 0) && !thor_btm_se_ok(GENI_CLK_CFG, THOR_BTM_CLK_CFG, 0, 3, 1));
    CHECK(!thor_btm_se_ok(GENI_DMA_MODE, 1, 0, 3, 0));
    printf("se: %u cases match the model, %u admitted\n", cases, admitted);
}

// ---- geni: GeniI2c.c through the guard, against an engine with an FT5452 register file ----
struct Eng {
    uint32_t reg[0x400];
    uint32_t status;
    int op;                 // 0 none, 1 write pending data, 2 read
    uint32_t txlen, rxlen, pointer;
    uint8_t ft[256];
    uint32_t rxq[8]; unsigned rxn;
    unsigned refused, stores, wire_writes, wire_bytes, bad_addr, wide;
    unsigned mode, phase, next;
    uint32_t last_ref_off;
};
static Eng E;
static uint32_t er(void *, uint32_t r) {
    if (r == GENI_M_IRQ_STATUS) return E.status;
    if (r == GENI_RX_FIFO_STATUS) return E.rxn;
    if (r == GENI_RX_FIFO) {uint32_t v = E.rxn ? E.rxq[0] : 0; if (E.rxn) {memmove(E.rxq, E.rxq + 1, sizeof E.rxq - 4); --E.rxn;} return v;}
    if (r == GENI_TX_FIFO_STATUS) return 0;
    return E.reg[(r & 0xffcu) / 4];
}
static void ew(void *, uint32_t r, uint32_t v) {
    const uint32_t live = E.reg[(r & 0xffcu) / 4];
    unsigned next = E.next;
    if (!thor_btm_store_ok(&next, THOR_BTM_W_SE3, r, v, live, E.mode, E.phase)) {++E.refused; E.last_ref_off = r; return;}
    ++E.stores;
    if (r == GENI_M_IRQ_CLEAR) {E.status &= ~v; return;}
    E.reg[(r & 0xffcu) / 4] = v;
    if (r == GENI_M_CMD0) {
        const unsigned op = v >> 27, addr = (v >> 9) & 0x7fu;
        if (addr != 0x38u) ++E.bad_addr;
        if (op == GENI_OP_WRITE) {E.op = 1; E.txlen = E.reg[GENI_TX_LEN / 4]; E.status |= GENI_M_TX_WATERMARK; ++E.wire_writes;}
        else if (op == GENI_OP_READ) {
            E.rxlen = E.reg[GENI_RX_LEN / 4];
            for (uint32_t i = 0; i < E.rxlen && E.rxn < 8; ++i) E.rxq[E.rxn++] = E.ft[(E.pointer + i) & 0xff];
            E.status |= GENI_M_CMD_DONE;
        }
    } else if (r == GENI_TX_FIFO && E.op == 1) {
        if (E.txlen != 1) ++E.wide;
        for (uint32_t i = 0; i < E.txlen && i < 4; ++i) {if (i == 0) E.pointer = v & 0xffu; ++E.wire_bytes;}
        E.op = 0; E.status = (E.status & ~GENI_M_TX_WATERMARK) | GENI_M_CMD_DONE;
    }
}
static int geniRead(GeniI2c *g, uint8_t reg, uint8_t *out) {
    if (geni_i2c_start_read(g, reg)) return -1;
    for (unsigned i = 0; i < 50; ++i) {const int r = geni_i2c_poll(g); if (r == GeniDone) {*out = g->data; return 1;} if (r != GeniPending) return 0;}
    return 0;
}
static void test_geni() {
    for (unsigned mode = 2; mode <= 3; ++mode) {
        memset(&E, 0, sizeof E);
        for (unsigned i = 0; i < 256; ++i) E.ft[i] = (uint8_t)(i * 7 + 3);
        E.mode = mode; E.phase = 0; E.next = THOR_BTM_NSEQ;
        E.reg[GENI_FW_REVISION / 4] = 0x303; E.reg[GENI_HW_PARAM_0 / 4] = 0x10 << 16; E.reg[GENI_HW_PARAM_1 / 4] = 0x10 << 16;
        // The setup ThorBtm.cpp engine() makes, then prepare, then the SE_IRQ_EN restore.
        ew(nullptr, THOR_BTM_SE_CGC, E.reg[THOR_BTM_SE_CGC / 4] | 0x7f); ew(nullptr, THOR_BTM_SE_DMA_GENERAL, E.reg[THOR_BTM_SE_DMA_GENERAL / 4] | 0xf);
        ew(nullptr, THOR_BTM_SE_OUTPUT_CTRL, 0x7f); ew(nullptr, THOR_BTM_SE_FORCE_DEFAULT, 1); ew(nullptr, THOR_BTM_SE_GSI_EVENT, 0);
        ew(nullptr, GENI_CLK_CFG, THOR_BTM_CLK_CFG); ew(nullptr, GENI_SCL_COUNTERS, THOR_BTM_SCL);
        GeniI2c g;
        const GeniIo io = {er, ew, nullptr};
        uint32_t cfg = 0;
        CHECK(geni_i2c_prepare(&g, &io, THOR_BTM_FT_ADDR, &cfg) == 0);
        CHECK(cfg == (3u << 24 | THOR_BTM_CLK_CFG));
        ew(nullptr, GENI_SE_IRQ_EN, E.reg[GENI_SE_IRQ_EN / 4] & ~GENI_SE_M_IRQ_EN);
        CHECK(E.refused == 0);
        if (E.refused) printf("  setup refused at %x\n", E.last_ref_off);
        uint8_t v = 0;
        for (unsigned i = 0; i < THOR_BTM_NID; ++i) {CHECK(geniRead(&g, thor_btm_id_regs[i], &v) == 1 && v == E.ft[thor_btm_id_regs[i]]);}
        E.phase = 1;
        for (unsigned r = 0x80; r <= 0xbf; ++r) CHECK(geniRead(&g, (uint8_t)r, &v) == 1 && v == E.ft[r]);
        const unsigned before = E.refused;
        for (unsigned r = 0; r <= 0x20; ++r) {
            const int ok = geniRead(&g, (uint8_t)r, &v);
            if (mode == 3) CHECK(ok == 1 && v == E.ft[r]);
            else {CHECK(ok != 1); g.phase = GeniIdle; E.op = 0; E.status = 0;}   // the register byte is refused: the read never completes
        }
        CHECK(mode == 3 ? E.refused == 0 : E.refused > before);
        // Every write on the wire was one byte (the register address), every command addressed 0x38. In mode 2 a frame register's
        // byte is refused after its write command started (GENI takes the command before the data): that command carries no byte and
        // times out (ThorBtm.cpp never starts one: readOnce checks thor_btm_reg_ok first).
        CHECK(E.bad_addr == 0 && E.wide == 0 && E.wire_bytes <= E.wire_writes);
        CHECK(mode == 3 ? E.wire_bytes == E.wire_writes : E.wire_writes - E.wire_bytes == 33u);
        // A {reg, value} write and a multi-byte write are refused (TX_LEN 2).
        const unsigned r0 = E.refused;
        g.phase = GeniIdle; E.status = 0;
        CHECK(geni_i2c_start_write(&g, 0xa5, 0x03) == 0);
        CHECK(E.refused > r0);
        g.phase = GeniIdle; E.status = 0;
        // Setup stores after phase 1 are refused.
        const unsigned r1 = E.refused;
        ew(nullptr, GENI_CLK_CFG, THOR_BTM_CLK_CFG); ew(nullptr, GENI_M_IRQ_EN, GENI_M_IRQ_WANTED);
        CHECK(E.refused == r1 + 2);
        printf("geni mode %u: %u stores, %u refused (expected %s), %u wire writes of 1 byte\n", mode, E.stores, E.refused, mode == 3 ? "only the 2 probes + write" : "frame regs + probes", E.wire_writes);
    }
}

// ---- decode: copy of edt_ft5x06_ts_isr (EDT:315-341) with input_mt slot semantics ----
// One rule on top of the Linux model: an active slot that two frames in a row do not name is lifted (its UP record was missed).
struct RefSlots {bool active[5]; int x[5], y[5]; int unnamed[5];};
static void ref_isr(RefSlots *s, const uint8_t *rdbuf, bool ev_ft) {
    const int max_support_points = 5, point_len = 6, tdata_offset = 3;
    bool named[5] = {};
    for (int i = 0; i < max_support_points; i++) {
        const uint8_t *buf = &rdbuf[i * point_len + tdata_offset];
        int type = buf[0] >> 6;
        if (type == 0x03) continue;
        int x = ((buf[0] << 8) | buf[1]) & 0x0fff;
        int y = ((buf[2] << 8) | buf[3]) & 0x0fff;
        if (ev_ft) {int t = x; x = y; y = t;}
        int id = (buf[2] >> 4) & 0x0f;
        if (id >= max_support_points) continue;
        named[id] = true;
        s->active[id] = type != 0x01;
        if (type != 0x01) {s->x[id] = x; s->y[id] = y;}
    }
    for (int id = 0; id < 5; id++) {
        s->unnamed[id] = s->active[id] && !named[id] ? s->unnamed[id] + 1 : 0;
        if (s->unnamed[id] == 2) {s->active[id] = false; s->unnamed[id] = 0;}
    }
}
static void check_frame(const uint8_t *f, unsigned ver, RefSlots &ref, thor_btm_slots &got) {
    const uint8_t before = got.active;
    RefSlots refBefore = ref;
    ref_isr(&ref, f, ver == THOR_BTM_VER_EV_FT);
    unsigned ups = 0, nseen = 0;
    thor_btm_rec seen[5];
    const unsigned downs = thor_btm_apply(&got, f, ver, &ups, seen, &nseen);
    unsigned want_downs = 0, want_ups = 0, want_seen = 0;
    for (unsigned id = 0; id < 5; ++id) {
        CHECK(((got.active >> id) & 1u) == (ref.active[id] ? 1u : 0u));
        if (ref.active[id]) {CHECK(got.x[id] == ref.x[id] && got.y[id] == ref.y[id]);}
        if (ref.active[id] && !refBefore.active[id]) want_downs |= 1u << id;
        if (!ref.active[id] && refBefore.active[id]) want_ups |= 1u << id;
    }
    for (unsigned i = 0; i < 5; ++i) {
        const uint8_t *b = f + 3 + 6 * i;
        if ((b[0] >> 6) != 3 && (b[0] >> 6) != 1 && ((b[2] >> 4) & 0xf) < 5) ++want_seen;
    }
    CHECK(downs == want_downs && ups == want_ups && nseen == want_seen);
    (void)before;
}
static void test_decode() {
    for (unsigned ver : {THOR_BTM_VER_GENERIC, THOR_BTM_VER_M09, THOR_BTM_VER_EV_FT}) {
        RefSlots ref = {};
        thor_btm_slots got = {};
        uint8_t f[33];
        for (unsigned n = 0; n < 200000; ++n) {
            for (unsigned i = 0; i < 33; ++i) f[i] = (uint8_t)rnd();
            // Bias: ids mostly valid, types mostly down/on/up.
            for (unsigned i = 0; i < 5; ++i) if (rnd() % 4) f[3 + 6 * i + 2] = (uint8_t)((f[3 + 6 * i + 2] & 0x0f) | ((rnd() % 6) << 4));
            check_frame(f, ver, ref, got);
        }
        // A frame of all 0xff, every record reserved: one changes nothing, two in a row lift what was down.
        memset(f, 0xff, sizeof f);
        got = thor_btm_slots{}; ref = RefSlots{};
        uint8_t held[33];
        memset(held, 0xff, sizeof held);
        for (unsigned i = 0; i < 3; ++i) {held[3 + 6 * i] = 0x80; held[5 + 6 * i] = (uint8_t)(i << 4);}
        check_frame(held, ver, ref, got);
        CHECK(got.active == 7u);
        check_frame(f, ver, ref, got);
        CHECK(got.active == 7u);
        check_frame(held, ver, ref, got);   // named again: the count starts over
        check_frame(f, ver, ref, got);
        CHECK(got.active == 7u);
        check_frame(f, ver, ref, got);
        CHECK(got.active == 0u);
    }
    // A concrete touch: id 2 down at x 0x123, y 0x456 (GENERIC), then up.
    thor_btm_slots s = {};
    uint8_t f[33];
    memset(f, 0xff, sizeof f);
    f[3] = 0x00 | 0x01; f[4] = 0x23; f[5] = 0x24; f[6] = 0x56;
    unsigned ups = 0;
    CHECK(thor_btm_apply(&s, f, THOR_BTM_VER_GENERIC, &ups, nullptr, nullptr) == 4u && s.x[2] == 0x123 && s.y[2] == 0x456 && ups == 0);
    f[3] = 0x40 | 0x01;
    CHECK(thor_btm_apply(&s, f, THOR_BTM_VER_GENERIC, &ups, nullptr, nullptr) == 0u && ups == 4u && s.active == 0);
    // EV_FT swaps.
    f[3] = 0x80 | 0x01;
    CHECK(thor_btm_apply(&s, f, THOR_BTM_VER_EV_FT, &ups, nullptr, nullptr) == 4u && s.x[2] == 0x456 && s.y[2] == 0x123);
    // Record 4 (bytes 27..32) is decoded; a sixth would be past tdata_len.
    s = thor_btm_slots{};
    memset(f, 0xff, sizeof f);
    f[27] = 0x80; f[28] = 0x10; f[29] = 0x40; f[30] = 0x20;
    CHECK(thor_btm_apply(&s, f, THOR_BTM_VER_GENERIC, &ups, nullptr, nullptr) == 0x10u && s.x[4] == 0x10 && s.y[4] == 0x20);
    // Version switch (EDT:917-944).
    for (unsigned a8 = 0; a8 < 256; ++a8) {
        unsigned want = THOR_BTM_VER_GENERIC;
        if (a8 == 0x11 || a8 == 0x35 || a8 == 0x43 || a8 == 0x50 || a8 == 0x57 || a8 == 0x70 || a8 == 0xa1) want = THOR_BTM_VER_M09;
        if (a8 == 0x59) want = THOR_BTM_VER_EV_FT;
        CHECK(thor_btm_version((uint8_t)a8) == want);
    }
    CHECK(thor_btm_version(0x8d) == THOR_BTM_VER_GENERIC);   // top FT5426's A8
}

// ---- bus ----
struct BusCtx {std::vector<int> script; unsigned at, slept_ms, sleeps;};
static int bxfer(void *c, unsigned *err) {
    BusCtx *b = (BusCtx *)c;
    const int s = b->at < b->script.size() ? b->script[b->at] : 0;
    ++b->at;
    if (s == 0) {*err = 0; return GeniDone;}
    *err = (unsigned)s;
    return GeniFailed;
}
static void bsleep(void *c, unsigned ms) {BusCtx *b = (BusCtx *)c; b->slept_ms += ms; ++b->sleeps;}
static void test_bus() {
    {BusCtx c = {{0}, 0, 0, 0}; thor_btm_bus b = {}; CHECK(thor_btm_read_reg(&b, bxfer, bsleep, &c) == 1 && b.reads == 1 && b.errors == 0 && c.sleeps == 0);}
    {BusCtx c = {{GeniErrBus, GeniErrBus, 0}, 0, 0, 0}; thor_btm_bus b = {}; CHECK(thor_btm_read_reg(&b, bxfer, bsleep, &c) == 1 && b.reads == 3 && b.retries == 2 && c.sleeps == 0);}
    {BusCtx c = {{GeniErrTimeout, 0}, 0, 0, 0}; thor_btm_bus b = {}; CHECK(thor_btm_read_reg(&b, bxfer, bsleep, &c) == 1 && c.slept_ms == 2 && b.timeouts == 1);}
    {BusCtx c = {{GeniErrTimeout, GeniErrTimeout, GeniErrTimeout, 0}, 0, 0, 0}; thor_btm_bus b = {};
     CHECK(thor_btm_read_reg(&b, bxfer, bsleep, &c) == 0 && b.reads == 3 && b.giveups == 1 && c.at == 3);}
    {BusCtx c = {{GeniErrBus, GeniErrBus, GeniErrBus}, 0, 0, 0}; thor_btm_bus b = {}; CHECK(thor_btm_read_reg(&b, bxfer, bsleep, &c) == 0 && b.errors == 3 && c.sleeps == 0);}
}

// ---- rows ----
static void test_rows() {
    char path[512];
    snprintf(path, sizeof path, "%s", __FILE__);
    char *slash = strrchr(path, '/');
    snprintf(slash ? slash + 1 : path, sizeof path - (size_t)(slash ? slash + 1 - path : 0), "BootLog.c");
    FILE *fp = fopen(path, "rb");
    CHECK(fp != nullptr);
    if (fp) {
        static char text[1 << 20];
        const size_t len = fread(text, 1, sizeof text - 1, fp);
        fclose(fp);
        text[len] = 0;
        for (const char *name : {"THOR_BTM_S_FMT,", "THOR_BTM_P_FMT,", "THOR_BTM_K_FMT,", "THOR_BTM_E_FMT,", "THOR_BTM_V_FMT,", "THOR_BTM_GS_FMT,",
                                 "THOR_BTM_G_HEAD,", "THOR_BTM_F_FMT,", "THOR_BTM_M_FMT,", "THOR_BTM_H_HEAD)", "THOR_BTM_X_HEAD)", "THOR_BTM_X_ITEM,",
                                 "THOR_BTM_D_HEAD,", "THOR_BTM_D_ITEM,", "THOR_BTM_R_HEAD,", "THOR_BTM_H_ITEM,"}) {
            unsigned count = 0;
            for (const char *p = strstr(text, name); p; p = strstr(p + 1, name)) ++count;
            if (count != 1) printf("  %s used %u times in BootLog.c\n", name, count);
            CHECK(count == 1);
        }
        CHECK(strstr(text, "{\"thor btm\", LogPower}") != nullptr && strstr(text, "#include \"ThorBtm.h\"") != nullptr);
        const char *tags = strstr(text, "log_tags[] = {");
        const char *mine = tags ? strstr(tags, "{\"thor btm\"") : nullptr;
        CHECK(mine != nullptr);
        for (const char *p = tags; p && mine && p < mine;) {   // no earlier prefix swallows "thor btm"
            p = strstr(p, "{\"");
            if (!p || p >= mine) break;
            const char *e = strchr(p + 2, '"');
            CHECK(strncmp("thor btm", p + 2, (size_t)(e - (p + 2))) != 0);
            p = e;
        }
    }
    char row[2048];
    const unsigned U = 0xffffffffu;
    const int I = (int)0x80000000u;
    int w[12] = {};
    w[0] = snprintf(row, sizeof row, THOR_BTM_S_FMT, U, I, U, I, U, U, U, U, U, U, U, U);
    w[1] = snprintf(row, sizeof row, THOR_BTM_P_FMT, 144u, U, U, U, U, U, U, U, U, 144u, U, U, U, U, U, U, U, U);
    w[2] = snprintf(row, sizeof row, THOR_BTM_K_FMT, U, U, U, U, U, U, U, U, U, U, U, U, U);
    w[3] = snprintf(row, sizeof row, THOR_BTM_E_FMT, U, U, U, U, U, U, U, U, U, U, U, U, U, I, U);
    w[4] = snprintf(row, sizeof row, THOR_BTM_V_FMT, U, U, U, U, U, U, U, U, U, U, U);
    int n = snprintf(row, sizeof row, THOR_BTM_G_HEAD, 'b', 0xb0u);
    for (unsigned i = 0; i < THOR_BTM_SNAP_BYTES; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_BTM_BYTE, 0xffu);
    w[5] = n;
    w[6] = snprintf(row, sizeof row, THOR_BTM_F_FMT, U, U, U, U, U, U, U, U, U, U, U, U, U, U);
    n = snprintf(row, sizeof row, "%s", THOR_BTM_H_HEAD);
    for (unsigned h = 0; h < 16; ++h) n += snprintf(row + n, sizeof row - (size_t)n, THOR_BTM_H_ITEM, U);
    w[7] = n;
    n = snprintf(row, sizeof row, "%s", THOR_BTM_X_HEAD);
    for (unsigned id = 0; id < THOR_BTM_MAX_POINTS; ++id) n += snprintf(row + n, sizeof row - (size_t)n, THOR_BTM_X_ITEM, id, U, 4095u, 4095u, 4095u, 4095u);
    w[8] = n;
    n = snprintf(row, sizeof row, THOR_BTM_D_HEAD, 1u, U);
    for (unsigned d = 0; d < 8; ++d) n += snprintf(row + n, sizeof row - (size_t)n, THOR_BTM_D_ITEM, 15u, 4095u, 4095u, U / 1000u, 999u);
    w[9] = n;
    n = snprintf(row, sizeof row, THOR_BTM_R_HEAD, "R11", U / 1000u, 999u);
    for (unsigned i = 0; i < THOR_BTM_FRAME_BYTES; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_BTM_BYTE, 0xffu);
    w[10] = n;
    w[11] = snprintf(row, sizeof row, THOR_BTM_GS_FMT, 'b', U / 1000u, 999u, U, U);
    int x = snprintf(row, sizeof row, THOR_BTM_M_FMT, U, U, U);
    CHECK(x > 0 && x + 1 < 240);
    static const char *names[12] = {"S", "P", "K", "E", "V", "G", "F", "H", "X", "D", "R", "GS"};
    int worst = 0; unsigned wi = 0;
    for (unsigned i = 0; i < 12; ++i) {CHECK(w[i] > 0 && w[i] + 1 < 240); if (w[i] > worst) {worst = w[i]; wi = i;}}
    printf("rows:");
    for (unsigned i = 0; i < 12; ++i) printf(" %s %d", names[i], w[i]);
    printf(" chars worst; overall worst %d (%s), limit 239 + newline\n", worst, names[wi]);
}

static void test_layout() {
    CHECK(TB_WORDS_USED <= THOR_BTM_WORDS);
    CHECK(TB_VOTE0 == TB_PIN + 48 && TB_RANGE == TB_HIST + 16 && TB_RAW == TB_RAW_N + 1);
    uint8_t b[33], back[33];
    for (unsigned i = 0; i < 33; ++i) b[i] = (uint8_t)(i * 37 + 1);
    volatile uint32_t w[9] = {};
    thor_btm_pack(b, 33, w);
    for (unsigned i = 0; i < 33; ++i) back[i] = (uint8_t)thor_btm_byte(w, i);
    CHECK(!memcmp(b, back, 33));
    const uint32_t d = thor_btm_down_word(4, 1079, 1239);
    CHECK((d >> 28) == 4 && (d & 0xfff) == 1079 && ((d >> 12) & 0xfff) == 1239);
    for (unsigned r = 0; r < 256; ++r) {
        CHECK(thor_btm_reg_ok(r, 1) == 0);
        CHECK(thor_btm_reg_ok(r, 2) == (r >= 0x80 && r <= 0xbf));
        CHECK(thor_btm_reg_ok(r, 3) == ((r >= 0x80 && r <= 0xbf) || r <= 0x20));
    }
    for (unsigned i = 0; i < THOR_BTM_NID; ++i) CHECK(thor_btm_reg_ok(thor_btm_id_regs[i], 2));
    printf("layout: %u words used of %u\n", (unsigned)TB_WORDS_USED, THOR_BTM_WORDS);
}

// T56 thor-btm=4: the native-to-view map against an independent inverse of thor_bcard_native_to_view (ThorBcard.h: view (y, 1079 - x)),
// every corner and the centre; the HID normalisation, descriptor and report packing.
static void inv_view(unsigned vx, unsigned vy, unsigned *x, unsigned *y) {*x = 1079u - vy; *y = vx;}
static void test_touch() {
    const unsigned pts[][2] = {{0, 0}, {1079, 0}, {0, 1239}, {1079, 1239}, {540, 620}, {39, 1}, {1067, 1239}};
    for (auto &p : pts) {
        unsigned vx = 9999, vy = 9999, x, y;
        thor_btm_view_of(0, p[0], p[1], &vx, &vy);
        CHECK(vx < 1240u && vy < 1080u);
        inv_view(vx, vy, &x, &y);
        CHECK(x == p[0] && y == p[1]);
    }
    unsigned vx, vy;
    thor_btm_view_of(0, 0, 0, &vx, &vy); CHECK(vx == 0 && vy == 1079);          // native top-left: the view's bottom-left
    thor_btm_view_of(0, 1079, 1239, &vx, &vy); CHECK(vx == 1239 && vy == 0);    // native bottom-right: the view's top-right
    thor_btm_view_of(0, 540, 620, &vx, &vy); CHECK(vx == 620 && vy == 539);
    thor_btm_view_of(0, 5000, 5000, &vx, &vy); CHECK(vx == 1239 && vy == 0);    // clamped
    thor_btm_view_of(1, 0, 0, &vx, &vy); CHECK(vx == 1239 && vy == 1079);
    thor_btm_view_of(2, 0, 0, &vx, &vy); CHECK(vx == 0 && vy == 0);
    thor_btm_view_of(3, 1079, 1239, &vx, &vy); CHECK(vx == 0 && vy == 1079);
    CHECK(thor_btm_hid_norm(0, 1240) == 0 && thor_btm_hid_norm(1239, 1240) == 32767 && thor_btm_hid_norm(1079, 1080) == 32767);
    CHECK(thor_btm_hid_norm(620, 1240) == (620u * 32767u + 619u) / 1239u);
    for (unsigned v = 1; v < 1240; ++v) CHECK(thor_btm_hid_norm(v, 1240) > thor_btm_hid_norm(v - 1, 1240));
    CHECK(thor_btm_hw_mode(4) == 3 && thor_btm_hw_mode(3) == 3 && thor_btm_hw_mode(1) == 1 && thor_btm_hw_mode(2) == 2);
    // descriptor: Digitizer (0x0d) / Touch Screen (0x04), report 3, 5 fingers, contact count, the length the report has
    CHECK(thor_btm_hid_descriptor[0] == 0x05 && thor_btm_hid_descriptor[1] == 0x0d && thor_btm_hid_descriptor[3] == 0x04);
    CHECK(thor_btm_hid_descriptor[6] == 0x85 && thor_btm_hid_descriptor[7] == THOR_BTM_HID_ID);
    unsigned fingers = 0, bits = 0, cnt = 0;
    for (unsigned i = 0; i + 1 < sizeof thor_btm_hid_descriptor; ++i) {
        if (thor_btm_hid_descriptor[i] == 0x09 && thor_btm_hid_descriptor[i + 1] == 0x22) ++fingers;
        if (thor_btm_hid_descriptor[i] == 0x09 && thor_btm_hid_descriptor[i + 1] == 0x54) ++cnt;
    }
    // the input bits: walk report size / count and Input items
    unsigned size = 0, count = 0;
    for (unsigned i = 0; i < sizeof thor_btm_hid_descriptor;) {
        const unsigned b = thor_btm_hid_descriptor[i], n = (b & 3u) == 3u ? 4u : (b & 3u);
        unsigned v = 0;
        for (unsigned j = 0; j < n; ++j) v |= (unsigned)thor_btm_hid_descriptor[i + 1 + j] << (8 * j);
        if ((b & 0xfc) == 0x74) size = v;
        if ((b & 0xfc) == 0x94) count = v;
        if ((b & 0xfc) == 0x80) bits += size * count;
        i += 1 + n;
    }
    CHECK(fingers == 5 && cnt == 1 && bits == 8u * (THOR_BTM_HID_LEN - 1u) && THOR_BTM_HID_LEN == 32u);
    CHECK(thor_btm_hid_descriptor[sizeof thor_btm_hid_descriptor - 1] == 0xc0);
    // packing: two fingers down, then id 1 lifts, then all up
    struct thor_btm_slots sl = {};
    volatile uint32_t mask = 0, px[THOR_BTM_MAX_POINTS] = {}, py[THOR_BTM_MAX_POINTS] = {};
    uint8_t r[THOR_BTM_HID_LEN];
    sl.active = 0x3; sl.x[0] = 0; sl.y[0] = 0; sl.x[1] = 1079; sl.y[1] = 1239;
    CHECK(thor_btm_hid_pack(r, &sl, 0, &mask, px, py) == 2);
    CHECK(r[0] == 3 && r[31] == 2 && mask == 3);
    CHECK(r[1] == 3 && r[2] == 0 && (r[3] | r[4] << 8) == 0 && (r[5] | r[6] << 8) == 32767);
    CHECK(r[7] == 3 && r[8] == 1 && (r[9] | r[10] << 8) == 32767 && (r[11] | r[12] << 8) == 0);
    for (unsigned i = 13; i < 31; ++i) CHECK(r[i] == 0);
    sl.active = 0x1; sl.x[0] = 540; sl.y[0] = 620;
    CHECK(thor_btm_hid_pack(r, &sl, 0, &mask, px, py) == 2);
    CHECK(r[1] == 3 && r[2] == 0 && (r[3] | r[4] << 8) == (int)thor_btm_hid_norm(620, 1240) && (r[5] | r[6] << 8) == (int)thor_btm_hid_norm(539, 1080));
    CHECK(r[7] == 2 && r[8] == 1 && (r[9] | r[10] << 8) == 32767 && (r[11] | r[12] << 8) == 0);   // id 1 lifted at its last place
    CHECK(mask == 1 && r[31] == 2);
    sl.active = 0;
    CHECK(thor_btm_hid_pack(r, &sl, 0, &mask, px, py) == 1 && r[1] == 2 && r[2] == 0 && r[31] == 1 && mask == 0);
    CHECK(thor_btm_hid_pack(r, &sl, 0, &mask, px, py) == 0 && r[31] == 0);
    sl.active = 0x1f;
    for (unsigned id = 0; id < 5; ++id) {sl.x[id] = 100 * id; sl.y[id] = 200 * id;}
    CHECK(thor_btm_hid_pack(r, &sl, 0, &mask, px, py) == 5 && r[31] == 5 && r[25] == 3 && r[26] == 4);
    // T row width
    char row[256];
    const int n = snprintf(row, sizeof row, THOR_BTM_T_FMT, -10, 4294967295u, 4294967295u, 4294967295u, 4294967295u, 3u, "abcdef01", 1079u, 1239u, 32767u, 32767u, 5u);
    CHECK(n > 0 && n < 200);
    // T58: the four corners, native -> view (y, 1079 - x) -> HID, through the report
    const unsigned corner[4][6] = {{0, 0, 0, 1079, 0, 32767}, {1079, 0, 0, 0, 0, 0}, {0, 1239, 1239, 1079, 32767, 32767}, {1079, 1239, 1239, 0, 32767, 0}};
    for (auto &c : corner) {
        thor_btm_view_of(0, c[0], c[1], &vx, &vy);
        CHECK(vx == c[2] && vy == c[3]);
        struct thor_btm_slots one = {};
        one.active = 1; one.x[0] = c[0]; one.y[0] = c[1];
        uint32_t m = 0, ax[5] = {}, ay[5] = {};
        uint8_t q[THOR_BTM_HID_LEN];
        CHECK(thor_btm_hid_pack(q, &one, 0, &m, ax, ay) == 1 && q[1] == 3 && (q[3] | q[4] << 8) == (int)c[4] && (q[5] | q[6] << 8) == (int)c[5]);
    }
    // T58: thor-btm-bind, the chain's text words, the queued-event count and the row widths
    CHECK(THOR_BTM_BIND_DEFAULT == 1u && thor_btm_bind_of(0) == 0 && thor_btm_bind_of(1) == 1 && thor_btm_bind_of(2) == 2 && thor_btm_bind_of(3) == 3 && thor_btm_bind_of(4) == 1);
    CHECK(!thor_btm_bind_publish(0) && thor_btm_bind_publish(1) && thor_btm_bind_publish(2) && thor_btm_bind_publish(3));
    CHECK(!thor_btm_bind_top(0) && !thor_btm_bind_top(1) && thor_btm_bind_top(2) && !thor_btm_bind_top(3));
    CHECK(THOR_BTM_G_WORDS <= TB_WORDS_USED - TB_G && THOR_BTM_G_TEXT == 28u && THOR_BTM_G_EV - THOR_BTM_G_IF == 7 && THOR_BTM_G_WORDS - THOR_BTM_G_WHO == 7);
    uint32_t tw[8] = {~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, 0x12345678u};
    char txt[28];
    thor_btm_g_text(tw, 7, "abcdefghijklmnopqrstuvwxyz0123456789"); memcpy(txt, tw, 28);
    CHECK(!strcmp(txt, "abcdefghijklmnopqrstuvwxyz0") && tw[7] == 0x12345678u);
    thor_btm_g_text(tw, 7, "a\x01\xffz"); memcpy(txt, tw, 28); CHECK(!strcmp(txt, "a??z"));
    thor_btm_g_text(tw, 7, nullptr); CHECK(!tw[0] && !tw[6]);
    CHECK(thor_btm_enq_of("<dict><key>EventQueue</key><integer>0x7</integer><key>EnqueueEventCount</key><integer size=\"64\" ID=\"3\">0x2af</integer></dict>") == 0x2afu);
    CHECK(thor_btm_enq_of("<key>EnqueueEventCount</key><integer>0x100000002</integer>") == 0xffffffffu && thor_btm_enq_of("<key>EnqueueEventCount</key>") == 0u);
    CHECK(thor_btm_enq_of("<key>EnqueueEventCoun") == 0u && thor_btm_enq_of("") == 0u && thor_btm_enq_of(nullptr) == 0u);
    const char *w27 = "abcdefghijklmnopqrstuvwxyz0";
    const int g1 = snprintf(row, sizeof row, THOR_BTM_G_FMT, 3u, w27, ~0u, w27, ~0u, ~0u, w27, ~0u);
    const int g2 = snprintf(row, sizeof row, THOR_BTM_U_FMT, -1, -1, ~0u, ~0u, "abcdef01", ~0u, "abcdef01", 3u);
    CHECK(g1 > 0 && g1 < 200 && g2 > 0 && g2 < 200);
}

// ---- idle look ----
static void test_idle() {
    for (unsigned st = 0; st < 256; ++st) for (unsigned act = 0; act < 32; ++act) for (uint32_t t : {0u, 8u, 249u, 250u, 251u, ~0u}) for (int ok : {0, 1}) {
        const bool idle = ok && (st == 0 || st == 0xff) && !act && t < 250u;
        CHECK((thor_btm_need_full(ok, (uint8_t)st, (uint8_t)act, t) == 0) == idle);
    }
    CHECK(thor_btm_reg_ok(THOR_BTM_STATUS_REG, 3u));
    // Kept device frames (T205T R2, R3, R5): down, then up with a count of 0. The up frame must still be read whole.
    const uint8_t down[9] = {0, 0, 1, 0x81, 0xa2, 0x02, 0xfa, 0x51, 0x50}, up[9] = {0, 0, 0, 0x41, 0xa2, 0x02, 0xfa, 0, 0};
    uint8_t f[THOR_BTM_FRAME_BYTES]; struct thor_btm_slots s = {}; unsigned ups = 0;
    memset(f, 0xff, sizeof f); memcpy(f, down, 9);
    CHECK(thor_btm_need_full(1, f[2], s.active, 8u)); CHECK(thor_btm_apply(&s, f, THOR_BTM_VER_GENERIC, &ups, nullptr, nullptr) == 1u);
    memcpy(f, up, 9);
    CHECK(thor_btm_need_full(1, f[2], s.active, 8u)); thor_btm_apply(&s, f, THOR_BTM_VER_GENERIC, &ups, nullptr, nullptr);
    CHECK(ups == 1u && !s.active && !thor_btm_need_full(1, f[2], s.active, 8u));
}

int main() {
    test_idle();
    test_layout();
    test_values();
    test_seq();
    test_se();
    test_geni();
    test_decode();
    test_bus();
    test_rows();
    test_touch();
    if (failures) {printf("ThorBtmTests: %d FAILED\n", failures); return 1;}
    printf("ThorBtmTests: all passed\n");
    return 0;
}
