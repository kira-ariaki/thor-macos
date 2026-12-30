// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorPad.h (ThorPad.cpp, thor-pad=1/2/3):
//   tx      the two init frames against the bytes in the plan (Armada rsinput.ko SET_PAR, seq 0/1), against rsinput_send_command's
//           construction (a copy of RSI :193-230), 10 + 19 = 29 bytes (Armada tx: 29), FIFO words, ROCKNIX's SET_PAR not present;
//   guard   thor_pad_store_ok over every window x every word offset x candidate values x ctx x mode against an independent model
//           (the write list of the report, typed out again here), the TX budget (each store once, in order, frame 1 after frame 0);
//   clocks  RCG M/N/D/CFG from the S9U kit's formula for 115200 and the Linux readback; SE7 config words against the Linux readback;
//   parser  clean streams, frames split at every byte boundary, garbage/false headers/bad checksums/over-long lengths in between,
//           every frame recovered (resync), against a copy of rsinput_process_data on clean input;
//   decode  STATUS payloads (random + edge values) against a copy of handle_cmd_status with the Thor module parameters;
//   hid     report mapping per MCU bit, trigger scaling, axis clamp; the descriptor parsed by a small HID item parser: 15-byte report 1,
//           every element inside the GD Game Pad collection, buttons 1-16, DPad 0x90-0x93, X/Y/Z/Rz, AC Home, no Relative flag;
//   line    the burst counter on synthetic 115200 frames (23 bytes every 6 ms), idle-high and stuck-low lines;
//   rate    per-second STATUS counts;
//   rows    each row text used once in BootLog.c, tag in log_tags not shadowed by an earlier prefix, worst cases under 240.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorPadTests.cpp -o thorpad-tests && ./thorpad-tests
#define THOR_PAD_HID_DESCRIPTOR 1
#include "ThorPad.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <initializer_list>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)
static uint32_t rng = 2026121u;
static uint32_t rnd() {rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng;}

// ---- rsinput reference (RSI, copied) ----
static uint8_t ref_checksum(const uint8_t *data, size_t len) {uint8_t c = 0; for (size_t i = 4; i < len - 1; i++) c ^= data[i]; return c;}
static size_t ref_send(uint8_t seq, uint8_t cmd, const uint8_t *data, size_t len, uint8_t *frame) {
    size_t n = 0;
    frame[n++] = 0xA5; frame[n++] = 0xD3; frame[n++] = 0x5A; frame[n++] = 0x3D;
    frame[n++] = seq; frame[n++] = cmd; frame[n++] = len & 0xFF; frame[n++] = (len >> 8) & 0xFF;
    if (data && len) {memcpy(&frame[n], data, len); n += len;}
    uint8_t c = ref_checksum(frame, n + 1);
    frame[n++] = c;
    return n;
}
struct RefState {unsigned long keys; int16_t z, rz, x, y, rx, ry; int n;};
static void ref_status(const uint8_t *data, size_t payload_length, RefState *o) {
    const int trigger_left_max = 1552, trigger_right_max = 1552, dz = 0, adz = 0, center = 0;
    if (payload_length >= 6) {
        o->keys = data[8] | (data[9] << 8);
        int16_t raw_trig_l = (data[10] | (data[11] << 8));
        int16_t z = trigger_left_max - raw_trig_l; z = (z < dz) ? 0 : z - adz;
        int16_t raw_trig_r = (data[12] | (data[13] << 8));
        int16_t rz = trigger_right_max - raw_trig_r; rz = (rz < dz) ? 0 : rz - adz;
        int16_t raw_x = -(int16_t)(data[14] | (data[15] << 8)); int16_t x = raw_x + center;
        int16_t raw_y = -(int16_t)(data[16] | (data[17] << 8)); int16_t y = raw_y + center;
        int16_t raw_rx = -(int16_t)(data[18] | (data[19] << 8)); int16_t rx = raw_rx + center;
        int16_t raw_ry = -(int16_t)(data[20] | (data[21] << 8)); int16_t ry = raw_ry + center;
        o->z = z; o->rz = rz; o->x = x; o->y = y; o->rx = rx; o->ry = ry; o->n++;
    }
}
// rsinput_process_data on a clean buffer: frames in order, callback per good frame.
static void ref_process(const uint8_t *data, size_t len, std::vector<std::vector<uint8_t>> &out) {
    while (len >= 9) {
        uint16_t pl = data[6] | (data[7] << 8);
        size_t fl = 9 + pl;
        if (len < fl) return;
        if (ref_checksum(data, fl) == data[fl - 1]) out.push_back(std::vector<uint8_t>(data, data + fl));
        data += fl; len -= fl;
    }
}

// ---- tx ----
static void test_tx() {
    const uint8_t plan0[] = {0xA5, 0xD3, 0x5A, 0x3D, 0x00, 0x01, 0x01, 0x00, 0x02, 0x02};
    const uint8_t plan1[] = {0xA5, 0xD3, 0x5A, 0x3D, 0x01, 0x01, 0x0A, 0x00, 0x05, 0x01, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x02, 0x0A};
    CHECK(sizeof plan0 == THOR_PAD_TX0_LEN && !memcmp(plan0, thor_pad_tx0, sizeof plan0));
    CHECK(sizeof plan1 == THOR_PAD_TX1_LEN && !memcmp(plan1, thor_pad_tx1, sizeof plan1));
    CHECK(THOR_PAD_TX0_LEN + THOR_PAD_TX1_LEN == 29u);   // Armada /proc/tty/driver/qcom_geni_uart tx: 29; SE7 TX_LEN 0x13 = 19 last
    // rsinput_send_command with Armada's payloads.
    const uint8_t ver[] = {0x02}, setpar[] = {0x05, 0x01, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x02};   // rsinput.ko @0x1b10
    uint8_t f[64];
    CHECK(ref_send(0, 1, ver, 1, f) == THOR_PAD_TX0_LEN && !memcmp(f, thor_pad_tx0, THOR_PAD_TX0_LEN));
    CHECK(ref_send(1, 1, setpar, 10, f) == THOR_PAD_TX1_LEN && !memcmp(f, thor_pad_tx1, THOR_PAD_TX1_LEN));
    CHECK(thor_pad_build(1, 1, setpar, 10, f) == THOR_PAD_TX1_LEN && !memcmp(f, thor_pad_tx1, THOR_PAD_TX1_LEN));
    // Not ROCKNIX's SET_PAR (05 01 00 00 00 28 00 00 00 07).
    const uint8_t rocknix[] = {0x05, 0x01, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x07};
    ref_send(1, 1, rocknix, 10, f);
    CHECK(memcmp(f, thor_pad_tx1, THOR_PAD_TX1_LEN) != 0);
    // FIFO words reassemble the frames exactly; zero past the end.
    for (unsigned fr = 0; fr < 2; ++fr) {
        const uint8_t *b = fr ? thor_pad_tx1 : thor_pad_tx0;
        const unsigned n = thor_pad_tx_len(fr);
        CHECK(thor_pad_tx_words(fr) == (fr ? 5u : 3u));
        for (unsigned i = 0; i < thor_pad_tx_words(fr); ++i)
            for (unsigned k = 0; k < 4; ++k) CHECK(((thor_pad_tx_word(fr, i) >> (8 * k)) & 0xffu) == (4 * i + k < n ? b[4 * i + k] : 0u));
    }
    CHECK(thor_pad_tx_len(2) == 0 && thor_pad_tx_word(2, 0) == 0);
    // The parser reads both frames back as COMMOD with the right sub-commands.
    struct thor_pad_parser p; thor_pad_parser_init(&p);
    uint8_t out[THOR_PAD_MAX_FRAME];
    for (unsigned i = 0; i < THOR_PAD_TX0_LEN; ++i) thor_pad_push(&p, thor_pad_tx0[i]);
    CHECK(thor_pad_next(&p, out) == THOR_PAD_TX0_LEN && out[5] == THOR_PAD_CMD_COMMOD && out[8] == THOR_PAD_SUB_VERSION);
    for (unsigned i = 0; i < THOR_PAD_TX1_LEN; ++i) thor_pad_push(&p, thor_pad_tx1[i]);
    CHECK(thor_pad_next(&p, out) == THOR_PAD_TX1_LEN && out[8] == THOR_PAD_SUB_SETPAR);
    printf("tx: version 10 B + SET_PAR 19 B = 29 (Armada tx: 29), equal to rsinput_send_command with rsinput.ko's bytes\n");
}

// ---- guard model: the write list, typed out independently ----
struct Allowed {unsigned w; uint32_t off, value; int needs_ctx; unsigned min_mode;};
static const Allowed kAllowed[] = {
    {THOR_PAD_W_T74, 0x0, 0x3, 0, 1}, {THOR_PAD_W_T74, 0x0, 0xb, 0, 1},
    {THOR_PAD_W_T75, 0x0, 0x3, 0, 1}, {THOR_PAD_W_T75, 0x0, 0xb, 0, 1},
    {THOR_PAD_W_T99, 0x4, 0x2, 0, 1}, {THOR_PAD_W_T99, 0x0, 0x201, 0, 1},
    {THOR_PAD_W_T12, 0x4, 0x2, 0, 1}, {THOR_PAD_W_T12, 0x0, 0x201, 0, 1},
    {THOR_PAD_W_S7, 0x8a0, 0x180, 0, 1}, {THOR_PAD_W_S7, 0x8a4, 0xc476, 0, 1}, {THOR_PAD_W_S7, 0x8a8, 0xc2f6, 0, 1},
    {THOR_PAD_W_S7, 0x89c, 0x2601, 0, 1}, {THOR_PAD_W_S7, 0x898, 0x1, 0, 1},
    {THOR_PAD_W_SE7, 0x618, 0xffffffffu, 0, 1}, {THOR_PAD_W_SE7, 0x648, 0xffffffffu, 0, 1},
    {THOR_PAD_W_SE7, 0x028, 0x7f, 0, 1}, {THOR_PAD_W_SE7, 0x024, 0x7f, 0, 1}, {THOR_PAD_W_SE7, 0x048, 0x41, 0, 1}, {THOR_PAD_W_SE7, 0x04c, 0x41, 0, 1},
    {THOR_PAD_W_SE7, 0x258, 0x0, 0, 1}, {THOR_PAD_W_SE7, 0x25c, 0x2, 0, 1}, {THOR_PAD_W_SE7, 0x268, 0x8, 0, 1}, {THOR_PAD_W_SE7, 0x26c, 0x0, 0, 1},
    {THOR_PAD_W_SE7, 0x280, 0x0, 0, 1}, {THOR_PAD_W_SE7, 0x28c, 0x8, 0, 1}, {THOR_PAD_W_SE7, 0x294, 0xa0, 0, 1},
    {THOR_PAD_W_SE7, 0x2a4, 0x0, 0, 1}, {THOR_PAD_W_SE7, 0x2a8, 0x0, 0, 1}, {THOR_PAD_W_SE7, 0x2ac, 0x0, 0, 1},
    {THOR_PAD_W_SE7, 0x260, 0x4380e, 0, 1}, {THOR_PAD_W_SE7, 0x264, 0xc3e0e, 0, 1}, {THOR_PAD_W_SE7, 0x284, 0x4380e, 0, 1},
    {THOR_PAD_W_SE7, 0x288, 0xc3e0e, 0, 1}, {THOR_PAD_W_SE7, 0x810, 0x2, 0, 1}, {THOR_PAD_W_SE7, 0x814, 0x1e, 0, 1},
    {THOR_PAD_W_SE7, 0x614, 0x33c0007eu, 0, 1}, {THOR_PAD_W_SE7, 0x644, 0x03003e3eu, 0, 1},
    {THOR_PAD_W_SE7, 0x630, 0x08000080u, 0, 1},
};
static int model_ok(unsigned w, uint32_t off, uint32_t value, uint32_t ctx, unsigned mode) {
    if (mode < 1 || mode > 3) return 0;
    if (w == THOR_PAD_W_VOTE) return off == 0x010 && value == (ctx | 0x00020006u);
    for (const Allowed &a : kAllowed) if (a.w == w && a.off == off && a.value == value && mode >= a.min_mode) return 1;
    if (w == THOR_PAD_W_SE7 && mode >= 2) {
        const unsigned f = ctx >> 8, i = ctx & 0xff;
        const uint8_t *b = f == 0 ? thor_pad_tx0 : f == 1 ? thor_pad_tx1 : nullptr;
        const unsigned n = f == 0 ? 10 : f == 1 ? 19 : 0;
        if (!b) return 0;
        if (off == 0x270) return i == 0 && value == n;
        if (off == 0x600) return i == 0 && value == 0x08000000u;
        if (off == 0x700) {
            if (i >= (n + 3) / 4) return 0;
            uint32_t want = 0;
            for (unsigned k = 0; k < 4; ++k) if (4 * i + k < n) want |= (uint32_t)b[4 * i + k] << (8 * k);
            return value == want;
        }
    }
    return 0;
}
static void test_guard() {
    std::vector<uint32_t> values = {0, 1, 2, 3, 0xb, 0x201, 0x200, 0x203, 0x20b, 0x7f, 0x41, 0x8, 0xa0, 0x1e, 0x180, 0xc476, 0xc2f6, 0x2601,
                                    0x4380e, 0xc3e0e, 0x33c0007eu, 0x03003e3eu, 0x08000080u, 0x08000000u, 0xffffffffu, 0x20406, 0x20006,
                                    0x10000, 0x30006, 0x400, 0x8020, 10, 19, 0x40f, 0x1f, 0x80000000u, 0x8000080u, 0x01000000u};
    for (unsigned f = 0; f < 2; ++f) for (unsigned i = 0; i < 5; ++i) values.push_back(thor_pad_tx_word(f, i));
    for (unsigned r = 0; r < 40; ++r) values.push_back(rnd());
    unsigned cases = 0, admitted = 0, distinct = 0;
    for (unsigned mode = 0; mode <= 4; ++mode)
        for (unsigned w = 0; w <= THOR_PAD_NWIN; ++w)
            for (uint32_t off = 0; off < 0x1000; off += 4)
                for (uint32_t v : values)
                    for (uint32_t ctx : {0u, 0x10000u, 0x100u, 0x101u, 0x104u, 0x105u, 0x003u, 0x200u, 0x10000u | 0x20006u}) {
                        const int want = model_ok(w, off, v, ctx, mode), got = thor_pad_store_ok(w, off, v, ctx, mode);
                        ++cases;
                        if (want != got) {printf("  guard w=%u off=%x v=%x ctx=%x mode=%u want %d got %d\n", w, off, v, ctx, mode, want, got); CHECK(want == got); return;}
                        admitted += (unsigned)got;
                    }
    // Every (window, offset) pair admitted in mode 3 is on the report's list.
    for (unsigned w = 0; w < THOR_PAD_NWIN; ++w)
        for (uint32_t off = 0; off < 0x1000; off += 4) {
            bool any = false;
            for (uint32_t v : values) for (uint32_t ctx : {0u, 0x100u, 0x101u, 0x102u, 0x103u, 0x104u}) any |= thor_pad_store_ok(w, off, v, ctx, 3) != 0;
            distinct += any;
        }
    CHECK(distinct == 6 + 1 + 5 + (THOR_PAD_NCFG + 1 + 3));   // TLMM 74/75/99/12 CTL, 99/12 IO; vote; RCG 5; SE7 24 + S_CMD + TX 3
    // Read-only and unknown windows, other SEs and other pins admit nothing.
    for (uint32_t off = 0; off < 0x1000; off += 4) for (uint32_t v : values) {
        CHECK(!thor_pad_store_ok(THOR_PAD_W_HALT, off, v, 0, 3));
        CHECK(!thor_pad_store_ok(THOR_PAD_NWIN, off, v, 0, 3));
    }
    // TX stores need mode 2 or 3.
    CHECK(!thor_pad_store_ok(THOR_PAD_W_SE7, 0x700, thor_pad_tx_word(0, 0), 0, 1));
    CHECK(thor_pad_store_ok(THOR_PAD_W_SE7, 0x700, thor_pad_tx_word(0, 0), 0, 2));
    CHECK(!thor_pad_store_ok(THOR_PAD_W_SE7, 0x600, 0x08000000u, 0, 1));
    // A TX word with one bit flipped, a third frame, a word past the end: refused.
    for (unsigned f = 0; f < 2; ++f) for (unsigned i = 0; i < thor_pad_tx_words(f); ++i) for (unsigned b = 0; b < 32; ++b)
        CHECK(!thor_pad_store_ok(THOR_PAD_W_SE7, 0x700, thor_pad_tx_word(f, i) ^ (1u << b), thor_pad_tx_ctx(f, i), 3));
    CHECK(!thor_pad_store_ok(THOR_PAD_W_SE7, 0x700, 0, thor_pad_tx_ctx(0, 3), 3) && !thor_pad_store_ok(THOR_PAD_W_SE7, 0x700, 0, thor_pad_tx_ctx(1, 5), 3));
    CHECK(!thor_pad_store_ok(THOR_PAD_W_SE7, 0x270, 10, thor_pad_tx_ctx(2, 0), 3));
    // The vote: only the read-back word plus the three bits; never bit 10 (SE6) or anything else.
    CHECK(thor_pad_store_ok(THOR_PAD_W_VOTE, 0x10, 0x10000u | 0x20006u, 0x10000u, 1));
    CHECK(!thor_pad_store_ok(THOR_PAD_W_VOTE, 0x10, 0x10000u | 0x20406u, 0x10000u, 1));
    CHECK(!thor_pad_store_ok(THOR_PAD_W_VOTE, 0x10, 0x20006u, 0x10000u, 1));   // drops a bit someone else set
    CHECK(!thor_pad_store_ok(THOR_PAD_W_VOTE, 0x08, 0x20006u, 0, 1));
    printf("guard: %u cases match the model, %u admitted, %u (window, offset) pairs writable in mode 3\n", cases, admitted, distinct);

    // TX budget.
    struct thor_pad_tx_budget b = {0};
    CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x028, 0));                  // not a TX store: passes, nothing marked
    CHECK(b.used == 0);
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x270, thor_pad_tx_ctx(1, 0)));   // frame 1 before frame 0
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x600, thor_pad_tx_ctx(0, 0)));   // M_CMD before TX_LEN
    CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x270, thor_pad_tx_ctx(0, 0)));
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x270, thor_pad_tx_ctx(0, 0)));  // twice
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x700, thor_pad_tx_ctx(0, 0)));  // word before M_CMD
    CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x600, thor_pad_tx_ctx(0, 0)));
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x700, thor_pad_tx_ctx(0, 1)));  // word 1 before word 0
    for (unsigned i = 0; i < 3; ++i) CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x700, thor_pad_tx_ctx(0, i)));
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x700, thor_pad_tx_ctx(0, 3)));  // past the frame
    CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x700, thor_pad_tx_ctx(0, 2)));  // again
    CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x270, thor_pad_tx_ctx(1, 0)));
    CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x600, thor_pad_tx_ctx(1, 0)));
    for (unsigned i = 0; i < 5; ++i) CHECK(thor_pad_tx_take(&b, THOR_PAD_W_SE7, 0x700, thor_pad_tx_ctx(1, i)));
    for (unsigned f = 0; f < 3; ++f) for (unsigned i = 0; i < 8; ++i)
        for (uint32_t off : {0x270u, 0x600u, 0x700u}) CHECK(!thor_pad_tx_take(&b, THOR_PAD_W_SE7, off, thor_pad_tx_ctx(f, i)));
    CHECK(b.used == 0x7f1fu);
    // Total TX bytes that can ever reach TX_TRANS_LEN: 10 + 19.
    printf("tx budget: each store once, in order, frame 1 after frame 0; no third frame\n");
}

// ---- clocks and SE7 config ----
static void test_clocks() {
    const uint32_t m = 384, n = 15625;   // KIT 115200
    CHECK(THOR_PAD_M_115200 == m && THOR_PAD_N_115200 == (~(n - m) & 0xffffu) && THOR_PAD_D_115200 == (~n & 0xffffu));
    uint32_t cfg = 0x100000u;            // handover CFG (T23 C7)
    cfg = (cfg & ~(0x1fu | 0x700u | 0x3000u | 0x100000u)) | 1u | (6u << 8) | (2u << 12);
    CHECK(cfg == THOR_PAD_CFG_115200);
    // Linux /dev/mem s7_rcg 0x11e898: 0 2601 180 c476 c2f6 8020.
    CHECK(THOR_PAD_CFG_115200 == 0x2601 && THOR_PAD_M_115200 == 0x180 && THOR_PAD_N_115200 == 0xc476 && THOR_PAD_D_115200 == 0xc2f6);
    // 300 MHz x 384 / 15625 = 7372800 = 16 x 115200 x 4 (CLK_CFG 0x41: divider 4).
    CHECK((THOR_PAD_CFG_115200 & 0x1f) == 1 && ((THOR_PAD_CFG_115200 >> 8) & 7) == 6 && ((THOR_PAD_CFG_115200 >> 12) & 3) == 2);
    CHECK(300000000ull * m / n == THOR_PAD_HZ && (300000000ull * m) % n == 0);   // GPLL0 out even 300 MHz (KIT), HID_DIV 1
    CHECK(THOR_PAD_HZ == 16u * 115200u * 4u && ((0x41u >> 4) & 0xfffu) == 4u);
    // Offsets: GCC base 0x100000 + page 0x1e000.
    CHECK(thor_pad_win_phys[THOR_PAD_W_S7] + THOR_PAD_RCG_CMD == 0x11e898ull && thor_pad_win_phys[THOR_PAD_W_S7] + THOR_PAD_S7_CBCR == 0x11e88cull);
    CHECK(thor_pad_win_phys[THOR_PAD_W_VOTE] + THOR_PAD_VOTE_OFF == 0x152010ull);
    CHECK(thor_pad_win_phys[THOR_PAD_W_HALT] + THOR_PAD_HALT_SAHB == 0x1233d0ull && thor_pad_win_phys[THOR_PAD_W_HALT] + THOR_PAD_HALT_CORE2X == 0x123004ull);
    CHECK(THOR_PAD_VOTE_BITS == ((1u << 17) | (1u << 2) | (1u << 1)) && (0x20406u & ~0x400u) == THOR_PAD_VOTE_BITS);
    for (unsigned p : {12u, 74u, 75u, 99u}) {
        bool found = false;
        for (unsigned w = 0; w < THOR_PAD_NWIN; ++w) found |= thor_pad_win_phys[w] == 0x0f100000ull + p * 0x1000ull;
        CHECK(found);
    }
    CHECK(thor_pad_win_phys[THOR_PAD_W_SE7] == 0x89c000ull);
    // No window is another SE (SE6 BT 0x898000, hub SE3 0x98c000, QUP1 SE4 0xa90000) or an SPMI arbiter page.
    for (unsigned w = 0; w < THOR_PAD_NWIN; ++w) {
        const uint64_t a = thor_pad_win_phys[w];
        CHECK(a != 0x898000ull && a != 0x98c000ull && a != 0xa90000ull && !(a >= 0xc400000ull && a < 0xc900000ull));
        CHECK(!(a >= 0x0f100000ull + 32 * 0x1000ull && a < 0x0f100000ull + 40 * 0x1000ull));   // TLMM 32..39
    }
    CHECK(thor_pad_win_rw(THOR_PAD_W_SE7) && !thor_pad_win_rw(THOR_PAD_W_HALT) && !thor_pad_win_rw(THOR_PAD_NWIN));
    // SE7 config = Linux readback (linux-gamepad-20261216.txt), DMA mode 0.
    struct {uint32_t off, v;} lnx[] = {{0x28, 0x7f}, {0x24, 0x7f}, {0x48, 0x41}, {0x4c, 0x41}, {0x25c, 2}, {0x268, 8}, {0x26c, 0}, {0x280, 0},
                                       {0x28c, 8}, {0x294, 0xa0}, {0x2a4, 0}, {0x2a8, 0}, {0x2ac, 0}, {0x260, 0x4380e}, {0x264, 0xc3e0e},
                                       {0x284, 0x4380e}, {0x288, 0xc3e0e}, {0x614, 0x33c0007e}, {0x644, 0x03003e3e}};
    for (auto &e : lnx) {
        bool hit = false;
        for (unsigned i = 0; i < THOR_PAD_NCFG; ++i) hit |= thor_pad_se_cfg[i][0] == e.off && thor_pad_se_cfg[i][1] == e.v;
        CHECK(hit);
    }
    unsigned dma = 0;
    for (unsigned i = 0; i < THOR_PAD_NCFG; ++i) {
        if (thor_pad_se_cfg[i][0] == 0x258) {dma++; CHECK(thor_pad_se_cfg[i][1] == 0);}
        CHECK(thor_pad_se_cfg[i][0] < 0x1000 && !(thor_pad_se_cfg[i][0] & 3));
        CHECK(thor_pad_se_cfg[i][0] != 0x600 && thor_pad_se_cfg[i][0] != 0x630 && thor_pad_se_cfg[i][0] != 0x700 && thor_pad_se_cfg[i][0] != 0x270);
        for (unsigned j = 0; j < i; ++j) CHECK(thor_pad_se_cfg[i][0] != thor_pad_se_cfg[j][0]);
    }
    CHECK(dma == 1 && THOR_PAD_START_READ == 0x08000080u && THOR_PAD_START_TX == 0x08000000u);
    printf("clocks: RCG 180/c476/c2f6/2601 = kit 115200 = Linux readback, 7372800 Hz; vote bits 17/2/1; SE7 config = Linux except DMA 0\n");
}

// ---- parser ----
static std::vector<uint8_t> status_frame(uint8_t seq, const uint8_t payload[14]) {
    uint8_t f[32];
    const unsigned n = thor_pad_build(seq, THOR_PAD_CMD_STATUS, payload, 14, f);
    return std::vector<uint8_t>(f, f + n);
}
static void test_parser() {
    // Clean stream of 200 mixed frames: equal to rsinput's frame list.
    std::vector<uint8_t> stream;
    std::vector<std::vector<uint8_t>> sent;
    for (unsigned i = 0; i < 200; ++i) {
        uint8_t pl[64];
        unsigned len = i % 7 == 3 ? 1 + rnd() % 40 : 14;
        for (unsigned k = 0; k < len; ++k) pl[k] = (uint8_t)rnd();
        if (i % 11 == 5) pl[0] = 0x5a, pl[1] = 0x3d;   // header-like bytes inside a payload
        if (i % 13 == 7) {pl[0] = 0xa5; pl[1] = 0xd3; pl[2] = 0x5a; pl[3] = 0x3d;}
        uint8_t f[80];
        const unsigned n = thor_pad_build((uint8_t)i, i % 7 == 3 ? 1 : 2, pl, len, f);
        sent.push_back(std::vector<uint8_t>(f, f + n));
        stream.insert(stream.end(), f, f + n);
    }
    std::vector<std::vector<uint8_t>> ref;
    ref_process(stream.data(), stream.size(), ref);
    CHECK(ref.size() == 200);
    for (unsigned chunk : {1u, 2u, 3u, 7u, 23u, 64u, 128u}) {
        struct thor_pad_parser p; thor_pad_parser_init(&p);
        std::vector<std::vector<uint8_t>> got;
        uint8_t out[THOR_PAD_MAX_FRAME];
        for (size_t i = 0; i < stream.size(); i += chunk) {
            for (size_t j = i; j < i + chunk && j < stream.size(); ++j) {
                thor_pad_push(&p, stream[j]);
                for (unsigned n; (n = thor_pad_next(&p, out)) != 0;) got.push_back(std::vector<uint8_t>(out, out + n));
            }
        }
        CHECK(got == ref && p.cksum == 0 && p.junk == 0 && p.frames == 200);
    }
    // Garbage, false headers, bad checksums, over-long lengths, lost bytes between good frames: every good frame comes out.
    for (unsigned trial = 0; trial < 300; ++trial) {
        std::vector<uint8_t> s;
        std::vector<std::vector<uint8_t>> want;
        unsigned bad = 0;
        for (unsigned i = 0; i < 30; ++i) {
            unsigned kind = rnd() % 5;   // 0 garbage, 1 half header, 2 corrupted copy, 3 over-long length, 5 none (lost bytes: below)
            if (kind == 4) kind = 5;
            uint8_t pl[14]; for (auto &b : pl) b = (uint8_t)rnd();
            std::vector<uint8_t> f = status_frame((uint8_t)i, pl);
            if (kind == 0) {for (unsigned g = rnd() % 9; g; --g) s.push_back((uint8_t)rnd());}
            if (kind == 1) {s.push_back(0xa5); s.push_back(0xd3);}                                   // half a header
            if (kind == 2) {std::vector<uint8_t> c = f; c[8 + rnd() % 14] ^= 1u << (rnd() % 8); s.insert(s.end(), c.begin(), c.end()); ++bad;}
            if (kind == 3) {const uint8_t h[] = {0xa5, 0xd3, 0x5a, 0x3d, 0x00, 0x02, 0xff, 0x7f}; s.insert(s.end(), h, h + 8);}   // len 32767
            s.insert(s.end(), f.begin(), f.end());
            want.push_back(f);
        }
        struct thor_pad_parser p; thor_pad_parser_init(&p);
        std::vector<std::vector<uint8_t>> got;
        uint8_t out[THOR_PAD_MAX_FRAME];
        for (uint8_t b : s) {thor_pad_push(&p, b); for (unsigned n; (n = thor_pad_next(&p, out)) != 0;) got.push_back(std::vector<uint8_t>(out, out + n));}
        // A corrupted copy can, rarely, hide a good frame only if the parser waits on a long length; lengths are capped at 64, so no.
        CHECK(got.size() >= want.size());
        size_t j = 0;
        for (auto &g : got) if (j < want.size() && g == want[j]) ++j;
        if (j != want.size()) {printf("  trial %u: %zu of %zu recovered\n", trial, j, want.size()); CHECK(j == want.size()); break;}
        CHECK(got.size() == want.size());   // no false frame accepted (XOR collisions on random data are rare; seed fixed)
        (void)bad;
    }
    // Lost bytes (a frame one byte short, then a good frame): the short frame can swallow the next frame's first byte as its checksum and
    // pass the 8-bit XOR by chance (rsinput has the same exposure). Measured: over 20000 such events, the good frame after it comes out
    // in >= 99% and a false frame is accepted in <= 1%.
    {
        unsigned events = 0, recovered = 0, falsef = 0;
        for (unsigned trial = 0; trial < 20000; ++trial) {
            uint8_t pl[14]; for (auto &b : pl) b = (uint8_t)rnd();
            std::vector<uint8_t> a = status_frame(1, pl);
            for (auto &b : pl) b = (uint8_t)rnd();
            std::vector<uint8_t> good = status_frame(2, pl);
            a.erase(a.begin() + 4 + rnd() % 18);
            std::vector<uint8_t> s2 = a; s2.insert(s2.end(), good.begin(), good.end());
            for (auto &b : pl) b = (uint8_t)rnd();
            std::vector<uint8_t> tail = status_frame(3, pl); s2.insert(s2.end(), tail.begin(), tail.end());
            struct thor_pad_parser p; thor_pad_parser_init(&p);
            uint8_t out[THOR_PAD_MAX_FRAME];
            bool gotGood = false; unsigned nf = 0;
            for (uint8_t b : s2) {thor_pad_push(&p, b); for (unsigned n; (n = thor_pad_next(&p, out)) != 0;) {++nf; if (n == good.size() && !memcmp(out, good.data(), n)) gotGood = true;}}
            ++events; recovered += gotGood; falsef += nf - (gotGood ? 1u : 0u) - 1u;   // the tail frame always comes out
        }
        CHECK(recovered * 100 >= events * 99 && falsef * 100 <= events);
        printf("parser: lost-byte resync %u/%u good frames recovered, %u false frames\n", recovered, events, falsef);
    }
    // Each header byte is checked: a frame with any one header byte changed (checksum still right) is not accepted.
    for (unsigned hb = 0; hb < 4; ++hb) {
        uint8_t pl[14] = {1, 2, 3}; std::vector<uint8_t> f = status_frame(7, pl); f[hb] ^= 0x01;
        struct thor_pad_parser p; thor_pad_parser_init(&p);
        uint8_t out[THOR_PAD_MAX_FRAME]; unsigned nf = 0;
        for (uint8_t b : f) {thor_pad_push(&p, b); while (thor_pad_next(&p, out)) ++nf;}
        CHECK(nf == 0);
    }
    // A bad checksum is counted; an over-long length is counted.
    {
        struct thor_pad_parser p; thor_pad_parser_init(&p);
        uint8_t pl[14] = {0}; std::vector<uint8_t> f = status_frame(1, pl); f.back() ^= 0x55;
        uint8_t out[THOR_PAD_MAX_FRAME];
        for (uint8_t b : f) {thor_pad_push(&p, b); while (thor_pad_next(&p, out)) {}}
        CHECK(p.cksum == 1 && p.frames == 0);
        const uint8_t h[] = {0xa5, 0xd3, 0x5a, 0x3d, 0x00, 0x02, 0x41, 0x00};   // len 65
        for (uint8_t b : h) {thor_pad_push(&p, b); while (thor_pad_next(&p, out)) {}}
        CHECK(p.badlen == 1);
        // 64 is allowed (the version reply is 34).
        uint8_t big[64] = {0x02}; uint8_t bf[80]; const unsigned bn = thor_pad_build(2, 1, big, 64, bf);
        for (unsigned i = 0; i < bn; ++i) thor_pad_push(&p, bf[i]);
        CHECK(thor_pad_next(&p, out) == bn && bn == THOR_PAD_MAX_FRAME);
    }
    // The buffer never overflows when next() runs after every push.
    {
        struct thor_pad_parser p; thor_pad_parser_init(&p);
        uint8_t out[THOR_PAD_MAX_FRAME];
        unsigned maxn = 0;
        for (unsigned i = 0; i < 100000; ++i) {thor_pad_push(&p, (uint8_t)(i % 5 == 0 ? 0xa5 : rnd())); while (thor_pad_next(&p, out)) {} if (p.n > maxn) maxn = p.n;}
        CHECK(maxn < THOR_PAD_BUF);
    }
    printf("parser: 200-frame stream equal to rsinput_process_data at 7 chunk sizes; 300 garbage trials recover every frame\n");
}

// ---- decode ----
static void test_decode() {
    unsigned n = 0;
    for (unsigned t = 0; t < 200000; ++t) {
        uint8_t pl[14];
        for (auto &b : pl) b = (uint8_t)rnd();
        if (t < 64) {   // edges: 0, 0x8000, 0x7fff, 0xffff, 1552, 1553 in each field
            static const uint16_t e[] = {0, 0x8000, 0x7fff, 0xffff, 1552, 1553, 1408, 0xfa80};
            for (unsigned k = 0; k < 7; ++k) {pl[2 * k] = (uint8_t)e[(t + k) % 8]; pl[2 * k + 1] = (uint8_t)(e[(t + k) % 8] >> 8);}
        }
        std::vector<uint8_t> f = status_frame((uint8_t)t, pl);
        RefState r = {}; ref_status(f.data(), 14, &r);
        struct thor_pad_state s = {};
        CHECK(thor_pad_decode(f.data(), (unsigned)f.size(), &s) == 1);
        CHECK(s.buttons == r.keys && s.lt == r.z && s.rt == r.rz && s.lx == r.x && s.ly == r.y && s.rx == r.rx && s.ry == r.ry);
        ++n;
        if (failures) break;
    }
    // Idle sample from Armada EVIOCGABS (X -88 Y 88 RX 34 RY 15, triggers 0): the raw words are the negations, triggers raw 1552.
    {
        uint8_t pl[14] = {0, 0, 0x10, 0x06, 0x10, 0x06};
        const int16_t raw[4] = {88, -88, -34, -15};
        for (unsigned k = 0; k < 4; ++k) {pl[6 + 2 * k] = (uint8_t)raw[k]; pl[7 + 2 * k] = (uint8_t)((uint16_t)raw[k] >> 8);}
        std::vector<uint8_t> f = status_frame(9, pl);
        struct thor_pad_state s = {};
        CHECK(thor_pad_decode(f.data(), (unsigned)f.size(), &s) && s.lx == -88 && s.ly == 88 && s.rx == 34 && s.ry == 15 && s.lt == 0 && s.rt == 0);
    }
    // Not STATUS, short payload, wrong frame length: not decoded.
    {
        uint8_t pl[14] = {0}; uint8_t f[40];
        unsigned len = thor_pad_build(0, 1, pl, 14, f);
        struct thor_pad_state s = {};
        CHECK(!thor_pad_decode(f, len, &s));
        len = thor_pad_build(0, 2, pl, 13, f);
        CHECK(!thor_pad_decode(f, len, &s));
        len = thor_pad_build(0, 2, pl, 14, f);
        CHECK(!thor_pad_decode(f, len - 1, &s) && thor_pad_decode(f, len, &s));
    }
    printf("decode: %u STATUS payloads equal to handle_cmd_status (Thor parameters); Armada idle sample X -88 Y 88 RX 34 RY 15\n", n);
}

// ---- hid ----
struct HidElem {unsigned page, usage, bits, report_off; int lmin, lmax; unsigned flags; bool in_gamepad;};
static bool parse_descriptor(const uint8_t *d, unsigned n, std::vector<HidElem> &out, unsigned &report_bits, unsigned &report_id) {
    unsigned page = 0, size = 0, count = 0, umin = 0, umax = 0; int lmin = 0, lmax = 0;
    std::vector<unsigned> usages; std::vector<unsigned> coll; int depth = 0; bool gp = false;
    report_bits = 0; report_id = 0;
    for (unsigned i = 0; i < n;) {
        const uint8_t pfx = d[i]; const unsigned sz = (pfx & 3) == 3 ? 4 : (pfx & 3);
        if (i + 1 + sz > n) return false;
        uint32_t v = 0; for (unsigned k = 0; k < sz; ++k) v |= (uint32_t)d[i + 1 + k] << (8 * k);
        int32_t sv = sz == 1 ? (int8_t)v : sz == 2 ? (int16_t)v : (int32_t)v;
        const uint8_t tag = pfx & 0xfc;
        switch (tag) {
        case 0x04: page = v; break;
        case 0x14: lmin = sv; break;
        case 0x24: lmax = sz == 1 && !(v & 0x80) ? (int)v : sv; if (sz == 1 && (v & 0x80)) lmax = (int)v; if (sz == 2 && v == 0x00ff) lmax = 255; break;
        case 0x74: size = v; break;
        case 0x94: count = v; break;
        case 0x84: report_id = v; break;
        case 0x08: usages.push_back(sz == 4 ? v : (page << 16) | v); break;
        case 0x18: umin = sz == 4 ? v : (page << 16) | v; break;
        case 0x28: umax = sz == 4 ? v : (page << 16) | v; for (unsigned u = umin; u <= umax; ++u) usages.push_back(u); break;
        case 0xa0: coll.push_back(usages.empty() ? 0 : usages[0]); if (!usages.empty() && usages[0] == 0x10005) gp = true; usages.clear(); ++depth; break;
        case 0xc0: --depth; coll.pop_back(); break;
        case 0x80:
            for (unsigned c = 0; c < count; ++c) {
                if (!(v & 1)) {
                    unsigned u = usages.empty() ? 0 : usages[c < usages.size() ? c : usages.size() - 1];
                    out.push_back({u >> 16, u & 0xffff, size, report_bits, lmin, lmax, v, gp && depth > 0});
                }
                report_bits += size;
            }
            usages.clear(); break;
        default: break;
        }
        i += 1 + sz;
    }
    return depth == 0;
}
static void test_hid() {
    std::vector<HidElem> el; unsigned bits = 0, id = 0;
    CHECK(parse_descriptor(thor_pad_hid_descriptor, sizeof thor_pad_hid_descriptor, el, bits, id));
    CHECK(bits == 8 * (THOR_PAD_HID_LEN - 1) && id == THOR_PAD_HID_ID);
    auto find = [&](unsigned page, unsigned usage) -> const HidElem * {for (auto &e : el) if (e.page == page && e.usage == usage) return &e; return nullptr;};
    for (auto &e : el) CHECK(e.in_gamepad && !(e.flags & 4) && (e.flags & 2));   // inside Game Pad, absolute, variable
    for (unsigned b = 1; b <= 16; ++b) CHECK(find(9, b) != nullptr);
    for (unsigned u = 0x90; u <= 0x93; ++u) CHECK(find(1, u) && find(1, u)->bits == 1);
    for (unsigned u : {0x30u, 0x31u, 0x32u, 0x35u}) CHECK(find(1, u) && find(1, u)->bits == 16 && find(1, u)->lmin == -1408 && find(1, u)->lmax == 1408);
    CHECK(find(0x0c, 0x223) != nullptr);
    CHECK(find(9, 7)->bits == 8 && find(9, 8)->bits == 8 && find(9, 7)->lmax == 255);
    // Element bit offsets match thor_pad_hid_report's layout.
    struct {unsigned page, usage, off;} at[] = {{9, 1, 0}, {9, 6, 5}, {9, 9, 6}, {9, 10, 7}, {9, 13, 10}, {9, 14, 11}, {9, 15, 12}, {9, 16, 13},
                                                {9, 7, 16}, {9, 8, 24}, {1, 0x90, 32}, {1, 0x91, 33}, {1, 0x92, 34}, {1, 0x93, 35}, {0x0c, 0x223, 40},
                                                {1, 0x30, 48}, {1, 0x31, 64}, {1, 0x32, 80}, {1, 0x35, 96}};
    for (auto &a : at) CHECK(find(a.page, a.usage) && find(a.page, a.usage)->report_off == a.off);
    // Extended-controller capability (IOHIDEventDriver checkGameControllerElement + GAME_CONTROLLER_EXTENDED_MASK).
    uint32_t cap = 0;
    for (auto &e : el) {
        if (e.page == 1 && (e.usage == 0x30 || e.usage == 0x31 || e.usage == 0x32 || e.usage == 0x35)) cap |= 1u << (e.usage - 0x30 + 12);
        if (e.page == 1 && e.usage >= 0x90 && e.usage <= 0x93) cap |= 1u << (e.usage - 0x90 + 8);
        if (e.page == 9 && e.usage >= 1 && e.usage <= 14) cap |= 1u << (e.usage - 1);
    }
    CHECK((cap & (0x000270C0u | 0x00000F3Fu)) == (0x000270C0u | 0x00000F3Fu));
    // Report mapping per MCU bit.
    struct {unsigned bit; unsigned byte, mask;} map[] = {
        {THOR_PAD_B_SOUTH, 1, 0x01}, {THOR_PAD_B_EAST, 1, 0x02}, {THOR_PAD_B_WEST, 1, 0x04}, {THOR_PAD_B_NORTH, 1, 0x08}, {THOR_PAD_B_TL, 1, 0x10},
        {THOR_PAD_B_TR, 1, 0x20}, {THOR_PAD_B_THUMBL, 1, 0x40}, {THOR_PAD_B_THUMBR, 1, 0x80}, {THOR_PAD_B_SELECT, 2, 0x04},
        {THOR_PAD_B_START, 2, 0x08}, {THOR_PAD_B_BACK, 2, 0x10}, {THOR_PAD_B_UP, 5, 0x01}, {THOR_PAD_B_DOWN, 5, 0x02},
        {THOR_PAD_B_RIGHT, 5, 0x04}, {THOR_PAD_B_LEFT, 5, 0x08}, {THOR_PAD_B_MODE, 6, 0x01}};
    for (auto &m : map) {
        struct thor_pad_state s = {(uint16_t)(1u << m.bit), 0, 0, 0, 0, 0, 0};
        uint8_t r[THOR_PAD_HID_LEN]; thor_pad_hid_report(&s, r);
        for (unsigned b = 1; b < 7; ++b) CHECK(r[b] == (b == m.byte ? m.mask : 0u));
    }
    {
        struct thor_pad_state s = {0xffff, 1552, -5, -3000, 3000, -1408, 1408};
        uint8_t r[THOR_PAD_HID_LEN]; thor_pad_hid_report(&s, r);
        CHECK(r[0] == 1 && r[1] == 0xff && r[2] == 0x1c && r[3] == 255 && r[4] == 0 && r[5] == 0x0f && r[6] == 1);
        CHECK((int16_t)(r[7] | r[8] << 8) == -1408 && (int16_t)(r[9] | r[10] << 8) == 1408 && (int16_t)(r[11] | r[12] << 8) == -1408 &&
              (int16_t)(r[13] | r[14] << 8) == 1408);
    }
    for (int v = -3000; v <= 3000; ++v) {
        const unsigned t = thor_pad_trigger8(v);
        CHECK(t == (v <= 0 ? 0u : v >= 1552 ? 255u : (unsigned)((v * 255 + 776) / 1552)));
    }
    CHECK(thor_pad_trigger8(776) == 128 && thor_pad_trigger8(1) == 0 && thor_pad_trigger8(1551) == 255);
    printf("hid: descriptor %zu B, report 1 %u B, %zu elements all in Game Pad; extended capability; 16 MCU bits mapped\n",
           sizeof thor_pad_hid_descriptor, THOR_PAD_HID_LEN, el.size());
}

// ---- line bursts ----
static void test_line() {
    // 115200 8N1: 23-byte frame = 230 bits ~ 1997 us, one every 6000 us; the line is low at the start bits and zero data bits.
    struct thor_pad_burst b; thor_pad_burst_init(&b);
    for (uint32_t t = 0; t < 50000; t += 3) {   // a sample every 3 us
        const uint32_t ph = t % 6000;
        unsigned level = 1;
        if (ph < 1997) {const uint32_t bit = ph * 115200 / 1000000; level = bit % 10 == 0 ? 0 : (bit % 3) ? 1 : 0;}
        thor_pad_burst_sample(&b, level, t);
    }
    // The frame under way at t = 0 is not a burst (no idle high seen before it); frames at 6000 .. 48000 are.
    CHECK(b.bursts == 8 && b.min_gap_us >= 5990 && b.min_gap_us <= 6010 && b.low > 0 && b.first_us == 6000);
    thor_pad_burst_init(&b);
    for (uint32_t t = 0; t < 50000; t += 3) thor_pad_burst_sample(&b, 1, t);
    CHECK(b.bursts == 0 && b.low == 0);
    thor_pad_burst_init(&b);
    for (uint32_t t = 0; t < 50000; t += 3) thor_pad_burst_sample(&b, 0, t);
    CHECK(b.bursts == 0 && b.low == b.samples);   // stuck low: no burst (never idle high first)
    printf("line: 50 ms of 166 Hz frames -> 8 bursts after the first idle, gap 6000 us; idle high 0; stuck low 0 bursts\n");
}

// ---- rate ----
static void test_rate() {
    struct thor_pad_rate r; thor_pad_rate_init(&r);
    thor_pad_rate_tick(&r, 500, 0);
    CHECK(!r.started);
    for (uint32_t t = 1234; t < 6000; t += 6) thor_pad_rate_tick(&r, t, 1);
    thor_pad_rate_tick(&r, 7100, 0);   // 6000..6999 had none
    CHECK(r.full == 5 && r.max == 167 && r.min == 0);
    thor_pad_rate_init(&r);
    for (uint32_t t = 100; t < 10100; t += 6) thor_pad_rate_tick(&r, t, 1);
    CHECK(r.full == 9 && r.min >= 166 && r.max <= 167);
    printf("rate: 6 ms frames -> 166..167 per full second, empty seconds count 0\n");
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
        for (const char *name : {"THOR_PAD_S_FMT,", "THOR_PAD_P_FMT,", "THOR_PAD_K_FMT,", "THOR_PAD_E_FMT,", "THOR_PAD_G_FMT,", "THOR_PAD_B_FMT,",
                                 "THOR_PAD_Q_FMT,", "THOR_PAD_HEX_HEAD,", "THOR_PAD_HEX_ITEM,", "THOR_PAD_V_FMT,", "THOR_PAD_X_FMT,", "THOR_PAD_D_FMT,",
                                 "THOR_PAD_EV_HEAD,", "THOR_PAD_EV_ITEM,", "THOR_PAD_H_FMT,", "THOR_PAD_R_FMT,", "THOR_PAD_RCG_FMT,", "THOR_PAD_T_FMT,"}) {
            unsigned count = 0;
            for (const char *p = strstr(text, name); p; p = strstr(p + 1, name)) ++count;
            if (count != 1) printf("  %s used %u times in BootLog.c\n", name, count);
            CHECK(count == 1);
        }
        CHECK(strstr(text, "{\"thor pad\", LogPower}") != nullptr && strstr(text, "#include \"ThorPad.h\"") != nullptr);
        const char *tags = strstr(text, "log_tags[] = {");
        const char *mine = tags ? strstr(tags, "{\"thor pad\"") : nullptr;
        CHECK(mine != nullptr);
        for (const char *p = tags; p && mine && p < mine;) {
            p = strstr(p, "{\"");
            if (!p || p >= mine) break;
            const char *e = strchr(p + 2, '"');
            CHECK(strncmp("thor pad", p + 2, (size_t)(e - (p + 2))) != 0);
            p = e;
        }
    }
    char row[2048];
    const unsigned U = 0xffffffffu;
    const int I = (int)0x80000000u;
    int w[15] = {};
    w[0] = snprintf(row, sizeof row, THOR_PAD_S_FMT, U, I, U, I, U, U, U, U, U, U);
    w[1] = snprintf(row, sizeof row, THOR_PAD_P_FMT, 99u, U, U, U, U, U, U, 99u, U, U, U, U, U, U);
    w[2] = snprintf(row, sizeof row, THOR_PAD_K_FMT, U, U, U, U, U, U, U, U, U, U);
    w[13] = snprintf(row, sizeof row, THOR_PAD_RCG_FMT, U, U, U, U, U, U, U, U, U, U, U, U, U);
    w[14] = snprintf(row, sizeof row, THOR_PAD_T_FMT, U, U, U, U, U, U, U, U, U, U);
    w[3] = snprintf(row, sizeof row, THOR_PAD_E_FMT, U, U, U, U, U, U, U, U, U, U, U);
    w[4] = snprintf(row, sizeof row, THOR_PAD_G_FMT, U, U, U, U, U, U, U, U, U, U);
    w[5] = snprintf(row, sizeof row, THOR_PAD_B_FMT, U, U, U, U, U, U, U, U, U, U, U, U, U, U);
    w[6] = snprintf(row, sizeof row, THOR_PAD_Q_FMT, U, U, U, U, U, U, U, U, U, U, U, U);
    int n = snprintf(row, sizeof row, THOR_PAD_HEX_HEAD, "F0", U, U);
    for (unsigned i = 0; i < THOR_PAD_KEEP_BYTES; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_PAD_HEX_ITEM, 0xffu);
    w[7] = n;
    char text[THOR_PAD_VER_BYTES + 1]; memset(text, 'x', THOR_PAD_VER_BYTES); text[THOR_PAD_VER_BYTES] = 0;
    w[8] = snprintf(row, sizeof row, THOR_PAD_V_FMT, U, text);
    w[9] = snprintf(row, sizeof row, THOR_PAD_X_FMT, U, U, I, I, U, U, U, U);
    const int S = -32768;   // int16 axes, 16-bit button words
    w[10] = snprintf(row, sizeof row, THOR_PAD_D_FMT, 0xffffu, 0xffffu, U, S, S, S, S, S, S, S, S, S, S, S, S, S, S, S, S, S, S);
    n = snprintf(row, sizeof row, THOR_PAD_EV_HEAD, U);
    for (unsigned i = 0; i < THOR_PAD_EVENTS; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_PAD_EV_ITEM, U, U);
    w[11] = n;
    w[12] = snprintf(row, sizeof row, THOR_PAD_H_FMT, I, U, U, U, U);
    CHECK(snprintf(row, sizeof row, THOR_PAD_R_FMT, U, U, U, U, U) < 239);
    int worst = 0; unsigned wi = 0;
    static const char *names[15] = {"S", "P", "K", "E", "G", "B", "Q", "hex", "V", "X", "D", "EV", "H", "RCG", "T"};
    for (unsigned i = 0; i < 15; ++i) {CHECK(w[i] > 0 && w[i] + 1 < 240); if (w[i] > worst) {worst = w[i]; wi = i;}}
    printf("rows:");
    for (unsigned i = 0; i < 15; ++i) printf(" %s %d", names[i], w[i]);
    printf(" chars worst; overall worst %d (%s), limit 239 + newline\n", worst, names[wi]);
}

static void test_layout() {
    CHECK(TP_WORDS_USED <= THOR_PAD_WORDS);
    CHECK(TP_VOTE0 == TP_PIN + 24 && TP_RCG1 == TP_RCG0 + 6 && TP_CM == TP_FR + 40 + 1 && TP_TX_T == TP_VTXT + 12);
    printf("layout: %u words used of %u\n", (unsigned)TP_WORDS_USED, THOR_PAD_WORDS);
}

// ---- thor-pad=4 ----
// The owner's table, typed out again: MCU bit, position, printed label; expected Xbox button (0 A, 1 B, 2 X, 3 Y) by label and by position.
static void test_face_table() {
    static const struct {unsigned bit; char pos, label; unsigned by_label, by_position;} t[4] = {
        {4, 'T', 'X', 2, 3}, {5, 'L', 'Y', 3, 2}, {6, 'R', 'A', 0, 1}, {7, 'B', 'B', 1, 0}};
    for (auto &e : t) {
        CHECK("ABXY"[e.by_label] == e.label);          // by label: the printed letter acts
        CHECK("BRLT"[e.by_position] == e.pos);         // by position: Xbox has A bottom, B right, X left, Y top
        thor_pad_state s = {}; s.buttons = (uint16_t)(1u << e.bit);
        for (unsigned ctl = 0; ctl < 2; ++ctl) {
            uint8_t r[THOR_PAD_XBOX_LEN];
            thor_pad_xbox_report(&s, ctl, r);
            CHECK(r[2] == 0 && r[3] == 0x10u << (ctl ? e.by_position : e.by_label));
        }
    }
    for (unsigned b = 0; b < 16; ++b) for (unsigned ctl = 0; ctl < 2; ++ctl) CHECK(__builtin_popcount(thor_pad_face(b << 4, ctl)) == __builtin_popcount(b));
}
static void test_xbox() {
    std::vector<HidElem> el; unsigned bits = 0, id = 0;
    CHECK(parse_descriptor(thor_pad_xbox_descriptor, sizeof thor_pad_xbox_descriptor, el, bits, id));
    CHECK(bits == 8 * THOR_PAD_XBOX_LEN && id == 0);
    static const struct {unsigned bit, byte, mask;} m[] = {{0, 2, 1}, {1, 2, 2}, {2, 2, 4}, {3, 2, 8}, {11, 2, 16}, {10, 2, 32}, {12, 2, 64}, {13, 2, 128},
                                                         {8, 3, 1}, {9, 3, 2}, {14, 3, 4}, {15, 3, 0}};
    for (auto &e : m) {
        thor_pad_state s = {}; s.buttons = (uint16_t)(1u << e.bit);
        uint8_t r[THOR_PAD_XBOX_LEN]; memset(r, 0xee, sizeof r);
        thor_pad_xbox_report(&s, 0, r);
        for (unsigned i = 0; i < THOR_PAD_XBOX_LEN; ++i) CHECK(r[i] == (i == 1 ? 20u : i == e.byte ? e.mask : 0u));
    }
    const thor_pad_state s = {0, 1552, 0, 1408, -1408, -2000, 1408};   // left stick right and up, right stick left and down
    uint8_t r[THOR_PAD_XBOX_LEN];
    thor_pad_xbox_report(&s, 0, r);
    auto ax = [&](unsigned i) {return (int16_t)(r[i] | r[i + 1] << 8);};
    CHECK(r[4] == 255 && r[5] == 0 && ax(6) == 32767 && ax(8) == 32767 && ax(10) == -32767 && ax(12) == -32767);
}
// What macOS 27.3 reads from this report: XboxGamepadHIDServicePlugin, Xbox360GamepadHIDServicePlugin (disassembly at 0x28f0): report ID 0, at least
// 20 bytes, 16-bit LE at 2: bit 0 up, 1 down, 4 menu, 5 options, 6 L3, 7 R3, 8 L1, 9 R1, 10 home, 12 A, 13 B, 14 X, 15 Y; LT 4, RT 5; int16 at 6.
static void test_macos_reads() {
    static const struct {unsigned mcu, bit;} m[] = {{0, 0}, {1, 1}, {11, 4}, {10, 5}, {12, 6}, {13, 7}, {8, 8}, {9, 9}, {14, 10}};
    static const unsigned face[2][4] = {{14, 15, 12, 13}, {15, 14, 13, 12}};   // MCU bits 4..7 by label, by position
    CHECK(THOR_PAD_XBOX_LEN > 0x13u);
    for (unsigned ctl = 0; ctl < 2; ++ctl) {
        auto word = [&](unsigned bit) {
            thor_pad_state s = {}; s.buttons = (uint16_t)(1u << bit);
            uint8_t r[THOR_PAD_XBOX_LEN];
            thor_pad_xbox_report(&s, ctl, r);
            return (unsigned)(r[2] | r[3] << 8);
        };
        for (auto &e : m) CHECK(word(e.mcu) == 1u << e.bit);
        for (unsigned i = 0; i < 4; ++i) CHECK(word(4 + i) == 1u << face[ctl][i]);
    }
}
static void test_rumble() {
    const uint8_t good[8] = {0, 8, 0, 0xff, 0x40, 0, 0, 0};
    uint8_t low = 0, high = 0;
    CHECK(thor_pad_rumble_of(good, 8, &low, &high) == 1 && low == 0xff && high == 0x40);
    for (unsigned i = 0; i < 3; ++i) {uint8_t b[8]; memcpy(b, good, 8); b[i] ^= 1; CHECK(!thor_pad_rumble_of(b, 8, &low, &high));}
    CHECK(!thor_pad_rumble_of(good, 7, &low, &high) && !thor_pad_rumble_of(good, 3, &low, &high));
    CHECK(low == 0xff && high == 0x40);
}
static void test_gate() {
    CHECK(THOR_PAD_CTL_DEFAULT == 0u && thor_pad_face(1u << THOR_PAD_B_SOUTH, THOR_PAD_CTL_DEFAULT) == 2u && thor_pad_face(1u << THOR_PAD_B_EAST, THOR_PAD_CTL_DEFAULT) == 1u &&
          thor_pad_face(1u << THOR_PAD_B_WEST, THOR_PAD_CTL_DEFAULT) == 8u && thor_pad_face(1u << THOR_PAD_B_NORTH, THOR_PAD_CTL_DEFAULT) == 4u);   // at start as printed: bottom B, right A, left Y, top X
    CHECK(thor_pad_ctl_ok(0) && thor_pad_ctl_ok(3) && !thor_pad_ctl_ok(4) && !thor_pad_ctl_ok(-1));
    CHECK(thor_pad_ctl_now(3, 1000, 2999) == 3 && thor_pad_ctl_now(3, 1000, 3000) == 1);   // the lease ends, the layout stays
    CHECK(thor_pad_ctl_now(1, 0, 900000) == 1 && thor_pad_ctl_now(2, 0xffffff00u, 0x100u) == 2);
    thor_pad_gate g = {0, 0};
    thor_pad_state a = {}; a.buttons = 0x40; a.lx = 700;
    thor_pad_state up = {}; up.lx = 700;
    CHECK(thor_pad_gate_step(&g, 0, &a).buttons == 0x40);
    CHECK(thor_pad_gate_step(&g, 2, &a).buttons == 0 && thor_pad_gate_step(&g, 2, &up).lx == 0);   // desktop: buttons and sticks idle
    CHECK(thor_pad_gate_step(&g, 2, &a).buttons == 0);
    CHECK(thor_pad_gate_step(&g, 0, &a).buttons == 0);                                          // back to games while A is held
    CHECK(thor_pad_gate_step(&g, 0, &up).lx == 700 && thor_pad_gate_step(&g, 0, &a).buttons == 0x40);
    CHECK(thor_pad_gate_step(&g, 1, &a).buttons == 0);                                          // layout change while A is held
    thor_pad_state pulled = {}; pulled.lt = 1552;
    CHECK(thor_pad_gate_step(&g, 1, &pulled).lt == 0 && thor_pad_gate_step(&g, 1, &up).lx == 700 && thor_pad_gate_step(&g, 1, &pulled).lt == 1552);
    CHECK(sizeof(thor_pad_live) == 32);
}

int main() {
    test_face_table(); test_xbox(); test_macos_reads(); test_gate();
    test_layout();
    test_rumble();
    test_tx();
    test_guard();
    test_clocks();
    test_parser();
    test_decode();
    test_hid();
    test_line();
    test_rate();
    test_rows();
    if (failures) {printf("ThorPadTests: %d FAILED\n", failures); return 1;}
    printf("ThorPadTests: all passed\n");
    return 0;
}
