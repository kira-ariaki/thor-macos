// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorSecond.h (ThorSecond.cpp, legacy-second=1, round T49 / B7a):
//   decide    absent or 0: silent (no row); 1 with the top display up (stage 10, phase 4, register 1) and no thor-bdisp: runs; every
//             refusal sets its bit, thor-bdisp of any value (even 7/8, even with every other input right) refuses; against an independent
//             rule over a grid of inputs;
//   apply     every event lands in its own words, nothing else moves; the hash tracks first / changes;
//   rows      off: nothing; refused: one row naming why; started: S + [swap2 stats] + H + C; worst cases under 240; non-printable client
//             names are masked;
//   sources   (with --root <board> [--gop <GopFramebuffer>]) BootLog.c includes the header with BL_SN, calls thor_second_rows after
//             thor_bmem_rows, "thor second" is in log_tags; LegacyDisplayProbe.cpp returns false for the second object before its panic
//             and calls thor_second_probe only on the stage-10 path; the build compiles ThorSecond; the GOP header's NLS_* buffer
//             constants and event codes equal THOR_SECOND_*; NativeLegacyDisplay.cpp (after the board patch 0004) gates the six fatal
//             spots with the nls_* predicates.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorSecondTests.cpp -o thorsecond-tests && ./thorsecond-tests [--root <board>] [--gop <dir>]
#define THOR_SECOND_ROWS
#include <stdio.h>
#include "ThorSecond.h"
#include <string.h>
#include <string>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <vector>

static int failures, checks;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

static int ref_decide(int hasArg, uint32_t arg, int hasBdisp, uint32_t bdisp, uint32_t stage, uint32_t phase, uint32_t reg) {
    if (!hasArg) return 0;
    if (arg == 0) return 0;
    unsigned why = 0;
    why |= arg == 1 ? 0u : 1u;
    why |= (hasBdisp && bdisp && bdisp != 9u) ? 2u : 0u;   // T52: thor-bdisp=9 (round B7b) needs the second instance
    why |= stage == 10 ? 0u : 4u;
    why |= phase == 4 ? 0u : 8u;
    why |= reg == 1 ? 0u : 16u;
    if (why) return -(int)why;
    return 1;
}

static std::string rowsOut;
static size_t worst;
static void emit(void *, const char *row, unsigned size) {
    CHECK(strlen(row) + 1 < size);
    worst = std::max(worst, strlen(row));
    rowsOut += row; rowsOut += '\n';
}
static std::string read(const std::string &p) {std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str();}
static int count(const std::string &h, const std::string &n) {int c = 0; for (size_t at = h.find(n); at != std::string::npos; at = h.find(n, at + 1)) ++c; return c;}

// ---- T52: frame statistics (F / L rows) and raw rows (R) ----
static uint32_t ref_fnv_bytes(const std::vector<uint32_t> &b, uint32_t stride_words, uint32_t w, uint32_t h) {
    uint32_t f = 2166136261u;   // GopFramebuffer nls_fnv1a: bytes of each visible row, in memory order
    for (uint32_t y = 0; y < h; ++y) {
        const uint8_t *row = reinterpret_cast<const uint8_t *>(&b[(size_t)y * stride_words]);
        for (uint32_t x = 0; x < w * 4u; ++x) f = (f ^ row[x]) * 16777619u;
    }
    return f;
}
static void t52() {
    // slots: copies 1..16 their own entry, every 8th after into the 8-entry ring, nothing else
    {
        unsigned taken = 0, ring[THOR_SECOND_F_RING] = {};
        for (uint32_t n = 0; n <= 2000; ++n) {
            const int s = thor_second_f_slot(n);
            const int want = n == 0 ? -1 : n <= 16 ? (int)n - 1 : n % 8 == 0 ? (int)(16 + (n / 8) % 8) : -1;
            CHECK(s == want);
            if (s >= 16) {CHECK(s < (int)THOR_SECOND_F_LAST); ++ring[s - 16];}
            taken += s >= 0;
        }
        CHECK(taken == 16 + (2000 - 16) / 8 && THOR_SECOND_F_LAST == 24 && THOR_SECOND_F_ENTRIES == 25);
        for (unsigned r : ring) CHECK(r >= 30);
        // copies 17..23 take nothing, 24 the ring (the first every-8th past 16)
        for (uint32_t n = 17; n < 24; ++n) CHECK(thor_second_f_slot(n) == -1);
        CHECK(thor_second_f_slot(24) == 16 + 3);
    }
    // stats against an independent model on a known picture (1240 x 1080, stride 4992 words 1248)
    const uint32_t W = THOR_SECOND_WIDTH, H = THOR_SECOND_HEIGHT, SW = THOR_SECOND_STRIDE / 4u;
    std::vector<uint32_t> buf((size_t)SW * H + 16, 0xdeadbeefu);   // padding words poisoned: never read
    for (uint32_t y = 0; y < H; ++y) for (uint32_t x = 0; x < W; ++x) buf[(size_t)y * SW + x] = 0xff000000u;   // opaque black
    {
        uint32_t e[THOR_SECOND_F_WORDS] = {};
        CHECK(thor_second_f_stats(buf.data(), (uint64_t)buf.size() * 4u, THOR_SECOND_STRIDE, W, H, e));
        CHECK(e[TSF_LIT] == 0 && e[TSF_R] == 0 && e[TSF_G] == 0 && e[TSF_B] == 0 && e[TSF_C] == 0xff000000u && e[TSF_TL] == 0xff000000u);
        CHECK(e[TSF_FNV] == ref_fnv_bytes(buf, SW, W, H));
    }
    // a gradient with distinct corners; red = x & 255, green = y & 255, blue = 7 (BGRA word A R G B from the top byte down)
    for (uint32_t y = 0; y < H; ++y) for (uint32_t x = 0; x < W; ++x) buf[(size_t)y * SW + x] = 0xff000000u | (x & 255u) << 16 | (y & 255u) << 8 | 7u;
    buf[(size_t)32 * SW + 32] = 0xff112233u; buf[(size_t)32 * SW + (W - 33)] = 0xff445566u;
    buf[(size_t)(H - 33) * SW + 32] = 0xff778899u; buf[(size_t)(H - 33) * SW + (W - 33)] = 0xffaabbccu; buf[(size_t)540 * SW + 620] = 0xff010203u;
    {
        uint32_t e[THOR_SECOND_F_WORDS] = {};
        CHECK(thor_second_f_stats(buf.data(), (uint64_t)buf.size() * 4u, THOR_SECOND_STRIDE, W, H, e));
        CHECK(e[TSF_TL] == 0xff112233u && e[TSF_TR] == 0xff445566u && e[TSF_BL] == 0xff778899u && e[TSF_BR] == 0xffaabbccu && e[TSF_C] == 0xff010203u);
        // independent grid model (every 16th row and column)
        uint32_t mn[3] = {255, 255, 255}, mx[3] = {0, 0, 0}; uint64_t sum[3] = {0, 0, 0}; uint32_t cnt = 0, lit = 0;
        for (uint32_t y = 0; y < H; ++y) for (uint32_t x = 0; x < W; ++x) lit += (buf[(size_t)y * SW + x] & 0xffffffu) != 0;
        for (uint32_t y = 0; y < H; y += 16) for (uint32_t x = 0; x < W; x += 16) {
            const uint32_t p = buf[(size_t)y * SW + x]; const uint32_t c[3] = {p >> 16 & 255u, p >> 8 & 255u, p & 255u};
            for (int i = 0; i < 3; ++i) {mn[i] = std::min(mn[i], c[i]); mx[i] = std::max(mx[i], c[i]); sum[i] += c[i];} ++cnt;
        }
        CHECK(cnt == 78u * 68u && lit == e[TSF_LIT] && lit == W * H);
        for (int i = 0; i < 3; ++i) CHECK(e[TSF_R + i] == (mn[i] | mx[i] << 8 | (uint32_t)(sum[i] / cnt) << 16));
        // (32, 32) is a grid point (0xff112233: B 0x33); the other marked pixels are off the grid
        CHECK((e[TSF_B] & 0xffu) == 7u && ((e[TSF_B] >> 8) & 0xffu) == 0x33u && (e[TSF_R] & 0xffu) == 0u && ((e[TSF_R] >> 8) & 0xffu) == 240u);
        CHECK(e[TSF_FNV] == ref_fnv_bytes(buf, SW, W, H));
        // one pixel off the grid changes the hash and lit, not the grid stats
        uint32_t e2[THOR_SECOND_F_WORDS] = {};
        buf[(size_t)1 * SW + 1] = 0xff000000u;
        thor_second_f_stats(buf.data(), (uint64_t)buf.size() * 4u, THOR_SECOND_STRIDE, W, H, e2);
        CHECK(e2[TSF_FNV] != e[TSF_FNV] && e2[TSF_LIT] == e[TSF_LIT] - 1u && e2[TSF_R] == e[TSF_R] && e2[TSF_G] == e[TSF_G]);
    }
    // refusals: short buffer, bad stride, tiny picture -> 0 and zeroed stats, nothing read past the end
    {
        uint32_t e[THOR_SECOND_F_WORDS]; memset(e, 0xa5, sizeof e);
        CHECK(!thor_second_f_stats(buf.data(), (uint64_t)SW * 4u * (H - 1u) + W * 4u - 1u, THOR_SECOND_STRIDE, W, H, e) && e[TSF_FNV] == 0 && e[TSF_LIT] == 0);
        CHECK(thor_second_f_stats(buf.data(), (uint64_t)SW * 4u * (H - 1u) + W * 4u, THOR_SECOND_STRIDE, W, H, e));
        CHECK(!thor_second_f_stats(buf.data(), (uint64_t)buf.size() * 4u, W * 4u - 4u, W, H, e) && !thor_second_f_stats(buf.data(), (uint64_t)buf.size() * 4u, 4990u, W, H, e));
        CHECK(!thor_second_f_stats(nullptr, 1u << 30, THOR_SECOND_STRIDE, W, H, e) && !thor_second_f_stats(buf.data(), 1u << 30, 4u * 64u, 64u, 64u, e));
    }
    // raw rows: the first 4 only
    {
        volatile uint32_t q[THOR_SECOND_Q_WORDS] = {}, raw[THOR_SECOND_R_ENTRIES][THOR_SECOND_R_WORDS] = {};
        uint32_t w[THOR_SECOND_R_WORDS];
        for (uint32_t i = 0; i < 6; ++i) {for (uint32_t j = 0; j < THOR_SECOND_R_WORDS; ++j) w[j] = i * 100u + j; thor_second_raw(q, &raw[0][0], w);}
        CHECK(q[TSQ_RAWN] == 4 && raw[3][0] == 300 && raw[3][19] == 319 && raw[0][4] == 4);
        thor_second_raw(nullptr, &raw[0][0], w); thor_second_raw(q, nullptr, w); thor_second_raw(q, &raw[0][0], nullptr);
        CHECK(q[TSQ_RAWN] == 4);
    }
    // rows: 16 first + ring in copy order + L + 4 R; worst case under 240
    {
        static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec);
        for (uint32_t n = 1; n <= 200; ++n) {
            const int s = thor_second_f_slot(n); if (s < 0) continue;
            uint32_t e[THOR_SECOND_F_WORDS] = {}; e[TSF_N] = n; e[TSF_T] = 1000u + n; thor_second_f_put(&rec.f[s][0], e);
        }
        uint32_t l[THOR_SECOND_F_WORDS] = {}; l[TSF_N] = 4321; thor_second_f_put(&rec.f[THOR_SECOND_F_LAST][0], l); rec.q[TSQ_LASTN] = 1;
        uint32_t w[THOR_SECOND_R_WORDS] = {1, 540, 0, 4992}; thor_second_raw(rec.q, &rec.raw[0][0], w);
        rowsOut.clear(); worst = 0;
        thor_second_frame_rows(&rec.f[0][0], &rec.raw[0][0], rec.q, emit, nullptr);
        CHECK(count(rowsOut, "[thor second] F n=") == 24 && count(rowsOut, "[thor second] L n=4321 ") == 1 && count(rowsOut, " try=1") == 1 &&
              count(rowsOut, "[thor second] R n=1 row=540 off=0 st=4992 ") == 1);
        // ring order: the 8 newest every-8th copies (144..200 step 8), oldest first, after copy 16
        const size_t p16 = rowsOut.find("F n=16 "), p144 = rowsOut.find("F n=144 "), p200 = rowsOut.find("F n=200 ");
        CHECK(p16 != std::string::npos && p144 != std::string::npos && p200 != std::string::npos && p16 < p144 && p144 < p200 && rowsOut.find("F n=136 ") == std::string::npos);
        for (unsigned i = 0; i < THOR_SECOND_F_ENTRIES; ++i) for (unsigned j = 0; j < THOR_SECOND_F_WORDS; ++j) rec.f[i][j] = 0xffffffffu;
        for (unsigned i = 0; i < THOR_SECOND_R_ENTRIES; ++i) for (unsigned j = 0; j < THOR_SECOND_R_WORDS; ++j) rec.raw[i][j] = 0xffffffffu;
        rec.q[TSQ_RAWN] = 4; rec.q[TSQ_LASTN] = 0xffffffffu;
        rowsOut.clear(); worst = 0;
        thor_second_frame_rows(&rec.f[0][0], &rec.raw[0][0], rec.q, emit, nullptr);
        printf("frame rows (T52 F/L/R): worst %zu characters (limit 240)\n", worst);
        CHECK(worst < 239 && count(rowsOut, "[thor second] R ") == 4);
        // empty record: no row
        memset((void *)&rec, 0, sizeof rec); rowsOut.clear();
        thor_second_frame_rows(&rec.f[0][0], &rec.raw[0][0], rec.q, emit, nullptr);
        CHECK(rowsOut.empty());
        // the F row's fields come from the entry in order (r, g, b min/max/mean, five points, us)
        uint32_t e[THOR_SECOND_F_WORDS] = {7, 8, 0x1234abcd, 9, 1 | 2 << 8 | 3 << 16, 4 | 5 << 8 | 6 << 16, 10 | 11 << 8 | 12 << 16, 0xc, 0x71, 0x72, 0x73, 0x74, 55};
        thor_second_f_put(&rec.f[0][0], e); rowsOut.clear();
        thor_second_frame_rows(&rec.f[0][0], nullptr, nullptr, emit, nullptr);
        CHECK(rowsOut == "[thor second] F n=7 t=8 fnv=1234abcd lit=9 r=1/2/3 g=4/5/6 b=10/11/12 c=0000000c tl=00000071 tr=00000072 bl=00000073 br=00000074 us=55\n");
    }
    printf("thor-second T52: slots, stats vs model, refusals, raw rows, F/L/R rows\n");
}


// ---- T54: request rows (Q), load accounting ([thor load]), the damage ring the bottom-panel blit reads ----
static void t54(const std::string &root, const std::string &gop) {
    // request rows: the first 16 kept, numbered, the rest only counted; nulls ignored
    {
        static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec);
        uint32_t w[THOR_SECOND_RQ_WORDS];
        for (uint32_t i = 0; i < 20; ++i) {for (uint32_t j = 0; j < THOR_SECOND_RQ_WORDS; ++j) w[j] = i * 1000u + j; thor_second_request(&rec.rq[0][0], &rec.rq_n, w);}
        CHECK(rec.rq_n == 20 && rec.rq[0][TSR_N] == 1 && rec.rq[15][TSR_N] == 16 && rec.rq[15][TSR_VERDICT] == 15001u && rec.rq[0][23] == 23u);
        uint32_t past = 0; for (unsigned i = 0; i < TSL_WORDS; ++i) past |= rec.ld[i];   // nothing past the 16 kept rows
        CHECK(past == 0 && rec.ld_px == 0);
        thor_second_request(nullptr, &rec.rq_n, w); thor_second_request(&rec.rq[0][0], nullptr, w); thor_second_request(&rec.rq[0][0], &rec.rq_n, nullptr);
        CHECK(rec.rq_n == 20);
        // the Q row's fields in order, then QN
        static thor_second_rec r2; memset((void *)&r2, 0, sizeof r2);
        const uint32_t q[THOR_SECOND_RQ_WORDS] = {0, 0, 1, 0, 0, 1240, 1080, 0, 0, 1240, 1080, 0, 2, 0x15, 1240, 1080, 1, 1, 0, 100, 200, 300, 40, 0};
        thor_second_request(&r2.rq[0][0], &r2.rq_n, q);
        rowsOut.clear(); worst = 0;
        thor_second_load_rows(&r2.rq[0][0], r2.rq_n, nullptr, 0, 0, 0, emit, nullptr);
        CHECK(rowsOut == "[thor second] Q n=1 v=0 k=1 r0=0,0,1240,1080 r1=0,0,1240,1080 o=0/2/15 dims=1240x1080 dv=1 dc=1 sc=0 d=100,200,300,40\n"
                         "[thor second] QN n=1 kept=1\n");
        // worst case under 240
        for (unsigned i = 0; i < THOR_SECOND_RQ_KEEP; ++i) for (unsigned j = 0; j < THOR_SECOND_RQ_WORDS; ++j) r2.rq[i][j] = 0xffffffffu;
        uint32_t win[TSW_WORDS]; for (auto &x : win) x = 0xffffffffu;
        rowsOut.clear(); worst = 0;
        thor_second_load_rows(&r2.rq[0][0], 0xffffffffu, win, 0xffffffffu, 0xffffffffu, 0xffffffffu, emit, nullptr);
        printf("T54 rows (Q/QN/load): worst %zu characters (limit 240)\n", worst);
        CHECK(worst < 239 && count(rowsOut, "[thor second] Q n=") == 16 && count(rowsOut, "[thor load] S w=") == 1 && count(rowsOut, "[thor load] B w=") == 1);
        rowsOut.clear(); thor_second_load_rows(nullptr, 0, nullptr, 0, 0, 0, emit, nullptr); CHECK(rowsOut.empty());
        rowsOut.clear(); thor_second_load_rows(&r2.rq[0][0], 0, win, 0, 0, 0, emit, nullptr); CHECK(rowsOut.empty());   // no window closed yet
    }
    // load events: offered = accepted + refused by bucket; copies by kind; pixels / us summed; audit misses carried as a total
    {
        volatile uint32_t ld[TSL_WORDS] = {}; volatile uint64_t px = 0, us = 0;
        const uint32_t reasons[] = {0, 31, 34, 36, 37, 41, 44, 2, 5};
        for (uint32_t r : reasons) thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_VALIDATE, r == 0 || r == 5, r);
        CHECK(ld[TSL_OFF] == 9 && ld[TSL_ACC] == 2 && ld[TSL_R3] == 4 && ld[TSL_R4] == 2 && ld[TSL_RX] == 1);
        CHECK(ld[TSL_OFF] == ld[TSL_ACC] + ld[TSL_R3] + ld[TSL_R4] + ld[TSL_RX]);
        thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_COPY, 100, 0); thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_COPY, 100, 6);
        thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_COPY, 100, 6); thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_COPY, 100, 1);
        CHECK(ld[TSL_K0] == 1 && ld[TSL_K6] == 2 && ld[TSL_KO] == 1);
        thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_LOAD, 1339200, 1000 | 2ull << 32);
        thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_LOAD, 12000, 9);
        CHECK(px == 1351200u && us == 1009u && ld[TSL_MISS] == 0);   // the second event's miss total (0) replaces the first
        thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_LOAD, 1, 1 | 3ull << 32); CHECK(ld[TSL_MISS] == 3);
        thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_DAMAGE, 5, 1); thor_second_load_event(ld, &px, &us, THOR_SECOND_EV_DAMAGE, 5, 0);
        CHECK(ld[TSL_DIRTY] == 1);
        CHECK(thor_second_ref_bucket(30) == TSL_R3 && thor_second_ref_bucket(39) == TSL_R3 && thor_second_ref_bucket(40) == TSL_RX && thor_second_ref_bucket(41) == TSL_R4 &&
              thor_second_ref_bucket(45) == TSL_RX && thor_second_ref_bucket(3) == TSL_RX);
    }
    // windows: first tick starts, then one every >= 10 s with the deltas; a clock step back closes nothing; values clamp
    {
        static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec);
        uint64_t c[TSW_WORDS] = {};
        auto tick = [&](uint32_t t) {return thor_second_load_tick(rec.win_prev, rec.win, &rec.win_n, &rec.win_t, &rec.win_dt, c, t);};
        c[TSW_OFF] = 5; c[TSW_TOP] = 100;
        CHECK(!tick(30) && rec.win_n == 0 && rec.win_t == 30);
        c[TSW_OFF] = 25; c[TSW_TOP] = 160; c[TSW_PX] = 6000000000ull; c[TSW_MISS] = 2;
        CHECK(!tick(38) && rec.win_n == 0);
        CHECK(tick(40) && rec.win_n == 1 && rec.win[TSW_OFF] == 20 && rec.win[TSW_TOP] == 60 && rec.win_dt == 10 && rec.win_t == 40 &&
              rec.win[TSW_PX] == 0xffffffffu && rec.win[TSW_MISS] == 2);
        c[TSW_OFF] = 30;
        CHECK(!tick(45) && !tick(20) && tick(52) && rec.win_n == 2 && rec.win[TSW_OFF] == 5 && rec.win[TSW_TOP] == 0 && rec.win_dt == 12 && rec.win[TSW_MISS] == 2);
        // a counter that went down (record reset) gives 0, not a wrap
        c[TSW_OFF] = 1; CHECK(tick(62) && rec.win[TSW_OFF] == 0);
        // cum from the record words
        volatile uint32_t ld[TSL_WORDS] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
        uint64_t cc[TSW_WORDS];
        thor_second_load_cum(ld, 11, 12, 13, 14, 15, 16, cc);
        CHECK(cc[TSW_OFF] == 1 && cc[TSW_ACC] == 2 && cc[TSW_R3] == 3 && cc[TSW_R4] == 4 && cc[TSW_RX] == 5 && cc[TSW_DIRTY] == 6 && cc[TSW_MISS] == 7 &&
              cc[TSW_K0] == 8 && cc[TSW_K6] == 9 && cc[TSW_KO] == 10 && cc[TSW_PX] == 11 && cc[TSW_CUS] == 12 && cc[TSW_BLIT] == 13 && cc[TSW_BUS] == 14 &&
              cc[TSW_BKPX] == 15 && cc[TSW_TOP] == 16);
        // the row in field order
        uint32_t win[TSW_WORDS]; for (unsigned i = 0; i < TSW_WORDS; ++i) win[i] = 100 + i;
        rowsOut.clear(); thor_second_load_rows(nullptr, 0, win, 3, 120, 10, emit, nullptr);
        CHECK(rowsOut == "[thor load] S w=3 t=120s dt=10 off=100 acc=101 ref=102/103/104 px=105 cus=106 k0=107 k6=108 ko=109 dirty=110 miss=111\n"
                         "[thor load] B w=3 blit=112 bus=113 bkpx=114 top=115\n");
    }
    // the GOP side's request layout and event codes equal the board's
    if (!gop.empty()) {
        const std::string h = read(gop + "/NativeLegacySecond.h"), d = read(gop + "/NativeLegacyDisplay.cpp");
        const std::string mine = read(root.empty() ? "package/ThorSecond.h" : root + "/package/ThorSecond.h");
        CHECK(h.find("#define NLS_EV_REQUEST 14u") != std::string::npos && mine.find("#define THOR_SECOND_EV_REQUEST 14u") != std::string::npos);
        CHECK(h.find("#define NLS_EV_LOAD 15u") != std::string::npos && mine.find("#define THOR_SECOND_EV_LOAD 15u") != std::string::npos);
        CHECK(h.find("#define NLS_EV_DAMAGE 16u") != std::string::npos && mine.find("#define THOR_SECOND_EV_DAMAGE 16u") != std::string::npos);
        CHECK(h.find("#define NLS_Q_KEEP 16u") != std::string::npos && h.find("#define NLS_Q_WORDS 24u") != std::string::npos &&
              THOR_SECOND_RQ_KEEP == 16u && THOR_SECOND_RQ_WORDS == 24u && TSR_END == 23u);
        // nls_q_fill's word order: w[1] verdict, w[2] kind, w[3..6] rect0, w[7..10] rect1, w[11..13] options, w[14..15] dims, w[16] dv,
        // w[17] dirty, w[18] scaled, w[19..22] dirty region
        CHECK(h.find("w[0] = 0; w[1] = p->kind ? p->sub : 30u + p->sub; w[2] = p->kind;") != std::string::npos &&
              h.find("w[3 + i] = rect0[i]; w[7 + i] = rect1[i]; w[19 + i] = dirty ? dirty[i] : 0u;") != std::string::npos &&
              h.find("w[11] = options[0]; w[12] = options[1]; w[13] = options[2]; w[14] = dimw; w[15] = dimh; w[16] = (uint32_t)(dirty_valid != 0);") != std::string::npos &&
              h.find("w[17] = p->dirty; w[18] = p->scaled; w[23] = 0;") != std::string::npos);
        CHECK(TSR_VERDICT == 1 && TSR_KIND == 2 && TSR_R0 == 3 && TSR_R1 == 7 && TSR_OPT == 11 && TSR_DW == 14 && TSR_DH == 15 && TSR_DV == 16 && TSR_DIRTY == 17 &&
              TSR_SCALED == 18 && TSR_D == 19);
        // the damage the GOP side packs (nls_pack_rect) is what the board unpacks (x | y << 16 | w << 32 | h << 48), the full display equal
        CHECK(h.find("return (uint64_t)(r[0] & 0x7fffu) | (uint64_t)(r[1] & 0x7fffu) << 16 | (uint64_t)(r[2] & 0x7fffu) << 32 | (uint64_t)(r[3] & 0x7fffu) << 48;") != std::string::npos);
        // order in kickSecond: LOAD and DAMAGE before COPY (the board files the damage at the copy event); colorimetry 1 on the second only
        const size_t ks = d.find("__attribute__((noinline)) void kickSecond() {");
        const size_t ld = d.find("secondObserved(NLS_EV_LOAD,", ks), dm = d.find("secondObserved(NLS_EV_DAMAGE,", ks), cp = d.find("secondObserved(NLS_EV_COPY,stored,kind);", ks);
        CHECK(ks != std::string::npos && ld < dm && dm < cp && cp != std::string::npos);
        CHECK(h.find("static inline uint32_t nls_colorimetry(int secondary) {return secondary ? 1u : 16u;}") != std::string::npos &&
              count(d, "native_legacy_ioav_color(2,8,0,0,0,nls_colorimetry(secondary),") == 1 && count(d, "native_legacy_ioav_color(2,8,0,0,0,16,") == 0);
    }
    // ThorSecond.cpp files the damage of copy n into dmg[n % 64] before the copy count says n; BootLog closes windows and prints Q/load
    if (!root.empty()) {
        const std::string probe = read(root + "/package/ThorSecond.cpp"), log = read(root + "/package/BootLog.c");
        const size_t ce = probe.find("if (event == THOR_SECOND_EV_COPY) {      // T54"), ap = probe.find("thor_second_apply(rec->k, event, a, b);");
        CHECK(ce != std::string::npos && ce < ap && probe.find("rec->dmg[next % THOR_SECOND_DMG] =", ce) < probe.find("__atomic_thread_fence(__ATOMIC_RELEASE);", ce) &&
              probe.find("__atomic_thread_fence(__ATOMIC_RELEASE);", ce) < ap);
        CHECK(probe.find("if (event == THOR_SECOND_EV_REQUEST) {") < probe.find("if (event == THOR_SECOND_EV_SURFACE) {"));
        CHECK(log.find("thor_second_load_tick(thor_second_r->win_prev,") < log.find("thor_second_load_rows(&thor_second_r->rq[0][0],") &&
              log.find("thor_second_load_rows(&thor_second_r->rq[0][0],") != std::string::npos && log.find("{\"thor load\", LogPower}") != std::string::npos);
    }
    // the damage ring through the cpp's filing rule: copies with damage, one without (blank fill) -> the whole display
    {
        static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec);
        auto file = [&](uint64_t dmg, bool has) {
            if (has) rec.dmg_next = thor_second_dmg_clip(dmg) ? thor_second_dmg_clip(dmg) : THOR_SECOND_DMG_FULL;
            const uint32_t next = rec.k[TS_COPIES] + 1u;
            rec.dmg[next % THOR_SECOND_DMG] = rec.dmg_next ? rec.dmg_next : THOR_SECOND_DMG_FULL; rec.dmg_next = 0;
            rec.k[TS_COPIES] = next;
        };
        file(1ull | 2ull << 16 | 3ull << 32 | 4ull << 48, true); file(0, false); file(10ull | 10ull << 16 | 5ull << 32 | 5ull << 48, true);
        CHECK(rec.dmg[1] == (1ull | 2ull << 16 | 3ull << 32 | 4ull << 48) && rec.dmg[2] == THOR_SECOND_DMG_FULL && rec.dmg[3] == (10ull | 10ull << 16 | 5ull << 32 | 5ull << 48));
        CHECK(thor_second_dmg_since(rec.dmg, 2, 3, 3) == rec.dmg[3] && thor_second_dmg_since(rec.dmg, 1, 3, 3) == THOR_SECOND_DMG_FULL);
        // more copies than the ring holds since the last blit, or a writer that lapped it meanwhile: the whole display
        uint64_t small[THOR_SECOND_DMG]; for (auto &x : small) x = 1ull | 1ull << 16 | 1ull << 32 | 1ull << 48;
        CHECK(thor_second_dmg_since(small, 2, 2 + THOR_SECOND_DMG, 2 + THOR_SECOND_DMG) == small[0] &&
              thor_second_dmg_since(small, 2, 3 + THOR_SECOND_DMG, 3 + THOR_SECOND_DMG) == THOR_SECOND_DMG_FULL &&
              thor_second_dmg_since(rec.dmg, 2, 3 + THOR_SECOND_DMG, 3 + THOR_SECOND_DMG) == THOR_SECOND_DMG_FULL &&
              thor_second_dmg_since(rec.dmg, 2, 3, 3 + THOR_SECOND_DMG) == THOR_SECOND_DMG_FULL);
        CHECK(sizeof(thor_second_rec) < 8192);   // IOMallocZero'd; no __DATA
    }
    printf("thor-second T54: request rows, load events and windows, rows, GOP layout, damage ring\n");
}

int main(int argc, char **argv) {
    std::string root, gop;
    for (int i = 1; i + 1 < argc; ++i) {if (!strcmp(argv[i], "--root")) root = argv[i + 1]; if (!strcmp(argv[i], "--gop")) gop = argv[i + 1];}
    // decide
    const uint32_t vals[] = {0, 1, 2, 3, 4, 7, 8, 9, 10, 11, 0xffffffffu};
    for (int ha = 0; ha < 2; ++ha) for (uint32_t a : vals) for (int hb = 0; hb < 2; ++hb) for (uint32_t b : vals)
        for (uint32_t st : vals) for (uint32_t ph : {0u, 3u, 4u, 5u}) for (uint32_t rg : {0u, 1u, 2u})
            CHECK(thor_second_decide(ha, a, hb, b, st, ph, rg) == ref_decide(ha, a, hb, b, st, ph, rg));
    CHECK(thor_second_decide(1, 1, 0, 0, 10, 4, 1) == 1);
    CHECK(thor_second_decide(0, 0, 1, 7, 10, 4, 1) == 0 && thor_second_decide(1, 0, 1, 7, 0, 0, 0) == 0);
    for (uint32_t b = 1; b <= 8; ++b) CHECK(thor_second_decide(1, 1, 1, b, 10, 4, 1) == -(int)THOR_SECOND_WHY_BDISP);
    CHECK(thor_second_decide(1, 1, 1, 0, 10, 4, 1) == 1);   // thor-bdisp=0 is off
    CHECK(thor_second_decide(1, 1, 1, 9, 10, 4, 1) == 1 && thor_second_decide(1, 1, 1, 10, 10, 4, 1) == -(int)THOR_SECOND_WHY_BDISP);   // T52
    CHECK(thor_second_decide(1, 2, 0, 0, 10, 4, 1) == -(int)THOR_SECOND_WHY_ARG);
    CHECK(thor_second_decide(1, 1, 0, 0, 8, 4, 1) == -(int)THOR_SECOND_WHY_TOP);
    CHECK(thor_second_decide(1, 1, 0, 0, 10, 3, 1) == -(int)THOR_SECOND_WHY_PHASE);
    CHECK(thor_second_decide(1, 1, 0, 0, 10, 4, 0) == -(int)THOR_SECOND_WHY_REG);
    // T56 pacing: arrival intervals into buckets, percentiles, retire latency, deferred kicks, window close
    {
        volatile uint32_t pw[TSP_WORDS] = {}; volatile uint64_t last = 0;
        CHECK(thor_second_pace_bucket(0) == 0 && thor_second_pace_bucket(1999) == 0 && thor_second_pace_bucket(2000) == 1 &&
              thor_second_pace_bucket(63999) == 31 && thor_second_pace_bucket(64000) == 32 && thor_second_pace_bucket(127999) == 32 &&
              thor_second_pace_bucket(128000) == 33 && thor_second_pace_bucket(1023999) == 35 && thor_second_pace_bucket(1024000) == 36 &&
              thor_second_pace_bucket(~0ull) == 36);
        CHECK(thor_second_pace_edge_ms(0) == 2 && thor_second_pace_edge_ms(31) == 64 && thor_second_pace_edge_ms(32) == 128 &&
              thor_second_pace_edge_ms(35) == 1024 && thor_second_pace_edge_ms(36) == 9999);
        uint64_t t = 1000000;
        // 90 swaps 16.7 ms apart then 10 swaps 111 ms apart (the T54b shape seen as p50 / p90 / max)
        for (int i = 0; i < 100; ++i) {
            thor_second_pace_event(pw, &last, THOR_SECOND_EV_VALIDATE, 0, 0, t);
            thor_second_pace_event(pw, &last, THOR_SECOND_EV_RETIRE, 1, 0, t + 11000);
            thor_second_pace_event(pw, &last, THOR_SECOND_EV_RETIRE, 0, 0, t + 12000);   // a = 0: not a retirement
            t += i < 90 ? 16700 : 111000;
        }
        thor_second_pace_event(pw, &last, THOR_SECOND_EV_DEFER, 40, 0, t);
        thor_second_pace_event(pw, &last, THOR_SECOND_EV_DEFER, 80, 0, t);
        thor_second_pace_event(pw, &last, THOR_SECOND_EV_DEFER, 0, 1, t);
        CHECK(pw[TSP_N] == 99 && pw[TSP_RET_N] == 100 && pw[TSP_RET_SUM] == 1100000u && pw[TSP_RET_MAX] == 11000 && pw[TSP_SYNC] == 1);
        CHECK(pw[TSP_H + 8] == 90 && pw[TSP_H + 32] == 9 && pw[TSP_MAXI] == 111000);
        thor_second_pace_close(pw);
        CHECK(pw[TSP_W_N] == 99 && pw[TSP_W_P50] == 18 && pw[TSP_W_P90] == 18 && pw[TSP_W_MAX] == 111 && pw[TSP_W_RET_N] == 100 &&
              pw[TSP_W_RET_AVG] == 11000 && pw[TSP_W_RET_MAX] == 11000 && pw[TSP_W_DEF_N] == 2 && pw[TSP_W_DEF_AVG] == 60 && pw[TSP_W_DEF_MAX] == 80 &&
              pw[TSP_W_SEQ] == 1 && pw[TSP_MAXI] == 0);
        CHECK(thor_second_pace_pct((const uint32_t *)(uintptr_t)(pw + TSP_PREV_H), 99, 95) == 128);
        {   // the percentile rounds the rank up: 3 intervals 2 / 4 / 6 ms, p50 = the 2nd (4 ms), p90 = the 3rd (6 ms)
            uint32_t h[THOR_SECOND_PACE_NB] = {}; h[0] = h[1] = h[2] = 1;
            CHECK(thor_second_pace_pct(h, 3, 50) == 4 && thor_second_pace_pct(h, 3, 90) == 6 && thor_second_pace_pct(h, 3, 1) == 2 && thor_second_pace_pct(h, 0, 50) == 0);
        }
        // a second window with nothing: zeros, the sequence moves on
        thor_second_pace_close(pw);
        CHECK(pw[TSP_W_N] == 0 && pw[TSP_W_P50] == 0 && pw[TSP_W_RET_N] == 0 && pw[TSP_W_RET_AVG] == 0 && pw[TSP_W_DEF_N] == 0 && pw[TSP_W_SEQ] == 2);
        // the row: none before a window closed, then one in the width limit with the worst values
        std::string out;
        auto emit = [](void *ctx, const char *row, unsigned) {static_cast<std::string *>(ctx)->append(row).append("\n");};
        volatile uint32_t pz[TSP_WORDS] = {};
        thor_second_pace_row(pz, 5, emit, &out); CHECK(out.empty());
        thor_second_pace_row(nullptr, 5, emit, &out); CHECK(out.empty());
        for (unsigned j = 0; j < TSP_WORDS; ++j) pz[j] = 0xffffffffu;
        thor_second_pace_row(pz, 0xffffffffu, emit, &out);
        CHECK(out.find("[thor pace] P w=9999999 n=99999999") == 0 && out.size() < 200);
        printf("pace row worst %zu chars\n", out.size());
        out.clear(); thor_second_pace_row(pw, 7, emit, &out);
        CHECK(out == "[thor pace] P w=7 n=0 p50=0 p90=0 max=0 ret=0/0/0 dfr=0/0/0 sync=1\n");
    }
    // apply
    {
        volatile uint32_t k[THOR_SECOND_WORDS] = {};
        uint32_t before[THOR_SECOND_WORDS];
        struct {unsigned ev; uint64_t a, b; int words[5];} cases[] = {
            {THOR_SECOND_EV_START_HW, 1, 0x528000, {TS_HW, TS_HW_ARG, -1, -1, -1}},
            {THOR_SECOND_EV_REGISTER, 1, 0, {TS_REG, TS_EXT, -1, -1, -1}},
            {THOR_SECOND_EV_VALIDATE, 1, 0, {TS_VAL_OK, -1, -1, -1, -1}},
            {THOR_SECOND_EV_VALIDATE, 0, 3, {TS_VAL_REF, TS_VAL_REASON, -1, -1, -1}},
            {THOR_SECOND_EV_COPY, 5356800, 0, {TS_COPIES, TS_LAST_BYTES, -1, -1, -1}},
            {THOR_SECOND_EV_COPY, 5356800, 1, {TS_COPIES, TS_LAST_KIND, -1, -1, -1}},
            {THOR_SECOND_EV_FAIL, 4, 0, {TS_FAIL_N, TS_FAIL_STEP, -1, -1, -1}},
            {THOR_SECOND_EV_RETIRE, 1, 0, {TS_RET_OK, -1, -1, -1, -1}},
            {THOR_SECOND_EV_RETIRE, 0, 0, {TS_RET_NO, -1, -1, -1, -1}},
            {THOR_SECOND_EV_HASH, (7ull << 32) | 0x1234, 1, {TS_HASH_N, TS_HASH, TS_HASH_AT, TS_HASH_FIRST, TS_HASH_LIT}},
            {THOR_SECOND_EV_HASH, (7ull << 32) | 0x1234, 120, {TS_HASH_N, TS_HASH_AT, -1, -1, -1}},
            {THOR_SECOND_EV_HASH, (9ull << 32) | 0x9999, 240, {TS_HASH_N, TS_HASH, TS_HASH_AT, TS_HASH_CHANGES, TS_HASH_LIT}},
            {THOR_SECOND_EV_HASH, 0x9999, 360, {TS_HASH_N, TS_HASH_AT, TS_HASH_LIT, TS_HASH_BLACK, -1}},   // T51: an all-black copy
            {THOR_SECOND_EV_CLIENT, 0, 2, {TS_CLIENT_N, TS_CLIENT_TYPE, -1, -1, -1}},
            {THOR_SECOND_EV_PM, (2ull << 32) | 0xe00002c2u, 1, {TS_PM_N, TS_PM_STAGE, TS_PM_STATUS, TS_PM_ORD, -1}},
            {THOR_SECOND_EV_KICK, 1, 0, {TS_KICK_REF, -1, -1, -1, -1}},
            {THOR_SECOND_EV_CANCEL, 0, 0, {TS_CANCEL, -1, -1, -1, -1}},
            {99, 1, 1, {-1, -1, -1, -1, -1}},
        };
        for (auto &c : cases) {
            for (unsigned i = 0; i < THOR_SECOND_WORDS; ++i) before[i] = k[i];
            thor_second_apply(k, c.ev, c.a, c.b);
            for (unsigned i = 0; i < THOR_SECOND_WORDS; ++i) {
                const bool listed = std::find(std::begin(c.words), std::end(c.words), (int)i) != std::end(c.words);
                if (!listed) CHECK(k[i] == before[i]);
                else CHECK(k[i] != before[i]);
            }
        }
        CHECK(k[TS_HW] == 1 && k[TS_HW_ARG] == 0x528000 && k[TS_EXT] == 1 && k[TS_VAL_OK] == 1 && k[TS_VAL_REF] == 1 && k[TS_VAL_REASON] == 3);
        CHECK(k[TS_COPIES] == 2 && k[TS_LAST_BYTES] == 5356800 && k[TS_LAST_KIND] == 1 && k[TS_FAIL_STEP] == 4);
        CHECK(k[TS_HASH_N] == 4 && k[TS_HASH_FIRST] == 0x1234 && k[TS_HASH] == 0x9999 && k[TS_HASH_CHANGES] == 1 && k[TS_HASH_AT] == 360);
        CHECK(k[TS_HASH_LIT] == 0 && k[TS_HASH_BLACK] == 1);
        CHECK(k[TS_PM_STAGE] == 2 && k[TS_PM_STATUS] == 0xe00002c2u && k[TS_PM_ORD] == 1);
    }
    // rows
    {
        volatile uint32_t k[THOR_SECOND_WORDS] = {};
        rowsOut.clear(); thor_second_rows(k, "", nullptr, emit, nullptr); CHECK(rowsOut.empty());
        k[TS_STATE] = (uint32_t)-(int)THOR_SECOND_WHY_BDISP; k[TS_WHY] = THOR_SECOND_WHY_BDISP;
        rowsOut.clear(); thor_second_rows(k, "", nullptr, emit, nullptr);
        CHECK(rowsOut.find("[thor second] S st=-2 why=2 refused") == 0 && count(rowsOut, "\n") == 1);
        k[TS_STATE] = (uint32_t)THOR_SECOND_STEP_FAIL(8); k[TS_WHY] = 0;
        rowsOut.clear(); thor_second_rows(k, "", nullptr, emit, nullptr);
        CHECK(rowsOut.find("[thor second] S st=-72 ") == 0 && rowsOut.find("[swap2 stats]") != std::string::npos);
        for (unsigned i = 0; i < THOR_SECOND_WORDS; ++i) k[i] = 0xffffffffu;
        k[TS_STATE] = (uint32_t)-2147483647 - 1;   // the widest %d
        char name[20]; memset(name, 'W', 19); name[19] = 0; name[3] = 1;
        rowsOut.clear(); thor_second_rows(k, name, nullptr, emit, nullptr);
        CHECK(count(rowsOut, "\n") == 4 && rowsOut.find("[thor second] H ") != std::string::npos && rowsOut.find("[thor second] C ") != std::string::npos);
        CHECK(rowsOut.find("WWW?WWW") != std::string::npos);
        k[TS_STATE] = 2; k[TS_HASH_N] = 0; k[TS_CLIENT_N] = 0;
        rowsOut.clear(); thor_second_rows(k, nullptr, nullptr, emit, nullptr);
        CHECK(count(rowsOut, "\n") == 2 && rowsOut.find("[swap2 stats] val ") != std::string::npos);
        printf("rows: worst %zu characters (limit 240)\n", worst);
        CHECK(worst < 239);
    }
    // ---- T50: surface checks into the record and the V / A rows.
    {
        volatile uint32_t k[THOR_SECOND_WORDS] = {};
        static volatile uint32_t v[THOR_SECOND_V_ENTRIES * THOR_SECOND_V_WORDS];
        auto words = [](uint32_t reason, uint32_t mask, uint32_t tag, uint32_t *w) {
            w[THOR_SECOND_V_N] = 0xdeadu; w[THOR_SECOND_V_REASON] = reason; w[THOR_SECOND_V_MASK] = mask; w[THOR_SECOND_V_SW] = 1240;
            w[THOR_SECOND_V_SH] = 1080; w[THOR_SECOND_V_FMT] = 0x77333072u; w[THOR_SECOND_V_PL] = 0; w[THOR_SECOND_V_ST] = 4992 + tag;
            w[THOR_SECOND_V_AL] = 0x524000; w[THOR_SECOND_V_ML] = 0x528000; w[THOR_SECOND_V_DW] = 1240; w[THOR_SECOND_V_DH] = 1080;
            w[THOR_SECOND_V_OFF0] = 0x200; w[THOR_SECOND_V_ST0] = 4992; w[THOR_SECOND_V_OFF1] = 0x524600; w[THOR_SECOND_V_ST1] = 1280;
        };
        uint32_t w[THOR_SECOND_V_WORDS];
        thor_second_surface(k, v, nullptr, 0);
        thor_second_surface(k, nullptr, w, 0);
        CHECK(k[TS_V_N] == 0 && k[TS_A_N] == 0);
        // Rows before any check: none.
        k[TS_STATE] = 2;
        rowsOut.clear(); thor_second_rows(k, "", v, emit, nullptr);
        CHECK(rowsOut.find(" V n=") == std::string::npos && rowsOut.find(" A n=") == std::string::npos);
        // 2500 refusals: the first 8 in full, then the latest every-1000th (2000); nothing else is kept.
        for (uint32_t i = 1; i <= 2500; ++i) {
            words(42, 2, i, w);
            uint32_t before[THOR_SECOND_V_ENTRIES * THOR_SECOND_V_WORDS];
            for (unsigned j = 0; j < THOR_SECOND_V_ENTRIES * THOR_SECOND_V_WORDS; ++j) before[j] = v[j];
            thor_second_surface(k, v, w, 0);
            const int slot = i <= 8 ? (int)i - 1 : (i % 1000 == 0 ? (int)THOR_SECOND_V_PERIODIC : -1);
            for (unsigned e = 0; e < THOR_SECOND_V_ENTRIES; ++e)
                for (unsigned j = 0; j < THOR_SECOND_V_WORDS; ++j) {
                    const uint32_t now = v[e * THOR_SECOND_V_WORDS + j];
                    if ((int)e != slot) CHECK(now == before[e * THOR_SECOND_V_WORDS + j]);
                    else CHECK(now == (j == THOR_SECOND_V_N ? i : w[j]));
                }
        }
        CHECK(k[TS_V_N] == 2500 && k[TS_A_N] == 0);
        CHECK(v[THOR_SECOND_V_PERIODIC * THOR_SECOND_V_WORDS + THOR_SECOND_V_N] == 2000 && v[THOR_SECOND_V_PERIODIC * THOR_SECOND_V_WORDS + THOR_SECOND_V_ST] == 4992 + 2000);
        // Accepted: count every one, keep the first and every 1000th.
        for (uint32_t i = 1; i <= 1500; ++i) {words(0, 0, 100000 + i, w); thor_second_surface(k, v, w, 1);}
        CHECK(k[TS_A_N] == 1500 && k[TS_V_N] == 2500 && v[THOR_SECOND_V_ACCEPT * THOR_SECOND_V_WORDS + THOR_SECOND_V_N] == 1000 &&
              v[THOR_SECOND_V_ACCEPT * THOR_SECOND_V_WORDS + THOR_SECOND_V_ST] == 4992 + 101000);
        CHECK(v[0 * THOR_SECOND_V_WORDS + THOR_SECOND_V_N] == 1 && v[7 * THOR_SECOND_V_WORDS + THOR_SECOND_V_N] == 8 && v[7 * THOR_SECOND_V_WORDS + THOR_SECOND_V_ST] == 5000);
        // The rows: 8 V + the periodic V + one A, after S / [swap2 stats].
        rowsOut.clear(); thor_second_rows(k, "", v, emit, nullptr);
        CHECK(count(rowsOut, "[thor second] V n=") == 9 && count(rowsOut, "[thor second] A n=") == 1);
        CHECK(rowsOut.find("[thor second] V n=1 r=42 sub=fmt m=2 sw=1240 sh=1080 fmt=77333072 pl=0 st=4993 al=524000 ml=528000 dw=1240 dh=1080 p0=200/4992 p1=524600/1280\n") != std::string::npos);
        CHECK(rowsOut.find("[thor second] V n=8 r=42 sub=fmt ") != std::string::npos && rowsOut.find("[thor second] V n=2000 r=42 ") != std::string::npos);
        CHECK(rowsOut.find("[thor second] A n=1000 r=0 sub=ok m=0 ") != std::string::npos);
        CHECK(rowsOut.find("[thor second] V n=9 ") == std::string::npos && rowsOut.find("[swap2 stats]") < rowsOut.find("[thor second] V n=1 "));
        CHECK(rowsOut.find("[thor second] V n=8 ") < rowsOut.find("[thor second] V n=2000 ") && rowsOut.find("[thor second] V n=2000 ") < rowsOut.find("[thor second] A "));
        // Fewer than 8 refusals: only those; under 1000: no periodic row, even if the entry holds something.
        {
            volatile uint32_t k2[THOR_SECOND_WORDS] = {};
            static volatile uint32_t v2[THOR_SECOND_V_ENTRIES * THOR_SECOND_V_WORDS];
            k2[TS_STATE] = 2;
            for (uint32_t i = 1; i <= 3; ++i) {words(41, 1, i, w); thor_second_surface(k2, v2, w, 0);}
            v2[THOR_SECOND_V_PERIODIC * THOR_SECOND_V_WORDS] = 7;
            rowsOut.clear(); thor_second_rows(k2, "", v2, emit, nullptr);
            CHECK(count(rowsOut, " V n=") == 3 && count(rowsOut, " A n=") == 0 && rowsOut.find("[thor second] V n=3 r=41 sub=w/h m=1 ") != std::string::npos);
            // null v: as before T50
            rowsOut.clear(); thor_second_rows(k2, "", nullptr, emit, nullptr);
            CHECK(count(rowsOut, " V n=") == 0 && count(rowsOut, "\n") == 2);
        }
        // Each sub-check's name, first failing in the order w/h, fmt, mem, bounds.
        for (uint32_t m = 0; m < 16; ++m) {
            const char *want = (m & 1) ? "w/h" : (m & 2) ? "fmt" : (m & 4) ? "mem" : (m & 8) ? "bounds" : "ok";
            CHECK(!strcmp(thor_second_sub_name(m), want));
        }
        // Worst case: every word at its widest.
        for (unsigned j = 0; j < THOR_SECOND_V_ENTRIES * THOR_SECOND_V_WORDS; ++j) v[j] = 0xffffffffu;
        for (unsigned e = 0; e < THOR_SECOND_V_ENTRIES; ++e) v[e * THOR_SECOND_V_WORDS + THOR_SECOND_V_MASK] = 8;   // "bounds", the longest name
        k[TS_V_N] = 0xffffffffu; k[TS_A_N] = 1;
        worst = 0;
        rowsOut.clear(); thor_second_rows(k, "", v, emit, nullptr);
        CHECK(count(rowsOut, " V n=") == 9 && count(rowsOut, " A n=") == 1);
        printf("rows (T50 V/A): worst %zu characters (limit 240)\n", worst);
        CHECK(worst < 239);
        CHECK(sizeof(((thor_second_rec *)nullptr)->v) == THOR_SECOND_V_ENTRIES * THOR_SECOND_V_WORDS * 4);
        CHECK(THOR_SECOND_V_FIRST + 2 == THOR_SECOND_V_ENTRIES && THOR_SECOND_V_PERIODIC == THOR_SECOND_V_FIRST && THOR_SECOND_V_ACCEPT == THOR_SECOND_V_FIRST + 1);
    }
    if (!root.empty()) {
        const std::string log = read(root + "/package/BootLog.c"), ldp = read(root + "/package/LegacyDisplayProbe.cpp"),
                          build = read(root + "/scripts/build-gop-legacy-display-27.py"), probe = read(root + "/package/ThorSecond.cpp");
        CHECK(!log.empty() && !ldp.empty() && !build.empty() && !probe.empty());
        CHECK(log.find("#define THOR_SECOND_SN BL_SN\n#define THOR_SECOND_ROWS\n#include \"ThorSecond.h\"") != std::string::npos);
        CHECK(log.find("thor_second_rows(thor_second_r->k, thor_second_r->client,") != std::string::npos && log.find("thor_second_rows(") > log.find("thor_bmem_rows(native_thor_bmem"));
        CHECK(log.find("{\"thor second\", LogPower}") != std::string::npos && log.find("{\"swap\", LogDisplay}") != std::string::npos);
        const size_t guard = ldp.find("if(rec->object2 && (uintptr_t)object==rec->object2)return false;"), pan = ldp.find("panic(\"NativeLegacyDisplay: wrong mapping owner\")");
        CHECK(guard != std::string::npos && pan != std::string::npos && guard < pan && pan - guard < 200);
        CHECK(count(ldp, "thor_second_probe(native_legacy_stage)") == 1);
        const size_t call = ldp.find("thor_second_probe(native_legacy_stage)"), s10 = ldp.find("activeLegacyDisplay=display;activeGOPNub=nub;native_legacy_stage=10;");
        CHECK(s10 != std::string::npos && call > s10 && call - s10 < 2500 && ldp.find("native_legacy_stage=6;", s10) > call);
        CHECK(build.find("('ThorSecond', ()),") != std::string::npos);
        CHECK(probe.find("PE_parse_boot_argn(\"thor-bdisp\"") != std::string::npos && probe.find("if (d == 0 || __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE)) return;") != std::string::npos);
        CHECK(probe.find("if (d < 0) {") < probe.find("IOBufferMemoryDescriptor::withOptions"));
        // One static only (the record pointer): the T48 kernel's __DATA had 0x38 bytes of __common left (prelink overlap otherwise).
        std::string code = probe; for (size_t c; (c = code.find("//")) != std::string::npos;) code.erase(c, code.find('\n', c) - c);
        CHECK(count(code, "struct thor_second_rec *volatile native_thor_second;") == 1 && code.find("\nvolatile uint32_t native_") == std::string::npos &&
              code.find("\nchar native_") == std::string::npos && code.find("\nstatic ") == std::string::npos);
        // T50: the surface event goes to the record before thor_second_apply; BootLog passes the kept checks.
        CHECK(probe.find("if (event == THOR_SECOND_EV_SURFACE) {") != std::string::npos &&
              probe.find("thor_second_surface(rec->k, &rec->v[0][0], reinterpret_cast<const uint32_t *>(static_cast<uintptr_t>(a)), b != 0);") != std::string::npos &&
              probe.find("if (event == THOR_SECOND_EV_SURFACE) {") < probe.find("thor_second_apply(rec->k, event, a, b);"));
        CHECK(log.find("thor_second_rows(thor_second_r->k, thor_second_r->client, &thor_second_r->v[0][0], thor_bdisp_put, &c);") != std::string::npos);
        CHECK(sizeof(thor_second_rec) < 8192);   // IOMallocZero'd (T50: + 10 kept surface checks; T52: + frame stats, raw rows; T54: + Q, load, damage); no __DATA
        // T52: the frame statistics on the copy event (after thor_second_apply counted it), the raw rows before the surface event, the
        // buffer's view published before state 2, the L thread below WindowServer (priority 31), no new static.
        const size_t ap = probe.find("thor_second_apply(rec->k, event, a, b);"), cp = probe.find("if (event == THOR_SECOND_EV_COPY) {      // T52");
        CHECK(ap != std::string::npos && cp > ap && probe.find("const int slot = thor_second_f_slot(n);", cp) != std::string::npos);
        CHECK(probe.find("if (event == THOR_SECOND_EV_RAW) {") < probe.find("if (event == THOR_SECOND_EV_SURFACE) {"));
        CHECK(probe.find("__atomic_store_n(&rec->buf_va,") < probe.find("__atomic_store_n(&k[TS_STATE], 2u, __ATOMIC_RELEASE);"));
        CHECK(probe.find("kernel_thread_start_priority(lastThread, rec, 31, &last)") != std::string::npos && count(code, "kernel_thread_start(") == 0);
        CHECK(log.find("thor_second_frame_rows(&thor_second_r->f[0][0], &thor_second_r->raw[0][0], thor_second_r->q, thor_bdisp_put, &c);") >
              log.find("thor_second_rows(thor_second_r->k, thor_second_r->client, &thor_second_r->v[0][0], thor_bdisp_put, &c);"));
    }
    t52();
    t54(root, gop);
    if (!gop.empty()) {
        const std::string h = read(gop + "/NativeLegacySecond.h"), d = read(gop + "/NativeLegacyDisplay.cpp");
        {   // T52: the raw-row layout and event code equal the board's; the second kick sends rows 0 and 540 of plane 0 for the first 2 copies
            const char *ri[] = {"N 0u", "ROW 1u", "OFF 2u", "ST 3u", "W0 4u", "WORDS 20u"};
            const std::string mine = read(root.empty() ? "package/ThorSecond.h" : root + "/package/ThorSecond.h");
            for (const char *e : ri) CHECK(h.find(std::string("#define NLS_R_") + e) != std::string::npos && mine.find(std::string("#define THOR_SECOND_R_") + e) != std::string::npos);
            CHECK(h.find("#define NLS_EV_RAW 13u") != std::string::npos && mine.find("#define THOR_SECOND_EV_RAW 13u") != std::string::npos);
            CHECK(h.find("#define NLS_R_ROW_A 0u") != std::string::npos && h.find("#define NLS_R_ROW_B 540u") != std::string::npos &&
                  h.find("#define NLS_R_COPIES 2u") != std::string::npos && h.find("#define NLS_R_COUNT 16u") != std::string::npos);
            const size_t ks = d.find("__attribute__((noinline)) void kickSecond() {"), vss = d.find("bool validateSecondSurface(", ks);
            const size_t rd = d.find("if(px && nls_raw_due(secondCopies+1)) {", ks);   // T54: after the copy (px pixels stored)
            CHECK(rd != std::string::npos && rd < vss && d.find("OSSafeReleaseNULL(source);", rd) < vss && count(d, "secondObserved(NLS_EV_RAW,") == 2 &&
                  d.find("const uint64_t off=b3a8?pl.off0:0,st=b3a8?pl.st0:sourceStride;", ks) < vss &&
                  count(d, "nls_raw_fill(raw,secondCopies+1,NLS_R_ROW_A,in,mapped,off,st);") == 1 && count(d, "nls_raw_fill(raw,secondCopies+1,NLS_R_ROW_B,in,mapped,off,st);") == 1);
        }
        CHECK(!h.empty() && !d.empty());
        const char *pairs[][2] = {{"#define NLS_WIDTH 1240u", "#define THOR_SECOND_WIDTH 1240u"}, {"#define NLS_HEIGHT 1080u", "#define THOR_SECOND_HEIGHT 1080u"},
                                  {"#define NLS_STRIDE 4992u", "#define THOR_SECOND_STRIDE 4992u"}, {"#define NLS_BYTES 0x528000ull", "#define THOR_SECOND_BYTES 0x528000ull"},
                                  {"#define NLS_DOT_PITCH 422u", "#define THOR_SECOND_DOT_PITCH 422u"}};
        const std::string mine = read(root.empty() ? "package/ThorSecond.h" : root + "/package/ThorSecond.h");
        for (auto &p : pairs) CHECK(h.find(p[0]) != std::string::npos && mine.find(p[1]) != std::string::npos);
        const char *ev[] = {"START_HW 1u", "REGISTER 2u", "VALIDATE 3u", "COPY 4u", "FAIL 5u", "RETIRE 6u", "HASH 7u", "CLIENT 8u", "PM 9u", "KICK 10u", "CANCEL 11u"};
        for (const char *e : ev) CHECK(h.find(std::string("#define NLS_EV_") + e) != std::string::npos && mine.find(std::string("#define THOR_SECOND_EV_") + e) != std::string::npos);
        // The six fatal spots of the analysis, in NativeLegacyDisplay.cpp after patch 0004.
        CHECK(d.find("if(!nls_pm_ok(enabled,phase,provider!=nullptr,bootMapping!=nullptr,primary,secondary)) {") != std::string::npos);   // A4
        CHECK(d.find("if(nls_validate_ok(enabled,logicalPM,primary,secondary,bootMapping!=nullptr,request!=nullptr)) {") != std::string::npos);   // A5
        CHECK(d.find("if(secondary){kickSecondQueue();return;}") != std::string::npos &&
              d.find("if(!nls_kick_ok(enabled,logicalPM,bootMapping!=nullptr,primary,secondary))") != std::string::npos);   // A6
        CHECK(d.find("if(secondary)return startSecondHardware();") < d.find("PE_Video video={};IOService *provider=getProvider();"));   // A3
        CHECK(d.find("setProperty(\"external\",kOSBooleanTrue);") < d.find("IOService::registerService(options);\n    }\n    __attribute__((noinline)) void kickSecondQueue"));   // A10
        CHECK(count(d, "if(!nls_pm_ok(") == 1 && count(d, "nls_validate_ok(") == 1);
        CHECK(d.find("native_legacy_gop_mapping_observed", d.find("bool startSecondHardware()")) > d.find("void registerSecond("));   // no A1/A2 hook in the second path
        // T50: the second instance's surface check. The GOP header's V indices, sub-check bits and event code equal the board's; validateSwap
        // takes the second instance to validateSecondSurface at the reason-4 position, before (and instead of) the top display's block,
        // which is unchanged; the second kick copies what the check takes (nls_second_format / nls_second_mask, nls_convert_rows).
        const char *vi[] = {"N 0u", "REASON 1u", "MASK 2u", "SW 3u", "SH 4u", "FMT 5u", "PL 6u", "ST 7u", "AL 8u", "ML 9u", "DW 10u", "DH 11u",
                            "OFF0 12u", "ST0 13u", "OFF1 14u", "ST1 15u", "WORDS 16u"};
        for (const char *e : vi) CHECK(h.find(std::string("#define NLS_V_") + e) != std::string::npos && mine.find(std::string("#define THOR_SECOND_V_") + e) != std::string::npos);
        const char *sb[] = {"WH 1u", "FMT 2u", "MEM 4u", "BOUNDS 8u"};
        for (const char *e : sb) CHECK(h.find(std::string("#define NLS_SUB_") + e) != std::string::npos && mine.find(std::string("#define THOR_SECOND_SUB_") + e) != std::string::npos);
        CHECK(h.find("#define NLS_EV_SURFACE 12u") != std::string::npos && mine.find("#define THOR_SECOND_EV_SURFACE 12u") != std::string::npos);
        const size_t vs = d.find("    bool validateSwap(const OriginalLegacySwapRequest *request) override {");
        // T54, T80b: the second instance's request goes to validateSecondRequest ahead of the top display's block (December's text, which also
        // takes scaled swaps); the surface check is declared once and called once, over the copy's extent.
        const size_t disp = d.find("if(secondary){accepted=validateSecondRequest(bytes,surface,width,height,&reason);} else {   // T54 second", vs);
        const size_t top = d.find("native_legacy_rect_in_bounds(srcRect,16384,16384) &&", vs);
        CHECK(vs != std::string::npos && disp != std::string::npos && top != std::string::npos && disp < top);
        CHECK(count(d, "validateSecondSurface(") == 2 && count(d, "secondObserved(NLS_EV_SURFACE,") == 1 &&
              d.find("*reason=4;const bool ok=validateSecondSurface(surface,ew,eh,reason);") != std::string::npos);
        // T58: both copies check the surface against rect0's own end; the UUID properties go on before registration; one bind default
        CHECK(count(d, "nls_src_extent(r0,&ew,&eh)") == 2 && d.find("ex>width") == std::string::npos && d.find("scale-resolutions") == std::string::npos);
        CHECK(d.find("if(nls_bind_keep_uuid(secondary,btm,bind)) {") < d.find("secondObserved(NLS_EV_REGISTER,"));
        CHECK(h.find("#define NLS_BIND_DEFAULT 1u") != std::string::npos && h.find("btm == 4u && (bind == 1u || bind > 3u)") != std::string::npos);
        const size_t vss = d.find("bool validateSecondSurface(");
        CHECK(vss != std::string::npos && d.find("nls_second_mask_p(sw,sh,nls_second_format(format,planes),mem,stride,allocation,length,width,height,&pl);", vss) < d.find("void cancelSecond()", vss));
        const size_t ks = d.find("__attribute__((noinline)) void kickSecond() {");
        // T54: the copy is planned (nls_second_plan) and stored by nls_copy_rect / nls_blit_scaled (tables), half float by convertHalfRows
        CHECK(ks != std::string::npos && d.find("const unsigned fk=nls_second_format(format,planes);", ks) < d.find("bool validateSecondSurface(", ks) &&
              d.find("px=nls_copy_rect(out,outBytes,secondStride,width,height,base,baseBytes,st,plan.src,plan.dst,fk,secondLut);", ks) < d.find("bool validateSecondSurface(", ks));
        CHECK(d.find("if(fk==NLS_FMT_HALF) {", ks) < d.find("px=nls_blit_scaled(", ks) && d.find("px=nls_blit_scaled(", ks) < d.find("px=nls_copy_rect(", ks) &&
              d.find("px=nls_copy_rect(", ks) < d.find("bool validateSecondSurface(", ks) && d.find("kind=nls_copy_kind(fk);", ks) < d.find("bool validateSecondSurface(", ks));
        // T51: b3a8 (two planes): validated and copied by its planes (IOSurface plane accessors), plane 0 through nls_convert_rows at
        // the plane's offset and pitch; the V words carry the planes; H carries the non-black count; the top display never reads planes.
        CHECK(d.find("nls_v_planes(words,&pl);", vss) < d.find("void cancelSecond()", vss) && count(d, "secondPlanes(surface)") == 2);
        // T54: b3a8 plane 0 at its offset and pitch (base / st), bounded by the mapping (offOk)
        CHECK(d.find("const bool b3a8=fk==NLS_FMT_B3A8;", ks) < d.find("const uint64_t off=b3a8?pl.off0:0,st=b3a8?pl.st0:sourceStride;", ks) &&
              d.find("const void *base=offOk?reinterpret_cast<const uint8_t *>(in)+off:nullptr;", ks) < d.find("bool validateSecondSurface(", ks));
        CHECK(d.find("nls_second_mask_p(native_legacy_surface_width(surface),native_legacy_surface_height(surface),fk,1,sourceStride,allocation,", ks) < d.find("bool validateSecondSurface(", ks));
        CHECK(d.find("uint64_t(nls_lit_pixels(out,outBytes,secondStride,width,height))<<32|", ks) < d.find("bool validateSecondSurface(", ks));
        CHECK(count(d, "native_legacy_surface_plane_offset(") == 3 && count(d, "native_legacy_surface_plane_stride(") == 3);   // declaration + planes 0, 1
        {
            const size_t sp = d.find("static nls_planes secondPlanes(OSObject *surface) {"), b0 = d.find("// ---- T49 / B7a: the second instance (secondary)."),
                         b1 = d.find("    IOReturn newUserClient(task_t task", b0);
            CHECK(sp != std::string::npos && b0 < sp && sp < b1);   // inside the second-instance block (thor-second-no-write 5a)
            const size_t u1 = d.find("native_legacy_surface_plane_offset(surface,0)"), u2 = d.find("native_legacy_surface_plane_stride(surface,1)");
            CHECK(u1 > sp && u2 > sp && u1 < b1 && u2 < b1);
        }
        CHECK(h.find("#define NLS_FMT_B3A8 6u") != std::string::npos && h.find("if (format == 0x62336138u) return planes == 2u ? NLS_FMT_B3A8 : NLS_FMT_NONE;") != std::string::npos);
    }
    printf("thor-second: %d checks, %d failures\n%s\n", checks, failures, failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
