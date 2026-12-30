// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorBpwr.h (ThorBpwr.cpp, thor-bdisp=2, round B2):
//   values   windows (TLMM 70/143/133 pages, RSC DRV 2, cmd-db), pins outside gpio-reserved 32..39 and away from every other probe's
//            pins and windows, CTL values equal to Armada's measured 70/143 "201" and 133 "2c0", ldob13 0x41700 at 3000 mV (DT min = max);
//   list     the exact write list against an independent copy, written out here from the plan and the mainline driver;
//   guard    thor_bpwr_seq_take exhaustively: only the next entry, or a later teardown entry; no repeats, no going back, mode 2 only;
//            a TLMM teardown entry whose rail went up cannot be passed over;
//   rsc      thor_bpwr_rsc_store_ok admits exactly the 9 + 3 TCS 2 writes of each of the three requests (both register layouts) and
//            nothing for 1800/3200 mV, other addresses, enable 2, other TCSs; the request word equals ThorInputBoard.h's;
//   plan     thor_bpwr_plan on a TLMM/RSC model: order, the guard on every store, delays (10 ms before the reset pulse, H/L/H 10 ms each,
//            2 s hold from the release, hold snapshot inside it), readbacks, every rail low at the end; every single failure (a store
//            refused, a vote not sent, not acked) tears down exactly the rails that went up; a pin not in GPIO function stores nothing;
//   cmd-db   ldob13 is found by name and only 0x41700 is accepted;
//   verdict  pass / on / off / ack / touch on good and broken records;
//   rows     BootLog.c includes the header with BL_SN and calls thor_bpwr_rows once after the [thor bdisp] rows; worst cases under 240.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorBpwrTests.cpp -o thorbpwr-tests && ./thorbpwr-tests
#define THOR_BPWR_ROWS
#include <stdio.h>
#include "ThorBpwr.h"
#include "ThorInputBoard.h"   // thor_in_rail_req_word: the T12/T14 request word this probe must match
#include "ThorBtm.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"   // QcomRpmh.c is C ({0} initialisers); compiled here as C++
#include "QcomRpmh.c"
#pragma GCC diagnostic pop
#include <stdlib.h>
#include <string.h>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <initializer_list>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

// ---- the independent copy of the write list (docs/thor-bottom-display-plan.md B2; panel-chipwealth-ch13726a.c prepare/unprepare) ----
struct W {char kind; unsigned pin; uint32_t reg, value;};   // kind 'T' TLMM (pin, CTL 0 / IO 4), 'V' L13B vote (offset, value)
static const W kWant[] = {
    {'T', 133, 4, 0}, {'T', 133, 0, 0x2c0},
    {'T', 70, 4, 2}, {'T', 70, 0, 0x201},
    {'V', 0, 0, 3000}, {'V', 0, 4, 1},
    {'T', 143, 4, 2}, {'T', 143, 0, 0x201},
    {'T', 133, 4, 2}, {'T', 133, 4, 0}, {'T', 133, 4, 2},
    {'T', 133, 4, 0}, {'V', 0, 4, 0}, {'T', 143, 4, 0}, {'T', 70, 4, 0},
};
static unsigned pinOfWin(unsigned w) {return w < THOR_BPWR_NPINS ? thor_bpwr_pin[w] : 0u;}

// ---- values ----
static void test_values() {
    CHECK(sizeof kWant / sizeof kWant[0] == THOR_BPWR_NSTEP);
    for (unsigned i = 0; i < THOR_BPWR_NSTEP; ++i) {
        const thor_bpwr_step &s = thor_bpwr_seq[i];
        const W &w = kWant[i];
        if (w.kind == 'T') CHECK(s.kind == THOR_BPWR_K_TLMM && pinOfWin(s.w) == w.pin && s.off == w.reg && s.value == w.value);
        else CHECK(s.kind == THOR_BPWR_K_RPMH && s.w == THOR_BPWR_W_RSC && s.off == w.reg && s.value == w.value);
    }
    // Armada (linux-bottom-20261216.txt:91 off "70:201/0 133:2c0/0 143:201/0"; B0 lit: out high): 0x201 = OE, GPIO, 2 mA, pull-down;
    // 0x2c0 = OE, GPIO, 8 mA, no pull (DT dsi-p-rst-active: drive 8, bias-disable).
    CHECK(THOR_BPWR_CTL_RAIL == 0x201u && THOR_BPWR_CTL_RESET == 0x2c0u);
    CHECK(((THOR_BPWR_CTL_RESET >> 9) & 1u) && ((THOR_BPWR_CTL_RESET >> 6) & 7u) == 3u && (THOR_BPWR_CTL_RESET & 3u) == 0u && thor_bpwr_func(THOR_BPWR_CTL_RESET) == 0u);
    CHECK(((THOR_BPWR_CTL_RAIL >> 9) & 1u) && ((THOR_BPWR_CTL_RAIL >> 6) & 7u) == 0u && (THOR_BPWR_CTL_RAIL & 3u) == 1u && thor_bpwr_func(THOR_BPWR_CTL_RAIL) == 0u);
    const uint64_t want[THOR_BPWR_NWIN] = {0x0f146000, 0x0f18f000, 0x0f185000, 0x17a20000, 0x81c60000};
    const uint32_t bytes[THOR_BPWR_NWIN] = {0x1000, 0x1000, 0x1000, 0x10000, 0x20000};
    for (unsigned w = 0; w < THOR_BPWR_NWIN; ++w) CHECK(thor_bpwr_win_phys[w] == want[w] && thor_bpwr_win_bytes[w] == bytes[w]);
    CHECK(thor_bpwr_win_rw(THOR_BPWR_W_T70) && thor_bpwr_win_rw(THOR_BPWR_W_RSC) && !thor_bpwr_win_rw(THOR_BPWR_W_DB));
    CHECK(thor_bpwr_win_phys[THOR_BPWR_W_RSC] == THOR_IN_RSC_DRV && thor_bpwr_win_bytes[THOR_BPWR_W_RSC] == THOR_IN_RSC_BYTES &&
          thor_bpwr_win_phys[THOR_BPWR_W_DB] == THOR_IN_CMD_DB_BASE && THOR_BPWR_CMD_DB_BYTES == THOR_IN_CMD_DB_BYTES &&
          THOR_BPWR_RSC_TCS_BLOCK == THOR_IN_RSC_TCS_BLOCK && THOR_BPWR_TCS == THOR_IN_RAIL_TCS && THOR_BPWR_RSC_MSGID == THOR_IN_RSC_MSGID);
    for (unsigned i = 0; i < THOR_BPWR_NPINS; ++i) {
        const unsigned p = thor_bpwr_pin[i];
        CHECK(thor_bpwr_win_phys[i] == THOR_BPWR_TLMM_BASE + 0x1000ull * p);
        CHECK(!(p >= 32u && p <= 39u) && p < 210u);
        for (unsigned q : {14u, 15u, 22u, 23u, 102u, 144u, 24u, 25u, 44u, 45u, 12u, 99u, 74u, 75u, 41u, 17u, 109u, 52u, 142u, 137u})
            CHECK(p != q);   // bottom touch, top touch, gamepad, keys, fan, backlight, top panel rail/reset
        for (unsigned w = 0; w < THOR_BTM_NWIN; ++w) CHECK(thor_btm_win_phys[w] != thor_bpwr_win_phys[i]);
    }
    for (unsigned w = 0; w < THOR_BPWR_NWIN; ++w) {
        const uint64_t a = thor_bpwr_win_phys[w], b = a + thor_bpwr_win_bytes[w];
        CHECK(!(a < 0x0c900000ull && b > 0x0c400000ull));      // SPMI arbiter
        CHECK(!(a < 0x0b000000ull && b > 0x0ae00000ull));      // MDSS, DSI, DPU, DISPCC
    }
    CHECK(THOR_BPWR_L13_ADDR == 0x41700u && THOR_BPWR_L13_MV == 3000u && THOR_BPWR_VOLTAGE == 0u && THOR_BPWR_ENABLE == 4u);
    CHECK(thor_bpwr_l13_address_ok(0x41700u) && !thor_bpwr_l13_address_ok(0x41800u) && !thor_bpwr_l13_address_ok(0x41704u) &&
          !thor_bpwr_l13_address_ok(0x31700u) && !thor_bpwr_l13_address_ok(0));
    CHECK(!strcmp(thor_bpwr_l13_name, "ldob13"));
    // Delays: 10 ms after 143 before the pulse, 10 ms after each edge (usleep_range(10000, 11000)), hold 2 s.
    CHECK(thor_bpwr_seq[7].delay_us >= 10000u && thor_bpwr_seq[8].delay_us >= 10000u && thor_bpwr_seq[9].delay_us >= 10000u &&
          thor_bpwr_seq[10].delay_us >= 10000u && THOR_BPWR_HOLD_MS == 2000u && THOR_BPWR_RELEASE == 10u && THOR_BPWR_TEAR == 11u);
    CHECK(THOR_BPWR_START_MS == 40000u);
    // Teardown dependencies: 11 needs 133 as an output (1), 12 the enable (5), 13 143 high (6), 14 70 high (2).
    CHECK(thor_bpwr_seq[11].needs == 1 && thor_bpwr_seq[12].needs == 5 && thor_bpwr_seq[13].needs == 6 && thor_bpwr_seq[14].needs == 2);
    for (unsigned i = 0; i < THOR_BPWR_TEAR; ++i) CHECK(thor_bpwr_seq[i].needs == -1);
    CHECK(TBP_WORDS_USED <= THOR_BPWR_WORDS);
    printf("values: windows, pins 70/143/133, CTL 201/2c0, ldob13 0x41700 3000 mV, %u-entry list as written out here\n", THOR_BPWR_NSTEP);
}

// ---- guard ----
// Independent rule: entry i is admitted at position next (with admitted set done) iff the tuple is entry i's, and either i == next, or
// i is a teardown entry after next and every TLMM teardown entry strictly between max(next, TEAR) and i undoes a step that was never
// admitted.
static bool ruleModel(unsigned next, uint32_t done, unsigned i, unsigned kind, unsigned w, uint32_t off, uint32_t value) {
    if (i >= THOR_BPWR_NSTEP || i < next) return false;
    const W &x = kWant[i];
    const unsigned wantKind = x.kind == 'T' ? THOR_BPWR_K_TLMM : THOR_BPWR_K_RPMH;
    const unsigned wantW = x.kind == 'T' ? (x.pin == 70 ? 0u : x.pin == 143 ? 1u : 2u) : (unsigned)THOR_BPWR_W_RSC;
    if (kind != wantKind || w != wantW || off != x.reg || value != x.value) return false;
    if (i == next) return true;
    if (i < 11) return false;
    static const int undo[4] = {1, 5, 6, 2};   // 133 low undoes 133 CTL, L13B off the enable, 143 low 143 IO high, 70 low 70 IO high
    for (unsigned j = next > 11 ? next : 11; j < i; ++j)
        if (kWant[j].kind == 'T' && ((done >> undo[j - 11]) & 1u)) return false;
    return true;
}
static void test_guard() {
    struct Cand {unsigned kind, w; uint32_t off, value;};
    std::vector<Cand> cands;
    for (unsigned w = 0; w <= THOR_BPWR_NWIN; ++w)
        for (uint32_t off : {0u, 4u, 8u})
            for (uint32_t v : {0u, 1u, 2u, 3u, 0x201u, 0x2c0u, 0x203u, 0x2c3u, 1800u, 3000u, 3200u})
                for (unsigned kind : {0u, 1u}) cands.push_back({kind, w, off, v});
    // Every (next, done) reachable by running a prefix of the on phase and then any subset of the teardown, every candidate, every step
    // name 0..16: the guard agrees with the rule, and admitting moves next to step + 1 and sets its done bit.
    unsigned checked = 0, admittedTotal = 0;
    for (unsigned prefix = 0; prefix <= THOR_BPWR_TEAR; ++prefix)
        for (uint32_t tear = 0; tear < 16u; ++tear) {
            // done: the prefix, plus a pattern of earlier teardown entries; next: just past the last admitted entry.
            uint32_t done = (1u << prefix) - 1u;
            unsigned next = prefix;
            for (unsigned t = 0; t < 4; ++t) if ((tear >> t) & 1u) {done |= 1u << (11 + t); next = 12 + t;}
            if (tear && prefix < THOR_BPWR_TEAR && next < 11) continue;
            for (const Cand &c : cands)
                for (unsigned step = 0; step < THOR_BPWR_NSTEP + 2; ++step) {
                    unsigned n = next; uint32_t d = done;
                    const bool got = thor_bpwr_seq_take(&n, &d, step, c.kind, c.w, c.off, c.value, 2) != 0;
                    const bool want = ruleModel(next, done, step, c.kind, c.w, c.off, c.value);
                    if (got != want && checked < 1000000)
                        printf("  guard: next %u done %x step %u kind %u w %u off %u v %x: got %d want %d\n", next, done, step, c.kind, c.w, c.off, c.value, got, want);
                    CHECK(got == want);
                    if (got) {CHECK(n == step + 1 && d == (done | 1u << step)); ++admittedTotal;}
                    else CHECK(n == next && d == done);
                    unsigned n2 = next; uint32_t d2 = done;
                    CHECK(!thor_bpwr_seq_take(&n2, &d2, step, c.kind, c.w, c.off, c.value, 1));
                    CHECK(!thor_bpwr_seq_take(&n2, &d2, step, c.kind, c.w, c.off, c.value, 3));
                    ++checked;
                }
        }
    // Named cases.
    {
        unsigned n = 0; uint32_t d = 0;
        for (unsigned i = 0; i < 4; ++i) CHECK(thor_bpwr_seq_take(&n, &d, i, thor_bpwr_seq[i].kind, thor_bpwr_seq[i].w, thor_bpwr_seq[i].off, thor_bpwr_seq[i].value, 2));
        CHECK(!thor_bpwr_seq_take(&n, &d, 2, THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 2, 2));             // no repeat
        CHECK(!thor_bpwr_seq_take(&n, &d, 6, THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 2, 2));            // no skipping ahead
        CHECK(!thor_bpwr_seq_take(&n, &d, 9, THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 0, 2));            // pulse low out of turn
        CHECK(!thor_bpwr_seq_take(&n, &d, 14, THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 0, 2));            // 133 low first
        CHECK(!thor_bpwr_seq_take(&n, &d, 11, THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 2, 2));           // wrong value for 11
        CHECK(thor_bpwr_seq_take(&n, &d, 11, THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 0, 2) && n == 12);
        CHECK(thor_bpwr_seq_take(&n, &d, 14, THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 0, 2) && n == 15);   // 12, 13 passed over
        for (unsigned i = 0; i < THOR_BPWR_NSTEP; ++i)
            CHECK(!thor_bpwr_seq_take(&n, &d, i, thor_bpwr_seq[i].kind, thor_bpwr_seq[i].w, thor_bpwr_seq[i].off, thor_bpwr_seq[i].value, 2));
    }
    {
        unsigned n = 0; uint32_t d = 0;
        for (unsigned i = 0; i < 8; ++i) CHECK(thor_bpwr_seq_take(&n, &d, i, thor_bpwr_seq[i].kind, thor_bpwr_seq[i].w, thor_bpwr_seq[i].off, thor_bpwr_seq[i].value, 2));
        CHECK(!thor_bpwr_seq_take(&n, &d, 14, THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 0, 2));
        CHECK(!thor_bpwr_seq_take(&n, &d, 13, THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 0, 2));
        CHECK(thor_bpwr_seq_take(&n, &d, 11, THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 0, 2));
        CHECK(thor_bpwr_seq_take(&n, &d, 13, THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 0, 2));            // disable passed over
        CHECK(!thor_bpwr_seq_take(&n, &d, 12, THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, 0, 2));        // and cannot come back
        CHECK(thor_bpwr_seq_take(&n, &d, 14, THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 0, 2));
    }
    printf("guard: %u (position, candidate, step) checks against the independent rule, %u admitted; repeats, skips and going back refused\n",
           checked, admittedTotal);
}

// ---- rsc ----
static void test_rsc() {
    for (uint32_t drv : {0x20000u, 0x30000u}) {
        const QcomRscLayout l = qcom_rsc_layout(drv);
        const struct {uint32_t a, d;} votes[3] = {{0x41700, 3000}, {0x41704, 1}, {0x41704, 0}};
        for (auto v : votes) {
            uint32_t a = v.a, d = v.d;
            QcomRpmhWrite w[16];
            const unsigned n = qcom_rpmh_active_request(&l, 2, &a, &d, 1, w, 16);
            CHECK(n == 9);
            for (unsigned i = 0; i < n; ++i) {
                const uint32_t off = THOR_BPWR_RSC_TCS_BLOCK + w[i].offset;
                CHECK(thor_bpwr_rsc_store_ok(&l, off, w[i].value, a, d));
                CHECK(!thor_bpwr_rsc_store_ok(&l, off, w[i].value ^ 0x40000000u, a, d));
                CHECK(!thor_bpwr_rsc_store_ok(&l, w[i].offset, w[i].value, a, d) || w[i].offset >= THOR_BPWR_RSC_TCS_BLOCK);
            }
            const unsigned m = qcom_rpmh_finish(&l, 2, w, 16);
            for (unsigned i = 0; i < m; ++i) CHECK(thor_bpwr_rsc_store_ok(&l, THOR_BPWR_RSC_TCS_BLOCK + w[i].offset, w[i].value, a, d));
            for (unsigned t : {0u, 1u, 3u}) {
                QcomRpmhWrite o[16];
                const unsigned k2 = qcom_rpmh_active_request(&l, t, &a, &d, 1, o, 16);
                for (unsigned i = 0; i < k2; ++i)
                    if (o[i].offset != l.irq_clear) CHECK(!thor_bpwr_rsc_store_ok(&l, THOR_BPWR_RSC_TCS_BLOCK + o[i].offset, o[i].value, a, d));
            }
            // The exact admitted set for this request: 10 (offset, value) pairs.
            unsigned admitted = 0;
            const uint32_t vals[] = {0, 1, 2, 4, 7, 1800, 3000, 3200, 0x10108, 1u << 16, (1u << 16) | (1u << 24), 0x41700, 0x41704, 0x41800, 0xffffffffu};
            for (uint32_t off = 0; off + 4 <= 0x10000 + 64; off += 4)
                for (uint32_t x : vals) admitted += thor_bpwr_rsc_store_ok(&l, off, x, a, d) ? 1u : 0u;
            CHECK(admitted == 1 + 3 + 1 + 2 + 1 + 1 + 1);
        }
        // Votes not on the list: never admitted at any offset.
        const struct {uint32_t a, d;} bad[] = {{0x41700, 1800}, {0x41700, 3200}, {0x41700, 0}, {0x41704, 2}, {0x41708, 7}, {0x41800, 3000},
                                               {0x41804, 1}, {0x40b04, 1}, {0x40a00, 3000}, {0x41700, 3008}};
        for (auto v : bad) {
            unsigned admitted = 0;
            for (uint32_t off = 0; off + 4 <= 0x10000; off += 4)
                for (uint32_t x : {0u, 1u, 0x10108u, 1u << 16, v.a, v.d}) admitted += thor_bpwr_rsc_store_ok(&l, off, x, v.a, v.d) ? 1u : 0u;
            CHECK(admitted == 0);
        }
        CHECK(thor_bpwr_cmd_status(&l) - THOR_BPWR_RSC_TCS_BLOCK - l.tcs_stride * 2 == (drv >= 0x30000u ? 0x40u : 0x3cu));
    }
    // The request word and its done rule are the T12/T14 ones.
    uint32_t r = 12345;
    for (unsigned i = 0; i < 20000; ++i) {
        r ^= r << 13; r ^= r >> 17; r ^= r << 5;
        const uint32_t us = r % 300000u, st = (r >> 3) & 0x10100u, before = (r >> 7) & 0x10000u;
        const int irq = (r >> 11) & 1, sent = (r >> 12) & 1;
        const uint32_t a = thor_bpwr_req_word(us, irq, st, sent, before), b = thor_in_rail_req_word(us, irq, st, sent, before);
        CHECK(a == b && thor_bpwr_req_done(a) == thor_in_rail_req_done(b));
    }
    printf("rsc: 9 + 3 TCS 2 writes per request admitted (10 distinct), both layouts; off-list votes and other TCSs refused; request word = T12's\n");
}

// ---- plan on a model ----
struct Model {
    // TLMM: CTL/IO per pin window; IO reads back the out bit as bit 1 and (when OE) the pad level as bit 0.
    uint32_t ctl[THOR_BPWR_NPINS], out[THOR_BPWR_NPINS];
    uint64_t t = 40000000;                 // us
    QcomRscLayout l = qcom_rsc_layout(0x30000);
    unsigned next = 0; uint32_t done = 0;  // the guard's state (as ThorBpwr.cpp keeps it)
    std::vector<std::string> log;          // "T pin reg value @t" / "V off value @t" / "H @t" / "O stage @t"
    std::vector<uint64_t> tl;
    int refuseStore = -1, voteFail = -1, voteMode = 0;   // inject: refuse the store of entry i; vote i: 1 not sent, 2 sent not acked
    unsigned storeCount = 0, holds = 0, observes = 0;
    bool l13on = false;
    unsigned l13mv = 0;
};
static int mStore(void *c, unsigned step, unsigned w, uint32_t off, uint32_t value) {
    Model *m = static_cast<Model *>(c);
    if ((int)step == m->refuseStore) return 0;      // injected: the store is refused (nothing admitted, nothing stored)
    unsigned n = m->next; uint32_t d = m->done;
    if (!thor_bpwr_seq_take(&n, &d, step, THOR_BPWR_K_TLMM, w, off, value, 2)) return 0;
    m->next = n; m->done = d;
    if (off == THOR_BPWR_CTL) m->ctl[w] = value; else m->out[w] = value;
    ++m->storeCount;
    char b[96]; snprintf(b, sizeof b, "T %u %u %x", thor_bpwr_pin[w], off, value);
    m->log.push_back(b); m->tl.push_back(m->t);
    m->t += 3;
    return 1;
}
static uint32_t mVote(void *c, unsigned step, uint32_t off, uint32_t value) {
    Model *m = static_cast<Model *>(c);
    unsigned n = m->next; uint32_t d = m->done;
    if (!thor_bpwr_seq_take(&n, &d, step, THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, off, value, 2)) return 0;
    m->next = n; m->done = d;
    const int i = (int)step;
    if (i == m->voteFail && m->voteMode == 1) return 0;   // lock or TCS busy: nothing sent
    // The request's RSC stores, each through the RSC guard.
    uint32_t a = THOR_BPWR_L13_ADDR + off, dd = value;
    QcomRpmhWrite w[16];
    const unsigned k = qcom_rpmh_active_request(&m->l, 2, &a, &dd, 1, w, 16);
    for (unsigned j = 0; j < k; ++j) CHECK(thor_bpwr_rsc_store_ok(&m->l, THOR_BPWR_RSC_TCS_BLOCK + w[j].offset, w[j].value, a, dd));
    const unsigned f = qcom_rpmh_finish(&m->l, 2, w, 16);
    for (unsigned j = 0; j < f; ++j) CHECK(thor_bpwr_rsc_store_ok(&m->l, THOR_BPWR_RSC_TCS_BLOCK + w[j].offset, w[j].value, a, dd));
    char b[96]; snprintf(b, sizeof b, "V %u %u", off, value);
    m->log.push_back(b); m->tl.push_back(m->t);
    m->t += 80;
    if (i == m->voteFail && m->voteMode == 2) return thor_bpwr_req_word(100000, 0, 0x100, 1, 0);   // issued, never completed
    if (off == THOR_BPWR_VOLTAGE) m->l13mv = value; else m->l13on = value != 0;
    return thor_bpwr_req_word(80, 1, 0x10100, 1, 0);
}
static uint32_t mRead(void *c, unsigned w, uint32_t off) {
    Model *m = static_cast<Model *>(c);
    if (w >= THOR_BPWR_NPINS) return 0xdeadbeefu;
    if (off == THOR_BPWR_CTL) return m->ctl[w];
    const bool oe = (m->ctl[w] >> 9) & 1u;
    return (m->out[w] & 2u) | (oe ? (m->out[w] >> 1) & 1u : 0u);
}
static uint32_t mNow(void *c) {return (uint32_t)static_cast<Model *>(c)->t;}
static void mSleep(void *c, uint32_t us) {static_cast<Model *>(c)->t += us;}
static uint32_t gTouchFrames;
static void mObserve(void *c, unsigned stage) {
    Model *m = static_cast<Model *>(c);
    char b[32]; snprintf(b, sizeof b, "O %u", stage);
    m->log.push_back(b); m->tl.push_back(m->t);
    ++m->observes;
    (void)gTouchFrames;
}
static void mHold(void *c) {
    Model *m = static_cast<Model *>(c);
    ++m->holds;
    m->log.push_back("H"); m->tl.push_back(m->t);
    m->t += 15000;   // the display snapshot h
}
static const thor_bpwr_ops kModelOps = {mStore, mVote, mRead, mNow, mSleep, mObserve, mHold};
static void initModel(Model &m) {for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p) {m.ctl[p] = 0x1; m.out[p] = 0;}}   // MAC handover: 1/0

static void test_plan() {
    // The good run.
    {
        Model m; initModel(m);
        static uint32_t k[THOR_BPWR_WORDS];
        memset(k, 0, sizeof k);
        const int rc = thor_bpwr_plan(&kModelOps, &m, k);
        CHECK(rc == 5 && k[TBP_STATE] == 5u);
        CHECK((k[TBP_FLAGS] & (THOR_BPWR_F_ON | THOR_BPWR_F_HOLD | THOR_BPWR_F_OFF)) == (THOR_BPWR_F_ON | THOR_BPWR_F_HOLD | THOR_BPWR_F_OFF));
        CHECK(!(k[TBP_FLAGS] & THOR_BPWR_F_EARLY) && m.holds == 1 && m.observes == 4 && m.next == THOR_BPWR_NSTEP);
        // The order, against the independent list.
        std::vector<std::string> writes;
        std::vector<uint64_t> wt;
        uint64_t holdAt = 0;
        std::vector<uint64_t> obs;
        for (size_t i = 0; i < m.log.size(); ++i) {
            if (m.log[i][0] == 'T' || m.log[i][0] == 'V') {writes.push_back(m.log[i]); wt.push_back(m.tl[i]);}
            else if (m.log[i] == "H") holdAt = m.tl[i];
            else obs.push_back(m.tl[i]);
        }
        CHECK(writes.size() == THOR_BPWR_NSTEP);
        {   // log order: O0, writes 0..10, H, O1, writes 11..14, O2, O3
            std::string order;
            for (auto &x : m.log) order += x[0] == 'O' ? x[2] : x[0] == 'H' ? 'H' : 'w';
            CHECK(order == "0wwwwwwwwwwwH1wwww23");
        }
        for (unsigned i = 0; i < THOR_BPWR_NSTEP && i < writes.size(); ++i) {
            char b[96];
            if (kWant[i].kind == 'T') snprintf(b, sizeof b, "T %u %u %x", kWant[i].pin, kWant[i].reg, kWant[i].value);
            else snprintf(b, sizeof b, "V %u %u", kWant[i].reg, kWant[i].value);
            if (writes[i] != b) printf("  plan: write %u is %s, want %s\n", i, writes[i].c_str(), b);
            CHECK(writes[i] == b);
        }
        // Delays (model time): 143 CTL (7) to reset H (8) >= 10 ms; H (8) -> L (9) -> H (10) >= 10 ms each; hold >= 2 s from release (10)
        // to reset low (11), the hold snapshot inside it; rails go up before the pulse and down after the reset is asserted.
        CHECK(wt[8] - wt[7] >= 10000 && wt[9] - wt[8] >= 10000 && wt[10] - wt[9] >= 10000);
        CHECK(wt[11] - wt[10] >= 2000000 && wt[11] - wt[10] < 2100000);
        CHECK(holdAt > wt[10] && holdAt < wt[11]);
        CHECK(wt[6] > wt[5] && wt[5] > wt[4] && wt[4] > wt[3]);
        CHECK(obs.size() == 4 && obs[0] <= wt[0] && obs[1] > holdAt && obs[1] <= wt[11] && obs[2] > wt[14] && obs[3] - obs[2] >= 1000000);
        // Readbacks: before 1/0, hold: outputs high, end: outputs low with the written CTL; L13B off at 3000 mV.
        const uint32_t *p0 = k + TBP_PIN, *ph = p0 + 2 * THOR_BPWR_NPINS, *pe = ph + 2 * THOR_BPWR_NPINS;
        for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p) {
            CHECK(p0[2 * p] == 1u && p0[2 * p + 1] == 0u);
            CHECK(ph[2 * p] == (p == 2 ? 0x2c0u : 0x201u) && ph[2 * p + 1] == 3u);
            CHECK(pe[2 * p] == (p == 2 ? 0x2c0u : 0x201u) && pe[2 * p + 1] == 0u);
        }
        CHECK(!m.l13on && m.l13mv == 3000u);
        CHECK(k[TBP_HOLD_US] >= 2000000u && k[TBP_HOLD_US] < 2100000u && k[TBP_SNAP_US] == 15000u);
        for (unsigned i = 0; i < THOR_BPWR_NSTEP; ++i) CHECK(k[TBP_STEP + 2 * i] != 0);
        CHECK(k[TBP_STEP + 2 * 3 + 1] == (THOR_BPWR_R_OK | 3u));                    // after 70 CTL: 70 reads out 1 / in 1
        CHECK(k[TBP_STEP + 2 * 10 + 1] == (THOR_BPWR_R_OK | 3u | 3u << 4 | 3u << 8));
        CHECK(k[TBP_STEP + 2 * 14 + 1] == THOR_BPWR_R_OK);
    }
    // Every single failure in the on phase: the teardown undoes exactly what went up, in order, and nothing more; no hold.
    unsigned cases = 0;
    for (unsigned fail = 0; fail < THOR_BPWR_TEAR; ++fail)
        for (int mode : {0, 1, 2}) {
            const bool isVote = thor_bpwr_seq[fail].kind == THOR_BPWR_K_RPMH;
            if (isVote != (mode != 0)) continue;
            ++cases;
            Model m; initModel(m);
            if (isVote) {m.voteFail = (int)fail; m.voteMode = mode;} else m.refuseStore = (int)fail;
            static uint32_t k[THOR_BPWR_WORDS];
            memset(k, 0, sizeof k);
            const int rc = thor_bpwr_plan(&kModelOps, &m, k);
            CHECK(rc == -30 - (int)fail && (k[TBP_FLAGS] & THOR_BPWR_F_EARLY) && k[TBP_FAIL_STEP] == fail && m.holds == 0);
            for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p) CHECK((m.out[p] & 2u) == 0u);      // every pin driven low or never driven
            CHECK(!m.l13on);
            // The teardown entries run: exactly those whose step went out.
            const bool sent5 = fail > 5 || (fail == 5 && mode == 2);
            const bool want[4] = {fail > 1, sent5, fail > 6, fail > 2};
            for (unsigned t = 0; t < 4; ++t) CHECK((k[TBP_STEP + 2 * (THOR_BPWR_TEAR + t)] != 0) == want[t]);
            CHECK((k[TBP_FLAGS] & THOR_BPWR_F_OFF) != 0 || (fail == 5 && mode == 2));
        }
    // A pin not in GPIO function at the start: nothing stored, nothing voted.
    for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p) {
        Model m; initModel(m);
        m.ctl[p] = 0x7;   // function 1
        static uint32_t k[THOR_BPWR_WORDS];
        memset(k, 0, sizeof k);
        CHECK(thor_bpwr_plan(&kModelOps, &m, k) == -20 && m.storeCount == 0 && m.next == 0 && (k[TBP_FLAGS] & THOR_BPWR_F_PRE));
    }
    printf("plan: write order = the list, 10 ms / H-L-H 10 ms / 2 s hold with the snapshot inside, every rail low at the end; %u failure cases tear down exactly what went up\n", cases);
}

// ---- cmd-db ----
static void put_le(uint8_t *p, uint32_t v, unsigned n) {for (unsigned i = 0; i < n; ++i) p[i] = (uint8_t)(v >> (8 * i));}
static void test_cmd_db() {
    static uint8_t db[0x20000];
    const char *names[] = {"ldob12", "ldob13", "ldob14"};
    const uint32_t addrs[] = {0x40a00, 0x41700, 0x41800};
    memset(db, 0, sizeof db);
    put_le(db + 4, QCOM_CMD_DB_MAGIC, 4);
    put_le(db + 8, 4, 2); put_le(db + 10, 0, 2); put_le(db + 12, 0x400, 2); put_le(db + 14, 3, 2);
    for (unsigned e = 0; e < 3; ++e) {
        uint8_t *entry = db + 144 + 24 * e;
        memcpy(entry, names[e], strlen(names[e]));
        put_le(entry + 16, addrs[e], 4);
    }
    QcomRpmhResource r;
    CHECK(qcom_cmd_db_find(db, sizeof db, thor_bpwr_l13_name, &r) == QcomRpmhOk && r.address == 0x41700u && thor_bpwr_l13_address_ok(r.address));
    put_le(db + 144 + 24 + 16, 0x41800, 4);
    CHECK(qcom_cmd_db_find(db, sizeof db, thor_bpwr_l13_name, &r) == QcomRpmhOk && !thor_bpwr_l13_address_ok(r.address));
    printf("cmd-db: ldob13 found by name; only 0x41700 accepted\n");
}

// ---- verdict and rows ----
static void goodK(uint32_t *k) {
    Model m; initModel(m);
    memset(k, 0, THOR_BPWR_WORDS * sizeof *k);
    thor_bpwr_plan(&kModelOps, &m, k);
    for (unsigned s = 0; s < THOR_BPWR_NTOUCH; ++s) {
        uint32_t *t = k + TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * s;
        t[0] = 40000 + 1000 * s; t[1] = 4; t[2] = 600 + 130 * s; t[3] = 0;
    }
    k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * 2 + 2] = k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * 1 + 2];   // the 25 ms teardown: no new frame
}
struct Emit {std::vector<std::string> rows; size_t bytes = 0; int widest = 0;};
static void emitRow(void *ctx, const char *row, unsigned size) {
    Emit *e = static_cast<Emit *>(ctx);
    const size_t n = strnlen(row, size);
    CHECK(n + 1 < size);
    e->rows.push_back(std::string(row, n));
    e->bytes += n + 1;
    if ((int)n > e->widest) e->widest = (int)n;
}
static void test_verdict_rows() {
    static uint32_t k[THOR_BPWR_WORDS];
    uint32_t v[TBPV_WORDS];
    goodK(k);
    thor_bpwr_verdict(k, v);
    CHECK(v[TBPV_PASS] == 1 && v[TBPV_ON] == 1 && v[TBPV_OFF] == 1 && v[TBPV_ACK] == 7 && v[TBPV_TOUCH] == 1);
    goodK(k); k[TBP_PIN + 2 * (THOR_BPWR_NPINS * 1 + 1) + 1] = 2;     // 143 not high at the hold
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_PASS] && !v[TBPV_ON] && v[TBPV_OFF]);
    goodK(k); k[TBP_PIN + 2 * (THOR_BPWR_NPINS * 2 + 2) + 1] = 3;     // 133 still high after the teardown
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_PASS] && v[TBPV_ON] && !v[TBPV_OFF]);
    goodK(k); k[TBP_PIN + 2 * (THOR_BPWR_NPINS * 2 + 0)] = 0x1;       // 70 CTL changed after the teardown
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_OFF]);
    goodK(k); k[TBP_STEP + 2 * 12 + 1] = thor_bpwr_req_word(100000, 0, 0x100, 1, 0);   // disable not acked
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_PASS] && v[TBPV_ACK] == 3);
    goodK(k); k[TBP_STEP + 2 * 4 + 1] = thor_bpwr_req_word(10, 0, 0x10100, 1, 0x10000);   // stale completion bit only
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_PASS] && v[TBPV_ACK] == 6);
    goodK(k); k[TBP_REF] = 1;
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_PASS] && v[TBPV_ON] && v[TBPV_OFF]);
    goodK(k); k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * 1 + 2] = k[TBP_TOUCH + 2];   // no frames across the hold
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_PASS] && v[TBPV_TOUCH] == 0);
    goodK(k); k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * 3 + 3] = 1;                 // a failed frame in the last second
    thor_bpwr_verdict(k, v); CHECK(v[TBPV_TOUCH] == 0);
    goodK(k); k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * 3 + 2] = k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * 2 + 2];   // stopped after the teardown
    thor_bpwr_verdict(k, v); CHECK(v[TBPV_TOUCH] == 0);
    goodK(k); k[TBP_TOUCH + 1] = 0;                                             // thor-btm not running
    thor_bpwr_verdict(k, v); CHECK(v[TBPV_TOUCH] == 2 && !v[TBPV_PASS]);
    goodK(k); k[TBP_STATE] = (uint32_t)-35;
    thor_bpwr_verdict(k, v); CHECK(!v[TBPV_ON] && !v[TBPV_OFF] && !v[TBPV_PASS]);

    // Rows: the good record, then the worst case (every word 0xffffffff).
    Emit e;
    goodK(k);
    thor_bpwr_rows(k, emitRow, &e);
    CHECK(e.rows.size() == 1 + 3 + THOR_BPWR_NSTEP + 3 + THOR_BPWR_NTOUCH + 1);
    for (auto &r : e.rows) CHECK(r.rfind("[thor bdisp] B2 ", 0) == 0);
    CHECK(e.rows.back() == "[thor bdisp] B2 V pass=1 on=1 off=1 ack=7 touch=1");
    bool p70 = false;
    for (auto &r : e.rows) if (r.rfind("[thor bdisp] B2 Ph ", 0) == 0) p70 = r.find(" 70:201/3 143:201/3 133:2c0/3") != std::string::npos;
    CHECK(p70);
    for (unsigned i = 0; i < THOR_BPWR_NSTEP; ++i) CHECK(e.rows[4 + i].find(thor_bpwr_step_name[i]) != std::string::npos);
    Emit w;
    for (unsigned i = 0; i < THOR_BPWR_WORDS; ++i) k[i] = 0xffffffffu;
    k[TBP_STATE] = 0x80000000u;
    thor_bpwr_rows(k, emitRow, &w);
    CHECK(w.widest + 1 <= 240);
    // Skipped steps.
    goodK(k); k[TBP_STEP + 2 * 12] = 0;
    Emit s;
    thor_bpwr_rows(k, emitRow, &s);
    CHECK(s.rows[4 + 12] == "[thor bdisp] B2 E12 -- l13b en 0");
    // Off: no rows.
    {static uint32_t z[THOR_BPWR_WORDS]; Emit o; thor_bpwr_rows(z, emitRow, &o); CHECK(o.rows.empty());}
    // BootLog.c: includes the header for the rows, calls them once, after the [thor bdisp] rows; the tag covers "[thor bdisp] B2".
    char path[512];
    snprintf(path, sizeof path, "%s", __FILE__);
    char *slash = strrchr(path, '/');
    snprintf(slash ? slash + 1 : path, sizeof path - (size_t)(slash ? slash + 1 - path : 0), "BootLog.c");
    FILE *fp = fopen(path, "rb");
    CHECK(fp != nullptr);
    if (fp) {
        static char text[1 << 21];
        const size_t len = fread(text, 1, sizeof text - 1, fp);
        fclose(fp);
        text[len] = 0;
        unsigned calls = 0;
        for (const char *p = strstr(text, "thor_bpwr_rows("); p; p = strstr(p + 1, "thor_bpwr_rows(")) ++calls;
        CHECK(calls == 1);
        CHECK(strstr(text, "#define THOR_BPWR_SN BL_SN\n#define THOR_BPWR_ROWS\n#include \"ThorBpwr.h\"") != nullptr);
        CHECK(strstr(text, "#define THOR_BPWR_CONST __attribute__((section(\"__DATA_CONST,__const\")))") != nullptr);
        const char *a = strstr(text, "thor_bdisp_rows(native_thor_bdisp"), *b = strstr(text, "thor_bpwr_rows(native_thor_bpwr");
        CHECK(a && b && a < b);
        CHECK(strstr(text, "{\"thor bdisp\", LogPower}") != nullptr);
    }
    printf("verdict: pass on the good record; on/off/ack/ref/touch each break it\n");
    printf("rows: %zu rows, %zu bytes for the good record; widest worst case %d chars (limit 239 + newline), %zu bytes\n", e.rows.size(), e.bytes,
           w.widest, w.bytes);
    CHECK(w.bytes <= 4096);
}

int main() {
    test_values();
    test_guard();
    test_rsc();
    test_plan();
    test_cmd_db();
    test_verdict_rows();
    if (failures) {printf("ThorBpwrTests: %d FAILED\n", failures); return 1;}
    printf("ThorBpwrTests: all passed\n");
    return 0;
}
