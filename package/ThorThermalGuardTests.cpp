// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorThermalGuard.h (ThorThermalGuard.cpp, thor-thermal-guard=1) and the floor rule of ThermalLevel.h: trip timing at
// 105 and 60 C, holds broken by single samples, stale gaps, invalid values, the after gate, the one-shot latch, the fan-fault rules and
// the floor's clear delay, the fakefan token (and the kernel file's only way to set it), the [thor guard] row texts, and a replay of
// every [thermal] / [thor fan] S,R row of T19..T22 (tests/thor-guard-replay, extracted from hw/thor/probe2, see SOURCES.txt).
// Build: c++ -std=c++17 -Wall -Wextra -Werror package/ThorThermalGuardTests.cpp -o thorguard-tests && ./thorguard-tests
// tests/thor_guard_mutants.py runs the same file against mutated copies of the header; each mutant must fail.
#include "ThorThermalGuard.h"
#include "ThermalLevel.h"
#include "ThorFan.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

static std::string here(const char *rel) {
    std::string p = __FILE__;
    const size_t slash = p.rfind('/');
    return (slash == std::string::npos ? std::string() : p.substr(0, slash + 1)) + rel;
}
static std::string slurp(const std::string &path) {
    FILE *fp = fopen(path.c_str(), "rb");
    if (!fp) return std::string();
    std::string s;
    char buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, fp)) > 0) s.append(buf, n);
    fclose(fp);
    return s;
}

// A guard fed by a fake ThermalProbe: every fresh() call advances the sample count; stale() repeats it.
struct Sim {
    thor_guard_cfg c;
    thor_guard_state s;
    uint64_t t = 0;
    uint32_t samples = 100;
    int fires = 0;
    uint64_t fire_t = 0;
    Sim(uint32_t mc, uint32_t ms, uint32_t after = 0, uint32_t fake = 0) {thor_guard_cfg_make(&c, mc, ms, after, fake); thor_guard_init(&s);}
    int tick(int ready, uint32_t n, const int32_t g[THOR_GUARD_GROUPS]) {
        const int a = thor_guard_temp_step(&s, &c, t, ready, n, g);
        if (a == THOR_GUARD_ACT_FIRE) {++fires; fire_t = t;}
        t += THOR_GUARD_TICK_MS;
        return a;
    }
    int fresh(int32_t hot, int group = 2) {
        int32_t g[THOR_GUARD_GROUPS];
        for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) g[i] = 45000;
        g[group] = hot;
        return tick(1, ++samples, g);
    }
    int freshv(const int32_t g[THOR_GUARD_GROUPS]) {return tick(1, ++samples, g);}
    int stale(int32_t hot = 120000) {
        int32_t g[THOR_GUARD_GROUPS];
        for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) g[i] = hot;
        return tick(1, samples, g);
    }
    int notready() {
        int32_t g[THOR_GUARD_GROUPS];
        for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) g[i] = THOR_GUARD_TEMP_NONE;
        return tick(0, 0, g);
    }
};

static void test_constants() {
    CHECK(THOR_GUARD_GROUPS == THERMAL_GROUPS && THOR_GUARD_TEMP_NONE == THERMAL_NONE);
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) CHECK(!strcmp(thor_guard_group_name((int)g), thermal_group_name[g]));
    CHECK(!strcmp(thor_guard_group_name(-1), "-") && !strcmp(thor_guard_group_name(8), "-"));
    CHECK(THOR_GUARD_FAN_STALL_MS >= 2u * THOR_FAN_TACH_PERIOD_MS + 5000u);
    CHECK(THOR_FAN_TACH_RECHECK_DUTY == THOR_GUARD_FAN_DUTY_MIN);
    CHECK(thor_fan_tach_gap_ms(45, 0) == 2000u && thor_fan_tach_gap_ms(44, 0) == 10000u && thor_fan_tach_gap_ms(150, 2100) == 10000u);
    CHECK(THOR_GUARD_FLOOR_LEVEL == THERMAL_LEVEL_HEAVY && THOR_GUARD_FAN_F_HELD == THOR_FAN_F_HELD);
    CHECK(THOR_GUARD_GROUPS == THOR_FAN_THERMAL_GROUPS);
    CHECK(TGW_WORDS <= THOR_GUARD_WORDS);
    thor_guard_cfg c;
    thor_guard_cfg_make(&c, 0, 0, 0, 0);
    CHECK(c.mc == 50000 && c.hold_ms == 500 && c.after_s == 0 && c.fake_s == 0);
    thor_guard_cfg_make(&c, 4000000000u, 4000000000u, 4000000000u, 4000000000u);
    CHECK(c.mc == 110000 && c.hold_ms == 10000 && c.after_s == 86400 && c.fake_s == 86400);
    thor_guard_cfg_make(&c, THOR_GUARD_MC_DEFAULT, THOR_GUARD_MS_DEFAULT, 0, 0);
    CHECK(c.mc == 105000 && c.hold_ms == 2000);
    thor_guard_cfg_make(&c, 60000, 2000, 180, 0);
    CHECK(c.mc == 60000 && c.after_s == 180);
}

// The trip happens on the tick hold ms after the first tick at or above the threshold (ticks every 200 ms: the 11th at 2000 ms).
static void test_trip_timing() {
    for (int32_t mc : {105000, 60000}) {
        for (uint32_t hold : {500u, 2000u, 10000u}) {
            Sim a(mc, hold);
            for (int i = 0; i < 5; ++i) a.fresh(mc - 1);
            const uint64_t start = a.t;
            int n = 0;
            while (!a.fires && n < 200) {a.fresh(mc); ++n;}
            const uint32_t due = (hold + THOR_GUARD_TICK_MS - 1) / THOR_GUARD_TICK_MS * THOR_GUARD_TICK_MS;   // first tick >= hold
            CHECK(a.fires == 1 && a.fire_t == start + due && (uint32_t)n == due / THOR_GUARD_TICK_MS + 1);
            CHECK(a.s.fire_mc == mc && a.s.fire_group == 2 && a.s.fired == 1);
        }
        Sim below(mc, 2000);
        for (int i = 0; i < 2000; ++i) below.fresh(mc - 1);
        CHECK(below.fires == 0 && below.s.max == mc - 1);
    }
    // the hottest group is the one recorded, and the highest valid group decides
    Sim g(105000, 2000);
    int32_t v[THOR_GUARD_GROUPS] = {50000, 60000, 70000, 80000, 106000, 90000, 40000, 30000};
    for (int i = 0; i < 11; ++i) g.freshv(v);
    CHECK(g.fires == 1 && g.s.fire_group == 4 && g.s.fire_mc == 106000);
    // 150000 is valid (upper edge), -40000 too
    Sim edge(105000, 500);
    for (int i = 0; i < 3; ++i) edge.fresh(150000);
    CHECK(edge.fires == 0);   // 400 ms
    edge.fresh(150000);       // 600 ms >= 500
    CHECK(edge.fires == 1 && edge.s.invalid == 0);
}

static void test_spikes() {
    // a single sample below the threshold at 1800 ms restarts the hold
    Sim a(105000, 2000);
    for (int i = 0; i < 10; ++i) a.fresh(106000);    // 0..1800 ms
    a.fresh(104000);
    CHECK(a.fires == 0 && a.s.above == 0);
    const uint64_t restart = a.t;
    while (!a.fires && a.t < restart + 5000) a.fresh(106000);
    CHECK(a.fires == 1 && a.fire_t == restart + 2000);
    // single spikes above, one tick each, never trip
    Sim b(105000, 2000);
    for (int i = 0; i < 3000; ++i) b.fresh(i % 2 ? 130000 : 60000);
    CHECK(b.fires == 0 && b.s.max == 130000);
    for (int i = 0; i < 3000; ++i) b.fresh(i % 10 < 9 ? 130000 : 60000);   // 1.8 s above, one below, repeated
    CHECK(b.fires == 0);
    // with the shortest hold, two in a row are not enough (500 ms needs 3 ticks)
    Sim c(105000, 500);
    for (int i = 0; i < 300; ++i) c.fresh(i % 3 == 2 ? 60000 : 120000);
    CHECK(c.fires == 0);
}

static void test_stale() {
    // stale ticks (count not advanced) and not-ready ticks never count as readings
    Sim a(60000, 500);
    for (int i = 0; i < 100; ++i) a.notready();
    CHECK(a.fires == 0 && a.s.fresh == 0 && a.s.stale == 100);
    a.fresh(50000);
    for (int i = 0; i < 100; ++i) a.stale(120000);
    for (int i = 0; i < 100; ++i) a.notready();
    CHECK(a.fires == 0 && a.s.fresh == 1 && a.s.stale == 300 && a.s.max == 50000);
    // a gap of 1000 ms between fresh valid ticks keeps the run, longer ends it
    Sim keep(105000, 2000);
    keep.fresh(110000);                                  // t=0
    for (int i = 0; i < 4; ++i) keep.stale();            // 200..800
    keep.fresh(110000);                                  // 1000: gap 1000, kept
    CHECK(keep.s.above && keep.s.above_ms == 1000);
    for (int i = 0; i < 4; ++i) keep.stale();
    keep.fresh(110000);                                  // 2000: trips
    CHECK(keep.fires == 1 && keep.fire_t == 2000);
    Sim cut(105000, 2000);
    cut.fresh(110000);
    for (int i = 0; i < 5; ++i) cut.stale();             // 200..1000; at 1000 the gap is 1000, still kept
    CHECK(cut.s.above);
    cut.stale();                                         // 1200: gap 1200 > 1000, run ends
    CHECK(!cut.s.above);
    cut.fresh(110000);                                   // 1400: a new run
    for (int i = 0; i < 9; ++i) cut.fresh(110000);       // 1600..3200
    CHECK(cut.fires == 0);
    cut.fresh(110000);                                   // 3400 = 1400 + 2000
    CHECK(cut.fires == 1 && cut.fire_t == 3400);
    // not ready for longer than 1 s ends the run too
    Sim nr(105000, 2000);
    for (int i = 0; i < 9; ++i) nr.fresh(110000);
    for (int i = 0; i < 6; ++i) nr.notready();
    CHECK(!nr.s.above);
    // a frozen probe (same count, same hot values) for a whole boot never trips
    Sim frozen(60000, 500);
    frozen.fresh(70000);
    for (int i = 0; i < 10000; ++i) frozen.stale(140000);
    CHECK(frozen.fires == 0 && frozen.s.max == 70000);
}

static void test_invalid() {
    // 255000, 150001, -40001 and -204800 (a 12-bit field read as negative) are ignored and counted; THERMAL_NONE is not counted
    Sim a(60000, 500);
    int32_t v[THOR_GUARD_GROUPS];
    for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) v[i] = 50000;
    v[1] = 255000; v[2] = 150001; v[3] = -40001; v[4] = -204800; v[5] = THOR_GUARD_TEMP_NONE;
    for (int i = 0; i < 100; ++i) a.freshv(v);
    CHECK(a.fires == 0 && a.s.invalid == 400 && a.s.max == 50000 && a.s.empty == 0);
    // all groups none or invalid: an empty tick, no reading, the run ends after 1 s of them
    for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) v[i] = i % 2 ? THOR_GUARD_TEMP_NONE : 255000;
    Sim b(105000, 2000);
    for (int i = 0; i < 8; ++i) b.fresh(110000);
    for (int i = 0; i < 6; ++i) b.freshv(v);
    CHECK(!b.s.above && b.s.empty == 6 && b.s.invalid == 24);
    for (int i = 0; i < 1000; ++i) b.freshv(v);
    CHECK(b.fires == 0);
    // INT32_MIN everywhere: empty, not invalid
    for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) v[i] = INT32_MIN;
    Sim c(50000, 500);
    for (int i = 0; i < 100; ++i) c.freshv(v);
    CHECK(c.fires == 0 && c.s.invalid == 0 && c.s.empty == 100 && c.s.hot_group == -1);
    // one hot glitch group among valid ones does not trip; a real hot group still does
    for (unsigned i = 0; i < THOR_GUARD_GROUPS; ++i) v[i] = 70000;
    v[6] = 255000;
    Sim d(105000, 500);
    for (int i = 0; i < 100; ++i) d.freshv(v);
    CHECK(d.fires == 0 && d.s.max == 70000);
    v[0] = 106000;
    for (int i = 0; i < 4; ++i) d.freshv(v);
    CHECK(d.fires == 1 && d.s.fire_group == 0);
}

static void test_after() {
    Sim a(60000, 2000, 180);
    while (a.t < 180000) a.fresh(90000);
    CHECK(a.fires == 0 && a.s.max == 90000);
    while (!a.fires && a.t < 200000) a.fresh(90000);
    CHECK(a.fires == 1 && a.fire_t == 182000);
    // after = 0: from the first tick
    Sim b(60000, 2000, 0);
    while (!b.fires && b.t < 10000) b.fresh(90000);
    CHECK(b.fires == 1 && b.fire_t == 2000);
}

static void test_latch() {
    Sim a(60000, 500);
    for (int i = 0; i < 1000; ++i) a.fresh(i % 50 < 40 ? 90000 : 50000);
    CHECK(a.fires == 1 && a.s.fired == 1);
    const uint32_t fresh = a.s.fresh;
    for (int i = 0; i < 1000; ++i) a.fresh(120000);
    CHECK(a.fires == 1 && a.s.fresh == fresh && a.s.ticks == 2000);   // after the trip nothing is evaluated, ticks still counted
}

static thor_guard_fan_in fan(int32_t state, uint32_t duty, uint32_t rpm, uint32_t tn, uint32_t flags = THOR_FAN_F_LPG, uint32_t mode = 3) {
    thor_guard_fan_in in = {1, state, duty, rpm, tn, flags, mode};
    return in;
}

static void test_fan() {
    thor_guard_cfg c;
    thor_guard_cfg_make(&c, 105000, 2000, 0, 0);
    thor_guard_state s;
    // no fan thread at all (T19: thor-fan absent): never a fault
    thor_guard_init(&s);
    thor_guard_fan_in none = {0, 0, 0, 0, 0, 0, 0};
    for (uint64_t t = 0; t < 600000; t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &none) == 0);
    CHECK(s.fan_onsets == 0);
    thor_guard_fan_in off = fan(0, 0, 0, 0);
    for (uint64_t t = 0; t < 600000; t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &off) == 0);
    // duty 51, rpm 0 on three new windows: the third makes the fault
    thor_guard_init(&s);
    uint64_t t = 0;
    uint32_t tn = 0;
    thor_guard_fan_in in = fan(2, 150, 5200, ++tn);
    for (int i = 0; i < 50; ++i, t += 200) {if (i % 10 == 0) in = fan(2, 150, 5200, ++tn); CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);}
    for (int w = 1; w <= 3; ++w) {
        in = fan(2, 51, 0, ++tn);
        for (int i = 0; i < 10; ++i, t += 200) {
            const uint32_t floor = thor_guard_fan_step(&s, &c, t, &in);
            CHECK(floor == (w == 3 ? 2u : 0u));
        }
    }
    CHECK(s.fan_onsets == 1 && s.fan_why == THOR_GUARD_WHY_TACH && thor_guard_fan_state(&s) == 1);
    // the same window read again is not a new window: two zero windows + repeats stay ok
    thor_guard_init(&s);
    t = 0;
    for (int w = 1; w <= 2; ++w) {in = fan(2, 51, 0, 100 + (uint32_t)w); for (int i = 0; i < 40; ++i, t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);}
    CHECK(s.fan_onsets == 0);
    // a window with rpm > 0 between zero windows restarts the count
    thor_guard_init(&s);
    t = 0; tn = 0;
    for (int k = 0; k < 300; ++k) {
        in = fan(2, 60, k % 3 == 2 ? 2700 : 0, ++tn);
        for (int i = 0; i < 10; ++i, t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);
    }
    CHECK(s.fan_onsets == 0);
    // duty 30 or 0 with rpm 0 is not a fault (the curve's level 1 and 0; mode 1 has duty 0 and a fan that does not turn)
    for (uint32_t duty : {0u, 30u, 44u}) {
        thor_guard_init(&s);
        t = 0;
        for (uint32_t k = 1; k <= 300; ++k) {in = fan(2, duty, 0, k); for (int i = 0; i < 10; ++i, t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);}
        CHECK(s.fan_onsets == 0 && s.fan_why_seen == 0);
    }
    // duty 45 is the first that counts
    thor_guard_init(&s);
    t = 0;
    for (uint32_t k = 1; k <= 3; ++k) {in = fan(2, 45, 0, k); for (int i = 0; i < 10; ++i, t += 200) thor_guard_fan_step(&s, &c, t, &in);}
    CHECK(s.fan_onsets == 1);
    // a duty drop to 30 with the fan stopped resets the count (the zero windows at 51 were before it)
    thor_guard_init(&s);
    t = 0;
    const uint32_t duties[] = {51, 51, 30, 51, 51, 30, 51, 51};
    for (uint32_t k = 0; k < 8; ++k) {in = fan(2, duties[k], 0, k + 1); for (int i = 0; i < 10; ++i, t += 200) thor_guard_fan_step(&s, &c, t, &in);}
    CHECK(s.fan_onsets == 0);
    // F_HELD: at once, whatever the tach says
    thor_guard_init(&s);
    in = fan(2, 60, 2700, 7, THOR_FAN_F_HELD | 0x7f);
    CHECK(thor_guard_fan_step(&s, &c, 1000, &in) == 2 && s.fan_why == THOR_GUARD_WHY_HELD);
    // other flags alone: no fault
    thor_guard_init(&s);
    in = fan(2, 60, 2700, 7, 0x7f | THOR_FAN_F_NOPLAN);
    CHECK(thor_guard_fan_step(&s, &c, 1000, &in) == 0);
    // a negative state (-1 no TLMM map, -9 no thread): at once
    for (int32_t st : {-1, -9}) {
        thor_guard_init(&s);
        in = fan(st, 0, 0, 0);
        CHECK(thor_guard_fan_step(&s, &c, 1000, &in) == 2 && s.fan_why == THOR_GUARD_WHY_STATE);
    }
    // state 1 (thread started, before its loop, the first 30 s): no stall and no fault
    thor_guard_init(&s);
    in = fan(1, 0, 0, 0);
    for (t = 0; t < 30000; t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);
    // stall: the loop running but no new tach window for more than THOR_GUARD_FAN_STALL_MS
    thor_guard_init(&s);
    t = 30000;
    in = fan(2, 150, 5200, 1);
    for (; t <= 30000 + THOR_GUARD_FAN_STALL_MS; t += 200) CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);
    CHECK(thor_guard_fan_step(&s, &c, t, &in) == 2 && s.fan_why == THOR_GUARD_WHY_STALL);
    in = fan(2, 150, 5200, 2);
    CHECK(thor_guard_fan_step(&s, &c, t + 200, &in) == 2 && thor_guard_fan_state(&s) == 2);   // cleared input, floor held
}

// T57: a fan that never started. The T53 / T55 rows (fl=167 / 163, duty 0, rpm 0 on every window) raised nothing before.
static void test_fan_nostart() {
    thor_guard_cfg c;
    thor_guard_cfg_make(&c, 105000, 2000, 0, 0);
    thor_guard_state s;
    // The real sequence: thread seen at 5 s, NOPLAN from 30 s, retries, GAVEUP at 90 s: fault on that tick, and it stays.
    thor_guard_init(&s);
    uint32_t tn = 0;
    for (uint64_t t = 5000; t < 600000; t += 200) {
        const bool loop = t >= 30000;
        if (loop && t % 2000 == 0) ++tn;
        thor_guard_fan_in in = fan(loop ? 2 : 1, 0, 0, tn, loop ? 0x167u | (t >= 90000 ? THOR_FAN_F_GAVEUP : 0u) : 0u);
        const uint32_t floor = thor_guard_fan_step(&s, &c, t, &in);
        CHECK(floor == (t >= 90000 ? 2u : 0u));
    }
    CHECK(s.fan_onsets == 1 && s.fan_why_seen == THOR_GUARD_WHY_NOSTART && !s.fired);
    // The fan thread reports nothing (state 1 for ever, or NOPLAN without GAVEUP): the guard's own timer, 110 s after it saw the thread.
    for (int k = 0; k < 2; ++k) {
        thor_guard_init(&s);
        tn = 0;
        for (uint64_t t = 5000; t < 200000; t += 200) {
            if (k && t % 2000 == 0) ++tn;
            thor_guard_fan_in in = fan(k ? 2 : 1, 0, 0, tn, k ? 0x163u : 0u);
            CHECK(thor_guard_fan_step(&s, &c, t, &in) == (t >= 5000 + THOR_GUARD_FAN_START_MS ? 2u : 0u));
        }
        CHECK(s.fan_why_seen == THOR_GUARD_WHY_NOSTART);
    }
    // A retry that succeeds at 95 s: no fault. Mode 1 (never configures the LPG) and thor-fan absent: no fault.
    thor_guard_init(&s);
    tn = 0;
    for (uint64_t t = 30000; t < 600000; t += 200) {
        if (t % 2000 == 0) ++tn;
        thor_guard_fan_in in = t < 95000 ? fan(2, 0, 0, tn, 0x167) : fan(2, 60, 2700, tn, 0x7f);
        CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);
    }
    CHECK(s.fan_onsets == 0);
    thor_guard_init(&s);
    tn = 0;
    for (uint64_t t = 30000; t < 600000; t += 200) {
        if (t % 2000 == 0) ++tn;
        thor_guard_fan_in in = fan(2, 0, 0, tn, 0x67, 1);
        CHECK(thor_guard_fan_step(&s, &c, t, &in) == 0);
    }
    // Success after GAVEUP cannot happen (no retry is left), but the flag alone must not fault a configured fan.
    thor_guard_init(&s);
    thor_guard_fan_in in = fan(2, 60, 2700, 1, 0x7f | THOR_FAN_F_GAVEUP);
    CHECK(thor_guard_fan_step(&s, &c, 1000, &in) == 0);
    CHECK(THOR_GUARD_FAN_F_LPG == THOR_FAN_F_LPG && THOR_GUARD_FAN_F_GAVEUP == THOR_FAN_F_GAVEUP);
    CHECK(THOR_GUARD_FAN_START_MS > 30000u + THOR_FAN_RETRIES * THOR_FAN_RETRY_MS);
    CHECK(THOR_GUARD_MC_DEFAULT == 105000u);
    printf("nostart: GAVEUP at once, own timer 110 s, late success / mode 1 / no fan quiet\n");
}

static void test_floor_clear() {
    thor_guard_cfg c;
    thor_guard_cfg_make(&c, 105000, 2000, 0, 0);
    thor_guard_state s;
    thor_guard_init(&s);
    thor_guard_fan_in held = fan(2, 60, 2700, 1, THOR_FAN_F_HELD), ok = fan(2, 60, 2700, 1);
    CHECK(thor_guard_fan_step(&s, &c, 50000, &held) == 2 && s.fan_onsets == 1);
    CHECK(thor_guard_fan_step(&s, &c, 50200, &held) == 2 && s.fan_onsets == 1);
    // inputs clear at 51000: floor held until 61000, then 0
    uint64_t t = 51000;
    uint32_t tn = 1;
    for (; t < 61000; t += 200) {ok.tn = ++tn; CHECK(thor_guard_fan_step(&s, &c, t, &ok) == 2); CHECK(thor_guard_fan_state(&s) == 2);}
    ok.tn = ++tn;
    CHECK(thor_guard_fan_step(&s, &c, 61000, &ok) == 0 && s.fan_clears == 1 && thor_guard_fan_state(&s) == 0);
    // a fault again during the clear delay restarts it, and counts no new onset
    CHECK(thor_guard_fan_step(&s, &c, 70000, &held) == 2 && s.fan_onsets == 2);
    ok.tn = ++tn;
    CHECK(thor_guard_fan_step(&s, &c, 71000, &ok) == 2);
    CHECK(thor_guard_fan_step(&s, &c, 75000, &held) == 2 && s.fan_onsets == 2);
    ok.tn = ++tn;
    CHECK(thor_guard_fan_step(&s, &c, 76000, &ok) == 2);
    ok.tn = ++tn;
    CHECK(thor_guard_fan_step(&s, &c, 85800, &ok) == 2);
    ok.tn = ++tn;
    CHECK(thor_guard_fan_step(&s, &c, 86000, &ok) == 0 && s.fan_clears == 2 && s.fan_onsets == 2);
    CHECK(s.fan_why_seen == THOR_GUARD_WHY_HELD);
    // ThermalLevel's rule: max(level, floor), never lowers, floor above trapping is trapping
    CHECK(thermal_level_floor_apply(0, 2) == 2 && thermal_level_floor_apply(1, 2) == 2 && thermal_level_floor_apply(2, 2) == 2);
    CHECK(thermal_level_floor_apply(3, 2) == 3 && thermal_level_floor_apply(1, 0) == 1 && thermal_level_floor_apply(0, 0) == 0);
    CHECK(thermal_level_floor_apply(0, 7) == 3 && thermal_level_floor_apply(0, 0xffffffffu) == 3);
}

// The fakefan hook: without the token (fake_s 0) the fake input never appears, at any uptime; with it, from that uptime on.
static void test_fake_token() {
    thor_guard_cfg c;
    thor_guard_state s;
    thor_guard_fan_in none = {0, 0, 0, 0, 0, 0, 0}, good = fan(2, 60, 2700, 1);
    thor_guard_cfg_make(&c, 105000, 2000, 0, 0);
    thor_guard_init(&s);
    for (uint64_t t : {0ull, 1ull, 1000ull, 200000ull, 86400000ull, 0xffffffffull, 0xffffffffffffull}) {
        CHECK(thor_guard_fan_step(&s, &c, t, &none) == 0);
        good.tn++;
        CHECK(thor_guard_fan_step(&s, &c, t, &good) == 0);
    }
    CHECK(s.fan_why_seen == 0 && s.fan_onsets == 0);
    thor_guard_cfg_make(&c, 105000, 2000, 0, 200);
    thor_guard_init(&s);
    CHECK(thor_guard_fan_step(&s, &c, 199800, &none) == 0);
    CHECK(thor_guard_fan_step(&s, &c, 200000, &none) == 2 && s.fan_why == THOR_GUARD_WHY_FAKE);
    // the fake never reaches the power-off decision: a fan fault with cool temperatures never trips
    Sim a(105000, 2000, 0, 1);
    thor_guard_init(&a.s);
    for (int i = 0; i < 3000; ++i) {a.fresh(80000); thor_guard_fan_step(&a.s, &a.c, a.t, &none);}
    CHECK(a.fires == 0 && a.s.floor == 2);
    // The kernel file: fake_s comes only from thor_guard_cfg_make's fourth argument, which is 0 unless the token parses non-zero.
    const std::string k = slurp(here("ThorThermalGuard.cpp"));
    CHECK(!k.empty());
    size_t count = 0;
    for (size_t p = k.find("fake = "); p != std::string::npos; p = k.find("fake = ", p + 1)) ++count;
    CHECK(count == 2);   // the declaration "fake = 0" and the token's assignment
    CHECK(k.find("if (PE_parse_boot_argn(\"thor-thermal-guard-fakefan\", &v, sizeof v) && v > 0) fake = v;") != std::string::npos);
    CHECK(k.find("uint32_t mc = THOR_GUARD_MC_DEFAULT, ms = THOR_GUARD_MS_DEFAULT, after = 0, fake = 0;") != std::string::npos);
    CHECK(k.find("thor_guard_cfg_make(&gCfg, mc, ms, after, fake);") != std::string::npos);
    CHECK(k.find("fake_s =") == std::string::npos && k.find("gCfg.fake_s =") == std::string::npos);
}

static void test_rows() {
    const std::string text = slurp(here("BootLog.c"));
    CHECK(!text.empty());
    for (const char *name : {"THOR_GUARD_OFF_FMT,", "THOR_GUARD_G_FMT,", "THOR_GUARD_F_FMT,"}) {
        size_t count = 0;
        for (size_t p = text.find(name); p != std::string::npos; p = text.find(name, p + 1)) ++count;
        if (count != 1) printf("  %s used %zu times in BootLog.c\n", name, count);
        CHECK(count == 1);
    }
    CHECK(text.find("{\"thor guard\", LogPower}") != std::string::npos && text.find("#include \"ThorThermalGuard.h\"") != std::string::npos);
    // no earlier log_tags prefix captures "thor guard" (first match wins)
    const size_t tags = text.find("log_tags[] = {"), mine = text.find("{\"thor guard\"", tags);
    CHECK(tags != std::string::npos && mine != std::string::npos);
    for (size_t p = text.find("{\"", tags); p != std::string::npos && p < mine; p = text.find("{\"", p + 2)) {
        const size_t e = text.find('"', p + 2);
        CHECK(strncmp("thor guard", text.c_str() + p + 2, e - (p + 2)) != 0);
    }
    // ThermalLevel's row addition
    const std::string tl = slurp(here("ThermalLevel.cpp"));
    CHECK(tl.find("\" | floor %u pub %u raised %u\"") != std::string::npos && tl.find("const unsigned level = currentLevel(true);\n        thermal_level_fill_values(values, publishedLevel(level));") != std::string::npos);   // T80: December reads the level once
    char row[512];
    const unsigned U = 0xffffffffu;
    const int I = (int)0x80000000u;
    const char *W = "unnamed";
    int g = snprintf(row, sizeof row, THOR_GUARD_G_FMT, I, U, U, U, U, I, U, U, U, U, U, I, W, I, W, U, U);
    int f = snprintf(row, sizeof row, THOR_GUARD_F_FMT, U, U, I, W, U, I, U, I, U, U, U, U, U, U);
    int o = snprintf(row, sizeof row, THOR_GUARD_OFF_FMT, I);
    CHECK(g > 0 && g + 1 < 240 && f > 0 && f + 1 < 240 && o > 0 && o + 1 < 240);
    char tlrow[400];
    thermal_level_state ls;
    thermal_level_use lu;
    thermal_level_init(&ls);
    memset(&lu, 0, sizeof lu);
    for (int pid = 100000; pid < 100004; ++pid) for (unsigned i = 0; i < 100000; ++i) thermal_level_use_read(&lu, pid);
    for (unsigned i = 0; i < THERMAL_LEVEL_WRITTEN; ++i) lu.written[i] = 0x54703078 + i;
    ls.mc[0] = ls.mc[1] = ls.mc[2] = ls.mc[3] = -204800;
    unsigned n = thermal_level_row(tlrow, sizeof tlrow, -12, &ls, &lu);
    n = thermal_put(tlrow, n, sizeof tlrow, " | floor %u pub %u raised %u", U, U, U);
    CHECK(n == strlen(tlrow) && n < sizeof tlrow - 1);
    // a typical pair
    thor_guard_state s;
    thor_guard_init(&s);
    snprintf(row, sizeof row, THOR_GUARD_G_FMT, 2, 60000u, 2000u, 180u, 0u, 1, 912u, 900u, 12u, 0u, 0u, 61300, thor_guard_group_name(1), 100500,
             thor_guard_group_name(2), 150u, 400u);
    CHECK(!strcmp(row, "[thor guard] G st=2 mc=60000 ms=2000 aft=180 fk=0 off=1 n=912 f=900 s=12 i=0/0 hot=61300/cpu3-6 max=100500/cpu7@150 ab=400"));
    printf("rows: G %d F %d off %d chars worst, thermal level row with floor %u (row 240 incl. newline; level row 400); texts once in BootLog.c\n",
           g, f, o, n);
}

// ---- Replay of T19..T22 ----
struct Row {uint32_t t_s, samples; int32_t now[THOR_GUARD_GROUPS], peak[THOR_GUARD_GROUPS];};
struct FanRow {uint32_t t_s; int32_t state; uint32_t duty, flags, tn, rpm, mode;};
static bool parse_degrees(const char *p, int32_t *out) {
    if (*p == '-' && (p[1] == '/' || p[1] == ' ' || p[1] == 0)) {*out = THOR_GUARD_TEMP_NONE; return true;}
    char *e;
    const double d = strtod(p, &e);
    if (e == p) return false;
    *out = (int32_t)(d * 1000.0 + (d < 0 ? -0.5 : 0.5));
    return true;
}
static bool load(const char *run, std::vector<Row> &rows, std::vector<FanRow> &fans) {
    const std::string text = slurp(here((std::string("tests/thor-guard-replay/") + run + ".txt").c_str()));
    if (text.empty()) return false;
    uint32_t t = 0;
    FanRow fr = {0, 0, 0, 0, 0, 0, 0};
    bool haveS = false;
    size_t at = 0;
    while (at < text.size()) {
        size_t e = text.find('\n', at);
        if (e == std::string::npos) e = text.size();
        const std::string line = text.substr(at, e - at);
        at = e + 1;
        unsigned slot, ts;
        if (sscanf(line.c_str(), "#slot %u t=%us", &slot, &ts) == 2) {t = ts; continue;}
        static const char head[] = "[thermal] n=";
        if (!line.compare(0, sizeof head - 1, head)) {
            Row r;
            r.t_s = t;
            r.samples = (uint32_t)strtoul(line.c_str() + sizeof head - 1, nullptr, 10);
            bool ok = true;
            for (unsigned g = 0; g < THOR_GUARD_GROUPS; ++g) {
                const std::string key = std::string(" ") + thor_guard_group_name((int)g) + " ";
                const size_t p = line.find(key);
                ok = ok && p != std::string::npos && parse_degrees(line.c_str() + p + key.size(), &r.now[g]);
                const size_t slash = p == std::string::npos ? p : line.find('/', p + key.size());
                ok = ok && slash != std::string::npos && parse_degrees(line.c_str() + slash + 1, &r.peak[g]);
            }
            CHECK(ok);
            if (ok) rows.push_back(r);
            continue;
        }
        int st; unsigned mode, tms, fl, darg, dnow, n, rpm;
        if (sscanf(line.c_str(), "[thor fan] S mode=%u st=%d t=%u fl=%x duty=%u/%u", &mode, &st, &tms, &fl, &darg, &dnow) == 6) {
            fr.state = st; fr.flags = fl; fr.duty = dnow; fr.mode = mode; haveS = true;
            continue;
        }
        if (sscanf(line.c_str(), "[thor fan] R n=%u rpm=%u", &n, &rpm) == 2 && haveS) {
            fr.t_s = t; fr.tn = n; fr.rpm = rpm;
            fans.push_back(fr);
            haveS = false;
        }
    }
    return !rows.empty();
}
// Each logged row stands for the 2 s up to the next one: ten 200 ms ticks with that row's values, each with an advanced sample count.
// Holding every value for the whole interval is the conservative reading (it maximises the time above a threshold).
// upper: also the 100 ms probe's peaks that the 2 s rows miss. A group whose since-boot peak rose since the previous row reached that
// peak somewhere in the interval; this variant holds max(now, new peak) for the whole interval (an upper bound on the time above).
static void replay_temps(const std::vector<Row> &rows, thor_guard_cfg c, int *fires, uint64_t *fire_ms, int32_t *max, int32_t *fire_mc,
                         bool upper = false) {
    thor_guard_state s;
    thor_guard_init(&s);
    *fires = 0; *fire_ms = 0; *fire_mc = 0;
    uint32_t samples = 0;
    int32_t prev[THOR_GUARD_GROUPS];
    for (unsigned g = 0; g < THOR_GUARD_GROUPS; ++g) prev[g] = THOR_GUARD_TEMP_NONE;
    for (const Row &r : rows) {
        int32_t v[THOR_GUARD_GROUPS];
        for (unsigned g = 0; g < THOR_GUARD_GROUPS; ++g) {
            v[g] = r.now[g];
            if (upper && r.peak[g] != THOR_GUARD_TEMP_NONE && (prev[g] == THOR_GUARD_TEMP_NONE || r.peak[g] > prev[g]) &&
                (v[g] == THOR_GUARD_TEMP_NONE || r.peak[g] > v[g]))
                v[g] = r.peak[g];
            prev[g] = r.peak[g];
        }
        for (unsigned k = 0; k < 10; ++k) {
            const uint64_t now = (uint64_t)r.t_s * 1000u + k * THOR_GUARD_TICK_MS;
            if (thor_guard_temp_step(&s, &c, now, 1, ++samples, v) == THOR_GUARD_ACT_FIRE) {++*fires; *fire_ms = now; *fire_mc = s.fire_mc;}
        }
    }
    *max = s.max;
    CHECK(s.invalid == 0);
}
static void test_replay() {
    for (const char *run : {"T19", "T20", "T21", "T22"}) {
        std::vector<Row> rows;
        std::vector<FanRow> fans;
        const bool loaded = load(run, rows, fans);
        CHECK(loaded && rows.size() == 297);
        if (!loaded) continue;
        thor_guard_cfg c;
        int fires;
        uint64_t fire_ms;
        int32_t max, fire_mc;
        thor_guard_cfg_make(&c, THOR_GUARD_MC_DEFAULT, THOR_GUARD_MS_DEFAULT, 0, 0);
        replay_temps(rows, c, &fires, &fire_ms, &max, &fire_mc);
        CHECK(fires == 0);
        const int prod = fires;
        // upper bound with the missed peaks: still no trip at 105 C
        int ufires; uint64_t ufire_ms; int32_t umax, ufire_mc;
        replay_temps(rows, c, &ufires, &ufire_ms, &umax, &ufire_mc, true);
        CHECK(ufires == 0 && umax >= max);
        uint32_t uquiet = 0;
        for (uint32_t mc = 110000; mc >= 50000; mc -= 500) {
            thor_guard_cfg_make(&c, mc, 2000, 0, 0);
            int f2; uint64_t fm2; int32_t mx2, fmc2;
            replay_temps(rows, c, &f2, &fm2, &mx2, &fmc2, true);
            if (f2) break;
            uquiet = mc;
        }
        // margin: the lowest threshold (0.5 C steps) at which this run still gives no trip with the 2 s hold
        uint32_t quiet = 0;
        for (uint32_t mc = 110000; mc >= 50000; mc -= 500) {
            thor_guard_cfg_make(&c, mc, 2000, 0, 0);
            int f2; uint64_t fm2; int32_t mx2, fmc2;
            replay_temps(rows, c, &f2, &fm2, &mx2, &fmc2);
            if (f2) break;
            quiet = mc;
        }
        // the T23 test round: 60 C, after 180 s; the first row at or after 180 s must already be above 60 C on these runs
        thor_guard_cfg_make(&c, 60000, 2000, 180, 0);
        replay_temps(rows, c, &fires, &fire_ms, &max, &fire_mc);
        uint32_t first_after = 0, rows_after = 0;
        for (const Row &r : rows) if (r.t_s >= 180) {first_after = r.t_s; break;}
        for (const Row &r : rows) if (r.t_s >= 180 && (uint64_t)r.t_s * 1000u <= fire_ms) ++rows_after;
        CHECK(fires == 1 && fire_ms >= 180000 && fire_ms == (uint64_t)first_after * 1000u + 2000u && rows_after <= 2);
        // fan rows: zero fan-fault onsets on the real runs (T19 has none: thor-fan was off)
        thor_guard_state s;
        thor_guard_init(&s);
        thor_guard_cfg_make(&c, THOR_GUARD_MC_DEFAULT, THOR_GUARD_MS_DEFAULT, 0, 0);
        uint32_t fan_rows = 0;
        size_t fi = 0;
        thor_guard_fan_in in = {0, 0, 0, 0, 0, 0, 0};
        for (const Row &r : rows) {
            while (fi < fans.size() && fans[fi].t_s <= r.t_s) {
                in = fan(fans[fi].state, fans[fi].duty, fans[fi].rpm, fans[fi].tn, fans[fi].flags, fans[fi].mode);
                ++fi; ++fan_rows;
            }
            for (unsigned k = 0; k < 10; ++k) thor_guard_fan_step(&s, &c, (uint64_t)r.t_s * 1000u + k * THOR_GUARD_TICK_MS, &in);
        }
        CHECK(s.fan_onsets == 0 && s.fan_why_seen == 0);
        CHECK(!strcmp(run, "T19") ? fan_rows == 0 : fan_rows == 297);
        printf("replay %s: %zu rows t=%u..%u s, max %d; default (%u/%u): %d trips; quiet down to %u; 60000/2000/after 180: fires at %u ms "
               "(%u rows after 180 s, %d mC); fan rows %u, onsets %u; with missed peaks: max %d, default trips %d, quiet down to %u\n",
               run, rows.size(), rows.front().t_s, rows.back().t_s, max, (unsigned)THOR_GUARD_MC_DEFAULT, (unsigned)THOR_GUARD_MS_DEFAULT, prod,
               quiet, (unsigned)fire_ms, rows_after, fire_mc, fan_rows, s.fan_onsets, umax, ufires, uquiet);
    }
}

int main() {
    test_constants();
    test_trip_timing();
    test_spikes();
    test_stale();
    test_invalid();
    test_after();
    test_latch();
    test_fan();
    test_fan_nostart();
    test_floor_clear();
    test_fake_token();
    test_rows();
    test_replay();
    if (failures) {printf("ThorThermalGuardTests: %d FAILED\n", failures); return 1;}
    printf("ThorThermalGuardTests: all passed\n");
    return 0;
}
