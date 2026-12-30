// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of ThorWd.h (round T60, boot argument thor-wd). c++17 and gnu++2b; gate5 runs both. Mutants: package/tests/thor_wd_mutants.json.
#include <stdio.h>
#include <string.h>
#include "ThorWd.h"

static unsigned checks, failures;
#define CHECK(x) do {++checks; if (!(x)) {++failures; printf("FAIL %d: %s\n", __LINE__, #x);}} while (0)

static unsigned req(const char *a) {unsigned why = 9; return thor_wd_request(a, &why);}
static unsigned whyOf(const char *a) {unsigned why = 9; thor_wd_request(a, &why); return why;}

static void parser() {
    CHECK(req("") == 1 && whyOf("") == THOR_WD_WHY_ABSENT);
    CHECK(req("debug=0x14e cpus=7") == 1 && whyOf("debug=0x14e cpus=7") == THOR_WD_WHY_ABSENT);
    CHECK(req("thor-wd=0") == 0 && whyOf("thor-wd=0") == THOR_WD_WHY_OK);
    CHECK(req("a=1 thor-wd=0 b=2") == 0);
    CHECK(req("a=1\tthor-wd=0\tb=2") == 0);
    CHECK(req("  thor-wd=2  ") == 2 && whyOf("thor-wd=2") == THOR_WD_WHY_OK);
    CHECK(req("thor-wd=1") == 1 && whyOf("thor-wd=1") == THOR_WD_WHY_OK);
    const char *bad[] = {"thor-wd", "thor-wd=", "thor-wd= 0", "thor-wd=3", "thor-wd=/", "thor-wd=00", "thor-wd=02", "thor-wd=0x0", "thor-wd=-0", "thor-wd=0,", "thor-wd=20",
                         "thor-wd=off", "thor-wd=\"0\"", "thor-wd=2s", "thor-wd=0=0"};
    for (const char *b : bad) {CHECK(req(b) == 1); CHECK(whyOf(b) == THOR_WD_WHY_VALUE);}
    const char *twice[] = {"thor-wd=0 thor-wd=0", "thor-wd=0 thor-wd=1", "thor-wd=1 x=1 thor-wd=0", "thor-wd=2 thor-wd=0", "thor-wd thor-wd=0", "thor-wd=0 thor-wd"};
    for (const char *t : twice) {CHECK(req(t) == 1); CHECK(whyOf(t) == THOR_WD_WHY_TWICE);}
    const char *near_[] = {"thor-wdx=0", "thor-w=0", "xthor-wd=0", "-thor-wd=0", "thor-wd-x=0", "thor-wdl=0", "Thor-wd=0", "thor_wd=0", "a=thor-wd=0", "thor-wd:0", "thor-wd,=0"};
    for (const char *n : near_) {CHECK(req(n) == 1); CHECK(whyOf(n) == THOR_WD_WHY_ABSENT);}
    CHECK(req("thor-wdx=0 thor-wd=2 xthor-wd=0") == 2);
}

static void report() {
    char b[THOR_WD_CMDLINE];
    thor_wd_boot k;
    strcpy(b, "a=1 thor-wd=0");
    CHECK(thor_wd_report(b, sizeof b, THOR_WD_OFF, 0, 0) == 1 && !strcmp(b, "a=1 thor-wd=0 thor-wdl=0"));
    thor_wd_read(b, &k);
    CHECK(k.req == 0 && k.loader == 0 && k.why == THOR_WD_WHY_OK);
    strcpy(b, "thor-wd=2");
    CHECK(thor_wd_report(b, sizeof b, THOR_WD_HB, 0x8c0003000ull, 0x0badf00du) == 1 && !strcmp(b, "thor-wd=2 thor-wdl=2:00000008c0003000:0badf00d"));
    thor_wd_read(b, &k);
    CHECK(k.req == 2 && k.loader == 2 && k.page == 0x8c0003000ull && k.nonce == 0x0badf00du);
    CHECK(req(b) == 2);   // the report is not a second thor-wd
    // room: exactly fits, one byte short (nothing written)
    for (unsigned mode = 0; mode <= 2; mode += 2) {
        const unsigned need = mode ? 37 : 11;
        char s[80] = "thor-wd=2";
        CHECK(thor_wd_report(s, 9 + need + 1, mode, 1, 1) == 1 && strlen(s) == 9 + need);
        char t[80]; memset(t, 'Z', sizeof t); strcpy(t, "thor-wd=2");
        CHECK(thor_wd_report(t, 9 + need, mode, 1, 1) == 0 && !strcmp(t, "thor-wd=2") && t[10] == 'Z');
    }
    // the kernel needs both tokens to agree
    const char *no[] = {"thor-wd=0", "thor-wd=2", "thor-wdl=0", "thor-wd=1 thor-wdl=0", "thor-wd=2 thor-wdl=0", "thor-wd=0 thor-wdl=1", "thor-wd=0 thor-wdl", "thor-wd=0 thor-wdl=",
        "thor-wd=0 thor-wdl=00", "thor-wd=0 thor-wdl=0 thor-wdl=0", "thor-wd=0 thor-wdl=2:00000008c0003000:0badf00d", "thor-wd=1 thor-wdl=2:00000008c0003000:0badf00d",
        "thor-wd=2 thor-wdl=2", "thor-wd=2 thor-wdl=2:", "thor-wd=2 thor-wdl=2:00000008c0003000", "thor-wd=2 thor-wdl=2:00000008c0003000:", "thor-wd=2 thor-wdl=2:00000008c0003000:0badf00",
        "thor-wd=2 thor-wdl=2:00000008c0003000:0badf00dd", "thor-wd=2 thor-wdl=2:00000008C0003000:0badf00d", "thor-wd=2 thor-wdl=2:0000000g c0003000:0badf00d",
        "thor-wd=2 thor-wdl=2:00000008c0003000-0badf00d", "thor-wd=2 thor-wdl=2-00000008c0003000:0badf00d", "thor-wd=2 thor-wdl=1:00000008c0003000:0badf00d",
        "thor-wd=0 thor-wd=0 thor-wdl=0"};
    for (const char *n : no) {thor_wd_read(n, &k); CHECK(k.loader == THOR_WD_ON && k.page == 0 && k.nonce == 0);}
    // the loader neutralizes a report it did not write
    char d[128] = "thor-wdl=0 thor-wd=0 x=thor-wdl=0 thor-wdl thor-wdlx=1";
    CHECK(thor_wd_defang(d) == 2 && !strcmp(d, "xhor-wdl=0 thor-wd=0 x=thor-wdl=0 xhor-wdl thor-wdlx=1"));
    thor_wd_read(d, &k); CHECK(k.req == 0 && k.loader == THOR_WD_ON);
    char e[32] = "thor-wd=0 a=1"; CHECK(thor_wd_defang(e) == 0 && !strcmp(e, "thor-wd=0 a=1"));
}

static void decision() {
    CHECK(thor_wd_hold(THOR_WD_OFF, 0) && !thor_wd_hold(THOR_WD_ON, 0) && !thor_wd_hold(THOR_WD_ON, 5) && !thor_wd_hold(THOR_WD_HB, 0) && thor_wd_hold(THOR_WD_HB, 1));
    CHECK(thor_wd_bs48_s(0, 0) == 1300 && thor_wd_bs48_s(1, 0) == 0 && thor_wd_bs48_s(0, 1) == 0);
    CHECK(thor_wd_bottom_s(0, 0, 0) == 570 && thor_wd_bottom_s(1, 0, 0) == 0 && thor_wd_bottom_s(1, 1, 300) == 300 && thor_wd_bottom_s(0, 1, 0) == 0);
    const unsigned long long win = 0x8c0004000ull, runs[] = {0x90000000ull, 0x98000000ull, 0x8a0000000ull, 0x8a0100000ull};
    CHECK(thor_wd_page_bad(0x8c0003000ull, win, runs, 2, 0) == 0);
    CHECK(thor_wd_page_bad(0x8c0003800ull, win, runs, 2, 0) == (THOR_WD_BAD_ALIGN | THOR_WD_BAD_WINDOW));
    CHECK(thor_wd_page_bad(0x8c0002800ull, win, runs, 2, 0) == THOR_WD_BAD_ALIGN);
    CHECK(thor_wd_page_bad(win, win, runs, 2, 0) == THOR_WD_BAD_WINDOW);
    CHECK(thor_wd_page_bad(0xb80000000ull, win, runs, 2, 0) == THOR_WD_BAD_WINDOW);
    CHECK(thor_wd_page_bad(0x880000000ull, win, runs, 2, 0) == 0 && thor_wd_page_bad(0x87ffff000ull, win, runs, 2, 0) == THOR_WD_BAD_DRAM);
    CHECK(thor_wd_page_bad(0, win, runs, 2, 0) == THOR_WD_BAD_DRAM && thor_wd_page_bad(0xc400000ull, win, runs, 2, 0) == THOR_WD_BAD_DRAM);
    CHECK(thor_wd_page_bad(0x8a0000000ull, win, runs, 2, 0) == THOR_WD_BAD_RUN && thor_wd_page_bad(0x8a00ff000ull, win, runs, 2, 0) == THOR_WD_BAD_RUN);
    CHECK(thor_wd_page_bad(0x8a0100000ull, win, runs, 2, 0) == 0 && thor_wd_page_bad(0x89ffff000ull, win, runs, 2, 0) == 0);
    CHECK(thor_wd_page_bad(0x8c0003000ull, win, runs, 2, 1) == THOR_WD_BAD_MANAGED);
}

// T65. The device's case (round T60, 2026-12-21): page 0xc38fd000, window 0x8c0004000 (its [thor bmem] row). The log gives the number of
// adopted runs (2), not their addresses: these two are the low bank's largest free runs of the R01 map.
static void banks() {
    const unsigned long long win = 0x8c0004000ull, runs[] = {0xa8520000ull, 0xb8000000ull, 0xbab00000ull, 0xc0800000ull};
    const auto bad = [&](unsigned long long page) {return thor_wd_page_bad(page, win, runs, 2, 0);};
    CHECK(bad(0xc38fd000ull) == 0);
    CHECK(thor_wd_page_bad(0xc38fd000ull, win, runs, 2, 1) == THOR_WD_BAD_MANAGED);
    CHECK(bad(0xc38fd800ull) == THOR_WD_BAD_ALIGN);
    CHECK(bad(0xa8520000ull) == THOR_WD_BAD_RUN && bad(0xc07ff000ull) == THOR_WD_BAD_RUN && bad(0xc0800000ull) == 0);
    CHECK(thor_wd_page_bad(0xc38fd000ull, 0, runs, 2, 0) == THOR_WD_BAD_WINDOW);
    CHECK(thor_wd_page_bad(0xc38fd000ull, 0xc38fd000ull, runs, 2, 0) == THOR_WD_BAD_WINDOW && thor_wd_page_bad(0xc38fd000ull, 0xc38fe000ull, runs, 2, 0) == 0);
    // Range edges: the first and last page are in, the neighbours out. {first, last, carved at first, carved at last}
    const struct {unsigned long long a, z; int ca, cz;} r[] = {{0x80000000ull, 0x80dff000ull, 1, 1}, {0x811d0000ull, 0xd7fff000ull, 1, 0},
        {0xd8140000ull, 0xd815f000ull, 1, 1}, {0xe1bb0000ull, 0xfffff000ull, 0, 0}, {0x880000000ull, 0x8b83ff000ull, 0, 0}, {0x8c0000000ull, 0xbfffff000ull, 0, 0}};
    for (const auto &e : r) {
        const auto at = [&](unsigned long long page) {return thor_wd_page_bad(page, 0x1000000000ull, runs, 0, 0);};
        CHECK(at(e.a) == (e.ca ? THOR_WD_BAD_CARVE : 0u) && at(e.z) == (e.cz ? THOR_WD_BAD_CARVE : 0u));
        CHECK((at(e.a - 0x1000u) & THOR_WD_BAD_DRAM) && (at(e.z + 0x1000u) & THOR_WD_BAD_DRAM));
        CHECK((at(e.z + 0x800u) & (THOR_WD_BAD_DRAM | THOR_WD_BAD_ALIGN)) == (THOR_WD_BAD_DRAM | THOR_WD_BAD_ALIGN));   // half outside
    }
    CHECK(bad(0x8b8400000ull) == THOR_WD_BAD_DRAM && bad(0x8bffff000ull) == THOR_WD_BAD_DRAM);   // the hole below the window
    CHECK(thor_wd_page_bad(0x9fffff000ull, 0x1000000000ull, runs, 0, 0) == 0 && thor_wd_page_bad(0xa00000000ull, 0x1000000000ull, runs, 0, 0) == 0);
    CHECK((bad(0xfffffffffffff000ull) & (THOR_WD_BAD_WINDOW | THOR_WD_BAD_DRAM)) == (THOR_WD_BAD_WINDOW | THOR_WD_BAD_DRAM));
    // Carve-outs: the first and last page of each refused, the pages around it accepted.
    const unsigned long long c[][2] = {{0x81a00000ull, 0x81cf5000ull}, {0x81d00000ull, 0x81f20000ull}, {0x82600000ull, 0x82800000ull}, {0x9b09a000ull, 0x9b09c000ull},
        {0x9b100000ull, 0x9b300000ull}, {0x9bb00000ull, 0xa2a80000ull}, {0xb8000000ull, 0xbab00000ull}, {0xd0000000ull, 0xd0010000ull}, {0xe6440000ull, 0xe671d000ull}, {0xfce00000ull, 0xffe00000ull}};
    for (const auto &e : c) {
        const auto at = [&](unsigned long long page) {return thor_wd_page_bad(page, win, runs, 0, 0);};
        CHECK(at(e[0]) == THOR_WD_BAD_CARVE && at(e[1] - 0x1000u) == THOR_WD_BAD_CARVE && at(e[0] - 0x1000u) == 0 && at(e[1]) == 0);
        CHECK(at(e[0] - 0x800u) == (THOR_WD_BAD_CARVE | THOR_WD_BAD_ALIGN));   // only its second half inside
    }
    CHECK(bad(0x811ff000ull) == THOR_WD_BAD_CARVE && bad(0x81200000ull) == 0);
    char a[128] = "thor-wd=2";
    thor_wd_boot k;
    CHECK(thor_wd_report(a, sizeof a, THOR_WD_HB, 0xc38fd000ull, 0xabcdef01u) && !strcmp(a, "thor-wd=2 thor-wdl=2:00000000c38fd000:abcdef01"));
    thor_wd_read(a, &k); CHECK(k.loader == THOR_WD_HB && k.page == 0xc38fd000ull && k.nonce == 0xabcdef01u);
}

// Beats until the core fires; the kernel refreshes on beats from..to (1-based).
static unsigned fires(unsigned from, unsigned to, unsigned start, unsigned cap) {
    thor_wd_core c = {0, 0, 0};
    unsigned hb = 0, next = start;
    for (unsigned n = 1; n <= cap; ++n) {
        if (n >= from && n <= to) {hb = next; next = thor_wd_next(next);}
        if (thor_wd_beat(&c, hb)) return n;
    }
    return 0;
}
static void heartbeat() {
    CHECK(fires(1000, 0, 1, 5000) == 75);          // never started
    CHECK(fires(75, 75, 1, 5000) == 90);           // first heartbeat on the last beat
    CHECK(fires(76, 5000, 1, 5000) == 75);
    CHECK(fires(5, 5000, 1, 5000) == 0);           // kept alive past every old limit
    CHECK(fires(5, 200, 1, 5000) == 215);          // stale: 15 beats after the last change
    CHECK(fires(5, 200, 0xfffffff0u, 5000) == 215);   // wrap
    CHECK(thor_wd_next(0) == 1 && thor_wd_next(1) == 2 && thor_wd_next(0xfffffffeu) == 0xffffffffu && thor_wd_next(0xffffffffu) == 1);
    thor_wd_core c = {0, 0, 0};
    CHECK(!thor_wd_beat(&c, 7) && c.seen == 7 && c.age == 0 && c.beat == 1);
    CHECK(!thor_wd_beat(&c, 0) && c.seen == 7 && c.age == 1);   // back to 0 is no heartbeat
    for (unsigned i = 0; i < 13; ++i) CHECK(!thor_wd_beat(&c, 7));
    CHECK(thor_wd_beat(&c, 7) && c.age == 15);
    thor_wd_core s = {0, 0, 0};   // a change every 14 beats: the age starts over each time
    unsigned fired = 0;
    for (unsigned i = 0; i < 300; ++i) fired += (unsigned)thor_wd_beat(&s, 1 + i / 14);
    CHECK(fired == 0 && s.beat == 300);
    CHECK(THOR_WD_STALE * 8u == 120u && THOR_WD_BEATS * 8u == 600u && THOR_WD_PERIOD_MS < 8000u);

    thor_wd_live l = {0, 1000};
    CHECK(thor_wd_alive(&l, 0, 0, 0, 900000) == THOR_WD_BEAT);          // no log yet: not judged
    CHECK(thor_wd_alive(&l, 0, 2, 1, 902000) == THOR_WD_BEAT);
    CHECK(thor_wd_alive(&l, 0, 2, 1, 902000 + 119999) == THOR_WD_BEAT);
    CHECK(thor_wd_alive(&l, 0, 2, 1, 902000 + 120000) == THOR_WD_SKIP);
    CHECK(thor_wd_alive(&l, 0, 2, 2, 902000 + 130000) == THOR_WD_BEAT); // the writer came back
    CHECK(thor_wd_alive(&l, 0, 2, 2, 902000 + 240000) == THOR_WD_BEAT);
    CHECK(thor_wd_alive(&l, 0, 3, 2, 902000 + 990000) == THOR_WD_BEAT); // it gave up on write errors: not a hang
    CHECK(thor_wd_alive(&l, 1, 2, 3, 902000 + 990001) == THOR_WD_PANIC);
}
static void row() {
    char r[400];
    const unsigned m = 0xffffffffu;
    const int n = snprintf(r, sizeof r, THOR_WD_S_FMT, 2u, 3u, 2u, 1300u, m, -2, 255u, m, m, m, m, m, m, m);
    CHECK(n > 0 && n < 240);
    CHECK(THOR_WD_WORDS == 15);
}
int main() {
    parser(); report(); decision(); banks(); heartbeat(); row();
    printf("ThorWdTests: %u checks, %u failures\n", checks, failures);
    return failures != 0;
}
