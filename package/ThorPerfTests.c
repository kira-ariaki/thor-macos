// T55 ThorPerf.h host tests: cc -std=c11 -Wall -Wextra -Werror -I package package/ThorPerfTests.c
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ThorPerf.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

int main(void)
{
    struct thor_perf_rec *r = (struct thor_perf_rec *)calloc(1, sizeof *r);
    // window start
    CHECK(thor_perf_roll(r, 10, 1000) == 0 && r->window == 1 && r->start_s == 10);
    // first sight of a thread: 0 (history unknown); then deltas
    CHECK(thor_perf_delta(r, 7, 100, 1) == 0);
    CHECK(thor_perf_delta(r, 7, 150, 1) == 50);
    CHECK(thor_perf_delta(r, 7, 150, 1) == 0);
    CHECK(thor_perf_delta(r, 7, 140, 1) == 0);      // counter went back (tid reused): 0, and the new base is taken
    CHECK(thor_perf_delta(r, 7, 160, 1) == 20);
    // tid 0 never matches as a hit (empty slot)
    CHECK(thor_perf_delta(r, 0, 10, 1) == 0 && thor_perf_delta(r, 0, 20, 1) == 0);
    // collisions: THOR_PERF_SEEN apart land on the same home slot, probing finds separate slots
    CHECK(thor_perf_delta(r, 7 + THOR_PERF_SEEN, 500, 1) == 0);
    CHECK(thor_perf_delta(r, 7 + THOR_PERF_SEEN, 530, 1) == 30);
    CHECK(thor_perf_delta(r, 7, 170, 1) == 10);
    // table full along the probe chain: dropped counted
    struct thor_perf_rec *f = (struct thor_perf_rec *)calloc(1, sizeof *f);
    for (unsigned k = 0; k < THOR_PERF_PROBE; ++k) thor_perf_delta(f, 1 + k * THOR_PERF_SEEN, 1, 1);
    for (unsigned k = 1; k < THOR_PERF_PROBE; ++k) f->seen[(1 + k) & (THOR_PERF_SEEN - 1)].tid = 9999 + k, f->seen[(1 + k) & (THOR_PERF_SEEN - 1)].window = 1;
    const uint32_t d0 = f->dropped;
    CHECK(thor_perf_delta(f, 1 + 99 * THOR_PERF_SEEN, 1, 1) == 0 && f->dropped == d0 + 1);
    // a slot from the previous window is not taken (the thread may still be live): still dropped
    CHECK(thor_perf_delta(f, 1 + 99 * THOR_PERF_SEEN, 1, 2) == 0 && f->dropped == d0 + 2);
    // a stale slot (two windows old) is reused
    CHECK(thor_perf_delta(f, 1 + 99 * THOR_PERF_SEEN, 1, 4) == 0 && f->dropped == d0 + 2);
    free(f);

    // ranking: descending, keeps 5, name truncated and NUL padded
    struct thor_perf_top top[THOR_PERF_TOP];
    memset(top, 0x55, sizeof top);
    for (unsigned k = 0; k < THOR_PERF_TOP; ++k) top[k].used = 0;
    thor_perf_rank(top, 1, 10, 100, "WindowServer");
    thor_perf_rank(top, 2, 30, 101, "tailspind");
    thor_perf_rank(top, 3, 20, 102, "a-very-long-thread-name-over-twenty");
    thor_perf_rank(top, 4, 0, 103, "zero");                 // ignored
    { struct thor_perf_top z[THOR_PERF_TOP]; memset(z, 0, sizeof z); thor_perf_rank(z, 42, 0, 1, "zero"); CHECK(z[0].tid == 0); }
    // a zero-use thread never takes a slot, empty ones included: the table stays byte for byte as it was
    { struct thor_perf_top z[THOR_PERF_TOP], keep[THOR_PERF_TOP]; memset(z, 0, sizeof z);
      thor_perf_rank(z, 5, 9, 2, "nine"); z[1].tid = 77; z[1].used = 0;   // slot 0 taken, slot 1 a stale id with no use, 2..4 empty
      memcpy(keep, z, sizeof z); thor_perf_rank(z, 43, 0, 3, "idle");
      CHECK(!memcmp(z, keep, sizeof z) && z[1].tid == 77 && z[2].tid == 0); }
    thor_perf_rank(top, 5, 5, 104, NULL);
    thor_perf_rank(top, 6, 6, 105, "six");
    thor_perf_rank(top, 7, 1, 106, "one");                  // sixth: dropped
    thor_perf_rank(top, 8, 20, 107, "tie");                 // equal to tid 3: after it
    CHECK(top[0].tid == 2 && top[1].tid == 3 && top[2].tid == 8 && top[3].tid == 1 && top[4].tid == 6);
    CHECK(top[0].pid == 101 && !strcmp(top[0].name, "tailspind"));
    CHECK(strlen(top[1].name) == THOR_PERF_NAME - 1 && !strncmp(top[1].name, "a-very-long-thread-", THOR_PERF_NAME - 1));
    CHECK(top[3].name[strlen("WindowServer")] == 0 && top[3].name[THOR_PERF_NAME - 1] == 0);
    thor_perf_rank(top, 9, 7, 108, NULL);
    CHECK(top[4].tid == 9 && top[4].name[0] == 0 && top[4].name[THOR_PERF_NAME - 1] == 0);

    // thermal sampling and the window roll
    memset(r, 0, sizeof *r);
    thor_perf_roll(r, 100, 1000);
    thor_perf_sample(r, 90000, 2);
    thor_perf_sample(r, 80000, 1);
    thor_perf_sample(r, -150000, 4);     // no reading: skipped
    thor_perf_sample(r, -5000, -1);      // below zero (cold): counted, level none -> 0
    r->total = 3000; r->visited = 400; r->dropped = 3;
    thor_perf_rank(r->top, 11, 2000, 5, "x");
    CHECK(thor_perf_roll(r, 159, 2000) == 0);              // 59 s: not yet
    CHECK(thor_perf_roll(r, 160, 61000) == 1);             // 60 s
    CHECK(r->pub_window == 1 && r->window == 2 && r->start_s == 160 && r->pub_start_s == 100);
    CHECK(r->pub_samples == 3 && r->pub_mc == (90000 + 80000 - 5000) / 3 && r->pub_mc_max == 90000);
    CHECK(r->pub_lvl_x100 == 100);                          // (2 + 1 + 0) * 100 / 3
    CHECK(r->pub_total == 3000 && r->total == 0 && r->pub_span == 60000 && r->start_abs == 61000);
    CHECK(r->pub[0].tid == 11 && r->top[0].used == 0 && r->top[0].tid == 0);
    CHECK(r->pub_visited == 400 && r->pub_dropped == 3 && r->dropped == 0);
    CHECK(r->samples == 0 && r->mc_sum == 0 && r->lvl_sum == 0 && r->mc_max == 0);
    // an empty window: level -1, mc 0
    CHECK(thor_perf_roll(r, 220, 62000) == 1 && r->pub_samples == 0 && r->pub_lvl_x100 == -1 && r->pub_mc == 0 && r->pub_mc_max == 0);
    // negative-only window: max is the first sample, not 0
    thor_perf_sample(r, -20000, 0); thor_perf_sample(r, -30000, 0);
    CHECK(thor_perf_roll(r, 280, 63000) == 1 && r->pub_mc_max == -20000 && r->pub_mc == -25000);
    // span 0 when the clock did not move forward
    CHECK(thor_perf_roll(r, 340, 1) == 1 && r->pub_span == 0);

    // per mille
    CHECK(thor_perf_permille(500, 1000) == 500);
    CHECK(thor_perf_permille(7000, 1000) == 7000);
    CHECK(thor_perf_permille(1, 0) == 0);
    CHECK(thor_perf_permille(UINT64_MAX / 100u, UINT64_MAX / 50u) == 500);   // the large branch
    CHECK(thor_perf_permille(999, 1000) == 999);

    // the row formats exist and render under 240 at the widest
    char row[240];
    int n = snprintf(row, sizeof row, THOR_PERF_ROW_FMT, 4294967295u, 4294967295u, 4294967295u, 4294967295u, -2147483647, -2147483647,
                     -2147483647, 4294967295u, 4294967295u, 4294967295u, 4294967295u, 0xffffffffu);
    unsigned used = (unsigned)n;
    for (unsigned k = 0; k < THOR_PERF_TOP && used < sizeof row - 40u; ++k) {
        int m = snprintf(row + used, sizeof row - used, THOR_PERF_ITEM_FMT, "0123456789012345678", -2147483647, 4294967295u);
        used = used + (unsigned)m < sizeof row ? used + (unsigned)m : (unsigned)sizeof row - 1u;
    }
    CHECK(used < sizeof row && strlen(row) == used && !strncmp(row, "[thor perf] w=", 14));
    printf("rows: header %d, full %u\n", n, used);
    free(r);
    if (fails) {printf("FAIL %d\n", fails); return 1;}
    printf("PASS: ThorPerf (delta, rank, thermal means, window roll, per mille, row width)\n");
    return 0;
}
