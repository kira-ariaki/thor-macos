// SPDX-License-Identifier: BSD-2-Clause-Patent
// T55 (AYN Thor): the in-boot A/B measurement row "[thor perf]", one per 60 s window: the five threads of any task that used the most
// CPU in the window (per mille of one CPU), the window's mean of the hottest SoC group (mC, the thermal probe's native_thermal_now
// maximum) and of the thermal level macOS was handed, and the tailspind / ktrace state (background ktrace allowed by ktrace-bg=1, the
// kernel's kdebug_enable word). Pure: state and row text here, the thread walk in BootUiTraceProbe.c
// (boot_perf_scan), the row in BootLog.c. Host-tested by ThorPerfTests.c. The storage (a few KiB) is one IOMallocZero'd record behind
// one pointer (no __DATA growth: ThorSecond.h on the kernel's __DATA room).
#ifndef THOR_PERF_H
#define THOR_PERF_H
#include <stdint.h>

#define THOR_PERF_TOP 5
#define THOR_PERF_SEEN 2048          // open addressing table of thread ids (power of two)
#define THOR_PERF_PROBE 16
#define THOR_PERF_WINDOW_S 60
#define THOR_PERF_NAME 20
#define THOR_PERF_MC_BIAS 200000u   // mC + bias > 0 for every reading the probe reports (> -100000)

struct thor_perf_seen {uint64_t tid, time; uint32_t window;};
struct thor_perf_top {uint64_t tid, used; int32_t pid; char name[THOR_PERF_NAME];};
struct thor_perf_rec {
    struct thor_perf_seen seen[THOR_PERF_SEEN];
    struct thor_perf_top top[THOR_PERF_TOP];          // the window being collected
    struct thor_perf_top pub[THOR_PERF_TOP];          // the last finished window
    uint64_t total, pub_total;                        // all threads' CPU time in the window (mach units)
    uint64_t start_abs, pub_span;                     // the window's start, the finished window's length (mach units)
    uint32_t window, pub_window, start_s, pub_start_s;   // window number (1 = first), its start (s since boot); the finished one's
    uint64_t mc_sum, lvl_sum; uint32_t samples;       // the window's thermal samples: mc biased by THOR_PERF_MC_BIAS, all unsigned
                                                      // (the kernel builds with -fsanitize=signed-integer-overflow: no signed add)
    int32_t pub_mc, pub_lvl_x100, pub_mc_max; uint32_t pub_samples;
    int32_t mc_max;
    uint32_t visited, pub_visited, dropped, pub_dropped;   // threads seen in the last walk; threads without a table slot
};

// One thread's cumulative CPU time `now` (mach units) at window `window`. Returns the time used since the previous call for this thread
// in this or the previous window; 0 for a thread seen the first time (its history is unknown) or when the table has no slot for it.
static inline uint64_t thor_perf_delta(struct thor_perf_rec *r, uint64_t tid, uint64_t now, uint32_t window)
{
    struct thor_perf_seen *hit = 0, *spare = 0;
    for (unsigned k = 0; k < THOR_PERF_PROBE; ++k) {
        struct thor_perf_seen *s = &r->seen[(tid + k) & (THOR_PERF_SEEN - 1)];
        if (s->tid == tid && s->tid) {hit = s; break;}
        if (!spare && (!s->tid || (uint32_t)(window - s->window) > 1u)) spare = s;
    }
    if (!hit && !spare) {r->dropped++; return 0;}
    struct thor_perf_seen *s = hit ? hit : spare;
    const uint64_t used = hit && now >= s->time ? now - s->time : 0;
    s->tid = tid; s->time = now; s->window = window;
    return used;
}

// Keeps the THOR_PERF_TOP largest by `used` (ties: the earlier stays first), descending. used == 0 never enters: every slot's
// used >= 0 (unsigned), so the loop below always continues for it.
static inline void thor_perf_rank(struct thor_perf_top top[THOR_PERF_TOP], uint64_t tid, uint64_t used, int32_t pid, const char *name)
{
    for (unsigned k = 0; k < THOR_PERF_TOP; ++k) {
        if (top[k].used >= used) continue;
        for (unsigned m = THOR_PERF_TOP - 1; m > k; --m) top[m] = top[m - 1];
        top[k].tid = tid; top[k].used = used; top[k].pid = pid;
        unsigned i = 0;
        for (; name && name[i] && i < THOR_PERF_NAME - 1; ++i) top[k].name[i] = name[i];
        for (; i < THOR_PERF_NAME; ++i) top[k].name[i] = 0;
        return;
    }
}

// The window's thermal sample: mc the hottest group (THERMAL_NONE-like values <= -100000 are skipped), level 0..4 (or < 0: none).
static inline void thor_perf_sample(struct thor_perf_rec *r, int32_t mc, int32_t level)
{
    if (mc <= -100000) return;
    r->mc_sum += (uint64_t)((uint32_t)mc + THOR_PERF_MC_BIAS); r->lvl_sum += level < 0 ? 0u : (uint32_t)level; r->samples++;
    if (r->samples == 1 || mc > r->mc_max) r->mc_max = mc;
}

// Ends the window when THOR_PERF_WINDOW_S have passed since start_s: publishes top, total and the thermal means, starts the next one.
// Returns 1 when a window was published.
static inline int thor_perf_roll(struct thor_perf_rec *r, uint32_t now_s, uint64_t now_abs)
{
    if (!r->window) {r->window = 1; r->start_s = now_s; r->start_abs = now_abs; return 0;}
    if (now_s < r->start_s + THOR_PERF_WINDOW_S) return 0;
    for (unsigned k = 0; k < THOR_PERF_TOP; ++k) {r->pub[k] = r->top[k]; r->top[k].tid = 0; r->top[k].used = 0; r->top[k].pid = 0; r->top[k].name[0] = 0;}
    r->pub_total = r->total; r->total = 0;
    r->pub_span = now_abs > r->start_abs ? now_abs - r->start_abs : 0;
    r->pub_window = r->window; r->pub_start_s = r->start_s;
    r->pub_mc = r->samples ? (int32_t)((uint32_t)(r->mc_sum / r->samples) - THOR_PERF_MC_BIAS) : 0;
    r->pub_lvl_x100 = r->samples ? (int32_t)(uint32_t)(r->lvl_sum * 100u / r->samples) : -1;
    r->pub_mc_max = r->samples ? r->mc_max : 0;
    r->pub_samples = r->samples;
    r->pub_visited = r->visited; r->pub_dropped = r->dropped; r->dropped = 0;
    r->mc_sum = r->lvl_sum = 0; r->samples = 0; r->mc_max = 0;
    r->window++; r->start_s = now_s; r->start_abs = now_abs;
    return 1;
}

// used / span in per mille of one CPU (1000 = one CPU busy the whole window); 0 when span is 0.
static inline uint32_t thor_perf_permille(uint64_t used, uint64_t span)
{
    if (!span) return 0;
    if (used > UINT64_MAX / 1000u) return (uint32_t)(used / (span / 1000u ? span / 1000u : 1u));
    return (uint32_t)(used * 1000u / span);
}

// Row: "[thor perf] w=<n> s=<start> span=<ms> all=<permille> mc=<mean>/<max> lvl=<mean x100> n=<samples> thr=<visited>/<dropped>
//  bg=<ktrace-bg> kd=<kdebug_enable hex> | <name>:<pid> <permille> ..." (one CPU = 1000; 7 CPUs = 7000). kd != 0 means some
// tracer (tailspind in the background when ktrace-bg=1, or a foreground tool) has kdebug on.
#define THOR_PERF_ROW_FMT "[thor perf] w=%u s=%u span=%ums all=%u mc=%d/%d lvl=%d n=%u thr=%u/%u bg=%u kd=%x |"
#define THOR_PERF_ITEM_FMT " %.19s:%d %u"
#endif
