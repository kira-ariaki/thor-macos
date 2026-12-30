// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor top display: are frames lost to the refresh grid (kern.thor_top_pace), and the switch for the reported times (kern.thor_top_grid).
// The stamps are those of kern.thor_top_time and NLT_EV_TICK / NLT_EV_REPORT (GopFramebuffer NativeLegacyTop.h). One writer, the work loop's
// gate; readers check `seq`. Cleared by kern.thor_top_reset together with the timeline.
//   Phases are eighths of a period, so times that have nothing to do with a grid fill the eight buckets evenly. Two grids:
//   rel  the driver's last tick if one was sent, else the last reported Presentation_time before the frame (QuartzCore's reference)
//   fix  a grid of the nominal period through the first arrival after the reset, never moved
//   wake   where QuartzCore would start the next frame: the first whole period after the arrival, counted from the reported time before the frame.
//          first: the next swap came less than a period after that point, later: a period or more was lost, both by how long before (-) or
//          after (+) that point this frame retired, 0.5 ms each from -4 ms, the ends open. off: the next swap came before the point.
//   Everything here is in cntpct_el0 ticks; the driver converts its mach times.
#pragma once
#include "ThorTopTime.h"
#define THOR_TOP_EV_TICK 12u
#define THOR_TOP_EV_REPORT 13u
#define THOR_TOP_EV_GRID 14u
#define THOR_TP_MS 40u            // 1 ms buckets, and one more for 40 ms and longer
#define THOR_TP_PARTS 8u
#define THOR_TP_RING 16u          // ticks kept: a frame is reported at the next one's first look, up to 50 ms and a copy later
#define THOR_TP_WAKE 16u          // 0.5 ms buckets, -4..4 ms
#define THOR_TP_LATE_US 1000u     // a tick this long after its due time is late
enum {TPS_ARRIVE, TPS_FENCE, TPS_RETIRE, TPS_WORDS};
enum {
    TPC_N,       // intervals counted, the same as n= of kern.thor_top_time
    TPC_TICKED,  // of these: against ticks the driver sent
    TPC_NOREF,   // of these: no reference before the frame, no rel phase
    TPC_AHEAD,   // of these: arrived before the reference, the arrival has no rel phase
    TPC_TICKS, TPC_LATE, TPC_MISSED,   // ticks sent, late, periods without one
    TPC_REPORTS, // swaps retired with a reported time
    TPC_OFF,     // of the intervals: the next swap came before the expected wake
    TPC_COUNTS
};
struct thor_tp_rec {
    uint32_t seq, reset_done, grid;   // grid: kern.thor_top_grid
    uint32_t c[TPC_COUNTS];
    uint32_t iv[THOR_TP_MS + 1u], next[THOR_TP_MS + 1u], per[5];   // per: ticks (or periods, rounded) between two arrivals: 0, 1, 2, 3, 4 and more
    uint32_t rel[TPS_WORDS][THOR_TP_PARTS], fix[TPS_WORDS][THOR_TP_PARTS], wake[2][THOR_TP_WAKE];   // wake: first, later
    // Not cleared by the reset:
    uint32_t ticks;                   // ticks ever put in the ring
    uint64_t ring[THOR_TP_RING], period, hz, ref[2], anchor, sent, timed;   // ref: reported times, [1] the newest
};
static inline void thor_tp_begin(struct thor_tp_rec *r, const uint32_t *reset) {
    thor_tt_inc(&r->seq); __atomic_thread_fence(__ATOMIC_RELEASE);
    const uint32_t want = __atomic_load_n(reset, __ATOMIC_ACQUIRE);
    if (want == thor_tt_get(&r->reset_done)) return;
    for (auto &v : r->c) thor_tt_put(&v, 0u);
    for (auto &v : r->iv) thor_tt_put(&v, 0u);
    for (auto &v : r->next) thor_tt_put(&v, 0u);
    for (auto &v : r->per) thor_tt_put(&v, 0u);
    for (auto &row : r->rel) for (auto &v : row) thor_tt_put(&v, 0u);
    for (auto &row : r->fix) for (auto &v : row) thor_tt_put(&v, 0u);
    for (auto &row : r->wake) for (auto &v : row) thor_tt_put(&v, 0u);
    thor_tt_put(&r->anchor, uint64_t{0});
    thor_tt_put(&r->reset_done, want);
}
static inline unsigned thor_tp_ms(uint64_t ticks, uint64_t hz) {const uint64_t ms = thor_tt_us(ticks, hz) / 1000u; return ms < THOR_TP_MS ? static_cast<unsigned>(ms) : THOR_TP_MS;}
static inline unsigned thor_tp_part(uint64_t since, uint64_t period) {return static_cast<unsigned>(since % period * THOR_TP_PARTS / period);}
// The newest tick not after t and less than two periods before it; 0: none.
static inline uint64_t thor_tp_tick_at(const struct thor_tp_rec *r, uint64_t t) {
    uint64_t best = 0;
    for (auto &v : r->ring) {const uint64_t k = thor_tt_get(&v); if (k && k <= t && k > best) best = k;}
    return best && t - best < 2u * thor_tt_get(&r->period) ? best : 0;
}
// One frame against the expected wake; ref <= arrive.
__attribute__((always_inline)) static inline void thor_tp_wake(struct thor_tp_rec *r, uint64_t ref, uint64_t arrive, uint64_t retire, uint64_t next, uint64_t period, uint64_t hz) {
    const uint64_t wake = ref + ((arrive - ref) / period + 1u) * period, from = retire + hz / 250u;
    if (next < wake) {thor_tt_inc(&r->c[TPC_OFF]); return;}
    const uint64_t half = from > wake ? thor_tt_us(from - wake, hz) / 500u : 0u;
    thor_tt_inc(&r->wake[next - wake >= period][half < THOR_TP_WAKE ? half : THOR_TP_WAKE - 1u]);
}
static inline void thor_tp_frame(struct thor_tp_rec *r, const uint64_t *t, uint64_t hz) {
    if (!t || !hz) return;
    const uint64_t next = t[THOR_TT_STAMPS - 1u], s[TPS_WORDS] = {t[0], t[3], t[THOR_TT_RETIRE]}, period = thor_tt_get(&r->period);
    for (unsigned i = 1; i < THOR_TT_STAMPS - 1u; ++i) if (t[i] < t[i - 1u]) return;   // `bad` of the timeline
    if (!t[0] || thor_tt_us(next - t[0], hz) >= THOR_TT_LIMIT_US) return;
    thor_tt_inc(&r->c[TPC_N]);
    thor_tt_inc(&r->iv[thor_tp_ms(next - t[0], hz)]);
    thor_tt_inc(&r->next[next > s[TPS_RETIRE] ? thor_tp_ms(next - s[TPS_RETIRE], hz) : 0u]);
    if (!period) {thor_tt_inc(&r->c[TPC_NOREF]); return;}
    if (!thor_tt_get(&r->anchor)) thor_tt_put(&r->anchor, t[0]);
    const uint64_t anchor = thor_tt_get(&r->anchor), ref = thor_tt_get(&r->ref[0]);
    const bool ticked = thor_tp_tick_at(r, t[0]) != 0;
    uint64_t between = (next - t[0] + period / 2u) / period;
    if (ticked) {
        thor_tt_inc(&r->c[TPC_TICKED]); between = 0;
        for (auto &v : r->ring) {const uint64_t k = thor_tt_get(&v); between += k > t[0] && k <= next;}
    } else if (!ref) thor_tt_inc(&r->c[TPC_NOREF]);
    else if (t[0] < ref) thor_tt_inc(&r->c[TPC_AHEAD]);
    else thor_tp_wake(r, ref, t[0], s[TPS_RETIRE], next, period, hz);
    thor_tt_inc(&r->per[between < 4u ? between : 4u]);
    for (unsigned i = 0; i < TPS_WORDS; ++i) {
        thor_tt_inc(&r->fix[i][thor_tp_part(s[i] - anchor, period)]);
        const uint64_t from = ticked ? thor_tp_tick_at(r, s[i]) : ref;
        if (from && s[i] >= from) thor_tt_inc(&r->rel[i][thor_tp_part(s[i] - from, period)]);
    }
}
static inline void thor_tp_tick(struct thor_tp_rec *r, const uint64_t *k, uint64_t hz) {
    const uint32_t n = thor_tt_get(&r->ticks);
    thor_tt_put(&r->ring[n % THOR_TP_RING], k[0]); thor_tt_put(&r->ticks, n + 1u); thor_tt_put(&r->period, k[2]); thor_tt_put(&r->hz, hz);
    thor_tt_inc(&r->c[TPC_TICKS]);
    if (thor_tt_us(k[1], hz) >= THOR_TP_LATE_US) thor_tt_inc(&r->c[TPC_LATE]);
    if (k[2]) thor_tt_inc(&r->c[TPC_MISSED], static_cast<uint32_t>(k[1] / k[2]));
}
static inline void thor_tp_event(struct thor_tp_rec *r, const uint32_t *reset, unsigned event, uint64_t a, uint64_t b) {
    if (event == THOR_TOP_EV_GRID) {*reinterpret_cast<uint32_t *>(static_cast<uintptr_t>(a)) = thor_tt_get(&r->grid); return;}
    if (event != THOR_TOP_EV_TIME && event != THOR_TOP_EV_TICK && event != THOR_TOP_EV_REPORT) return;
    const uint64_t *w = reinterpret_cast<const uint64_t *>(static_cast<uintptr_t>(a));
    thor_tp_begin(r, reset);
    if (event == THOR_TOP_EV_TIME) thor_tp_frame(r, w, b);
    else if (event == THOR_TOP_EV_TICK) thor_tp_tick(r, w, b);
    else {
        thor_tt_inc(&r->c[TPC_REPORTS]); thor_tt_put(&r->ref[0], thor_tt_get(&r->ref[1])); thor_tt_put(&r->ref[1], w[0]);
        thor_tt_put(&r->period, w[1]); thor_tt_put(&r->sent, w[2]); thor_tt_put(&r->timed, w[3]); thor_tt_put(&r->hz, b);
    }
    __atomic_store_n(&r->seq, thor_tt_get(&r->seq) + 1u, __ATOMIC_RELEASE);
}
static inline int thor_tp_grid_set(struct thor_tp_rec *r, int on) {
    if (on != 0 && on != 1) return 0;
    thor_tt_put(&r->grid, static_cast<uint32_t>(on));
    return 1;
}
struct thor_tp_view {uint32_t grid, period_us, sent, timed, c[TPC_COUNTS], per[5], iv[THOR_TP_MS + 1u], next[THOR_TP_MS + 1u], rel[TPS_WORDS][THOR_TP_PARTS], fix[TPS_WORDS][THOR_TP_PARTS], wake[2][THOR_TP_WAKE];};
// 0: the writer was inside, read again.
static inline int thor_tp_read(const struct thor_tp_rec *r, const uint32_t *reset, struct thor_tp_view *o) {
    const uint32_t seq = __atomic_load_n(&r->seq, __ATOMIC_ACQUIRE);
    if (seq & 1u) return 0;
    *o = thor_tp_view{};
    o->grid = thor_tt_get(&r->grid); o->period_us = static_cast<uint32_t>(thor_tt_us(thor_tt_get(&r->period), thor_tt_get(&r->hz)));
    o->sent = static_cast<uint32_t>(thor_tt_get(&r->sent)); o->timed = static_cast<uint32_t>(thor_tt_get(&r->timed));
    if (__atomic_load_n(reset, __ATOMIC_ACQUIRE) == thor_tt_get(&r->reset_done)) {   // else: asked for, no event since: all zero
        for (unsigned i = 0; i < TPC_COUNTS; ++i) o->c[i] = thor_tt_get(&r->c[i]);
        for (unsigned i = 0; i < 5u; ++i) o->per[i] = thor_tt_get(&r->per[i]);
        for (unsigned i = 0; i <= THOR_TP_MS; ++i) {o->iv[i] = thor_tt_get(&r->iv[i]); o->next[i] = thor_tt_get(&r->next[i]);}
        for (unsigned i = 0; i < TPS_WORDS; ++i) for (unsigned k = 0; k < THOR_TP_PARTS; ++k) {o->rel[i][k] = thor_tt_get(&r->rel[i][k]); o->fix[i][k] = thor_tt_get(&r->fix[i][k]);}
        for (unsigned i = 0; i < 2u; ++i) for (unsigned k = 0; k < THOR_TP_WAKE; ++k) o->wake[i][k] = thor_tt_get(&r->wake[i][k]);
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return thor_tt_get(&r->seq) == seq;
}
// The head, then ten lists: " iv=" and " next=" 41 counts (0..39 ms, longer), " rel arrive=" " fence=" " retire=" and " fix arrive=" ... 8 each, " wake first=" " later=" 16 each.
#define THOR_TP_CAP 2560u
#define THOR_TP_FMT "v2 n=%u per=%u/%u/%u/%u/%u grid=%u T=%u ticked=%u noref=%u ahead=%u ticks=%u late=%u missed=%u reports=%u sent=%u timed=%u off=%u"
