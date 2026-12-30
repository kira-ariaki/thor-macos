// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor top display: the frame timeline (kern.thor_top_time), its reset, and the counts of the cache flush switch (kern.thor_top_flush). The
// stamps come from the driver (GopFramebuffer NativeLegacyTop.h NLT_T_*, NLT_C_*). One writer, the work loop's gate; readers check `seq`.
#pragma once
#include <stdint.h>
// The same values as NLT_EV_*, NLT_T_WORDS, NLT_C_* and NLT_FL_*.
#define THOR_TOP_EV_TIME 7u
#define THOR_TOP_EV_MODE 8u
#define THOR_TOP_EV_FLUSHED 9u
#define THOR_TT_STAMPS 13u
#define THOR_TT_RETIRE 10u
#define THOR_TT_SEGS 12u          // stamp i to stamp i + 1
#define THOR_TT_ROWS 13u          // the segments, then the whole interval
#define THOR_TT_PARTS 3u
#define THOR_TT_MODES 3u
#define THOR_TT_BUCKETS 500u      // 100 us each: 0..50 ms
#define THOR_TT_LIMIT_US 50000u   // an interval this long or longer is idle time: counted in `idle`, not in the means
enum {
    TTT_N,       // intervals in the means
    TTT_EARLY,   // of these: the next swap arrived before this one had retired
    TTT_IDLE,    // intervals of 50 ms and more, left out
    TTT_BAD,     // stamps not in order, left out (never expected)
    TTT_SKIP,    // frames without a timeline: blank, scaled, half float, dropped
    TTT_COUNTS
};
struct thor_tt_rec {
    uint32_t seq;                 // odd while the writer is inside
    uint32_t mode;                // kern.thor_top_flush
    uint32_t reset, reset_done;   // resets asked for (a reader's write) and carried out (the writer)
    uint32_t c[TTT_COUNTS];
    uint32_t flush_n[THOR_TT_MODES], why[2];
    uint64_t flush_us[THOR_TT_MODES], part_us[THOR_TT_PARTS];
    uint64_t ticks[THOR_TT_ROWS], hz;
    uint32_t hist[THOR_TT_ROWS][THOR_TT_BUCKETS];
};
static inline uint64_t thor_tt_us(uint64_t ticks, uint64_t hz) {return hz ? ticks / hz * 1000000u + ticks % hz * 1000000u / hz : 0;}
template<class T> static inline T thor_tt_get(const T *p) {return __atomic_load_n(p, __ATOMIC_RELAXED);}
template<class T> static inline void thor_tt_put(T *p, T v) {__atomic_store_n(p, v, __ATOMIC_RELAXED);}
template<class T> static inline void thor_tt_inc(T *p, T v = 1) {thor_tt_put(p, static_cast<T>(thor_tt_get(p) + v));}
static inline void thor_tt_begin(struct thor_tt_rec *r) {
    thor_tt_inc(&r->seq); __atomic_thread_fence(__ATOMIC_RELEASE);
    const uint32_t want = __atomic_load_n(&r->reset, __ATOMIC_ACQUIRE);
    if (want == thor_tt_get(&r->reset_done)) return;
    for (auto &v : r->c) thor_tt_put(&v, 0u);
    for (auto &v : r->flush_n) thor_tt_put(&v, 0u);
    for (auto &v : r->why) thor_tt_put(&v, 0u);
    for (auto &v : r->flush_us) thor_tt_put(&v, uint64_t{0});
    for (auto &v : r->part_us) thor_tt_put(&v, uint64_t{0});
    for (auto &v : r->ticks) thor_tt_put(&v, uint64_t{0});
    for (auto &row : r->hist) for (auto &v : row) thor_tt_put(&v, 0u);
    thor_tt_put(&r->reset_done, want);
}
static inline void thor_tt_end(struct thor_tt_rec *r) {__atomic_store_n(&r->seq, thor_tt_get(&r->seq) + 1u, __ATOMIC_RELEASE);}
// gpu: a GPU turn that ran on after the swap had retired, so the time in which the next frame could be rendered beside it (0 for CPU copies).
// One interval. A stamp after the next arrival counts as that arrival, so the segments add up to the interval, tick for tick.
static inline void thor_tt_frame(struct thor_tt_rec *r, const uint64_t *t, uint64_t hz) {
    if (!t) {thor_tt_inc(&r->c[TTT_SKIP]); return;}
    const uint64_t next = t[THOR_TT_STAMPS - 1u];
    bool ok = hz && t[0] && next >= t[0];
    for (unsigned i = 1; i < THOR_TT_STAMPS - 1u; ++i) ok = ok && t[i] >= t[i - 1u];
    if (!ok) {thor_tt_inc(&r->c[TTT_BAD]); return;}
    const uint64_t whole = next - t[0];
    if (thor_tt_us(whole, hz) >= THOR_TT_LIMIT_US) {thor_tt_inc(&r->c[TTT_IDLE]); return;}
    thor_tt_put(&r->hz, hz); thor_tt_inc(&r->c[TTT_N]);
    if (t[THOR_TT_RETIRE] > next) thor_tt_inc(&r->c[TTT_EARLY]);
    for (unsigned i = 0; i < THOR_TT_ROWS; ++i) {
        const uint64_t a = i < THOR_TT_SEGS ? (t[i] < next ? t[i] : next) : t[0], b = i < THOR_TT_SEGS && t[i + 1u] < next ? t[i + 1u] : next;
        thor_tt_inc(&r->ticks[i], b - a);
        thor_tt_inc(&r->hist[i][thor_tt_us(b - a, hz) / 100u]);
    }
}
// c: mode done, why not the one asked for (0, 1 shape, 2 workers), ticks, each worker's ticks.
static inline void thor_tt_flushed(struct thor_tt_rec *r, const uint64_t *c, uint64_t hz) {
    if (c[0] >= THOR_TT_MODES || c[1] > 2u) return;
    thor_tt_inc(&r->flush_n[c[0]]); thor_tt_inc(&r->flush_us[c[0]], thor_tt_us(c[2], hz));
    if (c[1]) thor_tt_inc(&r->why[c[1] - 1u]);
    for (unsigned i = 0; i < THOR_TT_PARTS; ++i) thor_tt_inc(&r->part_us[i], thor_tt_us(c[3u + i], hz));
}
static inline void thor_tt_event(struct thor_tt_rec *r, unsigned event, uint64_t a, uint64_t b) {
    if (event == THOR_TOP_EV_MODE) {*reinterpret_cast<uint32_t *>(static_cast<uintptr_t>(a)) = thor_tt_get(&r->mode); return;}
    if (event != THOR_TOP_EV_TIME && event != THOR_TOP_EV_FLUSHED) return;
    const uint64_t *w = reinterpret_cast<const uint64_t *>(static_cast<uintptr_t>(a));
    thor_tt_begin(r);
    if (event == THOR_TOP_EV_TIME) thor_tt_frame(r, w, b); else thor_tt_flushed(r, w, b);
    thor_tt_end(r);
}
static inline int thor_tt_mode_set(struct thor_tt_rec *r, int mode) {
    if (mode < 0 || mode >= static_cast<int>(THOR_TT_MODES)) return 0;
    thor_tt_put(&r->mode, static_cast<uint32_t>(mode));
    return 1;
}
// What a reader prints: counts, then mean / p50 / p90 us of each row (a percentile is the upper edge of its 100 us bucket).
struct thor_tt_view {uint32_t mode, c[TTT_COUNTS], fn[THOR_TT_MODES], fu[THOR_TT_MODES], why[2], part[THOR_TT_PARTS], v[THOR_TT_ROWS][3];};
static inline uint32_t thor_tt_mean(uint64_t sum, uint32_t n) {return n ? static_cast<uint32_t>((sum + n / 2u) / n) : 0u;}
static inline uint32_t thor_tt_pct(const uint32_t *hist, uint32_t n, uint32_t pct) {
    const uint64_t want = (static_cast<uint64_t>(n) * pct + 99u) / 100u;
    uint64_t seen = 0;
    for (uint32_t i = 0; n && i < THOR_TT_BUCKETS; ++i) if ((seen += thor_tt_get(&hist[i])) >= want) return (i + 1u) * 100u;
    return 0;
}
// 0: the writer was inside, read again.
static inline int thor_tt_read(const struct thor_tt_rec *r, struct thor_tt_view *o) {
    const uint32_t seq = __atomic_load_n(&r->seq, __ATOMIC_ACQUIRE);
    if (seq & 1u) return 0;
    *o = thor_tt_view{};
    o->mode = thor_tt_get(&r->mode);
    if (__atomic_load_n(&r->reset, __ATOMIC_ACQUIRE) == thor_tt_get(&r->reset_done)) {   // else: asked for, no frame since: all zero
        const uint32_t n = thor_tt_get(&r->c[TTT_N]);
        for (unsigned i = 0; i < TTT_COUNTS; ++i) o->c[i] = thor_tt_get(&r->c[i]);
        for (unsigned i = 0; i < THOR_TT_MODES; ++i) {o->fn[i] = thor_tt_get(&r->flush_n[i]); o->fu[i] = thor_tt_mean(thor_tt_get(&r->flush_us[i]), o->fn[i]);}
        for (unsigned i = 0; i < 2u; ++i) o->why[i] = thor_tt_get(&r->why[i]);
        for (unsigned i = 0; i < THOR_TT_PARTS; ++i) o->part[i] = thor_tt_mean(thor_tt_get(&r->part_us[i]), o->fn[2]);
        for (unsigned i = 0; i < THOR_TT_ROWS; ++i) {
            o->v[i][0] = n ? static_cast<uint32_t>(thor_tt_us(thor_tt_get(&r->ticks[i]) / n, thor_tt_get(&r->hz))) : 0u;
            o->v[i][1] = thor_tt_pct(r->hist[i], n, 50u); o->v[i][2] = thor_tt_pct(r->hist[i], n, 90u);
        }
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return thor_tt_get(&r->seq) == seq;
}
#define THOR_TT_CAP 768u
#define THOR_TT_FMT "v2 n=%u early=%u idle=%u bad=%u skip=%u | us mean/p50/p90 iv=%u/%u/%u queue=%u/%u/%u kick=%u/%u/%u fence=%u/%u/%u prep=%u/%u/%u map=%u/%u/%u " \
                    "flush=%u/%u/%u rot=%u/%u/%u store=%u/%u/%u unmap=%u/%u/%u retire=%u/%u/%u gpu=%u/%u/%u next=%u/%u/%u | flush mode=%u n/us 0:%u/%u 1:%u/%u 2:%u/%u shape=%u worker=%u part=%u/%u/%u"
