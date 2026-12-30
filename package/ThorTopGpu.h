// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor top display: the switch and the counters of the GPU turn (kern.thor_top_gpu, kern.thor_top_gpu_stat). The turn itself: GopFramebuffer
// NativeLegacyTop.h NLT_G_*, NativeLegacyDisplay.cpp offerTurned. Events come from the work loop's gate, one at a time; readers take single words.
#pragma once
#include <stdint.h>
// The same values as NLT_EV_GPU_ASK, NLT_EV_GPU and NLT_G_*.
#define THOR_TOP_EV_GPU_ASK 10u
#define THOR_TOP_EV_GPU 11u
enum {
    THOR_TG_OFFERED, THOR_TG_DONE, THOR_TG_FAIL, THOR_TG_UNTAKEN, THOR_TG_DEAD, THOR_TG_HELD, THOR_TG_LATE, THOR_TG_UNSEEN, THOR_TG_PAINTED, THOR_TG_NOPAINT,
    THOR_TG_REUSE, THOR_TG_SCALED, THOR_TG_HALF, THOR_TG_FENCE, THOR_TG_SHAPE, THOR_TG_REFUSED, THOR_TG_KINDS
};
#define THOR_TG_STRIKES 3u   // endings in a row that were not THOR_TG_DONE: the switch goes back to 0
struct thor_tg_rec {
    uint32_t on;                     // kern.thor_top_gpu
    uint32_t c[THOR_TG_KINDS];
    uint32_t strikes, off;           // bad endings in a row; how often the switch turned itself off
    uint32_t max_us, copy_max_us;    // longest offer to completion, longest copy by the client's own clock
    uint64_t sum_us, copy_sum_us;    // of the THOR_TG_DONE frames
};
template<class T> static inline T thor_tg_get(const T *p) {return __atomic_load_n(p, __ATOMIC_RELAXED);}
template<class T> static inline void thor_tg_add(T *p, T v) {__atomic_fetch_add(p, v, __ATOMIC_RELAXED);}
static inline void thor_tg_max(uint32_t *p, uint32_t v) {if (v > thor_tg_get(p)) __atomic_store_n(p, v, __ATOMIC_RELAXED);}
// 0 or 1, nothing else; from the next frame on. Switching on starts the count of bad endings again.
static inline int thor_tg_set(struct thor_tg_rec *r, int on) {
    if (on != 0 && on != 1) return 0;
    if (on) __atomic_store_n(&r->strikes, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&r->on, static_cast<uint32_t>(on), __ATOMIC_RELEASE);
    return 1;
}
static inline void thor_tg_strike(struct thor_tg_rec *r) {
    if (__atomic_add_fetch(&r->strikes, 1u, __ATOMIC_RELAXED) < THOR_TG_STRIKES) return;
    uint32_t one = 1u;
    if (__atomic_compare_exchange_n(&r->on, &one, 0u, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) thor_tg_add(&r->off, 1u);
}
static inline void thor_tg_event(struct thor_tg_rec *r, unsigned event, uint64_t a, uint64_t b) {
    if (event == THOR_TOP_EV_GPU_ASK) {*reinterpret_cast<uint32_t *>(static_cast<uintptr_t>(a)) = __atomic_load_n(&r->on, __ATOMIC_ACQUIRE); return;}
    if (event != THOR_TOP_EV_GPU || a >= THOR_TG_KINDS) return;
    thor_tg_add(&r->c[a], 1u);
    if (a == THOR_TG_DONE) {
        const uint32_t us = static_cast<uint32_t>(b), copy = static_cast<uint32_t>(b >> 32);
        thor_tg_add(&r->sum_us, static_cast<uint64_t>(us)); thor_tg_add(&r->copy_sum_us, static_cast<uint64_t>(copy));
        thor_tg_max(&r->max_us, us); thor_tg_max(&r->copy_max_us, copy);
        __atomic_store_n(&r->strikes, 0u, __ATOMIC_RELAXED);
    } else if (a == THOR_TG_FAIL || a == THOR_TG_UNTAKEN || a == THOR_TG_DEAD || a == THOR_TG_HELD) thor_tg_strike(r);   // LATE follows HELD: counted there
}
// svc: 0 no hand-off service (boot without fb-gpu=1), 1 no client that can turn, 2 a frame is out, 3 ready. timed out = untaken + held.
#define THOR_TG_CAP 640u
#define THOR_TG_FMT "v1 on=%u svc=%u offered=%u done=%u fail=%u untaken=%u dead=%u held=%u late=%u unseen=%u painted=%u nopaint=%u reuse=%u | cpu scaled=%u half=%u fence=%u " \
                    "shape=%u refused=%u | off=%u strikes=%u | us total=%u/%u copy=%u/%u"
