// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor top display: the switch and the counters of its fence wait (ThorTop.cpp; the wait itself: GopFramebuffer NativeLegacyTop.h and
// NativeLegacyDisplay.cpp readyTop). Host-tested by ThorTopTests.cpp through tools/thor-top-test.py.
#pragma once
#include <stdint.h>
// Events of the top display, the same values as NLT_EV_* / NLT_B_*, and the words of a fence event, as NLS_F_*.
#define THOR_TOP_EV_LIMIT 1u
#define THOR_TOP_EV_SWAP 2u
#define THOR_TOP_EV_WAIT 3u
#define THOR_TOP_EV_FENCE 4u
#define THOR_TOP_EV_DROP 5u
#define THOR_TOP_EV_COPY 6u
#define THOR_TOP_B_WAITED 1u
#define THOR_TOP_B_CUT 2u
#define THOR_TOP_F_WAITED 3u
#define THOR_TOP_F_FLAGS 4u
#define THOR_TOP_LIM_MAX 250   // ms
// The limit at boot, ms, as the second display's. Measured on the device at 0 / 40 / 0 / 40 in one boot: 8 of 12 pictures damaged at 0, 0 of 12
// at 40; 80 waits, none timed out, the longest 14.8 ms.
#define THOR_TOP_LIM_BOOT 40
enum {
    TTP_LIM,     // the longest wait in us, 0 = off
    TTP_SWAPS,   // swaps with a surface accepted
    TTP_READY,   // copies whose fence had passed at the first look
    TTP_WAITS,   // waits begun = waits that ended in PASS, TMO, UNK or CUT + DROP + the one that runs now
    TTP_PASS,    // waits that ended because the fence passed
    TTP_TMO,     // waits that ended at the limit: copied anyway
    TTP_UNK,     // copies without an answer from the GPU (not published, stopped), with or without a wait before
    TTP_CUT,     // waits ended by switching off
    TTP_DROP,    // waits that ended without a copy: swap cancelled or dropped, display stopped
    TTP_LATE,    // fences taken after the swap's arrival (GPU lock busy then, or the switch was off)
    TTP_WMAX,    // longest wait since boot, us
    TTP_LMAX,    // longest wait since the limit was last set, us
    TTP_COPIES,  // frames copied, whether the switch is on or off
    TTP_WORDS
};
struct thor_top_rec {
    uint32_t w[TTP_WORDS];
    uint64_t sum;   // us of all waits that ended in a copy
};
static inline void thor_top_add(uint32_t *w) {__atomic_fetch_add(w, 1u, __ATOMIC_RELAXED);}
static inline void thor_top_max(uint32_t *w, uint32_t v) {if (v > __atomic_load_n(w, __ATOMIC_RELAXED)) __atomic_store_n(w, v, __ATOMIC_RELAXED);}
// 0..THOR_TOP_LIM_MAX ms, nothing else. One word, no lock.
static inline int thor_top_lim_set(struct thor_top_rec *r, int ms) {
    if (ms < 0 || ms > THOR_TOP_LIM_MAX) return 0;
    __atomic_store_n(&r->w[TTP_LMAX], 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&r->w[TTP_LIM], (uint32_t)ms * 1000u, __ATOMIC_RELAXED);
    return 1;
}
static inline void thor_top_fence(struct thor_top_rec *r, const uint32_t *f, uint64_t how) {
    const uint32_t flags = f[THOR_TOP_F_FLAGS];
    const int waited = (how & THOR_TOP_B_WAITED) != 0u;
    thor_top_add(&r->w[(how & THOR_TOP_B_CUT) ? TTP_CUT : (flags & 1u) ? TTP_TMO : (flags & 2u) ? TTP_UNK : waited ? TTP_PASS : TTP_READY]);
    if (flags & 4u) thor_top_add(&r->w[TTP_LATE]);
    __atomic_fetch_add(&r->sum, (uint64_t)f[THOR_TOP_F_WAITED], __ATOMIC_RELAXED);
    thor_top_max(&r->w[TTP_WMAX], f[THOR_TOP_F_WAITED]); thor_top_max(&r->w[TTP_LMAX], f[THOR_TOP_F_WAITED]);
}
static inline void thor_top_event(struct thor_top_rec *r, unsigned event, uint64_t a, uint64_t b) {
    if (event == THOR_TOP_EV_LIMIT) *(uint32_t *)(uintptr_t)a = __atomic_load_n(&r->w[TTP_LIM], __ATOMIC_RELAXED);
    else if (event == THOR_TOP_EV_SWAP) thor_top_add(&r->w[TTP_SWAPS]);
    else if (event == THOR_TOP_EV_WAIT) thor_top_add(&r->w[TTP_WAITS]);
    else if (event == THOR_TOP_EV_FENCE) thor_top_fence(r, (const uint32_t *)(uintptr_t)a, b);
    else if (event == THOR_TOP_EV_DROP) thor_top_add(&r->w[TTP_DROP]);
    else if (event == THOR_TOP_EV_COPY) thor_top_add(&r->w[TTP_COPIES]);
}
// kern.thor_top: up ms, lim ms, the counters above, wsum / wmax / lmax us.
#define THOR_TOP_CAP 320u
#define THOR_TOP_FMT "v1 up=%u lim=%u swaps=%u copies=%u ready=%u waits=%u pass=%u tmo=%u unk=%u cut=%u drop=%u late=%u wsum=%llu wmax=%u lmax=%u"
