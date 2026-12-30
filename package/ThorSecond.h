// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor second display instance, round T49 / B7a (boot argument legacy-second=1; default 0: nothing runs, no row, the top display is
// unchanged). After the top NativeLegacyDisplay is published (LegacyDisplayProbe.cpp stage 10) ThorSecond.cpp registers a second
// NativeLegacyDisplay over a plain kernel buffer (IOBufferMemoryDescriptor, 1240 x 1080 x 32 bpp, its own stride), external = true, on
// its own IOService nub that is also /arm-io/gop-display1 (device_type ext-display-subsystem) in the live device-tree plane, so
// IOMobileFramebuffer.framework expects two pipes and names it external-0. Both happen inside the boot thread's late probe, before
// launchd starts WindowServer. No panel light: no display controller, DSI, panel power, PMIC/SPMI, regulator, GCC, RPMh, TLMM, SMMU.
// Refused (logged; only the small record is allocated, no buffer, no display) with thor-bdisp set, or unless the top display is up in phase 4 with offline-legacy-register=1.
// Pure logic here (decision, record, events, rows); host-tested by ThorSecondTests.cpp. C and C++ (BootLog.c includes it with
// THOR_SECOND_ROWS).
#ifndef THOR_SECOND_H
#define THOR_SECOND_H
#include <stdint.h>

// ---- The buffer: the GOP side's NativeLegacySecond.h NLS_WIDTH/HEIGHT/STRIDE/BYTES/DOT_PITCH (ThorSecondTests.cpp compares them).
// 1240 x 1080 landscape, rows padded to 4992 bytes (not 4960), 0x528000 bytes (16 KiB pages). ----
#define THOR_SECOND_WIDTH 1240u
#define THOR_SECOND_HEIGHT 1080u
#define THOR_SECOND_STRIDE 4992u
#define THOR_SECOND_BYTES 0x528000ull
#define THOR_SECOND_DOT_PITCH 422u
#if defined(__cplusplus)
static_assert(THOR_SECOND_STRIDE >= THOR_SECOND_WIDTH * 4u && (uint64_t)THOR_SECOND_STRIDE * THOR_SECOND_HEIGHT <= THOR_SECOND_BYTES &&
              (THOR_SECOND_BYTES & 0x3fffu) == 0, "second buffer");
#endif

// ---- Decision. ----
#define THOR_SECOND_WHY_ARG    0x01u   // legacy-second is set but not 1
#define THOR_SECOND_WHY_BDISP  0x02u   // thor-bdisp is set to anything but 9: the bottom-panel bring-up rounds and B7a never run together
                                       // (T52: thor-bdisp=9, round B7b, is the one bottom-panel mode that needs the second instance)
#define THOR_SECOND_WHY_TOP    0x04u   // the top display did not reach stage 10
#define THOR_SECOND_WHY_PHASE  0x08u   // offline-legacy-phase is not 4 (no logical PM, no swaps)
#define THOR_SECOND_WHY_REG    0x10u   // offline-legacy-register is not 1 (registerService would hit the backend guard)
// Inputs: each argument's value and whether it was present. Returns 0 when the second instance must not run at all (legacy-second
// absent or 0: silent), 1 when it may run, or -(why bits) when it is refused (logged).
static inline int thor_second_decide(int has_arg, uint32_t arg, int has_bdisp, uint32_t bdisp, uint32_t top_stage, uint32_t phase,
                                     uint32_t reg) {
    if (!has_arg || arg == 0u) return 0;
    uint32_t why = 0;
    if (arg != 1u) why |= THOR_SECOND_WHY_ARG;
    if (has_bdisp && bdisp != 0u && bdisp != 9u) why |= THOR_SECOND_WHY_BDISP;
    if (top_stage != 10u) why |= THOR_SECOND_WHY_TOP;
    if (phase != 4u) why |= THOR_SECOND_WHY_PHASE;
    if (reg != 1u) why |= THOR_SECOND_WHY_REG;
    return why ? -(int)why : 1;
}

// ---- Events from the second instance (GOP NativeLegacySecond.h NLS_EV_*, same values; ThorSecondTests.cpp compares them). ----
#define THOR_SECOND_EV_START_HW 1u
#define THOR_SECOND_EV_REGISTER 2u
#define THOR_SECOND_EV_VALIDATE 3u
#define THOR_SECOND_EV_COPY 4u
#define THOR_SECOND_EV_FAIL 5u
#define THOR_SECOND_EV_RETIRE 6u
#define THOR_SECOND_EV_HASH 7u
#define THOR_SECOND_EV_CLIENT 8u
#define THOR_SECOND_EV_PM 9u
#define THOR_SECOND_EV_KICK 10u
#define THOR_SECOND_EV_CANCEL 11u
#define THOR_SECOND_EV_SURFACE 12u   // T50: a = address of uint32_t[THOR_SECOND_V_WORDS] (the checked surface), b = 1 accepted, 0 refused
#define THOR_SECOND_EV_RAW 13u       // T52: a = address of uint32_t[THOR_SECOND_R_WORDS] (raw source words of one row), b = 0
#define THOR_SECOND_EV_REQUEST 14u   // T54: a = address of uint32_t[THOR_SECOND_RQ_WORDS] (a non-full request and its plan), b = 0
#define THOR_SECOND_EV_LOAD 15u      // T54: a = pixels stored by one copy, b = its convert us | dirty copies whose audit missed << 32
#define THOR_SECOND_EV_DAMAGE 16u    // T54: a = the rectangle the copy changed (view x | y << 16 | w << 32 | h << 48), b = 1 dirty copy

// ---- T50: the second instance's surface check (GOP NativeLegacySecond.h NLS_V_* / NLS_SUB_*, same values; ThorSecondTests.cpp compares
// them). One entry per checked swap; the record keeps the first 8 refusals, the latest every-1000th refusal and the latest accepted
// surface (the first and every 1000th after). ----
#define THOR_SECOND_V_N 0u
#define THOR_SECOND_V_REASON 1u
#define THOR_SECOND_V_MASK 2u
#define THOR_SECOND_V_SW 3u
#define THOR_SECOND_V_SH 4u
#define THOR_SECOND_V_FMT 5u
#define THOR_SECOND_V_PL 6u
#define THOR_SECOND_V_ST 7u
#define THOR_SECOND_V_AL 8u
#define THOR_SECOND_V_ML 9u
#define THOR_SECOND_V_DW 10u
#define THOR_SECOND_V_DH 11u
#define THOR_SECOND_V_OFF0 12u       // T51: plane 0 offset / bytes per row, plane 1 offset / bytes per row (0 without planes)
#define THOR_SECOND_V_ST0 13u
#define THOR_SECOND_V_OFF1 14u
#define THOR_SECOND_V_ST1 15u
#define THOR_SECOND_V_WORDS 16u
#define THOR_SECOND_V_FIRST 8u        // refusals kept in full from the first one
#define THOR_SECOND_V_EVERY 1000u     // then every this many
#define THOR_SECOND_V_PERIODIC 8u     // entry index of the latest every-1000th refusal
#define THOR_SECOND_V_ACCEPT 9u       // entry index of the latest kept accepted surface
#define THOR_SECOND_V_ENTRIES 10u
#define THOR_SECOND_SUB_WH 1u
#define THOR_SECOND_SUB_FMT 2u
#define THOR_SECOND_SUB_MEM 4u
#define THOR_SECOND_SUB_BOUNDS 8u
// The name of the first failing sub-check (the same order as NLS nls_second_sub), "ok" when none.
static inline const char *thor_second_sub_name(uint32_t mask) {
    return (mask & THOR_SECOND_SUB_WH) ? "w/h" : (mask & THOR_SECOND_SUB_FMT) ? "fmt" : (mask & THOR_SECOND_SUB_MEM) ? "mem" :
           (mask & THOR_SECOND_SUB_BOUNDS) ? "bounds" : "ok";
}

// ---- Record native_thor_second[THOR_SECOND_WORDS] (u32). ----
enum {
    TS_STATE,        // 0 off; 1 set up, start running; 2 started and registered; negative: -(why) refused, -64 - step failed at step
    TS_WHY, TS_T_MS,
    TS_BUF, TS_NUB, TS_DT, TS_PROBE, TS_ATTACH, TS_START,   // 1 = that setup step succeeded
    TS_HW, TS_HW_ARG,          // startHardware result, mapping bytes (or the refusal step)
    TS_REG, TS_EXT,            // registerService calls, external readable as true at the last one
    TS_VAL_OK, TS_VAL_REF, TS_VAL_REASON,
    TS_COPIES, TS_LAST_BYTES, TS_LAST_KIND, TS_FAIL_N, TS_FAIL_STEP,
    TS_RET_OK, TS_RET_NO, TS_KICK_REF, TS_CANCEL,
    TS_PM_N, TS_PM_STAGE, TS_PM_STATUS, TS_PM_ORD,
    TS_HASH_N, TS_HASH, TS_HASH_AT, TS_HASH_FIRST, TS_HASH_CHANGES,
    TS_CLIENT_N, TS_CLIENT_STATUS, TS_CLIENT_TYPE, TS_CLIENT_PID,
    TS_V_N, TS_A_N,            // T50: surfaces the second instance's check refused / accepted
    TS_HASH_LIT, TS_HASH_BLACK,   // T51: non-black pixels at the last hash; hashed copies with none (an all-black picture)
    TS_WORDS_USED
};
#define THOR_SECOND_WORDS 48u
#define THOR_SECOND_STEP_FAIL(step) (-64 - (int)(step))   // setup steps: 1 buffer, 2 display, 3 configure, 4 nub, 5 dt, 6 probe, 7 attach, 8 start
#if defined(__cplusplus)
static_assert(TS_WORDS_USED <= THOR_SECOND_WORDS, "native_thor_second layout");
#endif
// ---- T52: per-frame statistics of the second display's copied picture (read-only; computed by ThorSecond.cpp on the display's work
// loop right after a copy, from the board's own buffer, never the surface). Due: copies 1..16, then every 8th (the newest 8 kept). The
// L entry (the last copy before the round deadline thor-b6-undo-at, default 570 s of cntpct) is taken by a ThorSecond.cpp kernel thread at
// the deadline from the same buffer, off the display's work loop. Words of one entry: copy number, uptime ms, FNV-1a over the visible
// bytes (the same hash as GopFramebuffer nls_fnv1a, so F n=1 equals the H row's first=), non-black pixels (whole frame),
// R / G / B min | max << 8 | mean << 16 over a grid of every 16th pixel in both directions (78 x 68), and the BGRA word at the centre
// and the four corners inset 32 px. The buffer is the second instance's BGRA (word A << 24 | R << 16 | G << 8 | B). ----
#define THOR_SECOND_F_FIRST 16u
#define THOR_SECOND_F_EVERY 8u
#define THOR_SECOND_F_RING 8u
#define THOR_SECOND_F_LAST (THOR_SECOND_F_FIRST + THOR_SECOND_F_RING)   // entry index of the newest copy before the deadline
#define THOR_SECOND_F_ENTRIES (THOR_SECOND_F_LAST + 1u)
#define THOR_SECOND_F_TRIES 4u        // L: passes until no copy landed during one (0x80 | tries when one always did)
#define THOR_SECOND_F_GRID 16u
#define THOR_SECOND_F_INSET 32u
enum {TSF_N, TSF_T, TSF_FNV, TSF_LIT, TSF_R, TSF_G, TSF_B, TSF_C, TSF_TL, TSF_TR, TSF_BL, TSF_BR, TSF_US, THOR_SECOND_F_WORDS};   // TSF_US: compute us
// Raw source words (GopFramebuffer NLS_EV_RAW, NLS_R_*: the same layout): copy, row, plane offset, plane bytes per row, 16 words of
// that row of plane 0 as the surface holds them; rows 0 and 540 of the first 2 copies.
#define THOR_SECOND_R_N 0u
#define THOR_SECOND_R_ROW 1u
#define THOR_SECOND_R_OFF 2u
#define THOR_SECOND_R_ST 3u
#define THOR_SECOND_R_W0 4u
#define THOR_SECOND_R_WORDS 20u
#define THOR_SECOND_R_ENTRIES 4u
enum {TSQ_TAKEN, TSQ_LASTN, TSQ_DEADLINE, TSQ_RAWN, TSQ_THREAD, THOR_SECOND_Q_WORDS = 8};
// Which entry copy n takes (or -1): the first 16 their own, every 8th after into the ring.
static inline int thor_second_f_slot(uint32_t n) {
    if (!n) return -1;
    if (n <= THOR_SECOND_F_FIRST) return (int)(n - 1u);
    if (n % THOR_SECOND_F_EVERY == 0u) return (int)(THOR_SECOND_F_FIRST + (n / THOR_SECOND_F_EVERY) % THOR_SECOND_F_RING);
    return -1;
}
// The statistics of one picture into e[THOR_SECOND_F_WORDS] (n, t set by the caller). Returns 0 (e untouched but zeroed stats) when the
// rows do not fit.
static inline int thor_second_f_stats(const volatile uint32_t *buf, uint64_t bytes, uint32_t stride, uint32_t w, uint32_t h, uint32_t *e) {
    for (unsigned i = TSF_FNV; i < THOR_SECOND_F_WORDS; ++i) e[i] = 0;
    if (!buf || w <= 2u * THOR_SECOND_F_INSET || h <= 2u * THOR_SECOND_F_INSET || (stride & 3u) || stride < w * 4u ||
        (uint64_t)stride * (h - 1u) + (uint64_t)w * 4u > bytes) return 0;
    const uint32_t sw = stride / 4u;
    uint32_t fnv = 2166136261u, lit = 0;
    for (uint32_t y = 0; y < h; ++y) {
        const volatile uint32_t *row = buf + (uint64_t)y * sw;
        for (uint32_t x = 0; x < w; ++x) {
            const uint32_t p = row[x];
            fnv = (fnv ^ (p & 0xffu)) * 16777619u; fnv = (fnv ^ ((p >> 8) & 0xffu)) * 16777619u;   // bytes in memory order (little-endian)
            fnv = (fnv ^ ((p >> 16) & 0xffu)) * 16777619u; fnv = (fnv ^ (p >> 24)) * 16777619u;
            lit += (p & 0x00ffffffu) != 0u;
        }
    }
    uint32_t mn[3] = {255u, 255u, 255u}, mx[3] = {0, 0, 0}, cnt = 0;
    uint64_t sum[3] = {0, 0, 0};
    for (uint32_t y = 0; y < h; y += THOR_SECOND_F_GRID)
        for (uint32_t x = 0; x < w; x += THOR_SECOND_F_GRID) {
            const uint32_t p = buf[(uint64_t)y * sw + x];
            const uint32_t c[3] = {(p >> 16) & 0xffu, (p >> 8) & 0xffu, p & 0xffu};   // R, G, B
            for (unsigned i = 0; i < 3u; ++i) {if (c[i] < mn[i]) mn[i] = c[i]; if (c[i] > mx[i]) mx[i] = c[i]; sum[i] += c[i];}
            ++cnt;
        }
    for (unsigned i = 0; i < 3u; ++i) e[TSF_R + i] = mn[i] | mx[i] << 8 | (uint32_t)(sum[i] / cnt) << 16;
    const uint32_t L = THOR_SECOND_F_INSET, R = w - 1u - THOR_SECOND_F_INSET, T = THOR_SECOND_F_INSET, B = h - 1u - THOR_SECOND_F_INSET;
    e[TSF_FNV] = fnv; e[TSF_LIT] = lit;
    e[TSF_C] = buf[(uint64_t)(h / 2u) * sw + w / 2u];
    e[TSF_TL] = buf[(uint64_t)T * sw + L]; e[TSF_TR] = buf[(uint64_t)T * sw + R];
    e[TSF_BL] = buf[(uint64_t)B * sw + L]; e[TSF_BR] = buf[(uint64_t)B * sw + R];
    return 1;
}
// ---- T54: the second instance's request rows (GopFramebuffer NLS_Q_*: the same layout; ThorSecondTests.cpp compares them). The
// first THOR_SECOND_RQ_KEEP requests that are not the T53 full-frame shape, accepted or refused: count, verdict (0 or 5 taken, 30 + sub
// refused: 31 option word +1156, 32 dims, 33 source, 34 destination, 36 scaled non-BGRA/10-bit, 37 half float partial), plan kind
// (0 refused, 1 copy, 2 scaled), rect0 x/y/w/h, rect1 x/y/w/h, the option words +1156 / +1160 / +1164, dims w / h, dirty valid,
// dirty copy, scaled, dirty x/y/w/h. ----
#define THOR_SECOND_RQ_KEEP 16u
#define THOR_SECOND_RQ_WORDS 24u
enum {TSR_N, TSR_VERDICT, TSR_KIND, TSR_R0, TSR_R1 = TSR_R0 + 4, TSR_OPT = TSR_R1 + 4, TSR_DW = TSR_OPT + 3, TSR_DH, TSR_DV, TSR_DIRTY, TSR_SCALED,
      TSR_D, TSR_END = TSR_D + 4};
// ---- T54: load accounting. Cumulative counters (ThorSecond.cpp, from the second instance's events) and one 10 s window (BootLog.c,
// at each slot: thor_second_load_tick). Window words: index, uptime s at its end, its length s, second-display swaps offered / accepted /
// refused (reason 30-37 the request, 41-44 the surface, other), pixels stored, convert us, copies by kind (0 BGRA, 6 b3a8, other),
// dirty copies, audit misses (total), bottom-panel blits, blit us, blitted kilopixels, top-screen swaps validated. ----
enum {TSL_OFF, TSL_ACC, TSL_R3, TSL_R4, TSL_RX, TSL_DIRTY, TSL_MISS, TSL_K0, TSL_K6, TSL_KO, TSL_WORDS};
enum {TSW_OFF, TSW_ACC, TSW_R3, TSW_R4, TSW_RX, TSW_PX, TSW_CUS, TSW_K0, TSW_K6, TSW_KO, TSW_DIRTY, TSW_MISS, TSW_BLIT, TSW_BUS, TSW_BKPX,
      TSW_TOP, TSW_WORDS};
// T56: the second display's swap pacing, to tell the frame-rate limits apart on the device. The writer is native_legacy_second_observed
// (WindowServer's swap call and the display's work loop, one at a time under the family's gate); BootLog closes a window with the load
// window and keeps its result in TSP_W_*. Arrival: the interval between two swaps offered (EV_VALIDATE), in buckets of 2 ms up to 64 ms,
// then 64-128, 128-256, 256-512, 512-1024 ms and longer. Retire: us from a swap's arrival to its retirement (EV_RETIRE a = 1). Defer:
// us from the kick to the deferred copy (NLS_EV_DEFER, patch 0009).
#define THOR_SECOND_PACE_NB 37u
enum {TSP_H, TSP_MAXI = TSP_H + THOR_SECOND_PACE_NB, TSP_N, TSP_RET_N, TSP_RET_SUM, TSP_RET_MAX, TSP_DEF_N, TSP_DEF_SUM, TSP_DEF_MAX, TSP_SYNC,
      TSP_PREV_H, TSP_PREV_N = TSP_PREV_H + THOR_SECOND_PACE_NB, TSP_PREV_RET_N, TSP_PREV_RET_SUM, TSP_PREV_DEF_N, TSP_PREV_DEF_SUM,
      TSP_W_N, TSP_W_P50, TSP_W_P90, TSP_W_MAX, TSP_W_RET_N, TSP_W_RET_AVG, TSP_W_RET_MAX, TSP_W_DEF_N, TSP_W_DEF_AVG, TSP_W_DEF_MAX, TSP_W_SEQ,
      TSP_WORDS};
#define THOR_SECOND_EV_DEFER 17u     // T56: a = us from the kick to its deferred run, b = 1: the kick runs synchronously (no timer)
// ---- T63: the copy's fence wait, the buffer's gate, copy time per core, the latest request, GPU job times (GopFramebuffer patch 0012,
// NativeLegacySecond.h NLS_EV_GATE.. / NLS_G_* / NLS_F_*: the same layout). sy: cumulative; BootLog closes a window with the load window
// (thor_second_sync_close: sums become differences, maxima are taken and reset, levels are copied).
// The gate: one word, bit 1 the copy is inside the buffer, bit 2 the blit is, bit 4 a refused blit waits for its turn (the next copy lets it
// go first: with copies back to back the blit would otherwise find a new copy inside each time). Nobody sleeps holding a lock: a side that finds the other
// inside goes away and looks again, for a bounded time, then enters anyway (counted as an overlap). legacy-second-excl=0: both always
// enter (T62 and before), the overlaps are still counted. ----
#define THOR_SECOND_EV_GATE 18u
#define THOR_SECOND_EV_FENCE 19u
#define THOR_SECOND_EV_CPU 20u
#define THOR_SECOND_EV_LATEST 21u
#define THOR_SECOND_EV_LIMIT 22u     // T74: a = address of the fence wait limit in us; b = 1 the boot argument's (kept), 0 the one in force is put there
#define THOR_SECOND_EV_PROBE 23u     // T75: a = address of {settle us, recheck}, filled here; b = 0
#define THOR_SECOND_EV_RECHECK 24u   // T75: a = changed bands (8 bits) | flags << 8 (1 no second look, 2 new GPU work since the capture, 4 unknown); b = us
#define THOR_SECOND_IN_COPY 1u
#define THOR_SECOND_IN_BLIT 2u
#define THOR_SECOND_WANT_BLIT 4u
#define THOR_SECOND_CORES 8u
// T74: TSY_SET .. TSY_BLITS serve the two sysctls (ThorSecond.cpp) and stand among the levels, so closing a log window never resets them.
enum {TSY_GATE, TSY_EXCL, TSY_FLAGS, TSY_LIM,                                          // levels
      TSY_SET,                       // the limit in force, us (atomic: kern.thor_fence_ms writes it, a swap's first look reads it)
      TSY_WTOP, TSY_LTOP,            // longest fence wait since boot / of the copies since the limit last changed, us
      TSY_MODE,                      // requests whose plan, source size or destination differs from the one before
      TSY_BLITS,                     // the blit's turns in the buffer (the blit thread)
      TSY_SETTLE, TSY_RECHECK,       // T75: kern.thor_settle_ms and kern.thor_recheck, as set (atomic)
      TSY_CHG, TSY_CHGB, TSY_ADV, TSY_RN, TSY_RX, TSY_AU, TSY_HUS,   // T75: second looks (THOR_SECOND_LIVE_FMT), the display's work loop
      TSY_N, TSY_OUT, TSY_LEFT, TSY_ALL, TSY_WSUM, TSY_TMO, TSY_UNK, TSY_LATE,         // sums: the display's work loop
      TSY_CHOLD, TSY_CSEEN, TSY_CSUM,
      TSY_BHOLD, TSY_BSEEN, TSY_BSUM,                                                  // sums: the blit thread
      TSY_J, TSY_CPUN = TSY_J + 6, TSY_CPUS = TSY_CPUN + THOR_SECOND_CORES, TSY_MOVED = TSY_CPUS + THOR_SECOND_CORES,
      TSY_WMAX, TSY_CMAX, TSY_BMAX, TSY_CPUM, TSY_RQN = TSY_CPUM + THOR_SECOND_CORES,  // maxima, then levels again
      TSY_RQ, TSY_WORDS = TSY_RQ + THOR_SECOND_RQ_WORDS};
static inline uint32_t *thor_second_gate_word(volatile uint32_t *sy) {return (uint32_t *)(uintptr_t)(sy + TSY_GATE);}
// 1: me is inside now (*over: so is the other), 0: refused.
static inline int thor_second_gate_enter(volatile uint32_t *sy, uint32_t me, int force, int *over) {
    uint32_t *const g = thor_second_gate_word(sy);
    *over = 0;
    const uint32_t blit = me == THOR_SECOND_IN_BLIT, other = blit ? THOR_SECOND_IN_COPY : THOR_SECOND_IN_BLIT;
    const uint32_t stop = blit ? other : other | THOR_SECOND_WANT_BLIT, always = !sy[TSY_EXCL] || force;
    uint32_t old = __atomic_load_n(g, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint32_t in = always || !(old & stop);
        const uint32_t now = in ? (blit ? old & ~THOR_SECOND_WANT_BLIT : old) | me : blit ? old | THOR_SECOND_WANT_BLIT : old;
        if (now != old && !__atomic_compare_exchange_n(g, &old, now, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) continue;
        *over = in && (old & other) != 0u;
        return (int)in;
    }
}
// The blit's leave also takes back its waiting bit (the thread may end while it waits).
static inline void thor_second_gate_leave(volatile uint32_t *sy, uint32_t me) {
    (void)__atomic_fetch_and(thor_second_gate_word(sy), ~(me == THOR_SECOND_IN_BLIT ? me | THOR_SECOND_WANT_BLIT : me), __ATOMIC_ACQ_REL);
}
static inline void thor_second_add(volatile uint32_t *w, uint32_t v) {const uint32_t o = *w; *w = o + v;}
static inline void thor_second_max(volatile uint32_t *w, uint32_t v) {if (v > *w) *w = v;}
// T74: the fence wait limit. Only 1..THOR_SECOND_LIM_MAX ms is taken; one word, no lock.
#define THOR_SECOND_LIM_MAX 250
static inline uint32_t *thor_second_lim_word(volatile uint32_t *sy) {return (uint32_t *)(uintptr_t)(sy + TSY_SET);}
static inline uint32_t thor_second_lim_us(volatile uint32_t *sy) {return __atomic_load_n(thor_second_lim_word(sy), __ATOMIC_RELAXED);}
static inline int thor_second_lim_set(volatile uint32_t *sy, int ms) {
    if (ms < 1 || ms > THOR_SECOND_LIM_MAX) return 0;
    __atomic_store_n(thor_second_lim_word(sy), (uint32_t)ms * 1000u, __ATOMIC_RELAXED);
    return 1;
}
// T75: the two test switches, i = TSY_SETTLE (0..80 ms) or TSY_RECHECK (0, 1). Each one word, no lock.
#define THOR_SECOND_SETTLE_MAX 80
static inline uint32_t thor_second_switch(volatile uint32_t *sy, unsigned i) {return __atomic_load_n((uint32_t *)(uintptr_t)(sy + i), __ATOMIC_RELAXED);}
static inline int thor_second_switch_set(volatile uint32_t *sy, unsigned i, int v) {
    if ((i != TSY_SETTLE && i != TSY_RECHECK) || v < 0 || v > (i == TSY_SETTLE ? THOR_SECOND_SETTLE_MAX : 1)) return 0;
    __atomic_store_n((uint32_t *)(uintptr_t)(sy + i), (uint32_t)v, __ATOMIC_RELAXED);
    return 1;
}
// One try of a side (h: its first counter, TSY_CHOLD or TSY_BHOLD; m: its maximum). waited: us since its first refusal, 0 on the first try.
static inline int thor_second_gate_try(volatile uint32_t *sy, uint32_t me, unsigned h, unsigned m, uint32_t waited, int force) {
    int over = 0;
    if (!thor_second_gate_enter(sy, me, force, &over)) {if (!waited) thor_second_add(sy + h, 1u); return 0;}
    if (over) thor_second_add(sy + h + 1u, 1u);
    if (me == THOR_SECOND_IN_BLIT) thor_second_add(sy + TSY_BLITS, 1u);
    if (waited) {thor_second_add(sy + h + 2u, waited); thor_second_max(sy + m, waited);}
    return 1;
}
// The four events (not the gate's release: the copy and fail events do that, ThorSecond.cpp).
static inline void thor_second_sync_event(volatile uint32_t *sy, unsigned event, uint64_t a, uint64_t b) {
    if (event == THOR_SECOND_EV_GATE) {
        uint32_t *const g = (uint32_t *)(uintptr_t)a;
        g[2] = (uint32_t)thor_second_gate_try(sy, THOR_SECOND_IN_COPY, TSY_CHOLD, TSY_CMAX, g[1], g[0] != 0u);
    } else if (event == THOR_SECOND_EV_FENCE) {
        const uint32_t *const f = (const uint32_t *)(uintptr_t)a;
        thor_second_add(sy + TSY_N, 1u); thor_second_add(sy + TSY_OUT, f[0] != 0u); thor_second_add(sy + TSY_LEFT, f[1] != 0u);
        thor_second_add(sy + TSY_ALL, f[2] != 0u); thor_second_add(sy + TSY_WSUM, f[3]); thor_second_max(sy + TSY_WMAX, f[3]);
        thor_second_add(sy + TSY_TMO, f[4] & 1u); thor_second_add(sy + TSY_UNK, (f[4] >> 1) & 1u); thor_second_add(sy + TSY_LATE, (f[4] >> 2) & 1u);
        if (sy[TSY_LIM] != f[5]) sy[TSY_LTOP] = 0u;   // T74
        thor_second_max(sy + TSY_WTOP, f[3]); thor_second_max(sy + TSY_LTOP, f[3]);
        sy[TSY_FLAGS] = f[4]; sy[TSY_LIM] = f[5];
    } else if (event == THOR_SECOND_EV_CPU) {
        const uint32_t us = (uint32_t)a, c0 = (uint32_t)(a >> 32) & 0xffu, c1 = (uint32_t)(a >> 40) & 0xffu;
        (void)b;
        if (c0 != c1) thor_second_add(sy + TSY_MOVED, 1u);
        if (c0 >= THOR_SECOND_CORES) return;
        thor_second_add(sy + TSY_CPUN + c0, 1u); thor_second_add(sy + TSY_CPUS + c0, us); thor_second_max(sy + TSY_CPUM + c0, us);
    } else if (event == THOR_SECOND_EV_LATEST) {
        const uint32_t *const q = (const uint32_t *)(uintptr_t)a;
        const volatile uint32_t *const last = sy + TSY_RQ;
        uint32_t diff = q[TSR_KIND] ^ last[TSR_KIND];   // T74: plan, source size, destination; not the source's position
        for (unsigned i = TSR_R0 + 2u; i < TSR_OPT; ++i) diff |= q[i] ^ last[i];
        if (diff && sy[TSY_RQN]) thor_second_add(sy + TSY_MODE, 1u);
        for (unsigned i = 1; i < THOR_SECOND_RQ_WORDS; ++i) sy[TSY_RQ + i] = q[i];
        thor_second_add(sy + TSY_RQN, 1u);
    } else if (event == THOR_SECOND_EV_LIMIT) {
        uint32_t *const us = (uint32_t *)(uintptr_t)a;
        if (b) {__atomic_store_n(thor_second_lim_word(sy), *us, __ATOMIC_RELAXED); return;}
        const uint32_t set = thor_second_lim_us(sy);
        if (set) *us = set;
    } else if (event == THOR_SECOND_EV_PROBE) {
        uint32_t *const p = (uint32_t *)(uintptr_t)a;
        p[0] = thor_second_switch(sy, TSY_SETTLE) * 1000u; p[1] = thor_second_switch(sy, TSY_RECHECK);
    } else if (event == THOR_SECOND_EV_RECHECK) {
        const uint32_t mask = (uint32_t)a & 0xffu, flags = (uint32_t)(a >> 8);
        thor_second_add(sy + TSY_HUS, (uint32_t)b);
        if (flags & 1u) {thor_second_add(sy + TSY_RX, 1u); return;}
        thor_second_add(sy + TSY_RN, 1u);
        if (!mask) return;
        thor_second_add(sy + TSY_CHG, 1u);
        for (uint32_t m = mask; m; m &= m - 1u) thor_second_add(sy + TSY_CHGB, 1u);
        thor_second_add(sy + TSY_ADV, (flags >> 1) & 1u); thor_second_add(sy + TSY_AU, (flags >> 2) & 1u);
    }
}
// jobs: the GPU driver's job counters native_adreno_job_time (timed, stamped, > 8 / 16 / 33 / 100 ms; plain memory), null without it.
static inline void thor_second_sync_close(volatile uint32_t *sy, volatile uint32_t *prev, volatile uint32_t *win, const volatile uint32_t *jobs) {
    if (jobs) for (unsigned i = 0; i < 6u; ++i) sy[TSY_J + i] = jobs[i];
    for (unsigned i = 0; i < TSY_WORDS; ++i) {
        const uint32_t v = sy[i];
        if (i >= TSY_N && i < TSY_WMAX) {win[i] = v - prev[i]; prev[i] = v;}
        else {win[i] = v; if (i >= TSY_WMAX && i < TSY_RQN) sy[i] = 0u;}
    }
}
static inline unsigned thor_second_pace_bucket(uint64_t us) {
    if (us < 64000u) return (unsigned)(us / 2000u);
    if (us < 128000u) return 32u;
    if (us < 256000u) return 33u;
    if (us < 512000u) return 34u;
    if (us < 1024000u) return 35u;
    return 36u;
}
// the bucket's upper edge in ms (the value a percentile row reports; 9999 for the open bucket)
static inline uint32_t thor_second_pace_edge_ms(unsigned b) {
    if (b < 32u) return 2u * (b + 1u);
    static const uint32_t e[5] = {128u, 256u, 512u, 1024u, 9999u};
    return b < THOR_SECOND_PACE_NB ? e[b - 32u] : 9999u;
}
static inline uint32_t thor_second_sat(uint64_t v) {return v > 0xffffffffull ? 0xffffffffu : (uint32_t)v;}
// One event at now_us (last: the record's pace_last, the last arrival's us, 0 before the first).
static inline void thor_second_pace_event(volatile uint32_t *p, volatile uint64_t *last, unsigned event, uint64_t a, uint64_t b, uint64_t now_us) {
    if (event == THOR_SECOND_EV_VALIDATE) {
        if (*last && now_us >= *last) {
            const uint64_t d = now_us - *last;
            const unsigned k = TSP_H + thor_second_pace_bucket(d);
            p[k] = p[k] + 1u; p[TSP_N] = p[TSP_N] + 1u;
            if (thor_second_sat(d) > p[TSP_MAXI]) p[TSP_MAXI] = thor_second_sat(d);
        }
        *last = now_us ? now_us : 1u;
    } else if (event == THOR_SECOND_EV_RETIRE && a) {
        const uint32_t d = *last && now_us >= *last ? thor_second_sat(now_us - *last) : 0u;
        p[TSP_RET_N] = p[TSP_RET_N] + 1u; p[TSP_RET_SUM] = p[TSP_RET_SUM] + d;
        if (d > p[TSP_RET_MAX]) p[TSP_RET_MAX] = d;
    } else if (event == THOR_SECOND_EV_DEFER) {
        if (b) {p[TSP_SYNC] = p[TSP_SYNC] + 1u; return;}
        const uint32_t d = thor_second_sat(a);
        p[TSP_DEF_N] = p[TSP_DEF_N] + 1u; p[TSP_DEF_SUM] = p[TSP_DEF_SUM] + d;
        if (d > p[TSP_DEF_MAX]) p[TSP_DEF_MAX] = d;
    }
}
// The bucket edge (ms) below which pct percent of the n intervals fall (h: the window's histogram); 0 when n is 0.
static inline uint32_t thor_second_pace_pct(const uint32_t *h, uint32_t n, uint32_t pct) {
    if (!n) return 0u;
    const uint64_t want = ((uint64_t)n * pct + 99u) / 100u;
    uint64_t seen = 0;
    for (unsigned i = 0; i < THOR_SECOND_PACE_NB; ++i) {seen += h[i]; if (seen >= want && want) return thor_second_pace_edge_ms(i);}
    return thor_second_pace_edge_ms(THOR_SECOND_PACE_NB - 1u);
}
// Close a pacing window (BootLog, when the load window closes): deltas since the last close into TSP_W_*, the maxima taken and reset.
static inline void thor_second_pace_close(volatile uint32_t *p) {
    uint32_t h[THOR_SECOND_PACE_NB];
    for (unsigned i = 0; i < THOR_SECOND_PACE_NB; ++i) {const uint32_t c = p[TSP_H + i]; h[i] = c - p[TSP_PREV_H + i]; p[TSP_PREV_H + i] = c;}
    const uint32_t n = p[TSP_N] - p[TSP_PREV_N]; p[TSP_PREV_N] = p[TSP_N];
    const uint32_t rn = p[TSP_RET_N] - p[TSP_PREV_RET_N], rs = p[TSP_RET_SUM] - p[TSP_PREV_RET_SUM];
    p[TSP_PREV_RET_N] = p[TSP_RET_N]; p[TSP_PREV_RET_SUM] = p[TSP_RET_SUM];
    const uint32_t dn = p[TSP_DEF_N] - p[TSP_PREV_DEF_N], ds = p[TSP_DEF_SUM] - p[TSP_PREV_DEF_SUM];
    p[TSP_PREV_DEF_N] = p[TSP_DEF_N]; p[TSP_PREV_DEF_SUM] = p[TSP_DEF_SUM];
    p[TSP_W_N] = n; p[TSP_W_P50] = thor_second_pace_pct(h, n, 50u); p[TSP_W_P90] = thor_second_pace_pct(h, n, 90u);
    p[TSP_W_MAX] = p[TSP_MAXI] / 1000u; p[TSP_MAXI] = 0u;
    p[TSP_W_RET_N] = rn; p[TSP_W_RET_AVG] = rn ? rs / rn : 0u; p[TSP_W_RET_MAX] = p[TSP_RET_MAX]; p[TSP_RET_MAX] = 0u;
    p[TSP_W_DEF_N] = dn; p[TSP_W_DEF_AVG] = dn ? ds / dn : 0u; p[TSP_W_DEF_MAX] = p[TSP_DEF_MAX]; p[TSP_DEF_MAX] = 0u;
    p[TSP_W_SEQ] = p[TSP_W_SEQ] + 1u;
}
#define THOR_SECOND_LOAD_S 10u
// The bucket of a validation reason (EV_VALIDATE b).
static inline unsigned thor_second_ref_bucket(uint32_t reason) {return reason >= 30u && reason <= 39u ? TSL_R3 : reason >= 41u && reason <= 44u ? TSL_R4 : TSL_RX;}
// The copy-kind counter of EV_COPY b.
static inline unsigned thor_second_kind_slot(uint32_t kind) {return kind == 0u ? TSL_K0 : kind == 6u ? TSL_K6 : TSL_KO;}
// ---- T54: what each copy changed, for the bottom panel's blit (ThorBmem.cpp reads it, never stores): dmg[n % THOR_SECOND_DMG] = the
// view rectangle copy n changed (EV_DAMAGE; the whole display when the copy sent none: blank fill, half float), written before the copy
// count reaches n (release); the blit takes the union of copies last+1 .. n, or the whole display when more than THOR_SECOND_DMG
// copies passed. ----
#define THOR_SECOND_DMG 64u
#define THOR_SECOND_DMG_FULL ((uint64_t)THOR_SECOND_WIDTH << 32 | (uint64_t)THOR_SECOND_HEIGHT << 48)
static inline uint32_t thor_second_dmg_x(uint64_t r) {return (uint32_t)(r & 0x7fffu);}
static inline uint32_t thor_second_dmg_y(uint64_t r) {return (uint32_t)((r >> 16) & 0x7fffu);}
static inline uint32_t thor_second_dmg_w(uint64_t r) {return (uint32_t)((r >> 32) & 0x7fffu);}
static inline uint32_t thor_second_dmg_h(uint64_t r) {return (uint32_t)((r >> 48) & 0x7fffu);}
// One rectangle clipped to the display (0 = empty). Packed as NLS_EV_DAMAGE.
static inline uint64_t thor_second_dmg_clip(uint64_t r) {
    const uint32_t x = thor_second_dmg_x(r), y = thor_second_dmg_y(r);
    if (x >= THOR_SECOND_WIDTH || y >= THOR_SECOND_HEIGHT || !thor_second_dmg_w(r) || !thor_second_dmg_h(r)) return 0;
    const uint32_t w = thor_second_dmg_w(r) < THOR_SECOND_WIDTH - x ? thor_second_dmg_w(r) : THOR_SECOND_WIDTH - x;
    const uint32_t h = thor_second_dmg_h(r) < THOR_SECOND_HEIGHT - y ? thor_second_dmg_h(r) : THOR_SECOND_HEIGHT - y;
    return (uint64_t)x | (uint64_t)y << 16 | (uint64_t)w << 32 | (uint64_t)h << 48;
}
// The bounding union of two (clipped) rectangles; 0 is empty.
static inline uint64_t thor_second_dmg_union(uint64_t a, uint64_t b) {
    a = thor_second_dmg_clip(a); b = thor_second_dmg_clip(b);
    if (!a) return b;
    if (!b) return a;
    const uint32_t x0 = thor_second_dmg_x(a) < thor_second_dmg_x(b) ? thor_second_dmg_x(a) : thor_second_dmg_x(b);
    const uint32_t y0 = thor_second_dmg_y(a) < thor_second_dmg_y(b) ? thor_second_dmg_y(a) : thor_second_dmg_y(b);
    const uint32_t ax1 = thor_second_dmg_x(a) + thor_second_dmg_w(a), bx1 = thor_second_dmg_x(b) + thor_second_dmg_w(b);
    const uint32_t ay1 = thor_second_dmg_y(a) + thor_second_dmg_h(a), by1 = thor_second_dmg_y(b) + thor_second_dmg_h(b);
    const uint32_t x1 = ax1 > bx1 ? ax1 : bx1, y1 = ay1 > by1 ? ay1 : by1;
    return (uint64_t)x0 | (uint64_t)y0 << 16 | (uint64_t)(x1 - x0) << 32 | (uint64_t)(y1 - y0) << 48;
}
// The union of copies last+1 .. n from the ring (full when n - last > THOR_SECOND_DMG or last is 0: no blit yet). n2: the copy count
// read again after the ring (a writer that lapped the ring meanwhile makes it full).
static inline uint64_t thor_second_dmg_since(const volatile uint64_t *dmg, uint32_t last, uint32_t n, uint32_t n2) {
    if (!dmg || !last || n - last > THOR_SECOND_DMG || n2 - last > THOR_SECOND_DMG) return THOR_SECOND_DMG_FULL;
    uint64_t u = 0;
    for (uint32_t c = last + 1u; c != n + 1u; ++c) u = thor_second_dmg_union(u, dmg[c % THOR_SECOND_DMG]);
    return u;
}

// The whole state lives in one IOMallocZero'd record published through the single pointer native_thor_second (8 bytes of kernel
// __common): the T48 kernel's native __DATA ends 0xa0 bytes below the next retained kext's segment, so new statics in __common/__bss
// would push it into that kext (prelink: "Native __DATA overlaps a retained segment"). Allocated only when legacy-second is set.
struct thor_second_rec {
    volatile uint32_t k[THOR_SECOND_WORDS];
    volatile char client[20];        // the last client process of the second display
    volatile uint64_t object2;       // the second NativeLegacyDisplay (LegacyDisplayProbe.cpp refuses its mapping hook), 0 when none
    void *display, *nub, *buffer;    // kept until reboot once started
    volatile uint32_t v[THOR_SECOND_V_ENTRIES][THOR_SECOND_V_WORDS];   // T50: kept surface checks (THOR_SECOND_V_*), word 0 the count
    // T52 (appended: the record is IOMallocZero'd at its sizeof, BootLog.c reads k/client/v by name)
    volatile uint32_t f[THOR_SECOND_F_ENTRIES][THOR_SECOND_F_WORDS];    // frame statistics (TSF_*), word TSF_N the copy number (0 empty)
    volatile uint32_t raw[THOR_SECOND_R_ENTRIES][THOR_SECOND_R_WORDS];  // raw plane-0 words (THOR_SECOND_R_*)
    volatile uint32_t q[THOR_SECOND_Q_WORDS];                           // TSQ_*: stats taken, the L row's tries, the deadline s, raw rows kept
    volatile uint64_t buf_va;        // the second instance's buffer (kernel VA of the IOBufferMemoryDescriptor), 0 until started
    volatile uint32_t buf_bytes, buf_stride;
    // T54 (appended)
    volatile uint32_t rq[THOR_SECOND_RQ_KEEP][THOR_SECOND_RQ_WORDS];   // request rows (TSR_*), word TSR_N the count (0 empty)
    volatile uint32_t rq_n;                                            // requests reported (the first THOR_SECOND_RQ_KEEP kept)
    volatile uint32_t ld[TSL_WORDS];                                   // cumulative load counters (TSL_*)
    volatile uint64_t ld_px, ld_us;                                    // pixels stored, convert us (cumulative)
    volatile uint64_t dmg[THOR_SECOND_DMG];                            // damage of copy n at n % THOR_SECOND_DMG (view rectangle)
    volatile uint64_t dmg_next;                                        // EV_DAMAGE of the copy in progress (0 none yet)
    volatile uint64_t win_prev[TSW_WORDS];                             // BootLog: the cumulative values at the last window's end
    volatile uint32_t win[TSW_WORDS];                                  // BootLog: the last closed window (TSW_*)
    volatile uint32_t win_n, win_t, win_dt;                            // windows closed, uptime s of the last end, its length s
    // T56 (appended): round B7b's copy wake-up (ThorBmem.cpp thor_bmem_b7_notify / b7Wait): the IOLock (0 until the blit starts), a copy
    // pending, the uptime us of its signal; the swap pacing words (TSP_*, thor_second_pace_*)
    volatile uint64_t b7_lock, b7_sig_us;
    volatile uint32_t b7_pending;
    volatile uint32_t pace[TSP_WORDS];
    volatile uint64_t pace_last;
    // T63 (appended): TSY_* now, at the last window's end, and the last closed window
    volatile uint32_t sy[TSY_WORDS], sy_prev[TSY_WORDS], sy_win[TSY_WORDS];
};
// T74: the words of kern.thor_second, in the order of THOR_SECOND_LIVE_FMT: every count since boot (32 bits: differences are right across a
// wrap), read without a lock while the display runs, so one row may be a frame apart between two words. up: ms. lim: the limit in force, used:
// the last copy's, ms. n .. any: as the F row. wsum: us waited, wmax / lmax: longest since boot / since the limit changed. avoid / seen: as
// the G row. blit: the blit's turns. mode: TSY_MODE. ref / fail / canc: swaps refused, copies failed, swaps given up. k0 / k6 / ko: copies by
// source format (BGRA, b3a8, other). dirty / miss: partial copies, their audit misses. on: legacy-second-fence at the last copy.
// T75, counts that stand still while kern.thor_recheck is 0: rn copies looked at twice; chg of those, how many had a source that changed after
// the copy started; chgb their changed bands (at most 8 each); adv those with GPU work submitted since the fence was captured; au those where
// that is unknown. rx: kept swaps without a second look. hus: us spent on the hashes. settle (ms), recheck: the switches as set now.
#define THOR_SECOND_LIVE_FMT "v1 up=%u lim=%u used=%u n=%u out=%u left=%u tmo=%u unk=%u late=%u any=%u wsum=%u wmax=%u lmax=%u avoid=%u seen=%u blit=%u mode=%u ref=%u fail=%u canc=%u k0=%u k6=%u ko=%u dirty=%u miss=%u on=%u excl=%u" \
    " chg=%u chgb=%u adv=%u settle=%u recheck=%u rn=%u rx=%u au=%u hus=%u"
#define THOR_SECOND_LIVE_WORDS 36u
#define THOR_SECOND_LIVE_CAP 768u
static inline void thor_second_live(struct thor_second_rec *r, uint32_t up_ms, uint32_t *v) {
    volatile uint32_t *const s = r->sy;
    const uint32_t hold = s[TSY_CHOLD] + s[TSY_BHOLD], seen = s[TSY_CSEEN] + s[TSY_BSEEN], avoid = hold - seen;
    const uint32_t w[THOR_SECOND_LIVE_WORDS] = {
        up_ms, thor_second_lim_us(s) / 1000u, s[TSY_LIM] / 1000u, s[TSY_N], s[TSY_OUT], s[TSY_LEFT], s[TSY_TMO], s[TSY_UNK], s[TSY_LATE], s[TSY_ALL],
        s[TSY_WSUM], s[TSY_WTOP], s[TSY_LTOP], avoid < 0x80000000u ? avoid : 0u, seen, s[TSY_BLITS], s[TSY_MODE],
        r->k[TS_VAL_REF], r->k[TS_FAIL_N], r->k[TS_CANCEL], r->ld[TSL_K0], r->ld[TSL_K6], r->ld[TSL_KO], r->ld[TSL_DIRTY], r->ld[TSL_MISS],
        (s[TSY_FLAGS] >> 3) & 1u, s[TSY_EXCL],
        s[TSY_CHG], s[TSY_CHGB], s[TSY_ADV], thor_second_switch(s, TSY_SETTLE), thor_second_switch(s, TSY_RECHECK), s[TSY_RN], s[TSY_RX], s[TSY_AU], s[TSY_HUS]};
    for (unsigned i = 0; i < THOR_SECOND_LIVE_WORDS; ++i) v[i] = w[i];
}
// T52: one frame-statistics entry (the caller computed e with thor_second_f_stats and set TSF_N / TSF_T).
static inline void thor_second_f_put(volatile uint32_t *dst, const uint32_t *e) {
    for (unsigned i = 1; i < THOR_SECOND_F_WORDS; ++i) dst[i] = e[i];
    dst[TSF_N] = e[TSF_N];
}
// T54: one request row (NLS_EV_REQUEST words) into the record, the first THOR_SECOND_RQ_KEEP only; word TSR_N becomes its number.
static inline void thor_second_request(volatile uint32_t *rq, volatile uint32_t *rq_n, const uint32_t *w) {
    if (!rq || !rq_n || !w) return;
    const uint32_t n = *rq_n + 1u;
    *rq_n = n;
    if (n > THOR_SECOND_RQ_KEEP) return;
    volatile uint32_t *e = rq + (n - 1u) * THOR_SECOND_RQ_WORDS;
    for (unsigned i = 1; i < THOR_SECOND_RQ_WORDS; ++i) e[i] = w[i];
    e[TSR_N] = n;
}
// T54: the load counters of one event (validation, copy, load); the second instance's work loop is the only writer.
static inline void thor_second_load_event(volatile uint32_t *ld, volatile uint64_t *px, volatile uint64_t *us, unsigned event, uint64_t a, uint64_t b) {
    if (event == THOR_SECOND_EV_VALIDATE) {
        ld[TSL_OFF] = ld[TSL_OFF] + 1u;
        if (a) ld[TSL_ACC] = ld[TSL_ACC] + 1u;
        else {const unsigned k = thor_second_ref_bucket((uint32_t)b); ld[k] = ld[k] + 1u;}
    } else if (event == THOR_SECOND_EV_COPY) {
        const unsigned k = thor_second_kind_slot((uint32_t)b); ld[k] = ld[k] + 1u;
    } else if (event == THOR_SECOND_EV_LOAD) {
        *px = *px + a; *us = *us + (b & 0xffffffffu); ld[TSL_MISS] = (uint32_t)(b >> 32);
    } else if (event == THOR_SECOND_EV_DAMAGE) {
        if (b) ld[TSL_DIRTY] = ld[TSL_DIRTY] + 1u;
    }
}
// T54: the cumulative values of a window from the record and the board's other counters (top-screen swaps validated: GopFramebuffer
// native_legacy_swapstat[0]; blits, blit us, blitted kilopixels: ThorBmem.h B7W_*).
static inline void thor_second_load_cum(const volatile uint32_t *ld, uint64_t px, uint64_t us, uint32_t blits, uint32_t bus, uint32_t bkpx,
                                        uint32_t top, uint64_t *c) {
    c[TSW_OFF] = ld[TSL_OFF]; c[TSW_ACC] = ld[TSL_ACC]; c[TSW_R3] = ld[TSL_R3]; c[TSW_R4] = ld[TSL_R4]; c[TSW_RX] = ld[TSL_RX];
    c[TSW_PX] = px; c[TSW_CUS] = us; c[TSW_K0] = ld[TSL_K0]; c[TSW_K6] = ld[TSL_K6]; c[TSW_KO] = ld[TSL_KO]; c[TSW_DIRTY] = ld[TSL_DIRTY];
    c[TSW_MISS] = ld[TSL_MISS]; c[TSW_BLIT] = blits; c[TSW_BUS] = bus; c[TSW_BKPX] = bkpx; c[TSW_TOP] = top;
}
// T54: called at each log slot (uptime now_s). The first call only starts the window; once THOR_SECOND_LOAD_S or more passed, the
// window closes: win = the deltas (each clamped to 32 bits; TSW_MISS stays the total), win_n counts it. Returns 1 when one closed.
static inline int thor_second_load_tick(volatile uint64_t *prev, volatile uint32_t *win, volatile uint32_t *win_n, volatile uint32_t *win_t,
                                        volatile uint32_t *win_dt, const uint64_t *c, uint32_t now_s) {
    if (!*win_t && !*win_n) {
        for (unsigned i = 0; i < TSW_WORDS; ++i) prev[i] = c[i];
        *win_t = now_s ? now_s : 1u;
        return 0;
    }
    if (now_s < *win_t || now_s - *win_t < THOR_SECOND_LOAD_S) return 0;
    for (unsigned i = 0; i < TSW_WORDS; ++i) {
        const uint64_t d = i == TSW_MISS ? c[i] : c[i] >= prev[i] ? c[i] - prev[i] : 0u;
        win[i] = d > 0xffffffffull ? 0xffffffffu : (uint32_t)d;
        prev[i] = c[i];
    }
    *win_dt = now_s - *win_t; *win_t = now_s; *win_n = *win_n + 1u;
    return 1;
}
// T52: one raw row (NLS_EV_RAW words) into the record, the first THOR_SECOND_R_ENTRIES only.
static inline void thor_second_raw(volatile uint32_t *q, volatile uint32_t *raw, const uint32_t *w) {
    if (!q || !raw || !w) return;
    const uint32_t n = q[TSQ_RAWN];
    if (n >= THOR_SECOND_R_ENTRIES) return;
    for (unsigned i = 0; i < THOR_SECOND_R_WORDS; ++i) raw[n * THOR_SECOND_R_WORDS + i] = w[i];
    q[TSQ_RAWN] = n + 1u;
}

// One event into the record (any thread; a row may mix two events' counts, which is fine for counters).
static inline void thor_second_apply(volatile uint32_t *k, unsigned event, uint64_t a, uint64_t b) {
    switch (event) {
    case THOR_SECOND_EV_START_HW: k[TS_HW] = (uint32_t)(a != 0); k[TS_HW_ARG] = (uint32_t)b; break;
    case THOR_SECOND_EV_REGISTER: k[TS_REG] = k[TS_REG] + 1u; k[TS_EXT] = (uint32_t)(a != 0); break;
    case THOR_SECOND_EV_VALIDATE:
        if (a) k[TS_VAL_OK] = k[TS_VAL_OK] + 1u; else k[TS_VAL_REF] = k[TS_VAL_REF] + 1u;
        k[TS_VAL_REASON] = (uint32_t)b; break;
    case THOR_SECOND_EV_COPY: k[TS_COPIES] = k[TS_COPIES] + 1u; k[TS_LAST_BYTES] = (uint32_t)a; k[TS_LAST_KIND] = (uint32_t)b; break;
    case THOR_SECOND_EV_FAIL: k[TS_FAIL_N] = k[TS_FAIL_N] + 1u; k[TS_FAIL_STEP] = (uint32_t)a; break;
    case THOR_SECOND_EV_RETIRE: if (a) k[TS_RET_OK] = k[TS_RET_OK] + 1u; else k[TS_RET_NO] = k[TS_RET_NO] + 1u; break;
    case THOR_SECOND_EV_HASH:   // a: FNV-1a | non-black pixels << 32 (T51)
        if (!k[TS_HASH_N]) k[TS_HASH_FIRST] = (uint32_t)a;
        else if (k[TS_HASH] != (uint32_t)a) k[TS_HASH_CHANGES] = k[TS_HASH_CHANGES] + 1u;
        k[TS_HASH_N] = k[TS_HASH_N] + 1u; k[TS_HASH] = (uint32_t)a; k[TS_HASH_AT] = (uint32_t)b;
        k[TS_HASH_LIT] = (uint32_t)(a >> 32);
        if (!(a >> 32)) k[TS_HASH_BLACK] = k[TS_HASH_BLACK] + 1u;
        break;
    case THOR_SECOND_EV_CLIENT:
        k[TS_CLIENT_N] = k[TS_CLIENT_N] + 1u; k[TS_CLIENT_STATUS] = (uint32_t)a; k[TS_CLIENT_TYPE] = (uint32_t)b; break;
    case THOR_SECOND_EV_PM:
        k[TS_PM_N] = k[TS_PM_N] + 1u; k[TS_PM_STAGE] = (uint32_t)(a >> 32); k[TS_PM_STATUS] = (uint32_t)a; k[TS_PM_ORD] = (uint32_t)b; break;
    case THOR_SECOND_EV_KICK: k[TS_KICK_REF] = k[TS_KICK_REF] + 1u; break;
    case THOR_SECOND_EV_CANCEL: k[TS_CANCEL] = k[TS_CANCEL] + 1u; break;
    default: break;
    }
}

// T50: one checked surface into the record. Refused: count it, keep it when it is one of the first THOR_SECOND_V_FIRST or a multiple of
// THOR_SECOND_V_EVERY (entry THOR_SECOND_V_PERIODIC, latest). Accepted: count it, keep the first and every THOR_SECOND_V_EVERY-th.
// Word 0 of the kept entry is the count at that swap. Called on the display's work loop (validateSwap); reads w only.
// v: the record's entries, flat (entry e at v + e * THOR_SECOND_V_WORDS).
static inline void thor_second_surface(volatile uint32_t *k, volatile uint32_t *v, const uint32_t *w, int accepted) {
    if (!v || !w) return;
    uint32_t n;
    int slot = -1;
    if (accepted) {
        n = k[TS_A_N] + 1u; k[TS_A_N] = n;
        if (n == 1u || n % THOR_SECOND_V_EVERY == 0u) slot = (int)THOR_SECOND_V_ACCEPT;
    } else {
        n = k[TS_V_N] + 1u; k[TS_V_N] = n;
        if (n <= THOR_SECOND_V_FIRST) slot = (int)(n - 1u);
        else if (n % THOR_SECOND_V_EVERY == 0u) slot = (int)THOR_SECOND_V_PERIODIC;
    }
    if (slot < 0) return;
    volatile uint32_t *e = v + (unsigned)slot * THOR_SECOND_V_WORDS;
    for (unsigned i = 1; i < THOR_SECOND_V_WORDS; ++i) e[i] = w[i];
    e[THOR_SECOND_V_N] = n;
}

#define THOR_SECOND_S_FMT "[thor second] S st=%d why=%x t=%ums buf=%u nub=%u dt=%u probe=%u attach=%u start=%u hw=%u/%x reg=%u external=%u"
// validated/refused (last reason), copies, last bytes, kind (0 BGRA, 1 blank, 2 half), fails/step, retired ok/not, kick refusals, cancels,
// PM events stage/status/ordinal.
// kind: 0 BGRA, 1 blank, 2 half, 3 RGBA, 4 l10r, 5 w30r (T50), 6 b3a8 plane 0 (T51); r: 41-44 the surface sub-check (T50).
#define THOR_SECOND_W_FMT "[swap2 stats] val %u ref %u r%u copies %u last %u k%u fail %u/%u ret %u/%u kref %u canc %u pm %u %x/%x/%u"
// T51: lit = non-black pixels of the last hashed copy, black = hashed copies that were all black. Desktop activity: changes > 0,
// black = 0, lit > 0.
#define THOR_SECOND_H_FMT "[thor second] H n=%u fnv=%08x at=%u first=%08x changes=%u lit=%u black=%u"
// T50: a kept surface check. V refused (first 8, then every 1000th), A accepted (first, then every 1000th): count, reason (41 w/h,
// 42 fmt, 43 mem, 44 bounds, 0 accepted), first failing sub-check and the mask of all failing ones (1 w/h, 2 fmt, 4 mem, 8 bounds),
// surface width, height, pixel format (fourcc hex), planes, bytes per row, allocation and memory descriptor length (hex), display size.
// T51: p0 / p1 = plane offset (hex) / bytes per row, from IOSurface's plane accessors (0/0 for a surface without planes).
#define THOR_SECOND_VROW_FMT "[thor second] %c n=%u r=%u sub=%s m=%x sw=%u sh=%u fmt=%08x pl=%u st=%u al=%x ml=%x dw=%u dh=%u p0=%x/%u p1=%x/%u"
#define THOR_SECOND_C_FMT "[thor second] C n=%u st=%x type=%u pid=%d name=%.19s"
// T52: F = frame statistics of copy n (copies 1-16, then every 8th, the newest 8 of those), L = the last copy before the deadline (taken
// at the deadline by ThorSecond.cpp's thread from the buffer; try = passes until no copy landed during the pass, 0x80 | tries when one
// always did): uptime ms,
// FNV-1a over the visible bytes (as the H row's), non-black pixels, R / G / B min/max/mean over every 16th pixel, the BGRA words at the
// centre and the corners inset 32 px (A << 24 | R << 16 | G << 8 | B), us = the statistics' own time on the display's work loop (F)
// or the deadline thread (L). R = raw source words: copy, row, plane-0 offset (hex) and bytes
// per row, 16 words of that row as the surface holds them (rows 0 and 540 of copies 1 and 2).
#define THOR_SECOND_F_FMT "[thor second] %c n=%u t=%u fnv=%08x lit=%u r=%u/%u/%u g=%u/%u/%u b=%u/%u/%u c=%08x tl=%08x tr=%08x bl=%08x br=%08x us=%u"
#define THOR_SECOND_F_TRY " try=%x"
#define THOR_SECOND_R_FMT "[thor second] R n=%u row=%u off=%x st=%u"
#define THOR_SECOND_R_VAL " %08x"
// T54: Q = a request that is not the T53 full-frame shape (the first 16): verdict v (0 / 5 taken, 30 + sub refused), plan k (0 refused,
// 1 copy, 2 scaled), rect0 / rect1 x,y,w,h, the option words +1156 / +1160 / +1164 (hex), dims, dirty valid, dirty copy, scaled, dirty
// region x,y,w,h (every field but o capped at 99999). QN = how many such requests there were in all.
#define THOR_SECOND_Q_FMT "[thor second] Q n=%u v=%u k=%u r0=%u,%u,%u,%u r1=%u,%u,%u,%u o=%x/%x/%x dims=%ux%u dv=%u dc=%u sc=%u d=%u,%u,%u,%u"
#define THOR_SECOND_QN_FMT "[thor second] QN n=%u kept=%u"
// T56 pacing row, with each load window (w = the load window's number): swaps offered in the window and their arrival intervals (ms:
// p50 / p90 bucket edges, max), retirements (avg / max us from arrival), deferred kicks (n, avg / max us), kicks run synchronously.
#define THOR_SECOND_PACE_FMT "[thor pace] P w=%u n=%u p50=%u p90=%u max=%u ret=%u/%u/%u dfr=%u/%u/%u sync=%u"
// T63 rows, with each load window (us everywhere). F: copies of a surface; out = its own fence was still outstanding at the first look;
// left = the copy started with it outstanding (an unfinished frame may have been copied); any = any fence outstanding then; wait avg / max;
// tmo = time was up; unk = the GPU gave no answer; late = fence taken after the arrival; on / lim = legacy-second-fence and its limit.
// G: overlaps avoided and seen; copies that waited for a blit n / avg / max; blits that waited for a copy; excl = legacy-second-excl.
// C: copy time by the core it started on, n / avg / max (cores 0-2 A510, 3-6 A715 / A710, 7 X3), mv = ended on another core.
// R: the latest request: verdict, plan, source and destination rectangle, dirty. J: GPU jobs finished in the window, of every process.
#define THOR_SECOND_SYF_FMT "[thor pace] F w=%u n=%u out=%u left=%u any=%u wait=%u/%u tmo=%u unk=%u late=%u on=%u lim=%u"
#define THOR_SECOND_SYG_FMT "[thor pace] G w=%u avoid=%u seen=%u copy=%u/%u/%u blit=%u/%u/%u excl=%u"
#define THOR_SECOND_SYC_FMT "[thor pace] C w=%u mv=%u"
#define THOR_SECOND_SYC_VAL " c%u=%u/%u/%u"
#define THOR_SECOND_SYR_FMT "[thor pace] R w=%u n=%u v=%u k=%u src=%u,%u,%u,%u dst=%u,%u,%u,%u dv=%u dc=%u d=%u,%u,%u,%u"
#define THOR_SECOND_SYJ_FMT "[thor pace] J w=%u jobs=%u st=%u gt8=%u gt16=%u gt33=%u gt100=%u"
// T54: the last closed load window (w = its index; printed every slot, so a window repeats until the next closes). S: end uptime,
// length s; second-display swaps offered, accepted, refused request (30-37) / surface (41-44) / other; pixels stored, convert us; copies
// BGRA (k0) / b3a8 (k6) / other; dirty copies; audit misses (total). B: bottom-panel blits, blit us, blitted kilopixels; top-screen
// swaps validated.
#define THOR_SECOND_LOAD_FMT "[thor load] S w=%u t=%us dt=%u off=%u acc=%u ref=%u/%u/%u px=%u cus=%u k0=%u k6=%u ko=%u dirty=%u miss=%u"
#define THOR_SECOND_LOAD_B_FMT "[thor load] B w=%u blit=%u bus=%u bkpx=%u top=%u"
#define THOR_SECOND_OFF_REFUSED_FMT "[thor second] S st=%d why=%x refused (legacy-second=1 needs no thor-bdisp, top stage 10, phase 4, register 1)"
#endif  // THOR_SECOND_H

#if defined(THOR_SECOND_ROWS) && !defined(THOR_SECOND_ROWS_DONE)
#define THOR_SECOND_ROWS_DONE
#ifndef THOR_SECOND_SN
#define THOR_SECOND_SN snprintf
#endif
typedef void (*thor_second_emit_fn)(void *ctx, const char *row, unsigned size);
// Rows only when legacy-second ran (state != 0). name: the last client's process name (NUL-terminated, may be empty).
static inline void thor_second_v_row(char *row, unsigned size, char tag, const volatile uint32_t *e) {
    THOR_SECOND_SN(row, size, THOR_SECOND_VROW_FMT, tag, e[THOR_SECOND_V_N], e[THOR_SECOND_V_REASON], thor_second_sub_name(e[THOR_SECOND_V_MASK]),
                   e[THOR_SECOND_V_MASK], e[THOR_SECOND_V_SW], e[THOR_SECOND_V_SH], e[THOR_SECOND_V_FMT], e[THOR_SECOND_V_PL], e[THOR_SECOND_V_ST],
                   e[THOR_SECOND_V_AL], e[THOR_SECOND_V_ML], e[THOR_SECOND_V_DW], e[THOR_SECOND_V_DH], e[THOR_SECOND_V_OFF0], e[THOR_SECOND_V_ST0],
                   e[THOR_SECOND_V_OFF1], e[THOR_SECOND_V_ST1]);
}
// T52: one F / L row.
static inline int thor_second_f_row(char *row, unsigned size, char tag, const volatile uint32_t *e) {
    const uint32_t r = e[TSF_R], g = e[TSF_G], b = e[TSF_B];
    return THOR_SECOND_SN(row, size, THOR_SECOND_F_FMT, tag, e[TSF_N], e[TSF_T], e[TSF_FNV], e[TSF_LIT], r & 0xffu, (r >> 8) & 0xffu, r >> 16,
                          g & 0xffu, (g >> 8) & 0xffu, g >> 16, b & 0xffu, (b >> 8) & 0xffu, b >> 16, e[TSF_C], e[TSF_TL], e[TSF_TR], e[TSF_BL], e[TSF_BR],
                          e[TSF_US]);
}
// T52: the F rows (first 16 in order, then the ring oldest first), the L row, the R rows. f / raw / q: the record's (null: none).
static inline void thor_second_frame_rows(const volatile uint32_t *f, const volatile uint32_t *raw, const volatile uint32_t *q,
                                          thor_second_emit_fn emit, void *ctx) {
    char row[240];
    if (f) {
        for (unsigned i = 0; i < THOR_SECOND_F_FIRST; ++i) {
            const volatile uint32_t *e = f + i * THOR_SECOND_F_WORDS;
            if (e[TSF_N]) {thor_second_f_row(row, sizeof row, 'F', e); emit(ctx, row, sizeof row);}
        }
        unsigned done = 0;
        uint32_t after = 0;
        while (done < THOR_SECOND_F_RING) {   // ring entries by copy number, oldest first
            const volatile uint32_t *best = 0;
            for (unsigned i = 0; i < THOR_SECOND_F_RING; ++i) {
                const volatile uint32_t *e = f + (THOR_SECOND_F_FIRST + i) * THOR_SECOND_F_WORDS;
                if (e[TSF_N] > after && (!best || e[TSF_N] < best[TSF_N])) best = e;
            }
            if (!best) break;
            after = best[TSF_N];
            thor_second_f_row(row, sizeof row, 'F', best); emit(ctx, row, sizeof row);
            ++done;
        }
        const volatile uint32_t *l = f + THOR_SECOND_F_LAST * THOR_SECOND_F_WORDS;
        if (l[TSF_N] || (q && q[TSQ_LASTN])) {
            int n = thor_second_f_row(row, sizeof row, 'L', l);
            if (q && n > 0 && n < (int)sizeof row) THOR_SECOND_SN(row + n, sizeof row - (unsigned)n, THOR_SECOND_F_TRY, q[TSQ_LASTN]);
            emit(ctx, row, sizeof row);
        }
    }
    if (raw && q) {
        for (uint32_t i = 0; i < q[TSQ_RAWN] && i < THOR_SECOND_R_ENTRIES; ++i) {
            const volatile uint32_t *w = raw + i * THOR_SECOND_R_WORDS;
            int n = THOR_SECOND_SN(row, sizeof row, THOR_SECOND_R_FMT, w[THOR_SECOND_R_N], w[THOR_SECOND_R_ROW], w[THOR_SECOND_R_OFF], w[THOR_SECOND_R_ST]);
            for (unsigned j = 0; j < 16u && n > 0 && n < (int)sizeof row; ++j)
                n += THOR_SECOND_SN(row + n, sizeof row - (unsigned)n, THOR_SECOND_R_VAL, w[THOR_SECOND_R_W0 + j]);
            emit(ctx, row, sizeof row);
        }
    }
}
// T54: a Q-row field: the value, capped at 99999 (a rectangle word is at most 16384 when the request is sane; the row stays under 240).
static inline uint32_t thor_second_q5(uint32_t v) {return v > 99999u ? 99999u : v;}
// T54: the Q rows (rq: the record's, flat; n: requests reported) and the last load window (win: null or win_n 0 = none).
static inline void thor_second_load_rows(const volatile uint32_t *rq, uint32_t n, const volatile uint32_t *win, uint32_t win_n, uint32_t win_t,
                                         uint32_t win_dt, thor_second_emit_fn emit, void *ctx) {
    char row[240];
    if (rq) {
        for (uint32_t i = 0; i < n && i < THOR_SECOND_RQ_KEEP; ++i) {
            const volatile uint32_t *e = rq + i * THOR_SECOND_RQ_WORDS;
            if (!e[TSR_N]) continue;
            uint32_t f[THOR_SECOND_RQ_WORDS];
            for (unsigned j = 0; j < THOR_SECOND_RQ_WORDS; ++j) f[j] = (j >= TSR_OPT && j < TSR_OPT + 3u) ? e[j] : thor_second_q5(e[j]);
            THOR_SECOND_SN(row, sizeof row, THOR_SECOND_Q_FMT, f[TSR_N], f[TSR_VERDICT], f[TSR_KIND], f[TSR_R0], f[TSR_R0 + 1], f[TSR_R0 + 2], f[TSR_R0 + 3],
                           f[TSR_R1], f[TSR_R1 + 1], f[TSR_R1 + 2], f[TSR_R1 + 3], f[TSR_OPT], f[TSR_OPT + 1], f[TSR_OPT + 2], f[TSR_DW], f[TSR_DH],
                           f[TSR_DV], f[TSR_DIRTY], f[TSR_SCALED], f[TSR_D], f[TSR_D + 1], f[TSR_D + 2], f[TSR_D + 3]);
            emit(ctx, row, sizeof row);
        }
        if (n) {THOR_SECOND_SN(row, sizeof row, THOR_SECOND_QN_FMT, n, n < THOR_SECOND_RQ_KEEP ? n : THOR_SECOND_RQ_KEEP); emit(ctx, row, sizeof row);}
    }
    if (win && win_n) {
        // counts capped at 99999999 (a 10 s window never reaches it; px / us / kilopixels keep 32 bits): the row stays under 240
        uint32_t c[TSW_WORDS];
        for (unsigned j = 0; j < TSW_WORDS; ++j) c[j] = (j == TSW_PX || j == TSW_CUS || j == TSW_BUS || j == TSW_BKPX || win[j] < 99999999u) ? win[j] : 99999999u;
        const uint32_t wn = win_n < 9999999u ? win_n : 9999999u;
        THOR_SECOND_SN(row, sizeof row, THOR_SECOND_LOAD_FMT, wn, win_t < 9999999u ? win_t : 9999999u, win_dt < 99999u ? win_dt : 99999u, c[TSW_OFF],
                       c[TSW_ACC], c[TSW_R3], c[TSW_R4], c[TSW_RX], c[TSW_PX], c[TSW_CUS], c[TSW_K0], c[TSW_K6], c[TSW_KO], c[TSW_DIRTY], c[TSW_MISS]);
        emit(ctx, row, sizeof row);
        THOR_SECOND_SN(row, sizeof row, THOR_SECOND_LOAD_B_FMT, wn, c[TSW_BLIT], c[TSW_BUS], c[TSW_BKPX], c[TSW_TOP]);
        emit(ctx, row, sizeof row);
    }
}
// T56: the pacing row of the last closed window (p: the record's pace words; none before the first window closed).
static inline void thor_second_pace_row(const volatile uint32_t *p, uint32_t win_n, thor_second_emit_fn emit, void *ctx) {
    if (!p || !win_n || !p[TSP_W_SEQ]) return;
    char row[240];
    uint32_t f[TSP_WORDS];
    for (unsigned j = 0; j < TSP_WORDS; ++j) f[j] = p[j] < 99999999u ? p[j] : 99999999u;
    THOR_SECOND_SN(row, sizeof row, THOR_SECOND_PACE_FMT, win_n < 9999999u ? win_n : 9999999u, f[TSP_W_N], f[TSP_W_P50], f[TSP_W_P90], f[TSP_W_MAX],
                   f[TSP_W_RET_N], f[TSP_W_RET_AVG], f[TSP_W_RET_MAX], f[TSP_W_DEF_N], f[TSP_W_DEF_AVG], f[TSP_W_DEF_MAX], f[TSP_SYNC]);
    emit(ctx, row, sizeof row);
}
static inline uint32_t thor_second_avg(uint32_t sum, uint32_t n) {const uint32_t v = n ? sum / n : 0u; return v < 9999999u ? v : 9999999u;}
// T63: the rows of the last closed window (s: the record's sy_win).
static inline void thor_second_sync_rows(const volatile uint32_t *s, uint32_t win_n, thor_second_emit_fn emit, void *ctx) {
    if (!s || !win_n) return;
    char row[240];
    const uint32_t w = win_n < 9999999u ? win_n : 9999999u;
    uint32_t f[TSY_WORDS];
    for (unsigned j = 0; j < TSY_WORDS; ++j) f[j] = s[j] < 9999999u ? s[j] : 9999999u;
    THOR_SECOND_SN(row, sizeof row, THOR_SECOND_SYF_FMT, w, f[TSY_N], f[TSY_OUT], f[TSY_LEFT], f[TSY_ALL], thor_second_avg(s[TSY_WSUM], s[TSY_N]), f[TSY_WMAX],
                   f[TSY_TMO], f[TSY_UNK], f[TSY_LATE], (f[TSY_FLAGS] >> 3) & 1u, f[TSY_LIM]);
    emit(ctx, row, sizeof row);
    const uint32_t hold = f[TSY_CHOLD] + f[TSY_BHOLD], seen = f[TSY_CSEEN] + f[TSY_BSEEN];
    THOR_SECOND_SN(row, sizeof row, THOR_SECOND_SYG_FMT, w, hold > seen ? hold - seen : 0u, seen, f[TSY_CHOLD], thor_second_avg(s[TSY_CSUM], s[TSY_CHOLD]),
                   f[TSY_CMAX], f[TSY_BHOLD], thor_second_avg(s[TSY_BSUM], s[TSY_BHOLD]), f[TSY_BMAX], f[TSY_EXCL]);
    emit(ctx, row, sizeof row);
    int n = THOR_SECOND_SN(row, sizeof row, THOR_SECOND_SYC_FMT, w, f[TSY_MOVED]);
    for (unsigned c = 0; c < THOR_SECOND_CORES && n > 0 && n < (int)sizeof row; ++c)
        if (f[TSY_CPUN + c]) n += THOR_SECOND_SN(row + n, sizeof row - (unsigned)n, THOR_SECOND_SYC_VAL, c, f[TSY_CPUN + c], thor_second_avg(s[TSY_CPUS + c], s[TSY_CPUN + c]), f[TSY_CPUM + c]);
    emit(ctx, row, sizeof row);
    if (f[TSY_RQN]) {
        const uint32_t *const q = f + TSY_RQ;
        uint32_t c[THOR_SECOND_RQ_WORDS];
        for (unsigned j = 0; j < THOR_SECOND_RQ_WORDS; ++j) c[j] = q[j] < 99999u ? q[j] : 99999u;
        THOR_SECOND_SN(row, sizeof row, THOR_SECOND_SYR_FMT, w, f[TSY_RQN], c[TSR_VERDICT], c[TSR_KIND], c[TSR_R0], c[TSR_R0 + 1], c[TSR_R0 + 2], c[TSR_R0 + 3],
                       c[TSR_R1], c[TSR_R1 + 1], c[TSR_R1 + 2], c[TSR_R1 + 3], c[TSR_DV], c[TSR_DIRTY], c[TSR_D], c[TSR_D + 1], c[TSR_D + 2], c[TSR_D + 3]);
        emit(ctx, row, sizeof row);
    }
    THOR_SECOND_SN(row, sizeof row, THOR_SECOND_SYJ_FMT, w, f[TSY_J], f[TSY_J + 1], f[TSY_J + 2], f[TSY_J + 3], f[TSY_J + 4], f[TSY_J + 5]);
    emit(ctx, row, sizeof row);
}
// v: the record's kept surface checks, flat as in thor_second_surface (null: no V/A rows, as before T50).
static inline void thor_second_rows(const volatile uint32_t *k, const volatile char *name, const volatile uint32_t *v,
                                    thor_second_emit_fn emit, void *ctx) {
    char row[240];
    const int st = (int)k[TS_STATE];
    if (!st) return;
    if (st < 0 && st > -64) {
        THOR_SECOND_SN(row, sizeof row, THOR_SECOND_OFF_REFUSED_FMT, st, k[TS_WHY]);
        emit(ctx, row, sizeof row);
        return;
    }
    THOR_SECOND_SN(row, sizeof row, THOR_SECOND_S_FMT, st, k[TS_WHY], k[TS_T_MS], k[TS_BUF], k[TS_NUB], k[TS_DT], k[TS_PROBE], k[TS_ATTACH],
                   k[TS_START], k[TS_HW], k[TS_HW_ARG], k[TS_REG], k[TS_EXT]);
    emit(ctx, row, sizeof row);
    THOR_SECOND_SN(row, sizeof row, THOR_SECOND_W_FMT, k[TS_VAL_OK], k[TS_VAL_REF], k[TS_VAL_REASON], k[TS_COPIES], k[TS_LAST_BYTES],
                   k[TS_LAST_KIND], k[TS_FAIL_N], k[TS_FAIL_STEP], k[TS_RET_OK], k[TS_RET_NO], k[TS_KICK_REF], k[TS_CANCEL], k[TS_PM_N],
                   k[TS_PM_STAGE], k[TS_PM_STATUS], k[TS_PM_ORD]);
    emit(ctx, row, sizeof row);
    if (k[TS_HASH_N]) {
        THOR_SECOND_SN(row, sizeof row, THOR_SECOND_H_FMT, k[TS_HASH_N], k[TS_HASH], k[TS_HASH_AT], k[TS_HASH_FIRST], k[TS_HASH_CHANGES],
                       k[TS_HASH_LIT], k[TS_HASH_BLACK]);
        emit(ctx, row, sizeof row);
    }
    if (k[TS_CLIENT_N]) {
        char safe[20];
        unsigned i = 0;
        for (; i < sizeof safe - 1 && name && name[i]; ++i) safe[i] = (name[i] >= 0x20 && name[i] < 0x7f) ? name[i] : '?';
        safe[i] = 0;
        THOR_SECOND_SN(row, sizeof row, THOR_SECOND_C_FMT, k[TS_CLIENT_N], k[TS_CLIENT_STATUS], k[TS_CLIENT_TYPE], (int)k[TS_CLIENT_PID], safe);
        emit(ctx, row, sizeof row);
    }
    if (v) {
        const uint32_t refused = k[TS_V_N];
        for (uint32_t i = 0; i < THOR_SECOND_V_FIRST && i < refused; ++i) {thor_second_v_row(row, sizeof row, 'V', v + i * THOR_SECOND_V_WORDS); emit(ctx, row, sizeof row);}
        const volatile uint32_t *periodic = v + THOR_SECOND_V_PERIODIC * THOR_SECOND_V_WORDS, *ok = v + THOR_SECOND_V_ACCEPT * THOR_SECOND_V_WORDS;
        if (refused >= THOR_SECOND_V_EVERY && periodic[THOR_SECOND_V_N]) {thor_second_v_row(row, sizeof row, 'V', periodic); emit(ctx, row, sizeof row);}
        if (k[TS_A_N] && ok[THOR_SECOND_V_N]) {thor_second_v_row(row, sizeof row, 'A', ok); emit(ctx, row, sizeof row);}
    }
}
#endif
