// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor top display: sysctls for the wait of its CPU copy for the GPU, the frame timeline and the cache flush before the copy (GopFramebuffer
// NativeLegacyTop.h). Words and events: ThorTop.h, ThorTopTime.h.
//   kern.thor_top_fence_ms (read: all, write: root): the longest wait in ms, 1..250; 0 = off. THOR_TOP_LIM_BOOT at every boot.
//   kern.thor_top (read only): one line of counters since boot, THOR_TOP_FMT.
//   kern.thor_top_flush (read: all, write: root): 0 the whole allocation (every boot), 1 the rows the copy reads, 2 those split over the workers.
//   kern.thor_top_time (read only): where the time between two swaps goes, THOR_TT_FMT.
//   kern.thor_top_gpu (read: all, write: root): 1 offers whole 8-bit frames to the GPU client, which turns them into the scanout; 0 at every boot. Works
//     only when booted with fb-gpu=1: without the hand-off service 1 is refused (ENXIO). Turns itself off after THOR_TG_STRIKES bad endings in a row.
//   kern.thor_top_gpu_stat (read only): its counters since boot, THOR_TG_FMT.
//   kern.thor_top_pace (read only): intervals in 1 ms buckets and where frames lie on the refresh grid, ThorTopPace.h.
//   kern.thor_top_grid (read: all, write: root): 1 reports the retire times on a steady grid of the refresh period; 0 (every boot) as they are.
//   kern.thor_top_reset (read: all, write: root): 1 starts the numbers of kern.thor_top_time and kern.thor_top_pace again; reads as the count of resets.
// thor_top_probe runs once from LegacyDisplayProbe.cpp when the top display has reached stage 10, before launchd starts WindowServer. It makes
// the record only while the image is turned (sheng-fb-rotate 1 or 3), as the driver waits only then. Memory only (gate5: thor-top-check.py).
#ifndef THOR_TOP_HOST   // ThorTopTests.cpp brings its own
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#endif
#include "ThorTop.h"
#include "ThorTopTime.h"
#include "ThorTopGpu.h"
#include "ThorTopPace.h"

extern "C" {
void thor_top_probe(uint32_t top_stage);
void native_legacy_top_observed(unsigned event, uint64_t a, uint64_t b);
uint32_t native_gop_gpu_turn_state(void);   // GopFramebuffer NativeGOPPresenter.cpp: 0 no service .. 3 ready, one lock of its own
}

namespace {
// Strings in __DATA_CONST, as ThorSecond.cpp TS_STR (the kernel's __cstring has little room before the next retained segment).
#ifndef TS_STR
#define TS_STR(lit) ({static const char s_[] __attribute__((section("__DATA_CONST,__const"))) = lit; s_;})
#endif
struct State {
    thor_top_rec rec;
    thor_tt_rec time;
    thor_tg_rec gpu;
    thor_tp_rec pace;
    sysctl_oid oid[9];
};
State *gState;   // on the heap, never freed; the only static of this file

int fenceSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int ms = static_cast<int>(__atomic_load_n(&state->rec.w[TTP_LIM], __ATOMIC_RELAXED) / 1000u);
    const int error = sysctl_handle_int(oidp, &ms, 0, req);
    if (error || !req->newptr) return error;
    return thor_top_lim_set(&state->rec, ms) ? 0 : EINVAL;
}
int countSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    uint32_t w[TTP_WORDS];
    for (unsigned i = 0; i < TTP_WORDS; ++i) w[i] = __atomic_load_n(&state->rec.w[i], __ATOMIC_RELAXED);
    const unsigned long long sum = __atomic_load_n(&state->rec.sum, __ATOMIC_RELAXED);
    char row[THOR_TOP_CAP];
#define TOP_ARGS static_cast<uint32_t>(ns / 1000000u), w[TTP_LIM] / 1000u, w[TTP_SWAPS], w[TTP_COPIES], w[TTP_READY], w[TTP_WAITS], w[TTP_PASS], w[TTP_TMO], \
                 w[TTP_UNK], w[TTP_CUT], w[TTP_DROP], w[TTP_LATE], sum, w[TTP_WMAX], w[TTP_LMAX]
    (void)sizeof(snprintf(row, sizeof row, THOR_TOP_FMT, TOP_ARGS));   // -Wformat on the literal, no code
    const int n = snprintf(row, sizeof row, TS_STR(THOR_TOP_FMT), TOP_ARGS);
    return n > 0 && n < static_cast<int>(sizeof row) ? SYSCTL_OUT(req, row, static_cast<size_t>(n) + 1u) : EIO;
}
int flushSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int mode = static_cast<int>(thor_tt_get(&state->time.mode));
    const int error = sysctl_handle_int(oidp, &mode, 0, req);
    if (error || !req->newptr) return error;
    return thor_tt_mode_set(&state->time, mode) ? 0 : EINVAL;
}
int resetSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int value = static_cast<int>(thor_tt_get(&state->time.reset));
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (value != 1) return EINVAL;
    __atomic_fetch_add(&state->time.reset, 1u, __ATOMIC_RELEASE);
    return 0;
}
int timeSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    thor_tt_view o;
    unsigned tries = 0;
    while (!thor_tt_read(&state->time, &o)) if (++tries == 1000u) return EAGAIN;
    char row[THOR_TT_CAP];
#define TT3(i) o.v[i][0], o.v[i][1], o.v[i][2]
#define TT_ARGS o.c[0], o.c[1], o.c[2], o.c[3], o.c[4], TT3(12), TT3(0), TT3(1), TT3(2), TT3(3), TT3(4), TT3(5), TT3(6), TT3(7), TT3(8), TT3(9), TT3(10), TT3(11), \
                o.mode, o.fn[0], o.fu[0], o.fn[1], o.fu[1], o.fn[2], o.fu[2], o.why[0], o.why[1], o.part[0], o.part[1], o.part[2]
    (void)sizeof(snprintf(row, sizeof row, THOR_TT_FMT, TT_ARGS));   // -Wformat on the literal, no code
    const int n = snprintf(row, sizeof row, TS_STR(THOR_TT_FMT), TT_ARGS);
    return n > 0 && n < static_cast<int>(sizeof row) ? SYSCTL_OUT(req, row, static_cast<size_t>(n) + 1u) : EIO;
}
int gpuSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int on = static_cast<int>(thor_tg_get(&state->gpu.on));
    const int error = sysctl_handle_int(oidp, &on, 0, req);
    if (error || !req->newptr) return error;
    if (on == 1 && !native_gop_gpu_turn_state()) return ENXIO;
    return thor_tg_set(&state->gpu, on) ? 0 : EINVAL;
}
int gpuStatSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    const thor_tg_rec *g = &state->gpu;
    uint32_t c[THOR_TG_KINDS];
    for (unsigned i = 0; i < THOR_TG_KINDS; ++i) c[i] = thor_tg_get(&g->c[i]);
    const uint32_t done = c[THOR_TG_DONE];
    char row[THOR_TG_CAP];
#define TG_ARGS thor_tg_get(&g->on), native_gop_gpu_turn_state(), c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10], c[11], c[12], c[13], c[14], c[15], \
                thor_tg_get(&g->off), thor_tg_get(&g->strikes), thor_tt_mean(thor_tg_get(&g->sum_us), done), thor_tg_get(&g->max_us), \
                thor_tt_mean(thor_tg_get(&g->copy_sum_us), done), thor_tg_get(&g->copy_max_us)
    (void)sizeof(snprintf(row, sizeof row, THOR_TG_FMT, TG_ARGS));   // -Wformat on the literal, no code
    const int n = snprintf(row, sizeof row, TS_STR(THOR_TG_FMT), TG_ARGS);
    return n > 0 && n < static_cast<int>(sizeof row) ? SYSCTL_OUT(req, row, static_cast<size_t>(n) + 1u) : EIO;
}
int gridSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int on = static_cast<int>(thor_tt_get(&state->pace.grid));
    const int error = sysctl_handle_int(oidp, &on, 0, req);
    if (error || !req->newptr) return error;
    return thor_tp_grid_set(&state->pace, on) ? 0 : EINVAL;
}
// One list of counts behind the row; false: no room.
bool paceList(char *row, size_t *at, const char *name, const uint32_t *v, unsigned count) {
    for (unsigned i = 0; i < count; ++i) {
        const int n = i ? snprintf(row + *at, THOR_TP_CAP - *at, TS_STR(",%u"), v[i]) : snprintf(row + *at, THOR_TP_CAP - *at, TS_STR(" %s=%u"), name, v[i]);
        if (n <= 0 || static_cast<size_t>(n) >= THOR_TP_CAP - *at) return false;
        *at += static_cast<size_t>(n);
    }
    return true;
}
int paceSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    thor_tp_view o;
    unsigned tries = 0;
    while (!thor_tp_read(&state->pace, &state->time.reset, &o)) if (++tries == 1000u) return EAGAIN;
    char row[THOR_TP_CAP];
#define TP_ARGS o.c[0], o.per[0], o.per[1], o.per[2], o.per[3], o.per[4], o.grid, o.period_us, o.c[1], o.c[2], o.c[3], o.c[4], o.c[5], o.c[6], o.c[7], o.sent, o.timed, o.c[8]
    (void)sizeof(snprintf(row, sizeof row, THOR_TP_FMT, TP_ARGS));   // -Wformat on the literal, no code
    const int n = snprintf(row, sizeof row, TS_STR(THOR_TP_FMT), TP_ARGS);
    if (n <= 0 || n >= static_cast<int>(sizeof row)) return EIO;
    size_t at = static_cast<size_t>(n);
    if (!paceList(row, &at, TS_STR("iv"), o.iv, THOR_TP_MS + 1u) || !paceList(row, &at, TS_STR("next"), o.next, THOR_TP_MS + 1u) ||
        !paceList(row, &at, TS_STR("rel arrive"), o.rel[TPS_ARRIVE], THOR_TP_PARTS) || !paceList(row, &at, TS_STR("fence"), o.rel[TPS_FENCE], THOR_TP_PARTS) ||
        !paceList(row, &at, TS_STR("retire"), o.rel[TPS_RETIRE], THOR_TP_PARTS) || !paceList(row, &at, TS_STR("fix arrive"), o.fix[TPS_ARRIVE], THOR_TP_PARTS) ||
        !paceList(row, &at, TS_STR("fence"), o.fix[TPS_FENCE], THOR_TP_PARTS) || !paceList(row, &at, TS_STR("retire"), o.fix[TPS_RETIRE], THOR_TP_PARTS) ||
        !paceList(row, &at, TS_STR("wake first"), o.wake[0], THOR_TP_WAKE) || !paceList(row, &at, TS_STR("later"), o.wake[1], THOR_TP_WAKE)) return EIO;
    return SYSCTL_OUT(req, row, at + 1u);
}
}  // namespace

extern "C" void native_legacy_top_observed(unsigned event, uint64_t a, uint64_t b) {
    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {
        thor_top_event(&state->rec, event, a, b); thor_tt_event(&state->time, event, a, b); thor_tg_event(&state->gpu, event, a, b);
        thor_tp_event(&state->pace, &state->time.reset, event, a, b);
    }
}

extern "C" void thor_top_probe(uint32_t top_stage) {
    uint32_t turn = 0;
    PE_parse_boot_argn("sheng-fb-rotate", &turn, sizeof turn);
    if (top_stage != 10u || (turn != 1u && turn != 3u) || __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) return;
    State *state = static_cast<State *>(IOMallocZero(sizeof(State)));
    if (!state) return;
    (void)thor_top_lim_set(&state->rec, THOR_TOP_LIM_BOOT);
    sysctl_oid *o = state->oid;
    // CTLFLAG_OID2 with oid_descr and oid_version: arm64 panics without them (ShengBattery.cpp).
    o[0].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[0].oid_name = TS_STR("thor_top_fence_ms"); o[0].oid_handler = fenceSysctl; o[0].oid_fmt = TS_STR("I");
    o[0].oid_descr = TS_STR("AYN Thor top display: longest wait for the GPU before a copy, 1..250 ms, 0 off");
    o[1].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[1].oid_name = TS_STR("thor_top"); o[1].oid_handler = countSysctl; o[1].oid_fmt = TS_STR("A");
    o[1].oid_descr = TS_STR("AYN Thor top display: copy and fence wait counters since boot (read only)");
    o[2].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[2].oid_name = TS_STR("thor_top_flush"); o[2].oid_handler = flushSysctl; o[2].oid_fmt = TS_STR("I");
    o[2].oid_descr = TS_STR("AYN Thor top display: cache flush before a copy, 0 whole allocation, 1 rows read, 2 rows split over the workers");
    o[3].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[3].oid_name = TS_STR("thor_top_time"); o[3].oid_handler = timeSysctl; o[3].oid_fmt = TS_STR("A");
    o[3].oid_descr = TS_STR("AYN Thor top display: where the time between two swaps goes, us (read only)");
    o[4].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[4].oid_name = TS_STR("thor_top_reset"); o[4].oid_handler = resetSysctl; o[4].oid_fmt = TS_STR("I");
    o[4].oid_descr = TS_STR("AYN Thor top display: write 1 to start kern.thor_top_time and thor_top_pace again; reads the count of resets");
    o[5].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[5].oid_name = TS_STR("thor_top_gpu"); o[5].oid_handler = gpuSysctl; o[5].oid_fmt = TS_STR("I");
    o[5].oid_descr = TS_STR("AYN Thor top display: 1 the GPU turns whole 8-bit frames, 0 the CPU; needs fb-gpu=1 at boot, else ENXIO");
    o[6].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[6].oid_name = TS_STR("thor_top_gpu_stat"); o[6].oid_handler = gpuStatSysctl; o[6].oid_fmt = TS_STR("A");
    o[6].oid_descr = TS_STR("AYN Thor top display: GPU turn counters since boot; svc=0: booted without fb-gpu=1 (read only)");
    o[7].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[7].oid_name = TS_STR("thor_top_pace"); o[7].oid_handler = paceSysctl; o[7].oid_fmt = TS_STR("A");
    o[7].oid_descr = TS_STR("AYN Thor top display: swap intervals in 1 ms buckets and their phase on the refresh grid (read only)");
    o[8].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[8].oid_name = TS_STR("thor_top_grid"); o[8].oid_handler = gridSysctl; o[8].oid_fmt = TS_STR("I");
    o[8].oid_descr = TS_STR("AYN Thor top display: 1 reports swap times on a steady refresh grid, 0 the instant each swap retired");
    __atomic_store_n(&gState, state, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 9u; ++i) {
        o[i].oid_parent = &sysctl__kern_children; o[i].oid_number = OID_AUTO; o[i].oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&o[i]);
    }
}
