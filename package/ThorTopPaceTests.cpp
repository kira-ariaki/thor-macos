// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of kern.thor_top_pace and kern.thor_top_grid. Built and run by tools/thor-top-pace-test.py, which cuts the driver's own refresh tick,
// retirement and pacing methods out of NativeLegacyDisplay.cpp (pace-methods.inc). The sysctls are ThorTop.cpp itself.
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>
static std::atomic<long> checks, failures;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL line %d: %s\n", __LINE__, #c); ++failures;}} while (0)
#ifndef MACH_HZ
#define MACH_HZ 24000000
#endif
// M and all times below are counter ticks (cntpct_el0 = M + AHEAD). Mach time runs at MACH_HZ, as with timebase-hz=.
static const uint64_t HZ = 19200000, P = HZ / 120, MS = HZ / 1000, AHEAD = 777000, CONT = 5000000, PM = MACH_HZ / 120;
static uint64_t M = 1000000;
static uint64_t mach(uint64_t t) {return t * (MACH_HZ / 4800000) / (HZ / 4800000);}
static uint64_t counter(uint64_t m) {return (m * HZ + MACH_HZ / 2) / MACH_HZ;}
static uint64_t mach_absolute_time() {return mach(M);}
static uint64_t mach_continuous_time() {return mach(M) + CONT;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t / MACH_HZ * 1000000000u + t % MACH_HZ * 1000000000u / MACH_HZ;}
static int PE_parse_boot_argn(const char *n, void *v, int) {if (strcmp(n, "sheng-fb-rotate")) return 0; const unsigned t = 3; memcpy(v, &t, 4); return 1;}
static void *IOMallocZero(size_t n) {return calloc(1, n);}
struct sysctl_req {const void *newptr; size_t newlen; std::string out;};
struct sysctl_oid {void *oid_parent; int oid_number, oid_kind, oid_arg2; const char *oid_name; int (*oid_handler)(sysctl_oid *, void *, int, sysctl_req *);
    const char *oid_fmt, *oid_descr; int oid_version;};
static int sysctl__kern_children; static std::vector<sysctl_oid *> oids;
enum {CTLTYPE_INT = 2, CTLTYPE_STRING = 3, CTLFLAG_RD = 0x80000000, CTLFLAG_WR = 0x40000000, CTLFLAG_RW = 0xc0000000, CTLFLAG_LOCKED = 0x800000, CTLFLAG_OID2 = 0x400000};
#define OID_AUTO (-1)
#define SYSCTL_OID_VERSION 1
static int SYSCTL_OUT(sysctl_req *r, const void *p, size_t n) {r->out.assign(static_cast<const char *>(p), n); return 0;}
static int sysctl_handle_int(sysctl_oid *, int *v, int, sysctl_req *r) {SYSCTL_OUT(r, v, sizeof *v); if (r->newptr) memcpy(v, r->newptr, sizeof *v); return 0;}
static void sysctl_register_oid(sysctl_oid *o) {oids.push_back(o);}
#define TS_STR(lit) lit
#define THOR_TOP_HOST
#include "ThorTop.cpp"
extern "C" uint32_t native_gop_gpu_turn_state(void) {return 0;}
#include "NativeLegacyRequest.h"
#include "NativeLegacyTop.h"
#include "NativeTimedPresent.h"
static int put(unsigned i, int v, size_t len = 4) {sysctl_req r{&v, len, {}}; return oids[i]->oid_handler(oids[i], nullptr, 0, &r);}
static int get(unsigned i) {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[i]->oid_handler(oids[i], nullptr, 0, &r)); int v; memcpy(&v, r.out.data(), 4); return v;}
static std::string row() {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[7]->oid_handler(oids[7], nullptr, 0, &r)); return r.out.c_str();}
static thor_tp_view view() {thor_tp_view o; CHECK(thor_tp_read(&gState->pace, &gState->time.reset, &o)); return o;}
template<size_t N> static uint32_t sum(const uint32_t (&v)[N]) {uint32_t s = 0; for (auto x : v) s += x; return s;}

// ---- the driver around the cut methods
typedef int OriginalLegacySwapRequest;
static volatile uint64_t native_legacy_c2_stats[8];
static uint64_t rotTicks() {return M + AHEAD;}
static uint64_t rotHz() {return HZ;}
static void topObserved(unsigned event, uint64_t a, uint64_t b) {native_legacy_top_observed(event, a, b);}
static unsigned notified, observed[8];
static void native_legacy_vsync_notify(void *, uint64_t now, uint64_t, uint64_t interval) {CHECK(now == mach(M) && interval == PM); ++notified;}
static void native_legacy_vsync_observed(unsigned event, unsigned) {++observed[event];}
static void native_legacy_ft_mark(int) {}
static void native_legacy_retirement_observed(void *) {}
struct Timer {uint64_t at = 0; void wakeAtTime(uint64_t t) {at = t;}};
struct IOMobileFramebufferLegacy {uint64_t doneTime = 0, doneAbs = 0; unsigned completed = 0; uint64_t pendingSwapTime = 0, pendingSwapAbsTime = 0;
    void completeCurrentSwap() {doneTime = pendingSwapTime; doneAbs = pendingSwapAbsTime; ++completed;}};
struct Display : IOMobileFramebufferLegacy {
    Timer timer, *vsyncTimer = &timer; void *topSync = this; bool vsyncArmed = false, wanted = true, gopVsyncPll = false, timedKickDeferred = false;
    uint64_t vsyncInterval = PM, vsyncNext = 0, vsyncPllAnchor = 0, vsyncPllMaxSlew = 0; unsigned vsyncHz = 120;
    bool vsyncWanted() const {return wanted;}
    void kickSwapQueue() {}
    bool retirementEnabled(bool force) const {return force;}
    bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *r) {return r != nullptr;}
    void scanReturnRetired(const OriginalLegacySwapRequest *) {}
    void removeValidated(const OriginalLegacySwapRequest *) {}
    void stat(int) {}
    void note(int, int, const OriginalLegacySwapRequest *) {}
#include "pace-methods.inc"
};
static Display *D; static const OriginalLegacySwapRequest request = 1;
static void retire(uint64_t at) {M = at; CHECK(D->retireSwap(&request, true, mach(at)));}
static void tick(uint64_t at, uint64_t due) {M = at; D->vsyncNext = mach(due); D->vsyncTick();}
// A frame as the timeline reports it.
static void frame(uint64_t arrive, uint64_t fence, uint64_t retired, uint64_t next) {
    uint64_t t[NLT_T_WORDS]; for (unsigned i = 0; i < NLT_T_WORDS; ++i) t[i] = AHEAD + (i < NLT_T_READY ? arrive : i < NLT_T_RETIRE ? fence : i < NLT_T_NEXT ? retired : next);
    topObserved(NLT_EV_TIME, uint64_t(uintptr_t(t)), HZ);
}
static void again() {CHECK(!put(4, 1));}
static void fresh() {memset(static_cast<void *>(&gState->pace), 0, sizeof gState->pace); gState->pace.reset_done = gState->time.reset; D->topGrid = 0;}

static void names() {
    CHECK(oids.size() == 9u && !strcmp(oids[7]->oid_name, "thor_top_pace") && !strcmp(oids[8]->oid_name, "thor_top_grid") && put(7, 1) == EPERM && get(8) == 0);
    CHECK(THOR_TOP_EV_TICK == NLT_EV_TICK && THOR_TOP_EV_REPORT == NLT_EV_REPORT && THOR_TOP_EV_GRID == NLT_EV_GRID && NLT_K_WORDS == 3 && NLT_R_WORDS == 4 && NLT_T_READY == 3);
    for (int v : {1, 0}) CHECK(!put(8, v) && get(8) == v);
    for (int v : {-1, 2, 100}) CHECK(put(8, v) == EINVAL && get(8) == 0);
    CHECK(put(8, 1, 8) == EINVAL && get(8) == 0);
}
static void buckets() {
    fresh(); retire(M); again();
    const uint64_t a = M + 10 * P;
    frame(a, a, a, a); frame(a, a, a, a + MS - 1); frame(a, a, a, a + MS); frame(a, a, a, a + 40 * MS - 1); frame(a, a, a, a + 40 * MS); frame(a, a, a, a + 50 * MS - 1); frame(a, a, a, a + 50 * MS);
    thor_tp_view o = view();
    CHECK(o.c[TPC_N] == 6u && o.iv[0] == 2u && o.iv[1] == 1u && o.iv[39] == 1u && o.iv[40] == 2u && sum(o.iv) == 6u && !memcmp(o.iv, o.next, sizeof o.iv));
    frame(a, a, a + 5 * MS, a + 3 * MS); o = view(); CHECK(o.iv[3] == 1u && o.next[0] == 3u);            // the next swap came before this one retired
    frame(a, a, a + 5 * MS, a + 9 * MS); o = view(); CHECK(o.iv[9] == 1u && o.next[4] == 1u && o.c[TPC_N] == 8u);
    {uint64_t z[NLT_T_WORDS]; for (auto &v : z) v = a; topObserved(NLT_EV_TIME, uint64_t(uintptr_t(z)), 0);}
    topObserved(NLT_EV_TIME, 0, 0); topObserved(NLT_EV_TIME, 0, HZ); frame(a, a - 1, a, a + MS); frame(a, a, a, a - 1); CHECK(view().c[TPC_N] == 8u);
    // the same intervals as the timeline counts
    CHECK(view().c[TPC_N] == gState->time.c[TTT_N]);
    // periods between two arrivals, rounded
    again(); const uint64_t half = P / 2;
    for (uint64_t d : {half - 1, half, P, P + half - 1, P + half, 3 * P - half, 3 * P + half - 1, 3 * P + half, 5 * P}) frame(a, a, a, a + d);
    o = view(); CHECK(o.per[0] == 1u && o.per[1] == 3u && o.per[2] == 1u && o.per[3] == 2u && o.per[4] == 2u && !o.c[TPC_TICKED]);
    // counters wrap, nothing else moves
    gState->pace.iv[8] = 0xffffffffu; gState->pace.c[TPC_N] = 0xffffffffu; frame(a, a, a, a + 8 * MS); CHECK(!gState->pace.iv[8] && !gState->pace.c[TPC_N]);
}
static void phases() {
    // no tick, no report, no period: intervals only
    fresh(); uint64_t a = M + P; frame(a, a, a, a + P); thor_tp_view o = view();
    CHECK(o.c[TPC_N] == 1u && o.c[TPC_NOREF] == 1u && !sum(o.per) && !sum(o.fix[0]) && !sum(o.rel[0]) && o.iv[8] == 1u);
    // one report only: a period, but no reference before the frame; then a frame that arrives at the reference
    fresh(); retire(M); frame(M, M, M, M + P); o = view(); CHECK(o.c[TPC_NOREF] == 1u && o.per[1] == 1u && !sum(o.rel[0]) && sum(o.fix[0]) == 1u);
    retire(M); frame(M, M, M, M + P); o = view(); CHECK(o.c[TPC_NOREF] == 1u && !o.c[TPC_AHEAD] && o.rel[0][0] == 1u);
    // the reference is the report before this frame's own
    fresh(); const uint64_t g = M; retire(g); a = g + 2 * P + P / 8; retire(a + P / 2); frame(a, a + P / 4, a + P / 2, a + P); o = view();
    CHECK(o.rel[TPS_ARRIVE][1] == 1u && o.rel[TPS_FENCE][3] == 1u && o.rel[TPS_RETIRE][5] == 1u && o.fix[TPS_ARRIVE][0] == 1u && o.fix[TPS_FENCE][2] == 1u && o.fix[TPS_RETIRE][4] == 1u);
    CHECK(o.c[TPC_REPORTS] == 2u && !o.c[TPC_NOREF] && !o.c[TPC_AHEAD] && o.period_us == 8333u);
    // bucket edges of the phase, and the last tick of a period
    fresh(); retire(g); retire(g); frame(g + P - 1, g + P, g + P + P / 8 - 1, g + 2 * P); o = view(); CHECK(o.rel[0][7] == 1u && o.rel[1][0] == 1u && o.rel[2][0] == 1u);
    // arrived before the reference
    fresh(); retire(g + P); retire(g + 2 * P); frame(g, g + P + P / 2, g + 2 * P, g + 2 * P); o = view(); CHECK(o.c[TPC_AHEAD] == 1u && !sum(o.rel[0]) && o.rel[1][4] == 1u && o.rel[2][0] == 1u);
    // a lock to the grid shows as one full bucket, free running as an even spread
    fresh(); retire(g); retire(g); for (unsigned i = 0; i < 80; ++i) {a = g + i * 2 * P + P / 16; frame(a, a, a, a + 2 * P);} o = view(); CHECK(o.fix[0][0] == 80u && o.per[2] == 80u);
    again(); for (unsigned i = 0; i < 80; ++i) {a = g + i * (P + P / 8); frame(a, a, a, a + P + P / 8);} o = view(); for (auto v : o.fix[0]) CHECK(v == 10u);
}
// The expected wake: the first whole period after the arrival, from the reported time before the frame.
static void wakes() {
    const uint64_t g = M + P, H = MS / 2; thor_tp_view o;
    auto one = [&](uint64_t arrive, uint64_t retired, uint64_t next) {fresh(); retire(g); retire(retired); frame(arrive, arrive, retired, next); o = view(); CHECK(o.c[TPC_N] == 1u && sum(o.wake[0]) + sum(o.wake[1]) + o.c[TPC_OFF] == 1u);};
    for (unsigned i = 0; i < 16; ++i) {   // both edges of every bucket, either side of the period lost
        const uint64_t lo = g + P - 4 * MS + i * H;
        one(g + 9, lo, g + 2 * P - 1); CHECK(o.wake[0][i] == 1u); one(g + 9, lo + H - 1, g + 2 * P); CHECK(o.wake[1][i] == 1u);
    }
    one(g + 9, g + 10, g + P); CHECK(o.wake[0][0] == 1u); one(g + 9, g + P + 6 * MS, g + 3 * P); CHECK(o.wake[1][15] == 1u);   // the ends are open
    one(g + 9, g + P + 4 * MS, g + 2 * P - 1); CHECK(o.wake[0][15] == 1u && !sum(o.wake[1]));   // the first value past the last bucket
    one(g + 9, g + 10, g + P - 1); CHECK(o.c[TPC_OFF] == 1u);
    one(g, g + P, g + P); CHECK(o.wake[0][8] == 1u); one(g + P, g + 2 * P, g + 2 * P); CHECK(o.wake[0][8] == 1u); one(g + 2 * P - 1, g + 2 * P, g + 3 * P); CHECK(o.wake[1][8] == 1u);   // the wake after the arrival, not at it
    again(); o = view(); CHECK(!sum(o.wake[1])); frame(g, g, g + P, g + P); o = view(); CHECK(sum(o.wake[0]) == 1u && !sum(o.wake[1]) && gState->pace.wake[1][8] == 0u);
    // every interval is in one place: a wake, off, no reference, ahead or ticked
    fresh(); frame(g, g, g, g + P); retire(g); frame(g, g, g, g + P); retire(g); frame(g + 1, g + 2, g + 3, g + 4); frame(g - 5, g, g, g + 1); frame(g + 1, g + 2, g + 3, g + P); tick(g, g); frame(g + 1, g + 1, g + 1, g + P); o = view();
    CHECK(o.c[TPC_N] == 6u && o.c[TPC_NOREF] == 2u && o.c[TPC_AHEAD] == 1u && o.c[TPC_TICKED] == 1u && o.c[TPC_OFF] == 1u && sum(o.wake[0]) == 1u && !sum(o.wake[1]));
}
static void ticks() {
    fresh(); const uint64_t g = M; for (unsigned i = 0; i < 40; ++i) notified = 0;
    for (unsigned i = 0; i < 6; ++i) tick(g + i * P, g + i * P);
    CHECK(notified == 6u && D->timer.at == mach(g + 6 * P) && D->vsyncArmed); thor_tp_view o = view(); CHECK(o.c[TPC_TICKS] == 6u && !o.c[TPC_LATE] && !o.c[TPC_MISSED] && o.period_us == 8333u);
    // ticks counted, not rounded: just before and just after a tick
    frame(g + P + 10, g + P + 20, g + 2 * P - 1, g + 2 * P - 1); frame(g + 2 * P - 1, g + 2 * P, g + 2 * P + P / 2, g + 2 * P + 10); frame(g, g, g, g + 3 * P); frame(g + 1, g + 1, g + 1, g + 5 * P + 9); o = view();
    CHECK(o.c[TPC_TICKED] == 4u && o.per[0] == 1u && o.per[1] == 1u && o.per[3] == 1u && o.per[4] == 1u);
    CHECK(o.rel[0][7] == 1u && o.rel[0][0] == 3u && o.rel[1][0] == 4u && o.rel[2][7] == 1u && o.rel[2][4] == 1u && o.rel[2][0] == 2u);
    // late from 1 ms on; a tick that never came
    again(); tick(g + 6 * P + MS - 1, g + 6 * P); CHECK(!view().c[TPC_LATE]); tick(g + 7 * P + MS, g + 7 * P); o = view(); CHECK(o.c[TPC_LATE] == 1u && !o.c[TPC_MISSED]);
    tick(g + 10 * P + 5, g + 8 * P); o = view(); CHECK(o.c[TPC_LATE] == 2u && o.c[TPC_MISSED] == 2u && o.c[TPC_TICKS] == 3u);
    tick(g + 11 * P - 5, g + 11 * P); o = view(); CHECK(o.c[TPC_LATE] == 2u && o.c[TPC_MISSED] == 2u);   // early is not late
    // the last tick is too old: the reports are the reference again; the ring holds sixteen
    retire(g + 20 * P); retire(g + 20 * P); again(); frame(g + 21 * P, g + 21 * P, g + 21 * P, g + 22 * P); o = view(); CHECK(!o.c[TPC_TICKED] && o.per[1] == 1u && o.rel[0][0] == 1u);
    for (unsigned i = 0; i < 20; ++i) tick(g + (30 + i) * P, g + (30 + i) * P);
    again(); frame(g + 33 * P, g + 33 * P, g + 33 * P, g + 34 * P); CHECK(!view().c[TPC_TICKED]); frame(g + 34 * P, g + 34 * P, g + 34 * P, g + 35 * P); CHECK(view().c[TPC_TICKED] == 1u);
    frame(g + 49 * P + 9, g + 49 * P + 9, g + 49 * P + 9, g + 50 * P); o = view(); CHECK(o.c[TPC_TICKED] == 2u && o.rel[0][0] == 3u);   // the newest tick, wherever the ring keeps it
    // no client: nothing sent, nothing counted; not the turned top display: nothing counted
    again(); (void)view(); const unsigned sent = notified; D->wanted = false; tick(M + P, M + P); CHECK(notified == sent && !D->vsyncArmed); D->wanted = true;
    D->topSync = nullptr; tick(M + P, M + P); CHECK(notified == sent + 1 && !view().c[TPC_TICKS]); D->topSync = D;
    gState->pace.ticks = 0xffffffffu; tick(M + P, M + P); tick(M + P, M + P); CHECK(gState->pace.ticks == 1u && gState->pace.ring[15] == M - P + AHEAD && gState->pace.ring[0] == M + AHEAD);
}
static void resets() {
    fresh(); retire(M); retire(M + P); const uint64_t a = M; frame(a, a, a, a + P); CHECK(view().c[TPC_N] == 1u);
    again(); thor_tp_view o = view(); CHECK(!o.c[TPC_N] && !o.c[TPC_REPORTS] && !sum(o.iv) && !sum(o.fix[0]) && o.period_us == 8333u && gState->pace.c[TPC_N] == 1u);   // zero at once, cleared by the writer
    // a reset inside a frame: the frame counts, with its reference, and nothing older
    retire(a + P / 2); frame(a + P / 4, a + P / 4, a + P / 2, a + P); o = view();
    CHECK(o.c[TPC_N] == 1u && o.c[TPC_REPORTS] == 1u && sum(o.iv) == 1u && sum(o.next) == 1u && sum(o.per) == 1u && !o.c[TPC_NOREF]);
    for (unsigned i = 0; i < TPS_WORDS; ++i) CHECK(sum(o.fix[i]) == 1u && sum(o.rel[i]) == 1u);
    CHECK(o.fix[0][0] == 1u && gState->pace.anchor == a + P / 4 + AHEAD);
    CHECK(!put(8, 1)); again(); CHECK(get(8) == 1 && view().grid == 1u); retire(M + P); CHECK(get(8) == 1); CHECK(!put(8, 0));   // the switch is not a counter
    CHECK(gState->time.reset == gState->pace.reset_done && row().find("v2 n=0 per=0/0/0/0/0 grid=0 T=8333 ticked=0 noref=0 ahead=0 ticks=0 late=0 missed=0 reports=1 ") == 0);
}
static void reports() {
    fresh(); CHECK(!put(8, 0)); const uint64_t g = M + 100 * P; native_legacy_c2_stats[5] = 41; native_legacy_c2_stats[7] = 40;
    // off: the retire time itself, whatever came before
    for (uint64_t d : {uint64_t(0), P / 3, 5 * P + 7}) {retire(g + d); CHECK(D->doneTime == mach(g + d) + CONT && D->doneAbs == mach(g + d) && gState->pace.ref[1] == g + d + AHEAD && !D->topGrid);}
    CHECK(view().sent == 41u && view().timed == 40u && !D->pendingSwapTime && !D->pendingSwapAbsTime);
    // a confirmed time that lies before now
    M = g + 9 * P; CHECK(D->retireSwap(&request, true, mach(M) - 50) && D->doneTime == mach(M) - 50 + CONT && gState->pace.ref[1] == M - counter(50) + AHEAD);
    M += 10 * HZ; CHECK(D->retireSwap(&request, true, mach(M) - 3 * uint64_t(MACH_HZ) - 1000) && gState->pace.ref[1] == M - 3 * HZ - counter(1000) + AHEAD);   // seconds before now
    const unsigned done = D->completed; CHECK(D->retireSwap(&request, true, 0) && D->doneTime == 0 && D->completed == done + 1 && view().c[TPC_REPORTS] == 5u);   // without a time nothing is reported
    // on: whole periods from the first one, never after the retire, never back; the relbuf time stays
    CHECK(!put(8, 1)); uint64_t last = 0, x = 7; const uint64_t first = M + P, base = mach(first);
    for (unsigned i = 0; i < 500; ++i) {
        const uint64_t at = i ? M + 1 + (x = x * 1103515245u + 12345u) % (3 * P) : first; retire(at); const uint64_t shown = D->doneTime - CONT;
        CHECK(shown <= mach(at) && mach(at) - shown < PM && (shown - base) % PM == 0 && shown >= last && D->doneAbs == mach(at) && gState->pace.ref[1] == at - counter(mach(at) - shown) + AHEAD); last = shown;
    }
    CHECK(D->topGrid == base); CHECK(!put(8, 0)); retire(M + 11); CHECK(D->doneTime == mach(M) + CONT && !D->topGrid); CHECK(!put(8, 1)); retire(M + 13); CHECK(D->doneTime == mach(M) + CONT && D->topGrid == mach(M));
    M -= 5 * P; CHECK(D->retireSwap(&request, true, mach(M)) && D->doneTime == mach(M) + CONT && D->topGrid == mach(M));   // a time before the anchor starts a new grid
    D->topGrid = 0; D->vsyncInterval = 0; retire(M + 17); CHECK(D->doneTime == mach(M) + CONT); D->vsyncInterval = PM;       // no vsync=: as it is
    D->topSync = nullptr; const uint32_t n = view().c[TPC_REPORTS]; retire(M + 19); CHECK(D->doneTime == mach(M) + CONT && view().c[TPC_REPORTS] == n); D->topSync = D; CHECK(!put(8, 0));
    CHECK(nlt_grid(99, 100, 10) == 99 && nlt_grid(100, 100, 10) == 100 && nlt_grid(109, 100, 10) == 100 && nlt_grid(110, 100, 10) == 110 && nlt_grid(5, 0, 0) == 5);
}
static void rows() {
    fresh(); retire(M); retire(M + P); frame(M, M + 2 * MS, M + 3 * MS, M + 9 * MS); const std::string s = row(); printf("example: %s\n", s.c_str());
    CHECK(s.find(" sent=41 timed=40 off=0 iv=") != std::string::npos);
    CHECK(s.find(" iv=0,0,0,0,0,0,0,0,0,1,0,") != std::string::npos && s.find(" next=0,0,0,0,0,0,1,0,") != std::string::npos && s.find(" rel arrive=1,0,0,0,0,0,0,0 fence=0,1,0,0,0,0,0,0 retire=0,0,1,0,0,0,0,0 fix arrive=1,0") != std::string::npos);
    size_t commas = 0; for (char ch : s) commas += ch == ','; CHECK(commas == 2 * 40 + 6 * 7 + 2 * 15);
    CHECK(s.find(" wake first=1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 later=0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0") != std::string::npos);
    memset(static_cast<void *>(&gState->pace), 0xff, sizeof gState->pace); gState->pace.seq = 0; gState->pace.reset_done = gState->time.reset; gState->pace.hz = 1;
    CHECK(row().size() > 1750 && row().size() + 64 < THOR_TP_CAP); fresh();
    ++gState->pace.seq; {sysctl_req q{nullptr, 0, {}}; CHECK(oids[7]->oid_handler(oids[7], nullptr, 0, &q) == EAGAIN && q.out.empty());} fresh();
}
// Readers, resets and the switch beside the writer: whole records only.
static void threads() {
    fresh(); retire(M); std::atomic<bool> stop{false}; const uint64_t a = M;
    std::thread writer([&] {for (unsigned i = 1; !stop; ++i) {frame(a, a + MS, a + 2 * MS, a + 9 * MS); if (i % 16 == 0) {retire(a); std::this_thread::yield();}}});
    unsigned good = 0;
    for (unsigned i = 0; i < 20000 || (good < 50 && i < 4000000); ++i) {
        if (i % 500 == 250) again();
        if (i % 700 == 350) CHECK(!put(8, int(i / 700 & 1)));
        thor_tp_view o; if (!thor_tp_read(&gState->pace, &gState->time.reset, &o)) continue;
        ++good; CHECK(o.iv[9] == o.c[TPC_N] && o.next[7] == o.c[TPC_N] && sum(o.per) == o.c[TPC_N] && sum(o.fix[2]) == o.c[TPC_N]);
    }
    stop = true; writer.join(); CHECK(good >= 50); CHECK(!put(8, 0));
}
int main(int argc, char **) {
    thor_top_probe(10); if (!gState) return 2;
    Display d; D = &d;
    if (argc < 2) {names(); buckets(); phases(); wakes(); ticks(); resets(); reports(); rows();}
    threads();
    printf("thor-top-pace: mach %d Hz, %ld checks, %ld failures\n", MACH_HZ, checks.load(), failures.load()); return failures != 0;
}
