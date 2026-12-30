// SPDX-License-Identifier: BSD-2-Clause-Patent
// T63 host tests: swap, GPU fence, copy and bottom-panel blit in one clock. Built and run by tools/thor-sync-test.py, which cuts the second
// instance's own methods (startSecondWait .. readySecond, stopSecondKick, cancelSecond) out of NativeLegacyDisplay.cpp into
// second-sync-methods.inc; the blit is ThorBmem.h's thor_bmem_b7_loop, the gate and the counters ThorSecond.h's. Only kickSecond's body
// (rows stored over time) and the GPU are models. Also: the 64-bit row stores against the per-pixel loops they replace.
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <chrono>
#include <string>
#include <thread>
#include <vector>
#define THOR_SECOND_ROWS
#include "ThorSecond.h"
#include "ThorBmem.h"
#include "NativeLegacySecond.h"
static long checks, failures;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL line %d: %s\n", __LINE__, #c); ++failures;}} while (0)

// ---- IOKit stand-ins for the extracted methods
typedef int IOReturn;
enum {kIOReturnSuccess = 0};
struct OSObject {};
struct OriginalLegacySwapRequest {OSObject *surface;};
static const unsigned kRequestSurfaces = 0;
struct IOTimerEventSource {
    typedef void (*Action)(OSObject *, IOTimerEventSource *);
    OSObject *owner; Action action; uint64_t at; bool added;
    static IOTimerEventSource *timerEventSource(OSObject *o, Action a) {return new IOTimerEventSource{o, a, 0, false};}
    void setTimeoutUS(uint32_t us);
    void cancelTimeout() {at = 0;}
};
struct IOWorkLoop {
    int addEventSource(IOTimerEventSource *t) {t->added = true; return 0;}
    void removeEventSource(IOTimerEventSource *t) {t->added = false;}
};
#define OSSafeReleaseNULL(p) do {delete (p); (p) = nullptr;} while (0)
static void *IOMalloc(size_t n) {return malloc(n);}
static void IOFree(void *p, size_t) {free(p);}
#define bzero(p, n) memset(p, 0, n)
static unsigned argFence, argMs; static bool hasFence, hasMs;
static int PE_parse_boot_argn(const char *n, void *v, int) {
    if (!strcmp(n, "legacy-second-fence") && hasFence) {memcpy(v, &argFence, 4); return 1;}
    if (!strcmp(n, "legacy-second-fence-ms") && hasMs) {memcpy(v, &argMs, 4); return 1;}
    return 0;
}

// ---- the world: one clock in us
struct Job {uint64_t from, to;};
struct Swap {uint64_t at, gpu; uint32_t id; OriginalLegacySwapRequest *req; bool blank;};
struct Cfg {
    unsigned fence, excl; uint64_t period, gpuUs, copyUs, end; unsigned n, busyEvery, slotReuse; bool later, gpuGone; uint64_t stopAt, cancelAt; uint64_t limitAt = 0; int limitMs = 0;   // T74: the sysctl written at limitAt
    uint64_t lag = 0; int settle = 0, recheck = 0;   // T75: the frame reaches the GPU lag us after its swap; the two switches
};
struct Out {unsigned blits, unfinished, mixed, copies; uint64_t maxWait, lastCopy, gateBit; uint32_t win[TSY_WORDS]; std::vector<uint32_t> waits;};
static uint64_t T;
// T75: a surface: what the GPU has written (dram) and what the CPU's cache holds (cpu); only flush_dcache64 brings the one into the other
static const uint32_t FW = 64, FH = 64;
struct Surface : OSObject {
    std::vector<uint32_t> dram, cpu; uint64_t at = 0; uint32_t next = 0; bool noMap = false; unsigned maps = 0;
    explicit Surface(uint32_t v = 0) : dram(FW * FH, v), cpu(FW * FH, v) {}
    void land() {if (at && T >= at) {for (auto &v : dram) v = next; at = 0;}}
};
static std::vector<Surface *> surfaces;
struct IOMemoryMap {Surface *s; uint64_t getVirtualAddress() {return reinterpret_cast<uintptr_t>(s->cpu.data());} uint64_t getLength() {return s->cpu.size() * 4u;}};
enum {kIOMapAnywhere = 1, kIOMapReadOnly = 2, kIOMapCopybackCache = 4};
struct IOMemoryDescriptor {Surface *s; IOMemoryMap *map(int) {++s->maps; return s->noMap ? nullptr : new IOMemoryMap{s};}};
static IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *o) {static IOMemoryDescriptor d; d.s = static_cast<Surface *>(o); return &d;}
typedef uint64_t addr64_t;
static void flush_dcache64(addr64_t a, unsigned n, bool) {
    for (Surface *s : surfaces) {
        const uint64_t b = reinterpret_cast<uintptr_t>(s->cpu.data()), e = b + s->cpu.size() * 4u;
        if (a < b || a >= e) continue;
        CHECK(a + n <= e); s->land(); memcpy(reinterpret_cast<void *>(static_cast<uintptr_t>(a)), reinterpret_cast<char *>(s->dram.data()) + (a - b), n);
    }
}
struct IOMobileFramebufferLegacy {static unsigned done; static void completeCurrentSwap() {++done;}};
unsigned IOMobileFramebufferLegacy::done;
void IOTimerEventSource::setTimeoutUS(uint32_t us) {at = T + us;}
static thor_second_rec *R;
static std::vector<Job> jobs; static unsigned looks, busyEvery; static bool gpuGone;
static bool fencesDetail(uint32_t *submitted, uint32_t *retired, uint32_t *detail) {
    ++looks;
    detail[2] = 3;
    if (gpuGone) return false;
    if (busyEvery && looks % busyEvery == 0u) {detail[2] = 1; return false;}
    uint32_t s = 0xfffffff0u, r = 0xfffffff0u; bool open = false;   // the counter wraps early in every run
    for (const Job &j : jobs) if (j.from <= T) {++s; if (j.to > T) open = true; if (!open) ++r;}
    *submitted = s; *retired = r; detail[2] = 2;
    return true;
}
static bool (*native_adreno_fences_detail_p)(uint32_t *, uint32_t *, uint32_t *) = fencesDetail;
#define native_adreno_fences_detail (*native_adreno_fences_detail_p)
static bool boardKnows = true;
static std::vector<uint32_t> *waitsOut;
static void secondObserved(unsigned event, uint64_t a, uint64_t b) {
    if (!boardKnows) return;
    if (event == THOR_SECOND_EV_FENCE && waitsOut) waitsOut->push_back(reinterpret_cast<const uint32_t *>(static_cast<uintptr_t>(a))[3]);
    if (event >= THOR_SECOND_EV_GATE && event <= THOR_SECOND_EV_RECHECK) {thor_second_sync_event(R->sy, event, a, b); return;}
    if (event == NLS_EV_COPY) R->k[TS_COPIES] = R->k[TS_COPIES] + 1u;
    if (event == NLS_EV_COPY || event == NLS_EV_FAIL) thor_second_gate_leave(R->sy, THOR_SECOND_IN_COPY);
}
static std::vector<uint32_t> buf, panel;
static const uint32_t SW = THOR_SECOND_STRIDE / 4u, STALE = 0x800000u;
struct NativeLegacyDisplay : OSObject {
    IOWorkLoop loop; IOWorkLoop *getWorkLoop() {return &loop;}
    static uint64_t nowUs() {return T;}
    IOTimerEventSource *secondKickTimer = nullptr; bool secondKickArmed = false, secondCurrent = false, transferred = false;
    const OriginalLegacySwapRequest *validated[8] = {};
    std::vector<Swap> queue; bool copying = false, failNext = false; uint64_t copyAt = 0, copyUs = 0, lastCopy = 0; uint32_t row = 0; unsigned copies = 0;
    static void secondKickFired(OSObject *, IOTimerEventSource *) {}
    bool powered = true; unsigned dropped = 0;
    bool isValidated(const OriginalLegacySwapRequest *r) const {for (auto *v : validated) if (v == r) return true; return false;}
    void addValidated(const OriginalLegacySwapRequest *r) {if (!isValidated(r)) for (auto *&v : validated) if (!v) {v = r; return;}}
    void removeValidated(const OriginalLegacySwapRequest *r) {for (auto *&v : validated) if (v == r) v = nullptr;}
    const OriginalLegacySwapRequest *pendingSwapRequest() const {return queue.empty() ? nullptr : queue.front().req;}
    bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *r) {if (pendingSwapRequest() != r) return false; queue.erase(queue.begin()); return true;}
    void kickSwapQueue() {runSecondKick();}
#include "second-sync-methods.inc"
    void runSecondKick() {   // kickSecond with the rows stored over copyUs
        if (!powered || transferred || copying || queue.empty()) return;
        const Swap &s = queue.front();
        if (!readySecond(s.req, !s.blank)) return;
        if (failNext) {failNext = false; secondObserved(NLS_EV_FAIL, 4, 0); return;}
        copying = true; copyAt = T; row = 0;
        if (s.req->surface) {
            IOMemoryMap m{static_cast<Surface *>(s.req->surface)}; const uint32_t r[4] = {0, 0, FW, FH};
            armRecheck(&m, s.req->surface, 0, FW * 4u, r, 4u); flush_dcache64(m.getVirtualAddress(), FW * FH * 4u, false);
        }
    }
    void step() {
        if (copying) {
            const uint64_t want = (T - copyAt) * THOR_SECOND_HEIGHT / copyUs;
            const Swap s = queue.front();
            for (; row < THOR_SECOND_HEIGHT && row < want; ++row) {   // a row of the surface before the GPU wrote it is the old picture
                const uint32_t v = s.id | (!s.blank && T < s.gpu ? STALE : 0u);
                for (uint32_t x = 0; x < THOR_SECOND_WIDTH; ++x) buf[(uint64_t)row * SW + x] = v;
            }
            if (row == THOR_SECOND_HEIGHT) {
                copying = false; ++copies; lastCopy = T; transferred = true;
                secondObserved(NLS_EV_COPY, 0, 0);
                if (!(s.req->surface && holdSecond(s.req))) retireSecond(s.req);
            }
        }
        if (secondWaitTimer && secondWaitTimer->at && secondWaitTimer->at <= T) {
            IOTimerEventSource *t = secondWaitTimer; t->at = 0;
            CHECK(t->added); t->action(t->owner, t);
        }
    }
};
static NativeLegacyDisplay *D; static std::vector<Swap> coming; static Cfg C; static Out O; static uint32_t W[THOR_BMEM_B7_WORDS]; static bool stopped, cancelled;
static void advance(uint64_t us) {
    const uint64_t to = T + us;
    while (T < to) {
        T += to - T < 20u ? to - T : 20u;
        while (!coming.empty() && coming.front().at <= T) {
            const Swap s = coming.front(); coming.erase(coming.begin());
            {Surface *f = static_cast<Surface *>(s.req->surface); f->land(); f->at = s.gpu; f->next = s.id;}
            if (!s.blank) D->captureSecond(reinterpret_cast<const unsigned char *>(s.req));
            D->addValidated(s.req);
            D->queue.push_back(s); D->runSecondKick();
        }
        if (C.cancelAt && !cancelled && T >= C.cancelAt) {cancelled = true; if (!D->copying) {D->cancelSecond(); D->queue.clear(); CHECK(!D->secondWaitTimer->at);}}
        if (C.stopAt && !stopped && T >= C.stopAt) {stopped = true; if (!D->copying) {D->stopSecondKick(); D->queue.clear(); coming.clear(); CHECK(!D->secondWaitTimer);}}
        if (C.limitAt && T >= C.limitAt) {CHECK(D->secondWaitTimer->at && thor_second_lim_set(R->sy, C.limitMs)); C.limitAt = 0;}   // in the middle of a wait
        D->step();
        if (T >= C.end) __atomic_store_n(&W[B7W_STOP], 1u, __ATOMIC_RELEASE);
    }
}
static void ioSource(void *, const volatile uint32_t **s, uint32_t *b, uint32_t *st, uint32_t *n) {
    *s = buf.data(); *b = (uint32_t)THOR_SECOND_BYTES; *st = THOR_SECOND_STRIDE; *n = R->k[TS_COPIES];
}
static volatile uint32_t *ioDst(void *, uint64_t *b) {*b = THOR_BMEM_SIZE; return panel.data();}
static int ioClean(void *) {   // a blit ended: judge the panel's picture
    if (thor_bmem_b7_stopped(W)) return 1;
    uint32_t lo = ~0u, hi = 0; bool stale = false;
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y) for (uint32_t x = 0; x < THOR_BCARD_W; ++x) {
        const uint32_t v = thor_bmem_b7_pixel(panel[(uint64_t)y * (THOR_BCARD_STRIDE / 4u) + x]), id = v & ~STALE;
        stale |= (v & STALE) != 0u; lo = id < lo ? id : lo; hi = id > hi ? id : hi;
    }
    ++O.blits; O.unfinished += stale; O.mixed += lo != hi;
    return 1;
}
static uint64_t ioNow(void *) {advance(28); return T;}   // called once a tile: 78 tiles, 2.2 ms a blit (T58b)
static void ioSleep(void *, uint32_t ms) {advance(1000ull * ms);}
static int ioWait(void *, uint32_t ms, uint32_t *lat) {
    const uint32_t n = R->k[TS_COPIES]; *lat = 0;
    for (uint32_t i = 0; i < 50u * ms; ++i) {advance(20); if (R->k[TS_COPIES] != n) return 1;}
    return 0;
}
static int ioEnter(void *, uint32_t waited, int force) {return thor_second_gate_try(R->sy, THOR_SECOND_IN_BLIT, TSY_BHOLD, TSY_BMAX, waited, force);}
static void ioLeave(void *) {thor_second_gate_leave(R->sy, THOR_SECOND_IN_BLIT);}
static Out run(const Cfg &c) {
    static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec); R = &rec; R->sy[TSY_EXCL] = c.excl; R->sy[TSY_SETTLE] = (uint32_t)c.settle; R->sy[TSY_RECHECK] = (uint32_t)c.recheck;
    C = c; O = {}; waitsOut = &O.waits; T = 1000; jobs.clear(); coming.clear(); looks = 0; busyEvery = c.busyEvery; gpuGone = c.gpuGone; stopped = cancelled = false;
    buf.assign(THOR_SECOND_BYTES / 4u, 0u); panel.assign(THOR_BMEM_SIZE / 4u, 0u); memset(W, 0, sizeof W); W[B7W_MIN_US] = 16667u;
    static OriginalLegacySwapRequest reqs[16];
    for (Surface *s : surfaces) delete s;
    surfaces.clear();
    for (unsigned i = 0; i < 16u; ++i) {surfaces.push_back(new Surface(STALE)); reqs[i].surface = surfaces[i];}
    uint32_t seed = 7;
    for (unsigned i = 0; i < c.n; ++i) {
        seed = seed * 1664525u + 1013904223u;
        const uint64_t at = 5000 + i * c.period + (seed >> 20) % 3000u;
        coming.push_back({at, at + c.lag + c.gpuUs, i + 1u, &reqs[i % c.slotReuse], false});
        jobs.push_back({at + c.lag - 100u, at + c.lag + c.gpuUs});
        if (c.later) for (unsigned k = 0; k < 4; ++k) jobs.push_back({at + 500u + 2000u * k, at + c.gpuUs + 9000u});   // later work of others
    }
    NativeLegacyDisplay d = {}; D = &d; d.copyUs = c.copyUs; d.startSecondWait(); CHECK(d.secondSync && d.secondWaitTimer);
    static const thor_bmem_b7_io io = {ioSource, ioDst, ioClean, ioNow, ioSleep, nullptr, nullptr, nullptr, ioWait, ioEnter, ioLeave};
    thor_bmem_b7_loop(W, &io, 0);
    O.copies = d.copies; O.lastCopy = d.lastCopy; O.gateBit = rec.sy[TSY_GATE] & THOR_SECOND_IN_BLIT;
    if (!d.copying) CHECK((rec.sy[TSY_GATE] & THOR_SECOND_IN_COPY) == 0u);
    thor_second_sync_close(rec.sy, rec.sy_prev, rec.sy_win, nullptr);
    for (unsigned i = 0; i < TSY_WORDS; ++i) O.win[i] = rec.sy_win[i];
    d.stopSecondKick(); CHECK(!d.secondWaitTimer); free(d.secondSync);
    return O;
}
static void args(int f, int ms) {hasFence = f >= 0; argFence = (unsigned)f; hasMs = ms >= 0; argMs = (unsigned)ms;}
static void show(const char *n, const Out &o) {
    printf("%-34s copies %3u blits %3u unfinished %3u mixed %3u | out %u left %u wait max %u tmo %u unk %u late %u | hold %u/%u seen %u\n", n, o.copies, o.blits, o.unfinished, o.mixed,
           o.win[TSY_OUT], o.win[TSY_LEFT], o.win[TSY_WMAX], o.win[TSY_TMO], o.win[TSY_UNK], o.win[TSY_LATE], o.win[TSY_CHOLD], o.win[TSY_BHOLD], o.win[TSY_CSEEN] + o.win[TSY_BSEEN]);
}
static void testOrder() {
    // GPU done 12 ms after the swap, copy 9 ms, blit 2.2 ms, a swap every 11-14 ms: the copies run back to back with the blits
    const Cfg base = {1, 1, 11000, 12000, 9000, 700000, 50, 7, 3, true, false, 0, 0};
    Cfg c = base;
    args(0, -1); c.excl = 0; const Out old = run(c); show("old order (fence 0, excl 0)", old);
    CHECK(old.unfinished > 5u && old.mixed > 5u && old.win[TSY_LEFT] > 5u && old.win[TSY_WMAX] == 0u && old.win[TSY_CSEEN] + old.win[TSY_BSEEN] > 5u && old.win[TSY_CHOLD] + old.win[TSY_BHOLD] == 0u);
    args(-1, -1); c.excl = 0; const Out f = run(c); show("fence only", f);
    CHECK(f.unfinished == 0u && f.mixed > 5u && f.win[TSY_LEFT] == 0u);
    args(0, -1); c.excl = 1; const Out x = run(c); show("exclusion only", x);
    CHECK(x.unfinished > 5u && x.mixed == 0u && x.win[TSY_CSEEN] + x.win[TSY_BSEEN] == 0u);
    args(-1, -1); const Out both = run(c); show("new order (defaults)", both);
    CHECK(both.unfinished == 0u && both.mixed == 0u && both.blits * 2u >= both.copies && both.copies == 50u && both.win[TSY_N] == 50u && both.win[TSY_OUT] > 10u && both.win[TSY_LEFT] == 0u &&
          both.win[TSY_TMO] == 0u && both.win[TSY_LATE] > 0u && both.win[TSY_CHOLD] + both.win[TSY_BHOLD] > 5u && both.gateBit == 0u);
    CHECK(both.win[TSY_WMAX] <= 21000u + 2u * NLS_POLL_US &&   /* a late capture may include the others' 21 ms jobs */
          both.win[TSY_CMAX] <= NLS_GATE_US + 2u * NLS_POLL_US && both.win[TSY_ALL] > 0u);
    // at 25-30 swaps/s, the rate measured on the device, taking turns loses no blit (above, overloaded, it is one blit for two copies)
    c = base; c.period = 33000; c.n = 20; args(0, -1); c.excl = 0; const Out o30 = run(c); show("30 swaps/s, old order", o30);
    args(-1, -1); c.excl = 1; const Out n30 = run(c); show("30 swaps/s, new order", n30);
    CHECK(o30.unfinished > 10u && n30.unfinished == 0u && n30.mixed == 0u && n30.copies == 20u && n30.blits == 20u && n30.blits >= o30.blits);
    // later work of other clients does not extend a wait: with a free GPU lock each wait ends with its own frame (12 ms), not 21 ms
    c = base; c.busyEvery = 0; c.period = 40000; c.n = 15; const Out own = run(c); show("own fence only", own);
    CHECK(own.win[TSY_WMAX] >= 11500u && own.win[TSY_WMAX] <= 12000u + 2u * NLS_POLL_US && own.win[TSY_LATE] == 0u && own.copies == 15u && own.unfinished == 0u);
    // a GPU slower than the limit: the copy goes on at the limit, counted; the limit follows the argument
    c = base; c.gpuUs = 200000; c.n = 4; c.period = 60000; c.later = false;
    // the default lets a 56 ms frame finish (T202B), and still ends the wait for a GPU that does not
    {Cfg d = c; d.gpuUs = 56000; d.period = 90000; const Out ok = run(d); show("56 ms GPU, default limit", ok); CHECK(ok.copies == 4u && ok.win[TSY_TMO] == 0u && ok.unfinished == 0u && ok.win[TSY_LIM] == 100000u);
     d.gpuUs = 400000; d.period = 150000; const Out hung = run(d); CHECK(hung.copies == 4u && hung.win[TSY_TMO] == 4u && hung.win[TSY_WMAX] >= 100000u && hung.win[TSY_WMAX] <= 100000u + 2u * NLS_POLL_US);}
    args(-1, 40);
    const Out slow = run(c); show("200 ms GPU, 40 ms limit", slow);
    CHECK(slow.copies == 4u && slow.win[TSY_TMO] == 4u && slow.win[TSY_LEFT] == 4u && slow.win[TSY_WMAX] >= 40000u && slow.win[TSY_WMAX] <= 40000u + 2u * NLS_POLL_US && slow.unfinished > 0u);
    args(1, 10); const Out ten = run(c); CHECK(ten.win[TSY_TMO] == 4u && ten.win[TSY_WMAX] >= 10000u && ten.win[TSY_WMAX] <= 10000u + 2u * NLS_POLL_US && ten.win[TSY_LIM] == 10000u);
    args(-1, -1);
    // no GPU to ask: no wait. Its lock always busy: the limit, then the copy, counted as unknown and as time up
    c = base; c.gpuGone = true; const Out gone = run(c); CHECK(gone.copies == 50u && gone.win[TSY_WMAX] == 0u && gone.win[TSY_UNK] == 50u && gone.win[TSY_TMO] == 0u && gone.mixed == 0u);
    args(-1, 40); c = base; c.busyEvery = 1; c.n = 4; c.period = 60000; const Out busy = run(c); args(-1, -1); CHECK(busy.copies == 4u && busy.win[TSY_TMO] == 4u && busy.win[TSY_UNK] == 4u && busy.win[TSY_WMAX] <= 40000u + 2u * NLS_POLL_US);
    // stop and cancel in the middle of a fence wait: no timer left, no copy after the stop, the blit ends at its stop
    c = base; c.n = 3; c.period = 60000; c.gpuUs = 30000; c.stopAt = 75000; const Out st = run(c); CHECK(st.copies == 1u && st.gateBit == 0u && W[B7W_STOP] == 1u);
    c.stopAt = 0; c.cancelAt = 75000; const Out ca = run(c); CHECK(ca.copies == 2u && ca.unfinished == 0u && ca.mixed == 0u);
}
// T75: the frame's GPU job reaches the kernel AFTER its swap (submit ahead): the fence taken at the swap does not cover it.
static void testLateJob() {
    args(-1, -1);
    Cfg c = {1, 1, 90000, 12000, 9000, 1000000, 10, 0, 3, false, false, 0, 0}; c.lag = 15000; c.recheck = 1;
    const Out now = run(c); show("job 15 ms after the swap", now);
    CHECK(now.copies == 10u && now.unfinished == 10u && now.win[TSY_LEFT] == 0u && now.win[TSY_OUT] == 0u && now.win[TSY_TMO] == 0u && now.win[TSY_WMAX] == 0u);   // early, and no counter says so
    CHECK(now.win[TSY_RN] == 10u && now.win[TSY_CHG] == 10u && now.win[TSY_CHGB] == 80u && now.win[TSY_ADV] == 10u && now.win[TSY_AU] == 0u && now.win[TSY_RX] == 0u);
    c.settle = 40; const Out fix = run(c); show("the same, settle 40 ms", fix);
    CHECK(fix.copies == 10u && fix.unfinished == 0u && fix.win[TSY_LEFT] == 0u && fix.win[TSY_LATE] == 0u && fix.win[TSY_RN] == 10u && fix.win[TSY_CHG] == 0u && fix.win[TSY_ADV] == 0u);
    c.settle = 20; const Out part = run(c); show("the same, settle 20 ms", part);   // the job is there, not done: the settle time ends, then the fence is waited for
    CHECK(part.unfinished == 0u && part.win[TSY_OUT] == 10u && part.win[TSY_CHG] == 0u && part.win[TSY_WMAX] >= 6500u && part.win[TSY_WMAX] <= 7000u + 2u * NLS_POLL_US);
    c.settle = 10; const Out little = run(c); show("the same, settle 10 ms", little); CHECK(little.unfinished == 10u && little.win[TSY_LEFT] == 0u && little.win[TSY_CHG] == 10u);
    // the job is at the kernel before its swap: nothing changes after the copy, and later work of others is no reason to count
    c.settle = 0; c.lag = 0; c.later = true; const Out good = run(c); show("job before the swap, recheck", good);
    CHECK(good.unfinished == 0u && good.win[TSY_RN] == 10u && good.win[TSY_CHG] == 0u && good.win[TSY_CHGB] == 0u && good.win[TSY_ADV] == 0u);
    // both switches 0: no second look, no hash, no switch counter
    c.recheck = 0; const Out off = run(c); for (const unsigned i : {TSY_RN, TSY_RX, TSY_CHG, TSY_CHGB, TSY_ADV, TSY_AU, TSY_HUS}) CHECK(off.win[i] == 0u);
    // a burst of swaps, four queued at a time, with both on: every one copied once, in order, none lost
    c = {1, 1, 12000, 12000, 3000, 3000000, 24, 7, 8, true, false, 0, 0}; c.lag = 15000; c.settle = 80; c.recheck = 1;
    c.period = 40000; const Out burst = run(c); show("25 swaps/s, settle 80, recheck", burst); CHECK(burst.copies == 24u && burst.unfinished == 0u && burst.win[TSY_RN] == 24u && burst.win[TSY_CHG] == 0u && burst.win[TSY_LATE] == 0u);
    // the 250 ms limit counts from the end of the settle time
    args(-1, 250); c = {1, 1, 400000, 2000000, 9000, 1300000, 3, 0, 3, false, false, 0, 0}; c.settle = 80; c.recheck = 1; const Out lim = run(c); args(-1, -1);
    CHECK(lim.copies == 3u && lim.win[TSY_TMO] == 3u && lim.win[TSY_WMAX] >= 250000u && lim.win[TSY_WMAX] <= 250000u + 2u * NLS_POLL_US);
    // stop and cancel at every ms of settle, fence wait, copy and the kept 30 ms: no timer left, no late copy, the next swap goes
    for (uint64_t at = 65000; at < 200000; at += 1000) {
        c = {1, 1, 60000, 12000, 9000, 400000, 3, 0, 3, false, false, 0, 0}; c.lag = 15000; c.settle = 40; c.recheck = 1; c.stopAt = at; (void)run(c);
        c.stopAt = 0; c.cancelAt = at; const Out o = run(c); CHECK(o.copies >= 1u && o.copies <= 3u);
    }
}
struct Bench {   // one instance, swaps by hand
    thor_second_rec rec; NativeLegacyDisplay d; OriginalLegacySwapRequest q[4]; Surface s[4];
    Bench() : rec{}, d{}, q{} {
        R = &rec; rec.sy[TSY_EXCL] = 1; rec.sy[TSY_RECHECK] = 1; T = 5000; jobs.clear(); gpuGone = false; busyEvery = 0; looks = 0; waitsOut = nullptr; C = {}; IOMobileFramebufferLegacy::done = 0;
        for (Surface *x : surfaces) delete x;
        surfaces.clear(); for (unsigned i = 0; i < 4; ++i) {surfaces.push_back(&s[i]); q[i].surface = &s[i];}
        buf.assign(THOR_SECOND_BYTES / 4u, 0u); d.copyUs = 1000; d.startSecondWait();
    }
    ~Bench() {d.stopSecondKick(); free(d.secondSync); surfaces.clear();}
    void swap(unsigned i, bool blank = false) {if (blank) q[i].surface = nullptr; else d.captureSecond(reinterpret_cast<const unsigned char *>(&q[i])); d.addValidated(&q[i]); d.queue.push_back({T, T, i + 1u, &q[i], blank}); d.runSecondKick();}
    void go(uint64_t us) {for (const uint64_t e = T + us; T < e;) {T += 20; d.step();}}
    bool held() const {return d.secondSync->hold.req != nullptr;}
    uint32_t n(unsigned i) const {return rec.sy[i];}
};
static void testHold() {
    CHECK(NLS_EV_PROBE == THOR_SECOND_EV_PROBE && NLS_EV_RECHECK == THOR_SECOND_EV_RECHECK && NLS_RECHECK_US == 30000u && NLS_BANDS == 8u);
    {Bench b; b.swap(0); b.go(1100); CHECK(b.held() && !b.d.secondSync->hold.armed && b.d.transferred && b.d.queue.size() == 1u && !IOMobileFramebufferLegacy::done && !(b.n(TSY_GATE) & 1u));   // kept, outside the buffer's gate
     b.swap(1); b.go(28000); CHECK(b.held() && b.d.copies == 1u && b.d.queue.size() == 2u); b.go(3000); CHECK(!b.held() || b.d.copies == 2u); CHECK(IOMobileFramebufferLegacy::done == 1u && b.d.copies == 2u);
     b.go(33000); CHECK(!b.held() && b.d.queue.empty() && !b.d.transferred && IOMobileFramebufferLegacy::done == 2u && b.n(TSY_RN) == 2u && !b.n(TSY_CHG) && !b.d.secondWaitTimer->at && b.s[0].maps == 1u);}
    // one band, and whether the GPU was given work since the capture
    {Bench b; b.swap(0); b.go(2000); b.s[0].dram[FW * 25 + 9] = 1; for (unsigned y = 24; y < 28; ++y) for (unsigned x = 8; x < 16; ++x) b.s[0].dram[FW * y + x] = 1; b.go(32000);
     CHECK(b.n(TSY_RN) == 1u && b.n(TSY_CHG) == 1u && b.n(TSY_CHGB) == 1u && !b.n(TSY_ADV) && !b.n(TSY_AU));}
    {Bench b; b.swap(0); b.go(2000); for (auto &v : b.s[0].dram) v = 1; jobs.push_back({T, T + 100u}); b.go(32000); CHECK(b.n(TSY_CHG) == 1u && b.n(TSY_CHGB) == 8u && b.n(TSY_ADV) == 1u && !b.n(TSY_AU));}
    {Bench b; gpuGone = true; b.swap(0); b.go(2000); for (auto &v : b.s[0].dram) v = 1; b.go(32000); CHECK(b.n(TSY_CHG) == 1u && !b.n(TSY_ADV) && b.n(TSY_AU) == 1u); gpuGone = false;}
    // the GPU's lock busy at the end: ten more looks, then unknown; free again at the third: known
    {Bench b; b.swap(0); b.go(2000); for (auto &v : b.s[0].dram) v = 1; busyEvery = 1; const unsigned l = looks; b.go(29100 + NLS_RECHECK_TRIES * NLS_POLL_US / 2u); CHECK(b.held()); b.go(6000); CHECK(!b.held() && looks - l == NLS_RECHECK_TRIES + 1u && b.n(TSY_AU) == 1u && IOMobileFramebufferLegacy::done == 1u); busyEvery = 0;}
    {Bench b; b.swap(0); b.go(2000); for (auto &v : b.s[0].dram) v = 1; busyEvery = 1; b.go(29100 + NLS_POLL_US); CHECK(b.held()); busyEvery = 0; b.go(1000); CHECK(!b.held() && b.n(TSY_CHG) == 1u && !b.n(TSY_AU));}
    // the lock busy up to the fence limit: no fence was captured, so whether there was new work is unknown although the end's look gets an answer
    {args(-1, 40); Bench b; args(-1, -1); busyEvery = 1; b.swap(0); b.go(42000); CHECK(b.held() && !b.d.secondSync->hold.known); busyEvery = 0; for (auto &v : b.s[0].dram) v = 1; b.go(32000); CHECK(!b.held() && b.n(TSY_CHG) == 1u && b.n(TSY_AU) == 1u && !b.n(TSY_ADV));}
    // the memory cannot be mapped again: no look, the swap still ends
    {Bench b; b.swap(0); b.go(2000); b.s[0].noMap = true; b.go(32000); CHECK(!b.held() && b.n(TSY_RX) == 1u && !b.n(TSY_RN) && IOMobileFramebufferLegacy::done == 1u && b.d.queue.empty());}
    // the family dropped the kept swap: nothing is read or completed, the next one goes
    {Bench b; b.swap(0); b.go(2000); b.d.queue.clear(); b.swap(1); b.go(32000); CHECK(b.n(TSY_RX) == 1u && b.s[0].maps == 0u && b.d.copies == 2u); b.go(32000); CHECK(IOMobileFramebufferLegacy::done == 1u && b.d.queue.empty());}
    {Bench b; b.swap(0); b.go(2000); b.d.queue.clear(); b.go(32000); CHECK(b.n(TSY_RX) == 1u && !b.held() && !b.d.transferred && !IOMobileFramebufferLegacy::done);}
    // ... and used its address for a new one, with the same surface: that one is copied, not taken for the old
    {Bench b; b.swap(0); b.go(2000); b.d.queue.clear(); b.swap(0); b.go(32000); CHECK(b.n(TSY_RX) == 1u && b.d.copies == 2u); b.go(32000); CHECK(IOMobileFramebufferLegacy::done == 1u && b.n(TSY_RN) == 1u && b.d.queue.empty());}
    // another surface under the same request; no longer validated
    {Bench b; b.swap(0); b.go(2000); b.q[0].surface = &b.s[2]; b.go(30000); CHECK(b.n(TSY_RX) == 1u && !b.n(TSY_RN) && b.s[2].maps == 0u);}
    {Bench b; b.swap(0); b.go(2000); b.d.removeValidated(&b.q[0]); b.d.powered = false; b.go(30000); CHECK(b.n(TSY_RX) == 1u && b.s[0].maps == 0u && !IOMobileFramebufferLegacy::done);}
    // cancel (the family's 5 s) and stop while kept: nothing left behind, the next swap goes at once
    {Bench b; b.swap(0); b.go(2000); b.d.cancelSecond(); b.d.queue.clear(); CHECK(!b.held() && !b.d.transferred && !b.d.secondWaitTimer->at); b.swap(1); b.go(1100); CHECK(b.d.copies == 2u && b.held()); b.go(31000); CHECK(IOMobileFramebufferLegacy::done == 1u && !b.n(TSY_RX));}
    {Bench b; b.swap(0); b.go(2000); b.d.stopSecondKick(); CHECK(!b.held() && !b.d.secondWaitTimer); b.go(50000); CHECK(!IOMobileFramebufferLegacy::done && b.s[0].maps == 0u);}
    // the display goes off while kept: the swap still ends in its 30 ms; while it settles: it waits for the next kick, as in a fence wait
    {Bench b; b.swap(0); b.go(2000); b.d.powered = false; b.go(32000); CHECK(!b.held() && !b.d.transferred && b.d.queue.empty() && IOMobileFramebufferLegacy::done == 1u);}
    {Bench b; b.rec.sy[TSY_SETTLE] = 40; b.swap(0); b.go(20000); b.d.powered = false; b.go(40000); CHECK(!b.d.copies && !b.d.secondWaitTimer->at); b.d.powered = true; b.d.runSecondKick(); b.go(1100); CHECK(b.d.copies == 1u);}
    // a blank frame neither settles nor is kept; the switch taken back while a swap is kept: that one ends as begun, the next is not kept
    {Bench b; b.rec.sy[TSY_SETTLE] = 80; b.swap(0, true); b.go(1100); CHECK(b.d.copies == 1u && !b.held() && IOMobileFramebufferLegacy::done == 1u);}
    {Bench b; b.swap(0); b.go(2000); b.rec.sy[TSY_RECHECK] = 0; b.swap(1); b.go(33000); CHECK(b.n(TSY_RN) == 1u && b.d.copies == 2u && !b.held() && IOMobileFramebufferLegacy::done == 2u);}
    // the settle time is the arrival's: written later it is the next swap's; a kick in between does not shorten it
    {Bench b; b.rec.sy[TSY_SETTLE] = 30; b.swap(0); b.rec.sy[TSY_SETTLE] = 0; for (int i = 0; i < 29; ++i) {b.go(1000); b.d.runSecondKick(); CHECK(!b.d.copying && !b.d.copies);} b.go(1100); CHECK(b.d.copying || b.d.copies == 1u); b.go(40000); b.swap(1); CHECK(b.d.copying);}
    // another swap's look does not capture the fence of one that settles
    {Bench b; b.rec.sy[TSY_SETTLE] = 30; b.d.captureSecond(reinterpret_cast<const unsigned char *>(&b.q[0])); T += 1000; b.d.captureSecond(reinterpret_cast<const unsigned char *>(&b.q[1])); CHECK(!nls_sync_find(b.d.secondSync, &b.q[0])->captured && !nls_sync_find(b.d.secondSync, &b.q[1])->captured);
     T += 29500; b.rec.sy[TSY_SETTLE] = 0; b.d.captureSecond(reinterpret_cast<const unsigned char *>(&b.q[2])); const nls_swap *e = nls_sync_find(b.d.secondSync, &b.q[0]); CHECK(e->captured && !e->late && !nls_sync_find(b.d.secondSync, &b.q[1])->captured && nls_sync_find(b.d.secondSync, &b.q[2])->captured);}
    // settled, then the GPU's lock busy up to the limit: never captured, and not counted as captured late
    {args(-1, 40); Bench b; args(-1, -1); b.rec.sy[TSY_SETTLE] = 5; b.swap(0); busyEvery = 1; b.go(47000); CHECK(b.d.copies == 1u && b.n(TSY_TMO) == 1u && b.n(TSY_UNK) == 1u && !b.n(TSY_LATE)); busyEvery = 0;}
    // a rectangle that does not fit its memory is not hashed and the copy is not kept; one inside is hashed at its place
    {Bench b; IOMemoryMap m{&b.s[0]}; const uint32_t over[4] = {0, 0, FW, FH + 1}, in[4] = {8, 16, 32, 32}; b.d.armRecheck(&m, &b.s[0], 0, FW * 4u, over, 4u); CHECK(!b.d.holdSecond(&b.q[0]) && !b.held());
     b.d.armRecheck(&m, &b.s[0], 0, FW * 4u, in, 4u); const nls_view &v = b.d.secondSync->hold.v; CHECK(b.d.secondSync->hold.armed && v.off == (16u * FW + 8u) * 4u && v.words == 32u && v.rows == 32u);
     const uint32_t half[4] = {4, 0, 16, 8}; b.d.armRecheck(&m, &b.s[0], 0, FW * 4u, half, 8u); CHECK(v.off == 32u && v.words == 32u);}
    // a board that does not know the events: neither switch
    {Bench b; b.rec.sy[TSY_SETTLE] = 80; boardKnows = false; b.swap(0); b.go(1100); CHECK(b.d.copies == 1u && !b.held() && IOMobileFramebufferLegacy::done == 1u); boardKnows = true;}
}
static void testBands() {
    // every place of an 8 x 4 word rectangle changes the bands it lies in and no other
    std::vector<uint32_t> m(FW * FH); uint32_t z = 3; for (auto &v : m) {z = z * 1664525u + 1013904223u; v = z;}
    const nls_view v = {0, FW * 4u, FW, FH}; uint64_t a[NLS_BANDS], b[NLS_BANDS]; CHECK(nls_band_hash(m.data(), m.size() * 4u, &v, a));
    bool found = true, only = true;
    for (uint32_t y = 0; y + 4 <= FH; ++y) for (uint32_t x = 0; x + 8 <= FW; ++x) {
        for (uint32_t j = 0; j < 4; ++j) for (uint32_t i = 0; i < 8; ++i) m[(y + j) * FW + x + i] ^= 0xffu;
        nls_band_hash(m.data(), m.size() * 4u, &v, b); const uint32_t d = nls_band_diff(a, b), may = 1u << (y / 8u) | 1u << ((y + 3u) / 8u);
        found &= d != 0u; only &= !(d & ~may);
        for (uint32_t j = 0; j < 4; ++j) for (uint32_t i = 0; i < 8; ++i) m[(y + j) * FW + x + i] ^= 0xffu;
    }
    CHECK(found && only);
    // the bottom display's size: a window in one band, each band; the cost here
    std::vector<uint32_t> f((size_t)SW * 1080u, 0xff202020u); const nls_view w = {0, SW * 4u, 1240, 1080}; uint32_t samples = 0; for (uint32_t y = 0; y < 1080; y += NLS_SAMPLE_ROWS) samples += (1240u - (y / 4u) % 8u + 7u) / 8u;
    CHECK(nls_band_hash(f.data(), f.size() * 4u, &w, a));
    for (uint32_t k = 0; k < 8; ++k) {for (uint32_t y = k * 135u + 60u; y < k * 135u + 72u; ++y) for (uint32_t x = 900; x < 960; ++x) f[y * SW + x] ^= 1u; nls_band_hash(f.data(), f.size() * 4u, &w, b); CHECK(nls_band_diff(a, b) == 1u << k); memcpy(a, b, sizeof a);}
    const auto t0 = std::chrono::steady_clock::now(); for (int i = 0; i < 200; ++i) nls_band_hash(f.data(), f.size() * 4u, &w, b);
    printf("bands: %u samples of %u pixels in 1240 x 1080, %.0f us a hash on this host (data in cache)\n", samples, 1240u * 1080u, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / 200.0);
    // bounds: nothing is read outside
    nls_view o = v; o.rows = FH + 1; CHECK(!nls_band_hash(m.data(), m.size() * 4u, &o, b)); o = v; o.off = 4; CHECK(!nls_view_ok(&o, m.size() * 4u)); o = v; o.off = 2; CHECK(!nls_view_ok(&o, 1u << 20)); o = v; o.words = 0; CHECK(!nls_view_ok(&o, m.size() * 4u));
    o = v; o.off = ~0ull - 3u; CHECK(!nls_view_ok(&o, m.size() * 4u)); o = v; o.stride = 1ull << 60; CHECK(!nls_view_ok(&o, m.size() * 4u)); o = v; o.stride = 1ull << 62; o.rows = 5; CHECK(!nls_view_ok(&o, m.size() * 4u)); o = v; o.rows = 0; CHECK(!nls_view_ok(&o, m.size() * 4u)); CHECK(nls_view_ok(&v, m.size() * 4u) && !nls_view_ok(&v, m.size() * 4u - 1u));
}
static void testGate() {
    static thor_second_rec rec; R = &rec;
    volatile uint32_t *sy = rec.sy; int over = 9;
    memset((void *)&rec, 0, sizeof rec); sy[TSY_EXCL] = 1;
    CHECK(thor_second_gate_enter(sy, 1, 0, &over) && !over && !thor_second_gate_enter(sy, 2, 0, &over) && !over && sy[TSY_GATE] == 5u);
    CHECK(thor_second_gate_enter(sy, 2, 1, &over) && over && sy[TSY_GATE] == 3u); thor_second_gate_leave(sy, 1); CHECK(sy[TSY_GATE] == 2u);
    CHECK(!thor_second_gate_enter(sy, 1, 0, &over)); thor_second_gate_leave(sy, 2); CHECK(thor_second_gate_enter(sy, 1, 0, &over)); thor_second_gate_leave(sy, 1);
    // a refused blit goes first: the copy that just left may not come back before it; leaving takes the waiting bit back
    CHECK(thor_second_gate_enter(sy, 1, 0, &over) && !thor_second_gate_enter(sy, 2, 0, &over)); thor_second_gate_leave(sy, 1);
    CHECK(sy[TSY_GATE] == 4u && !thor_second_gate_enter(sy, 1, 0, &over) && thor_second_gate_enter(sy, 2, 0, &over) && !over && sy[TSY_GATE] == 2u); thor_second_gate_leave(sy, 2);
    CHECK(sy[TSY_GATE] == 0u && thor_second_gate_enter(sy, 1, 0, &over) && !thor_second_gate_enter(sy, 2, 0, &over)); thor_second_gate_leave(sy, 2); CHECK(sy[TSY_GATE] == 1u); thor_second_gate_leave(sy, 1);
    sy[TSY_EXCL] = 0; CHECK(thor_second_gate_enter(sy, 1, 0, &over) && thor_second_gate_enter(sy, 2, 0, &over) && over && sy[TSY_GATE] == 3u); thor_second_gate_leave(sy, 1); thor_second_gate_leave(sy, 2); sy[TSY_EXCL] = 1;
    // the blit thread died inside (never leaves): the copy waits NLS_GATE_US, not for ever, and says so; a failed copy lets go
    boardKnows = true; T = 5000; gpuGone = true; args(-1, -1); C = {};
    {
        NativeLegacyDisplay d = {}; d.copyUs = 100; d.startSecondWait();
        OriginalLegacySwapRequest q = {}; sy[TSY_GATE] = 2u;
        d.queue.push_back({T, T, 1, &q, false}); d.failNext = true; const uint64_t t0 = T; d.runSecondKick(); CHECK(d.secondWaitTimer->at == T + NLS_POLL_US);
        while (d.failNext && T < t0 + 100000u) {T += 20; d.step();}
        CHECK(!d.failNext && T - t0 >= NLS_GATE_US && T - t0 <= NLS_GATE_US + 2u * NLS_POLL_US && sy[TSY_CSEEN] == 1u && sy[TSY_CHOLD] == 1u && sy[TSY_GATE] == 2u);
        // a blank frame has no fence but takes the gate; a board without the event never blocks it
        sy[TSY_GATE] = 2u; const uint32_t n = sy[TSY_N]; CHECK(!d.readySecond(&q, false) && sy[TSY_N] == n);
        boardKnows = false; CHECK(d.readySecond(&q, false)); boardKnows = true;
        d.stopSecondKick(); CHECK(d.readySecond(&q, true)); free(d.secondSync);
    }
    // a copy that never leaves: the blit goes on after THOR_BMEM_B7_GATE_US
    memset((void *)&rec, 0, sizeof rec); sy[TSY_EXCL] = 1; sy[TSY_GATE] = 1u; rec.k[TS_COPIES] = 1; memset(W, 0, sizeof W);
    NativeLegacyDisplay d = {}; D = &d; d.copyUs = 1; coming.clear(); C.end = 60000; T = 1000; O = {}; buf.assign(THOR_SECOND_BYTES / 4u, 5u); panel.assign(THOR_BMEM_SIZE / 4u, 0u);
    static const thor_bmem_b7_io io = {ioSource, ioDst, ioClean, ioNow, ioSleep, nullptr, nullptr, nullptr, ioWait, ioEnter, ioLeave};
    thor_bmem_b7_loop(W, &io, 0);
    CHECK(O.blits == 1u && sy[TSY_BSEEN] == 1u && sy[TSY_BHOLD] == 1u && sy[TSY_BMAX] >= THOR_BMEM_B7_GATE_US && sy[TSY_BMAX] <= THOR_BMEM_B7_GATE_US + 3000u && sy[TSY_GATE] == 1u);
    // two real threads: never both inside
    memset((void *)&rec, 0, sizeof rec); sy[TSY_EXCL] = 1; static uint32_t inside, bad; inside = bad = 0;
    auto side = [sy](uint32_t me) {
        for (unsigned i = 0; i < 20000u;) {
            int o = 0; if (!thor_second_gate_enter(sy, me, 0, &o)) {std::this_thread::yield(); continue;}
            if (__atomic_fetch_add(&inside, 1u, __ATOMIC_SEQ_CST) || o) __atomic_fetch_add(&bad, 1u, __ATOMIC_SEQ_CST);
            __atomic_fetch_sub(&inside, 1u, __ATOMIC_SEQ_CST); thor_second_gate_leave(sy, me); ++i;
        }
    };
    std::thread a(side, 1u), b(side, 2u); a.join(); b.join(); CHECK(bad == 0u && sy[TSY_GATE] == 0u);
}
static void testStep() {
    CHECK(nls_fence_us(0) == 100000u && nls_fence_us(1) == 1000u && nls_fence_us(250) == 250000u && nls_fence_us(251) == 100000u && NLS_FENCE_MS == 40u && NLS_FENCE_DEFAULT == 1u);
    CHECK(NLS_POLL_US >= 200u && NLS_POLL_US <= 500u);
    nls_sync s = {}; int q[12] = {};
    nls_swap *e = nls_sync_new(&s, &q[0]); nls_fence_capture(e, NLS_FQ_BUSY, 5); CHECK(!e->captured); nls_fence_capture(e, NLS_FQ_KNOWN, 5); nls_fence_capture(e, NLS_FQ_KNOWN, 9); CHECK(e->target == 5u);
    CHECK(!nls_fence_step(e, 1, 1000, NLS_FQ_KNOWN, 9, 3, 100) && e->first == 2u && e->all == 6u && !nls_fence_step(e, 1, 1000, NLS_FQ_KNOWN, 9, 4, 900) && e->first == 2u && e->left == 1u);
    CHECK(nls_fence_step(e, 1, 1000, NLS_FQ_KNOWN, 9, 5, 1000) && !e->tmo && e->waited == 900u && e->left == 0u);
    CHECK(nls_sync_new(&s, &q[0]) == e && !e->captured && !e->done);   // a reused address starts over
    // captured at a look of its own: late, unless it settled first (T75)
    CHECK(!nls_fence_step(e, 1, 1000, NLS_FQ_KNOWN, 9, 3, 100) && e->captured && e->late); e = nls_sync_new_at(&s, &q[0], 50); CHECK(!nls_fence_step(e, 1, 1000, NLS_FQ_KNOWN, 9, 3, 100) && e->captured && !e->late);
    CHECK(nls_settle_left(e, 20) == 30u && nls_settle_left(e, 50) == 0u && nls_settle_left(e, 51) == 0u);
    for (int i = 1; i < 12; ++i) CHECK(nls_sync_new(&s, &q[i]) != nullptr);
    CHECK(nls_sync_find(&s, &q[11]) && nls_sync_find(&s, &q[4]) && !nls_sync_find(&s, &q[0])); nls_sync_clear(&s); CHECK(!nls_sync_find(&s, &q[11]));
}
// ---- wide stores: the T54 per-pixel loops, kept here as the reference
static uint32_t refPx(uint32_t p, unsigned kind) {
    if (kind == NLS_FMT_BGRA) return p;
    if (kind == NLS_FMT_RGBA) return (p & 0xff00ff00u) | (p & 0xffu) << 16 | ((p >> 16) & 0xffu);
    if (kind == NLS_FMT_L10R) return nls_full10(p & 0x3ffu) | nls_full10((p >> 10) & 0x3ffu) << 8 | nls_full10((p >> 20) & 0x3ffu) << 16 | ((p >> 30) * 0x55u) << 24;
    return nls_xr10(p & 0x3ffu) | nls_xr10((p >> 10) & 0x3ffu) << 8 | nls_xr10((p >> 20) & 0x3ffu) << 16 | 0xff000000u;
}
static void testWide() {
    static nls_lut lut; nls_lut_init(&lut);
    const uint32_t DW = 80, DH = 6, DS = 84, SS = 200, SH = 12;
    std::vector<uint32_t> src(SS * SH), a(DS * DH + 2), b(DS * DH + 2);
    uint32_t z = 1; for (auto &v : src) {z = z * 1664525u + 1013904223u; v = z ^ z >> 13;}
    unsigned cases = 0; bool same = true;
    for (unsigned kind : {NLS_FMT_BGRA, NLS_FMT_RGBA, NLS_FMT_L10R, NLS_FMT_W30R, NLS_FMT_B3A8}) for (uint32_t off = 0; off < 2; ++off) for (uint32_t dx = 0; dx < 4; ++dx)
        for (uint32_t w = 1; w <= DW - dx; ++w) for (uint32_t sx = 0; sx < 3; ++sx) {
            const uint32_t sr[4] = {sx, 1, w, 4}, dr[4] = {dx, 1, w, 4};
            for (auto &v : a) v = 0x5a5a5a5au;
            b = a;
            CHECK(nls_copy_rect(a.data() + off, DS * DH * 4u, DS * 4u, DW, DH, src.data(), src.size() * 4u, SS * 4u, sr, dr, kind, &lut) == (uint64_t)w * 4u);
            for (uint32_t y = 0; y < 4; ++y) for (uint32_t x = 0; x < w; ++x) b[off + (y + 1) * DS + dx + x] = refPx(src[(y + 1) * SS + sx + x], kind);
            same &= a == b; ++cases;
            if (kind == NLS_FMT_RGBA || kind == NLS_FMT_L10R) continue;
            const uint32_t ss[4] = {sx, 1, 1 + w * 7 % 190, 9};
            for (auto &v : a) v = 0x5a5a5a5au;
            b = a;
            CHECK(nls_blit_scaled(a.data() + off, DS * DH * 4u, DS * 4u, DW, DH, src.data(), src.size() * 4u, SS * 4u, ss, dr, kind, &lut) == (uint64_t)DW * DH);
            const uint64_t stX = ((uint64_t)ss[2] << 32) / w, stY = ((uint64_t)ss[3] << 32) / 4u;
            for (uint32_t y = 0; y < DH; ++y) for (uint32_t x = 0; x < DW; ++x) {
                uint32_t v = 0xff000000u;
                if (y >= 1 && y < 5 && x >= dx && x < dx + w)
                    v = refPx(src[(uint32_t)((((uint64_t)ss[1] << 32) + (stY >> 1) + stY * (y - 1)) >> 32) * SS + (uint32_t)((((uint64_t)ss[0] << 32) + (stX >> 1) + stX * (x - dx)) >> 32)], kind);
                b[off + y * DS + x] = v;
            }
            same &= a == b; ++cases;
        }
    CHECK(same); printf("wide stores: %u cases bit-identical to the per-pixel loops: %s\n", cases, same ? "yes" : "NO");
}
static void testRows() {
    CHECK(NLS_EV_GATE == THOR_SECOND_EV_GATE && NLS_EV_FENCE == THOR_SECOND_EV_FENCE && NLS_EV_CPU == THOR_SECOND_EV_CPU && NLS_EV_LATEST == THOR_SECOND_EV_LATEST && NLS_Q_WORDS == THOR_SECOND_RQ_WORDS);
    static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec);
    auto emit = [](void *ctx, const char *row, unsigned) {static_cast<std::string *>(ctx)->append(row).append("\n");};
    std::string out; thor_second_sync_rows(rec.sy_win, 0, emit, &out); CHECK(out.empty());
    const uint32_t f1[6] = {3, 0, 1, 5000, 8, 40000}, f2[6] = {2, 1, 4, 40100, 9, 40000}, f3[6] = {0, 0, 0, 0, 14, 40000};
    for (const uint32_t *f : {f1, f2, f3}) thor_second_sync_event(rec.sy, NLS_EV_FENCE, (uintptr_t)f, 0);
    thor_second_sync_event(rec.sy, NLS_EV_CPU, 9000ull | 2ull << 32 | 2ull << 40, 1); thor_second_sync_event(rec.sy, NLS_EV_CPU, 5000ull | 2ull << 32 | 7ull << 40, 1);
    thor_second_sync_event(rec.sy, NLS_EV_CPU, 2600ull | 7ull << 32 | 7ull << 40, 1); thor_second_sync_event(rec.sy, NLS_EV_CPU, 1ull | 200ull << 32 | 200ull << 40, 1);
    uint32_t q[24]; for (unsigned i = 0; i < 24; ++i) q[i] = 100u + i;
    thor_second_sync_event(rec.sy, NLS_EV_LATEST, (uintptr_t)q, 0); q[3] = 7; thor_second_sync_event(rec.sy, NLS_EV_LATEST, (uintptr_t)q, 0);
    rec.sy[TSY_EXCL] = 1; rec.sy[TSY_CHOLD] = 2; rec.sy[TSY_CSUM] = 3000; rec.sy[TSY_CMAX] = 2000; rec.sy[TSY_BHOLD] = 1; rec.sy[TSY_BSUM] = 700; rec.sy[TSY_BMAX] = 700; rec.sy[TSY_CSEEN] = 1;
    const volatile uint32_t j[8] = {50, 40, 30, 20, 10, 1, 0, 0};
    thor_second_sync_close(rec.sy, rec.sy_prev, rec.sy_win, j); thor_second_sync_rows(rec.sy_win, 4, emit, &out);
    const std::string want = "[thor pace] F w=4 n=3 out=2 left=1 any=2 wait=15033/40100 tmo=1 unk=1 late=1 on=1 lim=40000\n[thor pace] G w=4 avoid=2 seen=1 copy=2/1500/2000 blit=1/700/700 excl=1\n"
        "[thor pace] C w=4 mv=1 c2=2/7000/9000 c7=1/2600/2600\n[thor pace] R w=4 n=2 v=101 k=102 src=7,104,105,106 dst=107,108,109,110 dv=116 dc=117 d=119,120,121,122\n"
        "[thor pace] J w=4 jobs=50 st=40 gt8=30 gt16=20 gt33=10 gt100=1\n";
    CHECK(out == want); if (out != want) printf("%s", out.c_str());
    // the next window: differences only, maxima started over, levels kept
    out.clear(); thor_second_sync_close(rec.sy, rec.sy_prev, rec.sy_win, j); thor_second_sync_rows(rec.sy_win, 5, emit, &out);
    CHECK(out.find("F w=5 n=0 out=0 left=0 any=0 wait=0/0 tmo=0 unk=0 late=0 on=1 lim=40000\n") != std::string::npos && out.find("G w=5 avoid=0 seen=0 copy=0/0/0 blit=0/0/0 excl=1\n") != std::string::npos &&
          out.find("C w=5 mv=0\n") != std::string::npos && out.find("src=7,104") != std::string::npos && out.find("jobs=0 st=0 gt8=0") != std::string::npos);
    volatile uint32_t big[TSY_WORDS]; for (auto &v : big) v = ~0u;
    out.clear(); thor_second_sync_rows(big, ~0u, emit, &out); size_t worst = 0, at = 0;
    for (size_t e; (e = out.find('\n', at)) != std::string::npos; at = e + 1) worst = e - at > worst ? e - at : worst;
    printf("rows: worst %zu characters (limit 240)\n", worst); CHECK(worst < 239u);
}
// ---- T74: the limit at run time and the counters, both sysctl handlers cut out of ThorSecond.cpp
#undef SYSCTL_OUT
#undef SYSCTL_HANDLER_ARGS
#undef OID_AUTO
#undef CTLTYPE_INT
#undef CTLTYPE_STRING
#undef CTLFLAG_RD
#undef CTLFLAG_WR
#undef CTLFLAG_RW
#undef CTLFLAG_ANYBODY
#undef CTLFLAG_LOCKED
#undef CTLFLAG_OID2
#undef SYSCTL_OID_VERSION
namespace knl {
// XNU bsd/sys/sysctl.h values; the root check for a kind without CTLFLAG_ANYBODY is sysctl_root's (kern_newsysctl.c)
enum : unsigned {CTLTYPE_INT = 2, CTLTYPE_STRING = 3, CTLFLAG_RD = 0x80000000u, CTLFLAG_WR = 0x40000000u, CTLFLAG_RW = 0xc0000000u, CTLFLAG_ANYBODY = 0x10000000u,
                 CTLFLAG_LOCKED = 0x00800000u, CTLFLAG_OID2 = 0x00400000u};
enum {OID_AUTO = -1, SYSCTL_OID_VERSION = 1};
struct sysctl_req {char *oldptr; size_t oldlen, oldidx; const void *newptr; size_t newlen;};
struct sysctl_oid_list {int unused;};
struct sysctl_oid {
    sysctl_oid_list *oid_parent; int oid_number, oid_kind; const char *oid_name; int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *);
    const char *oid_fmt, *oid_descr; int oid_version; int oid_arg2;
};
static sysctl_oid_list sysctl__kern_children;
static std::vector<sysctl_oid *> oids;
static void sysctl_register_oid(sysctl_oid *o) {oids.push_back(o);}
static int SYSCTL_OUT(sysctl_req *r, const void *p, size_t n) {
    if (r->oldptr) {if (r->oldlen - r->oldidx < n) return ENOMEM; memcpy(r->oldptr + r->oldidx, p, n);}
    r->oldidx += n; return 0;
}
static int sysctl_handle_int(sysctl_oid *, int *v, int, sysctl_req *r) {   // sysctl_io_number for an int, the 8-byte down-conversion included
    if (const int e = SYSCTL_OUT(r, v, sizeof *v)) return e;
    if (!r->newptr) return 0;
    if (r->newlen == 8) {long long b; memcpy(&b, r->newptr, 8); if (b != (int)b) return ERANGE; *v = (int)b; return 0;}
    if (r->newlen < 4) return EINVAL;
    memcpy(v, r->newptr, 4); return 0;
}
static bool noMemory;
static void *IOMallocZero(size_t n) {return noMemory ? nullptr : calloc(1, n);}
static thor_second_rec *native_thor_second;
static uint32_t upMs;
static uint32_t nowMs() {return upMs;}
#define TS_STR(lit) (lit)
#include "second-sysctl.inc"
}  // namespace knl
static int sysWrite(knl::sysctl_oid *o, const void *p, size_t n) {knl::sysctl_req r = {nullptr, 0, 0, p, n}; return o->oid_handler(o, nullptr, o->oid_arg2, &r);}
static int sysSet(knl::sysctl_oid *o, int v) {return sysWrite(o, &v, sizeof v);}
static int sysGet(knl::sysctl_oid *o) {int v = -1; knl::sysctl_req r = {reinterpret_cast<char *>(&v), sizeof v, 0, nullptr, 0}; CHECK(!o->oid_handler(o, nullptr, o->oid_arg2, &r) && r.oldidx == 4u); return v;}
static std::string sysText(knl::sysctl_oid *o) {
    char b[1024]; memset(b, 'x', sizeof b); knl::sysctl_req r = {b, sizeof b, 0, nullptr, 0};
    CHECK(!o->oid_handler(o, nullptr, 0, &r) && r.oldidx > 0u && b[r.oldidx - 1u] == 0 && strlen(b) + 1u == r.oldidx); return b;
}
static bool within(uint32_t v, uint32_t ms) {return v >= ms * 1000u && v <= ms * 1000u + 2u * NLS_POLL_US;}
static void testLimit() {
    CHECK(NLS_EV_LIMIT == THOR_SECOND_EV_LIMIT && THOR_SECOND_LIM_MAX == NLS_FENCE_MS_MAX);
    // the start value: 100, the argument, an argument out of range; nothing is registered when no fence timer reported one
    static thor_second_rec rec;
    for (const int arg : {-1, 0, 1, 100, 250, 251}) {
        memset((void *)&rec, 0, sizeof rec); R = &rec; knl::oids.clear(); args(-1, arg);
        knl::native_thor_second = &rec; knl::registerSysctls(&rec); CHECK(knl::oids.empty());
        NativeLegacyDisplay d = {}; d.startSecondWait(); knl::registerSysctls(&rec); CHECK(knl::oids.size() == 4u);
        CHECK(sysGet(knl::oids[0]) == (arg >= 1 && arg <= 250 ? arg : 100)); d.stopSecondKick(); free(d.secondSync);
    }
    args(-1, -1);
    knl::sysctl_oid *const ms = knl::oids[0], *const live = knl::oids[1];
    knl::oids.clear(); knl::noMemory = true; knl::registerSysctls(&rec); CHECK(knl::oids.empty()); knl::noMemory = false;
    CHECK(!strcmp(ms->oid_name, "thor_fence_ms") && !strcmp(ms->oid_fmt, "I") && !strcmp(live->oid_name, "thor_second") && !strcmp(live->oid_fmt, "A"));
    CHECK((unsigned)ms->oid_kind == (knl::CTLTYPE_INT | knl::CTLFLAG_RW | knl::CTLFLAG_LOCKED | knl::CTLFLAG_OID2));       // writable by root only
    CHECK((unsigned)live->oid_kind == (knl::CTLTYPE_STRING | knl::CTLFLAG_RD | knl::CTLFLAG_LOCKED | knl::CTLFLAG_OID2));  // nobody writes
    for (auto *o : {ms, live}) CHECK(o->oid_parent == &knl::sysctl__kern_children && o->oid_number == knl::OID_AUTO && o->oid_version == knl::SYSCTL_OID_VERSION && o->oid_descr && *o->oid_descr);
    // every accepted value reads back; every other value or size is EINVAL and changes nothing
    for (int v = -3; v <= 260; ++v) {
        CHECK(sysSet(ms, 77) == 0); const int e = sysSet(ms, v), want = v >= 1 && v <= 250 ? v : 77;
        CHECK(e == (want == v ? 0 : EINVAL) && sysGet(ms) == want && rec.sy[TSY_SET] == (uint32_t)want * 1000u);
    }
    for (const int v : {0x7fffffff, (int)0x80000000, 4294968, 65536 + 40, 1000}) CHECK(sysSet(ms, v) == EINVAL && sysGet(ms) == 77);
    const long long wide = 50, big = 1ll << 32 | 50; const char c = 50;
    CHECK(sysWrite(ms, &wide, 8) == EINVAL && sysWrite(ms, &big, 8) == EINVAL && sysWrite(ms, &c, 1) == EINVAL && sysWrite(ms, &c, 0) == EINVAL && sysGet(ms) == 77);
    CHECK(sysSet(live, 1) == EPERM);
    knl::native_thor_second = nullptr; CHECK(sysSet(ms, 50) == ENOENT && sysSet(live, 1) == EPERM); {knl::sysctl_req r = {}; CHECK(live->oid_handler(live, nullptr, 0, &r) == ENOENT);} knl::native_thor_second = &rec;
    {knl::sysctl_req r = {}; CHECK(!live->oid_handler(live, nullptr, 0, &r) && r.oldidx > 100u); char s[8]; r = {s, sizeof s, 0, nullptr, 0}; CHECK(live->oid_handler(live, nullptr, 0, &r) == ENOMEM);}

    // T75: the two switches: root only, 0 at the start, range, size, each its own word
    knl::oids.clear(); knl::registerSysctls(&rec); CHECK(knl::oids.size() == 4u);
    knl::sysctl_oid *const st = knl::oids[2], *const rc = knl::oids[3];
    CHECK(!strcmp(st->oid_name, "thor_settle_ms") && !strcmp(rc->oid_name, "thor_recheck") && sysGet(st) == 0 && sysGet(rc) == 0);
    for (auto *o : {st, rc}) {
        CHECK((unsigned)o->oid_kind == (knl::CTLTYPE_INT | knl::CTLFLAG_RW | knl::CTLFLAG_LOCKED | knl::CTLFLAG_OID2) && !strcmp(o->oid_fmt, "I") && o->oid_parent == &knl::sysctl__kern_children && o->oid_number == knl::OID_AUTO && o->oid_version == knl::SYSCTL_OID_VERSION);
        const int max = o == st ? 80 : 1; knl::sysctl_oid *const other = o == st ? rc : st; CHECK(sysSet(other, 1) == 0);
        for (int v = -2; v <= 90; ++v) {CHECK(sysSet(o, max) == 0); const bool in = v >= 0 && v <= max; CHECK(sysSet(o, v) == (in ? 0 : EINVAL) && sysGet(o) == (in ? v : max) && sysGet(other) == 1);}
        for (const int v : {0x7fffffff, (int)0x80000000, 65536, 256}) CHECK(sysSet(o, v) == EINVAL);
        CHECK(sysSet(o, 0) == 0 && sysSet(other, 0) == 0 && sysWrite(o, &wide, 8) == EINVAL && sysWrite(o, &c, 1) == EINVAL && sysGet(o) == 0);
        knl::native_thor_second = nullptr; CHECK(sysSet(o, 1) == ENOENT); knl::native_thor_second = &rec;
    }
    CHECK(sysGet(ms) == 77 && !thor_second_switch_set(rec.sy, TSY_EXCL, 1) && !thor_second_switch_set(rec.sy, TSY_CHG, 1));
    {uint32_t p[2] = {9, 9}; CHECK(thor_second_switch_set(rec.sy, TSY_SETTLE, 80)); thor_second_sync_event(rec.sy, THOR_SECOND_EV_PROBE, (uintptr_t)p, 0); CHECK(p[0] == 80000u && p[1] == 0u);
     CHECK(thor_second_switch_set(rec.sy, TSY_RECHECK, 1) && thor_second_switch_set(rec.sy, TSY_SETTLE, 0)); thor_second_sync_event(rec.sy, THOR_SECOND_EV_PROBE, (uintptr_t)p, 0); CHECK(p[0] == 0u && p[1] == 1u);}

    // a change in the middle of a wait: that wait keeps its limit, the next swap has the new one (GPU 300 ms, a swap every 330 ms)
    Cfg slow = {1, 1, 330000, 300000, 9000, 1200000, 3, 0, 3, false, false, 0, 0};
    args(-1, 40); const Out same = run(slow); CHECK(same.waits.size() == 3u); for (const uint32_t w : same.waits) CHECK(within(w, 40));
    slow.limitAt = 30000; slow.limitMs = 100; const Out up = run(slow);
    CHECK(up.waits.size() == 3u && within(up.waits[0], 40) && within(up.waits[1], 100) && within(up.waits[2], 100) && up.win[TSY_LIM] == 100000u && up.win[TSY_TMO] == 3u && up.win[TSY_WTOP] == up.win[TSY_LTOP]);
    args(-1, 100); slow.limitMs = 10; const Out down = run(slow); args(-1, -1);
    CHECK(down.waits.size() == 3u && within(down.waits[0], 100) && within(down.waits[1], 10) && within(down.waits[2], 10) && within(down.win[TSY_WTOP], 100) && within(down.win[TSY_LTOP], 10));
    // a swap whose fence passes inside the longer limit is copied whole
    args(-1, 40); slow.gpuUs = 70000; slow.limitMs = 100; const Out ok = run(slow); args(-1, -1); CHECK(ok.win[TSY_LEFT] == 1u && ok.win[TSY_TMO] == 1u && ok.win[TSY_OUT] == 3u);
    // a board that does not know the event: the argument's limit
    {
        gpuGone = false; busyEvery = 0; jobs.assign(1, Job{0, 1000000}); T = 5000; R = &rec; memset((void *)&rec, 0, sizeof rec); boardKnows = false; args(-1, 60);
        NativeLegacyDisplay d = {}; d.startSecondWait(); OriginalLegacySwapRequest q = {}; CHECK(!d.readySecond(&q, true)); T += 59900; CHECK(!d.readySecond(&q, true)); T += 100; CHECK(d.readySecond(&q, true));
        CHECK(rec.sy[TSY_SET] == 0u); boardKnows = true; args(-1, -1); d.stopSecondKick(); free(d.secondSync);
    }
    waitsOut = nullptr;
}
static void testLive() {
    static thor_second_rec rec; memset((void *)&rec, 0, sizeof rec); knl::native_thor_second = &rec; knl::oids.clear();
    volatile uint32_t *const sy = rec.sy; uint32_t start = 40000;
    thor_second_sync_event(sy, THOR_SECOND_EV_LIMIT, (uintptr_t)&start, 1); knl::registerSysctls(&rec); knl::sysctl_oid *const live = knl::oids[1]; knl::upMs = 7;
    CHECK(sysText(live) == "v1 up=7 lim=40 used=0 n=0 out=0 left=0 tmo=0 unk=0 late=0 any=0 wsum=0 wmax=0 lmax=0 avoid=0 seen=0 blit=0 mode=0 ref=0 fail=0 canc=0 k0=0 k6=0 ko=0 dirty=0 miss=0 on=0 excl=0 chg=0 chgb=0 adv=0 settle=0 recheck=0 rn=0 rx=0 au=0 hus=0");
    // every field its own number
    const uint32_t f1[6] = {3, 0, 1, 5000, 8, 40000}, f2[6] = {2, 1, 4, 40100, 9, 40000}, f3[6] = {0, 0, 0, 0, 14, 100000}, f4[6] = {0, 0, 0, 600, 8, 100000}, f5[6] = {0, 0, 0, 200, 8, 100000};
    for (const uint32_t *f : {f1, f2, f3, f4, f5}) thor_second_sync_event(sy, NLS_EV_FENCE, (uintptr_t)f, 0);
    CHECK(thor_second_lim_set(sy, 100)); sy[TSY_CHOLD] = 9; sy[TSY_BHOLD] = 4; sy[TSY_CSEEN] = 2; sy[TSY_BSEEN] = 1; sy[TSY_BLITS] = 21; sy[TSY_MODE] = 22; sy[TSY_EXCL] = 1;
    CHECK(thor_second_switch_set(sy, TSY_SETTLE, 40) && thor_second_switch_set(sy, TSY_RECHECK, 1));
    for (const uint32_t a : {0u, 0x81u | 2u << 8, 0x07u | 4u << 8, 0x10u, 0u, 2u << 8, 0xffu | 1u << 8, 1u << 8, 1u << 8}) thor_second_sync_event(sy, THOR_SECOND_EV_RECHECK, a, 100);   // 6 looks, 3 changed (2 + 3 + 1 bands), 3 without
    rec.k[TS_VAL_REF] = 23; rec.k[TS_FAIL_N] = 24; rec.k[TS_CANCEL] = 25; rec.ld[TSL_K0] = 26; rec.ld[TSL_K6] = 27; rec.ld[TSL_KO] = 28; rec.ld[TSL_DIRTY] = 29; rec.ld[TSL_MISS] = 30; knl::upMs = 412345;
    const std::string want = "v1 up=412345 lim=100 used=100 n=5 out=2 left=1 tmo=1 unk=1 late=1 any=2 wsum=45900 wmax=40100 lmax=600 avoid=10 seen=3 blit=21 mode=22 ref=23 fail=24 canc=25 k0=26 k6=27 ko=28 dirty=29 miss=30 on=1 excl=1 chg=3 chgb=6 adv=1 settle=40 recheck=1 rn=6 rx=3 au=1 hus=900";
    CHECK(sysText(live) == want); if (sysText(live) != want) printf("%s\n", sysText(live).c_str());
    // a log window that closes in between changes none of them
    thor_second_sync_close(sy, rec.sy_prev, rec.sy_win, nullptr); thor_second_sync_close(sy, rec.sy_prev, rec.sy_win, nullptr); CHECK(sysText(live) == want && sy[TSY_WMAX] == 0u);
    // wrap: the difference of two reads is right, and the row still fits
    uint32_t a[THOR_SECOND_LIVE_WORDS], b[THOR_SECOND_LIVE_WORDS];
    for (const unsigned i : {TSY_N, TSY_OUT, TSY_WSUM, TSY_CHOLD, TSY_CSEEN, TSY_BLITS}) sy[i] = 0xffffffffu;
    sy[TSY_CSEEN] = 0xfffffff0u; sy[TSY_BHOLD] = 0; sy[TSY_BSEEN] = 0; thor_second_live(&rec, 0xfffffff0u, a);
    for (unsigned i = 0; i < 3; ++i) thor_second_sync_event(sy, NLS_EV_FENCE, (uintptr_t)f1, 0);
    for (unsigned i = 0; i < 2; ++i) {CHECK(thor_second_gate_try(sy, THOR_SECOND_IN_BLIT, TSY_BHOLD, TSY_BMAX, 0, 0)); CHECK(!thor_second_gate_try(sy, THOR_SECOND_IN_COPY, TSY_CHOLD, TSY_CMAX, 0, 0)); thor_second_gate_leave(sy, THOR_SECOND_IN_BLIT);}
    thor_second_live(&rec, 0x10u, b);
    CHECK(b[0] - a[0] == 0x20u && b[3] - a[3] == 3u && b[4] - a[4] == 3u && b[10] - a[10] == 15000u && a[13] == 15u && b[13] == 17u && b[14] == a[14] && b[15] - a[15] == 2u && b[3] == 2u);
    CHECK(thor_second_gate_try(sy, THOR_SECOND_IN_COPY, TSY_CHOLD, TSY_CMAX, 0, 0) && sy[TSY_BLITS] == 1u); thor_second_gate_leave(sy, THOR_SECOND_IN_COPY);   // a copy is no blit
    {volatile uint32_t none[TSY_WORDS] = {}; uint32_t us = 60000; thor_second_sync_event(none, THOR_SECOND_EV_LIMIT, (uintptr_t)&us, 0); CHECK(us == 60000u);}   // no limit kept: the caller's stands
    // hold is counted at the first refusal, seen only at the entry: never a negative (huge) avoid
    sy[TSY_CHOLD] = 1; sy[TSY_BHOLD] = 0; sy[TSY_CSEEN] = 2; sy[TSY_BSEEN] = 0; thor_second_live(&rec, 0, b); CHECK(b[13] == 0u);
    for (unsigned i = 0; i < TSY_WORDS; ++i) sy[i] = ~0u;
    for (unsigned i = 0; i < THOR_SECOND_WORDS; ++i) rec.k[i] = ~0u;
    for (unsigned i = 0; i < TSL_WORDS; ++i) rec.ld[i] = ~0u;
    knl::upMs = ~0u; const std::string worst = sysText(live); printf("kern.thor_second: worst %zu characters (buffer %u)\n", worst.size(), THOR_SECOND_LIVE_CAP); CHECK(worst.size() + 40u < THOR_SECOND_LIVE_CAP);
    // mode: the plan, the source's size or the destination changed; not the first request, not the source's position, not the dirty region
    memset((void *)&rec, 0, sizeof rec); uint32_t q[THOR_SECOND_RQ_WORDS] = {}; q[TSR_KIND] = 1; q[TSR_R0 + 2] = q[TSR_R1 + 2] = 1240; q[TSR_R0 + 3] = q[TSR_R1 + 3] = 1080;
    auto ask = [&](uint32_t n) {thor_second_sync_event(sy, NLS_EV_LATEST, (uintptr_t)q, 0); CHECK(sy[TSY_MODE] == n);};
    ask(0); ask(0); q[TSR_R0] = 5; q[TSR_R0 + 1] = 6; q[TSR_D] = 9; q[TSR_DIRTY] = 1; q[TSR_OPT] = 3; ask(0);
    q[TSR_KIND] = 2; ask(1); ask(1); q[TSR_R0 + 2] = 1600; ask(2); q[TSR_R0 + 3] = 1394; ask(3);
    uint32_t n = 3; for (unsigned i = 0; i < 4; ++i) {q[TSR_R1 + i] += 1; ask(++n); ask(n);}
}
int main() {
    testStep(); testWide(); testRows(); testGate(); testOrder(); testLateJob(); testHold(); testBands(); testLimit(); testLive();
    printf("thor-sync: %ld checks, %ld failures\n%s\n", checks, failures, failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
