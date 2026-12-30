// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the top display's fence wait: swap, two GPU rings, copy and switch on one clock. Built and run by tools/thor-top-test.py, which
// cuts the driver's own methods (startTopWait .. stopTopWait, secondFences) out of NativeLegacyDisplay.cpp into top-methods.inc. The switch and
// the counters are ThorTop.cpp itself. Models: the family's queue, kickOnce around its readyTop / topCopied calls, the GPU.
#include <cerrno>
#include <cstdint>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
static long checks, failures;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL line %d: %s\n", __LINE__, #c); ++failures;}} while (0)
static uint64_t T;   // us
static uint64_t mach_absolute_time() {return T;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000u;}
static unsigned gTurn = 3;
static int PE_parse_boot_argn(const char *n, void *v, int) {if (strcmp(n, "sheng-fb-rotate")) return 0; memcpy(v, &gTurn, 4); return 1;}
static bool noMemory;
static void *IOMallocZero(size_t n) {return noMemory ? nullptr : calloc(1, n);}
static int liveBlocks;
static void *IOMalloc(size_t n) {if (noMemory) return nullptr; ++liveBlocks; return malloc(n);}
static void IOFree(void *p, size_t) {--liveBlocks; free(p);}
#define bzero(p, n) memset(p, 0, n)

// ---- sysctl, as bsd/kern/kern_newsysctl.c behaves for these two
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
static uint32_t gTurnState = 3;
extern "C" uint32_t native_gop_gpu_turn_state(void) {return gTurnState;}   // the presenter: NativeGOPWire.h NGP_TURN_*
#include "NativeLegacyTop.h"
static int setMs(int ms, size_t len = 4) {sysctl_req r{&ms, len, {}}; return oids[0]->oid_handler(oids[0], nullptr, 0, &r);}
static int getMs() {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[0]->oid_handler(oids[0], nullptr, 0, &r)); int v; memcpy(&v, r.out.data(), 4); return v;}
static std::string row() {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[1]->oid_handler(oids[1], nullptr, 0, &r)); CHECK(r.out.size() && !r.out.back()); return r.out.c_str();}
static unsigned long long field(const char *k) {const std::string s = row(), key = std::string(" ") + k + "="; const size_t at = s.find(key); CHECK(at != std::string::npos);
    return at == std::string::npos ? 0 : strtoull(s.c_str() + at + key.size(), nullptr, 10);}

// ---- the GPU: one numbering for two rings, each in order, the retired value the newest with nothing older outstanding (fenceProgress)
struct Job {uint64_t from, to; int ring;};
static std::vector<Job> jobs; static bool gpuGone; static uint64_t busyFrom, busyTo; static unsigned looks;
static const uint32_t BASE = 0xfffffff8u;   // the numbers wrap early in every run
static bool fencesDetail(uint32_t *s, uint32_t *r, uint32_t *d) {
    ++looks; d[2] = 3;
    if (gpuGone) return false;
    if (T >= busyFrom && T < busyTo) {d[2] = 1; return false;}
    uint32_t n = BASE, done = BASE; bool open = false;
    for (const Job &j : jobs) if (j.from <= T) {++n; if (j.to > T) open = true; if (!open) done = n;}
    *s = n; *r = done; d[2] = 2; return true;
}
static bool (*fencesPtr)(uint32_t *, uint32_t *, uint32_t *) = fencesDetail;
#define native_adreno_fences_detail (*fencesPtr)

// ---- IOKit stand-ins
typedef int IOReturn; enum {kIOReturnSuccess = 0};
struct OSObject {};
struct OriginalLegacySwapRequest {int gpuJob;};   // the frame's own job, -1 none
static bool addFails; static int liveTimers;
struct IOTimerEventSource {
    typedef void (*Action)(OSObject *, IOTimerEventSource *);
    OSObject *owner; Action action; uint64_t at; bool added;
    static IOTimerEventSource *timerEventSource(OSObject *o, Action a) {++liveTimers; return new IOTimerEventSource{o, a, 0, false};}
    void setTimeoutUS(uint32_t us) {CHECK(added && us); at = T + us;}
    void cancelTimeout() {at = 0;}
};
#define OSSafeReleaseNULL(p) do {if (p) {--liveTimers; delete (p); (p) = nullptr;}} while (0)
static int gate;   // the work loop's gate is held
struct IOWorkLoop {
    int addEventSource(IOTimerEventSource *t) {if (addFails) return 1; t->added = true; return 0;}
    void removeEventSource(IOTimerEventSource *t) {t->added = false;}
    typedef IOReturn (*Action)(OSObject *, void *, void *, void *, void *);
    unsigned actions = 0;
    IOReturn runAction(Action f, OSObject *o, void *a, void *b, void *c, void *d) {++actions; T += hold; hold = 0; ++gate; const IOReturn r = f(o, a, b, c, d); --gate; return r;}
    uint64_t hold = 0;   // the next caller waits this long for the gate
};
static unsigned rotateMode() {return gTurn;}
static bool boardKnows = true;
static std::string trace;
static void put(char c, const void *r = nullptr);
static void topObserved(unsigned event, uint64_t a, uint64_t b) {
    if (!boardKnows) return;
    if (event == NLT_EV_WAIT) put('w'); else if (event == NLT_EV_DROP) put('d');
    native_legacy_top_observed(event, a, b);
}
struct NativeLegacyDisplay : OSObject {
    bool primary = true, transferred = false, kicking = false, rekick = false, copyFails = false;
    IOWorkLoop loop; IOWorkLoop *getWorkLoop() {return &loop;}
    static uint64_t nowUs() {return T;}
    std::vector<const OriginalLegacySwapRequest *> queue, valid;
    const OriginalLegacySwapRequest *pendingSwapRequest() const {CHECK(gate); return queue.empty() ? nullptr : queue.front();}
    bool isValidated(const OriginalLegacySwapRequest *r) const {for (auto *v : valid) if (v == r) return true; return false;}
    unsigned copies = 0, unfinished = 0, kicks = 0; uint64_t copyUs = 1500;
    std::vector<uint64_t> copyAt;
    void kickSwapQueue() {
        CHECK(gate);
        if (kicking) {rekick = true; return;}
        kicking = true;
        do {rekick = false; kickOnce();} while (rekick && !transferred);
        kicking = false;
    }
    void kickOnce() {
        ++kicks;
        if (transferred) return;
        const OriginalLegacySwapRequest *r = pendingSwapRequest();
        if (!r || !isValidated(r)) return;
        put('k', r);
        if (!readyTop(r)) return;
        put('c', r); copyAt.push_back(T);
        const uint64_t began = T; T += copyUs;
        if (copyFails) {copyFails = false; return;}
        if (r->gpuJob >= 0 && jobs[size_t(r->gpuJob)].to > began) ++unfinished;
        ++copies; transferred = true;
        topCopied(r);
        queue.erase(queue.begin()); for (size_t i = 0; i < valid.size(); ++i) if (valid[i] == r) {valid.erase(valid.begin() + long(i)); break;}
        put('r', r); transferred = false; kickSwapQueue();
    }
    void arrive(const OriginalLegacySwapRequest *r) {   // validateSwap outside the gate, then the family's queue and kick inside it
        CHECK(!gate); if (!isValidated(r)) valid.push_back(r);
        captureTop(r);
        ++gate; queue.push_back(r); put('a', r); kickSwapQueue(); --gate;
    }
    void topArrive(const OriginalLegacySwapRequest *) {}   // the timeline: ThorTopTimeTests.cpp
#include "top-methods.inc"
};
[[maybe_unused]] static NativeLegacyDisplay *D; static std::vector<OriginalLegacySwapRequest> *R;
static void put(char c, const void *r) {char b[40]; snprintf(b, sizeof b, "%c%d@%llu ", c, r ? int(static_cast<const OriginalLegacySwapRequest *>(r) - R->data()) : -1, (unsigned long long)T); trace += b;}
struct Bench {
    NativeLegacyDisplay d; std::vector<OriginalLegacySwapRequest> r{8, {-1}};
    explicit Bench(int ms, bool made = true) {
        T = 1000000; jobs.clear(); gpuGone = false; busyFrom = busyTo = 0; looks = 0; trace.clear(); D = &d; R = &r;
        memset(static_cast<void *>(&gState->rec), 0, sizeof gState->rec); CHECK(!setMs(ms));
        d.topSync = nullptr; d.topWaitTimer = nullptr; d.topWaiting = nullptr; d.topUsed = 0;
        if (made) d.startTopWait();
    }
    ~Bench() {
        ++gate; d.cancelTop(); --gate; d.stopTopWait(); CHECK(!d.topWaitTimer && !d.topWaiting);
        CHECK(field("waits") == ended() && field("copies") == d.copies * (d.topSync ? 1u : 0u));
        if (d.topSync) IOFree(d.topSync, sizeof(nls_sync));
        CHECK(!liveTimers && !liveBlocks);
    }
    unsigned waitedUnk = 0;
    unsigned long long ended() {return field("pass") + field("tmo") + waitedUnk + field("cut") + field("drop");}
    void job(uint64_t len, int ring = 0, uint64_t delay = 0) {uint64_t from = T + delay; for (const Job &j : jobs) if (j.ring == ring && j.to > from) from = j.to; jobs.push_back({T + delay, from + len, ring});}
    void swap(int i, uint64_t gpu, int ring = 0) {job(gpu, ring); r[size_t(i)].gpuJob = int(jobs.size()) - 1; d.arrive(&r[size_t(i)]);}
    void go(uint64_t us) {
        const uint64_t end = T + us;
        while (d.topWaitTimer && d.topWaitTimer->at && d.topWaitTimer->at <= end) {
            IOTimerEventSource *t = d.topWaitTimer; if (t->at > T) T = t->at;
            t->at = 0; ++gate; t->action(t->owner, t); --gate;
        }
        if (end > T) T = end;
    }
    bool idle() {return !d.topWaiting && (!d.topWaitTimer || !d.topWaitTimer->at);}
    unsigned held() {unsigned n = 0; for (auto &e : d.topSync->e) n += e.req != nullptr; return n;}
};
static std::string busyRun(int ms, bool made, bool board) {   // 40 frames, some two deep, addresses reused
    boardKnows = board; Bench b(ms, made); uint32_t x = 7;
    for (int i = 0; i < 40; ++i) {x = x * 1103515245u + 12345u; b.swap(i % 3, x >> 16 & 0x3fff, x >> 30 & 1); b.go(i % 5 ? 9000 + (x >> 8 & 0xfff) : 100);}
    b.go(400000); boardKnows = true;
    CHECK(b.d.copies == 40u && b.d.queue.empty());
    if (!ms) {CHECK(!looks && !b.d.loop.actions && b.d.unfinished > 10u && !field("waits") && !field("ready") && !field("wsum"));}
    if (ms == 250) {CHECK(!b.d.unfinished && field("waits") > 10u && !field("tmo") && field("ready") + field("pass") == 40u && b.held() == 0u && b.d.kicks < 40u * 4u);}
    if (!board) memset(static_cast<void *>(&gState->rec), 0, sizeof gState->rec), b.d.copies = 0;
    return trace;
}
int main() {
    // ---- the probe
    thor_top_probe(9); CHECK(!gState); gTurn = 0; thor_top_probe(10); CHECK(!gState); gTurn = 2; thor_top_probe(10); CHECK(!gState);
    gTurn = 3; noMemory = true; thor_top_probe(10); CHECK(!gState && oids.empty()); noMemory = false;
    {uint32_t us = 0; native_legacy_top_observed(NLT_EV_LIMIT, reinterpret_cast<uintptr_t>(&us), 0); CHECK(!us);}   // no record: off
    gTurn = 1; thor_top_probe(10); CHECK(gState); gTurn = 3; State *const first = gState; thor_top_probe(10); CHECK(gState == first && oids.size() == 9u);
    CHECK(!strcmp(oids[0]->oid_name, "thor_top_fence_ms") && !strcmp(oids[1]->oid_name, "thor_top") && !strcmp(oids[0]->oid_fmt, "I") && !strcmp(oids[1]->oid_fmt, "A"));
    for (auto *o : oids) CHECK(o->oid_parent == &sysctl__kern_children && o->oid_number == OID_AUTO && o->oid_version == SYSCTL_OID_VERSION && o->oid_descr && (o->oid_kind & CTLFLAG_OID2) && (o->oid_kind & CTLFLAG_LOCKED));
    CHECK((oids[0]->oid_kind & int(CTLFLAG_WR)) && !(oids[1]->oid_kind & int(CTLFLAG_WR)));
    // ---- the switch: 40 ms at the start, 0..250, one int
    CHECK(getMs() == 40 && gState->rec.w[TTP_LIM] == 40000u); {uint32_t us = 0; native_legacy_top_observed(NLT_EV_LIMIT, reinterpret_cast<uintptr_t>(&us), 0); CHECK(us == 40000u);}
    for (int v : {1, 2, 40, 249, 250, 0}) CHECK(setMs(v) == 0 && getMs() == v && gState->rec.w[TTP_LIM] == uint32_t(v) * 1000u);
    CHECK(!setMs(40)); for (int v : {-1, 251, 1000, -2147483647 - 1, 2147483647}) CHECK(setMs(v) == EINVAL && getMs() == 40);
    CHECK(setMs(7, 8) == EINVAL && setMs(7, 1) == EINVAL && getMs() == 40 && !setMs(0));
    {int v = 1; sysctl_req q{&v, 4, {}}; CHECK(oids[1]->oid_handler(oids[1], nullptr, 0, &q) == EPERM && q.out.empty());}
    CHECK(THOR_TOP_EV_LIMIT == NLT_EV_LIMIT && THOR_TOP_EV_SWAP == NLT_EV_SWAP && THOR_TOP_EV_WAIT == NLT_EV_WAIT && THOR_TOP_EV_FENCE == NLT_EV_FENCE && THOR_TOP_EV_DROP == NLT_EV_DROP &&
          THOR_TOP_EV_COPY == NLT_EV_COPY && THOR_TOP_B_WAITED == NLT_B_WAITED && THOR_TOP_B_CUT == NLT_B_CUT && THOR_TOP_F_WAITED == NLS_F_WAITED && THOR_TOP_F_FLAGS == NLS_F_FLAGS && THOR_TOP_LIM_MAX == NLS_FENCE_MS_MAX);
    CHECK(nlt_limit(0) == 0 && nlt_limit(1000) == 1000 && nlt_limit(250000) == 250000 && nlt_limit(250001) == 250000 && nlt_limit(~0u) == 250000);
    {   // the row at its longest
        thor_top_rec keep = gState->rec; memset(static_cast<void *>(&gState->rec), 0xff, sizeof gState->rec); const uint64_t t = T; T = 4294967295000ull; const std::string s = row();
        CHECK(s.size() < THOR_TOP_CAP && s.find("v1 up=4294967295 lim=4294967 swaps=4294967295 ") == 0 && s.find(" wsum=18446744073709551615 wmax=4294967295 lmax=4294967295") != std::string::npos); T = t; gState->rec = keep;
    }
    // ---- off: the order and the times of every event are those of a display without the wait; no look at the GPU, no gate taken
    const std::string without = busyRun(0, false, true), off = busyRun(0, true, true), noBoard = busyRun(0, true, false), on = busyRun(250, true, true);
    CHECK(!without.empty() && off == without && noBoard == without && on != without);
    // ---- the fence passed before the swap, during the wait, never
    {Bench b(40); b.job(500); b.r[0].gpuJob = 0; T += 600; b.d.arrive(&b.r[0]); CHECK(b.d.copies == 1u && b.idle() && field("ready") == 1u && !field("waits") && field("swaps") == 1u && !field("wsum") && !field("late"));}
    {Bench b(40); const uint64_t t = T; b.swap(0, 7000); CHECK(!b.d.copies && !b.idle() && field("waits") == 1u); b.go(6900); CHECK(!b.d.copies); b.go(400);
     CHECK(b.d.copies == 1u && !b.d.unfinished && b.d.copyAt[0] >= t + 7000 && b.d.copyAt[0] <= t + 7000 + NLS_POLL_US && field("pass") == 1u && !field("tmo") && b.idle() && b.d.kicks <= 4u);
     CHECK(field("wsum") == b.d.copyAt[0] - t && field("wmax") == field("wsum") && field("lmax") == field("wsum"));
     CHECK(!setMs(30) && field("lmax") == 0u && field("wmax") == field("wsum"));}
    {Bench b(40); const uint64_t t = T; b.swap(0, 9000000); b.go(39900); CHECK(!b.d.copies); b.go(500);
     CHECK(b.d.copies == 1u && b.d.unfinished == 1u && b.d.copyAt[0] >= t + 40000 && b.d.copyAt[0] <= t + 40000 + NLS_POLL_US && field("tmo") == 1u && !field("pass") && !field("unk") && b.idle());}
    // work given to the GPU after the swap does not extend its wait, also not while the caller waits for the gate
    {Bench b(40); const uint64_t t = T; b.swap(0, 5000); b.job(100000); b.go(6000); CHECK(b.d.copies == 1u && b.d.copyAt[0] < t + 5400);}
    {Bench b(40); const uint64_t t = T; b.d.loop.hold = 2000; b.job(5000); b.r[0].gpuJob = 0; b.job(100000, 0, 1000); b.d.arrive(&b.r[0]); b.go(6000); CHECK(b.d.copies == 1u && b.d.copyAt[0] < t + 5400);}
    // ---- two rings: either one's older work holds the copy, and a newer fence that finished first does not let it go
    for (int ring : {0, 1}) {Bench b(100); const uint64_t t = T; b.job(9000, ring); b.job(1000, !ring); b.r[0].gpuJob = 0; b.d.arrive(&b.r[0]); b.go(2000); CHECK(!b.d.copies); b.go(8000); CHECK(b.d.copies == 1u && !b.d.unfinished && b.d.copyAt[0] >= t + 9000);}
    // ---- the limit changed during a wait counts for the next swap, 0 at once
    {Bench b(40); const uint64_t t = T; b.swap(0, 900000); b.go(1000); CHECK(!setMs(5)); b.go(10000); CHECK(!b.d.copies); b.go(29500); CHECK(b.d.copies == 1u && b.d.copyAt[0] >= t + 40000);
     const uint64_t t1 = T; b.swap(1, 900000); b.go(6000); CHECK(b.d.copies == 2u && b.d.copyAt[1] >= t1 + 5000 && b.d.copyAt[1] <= t1 + 5000 + NLS_POLL_US && field("tmo") == 2u);}
    {Bench b(5); b.swap(0, 900000); b.go(1000); CHECK(!setMs(200)); b.go(4500); CHECK(b.d.copies == 1u && field("tmo") == 1u);}
    {Bench b(40); const uint64_t t = T; b.swap(0, 900000); b.go(1000); CHECK(!setMs(0)); b.go(400); CHECK(b.d.copies == 1u && b.d.copyAt[0] <= t + 1000 + NLS_POLL_US && field("cut") == 1u && !field("tmo") && !field("pass") && b.idle() && !b.held());
     CHECK(field("wsum") == b.d.copyAt[0] - t);
     const unsigned n = looks; b.swap(1, 5000); CHECK(b.d.copies == 2u && looks == n && !b.d.topUsed); const unsigned g = b.d.loop.actions; b.swap(2, 5000); CHECK(b.d.loop.actions == g && b.d.copies == 3u);
     b.go(2000000); CHECK(!setMs(40)); b.swap(3, 5000); CHECK(b.d.copies == 3u); b.go(30000); CHECK(b.d.copies == 4u && field("pass") == 1u);}
    // switched on while a swap is queued behind a copy: its fence is taken at its first look
    {Bench b(0); b.job(5000); b.r[0].gpuJob = 0; b.d.transferred = true; b.d.arrive(&b.r[0]); CHECK(!setMs(40)); b.d.transferred = false; ++gate; b.d.kickSwapQueue(); --gate; CHECK(!b.d.copies); b.go(6000); CHECK(b.d.copies == 1u && !b.d.unfinished && field("late") == 1u);}
    // ---- the GPU's lock is busy at the arrival, then during the whole wait; the GPU is gone, or goes during a wait; no query in the kernel
    {Bench b(40); busyFrom = T; busyTo = T + 1000; b.swap(0, 5000); CHECK(!b.d.copies); b.go(6000); CHECK(b.d.copies == 1u && !b.d.unfinished && field("late") == 1u && field("pass") == 1u);}
    {Bench b(40); busyFrom = T; busyTo = T + 900000; const uint64_t t = T; b.swap(0, 100); b.go(41000); CHECK(b.d.copies == 1u && b.d.copyAt[0] >= t + 40000 && field("tmo") == 1u && !field("unk"));}
    {Bench b(40); gpuGone = true; b.swap(0, 90000); CHECK(b.d.copies == 1u && b.idle() && field("unk") == 1u && !field("waits"));}
    {Bench b(40); b.swap(0, 90000); b.go(900); gpuGone = true; b.go(400); CHECK(b.d.copies == 1u && field("unk") == 1u && !field("tmo") && field("waits") == 1u); b.waitedUnk = 1;}
    {Bench b(40); fencesPtr = nullptr; b.swap(0, 90000); fencesPtr = fencesDetail; CHECK(b.d.copies == 1u && field("unk") == 1u);}
    // a busy arrival is taken by the next look for the swap before it
    {Bench b(100); b.swap(0, 5000); busyFrom = T; busyTo = T + 100; b.swap(1, 3000); b.go(400); b.job(60000); b.go(20000); CHECK(b.d.copies == 2u && !b.d.unfinished && field("late") == 1u);}
    // the same while a copy runs: the next arrival takes the older swap's fence
    {Bench b(100); b.d.transferred = true; busyFrom = T; busyTo = T + 10; b.swap(0, 3000); T += 20; b.job(10); b.r[1].gpuJob = 1; b.d.arrive(&b.r[1]); b.job(80000); const uint64_t t = T; b.d.transferred = false; ++gate; b.d.kickSwapQueue(); --gate; b.go(20000);
     CHECK(b.d.copies == 2u && !b.d.unfinished && b.d.copyAt[0] < t + 3400);}
    // ---- two swaps queued: each waits for its own fence, in order, the first is not held by the second
    {Bench b(100); const uint64_t t = T; b.swap(0, 4000); b.go(1000); b.swap(1, 20000); CHECK(field("waits") == 1u); b.go(4000); CHECK(b.d.copies == 1u && b.d.copyAt[0] < t + 4400 && b.d.topWaiting == &b.r[1]); b.go(30000);
     CHECK(b.d.copies == 2u && !b.d.unfinished && field("pass") == 2u && b.d.copyAt[1] >= t + 24000);}
    // ---- the family's dropped swaps: cancel during a wait, its address used again with a new fence
    {Bench b(40); b.swap(0, 90000); b.go(1000); ++gate; b.d.cancelTop(); b.d.queue.clear(); b.d.valid.clear(); --gate; CHECK(b.idle() && !b.held() && field("drop") == 1u); b.go(100000); CHECK(!b.d.copies); b.swap(0, 3000); CHECK(!b.d.copies); b.go(4000); CHECK(b.d.copies == 1u && !b.d.unfinished);}
    {Bench b(40); b.swap(0, 2000); b.d.queue.clear(); b.d.valid.clear(); b.go(1000); CHECK(b.idle() && field("drop") == 1u); b.go(9000); CHECK(!b.d.copies);
     const uint64_t t = T; b.swap(0, 8000); b.go(9000); CHECK(b.d.copies == 1u && b.d.copyAt[0] >= t + 8000 && field("pass") == 1u);}
    {Bench b(40); b.swap(0, 2000); b.d.queue.clear(); b.d.valid.clear(); const uint64_t t = T; b.swap(0, 30000); CHECK(field("drop") == 1u && field("waits") == 2u); b.go(3000); CHECK(!b.d.copies); b.go(30000); CHECK(b.d.copies == 1u && !b.d.unfinished && b.d.copyAt[0] >= t + 32000);}
    {Bench b(40); b.swap(0, 90000); b.d.queue.clear(); b.d.valid.clear(); b.swap(1, 1000); CHECK(field("drop") == 1u && b.d.topWaiting == &b.r[1]); b.go(50000); CHECK(b.d.copies == 1u && field("tmo") == 1u);}
    {Bench b(40); b.swap(0, 90000); b.d.queue.clear(); b.d.valid.clear(); CHECK(!setMs(0)); b.swap(0, 90000); CHECK(b.d.copies == 1u && field("drop") == 1u && !field("cut") && b.idle());}
    // dropped by the family without a word: still registered here, no longer the queue's head
    {Bench b(40); b.swap(0, 5000); b.d.queue.clear(); b.go(9000); CHECK(!b.d.copies && field("drop") == 1u && !field("pass") && b.idle());}
    // more dropped swaps than entries
    {Bench b(40); std::vector<OriginalLegacySwapRequest> many(20, {-1}); R = &many; for (auto &m : many) {b.job(500); m.gpuJob = int(jobs.size()) - 1; b.d.queue.clear(); b.d.valid.clear(); b.d.arrive(&m);} b.go(30000); CHECK(b.d.copies == 1u && !b.d.unfinished && field("drop") == 19u); R = &b.r;}
    // ---- a copy that failed is tried at the next kick, without a second wait and counted once
    {Bench b(40); b.d.copyFails = true; b.swap(0, 2000); b.go(3000); CHECK(!b.d.copies && field("pass") == 1u && b.idle()); ++gate; b.d.kickSwapQueue(); --gate; CHECK(b.d.copies == 1u && field("pass") == 1u && !field("ready") && field("waits") == 1u);}
    // switched off, the copy failed, switched on again: a new wait, not the rest of the old one
    {Bench b(5); b.swap(0, 30000); b.go(1000); CHECK(!setMs(0)); b.d.copyFails = true; b.go(400); CHECK(!b.d.copies && field("cut") == 1u); b.go(9000); CHECK(!setMs(40)); ++gate; b.d.kickSwapQueue(); --gate; CHECK(!b.d.copies); b.go(30000); CHECK(b.d.copies == 1u && !b.d.unfinished && field("pass") == 1u);}
    // reading the switch changes nothing
    {Bench b(40); b.swap(0, 5000); b.go(6000); const unsigned long long l = field("lmax"); CHECK(l >= 5000 && getMs() == 40 && field("lmax") == l);}
    // ---- the display stops with the timer armed: nothing runs later, a swap still in validateSwap does no harm
    {Bench b(40); b.swap(0, 90000); ++gate; b.d.cancelTop(); --gate; b.d.valid.clear(); b.d.stopTopWait(); CHECK(!b.d.topWaitTimer && !b.d.topWaiting && field("drop") == 1u && !liveTimers); b.go(100000); CHECK(!b.d.copies); b.d.captureTop(&b.r[1]); ++gate; CHECK(b.d.readyTop(&b.r[1])); --gate; b.d.stopTopWait();}
    {Bench b(40); b.swap(0, 90000); b.d.stopTopWait(); CHECK(field("drop") == 1u && !liveTimers);}
    // ---- made only on a turned top display, and not without a timer
    gTurn = 0; {Bench b(40); CHECK(!b.d.topSync); b.swap(0, 9000); CHECK(b.d.copies == 1u && b.d.unfinished == 1u && !looks && !field("swaps"));} gTurn = 3;
    addFails = true; {Bench b(40); CHECK(!b.d.topSync && !b.d.topWaitTimer && !liveBlocks); b.swap(0, 9000); CHECK(b.d.copies == 1u);} addFails = false;
    {Bench b(40, false); b.d.primary = false; b.d.startTopWait(); CHECK(!b.d.topSync);}
    noMemory = true; {Bench b(40); CHECK(!b.d.topSync && !liveTimers);} noMemory = false;
    {Bench b(40); nls_sync *s = b.d.topSync; b.d.startTopWait(); CHECK(b.d.topSync == s && liveTimers == 1);}
    printf("thor-top: %ld checks, %ld failures\n", checks, failures); return failures != 0;
}
