// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the top display's GPU turn. Built and run by tools/thor-top-gpu-test.py, which cuts the driver's own code: the turn, the fence wait,
// the timeline and gpuComplete out of NativeLegacyDisplay.cpp (display.inc), offer .. abandonSwap out of NativeGOPPresenter.cpp (presenter.inc,
// presenter-state.inc). The switch and the counters are ThorTop.cpp itself. Models: the family's queue, kickOnce around the calls under test (its
// real order: tools/thor-top-check.py, Test/check-scaled-swap.py), the client process and the GPU, whose copy goes on when the client is gone.
// What must hold: nobody stores into the scanout while the GPU may; every swap retires once; the newest frame is on the panel in the end.
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
static std::atomic<long> checks, failures;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL line %d: %s\n", __LINE__, #c); ++failures;}} while (0)
static bool threaded; static uint64_t T = 1000000;   // us
static uint64_t now() {return threaded ? uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()) : T;}
static uint64_t mach_absolute_time() {return now();}
static uint64_t rotTicks() {return now();}
static uint64_t rotHz() {return 1000000;}
static uint64_t rotLine() {return 64;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000u;}
static int PE_parse_boot_argn(const char *n, void *v, int) {if (strcmp(n, "sheng-fb-rotate")) return 0; const unsigned t = 3; memcpy(v, &t, 4); return 1;}
static void *IOMallocZero(size_t n) {return calloc(1, n);}
static void *IOMalloc(size_t n) {return malloc(n);}
static void IOFree(void *p, size_t) {free(p);}
#define bzero(p, n) memset(p, 0, n)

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
#include "NativeGOPWire.h"
#include "NativeTearSlots.h"
#include "NativeLegacyRequest.h"
#include "NativeLegacyTop.h"
static int put(int v, size_t len = 4) {sysctl_req r{&v, len, {}}; return oids[5]->oid_handler(oids[5], nullptr, 0, &r);}
static int get() {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[5]->oid_handler(oids[5], nullptr, 0, &r)); int v; memcpy(&v, r.out.data(), 4); return v;}
static std::string row() {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[6]->oid_handler(oids[6], nullptr, 0, &r)); return r.out.c_str();}
static unsigned count(unsigned kind) {return thor_tg_get(&gState->gpu.c[kind]);}

// ---- the GPU: jobs in order of submission on two rings, as in ThorTopTests.cpp; a copy stores its picture when it ends
typedef int IOReturn;
enum {kIOReturnSuccess = 0, kIOReturnUnsupported = 1, kIOReturnTimeout, kIOReturnNotReady, kIOReturnNoMemory, kIOReturnBadArgument, kIOReturnAborted, kIOReturnError};
static const uint32_t W = 40, H = 24, ROW = H * 4 + 32;   // the system's shape; the panel is H x W
static std::vector<unsigned char> panel(ROW * W);
struct Job {uint64_t from, to; bool copy, bad, stored; std::vector<unsigned char> src; uint64_t stride; unsigned turn;};
static std::mutex gpuLock; static std::vector<Job> jobs; static bool gpuGone; static uint64_t busyTo;
static unsigned stores, overlaps;
static bool gpuWriting() {std::lock_guard<std::mutex> l(gpuLock); if (gpuGone) return false; for (const Job &j : jobs) if (j.copy && !j.stored) return true; return false;}
static void store(const unsigned char *src, uint64_t bytes, uint64_t stride, unsigned turn) {
    std::vector<unsigned char> turned(W * H * 4);
    CHECK(native_legacy_rotate_pixels(turned.data(), turned.size(), src, bytes, stride, W, H, turn) &&
          native_legacy_copy_pixels(panel.data(), panel.size(), ROW, turned.data(), turned.size(), H * 4, H, W));
}
static void settleJobs() {   // under gpuLock
    if (gpuGone) return;
    for (Job &j : jobs) if (j.copy && !j.stored && j.to <= now()) {if (j.bad) memset(panel.data(), 0x5a, panel.size() / 2); else store(j.src.data(), j.src.size(), j.stride, j.turn); j.stored = true;}
}
static bool fencesDetail(uint32_t *s, uint32_t *r, uint32_t *d) {
    std::lock_guard<std::mutex> l(gpuLock); settleJobs(); d[2] = 3;
    if (gpuGone) return false;
    if (now() < busyTo) {d[2] = 1; return false;}
    uint32_t n = 0xfffffff0u, done = n; bool open = false;
    for (const Job &j : jobs) {++n; if (j.to > now()) open = true; if (!open) done = n;}
    *s = n; *r = done; d[2] = 2; return true;
}
static bool (*fencesPtr)(uint32_t *, uint32_t *, uint32_t *) = fencesDetail;
#define native_adreno_fences_detail (*fencesPtr)
static void cpuStores() {++stores; if (gpuWriting()) ++overlaps;}

// ---- IOKit stand-ins
struct OSObject {virtual ~OSObject() {} virtual bool metaCast(const char *) const {return false;}};
static std::atomic<int> liveMaps, liveTimers; static std::atomic<bool> mapFails; typedef int task_t; typedef uint64_t addr64_t;
static std::atomic<int> tasks; static void task_reference(task_t) {++tasks;} static void task_deallocate(task_t) {--tasks;}
struct IOMemoryMap {
    unsigned char *at; uint64_t n; std::atomic<int> refs{1};
    IOMemoryMap(unsigned char *a, uint64_t l) : at(a), n(l) {++liveMaps;}
    uint64_t getVirtualAddress() const {return uint64_t(uintptr_t(at));} uint64_t getPhysicalAddress() const {return 0xb8000000u;} uint64_t getLength() const {return n;}
    void retain() {++refs;} void release() {const int left = --refs; CHECK(left >= 0); if (!left) delete this;}
    ~IOMemoryMap() {--liveMaps;}
};
enum {kIOMapAnywhere = 1, kIOMapReadOnly = 2, kIOMapCopybackCache = 4};
struct IOMemoryDescriptor {
    std::vector<unsigned char> m; std::atomic<int> refs{1};
    void retain() {++refs;} void release() {CHECK(--refs >= 1);}   // the surface itself keeps one
    uint64_t getLength() const {return m.size();}
    IOMemoryMap *map(unsigned) {return new IOMemoryMap(m.data(), m.size());}
    IOMemoryMap *createMappingInTask(task_t, uint64_t, unsigned) {return mapFails ? nullptr : new IOMemoryMap(m.data(), m.size());}
};
#define OSSafeReleaseNULL(p) do {if (p) {(p)->release(); (p) = nullptr;}} while (0)
static std::recursive_mutex gateLock; static thread_local int gateDepth;   // the work loop's gate
struct Gate {Gate() {gateLock.lock(); ++gateDepth;} ~Gate() {--gateDepth; gateLock.unlock();}};
static std::vector<struct IOTimerEventSource *> timers;
struct IOTimerEventSource {
    typedef void (*Action)(OSObject *, IOTimerEventSource *);
    OSObject *owner; Action action; uint64_t at; bool added;
    static IOTimerEventSource *timerEventSource(OSObject *o, Action a) {++liveTimers; return new IOTimerEventSource{o, a, 0, false};}
    void setTimeoutUS(uint32_t us) {CHECK(added && us && gateDepth); at = now() + us;}
    void cancelTimeout() {at = 0;}
    void release() {--liveTimers; delete this;}
};
struct IOWorkLoop {
    int addEventSource(IOTimerEventSource *t) {t->added = true; timers.push_back(t); return 0;}
    void removeEventSource(IOTimerEventSource *t) {t->added = false; for (size_t i = 0; i < timers.size(); ++i) if (timers[i] == t) {timers.erase(timers.begin() + long(i)); break;}}
    typedef IOReturn (*Action)(OSObject *, void *, void *, void *, void *);
    IOReturn runAction(Action f, OSObject *o, void *a = nullptr, void *b = nullptr, void *c = nullptr, void *d = nullptr) {Gate g; return f(o, a, b, c, d);}
};

// ---- the presenter: its own methods over a real lock
struct IOLock {std::mutex m; std::condition_variable wake; bool held = false;};
static void IOLockLock(IOLock *l) {l->m.lock(); CHECK(!l->held); l->held = true;}
static void IOLockUnlock(IOLock *l) {l->held = false; l->m.unlock();}
static void IOLockWakeup(IOLock *l, void *, bool) {l->wake.notify_all();}
enum wait_result_t {THREAD_AWAKENED, THREAD_TIMED_OUT, THREAD_INTERRUPTED}; enum {THREAD_ABORTSAFE = 2, kMillisecondScale = 1000000};
static void clock_interval_to_deadline(uint32_t n, unsigned, uint64_t *out) {*out = now() + n * 1000u;}
static wait_result_t IOLockSleepDeadline(IOLock *l, void *, uint64_t deadline, int) {
    if (!threaded) return THREAD_TIMED_OUT;
    l->held = false; std::unique_lock<std::mutex> u(l->m, std::adopt_lock);
    const uint64_t t = now(); const auto r = deadline > t ? l->wake.wait_for(u, std::chrono::microseconds(deadline - t)) : std::cv_status::timeout;
    u.release(); l->held = true; return r == std::cv_status::timeout ? THREAD_TIMED_OUT : THREAD_AWAKENED;
}
static std::mutex procLock; struct proc {uint64_t id;}; static proc procs[4]; static std::atomic<int> procRefs; static thread_local int selfPid = 1;
static int proc_selfpid() {return selfPid;}
static proc *proc_find(int pid) {std::lock_guard<std::mutex> l(procLock); if (!procs[pid].id) return nullptr; ++procRefs; return &procs[pid];}
[[maybe_unused]] static int proc_rele(proc *) {--procRefs; return 0;}
static uint64_t proc_uniqueid(proc *p) {std::lock_guard<std::mutex> l(procLock); return p->id;}
static void setProc(int pid, uint64_t id) {std::lock_guard<std::mutex> l(procLock); procs[pid].id = id;}
static volatile uint32_t native_gop_wait_ring_count, native_gop_wait_reasons[4]; static volatile uint64_t native_gop_wait_stats[7], native_gop_wait_ring[64][3];
static uint64_t native_gop_gpu_failures, native_gop_gpu_abandoned; static volatile uint64_t native_gop_gpu_offers, native_gop_gpu_completions;
struct IOService {virtual ~IOService() {}};
#define OSDynamicCast(type, p) dynamic_cast<type *>(p)
extern "C" void native_legacy_gpu_complete_at(void *display, int status, uint32_t agoUs);
extern "C" void native_legacy_gpu_complete(void *display, int status) {native_legacy_gpu_complete_at(display, status, 0);}
class NativeGOPPresenter;
static NativeGOPPresenter *gHandoff;
class NativeGOPPresenter : public IOService {
public:
    IOLock lockStore, *gate = &lockStore; bool online = true; IOMemoryDescriptor *twoSlots = nullptr;
#include "presenter-state.inc"
    void dropKept();
    IOReturn waitSwap(task_t, uint64_t timeoutMs, NGPSwap *);
    IOReturn completeSwap(uint64_t sequence, int status, uint32_t agoUs = 0);
    void abandonSwap();
    uint32_t turnState(); uint32_t reclaim();
    bool offer(void *display, IOMemoryDescriptor *, uint64_t stride, uint32_t width, uint32_t height, uint32_t format);
};
#include "presenter.inc"

// ---- the display
static const unsigned kRequestRect0 = 17, kRequestRect1 = 81, kRequestSurfaces = 3336;
struct OriginalLegacySwapRequest {unsigned char raw[4096];};
struct Surface : OSObject {
    IOMemoryDescriptor d; uint32_t w, h, stride, format;
    Surface(uint32_t w_, uint32_t h_, bool half, uint32_t pad = 16) : w(w_), h(h_), stride(w_ * (half ? 8 : 4) + pad), format(half ? 0x52476841u : 0x42475241u) {d.m.resize(size_t(stride) * h + 64);}
    bool metaCast(const char *n) const override {return !strcmp(n, "IOSurface");}
    void draw(uint32_t id) {
        for (uint32_t y = 0; y < h; ++y) for (uint32_t x = 0; x < w; ++x) {
            const uint32_t v = 0xff000000u | (id & 0xfff) << 12 | (x * 5 + y * 67) % 4096; const uint16_t p[4] = {uint16_t((v >> 16 & 255) << 7), uint16_t((v >> 8 & 255) << 7), uint16_t((v & 255) << 7), 0x3c00};
            if (format == 0x42475241u) memcpy(&d.m[size_t(y) * stride + x * 4], &v, 4); else memcpy(&d.m[size_t(y) * stride + x * 8], p, 8);
        }
    }
};
static Surface *S(OSObject *o) {return static_cast<Surface *>(o);}
static IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *o) {return &S(o)->d;}
static uint64_t native_legacy_surface_width(OSObject *o) {return S(o)->w;}
static uint64_t native_legacy_surface_height(OSObject *o) {return S(o)->h;}
static uint64_t native_legacy_surface_stride(OSObject *o) {return S(o)->stride;}
static uint64_t native_legacy_surface_allocation(OSObject *o) {return S(o)->d.m.size();}
static uint32_t native_legacy_surface_format(OSObject *o) {return S(o)->format;}
static uint32_t native_legacy_surface_planes(OSObject *) {return 0;}
static bool nativeHalf(uint32_t f, uint32_t) {return f == 0x52476841u;}
static bool nativeScanoutFormat(uint32_t f, uint32_t) {return nativeHalf(f, 0) || f == 0x42475241u;}
struct PE_Video {uint64_t v_baseAddr, v_rowBytes, v_width, v_height, v_depth, v_display, v_rotate;};
static std::atomic<bool> consoleGone;
static int PE_current_console(PE_Video *v) {*v = PE_Video{0xb8000000u, ROW, H, W, 32, 1, 0}; return consoleGone;}
static bool native_legacy_prepare_scanout() {return true;}
static void native_legacy_swap_stage(unsigned) {}
static void countFormat(unsigned) {}
static unsigned observed; static void native_legacy_transfer_observed(IOReturn s, const void *, uint64_t bytes) {CHECK(!s && bytes == W * H * 4); ++observed;}
static unsigned flushes; static void flush_dcache64(addr64_t, unsigned n, bool) {CHECK(n && gateDepth); ++flushes;}
static uint8_t *halfTable() {static uint8_t lut[32768]; if (!lut[128]) for (unsigned i = 0; i < 32768; ++i) lut[i] = uint8_t(i >> 7); return lut;}
static unsigned gTurn = 3; static unsigned rotateMode() {return gTurn;}
static void panelFromSystem(uint32_t w, uint32_t h, uint32_t *pw, uint32_t *ph) {*pw = h; *ph = w;}
static void topObserved(unsigned event, uint64_t a, uint64_t b) {native_legacy_top_observed(event, a, b);}
static bool rotFlushSpans(const nlt_span *, unsigned, uint64_t *) {return false;}   // the split flush: ThorTopTimeTests.cpp
static bool native_legacy_gpu_offer(void *d, IOMemoryDescriptor *m, uint64_t s, uint32_t w, uint32_t h, uint32_t f) {return gHandoff && gHandoff->offer(d, m, s, w, h, f);}
struct NativeLegacyDisplay : OSObject {
    bool primary = true, transferred = false, kicking = false, rekick = false, shadowValid = false;
    IOWorkLoop loop; IOWorkLoop *getWorkLoop() {return &loop;}
    static uint64_t nowUs() {return now();}
    IOMemoryMap boot{panel.data(), panel.size()}; IOMemoryMap *bootMapping = &boot;
    void *flat = nullptr; uint64_t flatBytes = 0; std::vector<unsigned char> flatStore;
    bool ensureBuffer(void *&b, uint64_t &n, uint64_t need) {flatStore.resize(size_t(need)); b = flatStore.data(); n = need; return true;}
    void getDisplayDimensions(uint32_t *w, uint32_t *h) const {*w = W; *h = H;}
    bool turnToScanout(const void *s, uint64_t n, uint64_t stride, uint32_t w, uint32_t h, uint64_t r, unsigned turn) {
        CHECK(w == W && h == H && r == ROW && gateDepth); cpuStores(); std::lock_guard<std::mutex> l(gpuLock); store(static_cast<const unsigned char *>(s), n, stride, turn); return true;
    }
    std::vector<OriginalLegacySwapRequest *> queue, valid; unsigned retired = 0, blanks = 0, cpuCopies = 0;
    const OriginalLegacySwapRequest *pendingSwapRequest() const {CHECK(gateDepth); return queue.empty() ? nullptr : queue.front();}
    bool isValidated(const OriginalLegacySwapRequest *r) const {for (auto *v : valid) if (v == r) return true; return false;}
    void finishTransfer(const OriginalLegacySwapRequest *r, bool force, uint64_t at) {
        CHECK(gateDepth && force && at && transferred && !queue.empty() && queue.front() == r && isValidated(r));
        OriginalLegacySwapRequest *q = queue.front(); queue.erase(queue.begin()); for (size_t i = 0; i < valid.size(); ++i) if (valid[i] == q) {valid.erase(valid.begin() + long(i)); break;}
        memset(q->raw, 0xee, sizeof q->raw);   // the family may reuse it at once: nobody reads it again
        ++retired; transferred = false; kickSwapQueue();
    }
    void finishGpuSwap(int) {++unturned;} unsigned unturned = 0;   // completions that belong to no turned frame
    void tearSampleEnd(int, uint32_t) {}
    void kickSwapQueue() {
        CHECK(gateDepth); if (kicking) {rekick = true; return;}
        kicking = true; do {rekick = false; kickOnce();} while (rekick && !transferred); kicking = false;
    }
    void kickOnce() {
        if (transferred) return;
        const OriginalLegacySwapRequest *r = pendingSwapRequest(); if (!r || !isValidated(r) || turnHolds(r)) return;
        CHECK(turnPhase == NLT_P_IDLE);
        TurnFrame f; CHECK(readTurn(r, &f)); const bool full = !f.blank && native_legacy_is_full_rect(f.src, W, H) && native_legacy_is_full_rect(f.dst, W, H);
        if (f.blank) {cpuStores(); std::lock_guard<std::mutex> l(gpuLock); CHECK(native_legacy_fill_pixels(panel.data(), panel.size(), ROW, H, W, 0xff000000u)); ++blanks;}
        else {
            topTimeKick(r); if (!readyTop(r)) return;
            topMark(NLT_T_READY);
            if (offerTurned(r, f.memory, f.stride, f.allocation, W, H, gTurn, full, f.half)) return;
            IOMemoryMap *m = f.memory->map(0); const void *at = reinterpret_cast<const void *>(uintptr_t(m->getVirtualAddress()));
            if (full && !f.half) CHECK(turnToScanout(at, m->getLength(), f.stride, W, H, ROW, gTurn));
            else {
                ensureBuffer(flat, flatBytes, W * H * 4);
                CHECK(native_legacy_blit_scaled(flat, flatBytes, W * 4, W, H, at, m->getLength(), f.stride, f.src, f.dst, f.half ? 1 : 0, f.half ? halfTable() : nullptr, 0xff000000u) &&
                      turnToScanout(flat, flatBytes, W * 4, W, H, ROW, gTurn));
            }
            m->release(); ++cpuCopies; topCopied(r);
            for (unsigned s = NLT_T_MAP0; s <= NLT_T_FIN; ++s) topMark(s);
        }
        transferred = true; finishTransfer(r, true, now()); if (full && !f.half) topTimeEnd(); else topTimeSkip();
    }
    void arrive(OriginalLegacySwapRequest *r) {
        {Gate g; if (!isValidated(r)) valid.push_back(r);}
        captureTop(r); Gate g; queue.push_back(r); kickSwapQueue();
    }
    void cancel() {Gate g; queue.clear(); valid.clear(); transferred = false; cancelTop();}   // cancelSwapsAfterTimeout: does not touch the turn
#include "display.inc"
};
extern "C" void native_legacy_gpu_complete_at(void *display, int status, uint32_t agoUs) {static_cast<NativeLegacyDisplay *>(display)->gpuComplete(status, agoUs);}

// ---- the client: one process at a time
enum How {OK, FAIL, FAIL_EARLY, DIE, DIE_BEFORE, NO_MAP, HANG};
struct Client {
    bool alive = true, holding = false; uint32_t caps = NGP_CAP_TURN; uint64_t id = 100, wakeAt = 0, doneAt = 0; int pid = 1; How how = OK; uint64_t takeUs = 60, copyUs = 900;
    NGPSwap s{}; unsigned taken = 0; size_t job = 0;
};
struct Bench {
    NativeLegacyDisplay d; NativeGOPPresenter p; Client c; std::vector<OriginalLegacySwapRequest> r{8}; std::vector<Surface *> s; unsigned sent = 0, cancelled = 0; uint32_t id = 0;
    std::vector<unsigned char> want = std::vector<unsigned char>(ROW * W);
    explicit Bench(bool service = true) {
        jobs.clear(); gpuGone = false; busyTo = 0; stores = overlaps = observed = 0; mapFails = consoleGone = false; memset(static_cast<void *>(&gState->gpu), 0, sizeof gState->gpu); memset(static_cast<void *>(&gState->time), 0, sizeof gState->time);
        memset(panel.data(), 0xcc, panel.size()); p.gpuMode = true; gHandoff = service ? &p : nullptr; setProc(1, c.id); setProc(2, 0);
        d.topSync = nullptr; d.topWaitTimer = nullptr; d.topWaiting = nullptr; d.topUsed = 0; d.turnPhase = 0; d.turnFrame = {}; d.turnTimer = nullptr; d.turnSeen = nullptr; d.turnFenced = false;
        d.topTimed = nullptr; d.topRetired = 0; d.topArrivalCount = 0; memset(static_cast<void *>(d.topArrivals), 0, sizeof d.topArrivals); memset(d.topT, 0, sizeof d.topT);
        for (int i = 0; i < 4; ++i) s.push_back(new Surface(W, H, false));
        s.push_back(new Surface(W, H, true)); s.push_back(new Surface(W, H, true));
        d.startTopWait(); d.startTurn(); if (service && !threaded) client();
    }
    ~Bench() {
        {Gate g; d.cancelTop(); d.dropTurn();} d.stopTopWait(); d.stopTurn(); p.abandonSwap(); gHandoff = nullptr;
        for (Surface *x : s) {CHECK(x->d.refs == 1); delete x;}
        IOFree(d.topSync, sizeof(nls_sync)); CHECK(!liveTimers && liveMaps == 1 && !tasks && !procRefs && timers.empty()); CHECK(!overlaps);
    }
    unsigned c_(unsigned k) {return count(k);}
    // the client's side of one step; model time
    void client() {
        if (!c.alive || now() < c.wakeAt) return;
        if (!c.holding) {
            if (c.how == HANG) return;
            selfPid = c.pid; mapFails = c.how == NO_MAP; const IOReturn q = p.waitSwap(7, ngp_wait_word(500, c.caps), &c.s); mapFails = false;
            if (q) {c.wakeAt = now() + 50; return;}
            CHECK(ngp_turn(c.s.format) == gTurn && c.s.width == W && c.s.height == H && c.caps); ++c.taken; c.holding = true; c.wakeAt = now() + c.takeUs; return;
        }
        if (c.how == DIE_BEFORE) {die(); return;}
        if (!c.doneAt) {
            const unsigned char *at = reinterpret_cast<const unsigned char *>(uintptr_t(c.s.address));
            {std::lock_guard<std::mutex> l(gpuLock); jobs.push_back({now(), now() + c.copyUs, true, c.how == FAIL || c.how == FAIL_EARLY || c.how == DIE, false, std::vector<unsigned char>(at, at + c.s.bytes), c.s.stride, ngp_turn(c.s.format)}); c.job = jobs.size() - 1;}
            c.doneAt = now() + (c.how == FAIL_EARLY || c.how == DIE ? c.copyUs / 3 : c.copyUs + 5); c.wakeAt = c.doneAt; return;
        }
        if (c.how == DIE) {die(); return;}
        c.holding = false; c.doneAt = 0; c.wakeAt = now() + 5;
        CHECK(!p.completeSwap(c.s.sequence, c.how == OK || c.how == HANG ? 0 : kIOReturnError, uint32_t(c.copyUs)));
        CHECK(p.completeSwap(c.s.sequence, 0) == kIOReturnBadArgument);
    }
    void die() {setProc(c.pid, 0); c.alive = c.holding = false; c.doneAt = 0;}
    void reborn(How how = OK, bool samePid = false) {c = Client{}; static uint64_t ids = 1000; c.id = ++ids; c.pid = samePid ? 1 : 2; c.how = how; setProc(c.pid, c.id); c.wakeAt = now();}
    void step() {
        {std::lock_guard<std::mutex> l(gpuLock); settleJobs();}
        {Gate g; for (size_t i = 0; i < timers.size(); ++i) if (timers[i]->at && timers[i]->at <= now()) {IOTimerEventSource *t = timers[i]; t->at = 0; t->action(t->owner, t);}}
        if (gHandoff) client();
        if (d.turnPhase != NLT_P_IDLE) {bool armed; {Gate g; armed = d.turnTimer->at != 0;} CHECK(armed);}   // something always looks again
    }
    void go(uint64_t us) {for (const uint64_t end = T + us; T < end;) {step(); T += 5;}}
    void render(uint64_t us) {std::lock_guard<std::mutex> l(gpuLock); jobs.push_back({now(), now() + us, false, false, true, {}, 0, 0});}
    // how: 0 whole, 1 scaled, 2 half float, 3 blank
    void swap(unsigned kind = 0, uint64_t gpuUs = 300, int surface = -1) {
        OriginalLegacySwapRequest *q = nullptr; for (auto &x : r) if (!d.isValidated(&x)) {q = &x; break;}
        CHECK(q); if (!q) return;
        Surface *f = kind == 3 ? nullptr : s[size_t(surface >= 0 ? surface : kind == 2 ? 4 + sent % 2 : sent % 4)]; ++sent; memset(q->raw, 0, sizeof q->raw);
        const uint32_t full[4] = {0, 0, W, H}, part[4] = {0, 0, W / 2, H / 2}, box[4] = {4, 2, 30, 20}; OSObject *o = f;
        const uint32_t *src = kind == 1 ? part : full, *dst = kind == 1 ? box : full; memcpy(q->raw + kRequestSurfaces, &o, sizeof o);
        if (f) {memcpy(q->raw + kRequestRect0, src, 16); memcpy(q->raw + kRequestRect1, dst, 16); f->draw(++id); render(gpuUs);}
        want.assign(want.size(), 0); std::vector<unsigned char> flat(W * H * 4), turned(W * H * 4);
        if (!f) CHECK(native_legacy_fill_pixels(want.data(), want.size(), ROW, H, W, 0xff000000u));
        else CHECK(native_legacy_blit_scaled(flat.data(), flat.size(), W * 4, W, H, f->d.m.data(), f->d.m.size(), f->stride, src, dst, f->format != 0x42475241u, halfTable(), 0xff000000u) &&
                   native_legacy_rotate_pixels(turned.data(), turned.size(), flat.data(), flat.size(), W * 4, W, H, gTurn) && native_legacy_copy_pixels(want.data(), want.size(), ROW, turned.data(), turned.size(), H * 4, H, W));
        d.arrive(q);
    }
    bool shown() {std::lock_guard<std::mutex> l(gpuLock); settleJobs(); for (uint32_t y = 0; y < W; ++y) if (memcmp(&panel[y * ROW], &want[y * ROW], H * 4)) return false; return true;}
    void drop() {cancelled += unsigned(d.queue.size()); d.cancel();}
    // everything that was sent is over and the last frame is on the panel
    void quiet(uint64_t us = 5000) {
        go(us); CHECK(d.queue.empty() && d.retired + cancelled == sent && d.turnPhase == NLT_P_IDLE && !d.turnFrame.memory && shown() && !d.unturned);
        CHECK(c_(NLT_G_OFFERED) == c_(NLT_G_DONE) + c_(NLT_G_FAIL) + c_(NLT_G_UNTAKEN) + c_(NLT_G_DEAD) + c_(NLT_G_LATE) &&
              c_(NLT_G_PAINTED) + c_(NLT_G_NOPAINT) == c_(NLT_G_FAIL) + c_(NLT_G_UNTAKEN) + c_(NLT_G_DEAD) + c_(NLT_G_LATE));
    }
};
static std::string runOf(bool service, int on) {   // the same 60 frames; what the display did, in one line
    Bench b(service); if (on >= 0) CHECK(put(on) == (service || !on ? 0 : ENXIO));
    for (unsigned i = 0; i < 60; ++i) {b.swap(i % 7 == 3 ? 1 : i % 11 == 5 ? 2 : i % 13 == 6 ? 3 : 0, 200 + i * 37 % 3000); b.go(1000 + i * 791 % 6000);}
    b.quiet(20000); char t[160]; snprintf(t, sizeof t, "%u copies %u blanks %u retired, stores %u, offered %u, asked %u", b.d.cpuCopies, b.d.blanks, b.d.retired, stores, b.c_(NLT_G_OFFERED), b.c.taken); return t;
}
static void switches() {
    CHECK(oids.size() == 9u && !strcmp(oids[5]->oid_name, "thor_top_gpu") && !strcmp(oids[6]->oid_name, "thor_top_gpu_stat") && THOR_TOP_EV_GPU_ASK == NLT_EV_GPU_ASK && THOR_TOP_EV_GPU == NLT_EV_GPU);
    CHECK(unsigned(THOR_TG_KINDS) == NLT_G_WORDS && unsigned(THOR_TG_DONE) == NLT_G_DONE && unsigned(THOR_TG_FAIL) == NLT_G_FAIL && unsigned(THOR_TG_UNTAKEN) == NLT_G_UNTAKEN && unsigned(THOR_TG_DEAD) == NLT_G_DEAD &&
          unsigned(THOR_TG_HELD) == NLT_G_HELD && unsigned(THOR_TG_LATE) == NLT_G_LATE && unsigned(THOR_TG_REUSE) == NLT_G_REUSE && unsigned(THOR_TG_REFUSED) == NLT_G_REFUSED && NLT_GPU_TAKE_US == 40000u && NLT_GPU_HOLD_US == 250000u);
    CHECK(get() == 0);
    {Bench b(false); CHECK(put(1) == ENXIO && get() == 0 && !put(0) && row().find("v1 on=0 svc=0 ") == 0);}
    {Bench b; CHECK(row().find("v1 on=0 svc=3 ") == 0 && !put(1) && get() == 1 && row().find("v1 on=1 svc=3 ") == 0); for (int v : {-1, 2, 100}) CHECK(put(v) == EINVAL && get() == 1); CHECK(put(0, 8) == EINVAL && put(0, 1) == EINVAL && get() == 1 && !put(0) && get() == 0);
     int v = 1; sysctl_req q{&v, 4, {}}; CHECK(oids[6]->oid_handler(oids[6], nullptr, 0, &q) == EPERM);}
    thor_tg_rec keep; memcpy(static_cast<void *>(&keep), &gState->gpu, sizeof keep); memset(static_cast<void *>(&gState->gpu), 0xff, sizeof gState->gpu); const std::string s = row(); CHECK(s.size() > 380 && s.size() + 20 < THOR_TG_CAP); memcpy(static_cast<void *>(&gState->gpu), &keep, sizeof keep);
    // off: the same with and without the service; nothing offered
    const std::string off = runOf(false, -1); CHECK(off == runOf(true, -1) && off == runOf(true, 0) && off == runOf(false, 1) && off.find("offered 0, asked 0") != std::string::npos); printf("off: %s\non:  %s\n", off.c_str(), runOf(true, 1).c_str());
}
static void cases() {
    {   // steady: every frame by the GPU, retired at the offer; the next one waits for the copy, not the other way round
        Bench b; CHECK(!put(1));
        for (unsigned i = 0; i < 50; ++i) {const unsigned before = b.d.retired; b.swap(0, 0); if (i % 3 == 0) CHECK(b.d.retired == before + 1 && b.d.turnPhase == NLT_P_FLIGHT); b.go(i % 3 == 2 ? 4000 : 400);}
        b.quiet(); CHECK(b.c_(NLT_G_DONE) == 50u && !stores && !flushes && observed == 50u && !b.c_(NLT_G_REUSE)); CHECK(row().find("| us total=") != std::string::npos && gState->gpu.copy_max_us == 900u && gState->gpu.max_us >= 900u && gState->gpu.max_us < 1300u && gState->gpu.copy_sum_us == 45000u && gState->gpu.sum_us > 45000u);
        CHECK(gState->time.c[TTT_N] == 49u && !gState->time.c[TTT_BAD] && gState->time.ticks[10] > 22000u && gState->time.ticks[10] < 22700u); uint64_t sum = 0;   // gpu: 16 whole copies of about 965 us, 17 cut by the next swap at 400
        for (unsigned i = 0; i < THOR_TT_SEGS; ++i) sum += gState->time.ticks[i]; CHECK(sum == gState->time.ticks[THOR_TT_SEGS]);
    }
    for (unsigned turn : {1u, 3u}) {gTurn = turn; Bench b; CHECK(!put(1)); b.swap(); b.quiet(); CHECK(b.c_(NLT_G_DONE) == 1u && !stores);} gTurn = 3;
    {   // what is not offered, each by its reason
        Bench b; CHECK(!put(1)); b.swap(1); b.quiet(); b.swap(2); b.quiet(); b.swap(3); b.quiet(); CHECK(b.c_(NLT_G_SCALED) == 1u && b.c_(NLT_G_HALF) == 1u && !b.c_(NLT_G_OFFERED));
        b.swap(0, 60000); b.quiet(80000); CHECK(b.c_(NLT_G_FENCE) == 1u && b.d.cpuCopies == 3u); gpuGone = true; b.swap(); b.quiet(); CHECK(b.c_(NLT_G_FENCE) == 2u); gpuGone = false;
        const int lim = 0; sysctl_req q{&lim, 4, {}}; CHECK(!oids[0]->oid_handler(oids[0], nullptr, 0, &q)); b.swap(); b.quiet(); CHECK(b.c_(NLT_G_FENCE) == 3u && !b.c_(NLT_G_OFFERED)); const int ms = 40; sysctl_req w{&ms, 4, {}}; CHECK(!oids[0]->oid_handler(oids[0], nullptr, 0, &w));
        b.s.push_back(new Surface(W, H, false, 18)); b.swap(0, 300, 6); b.quiet(); CHECK(b.c_(NLT_G_SHAPE) == 1u && !b.c_(NLT_G_OFFERED));   // a stride that is no whole number of pixels
    }
    {   // an old client: never a turned frame, and the CPU copies at once
        Bench b; b.c.caps = 0; b.go(200); CHECK(!put(1) && native_gop_gpu_turn_state() == NGP_TURN_NO_CLIENT); b.swap(); CHECK(b.d.cpuCopies == 0u || b.d.retired); b.quiet(); CHECK(b.c_(NLT_G_REFUSED) == 1u && !b.c.taken && b.d.cpuCopies == 1u && !b.c_(NLT_G_OFFERED));
        // beside a new one: it wakes for the frame and goes away empty; the other takes it
        b.c.caps = NGP_CAP_TURN; b.go(200); b.c.how = HANG; b.swap(); b.go(400); CHECK(b.c_(NLT_G_OFFERED) == 1u); NGPSwap out{}; selfPid = 1; CHECK(b.p.waitSwap(7, 500, &out) == kIOReturnTimeout && !b.p.swap.delivered); CHECK(b.p.waitSwap(8, ngp_wait_word(500, 2), &out) == kIOReturnTimeout && native_gop_wait_stats[2] == 500u); b.c.how = OK; b.quiet(); CHECK(b.c_(NLT_G_DONE) == 1u);
    }
    {   // nobody takes it: withdrawn after 40 ms, the CPU paints it; three times: the switch goes off, the next frames are today's
        Bench b; CHECK(!put(1)); b.c.how = HANG;
        for (unsigned i = 0; i < 3; ++i) {b.swap(0, 0); b.go(39000); CHECK(b.d.turnPhase == NLT_P_FLIGHT && b.c_(NLT_G_UNTAKEN) == i); b.go(2000); CHECK(b.c_(NLT_G_UNTAKEN) == i + 1 && b.c_(NLT_G_PAINTED) == i + 1 && b.shown());}
        CHECK(get() == 0 && gState->gpu.off == 1u && gState->gpu.strikes == 3u && native_gop_gpu_turn_state() == NGP_TURN_READY); b.swap(); b.quiet(); CHECK(b.d.cpuCopies == 1u && b.c_(NLT_G_OFFERED) == 3u);
        CHECK(!put(1) && !gState->gpu.strikes); b.c.how = OK; b.swap(); b.quiet(); CHECK(b.c_(NLT_G_DONE) == 1u);
    }
    {   // good frames between bad ones: the switch stays
        Bench b; CHECK(!put(1)); for (unsigned i = 0; i < 12; ++i) {b.c.how = i % 3 ? FAIL : OK; b.swap(); b.go(5000); CHECK(b.shown());} b.quiet(); CHECK(get() == 1 && !gState->gpu.off && b.c_(NLT_G_FAIL) == 8u && b.c_(NLT_G_PAINTED) == 8u);
    }
    {   // a failure reported while the GPU still writes: no store before its fence; the frame that came meanwhile is the one painted, or follows
        Bench b; CHECK(!put(1)); b.c.how = FAIL_EARLY; b.c.copyUs = 9000; b.swap(0, 0); b.go(3300); CHECK(b.d.turnPhase == NLT_P_DRAIN && !stores && b.c_(NLT_G_FAIL) == 1u); b.c.how = OK; b.swap(); CHECK(b.d.queue.size() == 1u); b.go(4000); CHECK(!stores); b.quiet(12000); CHECK(stores == 1u);
        busyTo = T + 3000; b.c.how = FAIL_EARLY; b.c.copyUs = 300; b.swap(0, 0); b.quiet(30000);   // the fence value is locked for a while: asked again
    }
    {   // the GPU is stopped after a failure: nothing can write, the CPU paints
        Bench b; CHECK(!put(1)); b.c.how = FAIL_EARLY; b.c.copyUs = 90000; b.swap(0, 0); b.go(20000); gpuGone = true; CHECK(!stores); b.go(12000); CHECK(b.c_(NLT_G_FAIL) == 1u && stores == 1u && b.d.turnPhase == NLT_P_IDLE && b.shown());
    }
    for (How how : {DIE, DIE_BEFORE}) for (bool same : {false, true}) {   // the process dies with the frame; its number may be in use again
        Bench b; CHECK(!put(1)); b.c.how = how; b.c.copyUs = 9000; b.swap(0, 0); b.go(3300); CHECK(!b.c.alive); b.reborn(OK, same); b.swap(); b.go(30000); CHECK(b.d.queue.size() == 1u && !b.c_(NLT_G_DEAD));
        b.quiet(20000); CHECK(b.c_(NLT_G_DEAD) == 1u && b.c_(NLT_G_PAINTED) == 1u && b.d.retired == 2u); b.swap(); b.quiet(); CHECK(b.c_(NLT_G_DONE) >= 1u);
    }
    {   // the frame cannot be mapped into the client: back at once as failed
        Bench b; CHECK(!put(1)); b.c.how = NO_MAP; b.swap(0, 0); b.go(300); CHECK(b.c_(NLT_G_FAIL) == 1u && b.shown()); b.c.how = OK; b.swap(); b.quiet(); CHECK(b.c_(NLT_G_DONE) == 1u);
    }
    {   // held: the copy takes 400 ms. The queue goes on unseen, blank and scaled frames too; no store until it ends; then the newest one
        Bench b; CHECK(!put(1)); b.c.copyUs = 400000; b.swap(0, 0); b.go(100000); b.swap(); b.go(100000); CHECK(b.d.queue.size() == 1u && !b.c_(NLT_G_HELD)); b.go(60000); CHECK(b.c_(NLT_G_HELD) == 1u && b.d.queue.empty() && b.c_(NLT_G_UNSEEN) == 1u);
        b.swap(3); b.swap(1); b.go(30000); CHECK(b.d.retired == 4u && b.c_(NLT_G_UNSEEN) == 3u && !stores); b.quiet(130000); CHECK(b.c_(NLT_G_LATE) == 1u && b.c_(NLT_G_PAINTED) == 1u && stores == 1u && gState->gpu.strikes == 1u);
        b.c.copyUs = 400000; b.swap(0, 0); b.go(300000); b.swap(3); b.quiet(150000); CHECK(b.c_(NLT_G_LATE) == 2u);   // a blank one last
    }
    {   // DRAIN outlasts the bound too
        Bench b; CHECK(!put(1)); b.c.how = FAIL_EARLY; b.c.copyUs = 600000; b.swap(0, 0); b.go(210000); b.c.how = OK; b.swap(); b.go(240000); CHECK(b.d.queue.size() == 1u && !stores); b.go(30000); CHECK(b.d.queue.empty() && b.c_(NLT_G_UNSEEN) == 1u);   // without another arrival
        native_legacy_gpu_complete_at(&b.d, 0, 0); CHECK(b.d.turnPhase == NLT_P_DRAIN && !stores);   // a stray completion ends nothing
        b.swap(0, 200000); CHECK(b.d.queue.empty() && b.c_(NLT_G_UNSEEN) == 2u); b.go(160000); CHECK(!stores); b.quiet(200000); CHECK(stores == 1u);   // the copy is over at 600 ms, this frame's rendering at 680
    }
    {   // the surface again while the GPU reads it: counted once a swap; other surfaces are not
        Bench b; CHECK(!put(1)); b.c.copyUs = 5000; b.swap(0, 0, 2); b.go(500); b.swap(0, 0, 2); b.go(500); {Gate g; b.d.kickSwapQueue();} CHECK(b.c_(NLT_G_REUSE) == 1u); b.quiet(20000); b.c.copyUs = 5000; b.swap(0, 0, 1); b.go(500); b.swap(0, 0, 2); b.quiet(20000); CHECK(b.c_(NLT_G_REUSE) == 1u && b.c_(NLT_G_DONE) == 4u);
    }
    {   // the 5 s cancellation during a copy: the next frame still waits for the GPU
        Bench b; CHECK(!put(1)); b.c.copyUs = 20000; b.swap(0, 0); b.go(1000); b.swap(); b.drop(); CHECK(b.d.turnPhase == NLT_P_FLIGHT); b.swap(); CHECK(b.d.queue.size() == 1u); b.quiet(60000); CHECK(b.c_(NLT_G_DONE) == 2u);
    }
    {   // switched off in mid-copy: this frame ends, the next is the CPU's; and on again
        Bench b; CHECK(!put(1)); b.c.copyUs = 8000; b.swap(0, 0); b.go(1000); CHECK(!put(0)); b.swap(); b.go(1000); CHECK(!stores); b.quiet(20000); CHECK(stores == 1u && b.c_(NLT_G_DONE) == 1u && !b.c_(NLT_G_FAIL)); CHECK(!put(1)); b.swap(); b.quiet(20000); CHECK(b.c_(NLT_G_DONE) == 2u);
    }
    {   // blank right after an early retire: after the copy, never under it
        Bench b; CHECK(!put(1)); b.c.copyUs = 6000; b.swap(0, 0); CHECK(b.d.retired == 1u); b.go(300); b.swap(3); b.go(2000); CHECK(!b.d.blanks && !stores); b.quiet(20000); CHECK(b.d.blanks == 1u && stores == 1u);
    }
    {   // the hand-off closes with a frame out; then a console that is gone: nothing painted, the queue goes on
        Bench b; CHECK(!put(1)); b.c.copyUs = 30000; b.swap(0, 0); b.go(500); b.c.alive = false; b.p.abandonSwap(); CHECK(b.c_(NLT_G_FAIL) == 1u); b.quiet(50000); CHECK(native_gop_gpu_turn_state() == NGP_TURN_NO_CLIENT);
        b.reborn(FAIL); b.go(200); consoleGone = true; b.swap(); b.go(9000); CHECK(b.c_(NLT_G_NOPAINT) == 1u && b.d.turnPhase == NLT_P_IDLE); consoleGone = false; b.c.how = OK; b.swap(); b.quiet();
    }
    {   // stop with a copy out: its end finds nothing
        Bench b; CHECK(!put(1)); b.c.copyUs = 9000; b.swap(0, 0); b.go(500); {Gate g; b.d.dropTurn();} CHECK(b.d.turnPhase == NLT_P_IDLE && !b.d.turnFrame.memory); b.go(12000); CHECK(!stores && b.d.unturned == 1u);
    }
}
static void fuzz() {
    uint32_t x = 5; auto rnd = [&](uint32_t n) {x = x * 1103515245u + 12345u; return (x >> 9) % n;}; unsigned sums[NLT_G_WORDS] = {}, off = 0;
    for (unsigned run = 0; run < 150; ++run) {
        Bench b; CHECK(!put(1)); const unsigned mood = run % 5;
        for (unsigned i = 0; i < 40; ++i) {
            if (!b.c.alive && rnd(3) == 0) b.reborn(OK, rnd(2));
            if (!b.c.holding && b.c.alive) {b.c.how = mood && rnd(4) == 0 ? How(rnd(7)) : OK; b.c.copyUs = rnd(12) ? 200 + rnd(6000) : rnd(400000); b.c.takeUs = rnd(3000);}
            if (rnd(9) == 0) CHECK(!put(int(rnd(4) != 0))); if (rnd(40) == 0) b.drop(); if (rnd(30) == 0) busyTo = T + rnd(20000);
            if (b.d.queue.size() < 5u) {const unsigned k = rnd(16); b.swap(k < 3 ? k + 1 : 0, rnd(5) ? rnd(3000) : rnd(50000));}
            b.go(rnd(6) ? rnd(9000) : rnd(120000)); CHECK(!overlaps);
        }
        if (!b.c.alive) b.reborn(); b.go(1200000); b.c.how = OK; b.c.copyUs = 900; b.go(900000);   // a client that hangs or a copy of 400 ms ends in this time
        b.swap(); b.quiet(700000); for (unsigned k = 0; k < NLT_G_WORDS; ++k) sums[k] += b.c_(k); off += gState->gpu.off;
    }
    printf("fuzz: 150 runs: offered %u done %u fail %u untaken %u dead %u held %u late %u unseen %u painted %u reuse %u, switched itself off %u\n", sums[0], sums[1], sums[2], sums[3], sums[4], sums[5], sums[6], sums[7], sums[8], sums[10], off);
    for (unsigned k : {NLT_G_DONE, NLT_G_FAIL, NLT_G_UNTAKEN, NLT_G_DEAD, NLT_G_HELD, NLT_G_LATE, NLT_G_UNSEEN, NLT_G_PAINTED, NLT_G_REUSE, NLT_G_SCALED, NLT_G_HALF, NLT_G_FENCE, NLT_G_REFUSED}) CHECK(sums[k]);
    CHECK(off);
}
// Real threads: WindowServer's swaps, the work loop's timers, the client, a reader that turns the switch.
static void threads() {
    threaded = true; {
        Bench b; std::atomic<bool> stop{false}; std::atomic<unsigned> taken{0};
        std::thread clock([&] {while (!stop) {{std::lock_guard<std::mutex> l(gpuLock); settleJobs();} {Gate g; for (size_t i = 0; i < timers.size(); ++i) if (timers[i]->at && timers[i]->at <= now()) {IOTimerEventSource *t = timers[i]; t->at = 0; t->action(t->owner, t);}} std::this_thread::sleep_for(std::chrono::microseconds(100));}});
        std::thread client([&] {
            uint32_t x = 3; uint64_t me = 100;
            while (!stop) {
                NGPSwap s{}; if (b.p.waitSwap(7, ngp_wait_word(5, NGP_CAP_TURN), &s)) continue;
                x = x * 1103515245u + 12345u; const unsigned how = (x >> 16) % 12, us = 200 + (x >> 8) % 900; ++taken;
                if (how == 1) {setProc(1, 0); std::this_thread::sleep_for(std::chrono::milliseconds(60)); setProc(1, ++me); continue;}   // gone with the frame, a new process under the same number
                size_t j; {std::lock_guard<std::mutex> l(gpuLock); const unsigned char *at = reinterpret_cast<const unsigned char *>(uintptr_t(s.address)); jobs.push_back({now(), now() + us, true, false, false, std::vector<unsigned char>(at, at + s.bytes), s.stride, ngp_turn(s.format)}); j = jobs.size() - 1;}
                for (bool done = false; !done;) {std::this_thread::sleep_for(std::chrono::microseconds(50)); std::lock_guard<std::mutex> l(gpuLock); settleJobs(); done = jobs[j].stored;}
                (void)b.p.completeSwap(s.sequence, how == 2 ? kIOReturnError : 0, us);
            }
        });
        std::thread reader([&] {for (unsigned i = 0; !stop; ++i) {const std::string t = row(); CHECK(t.find("v1 on=") == 0); CHECK(put(i % 16 != 7) == 0); std::this_thread::sleep_for(std::chrono::milliseconds(2));}});
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        for (unsigned i = 0; i < 400; ++i) {for (;;) {{Gate g; if (b.d.queue.size() < 1u) break;} std::this_thread::sleep_for(std::chrono::microseconds(100));} b.swap(i % 9 == 4 ? 3 : i % 7 == 3 ? 1 : 0, 50); if (i % 4) std::this_thread::sleep_for(std::chrono::milliseconds(2));}
        for (unsigned n = 0; n < 8000; ++n) {{Gate g; if (b.d.queue.empty() && b.d.turnPhase == NLT_P_IDLE) break;} std::this_thread::sleep_for(std::chrono::milliseconds(1));}
        stop = true; clock.join(); client.join(); reader.join(); CHECK(b.d.queue.empty() && b.d.retired == 400u && b.d.turnPhase == NLT_P_IDLE && b.shown() && taken > 30u && b.c_(NLT_G_DONE) > 20u);
        printf("threads: 400 swaps, %u taken by the client, %u done, %u dead, %u failed\n", taken.load(), b.c_(NLT_G_DONE), b.c_(NLT_G_DEAD), b.c_(NLT_G_FAIL));
    } threaded = false;
}
int main(int argc, char **) {
    thor_top_probe(10); if (!gState) return 2;
    if (argc < 2) {switches(); cases(); fuzz();}
    threads();
    printf("thor-top-gpu: %ld checks, %ld failures\n", checks.load(), failures.load()); return failures != 0;
}
