// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the top display's frame timeline and of the cache flush before its copy. Built and run by tools/thor-top-time-test.py, which cuts
// the driver's own code out of NativeLegacyDisplay.cpp: the rotation workers with their hand-off (rot-workers.inc), the turn (turn.inc) and the
// timeline and flush methods (time-methods.inc). The sysctls are ThorTop.cpp itself. The workers run as real threads.
// The cache model: `view` is what a CPU reads, `dram` what the GPU wrote. Only flush_dcache64 brings a line of dram into view, and it writes a
// dirty line back first. A line read before it was flushed therefore gives the pixels of an older frame.
#include <algorithm>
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
#include <unistd.h>
#include <vector>
static std::atomic<long> checks, failures;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL line %d: %s\n", __LINE__, #c); ++failures;}} while (0)
static uint64_t mach_absolute_time() {return 5000;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000u;}
static int PE_parse_boot_argn(const char *n, void *v, int) {if (strcmp(n, "sheng-fb-rotate")) return 0; const unsigned t = 3; memcpy(v, &t, 4); return 1;}
static void *IOMallocZero(size_t n) {return calloc(1, n);}
static void *IOMallocAligned(size_t n, size_t a) {void *p = nullptr; return posix_memalign(&p, a, n) ? nullptr : p;}
static void IOFreeAligned(void *p, size_t) {free(p);}
typedef size_t vm_size_t; typedef uint64_t addr64_t;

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
#include "NativeLegacyRequest.h"
#include "NativeLegacyTop.h"
static int put(unsigned i, int v, size_t len = 4) {sysctl_req r{&v, len, {}}; return oids[i]->oid_handler(oids[i], nullptr, 0, &r);}
static int get(unsigned i) {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[i]->oid_handler(oids[i], nullptr, 0, &r)); int v; memcpy(&v, r.out.data(), 4); return v;}
static std::string row() {sysctl_req r{nullptr, 0, {}}; CHECK(!oids[3]->oid_handler(oids[3], nullptr, 0, &r)); return r.out.c_str();}
struct Three {unsigned a, b, c;};
static Three field(const char *k) {const std::string s = row(), key = std::string(" ") + k + "="; const size_t at = s.find(key); CHECK(at != std::string::npos); Three t{0, 0, 0};
    if (at != std::string::npos) sscanf(s.c_str() + at + key.size(), "%u/%u/%u", &t.a, &t.b, &t.c);
    return t;}

// ---- the counter, the cores and the scheduler, as the driver uses them
static const uint64_t HZ = 19200000;
static bool virtualTime = true; static uint64_t T = 1000;
static uint64_t realTicks() {return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()) * 12 / 625;}
static uint64_t rotTicks() {return virtualTime ? T : realTicks();}
static uint64_t rotHz() {return HZ;}
static uint64_t gCtr = 0x84448004u;   // DminLine 4: 64 bytes
static uint64_t rotLine() {return nlt_line(gCtr);}
struct Thread {const void *event = nullptr; bool asserted = false, woken = false, timed = false; std::chrono::steady_clock::time_point deadline; unsigned core = 0;};
typedef Thread *thread_t;
static thread_local Thread self;
static std::mutex schedLock; static std::condition_variable schedWake; static std::vector<Thread *> threads;
static unsigned rotCore() {return self.core;}
typedef void *event_t; typedef int wait_result_t; typedef int kern_return_t; typedef unsigned mach_msg_type_number_t; typedef int integer_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
typedef struct Cpu {unsigned aff;} *processor_t;
struct thread_extended_info_data_t {int pth_curpri, pth_priority;}; typedef void *thread_info_t;
enum {THREAD_UNINT = 0, THREAD_AWAKENED = 0, THREAD_TIMED_OUT = 1, KERN_SUCCESS = 0, THREAD_EXTENDED_INFO = 5, THREAD_EXTENDED_INFO_COUNT = 1, BASEPRI_PREEMPT = 92, kMillisecondScale = 1000000};
#define THREAD_CONTINUE_NULL nullptr
#define PROCESSOR_NULL nullptr
static Cpu cpus[8] = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}};
static bool noCpu;
static int ml_get_cpu_number(unsigned mpidr) {return noCpu ? -1 : int(mpidr >> 8);}
static processor_t cpu_to_processor(int c) {return &cpus[c];}
static processor_t thread_bind(processor_t p) {if (p) self.core = p->aff; return nullptr;}
static thread_t current_thread() {return &self;}
static void thread_set_thread_name(thread_t, const char *) {}
static void thread_deallocate(thread_t) {}
static void thread_terminate(thread_t) {std::unique_lock<std::mutex> l(schedLock); schedWake.wait(l, [] {return false;});}
static int thread_info(thread_t, int, thread_info_t, mach_msg_type_number_t *) {return KERN_SUCCESS;}
static void enlist() {for (Thread *t : threads) if (t == &self) return; threads.push_back(&self);}
static int assert_wait(event_t e, int) {std::lock_guard<std::mutex> l(schedLock); enlist(); self.event = e; self.asserted = true; self.woken = self.timed = false; return 0;}
static int assert_wait_deadline(event_t e, int, uint64_t ms) {assert_wait(e, 0); std::lock_guard<std::mutex> l(schedLock); self.timed = true; self.deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms); return 0;}
static void clear_wait(thread_t, int) {std::lock_guard<std::mutex> l(schedLock); self.asserted = false;}
static int thread_block(std::nullptr_t) {
    std::unique_lock<std::mutex> l(schedLock);
    if (!self.asserted) return THREAD_AWAKENED;
    bool ok = true;
    if (self.timed) ok = schedWake.wait_until(l, self.deadline, [] {return self.woken;}); else schedWake.wait(l, [] {return self.woken;});
    self.asserted = false; return ok ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
static std::atomic<int> dropWakes;   // this many wake-ups get lost: the worker sleeps past the bound
static void thread_wakeup(event_t e) {
    if (dropWakes > 0) {--dropWakes; return;}
    std::lock_guard<std::mutex> l(schedLock); for (Thread *t : threads) if (t->asserted && t->event == e) t->woken = true; schedWake.notify_all();
}
static std::atomic<unsigned> made; static bool createFails;
static int kernel_thread_start_priority(thread_continue_t f, void *context, int priority, thread_t *) {
    CHECK(priority == BASEPRI_PREEMPT); if (createFails) return 1;
    ++made; std::thread([f, context] {f(context, 0);}).detach(); return KERN_SUCCESS;
}
static std::atomic<unsigned> boundMs{3000};   // the hand-off's 100 ms: long, so that a busy host is not a late worker, but a lost wake-up still shows
static void clock_interval_to_deadline(unsigned n, unsigned scale, uint64_t *out) {CHECK(n == 100 && scale == kMillisecondScale); *out = boundMs;}
static bool mayBlock = true;
static int get_preemption_level() {return mayBlock ? 0 : 1;}
static bool ml_get_interrupts_enabled() {return true;}
static bool ml_at_interrupt_context() {return false;}
static unsigned gRotMode = 4;
static unsigned rotStatsMode() {return gRotMode;}
static volatile uint32_t *native_legacy_rot_stats;

// ---- the cache model
static const uint32_t W = 256, H = 128; static const uint64_t STRIDE = W * 4 + 64, TAIL = 5 * 4096;
static const uint64_t MAPPED = STRIDE * H + TAIL;
static unsigned char *view, *dram; static std::vector<unsigned char> dirty;   // per line
struct Call {uint64_t at, bytes; unsigned core;};
static std::mutex callLock; static std::vector<Call> calls;
static std::atomic<unsigned> slowCore, slowUs; static std::atomic<unsigned> jitter{1};
static void flush_dcache64(addr64_t a, unsigned n, bool phys) {
    CHECK(!phys && n);
    if (slowUs && self.core == slowCore) usleep(slowUs); else usleep((jitter = jitter * 1103515245u + 12345u) >> 16 & 255);
    {std::lock_guard<std::mutex> l(callLock); calls.push_back({a - uint64_t(uintptr_t(view)), n, self.core});}
    const uint64_t from = (a - uint64_t(uintptr_t(view))) & ~uint64_t(63), end = a - uint64_t(uintptr_t(view)) + n;
    CHECK(from < MAPPED);
    for (uint64_t l = from; l < end && l < MAPPED; l += 64) {
        const size_t len = size_t(MAPPED - l < 64 ? MAPPED - l : 64);
        if (dirty[size_t(l / 64)]) {memcpy(dram + l, view + l, len); dirty[size_t(l / 64)] = 0;}
        memcpy(view + l, dram + l, len);
    }
}
#include "rot-workers.inc"

struct OriginalLegacySwapRequest {int x;};
struct Map {std::vector<unsigned char> m; uint64_t getVirtualAddress() {return uint64_t(uintptr_t(m.data()));} uint64_t getLength() {return m.size();}};
static void topObserved(unsigned event, uint64_t a, uint64_t b) {native_legacy_top_observed(event, a, b);}
struct Display {
    Map boot; Map *bootMapping = &boot; void *topSync = this; uint32_t turnPhase = NLT_P_IDLE;   // a GPU turn is out: not IDLE
#include "turn.inc"
#include "time-methods.inc"
};
static Display *D;
static uint32_t pixel(uint32_t x, uint32_t y, uint32_t f) {return f << 24 | y << 12 | x;}
static void gpuDraws(uint32_t f) {for (uint32_t y = 0; y < H; ++y) for (uint32_t x = 0; x < W; ++x) {const uint32_t v = pixel(x, y, f); memcpy(dram + y * STRIDE + x * 4, &v, 4);}}
// One frame as kickOnce runs it (the order there: tools/thor-top-check.py, Test/check-scaled-swap.py): flush, then turn and store. Returns wrong pixels.
static unsigned frame(uint32_t f, bool plain = true) {
    gpuDraws(f); calls.clear();
    const unsigned mode = Display::topFlushMode(); const uint64_t va = uint64_t(uintptr_t(view));
    if (mode == NLT_FL_ALL) flush_dcache64(va, unsigned(MAPPED), false); else Display::topFlush(va, MAPPED, STRIDE, W, H, plain, mode);
    uint64_t rotated = 0; unsigned ran = 9, core = 0, end = 0;
    CHECK(D->turnToScanoutWorkers(view, MAPPED, STRIDE, W, H, H * 4, 3, gRotMode == 5 ? 3 : 2, &rotated, &ran, &core, &end));
    unsigned bad = 0;
    for (uint32_t y = 0; y < H; ++y) for (uint32_t x = 0; x < W; ++x) {uint32_t v; memcpy(&v, D->boot.m.data() + (uint64_t(x) * H + (H - 1 - y)) * 4, 4); bad += v != pixel(x, y, f);}
    return bad;
}
static uint64_t flushed() {uint64_t n = 0; for (auto &c : calls) n += c.bytes; return n;}
static bool bound(unsigned k) {return __atomic_load_n(&gRot.ready[k], __ATOMIC_ACQUIRE);}
static bool ready() {return bound(0) && bound(1) && bound(2);}
// Every worker sleeps on its own event (a worker still on its way there would see a post without a wake-up).
static void settle() {for (unsigned n = 0; n < 3;) {usleep(200); std::lock_guard<std::mutex> l(schedLock); n = 0; for (Thread *t : threads) n += t->asserted && !t->woken && !t->timed;}}

static void plans() {
    for (uint64_t va : {uint64_t(0x10000), uint64_t(0x10004), uint64_t(0x1003c)}) for (uint32_t w : {1u, 16u, 31u, 1920u}) for (uint32_t h : {1u, 2u, 7u, 1080u})
        for (uint64_t pad : {0u, 4u, 64u, 128u}) for (unsigned n = 1; n <= 3; ++n) for (uint64_t more : {uint64_t(0), uint64_t(4096)}) {
            const uint64_t stride = w * 4u + pad, last = stride * (h - 1) + w * 4u, mapped = last + more;
            nlt_span s[3] = {}; const unsigned k = nlt_flush_plan(va, mapped, stride, w, h, 64, n, s);
            CHECK(k >= 1 && k <= n && s[0].at == (va & ~uint64_t(63)));
            uint64_t at = s[0].at;
            for (unsigned i = 0; i < k; ++i) {CHECK(s[i].at == at && s[i].bytes && !(s[i].at & 63) && !(s[i].bytes & 63) && (!i || !(at & 4095))); at += s[i].bytes;}
            CHECK(at >= va + last && at < va + (stride * h < mapped ? stride * h : mapped) + 64);
            if (n == 3 && h == 1080 && w == 1920) for (unsigned i = 0; i < 3; ++i) CHECK(k == 3 && s[i].bytes > at / 4 - s[0].at / 4 && s[i].bytes < (at - s[0].at) / 3 + 8192);
        }
    nlt_span s[3];
    CHECK(nlt_flush_plan(0x10000, 7680u * 1080u, 7680, 1920, 1080, 64, 1, s) == 1 && s[0].bytes == 7680u * 1080u);
    CHECK(!nlt_flush_plan(0, 1 << 20, 256, 64, 64, 64, 1, s) && !nlt_flush_plan(4096, 1 << 20, 256, 0, 64, 64, 1, s) && !nlt_flush_plan(4096, 1 << 20, 256, 64, 0, 64, 1, s));
    CHECK(!nlt_flush_plan(4096, 1 << 20, 252, 64, 64, 64, 1, s) && !nlt_flush_plan(4096, 256 * 64 - 1, 256, 64, 64, 64, 1, s) && nlt_flush_plan(4096, 256 * 64, 256, 64, 64, 64, 1, s) == 1);
    CHECK(!nlt_flush_plan(4096, 1 << 20, 256, 64, 64, 32, 1, s) && !nlt_flush_plan(4096, 1 << 20, 256, 64, 64, 128, 1, s) && !nlt_flush_plan(4096, 1 << 20, 256, 64, 64, 64, 0, s) && !nlt_flush_plan(4096, 1 << 20, 256, 64, 64, 64, 4, s));
    CHECK(!nlt_flush_plan(4096, 1ull << 32, 256, 64, 64, 64, 1, s) && !nlt_flush_plan(~0ull - 100, 1 << 20, 256, 64, 64, 64, 1, s) && !nlt_flush_plan(4096, 1ull << 31, 2u << 20, 64, 64, 64, 1, s) &&
          !nlt_flush_plan(4096, 1ull << 31, 1 << 17, 16385, 1, 64, 1, s) && !nlt_flush_plan(4096, 1ull << 31, 64, 1, 16385, 64, 1, s));
    for (unsigned n = 1; n <= 3; ++n) CHECK(!nlt_flush_plan(~0ull - 16390, 16384, 256, 64, 64, 64, n, s));   // the last line would end at 2^64
    CHECK(nlt_line(0x84448004u) == 64 && nlt_line(0x80038003u) == 32 && nlt_line(0x80058003u) == 128 && nlt_line(0) == 4);
}
static void switches() {
    CHECK(oids.size() == 9u && !strcmp(oids[2]->oid_name, "thor_top_flush") && !strcmp(oids[3]->oid_name, "thor_top_time") && !strcmp(oids[4]->oid_name, "thor_top_reset"));
    CHECK(get(2) == 0 && Display::topFlushMode() == 0);
    for (int v : {1, 2, 0}) CHECK(!put(2, v) && get(2) == v && Display::topFlushMode() == unsigned(v));
    CHECK(!put(2, 2)); for (int v : {-1, 3, 1000}) CHECK(put(2, v) == EINVAL && get(2) == 2); CHECK(put(2, 1, 8) == EINVAL && get(2) == 2 && !put(2, 0));
    CHECK(put(3, 1) == EPERM && get(4) == 0 && put(4, 0) == EINVAL && put(4, 2) == EINVAL && put(4, 1, 1) == EINVAL && get(4) == 0);
    CHECK(THOR_TOP_EV_TIME == NLT_EV_TIME && THOR_TOP_EV_MODE == NLT_EV_MODE && THOR_TOP_EV_FLUSHED == NLT_EV_FLUSHED && THOR_TT_STAMPS == NLT_T_WORDS && THOR_TT_RETIRE == NLT_T_RETIRE &&
          THOR_TT_SEGS == NLT_T_WORDS - 1 && THOR_TT_PARTS == NLT_PARTS && NLT_C_WORDS == 3 + THOR_TT_PARTS && THOR_TT_MODES == NLT_FL_SPLIT + 1 && NLT_T_NEXT == THOR_TT_STAMPS - 1 && NLT_T_GPUEND == NLT_T_RETIRE + 1);
    thor_tt_rec *keep = static_cast<thor_tt_rec *>(malloc(sizeof(thor_tt_rec))); memcpy(static_cast<void *>(keep), &gState->time, sizeof *keep);
    for (auto &v : gState->time.c) v = 0xffffffffu;
    for (auto &v : gState->time.flush_n) v = 0xffffffffu;
    for (auto &v : gState->time.why) v = 0xffffffffu;
    for (auto &v : gState->time.ticks) v = ~0ull;
    for (auto &v : gState->time.flush_us) v = 0xfffffffeull * 0xffffffffull;
    for (auto &v : gState->time.part_us) v = 0xfffffffeull * 0xffffffffull;
    gState->time.hz = 1; const std::string s = row(); CHECK(s.size() > 400 && s.size() + 220 < THOR_TT_CAP && s.find(" part=4294967294/4294967294/4294967294") != std::string::npos);
    memcpy(static_cast<void *>(&gState->time), keep, sizeof *keep); free(keep);
}
// Frames with random stage lengths; the next swap arrives before or after this one retired. A second account, kept here, must agree.
static void timeline() {
    static const char *const names[13] = {"queue", "kick", "fence", "prep", "map", "flush", "rot", "store", "unmap", "retire", "gpu", "next", "iv"};
    static const unsigned marks[] = {NLT_T_READY, NLT_T_MAP0, NLT_T_MAP1, NLT_T_FLUSH, NLT_T_ROT, NLT_T_STORE, NLT_T_FIN};
    Display &d = *D; OriginalLegacySwapRequest r[3] = {}; uint32_t x = 99; auto rnd = [&](uint32_t n) {x = x * 1103515245u + 12345u; return (x >> 8) % n;};
    uint64_t want[13] = {}; std::vector<uint64_t> all[13]; unsigned n = 0, early = 0, idle = 0, beside = 0;
    uint64_t arrive = 0, retiredBefore = 0; T = 1000000; d.topArrive(&r[0]); arrive = T;
    for (unsigned i = 0; i < 3000; ++i) {
        uint64_t s[13]; s[0] = arrive; s[1] = retiredBefore > arrive ? retiredBefore : arrive;
        if (T < s[1]) T = s[1];
        T += rnd(2000); d.topTimeKick(&r[i % 3]); s[2] = T;
        if (i % 4 == 0) {T += rnd(3000); d.topTimeKick(&r[i % 3]);}   // another look at a swap that waits
        const bool ahead = rnd(3) == 0; const unsigned when = rnd(7); uint64_t next = 0;
        for (unsigned m = 0; m < 7; ++m) {
            T += rnd(20000);
            if (ahead && when == m) {next = T; d.topArrive(&r[(i + 1) % 3]); T += rnd(500);}
            d.topMark(marks[m], marks[m] == NLT_T_ROT && i % 2 ? T - 1 : 0); s[3 + m] = marks[m] == NLT_T_ROT && i % 2 && T - 1 >= s[2 + m] ? T - 1 : T;
            if (marks[m] == NLT_T_ROT && i % 2 && T - 1 < s[2 + m]) {d.topMark(NLT_T_ROT); s[3 + m] = T;}
        }
        // every third frame a GPU turn: the copy ends after the retire, before or after the next swap arrives
        const bool gpu = i % 3 == 1; d.turnPhase = gpu ? NLT_P_FLIGHT : NLT_P_IDLE;
        T += rnd(9000); d.topTimeEnd(); s[10] = s[11] = retiredBefore = T; CHECK(!d.topT[NLT_T_GPUEND] == gpu);
        if (gpu && i % 2) {T += rnd(60000); d.topTimeCopied(T); d.turnPhase = NLT_P_IDLE; s[11] = retiredBefore = T; T += 7; d.topTimeCopied(T);}   // only the first end counts
        if (!next) {T += i % 50 == 49 ? HZ : rnd(120000); next = T; d.topArrive(&r[(i + 1) % 3]);}
        if (gpu && !(i % 2)) {T += rnd(60000); d.topTimeCopied(T); d.turnPhase = NLT_P_IDLE; s[11] = retiredBefore = T; ++beside;}
        s[12] = arrive = next;
        if (next - s[0] >= HZ / 20) {++idle; continue;}
        ++n; early += s[10] > next; uint64_t sum = 0;
        for (unsigned k = 0; k < 12; ++k) {const uint64_t a = s[k] < next ? s[k] : next, b = s[k + 1] < next ? s[k + 1] : next; want[k] += b - a; all[k].push_back(b - a); sum += b - a;}
        CHECK(sum == next - s[0]); want[12] += sum; all[12].push_back(sum);
    }
    T += 10; d.topTimeKick(&r[3000 % 3]);
    const thor_tt_rec &t = gState->time; uint64_t segs = 0; unsigned means = 0;
    for (unsigned k = 0; k < 12; ++k) segs += t.ticks[k];
    CHECK(segs == t.ticks[12] && segs == want[12] && segs && want[10] && beside > 400);   // the segments are the whole interval, tick for tick
    for (unsigned k = 0; k < 13; ++k) {
        CHECK(t.ticks[k] == want[k]); const Three f = field(names[k]); if (k < 12) means += f.a;
        std::vector<uint64_t> &v = all[k]; for (auto &e : v) e = e * 1000000 / HZ; std::sort(v.begin(), v.end());
        const uint64_t p50 = v[(v.size() * 50 + 99) / 100 - 1], p90 = v[(v.size() * 90 + 99) / 100 - 1];
        CHECK(f.a == want[k] / n * 1000000 / HZ && f.b > p50 && f.b <= p50 + 100 && f.c > p90 && f.c <= p90 + 100);
    }
    CHECK(means <= field("iv").a && means + 13 >= field("iv").a);
    printf("timeline: %u intervals, %u with an early next swap, %u idle\n", n, early, idle);
    CHECK(field("n").a == n && field("early").a == early && field("idle").a == idle && !field("bad").a && !field("skip").a && n > 2500 && early > 500 && idle >= 20);
    // a frame without a timeline ends the interval before it and begins none; a dropped swap too
    d.topTimeSkip(); CHECK(field("skip").a == 1u && !d.topTimed); T += 100; d.topMark(NLT_T_READY); d.topTimeEnd(); CHECK(!d.topTimed);
    d.topArrive(&r[0]); d.topTimeKick(&r[0]); CHECK(field("skip").a == 1u); T += 100; d.topArrive(&r[1]); d.topTimeKick(&r[1]); CHECK(field("skip").a == 2u && field("n").a == n);
    // the same address again before anything retired: a new swap, not another look
    T += 100; d.topArrive(&r[1]); d.topTimeKick(&r[1]); CHECK(field("skip").a == 3u && d.topT[NLT_T_ARRIVE] == T);
    // an unknown swap is not timed; a copy tried again keeps the first READY
    OriginalLegacySwapRequest other{}; d.topTimeKick(&other); CHECK(!d.topTimed && field("skip").a == 4u);
    T += 50; d.topArrive(&r[2]); d.topTimeKick(&r[2]); T += 5; d.topMark(NLT_T_READY); const uint64_t first = T; T += 500; d.topMark(NLT_T_READY); CHECK(d.topT[NLT_T_READY] == first);
    // stamps out of order are refused
    uint64_t t0[13]; for (unsigned i = 0; i < 13; ++i) t0[i] = 100 + i; t0[5] = 90; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), HZ); CHECK(field("bad").a == 1u);
    t0[5] = 105; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), 0); CHECK(field("bad").a == 2u); t0[0] = 0; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), HZ); CHECK(field("bad").a == 3u);
    // the border: 49999 us counts, 50000 does not
    for (unsigned i = 0; i < 13; ++i) t0[i] = 1000;
    t0[12] = 1000 + HZ / 20 - 1; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), HZ); CHECK(field("n").a == n + 1);
    t0[12] = 1000 + HZ / 20; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), HZ); CHECK(field("n").a == n + 1 && field("idle").a == idle + 1);
    // the reset: empty at once, the switch stays, the next frame counts from zero
    CHECK(!put(2, 1) && !put(4, 1) && get(4) == 1); CHECK(!field("n").a && !field("iv").a && !field("skip").a && field("mode").a == 1u && gState->time.c[TTT_N]);
    t0[12] = 2000; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), HZ); CHECK(field("n").a == 1u && field("iv").a == 52u && field("iv").b == 100u && field("next").a == 52u && !field("bad").a && !field("idle").a);
    for (auto &h : gState->time.hist) {unsigned sum = 0; for (auto v : h) sum += v; CHECK(sum == 1u);}
    CHECK(!put(4, 1)); t0[12] = 1000 + HZ / 1000; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(t0)), HZ); CHECK(field("iv").a == 1000u && field("iv").b == 1100u && field("iv").c == 1100u);   // one value is every percentile
    CHECK(!put(2, 0));
    // a reader while the writer is inside gives up; readers beside a writer see whole records only
    ++gState->time.seq; {sysctl_req q{nullptr, 0, {}}; CHECK(oids[3]->oid_handler(oids[3], nullptr, 0, &q) == EAGAIN && q.out.empty());} ++gState->time.seq;
    CHECK(!put(4, 1)); std::atomic<bool> stop{false};
    std::thread writer([&] {uint64_t w[13]; for (uint64_t i = 1; !stop; ++i) {for (unsigned k = 0; k < 13; ++k) w[k] = 1000 + k * 1920; native_legacy_top_observed(NLT_EV_TIME, uint64_t(uintptr_t(w)), HZ); if (i % 64 == 0) usleep(50);}});
    for (unsigned i = 0; i < 300; ++i) {
        if (i % 100 == 50) (void)put(4, 1);
        thor_tt_view o; if (!thor_tt_read(&gState->time, &o)) continue;
        CHECK(!o.c[TTT_N] || (o.v[12][0] == 1200u && o.v[0][0] == 100u && o.v[12][1] == 1300u && o.v[4][2] == 200u));
    }
    stop = true; writer.join(); CHECK(!put(4, 1));
}
static void flushes() {
    virtualTime = false; self.core = 1; uint32_t f = 1; const uint64_t rows = STRIDE * H;
    // mode 0: the whole allocation in one call, and no worker beyond fb-rot's own is made
    rotWorkersMake(4); while (!bound(0)) usleep(100);
    CHECK(made == 1u); CHECK(!frame(f++) && calls.size() == 1u && !calls[0].at && calls[0].bytes == MAPPED && calls[0].core == 1u && made == 1u);
    // the model: without a flush the turn shows the older frame
    gpuDraws(f++); {uint64_t ro = 0; unsigned a, b, c; CHECK(D->turnToScanoutWorkers(view, MAPPED, STRIDE, W, H, H * 4, 3, 2, &ro, &a, &b, &c)); uint32_t v; memcpy(&v, D->boot.m.data(), 4); CHECK(v >> 24 == f - 2);}
    // mode 1: the rows, in one call on the caller
    CHECK(!put(2, 1)); CHECK(!frame(f++) && calls.size() == 1u && !calls[0].at && calls[0].bytes == rows && calls[0].core == 1u && made == 1u); CHECK(gState->time.flush_n[1] == 1u && !gState->time.why[0] && !gState->time.why[1]);
    // mode 2: the first frame makes the two other workers and runs as mode 1 until all three are bound
    CHECK(!put(2, 2)); CHECK(!frame(f++) && made == 3u); while (!ready()) usleep(100);
    const uint32_t split = gState->time.flush_n[2]; CHECK(!frame(f++) && calls.size() == 3u && flushed() == rows && gState->time.flush_n[2] == split + 1 && gRot.job[1].ok == 1 && gRot.job[1].flushBytes);   // a flush job runs no band
    {unsigned cores = 0; for (auto &c : calls) cores |= 1u << c.core; CHECK(cores == (1u << 7 | 1u << 5 | 1u << 3));}
    // many frames, each worker in turn slow, the turn on one worker and on three
    for (unsigned mode : {4u, 5u}) for (unsigned slow : {9u, 7u, 5u, 3u}) {gRotMode = mode; slowCore = slow; slowUs = slow == 9u ? 0 : 3000; for (unsigned i = 0; i < 12; ++i) {CHECK(!frame(f++ & 255)); CHECK(calls.size() == 3u);}}
    slowUs = 0; gRotMode = 4; const uint32_t done = gState->time.flush_n[2]; CHECK(done == split + 97 && !gState->time.why[0] && gState->time.why[1] <= 1u && made == 3u && gState->time.part_us[0]);
    volatile uint32_t *w = native_legacy_rot_wblock(native_legacy_rot_stats) + NLR_ROT_WG;
    CHECK(!w[3] && !w[4]);
    // a worker that never woke: its part is taken back after the bound; one that is slower than the bound is waited for
    boundMs = 25; settle(); dropWakes = 3; CHECK(!frame(f++ & 255) && calls.size() == 3u && w[3] == 3u); for (auto &c : calls) CHECK(c.core == 1u);
    slowCore = 5; slowUs = 70000; CHECK(!frame(f++ & 255) && calls.size() == 3u && w[4] >= 1u && w[5] >= 1u && gState->time.flush_n[2] == done + 2); slowUs = 0; boundMs = 3000;
    // refused hand-offs: caller may not block, a hand-off runs, no worker mode, a worker not bound: the rows on the caller, all of them
    const uint32_t one = gState->time.flush_n[1], why = gState->time.why[1]; auto alone = [&] {CHECK(flushed() == rows); for (auto &c : calls) CHECK(c.core == 1u);};
    mayBlock = false; CHECK(!frame(f++ & 255)); alone(); mayBlock = true;
    gRot.busy = 1; CHECK(!frame(f++ & 255)); alone(); CHECK(gRot.busy == 1u); gRot.busy = 0;
    gRotMode = 2; CHECK(!frame(f++ & 255)); alone(); gRotMode = 4;
    __atomic_store_n(&gRot.ready[2], 0u, __ATOMIC_RELEASE); CHECK(!frame(f++ & 255)); alone(); __atomic_store_n(&gRot.ready[2], 1u, __ATOMIC_RELEASE);
    CHECK(gState->time.flush_n[1] == one + 4 && gState->time.why[1] == why + 4 && made == 3u);
    // shapes: the whole allocation, counted
    for (int m : {1, 2}) {CHECK(!put(2, m)); const uint32_t z = gState->time.flush_n[0], sh = gState->time.why[0]; CHECK(!frame(f++ & 255, false) && calls.size() == 1u && calls[0].bytes == MAPPED && !calls[0].at);
        gCtr = 0x80058003u; CHECK(!frame(f++ & 255) && calls[0].bytes == MAPPED); gCtr = 0x84448004u; CHECK(gState->time.flush_n[0] == z + 2 && gState->time.why[0] == sh + 2);}
    // a dirty line is written back, never dropped
    {CHECK(!put(2, 2)); gpuDraws(3); const uint32_t v = 0xabcdef01u; memcpy(view + 4096, &v, 4); dirty[64] = 1; Display::topFlush(uint64_t(uintptr_t(view)), MAPPED, STRIDE, W, H, true, 2); uint32_t g; memcpy(&g, dram + 4096, 4); CHECK(g == v && !dirty[64]);}
    // the switch counts from the next frame; reported times
    CHECK(!put(2, 0)); CHECK(!frame(f++ & 255) && calls.size() == 1u && calls[0].bytes == MAPPED);
    uint64_t part[3] = {HZ / 1000, HZ / 500, HZ / 250}; CHECK(!put(4, 1)); Display::topFlushed(2, 0, HZ / 100, part); Display::topFlushed(1, 2, HZ / 200, nullptr);
    const std::string s = row(); CHECK(s.find(" 0:0/0 1:1/5000 2:1/10000 shape=0 worker=1 part=1000/2000/4000") != std::string::npos);
}
int main(int argc, char **) {
    thor_top_probe(10); if (!gState) return 2;
    Display d{}; D = &d; d.boot.m.resize(W * H * 4); dirty.resize(MAPPED / 64 + 1);
    view = static_cast<unsigned char *>(IOMallocAligned(MAPPED, 16384)); dram = static_cast<unsigned char *>(IOMallocAligned(MAPPED, 16384)); memset(view, 0, MAPPED); memset(dram, 0, MAPPED);
    volatile uint32_t *st = static_cast<volatile uint32_t *>(calloc(NLR_ROT_WORDS4, 4)); st[4] = uint32_t(HZ); st[5] = NLR_ROT_NV; st[0] = NLR_ROT_MAGIC; native_legacy_rot_stats = st;
    if (argc < 2) {plans(); switches(); timeline();}
    flushes();
    printf("thor-top-time: %ld checks, %ld failures\n", checks.load(), failures.load()); fflush(stdout); _exit(failures != 0);   // the workers never end
}
