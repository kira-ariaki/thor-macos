// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of the start build (THOR_ADSP_START): the real AdspProbe.cpp, ThorAdsp.cpp, ShengQrtr.c and protocol cores over simulated memory,
// time, boot arguments, firmware files, power controller, AOSS mailbox, secure world and DSP. Every scenario is one boot in a child process.
// No secure call number, address or message in here comes from the code under test. Run by package/tests/thor_adsp_start_host.sh.
#include "thor-adsp-host/kernel.h"
#include "thor-adsp-host/power.h"
#include <algorithm>
#include <map>
#include <stdarg.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <ucontext.h>
#include <memory>
#include <functional>
#include <string>
#include <vector>
#ifndef THOR_ADSP_START
#error "this test is for the start build"
#endif
static bool hostWatch();
#define THOR_ADSP_HOST_WATCH hostWatch
#define THOR_ADSP_HOST_SMC hostSmc
namespace {struct ScmResult; ScmResult hostSmc(uint32_t, uint32_t, uint64_t, uint64_t, uint64_t);}
#ifndef __aarch64__
#define volatile(...) volatile("")
#endif
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wuninitialized"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#include "AdspProbe.cpp"
#pragma GCC diagnostic pop
#undef volatile
#include "ThorInputBoard.h"
#include "ThorKeys.h"
#include "ThorBatt.h"
#include "thor_batt_faults.h"
#include "ThorLowBat.h"
#include "thor_lowbat_faults.h"
extern "C" volatile uint32_t native_thor_lowbat[TLOW_WORDS];
extern "C" void thor_lowbat_probe(void);
extern "C" volatile uint32_t native_thor_batt[TBAT_WORDS];
extern "C" volatile int32_t native_thor_batt_class;
struct Shared {unsigned checks, failures;};
static Shared *gShared;
static const char *gName = "";
#define CHECK(x) do {++gShared->checks; if (!(x)) {if (++gShared->failures < 40) printf("FAIL %s: line %d: %s\n", gName, __LINE__, #x);}} while (0)

// ---- the world ----
enum {P_SMEM, P_MUTEX, P_IPCC, P_AOSS, P_RSC, P_CMDDB, P_DTB, P_DSP, P_COUNT};
struct Page {uint64_t phys, bytes; uint8_t *at;};
static Page gPages[P_COUNT] = {{0x81d00000, 0x200000, nullptr}, {0x1f43000, 0x1000, nullptr}, {0x408000, 0x1000, nullptr}, {0xc300000, 0x1000, nullptr},
                               {0x17a20000, 0x10000, nullptr}, {0x81c60000, 0x20000, nullptr}, {0x9e980000, 0x80000, nullptr}, {0x9ea00000, 0x4080000, nullptr}};
struct Call {uint32_t command, args; uint64_t a, b, c;};
struct Scenario {
    const char *args = "thor-adsp=2";
    int failCall = -1;            // index of the secure call that is refused
    bool ready = true, fatalFirst = false, handover = true, tcsBusy = false, noAck = false, staleBits = false, fastVote = false, oldIrq = false, short443 = false, short478 = false, deaf = false, stuckMailbox = false, runOverlap = false;
    uint32_t fatalAt = 0;         // s after the release
    std::function<void()> memory, atOpen;   // before the boot; when the firmware is opened
    bool badDsp = false, badDtb = false, spanDsp = false, shortDsp = false, spanDtb = false, lowDsp = false, missing = false, corruptTail = false;
    uint32_t runFor = 400;        // s after the release
    std::function<bool(uint32_t opcode, uint32_t property, int32_t &value, uint32_t &result, uint32_t &delayMs)> pmic;   // false: no answer
    bool chatter = false;         // UCSI, altmode and notification messages nobody asked for
    int32_t batteryClass = 2;     // what LegacyDisplayProbe.cpp left for thor-batt=2
    bool noObject = false;        // the power source cannot be made
    uint32_t downAt = 0, upAt = 0;   // s after the release: the battery channel goes down, and up again (0: never)
    bool noLog = false;           // BootLog.c has no window
    int failThread = -1;          // index of the kernel thread that cannot be made
    enum Late {kTimer, kBeforeLock, kAfterLock, kSleep};
    std::function<uint32_t(Late)> late;   // ms the battery client gets the processor late: when the time of a wait or a sleep is over, before it takes a lock, after it gave one back
};
static Scenario S;
static const char *gArgs;
static uint64_t gNow, gReleased;
static unsigned gWritable, gThreads, gBatteryStarts, gFwOpens, gShutdownCalls;
static std::vector<Call> gCalls;
static std::vector<std::pair<uint32_t, uint32_t>> gVotes;
static std::vector<std::string> gMail;
struct Thread {ucontext_t context; thread_continue_t f; void *arg; event_t event; uint64_t until; bool waiting, done; std::unique_ptr<uint8_t[]> stack;};
static std::vector<std::unique_ptr<Thread>> gThreadList;
static Thread *gCurrent, *gClientThread;   // the running one; the battery client, whatever its number
static ucontext_t gScheduler;
static void (*gIpccHandler)(void *);
static std::vector<uint32_t> gSpis;
static bool gLockHeld;
task_t kernel_task;
struct sysctl_oid_list sysctl__kern_children;
static std::vector<uint64_t> gPowerOff;   // ms; s9u_poff_lowbat
static unsigned roundNow, actRound;       // of the latest question; at the power-off
static uint64_t roundMs, afterWaitMs, actRoundMs, actAfterWaitMs;   // the first question of the latest pass or look; of the latest look 6, the first after the wait for the log; both at the power-off
static unsigned gHalts;
static uint32_t r32(unsigned p, uint32_t at) {uint32_t v; memcpy(&v, gPages[p].at + at, 4); return v;}
static void w32(unsigned p, uint32_t at, uint32_t v) {memcpy(gPages[p].at + at, &v, 4);}
static void put16(uint8_t *p, unsigned v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);}
static void put32(uint8_t *p, uint32_t v) {put16(p, v & 0xffff); put16(p + 2, v >> 16);}
static uint32_t get32(const uint8_t *p) {uint32_t v; memcpy(&v, p, 4); return v;}
constexpr uint32_t kToc = 0x1ff000, kPart = 0x10000, kPartSize = 0x40000;

// firmware images: header table, hash segment, two relocatable load segments that span exactly the carve-out
static std::vector<uint8_t> image(uint32_t base, uint32_t span, uint8_t fill) {
    std::vector<uint8_t> f(0x3000);
    memcpy(f.data(), "\x7f" "ELF", 4); f[4] = 1; f[5] = 1;
    put32(&f[28], 52); put16(&f[42], 32); put16(&f[44], 4);
    const uint32_t h[4][6] = {{0, 0, 0, 52 + 128, 0, 7u << 24}, {0, 0x800, 0, 0x100, 0, 2u << 24},
                              {1, 0x1000, base, 0x1000, 0x1000, 1u << 27 | 5}, {1, 0x2000, base + span - 0x1000, 0x1000, 0x1000, 1u << 27 | 6}};
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t *p = &f[52 + 32 * i];
        put32(p, h[i][0]); put32(p + 4, h[i][1]); put32(p + 12, h[i][2]); put32(p + 16, h[i][3]); put32(p + 20, h[i][4]); put32(p + 24, h[i][5]);
    }
    for (uint32_t i = 0x800; i < 0x3000; ++i) f[i] = (uint8_t)(fill + i * 7);
    return f;
}
static uint64_t sumOf(uint64_t s, const uint8_t *p, size_t n) {for (size_t i = 0; i < n; ++i) s = (s ^ p[i]) * 1099511628211ull; return s;}
static uint64_t metaSum(const std::vector<uint8_t> &f) {return sumOf(sumOf(14695981039346656037ull, f.data(), 52 + 128), f.data() + 0x800, 0x100);}
static std::vector<uint8_t> gGoodDsp, gGoodDtb, gDsp, gDtb;
struct File {std::vector<uint8_t> *data;};

// the DSP's end of the link
static QcomGlink gPeer;
static bool gPeerUp;
static uint8_t gPeerStore[2][8 * 1200];
static QcomGlinkChannel *gPeerRouter, *gPeerPmic;
static unsigned gHellos;
static std::vector<std::vector<uint8_t>> gPmicIn;
struct Answer {uint64_t at; std::vector<uint8_t> bytes; uint64_t request;};
static BattRecord gRecord;
static std::vector<Answer> gAnswers, gOnTheWay;   // not sent yet; sent, and not yet with the client
static void (*gClientReceive)(void *, const uint8_t *, uint32_t);
// In front of the client's callback: the moment an answer is handed over.
static void handedOver(void *context, const uint8_t *d, uint32_t n) {
    if (n == 24 && !gOnTheWay.empty() && !memcmp(d, gOnTheWay[0].bytes.data(), 24)) {
        gRecord.replied(gOnTheWay[0].request, gNow / 1000000, (int32_t)get32(d + 16), get32(d + 20));
        gOnTheWay.erase(gOnTheWay.begin());
    }
    gClientReceive(context, d, n);
}
// When the client sent its latest question; the battery channel holds one message at a time.
static uint64_t sentAt() {
    for (unsigned i = 0; i < gClientCount; ++i)
        if (!strcmp(gClients[i].name, "PMIC_RTR_ADSP_APPS")) return gClients[i].queue[(gClients[i].head + gClients[i].count + kQueue - 1) % kQueue].queued;
    return gNow;
}
static unsigned gInFlightMost;
static size_t gPmicAtHold = ~(size_t)0;
static int32_t batteryValue(uint32_t opcode, uint32_t property);
static void peerState(void *, QcomGlinkChannel *, int) {}
static void peerReceive(void *context, QcomGlinkChannel *, const uint8_t *d, uint32_t n) {
    if (context) {gPmicIn.emplace_back(d, d + n); 
        if (n != 24) return;
        int32_t value = batteryValue(get32(d + 8), get32(d + 16));
        uint32_t result = 0, delay = 0;
        const uint64_t request = gRecord.asked(get32(d + 8), get32(d + 16), sentAt() / 1000000);
        if (S.pmic && !S.pmic(get32(d + 8), get32(d + 16), value, result, delay)) return;
        Answer a = {gNow + delay * 1000000ull, std::vector<uint8_t>(24), request};
        put32(&a.bytes[0], 32778); put32(&a.bytes[4], 1); put32(&a.bytes[8], get32(d + 8)); put32(&a.bytes[12], get32(d + 16)); put32(&a.bytes[16], (uint32_t)value); put32(&a.bytes[20], result);
        gAnswers.push_back(a);
        std::stable_sort(gAnswers.begin(), gAnswers.end(), [](const Answer &x, const Answer &y) {return x.at < y.at;});   // late ones among them
        if (gAnswers.size() > gInFlightMost) gInFlightMost = (unsigned)gAnswers.size();
    }
    else if (n >= 8 && get32(d + 4) == 2) ++gHellos;
}
static bool gRing;
static void peerKick(void *) {gRing = true;}
static volatile uint8_t *smemItem(uint16_t id, uint32_t size, uint32_t *bytes) {
    const QcomSmem m = {gPages[P_SMEM].at, 0x200000};
    QcomSmemPartition p;
    uint32_t at = 0;
    if (qcom_smem_partition(&m, 0, 2, &p)) return nullptr;
    if (size) (void)qcom_smem_alloc(&m, &p, id, size);
    return qcom_smem_find(&m, &p, id, &at, bytes) ? nullptr : gPages[P_SMEM].at + at;
}
static void slaveKernel(uint32_t value) {
    uint32_t n;
    volatile uint8_t *in = smemItem(443, 344, &n);
    uint8_t *b = const_cast<uint8_t *>(in);
    put32(b, 0x504d5324); put32(b + 4, 1 | 1u << 8); put32(b + 8, 2); put32(b + 12, 16 | 1u << 16);
    memset(b + 20, 0, 16); memcpy(b + 20, "slave-kernel", 12); put32(b + 36, value);
}
static void ring(uint32_t id) {
    if (!gIpccHandler) return;
    w32(P_IPCC, 0x10, id); gIpccHandler(nullptr); w32(P_IPCC, 0x10, 0xffffffff);
}
static uint32_t gTrigger;
static void tick() {   // the other processors, once per wait of the code under test
    // AOSS
    if (!S.stuckMailbox) {
        if (r32(P_AOSS, 0x24) == 0xffff) w32(P_AOSS, 0x28, 0xffff);
        if (r32(P_AOSS, 0x2c) == 0xffff) {w32(P_AOSS, 0x14, 0xffff); w32(P_AOSS, 0x30, 0xffff);}
        if (r32(P_AOSS, 0x100)) {gMail.emplace_back(reinterpret_cast<char *>(gPages[P_AOSS].at + 0x104)); w32(P_AOSS, 0x100, 0);}
    }
    // RSC, layout of version 3: TCS 1 at 0xd00 + 672
    const uint32_t t = 0xd00 + 672;
    if (r32(P_RSC, 0xd08) & 2) {w32(P_RSC, 0xd04, 0); w32(P_RSC, 0xd08, 0);}   // irq_clear
    if (gTrigger == 1 && !S.noAck) {w32(P_RSC, t + 0x40, 0x10101); w32(P_RSC, t + 0x40 + 24, 0x10101); w32(P_RSC, 0xd04, 2); gTrigger = 2;}
    const std::pair<uint32_t, uint32_t> asked = {r32(P_RSC, t + 0x3c), r32(P_RSC, t + 0x3c + 24)};
    if (r32(P_RSC, t + 0x24) == 0x1010000 && (!gTrigger || gVotes.back() != asked)) {
        CHECK(r32(P_RSC, t + 0x38) == 0x30010 && r32(P_RSC, t + 0x38 + 24) == 0x30020 && r32(P_RSC, t + 0x2c) == 3);
        gVotes.push_back(asked);
        if (!S.staleBits) {w32(P_RSC, t + 0x40, 0x100); w32(P_RSC, t + 0x40 + 24, 0x100);}
        gTrigger = 1;
        if (S.fastVote) {w32(P_RSC, t + 0x40, 0x10101); w32(P_RSC, t + 0x40 + 24, 0x10101); w32(P_RSC, 0xd04, 2); gTrigger = 2;}
    }
    if (!r32(P_RSC, t + 0x24)) gTrigger = 0;
    // DSP
    if (!gReleased) return;
    const uint64_t since = gNow - gReleased;
    static uint32_t last = ~0u;
    uint32_t value = 0;
    if (S.fatalFirst && since > 200000000ull) value = 1;
    if (S.ready && !S.fatalFirst && since > 525000000ull) value = 2;
    if (value == 2 && S.handover && since > 900000000ull) value |= 4;
    if (S.fatalAt && since > S.fatalAt * 1000000000ull) value |= 1;
    if (value && value != last) {last = value; uint32_t n; if (S.short478) (void)smemItem(478, 8, &n); if (S.short443) (void)smemItem(443, 16, &n); slaveKernel(value); if (since % 2) ring(3u << 16 | 2);}   // sometimes only the look finds it
    if (!(value & 2)) return;
    uint32_t n = 0, fifo = 0;
    volatile uint8_t *d = smemItem(478, 0, &n), *txf = smemItem(479, 0, &fifo);
    if (!d || !txf || !smemItem(429, 0, &n)) return;
    volatile uint32_t *w = reinterpret_cast<volatile uint32_t *>(d);
    if (!gPeerUp) {
        uint32_t mine = 0;
        volatile uint8_t *rx = smemItem(480, 0x4000, &mine);
        qcom_glink_init(&gPeer, {&w[3], &w[2], rx, mine}, {&w[1], &w[0], txf, fifo}, peerKick, nullptr);
        static const QcomGlinkClient c = {peerState, peerReceive};
        gPeerRouter = qcom_glink_channel(&gPeer, "IPCRTR", 1200, 8, gPeerStore[0], &c, nullptr, 1);
        gPeerPmic = qcom_glink_channel(&gPeer, "PMIC_RTR_ADSP_APPS", 1024, 8, gPeerStore[1], &c, &gPeer, 1);
        qcom_glink_channel(&gPeer, "PMIC_LOGS_ADSP_APPS", 0, 0, nullptr, &c, nullptr, 1);
        gPeerUp = true;
        for (unsigned i = 0; i < gClientCount; ++i) if (!strcmp(gClients[i].name, "PMIC_RTR_ADSP_APPS")) {gClientReceive = gClients[i].client.receive; gClients[i].client.receive = handedOver;}
    }
    if (S.deaf && since > 60000000000ull && since < 160000000000ull) return;   // takes nothing, gives no intent back
    qcom_glink_poll(&gPeer);
    if (gThorHold && gPmicAtHold == ~(size_t)0) gPmicAtHold = gPmicIn.size();
    if (!gAnswers.empty() && gNow >= gAnswers[0].at && gPeerPmic->up) {
        CHECK(!qcom_glink_send(&gPeer, gPeerPmic, gAnswers[0].bytes.data(), 24));
        gOnTheWay.push_back(gAnswers[0]);
        gAnswers.erase(gAnswers.begin());
    }
    static unsigned flips;
    if ((S.downAt && !flips && since > S.downAt * 1000000000ull) || (S.upAt && flips == 1 && since > S.upAt * 1000000000ull)) {
        for (unsigned i = 0; i < gClientCount; ++i) if (!strcmp(gClients[i].name, "PMIC_RTR_ADSP_APPS")) gClients[i].client.state(gClients[i].context, flips != 0);
        ++flips;
        gRecord.restarted();
    }
    static uint64_t talked;
    if (S.chatter && gPeerPmic->up && gNow - talked > 7000000000ull) {
        talked = gNow;
        const uint32_t say[3][3] = {{32779, 2, 0x13}, {32780, 2, 0x16}, {32778, 2, 7}};
        for (const auto &w3 : say) {uint8_t m[16] = {}; for (unsigned i = 0; i < 3; ++i) put32(m + 4 * i, w3[i]); (void)qcom_glink_send(&gPeer, gPeerPmic, m, 16);}
    }
    if (gRing) {gRing = false; ring(3u << 16 | 0);}
}
// BootLog.c's writer: a round takes 300 ms and the next one starts 2 s after it.
static void bootLog() {
    static uint64_t next;
    static uint32_t seq;
    static bool running;
    if (S.noLog || gNow < next) return;
    if (running) thor_lowbat_log_end(native_thor_lowbat, seq); else seq = thor_lowbat_log_begin(native_thor_lowbat);
    next = gNow + (running ? 2000000000ull : 300000000ull);
    running = !running;
}
static void pass(uint64_t ns) {gNow += ns; tick(); bootLog();}
static bool hostWatch() {return gReleased ? gNow - gReleased > S.runFor * 1000000000ull : gNow > 900000000000ull;}
namespace {
ScmResult hostSmc(uint32_t command, uint32_t args, uint64_t a, uint64_t b, uint64_t c) {
    gCalls.push_back({command, args, a, b, c});
    if (command == 6) ++gShutdownCalls;
    if ((int)gCalls.size() - 1 == S.failCall) return {-1, 0};
    if (command == 5 && a == 1) gReleased = gNow + 1;
    return {0, 0};
}
}
extern "C" {
unsigned long gPhysBase = 0x8c0004000, gPhysSize = 0x272000000;
bool arm_vm_outside_range(unsigned i, uint64_t *b, uint64_t *e) {
    static const uint64_t runs[][2] = {{0x9b300000, 0x9bb00000}, {0xa2a80000, 0xa7000000}};
    if (i >= 2) return false;
    *b = runs[i][0]; *e = runs[i][1];
    if (S.runOverlap && i) *b -= 0x1000;
    return true;
}
volatile uint32_t native_thor_input_keys[THOR_IN_KEYS_WORDS], native_thor_keys[THOR_KEYS_WORDS];
volatile int32_t native_battery_classes = 2;
volatile int32_t native_s9u_adsp_fw[3];
extern volatile int32_t native_qrtr_stats[16];
void sheng_battery_probe(void);
void sheng_battery_probe_early(void);
void sheng_battery_start(void) {++gBatteryStarts;}
void static_init(void) __asm__("__GLOBAL__sub_I_ShengBattery.cpp");
void static_init(void) {}
volatile int32_t native_audio_service[8];
volatile uint64_t native_audio_clock[4];
bool sheng_audio_publish(void) {return false;}
int s9u_poff_lowbat(void) {CHECK(!gLockHeld); gPowerOff.push_back(gNow / 1000000); actRound = roundNow; actRoundMs = roundMs; actAfterWaitMs = afterWaitMs; return 0;}
int reboot_kernel(int, char *) {CHECK(!gLockHeld); ++gHalts; return 0;}
int IOLog(const char *, ...) {return 0;}
void IOSleep(unsigned ms) {
    CHECK(!gLockHeld);
    if (!gCurrent) {pass(ms * 1000000ull); return;}
    Thread *me = gCurrent;   // the other threads run meanwhile
    if (S.late && me == gClientThread) ms += S.late(Scenario::kSleep);
    me->event = nullptr; me->until = gNow + ms * 1000000ull; me->waiting = true;
    swapcontext(&me->context, &gScheduler);
}
void IODelay(unsigned us) {pass(us * 1000ull);}
uint64_t mach_absolute_time(void) {return gNow;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) {*t = ns;}
void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *d) {*d = gNow + (uint64_t)n * scale;}
void clock_timebase_info(struct mach_timebase_info *i) {i->numer = i->denom = 1;}
void *IOMallocData(size_t n) {return malloc(n);}
void IOFreeData(void *p, size_t) {free(p);}
void *IOMallocZero(size_t n) {return calloc(1, n);}
void *IOMalloc(size_t n) {return calloc(1, n);}
void IOFree(void *p, size_t) {free(p);}
IOLock *IOLockAlloc(void) {return reinterpret_cast<IOLock *>(&gLockHeld);}
static void preempted(uint32_t ms) {
    Thread *me = gCurrent;
    me->event = nullptr; me->until = gNow + ms * 1000000ull; me->waiting = true;
    swapcontext(&me->context, &gScheduler);
}
static uint32_t clientLate(Scenario::Late where) {return S.late && gCurrent && gCurrent == gClientThread ? S.late(where) : 0u;}
void IOLockLock(IOLock *) {
    CHECK(!gLockHeld); CHECK(!gCurrent || !gCurrent->waiting);   // a contended lock registers a wait of its own
    if (gCurrent) if (const uint32_t ms = clientLate(Scenario::kBeforeLock)) preempted(ms);
    CHECK(!gLockHeld); gLockHeld = true;
}
void IOLockUnlock(IOLock *) {
    CHECK(gLockHeld); gLockHeld = false;
    if (gCurrent && !gCurrent->waiting) if (const uint32_t ms = clientLate(Scenario::kAfterLock)) preempted(ms);
}
kern_return_t kernel_thread_start(thread_continue_t f, void *a, thread_t *) {
    if ((int)gThreads == S.failThread) return 5;
    ++gThreads;
    gThreadList.emplace_back(new Thread()); gThreadList.back()->f = f; gThreadList.back()->arg = a;
    return 0;
}
void thread_deallocate(thread_t) {}
kern_return_t thread_terminate(thread_t) {return 0;}
void thread_set_thread_name(thread_t, const char *name) {if (!strcmp(name, "thor-batt")) gClientThread = gCurrent;}
thread_t current_thread(void) {return nullptr;}
void thread_wakeup(event_t e) {for (auto &x : gThreadList) if (x->waiting && x->event == e) x->waiting = false;}
wait_result_t assert_wait_timeout(event_t e, int, uint32_t ms, uint32_t) {
    CHECK(gCurrent && !gCurrent->waiting);
    gCurrent->event = e; gCurrent->until = gNow + (ms + clientLate(Scenario::kTimer)) * 1000000ull; gCurrent->waiting = true;
    return 0;
}
kern_return_t clear_wait(thread_t, wait_result_t) {gCurrent->waiting = false; return 0;}
wait_result_t thread_block(thread_continue_t) {
    CHECK(!gLockHeld);
    Thread *me = gCurrent;
    if (me->waiting) swapcontext(&me->context, &gScheduler);
    return 0;
}
size_t host_strlcpy(char *d, const char *s, size_t n) {const size_t l = strlen(s); if (n) {const size_t c = l < n - 1 ? l : n - 1; memcpy(d, s, c); d[c] = 0;} return l;}
void sysctl_register_oid(struct sysctl_oid *) {}
int host_sysctl_out(struct sysctl_req *, const void *, size_t) {return 0;}
kmod_info_t g_kernel_kmod_info;
int armcpu_spi_attach(uint32_t intid, bool, void (*f)(void *), void *, uint32_t *, uint64_t *) {gSpis.push_back(intid); if (intid == 32 + 229) gIpccHandler = f; return 0;}
boolean_t PE_parse_boot_argn(const char *name, void *to, int max) {
    boolean_t found = 0;
    const size_t n = strlen(name);
    for (const char *p = gArgs; *p;) {
        while (*p == ' ') ++p;
        const char *e = p; while (*e && *e != ' ') ++e;
        if ((size_t)(e - p) > n && !strncmp(p, name, n) && p[n] == '=') {
            char text[64] = {}, *end = nullptr; memcpy(text, p + n + 1, (size_t)(e - p) - n - 1);
            const long long v = strtoll(text, &end, 0);
            found = 1;
            if (*text && !*end) {if (max == 8) memcpy(to, &v, 8); else {const int32_t w = (int32_t)v; memcpy(to, &w, 4);}}
            else host_strlcpy(static_cast<char *>(to), text, (size_t)max);
        }
        p = e;
    }
    return found;
}
// firmware files
int sheng_fw_open(const char *path, void **handle, uint64_t *size) {
    ++gFwOpens;
    if (S.missing) return ENOENT;
    const bool dtb = !strcmp(path, "modem:adsp_dtb") || !strcmp(path, "/private/var/ngpu/fw/adsp_dtb.mbn");
    CHECK(dtb || !strcmp(path, "modem:adsp") || !strcmp(path, "/private/var/ngpu/fw/adsp.mbn"));
    if (S.atOpen && !dtb) S.atOpen();
    File *f = new File{dtb ? &gDtb : &gDsp};
    *handle = f; *size = f->data->size();
    return 0;
}
int sheng_fw_read(void *h, uint64_t at, void *to, size_t n) {
    const std::vector<uint8_t> &d = *static_cast<File *>(h)->data;
    if (at > d.size() || n > d.size() - at) return EIO;
    memcpy(to, &d[at], n);
    return 0;
}
void sheng_fw_close(void *h) {delete static_cast<File *>(h);}
// A stand-in hash; the two good images give the four values of the design, everything else gives zeroes.
void SHA256_Init(SHA256_CTX *c) {c->bytes = 0; c->sum = 14695981039346656037ull;}
void SHA256_Update(SHA256_CTX *c, const void *p, size_t n) {c->sum = sumOf(c->sum, static_cast<const uint8_t *>(p), n); c->bytes += n;}
void SHA256_Final(void *to, SHA256_CTX *c) {
    const char *hex = nullptr;
    const uint64_t all = 14695981039346656037ull;
    if (c->sum == metaSum(gGoodDsp)) hex = "5c6c6222f90101e72ecd29100b3ac9dc176edc87c6907318ac0c5b517100cc72";
    if (c->sum == metaSum(gGoodDtb)) hex = "cc853152a4ffefa461b7981b5d058253e307ad17466f20e2eb7fa89b05b5fb0d";
    if (c->sum == sumOf(all, gGoodDsp.data(), gGoodDsp.size())) hex = "e771ab967310bc210147d5d0f9e455802c35564584d1ed26e64a2eb4e9c2470c";
    if (c->sum == sumOf(all, gGoodDtb.data(), gGoodDtb.size())) hex = "660fd8f2051bd2dd8694d1b36b70bc339faf6d86b0f80462395e8d229f376477";
    for (unsigned i = 0; i < 32; ++i) {unsigned v = 0; if (hex) sscanf(hex + 2 * i, "%2x", &v); static_cast<uint8_t *>(to)[i] = (uint8_t)v;}
}
void sheng_scm_lock(void) {}
void sheng_scm_unlock(void) {}
}
void *OSMetaClass::preModLoad(const char *) {return &gLockHeld;}
IOReturn OSMetaClass::postModLoad(void *) {return 0;}
IOService *IOService::getServiceRoot() {return nullptr;}
IOReturn IOService::waitQuiet(uint64_t) {return 0;}
IOVirtualAddress IOMemoryMap::getVirtualAddress() {return reinterpret_cast<IOVirtualAddress>(va);}
void IOMemoryMap::release() {delete this;}
IODeviceMemory *IODeviceMemory::withRange(IOPhysicalAddress p, IOPhysicalLength n) {IODeviceMemory *m = new IODeviceMemory; m->phys = p; m->bytes = n; return m;}
IOMemoryMap *IOMemoryDescriptor::map(IOOptionBits o) {
    for (Page &p : gPages) if (p.phys == phys && bytes <= p.bytes) {
        if (!(o & kIOMapReadOnly)) ++gWritable;
        CHECK(!(o & kIOMapWriteCombineCache) || (bytes == p.bytes && (&p == &gPages[P_DTB] || &p == &gPages[P_DSP])));
        IOMemoryMap *m = new IOMemoryMap; m->va = p.at; m->bytes = bytes; return m;
    }
    CHECK(!"a window outside the known ones");
    return nullptr;
}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithOptions(task_t, IOOptionBits, uint64_t, uint64_t) {return nullptr;}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithPhysicalMask(task_t, IOOptionBits, uint64_t n, uint64_t) {IOBufferMemoryDescriptor *b = new IOBufferMemoryDescriptor; b->phys = 0x890000000; b->bytes = n; return b;}
void *IOBufferMemoryDescriptor::getBytesNoCopy() {static uint8_t b[0x10000]; return b;}
IOReturn IOMemoryDescriptor::prepare(IOOptionBits) {return 0;}
uint64_t IOMemoryDescriptor::getPhysicalSegment(IOByteCount, IOByteCount *, IOOptionBits) {return phys;}
void IOMemoryDescriptor::release() {delete this;}
void IOMemoryDescriptor::retain() {}

// ---- the power source, after xnu's IOPMPowerSource.cpp ----
typedef std::map<std::string, const OSObject *> Map;
static int gObjects;
static unsigned gRegistered, gAttached, gMessages;
struct Told {uint64_t at; std::map<std::string, long long> v; std::string error;};   // the registry at each battery message
static std::vector<Told> gTold;
static std::map<std::string, long long> gRegistry;
static std::string gRegistryError;
static IOPlatformExpert gPlatform;
OSObject::OSObject() : refs(1) {++gObjects;}
OSObject::~OSObject() {--gObjects;}
void OSObject::retain() const {++refs;}
void OSObject::release() const {CHECK(refs > 0); if (!--refs) delete this;}
const OSSymbol *OSSymbol::withCString(const char *s) {OSSymbol *o = new OSSymbol; CHECK(strlen(s) < sizeof o->text); host_strlcpy(o->text, s, sizeof o->text); return o;}
OSString *OSString::withCString(const char *s) {OSString *o = new OSString; host_strlcpy(o->text, s, sizeof o->text); return o;}
bool OSString::isEqualTo(const OSObject *o) const {const OSString *s = dynamic_cast<const OSString *>(o); return s && !strcmp(s->text, text);}
OSNumber *OSNumber::withNumber(unsigned long long v, unsigned bits) {OSNumber *o = new OSNumber; o->value = bits == 32 ? v & 0xffffffffull : v; o->bits = bits; return o;}
bool OSNumber::isEqualTo(const OSObject *o) const {const OSNumber *n = dynamic_cast<const OSNumber *>(o); return n && n->value == value;}
OSBoolean *const kOSBooleanTrue = new OSBoolean, *const kOSBooleanFalse = new OSBoolean;
static Map &mapOf(const OSDictionary *d) {return *static_cast<Map *>(d->map);}
OSObject *OSDictionary::getObject(const OSSymbol *key) const {const auto i = mapOf(this).find(key->text); return i == mapOf(this).end() ? nullptr : const_cast<OSObject *>(i->second);}
bool OSDictionary::setObject(const OSSymbol *key, const OSObject *o) {o->retain(); const OSObject *&at = mapOf(this)[key->text]; if (at) at->release(); at = o; return true;}
void OSDictionary::removeObject(const OSSymbol *key) {const auto i = mapOf(this).find(key->text); if (i != mapOf(this).end()) {i->second->release(); mapOf(this).erase(i);}}
bool host_alloc_ok(void) {CHECK(!gLockHeld); return !S.noObject;}
IOPlatformExpert *IOService::getPlatform() {return &gPlatform;}
bool IOService::attach(IOService *to) {CHECK(!gLockHeld && to == &gPlatform); ++gAttached; return true;}
void IOService::registerService(IOOptionBits) {CHECK(!gLockHeld && gRegistry.count("CurrentCapacity") && gRegistry.count("BatteryInstalled")); ++gRegistered;}   // complete when powerd finds it
void IOService::removeProperty(const OSSymbol *key) {CHECK(!gLockHeld); gRegistry.erase(key->text); if (!strcmp(key->text, "ErrorCondition")) gRegistryError.clear();}
IOPMPowerSource::IOPMPowerSource() : settingsChangedSinceUpdate(false), properties(nullptr) {}
IOPMPowerSource::~IOPMPowerSource() {}
bool IOPMPowerSource::init() {properties = new OSDictionary; properties->map = new Map; return true;}
void IOPMPowerSource::release() {CHECK(!"the power source is given back");}
void IOPMPowerSource::setPSProperty(const OSSymbol *key, OSObject *o) {
    const OSObject *old = properties->getObject(key);
    if (!old || !o->isEqualTo(old)) settingsChangedSinceUpdate = true;
    properties->setObject(key, o);
}
void IOPMPowerSource::updateStatus() {
    CHECK(!gLockHeld && gCurrent);   // it calls back into IOKit
    if (!settingsChangedSinceUpdate) return;
    for (const auto &x : mapOf(properties)) {
        if (const OSNumber *n = dynamic_cast<const OSNumber *>(x.second)) {CHECK(n->bits == 32); gRegistry[x.first] = (int32_t)(uint32_t)n->value;}
        else if (const OSString *s = dynamic_cast<const OSString *>(x.second)) {CHECK(x.first == "ErrorCondition"); gRegistryError = s->text;}
        else {CHECK(x.second == kOSBooleanTrue || x.second == kOSBooleanFalse); gRegistry[x.first] = x.second == kOSBooleanTrue;}
    }
    settingsChangedSinceUpdate = false;
    ++gMessages;
    gTold.push_back({gNow, gRegistry, gRegistryError});
}
#define BOOL_SETTER(name, key) void IOPMPowerSource::name(bool b) {const OSSymbol *s = OSSymbol::withCString(key); setPSProperty(s, b ? kOSBooleanTrue : kOSBooleanFalse); s->release();}
#define NUMBER_SETTER(name, type, key) void IOPMPowerSource::name(type v) {const OSSymbol *s = OSSymbol::withCString(key); OSNumber *n = OSNumber::withNumber((unsigned long long)v, 32); setPSProperty(s, n); n->release(); s->release();}
BOOL_SETTER(setExternalConnected, "ExternalConnected") BOOL_SETTER(setExternalChargeCapable, "ExternalChargeCapable") BOOL_SETTER(setBatteryInstalled, "BatteryInstalled")
BOOL_SETTER(setAtWarnLevel, "AtWarnLevel") BOOL_SETTER(setAtCriticalLevel, "AtCriticalLevel")
NUMBER_SETTER(setCurrentCapacity, unsigned, "CurrentCapacity") NUMBER_SETTER(setMaxCapacity, unsigned, "MaxCapacity") NUMBER_SETTER(setTimeRemaining, int, "TimeRemaining")

static void world() {
    for (Page &p : gPages) {   // a page that faults on both sides
        uint8_t *m = static_cast<uint8_t *>(mmap(nullptr, p.bytes + 0x2000, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
        p.at = m + 0x1000; mprotect(p.at, p.bytes, PROT_READ | PROT_WRITE);
    }
    w32(P_SMEM, kToc, 0x434f5424); w32(P_SMEM, kToc + 4, 1); w32(P_SMEM, kToc + 8, 1);
    w32(P_SMEM, kToc + 32, kPart); w32(P_SMEM, kToc + 36, kPartSize); w32(P_SMEM, kToc + 44, 0x20000);
    w32(P_SMEM, kPart, 0x54525024); w32(P_SMEM, kPart + 4, 0x20000); w32(P_SMEM, kPart + 8, kPartSize); w32(P_SMEM, kPart + 12, 32); w32(P_SMEM, kPart + 16, kPartSize);
    // as T62 read it: qmp=1700, the link of a boot stage without its channel
    w32(P_AOSS, 0, 0x4d41494c); w32(P_AOSS, 4, 1); w32(P_AOSS, 0xc, 0xffff); w32(P_AOSS, 0x14, 0xffff); w32(P_AOSS, 0x24, 0xffff); w32(P_AOSS, 0x28, 0xffff);
    w32(P_AOSS, 0x34, 0x80); w32(P_AOSS, 0x38, 0x100);
    w32(P_IPCC, 0x10, 0xffffffff); w32(P_IPCC, QCOM_IPCC_RECV_DISABLE, 0xffffffff);   // the last number written there is 0
    w32(P_RSC, 0, 0x30000);
    if (S.oldIrq) w32(P_RSC, 0xd04, 2);
    w32(P_RSC, 0xd00 + 672 + 0x28, S.tcsBusy ? 0 : 1);
    w32(P_RSC, 0xd00 + 672 + 0x40, 0x10101); w32(P_RSC, 0xd00 + 672 + 0x40 + 24, 0x10101);   // completed bits of an old request
    uint8_t *db = gPages[P_CMDDB].at;
    put32(db + 4, 0x0c0330db); put16(db + 8, 3); put16(db + 10, 0); put16(db + 12, 0x100); put16(db + 14, 2);
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t *e = db + 144 + 24 * i;
        memcpy(e, i ? "lmx.lvl" : "lcx.lvl", 7); put32(e + 16, i ? 0x30020 : 0x30010); put16(e + 20, 16); put16(e + 22, 16 * i);
        for (unsigned l = 0; l < (i ? 5u : 7u); ++l) put16(db + 144 + 0x100 + 16 * i + 2 * l, 16 + 48 * l);
    }
}
static uint64_t snapshot() {uint64_t s = 1; for (const Page &p : gPages) if (&p != &gPages[P_DSP]) s = sumOf(s, p.at, p.bytes); else s = sumOf(s, p.at, 0x10000); return s;}
static uint64_t gBefore;
static std::vector<uint64_t> gBegan;   // ms, passes
static BattTruth gTruth;
static volatile uint32_t *const b = native_thor_batt;
static void threadMain() {gCurrent->f(gCurrent->arg, 0); gCurrent->done = true; swapcontext(&gCurrent->context, &gScheduler);}
// One thread runs at a time and gives way in thread_block and IOSleep; the clock moves in IODelay and when all wait. Ends with the first thread.
static void runThreads() {
    while (!gThreadList.empty() && !gThreadList[0]->done) {
        bool ran = false;
        for (size_t i = 0; i < gThreadList.size() && !gThreadList[0]->done; ++i) {
            Thread *x = gThreadList[i].get();
            if (x->waiting && gNow >= x->until) x->waiting = false;
            if (x->done || x->waiting) continue;
            if (!x->stack) {
                x->stack.reset(new uint8_t[1 << 20]);
                getcontext(&x->context);
                x->context.uc_stack.ss_sp = x->stack.get(); x->context.uc_stack.ss_size = 1 << 20;
                makecontext(&x->context, threadMain, 0);
            }
            gCurrent = x; swapcontext(&gScheduler, &x->context); gCurrent = nullptr;
            ran = true;
        }
        if (ran) continue;
        uint64_t step = 10000001ull;   // to the next deadline, 10 ms at the most
        for (auto &x : gThreadList) if (x->waiting && x->until > gNow && x->until - gNow < step) step = x->until - gNow;
        pass(step);
    }
}
static bool known(const Told &x) {return x.v.at("MaxCapacity") != 0;}
static const char *const kPassKeys[] = {"AppleRawCurrentCapacity", "AppleRawMaxCapacity", "CycleCount", "IsCharging", "FullyCharged"};
static void boot() {
    gGoodDsp = image(0x9ea00000, 0x4080000, 1); gGoodDtb = image(0x9e980000, 0x3000, 90);
    gDsp = S.spanDsp ? image(0x9ea00000, 0x4081000, 1) : S.shortDsp ? image(0x9ea00000, 0x407f000, 1) : S.lowDsp ? image(0x9e900000, 0x4080000, 1) : gGoodDsp;
    gDtb = S.spanDtb ? image(0x9e980000, 0x81000, 90) : gGoodDtb;
    if (S.badDsp) gDsp[0x810] ^= 1;
    if (S.badDtb) gDtb[0x810] ^= 1;
    if (S.corruptTail) gDsp[0x2fff] ^= 1;   // inside a segment: the hash table does not show it, the whole file does
    world();
    if (S.memory) S.memory();
    gBefore = snapshot();
    gArgs = S.args; gNow = 30000000000ull;
    native_thor_batt_class = S.batteryClass;
    sheng_battery_probe_early();
    sheng_adsp_probe();
    thor_lowbat_probe();   // LegacyDisplayProbe.cpp has it before; nothing runs yet, and this keeps the numbers of the other threads
    sheng_battery_probe();
    runThreads();
    if (!strstr(S.args, "thor-lowbat=")) {CHECK(gPowerOff.empty() && !gHalts); for (unsigned i = 0; i < TLOW_WORDS; ++i) CHECK(!native_thor_lowbat[i]);}
    CHECK(!gLockHeld && !gBatteryStarts && !gS9u);
    // In every scenario: no stop, by either road, and only the two processors' numbers.
    CHECK(!gShutdownCalls && !native_thor_adsp[TA_SHUT] && !native_thor_adsp[TA_SCMS] && !native_thor_adsp[TA_SENDS]);
    if (strncmp(S.args, "thor-adsp=2 thor-batt=2", 23)) CHECK(!b[TBAT_PUB_ON] && !b[TBAT_PUB] && !b[TBAT_PUB_UPD] && !gAttached && !gMessages && !gRegistered && gObjects == 2);
    for (const Told &x : gTold) {
        CHECK(!x.v.at("AtWarnLevel") && !x.v.at("AtCriticalLevel") && x.v.at("BatteryInstalled") == 1 && x.v.at("TimeRemaining") == 0xffff);
        CHECK(x.v.at("AppleRawExternalConnected") == x.v.at("ExternalConnected") && x.v.at("ExternalChargeCapable") == x.v.at("ExternalConnected"));
        if (known(x)) {CHECK(x.v.at("MaxCapacity") == 100 && x.error.empty() && x.v.at("AppleRawMaxCapacity") != 3500 && x.v.at("Amperage") != -1470 && x.v.at("Voltage") > 2000); continue;}
        // unknown: nothing of before is left, and external power, or powerd warns of an empty battery
        CHECK(x.v.at("ExternalConnected") == 1 && !x.v.at("CurrentCapacity") && !x.v.at("Voltage") && !x.v.at("Amperage") && !x.v.at("InstantAmperage") && x.error == "StaleGauge");
        for (const char *key : kPassKeys) CHECK(!x.v.count(key));
    }
    if (!gTold.empty()) CHECK(b[TBAT_PUB_STALE] == !known(gTold.back()) && (int)b[TBAT_PUB_PCT] == (known(gTold.back()) ? (int)gRegistry.at("CurrentCapacity") : -1) && (int)b[TBAT_PUB_EXT] == (known(gTold.back()) ? (int)gRegistry.at("ExternalConnected") : -1));
    if (!strstr(S.args, "thor-batt=1") && strncmp(S.args, "thor-adsp=2 thor-batt=2", 23)) CHECK(gPmicIn.empty() && !native_thor_batt[TBAT_STATE]);
    for (const Call &c : gCalls) CHECK((c.command == 1 || c.command == 2 || c.command == 5) && (c.a == 1 || c.a == 36));
    for (uint32_t s : gSpis) CHECK(s == 32 + 229);
}
static void scenario(const char *name, const std::function<void()> &set, const std::function<void()> &check) {
    fflush(stdout);
    const pid_t child = fork();
    if (!child) {
        gName = name; S = Scenario(); set(); boot(); check();
        fflush(stdout); _exit(0);
    }
    int status = 0;
    waitpid(child, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status)) {++gShared->failures; printf("FAIL %s: child ended with %x\n", name, status);}
}
static volatile uint32_t *const t = native_thor_adsp;
static volatile int32_t *const a = native_adsp_stats;
static const std::pair<uint32_t, uint32_t> kUp = {6, 4}, kOff = {0, 0};
static void started() {
    CHECK((int)t[TA_GO] == 2 && t[TA_STATE] == 2 && !t[TA_FATAL] && a[0] >= 12 && !a[1]);
    const Call want[6] = {{1, 2 | 2u << 6, 36, 0x890000000, 0}, {2, 3, 36, 0x9e980000, 0x3000}, {5, 1, 36, 0, 0},
                          {1, 2 | 2u << 6, 1, 0x890000000, 0}, {2, 3, 1, 0x9ea00000, 0x4080000}, {5, 1, 1, 0, 0}};
    CHECK(gCalls.size() == 6);
    for (unsigned i = 0; i < 6 && i < gCalls.size(); ++i)
        CHECK(gCalls[i].command == want[i].command && gCalls[i].args == want[i].args && gCalls[i].a == want[i].a && gCalls[i].b == want[i].b && gCalls[i].c == want[i].c);
    CHECK(gVotes.size() == 2 && gVotes[0] == kUp && gVotes[1] == kOff && !t[TA_HVOTE] && t[TA_HAND]);
    CHECK(gMail.size() == 1 && gMail[0] == "{class: image, res: load_state, name: adsp, val: on}");
    CHECK(!memcmp(gPages[P_DSP].at, &gGoodDsp[0x1000], 0x1000) && !memcmp(gPages[P_DSP].at + 0x407f000, &gGoodDsp[0x2000], 0x1000));
    CHECK(!memcmp(gPages[P_DTB].at, &gGoodDtb[0x1000], 0x1000) && !memcmp(gPages[P_DTB].at + 0x2000, &gGoodDtb[0x2000], 0x1000));
    uint32_t n = 0;
    volatile uint8_t *out = smemItem(429, 0, &n);
    CHECK(out && !memcmp(const_cast<uint8_t *>(out) + 20, "master-kernel", 14) && !get32(const_cast<uint8_t *>(out) + 36));   // the stop bit
    CHECK(gHellos && native_qrtr_stats[0] >= 2 && gPeerRouter->up && !t[TA_SCMS] && !t[TA_SENDS] && a[8] >= 525 && a[8] < 700);
    CHECK(!r32(P_MUTEX, 0) && gNow - gReleased > 390000000000ull);
}
// What the simulated battery manager says; 4.419 V and +0.634 A were measured on the device, the rest is made up.
static const struct {uint32_t opcode, property; int32_t value; unsigned field;} kBattery[18] = {
    {0x30, 0, 1, TBF_STATUS}, {0x30, 2, 1, TBF_PRESENT}, {0x30, 3, 2, TBF_CHARGE_TYPE}, {0x30, 4, 9950, TBF_CAPACITY}, {0x30, 7, 4419000, TBF_VOLTAGE},
    {0x30, 9, 634000, TBF_CURRENT}, {0x30, 10, 4680000, TBF_LIMIT}, {0x30, 12, 2870, TBF_TEMPERATURE}, {0x30, 14, 5900000, TBF_CHARGE}, {0x30, 15, 41, TBF_CYCLES},
    {0x30, 16, 6000000, TBF_DESIGN}, {0x30, 17, 5930000, TBF_FULL}, {0x32, 0, 1, TBF_USB_ONLINE}, {0x32, 1, 5020000, TBF_USB_VOLTAGE}, {0x32, 3, 480000, TBF_USB_CURRENT},
    {0x32, 5, 500000, TBF_USB_ICL}, {0x32, 6, 4, TBF_USB_TYPE}, {0x32, 7, 1, TBF_USB_ADAPTER}};
static int32_t batteryValue(uint32_t opcode, uint32_t property) {
    for (const auto &b : kBattery) if (b.opcode == opcode && b.property == property) return b.value;
    return -77;   // a wrong property is seen in the values
}
// Every message the DSP got: exactly the 18 reads, in passes.
static void restartChannel() {
    gRecord.restarted();
    for (unsigned i = 0; i < 2 * gClientCount; ++i) if (!strcmp(gClients[i / 2].name, "PMIC_RTR_ADSP_APPS")) gClients[i / 2].client.state(gClients[i / 2].context, i % 2);   // down, up
}
static void onlyReads(bool oneAtATime = true) {   // thor-batt=1 asks on after a timeout: a late answer can then be out next to the next one
    for (size_t i = 0; i < gPmicIn.size(); ++i) {
        const std::vector<uint8_t> &m = gPmicIn[i];
        CHECK(m.size() == 24);
        if (m.size() != 24) continue;
        unsigned hits = 0;
        for (const auto &x : kBattery) hits += get32(&m[8]) == x.opcode && get32(&m[16]) == x.property;
        CHECK(hits == 1 && get32(&m[0]) == 32778 && get32(&m[4]) == 1 && !get32(&m[12]) && !get32(&m[20]));
    }
    CHECK((gInFlightMost <= 1 || !oneAtATime) && !b[TBAT_REFUSED] && gPmicIn.size() <= b[TBAT_REQ] && gPmicIn.size() + 1 + (S.late ? b[TBAT_TMO] : 0u) >= b[TBAT_REQ]);   // the last one may still be queued when the run ends; one whose sender lost the processor for 1 s is dropped from the queue
}
static void untouched(int why, bool bySurvey) {
    CHECK(gCalls.empty() && gVotes.empty() && gMail.empty() && gSpis.empty() && !gReleased);
    CHECK(bySurvey ? !gWritable && (int)t[TA_GO] == -why && !gFwOpens : (int)t[TA_GO] == 1 && a[1] == -why && a[0] < 0);
    if (!S.atOpen) CHECK(snapshot() == gBefore);   // not one store in any window
}
static void item(uint16_t id, uint32_t size) {uint32_t n; CHECK(smemItem(id, size, &n));}
// One cached item at the end of the partition with room for 0x8000 bytes, whatever its length word says.
static void cached479(uint32_t bytes) {
    const uint32_t e = kPartSize - 16;
    w32(P_SMEM, kPart + 16, e - 0x8000); w32(P_SMEM, kPart + e, 0xa5a5u | 479u << 16); w32(P_SMEM, kPart + e + 4, bytes); w32(P_SMEM, kPart + e + 8, 0);
}
static void run() {
    for (const char *args : {"", "thor-adsp=0 thor-batt=0", "thor-adsp=3", "thor-adsp=4294967298", "thor-adsp=on", "thor-adsp=2x", "adsp=2 battery=1", "s9adsp=720"})
        scenario(args, [=] {S.args = args;}, [=] {
            CHECK(!gThreads && !gWritable && gCalls.empty() && !t[TA_GO] && snapshot() == gBefore && !gFwOpens);
            CHECK(strncmp(args, "thor-adsp=", 10) || args[10] == '0' ? !t[TA_STATE] : (int)t[TA_STATE] == -20);
        });
    scenario("survey only", [] {S.args = "thor-adsp=1";}, [] {CHECK(t[TA_STATE] == 2 && !t[TA_GO] && !gWritable && gCalls.empty() && snapshot() == gBefore);});
    for (const char *args : {"thor-batt=1", "thor-adsp=1 thor-batt=1", "thor-adsp=0 thor-batt=1", "thor-adsp=2 thor-batt=3", "thor-adsp=2 thor-batt=4294967297", "thor-batt=2", "thor-adsp=1 thor-batt=2", "thor-adsp=2 thor-batt=4294967298"})
        scenario(args, [=] {S.args = args;}, [=] {CHECK(t[TA_ARGS] == THOR_ADSP_R_BATT); if (!strstr(args, "p=2")) CHECK(!gWritable && !t[TA_GO] && gCalls.empty());});

    scenario("start, partition", [] {}, started);
    scenario("start, files", [] {S.args = "thor-adsp=2 adsp-fw=/private/var/ngpu/fw adsp=2 s9adsp=720 battery=1";}, started);
    scenario("start, 478 and 479 of a boot stage", [] {S.memory = [] {item(478, 32); item(479, 0x4000); uint32_t n; memset(const_cast<uint8_t *>(smemItem(478, 0, &n)), 0x5a, 32);};}, started);
    scenario("start, firmware late", [] {S.missing = true; S.args = "thor-adsp=2";}, [] {CHECK(a[1] == -ENOENT || a[1] == ENOENT); CHECK(gFwOpens == 9 && snapshot() == gBefore && gCalls.empty());});

    // refused by the survey: no writable window, no file opened
    scenario("443 exists", [] {S.memory = [] {slaveKernel(2);};}, [] {untouched(114, true);});
    scenario("443 exists, not ready", [] {S.memory = [] {slaveKernel(0);};}, [] {untouched(114, true);});
    scenario("443 empty", [] {S.memory = [] {item(443, 16);};}, [] {untouched(114, true);});
    scenario("480 exists", [] {S.memory = [] {item(480, 0x4000);};}, [] {untouched(114, true);});
    scenario("kernel memory in the carve-out", [] {S.runOverlap = true;}, [] {untouched(112, true);});
    scenario("no partition", [] {S.memory = [] {w32(P_SMEM, kToc + 44, 0x50000);};}, [] {untouched(113, true);});
    scenario("broken partition", [] {S.memory = [] {item(500, 32); w32(P_SMEM, kPart + 32, 0);};}, [] {untouched(113, true);});
    scenario("no mailbox", [] {S.memory = [] {w32(P_AOSS, 0, 0);};}, [] {untouched(111, true);});
    // refused by the files or the second look: no store
    scenario("DSP image one page too long", [] {S.spanDsp = true;}, [] {untouched(116, false);});
    scenario("DSP image one page too short", [] {S.shortDsp = true;}, [] {untouched(116, false);});
    scenario("DSP image at another address", [] {S.lowDsp = true;}, [] {untouched(116, false);});
    scenario("devicetree image too long", [] {S.spanDtb = true;}, [] {untouched(117, false);});
    scenario("another DSP firmware", [] {S.badDsp = true;}, [] {untouched(118, false);});
    scenario("another devicetree firmware", [] {S.badDtb = true;}, [] {untouched(119, false);});
    scenario("damaged file", [] {S.corruptTail = true; S.args = "thor-adsp=2 adsp-fw=/private/var/ngpu/fw";}, [] {untouched(118, false);});
    scenario("443 appears while the files open", [] {S.atOpen = [] {slaveKernel(2);};}, [] {untouched(114, false);});
    scenario("429 too short", [] {S.memory = [] {item(429, 64);};}, [] {untouched(115, false);});
    scenario("479 too short", [] {S.memory = [] {item(479, 64);};}, [] {untouched(115, false);});
    scenario("478 too short", [] {S.memory = [] {item(478, 16);};}, [] {untouched(115, false);});

    // failures before the release: votes back when they were made, the DSP not started
    scenario("479 too long", [] {S.memory = [] {item(479, 0x10008);};}, [] {untouched(115, false);});
    scenario("cached 479", [] {S.memory = [] {cached479(0x8000);};}, started);
    scenario("cached 479 longer than its place", [] {S.memory = [] {cached479(0xfff0);};}, [] {untouched(113, true);});
    scenario("mailbox stuck", [] {S.stuckMailbox = true;}, [] {
        CHECK(a[0] == -6 && gVotes.empty() && gCalls.empty() && gThorHold);
        CHECK(r32(P_IPCC, QCOM_IPCC_RECV_DISABLE) == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));   // the last of the three
    });
    scenario("no answer, completed bits of an old request stay", [] {S.noAck = S.staleBits = true;}, [] {CHECK(a[0] == -7 && a[1] == -121 && gCalls.empty());});
    scenario("TCS busy", [] {S.tcsBusy = true;}, [] {CHECK(a[0] == -7 && a[1] == -121 && gVotes.empty() && gCalls.empty());});
    scenario("vote not acknowledged", [] {S.noAck = true;}, [] {CHECK(a[0] == -7 && a[1] == -121 && gCalls.empty() && gVotes.size() == 2 && gVotes[1] == kOff);});
    for (int i = 0; i < 5; ++i) {
        char name[40]; snprintf(name, sizeof name, "secure call %d refused", i);
        scenario(name, [=] {S.failCall = i;}, [=] {
            CHECK((int)gCalls.size() == i + 1 && !gReleased && a[0] == (i < 3 ? -8 : -9) && gVotes.size() == 2 && gVotes[1] == kOff && (int)t[TA_GO] == 1);
            const ScmResult r = scm(5, qcom_scm_args(1, 0, 0, 0), 1, 0, 0);   // nothing can go on from here
            CHECK(!scmOk(r) && (int)gCalls.size() == i + 1);
        });
    }
    // failures after it: everything stays
    const auto kept = [](int stageWant, int error) {
        CHECK((int)t[TA_GO] == 2 && a[0] == stageWant && a[1] == error && gCalls.size() == 6 && gVotes.size() == 1 && gVotes[0] == kUp && gThorHold && !gGlinkStarted);
        CHECK(!memcmp(gPages[P_DSP].at, &gGoodDsp[0x1000], 0x1000));
    };
    scenario("auth_and_reset refused", [] {S.failCall = 5;}, [=] {gNow = 0; kept(-10, -3);});
    scenario("never ready", [] {S.ready = false; S.runFor = 60;}, [=] {kept(-11, -60); CHECK(a[8] >= 5000 && a[8] < 5300);});
    scenario("fatal before ready", [] {S.fatalFirst = true; S.runFor = 60;}, [=] {kept(-11, -5); CHECK(t[TA_FATAL]);});
    scenario("fatal after 100 s", [] {S.fatalAt = 100;}, [] {
        CHECK((int)t[TA_GO] == 2 && a[0] == -11 && a[1] == -5 && gThorHold && gCalls.size() == 6 && gVotes.size() == 2 && a[3] == 7);
        CHECK(t[TA_FATAL] >= 220 && t[TA_FATAL] <= 230);
        const uint32_t sent = gGlink.tx_messages;
        service(~0u); CHECK(gGlink.tx_messages == sent);
    });
    scenario("vote done before the first look", [] {S.fastVote = true;}, started);
    scenario("vote done before the first look, interrupt bit of an old request", [] {S.fastVote = S.oldIrq = true;}, started);
    scenario("443 of the DSP too short", [] {S.short443 = true; S.runFor = 60;}, [=] {kept(-11, -60);});
    scenario("478 of the DSP too short", [] {S.short478 = true; S.runFor = 60;}, [] {
        CHECK((int)t[TA_GO] == 2 && a[0] == -12 && a[1] == -115 && gThorHold && !gGlinkStarted && gCalls.size() == 6);
    });
    scenario("no handover", [] {S.handover = false;}, [] {CHECK(gVotes.size() == 1 && !t[TA_HAND] && a[0] >= 12);});

    // the battery client on its own thread
    const char *const both = "thor-adsp=2 thor-batt=1";
    scenario("battery", [=] {S.args = both;}, [] {
        started(); onlyReads();
        CHECK(b[TBAT_STATE] == 3 && b[TBAT_PASSES] >= 13 && b[TBAT_PASSES] <= 14 && b[TBAT_COMPLETE] == b[TBAT_PASSES] && b[TBAT_VALID] == 0x3ffff);
        CHECK(b[TBAT_REQ] == 18 * b[TBAT_PASSES] && b[TBAT_ANS] == b[TBAT_REQ] && !b[TBAT_TMO] && !b[TBAT_ERR] && !b[TBAT_OTHER] && !b[TBAT_RANGE]);
        for (const auto &x : kBattery) CHECK((int32_t)b[TBAT_VALUE + x.field] == x.value);
    });
    scenario("battery, messages nobody asked for", [=] {S.args = both; S.chatter = true;}, [] {
        started(); onlyReads();
        CHECK(b[TBAT_UCSI] > 50 && b[TBAT_NTF] > 25 && b[TBAT_COMPLETE] == b[TBAT_PASSES] && b[TBAT_REQ] == 18 * b[TBAT_PASSES]);
    });
    scenario("battery, one property without an answer", [=] {S.args = both; S.pmic = [](uint32_t op, uint32_t p, int32_t &, uint32_t &, uint32_t &) {return !(op == 0x30 && p == 12);};}, [] {
        onlyReads();
        CHECK(b[TBAT_TMO] == b[TBAT_PASSES] && b[TBAT_PASSES] >= 13 && !b[TBAT_COMPLETE] && b[TBAT_VALID] == (0x3ffffu & ~(1u << TBF_TEMPERATURE)));
    });
    scenario("battery, an answer after the time", [=] {S.args = both; S.pmic = [](uint32_t op, uint32_t p, int32_t &, uint32_t &, uint32_t &d) {if (op == 0x32 && p == 7) d = 2500; return true;};}, [] {
        onlyReads();
        CHECK(b[TBAT_TMO] == b[TBAT_PASSES] && b[TBAT_OTHER] >= 12 && !(b[TBAT_VALID] >> TBF_USB_ADAPTER & 1u));
    });
    scenario("battery, errors and a wild value", [=] {S.args = both; S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &r, uint32_t &) {if (op == 0x30 && p == 4) v = 65535; if (p == 15) r = 1; return true;};}, [] {
        onlyReads();
        CHECK(b[TBAT_RANGE] == b[TBAT_PASSES] && b[TBAT_RANGE_FIELD] == TBF_CAPACITY && b[TBAT_ERR] == b[TBAT_PASSES] && b[TBAT_VALID] == (0x3ffffu & ~(1u << TBF_CAPACITY | 1u << TBF_CYCLES)));
    });
    scenario("battery, the DSP takes nothing for 100 s", [=] {S.args = both; S.deaf = true;}, [] {
        CHECK(!b[TBAT_ERR] && b[TBAT_TMO] > 8 && gPmicIn.size() < b[TBAT_REQ] && !b[TBAT_REFUSED]);   // what was still queued after its time never arrives
        CHECK(b[TBAT_STATE] == 3 && b[TBAT_VALID] == THOR_BATT_ALL && b[TBAT_COMPLETE] >= 5);   // and reading goes on afterwards
    });
    scenario("battery, fatal after 100 s", [=] {S.args = both; S.fatalAt = 100;}, [] {
        onlyReads();
        CHECK(gThorHold && gPmicAtHold != ~(size_t)0 && gPmicIn.size() <= gPmicAtHold + 1 && !b[TBAT_VALID] && gCalls.size() == 6);
    });
    scenario("battery, never ready", [=] {S.args = both; S.ready = false; S.runFor = 60;}, [=] {kept(-11, -60); CHECK(gPmicIn.empty() && b[TBAT_STATE] == 1 && !b[TBAT_REQ]);});
    scenario("battery thread cannot be made", [=] {S.args = both; S.failThread = 1;}, [] {CHECK(a[1] == -120 && (int)b[TBAT_STATE] == -2 && !gFwOpens && gCalls.empty() && snapshot() == gBefore);});

    // thor-batt=2. The first pass gives what the device gave right after the start (T155A), the later ones kBattery.
    const char *const pub = "thor-adsp=2 thor-batt=2";
    static const auto pass = [] {return b[TBAT_PASSES];};   // finished ones, while a request is answered
    static const auto device = [](uint32_t op, uint32_t p, int32_t &v) {
        static const struct {uint32_t op, p; int32_t v;} first[] = {{0x30, 0, 2}, {0x30, 3, 1}, {0x30, 4, 9994}, {0x30, 7, 4317000}, {0x30, 9, -1470000}, {0x30, 10, 2000000}, {0x30, 12, 3700},
            {0x30, 14, 3497000}, {0x30, 15, 0}, {0x30, 16, 5938000}, {0x30, 17, 3500000}, {0x32, 0, 0}, {0x32, 1, 5194000}, {0x32, 3, 356000}, {0x32, 5, 100000}, {0x32, 6, 0}, {0x32, 7, 0}};
        if (!pass()) for (const auto &x : first) if (x.op == op && x.p == p) v = x.v;
    };
    static const auto s = [](uint64_t ns) {return (ns - gReleased) / 1000000000ull;};
    static const auto fieldOf = [](uint32_t op, uint32_t p) {for (const auto &x : kBattery) if (x.opcode == op && x.property == p) return x.field; return 0u;};
    scenario("publish", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {device(op, p, v); return true;};}, [] {
        started(); onlyReads();
        CHECK(gAttached == 1 && gRegistered == 1 && gMessages == 1 && gTold.size() == 1 && s(gTold[0].at) >= 90 && s(gTold[0].at) < 95);   // the fourth pass; the same values later give no message
        CHECK(b[TBAT_PUB] == 1 && b[TBAT_PUB_UPD] == b[TBAT_PASSES] - 3 && b[TBAT_PUB_PCT] == 100 && b[TBAT_PUB_EXT] == 1 && b[TBAT_PUB_CHG] == 1 && !b[TBAT_PUB_STALE]);
        const std::map<std::string, long long> want = {{"BatteryInstalled", 1}, {"ExternalConnected", 1}, {"ExternalChargeCapable", 1}, {"AppleRawExternalConnected", 1}, {"IsCharging", 1},
            {"FullyCharged", 0}, {"AtWarnLevel", 0}, {"AtCriticalLevel", 0}, {"CurrentCapacity", 100}, {"MaxCapacity", 100}, {"TimeRemaining", 0xffff}, {"Voltage", 4419}, {"Amperage", 634},
            {"InstantAmperage", 634}, {"AppleRawCurrentCapacity", 5900}, {"AppleRawMaxCapacity", 5930}, {"CycleCount", 41}};
        CHECK(gRegistry == want && gRegistryError.empty() && gObjects < 40);   // no leak
    });
    scenario("publish, unplugged and low later", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {
        if (pass() >= 6) {if (op == 0x32 && p == 0) v = 0; if (op == 0x30 && p == 0) v = 2; if (op == 0x30 && p == 4) v = 340; if (op == 0x30 && p == 14) v = 201620; if (op == 0x30 && p == 9) v = -912999;} return true;};}, [] {
        CHECK(b[TBAT_PUB] == 1 && b[TBAT_PUB_PCT] == 3 && !b[TBAT_PUB_EXT] && !b[TBAT_PUB_CHG] && gTold.size() == 2 && s(gTold[1].at) >= 185 && s(gTold[1].at) < 187 && gRegistered == 1);   // 5 s after the pass that saw it
        CHECK(gRegistry["Amperage"] == -912 && gRegistry["CurrentCapacity"] == 3 && !gRegistry["ExternalConnected"] && !gRegistry["AppleRawExternalConnected"] && !gRegistry["IsCharging"]);
    });
    scenario("publish, started on the battery", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {
        device(op, p, v); if (op == 0x32 && p == 0) v = 0; if (op == 0x30 && p == 0) v = 2; return true;};}, [] {
        started(); onlyReads();
        CHECK(b[TBAT_PUB] == 1 && b[TBAT_PUB_PCT] == 100 && !b[TBAT_PUB_EXT] && !b[TBAT_PUB_CHG] && gAttached == 1 && gRegistered == 1 && gTold.size() == 1 && s(gTold[0].at) >= 90 && s(gTold[0].at) < 95);
        CHECK(gRegistry["BatteryInstalled"] == 1 && gRegistry["CurrentCapacity"] == 100 && !gRegistry["ExternalConnected"] && !gRegistry["IsCharging"]);
    });
    const struct {const char *name; uint32_t op, p; int32_t v; int want;} hold[] = {{"publish, 19.99 %", 0x30, 4, 1999, -14}, {"publish, no battery", 0x30, 2, 0, -12}};
    for (const auto &h : hold) scenario(h.name, [=] {S.args = pub; S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {if (op == h.op && p == h.p) v = h.v; if (h.v == 1999 && op == 0x30 && p == 14) v = 1185407; return true;};}, [=] {
        onlyReads(); CHECK((int)b[TBAT_PUB] == h.want && b[TBAT_PASSES] >= 13 && !gAttached && !gMessages && (int)b[TBAT_PUB_PCT] == -1);
    });
    scenario("publish, status not known", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {if (pass() >= 6 && op == 0x30 && p == 0) v = 0; return true;};}, [] {
        CHECK(gTold.size() == 2 && !gRegistry.count("IsCharging") && !gRegistry.count("FullyCharged") && gRegistry.at("CurrentCapacity") == 100 && (int)b[TBAT_PUB_CHG] == -1);   // left out, not "no"
    });
    // When the next pass comes. 1 an error in every pass from the sixth on, 2 one answer never comes, 3 it comes after 40 s.
    for (int n = 1; n <= 3; ++n) scenario("publish, the times between passes", [=] {S.args = pub; S.pmic = [=](uint32_t op, uint32_t p, int32_t &, uint32_t &r, uint32_t &d) {
        static uint32_t seen = ~0u;
        if (pass() != seen) {seen = pass(); gBegan.push_back(gNow / 1000000);}
        const bool here = op == 0x30 && p == 7 && (n == 1 ? pass() >= 5 : pass() == 5);
        if (here && n == 1) r = 1;
        if (here && n == 3) d = 40000;
        return !here || n != 2;};}, [=] {
        onlyReads();
        const auto gap = [](size_t i) {return (int)((gBegan.at(i + 1) - gBegan.at(i) + 500) / 1000);};
        for (size_t i = 0; i < 5; ++i) CHECK(gap(i) == 30);
        if (n == 1) {
            for (size_t i = 5; i < 11; ++i) CHECK(gap(i) == 5);
            for (size_t i = 11; i + 1 < gBegan.size(); ++i) CHECK(gap(i) == 30);
            CHECK(gBegan.size() >= 16 && b[TBAT_REQ] == 5 * 18 + 5 * (b[TBAT_PASSES] - 5) && b[TBAT_COMPLETE] == 5);   // a pass ends with the error
        } else CHECK(gap(5) == (n == 2 ? 97 : 40) && b[TBAT_TMO] == 1 && b[TBAT_COMPLETE] == b[TBAT_PASSES] - 1 && b[TBAT_REQ] - (18 * b[TBAT_PASSES] - 13) <= 1 && !b[TBAT_OTHER] && gap(6) == (n == 2 ? 5 : 30));
        if (n == 3) CHECK(gTold.size() == 1 && b[TBAT_PUB_UPD] == b[TBAT_PASSES] - 4);   // told again 80 s after the last time: never unknown
        if (n != 3) CHECK(gTold.size() >= 2 && !known(gTold[1]) && s(gTold[1].at) >= 210 && s(gTold[1].at) <= 222);
        if (n == 2) CHECK(gTold.size() == 3 && known(gTold[2]) && gTold[2].v == gTold[0].v && s(gTold[2].at) >= 257 && s(gTold[2].at) <= 259);   // three passes, 5 s apart
    });
    scenario("publish, the DSP stops answering and comes back", [=] {S.args = pub; S.runFor = 500; S.pmic = [](uint32_t, uint32_t, int32_t &, uint32_t &, uint32_t &) {return s(gNow) < 125 || s(gNow) >= 380;};}, [] {
        CHECK(gTold.size() == 3 && !known(gTold[1]) && s(gTold[1].at) >= 210 && s(gTold[1].at) <= 222 && gTold[2].v == gTold[0].v && b[TBAT_PUB] == 1 && b[TBAT_PUB_CHG] == 1);
    });
    scenario("publish, fatal after 150 s", [=] {S.args = pub; S.fatalAt = 150;}, [] {CHECK(gThorHold && gTold.size() == 2 && !known(gTold[1]) && b[TBAT_PUB] == 1 && (int)b[TBAT_PUB_CHG] == -1);});
    scenario("publish, the channel goes down for good", [=] {S.args = pub; S.downAt = 125;}, [] {CHECK(b[TBAT_STATE] == 4 && gTold.size() == 2 && !known(gTold[1]) && s(gTold[1].at) >= 210 && s(gTold[1].at) <= 222);});
    // another start of the firmware, between two passes: its first pass has other numbers and does not count
    for (uint32_t up = 126; up <= 200; up += 74) scenario("publish, the channel comes up again", [=] {S.args = pub; S.downAt = 125; S.upAt = up; S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {
        static uint32_t firstPass = ~0u;
        if (s(gNow) >= up && firstPass == ~0u) firstPass = pass();
        if (pass() == firstPass) {if (op == 0x30 && p == 17) v = 3500000; if (op == 0x30 && p == 15) v = 0; if (op == 0x30 && p == 9) v = -1470000;}
        return true;};}, [=] {CHECK(b[TBAT_PUB] == 1 && gTold.size() == 1 && gRegistered == 1 && b[TBAT_COMPLETE] == b[TBAT_PASSES] && b[TBAT_PUB_UPD] == b[TBAT_PASSES] - (3 + 2));});   // the first, and one alone
    scenario("publish, the channel restarts inside a pass", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &, uint32_t &, uint32_t &) {
        if (pass() == 6 && op == 0x30 && p == 7) restartChannel();
        return true;};}, [] {CHECK(b[TBAT_TMO] == 1 && b[TBAT_COMPLETE] == b[TBAT_PASSES] - 1 && b[TBAT_PUB_UPD] == b[TBAT_PASSES] - (3 + 3) && gTold.size() == 1);});   // the one with two starts (its answer is of the old one), the first of the new one, one alone
    // The cases of reviews 3, 4 and 5. Each has a truth, by pass, and faults; every notification is held against the truth.
    enum {CLEAN, ZERO, ZERO_501, STEP, STEP_GAPS, FULL_ONCE, FULL_NO_TEMP, FIRST_ZERO, FIRST_CLEAN, UNPLUG, ALT_TIMEOUT, ALT_ERROR, NO_SOC, RESET2, RESET3, RESET4, STALE_SWITCH, LATE7, LATE8, DROPPED, READ1, FULL_2, FULL_2_PLUS,
        NO_STATUS, NO_FULL, DRIFT, ZERO_ONCE, NOT_CHARGING, SETTLED_ZERO, SETTLED, FALSE_2, FALSE_0, REPLUG, REPLUG_DROPPED, LOW_NO_FULL, LOW_TURNS, LOW_TOGETHER, SAME_CHARGE, SAME_CHARGE_CYCLES, OLD_STATUS, CASES};
    static const struct {const char *name; int off, back, low, percent; bool unknown;} reviewed[CASES] = {   // s: first told offline, online again, 5 % or less; -1 never. At the end: percent, -1 unknown. Unknown at any time
        {"low-clean", 155, -1, 545, 5, false},
        {"low-zero", 155, -1, 545, 5, false},
        {"low-501-zero", 155, -1, 545, 5, false},
        {"real-step", 155, -1, 155, 2, false},
        {"real-step-gaps", 155, -1, 155, 2, false},
        {"full-step", 155, -1, 155, 2, false},
        {"full-step-no-temp", -1, -1, -1, -1, true},
        {"jump-first-zero", 155, -1, 251, 5, false},
        {"jump-first-clean", 155, -1, 251, 5, false},
        {"unplug", 155, -1, -1, 100, false},
        {"usb-alt-timeout", -1, -1, -1, -1, true},
        {"usb-alt-error", 166, -1, -1, 100, false},
        {"no-soc-alt-error", -1, -1, -1, -1, true},
        {"reset2", -1, -1, -1, 100, false},
        {"reset3", -1, -1, -1, 100, false},
        {"restart-defaults", -1, -1, -1, 100, false},
        {"stale-switch", -1, -1, -1, -1, true},
        {"late7", -1, -1, -1, 100, false},
        {"late8", -1, -1, -1, 100, true},
        {"delay-control", -1, -1, -1, 100, true},
        {"read1", 0, 0, 0, 0, false},
        {"full-2pct", 155, -1, -1, 98, false},
        {"full-2pct-plus", 155, -1, -1, 98, false},
        {"off-missing-status", -1, -1, -1, -1, true},
        {"off-missing-full", -1, -1, -1, -1, true},
        {"off-drifting-full", 155, -1, -1, 100, false},
        {"transient-zero", -1, -1, -1, 100, false},
        {"online-discharging", -1, -1, -1, 100, false},
        {"settled-zero", 155, -1, -1, 99, false},
        {"settled-control", 155, -1, -1, 99, false},
        {"review5-1a-false-2", 155, -1, 155, 4, false},
        {"review5-1b-false-0", 155, -1, 236, 3, false},
        {"review5-2-replug", -1, -1, -1, 100, true},
        {"review5-2-control", -1, -1, -1, 100, true},
        {"review5-3a-no-full", -1, -1, -1, -1, true},
        {"review5-3b-in-turns", -1, -1, -1, -1, true},
        {"review5-3-control", 166, -1, 166, 2, false},
        {"review5-4a-same-charge", -1, -1, -1, -1, true},
        {"review5-4b-no-restart", 155, -1, -1, 57, false},
        {"review5-old-status", -1, -1, -1, 100, true},
    };
    for (int n = 0; n < CASES; ++n) scenario(reviewed[n].name, [=] {
        S.args = n == READ1 ? both : pub;
        if (n <= ZERO_501) S.runFor = 670;
        if ((n >= RESET2 && n <= RESET4) || n == SAME_CHARGE) {S.downAt = 125; S.upAt = 140;}
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &r, uint32_t &d) {
            const int i = (int)pass() + 1;
            const unsigned f = fieldOf(op, p);
            const auto in = [=](int from, int to) {return n >= from && n <= to;};
            // the truth
            const bool off = i >= 6 && (n == STALE_SWITCH ? i >= 10 && i <= 11 : n == REPLUG || n == REPLUG_DROPPED ? i <= 7 : in(LATE7, DROPPED) || n == ZERO_ONCE ? i == 6 : !in(RESET2, RESET4) && n != NOT_CHARGING && n != OLD_STATUS);
            const bool drains = off || (i >= 6 && n == NOT_CHARGING) || (i >= 7 && n == OLD_STATUS);
            int soc = in(CLEAN, FIRST_CLEAN) || in(FALSE_2, FALSE_0) || in(LOW_NO_FULL, LOW_TOGETHER) ? 2000 : n >= SETTLED_ZERO && n <= SETTLED && i >= 6 ? 9900 : 9950;
            if (i >= 6) {
                if (n <= ZERO_501) soc = i < 20 ? 2000 - (i - 5) * 100 : n == ZERO_501 ? 501 : 500;
                if (in(STEP, FULL_NO_TEMP) || in(LOW_NO_FULL, LOW_TOGETHER)) soc = 200;
                if (in(FIRST_ZERO, FIRST_CLEAN)) soc = i < 10 ? 2000 : 500;
                if (n == FALSE_2) soc = 400;
                if (n == FALSE_0) soc = i < 9 ? 2000 : 300;
                if (in(FULL_2, FULL_2_PLUS)) soc = 9800;
            }
            if (in(SAME_CHARGE, SAME_CHARGE_CYCLES)) soc = 5700;
            gTruth.set(gNow / 1000000, !off, soc);
            if (f == TBF_USB_ONLINE) v = !off;
            if (f == TBF_STATUS && drains) v = 2;
            if (f == TBF_CURRENT && drains) v = -500000;
            if (f == TBF_CAPACITY) v = soc;
            if (f == TBF_CHARGE && soc < 9800) v = soc * 593;
            if (in(SAME_CHARGE, SAME_CHARGE_CYCLES)) {if (f == TBF_CHARGE) v = 3497000; if (f == TBF_FULL) v = 6189000; if (f == TBF_CYCLES) v = n == SAME_CHARGE ? 3 : 0;}
            if (in(FULL_2, FULL_2_PLUS) && i >= 6 && f == TBF_FULL) v = 5930000 + 5930000 / 50 + (n == FULL_2_PLUS);
            if (n == DRIFT && i >= 6 && f == TBF_FULL) v += 1000 * (i - 5);
            // what goes wrong
            if (i < 6) return true;
            const int resets = n == RESET2 || n == SAME_CHARGE ? 7 : n == RESET3 ? 8 : n == RESET4 ? 9 : 0;
            if (i <= resets) {
                static const struct {unsigned field; int32_t value;} start[] = {{TBF_FULL, 3500000}, {TBF_CHARGE, 3497000}, {TBF_CYCLES, 0}, {TBF_CAPACITY, 9994}, {TBF_CURRENT, -1470000}, {TBF_STATUS, 2}, {TBF_USB_ONLINE, 0}};
                for (const auto &x : start) if (x.field == f) v = x.value;
                return true;
            }
            const bool odd = i % 2;
            switch (f) {
            case TBF_CAPACITY:
                if ((in(ZERO, ZERO_501) && i == 21) || (n == FIRST_ZERO && i == 12) || (n == ZERO_ONCE && i == 6) || (n == SETTLED_ZERO && i == 10) || (n == FALSE_0 && i == 11)) v = 0;
                if (n == FALSE_2 && i == 10) v = 200;
                if ((n == STEP_GAPS && i % 3 == 2) || n == NO_SOC || n == STALE_SWITCH || (n == FALSE_0 && i == 10)) r = 1;
                break;
            case TBF_FULL:
                if (in(FULL_ONCE, FULL_NO_TEMP) && i == 6) v = 5500000;
                if (n == NO_FULL || n == LOW_NO_FULL || n == SAME_CHARGE || (in(LOW_TURNS, LOW_TOGETHER) && !odd)) r = 1;
                break;
            case TBF_CHARGE: if ((n == LOW_TURNS && odd) || (n == LOW_TOGETHER && !odd)) r = 1; break;
            case TBF_TEMPERATURE: if (n == FULL_NO_TEMP && i >= 7) r = 1; break;
            case TBF_STATUS:
                if (n == NO_STATUS) r = 1;
                if (n == OLD_STATUS) d = i == 6 ? 60050 : 100;   // the answer of pass 6 comes while the third pass from it would ask
                break;
            case TBF_USB_ONLINE:
                if ((n == ALT_ERROR || n == NO_SOC) && !odd) r = 1;
                if ((n == ALT_TIMEOUT && !odd) || (i == 6 && (n == READ1 || n == DROPPED || n == REPLUG_DROPPED))) return false;
                if (in(LATE7, LATE8) || n == REPLUG) d = i != 6 ? 100 : n == LATE7 ? 30050 : 60050;
                break;
            default: break;
            }
            return true;
        };
    }, [=] {
        CHECK(b[TBAT_PASSES] >= (n == ALT_TIMEOUT ? 9u : 13u));
        onlyReads();
        if (n == READ1) {CHECK(!gRegistered && !gMessages && b[TBAT_TMO] == 1 && b[TBAT_COMPLETE] + 2 == b[TBAT_PASSES] && b[TBAT_VALID] == THOR_BATT_ALL); return;}
        int off = -1, back = -1, low = -1;
        bool unknown = false;
        for (const Told &x : gTold) {
            const auto &m = x.v;
            if (!known(x)) {unknown = true; continue;}
            const int at = (int)s(x.at), percent = (int)m.at("CurrentCapacity");
            const bool on = m.at("ExternalConnected");
            CHECK(!gTruth.wrongTold(x.at / 1000000, on, percent, 90000) && !(m.count("IsCharging") && m.at("IsCharging") && m.at("Amperage") < 0));
            if (!on && off < 0) off = at;
            if (on && off >= 0 && back < 0) back = at;
            if (percent <= 5 && low < 0) low = at;
        }
        const auto &want = reviewed[n];
        const int percent = known(gTold.back()) ? (int)gRegistry.at("CurrentCapacity") : -1;
        const auto near = [](int x, int y) {return x - y <= 1 && y - x <= 1;};
        const bool same = near(off, want.off) && near(back, want.back) && near(low, want.low) && percent == want.percent && unknown == want.unknown;
        CHECK(same);
        if (!same) printf("{\"%s\", %d, %d, %d, %d, %s},\n", want.name, off, back, low, percent, unknown ? "true" : "false");
        if (n == FULL_2 || n == FULL_2_PLUS) CHECK(gRegistry.at("AppleRawMaxCapacity") == 6048);
    });
    // Unplugged after pass 6, which said online; pass 7 says it once more, the one wrong value, and then nothing is answered.
    scenario("publish, a wrong answer after the change, then none", [=] {S.args = pub; S.pmic = [](uint32_t, uint32_t, int32_t &, uint32_t &r, uint32_t &) {r = pass() >= 7; return true;};}, [] {
        CHECK(gTold.size() == 2 && !known(gTold[1]) && s(gTold[1].at) >= 270 && s(gTold[1].at) <= 152 + 150);
    });
    // From pass 6 on each answer takes 1.9 s and the charge does not fit: the state gets too old inside a pass of 34 s, and is not kept to its end.
    scenario("publish, slow passes that do not count", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {if (pass() >= 5) {d = 1900; if (op == 0x30 && p == 4) v = 5000;} return true;};}, [] {
        CHECK(!b[TBAT_TMO] && gTold.size() == 2 && !known(gTold[1]) && s(gTold[1].at) >= 210 && s(gTold[1].at) <= 213);
    });
    // Review 6, 1: the voltage of pass 6 comes 2005 ms after its question, and the client runs 40 ms late: 1 when its wait is over, 2 between the end
    // of the wait and the next look at the answer, 3 right after the question was queued, before it waits. An answer after its time is never used, whoever sees it first.
    for (int n = 1; n <= 3; ++n) scenario(n == 1 ? "review6-1 late answer, late client" : n == 3 ? "review6-1 late answer, client late after sending" : "review6-1 late answer in the gap after the wait", [=] {
        static uint64_t over;   // shortly before the end of the 2 s: the client counts them from before the DSP has the question
        S.args = pub;
        S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {if (pass() == 5 && op == 0x30 && p == 7) {v = 4100000; d = 2005; over = gNow + 1900000000ull;} return true;};
        S.late = [=](Scenario::Late where) {
            static bool done;
            if (n == 3) {
                bool queued = false;   // the voltage
                for (unsigned i = 0; i < gClientCount; ++i) queued = queued || (!strcmp(gClients[i].name, "PMIC_RTR_ADSP_APPS") && gClients[i].count && get32(gClients[i].queue[gClients[i].head].data + 16) == 7);
                if (done || where != Scenario::kBeforeLock || pass() != 5 || !queued) return 0u;
                done = true;
                return 40u;
            }
            if (done || pass() != 5 || where != (n == 1 ? Scenario::kTimer : Scenario::kAfterLock) || (n == 1 ? !b[TBAT_REQ] || b[TBAT_REQ] != 5 * 18 + 5 : !over || gNow < over)) return 0u;
            done = true;
            return 40u;
        };}, [] {
        onlyReads();
        CHECK(b[TBAT_TMO] == 1 && b[TBAT_COMPLETE] == b[TBAT_PASSES] - 1 && b[TBAT_PUB_UPD] == b[TBAT_PASSES] - 4 && b[TBAT_ANS] == b[TBAT_REQ] && !b[TBAT_OTHER]);   // it settles its question
        CHECK(b[TBAT_VALID] == THOR_BATT_ALL && gTold.size() == 1);
        for (const Told &x : gTold) CHECK(x.v.at("Voltage") == 4419);
    });
    // Review 6, 2: nothing changes; the first answers of passes 6 and 8 come after 50 and 20 s. Unknown counted from pass 5, although 5 and 7 agreed:
    // then passes 9 and 10 are not enough.
    scenario("review6-2 the same values after unknown", [=] {S.args = pub; S.pmic = [](uint32_t op, uint32_t p, int32_t &, uint32_t &, uint32_t &d) {
        if (op == 0x30 && p == 0) {gBegan.push_back(gNow / 1000000); d = pass() == 5 ? 50000 : pass() == 7 ? 20000 : 0;} return true;};}, [] {
        onlyReads();
        CHECK(b[TBAT_TMO] == 2 && gTold.size() == 3 && !known(gTold[1]) && s(gTold[1].at) >= 240 && s(gTold[1].at) <= 251 && gTold[1].at / 1000000 < gBegan.at(8));
        CHECK(known(gTold.back()) && gTold.back().v == gTold[0].v && gTold.back().at / 1000000 >= gBegan.at(10) && gTold.back().at / 1000000 < gBegan.at(10) + 1000);
    });
    // Review 7: nothing changes; from pass 6 on the last answer takes the whole 2 s, which is too late. The client says unknown; the record must see
    // it too: had the first state been left standing, it is too old 150 s after pass 5. 2: the channel goes down after pass 6, for good.
    for (int n = 1; n <= 2; ++n) scenario(n == 1 ? "review7 the last answer after 2000 ms" : "review7 the last answer after 2000 ms, then the channel down", [=] {
        S.args = pub; S.runFor = 1210; S.downAt = n == 2 ? 155 : 0;
        S.pmic = [](uint32_t op, uint32_t p, int32_t &, uint32_t &, uint32_t &d) {if (pass() >= 5 && op == 0x32 && p == 7) d = 2000; return true;};}, [=] {
        CHECK(b[TBAT_COMPLETE] == 5 && (n == 2 || b[TBAT_TMO] > 30) && gTold.size() >= 2 && known(gTold[0]) && !known(gTold.back()));
        const uint64_t old = gRecord.tooLong(gTold[0].at / 1000000, gNow / 1000000);
        CHECK(old && s(old * 1000000) >= 268 && s(old * 1000000) <= 273);
        if (gRecord.agreed.size() > 4) printf("%s: the record has %u agreed passes, the last at %u s\n", gName, (unsigned)gRecord.agreed.size(), (unsigned)s(gRecord.agreed.back() * 1000000));
    });
    // Random faults (thor_batt_faults.h) through the real client. Every notification is held against the truth of that moment, and what stands
    // between them, up to the next one or the end of the run: 150 s after the truth went away from it, or after two passes agreed for the last time
    // by the simulator's record (gRecord), it has to be gone. In one run of 8 the channel goes down, in half of these for good: no question follows.
    {   // the two judges by hand
        BattTruth x; x.set(1000, 1, 8500); x.set(50000, 0, 1000);
        CHECK(!x.wrongTold(60000, 1, 10, 90000) && !x.together(60000, 1, 10, 90000) && x.together(60000, 1, 85, 90000) && x.together(60000, 0, 10, 90000));
        BattRecord r; r.agreed = {100000, 200000};
        CHECK(!r.tooLong(100000, 350000) && r.tooLong(100000, 350001) == 350000 && r.tooLong(90000, 120000) == 90000 && r.tooLong(400000, 400001) == 400000);
        r.agreed.push_back(360000); CHECK(r.tooLong(100000, 500000) == 350000 && !r.tooLong(360000, 510000));
    }
    const char *const runs = getenv("THOR_BATT_RUNS");
    static BattFaults f;
    static unsigned *const seen = static_cast<unsigned *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));   // runs told, notifications, unknown, quiet moments looked at, runs that failed, combinations not true together within 90 s, at no time, channel down
    static bool wrong;
    static const auto fault = [](const char *what, uint64_t ms) {if (!wrong) printf("%s: %s at %u s\n", gName, what, (unsigned)(ms / 1000 - gReleased / 1000000000ull)); wrong = true;};
    const uint32_t seeds = runs ? (uint32_t)atoi(runs) : 4000u;
    for (uint32_t seed = 1; seed <= seeds; ++seed) {
        char name[40]; snprintf(name, sizeof name, "faults, seed %u", seed);
        scenario(name, [=] {
            S.args = pub; S.runFor = 1210; f.begin(seed); wrong = false;
            if (seed % 8 == 5) {S.downAt = 300 + seed * 37 % 700; S.upAt = seed % 16 == 5 ? S.downAt + 10 + seed % 300 : 0; ++seen[7];}
            S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &r, uint32_t &d) {
                const uint64_t ms = gNow / 1000000;
                const BattFaults::Reply y = f.ask(fieldOf(op, p), pass(), ms);
                if (S.upAt && s(gNow) >= S.upAt) f.faultMs = std::max<uint64_t>(f.faultMs, gReleased / 1000000 + S.upAt * 1000ull);
                const bool now = !gTold.empty() && known(gTold.back());
                if (gRegistered && f.value[TBF_CAPACITY] >= 500 && ms > f.faultMs + 300000 && ms > f.stepMs + 300000) {   // nothing went wrong for 5 minutes; near 2 % the two numbers may differ for long
                    ++seen[3];
                    if (!now || f.truth.wrongTold(ms, (int32_t)gRegistry.at("ExternalConnected"), (int32_t)gRegistry.at("CurrentCapacity"), 60000)) fault("not told in spite of good answers", ms);
                }
                if (f.restart) restartChannel();
                v = y.value; r = y.kind == BattFaults::kError; d = y.ms;
                return y.kind != BattFaults::kTimeout;
            };
        }, [] {
            for (size_t i = 0; i < gTold.size(); ++i) {
                const Told &x = gTold[i];
                ++seen[1];
                if (!known(x)) {++seen[2]; continue;}
                static const char *const what[] = {"", "wrong external power told", "wrong charge told", "false final warning told"};
                const uint64_t from = x.at / 1000000, to = (i + 1 < gTold.size() ? gTold[i + 1].at : gNow) / 1000000;
                const int32_t on = (int32_t)x.v.at("ExternalConnected"), percent = (int32_t)x.v.at("CurrentCapacity");
                if (const int bad = f.truth.wrongTold(from, on, percent, 90000)) fault(what[bad], from);
                else {seen[5] += !f.truth.together(from, on, percent, 90000); seen[6] += !f.truth.together(from, on, percent, from);}
                for (uint64_t ms = from;; ms = std::min(ms + 5000, to)) {
                    if (f.truth.wrongTold(ms, on, percent, 150000)) {fault("a wrong state stands", ms); break;}
                    if (ms == to) break;
                }
                if (const uint64_t ms = gRecord.tooLong(from, to)) fault("a state stands 150 s after passes agreed", ms);
            }
            seen[0] += gRegistered; seen[4] += wrong;
            CHECK(!wrong && !b[TBAT_REFUSED] && b[TBAT_PUB_ON] == 1);
        });
    }
    printf("faults: %u runs, %u published, %u notifications, %u of them unknown, %u looks at an undisturbed state, %u runs failed\n", seeds, seen[0], seen[1], seen[2], seen[3], seen[4]);
    printf("faults: external power and charge never true together: %u notifications in the 90 s before, %u at any time before; channel down in %u runs\n", seen[5], seen[6], seen[7]);
    CHECK(seen[0] > seeds / 2 && seen[2] > seeds / 4 && seen[3] > seeds);
    const int32_t classes[] = {0, 1, -1};
    for (const int32_t registered : classes) scenario("publish, class not registered", [=] {S.args = pub; S.batteryClass = registered;}, [] {
        started(); onlyReads(); CHECK((int)b[TBAT_PUB] == -1 && b[TBAT_PUB_ON] == 1 && b[TBAT_COMPLETE] >= 13 && !gAttached && gObjects == 2);
    });
    scenario("publish, no object", [=] {S.args = pub; S.noObject = true;}, [] {onlyReads(); CHECK((int)b[TBAT_PUB] == -2 && b[TBAT_COMPLETE] >= 13 && !gAttached);});

    // ---- thor-lowbat: the check on the real client's thread ----
    static volatile uint32_t *const low = native_thor_lowbat;
    static const auto since = [](uint64_t ms) {return (double)ms / 1000 - (double)gReleased / 1e9;};
    static const auto began = [] {static uint32_t seen = ~0u; if (pass() != seen) {seen = pass(); gBegan.push_back(gNow / 1000000);}};
    // The number of the pass or look this question is of (from 1), and whether it is a look: that begins with the charge and has no question before it.
    struct Round {unsigned n = 0, last = TBF_FIELDS, look = 0; bool first = false;};   // look: 1, 2, .. in a check, 0 a pass
    static Round round;
    static uint64_t *const between = static_cast<uint64_t *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));   // the shortest ms from the voltage question of look 6 to that of look 7; how often
    static uint64_t voltage6;
    static const auto rounds = [](unsigned f) {
        const bool isPass = f == TBF_STATUS, isLook = f == TBF_CAPACITY && round.last != TBF_CHARGE_TYPE;
        round.first = isPass || isLook;
        if (round.first) {++round.n; round.look = isPass ? 0 : round.look + 1; roundMs = gNow / 1000000; if (round.look == 6) afterWaitMs = roundMs;}
        round.last = f; roundNow = round.n;
        if (f == TBF_VOLTAGE && round.look == 6) voltage6 = gNow / 1000000;
        if (f == TBF_VOLTAGE && round.look == 7) {const uint64_t ms = gNow / 1000000 - voltage6; between[0] = between[1]++ ? std::min(between[0], ms) : ms;}
    };
    // From pass 6 on (150 s): 4 %, 3600 mV, unplugged, unless a case says otherwise. Expected: the five looks at 150 to 170 s, up to 5.2 s for the log, the last
    // two looks (answers at once, 5 s from the first to the second), up to 1 s for the thread. Restart: in the look of 160 s; the pass of 170 s is the first of the new start, then the check of 200 s.
    enum {L_ACT, L_READ, L_READ_RECORD, L_READ_REFUSED, L_RECORD, L_ZERO, L_UNFIT, L_DRAIN, L_CHARGE, L_ERROR, L_ERROR_LOOK, L_SILENT, L_STOPS, L_PLUGGED, L_HOT, L_RESTART, L_FAKE, L_FAKE_RECORD, L_NOFAKE, L_FAKE_ZERO, L_CASES};
    static const struct {const char *name, *args; int off;} guards[L_CASES] = {   // off: s after the release, the start of the wait for the log; -1 never
        {"lowbat, unplugged and low", "thor-adsp=2 thor-batt=2 thor-lowbat=2", 170}, {"lowbat, macOS cannot be told", "thor-adsp=2 thor-batt=2 thor-lowbat=2", 170},
        {"lowbat, thor-batt=1, record only, refused", "thor-adsp=2 thor-batt=1 thor-lowbat=1", -1}, {"lowbat, thor-batt=1, refused", "thor-adsp=2 thor-batt=1 thor-lowbat=2", -1},
        {"lowbat, record only", "thor-adsp=2 thor-batt=2 thor-lowbat=1", -1}, {"lowbat, off", "thor-adsp=2 thor-batt=2 thor-lowbat=0", -1},
        {"lowbat, macOS is told unknown", "thor-adsp=2 thor-batt=2 thor-lowbat=2", 170}, {"lowbat, drained with the charger in", "thor-adsp=2 thor-batt=2 thor-lowbat=2", 170},
        {"lowbat, low and charging", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1}, {"lowbat, never a whole pass", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1},
        {"lowbat, never a whole look", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1}, {"lowbat, no answers when low", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1},
        {"lowbat, answers stop in the check", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1}, {"lowbat, plugged in in the check", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1},
        {"lowbat, zero next to a good voltage", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1}, {"lowbat, the channel restarts in the check", "thor-adsp=2 thor-batt=2 thor-lowbat=2", 220},
        {"lowbat, fake", "thor-adsp=2 thor-batt=2 thor-lowbat=2 thor-lowbat-fake=300", 0}, {"lowbat, fake, record only", "thor-adsp=2 thor-batt=2 thor-lowbat=1 thor-lowbat-fake=300", -1},
        {"lowbat, healthy", "thor-adsp=2 thor-batt=2 thor-lowbat=2", -1}, {"lowbat, fake, off", "thor-adsp=2 thor-batt=2 thor-lowbat=0 thor-lowbat-fake=300", -1}};
    for (int n = 0; n < L_CASES; ++n) scenario(guards[n].name, [=] {
        S.args = guards[n].args;
        if (n == L_READ || n == L_RESTART) S.batteryClass = 0;
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &r, uint32_t &) {
            const unsigned f = fieldOf(op, p);
            const double at = since(gNow / 1000000);
            began(); rounds(f);
            if (n >= L_FAKE || at < 149) return true;
            const bool usb = n == L_DRAIN || n == L_CHARGE || (n == L_PLUGGED && at >= 163);
            if (f == TBF_USB_ONLINE) v = usb;
            if (f == TBF_STATUS) v = 2;
            if (f == TBF_CURRENT) v = n == L_CHARGE || (n == L_PLUGGED && usb) ? 500000 : -912000;
            if (f == TBF_VOLTAGE) v = n == L_DRAIN || n == L_CHARGE ? 3350000 : n == L_HOT ? 3800000 : 3600000;
            if (f == TBF_CAPACITY) v = n == L_HOT ? 0 : 400;
            if (f == TBF_CHARGE) v = n == L_UNFIT ? 462540 : n == L_HOT ? 0 : 237200;   // 7.8 %: 3.8 points off, not told
            if (n == L_RESTART && round.look == 3 && f == TBF_VOLTAGE && at < 165) restartChannel();
            if ((n == L_ERROR && f == TBF_TEMPERATURE) || (n == L_ERROR_LOOK && round.look && f == TBF_FULL)) r = 1;
            return !(n == L_SILENT || (n == L_STOPS && at >= 163));
        };
    }, [=] {
        onlyReads();
        const int off = guards[n].off;
        CHECK(gPowerOff.size() == (off >= 0) && gHalts == (off >= 0));   // the simulated board does not go off, so the fallback follows, once
        if (off > 0 && !gPowerOff.empty()) {
            const double at = since(gPowerOff[0]);
            if (getenv("THOR_LOWBAT_SAY")) printf("%s: off at %.2f s\n", gName, at);
            if (at < off || at > off + 11.2) {printf("%s: off at %.1f\n", gName, at); CHECK(!"the time of the power-off");}
        }
        const auto gap = [](size_t i) {return (int)((gBegan.at(i + 1) - gBegan.at(i) + 500) / 1000);};
        if (n == L_CHARGE) {   // it contradicts itself: 10 to 13 s, not always the same
            uint64_t least = ~0ull, most = 0;
            for (size_t i = 8; i + 1 < gBegan.size(); ++i) {const uint64_t ms = gBegan[i + 1] - gBegan[i]; least = std::min(least, ms); most = std::max(most, ms);}
            CHECK(least >= 9900 && most <= 13200 && most - least > 1500);
        }
        if (n == L_CHARGE || n == L_NOFAKE) CHECK((n == L_CHARGE || gap(gBegan.size() - 2) == 30) && low[TLOW_STATE] == 1 && !low[TLOW_CHECKS] && low[TLOW_PASSES] == b[TBAT_COMPLETE]);
        if (n == L_RECORD) CHECK(low[TLOW_STATE] == 7 && low[TLOW_OFF_AT] && low[TLOW_CHECKS] == 1 && b[TBAT_PASSES] > 10);   // and reading goes on
        if (n == L_READ_REFUSED || n == L_READ_RECORD) CHECK((int)low[TLOW_STATE] == -20 && !low[TLOW_PASSES] && gap(6) == 30);
        if (n == L_ZERO || n == L_FAKE_ZERO) {for (unsigned i = 0; i < TLOW_WORDS; ++i) CHECK(!low[i]); CHECK(b[TBAT_REQ] <= 18 * (b[TBAT_PASSES] + 1));}
        if (n == L_UNFIT) CHECK(gTold.size() == 2 && !known(gTold[1]) && gTold[1].v.at("ExternalConnected") == 1);   // it went off before macOS was told anything of it
        if (n == L_ERROR || n == L_SILENT) CHECK(low[TLOW_PASSES] == 5 && low[TLOW_STATE] == 1 && !low[TLOW_CHECKS]);
        if (n == L_ERROR_LOOK) CHECK(low[TLOW_CHECKS] >= 10 && low[TLOW_ENDED] == 1 && (int)low[TLOW_WHY] == -2 && gap(8) == 10);
        if (n == L_STOPS || n == L_PLUGGED) CHECK(low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == 4 && low[TLOW_STATE] == 1 && !low[TLOW_SEQ]);
        if (n == L_RESTART) CHECK(low[TLOW_CHECKS] == 2 && low[TLOW_ENDED] == 3);
        if (n == L_HOT) CHECK((int)low[TLOW_WHY] == -1 && !low[TLOW_CHECKS]);
        if (n == L_FAKE || n == L_FAKE_RECORD) {
            CHECK(n == L_FAKE_RECORD ? gPowerOff.empty() && low[TLOW_STATE] == 7 && low[TLOW_OFF_AT] >= 320 && low[TLOW_OFF_AT] <= 351 : gPowerOff.at(0) >= 320000 && gPowerOff[0] <= 362000);   // from 300 s on: up to 30 s to the pass, 20 s for five looks; then 5.2 s, 5 s between the last two and 1 s
            CHECK(low[TLOW_FAKED] == 1 && low[TLOW_MV] == 3300 && gTold.size() == 1);
            CHECK(gRegistry.at("Voltage") == 4419 && gRegistry.at("CurrentCapacity") == 100 && b[(unsigned)TBAT_VALUE + TBF_VOLTAGE] == 4419000);   // macOS and the battery rows keep the real one
        }
    });
    // The channel is lost while an answer is out, and is back before it comes: the answer counts for nothing. 1: the last question of the first pass, 0.8 s after
    // the release, down at 1 s, up at 2 s, the answer 1.5 s late (review 10). 2: the voltage of the third look, 3300 mV; the battery is good from then on.
    for (int n = 1; n <= 2; ++n) scenario(n == 1 ? "review10 the channel is lost in the last question" : "review10 the channel is lost in a look", [=] {
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2";
        if (n == 1) {S.downAt = 1; S.upAt = 2;}
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
            const unsigned f = fieldOf(op, p);
            static bool lost;
            rounds(f);
            if (n == 1) {
                if (!pass() && f == TBF_USB_ADAPTER) d = 1500;
                if (pass() == 1 && f == TBF_STATUS) CHECK(since(gNow / 1000000) > 3 && !(b[TBAT_VALID] >> TBF_USB_ADAPTER & 1u) && b[TBAT_TMO] == 1);
                return true;
            }
            if (since(gNow / 1000000) < 149) return true;
            if (f == TBF_USB_ONLINE) v = 0;
            if (f == TBF_CURRENT) v = -900000;
            if (f == TBF_VOLTAGE) v = lost ? 3700000 : 3300000;
            if (!lost && round.look == 3 && f == TBF_VOLTAGE) {lost = true; d = 1500; restartChannel();}
            return true;
        };
    }, [=] {onlyReads(); CHECK(gPowerOff.empty() && b[TBAT_TMO] == 1 && b[TBAT_COMPLETE] == b[TBAT_PASSES] - (n == 1) && low[TLOW_CHECKS] == (n == 2 ? 1u : 0u));});
    // The channel restarts between two questions, when no answer is out: every read is good, but they are of two starts. 0: in a pass, 1: in the third look.
    for (int n = 0; n < 2; ++n) scenario(n ? "lowbat, the channel restarts between two questions of a look" : "publish, the channel restarts between two questions of a pass", [=] {
        static bool armed, done;
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.runFor = n ? 174 : 400;   // the second check is at 176 s
        S.late = [](Scenario::Late where) {
            if (armed && !done && where == Scenario::kBeforeLock && b[TBAT_ANS] == b[TBAT_REQ]) {done = true; restartChannel();}
            return 0u;
        };
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {
            const unsigned f = fieldOf(op, p);
            rounds(f);
            armed = armed || (f == TBF_VOLTAGE && (n ? round.look == 3 : pass() == 6));
            if (!n || since(gNow / 1000000) < 149) return true;
            if (f == TBF_USB_ONLINE) v = 0;
            if (f == TBF_CURRENT) v = -900000;
            if (f == TBF_VOLTAGE) v = 3300000;
            return true;
        };
    }, [=] {
        onlyReads();
        CHECK(!b[TBAT_TMO] && b[TBAT_COMPLETE] == b[TBAT_PASSES] && gPowerOff.empty());
        if (n) CHECK(low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == 3);   // the pass after it is the first of the new start
        else CHECK(b[TBAT_PUB_UPD] == b[TBAT_PASSES] - (3 + 3) && gTold.size() == 1);   // as when it restarts with an answer out
    });
    // Only one of the values gets good, in the third look: each of them is asked for again.
    static const struct {const char *name; unsigned field; int32_t good;} each[] = {{"lowbat, only the capacity gets good", TBF_CAPACITY, 2000}, {"lowbat, only the charge gets good", TBF_CHARGE, 1186000},
        {"lowbat, only the full charge gets good", TBF_FULL, 1000000}, {"lowbat, only the current gets good", TBF_CURRENT, 900000}, {"lowbat, only the voltage gets good", TBF_VOLTAGE, 3650000}, {"lowbat, only USB gets good", TBF_USB_ONLINE, 1}};
    for (const auto &x : each) scenario(x.name, [=] {
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.runFor = 300;
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &) {
            const unsigned f = fieldOf(op, p);
            const bool charge = x.field == TBF_CAPACITY || x.field == TBF_CHARGE || x.field == TBF_FULL || x.field == TBF_USB_ONLINE;   // low by the charge; else by the voltage, with the charger in
            if (since(gNow / 1000000) < 149) return true;
            if (f == TBF_USB_ONLINE) v = !charge;
            if (f == TBF_CURRENT) v = -900000;
            if (f == TBF_VOLTAGE) v = charge ? 3600000 : 3300000;
            if (f == TBF_CAPACITY) v = charge ? 400 : 2000;
            if (f == TBF_CHARGE) v = charge ? 237200 : 1186000;
            if (f == x.field && since(gNow / 1000000) >= 159) v = x.good;
            return true;
        };
    }, [] {onlyReads(); CHECK(gPowerOff.empty() && low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == 3 && !low[TLOW_WHY]);});
    // Reviews 8 and 9, with the times moved to where the check can still be wrong: from pass 5 on (counted from 0; 150 s) unplugged, 20 % and 3300 mV up to a
    // moment (good), 3650 mV after it. The five looks are at 150 to 170 s, the wait for the log follows. lie: one pass with a wrong 3300 mV. never: never off;
    // else off between least and most.
    // 8-1a, b: two low passes' time, then only passes that fail but for the one with the wrong value; 8-2: good from the wait for the log on; 8-3: low for good, drained also with
    // the charger in, one good voltage in every ten passes, a wrong value. 9-1: the client loses the processor after a pass; 9-1b: as 8-2, and it stands
    // still for 3 s in look 6; 9-2a a wrong value soon after; 9-2b no whole pass after; 9-3: from the first pass on 4 %, the charger is in with a heavy load
    // for 1.8 s of every 30 s: every value is true, together they are not. 9-4: the voltage of the third look comes 80.5 s late, and there is a wrong value
    // later; with thor-batt=1 (refused), without the class, without the object.
    enum {E_1A, E_1B, E_2, E_3, N_HAND, N_HAND_END, N_LIE, N_NONE, N_MIX, N_OLD, N_OLD_CLASS, N_OLD_OBJECT, N_CASES};
    static const struct {const char *name; double good; int lie, least, most;} old[N_CASES] = {
        {"review8-1a two low passes and a wrong one", 165, 14, 0, 0}, {"review8-1b two low passes and a wrong one, macOS not told", 165, 14, 0, 0},
        {"review8-2 good again while the log is written", 0, -1, 0, 0}, {"review8-3 a wrong good value in every ten passes", 9999, -1, 170, 187},
        {"review9-1 good again, the client late after a pass", 165, -1, 0, 0}, {"review9-1b good again while the log is written, the client late", 0, -1, 0, 0},
        {"review9-2a good again, then one wrong value", 165, 6, 0, 0}, {"review9-2b good again, then no whole pass", 166, -1, 0, 0},
        {"review9-3 values of different moments", 9999, -1, 50, 360}, {"review9-4 an old answer taken for a new one, thor-batt=1", 165, 11, 0, 0},
        {"review9-4b an old answer taken for a new one, macOS not told", 165, 11, 0, 0}, {"review9-4c an old answer taken for a new one, no power source", 165, 11, 0, 0}};
    // 8-3: five looks end 20 s after the pass of 150 s at the earliest; at the latest the next pass, 5 s after the wrong one, then 20 s, 5.2 s for the log, 5 s between the last two, 1 s for the
    // thread. 9-3: low from the start on, so the 6 minutes of the brief; the pass of 30 s is the first that counts, 20 s for five looks.
    static double cycle;   // 9-3: the 30 s are counted from the start of the first pass
    static bool better;    // 8-2, 9-1b
    for (int n = 0; n < N_CASES; ++n) scenario(old[n].name, [=] {
        S.args = n == N_OLD ? "thor-adsp=2 thor-batt=1 thor-lowbat=2" : "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.runFor = 1020;
        S.batteryClass = n == E_1B || n == N_OLD_CLASS ? 0 : 2; S.noObject = n == N_OLD_OBJECT; S.noLog = n == E_2 || n == N_HAND_END;
        if (n == N_HAND) S.late = [](Scenario::Late where) {static uint32_t seen; if (where != Scenario::kAfterLock || pass() == seen) return 0u; seen = pass(); return 100u;};
        if (n == N_HAND_END) S.late = [](Scenario::Late where) {static bool done; if (!better || done || where != Scenario::kAfterLock) return 0u; done = true; return 3000u;};
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &r, uint32_t &d) {
            const unsigned f = fieldOf(op, p);
            const int i = (int)pass();
            const double at = since(gNow / 1000000), phase = at + 30 - cycle - 30 * (int)((at + 30 - cycle) / 30);
            rounds(f);
            if (!i && f == TBF_STATUS) cycle = at;
            if (i < 5 && n != N_MIX) return true;
            better = better || low[TLOW_STATE] == 3;
            const bool in = n == N_MIX ? phase >= 0.6 && phase < 2.4 : n == E_3 && "0101010111"[(i + 5) % 10] == '1';
            const bool lie = i == old[n].lie && !round.look;
            if (f == TBF_USB_ONLINE) v = in;
            if (f == TBF_STATUS) v = 2;
            if (f == TBF_CURRENT) v = n != N_MIX ? -900000 : in ? -2100000 : -200000;
            if (f == TBF_CAPACITY) v = n == N_MIX ? 400 : 2000;
            if (f == TBF_CHARGE) v = n == N_MIX ? 237200 : 1186000;
            if (f == TBF_VOLTAGE) v = n == N_MIX ? (in ? 3300000 : 3450000) : n == E_3 ? ((i - 5) % 10 || round.look ? 3300000 : 3600000) :
                                      n == E_2 || n == N_HAND_END ? (better ? 3650000 : 3300000) : at < old[n].good || lie ? 3300000 : 3650000;
            if ((n <= E_1B || n == N_NONE) && f == TBF_TEMPERATURE && at >= 165 && !lie) r = 1;
            if (n == N_MIX && f == TBF_VOLTAGE) d = 1000;
            if (n >= N_OLD && f == TBF_VOLTAGE && round.look == 3 && at < 165) d = 80500;
            return true;
        };
    }, [=] {
        onlyReads();
        if (n == E_2 || n == N_HAND_END) CHECK(better && low[TLOW_ENDED] == 6 && low[TLOW_CHECKS] == 1);
        if (n >= N_OLD_CLASS) CHECK(b[TBAT_TMO] == 1 && low[TLOW_CHECKS] == 2);   // the wrong value started the second one
        const int at = gPowerOff.empty() ? 0 : (int)since(gPowerOff[0]);
        if (at < old[n].least || at > old[n].most || getenv("THOR_LOWBAT_SAY")) printf("%s: off at %d s, %u whole passes of %u, %u checks\n", gName, at, b[TBAT_COMPLETE], b[TBAT_PASSES], low[TLOW_CHECKS]);
        CHECK(at >= old[n].least && at <= old[n].most && gPowerOff.size() <= 1);
    });
    // Review 10. From pass 5 on (150 s) unplugged and 3300 mV. a: 20 %, good for good from 237 s on; pass 15 is slow and has the one wrong value, pass 16 is slow
    // from its temperature on. b: 4 % and falling, low for good; no log, every answer in time and right, but the last answer of each pass from 16 on comes when the
    // guard is about to commit, and the client loses the processor for 100 ms after each pass. Every pass is whole in both.
    // Right is: a off while it is low or not at all, b off after 20 s for five looks, 10.2 s for the wait, 5 s between the last two, 1 s for the thread, and less than 1 s to the pass.
    for (int n = 0; n < 2; ++n) scenario(n ? "review10-b low for good, the passes end when the guard commits" : "review10-a good again for 44 s, one wrong value", [=] {
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.runFor = 700; S.noLog = n;
        if (n) S.late = [](Scenario::Late where) {static uint32_t seen; if (where != Scenario::kAfterLock || pass() == seen) return 0u; seen = pass(); return 100u;};
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
            const unsigned f = fieldOf(op, p);
            const int i = (int)pass();
            const double at = since(gNow / 1000000);
            if (i < 5) return true;
            const int32_t soc = n ? 400 - std::min(300, (int)(at - 150) / 3) : 2000;
            if (f == TBF_USB_ONLINE) v = 0;
            if (f == TBF_STATUS) v = 2;
            if (f == TBF_CURRENT) v = -900000;
            if (f == TBF_CAPACITY) v = soc;
            if (f == TBF_CHARGE) v = soc * 593;
            if (f == TBF_VOLTAGE) v = n || at < 237 || i == 15 ? 3300000 : 3650000;
            if (!n) d = i == 15 ? 1800 : i == 16 && f >= TBF_TEMPERATURE ? 1500 : 0;
            else if (f < TBF_USB_ADAPTER) d = i < 16 ? 0 : std::min(570, 58 * (i - 16));
            else {
                const double wait = 256.94 + 11 * (i - 16) - at;
                d = i == 15 ? 450 : i >= 16 && wait > 0 && wait < 1.8 ? (uint32_t)(wait * 1000) : 0;
            }
            return true;
        };
    }, [=] {
        onlyReads();
        const double at = gPowerOff.empty() ? 0 : since(gPowerOff[0]);
        const bool right = n ? at > 185 && at <= 188 : at <= 237;
        if (!right || getenv("THOR_LOWBAT_SAY")) printf("%s: off at %.1f s, %u whole passes of %u\n", gName, at, b[TBAT_COMPLETE], b[TBAT_PASSES]);
        CHECK(right && b[TBAT_COMPLETE] == b[TBAT_PASSES] && !b[TBAT_TMO]);
    });
    // Good again during the wait for the log, 10 s, and one wrong value in one of the looks after it: never off. By the voltage or by the charger, answers at once or
    // after 1.5 s. Nothing is asked during the wait, so the moment in it makes no difference: good is what look 6 is the first to ask about.
    static const char *const waits[2] = {"lowbat, good again during the wait, the wrong value in look 6", "lowbat, good again during the wait, the wrong value in look 7"};
    for (int n = 0; n < 8; ++n) scenario(waits[n & 1], [=] {
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.noLog = true;
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
            const unsigned f = fieldOf(op, p);
            const bool charger = n & 2;
            static bool is;
            rounds(f);
            if (since(gNow / 1000000) < 149) return true;
            is = is || low[TLOW_STATE] == 3;
            const bool lies = low[TLOW_CHECKS] == 1 && round.look == 6u + (n & 1);
            d = n & 4 ? 1500 : 0;
            if (f == TBF_USB_ONLINE) v = is && charger && !lies;
            if (f == TBF_CURRENT) v = is && charger ? 900000 : -900000;
            if (f == TBF_VOLTAGE) v = is && !charger && !lies ? 3650000 : 3300000;
            return true;
        };
    }, [=] {onlyReads(); CHECK(gPowerOff.empty() && low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == (n & 1 ? 6u : 7u) && !b[TBAT_TMO]);});
    // Review 12. Good again during the wait, then one disturbance: from the voltage question of look 6 on the voltage reads 3300 mV without a break for 200, 700 or
    // 1500 ms. The capacity is good, the board unplugged. Never off: look 6 is low, look 7 has to come after the disturbance.
    for (int n = 0; n < 9; ++n) {
        static const uint32_t lasts[3] = {200, 700, 1500}, answers[3] = {5, 20, 100};
        char name[120]; snprintf(name, sizeof name, "lowbat, good again during the wait, one disturbance from look 6 on, %u ms, answers after %u ms", lasts[n / 3], answers[n % 3]);
        scenario(name, [=] {
            S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.noLog = true;
            S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
                const unsigned f = fieldOf(op, p);
                static bool is;
                static uint64_t from;
                rounds(f);
                d = answers[n % 3];
                if (since(gNow / 1000000) < 149) return true;
                is = is || low[TLOW_STATE] == 3;
                if (!from && round.look == 6 && f == TBF_VOLTAGE) from = gNow;
                if (f == TBF_USB_ONLINE) v = 0;
                if (f == TBF_CURRENT) v = -900000;
                if (f == TBF_VOLTAGE) v = !is || (from && gNow - from < lasts[n / 3] * 1000000ull) ? 3300000 : 3650000;
                return true;
            };
        }, [] {onlyReads(); CHECK(gPowerOff.empty() && low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == 7 && !b[TBAT_TMO]);});
    }
    // The same with a slow answer to the first question of look 6, the capacity: the voltage of look 6 is asked for that much later, look 7 must not come nearer to it.
    for (int n = 0; n < 12; ++n) {
        static const uint32_t slow[4] = {500, 1000, 1500, 1900}, lasts[3] = {200, 700, 1500};
        char name[140]; snprintf(name, sizeof name, "lowbat, good again during the wait, the capacity of look 6 after %u ms, one disturbance of %u ms", slow[n / 3], lasts[n % 3]);
        scenario(name, [=] {
            S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.noLog = true;
            S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
                const unsigned f = fieldOf(op, p);
                static bool is;
                static uint64_t from;
                rounds(f);
                d = round.look == 6 && f == TBF_CAPACITY ? slow[n / 3] : 5;
                if (since(gNow / 1000000) < 149) return true;
                is = is || low[TLOW_STATE] == 3;
                if (!from && round.look == 6 && f == TBF_VOLTAGE) from = gNow;
                if (f == TBF_USB_ONLINE) v = 0;
                if (f == TBF_CURRENT) v = -900000;
                if (f == TBF_VOLTAGE) v = !is || (from && gNow - from < lasts[n % 3] * 1000000ull) ? 3300000 : 3650000;
                return true;
            };
        }, [] {onlyReads(); CHECK(gPowerOff.empty() && low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == 7 && !b[TBAT_TMO]);});
    }
    // The gauge refreshes the voltage every 1.96 s (measured on the device; the longest period seen 2.05 s), so a question gets a sample that is up to one period old. Good
    // again when the wait begins, then one disturbance of the real voltage: never off. Swept: the age of the sample that look 6 gets, over the whole period, and
    // the start of the disturbance, from one period before the voltage question of look 6 to that of look 7. Up to look 6 all of these are the same boot, so it is
    // forked at that question and each goes on to the next pass by itself. Where look 6 reads the good voltage the check ends there: one of these per case.
    static uint64_t *const samples = static_cast<uint64_t *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));   // the shortest ms between the samples that look 6 and look 7 got; how often
    static const struct {uint32_t capacity6, others;} sampled[4] = {{5, 5}, {100, 100}, {1900, 1900}, {1900, 5}};   // ms, the last: only the capacity of look 6 is slow
    for (int n = 0; n < 2 * 4 * 4; ++n) {
        static const uint32_t periods[2] = {1960, 2050}, lasts[4] = {200, 700, 1500, 1990};
        char name[200]; snprintf(name, sizeof name, "lowbat, good again during the wait, voltage sampled every %u ms, one disturbance of %u ms, answers after %u ms, the capacity of look 6 after %u ms",
                                 periods[n / 16], lasts[n / 4 % 4], sampled[n % 4].others, sampled[n % 4].capacity6);
        scenario(name, [=] {
            S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.noLog = true;
            S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
                const unsigned f = fieldOf(op, p);
                const int64_t period = periods[n / 16], last = lasts[n / 4 % 4];
                static bool is, one, low6;
                static int64_t ask6 = -1, age, start, sample6;   // ms
                static const auto sample = [](int64_t at, int64_t every) {return ask6 - age + (at - ask6 + age) / every * every;};   // the latest one, at ask6 or later
                static const auto disturbed = [](int64_t at, int64_t ms) {return at >= start && at < start + ms;};
                const int64_t at = (int64_t)(gNow / 1000000);
                rounds(f);
                d = round.look == 6 && f == TBF_CAPACITY ? sampled[n % 4].capacity6 : sampled[n % 4].others;
                if (since(gNow / 1000000) < 149) return true;
                if (one && !round.look) {   // the pass after the check
                    onlyReads();
                    CHECK(gPowerOff.empty() && !gHalts && low[TLOW_CHECKS] == 1 && low[TLOW_ENDED] == (low6 ? 7u : 6u) && !b[TBAT_TMO]);
                    if (!gPowerOff.empty()) ++samples[2 + n];
                    fflush(stdout); _exit(0);
                }
                is = is || low[TLOW_STATE] == 3;
                if (ask6 < 0 && round.look == 6 && f == TBF_VOLTAGE) {
                    ask6 = at;
                    const int64_t to = 6 * (int64_t)sampled[n % 4].others + 5300;   // six answers and up to 5 s later look 7 asks
                    bool good = false;
                    fflush(stdout);
                    for (int i = 0; i < 41 && !one; i += seeds >= 1000 ? 1 : 3) for (start = ask6 - period; start <= ask6 + to && !one; start += 50) {
                        age = i * period / 41;   // 47.8 or 50 ms
                        low6 = disturbed(sample(ask6, period), last);
                        if (!low6 && good) continue;
                        good = good || !low6;
                        ++samples[2 + 32 + n];
                        const pid_t child = fork();
                        if (!child) {one = true; break;}
                        int status = 0;
                        waitpid(child, &status, 0);
                        CHECK(WIFEXITED(status) && !WEXITSTATUS(status));
                    }
                    if (!one) _exit(0);
                    sample6 = sample(at, period);
                }
                if (f == TBF_VOLTAGE && round.look == 7) {const uint64_t ms = (uint64_t)(sample(at, period) - sample6); samples[0] = samples[1]++ ? std::min(samples[0], ms) : ms;}
                if (f == TBF_USB_ONLINE) v = 0;
                if (f == TBF_CURRENT) v = -900000;
                if (f == TBF_VOLTAGE) v = !is || (one && disturbed(sample(at, period), last)) ? 3300000 : 3650000;
                return true;
            };
        }, [] {CHECK(!"look 6 was not reached");});
        if (samples[2 + n]) printf("%s: off in %llu of %llu\n", name, (unsigned long long)samples[2 + n], (unsigned long long)samples[2 + 32 + n]);
        CHECK(samples[2 + 32 + n] > 10);
    }
    printf("lowbat, voltage sampled: at least %llu ms between the samples of look 6 and look 7 (%llu checks)\n", (unsigned long long)samples[0], (unsigned long long)samples[1]);
    CHECK(samples[1] && samples[0] >= 2 * 1960);   // more than two periods between the questions: at least two between the samples
    // The longest time with every pass coming: low for good from some moment of a pass or of the rest after it, no log to wait for, answers after 0 to 1.9 s. The wrong
    // value (none, or a good voltage) is in one pass or look, each of the first 9 after that moment (the pass, the looks 1 to 7 and one more), and in no other one for ten passes.
    static unsigned *const longest = static_cast<unsigned *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    for (int n = 0; n < 4 * 10 * 36; ++n) if (seeds >= 1000 || n / 40 % 6 == 0) scenario("lowbat, the longest time", [=] {
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.batteryClass = n / 4 % 2 ? 2 : 0; S.runFor = 900; S.noLog = true;
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
            const unsigned f = fieldOf(op, p);
            static unsigned from, lied;
            const bool is = since(gNow / 1000000) >= 200 + n / 40;
            rounds(f);
            if (is && !from) from = round.n;
            d = 1900 * (n % 4) / 3;
            if (f == TBF_USB_ONLINE) v = 0;
            if (f == TBF_CURRENT) v = -900000;
            if (f == TBF_VOLTAGE) {
                const bool lie = from && n / 4 % 10 && (round.n == from + n / 4 % 10 - 1 || (lied && pass() >= lied + 10));
                if (lie) lied = pass();
                v = is != lie ? 3300000 : 3700000;
            }
            return true;
        };
    }, [=] {
        CHECK(!b[TBAT_TMO] && gPowerOff.size() == 1);
        const double took = gPowerOff.empty() ? 999 : since(gPowerOff[0]) - (200 + n / 40);
        // By the rule, with d for an answer (and 20 ms, two rounds of the simulator, to bring it): from the voltage of a pass just before it was low to the next pass, that pass, four times from look to look, the fifth, the
        // wait, look 6, 5 s, look 7, the thread. A wrong value costs most in look 7: 10 s, and the pass and the check once more.
        const double d = 1900 * (n % 4) / 3 / 1000.0 + 0.02, once = 18 * d + 4 * std::max(5.0, 6 * d) + 6 * d + 10.2 + 6 * d + 5 + 6 * d;
        const double limit = std::max(30.0, 18 * d) - 4 * d + once + (n / 4 % 10 ? 10 + once : 0) + 1;
        if (took > limit) printf("%s: %.1f s, by the rule %.1f s, answers after %.3f s, wrong value %d\n", gName, took, limit, d, n / 4 % 10);
        CHECK(took > 0 && took <= limit && limit < 360);
        unsigned &most = longest[n % 4 + (n / 4 % 10 ? 4 : 0)];
        most = std::max(most, (unsigned)(took * 1000));
    });
    for (unsigned i = 0; i < 4; ++i) printf("lowbat, the longest time with every pass coming, each answer after %u ms: %.1f s, with one wrong value in ten passes %.1f s\n", 1900 * i / 3, longest[i] / 1e3, longest[4 + i] / 1e3);
    // Good again at any moment of the check, by the voltage or by the charger, with one wrong value in each of the looks in turn, or with the client late by 3 s at
    // each of its locks, waits and sleeps in turn. Judged by the first questions of the looks as the DSP got them: it has to have got good after the last look
    // began, or, when that one has the wrong value, after look 6 began. Never before that: not during the wait.
    enum {G_ACTS, G_CLEAN, G_LATE, G_LIE, G_LAST_ACTS, G_LAST, G_HOOKS};
    static unsigned *const good = static_cast<unsigned *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    const int kLies = 9, kWhens = 110, kSweep = 2 * 2 * kWhens * kLies, kHooks = 600;   // lie 0: none; 1 the pass, 2 to 8 the looks 1 to 7
    const int step = seeds >= 1000 ? 1 : 7;
    for (int n = 0; n < kSweep + 2 * 9 * kHooks; n += step) scenario("lowbat, good again in the check", [=] {
        const bool sweep = n < kSweep;
        const int m = sweep ? n : n - kSweep;
        const bool charger = m & 1, slow = sweep && (m & 2);
        const int lie = sweep ? m / 4 % kLies : 0;
        const double when = sweep ? 150 + m / 4 / kLies * (slow ? 1.0 : 0.4) : 151 + 4.3 * (m / 2 % 9);
        const int hook = sweep ? -1 : m / 18;
        S.args = "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.noLog = true; S.runFor = 420;
        if (hook >= 0) S.late = [=](Scenario::Late) {static int n = 0; if (low[TLOW_STATE] != 2 && low[TLOW_STATE] != 3) return 0u; good[G_HOOKS] = std::max(good[G_HOOKS], (unsigned)n + 1); return n++ == hook ? 3000u : 0u;};
        S.pmic = [=](uint32_t op, uint32_t p, int32_t &v, uint32_t &, uint32_t &d) {
            const unsigned f = fieldOf(op, p);
            const double at = since(gNow / 1000000);
            static unsigned from;
            rounds(f);
            if (at < 149) return true;
            if (!from) {from = round.n; gTruth.past[0].ext = (int32_t)from;}
            const bool is = at >= when, lies = lie && round.n == from + (unsigned)lie - 1;
            d = slow ? 1500 : 0;
            if (f == TBF_USB_ONLINE) v = is && charger && !lies;
            if (f == TBF_CURRENT) v = is && charger ? 900000 : -900000;
            if (f == TBF_VOLTAGE) v = is && !charger && !lies ? 3650000 : 3300000;
            return true;
        };
        gTruth.past.push_back({(uint64_t)(when * 1000), 0, lie});   // for the judge below
    }, [=] {
        onlyReads();
        CHECK(gPowerOff.size() <= 1);
        if (gPowerOff.empty()) return;
        const double ago = since(gPowerOff[0]) - (double)gTruth.past.at(0).ms / 1000;
        const int lie = gTruth.past[0].soc;
        const bool late = (bool)S.late, last = lie && actRound == gTruth.past[0].ext + (unsigned)lie - 1;   // the wrong value is in the last look
        const uint64_t was = gReleased / 1000000 + gTruth.past[0].ms;
        if (ago > 0) {
            ++good[last ? G_LAST_ACTS : G_ACTS];
            unsigned &most = good[last ? G_LAST : late ? G_LATE : lie ? G_LIE : G_CLEAN]; most = std::max(most, (unsigned)(ago * 1000));
        }
        const bool right = was + 1 >= (last ? actAfterWaitMs : actRoundMs);   // 1: gReleased and the moment are cut to ms
        if (!right) printf("%s: off %.1f s after it was good, %.1f s before look 6 and %.1f s before the last one began, wrong value %d, client %s\n", gName, ago, ((double)actAfterWaitMs - (double)was) / 1e3, ((double)actRoundMs - (double)was) / 1e3, lie, late ? "late" : "in time");
        CHECK(right);
    });
    printf("lowbat, good again in the check: %u power-offs in the last look, at most %.1f s after, %.1f s with a wrong value before it, %.1f s with a client 3 s late (%u places); wrong value in the last look: %u, at most %.1f s after\n",
           good[G_ACTS], good[G_CLEAN] / 1e3, good[G_LIE] / 1e3, good[G_LATE] / 1e3, good[G_HOOKS], good[G_LAST_ACTS], good[G_LAST] / 1e3);
    if (step == 1) CHECK(good[G_HOOKS] > 100 && good[G_HOOKS] < (unsigned)kHooks);   // each place had its turn
    // Random: the truth of thor_lowbat_faults.h through the real client, judged by that truth at the moment of the act, not by the rule. Wrong: the battery was never low;
    // or it was good already when the last look began, or, with a wrong value in that look, when look 6 began, the first after the wait; or any power-off with
    // thor-lowbat=0 or 1.
    {
        LowTruth x; for (uint64_t i = 1; i <= 500; ++i) x.past.push_back({i * 1000, i < 100 ? 2000 : 400, i < 100 ? 3700 : 3380, 0, -900});
        LowJudge j; CHECK(j.missing(x, 0, 300000) == 400000 && !j.missing(x, 399000, 300000) && j.missing(x, 401000, 300000)); j.broken(150000, 250000); CHECK(!j.missing(x, 0, 300000) && !j.calm(250000, 260000) && j.calm(251000, 260000));
        CHECK(!x.at(99000).ever && !x.at(99000).low && x.at(300000).low && x.at(300000).from == 100000);
        x.past.push_back({501000, 2000, 3700, 0, -100}); x.past.push_back({502000, 2000, 3700, 0, -100}); CHECK(!x.at(502000).low && x.at(502000).ever && x.at(502000).ago == 1000);
        CHECK(LowTruth::low({0, 500, 3600, 0, -1}) && !LowTruth::low({0, 501, 3401, 0, -1}) && !LowTruth::low({0, 0, 3300, 1, 0}) && LowTruth::low({0, 9000, 3400, 1, -1}) && !LowTruth::low({0, 0, 3401, 1, -1}));
    }
    static LowTruth real;
    static LowJudge judge;
    static std::vector<unsigned> lies;      // the passes and looks with a wrong value, by number
    static uint32_t liePass, slowest, lateBy;
    // A client that is late by up to 3 s misses answers that the model gave in time; after a time-out it is quiet for up to 95 s. Such a pass does not come in time, so
    // it is a break, from that question to the next pass. Only when the client was late enough to explain it: 1 s before a question is sent and it is dropped,
    // or 2 s with the answer. Every run that needs these breaks is printed.
    static LowJudge strict;
    static uint32_t lateNow, lateWas, tookWas, missed;
    // The rests, between two passes and between two looks, explain no time-out: what the client was late there does not count. A timed wait is one of these when the
    // latest question has already got its answer or its time-out; the lateness before that end stays.
    static uint32_t lateEnd, sent, ends, endsBefore;
    static bool idle;
    static const auto lateAt = [](Scenario::Late where, uint32_t ms) {
        const uint32_t now = b[TBAT_ANS] + b[TBAT_TMO];
        if (b[TBAT_REQ] != sent) {sent = b[TBAT_REQ]; endsBefore = ends; idle = false;}
        ends = now;
        if (now != endsBefore && !idle) {idle = true; lateEnd = lateNow;}
        if (where == Scenario::kSleep) return;                       // the wait for the log
        if (idle && where == Scenario::kTimer) lateNow = lateEnd;
        else lateNow += ms;
    };
    static uint64_t askedAt;
    static const auto lateBreak = [](uint64_t ms) {
        if (b[TBAT_TMO] != missed && (lateNow >= 1000 || lateWas + tookWas >= 2000)) judge.broken(askedAt, ms);
        missed = b[TBAT_TMO];
    };
    enum {R_OFF, R_BETTER, R_JUDGED, R_FAILED, R_CHECKS, R_HOLE, R_HOLE_MAX, R_EMPTY, R_BETTER_MAX, R_LATE, R_LONGEST, R_LONGEST_CALM, R_LONGEST_SLOW, R_NEVER, R_LIES, R_OVER, R_MISSED, R_COUNT};
    static unsigned *const lows = static_cast<unsigned *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    static const auto most = [](unsigned at, uint64_t ms) {lows[at] = std::max(lows[at], (unsigned)ms);};
    const uint32_t lowSeeds = getenv("THOR_LOWBAT_RUNS") ? (uint32_t)atoi(getenv("THOR_LOWBAT_RUNS")) : seeds;
    for (uint32_t seed = 1; seed <= lowSeeds; ++seed) {
        char name[40]; snprintf(name, sizeof name, "lowbat faults, seed %u", seed);
        scenario(name, [=] {
            S.args = seed % 11 == 4 ? "thor-adsp=2 thor-batt=2 thor-lowbat=1" : seed % 11 == 9 ? "thor-adsp=2 thor-batt=2 thor-lowbat=0" : "thor-adsp=2 thor-batt=2 thor-lowbat=2"; S.batteryClass = seed % 4 == 3 ? 0 : 2;
            lateBy = seed % 3 ? 0 : seed % 9 ? 300 : 3000;                   // the client loses the processor, at any lock, wait or sleep
            if (lateBy) S.late = [](Scenario::Late where) {static uint64_t x = 88172645463325252ull + real.state; x ^= x << 13; x ^= x >> 7; x ^= x << 17; if ((x >> 20) % (lateBy > 300 ? 200 : 30)) {lateAt(where, 0); return 0u;} ++lows[R_LATE]; const uint32_t ms = (uint32_t)((x >> 32) % lateBy) + 1u; lateAt(where, ms); return ms;};
            S.runFor = 1810; f.begin(seed); f.steps = 0x7fffffff; real.begin(seed); wrong = false;
            const bool liar = seed % 5 == 1 || seed % 5 == 2;                // wrong values that turn the verdict, as often as the model has them
            if (seed % 5 <= 1) f.quiet = ~0u;                                // no faults but the first defaults
            if (seed % 5 == 2) f.wilds = 0;                                  // the aimed ones among passes that fail
            liePass = liar ? 2 + seed % 11 : ~0u;
            S.noLog = seed % 6 == 4;
            slowest = seed % 7 == 3 ? 1700 : 0;                              // answers that are slow, but in time
            if (seed % 8 == 5 && !liar) {S.downAt = 300 + seed * 37 % 700; S.upAt = seed % 16 == 5 ? S.downAt + 10 + seed % 300 : 0;}
            S.pmic = [](uint32_t op, uint32_t p, int32_t &v, uint32_t &r, uint32_t &d) {
                static uint32_t lieField;
                const uint64_t ms = gNow / 1000000;
                const unsigned field = fieldOf(op, p);
                rounds(field);
                const LowTruth::At x = real.to(ms);
                lateBreak(ms); lateWas = lateNow; lateNow = lateEnd = 0; askedAt = ms;
                f.value[TBF_USB_ONLINE] = x.usb; f.value[TBF_CAPACITY] = x.soc; f.value[TBF_VOLTAGE] = x.mv * 1000;
                const uint64_t faults = f.faultMs;
                const uint32_t wild = f.wildPass;
                f.faultMs = 0;
                const BattFaults::Reply y = f.ask(field, pass(), ms);
                if (f.wildPass != wild) lies.push_back(round.n);
                else if (f.faultMs) {const uint64_t to = ms + (y.kind == BattFaults::kLate || y.kind == BattFaults::kTimeout ? 100000 : 35000); judge.broken(ms, to); strict.broken(ms, to);}   // to the next pass at the latest
                if (!f.faultMs) f.faultMs = faults;
                if (f.restart) restartChannel();
                v = field == TBF_CURRENT && y.value == (x.usb ? 489000 : -912000) ? x.ma * 1000 : y.value;
                r = y.kind == BattFaults::kError; d = y.ms;
                if (slowest && y.kind == BattFaults::kValue) d += f.roll(slowest);
                tookWas = d;
                static uint32_t lieRound;
                if (round.first && liePass != ~0u && pass() >= liePass && !f.roll(LowTruth::low(x) ? 2 : 4)) {   // this pass or look has one
                    lieField = x.usb && x.ma >= 0 && x.mv <= 3400 && f.roll(2) ? (f.roll(2) ? TBF_CURRENT : TBF_USB_ONLINE) : !x.usb && LowTruth::low(x) && f.roll(2) ? TBF_USB_ONLINE : TBF_VOLTAGE;
                    liePass = pass() + 10;
                    lies.push_back(lieRound = round.n); ++lows[R_LIES];
                }
                if (lieRound && lieRound == round.n && field == lieField)
                    v = field == TBF_VOLTAGE ? (LowTruth::low(x) ? 3700000 : 3300000) : field == TBF_CURRENT ? -v - 1 : !v;
                return y.kind != BattFaults::kTimeout;
            };
        }, [=] {
            const uint64_t end = gNow / 1000000, start = gReleased / 1000000;
            real.to(end);
            lateBreak(end);
            for (LowJudge *j : {&judge, &strict}) {
                j->broken(0, start + 65000);   // the first pass that counts is the one at 30 s
                if (S.downAt) j->broken(start + S.downAt * 1000ull, S.upAt ? start + S.upAt * 1000ull + 35000 : ~0ull);
            }
            const uint64_t off = gPowerOff.empty() ? 0 : gPowerOff[0];
            const bool acts = strstr(S.args, "thor-lowbat=2");
            if (!acts && (off || gHalts)) fault("off with thor-lowbat=0 or 1", off);
            if (off) {
                const LowTruth::Then then = real.at(off);
                ++lows[R_OFF];
                if (!then.ever) fault("off with a battery that was never low", off);
                else if (!then.low) {
                    // At the act the simulator's latest question is of the last look: the run goes on for the fallback only, so its number is taken there.
                    const bool lied = std::count(lies.begin(), lies.end(), actRound);
                    ++lows[lied ? R_HOLE : R_BETTER]; most(lied ? R_HOLE_MAX : R_BETTER_MAX, then.ago);
                    if (off - then.ago < (lied ? actAfterWaitMs : actRoundMs)) fault("off with a battery that was good already when the last look began (with a wrong value in it: look 6)", off);
                } else {
                    const uint64_t took = off - then.from;
                    lows[R_OVER] += took > 300000;
                    most(R_LONGEST, took);
                    if (judge.calm(then.from, off)) most(slowest ? R_LONGEST_SLOW : R_LONGEST_CALM, took);
                }
            } else if (acts) {
                const LowTruth::Then then = real.at(end);
                lows[R_NEVER] += then.low && end - then.from > 600000;   // no power-off in 10 minutes or more
            }
            if (!real.past.empty()) lows[R_EMPTY] += !real.past.back().soc;
            if (gPowerOff.size() > 1) fault("off twice", gPowerOff[1]);
            if (const uint64_t ms = acts ? judge.missing(real, off, 360000) : 0) fault("low for 6 minutes with every pass and not off", ms);
            if (const uint64_t ms = acts ? strict.missing(real, off, 360000) : 0) {
                ++lows[R_MISSED];
                printf("%s: low for 6 minutes at %.0f s, off at %.0f s (0: not), but passes were missed: %u time-outs, client up to %u ms late, answers up to %u ms, %u whole passes of %u\n", gName, since(ms), off ? since(off) : 0.0, b[TBAT_TMO], lateBy, slowest, b[TBAT_COMPLETE], b[TBAT_PASSES]);
            }
            if (!S.downAt && gNow / 1000000000 - b[TBAT_AT] > 330) fault("the client stands still", end);
            lows[R_JUDGED] += judge.looked; lows[R_FAILED] += wrong; lows[R_CHECKS] += low[TLOW_CHECKS];
            onlyReads(b[TBAT_PUB_ON]);
            CHECK(!wrong && gHalts <= 1);
        });
    }
    printf("lowbat faults: %u runs (%u reached 0 %%), %u power-offs, 6 minutes judged in %u, checks %u, aimed wrong values %u, client late %u times, %u runs over 6 minutes with passes missed by a late client, %u runs failed\n",
           lowSeeds, lows[R_EMPTY], lows[R_OFF], lows[R_JUDGED], lows[R_CHECKS], lows[R_LIES], lows[R_LATE], lows[R_MISSED], lows[R_FAILED]);
    printf("lowbat faults: from truly low to the act at most %.1f s with every pass coming, %.1f s with slow answers too, %.1f s with all faults (%u over 300 s); low for 10 minutes at the end and still on: %u runs\n",
           lows[R_LONGEST_CALM] / 1e3, lows[R_LONGEST_SLOW] / 1e3, lows[R_LONGEST] / 1e3, lows[R_OVER], lows[R_NEVER]);
    printf("lowbat faults: good again at the act: %u power-offs, at most %.1f s before; with a wrong value in the last look %u, at most %.1f s before\n", lows[R_BETTER], lows[R_BETTER_MAX] / 1e3, lows[R_HOLE], lows[R_HOLE_MAX] / 1e3);
    CHECK(lows[R_OFF] > lowSeeds / 5 && lows[R_JUDGED] > lowSeeds / 8 && lows[R_EMPTY] > lowSeeds / 20);
    printf("lowbat, from the voltage question of look 6 to that of look 7: at least %llu ms (%llu times)\n", (unsigned long long)between[0], (unsigned long long)between[1]);
    CHECK(between[1] && between[0] >= 5000);   // whatever the answers and the client do

    // the pieces by hand
    scenario("pieces", [] {S.args = "";}, [] {
        Window w = {}; w.va = gPages[P_IPCC].at;
        wr(w, 0xc, 5); CHECK(!r32(P_IPCC, 0xc));   // no store before every check passed
        CHECK(!scmOk(scm(5, 1, 36, 0, 0)) && gCalls.empty() && t[TA_SCMS] == 1);
        gThorRun = true;
        unsigned passed = 0;
        for (uint32_t c = 0; c < 256; ++c) for (uint32_t pas = 0; pas < 64; ++pas) passed += scmOk(scm(c, 1, pas, 0, 0));
        CHECK(passed == 2);   // auth_and_reset of 1 and 36
        gCalls.clear();
        CHECK(!scmOk(scm(2, 3, 1, 0x9ea00000, 0x4680000)) && !scmOk(scm(2, 3, 1, 0x9ea00000, 0x4081000)) && !scmOk(scm(2, 3, 36, 0x9e980000, 0x81000)) &&
              !scmOk(scm(2, 3, 36, 0x9ea00000, 0x3000)) && !scmOk(scm(1, 2 | 2u << 6, 1, 0, 0)) && gCalls.empty());
        shutdownDsp(true, true); CHECK(t[TA_SHUT] == 1 && gCalls.empty());
        t[TA_SHUT] = 0;
        // the send entry itself, for every owner, type, opcode and property
        static const ShengAdspClient client = {};
        gClientLock = IOLockAlloc();
        ShengAdspChannel *pmic = sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, &client, nullptr), *audio = sheng_adsp_channel("adsp_apps", 512, 4, 0, &client, nullptr);
        unsigned queued = 0;
        for (uint32_t owner : {32778u, 32779u, 32780u}) for (uint32_t type : {0u, 1u, 2u}) for (uint32_t op = 0; op < 256; ++op) for (uint32_t p = 0; p < 64; ++p) {
            uint8_t m[24] = {};
            put32(m, owner); put32(m + 4, type); put32(m + 8, op); put32(m + 16, p);
            const bool want = owner == 32778 && type == 1 && ((op == 0x30 && p < 18 && strchr("ACDEHJKMOPQR", (int)('A' + p))) || (op == 0x32 && p < 8 && strchr("ABDFGH", (int)('A' + p))));
            const int rc = sheng_adsp_send(pmic, m, 24);
            CHECK(rc == (want ? 0 : -3) && pmic->count == (want ? 1u : 0u));
            if (want) {CHECK(sheng_adsp_send(pmic, m, 24) == -1 && pmic->count == 1); ++queued;}   // one at a time
            CHECK(sheng_adsp_send(audio, m, 24) == -3);
            pmic->count = 0;
        }
        CHECK(queued == 18);
        uint8_t m[24] = {}; put32(m, 32778); put32(m + 4, 1); put32(m + 8, 0x30);
        gThorHold = true; CHECK(sheng_adsp_send(pmic, m, 24) == -1 && !pmic->count);
    });
}
int main() {
    gShared = static_cast<Shared *>(mmap(nullptr, sizeof(Shared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    run();
    printf("%s: %u checks, %u failures\n", gShared->failures ? "FAIL" : "PASS", gShared->checks, gShared->failures);
    return gShared->failures ? 1 : 0;
}
