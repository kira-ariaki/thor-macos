// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of the T62 kernel glue: this file includes the real AdspProbe.cpp and links the real ThorAdsp.cpp and BatteryProbe.cpp over
// tests/thor-adsp-host (simulated boot arguments, time, threads, device memory that can only be read). Linux only (weak references); run by
// package/tests/thor_adsp_host.sh.
#include "tests/thor-adsp-host/kernel.h"
#include <stdarg.h>
#include <stdlib.h>
#include <initializer_list>
#include <sys/mman.h>
#ifndef __aarch64__
#define volatile(...) volatile("")   // the barriers' asm text is arm64
#endif
// Warnings of the S9U audio headers and of the emptied asm, not of T62 code.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wuninitialized"
#include "AdspProbe.cpp"
#pragma GCC diagnostic pop
#undef volatile
#include "ThorInputBoard.h"
#include "ThorKeys.h"
static unsigned failures, checks;
#define CHECK(x) do {++checks; if (!(x)) {if (++failures < 20) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x);}} while (0)

// ---- simulated kernel ----
struct Page {uint64_t phys, bytes; uint8_t *at;};
static Page gPages[] = {{0x81d00000, 0x200000, nullptr}, {0xc300000, 0x1000, nullptr}, {0x17a20000, 0x1000, nullptr}};
static const char *gArgs;
static uint64_t gNow;
static unsigned gMaps, gBadMaps, gThreads, gReleased, gLocks, gBatteryStarts, gLogs;
static char gLog[256];
static bool gThreadFails, gMapFails, gLockHeld;
static thread_continue_t gThread;
static void *gThreadArg;
task_t kernel_task;
struct sysctl_oid_list sysctl__kern_children;
extern "C" {
unsigned long gPhysBase = 0x8c0004000, gPhysSize = 0x272000000;
bool arm_vm_outside_range(unsigned i, uint64_t *b, uint64_t *e) {
    static const uint64_t runs[][2] = {{0x9b300000, 0x9bb00000}, {0xa2a80000, 0xa7000000}};
    if (i >= 2) return false;
    *b = runs[i][0]; *e = runs[i][1];
    return true;
}
volatile uint32_t native_thor_input_keys[THOR_IN_KEYS_WORDS], native_thor_keys[THOR_KEYS_WORDS];
extern volatile uint32_t native_thor_adsp[TA_WORDS];
volatile int32_t native_battery_classes;
void sheng_battery_probe(void);
void sheng_battery_probe_early(void);
void sheng_battery_start(void) {++gBatteryStarts;}
void static_init(void) __asm__("__GLOBAL__sub_I_ShengBattery.cpp");
void static_init(void) {}
// The S9U audio threads refer to these; no test starts them.
volatile int32_t native_audio_service[8];
volatile uint64_t native_audio_clock[4];
bool sheng_audio_publish(void) {return false;}
int IOLog(const char *f, ...) {va_list a; va_start(a, f); if (!strncmp(f, "[thor adsp]", 11)) {vsnprintf(gLog, sizeof gLog, f, a); ++gLogs;} va_end(a); return 0;}   // BatteryProbe.cpp has its own lines
void IOSleep(unsigned ms) {gNow += ms * 1000000ull;}
void IODelay(unsigned us) {gNow += us * 1000ull;}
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
IOLock *IOLockAlloc(void) {++gLocks; return reinterpret_cast<IOLock *>(&gLocks);}
void IOLockLock(IOLock *) {CHECK(!gLockHeld); gLockHeld = true;}
void IOLockUnlock(IOLock *) {CHECK(gLockHeld); gLockHeld = false;}
kern_return_t kernel_thread_start(thread_continue_t f, void *a, thread_t *) {if (gThreadFails) return 5; ++gThreads; gThread = f; gThreadArg = a; return 0;}
void thread_deallocate(thread_t) {}
kern_return_t thread_terminate(thread_t) {return 0;}
void thread_set_thread_name(thread_t, const char *) {}
thread_t current_thread(void) {return nullptr;}
void thread_wakeup(event_t) {}
wait_result_t assert_wait_timeout(event_t, int, uint32_t, uint32_t) {return 0;}
kern_return_t clear_wait(thread_t, wait_result_t) {return 0;}
wait_result_t thread_block(thread_continue_t) {return 0;}
size_t host_strlcpy(char *d, const char *s, size_t n) {const size_t l = strlen(s); if (n) {const size_t c = l < n - 1 ? l : n - 1; memcpy(d, s, c); d[c] = 0;} return l;}
void sysctl_register_oid(struct sysctl_oid *) {}
int host_sysctl_out(struct sysctl_req *, const void *, size_t) {return 0;}
kmod_info_t g_kernel_kmod_info;
// pexpert/gen/bootargs.c: numbers are cut to the buffer, texts copied; the last occurrence wins.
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
}
void *OSMetaClass::preModLoad(const char *) {return &gLocks;}
IOReturn OSMetaClass::postModLoad(void *) {return 0;}
IOService *IOService::getServiceRoot() {return nullptr;}
IOReturn IOService::waitQuiet(uint64_t) {return 0;}
IOVirtualAddress IOMemoryMap::getVirtualAddress() {return reinterpret_cast<IOVirtualAddress>(va);}
void IOMemoryMap::release() {++gReleased; delete this;}
IODeviceMemory *IODeviceMemory::withRange(IOPhysicalAddress p, IOPhysicalLength n) {IODeviceMemory *m = new IODeviceMemory; m->phys = p; m->bytes = n; return m;}
IOMemoryMap *IOMemoryDescriptor::map(IOOptionBits o) {
    ++gMaps;
    if (gMapFails && gMaps == 2) return nullptr;
    for (Page &p : gPages) if (p.phys == phys && bytes <= p.bytes && o == (kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly)) {
        IOMemoryMap *m = new IOMemoryMap; m->va = p.at; m->bytes = bytes; return m;
    }
    ++gBadMaps;
    return nullptr;
}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithOptions(task_t, IOOptionBits, uint64_t, uint64_t) {return nullptr;}
void *IOBufferMemoryDescriptor::getBytesNoCopy() {return nullptr;}
IOReturn IOMemoryDescriptor::prepare(IOOptionBits) {return 0;}
uint64_t IOMemoryDescriptor::getPhysicalSegment(IOByteCount, IOByteCount *, IOOptionBits) {return phys;}
void IOMemoryDescriptor::release() {delete this;}
void IOMemoryDescriptor::retain() {}

static void w32(unsigned page, uint32_t at, uint32_t v) {memcpy(gPages[page].at + at, &v, 4);}
static void memory() {
    for (Page &p : gPages) p.at = static_cast<uint8_t *>(mmap(nullptr, p.bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    const uint32_t toc = 0x1ff000, part = 0x10000;
    w32(0, toc, 0x434f5424); w32(0, toc + 4, 1); w32(0, toc + 8, 1);
    w32(0, toc + 32, part); w32(0, toc + 36, 0x4000); w32(0, toc + 44, 0x20000);
    w32(0, part, 0x54525024); w32(0, part + 4, 0x20000); w32(0, part + 8, 0x4000); w32(0, part + 12, 32); w32(0, part + 16, 0x4000);
    w32(1, 0, 0x4d41494c); w32(1, 0xc, 0xffff); w32(1, 0x24, 0xffff);
    w32(2, 0, 0x30010);
    for (Page &p : gPages) CHECK(!mprotect(p.at, p.bytes, PROT_READ));   // a store ends the test
}
// One boot: fresh state, the two battery entries and the DSP entry in LegacyDisplayProbe.cpp's order, then the thread if one started.
static void boot(const char *args) {
    gArgs = args; gNow = 30000000000ull;
    gMaps = gBadMaps = gThreads = gReleased = gLocks = gBatteryStarts = gLogs = 0; gThread = nullptr; gLog[0] = 0; gClientLock = nullptr;
    for (unsigned i = 0; i < TA_WORDS; ++i) native_thor_adsp[i] = 0;
    for (unsigned i = 0; i < 16; ++i) native_adsp_stats[i] = 0;
    for (unsigned i = 0; i < 32; ++i) native_s9u_adsp[i] = 0;
    native_s9u_aud[0] = 0; native_battery_classes = 2;
    sheng_battery_probe_early();
    sheng_adsp_probe();
    sheng_battery_probe();
}
static void nothingStarted() {
    CHECK(!gThreads && !gMaps && !gLocks && !gBatteryStarts && !native_adsp_stats[0] && !native_s9u_adsp[0] && !gS9u);
}
static void test_boot() {
    volatile uint32_t *t = native_thor_adsp;
    boot(""); nothingStarted(); CHECK(!t[TA_STATE] && !t[TA_ARGS] && !gLogs);
    boot("thor-adsp=0 adsp=0 s9adsp=0 battery=0"); nothingStarted(); CHECK(!t[TA_STATE] && !t[TA_ARGS] && !gLogs);
    for (const char *args : {"thor-adsp=1", "thor-adsp=1 adsp=2 s9adsp=720 battery=1 s9aud=720 s9aus=700 fg=1", "thor-adsp=1 thor-adsp-at=200 thor-adsp-at=x"}) {
        native_thor_input_keys[TIK_STATE] = 1; native_thor_input_keys[TIK_POLLS] = 5; native_thor_input_keys[TIK_LID_LEVEL] = 0;
        boot(args);
        CHECK(gThreads == 1 && !gMaps && !gLocks && !gBatteryStarts && t[TA_STATE] == 1 && t[TA_SLAVE] == THOR_ADSP_NO_ENTRY && !gLogs);
        gThread(gThreadArg, 0);
        CHECK(t[TA_STATE] == 2 && t[TA_UP] == 120 && !t[TA_MEM] && t[TA_RUNS] == 2 && t[TA_SLAVE] == 0xffffffff && t[TA_ITEMS] == 0x100);
        CHECK(t[TA_QMP] == 0x1300 && t[TA_RSC] == 0x30010 && !t[TA_LID] && t[TA_LID_SRC] == 'i' && t[TA_LEVEL] == 1);
        CHECK(gMaps == 3 && !gBadMaps && gReleased == 3 && gThreads == 1 && !gS9u && !native_adsp_stats[0]);
        sheng_adsp_probe(); CHECK(gThreads == 1 && t[TA_STATE] == 2);   // once
    }
    boot("thor-adsp=1 thor-adsp-at=300"); native_thor_input_keys[TIK_STATE] = 0; native_thor_keys[TK_LID_T] = 30000; native_thor_keys[TK_T17_IO] = 1;
    gThread(gThreadArg, 0); CHECK(t[TA_UP] == 300 && t[TA_LID] == 1 && t[TA_LID_SRC] == 'k');
    gMapFails = true; boot("thor-adsp=1"); gThread(gThreadArg, 0); gMapFails = false;
    CHECK((int)t[TA_STATE] == -1 && t[TA_SLAVE] == THOR_ADSP_NO_ENTRY && gReleased == 1);
    gThreadFails = true; boot("thor-adsp=1"); gThreadFails = false; CHECK((int)t[TA_STATE] == -7 && !gMaps);
    for (const char *args : {"thor-adsp=2", "thor-adsp=2 adsp=2 s9adsp=720 battery=1", "thor-adsp=3", "thor-adsp=-1", "thor-adsp=4294967297", "thor-adsp=on", "thor-adsp=1x", "thor-adsp=2 fg=1"}) {
        boot(args); nothingStarted();
        CHECK((int)t[TA_STATE] == -20 && t[TA_ARGS] == (strstr(args, "battery=1") ? 9u : 1u) && gLogs == 1 && strstr(gLog, "not approved"));
    }
    for (const char *args : {"adsp=1", "adsp=2", "adsp=2 battery=1", "adsp=2 s9adsp=720", "s9adsp=720", "adsp=0 s9adsp=720", "s9adsp=1 battery=1"}) {
        boot(args); nothingStarted();
        CHECK(!t[TA_STATE] && (t[TA_ARGS] & 7) == (strncmp(args, "adsp=0", 6) && args[0] == 'a' ? 2u : 4u) && gLogs == 1 && strstr(gLog, "not started on Thor"));
    }
    boot("battery=1"); nothingStarted(); CHECK(t[TA_ARGS] == THOR_ADSP_R_BATTERY);
    boot("adsp=2 battery=1"); CHECK(t[TA_ARGS] == (THOR_ADSP_R_ADSP | THOR_ADSP_R_BATTERY));
}
static void test_locked() {
    boot("");
    CHECK(kAdspBase == 0x9ea00000 && kAdspSize == 0x4080000 && gAdspBytes == 0x4080000 && kDtbBase == 0x9e980000 && kDtbSize == 0x80000);
    for (uint32_t c = 0; c < 16; ++c) {const ScmResult r = scm(c, 1, 1, 0, 0); CHECK(!scmOk(r));}
    CHECK(native_thor_adsp[TA_SCMS] == 16);
    shutdownDsp(true, true); CHECK(!start()); CHECK(!startGlink());
    adspThread(nullptr, 0); gS9u = true; adspThread(nullptr, 0); gS9u = false;
    CHECK(native_thor_adsp[TA_SCMS] == 20 && !gMaps && !native_adsp_stats[0] && !native_s9u_adsp[0] && gAdspBytes == 0x4080000);
    Window w = {}; w.va = gPages[1].at; wr(w, 0, 1);   // read-only memory: a store ends the test
    CHECK(!sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, nullptr, nullptr));
    CHECK(sheng_adsp_send(nullptr, "x", 1) == -2);
}
static void put(uint8_t *m, unsigned word, uint32_t v) {memcpy(m + 4 * word, &v, 4);}
static void test_send() {
    boot("");
    static const ShengAdspClient client = {};
    CHECK(!sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, &client, nullptr));   // no lock on Thor: no client can register
    gClientLock = IOLockAlloc();
    ShengAdspChannel *pmic = sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, &client, nullptr), *router = sheng_adsp_channel("IPCRTR", 1024, 4, 0, &client, nullptr);
    CHECK(pmic && router);
    uint8_t m[SHENG_ADSP_MAX_MESSAGE + 1] = {};
    put(m, 0, 32778); put(m, 1, 1);
    unsigned passed = 0, refused = 0;
    for (uint32_t op = 0; op < 256; ++op) for (uint32_t p = 0; p < 256; ++p) {
        put(m, 2, op); put(m, 4, p);
        const uint32_t before = native_thor_adsp[TA_SENDS];
        const int rc = sheng_adsp_send(pmic, m, 24);
        const bool battery = op == 0x30 && p < 18 && strchr("ACDEHJKMOPQR", (int)('A' + p)), usb = op == 0x32 && p < 8 && strchr("ABDFGH", (int)('A' + p));
        CHECK(rc == (battery || usb ? 0 : -3) && !gLockHeld);
        if (!rc) {CHECK(pmic->count == 1 && pmic->queue[pmic->head].length == 24 && !memcmp(pmic->queue[pmic->head].data, m, 24)); pmic->count = 0; ++passed;}
        else {CHECK(!pmic->count && native_thor_adsp[TA_SENDS] == before + 1 && native_thor_adsp[TA_SEND_OP] == op); ++refused;}
    }
    CHECK(passed == 18 && refused == 65536 - 18);
    CHECK(sheng_adsp_send(pmic, m, 4) == -3 && native_thor_adsp[TA_SEND_OP] == ~0u);
    CHECK(!sheng_adsp_send(router, m, 77) && router->count == 1 && sheng_adsp_send(router, m, sizeof m) == -1);
    printf("sheng_adsp_send: 256 x 256 opcodes x properties, %u queued, %u refused\n", passed, refused);
}
int main() {
    memory(); test_boot(); test_locked(); test_send();
    printf("%s: %u checks, %u failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
