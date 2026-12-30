/* SPDX-License-Identifier: BSD-2-Clause-Patent */
// Host tests of tvid on the AYN Thor: the real VideoProbe.cpp and ThorVideo.h, QcomMdt.c, QcomRpmh.c, the SM8550 clock and SMMU kits, ArmSmmu4K
// and the QcomIris core, against models of the registers, the secure world and the VPU firmware (from the S9U's port/video1). One process a case.
#include <sys/wait.h>
#include <ucontext.h>
#include <unistd.h>
#include <string>
#include <vector>
#include "QcomIrisDevice.h"
#include "QcomIrisSystem.h"
extern "C" {
#include "QcomMdt.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
unsigned thor_video_row(char *, unsigned);
extern volatile int32_t native_video_stats[24]; extern char native_video_text[128];
volatile int native_gpu_addon_stage; unsigned long gPhysBase, gPhysSize;
void sheng_video_probe(void);
}
#include "ThorVideo.h"
#ifndef TEST_PAGE
#define TEST_PAGE 16384
#endif
static std::vector<uint8_t> gFile;                  // vpu30_p4.mbn
static int gFailed;
#define CHECK(c) do {if (!(c)) {printf("    %s:%d: %s\n", __FILE__ + (sizeof __FILE__ > 14 ? sizeof __FILE__ - 15 : 0), __LINE__, #c); ++gFailed;}} while (0)

// ---- faults and what the code did ----
static struct {
    unsigned level = 0; bool rscStuck = false, irqBit = false, busyTcs = false, busyAfterSurvey = false, silent = false, pllStuck = false, gdscStuck = false, smrStuck = false,
    pcReady = false, watchdogs = false, attachFails = false, scmBusy = false, scmInterrupted = false, openFails = false, stuckOn = false; uint32_t scmFail = 0; int swapAt = 0;
} F;
static struct {
    unsigned stores, maps, gicMasks, opens, published, smmuGlobalUnlocked, rscUnlocked, smcUnlocked, resumes, sleeps; std::vector<std::string> writes; std::vector<std::pair<uint32_t, uint32_t>> votes;
    std::vector<uint32_t> smc, remote; uint64_t memSetup[2]; uint32_t mpVar[4]; bool metaOk;
} D;
static bool wrote(const char *w) {for (auto &s : D.writes) if (s == w) return true; return false;}
static unsigned smcs(uint32_t f) {unsigned n = 0; for (auto s : D.smc) n += s == f; return n;}
enum : uint32_t {InitImage = 0x42000201, MemSetup = 0x42000202, Auth = 0x42000205, Shutdown = 0x42000206, MpVar = 0x42000c08, Remote = 0x4200010a};

// ---- memory with physical addresses ----
struct Ram {uint64_t pa, n; uint8_t *host;};
static std::vector<Ram> gRam;
static uint64_t gNextPa = 0x900000000ull;
static uint8_t *ram(uint64_t pa) {for (auto &r : gRam) if (pa >= r.pa && pa < r.pa + r.n) return r.host + (pa - r.pa); return nullptr;}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithPhysicalMask(void *, IOOptionBits, uint64_t n, uint64_t)
{
    auto *m = new IOBufferMemoryDescriptor;
    const uint64_t size = (n + TEST_PAGE - 1) & ~(uint64_t)(TEST_PAGE - 1);
    m->host = static_cast<uint8_t *>(aligned_alloc(TEST_PAGE, size)); m->physical = gNextPa; m->length = n;
    memset(m->host, 0xa5, size); gRam.push_back({gNextPa, size, m->host}); gNextPa += size + TEST_PAGE;
    return m;
}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithOptions(void *t, IOOptionBits o, uint64_t n, uint64_t) {return inTaskWithPhysicalMask(t, o, n, 0);}
addr64_t IOMemoryDescriptor::getPhysicalSegment(uint64_t at, IOByteCount *n, unsigned)
{
    if (at >= length) return 0;
    const uint64_t left = length - at, page = TEST_PAGE - at % TEST_PAGE;
    if (n) *n = left < page ? left : page;
    return physical + at;
}

// ---- register windows ----
struct Win {const char *name; uint64_t base, size; uint8_t *va;};
static Win gWin[] = {{"db", 0x81c60000, 0x20000, nullptr}, {"rsc", 0x17a20000, 0x10000, nullptr}, {"gcc", 0x100000, 0x1f0000, nullptr}, {"videocc", 0xaaf0000, 0x10000, nullptr},
                     {"smmu", 0x15000000, 0x100000, nullptr}, {"vpu", 0xaa00000, 0xf0000, nullptr}, {"carveout", 0x9bb00000, 0x700000, nullptr}};
enum {Db, Rsc, Gcc, Vcc, Smmu, Vpu, Carve};
static uint32_t &reg(int w, uint32_t at) {return *reinterpret_cast<uint32_t *>(gWin[w].va + at);}
static uint64_t gMapBase;
IODeviceMemory *IODeviceMemory::withRange(uint64_t b, uint64_t n)
{
    for (auto &w : gWin) if (b >= w.base && b + n <= w.base + w.size) {gMapBase = reinterpret_cast<uint64_t>(w.va) + (b - w.base); ++D.maps; return reinterpret_cast<IODeviceMemory *>(gMapBase);}
    printf("    map outside the model %llx+%llx\n", (unsigned long long)b, (unsigned long long)n); ++gFailed; return nullptr;
}
IOMemoryMap *IODeviceMemory::map(unsigned) {return reinterpret_cast<IOMemoryMap *>(this);}
void IODeviceMemory::release() {}
uintptr_t IOMemoryMap::getVirtualAddress() {return reinterpret_cast<uintptr_t>(this);}
void IOMemoryMap::release() {}
static int gSmmuLock, gScmLock, gResumesLeft, gBusyLeft;
extern "C" bool sm8550_apps_smmu_lock(void) {CHECK(!gSmmuLock); ++gSmmuLock; return true;}
extern "C" void sm8550_apps_smmu_unlock(void) {--gSmmuLock;}
extern "C" void sheng_scm_lock(void) {++gScmLock;}
extern "C" void sheng_scm_unlock(void) {--gScmLock;}
enum {T2 = 0xd00 + 2 * 672};
static int gVoteReads;                              // reads of the command status until it shows the completion
static int window(volatile uint8_t *va) {for (int i = 0; i < 7; ++i) if (va >= gWin[i].va && va < gWin[i].va + gWin[i].size) return i; printf("    wild access\n"); exit(9);}
extern "C" uint32_t host_load(volatile uint8_t *va, uint32_t off)
{
    const int w = window(va); const uint32_t at = off + (uint32_t)(va - gWin[w].va); uint32_t v = reg(w, at);
    if (w == Rsc && at == T2 + 0x40 && gVoteReads && !--gVoteReads) v = reg(w, at) = 0x10101;
    if (w == Rsc && at == T2 + 0x28) v = F.busyTcs || (F.busyAfterSurvey && wrote("smmu")) ? 0 : 1;
    if (w == Vcc) {
        if ((at & 0xfff) == 0 && at < 0x2000) v = (v & 0x7fffffff) | (!F.pllStuck && (reg(w, at + 4) & 1) ? 1u << 31 : 0);
        if (at == 0x8050 || at == 0x80a8) v = F.gdscStuck && at == 0x80a8 ? 0 : F.stuckOn && at == 0x8050 ? 1u << 16 : reg(w, at - 4) & 1 ? 1u << 15 : 1u << 16;
        if (at == 0x8000) v = (v & ~(1u | 1u << 31));
        if (at == 0x8064 || at == 0x80b8) v = (v & 0x7fffffff) | (v & 1 ? 0 : 1u << 31);
    }
    if (w == Vpu) {
        if (at == 0xa004c) v = (reg(w, 0xa0048) ? 1u : 0u) | (F.pcReady ? 0x100u : 0u);
        if (at == 0xe0004 || at == 0xb0060) v |= 1;
        if (at == 0x1f004) v = reg(w, 0x1f000) ? 3 : 0;
        if (at >= 0x70 && at < 0x80) v = 0x400000;
        if (!(reg(Vcc, 0x8064) & 1) || !(reg(Gcc, 0x32018) & 1)) {printf("    VPU read %x with its clocks off\n", at); ++gFailed;}
    }
    return v;
}
extern "C" void host_store(volatile uint8_t *va, uint32_t off, uint32_t v)
{
    const int w = window(va); const uint32_t at = off + (uint32_t)(va - gWin[w].va);
    ++D.stores;
    if (!wrote(gWin[w].name)) D.writes.push_back(gWin[w].name);
    if (w == Rsc) {
        D.rscUnlocked += !gSmmuLock;
        if (at == 0xd08) {reg(w, 0xd04) &= ~v; return;}
        if (at == T2 + 0x24 && v & 1u << 24) {
            D.votes.push_back({reg(w, T2 + 0x38), reg(w, T2 + 0x3c)});
            // As measured on the Thor (T12, [thor input] R q=e000, ie=1): the command completes, the interrupt status bit of TCS 2 stays clear.
            if (!F.rscStuck) {reg(w, T2 + 0x40) = 0; gVoteReads = 2; if (F.irqBit) reg(w, 0xd04) |= 4;}
        }
    }
    if (w == Smmu) {
        if (at < 0x80000 && !gSmmuLock) ++D.smmuGlobalUnlocked;
        if (at >= 0x80000 && (at & 0xfff) == 0x58) {reg(w, at) &= ~v; return;}
        if (F.smrStuck && at >= 0x804 && at < 0xc00 && v & 1u << 31) return;       // the second stream's slot does not take
    }
    if (w == Vpu && at == 0xa001c) reg(w, 0xb000c) = 0;
    reg(w, at) = v;
}

// ---- the VPU's view of memory: the SMMU walk from its stream ----
static uint8_t *device(uint32_t iova)
{
    for (unsigned s = 0; s < 128; ++s) {
        if (reg(Smmu, 0x800 + 4 * s) != (1u << 31 | 0x1940)) continue;
        const uint32_t cb = (128 + (reg(Smmu, 0xc00 + 4 * s) & 255)) * 4096;
        if (!(reg(Smmu, cb) & 1)) return nullptr;
        uint64_t t = (reg(Smmu, cb + 0x20) | (uint64_t)reg(Smmu, cb + 0x24) << 32) & 0xfffffffff000ull;
        for (unsigned level = 1; level <= 3; ++level) {
            auto *p = reinterpret_cast<uint64_t *>(ram(t));
            if (!p) return nullptr;
            const uint64_t d = p[((uint64_t)iova >> (39 - 9 * level)) & 511];
            if (!(d & 1)) return nullptr;
            t = d & 0xfffffffff000ull;
        }
        return ram(t) ? ram(t) + (iova & 4095) : nullptr;
    }
    return nullptr;
}
static void copyDevice(uint32_t iova, void *p, uint32_t n, bool out)
{
    for (uint32_t i = 0; i < n; ++i) {
        uint8_t *d = device(iova + i);
        if (!d) {printf("    VPU fault at %x\n", iova + i); ++gFailed; return;}
        if (out) *d = static_cast<uint8_t *>(p)[i]; else static_cast<uint8_t *>(p)[i] = *d;
    }
}
static unsigned gInits;
static bool firmware()                              // reads the command queue, answers; true: raise the interrupt
{
    if (!reg(Vpu, 0xa0048) || F.silent) return false;
    const uint32_t q = reg(Vpu, 0xa0054), head = q + sizeof(qcom_iris_queue_table) - 3 * sizeof(qcom_iris_queue_header);
    auto data = [&](unsigned id) {return q + (uint32_t)sizeof(qcom_iris_queue_table) + id * QCOM_IRIS_IFACEQ_QUEUE_SIZE;};
    qcom_iris_queue_header h, m;
    bool any = false;
    for (;;) {
        copyDevice(head, &h, sizeof h, false);
        if (h.read_idx == h.write_idx) break;
        uint32_t n; uint8_t in[4096], out[512];
        copyDevice(data(0) + h.read_idx * 4, &n, 4, false);
        if (n > sizeof in) {++gFailed; break;}
        copyDevice(data(0) + h.read_idx * 4, in, n, false);
        h.read_idx += n / 4; copyDevice(head, &h, sizeof h, true);
        const uint32_t type = *reinterpret_cast<uint32_t *>(in + 32 + 4);
        const bool init = type == HFI_CMD_INIT, version = type == HFI_PROP_IMAGE_VERSION;
        if (!init && !version) continue;
        gInits += init;
        qcom_iris_hfi_writer w; char text[128] = "video-firmware.3.1-model";
        qcom_iris_hfi_begin(&w, out, sizeof out, 0, 0);
        if (init) qcom_iris_hfi_add(&w, HFI_CMD_INIT, HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_NONE, HFI_PORT_NONE, 0, nullptr, 0);
        else qcom_iris_hfi_add(&w, HFI_PROP_IMAGE_VERSION, 0, HFI_PAYLOAD_STRING, HFI_PORT_NONE, 0, text, sizeof text);
        const uint32_t mh = head + sizeof h, size = qcom_iris_hfi_size(&w);
        copyDevice(mh, &m, sizeof m, false); copyDevice(data(1) + m.write_idx * 4, out, size, true);
        m.write_idx += size / 4; copyDevice(mh, &m, sizeof m, true);
        any = true;
    }
    return any;
}

// ---- threads as coroutines, time, interrupts ----
struct fake_thread {ucontext_t c, back; void (*f)(void *, wait_result_t); bool done = false;};
static std::vector<fake_thread *> gThreads;
static fake_thread *gNow;
static uint64_t gNs = 1000000;
static void (*gIsr)(void *); static bool gMasked = true;
static void enter() {gNow->f(nullptr, 0); gNow->done = true; swapcontext(&gNow->c, &gNow->back);}
static void run(fake_thread *t) {if (t->done) return; fake_thread *was = gNow; gNow = t; swapcontext(&t->back, &t->c); gNow = was;}
extern "C" {
int kernel_thread_start(void (*f)(void *, wait_result_t), void *, thread_t *out)
{
    auto *t = new fake_thread; t->f = f; getcontext(&t->c); t->c.uc_stack.ss_size = 1 << 20; t->c.uc_stack.ss_sp = malloc(1 << 20); makecontext(&t->c, enter, 0);
    gThreads.push_back(t); *out = t; return 0;
}
void thread_deallocate(thread_t) {} void thread_set_thread_name(thread_t, const char *) {}
thread_t current_thread(void) {return gNow;}
void thread_terminate(thread_t t) {t->done = true; swapcontext(&t->c, &t->back);}
void assert_wait(event_t, int) {} void assert_wait_deadline(event_t, int, uint64_t) {} void clear_wait(thread_t, int) {} void thread_wakeup(event_t) {}
void thread_block(void *) {CHECK(!gSmmuLock); swapcontext(&gNow->c, &gNow->back);}
void IOSleep(unsigned ms) {CHECK(!gSmmuLock && !gScmLock); ++D.sleeps; gNs += ms * 1000000ull;}
void IODelay(unsigned us) {gNs += us * 1000ull;}
uint64_t mach_absolute_time(void) {return gNs;}
void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) {*n = a;}
void clock_interval_to_deadline(uint32_t n, uint32_t s, uint64_t *d) {*d = gNs + (uint64_t)n * s;}
IOLock *IOLockAlloc(void) {return static_cast<IOLock *>(calloc(1, 8));}
static int gHeld;
void IOLockLock(IOLock *) {CHECK(!gHeld); ++gHeld;} void IOLockUnlock(IOLock *) {--gHeld;} void IOLockWakeup(IOLock *, void *, bool) {}
static void interrupt(uint32_t status)
{
    if (gMasked || !gIsr) return;
    reg(Vpu, 0xb000c) = status; gIsr(nullptr); run(gThreads[1]);
}
int IOLockSleepDeadline(IOLock *, void *, uint64_t deadline, int)
{
    --gHeld;
    if (firmware()) interrupt(1u << 2); else gNs = deadline + 1;
    ++gHeld; return 0;
}
IOSimpleLock *IOSimpleLockAlloc(void) {return static_cast<IOSimpleLock *>(calloc(1, 8));}
IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *) {return 0;} void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *, IOInterruptState) {}
int armcpu_spi_attach(uint32_t id, bool, void (*f)(void *), void *, uint32_t *, uint64_t *) {CHECK(id == 206); if (F.attachFails) return 5; gIsr = f; return 0;}
int armcpu_spi_mask(uint32_t id, bool m) {CHECK(id == 206); ++D.gicMasks; gMasked = m; return 0;}
void *IOMallocData(size_t n) {return malloc(n);} void IOFreeData(void *p, size_t) {free(p);}
void IOLog(const char *, ...) {}
int PE_parse_boot_argn(const char *n, void *p, int) {if (strcmp(n, "tvid") || !F.level) return 0; memcpy(p, &F.level, 4); return 1;}
int sheng_fw_open(const char *path, void **h, uint64_t *n)
{
    CHECK(!strcmp(path, "/private/var/ngpu/firmware/qcom/sm8550/thor/vpu30_p4.mbn")); ++D.opens; if (F.openFails) return ENOENT; *h = &gFile; *n = gFile.size();
    if (F.swapAt && (int)D.opens == F.swapAt) gFile[gFile.size() / 2] ^= 1;            // the file changes after the survey read it
    return 0;
}
int sheng_fw_read(void *, uint64_t at, void *to, size_t n) {if (at + n > gFile.size()) return 5; memcpy(to, gFile.data() + at, n); return 0;}
void sheng_fw_close(void *) {}
static uint64_t gRuns[130][2]; static unsigned gRunCount;
bool arm_vm_outside_range(unsigned i, uint64_t *b, uint64_t *e) {if (i >= gRunCount) return false; *b = gRuns[i][0]; *e = gRuns[i][1]; return true;}
void qcom_iris_video_publish(void) {CHECK(QcomIrisDeviceReady()); ++D.published;}
void host_smc(uint64_t *x)
{
    D.smcUnlocked += gScmLock != 1;
    if (x[0] == 1) {++D.resumes; CHECK(x[6] == 0x77); x[0] = 0; x[1] = 0; if (--gResumesLeft > 0) {x[0] = 1; x[6] = 0x77;} return;}
    const uint32_t f = (uint32_t)x[0];
    if (F.scmBusy && gBusyLeft-- > 0) {x[0] = (uint64_t)-12; x[1] = 0; return;}
    D.smc.push_back(f);
    if (f == Remote) D.remote.push_back((uint32_t)x[2]);
    if (f == InitImage) {
        const uint8_t *m = ram(x[3]); const uint32_t hash = 0x232000;
        D.metaOk = x[2] == 9 && m && !memcmp(m, gFile.data(), 692) && !memcmp(m + 692, gFile.data() + hash, 0x1268);
    }
    if (f == MemSetup) {CHECK(x[2] == 9); D.memSetup[0] = x[3]; D.memSetup[1] = x[4];}
    if (f == MpVar) for (int i = 0; i < 4; ++i) D.mpVar[i] = (uint32_t)x[2 + i];
    const uint32_t interrupted = F.scmInterrupted;
    x[0] = 0; x[1] = f == F.scmFail ? 0x16 : 0;
    if (interrupted && f == Auth) {gResumesLeft = 3; x[0] = 1; x[6] = 0x77;}
}
}

// ---- the world as the Thor has it ----
static void put16(uint8_t *p, unsigned v) {p[0] = v; p[1] = v >> 8;}
static void dbEntry(unsigned i, const char *name, uint32_t address, std::initializer_list<uint16_t> levels, unsigned &aux)
{
    uint8_t *e = gWin[Db].va + 144 + 24 * i; memcpy(e, name, strlen(name)); memcpy(e + 16, &address, 4);
    put16(e + 20, levels.size() * 2); put16(e + 22, 1024 + aux);
    for (auto l : levels) {put16(gWin[Db].va + 144 + 1024 + aux, l); aux += 2;}
}
static void world()
{
    for (auto &w : gWin) w.va = static_cast<uint8_t *>(aligned_alloc(4096, w.size)), memset(w.va, 0, w.size);
    const uint32_t magic = 0x0c0330db; memcpy(gWin[Db].va + 4, &magic, 4);
    put16(gWin[Db].va + 8, 1); put16(gWin[Db].va + 14, 3); unsigned aux = 0;
    dbEntry(0, "mmcx.lvl", 0x30080, {0, 64, 128, 192, 256}, aux); dbEntry(1, "mxc.lvl", 0x30090, {0, 16, 64, 128, 192, 256, 384}, aux);
    dbEntry(2, "MM1", 0x50010, {1, 0}, aux);
    reg(Rsc, 0) = 3u << 16;
    reg(Smmu, 0) = 1u << 10; reg(Smmu, 0x20) = 1u << 30 | 1u << 27 | 128; reg(Smmu, 0x24) = 0x60000050; reg(Smmu, 0x28) = 0x1555;
    reg(Smmu, 0x800) = 1u << 31 | 0x1c00; reg(Smmu, 0xc00) = 1; reg(Smmu, 129 * 4096) = 1;   // the display's stream and bank
    reg(Gcc, 0x32004) = 1; reg(Vcc, 0x80c4) = 2; reg(Vcc, 0x804c) = reg(Vcc, 0x80a4) = 1;
    gPhysBase = 0x8c0004000; gPhysSize = 0x272000000;   // board.toml owned_memory_size
    gRuns[0][0] = 0xa43b4000; gRuns[0][1] = 0xd0000000; gRunCount = 1;
    native_gpu_addon_stage = 1; gBusyLeft = 3;
}
static std::string row() {char r[400] = ""; thor_video_row(r, sizeof r); return r;}
static bool state(const char *want) {const bool ok = row().find(want) != std::string::npos; if (!ok) printf("    row %s\n", row().c_str()); return ok;}
static void start(unsigned level) {F.level = level; sheng_video_probe(); if (!gThreads.empty()) run(gThreads[0]);}
static unsigned routes(uint32_t sid) {unsigned n = 0; for (int i = 0; i < 128; ++i) n += reg(Smmu, 0x800 + 4 * i) == (1u << 31 | sid); return n;}
static bool untouched() {return D.writes.empty() && D.smc.empty() && !D.gicMasks && D.votes.empty();}
static bool vpuOff() {return !(reg(Vcc, 0x8064) & 1) && !(reg(Vcc, 0x80b8) & 1) && !(reg(Gcc, 0x32018) & 1) && (reg(Vcc, 0x804c) & 1) && (reg(Vcc, 0x80a4) & 1) && !(reg(Vcc, 4) & 1);}
static bool undone() {return !routes(0x1940) && !routes(0x1947) && !(reg(Smmu, 130 * 4096) & 1) && !(reg(Smmu, 129 * 4096) == 0) && reg(Smmu, 0x800) == (1u << 31 | 0x1c00);}
static void fault(uint32_t fsr, uint32_t at) {const uint32_t b = 130 * 4096; reg(Smmu, b + 0x58) = fsr; reg(Smmu, b + 0x60) = at; reg(Smmu, b + 0x64) = 0; reg(Smmu, b + 0x68) = 0x11;}
#include "cases.inc"
