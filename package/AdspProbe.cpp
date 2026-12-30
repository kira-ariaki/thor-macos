// SPDX-License-Identifier: BSD-2-Clause-Patent
// The audio DSP (ADSP, LPASS) of the sheng board: boot argument adsp=1 surveys what the boot stages left (SMEM partition and items,
// the DSP's SMP2P state, the AOSS mailbox, the RSC, the command database) and writes nothing; adsp=2 starts the DSP and brings up
// GLINK so the battery manager (PMIC GLINK) and the audio services (GPR) can talk to it.
//
// Devicetree facts: remoteproc@6800000 (qcom,sm8550-adsp-pas), PAS id 1 for adsp.mbn in adspslpi 0x9ea00000 + 0x4680000 and id 36 for
// adsp_dtb.mbn in q6-adsp-dtb 0x9e980000 + 0x80000; proxy power domains lcx and lmx (RPMh ARC lcx.lvl, lmx.lvl) and the AOSS load_state
// "adsp"; SMEM 0x81d00000 + 0x200000 with TCSR mutex 3 (0x1f40000, stride 0x1000); SMP2P items 443 (in) and 429 (out), remote pid 2,
// entries "master-kernel" (bit 0 stop) and "slave-kernel" (fatal 0, ready 1, handover 2, stop ack 3); IPCC 0x408000 (SPI 229): LPASS
// client 3 with signal 0 GLINK and 2 SMP2P, AOP client 0 signal 0; GLINK items 478 (descriptor), 479 (our FIFO), 480 (the DSP's FIFO);
// AOSS message RAM 0xc300000 + 0x400; apps RSC DRV 2 at 0x17a20000 with TCS block at +0xd00 and its interrupt SPI 5; cmd-db 0x81c60000.
//
// Design: one kernel thread owns every step and all protocol state. Interrupt handlers only acknowledge their hardware, record which
// doorbell rang and wake the thread; the thread waits on that event with a deadline for each step (QMP 1 s per phase, RPMh 100 ms, DSP
// ready 5 s) and then sleeps until the next doorbell or client send. Nothing spins on a register in a loop, and no lock is held across a
// wait. Clients (ShengAdsp.h) register channels and queue sends from any thread; their callbacks run on this thread.
//
// audio3 (B4b89, mac-gpu/audio3/NOTES.md section 2): s9adsp=<s> (builtin 720) is the S9U bring-up. The same thread, started at uptime s
// (after the 600 s run and USB's 680), runs the adsp=2 steps with three S9U differences and stops there: (1) before anything is written
// it checks that both carve-outs lie outside the kernel window and every adopted outside run (S9uAdsp.h; failure: stage -14, nothing
// written); (2) the DSP image goes into adspslpi 0x9ea00000 + 0x59b4000 (the S9U devicetree's size; the image spans all of it), read in
// place from apnhlos (AdspFirmware.c, "modem:" only); (3) it registers the GPR channel "adsp_apps" itself and only asks: one APM
// GET_SPF_STATE to ports 1 (q6apm) and 2 (q6prm, the S9U devicetree's two GPR services) every 2 s until each answers (the APM until
// it reports ready; the PRM answers with a basic result), for at most 120 s after the channel is up. No graph, no MI2S, no amplifier, no
// battery manager (BatteryProbe.cpp starts that only for adsp=2 or battery=1), no secure call other than PAS init, memory setup, auth
// and reset, and shutdown after a failed step. Row: [s9u adsp] v1 and [s9u adspg] v1 (BootLog.c).
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "QcomGlink.h"
#include "QcomMdt.h"
#include "QcomQmp.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
#include "ShengScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "ShengAdsp.h"
#include "GeniI2c.h"
#include "S9uAudRo.h"
#include "S9uAudPw.h"
#include "S9uAdsp.h"
#include "ShengGpr.h"
#include "ShengAudioReach.h"
#include "S9uAmp.h"
#include "SmmuBypass.h"
#include "AppsSmmuLock.h"
#include "ShengAudioAbi.h"
#include "S9uAus.h"
#include "S9uPlay.h"
#include "S9uRamp.h"   // audio7b
#include <sys/sysctl.h>
// mic1a begin
#include "S9uUsbRo.h"   // mic1c: the SPMI observer read (s9u_usb_find_apid, s9u_usb_obs_read)
#include "S9uAudShare.h"   // mic2i (B4b152): the PRM core vote shared by the play engine and the microphone
#include "S9uMic.h"   // mic1a (B4b132): the internal DMIC self-test, s9mic=<level> (mac-gpu/mic1/NOTES.md section 11)
#include "S9uMicHal.h"   // mic2b: the HAL plug-in's Microphone counters on the control page (kern.s9u_michal)
// mic1a end
int sheng_fw_open(const char *path, void **handle, uint64_t *size);
// audio6b: row formats out of __TEXT,__cstring (the prelink __TEXT budget, audio6/NOTES.md section 9), checked as literals (BootLog.c BL_SN)
#define AP_FMT(lit) ({static const char ap_fmt_[] __attribute__((section("__DATA_CONST,__const"))) = lit; ap_fmt_;})
#define AP_SN(b, n, lit, ...) ((void)sizeof(snprintf((char *)0, 0, lit, __VA_ARGS__)), snprintf(b, n, AP_FMT(lit), __VA_ARGS__))
// T62 AYN Thor: the DSP cannot be started or stopped. scm() holds no SMC, wr() no store, shutdownDsp() nothing, start(), startGlink()
// and adspThread() return at once, sheng_adsp_probe() never starts that thread, and the carve-out has Thor's size. adsp= (any value) and
// s9adsp= are refused; thor-adsp=1 is the read-only survey (ThorAdsp.cpp). A build with THOR_ADSP_START (not the default) adds the start of
// thor-adsp=2 (thor_adsp_bringup, ThorAdspRun.inc, ThorAdspStart.h), which has no stop either. sheng_adsp_send passes only ThorAdsp.h's allow-list.
// -DTHOR_ADSP_LOCK=0 gives the S9U / sheng code back token for token (tools/thor-adsp-s9u-same.py).
#ifndef THOR_ADSP_LOCK
#define THOR_ADSP_LOCK 1
#endif
#if THOR_ADSP_LOCK != 0 && THOR_ADSP_LOCK != 1
#error "THOR_ADSP_LOCK must be 0 or 1"
#endif
#if THOR_ADSP_LOCK
#include "ThorAdsp.h"
int thor_adsp_probe(void);   // ThorAdsp.cpp, always in the same image: a weak reference would cost 8 bytes of __DATA each
void thor_adsp_refuse(unsigned kind, uint32_t value);
#ifdef THOR_ADSP_START
#include "ThorAdspStart.h"
#include <libkern/crypto/sha2.h>
extern volatile uint32_t native_thor_adsp[TA_WORDS];
void thor_adsp_bringup(int batt);
int thor_battery_start(int publish);   // ThorBattery.cpp
void thor_aud_early(void) __attribute__((weak_import));   // ThorAud.cpp, thor-aud=30 and 38 only
void thor_aud_start(void) __attribute__((weak_import));   // ThorAud.cpp, thor-aud=1..5 (default 0: returns at once)
#endif
#endif
void sheng_qrtr_start_s9u(void);
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void sheng_fw_close(void *handle);
}

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" unsigned long gPhysBase, gPhysSize;
extern "C" bool arm_vm_outside_range(unsigned int index, uint64_t *base, uint64_t *end);
// audio3: [0] S9U state (1 armed, 2 waiting for the uptime, 3 running, 4 started and GLINK up, 5 GPR done; negative: the stage that
// failed), [1] uptime at the start (s), [2] carve-out check bits (S9uAdsp.h S9U_ADSP_MEM_*), [3] outside runs read, [4..16] ms from
// the start to stage 1..13, [17] GPR queries sent, [18] GPR packets in, [19] packets not for us or bad, [20..21] port 1..2 answer
// (kind << 24 | status & 0xffffff; kind 1 SPF state, 2 basic result, 3 other opcode), [24..25] ms from the start to the answer that
// settled it (or the latest), [22..23] answers in per port,
// [28] ms from the start to the GPR channel up, [29] last opcode in, [30] queries refused by the queue, [31] the adsp text's kind
// (1 crash, 2 open)
extern "C" {volatile int32_t native_s9u_adsp[32];}
// [0] stage (see Stage; negative: the step that failed), [1] last error, [2] IPCC interrupts, [3] the DSP's slave-kernel bits (-1 no
// item), [4] items (bit 0 SMP2P in 443, 1 out 429, 2 GLINK 478, 3 479, 4 480, 8 our partition, 9 global partition), [5] QMP state | AOSS
// link bits << 8, [6] RSC DRV id, [7] adsp.mbn KiB, [8] ms from the start call to "ready", [9] GLINK messages in, [10] out, [11] channels
// up (bit per client) | version agreed << 14 | link broken << 15, [12] channel opens nobody serves, [13] last SCM x0, [14] its x1,
// [15] votes: lcx index | lmx index << 8 | RSC done interrupts << 16
extern "C" {volatile int32_t native_adsp_stats[16]; char native_adsp_text[96];}

namespace {
enum Stage {
    StMapped = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5, StLoadState = 6, StRails = 7, StDtb = 8, StLoaded = 9,
    StStarted = 10, StReady = 11, StGlink = 12, StChannel = 13,
};
constexpr uint64_t kSmem = 0x81d00000, kSmemSize = 0x200000, kMutex = 0x1f40000 + 3 * 0x1000, kIpcc = 0x408000, kAoss = 0xc300000;
constexpr uint64_t kRscDrv = 0x17a20000, kRscTcs = 0xd00, kCmdDb = 0x81c60000, kCmdDbSize = 0x20000;
#if THOR_ADSP_LOCK
constexpr uint64_t kAdspBase = THOR_ADSP_BASE, kAdspSize = THOR_ADSP_SIZE, kDtbBase = THOR_ADSP_DTB_BASE, kDtbSize = THOR_ADSP_DTB_SIZE;
static_assert(kAdspBase + kAdspSize == 0xa2a80000, "Thor's adspslpi ends where the kernel's memory begins");
void thorRefuse(unsigned kind, uint32_t value) {thor_adsp_refuse(kind, value);}
#else
constexpr uint64_t kAdspBase = 0x9ea00000, kAdspSize = 0x4680000, kDtbBase = 0x9e980000, kDtbSize = 0x80000;
#endif
uint64_t gAdspBytes = kAdspSize;   // audio3: S9U_ADSP_SIZE with s9adsp=
constexpr uint32_t kPasAdsp = 1, kPasDtb = 36, kRemotePid = 2, kItemIn = 443, kItemOut = 429, kItemCrash = 423;
constexpr uint32_t kItemGlinkDesc = 478, kItemGlinkTx = 479, kItemGlinkRx = 480, kGlinkFifo = 0x4000;
constexpr uint32_t kSpiIpcc = 229, kSpiRsc = 5;
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2;
constexpr uint32_t kEvSmp2p = 1, kEvGlink = 2, kEvAop = 4, kEvRsc = 8, kEvSend = 16;
constexpr unsigned kClients = 5, kQueue = 8;

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    const uint64_t granule = PAGE_SIZE;
    const uint64_t offset = base & (granule - 1u);
    const uint64_t span = (size + offset + granule - 1u) & ~(granule - 1u);
    IODeviceMemory *memory = IODeviceMemory::withRange(base - offset, span);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress() + offset) : nullptr;
    return w.va != nullptr;
}
void unmap(Window &w) {if (w.map) w.map->release(); w = {};}
uint32_t rd(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
#if THOR_ADSP_LOCK
#ifdef THOR_ADSP_START
extern bool gThorRun;   // ThorAdspRun.inc
void wr(const Window &w, uint64_t at, uint32_t value) {
    if (!gThorRun) return;
    *reinterpret_cast<volatile uint32_t *>(w.va + at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
#else
void wr(const Window &, uint64_t, uint32_t) {}   // no store to the mutex, IPCC or RSC
#endif
#else
void wr(const Window &w, uint64_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = value; __asm__ volatile("dsb sy" ::: "memory");}
#endif
void fail(int step, int error) {native_adsp_stats[1] = error; native_adsp_stats[0] = -step;}
bool gS9u;
uint64_t gS9uT0;
uint32_t s9uMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - gS9uT0, &ns);
    return (uint32_t)(ns / 1000000ull);
}
void stage(int value) {
    native_adsp_stats[0] = value;
    if (gS9u && value >= 1 && value <= 13 && !native_s9u_adsp[3 + value]) native_s9u_adsp[3 + value] = (int32_t)s9uMs() + 1;
}
void note(const char *prefix, const char *text) {
    size_t at = 0;
    for (; prefix[at] && at < sizeof native_adsp_text - 1; ++at) native_adsp_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof native_adsp_text - 1; ++i) native_adsp_text[at++] = text[i];
    native_adsp_text[at] = 0;
}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc;
QcomSmem gSmem;
QcomSmemPartition gPart;
QcomSmp2p gP2p;
int gStopEntry = -1;
QcomQmp gQmp;
QcomGlink gGlink;
bool gGlinkStarted;
QcomRscLayout gLayout;
uint32_t gRscIrqBits;
volatile uint32_t gPending, gRscDone;

// ---- clients ----
#ifdef THOR_ADSP_START
struct Message {uint32_t length; uint8_t data[SHENG_ADSP_MAX_MESSAGE]; uint64_t queued;};   // mach time
#else
struct Message {uint32_t length; uint8_t data[SHENG_ADSP_MAX_MESSAGE];};
#endif
}  // namespace
extern "C" {volatile int32_t native_adsp_audio[8];}
struct ShengAdspChannel {
    char name[QCOM_GLINK_NAME];
    uint32_t intent_size, intent_count;
    int initiator;
    ShengAdspClient client;
    void *context;
    uint8_t *storage;
    QcomGlinkChannel *glink;
    Message *queue;  // kQueue slots
    uint32_t head, count;
};
namespace {
ShengAdspChannel gClients[kClients];
uint32_t gClientCount;
IOLock *gClientLock;

void wake(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

// ---- interrupts: acknowledge, record, wake ----
void ipccIrq(void *) {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvAop;
    }
    native_adsp_stats[2] = native_adsp_stats[2] + 1;
    if (bits) wake(bits);
}
void rscIrq(void *) {
    const uint32_t status = rd(gRsc, kRscTcs + gLayout.irq_status) & gRscIrqBits;
    if (!status) return;
    wr(gRsc, kRscTcs + gLayout.irq_clear, status);
    __atomic_fetch_or(&gRscDone, status, __ATOMIC_RELEASE);
    native_adsp_stats[15] = native_adsp_stats[15] + (1 << 16);
    wake(kEvRsc);
}

// Waits for an event up to ms milliseconds; returns the event bits (0: the deadline passed).
uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) {clear_wait(current_thread(), THREAD_AWAKENED); return bits;}
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
}

void ring(uint32_t client, uint32_t signal) {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal));}
void kickAop(void *) {ring(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP);}
void kickGlink(void *) {ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP);}
void kickSmp2p() {ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P);}

// ---- SMEM helpers (allocation under the TCSR hardware mutex) ----
bool lockSmem() {
    // The mutex is held only for the few writes of one allocation by whichever processor has it; it is tried a bounded number of times.
    for (unsigned i = 0; i < 1000; ++i) {
        wr(gMutex, 0, 1);
        if (rd(gMutex, 0) == 1) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() {wr(gMutex, 0, 0);}
int allocItem(uint16_t item, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, item, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}
#ifdef THOR_ADSP_START
// Item 443 is the DSP's: used only when it is long enough and aligned.
volatile uint32_t *remoteIn() {
    uint32_t bytes = 0;
    volatile uint8_t *in = item(kItemIn, &bytes);
    return !in || bytes < QCOM_SMP2P_ITEM_BYTES || (reinterpret_cast<uintptr_t>(in) & 3u) ? nullptr : reinterpret_cast<volatile uint32_t *>(in);
}
#endif

void readCrashReason() {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size)
        return;
    char text[80];
    size_t n = 0;
    for (; n < sizeof text - 1 && n < size; ++n) {const char c = (char)gSmemW.va[at + n]; if (!c) break; text[n] = c >= 32 && c < 127 ? c : '.';}
    text[n] = 0;
    if (n) note("crash: ", text);
}

// ---- the survey (adsp=1 and the first step of 2): reads only ----
void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5; ++i) if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) bits |= 1 << 9;
    native_adsp_stats[4] = bits;
    native_adsp_stats[3] = -1;
#ifdef THOR_ADSP_START
    if (volatile uint32_t *in = remoteIn()) {
#else
    if (volatile uint8_t *in = item(kItemIn, nullptr)) {
#endif
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0; view.remote_pid = kRemotePid;
        const int index = qcom_smp2p_check_in(view.in, 0, kRemotePid) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (index >= 0) native_adsp_stats[3] = (int32_t)qcom_smp2p_in_value(&view, index);
    }
    const uint32_t up = 0xffff;
    native_adsp_stats[5] = (rd(gAoss, 0) == 0x4d41494cu ? 1 : 0) << 12 | (rd(gAoss, 0xc) == up) << 8 | (rd(gAoss, 0x24) == up) << 9 |
                           (rd(gAoss, 0x14) == up) << 10 | (rd(gAoss, 0x2c) == up) << 11;
    native_adsp_stats[6] = (int32_t)rd(gRsc, 0);
    readCrashReason();
}

void service(uint32_t bits);

// ---- RPMh proxy votes ----
bool readCmdDb(uint8_t *copy) {
    Window db = {};
    if (!mapWindow(db, kCmdDb, kCmdDbSize)) return false;
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {const uint32_t w = rd(db, i); memcpy(copy + i, &w, 4);}
    unmap(db);
    return true;
}
QcomRpmhResource gLcx, gLmx;
int gTcs = -1;

// Votes both rails to the given ARC index pair through active TCS 1 and waits up to 100 ms for its done interrupt. The active TCSs are 0
// to 2 (tcs-config lists the active type first); the WiFi bring-up sends through TCS 0, so the two never share one. A request whose done
// interrupt is not seen still counts (bit 15 of [15]): the WiFi rails show such requests take effect.
int vote(uint32_t lcx, uint32_t lmx) {
    if (gTcs < 0) {
        gTcs = 1;
        gRscIrqBits = 1u << gTcs;
        wr(gRsc, kRscTcs + 0, rd(gRsc, kRscTcs + 0) | gRscIrqBits);  // IRQ_ENABLE for our TCS
    }
    const uint32_t addresses[2] = {gLcx.address, gLmx.address}, values[2] = {lcx, lmx};
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, (unsigned)gTcs, addresses, values, 2, writes, 16);
    if (!n) return -22;
    __atomic_store_n(&gRscDone, 0, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    uint64_t deadline;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    while (!(__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBits) && mach_absolute_time() < deadline) service(waitEvents(20));
    bool done = (__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBits) != 0;
    if (!done && (rd(gRsc, kRscTcs + gLayout.irq_status) & gRscIrqBits)) done = true;  // one look in case the line is not ours
    const unsigned m = qcom_rpmh_finish(&gLayout, (unsigned)gTcs, writes, 16);
    for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    native_adsp_stats[15] = (native_adsp_stats[15] & ~0xffff) | (int32_t)(lcx | lmx << 8 | (done ? 0 : 1u << 15));
    return 0;
}

// ---- secure world calls ----
// Yielding PAS calls, all on the ADSP thread: each attempt holds the board's SCM lock through its resumes (ShengScm.h), not
// across the busy pause.
struct ScmResult {int64_t x0; uint64_t x1;};
#if THOR_ADSP_LOCK
#ifdef THOR_ADSP_START
ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c);   // ThorAdspRun.inc
int thorVote(uint32_t lcx, uint32_t lmx);
extern bool gThorHold;
#else
ScmResult scm(uint32_t command, uint32_t, uint64_t, uint64_t, uint64_t) {thorRefuse(THOR_ADSP_KIND_START, command); return {-1, 0};}
#endif
#else
ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmResult result = {-1, 0};
    for (unsigned busy = 0; busy < 20; ++busy) {
        uint64_t function = qcom_scm_fn(QCOM_SCM_SVC_PIL, command), session = 0;
        unsigned resumes = 0;
        sheng_scm_lock();
        for (;;) {
            register uint64_t x0 __asm__("x0") = function, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a, x3 __asm__("x3") = b,
                              x4 __asm__("x4") = c, x5 __asm__("x5") = 0, x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = {(int64_t)x0, x1};
            if ((int64_t)x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000) break;
            function = QCOM_SCM_INTERRUPTED;  // resume the interrupted call in its session
            session = x6;
        }
        sheng_scm_unlock();
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    native_adsp_stats[13] = (int32_t)result.x0;
    native_adsp_stats[14] = (int32_t)result.x1;
    return result;
}
#endif
bool scmOk(const ScmResult &r) {return r.x0 == 0 && r.x1 == 0;}

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1); a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

// ---- a firmware image: parsed from its file, metadata handed over, segments written into the carveout ----
struct Image {  // plain data, zero at start: the two live in static storage (a few KiB of header table each, kept off the stack)
    void *file;
    uint64_t size;
    QcomMdtImage mdt;
    IOBufferMemoryDescriptor *meta;
};
Image gDtbImage, gAdspImage;
int fileRead(void *context, uint64_t offset, void *to, size_t length) {return sheng_fw_read(context, offset, to, length);}
void release(Image &image) {
    if (image.file) sheng_fw_close(image.file);
    if (image.meta) image.meta->release();
    image.file = nullptr; image.meta = nullptr;
}
int openImage(Image &image, const char *path) {
    int rc = sheng_fw_open(path, &image.file, &image.size);
    if (rc) {image.file = nullptr; return rc;}
    rc = qcom_mdt_parse(&image.mdt, image.size, fileRead, image.file);
    return rc ? 1000 - rc : 0;
}
// init_image with the metadata in physically contiguous memory, then the memory setup of a relocatable image.
int authenticateHeader(Image &image, uint32_t pas, uint64_t base) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image.mdt);
    image.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, bytes,
                                                                 0xfffffffffffff000ull);
    if (!image.meta || image.meta->prepare() != kIOReturnSuccess) return -12;
    uint8_t *va = static_cast<uint8_t *>(image.meta->getBytesNoCopy());
    if (qcom_mdt_metadata(&image.mdt, fileRead, image.file, va, bytes)) return -5;
    cleanToPoc(va, bytes);
    const uint64_t phys = image.meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    if (!scmOk(scm(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys, 0))) return -1;
    if (image.mdt.relocatable &&
        !scmOk(scm(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(&image.mdt))))
        return -2;
    return 0;
}
int loadSegments(Image &image, uint64_t base, uint64_t size) {
    Window region = {};
    if (!mapWindow(region, base, size, kIOMapWriteCombineCache)) return -12;
    constexpr size_t kChunk = 256 * 1024;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int rc = bounce ? 0 : -12;
    for (unsigned i = 0; !rc && i < image.mdt.count; ++i) {
        const QcomMdtSegment &s = image.mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(&image.mdt, i, base, size, &at)) {rc = -7; break;}
        uint8_t *to = const_cast<uint8_t *>(region.va) + at;
        for (uint64_t done = 0; !rc && done < s.file_size;) {
            const size_t n = s.file_size - done < kChunk ? (size_t)(s.file_size - done) : kChunk;
            if (sheng_fw_read(image.file, s.file_offset + done, bounce, n)) {rc = -5; break;}
            memcpy(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size) bzero(to + s.file_size, (size_t)(s.memory_size - s.file_size));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmap(region);
    return rc;
}

// ---- events ----
uint32_t gSlave;
bool gHandedOver;
#ifdef THOR_ADSP_START
uint32_t uptimeS();
#endif
void serviceSmp2p() {
    if (!gP2p.in) {
#ifdef THOR_ADSP_START
        if (!(gP2p.in = remoteIn())) return;
#else
        if (volatile uint8_t *in = item(kItemIn, nullptr)) gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        else return;
#endif
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    gSlave = value;
    native_adsp_stats[3] = (int32_t)value;
    if ((changed & value & kFatal)) readCrashReason();
#ifdef THOR_ADSP_START
    if ((value & kFatal) && !gThorHold) {   // recorded, nothing else: no restart, no vote, no message
        native_thor_adsp[TA_FATAL] = uptimeS();
        __atomic_store_n(&gThorHold, true, __ATOMIC_RELEASE);
        if (native_adsp_stats[0] >= StReady) fail(StReady, -5);
    }
    if (gThorHold) return;
    if ((value & kHandover) && !gHandedOver) native_thor_adsp[TA_HAND] = uptimeS();
#endif
    if ((value & kHandover) && !gHandedOver) {
        gHandedOver = true;
#ifdef THOR_ADSP_START
        native_thor_adsp[TA_HVOTE] = (uint32_t)thorVote(0, 0);   // not tried again: a vote left standing is harmless
#else
        vote(0, 0);  // the DSP holds its own votes now
#endif
    }
}

void applyClients();
void pumpSends();
void serviceGlink() {
    if (!gGlinkStarted) return;
#ifdef THOR_ADSP_START
    if (gThorHold) return;
#endif
    if (!gGlink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) qcom_glink_set_rx(&gGlink, rx, size);
    }
    qcom_glink_poll(&gGlink);
    pumpSends();
    uint32_t up = 0;
    for (unsigned i = 0; i < gClientCount; ++i) if (gClients[i].glink && gClients[i].glink->up) up |= 1u << i;
    native_adsp_stats[9] = (int32_t)gGlink.rx_messages;
    native_adsp_stats[10] = (int32_t)gGlink.tx_messages;
    native_adsp_stats[11] = (int32_t)(up | (uint32_t)gGlink.version_agreed << 14 | (uint32_t)gGlink.broken << 15);
    native_adsp_stats[12] = (int32_t)gGlink.unknown_opens;
    if (gGlink.unknown_opens && strncmp(native_adsp_text, "crash: ", 7)) note("open: ", gGlink.unknown_names);
    if (gGlink.version_agreed && native_adsp_stats[0] >= StReady && native_adsp_stats[0] < StGlink) stage(StGlink);
    if (up && native_adsp_stats[0] >= StGlink) stage(StChannel);
}
void service(uint32_t bits) {
    if (bits & kEvAop) qcom_qmp_step(&gQmp);
    if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
    if (bits & (kEvGlink | kEvSend)) {applyClients(); serviceGlink();}
}
// Runs events until done() holds or ms pass; returns done().
template <typename F> bool waitUntil(uint32_t ms, F done) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!done()) {
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return done();
        uint64_t left = 0;
        absolutetime_to_nanoseconds(deadline - now, &left);
        service(waitEvents((uint32_t)(left / 1000000) + 1));
    }
    return true;
}

// ---- client glue (DSP thread side) ----
void clientState(void *context, QcomGlinkChannel *, int up) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.state) c->client.state(c->context, up);
}
void clientReceive(void *context, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.receive) c->client.receive(c->context, data, length);
}
void applyClients() {
    if (!gGlinkStarted) return;
    const QcomGlinkClient glue = {clientState, clientReceive};
    IOLockLock(gClientLock);
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink) c.glink = qcom_glink_channel(&gGlink, c.name, c.intent_size, c.intent_count, c.storage, &glue, &c, c.initiator);
    }
    IOLockUnlock(gClientLock);
}
// The audio channel's send state, for the log: [0] sent, [1] deferred (no intent or FIFO room), [2] refused otherwise, [3] queued now,
// [4] intent asked (0/1), [5] valid remote intents, [6] the largest remote intent, [7] the last deferred length
void noteChannel(const ShengAdspChannel &c, int rc, uint32_t length) {
    if (strcmp(c.name, "adsp_apps")) return;
    if (rc == QcomGlinkOk) native_adsp_audio[0] = native_adsp_audio[0] + 1;
    else if (rc == QcomGlinkAgain) {native_adsp_audio[1] = native_adsp_audio[1] + 1; native_adsp_audio[7] = (int32_t)length;}
    else native_adsp_audio[2] = native_adsp_audio[2] + 1;
    native_adsp_audio[3] = (int32_t)c.count;
    native_adsp_audio[4] = c.glink->intent_asked;
    int32_t valid = 0, largest = 0;
    for (unsigned k = 0; k < QCOM_GLINK_MAX_REMOTE_INTENTS; ++k)
        if (c.glink->remote[k].valid) {++valid; if ((int32_t)c.glink->remote[k].size > largest) largest = (int32_t)c.glink->remote[k].size;}
    native_adsp_audio[5] = valid;
    native_adsp_audio[6] = largest;
}
void pumpSends() {
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
#ifdef THOR_ADSP_START
        if (thor_adsp_same(c.name, THOR_ADSP_PMIC_CHANNEL)) {   // the client gave up on it: no late read on the link
            IOLockLock(gClientLock);
            uint64_t age = 0;
            if (c.count) absolutetime_to_nanoseconds(mach_absolute_time() - c.queue[c.head].queued, &age);
            if (age >= THOR_ADSP_SEND_MS * 1000000ull) {c.head = (c.head + 1) % kQueue; c.count--;}
            IOLockUnlock(gClientLock);
        }
#endif
        if (!c.glink || !c.glink->up) continue;
        for (;;) {
            IOLockLock(gClientLock);
            if (!c.count) {IOLockUnlock(gClientLock); break;}
            Message *m = &c.queue[c.head];
            IOLockUnlock(gClientLock);
            // Only this thread takes messages off the queue, so m stays valid while the lock is dropped for the send.
            const int rc = qcom_glink_send(&gGlink, c.glink, m->data, m->length);
            noteChannel(c, rc, m->length);
            if (rc != QcomGlinkOk) break;
            IOLockLock(gClientLock);
            c.head = (c.head + 1) % kQueue;
            c.count--;
            IOLockUnlock(gClientLock);
        }
    }
}

// ---- the bring-up ----
bool gIrq;
bool attachIrqs() {
    if (!armcpu_spi_attach) return false;
    int rc = 0;
    for (unsigned tries = 0;; ++tries) {  // the GIC driver may not have started yet (as ButtonProbe found)
        rc = armcpu_spi_attach(32 + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 240) break;
        IOSleep(250);
    }
    if (rc) {fail(StDoorbells, rc); return false;}
#ifdef THOR_ADSP_START   // Thor polls its votes
    (void)rscIrq; (void)kSpiRsc;
#else
    if (armcpu_spi_attach(32 + kSpiRsc, false, rscIrq, nullptr, nullptr, nullptr)) native_adsp_stats[15] |= 0x80 << 16;
#endif
    const uint32_t enable[3] = {qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P),
                                qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP),
                                qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)};
    for (uint32_t id : enable) wr(gIpcc, QCOM_IPCC_RECV_ENABLE, id);
    gIrq = true;
    return true;
}

// The firmware comes from the device's own firmware partition ("modem:", read in place) or, with adsp-fw=DIR, from DIR/adsp.mbn
// and DIR/adsp_dtb.mbn on a mounted volume. Without the argument the partition is tried first, then the two directories files may be
// installed in. The UFS driver and the Data volume may not be up when this thread starts: a few tries with growing pauses (about two
// minutes in all), not a poll. source gets the source that opened ("modem:" or a directory).
int openPair(Image &dtb, Image &adsp, const char *source, char *path, size_t size) {
    const bool modem = !strcmp(source, "modem:");
    snprintf(path, size, modem ? "%sadsp_dtb" : "%s/adsp_dtb.mbn", source);
    int rc = openImage(dtb, path);
    if (rc) return rc;
    snprintf(path, size, modem ? "%sadsp" : "%s/adsp.mbn", source);
    if ((rc = openImage(adsp, path))) release(dtb);
    return rc;
}
int openFirmware(Image &dtb, Image &adsp, char *path, size_t size, const char *chosen) {
    static const uint32_t pauses[] = {1, 2, 4, 8, 16, 30, 30, 30};
    const char *sources[3] = {"modem:", "/private/var/firmware/qcom/sm8550/sheng", "/private/var/ngpu/fw"};
    const unsigned count = chosen ? 1 : 3;
    if (chosen) sources[0] = chosen;
    int rc = 0;
    for (unsigned i = 0;; ++i) {
        int first = 0;
        for (unsigned s = 0; s < count; ++s) {
            rc = openPair(dtb, adsp, sources[s], path, size);
            if (!rc) return 0;
            if (!s) first = rc;
            if (rc != ENOENT && rc != ENXIO && rc != EIO) return rc;  // found but unusable: no other source is tried
        }
        rc = first;  // the reason the first source failed is the one worth reporting
        if (i == sizeof pauses / sizeof pauses[0]) return rc;
        IOSleep(pauses[i] * 1000);
    }
}

#if THOR_ADSP_LOCK
#ifdef THOR_ADSP_START
void shutdownDsp(bool, bool) {native_thor_adsp[TA_SHUT] = native_thor_adsp[TA_SHUT] + 1;}   // counted only
#else
void shutdownDsp(bool, bool) {thorRefuse(THOR_ADSP_KIND_START, 0);}   // stopping the DSP resets this board
#endif
#else
void shutdownDsp(bool dtb, bool adsp) {
    if (adsp) scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0);
    if (dtb) scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0);
}
#endif

bool start() {
#if THOR_ADSP_LOCK
    thorRefuse(THOR_ADSP_KIND_START, 0);
    return false;
#endif
    char dir[80] = "";
    bool chosen = PE_parse_boot_argn("adsp-fw", dir, sizeof dir) && dir[0];
    if (gS9u) {strlcpy(dir, "modem:", sizeof dir); chosen = true;}   // audio3: the partition only, never a file on a volume
    char path[112];
    Image &dtb = gDtbImage, &adsp = gAdspImage;
    int rc = openFirmware(dtb, adsp, path, sizeof path, chosen ? dir : nullptr);
    if (rc) {note("fw: ", path); fail(StFirmware, rc); return false;}
    native_adsp_stats[7] = (int32_t)(adsp.size >> 10);
    stage(StFirmware);
    if (native_adsp_stats[3] > 0) {fail(StFirmware, -114); release(dtb); release(adsp); return false;}  // running already: left alone

    // Our SMP2P item, before the DSP starts (it looks for it at boot).
    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) {fail(StSmp2p, rc); release(dtb); release(adsp); return false;}
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(item(kItemOut, nullptr)), 0, kRemotePid);
    gStopEntry = qcom_smp2p_add_entry(&gP2p, "master-kernel");
    stage(StSmp2p);
    if (!attachIrqs()) {release(dtb); release(adsp); return false;}
    kickSmp2p();
    stage(StDoorbells);

    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), 0x400, kickAop, nullptr);
    for (int phase = 0; phase < 4 && qcom_qmp_step(&gQmp) > 0 && gQmp.state != QcomQmpOpen; ++phase)
        waitUntil(1000, [] {return qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0;});
    native_adsp_stats[5] = (native_adsp_stats[5] & ~0xff) | (gQmp.state & 0xff);
    if (gQmp.state != QcomQmpOpen) {fail(StLoadState, gQmp.state); release(dtb); release(adsp); return false;}
    qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: adsp, val: on}");
    if (!waitUntil(1000, [] {return qcom_qmp_step(&gQmp) == QcomQmpOpen;})) {
        qcom_qmp_abandon(&gQmp);
        fail(StLoadState, -60); release(dtb); release(adsp); return false;
    }
    stage(StLoadState);

    // A copy of the command database, held only while the levels are looked up (a static copy would sit in the kernel's __DATA).
    struct CmdDbCopy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(kCmdDbSize)); ~CmdDbCopy() {if (bytes) IOFreeData(bytes, kCmdDbSize);}} copy;
    uint8_t *const db = copy.bytes;
    uint32_t lcx = 0, lmx = 0;
    if (!db || !readCmdDb(db) || qcom_cmd_db_find(db, kCmdDbSize, "lcx.lvl", &gLcx) || qcom_cmd_db_find(db, kCmdDbSize, "lmx.lvl", &gLmx) ||
        qcom_rpmh_level_index(&gLcx, 0xffffffffu, &lcx) || qcom_rpmh_level_index(&gLmx, 0xffffffffu, &lmx)) {
        fail(StRails, -2); release(dtb); release(adsp); return false;
    }
    if ((rc = vote(lcx, lmx))) {fail(StRails, rc); release(dtb); release(adsp); return false;}
    stage(StRails);

    // The DSP's devicetree image first, as its own authenticated image, then the DSP image.
    if ((rc = authenticateHeader(dtb, kPasDtb, kDtbBase)) || (rc = loadSegments(dtb, kDtbBase, kDtbSize)) ||
        (rc = scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0)) ? 0 : -3)) {
        fail(StDtb, rc); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StDtb);
    if ((rc = authenticateHeader(adsp, kPasAdsp, kAdspBase)) || (rc = loadSegments(adsp, kAdspBase, gAdspBytes))) {
        fail(StLoaded, rc); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StLoaded);
    const uint64_t began = mach_absolute_time();
    if (!scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0))) {
        fail(StStarted, -3); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StStarted);
    const bool ready = waitUntil(5000, [] {return (gSlave & (kReady | kFatal)) != 0;});
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    native_adsp_stats[8] = (int32_t)(ns / 1000000);
    release(dtb);
    release(adsp);  // the metadata may go once the images are authenticated
    if (!ready || (gSlave & kFatal)) {
        readCrashReason();
        fail(StReady, ready ? -5 : -60);
        shutdownDsp(true, true);
        if (!gHandedOver) vote(0, 0);
        return false;
    }
    stage(StReady);
    return true;
}

bool startGlink() {
#if THOR_ADSP_LOCK
#ifndef THOR_ADSP_START
    return false;
#endif
#endif
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, nullptr), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf) {fail(StGlink, rc ? rc : -2); return false;}
#ifdef THOR_ADSP_START
    // Either item may be a boot stage's or the DSP's: judged as it is now, before the first store into it.
    uint32_t descSize = 0;
    desc = item(kItemGlinkDesc, &descSize); txf = item(kItemGlinkTx, &size);
    if (!desc || !txf || descSize < 32 || (reinterpret_cast<uintptr_t>(desc) & 7u) || (reinterpret_cast<uintptr_t>(txf) & 7u) ||
        size < THOR_ADSP_FIFO_MIN || size > THOR_ADSP_FIFO_MAX || (size & 7u)) {fail(StGlink, -THOR_ADSP_E_ITEM); return false;}
#endif
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    // Descriptor words: our FIFO's tail and head, then the DSP's FIFO's tail and head.
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    gGlinkStarted = true;
    applyClients();
    serviceGlink();
    return true;
}

// ---- audio3: the GPR question (DSP thread only) ----
constexpr uint32_t kGprPort = 0x2001, kGprPorts = 2, kGprEveryMs = 2000, kGprForMs = 120000;
ShengAdspChannel *gGpr;
volatile uint32_t gGprUp;
S9uAmpBox gAmpBox;   // audio4b: the one outstanding amplifier-step command (S9uAmp.h mailbox, host-tested with the real ar_parse)
uint32_t gGprSent[kGprPorts], gGprUpAt;
bool gprAnswered(unsigned i) {
    const uint32_t w = (uint32_t)native_s9u_adsp[20 + i];
    if (!(w >> 24)) return false;
    return i || (w >> 24) != 1 || (w & 0xffffff) == 1;   // the APM: until it reports ready (or answers otherwise)
}
void gprState(void *, int up) {
    __atomic_store_n(&gGprUp, up ? 1u : 0u, __ATOMIC_RELEASE);
    if (up && !native_s9u_adsp[28]) native_s9u_adsp[28] = (int32_t)s9uMs() + 1;
}
void gprReceive(void *, const uint8_t *data, uint32_t length) {
    GprPacket p = {};
    native_s9u_adsp[18] = native_s9u_adsp[18] + 1;
    // mic1a begin
    // mic1d: READ answers of the mic thread (tokens S9U_MIC_RTOK0..+0xffff) to its ring, metadata words only (S9uMic.h s9u_mic_post)
    if (!gpr_decode(data, length, &p) && p.dst_port == kGprPort && p.src_domain == GPR_DOMAIN_ADSP && s9u_mic_post(&s9u_mic_q, data, length)) return;
    // mic1a end
    // audio5a: answers to the amplifier step come from module ports too (WR_SHMEM 0x6001 write done, RD_SHMEM 0x6024 read done)
    if (!gpr_decode(data, length, &p) && p.dst_port == kGprPort && p.src_domain == GPR_DOMAIN_ADSP && p.token >= S9U_AMP_TOKEN0) {
        native_s9u_adsp[29] = (int32_t)p.opcode;
        (void)s9u_amp_box_post(&gAmpBox, data, length);
        return;
    }
    if (gpr_decode(data, length, &p) || p.dst_port != kGprPort || p.src_domain != GPR_DOMAIN_ADSP || p.src_port < 1 || p.src_port > kGprPorts) {
        native_s9u_adsp[19] = native_s9u_adsp[19] + 1;
        return;
    }
    native_s9u_adsp[29] = (int32_t)p.opcode;
    if (p.token >= S9U_AMP_TOKEN0) {   // audio4: an answer to the amplifier step's graph / PRM commands (S9uAmp.h tokens), not the question's
        (void)s9u_amp_box_post(&gAmpBox, data, length);
        return;
    }
    const unsigned i = p.src_port - 1;
    uint32_t kind = 3, status = 0, opcode = 0;
    if (p.opcode == GPR_OP_APM_SPF_STATE && p.payload_bytes >= 4) {
        kind = 1;
        status = (uint32_t)p.payload[0] | (uint32_t)p.payload[1] << 8 | (uint32_t)p.payload[2] << 16 | (uint32_t)p.payload[3] << 24;
    } else if (!gpr_basic_result(&p, &opcode, &status)) {
        kind = 2;
    }
    if (gprAnswered(i)) return;   // settled: the first settling answer is kept
    native_s9u_adsp[20 + i] = (int32_t)(kind << 24 | (status & 0xffffff));
    native_s9u_adsp[22 + i] = native_s9u_adsp[22 + i] + 1;
    native_s9u_adsp[24 + i] = (int32_t)s9uMs() + 1;
}
// One look: queries the ports still unanswered. Returns false once every port answered or the time is up.
bool gprTick() {
    if (!gGpr || !__atomic_load_n(&gGprUp, __ATOMIC_ACQUIRE)) return !gGprUpAt || s9uMs() - gGprUpAt < kGprForMs;
    const uint32_t now = s9uMs();
    if (!gGprUpAt) gGprUpAt = now ? now : 1;
    bool open = false;
    for (unsigned i = 0; i < kGprPorts; ++i) {
        if (gprAnswered(i)) continue;
        open = true;
        if (gGprSent[i] && now - gGprSent[i] < kGprEveryMs) continue;
        uint8_t b[GPR_HEADER_BYTES];
        const GprPacket q = {.dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS, .src_port = kGprPort, .dst_port = i + 1,
                             .token = (i + 1) << 16 | ((uint32_t)native_s9u_adsp[17] & 0xffff), .opcode = GPR_OP_APM_GET_SPF_STATE};
        const uint32_t n = gpr_encode(b, sizeof b, &q, nullptr, 0);
        if (n && !sheng_adsp_send(gGpr, b, n)) native_s9u_adsp[17] = native_s9u_adsp[17] + 1;
        else native_s9u_adsp[30] = native_s9u_adsp[30] + 1;
        gGprSent[i] = now ? now : 1;
    }
    return open && now - gGprUpAt < kGprForMs;
}
uint32_t uptimeS() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return (uint32_t)(ns / 1000000000ull);}
void ampStart();   // audio4: the amplifier step (below, with audio1/audio2's bus code)
// mic1a begin
void micStart();   // mic1a: the DMIC self-test thread (below, after ampStart)
// mic1a end
#ifdef THOR_ADSP_START
#include "ThorAdspRun.inc"
#endif
int outsideRun(unsigned index, uint64_t *base, uint64_t *end) {return arm_vm_outside_range(index, base, end) ? 1 : 0;}

void adspThread(void *arg, wait_result_t) {
#if THOR_ADSP_LOCK
    thorRefuse(THOR_ADSP_KIND_START, 0);
    return;
#endif
    thread_set_thread_name(current_thread(), "adsp");
    unsigned mode = 0;
    PE_parse_boot_argn("adsp", &mode, sizeof mode);
    if (gS9u) {
        const uint32_t at = (uint32_t)(uintptr_t)arg;
        native_s9u_adsp[0] = 2;
        while (uptimeS() < at) IOSleep(1000);
        native_s9u_adsp[1] = (int32_t)uptimeS();
        native_s9u_adsp[0] = 3;
        gS9uT0 = mach_absolute_time();
        mode = 2;
    }
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) || !mapWindow(gIpcc, kIpcc, 0x1000) ||
        !mapWindow(gAoss, kAoss, 0x1000) || !mapWindow(gRsc, kRscDrv, 0x10000)) {
        fail(StMapped, -12);
        if (gS9u) native_s9u_adsp[0] = -StMapped;
        return;
    }
    gSmem = {gSmemW.va, (uint32_t)kSmemSize};
    gLayout = qcom_rsc_layout(rd(gRsc, 0));
    stage(StMapped);
    survey();
    stage(StSurveyed);
    if (gS9u) {
        unsigned runs = 0;
        const uint32_t bad = s9u_adsp_mem_check(gPhysBase, gPhysSize, outsideRun, &runs);
        native_s9u_adsp[2] = (int32_t)bad;
        native_s9u_adsp[3] = (int32_t)runs;
        if (bad) {fail(14, (int)bad); native_s9u_adsp[0] = -14; return;}   // a carve-out the kernel may use: nothing is written
#if !THOR_ADSP_LOCK
        gAdspBytes = S9U_ADSP_SIZE;
#endif
    }
    if (mode < 2 || !start() || !startGlink()) {
        if (gS9u) native_s9u_adsp[0] = native_adsp_stats[0] < 0 ? native_adsp_stats[0] : -99;
        if (gS9u) native_s9u_adsp[31] = !strncmp(native_adsp_text, "crash: ", 7) ? 1 : !strncmp(native_adsp_text, "open: ", 6) ? 2 : 0;
        return;
    }
    if (gS9u) {
        native_s9u_adsp[0] = 4;
        // The GPR question: a look every second until every port answered, 120 s after the channel came up, or 300 s in all. Then the
        // thread goes on as adsp=2 does (answering doorbells and the router link), so the DSP is never left with an unread FIFO.
        uint64_t deadline;
        clock_interval_to_deadline(300, kSecondScale, &deadline);
        while (gprTick() && mach_absolute_time() < deadline) {
            bool pending = false;
            for (unsigned i = 0; i < gClientCount; ++i) pending |= gClients[i].count != 0;
            service(waitEvents(1000) | (pending ? kEvSend : 0));
        }
        native_s9u_adsp[0] = 5;
        native_s9u_adsp[31] = !strncmp(native_adsp_text, "crash: ", 7) ? 1 : !strncmp(native_adsp_text, "open: ", 6) ? 2 : 0;
        ampStart();   // audio4: its own thread; this one keeps answering the DSP (the step's GPR answers arrive here)
        // mic1a begin
        micStart();   // mic1a: its own thread; its GPR answers reach gAmpBox through this one (tokens >= S9U_AMP_TOKEN0)
        // mic1a end
    }
    // audio3: from here on as adsp=2.
    // From here on the thread only answers doorbells and client sends; with nothing pending it sleeps without a deadline, except while
    // a send waits for an intent or FIFO room (then it looks again every second).
    for (;;) {
        bool pending = false;
        for (unsigned i = 0; i < gClientCount; ++i) pending |= gClients[i].count != 0;
        service(waitEvents(pending ? 1000 : 3600u * 1000u) | (pending ? kEvSend : 0));
    }
}
}  // namespace

#ifdef THOR_ADSP_START
// thor-adsp=2, on ThorAdsp.cpp's thread right after its survey. Does not return once the DSP was released.
extern "C" void thor_adsp_bringup(int batt) {
    const uint32_t *const t = const_cast<const uint32_t *>(native_thor_adsp);
    int why = thor_adsp_survey_verdict((int)t[TA_STATE], t[TA_MEM], t[TA_SLAVE], t[TA_ITEMS], t[TA_QMP]);
    if (why) {
        thorNote(TA_GO, (uint32_t)-why);
        IOLog("[thor adsp] start refused by the survey: %d\n", why);
        return;
    }
    thorNote(TA_GO, 1);
    int step = StMapped, rc = -12;
    bool voted = false;
    if (mapWindow(gSmemW, kSmem, kSmemSize) && mapWindow(gMutex, kMutex, 0x1000) && mapWindow(gIpcc, kIpcc, 0x1000) && mapWindow(gAoss, kAoss, 0x1000) &&
        mapWindow(gRsc, kRscDrv, 0x10000)) {
        gSmem = {gSmemW.va, (uint32_t)kSmemSize};
        gLayout = qcom_rsc_layout(rd(gRsc, 0));
        survey();
        stage(StSurveyed);
        // The clients register before the DSP can open their channels.
        gClientLock = IOLockAlloc();
        if (gClientLock) sheng_qrtr_start_s9u();
        rc = -THOR_ADSP_E_CLIENT;
        if (gClientLock && gClientCount == 1 && (!batt || thor_battery_start(batt == THOR_BATT_PUBLISH))) rc = thorPrepare(gDtbImage, gAdspImage, voted, step);
    }
    if (rc) {
        fail(step, rc);
        thorBackOut(voted);
        release(gDtbImage); release(gAdspImage);
        IOLog("[thor adsp] not started: step %d error %d\n", step, rc);
        return;
    }
    if (thor_aud_start) thor_aud_start();   // its channel must exist before the DSP opens it; whatever becomes of it, the DSP starts
    rc = thorRelease(step);
    release(gDtbImage); release(gAdspImage);
    if (!rc && !startGlink()) {step = StGlink; rc = native_adsp_stats[1] ? native_adsp_stats[1] : -2;}
    if (rc) {
        __atomic_store_n(&gThorHold, true, __ATOMIC_RELEASE);
        fail(step, rc);
        readCrashReason();
        IOLog("[thor adsp] failed after the release: step %d error %d, everything left as it is\n", step, rc);
        thorWatch();
        return;
    }
    while (!gThorHold) {
        bool pending = false;
        IOLockLock(gClientLock);
        for (unsigned i = 0; i < gClientCount; ++i) pending |= gClients[i].count != 0;
        IOLockUnlock(gClientLock);
#ifdef THOR_ADSP_HOST_WATCH
        if (THOR_ADSP_HOST_WATCH()) return;
#endif
        service(waitEvents(pending ? 250 : 5000) | kEvSmp2p | (pending ? kEvSend : 0));
    }
    thorWatch();
}
#endif

extern "C" ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                                const ShengAdspClient *client, void *context) {
    if (!gClientLock || !name || !client || !intent_size || !intent_count || intent_count > QCOM_GLINK_MAX_LOCAL_INTENTS) return nullptr;
    uint8_t *storage = static_cast<uint8_t *>(IOMallocData((vm_size_t)intent_size * intent_count));
    Message *queue = static_cast<Message *>(IOMallocData(sizeof(Message) * kQueue));
    IOLockLock(gClientLock);
    ShengAdspChannel *c = gClientCount < kClients && storage && queue ? &gClients[gClientCount] : nullptr;
    if (c) {
        bzero(c, sizeof *c);
        strlcpy(c->name, name, sizeof c->name);
        c->intent_size = intent_size; c->intent_count = intent_count; c->initiator = initiator;
        c->client = *client; c->context = context; c->storage = storage; c->queue = queue;
        __atomic_store_n(&gClientCount, gClientCount + 1, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gClientLock);
    if (!c) {
        if (storage) IOFreeData(storage, (vm_size_t)intent_size * intent_count);
        if (queue) IOFreeData(queue, sizeof(Message) * kQueue);
        return nullptr;
    }
    wake(kEvSend);
    return c;
}

extern "C" int sheng_adsp_send(ShengAdspChannel *c, const void *data, uint32_t length) {
    if (!c || !data || !length) return -2;
    if (length > SHENG_ADSP_MAX_MESSAGE) return -1;
    IOLockLock(gClientLock);
    if (c->count == kQueue) {IOLockUnlock(gClientLock); return -1;}
#ifdef THOR_ADSP_START
    // After a failure nothing is queued; the battery manager's channel holds one message at a time, so late requests cannot pile up.
    if (__atomic_load_n(&gThorHold, __ATOMIC_ACQUIRE) || (c->count && thor_adsp_same(c->name, THOR_ADSP_PMIC_CHANNEL))) {IOLockUnlock(gClientLock); return -1;}
#endif
    Message &m = c->queue[(c->head + c->count) % kQueue];
    memcpy(m.data, data, length);
#if THOR_ADSP_LOCK
    if (!thor_adsp_send_ok(c->name, m.data, length)) {   // the queue's copy: the caller cannot change it after the check
        const uint32_t opcode = length >= 12 ? thor_adsp_le32(m.data + 8) : ~0u;
        IOLockUnlock(gClientLock);
        thorRefuse(THOR_ADSP_KIND_SEND, opcode);
        return THOR_ADSP_SEND_REFUSED;
    }
#endif
    m.length = length;
#ifdef THOR_ADSP_START
    m.queued = mach_absolute_time();
#endif
    c->count++;
    IOLockUnlock(gClientLock);
    wake(kEvSend);
    return 0;
}

// audio1 (B4b87, mac-gpu/audio1/NOTES.md section 2): s9aud=<s> (builtin 720) without s9adsp: the S9U audio state probe. 30 s after
// start it surveys SMEM for the ADSP (apps/ADSP partition, SMP2P items 443/429, GLINK 478, the slave-kernel bits, the global partition,
// the crash reason item): reads only. At uptime s (after the 600 s run and USB's 680) it reads TLMM 8/9/14/19/42 and the hub clocks,
// and only when the amplifier reset (42) and speaker_vdd (19) read high, the hub S AHB and core are voted (the keyboard cover driver),
// pins 8/9 are the I2C function or idle inputs and the SE6 RCG runs from XO, it votes the hub SE6 clock (GCC 0x52008 bit 16, as usb2
// votes QUP1 SE6), sets pins 8/9 to i2chub0_se6, checks the I2C firmware, sets 400 kHz if the engine has no timing, and reads DEVID,
// REVID and OTPID of the four CS35L45 (a 4-byte address write held, then a 4-byte read: no amplifier register is written). Afterwards
// the pins, the engine's interrupt enables and the vote are put back as read. Never: TLMM 42/19 writes, any amplifier write, boost,
// LPASS, IPCC, PAS/SCM. Row fields: S9uAudRo.h and BootLog.c ([s9u aud], [s9u audid]).
// native_s9u_aud: [0] stage (S9uAudRo.h), [1] uptime of the I2C step, [2] progress bits (1 read, 2 gate passed, 4 clock on, 8 firmware,
// 16 timing set by us, 32 pins switched by us, 64 voted by us, 128 put back), [3..7] TLMM 8 9 14 19 42 (cfg low 16 | io << 16),
// [8] vote before, [9] vote after, [10..12] CBCR hub S AHB / core / SE6, [13] SE6 RCG CFG, [14] SE6 FW_REVISION, [15] proto << 24 |
// CLK_CFG (bit 23: set by us), [16] SMEM bits (S9U_AUD_SM_*), [17] slave-kernel value (ffffffff none), [18] S9uAudRo dsp word,
// [19..22] DEVID per amplifier (ffffffff no answer), [23] REVID, [24] OTPID (first amplifier that answered), [25] answered mask,
// [26] last GENI error status | amplifier + 1 << 24, [27] uptime of the survey.
extern "C" {volatile uint32_t native_s9u_aud[28];}
// audio2 (B4b88, mac-gpu/audio2/NOTES.md section 2): with s9aup=1 (builtin) the I2C step no longer refuses on amplifier reset (42) or
// speaker_vdd (19) low. It runs S9uAudPw.h (host-tested): audio1's bus gate (hub voted, pins 8/9 idle or I2C, RCG on XO), the SE6
// engine up (vote, firmware, timing; pins untouched), then only when 19/42 are both undriven inputs reading low (the B4b87 state; both
// driven high = someone else powered them: no 19/42 write at all): 42 driven low, 19 driven high (speaker_vdd, a GPIO-enabled fixed
// regulator with no voltage of its own: no PMIC output changes), 20 ms, 19 must read high, 42 driven high, 2 ms, 42 must read high,
// pins 8/9 to I2C, per amplifier OTP_BOOT_DONE (IRQ1_EINT_4 bit 1), DEVID, GLOBAL_ENABLES and the error flags of IRQ1_EINT_1/18, on
// the first REVID, OTPID and 12 POR registers: reads only, no amplifier register written, GLOBAL_EN stays 0, no boost. Then always:
// pins 8/9, the engine and the vote back, 42 low, 1 ms, 42 as found, 19 low, 1 ms, 19 as found, read back. A refusal after power-up
// (NACK, DEVID, OTP, fault) runs the same power-down. native_s9u_audpw: [0] plan (0 off/ours, 1 on/not ours, <0 refused), [1] restore
// bits (S9U_AUDPW_RS_*, 0x80 = we powered up), [2..7] us after start + 1 of vdd on, reset released, OTP done, reads done, reset low,
// vdd off, [8..10] TLMM 19 42 14 after power-up, [11..13] after power-down (cfg | io << 16), [14..17] IRQ1_EINT_4 per amp, [18] OTP
// done mask, [19] GLOBAL_ENABLES or, [20] error bits or, [21..32] POR set (S9uAudPw.h s9u_audpw_por), [33] TLMM writes, [34] last
// (pin << 24 | reg << 16 | value).
extern "C" {volatile uint32_t native_s9u_audpw[35];}
extern "C" bool sm8550_gcc_update32(volatile uint32_t *, uint32_t, uint32_t) __attribute__((weak_import));
namespace {
struct AudMap {IOMemoryMap *map; volatile uint32_t *va;};
bool audMap(AudMap &m, uint64_t pa, uint64_t bytes) {
    IODeviceMemory *d = IODeviceMemory::withRange(pa, bytes);
    m.map = d ? d->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (d) d->release();
    m.va = m.map ? reinterpret_cast<volatile uint32_t *>(m.map->getVirtualAddress()) : nullptr;
    return m.va != nullptr;
}
void audUnmap(AudMap &m) {if (m.map) m.map->release(); m.map = nullptr; m.va = nullptr;}
uint32_t audUptime() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return (uint32_t)(ns / 1000000000ull);}
uint32_t audRd(void *ctx, uint32_t reg) {return static_cast<volatile uint32_t *>(ctx)[reg / 4];}
void audWr(void *ctx, uint32_t reg, uint32_t value) {static_cast<volatile uint32_t *>(ctx)[reg / 4] = value; __asm__ volatile("dsb sy" ::: "memory");}
bool audVote(volatile uint32_t *word, uint32_t clear, uint32_t set) {
    if (sm8550_gcc_update32) return sm8550_gcc_update32(word, clear, set);
    *word = (*word & ~clear) | set; __asm__ volatile("dsb sy" ::: "memory");
    return true;
}
// QcomDwc3.cpp i2cFinish (B4b82..B4b86 on QUP1 SE6): poll M_IRQ, feed the core, cancel and abort on its deadline.
bool audFinish(GeniI2c *bus, volatile uint32_t *se) {
    for (unsigned step = 0; step < 3; ++step) {
        for (unsigned i = 0; i < 2500; ++i) {
            const uint32_t status = se[GENI_M_IRQ_STATUS / 4];
            if (status) {
                if (status & GENI_M_TX_WATERMARK) se[GENI_TX_WATERMARK / 4] = 0;
                se[GENI_M_IRQ_CLEAR / 4] = status;
                const int result = geni_i2c_event(bus, status);
                if (result == GeniDone) return true;
                if (result == GeniFailed) return false;
            }
            IODelay(10);
        }
        if (geni_i2c_timeout(bus) != GeniPending) return false;
    }
    return false;
}
void audSurvey() {
    volatile uint32_t *s = native_s9u_aud;
    s[17] = 0xffffffffu;
    AudMap w = {};
    if (!audMap(w, S9U_AUD_SMEM, S9U_AUD_SMEM_SIZE)) {s[0] = (uint32_t)S9U_AUD_ST_MAP_SMEM; return;}
    const QcomSmem smem = {reinterpret_cast<volatile uint8_t *>(w.va), (uint32_t)S9U_AUD_SMEM_SIZE};
    QcomSmemPartition part, global;
    uint32_t bits = 0, at = 0, size = 0;
    if (!qcom_smem_partition(&smem, QCOM_SMEM_HOST_APPS, S9U_AUD_PID, &part)) {
        bits |= S9U_AUD_SM_PART;
        if (!qcom_smem_find(&smem, &part, S9U_AUD_ITEM_OUT, &at, &size)) bits |= S9U_AUD_SM_OUT;
        if (!qcom_smem_find(&smem, &part, S9U_AUD_ITEM_GLINK, &at, &size)) bits |= S9U_AUD_SM_GLINK;
        if (!qcom_smem_find(&smem, &part, S9U_AUD_ITEM_IN, &at, &size)) {
            bits |= S9U_AUD_SM_IN;
            QcomSmp2p view = {};
            view.in = reinterpret_cast<volatile uint32_t *>(reinterpret_cast<volatile uint8_t *>(w.va) + at);
            view.local_pid = 0; view.remote_pid = S9U_AUD_PID;
            const int index = qcom_smp2p_check_in(view.in, 0, S9U_AUD_PID) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
            if (index >= 0) s[17] = qcom_smp2p_in_value(&view, index);
        }
    }
    if (!qcom_smem_partition(&smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) {
        bits |= S9U_AUD_SM_GLOBAL;
        if (!qcom_smem_find(&smem, &global, S9U_AUD_ITEM_CRASH, &at, &size) && size && reinterpret_cast<volatile uint8_t *>(w.va)[at])
            bits |= S9U_AUD_SM_CRASH;
    }
    s[16] = bits;
    s[18] = (uint32_t)s9u_aud_dsp_word(bits, s[17] == 0xffffffffu ? -1 : (int64_t)s[17]);
    s[27] = audUptime();
    audUnmap(w);
}
// audio2: S9uAudPw.h callbacks. The bus part is audio1's I2C step split in open (vote, branch, firmware, timing), attach (pins 8/9)
// and close (pins first, then the engine's interrupt enables, then the vote), each recording audio1's progress bits.
struct AudBus {
    volatile uint32_t *tlmm, *vote, *cbSe6, *e;
    AudMap se;
    uint32_t cfg0, cfg1, mEn, seEn;
    uint32_t tlmmBytes, oob;   // audio4b: the TLMM map's size; accesses refused outside it (B4b90 read pin 128 through a 0x2b000 map)
    bool voted, votedNow, engine, pinsSet;
    GeniIo gio;
    GeniI2c bus;
};
uint32_t pwRd(void *ctx, unsigned pin, unsigned reg) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    if (!s9u_amp_tlmm_in(b.tlmmBytes, pin, reg)) {b.oob++; return 0xffffffffu;}
    return b.tlmm[(pin * 0x1000 + reg) / 4];
}
void pwWr(void *ctx, unsigned pin, unsigned reg, uint32_t value) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    if (!s9u_amp_tlmm_in(b.tlmmBytes, pin, reg)) {b.oob++; return;}
    b.tlmm[(pin * 0x1000 + reg) / 4] = value; __asm__ volatile("dsb sy" ::: "memory");
    native_s9u_audpw[33] += 1; native_s9u_audpw[34] = pin << 24 | reg << 16 | (value & 0xffffu);
}
void pwWait(void *, uint32_t us) {if (us >= 1000) IOSleep((us + 999) / 1000); else IODelay(us);}
uint32_t pwNow(void *) {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return (uint32_t)(ns / 1000ull);}
int pwOpen(void *ctx) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    volatile uint32_t *s = native_s9u_aud;
    if (b.voted) {
        if (!audVote(b.vote, 0, S9U_AUD_VOTE_SE6)) return S9U_AUD_ST_CLOCK;
        b.votedNow = true; s[2] |= 64;
    }
    bool on = false;
    for (unsigned i = 0; i < 1000 && !on; ++i) {on = s9u_aud_branch_on(*b.cbSe6); if (!on) IODelay(10);}
    s[12] = *b.cbSe6;
    if (!on) return S9U_AUD_ST_CLOCK;
    s[2] |= 4;
    if (!audMap(b.se, S9U_AUD_SE6, S9U_AUD_SE_SIZE)) return S9U_AUD_ST_MAP_SE;
    volatile uint32_t *e = b.e = b.se.va;
    s[14] = e[GENI_FW_REVISION / 4];
    if (!s9u_aud_se_i2c(s[14])) return S9U_AUD_ST_FW;
    s[2] |= 8;
    b.mEn = e[GENI_M_IRQ_EN / 4]; b.seEn = e[GENI_SE_IRQ_EN / 4]; b.engine = true;
    uint32_t clk = e[GENI_CLK_CFG / 4];
    if (!(clk & 1u) || !e[GENI_SCL_COUNTERS / 4]) {   // 400 kHz from 19.2 MHz (S9uPogoProbe.cpp setupBus, i2c-qcom-geni.c), as audio1
        e[0x28 / 4] = e[0x28 / 4] | 0x7fu; e[0xe30 / 4] = e[0xe30 / 4] | 0xfu; e[0x24 / 4] = 0x7fu; e[0x20 / 4] = 1u; e[0xe18 / 4] = 0;
        e[0x7c / 4] = 0; e[GENI_CLK_CFG / 4] = 2u << 4 | 1u; e[GENI_SCL_COUNTERS / 4] = 5u << 20 | 11u << 10 | 22u;
        __asm__ volatile("dsb sy" ::: "memory");
        clk = e[GENI_CLK_CFG / 4] | 1u << 23; s[2] |= 16;
    }
    s[15] = ((s[14] >> 8) & 0xffu) << 24 | (clk & 0xffffffu);
    b.gio = {audRd, audWr, const_cast<uint32_t *>(e)};
    return 0;
}
int pwAttach(void *ctx) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    if ((b.cfg0 & 0x3ffu) != S9U_AUD_CFG_I2C || (b.cfg1 & 0x3ffu) != S9U_AUD_CFG_I2C) {
        b.tlmm[S9U_AUD_PIN_SDA * 0x1000 / 4] = S9U_AUD_CFG_I2C; b.tlmm[S9U_AUD_PIN_SCL * 0x1000 / 4] = S9U_AUD_CFG_I2C;
        __asm__ volatile("dsb sy" ::: "memory");
        b.pinsSet = true; native_s9u_aud[2] |= 32;
    }
    uint32_t config = 0;
    if (geni_i2c_prepare(&b.bus, &b.gio, (uint8_t)S9U_AUD_AMP0, &config)) {native_s9u_aud[26] = config; return S9U_AUD_ST_PREPARE;}
    return 0;
}
int pwRead(void *ctx, unsigned amp, uint32_t reg, uint32_t *value) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    uint32_t config = 0;
    if (geni_i2c_prepare(&b.bus, &b.gio, (uint8_t)(S9U_AUD_AMP0 + amp), &config)) {native_s9u_aud[26] = config; return -1;}
    uint8_t addr[4];
    s9u_aud_addr(reg, addr);
    if (geni_i2c_start_read_bytes(&b.bus, addr, 4, 4) || !audFinish(&b.bus, b.e)) {native_s9u_aud[26] = b.bus.error_status | (amp + 1) << 24; return -1;}
    *value = s9u_aud_be32(b.bus.rx);
    return 0;
}
void pwClose(void *ctx) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    if (b.pinsSet) {
        b.tlmm[S9U_AUD_PIN_SDA * 0x1000 / 4] = b.cfg0; b.tlmm[S9U_AUD_PIN_SCL * 0x1000 / 4] = b.cfg1; __asm__ volatile("dsb sy" ::: "memory");
    }
    if (b.engine) {b.e[GENI_M_IRQ_CLEAR / 4] = 0xffffffffu; b.e[GENI_M_IRQ_EN / 4] = b.mEn; b.e[GENI_SE_IRQ_EN / 4] = b.seEn; __asm__ volatile("dsb sy" ::: "memory");}
    if (b.votedNow && (*b.vote & S9U_AUD_VOTE_SE6)) audVote(b.vote, S9U_AUD_VOTE_SE6, 0);
    native_s9u_aud[9] = *b.vote;
    native_s9u_aud[2] |= 128;
}
void audI2c() {
    volatile uint32_t *s = native_s9u_aud;
    s[1] = audUptime();
    AudMap gcc = {}, tlmm = {};
    if (!audMap(gcc, 0x100000, 0x80000)) {s[0] = (uint32_t)S9U_AUD_ST_MAP_GCC; return;}
    if (!audMap(tlmm, 0xf100000, 0x2b000)) {audUnmap(gcc); s[0] = (uint32_t)S9U_AUD_ST_MAP_TLMM; return;}
    static const unsigned kPins[5] = {S9U_AUD_PIN_SDA, S9U_AUD_PIN_SCL, S9U_AUD_PIN_IRQ, S9U_AUD_PIN_VDD, S9U_AUD_PIN_RESET};
    uint32_t cfg[5], io[5];
    for (unsigned i = 0; i < 5; ++i) {
        cfg[i] = tlmm.va[kPins[i] * 0x1000 / 4]; io[i] = tlmm.va[(kPins[i] * 0x1000 + 4) / 4];
        s[3 + i] = s9u_aud_pin_word(cfg[i], io[i]);
    }
    volatile uint32_t *vote = gcc.va + S9U_AUD_VOTE / 4, *cbSe6 = gcc.va + S9U_AUD_HALT_SE6 / 4;
    const uint32_t vote0 = *vote;
    s[8] = vote0; s[9] = vote0;
    s[10] = gcc.va[S9U_AUD_HALT_SAHB / 4]; s[11] = gcc.va[S9U_AUD_HALT_CORE / 4]; s[12] = *cbSe6; s[13] = gcc.va[(S9U_AUD_RCG + 4) / 4];
    s[2] |= 1;
    int st = s9u_audpw_busgate(vote0, cfg[0], io[0], cfg[1], io[1]);
    if (!st && !s9u_aud_rcg_xo(s[13])) st = S9U_AUD_ST_RCG;
    if (st) {s[0] = (uint32_t)st; audUnmap(tlmm); audUnmap(gcc); return;}
    s[2] |= 2;
    unsigned allow = 0;
    PE_parse_boot_argn("s9aup", &allow, sizeof allow);
    AudBus b = {};
    b.tlmm = tlmm.va; b.vote = gcc.va + S9U_AUD_VOTE / 4; b.cbSe6 = gcc.va + S9U_AUD_HALT_SE6 / 4; b.tlmmBytes = 0x2b000;
    b.cfg0 = cfg[0]; b.cfg1 = cfg[1]; b.voted = !(vote0 & S9U_AUD_VOTE_SE6);
    S9uAudPwOps ops = {&b, pwRd, pwWr, pwWait, pwNow, pwOpen, pwAttach, pwRead, pwClose};
    S9uAudPwRes r = {};
    for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) r.id[a] = 0xffffffffu;
    s9u_audpw_run(&ops, &r, allow != 0);
    volatile uint32_t *p = native_s9u_audpw;
    p[0] = (uint32_t)r.plan; p[1] = r.rs;
    for (unsigned i = 0; i < 6; ++i) p[2 + i] = r.t[i];
    for (unsigned i = 0; i < 3; ++i) {p[8 + i] = r.p1[i]; p[11 + i] = r.p2[i];}
    for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {p[14 + a] = r.e4[a]; s[19 + a] = r.id[a];}
    p[18] = r.ob; p[19] = r.ge; p[20] = r.er;
    for (unsigned i = 0; i < S9U_AUDPW_NPOR; ++i) p[21 + i] = r.por[i];
    s[23] = r.rev; s[24] = r.otp; s[25] = r.ans;
    s[0] = (uint32_t)r.st;
    audUnmap(b.se); audUnmap(tlmm); audUnmap(gcc);
}
void audThread(void *arg, wait_result_t) {
    const uint32_t at = (uint32_t)(uintptr_t)arg;
    IOSleep(30000);
    audSurvey();
    if ((int32_t)native_s9u_aud[0] < 0) {thread_terminate(current_thread()); return;}
    native_s9u_aud[0] = S9U_AUD_ST_SURVEYED;
    while (audUptime() < at) IOSleep(1000);
    native_s9u_aud[0] = S9U_AUD_ST_GATE;
    audI2c();
    thread_terminate(current_thread());
}
void s9u_aud_start() {
    unsigned at = 0;
    if (!PE_parse_boot_argn("s9aud", &at, sizeof at) || !at || native_s9u_aud[0]) return;
    native_s9u_aud[0] = S9U_AUD_ST_STARTED;
    thread_t thread = nullptr;
    if (kernel_thread_start(audThread, reinterpret_cast<void *>((uintptr_t)at), &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
// audio4 (B4b90, mac-gpu/audio4/NOTES.md section 2): s9amp=1 (builtin) with s9adsp: once the GPR question is over and the APM said ready,
// the CS35L45 digital-silence power-on of S9uAmp.h (power-up as B4b88, mainline patch, Ubuntu idle set, PRIMARY_MI2S device subgraph
// with no sample source, GLOBAL_EN 30 s under per-second fault checks, teardown, power-down). A 4-byte register write is 8 bytes on
// the wire (address then value, big-endian). Graph / PRM commands go out on the GPR channel with tokens from 0x40000 and are answered
// through gprReceive's mailbox (1 s each). native_s9u_amp: [0] stage (S9uAmp.h S9U_AMP_ST_*), [1] reached, [2] uptime at the start,
// [3] writes, [4] failed, [5] readback mismatches, [6] last mismatch (amp << 24 | reg), [7] its value, [8] refused by the table,
// [9] PRM request | release << 8 status, [10] PRM refused | voted << 1, [11] graph status nibbles (open cfg prepare start stop close),
// [12..14] pad toggles BCLK, WS, data (127 | 128 << 16), [15] GLOBAL_EN mask, [16] PLL lock mask, [17..19] error bits EINT_1 / EINT_18
// / EINT_3 or, [20] hold samples, [21] seconds held, [22] us from start to GLOBAL_EN, [23] us enabled, [24] fault (amp + 1 | kind << 8),
// [25] restore bits, [26..29] IRQ1_STS_3 per amp, [30..33] IRQ1_EINT_1 per amp, [34..37] TLMM 126..129 as found, [38..41] after,
// audio4b: [42] level (s9amp value: 2 DSP only, 3 full) | TLMM accesses refused by the bounds check << 8, [43] packets the mailbox took (tokens >= 0x40000), [44] of them unparsable.
}  // namespace
// audio5b (B4b97, level 6 = s9amp=6, mac-gpu/audio5b/NOTES.md): [165] tst (passes done | pass << 4 | step << 8), [166] async WRITEs
// sent, [167] done, [168] refused / bad status, [169] queue-empty moments, [170..173] non-zero frames per amp, [174] mailbox WRITE_DONE
// answers seen; per pass p (base 175 + 54 p): +0 / +1 onset L / R, +2 / +3 E L / R, +4 / +5 limit L / R, +6 latency, +7 / +8 BATTMON
// slot 0 / 1, +9 / +10 drained 0 / 1, +11 / +12 residue 0 / 1, +13 / +14 floor rms L / R, +15 / +16 floor peak L / R, +17..26 segment
// core rms ([w][c] = 2w + c), +27..36 peaks, +37..48 Goertzel x16 ([s][c][f] = 6s + 3c + f, f 500 / 1000 / 2000 Hz), +49..53 0.
extern "C" {volatile uint32_t native_s9u_amp[283];}
extern "C" {extern volatile uint32_t native_s9u_micsv[20]; extern volatile uint32_t native_s9u_play[192];}   // mic2k: defined below
namespace {
int ampWrite(void *ctx, unsigned amp, uint32_t reg, uint32_t value) {
    AudBus &b = *static_cast<AudBus *>(ctx);
    uint32_t config = 0;
    if (geni_i2c_prepare(&b.bus, &b.gio, (uint8_t)(S9U_AUD_AMP0 + amp), &config)) {native_s9u_aud[26] = config; return -1;}
    uint8_t w[8];
    s9u_aud_addr(reg, w); s9u_aud_addr(value, w + 4);
    if (geni_i2c_start_write_bytes(&b.bus, w, 8) || !audFinish(&b.bus, b.e)) {native_s9u_aud[26] = b.bus.error_status | (amp + 1) << 24; return -1;}
    return 0;
}
// audio5b: a tone WRITE queued without waiting; its WRITE_DONE reaches gAmpBox's counters (tokens >= S9U_TONE_TOKEN0)
int ampSend(void *, const uint8_t *packet, uint32_t length) {
    if (!gGpr || length < GPR_HEADER_BYTES || !__atomic_load_n(&gGprUp, __ATOMIC_ACQUIRE)) return -1;
    return sheng_adsp_send(gGpr, packet, length) ? -1 : 0;
}
// mic2i (B4b152, PLAN-B4b152.md 2): the play engine and the microphone thread both send commands through gAmpBox, which holds one
// armed token. gAmpCmdLock makes arm, send and wait one step; the answer's fields are copied out inside it (snap). The PRM core vote is
// shared (S9uAudShare.h). Asynchronous WRITE / READ (ampSend) do not take the lock (sheng_adsp_send serves concurrent senders since B4b99).
IOLock *gAmpCmdLock;   // allocated by sheng_adsp_probe before any thread
S9uShare gShare;
uint32_t gAmpCmdWaitMs;   // the longest wait for the lock
S9uShareMap gShareMap;   // mic2k (mac-gpu/mic2/k/RECON.md): the low buffer's one DSP mapping, shared by the play engine and the microphone
// mic2k: kern.s9u_micsv's [s9u micmap] row. [8] microphone MEM_MAPs, [9] the last one's DSP status | answered here << 8 | no answer << 9,
// [10] its holders before it (1 play engine, 2 microphone), [11] the play engine's state then (native_s9u_play[1]: 0 cold, 1 hot, < 0
// fault), [12] play engine MEM_MAPs, [13] the last one's status word, [14] answered here, [15] unbalanced UNMAPs, [16] sent, [18] holders now;
// [17] (micServe) the last session's mapst
void ampMapNote(int mk, uint32_t c, bool own, int rc, uint32_t st, uint32_t held0) {
    volatile uint32_t *v = native_s9u_micsv;
    const uint32_t w = (st & 0xffu) | (own ? 0x100u : 0u) | (rc ? 0x200u : 0u);
    if (mk == 1 && c == S9U_SHARE_MIC) {v[8] = v[8] + 1; v[9] = w; v[10] = held0; v[11] = native_s9u_play[1];}
    else if (mk == 1) {v[12] = v[12] + 1; v[13] = w;}
    v[14] = gShareMap.sup; v[15] = gShareMap.unb; v[16] = gShareMap.sent; v[18] = gShareMap.held;
}
int ampCommandOne(const uint8_t *packet, uint32_t length, uint32_t *status) {
    if (!gGpr || length < GPR_HEADER_BYTES || !__atomic_load_n(&gGprUp, __ATOMIC_ACQUIRE)) return -1;
    const uint32_t token = (uint32_t)packet[16] | (uint32_t)packet[17] << 8 | (uint32_t)packet[18] << 16 | (uint32_t)packet[19] << 24;
    s9u_amp_box_arm(&gAmpBox, token);
    if (sheng_adsp_send(gGpr, packet, length)) return -1;
    for (unsigned ms = 0; ms < 1000; ++ms) {
        if (s9u_amp_box_done(&gAmpBox, token, status)) {*status &= 0xffu; return 0;}
        IOSleep(1);
    }
    return -1;
}
int ampCommandSnap(const uint8_t *packet, uint32_t length, uint32_t *status, uint32_t snap[5]) {   // mic2i
    if (!gAmpCmdLock || length < GPR_HEADER_BYTES) return -1;
    const uint64_t t0 = mach_absolute_time();
    IOLockLock(gAmpCmdLock);
    uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    if (ns / 1000000ull > gAmpCmdWaitMs) gAmpCmdWaitMs = (uint32_t)(ns / 1000000ull);
    uint32_t c = 0, mc = 0, mh = 0;
    const int k = s9u_share_kind(packet, length, &c);
    const int mk = s9u_share_map_kind(packet, length, &mc);   // mic2k: MEM_MAP / MEM_UNMAP (S9uAudShare.h)
    const uint32_t held0 = gShareMap.held;
    int rc = 0;
    const bool own = s9u_share_skip(&gShare, k, c) || s9u_share_map_skip(&gShareMap, mk, mc, packet, &mh);   // answered here
    if (own) {*status = 0; if (mk == 1) gAmpBox.handle = mh;}   // mic2k: the play engine reads the handle from the box (S9uAmp.h graphs5)
    else {
        rc = ampCommandOne(packet, length, status); s9u_share_done(&gShare, k, c, !rc && !*status);
        s9u_share_map_done(&gShareMap, mk, mc, packet, !rc && !*status, gAmpBox.handle);   // mic2k
    }
    if (mk) ampMapNote(mk, mc, own, rc, *status, held0);   // mic2k
    if (snap) {
        snap[0] = own ? mh : gAmpBox.handle; snap[1] = own ? 0u : gAmpBox.bytes; snap[2] = own ? 0u : gAmpBox.offset;
        snap[3] = own ? 0u : gAmpBox.opc; snap[4] = own ? 0u : gAmpBox.w[4];
    }
    IOLockUnlock(gAmpCmdLock);
    return rc;
}
int ampCommand(void *, const uint8_t *packet, uint32_t length, uint32_t, uint32_t *status) {
    return ampCommandSnap(packet, length, status, nullptr);
}
// audio4b: the TLMM map covers every pin S9uAmp.h touches (B4b90 mapped 0x2b000 = pins 0..42 and faulted reading pin 128).
static_assert(S9U_AMP_TLMM_BYTES >= 130 * 0x1000, "TLMM map must reach pin 129");
// audio5a (level 5): the DSP's audio streams in pass-through (upstream AudioProbe.cpp setupSmmu: the bypass bank the storage and touch
// drivers share; S9U DT q6apm dais iommus 0x1001 mask 0x80 and 0x1061) and the 64 KiB low buffer at 0xd0000000 (board.toml keeps it out
// of the VM for the audio driver; Linux lists it as System RAM, nothing of macOS owns it), mapped write-combined (normal non-cacheable),
// handed to the DSP as address | stream index 1 << 32 (upstream setupBuffer). [76] = streams mapped (bits 0..2) | error << 8.
constexpr uint16_t kAmpStreams[3] = {0x1001, 0x1081, 0x1061};
constexpr uint64_t kAmpLow = 0xd0000000ULL, kAmpSmmu = 0x15000000ULL, kAmpSmmuBytes = 0xd0000ULL;
uint32_t ampSmmuRd(void *c, unsigned off) {return static_cast<volatile uint32_t *>(c)[off / 4];}
void ampSmmuWr(void *c, unsigned off, uint32_t v) {static_cast<volatile uint32_t *>(c)[off / 4] = v; __asm__ volatile("dsb sy" ::: "memory");}
uint32_t ampSmmu() {
    AudMap smmu = {};
    if (!audMap(smmu, kAmpSmmu, kAmpSmmuBytes)) return 0x100;
    struct smmu_io io = {const_cast<uint32_t *>(smmu.va), ampSmmuRd, ampSmmuWr};
    uint32_t result = 0;
    {
        AppsSmmuLock guard;
        if (!guard.ready()) {audUnmap(smmu); return 0x200;}
        for (unsigned i = 0; i < 3; ++i) {
            struct smmu_plan plan = smmu_plan_bypass(&io, kAmpStreams[i], kAmpLow, S9U_AMP_SHM_BYTES);
            const char *e = plan.error ? plan.error : smmu_configure_bypass(&io, &plan, kAmpStreams[i]);
            if (!e) result |= 1u << i;
            else if (!(result >> 8)) result |= (0x10u + i) << 8;
        }
    }
    audUnmap(smmu);
    return result;
}
void ampRun(uint32_t level) {
    volatile uint32_t *m = native_s9u_amp;
    m[2] = audUptime();
    AudMap gcc = {}, tlmm = {};
    if (!audMap(gcc, 0x100000, 0x80000)) {m[0] = (uint32_t)S9U_AUD_ST_MAP_GCC; return;}
    if (!audMap(tlmm, 0xf100000, S9U_AMP_TLMM_BYTES)) {audUnmap(gcc); m[0] = (uint32_t)S9U_AUD_ST_MAP_TLMM; return;}
    const uint32_t cfg0 = tlmm.va[S9U_AUD_PIN_SDA * 0x1000 / 4], io0 = tlmm.va[(S9U_AUD_PIN_SDA * 0x1000 + 4) / 4];
    const uint32_t cfg1 = tlmm.va[S9U_AUD_PIN_SCL * 0x1000 / 4], io1 = tlmm.va[(S9U_AUD_PIN_SCL * 0x1000 + 4) / 4];
    const uint32_t vote0 = gcc.va[S9U_AUD_VOTE / 4];
    native_s9u_aud[8] = vote0; native_s9u_aud[13] = gcc.va[(S9U_AUD_RCG + 4) / 4];
    int st = level == S9U_AMP_LV_DSP ? 0 : s9u_audpw_busgate(vote0, cfg0, io0, cfg1, io1);   // level 2 never opens the bus
    if (!st && level != S9U_AMP_LV_DSP && !s9u_aud_rcg_xo(native_s9u_aud[13])) st = S9U_AUD_ST_RCG;
    if (st) {m[0] = (uint32_t)st; audUnmap(tlmm); audUnmap(gcc); return;}
    AudBus b = {};
    b.tlmm = tlmm.va; b.vote = gcc.va + S9U_AUD_VOTE / 4; b.cbSe6 = gcc.va + S9U_AUD_HALT_SE6 / 4; b.tlmmBytes = S9U_AMP_TLMM_BYTES;
    b.cfg0 = cfg0; b.cfg1 = cfg1; b.voted = !(vote0 & S9U_AUD_VOTE_SE6);
    const S9uAudPwOps pw = {&b, pwRd, pwWr, pwWait, pwNow, pwOpen, pwAttach, pwRead, pwClose};
    IOMemoryMap *low = nullptr;
    uint8_t *shm = nullptr;
    if (level == S9U_AMP_LV_MON || level == S9U_AMP_LV_TONE) {   // audio5a: no pass-through for stream 0x1001 or no buffer = no shm: S9uAmp.h stops with -62, nothing done
        m[76] = ampSmmu();
        IODeviceMemory *d = (m[76] & 1u) ? IODeviceMemory::withRange(kAmpLow, S9U_AMP_SHM_BYTES) : nullptr;
        low = d ? d->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
        if (d) d->release();
        shm = low ? reinterpret_cast<uint8_t *>(low->getVirtualAddress()) : nullptr;
    }
    const S9uAmpOps ops = {&pw, ampWrite, ampCommand, S9U_AMP_HOLD_S, S9U_AMP_TLMM_BYTES, level, shm, kAmpLow | 1ull << 32,
                           shm ? S9U_AMP_SHM_BYTES : 0u, shm ? &gAmpBox : nullptr, ampSend};
    S9uAmpRes r = {};
    static uint8_t pk[GPR_MAX_PACKET];
    s9u_amp_run(&ops, &r, pk, sizeof pk);
    m[1] = (uint32_t)r.reached; m[3] = r.writes; m[4] = r.wfail; m[5] = r.mism; m[6] = r.mreg; m[7] = r.mval; m[8] = r.notallowed;
    m[9] = r.prm; m[10] = r.prmbad | r.voted << 1; m[11] = r.graph; m[12] = r.bck; m[13] = r.ws; m[14] = r.data; m[15] = r.en; m[16] = r.lock;
    m[17] = r.err1; m[18] = r.err18; m[19] = r.eint3; m[20] = r.samples; m[21] = r.held; m[22] = r.t_en; m[23] = r.t_on; m[24] = r.fault;
    m[25] = r.rs;
    for (unsigned i = 0; i < 4; ++i) {m[26 + i] = r.sts3[i]; m[30 + i] = r.e1[i]; m[34 + i] = r.i2s0[i]; m[38 + i] = r.i2s2[i];}
    volatile uint32_t *p = native_s9u_audpw;   // audio2's rows carry the power step (B4b88's fields)
    p[0] = (uint32_t)r.pw.plan; p[1] = r.pw.rs;
    for (unsigned i = 0; i < 6; ++i) p[2 + i] = r.pw.t[i];
    for (unsigned i = 0; i < 3; ++i) {p[8 + i] = r.pw.p1[i]; p[11 + i] = r.pw.p2[i];}
    for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {p[14 + a] = r.pw.e4[a]; native_s9u_aud[19 + a] = r.pw.id[a];}
    p[18] = r.pw.ob; p[19] = r.pw.ge; p[20] = r.pw.er;
    m[0] = (uint32_t)r.st;
    m[42] = level | b.oob << 8; m[43] = gAmpBox.seen; m[44] = gAmpBox.bad;
    // audio4c: level 3a's state read: [45..48] IRQ1_EINT_18 per amp, [49..52] REFCLK_INPUT per amp, [53] sweep reads, [54] sweep
    // mismatches, [55] GLOBAL_EN read 1 mask.
    for (unsigned i = 0; i < 4; ++i) {m[45 + i] = r.e18[i]; m[49 + i] = r.refclk[i];}
    m[53] = r.swreads; m[54] = r.swmism; m[55] = r.ge;
    // audio4d (B4b93, level 3): [56] failed graph step | status << 8, [57..59] pad changes after prepare before start (126, 129,
    // 127 | 128 << 16), [60] us from GLOBAL_EN 1 to all four locked, [61] hold samples passed (bit s = sample s + 1), [62] EINT_1 error
    // bits cleared before the enable, [63] EINT_1 status bits after that clear, [64] EINT_1 status bits seen after GLOBAL_EN.
    m[56] = r.gfail; m[57] = r.pre[0]; m[58] = r.pre[1]; m[59] = r.pre[2]; m[60] = r.t_lock; m[61] = r.okmask;
    m[62] = r.e1clr; m[63] = r.e1pre; m[64] = r.e1st;
    // audio5a (level 5): [65] map handle, [66] map | unmap status << 8, [67..69] playback / TX device / capture graph nibbles, [70]
    // subgraphs opened | started << 4, [71] WRITEs ok | refused << 16, [72] READs ok | refused << 16, [73] BATTMON channel (| amp << 8 on
    // a miss), [74] limit trip (amp + 1 | channel << 4 | peak << 8), [75] amps with monitors still on, [76] SMMU (above); per amp [77..80]
    // BATTMON mean, [81..84] channel 1 mean in that window, [85..88] BATTMON spread, [89..92] VMON rms, [93..96] VMON peak, [97..100]
    // IMON rms, [101..104] IMON peak.
    m[65] = r.maph; m[66] = r.mapst; m[67] = r.g5[0]; m[68] = r.g5[1]; m[69] = r.g5[2]; m[70] = r.sgo | r.sgs << 4;
    m[71] = r.wrok | r.wrbad << 16; m[72] = r.rdok | r.rdbad << 16; m[73] = r.bch; m[74] = r.lim; m[75] = r.monon;
    for (unsigned i = 0; i < 4; ++i) {m[77 + i] = (uint32_t)r.bm[i]; m[81 + i] = (uint32_t)r.bn[i]; m[85 + i] = r.bsp[i]; m[89 + i] = r.vr[i];
        m[93 + i] = r.vp[i]; m[97 + i] = r.ir[i]; m[101 + i] = r.ip[i];}
    // audio5a2 (B4b95): the READ attempts and the answer path. [105] working attempt (f none) | tried << 4; per attempt A0..A3
    // [106..109] kind (1 READ_DONE, 2 another answer, 3 another opcode with our token, 4 no answer, 6 its setup refused), [110..113]
    // status, [114..117] wait us, [118..121] data_size, [122..125] payload word 5, [126..129] word 8, [130..133] word 9, [134..137]
    // payload bytes; [138] last monitor READ answer opcode, [139] its source port, [140] last WRITE answer opcode, [141] its source
    // port, [142] its wait us, [143] monitor READs, [144] short ones, [145] failing monitor READ (kind | status << 8, 7 = too few frames).
    m[105] = r.ra;
    for (unsigned i = 0; i < 4; ++i) {m[106 + i] = r.rk[i]; m[110 + i] = r.rst[i]; m[114 + i] = r.rus[i]; m[118 + i] = r.rn[i];
        m[122 + i] = r.rw5[i]; m[126 + i] = r.rw8[i]; m[130 + i] = r.rw9[i]; m[134 + i] = r.rpb[i];}
    m[138] = r.rop; m[139] = r.rsp; m[140] = r.wop; m[141] = r.wsp; m[142] = r.wus; m[143] = r.rtot; m[144] = r.rshort; m[145] = r.rx;
    // audio5a3 (B4b96): [146] trip window (1 / 2 BATTMON blocks, 3 drain, 4 / 5 VMON blocks) | READ index << 8 | (amp + 1) << 24,
    // [147] frame index in the window, [148] that READ's data_size, [149..152] frames f-2..f+1 (ch0 | ch1 << 16); per amp [153..156]
    // drained frames, [157..160] last BATTMON-like frame + 1 in the drain, [161..164] residue frames | odd frames << 16.
    m[146] = r.tw; m[147] = r.tf; m[148] = r.tn;
    for (unsigned i = 0; i < 4; ++i) {m[149 + i] = r.ts[i]; m[153 + i] = r.dd[i]; m[157 + i] = r.dl[i]; m[161 + i] = r.dr[i];}
    // audio5b (level 6): the tone record (layout above native_s9u_amp)
    m[165] = r.tst; m[166] = r.tws; m[167] = r.twd; m[168] = r.twbad; m[169] = r.tun; m[174] = gAmpBox.wdn;
    for (unsigned i = 0; i < 4; ++i) m[170 + i] = r.tnza[i];
    for (unsigned ps = 0; ps < 2; ++ps) {
        volatile uint32_t *q = m + 175 + 54 * ps;
        q[0] = r.tp[ps].on[0]; q[1] = r.tp[ps].on[1]; q[2] = r.tp[ps].e[0]; q[3] = r.tp[ps].e[1]; q[4] = r.tp[ps].lim[0]; q[5] = r.tp[ps].lim[1];
        q[6] = r.tp[ps].lat; q[7] = (uint32_t)r.tp[ps].bm[0]; q[8] = (uint32_t)r.tp[ps].bm[1]; q[9] = r.tp[ps].dd[0]; q[10] = r.tp[ps].dd[1];
        q[11] = r.tp[ps].dl[0]; q[12] = r.tp[ps].dl[1]; q[13] = r.tp[ps].fr[0]; q[14] = r.tp[ps].fr[1]; q[15] = r.tp[ps].fp[0]; q[16] = r.tp[ps].fp[1];
        for (unsigned i = 0; i < 10; ++i) {q[17 + i] = r.tp[ps].rms[i]; q[27 + i] = r.tp[ps].pk[i];}
        for (unsigned i = 0; i < 12; ++i) q[37 + i] = r.tp[ps].g[i];
    }
    if (low) low->release();
    audUnmap(b.se); audUnmap(tlmm); audUnmap(gcc);
}
void ampThread(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9amp");
    ampRun((uint32_t)(uintptr_t)arg);
    thread_terminate(current_thread());
}
}  // namespace
namespace {
void ampStart() {
    unsigned level = 0;
    if (!PE_parse_boot_argn("s9amp", &level, sizeof level) || !level || native_s9u_amp[0]) return;
    unsigned play = 0;   // audio6b: with s9play=1 the resident engine owns the amplifiers and the I2C bus: no one-shot step
    if (PE_parse_boot_argn("s9play", &play, sizeof play) && play) {native_s9u_amp[0] = (uint32_t)S9U_AMP_ST_LEVEL; return;}
    native_s9u_amp[2] = audUptime(); native_s9u_amp[42] = level;
    if (level != S9U_AMP_LV_DSP && level != S9U_AMP_LV_FULL && level != S9U_AMP_LV_CFG && level != S9U_AMP_LV_MON && level != S9U_AMP_LV_TONE) {
        native_s9u_amp[0] = (uint32_t)S9U_AMP_ST_LEVEL; return;
    }
    // Only with the APM ready (port 1 answered SPF state 1): the graph needs it, and nothing is touched otherwise. Level 3a (4) sends
    // no DSP command, so it does not depend on the APM (audio4c: one variable per round).
    if (level != S9U_AMP_LV_CFG && (uint32_t)native_s9u_adsp[20] != (1u << 24 | 1u)) {native_s9u_amp[0] = (uint32_t)S9U_AMP_ST_NO_DSP; return;}
    native_s9u_amp[0] = 1;   // started (overwritten by the result)
    thread_t thread = nullptr;
    if (kernel_thread_start(ampThread, reinterpret_cast<void *>((uintptr_t)level), &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else native_s9u_amp[0] = (uint32_t)S9U_AMP_ST_NO_DSP;
}
}  // namespace
// mic1a begin
// mic1a (B4b132, s9mic=<level>, mac-gpu/mic1/NOTES.md section 11): the internal DMIC self-test (S9uMic.h). Its own thread at uptime
// s9aus + 60 s once the APM is ready; refused (st -2) when the amplifier step or the playback engine owns the mailbox and the low
// buffer. Record: sysctl kern.s9u_mic only (aggregate sums; no sample leaves S9uMic.h's slot).
extern "C" {volatile int32_t native_s9u_mic[4];}   // [0] st, [1] level, [2] uptime at start, [3] uptime at the end
extern "C" {extern volatile uint32_t native_s9u_play[192];}   // defined below (audio6b)
extern "C" {extern volatile int32_t native_audio_stats[16];}   // mic1d: AudioProbe.cpp (its stage; 0 = audio= absent, never started)
// mic2a (B4b137, s9mic=3, mac-gpu/mic1/NOTES.md 17): after the self-test the s9mic thread serves the HAL's input (S9uMic.h s9u_mic_serve).
// The input ring, the request bit and the timeline belong to the s9aus back end (below); these three are defined after it.
extern "C" int s9u_aus_in_want(void);                                       // mic2a: 1 while the HAL asks for input (want bit 1)
extern "C" int s9u_aus_in_ring(int open, int16_t **ring, uint32_t *frames, volatile uint64_t **written);   // mic2a: host-checked only
extern "C" uint64_t s9u_aus_now_frames(void);                               // mic2a: frames on the service timeline
extern "C" {extern volatile uint32_t native_audio_inhost[4];}   // mic2a: ShengAudioService.cpp (host-checked opens, map / start refusals, last refusal)
extern "C" void s9u_aus_in_counts(uint32_t c[7]);   // mic2a: below; ain[0..3] (host starts / stops, ring opens / refusals), hal misses / behind min / max
extern "C" void s9u_aus_hal_counts(uint32_t h[36]);   // mic2b: below; the plug-in's Microphone counters, the service's counters, failing Microphone property reads
extern "C" {volatile uint32_t native_s9u_micsv[20];}   // mic2k: 8 -> 20 ([8..18] the micmap row)   // mic2a: [0] serve state (1 waiting, 2 capturing, 3 stopping), [1] sessions, [2] ends, [3] last st
namespace {
struct MicIo {AudMap va, lpi;};
struct MicPm {AudMap spmi, obs; int apid; uint32_t l10addr;};   // mic1c: spmi core / observer, L10B APID, ldob10 cmd-db address
MicPm gMicPm;   // mic1c: one test per boot, its thread only
// mic1c: one L10B byte through EE 0's observer channel (the read path of S9uUsbRo.h / BootReset.c; nothing written but the command word)
int micPmic(void *c, uint32_t reg, uint32_t *v) {
    (void)c; MicPm *io = &gMicPm;
    uint8_t b = 0;
    if (!io->obs.va || io->apid < 0 || s9u_usb_obs_read(io->obs.va, io->apid, (uint8_t)reg, &b, 100000)) return -1;
    *v = b;
    return 0;
}
// mic1c: the ldob10 RPMh vote through active TCS 2 of the apps RSC, as AudioProbe.cpp micRail votes ldob15 (TCS 2 shared with the USB
// rails, under AppsSmmuLock). On: mode HPM (7), 1800 mV, enable 1 (the DT's fixed 1.8 V and initial-mode; qcom-rpmh-regulator.c order);
// off: enable 0 (regulator_disable). No other value is sent.
#if 0   // mic1d: the ldob10 vote and its RPMh write path are compiled out (L10B read only, NOTES 15.1)
int micRail(void *c, int on) {
    (void)c; MicPm *io = &gMicPm;
    if (!io->l10addr || !gRsc.va) return -2;
    AppsSmmuLock tcsOwner;
    auto send = [&](uint32_t address, uint32_t value) {
        QcomRpmhWrite writes[16];
        const unsigned n = qcom_rpmh_active_request(&gLayout, 2, &address, &value, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
        IOSleep(2);
        const unsigned m = qcom_rpmh_finish(&gLayout, 2, writes, 16);
        for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
        return n != 0;
    };
    bool ok = true;
    if (on) {
        ok = send(io->l10addr + 8, S9U_MIC_L10_MODE) && ok;
        ok = send(io->l10addr, S9U_MIC_L10_MV) && ok;
        ok = send(io->l10addr + 4, 1) && ok;
    } else {
        ok = send(io->l10addr + 4, 0) && ok;
    }
    return ok ? 0 : -1;
}
#endif   // mic1d
// mic1e: the ldob10 vote again, unconditionally (NOTES 16.2): mic1c's path (active TCS 2 of the apps RSC under AppsSmmuLock, shared
// with the USB / keyboard / video rails), each request waited for. On: mode HPM 7, 1800 mV, enable 1 (qcom-rpmh-regulator.c order);
// off: enable 0. A request is done when the TCS's IRQ_STATUS bit is set and its CMD_STATUS has ISSUED (bit 8) and COMPL (bit 16)
// (rpmh-rsc.c :93-94, tcs_tx_done; CMD_STATUS at +0x40 in the version 3 layout, :192), 20 ms at most (ThermalProbe ddrpin's wait).
int micRail(void *c, int on, S9uMicRl *o) {   // mic1e
    (void)c; MicPm *io = &gMicPm;   // mic1e
    if (!io->l10addr) return -1;   // mic1e
    if (!gRsc.va || ((rd(gRsc, 0) >> 16) & 0xff) < 3) return -2;   // mic1e: CMD_STATUS at 0x40 only from RSC version 3
    AppsSmmuLock tcsOwner;   // mic1e
    if (!tcsOwner.ready()) return -3;   // mic1e
    const uint32_t base = kRscTcs + gLayout.tcs_stride * 2u, bit = 1u << 2;   // mic1e: TCS 2
    const uint32_t addr[3] = {io->l10addr + 8, io->l10addr, io->l10addr + 4}, val[3] = {S9U_MIC_L10_MODE, S9U_MIC_L10_MV, 1};   // mic1e
    const unsigned first = on ? 0u : 2u, count = on ? 3u : 1u;   // mic1e
    o->n = count;   // mic1e
    for (unsigned k = 0; k < count; ++k) {   // mic1e
        const uint32_t a = addr[first + k], v = on ? val[first + k] : 0u;   // mic1e
        if (!(rd(gRsc, base + gLayout.status) & 1u) || rd(gRsc, base + gLayout.control) || rd(gRsc, base + gLayout.cmd_enable)) return -4;   // mic1e: idle
        QcomRpmhWrite writes[16];   // mic1e
        const unsigned n = qcom_rpmh_active_request(&gLayout, 2, &a, &v, 1, writes, 16);   // mic1e
        if (!n) return -5;   // mic1e
        for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);   // mic1e
        o->sent++;   // mic1e
        uint32_t us = 0, st = 0;   // mic1e
        bool irq = false;   // mic1e
        for (; us < 20000; us += 100) {   // mic1e
            st = rd(gRsc, base + 0x40);   // mic1e: CMD_STATUS of command 0
            irq = (rd(gRsc, kRscTcs + gLayout.irq_status) & bit) != 0;   // mic1e
            if (irq && (st & 0x10100u) == 0x10100u) break;   // mic1e
            IODelay(100);   // mic1e
        }   // mic1e
        o->st[k] = st; o->us[k] = us; if (irq) o->irq |= 1u << k;   // mic1e
        const unsigned m = qcom_rpmh_finish(&gLayout, 2, writes, 16);   // mic1e: the TCS back to idle whatever happened
        for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);   // mic1e
        if (us >= 20000) return (st & 0x10100u) == 0x10100u || !irq ? -6 : -7;   // mic1e
        if ((st & 0x10100u) != 0x10100u) return -7;   // mic1e
    }   // mic1e
    return 0;   // mic1e
}   // mic1e
uint32_t micVaRd(void *c, uint32_t off) {return static_cast<MicIo *>(c)->va.va[off / 4];}
void micVaWr(void *c, uint32_t off, uint32_t v) {static_cast<MicIo *>(c)->va.va[off / 4] = v; __asm__ volatile("dsb sy" ::: "memory");}
uint32_t micLpiRd(void *c, uint32_t off) {return static_cast<MicIo *>(c)->lpi.va[off / 4];}
void micLpiWr(void *c, uint32_t off, uint32_t v) {static_cast<MicIo *>(c)->lpi.va[off / 4] = v; __asm__ volatile("dsb sy" ::: "memory");}
int micCmd(void *, const uint8_t *pk, uint32_t n, S9uMicAns *a) {
    uint32_t st = 0xff, x[5] = {0, 0, 0, 0, 0};
    if (ampCommandSnap(pk, n, &st, x)) return -1;   // mic2i: the box fields copied under the command lock (the play engine shares it)
    a->st = st; a->handle = x[0]; a->bytes = x[1]; a->off = x[2];
    a->op = x[3]; a->w4 = x[4];   // mic1b: the answer's opcode and payload word 4 (metadata, no sample)
    return 0;
}
// mic2i: the SMMU bypass for the low buffer once per boot. The play engine's (playSetup) when it ran; else our own, kept: SMR / S2CR are
// not rewritten while a stream may run (bit 31 = taken from the play engine, bit 30 = kept from an earlier call)
uint32_t gMicSmmu;
uint32_t micSmmu() {
    const uint32_t ps = native_s9u_play[39];
    if (native_s9u_play[0] == 3u && (ps & 1u) && !(ps >> 8 & 0xffu)) return ps | 0x80000000u;
    if ((gMicSmmu & 1u) && !(gMicSmmu >> 8 & 0xffu)) return gMicSmmu | 0x40000000u;
    return gMicSmmu = ampSmmu();
}
void micWait(void *, uint32_t us) {pwWait(nullptr, us);}
uint32_t micNow(void *) {return pwNow(nullptr);}
int micSend(void *, const uint8_t *pk, uint32_t n) {return ampSend(nullptr, pk, n);}   // mic1d: READs queued without waiting (answers: gprReceive -> s9u_mic_q)
S9uMicRes gMicRes;
struct sysctl_oid gMicOid;
int micSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    constexpr size_t kCap = 2048;
    char *b = static_cast<char *>(IOMalloc(kCap));
    if (!b) return ENOMEM;
    const S9uMicRes *r = &gMicRes;
    const int32_t st = __atomic_load_n(&native_s9u_mic[0], __ATOMIC_ACQUIRE);
    int n = AP_SN(b, kCap, "[s9u mic] v1 st=%d lv=%d up=%d end=%d smmu=%x prm=%x/%x/%x rel=%x/%x/%x id=%08x map=%x/%x sg=%x/%x gfail=%x wr=%u na=%u nh=%u rb=%u pinrb=%x snz=%x\n",
                 st, native_s9u_mic[1], native_s9u_mic[2], native_s9u_mic[3], r->smmu, r->prm[0], r->prm[1], r->prm[2], r->rel[0], r->rel[1], r->rel[2],
                 r->id, r->maph, r->mapst, r->sgo, r->sgs, r->gfail, r->writes, r->notallowed, r->nohold, r->rbbad, r->pinrb, r->slotnz);
    if (st >= S9U_MIC_ST_L1_DONE || st < 0) {
        if (n > 0 && (size_t)n < kCap - 256)
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micg] v1 g=%x/%x/%x/%x/%x/%x/%x/%x/%x/%x/%x/%x t=%u/%u/%u/%u\n", r->g[0], r->g[1], r->g[2], r->g[3], r->g[4],
                       r->g[5], r->g[6], r->g[7], r->g[8], r->g[9], r->g[10], r->g[11], r->t[0], r->t[1], r->t[2], r->t[3]);
        if (n > 0 && (size_t)n < kCap - 256)
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micpin] v1 c6=%x/%x c7=%x/%x c8=%x c9=%x c12=%x c13=%x c17=%x c18=%x\n", r->pin[0][0], r->pin[0][1], r->pin[1][0],
                       r->pin[1][1], r->pin[2][0], r->pin[3][0], r->pin[4][0], r->pin[5][0], r->pin[6][0], r->pin[7][0]);
        for (unsigned i = 0; i < S9U_MIC_NREG && n > 0 && (size_t)n < kCap - 64; ++i)
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micr] v1 reg=%03x init=%x rb=%x\n", (uint32_t)s9u_mic_allow[i].reg, r->init[i], r->rb[i]);
    }
    if (st == S9U_MIC_ST_L2_DONE || st < 0)
        for (unsigned k = 0; k < S9U_MIC_NPH && n > 0 && (size_t)n < kCap - 320; ++k) {
            const S9uMicPh *p = &r->ph[k];
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micp] v1 k=%u rd=%u sh=%u bad=%u n=%u hn=%u s=%lld/%lld q=%llu/%llu xy=%lld nz=%u/%u pk=%u/%u hnz=%u/%u hpk=%u/%u\n",
                       k, p->reads, p->shortr, p->bad, p->n, p->hn, (long long)p->sum[0], (long long)p->sum[1], (unsigned long long)p->sq[0],
                       (unsigned long long)p->sq[1], (long long)p->xy, p->nz[0], p->nz[1], p->pk[0], p->pk[1], p->hnz[0], p->hnz[1], p->hpk[0], p->hpk[1]);
        }
    if (st == S9U_MIC_ST_L2_DONE || st < 0)   // mic1b: how each phase's READs ended (counts and the first answer's opcode, size, word 5, status)
        for (unsigned k = 0; k < S9U_MIC_NPH && n > 0 && (size_t)n < kCap - 160; ++k) {   // mic1b
            const S9uMicPh *p = &r->ph[k];   // mic1b
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micq] v1 k=%u zb=%u big=%u odd=%u stn=%u fop=%x fw4=%x fw5=%x fst=%x fset=%u\n", k, p->zb, p->big, p->odd,   // mic1b
                       p->stn, p->fop, p->fw4, p->fw5, p->fst, p->fset);   // mic1b
        }   // mic1b
    const int e = n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
    IOFree(b, kCap);
    return e;
}
// mic1c: kern.s9u_micd, the variants, L10B and the VA register differences from Linux's recording (register metadata; ch0 sums only).
// Every row is printed (cap 16 KiB, 361 difference rows at most); the last row counts them, so a cut would show.
struct sysctl_oid gMicdOid;
int micdSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    constexpr size_t kCap = 16384;
    char *b = static_cast<char *>(IOMalloc(kCap));
    if (!b) return ENOMEM;
    const S9uMicRes *r = &gMicRes;
    const int32_t st = __atomic_load_n(&native_s9u_mic[0], __ATOMIC_ACQUIRE);
    int n = AP_SN(b, kCap, "[s9u micc] v1 st=%d win=%d run=%x skip=%x nd=%u l10=%u l10a=%x apid=%x voted=%u on=%x off=%x pin=%x/%x lx=%x/%x vrb=%x/%x/%x/%x/%x\n",
                 st, r->vwin, r->vrun, r->vskip, r->nd, r->l10st, r->l10addr, r->l10apid, r->voted, r->railon, r->railoff, r->pinv0[0], r->pinv0[1],
                 r->pinlx[0], r->pinlx[1], r->vrb[0], r->vrb[1], r->vrb[2], r->vrb[3], r->vrb[4]);
    unsigned rows = 0;
    if (st == S9U_MIC_ST_L2_DONE || st < 0 || st == S9U_MIC_ST_L1_DONE) {
        for (unsigned k = 0; k < 4 && n > 0 && (size_t)n < kCap - 128; ++k)
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micl] v1 k=%u b=%08x/%08x\n", k, r->l10[k][0], r->l10[k][1]);
        for (unsigned k = 4; k < S9U_MIC_NL10 && n > 0 && (size_t)n < kCap - 128; ++k)   // mic1e: k 2 after the vote, 3 E3 off, 4 E3 on
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micl] v1 k=%u b=%08x/%08x\n", k, r->l10[k][0], r->l10[k][1]);   // mic1e
        for (unsigned v = 0; v < S9U_MIC_NV && n > 0 && (size_t)n < kCap - 256; ++v) {
            const S9uMicPh *p = &r->vph[v];
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micv] v1 v=%u rd=%u sh=%u bad=%u n=%u s=%lld q=%llu nz=%u pk=%u hnz=%u hpk=%u zb=%u stn=%u\n", v, p->reads,
                       p->shortr, p->bad, p->n, (long long)p->sum[0], (unsigned long long)p->sq[0], p->nz[0], p->pk[0], p->hnz[0], p->hpk[0], p->zb, p->stn);
        }
        for (unsigned i = 0; i < S9U_MIC_NVA && n > 0 && (size_t)n < kCap - 96; ++i)
            if (r->vaall[i] != s9u_mic_lx[i]) {
                n += AP_SN(b + n, kCap - (size_t)n, "[s9u micd] v1 reg=%03x o=%x l=%x\n", 4u * i, r->vaall[i], (uint32_t)s9u_mic_lx[i]);
                ++rows;
            }
    }
    // mic1d: the READ path (first READ_DONE's eight payload words against the address sent, answers away / per variant) and graph steps 12..17
    if (n > 0 && (size_t)n < kCap - 512) {
        n += AP_SN(b + n, kCap - (size_t)n, "[s9u micx] v1 set=%u tok=%x sent=%x/%x w=%x/%x/%x/%x/%x/%x/%x/%x rs=%u rd=%u dr=%u qd=%u qb=%u aud=%x vcfg=%u g=%x/%x/%x/%x/%x/%x\n",
                   r->x1set, r->x1tok, r->x1sent[0], r->x1sent[1], r->x1[0], r->x1[1], r->x1[2], r->x1[3], r->x1[4], r->x1[5], r->x1[6], r->x1[7], r->rsent,
                   r->rdone, r->drained, r->qdrop, r->qbad, r->aud, r->vcfg, r->g[12], r->g[13], r->g[14], r->g[15], r->g[16], r->g[17]);
        for (unsigned v = 0; v < S9U_MIC_NV && n > 0 && (size_t)n < kCap - 160; ++v)
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micw] v1 v=%u away=%u nz8=%u b8=%u anz=%u to=%u big=%u odd=%u fop=%x fw4=%x fst=%x\n", v, r->vph[v].away,
                       r->vph[v].nz8, r->vph[v].b8, r->vph[v].anz, r->vph[v].to, r->vph[v].big, r->vph[v].odd, r->vph[v].fop, r->vph[v].fw4, r->vph[v].fst);
    }
    for (unsigned k = 0; k < S9U_MIC_NRL && n > 0 && (size_t)n < kCap - 200; ++k)   // mic1e: ldob10 requests (0 vote, 1 E3 off, 2 E3 on, 3 withdrawal)
        n += AP_SN(b + n, kCap - (size_t)n, "[s9u micrl] v1 k=%u rc=%d sent=%u n=%u st=%x/%x/%x us=%u/%u/%u irq=%x addr=%x voted=%u\n", k, r->rl[k].rc, r->rl[k].sent,   // mic1e
                   r->rl[k].n, r->rl[k].st[0], r->rl[k].st[1], r->rl[k].st[2], r->rl[k].us[0], r->rl[k].us[1], r->rl[k].us[2], r->rl[k].irq, r->l10addr, r->voted);   // mic1e
    if (n > 0 && (size_t)n < kCap - 64) n += AP_SN(b + n, kCap - (size_t)n, "[s9u micdend] v1 rows=%u nd=%u\n", rows, r->nd);
    const int e = n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
    IOFree(b, kCap);
    return e;
}
void micRun(uint32_t level) {
    MicIo io = {};
    S9uMicRes *r = &gMicRes;
    r->aud = (uint32_t)native_audio_stats[0] | (native_s9u_amp[0] ? 0x80000000u : 0u);   // mic1d: the two other openers of 0x4003 (AudioProbe audio=,
    if (r->aud) {r->st = S9U_MIC_ST_BUSY; return;}   // mic1d: ampRun s9amp=; NOTES 15.3) never ran in this boot, else nothing (read only)
    if (!audMap(io.va, S9U_MIC_VA, S9U_MIC_VA_BYTES) || !audMap(io.lpi, S9U_MIC_LPI, S9U_MIC_LPI_BYTES)) {   // maps only: no access before the votes
        audUnmap(io.va); audUnmap(io.lpi); r->st = S9U_MIC_ST_MAPIO; return;
    }
    r->smmu = micSmmu();   // mic2i
    // mic1c: L10B read path (SPMI core map, then the observer up to its APID) and the ldob10 address from a copy of cmd-db; read only
    MicPm &pm = gMicPm; pm = {}; pm.apid = -1;
    if (audMap(pm.spmi, S9U_USB_SPMI_CORE, S9U_USB_SPMI_CORE_SIZE)) {
        pm.apid = s9u_usb_find_apid(pm.spmi.va, S9U_MIC_PMIC_PPID);
        if (pm.apid >= 0 && !audMap(pm.obs, S9U_USB_SPMI_OBS, ((uint64_t)0x20 * (uint64_t)(pm.apid + 1) + 0xfff) & ~0xfffull)) pm.apid = -1;
    }
    r->l10apid = (uint32_t)pm.apid;
    {
        struct CmdDbCopy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(kCmdDbSize)); ~CmdDbCopy() {if (bytes) IOFreeData(bytes, kCmdDbSize);}} copy;
        QcomRpmhResource res;
        if (copy.bytes && readCmdDb(copy.bytes) && !qcom_cmd_db_find(copy.bytes, kCmdDbSize, "ldob10", &res)) pm.l10addr = res.address;
        r->l10addr = pm.l10addr;
    }
    IODeviceMemory *d = (r->smmu & 1u) ? IODeviceMemory::withRange(kAmpLow, S9U_AMP_SHM_BYTES) : nullptr;
    IOMemoryMap *low = d ? d->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
    if (d) d->release();
    uint8_t *shm = low ? reinterpret_cast<uint8_t *>(low->getVirtualAddress()) : nullptr;
    const S9uMicOps ops = {&io, micVaRd, micVaWr, micLpiRd, micLpiWr, micCmd, micWait, micNow, shm, kAmpLow | 1ull << 32,
                           shm ? (uint32_t)S9U_AMP_SHM_BYTES : 0u, level};
    static uint8_t pk[GPR_MAX_PACKET];
#if 0   // mic1d
    s9u_mic_pm.pmic = micPmic; s9u_mic_pm.rail = micRail;   // mic1c: L10B read and vote
#else   // mic1d: L10B read only, READs through micSend
    s9u_mic_pm.pmic = micPmic; s9u_mic_pm.send = micSend;
#endif   // mic1d
    s9u_mic_pm.rail = micRail;   // mic1e: the ldob10 vote (unconditional at level 2; withdrawn in the teardown)
    s9u_mic_run(&ops, r, pk, sizeof pk);   // the teardown (votes, pins, registers, slot zeroed) runs inside, whatever the outcome
    if (low) low->release();
    audUnmap(io.lpi); audUnmap(io.va);
    audUnmap(gMicPm.obs); audUnmap(gMicPm.spmi);   // mic1c
}
int micSvWant(void *) {return s9u_aus_in_want();}   // mic2a
int micSvRing(void *, int open, S9uMicRing *g) {   // mic2a: the ring only through the back end's host check
    int16_t *ring = nullptr; uint32_t frames = 0; volatile uint64_t *written = nullptr;
    if (!open) {(void)s9u_aus_in_ring(0, &ring, &frames, &written); return 0;}
    if (s9u_aus_in_ring(1, &ring, &frames, &written) || !ring || !frames || !written) return -1;
    g->ring = ring; g->frames = frames; g->written = written;
    return 0;
}
uint64_t micSvClock(void *) {return s9u_aus_now_frames();}   // mic2a
S9uMicSv gMicSv;   // mic2a: served sessions, aggregate only
uint32_t gMicServe;   // mic2a: 1 with s9mic=3 (set by micStart)
// mic2a: one served session per HAL input request; maps and hooks as micRun; the hardware only between the request and its end
void micServe() {
    MicIo io = {};
    S9uMicRes *r = &gMicRes;
    r->aud = (uint32_t)native_audio_stats[0] | (native_s9u_amp[0] ? 0x80000000u : 0u);
    if (r->aud) {gMicSv.busy++; return;}   // mic2i: the play engine runs beside (S9uAudShare.h, gAmpCmdLock, own stream 0x4004 and area)
    if (!audMap(io.va, S9U_MIC_VA, S9U_MIC_VA_BYTES) || !audMap(io.lpi, S9U_MIC_LPI, S9U_MIC_LPI_BYTES)) {audUnmap(io.va); audUnmap(io.lpi); gMicSv.ringfail++; return;}
    r->smmu = micSmmu();   // mic2i
    MicPm &pm = gMicPm;   // the ldob10 address found by the self-test stays
    IODeviceMemory *d = (r->smmu & 1u) ? IODeviceMemory::withRange(kAmpLow, S9U_AMP_SHM_BYTES) : nullptr;
    IOMemoryMap *low = d ? d->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
    if (d) d->release();
    uint8_t *shm = low ? reinterpret_cast<uint8_t *>(low->getVirtualAddress()) : nullptr;
    const S9uMicOps ops = {&io, micVaRd, micVaWr, micLpiRd, micLpiWr, micCmd, micWait, micNow, shm, kAmpLow | 1ull << 32,
                           shm ? (uint32_t)S9U_AMP_SHM_BYTES : 0u, (uint32_t)S9U_MIC_LV_CAP};
    static uint8_t pk[GPR_MAX_PACKET];
    s9u_mic_pm.pmic = pm.apid >= 0 ? micPmic : nullptr; s9u_mic_pm.send = micSend; s9u_mic_pm.rail = micRail;
    s9u_mic_pm.want = micSvWant; s9u_mic_pm.ring = micSvRing; s9u_mic_pm.clock = micSvClock;
    __atomic_store_n(&native_s9u_micsv[0], 2u, __ATOMIC_RELEASE);
    const int32_t ps0 = (int32_t)native_s9u_play[1];   // mic2i: the play engine's state (playRecord) at the start and the end
    const bool hot = native_s9u_play[0] == 3u && ps0 == (int32_t)S9U_PLAY_ST_HOT;
    (void)s9u_mic_serve(&ops, r, pk, sizeof pk, &gMicSv);   // the teardown, the ring zeroed and closed run inside whatever the outcome
    const bool done = gMicSv.st == (uint32_t)S9U_MIC_ST_SV_DONE, mapf = gMicSv.st == (uint32_t)S9U_MIC_ST_MAP;
    if (hot) {gMicSv.hot++; gMicSv.hotok += done ? 1u : 0u; gMicSv.maphot += mapf ? 1u : 0u;} else {gMicSv.cold++; gMicSv.coldok += done ? 1u : 0u;}
    gMicSv.mapf += mapf ? 1u : 0u;
    if ((int32_t)native_s9u_play[1] < 0 && ps0 >= 0) gMicSv.pf++;
    native_s9u_micsv[4] = gShare.sup; native_s9u_micsv[5] = gShare.unb; native_s9u_micsv[6] = gShare.held | gShare.max << 8 | gShare.sent << 16;
    native_s9u_micsv[7] = gAmpCmdWaitMs;
    native_s9u_micsv[17] = r->mapst;   // mic2k: the last session's map status (MAP's DSP status, 0xfe no answer; | UNMAP's << 8)
    native_s9u_micsv[1] = gMicSv.sessions; native_s9u_micsv[2] = gMicSv.ends; native_s9u_micsv[3] = gMicSv.st;
    if (low) low->release();
    audUnmap(io.lpi); audUnmap(io.va);
}
struct sysctl_oid gMicsvOid;   // mic2a: kern.s9u_micsv, aggregate only
int micsvSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char b[768];
    const S9uMicSv *s = &gMicSv; const S9uMicPh *p = &s->ph;
    // mic2a: + the service's host check (ih: opens passed, map refused, start refused, last refusal entitled<<1|platform), the back end's
    // input requests (ain: host starts, host stops, ring opens, ring refusals) and the HAL's ReadInput counters in the shared page's
    // diag (hal: in_misses, behind_min, behind_max; nonzero only after the plug-in's ReadInput ran)
    uint32_t c[7]; s9u_aus_in_counts(c);
    // mic2i: v2 = v1 + hd (head frames zeroed for the HAL), hot / cold sessions begun with the play engine HOT or not (and of those the
    // ones that ended SV_DONE), pf (play faults latched during a session), mapf / maphot (map refusals, while HOT), sh (PRM core votes
    // answered here, unbalanced releases, held bits | max holders << 8 | sent << 16), cw (the longest wait for the command lock, ms)
    int n = AP_SN(b, sizeof b, "[s9u micsv] v2 state=%u ses=%u end=%u st=%d rd=%u away=%u zb=%u to=%u rs=%u skip=%u rf=%u busy=%u fr=%llu n=%u s=%lld q=%llu nz=%u pk=%u"
                        " ih=%u/%u/%u/%u ain=%u/%u/%u/%u hal=%u/%d/%d hd=%u hot=%u/%u cold=%u/%u pf=%u mapf=%u/%u sh=%u/%u/%u cw=%u\n",
                        native_s9u_micsv[0], s->sessions, s->ends, (int)s->st, s->reads, s->away, s->zb, s->to, s->resync, s->skipped, s->ringfail, s->busy,
                        (unsigned long long)s->frames, p->n, (long long)p->sum[0], (unsigned long long)p->sq[0], p->nz[0], p->pk[0],
                        native_audio_inhost[0], native_audio_inhost[1], native_audio_inhost[2], native_audio_inhost[3],
                        c[0], c[1], c[2], c[3], c[4], (int)c[5], (int)c[6], s->hd, s->hot, s->hotok, s->cold, s->coldok, s->pf, s->mapf, s->maphot,
                        native_s9u_micsv[4], native_s9u_micsv[5], native_s9u_micsv[6], native_s9u_micsv[7]);
    // mic2k: the MEM_MAP share (AdspProbe.cpp ampMapNote): microphone MAPs and the last one's status word, holders and play state then,
    // play engine MAPs and the last status word, answered here, unbalanced, sent, holders now, the last session's mapst
    if (n > 0 && (size_t)n < sizeof b - 200)
        n += AP_SN(b + n, sizeof b - (size_t)n, "[s9u micmap] v1 n=%u last=%x held=%x ps=%d pn=%u plast=%x sup=%u unb=%u sent=%u now=%x mapst=%x\n",
                   native_s9u_micsv[8], native_s9u_micsv[9], native_s9u_micsv[10], (int)native_s9u_micsv[11], native_s9u_micsv[12], native_s9u_micsv[13],
                   native_s9u_micsv[14], native_s9u_micsv[15], native_s9u_micsv[16], native_s9u_micsv[18], native_s9u_micsv[17]);
    return n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
}
struct sysctl_oid gMichalOid;   // mic2b: kern.s9u_michal, counters / status codes / property selectors only
int michalSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char b[768];
    // mic2b: the plug-in's S9uMicHal (mg magic, st micStartIO calls, ok / sf returned 0 / an error, cf connect failures, step the last
    // failing step 1 no service / 2 no page or ring / 3 StartInput refused / 4 service found but open or map failed, r the last result,
    // sp micStopIO calls, rd micReadInput calls, pf failed Microphone property reads, ps / po the last one's selector and object << 24 |
    // scope << 16 | error & 0xffff), the service's native_audio_service[0..5] (state, opens, closes, requests, refused, maps), the diag
    // loads and unknown-property count, the trace's entries and up to 7 failing Microphone (objects 6..8) accesses as selector:info
    uint32_t h[36]; s9u_aus_hal_counts(h);
    int n = AP_SN(b, sizeof b, "[s9u michal] v1 mg=%x st=%u ok=%u sf=%u cf=%u step=%u r=%d sp=%u rd=%u pf=%u ps=%x po=%x svc=%d/%d/%d/%d/%d/%d ld=%u un=%u tn=%u\n",
                  h[0], h[1], h[2], h[3], h[4], h[5], (int)h[6], h[7], h[8], h[9], h[10], h[11], (int)h[12], (int)h[13], (int)h[14], (int)h[15],
                  (int)h[16], (int)h[17], h[18], h[19], h[20]);
    if (n > 0) n += AP_SN(b + n, sizeof b - (size_t)n, "[s9u michalt] v1 k=%u t=%x:%x,%x:%x,%x:%x,%x:%x,%x:%x,%x:%x,%x:%x\n", h[21], h[22], h[23], h[24], h[25],
                          h[26], h[27], h[28], h[29], h[30], h[31], h[32], h[33], h[34], h[35]);
    return n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
}
struct sysctl_oid gMicblkOid;   // mic2h: kern.s9u_micblk, per 100 ms block of the last sessions: n, sum, sum of squares, peak, nonzero, 8 words
int micblkSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    constexpr size_t kCap = 49152;
    char *b = static_cast<char *>(IOMalloc(kCap));
    if (!b) return ENOMEM;
    int n = AP_SN(b, kCap, "[s9u micblk] v1 ses=%u fr=%u blk=%u\n", gMicSv.sessions, (unsigned)S9U_MIC_BLK_FR, gMicSv.blk ? 1u : 0u);
    for (unsigned i = 0; gMicSv.blk && i < S9U_MIC_BLK_SES && n > 0 && (size_t)n < kCap - 256; ++i) {
        const S9uMicBlkS *q = &gMicSv.blk[i];
        if (!q->ses) continue;
        n += AP_SN(b + n, kCap - (size_t)n, "[s9u micbs] v1 ses=%u nb=%u fr=%llu t0=%u t1=%u\n", q->ses, q->nb, (unsigned long long)q->fr, q->t0, q->t1);
        for (unsigned k = 0; k < q->nb && k < S9U_MIC_BLK_N && n > 0 && (size_t)n < kCap - 256; ++k) {
            const S9uMicBlk *bk = &q->b[k];
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u micbk] v1 ses=%u k=%u n=%u sum=%lld sq=%llu pk=%u nz=%u r=%d,%d,%d,%d,%d,%d,%d,%d\n", q->ses, k, bk->n,
                       (long long)bk->sum, (unsigned long long)bk->sq, bk->pk, bk->nz, bk->raw[0], bk->raw[1], bk->raw[2], bk->raw[3], bk->raw[4],
                       bk->raw[5], bk->raw[6], bk->raw[7]);
        }
    }
    if (n > 0 && (size_t)n < kCap - 32) n += AP_SN(b + n, kCap - (size_t)n, "[s9u micblkend] v1 n=%u\n", gMicSv.sessions);
    const int e = n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
    IOFree(b, kCap);
    return e;
}
void micThread(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9mic");
    const uint32_t v = (uint32_t)(uintptr_t)arg, level = v & 0xffu, at = v >> 8;
    gMicOid.oid_parent = &sysctl__kern_children; gMicOid.oid_number = OID_AUTO;
    gMicOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gMicOid.oid_name = (char *)"s9u_mic"; gMicOid.oid_handler = micSysctl; gMicOid.oid_fmt = (char *)"A";
    gMicOid.oid_descr = (char *)"S9U internal DMIC self-test, aggregate statistics only (read only)"; gMicOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gMicOid);
    gMicdOid.oid_parent = &sysctl__kern_children; gMicdOid.oid_number = OID_AUTO;   // mic1c
    gMicdOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gMicdOid.oid_name = (char *)"s9u_micd"; gMicdOid.oid_handler = micdSysctl; gMicdOid.oid_fmt = (char *)"A";
    gMicdOid.oid_descr = (char *)"S9U DMIC self-test variants, L10B and VA register differences (read only)"; gMicdOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gMicdOid);
    if (gMicServe) {   // mic2a: s9mic=3: the served input after the self-test
        gMicsvOid.oid_parent = &sysctl__kern_children; gMicsvOid.oid_number = OID_AUTO;
        gMicsvOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
        gMicsvOid.oid_name = (char *)"s9u_micsv"; gMicsvOid.oid_handler = micsvSysctl; gMicsvOid.oid_fmt = (char *)"A";
        gMicsvOid.oid_descr = (char *)"S9U DMIC served input, aggregate statistics only (read only)"; gMicsvOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gMicsvOid);
        gMichalOid.oid_parent = &sysctl__kern_children; gMichalOid.oid_number = OID_AUTO;   // mic2b
        gMichalOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
        gMichalOid.oid_name = (char *)"s9u_michal"; gMichalOid.oid_handler = michalSysctl; gMichalOid.oid_fmt = (char *)"A";
        gMichalOid.oid_descr = (char *)"S9U DMIC HAL plug-in counters, status codes and property selectors only (read only)"; gMichalOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gMichalOid);
        gMicSv.blk = static_cast<S9uMicBlkS *>(IOMallocZero(sizeof(S9uMicBlkS) * S9U_MIC_BLK_SES));   // mic2h: the block records (none: no rows)
        gMicblkOid.oid_parent = &sysctl__kern_children; gMicblkOid.oid_number = OID_AUTO;   // mic2h
        gMicblkOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
        gMicblkOid.oid_name = (char *)"s9u_micblk"; gMicblkOid.oid_handler = micblkSysctl; gMicblkOid.oid_fmt = (char *)"A";
        gMicblkOid.oid_descr = (char *)"S9U DMIC served input, 100 ms block statistics and 8 words per block (read only)"; gMicblkOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gMicblkOid);
    }
    while (audUptime() < at) IOSleep(1000);
    const uint32_t t0 = audUptime();   // mic2i: the 300 s for the APM from here (as playThread; s9aus=30 starts at the driver's load)
    while ((uint32_t)native_s9u_adsp[20] != (1u << 24 | 1u) && audUptime() < t0 + 300) IOSleep(1000);
    int st = 0;
    if ((uint32_t)native_s9u_adsp[20] != (1u << 24 | 1u)) st = S9U_MIC_ST_NO_DSP;
    else if (native_s9u_amp[0]) st = S9U_MIC_ST_BUSY;   // mic2i: only the one-shot amplifier step excludes; the play engine runs beside
    for (unsigned i = 0; !st && i < 300 && (native_s9u_play[0] == 1u || native_s9u_play[0] == 2u); ++i) IOSleep(100);   // mic2i: its setup (SMMU) first
    if (!st) {
        native_s9u_mic[2] = (int32_t)audUptime();
        __atomic_store_n(&native_s9u_mic[0], (int32_t)S9U_MIC_ST_RUN, __ATOMIC_RELEASE);
        micRun(level);
        st = gMicRes.st;
    }
    native_s9u_mic[3] = (int32_t)audUptime();
    __atomic_store_n(&native_s9u_mic[0], (int32_t)st, __ATOMIC_RELEASE);
    if (gMicServe && st == S9U_MIC_ST_L2_DONE) {   // mic2a: the served input once the self-test passed its setup and teardown
        for (;;) {
            __atomic_store_n(&native_s9u_micsv[0], 1u, __ATOMIC_RELEASE);
            while (!s9u_aus_in_want()) IOSleep(20);
            micServe();
            __atomic_store_n(&native_s9u_micsv[0], 3u, __ATOMIC_RELEASE);
            while (s9u_aus_in_want()) IOSleep(20);   // a refused or failed session waits for the HAL's next request
        }
    }
    thread_terminate(current_thread());
}
void micStart() {
    unsigned level = 0, aus = 0;
    if (!PE_parse_boot_argn("s9mic", &level, sizeof level) || !level || native_s9u_mic[0]) return;
    native_s9u_mic[1] = (int32_t)level;
    if (level == S9U_MIC_LV_SVC) {gMicServe = 1; level = S9U_MIC_LV_CAP; native_s9u_mic[1] = (int32_t)level;}   // mic2a: s9mic=3 = the self-test at 2, then served
    if (level != S9U_MIC_LV_ID && level != S9U_MIC_LV_CAP) {native_s9u_mic[0] = S9U_MIC_ST_LEVEL; return;}
    if (!PE_parse_boot_argn("s9aus", &aus, sizeof aus) || !aus) aus = 30;   // mic2i: the builtin (BootWatchdogPolicy.c)
    native_s9u_mic[0] = S9U_MIC_ST_WAIT;
    thread_t thread = nullptr;
    const uintptr_t arg = (uintptr_t)level | (uintptr_t)aus << 8;   // mic2i: at s9aus once the APM is ready (was s9aus + 60: margin only)
    if (kernel_thread_start(micThread, reinterpret_cast<void *>(arg), &thread) != KERN_SUCCESS) {native_s9u_mic[0] = S9U_MIC_ST_THREAD; return;}
    thread_deallocate(thread);
}
}  // namespace
// mic1a end

// audio6a (B4b98, s9aus=<uptime s>, mac-gpu/audio6/NOTES.md section 6): the S9U back end of upstream's ShengAudio service, count only.
// At the uptime it allocates the control page and the two rings (as upstream AudioProbe.cpp setupShared), publishes the service through
// AudioProbe.cpp sheng_audio_publish (upstream's classes, its macOS sandbox grant for coreaudiod and the driver service helper), and runs
// a thread that takes the plug-in's periods out of the playback ring and counts them (S9uAus.h level 1). No ops table is passed: nothing
// here powers, clocks, pins or writes any device, and no GPR packet is sent. Live record: sysctl kern.s9u_aus; BootLog rows [s9u aus] v1 and
// [s9u ausp] v1; the sysctl prints [s9u ausk] v1 (counters), [s9u auskp] v1 (plays), [s9u ausks] v2 (per uptime second, audio8c: + wa).
// [0] state (1 armed, 2 waiting, 3 buffers, 4 published; negative: the step that failed), [1] uptime published, [2] level, [3..6]
// requests by selector, [7] refused, [8] starts, [9] stops, [10] periods, [11] late, [12] holes, [13] resyncs, [14] / [15] peak L / R,
// [16] clamp peak, [17] / [18] non-zero frames L / R, [19] / [20] write-ahead min / max, [21] lag max, [22] fail, [23] guard, [24] plays,
// [25] memory maps, [26] ticks per frame (q32 >> 16), [27] published lead, [28] out_written low word, [29] control state, [30..35]
// upstream native_audio_service[0..5], [36] native_audio_clock[0], [37] write-ahead samples, [38] amplifier record native_s9u_amp[0],
// [40 + 6 i] play i: uptime, periods, peak L, peak R, non-zero L, non-zero R; [88..95] the plug-in's own record on the control page
// (ShengAudioDiag, written by the plug-in in the audio server): loads, writes, volume x 1000, volume sets, mix peak before the volume,
// host clock result (macOS: -2 by design), unanswered properties, write-ahead min.
extern "C" {volatile uint32_t native_s9u_aus[96];}
// audio7 (B4b100): per play i (0..7) the clock proof: 6 words at 6 i: lp, gap, gx, wf (plug-in frames written over the play), tf
// (timeline frames between the first and last take), n (the play index + 1, 0 none). BootLog [s9u ausg] v1 (audio7/NOTES.md 1).
extern "C" {volatile uint32_t native_s9u_ausg[48];}
extern "C" bool sheng_audio_publish(void);
extern "C" volatile int32_t native_audio_service[8];
extern "C" volatile uint64_t native_audio_clock[4];
namespace {
IOBufferMemoryDescriptor *gAusMd[3];
ShengAudioControl *gAusCtl;
S9uAus *gAus;
S9uAusShared gAusS;
IOLock *gAusLock;
uint32_t gAusServing;
uint32_t gAusRun;   // audio6b: bit 0 output running, bits 1.. the S9uAus play index (written by the s9aus thread)
// audio6b (B4b99, s9play=1, mac-gpu/audio6b/NOTES.md): the resident playback engine (S9uPlay.h) behind the s9aus back end. The s9aus
// thread clamps each ring period (S9uAus.h level 2) and hands it to s9u_play_write (the playback slot read back and checked a third
// time, one asynchronous WRITE); it never touches I2C, TLMM or a synchronous DSP command. The s9play thread owns the amplifiers: on a
// start it powers them up (S9uAmp.h level 7: B4b88 power-up, mainline patch + Ubuntu set, i2s0 pins, PRM vote, the four subgraphs,
// GLOBAL_EN 1, lock and fault check, the slot proof and the IMON floor), then every 10 ms takes the WRITE answers, reads IMON of amp 0
// (left) and amp 2 (right) and bounds every sample, checks the amplifiers every second and powers down 10 s after the output stopped
// (GLOBAL_EN 0 first, graphs, PRM, pins, power; every GLOBAL_EN read back). Any refusal or fault: everything off, the engine latches
// until reboot. Maps, the SMMU pass-through and the low buffer are set up by the s9play thread at uptime s9aus (after the APM is ready,
// at most 300 s later); until then the back end counts only (as B4b98). The input stream is never served: the input ring stays zero
// and in_written 0 (the plug-in reads silence); native_s9u_aus[39] counts non-zero input samples (a check, expected 0).
// native_s9u_play: [0] glue stage (1 enabled, 2 running, negative: what failed), [1] engine state, [2] ups, [3] downs, [4] refused,
// [5] starts refused for no DSP, [6] asks, [7] kept, [8] power-up us, [9] power-up stage, [10] idle ms at the last down, [11] GLOBAL_EN
// read 1 after a down (mask, ff unread), [12] restore bits, [13] fault, [14] stage reached at the fault, [15] limit trip, [16] dropped
// periods, [17] GLINK refusals, [18] WRITEs, [19] zero periods, [20] non-zero periods, [21] written peak, [22] monitor READs, [23] their
// frames, [24] / [25] bound max L / R, [26] / [27] floor peak, [28] / [29] floor rms, [30] token wraps, [31] last stage, [32] / [33]
// slot proof BATTMON means, [34] lock, [35] enable mask, [36] / [37] error bits, [38] gate refusal, [39] SMMU, [40] records, [41] / [42]
// uptime of the last up / down, [43] in_written low word, [44] gate refusals, [45] uptime the engine was ready; [48 + 16 i] record i: play index, frames, rms L / R, peak
// L / R, Goertzel x16 500 Hz / 1 kHz / 2 kHz L then R, bound L / R, drive peak L / R; [160 + 2 i] / [161 + 2 i] record i's 1 kHz
// largest whole 0.1 s block amplitude x16 L / R (a steady tone of IMON peak A: 16 A).
}  // namespace
extern "C" {volatile uint32_t native_s9u_play[192];}
static_assert(48 + 16 * S9U_PLAY_PLAYS <= 176 && 176 + 2 * S9U_PLAY_PLAYS <= 192, "native_s9u_play layout");
namespace {
S9uPlay *gPlay;
S9uAmpOps gPlayOps;
AudBus gPlayBus;
AudMap gPlayGcc, gPlayTlmm;
IOMemoryMap *gPlayLow;
IOLock *gPlayW;
uint8_t *gPlayPk, *gPlayWpk;
uint32_t gPlayOn;
void playLock(void *, int take) {if (take) IOLockLock(gPlayW); else IOLockUnlock(gPlayW);}
int playPower(void *c, int on) {
    if (on > 0 && (uint32_t)native_s9u_adsp[20] != (1u << 24 | 1u)) {native_s9u_play[5] += 1; return -1;}   // the APM not ready: refused, nothing latched
    return s9u_play_power(static_cast<S9uPlay *>(c), on, pwNow(nullptr));
}
int playWrite(void *c, const int16_t *x, uint32_t n, uint64_t) {return s9u_play_write(static_cast<S9uPlay *>(c), x, n);}
S9uAusOps gPlayAusOps = {playPower, playWrite, nullptr};
#ifdef THOR_ADSP_START
}  // namespace
extern "C" const S9uAusOps *thor_aud_ops(void) __attribute__((weak_import));   // ThorAud.cpp: null until it serves
extern "C" uint32_t thor_aud_start_ms(void) __attribute__((weak_import));       // ThorAud.cpp: 0 but with thor-aud=28
namespace {
const S9uAusOps *playOps() {return thor_aud_ops ? thor_aud_ops() : nullptr;}
#else
const S9uAusOps *playOps() {return __atomic_load_n(&gPlayOn, __ATOMIC_ACQUIRE) ? &gPlayAusOps : nullptr;}
#endif
// Before each power-up: the bus as ampRun finds it (vote, pins 8 / 9, the QUP clock source); refused = no power-up (code < 0).
int playGate() {
    const uint32_t cfg0 = gPlayTlmm.va[S9U_AUD_PIN_SDA * 0x1000 / 4], io0 = gPlayTlmm.va[(S9U_AUD_PIN_SDA * 0x1000 + 4) / 4];
    const uint32_t cfg1 = gPlayTlmm.va[S9U_AUD_PIN_SCL * 0x1000 / 4], io1 = gPlayTlmm.va[(S9U_AUD_PIN_SCL * 0x1000 + 4) / 4];
    const uint32_t vote0 = gPlayGcc.va[S9U_AUD_VOTE / 4];
    int st = s9u_audpw_busgate(vote0, cfg0, io0, cfg1, io1);
    if (!st && !s9u_aud_rcg_xo(gPlayGcc.va[(S9U_AUD_RCG + 4) / 4])) st = S9U_AUD_ST_RCG;
    if (st) return st;
    AudBus &b = gPlayBus;
    b = {};
    b.tlmm = gPlayTlmm.va; b.vote = gPlayGcc.va + S9U_AUD_VOTE / 4; b.cbSe6 = gPlayGcc.va + S9U_AUD_HALT_SE6 / 4; b.tlmmBytes = S9U_AMP_TLMM_BYTES;
    b.cfg0 = cfg0; b.cfg1 = cfg1; b.voted = !(vote0 & S9U_AUD_VOTE_SE6);
    return 0;
}
void playRecord() {
    volatile uint32_t *m = native_s9u_play;
    const S9uPlay *p = gPlay;
    m[1] = (uint32_t)p->state; m[2] = p->ups; m[3] = p->downs; m[4] = p->refused; m[6] = p->asks; m[7] = p->kept; m[8] = p->up_us; m[9] = p->up_st;
    m[10] = p->idle_ms; m[11] = p->geoff; m[12] = p->rs; m[13] = p->fault_st; m[14] = p->fault_re; m[15] = p->trip; m[16] = p->ovr; m[17] = p->sfail;
    m[18] = p->wn; m[19] = p->zw; m[20] = p->nzp; m[21] = p->wmax; m[22] = p->rd; m[23] = p->rdfr; m[24] = p->limmax[0]; m[25] = p->limmax[1];
    m[26] = p->fpk[0]; m[27] = p->fpk[1]; m[28] = p->frms[0]; m[29] = p->frms[1]; m[30] = p->wraps; m[31] = p->last_st;
    m[32] = (uint32_t)p->r.tp[0].bm[0]; m[33] = (uint32_t)p->r.tp[0].bm[1]; m[34] = p->r.lock; m[35] = p->r.en; m[36] = p->r.err1; m[37] = p->r.err18;
    m[40] = p->nrec; m[43] = gAusCtl ? (uint32_t)gAusCtl->in_written : 0xffffffffu;
    for (unsigned i = 0; i < S9U_PLAY_PLAYS; ++i) {
        const S9uPlayRec *q = &p->rec[i];
        volatile uint32_t *w = m + 48 + 16 * i;
        w[0] = q->idx; w[1] = q->n; w[2] = q->n ? s9u_amp_isqrt(q->sq[0] / q->n) : 0; w[3] = q->n ? s9u_amp_isqrt(q->sq[1] / q->n) : 0;
        w[4] = q->pk[0]; w[5] = q->pk[1];
        for (unsigned f = 0; f < 3; ++f) {w[6 + f] = q->g[0][f]; w[9 + f] = q->g[1][f];}
        w[12] = q->lim[0]; w[13] = q->lim[1]; w[14] = q->wpk[0]; w[15] = q->wpk[1];
        m[176 + 2 * i] = q->mx[0][1]; m[177 + 2 * i] = q->mx[1][1];   // 1 kHz whole-block amplitude x16 L / R
    }
}
bool playSetup() {   // at uptime s9aus, after the APM is ready: the maps, the DSP streams' pass-through, the low buffer, the ops
    if (!audMap(gPlayGcc, 0x100000, 0x80000) || !audMap(gPlayTlmm, 0xf100000, S9U_AMP_TLMM_BYTES)) {native_s9u_play[0] = (uint32_t)-2; return false;}
    native_s9u_play[39] = ampSmmu();   // as level 5 / 6: stream 0x1001 needed for the low buffer
    IODeviceMemory *d = (native_s9u_play[39] & 1u) ? IODeviceMemory::withRange(kAmpLow, S9U_AMP_SHM_BYTES) : nullptr;
    gPlayLow = d ? d->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
    if (d) d->release();
    uint8_t *shm = gPlayLow ? reinterpret_cast<uint8_t *>(gPlayLow->getVirtualAddress()) : nullptr;
    if (!shm) {native_s9u_play[0] = (uint32_t)-4; return false;}   // no buffer: no engine (count only)
    static const S9uAudPwOps pw = {&gPlayBus, pwRd, pwWr, pwWait, pwNow, pwOpen, pwAttach, pwRead, pwClose};
    gPlayOps = {&pw, ampWrite, ampCommand, S9U_AMP_HOLD_S, S9U_AMP_TLMM_BYTES, S9U_AMP_LV_PLAY, shm, kAmpLow | 1ull << 32, S9U_AMP_SHM_BYTES,
                &gAmpBox, ampSend};
    s9u_play_init(gPlay, &gPlayOps, gPlayPk, gPlayWpk, GPR_MAX_PACKET, playLock, nullptr);
    gPlayAusOps.cookie = gPlay;
    return true;
}
void rampRun();   // audio7b (below, after this namespace)
int rampSysctl(char *b, size_t cap);
void playThread(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9play");
    const uint32_t at = (uint32_t)(uintptr_t)arg;
    while (audUptime() < at) IOSleep(1000);
    // mic2i: the 300 s for the APM from the moment the wait begins (with s9aus=30 the thread starts at the driver's load, mach ~190:
    // at + 300 would leave ~17 s past the firmware read's last retry, PLAN-B4b152.md 3.2)
    const uint32_t t0 = audUptime();
    while ((uint32_t)native_s9u_adsp[20] != (1u << 24 | 1u) && audUptime() < t0 + 300) IOSleep(1000);
    if ((uint32_t)native_s9u_adsp[20] != (1u << 24 | 1u)) {native_s9u_play[0] = (uint32_t)-5; thread_terminate(current_thread()); return;}
    if (!playSetup()) {thread_terminate(current_thread()); return;}
    rampRun();   // audio7b: s9ramp=1 only, before the engine is published (the back end only counts until then)
    native_s9u_play[45] = audUptime(); native_s9u_play[0] = 3;
    __atomic_store_n(&gPlayOn, 1u, __ATOMIC_RELEASE);
    for (;;) {
        const uint32_t run = __atomic_load_n(&gAusRun, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gPlay->want_up, __ATOMIC_ACQUIRE) && s9u_play_state(gPlay) == S9U_PLAY_ST_COLD) {
            const int g = playGate();
            if (g) {native_s9u_play[38] = (uint32_t)g; native_s9u_play[44] += 1; s9u_play_latch(gPlay, g);}
            else native_s9u_play[41] = audUptime();
        }
        const int32_t was = s9u_play_state(gPlay);
        s9u_play_monitor(gPlay, pwNow(nullptr), (int)(run & 1u), run >> 1);
        if (!gPlay->s.live && gPlayBus.se.map) audUnmap(gPlayBus.se);   // the QUP window of the last power-up
        if (was == S9U_PLAY_ST_HOT && s9u_play_state(gPlay) != S9U_PLAY_ST_HOT) native_s9u_play[42] = audUptime();
        playRecord();
        IOSleep(s9u_play_state(gPlay) == S9U_PLAY_ST_HOT ? 10 : 20);
    }
}
// s9play=1: the engine's memory and the thread (no hardware access here). Called from ausStart before its thread.
void playStart(uint32_t at) {
    unsigned on = 0;
    if (!PE_parse_boot_argn("s9play", &on, sizeof on) || !on || native_s9u_play[0]) return;
    native_s9u_play[0] = 1;
    gPlay = static_cast<S9uPlay *>(IOMallocZero(sizeof(S9uPlay)));
    gPlayPk = static_cast<uint8_t *>(IOMallocZero(GPR_MAX_PACKET)); gPlayWpk = static_cast<uint8_t *>(IOMallocZero(GPR_MAX_PACKET));
    gPlayW = IOLockAlloc();
    if (!gPlay || !gPlayPk || !gPlayWpk || !gPlayW) {native_s9u_play[0] = (uint32_t)-1; return;}
    thread_t thread = nullptr;
    if (kernel_thread_start(playThread, reinterpret_cast<void *>((uintptr_t)at), &thread) != KERN_SUCCESS) {native_s9u_play[0] = (uint32_t)-3; return;}
    thread_deallocate(thread);
    native_s9u_play[0] = 2;
}
// audio6b: kern.s9u_aus adds [s9u playk] v1 (the engine) and one [s9u playkr] v1 per play record (judge: audio6b/ana/aud6brow.py).
int playSysctl(char *b, size_t cap) {
    const volatile uint32_t *m = native_s9u_play;
    if (!m[0]) return 0;
    int n = AP_SN(b, cap, "[s9u playk] v1 up=%u st=%d es=%d ups=%u dn=%u ref=%u/%u ask=%u kept=%u upus=%u upst=%d idle=%u geoff=%x rs=%x f=%d/%u "
                  "trip=%x ovr=%u sf=%u w=%u zw=%u nz=%u wpk=%u rd=%u/%u lim=%u/%u fl=%u/%u/%u/%u bm=%d/%d lk=%x en=%x er=%x/%x tu=%u/%u in=%u/%u\n",
                  audUptime(), (int)m[0], (int)m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], (int)m[9], m[10], m[11], m[12], (int)m[13], m[14],
                  m[15], m[16], m[17], m[18], m[19], m[20], m[21], m[22], m[23], m[24], m[25], m[26], m[27], m[28], m[29], (int)m[32], (int)m[33],
                  m[34], m[35], m[36], m[37], m[41], m[42], m[43], native_s9u_aus[39]);
    for (unsigned i = 0; i < S9U_PLAY_PLAYS && n > 0 && (size_t)n < cap - 200; ++i) {
        const volatile uint32_t *w = m + 48 + 16 * i;
        if (!w[1]) continue;
        n += AP_SN(b + n, cap - (size_t)n, "[s9u playkr] v1 i=%u n=%u r=%u/%u k=%u/%u g=%u/%u/%u/%u/%u/%u lim=%u/%u wpk=%u/%u mx=%u/%u\n", w[0], w[1], w[2], w[3],
                   w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11], w[12], w[13], w[14], w[15], m[176 + 2 * i], m[177 + 2 * i]);
    }
    return n > 0 ? n : 0;
}
// The input ring: non-zero samples (nothing in this build writes it; a non-zero count means something did). Under gAusLock.
uint32_t inputNonZero() {
    if (!gAusMd[2]) return 0xffffffffu;
    const int16_t *in = static_cast<const int16_t *>(gAusMd[2]->getBytesNoCopy());
    uint32_t n = 0;
    for (uint32_t i = 0; i < S9U_AUS_RING * SHENG_AUDIO_IN_CHANNELS; ++i) n += in[i] != 0;
    return n;
}
constexpr uint32_t kAusLevel = S9U_AUS_LV_PLAY;   // audio6b: clamp + second check; ops only with s9play=1 (else count only, as B4b98)
static_assert(kAusLevel == S9U_AUS_LV_PLAY, "B4b99 clamps");
// audio8a (B4b105): the three checks share one bound: the clamp (S9uAus.h), its check before the write, the slot read-back (S9uPlay.h)
static_assert((uint32_t)S9U_PLAY_MAX == (uint32_t)S9U_AUS_CLAMP_MAX && (uint32_t)S9U_AUS_CLAMP_MAX == (uint32_t)S9U_AUS_CLAMP_NUM, "one clamp bound");
void ausRecord() {
    volatile uint32_t *m = native_s9u_aus;
    const S9uAus *a = gAus;
    m[2] = a->level;
    for (unsigned i = 0; i < 4; ++i) m[3 + i] = a->req[i];
    m[7] = a->refused; m[8] = a->starts; m[9] = a->stops; m[10] = a->periods; m[11] = a->late; m[12] = a->holes; m[13] = a->resyncs;
    m[14] = a->pkl; m[15] = a->pkr; m[16] = a->ck; m[17] = a->nzl; m[18] = a->nzr; m[19] = (uint32_t)a->wa_min; m[20] = (uint32_t)a->wa_max;
    m[21] = (uint32_t)a->lag_max; m[22] = a->fail; m[23] = a->guard; m[24] = a->nplays; m[37] = a->wa_seen;
    m[26] = (uint32_t)(gAusCtl->ticks_per_frame_q32 >> 16); m[27] = gAusCtl->lead_frames; m[28] = (uint32_t)gAusCtl->out_written;
    m[29] = gAusCtl->state;
    for (unsigned i = 0; i < 6; ++i) m[30 + i] = (uint32_t)native_audio_service[i];
    m[36] = (uint32_t)native_audio_clock[0]; m[38] = native_s9u_amp[0];
    const ShengAudioDiag *d = reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(gAusCtl) + SHENG_AUDIO_DIAG_OFFSET);
    m[88] = d->loads; m[89] = d->writes; m[90] = d->volume_milli; m[91] = d->volume_sets; m[92] = d->mix_peak; m[93] = (uint32_t)d->host_clock_result;
    m[94] = d->count; m[95] = (uint32_t)d->ahead_min;
    for (unsigned i = 0; i < S9U_AUS_PLAYS && i < a->nplays; ++i) {   // audio7
        const S9uAusPlay *p = &a->plays[i];
        volatile uint32_t *g = native_s9u_ausg + 6 * i;
        g[0] = p->lp; g[1] = p->gap; g[2] = p->gx; g[3] = (uint32_t)(p->w1 - p->w0); g[4] = (uint32_t)((p->n1 - p->n0) * S9U_AUS_PERIOD);
        g[5] = i + 1;
    }
    for (unsigned i = 0; i < S9U_AUS_PLAYS; ++i) {
        const S9uAusPlay *p = &a->plays[i];
        m[40 + 6 * i] = p->t; m[41 + 6 * i] = p->periods; m[42 + 6 * i] = p->pkl; m[43 + 6 * i] = p->pkr; m[44 + 6 * i] = p->nzl; m[45 + 6 * i] = p->nzr;
    }
}
bool ausBuffers() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    const uint32_t size[3] = {4096, S9U_AUS_RING * SHENG_AUDIO_OUT_CHANNELS * 2, S9U_AUS_RING * SHENG_AUDIO_IN_CHANNELS * 2};
    for (unsigned i = 0; i < 3; ++i) {
        gAusMd[i] = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, size[i], 4096);
        if (!gAusMd[i]) return false;
        memset(gAusMd[i]->getBytesNoCopy(), 0, size[i]);
    }
    gAus = static_cast<S9uAus *>(IOMallocZero(sizeof(S9uAus)));
    if (!gAus) return false;
    s9u_aus_init(gAus, kAusLevel);
    mach_timebase_info_data_t tb;
    clock_timebase_info(&tb);
    ShengAudioControl *c = static_cast<ShengAudioControl *>(gAusMd[0]->getBytesNoCopy());
    c->rate = SHENG_AUDIO_RATE; c->out_channels = SHENG_AUDIO_OUT_CHANNELS; c->in_channels = SHENG_AUDIO_IN_CHANNELS;
    c->period_frames = S9U_AUS_PERIOD; c->ring_frames = S9U_AUS_RING; c->lead_frames = S9U_AUS_LEAD_PUB;
    c->ticks_per_frame_q32 = (uint64_t)(((__uint128_t)1000000000ULL * tb.denom << 32) / ((uint64_t)SHENG_AUDIO_RATE * tb.numer));   // 128-bit (upstream i535)
    c->out_anchor_host = mach_absolute_time();
    c->in_anchor_host = c->out_anchor_host;
    c->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&c->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    gAusCtl = c;
    gAusS = {static_cast<int16_t *>(gAusMd[1]->getBytesNoCopy()), &c->out_written, &c->out_written_host, &c->out_frames, &c->state};
    return true;
}
int ausSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    if (!__atomic_load_n(&gAusServing, __ATOMIC_ACQUIRE)) return ENOENT;
    constexpr size_t kCap = 16384;
    char *b = static_cast<char *>(IOMallocZero(kCap));
    S9uAus *a = static_cast<S9uAus *>(IOMallocZero(sizeof(S9uAus)));
    if (!b || !a) {if (b) IOFree(b, kCap); if (a) IOFree(a, sizeof(S9uAus)); return ENOMEM;}
    IOLockLock(gAusLock); memcpy(a, gAus, sizeof *a); IOLockUnlock(gAusLock);
    int n = AP_SN(b, kCap, "[s9u ausk] v1 up=%u lv=%u req=%u/%u/%u/%u/%u run=%u/%u/%u per=%u late=%u hole=%u rs=%u pk=%u/%u ck=%u nz=%u/%u "
                     "wa=%d/%d lag=%d f=%u/%u svc=%d/%d/%d/%d/%d/%d clk=%d amp=%u\n", uptimeS(), a->level, a->req[0], a->req[1], a->req[2],
                     a->req[3], a->refused, a->running, a->starts, a->stops, a->periods, a->late, a->holes, a->resyncs, a->pkl, a->pkr, a->ck,
                     a->nzl, a->nzr, a->wa_min, a->wa_max, a->lag_max, a->fail, a->guard, native_audio_service[0], native_audio_service[1],
                     native_audio_service[2], native_audio_service[3], native_audio_service[4], native_audio_service[5], (int)native_audio_clock[0],
                     native_s9u_amp[0]);
    if (n > 0) {
        const ShengAudioDiag *d = reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(gAusCtl) + SHENG_AUDIO_DIAG_OFFSET);
        n += AP_SN(b + n, kCap - (size_t)n, "[s9u auskd] v1 ld=%u wr=%u vol=%u/%u mix=%u hc=%d un=%u ah=%d/%d\n", d->loads, d->writes, d->volume_milli,
                      d->volume_sets, d->mix_peak, d->host_clock_result, d->count, d->ahead_min, d->ahead_max);
        // audio8a: the bounds this kernel was built with (clamp, its check, the slot check, the IMON cap and coefficient)
        n += AP_SN(b + n, kCap - (size_t)n, "[s9u auskc] v1 cn=%u cm=%u pm=%u lc=%u ln=%u/%u\n", (uint32_t)S9U_AUS_CLAMP_NUM, (uint32_t)S9U_AUS_CLAMP_MAX,
                   (uint32_t)S9U_PLAY_MAX, (uint32_t)S9U_PLAY_LIM_CAP, (uint32_t)S9U_PLAY_LIM_NUM, (uint32_t)S9U_PLAY_LIM_DEN);
    }
    for (unsigned i = 0; i < S9U_AUS_PLAYS && n > 0 && (size_t)n < kCap - 128; ++i) {
        const S9uAusPlay *p = &a->plays[i];
        if (i < a->nplays) n += AP_SN(b + n, kCap - (size_t)n, "[s9u auskp] v1 i=%u t=%u per=%u pk=%u/%u nz=%u/%u\n", i, p->t, p->periods, p->pkl, p->pkr, p->nzl, p->nzr);
        if (i < a->nplays && n > 0 && (size_t)n < kCap - 128)   // audio7: the clock proof per play
            n += AP_SN(b + n, kCap - (size_t)n, "[s9u auskg] v1 i=%u lp=%u gap=%u gx=%u wf=%u tf=%u\n", i, p->lp, p->gap, p->gx, (uint32_t)(p->w1 - p->w0),
                       (uint32_t)((p->n1 - p->n0) * S9U_AUS_PERIOD));
    }
    for (unsigned i = 0; i < S9U_AUS_SECS && n > 0 && (size_t)n < kCap - 128; ++i) {
        const S9uAusSec *s = &a->secs[i];
        if (s->periods) n += AP_SN(b + n, kCap - (size_t)n, "[s9u ausks] v2 s=%u per=%u pk=%u/%u ck=%u nz=%u/%u late=%u wa=%d\n", s->sec, s->periods, s->pkl, s->pkr, s->ck,
                                      s->nzl, s->nzr, s->late, s->wa_seen ? s->wa : -1);   // audio8c: wa, -1 = no fresh take
    }
    if (n > 0 && (size_t)n < kCap - 512) n += playSysctl(b + n, kCap - (size_t)n);   // audio6b
    if (n > 0 && (size_t)n < kCap - 2048) n += rampSysctl(b + n, kCap - (size_t)n);   // audio7b
    IOFree(a, sizeof(S9uAus));
    const int e = n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
    IOFree(b, kCap);
    return e;
}
struct sysctl_oid gAusOid;
void ausThread(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9aus");
    const uint32_t at = (uint32_t)(uintptr_t)arg;
    native_s9u_aus[0] = 2;
    while (uptimeS() < at) IOSleep(1000);
    native_s9u_aus[0] = 3;
    if (!ausBuffers()) {native_s9u_aus[0] = (uint32_t)-3; thread_terminate(current_thread()); return;}
    __atomic_store_n(&gAusServing, 1u, __ATOMIC_RELEASE);   // the plug-in may map and ask from the moment the service is published
    if (!sheng_audio_publish()) {__atomic_store_n(&gAusServing, 0u, __ATOMIC_RELEASE); native_s9u_aus[0] = (uint32_t)-4; thread_terminate(current_thread()); return;}
    __atomic_or_fetch(&gAusCtl->state, (uint32_t)ShengAudioOutputReady, __ATOMIC_ACQ_REL);
    gAusOid.oid_parent = &sysctl__kern_children; gAusOid.oid_number = OID_AUTO;
    gAusOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gAusOid.oid_name = (char *)"s9u_aus"; gAusOid.oid_handler = ausSysctl; gAusOid.oid_fmt = (char *)"A";
    gAusOid.oid_descr = (char *)"S9U audio service back end and playback engine (read only)"; gAusOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gAusOid);
    native_s9u_aus[1] = uptimeS();
    native_s9u_aus[0] = S9U_AUS_ST_PUBLISHED;
    uint64_t recent = 0;
    nanoseconds_to_absolutetime(100000000ULL, &recent);
    uint32_t scan = 0;
    for (;;) {
        IOLockLock(gAusLock);
        const bool running0 = gAus->running;
        const uint64_t now = mach_absolute_time(), anchor = gAusCtl->out_anchor_host;
        const uint64_t frames = now > anchor ? (uint64_t)(((__uint128_t)(now - anchor) << 32) / gAusCtl->ticks_per_frame_q32) : 0;
        s9u_aus_tick(gAus, &gAusS, frames, now, recent, playOps(), uptimeS());   // audio6b: ops once the engine is ready (s9play=1), else count only
        ausRecord();
        if (++scan >= (running0 ? 200u : 20u)) {scan = 0; native_s9u_aus[39] = inputNonZero();}   // audio6b: about once a second
        const bool running = gAus->running;
        __atomic_store_n(&gAusRun, (running ? 1u : 0u) | (gAus->nplays ? gAus->nplays - 1u : 0u) << 1, __ATOMIC_RELEASE);   // audio6b: for the monitor
        IOLockUnlock(gAusLock);
#ifdef THOR_ADSP_START
        const bool soon = thor_aud_start_ms && thor_aud_start_ms() && !s9u_aus_settled(gAus);   // somebody waits in s9u_aus_request
#else
        const bool soon = false;
#endif
        IOSleep(running || soon ? 5 : 50);
    }
}
void ausStart() {
    unsigned at = 0;
    if (!PE_parse_boot_argn("s9aus", &at, sizeof at) || !at || native_s9u_aus[0]) return;
    native_s9u_aus[0] = 1;
    playStart(at);   // audio6b: s9play=1 only (its thread maps at the same uptime)
    gAusLock = IOLockAlloc();
    thread_t thread = nullptr;
    if (!gAusLock || kernel_thread_start(ausThread, reinterpret_cast<void *>((uintptr_t)at), &thread) != KERN_SUCCESS) {native_s9u_aus[0] = (uint32_t)-1; return;}
    thread_deallocate(thread);
}
}  // namespace
#ifdef THOR_ADSP_START
// ThorAud.cpp, once the DSP plays: the plug-in's service and its thread, without s9aus= and the S9U engine; at: the uptime. 0 started.
extern "C" int thor_aus_start(uint32_t at) {
    if (native_s9u_aus[0]) return -1;
    native_s9u_aus[0] = 1;
    gAusLock = IOLockAlloc();
    thread_t thread = nullptr;
    if (!gAusLock || kernel_thread_start(ausThread, reinterpret_cast<void *>((uintptr_t)at), &thread) != KERN_SUCCESS) {native_s9u_aus[0] = (uint32_t)-1; return -2;}
    thread_deallocate(thread);
    return 0;
}
#endif
extern "C" {volatile uint32_t native_s9u_ramp[256];}   // audio7c: 160 .. 177 the stop context; audio7d: 178 .. 205; audio7e: 206 .. 230
static_assert(64 + 24 * S9U_RAMP_AMPS <= 160, "native_s9u_ramp layout");
static_assert(206 + S9U_AMP_TORN_TOT == 230 && S9U_AMP_TORN_TOT == S9U_RAMP_AMPS * S9U_RAMP_STEPS, "audio7e: trn_v at 206 .. 229, trnm at 230");
namespace {
// audio7b (B4b101, s9ramp=1, mac-gpu/audio7b/NOTES.md 3): the level ramp, once per boot, on the s9play thread after playSetup and before
// the engine is published (gPlayOn 0: S9uAus counts only, so no play can power the amplifiers meanwhile). S9uRamp.h with the engine's
// ops at S9uAmp level 8 (same bus, low buffer, mailbox), after the same bus gate. native_s9u_ramp: [0] glue (1 enabled, 2 running, 3
// done, negative: the gate's refusal), [1] st, [2] kok, [3] lock, [4] / [5] amp / level at a refusal, [6] clip, [7] tun, [8] up us,
// [9] geoff, [10] rs, [11] last stage, [12] / [13] uptime start / end, [14] limit trip, [15 + k] lim, [21 + k] cap, [27 + a] tnz,
// [31 + a] done, [35 + a] IMON floor rms, [39 + a] peak, [43 + a] VMON floor rms, [47 + a] BATTMON mean, [51] err1 | err18 mask,
// [64 + 24 a + 4 k] ir ip vr vp. audio7c (B4b102): [52] phase at the stop, [53] slot redos, [54] redo mask (amp a bits 8a..8a+5 = levels),
// [55] / [56] / [57] the stop's window word / frame / data_size, [58] / [59] / [60] a glitch's, [160 + i] the stop's samples f-4..f+4,
// [169 + i] the glitch's. audio7d (B4b103): [178 + i] the other channel at the stop f-4..f+4, [187] the stop READ's first all-zero frame,
// [188] torn READs dropped, [189] / [190] / [191] / [192] the latest one's window word / frame / data_size / first zero frame, [193 + i]
// its samples f-4..f+4, [202] monitor READs, [203] short ones, [204] the latest slot's first READ data_size, [205] frames read by all
// monitor READs up to the stop. audio7e (B4b104): [206 + j] the j-th dropped READ's trigger value (j < [188]), [230] the amp / level pairs
// with a drop (amp a bit 8a + k).
S9uRamp *gRamp;
void rampRecord() {
    volatile uint32_t *m = native_s9u_ramp;
    const S9uRamp *q = gRamp;
    m[1] = (uint32_t)q->st; m[2] = q->kok; m[3] = q->lock; m[4] = q->fa; m[5] = q->fk; m[6] = q->clip; m[7] = q->tun; m[8] = q->up_us;
    m[9] = q->geoff; m[10] = q->rs; m[11] = q->last_st; m[14] = q->r.lim; m[51] = q->r.err1 | q->r.err18;
    m[52] = q->ph; m[53] = q->rr; m[54] = q->rrm[0] | q->rrm[1] << 8 | q->rrm[2] << 16 | q->rrm[3] << 24;   // audio7c
    m[55] = q->r.tw; m[56] = q->r.tf; m[57] = q->r.tn; m[58] = q->r.gw; m[59] = q->r.gf; m[60] = q->r.gn;
    for (unsigned i = 0; i < 9; ++i) {m[160 + i] = (uint32_t)q->r.tx[i]; m[169 + i] = (uint32_t)q->r.gx[i];}
    for (unsigned i = 0; i < 9; ++i) {m[178 + i] = (uint32_t)q->r.ty[i]; m[193 + i] = (uint32_t)q->r.trn_x[i];}   // audio7d
    m[187] = q->r.tfz; m[188] = q->r.trn_n; m[189] = q->r.trn_w; m[190] = q->r.trn_f; m[191] = q->r.trn_sz; m[192] = q->r.trn_fz;
    m[202] = q->r.rtot; m[203] = q->r.rshort; m[204] = q->r.fn0; m[205] = q->r.tcum;
    for (unsigned j = 0; j < S9U_AMP_TORN_TOT; ++j) m[206 + j] = (uint32_t)q->r.trn_v[j];   // audio7e
    m[230] = q->r.trnm;
    for (unsigned k = 0; k < S9U_RAMP_STEPS; ++k) {m[15 + k] = q->lim[k]; m[21 + k] = q->cap[k];}
    for (unsigned a = 0; a < S9U_RAMP_AMPS; ++a) {
        m[27 + a] = q->tnz[a]; m[31 + a] = q->done[a]; m[35 + a] = q->fi[a]; m[39 + a] = q->fip[a]; m[43 + a] = q->fv[a]; m[47 + a] = (uint32_t)q->bm[a];
        for (unsigned k = 0; k < S9U_RAMP_STEPS; ++k) {
            volatile uint32_t *w = m + 64 + 24 * a + 4 * k;
            w[0] = q->ir[a][k]; w[1] = q->ip[a][k]; w[2] = q->vr[a][k]; w[3] = q->vp[a][k];
        }
    }
}
void rampRun() {
    unsigned on = 0;
    if (!PE_parse_boot_argn("s9ramp", &on, sizeof on) || !on || native_s9u_ramp[0]) return;
    native_s9u_ramp[0] = 1;
    gRamp = static_cast<S9uRamp *>(IOMallocZero(sizeof(S9uRamp)));
    if (!gRamp) {native_s9u_ramp[0] = (uint32_t)-1; return;}
    const int g = playGate();
    if (g) {native_s9u_ramp[0] = (uint32_t)g; return;}
    native_s9u_ramp[12] = audUptime(); native_s9u_ramp[0] = 2;
    S9uAmpOps o = gPlayOps;
    o.level = S9U_AMP_LV_RAMP;
    s9u_ramp_run(&o, gRamp, gPlayPk, GPR_MAX_PACKET);
    if (gPlayBus.se.map) audUnmap(gPlayBus.se);   // the QUP window of the ramp's power-up
    rampRecord();
    native_s9u_ramp[13] = audUptime(); native_s9u_ramp[0] = 3;
}
// audio7b: [s9u rampk] v1 (the ramp's outcome) and one [s9u rampka] v1 per amp (floors, then per level IMON rms, VMON rms, IMON peak).
int rampSysctl(char *b, size_t cap) {
    const volatile uint32_t *m = native_s9u_ramp;
    if (!m[0]) return 0;
    int n = AP_SN(b, cap, "[s9u rampk] v1 g=%d st=%d kok=%u lk=%u f=%u/%u clip=%x trip=%x up=%u t=%u/%u tun=%u geoff=%x rs=%x ls=%d er=%x "
                  "lim=%u/%u/%u/%u/%u/%u cap=%u/%u/%u/%u/%u/%u tnz=%u/%u/%u/%u done=%u/%u/%u/%u\n", (int)m[0], (int)m[1], m[2], m[3], m[4], m[5], m[6],
                  m[14], m[8], m[12], m[13], m[7], m[9], m[10], (int)m[11], m[51], m[15], m[16], m[17], m[18], m[19], m[20], m[21], m[22], m[23],
                  m[24], m[25], m[26], m[27], m[28], m[29], m[30], m[31], m[32], m[33], m[34]);
    for (unsigned a = 0; a < S9U_RAMP_AMPS && n > 0 && (size_t)n < cap - 400; ++a) {
        const volatile uint32_t *w = m + 64 + 24 * a;
        n += AP_SN(b + n, cap - (size_t)n, "[s9u rampka] v1 a=%u fl=%u/%u/%u/%d ir=%u/%u/%u/%u/%u/%u vr=%u/%u/%u/%u/%u/%u ip=%u/%u/%u/%u/%u/%u vp=%u/%u/%u/%u/%u/%u\n",
                   a, m[35 + a], m[39 + a], m[43 + a], (int)m[47 + a], w[0], w[4], w[8], w[12], w[16], w[20], w[2], w[6], w[10], w[14], w[18], w[22],
                   w[1], w[5], w[9], w[13], w[17], w[21], w[3], w[7], w[11], w[15], w[19], w[23]);
    }
    if (n > 0 && (size_t)n < cap - 400)   // audio7c: the stop's phase and context
        n += AP_SN(b + n, cap - (size_t)n, "[s9u rampkd] v1 ph=%u rr=%u rrm=%x tw=%x tf=%u tn=%u tx=%d/%d/%d/%d/%d/%d/%d/%d/%d gw=%x gf=%u gn=%u "
                   "gx=%d/%d/%d/%d/%d/%d/%d/%d/%d\n", m[52], m[53], m[54], m[55], m[56], m[57], (int)m[160], (int)m[161], (int)m[162], (int)m[163],
                   (int)m[164], (int)m[165], (int)m[166], (int)m[167], (int)m[168], m[58], m[59], m[60], (int)m[169], (int)m[170], (int)m[171],
                   (int)m[172], (int)m[173], (int)m[174], (int)m[175], (int)m[176], (int)m[177]);
    if (n > 0 && (size_t)n < cap - 400)   // audio7d: the other channel at the stop, the torn READs
        n += AP_SN(b + n, cap - (size_t)n, "[s9u rampkt] v1 ty=%d/%d/%d/%d/%d/%d/%d/%d/%d tfz=%u tn=%u tw=%x tf=%u ts=%u tz=%u "
                   "tx=%d/%d/%d/%d/%d/%d/%d/%d/%d rd=%u/%u fn=%u fc=%u\n", (int)m[178], (int)m[179], (int)m[180], (int)m[181], (int)m[182], (int)m[183],
                   (int)m[184], (int)m[185], (int)m[186], m[187], m[188], m[189], m[190], m[191], m[192], (int)m[193], (int)m[194], (int)m[195],
                   (int)m[196], (int)m[197], (int)m[198], (int)m[199], (int)m[200], (int)m[201], m[202], m[203], m[204], m[205]);
    if (n > 0 && (size_t)n < cap - 400)   // audio7e: every dropped READ's trigger value, the amp / level mask
        n += AP_SN(b + n, cap - (size_t)n, "[s9u rampkv] v1 tm=%x tv=%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d\n",
                   m[230], (int)m[206], (int)m[207], (int)m[208], (int)m[209], (int)m[210], (int)m[211], (int)m[212], (int)m[213], (int)m[214],
                   (int)m[215], (int)m[216], (int)m[217], (int)m[218], (int)m[219], (int)m[220], (int)m[221], (int)m[222], (int)m[223], (int)m[224],
                   (int)m[225], (int)m[226], (int)m[227], (int)m[228], (int)m[229]);
    return n > 0 ? n : 0;
}
}  // namespace
// AudioProbe.cpp passes the plug-in's maps and requests here when its own path is off.
extern "C" IOBufferMemoryDescriptor *s9u_aus_memory(uint32_t type) {
    if (!__atomic_load_n(&gAusServing, __ATOMIC_ACQUIRE) || type > ShengAudioMemoryInput) return nullptr;
    gAusMd[type]->retain();
    native_s9u_aus[25] = native_s9u_aus[25] + 1;
    return gAusMd[type];
}
extern "C" int s9u_aus_request(uint32_t selector) {
    if (!__atomic_load_n(&gAusServing, __ATOMIC_ACQUIRE)) return -1;
    IOLockLock(gAusLock);
    const int r = s9u_aus_req(gAus, &gAusS, selector);
    IOLockUnlock(gAusLock);
#ifdef THOR_ADSP_START
    // The plug-in anchors its first sample when this returns, and what it writes before the output runs is thrown away (s9u_aus_tick). So
    // the start returns when the output runs. A refusal ends the wait; after the limit it goes on as without the wait.
    if (!r && selector == (uint32_t)ShengAudioStartOutput && thor_aud_start_ms)
        for (uint32_t left = thor_aud_start_ms(); left >= 2 && !s9u_aus_settled(gAus); left -= 2) IOSleep(2);
#endif
    return r;
}
// mic2a (B4b137, mac-gpu/mic1/NOTES.md 17): the input side for the s9mic thread (S9uMic.h s9u_mic_serve). The play path above is unchanged:
// s9u_aus_req already keeps want bit 1 for selectors 2 / 3 (S9uAus.h), s9u_aus_tick reads bit 0 only. gAusInHost: set by the service
// (ShengAudioService.cpp) only after its host check passed a StartInput, cleared by StopInput and clientClose; the ring is handed out only
// while bit 1 and gAusInHost are both set.
uint32_t gAusInHost, gAusInOpen;   // mic2a
uint32_t gAusInStat[4];            // mic2a: [0] host starts, [1] host stops, [2] ring opens, [3] ring refusals
extern "C" void s9u_aus_in_host(int on) {   // mic2a: called by the service only, after its host check
    __atomic_store_n(&gAusInHost, on ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gAusInStat[on ? 0 : 1], 1u, __ATOMIC_RELAXED);
}
extern "C" int s9u_aus_in_want(void) {   // mic2a
    if (!__atomic_load_n(&gAusServing, __ATOMIC_ACQUIRE) || !gAus) return 0;
    return (__atomic_load_n(&gAus->want, __ATOMIC_ACQUIRE) & 2u) && __atomic_load_n(&gAusInHost, __ATOMIC_ACQUIRE) ? 1 : 0;
}
extern "C" int s9u_aus_in_ring(int open, int16_t **ring, uint32_t *frames, volatile uint64_t **written) {   // mic2a
    if (!open) {__atomic_store_n(&gAusInOpen, 0u, __ATOMIC_RELEASE); return 0;}
    if (!s9u_aus_in_want() || !gAusMd[2] || !gAusCtl) {__atomic_add_fetch(&gAusInStat[3], 1u, __ATOMIC_RELAXED); return -1;}
    *ring = static_cast<int16_t *>(gAusMd[2]->getBytesNoCopy()); *frames = S9U_AUS_RING; *written = &gAusCtl->in_written;
    __atomic_store_n(&gAusInOpen, 1u, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gAusInStat[2], 1u, __ATOMIC_RELAXED);
    return 0;
}
extern "C" void s9u_aus_in_counts(uint32_t c[7]) {   // mic2a: counters only (kern.s9u_micsv): no ring, no sample
    for (unsigned i = 0; i < 4; ++i) c[i] = __atomic_load_n(&gAusInStat[i], __ATOMIC_RELAXED);
    const ShengAudioDiag *dg = gAusCtl ? reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(gAusCtl) + SHENG_AUDIO_DIAG_OFFSET) : nullptr;
    c[4] = dg ? dg->in_misses : 0xffffffffu; c[5] = dg ? (uint32_t)dg->behind_min : 0; c[6] = dg ? (uint32_t)dg->behind_max : 0;
}
extern "C" void s9u_aus_hal_counts(uint32_t h[36]) {   // mic2b: counters only (kern.s9u_michal): no ring, no sample
    for (unsigned i = 0; i < 36; ++i) h[i] = 0;
    for (unsigned i = 0; i < 6; ++i) h[12 + i] = (uint32_t)native_audio_service[i];
    if (!gAusCtl) return;
    const uint8_t *pg = reinterpret_cast<const uint8_t *>(gAusCtl);
    const volatile uint32_t *m = reinterpret_cast<const volatile uint32_t *>(pg + S9U_MICHAL_OFFSET);
    for (unsigned i = 0; i < 12; ++i) h[i] = m[i];
    const ShengAudioDiag *dg = reinterpret_cast<const ShengAudioDiag *>(pg + SHENG_AUDIO_DIAG_OFFSET);
    h[18] = dg->loads; h[19] = dg->count;
    const ShengAudioTrace *tr = reinterpret_cast<const ShengAudioTrace *>(pg + SHENG_AUDIO_TRACE_OFFSET);
    const uint32_t tn = tr->count < SHENG_AUDIO_TRACE_SLOTS ? tr->count : SHENG_AUDIO_TRACE_SLOTS;
    h[20] = tn;
    for (uint32_t i = 0, k = 0; i < tn && k < 7; ++i) {
        const uint32_t sel = tr->entry[i][0], info = tr->entry[i][1];
        if ((info >> 24) < 6u || (info >> 24) > 8u || !(info & 2u)) continue;
        h[22 + 2 * k] = sel; h[23 + 2 * k] = info; h[21] = ++k;
    }
}
extern "C" uint64_t s9u_aus_now_frames(void) {   // mic2a: the play position on the boot's one timeline (ShengAudioAbi.h)
    if (!gAusCtl || !gAusCtl->ticks_per_frame_q32) return 0;
    const uint64_t now = mach_absolute_time(), anchor = gAusCtl->in_anchor_host;
    return now > anchor ? (uint64_t)(((__uint128_t)(now - anchor) << 32) / gAusCtl->ticks_per_frame_q32) : 0;
}

extern "C" void sheng_adsp_probe(void) {
#if THOR_ADSP_LOCK
#ifdef THOR_ADSP_START
    if (thor_aud_early) thor_aud_early();   // thor-aud=30 and 38: the output device does not wait for the DSP
#endif
    if (thor_adsp_probe()) return;   // thor-adsp set: adsp=, s9adsp= and the S9U audio probes are ignored
    ausStart();
    unsigned given = 0;
    uint32_t refused = 0;
    if (PE_parse_boot_argn("adsp", &given, sizeof given) && given) refused = THOR_ADSP_R_ADSP;
    else if (PE_parse_boot_argn("s9adsp", &given, sizeof given) && given) refused = THOR_ADSP_R_S9ADSP;
    if (refused) {
        thorRefuse(THOR_ADSP_KIND_ARG, refused);
        IOLog("[thor adsp] %s=%u refused: the ADSP is not started on Thor\n", refused == THOR_ADSP_R_ADSP ? "adsp" : "s9adsp", given);
        return;
    }
    s9u_aud_start();
    return;
#endif
    // Both master switches are mandatory, even for delayed S9U probes.
    unsigned mode = 0, audio = 0, at = 0;
    if (!PE_parse_boot_argn("adsp", &mode, sizeof mode) || mode != 2 ||
        !PE_parse_boot_argn("audio", &audio, sizeof audio) || !audio) return;
    if (PE_parse_boot_argn("s9adsp", &at, sizeof at) && at) {
        if (native_s9u_adsp[0] || native_adsp_stats[0]) return;
        gS9u = true;
        native_s9u_adsp[0] = 1;
        gClientLock = IOLockAlloc();
        gAmpCmdLock = IOLockAlloc();   // mic2i: ampCommand fails closed without it
        if (gClientLock && gAmpCmdLock) sheng_qrtr_start_s9u();   // the router link registers before the DSP can open it (S9U domain list)
        static const ShengAdspClient gpr = {gprState, gprReceive};
        if (gClientLock && gAmpCmdLock) gGpr = sheng_adsp_channel("adsp_apps", 512, 8, 0, &gpr, nullptr);
        thread_t thread = nullptr;
        if (!gClientLock || !gGpr || kernel_thread_start(adspThread, reinterpret_cast<void *>((uintptr_t)at), &thread) != KERN_SUCCESS) {
            native_s9u_adsp[0] = -7; fail(StMapped, -7); return;
        }
        thread_deallocate(thread);
        ausStart();
        return;
    }
    s9u_aud_start();   // s9aud only; never fall through to the Xiaomi carve-outs or charger
}
