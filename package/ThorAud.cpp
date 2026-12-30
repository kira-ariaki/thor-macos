// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor audio (boot argument thor-aud, default 0: nothing runs; ThorAud.h has the levels). Linked in a start build only and reached only
// from thor_adsp_bringup (thor-adsp=2), after the battery client and before the DSP's release. The DSP session belongs to AdspProbe.cpp:
// this file registers the channel adsp_apps and sends through sheng_adsp_send, whose filter passes only packets of ThorAudGpr.h. A fault
// here ends the sound and leaves the battery client alone. Order and fault handling: ThorAudCore.h. Registers: ThorAudHw.h.
// Own hardware access: the eight windows of ThorAudHw.h, one RPMh vote for ldob15 at 1.8 V (the device tree's fixed value) on TCS 2, and the
// pass-through of the DSP's three streams in the apps SMMU. The buffer the DSP reads and writes is
// reserved at early boot from the free memory below 4 GiB (thor_aud_reserve), with thor-aud=3..8, 18, 28, 38, 48 and 58 only.
// No speaker amplifier access: with thor-aud=6 and up ThorSpk.cpp does it, called from ThorAudCore.h. Volume and mute are the plug-in's (hal/ShengAudioPlugIn.c); samples are clamped to -6 dBFS by S9uAus.h.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "ShengAdsp.h"
#include "ThorAud.h"
#include "ThorAudCore.h"
#include "S9uAus.h"
#include "QcomRpmh.h"
#include "SmmuBypass.h"
#include "AppsSmmuLock.h"

extern "C" {
volatile uint32_t native_thor_aud[TAU_WORDS];
void thor_aud_start(void);
const S9uAusOps *thor_aud_ops(void);
uint32_t thor_aud_start_ms(void);
void thor_aud_early(void);
// AdspProbe.cpp
int thor_aus_start(uint32_t at);
// ThorSpk.cpp
int thor_spk_survey(void);
void thor_spk_survey_lpi(void);
const ThorSpkOps *thor_spk_prepare(unsigned level, unsigned vol);
int s9u_aus_in_want(void);
int s9u_aus_in_ring(int open, int16_t **ring, uint32_t *frames, volatile uint64_t **written);
uint64_t s9u_aus_now_frames(void);
// XNU arm64, as in AppleARMBacklight.cpp: the loader's free runs outside the kernel's window, the call that makes one page a kernel page
// (mapped, read probed, marked; ml_adopt_outside_memory then leaves it alone), and the aperture's address of a page and back.
bool arm_vm_outside_range(unsigned int index, uint64_t *base, uint64_t *end);
int pmap_adopt_outside_page(unsigned int pn);
vm_offset_t phystokv(uint64_t pa);
uint64_t kvtophys(vm_offset_t va);
void thor_aud_reserve(void);
}

namespace {
volatile uint32_t *const k = native_thor_aud;
ThorAud gA;
IOLock *gLock;
ShengAdspChannel *gChannel;
uint32_t gEvent, gServing;
bool gAlways;   // thor-aud=30 and 38: the device exists without the session, and no fault takes it away
constexpr uint32_t kLowPage = 4096;
struct Win {volatile uint8_t *va;} gWin[TAH_WINDOWS];

uint64_t nowMs(void *) {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000u;}
volatile uint8_t *mapDevice(uint64_t phys, uint32_t bytes, IOMemoryMap **keep) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, bytes);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    *keep = map;
    return map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;
}
uint32_t load(volatile uint8_t *va, uint32_t off) {return *reinterpret_cast<volatile uint32_t *>(va + off);}
void store(volatile uint8_t *va, uint32_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(va + off) = v;
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

// ---- ThorAudHw.h ----
uint32_t hwRd(void *, unsigned w, uint32_t off) {return load(gWin[w].va, off);}
void hwWr(void *, unsigned w, uint32_t off, uint32_t v) {store(gWin[w].va, off, v);}
void hwUs(void *, uint32_t us) {if (us <= 100) IODelay(us); else IOSleep((us + 999) / 1000);}

// ---- ThorAudCore.h ----
int audSend(void *, const void *packet, uint32_t bytes) {return sheng_adsp_send(gChannel, packet, bytes);}
void audWake() {__atomic_store_n(&gEvent, 1u, __ATOMIC_RELEASE); thread_wakeup((event_t)&gEvent);}
void audWait(void *, uint32_t ms) {
    if (__atomic_exchange_n(&gEvent, 0u, __ATOMIC_ACQ_REL)) return;
    assert_wait_timeout((event_t)&gEvent, THREAD_UNINT, ms, kMillisecondScale);
    if (__atomic_exchange_n(&gEvent, 0u, __ATOMIC_ACQ_REL)) {clear_wait(current_thread(), THREAD_AWAKENED); return;}
    thread_block(THREAD_CONTINUE_NULL);
    __atomic_store_n(&gEvent, 0u, __ATOMIC_RELEASE);
}
void audLock(void *, int take) {if (take) IOLockLock(gLock); else IOLockUnlock(gLock);}
void audSync(void *, void *at, uint32_t bytes) {
#if defined(__aarch64__)
    const uintptr_t end = reinterpret_cast<uintptr_t>(at) + bytes;
    for (uintptr_t a = reinterpret_cast<uintptr_t>(at) & ~uintptr_t(63); a < end; a += 64) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)at; (void)bytes; __sync_synchronize();
#endif
}
// ldob15, the codec's 1.8 V: mode, voltage, enable, each an acknowledged request on TCS 2, which the other Thor rails use under this lock too.
int audRail(void *) {
    constexpr uint32_t kDbBytes = 0x20000, kTcsBlock = 0xd00, kTcs = 2, kDone = 1u << 16;
    IOMemoryMap *dbMap = nullptr, *rscMap = nullptr;
    volatile uint8_t *dbVa = mapDevice(0x81c60000ULL, kDbBytes, &dbMap), *rsc = mapDevice(0x17a20000ULL, 0x10000, &rscMap);
    uint8_t *db = dbVa ? static_cast<uint8_t *>(IOMallocData(kDbBytes)) : nullptr;
    QcomRpmhResource rail = {};
    uint32_t got = 0;
    if (db) {
        for (uint32_t i = 0; i < kDbBytes; i += 4) {const uint32_t w = load(dbVa, i); memcpy(db + i, &w, 4);}
        if (!qcom_cmd_db_find(db, kDbBytes, "ldob15", &rail) && rail.address == 0x40b00u) got = 1;   // as read on this Thor ([thor wcn] C row, T91A)
        IOFreeData(db, kDbBytes);
    }
    if (got && rsc) {
        const QcomRscLayout l = qcom_rsc_layout(load(rsc, 0));
        const uint32_t base = kTcsBlock + l.tcs_stride * kTcs, status = base + l.cmd_data + 4u;
        const uint32_t request[3][2] = {{8, 7}, {0, 1800}, {4, 1}};
        AppsSmmuLock owner;
        for (unsigned r = 0; r < 3 && owner.ready() && sm8550_apps_smmu_lock; ++r) {
            unsigned i = 0;
            while (!(load(rsc, base + l.status) & 1u) && i < 200) {IODelay(50); ++i;}
            if (i == 200) break;
            const uint32_t address = rail.address + request[r][0], value = request[r][1];
            QcomRpmhWrite w[16];
            const unsigned n = qcom_rpmh_active_request(&l, kTcs, &address, &value, 1, w, 16);
            if (!n) break;
            // A completed bit left by the request before does not count; the TCS's interrupt bit does when it read clear before the trigger (as thorVote).
            bool clear = false, irqClear = false, done = false;
            for (i = 0; i < n; ++i) {
                if (i == n - 1) {
                    clear = !(load(rsc, status) & kDone);
                    for (unsigned look = 0; look < 20 && !(irqClear = !(load(rsc, kTcsBlock + l.irq_status) & 1u << kTcs)); ++look) IODelay(50);
                }
                store(rsc, kTcsBlock + w[i].offset, w[i].value);
            }
            for (i = 0; i < 400 && !done; ++i) {   // 20 ms at most
                IODelay(50);
                const bool set = load(rsc, status) & kDone;
                done = (set && clear) || (irqClear && (load(rsc, kTcsBlock + l.irq_status) & 1u << kTcs));
                if (!set) clear = true;
            }
            const unsigned m = qcom_rpmh_finish(&l, kTcs, w, 16);
            for (i = 0; i < m; ++i) store(rsc, kTcsBlock + w[i].offset, w[i].value);
            if (!done) break;
            got |= 2u << r;
        }
    }
    if (dbMap) dbMap->release();
    if (rscMap) rscMap->release();
    k[TAU_RAIL] = got;
    if (got == 0xf) IOSleep(5);
    return got == 0xf ? 0 : -1;
}
int audInWant(void *) {return s9u_aus_in_want();}
int audInRing(void *, int open, int16_t **ring, uint32_t *frames, volatile uint64_t **written) {return s9u_aus_in_ring(open, ring, frames, written);}
uint64_t audNow(void *) {return s9u_aus_now_frames();}
const ThorAudOps gAudOps = {nullptr, audSend, audWait, audLock, nowMs, audSync, audRail, audInWant, audInRing, audNow};

void state(void *, int up) {tac_up(&gA, up); audWake();}
void receive(void *, const uint8_t *data, uint32_t length) {tac_receive(&gA, data, length); audWake();}

// ---- the service thread's operations ----
// With gAlways a start is never refused and a period never fails: before the session serves, and after a fault, it is taken and thrown away,
// so the audio server's clock and its clients go on. The wish for output stays, so sound that is under way is heard once the session serves.
int opPower(void *, int on) {
    const int r = tac_power(&gA, on);
    audWake();
    return gAlways && on > 0 && (r < 0 || !__atomic_load_n(&gServing, __ATOMIC_ACQUIRE)) ? 0 : r;
}
int opWrite(void *, const int16_t *frames, uint32_t count, uint64_t) {const int r = tac_write(&gA, frames, count); return gAlways ? 0 : r;}
const S9uAusOps gOps = {opPower, opWrite, nullptr};

// Free stream slot 9 counts as taken, as in VideoProbe.cpp thorPick: another driver on this SoC got an external abort there. Alone, sound gets 6 to 8.
uint32_t smmuRd(void *c, unsigned off) {
    const uint32_t v = load(static_cast<volatile uint8_t *>(c), off);
    return off == 0x800u + 4u * 9u && !(v >> 31) ? 0x80007fffu : v;
}
void smmuWr(void *c, unsigned off, uint32_t v) {store(static_cast<volatile uint8_t *>(c), off, v);}
// The DSP's streams (device tree: 0x1001 mask 0x80, 0x1061) reach physical memory, as on the other boards of this port.
bool smmu(uint64_t phys) {
    static const uint16_t streams[3] = {0x1001, 0x1081, 0x1061};
    IOMemoryMap *map = nullptr;
    volatile uint8_t *va = mapDevice(0x15000000ULL, 0xd0000, &map);
    uint32_t ok = 0, why = va ? 0u : 1u;
    const char *text = nullptr;
    if (va) {
        const struct smmu_io io = {const_cast<uint8_t *>(va), smmuRd, smmuWr};
        AppsSmmuLock owner;
        if (!owner.ready() || !sm8550_apps_smmu_lock) why = 2;
        for (unsigned i = 0; i < 3 && !why; ++i) {
            const struct smmu_plan plan = smmu_plan_bypass(&io, streams[i], phys, THOR_AUD_SHM_BYTES);
            const char *error = plan.error ? plan.error : smmu_configure_bypass(&io, &plan, streams[i]);
            if (error) {why = static_cast<uint32_t>(streams[i]) << 4 | (plan.error ? 3u : 4u); text = error;}
            else ok |= 1u << i;
        }
    }
    if (map) map->release();
    if (text) IOLog("[thor aud] SMMU stream %x: %s\n", why >> 4, text);   // the lock is free again
    k[TAU_SMMU] = ok;
    if (ok != 7) {k[TAU_BUF] = static_cast<uint32_t>(TAB_E_SMMU); k[TAU_BUF_WHY] = why;}
    return ok == 7;
}
// 32 KiB below 4 GiB, contiguous and aligned to its size: the DSP's address has 32 bits of it, bit 32 is the stream. IOKit cannot give that
// here: a contiguous request searches vm_pages[] from its start, which lies above 4 GiB on this board, and ends at the first page; the
// adopted low pages are not in that array. thor_aud_reserve took the pages at early boot. They stay reserved until the reboot, since the
// DSP keeps them mapped. Their only mapping is the kernel's physical aperture: normal, cacheable, so audSync is needed and enough.
uint64_t gLowPa;
bool lowFail(int step, uint32_t why) {k[TAU_BUF] = static_cast<uint32_t>(step); k[TAU_BUF_WHY] = why; return false;}
bool buffer() {
    if (!gLowPa) return false;   // TAU_BUF has the reason since early boot
    const vm_offset_t va = phystokv(gLowPa);
    k[TAU_PHYS] = static_cast<uint32_t>(gLowPa);
    if (gLowPa >> 32 || (gLowPa & (THOR_AUD_SHM_BYTES - 1))) return lowFail(TAB_E_ADDRESS, static_cast<uint32_t>(gLowPa >> 32));
    for (uint32_t at = 0; at < THOR_AUD_SHM_BYTES; at += kLowPage) if (kvtophys(va + at) != gLowPa + at) return lowFail(TAB_E_CONTIGUOUS, at);
    gA.shm = reinterpret_cast<uint8_t *>(va);
    memset(gA.shm, 0, THOR_AUD_SHM_BYTES);
    audSync(nullptr, gA.shm, THOR_AUD_SHM_BYTES);
    gA.dsp = gLowPa | 1ULL << 32;
    if (!smmu(gLowPa)) return false;
    k[TAU_BUF] = TAB_READY;
    return true;
}
void record() {
    const ThorAudHw &h = gA.hw;
    k[TAU_SESSION] = static_cast<uint32_t>(gA.state); k[TAU_ERROR] = static_cast<uint32_t>(gA.error); k[TAU_KIND] = static_cast<uint32_t>(gA.failed_kind);
    k[TAU_STATUS] = gA.status; k[TAU_CORE] = h.core; k[TAU_IDS] = (h.id[0][0] & 0xffffu) << 16 | (h.id[1][0] & 0xffffu);
    k[TAU_DEVS] = static_cast<uint32_t>(h.dev[0]) << 4 | h.dev[1]; k[TAU_REFUSED] = h.refused; k[TAU_REF_LAST] = h.refused_last; k[TAU_MISSES] = h.misses;
    k[TAU_OUTS] = gA.outs; k[TAU_WRITES] = gA.writes; k[TAU_DONE] = gA.write_done; k[TAU_DROPPED] = gA.dropped; k[TAU_INS] = gA.ins;
    k[TAU_READS] = gA.read_done; k[TAU_PEAK] = gA.in_peak; k[TAU_JUMPS] = gA.jumps; k[TAU_STRANGE] = gA.strange;
    k[TAU_JACK] = gA.jack_error ? ~0u : !gA.jack_on || gA.state != TAC_SERVING ? 0u : gA.plugged ? 2u : 1u;
    k[TAU_JACK_ERROR] = static_cast<uint32_t>(gA.jack_error); k[TAU_JACK_EVENTS] = gA.jack_events; k[TAU_HPH] = static_cast<uint32_t>(gA.hph);
}
bool windows() {   // ThorAudHw.h's; they stay mapped
    IOMemoryMap *keep = nullptr;
    for (unsigned w = 0; w < TAH_WINDOWS; ++w)
        if (!(gWin[w].va = mapDevice(thor_aud_windows[w].phys, thor_aud_windows[w].bytes, &keep))) return false;
    return true;
}
void audThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-aud");
    k[TAU_STATE] = 2;
    if (k[TAU_LEVEL] == THOR_AUD_LV_SURVEY) {
        if (!thor_spk_survey()) (void)tac_survey(&gA, thor_spk_survey_lpi);
        record();
        thread_terminate(current_thread());
        return;
    }
    bool ready = true;
    const unsigned level = thor_aud_level(k[TAU_LEVEL]);
    if (level >= THOR_AUD_LV_SPK && level <= THOR_AUD_LV_SPK_LAST) {   // without the microphone or the socket no window of ThorAudHw.h is mapped, no rail asked for
        gA.spk = thor_spk_prepare(level, static_cast<unsigned>(gA.spk_vol));
        gA.spk_silent = level == THOR_AUD_LV_SPK;
        ready = gA.spk && (!(gA.spk_mic || gA.jack_on) || windows()) && buffer();
        if (!ready) (void)tac_fail(&gA, TAC_E_PLATFORM);
    } else if (gA.level >= TAC_LV_CODEC) {
        ready = windows();
        if (ready && gA.level >= TAC_LV_OUT) ready = buffer();
        if (!ready) (void)tac_fail(&gA, TAC_E_PLATFORM);
    }
    if (ready && !tac_start(&gA) && gA.state == TAC_SERVING) {
        __atomic_store_n(&gServing, 1u, __ATOMIC_RELEASE);
        if (!gAlways) k[TAU_SERVICE] = static_cast<uint32_t>(thor_aus_start(0));
    }
    record();
    while (gA.state == TAC_SERVING && !gA.error) {
        (void)tac_step(&gA);
        record();
        audWait(nullptr, gA.in_on ? 5 : 20);
    }
    record();
    thread_terminate(current_thread());
}
}  // namespace

extern "C" const S9uAusOps *thor_aud_ops(void) {return gAlways || __atomic_load_n(&gServing, __ATOMIC_ACQUIRE) ? &gOps : nullptr;}

// How long the start of the output waits until it plays (AdspProbe.cpp). 0: it does not, as without thor-aud=28.
extern "C" uint32_t thor_aud_start_ms(void) {return gA.spk_ahead && __atomic_load_n(&gServing, __ATOMIC_ACQUIRE) ? THOR_AUD_START_MS : 0u;}

// thor-aud=30, 38, 48 and 58, from sheng_adsp_probe, before anything of the DSP is looked at: the service of the plug-in, in memory only.
extern "C" void thor_aud_early(void) {
    uint64_t value = 0;
    if (gAlways || !PE_parse_boot_argn("thor-aud", &value, sizeof value) || !thor_aud_always(value)) return;
    gLock = IOLockAlloc();
    if (!gLock) {k[TAU_STATE] = static_cast<uint32_t>(-2); return;}
    gA.o = gAudOps;
    gAlways = true;
    k[TAU_LEVEL] = static_cast<uint32_t>(value);
    k[TAU_SERVICE] = static_cast<uint32_t>(thor_aus_start(THOR_AUD_DEVICE_S));
    if (value == THOR_AUD_SILENT) k[TAU_STATE] = 3;
}

// Once, on the DSP thread, before the DSP runs. Never fails the DSP's start: without a channel there is only no sound.
extern "C" void thor_aud_start(void) {
    uint64_t value = 0;
    if (k[TAU_STATE] || !PE_parse_boot_argn("thor-aud", &value, sizeof value) || !value) return;
    const unsigned level = thor_aud_level(value);
    if (!level) {k[TAU_STATE] = static_cast<uint32_t>(-1); IOLog("[thor aud] thor-aud refused: 1 to 9, 18, 28, 30, 38, 48 and 58 are allowed\n"); return;}
    uint64_t vol = 0;
    if (PE_parse_boot_argn("thor-vol", &vol, sizeof vol) && !thor_aud_vol_ok(value, vol)) {k[TAU_STATE] = static_cast<uint32_t>(-1); IOLog("[thor aud] thor-vol refused: 1 to 4, with thor-aud=8, 18, 28, 38, 48 or 58\n"); return;}
    if (!gAlways) gA.o = gAudOps;
    gA.hw.io = {nullptr, hwRd, hwWr, hwUs};
    gA.level = level == THOR_AUD_LV_SURVEY ? static_cast<unsigned>(TAC_LV_ASK) : level >= THOR_AUD_LV_SPK ? static_cast<unsigned>(TAC_LV_OUT) : level > TAC_LV_IN ? static_cast<unsigned>(TAC_LV_IN) : level;
    gA.headset = level == 5;
    gA.spk_mic = thor_aud_mic(value);
    gA.spk_ahead = thor_aud_ahead(value);
    gA.jack_on = thor_aud_jack(value);
    gA.jack_out = value == THOR_AUD_JACK_OUT;
    gA.spk_vol = static_cast<int>(vol);
    k[TAU_LEVEL] = static_cast<uint32_t>(value);
    if (!gLock) gLock = IOLockAlloc();
    if (!gLock) {k[TAU_STATE] = static_cast<uint32_t>(-2); return;}
    static const ShengAdspClient callbacks = {state, receive};
    gChannel = sheng_adsp_channel("adsp_apps", 512, 20, 0, &callbacks, nullptr);
    if (!gChannel) {k[TAU_STATE] = static_cast<uint32_t>(-3); return;}
    k[TAU_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(audThread, nullptr, &thread) != KERN_SUCCESS) {k[TAU_STATE] = static_cast<uint32_t>(-4); return;}
    thread_deallocate(thread);
}

// Early boot, before ml_adopt_outside_memory (rank MIDDLE) hands the runs to the VM: the first aligned 32 KiB of a run below 4 GiB. A page
// somebody holds (the backlight's, rank THIRD): the next 32 KiB. A page the system refuses: the next run. Pages taken before such a
// refusal stay unused until the reboot, 8 tries at most. Without thor-aud=3..8 nothing is read, taken or written.
extern "C" void thor_aud_reserve(void) {
    uint64_t value = 0, base = 0, end = 0;
    if (!PE_parse_boot_argn("thor-aud", &value, sizeof value)) return;
    const unsigned level = thor_aud_level(value);
    if (level < TAC_LV_OUT || level > THOR_AUD_LV_SPK_LAST || gLowPa) return;
    constexpr uint64_t kBytes = THOR_AUD_SHM_BYTES, kLimit = 1ULL << 32;
    unsigned runs = 0, tries = 0, low = 0;
    int refused = 0;
    for (; tries < 8 && arm_vm_outside_range(runs, &base, &end); ++runs) {
        if (base >= kLimit) continue;
        ++low;
        if (end > kLimit) end = kLimit;
        for (uint64_t pa = (base + kBytes - 1) & ~(kBytes - 1); tries < 8 && pa < end && end - pa >= kBytes; pa += kBytes) {
            int kr = 0;
            ++tries;
            for (uint64_t at = 0; at < kBytes && !kr; at += kLowPage) kr = pmap_adopt_outside_page(static_cast<unsigned int>((pa + at) / kLowPage));
            if (!kr) {gLowPa = pa; k[TAU_PHYS] = static_cast<uint32_t>(pa); k[TAU_BUF] = TAB_RESERVED; k[TAU_BUF_WHY] = tries; return;}
            refused = kr;
            if (kr != KERN_ALREADY_IN_SET) break;
        }
    }
    if (tries) (void)lowFail(TAB_E_PAGE, static_cast<uint32_t>(refused));
    else (void)lowFail(!runs ? TAB_E_NO_RUNS : !low ? TAB_E_HIGH : TAB_E_SMALL, runs);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_FOURTH, thor_aud_reserve);
