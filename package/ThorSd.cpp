// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor microSD slot, read only (boot argument thor-sd, default 0: thor_sd_probe returns before anything). Levels, sources, command
// list and guards: ThorSd.h. This file: windows, the one device store behind the guard, RPMh votes for L9B and L8B, and the worker that
// watches the slot and publishes the disk (ThorSdDisk.cpp). Polled transfers through the data port: no DMA, no SMMU, no interrupt.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ThorSd.h"
#include "AppsSmmuLock.h"     // TCS 2 owner lock
#include "BoardClasses.h"
#include <mach/kmod.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
volatile uint32_t *volatile native_thor_sd;   // TSD_WORDS words ([thor sd] row, BootLog.c)
void thor_sd_probe(void);
bool thor_sd_guard(unsigned w, uint32_t off, unsigned width, uint32_t value);
bool thor_sd_store(unsigned w, uint32_t off, unsigned width, uint32_t value);
int thor_sd_read(uint64_t lba, uint32_t count, void *out);
void thor_sd_eject(void);
void thor_sd_disk_static_init(void) __asm__("__GLOBAL__sub_I_ThorSdDisk.cpp");
IOService *thor_sd_disk_create(IOService *provider, uint64_t blocks);
void thor_sd_disk_offline(IOService *disk);
}

namespace {
struct Io {
    uint32_t r(uint32_t off, unsigned width);
    void w(uint32_t off, unsigned width, uint32_t value);
    bool clock(unsigned plan);
    void us(unsigned n) {if (n >= 1000u) IOSleep(n / 1000u); else IODelay(n);}
};
// Everything lives in one heap block, so that the feature costs one pointer of __DATA when it is off.
struct Sd {
    volatile uint32_t k[TSD_WORDS];
    unsigned level;
    IOLock *lock;                       // the controller and the card
    IOMemoryMap *map[THOR_SD_NWIN];
    uintptr_t va[THOR_SD_NWIN];
    uint32_t arg, mode;                 // last ARGUMENT and TRANSFER_MODE stored
    uint32_t l8, l9;
    QcomRscLayout layout;
    bool request;                       // an RPMh request is open: its address and value
    uint32_t reqAddress, reqValue;
    volatile uint32_t ejected;
    Io io;
    ThorSdCard<Io> card;
    Sd() : card(io) {}
};
Sd *g;

__attribute__((noinline)) bool mapWindow(unsigned w) {
    if (w >= THOR_SD_NWIN || g->va[w]) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(thor_sd_win_phys[w], thor_sd_win_bytes[w]);
    if (!memory) return false;
    const bool rw = w < THOR_SD_W_RW && g->level >= 2;
    g->map[w] = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (rw ? 0 : kIOMapReadOnly));
    memory->release();
    g->va[w] = g->map[w] ? static_cast<uintptr_t>(g->map[w]->getVirtualAddress()) : 0;
    return g->va[w] != 0;
}
uint32_t rd(unsigned w, uint32_t off, unsigned width = 4) {
    if (w >= THOR_SD_NWIN || !g->va[w] || (off & (width - 1u)) || off + width > thor_sd_win_bytes[w]) return ~0u;
    const uintptr_t at = g->va[w] + off;
    return width == 1 ? *reinterpret_cast<volatile uint8_t *>(at) : width == 2 ? *reinterpret_cast<volatile uint16_t *>(at) :
           *reinterpret_cast<volatile uint32_t *>(at);
}
uint32_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000ull);}
}  // namespace

extern "C" __attribute__((noinline)) bool thor_sd_guard(unsigned w, uint32_t off, unsigned width, uint32_t value) {
    if (g->level < 2u || w >= THOR_SD_W_RW || !g->va[w] || (off & (width - 1u)) || off + width > thor_sd_win_bytes[w]) return false;
    if (w == THOR_SD_W_RSC)
        return width == 4u && g->request && thor_sd_vote_ok(g->l8, g->l9, g->reqAddress, g->reqValue) &&
               thor_sd_rsc_ok(&g->layout, off, value, g->reqAddress, g->reqValue);
    const bool rmw = w == THOR_SD_W_GCC || w == THOR_SD_W_PIN || off == SDR_VENDOR || off == SDR_VENDOR3 || off == SDR_DLL;
    return thor_sd_store_ok(g->level, w, off, width, value, rmw ? rd(w, off) : g->arg, g->mode);
}
// The only device store in this file.
extern "C" __attribute__((noinline)) bool thor_sd_store(unsigned w, uint32_t off, unsigned width, uint32_t value) {
    if (!thor_sd_guard(w, off, width, value)) {
        g->k[TSD_REFUSED] = g->k[TSD_REFUSED] + 1u;
        g->k[TSD_LAST] = 0xf0000000u | w << 24 | off;
        return false;
    }
    const uintptr_t at = g->va[w] + off;
    if (width == 1) *reinterpret_cast<volatile uint8_t *>(at) = static_cast<uint8_t>(value);
    else if (width == 2) *reinterpret_cast<volatile uint16_t *>(at) = static_cast<uint16_t>(value);
    else *reinterpret_cast<volatile uint32_t *>(at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    if (w == THOR_SD_W_SDC && off == SDR_ARG) g->arg = value;
    if (w == THOR_SD_W_SDC && off == SDR_MODE) g->mode = value;
    return true;
}

namespace {
uint32_t Io::r(uint32_t off, unsigned width) {return rd(THOR_SD_W_SDC, off, width);}
void Io::w(uint32_t off, unsigned width, uint32_t value) {thor_sd_store(THOR_SD_W_SDC, off, width, value);}
bool Io::clock(unsigned plan) {
    if (plan == 0 && !(thor_sd_store(THOR_SD_W_GCC, SDG_M, 4, THOR_SD_M) && thor_sd_store(THOR_SD_W_GCC, SDG_N, 4, THOR_SD_N) &&
                       thor_sd_store(THOR_SD_W_GCC, SDG_D, 4, THOR_SD_D))) return false;
    if (!thor_sd_store(THOR_SD_W_GCC, SDG_CFG, 4, (rd(THOR_SD_W_GCC, SDG_CFG) & ~THOR_SD_CFG_MASK) | thor_sd_plans[plan].cfg) ||
        !thor_sd_store(THOR_SD_W_GCC, SDG_CMD, 4, rd(THOR_SD_W_GCC, SDG_CMD) | 1u)) return false;
    for (unsigned i = 0; rd(THOR_SD_W_GCC, SDG_CMD) & 1u; ++i) {if (i >= 500u) return false; IODelay(1);}
    if ((rd(THOR_SD_W_GCC, SDG_CFG) & THOR_SD_CFG_MASK) != thor_sd_plans[plan].cfg) return false;
    if (!thor_sd_store(THOR_SD_W_GCC, SDG_APPS, 4, rd(THOR_SD_W_GCC, SDG_APPS) | 1u)) return false;
    for (unsigned i = 0; rd(THOR_SD_W_GCC, SDG_APPS) & THOR_SD_BRANCH_OFF; ++i) {if (i >= 500u) return false; IODelay(1);}
    return true;
}

// One RPMh request through TCS 2, acknowledged by the AOP (as ThorBpwr.cpp vote).
bool vote(uint32_t address, uint32_t value) {
    if (!thor_sd_vote_ok(g->l8, g->l9, address, value)) return false;
    AppsSmmuLock owner;
    if (!owner.ready() || !sm8550_apps_smmu_lock) return false;
    const QcomRscLayout &l = g->layout;
    const uint32_t tcs = 0xd00u + l.tcs_stride * 2u, statusOff = tcs + l.cmd_data + 4u;
    for (unsigned i = 0; !(rd(THOR_SD_W_RSC, tcs + l.status) & 1u); ++i) {if (i >= 100u) return false; IODelay(50);}
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_active_request(&l, 2, &address, &value, 1, w, 16);
    if (n != 9u) return false;
    g->reqAddress = address; g->reqValue = value; g->request = true;
    bool sent = true, done = false;
    for (unsigned i = 0; i < n && sent; ++i) sent = thor_sd_store(THOR_SD_W_RSC, 0xd00u + w[i].offset, 4, w[i].value);
    bool cleared = false;
    for (unsigned i = 0; sent && !done && i < 2000u; ++i) {
        const uint32_t status = rd(THOR_SD_W_RSC, statusOff);
        if (!(status & 1u << 16)) cleared = true;
        done = (rd(THOR_SD_W_RSC, 0xd00u + l.irq_status) & 4u) || (cleared && (status & 1u << 16));
        if (!done) IODelay(50);
    }
    const unsigned m = qcom_rpmh_finish(&l, 2, w, 16);
    for (unsigned i = 0; i < m; ++i) thor_sd_store(THOR_SD_W_RSC, 0xd00u + w[i].offset, 4, w[i].value);
    g->request = false;
    g->k[TSD_VOTE] = g->k[TSD_VOTE] << 1 | (done ? 1u : 0u);
    return done;
}
// Both rails off long enough for a card left in 1.8 V signalling by Linux or the firmware to forget it, then on. Card supply first.
bool powerCycle() {
    if (!vote(g->l9 + 4u, 0) || !vote(g->l8 + 4u, 0)) return false;
    IOSleep(50);
    const uint32_t rails[2] = {g->l9, g->l8};
    for (uint32_t rail : rails) if (!vote(rail + 8u, 7u) || !vote(rail, 2960u) || !vote(rail + 4u, 1u)) return false;
    IOSleep(10);
    return true;
}
bool survey() {
    if (!mapWindow(THOR_SD_W_GCC) || !mapWindow(THOR_SD_W_PIN) || !mapWindow(THOR_SD_W_DB)) return false;
    g->k[TSD_GCC_APPS] = rd(THOR_SD_W_GCC, SDG_APPS); g->k[TSD_GCC_AHB] = rd(THOR_SD_W_GCC, SDG_AHB); g->k[TSD_GCC_CFG] = rd(THOR_SD_W_GCC, SDG_CFG);
    g->k[TSD_PIN] = rd(THOR_SD_W_PIN, 0);
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(thor_sd_win_bytes[THOR_SD_W_DB]));
    if (!db) return false;
    for (uint32_t i = 0; i < thor_sd_win_bytes[THOR_SD_W_DB]; i += 4) {const uint32_t v = rd(THOR_SD_W_DB, i); memcpy(db + i, &v, 4);}
    QcomRpmhResource a = {}, b = {};
    const bool found = !qcom_cmd_db_find(db, thor_sd_win_bytes[THOR_SD_W_DB], "ldob8", &a) && !qcom_cmd_db_find(db, thor_sd_win_bytes[THOR_SD_W_DB], "ldob9", &b);
    IOFreeData(db, thor_sd_win_bytes[THOR_SD_W_DB]);
    g->map[THOR_SD_W_DB]->release(); g->map[THOR_SD_W_DB] = nullptr; g->va[THOR_SD_W_DB] = 0;
    g->k[TSD_L8] = g->l8 = a.address; g->k[TSD_L9] = g->l9 = b.address;
    if (!found || !thor_sd_rail_address_ok(a.address, b.address)) return false;
    // A register read behind a stopped clock hangs the bus: look at the controller only when its bus clock runs.
    if (!(g->k[TSD_GCC_AHB] & THOR_SD_BRANCH_OFF) && mapWindow(THOR_SD_W_SDC)) g->k[TSD_PRESENT] = rd(THOR_SD_W_SDC, SDR_PRESENT);
    return true;
}
bool bringUp() {
    if (!mapWindow(THOR_SD_W_RSC) || (!g->va[THOR_SD_W_SDC] && !mapWindow(THOR_SD_W_SDC))) return false;
    g->layout = qcom_rsc_layout(rd(THOR_SD_W_RSC, 0));
    if (!powerCycle()) return false;
    if (!thor_sd_store(THOR_SD_W_PIN, 0, 4, (rd(THOR_SD_W_PIN, 0) & ~THOR_SD_PIN_MASK) | THOR_SD_PIN_VALUE)) return false;
    if (!thor_sd_store(THOR_SD_W_GCC, SDG_AHB, 4, rd(THOR_SD_W_GCC, SDG_AHB) | 1u)) return false;
    for (unsigned i = 0; rd(THOR_SD_W_GCC, SDG_AHB) & THOR_SD_BRANCH_OFF; ++i) {if (i >= 500u) return false; IODelay(1);}
    if (!g->io.clock(0)) return false;
    return g->card.controller();
}
void cardRows() {
    volatile uint32_t *k = g->k;
    k[TSD_STEP] = g->card.step; k[TSD_OCR] = g->card.ocr; k[TSD_MB] = static_cast<uint32_t>(g->card.blocks >> 11);
    k[TSD_KHZ] = g->card.khz; k[TSD_ERRORS] = g->card.errors; k[TSD_LAST] = g->card.last;
}

// Looks for a card every 3 s, for a pulled card every 2 s. The slot's detect switch hangs on a PMIC pin and is not used.
void sdThread(void *, wait_result_t) {
    volatile uint32_t *const k = g->k;
    while (uptimeMs() < 45000u) IOSleep(500);
    if (!survey()) {k[TSD_STATE] = static_cast<uint32_t>(-1); thread_terminate(current_thread()); return;}
    k[TSD_STATE] = 2;
    if (g->level < 2) {thread_terminate(current_thread()); return;}
    IOLockLock(g->lock);
    bool up = bringUp();
    IOLockUnlock(g->lock);
    cardRows();
    if (!up) {k[TSD_STATE] = static_cast<uint32_t>(-2); thread_terminate(current_thread()); return;}
    k[TSD_STATE] = 3;
    IOService *provider = nullptr;
    if (g->level >= 3) {
        const OSReturn rc = OSKextRegisterBoardClasses(g_kernel_kmod_info.name, thor_sd_disk_static_init);
        OSDictionary *match = rc ? nullptr : IOService::serviceMatching("IOPlatformExpertDevice");
        provider = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
        if (!provider) {k[TSD_STATE] = static_cast<uint32_t>(-3); thread_terminate(current_thread()); return;}
    }
    for (unsigned failures = 0;;) {
        IOLockLock(g->lock);
        const thor_sd_result found = g->card.identify();
        const uint64_t blocks = g->card.blocks;
        IOLockUnlock(g->lock);
        cardRows();
        if (found != SD_OK) {
            if (found == SD_FAILED && ++failures >= 5u) {k[TSD_STATE] = static_cast<uint32_t>(-4); IOSleep(60000); failures = 0;}
            else k[TSD_STATE] = 4;
            if (found == SD_FAILED) {IOLockLock(g->lock); up = powerCycle() && g->card.controller(); IOLockUnlock(g->lock);}
            IOSleep(3000);
            continue;
        }
        failures = 0;
        k[TSD_CARDS] = k[TSD_CARDS] + 1u;
        k[TSD_STATE] = 5;
        g->ejected = 0;
        IOService *disk = provider ? thor_sd_disk_create(provider, blocks) : nullptr;
        if (disk) k[TSD_STATE] = 6;
        for (;;) {
            IOSleep(2000);
            IOLockLock(g->lock);
            const bool alive = g->card.alive() || g->card.alive();
            if (!alive) g->card.ready = false;
            IOLockUnlock(g->lock);
            cardRows();
            if (disk && (!alive || g->ejected)) {
                thor_sd_disk_offline(disk);
                disk->terminate();
                disk->release();
                disk = nullptr;
                k[TSD_STATE] = 7;
            }
            if (!alive) break;      // after an eject the card stays hidden until it is pulled
        }
        IOLockLock(g->lock);
        up = powerCycle() && g->card.controller();
        IOLockUnlock(g->lock);
    }
}
}  // namespace

// For ThorSdDisk.cpp. 0 or -1.
extern "C" int thor_sd_read(uint64_t lba, uint32_t count, void *out) {
    IOLockLock(g->lock);
    const bool ok = g->card.read(lba, count, static_cast<uint8_t *>(out));
    IOLockUnlock(g->lock);
    if (ok) g->k[TSD_READS] = g->k[TSD_READS] + 1u;
    return ok ? 0 : -1;
}
extern "C" void thor_sd_eject(void) {g->ejected = 1;}

extern "C" void thor_sd_probe(void) {
    unsigned level = 0;
    if (!PE_parse_boot_argn("thor-sd", &level, sizeof level) || level < 1 || level > 3 || g) return;
    void *memory = IOMallocZero(sizeof(Sd));
    if (!memory) return;
    Sd *s = new (memory) Sd();
    s->lock = IOLockAlloc();
    if (!s->lock) return;
    s->level = level;
    s->k[TSD_LEVEL] = level; s->k[TSD_STATE] = 1;
    g = s;
    native_thor_sd = s->k;
    thread_t thread = nullptr;
    if (kernel_thread_start(sdThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else s->k[TSD_STATE] = static_cast<uint32_t>(-9);
}
