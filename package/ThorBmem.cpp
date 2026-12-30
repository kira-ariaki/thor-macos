// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom display buffer, round T43 (boot argument thor-bmem=1; default 0: thor_bmem_probe returns before anything).
// DarwinBoot reserves 0x51C000 bytes of free low DRAM as loader data before ExitBootServices and hands the range over in
// /chosen/darwinboot-bdisp-buffer (patches-external/DarwinBoot BdispBuffer.h); this probe checks that the kernel can use it with
// the CPU. Pure logic (validation, allow-list, pattern, samples, rows): ThorBmem.h, host-tested by ThorBmemTests.cpp.
// One kernel thread, at uptime 40 s:
//   1. Read the record, darwinboot-memory-size, -outside-kept and -outside from /chosen; gPhysBase/gPhysSize; the runs the kernel
//      adopted (arm_vm_outside_range). thor_bmem_validate: refuse with a why bitmask unless the record is exactly the buffer, 16 KiB
//      aligned, inside the low bank below 4 GiB, and overlaps no splash/kept/outside range, no window, no adopted run, no managed page.
//   2. mapBuf (the one map site; thor_bmem_map_ok allow-list: only the validated range, only its size) cacheable (kIOMapCopybackCache).
//      Write thor_bmem_pattern over every word through store() (the one store site; thor_bmem_off_ok). clean_dcache to PoC. Read the
//      samples back through the cacheable map (cbad), release it.
//   3. mapBuf again with kIOMapInhibitCache; read the samples (bad); 10 s later read them again (re); release it.
// No device register is mapped or touched: no display controller, DSI, panel power, PMIC/SPMI, regulator, SMMU, GCC or RPMh. Nothing is
// kept after the thread ends (no buffer, no mapping). The bottom display stays off.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#define THOR_BMEM_CONST __attribute__((section("__DATA_CONST,__const")))
#include "ThorBmem.h"
#include "ThorSecond.h"   // T52 round B7b: the second display's record (its buffer and copy count), read only

extern "C" {
volatile uint32_t native_thor_bmem[THOR_BMEM_WORDS];   // TBM_* ([thor bmem] rows, BootLog.c)
void thor_bmem_probe(void);
uint32_t thor_bmem_b5_prepare(uint32_t *st, uint64_t *pa);   // round B5 (thor-bdisp=7): card into the validated buffer, verified, sealed
uint64_t thor_bmem_b5_sealed_pa(void);                       // the sealed buffer's pa, 0 when none
void thor_bmem_b7_start(volatile uint32_t *w);               // round B7b (thor-bdisp=9): the blit thread, once lit (ThorBdsi.h TB7 words)
void thor_bmem_b7_stop(volatile uint32_t *w);                // round B7b: the undo started: no blit from here on
void thor_bmem_b7_notify(void);                              // T56: the second display finished a copy (wakes the blit thread)
// osfmk/kern/thread.h declares it under MACH_KERNEL_PRIVATE only (BootLog.c, an osfmk-flag C file, calls it); the kernel exports it to the
// prelinked board objects. kernel_thread_start runs a thread at BASEPRI_KERNEL (81), above WindowServer: T52 threads ask for less.
kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority, thread_t *new_thread);
extern struct thor_second_rec *volatile native_thor_second __attribute__((weak_import));   // ThorSecond.cpp (read only)
extern unsigned long gPhysBase, gPhysSize;
bool arm_vm_outside_range(unsigned int index, uint64_t *base, uint64_t *end) __attribute__((weak_import));
boolean_t pmap_valid_page(ppnum_t pn) __attribute__((weak_import));
void clean_dcache(vm_offset_t addr, unsigned count, int phys) __attribute__((weak_import));   // osfmk/arm/caches.c: dc cvac to PoC
}

namespace {
volatile uint32_t *const k = native_thor_bmem;
uint64_t gValidated;          // the record's base, once thor_bmem_validate returned 0
uint32_t gWhy = 0xffffffffu;  // its why bits
// Who uses the buffer this boot: 0 nobody yet, 1 the thor-bmem=1 probe, 2 round B5. Claimed once (compare-exchange), never given back:
// the probe and B5 never both write the buffer.
uint32_t gOwner;
bool gSealed;                 // B5: the card is in, verified; from here on no store, unmap or release until reboot
uint64_t gSealedPa;
bool claim(uint32_t who) {uint32_t none = 0; return __atomic_compare_exchange_n(&gOwner, &none, who, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);}

struct Buf {IOMemoryDescriptor *md; IOMemoryMap *map; volatile uint8_t *va;};
// The one map site. Refuses anything but the validated range at its exact size.
bool mapBuf(Buf &b, uint64_t pa, uint64_t size, IOOptionBits cache) {
    b = {};
    if (!thor_bmem_map_ok(pa, size, gValidated, gWhy)) {k[TBM_STATE] = static_cast<uint32_t>(-5); return false;}
    b.md = IOMemoryDescriptor::withAddressRange(pa, size, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone), TASK_NULL);
    if (!b.md) return false;
    b.map = b.md->map(kIOMapAnywhere | cache);
    if (!b.map) {b.md->release(); b.md = nullptr; return false;}
    k[TBM_MAPS] = k[TBM_MAPS] + 1;
    b.va = reinterpret_cast<volatile uint8_t *>(b.map->getVirtualAddress());
    return b.va != nullptr;
}
void unmapBuf(Buf &b, uint32_t bit) {
    if (__atomic_load_n(&gSealed, __ATOMIC_ACQUIRE)) return;   // B5: sealed views stay until reboot
    if (b.map) b.map->release();
    if (b.md) b.md->release();
    if (b.map || b.md) k[TBM_UNMAPPED] = k[TBM_UNMAPPED] | bit;
    b = {};
}
// The one store site: a whole word inside the buffer, through a mapping of the validated range.
bool store(const Buf &b, uint64_t off, uint32_t value) {
    if (!b.va || !thor_bmem_off_ok(off) || __atomic_load_n(&gSealed, __ATOMIC_ACQUIRE)) return false;
    *reinterpret_cast<volatile uint32_t *>(b.va + off) = value;
    return true;
}
uint32_t load(const Buf &b, uint64_t off) {return *reinterpret_cast<const volatile uint32_t *>(b.va + off);}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t uptimeMs() {return static_cast<uint32_t>(uptimeUs() / 1000ull);}

// Mismatches over the samples; the first one's offset and value when first is set.
uint32_t readSamples(const Buf &b, uint32_t *count, bool first) {
    uint32_t bad = 0, n = 0;
    for (uint64_t off = 0; off < THOR_BMEM_SIZE; off += 4) {
        if (!thor_bmem_is_sample(off)) continue;
        ++n;
        const uint32_t v = load(b, off);
        if (v != thor_bmem_pattern(off)) {
            if (!bad && first) {k[TBM_BAD_OFF] = static_cast<uint32_t>(off); k[TBM_BAD_VAL] = v;}
            ++bad;
        }
    }
    if (count) *count = n;
    return bad;
}

OSData *chosenData(IORegistryEntry *chosen, const char *name) {return OSDynamicCast(OSData, chosen->getProperty(name));}

int managedPage(void *, uint64_t pa) {return pmap_valid_page(static_cast<ppnum_t>(pa >> PAGE_SHIFT)) ? 1 : 0;}

// The facts thor_bmem_validate reads (/chosen, the window, the adopted runs, the managed-page test). Returns /chosen retained (in.kept and
// in.outside point into it) or null; the caller releases it after validating.
IORegistryEntry *gather(thor_bmem_in &in, uint64_t *runs) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (chosen) {
        if (OSData *rec = chosenData(chosen, "darwinboot-bdisp-buffer")) {
            in.have_record = 1;
            in.record_len = rec->getLength();
            if (in.record_len == 16u) {
                const uint8_t *p = static_cast<const uint8_t *>(rec->getBytesNoCopy());
                in.base = thor_bmem_u64(p);
                in.size = thor_bmem_u64(p + 8);
            }
        }
        if (OSData *m = chosenData(chosen, "darwinboot-memory-size")) {
            if (m->getLength() == 8u) in.db_mem_size = thor_bmem_u64(static_cast<const uint8_t *>(m->getBytesNoCopy()));
        }
        if (OSData *t = chosenData(chosen, "darwinboot-memory-outside-kept")) {
            in.kept = static_cast<const uint8_t *>(t->getBytesNoCopy()); in.kept_len = t->getLength();
        }
        if (OSData *t = chosenData(chosen, "darwinboot-memory-outside")) {
            in.outside = static_cast<const uint8_t *>(t->getBytesNoCopy()); in.outside_len = t->getLength();
        }
    }
    in.win_base = gPhysBase;
    in.win_size = gPhysSize;
    uint64_t rb = 0, re = 0;
    for (unsigned i = 0; arm_vm_outside_range && i < THOR_BMEM_MAX_TABLE && arm_vm_outside_range(i, &rb, &re); ++i) {
        runs[2u * i] = rb; runs[2u * i + 1u] = re; in.nruns = i + 1u;
    }
    in.runs = runs;
    in.managed = pmap_valid_page ? managedPage : nullptr;
    in.page = PAGE_SIZE;
    return chosen;
}

void bmemThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-bmem");
    const uint32_t now = uptimeMs();
    if (now < THOR_BMEM_START_MS) IOSleep(THOR_BMEM_START_MS - now);
    k[TBM_T_MS] = uptimeMs();
    thor_bmem_in in = {};
    uint64_t runs[2u * THOR_BMEM_MAX_TABLE] = {};
    IORegistryEntry *chosen = gather(in, runs);
    gWhy = thor_bmem_validate(&in);
    if (!pmap_valid_page || !clean_dcache) gWhy |= THOR_BMEM_WHY_MANAGED;   // cannot prove the pages unmanaged or clean them: refuse
    k[TBM_PA_HI] = static_cast<uint32_t>(in.base >> 32); k[TBM_PA_LO] = static_cast<uint32_t>(in.base);
    k[TBM_SIZE] = static_cast<uint32_t>(in.size);
    k[TBM_KEPT] = in.kept_len / 16u; k[TBM_OUTSIDE] = in.outside_len / 16u; k[TBM_RUNS] = in.nruns;
    k[TBM_WIN_HI] = static_cast<uint32_t>(static_cast<uint64_t>(gPhysBase) >> 32); k[TBM_WIN_LO] = static_cast<uint32_t>(gPhysBase);
    k[TBM_WIN_MB] = static_cast<uint32_t>(static_cast<uint64_t>(gPhysSize) >> 20);
    k[TBM_DBMEM_MB] = static_cast<uint32_t>(in.db_mem_size >> 20);
    k[TBM_WHY] = gWhy;
    if (chosen) chosen->release();   // in.kept/in.outside are not read after this point
    in.kept = in.outside = nullptr;
    if (gWhy) {k[TBM_STATE] = static_cast<uint32_t>(-1); return;}
    gValidated = in.base;
    k[TBM_STATE] = 2;

    // Cacheable: write the whole range, clean it to PoC, read the samples back through the same mapping.
    Buf c;
    if (!mapBuf(c, gValidated, THOR_BMEM_SIZE, kIOMapCopybackCache)) {
        if (static_cast<int>(k[TBM_STATE]) != -5) k[TBM_STATE] = static_cast<uint32_t>(-2);
        unmapBuf(c, 1u); return;
    }
    k[TBM_STATE] = 3;
    uint64_t t0 = uptimeUs();
    for (uint64_t off = 0; off < THOR_BMEM_SIZE; off += 4) store(c, off, thor_bmem_pattern(off));
    uint64_t t1 = uptimeUs();
    for (uint64_t off = 0; off < THOR_BMEM_SIZE; off += 0x100000u) {
        const uint64_t len = THOR_BMEM_SIZE - off < 0x100000u ? THOR_BMEM_SIZE - off : 0x100000u;
        clean_dcache(reinterpret_cast<vm_offset_t>(c.va + off), static_cast<unsigned>(len), FALSE);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    const uint64_t t2 = uptimeUs();
    k[TBM_WRITE_US] = static_cast<uint32_t>(t1 - t0);
    k[TBM_CLEAN_US] = static_cast<uint32_t>(t2 - t1);
    k[TBM_CBAD] = readSamples(c, nullptr, false);
    unmapBuf(c, 1u);
    k[TBM_STATE] = 4;

    // Uncached: the same samples from memory, then again 10 s later.
    Buf u;
    if (!mapBuf(u, gValidated, THOR_BMEM_SIZE, kIOMapInhibitCache)) {
        if (static_cast<int>(k[TBM_STATE]) != -5) k[TBM_STATE] = static_cast<uint32_t>(-3);
        unmapBuf(u, 2u); return;
    }
    uint32_t n = 0;
    t0 = uptimeUs();
    k[TBM_BAD] = readSamples(u, &n, true);
    t1 = uptimeUs();
    k[TBM_SAMPLES] = n;
    k[TBM_READ_US] = static_cast<uint32_t>(t1 - t0);
    k[TBM_STATE] = 5;
    IOSleep(THOR_BMEM_RECHECK_MS);
    k[TBM_RE_MS] = uptimeMs();
    t0 = uptimeUs();
    k[TBM_RE_BAD] = readSamples(u, nullptr, false);
    k[TBM_RE_US] = static_cast<uint32_t>(uptimeUs() - t0);
    unmapBuf(u, 2u);
    k[TBM_STATE] = 6;
}
}  // namespace

extern "C" void thor_bmem_probe(void) {
    unsigned mode = 0, bdisp = 0;
    if (!PE_parse_boot_argn("thor-bmem", &mode, sizeof mode) || mode != 1 || k[TBM_STATE]) return;
    // Round B5 (thor-bdisp=7) owns the buffer when it is set: the probe would overwrite the card. Refuse, store nothing.
    if ((PE_parse_boot_argn("thor-bdisp", &bdisp, sizeof bdisp) && (bdisp == 7u || bdisp == 8u || bdisp == 9u)) || !claim(1u)) {
        k[TBM_WHY] = THOR_BMEM_B5_WHY_EXCL; k[TBM_STATE] = static_cast<uint32_t>(-1); return;
    }
    k[TBM_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(bmemThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else k[TBM_STATE] = static_cast<uint32_t>(-4);
}

// ---- Round B5 (thor-bdisp=7), called by ThorBdsi.cpp thor_bdsi5_pre on ThorBdisp's thread before B2 powers the panel. ----
// thor_bmem_b5_run (ThorBmem.h): validate the record exactly as thor-bmem=1 does, map it cacheable through mapBuf (thor_bmem_map_ok), write
// the card through store(), clean to PoC, read the samples back cached, unmap that view, map it uncached, read the samples, seal. Sealed:
// gSealed blocks every later store() and unmapBuf(); the uncached view (gB5u) and its descriptor stay until reboot. Not sealed: every
// view was released and nothing outside DRAM was touched. At most once per boot (claim(2)).
namespace {
Buf gB5c, gB5u;
int b5Map(void *, int cached) {
    if (cached && gB5c.va) return 1;   // a relight's blit thread: the view of the first one, kept until reboot
    if (cached) return mapBuf(gB5c, gValidated, THOR_BMEM_SIZE, kIOMapCopybackCache) ? 1 : (unmapBuf(gB5c, 1u), 0);
    return mapBuf(gB5u, gValidated, THOR_BMEM_SIZE, kIOMapInhibitCache) ? 1 : (unmapBuf(gB5u, 2u), 0);
}
void b5Unmap(void *, int cached) {unmapBuf(cached ? gB5c : gB5u, cached ? 1u : 2u);}
int b5Store(void *, uint64_t off, uint32_t value) {return store(gB5c, off, value) ? 1 : 0;}
int b5Clean(void *) {
    if (!gB5c.va || !clean_dcache) return 0;
    for (uint64_t off = 0; off < THOR_BMEM_SIZE; off += 0x100000u) {
        const uint64_t len = THOR_BMEM_SIZE - off < 0x100000u ? THOR_BMEM_SIZE - off : 0x100000u;
        clean_dcache(reinterpret_cast<vm_offset_t>(gB5c.va + off), static_cast<unsigned>(len), FALSE);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return 1;
}
uint32_t b5Load(void *, int cached, uint64_t off) {
    const Buf &b = cached ? gB5c : gB5u;
    return b.va && thor_bmem_off_ok(off) ? load(b, off) : ~0u;
}
void b5Seal(void *) {__atomic_store_n(&gSealedPa, gValidated, __ATOMIC_RELAXED); __atomic_store_n(&gSealed, true, __ATOMIC_RELEASE);}
const thor_bmem_b5_ops kB5 = {b5Map, b5Unmap, b5Store, b5Clean, b5Load, b5Seal};
}  // namespace

extern "C" uint32_t thor_bmem_b5_prepare(uint32_t *st, uint64_t *pa) {
    *pa = 0;
    unsigned bdisp = 0, bmem = 0;
    if (!PE_parse_boot_argn("thor-bdisp", &bdisp, sizeof bdisp) || (bdisp != 7u && bdisp != 8u && bdisp != 9u)) return THOR_BMEM_B5_WHY_AGAIN;   // 8: B6, 9: B7b
    if (PE_parse_boot_argn("thor-bmem", &bmem, sizeof bmem) && bmem) {k[TBM_WHY] = THOR_BMEM_B5_WHY_EXCL; k[TBM_STATE] = static_cast<uint32_t>(-6); return THOR_BMEM_B5_WHY_EXCL;}
    if (!claim(2u)) return THOR_BMEM_B5_WHY_AGAIN;
    k[TBM_STATE] = 1;
    k[TBM_T_MS] = uptimeMs();
    thor_bmem_in in = {};
    uint64_t runs[2u * THOR_BMEM_MAX_TABLE] = {};
    IORegistryEntry *chosen = gather(in, runs);
    uint32_t why = thor_bmem_validate(&in);
    if (!pmap_valid_page || !clean_dcache) why |= THOR_BMEM_WHY_MANAGED;   // as the probe: cannot prove the pages unmanaged or clean them
    gWhy = why;
    k[TBM_PA_HI] = static_cast<uint32_t>(in.base >> 32); k[TBM_PA_LO] = static_cast<uint32_t>(in.base);
    k[TBM_SIZE] = static_cast<uint32_t>(in.size);
    k[TBM_KEPT] = in.kept_len / 16u; k[TBM_OUTSIDE] = in.outside_len / 16u; k[TBM_RUNS] = in.nruns;
    k[TBM_WIN_HI] = static_cast<uint32_t>(static_cast<uint64_t>(gPhysBase) >> 32); k[TBM_WIN_LO] = static_cast<uint32_t>(gPhysBase);
    k[TBM_WIN_MB] = static_cast<uint32_t>(static_cast<uint64_t>(gPhysSize) >> 20);
    k[TBM_DBMEM_MB] = static_cast<uint32_t>(in.db_mem_size >> 20);
    if (!why) {
        gValidated = in.base;
        k[TBM_STATE] = 2;
        const uint64_t t0 = uptimeUs();
        why = thor_bmem_b5_run(&kB5, nullptr, &in, st, pa);   // validates again (same facts), then map / fill / clean / verify / seal
        k[TBM_WRITE_US] = static_cast<uint32_t>(uptimeUs() - t0);
    }
    if (chosen) chosen->release();   // in.kept / in.outside are not read after thor_bmem_b5_run
    k[TBM_SAMPLES] = st[THOR_BMEM_B5_SAMPLES]; k[TBM_BAD] = st[THOR_BMEM_B5_BAD]; k[TBM_BAD_OFF] = st[THOR_BMEM_B5_BAD_OFF];
    k[TBM_BAD_VAL] = st[THOR_BMEM_B5_BAD_VAL]; k[TBM_CBAD] = st[THOR_BMEM_B5_CBAD];
    k[TBM_WHY] = why;
    k[TBM_STATE] = why ? static_cast<uint32_t>(-6) : 7u;
    if (why) *pa = 0;
    return why;
}
extern "C" uint64_t thor_bmem_b5_sealed_pa(void) {
    return __atomic_load_n(&gSealed, __ATOMIC_ACQUIRE) ? __atomic_load_n(&gSealedPa, __ATOMIC_RELAXED) : 0u;
}

// ---- Round B7b (thor-bdisp=9 with legacy-second=1, T52), started by ThorBdsi.cpp once the panel is lit (the card is on it), stopped when
// the undo starts. One kernel thread polls the second display's copy count (ThorSecond.h TS_COPIES) every THOR_BMEM_B7_POLL_MS; when a
// new copy is due (thor_bmem_b7_due: at most 30 blits/s) it rotates the second display's 1240 x 1080 BGRA buffer into the sealed buffer
// (thor_bmem_b7_rotate, ThorBmem.h) through the cacheable view gB5c, made by b5Map = mapBuf(gB5c, gValidated, THOR_BMEM_SIZE, ...)
// behind thor_bmem_map_ok (the only range it can map), and cleans the view to PoC (b5Clean). No register is written: DMA0 keeps reading
// the one sealed address it was given; tearing is accepted. The thread never runs on WindowServer's or the display's work loop: it only
// reads the second display's buffer and counter. Its words live in ThorBdsi.cpp's IOMallocZero'd record (ThorBdsi.h TB7, B7W_*): no
// static here. Once B7W_STOP is set the rotation ends at its next tile and the thread exits; it never starts again.
namespace {
int b7Stopped(void *w) {return thor_bmem_b7_stopped(w);}
void b7Source(void *, const volatile uint32_t **src, uint32_t *bytes, uint32_t *stride, uint32_t *copies) {
    thor_second_rec *rec = &native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr;
    const uint64_t va = rec ? __atomic_load_n(&rec->buf_va, __ATOMIC_ACQUIRE) : 0u;
    if (!va) return;
    *src = reinterpret_cast<const volatile uint32_t *>(static_cast<uintptr_t>(va));
    *bytes = rec->buf_bytes; *stride = rec->buf_stride; *copies = rec->k[TS_COPIES];
}
// The destination: only the sealed record's cacheable view (gB5c, made by b5Map -> mapBuf behind thor_bmem_map_ok), at its size.
volatile uint32_t *b7Dst(void *, uint64_t *bytes) {
    *bytes = gB5c.va ? THOR_BMEM_SIZE : 0u;
    return reinterpret_cast<volatile uint32_t *>(gB5c.va);
}
int b7Clean(void *) {return b5Clean(nullptr);}
uint64_t b7Now(void *) {return uptimeUs();}
void b7Sleep(void *, uint32_t ms) {IOSleep(ms);}
// T56: the copy wake-up. ThorSecond.cpp calls thor_bmem_b7_notify after each completed copy (on the second display's work loop): under
// the second display record's IOLock it sets b7_pending and wakes the blit thread, which waits for it with IOLockSleepDeadline and a
// timeout. The lock and the words live in the IOMallocZero'd thor_second_rec (no static here: __DATA does not grow). No device access.
thor_second_rec *b7Rec() {return &native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr;}
int b7Wait(void *, uint32_t ms, uint32_t *lat_us) {
    thor_second_rec *rec = b7Rec();
    IOLock *lock = rec ? reinterpret_cast<IOLock *>(static_cast<uintptr_t>(__atomic_load_n(&rec->b7_lock, __ATOMIC_ACQUIRE))) : nullptr;
    if (!lock) {IOSleep(ms < THOR_BMEM_B7_POLL_MS ? ms : THOR_BMEM_B7_POLL_MS); return 0;}   // no lock: T54 polling
    IOLockLock(lock);
    if (!rec->b7_pending) {
        uint64_t deadline = 0;
        clock_interval_to_deadline(ms ? ms : 1u, kMillisecondScale, &deadline);
        IOLockSleepDeadline(lock, const_cast<uint32_t *>(&rec->b7_pending), deadline, THREAD_UNINT);
    }
    const int woken = rec->b7_pending != 0u;
    rec->b7_pending = 0u;
    const uint64_t sig = rec->b7_sig_us;
    IOLockUnlock(lock);
    if (woken && lat_us) {const uint64_t now = uptimeUs(); *lat_us = now > sig && now - sig < 0xffffffffull ? static_cast<uint32_t>(now - sig) : 0u;}
    return woken;
}
// T54: what the second display changed in copies last+1 .. n (its record's damage ring, read only; ThorSecond.h thor_second_dmg_since).
uint64_t b7Damage(void *, uint32_t last, uint32_t n) {
    thor_second_rec *rec = &native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr;
    if (!rec) return THOR_BMEM_B7_FULL;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    const uint64_t u = thor_second_dmg_since(rec->dmg, last, n, 0u);
    const uint32_t n2 = __atomic_load_n(&rec->k[TS_COPIES], __ATOMIC_ACQUIRE);   // lapped meanwhile: the whole frame
    return n2 - last > THOR_SECOND_DMG ? THOR_BMEM_B7_FULL : u;
}
// T54: clean only the rows the blit wrote (was: the whole 5.3 MB view every blit), bounded inside the view.
int b7CleanRange(void *, uint64_t off, uint64_t len) {
    if (!gB5c.va || !clean_dcache || off >= THOR_BMEM_SIZE) return 0;
    if (len > THOR_BMEM_SIZE - off) len = THOR_BMEM_SIZE - off;
    for (uint64_t at = 0; at < len; at += 0x100000u) {
        const uint64_t n = len - at < 0x100000u ? len - at : 0x100000u;
        clean_dcache(reinterpret_cast<vm_offset_t>(gB5c.va + off + at), static_cast<unsigned>(n), FALSE);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return 1;
}
// T63: the second display's buffer gate (one word of its record; no lock, no device).
int b7Enter(void *, uint32_t waited, int force) {
    thor_second_rec *rec = b7Rec();
    return rec ? thor_second_gate_try(rec->sy, THOR_SECOND_IN_BLIT, TSY_BHOLD, TSY_BMAX, waited, force) : 1;
}
void b7Leave(void *) {if (thor_second_rec *rec = b7Rec()) thor_second_gate_leave(rec->sy, THOR_SECOND_IN_BLIT);}
const thor_bmem_b7_io kB7 = {b7Source, b7Dst, b7Clean, b7Now, b7Sleep, nullptr, b7Damage, b7CleanRange, b7Wait, b7Enter, b7Leave};
void b7Thread(void *param, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-b7");
    volatile uint32_t *const w = static_cast<volatile uint32_t *>(param);
    thor_bmem_b7_loop(w, &kB7, 0u);
    __atomic_store_n(reinterpret_cast<uint32_t *>(reinterpret_cast<uintptr_t>(w)) + B7W_RUN, 0u, __ATOMIC_RELEASE);
    w[B7W_STATE] = 2u;
}
}  // namespace

extern "C" void thor_bmem_b7_start(volatile uint32_t *w) {
    if (!w) return;
    uint32_t *const wa = reinterpret_cast<uint32_t *>(reinterpret_cast<uintptr_t>(w));
    uint32_t zero = 0;
    if (!__atomic_compare_exchange_n(wa + B7W_ONCE, &zero, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        w[B7W_WHY] = w[B7W_WHY] | THOR_BMEM_B7_WHY_AGAIN; return;
    }
    unsigned bdisp = 0, second = 0;
    uint32_t why = 0;
    if (!PE_parse_boot_argn("thor-bdisp", &bdisp, sizeof bdisp) || bdisp != 9u || !PE_parse_boot_argn("legacy-second", &second, sizeof second) ||
        second != 1u) why |= THOR_BMEM_B7_WHY_ARG;
    if (!__atomic_load_n(&gSealed, __ATOMIC_ACQUIRE) || !gValidated) why |= THOR_BMEM_B7_WHY_SEAL;
    if (b7Stopped(wa)) why |= THOR_BMEM_B7_WHY_STOP;
    if (!why && (!b5Map(nullptr, 1) || !gB5c.va)) why |= THOR_BMEM_B7_WHY_VIEW;   // the sealed record, cacheable, through mapBuf
    if (!why) {
        // T56: the cap (thor-b7-hz, default 60, at most 60) and the copy wake-up semaphore, before the thread runs
        uint32_t hz = 0;
        const int hasHz = PE_parse_boot_argn("thor-b7-hz", &hz, sizeof hz);
        w[B7W_MIN_US] = thor_bmem_b7_min_us(hasHz, hz);
        w[B7W_HZ] = (1000000u + w[B7W_MIN_US] - 1u) / w[B7W_MIN_US];
        if (thor_second_rec *rec = b7Rec()) {
            if (!__atomic_load_n(&rec->b7_lock, __ATOMIC_ACQUIRE)) {
                IOLock *lock = IOLockAlloc();   // kept until reboot, as the record
                if (lock) __atomic_store_n(&rec->b7_lock, static_cast<uint64_t>(reinterpret_cast<uintptr_t>(lock)), __ATOMIC_RELEASE);
            }
            w[B7W_EVENT] = __atomic_load_n(&rec->b7_lock, __ATOMIC_ACQUIRE) ? 1u : 0u;
        }
        w[B7W_PRI] = THOR_BMEM_B7_PRI;
        __atomic_store_n(wa + B7W_RUN, 1u, __ATOMIC_RELEASE);
        w[B7W_STATE] = 1u;
        thread_t thread = nullptr;
        // T56: priority 47 (BASEPRI_FOREGROUND, osfmk/kern/sched.h; was 31): above ordinary user threads, still below WindowServer's
        // (79) and the display work loop's (81), so the blit never delays a swap. T54b: at 31 the thread woke up to 18 s late.
        if (kernel_thread_start_priority(b7Thread, wa, THOR_BMEM_B7_PRI, &thread) == KERN_SUCCESS) {thread_deallocate(thread); return;}
        __atomic_store_n(wa + B7W_RUN, 0u, __ATOMIC_RELEASE);
        why |= THOR_BMEM_B7_WHY_THREAD;
    }
    w[B7W_WHY] = w[B7W_WHY] | why;
    w[B7W_STATE] = static_cast<uint32_t>(-1);
}
// The undo started (ThorBdsi.h thor_bdsi6_undo, before its first store): no blit from here on. Waits until the thread made its last store
// (bounded: THOR_BMEM_B7_STOP_MS).
extern "C" void thor_bmem_b7_stop(volatile uint32_t *w) {
    if (!w) return;
    uint32_t *const wa = reinterpret_cast<uint32_t *>(reinterpret_cast<uintptr_t>(w));
    __atomic_store_n(wa + B7W_STOP, 1u, __ATOMIC_RELEASE);
    const uint32_t t0 = uptimeMs();
    w[B7W_T_STOP_MS] = t0 ? t0 : 1u;
    uint32_t waited = 0;
    while (__atomic_load_n(wa + B7W_RUN, __ATOMIC_ACQUIRE) && waited < THOR_BMEM_B7_STOP_MS) {IOSleep(2); waited += 2u;}
    w[B7W_STOP_WAIT_MS] = waited;
}
// T56: one completed copy of the second display (ThorSecond.cpp native_legacy_second_observed, the copy event): wake the blit thread.
// Does nothing until thor_bmem_b7_start made the lock; holds it only to set two words; no device access.
extern "C" void thor_bmem_b7_notify(void) {
    thor_second_rec *rec = b7Rec();
    IOLock *lock = rec ? reinterpret_cast<IOLock *>(static_cast<uintptr_t>(__atomic_load_n(&rec->b7_lock, __ATOMIC_ACQUIRE))) : nullptr;
    if (!lock) return;
    IOLockLock(lock);
    rec->b7_pending = 1u; rec->b7_sig_us = uptimeUs();
    IOLockWakeup(lock, const_cast<uint32_t *>(&rec->b7_pending), true);
    IOLockUnlock(lock);
}
