// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor, round T60: the kernel's side of the boot argument thor-wd (ThorWd.h has the modes and all the logic; host tests
// ThorWdTests.cpp). Reads the command line, says whether the timed limits may be dropped (native_thor_wd_hold: ShengUfs's bs48 after
// publication, the bottom panel's 570 s) and, for thor-wd=2, refreshes the heartbeat word in the loader's watchdog page every 5 s.
// That page is ordinary DRAM the loader reserved below the kernel's window, in either bank. It is mapped uncached, because the watchdog core reads it
// with its MMU off, and only after thor_wd_page_bad accepts it; the one store is the heartbeat word, after the magic and the nonce match.
// The thermal guard, the fan and the shutdown hooks do not read any of this.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "ThorWd.h"

extern "C" {
volatile uint32_t native_thor_wd[THOR_WD_WORDS];   // TW_* ([thor wd] row, BootLog.c)
void thor_wd_probe(void);
int native_thor_wd_hold(void);
extern unsigned long gPhysBase;
bool arm_vm_outside_range(unsigned int index, uint64_t *base, uint64_t *end) __attribute__((weak_import));
boolean_t pmap_valid_page(ppnum_t pn) __attribute__((weak_import));
extern char boot_progress_panic_text[2048] __attribute__((weak_import));   // its last byte: the panic screen's claim (xnu-panic-screen.c)
extern volatile uint32_t boot_log_state __attribute__((weak_import)), boot_log_rounds __attribute__((weak_import));
}

namespace {
volatile uint32_t *const w = native_thor_wd;
uint32_t gNonce;
uint64_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000ull;}
void limits(int hold) {
    uint32_t bs48 = 1, at = 0;
    const int arg0 = PE_parse_boot_argn("bs48", &bs48, sizeof bs48) && bs48 == 0u;
    const int given = PE_parse_boot_argn("thor-b6-undo-at", &at, sizeof at);
    w[TW_BS48] = thor_wd_bs48_s(hold, arg0);
    w[TW_BOTTOM] = thor_wd_bottom_s(hold, given, at);
    __atomic_store_n(&w[TW_HOLD], hold ? 1u : 0u, __ATOMIC_RELEASE);
}

void wdThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-wd");
    const uint64_t page = static_cast<uint64_t>(w[TW_PA_HI]) << 32 | w[TW_PA_LO];
    unsigned long long runs[2u * THOR_WD_RUNS] = {};
    unsigned n = 0;
    uint64_t b = 0, e = 0;
    while (arm_vm_outside_range && n < THOR_WD_RUNS && arm_vm_outside_range(n, &b, &e)) {runs[2u * n] = b; runs[2u * n + 1u] = e; ++n;}
    const int managed = !arm_vm_outside_range || !pmap_valid_page || pmap_valid_page(static_cast<ppnum_t>(page >> PAGE_SHIFT));
    uint32_t bad = thor_wd_page_bad(page, gPhysBase, runs, n, managed);
    volatile uint8_t *va = nullptr;
    if (!bad) {
        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(page, THOR_WD_PAGE,
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone), TASK_NULL);
        IOMemoryMap *map = md ? md->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;   // kept until reboot
        if (map) va = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
        if (!va) bad = THOR_WD_BAD_MAP;
    }
    const auto word = [va](unsigned off) {return reinterpret_cast<volatile uint32_t *>(va + off);};
    if (!bad && (*word(THOR_WD_P_MAGIC) != THOR_WD_MAGIC || *word(THOR_WD_P_NONCE) != gNonce)) bad = THOR_WD_BAD_MAGIC;
    if (bad) {
        w[TW_BAD] = bad; w[TW_ST] = static_cast<uint32_t>(-1);
        IOLog("[thor wd] page refused (%x): no heartbeat, the loader core resets at 75 beats\n", bad);
        return;
    }
    w[TW_ST] = 2;
    thor_wd_live live = {0u, uptimeMs()};
    uint32_t hb = 0;
    // thor-wd-end=S (300..14400): a round without anybody present ends by itself. After S s of uptime no heartbeat is sent any more and
    // the loader core resets the board THOR_WD_STALE beats later.
    uint32_t end = 0;
    if (!PE_parse_boot_argn("thor-wd-end", &end, sizeof end) || end < 300u || end > 14400u) end = 0;
    if (end) IOLog("[thor wd] heartbeat ends at %u s\n", end);
    for (;;) {
        if (end && uptimeMs() >= end * 1000ull) {
            w[TW_ST] = 4;
            IOLog("[thor wd] heartbeat ended on request, reset follows\n");
            return;
        }
        const int panicked = &boot_progress_panic_text && __atomic_load_n(&boot_progress_panic_text[2047], __ATOMIC_ACQUIRE);
        const int act = thor_wd_alive(&live, panicked, &boot_log_state ? boot_log_state : 0u, &boot_log_rounds ? boot_log_rounds : 0u, uptimeMs());
        if (act == THOR_WD_PANIC) {w[TW_ST] = 3; return;}
        if (act == THOR_WD_BEAT) {
            hb = thor_wd_next(hb);
            *word(THOR_WD_P_HB) = hb;
            __asm__ volatile("dsb sy" ::: "memory");
            w[TW_HB] = hb;
        } else w[TW_SKIP] = w[TW_SKIP] + 1u;
        w[TW_SEEN] = *word(THOR_WD_P_SEEN); w[TW_BEAT] = *word(THOR_WD_P_BEAT); w[TW_AGE] = *word(THOR_WD_P_AGE);
        if (!w[TW_HOLD] && thor_wd_hold(THOR_WD_HB, w[TW_SEEN])) {
            limits(1);
            IOLog("[thor wd] heartbeat seen by the loader core: bs48 %u s, bottom %u s\n", w[TW_BS48], w[TW_BOTTOM]);
        }
        IOSleep(THOR_WD_PERIOD_MS);
    }
}
}  // namespace

extern "C" __attribute__((noinline)) int native_thor_wd_hold(void) {return __atomic_load_n(&w[TW_HOLD], __ATOMIC_ACQUIRE) != 0u;}

extern "C" void thor_wd_probe(void) {
    if (w[TW_ST]) return;
    thor_wd_boot b = {};
    thor_wd_read(PE_boot_args(), &b);
    w[TW_REQ] = b.req; w[TW_WHY] = b.why; w[TW_LOADER] = b.loader;
    w[TW_PA_HI] = static_cast<uint32_t>(b.page >> 32); w[TW_PA_LO] = static_cast<uint32_t>(b.page);
    gNonce = b.nonce;
    limits(thor_wd_hold(b.loader, 0u));
    w[TW_ST] = 1;
    IOLog("[thor wd] req %u (why %u) loader %u bs48 %u s bottom %u s\n", b.req, b.why, b.loader, w[TW_BS48], w[TW_BOTTOM]);
    if (b.loader != THOR_WD_HB) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(wdThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else w[TW_ST] = static_cast<uint32_t>(-2);
}
