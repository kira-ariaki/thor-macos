// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor stick lights (boot argument tled, default 0: thor_led_probe returns after reading it). Levels, board facts, the store guard and
// all logic: ThorLed.h. This file maps the pages, runs one thread and holds kern.thor_led (level 3).
// The thread starts at 45 s: ThorPad.cpp (25 s) and ThorBtm.cpp (30 s) change the two clock vote words without the GCC lock, and ThorPad
// switches the chips' 3.3 V on. Votes here only add bits, under the lock, and are never taken back.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include "ThorLed.h"

extern "C" {
volatile uint32_t *volatile native_thor_led;   // TL_WORDS words, IOMallocZero'd ([thor led] rows, BootLog.c)
void thor_led_probe(void);
bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set) __attribute__((weak_import));   // Sm8550Gcc.c, under the GCC lock
int thor_panel_dark(void) __attribute__((weak_import));                                                        // ThorPanel.cpp
}

namespace {
struct Led {ThorLed s; uintptr_t va[TL_NWIN]; uint32_t words[TL_WORDS]; sysctl_oid oid;};
Led *gLed;

uint32_t ledRd(void *c, unsigned w, uint32_t off) {return *reinterpret_cast<volatile uint32_t *>(static_cast<Led *>(c)->va[w] + off);}
void ledWr(void *c, unsigned w, uint32_t off, uint32_t value) {
    if (w >= TL_W_RW) return;
    *reinterpret_cast<volatile uint32_t *>(static_cast<Led *>(c)->va[w] + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
int ledVote(void *c, uint32_t off, uint32_t bits) {
    if (!sm8550_gcc_update32) return -1;
    return sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(static_cast<Led *>(c)->va[TL_W_VOTE] + off), 0, bits) ? 0 : -1;
}
void ledWait(void *, unsigned us) {if (us >= 1000u) IOSleep(us / 1000u); else IODelay(us);}
uint32_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000ull);}

bool mapAll(Led *l) {
    for (unsigned w = 0; w < TL_NWIN; ++w) {
        // The vote page is written by sm8550_gcc_update32 only, and not at level 1.
        const bool rw = l->s.level > 1u && (w < TL_W_RW || w == TL_W_VOTE);
        IODeviceMemory *memory = IODeviceMemory::withRange(tl_win_phys[w], 0x1000);
        IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | (rw ? 0 : kIOMapReadOnly)) : nullptr;
        if (memory) memory->release();
        if (!map) return false;   // maps are kept for the boot
        l->va[w] = static_cast<uintptr_t>(map->getVirtualAddress());
    }
    return true;
}
int ledSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int value = static_cast<int>(__atomic_load_n(&gLed->words[TL_VALUE], __ATOMIC_RELAXED));
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (!tl_value_ok(value)) return EINVAL;
    __atomic_store_n(&gLed->words[TL_VALUE], static_cast<uint32_t>(value), __ATOMIC_RELAXED);   // the thread sends it
    return 0;
}
void ledThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-led");
    Led *const l = gLed;
    const uint32_t now = uptimeMs();
    if (now < 45000u) IOSleep(45000u - now);
    l->words[TL_T_MS] = uptimeMs();
    if (!mapAll(l)) {for (unsigned i = 0; i < 2u; ++i) tl_words(&l->s, i)[TLS_STATE] = static_cast<uint32_t>(-1); return;}
    tl_start(&l->s);
    if (l->s.level < 3u) return;
    // As ThorTelemetry.cpp: CTLFLAG_OID2 with oid_descr and oid_version (arm64 panics without them).
    sysctl_oid &o = l->oid;
    o.oid_parent = &sysctl__kern_children; o.oid_number = OID_AUTO; o.oid_version = SYSCTL_OID_VERSION;
    o.oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o.oid_name = const_cast<char *>("thor_led"); o.oid_handler = ledSysctl; o.oid_fmt = const_cast<char *>("I");
    o.oid_descr = const_cast<char *>("AYN Thor stick lights: brightness 0..100 << 24 | RRGGBB, 0 off");
    sysctl_register_oid(&o);
    for (;;) {
        tl_tick(&l->s, __atomic_load_n(&l->words[TL_VALUE], __ATOMIC_RELAXED), thor_panel_dark && thor_panel_dark());
        IOSleep(100);
    }
}
}  // namespace

extern "C" void thor_led_probe(void) {
    unsigned level = 0;
    if (!PE_parse_boot_argn("tled", &level, sizeof level) || level < 1u || level > 3u || gLed) return;
    Led *l = static_cast<Led *>(IOMallocZero(sizeof(Led)));
    if (!l) return;
    l->s.io = {l, ledRd, ledWr, ledVote, ledWait};
    l->s.k = l->words; l->s.level = level; l->words[TL_LEVEL] = level;
    gLed = l;
    __atomic_store_n(&native_thor_led, l->words, __ATOMIC_RELEASE);
    thread_t thread = nullptr;
    if (kernel_thread_start(ledThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
