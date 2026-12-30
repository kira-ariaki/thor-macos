// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor low-battery power-off (only linked in a build with THOR_ADSP_START). Boot argument thor-lowbat: 0 (default) nothing runs, 1 records
// what it would do, 2 powers off; 1 and 2 only with thor-adsp=2 and thor-batt=2. thor-lowbat-fake=<s> (test hook): from uptime s on the
// decision sees 3 %, 3300 mV and no external power; macOS is told the real values.
// Rules, words and rows: ThorLowBat.h. The battery client's thread brings passes and looks and gets the decision here; the state and the words are its
// alone until it gives the go, which is final. The one thread here judges nothing: it waits for the go and powers off, so that ThorBattery.o has no
// reference to that. The way off is ThorThermalGuard.cpp's: s9u_poff_lowbat, else reboot_kernel(RB_HALT). No lock, no device access, no request to
// the DSP, no message to macOS. Host tests: tests/thor_lowbat_alone.cpp, tests/thor_adsp_start_host.cpp.
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "ThorLowBat.h"
#include "ThorThermalGuard.h"

extern "C" {
volatile uint32_t native_thor_lowbat[TLOW_WORDS];   // TLOW_* (BootLog.c)
int s9u_poff_lowbat(void) __attribute__((weak_import));   // ShengUfs NativeUfs.cpp: its own thread runs sync, 2 s, PSCI SYSTEM_OFF; 0 = started
int reboot_kernel(int howto, char *message);
void thor_lowbat_probe(void);
}

namespace {
volatile uint32_t *const k = native_thor_lowbat;
thor_lowbat gState;
bool gOn;              // set last by thor_lowbat_probe, never cleared
bool gGo;              // set once by the client, never cleared: from then on the words are powerOff's

uint64_t nowMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000ull;}
// The message log has it also without log-power=1.
void show(uint32_t state, bool say) {
    k[TLOW_STATE] = state;
    thor_lowbat_words(k, &gState, nowMs());
    if (say) IOLog(THOR_LOWBAT_V_FMT "\n", THOR_LOWBAT_V_ARGS(k));
}

void powerOff(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-lowbat");
    while (!__atomic_load_n(&gGo, __ATOMIC_ACQUIRE)) IOSleep(1000);
    k[TLOW_FB_WHY] = 2;
    if (s9u_poff_lowbat) {
        const int rc = s9u_poff_lowbat();
        k[TLOW_RC] = static_cast<uint32_t>(thor_guard_rc_clamp(rc));
        k[TLOW_FB_WHY] = rc ? 1 : 0;
        if (!rc) {
            k[TLOW_STATE] = 4;
            IOSleep(THOR_LOWBAT_OFF_MS);
            k[TLOW_FB_WHY] = 3;
        }
    }
    k[TLOW_STATE] = 5;
    IOLog("[thor lowbat] fallback %u: reboot_kernel(RB_HALT)\n", k[TLOW_FB_WHY]);
    k[TLOW_FB_RC] = static_cast<uint32_t>(thor_guard_rc_clamp(reboot_kernel(THOR_GUARD_RB_HALT, const_cast<char *>("thor-lowbat"))));
    k[TLOW_STATE] = 6;
}
}  // namespace

extern "C" int thor_lowbat_pass(const struct thor_batt_pass *pass, uint32_t ups) {
    if (!__atomic_load_n(&gOn, __ATOMIC_ACQUIRE) || gState.done) return 0;
    const int next = thor_lowbat_step(&gState, pass, ups, nowMs());
    show(next < 0 ? 2 : 1, next < 0);
    return next;
}

extern "C" int thor_lowbat_look(const struct thor_batt_pass *pass, uint64_t began_ms) {
    switch (thor_lowbat_look_step(&gState, pass, began_ms, nowMs())) {
    case THOR_LOWBAT_MORE:
        if (gState.looks > THOR_LOWBAT_LOOKS) return static_cast<int>(nowMs() - began_ms + THOR_LOWBAT_LAST_GAP_MS);   // counts from now; the row stays
        show(2, false);
        return THOR_LOWBAT_GAP_MS;
    case THOR_LOWBAT_ROW: {
        const uint64_t now = nowMs();
        k[TLOW_OFF_AT] = static_cast<uint32_t>(now / 1000u);
        show(3, true);
        const uint32_t seq = thor_lowbat_log_begin(k) + 1u;
        __atomic_store_n(&k[TLOW_SEQ], seq, __ATOMIC_RELEASE);   // after the words and the message, so that a round that sees it has both
        while (nowMs() - now < THOR_LOWBAT_LOG_MS && __atomic_load_n(&k[TLOW_LOGGED], __ATOMIC_ACQUIRE) != seq) IOSleep(THOR_LOWBAT_LOG_LOOK_MS);
        return 0;
    }
    case THOR_LOWBAT_GO:
        show(k[TLOW_MODE] == THOR_LOWBAT_ACT ? 3 : 7, true);
        if (k[TLOW_MODE] == THOR_LOWBAT_ACT) __atomic_store_n(&gGo, true, __ATOMIC_RELEASE);
        return -1;
    default:
        k[TLOW_OFF_AT] = 0;
        show(1, true);
        return -1;
    }
}

// LegacyDisplayProbe.cpp, before the DSP's own probe.
extern "C" void thor_lowbat_probe(void) {
    uint64_t level = 0, adsp = 0, batt = 0;   // 64 bits, as thor-adsp
    if (k[TLOW_STATE] || !PE_parse_boot_argn("thor-lowbat", &level, sizeof level) || !level) return;
    if (!PE_parse_boot_argn("thor-adsp", &adsp, sizeof adsp)) adsp = 0;
    if (!PE_parse_boot_argn("thor-batt", &batt, sizeof batt)) batt = 0;
    const int mode = thor_lowbat_policy(level, thor_batt_policy(adsp, batt));
    if (mode == THOR_LOWBAT_REFUSED) {
        k[TLOW_STATE] = static_cast<uint32_t>(-20);
        IOLog("[thor lowbat] thor-lowbat=%llu refused: only 1 and 2 are allowed, and only with thor-adsp=2 and thor-batt=2\n", static_cast<unsigned long long>(level));
        return;
    }
    uint32_t fake = 0;
    gState.fake_s = PE_parse_boot_argn("thor-lowbat-fake", &fake, sizeof fake) ? fake : 0u;   // the only place that sets it
    k[TLOW_MODE] = static_cast<uint32_t>(mode);
    k[TLOW_FAKE] = gState.fake_s;
    k[TLOW_STATE] = 1;
    if (mode == THOR_LOWBAT_ACT) {   // with 1 nothing that could power off runs
        thread_t thread = nullptr;
        if (kernel_thread_start(powerOff, nullptr, &thread) != KERN_SUCCESS) {k[TLOW_STATE] = static_cast<uint32_t>(-9); return;}
        thread_deallocate(thread);
    }
    __atomic_store_n(&gOn, true, __ATOMIC_RELEASE);
}
