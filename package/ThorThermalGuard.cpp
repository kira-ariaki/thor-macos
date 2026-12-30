// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor over-temperature guard (boot argument thor-thermal-guard=1; default 0: thor_thermal_guard_probe returns before anything).
// Pure decisions, layout and row texts: ThorThermalGuard.h (host-tested by ThorThermalGuardTests.cpp). One kernel thread of its own,
// started from LegacyDisplayProbe.cpp next to thor_fan_probe, so it does not depend on the fan thread. Every 200 ms it:
//   - reads ThermalProbe.cpp's native_thermal_info / native_thermal_now (weak; thermal=1). When the probe's sample count has not
//     moved for 300 ms it asks the probe for one sample (sheng_thermal_sample: TSENS reads only, the probe's own busy flag);
//   - runs thor_guard_temp_step. On a trip, once: records time, temperature, group and counters in native_thor_guard[], waits 3 s
//     (BootLog's 2 s round writes the [thor guard] rows to the persistent log), then calls s9u_poff_lowbat() (ShengUfs NativeUfs.cpp,
//     weak: its own thread runs sync, 2 s, PSCI SYSTEM_OFF, PSCI SYSTEM_RESET if OFF returns). If that is missing or returns non-zero,
//     or the board is still up 20 s after it returned 0, the fallback is reboot_kernel(RB_HALT) (orderly shutdown, then
//     PE_halt_restart(kPEHaltCPU): BootReset.c platform_halt_restart, PSCI SYSTEM_OFF when available);
//   - reads ThorFan.cpp's native_thor_fan (weak; thor-fan) and runs thor_guard_fan_step. Its result is thor_thermal_floor, which
//     ThermalLevel.cpp (weak) raises the published mTPL level to. The fan rules never power anything off.
// Boot arguments: thor-thermal-guard-mc (default 105000, clamp 50000..110000), -ms (2000, 500..10000), -after (s, 0), -fakefan (s,
// test hook: without this argument the fake input is never set).
// Device access: none of its own. No MMIO map, no TLMM, no SPMI, no SMC in this file (the only firmware call on the power-off path is
// NativeUfs.cpp's PSCI, reached through s9u_poff_lowbat or PE_halt_restart).
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ThorThermalGuard.h"
#include "ThorFan.h"

extern "C" {
volatile int32_t native_thor_guard[THOR_GUARD_WORDS];   // TGW_* ([thor guard] rows, BootLog.c)
// The floor ThermalLevel.cpp raises the published thermal pressure level to (0 none, 2 heavy while the fan is faulted).
volatile uint32_t thor_thermal_floor;
// ThermalProbe.cpp (thermal=1): [0] stage (2 = sampled), [1] samples; the hottest sensor per group at the last sample.
extern volatile uint32_t native_thermal_info[9] __attribute__((weak_import));
extern volatile int32_t native_thermal_now[THOR_GUARD_GROUPS] __attribute__((weak_import));
void sheng_thermal_sample(void) __attribute__((weak_import));
// ThorFan.cpp (thor-fan): TF_* words.
extern volatile uint32_t native_thor_fan[THOR_FAN_WORDS] __attribute__((weak_import));
// ShengUfs NativeUfs.cpp (power2b): starts the kern.s9u_poff sequence on its own thread; 0 = started.
int s9u_poff_lowbat(void) __attribute__((weak_import));
// BootReset.c: PSCI FEATURES(SYSTEM_OFF) as probed when the halt handler was installed; -1 when the handler is not BootReset's.
int boot_reset_platform_off_available(void) __attribute__((weak_import));
int reboot_kernel(int howto, char *message);
void thor_thermal_guard_probe(void);
}

namespace {
static_assert(TGW_WORDS <= THOR_GUARD_WORDS, "native_thor_guard layout");
static_assert(THOR_GUARD_FAN_F_HELD == THOR_FAN_F_HELD && THOR_GUARD_FAN_F_LPG == THOR_FAN_F_LPG && THOR_GUARD_FAN_F_GAVEUP == THOR_FAN_F_GAVEUP &&
              THOR_GUARD_FAN_START_MS > 30000u + THOR_FAN_RETRIES * THOR_FAN_RETRY_MS && THOR_GUARD_GROUPS == THOR_FAN_THERMAL_GROUPS, "ThorFan.h constants");
volatile int32_t *const w = native_thor_guard;
thor_guard_cfg gCfg;
thor_guard_state gState;

uint64_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000ull;}

void publish() {
    const thor_guard_state &s = gState;
    w[TGW_TICKS] = (int32_t)s.ticks; w[TGW_FRESH] = (int32_t)s.fresh; w[TGW_STALE] = (int32_t)s.stale;
    w[TGW_INVALID] = (int32_t)s.invalid; w[TGW_EMPTY] = (int32_t)s.empty;
    w[TGW_HOT] = s.hot; w[TGW_HOTG] = s.hot_group; w[TGW_MAX] = s.max; w[TGW_MAXG] = s.max_group;
    w[TGW_MAX_S] = (int32_t)(s.max_ms / 1000u);
    w[TGW_ABOVE_MS] = s.above ? (int32_t)s.above_ms : 0;
    w[TGW_FAN] = (int32_t)thor_guard_fan_state(&s); w[TGW_FAN_WHY] = (int32_t)s.fan_why; w[TGW_FAN_SEEN] = (int32_t)s.fan_why_seen;
    w[TGW_FAN_ON] = (int32_t)s.fan_onsets; w[TGW_FAN_CLR] = (int32_t)s.fan_clears; w[TGW_FLOOR] = (int32_t)s.floor;
}

// The trip, once. Never returns when the power-off works.
void fire() {
    const thor_guard_state &s = gState;
    w[TGW_FIRE_MS] = (int32_t)s.fire_ms; w[TGW_FIRE_MC] = s.fire_mc; w[TGW_FIRE_G] = s.fire_group;
    w[TGW_FIRE_TICKS] = (int32_t)s.fire_ticks; w[TGW_FIRE_FRESH] = (int32_t)s.fresh; w[TGW_FIRE_STALE] = (int32_t)s.stale;
    w[TGW_FIRE_INVALID] = (int32_t)s.invalid;
    w[TGW_FIRED] = 1;
    w[TGW_STATE] = 3;
    IOLog("[thor guard] fired t=%u ms %d mc %s; power-off in %u ms\n", (unsigned)s.fire_ms, s.fire_mc, thor_guard_group_name(s.fire_group),
          THOR_GUARD_FIRE_WAIT_MS);
    IOSleep(THOR_GUARD_FIRE_WAIT_MS);
    if (s9u_poff_lowbat) {
        const int rc = s9u_poff_lowbat();
        w[TGW_RC] = thor_guard_rc_clamp(rc);
        if (rc == 0) {
            w[TGW_STATE] = 4;
            IOSleep(THOR_GUARD_POFF_WAIT_MS);   // its thread: sync, 2 s, SYSTEM_OFF; only a failed OFF and RESET come back here
            w[TGW_FB_WHY] = 3;
        } else {
            w[TGW_FB_WHY] = 1;
        }
    } else {
        w[TGW_FB_WHY] = 2;
    }
    IOLog("[thor guard] fallback %d: reboot_kernel(RB_HALT)\n", w[TGW_FB_WHY]);
    w[TGW_STATE] = 5;
    const int rc = reboot_kernel(THOR_GUARD_RB_HALT, (char *)"thor-thermal-guard");
    w[TGW_FB_RC] = thor_guard_rc_clamp(rc);
    w[TGW_STATE] = 6;
}

void guardThread(void *, wait_result_t) {
    w[TGW_STATE] = 2;
    uint64_t next = uptimeMs(), lastMove = next;
    uint32_t lastSamples = 0;
    for (;;) {
        const bool have = &native_thermal_info && &native_thermal_now;
        if (have && sheng_thermal_sample) {
            const uint32_t n = native_thermal_info[1];
            const uint64_t t = uptimeMs();
            if (n != lastSamples) {lastSamples = n; lastMove = t;}
            else if (t - lastMove >= THOR_GUARD_SAMPLE_IDLE_MS) {sheng_thermal_sample(); lastMove = t;}
        }
        const uint64_t now = uptimeMs();
        const int ready = have && native_thermal_info[0] == 2u;
        int32_t temps[THOR_GUARD_GROUPS];
        for (unsigned g = 0; g < THOR_GUARD_GROUPS; ++g) temps[g] = ready ? native_thermal_now[g] : THOR_GUARD_TEMP_NONE;
        const int act = thor_guard_temp_step(&gState, &gCfg, now, ready, ready ? native_thermal_info[1] : 0u, temps);
        thor_guard_fan_in in = {0, 0, 0, 0, 0, 0, 0};
        if (&native_thor_fan) {
            in.present = 1;
            in.state = (int32_t)native_thor_fan[TF_STATE]; in.duty = native_thor_fan[TF_DUTY]; in.rpm = native_thor_fan[TF_RPM];
            in.tn = native_thor_fan[TF_TN]; in.flags = native_thor_fan[TF_FLAGS]; in.mode = native_thor_fan[TF_MODE];
        }
        const uint32_t before = gState.fan_onsets, cleared = gState.fan_clears;
        thor_thermal_floor = thor_guard_fan_step(&gState, &gCfg, now, &in);
        if (gState.fan_onsets != before) IOLog("[thor guard] fan fault %x, pressure floor %u\n", gState.fan_why, gState.floor);
        if (gState.fan_clears != cleared) IOLog("[thor guard] fan fault cleared\n");
        publish();
        if (act == THOR_GUARD_ACT_FIRE) fire();
        next += THOR_GUARD_TICK_MS;
        const uint64_t t = uptimeMs();
        IOSleep(next > t ? (uint32_t)(next - t) : 1u);
        if (next + THOR_GUARD_TICK_MS < t) next = t;   // a long stall does not make a burst of ticks
    }
}
}  // namespace

extern "C" void thor_thermal_guard_probe(void) {
    unsigned on = 0;
    if (!PE_parse_boot_argn("thor-thermal-guard", &on, sizeof on) || on != 1 || w[TGW_STATE]) return;
    uint32_t mc = THOR_GUARD_MC_DEFAULT, ms = THOR_GUARD_MS_DEFAULT, after = 0, fake = 0;
    PE_parse_boot_argn("thor-thermal-guard-mc", &mc, sizeof mc);
    PE_parse_boot_argn("thor-thermal-guard-ms", &ms, sizeof ms);
    PE_parse_boot_argn("thor-thermal-guard-after", &after, sizeof after);
    uint32_t v = 0;
    if (PE_parse_boot_argn("thor-thermal-guard-fakefan", &v, sizeof v) && v > 0) fake = v;   // the token: the only way fake_s != 0
    thor_guard_cfg_make(&gCfg, mc, ms, after, fake);
    thor_guard_init(&gState);
    w[TGW_MC] = (int32_t)gCfg.mc; w[TGW_HOLD] = (int32_t)gCfg.hold_ms; w[TGW_AFTER] = (int32_t)gCfg.after_s; w[TGW_FAKE] = (int32_t)gCfg.fake_s;
    w[TGW_OFF] = boot_reset_platform_off_available ? boot_reset_platform_off_available() : -1;
    w[TGW_HOTG] = -1; w[TGW_MAXG] = -1; w[TGW_FIRE_G] = -1;
    w[TGW_STATE] = 1;
    IOLog("[thor guard] on mc=%d ms=%d after=%d fake=%d off=%d\n", w[TGW_MC], w[TGW_HOLD], w[TGW_AFTER], w[TGW_FAKE], w[TGW_OFF]);
    thread_t thread = nullptr;
    if (kernel_thread_start(guardThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);   // default kernel priority, as ThorFan
    else w[TGW_STATE] = -9;
}
