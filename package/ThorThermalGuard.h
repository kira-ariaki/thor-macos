// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor over-temperature guard (boot argument thor-thermal-guard=1, default 0: ThorThermalGuard.cpp returns before anything): the
// pure part. The power-off decision, the fan-fault decision with its thermal-pressure floor, the native_thor_guard[] layout and the row
// texts. No kernel headers, no device access. C and C++ (BootLog.c includes it for the layout and the row texts). Host-tested by
// ThorThermalGuardTests.cpp (docs/thor-port-plan.md "Safety-first baseline", the device owner 2026-12-16 00:3x).
//
// Power-off decision (thor_guard_temp_step, one call per 200 ms tick):
//   - A tick uses a reading only when ThermalProbe is sampled (native_thermal_info[0] == 2) and its sample count differs from the one
//     the previous used reading had. Otherwise the tick is stale.
//   - Hottest = max over the 8 groups of native_thermal_now that are not THERMAL_NONE. A value above 150000 or below -40000 is invalid:
//     ignored and counted. A fresh tick whose groups are all none or invalid is empty and counts as stale for the timer.
//   - Trip: hottest >= threshold on every fresh, valid tick for at least hold ms (the time from the first such tick of the run to the
//     current one). A fresh valid tick below the threshold ends the run. More than 1000 ms since the last fresh valid tick also ends it.
//   - Nothing runs a timer before uptime after_s; ticks before then are still counted.
//   - One shot: after the first trip the step does nothing more.
// Fan fault (thor_guard_fan_step; it never powers off), from ThorFan.cpp's native_thor_fan[] while thor-fan runs (TF_STATE != 0):
//   - tach: 3 tach windows in a row (each a new TF_TN, not 0) that read rpm 0 while TF_DUTY >= 45. Duty 0..44 with rpm 0 resets the run.
//   - held: TF_FLAGS has THOR_FAN_F_HELD (a PMIC step failed after writes began; ThorFan leaves the duty where it was).
//   - state: TF_STATE negative (the fan thread stopped).
//   - nostart (T57): thor-fan=2/3 and the LPG never configured (no THOR_FAN_F_LPG), once ThorFan gave up (THOR_FAN_F_GAVEUP, after its
//     retries) or THOR_GUARD_FAN_START_MS after the guard first saw the fan thread, whatever that thread reports. T27..T55 ran nine
//     rounds without a fan and without this fault (duty 0, so the tach rule did not apply).
//   - stall: TF_STATE == 2 and TF_TN unchanged for more than 25 s (the loop takes a tach window every 10 s, every 2 s after a zero one). Not in the T23 request;
//     added because a hung fan thread is the plan's named gap and it only raises the pressure floor.
//   - fake: thor-thermal-guard-fakefan=<s> given (non-zero) and uptime >= s. Without that boot argument fake_s is 0 and this input is
//     never set (the token check, mutant K1 in ThorThermalGuardTests.cpp).
//   While any input is set the floor is THOR_GUARD_FLOOR_LEVEL (2, heavy); 10 s after all inputs clear it goes back to 0.
#ifndef THOR_THERMAL_GUARD_H
#define THOR_THERMAL_GUARD_H
#include <stdint.h>

#define THOR_GUARD_GROUPS 8u                  // ThermalProbe.h THERMAL_GROUPS (host test checks)
#define THOR_GUARD_TEMP_NONE INT32_MIN        // ThermalProbe.h THERMAL_NONE (host test checks)
#define THOR_GUARD_VALID_MAX 150000
#define THOR_GUARD_VALID_MIN (-40000)
#define THOR_GUARD_TICK_MS 200u
#define THOR_GUARD_GAP_MS 1000u
#define THOR_GUARD_MC_DEFAULT 105000u
#define THOR_GUARD_MC_MIN 50000u
#define THOR_GUARD_MC_MAX 110000u
#define THOR_GUARD_MS_DEFAULT 2000u
#define THOR_GUARD_MS_MIN 500u
#define THOR_GUARD_MS_MAX 10000u
#define THOR_GUARD_SECONDS_MAX 86400u         // after and fakefan are clamped to one day (row width; a larger after would only arm later)
#define THOR_GUARD_FIRE_WAIT_MS 3000u         // after a trip: BootLog's 2 s round writes the rows first
#define THOR_GUARD_POFF_WAIT_MS 20000u        // s9u_poff_lowbat returned 0: sync + 2 s + SYSTEM_OFF; still up after this = fallback
#define THOR_GUARD_SAMPLE_IDLE_MS 300u        // the probe's count has not moved this long: the guard samples itself
#define THOR_GUARD_FAN_DUTY_MIN 45u
#define THOR_GUARD_FAN_ZERO_WINDOWS 3u
#define THOR_GUARD_FAN_STALL_MS 25000u         // two tach periods of ThorFan.h and 5 s spare (host test checks)
#define THOR_GUARD_FLOOR_LEVEL 2u             // ThermalLevel.h THERMAL_LEVEL_HEAVY (host test checks)
#define THOR_GUARD_FLOOR_CLEAR_MS 10000u
#define THOR_GUARD_FAN_F_HELD 0x200u          // ThorFan.h THOR_FAN_F_HELD (host test checks)
#define THOR_GUARD_FAN_F_LPG 0x10u            // ThorFan.h THOR_FAN_F_LPG
#define THOR_GUARD_FAN_F_GAVEUP 0x400u        // ThorFan.h THOR_FAN_F_GAVEUP
#define THOR_GUARD_FAN_START_MS 110000u       // the fan thread's 30 s start, 12 retries of 5 s, 20 s spare
#define THOR_GUARD_RB_HALT 0x08               // bsd/sys/reboot.h RB_HALT
#define THOR_GUARD_RC_CLAMP 99

// Fan-fault reasons (bits of TGW_FAN_WHY).
#define THOR_GUARD_WHY_TACH 0x1u
#define THOR_GUARD_WHY_HELD 0x2u
#define THOR_GUARD_WHY_STATE 0x4u
#define THOR_GUARD_WHY_STALL 0x8u
#define THOR_GUARD_WHY_FAKE 0x10u
#define THOR_GUARD_WHY_NOSTART 0x20u

enum {THOR_GUARD_ACT_NONE = 0, THOR_GUARD_ACT_FIRE = 1};

typedef struct {
    uint32_t mc, hold_ms, after_s, fake_s;   // fake_s 0: no thor-thermal-guard-fakefan token
} thor_guard_cfg;

static inline uint32_t thor_guard_clamp(uint32_t v, uint32_t lo, uint32_t hi) {return v < lo ? lo : (v > hi ? hi : v);}
static inline void thor_guard_cfg_make(thor_guard_cfg *c, uint32_t mc, uint32_t hold_ms, uint32_t after_s, uint32_t fake_s) {
    c->mc = thor_guard_clamp(mc, THOR_GUARD_MC_MIN, THOR_GUARD_MC_MAX);
    c->hold_ms = thor_guard_clamp(hold_ms, THOR_GUARD_MS_MIN, THOR_GUARD_MS_MAX);
    c->after_s = after_s > THOR_GUARD_SECONDS_MAX ? THOR_GUARD_SECONDS_MAX : after_s;
    c->fake_s = fake_s > THOR_GUARD_SECONDS_MAX ? THOR_GUARD_SECONDS_MAX : fake_s;
}

typedef struct {
    // power-off decision
    uint32_t ticks, fresh, stale, invalid, empty;   // invalid: group values out of range; empty: fresh ticks without a valid group
    uint32_t last_samples;
    uint64_t last_good_ms;                          // time of the last fresh tick with a valid hottest
    int32_t hot, hot_group;                         // that tick's hottest and its group (-1: none yet)
    int32_t max, max_group;                         // the hottest seen (-1: none yet)
    uint64_t max_ms;
    uint64_t above_start_ms;
    uint32_t above_ms;                              // length of the current run at or above the threshold
    uint8_t have_samples, have_good, above, fired;
    uint64_t fire_ms;
    int32_t fire_mc, fire_group;
    uint32_t fire_ticks;
    // fan fault
    uint32_t fan_last_tn, fan_zero_run, fan_why, fan_why_seen, fan_onsets, fan_clears, floor;
    uint64_t fan_tn_ms, fan_clear_ms, fan_first_ms;
    uint8_t fan_present, fan_have_tn, fan_seen_run, fan_fault, fan_clearing;
} thor_guard_state;

static inline void thor_guard_init(thor_guard_state *s) {
    uint8_t *p = (uint8_t *)s;
    for (unsigned i = 0; i < sizeof *s; ++i) p[i] = 0;
    s->hot_group = s->max_group = s->fire_group = -1;
}

static inline int thor_guard_valid(int32_t v) {return v <= THOR_GUARD_VALID_MAX && v >= THOR_GUARD_VALID_MIN;}

// A stale or empty tick: the run ends once the last fresh valid tick is more than THOR_GUARD_GAP_MS old.
static inline void thor_guard_gap(thor_guard_state *s, uint64_t now_ms) {
    if (s->above && (!s->have_good || now_ms - s->last_good_ms > THOR_GUARD_GAP_MS)) {s->above = 0; s->above_ms = 0;}
}

// One tick. ready: native_thermal_info[0] == 2; samples: native_thermal_info[1]; now: native_thermal_now. Returns THOR_GUARD_ACT_FIRE
// once, on the tick that trips.
static inline int thor_guard_temp_step(thor_guard_state *s, const thor_guard_cfg *c, uint64_t now_ms, int ready, uint32_t samples,
                                       const int32_t now[THOR_GUARD_GROUPS]) {
    s->ticks++;
    if (s->fired) return THOR_GUARD_ACT_NONE;
    if (!ready || (s->have_samples && samples == s->last_samples)) {s->stale++; thor_guard_gap(s, now_ms); return THOR_GUARD_ACT_NONE;}
    s->have_samples = 1;
    s->last_samples = samples;
    s->fresh++;
    int32_t hot = 0;
    int group = -1;
    for (unsigned g = 0; g < THOR_GUARD_GROUPS; ++g) {
        const int32_t v = now[g];
        if (v == THOR_GUARD_TEMP_NONE) continue;
        if (!thor_guard_valid(v)) {s->invalid++; continue;}
        if (group < 0 || v > hot) {hot = v; group = (int)g;}
    }
    if (group < 0) {s->empty++; thor_guard_gap(s, now_ms); return THOR_GUARD_ACT_NONE;}
    s->hot = hot; s->hot_group = group;
    if (s->max_group < 0 || hot > s->max) {s->max = hot; s->max_group = group; s->max_ms = now_ms;}
    thor_guard_gap(s, now_ms);
    s->last_good_ms = now_ms; s->have_good = 1;
    if (now_ms < (uint64_t)c->after_s * 1000u || hot < (int32_t)c->mc) {s->above = 0; s->above_ms = 0; return THOR_GUARD_ACT_NONE;}
    if (!s->above) {s->above = 1; s->above_start_ms = now_ms;}
    s->above_ms = (uint32_t)(now_ms - s->above_start_ms);
    if (s->above_ms < c->hold_ms) return THOR_GUARD_ACT_NONE;
    s->fired = 1;
    s->fire_ms = now_ms; s->fire_mc = hot; s->fire_group = group; s->fire_ticks = s->ticks;
    return THOR_GUARD_ACT_FIRE;
}

// ThorFan's words as the fan step reads them (ThorThermalGuard.cpp copies TF_STATE, TF_DUTY, TF_RPM, TF_TN, TF_FLAGS, TF_MODE).
typedef struct {uint32_t present; int32_t state; uint32_t duty, rpm, tn, flags, mode;} thor_guard_fan_in;

// One tick of the fan rules. Returns the floor (0 or THOR_GUARD_FLOOR_LEVEL).
static inline uint32_t thor_guard_fan_step(thor_guard_state *s, const thor_guard_cfg *c, uint64_t now_ms, const thor_guard_fan_in *in) {
    uint32_t why = 0;
    if (in->present && in->state != 0) {
        if (in->state < 0) why |= THOR_GUARD_WHY_STATE;
        if (in->flags & THOR_GUARD_FAN_F_HELD) why |= THOR_GUARD_WHY_HELD;
        if (!s->fan_present) {s->fan_present = 1; s->fan_first_ms = now_ms;}
        if (in->mode >= 2u && !(in->flags & THOR_GUARD_FAN_F_LPG) &&
            ((in->flags & THOR_GUARD_FAN_F_GAVEUP) || now_ms - s->fan_first_ms >= THOR_GUARD_FAN_START_MS)) why |= THOR_GUARD_WHY_NOSTART;
        if (in->state == 2) {
            if (!s->fan_seen_run) {s->fan_seen_run = 1; s->fan_tn_ms = now_ms;}
            if (in->tn != 0 && (!s->fan_have_tn || in->tn != s->fan_last_tn)) {   // a new tach window
                s->fan_have_tn = 1; s->fan_last_tn = in->tn; s->fan_tn_ms = now_ms;
                if (in->duty >= THOR_GUARD_FAN_DUTY_MIN && in->rpm == 0) s->fan_zero_run++;
                else s->fan_zero_run = 0;
            } else if (now_ms - s->fan_tn_ms > THOR_GUARD_FAN_STALL_MS) why |= THOR_GUARD_WHY_STALL;
            if (s->fan_zero_run >= THOR_GUARD_FAN_ZERO_WINDOWS) why |= THOR_GUARD_WHY_TACH;
        }
    }
    if (c->fake_s != 0 && now_ms >= (uint64_t)c->fake_s * 1000u) why |= THOR_GUARD_WHY_FAKE;
    s->fan_why = why;
    s->fan_why_seen |= why;
    if (why) {
        if (!s->fan_fault) {s->fan_fault = 1; s->fan_onsets++;}
        s->fan_clearing = 0;
        s->floor = THOR_GUARD_FLOOR_LEVEL;
    } else if (s->fan_fault) {
        if (!s->fan_clearing) {s->fan_clearing = 1; s->fan_clear_ms = now_ms;}
        if (now_ms - s->fan_clear_ms >= THOR_GUARD_FLOOR_CLEAR_MS) {s->fan_fault = 0; s->fan_clearing = 0; s->floor = 0; s->fan_clears++;}
    }
    return s->floor;
}
// 0 no fault, 1 faulted, 2 inputs clear, floor held until the 10 s pass.
static inline uint32_t thor_guard_fan_state(const thor_guard_state *s) {return s->fan_fault ? (s->fan_clearing ? 2u : 1u) : 0u;}

static inline int32_t thor_guard_rc_clamp(int rc) {
    return rc > THOR_GUARD_RC_CLAMP ? THOR_GUARD_RC_CLAMP : (rc < -THOR_GUARD_RC_CLAMP ? -THOR_GUARD_RC_CLAMP : rc);
}

// ---- native_thor_guard[] (ThorThermalGuard.cpp writes, BootLog.c reads) ----
enum {
    TGW_STATE,      // 0 off (never started); 1 started; 2 ticking; 3 fired, waiting 3 s; 4 s9u_poff_lowbat started its thread;
                    // 5 fallback reboot_kernel(RB_HALT) called; 6 that returned; -9 no thread
    TGW_MC, TGW_HOLD, TGW_AFTER, TGW_FAKE,
    TGW_OFF,        // boot_reset_platform_off_available(): 1 PSCI SYSTEM_OFF available, 0 not, -1 handler not ours / getter missing
    TGW_TICKS, TGW_FRESH, TGW_STALE, TGW_INVALID, TGW_EMPTY,
    TGW_HOT, TGW_HOTG, TGW_MAX, TGW_MAXG, TGW_MAX_S,
    TGW_ABOVE_MS,
    TGW_FIRED, TGW_FIRE_MS, TGW_FIRE_MC, TGW_FIRE_G, TGW_FIRE_TICKS, TGW_FIRE_FRESH, TGW_FIRE_STALE, TGW_FIRE_INVALID,
    TGW_RC,         // s9u_poff_lowbat's return (clamped to +-99)
    TGW_FB_WHY,     // 0 no fallback; 1 s9u_poff_lowbat returned non-zero; 2 it is missing (weak); 3 still up 20 s after it returned 0
    TGW_FB_RC,      // reboot_kernel's return, when it returns (clamped)
    TGW_FAN, TGW_FAN_WHY, TGW_FAN_SEEN, TGW_FAN_ON, TGW_FAN_CLR, TGW_FLOOR,
    TGW_WORDS
};
#define THOR_GUARD_WORDS 48u

static inline const char *thor_guard_group_name(int g) {
    static const char *const names[THOR_GUARD_GROUPS] = {"cpu0-2", "cpu3-6", "cpu7", "cpuss", "gpu", "modem", "other", "unnamed"};
    return g >= 0 && g < (int)THOR_GUARD_GROUPS ? names[g] : "-";
}

// Rows (BootLog.c, tag "[thor guard]", log group LogPower). Two rows, because one row with every field would not fit 240 bytes; widths are
// counted in ThorThermalGuardTests.cpp at each field's type maximum (G 238, F 208 characters plus the newline).
// Off (state 0, thor-thermal-guard absent or not 1): "[thor guard] G st=0 off".
// G st=<TGW_STATE> mc=<threshold mC> ms=<hold> aft=<after s> fk=<fakefan s, 0 none> off=<PSCI SYSTEM_OFF: 1 yes, 0 no, -1 unknown>
//   n=<ticks> f=<fresh> s=<stale> i=<invalid values>/<empty ticks> hot=<hottest mC>/<group> max=<mC>/<group>@<uptime s> ab=<ms of the
//   current run at or above the threshold>
// F fired=<0/1> t=<uptime ms> mc=<hottest> g=<group> n=<ticks at the trip> rc=<s9u_poff_lowbat rc> fb=<TGW_FB_WHY>/<reboot_kernel rc>
//   | fan=<0 ok, 1 fault, 2 inputs clear, floor held> why=<now>/<ever> (THOR_GUARD_WHY_*) on=<onsets> clr=<clears> floor=<level>
#define THOR_GUARD_OFF_FMT "[thor guard] G st=%d off"
#define THOR_GUARD_G_FMT "[thor guard] G st=%d mc=%u ms=%u aft=%u fk=%u off=%d n=%u f=%u s=%u i=%u/%u hot=%d/%s max=%d/%s@%u ab=%u"
#define THOR_GUARD_F_FMT "[thor guard] F fired=%u t=%u mc=%d g=%s n=%u rc=%d fb=%u/%d | fan=%u why=%x/%x on=%u clr=%u floor=%u"
#endif
