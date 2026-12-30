// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor telemetry, round T59: from copies of the board's own records to struct thor_telemetry (ThorTelemetry.h). Pure logic, no kernel
// call and no device: ThorTelemetry.cpp copies the words in, ThorTelemetryTests.cpp runs the same code on a host.
// The kernel's C++ builds with -fsanitize=signed-integer-overflow: sums and products here are unsigned (gate5: no __ubsan symbol).
#ifndef THOR_TELEMETRY_FILL_H
#define THOR_TELEMETRY_FILL_H
#include "ThorTelemetry.h"
#include "ThermalProbe.h"
#ifndef KERNEL
#include <string.h>
#endif

#define THOR_TELE_START_MS 60000u          // nothing runs before this uptime
#define THOR_TELE_DEMAND_MS 10000u         // the window sampling stops this long after the last read
#define THOR_TELE_WINDOW_MS 1000u
#define THOR_TELE_FRAME_MS 2000u           // the top display's frame statistics look back this far
#define THOR_TELE_FRAMES 512u              // S9uGf.h kRecs
#define THOR_TELE_GPU_MIN 20u              // fewer samples in a window say nothing about the GPU
#define THOR_TELE_THERMAL_STALE_MS 5000u
#define THOR_TELE_BATTERY_STALE_MS 150000u // the battery manager refreshes at least every 60 s (ShengBattery.cpp kRefreshMs)
// GpuPowerProbe.cpp kGpuMHz (ThorTelemetryTests.cpp compares them).
static const uint32_t thor_tele_gpu_mhz[9] = {0, 220, 295, 348, 401, 475, 550, 615, 680};
// ShengBattmgr.h field numbers, as bits of native_battery_raw[7] (ThorTelemetryTests.cpp compares them).
enum {THOR_TB_STATUS = 0, THOR_TB_CAPACITY = 2, THOR_TB_VOLTAGE = 3, THOR_TB_CURRENT = 4, THOR_TB_TEMP = 5, THOR_TB_USB_ONLINE = 7,
      THOR_TB_USB_VOLTAGE = 9, THOR_TB_USB_CURRENT = 10, THOR_TB_GAUGES = 13};

// The board's words as copied at one read. has: the record is linked in and exists.
struct thor_tele_in {
    struct {uint32_t has, stage, samples; int32_t mc[THOR_TELEMETRY_SENSORS], now[THOR_TELEMETRY_GROUPS], peak[THOR_TELEMETRY_GROUPS];
            uint32_t lmh[3][8]; int32_t limit[3][8];} th;
    struct {uint32_t has, level;} level;                       // native_thermal_level_published, all ones when off
    struct {uint32_t has, gov[9];} freq;
    struct {uint32_t ok; uint64_t ns[THOR_TELEMETRY_CPUS];} idle;   // ok: bit per physical core the scheduler runs
    struct {uint32_t window, pm, samples; int32_t mc, mc_max, lvl_x100;} perf;                        // window 0: none finished
    struct {uint32_t has, stage, vote[2], dcvs[5], windows, restarts;} gpu;
    struct {uint32_t has, state, mode, flags, duty, rpm, windows, level, failsafe, tries, err1, err;} fan;
    struct {uint32_t has; int32_t state, fired, fan, hot, max; uint32_t floor;} guard;
    struct {uint32_t has, swaps;} top;
    struct {uint32_t has; int32_t state; uint32_t swaps, copies, pace_seq, n, p50, p90, max, ret_n, ret_avg, ret_max, win_n, win_s, blits;} second;
    struct {uint32_t has; int32_t stats[16], raw[10], charger[16];} bat;
};
// The last finished sampling window. at_ms 0: none.
struct thor_tele_window {
    uint64_t at_ms;
    uint32_t idle_ok, idle_pm[THOR_TELEMETRY_CPUS];
    uint32_t gpu_n, gpu_busy;                                  // samples that got an answer, and those with work outstanding
    uint32_t top_ok, top_fps_x10, top_n, top_p50, top_p90, top_p99, top_max;
    uint32_t second_ok, second_fps_x10;
};
// Whether a counter still moves.
struct thor_tele_fresh {uint32_t last, seen; uint64_t at_ms;};
static inline void thor_tele_fresh_step(struct thor_tele_fresh *f, uint32_t count, uint64_t now_ms) {
    if (!count || (f->seen && count == f->last)) return;
    f->last = count; f->seen = 1u; f->at_ms = now_ms;
}
static inline int thor_tele_fresh_ok(const struct thor_tele_fresh *f, uint64_t now_ms, uint32_t limit_ms) {
    return f->seen && now_ms - f->at_ms <= limit_ms;
}

static inline uint32_t thor_tele_mag(int32_t v) {return v < 0 ? 0u - (uint32_t)v : (uint32_t)v;}
// mV x mA in mW, rounded to zero. Returns 0 when it does not fit (no real reading gets near).
static inline int thor_tele_mw(int32_t mv, int32_t ma, int32_t *out) {
    const uint64_t m = (uint64_t)thor_tele_mag(mv) * thor_tele_mag(ma) / 1000u;
    if (m > 1000000u) return 0;   // 1 kW
    *out = (mv < 0) != (ma < 0) ? (int32_t)(0u - (uint32_t)m) : (int32_t)(uint32_t)m;
    return 1;
}
// a - b for values within +-1 kW.
static inline int32_t thor_tele_sub(int32_t a, int32_t b) {return (int32_t)((uint32_t)a - (uint32_t)b);}

// Per mille of span spent idle.
static inline uint32_t thor_tele_share_pm(uint64_t part, uint64_t span) {
    if (!span) return THOR_TELEMETRY_NONE_U32;
    return part >= span ? 1000u : (uint32_t)(part * 1000u / span);
}
static inline uint32_t thor_tele_rate_x10(uint32_t count, uint64_t span_ms) {
    if (!span_ms) return THOR_TELEMETRY_NONE_U32;
    const uint64_t r = (uint64_t)count * 10000u / span_ms;
    return r > 99999u ? 99999u : (uint32_t)r;
}
// The top display's window from the frame times (us, oldest first) at or after now_us - THOR_TELE_FRAME_MS. us is overwritten.
static inline void thor_tele_frames(struct thor_tele_window *w, uint64_t *us, unsigned n) {
    w->top_ok = 1u;
    w->top_fps_x10 = thor_tele_rate_x10(n, THOR_TELE_FRAME_MS);
    unsigned k = 0;
    for (unsigned i = 1; i < n; ++i) {
        const uint64_t a = us[i - 1u], b = us[i];
        us[i - 1u] = b >= a ? b - a : 0u;
        ++k;
    }
    w->top_n = k;
    if (!k) return;
    for (unsigned i = 1; i < k; ++i) {
        const uint64_t v = us[i];
        unsigned j = i;
        for (; j > 0 && us[j - 1u] > v; --j) us[j] = us[j - 1u];
        us[j] = v;
    }
    w->top_p50 = (uint32_t)us[(k * 50u + 99u) / 100u - 1u];   // nearest rank; every interval is under THOR_TELE_FRAME_MS
    w->top_p90 = (uint32_t)us[(k * 90u + 99u) / 100u - 1u];
    w->top_p99 = (uint32_t)us[(k * 99u + 99u) / 100u - 1u];
    w->top_max = (uint32_t)us[k - 1u];
}

// The counters at one edge of a window, and the shares and rates between two edges (gpu_* and top_* are the caller's).
struct thor_tele_edge {uint64_t ns; uint32_t idle_ok, second_has, second; uint64_t idle[THOR_TELEMETRY_CPUS];};
static inline void thor_tele_window_close(struct thor_tele_window *w, const struct thor_tele_edge *a, const struct thor_tele_edge *b) {
    const uint64_t span = b->ns > a->ns ? b->ns - a->ns : 0u;
    w->idle_ok = 0; w->second_ok = 0;
    if (!span) return;
    for (unsigned c = 0; c < THOR_TELEMETRY_CPUS; ++c) {
        if (!((a->idle_ok & b->idle_ok) >> c & 1u) || b->idle[c] < a->idle[c]) continue;
        w->idle_pm[c] = thor_tele_share_pm(b->idle[c] - a->idle[c], span);
        w->idle_ok |= 1u << c;
    }
    if (a->second_has && b->second_has && span >= 1000000u) {
        w->second_fps_x10 = thor_tele_rate_x10(b->second - a->second, span / 1000000u);
        w->second_ok = 1u;
    }
    w->at_ms = b->ns / 1000000u;
}

static inline void thor_tele_blank(thor_telemetry *t) {
    memset(t, 0xff, sizeof *t);
    t->magic = THOR_TELEMETRY_MAGIC; t->version = THOR_TELEMETRY_VERSION; t->size = (uint32_t)sizeof *t; t->reads = 0;
    t->uptime_ms = t->valid = t->sensor_valid = 0;
    t->group_valid = t->cpu_valid = t->domain_valid = t->reserved = 0;
    for (unsigned i = 0; i < THOR_TELEMETRY_SENSORS; ++i) t->sensor_mc[i] = THOR_TELEMETRY_NONE_S32;
    for (unsigned i = 0; i < THOR_TELEMETRY_GROUPS; ++i) t->group_mc[i] = t->group_peak_mc[i] = THOR_TELEMETRY_NONE_S32;
    t->load_mean_mc = t->load_max_mc = THOR_TELEMETRY_NONE_S32;
    t->fan_state = t->guard_state = t->guard_hot_mc = t->guard_max_mc = t->second_state = THOR_TELEMETRY_NONE_S32;
    t->bat_mv = t->bat_ma = t->bat_temp_cc = t->usb_mv = t->usb_ma = THOR_TELEMETRY_NONE_S32;
    t->bat_power_mw = t->usb_power_mw = t->sys_power_est_mw = t->reserved2 = THOR_TELEMETRY_NONE_S32;
}

#define THOR_TELE_SET(field, bit, value) do {t->field = (value); t->valid |= 1ull << (bit);} while (0)
#define THOR_TELE_DOM(field, kind, value) do {t->field[d] = (value); t->domain_valid |= 1u << ((kind) * 3u + d);} while (0)

static inline void thor_tele_fill_thermal(thor_telemetry *t, const struct thor_tele_in *in, int fresh) {
    if (!in->th.has || in->th.stage != 2u || !fresh) return;
    THOR_TELE_SET(thermal_samples, THOR_TV_THERMAL_SAMPLES, in->th.samples);
    for (unsigned i = 0; i < THOR_TELEMETRY_SENSORS; ++i)
        if (in->th.mc[i] != THERMAL_NONE) {t->sensor_mc[i] = in->th.mc[i]; t->sensor_valid |= 1ull << i;}
    for (unsigned g = 0; g < THOR_TELEMETRY_GROUPS; ++g) {
        if (in->th.now[g] != THERMAL_NONE) {t->group_mc[g] = in->th.now[g]; t->group_valid |= 1u << g;}
        if (in->th.peak[g] != THERMAL_NONE) {t->group_peak_mc[g] = in->th.peak[g]; t->group_valid |= 1u << (8u + g);}
    }
    for (unsigned d = 0; d < THOR_TELEMETRY_DOMAINS; ++d) {
        const uint32_t *l = in->th.lmh[d];
        const int32_t *s = in->th.limit[d];
        if (!l[1]) continue;   // the domain's window did not map, or it was never read
        THOR_TELE_DOM(cpu_vote_khz, THOR_TD_VOTE, l[1]);
        if (l[2] && l[0]) THOR_TELE_DOM(cpu_khz, THOR_TD_CLOCK, l[0]);   // a cluster that is off reads 0
        THOR_TELE_DOM(cpu_busy_samples, THOR_TD_BUSY, (uint32_t)s[0]);
        THOR_TELE_DOM(cpu_limited, THOR_TD_LIMITED, (uint32_t)s[1]);
        if (s[1] > 0 && s[7] > 0) THOR_TELE_DOM(cpu_limited_low_khz, THOR_TD_LOW, (uint32_t)s[7]);
        if (l[7] <= 1u) THOR_TELE_DOM(cpu_limit_irq, THOR_TD_IRQ, l[7]);   // 2: the interrupt controller is not mapped
    }
}

static inline void thor_tele_fill_cpu(thor_telemetry *t, const struct thor_tele_in *in, const struct thor_tele_window *w, int live) {
    for (unsigned c = 0; c < THOR_TELEMETRY_CPUS; ++c) {
        if ((in->idle.ok >> c) & 1u) {t->cpu_idle_ns[c] = in->idle.ns[c]; t->cpu_valid |= 1u << (THOR_TC_IDLE_NS * 8u + c);}
        if (live && ((w->idle_ok >> c) & 1u)) {t->cpu_idle_pm[c] = w->idle_pm[c]; t->cpu_valid |= 1u << (THOR_TC_IDLE_PM * 8u + c);}
    }
    if (in->freq.has)
        for (unsigned d = 0; d < THOR_TELEMETRY_DOMAINS; ++d) {
            if (!in->freq.gov[d * 3u + 1u]) continue;   // no finished governor window
            THOR_TELE_DOM(cpu_gov_mhz, THOR_TD_GOV_MHZ, in->freq.gov[d * 3u + 1u]);
            THOR_TELE_DOM(cpu_gov_busy_pct, THOR_TD_GOV_BUSY, in->freq.gov[d * 3u + 2u]);
        }
    if (in->perf.window) {
        THOR_TELE_SET(cpu_load_pm, THOR_TV_CPU_LOAD, in->perf.pm);
        if (in->perf.samples) {   // else ThorPerf.h publishes 0 mC
            THOR_TELE_SET(load_mean_mc, THOR_TV_LOAD_TEMP, in->perf.mc);
            t->load_max_mc = in->perf.mc_max;
            if (in->perf.lvl_x100 >= 0) THOR_TELE_SET(load_level_x100, THOR_TV_LOAD_LEVEL, (uint32_t)in->perf.lvl_x100);
        }
    }
    if (in->level.has && in->level.level != THOR_TELEMETRY_NONE_U32) THOR_TELE_SET(thermal_level, THOR_TV_THERMAL_LEVEL, in->level.level);
}

// The GPU's first vote was answered and its GX domain read on (GpuPowerProbe.cpp gpuOn: 0x87, then gpuStart's 0x90 + step; 0x8f GX off).
static inline int thor_tele_gpu_voted(uint32_t stage) {return stage == 0x87u || (stage >= 0x90u && stage <= 0x9fu);}
static inline void thor_tele_fill_gpu(thor_telemetry *t, const struct thor_tele_in *in, const struct thor_tele_window *w, int live) {
    if (!in->gpu.has || !in->gpu.stage) return;
    THOR_TELE_SET(gpu_stage, THOR_TV_GPU_STAGE, in->gpu.stage);
    if (!thor_tele_gpu_voted(in->gpu.stage)) return;
    const uint32_t opp = in->gpu.vote[0];
    if (opp >= 1u && opp <= 8u) {
        THOR_TELE_SET(gpu_opp, THOR_TV_GPU_OPP, opp);
        THOR_TELE_SET(gpu_bw, THOR_TV_GPU_BW, in->gpu.vote[1]);
        THOR_TELE_SET(gpu_clock_khz, THOR_TV_GPU_CLOCK, thor_tele_gpu_mhz[opp] * 1000u);
    }
    THOR_TELE_SET(gpu_dcvs, THOR_TV_GPU_DCVS, in->gpu.dcvs[0] ? 1u : 0u);
    THOR_TELE_SET(gpu_restarts, THOR_TV_GPU_RESTARTS, in->gpu.restarts);
    if (in->gpu.dcvs[0] && in->gpu.windows) THOR_TELE_SET(gpu_hw_busy_pct, THOR_TV_GPU_HW_BUSY, in->gpu.dcvs[4]);
    if (live && w->gpu_n >= THOR_TELE_GPU_MIN) {
        THOR_TELE_SET(gpu_busy_pm, THOR_TV_GPU_BUSY, thor_tele_share_pm(w->gpu_busy, w->gpu_n));
        THOR_TELE_SET(gpu_busy_samples, THOR_TV_GPU_BUSY_SAMPLES, w->gpu_n);
    }
}

// flag_*: ThorFan.h THOR_FAN_F_LPG, _HELD, _TLMM, _GAVEUP (ThorTelemetry.cpp passes them).
static inline void thor_tele_fill_fan(thor_telemetry *t, const struct thor_tele_in *in, uint32_t flag_lpg, uint32_t flag_held, uint32_t flag_tlmm,
                                      uint32_t flag_gaveup) {
    if (in->fan.has && in->fan.state) {
        THOR_TELE_SET(fan_state, THOR_TV_FAN_STATE, (int32_t)in->fan.state);
        THOR_TELE_SET(fan_mode, THOR_TV_FAN_MODE, in->fan.mode);
        THOR_TELE_SET(fan_flags, THOR_TV_FAN_FLAGS, in->fan.flags);
        if (in->fan.mode >= 2u && in->fan.tries) {   // mode 1 configures nothing
            THOR_TELE_SET(fan_tries, THOR_TV_FAN_START, in->fan.tries);
            t->fan_first_error = in->fan.err1; t->fan_error = in->fan.err;
            t->fan_never_started = (in->fan.flags & flag_gaveup) && !(in->fan.flags & flag_lpg) ? 1u : 0u;
        }
        if (in->fan.state == 2u) {
            if ((in->fan.flags & flag_lpg) && !(in->fan.flags & flag_held)) THOR_TELE_SET(fan_duty, THOR_TV_FAN_DUTY, in->fan.duty);
            if ((in->fan.flags & flag_tlmm) && in->fan.windows) THOR_TELE_SET(fan_rpm, THOR_TV_FAN_RPM, in->fan.rpm);
            if (in->fan.mode == 3u) {
                THOR_TELE_SET(fan_level, THOR_TV_FAN_LEVEL, in->fan.level);
                THOR_TELE_SET(fan_failsafe, THOR_TV_FAN_FAILSAFE, in->fan.failsafe);
            }
        }
    }
    if (in->guard.has && in->guard.state) {
        THOR_TELE_SET(guard_state, THOR_TV_GUARD_STATE, in->guard.state);
        if (in->guard.state >= 2) {
            THOR_TELE_SET(guard_fired, THOR_TV_GUARD_FIRED, (uint32_t)in->guard.fired);
            THOR_TELE_SET(guard_fan, THOR_TV_GUARD_FAN, (uint32_t)in->guard.fan);
            THOR_TELE_SET(thermal_floor, THOR_TV_THERMAL_FLOOR, in->guard.floor);
            if (in->guard.hot != THERMAL_NONE) THOR_TELE_SET(guard_hot_mc, THOR_TV_GUARD_HOT, in->guard.hot);
            if (in->guard.max != THERMAL_NONE) THOR_TELE_SET(guard_max_mc, THOR_TV_GUARD_MAX, in->guard.max);
        }
    }
}

static inline void thor_tele_fill_display(thor_telemetry *t, const struct thor_tele_in *in, const struct thor_tele_window *w, int live) {
    if (in->top.has) THOR_TELE_SET(top_swaps, THOR_TV_TOP_SWAPS, in->top.swaps);
    if (live && w->top_ok) {
        THOR_TELE_SET(top_fps_x10, THOR_TV_TOP_FPS, w->top_fps_x10);
        THOR_TELE_SET(top_intervals, THOR_TV_TOP_INTERVALS, w->top_n);
        if (w->top_n) {
            THOR_TELE_SET(top_p50_us, THOR_TV_TOP_P50, w->top_p50);
            THOR_TELE_SET(top_p90_us, THOR_TV_TOP_P90, w->top_p90);
            THOR_TELE_SET(top_p99_us, THOR_TV_TOP_P99, w->top_p99);
            THOR_TELE_SET(top_max_us, THOR_TV_TOP_MAX, w->top_max);
        }
    }
    if (!in->second.has || !in->second.state) return;
    THOR_TELE_SET(second_state, THOR_TV_SECOND_STATE, in->second.state);
    if (in->second.state != 2) return;
    THOR_TELE_SET(second_swaps, THOR_TV_SECOND_SWAPS, in->second.swaps);
    THOR_TELE_SET(second_copies, THOR_TV_SECOND_COPIES, in->second.copies);
    if (live && w->second_ok) THOR_TELE_SET(second_fps_x10, THOR_TV_SECOND_FPS, w->second_fps_x10);
    if (!in->second.win_n || !in->second.win_s) return;
    THOR_TELE_SET(second_window_s, THOR_TV_SECOND_WINDOW, in->second.win_s);
    THOR_TELE_SET(bottom_blit_fps_x10, THOR_TV_BOTTOM_BLIT_FPS, thor_tele_rate_x10(in->second.blits, (uint64_t)in->second.win_s * 1000u));
    if (!in->second.pace_seq) return;
    THOR_TELE_SET(second_intervals, THOR_TV_SECOND_INTERVALS, in->second.n);
    if (in->second.n) {   // no interval, no percentile
        THOR_TELE_SET(second_p50_ms, THOR_TV_SECOND_P50, in->second.p50);
        THOR_TELE_SET(second_p90_ms, THOR_TV_SECOND_P90, in->second.p90);
        THOR_TELE_SET(second_max_ms, THOR_TV_SECOND_MAX, in->second.max);
    }
    if (in->second.ret_n) {
        THOR_TELE_SET(second_retire_avg_us, THOR_TV_SECOND_RETIRE_AVG, in->second.ret_avg);
        THOR_TELE_SET(second_retire_max_us, THOR_TV_SECOND_RETIRE_MAX, in->second.ret_max);
    }
}

// The battery as ShengBattery.cpp published it from the audio DSP (native_battery_raw[7]: a bit per property the firmware answered). Nothing
// here starts the DSP: without it every field stays invalid.
static inline void thor_tele_fill_battery(thor_telemetry *t, const struct thor_tele_in *in, const struct thor_tele_fresh *f, uint64_t now_ms) {
    if (!in->bat.has || in->bat.stats[0] != 4 || !(in->bat.stats[5] & 1) || !thor_tele_fresh_ok(f, now_ms, THOR_TELE_BATTERY_STALE_MS)) return;
    const uint32_t v = (uint32_t)in->bat.raw[7];
    const int32_t *s = in->bat.stats, *c = in->bat.charger;
#define THOR_TELE_BAT(b) ((v >> (b)) & 1u)
    THOR_TELE_SET(bat_age_s, THOR_TV_BAT_AGE, (uint32_t)((now_ms - f->at_ms) / 1000u));
    if ((THOR_TELE_BAT(THOR_TB_CAPACITY) || ((v >> THOR_TB_GAUGES) & 15u) == 15u) && s[1] >= 0 && s[1] <= 100)
        THOR_TELE_SET(bat_level_pct, THOR_TV_BAT_LEVEL, (uint32_t)s[1]);
    const int mv = THOR_TELE_BAT(THOR_TB_VOLTAGE) && s[2] > 0, ma = THOR_TELE_BAT(THOR_TB_CURRENT) != 0;
    if (mv) THOR_TELE_SET(bat_mv, THOR_TV_BAT_VOLTAGE, s[2]);
    if (ma) THOR_TELE_SET(bat_ma, THOR_TV_BAT_CURRENT, s[3]);
    if (THOR_TELE_BAT(THOR_TB_TEMP) && in->bat.raw[5] >= -4000 && in->bat.raw[5] <= 9000) THOR_TELE_SET(bat_temp_cc, THOR_TV_BAT_TEMP, in->bat.raw[5]);
    if (THOR_TELE_BAT(THOR_TB_STATUS) && c[8] >= 0) THOR_TELE_SET(bat_status, THOR_TV_BAT_STATUS, (uint32_t)c[8]);
    const int online = THOR_TELE_BAT(THOR_TB_USB_ONLINE) && c[0] >= 0;
    if (online) THOR_TELE_SET(usb_online, THOR_TV_USB_ONLINE, c[0] ? 1u : 0u);
    if (online && THOR_TELE_BAT(THOR_TB_STATUS)) THOR_TELE_SET(bat_charging, THOR_TV_BAT_CHARGING, (s[5] >> 2) & 1 ? 1u : 0u);
    const int umv = THOR_TELE_BAT(THOR_TB_USB_VOLTAGE) && c[6] >= 0, uma = THOR_TELE_BAT(THOR_TB_USB_CURRENT) && c[7] >= 0;
    if (umv) THOR_TELE_SET(usb_mv, THOR_TV_USB_VOLTAGE, c[6]);
    if (uma) THOR_TELE_SET(usb_ma, THOR_TV_USB_CURRENT, c[7]);
#undef THOR_TELE_BAT
    int32_t bp = 0, up = 0;
    const int hasBp = mv && ma && thor_tele_mw(s[2], s[3], &bp), hasUp = umv && uma && thor_tele_mw(c[6], c[7], &up);
    if (hasBp) THOR_TELE_SET(bat_power_mw, THOR_TV_BAT_POWER, bp);
    if (hasUp) THOR_TELE_SET(usb_power_mw, THOR_TV_USB_POWER, up);
    if (!online || !hasBp) return;
    if (!c[0]) {
        if (bp >= 0) return;   // no USB and no discharge: the current's sign or the reading is wrong, no estimate
        THOR_TELE_SET(sys_power_est_mw, THOR_TV_SYS_POWER_EST, thor_tele_sub(0, bp));
        THOR_TELE_SET(sys_power_basis, THOR_TV_SYS_POWER_BASIS, (uint32_t)THOR_TELEMETRY_BASIS_BATTERY);
    } else if (hasUp && up > bp) {   // the system cannot use nothing or less
        THOR_TELE_SET(sys_power_est_mw, THOR_TV_SYS_POWER_EST, thor_tele_sub(up, bp));
        THOR_TELE_SET(sys_power_basis, THOR_TV_SYS_POWER_BASIS, (uint32_t)THOR_TELEMETRY_BASIS_USB);
    }
}

// A window counts while it is at most three window lengths old.
static inline int thor_tele_window_live(const struct thor_tele_window *w, uint64_t now_ms) {
    return w->at_ms && now_ms - w->at_ms <= 3u * THOR_TELE_WINDOW_MS;
}
// What sysctl's old buffer gets: 0 the size only (no buffer), 1 the structure, -1 refused (too short, nothing copied).
static inline int thor_tele_copy_plan(int has_buffer, uint64_t room) {
    if (!has_buffer) return 0;
    return room < sizeof(thor_telemetry) ? -1 : 1;
}
#endif
