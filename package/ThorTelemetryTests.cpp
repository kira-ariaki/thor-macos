// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorTelemetry.h / ThorTelemetryFill.h and S9uGf.h times() (round T59, kern.thor_telemetry).
// Build: c++ -std=c++17 (and gnu++2b) -Wall -Wextra -Werror -I package package/ThorTelemetryTests.cpp -o t && ./t [--root <board>]
#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include <fstream>
#include <sstream>
#include <string>
#include "ThorTelemetryFill.h"
#include "ThorTelemetryBatt.h"
#include "ShengBattmgr.h"
#include "ThorFan.h"
#include "S9uGf.h"

static int failures, checks;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)
#define HAS(b) thor_telemetry_has(&t, THOR_TV_##b)
static const uint32_t N = THOR_TELEMETRY_NONE_U32;
static const int32_t NS = THOR_TELEMETRY_NONE_S32;

static thor_tele_in good() {
    thor_tele_in in; memset(&in, 0, sizeof in);
    in.th.has = 1; in.th.stage = 2; in.th.samples = 77;
    for (int i = 0; i < 48; ++i) in.th.mc[i] = 40000 + i * 100;
    for (int i = 0; i < 8; ++i) {in.th.now[i] = 41000 + i; in.th.peak[i] = 60000 + i;}
    for (unsigned d = 0; d < 3; ++d) {
        const uint32_t l[8] = {1000000 + d, 2000000 + d, 1, 1, 0, 0, 0, 0}; memcpy(in.th.lmh[d], l, sizeof l);
        const int32_t s[8] = {50, 5, 0, 0, 0, 0, 0, 900000}; memcpy(in.th.limit[d], s, sizeof s);
    }
    in.level.has = 1; in.level.level = 1;
    in.gpu.has = 1; in.gpu.stage = 0x95; in.gpu.vote[0] = 1; in.gpu.vote[1] = 3;
    in.fan.has = 1; in.fan.state = 2; in.fan.mode = 3; in.fan.flags = THOR_FAN_F_LPG | THOR_FAN_F_TLMM; in.fan.duty = 150; in.fan.rpm = 4200; in.fan.windows = 9; in.fan.level = 2;
    in.guard.has = 1; in.guard.state = 2; in.guard.hot = 50000; in.guard.max = 70000;
    in.top.has = 1; in.top.swaps = 1234;
    in.second.has = 1; in.second.state = 2; in.second.swaps = 10; in.second.copies = 9; in.second.pace_seq = 1; in.second.n = 20; in.second.p50 = 18;
    in.second.p90 = 34; in.second.max = 90; in.second.ret_n = 3; in.second.ret_avg = 700; in.second.ret_max = 1500; in.second.win_n = 1; in.second.win_s = 10; in.second.blits = 300;
    // on battery: 3.900 V, 718 mA out (the 2.8 W of Thor's Linux reading)
    in.bat.has = 1; in.bat.stats[0] = 4; in.bat.stats[1] = 66; in.bat.stats[2] = 3900; in.bat.stats[3] = -718; in.bat.stats[5] = 1; in.bat.stats[6] = 3;
    for (int i = 0; i < 7; ++i) in.bat.raw[i] = -999999;
    in.bat.raw[5] = 2950; in.bat.raw[7] = (int32_t)0xffffffffu;
    in.bat.charger[0] = 0; in.bat.charger[6] = 0; in.bat.charger[7] = 0; in.bat.charger[8] = 2;
    return in;
}
static thor_telemetry fill(const thor_tele_in &in, const thor_tele_window &w, int live, int thermalFresh = 1, uint64_t batAt = 95000, uint32_t batSeen = 1) {
    thor_telemetry t; thor_tele_blank(&t);
    const thor_tele_fresh f = {3, batSeen, batAt};
    thor_tele_fill_thermal(&t, &in, thermalFresh); thor_tele_fill_cpu(&t, &in, &w, live); thor_tele_fill_gpu(&t, &in, &w, live);
    thor_tele_fill_fan(&t, &in, THOR_FAN_F_LPG, THOR_FAN_F_HELD, THOR_FAN_F_TLMM, THOR_FAN_F_GAVEUP); thor_tele_fill_display(&t, &in, &w, live);
    thor_tele_fill_battery(&t, &in, &f, 100000);
    return t;
}
static bool noneFrom(const thor_telemetry &t) {   // every byte after the masks is a sentinel
    for (unsigned i = 0; i < 8; ++i) if (t.cpu_idle_ns[i] != THOR_TELEMETRY_NONE_U64) return false;
    const unsigned char *p = reinterpret_cast<const unsigned char *>(&t);
    for (size_t at = offsetof(thor_telemetry, cpu_idle_pm); at < sizeof t; at += 4) {
        uint32_t v; memcpy(&v, p + at, 4);
        if (v != (at < offsetof(thor_telemetry, sensor_mc) ? 0xffffffffu : 0x80000000u)) return false;
    }
    return true;
}

static void testLayout() {
    CHECK(sizeof(thor_telemetry) == 768);
    CHECK(offsetof(thor_telemetry, valid) == 24 && offsetof(thor_telemetry, sensor_valid) == 32 && offsetof(thor_telemetry, group_valid) == 40);
    CHECK(offsetof(thor_telemetry, cpu_idle_ns) == 56 && offsetof(thor_telemetry, cpu_idle_pm) == 120);
    CHECK(offsetof(thor_telemetry, reserved2) == sizeof(thor_telemetry) - 4);   // no tail padding
    thor_telemetry t; thor_tele_blank(&t);
    CHECK(noneFrom(t) && !t.valid && !t.sensor_valid && !t.group_valid && !t.cpu_valid && !t.domain_valid && !t.reserved);
    CHECK(thor_telemetry_ok(&t, sizeof t) && !thor_telemetry_ok(&t, sizeof t - 1));
    t.version = 2; CHECK(!thor_telemetry_ok(&t, sizeof t)); t.version = 1; t.magic ^= 1; CHECK(!thor_telemetry_ok(&t, sizeof t));
    CHECK(thor_tele_copy_plan(0, 0) == 0 && thor_tele_copy_plan(1, sizeof t) == 1 && thor_tele_copy_plan(1, 4096) == 1);
    CHECK(thor_tele_copy_plan(1, sizeof t - 1) == -1 && thor_tele_copy_plan(1, 0) == -1);
    CHECK(!thor_telemetry_has(&t, 64) && !thor_telemetry_has_sensor(&t, 48) && !thor_telemetry_has_cpu(&t, 0, 8) && !thor_telemetry_has_domain(&t, 0, 3));
}
static void testNothing() {   // no source: no bit, no zero
    thor_tele_in in; memset(&in, 0, sizeof in);
    thor_tele_window w = {};
    const thor_telemetry t = fill(in, w, 0);
    CHECK(noneFrom(t) && !t.valid && !t.sensor_valid && !t.group_valid && !t.cpu_valid && !t.domain_valid);
    in = good(); in.th.stage = 1; in.gpu.stage = 0; in.fan.state = 0; in.guard.state = 0; in.second.state = 0; in.bat.stats[0] = 0; in.top.has = 0; in.level.level = N;
    const thor_telemetry u = fill(in, w, 0);
    CHECK(noneFrom(u) && !u.valid && !u.sensor_valid && !u.group_valid && !u.domain_valid);
}
static void testThermal() {
    thor_tele_in in = good(); thor_tele_window w = {};
    in.th.mc[5] = THERMAL_NONE; in.th.mc[47] = 0; in.th.now[3] = THERMAL_NONE;
    thor_telemetry t = fill(in, w, 0);
    CHECK(HAS(THERMAL_SAMPLES) && t.thermal_samples == 77 && t.sensor_valid == (0xffffffffffffull & ~(1ull << 5)));
    CHECK(t.sensor_mc[5] == NS && t.sensor_mc[6] == 40600 && t.sensor_mc[47] == 0 && thor_telemetry_has_sensor(&t, 47));
    CHECK(t.group_valid == (0xffffu & ~(1u << 3)) && t.group_mc[3] == NS && t.group_peak_mc[3] == 60003 && t.group_mc[7] == 41007);
    for (unsigned d = 0; d < 3; ++d)
        CHECK(thor_telemetry_has_domain(&t, THOR_TD_CLOCK, d) && t.cpu_khz[d] == 1000000 + d && t.cpu_vote_khz[d] == 2000000 + d && t.cpu_busy_samples[d] == 50 &&
              t.cpu_limited[d] == 5 && t.cpu_limited_low_khz[d] == 900000 && t.cpu_limit_irq[d] == 0 && thor_telemetry_has_domain(&t, THOR_TD_IRQ, d));
    CHECK(!thor_telemetry_has_domain(&t, THOR_TD_GOV_MHZ, 0) && t.cpu_gov_mhz[0] == N);
    CHECK(HAS(THERMAL_LEVEL) && t.thermal_level == 1);
    in.th.lmh[1][0] = 0; in.th.lmh[2][1] = 0; in.th.lmh[0][7] = 2; in.th.limit[0][1] = 0; in.th.limit[0][7] = 0;
    t = fill(in, w, 0);
    CHECK(!thor_telemetry_has_domain(&t, THOR_TD_CLOCK, 1) && t.cpu_khz[1] == N && thor_telemetry_has_domain(&t, THOR_TD_VOTE, 1));
    CHECK(!thor_telemetry_has_domain(&t, THOR_TD_VOTE, 2) && t.cpu_khz[2] == N && t.cpu_limited[2] == N);
    CHECK(t.cpu_limit_irq[0] == N && t.cpu_limited[0] == 0 && t.cpu_limited_low_khz[0] == N);
    in = good(); in.th.lmh[1][2] = 0; t = fill(in, w, 0); CHECK(t.cpu_khz[1] == N);
    t = fill(good(), w, 0, 0);
    CHECK(!HAS(THERMAL_SAMPLES) && !t.sensor_valid && !t.group_valid && !t.domain_valid && t.sensor_mc[0] == NS);
    in = good(); in.freq.has = 1; in.freq.gov[3] = 2; in.freq.gov[4] = 1800; in.freq.gov[5] = 0;
    t = fill(in, w, 0);
    CHECK(t.cpu_gov_mhz[1] == 1800 && t.cpu_gov_busy_pct[1] == 0 && thor_telemetry_has_domain(&t, THOR_TD_GOV_BUSY, 1) && t.cpu_gov_mhz[0] == N);
}
static void testWindow() {
    thor_tele_edge a = {}, b = {};
    a.ns = 5000000000ull; b.ns = 6000000000ull; a.idle_ok = 0xff; b.idle_ok = 0xfb;   // cpu2 left out
    for (int c = 0; c < 8; ++c) {a.idle[c] = 1000; b.idle[c] = 1000 + (uint64_t)c * 100000000ull;}
    b.idle[7] = 1000 + 1200000000ull; b.idle[6] = 0; a.second_has = b.second_has = 1; a.second = 0xfffffff0u; b.second = 44;
    thor_tele_window w = {}; thor_tele_window_close(&w, &a, &b);
    CHECK(w.at_ms == 6000 && w.idle_ok == (0xffu & ~(1u << 2) & ~(1u << 6)) && w.idle_pm[0] == 0 && w.idle_pm[5] == 500 && w.idle_pm[7] == 1000);
    CHECK(w.second_ok && w.second_fps_x10 == 600);
    thor_tele_window z = {}; thor_tele_window_close(&z, &b, &a); CHECK(!z.at_ms && !z.idle_ok && !z.second_ok);
    CHECK(!thor_tele_window_live(&z, 100) && thor_tele_window_live(&w, 9000) && !thor_tele_window_live(&w, 9001));
    thor_tele_in in = good(); in.idle.ok = 0xfb; for (int c = 0; c < 8; ++c) in.idle.ns[c] = 7 + c;
    thor_telemetry t = fill(in, w, 1);
    CHECK(t.cpu_idle_pm[5] == 500 && thor_telemetry_has_cpu(&t, THOR_TC_IDLE_PM, 0) && t.cpu_idle_pm[0] == 0 && t.cpu_idle_pm[2] == N && t.cpu_idle_ns[2] == THOR_TELEMETRY_NONE_U64);
    CHECK(t.cpu_idle_ns[3] == 10 && t.cpu_valid == (0xfbu | 0xbbu << 8));
    t = fill(in, w, 0); CHECK(t.cpu_valid == 0xfbu && t.cpu_idle_pm[5] == N && !HAS(SECOND_FPS));
    in.perf.window = 1; in.perf.pm = 0; t = fill(in, w, 0); CHECK(HAS(CPU_LOAD) && t.cpu_load_pm == 0);
    CHECK(!HAS(LOAD_TEMP) && t.load_mean_mc == NS && t.load_max_mc == NS && !HAS(LOAD_LEVEL) && t.load_level_x100 == N);
    in.perf.samples = 9; in.perf.mc = 61000; in.perf.mc_max = 80000; in.perf.lvl_x100 = 0; t = fill(in, w, 0);
    CHECK(HAS(LOAD_TEMP) && t.load_mean_mc == 61000 && t.load_max_mc == 80000 && HAS(LOAD_LEVEL) && t.load_level_x100 == 0);
    thor_tele_fresh f = {}; thor_tele_fresh_step(&f, 0, 10); CHECK(!thor_tele_fresh_ok(&f, 10, 100));
    thor_tele_fresh_step(&f, 4, 20); thor_tele_fresh_step(&f, 4, 90); CHECK(f.at_ms == 20 && thor_tele_fresh_ok(&f, 120, 100) && !thor_tele_fresh_ok(&f, 121, 100));
    thor_tele_fresh_step(&f, 5, 130); CHECK(f.at_ms == 130);
}
static void testGpu() {
    thor_tele_window w = {}; w.gpu_n = 90; w.gpu_busy = 30;
    thor_tele_in in = good(); thor_telemetry t = fill(in, w, 1);
    CHECK(t.gpu_stage == 0x95 && t.gpu_opp == 1 && t.gpu_bw == 3 && t.gpu_clock_khz == 220000 && t.gpu_dcvs == 0 && HAS(GPU_DCVS) && t.gpu_restarts == 0 && HAS(GPU_RESTARTS));
    CHECK(t.gpu_busy_pm == 333 && t.gpu_busy_samples == 90 && !HAS(GPU_HW_BUSY) && t.gpu_hw_busy_pct == N);
    w.gpu_busy = 0; t = fill(in, w, 1); CHECK(HAS(GPU_BUSY) && t.gpu_busy_pm == 0);
    w.gpu_n = 19; t = fill(in, w, 1); CHECK(!HAS(GPU_BUSY) && t.gpu_busy_pm == N);
    w.gpu_n = 20; t = fill(in, w, 0); CHECK(!HAS(GPU_BUSY));
    in.gpu.vote[0] = 8; in.gpu.dcvs[0] = 1; in.gpu.dcvs[4] = 41; t = fill(in, w, 1); CHECK(t.gpu_clock_khz == 680000 && t.gpu_dcvs == 1 && !HAS(GPU_HW_BUSY));
    in.gpu.windows = 600; t = fill(in, w, 1); CHECK(HAS(GPU_HW_BUSY) && t.gpu_hw_busy_pct == 41);
    in.gpu.vote[0] = 9; t = fill(in, w, 1); CHECK(!HAS(GPU_CLOCK) && t.gpu_clock_khz == N && t.gpu_opp == N);
    in.gpu.vote[0] = 0; t = fill(in, w, 1); CHECK(!HAS(GPU_CLOCK));
    in = good(); in.gpu.stage = 0x8f; t = fill(in, w, 1); CHECK(HAS(GPU_STAGE) && !HAS(GPU_CLOCK) && !HAS(GPU_BUSY) && !HAS(GPU_DCVS));   // GX off
    in.gpu.stage = 0x87; t = fill(in, w, 1); CHECK(HAS(GPU_CLOCK));
    in.gpu.stage = 0xdead; t = fill(in, w, 1); CHECK(!HAS(GPU_CLOCK));
}
static void testFan() {
    thor_tele_window w = {}; thor_tele_in in = good(); thor_telemetry t = fill(in, w, 0);
    CHECK(t.fan_state == 2 && t.fan_duty == 150 && t.fan_rpm == 4200 && t.fan_level == 2 && t.fan_failsafe == 0 && HAS(FAN_FAILSAFE) && t.fan_mode == 3);
    CHECK(t.guard_state == 2 && t.guard_fired == 0 && HAS(GUARD_FIRED) && t.guard_hot_mc == 50000 && t.guard_max_mc == 70000 && t.thermal_floor == 0 && HAS(THERMAL_FLOOR));
    CHECK(!HAS(FAN_START) && t.fan_tries == N && t.fan_first_error == N && t.fan_error == N && t.fan_never_started == N);
    in.fan.tries = 1; t = fill(in, w, 0); CHECK(HAS(FAN_START) && t.fan_tries == 1 && t.fan_first_error == 0 && t.fan_error == 0 && t.fan_never_started == 0);
    in.fan.tries = 3; in.fan.err1 = 0x12; t = fill(in, w, 0); CHECK(t.fan_tries == 3 && t.fan_first_error == 0x12 && t.fan_error == 0 && t.fan_never_started == 0);
    in.fan.flags |= THOR_FAN_F_GAVEUP; t = fill(in, w, 0); CHECK(t.fan_never_started == 0);   // configured after all
    in.fan.tries = 13; in.fan.err = 0x21; in.fan.flags = THOR_FAN_F_TLMM | THOR_FAN_F_NOPLAN | THOR_FAN_F_GAVEUP; t = fill(in, w, 0);
    CHECK(t.fan_never_started == 1 && t.fan_error == 0x21 && t.fan_tries == 13 && !HAS(FAN_DUTY) && HAS(FAN_RPM));
    in.fan.mode = 1; t = fill(in, w, 0); CHECK(!HAS(FAN_START) && t.fan_never_started == N);
    in = good();
    in.fan.rpm = 0; t = fill(in, w, 0); CHECK(HAS(FAN_RPM) && t.fan_rpm == 0);
    in.fan.windows = 0; t = fill(in, w, 0); CHECK(!HAS(FAN_RPM) && t.fan_rpm == N);
    in = good(); in.fan.flags = THOR_FAN_F_TLMM; t = fill(in, w, 0); CHECK(!HAS(FAN_DUTY) && t.fan_duty == N && HAS(FAN_RPM));
    in.fan.flags = THOR_FAN_F_TLMM | THOR_FAN_F_LPG | THOR_FAN_F_HELD; t = fill(in, w, 0); CHECK(!HAS(FAN_DUTY));
    in = good(); in.fan.state = (uint32_t)-1; t = fill(in, w, 0); CHECK(t.fan_state == -1 && HAS(FAN_STATE) && !HAS(FAN_RPM) && !HAS(FAN_DUTY) && !HAS(FAN_LEVEL));
    in = good(); in.fan.mode = 2; t = fill(in, w, 0); CHECK(!HAS(FAN_LEVEL) && HAS(FAN_DUTY));
    in.guard.hot = THERMAL_NONE; t = fill(in, w, 0); CHECK(!HAS(GUARD_HOT) && HAS(GUARD_MAX));
    in.guard.state = 1; t = fill(in, w, 0); CHECK(HAS(GUARD_STATE) && !HAS(GUARD_FIRED) && t.guard_fired == N && !HAS(THERMAL_FLOOR));
}
static void testDisplay() {
    thor_tele_window w = {};
    uint64_t us[101]; us[0] = 1000000; for (int i = 1; i <= 100; ++i) us[i] = us[i - 1] + (i == 50 ? 90000 : i % 2 ? 8000 : 9000);
    thor_tele_frames(&w, us, 101);
    CHECK(w.top_ok && w.top_fps_x10 == 505 && w.top_n == 100 && w.top_p50 == 8000 && w.top_p90 == 9000 && w.top_p99 == 9000 && w.top_max == 90000);
    thor_tele_in in = good(); thor_telemetry t = fill(in, w, 1);
    CHECK(t.top_swaps == 1234 && t.top_fps_x10 == 505 && t.top_intervals == 100 && t.top_p50_us == 8000 && t.top_p90_us == 9000 && t.top_p99_us == 9000 && t.top_max_us == 90000);
    thor_tele_window q = {}; thor_tele_frames(&q, us, 0); t = fill(in, q, 1); CHECK(HAS(TOP_FPS) && t.top_fps_x10 == 0 && !HAS(TOP_P50) && t.top_p50_us == N && t.top_intervals == 0);
    uint64_t back[3] = {500, 400, 900}; thor_tele_frames(&q, back, 3); CHECK(q.top_n == 2 && q.top_p50 == 0 && q.top_max == 500);
    t = fill(in, w, 0); CHECK(!HAS(TOP_FPS) && t.top_fps_x10 == N && HAS(TOP_SWAPS));
    CHECK(t.second_state == 2 && t.second_swaps == 10 && t.second_copies == 9 && t.second_window_s == 10 && t.second_intervals == 20 && t.second_p50_ms == 18 && t.second_p90_ms == 34 && t.second_max_ms == 90);
    CHECK(t.second_retire_avg_us == 700 && t.second_retire_max_us == 1500 && t.bottom_blit_fps_x10 == 300);
    in.second.n = 0; in.second.ret_n = 0; in.second.blits = 0; t = fill(in, w, 0);
    CHECK(HAS(SECOND_INTERVALS) && t.second_intervals == 0 && !HAS(SECOND_P50) && !HAS(SECOND_MAX) && !HAS(SECOND_RETIRE_AVG) && HAS(BOTTOM_BLIT_FPS) && t.bottom_blit_fps_x10 == 0);
    in = good(); in.second.pace_seq = 0; t = fill(in, w, 0); CHECK(!HAS(SECOND_P50) && HAS(SECOND_WINDOW));
    in.second.win_n = 0; t = fill(in, w, 0); CHECK(!HAS(SECOND_WINDOW) && !HAS(BOTTOM_BLIT_FPS));
    in = good(); in.second.state = -65; t = fill(in, w, 0); CHECK(t.second_state == -65 && !HAS(SECOND_SWAPS) && t.second_swaps == N);
    static s9ugf::Table g; uint64_t out[512];
    const auto ns = [](uint64_t v) -> uint64_t {return v * 1000;};
    CHECK(s9ugf::times(g, out, 512, 0, ns) == -1);
    for (uint64_t i = 1; i <= 600; ++i) s9ugf::record(g, i, 0, 0, 1);
    CHECK(s9ugf::times(g, out, 512, 0, ns) == 512 && out[0] == 89 && out[511] == 600);
    CHECK(s9ugf::times(g, out, 512, 598, ns) == 3 && out[0] == 598 && s9ugf::times(g, out, 4, 0, ns) == 4 && out[0] == 597 && s9ugf::times(g, out, 512, 601, ns) == 0);
    g.r[(600 - 1) % 512].seq = 0; CHECK(s9ugf::times(g, out, 512, 598, ns) == 2);   // a record being written is skipped
}
// Rows of the device: T164A at 610 s (no cable) and T161A at 600 s (cable in).
static void testThorBatt() {
    const thor_tele_window w = {};
    uint32_t k[TBAT_WORDS] = {};
    int32_t *v = (int32_t *)&k[TBAT_VALUE];
    k[TBAT_STATE] = 3; k[TBAT_VALID] = THOR_BATT_ALL; k[TBAT_COMPLETE] = 24; k[TBAT_PUB] = 1; k[TBAT_PUB_PCT] = 96;
    v[TBF_STATUS] = 2; v[TBF_PRESENT] = 1; v[TBF_CAPACITY] = 9554; v[TBF_VOLTAGE] = 4221000; v[TBF_CURRENT] = -1936000;
    v[TBF_TEMPERATURE] = 3600; v[TBF_USB_VOLTAGE] = -1000;
    thor_tele_in in = good(); thor_tele_from_batt(&in, k); thor_telemetry t = fill(in, w, 0);
    CHECK(t.bat_level_pct == 96 && t.bat_mv == 4221 && t.bat_ma == -1936 && t.bat_temp_cc == 3600 && t.bat_status == 2 && t.bat_charging == 0 && HAS(BAT_CHARGING));
    CHECK(t.usb_online == 0 && HAS(USB_ONLINE) && !HAS(USB_VOLTAGE) && !HAS(USB_POWER));
    CHECK(t.sys_power_est_mw == -t.bat_power_mw && t.sys_power_est_mw >= 8171 && t.sys_power_est_mw <= 8172 && t.sys_power_basis == THOR_TELEMETRY_BASIS_BATTERY);
    k[TBAT_PUB_PCT] = 100; k[TBAT_PUB_EXT] = k[TBAT_PUB_CHG] = 1; v[TBF_STATUS] = 1; v[TBF_VOLTAGE] = 4418000; v[TBF_CURRENT] = 198000;
    v[TBF_USB_ONLINE] = 1; v[TBF_USB_VOLTAGE] = 4782000; v[TBF_USB_CURRENT] = 1969000;
    in = good(); thor_tele_from_batt(&in, k); t = fill(in, w, 0);
    CHECK(t.bat_level_pct == 100 && t.bat_charging == 1 && t.usb_online == 1 && t.usb_mv == 4782 && t.usb_ma == 1969 && t.sys_power_basis == THOR_TELEMETRY_BASIS_USB);
    CHECK(t.sys_power_est_mw == t.usb_power_mw - t.bat_power_mw && t.sys_power_est_mw > 8000 && t.sys_power_est_mw < 9000);
    const struct {unsigned from, tv;} f[] = {{TBF_VOLTAGE, THOR_TV_BAT_VOLTAGE}, {TBF_CURRENT, THOR_TV_BAT_CURRENT}, {TBF_TEMPERATURE, THOR_TV_BAT_TEMP},
        {TBF_STATUS, THOR_TV_BAT_STATUS}, {TBF_USB_ONLINE, THOR_TV_USB_ONLINE}, {TBF_USB_VOLTAGE, THOR_TV_USB_VOLTAGE}, {TBF_USB_CURRENT, THOR_TV_USB_CURRENT},
        {TBF_CAPACITY, THOR_TV_BAT_LEVEL}};
    for (const auto &x : f) {   // a field that was not read is missing, and only that one
        k[TBAT_VALID] = THOR_BATT_ALL & ~(1u << x.from); in = good(); thor_tele_from_batt(&in, k); t = fill(in, w, 0);
        for (const auto &y : f) CHECK(!!thor_telemetry_has(&t, y.tv) == (y.from != x.from));
    }
    k[TBAT_VALID] = THOR_BATT_ALL;
    const uint64_t bits = ~0ull << THOR_TV_BAT_LEVEL;
    const struct {unsigned word; uint32_t is;} no[] = {{TBAT_PUB, 0}, {TBAT_PUB, (uint32_t)-3}, {TBAT_PUB_STALE, 1}, {TBAT_COMPLETE, 0}, {TBAT_PUB_PCT, 0xffffffffu}};
    for (const auto &x : no) {   // not told to macOS, or unknown: nothing, also not what was in the record before
        const uint32_t was = k[x.word];
        k[x.word] = x.is; in = good(); thor_tele_from_batt(&in, k); t = fill(in, w, 0);
        CHECK(!(t.valid & bits) && t.bat_mv == NS && t.sys_power_est_mw == NS);
        k[x.word] = was;
    }
}
static void testBattery() {
    thor_tele_window w = {}; thor_tele_in in = good(); thor_telemetry t = fill(in, w, 0);
    CHECK(t.bat_level_pct == 66 && t.bat_mv == 3900 && t.bat_ma == -718 && t.bat_temp_cc == 2950 && t.bat_status == 2 && t.bat_charging == 0 && t.bat_age_s == 5);
    CHECK(t.usb_online == 0 && HAS(USB_ONLINE) && t.bat_power_mw == -2800 && t.usb_power_mw == 0 && HAS(USB_POWER));
    CHECK(t.sys_power_est_mw == 2800 && t.sys_power_basis == THOR_TELEMETRY_BASIS_BATTERY);
    in.bat.stats[3] = 200; t = fill(in, w, 0); CHECK(HAS(BAT_POWER) && !HAS(SYS_POWER_EST) && t.sys_power_est_mw == NS);   // no USB, charging: contradiction
    // charging: 9 V 2 A in, 4.2 V 3 A into the battery
    in = good(); in.bat.stats[2] = 4200; in.bat.stats[3] = 3000; in.bat.stats[5] = 1 | 2 | 4; in.bat.charger[0] = 1; in.bat.charger[6] = 9000; in.bat.charger[7] = 2000; in.bat.charger[8] = 1;
    t = fill(in, w, 0);
    CHECK(t.bat_power_mw == 12600 && t.usb_power_mw == 18000 && t.sys_power_est_mw == 5400 && t.sys_power_basis == THOR_TELEMETRY_BASIS_USB && t.bat_charging == 1 && t.usb_online == 1);
    in.bat.stats[3] = -500; t = fill(in, w, 0); CHECK(t.sys_power_est_mw == 18000 + 2100);   // USB and battery both feed the system
    in.bat.stats[3] = 5000; t = fill(in, w, 0); CHECK(!HAS(SYS_POWER_EST) && !HAS(SYS_POWER_BASIS) && HAS(USB_POWER));
    in.bat.charger[7] = -1; t = fill(in, w, 0); CHECK(!HAS(USB_CURRENT) && t.usb_ma == NS && !HAS(USB_POWER) && !HAS(SYS_POWER_EST) && HAS(USB_VOLTAGE));
    const struct {int bit; unsigned tv;} f[] = {{BmVoltage, THOR_TV_BAT_VOLTAGE}, {BmCurrent, THOR_TV_BAT_CURRENT}, {BmTemperature, THOR_TV_BAT_TEMP}, {BmStatus, THOR_TV_BAT_STATUS},
                                                 {BmUsbOnline, THOR_TV_USB_ONLINE}, {BmUsbVoltage, THOR_TV_USB_VOLTAGE}, {BmUsbCurrent, THOR_TV_USB_CURRENT}};
    for (const auto &x : f) {
        in = good(); in.bat.raw[7] = (int32_t)(0xffffffffu & ~(1u << x.bit)); t = fill(in, w, 0);
        CHECK(!thor_telemetry_has(&t, x.tv) && HAS(BAT_LEVEL));
        if (x.bit == BmVoltage || x.bit == BmCurrent) CHECK(!HAS(BAT_POWER) && t.bat_power_mw == NS && !HAS(SYS_POWER_EST));
        if (x.bit == BmUsbOnline) CHECK(!HAS(SYS_POWER_EST) && !HAS(BAT_CHARGING));
    }
    in = good(); in.bat.raw[7] = (int32_t)(0xffffffffu & ~(1u << BmCapacity)); t = fill(in, w, 0); CHECK(HAS(BAT_LEVEL));   // both gauges
    in.bat.raw[7] = (int32_t)(0xffffffffu & ~(1u << BmCapacity) & ~(1u << BmGauge2Full)); t = fill(in, w, 0); CHECK(!HAS(BAT_LEVEL) && t.bat_level_pct == N);
    in = good(); in.bat.raw[5] = 9001; t = fill(in, w, 0); CHECK(!HAS(BAT_TEMP)); in.bat.raw[5] = 0; t = fill(in, w, 0); CHECK(HAS(BAT_TEMP) && t.bat_temp_cc == 0);
    const uint64_t bits = ~0ull << THOR_TV_BAT_LEVEL;
    in = good(); in.bat.stats[0] = 5; t = fill(in, w, 0); CHECK(!(t.valid & bits));
    in = good(); in.bat.stats[5] = 0; t = fill(in, w, 0); CHECK(!(t.valid & bits));
    in = good(); t = fill(in, w, 0, 1, 95000, 0); CHECK(!(t.valid & bits) && t.bat_mv == NS);
    thor_telemetry u; thor_tele_blank(&u); const thor_tele_fresh old = {3, 1, 1000}; thor_tele_fill_battery(&u, &in, &old, 151001); CHECK(!u.valid && noneFrom(u));
    int32_t mw = 7; CHECK(thor_tele_mw(INT32_MIN, INT32_MIN, &mw) == 0 && mw == 7 && thor_tele_mw(-5000, 3000, &mw) && mw == -15000 && thor_tele_mw(1000000, 1000, &mw) && mw == 1000000 && !thor_tele_mw(1000001, 1000, &mw));
}
static std::string slurp(const std::string &p) {std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str();}
static void testSources(const std::string &root) {
    const std::string gpu = slurp(root + "/package/GpuPowerProbe.cpp"), log = slurp(root + "/package/BootLog.c"), build = slurp(root + "/scripts/build-gop-legacy-display-27.py");
    CHECK(gpu.find("kGpuMHz[9] = {0, 220, 295, 348, 401, 475, 550, 615, 680};") != std::string::npos);
    CHECK(log.find("if (&thor_telemetry_tick) thor_telemetry_tick();") != std::string::npos && build.find("('ThorTelemetry', ()),") != std::string::npos);
    CHECK(slurp(root + "/package/LegacyDisplayProbe.cpp").find("int native_legacy_frame_times(uint64_t *us,unsigned cap,uint64_t since_us)") != std::string::npos);
}
int main(int argc, char **argv) {
    // unary plus: the enums differ in type
    static_assert(+THOR_TB_STATUS == +BmStatus, "ShengBattmgr.h");
    static_assert(+THOR_TB_CAPACITY == +BmCapacity, "ShengBattmgr.h");
    static_assert(+THOR_TB_VOLTAGE == +BmVoltage, "ShengBattmgr.h");
    static_assert(+THOR_TB_CURRENT == +BmCurrent, "ShengBattmgr.h");
    static_assert(+THOR_TB_TEMP == +BmTemperature, "ShengBattmgr.h");
    static_assert(+THOR_TB_USB_ONLINE == +BmUsbOnline, "ShengBattmgr.h");
    static_assert(+THOR_TB_USB_VOLTAGE == +BmUsbVoltage, "ShengBattmgr.h");
    static_assert(+THOR_TB_USB_CURRENT == +BmUsbCurrent, "ShengBattmgr.h");
    static_assert(+THOR_TB_GAUGES == +BmGauge1Remaining, "ShengBattmgr.h");
    static_assert(+BmGauge2Full == THOR_TB_GAUGES + 3, "ShengBattmgr.h");
    static_assert(THOR_TELE_FRAMES == +s9ugf::kRecs, "S9uGf.h");
    testLayout(); testNothing(); testThermal(); testWindow(); testGpu(); testFan(); testDisplay(); testBattery(); testThorBatt();
    if (argc == 3 && !strcmp(argv[1], "--root")) testSources(argv[2]);
    printf("thor telemetry: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
