// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor telemetry, round T59: the read-only sysctl kern.thor_telemetry (struct thor_telemetry, ThorTelemetry.h) for the hardware-monitor
// app. Everything comes from words other board code already keeps in memory; which of them are valid is decided in ThorTelemetryFill.h
// (host-tested by ThorTelemetryTests.cpp). No device register, mapping, SPMI or DSP request here (gate5: thor-telemetry-no-access.py).
//
// thor_telemetry_tick runs on the boot log's thread, once a round (2 s). It does nothing before uptime 60 s, then allocates the record,
// registers the sysctl and notes whether the thermal and battery counters still move. A sampling thread starts with the first read of the
// sysctl and sleeps without a timer from 10 s after the last one. While it runs it looks every 10 ms whether a GPU job is outstanding
// (NativeAdreno's fences in memory, the driver's lock only when free) and once a second closes a window: idle shares, frame rates and
// the top display's intervals.
//
// GPU busy is that estimate because the hardware's counter (GMU 0x1f844 / 0x1f845) counts nothing useful until gpuDcvsThread
// has selected its source with three register writes, which only gpu-dcvs=1 does; then native_gpu_dcvs[4] has its value.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <string.h>
#include "ThorTelemetryFill.h"
#include "ThorTelemetryBatt.h"
#include "ThorFan.h"
#include "ThorThermalGuard.h"
#include "ThorPerf.h"
#include "ThorSecond.h"

extern "C" {
void thor_telemetry_tick(void);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority, thread_t *new_thread);
int ml_get_cpu_number(uint32_t phys_id);
#define TELE_WEAK __attribute__((weak_import))
uint64_t sheng_cpu_idle_mach(int cpu) TELE_WEAK;                                  // osfmk processor.c (zzye-sheng-cpu-idle.patch)
extern volatile uint32_t native_thermal_info[9] TELE_WEAK;                        // ThermalProbe.cpp
extern volatile int32_t native_thermal_mc[THERMAL_CONTROLLERS][THERMAL_SENSORS] TELE_WEAK;
extern volatile int32_t native_thermal_now[THERMAL_GROUPS] TELE_WEAK, native_thermal_peak[THERMAL_GROUPS] TELE_WEAK;
extern volatile uint32_t native_thermal_lmh[3][8] TELE_WEAK;
extern volatile int32_t native_thermal_limit[3][8] TELE_WEAK;
uint32_t native_thermal_level_published(void) TELE_WEAK;                          // ThermalLevel.cpp
extern volatile uint32_t native_cpufreq_gov[9] TELE_WEAK;                         // CpuFreqProbe.cpp
extern struct thor_perf_rec *volatile native_thor_perf TELE_WEAK;                 // BootUiTraceProbe.c
extern volatile uint32_t native_gpu_power_stage TELE_WEAK;                        // GpuPowerProbe.cpp
extern volatile uint32_t native_gpu_perf_vote[2] TELE_WEAK, native_gpu_restart[4] TELE_WEAK;
extern volatile uint32_t native_gpu_dcvs[15] TELE_WEAK, native_gpu_dcvs_windows[8] TELE_WEAK;
bool native_adreno_fences(uint32_t *submitted, uint32_t *retired) TELE_WEAK;      // NativeAdrenoPublish.cpp
extern volatile uint32_t native_thor_fan[THOR_FAN_WORDS] TELE_WEAK;               // ThorFan.cpp
extern volatile int32_t native_thor_guard[THOR_GUARD_WORDS] TELE_WEAK;            // ThorThermalGuard.cpp
extern volatile uint32_t native_legacy_swapstat[16] TELE_WEAK;                    // NativeLegacyDisplay.cpp
int native_legacy_frame_times(uint64_t *us, unsigned cap, uint64_t since_us) TELE_WEAK;   // LegacyDisplayProbe.cpp
extern struct thor_second_rec *volatile native_thor_second TELE_WEAK;             // ThorSecond.cpp
extern volatile int32_t native_battery_stats[16] TELE_WEAK;                       // BatteryProbe.cpp
extern volatile int32_t native_battery_raw[10] TELE_WEAK, native_charger_stats[16] TELE_WEAK;   // ShengBattery.cpp
extern volatile uint32_t native_thor_batt[TBAT_WORDS] TELE_WEAK;                  // ThorBattery.cpp
}

namespace {
static_assert(THOR_TELEMETRY_SENSORS == THERMAL_CONTROLLERS * THERMAL_SENSORS && THOR_TELEMETRY_GROUPS == THERMAL_GROUPS, "ThermalProbe.h");
struct State {
    IOLock *lock;                 // everything below; never held across a call into another driver
    sysctl_oid oid;
    uint64_t demandMs;            // uptime of the last read, 0 none
    uint32_t reads;
    bool thread, parked;
    thor_tele_fresh thermal, battery;
    thor_tele_window window;
    uint64_t frames[THOR_TELE_FRAMES];   // the sampling thread's own
};
// The only static: the kernel's __DATA has little room before the next retained segment (ThorSecond.h).
State *gState;

uint64_t uptimeNs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns;}
template <typename T, unsigned N> void copyWords(T (&to)[N], const volatile T *from) {for (unsigned i = 0; i < N; ++i) to[i] = from[i];}

uint32_t readIdle(uint64_t *ns) {
    uint32_t ok = 0;
    if (!sheng_cpu_idle_mach) return 0;
    for (unsigned c = 0; c < THOR_TELEMETRY_CPUS; ++c) {
        const int logical = ml_get_cpu_number(c << 8);   // -1: a core the scheduler does not run
        if (logical < 0) continue;
        absolutetime_to_nanoseconds(sheng_cpu_idle_mach(logical), &ns[c]);
        ok |= 1u << c;
    }
    return ok;
}
thor_second_rec *secondRec() {return &native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr;}
uint32_t thermalCount() {return &native_thermal_info ? native_thermal_info[1] : 0u;}
// Thor's own battery client when it runs, else ShengBattery.cpp.
bool thorBatt() {return &native_thor_batt && native_thor_batt[TBAT_STATE];}
uint32_t batteryCount() {if (thorBatt()) return native_thor_batt[TBAT_COMPLETE]; return &native_battery_stats ? static_cast<uint32_t>(native_battery_stats[6]) : 0u;}

void collect(thor_tele_in &in) {
    if (&native_thermal_info && &native_thermal_mc && &native_thermal_now && &native_thermal_peak && &native_thermal_lmh && &native_thermal_limit) {
        in.th.has = 1; in.th.stage = native_thermal_info[0]; in.th.samples = native_thermal_info[1];
        for (unsigned i = 0; i < THOR_TELEMETRY_SENSORS; ++i) in.th.mc[i] = native_thermal_mc[i / THERMAL_SENSORS][i % THERMAL_SENSORS];
        copyWords(in.th.now, native_thermal_now); copyWords(in.th.peak, native_thermal_peak);
        for (unsigned d = 0; d < 3; ++d) {copyWords(in.th.lmh[d], native_thermal_lmh[d]); copyWords(in.th.limit[d], native_thermal_limit[d]);}
    }
    if (native_thermal_level_published) {in.level.has = 1; in.level.level = native_thermal_level_published();}
    if (&native_cpufreq_gov) {in.freq.has = 1; copyWords(in.freq.gov, native_cpufreq_gov);}
    in.idle.ok = readIdle(in.idle.ns);
    if (const thor_perf_rec *p = &native_thor_perf ? native_thor_perf : nullptr) {
        in.perf.window = p->pub_window; in.perf.pm = thor_perf_permille(p->pub_total, p->pub_span);
        in.perf.samples = p->pub_samples; in.perf.mc = p->pub_mc; in.perf.mc_max = p->pub_mc_max; in.perf.lvl_x100 = p->pub_lvl_x100;
    }
    if (&native_gpu_power_stage && &native_gpu_perf_vote && &native_gpu_dcvs && &native_gpu_dcvs_windows && &native_gpu_restart) {
        in.gpu.has = 1; in.gpu.stage = native_gpu_power_stage; in.gpu.restarts = native_gpu_restart[0];
        copyWords(in.gpu.vote, native_gpu_perf_vote); copyWords(in.gpu.dcvs, native_gpu_dcvs); in.gpu.windows = native_gpu_dcvs_windows[0];
    }
    if (&native_thor_fan) {
        const volatile uint32_t *f = native_thor_fan;
        in.fan.has = 1; in.fan.state = f[TF_STATE]; in.fan.mode = f[TF_MODE]; in.fan.flags = f[TF_FLAGS]; in.fan.duty = f[TF_DUTY];
        in.fan.rpm = f[TF_RPM]; in.fan.windows = f[TF_TN]; in.fan.level = f[TF_LEVEL]; in.fan.failsafe = f[TF_FS];
        in.fan.tries = f[TF_TRIES]; in.fan.err1 = f[TF_ERR1]; in.fan.err = f[TF_SPMI_ERR];
    }
    if (&native_thor_guard) {
        const volatile int32_t *g = native_thor_guard;
        in.guard.has = 1; in.guard.state = g[TGW_STATE]; in.guard.fired = g[TGW_FIRED]; in.guard.fan = g[TGW_FAN]; in.guard.hot = g[TGW_HOT];
        in.guard.max = g[TGW_MAX]; in.guard.floor = static_cast<uint32_t>(g[TGW_FLOOR]);
    }
    if (&native_legacy_swapstat) {in.top.has = 1; in.top.swaps = native_legacy_swapstat[0];}
    if (const thor_second_rec *s = secondRec()) {
        in.second.has = 1; in.second.state = static_cast<int32_t>(s->k[TS_STATE]); in.second.swaps = s->k[TS_VAL_OK]; in.second.copies = s->k[TS_COPIES];
        in.second.pace_seq = s->pace[TSP_W_SEQ]; in.second.n = s->pace[TSP_W_N]; in.second.p50 = s->pace[TSP_W_P50]; in.second.p90 = s->pace[TSP_W_P90];
        in.second.max = s->pace[TSP_W_MAX]; in.second.ret_n = s->pace[TSP_W_RET_N]; in.second.ret_avg = s->pace[TSP_W_RET_AVG];
        in.second.ret_max = s->pace[TSP_W_RET_MAX]; in.second.win_n = s->win_n; in.second.win_s = s->win_dt; in.second.blits = s->win[TSW_BLIT];
    }
    if (thorBatt()) {
        uint32_t words[TBAT_WORDS];
        copyWords(words, native_thor_batt);
        thor_tele_from_batt(&in, words);
    } else if (&native_battery_stats && &native_battery_raw && &native_charger_stats) {
        in.bat.has = 1; copyWords(in.bat.stats, native_battery_stats); copyWords(in.bat.raw, native_battery_raw); copyWords(in.bat.charger, native_charger_stats);
    }
}

void readEdge(thor_tele_edge &e) {
    e = {};
    e.ns = uptimeNs();
    e.idle_ok = readIdle(e.idle);
    if (const thor_second_rec *s = secondRec()) {e.second_has = s->k[TS_STATE] == 2u; e.second = s->k[TS_VAL_OK];}
}
void sampleThread(void *, wait_result_t) {
    State &s = *gState;
    thread_set_thread_name(current_thread(), "thor-telemetry");
    for (;;) {
        thor_tele_edge from, to;
        thor_tele_window w = {};
        readEdge(from);
        do {
            IOSleep(10);
            uint32_t submitted = 0, retired = 0;
            if (native_adreno_fences && native_adreno_fences(&submitted, &retired)) {++w.gpu_n; if (submitted != retired) ++w.gpu_busy;}
        } while (uptimeNs() - from.ns < THOR_TELE_WINDOW_MS * 1000000ull);
        readEdge(to);
        const uint64_t us = to.ns / 1000u;
        const int n = native_legacy_frame_times ? native_legacy_frame_times(s.frames, THOR_TELE_FRAMES, us - THOR_TELE_FRAME_MS * 1000u) : -1;
        if (n >= 0) thor_tele_frames(&w, s.frames, static_cast<unsigned>(n));
        thor_tele_window_close(&w, &from, &to);
        IOLockLock(s.lock);
        s.window = w;
        while (uptimeNs() / 1000000u - s.demandMs > THOR_TELE_DEMAND_MS) {
            s.parked = true;
            IOLockSleep(s.lock, &s.parked, THREAD_UNINT);
        }
        s.parked = false;
        IOLockUnlock(s.lock);
    }
}

int teleSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!s) return ENOENT;
    const int plan = thor_tele_copy_plan(req->oldptr != 0, req->oldlen > req->oldidx ? req->oldlen - req->oldidx : 0u);
    if (plan < 0) return ENOMEM;
    thor_telemetry t;
    thor_tele_blank(&t);
    if (!plan) return SYSCTL_OUT(req, &t, sizeof t);   // the size only
    thor_tele_in in = {};
    collect(in);
    bool start = false;
    IOLockLock(s->lock);
    const uint64_t now = uptimeNs() / 1000000u;
    thor_tele_fresh_step(&s->thermal, thermalCount(), now);
    thor_tele_fresh_step(&s->battery, batteryCount(), now);
    const thor_tele_fresh thermal = s->thermal, battery = s->battery;
    const thor_tele_window w = s->window;
    t.reads = ++s->reads;
    s->demandMs = now;
    if (!s->thread) s->thread = start = true;
    else if (s->parked) IOLockWakeup(s->lock, &s->parked, true);
    IOLockUnlock(s->lock);
    if (start) {
        thread_t thread = nullptr;
        if (kernel_thread_start_priority(sampleThread, nullptr, 31, &thread) == KERN_SUCCESS) thread_deallocate(thread);
        else {IOLockLock(s->lock); s->thread = false; IOLockUnlock(s->lock);}   // the next read tries again
    }
    const int live = thor_tele_window_live(&w, now);
    t.uptime_ms = now;
    thor_tele_fill_thermal(&t, &in, thor_tele_fresh_ok(&thermal, now, THOR_TELE_THERMAL_STALE_MS));
    thor_tele_fill_cpu(&t, &in, &w, live);
    thor_tele_fill_gpu(&t, &in, &w, live);
    thor_tele_fill_fan(&t, &in, THOR_FAN_F_LPG, THOR_FAN_F_HELD, THOR_FAN_F_TLMM, THOR_FAN_F_GAVEUP);
    thor_tele_fill_display(&t, &in, &w, live);
    thor_tele_fill_battery(&t, &in, &battery, now);
    return SYSCTL_OUT(req, &t, sizeof t);
}
}  // namespace

extern "C" void thor_telemetry_tick(void) {
    const uint64_t now = uptimeNs() / 1000000u;
    if (now < THOR_TELE_START_MS) return;
    State *s = gState;
    if (!s) {
        s = static_cast<State *>(IOMallocZero(sizeof(State)));
        if (!s) return;
        s->lock = IOLockAlloc();
        if (!s->lock) {IOFree(s, sizeof(State)); return;}
        // As ShengBattery.cpp registerBatSysctl: CTLFLAG_OID2 with oid_descr and oid_version (arm64 panics without them)
        s->oid.oid_parent = &sysctl__kern_children; s->oid.oid_number = OID_AUTO;
        s->oid.oid_kind = static_cast<int>(CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
        s->oid.oid_name = const_cast<char *>("thor_telemetry"); s->oid.oid_handler = teleSysctl; s->oid.oid_fmt = const_cast<char *>("S,thor_telemetry");
        s->oid.oid_descr = const_cast<char *>("AYN Thor board telemetry, struct thor_telemetry (read only)"); s->oid.oid_version = SYSCTL_OID_VERSION;
        __atomic_store_n(&gState, s, __ATOMIC_RELEASE);
        sysctl_register_oid(&s->oid);
    }
    IOLockLock(s->lock);
    const uint64_t at = uptimeNs() / 1000000u;
    thor_tele_fresh_step(&s->thermal, thermalCount(), at);
    thor_tele_fresh_step(&s->battery, batteryCount(), at);
    IOLockUnlock(s->lock);
}
