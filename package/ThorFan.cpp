// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor fan (boot argument thor-fan, default 0: nothing below runs; docs/thor-port-plan.md "Fan", the device owner 2026-12-15 21:5x).
// Pure logic, register plans and guards: ThorFan.h (host-tested by ThorFanTests.cpp). One kernel thread, started at uptime 30 s
// (after thor-tlmm-dump's snapshots A and B), does everything below; nothing else in this file touches a device.
// thor-fan=1:
//   TLMM  CTL/IO of 109 and 13 read before; 13 CTL <- 0 (input, no pull, as Linux), then 109 IO <- 2 (output high) and 109 CTL <- 0x200
//         (OE, gpio, 2 mA, no pull; Linux: CTL 0x200 IO 3); CTL/IO read after. The supply (vdd_fan_5v0) is on from here.
//   SPMI  read only. Arbiter v7 version and APID count (core +0x0/+0x4), the APID map words (core +0x2000 + 4n) and their cnfg owners
//         (cnfg + 4n), which give the APID of PPID 0x1eb (pm8550 LPG channel 3) and 0x18f (pm8550 GPIO 8) as the mainline driver
//         chooses it; then through EE 0's observer channel of each APID: LPG 0x04 0x05 0x40..0x47, GPIO 0x04 0x05 0x40..0x46 0x4a.
//         No PMIC write: the channel pages are not mapped and spmiWrite refuses below mode 2.
//   Tach  every 10 s TLMM 13 IO bit 0 busy-polled every ~100 us for 100 ms; falling edges; rpm from the first..last edge, 4 per rev.
// thor-fan=2: thor-fan=1, and before the TLMM stores: GPIO 8 as pinctrl-spmi-gpio applies fan-pwm-active-state (set_mux func1, then
//   config_set), then LPG channel 3 as leds-qcom-lpg lpg_pwm_apply applies period 40000 ns and pwm-fan's duty for thor-fan-duty (default
//   51, at most 150): the plans of ThorFan.h. Before any write, every register of a plan is read, the whole plan is dry-run against the
//   kind's write list, and the computed period must equal Linux's 39375 ns; a write whose register already holds its value is skipped
//   (except the LPG sync trigger and the value rewrite after an enable write); every write is read back and logged.
// thor-fan=3: thor-fan=2 started at the curve's duty, then once a second: hottest TSENS group (ThermalProbe.cpp native_thermal_now, all
//   groups; needs thermal=1) -> trips 50..85 C step 5 with 4 C hysteresis -> cooling level -> duty {0,30,45,60,70,90,120,150}; the LPG is
//   written only when the duty changes. 150 while thermal is not ready or no new reading came for 3 s. Duty 0 disables the channel
//   (pwm-fan pwm_fan_power_off in its default mode keeps the supply on and disables the PWM).
// Stores: TLMM only through tlmmStore (thor_fan_tlmm_store_ok: (109 CTL 0x200), (109 IO 2), (13 CTL 0)); SPMI only through spmiWrite
// (thor_fan_spmi_store_ok: APID of 0x1eb offsets 0x41..0x47, APID of 0x18f offsets 0x40..0x46, APID map word read back names that
// PPID, cnfg owner EE 0) and the observer command word through spmiRead (thor_fan_obs_cmd_ok). Refusals are counted (X row).
// T57: every arbiter command of ThorFan and ThorKeys runs under one lock (thor_spmi_lock below; why: ThorFan.h "One arbiter command"). Every
// register value used here comes from spmiReadV (two equal reads in a row, bounded retries), nothing is planned unless TYPE/SUBTYPE of
// both peripherals are the known ones, and spmiWrite refuses a byte that no verified read covered since its last write. A first
// configuration that fails is retried every 5 s, 12 times, with the same reads and plans; then THOR_FAN_F_GAVEUP tells the guard.
// SPMI arbiter windows are named only in thor_fan_arb_phys, the one function tools/spmi-gate*.py allow (see there).
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ThorFan.h"
#include "ShengPowerPolicy.h"

extern "C" {
volatile uint32_t native_thor_fan[THOR_FAN_WORDS];   // TF_* ([thor fan] rows, BootLog.c)
// ThermalProbe.cpp (thermal=1): [0] stage (2 = sampled), [1] samples; the hottest sensor per group at the last sample.
extern volatile uint32_t native_thermal_info[9] __attribute__((weak_import));
extern volatile int32_t native_thermal_now[THOR_FAN_THERMAL_GROUPS] __attribute__((weak_import));
uint64_t thor_fan_arb_phys(unsigned which);
void thor_fan_probe(void);
bool thor_spmi_lock_init(void);
bool thor_spmi_lock(void);
void thor_spmi_unlock(void);
}

enum {THOR_FAN_WIN_CORE, THOR_FAN_WIN_CNFG, THOR_FAN_WIN_OBS, THOR_FAN_WIN_CHN};
// The SPMI arbiter windows (thor-live.dts :4042, reg-names core/chnls/obsrvr/intr/cnfg; intr is never used). The one function in the
// Thor kernel outside the gated S9U users whose code holds an arbiter address; the asm keeps each constant a move immediate in this
// function (no table, no folding into a caller), so the gate can name it. Nothing else here holds one.
extern "C" __attribute__((noinline)) uint64_t thor_fan_arb_phys(unsigned which) {
    uint64_t v = 0;
    if (which == THOR_FAN_WIN_CORE) {v = 0x0c400000; __asm__ volatile("" : "+r"(v)); return v;}
    if (which == THOR_FAN_WIN_CNFG) {v = 0x0c42d000; __asm__ volatile("" : "+r"(v)); return v;}
    if (which == THOR_FAN_WIN_OBS) {v = 0x0c440000; __asm__ volatile("" : "+r"(v)); return v;}
    if (which == THOR_FAN_WIN_CHN) {v = 0x0c500000; __asm__ volatile("" : "+r"(v)); return v;}
    return 0;
}

namespace {
static_assert(TF_WORDS <= THOR_FAN_WORDS, "native_thor_fan layout");
static_assert(THOR_FAN_PIN_SUPPLY == 109u && THOR_FAN_PIN_TACH == 13u, "fan pins (thor-live.dts :8293, :5557)");
static_assert(!(THOR_FAN_PIN_SUPPLY >= 32u && THOR_FAN_PIN_SUPPLY <= 39u) && !(THOR_FAN_PIN_TACH >= 32u && THOR_FAN_PIN_TACH <= 39u),
              "TLMM reserved range 32..39");
constexpr uint32_t kStartMs = 30000;   // after thor-tlmm-dump A (20 s) and B
volatile uint32_t *const f = native_thor_fan;
unsigned gMode, gDutyArg;

struct Win {IOMemoryMap *map = nullptr; uintptr_t va = 0; uint64_t phys = 0;};
bool mapWin(uint64_t phys, uint32_t len, bool rw, Win &w) {
    if (w.va) return w.phys == phys;   // a retry: the window is mapped already
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, len);
    if (!memory) return false;
    w.map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (rw ? 0 : kIOMapReadOnly));
    memory->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    w.phys = w.va ? phys : 0;
    return w.va != 0;
}
inline uint32_t rd32(const Win &w, uint32_t off) {return *reinterpret_cast<volatile uint32_t *>(w.va + off);}
uint32_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000ull);}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
inline void bump(unsigned i) {f[i] = f[i] + 1u;}
IOLock *gSpmiLock;

// ---- TLMM ----
Win gPin109, gPin13;   // writable, uncached, one page each, mapped from thor_fan_tlmm_page(pin)
// The only TLMM store in this file.
bool tlmmStore(unsigned pin, uint32_t off, uint32_t value) {
    const Win &w = pin == THOR_FAN_PIN_SUPPLY ? gPin109 : gPin13;
    if (!thor_fan_tlmm_store_ok(pin, off, value) || !w.va || w.phys != thor_fan_tlmm_page(pin)) {bump(TF_REF_TLMM); return false;}
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = value;
    THOR_FAN_DSB();
    return true;
}

// ---- SPMI ----
struct Arb {Win core, cnfg, obs[THOR_FAN_PERIPHS], chn[THOR_FAN_PERIPHS]; uint32_t apids = 0; int apid[THOR_FAN_PERIPHS] = {-1, -1};
            uint32_t obsOff[THOR_FAN_PERIPHS] = {0, 0}; int chnApid[THOR_FAN_PERIPHS] = {-1, -1};} gArb;
inline uint32_t apidMap(unsigned apid) {return rd32(gArb.core, THOR_FAN_ARB_MAP_OFF + 4u * apid);}
inline uint32_t apidOwner(unsigned apid) {return rd32(gArb.cnfg, 4u * apid);}
// The channel accesses of one command (ThorFan.h's templates hold the lock around them).
struct ChanIo {
    volatile uint32_t *ch;
    bool lock() {return thor_spmi_lock();}
    void unlock() {thor_spmi_unlock();}
    void command(uint32_t cmd) {ch[THOR_FAN_ARB_CMD / 4] = cmd; THOR_FAN_DSB();}
    void wdata(uint32_t value) {ch[THOR_FAN_ARB_WDATA0 / 4] = value;}
    uint32_t status() {return ch[THOR_FAN_ARB_STATUS / 4];}
    uint32_t rdata() {return ch[THOR_FAN_ARB_RDATA0 / 4];}
    void delay() {IODelay(1);}
};
// The verified read (ThorFan.h thor_spmi_read_verified) of one byte through EE 0's observer channel of kind's APID; the command word passes
// thor_fan_obs_cmd_ok first. The only source of register values in this file. A success marks the byte as seen for spmiWrite.
uint8_t gSeen[THOR_FAN_PERIPHS];
bool gIdent;   // TYPE/SUBTYPE of both peripherals matched in the current attempt
__attribute__((noinline)) int spmiReadV(unsigned kind, unsigned off, uint8_t *value) {
    if (kind >= THOR_FAN_PERIPHS || gArb.apid[kind] < 0 || !gArb.obs[kind].va || !gArb.core.va) {bump(TF_REF_OBS); return 9;}
    const unsigned apid = static_cast<unsigned>(gArb.apid[kind]);
    const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);
    if (!thor_fan_obs_cmd_ok(kind, apid, gArb.apids, apidMap(apid), cmd) || off > 0xffu) {bump(TF_REF_OBS); return 8;}
    ChanIo io = {reinterpret_cast<volatile uint32_t *>(gArb.obs[kind].va + gArb.obsOff[kind])};
    thor_spmi_vstat st = {0, 0, 0, 0};
    const int rc = thor_spmi_read_verified(io, [] {IOSleep(THOR_SPMI_PAUSE_MS);}, cmd, value, &st);
    f[TF_VERR] = f[TF_VERR] + st.errors; f[TF_VMIS] = f[TF_VMIS] + st.mismatches; f[TF_VEARLY] = f[TF_VEARLY] + st.early;
    if (st.bad && !f[TF_VBAD]) f[TF_VBAD] = kind << 24 | st.bad;
    if (!rc) gSeen[kind] = static_cast<uint8_t>(gSeen[kind] | thor_fan_seen_bits(off, 1));
    return rc;
}
// The only SPMI write in this file: len (1 or 2) bytes from off through kind's APID channel (mode 2/3 only); value holds them low first.
__attribute__((noinline)) int spmiWrite(unsigned kind, unsigned off, unsigned len, uint32_t value) {
    if (gMode < 2 || kind >= THOR_FAN_PERIPHS || gArb.apid[kind] < 0 || !gArb.chn[kind].va || gArb.chnApid[kind] != gArb.apid[kind] ||
        !gArb.core.va || !gArb.cnfg.va) {bump(TF_REF_SPMI); return 9;}
    const unsigned apid = static_cast<unsigned>(gArb.apid[kind]);
    if (!thor_fan_spmi_store_ok(kind, apid, gArb.apids, apidMap(apid), apidOwner(apid), off, len) || value >> (8u * len) ||
        gArb.chn[kind].phys != thor_fan_arb_phys(THOR_FAN_WIN_CHN) + THOR_FAN_ARB_CHN_STRIDE * apid) {bump(TF_REF_SPMI); return 8;}
    if (!gIdent || !thor_fan_seen_ok(gSeen[kind], off, len)) {bump(TF_REF_SPMI); return 8;}   // no verified read of these bytes
    gSeen[kind] = static_cast<uint8_t>(gSeen[kind] & ~thor_fan_seen_bits(off, len));
    ChanIo io = {reinterpret_cast<volatile uint32_t *>(gArb.chn[kind].va)};
    thor_spmi_note note = {0, 0};
    return thor_spmi_write_once(io, thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, off, len - 1u), value, &note);
}
// Arbiter discovery: read-only core and cnfg pages, the two APIDs, one observer page per APID. Returns 0 or the failed step.
int arbOpen() {
    if (!mapWin(thor_fan_arb_phys(THOR_FAN_WIN_CORE), 0x3000, false, gArb.core)) return 1;
    if (!mapWin(thor_fan_arb_phys(THOR_FAN_WIN_CNFG), 0x1000, false, gArb.cnfg)) return 2;
    const uint32_t ver = rd32(gArb.core, 0), apids = rd32(gArb.core, THOR_FAN_ARB_FEATURES) & THOR_FAN_ARB_APIDS_MASK;
    f[TF_VER] = ver; f[TF_APIDS] = apids;
    if (ver < THOR_FAN_ARB_V7_MIN || ver >= THOR_FAN_ARB_V8_MIN) return 3;
    if (!apids || apids > THOR_FAN_ARB_MAX_APIDS) return 4;
    gArb.apids = apids;
    static uint32_t map[THOR_FAN_ARB_MAX_APIDS], owner[THOR_FAN_ARB_MAX_APIDS];
    for (unsigned i = 0; i < apids; ++i) {map[i] = apidMap(i); owner[i] = map[i] ? apidOwner(i) : 0;}
    int rc = 0;
    for (unsigned k = 0; k < THOR_FAN_PERIPHS; ++k) {
        unsigned n = 0;
        const int apid = thor_fan_find_apid(map, owner, apids, thor_fan_ppid(k), &n);
        f[TF_APID + k] = static_cast<uint32_t>(apid); f[TF_NMAP + k] = n;
        if (apid < 0) {rc = rc ? rc : 5 + static_cast<int>(k); continue;}
        f[TF_MAP + k] = map[apid]; f[TF_OWNER + k] = owner[apid];
        const uint64_t obs = thor_fan_arb_phys(THOR_FAN_WIN_OBS) + THOR_FAN_ARB_OBS_STRIDE * static_cast<uint64_t>(apid);   // EE 0
        if (!mapWin(obs & ~0xfffull, 0x1000, true, gArb.obs[k])) {rc = rc ? rc : 7; continue;}
        gArb.obsOff[k] = static_cast<uint32_t>(obs & 0xfffu);
        gArb.apid[k] = apid;
    }
    return rc;
}

// ---- Snapshot and plans ----
uint8_t gReg[THOR_FAN_PERIPHS][256];   // last value read per register
// 0, or the first failing read's error.
int snapshot() {
    int bad = 0;
    for (unsigned k = 0; k < THOR_FAN_PERIPHS; ++k) {
        const unsigned nread = k == THOR_FAN_LPG ? THOR_FAN_LPG_NREAD : THOR_FAN_GPIO_NREAD;
        const unsigned at = k == THOR_FAN_LPG ? TF_SNAP_LPG : TF_SNAP_GPIO;
        for (unsigned i = 0; i < nread; ++i) {
            const unsigned off = thor_fan_read_off(k, i);
            uint8_t v = 0;
            const int rc = gArb.apid[k] >= 0 ? spmiReadV(k, off, &v) : 9;
            f[at + i] = rc ? (0x100u | static_cast<unsigned>(rc)) : v;
            if (!rc) gReg[k][off] = v; else if (!bad) bad = rc;
        }
    }
    return bad;
}
void logWrite(unsigned kind, unsigned off, int rc, unsigned old, unsigned nw, unsigned rb) {
    const uint32_t n = f[TF_WN], ms = uptimeMs();
    if (n < THOR_FAN_WLOG_FIRST) thor_fan_wlog_pack(f + TF_WLOG + 2u * n, thor_fan_ppid(kind), off, static_cast<unsigned>(rc), old, nw, rb, ms);
    thor_fan_wlog_pack(f + TF_WLOG + 2u * (THOR_FAN_WLOG_FIRST + n % THOR_FAN_WLOG_LAST), thor_fan_ppid(kind), off,
                       static_cast<unsigned>(rc), old, nw, rb, ms);
    f[TF_WN] = n + 1u;
}
// Runs a plan: fresh reads of every register it names, a dry run of the whole plan against the write list (no write at all if it
// fails), then step by step: read, skip when already at the target, write, read back, log. 0, or an error code (TF_SPMI_ERR).
int readStep(unsigned kind, const thor_fan_step &st, unsigned *cur) {
    uint8_t lo = 0, hi = 0;
    int rc = spmiReadV(kind, st.off, &lo);
    if (!rc && st.len == 2u) rc = spmiReadV(kind, st.off + 1u, &hi);
    if (rc) return rc;
    gReg[kind][st.off] = lo;
    if (st.len == 2u) gReg[kind][st.off + 1u] = hi;
    *cur = lo | (st.len == 2u ? static_cast<unsigned>(hi) << 8 : 0u);
    return 0;
}
int runPlan(unsigned kind, const thor_fan_step *s, unsigned n) {
    for (unsigned i = 0; i < n; ++i) {
        unsigned cur = 0;
        if (const int rc = readStep(kind, s[i], &cur)) return 0x10 | rc;
    }
    if (const unsigned bad = thor_fan_plan_check(kind, s, n, gReg[kind])) return static_cast<int>(0x1000u | bad);
    int control = 0;
    for (unsigned i = 0; i < n; ++i) {
        unsigned cur = 0, rb = 0;
        int rc = readStep(kind, s[i], &cur);
        if (rc) return 0x20 | rc;
        if (!thor_fan_step_writes(&s[i], cur, control)) continue;
        const unsigned target = thor_fan_step_target(&s[i], cur);
        rc = spmiWrite(kind, s[i].off, s[i].len, target);
        const int rrc = rc ? 0 : readStep(kind, s[i], &rb);
        for (unsigned b = 0; b < s[i].len; ++b)
            logWrite(kind, s[i].off + b, rc ? rc : (rrc ? 0x8 | rrc : 0), (cur >> 8 * b) & 0xffu, (target >> 8 * b) & 0xffu, (rb >> 8 * b) & 0xffu);
        if (rc) {bump(TF_WERR); return 0x30 | rc;}
        if (rrc) return 0x40 | rrc;
        if (rb != target && s[i].op != THOR_FAN_STEP_FORCE) bump(TF_RBMIS);   // the sync trigger may read back 0
        if (thor_fan_step_arms(kind, s[i].off)) control = 1;
    }
    return 0;
}
unsigned gSubtype;
thor_fan_lpg_freq gFreq;
bool gLpgReady;
// The LPG at duty (0..255) as lpg_pwm_apply does for pwm-fan's state; 0 = channel disabled (pwm_fan_power_off).
int setDuty(unsigned duty) {
    if (!gLpgReady) return 0x50;
    thor_fan_step s[THOR_FAN_MAX_STEPS];
    const unsigned value = duty ? thor_fan_lpg_calc_duty(gSubtype, &gFreq, thor_fan_duty_ns(duty)) : 0u;
    const unsigned n = thor_fan_lpg_plan(gSubtype, &gFreq, duty != 0, value, s);
    const int rc = runPlan(THOR_FAN_LPG, s, n);
    if (rc) {f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_HELD; f[TF_SPMI_ERR] = static_cast<uint32_t>(rc); gLpgReady = false; return rc;}
    f[TF_DUTY] = duty; f[TF_PWMVAL] = value;
    return 0;
}
// Mode 2/3: GPIO 8 plan, then the LPG at the first duty. Any refusal before the first write leaves the PMIC untouched (F_NOPLAN).
void pmicConfigure(unsigned duty, uint32_t writes0) {
    thor_fan_step s[THOR_FAN_MAX_STEPS];
    if (!gIdent) {f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_NOPLAN; f[TF_SPMI_ERR] = THOR_FAN_ERR_IDENT; return;}
    uint8_t g[256];
    for (unsigned i = 0; i < 256; ++i) g[i] = gReg[THOR_FAN_GPIO][i];
    const int gn = thor_fan_gpio_plan(g, s);
    if (gn < 0) {f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_NOPLAN; f[TF_SPMI_ERR] = static_cast<uint32_t>(0x60 - gn); return;}
    gSubtype = gReg[THOR_FAN_LPG][5];
    if (!thor_fan_lpg_subtype_known(gSubtype)) {f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_NOPLAN; f[TF_SPMI_ERR] = 0x70; return;}
    if (thor_fan_lpg_calc_freq(gSubtype, THOR_FAN_PERIOD_NS, &gFreq)) {f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_NOPLAN; f[TF_SPMI_ERR] = 0x71; return;}
    f[TF_FREQ] = gFreq.clk_sel | gFreq.pre_div_sel << 8 | gFreq.pre_div_exp << 16 | gFreq.res_sel << 24;
    f[TF_PERIOD] = static_cast<uint32_t>(gFreq.period);
    if (gFreq.period != THOR_FAN_LINUX_PERIOD_NS || thor_fan_lpg_period(gSubtype, &gFreq) != THOR_FAN_LINUX_PERIOD_NS) {
        f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_NOPLAN; f[TF_SPMI_ERR] = 0x72; return;
    }
    int rc = runPlan(THOR_FAN_GPIO, s, static_cast<unsigned>(gn));
    if (rc) {f[TF_FLAGS] = f[TF_FLAGS] | (f[TF_WN] != writes0 ? THOR_FAN_F_HELD : THOR_FAN_F_NOPLAN); f[TF_SPMI_ERR] = static_cast<uint32_t>(rc); return;}
    f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_GPIO;
    gLpgReady = true;
    if (!setDuty(duty)) f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_LPG;
}

// One attempt: discovery, snapshot, and in mode 2/3 the PMIC part at the curve's (or the fixed) duty. Repeatable: windows stay mapped,
// the plans start from the registers as they are now and skip what already holds its value.
void configureOnce(unsigned duty) {
    const uint32_t writes0 = f[TF_WN];
    f[TF_FLAGS] = f[TF_FLAGS] & ~(THOR_FAN_F_ARB | THOR_FAN_F_SNAP | THOR_FAN_F_GPIO | THOR_FAN_F_NOPLAN | THOR_FAN_F_HELD);
    f[TF_SPMI_ERR] = 0;
    gIdent = false;
    gLpgReady = false;
    for (unsigned k = 0; k < THOR_FAN_PERIPHS; ++k) gSeen[k] = 0;
    f[TF_TRIES] = f[TF_TRIES] + 1u;
    f[TF_TRY_MS] = uptimeMs();
    int rc = arbOpen();
    if (!rc) {
        f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_ARB;
        rc = snapshot();
        if (!rc) f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_SNAP;
        else rc = static_cast<int>(THOR_FAN_ERR_SNAP | static_cast<unsigned>(rc));
    }
    if (!rc && gMode >= 2) {
        for (unsigned k = 0; k < THOR_FAN_PERIPHS && !rc; ++k) {
            if (!mapWin(thor_fan_arb_phys(THOR_FAN_WIN_CHN) + THOR_FAN_ARB_CHN_STRIDE * static_cast<uint64_t>(gArb.apid[k]), 0x1000, true,
                        gArb.chn[k])) rc = static_cast<int>(THOR_FAN_ERR_CHN);
            else gArb.chnApid[k] = gArb.apid[k];
        }
    }
    if (rc) {
        f[TF_SPMI_ERR] = static_cast<uint32_t>(rc);
        if (gMode >= 2) f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_NOPLAN;
    } else if (gMode >= 2) {
        gIdent = thor_fan_ident_ok(gReg[THOR_FAN_LPG], gReg[THOR_FAN_GPIO]) != 0;
        pmicConfigure(duty, writes0);
    }
    if (f[TF_SPMI_ERR] && !f[TF_ERR1]) f[TF_ERR1] = f[TF_SPMI_ERR];
    if (thor_fan_gave_up(gMode, f[TF_FLAGS], f[TF_TRIES])) f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_GAVEUP;
}

// ---- Tachometer ----
void tachWindow() {
    thor_fan_edges e;
    thor_fan_edges_init(&e, static_cast<int>(rd32(gPin13, THOR_FAN_TLMM_IO) & 1u));
    const uint64_t t0 = uptimeUs();
    uint32_t polls = 0;
    for (uint64_t t = t0; t - t0 < THOR_FAN_TACH_WINDOW_US; t = uptimeUs()) {
        thor_fan_edges_sample(&e, static_cast<int>(rd32(gPin13, THOR_FAN_TLMM_IO) & 1u), t);
        ++polls;
        IODelay(THOR_FAN_TACH_POLL_US);
    }
    const uint32_t rpm = thor_fan_rpm(e.edges, e.first_us, e.last_us);
    f[TF_RPM] = rpm; f[TF_EDGES] = e.edges; f[TF_SPAN_US] = static_cast<uint32_t>(e.last_us - e.first_us); f[TF_POLLS] = polls;
    if (rpm < f[TF_RPM_MIN]) f[TF_RPM_MIN] = rpm;
    if (rpm > f[TF_RPM_MAX]) f[TF_RPM_MAX] = rpm;
    if (!rpm) bump(TF_ZERO);
    bump(TF_TN);
}

// ---- Curve (mode 3) ----
thor_fan_curve gCurve;
thor_fan_cv_state gCv;
unsigned gCvOn;   // thor-fan-curve=1
unsigned curveDuty(uint32_t now) {
    const bool ready = &native_thermal_info && &native_thermal_now && native_thermal_info[0] == 2u;
    int32_t temps[THOR_FAN_THERMAL_GROUPS];
    for (unsigned g = 0; g < THOR_FAN_THERMAL_GROUPS; ++g) temps[g] = ready ? native_thermal_now[g] : THOR_FAN_TEMP_NONE;
    const int32_t hottest = thor_fan_hottest(temps, THOR_FAN_THERMAL_GROUPS);
    unsigned duty = thor_fan_curve_step(&gCurve, now, ready, ready ? native_thermal_info[1] : 0u, hottest);
    if (gCvOn) duty = thor_fan_cv_step(&gCv, now, gCurve.failsafe, thor_perf_read_mode(), hottest);
    if (!ready) bump(TF_NOTREADY);
    f[TF_TEMP] = static_cast<uint32_t>(hottest);
    f[TF_LEVEL] = thor_fan_level(gCurve.crossed);
    f[TF_FS] = gCurve.failsafe ? 1u : 0u;
    return duty;
}
void curveTick(uint32_t now) {
    const unsigned duty = curveDuty(now);
    bump(TF_TICKS);
    if (gCurve.failsafe) bump(TF_FS_SECS); else bump(TF_LVL_SECS + thor_fan_level(gCurve.crossed));
    if (gLpgReady && duty != f[TF_DUTY]) {bump(TF_CHG); setDuty(duty);}
}
void retryTick() {
    if (!thor_fan_retry_due(gMode, f[TF_FLAGS], f[TF_TRIES], uptimeMs(), f[TF_TRY_MS])) return;
    configureOnce(gMode == 3 ? curveDuty(uptimeMs()) : gDutyArg);
}

void fanThread(void *, wait_result_t) {
    const uint32_t now = uptimeMs();
    if (now < kStartMs) IOSleep(kStartMs - now);
    f[TF_T_MS] = uptimeMs();
    if (!mapWin(thor_fan_tlmm_page(THOR_FAN_PIN_SUPPLY), 0x1000, true, gPin109) ||
        !mapWin(thor_fan_tlmm_page(THOR_FAN_PIN_TACH), 0x1000, true, gPin13)) {f[TF_STATE] = static_cast<uint32_t>(-1); return;}
    f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_TLMM;
    f[TF_T109_CTL0] = rd32(gPin109, THOR_FAN_TLMM_CTL); f[TF_T109_IO0] = rd32(gPin109, THOR_FAN_TLMM_IO);
    f[TF_T13_CTL0] = rd32(gPin13, THOR_FAN_TLMM_CTL); f[TF_T13_IO0] = rd32(gPin13, THOR_FAN_TLMM_IO);
    // SPMI: discovery and the read-only snapshot (every mode). Mode 2/3: then the PMIC part, before the supply, so the fan starts at the
    // intended duty (Linux: pinctrl default at bind, then pwm-fan enables the supply and the PWM). Retries run from the loop below.
    unsigned duty0 = 0;
    if (gMode == 3) thor_fan_curve_init(&gCurve);
    if (gMode >= 2) {duty0 = gMode == 3 ? curveDuty(uptimeMs()) : gDutyArg; f[TF_DUTY_ARG] = duty0;}
    configureOnce(duty0);
    // TLMM: tach input, then supply value high, then output enable (msm_gpio_direction_output order).
    if (tlmmStore(THOR_FAN_PIN_TACH, THOR_FAN_TLMM_CTL, THOR_FAN_TACH_CTL)) f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_TACH;
    if (tlmmStore(THOR_FAN_PIN_SUPPLY, THOR_FAN_TLMM_IO, THOR_FAN_SUPPLY_IO) && tlmmStore(THOR_FAN_PIN_SUPPLY, THOR_FAN_TLMM_CTL, THOR_FAN_SUPPLY_CTL))
        f[TF_FLAGS] = f[TF_FLAGS] | THOR_FAN_F_SUPPLY;
    IOSleep(1);
    f[TF_T109_CTL1] = rd32(gPin109, THOR_FAN_TLMM_CTL); f[TF_T109_IO1] = rd32(gPin109, THOR_FAN_TLMM_IO);
    f[TF_T13_CTL1] = rd32(gPin13, THOR_FAN_TLMM_CTL); f[TF_T13_IO1] = rd32(gPin13, THOR_FAN_TLMM_IO);
    f[TF_STATE] = 2;
    f[TF_RPM_MIN] = ~0u;
    uint32_t next = uptimeMs(), tick = 0, tachAt = 0;
    for (;;) {
        if (tick == tachAt) {tachWindow(); tachAt = tick + thor_fan_tach_gap_ms(f[TF_DUTY], f[TF_RPM]) / THOR_FAN_TICK_MS;}
        if (gMode == 3) curveTick(uptimeMs());
        retryTick();
        ++tick;
        next += THOR_FAN_TICK_MS;
        const uint32_t t = uptimeMs();
        IOSleep(static_cast<int32_t>(next - t) > 0 ? next - t : 1);
    }
}
}  // namespace

// The one lock around every arbiter command (mainline: spmi_pmic_arb_bus.lock). A mutex, held for one command or one group of 3 reads
// (about 15 us; a timeout, 1000 polls, ends the group), never across IOSleep: both users are kernel threads. Allocated on the boot thread before either thread starts
// (thor_fan_probe and thor_keys_probe, called one after the other from LegacyDisplayProbe.cpp). Without it no command is issued.
extern "C" __attribute__((noinline)) bool thor_spmi_lock_init(void) {
    if (!gSpmiLock) gSpmiLock = IOLockAlloc();
    return gSpmiLock != nullptr;
}
extern "C" __attribute__((noinline)) bool thor_spmi_lock(void) {
    if (!gSpmiLock) return false;
    const bool busy = !IOLockTryLock(gSpmiLock);
    if (busy) IOLockLock(gSpmiLock);
    bump(TF_LOCKS);
    if (busy) bump(TF_LOCK_BUSY);
    return true;
}
extern "C" __attribute__((noinline)) void thor_spmi_unlock(void) {IOLockUnlock(gSpmiLock);}

extern "C" void thor_fan_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("thor-fan", &mode, sizeof mode) || mode < 1 || mode > 3 || f[TF_STATE]) return;
    unsigned duty = THOR_FAN_DUTY_DEFAULT;
    PE_parse_boot_argn("thor-fan-duty", &duty, sizeof duty);
    gMode = mode;
    if (!PE_parse_boot_argn("thor-fan-curve", &gCvOn, sizeof gCvOn) || gCvOn != 1u) gCvOn = 0;
    gDutyArg = duty > THOR_FAN_DUTY_MAX ? THOR_FAN_DUTY_MAX : duty;
    f[TF_MODE] = mode;
    f[TF_DUTY_ARG] = gMode == 2 ? gDutyArg : 0u;
    if (!thor_spmi_lock_init()) {f[TF_STATE] = static_cast<uint32_t>(-8); return;}
    f[TF_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(fanThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else f[TF_STATE] = static_cast<uint32_t>(-9);
}
