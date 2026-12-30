// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor WCN7850 bring-up (boot argument thor-wcn=N, default 0: thor_wcn_probe returns before anything). Policy, allow-list, layout and
// rows: ThorWcn.h (host-tested by ThorWcnTests.cpp). Design: docs/thor-wifi-remote-design.md 3.0 and W1.
// thor-wcn=1 (reads only; approval the device owner 2026-12-21): one kernel thread, once, at uptime >= 60 s and after ThorFan has configured the fan:
//   DB    the command database in DRAM through a read-only mapping: the addresses of smpg5, smpg2, ldob15 and SN7. Nothing is voted.
//   SPMI  PMK8550 gpio3 and the five SMPS of ThorWcn.h: core and cnfg pages read-only, one observer page per APID. Every value is
//         ThorFan.h's thor_spmi_read_verified under ThorFan.cpp's thor_spmi_lock, after thor_wcn_read_ok. The command word in
//         ObsIo::command is this file's only device store. The chnls window (PMIC writes) is never asked for.
// Always, whatever thor-wcn is:
// thor-wcn=2 and up: the same thread then calls ThorWcnUp.cpp's thor_wcn_up_run, once, when level 1 passed and a reset by the loader's
//   core is armed (thor-wd absent or 1, or 2 with a heartbeat the core has seen); otherwise TWU_WHY says why not. This file still stores nothing but the observer command word.
//   thor_wcn_wifi_allowed  WifiProbe.cpp asks it before wifi>=2 does anything. In this build it always refuses.
//   thor_wcn_power_get     for Bluetooth (radio 1): takes the loan of ThorWcn.h while ThorWcnUp.cpp has it open. Otherwise it fails. No device access
//                          either way; thor_wcn_power_put gives the loan back, or counts, and returns 0. They replace WifiProbe.cpp's powerRails
//                          on Thor, whose failure path sent enable=0 for six rails, three of them parents of UFS and display supplies.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/errno.h>
#include "ThorWcn.h"
#include "ThorWd.h"      // thor-wd: is a reset by the loader's core armed
#include "QcomRpmh.h"

extern "C" {
volatile uint32_t *volatile native_thor_wcn;   // TW_WORDS words; the only static of this file
// ThorFan.cpp, always in the same image. Strong references: a weak one that is compared with null costs 8 bytes of __DATA.
extern volatile uint32_t native_thor_fan[THOR_FAN_WORDS];
extern volatile uint32_t native_thor_wd[THOR_WD_WORDS];   // ThorWatchdog.cpp, likewise; read only
uint64_t thor_fan_arb_phys(unsigned which);   // 0 core, 1 cnfg, 2 obsrvr, 3 chnls
bool thor_spmi_lock_init(void);
bool thor_spmi_lock(void);
void thor_spmi_unlock(void);
void thor_wcn_probe(void);
int thor_wcn_wifi_allowed(unsigned wifi);
int thor_wcn_power_get(unsigned radio);
int thor_wcn_power_put(unsigned radio);
uint32_t thor_wcn_loan(void);
uint64_t thor_wcn_arb_phys(unsigned which);
int thor_wcn_rails(uint32_t *out);
int thor_wcn_up_run(volatile uint32_t *w, unsigned level, unsigned set);   // ThorWcnUp.cpp
}
// Window bases: core, cnfg, obsrvr only. External and noinline so that the compare stays in the object (tools/thor-wcn-no-write.py).
extern "C" __attribute__((noinline)) uint64_t thor_wcn_arb_phys(unsigned which) {
    if (!thor_wcn_win_ok(which)) return 0;
    return thor_fan_arb_phys(which);
}

namespace {
uint32_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000ull);}
// The record, allocated on first use. nullptr when there is no memory: callers then only lose the log.
__attribute__((noinline)) volatile uint32_t *record() {
    volatile uint32_t *w = __atomic_load_n(&native_thor_wcn, __ATOMIC_ACQUIRE);
    if (w) return w;
    void *fresh = IOMallocZero(TW_WORDS * sizeof(uint32_t));
    if (!fresh) return nullptr;
    if (__atomic_compare_exchange_n(&native_thor_wcn, &w, static_cast<volatile uint32_t *>(fresh), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return static_cast<volatile uint32_t *>(fresh);
    IOFree(fresh, TW_WORDS * sizeof(uint32_t));
    return w;
}
void count(unsigned i) {if (volatile uint32_t *w = record()) __atomic_fetch_add(&w[i], 1u, __ATOMIC_RELAXED);}
unsigned level(unsigned *arg) {
    unsigned value = 0;
    const bool present = PE_parse_boot_argn("thor-wcn", &value, sizeof value);
    *arg = present ? value : 0u;
    return thor_wcn_level(present, value);
}

struct Win {
    IOMemoryMap *map = nullptr;
    uintptr_t va = 0;
    ~Win() {if (map) map->release();}
};
bool mapped(IOMemoryMap *map, Win &w) {
    w.map = map;
    w.va = map ? static_cast<uintptr_t>(map->getVirtualAddress()) : 0;
    return w.va != 0;
}
__attribute__((noinline)) bool mapRead(uint64_t phys, uint32_t len, Win &w) {
    IODeviceMemory *memory = phys ? IODeviceMemory::withRange(phys, len) : nullptr;
    if (!memory) return false;
    IOMemoryMap *map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
    memory->release();
    return mapped(map, w);
}
// The only writable mapping: the page with EE 0's observer channel of apid.
__attribute__((noinline)) bool mapObserver(unsigned apid, Win &w) {
    const uint64_t base = thor_wcn_arb_phys(2);
    if (!base || apid >= THOR_FAN_ARB_MAX_APIDS) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange((base + THOR_FAN_ARB_OBS_STRIDE * static_cast<uint64_t>(apid)) & ~0xfffull, 0x1000);
    if (!memory) return false;
    IOMemoryMap *map = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    return mapped(map, w);
}
inline uint32_t rd32(const Win &w, uint32_t off) {return *reinterpret_cast<const volatile uint32_t *>(w.va + off);}

struct ObsIo {
    volatile uint32_t *ch;
    uint32_t agree, raw;                     // thor_wcn_agree; the last byte as read
    bool lock() {return thor_spmi_lock();}
    void unlock() {thor_spmi_unlock();}
    void command(uint32_t cmd) {
        ch[THOR_FAN_ARB_CMD / 4] = cmd;
        THOR_FAN_DSB();
    }
    uint32_t status() {return ch[THOR_FAN_ARB_STATUS / 4];}
    uint32_t rdata() {raw = ch[THOR_FAN_ARB_RDATA0 / 4] & 0xffu; return raw & agree;}
    void delay() {IODelay(1);}
};
// One verified byte of kind's peripheral. 0 ok, 1..3 as THOR_SPMI_RC_*, 8 refused, 9 no lock. st is the caller's; the command word is the
// only store here that is neither on the stack nor through an argument.
__attribute__((noinline)) int obsRead(const Win &core, const Win &obs, unsigned apid, unsigned apids, unsigned kind, unsigned off, uint8_t *value,
                                      thor_spmi_vstat *st) {
    const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);
    if (off > 0xffu || apid >= THOR_FAN_ARB_MAX_APIDS || !thor_wcn_read_ok(kind, apid, apids, rd32(core, THOR_FAN_ARB_MAP_OFF + 4u * apid), cmd))
        return THOR_SPMI_RC_REFUSED;
    ObsIo io = {reinterpret_cast<volatile uint32_t *>(obs.va + ((THOR_FAN_ARB_OBS_STRIDE * apid) & 0xfffu)), thor_wcn_agree(kind, off), 0};
    const int rc = thor_spmi_read_verified(io, [] {IOSleep(THOR_SPMI_PAUSE_MS);}, cmd, value, st);
    if (!rc) *value = static_cast<uint8_t>(io.raw);   // the whole byte of the read that agreed
    return rc;
}

// The APID maps are copied to the heap for the lookup (8 KiB: neither __bss nor the kernel stack).
struct Maps {
    static constexpr size_t kBytes = 2 * THOR_FAN_ARB_MAX_APIDS * sizeof(uint32_t);
    uint32_t *map = static_cast<uint32_t *>(IOMallocData(kBytes));
    ~Maps() {if (map) IOFreeData(map, kBytes);}
};
// Every register of the kinds from first on into regs (THOR_WCN_NREG per kind).
__attribute__((noinline)) uint32_t survey(volatile uint32_t *w, volatile uint32_t *regs, unsigned first) {
    Win core, cnfg;
    if (!mapRead(thor_wcn_arb_phys(0), 0x3000, core)) return 1;
    if (!mapRead(thor_wcn_arb_phys(1), 0x1000, cnfg)) return 2;
    const uint32_t ver = rd32(core, 0), apids = rd32(core, THOR_FAN_ARB_FEATURES) & THOR_FAN_ARB_APIDS_MASK;
    w[TW_VER] = ver; w[TW_APIDS] = apids;
    if (ver < THOR_FAN_ARB_V7_MIN || ver >= THOR_FAN_ARB_V8_MIN) return 3;
    if (!apids || apids > THOR_FAN_ARB_MAX_APIDS) return 4;
    Maps m;
    if (!m.map) return 5;
    uint32_t *const owner = m.map + THOR_FAN_ARB_MAX_APIDS;
    for (unsigned i = 0; i < apids; ++i) {m.map[i] = rd32(core, THOR_FAN_ARB_MAP_OFF + 4u * i); owner[i] = m.map[i] ? rd32(cnfg, 4u * i) : 0u;}
    uint32_t err = 0;
    for (unsigned kind = first; kind < THOR_WCN_PERIPHS; ++kind) {
        unsigned n = 0;
        const int found = thor_fan_find_apid(m.map, owner, apids, thor_wcn_ppid(kind), &n);
        w[TW_APID + kind] = static_cast<uint32_t>(found); w[TW_NMAP + kind] = n;
        if (found < 0) {if (!err) err = kind << 8 | 0x30u; continue;}
        const unsigned apid = static_cast<unsigned>(found);
        w[TW_OWNER + kind] = owner[apid] & 7u;
        Win obs;
        if (!mapObserver(apid, obs)) {if (!err) err = kind << 8 | 0x31u; continue;}
        thor_spmi_vstat st = {0, 0, 0, 0};
        unsigned refused = 0;
        const int rc = thor_wcn_periph(kind, [&](unsigned k, unsigned off, uint8_t *v) {
            const int e = obsRead(core, obs, apid, apids, k, off, v, &st);
            if (e == THOR_SPMI_RC_REFUSED) ++refused;
            return e;
        }, regs + THOR_WCN_NREG * kind);
        w[TW_REFUSED] = w[TW_REFUSED] + refused;
        w[TW_VERR] = w[TW_VERR] + st.errors; w[TW_VMIS] = w[TW_VMIS] + st.mismatches; w[TW_VEARLY] = w[TW_VEARLY] + st.early;
        if (st.bad && !w[TW_VBAD]) w[TW_VBAD] = kind << 24 | st.bad;
        if (rc && !err) err = kind << 8 | static_cast<uint32_t>(rc);
    }
    return err;
}

// Memory reads only: a copy of the database, then lookups in the copy.
uint32_t commandDb(volatile uint32_t *w) {
    struct Copy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(THOR_WCN_DB_BYTES)); ~Copy() {if (bytes) IOFreeData(bytes, THOR_WCN_DB_BYTES);}} copy;
    if (!copy.bytes) return 1;
    {
        Win db;
        if (!mapRead(THOR_WCN_DB_PHYS, THOR_WCN_DB_BYTES, db)) return 2;
        for (uint32_t i = 0; i < THOR_WCN_DB_BYTES; i += 4) {const uint32_t v = rd32(db, i); memcpy(copy.bytes + i, &v, 4);}
    }
    uint32_t magic = 0, rc = 0;
    memcpy(&magic, copy.bytes + 4, 4);
    w[TW_DB_MAGIC] = magic;
    if (magic != QCOM_CMD_DB_MAGIC) return 3;
    QcomRpmhResource r;
    if (qcom_cmd_db_find(copy.bytes, THOR_WCN_DB_BYTES, "smpg5", &r)) rc |= 0x100u; else w[TW_DB_ADDR] = r.address;
    if (qcom_cmd_db_find(copy.bytes, THOR_WCN_DB_BYTES, "smpg2", &r)) rc |= 0x200u; else w[TW_DB_ADDR + 1] = r.address;
    if (qcom_cmd_db_find(copy.bytes, THOR_WCN_DB_BYTES, "ldob15", &r)) rc |= 0x400u; else w[TW_DB_ADDR + 2] = r.address;
    if (qcom_cmd_db_find(copy.bytes, THOR_WCN_DB_BYTES, "SN7", &r)) return rc | 0x800u;
    w[TW_DB_ADDR + 3] = r.address;
    w[TW_DB_LV] = r.level_count;
    for (unsigned i = 0; i < 3 && i < r.level_count; ++i) w[TW_DB_LV + 1 + i] = r.levels[i];
    return rc;
}

// Is a reset by the loader's core armed? With thor-wd=2 it may wait for the first heartbeat, at most THOR_WCN_BEAT_S.
__attribute__((noinline)) bool resetArmed(const thor_wd_boot &b) {
    const volatile uint32_t *const d = native_thor_wd;
    for (unsigned s = 0;; ++s) {
        const int r = thor_wcn_timed(b.req, b.why, b.loader, d[TW_ST], d[TW_BAD], d[TW_SEEN]);
        if (r >= 0 || s >= THOR_WCN_BEAT_S) return r > 0;
        IOSleep(1000);
    }
}

// Levels 2 and up, after level 1.
void levels(volatile uint32_t *w, const uint32_t *v) {
    thor_wd_boot wd = {};
    thor_wd_read(PE_boot_args(), &wd);
    const bool timed = resetArmed(wd);
    unsigned set = 0;
    if (!PE_parse_boot_argn("thor-wcn-mv", &set, sizeof set)) set = 0;
    unsigned wifi = 0;
    if (!PE_parse_boot_argn("wifi", &wifi, sizeof wifi)) wifi = 0;
    unsigned why = thor_wcn_up_why(w[TW_ARG], wifi, thor_wcn_l1_ok(v, w[TW_ERR], w[TW_DB_RC], w[TW_REFUSED]), timed, set);
    if (why == THOR_WCN_WHY_WD && wd.loader == THOR_WD_HB) why = THOR_WCN_WHY_BEAT;
    w[TWU_RUN] = w[TW_ARG]; w[TWU_SET] = set; w[TWU_WHY] = why;
    unsigned msi = 0;                        // the endpoint's MSIs as an interrupt, level 6 (ThorWcnUp.cpp); only the value 1 asks for it
    w[TWM_ARG] = PE_parse_boot_argn("wmsi", &msi, sizeof msi) && msi == 1u ? 1u : 0u;
    unsigned clk = 0;                        // the 32 kHz sleep clock, level 6 (ThorWcnClk.cpp), not approved; only the value 1 asks for it
    w[TWC_ARG] = PE_parse_boot_argn("w32k", &clk, sizeof clk) && clk == 1u ? 1u : 0u;
    if (why) {w[TWU_STATE] = static_cast<uint32_t>(-1); return;}
    thor_wcn_up_run(w, w[TWU_RUN], set);
}

void wcnThread(void *arg, wait_result_t) {
    volatile uint32_t *const w = static_cast<volatile uint32_t *>(arg);
    thread_set_thread_name(current_thread(), "thor-wcn");
    const volatile uint32_t *const f = native_thor_fan;
    for (;;) {
        const int r = thor_wcn_ready(uptimeMs(), f[TF_STATE], f[TF_MODE], f[TF_FLAGS]);
        if (r > 0) break;
        if (r < 0) {w[TW_T_MS] = uptimeMs(); w[TW_STATE] = static_cast<uint32_t>(-3); return;}
        IOSleep(1000);
    }
    w[TW_T_MS] = uptimeMs();
    w[TW_FAN] = f[TF_FLAGS];
    w[TW_DB_RC] = commandDb(w);
    w[TW_ERR] = survey(w, w + TW_REG, 0);
    uint32_t v[THOR_WCN_PERIPHS];
    for (unsigned kind = 0; kind < THOR_WCN_PERIPHS; ++kind) {v[kind] = thor_wcn_verdict(kind, w + TW_REG + THOR_WCN_NREG * kind); w[TW_V + kind] = v[kind];}
    w[TW_GO] = thor_wcn_go(v) ? 1u : 0u;
    __atomic_store_n(&w[TW_STATE], 2u, __ATOMIC_RELEASE);
    if (w[TW_ARG] >= 2u) levels(w, v);
}
}  // namespace

// The five SMPS again, for levels 2 and up: the same reads as level 1. out: thor_wcn_rail_word of S4E S4G S6G S2G S5G. 0 when all are readable.
extern "C" __attribute__((noinline)) int thor_wcn_rails(uint32_t *out) {
    for (unsigned k = 0; k + 1u < THOR_WCN_PERIPHS; ++k) out[k] = THOR_WCN_RAIL_BAD;
    volatile uint32_t *const w = record();
    if (!w) return 1;
    uint32_t regs[THOR_WCN_PERIPHS * THOR_WCN_NREG];
    for (uint32_t &r : regs) r = THOR_WCN_REG_NONE;
    const uint32_t err = survey(w, regs, THOR_WCN_S4E);
    for (unsigned k = THOR_WCN_S4E; k < THOR_WCN_PERIPHS; ++k) out[k - 1u] = thor_wcn_rail_word(k, regs + THOR_WCN_NREG * k);
    return err ? 2 : 0;
}

extern "C" int thor_wcn_wifi_allowed(unsigned wifi) {
    unsigned arg = 0;
    if (thor_wcn_wifi_ok(wifi, level(&arg))) return 1;
    if (volatile uint32_t *w = record()) w[TW_WIFI] = wifi;
    return 0;
}
extern "C" __attribute__((noinline)) int thor_wcn_power_get(unsigned radio) {
    volatile uint32_t *const w = radio == 1u ? record() : nullptr;
    if (w && thor_wcn_loan_take(w + TWB_LOAN)) return 0;
    count(TW_GETS); return ENOTSUP;
}
extern "C" __attribute__((noinline)) int thor_wcn_power_put(unsigned radio) {
    volatile uint32_t *const w = radio == 1u ? record() : nullptr;
    if (w && thor_wcn_loan_return(w + TWB_LOAN)) return 0;
    count(TW_PUTS); return 0;
}
extern "C" uint32_t thor_wcn_loan(void) {
    const volatile uint32_t *const w = __atomic_load_n(&native_thor_wcn, __ATOMIC_ACQUIRE);
    return w ? __atomic_load_n(&w[TWB_LOAN], __ATOMIC_ACQUIRE) : static_cast<uint32_t>(THOR_WCN_LOAN_CLOSED);
}

extern "C" void thor_wcn_probe(void) {
    unsigned arg = 0;
    const unsigned lvl = level(&arg);
    if (lvl < 1) return;
    volatile uint32_t *const w = record();
    if (!w || w[TW_STATE]) return;
    w[TW_ARG] = arg; w[TW_LEVEL] = lvl;
    for (unsigned i = 0; i < THOR_WCN_PERIPHS * THOR_WCN_NREG; ++i) w[TW_REG + i] = THOR_WCN_REG_NONE;
    if (!thor_spmi_lock_init()) {w[TW_STATE] = static_cast<uint32_t>(-21); return;}
    w[TW_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(wcnThread, const_cast<uint32_t *>(w), &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else w[TW_STATE] = static_cast<uint32_t>(-20);
}
