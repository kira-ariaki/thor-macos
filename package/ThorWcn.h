// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor WCN7850 bring-up (boot argument thor-wcn=N, default 0; ThorWcn.cpp level 1, ThorWcnUp.cpp levels 2 and up): the pure part. The level policy (which wifi=
// needs which thor-wcn), the read-only SPMI allow-list, the start condition, the DT ranges, the record layout and its rows. No kernel
// headers, no device access. Host-tested by ThorWcnTests.cpp. C and C++ (BootLog.c includes it for the layout and the rows).
// Design: docs/thor-wifi-remote-design.md sections 3.0 and W1. Approval: the device owner 2026-12-21, W1 SPMI reads only (PMK8550 gpio3 and the
// five SMPS outputs below). ThorWcn.cpp contains no vote, no PMIC write and no GCC/TCSR/TLMM/PCIe/SMMU store; what levels 2 and up store
// is listed in ThorWcnUp.h.
// Sources:
//   DT   = hw/thor/thor-live.dts: :4522-4540 (pmic@0 gpio@b800 qcom,pmk8550-gpio, sleep-clk-state gpio3 func1), :8351-8359 (wcn7850-pmu
//          supplies: S5G, L15B, S2G, S4E, S4G, S6G), :6117-6132 (pmic id "e": smps4), :6215-6272 (id "g": smps2, 4, 5, 6). SPMI SIDs of the
//          two pm8550vs: pmic@4 temp-alarm (phandle 0x130) is the sensor of pm8550vs-e-thermal, pmic@6's (0x131) of pm8550vs-g-thermal.
//   PCG  = drivers/pinctrl/qcom/pinctrl-spmi-gpio.c (mainline): GPIO n at base + (n - 1) * 0x100, TYPE 0x10, LV/MV subtypes 0x10..0x13,
//          MODE_CTL 0x40, DIG_VIN_CTL 0x41, DIG_PULL_CTL 0x42, LV_MV_DIG_OUT_SOURCE_CTL 0x44, EN_CTL 0x46.
//   REG  = drivers/regulator/qcom_spmi-regulator.c (mainline): TYPE 0x04, SUBTYPE 0x05, FTS type 0x1c :112, FTSMPS426 voltage in mV at 0x40
//          (low) and 0x41 (high) :204-205 :942-944, ENABLE 0x46 bit 7.
//   S9U  = [wifi-reg] rows of the same PMIC model: SMPS n of a pm8550vs at page 0x9b + 3 * (n - 1), TYPE 1c SUBTYPE 11. Neither the DT nor
//          mainline gives this page rule (Linux drives these rails through RPMh), so on Thor the TYPE/SUBTYPE read decides.
#ifndef THOR_WCN_H
#define THOR_WCN_H
#include <stdint.h>
#include "ThorWd.h"    // thor-wd: which reset the loader's core has armed
#include "ThorFan.h"   // arbiter v7 constants, thor_fan_arb_cmd, thor_fan_map_ppid, thor_fan_find_apid, TF_* and THOR_FAN_F_*

// ---- Levels ----
// 1 reads (W1), 2 rail votes, 3 clocks, 4 pins and link, 5 SMMU stream, 6 firmware. An argument above THOR_WCN_BUILT runs level 1
// only and is refused with THOR_WCN_WHY_LEVEL, so it neither runs a lower level's stores nor admits wifi>=2.
#define THOR_WCN_BUILT 6u
#define THOR_WCN_LINK 4u                     // from here on wifi= must match as well (thor_wcn_wifi_for)
// What wifi= needs. WifiProbe.cpp's own bring-up and endpointProbe store without a guard and map all of TLMM writable: the Thor build does not
// contain them (T69). ThorWcnUp.cpp does those steps; WifiProbe.cpp only records -9 when thor-wcn is too low.
#define THOR_WCN_NEED_STREAM 5u              // wifi=2
#define THOR_WCN_NEED_FIRMWARE 6u            // wifi>=3: SMMU stream and firmware
static inline unsigned thor_wcn_level(int present, unsigned value) {return !present ? 0u : value > THOR_WCN_BUILT ? 1u : value;}
static inline unsigned thor_wcn_wifi_need(unsigned wifi) {return wifi < 2u ? 0u : wifi == 2u ? THOR_WCN_NEED_STREAM : THOR_WCN_NEED_FIRMWARE;}
// The wifi= that confirms a level: 2 for link and stream, 5 for the driver; 0: any.
static inline unsigned thor_wcn_wifi_for(unsigned level) {return level < THOR_WCN_LINK ? 0u : level < THOR_WCN_NEED_FIRMWARE ? 2u : 5u;}
static inline int thor_wcn_wifi_ok(unsigned wifi, unsigned level) {return level >= thor_wcn_wifi_need(wifi);}

// ---- The read-only allow-list: these six PPIDs, these offsets, nothing else ----
enum {THOR_WCN_GPIO3, THOR_WCN_S4E, THOR_WCN_S4G, THOR_WCN_S6G, THOR_WCN_S2G, THOR_WCN_S5G, THOR_WCN_PERIPHS};
#define THOR_WCN_PPID_GPIO3 0x0bau           // PMK8550 (SID 0) GPIO 3: 0xb800 + 2 * 0x100, the WCN7850 sleep clock
#define THOR_WCN_PPID_S4E 0x4a4u             // pm8550vs "e" (SID 4) SMPS 4, vdddig; parent of L1D (UFS PHY) and L1E (DSI, USB, PCIe PHYs)
#define THOR_WCN_PPID_S4G 0x6a4u             // pm8550vs "g" (SID 6) SMPS 4, vddrfa1p2; parent of L3E, L1G, L3G (UFS) and L11B (panels)
#define THOR_WCN_PPID_S6G 0x6aau             // SMPS 6, vddrfa1p8; parent of L12B (touch, panel) and L15B
#define THOR_WCN_PPID_S2G 0x69eu             // SMPS 2, vddaon
#define THOR_WCN_PPID_S5G 0x6a7u             // SMPS 5, vdd
static inline unsigned thor_wcn_ppid(unsigned kind) {
    switch (kind) {
    case THOR_WCN_GPIO3: return THOR_WCN_PPID_GPIO3;
    case THOR_WCN_S4E: return THOR_WCN_PPID_S4E;
    case THOR_WCN_S4G: return THOR_WCN_PPID_S4G;
    case THOR_WCN_S6G: return THOR_WCN_PPID_S6G;
    case THOR_WCN_S2G: return THOR_WCN_PPID_S2G;
    case THOR_WCN_S5G: return THOR_WCN_PPID_S5G;
    default: return 0xfffu;
    }
}
// The rail's digit and letter for the P row.
static inline unsigned thor_wcn_rail_n(unsigned kind) {return kind == THOR_WCN_S6G ? 6u : kind == THOR_WCN_S2G ? 2u : kind == THOR_WCN_S5G ? 5u : 4u;}
static inline char thor_wcn_rail_id(unsigned kind) {return kind == THOR_WCN_S4E ? 'E' : 'G';}
// Registers in reading order; the first two are TYPE and SUBTYPE. 0x100 past the end.
#define THOR_WCN_GPIO_NREAD 7u
#define THOR_WCN_SMPS_NREAD 6u
#define THOR_WCN_NREG 7u
static inline unsigned thor_wcn_nread(unsigned kind) {return kind == THOR_WCN_GPIO3 ? THOR_WCN_GPIO_NREAD : kind < THOR_WCN_PERIPHS ? THOR_WCN_SMPS_NREAD : 0u;}
static inline unsigned thor_wcn_reg(unsigned kind, unsigned i) {
    static const uint16_t regs[2][THOR_WCN_NREG] = {{0x04, 0x05, 0x40, 0x41, 0x42, 0x44, 0x46},     // gpio3
                                                    {0x04, 0x05, 0x08, 0x40, 0x41, 0x46, 0x100}};   // TYPE SUBTYPE STATUS1 mV-low mV-high ENABLE
    return kind >= THOR_WCN_PERIPHS || i >= THOR_WCN_NREG ? 0x100u : regs[kind != THOR_WCN_GPIO3][i];
}
static inline int thor_wcn_off_ok(unsigned kind, unsigned off) {
    if (kind == THOR_WCN_GPIO3) return off == 0x04u || off == 0x05u || off == 0x40u || off == 0x41u || off == 0x42u || off == 0x44u || off == 0x46u;
    if (kind < THOR_WCN_PERIPHS) return off == 0x04u || off == 0x05u || off == 0x08u || off == 0x40u || off == 0x41u || off == 0x46u;
    return 0;
}
// The one arbiter store of ThorWcn.cpp: the command word of EE 0's observer channel of apid. Admitted only for a single-byte extended
// read (no other field set) of a listed offset, when the APID map word read back names kind's PPID. The owner is not required to be
// EE 0 (the SMPS may belong to the AOP): it is logged. The observer channel cannot write.
static inline int thor_wcn_read_ok(unsigned kind, unsigned apid, unsigned apids, uint32_t map, uint32_t cmd) {
    if (kind >= THOR_WCN_PERIPHS || apids > THOR_FAN_ARB_MAX_APIDS || apid >= apids) return 0;
    if (thor_fan_map_ppid(map) != thor_wcn_ppid(kind)) return 0;
    if ((cmd >> 27) != THOR_FAN_ARB_OP_READL || (cmd & 0x07fff00fu) != 0) return 0;
    return thor_wcn_off_ok(kind, (cmd >> 4) & 0xffu);
}
// Arbiter windows ThorWcn.cpp may ask thor_fan_arb_phys for: core (0), cnfg (1), obsrvr (2). Never chnls (3).
static inline int thor_wcn_win_ok(unsigned which) {return which <= 2u;}
// TYPE/SUBTYPE that make the other registers of kind mean what the sources above say.
static inline int thor_wcn_ident_ok(unsigned kind, unsigned type, unsigned subtype) {
    if (kind == THOR_WCN_GPIO3) return type == 0x10u && subtype >= 0x10u && subtype <= 0x13u;
    return kind < THOR_WCN_PERIPHS && type == 0x1cu && subtype == 0x11u;
}

// ---- When ----
#define THOR_WCN_AT_MS 60000u
#define THOR_WCN_GIVEUP_MS 180000u
// 1 read now, 0 wait, -1 give up (no read at all). The fan must be configured: thor-fan=2/3, its loop running, the LPG plan executed.
static inline int thor_wcn_ready(uint32_t now_ms, uint32_t fan_state, uint32_t fan_mode, uint32_t fan_flags) {
    if (now_ms < THOR_WCN_AT_MS) return 0;
    if (fan_state == 2u && fan_mode >= 2u && (fan_flags & THOR_FAN_F_LPG)) return 1;
    return now_ms >= THOR_WCN_GIVEUP_MS ? -1 : 0;
}

// ---- Verdicts ----
#define THOR_WCN_REG_NONE 0x200u             // register word: a byte, 0x100 | rc (read failed), 0x200 not read
static inline uint32_t thor_wcn_mv(uint32_t lo, uint32_t hi) {return (lo | hi) > 0xffu ? 0u : lo | hi << 8;}
// DT regulator-min/max-microvolt, in mV.
static inline uint32_t thor_wcn_min_mv(unsigned kind) {
    return kind == THOR_WCN_S4E ? 904u : kind == THOR_WCN_S4G ? 1200u : kind == THOR_WCN_S6G ? 1800u : kind == THOR_WCN_S2G ? 800u : 500u;
}
static inline uint32_t thor_wcn_max_mv(unsigned kind) {
    return kind == THOR_WCN_S4E ? 984u : kind == THOR_WCN_S4G ? 1352u : kind == THOR_WCN_S6G ? 2000u : kind == THOR_WCN_S2G ? 1000u : 1004u;
}
#define THOR_WCN_V_READ 1u                   // every register read and TYPE/SUBTYPE as expected
#define THOR_WCN_V_ON 2u                     // gpio3: enabled output of func1 (the sleep clock runs); SMPS: ENABLE bit 7 and STATUS1 bit 7
#define THOR_WCN_V_RANGE 4u                  // SMPS: setpoint inside the DT range
static inline uint32_t thor_wcn_verdict(unsigned kind, const volatile uint32_t *r) {
    if (kind >= THOR_WCN_PERIPHS) return 0u;
    for (unsigned i = 0; i < thor_wcn_nread(kind); ++i) if (r[i] > 0xffu) return 0u;
    if (!thor_wcn_ident_ok(kind, r[0], r[1])) return 0u;
    if (kind == THOR_WCN_GPIO3) return THOR_WCN_V_READ | ((r[6] & 0x80u) && (r[2] & 3u) == 1u && (r[5] & 0xfu) == 2u ? THOR_WCN_V_ON : 0u);
    const uint32_t mv = thor_wcn_mv(r[3], r[4]);
    return THOR_WCN_V_READ | ((r[5] & 0x80u) && (r[2] & 0x80u) ? THOR_WCN_V_ON : 0u) |
           (mv >= thor_wcn_min_mv(kind) && mv <= thor_wcn_max_mv(kind) ? THOR_WCN_V_RANGE : 0u);
}
// Go for W2: all five SMPS read, and the three shared parents on and in range.
static inline int thor_wcn_go(const uint32_t *v) {
    for (unsigned k = THOR_WCN_S4E; k < THOR_WCN_PERIPHS; ++k) if (!(v[k] & THOR_WCN_V_READ)) return 0;
    for (unsigned k = THOR_WCN_S4E; k <= THOR_WCN_S6G; ++k) if (v[k] != (THOR_WCN_V_READ | THOR_WCN_V_ON | THOR_WCN_V_RANGE)) return 0;
    return 1;
}
// Level 1 passed: every read good (gpio3 readable, on or off), go, all four command database names found, nothing refused.
static inline int thor_wcn_l1_ok(const uint32_t *v, uint32_t err, uint32_t db_rc, uint32_t refused) {
    return !err && !db_rc && !refused && (v[THOR_WCN_GPIO3] & THOR_WCN_V_READ) && thor_wcn_go(v);
}
// One SMPS reading in a word: STATUS1 << 24 | ENABLE << 16 | mV; ~0 when a byte is missing or TYPE/SUBTYPE is foreign.
#define THOR_WCN_RAIL_BAD 0xffffffffu
#define THOR_WCN_RAIL_ON 0x80800000u         // regulating and enabled
static inline uint32_t thor_wcn_rail_word(unsigned kind, const volatile uint32_t *r) {
    return kind == THOR_WCN_GPIO3 || !(thor_wcn_verdict(kind, r) & THOR_WCN_V_READ) ? THOR_WCN_RAIL_BAD : r[2] << 24 | r[5] << 16 | thor_wcn_mv(r[3], r[4]);
}
// Same supply state: on bits and voltage (the other STATUS1 bits move by themselves).
// A supply that reads on and inside its DT limits (thor-live.dts). The rule for the shared three while WLAN_EN is high (T69; W4 read S4G 1330, S6G 1880).
static inline int thor_wcn_rail_in(unsigned kind, uint32_t word) {
    return word != THOR_WCN_RAIL_BAD && (word & THOR_WCN_RAIL_ON) == THOR_WCN_RAIL_ON && (word & 0xffffu) >= thor_wcn_min_mv(kind) && (word & 0xffffu) <= thor_wcn_max_mv(kind);
}
static inline int thor_wcn_rail_same(uint32_t a, uint32_t b) {
    return a != THOR_WCN_RAIL_BAD && b != THOR_WCN_RAIL_BAD && !((a ^ b) & (THOR_WCN_RAIL_ON | 0xffffu));
}

// ---- Levels 2 and up: may they start? ----
// A reset by the loader's watchdog core must be armed (T73): thor-wd absent or exactly thor-wd=1 (the core resets after 75 beats), or thor-wd=2
// with the loader's report and a heartbeat the core has seen (ThorWatchdog.cpp's words: running, page accepted, seen not 0). 1 yes, 0 no,
// -1 not yet: the thread has not looked at the page, or the core has not come round to the first heartbeat.
static inline int thor_wcn_timed(unsigned req, unsigned why, unsigned loader, uint32_t st, uint32_t bad, uint32_t seen) {
    if (req == THOR_WD_ON && loader == THOR_WD_ON) return why == THOR_WD_WHY_ABSENT || why == THOR_WD_WHY_OK;
    if (req != THOR_WD_HB || why != THOR_WD_WHY_OK || loader != THOR_WD_HB || bad) return 0;
    return st == 1u ? -1 : st != 2u ? 0 : seen ? 1 : -1;
}
// The first heartbeat is seen and read back within one core beat (8 s) and one kernel period (5 s). It is sent long before THOR_WCN_AT_MS.
#define THOR_WCN_BEAT_S 20u
// WD: thor-wd or the loader's report. BEAT: the report is good, but the heartbeat is not running or was not seen within THOR_WCN_BEAT_S.
enum {THOR_WCN_WHY_OK, THOR_WCN_WHY_L1, THOR_WCN_WHY_WD, THOR_WCN_WHY_SET, THOR_WCN_WHY_LEVEL, THOR_WCN_WHY_WIFI, THOR_WCN_WHY_BEAT};
// S5G / S2G in mV by thor-wcn-mv (default 0). 0: what Linux requests on this board (regulator_summary, 2026-12-21; ThorWcnUp.h says why
// 500 is a request and not a measurement). 1: the set point both supplies hold at handoff (852, W1 2026-12-21). 2: gts9u's. All inside the
// DT range.
#define THOR_WCN_SETS 3u
static inline uint32_t thor_wcn_set_mv(unsigned set, unsigned kind) {
    if (kind == THOR_WCN_S5G) return set == 0u ? 500u : set == 1u ? 852u : set == 2u ? 1000u : 0u;
    if (kind == THOR_WCN_S2G) return set == 0u ? 800u : set == 1u ? 852u : set == 2u ? 980u : 0u;
    return 0u;
}
static inline unsigned thor_wcn_up_why(unsigned arg, unsigned wifi, int l1_ok, int wd_ok, unsigned set) {
    return arg > THOR_WCN_BUILT ? THOR_WCN_WHY_LEVEL : arg >= THOR_WCN_LINK && wifi != thor_wcn_wifi_for(arg) ? THOR_WCN_WHY_WIFI : !wd_ok ? THOR_WCN_WHY_WD : !l1_ok ? THOR_WCN_WHY_L1 : set >= THOR_WCN_SETS ? THOR_WCN_WHY_SET : THOR_WCN_WHY_OK;
}
// The bits two reads of a register must agree in. STATUS1 of a loaded SMPS keeps moving in its low bits (S4E and S4G read 8f and 87 in turn,
// W2 2026-12-21, V mis=6); only bit 7, regulating, is used. Everything else is compared whole.
static inline uint32_t thor_wcn_agree(unsigned kind, unsigned off) {return kind != THOR_WCN_GPIO3 && kind < THOR_WCN_PERIPHS && off == 0x08u ? 0x80u : 0xffu;}
#ifdef __cplusplus
// One peripheral: TYPE and SUBTYPE first, the rest only when both match. read(kind, off, &byte) returns 0 or an error. regs gets
// THOR_WCN_NREG words. 0, or the first read error, or THOR_WCN_RC_IDENT.
#define THOR_WCN_RC_IDENT 0x20
template <class Read> __attribute__((always_inline)) inline int thor_wcn_periph(unsigned kind, Read &&read, volatile uint32_t *regs) {
    for (unsigned i = 0; i < THOR_WCN_NREG; ++i) regs[i] = THOR_WCN_REG_NONE;
    int first = 0;
    for (unsigned i = 0; i < thor_wcn_nread(kind); ++i) {
        if (i == 2u && !thor_wcn_ident_ok(kind, regs[0], regs[1])) return first ? first : THOR_WCN_RC_IDENT;
        uint8_t v = 0;
        const int rc = read(kind, thor_wcn_reg(kind, i), &v);
        regs[i] = rc ? 0x100u | static_cast<unsigned>(rc) : v;
        if (rc && !first) first = rc;
    }
    return first;
}
#endif

// ---- Command database (DRAM, DT :887-889 aop-cmd-db-region@81c60000, 0x20000 bytes): addresses of what level 2 will vote for ----
#define THOR_WCN_DB_PHYS 0x81c60000ULL
#define THOR_WCN_DB_BYTES 0x20000u
#define THOR_WCN_DB_NAMES 4u                 // smpg5, smpg2, ldob15, SN7

// ---- Record: IOMallocZero'd on first use, published through the one pointer native_thor_wcn (no __DATA growth) ----
enum {
    TW_STATE,       // 0 not started; 1 waiting; 2 done; -3 the fan was not configured by 180 s; -20 no thread; -21 no SPMI lock
    TW_ARG, TW_LEVEL, TW_T_MS,
    TW_ERR,         // first failure: 1..6 arbiter setup, else kind << 8 | rc
    TW_FAN,         // TF_FLAGS at the start of the reads
    TW_VER, TW_APIDS,
    TW_REFUSED,     // reads refused by thor_wcn_read_ok
    TW_GETS, TW_PUTS,              // sheng_wcn_power_get / _put calls (Wi-Fi and Bluetooth): refused / ignored
    TW_WIFI,        // the wifi= value refused with -9 (0 none)
    TW_VERR, TW_VMIS, TW_VEARLY, TW_VBAD,   // as TF_VERR..TF_VBAD
    TW_GO,          // thor_wcn_go
    TW_APID,        // per kind
    TW_OWNER = TW_APID + THOR_WCN_PERIPHS,
    TW_NMAP = TW_OWNER + THOR_WCN_PERIPHS,
    TW_V = TW_NMAP + THOR_WCN_PERIPHS,
    TW_REG = TW_V + THOR_WCN_PERIPHS,       // THOR_WCN_NREG per kind
    TW_DB_RC = TW_REG + THOR_WCN_PERIPHS * THOR_WCN_NREG,   // 0; 1 no buffer, 2 no map, 3 bad magic; else bit 8 + n: name n not found
    TW_DB_MAGIC,
    TW_DB_ADDR,
    TW_DB_LV = TW_DB_ADDR + THOR_WCN_DB_NAMES,   // SN7: level count, then its first three aux words (unit low, unit high, width)
    // Levels 2 and up (ThorWcnUp.cpp).
    TWU_STATE = TW_DB_LV + 4,   // 0 not asked for; 1 running; 2 every level asked for passed and was undone; 3 failed and undone; -1 refused (TWU_WHY)
    TWU_RUN,        // the level to reach
    TWU_WHY,        // THOR_WCN_WHY_*
    TWU_SET,        // thor-wcn-mv
    TWU_OK,         // bit n: level n passed
    TWU_FAIL,       // first failure: level << 8 | THOR_WCN_E_*
    TWU_AT,         // the step it happened at
    TWU_FL,         // THOR_WCN_UF_*
    TWU_REF, TWU_REFAT,         // stores refused by the guard; the last: window << 16 | offset, or ~number for a vote
    TWU_STORES,     // device stores made
    TWU_T0, TWU_T1, // ms: start, end
    TWU_DRV,        // RSC DRV id
    TWU_BCM,        // SN7 vote word
    TWU_ADDR,       // command database address per resource, THOR_WCN_NRES
    TWU_REQ = TWU_ADDR + 4,     // request word per vote (ThorBpwr.h thor_bpwr_req_word's bits), THOR_WCN_NVOTE
    TWU_RAIL = TWU_REQ + 12,    // 4 readings (before, voted, held, undone) x 5 SMPS (kind - 1), thor_wcn_rail_word
    // Level 3: 3 readings (before, up, undone) x {0x52008, 0x52000, 0x52020, GDSC, PHY GDSC, branches off}.
    TWK_SNAP = TWU_RAIL + 20,
    TWK_SAVE = TWK_SNAP + 18,   // what the undo puts back, THOR_WCN_NSAVE (THOR_WCN_SV_*)
    TWK_BTM = TWK_SAVE + 16,    // ThorBtm: state, mode
    TWK_FR0 = TWK_BTM + 2, TWK_FR1,     // its frame counter before the clocks and at the end of the level
    TWK_US,         // us until both GDSCs read on
    TWK_PARF,       // PARF 0x1b0
    TWK_LOST,       // foreign bits that disappeared from a shared register
    // Level 4.
    TWL_ST,         // as [wifi] st: 10 pins, 13 PARF, 14 PHY and root port, 15 PERST# high, 16 link, 17 endpoint read; negative: stopped there
    TWL_ID, TWL_EP, TWL_PCS, TWL_PIPE, TWL_DBG0, TWL_DBG1, TWL_EARLY, TWL_MS, TWL_LTSSM, TWL_LNK,   // EARLY: debug 0 after 20 ms
    TWL_MIS, TWL_MISAT,         // PARF / PHY / DBI / iATU stores that did not read back; the first: window << 16 | offset
    TWL_PIN,        // 3 readings (before, up, undone) x pins 80, 94, 95 x {CTL, IO}
    TWL_END = TWL_PIN + 17,
    // Level 5.
    TWE_ST,         // 1 asked for the stream, 2 granted, 3 requester table, 4 memory window, 5 BAR0 set, 6 registers read, 7 held
    TWE_SID, TWE_BYPASS,        // requester table entry of the endpoint and the bypass word, read back
    TWE_MASK, TWE_BAR, TWE_CMD, TWE_RPMEM, TWE_SUB,     // BAR0 sizing answer, BAR0, command, root port memory window, subsystem ids
    TWE_MHI,        // MHIREGLEN MHIVER MHICFG BHIOFF BHIEOFF MHICTRL MHISTATUS
    TWE_EE = TWE_MHI + 7,       // BHI execution environment
    TWE_HOLD,       // seconds held with the endpoint answering
    TWE_FLT,        // SMMU, 2 readings (after the grant, after the hold) x {global FSR, context FSR, FAR low, FAR high, FSYNR0}
    TWE_END = TWE_FLT + 9,
    // The five supplies from level 4 on (kind - 1): ms from the last off vote to the reading that was accepted or given up on; readings in the
    // hold; lowest and highest mV in it.
    TWR_BACK, TWR_N, TWR_MIN, TWR_MAX = TWR_MIN + 5, TWR_END = TWR_MAX + 4,
    // Level 6.
    TWD_ST,         // 1 waiting for buffer and firmware, 2 capabilities found, 3 bus masters on, 4 driver thread started, 5 driver running; after a failure 6 driver parked, 7 not parked
    TWD_PREP,       // sheng_wifi_thor_prepare: 0 ready, 1 no DMA window, 2.. firmware file missing
    TWD_S, TWD_DRV, TWD_GAP,    // seconds since the driver started, THOR_WCN_DRV_*, longest time without an answer of the endpoint (s)
    TWD_CAP, TWD_MSI,           // offsets of the PCI Express and MSI capabilities
    TWD_CFGW, TWD_CFGREF, TWD_CFGAT,    // configuration stores of the driver: done, refused, the last refused offset
    TWD_RPCMD, TWD_EPCMD,       // command registers once the bus masters were on
    // The endpoint's MSIs as an interrupt (wmsi=1).
    TWM_ARG,        // wmsi
    TWM_ST,         // 1 receiver set up, 2 SPI attached, 3 messages arrive, 4 fell back to polling, 5 closed by the undo
    TWM_WHY,        // THOR_WCN_MW_*
    TWM_RC,         // armcpu_spi_attach
    TWM_N, TWM_BITS, TWM_EMPTY, TWM_PEAK,       // interrupts, vectors seen, interrupts without a status bit, most in one second
    // The 32 kHz sleep clock (w32k=1, ThorWcnClk.cpp).
    TWC_ARG,        // w32k
    TWC_ST,         // 1 begun, 2 on, 3 failed
    TWC_WHY, TWC_AT,            // THOR_WCN_CW_*, the register (low byte) and rc it stopped at
    TWC_N,          // PMIC writes accepted by the arbiter
    TWC_OLD, TWC_NEW = TWC_OLD + 5, TWC_END = TWC_NEW + 4,      // 42 41 44 40 46, before and last read
    TWB_LOAN,       // the supplies lent to Bluetooth, THOR_WCN_LOAN_*; atomic, two threads
    TW_WORDS
};
#define THOR_WCN_NSAVE 16u
#define THOR_WCN_NRES 4u                     // S5G, S2G, L15B, SN7 (the order of TW_DB_ADDR)
#define THOR_WCN_NVOTE 12u
enum {THOR_WCN_E_MAP = 1, THOR_WCN_E_DB, THOR_WCN_E_ADDR, THOR_WCN_E_AUX, THOR_WCN_E_ACK, THOR_WCN_E_READ, THOR_WCN_E_RAIL, THOR_WCN_E_SHARED,
      THOR_WCN_E_REFUSED, THOR_WCN_E_BTM, THOR_WCN_E_GDSC, THOR_WCN_E_RCG, THOR_WCN_E_CLK, THOR_WCN_E_LOST, THOR_WCN_E_BACK, THOR_WCN_E_PARF, THOR_WCN_E_TOUCH, THOR_WCN_E_PHY, THOR_WCN_E_ROOT, THOR_WCN_E_LINK, THOR_WCN_E_EP,
      THOR_WCN_E_GRANT, THOR_WCN_E_BAR, THOR_WCN_E_FAULT, THOR_WCN_E_HOLD, THOR_WCN_E_MASTER, THOR_WCN_E_FW, THOR_WCN_E_CAPS, THOR_WCN_E_DRV, THOR_WCN_E_W32K};
// The whole word for a driver store of size bytes at off. A 16-bit store to the lower half writes 0 to the upper one: in the two control words the
// driver changes that way it is status, write-one-to-clear.
static inline uint32_t thor_wcn_cfg_merge(uint32_t live, uint32_t off, int size, uint32_t v) {
    if (size == 4) return v;
    const unsigned at = (size == 2 ? (off & 2u) : (off & 3u)) * 8u;
    const uint32_t m = (size == 2 ? 0xffffu : 0xffu) << at;
    return (size == 2 && !(off & 2u) ? 0u : live & ~m) | ((v << at) & m);
}
// Why the driver polls although wmsi=1.
enum {THOR_WCN_MW_NONE, THOR_WCN_MW_MEM, THOR_WCN_MW_ATTACH, THOR_WCN_MW_DRV, THOR_WCN_MW_EMPTY, THOR_WCN_MW_RATE, THOR_WCN_MW_LINK, THOR_WCN_MW_ACK};
// Why the sleep clock was not switched on: a window, the arbiter version, the APID or its owner, TYPE / SUBTYPE, a register with another value than W1's
// or the target, a write refused or failed, a register that did not read back.
enum {THOR_WCN_CW_NONE, THOR_WCN_CW_MAP, THOR_WCN_CW_ARB, THOR_WCN_CW_APID, THOR_WCN_CW_IDENT, THOR_WCN_CW_FOUND, THOR_WCN_CW_WRITE, THOR_WCN_CW_BACK};
// sheng_wifi_thor_state (WifiProbe.cpp). PARKED: the driver thread touches no device register any more.
#define THOR_WCN_DRV_STARTED 1u
#define THOR_WCN_DRV_RUNNING 2u               // nw_wifi_start returned 0
#define THOR_WCN_DRV_BUG 4u
#define THOR_WCN_DRV_FAILED 8u
#define THOR_WCN_DRV_PARKED 16u
#define THOR_WCN_UF_NOLOCK 1u                // the TCS 2 owner lock was not available
#define THOR_WCN_UF_BUSY 2u                  // TCS 2 not idle
#define THOR_WCN_UF_UNDO 4u                  // an undo step did not go through (the rest was still undone)
#define THOR_WCN_UF_EXACT 8u                 // S5G and S2G read exactly the voted voltage (without it: higher, inside the DT range)
#define THOR_WCN_UF_STUCK 32u                // the driver did not park: bus masters off, everything else stays up until the reset
#define THOR_WCN_UF_SHARED 16u               // a shared supply differed after the undo
#define THOR_WCN_UF_LENT 64u                 // Bluetooth did not give the supplies back: they stay on until the reset

// ---- The loan ----
// Bluetooth has no supply of its own (thor-live.dts wcn7850-pmu). ThorWcnUp.cpp stays the only one that votes: it opens the loan once the Wi-Fi
// driver runs and closes it before its off votes. Bluetooth holds the loan from before its first store to the pins or the UART until BT_EN is low again.
//   CLOSED -> OPEN (owner)   OPEN <-> LENT (Bluetooth)   LENT -> RECALLED (owner)   RECALLED -> CLOSED (Bluetooth)   OPEN -> CLOSED (owner)
enum {THOR_WCN_LOAN_CLOSED, THOR_WCN_LOAN_OPEN, THOR_WCN_LOAN_LENT, THOR_WCN_LOAN_RECALLED};
#define THOR_WCN_LOAN_MS 40000u              // the longest wait for it: Bluetooth may be in the middle of its firmware download
static inline __attribute__((always_inline)) bool thor_wcn_loan_move(volatile uint32_t *l, uint32_t from, uint32_t to) {
    return __atomic_compare_exchange_n(l, &from, to, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
static inline __attribute__((always_inline)) bool thor_wcn_loan_take(volatile uint32_t *l) {return thor_wcn_loan_move(l, THOR_WCN_LOAN_OPEN, THOR_WCN_LOAN_LENT);}
// Once LENT was seen gone, only RECALLED is left, and only the borrower leaves that one.
static inline __attribute__((always_inline)) bool thor_wcn_loan_return(volatile uint32_t *l) {
    return thor_wcn_loan_move(l, THOR_WCN_LOAN_LENT, THOR_WCN_LOAN_OPEN) || thor_wcn_loan_move(l, THOR_WCN_LOAN_RECALLED, THOR_WCN_LOAN_CLOSED);
}
// Owner, repeated until true: nobody has the supplies and nobody can take them any more.
static inline __attribute__((always_inline)) bool thor_wcn_loan_close(volatile uint32_t *l) {
    if (thor_wcn_loan_move(l, THOR_WCN_LOAN_OPEN, THOR_WCN_LOAN_CLOSED)) return true;
    thor_wcn_loan_move(l, THOR_WCN_LOAN_LENT, THOR_WCN_LOAN_RECALLED);
    return __atomic_load_n(l, __ATOMIC_ACQUIRE) == THOR_WCN_LOAN_CLOSED;
}

// ---- Rows (BootLog.c; tag "[thor wcn]" under log-wifi=1) ----
// S: argument, level in effect, state, start ms, first error, fan flags, arbiter version, APID count, go, refused reads, power get / put
// calls, refused wifi=. V: single reads that failed / differed / were early, the first bad one. G: gpio3. P: one row per SMPS; ok bits
// 1 read, 2 on, 4 in the DT range. Register words: byte, 1xx failed, 200 not read. C: command database addresses.
#define THOR_WCN_S_FMT "[thor wcn] S arg=%u lvl=%u st=%d t=%u err=%x fan=%x ver=%x apids=%u go=%u ref=%u get=%u put=%u wifi=%u"
#define THOR_WCN_V_FMT "[thor wcn] V rerr=%u mis=%u early=%u bad=%x"
#define THOR_WCN_G_FMT "[thor wcn] G 0ba apid=%d own=%x n=%u 04=%x 05=%x 40=%x 41=%x 42=%x 44=%x 46=%x ok=%x"
#define THOR_WCN_P_FMT "[thor wcn] P %03x S%u%c apid=%d own=%x n=%u type=%x/%x st=%x en=%x v=%x/%x mv=%u ok=%x"
#define THOR_WCN_C_FMT "[thor wcn] C rc=%x magic=%x smpg5=%x smpg2=%x ldob15=%x SN7=%x lv=%u/%x/%x/%x"
// U: levels 2 and up. run level to reach, why it did not start, thor-wcn-mv, levels passed (bit n), first failure (level << 8 | code) and
// step, flags, refused stores, stores, start and end ms. R: one per resource: address, requests sent / acknowledged, longest wait in 0.1 ms,
// the off vote's word, what was asked for (mV; SN7: bandwidth units). Q: level 1's rail registers again, STATUS1/ENABLE/mV per SMPS, at b(efore),
// v(oted), h(eld), u(ndone); same: S4E, S4G and S6G as in b. 0/0/0: not read, ff/ff/65535: unreadable.
#define THOR_WCN_U_FMT "[thor wcn] U st=%d run=%u why=%u set=%u ok=%x fail=%x at=%u fl=%x ref=%u/%x n=%u t=%u-%u drv=%x bcm=%x"
#define THOR_WCN_R_FMT "[thor wcn] R %s a=%x req=%u ack=%u ms=%u.%u off=%x want=%u"
#define THOR_WCN_Q_FMT "[thor wcn] Q %c S4E=%x/%x/%u S4G=%x/%x/%u S6G=%x/%x/%u S2G=%x/%x/%u S5G=%x/%x/%u same=%u lim=%u"
// T: ms until the supplies read as at the start after the undo; readings in the hold of level 5, lowest-highest mV of each.
#define THOR_WCN_T_FMT "[thor wcn] T back=%u n=%u S4E=%u-%u S4G=%u-%u S6G=%u-%u S2G=%u-%u S5G=%u-%u"
// K: level 3, each before > up > undone. off: branch i halted (WifiProbe.cpp kBranches). M: ThorBtm's state / mode and frames before > after,
// what was saved (aux and rchng RCG CFG, pipe mux, TCSR), us until the GDSCs were on, PARF 0x1b0, foreign shared bits lost.
#define THOR_WCN_K_FMT "[thor wcn] K v8=%x>%x>%x v0=%x>%x>%x v20=%x>%x>%x gdsc=%x>%x>%x phy=%x>%x>%x off=%x>%x>%x"
#define THOR_WCN_M_FMT "[thor wcn] M btm=%d/%u fr=%u>%u aux=%x rch=%x mux=%x tcsr=%x us=%u parf=%x lost=%x"
// L: level 4: root port and endpoint ids, PCS status | polls << 16, pipe branch, port debug 0 (after 20 ms / last) and 1, ms of training, PARF
// LTSSM, link control and status, stores that did not read back (count / first). N: pins CTL/IO before > up > undone.
#define THOR_WCN_L_FMT "[thor wcn] L st=%d id=%x ep=%x pcs=%x pipe=%x dbg0=%x/%x dbg1=%x ms=%u ltssm=%x lnk=%x mis=%u/%x"
#define THOR_WCN_N_FMT "[thor wcn] N t80=%x/%x>%x/%x>%x/%x t94=%x/%x>%x/%x>%x/%x t95=%x/%x>%x/%x>%x/%x"
// E: level 5: step, requester entry / bypass, BAR0 mask and value, command (bit 2 bus master), root port window, the endpoint's MHI registers.
// F: seconds held, subsystem ids, SMMU global and context fault status after the grant > after the hold (400 is the format bit), last fault.
#define THOR_WCN_E_FMT "[thor wcn] E st=%u sid=%x/%x mask=%x bar=%x cmd=%x rpm=%x mhi=%x/%x/%x/%x/%x/%x/%x ee=%x"
// D: level 6. While the driver is up U has st=1.
#define THOR_WCN_D_FMT "[thor wcn] D st=%u prep=%u s=%u drv=%x gap=%u cap=%x/%x cfg=%u/%u/%x cmd=%x/%x"
// I: only with wmsi=1. arg, state, why it polls again, attach result, interrupts, vectors, empty interrupts, most in one second.
#define THOR_WCN_I_FMT "[thor wcn] I arg=%u st=%u why=%u rc=%x n=%u vec=%x empty=%u peak=%u"
// W: only with w32k=1. state, why, where, PMIC writes, gpio3 42/41/44/40/46 before and at the last read.
#define THOR_WCN_W_FMT "[thor wcn] W st=%u why=%u at=%x n=%u old=%x/%x/%x/%x/%x new=%x/%x/%x/%x/%x"
#define THOR_WCN_F_FMT "[thor wcn] F hold=%u sub=%x gfsr=%x>%x fsr=%x>%x far=%x.%08x fsynr=%x"
#define THOR_WCN_REG_PRINT(v) ((v) & 0x3ffu)
#ifdef THOR_WCN_ROWS                         // BootLog.c and the host tests: the rows of levels 2 and up
#ifndef THOR_WCN_SN
#define THOR_WCN_SN snprintf
#endif
typedef void (*thor_wcn_emit_fn)(void *ctx, const char *row, unsigned size);
static inline void thor_wcn_up_rows(const volatile uint32_t *t, thor_wcn_emit_fn emit, void *ctx) {
    char row[240];
    if (!t[TWU_STATE]) return;
    THOR_WCN_SN(row, sizeof row, THOR_WCN_U_FMT, (int)t[TWU_STATE], t[TWU_RUN], t[TWU_WHY], t[TWU_SET], t[TWU_OK], t[TWU_FAIL], t[TWU_AT], t[TWU_FL],
                t[TWU_REF], t[TWU_REFAT], t[TWU_STORES], t[TWU_T0], t[TWU_T1], t[TWU_DRV], t[TWU_BCM]);
    emit(ctx, row, sizeof row);
    if ((int)t[TWU_STATE] < 1) return;
    for (unsigned r = 0; r < THOR_WCN_NRES; ++r) {
        // The votes of ThorWcnUp.h thor_wcn_votes: S5G 3..5, S2G 6..8, L15B 0..2, SN7 9; off votes S2G 10, S5G 11.
        const unsigned first = r == 0u ? 3u : r == 1u ? 6u : r == 2u ? 0u : 9u, n = r == 3u ? 1u : 3u;
        unsigned req = 0, ack = 0, wait = 0;
        for (unsigned i = first; i < first + n; ++i) {
            const uint32_t q = t[TWU_REQ + i];
            req += (q >> 15) & 1u;
            ack += (q & 0x8000u) && ((q & 0x1000u) || (q & 0x12000u) == 0x2000u) ? 1u : 0u;
            if ((q & 0xfffu) > wait) wait = q & 0xfffu;
        }
        const uint32_t off = r == 0u ? t[TWU_REQ + 11] : r == 1u ? t[TWU_REQ + 10] : 0u;
        const uint32_t want = r == 0u ? thor_wcn_set_mv(t[TWU_SET], THOR_WCN_S5G) : r == 1u ? thor_wcn_set_mv(t[TWU_SET], THOR_WCN_S2G) : r == 2u ? 1800u : t[TWU_BCM] & 0x3fffu;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_R_FMT, r == 0u ? "S5G" : r == 1u ? "S2G" : r == 2u ? "L15B" : "SN7", t[TWU_ADDR + r], req, ack, wait / 10u,
                    wait % 10u, off, want);
        emit(ctx, row, sizeof row);
    }
    for (unsigned s = 0; s < 4u; ++s) {
        const volatile uint32_t *b = t + TWU_RAIL, *a = b + 5u * s;
        const unsigned same = thor_wcn_rail_same(b[0], a[0]) && thor_wcn_rail_same(b[1], a[1]) && thor_wcn_rail_same(b[2], a[2]) ? 1u : 0u;
        const unsigned lim = thor_wcn_rail_in(THOR_WCN_S4E, a[0]) && thor_wcn_rail_in(THOR_WCN_S4G, a[1]) && thor_wcn_rail_in(THOR_WCN_S6G, a[2]) ? 1u : 0u;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_Q_FMT, s == 0u ? 'b' : s == 1u ? 'v' : s == 2u ? 'h' : 'u', a[0] >> 24, (a[0] >> 16) & 0xffu, a[0] & 0xffffu,
                    a[1] >> 24, (a[1] >> 16) & 0xffu, a[1] & 0xffffu, a[2] >> 24, (a[2] >> 16) & 0xffu, a[2] & 0xffffu, a[3] >> 24, (a[3] >> 16) & 0xffu,
                    a[3] & 0xffffu, a[4] >> 24, (a[4] >> 16) & 0xffu, a[4] & 0xffffu, same, lim);
        emit(ctx, row, sizeof row);
    }
    if (t[TWU_RUN] < 3u) return;
    {
        const volatile uint32_t *b = t + TWK_SNAP, *u = b + 6, *d = b + 12, *s = t + TWK_SAVE;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_K_FMT, b[0], u[0], d[0], b[1], u[1], d[1], b[2], u[2], d[2], b[3], u[3], d[3], b[4], u[4], d[4], b[5], u[5], d[5]);
        emit(ctx, row, sizeof row);
        THOR_WCN_SN(row, sizeof row, THOR_WCN_M_FMT, (int)t[TWK_BTM], t[TWK_BTM + 1], t[TWK_FR0], t[TWK_FR1], s[1], s[2], s[3], s[6], t[TWK_US], t[TWK_PARF], t[TWK_LOST]);
        emit(ctx, row, sizeof row);
    }
    if (t[TWU_RUN] < 4u) return;
    {
        const volatile uint32_t *p = t + TWL_PIN;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_L_FMT, (int)t[TWL_ST], t[TWL_ID], t[TWL_EP], t[TWL_PCS], t[TWL_PIPE], t[TWL_EARLY], t[TWL_DBG0], t[TWL_DBG1], t[TWL_MS],
                    t[TWL_LTSSM], t[TWL_LNK], t[TWL_MIS], t[TWL_MISAT]);
        emit(ctx, row, sizeof row);
        THOR_WCN_SN(row, sizeof row, THOR_WCN_N_FMT, p[0], p[1], p[6], p[7], p[12], p[13], p[2], p[3], p[8], p[9], p[14], p[15], p[4], p[5], p[10], p[11], p[16], p[17]);
        emit(ctx, row, sizeof row);
    }
    {
        const volatile uint32_t *lo = t + TWR_MIN, *hi = t + TWR_MAX;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_T_FMT, t[TWR_BACK], t[TWR_N], lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], lo[3], hi[3], lo[4], hi[4]);
        emit(ctx, row, sizeof row);
    }
    if (t[TWU_RUN] < 5u) return;
    {
        const volatile uint32_t *m = t + TWE_MHI, *f = t + TWE_FLT;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_E_FMT, t[TWE_ST], t[TWE_SID], t[TWE_BYPASS], t[TWE_MASK], t[TWE_BAR], t[TWE_CMD], t[TWE_RPMEM], m[0], m[1], m[2], m[3], m[4],
                    m[5], m[6], t[TWE_EE]);
        emit(ctx, row, sizeof row);
        THOR_WCN_SN(row, sizeof row, THOR_WCN_F_FMT, t[TWE_HOLD], t[TWE_SUB], f[0], f[5], f[1], f[6], f[8], f[7], f[9]);
        emit(ctx, row, sizeof row);
    }
    if (t[TWU_RUN] < 6u) return;
    THOR_WCN_SN(row, sizeof row, THOR_WCN_D_FMT, t[TWD_ST], t[TWD_PREP], t[TWD_S], t[TWD_DRV], t[TWD_GAP], t[TWD_CAP], t[TWD_MSI], t[TWD_CFGW], t[TWD_CFGREF], t[TWD_CFGAT],
                t[TWD_RPCMD], t[TWD_EPCMD]);
    emit(ctx, row, sizeof row);
    if (t[TWC_ARG]) {
        const volatile uint32_t *o = t + TWC_OLD, *n = t + TWC_NEW;
        THOR_WCN_SN(row, sizeof row, THOR_WCN_W_FMT, t[TWC_ST], t[TWC_WHY], t[TWC_AT], t[TWC_N], o[0], o[1], o[2], o[3], o[4], n[0], n[1], n[2], n[3], n[4]);
        emit(ctx, row, sizeof row);
    }
    if (!t[TWM_ARG]) return;
    THOR_WCN_SN(row, sizeof row, THOR_WCN_I_FMT, t[TWM_ARG], t[TWM_ST], t[TWM_WHY], t[TWM_RC], t[TWM_N], t[TWM_BITS], t[TWM_EMPTY], t[TWM_PEAK]);
    emit(ctx, row, sizeof row);
}
#endif
#endif
