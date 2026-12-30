// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor WCN7850 bring-up, levels 2 and up (thor-wcn=2..; ThorWcnUp.cpp, called by ThorWcn.cpp's thread after level 1 passed): the pure
// part. The windows, the ordered lists of everything these levels store, what undoes each entry, and the guards. C++ only, no kernel
// headers, no device access. Host-tested by ThorWcnUpTests.h; tools/thor-wcn-no-write.py compares the lists with its own copy.
// Design: docs/thor-wifi-remote-design.md 2 and W2..W4. Approval: the device owner 2026-12-21 (section 8 A). Not in any list: PMIC or SPMI, S4E, S4G,
// S6G, L1E, L3E, an off vote for L15B, the SMMU, firmware.
//
// Level 2 (W2), RPMh votes through active TCS 2 of the apps RSC, as ThorBpwr.cpp (acknowledged on Thor in T12, T14 and B2):
//   L15B 1800 mV (DT min = max, the vote of T12), S5G and S2G at thor_wcn_set_mv, each as mode 7, voltage, enable; then the PCIe NoC bus clock
//   manager SN7. The voltage goes out before the enable, so neither comes on at the 852 mV set point of the handoff. Held 5 s, WLAN_EN
//   untouched. Undo: S2G off, S5G off, which is how W1 found them (2026-12-21: ENABLE 0, STATUS1 03). L15B and SN7 keep their votes until
//   the reset.
//   What Linux requests for S5G: DT :6256-6262 gives 500..1004 mV and no consumer sets a voltage. regulator core.c
//   machine_constraints_voltage cannot read an RPMh supply (-ENOTRECOVERABLE), so it asks for the range min..max and
//   qcom-rpmh-regulator.c takes the lowest step at or above min: 500 mV (300 + 50 x 4). It caches that and sends it with the first enable
//   (rpmh_regulator_set_enable_state), after mode 7 (initial-mode 3 = HPM). regulator_summary prints this cached request, not a measurement:
//   the AOP serves the highest request of all its clients. So 500 is a floor, and the reading may be higher; that is accepted up to the DT
//   maximum (W2 on the Thor, 2026-12-21: both read 852 mV while voted for) and logged (THOR_WCN_UF_EXACT missing). A reading below the vote fails.
// Level 3 (W3), PCIe0 GDSCs, clocks and the TCSR reference clock: below. Runs after the 5 s hold, while the votes are held.
//   Mode 7: qcom-rpmh-regulator.c PMIC5_SMPS_MODE_PWM / PMIC5_LDO_MODE_HPM. Offsets: voltage +0 (mV), enable +4, mode +8.
#ifndef THOR_WCN_UP_H
#define THOR_WCN_UP_H
#include <stdint.h>
#include "QcomRpmh.h"
#include "ThorWcn.h"
#include "WifiPcieTables.h"   // the QMP PHY tables, equal to Linux v6.12 sm8550_qmp_gen3x2_pcie_*_tbl
#ifndef THOR_WCN_CONST
#define THOR_WCN_CONST
#endif

// ---- Windows ----
enum {THOR_WCN_W_RSC, THOR_WCN_W_DB, THOR_WCN_W_VOTE, THOR_WCN_W_PCIE, THOR_WCN_W_PHYCC, THOR_WCN_W_NOC, THOR_WCN_W_TCSR, THOR_WCN_W_PARF,
      THOR_WCN_W_T80, THOR_WCN_W_T94, THOR_WCN_W_T95, THOR_WCN_W_PHY, THOR_WCN_W_DBI, THOR_WCN_W_ATU, THOR_WCN_W_CFG, THOR_WCN_W_BAR, THOR_WCN_W_SID, THOR_WCN_NWIN};
struct thor_wcn_window {uint64_t phys; uint32_t bytes; uint8_t rw, level;};   // rw: writable from this level on, 0 never; level: mapped from it on
static const thor_wcn_window thor_wcn_windows[THOR_WCN_NWIN] THOR_WCN_CONST = {
    {0x17a20000ull, 0x10000u, 2, 2},                       // apps RSC DRV 2
    {THOR_WCN_DB_PHYS, THOR_WCN_DB_BYTES, 0, 2},           // command database (DRAM), copied once
    {0x00152000ull, 0x1000u, 3, 3},                        // GCC votes: 0x52000, 0x52008, 0x52020, shared with other blocks
    {0x0016b000ull, 0x1000u, 3, 3},                        // GCC PCIe0: BCR, GDSC, branches, RCGs, pipe mux
    {0x0016c000ull, 0x1000u, 3, 3},                        // GCC PCIe0 PHY: GDSC, BCR
    {0x00110000ull, 0x1000u, 0, 3},                        // GCC PCIe NoC branches, read
    {0x01fd5000ull, 0x1000u, 3, 3},                        // TCSR reference clock enables
    {0x01c00000ull, 0x2000u, 4, 3},                        // PCIe0 PARF, only while thor_wcn_pcie_open
    {0x0f150000ull, 0x1000u, 4, 4},                        // TLMM 80 WLAN_EN
    {0x0f15e000ull, 0x1000u, 4, 4},                        // TLMM 94 PERST#
    {0x0f15f000ull, 0x1000u, 4, 4},                        // TLMM 95 CLKREQ#
    {0x01c06000ull, 0x2000u, 4, 4},                        // PCIe0 QMP PHY
    {0x60000000ull, 0x1000u, 4, 4},                        // root port (DBI), only once the PHY is ready
    {0x60001000ull, 0x1000u, 4, 4},                        // iATU, the same
    {0x60100000ull, 0x1000u, 5, 4},                        // endpoint configuration space, only while the link is up; read-only at level 4
    {0x60400000ull, 0x200000u, 6, 5},                      // endpoint BAR0, only once BAR0 and memory decoding are set; from level 6 on writable, for the driver
    {0x01c02000ull, 0x1000u, 5, 5},                        // PCIe0 PARF, requester id to stream table
};
// Behind the PCIe0 GDSCs: an access with the domain off hangs the bus.
static inline bool thor_wcn_win_pcie(unsigned win) {return win == THOR_WCN_W_PARF || (win >= THOR_WCN_W_PHY && win <= THOR_WCN_W_SID);}

// ---- Level 2: votes ----
enum {THOR_WCN_R_S5G, THOR_WCN_R_S2G, THOR_WCN_R_L15B, THOR_WCN_R_SN7};
static const char thor_wcn_res_name[THOR_WCN_NRES][8] THOR_WCN_CONST = {"smpg5", "smpg2", "ldob15", "SN7"};
// Thor's command database as W1 read it (2026-12-21, row C). The run-time lookup by name must give exactly these.
static const uint32_t thor_wcn_res_addr[THOR_WCN_NRES] THOR_WCN_CONST = {0x44000u, 0x40400u, 0x40b00u, 0x5002cu};
#define THOR_WCN_L15B_MV 1800u
#define THOR_WCN_VRM_VOLTAGE 0u
#define THOR_WCN_VRM_ENABLE 4u
#define THOR_WCN_VRM_MODE 8u
#define THOR_WCN_MODE_HPM 7u
#define THOR_WCN_TCS 2u
#define THOR_WCN_RSC_BLOCK 0xd00u
#define THOR_WCN_POLL_US 100000u             // per request
#define THOR_WCN_IDLE_US 5000u
#define THOR_WCN_HOLD_MS 5000u
#define THOR_WCN_SETTLE_MS 20u               // between readings while S5G and S2G come up
#define THOR_WCN_SETTLE_N 5u
#define THOR_WCN_BACK_N 50u                  // after the undo when WLAN_EN had been high: at most 1 s for the shared supplies to read as at the start
#define THOR_WCN_BCM_KBPS 2000000u
static inline bool thor_wcn_addr_ok(unsigned res, uint32_t a) {return res < THOR_WCN_NRES && a == thor_wcn_res_addr[res];}
static inline bool thor_wcn_addrs_ok(const uint32_t *a) {
    for (unsigned r = 0; r < THOR_WCN_NRES; ++r) if (!thor_wcn_addr_ok(r, a[r])) return false;
    return true;
}
// SN7's data: commit, valid, the same bandwidth for average and peak: ceil(ceil(kBps * width / 16) * 1000 / unit), 14 bits (icc-rpmh
// bcm-voter; qns_pcie_mem_noc buswidth 16). aux: unit low, unit high, width. 0 when the database has no aux data: nothing is sent then.
static inline uint32_t thor_wcn_bcm_word(const QcomRpmhResource *r) {
    if (r->level_count < 3u) return 0u;
    const uint64_t unit = r->levels[0] | static_cast<uint64_t>(r->levels[1]) << 16, width = r->levels[2];
    if (!unit || !width) return 0u;
    const uint64_t scaled = (THOR_WCN_BCM_KBPS * width + 15u) / 16u, x = (scaled * 1000u + unit - 1u) / unit;
    const uint32_t vote = x < 1u ? 1u : x > 0x3fffu ? 0x3fffu : static_cast<uint32_t>(x);
    return 1u << 30 | 1u << 29 | vote << 14 | vote;
}
// The votes in order; 0..9 up, 10..11 undo. needs: an undo vote goes out only when that vote was sent.
struct thor_wcn_vote {uint8_t res, off; int8_t needs;};
#define THOR_WCN_NVOTE_UP 10u
static const thor_wcn_vote thor_wcn_votes[THOR_WCN_NVOTE] THOR_WCN_CONST = {
    {THOR_WCN_R_L15B, THOR_WCN_VRM_MODE, -1}, {THOR_WCN_R_L15B, THOR_WCN_VRM_VOLTAGE, -1}, {THOR_WCN_R_L15B, THOR_WCN_VRM_ENABLE, -1},
    {THOR_WCN_R_S5G, THOR_WCN_VRM_MODE, -1}, {THOR_WCN_R_S5G, THOR_WCN_VRM_VOLTAGE, -1}, {THOR_WCN_R_S5G, THOR_WCN_VRM_ENABLE, -1},
    {THOR_WCN_R_S2G, THOR_WCN_VRM_MODE, -1}, {THOR_WCN_R_S2G, THOR_WCN_VRM_VOLTAGE, -1}, {THOR_WCN_R_S2G, THOR_WCN_VRM_ENABLE, -1},
    {THOR_WCN_R_SN7, 0, -1},
    {THOR_WCN_R_S2G, THOR_WCN_VRM_ENABLE, 8}, {THOR_WCN_R_S5G, THOR_WCN_VRM_ENABLE, 5},   // off
};
static inline uint32_t thor_wcn_vote_data(unsigned i, unsigned set, uint32_t bcm) {
    if (i >= THOR_WCN_NVOTE_UP) return 0u;
    const thor_wcn_vote &v = thor_wcn_votes[i];
    if (v.res == THOR_WCN_R_SN7) return bcm;
    if (v.off == THOR_WCN_VRM_MODE) return THOR_WCN_MODE_HPM;
    if (v.off == THOR_WCN_VRM_ENABLE) return 1u;
    return v.res == THOR_WCN_R_L15B ? THOR_WCN_L15B_MV : thor_wcn_set_mv(set, v.res == THOR_WCN_R_S5G ? THOR_WCN_S5G : THOR_WCN_S2G);
}
// The independent rule for one request: what may be asked of each resource, whatever the list says.
static inline bool thor_wcn_request_ok(const uint32_t *addr, uint32_t bcm, uint32_t address, uint32_t data) {
    if (!thor_wcn_addrs_ok(addr)) return false;
    if (address == addr[THOR_WCN_R_SN7]) return data == bcm && (data >> 29) == 3u;
    for (unsigned r = 0; r < THOR_WCN_R_SN7; ++r) {
        if (address == addr[r] + THOR_WCN_VRM_MODE) return data == THOR_WCN_MODE_HPM;
        if (address == addr[r] + THOR_WCN_VRM_ENABLE) return data == 1u || (data == 0u && r != THOR_WCN_R_L15B);
        if (address != addr[r] + THOR_WCN_VRM_VOLTAGE) continue;
        if (r == THOR_WCN_R_L15B) return data == THOR_WCN_L15B_MV;
        const unsigned kind = r == THOR_WCN_R_S5G ? THOR_WCN_S5G : THOR_WCN_S2G;
        return data >= thor_wcn_min_mv(kind) && data <= thor_wcn_max_mv(kind);
    }
    return false;
}
// Every RSC store for the open request, as an offset in the DRV window: only what qcom_rpmh_active_request (one command) and
// qcom_rpmh_finish produce for TCS 2.
static inline bool thor_wcn_rsc_store_ok(const QcomRscLayout *l, uint32_t win_off, uint32_t value, uint32_t address, uint32_t data) {
    if (win_off < THOR_WCN_RSC_BLOCK) return false;
    const uint32_t off = win_off - THOR_WCN_RSC_BLOCK, base = l->tcs_stride * THOR_WCN_TCS;
    if (off == l->irq_clear) return value == 1u << THOR_WCN_TCS;
    if (off == base + l->control) return value == 0u || value == 1u << 16 || value == (1u << 16 | 1u << 24);
    if (off == base + l->wait_for_cmpl) return value == 1u;
    if (off == base + l->cmd_enable) return value <= 1u;
    if (off == base + l->cmd_msgid) return value == 0x10108u;
    if (off == base + l->cmd_addr) return value == address;
    if (off == base + l->cmd_data) return value == data;
    return false;
}
// Request word: ThorBpwr.h thor_bpwr_req_word's bits. 0.1 ms waited (capped 0xfff), 12 IRQ_STATUS, 13 completed, 14 issued, 15 sent, 16 the
// completed bit was stale (set before the trigger and never read clear).
#define THOR_WCN_RQ_IRQ (1u << 12)
#define THOR_WCN_RQ_COMPL (1u << 13)
#define THOR_WCN_RQ_ISSUED (1u << 14)
#define THOR_WCN_RQ_SENT (1u << 15)
#define THOR_WCN_RQ_STALE (1u << 16)
static inline bool thor_wcn_acked(uint32_t word) {
    return (word & THOR_WCN_RQ_SENT) && ((word & THOR_WCN_RQ_IRQ) || ((word & THOR_WCN_RQ_COMPL) && !(word & THOR_WCN_RQ_STALE)));
}
// S5G / S2G after their votes: on, at least the vote, at most the DT maximum.
static inline bool thor_wcn_voted_ok(unsigned kind, unsigned set, uint32_t word) {
    const uint32_t mv = word & 0xffffu;
    return word != THOR_WCN_RAIL_BAD && (word & THOR_WCN_RAIL_ON) == THOR_WCN_RAIL_ON && mv >= thor_wcn_set_mv(set, kind) && mv <= thor_wcn_max_mv(kind);
}

// ---- Level 3: PCIe0 power domains and clocks (gcc-sm8550.c, WifiProbe.cpp bringUp) ----
//   Up: GDSC collapse votes cleared, both GDSCs on within 1 ms; aux RCG on TCXO, rchng RCG on GPLL0 even / 3, pipe mux on TCXO; branch votes;
//   TCSR reference clock; every branch but pipe running; controller and PHY reset pulses. Then one PARF word is read.
//   0x52000, 0x52008 and 0x52020 are shared. ThorBtm writes 0x52008 without a lock, so nothing here starts before its setup is over; the
//   other users take the lock of sm8550_gcc_update32, which does the read-modify-write here too. Every bit that was set by someone else must
//   still be set afterwards.
//   Undo, in reverse: each own bit goes back to what was read before the store, not to 0 (at handoff 0x52000 bit 22 is already set: W1
//   v0=e0257f). Linux leaves these GDSCs on (PWRSTS_RET_ON); here the collapse votes go back as found.
struct thor_wcn_step {uint8_t win, level, save, back; int16_t need; uint8_t check; uint32_t off, clear, set;};
// save: slot that keeps the word read before the store; back: slot whose bits (under clear) are put back; need: undo only when up step need was
// stored, -1 for up steps; check 1: the own bits must read back; 2: a difference is only counted.
#define THOR_WCN_NOSV 0xffu
enum {THOR_WCN_SV_COLLAPSE, THOR_WCN_SV_AUX, THOR_WCN_SV_RCHNG, THOR_WCN_SV_MUX, THOR_WCN_SV_V8, THOR_WCN_SV_V0, THOR_WCN_SV_TCSR, THOR_WCN_SV_T94, THOR_WCN_SV_T95, THOR_WCN_SV_T80, THOR_WCN_SV_BYPASS};
#define THOR_WCN_V_COLLAPSE 0x020u
#define THOR_WCN_V_V8 0x008u
#define THOR_WCN_V_V0 0x000u
#define THOR_WCN_OWN_COLLAPSE 0x9u           // PCIe0 GDSC, PCIe0 PHY GDSC
#define THOR_WCN_OWN_V8 0x7fu                // slv_axi mstr_axi cfg_ahb aux pipe slv_q2a cnoc_sf
#define THOR_WCN_OWN_V0 0x481000u            // aggre_noc 12, ddrss_sf 19, phy_rchng 22
#define THOR_WCN_GDSC 0x004u                 // 0x6b004
#define THOR_WCN_PHY_GDSC 0x000u             // 0x6c000
#define THOR_WCN_ON 0x80000000u              // GDSC on; CBCR: halted
#define THOR_WCN_RCG_AUX 0x074u
#define THOR_WCN_RCG_RCHNG 0x058u
#define THOR_WCN_PIPE_MUX 0x070u
#define THOR_WCN_PARF_LTSSM 0x1b0u
enum {THOR_WCN_S_COLLAPSE, THOR_WCN_S_AUX_CFG, THOR_WCN_S_AUX_CMD, THOR_WCN_S_RCHNG_CFG, THOR_WCN_S_RCHNG_CMD, THOR_WCN_S_MUX, THOR_WCN_S_V8, THOR_WCN_S_V0,
      THOR_WCN_S_TCSR, THOR_WCN_S_BCR, THOR_WCN_S_BCR_OFF, THOR_WCN_S_PHYBCR, THOR_WCN_S_PHYBCR_OFF, THOR_WCN_NUP3,
      // level 4
      THOR_WCN_S_T94_IO = THOR_WCN_NUP3, THOR_WCN_S_T94, THOR_WCN_S_T95, THOR_WCN_S_T80_IO, THOR_WCN_S_T80, THOR_WCN_S_WLAN_ON, THOR_WCN_S_PARF,
      THOR_WCN_S_PARF_LAST = THOR_WCN_S_PARF + 11, THOR_WCN_S_PHY_PWR, THOR_WCN_S_PHY_TAB, THOR_WCN_S_PIPE_PHY = THOR_WCN_S_PHY_TAB + 109, THOR_WCN_S_PHY_RUN,
      THOR_WCN_S_PHY_START, THOR_WCN_S_BUS, THOR_WCN_S_CMD, THOR_WCN_S_PERST_HIGH, THOR_WCN_S_LTSSM, THOR_WCN_S_ATU, THOR_WCN_S_ATU_ON = THOR_WCN_S_ATU + 7, THOR_WCN_NUP4,
      // level 5
      THOR_WCN_S_SID = THOR_WCN_NUP4, THOR_WCN_S_BYPASS = THOR_WCN_S_SID + 256, THOR_WCN_S_RPMEM, THOR_WCN_S_ATU1, THOR_WCN_S_ATU1_ON = THOR_WCN_S_ATU1 + 7,
      THOR_WCN_S_BAR_SIZE, THOR_WCN_S_BAR, THOR_WCN_S_BAR_HI, THOR_WCN_S_EP_CMD, THOR_WCN_NUP5,
      THOR_WCN_S_RP_MASTER = THOR_WCN_NUP5, THOR_WCN_S_EP_MASTER, THOR_WCN_S_MSI, THOR_WCN_S_MSI_ON = THOR_WCN_S_MSI + 3, THOR_WCN_NUP};
static const thor_wcn_step thor_wcn_up3[] THOR_WCN_CONST = {
    {THOR_WCN_W_VOTE, 3, THOR_WCN_SV_COLLAPSE, THOR_WCN_NOSV, -1, 1, THOR_WCN_V_COLLAPSE, THOR_WCN_OWN_COLLAPSE, 0},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_SV_AUX, THOR_WCN_NOSV, -1, 1, THOR_WCN_RCG_AUX + 4u, ~0u, 0},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 0, THOR_WCN_RCG_AUX, 0, 1},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_SV_RCHNG, THOR_WCN_NOSV, -1, 1, THOR_WCN_RCG_RCHNG + 4u, ~0u, 0x605},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 0, THOR_WCN_RCG_RCHNG, 0, 1},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_SV_MUX, THOR_WCN_NOSV, -1, 1, THOR_WCN_PIPE_MUX, 3, 2},
    {THOR_WCN_W_VOTE, 3, THOR_WCN_SV_V8, THOR_WCN_NOSV, -1, 1, THOR_WCN_V_V8, 0, THOR_WCN_OWN_V8},
    {THOR_WCN_W_VOTE, 3, THOR_WCN_SV_V0, THOR_WCN_NOSV, -1, 1, THOR_WCN_V_V0, 0, THOR_WCN_OWN_V0},
    {THOR_WCN_W_TCSR, 3, THOR_WCN_SV_TCSR, THOR_WCN_NOSV, -1, 1, 0x100, 0, 1},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x000, 0, 1},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x000, 1, 0},
    {THOR_WCN_W_PHYCC, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x01c, 0, 1},
    {THOR_WCN_W_PHYCC, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x01c, 1, 0},
};
static const thor_wcn_step thor_wcn_down3[] THOR_WCN_CONST = {
    {THOR_WCN_W_PHYCC, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PHYBCR, 1, 0x01c, 1, 0},   // no reset stays asserted when a pulse was cut short
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_BCR, 1, 0x000, 1, 0},
    {THOR_WCN_W_TCSR, 3, THOR_WCN_NOSV, THOR_WCN_SV_TCSR, THOR_WCN_S_TCSR, 1, 0x100, 1, 0},
    {THOR_WCN_W_VOTE, 3, THOR_WCN_NOSV, THOR_WCN_SV_V0, THOR_WCN_S_V0, 1, THOR_WCN_V_V0, THOR_WCN_OWN_V0, 0},
    {THOR_WCN_W_VOTE, 3, THOR_WCN_NOSV, THOR_WCN_SV_V8, THOR_WCN_S_V8, 1, THOR_WCN_V_V8, THOR_WCN_OWN_V8, 0},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_SV_MUX, THOR_WCN_S_MUX, 1, THOR_WCN_PIPE_MUX, 3, 0},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_SV_RCHNG, THOR_WCN_S_RCHNG_CFG, 1, THOR_WCN_RCG_RCHNG + 4u, ~0u, 0},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_RCHNG_CFG, 0, THOR_WCN_RCG_RCHNG, 0, 1},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_SV_AUX, THOR_WCN_S_AUX_CFG, 1, THOR_WCN_RCG_AUX + 4u, ~0u, 0},
    {THOR_WCN_W_PCIE, 3, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_AUX_CFG, 0, THOR_WCN_RCG_AUX, 0, 1},
    {THOR_WCN_W_VOTE, 3, THOR_WCN_NOSV, THOR_WCN_SV_COLLAPSE, THOR_WCN_S_COLLAPSE, 1, THOR_WCN_V_COLLAPSE, THOR_WCN_OWN_COLLAPSE, 0},
};
#define THOR_WCN_NDOWN3 11u
// ---- Level 4: pins, PHY, controller, link, one read of the endpoint's id (WifiProbe.cpp bringUp; pcie-qcom.c 2_7_0, phy-qcom-qmp-pcie.c) ----
//   Pins: PERST# driven low, CLKREQ# to its function, WLAN_EN low 150 ms, then high 60 ms; the Linux values. PARF as qcom_pcie_init_2_7_0. PHY:
//   power, tables for both lanes, pipe mux to the PHY, out of reset, start, PHYSTATUS low within 10 ms. Root port: bus numbers and memory space,
//   no bus master. PERST# low 100 ms, high; LTSSM; link within 1 s; iATU region 0 to the endpoint's configuration space; its id is read.
//   Not stored: bus master, any BAR, the requester id table of PARF 0x2000 (it belongs to the SMMU stream of level 5). So no DMA is possible.
//   Undo: iATU region, LTSSM, PERST# low, PHY off in the order of qmp_pcie_power_off; then the PCIe windows are closed for good and both blocks
//   are reset, which returns PARF, PHY and DBI to their reset values; WLAN_EN low; the three pins as found.
#define THOR_WCN_PIN_CTL 0x3ffu              // pull 1:0, function 5:2, drive 8:6, output enable 9
static const thor_wcn_step thor_wcn_up4a[] THOR_WCN_CONST = {
    {THOR_WCN_W_T94, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 4, 2, 0},
    {THOR_WCN_W_T94, 4, THOR_WCN_SV_T94, THOR_WCN_NOSV, -1, 1, 0, THOR_WCN_PIN_CTL, 0x201},
    {THOR_WCN_W_T95, 4, THOR_WCN_SV_T95, THOR_WCN_NOSV, -1, 1, 0, THOR_WCN_PIN_CTL, 0x007},
    {THOR_WCN_W_T80, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 4, 2, 0},
    {THOR_WCN_W_T80, 4, THOR_WCN_SV_T80, THOR_WCN_NOSV, -1, 1, 0, THOR_WCN_PIN_CTL, 0x2c1},
    {THOR_WCN_W_T80, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 4, 0, 2},
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x1000, ~0u, 4},                 // root complex
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x040, 1, 0},                    // PHY test power-down off
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x350, ~0u, 0x60000000},         // DBI base
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x354, ~0u, 0},
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x634, ~0u, 0x60001000},         // iATU base
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x638, ~0u, 0},
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x358, ~0u, 0},                  // slave address space size
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x35c, ~0u, 0x80000000},
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x000, 1u << 29, 0},             // MAC PHY_POWERDOWN mux off
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x174, 0, 1u << 4},              // MHI clock reset bypass
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x020, 1u << 5, 0},              // L1 allowed
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x1a8, 0, 1u << 31},             // AXI master write halt
    {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, wifi_phy::kPowerDownControl, 0, 3},
};
static const thor_wcn_step thor_wcn_up4b[] THOR_WCN_CONST = {
    {THOR_WCN_W_PCIE, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, THOR_WCN_PIPE_MUX, 3, 0},
    {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, wifi_phy::kSwReset, 1, 0},
    {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, wifi_phy::kStartControl, 0, 3},
    {THOR_WCN_W_DBI, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x018, 0xffffff, 0x010100},       // primary 0, secondary 1, subordinate 1
    {THOR_WCN_W_DBI, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x004, 0, 2},                     // memory space; bit 2, bus master, stays off
    {THOR_WCN_W_T94, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 4, 0, 2},
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, THOR_WCN_PARF_LTSSM, 0, 1u << 8},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x008, ~0u, 0x60100000},          // region 0: 1 MiB, type 0 configuration, bus 1 device 0
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x00c, ~0u, 0},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x010, ~0u, 0x601fffff},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x020, ~0u, 0},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x014, ~0u, 1u << 24},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x018, ~0u, 0},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x000, ~0u, 4},
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x004, ~0u, 1u << 31},
};
static const thor_wcn_step thor_wcn_down4[] THOR_WCN_CONST = {
    {THOR_WCN_W_ATU, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_ATU_ON, 2, 0x004, 1u << 31, 0},
    {THOR_WCN_W_PARF, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_LTSSM, 2, THOR_WCN_PARF_LTSSM, 1u << 8, 0},
    {THOR_WCN_W_T94, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PERST_HIGH, 1, 4, 2, 0},
    {THOR_WCN_W_PCIE, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PIPE_PHY, 1, THOR_WCN_PIPE_MUX, 3, 2},
    {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PHY_RUN, 2, wifi_phy::kSwReset, 0, 1},
    {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PHY_START, 2, wifi_phy::kStartControl, 3, 0},
    {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PHY_PWR, 2, wifi_phy::kPowerDownControl, 3, 0},
    {THOR_WCN_W_PCIE, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PARF, 1, 0x000, 0, 1},       // from here on the PCIe windows are closed
    {THOR_WCN_W_PCIE, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PARF, 1, 0x000, 1, 0},
    {THOR_WCN_W_PHYCC, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PHY_PWR, 1, 0x01c, 0, 1},
    {THOR_WCN_W_PHYCC, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_PHY_PWR, 1, 0x01c, 1, 0},
    {THOR_WCN_W_T80, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_WLAN_ON, 1, 4, 2, 0},
    {THOR_WCN_W_T80, 4, THOR_WCN_NOSV, THOR_WCN_SV_T80, THOR_WCN_S_T80, 1, 0, THOR_WCN_PIN_CTL, 0},
    {THOR_WCN_W_T95, 4, THOR_WCN_NOSV, THOR_WCN_SV_T95, THOR_WCN_S_T95, 1, 0, THOR_WCN_PIN_CTL, 0},
    {THOR_WCN_W_T94, 4, THOR_WCN_NOSV, THOR_WCN_SV_T94, THOR_WCN_S_T94, 1, 0, THOR_WCN_PIN_CTL, 0},
};
#define THOR_WCN_NDOWN4 15u
// ---- Level 5: the endpoint's stream and its registers (WifiProbe.cpp bringUp and endpointProbe, pcie-qcom.c qcom_pcie_config_sid_1_9_0) ----
//   Level 4 is kept. The storage driver set stream 0x1401 up at its start (ThorWifiStream.h); it is asked for with what level 4 measured. Then
//   the requester table: requester 0x100 (bus 1 device 0) gives stream base + 1, every other entry 0; its bypass goes off last, so translation
//   starts with a complete table. Requester ids that are not listed get stream 0x1400, which matches nothing and is terminated.
//   Root port memory window and iATU region 1 (CPU = PCI address, 0x60300000..0x63ffffff), BAR0 sized and set, memory decoding on. The BAR is
//   only read. Not stored: bus master, neither at the root port nor at the endpoint.
//   Undo: region 1 off, bypass as found, then level 4's, whose PERST# and controller reset clear the rest.
#define THOR_WCN_SID_ENTRY 0x15u             // CRC-8 (polynomial 7) of 01 00
#define THOR_WCN_SID_VALUE 0x01000100u       // requester << 16 | stream offset << 8 | next
#define THOR_WCN_SID_BYPASS 0xc00u           // PARF 0x2c00
#define THOR_WCN_BAR_MASK 0xffe00004u        // 2 MiB, 64-bit, not prefetchable (S9U)
#define THOR_WCN_BHI_END 0x1ffc0u            // BHIOFF must lie below
#define THOR_WCN_BAR_VALUE 0x60400004u       // where Linux puts it (Armada 2026-12-21)
static const thor_wcn_step thor_wcn_up5[] THOR_WCN_CONST = {
    {THOR_WCN_W_SID, 5, THOR_WCN_SV_BYPASS, THOR_WCN_NOSV, -1, 1, THOR_WCN_SID_BYPASS, 1, 0},
    {THOR_WCN_W_DBI, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x020, ~0u, 0x63f06030},          // memory limit | base
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x208, ~0u, 0x60300000},          // region 1: memory
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x20c, ~0u, 0},
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x210, ~0u, 0x63ffffff},
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x220, ~0u, 0},
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x214, ~0u, 0x60300000},
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x218, ~0u, 0},
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x200, ~0u, 0},
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, 0x204, ~0u, 1u << 31},
    {THOR_WCN_W_CFG, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 0, 0x010, ~0u, ~0u},                 // the answer is the size
    {THOR_WCN_W_CFG, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x010, ~0u, THOR_WCN_BAR_VALUE},
    {THOR_WCN_W_CFG, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x014, ~0u, 0},
    {THOR_WCN_W_CFG, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x004, 0, 2},                     // memory space; bit 2, bus master, stays off
};
static const thor_wcn_step thor_wcn_down5[] THOR_WCN_CONST = {
    {THOR_WCN_W_ATU, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_ATU1_ON, 2, 0x204, 1u << 31, 0},
    {THOR_WCN_W_SID, 5, THOR_WCN_NOSV, THOR_WCN_SV_BYPASS, THOR_WCN_S_BYPASS, 2, THOR_WCN_SID_BYPASS, 1, 0},
};
#define THOR_WCN_NDOWN5 2u
// ---- Level 6: bus masters, then the driver (WifiProbe.cpp wifiStack; ath12k and mhi) ----
//   Only with the DMA window, amss.bin, m3.bin and board-2.bin at hand. Undo: both bus masters off, the driver thread parked, PERST# low, then
//   level 5's and the rest.
//   With wmsi=1 four more stores set up the root port's MSI receiver (DesignWare iMSI, as WifiProbe.cpp msiAttach on the S9U): it takes the
//   endpoint's message writes to the address it was given anyway, sets bit <vector> of the status and raises msi0, SPI 141 level high
//   (thor-live.dts pcie@1c00000: interrupts <0 0x8d 4>, interrupt-names "msi0"). They go out before the driver starts, so no message is
//   lost before the line is attached. The handler's one store acknowledges status bits it has read (thor_wcn_msi_ack_ok).
//   Undo: handler closed, line masked and handler drained, receiver off, then the bus masters and the rest.
#define THOR_WCN_MSI_ADDR 0x10000000u        // first page of the endpoint's own buffer (ThorWifiStream.h kThorWifiIova)
#define THOR_WCN_MSI_LO 0x820u
#define THOR_WCN_MSI_HI 0x824u
#define THOR_WCN_MSI_EN 0x828u
#define THOR_WCN_MSI_MASK 0x82cu
#define THOR_WCN_MSI_STATUS 0x830u
#define THOR_WCN_MSI_VECTORS 0xffffu         // the driver takes 16
#define THOR_WCN_MSI_INTID (32u + 141u)
#define THOR_WCN_MSI_EMPTY 64u               // more interrupts in a row without a status bit: mask, poll
#define THOR_WCN_MSI_RATE 20000u             // more interrupts in one second: mask, poll
#define THOR_WCN_MSI_RUN_MS 10000u           // wait for the driver to run before the line is attached
#define THOR_WCN_MSI_DRAIN_MS 100u
static const thor_wcn_step thor_wcn_up6[] THOR_WCN_CONST = {
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x004, 0, 4},
    {THOR_WCN_W_CFG, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 0x004, 0, 4},
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, THOR_WCN_MSI_LO, ~0u, THOR_WCN_MSI_ADDR},
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, THOR_WCN_MSI_HI, ~0u, 0},
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, THOR_WCN_MSI_MASK, ~0u, 0},
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, THOR_WCN_MSI_EN, ~0u, THOR_WCN_MSI_VECTORS},
};
static const thor_wcn_step thor_wcn_down6[] THOR_WCN_CONST = {
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_MSI_ON, 1, THOR_WCN_MSI_EN, ~0u, 0},
    {THOR_WCN_W_CFG, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_EP_MASTER, 1, 0x004, 4, 0},
    {THOR_WCN_W_DBI, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_RP_MASTER, 1, 0x004, 4, 0},
    {THOR_WCN_W_T94, 6, THOR_WCN_NOSV, THOR_WCN_NOSV, THOR_WCN_S_RP_MASTER, 1, 4, 2, 0},
};
#define THOR_WCN_D_PERST (THOR_WCN_NUP + 3u) // after the bus masters, only once the driver is parked
#define THOR_WCN_D5 (THOR_WCN_NUP + 4u)      // where level 5's undo begins
#define THOR_WCN_FW_S 120u                   // wait for the firmware files
#define THOR_WCN_RAILS_S 10u                 // supplies read this often while the driver is up
#define THOR_WCN_LOST_S 5u                   // the endpoint may not answer for less than this: the driver resets the chip while it starts
#define THOR_WCN_PARK_MS 40000u              // the driver thread's longest wait of its own is 30 s (sheng_wifi_net_start)
#define THOR_WCN_D4 (THOR_WCN_D5 + THOR_WCN_NDOWN5)   // where level 4's undo begins
#define THOR_WCN_D3 (THOR_WCN_D4 + THOR_WCN_NDOWN4)    // level 3's
#define THOR_WCN_D_RESET (THOR_WCN_D4 + 7u) // the first reset store of the undo
#define THOR_WCN_NPHY 109u
#define THOR_WCN_COUNT(a) (sizeof(a) / sizeof((a)[0]))
static_assert(THOR_WCN_COUNT(wifi_phy::kSerdes) + 2u * THOR_WCN_COUNT(wifi_phy::kTx) + 2u * THOR_WCN_COUNT(wifi_phy::kRx) + THOR_WCN_COUNT(wifi_phy::kPcs) +
              THOR_WCN_COUNT(wifi_phy::kPcsMisc) == THOR_WCN_NPHY && THOR_WCN_COUNT(thor_wcn_up4a) == THOR_WCN_S_PHY_TAB - THOR_WCN_NUP3 &&
              THOR_WCN_COUNT(thor_wcn_up4b) == THOR_WCN_NUP4 - THOR_WCN_S_PIPE_PHY && THOR_WCN_COUNT(thor_wcn_down4) == THOR_WCN_NDOWN4, "level 4 lists");
static_assert(THOR_WCN_COUNT(thor_wcn_up5) == THOR_WCN_NUP5 - THOR_WCN_S_BYPASS && THOR_WCN_COUNT(thor_wcn_down5) == THOR_WCN_NDOWN5, "level 5 lists");
static_assert(THOR_WCN_COUNT(thor_wcn_up6) == THOR_WCN_NUP - THOR_WCN_NUP5 && THOR_WCN_COUNT(thor_wcn_down6) == THOR_WCN_D5 - THOR_WCN_NUP, "level 6 lists");
// PHY table entry k: serdes, then tx and rx with each value for lane 1 and lane 2, pcs, pcs_misc.
static inline wifi_phy::Init thor_wcn_phy_at(unsigned k) {
    using namespace wifi_phy;
    if (k < THOR_WCN_COUNT(kSerdes)) return kSerdes[k];
    k -= THOR_WCN_COUNT(kSerdes);
    if (k < 2u * THOR_WCN_COUNT(kTx)) {Init e = kTx[k / 2u]; if (k & 1u) e.offset = static_cast<uint16_t>(e.offset + kTx2); return e;}
    k -= 2u * THOR_WCN_COUNT(kTx);
    if (k < 2u * THOR_WCN_COUNT(kRx)) {Init e = kRx[k / 2u]; if (k & 1u) e.offset = static_cast<uint16_t>(e.offset + kRx2); return e;}
    k -= 2u * THOR_WCN_COUNT(kRx);
    if (k < THOR_WCN_COUNT(kPcs)) return kPcs[k];
    k -= THOR_WCN_COUNT(kPcs);
    return kPcsMisc[k < THOR_WCN_COUNT(kPcsMisc) ? k : 0u];
}
static inline bool thor_wcn_phy_listed(uint32_t off) {
    for (unsigned k = 0; k < THOR_WCN_NPHY; ++k) if (thor_wcn_phy_at(k).offset == off) return true;
    return false;
}
#define THOR_WCN_ID_ROOT 0x011317cbu         // Armada, 2026-12-21: 17cb:0113 and 17cb:1107
#define THOR_WCN_ID_EP 0x110717cbu
#define THOR_WCN_DEBUG0 0x728u               // low six bits: LTSSM state, 0x11 L0
#define THOR_WCN_DEBUG1 0x72cu               // bit 4: link up
#define THOR_WCN_LINK_MS 1000u
#define THOR_WCN_HOLD5_S 10u                 // stream, link and endpoint kept this long
#define THOR_WCN_FSR_FAULT 0xc00001feu       // context fault bits; 0x600 is the format field (ThorWifiStream.h)
#define THOR_WCN_PHY_US 10000u
#define THOR_WCN_NREGS (THOR_WCN_D3 + THOR_WCN_NDOWN3)
static_assert(sizeof thor_wcn_up3 / sizeof thor_wcn_up3[0] == THOR_WCN_NUP3 && sizeof thor_wcn_down3 / sizeof thor_wcn_down3[0] == THOR_WCN_NDOWN3, "step lists");
// Step i of the whole list: up steps in order, then the undo in order. i < THOR_WCN_NREGS.
static inline thor_wcn_step thor_wcn_reg_at(unsigned i) {
    if (i < THOR_WCN_NUP3) return thor_wcn_up3[i];
    if (i < THOR_WCN_S_PHY_TAB) return thor_wcn_up4a[i - THOR_WCN_NUP3];
    if (i < THOR_WCN_S_PIPE_PHY) {
        const wifi_phy::Init e = thor_wcn_phy_at(i - THOR_WCN_S_PHY_TAB);
        return {THOR_WCN_W_PHY, 4, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 2, e.offset, ~0u, e.value};
    }
    if (i < THOR_WCN_NUP4) return thor_wcn_up4b[i - THOR_WCN_S_PIPE_PHY];
    if (i < THOR_WCN_S_BYPASS) {
        const uint32_t k = i - THOR_WCN_S_SID;
        return {THOR_WCN_W_SID, 5, THOR_WCN_NOSV, THOR_WCN_NOSV, -1, 1, 4u * k, ~0u, k == THOR_WCN_SID_ENTRY ? THOR_WCN_SID_VALUE : 0u};
    }
    if (i < THOR_WCN_NUP5) return thor_wcn_up5[i - THOR_WCN_S_BYPASS];
    if (i < THOR_WCN_NUP) return thor_wcn_up6[i - THOR_WCN_NUP5];
    if (i < THOR_WCN_D5) return thor_wcn_down6[i - THOR_WCN_NUP];
    if (i < THOR_WCN_D4) return thor_wcn_down5[i - THOR_WCN_D5];
    if (i < THOR_WCN_D3) return thor_wcn_down4[i - THOR_WCN_D4];
    return thor_wcn_down3[i - THOR_WCN_D3];
}
// The bits of the shared vote registers that belong to PCIe0.
static inline uint32_t thor_wcn_shared_own(uint32_t off) {
    return off == THOR_WCN_V_V8 ? THOR_WCN_OWN_V8 : off == THOR_WCN_V_V0 ? THOR_WCN_OWN_V0 : off == THOR_WCN_V_COLLAPSE ? THOR_WCN_OWN_COLLAPSE : 0u;
}
// The independent rule for one register store, whatever the lists say: which bits may change. All other registers: none.
static inline uint32_t thor_wcn_reg_bits(unsigned win, uint32_t off) {
    switch (win) {
    case THOR_WCN_W_VOTE: return thor_wcn_shared_own(off);
    case THOR_WCN_W_PCIE:
        if (off == 0x05cu || off == 0x078u) return ~0u;                      // RCG CFG, PCIe0's own
        return off == 0x000u || off == 0x058u || off == 0x074u ? 1u : off == 0x070u ? 3u : 0u;
    case THOR_WCN_W_PHYCC: return off == 0x01cu ? 1u : 0u;
    case THOR_WCN_W_TCSR: return off == 0x100u ? 1u : 0u;
    case THOR_WCN_W_T80: case THOR_WCN_W_T94: return off == 0u ? THOR_WCN_PIN_CTL : off == 4u ? 2u : 0u;
    case THOR_WCN_W_T95: return off == 0u ? THOR_WCN_PIN_CTL : 0u;
    case THOR_WCN_W_PARF:
        switch (off) {
        case 0x000u: return 1u << 29;
        case 0x020u: return 1u << 5;
        case 0x040u: return 1u;
        case 0x174u: return 1u << 4;
        case 0x1a8u: return 1u << 31;
        case 0x1b0u: return 1u << 8;
        case 0x350u: case 0x354u: case 0x358u: case 0x35cu: case 0x634u: case 0x638u: case 0x1000u: return ~0u;
        default: return 0u;
        }
    case THOR_WCN_W_PHY: return off == 0x200u ? 1u : off == 0x240u || off == 0x244u ? 3u : thor_wcn_phy_listed(off) ? ~0u : 0u;
    case THOR_WCN_W_DBI: return off == 0x018u ? 0xffffffu : off == 0x004u ? 6u : off == 0x020u || (off >= THOR_WCN_MSI_LO && off <= THOR_WCN_MSI_MASK) ? ~0u : 0u;
    case THOR_WCN_W_ATU: return (off & ~0x200u) <= 0x020u && (off & ~0x200u) != 0x01cu ? ~0u : 0u;      // regions 0 and 1
    case THOR_WCN_W_CFG: return off == 0x010u || off == 0x014u ? ~0u : off == 0x004u ? 6u : 0u;
    case THOR_WCN_W_SID: return off < 0x400u ? ~0u : off == THOR_WCN_SID_BYPASS ? 1u : 0u;
    default: return 0u;
    }
}
// ThorBtm's setup is over: never asked for, stopped with an error, or past its last vote store (state 3 up; mode 1 ends at 2 without one).
static inline bool thor_wcn_btm_over(uint32_t state, uint32_t mode) {
    const int32_t s = static_cast<int32_t>(state);
    return s < 0 || s >= 3 || (s == 0 && !mode) || (s == 2 && mode == 1u);
}
#define THOR_WCN_BTM_MS 10000u
#define THOR_WCN_GDSC_US 1000u
#define THOR_WCN_RCG_US 10000u
#define THOR_WCN_BRANCH_US 1000u
#define THOR_WCN_HOLD3_MS 1000u              // clocks on; ThorBtm must go on reading frames meanwhile
#define THOR_WCN_NBRANCH 10u
#define THOR_WCN_BRANCH_PIPE 4u              // runs only once the PHY drives it
struct thor_wcn_branch {uint8_t win; uint16_t off;};
static const thor_wcn_branch thor_wcn_branches[THOR_WCN_NBRANCH] THOR_WCN_CONST = {
    {THOR_WCN_W_PCIE, 0x020}, {THOR_WCN_W_PCIE, 0x02c}, {THOR_WCN_W_PCIE, 0x038}, {THOR_WCN_W_PCIE, 0x03c}, {THOR_WCN_W_PCIE, 0x048}, {THOR_WCN_W_PCIE, 0x01c},
    {THOR_WCN_W_NOC, 0x030}, {THOR_WCN_W_NOC, 0x03c}, {THOR_WCN_W_NOC, 0x04c}, {THOR_WCN_W_PCIE, 0x054},
};

// ---- State of one run (on the thread's stack) ----
struct thor_wcn_win {void *map; uintptr_t va;};
struct thor_wcn_irq;
struct thor_wcn_up {
    volatile uint32_t *w;                    // the record
    unsigned level, set;
    thor_wcn_win win[THOR_WCN_NWIN];
    QcomRscLayout layout;
    uint32_t addr[THOR_WCN_NRES], bcm;
    bool addrs;                              // the four addresses were looked up by name and passed thor_wcn_addrs_ok
    unsigned next;                           // vote list position
    uint32_t sent;                           // votes whose trigger was stored
    bool open;                               // a request is open: RSC stores are admitted for it only
    uint32_t reqAddr, reqData;
    unsigned up, down;                       // register steps: up steps taken so far; next position in the undo (0: not begun)
    int cur;                                 // the open step + 1; 0 none
    bool pcie;                               // the PCIe0 branches were seen running: PARF may be accessed while the GDSCs read on
    bool phy, link, bar;                     // the PHY was seen ready: DBI and iATU; the link was seen up: configuration space; BAR0 is set
    uint32_t saved[THOR_WCN_NSAVE];
    uint32_t cap, msi;                       // level 6: the endpoint's PCI Express and MSI capabilities
    uint32_t msi64;                          // 1: the MSI capability has the 64-bit layout: data at +0xc; else data at +8 and the vector mask at +0xc
    thor_wcn_irq *irq;                       // the interrupt handler's context, once the line was attached
    bool drv, started;                       // the driver may store to the configuration space (atomic: two threads); its thread was started
};
// Context of the interrupt handler. On the heap and never freed once attached: ArmCpu can mask a line but not detach its handler, and u lives on the
// thread's stack. The handler uses u only while open is set and busy counts it.
struct thor_wcn_irq {
    const thor_wcn_up *u;
    uint64_t second;                         // the second peak and rate count in
    uint32_t open, busy, why, n, bits, empty, run, rate, peak;     // run: empty ones in a row
};
// The driver's own configuration stores (nw_pci.c, ath12k pci.c), whole words: read request size, ASPM control, MSI address, data, vector count and
// enable. The MSI address can only be the first page of the endpoint's own buffer. Status halves are written 0 (write-one-to-clear).
static inline bool thor_wcn_cfg_ok(const thor_wcn_up *u, uint32_t off, uint32_t live, uint32_t value) {
    const uint32_t diff = live ^ value;
    if (!u->cap || !u->msi) return false;
    if (off == u->cap + 0x08u) return !(value >> 16) && !(diff & 0x8fffu);
    if (off == u->cap + 0x10u) return !(value >> 16) && !(diff & 0xfffcu);
    if (off == u->msi) return !(diff & ~0x00710000u);
    if (off == u->msi + 0x04u) return value == THOR_WCN_MSI_ADDR;
    return (off == u->msi + 0x08u || (u->msi64 && off == u->msi + 0x0cu)) && !value;
}
// The interrupt handler's one store: status bits that are set now, of the driver's vectors, while the receiver is on and no undo has begun.
static inline bool thor_wcn_msi_ack_ok(const thor_wcn_up *u, uint32_t live, uint32_t value) {
    return u->up > THOR_WCN_S_MSI_ON && !u->down && value && !(value & ~(live & THOR_WCN_MSI_VECTORS));
}
static inline bool thor_wcn_reg_due(const thor_wcn_up *u, unsigned i) {
    return i >= THOR_WCN_NUP && i < THOR_WCN_NREGS && thor_wcn_reg_at(i).need < static_cast<int>(u->up);
}
// No register undo is outstanding: only then may S2G and S5G go off.
static inline bool thor_wcn_regs_down(const thor_wcn_up *u) {
    for (unsigned i = u->down > THOR_WCN_NUP ? u->down : static_cast<unsigned>(THOR_WCN_NUP); i < THOR_WCN_NREGS; ++i) if (thor_wcn_reg_due(u, i)) return false;
    return !u->pcie;
}
// May register step i go now? Up steps strictly in order, while all votes are held, and never after an undo began. Undo steps as the votes'.
// The clocks stay on while PCIe windows are open.
static inline bool thor_wcn_reg_take(thor_wcn_up *u, unsigned i) {
    if (i >= THOR_WCN_NREGS || thor_wcn_reg_at(i).level > u->level || u->next != THOR_WCN_NVOTE_UP) return false;
    if (i < THOR_WCN_NUP) {if (i != u->up || u->down) return false; ++u->up; return true;}
    if (i < u->down || !thor_wcn_reg_due(u, i) || ((thor_wcn_reg_at(i).level == 3u || i >= THOR_WCN_D_RESET) && u->pcie)) return false;
    for (unsigned j = u->down > THOR_WCN_NUP ? u->down : static_cast<unsigned>(THOR_WCN_NUP); j < i; ++j) if (thor_wcn_reg_due(u, j)) return false;
    u->down = i + 1u;
    return true;
}
static inline uint32_t thor_wcn_reg_set(const thor_wcn_up *u, const thor_wcn_step &e) {return e.set | (e.back < THOR_WCN_NSAVE ? u->saved[e.back] & e.clear : 0u);}
// May vote i go out now? Up votes strictly in order. An undo vote only when the enable it undoes was sent, and no earlier undo vote that is
// due may be passed over.
static inline bool thor_wcn_vote_due(const thor_wcn_up *u, unsigned i) {return thor_wcn_votes[i].needs >= 0 && ((u->sent >> thor_wcn_votes[i].needs) & 1u);}
static inline bool thor_wcn_vote_take(thor_wcn_up *u, unsigned i, uint32_t address, uint32_t data) {
    if (u->level < 2u || !u->addrs || i >= THOR_WCN_NVOTE || i < u->next) return false;
    if (address != u->addr[thor_wcn_votes[i].res] + thor_wcn_votes[i].off || data != thor_wcn_vote_data(i, u->set, u->bcm)) return false;
    if (!thor_wcn_request_ok(u->addr, u->bcm, address, data)) return false;
    if (i < THOR_WCN_NVOTE_UP) {if (i != u->next) return false;}
    else {
        if (!thor_wcn_vote_due(u, i) || !thor_wcn_regs_down(u)) return false;
        for (unsigned j = u->next > THOR_WCN_NVOTE_UP ? u->next : THOR_WCN_NVOTE_UP; j < i; ++j) if (thor_wcn_vote_due(u, j)) return false;
    }
    u->next = i + 1u;
    return true;
}
#endif
