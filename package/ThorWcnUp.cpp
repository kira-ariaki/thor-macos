// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor WCN7850 bring-up, levels 2 and up. ThorWcnUp.h has the windows, the ordered lists and the guards; ThorWcn.cpp decides whether this
// runs at all (level 1 passed in this boot, timed reset active) and calls thor_wcn_up_run once from its thread. Nothing here is static data:
// the state is on the thread's stack, the log words are in ThorWcn.cpp's record.
//   Every device store is thor_wcn_up_store or, for the shared GCC vote registers, thor_wcn_up_shared, both after thor_wcn_up_guard. Every
//   device read is thor_wcn_up_read, which refuses the PCIe windows unless both GDSCs read on. Every window comes from
//   mapWindow, by index into thor_wcn_windows. Every record word is written by thor_wcn_up_note.
//   A failure at any point goes to the undo, which runs every step that is due and does not stop at one that fails.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <string.h>
#ifndef THOR_WCN_CONST
#define THOR_WCN_CONST __attribute__((section("__DATA_CONST,__const")))
#endif
#include "ThorWcnUp.h"
#include "ThorBtm.h"     // TB_STATE, TB_MODE, TB_FRAMES
#ifndef THOR_WCN_WEAK
#define THOR_WCN_WEAK __attribute__((weak_import))
#endif
#ifndef THOR_WCN_POKE   // the host tests' model records every access
#define THOR_WCN_POKE(va, value) do {*reinterpret_cast<volatile uint32_t *>(va) = (value); __asm__ volatile("dsb sy" ::: "memory");} while (0)
#define THOR_WCN_PEEK(va) (*reinterpret_cast<const volatile uint32_t *>(va))
#endif

extern "C" {
// The owner lock of TCS 2 (Sm8550Gcc.c; also taken by ThorInputProbe, ThorBpwr, ThermalProbe). Strong: always in this image.
bool sm8550_apps_smmu_lock(void);
void sm8550_apps_smmu_unlock(void);
bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set);   // Sm8550Gcc.c: read-modify-write under the GCC lock, read back
extern volatile uint32_t native_thor_btm[THOR_BTM_WORDS];                          // ThorBtm.cpp, read only here
int thor_wcn_rails(uint32_t *out);           // ThorWcn.cpp: S4E S4G S6G S2G S5G through level 1's read list, thor_wcn_rail_word each
// NativeUfs.cpp: 1 when stream 0x1401 stands and the four values are level 4's; reads of the stream's fault registers. Weak as in WifiProbe.cpp.
int native_ufs_thor_wifi_grant(uint32_t step, uint32_t root, uint32_t endpoint, uint32_t debug0) THOR_WCN_WEAK;
int native_ufs_extra_fault(uint32_t *out) THOR_WCN_WEAK;
// WifiProbe.cpp, level 6.
int sheng_wifi_thor_prepare(void);           // 0: DMA window and firmware files are there
int sheng_wifi_thor_start(void *ctx, uintptr_t bar, uint32_t bytes);     // ctx goes back into thor_wcn_cfg_read and _write
void sheng_wifi_thor_stop(void);
uint32_t sheng_wifi_thor_state(void);
void sheng_wifi_thor_irq(uint32_t vectors);  // vectors that were signalled; 0: none will be any more, the driver polls
int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context, uint32_t *readback, uint64_t *router);   // ArmCpu.cpp
int armcpu_spi_mask(uint32_t intid, bool masked);
void thor_wcn_msi_irq(void *context);
int thor_wcn_sleep_clock(volatile uint32_t *w);     // ThorWcnClk.cpp (w32k=1): 0 on, else THOR_WCN_CW_*
uint32_t thor_wcn_cfg_read(const void *ctx, uint32_t off);
int thor_wcn_cfg_write(void *ctx, uint32_t off, uint32_t value);
int thor_wcn_up_run(volatile uint32_t *w, unsigned level, unsigned set);
bool thor_wcn_up_guard(const thor_wcn_up *u, unsigned win, uint32_t off, uint32_t value);
bool thor_wcn_up_store(const thor_wcn_up *u, unsigned win, uint32_t off, uint32_t value);
uint32_t thor_wcn_up_read(const thor_wcn_up *u, unsigned win, uint32_t off);
bool thor_wcn_up_shared(const thor_wcn_up *u, uint32_t off, uint32_t clear, uint32_t set);
bool thor_wcn_pcie_open(const thor_wcn_up *u, unsigned win);
void thor_wcn_up_note(volatile uint32_t *w, unsigned i, uint32_t value);
void thor_wcn_up_lend(volatile uint32_t *w);
bool thor_wcn_up_recall(volatile uint32_t *w);
}

extern "C" __attribute__((noinline)) void thor_wcn_up_note(volatile uint32_t *w, unsigned i, uint32_t value) {if (i < TW_WORDS) w[i] = value;}
// The loan to Bluetooth (ThorWcn.h). recall: false when it was not given back in time.
extern "C" __attribute__((noinline)) void thor_wcn_up_lend(volatile uint32_t *w) {__atomic_store_n(&w[TWB_LOAN], static_cast<uint32_t>(THOR_WCN_LOAN_OPEN), __ATOMIC_RELEASE);}
extern "C" __attribute__((noinline)) bool thor_wcn_up_recall(volatile uint32_t *w) {
    if (__atomic_load_n(&w[TWB_LOAN], __ATOMIC_ACQUIRE) == THOR_WCN_LOAN_CLOSED) return true;
    for (unsigned ms = 0; !thor_wcn_loan_close(&w[TWB_LOAN]); ms += 20u) {
        if (ms >= THOR_WCN_LOAN_MS) return false;
        IOSleep(20);
    }
    return true;
}

// A PCIe window may be accessed: the branches were seen running and both GDSCs read on now; root port and iATU: the PHY was seen ready;
// configuration space: the link was seen up and is up now; BAR0: the same, and it was set.
extern "C" __attribute__((noinline)) bool thor_wcn_pcie_open(const thor_wcn_up *u, unsigned win) {
    if (win >= THOR_WCN_W_DBI && win <= THOR_WCN_W_BAR && !u->phy) return false;
    if (win == THOR_WCN_W_BAR && !u->bar) return false;
    if ((win == THOR_WCN_W_CFG || win == THOR_WCN_W_BAR) && (!u->link || !(thor_wcn_up_read(u, THOR_WCN_W_DBI, THOR_WCN_DEBUG1) & (1u << 4)))) return false;
    if (!u->pcie || !u->win[THOR_WCN_W_PCIE].va || !u->win[THOR_WCN_W_PHYCC].va) return false;
    return (thor_wcn_up_read(u, THOR_WCN_W_PCIE, THOR_WCN_GDSC) & thor_wcn_up_read(u, THOR_WCN_W_PHYCC, THOR_WCN_PHY_GDSC) & THOR_WCN_ON) != 0;
}
// The guard of every device store: the window is mapped and writable at this level, the offset inside it, and the store is the open request's
// or exactly the open register step's, changing no bit that thor_wcn_reg_bits does not give to PCIe0.
extern "C" __attribute__((noinline)) bool thor_wcn_up_guard(const thor_wcn_up *u, unsigned win, uint32_t off, uint32_t value) {
    if (win >= THOR_WCN_NWIN || !u->win[win].va || !thor_wcn_windows[win].rw || thor_wcn_windows[win].rw > u->level) return false;
    if ((off & 3u) || off >= thor_wcn_windows[win].bytes) return false;
    if (win != THOR_WCN_W_RSC) {
        if (thor_wcn_win_pcie(win) && !thor_wcn_pcie_open(u, win)) return false;
        const uint32_t live = thor_wcn_up_read(u, win, off);
        if (win == THOR_WCN_W_DBI && off == THOR_WCN_MSI_STATUS) return thor_wcn_msi_ack_ok(u, live, value);
        if (u->cur <= 0) return win == THOR_WCN_W_CFG && u->level >= 6u && __atomic_load_n(&u->drv, __ATOMIC_ACQUIRE) && thor_wcn_cfg_ok(u, off, live, value);
        if (u->level < 6u && (win == THOR_WCN_W_DBI || win == THOR_WCN_W_CFG) && off == 4u && (value & 4u)) return false;     // no bus master below level 6
        const thor_wcn_step e = thor_wcn_reg_at(static_cast<unsigned>(u->cur) - 1u);
        return e.win == win && e.off == off && value == ((live & ~e.clear) | thor_wcn_reg_set(u, e)) && !((live ^ value) & ~thor_wcn_reg_bits(win, off));
    }
    return u->open && u->addrs && thor_wcn_request_ok(u->addr, u->bcm, u->reqAddr, u->reqData) &&
           thor_wcn_rsc_store_ok(&u->layout, off, value, u->reqAddr, u->reqData);
}
// The only device store in this file; the shared vote registers go through thor_wcn_up_shared.
extern "C" __attribute__((noinline)) bool thor_wcn_up_store(const thor_wcn_up *u, unsigned win, uint32_t off, uint32_t value) {
    if (win == THOR_WCN_W_VOTE || !thor_wcn_up_guard(u, win, off, value)) return false;
    THOR_WCN_POKE(u->win[win].va + off, value);
    return true;
}
extern "C" __attribute__((noinline)) uint32_t thor_wcn_up_read(const thor_wcn_up *u, unsigned win, uint32_t off) {
    if (win >= THOR_WCN_NWIN || !u->win[win].va || (off & 3u) || off >= thor_wcn_windows[win].bytes) return ~0u;
    if (thor_wcn_win_pcie(win) && !thor_wcn_pcie_open(u, win)) return ~0u;
    return THOR_WCN_PEEK(u->win[win].va + off);
}
// 0x52000, 0x52008, 0x52020: only PCIe0's own bits, under the lock the other users take. True when they read back.
extern "C" __attribute__((noinline)) bool thor_wcn_up_shared(const thor_wcn_up *u, uint32_t off, uint32_t clear, uint32_t set) {
    if ((clear | set) & ~thor_wcn_shared_own(off)) return false;
    // Another user may change its own bits between the two reads of one comparison: look again, four times at most.
    for (unsigned n = 0; n < 4u; ++n)
        if (thor_wcn_up_guard(u, THOR_WCN_W_VOTE, off, (thor_wcn_up_read(u, THOR_WCN_W_VOTE, off) & ~clear) | set))
            return sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(u->win[THOR_WCN_W_VOTE].va + off), clear, set);
    return false;
}

// The endpoint's configuration space for the driver, whole words: all ones and refused once the driver is to stop, or without the link.
extern "C" __attribute__((noinline)) uint32_t thor_wcn_cfg_read(const void *ctx, uint32_t off) {
    const thor_wcn_up *const u = static_cast<const thor_wcn_up *>(ctx);
    return u && __atomic_load_n(&u->drv, __ATOMIC_ACQUIRE) ? thor_wcn_up_read(u, THOR_WCN_W_CFG, off) : ~0u;
}
extern "C" __attribute__((noinline)) int thor_wcn_cfg_write(void *ctx, uint32_t off, uint32_t value) {
    const thor_wcn_up *const u = static_cast<const thor_wcn_up *>(ctx);
    if (!u) return 0;
    const bool ok = thor_wcn_up_store(u, THOR_WCN_W_CFG, off, value);
    thor_wcn_up_note(u->w, ok ? TWD_CFGW : TWD_CFGREF, u->w[ok ? TWD_CFGW : TWD_CFGREF] + 1u);
    if (!ok) thor_wcn_up_note(u->w, TWD_CFGAT, off);
    return ok ? 1 : 0;
}

// ---- The endpoint's MSIs (wmsi=1) ----
// One interrupt: which vectors, acknowledge them, wake the driver. Returns why the line must stay masked from now on (THOR_WCN_MW_*), 0 to go on.
// The power domain is checked in GCC before the first root port access; with the link down only its state word is read.
static __attribute__((noinline)) uint32_t msiTake(thor_wcn_irq *c) {
    const thor_wcn_up *const u = c->u;
    const uint32_t debug1 = thor_wcn_up_read(u, THOR_WCN_W_DBI, THOR_WCN_DEBUG1);
    if (debug1 == ~0u || !(debug1 & (1u << 4))) return THOR_WCN_MW_LINK;
    const uint32_t raw = thor_wcn_up_read(u, THOR_WCN_W_DBI, THOR_WCN_MSI_STATUS);
    if (raw == ~0u) return THOR_WCN_MW_LINK;
    const uint32_t status = raw & THOR_WCN_MSI_VECTORS;
    if (status && !thor_wcn_up_store(u, THOR_WCN_W_DBI, THOR_WCN_MSI_STATUS, status)) return THOR_WCN_MW_ACK;   // the line falls before the end of interrupt
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    if (ns / 1000000000ull != c->second) {c->second = ns / 1000000000ull; c->rate = 0;}
    c->n = c->n + 1u; c->rate = c->rate + 1u; c->bits = c->bits | status;
    if (c->rate > c->peak) c->peak = c->rate;
    c->run = status ? 0u : c->run + 1u;
    if (status) sheng_wifi_thor_irq(status);
    else c->empty = c->empty + 1u;
    return c->run > THOR_WCN_MSI_EMPTY ? THOR_WCN_MW_EMPTY : c->rate > THOR_WCN_MSI_RATE ? THOR_WCN_MW_RATE : THOR_WCN_MW_NONE;
}
// Interrupt context. Closed: no device access, and the line is masked here, or a level that stays high would keep the closing thread off its CPU.
extern "C" __attribute__((noinline)) void thor_wcn_msi_irq(void *context) {
    thor_wcn_irq *const c = static_cast<thor_wcn_irq *>(context);
    __atomic_fetch_add(&c->busy, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&c->open, __ATOMIC_SEQ_CST)) {
        const uint32_t why = msiTake(c);
        if (why) {
            __atomic_store_n(&c->open, 0u, __ATOMIC_SEQ_CST);
            armcpu_spi_mask(THOR_WCN_MSI_INTID, true);
            __atomic_store_n(&c->why, why, __ATOMIC_RELEASE);
            sheng_wifi_thor_irq(0);
        }
    } else armcpu_spi_mask(THOR_WCN_MSI_INTID, true);
    __atomic_fetch_sub(&c->busy, 1u, __ATOMIC_SEQ_CST);
}

namespace {
static_assert(THOR_WCN_TCS == 2u && THOR_WCN_NVOTE_UP + 2u == THOR_WCN_NVOTE, "TCS 2 only; two off votes");
uint64_t nowUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t nowMs() {return static_cast<uint32_t>(nowUs() / 1000ull);}
void note(thor_wcn_up &u, unsigned i, uint32_t v) {thor_wcn_up_note(u.w, i, v);}
void flag(thor_wcn_up &u, uint32_t f) {note(u, TWU_FL, u.w[TWU_FL] | f);}
// The first failure; always false.
bool fail(thor_wcn_up &u, unsigned level, unsigned code, unsigned at) {
    if (!u.w[TWU_FAIL]) {note(u, TWU_FAIL, level << 8 | code); note(u, TWU_AT, at);}
    return false;
}
bool st(thor_wcn_up &u, unsigned win, uint32_t off, uint32_t value) {
    if (thor_wcn_up_store(&u, win, off, value)) {note(u, TWU_STORES, u.w[TWU_STORES] + 1u); return true;}
    note(u, TWU_REF, u.w[TWU_REF] + 1u); note(u, TWU_REFAT, win << 16 | (off & 0xffffu));
    return false;
}

// One window by index, uncached, read-only unless the table says otherwise. The one withRange of this file.
__attribute__((noinline)) bool mapWindow(thor_wcn_up &u, unsigned win) {
    if (win >= THOR_WCN_NWIN || u.win[win].va || thor_wcn_windows[win].level > u.level) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(thor_wcn_windows[win].phys, thor_wcn_windows[win].bytes);
    if (!memory) return false;
    IOMemoryMap *map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (thor_wcn_windows[win].rw && thor_wcn_windows[win].rw <= u.level ? 0 : kIOMapReadOnly));
    memory->release();
    u.win[win].map = map;
    u.win[win].va = map ? static_cast<uintptr_t>(map->getVirtualAddress()) : 0;
    return u.win[win].va != 0;
}
__attribute__((noinline)) void releaseWindow(thor_wcn_up &u, unsigned win) {
    if (u.win[win].map) static_cast<IOMemoryMap *>(u.win[win].map)->release();
    u.win[win].map = nullptr; u.win[win].va = 0;
}

// ---- Level 2 ----
__attribute__((noinline)) void copyDb(const thor_wcn_up *u, uint8_t *to) {
    for (uint32_t i = 0; i < THOR_WCN_DB_BYTES; i += 4) {const uint32_t v = thor_wcn_up_read(u, THOR_WCN_W_DB, i); memcpy(to + i, &v, 4);}
}
// The four addresses, by name, from a copy of the database; they must be what level 1 logged.
bool lookup(thor_wcn_up &u) {
    struct Copy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(THOR_WCN_DB_BYTES)); ~Copy() {if (bytes) IOFreeData(bytes, THOR_WCN_DB_BYTES);}} copy;
    if (!copy.bytes || !mapWindow(u, THOR_WCN_W_DB)) return fail(u, 2, THOR_WCN_E_MAP, THOR_WCN_W_DB);
    copyDb(&u, copy.bytes);
    releaseWindow(u, THOR_WCN_W_DB);
    for (unsigned r = 0; r < THOR_WCN_NRES; ++r) {
        QcomRpmhResource res;
        if (qcom_cmd_db_find(copy.bytes, THOR_WCN_DB_BYTES, thor_wcn_res_name[r], &res)) return fail(u, 2, THOR_WCN_E_DB, r);
        u.addr[r] = res.address;
        note(u, TWU_ADDR + r, res.address);
        if (res.address != u.w[TW_DB_ADDR + r] || !thor_wcn_addr_ok(r, res.address)) return fail(u, 2, THOR_WCN_E_ADDR, r);
        if (r == THOR_WCN_R_SN7) u.bcm = thor_wcn_bcm_word(&res);
    }
    note(u, TWU_BCM, u.bcm);
    if (!u.bcm) return fail(u, 2, THOR_WCN_E_AUX, THOR_WCN_R_SN7);
    if (!thor_wcn_addrs_ok(u.addr)) return fail(u, 2, THOR_WCN_E_ADDR, THOR_WCN_NRES);
    u.addrs = true;
    return true;
}
// Vote i of the list: one command, polled up to 100 ms, then TCS 2 back to idle (ThorBpwr.cpp vote). Returns the request word; 0: nothing sent.
uint32_t request(thor_wcn_up &u, unsigned i) {
    uint32_t address = u.addr[thor_wcn_votes[i].res] + thor_wcn_votes[i].off, data = thor_wcn_vote_data(i, u.set, u.bcm);
    if (!thor_wcn_vote_take(&u, i, address, data)) {note(u, TWU_REF, u.w[TWU_REF] + 1u); note(u, TWU_REFAT, ~i); return 0;}
    struct Lock {bool held = sm8550_apps_smmu_lock(); ~Lock() {if (held) sm8550_apps_smmu_unlock();}} lock;
    if (!lock.held) {flag(u, THOR_WCN_UF_NOLOCK); return 0;}
    const uint32_t base = THOR_WCN_RSC_BLOCK + u.layout.tcs_stride * THOR_WCN_TCS;
    const uint32_t cmdStatus = base + u.layout.cmd_data + 4u, irqStatus = THOR_WCN_RSC_BLOCK + u.layout.irq_status;
    for (unsigned waited = 0; !(thor_wcn_up_read(&u, THOR_WCN_W_RSC, base + u.layout.status) & 1u); waited += 50) {
        if (waited >= THOR_WCN_IDLE_US) {flag(u, THOR_WCN_UF_BUSY); return 0;}
        IODelay(50);
    }
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_active_request(&u.layout, THOR_WCN_TCS, &address, &data, 1, w, 16);
    if (n != 9u) return 0;
    u.reqAddr = address; u.reqData = data; u.open = true;
    uint32_t before = 0;
    bool sent = true;
    for (unsigned k = 0; k < n && sent; ++k) {
        if (k == n - 1u) before = thor_wcn_up_read(&u, THOR_WCN_W_RSC, cmdStatus);
        sent = st(u, THOR_WCN_W_RSC, THOR_WCN_RSC_BLOCK + w[k].offset, w[k].value);
    }
    uint32_t word = sent ? THOR_WCN_RQ_SENT : 0u;
    if (sent) {
        u.sent |= 1u << i;
        bool cleared = !(before & (1u << 16)), irq = false;
        uint32_t status = 0, us = 0;
        const uint64_t t0 = nowUs();
        for (;;) {
            irq = (thor_wcn_up_read(&u, THOR_WCN_W_RSC, irqStatus) & (1u << THOR_WCN_TCS)) != 0;
            status = thor_wcn_up_read(&u, THOR_WCN_W_RSC, cmdStatus);
            us = static_cast<uint32_t>(nowUs() - t0);
            if (!(status & (1u << 16))) cleared = true;
            if (irq || ((status & (1u << 16)) && cleared) || us >= THOR_WCN_POLL_US) break;
            IODelay(50);
        }
        word |= (us / 100u > 0xfffu ? 0xfffu : us / 100u) | (irq ? THOR_WCN_RQ_IRQ : 0u) | (status & (1u << 16) ? THOR_WCN_RQ_COMPL : 0u) |
                (status & (1u << 8) ? THOR_WCN_RQ_ISSUED : 0u) | (cleared ? 0u : THOR_WCN_RQ_STALE);
    }
    const unsigned m = qcom_rpmh_finish(&u.layout, THOR_WCN_TCS, w, 16);
    for (unsigned k = 0; k < m; ++k) st(u, THOR_WCN_W_RSC, THOR_WCN_RSC_BLOCK + w[k].offset, w[k].value);
    u.open = false;
    return word;
}
bool vote(thor_wcn_up &u, unsigned i) {
    const uint32_t word = request(u, i);
    note(u, TWU_REQ + i, word);
    return thor_wcn_acked(word);
}
// Reading stage (0 before, 1 voted, 2 held, 3 undone) of the five SMPS into r and the record.
bool rails(thor_wcn_up &u, unsigned stage, uint32_t *r) {
    const int rc = thor_wcn_rails(r);
    for (unsigned k = 0; k < 5u; ++k) note(u, TWU_RAIL + 5u * stage + k, r[k]);
    return rc == 0;
}
// S4E, S4G, S6G as in the first reading.
bool sharedSame(const thor_wcn_up &u, const uint32_t *r) {
    for (unsigned k = THOR_WCN_S4E; k <= THOR_WCN_S6G; ++k) if (!thor_wcn_rail_same(u.w[TWU_RAIL + k - 1u], r[k - 1u])) return false;
    return true;
}
// WLAN_EN was driven high in this run.
bool wlanWasOn(const thor_wcn_up &u) {return u.up > THOR_WCN_S_WLAN_ON;}
// The shared three while the votes are held: as in the first reading; once WLAN_EN is high, on and inside the DT limits instead.
bool sharedOk(const thor_wcn_up &u, const uint32_t *r) {
    if (!wlanWasOn(u)) return sharedSame(u, r);
    for (unsigned k = THOR_WCN_S4E; k <= THOR_WCN_S6G; ++k) if (!thor_wcn_rail_in(k, r[k - 1u])) return false;
    return true;
}
bool privateOk(const thor_wcn_up &u, const uint32_t *r) {
    return thor_wcn_voted_ok(THOR_WCN_S5G, u.set, r[THOR_WCN_S5G - 1u]) && thor_wcn_voted_ok(THOR_WCN_S2G, u.set, r[THOR_WCN_S2G - 1u]);
}
bool power(thor_wcn_up &u) {
    if (!lookup(u)) return false;
    if (!mapWindow(u, THOR_WCN_W_RSC)) return fail(u, 2, THOR_WCN_E_MAP, THOR_WCN_W_RSC);
    const uint32_t drv = thor_wcn_up_read(&u, THOR_WCN_W_RSC, 0);
    note(u, TWU_DRV, drv);
    u.layout = qcom_rsc_layout(drv);
    uint32_t r[5];
    if (!rails(u, 0, r)) return fail(u, 2, THOR_WCN_E_READ, 0);
    for (unsigned i = 0; i < THOR_WCN_NVOTE_UP; ++i) if (!vote(u, i)) return fail(u, 2, THOR_WCN_E_ACK, i);
    bool read = false, up = false;
    for (unsigned n = 0; n < THOR_WCN_SETTLE_N && !up; ++n) {IOSleep(THOR_WCN_SETTLE_MS); read = rails(u, 1, r); up = read && privateOk(u, r);}
    if (!read) return fail(u, 2, THOR_WCN_E_READ, 1);
    if (!sharedSame(u, r)) return fail(u, 2, THOR_WCN_E_SHARED, 1);
    if (!up) return fail(u, 2, THOR_WCN_E_RAIL, 1);
    IOSleep(THOR_WCN_HOLD_MS);
    if (!rails(u, 2, r)) return fail(u, 2, THOR_WCN_E_READ, 2);
    if (!sharedSame(u, r)) return fail(u, 2, THOR_WCN_E_SHARED, 2);
    if (!privateOk(u, r)) return fail(u, 2, THOR_WCN_E_RAIL, 2);
    if ((r[THOR_WCN_S5G - 1u] & 0xffffu) == thor_wcn_set_mv(u.set, THOR_WCN_S5G) && (r[THOR_WCN_S2G - 1u] & 0xffffu) == thor_wcn_set_mv(u.set, THOR_WCN_S2G))
        flag(u, THOR_WCN_UF_EXACT);
    return true;
}
void powerUndo(thor_wcn_up &u) {
    for (unsigned i = THOR_WCN_NVOTE_UP; i < THOR_WCN_NVOTE; ++i) if (thor_wcn_vote_due(&u, i) && !vote(u, i)) flag(u, THOR_WCN_UF_UNDO);
    if (!u.sent) return;
    // Back to the handoff: S5G and S2G on or off as in the first reading (off, W1), the shared three unchanged.
    uint32_t r[5];
    bool read = false, back = false;
    const bool raised = wlanWasOn(u);        // only then may the shared three need time to come back
    const uint32_t t0 = nowMs();
    for (unsigned n = 0; n < (raised ? THOR_WCN_BACK_N : THOR_WCN_SETTLE_N) && !back; ++n) {
        IOSleep(THOR_WCN_SETTLE_MS);
        read = rails(u, 3, r);
        back = read;
        for (unsigned k = THOR_WCN_S2G; k <= THOR_WCN_S5G; ++k) back = back && !((u.w[TWU_RAIL + k - 1u] ^ r[k - 1u]) & THOR_WCN_RAIL_ON);
        if (raised) back = back && sharedSame(u, r);
    }
    note(u, TWR_BACK, nowMs() - t0);
    if (raised && read) {                    // which of the two did not come back
        back = true;
        for (unsigned k = THOR_WCN_S2G; k <= THOR_WCN_S5G; ++k) back = back && !((u.w[TWU_RAIL + k - 1u] ^ r[k - 1u]) & THOR_WCN_RAIL_ON);
    }
    if (!read) {fail(u, 2, THOR_WCN_E_READ, 3); return;}
    if (!sharedSame(u, r)) {flag(u, THOR_WCN_UF_SHARED); fail(u, 2, THOR_WCN_E_SHARED, 3);}
    if (!back) {flag(u, THOR_WCN_UF_UNDO); fail(u, 2, THOR_WCN_E_RAIL, 3);}
}

// ---- Level 3 ----
// Register step i: read, store through the guard, read back. False: refused, or an own bit does not read back, or a foreign bit is gone.
bool step(thor_wcn_up &u, unsigned i) {
    const thor_wcn_step e = thor_wcn_reg_at(i < THOR_WCN_NREGS ? i : 0u);
    if (!thor_wcn_reg_take(&u, i)) {note(u, TWU_REF, u.w[TWU_REF] + 1u); note(u, TWU_REFAT, e.win << 16 | e.off); return fail(u, e.level, THOR_WCN_E_REFUSED, i);}
    const uint32_t live = thor_wcn_up_read(&u, e.win, e.off);
    if (e.save < THOR_WCN_NSAVE) {u.saved[e.save] = live; note(u, TWK_SAVE + e.save, live);}
    const uint32_t set = thor_wcn_reg_set(&u, e), value = (live & ~e.clear) | set;
    u.cur = static_cast<int>(i) + 1;
    bool ok;
    if (e.win == THOR_WCN_W_VOTE) {
        ok = thor_wcn_up_shared(&u, e.off, e.clear, set);
        if (ok) note(u, TWU_STORES, u.w[TWU_STORES] + 1u);
    } else ok = st(u, e.win, e.off, value);
    u.cur = 0;
    const uint32_t got = thor_wcn_up_read(&u, e.win, e.off);
    if (e.win == THOR_WCN_W_VOTE) {
        const uint32_t lost = live & ~got & ~thor_wcn_shared_own(e.off);
        if (lost) {note(u, TWK_LOST, u.w[TWK_LOST] | lost); return fail(u, e.level, THOR_WCN_E_LOST, i);}
    }
    const bool differs = ((got ^ value) & (e.clear | e.set)) != 0;
    if (!ok || (e.check == 1u && differs)) return fail(u, e.level, THOR_WCN_E_BACK, i);
    if (e.check == 2u && differs) {if (!u.w[TWL_MIS]) note(u, TWL_MISAT, e.win << 16 | e.off); note(u, TWL_MIS, u.w[TWL_MIS] + 1u);}
    return true;
}
bool steps(thor_wcn_up &u, unsigned first, unsigned last) {for (unsigned i = first; i <= last; ++i) if (!step(u, i)) return false; return true;}
// (word & mask) == want within us microseconds.
bool waitFor(const thor_wcn_up &u, unsigned win, uint32_t off, uint32_t mask, uint32_t want, unsigned us) {
    for (unsigned waited = 0;; waited += 10) {
        if ((thor_wcn_up_read(&u, win, off) & mask) == want) return true;
        if (waited >= us) return false;
        IODelay(10);
    }
}
uint32_t halted(const thor_wcn_up &u) {
    uint32_t off = 0;
    for (unsigned i = 0; i < THOR_WCN_NBRANCH; ++i) if (thor_wcn_up_read(&u, thor_wcn_branches[i].win, thor_wcn_branches[i].off) & THOR_WCN_ON) off |= 1u << i;
    return off;
}
void snapshot(thor_wcn_up &u, unsigned stage) {
    const uint32_t s[6] = {thor_wcn_up_read(&u, THOR_WCN_W_VOTE, THOR_WCN_V_V8), thor_wcn_up_read(&u, THOR_WCN_W_VOTE, THOR_WCN_V_V0),
                           thor_wcn_up_read(&u, THOR_WCN_W_VOTE, THOR_WCN_V_COLLAPSE), thor_wcn_up_read(&u, THOR_WCN_W_PCIE, THOR_WCN_GDSC),
                           thor_wcn_up_read(&u, THOR_WCN_W_PHYCC, THOR_WCN_PHY_GDSC), halted(u)};
    for (unsigned k = 0; k < 6u; ++k) note(u, TWK_SNAP + 6u * stage + k, s[k]);
}
// The foreign bits of the first reading are still set in reading stage.
bool foreignKept(thor_wcn_up &u, unsigned stage) {
    static_assert(THOR_WCN_V_V8 == 8u && THOR_WCN_V_V0 == 0u, "order of the first two snapshot words");
    const uint32_t lost = (u.w[TWK_SNAP] & ~u.w[TWK_SNAP + 6u * stage] & ~THOR_WCN_OWN_V8) | (u.w[TWK_SNAP + 1u] & ~u.w[TWK_SNAP + 6u * stage + 1u] & ~THOR_WCN_OWN_V0) |
                          (u.w[TWK_SNAP + 2u] & ~u.w[TWK_SNAP + 6u * stage + 2u] & ~THOR_WCN_OWN_COLLAPSE);
    note(u, TWK_LOST, u.w[TWK_LOST] | lost);
    return !lost;
}
// The supplies once more while the votes are held (reading 2, row Q h). at: 2, or 10 + the second of the hold.
bool stillHeld(thor_wcn_up &u, unsigned level, unsigned at) {
    uint32_t r[5];
    if (!rails(u, 2, r)) return fail(u, level, THOR_WCN_E_READ, at);
    if (at >= 10u) {
        for (unsigned k = 0; k < 5u; ++k) {
            const uint32_t mv = r[k] & 0xffffu;
            if (!u.w[TWR_N] || mv < u.w[TWR_MIN + k]) note(u, TWR_MIN + k, mv);
            if (mv > u.w[TWR_MAX + k]) note(u, TWR_MAX + k, mv);
        }
        note(u, TWR_N, u.w[TWR_N] + 1u);
    }
    if (!sharedOk(u, r)) return fail(u, level, THOR_WCN_E_SHARED, at);
    return privateOk(u, r) || fail(u, level, THOR_WCN_E_RAIL, at);
}
bool clocks(thor_wcn_up &u) {
    unsigned waited = 0;
    for (; !thor_wcn_btm_over(native_thor_btm[TB_STATE], native_thor_btm[TB_MODE]) && waited < THOR_WCN_BTM_MS; waited += 100u) IOSleep(100);
    note(u, TWK_BTM, native_thor_btm[TB_STATE]); note(u, TWK_BTM + 1u, native_thor_btm[TB_MODE]);
    if (!thor_wcn_btm_over(native_thor_btm[TB_STATE], native_thor_btm[TB_MODE])) return fail(u, 3, THOR_WCN_E_BTM, 0);
    for (unsigned win = THOR_WCN_W_VOTE; win <= THOR_WCN_W_TCSR; ++win) if (!mapWindow(u, win)) return fail(u, 3, THOR_WCN_E_MAP, win);
    snapshot(u, 0);
    if (!step(u, THOR_WCN_S_COLLAPSE)) return false;
    const uint64_t t0 = nowUs();
    const bool on = waitFor(u, THOR_WCN_W_PCIE, THOR_WCN_GDSC, THOR_WCN_ON, THOR_WCN_ON, THOR_WCN_GDSC_US) &&
                    waitFor(u, THOR_WCN_W_PHYCC, THOR_WCN_PHY_GDSC, THOR_WCN_ON, THOR_WCN_ON, THOR_WCN_GDSC_US);
    note(u, TWK_US, static_cast<uint32_t>(nowUs() - t0));
    if (!on) return fail(u, 3, THOR_WCN_E_GDSC, THOR_WCN_S_COLLAPSE);
    if (!steps(u, THOR_WCN_S_AUX_CFG, THOR_WCN_S_RCHNG_CMD)) return false;
    if (!waitFor(u, THOR_WCN_W_PCIE, THOR_WCN_RCG_AUX, 1, 0, THOR_WCN_RCG_US)) return fail(u, 3, THOR_WCN_E_RCG, THOR_WCN_S_AUX_CMD);
    if (!waitFor(u, THOR_WCN_W_PCIE, THOR_WCN_RCG_RCHNG, 1, 0, THOR_WCN_RCG_US)) return fail(u, 3, THOR_WCN_E_RCG, THOR_WCN_S_RCHNG_CMD);
    if (!steps(u, THOR_WCN_S_MUX, THOR_WCN_S_TCSR)) return false;
    IODelay(200);
    for (unsigned us = 0; (halted(u) & ~(1u << THOR_WCN_BRANCH_PIPE)) && us < THOR_WCN_BRANCH_US; us += 50u) IODelay(50);
    snapshot(u, 1);
    if (u.w[TWK_SNAP + 6u + 5u] & ~(1u << THOR_WCN_BRANCH_PIPE)) return fail(u, 3, THOR_WCN_E_CLK, THOR_WCN_S_TCSR);
    for (unsigned i = THOR_WCN_S_BCR; i <= THOR_WCN_S_PHYBCR_OFF; ++i) {if (!step(u, i)) return false; IODelay(1000);}
    u.pcie = true;
    if (!mapWindow(u, THOR_WCN_W_PARF)) return fail(u, 3, THOR_WCN_E_MAP, THOR_WCN_W_PARF);
    const uint32_t parf = thor_wcn_up_read(&u, THOR_WCN_W_PARF, THOR_WCN_PARF_LTSSM);
    note(u, TWK_PARF, parf);
    if (parf == ~0u) return fail(u, 3, THOR_WCN_E_PARF, 0);
    // The bottom touch shares 0x52008: its frames must go on while the clocks run.
    const uint32_t frames = native_thor_btm[TB_FRAMES];
    note(u, TWK_FR0, frames);
    IOSleep(THOR_WCN_HOLD3_MS);
    note(u, TWK_FR1, native_thor_btm[TB_FRAMES]);
    if (native_thor_btm[TB_STATE] == 4u && u.w[TWK_FR1] == frames) return fail(u, 3, THOR_WCN_E_TOUCH, 0);
    snapshot(u, 1);
    if (!foreignKept(u, 1)) return fail(u, 3, THOR_WCN_E_LOST, 1);
    return stillHeld(u, 3, 2);
}

// ---- Level 4 ----
void pins(thor_wcn_up &u, unsigned stage) {
    for (unsigned p = 0; p < 3u; ++p) for (unsigned r = 0; r < 2u; ++r) note(u, TWL_PIN + 6u * stage + 2u * p + r, thor_wcn_up_read(&u, THOR_WCN_W_T80 + p, 4u * r));
}
bool stopped(thor_wcn_up &u, int state, unsigned code, unsigned at) {note(u, TWL_ST, static_cast<uint32_t>(state)); return fail(u, 4, code, at);}
bool map4(thor_wcn_up &u, unsigned win) {return mapWindow(u, win) || fail(u, 4, THOR_WCN_E_MAP, win);}
bool link(thor_wcn_up &u) {
    for (unsigned win = THOR_WCN_W_T80; win <= THOR_WCN_W_PHY; ++win) if (!map4(u, win)) return false;
    pins(u, 0);
    if (!steps(u, THOR_WCN_S_T94_IO, THOR_WCN_S_T80)) return false;
    IOSleep(150);                            // the chip starts from nothing
    if (!step(u, THOR_WCN_S_WLAN_ON)) return false;
    IOSleep(60);                             // pwrseq-qcom-wcn.c: 50 ms
    pins(u, 1);
    note(u, TWL_ST, 10);
    if (!steps(u, THOR_WCN_S_PARF, THOR_WCN_S_PARF_LAST)) return false;
    note(u, TWL_ST, 13);
    if (!steps(u, THOR_WCN_S_PHY_PWR, THOR_WCN_S_PHY_START)) return false;
    IODelay(1000);
    const uint64_t t0 = nowUs();
    const bool ready = waitFor(u, THOR_WCN_W_PHY, wifi_phy::kPcsStatus1, 1u << 6, 0, THOR_WCN_PHY_US);
    note(u, TWL_PCS, (thor_wcn_up_read(&u, THOR_WCN_W_PHY, wifi_phy::kPcsStatus1) & 0xffffu) | static_cast<uint32_t>((nowUs() - t0) / 100u) << 16);
    note(u, TWL_PIPE, thor_wcn_up_read(&u, thor_wcn_branches[THOR_WCN_BRANCH_PIPE].win, thor_wcn_branches[THOR_WCN_BRANCH_PIPE].off));
    if (!ready) return stopped(u, -14, THOR_WCN_E_PHY, THOR_WCN_S_PHY_START);
    u.phy = true;
    if (!map4(u, THOR_WCN_W_DBI)) return false;
    const uint32_t id = thor_wcn_up_read(&u, THOR_WCN_W_DBI, 0);
    note(u, TWL_ID, id);
    if (id != THOR_WCN_ID_ROOT) return stopped(u, -15, THOR_WCN_E_ROOT, 0);
    if (!steps(u, THOR_WCN_S_BUS, THOR_WCN_S_CMD)) return false;
    note(u, TWL_ST, 14);
    IOSleep(100);                            // PERST# stays low this long with the reference clock on
    if (!step(u, THOR_WCN_S_PERST_HIGH)) return false;
    pins(u, 1);
    note(u, TWL_ST, 15);
    IODelay(1000);
    if (!step(u, THOR_WCN_S_LTSSM)) return false;
    const uint32_t start = nowMs();
    bool up = false;
    for (unsigned ms = 0; ms < THOR_WCN_LINK_MS && !up; ++ms) {
        if (ms) IOSleep(1);
        const uint32_t d0 = thor_wcn_up_read(&u, THOR_WCN_W_DBI, THOR_WCN_DEBUG0), d1 = thor_wcn_up_read(&u, THOR_WCN_W_DBI, THOR_WCN_DEBUG1);
        up = d1 != ~0u && (d1 & (1u << 4)) && (d0 & 0x3fu) == 0x11u;
        if (ms == 20u) note(u, TWL_EARLY, d0);
        note(u, TWL_DBG0, d0); note(u, TWL_DBG1, d1);
    }
    note(u, TWL_MS, nowMs() - start);
    note(u, TWL_LTSSM, thor_wcn_up_read(&u, THOR_WCN_W_PARF, THOR_WCN_PARF_LTSSM));
    note(u, TWL_LNK, thor_wcn_up_read(&u, THOR_WCN_W_DBI, 0x080));
    if (!up) return stopped(u, -16, THOR_WCN_E_LINK, THOR_WCN_S_LTSSM);
    note(u, TWL_ST, 16);
    u.link = true;
    IOSleep(100);                            // PCIe: no configuration request in the first 100 ms after PERST#
    if (!map4(u, THOR_WCN_W_ATU) || !map4(u, THOR_WCN_W_CFG) || !steps(u, THOR_WCN_S_ATU, THOR_WCN_S_ATU_ON)) return false;
    if (!waitFor(u, THOR_WCN_W_ATU, 0x004, 1u << 31, 1u << 31, 1000)) return stopped(u, -17, THOR_WCN_E_EP, THOR_WCN_S_ATU_ON);
    uint32_t ep = ~0u;
    for (unsigned n = 0; n < 10u && ep != THOR_WCN_ID_EP; ++n) {if (n) IOSleep(10); ep = thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0);}
    note(u, TWL_EP, ep);
    if (ep != THOR_WCN_ID_EP) return stopped(u, -17, THOR_WCN_E_EP, 0);
    note(u, TWL_ST, 17);
    snapshot(u, 1);
    if (!foreignKept(u, 1)) return fail(u, 4, THOR_WCN_E_LOST, 1);
    return stillHeld(u, 4, 2);
}

// ---- Level 5 ----
// The stream's fault registers, reading stage (0 after the grant, 1 after the hold). False: not readable, or this bank has a fault on record, or
// the SMMU has a global fault it did not have at stage 0.
bool faults(thor_wcn_up &u, unsigned stage) {
    uint32_t f[10] = {};
    if (!&native_ufs_extra_fault || !native_ufs_extra_fault(f)) return false;
    const uint32_t s[5] = {f[0], f[2], f[3], f[4], f[5]};
    for (unsigned k = 0; k < 5u; ++k) note(u, TWE_FLT + 5u * stage + k, s[k]);
    return !(s[1] & THOR_WCN_FSR_FAULT) && !(s[0] & ~u.w[TWE_FLT]);
}
bool endpoint(thor_wcn_up &u) {
    note(u, TWE_ST, 1);
    const uint32_t dbg0 = thor_wcn_up_read(&u, THOR_WCN_W_DBI, THOR_WCN_DEBUG0);
    if (!&native_ufs_thor_wifi_grant || !native_ufs_thor_wifi_grant(u.w[TWL_ST], u.w[TWL_ID], u.w[TWL_EP], dbg0)) return fail(u, 5, THOR_WCN_E_GRANT, dbg0 & 0x3fu);
    note(u, TWE_ST, 2);
    if (!faults(u, 0)) return fail(u, 5, THOR_WCN_E_FAULT, 0);
    if (!mapWindow(u, THOR_WCN_W_SID)) return fail(u, 5, THOR_WCN_E_MAP, THOR_WCN_W_SID);
    if (!steps(u, THOR_WCN_S_SID, THOR_WCN_S_BYPASS)) return false;
    note(u, TWE_SID, thor_wcn_up_read(&u, THOR_WCN_W_SID, 4u * THOR_WCN_SID_ENTRY)); note(u, TWE_BYPASS, thor_wcn_up_read(&u, THOR_WCN_W_SID, THOR_WCN_SID_BYPASS));
    note(u, TWE_ST, 3);
    if (!steps(u, THOR_WCN_S_RPMEM, THOR_WCN_S_ATU1_ON)) return false;
    if (!waitFor(u, THOR_WCN_W_ATU, 0x204, 1u << 31, 1u << 31, 1000)) return fail(u, 5, THOR_WCN_E_BACK, THOR_WCN_S_ATU1_ON);
    note(u, TWE_RPMEM, thor_wcn_up_read(&u, THOR_WCN_W_DBI, 0x020));
    note(u, TWE_ST, 4);
    if (!step(u, THOR_WCN_S_BAR_SIZE)) return false;
    const uint32_t mask = thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0x010);
    note(u, TWE_MASK, mask);
    if (mask != THOR_WCN_BAR_MASK) return fail(u, 5, THOR_WCN_E_BAR, 0);
    if (!steps(u, THOR_WCN_S_BAR, THOR_WCN_S_EP_CMD)) return false;
    note(u, TWE_BAR, thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0x010)); note(u, TWE_SUB, thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0x02c));
    note(u, TWE_ST, 5);
    u.bar = true;
    if (!mapWindow(u, THOR_WCN_W_BAR)) return fail(u, 5, THOR_WCN_E_MAP, THOR_WCN_W_BAR);
    for (unsigned k = 0; k < 7u; ++k) note(u, TWE_MHI + k, thor_wcn_up_read(&u, THOR_WCN_W_BAR, k < 3u ? 8u * k : k == 3u ? 0x28u : k == 4u ? 0x2cu : k == 5u ? 0x38u : 0x48u));
    const uint32_t bhi = u.w[TWE_MHI + 3u];
    if (u.w[TWE_MHI] == ~0u || !bhi || (bhi & 3u) || bhi >= THOR_WCN_BHI_END) return fail(u, 5, THOR_WCN_E_BAR, 1);   // the registers do not answer
    note(u, TWE_EE, thor_wcn_up_read(&u, THOR_WCN_W_BAR, bhi + 0x28u));
    note(u, TWE_ST, 6);
    for (unsigned s = 0; s < THOR_WCN_HOLD5_S; ++s) {
        IOSleep(1000);
        if (thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0) != THOR_WCN_ID_EP) return fail(u, 5, THOR_WCN_E_HOLD, s);
        if (!stillHeld(u, 5, 10u + s)) return false;
        note(u, TWE_HOLD, s + 1u);
    }
    const uint32_t cmd = thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0x004);
    note(u, TWE_CMD, cmd);
    if ((cmd & 6u) != 2u || (thor_wcn_up_read(&u, THOR_WCN_W_DBI, 0x004) & 4u)) return fail(u, 5, THOR_WCN_E_MASTER, 0);
    if (!faults(u, 1)) return fail(u, 5, THOR_WCN_E_FAULT, 1);
    note(u, TWE_ST, 7);
    snapshot(u, 1);
    if (!foreignKept(u, 1)) return fail(u, 5, THOR_WCN_E_LOST, 1);
    return true;
}
// ---- Level 6 ----
bool answers(const thor_wcn_up &u) {return thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0) == THOR_WCN_ID_EP;}
// The two capabilities the driver writes to. False: not both there, or not where both fit. The MSI one is 32-bit with a vector mask on the
// Thor (014b7005 at 0x50); its length follows from its control word.
bool caps(thor_wcn_up &u) {
    uint32_t at = thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0x034) & 0xffu, size = 0;
    for (unsigned n = 0; n < 48u && at >= 0x40u && !(at & 3u); ++n) {
        const uint32_t v = thor_wcn_up_read(&u, THOR_WCN_W_CFG, at);
        if ((v & 0xffu) == 0x10u && !u.cap) u.cap = at;
        if ((v & 0xffu) == 0x05u && !u.msi) {
            u.msi = at; u.msi64 = (v >> 23) & 1u;
            size = 0x0cu + ((v >> 21) & 4u) + ((v >> 21) & 8u);     // 64-bit address: one word more; vector mask: two
        }
        at = (v >> 8) & 0xffu;
    }
    note(u, TWD_CAP, u.cap); note(u, TWD_MSI, u.msi);
    return u.cap && u.msi && u.cap <= 0xecu && u.msi + size <= 0x100u && (u.msi + size <= u.cap || u.cap + 0x14u <= u.msi);
}
// The handler's counters into the record (row I).
void msiNote(thor_wcn_up &u) {
    const thor_wcn_irq *const c = u.irq;
    if (!c) return;
    const uint32_t why = __atomic_load_n(&c->why, __ATOMIC_ACQUIRE);
    note(u, TWM_N, c->n); note(u, TWM_BITS, c->bits); note(u, TWM_EMPTY, c->empty); note(u, TWM_PEAK, c->peak); note(u, TWM_WHY, why);
    if (u.w[TWM_ST] < 5u) note(u, TWM_ST, why ? 4u : c->bits ? 3u : 2u);
}
__attribute__((noinline)) void msiArm(thor_wcn_irq *c, const thor_wcn_up *u) {c->u = u; __atomic_store_n(&c->open, 1u, __ATOMIC_SEQ_CST);}
// On its own, so that the store's address is plainly an argument (gate check 14).
__attribute__((noinline)) void msiKeep(thor_wcn_up &u, thor_wcn_irq *c) {u.irq = c; msiNote(u);}
// Attaches the line once the driver runs. No failure here ends level 6: the driver polls, as without wmsi.
void msiStart(thor_wcn_up &u) {
    uint32_t d = 0;
    for (unsigned ms = 0; !((d = sheng_wifi_thor_state()) & ~static_cast<uint32_t>(THOR_WCN_DRV_STARTED)) && ms < THOR_WCN_MSI_RUN_MS; ms += 5u) IOSleep(5);
    if ((d & ~static_cast<uint32_t>(THOR_WCN_DRV_STARTED)) != THOR_WCN_DRV_RUNNING) {note(u, TWM_WHY, THOR_WCN_MW_DRV); note(u, TWM_ST, 4); return;}
    thor_wcn_irq *const c = static_cast<thor_wcn_irq *>(IOMallocZero(sizeof(thor_wcn_irq)));
    if (!c) {note(u, TWM_WHY, THOR_WCN_MW_MEM); note(u, TWM_ST, 4); return;}
    msiArm(c, &u);
    const int rc = armcpu_spi_attach(THOR_WCN_MSI_INTID, false, thor_wcn_msi_irq, c, nullptr, nullptr);
    note(u, TWM_RC, static_cast<uint32_t>(rc));
    if (rc) {note(u, TWM_WHY, THOR_WCN_MW_ATTACH); note(u, TWM_ST, 4); IOFree(c, sizeof(thor_wcn_irq)); return;}
    msiKeep(u, c);
}
// Closes the handler, masks the line and waits until no handler runs. False: one still does; nothing it uses may go away then.
__attribute__((noinline)) bool msiDrain(thor_wcn_irq *c) {
    __atomic_store_n(&c->open, 0u, __ATOMIC_SEQ_CST);
    armcpu_spi_mask(THOR_WCN_MSI_INTID, true);
    for (unsigned ms = 0; __atomic_load_n(&c->busy, __ATOMIC_SEQ_CST); ++ms) {
        if (ms >= THOR_WCN_MSI_DRAIN_MS) return false;
        IOSleep(1);
    }
    return true;
}
bool msiStop(thor_wcn_up &u) {
    if (!u.irq) return true;
    const bool idle = msiDrain(u.irq);
    sheng_wifi_thor_irq(0);
    msiNote(u);
    if (idle) note(u, TWM_ST, 5);
    return idle;
}
// Returns only on a failure: with the driver up the thread stays here until the reset.
void driver(thor_wcn_up &u) {
    note(u, TWD_ST, 1);
    int rc = -1;
    for (unsigned s = 0; s < THOR_WCN_FW_S; ++s) {
        rc = sheng_wifi_thor_prepare();
        note(u, TWD_PREP, static_cast<uint32_t>(rc));
        if (!answers(u)) {fail(u, 6, THOR_WCN_E_HOLD, s); return;}
        if (!faults(u, 1)) {fail(u, 6, THOR_WCN_E_FAULT, s); return;}
        if ((!rc || !(s % THOR_WCN_RAILS_S)) && !stillHeld(u, 6, 10u)) return;
        if (!rc) break;
        IOSleep(1000);
    }
    if (rc) {fail(u, 6, THOR_WCN_E_FW, static_cast<unsigned>(rc)); return;}
    if (!caps(u)) {fail(u, 6, THOR_WCN_E_CAPS, 0); return;}
    note(u, TWD_ST, 2);
    if (!steps(u, THOR_WCN_S_RP_MASTER, THOR_WCN_S_EP_MASTER)) return;
    note(u, TWD_RPCMD, thor_wcn_up_read(&u, THOR_WCN_W_DBI, 0x004)); note(u, TWD_EPCMD, thor_wcn_up_read(&u, THOR_WCN_W_CFG, 0x004));
    note(u, TWD_ST, 3);
    if (u.w[TWM_ARG]) {if (!steps(u, THOR_WCN_S_MSI, THOR_WCN_S_MSI_ON)) return; note(u, TWM_ST, 1);}
    __atomic_store_n(&u.drv, true, __ATOMIC_RELEASE);
    if (!sheng_wifi_thor_start(&u, u.win[THOR_WCN_W_BAR].va, thor_wcn_windows[THOR_WCN_W_BAR].bytes)) {fail(u, 6, THOR_WCN_E_DRV, 0); return;}
    u.started = true;
    note(u, TWD_ST, 4);
    if (u.w[TWM_ARG]) msiStart(u);
    unsigned gone = 0;
    for (unsigned s = 1;; ++s) {
        IOSleep(1000);
        const uint32_t d = sheng_wifi_thor_state();
        note(u, TWD_S, s); note(u, TWD_DRV, d);
        msiNote(u);
        if (d & (THOR_WCN_DRV_BUG | THOR_WCN_DRV_FAILED | THOR_WCN_DRV_PARKED)) {fail(u, 6, THOR_WCN_E_DRV, d); return;}
        if ((d & THOR_WCN_DRV_RUNNING) && u.w[TWD_ST] < 5u) {note(u, TWD_ST, 5); note(u, TWU_OK, u.w[TWU_OK] | 1u << 6); thor_wcn_up_lend(u.w);}
        gone = answers(u) ? 0u : gone + 1u;
        if (gone > u.w[TWD_GAP]) note(u, TWD_GAP, gone);
        if (gone >= THOR_WCN_LOST_S) {fail(u, 6, THOR_WCN_E_HOLD, s); return;}
        if (!faults(u, 1)) {fail(u, 6, THOR_WCN_E_FAULT, s); return;}
        if (!(s % THOR_WCN_RAILS_S) && !stillHeld(u, 6, 10u)) return;
    }
}
// After the bus masters were on: the interrupt closed first, both off at once, then the driver thread is asked to park. False: it did not, or an
// interrupt handler still runs; their register accesses need the clocks, the link and the mappings, so nothing else may be undone.
bool quiet(thor_wcn_up &u) {
    __atomic_store_n(&u.drv, false, __ATOMIC_RELEASE);
    const bool idle = msiStop(u);
    for (unsigned i = THOR_WCN_NUP; i < THOR_WCN_D_PERST; ++i) if (thor_wcn_reg_due(&u, i) && !step(u, i)) flag(u, THOR_WCN_UF_UNDO);
    if (!idle) {flag(u, THOR_WCN_UF_STUCK); note(u, TWD_ST, 7); if (u.started) sheng_wifi_thor_stop(); return false;}
    if (!u.started) return true;
    sheng_wifi_thor_stop();
    for (unsigned ms = 0; !(sheng_wifi_thor_state() & THOR_WCN_DRV_PARKED); ms += 100u) {
        if (ms >= THOR_WCN_PARK_MS) {flag(u, THOR_WCN_UF_STUCK); note(u, TWD_ST, 7); return false;}
        IOSleep(100);
    }
    note(u, TWD_DRV, sheng_wifi_thor_state()); note(u, TWD_ST, 6);
    return true;
}
// Levels 6 (what quiet left), 5 and 4.
void linkUndo(thor_wcn_up &u) {
    if (u.up <= THOR_WCN_NUP3) return;
    for (unsigned i = u.down > THOR_WCN_NUP ? u.down : static_cast<unsigned>(THOR_WCN_NUP); i < THOR_WCN_D3; ++i) {
        if (i == THOR_WCN_D_RESET) {         // no PCIe window is touched from here on
            u.pcie = u.phy = u.link = u.bar = false;
            releaseWindow(u, THOR_WCN_W_PARF);
            for (unsigned win = THOR_WCN_W_PHY; win <= THOR_WCN_W_SID; ++win) releaseWindow(u, win);
        }
        if (!thor_wcn_reg_due(&u, i)) continue;
        if (!step(u, i)) flag(u, THOR_WCN_UF_UNDO);
        if (i >= THOR_WCN_D_RESET && i < THOR_WCN_D_RESET + 4u) IODelay(1000);
    }
    pins(u, 2);
}
// Clocks, then GDSCs, each as it was found. PARF is closed first and is not touched again.
void clocksUndo(thor_wcn_up &u) {
    u.pcie = u.phy = u.link = u.bar = false;
    releaseWindow(u, THOR_WCN_W_PARF);
    if (!u.up) return;
    for (unsigned i = THOR_WCN_D3; i < THOR_WCN_NREGS; ++i) {
        if (!thor_wcn_reg_due(&u, i)) continue;
        if (!step(u, i)) flag(u, THOR_WCN_UF_UNDO);
        const thor_wcn_step e = thor_wcn_reg_at(i);
        if (e.win == THOR_WCN_W_PCIE && (e.off == THOR_WCN_RCG_AUX || e.off == THOR_WCN_RCG_RCHNG) && !waitFor(u, e.win, e.off, 1, 0, THOR_WCN_RCG_US)) {
            flag(u, THOR_WCN_UF_UNDO); fail(u, 3, THOR_WCN_E_RCG, i);
        }
    }
    if (!waitFor(u, THOR_WCN_W_PCIE, THOR_WCN_GDSC, THOR_WCN_ON, u.w[TWK_SNAP + 3u] & THOR_WCN_ON, THOR_WCN_GDSC_US) ||
        !waitFor(u, THOR_WCN_W_PHYCC, THOR_WCN_PHY_GDSC, THOR_WCN_ON, u.w[TWK_SNAP + 4u] & THOR_WCN_ON, THOR_WCN_GDSC_US)) {
        flag(u, THOR_WCN_UF_UNDO); fail(u, 3, THOR_WCN_E_GDSC, THOR_WCN_NREGS - 1u);
    }
    snapshot(u, 2);
    if (!foreignKept(u, 2)) {flag(u, THOR_WCN_UF_UNDO); fail(u, 3, THOR_WCN_E_LOST, 2);}
}
void passed(thor_wcn_up &u, unsigned level) {note(u, TWU_OK, u.w[TWU_OK] | 1u << level);}
}  // namespace

// Runs levels 2..level, then undoes them, and returns TWU_STATE. Level 6 stays up; it returns only after a failure.
extern "C" __attribute__((noinline)) int thor_wcn_up_run(volatile uint32_t *w, unsigned level, unsigned set) {
    if (level < 2u || level > THOR_WCN_BUILT || set >= THOR_WCN_SETS || w[TWU_STATE]) return 0;
    thor_wcn_up u = {};
    u.w = w; u.level = level; u.set = set;
    note(u, TWU_T0, nowMs());
    note(u, TWU_STATE, 1);
    bool ok = power(u);
    if (ok) passed(u, 2);
    if (ok && level >= 3u) {ok = clocks(u); if (ok) passed(u, 3);}
    // Before WLAN_EN goes high. A clock that is not certain ends the run here: no level 4, 5 or 6.
    if (ok && level >= 6u && w[TWC_ARG] && thor_wcn_sleep_clock(w)) ok = fail(u, 6, THOR_WCN_E_W32K, w[TWC_WHY]);
    if (ok && level >= 4u) {ok = link(u); if (ok) passed(u, 4);}
    if (level >= 5u && (w[TWU_OK] & (1u << 4)) && endpoint(u)) passed(u, 5);     // level 4 stays as it is meanwhile
    if (level >= 6u && (w[TWU_OK] & (1u << 5))) driver(u);
    if (!quiet(u)) {
        note(u, TWU_T1, nowMs()); note(u, TWU_STATE, 3);
        for (;;) IOSleep(60000);             // u stays valid for the driver thread until the reset
    }
    linkUndo(u);
    clocksUndo(u);
    // Bluetooth first drives BT_EN low. If it does not, the votes stay: a chip that is enabled must not lose two of its supplies.
    if (thor_wcn_up_recall(w)) powerUndo(u); else flag(u, THOR_WCN_UF_LENT);
    for (unsigned i = 0; i < THOR_WCN_NWIN; ++i) releaseWindow(u, i);
    note(u, TWU_T1, nowMs());
    const int state = !w[TWU_FAIL] && !(w[TWU_FL] & THOR_WCN_UF_UNDO) ? 2 : 3;
    note(u, TWU_STATE, static_cast<uint32_t>(state));
    return state;
}
