// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom panel rails and reset, round B2 of docs/thor-bottom-display-plan.md (thor-bdisp=2; called by ThorBdisp.cpp's thread
// after snapshot a, at uptime 40 s). Owner approval 2026-12-17 Q6-2: TLMM 70 (vdd_disp_1v8) and 143 (vdd_disp2_2v8) high, L13B at its
// DT voltage 3.0 V through RPMh, reset 133 operated. No DSI, DPU or DISPCC access and no panel command: the panel stays dark. Rails
// held about 2 s, then reset low and every rail off. Pure logic (the ordered list, both guards, the plan, rows): ThorBpwr.h
// (host-tested by ThorBpwrTests.cpp).
//   Map    TLMM pin pages 70/143/133 and the apps RSC DRV 2 window (0x17a20000, 64 KiB) read-write; the cmd-db (0x81c60000, 128 KiB)
//          read-only, copied once and unmapped. Nothing else is mapped.
//   Check  cmd-db magic and ldob13 = 0x41700 (else nothing is stored); 70/143/133 are GPIO function (else nothing is stored).
//   Run    thor_bpwr_plan over the list: 133 output low (reset held, as the mainline driver requests it at probe), 70 high, L13B 3000 mV
//          then enable, 143 high, 10 ms, 133 high/low/high 10 ms each; hold 2 s from the release (ThorBdisp's snapshot h runs in it);
//          133 low, L13B enable 0, 143 low, 70 low. Pins, TCS 2 and the bottom touch counters (native_thor_btm) are read before, at the
//          end of the hold and after the teardown, the touch once more 1 s later.
// Every device store goes through thor_bpwr_store, which calls thor_bpwr_guard and stores only when it admits (window, offset, value):
// TLMM only as the named entry of ThorBpwr.h's ordered list when the list allows it now (thor_bpwr_seq_take), RSC only the TCS 2 writes
// of the one request the list just admitted (thor_bpwr_rsc_store_ok). RPMh requests follow ThorInputProbe.cpp railRequest (T12/T14, acked on Thor): TCS 2 idle
// first, under the TCS 2 owner lock, poll for IRQ_STATUS or CMD_STATUS completed up to 100 ms, then the TCS back to idle. No SPMI, no
// PMIC window: the AOP writes the PMIC.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <string.h>
#define THOR_BPWR_CONST __attribute__((section("__DATA_CONST,__const")))
#include "ThorBpwr.h"
#include "ThorBtm.h"          // TB_* indices of native_thor_btm (read only)
#include "AppsSmmuLock.h"     // TCS 2 owner lock (sm8550_apps_smmu_lock, weak)

extern "C" {
volatile uint32_t native_thor_bpwr[THOR_BPWR_WORDS];   // TP_* ([thor bdisp] B2 rows, BootLog.c)
extern volatile uint32_t native_thor_btm[THOR_BTM_WORDS] __attribute__((weak_import));
int thor_bpwr_run(void (*hold)(void));
int thor_bpwr_rearm(void);
bool thor_bpwr_guard(unsigned step, unsigned w, uint32_t off, uint32_t value);
bool thor_bpwr_store(unsigned step, unsigned w, uint32_t off, uint32_t value);
}

namespace {
static_assert(TBP_WORDS_USED <= THOR_BPWR_WORDS, "native_thor_bpwr layout");
static_assert(THOR_BPWR_TCS == 2u, "TCS 2 only");
constexpr unsigned kPins[] = {THOR_BPWR_PIN_LIST};
constexpr bool pinsOk() {
    for (unsigned p : kPins) if (p >= THOR_BPWR_RESERVED_FIRST && p <= THOR_BPWR_RESERVED_LAST) return false;
    return sizeof kPins / sizeof kPins[0] == THOR_BPWR_NPINS && kPins[0] == 70u && kPins[1] == 143u && kPins[2] == 133u;
}
static_assert(pinsOk(), "pins are TLMM 70/143/133, none in gpio-reserved-ranges 32..39");
volatile uint32_t *const k = native_thor_bpwr;
unsigned gMode;

struct Win {IOMemoryMap *map = nullptr; uintptr_t va = 0; uint64_t phys = 0; uint32_t bytes = 0;};
Win gWin[THOR_BPWR_NWIN];
// One window, uncached; read-only unless thor_bpwr_win_rw(w). noinline: the one withRange site (gate5 thor-bpwr-no-write.py).
__attribute__((noinline)) bool mapWindow(unsigned w) {
    if (w >= THOR_BPWR_NWIN || gWin[w].va) return false;
    if (w < THOR_BPWR_NPINS && thor_bpwr_win_phys[w] != THOR_BPWR_PIN_PAGE(thor_bpwr_pin[w])) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(thor_bpwr_win_phys[w], thor_bpwr_win_bytes[w]);
    if (!memory) return false;
    gWin[w].map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (thor_bpwr_win_rw(w) ? 0 : kIOMapReadOnly));
    memory->release();
    gWin[w].va = gWin[w].map ? static_cast<uintptr_t>(gWin[w].map->getVirtualAddress()) : 0;
    gWin[w].phys = gWin[w].va ? thor_bpwr_win_phys[w] : 0;
    gWin[w].bytes = gWin[w].va ? thor_bpwr_win_bytes[w] : 0;
    return gWin[w].va != 0;
}
void unmapWindow(unsigned w) {
    if (w < THOR_BPWR_NWIN && gWin[w].map) gWin[w].map->release();
    if (w < THOR_BPWR_NWIN) gWin[w] = Win();
}
inline uint32_t rd(unsigned w, uint32_t off) {
    if (w >= THOR_BPWR_NWIN || !gWin[w].va || (off & 3u) || off + 4u > gWin[w].bytes) return ~0u;
    return *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off);
}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t uptimeMs() {return static_cast<uint32_t>(uptimeUs() / 1000ull);}

// The open RPMh request: set by vote() after the list admitted it, cleared after its finish. RSC stores are admitted only for it.
QcomRscLayout gLayout;
bool gReqOpen;
unsigned gReqStep;
uint32_t gReqAddr, gReqData;
bool gAddrOk;       // cmd-db gave ldob13 = THOR_BPWR_L13_ADDR
unsigned gNext;     // ThorBpwr.h thor_bpwr_seq_take position
uint32_t gDone;     // and its admitted entries
}  // namespace

// The guard of every device store. TLMM pages: entry step of the ordered list, when the list allows it now. RSC: a TCS 2 write of the
// open request, which the list admitted as entry step. External and noinline so tools/thor-bpwr-no-write.py finds the one call before
// the one device store.
extern "C" __attribute__((noinline)) bool thor_bpwr_guard(unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (gMode != 2u || w >= THOR_BPWR_W_RW || !thor_bpwr_win_rw(w) || !gWin[w].va || gWin[w].phys != thor_bpwr_win_phys[w] ||
        gWin[w].bytes != thor_bpwr_win_bytes[w] || (off & 3u) || off + 4u > gWin[w].bytes) return false;
    if (w == THOR_BPWR_W_RSC)
        return gReqOpen && gAddrOk && step == gReqStep && thor_bpwr_rsc_store_ok(&gLayout, off, value, gReqAddr, gReqData) != 0;
    return thor_bpwr_seq_take(&gNext, &gDone, step, THOR_BPWR_K_TLMM, w, off, value, gMode) != 0;
}
// The only device store in this file.
extern "C" __attribute__((noinline)) bool thor_bpwr_store(unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (!thor_bpwr_guard(step, w, off, value)) return false;
    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

namespace {
void refused(unsigned w, uint32_t off) {k[TBP_REF] = k[TBP_REF] + 1u; k[TBP_REF_LAST] = w << 16 | (off & 0xffffu);}
bool st(unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (thor_bpwr_store(step, w, off, value)) return true;
    refused(w, off);
    return false;
}

// List entry step: one ldob13 request (off THOR_BPWR_VOLTAGE or THOR_BPWR_ENABLE, value) through TCS 2. The list must admit it first.
// Returns the request word (ThorBpwr.h thor_bpwr_req_word; 0 when nothing was sent).
uint32_t vote(unsigned step, uint32_t off, uint32_t value) {
    if (!gAddrOk || !thor_bpwr_seq_take(&gNext, &gDone, step, THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, off, value, gMode)) {refused(THOR_BPWR_W_RSC, off); return 0;}
    AppsSmmuLock owner;   // TCS 2 is shared with the S9U keyboard/mic/USB/video rails and thor-input's votes (all done by 40 s)
    if (!owner.ready() || !sm8550_apps_smmu_lock) {k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_NOLOCK; return 0;}
    const uint32_t statusReg = thor_bpwr_tcs(&gLayout, gLayout.status);
    {
        unsigned waited = 0;
        while (!(rd(THOR_BPWR_W_RSC, statusReg) & 1u) && waited < THOR_BPWR_IDLE_US) {IODelay(50); waited += 50;}
        if (!(rd(THOR_BPWR_W_RSC, statusReg) & 1u)) {k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_BUSY; return 0;}
    }
    uint32_t address = THOR_BPWR_L13_ADDR + off, data = value;
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, THOR_BPWR_TCS, &address, &data, 1, w, 16);
    if (n != 9u) {refused(THOR_BPWR_W_RSC, off); return 0;}
    gReqAddr = address; gReqData = data; gReqStep = step; gReqOpen = true;
    const uint32_t statusOff = thor_bpwr_cmd_status(&gLayout), bit = 1u << THOR_BPWR_TCS;
    uint32_t before = 0;
    bool sent = true;
    for (unsigned i = 0; i < n && sent; ++i) {
        if (i == n - 1) before = rd(THOR_BPWR_W_RSC, statusOff);   // just before the trigger
        sent = st(step, THOR_BPWR_W_RSC, THOR_BPWR_RSC_TCS_BLOCK + w[i].offset, w[i].value);
    }
    uint32_t status = 0, us = 0;
    bool irq = false, cleared = !(before & THOR_BPWR_RSC_CMD_COMPL);
    if (sent) {
        const uint64_t t0 = uptimeUs();
        for (;;) {
            irq = (rd(THOR_BPWR_W_RSC, THOR_BPWR_RSC_TCS_BLOCK + gLayout.irq_status) & bit) != 0;
            status = rd(THOR_BPWR_W_RSC, statusOff);
            us = static_cast<uint32_t>(uptimeUs() - t0);
            if (!(status & THOR_BPWR_RSC_CMD_COMPL)) cleared = true;
            if (irq || ((status & THOR_BPWR_RSC_CMD_COMPL) && cleared)) break;
            if (us >= THOR_BPWR_POLL_MS * 1000u) break;
            IODelay(50);
        }
    }
    // Back to idle whether or not it completed: irq_clear, control 0, cmd_enable 0.
    const unsigned m = qcom_rpmh_finish(&gLayout, THOR_BPWR_TCS, w, 16);
    for (unsigned i = 0; i < m; ++i) st(step, THOR_BPWR_W_RSC, THOR_BPWR_RSC_TCS_BLOCK + w[i].offset, w[i].value);
    gReqOpen = false;
    return thor_bpwr_req_word(us, irq, status, sent, cleared ? 0u : before);
}

void tcsRead(unsigned stage) {
    volatile uint32_t *r = k + TBP_TCS + THOR_BPWR_TCS_WORDS * stage;
    r[THOR_BPWR_T_STATUS] = rd(THOR_BPWR_W_RSC, thor_bpwr_tcs(&gLayout, gLayout.status));
    r[THOR_BPWR_T_IRQ] = rd(THOR_BPWR_W_RSC, THOR_BPWR_RSC_TCS_BLOCK + gLayout.irq_status);
    r[THOR_BPWR_T_CONTROL] = rd(THOR_BPWR_W_RSC, thor_bpwr_tcs(&gLayout, gLayout.control));
    r[THOR_BPWR_T_ENABLE] = rd(THOR_BPWR_W_RSC, thor_bpwr_tcs(&gLayout, gLayout.cmd_enable));
    r[THOR_BPWR_T_ADDR] = rd(THOR_BPWR_W_RSC, thor_bpwr_tcs(&gLayout, gLayout.cmd_addr));
    r[THOR_BPWR_T_DATA] = rd(THOR_BPWR_W_RSC, thor_bpwr_tcs(&gLayout, gLayout.cmd_data));
    r[THOR_BPWR_T_CMDST] = rd(THOR_BPWR_W_RSC, thor_bpwr_cmd_status(&gLayout));
}
void touchRead(unsigned s) {
    volatile uint32_t *t = k + TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * s;
    t[0] = uptimeMs();
    if (!&native_thor_btm) return;
    t[1] = native_thor_btm[TB_STATE]; t[2] = native_thor_btm[TB_FRAMES]; t[3] = native_thor_btm[TB_FAIL];
    t[4] = native_thor_btm[TB_BERR]; t[5] = native_thor_btm[TB_TMO];
}

void (*gHold)(void);
int opStore(void *, unsigned step, unsigned w, uint32_t off, uint32_t value) {return st(step, w, off, value) ? 1 : 0;}
uint32_t opVote(void *, unsigned step, uint32_t off, uint32_t value) {return vote(step, off, value);}
uint32_t opRead(void *, unsigned w, uint32_t off) {return rd(w, off);}
uint32_t opNow(void *) {return static_cast<uint32_t>(uptimeUs());}
void opSleep(void *, uint32_t us) {if (us >= 1000u) IOSleep(us / 1000u); if (us % 1000u) IODelay(us % 1000u);}
void opObserve(void *, unsigned stage) {if (stage < THOR_BPWR_NSTAGE) tcsRead(stage); if (stage < THOR_BPWR_NTOUCH) touchRead(stage);}
void opHold(void *) {if (gHold) gHold();}
const thor_bpwr_ops kOps = {opStore, opVote, opRead, opNow, opSleep, opObserve, opHold};

int setup() {
    for (unsigned w = 0; w < THOR_BPWR_W_RW; ++w)
        if (!mapWindow(w)) return -10 - static_cast<int>(w);
    // Command DB: copied through the read-only window, which is unmapped before anything is stored.
    {
        struct Copy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(THOR_BPWR_CMD_DB_BYTES)); ~Copy() {if (bytes) IOFreeData(bytes, THOR_BPWR_CMD_DB_BYTES);}} copy;
        if (!copy.bytes || !mapWindow(THOR_BPWR_W_DB)) {unmapWindow(THOR_BPWR_W_DB); return -15;}
        for (uint32_t i = 0; i < THOR_BPWR_CMD_DB_BYTES; i += 4) {const uint32_t v = rd(THOR_BPWR_W_DB, i); memcpy(copy.bytes + i, &v, 4);}
        unmapWindow(THOR_BPWR_W_DB);
        uint32_t magic;
        memcpy(&magic, copy.bytes + 4, 4);
        k[TBP_MAGIC] = magic;
        if (magic != QCOM_CMD_DB_MAGIC) return -16;
        QcomRpmhResource res;
        if (qcom_cmd_db_find(copy.bytes, THOR_BPWR_CMD_DB_BYTES, thor_bpwr_l13_name, &res)) return -17;
        k[TBP_ADDR] = res.address;   // logged whatever it is
        k[TBP_AUX] = res.level_count ? (res.levels[0] | res.level_count << 16) : 0u;
        k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_DB;
        if (!thor_bpwr_l13_address_ok(res.address)) return -18;
        gAddrOk = true;
        k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_ADDR;
    }
    const uint32_t drv = rd(THOR_BPWR_W_RSC, 0);
    k[TBP_DRV] = drv;
    gLayout = qcom_rsc_layout(drv);
    k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_MAPPED;
    return 0;
}
}  // namespace

// Round B2, on the caller's thread (ThorBdisp.cpp, thor-bdisp=2 only). hold runs once inside the 2 s hold. Returns k[TBP_STATE].
extern "C" int thor_bpwr_run(void (*hold)(void)) {
    unsigned mode = 0;
    // thor-bdisp=3 (round B3), =6 (B4c), =7 (B5) and =8 (B6, the hold lasts until the undo) run this same B2 list unchanged; their DSI0 work happens in the hold (ThorBdsi.cpp). The
    // guard keeps mode 2.
    if (!PE_parse_boot_argn("thor-bdisp", &mode, sizeof mode) || (mode != 2u && mode != 3u && mode != 6u && mode != 7u && mode != 8u && mode != 9u) || k[TBP_STATE]) return 0;
    gMode = 2u;
    gHold = hold;
    k[TBP_STATE] = 1;
    k[TBP_T_MS] = uptimeMs();
    int rc = setup();
    if (rc) {
        // Pins, TCS and touch are still logged when they are mapped; nothing is stored.
        if (gWin[THOR_BPWR_W_T70].va && gWin[THOR_BPWR_W_T143].va && gWin[THOR_BPWR_W_T133].va) thor_bpwr_pins(&kOps, nullptr, k, 0);
        touchRead(0);
        k[TBP_STATE] = static_cast<uint32_t>(rc);
    } else rc = thor_bpwr_plan(&kOps, nullptr, k);
    k[TBP_NEXT] = gNext;
    for (unsigned w = 0; w < THOR_BPWR_NWIN; ++w) unmapWindow(w);
    return rc;
}
// thor-pwr >= 7 (ThorBdsi.cpp thor_bdsi8_wait): the list may run once more, only after a run whose every rail went off again.
extern "C" int thor_bpwr_rearm(void) {
    if (k[TBP_STATE] != 5u || !(k[TBP_FLAGS] & THOR_BPWR_F_OFF) || k[TBP_REF] || gReqOpen) return 0;
    for (unsigned i = 0; i < THOR_BPWR_WORDS; ++i) k[i] = 0;
    gNext = 0; gDone = 0; gAddrOk = false;
    return 1;
}
