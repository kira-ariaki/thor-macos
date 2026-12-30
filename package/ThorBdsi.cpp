// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom panel link, round B3 of docs/thor-bottom-display-plan.md (thor-bdisp=3; called by ThorBdisp.cpp's thread inside round
// B2's hold, so the panel rails are up and its reset released). Owner approval 2026-12-17 Q6-3: dispcc byte0/pclk0/esc0, the DSI0
// PHY/PLL/controller, the panel init. Pure logic (the ordered list, the DCS packets, both guards, the plan, rows): ThorBdsi.h
// (host-tested by ThorBdsiTests.cpp; values and sources in its comments and docs/thor-b3-notes.md).
//   Map    dispcc page 0xaf08000, DSI0 0xae94000, PHY0 0xae95000 read-write; INTF_2's page 0xae37000 read-only (frame counter).
//          Nothing else. DSI1/PHY1 (0xae96000/0xae97000), CTL_0, LM_0, VIG0, DSC and the dispcc *1/mdp/ahb registers are not stores
//          the guard can admit (ThorBdsi.h thor_bdsi_addr_ok; gate5 thor-bdsi-no-write.py).
//   Check  ThorBdisp's snapshot a measured the dispcc AHB, DSI0 and MDP gates on; DSI0 is a 6G v2.7 controller, off, with the
//          inherited INTR_CTRL; PHY0 and the PLL off; pclk0/byte0 at XO. Else nothing is stored.
//   Run    thor_bdsi_plan: esc0, PHY reset, PHY0 enable and lanes, PLL for 1048.07 MHz and its lock (5 ms), the RCGs onto DSI0's PLL and
//          the link branches, the controller in LP command mode, lane stop state; DCS 37 01, 0A read, F0 50, B9 00, 11 (120 ms), 51 40 00,
//          0A read, 28 (50 ms), 10 (120 ms), 0A read, through the TPG DMA FIFO (no memory read by the controller, no video). 29 is not
//          sent. Then the teardown in reverse. INTF_2's frame counter and the bottom touch counters are sampled before and after.
// Every device store goes through thor_bdsi_store, which calls thor_bdsi_guard and stores only when it admits (window, offset, value):
// the entry of ThorBdsi.h's ordered list when the list allows it now (thor_bdsi_seq_take), or the next store of the DCS packet sequence
// once the whole bring-up went out (thor_bdsi_dcs_take), and in both cases inside the static allow-list (thor_bdsi_addr_ok). No SPMI,
// no PMIC, no RPMh (B2's ThorBpwr.cpp holds the rails).
// Round B4c (thor-bdisp=6; approval the device owner 2026-12-17 Q6-4 + Q6-5; B4 = thor-bdisp=4 and B4b = thor-bdisp=5 are retired): the same B3
// run up to packet 1, then DSI0 in video mode, the panel init (F0 50, B9 00, 11, 51 40 00, 29) in video mode, INTF_1 0xae36000 (mapped
// read-write in mode 6 only; the guard admits it in mode 6 only) programmed like B0 with UNDERFLOW_COLOR red and no TPG (0x08c/0x094/
// 0x0b8 never written), its timing engine last, a 30 s hold at brightness 0x40 with three samples (stopped early only on a real error),
// 28 / 10, INTF_1 and DSI0 video back to the T34 state, then B3's teardown. The guard (thor_bdsi_admit) admits B4c's ordered list
// (thor_bdsi4_take) and refuses B3's teardown while B4c is open. The INTF_1 precondition's failed conditions are logged (B4c S why=).
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <string.h>
#define THOR_BDSI_CONST __attribute__((section("__DATA_CONST,__const")))
#define THOR_BMEM_CONST __attribute__((section("__DATA_CONST,__const")))
// T52 round B7b (thor-bdisp=9): the blit thread lives in ThorBmem.o (the only object that maps the buffer); ThorBdsi.h's B6 plan starts it
// once lit and stops it as the undo starts, on the record's TB7 words.
extern "C" void thor_bmem_b7_start(volatile uint32_t *w) __attribute__((weak_import));
extern "C" void thor_bmem_b7_stop(volatile uint32_t *w) __attribute__((weak_import));
#define THOR_BDSI7_START(k) do {if (thor_bmem_b7_start) thor_bmem_b7_start((k) + TB7);} while (0)
#define THOR_BDSI7_STOP(k) do {if (thor_bmem_b7_stop) thor_bmem_b7_stop((k) + TB7);} while (0)
#include "ThorBdsi.h"         // includes ThorBmem.h (B5: thor_bmem_map_ok) and ThorBcard.h
#include "ThorBtm.h"          // TB_* indices of native_thor_btm (read only)

extern "C" {
// TBD_* record ([thor bdisp] B3 rows, BootLog.c). IOMallocZero'd on the first run, published with a release store at once and never freed: a
// 1 KiB static here pushed __DATA's page-aligned __bss one page out and overlapped a retained segment at prelink (T36 try 2).
volatile uint32_t *volatile native_thor_bdsi;
extern volatile uint32_t native_thor_btm[THOR_BTM_WORDS] __attribute__((weak_import));
void thor_bdsi_run(uint32_t gates);
bool thor_bdsi_guard(unsigned step, unsigned w, uint32_t off, uint32_t value);
bool thor_bdsi_store(unsigned step, unsigned w, uint32_t off, uint32_t value);
int thor_bdsi5_pre(uint32_t gates);   // round B5 (thor-bdisp=7) and B6 (=8): before B2 powers the panel; 1 = go on with B2
void thor_bdsi5_hold(void);           // round B5 / B6: inside B2's hold (B6: returns after the undo)
extern volatile int32_t native_thor_guard[THOR_GUARD_WORDS] __attribute__((weak_import));   // ThorThermalGuard.cpp (read only)
extern volatile uint32_t native_thor_bpwr[] __attribute__((weak_import));                   // ThorBpwr.cpp TBP_STATE (read only)
int native_thor_wd_hold(void) __attribute__((weak_import));                                 // ThorWatchdog.cpp: no timed reset this boot
void thor_panel_quiesce(void) __attribute__((weak_import));                                 // ThorPanel.cpp: no packet of its own on DSI0 from here on
int thor_panel_lit(int started) __attribute__((weak_import));                               // ThorPanel.cpp: the top panel refreshes, and is wanted on / kept on for the start
int thor_panel_bottom_down(void) __attribute__((weak_import));                              // ThorPanel.cpp: thor-pwr >= 7, dark for a minute
void thor_panel_resume(void) __attribute__((weak_import));                                  // ThorPanel.cpp: ends thor_panel_quiesce
int thor_bpwr_rearm(void) __attribute__((weak_import));                                     // ThorBpwr.cpp: B2 may run once more
int thor_bdsi8_wait(void);            // thor-pwr >= 7: blocks until the panel is to be lit again (1: run B2 with thor_bdsi5_hold), 0 never
extern volatile uint32_t boot_log_rounds __attribute__((weak_import));                      // BootLog.c (read only)
// ThorBmem.cpp (round B5): the card into DarwinBoot's validated buffer, verified through the uncached view, sealed until reboot.
uint32_t thor_bmem_b5_prepare(uint32_t *st, uint64_t *pa) __attribute__((weak_import));
uint64_t thor_bmem_b5_sealed_pa(void) __attribute__((weak_import));
}

namespace {
static_assert(TBD_WORDS_USED <= THOR_BDSI_WORDS, "native_thor_bdsi layout");
static_assert(TB5_WORDS_USED <= THOR_BDSI_WORDS, "native_thor_bdsi layout (B5)");
static_assert(TB7_WORDS_USED <= THOR_BDSI_WORDS, "native_thor_bdsi layout (B6 / B7b)");
static_assert(static_cast<unsigned>(TB7_WORDS_USED) <= static_cast<unsigned>(TBR_ON) && TBR_WORDS_USED <= THOR_BDSI_WORDS, "native_thor_bdsi layout (relight)");
static_assert(THOR_BDSI_NWIN == 10 && THOR_BDSI_W_RW == 7 && THOR_BDSI_W_I1 == 3,
              "seven read-write windows (INTF_1 modes 6/7, DMA0/CTL_1/LM_2 mode 7 only), INTF_2 / PINGPONG_2 / MDP top read-only");
volatile uint32_t *k;
unsigned gMode;
unsigned gDry;   // T45 thor-b5-dry (mode 7): the precheck is read and logged, then refused; the guard admits nothing
unsigned gB6;    // T48 round B6 (thor-bdisp=8): mode 7's run with no hold end and no cap; the undo once from a trigger (ThorBdsi.h)
                 // T52 round B7b (thor-bdisp=9): the same run (gB6 set, record TB6_MODE 9), plus ThorBmem's blit while lit

struct Win {IOMemoryMap *map = nullptr; uintptr_t va = 0; uint64_t phys = 0; uint32_t bytes = 0;};
Win gWin[THOR_BDSI_NWIN];
// One window, uncached; read-only unless thor_bdsi_win_rw(w). noinline: the one withRange site (gate5 thor-bdsi-no-write.py).
__attribute__((noinline)) bool mapWindow(unsigned w) {
    if (w >= THOR_BDSI_NWIN || gWin[w].va) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(thor_bdsi_win_phys[w], thor_bdsi_win_bytes[w]);
    if (!memory) return false;
    gWin[w].map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (thor_bdsi_win_rw(w) ? 0 : kIOMapReadOnly));
    memory->release();
    gWin[w].va = gWin[w].map ? static_cast<uintptr_t>(gWin[w].map->getVirtualAddress()) : 0;
    gWin[w].phys = gWin[w].va ? thor_bdsi_win_phys[w] : 0;
    gWin[w].bytes = gWin[w].va ? thor_bdsi_win_bytes[w] : 0;
    return gWin[w].va != 0;
}
void unmapWindow(unsigned w) {
    if (w < THOR_BDSI_NWIN && gWin[w].map) gWin[w].map->release();
    if (w < THOR_BDSI_NWIN) gWin[w] = Win();
}
inline uint32_t rd(unsigned w, uint32_t off) {
    if (w >= THOR_BDSI_NWIN || !gWin[w].va || (off & 3u) || off + 4u > gWin[w].bytes) return ~0u;
    return *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off);
}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t uptimeMs() {return static_cast<uint32_t>(uptimeUs() / 1000ull);}

thor_bdsi_gs gGs;                             // ThorBdsi.h thor_bdsi_admit state (B3 list, DCS, B4 list)
thor_bdsi5_g gG5;                             // ThorBdsi.h thor_bdsi5_admit state (B5: the DPU stores and the undo), armed by thor_bdsi5_pre
uint64_t sealedPa() {return thor_bmem_b5_sealed_pa ? thor_bmem_b5_sealed_pa() : 0u;}
}  // namespace

// The guard of every device store: the static allow-list, then the ordered list entry step, or (step THOR_BDSI_DCS_STEP) the next DCS
// store. External and noinline so tools/thor-bdsi-no-write.py finds the one call before the one device store.
// Mode 7 (B5): the mode-7 allow-list and order (ThorBdsi.h thor_bdsi5_admit; SRC0 only the buffer ThorBmem sealed, which the guard was
// armed with).
extern "C" __attribute__((noinline)) bool thor_bdsi_guard(unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if ((gMode != 3u && gMode != 6u && gMode != 7u) || gDry || w >= THOR_BDSI_W_RW || !thor_bdsi_win_rw(w) || !thor_bdsi_win_mode(w, gMode) ||
        !gWin[w].va || gWin[w].phys != thor_bdsi_win_phys[w] || gWin[w].bytes != thor_bdsi_win_bytes[w] || (off & 3u) ||
        off + 4u > thor_bdsi_win_limit[w]) return false;
    if (gMode == 7u) return thor_bdsi5_admit(&gGs, &gG5, step, w, off, value, gMode, sealedPa()) != 0;
    if (!thor_bdsi_addr_ok(w, off, value)) return false;
    if (w == THOR_BDSI_W_I1 && gMode != 6u) return false;
    return thor_bdsi_admit(&gGs, step, w, off, value, gMode) != 0;
}
// The only device store in this file.
extern "C" __attribute__((noinline)) bool thor_bdsi_store(unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (!thor_bdsi_guard(step, w, off, value)) return false;
    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

namespace {
int opStore(void *, unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (thor_bdsi_store(step, w, off, value)) return 1;
    k[TBD_REF] = k[TBD_REF] + 1u;
    k[TBD_REF_LAST] = w << 16 | (off & 0xffffu);
    return 0;
}
uint32_t opRead(void *, unsigned w, uint32_t off) {return rd(w, off);}
uint32_t opNow(void *) {return static_cast<uint32_t>(uptimeUs());}
void opSleep(void *, uint32_t us) {if (us >= 1000u) IOSleep(us / 1000u); if (us % 1000u) IODelay(us % 1000u);}
// INTF_2 frame counter twice, THOR_BDSI_INTF_MS apart; only with the MDP clock gate measured on (snapshot a) and the mdp CBCR on now.
bool gMdpOk;
void opIntf(void *, unsigned stage) {
    volatile uint32_t *i = k + TBD_I + THOR_BDSI_I_WORDS * stage;
    i[0] = uptimeMs();
    if (!gMdpOk || (rd(THOR_BDSI_W_CC, THOR_BDSI_CC_MDP_CBCR) & THOR_BDSI_CBCR_OFF)) return;
    i[1] = rd(THOR_BDSI_W_INTF2, THOR_BDSI_INTF2_FRAMES);
    const uint64_t t0 = uptimeUs();
    IOSleep(THOR_BDSI_INTF_MS);
    i[2] = rd(THOR_BDSI_W_INTF2, THOR_BDSI_INTF2_FRAMES);
    i[3] = static_cast<uint32_t>(uptimeUs() - t0);
}
void opTouch(void *, unsigned stage) {
    if (stage > 4u) return;
    volatile uint32_t *t = k + thor_bdsi_touch_at(stage);
    t[0] = uptimeMs();
    if (!&native_thor_btm) return;
    t[1] = native_thor_btm[TB_STATE]; t[2] = native_thor_btm[TB_FRAMES]; t[3] = native_thor_btm[TB_FAIL]; t[4] = native_thor_btm[TB_TMO];
}
const thor_bdsi_ops kOps = {opStore, opRead, opNow, opSleep, opIntf, opTouch};
}  // namespace

// Round B3 (and B4c), on the caller's thread (ThorBdisp.cpp, thor-bdisp=3 or 6, inside B2's hold). gates: ThorBdisp.h TDS_GATES of snapshot a.
extern "C" void thor_bdsi_run(uint32_t gates) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("thor-bdisp", &mode, sizeof mode) || (mode != 3u && mode != 6u) || k) return;
    void *rec = IOMallocZero(THOR_BDSI_WORDS * sizeof(uint32_t));
    if (!rec) return;
    k = static_cast<volatile uint32_t *>(rec);
    __atomic_store_n(&native_thor_bdsi, k, __ATOMIC_RELEASE);   // zeroed record visible before any field is set
    gMode = mode;
    k[TBD_STATE] = 1;
    k[TBD_MODE] = mode;
    k[TBD_T_MS] = uptimeMs();
    k[TBD_GATES] = gates;
    // ThorBdisp.h: 0x001 dispcc, 0x002 mdss_ahb, 0x008 MDP, 0x010 DSI0, 0x080 assumed (not measured).
    const bool gated = (gates & 0x013u) == 0x013u && !(gates & 0x080u);
    gMdpOk = (gates & 0x008u) && !(gates & 0x080u);
    if (gated) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_GATES;
    int rc = gated ? 0 : -9;
    for (unsigned w = 0; w < THOR_BDSI_NWIN && !rc; ++w)
        if (thor_bdsi_win_mode(w, mode) && !mapWindow(w)) rc = -10 - static_cast<int>(w);   // INTF_1: mode 6 only; B5 windows: never here
    if (rc) k[TBD_STATE] = static_cast<uint32_t>(rc);
    else {
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_MAPPED;
        thor_bdsi_plan(&kOps, nullptr, k);
    }
    k[TBD_NEXT] = gGs.next;
    k[TB4_NEXT] = gGs.g4.next;
    for (unsigned w = 0; w < THOR_BDSI_NWIN; ++w) unmapWindow(w);
}

// ---- Round B6 (thor-bdisp=8): the hook, the trigger source and the run. ----
namespace {
thor_bdsi5_run gRun;              // the B6 run state: lives until reboot (the hook's fallback undo uses it)
uint32_t gUndoAt;                 // thor-b6-undo-at (s of the architectural counter; default 570, 0 = off)
IONotifier *gNotifier;
uint32_t cntSeconds() {
    uint64_t v, f;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(v));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f ? static_cast<uint32_t>(v / f) : 0u;
}
uint32_t gUndoGiven;              // T60: thor-b6-undo-at is on the command line (thor-wd then leaves it alone)
uint32_t b6Why(void *) {
    if (!gUndoGiven && k[TB6_UNDO_AT] && &native_thor_wd_hold && native_thor_wd_hold()) k[TB6_UNDO_AT] = 0u;   // T60: no timed reset, no deadline
    if (k[TBR_ON] && k[TB6_STATE] == 2u && thor_panel_bottom_down && thor_panel_bottom_down()) thor_bdsi6_request(k, THOR_BDSI6_R_DARK);
    const uint32_t w = thor_bdsi6_why(k, &native_thor_guard ? native_thor_guard : nullptr, cntSeconds(), uptimeMs());
    if (w && thor_panel_quiesce) thor_panel_quiesce();   // a trigger: the undo comes next
    return w;
}
void envSleep(void *, uint32_t ms) {IOSleep(ms);}
uint32_t envNow(void *) {return uptimeMs();}
int32_t envB2(void *) {return &native_thor_bpwr ? static_cast<int32_t>(native_thor_bpwr[0]) : 0;}   // ThorBpwr.h TBP_STATE = 0 (host test)
uint32_t envRounds(void *) {return &boot_log_rounds ? boot_log_rounds : 0u;}
const thor_bdsi6_env kEnv = {envSleep, envNow, envB2, envRounds, nullptr};
// IOPMrootDomain::handlePlatformHaltRestart -> platformHaltRestartApplier -> messageClient(kIOMessageSystemWillPowerOff /
// kIOMessageSystemWillRestart) to every gIOPriorityPowerStateInterest client, synchronously, before PE_halt_restart. Sleep: the same
// interest gets kIOMessageSystemWillSleep (unverified on Thor; acknowledged at once so sleep is never held).
IOReturn b6Message(void *, void *, UInt32 type, IOService *, void *, vm_size_t) {
    const uint32_t bit = type == kIOMessageSystemWillPowerOff ? THOR_BDSI6_R_OFF : type == kIOMessageSystemWillRestart ? THOR_BDSI6_R_RESTART
                       : type == kIOMessageSystemWillSleep ? THOR_BDSI6_R_SLEEP : 0u;
    if (k && gB6 && type == kIOMessageSystemWillSleep) __atomic_store_n(const_cast<uint32_t *>(k + TBR_ASLEEP), 1u, __ATOMIC_RELEASE);   // before the request
    if (k && gB6 && (type == kIOMessageSystemHasPoweredOn || type == kIOMessageSystemWillNotSleep)) {
        k[TBR_WAKES] = k[TBR_WAKES] + 1u;
        __atomic_store_n(const_cast<uint32_t *>(k + TBR_ASLEEP), 0u, __ATOMIC_RELEASE);
    }
    if (bit && k && gB6 && thor_panel_quiesce) thor_panel_quiesce();
    if (bit && k && gB6) thor_bdsi6_hook(&gRun, k, bit, &kEnv);
    return kIOReturnSuccess;
}
void b6Run() {
    unsigned pwr = 0;
    k[TBR_ON] = PE_parse_boot_argn("thor-pwr", &pwr, sizeof pwr) && pwr >= 7u ? 1u : 0u;
    k[TB6_UNDO_AT] = gUndoAt;
    if (!gNotifier) gNotifier = registerPrioritySleepWakeInterest(b6Message, nullptr, nullptr);
    k[TB6_NOTIFIER] = gNotifier ? 1u : 0u;
    thor_bdsi6_plan(&gRun, &kOps, nullptr, k, gG5.pa, b6Why, nullptr, 0u);
}
}  // namespace

// ---- Round B5 (thor-bdisp=7). ThorBdisp.cpp calls thor_bdsi5_pre on its thread after snapshot a and before B2 (thor_bpwr_run): the
// record, every window of mode 7 (register windows only), the buffer (ThorBmem: validate, cacheable fill, clean to PoC, uncached verify,
// seal), the read-only precheck (ThorBdsi.h thor_bdsi5_check). Any failure: TB5_STATE -1 and why bits, every window unmapped, no device
// store, and ThorBdisp skips B2 (no panel power). Else B2 runs and calls thor_bdsi5_hold in its hold: ThorBdsi.h thor_bdsi5_plan, then the
// register windows are unmapped. The buffer is never unmapped or released here (ThorBmem keeps it sealed until reboot).
// T45 thor-b5-dry (nonzero, with thor-bdisp=7): the same record, windows, buffer and precheck reads (raw values in TB5_RAW, the R rows),
// then thor_bdsi5_begin refuses (why THOR_BDSI5_WHY_DRY): every window unmapped, 0 returned, so ThorBdisp never runs B2; gDry also makes
// the guard refuse every store.
extern "C" int thor_bdsi5_pre(uint32_t gates) {
    unsigned mode = 0, dry = 0;
    if (!PE_parse_boot_argn("thor-bdisp", &mode, sizeof mode) || (mode != 7u && mode != 8u && mode != 9u) || k) return 0;
    const unsigned b6 = mode == 8u || mode == 9u ? 1u : 0u;   // rounds B6 / B7b run as mode 7 in the record and the guard (same list, values)
    const unsigned b7 = mode == 9u ? 1u : 0u;
    mode = 7u;
    if (PE_parse_boot_argn("thor-b5-dry", &dry, sizeof dry) && dry) gDry = 1u;
    gUndoAt = 570u;
    gUndoGiven = PE_parse_boot_argn("thor-b6-undo-at", &gUndoAt, sizeof gUndoAt) ? 1u : 0u;
    void *rec = IOMallocZero(THOR_BDSI_WORDS * sizeof(uint32_t));
    if (!rec) return 0;
    k = static_cast<volatile uint32_t *>(rec);
    __atomic_store_n(&native_thor_bdsi, k, __ATOMIC_RELEASE);   // zeroed record visible before any field is set
    gMode = mode;
    if (b6) {
        // B6 refuses together with thor-b5-dry or thor-bmem (thor-bmem would own or overwrite the buffer): nothing mapped, no store.
        // T52 B7b (mode 9): also refused unless legacy-second=1 (the second display is its picture's only source).
        unsigned bmem = 0, second = 0;
        k[TB6_MODE] = b7 ? 9u : 8u;
        const uint32_t r6 = (gDry ? 1u : 0u) | (PE_parse_boot_argn("thor-bmem", &bmem, sizeof bmem) && bmem ? 2u : 0u) |
                            (b7 && !(PE_parse_boot_argn("legacy-second", &second, sizeof second) && second == 1u) ? THOR_BDSI6_WHY_B7ARG : 0u);
        if (r6) {gDry = 1u; k[TB6_WHY] = r6; k[TB6_STATE] = static_cast<uint32_t>(-1); k[TB5_STATE] = static_cast<uint32_t>(-1); return 0;}
        gB6 = 1u;
    }
    k[TBD_STATE] = 1;
    k[TBD_MODE] = mode;
    k[TBD_T_MS] = uptimeMs();
    k[TBD_GATES] = gates;
    k[TB5_STATE] = 1;
    const bool gated = (gates & 0x013u) == 0x013u && !(gates & 0x080u);
    gMdpOk = (gates & 0x008u) && !(gates & 0x080u);
    if (gated) k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_GATES;
    uint32_t why = gated && gMdpOk ? 0u : THOR_BDSI5_WHY_GATES;
    for (unsigned w = 0; w < THOR_BDSI_NWIN && !why; ++w)
        if (thor_bdsi_win_mode(w, mode) && !mapWindow(w)) why |= THOR_BDSI5_WHY_MAP;
    uint32_t st[THOR_BMEM_B5_NST] = {}, bwhy = 0;
    uint64_t pa = 0;
    if (!why) {
        k[TBD_FLAGS] = k[TBD_FLAGS] | THOR_BDSI_F_MAPPED;
        bwhy = thor_bmem_b5_prepare ? thor_bmem_b5_prepare(st, &pa) : THOR_BMEM_B5_WHY_NOIMPL;
    }
    if (thor_bdsi5_begin(&kOps, nullptr, k, &gG5, why, bwhy, pa, sealedPa(), st, gDry) && !gDry) return 1;
    for (unsigned w = 0; w < THOR_BDSI_NWIN; ++w) unmapWindow(w);
    return 0;
}
extern "C" void thor_bdsi5_hold(void) {
    if (!k || gMode != 7u || gDry || k[TB5_STATE] != 2u) return;
    if (gB6) {b6Run(); return;}
    thor_bdsi5_plan(&kOps, nullptr, k, gG5.pa);
    k[TBD_NEXT] = gGs.next;
    k[TB4_NEXT] = gGs.g4.next;
    for (unsigned w = 0; w < THOR_BDSI_NWIN; ++w) unmapWindow(w);   // register windows only; the buffer stays sealed in ThorBmem
}
// ThorBdisp.cpp's thread, after thor_bpwr_run returned. The register windows are still mapped (B6 never releases them).
extern "C" int thor_bdsi8_wait(void) {
    if (!k || !gB6) return 0;
    for (;;) {
        (void)b6Why(nullptr);   // the thermal guard and the deadline also count while the panel is down
        const int n = thor_bdsi8_next(k, envB2(nullptr), !thor_panel_lit || thor_panel_lit(0));
        if (n < 0) return 0;
        if (n && thor_bdsi8_rearm(k, uptimeMs())) {
            // ThorPanel.cpp keeps the top panel on while TB6_STATE is 1 (the precheck and the samples need its frames). Wait until its thread
            // has seen that; an off that began just before is taken back by it.
            while (thor_panel_lit && !thor_panel_lit(1) && !b6Why(nullptr)) IOSleep(THOR_BDSI6_POLL_US / 1000u);
            if (!thor_bdsi8_cancel(k)) break;
        }
        IOSleep(THOR_BDSI6_POLL_US / 1000u);
    }
    if (thor_panel_resume) thor_panel_resume();
    gGs = thor_bdsi_gs();
    if (thor_bdsi5_begin(&kOps, nullptr, k, &gG5, 0u, 0u, sealedPa(), sealedPa(), nullptr, 0u) && thor_bpwr_rearm && thor_bpwr_rearm()) return 1;
    thor_bdsi8_refused(k);
    return 0;
}
