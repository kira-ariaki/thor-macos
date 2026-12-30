// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor display hardware as macOS inherits it (boot argument thor-bdisp=1 or 2, default 0: thor_bdisp_probe returns before anything).
// docs/thor-bottom-display-plan.md round B1; approval the device owner 2026-12-17 Q6-1 (the first read-only access to DPU/DSI/DISPCC under macOS).
// thor-bdisp=2 is =1 plus round B2 (Q6-2): after snapshot a, at uptime 40 s, ThorBpwr.cpp's thor_bpwr_run powers the bottom panel's
// rails and pulses its reset, holds 2 s and turns everything off; this file takes snapshot h (no rate wait) inside that hold. This file
// itself still stores nothing. thor-bdisp=3 is =2 plus round B3 (Q6-3): inside the hold, after snapshot h, ThorBdsi.cpp's thor_bdsi_run
// brings up DSI0 and sends the panel init in LP command mode, then tears it all down before the hold ends.
// Pure logic (windows, spans, clock gates, SMMU walk, verdict, rows): ThorBdisp.h, host-tested by ThorBdispTests.cpp.
// One kernel thread:
//   Map    each window of ThorBdisp.h thor_bdisp_win_phys read-only (kIOMapReadOnly): GCC 0x127000, DISPCC 0xaf08000, MDP 0xae01000
//          (0x8f000), DSI0 0xae94000, PHY0 0xae95000, DSI1 0xae96000, PHY1 0xae97000, apps SMMU 0x15000000 (0x2000, global space);
//          and, only when the MDP stream's S2CR translates, that context bank's one page (thor_bdisp_cb_phys). Nothing else is mapped.
//   35 s   snapshot a: every span of thor_bdisp_spans in table order, each class only when its clock gate reads on (thor_bdisp_gates:
//          GCC disp_ahb for dispcc; dispcc mdss_ahb for DSI0/PHY0 and DSI1/PHY1; PHY CMN CTRL_0 PLL_SHUTDOWNB for each PLL; mdss_ahb and
//          mdp CBCR for the MDP). INTF_1 and INTF_2 frame counts twice, 1 s apart. The SMMU's SMR/S2CR for SIDs 0x1c00/0x1c02 and the
//          bank they name. Verdict (top CTL/INTF/pipe, free bottom blocks, SMMU class, rate). DSI1/PHY1 like DSI0/PHY0: measured clock only.
//   40 s   thor-bdisp=2 only: thor_bpwr_run (ThorBpwr.cpp) with snapshotHold as its hold callback: snapshot h, the same spans and
//          verdict without the 1 s rate wait, and the words that changed since a.
//   300 s  snapshot b, the same, and the words that changed since a.
// Every device access is the 32-bit load in winRead. There is no device store in this file (gate5: tools/thor-bdisp-no-write.py); the
// mappings are read-only, so a store through one would fault instead of reaching the hardware. No SPMI, PMIC, RPMh, TLMM, GENI.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#define THOR_BDISP_CONST __attribute__((section("__DATA_CONST,__const")))   // tables out of the prelinked __TEXT budget, as BootLog.c
#include "ThorBdisp.h"

extern "C" {
volatile uint32_t native_thor_bdisp[THOR_BDISP_WORDS];   // TD_* ([thor bdisp] rows, BootLog.c)
volatile uint32_t *volatile native_thor_bdisp_dump;      // THOR_BDISP_NSNAP x THOR_BDISP_SNAP_WORDS: per snapshot the words, then the span states
void thor_bdisp_probe(void);
int thor_bpwr_run(void (*hold)(void)) __attribute__((weak_import));   // ThorBpwr.cpp, round B2 (thor-bdisp=2 and 3)
void thor_bdsi_run(uint32_t gates) __attribute__((weak_import));     // ThorBdsi.cpp, round B3 (thor-bdisp=3 only), inside B2's hold
int thor_bdsi5_pre(uint32_t gates) __attribute__((weak_import));     // ThorBdsi.cpp, round B5 (thor-bdisp=7): buffer + precheck, before B2
int thor_bdsi8_wait(void) __attribute__((weak_import));              // ThorBdsi.cpp, relight
void thor_bdsi5_hold(void) __attribute__((weak_import));             // ThorBdsi.cpp, round B5, inside B2's hold
}

namespace {
static_assert(TD_WORDS_USED <= THOR_BDISP_WORDS, "native_thor_bdisp layout");
static_assert(THOR_BDISP_W_CB == THOR_BDISP_NFIXED && THOR_BDISP_NWIN == THOR_BDISP_NFIXED + 1, "one computed window after the fixed ones");
volatile uint32_t *const k = native_thor_bdisp;

struct Win {IOMemoryMap *map; uintptr_t va; uint64_t phys; uint32_t bytes;};
Win gWin[THOR_BDISP_NWIN];
// Maps one window read-only. The fixed windows take their range from thor_bdisp_win_phys/bytes; W_CB takes one 4 KiB page that
// thor_bdisp_cb_phys returned (inside apps_smmu's range, above its global space).
bool mapWindow(unsigned w, uint64_t phys, uint32_t bytes) {
    if (w >= THOR_BDISP_NWIN || gWin[w].va) return false;
    if (w < THOR_BDISP_NFIXED && (phys != thor_bdisp_win_phys[w] || bytes != thor_bdisp_win_bytes[w])) return false;
    if (w == THOR_BDISP_W_CB && (bytes != 0x1000u || (phys & 0xfffu) || phys < THOR_BDISP_SMMU_BASE + 0x2000u ||
                                 phys + 0x1000u > THOR_BDISP_SMMU_BASE + THOR_BDISP_SMMU_BYTES)) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, bytes);
    if (!memory) return false;
    IOMemoryMap *map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
    memory->release();
    if (!map) return false;
    gWin[w].map = map;
    gWin[w].phys = phys;
    gWin[w].bytes = bytes;
    gWin[w].va = static_cast<uintptr_t>(map->getVirtualAddress());
    return gWin[w].va != 0;
}
// The only device access in this file: a 32-bit load from a read-only window.
uint32_t winRead(unsigned w, uint32_t off, int *ok) {
    if (w >= THOR_BDISP_NWIN || !gWin[w].va || (off & 3u) || off + 4u > gWin[w].bytes) {*ok = 0; return 0;}
    *ok = 1;
    return *reinterpret_cast<const volatile uint32_t *>(gWin[w].va + off);
}
uint32_t physRead(void *, uint32_t phys, int *ok) {
    uint32_t off = 0;
    const unsigned w = thor_bdisp_win_of(phys, &off);
    if (w >= THOR_BDISP_NFIXED) {*ok = 0; return 0;}
    return winRead(w, off, ok);
}
uint32_t smmuRead(void *, uint32_t off, int *ok) {return winRead(THOR_BDISP_W_SMMU, off, ok);}
uint32_t bankRead(void *, uint64_t phys, uint32_t off, int *ok) {
    if (!gWin[THOR_BDISP_W_CB].va) {
        if (!mapWindow(THOR_BDISP_W_CB, phys, 0x1000u)) {*ok = 0; return 0;}
        k[TD_FLAGS] = k[TD_FLAGS] | THOR_BDISP_F_CB;
    }
    if (gWin[THOR_BDISP_W_CB].phys != phys) {*ok = 0; return 0;}
    return winRead(THOR_BDISP_W_CB, off, ok);
}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t uptimeMs() {return static_cast<uint32_t>(uptimeUs() / 1000ull);}

uint32_t *gWords;    // THOR_BDISP_NSNAP x THOR_BDISP_NWORDS (snapshot a, b, h)
uint8_t *gState;     // THOR_BDISP_NSNAP x THOR_BDISP_NSPANS
#define THOR_BDISP_B2_MS 40000u   // round B2 start (thor-bdisp=2)
#define THOR_BDISP_SNAP_H 2u      // snapshot index of h

void snapshot(unsigned g) {
    volatile uint32_t *m = k + TD_SNAP + g * TDS_WORDS;
    uint32_t *words = gWords + g * THOR_BDISP_NWORDS;
    uint8_t *state = gState + g * THOR_BDISP_NSPANS;
    m[TDS_MS] = uptimeMs();
    uint32_t nread = 0;
    const uint32_t gates = thor_bdisp_snapshot(physRead, nullptr, words, state, &nread);
    uint32_t skip = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) skip += state[s] != THOR_BDISP_S_READ;
    m[TDS_GATES] = gates; m[TDS_READ] = nread; m[TDS_SKIP] = skip;
    // Refresh: the two interfaces' frame counters and INTF_2's TE count, 1 s apart (only with the MDP gate open, as the MDP spans). Not
    // for h: it runs inside B2's 2 s hold.
    if ((gates & THOR_BDISP_G_MDP) && g != THOR_BDISP_SNAP_H) {
        int a = 0, b = 0, c = 0, d = 0, e = 0, f = 0;
        m[TDS_F1A] = physRead(nullptr, THOR_BDISP_INTF(1) + THOR_BDISP_INTF_FRAMES, &a);
        m[TDS_F2A] = physRead(nullptr, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_FRAMES, &b);
        m[TDS_T2A] = physRead(nullptr, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_TEAR_COUNT, &e);
        const uint64_t t0 = uptimeUs();
        IOSleep(THOR_BDISP_RATE_MS);
        m[TDS_F1B] = physRead(nullptr, THOR_BDISP_INTF(1) + THOR_BDISP_INTF_FRAMES, &c);
        m[TDS_F2B] = physRead(nullptr, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_FRAMES, &d);
        m[TDS_T2B] = physRead(nullptr, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_TEAR_COUNT, &f);
        m[TDS_US] = (a && b && c && d && e && f) ? static_cast<uint32_t>(uptimeUs() - t0) : 0u;
        m[TDS_L1] = physRead(nullptr, THOR_BDISP_INTF(1) + THOR_BDISP_INTF_LINES, &a);
        m[TDS_L2] = physRead(nullptr, THOR_BDISP_INTF(2) + THOR_BDISP_INTF_LINES, &b);
    }
    uint32_t smmu[TSM_WORDS];
    thor_bdisp_smmu(smmuRead, bankRead, nullptr, smmu);
    for (unsigned i = 0; i < TSM_WORDS; ++i) m[TDS_SMMU + i] = smmu[i];
    uint32_t v[TV_WORDS];
    thor_bdisp_verdict(words, state, v);
    for (unsigned i = 0; i < TV_WORDS; ++i) m[TDS_V + i] = v[i];
    volatile uint32_t *dump = native_thor_bdisp_dump + g * THOR_BDISP_SNAP_WORDS;
    for (unsigned i = 0; i < THOR_BDISP_NWORDS; ++i) dump[i] = words[i];
    uint32_t packed[THOR_BDISP_STATE_WORDS];
    thor_bdisp_pack_state(state, packed);
    for (unsigned i = 0; i < THOR_BDISP_STATE_WORDS; ++i) dump[THOR_BDISP_NWORDS + i] = packed[i];
    if (g >= 1) {
        uint32_t count = 0, real = 0, addr[THOR_BDISP_NDIFF] = {};
        thor_bdisp_diff(gWords, gState, words, state, &count, &real, addr, THOR_BDISP_NDIFF);
        m[TDS_DIFF] = count; m[TDS_DIFF1] = real;
        for (unsigned i = 0; i < THOR_BDISP_NDIFF; ++i) k[thor_bdisp_diff_at(g) + i] = addr[i];
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    m[TDS_STATE] = 1;
    if (g < THOR_BDISP_SNAP_H) k[TD_STATE] = 2u + g;
}
unsigned gMode;
// B2's hold: snapshot h, then for thor-bdisp=3 round B3 (=7: round B5, ThorBdsi.cpp thor_bdsi5_hold; =6: B3 + B4c, the lit underflow-colour round, ThorBdsi.h; =4 B4 and =5 B4b retired) (DSI0 link and DCS, torn down before it returns) with snapshot a's gates.
void snapshotHold() {
    snapshot(THOR_BDISP_SNAP_H);
    if ((gMode == 3u || gMode == 6u) && thor_bdsi_run) thor_bdsi_run(k[static_cast<unsigned>(TD_SNAP) + static_cast<unsigned>(TDS_GATES)]);
    if (gMode == 7u && thor_bdsi5_hold) thor_bdsi5_hold();
    if (gMode == 8u && thor_bdsi5_hold) thor_bdsi5_hold();   // T48 round B6: returns after the undo (hook / guard / deadline)
    if (gMode == 9u && thor_bdsi5_hold) thor_bdsi5_hold();   // T52 round B7b: B6 with the second display's frames blitted while lit
}

void relightHold() {if (thor_bdsi5_hold) thor_bdsi5_hold();}

void bdispThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-bdisp");
    const uint32_t now = uptimeMs();
    if (now < THOR_BDISP_START_MS) IOSleep(THOR_BDISP_START_MS - now);
    k[TD_T_MS] = uptimeMs();
    gWords = static_cast<uint32_t *>(IOMallocZero(THOR_BDISP_NSNAP * THOR_BDISP_NWORDS * sizeof(uint32_t)));
    gState = static_cast<uint8_t *>(IOMallocZero(THOR_BDISP_NSNAP * THOR_BDISP_NSPANS));
    uint32_t *dump = static_cast<uint32_t *>(IOMallocZero(THOR_BDISP_NSNAP * THOR_BDISP_SNAP_WORDS * sizeof(uint32_t)));
    if (!gWords || !gState || !dump) {k[TD_ERR] = static_cast<uint32_t>(-8); k[TD_STATE] = static_cast<uint32_t>(-8); return;}
    native_thor_bdisp_dump = dump;
    uint32_t mapped = 0;
    for (unsigned w = 0; w < THOR_BDISP_NFIXED; ++w)
        if (mapWindow(w, thor_bdisp_win_phys[w], thor_bdisp_win_bytes[w])) mapped |= 1u << w;
    k[TD_MAPPED] = mapped;
    if (!(mapped & (1u << THOR_BDISP_W_GCC))) {k[TD_ERR] = static_cast<uint32_t>(-10); k[TD_STATE] = static_cast<uint32_t>(-10); return;}
    k[TD_FLAGS] = k[TD_FLAGS] | THOR_BDISP_F_MAPPED;
    PE_Video video = {};
    if (!PE_current_console(&video)) k[TD_FB] = static_cast<uint32_t>(video.v_baseAddr);
    snapshot(0);
    if (gMode >= 2u && thor_bpwr_run) {
        const uint32_t n = uptimeMs();
        if (n < THOR_BDISP_B2_MS) IOSleep(THOR_BDISP_B2_MS - n);
        // thor-bdisp=7 (round B5): the buffer and the read-only precheck first; any failure, and B2 never powers the panel.
        // thor-bdisp=8 (round B6): the same, and the panel stays lit inside B2's hold until the undo trigger.
        // thor-bdisp=9 (round B7b): as 8 (the card first, then the second display's frames while lit).
        if ((gMode != 7u && gMode != 8u && gMode != 9u) || (thor_bdsi5_pre && thor_bdsi5_hold &&
                            thor_bdsi5_pre(k[static_cast<unsigned>(TD_SNAP) + static_cast<unsigned>(TDS_GATES)]) == 1))
            thor_bpwr_run(snapshotHold);
        // thor-pwr >= 7: lit again after a system sleep or a long dark time; without it thor_bdsi8_wait returns 0 at once
        while (gMode >= 8u && thor_bdsi8_wait && thor_bdsi8_wait()) thor_bpwr_run(relightHold);
    }
    const uint32_t t = uptimeMs();
    if (t < THOR_BDISP_B_MS) IOSleep(THOR_BDISP_B_MS - t);
    snapshot(1);
}
}  // namespace

extern "C" void thor_bdisp_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("thor-bdisp", &mode, sizeof mode) || mode < 1 || mode > 9 || mode == 4 || mode == 5 || k[TD_STATE]) return;
    gMode = mode;
    k[TD_MODE] = mode;
    k[TD_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(bdispThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else k[TD_STATE] = static_cast<uint32_t>(-9);
}
