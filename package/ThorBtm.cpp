// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom touch: FT5452 at 0x38 on the I2C hub SE3 (boot argument thor-btm, default 0: thor_btm_probe returns before anything).
// docs/thor-input-next-plan.md section 4.4; approval the device owner 2026-12-16 Q2 (TLMM 102/144 rails, reset 14 release, hub SE3 clock votes
// 0x52008 bits 7/8/13). The bottom screen is for PocketDeck (direct touch on a second display), so every mode only logs: no HID, no
// pointer. Pure logic, the store guard, the decode and the rows: ThorBtm.h (host-tested by ThorBtmTests.cpp).
// One kernel thread from uptime 30 s (after thor-input at 20 s and thor-pad at 25 s):
//   Map    one 4 KiB uncached page per window (ThorBtm.h thor_btm_win_phys): TLMM 102/144/14/15/22/23, GCC 0x152000 (votes), SE3
//          0x98c000 read-write; GCC 0x117000 (S3 CBCR/RCG) and 0x123000 (hub core/s_ahb CBCRs) read-only. Nothing else is mapped.
//   btm=1  CTL/IO of the six pins logged before. 102 IO 2, CTL 0x201 (iovcc), 100 us, 144 IO 2, CTL 0x201 (vcc), 10 ms, logged.
//          15 CTL 0xc3 (INT input, pull-up). 14 IO 0, CTL 0x2c3 (reset asserted, edt-ft5x06 requests it OUT_HIGH = asserted), 5 ms,
//          IO 2 (released), 300 ms, logged; SDA/SCL (22/23 IO bit 0) must read high (the controller's rail powers the bus pull-ups).
//   btm=2  btm=1, then: S3 RCG CFG must already be XO/div 1 (read, never written). Vote 0x52008 |= 0x2180 (read-modify-write). Wait
//          only for S3 CBCR CLK_OFF to clear (<= 1 ms); the hub core CBCR is read once after it (CLK_OFF there stops before any SE3
//          access); s_ahb is hardware-gated and only logged. SE3 FW_REVISION protocol 3, GENI_STATUS idle, FIFO interface on. SE3
//          geni_se_io_init and 100 kHz timing (M_CLK_CFG 0x71, SCL_COUNTERS 0x00a0301a; CLK_SEL not written). 22/23 CTL 0x7
//          (i2chub0_se3). geni_i2c_prepare (FIFO mode), SE_IRQ_EN's M bit cleared again (no interrupt attached, polled). Single-register
//          reads at 0x38 of 0xA3, 0x9F, 0xA6, 0xA8, 0xA4, then 0x80..0xBF (Ga); 0x80..0xBF again at uptime 300 s (Gb).
//   btm=3  btm=2, then a frame every 8 ms: registers 0x00..0x20 (33 bytes, edt-ft5x06 tdata_len for max_support_points 5), one
//          single-register read each with up to 3 tries (the no-regmap-bulk-read path); decoded as edt_ft5x06_ts_isr; counters, the
//          first changed frames raw, per-id x/y min..max. TLMM 15 (INT) sampled each loop, read only.
// Every device store goes through thor_btm_store, which calls thor_btm_guard (ThorBtm.h thor_btm_store_ok: TLMM and vote stores only
// as the next entry of the ordered one-shot list, SE3 only after the vote and only GeniI2c's single-byte-read stores and the setup list)
// and stores nothing when it refuses. I2C writes on the wire are only the register-address byte of a read. No SPMI, PMIC, RPMh,
// regulator, DSI/display register, other SE or other pin. No teardown: Armada keeps the controller powered; the watchdog ends the boot.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ThorBtm.h"
#include "ThorSecond.h"   // T56: the second display's record (read only: its display object's IOMFBUUID)
#include <IOKit/IOService.h>
#include <libkern/c++/OSString.h>

extern "C" {
volatile uint32_t native_thor_btm[THOR_BTM_WORDS];   // TB_* ([thor btm] rows, BootLog.c)
void thor_btm_probe(void);
// T56 thor-btm=4: the touch screen's device (ThorGamepadHid.cpp, the class ThorPad.cpp registers once: thor_hid_class_register) and the
// second display's record (its NativeLegacyDisplay, for the IOMFBUUID). No device access in either.
int thor_hid_class_register(void);
IOService *thor_touch_hid_allocate(OSString *uuid);
uint32_t thor_panel_poll_ms(uint32_t ms) __attribute__((weak_import));   // ThorPanel.cpp: slower in light sleep
int thor_panel_dark(void) __attribute__((weak_import));   // ThorPanel.cpp: 1 while the panels are off
int thor_touch_hid_submit(IOService *device, const uint8_t *report, uint32_t length);
int thor_touch_hid_observe(IOService *device, IOService *display, int publish, int count, uint32_t *words);   // T58
extern volatile uint64_t native_hid_input_object __attribute__((weak_import));   // HidInputProbe.cpp: the top touch screen's device (its displayUUID)
extern struct thor_second_rec *volatile native_thor_second __attribute__((weak_import));   // ThorSecond.cpp (read only)
bool thor_btm_guard(unsigned w, uint32_t off, uint32_t value);
bool thor_btm_store(unsigned w, uint32_t off, uint32_t value);
}

namespace {
static_assert(TB_WORDS_USED <= THOR_BTM_WORDS, "native_thor_btm layout");
static_assert(THOR_BTM_G_WORDS <= TB_WORDS_USED - TB_G, "the registry chain's words");
static_assert(THOR_BTM_FRAME_BYTES == 33u && THOR_BTM_FRAME_LAST == 0x20u, "edt-ft5x06 tdata_len for 5 points");
static_assert(THOR_BTM_SE3_BASE != THOR_BTM_SE4_BASE && THOR_BTM_SE3_BASE != THOR_BTM_SE7_BASE,
              "SE3 is neither the top touch SE4 nor the gamepad SE7");
volatile uint32_t *const k = native_thor_btm;
unsigned gMode;   // the hardware path's mode, 1..3 (thor-btm=4 runs mode 3's: thor_btm_hw_mode)
// T56 thor-btm=4: the published touch screen (TB_HID_DEV words; null otherwise) and the orientation (TB_HID_MAP), in native_thor_btm
IOService *touchDev() {return reinterpret_cast<IOService *>(static_cast<uintptr_t>(static_cast<uint64_t>(k[TB_HID_DEV + 1]) << 32 | k[TB_HID_DEV]));}

struct Win {IOMemoryMap *map = nullptr; uintptr_t va = 0; uint64_t phys = 0;};
Win gWin[THOR_BTM_NWIN];
bool mapWindow(unsigned w) {
    if (w >= THOR_BTM_NWIN) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(thor_btm_win_phys[w], 0x1000);
    if (!memory) return false;
    gWin[w].map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (thor_btm_win_rw(w) ? 0 : kIOMapReadOnly));
    memory->release();
    gWin[w].va = gWin[w].map ? static_cast<uintptr_t>(gWin[w].map->getVirtualAddress()) : 0;
    gWin[w].phys = gWin[w].va ? thor_btm_win_phys[w] : 0;
    return gWin[w].va != 0;
}
inline uint32_t rd(unsigned w, uint32_t off) {
    if (w >= THOR_BTM_NWIN || !gWin[w].va || off > 0xffcu) return ~0u;
    return *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off);
}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t uptimeMs() {return static_cast<uint32_t>(uptimeUs() / 1000ull);}
inline void bump(unsigned i) {k[i] = k[i] + 1u;}
}  // namespace

// The guard of every device store: the window is mapped read-write at its own page, the offset is word-aligned inside it, and
// (window, offset, value) passes ThorBtm.h's thor_btm_store_ok for this mode and phase, with the live word read here (the caller's
// value is never trusted for the read-modify-write cases). External and noinline so tools/thor-btm-no-write.py finds the one call
// before the one device store.
static unsigned gNext, gPhase;
extern "C" __attribute__((noinline)) bool thor_btm_guard(unsigned w, uint32_t off, uint32_t value) {
    if (w >= THOR_BTM_NWIN || !thor_btm_win_rw(w) || !gWin[w].va || gWin[w].phys != thor_btm_win_phys[w] || off > 0xffcu || (off & 3u)) return false;
    uint32_t live = 0;
    if (w == THOR_BTM_W_VOTE) live = rd(THOR_BTM_W_VOTE, THOR_BTM_VOTE_OFF);
    else if (w == THOR_BTM_W_SE3 && (off == THOR_BTM_SE_CGC || off == THOR_BTM_SE_DMA_GENERAL || off == GENI_SE_IRQ_EN)) live = rd(w, off);
    return thor_btm_store_ok(&gNext, w, off, value, live, gMode, gPhase) != 0;
}
// The only device store in this file.
extern "C" __attribute__((noinline)) bool thor_btm_store(unsigned w, uint32_t off, uint32_t value) {
    if (!thor_btm_guard(w, off, value)) return false;
    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

namespace {
void refused(unsigned w, uint32_t off) {bump(TB_REF); k[TB_REF_LAST] = w << 16 | (off & 0xffffu);}
bool st(unsigned w, uint32_t off, uint32_t value) {
    if (thor_btm_store(w, off, value)) return true;
    refused(w, off);
    return false;
}
void setFlag(uint32_t f) {k[TB_FLAGS] = k[TB_FLAGS] | f;}
void pins(unsigned stage) {
    for (unsigned i = 0; i < THOR_BTM_NPINS; ++i) {
        k[TB_PIN + 2 * (THOR_BTM_NSTAGE * i + stage)] = rd(i, THOR_BTM_CTL);
        k[TB_PIN + 2 * (THOR_BTM_NSTAGE * i + stage) + 1] = rd(i, THOR_BTM_IO);
    }
}
static_assert(THOR_BTM_W_T102 == 0 && THOR_BTM_W_T23 == THOR_BTM_NPINS - 1u, "pin windows first, in thor_btm_pin order");

// ---- btm=1: rails, INT, reset ----
int power() {
    pins(0);
    if (!st(THOR_BTM_W_T102, THOR_BTM_IO, THOR_BTM_IO_HIGH) || !st(THOR_BTM_W_T102, THOR_BTM_CTL, THOR_BTM_CTL_RAIL)) return -20;
    IODelay(100);   // EDT: vcc > 10 us after iovcc
    if (!st(THOR_BTM_W_T144, THOR_BTM_IO, THOR_BTM_IO_HIGH) || !st(THOR_BTM_W_T144, THOR_BTM_CTL, THOR_BTM_CTL_RAIL)) return -21;
    setFlag(THOR_BTM_F_RAILS);
    k[TB_T_PWR] = uptimeMs();
    IOSleep(10);
    pins(1);
    if (!st(THOR_BTM_W_T15, THOR_BTM_CTL, THOR_BTM_CTL_INT)) return -22;
    if (!st(THOR_BTM_W_T14, THOR_BTM_IO, THOR_BTM_IO_LOW) || !st(THOR_BTM_W_T14, THOR_BTM_CTL, THOR_BTM_CTL_RST)) return -23;
    IOSleep(5);
    if (!st(THOR_BTM_W_T14, THOR_BTM_IO, THOR_BTM_IO_HIGH)) return -24;
    setFlag(THOR_BTM_F_RESET);
    k[TB_T_RST] = uptimeMs();
    IOSleep(300);
    pins(2);
    k[TB_STUCK] = ((rd(THOR_BTM_W_T22, THOR_BTM_IO) & 1u) ? 0u : 1u) | ((rd(THOR_BTM_W_T23, THOR_BTM_IO) & 1u) ? 0u : 2u);
    return 0;
}

// ---- btm=2: clocks, SE3 setup, mux ----
int clocks() {
    k[TB_VOTE0] = rd(THOR_BTM_W_VOTE, THOR_BTM_VOTE_OFF);
    k[TB_S3CB0] = rd(THOR_BTM_W_S3, THOR_BTM_S3_CBCR);
    k[TB_CORE0] = rd(THOR_BTM_W_HALT, THOR_BTM_HALT_CORE);
    k[TB_SAHB0] = rd(THOR_BTM_W_HALT, THOR_BTM_HALT_SAHB);
    k[TB_RCG0] = rd(THOR_BTM_W_S3, THOR_BTM_RCG_CMD);
    k[TB_RCG0 + 1] = rd(THOR_BTM_W_S3, THOR_BTM_RCG_CFG);
    if (!thor_btm_rcg_xo(k[TB_RCG0 + 1])) return -30;          // the RCG is never written: stop unless it already gives XO / 1
    const uint32_t vote = rd(THOR_BTM_W_VOTE, THOR_BTM_VOTE_OFF);
    if (!st(THOR_BTM_W_VOTE, THOR_BTM_VOTE_OFF, vote | THOR_BTM_VOTE_BITS)) return -31;
    setFlag(THOR_BTM_F_VOTE);
    k[TB_CB_US] = ~0u;
    const uint64_t t0 = uptimeUs();
    for (unsigned n = 0; n < 1000; ++n) {
        // Only the S3 branch is waited on (T29: a wait on a hardware-gated AHB branch never ends; hub s_ahb reads 0x80000002 on Armada).
        if (!(rd(THOR_BTM_W_S3, THOR_BTM_S3_CBCR) & THOR_BTM_CLK_OFF)) {k[TB_CB_US] = static_cast<uint32_t>(uptimeUs() - t0); break;}
        IODelay(1);
    }
    IODelay(10);
    k[TB_VOTE1] = rd(THOR_BTM_W_VOTE, THOR_BTM_VOTE_OFF);
    k[TB_S3CB1] = rd(THOR_BTM_W_S3, THOR_BTM_S3_CBCR);
    k[TB_CORE1] = rd(THOR_BTM_W_HALT, THOR_BTM_HALT_CORE);
    k[TB_SAHB1] = rd(THOR_BTM_W_HALT, THOR_BTM_HALT_SAHB);
    k[TB_RCG1] = rd(THOR_BTM_W_S3, THOR_BTM_RCG_CMD);
    k[TB_RCG1 + 1] = rd(THOR_BTM_W_S3, THOR_BTM_RCG_CFG);
    if (k[TB_CB_US] == ~0u) return -32;
    // The hub core branch has no hardware gating: with its vote in it reads on. One check, no wait; off means stop before SE3.
    if (k[TB_CORE1] & THOR_BTM_CLK_OFF) {setFlag(THOR_BTM_F_CORE_OFF); return -33;}
    setFlag(THOR_BTM_F_CLK);
    return 0;
}

uint32_t seRead(void *, uint32_t reg) {return reg <= 0xffcu ? rd(THOR_BTM_W_SE3, reg) : 0u;}
void seWrite(void *, uint32_t reg, uint32_t value) {st(THOR_BTM_W_SE3, reg, value);}
GeniI2c gBus;

int engine() {
    k[TB_FW] = rd(THOR_BTM_W_SE3, GENI_FW_REVISION);
    k[TB_SFW] = rd(THOR_BTM_W_SE3, THOR_BTM_SE_SFWREV);
    k[TB_ST0] = rd(THOR_BTM_W_SE3, THOR_BTM_SE_STATUS);
    k[TB_IFDIS] = rd(THOR_BTM_W_SE3, GENI_IF_DISABLE);
    k[TB_HW0] = rd(THOR_BTM_W_SE3, GENI_HW_PARAM_0);
    k[TB_HW1] = rd(THOR_BTM_W_SE3, GENI_HW_PARAM_1);
    k[TB_SEIRQ0] = rd(THOR_BTM_W_SE3, GENI_SE_IRQ_EN);
    k[TB_CLKSEL0] = rd(THOR_BTM_W_SE3, THOR_BTM_SE_CLK_SEL);
    k[TB_CLK0] = rd(THOR_BTM_W_SE3, GENI_CLK_CFG);
    k[TB_SCL0] = rd(THOR_BTM_W_SE3, GENI_SCL_COUNTERS);
    if (((k[TB_FW] >> 8) & 0xffu) != GENI_PROTO_I2C) return -40;   // no I2C firmware in SE3: nothing is loaded here
    setFlag(THOR_BTM_F_FW);
    if (k[TB_ST0] & 1u) return -41;                                 // M sequencer active
    if (k[TB_IFDIS] & 1u) return -42;                               // FIFO interface disabled
    // geni_se_io_init, then qcom_geni_i2c_conf's clock and SCL words for 100 kHz from 19.2 MHz.
    if (!st(THOR_BTM_W_SE3, THOR_BTM_SE_CGC, rd(THOR_BTM_W_SE3, THOR_BTM_SE_CGC) | 0x7fu) ||
        !st(THOR_BTM_W_SE3, THOR_BTM_SE_DMA_GENERAL, rd(THOR_BTM_W_SE3, THOR_BTM_SE_DMA_GENERAL) | 0xfu) ||
        !st(THOR_BTM_W_SE3, THOR_BTM_SE_OUTPUT_CTRL, 0x7fu) || !st(THOR_BTM_W_SE3, THOR_BTM_SE_FORCE_DEFAULT, 1u) ||
        !st(THOR_BTM_W_SE3, THOR_BTM_SE_GSI_EVENT, 0u) || !st(THOR_BTM_W_SE3, GENI_CLK_CFG, THOR_BTM_CLK_CFG) ||
        !st(THOR_BTM_W_SE3, GENI_SCL_COUNTERS, THOR_BTM_SCL)) return -43;
    k[TB_CLK1] = rd(THOR_BTM_W_SE3, GENI_CLK_CFG);
    k[TB_SCL1] = rd(THOR_BTM_W_SE3, GENI_SCL_COUNTERS);
    setFlag(THOR_BTM_F_IOINIT);
    return 0;
}
int mux() {
    if (!st(THOR_BTM_W_T22, THOR_BTM_CTL, THOR_BTM_CTL_I2C) || !st(THOR_BTM_W_T23, THOR_BTM_CTL, THOR_BTM_CTL_I2C)) return -50;
    setFlag(THOR_BTM_F_MUX);
    k[TB_T_MUX] = uptimeMs();
    IOSleep(1);
    pins(3);
    return 0;
}
int prepare() {
    const GeniIo io = {seRead, seWrite, nullptr};
    uint32_t config = 0;
    const int prep = geni_i2c_prepare(&gBus, &io, THOR_BTM_FT_ADDR, &config);
    // No interrupt is attached: the engine's M line goes back off (prepare turned it on); M_IRQ_STATUS still latches for the poll.
    st(THOR_BTM_W_SE3, GENI_SE_IRQ_EN, rd(THOR_BTM_W_SE3, GENI_SE_IRQ_EN) & ~GENI_SE_M_IRQ_EN);
    k[TB_SEIRQ1] = rd(THOR_BTM_W_SE3, GENI_SE_IRQ_EN);
    k[TB_PREP] = static_cast<uint32_t>(prep);
    k[TB_CONFIG] = config;
    if (prep) return -51;
    setFlag(THOR_BTM_F_PREP);
    return 0;
}

// ---- Single-register reads at 0x38 ----
struct ReadCtx {uint8_t reg, value; unsigned mode;};
int readOnce(void *ctx, unsigned *err) {
    ReadCtx *c = static_cast<ReadCtx *>(ctx);
    *err = 0;
    if (!thor_btm_reg_ok(c->reg, c->mode)) {refused(THOR_BTM_W_SE3, 0xffffu); *err = GeniErrState; return GeniFailed;}
    if (geni_i2c_start_read(&gBus, c->reg)) {*err = GeniErrBusy; return GeniFailed;}
    static const uint32_t stageUs[3] = {THOR_BTM_STAGE0_US, THOR_BTM_STAGE_US, THOR_BTM_STAGE_US};
    for (unsigned stage = 0;; ++stage) {
        const uint64_t end = uptimeUs() + (stage < 3 ? stageUs[stage] : 0);
        while (uptimeUs() < end) {
            const int r = geni_i2c_poll(&gBus);
            if (r == GeniDone) {c->value = gBus.data; return r;}
            if (r != GeniPending) {*err = gBus.error; return r;}
            IODelay(20);
        }
        const int r = geni_i2c_timeout(&gBus);   // cancel, then abort, then give up
        if (r != GeniPending) {*err = GeniErrTimeout; return GeniFailed;}
        if (stage >= 2) {*err = GeniErrTimeout; return GeniFailed;}
    }
}
void sleepMs(void *, unsigned ms) {IOSleep(ms);}
struct thor_btm_bus gIdBus, gFrameBus;
// One register: 1 and *value when read (up to 3 tries); *tries and *err for the log.
int readReg(struct thor_btm_bus *bus, uint8_t reg, uint8_t *value, unsigned *err) {
    ReadCtx c = {reg, 0, gMode};
    const uint32_t before = bus->reads;
    unsigned e = 0;
    struct Wrap {ReadCtx *c; unsigned *e;} wrap = {&c, &e};
    const int ok = thor_btm_read_reg(bus, [](void *p, unsigned *er) {Wrap *w = static_cast<Wrap *>(p); const int r = readOnce(w->c, er); *w->e = *er; return r;},
                                     sleepMs, &wrap);
    if (err) *err = (bus->reads - before) << 8 | (e & 0xffu);
    if (ok) *value = c.value;
    return ok;
}

void snapshot(unsigned which) {
    volatile uint32_t *m = k + TB_SNAP + which * TBS_WORDS;
    struct thor_btm_bus b = {};
    uint32_t ok = 0;
    for (unsigned blk = 0; blk < THOR_BTM_SNAP_BLOCKS; ++blk) {
        uint8_t bytes[THOR_BTM_SNAP_BYTES] = {};
        bool all = true;
        for (unsigned i = 0; i < THOR_BTM_SNAP_BYTES; ++i)
            if (!readReg(&b, static_cast<uint8_t>(thor_btm_snap_base(blk) + i), &bytes[i], nullptr)) all = false;
        thor_btm_pack(bytes, THOR_BTM_SNAP_BYTES, m + TBS_DATA + 4u * blk);
        if (all) ok |= 1u << blk;
    }
    m[TBS_MS] = uptimeMs();
    m[TBS_OK] = ok;
    m[TBS_ERR] = b.errors;
    m[TBS_STATE] = 1;
}

int identity() {
    for (unsigned i = 0; i < THOR_BTM_NID; ++i) k[TB_ID + i] = ~0u;
    bool a6 = false;
    for (unsigned i = 0; i < THOR_BTM_NID; ++i) {
        uint8_t v = 0;
        unsigned err = 0;
        const int ok = readReg(&gIdBus, thor_btm_id_regs[i], &v, &err);
        k[TB_IDERR + i] = err;
        if (ok) k[TB_ID + i] = v;
        if (ok && i == THOR_BTM_ID_A6) a6 = true;
    }
    k[TB_VER] = k[TB_ID + THOR_BTM_ID_A8] <= 0xffu ? thor_btm_version(static_cast<uint8_t>(k[TB_ID + THOR_BTM_ID_A8])) : THOR_BTM_VER_GENERIC;
    if (k[TB_ID + THOR_BTM_ID_A6] == 0x01u) setFlag(THOR_BTM_F_A6);
    snapshot(0);
    if (!a6) return -60;
    setFlag(THOR_BTM_F_ID);
    return 0;
}

// ---- btm=3: frames ----
struct thor_btm_slots gSlots;
uint8_t gPrev[THOR_BTM_FRAME_BYTES];
bool gHavePrev;
void keepFrame(volatile uint32_t *e, const uint8_t *f, uint32_t ms) {e[0] = ms; thor_btm_pack(f, THOR_BTM_FRAME_BYTES, e + 1);}
// ---- T56 thor-btm=4: the second display's touch screen ----
// A report when the finger set or a position changed since the last one (or a finger lifted). Nothing is stored to a device here.
void touchReport() {
    thor_btm_slots s = gSlots;
    if (thor_panel_dark && thor_panel_dark()) s.active = 0;   // dark: a finger that was down is lifted, new ones are not reported
    bool same = k[TB_HID_SENT_ACT] == s.active;
    for (unsigned i = 0; i < THOR_BTM_MAX_POINTS && same; ++i) same = k[TB_HID_SENT_X + i] == s.x[i] && k[TB_HID_SENT_Y + i] == s.y[i];
    if (same) {bump(TB_HID_SAME); return;}
    k[TB_HID_SENT_ACT] = s.active;
    for (unsigned i = 0; i < THOR_BTM_MAX_POINTS; ++i) {k[TB_HID_SENT_X + i] = s.x[i]; k[TB_HID_SENT_Y + i] = s.y[i];}
    uint8_t r[THOR_BTM_HID_LEN];
    const uint32_t before = k[TB_HID_MASK];
    const unsigned n = thor_btm_hid_pack(r, &s, k[TB_HID_MAP], k + TB_HID_MASK, k + TB_HID_PX, k + TB_HID_PY);
    if (!n) return;
    if (n > k[TB_HID_MAXC]) k[TB_HID_MAXC] = n;
    for (unsigned id = 0; id < THOR_BTM_MAX_POINTS; ++id)
        if ((s.active >> id) & 1u) {
            k[TB_HID_LAST] = s.x[id]; k[TB_HID_LAST + 1] = s.y[id];
            k[TB_HID_LAST + 2] = k[TB_HID_PX + id]; k[TB_HID_LAST + 3] = k[TB_HID_PY + id];
            break;
        }
    if (thor_touch_hid_submit(touchDev(), r, sizeof r) == 0) bump(TB_HID_SENT);
    else {bump(TB_HID_FAIL); k[TB_HID_MASK] = before | k[TB_HID_MASK]; k[TB_HID_SENT_ACT] = ~0u;}   // not taken: the next frame reports again, lifts included
}
// The second display's IOMFBUUID (NativeLegacyDisplay publishDisplayContainer), retried every 500 ms for at most 60 s (erhai Nt36536.cpp
// :101-120), then the device: registered class, attached to IOHIDResource and started (as ThorPad.cpp hidCreate).
IOService *secondDisplay() {
    thor_second_rec *rec = &native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr;
    return rec && __atomic_load_n(&rec->k[TS_STATE], __ATOMIC_ACQUIRE) == 2u ? OSDynamicCast(IOService, static_cast<OSObject *>(rec->display)) : nullptr;
}
// T58: the registry chain's words (the G / U rows); true once the event service exists.
bool touchObserve(bool count) {
    uint32_t w[THOR_BTM_G_WORDS];
    for (unsigned i = 0; i < THOR_BTM_G_WORDS; ++i) w[i] = k[TB_G + i];
    const bool seen = thor_touch_hid_observe(touchDev(), secondDisplay(), thor_btm_bind_publish(k[TB_BIND]), count, w) != 0;
    if (seen && !w[THOR_BTM_G_AT]) w[THOR_BTM_G_AT] = uptimeMs();
    for (unsigned i = 0; i < THOR_BTM_G_WORDS; ++i) k[TB_G + i] = w[i];
    return seen;
}
void touchCreate() {
    k[TB_HID_STATE] = 1;
    OSString *uuid = nullptr;
    for (unsigned i = 0; i < 120u && !uuid; ++i) {
        const bool top = thor_btm_bind_top(k[TB_BIND]);   // T58 thor-btm-bind=2
        IOService *owner = !top ? secondDisplay() : &native_hid_input_object ? reinterpret_cast<IOService *>(static_cast<uintptr_t>(native_hid_input_object)) : nullptr;
        OSString *s = owner ? OSDynamicCast(OSString, owner->getProperty(top ? "displayUUID" : "IOMFBUUID")) : nullptr;
        if (s && s->getLength() == 36u) {s->retain(); uuid = s;} else IOSleep(500);
    }
    if (!uuid) {k[TB_HID_STATE] = static_cast<uint32_t>(-1); return;}
    const char *text = uuid->getCStringNoCopy();
    char head[8] = {};
    for (unsigned i = 0; i < 8u; ++i) head[i] = text[i];
    memcpy(const_cast<uint32_t *>(k + TB_HID_UUID), head, 8);
    const int rc = thor_hid_class_register();
    if (rc) {uuid->release(); k[TB_HID_STATE] = static_cast<uint32_t>(rc - 10); return;}
    OSDictionary *match = IOService::serviceMatching("IOHIDResource");
    IOService *resource = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    IOService *device = resource ? thor_touch_hid_allocate(uuid) : nullptr;
    uuid->release();
    bool attached = false, started = false;
    if (device && device->init()) {
        attached = device->attach(resource);
        started = attached && device->start(resource);
    }
    if (!started && device) {
        if (attached) device->detach(resource);
        OSSafeReleaseNULL(device);
    }
    OSSafeReleaseNULL(resource);
    OSSafeReleaseNULL(match);
    if (!device) {k[TB_HID_STATE] = static_cast<uint32_t>(-2); return;}
    k[TB_HID_T] = uptimeMs();
    const uint64_t dv = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(device));
    k[TB_HID_DEV] = static_cast<uint32_t>(dv); k[TB_HID_DEV + 1] = static_cast<uint32_t>(dv >> 32);
    k[TB_HID_STATE] = 2;
    // T58: every 2 ms until the event service is there (at most 2 s), so its properties are set before its clients read them
    for (unsigned i = 0; i < 1000u && !touchObserve(false); ++i) IOSleep(2);
}
void frame(const uint8_t *f, uint32_t now) {
    bump(TB_FRAMES);
    k[TB_HIST + (f[2] & 0x0fu)] = k[TB_HIST + (f[2] & 0x0fu)] + 1u;
    if (!gHavePrev) keepFrame(k + TB_BASE, f, now);
    else if (memcmp(gPrev, f, THOR_BTM_FRAME_BYTES)) {
        bump(TB_CHANGED);
        const uint32_t n = k[TB_RAW_N];
        if (n < THOR_BTM_NRAW) {keepFrame(k + TB_RAW + THOR_BTM_FRAME_WORDS * n, f, now); k[TB_RAW_N] = n + 1u;}
    }
    memcpy(gPrev, f, THOR_BTM_FRAME_BYTES);
    gHavePrev = true;
    unsigned ups = 0, nseen = 0;
    struct thor_btm_rec seen[THOR_BTM_MAX_POINTS];
    const unsigned downs = thor_btm_apply(&gSlots, f, k[TB_VER], &ups, seen, &nseen);
    for (unsigned i = 0; i < nseen; ++i) {
        volatile uint32_t *r = k + TB_RANGE + 5u * seen[i].id;
        if (!r[0] || seen[i].x < r[1]) r[1] = seen[i].x;
        if (!r[0] || seen[i].x > r[2]) r[2] = seen[i].x;
        if (!r[0] || seen[i].y < r[3]) r[3] = seen[i].y;
        if (!r[0] || seen[i].y > r[4]) r[4] = seen[i].y;
        r[0] = r[0] + 1u;
    }
    if (nseen) {bump(TB_ACTIVE); keepFrame(k + TB_LAST, f, now);}
    for (unsigned id = 0; id < THOR_BTM_MAX_POINTS; ++id) {
        if (ups & (1u << id)) bump(TB_UPS);
        if (!(downs & (1u << id))) continue;
        bump(TB_DOWNS);
        const uint32_t n = k[TB_DOWN_N];
        if (n < THOR_BTM_NDOWN) {k[TB_DOWN + 2 * n] = thor_btm_down_word(id, gSlots.x[id], gSlots.y[id]); k[TB_DOWN + 2 * n + 1] = now; k[TB_DOWN_N] = n + 1u;}
    }
    unsigned count = 0;
    for (unsigned id = 0; id < THOR_BTM_MAX_POINTS; ++id) count += (gSlots.active >> id) & 1u;
    if (count > k[TB_MAXPTS]) k[TB_MAXPTS] = count;
    if (touchDev()) touchReport();   // T56 thor-btm=4
}
void frameLoop() {
    k[TB_T_LOOP] = uptimeMs();
    k[TB_US_MIN] = ~0u;
    setFlag(THOR_BTM_F_LOOP);
    k[TB_STATE] = 4;
    bool snapB = false;
    unsigned failRow = 0;
    uint64_t usSum = 0;
    uint32_t next = uptimeMs(), look = next, full = next - THOR_BTM_FULL_MS;
    for (;;) {
        if (touchDev() && static_cast<int32_t>(uptimeMs() - look) >= 0) {touchObserve(true); look = uptimeMs() + 5000u;}   // T58: the G / U rows
        if (!snapB && uptimeMs() >= THOR_BTM_SNAP_B_MS) {snapB = true; snapshot(1);}
        bump(TB_LOOPS);
        if (!(rd(THOR_BTM_W_T15, THOR_BTM_IO) & 1u)) bump(TB_INTLO);
        uint8_t fingers = 0;
        const int looked = readReg(&gFrameBus, THOR_BTM_STATUS_REG, &fingers, nullptr);
        const bool whole = thor_btm_need_full(looked, fingers, gSlots.active, uptimeMs() - full) != 0;
        if (whole) full = uptimeMs();
        const uint64_t t0 = uptimeUs();
        uint8_t f[THOR_BTM_FRAME_BYTES] = {};
        bool ok = true;
        for (unsigned i = 0; whole && i < THOR_BTM_FRAME_BYTES && ok; ++i)
            ok = readReg(&gFrameBus, static_cast<uint8_t>(THOR_BTM_TDATA_CMD + i), &f[i], nullptr) != 0;
        const uint32_t us = static_cast<uint32_t>(uptimeUs() - t0);
        k[TB_READS] = gFrameBus.reads; k[TB_BERR] = gFrameBus.errors; k[TB_RETRY] = gFrameBus.retries; k[TB_TMO] = gFrameBus.timeouts;
        if (!whole) {
            failRow = 0;
        } else if (ok) {
            failRow = 0;
            if (us < k[TB_US_MIN]) k[TB_US_MIN] = us;
            if (us > k[TB_US_MAX]) k[TB_US_MAX] = us;
            usSum += us;
            frame(f, uptimeMs());
            k[TB_US_AVG] = static_cast<uint32_t>(usSum / k[TB_FRAMES]);
        } else {
            bump(TB_FAIL);
            if (++failRow >= THOR_BTM_QUIET_AFTER) {failRow = 0; bump(TB_QUIET); IOSleep(THOR_BTM_QUIET_MS);}   // no reset, no recovery store
        }
        next += thor_panel_poll_ms ? thor_panel_poll_ms(THOR_BTM_POLL_MS) : THOR_BTM_POLL_MS;
        const uint32_t after = uptimeMs();
        if (static_cast<int32_t>(next - after) < static_cast<int32_t>(THOR_BTM_MIN_GAP_MS)) next = after + THOR_BTM_MIN_GAP_MS;
        IOSleep(next - after);
    }
}

void btmThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-btm");
    const uint32_t now = uptimeMs();
    if (now < THOR_BTM_START_MS) IOSleep(THOR_BTM_START_MS - now);
    k[TB_T_MS] = uptimeMs();
    for (unsigned w = 0; w < THOR_BTM_NWIN; ++w)
        if (!mapWindow(w)) {k[TB_ERR] = 10u + w; k[TB_STATE] = static_cast<uint32_t>(-10); return;}
    setFlag(THOR_BTM_F_MAPPED);
    int rc = power();
    if (rc) {k[TB_ERR] = static_cast<uint32_t>(rc); k[TB_STATE] = static_cast<uint32_t>(rc); return;}
    k[TB_STATE] = 2;
    if (gMode < 2u) return;
    rc = clocks();
    if (!rc) rc = engine();
    if (!rc) rc = mux();
    if (!rc) rc = prepare();
    if (!rc) rc = identity();
    if (rc) {k[TB_ERR] = static_cast<uint32_t>(rc); k[TB_STATE] = static_cast<uint32_t>(rc); return;}
    gPhase = 1;   // from here SE3 takes only the single-byte read's stores
    k[TB_STATE] = 3;
    if (k[TB_MODE] == 4u) touchCreate();   // T56: the HID device before the frame loop (it only reads the frames)
    if (gMode == 3u) frameLoop();
    const uint32_t t = uptimeMs();
    if (t < THOR_BTM_SNAP_B_MS) IOSleep(THOR_BTM_SNAP_B_MS - t);
    snapshot(1);
}
}  // namespace

extern "C" void thor_btm_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("thor-btm", &mode, sizeof mode) || mode < 1 || mode > 4 || k[TB_STATE]) return;
    gMode = thor_btm_hw_mode(mode);   // T56: 4 runs mode 3's pins, votes, SE3 setup and reads, then publishes the touch screen
    k[TB_MODE] = mode;
    if (mode == 4u) {
        unsigned map = 0;
        PE_parse_boot_argn("thor-btm-map", &map, sizeof map);
        k[TB_HID_MAP] = map & 3u;
        unsigned bind = THOR_BTM_BIND_DEFAULT;
        PE_parse_boot_argn("thor-btm-bind", &bind, sizeof bind);
        k[TB_BIND] = thor_btm_bind_of(bind);
    }
    k[TB_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(btmThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else k[TB_STATE] = static_cast<uint32_t>(-9);
}
