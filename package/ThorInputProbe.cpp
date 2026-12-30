// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor input, docs/thor-input-audit.md section 6 (boot argument thor-input, default off).
// thor-input=1 (step 1, reads only):
//   1  One survey at about 20 s of uptime into native_thor_input_survey (ThorInputBoard.h TIS_*):
//      GCC vote words 0x52008/0x52010; the CBCRs of QUP1 SE4, QUP2 SE7 and I2C-hub SE3 and their wrappers; the S4/S7/S3 RCG
//      command and config words (plus SE_CMD_DFSR for the two DFS sources); TLMM CTL/IO of the 16 input pins; then, per engine,
//      only when every branch it needs runs (Gt9916Probe.cpp branchOn), GENI FW_REVISION, IF_DISABLE, STATUS, CLK_CFG,
//      SCL_COUNTERS and DMA_IF_EN_RO. An engine with a branch off is recorded as gated and its page is not mapped.
//   2  Then TLMM 41 (AYN key) and TLMM 17 (hall lid), IO bit 0, both active low, every 16 ms with a 32 ms debounce on both edges,
//      into native_thor_input_keys (TIK_*). A debounced AYN press sends Home (report 2 bit 0) for 80 ms through
//      sheng_buttons_press on a short-lived thread, so the poll never sleeps inside it. Lid changes are only counted.
//   No writes of any kind. Every mapping is read-only and uncached; every access is one 32-bit volatile load.
// thor-input=2 (device owner 2026-12-15 12:07, docs/thor-port-plan.md "T9 result"): the same survey, then, before the same poll:
//   W1/W2  TLMM 41 and 17 CTL: pull field to pull-up (read-modify-write of bits 1:0 only), only if the pin is a GPIO input.
//   W3     TLMM 24 (FT5426 reset, active low), as edt_ft5x06 + msm_gpio_direction_output: IO out=0, CTL oe=1 (pull-up, the DT's
//          ts-p-rst-default-state), 5 ms, IO out=1, 300 ms. Into native_thor_input_writes (TIW_*).
//   I2C    Only with SE4 clocked, I2C firmware, FIFO enabled, idle, and its S4 DFS level at 19.2 MHz (GCC read only, no level change):
//          SE4 io init and 400 kHz timing (the KeyboardProbe.cpp:290-312 sequence without the CLK_SEL write), geni_i2c_prepare,
//          then SE_IRQ_EN's M bit cleared (no interrupt is attached; polled as Odin's GeniI2c.h does with SE_IRQ_EN 0), then polled
//          single-byte reads at 0x38 of 0xA3, 0x9F, 0xA6, 0xA8, 0x00
//          (one transfer, 0xA6, when SDA or SCL read low before W3 and still after it). Into native_thor_input_i2c (TII_*).
//   The only stores: TLMM CTL/IO of 41, 17, 24 (allow-list, ThorInputBoard.h, checked at compile time per call site and at run time
//   per store) and registers inside SE4's first 4 KiB page at 0xa90000. GCC is mapped read-only. No SMMU, regulator, PMIC or SPMI.
// thor-input=3 (device owner 2026-12-15, docs/thor-port-plan.md "T10 result"): everything thor-input=2 does, plus
//   Chord  A debounced AYN press sends THOR_IN_CHORD_MASK (0x80) instead of Home: the patched NativeHidInput
//          (patches-external/ShengHidInput.patch) turns it into Left Control + Up Arrow on report 1 (Mission Control).
//   Mux    After W3 and before any SE4 store (the io init): when SE4 is readable per the survey, GENI_STATUS is idle and 44/45 still have
//          their survey CTL (func 1, pull-up, oe 0), both pads to GPIO (CTL with func cleared, every other bit as read), IO of both
//          read at once, after 100 us, 1 ms and 10 ms, then the exact original CTL back (written once more if the readback differs).
//          44/45 are stored to only by muxStore, which accepts only those two values. Into native_thor_input_mux (TIM_*).
//   then the I2C part exactly as thor-input=2.
// thor-ayn=1 (default 0; needs thor-input=3..6): the AYN key's own edges as Ctrl+Opt+Cmd+F13 instead of the 80 ms Ctrl+Up
//          (ThorInputBoard.h THOR_AYN_*), sent from the poll thread so that they keep their order. Software only.
// thor-input=4 (device owner 2026-12-15 ~15:0x, docs/thor-port-plan.md "T11 result"): thor-input=3, with two 1.8 V rail votes between W1/W2
//   and W3 (railPart, called from writes):
//   R1     ldob15 (vreg_l15b_1p8) on through active TCS 2 of the apps RSC (the AudioProbe.cpp micRail path): requests (+8, 7) high power
//          mode, (+0, 1800) mV, (+4, 1) enable, each polled up to 100 ms for TCS 2's IRQ_STATUS bit or command 0's completed bit, then
//          the TCS returned to idle (qcom_rpmh_finish). 10 ms, then IO of 44/45/17/25.
//   R2     only when 44, 45 or 17 still reads low: ldob12 (vreg_l12b_1p8), the same three requests. 10 ms, IO again. Then stop.
//   Names are looked up in the AOP command DB (copied through a read-only map) at run time; a bad magic or a failed lookup of either
//   name skips both steps. Every request passes thor_in_rail_request_ok (only those 2 names x 3 pairs) and every RSC store passes
//   thor_in_rsc_store_ok (only the TCS 2 offsets qcom_rpmh_active_request/finish produce, inside the 64 KiB DRV window). Refused ones
//   are counted. No off vote, no voltage change, no other resource; no PMIC, SPMI, GCC or SMMU access; the IRQ_ENABLE register is read
//   only. Into native_thor_input_rail (TIR_*), R row.
// thor-input=5 (device owner 2026-12-15, docs/thor-port-plan.md "Upstream check"): thor-input=3, with one 3.2 V rail vote between W1/W2
//   and W3 (railPart5, called from writes) and no ldob15/ldob12 vote:
//   R      ldob14 (vreg_l14b_3p2, FT5426 vcc in the ROCKNIX and AYN DTs) on through active TCS 2, the same railRequest/rscStore path as
//          thor-input=4: (+8, 7), (+0, 3200) mV, (+4, 1), same idle check, poll and finish. The cmd-db lookup must give a VRM address equal
//          to 0x41800 (Thor's ldob14); otherwise the address is logged and nothing is sent. 10 ms, IO of 44/45/17/25; 50 ms more, IO
//          again. The allow-table entry for ldob14 is used only in thor-input=5 and the ldob15/ldob12 entries only in thor-input=4
//          (railRequest refuses otherwise). Into native_thor_input_rail (TIR_*, step 0 and TIR_IO50), R0 and R5 rows.
// thor-input=6 (device owner 2026-12-15, docs/thor-port-plan.md "T14 result"): thor-input=5 unchanged (railPart5, chord, mux test, the same
//   I2C part), then, only when V passed (0xA6 read 0x21) and the I2C part finished, a touch thread for the rest of the boot (ThorTouch.h):
//   Bus    The identity read's SE4 page and GeniI2c state are kept (no second geni_i2c_prepare); the thread swaps in a store guard
//          (touchWr, thor_touch_store_ok) and from then on makes only the GeniI2c buffered-read stores of 15-byte frames from 0x00
//          (2 points, Pocket DS), each with up to 4 retries at 1/2/4/8 ms. No reset toggling, no TLMM store, no GCC/regulator/PMIC/
//          SPMI/RSC access.
//   Gate   TLMM 25 IO bit 0 through a read-only page every 8 ms; a frame is read when it is low, and also when a contact is down and
//          no frame has been read for THOR_TOUCH_HELD_MS (a lift whose INT was missed). thor-touch-poll=1: a frame every 8 ms.
//   HID    Contacts decoded as edt-ft5x06 GENERIC_FT, mapped by thor-touch-map (default 3, derivation in ThorTouch.h) to 30479 x 20319
//          and published through native_touch_publish_mapped (TouchProbe.cpp:1076); one count-0 report after the last lift.
//   Into native_thor_touch (TT_*), [thor touch] S/P/X/D rows.
//   T17: TD_STATUS low nibble 0xF (this firmware's idle frame 00 ff ff ..) is decoded as EDT does (count unknown), only 11..14 drop;
//   every frame read is classified idle/non-idle (C row, H nibble histogram), the first 8 non-idle frames and the latest are kept raw
//   (F rows); 16 bytes of 0x80/0x90/0xA0/0xB0 are read at loop start (Ga) and once at uptime >= 300 s (Gb).
// thor-tlmm-dump=1 (independent of thor-input, default off; docs/thor-port-plan.md "T12 result"): CTL (+0) and IO (+4) of every TLMM
//   stride pin 0..209 except the reserved 32..39 (202 pins, ThorTlmmDump.h), one read-only uncached page at a time (map, two 32-bit
//   loads, unmap), into native_thor_tlmm_dump / native_thor_tlmm_meta (DA/DB rows). Snapshot A right after the survey at 20 s, before
//   any thor-input=2/3/4/5 store; snapshot B after mode2() returns (after the I2C part), only when thor-input is 2, 3, 4 or 5 and the
//   survey succeeded (and for 6). Without a valid thor-input a dump-only thread takes A at 20 s and nothing else. No stores to device memory.
// TLMM pins 32..39 (Thor DT gpio-reserved-ranges <32 8>) are never mapped (static_assert below). No address in 0xc400000..0xc8fffff.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "ThorInputBoard.h"   // C and C++ (its constexpr pin check is C++), so outside the extern "C" block
#include "TouchBoard.h"       // tb_dfs_level_hz (pure)
#include "GeniI2c.h"
#include "AppsSmmuLock.h"    // TCS 2 owner lock (sm8550_apps_smmu_lock, weak)
#include "QcomRpmh.h"
#include "ThorTlmmDump.h"     // thor-tlmm-dump: pin walk and layout (pure)
#include "ThorTouch.h"        // thor-input=6: frame decode, map, store guard, layout (pure)
#include <string.h>
extern "C" {
bool sheng_buttons_press(uint32_t mask, uint32_t ms) __attribute__((weak_import));   // ButtonProbe.cpp: HID sink only, no PMIC
uint32_t thor_panel_poll_ms(uint32_t ms) __attribute__((weak_import));   // ThorPanel.cpp: slower in light sleep
int thor_panel_dark(void) __attribute__((weak_import));   // ThorPanel.cpp: 1 while the panels are off (touches are dropped)
bool sheng_buttons_event(uint32_t event) __attribute__((weak_import));               // the same sink, one event, no release of its own
void native_touch_publish_mapped(unsigned, const int *, const int *, const int *) __attribute__((weak_import));   // TouchProbe.cpp:1076
}

// Read by BootLog.c ([thor input] rows, log-input group).
extern "C" {
volatile uint32_t native_thor_input_survey[THOR_IN_SURVEY_WORDS];
volatile uint32_t native_thor_input_keys[THOR_IN_KEYS_WORDS];
volatile uint32_t native_thor_input_writes[THOR_IN_W_WORDS];
volatile uint32_t native_thor_input_i2c[THOR_IN_I_WORDS];
volatile uint32_t native_thor_input_mux[THOR_IN_M_WORDS];
volatile uint32_t native_thor_input_rail[THOR_IN_R_WORDS];
volatile uint32_t native_thor_tlmm_dump[THOR_TLMM_DUMP_WORDS];   // thor-tlmm-dump: 2 snapshots x 210 pins x {CTL, IO}
volatile uint32_t native_thor_tlmm_meta[THOR_TLMM_META_WORDS];   // TTD_* (flags, per snapshot ms/us/read/fail/valid bitmap)
volatile uint32_t native_thor_touch[THOR_TOUCH_WORDS];           // thor-input=6: TT_* ([thor touch] rows)
}

namespace {
static_assert(TIS_WORDS <= THOR_IN_SURVEY_WORDS, "survey layout");
static_assert(TIK_WORDS <= THOR_IN_KEYS_WORDS, "keys layout");
static_assert(TIW_WORDS <= THOR_IN_W_WORDS && TII_WORDS <= THOR_IN_I_WORDS, "writes/i2c layout");
static_assert(TIM_WORDS <= THOR_IN_M_WORDS, "mux layout");
static_assert(TIR_WORDS <= THOR_IN_R_WORDS && TIR_X_WORDS <= THOR_IN_R_WORDS, "rail layout");
static_assert(THOR_IN_NRAILS == 2u && THOR_IN_RAIL_L14 == THOR_IN_NRAILS && THOR_IN_NRAIL_ALLOW == 3u, "allow-table: 0/1 thor-input=4, 2 thor-input=5");
static_assert(TTD_WORDS <= THOR_TLMM_META_WORDS && THOR_TLMM_DUMP_WORDS == 840u, "tlmm dump layout");
static_assert(TT_WORDS <= THOR_TOUCH_WORDS && THOR_TOUCH_FRAME_BYTES == 15u && THOR_TOUCH_FRAME_BYTES < 63u, "touch layout, short frame");
static_assert(THOR_IN_FT_ADDR == 0x38u && (THOR_TOUCH_CMD_READ & 0x7ffffffu) == (THOR_IN_FT_ADDR << 9), "touch reads go to the FT5426");
// The dump's pages lie inside the DT reg window <0xf100000 0x300000> and its reserved range is the probe's.
static_assert(THOR_TLMM_NPINS * THOR_IN_TLMM_STRIDE <= 0x300000u && THOR_TLMM_NPINS - 1u <= THOR_IN_PIN_LIMIT, "tlmm dump window");
static_assert(THOR_TLMM_RESERVED_FIRST == THOR_IN_RESERVED_FIRST && THOR_TLMM_RESERVED_LAST == THOR_IN_RESERVED_LAST, "reserved range");
static_assert(THOR_IN_RAIL_TCS == 2u, "rail votes go through TCS 2 only");
static_assert(!((THOR_AYN_DOWN | THOR_AYN_UP) & (THOR_IN_CHORD_MASK | THOR_IN_REPORT2_BITS)), "AYN events are bits of their own");
static_assert(!(THOR_IN_CHORD_MASK & THOR_IN_REPORT2_BITS) && THOR_IN_CHORD_MASK != THOR_IN_HOME_MASK, "chord bit outside report 2");
constexpr unsigned kPins[] = {THOR_IN_PIN_LIST};
static_assert(sizeof kPins / sizeof kPins[0] == THOR_IN_NPINS, "pin count");
static_assert(thor_in_pins_ok_ce(kPins), "a surveyed TLMM pin is reserved (32..39) or outside the TLMM");
static_assert(THOR_IN_PIN_ALLOWED(THOR_IN_PIN_KEY) && THOR_IN_PIN_ALLOWED(THOR_IN_PIN_LID), "polled pin reserved");

volatile uint32_t *const sv = native_thor_input_survey;
volatile uint32_t *const kv = native_thor_input_keys;
volatile uint32_t *const wv = native_thor_input_writes;
volatile uint32_t *const iv = native_thor_input_i2c;
volatile uint32_t *const mv = native_thor_input_mux;
volatile uint32_t *const rv = native_thor_input_rail;
volatile uint32_t *const td = native_thor_tlmm_dump;
volatile uint32_t *const tm = native_thor_tlmm_meta;
unsigned gMode;   // 1, 2, 3, 4, 5 or 6, set once before the thread starts
// thor-input=6 is thor-input=5 plus the touch thread: everything mode 5 does before it keys on this.
inline bool mode5() {return gMode == 5 || gMode == 6;}
bool gAyn;        // thor-ayn=1 with thor-input=3..6, set once before the thread starts
bool gDump;       // thor-tlmm-dump=1, set once before the thread starts

struct Page {IOMemoryMap *map = nullptr; uintptr_t va = 0;};
// One read-only, uncached 4 KiB page. Mapping alone does not access the device.
bool mapPage(uint64_t phys, Page &p) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, 0x1000);
    if (!memory) return false;
    p.map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
    memory->release();
    p.va = p.map ? static_cast<uintptr_t>(p.map->getVirtualAddress()) : 0;
    return p.va != 0;
}
// thor-input=2/3 only: one writable, uncached 4 KiB page. Called for TLMM pins on the write allow-list and for SE4, nothing else.
bool mapPageRW(uint64_t phys, Page &p) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, 0x1000);
    if (!memory) return false;
    p.map = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    p.va = p.map ? static_cast<uintptr_t>(p.map->getVirtualAddress()) : 0;
    return p.va != 0;
}
void unmapPage(Page &p) {if (p.map) p.map->release(); p.map = nullptr; p.va = 0;}
inline uint32_t rd(const Page &p, uint32_t off) {return *reinterpret_cast<volatile uint32_t *>(p.va + (off & 0xfffu));}

uint32_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000ull);}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}

// thor-tlmm-dump: one snapshot (s = 0 A, 1 B) of every readable TLMM pin. Loads only: each page is mapped read-only and uncached
// (mapPage), read twice (CTL, IO), unmapped. A pin outside thor_tlmm_readable / thor_in_pin_allowed is never mapped.
void tlmmSnapshot(unsigned s) {
    if (s >= THOR_TLMM_NSNAP) return;
    volatile uint32_t *m = tm + TTD_SNAP + s * TTD_SNAP_WORDS;
    volatile uint32_t *w = td + s * THOR_TLMM_NPINS * 2u;
    m[TTD_T_MS] = uptimeMs();
    const uint64_t t0 = uptimeUs();
    uint32_t valid[THOR_TLMM_VALID_WORDS] = {};
    unsigned read = 0, fail = 0;
    for (int p = thor_tlmm_next(-1); p >= 0; p = thor_tlmm_next(p)) {
        const unsigned pin = static_cast<unsigned>(p);
        if (!thor_tlmm_readable(pin) || !thor_in_pin_allowed(pin)) continue;   // never reached (thor_tlmm_next skips them)
        Page page;
        if (!mapPage(thor_in_tlmm_page(pin), page)) {unmapPage(page); ++fail; continue;}
        w[2u * pin] = rd(page, THOR_IN_TLMM_CTL);
        w[2u * pin + 1u] = rd(page, THOR_IN_TLMM_IO);
        unmapPage(page);
        valid[pin / 32u] |= 1u << (pin % 32u);
        ++read;
    }
    for (unsigned i = 0; i < THOR_TLMM_VALID_WORDS; ++i) m[TTD_VALID + i] = valid[i];
    m[TTD_READ] = read;
    m[TTD_FAIL] = fail;
    m[TTD_US] = static_cast<uint32_t>(uptimeUs() - t0);
    tm[TTD_FLAGS] = tm[TTD_FLAGS] | (s ? THOR_TLMM_F_B : THOR_TLMM_F_A);
}

// GCC pages: every word the survey reads lies in one of these five.
enum {G_VOTE, G_S3, G_S4, G_S7, G_HALT, G_PAGES};
constexpr uint64_t kGccPage[G_PAGES] = {THOR_IN_GCC_BASE + 0x52000, THOR_IN_GCC_BASE + 0x17000, THOR_IN_GCC_BASE + 0x18000,
                                        THOR_IN_GCC_BASE + 0x1e000, THOR_IN_GCC_BASE + 0x23000};
static_assert((THOR_IN_GCC_VOTE1 & ~0xfffu) == 0x52000 && (THOR_IN_GCC_VOTE2 & ~0xfffu) == 0x52000, "vote page");
static_assert((THOR_IN_S3_CBCR & ~0xfffu) == 0x17000 && (THOR_IN_S3_RCG & ~0xfffu) == 0x17000, "S3 page");
static_assert((THOR_IN_S4_CBCR & ~0xfffu) == 0x18000 && ((THOR_IN_S4_RCG + THOR_IN_RCG_DFSR) & ~0xfffu) == 0x18000, "S4 page");
static_assert((THOR_IN_S7_CBCR & ~0xfffu) == 0x1e000 && ((THOR_IN_S7_RCG + THOR_IN_RCG_DFSR) & ~0xfffu) == 0x1e000, "S7 page");
static_assert((THOR_IN_W1_CORE2X & ~0xfffu) == 0x23000 && (THOR_IN_W2_CORE2X & ~0xfffu) == 0x23000 &&
              (THOR_IN_W2_CORE & ~0xfffu) == 0x23000 && (THOR_IN_HUB_SAHB & ~0xfffu) == 0x23000, "halt page");

Page gGcc[G_PAGES], gPin[THOR_IN_NPINS], gKey, gLid;

// One engine: map its page and read the six registers only when the gate says every branch runs.
void engine(unsigned index, uint64_t base, uint32_t gate) {
    volatile uint32_t *e = sv + TIS_SE + index * TIS_SE_WORDS;
    if (!(gate & THOR_IN_GATE_READ)) {e[0] = gate; return;}
    Page se;
    if (!mapPage(base, se)) {e[0] = gate | THOR_IN_GATE_NOMAP; sv[TIS_MAPFAIL] = sv[TIS_MAPFAIL] | (1u << (24 + index)); return;}
    e[0] = gate;
    e[1] = rd(se, THOR_IN_GENI_FW_REV);
    e[2] = rd(se, THOR_IN_GENI_IF_DISABLE);
    e[3] = rd(se, THOR_IN_GENI_STATUS);
    e[4] = rd(se, THOR_IN_GENI_CLK_CFG);
    e[5] = rd(se, THOR_IN_GENI_SCL);
    e[6] = rd(se, THOR_IN_GENI_DMA_IF_EN);
    unmapPage(se);
}

int survey() {
    for (unsigned g = 0; g < G_PAGES; ++g)
        if (!mapPage(kGccPage[g], gGcc[g])) {sv[TIS_MAPFAIL] = sv[TIS_MAPFAIL] | (1u << g); return -10;}
    for (unsigned i = 0; i < THOR_IN_NPINS; ++i)
        if (!thor_in_pin_allowed(kPins[i]) || !mapPage(thor_in_tlmm_page(kPins[i]), gPin[i])) {
            sv[TIS_MAPFAIL] = sv[TIS_MAPFAIL] | (1u << (8 + i));
            return -11;
        }
    sv[TIS_T_MS] = uptimeMs();
    const uint32_t v1 = rd(gGcc[G_VOTE], THOR_IN_GCC_VOTE1), v2 = rd(gGcc[G_VOTE], THOR_IN_GCC_VOTE2);
    sv[TIS_VOTE1] = v1; sv[TIS_VOTE2] = v2;
    // QUP1 SE4 and its wrapper.
    sv[TIS_S4] = rd(gGcc[G_S4], THOR_IN_S4_CBCR);
    sv[TIS_W1_CORE2X] = rd(gGcc[G_HALT], THOR_IN_W1_CORE2X);
    sv[TIS_W1_CORE] = rd(gGcc[G_HALT], THOR_IN_W1_CORE);
    sv[TIS_W1_MAHB] = rd(gGcc[G_HALT], THOR_IN_W1_MAHB);
    sv[TIS_W1_SAHB] = rd(gGcc[G_HALT], THOR_IN_W1_SAHB);
    sv[TIS_S4_RCG_CMD] = rd(gGcc[G_S4], THOR_IN_S4_RCG + THOR_IN_RCG_CMD);
    sv[TIS_S4_RCG_CFG] = rd(gGcc[G_S4], THOR_IN_S4_RCG + THOR_IN_RCG_CFG);
    sv[TIS_S4_RCG_DFSR] = rd(gGcc[G_S4], THOR_IN_S4_RCG + THOR_IN_RCG_DFSR);
    // QUP2 SE7 and its wrapper.
    sv[TIS_S7] = rd(gGcc[G_S7], THOR_IN_S7_CBCR);
    sv[TIS_W2_CORE2X] = rd(gGcc[G_HALT], THOR_IN_W2_CORE2X);
    sv[TIS_W2_CORE] = rd(gGcc[G_HALT], THOR_IN_W2_CORE);
    sv[TIS_W2_MAHB] = rd(gGcc[G_HALT], THOR_IN_W2_MAHB);
    sv[TIS_W2_SAHB] = rd(gGcc[G_HALT], THOR_IN_W2_SAHB);
    sv[TIS_S7_RCG_CMD] = rd(gGcc[G_S7], THOR_IN_S7_RCG + THOR_IN_RCG_CMD);
    sv[TIS_S7_RCG_CFG] = rd(gGcc[G_S7], THOR_IN_S7_RCG + THOR_IN_RCG_CFG);
    sv[TIS_S7_RCG_DFSR] = rd(gGcc[G_S7], THOR_IN_S7_RCG + THOR_IN_RCG_DFSR);
    // I2C hub SE3 (its RCG is not DFS: no DFSR read).
    sv[TIS_S3] = rd(gGcc[G_S3], THOR_IN_S3_CBCR);
    sv[TIS_HUB_CORE] = rd(gGcc[G_HALT], THOR_IN_HUB_CORE);
    sv[TIS_HUB_SAHB] = rd(gGcc[G_HALT], THOR_IN_HUB_SAHB);
    sv[TIS_S3_RCG_CMD] = rd(gGcc[G_S3], THOR_IN_S3_RCG + THOR_IN_RCG_CMD);
    sv[TIS_S3_RCG_CFG] = rd(gGcc[G_S3], THOR_IN_S3_RCG + THOR_IN_RCG_CFG);
    // TLMM.
    for (unsigned i = 0; i < THOR_IN_NPINS; ++i) {
        sv[TIS_PINS + 2 * i] = rd(gPin[i], THOR_IN_TLMM_CTL);
        sv[TIS_PINS + 2 * i + 1] = rd(gPin[i], THOR_IN_TLMM_IO);
    }
    // Engines: every branch the engine needs, against its own vote word.
    {
        const uint32_t cb[5] = {sv[TIS_S4], sv[TIS_W1_CORE2X], sv[TIS_W1_CORE], sv[TIS_W1_MAHB], sv[TIS_W1_SAHB]};
        const uint32_t vo[5] = {v1, v1, v1, v1, v1};
        const uint32_t bit[5] = {THOR_IN_V1_S4, THOR_IN_V1_W1_CORE2X, THOR_IN_V1_W1_CORE, THOR_IN_V1_W1_MAHB, THOR_IN_V1_W1_SAHB};
        engine(0, THOR_IN_SE4_BASE, thor_in_engine_gate(cb, vo, bit, 5));
    }
    {
        const uint32_t cb[5] = {sv[TIS_S7], sv[TIS_W2_CORE2X], sv[TIS_W2_CORE], sv[TIS_W2_MAHB], sv[TIS_W2_SAHB]};
        const uint32_t vo[5] = {v2, v2, v2, v2, v2};
        const uint32_t bit[5] = {THOR_IN_V2_S7, THOR_IN_V2_W2_CORE2X, THOR_IN_V2_W2_CORE, THOR_IN_V2_W2_MAHB, THOR_IN_V2_W2_SAHB};
        engine(1, THOR_IN_SE7_BASE, thor_in_engine_gate(cb, vo, bit, 5));
    }
    {
        const uint32_t cb[3] = {sv[TIS_S3], sv[TIS_HUB_CORE], sv[TIS_HUB_SAHB]};
        const uint32_t vo[3] = {v1, v1, v1};
        const uint32_t bit[3] = {THOR_IN_V1_S3, THOR_IN_V1_HUB_CORE, THOR_IN_V1_HUB_SAHB};
        engine(2, THOR_IN_SE3_BASE, thor_in_engine_gate(cb, vo, bit, 3));
    }
    // Keep only the two polled pins' pages; drop the GCC and the other pin pages.
    for (unsigned i = 0; i < THOR_IN_NPINS; ++i) {
        if (kPins[i] == THOR_IN_PIN_KEY) {gKey = gPin[i]; gPin[i] = Page();}
        else if (kPins[i] == THOR_IN_PIN_LID) {gLid = gPin[i]; gPin[i] = Page();}
        else unmapPage(gPin[i]);
    }
    for (unsigned g = 0; g < G_PAGES; ++g) unmapPage(gGcc[g]);
    return gKey.va && gLid.va ? 0 : -12;
}

volatile uint32_t gInflight;
void sendHome(void *, wait_result_t) {
    // thor-input=3, 4, 5 and 6: Mission Control (the NativeHidInput chord bit); 1 and 2: Home, as before.
    const bool chord = gMode == 3 || gMode == 4 || mode5();
    const uint32_t mask = chord ? THOR_IN_CHORD_MASK : THOR_IN_HOME_MASK, ms = chord ? THOR_IN_CHORD_MS : THOR_IN_HOME_MS;
    if (sheng_buttons_press && sheng_buttons_press(mask, ms))
        __atomic_fetch_add(&kv[TIK_SINK_TRUE], 1u, __ATOMIC_RELAXED);
    else __atomic_fetch_add(&kv[TIK_SINK_FALSE], 1u, __ATOMIC_RELAXED);
    __atomic_fetch_sub(&gInflight, 1u, __ATOMIC_RELEASE);
}
void pressed() {
    const uint32_t n = __atomic_add_fetch(&gInflight, 1u, __ATOMIC_ACQ_REL);
    if (n > THOR_IN_MAX_INFLIGHT) {__atomic_fetch_sub(&gInflight, 1u, __ATOMIC_RELEASE); kv[TIK_DROPPED] = kv[TIK_DROPPED] + 1; return;}
    if (n > kv[TIK_INFLIGHT_MAX]) kv[TIK_INFLIGHT_MAX] = n;
    thread_t thread = nullptr;
    if (kernel_thread_start(sendHome, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else {__atomic_fetch_sub(&gInflight, 1u, __ATOMIC_RELEASE); kv[TIK_SPAWN_FAIL] = kv[TIK_SPAWN_FAIL] + 1;}
}

// ---- thor-input=2 ----
// TLMM stores. The pin is a template argument so every call site is checked against the allow-list at compile time; the run-time
// check repeats it against the page's own pin before each store. Nothing else in this file stores to a TLMM page: tlmmStore for
// 41/17/24 (never 44/45) and muxStore (thor-input=3) for 44/45 only.
struct PinPage {Page page; unsigned pin = ~0u;};
uint32_t gRefusedStores;
bool tlmmStore(const PinPage &p, uint32_t off, uint32_t value) {
    if (!thor_in_plain_write_pin_allowed(p.pin) || !p.page.va || (off != THOR_IN_TLMM_CTL && off != THOR_IN_TLMM_IO)) {++gRefusedStores; return false;}
    *reinterpret_cast<volatile uint32_t *>(p.page.va + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}
template <unsigned Pin> bool mapWritePin(PinPage &p) {
    static_assert(THOR_IN_PLAIN_WRITE_PIN_ALLOWED(Pin) && THOR_IN_PIN_ALLOWED(Pin), "TLMM pin not on the plain write allow-list");
    if (!thor_in_plain_write_pin_allowed(Pin)) return false;
    p.pin = Pin;
    return mapPageRW(thor_in_tlmm_page(Pin), p.page);
}
// thor-input=3: 44/45 pages for the mux test. The only stores to them are muxStore's: CTL, and only the original CTL with func cleared
// or the exact original (thor_in_mux_value_ok, host-tested).
uint32_t gMuxRefused;
template <unsigned Pin> bool mapMuxPin(PinPage &p) {
    static_assert(THOR_IN_MUX_PIN(Pin) && THOR_IN_WRITE_PIN_ALLOWED(Pin) && THOR_IN_PIN_ALLOWED(Pin), "not a mux-test pin");
    if (!thor_in_mux_pin_allowed(Pin)) return false;
    p.pin = Pin;
    return mapPageRW(thor_in_tlmm_page(Pin), p.page);
}
template <unsigned Pin> bool muxStore(const PinPage &p, uint32_t original, uint32_t value) {
    static_assert(THOR_IN_MUX_PIN(Pin) && THOR_IN_WRITE_PIN_ALLOWED(Pin) && THOR_IN_PIN_ALLOWED(Pin), "not a mux-test pin");
    if (p.pin != Pin || !thor_in_mux_pin_allowed(p.pin) || !p.page.va || !thor_in_mux_value_ok(original, value)) {++gMuxRefused; return false;}
    *reinterpret_cast<volatile uint32_t *>(p.page.va + THOR_IN_TLMM_CTL) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}
template <unsigned Pin> bool mapReadPin(Page &p) {
    static_assert(THOR_IN_PIN_ALLOWED(Pin), "reserved TLMM pin");
    return mapPage(thor_in_tlmm_page(Pin), p);
}

// W1/W2: the pull field of a GPIO input to pull-up; everything else in CTL as read. Records CTL/IO before and after.
bool pullUp(PinPage &p, unsigned at, uint32_t done, uint32_t refused) {
    const uint32_t ctl = rd(p.page, THOR_IN_TLMM_CTL), io = rd(p.page, THOR_IN_TLMM_IO);
    wv[at] = ctl; wv[at + 1] = io;
    bool ok = false;
    if (thor_in_is_gpio_input(ctl) && tlmmStore(p, THOR_IN_TLMM_CTL, thor_in_ctl_with_pull(ctl, THOR_IN_PULL_UP))) ok = true;
    wv[TIW_FLAGS] = wv[TIW_FLAGS] | (ok ? done : refused);
    IOSleep(1);   // let the pad settle before the after-read
    wv[at + 2] = rd(p.page, THOR_IN_TLMM_CTL); wv[at + 3] = rd(p.page, THOR_IN_TLMM_IO);
    return ok;
}

// ---- thor-input=4: the rail votes ----
// One window of len bytes, uncached; read-only unless rw. Only the cmd-db (read-only) and the RSC DRV 2 window (rw) use it.
struct Window {IOMemoryMap *map = nullptr; uintptr_t va = 0; uint32_t len = 0;};
bool mapWin(uint64_t phys, uint32_t len, bool rw, Window &w) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, len);
    if (!memory) return false;
    const IOOptionBits ro = rw ? 0u : static_cast<IOOptionBits>(kIOMapReadOnly);
    w.map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | ro);
    memory->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    w.len = w.va ? len : 0;
    return w.va != 0;
}
void unmapWin(Window &w) {if (w.map) w.map->release(); w.map = nullptr; w.va = 0; w.len = 0;}
inline uint32_t rdw(const Window &w, uint32_t off) {
    return off + 4u <= w.len ? *reinterpret_cast<volatile uint32_t *>(w.va + off) : 0u;
}

uint32_t gRailRefused;
// The only RSC store in this file. off is relative to the TCS block; thor_in_rsc_store_ok admits only the TCS 2 registers and values of
// one single-command active request for (cmdAddress, cmdValue) and of its finish, and keeps block + off inside the 64 KiB window.
bool rscStore(const Window &rsc, const QcomRscLayout &l, unsigned tcs, uint32_t off, uint32_t value, uint32_t cmdAddress, uint32_t cmdValue) {
    if (!rsc.va || rsc.len != THOR_IN_RSC_BYTES || tcs != THOR_IN_RAIL_TCS ||
        !thor_in_rsc_store_ok(&l, tcs, off, value, cmdAddress, cmdValue) || THOR_IN_RSC_TCS_BLOCK + off + 4u > rsc.len) {
        ++gRailRefused;
        return false;
    }
    *reinterpret_cast<volatile uint32_t *>(rsc.va + THOR_IN_RSC_TCS_BLOCK + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

// IO of 44, 45, 17, 25 through read-only pages.
struct RailPins {Page p44, p45, p17, p25;};
bool mapRailPins(RailPins &r) {
    return mapReadPin<THOR_IN_PIN_SDA>(r.p44) && mapReadPin<THOR_IN_PIN_SCL>(r.p45) && mapReadPin<THOR_IN_PIN_LID>(r.p17) &&
           mapReadPin<THOR_IN_PIN_TS_IRQ>(r.p25);
}
void unmapRailPins(RailPins &r) {unmapPage(r.p44); unmapPage(r.p45); unmapPage(r.p17); unmapPage(r.p25);}
uint32_t railIo(const RailPins &r) {
    return thor_in_rail_io_word(rd(r.p44, THOR_IN_TLMM_IO), rd(r.p45, THOR_IN_TLMM_IO), rd(r.p17, THOR_IN_TLMM_IO), rd(r.p25, THOR_IN_TLMM_IO));
}

// One request (rail = thor_in_rail_allow index, request index q) through TCS 2. Returns its result word; *stop when no further request
// may follow. Entries 0/1 (ldob15/ldob12, the same names and pairs as thor_in_rail_names x thor_in_rail_reqs) only in thor-input=4;
// entry 2 (ldob14) only in thor-input=5 (and 6) and only at THOR_IN_L14_ADDR.
uint32_t railRequest(const Window &rsc, const QcomRscLayout &l, unsigned rail, uint32_t resource, unsigned q, bool *stop) {
    constexpr unsigned tcs = THOR_IN_RAIL_TCS;
    static_assert(tcs == 2u, "TCS 2");
    if (rail >= THOR_IN_NRAIL_ALLOW || q >= THOR_IN_NRAIL_REQS) {++gRailRefused; *stop = true; return 0;}
    if ((rail == THOR_IN_RAIL_L14) != mode5() || (rail == THOR_IN_RAIL_L14 && resource != THOR_IN_L14_ADDR) ||
        (rail != THOR_IN_RAIL_L14 && gMode != 4)) {++gRailRefused; *stop = true; return 0;}
    const char *const name = thor_in_rail_allow[rail].name;
    const uint32_t off = thor_in_rail_allow[rail].reqs[q].offset, value = thor_in_rail_allow[rail].reqs[q].value;
    if (!thor_in_rail_request_ok(name, off, value) || !thor_in_rail_address_ok(resource)) {++gRailRefused; *stop = true; return 0;}
    uint32_t address = resource + off, data = value;
    const uint32_t tb = THOR_IN_RSC_TCS_BLOCK + l.tcs_stride * tcs;
    // Free: RSC_DRV_STATUS bit 0 set (idle, as Linux v5.4 tcs_is_free and ThermalProbe.cpp ddrpin read it; bs84 read 1 on every TCS).
    // A request that did not complete leaves it 0, so nothing more is sent after it. Up to THOR_IN_RAIL_IDLE_US for the bit to return.
    {
        unsigned waited = 0;
        while (!(rdw(rsc, tb + l.status) & 1u) && waited < THOR_IN_RAIL_IDLE_US) {IODelay(50); waited += 50;}
        if (!(rdw(rsc, tb + l.status) & 1u)) {rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_BUSY; *stop = true; return 0;}
    }
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_active_request(&l, tcs, &address, &data, 1, w, 16);
    if (n != 9u) {++gRailRefused; *stop = true; return 0;}   // 3 command writes + 6 for one command
    const uint32_t statusOff = THOR_IN_RSC_TCS_BLOCK + thor_in_rsc_cmd_status_off(&l), bit = 1u << tcs;
    uint32_t before = 0;
    bool sent = true;
    for (unsigned i = 0; i < n && sent; ++i) {
        if (i == n - 1) before = rdw(rsc, statusOff);   // just before the trigger
        sent = rscStore(rsc, l, tcs, w[i].offset, w[i].value, address, data);
    }
    uint32_t status = 0, us = 0;
    bool irq = false, cleared = !(before & THOR_IN_RSC_CMD_COMPL);   // a completed bit left from before counts only once seen clear
    if (sent) {
        const uint64_t t0 = uptimeUs();
        for (;;) {
            irq = (rdw(rsc, THOR_IN_RSC_TCS_BLOCK + l.irq_status) & bit) != 0;
            status = rdw(rsc, statusOff);
            us = static_cast<uint32_t>(uptimeUs() - t0);
            if (!(status & THOR_IN_RSC_CMD_COMPL)) cleared = true;
            if (irq || ((status & THOR_IN_RSC_CMD_COMPL) && cleared)) break;
            if (us >= THOR_IN_RAIL_POLL_MS * 1000u) break;
            IODelay(50);
        }
    } else *stop = true;
    // Back to idle whether or not it completed (as AdspProbe vote does): irq_clear, control 0, cmd_enable 0.
    const unsigned m = qcom_rpmh_finish(&l, tcs, w, 16);
    for (unsigned i = 0; i < m; ++i) rscStore(rsc, l, tcs, w[i].offset, w[i].value, address, data);
    const uint32_t word = thor_in_rail_req_word(us, irq, status, sent, cleared ? 0u : before);
    if (sent && !thor_in_rail_req_done(word)) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NOT_DONE;
    return word;
}

// One rail step: the three requests of allow-table entry rail under the TCS 2 owner lock, 10 ms, then the pins, into step slot (0 or 1).
// Returns true when all three went out.
bool railStep(const Window &rsc, const QcomRscLayout &l, unsigned slot, unsigned rail, uint32_t resource, const RailPins &pins) {
    if (slot >= THOR_IN_NRAILS) {++gRailRefused; rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_REFUSED; return false;}
    volatile uint32_t *st = rv + TIR_STEP + slot * TIR_STEP_WORDS;
    st[0] = resource;
    bool stop = false;
    unsigned sentCount = 0;
    {
        AppsSmmuLock owner;   // TCS 2 is shared with the S9U keyboard/mic/USB/video rails (all off on Thor)
        if (!owner.ready() || !sm8550_apps_smmu_lock) {rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NO_LOCK; return false;}
        for (unsigned q = 0; q < THOR_IN_NRAIL_REQS && !stop; ++q) {
            st[1 + q] = railRequest(rsc, l, rail, resource, q, &stop);
            if (st[1 + q] & THOR_IN_RQ_SENT) ++sentCount;
        }
    }
    IOSleep(THOR_IN_RAIL_SETTLE_MS);
    st[4] = railIo(pins);
    rv[TIR_REFUSED] = gRailRefused;
    if (gRailRefused) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_REFUSED;
    return sentCount == THOR_IN_NRAIL_REQS;
}

// R1 and, when a line is still low, R2. Called from writes() between W2 and W3, thor-input=4 only.
int railPart() {
    rv[TIR_STATE] = 1;
    rv[TIR_T_MS] = uptimeMs();
    RailPins pins;
    if (!mapRailPins(pins)) {unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_PIN_MAP; return -50;}
    rv[TIR_IO0] = railIo(pins);
    // Command DB: copied through a read-only map, held only for the two lookups.
    uint32_t resource[THOR_IN_NRAILS] = {0, 0};
    {
        struct Copy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(THOR_IN_CMD_DB_BYTES)); ~Copy() {if (bytes) IOFreeData(bytes, THOR_IN_CMD_DB_BYTES);}} copy;
        Window db;
        if (!copy.bytes || !mapWin(THOR_IN_CMD_DB_BASE, THOR_IN_CMD_DB_BYTES, false, db)) {
            unmapWin(db); unmapRailPins(pins);
            rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NO_DB;
            return -51;
        }
        for (uint32_t i = 0; i < THOR_IN_CMD_DB_BYTES; i += 4) {const uint32_t v = rdw(db, i); memcpy(copy.bytes + i, &v, 4);}
        unmapWin(db);
        uint32_t magic;
        memcpy(&magic, copy.bytes + 4, 4);
        rv[TIR_MAGIC] = magic;
        if (magic != QCOM_CMD_DB_MAGIC) {unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_BAD_MAGIC; return -52;}
        static const uint32_t missing[THOR_IN_NRAILS] = {THOR_IN_R_NO_L15, THOR_IN_R_NO_L12};
        bool ok = true;
        for (unsigned r = 0; r < THOR_IN_NRAILS; ++r) {
            QcomRpmhResource res;
            if (qcom_cmd_db_find(copy.bytes, THOR_IN_CMD_DB_BYTES, thor_in_rail_names[r], &res) || !thor_in_rail_address_ok(res.address)) {
                rv[TIR_FLAGS] = rv[TIR_FLAGS] | missing[r];
                ok = false;
            } else {
                resource[r] = res.address;
                rv[TIR_STEP + r * TIR_STEP_WORDS] = res.address;
            }
        }
        if (!ok) {unmapRailPins(pins); return -53;}
    }
    Window rsc;
    if (!mapWin(THOR_IN_RSC_DRV, THOR_IN_RSC_BYTES, true, rsc)) {unmapWin(rsc); unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NO_RSC; return -54;}
    const uint32_t drvId = rdw(rsc, 0);
    rv[TIR_DRV_ID] = drvId;
    const QcomRscLayout l = qcom_rsc_layout(drvId);
    {
        const uint32_t tb = THOR_IN_RSC_TCS_BLOCK + l.tcs_stride * THOR_IN_RAIL_TCS;
        rv[TIR_TCS_PRE] = (rdw(rsc, tb + l.status) & 0xffu) | (rdw(rsc, tb + l.control) & 0xffu) << 8 | (rdw(rsc, tb + l.cmd_enable) & 0xffffu) << 16;
        rv[TIR_IRQ_EN] = rdw(rsc, THOR_IN_RSC_TCS_BLOCK + 0);   // RSC_DRV_IRQ_ENABLE, read only
    }
    int rc = 2;
    // R1: ldob15.
    const bool r1 = railStep(rsc, l, 0, 0, resource[0], pins);
    if (r1) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_R1;
    // R2: ldob12, only when R1 went out and SDA, SCL or the lid still reads low.
    const uint32_t io1 = rv[TIR_STEP + 4];
    if (!r1) {rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_R2_NOT_RUN; rc = -55;}
    else if (thor_in_rail_r2_needed(r1, io1 & 0xfu, (io1 >> 4) & 0xfu, (io1 >> 8) & 0xfu)) {
        if (railStep(rsc, l, 1, 1, resource[1], pins)) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_R2;
        else rc = -56;
    } else rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_R2_SKIPPED;
    unmapWin(rsc);
    unmapRailPins(pins);
    rv[TIR_REFUSED] = gRailRefused;
    if (gRailRefused) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_REFUSED;
    return rc;
}

// thor-input=5: ldob14 only. Called from writes() between W2 and W3, thor-input=5 only. Step 0 holds the cmd-db address, the three
// request words and IO 10 ms after; TIR_IO50 IO another 50 ms later.
int railPart5() {
    rv[TIR_STATE] = 1;
    rv[TIR_T_MS] = uptimeMs();
    rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_MODE5;
    RailPins pins;
    if (!mapRailPins(pins)) {unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_PIN_MAP; return -50;}
    rv[TIR_IO0] = railIo(pins);
    // Command DB: copied through a read-only map, held only for the one lookup.
    uint32_t resource = 0;
    {
        struct Copy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(THOR_IN_CMD_DB_BYTES)); ~Copy() {if (bytes) IOFreeData(bytes, THOR_IN_CMD_DB_BYTES);}} copy;
        Window db;
        if (!copy.bytes || !mapWin(THOR_IN_CMD_DB_BASE, THOR_IN_CMD_DB_BYTES, false, db)) {
            unmapWin(db); unmapRailPins(pins);
            rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NO_DB;
            return -51;
        }
        for (uint32_t i = 0; i < THOR_IN_CMD_DB_BYTES; i += 4) {const uint32_t v = rdw(db, i); memcpy(copy.bytes + i, &v, 4);}
        unmapWin(db);
        uint32_t magic;
        memcpy(&magic, copy.bytes + 4, 4);
        rv[TIR_MAGIC] = magic;
        if (magic != QCOM_CMD_DB_MAGIC) {unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_BAD_MAGIC; return -52;}
        QcomRpmhResource res;
        if (qcom_cmd_db_find(copy.bytes, THOR_IN_CMD_DB_BYTES, thor_in_rail_allow[THOR_IN_RAIL_L14].name, &res) ||
            !thor_in_rail_address_ok(res.address)) {
            unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NO_L14; return -53;
        }
        rv[TIR_STEP] = res.address;   // logged whatever it is
        if (res.address != THOR_IN_L14_ADDR) {unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_L14_ADDR; return -57;}
        resource = res.address;
    }
    Window rsc;
    if (!mapWin(THOR_IN_RSC_DRV, THOR_IN_RSC_BYTES, true, rsc)) {unmapWin(rsc); unmapRailPins(pins); rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_NO_RSC; return -54;}
    const uint32_t drvId = rdw(rsc, 0);
    rv[TIR_DRV_ID] = drvId;
    const QcomRscLayout l = qcom_rsc_layout(drvId);
    {
        const uint32_t tb = THOR_IN_RSC_TCS_BLOCK + l.tcs_stride * THOR_IN_RAIL_TCS;
        rv[TIR_TCS_PRE] = (rdw(rsc, tb + l.status) & 0xffu) | (rdw(rsc, tb + l.control) & 0xffu) << 8 | (rdw(rsc, tb + l.cmd_enable) & 0xffffu) << 16;
        rv[TIR_IRQ_EN] = rdw(rsc, THOR_IN_RSC_TCS_BLOCK + 0);   // RSC_DRV_IRQ_ENABLE, read only
    }
    int rc = 2;
    if (railStep(rsc, l, 0, THOR_IN_RAIL_L14, resource, pins)) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_L14;   // IO 10 ms after: step 0
    else rc = -55;
    unmapWin(rsc);
    IOSleep(THOR_IN_RAIL14_EXTRA_MS);
    rv[TIR_IO50] = railIo(pins);   // 60 ms after the last request (10 + 50), sent or not
    unmapRailPins(pins);
    rv[TIR_REFUSED] = gRailRefused;
    if (gRailRefused) rv[TIR_FLAGS] = rv[TIR_FLAGS] | THOR_IN_R_REFUSED;
    return rc;
}

// W3 and the reads around it. Returns 1 when the release ran, with *stuck set from the SDA/SCL levels before and after.
int writes(int *stuck) {
    *stuck = 0;
    PinPage key, lid, rst;
    Page irq, sda, scl;
    if (!mapWritePin<THOR_IN_PIN_KEY>(key) || !mapWritePin<THOR_IN_PIN_LID>(lid) || !mapWritePin<THOR_IN_PIN_TS_RESET>(rst) ||
        !mapReadPin<THOR_IN_PIN_TS_IRQ>(irq) || !mapReadPin<THOR_IN_PIN_SDA>(sda) || !mapReadPin<THOR_IN_PIN_SCL>(scl)) {
        unmapPage(key.page); unmapPage(lid.page); unmapPage(rst.page); unmapPage(irq); unmapPage(sda); unmapPage(scl);
        return -2;
    }
    wv[TIW_T_MS] = uptimeMs();
    pullUp(key, TIW_41, THOR_IN_W_41, THOR_IN_W_41_REFUSED);   // W1
    pullUp(lid, TIW_17, THOR_IN_W_17, THOR_IN_W_17_REFUSED);   // W2
    // thor-input=4: the rail votes, before W3 (and before the SDA/SCL reads the stuck rule uses).
    if (gMode == 4) {const int r = railPart(); rv[TIR_STATE] = static_cast<uint32_t>(r);}
    else if (mode5()) {const int r = railPart5(); rv[TIR_STATE] = static_cast<uint32_t>(r);}   // thor-input=5 and 6: ldob14 only
    // W3.
    const uint32_t ctl = rd(rst.page, THOR_IN_TLMM_CTL), io = rd(rst.page, THOR_IN_TLMM_IO);
    wv[TIW_24] = ctl; wv[TIW_24 + 1] = io;
    wv[TIW_SDA0] = rd(sda, THOR_IN_TLMM_IO); wv[TIW_SCL0] = rd(scl, THOR_IN_TLMM_IO);
    wv[TIW_PULL24] = THOR_IN_TS_RESET_PULL;
    int ran = 0;
    if (thor_in_is_gpio(ctl)) {
        thor_in_op ops[THOR_IN_RESET_OPS];
        const unsigned n = thor_in_reset_plan(ctl, io, ops);
        ran = 1;
        for (unsigned i = 0; i < n && ran; ++i) {
            if (ops[i].kind == THOR_IN_OP_SLEEP) IOSleep(ops[i].value);
            else ran = tlmmStore(rst, ops[i].kind == THOR_IN_OP_IO ? THOR_IN_TLMM_IO : THOR_IN_TLMM_CTL, ops[i].value);
            if (i == 1) wv[TIW_24_IO_LOW] = rd(rst.page, THOR_IN_TLMM_IO);   // driven low, oe on
        }
    }
    wv[TIW_FLAGS] = wv[TIW_FLAGS] | (ran ? THOR_IN_W_24 : THOR_IN_W_24_REFUSED);
    wv[TIW_24 + 2] = rd(rst.page, THOR_IN_TLMM_CTL); wv[TIW_24 + 3] = rd(rst.page, THOR_IN_TLMM_IO);
    wv[TIW_SDA1] = rd(sda, THOR_IN_TLMM_IO); wv[TIW_SCL1] = rd(scl, THOR_IN_TLMM_IO); wv[TIW_IRQ1] = rd(irq, THOR_IN_TLMM_IO);
    wv[TIW_REFUSED] = gRefusedStores;
    *stuck = thor_in_bus_stuck(wv[TIW_SDA0], wv[TIW_SCL0], wv[TIW_SDA1], wv[TIW_SCL1]);
    if (*stuck) wv[TIW_FLAGS] = wv[TIW_FLAGS] | THOR_IN_W_STUCK;
    unmapPage(key.page); unmapPage(lid.page); unmapPage(rst.page); unmapPage(irq); unmapPage(sda); unmapPage(scl);
    return ran ? 1 : 0;
}

// SE4 register access for GeniI2c: only inside the mapped first page; anything past it is refused and counted.
uint32_t gSeRefused;
uint32_t seRd(void *ctx, uint32_t reg) {
    if (reg >= 0x1000u) {++gSeRefused; return 0;}
    return *reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(ctx) + reg);
}
void seWr(void *ctx, uint32_t reg, uint32_t value) {
    if (reg >= 0x1000u) {++gSeRefused; return;}
    *reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(ctx) + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

// One polled transfer: done or failed within THOR_IN_I2C_XFER_MS, cancel and abort steps included (14 + 3 + 3 ms).
int transfer(GeniI2c &g, uint8_t reg) {
    if (geni_i2c_start_read(&g, reg)) return -1;
    static const uint32_t stageUs[3] = {14000, 3000, 3000};
    for (unsigned stage = 0;; ++stage) {
        const uint64_t end = uptimeUs() + (stage < 3 ? stageUs[stage] : 0);
        while (uptimeUs() < end) {
            const int r = geni_i2c_poll(&g);
            if (r != GeniPending) return r;
            IODelay(20);
        }
        const int r = geni_i2c_timeout(&g);   // cancel, then abort, then give up
        if (r != GeniPending) return r;
        if (stage >= 2) return GeniFailed;
    }
}

// thor-input=6: the identity read's SE4 page and GeniI2c, handed over by i2cPart (gTouchSe.va != 0) and used only by the touch thread.
Page gTouchSe;
GeniI2c gTouchBus;
// SE4 setup and the five reads. Each early stop records its step in TII_STATE.
int i2cPart(int stuck) {
    const uint64_t start = uptimeUs();
    for (unsigned i = 0; i < THOR_IN_FT_NREGS; ++i) iv[TII_VAL + i] = THOR_IN_NOT_READ;
    iv[TII_LEVEL] = 0xff;
    // SE4 as the survey saw it: every branch on, I2C firmware, FIFO interface enabled.
    const volatile uint32_t *e = sv + TIS_SE;
    if (!(e[0] & THOR_IN_GATE_READ)) return -20;
    if (((e[1] >> 8) & 0xffu) != GENI_PROTO_I2C || (e[2] & 1u)) return -21;
    // The S4 DFS level, read only: GCC is never written.
    Page gcc;
    if (!mapPage(kGccPage[G_S4], gcc)) return -22;
    const uint32_t rcg = THOR_IN_S4_RCG & 0xfffu;
    const uint32_t dfsr = rd(gcc, rcg + THOR_IN_RCG_DFSR);
    iv[TII_DFSR] = dfsr;
    for (unsigned l = 0; l < 8; ++l)
        iv[TII_KHZ + l] = static_cast<uint32_t>(tb_dfs_level_hz(rd(gcc, rcg + TB_RCG_PERF_CFG(l)), rd(gcc, rcg + TB_RCG_PERF_M(l)),
                                                                rd(gcc, rcg + TB_RCG_PERF_N(l))) / 1000ull);
    const int level = thor_in_dfs_level(dfsr);
    unmapPage(gcc);
    if (level < 0) return -23;
    iv[TII_LEVEL] = static_cast<uint32_t>(level);
    if (iv[TII_KHZ + level] != THOR_IN_SRC_HZ / 1000ull) return -24;
    Page se;
    if (!mapPageRW(THOR_IN_SE4_BASE, se)) return -25;
    const uintptr_t base = se.va;
    void *ctx = reinterpret_cast<void *>(base);
    int rc = 0;
    do {
        // Live re-check of what the survey saw, plus idle.
        if (((seRd(ctx, GENI_FW_REVISION) >> 8) & 0xffu) != GENI_PROTO_I2C || (seRd(ctx, GENI_IF_DISABLE) & 1u)) {rc = -26; break;}
        if (seRd(ctx, THOR_IN_GENI_STATUS) & 1u) {rc = -27; break;}   // M_GENI_CMD_ACTIVE
        // The SE's own DFS request must already be the running level; it is not written, so no level change can follow.
        iv[TII_SEL0] = seRd(ctx, THOR_IN_GENI_CLK_SEL);
        if ((iv[TII_SEL0] & 7u) != static_cast<uint32_t>(level)) {rc = -28; break;}
        iv[TII_IRQEN0] = seRd(ctx, THOR_IN_GENI_SE_IRQ_EN);
        // geni_se_io_init (LX3:328-343) and qcom_geni_i2c_conf minus CLK_SEL, as KeyboardProbe.cpp:299-307.
        seWr(ctx, THOR_IN_GENI_CGC_CTRL, seRd(ctx, THOR_IN_GENI_CGC_CTRL) | 0x7fu);
        seWr(ctx, THOR_IN_GENI_DMA_GENERAL_CFG, seRd(ctx, THOR_IN_GENI_DMA_GENERAL_CFG) | 0xfu);
        seWr(ctx, THOR_IN_GENI_OUTPUT_CTRL, 0x7fu);
        seWr(ctx, THOR_IN_GENI_FORCE_DEFAULT, 1u);
        seWr(ctx, THOR_IN_GENI_GSI_EVENT_EN, 0);
        seWr(ctx, GENI_CLK_CFG, THOR_IN_I2C_CLK_CFG);
        seWr(ctx, GENI_SCL_COUNTERS, THOR_IN_I2C_SCL);
        iv[TII_CLK1] = seRd(ctx, GENI_CLK_CFG);
        iv[TII_SCL1] = seRd(ctx, GENI_SCL_COUNTERS);
        {
            Page sda, scl;
            if (mapReadPin<THOR_IN_PIN_SDA>(sda) && mapReadPin<THOR_IN_PIN_SCL>(scl)) {
                IODelay(100);
                iv[TII_SDA2] = rd(sda, THOR_IN_TLMM_IO); iv[TII_SCL2] = rd(scl, THOR_IN_TLMM_IO);
            }
            unmapPage(sda); unmapPage(scl);
        }
        GeniI2c g;
        const GeniIo io = {seRd, seWr, ctx};
        uint32_t config = 0;
        const int prep = geni_i2c_prepare(&g, &io, THOR_IN_FT_ADDR, &config);
        // No interrupt is attached: keep the engine's M line off (prepare turned it on); M_IRQ_STATUS still latches for the poll.
        seWr(ctx, THOR_IN_GENI_SE_IRQ_EN, iv[TII_IRQEN0] & ~GENI_SE_M_IRQ_EN);
        iv[TII_PREP] = static_cast<uint32_t>(prep); iv[TII_CONFIG] = config;
        if (prep) {rc = -29; break;}
        static const uint8_t regs[THOR_IN_FT_NREGS] = {THOR_IN_FT_REG_LIST};
        const unsigned budget = thor_in_i2c_budget(stuck);
        for (unsigned i = 0; i < THOR_IN_FT_NREGS && iv[TII_N] < budget; ++i) {
            // Stuck bus: the one transfer is the identity register.
            if (stuck && i != THOR_IN_FT_FW_INDEX) continue;
            if (uptimeUs() - start >= THOR_IN_I2C_TOTAL_MS * 1000ull) {rc = -30; break;}
            iv[TII_N] = iv[TII_N] + 1;
            const int r = transfer(g, regs[i]);
            iv[TII_ERR + i] = static_cast<uint32_t>(r & 0xff) << 8 | g.error;
            iv[TII_ESTAT + i] = g.error_status;
            if (r == GeniDone) iv[TII_VAL + i] = g.data;
        }
        iv[TII_PASS] = iv[TII_VAL + THOR_IN_FT_FW_INDEX] == THOR_IN_FT_FW_EXPECT ? 1u : 0u;
        // thor-input=6: keep the page and the prepared GeniI2c for the touch thread when the identity passed and the bus is idle.
        if (gMode == 6 && iv[TII_PASS] == 1u && rc == 0 && !geni_i2c_busy(&g)) {gTouchBus = g; gTouchSe = se; se = Page();}
    } while (0);
    unmapPage(se);
    {
        Page g2;
        if (mapPage(kGccPage[G_S4], g2)) {iv[TII_DFSR1] = rd(g2, rcg + THOR_IN_RCG_DFSR); unmapPage(g2);}
    }
    iv[TII_MS] = static_cast<uint32_t>((uptimeUs() - start) / 1000ull);
    iv[TII_SE_REFUSED] = gSeRefused;
    return rc;
}

// thor-input=3: the SDA/SCL discriminator. Runs after W3 and before i2cPart, so no SE4 register has been stored to yet.
// Returns the TIM_STATE value. Once a GPIO store has been made, every path goes through the restore.
int muxTest() {
    mv[TIM_T_MS] = uptimeMs();
    // SE4 readable per the survey, and idle now (one read-only load).
    const volatile uint32_t *e = sv + TIS_SE;
    if (!(e[0] & THOR_IN_GATE_READ)) {mv[TIM_FLAGS] = mv[TIM_FLAGS] | THOR_IN_M_SKIP_GATE; return -40;}
    {
        Page se;
        if (!mapPage(THOR_IN_SE4_BASE, se)) {mv[TIM_FLAGS] = mv[TIM_FLAGS] | THOR_IN_M_MAPFAIL; return -41;}
        mv[TIM_SE_STATUS] = rd(se, THOR_IN_GENI_STATUS);
        unmapPage(se);
    }
    if (mv[TIM_SE_STATUS] & 1u) {mv[TIM_FLAGS] = mv[TIM_FLAGS] | THOR_IN_M_SKIP_BUSY; return -42;}   // M_GENI_CMD_ACTIVE
    PinPage sda, scl;
    if (!mapMuxPin<THOR_IN_PIN_SDA>(sda) || !mapMuxPin<THOR_IN_PIN_SCL>(scl)) {
        unmapPage(sda.page); unmapPage(scl.page);
        mv[TIM_FLAGS] = mv[TIM_FLAGS] | THOR_IN_M_MAPFAIL;
        return -43;
    }
    const uint32_t o44 = rd(sda.page, THOR_IN_TLMM_CTL), o45 = rd(scl.page, THOR_IN_TLMM_CTL);
    mv[TIM_CTL44] = o44; mv[TIM_IO44] = rd(sda.page, THOR_IN_TLMM_IO);
    mv[TIM_CTL45] = o45; mv[TIM_IO45] = rd(scl.page, THOR_IN_TLMM_IO);
    // Same CTL as the survey read (pin list index 9 = 44, 10 = 45), func 1, pull-up, oe 0.
    static_assert(kPins[9] == THOR_IN_PIN_SDA && kPins[10] == THOR_IN_PIN_SCL, "survey index of 44/45");
    if (o44 != sv[TIS_PINS + 2 * 9] || o45 != sv[TIS_PINS + 2 * 10] || !thor_in_mux_start_ok(o44) || !thor_in_mux_start_ok(o45)) {
        unmapPage(sda.page); unmapPage(scl.page);
        mv[TIM_FLAGS] = mv[TIM_FLAGS] | THOR_IN_M_SKIP_CTL;
        return -44;
    }
    uint32_t samples = 0, flags = 0;
    const uint64_t t0 = uptimeUs();
    const bool g44 = muxStore<THOR_IN_PIN_SDA>(sda, o44, thor_in_ctl_gpio(o44));
    const bool g45 = g44 && muxStore<THOR_IN_PIN_SCL>(scl, o45, thor_in_ctl_gpio(o45));
    if (g44 && g45) {
        samples |= thor_in_mux_sample_bits(0, rd(sda.page, THOR_IN_TLMM_IO), rd(scl.page, THOR_IN_TLMM_IO));
        IODelay(THOR_IN_MUX_DELAY_US);
        samples |= thor_in_mux_sample_bits(1, rd(sda.page, THOR_IN_TLMM_IO), rd(scl.page, THOR_IN_TLMM_IO));
        IOSleep(THOR_IN_MUX_SLEEP1_MS);
        samples |= thor_in_mux_sample_bits(2, rd(sda.page, THOR_IN_TLMM_IO), rd(scl.page, THOR_IN_TLMM_IO));
        // The 10 ms sample only when the pads have been GPIO for less than THOR_IN_MUX_CUT_US, so the total stays under 20 ms unless
        // the thread itself is held off.
        if (uptimeUs() - t0 < THOR_IN_MUX_CUT_US) {
            IOSleep(THOR_IN_MUX_SLEEP2_MS);
            samples |= thor_in_mux_sample_bits(3, rd(sda.page, THOR_IN_TLMM_IO), rd(scl.page, THOR_IN_TLMM_IO));
        } else flags |= THOR_IN_M_CUT;
    }
    // Restore: whatever was stored, both pins get their exact original CTL.
    if (g44) {
        muxStore<THOR_IN_PIN_SDA>(sda, o44, o44);
        muxStore<THOR_IN_PIN_SCL>(scl, o45, o45);
        const uint64_t gpioUs = uptimeUs() - t0;
        mv[TIM_GPIO_US] = static_cast<uint32_t>(gpioUs);
        if (gpioUs >= THOR_IN_MUX_LIMIT_US) flags |= THOR_IN_M_OVER;
        flags |= THOR_IN_M_RAN;
        uint32_t b44 = rd(sda.page, THOR_IN_TLMM_CTL), b45 = rd(scl.page, THOR_IN_TLMM_CTL);
        if (b44 != o44 || b45 != o45) {
            flags |= THOR_IN_M_REWRITE;
            if (b44 != o44) muxStore<THOR_IN_PIN_SDA>(sda, o44, o44);
            if (b45 != o45) muxStore<THOR_IN_PIN_SCL>(scl, o45, o45);
            b44 = rd(sda.page, THOR_IN_TLMM_CTL); b45 = rd(scl.page, THOR_IN_TLMM_CTL);
            if (b44 != o44 || b45 != o45) flags |= THOR_IN_M_STILL_BAD;
        }
        mv[TIM_BACK44] = b44; mv[TIM_BIO44] = rd(sda.page, THOR_IN_TLMM_IO);
        mv[TIM_BACK45] = b45; mv[TIM_BIO45] = rd(scl.page, THOR_IN_TLMM_IO);
    }
    mv[TIM_SAMPLES] = samples;
    mv[TIM_REFUSED] = gMuxRefused;
    if (gMuxRefused) flags |= THOR_IN_M_REFUSED;
    mv[TIM_FLAGS] = mv[TIM_FLAGS] | flags;
    unmapPage(sda.page); unmapPage(scl.page);
    return g44 && g45 ? 2 : -45;
}

// ---- thor-input=6: the touch thread ----
volatile uint32_t *const tt = native_thor_touch;
uint32_t gTouchRefused;
unsigned gTouchMap = THOR_TOUCH_MAP_DEFAULT;
bool gTouchPoll;
// The touch thread's only SE4 store: thor_touch_store_ok admits exactly the GeniI2c buffered-read stores of a 15-byte frame from 0x00
// at 0x38 (ThorTouch.h lists them); anything else is refused and counted. Then seWr (first page only, dsb).
void touchWr(void *ctx, uint32_t reg, uint32_t value) {
    if (!thor_touch_store_ok(reg, value)) {++gTouchRefused; tt[TT_REFUSED] = gTouchRefused; return;}
    seWr(ctx, reg, value);
}
// One buffered read of len bytes from register reg at 0x38: done or failed, with the identity read's cancel/abort ladder (5 + 3 + 3 ms).
// Frames (reg 0x00, 15 bytes) and the register snapshot (0x80/0x90/0xA0/0xB0, 16 bytes) only; touchWr refuses anything else.
int touchReadRegs(uint8_t reg, uint8_t *buf, uint32_t len) {
    memset(buf, 0, len);
    if (!thor_touch_read_ok(reg, len)) {++gTouchRefused; tt[TT_REFUSED] = gTouchRefused; return -1;}
    if (geni_i2c_start_read_buffer(&gTouchBus, &reg, 1, buf, len)) return -1;
    static const uint32_t stageUs[3] = {THOR_TOUCH_STAGE0_US, THOR_TOUCH_STAGE_US, THOR_TOUCH_STAGE_US};
    for (unsigned stage = 0;; ++stage) {
        const uint64_t end = uptimeUs() + (stage < 3 ? stageUs[stage] : 0);
        while (uptimeUs() < end) {
            const int r = geni_i2c_poll(&gTouchBus);
            if (r != GeniPending) return r;
            IODelay(20);
        }
        const int r = geni_i2c_timeout(&gTouchBus);   // cancel, then abort, then give up
        if (r != GeniPending) return r;
        if (stage >= 2) return GeniFailed;
    }
}
int touchTransfer(void *ctx) {return touchReadRegs(THOR_TOUCH_REG, static_cast<uint8_t *>(ctx), THOR_TOUCH_FRAME_BYTES);}
void touchSleep(void *, unsigned ms) {IOSleep(ms);}
// Register snapshot (T17): 16 bytes from each of 0x80/0x90/0xA0/0xB0, same retry policy as a frame, own counters.
struct SnapCtx {uint8_t reg; uint8_t buf[THOR_TOUCH_SNAP_BYTES];};
int snapTransfer(void *ctx) {SnapCtx *c = static_cast<SnapCtx *>(ctx); return touchReadRegs(c->reg, c->buf, THOR_TOUCH_SNAP_BYTES);}
void touchSnapshot(unsigned which) {
    volatile uint32_t *m = tt + TT_SNAP + which * TT_SNAP_WORDS;
    thor_touch_bus b = {};
    uint32_t ok = 0;
    for (unsigned blk = 0; blk < THOR_TOUCH_SNAP_BLOCKS; ++blk) {
        SnapCtx c = {};
        c.reg = thor_touch_snap_base(blk);
        if (thor_touch_read(&b, snapTransfer, touchSleep, &c)) {ok |= 1u << blk; thor_touch_pack(c.buf, THOR_TOUCH_SNAP_BYTES, m + TT_SNAP_DATA + 4u * blk);}
    }
    m[TT_SNAP_MS] = uptimeMs();
    m[TT_SNAP_OK] = ok;
    m[TT_SNAP_ERR] = b.errors;
    m[TT_SNAP_STATE] = 1;
}

// One frame read: contacts updated, raw extent and touch-downs logged, then published (count 0 once after the last lift).
void touchFrame(thor_touch_state &st, const uint8_t *frame) {
    const uint16_t before = st.active;
    thor_touch_log_frame(tt, frame, uptimeMs());
    const int downs = thor_touch_apply(&st, frame);
    if (downs < 0) {tt[TT_BAD] = tt[TT_BAD] + 1; return;}
    thor_touch_point pts[THOR_TOUCH_POINTS];
    thor_touch_decode(frame, pts);
    for (unsigned i = 0; i < THOR_TOUCH_POINTS; ++i) {
        const thor_touch_point &q = pts[i];
        if (q.type == THOR_TOUCH_EVENT_RESERVED || q.type == THOR_TOUCH_EVENT_UP || q.id >= THOR_TOUCH_MAX_ID) continue;
        if (q.x < tt[TT_XMIN]) tt[TT_XMIN] = q.x;
        if (q.x > tt[TT_XMAX]) tt[TT_XMAX] = q.x;
        if (q.y < tt[TT_YMIN]) tt[TT_YMIN] = q.y;
        if (q.y > tt[TT_YMAX]) tt[TT_YMAX] = q.y;
    }
    for (unsigned id = 0; id < THOR_TOUCH_MAX_ID; ++id) {
        const uint32_t n = tt[TT_DOWN_N];
        if (!(downs & (1 << id)) || n >= THOR_TOUCH_NDOWN) continue;
        tt[TT_DOWN + 2 * n] = st.x[id] | static_cast<uint32_t>(st.y[id]) << 16;
        tt[TT_DOWN + 2 * n + 1] = uptimeMs();
        tt[TT_DOWN_N] = n + 1;
    }
    const unsigned count = thor_touch_count(st.active);
    if (count > tt[TT_MAXPTS]) tt[TT_MAXPTS] = count;
    if (!thor_touch_publish_needed(before, st.active)) return;   // nothing down before or now: no report
    int ids[THOR_TOUCH_MAX_ID], xs[THOR_TOUCH_MAX_ID], ys[THOR_TOUCH_MAX_ID];
    unsigned n = 0;
    for (unsigned id = 0; id < THOR_TOUCH_MAX_ID; ++id) {
        if (!(st.active & (1u << id))) continue;
        if (thor_touch_map(gTouchMap, st.x[id], st.y[id], &xs[n], &ys[n])) tt[TT_OOR] = tt[TT_OOR] + 1;
        ids[n++] = static_cast<int>(id);
    }
    if (thor_panel_dark && thor_panel_dark()) n = 0;   // dark: a finger that was down is lifted, new ones are not reported
    if (!native_touch_publish_mapped) {tt[TT_NOSINK] = tt[TT_NOSINK] + 1; return;}
    native_touch_publish_mapped(n, ids, xs, ys);
    tt[TT_PUBLISHED] = tt[TT_PUBLISHED] + 1;
    tt[TT_LAST_N] = n;
    if (n) {tt[TT_LAST_X] = static_cast<uint32_t>(xs[0]); tt[TT_LAST_Y] = static_cast<uint32_t>(ys[0]);}
}

void touchThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-touch");
    Page irq;   // TLMM 25, read-only: the only TLMM access of this thread
    if (!mapReadPin<THOR_IN_PIN_TS_IRQ>(irq)) {unmapPage(irq); tt[TT_STATE] = static_cast<uint32_t>(-63); return;}
    tt[TT_T_MS] = uptimeMs();
    tt[TT_STATE] = 2;
    touchSnapshot(0);   // snapshot a, before the first frame
    bool snapB = false;
    thor_touch_state st = {};
    thor_touch_bus bus = {};
    uint8_t frame[THOR_TOUCH_FRAME_BYTES];
    uint32_t lastRead = uptimeMs(), giveRow = 0;
    for (;;) {
        if (!snapB && uptimeMs() >= THOR_TOUCH_SNAP_B_MS) {snapB = true; touchSnapshot(1);}   // snapshot b, once
        const uint32_t now = uptimeMs();
        const bool low = !(rd(irq, THOR_IN_TLMM_IO) & 1u);
        tt[TT_LOOPS] = tt[TT_LOOPS] + 1;
        if (low) tt[TT_INT_LOW] = tt[TT_INT_LOW] + 1;
        const bool held = !low && !gTouchPoll && st.active && now - lastRead >= THOR_TOUCH_HELD_MS;
        if (low || gTouchPoll || held) {
            if (held) tt[TT_HELD] = tt[TT_HELD] + 1;
            lastRead = now;
            const int ok = thor_touch_read(&bus, touchTransfer, touchSleep, frame);
            tt[TT_FRAMES] = bus.transfers - bus.errors; tt[TT_ERRORS] = bus.errors;
            tt[TT_RETRIES] = bus.retries; tt[TT_GIVEUPS] = bus.giveups;
            if (ok) {giveRow = 0; touchFrame(st, frame);}
            else if (++giveRow >= THOR_TOUCH_QUIET_AFTER) {
                // A bus that keeps failing: slow down instead of hammering it (no reset, no recovery store).
                giveRow = 0;
                tt[TT_QUIET] = tt[TT_QUIET] + 1;
                IOSleep(THOR_TOUCH_QUIET_MS);
            }
        }
        IOSleep(thor_panel_poll_ms ? thor_panel_poll_ms(THOR_TOUCH_POLL_MS) : THOR_TOUCH_POLL_MS);
    }
}

// After mode2() in thor-input=6: start the touch thread only when V passed and i2cPart handed over its page and GeniI2c.
void startTouch() {
    tt[TT_XMIN] = 0xffffu; tt[TT_YMIN] = 0xffffu;
    tt[TT_LAST_X] = ~0u; tt[TT_LAST_Y] = ~0u;
    if (iv[TII_PASS] != 1u || iv[TII_STATE] != 2u) {unmapPage(gTouchSe); tt[TT_STATE] = static_cast<uint32_t>(-60); return;}
    if (!gTouchSe.va || gTouchBus.io.ctx != reinterpret_cast<void *>(gTouchSe.va) || geni_i2c_busy(&gTouchBus)) {
        unmapPage(gTouchSe); tt[TT_STATE] = static_cast<uint32_t>(-61); return;
    }
    unsigned map = 0, poll = 0;
    int bad = 0;
    const bool present = PE_parse_boot_argn("thor-touch-map", &map, sizeof map);
    gTouchMap = thor_touch_map_arg(present, map, &bad);
    gTouchPoll = PE_parse_boot_argn("thor-touch-poll", &poll, sizeof poll) && poll == 1;
    tt[TT_MAP] = gTouchMap | (present && !bad ? 0x10u : 0u) | (bad ? 0x20u : 0u);
    tt[TT_POLL] = gTouchPoll ? 1u : 0u;
    gTouchBus.io.write = touchWr;   // from here on every SE4 store passes thor_touch_store_ok
    tt[TT_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else {unmapPage(gTouchSe); tt[TT_STATE] = static_cast<uint32_t>(-62);}
}

void mode2() {
    wv[TIW_STATE] = 1;
    int stuck = 0;
    const int w = writes(&stuck);
    wv[TIW_STATE] = w < 0 ? static_cast<uint32_t>(w) : 2u;
    if (w != 1) {iv[TII_STATE] = static_cast<uint32_t>(-31); return;}   // no reset release: the controller is not out of reset
    // thor-input=3, 4, 5 and 6: the mux test, then the same I2C part (whatever the mux test found; it only reads and restores).
    if (gMode == 3 || gMode == 4 || mode5()) {
        mv[TIM_STATE] = 1;
        const int m = muxTest();
        mv[TIM_STATE] = static_cast<uint32_t>(m);
    }
    iv[TII_STATE] = 1;
    const int rc = i2cPart(stuck);
    iv[TII_STATE] = rc ? static_cast<uint32_t>(rc) : 2u;
}

thor_in_keys gKeys;
thor_ayn gAynKey;
void aynEdge(uint32_t t) {
    static uint32_t lost;
    const uint32_t event = thor_ayn_step(&gAynKey, &gKeys, t);
    if (!event) return;
    if (!sheng_buttons_event || !sheng_buttons_event(event)) ++lost;
    kv[TIK_AYN_DOWNS] = gAynKey.downs; kv[TIK_AYN_UPS] = gAynKey.ups; kv[TIK_AYN] = thor_ayn_word(gAynKey.cuts, lost);
}
void inputThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-in");
    sv[TIS_STATE] = 2;
    const uint32_t now = uptimeMs();
    if (now < THOR_IN_SURVEY_AT_MS) IOSleep(THOR_IN_SURVEY_AT_MS - now);
    const int rc = survey();
    // thor-tlmm-dump: snapshot A right after the survey (whatever it returned), before any thor-input=2/3/4/5 store.
    if (gDump) tlmmSnapshot(0);
    if (rc) {
        sv[TIS_STATE] = static_cast<uint32_t>(rc); kv[TIK_STATE] = static_cast<uint32_t>(rc);
        if (gDump) tm[TTD_FLAGS] = tm[TTD_FLAGS] | THOR_TLMM_F_B_SKIP;
        return;
    }
    sv[TIS_STATE] = 3;
    if (gMode == 2 || gMode == 3 || gMode == 4 || mode5()) {
        mode2();
        if (gDump) tlmmSnapshot(1);   // snapshot B: after the whole sequence, I2C part included
        if (gMode == 6) startTouch();   // thor-input=6: the touch thread, only after V passed
    } else if (gDump) tm[TTD_FLAGS] = tm[TTD_FLAGS] | THOR_TLMM_F_B_SKIP;
    kv[TIK_STATE] = 1;
    for (;;) {
        const uint32_t t = uptimeMs();
        const unsigned key = rd(gKey, THOR_IN_TLMM_IO) & 1u, lid = rd(gLid, THOR_IN_TLMM_IO) & 1u;
        const int press = thor_in_poll(&gKeys, key, lid, t);
        kv[TIK_POLLS] = gKeys.polls; kv[TIK_PRESSES] = gKeys.presses; kv[TIK_RELEASES] = gKeys.releases;
        kv[TIK_LID_CHANGES] = gKeys.lid_changes; kv[TIK_KEY_LEVEL] = gKeys.key.stable; kv[TIK_LID_LEVEL] = gKeys.lid.stable;
        kv[TIK_RING_NEXT] = gKeys.ring_next;
        for (unsigned i = 0; i < 8; ++i) kv[TIK_RING + i] = gKeys.ring[i];
        if (gAyn) aynEdge(t);
        else if (press) pressed();
        IOSleep(THOR_IN_POLL_MS);
    }
}
// thor-tlmm-dump without thor-input: snapshot A at the survey's time, nothing else.
void dumpThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-tlmm");
    const uint32_t now = uptimeMs();
    if (now < THOR_IN_SURVEY_AT_MS) IOSleep(THOR_IN_SURVEY_AT_MS - now);
    tlmmSnapshot(0);
    tm[TTD_FLAGS] = tm[TTD_FLAGS] | THOR_TLMM_F_B_SKIP;
}
}  // namespace

extern "C" void thor_input_probe(void) {
    unsigned dump = 0;
    const bool wantDump = PE_parse_boot_argn("thor-tlmm-dump", &dump, sizeof dump) && dump == 1;
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("thor-input", &enabled, sizeof enabled) || (enabled < 1 || enabled > 6) || sv[TIS_STATE]) {
        // thor-input off (or already started): the dump alone, once.
        if (wantDump && !sv[TIS_STATE] && !tm[TTD_FLAGS]) {
            tm[TTD_FLAGS] = THOR_TLMM_F_ARMED | THOR_TLMM_F_ONLY;
            thread_t thread = nullptr;
            if (kernel_thread_start(dumpThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
        }
        return;
    }
    gMode = enabled;
    unsigned ayn = 0;
    gAyn = enabled >= 3 && PE_parse_boot_argn("thor-ayn", &ayn, sizeof ayn) && ayn == 1;
    if (gAyn) kv[TIK_AYN] = thor_ayn_word(0, 0);
    gDump = wantDump;
    if (gDump) tm[TTD_FLAGS] = THOR_TLMM_F_ARMED;
    sv[TIS_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(inputThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else sv[TIS_STATE] = static_cast<uint32_t>(-9);
}
