// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor: the WCN7850's 32 kHz sleep clock (w32k=1, round T72b, default off, NOT APPROVED when written). ThorWcnClk.h has the pin, the five
// writes and the rules. ThorWcnUp.cpp calls this after level 3, before WLAN_EN goes high; anything but 0 ends the run there.
//
// Rules of T57 (ThorFan.h): every arbiter command under thor_spmi_lock, every value from thor_spmi_read_verified, no write without a verified read of
// the same register just before it and of TYPE and SUBTYPE. APID map and owner are read again before each write. Each write is read back.
// No undo: the clock stays on until the reset. Putting it back would be more PMIC writes, on the failure path; the pin feeds only the WCN7850,
// and Linux and the S9U leave it on with the chip off. Window addresses come from ThorFan.cpp's thor_fan_arb_phys.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include "ThorWcn.h"
#include "ThorWcnClk.h"

static_assert(THOR_WCN_GPIO3 == 0, "TW_APID's first word is gpio3's");
extern "C" {
uint64_t thor_fan_arb_phys(unsigned which);  // ThorFan.cpp: 0 core, 1 cnfg, 2 obsrvr, 3 chnls
bool thor_spmi_lock(void);
void thor_spmi_unlock(void);
int thor_wcn_sleep_clock(volatile uint32_t *w);
}

namespace thor_wcn_clk {
struct Window {IOMemoryMap *map; uintptr_t va;};
struct Pin {Window win[4]; unsigned apid, apids; uint32_t channel;};      // channel: offset of the observer channel in its page
struct Io {
    volatile uint32_t *ch;
    bool lock() {return thor_spmi_lock();}
    void unlock() {thor_spmi_unlock();}
    void command(uint32_t cmd) {ch[THOR_FAN_ARB_CMD / 4] = cmd; THOR_FAN_DSB();}
    void wdata(uint32_t value) {ch[THOR_FAN_ARB_WDATA0 / 4] = value;}
    uint32_t status() {return ch[THOR_FAN_ARB_STATUS / 4];}
    uint32_t rdata() {return ch[THOR_FAN_ARB_RDATA0 / 4];}
    void delay() {IODelay(1);}
};
inline uint32_t word(const Window &w, uint32_t off) {return *reinterpret_cast<const volatile uint32_t *>(w.va + off);}
// Core and cnfg read-only; of obsrvr and chnls the one page of the pin's APID.
__attribute__((noinline)) bool clkMap(Pin &p, unsigned which) {
    const uint64_t base = thor_fan_arb_phys(which);
    if (!base || p.apid >= THOR_FAN_ARB_MAX_APIDS) return false;
    const uint64_t at = which == 2u ? THOR_FAN_ARB_OBS_STRIDE * static_cast<uint64_t>(p.apid) & ~0xfffull : which == 3u ? THOR_FAN_ARB_CHN_STRIDE * static_cast<uint64_t>(p.apid) : 0u;
    IODeviceMemory *memory = IODeviceMemory::withRange(base + at, which == 0u ? 0x3000 : 0x1000);
    if (!memory) return false;
    p.win[which].map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (which < 2u ? kIOMapReadOnly : 0));
    memory->release();
    p.win[which].va = p.win[which].map ? static_cast<uintptr_t>(p.win[which].map->getVirtualAddress()) : 0;
    return p.win[which].va != 0;
}
// One verified byte. 0x100 | rc: no value.
__attribute__((noinline)) uint32_t clkRead(const Pin &p, unsigned off) {
    if (!thor_wcn_clk_read_ok(p.apid, p.apids, word(p.win[0], THOR_FAN_ARB_MAP_OFF + 4u * p.apid), off)) return 0x100u | THOR_SPMI_RC_REFUSED;
    Io io = {reinterpret_cast<volatile uint32_t *>(p.win[2].va + p.channel)};
    thor_spmi_vstat st = {0, 0, 0, 0};
    uint8_t v = 0;
    const int rc = thor_spmi_read_verified(io, [] {IOSleep(THOR_SPMI_PAUSE_MS);}, thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0), &v, &st);
    return rc ? 0x100u | static_cast<uint32_t>(rc) : v;
}
// The only PMIC write: step i of the table. type, subtype, live: from clkRead.
__attribute__((noinline)) int clkWrite(const Pin &p, unsigned i, uint32_t type, uint32_t subtype, uint32_t live) {
    if (i >= THOR_WCN_CLK_N) return THOR_SPMI_RC_REFUSED;
    const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, thor_wcn_clk_steps[i].off, 0), value = thor_wcn_clk_steps[i].value;
    if (!thor_wcn_clk_write_ok(p.apid, p.apids, word(p.win[0], THOR_FAN_ARB_MAP_OFF + 4u * p.apid), word(p.win[1], 4u * p.apid), type, subtype, i, live, cmd, value))
        return THOR_SPMI_RC_REFUSED;
    Io io = {reinterpret_cast<volatile uint32_t *>(p.win[3].va)};
    thor_spmi_note note = {0, 0};
    return thor_spmi_write_once(io, cmd, value, &note);
}
// 0 or THOR_WCN_CW_*; at: the register or rc it stopped at.
__attribute__((noinline)) uint32_t clkRun(Pin &p, volatile uint32_t *w, uint32_t *at) {
    w[TWC_ST] = 1;                           // here, where the address is plainly an argument (gate check 19)
    p.apid = 0;
    if (!clkMap(p, 0) || !clkMap(p, 1)) return THOR_WCN_CW_MAP;
    const uint32_t version = word(p.win[0], 0);
    p.apids = word(p.win[0], THOR_FAN_ARB_FEATURES) & THOR_FAN_ARB_APIDS_MASK;
    if (version < THOR_FAN_ARB_V7_MIN || version >= THOR_FAN_ARB_V8_MIN || !p.apids || p.apids > THOR_FAN_ARB_MAX_APIDS) return THOR_WCN_CW_ARB;
    // Level 1 found the APID (gpio3 is its kind 0); it must still name the pin and be ours.
    p.apid = w[TW_APID];
    if (p.apid >= p.apids || !thor_wcn_clk_apid_ok(p.apid, p.apids, word(p.win[0], THOR_FAN_ARB_MAP_OFF + 4u * p.apid), word(p.win[1], 4u * p.apid))) {*at = p.apid; return THOR_WCN_CW_APID;}
    p.channel = THOR_FAN_ARB_OBS_STRIDE * p.apid & 0xfffu;
    if (!clkMap(p, 2)) return THOR_WCN_CW_MAP;
    const uint32_t type = clkRead(p, 4), subtype = clkRead(p, 5);
    if (type != THOR_WCN_CLK_TYPE || subtype != THOR_WCN_CLK_SUBTYPE) {*at = type << 16 | subtype; return THOR_WCN_CW_IDENT;}
    bool on = true;
    for (unsigned i = 0; i < THOR_WCN_CLK_N; ++i) {
        const uint32_t v = clkRead(p, thor_wcn_clk_steps[i].off);
        w[TWC_OLD + i] = v; w[TWC_NEW + i] = v;
        if (!thor_wcn_clk_known(i, v)) {*at = thor_wcn_clk_steps[i].off; return THOR_WCN_CW_FOUND;}
        on = on && v == thor_wcn_clk_steps[i].value;
    }
    if (on) return THOR_WCN_CW_NONE;         // already the sleep clock: nothing to write
    if (!clkMap(p, 3)) return THOR_WCN_CW_MAP;
    for (unsigned i = 0; i < THOR_WCN_CLK_N; ++i) {
        *at = thor_wcn_clk_steps[i].off;
        const int rc = clkWrite(p, i, type, subtype, clkRead(p, thor_wcn_clk_steps[i].off));
        if (rc) {*at = static_cast<uint32_t>(rc) << 8 | thor_wcn_clk_steps[i].off; return THOR_WCN_CW_WRITE;}
        w[TWC_N] = w[TWC_N] + 1u;
        const uint32_t v = clkRead(p, thor_wcn_clk_steps[i].off);
        w[TWC_NEW + i] = v;
        if (v != thor_wcn_clk_steps[i].value) return THOR_WCN_CW_BACK;
    }
    for (unsigned i = 0; i < THOR_WCN_CLK_N; ++i) {
        *at = thor_wcn_clk_steps[i].off;
        const uint32_t v = clkRead(p, thor_wcn_clk_steps[i].off);
        w[TWC_NEW + i] = v;
        if (v != thor_wcn_clk_steps[i].value) return THOR_WCN_CW_BACK;
    }
    *at = 0;
    return THOR_WCN_CW_NONE;
}
}  // namespace thor_wcn_clk

extern "C" __attribute__((noinline)) int thor_wcn_sleep_clock(volatile uint32_t *w) {
    thor_wcn_clk::Pin p = {};
    uint32_t at = 0;
    const uint32_t why = thor_wcn_clk::clkRun(p, w, &at);
    for (unsigned i = 0; i < 4u; ++i) if (p.win[i].map) p.win[i].map->release();
    w[TWC_WHY] = why; w[TWC_AT] = at; w[TWC_ST] = why ? 3u : 2u;
    return static_cast<int>(why);
}
