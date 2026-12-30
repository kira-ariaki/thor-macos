// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor power and volume keys (boot argument thor-keys, default 0: thor_keys_probe returns before anything). docs/thor-input-next-plan.md
// sections 2 (keys) and 3 (lid); approval the device owner 2026-12-16 Q3 + Q4: a read-only SPMI exception for PON 0x013, pm8550 GPIO6 0x18d and
// the pm8550 L2/L6/L7/L16 status registers. Pure logic, allow-lists, layout and rows: ThorKeys.h (host-tested by ThorKeysTests.cpp).
// thor-keys=1 (read-only observation): one kernel thread, from uptime 20 s:
//   SPMI  the arbiter core (version, APID count, APID map words) and cnfg (owners) pages mapped read-only, as ThorFan.cpp arbOpen reads
//         them; the APID of each PPID chosen as thor_fan_find_apid (mainline rule); one observer page per found APID. Every read is one
//         observer EXT_READL of one byte through obsRead, the only arbiter store in this file (the channel's command word), after
//         thor_keys_read_ok: offset on the per-PPID list, map word read back names the PPID, cnfg owner EE 0, APID below the count.
//         Start: TYPE/SUBTYPE/RT_STS of PON and GPIO6. Every 20 ms: PON RT_STS (bit 7 power, bit 6 volume down) and GPIO6 RT_STS
//         (bit 0 low = volume up). Once at >= 30 s: TYPE/SUBTYPE/STATUS1/STATUS2/EN_CTL of L2B/L6B/L7B/L16B and TLMM 17 CTL/IO (read-
//         only page). The chnls window is never asked for (thor_keys_win_ok), so no PMIC write path exists here. No interrupt, no PDC.
//   Keys  raw edges, 2-sample debounce, power short (< 1 s) / long press counts, the first 8 raw edges with uptime ms.
// thor-keys=2: the same, and debounced presses go to NativeHidInput report 2 through ButtonProbe.cpp's sheng_buttons_press (the HID sink
//   only, no PMIC), on a short-lived thread (ThorInputProbe.cpp pressed() pattern): volume up/down as Consumer Volume Increment /
//   Decrement (100 ms) at the press; power as Consumer Power (500 ms, as S9U's ButtonProbe forwards it without s9pwr) only at the release
//   of a press shorter than 1 s. A long power press publishes nothing; the PMIC's own long-press reset is untouched (nothing is written).
// Concurrency with the fan thread (T57): every observer read holds ThorFan.cpp's thor_spmi_lock from the command store to the data load.
// Until T56 there was no lock, because each APID has its own command, status and data words and the two threads use different APIDs.
// The logs of T27..T55 refute that: while both threads read (30.00-30.03 s) each got the other's results (ThorFan.h "One arbiter command").
// The 20 ms poll stays one read per sample: a key state needs two equal samples in a row (THOR_KEYS_DEBOUNCE).
// Arbiter windows: only through thor_fan_arb_phys (ThorFan.cpp, the one function gate5 allows to hold arbiter immediates), via thor_keys_arb_phys
// which refuses anything but core/cnfg/obsrvr. This file holds no arbiter address.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ThorKeys.h"

extern "C" {
volatile uint32_t native_thor_keys[THOR_KEYS_WORDS];   // TK_* ([thor keys] rows, BootLog.c)
uint64_t thor_fan_arb_phys(unsigned which) __attribute__((weak_import));               // ThorFan.cpp: 0 core, 1 cnfg, 2 obsrvr, 3 chnls
bool thor_spmi_lock_init(void) __attribute__((weak_import));                            // ThorFan.cpp: the one arbiter command lock
bool thor_spmi_lock(void) __attribute__((weak_import));
void thor_spmi_unlock(void) __attribute__((weak_import));
int thor_panel_key(unsigned ev) __attribute__((weak_import));                          // ThorPanel.cpp, thor-pwr>=2: 1 = the key is taken
bool sheng_buttons_press(uint32_t mask, uint32_t ms) __attribute__((weak_import));     // ButtonProbe.cpp: HID sink only, no PMIC
void thor_keys_probe(void);
uint64_t thor_keys_arb_phys(unsigned which);
}
// The arbiter window bases, only core (0), cnfg (1) and obsrvr (2); 0 for anything else or without ThorFan.o. External linkage and
// noinline so the compiler keeps the which <= 2 check even though every caller here passes a constant (tools/thor-keys-no-write.py
// checks the compare in the object).
extern "C" __attribute__((noinline)) uint64_t thor_keys_arb_phys(unsigned which) {
    if (!thor_keys_win_ok(which) || !thor_fan_arb_phys) return 0;
    return thor_fan_arb_phys(which);
}

namespace {
static_assert(TK_WORDS <= THOR_KEYS_WORDS, "native_thor_keys layout");
static_assert(THOR_KEYS_LID_PIN == 17u && !(THOR_KEYS_LID_PIN >= 32u && THOR_KEYS_LID_PIN <= 39u), "lid pin 17, outside TLMM 32..39");
// The fan thread reads its own APIDs' observer channels (PPIDs 0x1eb, 0x18f); these PPIDs differ, so the two never share a channel.
constexpr unsigned kPpids[THOR_KEYS_PERIPHS] = {THOR_KEYS_PPID_PON, THOR_KEYS_PPID_GPIO6, THOR_KEYS_PPID_L2, THOR_KEYS_PPID_L6,
                                                 THOR_KEYS_PPID_L7, THOR_KEYS_PPID_L16};
constexpr bool distinctFromFan() {
    for (unsigned kind = 0; kind < THOR_KEYS_PERIPHS; ++kind)
        if (kPpids[kind] == THOR_FAN_PPID_LPG || kPpids[kind] == THOR_FAN_PPID_GPIO) return false;
    return true;
}
static_assert(distinctFromFan(), "keys and fan observer channels are distinct");
constexpr uint32_t kStartMs = 20000;
constexpr unsigned kMaxInflight = 4;
volatile uint32_t *const k = native_thor_keys;
unsigned gMode;

struct Win {IOMemoryMap *map = nullptr; uintptr_t va = 0;};
// always_inline: tools/thor-keys-no-write.py reads the constant map options at every call site.
__attribute__((always_inline)) inline bool mapWin(uint64_t phys, uint32_t len, bool rw, Win &w) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, len);
    if (!memory) return false;
    w.map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (rw ? 0 : kIOMapReadOnly));
    memory->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    return w.va != 0;
}
inline uint32_t rd32(const Win &w, uint32_t off) {return *reinterpret_cast<volatile uint32_t *>(w.va + off);}
uint32_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000ull);}
inline void bump(unsigned i) {k[i] = k[i] + 1u;}


struct Arb {Win core, cnfg, obs[THOR_KEYS_PERIPHS]; uint32_t apids = 0; int apid[THOR_KEYS_PERIPHS] = {-1, -1, -1, -1, -1, -1};
            uint32_t obsOff[THOR_KEYS_PERIPHS] = {};} gArb;
inline uint32_t apidMap(unsigned apid) {return rd32(gArb.core, THOR_FAN_ARB_MAP_OFF + 4u * apid);}
inline uint32_t apidOwner(unsigned apid) {return rd32(gArb.cnfg, 4u * apid);}
struct ObsIo {
    volatile uint32_t *ch;
    bool lock() {return thor_spmi_lock();}
    void unlock() {thor_spmi_unlock();}
    void command(uint32_t cmd) {
        ch[THOR_FAN_ARB_CMD / 4] = cmd;
        THOR_FAN_DSB();
    }
    uint32_t status() {return ch[THOR_FAN_ARB_STATUS / 4];}
    uint32_t rdata() {return ch[THOR_FAN_ARB_RDATA0 / 4];}
    void delay() {IODelay(1);}
};
// One byte of kind's peripheral through EE 0's observer channel of its APID. The command word is the only arbiter store in this file;
// it is written only after thor_keys_read_ok passes on the map word and the owner read back now. 0 ok; 1 timeout, 2 error status (ARB
// status bits 1..3); 8 refused; 9 not set up.
__attribute__((noinline)) int obsRead(unsigned kind, unsigned off, uint8_t *value) {
    if (kind >= THOR_KEYS_PERIPHS || gArb.apid[kind] < 0 || !gArb.obs[kind].va || !gArb.core.va || !gArb.cnfg.va) {bump(TK_REFUSED); return 9;}
    const unsigned apid = static_cast<unsigned>(gArb.apid[kind]);
    const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);
    if (off > 0xffu || !thor_keys_read_ok(kind, apid, gArb.apids, apidMap(apid), apidOwner(apid), cmd)) {bump(TK_REFUSED); return 8;}
    ObsIo io = {reinterpret_cast<volatile uint32_t *>(gArb.obs[kind].va + gArb.obsOff[kind])};
    thor_spmi_note note = {0, 0};
    return thor_spmi_read_once(io, cmd, value, &note);
}
// A logged register word: the byte, 0x100 | rc when the read failed.
uint32_t readWord(unsigned kind, unsigned off) {
    uint8_t v = 0;
    const int rc = obsRead(kind, off, &v);
    if (rc) {bump(TK_RERR); k[TK_RERR_LAST] = static_cast<uint32_t>(rc); return 0x100u | static_cast<unsigned>(rc);}
    return v;
}

// Discovery: read-only core and cnfg pages, the APID of every kind, one observer page per found APID. 0, or the step that failed.
int arbOpen() {
    const uint64_t core = thor_keys_arb_phys(0), cnfg = thor_keys_arb_phys(1), obs = thor_keys_arb_phys(2);
    if (!core || !cnfg || !obs) return 1;
    if (!mapWin(core, 0x3000, false, gArb.core)) return 2;
    if (!mapWin(cnfg, 0x1000, false, gArb.cnfg)) return 3;
    const uint32_t ver = rd32(gArb.core, 0), apids = rd32(gArb.core, THOR_FAN_ARB_FEATURES) & THOR_FAN_ARB_APIDS_MASK;
    k[TK_VER] = ver; k[TK_APIDS] = apids;
    if (ver < THOR_FAN_ARB_V7_MIN || ver >= THOR_FAN_ARB_V8_MIN) return 4;
    if (!apids || apids > THOR_FAN_ARB_MAX_APIDS) return 5;
    gArb.apids = apids;
    static uint32_t map[THOR_FAN_ARB_MAX_APIDS], owner[THOR_FAN_ARB_MAX_APIDS];
    uint32_t sid1 = 0, ee0 = 0;
    for (unsigned i = 0; i < apids; ++i) {map[i] = apidMap(i); owner[i] = map[i] ? apidOwner(i) : 0;}
    for (unsigned n = 0; n < 32; ++n) {
        unsigned count = 0;
        const int a = thor_fan_find_apid(map, owner, apids, 0x140u + n, &count);
        if (a >= 0) {sid1 |= 1u << n; if ((owner[a] & 7u) == THOR_FAN_ARB_EE) ee0 |= 1u << n;}
    }
    k[TK_SID1_MAP] = sid1; k[TK_SID1_EE0] = ee0;
    int rc = 0;
    for (unsigned kind = 0; kind < THOR_KEYS_PERIPHS; ++kind) {
        unsigned n = 0;
        const int apid = thor_fan_find_apid(map, owner, apids, thor_keys_ppid(kind), &n);
        k[TK_APID + kind] = static_cast<uint32_t>(apid); k[TK_NMAP + kind] = n;
        if (apid < 0) {if (kind < THOR_KEYS_POLLED && !rc) rc = 6 + static_cast<int>(kind); continue;}
        k[TK_MAP + kind] = map[apid]; k[TK_OWNER + kind] = owner[apid];
        const uint64_t ch = obs + THOR_FAN_ARB_OBS_STRIDE * static_cast<uint64_t>(apid);   // EE 0's observer channel of the APID
        if (!mapWin(ch & ~0xfffull, 0x1000, true, gArb.obs[kind])) {if (!rc) rc = 8; continue;}
        gArb.obsOff[kind] = static_cast<uint32_t>(ch & 0xfffu);
        gArb.apid[kind] = apid;
    }
    return rc;
}

// ---- HID (thor-keys=2) ----
volatile uint32_t gInflight;
void sendPress(void *arg, wait_result_t) {
    const uintptr_t a = reinterpret_cast<uintptr_t>(arg);
    const uint32_t mask = static_cast<uint32_t>(a & 0xffu), ms = static_cast<uint32_t>((a >> 8) & 0xffffu);
    const unsigned key = static_cast<unsigned>((a >> 24) & 3u);
    if (sheng_buttons_press && sheng_buttons_press(mask, ms)) {
        __atomic_fetch_add(&k[TK_HPUB], 1u, __ATOMIC_RELAXED);
        if (key < THOR_KEYS_NKEYS) __atomic_fetch_add(&k[TK_HKEY + key], 1u, __ATOMIC_RELAXED);
    } else {
        __atomic_fetch_add(&k[TK_HFAIL], 1u, __ATOMIC_RELAXED);
    }
    __atomic_fetch_sub(&gInflight, 1u, __ATOMIC_RELEASE);
}
void publish(unsigned key, uint32_t mask, uint32_t ms) {
    if (!mask || (mask & ~0xeu) || ms > 0xffffu) return;
    const uint32_t n = __atomic_add_fetch(&gInflight, 1u, __ATOMIC_ACQ_REL);
    if (n > kMaxInflight) {__atomic_fetch_sub(&gInflight, 1u, __ATOMIC_RELEASE); bump(TK_HDROP); return;}
    if (n > k[TK_HINFL]) k[TK_HINFL] = n;
    thread_t thread = nullptr;
    void *arg = reinterpret_cast<void *>(static_cast<uintptr_t>(mask | ms << 8 | key << 24));
    if (kernel_thread_start(sendPress, arg, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else {__atomic_fetch_sub(&gInflight, 1u, __ATOMIC_RELEASE); bump(TK_HSPAWN);}
}

// ---- Lid snapshot (Q4) ----
void lidSnapshot(uint32_t now) {
    for (unsigned l = 0; l < 4; ++l) {
        const unsigned kind = THOR_KEYS_L2 + l;
        for (unsigned i = 0; i < THOR_KEYS_LDO_NREAD; ++i)
            k[TK_LDO + l * THOR_KEYS_LDO_NREAD + i] = gArb.apid[kind] >= 0 ? readWord(kind, thor_keys_ldo_regs[i]) : THOR_KEYS_BYTE_NONE;
    }
    Win pin;
    if (mapWin(thor_fan_tlmm_page(THOR_KEYS_LID_PIN), 0x1000, false, pin)) {
        k[TK_T17_CTL] = rd32(pin, THOR_FAN_TLMM_CTL); k[TK_T17_IO] = rd32(pin, THOR_FAN_TLMM_IO);
        pin.map->release();
    } else {
        k[TK_T17_CTL] = ~0u; k[TK_T17_IO] = ~0u;
    }
    k[TK_LID_T] = now ? now : 1u;
}

// ---- The thread ----
thor_keys_db gDb[THOR_KEYS_NKEYS];
thor_keys_pwr gPwr;
void edge(unsigned key, int pressed, uint32_t ms) {
    const uint32_t n = k[TK_EN];
    if (n < THOR_KEYS_EDGES) k[TK_EDGE + n] = thor_keys_edge_pack(key, pressed, ms);
    k[TK_EN] = n + 1u;
}
void sample(unsigned key, int pressed, uint32_t ms) {
    int raw = 0;
    const int ev = thor_keys_db_sample(&gDb[key], pressed, &raw);
    if (raw) edge(key, pressed, ms);
    int pwrShort = 0;
    if (key == THOR_KEYS_KPWR && ev == THOR_KEYS_EV_PRESS) thor_keys_pwr_press(&gPwr, ms);
    if (key == THOR_KEYS_KPWR && ev == THOR_KEYS_EV_RELEASE) pwrShort = thor_keys_pwr_release(&gPwr, ms);
    volatile uint32_t *d = k + TK_DB + 4u * key;
    d[0] = gDb[key].edges; d[1] = gDb[key].presses; d[2] = gDb[key].releases; d[3] = static_cast<uint32_t>(gDb[key].state);
    k[TK_PSHORT] = gPwr.shorts; k[TK_PLONG] = gPwr.longs; k[TK_PHOLD] = gPwr.hold_max_ms;
    // thor-pwr>=2: the power key turns the panels off / on and is not reported to macOS (0 pressed, 1 short, 2 long release).
    if (gMode == 2u && key == THOR_KEYS_KPWR && ev != THOR_KEYS_EV_NONE && thor_panel_key &&
        thor_panel_key(ev == THOR_KEYS_EV_PRESS ? 0u : pwrShort ? 1u : 2u)) return;
    uint32_t pressMs = 0;
    const uint32_t mask = thor_keys_publish(gMode, key, ev, pwrShort, &pressMs);
    if (mask) publish(key, mask, pressMs);
}
void keysThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-keys");
    const uint32_t now = uptimeMs();
    if (now < kStartMs) IOSleep(kStartMs - now);
    k[TK_T_MS] = uptimeMs();
    for (unsigned i = 0; i < 2 * THOR_KEYS_KEY_NREAD; ++i) k[TK_RAW + i] = THOR_KEYS_BYTE_NONE;
    for (unsigned i = 0; i < 4 * THOR_KEYS_LDO_NREAD; ++i) k[TK_LDO + i] = THOR_KEYS_BYTE_NONE;
    const int arb = arbOpen();
    k[TK_ERR] = static_cast<uint32_t>(arb);
    if (gArb.apid[THOR_KEYS_PON] < 0 && gArb.apid[THOR_KEYS_GPIO6] < 0) {k[TK_STATE] = static_cast<uint32_t>(-(arb ? arb : 9)); return;}
    for (unsigned kind = 0; kind < THOR_KEYS_POLLED; ++kind)
        for (unsigned i = 0; i < THOR_KEYS_KEY_NREAD; ++i)
            if (gArb.apid[kind] >= 0) k[TK_RAW + kind * THOR_KEYS_KEY_NREAD + i] = readWord(kind, thor_keys_key_regs[i]);
    for (unsigned key = 0; key < THOR_KEYS_NKEYS; ++key) {thor_keys_db_init(&gDb[key]); k[TK_DB + 4u * key + 3u] = ~0u;}
    thor_keys_pwr_init(&gPwr);
    k[TK_STATE] = 2;
    uint32_t next = uptimeMs(), last = 0;
    for (;;) {
        const uint32_t t = uptimeMs();
        if (last && t - last > k[TK_GAP_MAX]) k[TK_GAP_MAX] = t - last;
        last = t;
        uint8_t pon = 0, gpio = 0;
        int rc = gArb.apid[THOR_KEYS_PON] >= 0 ? obsRead(THOR_KEYS_PON, THOR_KEYS_RT_STS, &pon) : 9;
        if (gArb.apid[THOR_KEYS_PON] >= 0 && rc) {bump(TK_RERR); k[TK_RERR_LAST] = static_cast<uint32_t>(rc);}
        if (!rc) {sample(THOR_KEYS_KPWR, thor_keys_pressed(THOR_KEYS_KPWR, pon, 0xff), t); sample(THOR_KEYS_KDN, thor_keys_pressed(THOR_KEYS_KDN, pon, 0xff), t);}
        rc = gArb.apid[THOR_KEYS_GPIO6] >= 0 ? obsRead(THOR_KEYS_GPIO6, THOR_KEYS_RT_STS, &gpio) : 9;
        if (gArb.apid[THOR_KEYS_GPIO6] >= 0 && rc) {bump(TK_RERR); k[TK_RERR_LAST] = static_cast<uint32_t>(rc);}
        if (!rc) sample(THOR_KEYS_KUP, thor_keys_pressed(THOR_KEYS_KUP, 0, gpio), t);
        bump(TK_POLLS);
        if (!k[TK_LID_T] && t >= THOR_KEYS_LID_AT_MS) lidSnapshot(t);
        next += THOR_KEYS_POLL_MS;
        const uint32_t after = uptimeMs();
        if (static_cast<int32_t>(next - after) <= 0) next = after + 1u;   // fell behind: no catch-up burst
        IOSleep(next - after);
    }
}
}  // namespace

extern "C" void thor_keys_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("thor-keys", &mode, sizeof mode) || mode < 1 || mode > 2 || k[TK_STATE]) return;
    gMode = mode;
    k[TK_MODE] = mode;
    if (!thor_spmi_lock_init || !thor_spmi_lock || !thor_spmi_unlock || !thor_spmi_lock_init()) {k[TK_STATE] = static_cast<uint32_t>(-21); return;}
    k[TK_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(keysThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else k[TK_STATE] = static_cast<uint32_t>(-20);
}
