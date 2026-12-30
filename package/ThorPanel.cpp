// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor: power key and lid turn both panels off and on (boot argument thor-pwr, default 0: thor_panel_probe returns before anything).
// Logic, packets, levels and the failure rules: ThorPanel.h. This file: one thread, the register windows, the asks, two sysctls.
//   kern.thor_panel      (read) one line of state, THOR_PANEL_FMT
//   kern.thor_bottom_bl  (read, write: all) the bottom panel's brightness: 0 follows the top one (every boot), 8..255 fixed
// Level 3 and up: AppleARMBacklight.cpp publishes macOS's brightness service and hands its levels to thor_panel_bright.
//   kern.thor_panel_ask  (root, write) 0 dark, 1 lit, 5..3600 dark for that many seconds, then lit by itself
// The bottom panel belongs to ThorBdsi.cpp. It is reached only while that file keeps it lit (TB6_STATE 2), under gBus; ThorBdsi calls
// thor_panel_quiesce before its undo, which waits for a running packet and refuses every later one.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#define THOR_PANEL_CONST __attribute__((section("__DATA_CONST,__const")))
#include "ThorPanel.h"
#include "ThorBdsi.h"         // TB6_STATE
#include "ThorInputBoard.h"   // TIK_* (the lid level ThorInputProbe.cpp polls)

extern "C" {
extern volatile uint32_t *volatile native_thor_bdsi __attribute__((weak_import));
extern volatile uint32_t native_thor_input_keys[] __attribute__((weak_import));
void thor_panel_probe(void);
int thor_panel_key(unsigned ev);        // ThorKeys.cpp: 1 = taken, loginwindow does not get the key
int thor_panel_dark(void);              // touch drivers: 1 = drop touches
uint32_t thor_panel_poll_ms(uint32_t ms);   // touch drivers: their period, slower in light sleep
int thor_panel_bright_on(void);         // BacklightProbe.cpp: 1 = level 3 and up
void thor_panel_bright(uint32_t value, uint32_t max);   // AppleARMBacklight.cpp: linear in light
void thor_panel_os_dark(int dark);      // AppleARMBacklight.cpp: macOS puts the display to sleep / wakes it
int thor_panel_lit(int started);        // ThorBdsi.cpp: 0 may the bottom panel be started again; 1 is the top one held on for that start
int thor_panel_bottom_down(void);       // ThorBdsi.cpp: the bottom panel's path may go down (level 7)
void thor_panel_resume(void);           // ThorBdsi.cpp, before it starts the bottom panel again
void thor_panel_quiesce(void);          // ThorBdsi.cpp, before the bottom panel's undo
int thor_panel_row(char *b, unsigned long n);   // BootLog.c
void thor_panel_finish(void);           // BootReset.c, an orderly halt or restart: panels, refresh and clocks back first, at most 1.5 s
}

namespace {
#define TPN_STR(lit) ({static const char s_[] __attribute__((section("__DATA_CONST,__const"))) = lit; s_;})
#define THOR_PANEL_FMT "[thor pwr] v1 st=%d lv=%u want=%x dark=%x slept=%x prv=%x bad=%x dis=%u off=%u on=%u sent=%u fail=%u retry=%u ack=%u err=%d on_us=%u key=%u lid=%u/%u/%u ref=%u hw=%x/%x ctl=%x/%x bl=%u/%u of %u/%u n=%u os=%u clk=%u/%u why=%u gate=%u/%u cr=%u ln=%x"
constexpr uint32_t kStartMs = 45000, kPollMs = 200, kRetryMs = 1000, kGateMs = 120000;
struct State {
    IOLock *lock, *bus;              // lock: want and the thread's sleep; bus: one packet, against thor_panel_quiesce
    IOMemoryMap *map[THOR_PANEL_NWIN];
    volatile uint32_t *va[THOR_PANEL_NWIN];
    thor_panel panel;
    thor_want want;
    uint32_t state, quiet, refused, wake, finish, id[4];
    uint32_t top_dbv, bot_fixed, os_was;   // brightness asked for: top (0 none yet), bottom (0 follows the top); macOS's last dark / lit
    uint32_t held;                   // the thread has seen the bottom panel's start and keeps the panels on
    uint64_t dark_ms;                // since when the panels are wanted dark (0 lit)
    uint64_t until_ms;               // kern.thor_panel_ask seconds: lit again at this time (0 none)
    sysctl_oid oid[3];
};
State *gState;                       // on the heap, never freed

uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint64_t uptimeMs() {return uptimeUs() / 1000ull;}
State *running() {State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE); return s && __atomic_load_n(&s->state, __ATOMIC_ACQUIRE) == 2u ? s : nullptr;}
bool bottomLit() {
    volatile uint32_t *k = &native_thor_bdsi ? __atomic_load_n(&native_thor_bdsi, __ATOMIC_ACQUIRE) : nullptr;
    return k && k[TB6_STATE] == 2u;
}
bool bottomStarts() {
    volatile uint32_t *k = &native_thor_bdsi ? __atomic_load_n(&native_thor_bdsi, __ATOMIC_ACQUIRE) : nullptr;
    return k && k[TBR_N] && k[TB6_STATE] == 1u;
}
uint32_t avail(State *s) {return 1u << THOR_PANEL_TOP | (!__atomic_load_n(&s->quiet, __ATOMIC_ACQUIRE) && bottomLit() ? 1u << THOR_PANEL_BOT : 0u);}

uint32_t opRd(void *c, unsigned w, uint32_t off) {return static_cast<State *>(c)->va[w][off / 4u];}
int opWr(void *c, unsigned w, uint32_t off, uint32_t v) {
    State *s = static_cast<State *>(c);
    if (!thor_panel_store_ok(s->panel.level, w, off, v)) {++s->refused; return 0;}
    s->va[w][off / 4u] = v;
    __asm__ volatile("dsb sy" ::: "memory");
    return 1;
}
uint32_t opNow(void *) {return static_cast<uint32_t>(uptimeUs());}
void opSleep(void *, uint32_t us) {if (us >= 1000u) IOSleep(us / 1000u); else IODelay(us);}
int opEnter(void *c, unsigned p) {
    State *s = static_cast<State *>(c);
    IOLockLock(s->bus);
    if (avail(s) >> p & 1u) return 1;
    IOLockUnlock(s->bus);
    return 0;
}
void opLeave(void *c, unsigned) {IOLockUnlock(static_cast<State *>(c)->bus);}
int opLit(void *c) {return __atomic_load_n(&static_cast<State *>(c)->want.dark, __ATOMIC_ACQUIRE) == 0u;}

bool mapWindow(State *s, unsigned w, uint64_t phys, bool rw) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, w <= THOR_PANEL_W_BOT ? 0x400 : 0x1000);
    s->map[w] = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | (rw ? 0 : kIOMapReadOnly)) : nullptr;
    if (memory) memory->release();
    s->va[w] = s->map[w] ? reinterpret_cast<volatile uint32_t *>(s->map[w]->getVirtualAddress()) : nullptr;
    return s->va[w] != nullptr;
}
void poke(State *s) {s->wake = 1; IOLockWakeup(s->lock, &s->wake, true);}   // lock held

void panelThread(void *arg, wait_result_t) {
    State *s = static_cast<State *>(arg);
    thread_set_thread_name(current_thread(), "thor-panel");
    const uint64_t at = uptimeMs();
    if (at < kStartMs) IOSleep(static_cast<unsigned>(kStartMs - at));
    const thor_panel_io io = {opRd, opWr, opNow, opSleep, opEnter, opLeave, opLit, s};
    s->id[0] = opRd(s, THOR_PANEL_W_TOP, TPN_HW); s->id[1] = opRd(s, THOR_PANEL_W_BOT, TPN_HW);
    s->id[2] = opRd(s, THOR_PANEL_W_TOP, TPN_CTRL); s->id[3] = opRd(s, THOR_PANEL_W_BOT, TPN_CTRL);
    if (s->id[0] != TPN_HW_V2_7 || s->id[2] != TPN_CTRL_TOP) {__atomic_store_n(&s->state, static_cast<uint32_t>(-19), __ATOMIC_RELEASE); return;}
    if (s->panel.level < 2u) {__atomic_store_n(&s->state, 3u, __ATOMIC_RELEASE); return;}   // reads only
    __atomic_store_n(&s->state, 2u, __ATOMIC_RELEASE);
    bool wasDark = false;
    for (;;) {
        IOLockLock(s->lock);
        if (&native_thor_input_keys && native_thor_input_keys[TIK_STATE] == 1u && native_thor_input_keys[TIK_POLLS])
            thor_want_lid(&s->want, native_thor_input_keys[TIK_LID_LEVEL]);
        if (s->until_ms && uptimeMs() >= s->until_ms) {s->until_ms = 0; s->want.dark = 0;}
        if (s->panel.disabled || __atomic_load_n(&s->finish, __ATOMIC_ACQUIRE)) s->want.dark = 0;
        const bool held = bottomStarts(), dark = s->want.dark != 0u && !held;   // about 3 s; an off asked for meanwhile follows
        __atomic_store_n(&s->dark_ms, !s->want.dark ? 0ull : s->dark_ms ? s->dark_ms : uptimeMs(), __ATOMIC_RELEASE);
        s->wake = 0;
        __atomic_store_n(&s->held, held ? 1u : 0u, __ATOMIC_RELEASE);
        IOLockUnlock(s->lock);

        uint32_t wait = kPollMs;
        thor_panel_seen(&s->panel, avail(s));
        if (dark) {
            if (!thor_panel_off(&s->panel, &io, avail(s))) continue;   // failed: disabled is set, the next pass turns everything on
            wasDark = true;
            // The bottom panel's start (ThorBdsi.cpp, up to 45 s) measures the top's frames: no stop before kGateMs.
            if (uptimeMs() >= kGateMs && !bottomStarts() && !opLit(s)) (void)thor_panel_gate(&s->panel, &io);
        } else {
            if (wasDark && !held) {
                // The key was not reported to macOS, so it is told about the user here (also ends a display sleep of its own).
                if (IOPMrootDomain *root = IOService::getPMRootDomain()) root->requestUserActive(root, "thor panel");
                wasDark = false;
            }
            if (!thor_panel_on(&s->panel, &io, avail(s))) wait = kRetryMs;
            const uint32_t top = __atomic_load_n(&s->top_dbv, __ATOMIC_RELAXED), fixed = __atomic_load_n(&s->bot_fixed, __ATOMIC_RELAXED);
            const uint32_t want[THOR_PANEL_N] = {top, fixed ? fixed : top ? thor_panel_bot_dbv(top) : 0u};
            (void)thor_panel_bl(&s->panel, &io, avail(s), want);
        }
        IOLockLock(s->lock);
        if (!s->wake) {
            uint64_t deadline = 0;
            clock_interval_to_deadline(wait, kMillisecondScale, &deadline);
            IOLockSleepDeadline(s->lock, &s->wake, deadline, THREAD_UNINT);
        }
        IOLockUnlock(s->lock);
    }
}

int askSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *s = running();
    int value = s ? static_cast<int>(s->want.dark == 0u) : -1;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (!s || (s->panel.disabled && value != 1)) return ENXIO;
    if (value != 0 && value != 1 && (value < 5 || value > 3600)) return EINVAL;
    IOLockLock(s->lock);
    if (value == 1) s->want.dark = 0; else s->want.dark |= THOR_WANT_USER;
    s->until_ms = value > 1 ? uptimeMs() + 1000ull * static_cast<uint64_t>(value) : 0ull;
    poke(s);
    IOLockUnlock(s->lock);
    return 0;
}
int bottomSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    State *s = running();
    int value = s ? static_cast<int>(s->bot_fixed) : 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (!s) return ENXIO;
    if (value && (value < static_cast<int>(THOR_PANEL_BOT_MIN) || value > static_cast<int>(THOR_PANEL_BOT_MAX))) return EINVAL;
    __atomic_store_n(&s->bot_fixed, static_cast<uint32_t>(value), __ATOMIC_RELAXED);
    IOLockLock(s->lock); poke(s); IOLockUnlock(s->lock);
    return 0;
}
int rowSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char b[560];
    const int n = thor_panel_row(b, sizeof b);
    return n > 0 ? SYSCTL_OUT(req, b, static_cast<size_t>(n) + 1u) : ENOENT;
}
void addOid(sysctl_oid *o, const char *name, int kind, int (*fn)(struct sysctl_oid *, void *, int, struct sysctl_req *), const char *fmt, const char *descr) {
    // CTLFLAG_OID2 with oid_descr and oid_version: arm64 panics without them (ShengBattery.cpp).
    o->oid_parent = &sysctl__kern_children; o->oid_number = OID_AUTO; o->oid_kind = kind | static_cast<int>(CTLFLAG_LOCKED | CTLFLAG_OID2);
    o->oid_name = name; o->oid_handler = fn; o->oid_fmt = fmt; o->oid_descr = descr; o->oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(o);
}
}  // namespace

extern "C" int thor_panel_key(unsigned ev) {
    State *s = running();
    if (!s || s->panel.disabled) return 0;
    IOLockLock(s->lock);
    thor_want_key(&s->want, ev);
    if (!s->want.dark) s->until_ms = 0;
    poke(s);
    IOLockUnlock(s->lock);
    return 1;
}
extern "C" int thor_panel_dark(void) {
    State *s = running();
    // In macOS's own display sleep touches pass: they wake it, as any input does.
    return s && (__atomic_load_n(&s->want.dark, __ATOMIC_RELAXED) & THOR_WANT_USER) != 0u;
}
extern "C" uint32_t thor_panel_poll_ms(uint32_t ms) {
    State *s = running();
    return s ? thor_panel_period(s->panel.level, __atomic_load_n(&s->want.dark, __ATOMIC_RELAXED), __atomic_load_n(&s->panel.dark, __ATOMIC_RELAXED), ms) : ms;
}
extern "C" int thor_panel_bright_on(void) {
    State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    return s && s->panel.level >= 3u && static_cast<int32_t>(s->state) > 0;
}
extern "C" void thor_panel_bright(uint32_t value, uint32_t max) {
    State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!s || !value) return;
    __atomic_store_n(&s->top_dbv, thor_panel_top_dbv(value, max), __ATOMIC_RELAXED);
    IOLockLock(s->lock); poke(s); IOLockUnlock(s->lock);
}
extern "C" void thor_panel_os_dark(int dark) {
    State *s = running();
    if (!s) return;
    IOLockLock(s->lock);
    if (!s->panel.disabled) thor_want_os(&s->want, &s->os_was, dark);
    poke(s);
    IOLockUnlock(s->lock);
}
extern "C" void thor_panel_quiesce(void) {
    State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!s || __atomic_exchange_n(&s->quiet, 1u, __ATOMIC_ACQ_REL)) return;
    IOLockLock(s->bus);      // a packet that is on its way ends within 0.3 s
    IOLockUnlock(s->bus);
}
extern "C" void thor_panel_resume(void) {
    if (State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) __atomic_store_n(&s->quiet, 0u, __ATOMIC_RELEASE);   // avail still needs bottomLit()
}
extern "C" int thor_panel_lit(int started) {
    State *s = running();
    if (s && started) return __atomic_load_n(&s->held, __ATOMIC_ACQUIRE) && thor_panel_top_runs(&s->panel, 0u);
    return !s || (!__atomic_load_n(&s->finish, __ATOMIC_ACQUIRE) && thor_panel_top_runs(&s->panel, __atomic_load_n(&s->want.dark, __ATOMIC_ACQUIRE)));
}
extern "C" int thor_panel_bottom_down(void) {
    State *s = running();
    const uint64_t at = s ? __atomic_load_n(&s->dark_ms, __ATOMIC_ACQUIRE) : 0ull;
    return at && thor_panel_down_due(&s->panel, __atomic_load_n(&s->want.dark, __ATOMIC_ACQUIRE), uptimeMs() - at);
}
// Takes no lock and touches no register: the panel thread does the work.
extern "C" void thor_panel_finish(void) {
    State *s = running();
    if (!s) return;
    __atomic_store_n(&s->finish, 1u, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 150u && (__atomic_load_n(&s->panel.dark, __ATOMIC_ACQUIRE) || __atomic_load_n(&s->panel.rf_off, __ATOMIC_ACQUIRE) ||
                                      __atomic_load_n(&s->panel.clk_off, __ATOMIC_ACQUIRE)); ++i) IOSleep(10);
}
extern "C" int thor_panel_row(char *b, unsigned long n) {
    State *s = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!s) return 0;
    const thor_panel &p = s->panel;
    const thor_want &w = s->want;
    return snprintf(b, n, TPN_STR(THOR_PANEL_FMT), static_cast<int>(s->state), p.level, w.dark, p.dark, p.slept, p.proven, p.bad, p.disabled,
                    p.offs, p.ons, p.sent, p.fails, p.retries, p.ackerr, p.err, p.on_us, w.keys, w.lid, w.lid_open_seen, w.lids, s->refused,
                    s->id[0], s->id[1], s->id[2], s->id[3], p.bl_sent[0], p.bl_sent[1], s->top_dbv, s->bot_fixed, p.bl_n, s->os_was,
                    p.rf_off, p.clk_off, p.clk_why, p.gates, p.ungates, p.clk_retry, p.clk_lane);
}
// Called once on the boot thread (LegacyDisplayProbe.cpp, after thor_bdisp_probe).
extern "C" void thor_panel_probe(void) {
    unsigned level = 0;
    if (!PE_parse_boot_argn("thor-pwr", &level, sizeof level) || level < 1u || level > 7u || gState) return;
    State *s = static_cast<State *>(IOMallocZero(sizeof(State)));
    if (!s) return;
    thor_panel_init(&s->panel, level);
    s->state = 1;
    s->lock = IOLockAlloc(); s->bus = IOLockAlloc();
    if (!s->lock || !s->bus || !mapWindow(s, THOR_PANEL_W_TOP, THOR_PANEL_DSI1_PHYS, level >= 2u) ||
        !mapWindow(s, THOR_PANEL_W_BOT, THOR_PANEL_DSI0_PHYS, level >= 2u) ||
        (level >= 5u && (!mapWindow(s, THOR_PANEL_W_CC, THOR_PANEL_CC_PHYS, true) || !mapWindow(s, THOR_PANEL_W_CTL, THOR_PANEL_CTL_PHYS, true) ||
                         !mapWindow(s, THOR_PANEL_W_INTF, THOR_PANEL_INTF_PHYS, true) || !mapWindow(s, THOR_PANEL_W_PHY, THOR_PANEL_PHY_PHYS, true)))) s->state = static_cast<uint32_t>(-12);
    __atomic_store_n(&gState, s, __ATOMIC_RELEASE);
    addOid(&s->oid[0], TPN_STR("thor_panel"), CTLTYPE_STRING | CTLFLAG_RD, rowSysctl, TPN_STR("A"), TPN_STR("AYN Thor panels off / on: state and counters (read only)"));
    if (s->state != 1u) return;
    addOid(&s->oid[1], TPN_STR("thor_panel_ask"), CTLTYPE_INT | CTLFLAG_RW, askSysctl, TPN_STR("I"), TPN_STR("AYN Thor panels: 0 dark, 1 lit, 5..3600 dark for that many seconds"));
    if (level >= 3u)
        addOid(&s->oid[2], TPN_STR("thor_bottom_bl"), CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY, bottomSysctl, TPN_STR("I"), TPN_STR("AYN Thor bottom panel brightness: 0 follows the top panel, 8..255 fixed"));
    thread_t thread = nullptr;
    if (kernel_thread_start(panelThread, s, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else s->state = static_cast<uint32_t>(-11);
}
