// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9U has no DSP charger domain. Publish only SM5714 samples from ButtonProbe.
#include <IOKit/IOLib.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include "S9uBat.h"   // power1a: conversions and decisions, host-tested (power1a/test/battest.c)
#include "S9uLowBat.h"   // power2b: the low-battery fallback's decisions; power2d: on by default, fresh / valid readings only (power2d/test/lbtest.c)
#include <IOKit/pwr_mgt/RootDomain.h>   // power2b: kIOPMPowerEmergency
extern "C" int s9u_poff_lowbat(void) __attribute__((weak_import));   // power2b: NativeUfs.cpp, the kern.s9u_poff sequence on its own thread
extern "C" {volatile int32_t sheng_battery_ac_connected = -1;}
extern "C" {extern volatile int32_t native_battery_stats[16];}
extern "C" {volatile int32_t native_battery_raw[10];}
extern "C" {volatile int32_t native_charger_stats[16];}
// fg2: with fg=1 the values come from the SM5714 charger/fuel gauge that ButtonProbe.cpp's fgThread polls over the I2C hub
// (native_fg_stats, same index meanings there): no DSP channel, a work-loop timer copies the latest reading every 10 s.
extern "C" {extern volatile int32_t native_fg_stats[16] __attribute__((weak_import));}
// power1a: ButtonProbe.cpp's record (S9uBat.h lists the indexes); this file writes [8] .. [14].
extern "C" {extern volatile int32_t native_s9u_bat[16] __attribute__((weak_import));}
extern "C" {volatile int32_t native_charger_auth_stats[32];}

namespace {
// power1a: sysctl kern.s9u_bat (read only), one [s9u batk] v1 row: the [s9u bat] v1 fields of BootLog.c with the uptime first and the
// age computed now. Registered once from the fg timer (work loop) after uptime 60 s, never from a static initializer. The format
// lives in __DATA_CONST,__const (the prelink __TEXT budget, skill rule 16), checked as a literal by the unevaluated sizeof.
#define SB_FMT(lit) ({static const char sb_fmt_[] __attribute__((section("__DATA_CONST,__const"))) = lit; sb_fmt_;})
#define SB_SN(b, n, lit, ...) ((void)sizeof(snprintf((char *)0, 0, lit, __VA_ARGS__)), snprintf(b, n, SB_FMT(lit), __VA_ARGS__))
uint32_t sbUptime() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return (uint32_t)(ns / 1000000000ull);}
int batSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    if (!&native_fg_stats || !&native_s9u_bat) return ENOENT;
    const volatile int32_t *s = native_battery_stats, *f = native_fg_stats, *t = native_s9u_bat;
    const uint32_t up = sbUptime(), last = (uint32_t)t[3];
    char b[640];   // worst case 526 characters (every field 11)
    const int n = SB_SN(b, sizeof b, "[s9u batk] v1 up=%u st=%d pct=%d mv=%d ma=%d soc=%x vb=%x cur=%x ocvr=%x avgr=%x s1=%x s2=%x ext=%d chg=%d full=%d "
                        "raw=%d upd=%d ok=%d n=%d last=%u age=%d err=%d cerr=%d bk=%d rc=%x poll=%d lb=%d lbt=%d stale=%d stn=%d dc=%d soc0=%x\n", up, s[0],
                        s[1], s[2], s[3], f[10], f[11], f[12], t[1], t[2], f[8] & 0xff, (f[8] >> 8) & 0xff, (s[5] >> 1) & 1, (s[5] >> 2) & 1,
                        (s[5] >> 3) & 1, t[8], s[6], f[13], f[15], last, last ? (int)(up - last) : -1, f[14] & 0xffff, t[4], t[5], t[7], t[6],
                        t[9], t[10], t[11], t[13], t[14], t[15]);
    return n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
}
struct sysctl_oid gBatOid;
// power2b: kern.s9u_lb (read only), one [s9u lbk] row: the fallback's state (S9uLowBat.h S9uLb) and configuration, set by the battery.
// power2d: v2 adds rd (fresh readings the decision took), inv (invalid), stl (stale) and tv (uptime of the newest fresh valid one).
volatile uint32_t gLbRow[12];   // up of the last change, state, n, act, fake_at, t_emerg, t_change, cancels, rd, inv, stl, t_valid
int lbSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char b[256];   // power2d: v2 worst case 201 characters + NUL (13 fields of 10 digits)
    const volatile uint32_t *r = gLbRow;
    const int n = SB_SN(b, sizeof b, "[s9u lbk] v2 up=%u st=%u n=%u act=%u fake=%u te=%u tc=%u can=%u rd=%u inv=%u stl=%u tv=%u now=%u\n", r[0],
                        r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], sbUptime());
    return n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
}
struct sysctl_oid gLbOid;
bool registerBatSysctl() {
    // CTLFLAG_OID2: the structure carries oid_descr and oid_version (arm64 panics without them; AdspProbe.cpp gAusOid)
    gBatOid.oid_parent = &sysctl__kern_children; gBatOid.oid_number = OID_AUTO;
    gBatOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gBatOid.oid_name = (char *)"s9u_bat"; gBatOid.oid_handler = batSysctl; gBatOid.oid_fmt = (char *)"A";
    gBatOid.oid_descr = (char *)"S9U battery as published from the SM5714 gauge (read only)"; gBatOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gBatOid);
    gLbOid.oid_parent = &sysctl__kern_children; gLbOid.oid_number = OID_AUTO;   // power2b: kern.s9u_lb
    gLbOid.oid_kind = (int)(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gLbOid.oid_name = (char *)"s9u_lb"; gLbOid.oid_handler = lbSysctl; gLbOid.oid_fmt = (char *)"A";
    gLbOid.oid_descr = (char *)"S9U low-battery fallback state (read only)"; gLbOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gLbOid);
    return true;
}
}

class ShengBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(ShengBattery)
    IOWorkLoop *loop = nullptr;
    bool published = false;
    IOTimerEventSource *fgTimer = nullptr;
    int32_t fgSeen = 0;
    bool staleSet = false, oidUp = false;   // power1a
    int lbSeen = -1;
    // power2b (S9uLowBat.h): s9lbfake=<s> hands the decision SOC 3 % and no external power from uptime s on. What macOS is told
    // (setExternalConnected and the rest above) stays the real reading. power2d: acts by default; s9lb=0 turns it into record only.
    S9uLbCfg lbCfg = {0, 0};
    S9uLb lbs = {};
    void lbRow(uint32_t up) {   // power2d: the sysctl row follows every reading (rd / inv / stl move without a state change)
        gLbRow[1] = lbs.state; gLbRow[2] = lbs.n; gLbRow[3] = lbCfg.act; gLbRow[4] = lbCfg.fake_at; gLbRow[5] = lbs.t_emerg;
        gLbRow[6] = lbs.t_change; gLbRow[7] = lbs.cancels; gLbRow[8] = lbs.rd; gLbRow[9] = lbs.inv; gLbRow[10] = lbs.stl;
        gLbRow[11] = lbs.t_valid; gLbRow[0] = up;
    }
    void lbLog(const char *what) {
        const uint32_t up = sbUptime();
        lbRow(up);
        IOLog("[s9u lb] v2 %s up=%u st=%u n=%u act=%u fake=%u te=%u tc=%u can=%u rd=%u inv=%u stl=%u\n", what, up, lbs.state, lbs.n, lbCfg.act,
              lbCfg.fake_at, lbs.t_emerg, lbs.t_change, lbs.cancels, lbs.rd, lbs.inv, lbs.stl);
    }
    void lbReading(S9uLbIn in) {   // power2d: the raw reading by value; S9uLowBat.h drops repeats, stale and invalid ones
        const uint32_t now = sbUptime(), st0 = lbs.state;
        if (s9u_lb_reading(&lbs, &lbCfg, now, in) == S9U_LB_DO_EMERG) {
            lbLog("emergency");
            IOPMrootDomain *rd = IOService::getPMRootDomain();
            if (rd) rd->receivePowerNotification(kIOPMPowerEmergency); else lbLog("no-rootdomain");
        } else if (lbs.state != st0) {
            lbLog(lbs.state == S9U_LB_ENTER ? "low" : lbs.state == S9U_LB_CANCEL ? "cancel" : "state");
        } else {
            lbRow(gLbRow[0]);
        }
    }
    void lbTick() {
        if (s9u_lb_tick(&lbs, &lbCfg, sbUptime()) != S9U_LB_DO_POFF) return;
        lbLog("poff");
        if (!s9u_poff_lowbat || s9u_poff_lowbat() != 0) {lbs.state = S9U_LB_FAILED; lbLog("poff-failed");}
    }
    void text(const char *key, const char *value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSString *v = OSString::withCString(value);
        if (symbol && v) setPSProperty(symbol, v);
        OSSafeReleaseNULL(v); OSSafeReleaseNULL(symbol);
    }
    // power1a: IOPMPowerSource has no remover; drop the key from the source dictionary and the registry, then let updateStatus notify
    void clearError() {
        const OSSymbol *symbol = OSSymbol::withCString(kIOPMPSErrorConditionKey);
        if (!symbol) return;
        properties->removeObject(symbol); removeProperty(symbol); settingsChangedSinceUpdate = true;
        symbol->release();
    }

    // SM5714 conversions as the Ubuntu port's sm5714_battery.c: SOC Q8.8 percent, VBAT 2700 mV +- raw*10/109, current sign-magnitude
    // raw*1000/2044 mA (positive while charging), STATUS1 bit 0 VBUS_POK, STATUS2 bit 3 CHG_ON, bit 5 TOPOFF.
    static void fgAction(OSObject *owner, IOTimerEventSource *sender) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self) return;
        volatile int32_t *f = native_fg_stats;
        const int32_t ok = f[13];
        __atomic_thread_fence(__ATOMIC_ACQUIRE);   // power1a: pairs with ButtonProbe.cpp's release before the count
        native_battery_stats[13] = native_battery_stats[13] + 1;   // fg4: timer ticks
        if (ok > 0 && ok != self->fgSeen) {
            self->fgSeen = ok;
            const uint32_t soc = (uint32_t)f[10] & 0xffff, vb = (uint32_t)f[11] & 0xffff, cur = (uint32_t)f[12] & 0xffff, sts = (uint32_t)f[8];
            const int percent = s9u_bat_pct(soc), mv = s9u_bat_mv(vb), ma = s9u_bat_ma(cur);   // power1a: the same formulas, in S9uBat.h
            const bool external = sts & 1, charging = external && (sts & (1u << 11)), full = external && (sts & (1u << 13));
            self->setBatteryInstalled(true);
            __atomic_store_n(&sheng_battery_ac_connected, (int32_t)external, __ATOMIC_RELEASE);
            self->setExternalConnected(external);
            self->setExternalChargeCapable(external);
            // power1a (upstream e321195b8b): powerd on arm64 reads AppleRawExternalConnected to let the shown capacity rise while charging
            self->flag("AppleRawExternalConnected", external);
            self->setIsCharging(charging && !full);
            const int lb = s9u_bat_lb(percent, external);   // power1a: warn | critical << 1, both 0 while external power is connected
            self->setAtCriticalLevel(lb & 2);
            self->setAtWarnLevel(lb & 1);
            self->setCurrentCapacity((unsigned)percent);
            self->setMaxCapacity(100);
            self->number(kIOPMPSDesignCapacityKey, S9U_BAT_DESIGN_MAH);   // power1a: DT charge-full-design 9800000 uAh
            self->setVoltage((unsigned)(mv > 0 ? mv : 0));
            self->setAmperage(ma);
            self->setTimeRemaining(0xffff);
            self->flag("FullyCharged", full);
            self->number("InstantAmperage", ma);
            native_battery_stats[1] = percent; native_battery_stats[2] = mv; native_battery_stats[3] = ma;
            native_battery_stats[5] = 1 | external << 1 | charging << 2 | full << 3;
            native_battery_stats[6] = native_battery_stats[6] + 1;
            if (&native_s9u_bat) {
                volatile int32_t *t = native_s9u_bat;
                t[8] = external; t[14] = S9U_BAT_DESIGN_MAH;
                if (lb != self->lbSeen) {self->lbSeen = lb; t[9] = lb; t[10] = (int32_t)sbUptime();}
            }
            // power2b: the real reading; the fake source acts only inside. power2d: with the good-read count and the reading's own
            // uptime (ButtonProbe.cpp sets native_s9u_bat[3] before the release; 0 when the record is missing: never fresh)
            const S9uLbIn lbIn = {(uint32_t)ok, &native_s9u_bat ? (uint32_t)native_s9u_bat[3] : 0u, soc, vb, sts};
            self->lbReading(lbIn);
            if (!self->published) {
                self->published = true;
                self->registerService();
                native_battery_stats[0] = 4;
                IOLog("fg4 battery: published %d%% %d mV %d mA\n", percent, mv, ma);
            }
            self->updateStatus();
        }
        // power1a: a published reading older than S9U_BAT_STALE_S is stale: ErrorCondition StaleGauge and stage 5 until a new one lands
        if (self->published && &native_s9u_bat) {
            volatile int32_t *t = native_s9u_bat;
            const uint32_t now = sbUptime(), last = (uint32_t)t[3];
            t[12] = last ? (int32_t)(now - last) : -1;
            const bool stale = s9u_bat_stale(now, last);
            if (stale != self->staleSet) {
                self->staleSet = stale; t[11] = stale; t[13] = t[13] + 1;
                if (stale) {self->text(kIOPMPSErrorConditionKey, "StaleGauge"); native_battery_stats[0] = 5;}
                else {self->clearError(); native_battery_stats[0] = 4;}
                self->updateStatus();
            }
            if (!self->oidUp && now >= 60) self->oidUp = registerBatSysctl();
        }
        if (self->published) self->lbTick();   // power2b
        sender->setTimeoutMS(self->published ? 10000 : 2000);
    }

    void number(const char *key, int64_t value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, 32);
        if (symbol && n) setPSProperty(symbol, n);
        OSSafeReleaseNULL(n); OSSafeReleaseNULL(symbol);
    }
    void flag(const char *key, bool value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol) setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(symbol);
    }
public:
    bool startBattery() {
    loop = IOWorkLoop::workLoop();
        if (!loop) return false;
        native_battery_stats[0] = 1;
        unsigned fg = 0;
        if (PE_parse_boot_argn("fg", &fg, sizeof fg) && fg == 1) {
            if (!&native_fg_stats) return false;
            fgTimer = IOTimerEventSource::timerEventSource(this, &ShengBattery::fgAction);
            if (!fgTimer || loop->addEventSource(fgTimer) != kIOReturnSuccess) return false;
            native_battery_stats[0] = 3;
            native_battery_stats[15] = 0x46;   // 'F': fuel-gauge source
            unsigned v = 0;   // power2b; power2d: on unless s9lb=0
            lbCfg.act = (PE_parse_boot_argn("s9lb", &v, sizeof v) && v == 0) ? 0 : 1;
            v = 0;
            if (PE_parse_boot_argn("s9lbfake", &v, sizeof v) && v > 0) lbCfg.fake_at = v;
            lbLog("config");
            fgTimer->setTimeoutMS(2000);
            return true;
        }
        return false;
    }
};
OSDefineMetaClassAndStructors(ShengBattery, IOPMPowerSource)

// Called by BatteryProbe.cpp once this file's classes are registered.
extern "C" void sheng_battery_start(void) {
    unsigned fg = 0;
    if (!PE_parse_boot_argn("fg", &fg, sizeof fg) || fg != 1 || !&native_fg_stats) return;
    ShengBattery *battery = OSTypeAlloc(ShengBattery);
    if (!battery || !battery->init() || !battery->attach(IOService::getPlatform())) {
        if (battery) battery->release();
        native_battery_stats[0] = -1;
        return;
    }
    if (!battery->startBattery()) {
        native_battery_stats[0] = native_battery_stats[0] > 0 ? -native_battery_stats[0] - 1 : -1;
        battery->detach(IOService::getPlatform());
        battery->release();
        return;
    }
    battery->release();  // the platform's attachment keeps it
}

// No charger commands on S9U, including from keyboard and charge-limit notifications.
extern "C" void sheng_battery_keyboard_attached(int) {}
extern "C" void sheng_battery_charge_limit_refresh(void) {}
