// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor battery client (thor-batt=1 or 2 with thor-adsp=2; only linked in a build with THOR_ADSP_START). Reads the 18 properties of
// ThorBatt.h from the DSP's battery manager and keeps them for the [thor batt] rows. One request at a time, 2 s for its answer, a pass every
// 30 s. Nothing else is ever sent: no notification request, no write, no answer to UCSI, altmode or notification messages (counted).
// thor-batt=2 also tells macOS: a power source, made at the first pass ThorBattPub.h lets through, then updated as it says. A pass ends with
// the first read that fails, and the next one follows sooner. It asks for no shutdown and sets no warning level. With thor-lowbat a whole pass that
// is low is followed by a check: some of the same reads again, as ThorLowBat.h says. All of it runs on the client's
// thread, which holds no lock of this file then: updateStatus and registerService call back into IOKit.
// Codec and rows: ThorBatt.h. Host test: tests/thor_adsp_start_host.cpp.
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include "ShengAdsp.h"
#include "ThorBattPub.h"
#include "ThorLowBat.h"

extern "C" {
volatile uint32_t native_thor_batt[TBAT_WORDS];   // TBAT_* (BootLog.c)
volatile int32_t native_thor_batt_class;          // LegacyDisplayProbe.cpp: 2 when ThorBatterySource is registered
int thor_battery_start(int publish);
}

// The battery as macOS sees it. powerd takes any IOPMPowerSource; it needs BatteryInstalled, CurrentCapacity and MaxCapacity.
class ThorBatterySource : public IOPMPowerSource {
    OSDeclareDefaultStructors(ThorBatterySource)
    void put(const char *key, OSObject *value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol && value) setPSProperty(symbol, value);
        OSSafeReleaseNULL(symbol);
    }
    // IOPMPowerSource has no remover, and updateStatus only copies what is there.
    void drop(const char *key) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol && properties->getObject(symbol)) {
            properties->removeObject(symbol);
            removeProperty(symbol);
            settingsChangedSinceUpdate = true;
        }
        OSSafeReleaseNULL(symbol);
    }
    void number(const char *key, int value) {
        OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(static_cast<long long>(value)), 32);
        put(key, n);
        OSSafeReleaseNULL(n);
    }
    void flag(const char *key, int value) {   // -1: not known
        if (value < 0) drop(key); else put(key, value ? kOSBooleanTrue : kOSBooleanFalse);
    }
public:
    // Everything macOS is told; no pass: the state is unknown. powerd (BatteryTimeRemaining.m) has no way to lose a source: it looks at no
    // message but the battery's (:933), so a terminated service keeps its last numbers, and so does one with BatteryInstalled false (:862-899
    // return before anything is published). MaxCapacity 0 is its "bad reading": it publishes 0 of 0 (:4493-4511). External power is set with
    // it, as powerd has it without a battery (:4810-4813); else the 1 % it computes (:1583) would give the final low battery warning (:1299-1310),
    // and AppleRawExternalConnected, or the percentage could not rise again afterwards (:1588). powerd keeps an old voltage or current when the
    // key is missing (:587-616), so these are 0. Without CurrentCapacity and MaxCapacity it skips the update (:831).
    // Left out: Temperature (the unit macOS expects is not confirmed) and DesignCapacity (next to MaxCapacity=100 powerd's health check
    // would report a worn battery after 7 days). Both are in the [thor batt] v1 row.
    void tell(const thor_batt_pass *s) {
        const auto milli = [&](unsigned field) {return s ? thor_batt_milli(s->value[field]) : 0;};
        const bool external = !s || s->value[TBF_USB_ONLINE] == 1;
        setBatteryInstalled(true);
        setExternalConnected(external);
        setExternalChargeCapable(external);
        flag("AppleRawExternalConnected", external);   // powerd on arm64 lets the shown percentage rise only with this
        flag(kIOPMPSIsChargingKey, s ? thor_batt_charging(s) : -1);
        flag("FullyCharged", s ? thor_batt_charged(s) : -1);
        setAtWarnLevel(false);
        setAtCriticalLevel(false);
        setCurrentCapacity(s ? static_cast<unsigned>(thor_batt_percent(s->value[TBF_CAPACITY])) : 0u);
        setMaxCapacity(s ? 100u : 0u);
        setTimeRemaining(0xffff);                      // powerd's word for "not known"
        number(kIOPMPSVoltageKey, milli(TBF_VOLTAGE));
        number(kIOPMPSAmperageKey, milli(TBF_CURRENT));
        number("InstantAmperage", milli(TBF_CURRENT));
        if (s) {
            number("AppleRawCurrentCapacity", milli(TBF_CHARGE));
            number("AppleRawMaxCapacity", milli(TBF_FULL));
            number(kIOPMPSCycleCountKey, s->value[TBF_CYCLES]);
            drop(kIOPMPSErrorConditionKey);
        } else {
            drop("AppleRawCurrentCapacity");
            drop("AppleRawMaxCapacity");
            drop(kIOPMPSCycleCountKey);
            OSString *text = OSString::withCString("StaleGauge");
            put(kIOPMPSErrorConditionKey, text);
            OSSafeReleaseNULL(text);
        }
        updateStatus();
    }
};
OSDefineMetaClassAndStructors(ThorBatterySource, IOPMPowerSource)

namespace {
volatile uint32_t *const k = native_thor_batt;
ShengAdspChannel *gChannel;
IOLock *gLock;         // gField and the words, between the client's thread and the DSP thread's callbacks; never held across a send or a wait
unsigned gField = TBF_FIELDS;   // the field asked for; with thor-batt=2 it stays after a timeout, until its answer came or gQuiet
bool gPublish;         // thor-batt=2; set before the thread starts and never cleared: late answers are kept out also when macOS cannot be told
bool gTell;            // thor-batt=2 and macOS can be told; set before the thread starts, then the client's thread only
uint32_t gLate;        // a bit per field that timed out: the next answer may be the old one and is not used
uint64_t gUntil;       // thor-batt=2: the answer to gField counts before this, whenever the client's thread runs
uint64_t gQuiet;       // thor-batt=2, client's thread: nothing is sent before this while an answer is outstanding
bool gUp;
uint32_t gUps;         // times the channel came up
char gEvent;

void wake() {thread_wakeup(reinterpret_cast<event_t>(&gEvent));}
uint64_t nowMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000ull;}

// gField got no answer in time, or the channel went down. Lock held. With thor-batt=2 once per question, by whichever thread sees it first.
void timedOut() {
    if (gPublish && (gLate >> gField & 1u)) return;
    thor_batt_missed(k, gField, TBAT_TMO);
    gLate |= 1u << gField;
}
void state(void *, int up) {
    IOLockLock(gLock);
    gUp = up != 0;
    if (gUp) {++gUps; if (!gPublish) gLate = 0;}
    else if (gPublish && gField != TBF_FIELDS) timedOut();   // given up: its answer may still come, ends the quiet time and counts for nothing
    k[TBAT_STATE] = up ? (k[TBAT_COMPLETE] ? 3u : 2u) : 4u;
    IOLockUnlock(gLock);
    wake();
}
void receive(void *, const uint8_t *data, uint32_t length) {
    const uint64_t arrived = nowMs();
    IOLockLock(gLock);
    if (gPublish && gField != TBF_FIELDS && arrived >= gUntil) timedOut();
    const bool answered = thor_batt_receive(k, gField, data, length);
    if (answered) {
        if (gLate >> gField & 1u) {gLate &= ~(1u << gField); k[TBAT_VALID] = k[TBAT_VALID] & ~(1u << gField);}
        gField = TBF_FIELDS;
    }
    IOLockUnlock(gLock);
    if (answered) wake();
}
template <typename F> bool locked(F f) {
    IOLockLock(gLock);
    const bool value = f();
    IOLockUnlock(gLock);
    return value;
}
// Sleeps until done() (looked at under the lock) or the time; returns done(). The wait is registered with the lock held and the lock is
// not taken again before thread_block: a contended IOLockLock registers a wait of its own, and two on one thread panic.
template <typename F> bool waitFor(uint64_t until, F done) {
    for (;;) {
        IOLockLock(gLock);
        const bool value = done();
        const uint64_t now = nowMs();
        if (value || now >= until) {IOLockUnlock(gLock); return value;}
        assert_wait_timeout(reinterpret_cast<event_t>(&gEvent), THREAD_UNINT, static_cast<uint32_t>(until - now), kMillisecondScale);
        IOLockUnlock(gLock);
        thread_block(THREAD_CONTINUE_NULL);
    }
}

// Returns false when the pass cannot go on (channel down, or nothing is taken any more; with thor-batt=2 also when the field was not read).
bool ask(unsigned field) {
    uint8_t message[THOR_ADSP_BM_BYTES];
    thor_batt_request(field, message);
    if (!locked([=] {if (gUp) {gField = field; gUntil = nowMs() + THOR_BATT_TIMEOUT_MS;} return gUp;})) return false;
    const int rc = sheng_adsp_send(gChannel, message, sizeof message);
    if (rc) {
        locked([=] {gField = TBF_FIELDS; thor_batt_missed(k, field, rc == THOR_ADSP_SEND_REFUSED ? TBAT_REFUSED : TBAT_ERR); return true;});
        return !gPublish && rc == THOR_ADSP_SEND_REFUSED;
    }
    k[TBAT_REQ] = k[TBAT_REQ] + 1u;
    if (!waitFor(gPublish ? gUntil : nowMs() + THOR_BATT_TIMEOUT_MS, [] {return gField == TBF_FIELDS || !gUp;}))
        locked([] {if (gField != TBF_FIELDS) {timedOut(); if (!gPublish) gField = TBF_FIELDS;} return true;});
    if (gPublish) {   // also when the channel went down: the answer may still come
        gQuiet = nowMs() + THOR_BATT_QUIET_MS;
        return locked([=] {return gField == TBF_FIELDS && (k[TBAT_VALID] >> field & 1u);});
    }
    return locked([] {if (!gUp) gField = TBF_FIELDS; return gUp;});
}

// ---- thor-batt=2, the client's thread only, never with gLock held ----
constexpr uint64_t kLookMs = 10000;   // how often the age is looked at
thor_batt_pub gPub;
unsigned gQuick;       // passes that followed sooner, in a row
ThorBatterySource *gSource;

// The row shows what macOS was told.
void told() {
    const thor_batt_pass *s = gPub.known ? &gPub.last : nullptr;
    gSource->tell(s);
    k[TBAT_PUB_PCT] = static_cast<uint32_t>(s ? thor_batt_percent(s->value[TBF_CAPACITY]) : -1);
    k[TBAT_PUB_EXT] = static_cast<uint32_t>(s ? s->value[TBF_USB_ONLINE] : -1);
    k[TBAT_PUB_CHG] = static_cast<uint32_t>(s ? thor_batt_charging(s) : -1);
    k[TBAT_PUB_STALE] = !s;
}
void lookAge() {
    if (gSource && thor_batt_pub_look(&gPub, nowMs())) told();
}
// Made with its values in place, so that powerd finds them when it matches the service.
bool makeSource() {
    IOService *platform = IOService::getPlatform();
    ThorBatterySource *source = platform ? OSTypeAlloc(ThorBatterySource) : nullptr;
    if (!source || !source->init() || !source->attach(platform)) {
        if (source) source->release();
        return false;
    }
    source->tell(&gPub.last);
    source->registerService();
    gSource = source;   // our reference stays: it is never taken down
    return true;
}
// Until then, or until done().
template <typename F> void rest(uint64_t until, F done) {
    for (uint64_t now; (now = nowMs()) < until && !waitFor(gPublish && until - now > kLookMs ? now + kLookMs : until, done);) lookAge();
}
// Returns when the next pass is due. s: none when the pass is not whole.
uint64_t publish(uint64_t began, uint32_t ups, const thor_batt_pass *s) {
    const uint64_t next = began + THOR_BATT_PASS_MS;
    if (!gTell) return next;
    const int verdict = s ? thor_batt_pub_pass(&gPub, s, ups, began, nowMs()) : THOR_BATT_W_INCOMPLETE;
    if (verdict == THOR_BATT_PUBLISHED) {
        if (!gSource && !makeSource()) {
            gTell = false;
            k[TBAT_PUB] = static_cast<uint32_t>(THOR_BATT_W_OBJECT);
            return next;
        }
        told();
        k[TBAT_PUB_UPD] = k[TBAT_PUB_UPD] + 1u;
    }
    if (verdict == THOR_BATT_PUBLISHED || !gPub.ever) k[TBAT_PUB] = static_cast<uint32_t>(verdict);
    // Sooner after a pass that failed, and once macOS has a battery after every pass that was not told.
    if (verdict != THOR_BATT_W_INCOMPLETE && (verdict == THOR_BATT_PUBLISHED || !gPub.ever)) gQuick = 0;
    else if (gQuick < THOR_BATT_QUICK) {++gQuick; return nowMs() + THOR_BATT_QUICK_MS;}
    return next;
}
// thor-lowbat: asks again for the fields of a look. False: one failed, or the channel came up again.
bool look(thor_batt_pass *s, uint32_t ups) {
    for (unsigned i = 0; i < TBF_FIELDS; ++i) if (THOR_LOWBAT_FIELDS >> i & 1u) {
        if (!ask(i)) return false;
        s->value[i] = static_cast<int32_t>(k[TBAT_VALUE + i]);
        lookAge();
    }
    return locked([=] {return gUps == ups;});
}
uint64_t passDone(uint64_t began, uint32_t ups, bool whole) {
    thor_batt_pass s;
    whole = locked([&] {
        for (unsigned i = 0; i < TBF_FIELDS; ++i) s.value[i] = static_cast<int32_t>(k[TBAT_VALUE + i]);
        return whole && gUps == ups;   // else the channel came up again meanwhile: values of two starts
    });
    const uint64_t next = publish(began, ups, whole ? &s : nullptr);
    const int low = whole ? thor_lowbat_pass(&s, ups) : 0;   // the pass as it was read, whatever macOS is told
    if (low >= 0) return low && began + static_cast<unsigned>(low) < next ? began + static_cast<unsigned>(low) : next;
    for (int gap = 0; gap >= 0;) {   // the check
        const uint64_t start = nowMs();
        gap = thor_lowbat_look(look(&s, ups) ? &s : nullptr, start);
        if (gap > 0) rest(start + static_cast<unsigned>(gap), [] {return false;});
    }
    return nowMs() + THOR_LOWBAT_AGAIN_MS;
}

void client(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-batt");
    for (;;) {
        while (!waitFor(nowMs() + (gPublish ? kLookMs : 3600000u), [] {return gUp;})) lookAge();
        const uint64_t began = nowMs();
        uint32_t ups = 0;
        locked([&] {ups = gUps; return true;});
        unsigned field = 0;
        while (field < TBF_FIELDS && ask(field)) {++field; lookAge();}
        locked([=] {
            if (field < TBF_FIELDS) k[TBAT_VALID] = k[TBAT_VALID] & ((1u << field) - 1u);   // the rest was not read in this pass
            k[TBAT_PASSES] = k[TBAT_PASSES] + 1u;
            k[TBAT_AT] = static_cast<uint32_t>(nowMs() / 1000u);
            if (k[TBAT_VALID] == THOR_BATT_ALL) {k[TBAT_COMPLETE] = k[TBAT_COMPLETE] + 1u; if (gUp) k[TBAT_STATE] = 3u;}
            return true;
        });
        rest(passDone(began, ups, field == TBF_FIELDS), [] {return false;});
        if (!gPublish) continue;
        rest(gQuiet, [] {return gField == TBF_FIELDS;});
        locked([] {gField = TBF_FIELDS; gLate = 0; return true;});
    }
}
}  // namespace

// Before the DSP is started (AdspProbe.cpp thor_adsp_bringup). 0: no channel or no thread, and the DSP is then not started.
extern "C" int thor_battery_start(int publish) {
    static const ShengAdspClient callbacks = {state, receive};
    if (k[TBAT_STATE]) return 0;
    gLock = IOLockAlloc();
    gChannel = gLock ? sheng_adsp_channel(THOR_ADSP_PMIC_CHANNEL, 1024, 4, 0, &callbacks, nullptr) : nullptr;
    if (!gChannel) {k[TBAT_STATE] = ~0u; return 0;}
    if (publish) {
        gPublish = true;
        gTell = native_thor_batt_class == 2;   // without the class the client only reads
        for (unsigned word = 0; word < 3; ++word) k[TBAT_PUB_PCT + word] = ~0u;   // PCT, EXT, CHG
        if (!gTell) k[TBAT_PUB] = static_cast<uint32_t>(THOR_BATT_W_CLASS);
        k[TBAT_PUB_ON] = 1;
    }
    k[TBAT_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(client, nullptr, &thread) != KERN_SUCCESS) {k[TBAT_STATE] = static_cast<uint32_t>(-2); return 0;}
    thread_deallocate(thread);
    return 1;
}
