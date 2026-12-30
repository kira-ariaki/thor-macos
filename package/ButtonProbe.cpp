// SPDX-License-Identifier: BSD-2-Clause-Patent
// Power and volume buttons of the sheng board (boot argument buttons=1), sent as the Consumer Power, Volume Increment and Volume
// Decrement bits of the HID input device's report 2 (drivers/ShengHidInput).
// The devicetree facts: power is the PMK8550 PON (SPMI SID 0, peripheral 0x13, interrupt 7 "pwrkey"), volume down its RESIN (interrupt 6),
// volume up the PM8550 GPIO 6 (SID 1, peripheral 0x8d, active low with a pull-up, gpio-keys). All three are PMIC peripheral interrupts the
// SPMI arbiter (spmi@c400000, EE 0) gathers into its "periph_irq", PDC pin 1, which the PDC forwards as SPI 481 (qcom,pdc-ranges 0 -> 480).
// Register layout as the mainline spmi-pmic-arb (version 7) and qcom-pdc (version 3.2: the enable bit sits in IRQ_i_CFG) drivers use it:
// per APID in the "chnls" window +0x100 ACC_ENABLE, +0x104 IRQ_STATUS, +0x108 IRQ_CLEAR; the owner's accumulated status words at "intr" +
// 0x1000 * EE + 4 * word; in the peripheral 0x10 RT_STS, 0x11 SET_TYPE, 0x12 POLARITY_HIGH, 0x13 POLARITY_LOW, 0x14 LATCHED_CLR, 0x15 EN_SET.
// The interrupt handler acknowledges and wakes one thread; the thread reads the three levels and reports a change. Nothing polls.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/pwr_mgt/RootDomain.h>
#endif
extern "C" {
#include "BootResetCore.h"
#include "ShengSleep.h"
}
#include "S9uBat.h"   // power1a: poll schedule and backoff, host-tested (power1a/test/battest.c)
#include "S9uPwr.h"   // ss2: Power key out of HID and the lid read (s9pwr=1 only), host-tested (syssleep1/c/test/pwrtest.c)

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
// [0] stage (1 mapped, 2 configured, 3 armed, -9 masked after an interrupt storm, other negatives: the step that failed), [1] interrupts, [2] reports, [3] pressed mask,
// [4] power APID, [5] GPIO APID, [6] interrupts of other APIDs cleared, [7] PDC version, [8] last error, [9] spurious interrupts
extern "C" {volatile int32_t native_buttons_stats[10];}
// fg18 diagnostics: [0] synthetic presses done, [1] latched-clear writes that failed in the handler, [2] power LATCHED_STS<<8|EN, [3] gpio
// LATCHED_STS<<8|EN, [4] polls, [5] polls that found a latched bit with no interrupt since the previous poll, [6] arbiter IRQ_STATUS pon<<8|gpio, [7] read error.
extern "C" {volatile int32_t native_buttons_diag[8];}
// Wall clock from the PMK8550 RTC (boot argument rtc-off=<seconds>): [0] stage (1 started, 2 mapped, 3 found, 4 read, 5 set, negative the
// failed step), [1] RTC APID, [2] counter seconds, [3] RTC_CTRL, [4] calendar seconds after the set (low 31 bits), [5] last error, [6] reads.
extern "C" {volatile int32_t native_rtc_stats[7];}
// ss2 (s9pwr=1): S9uPwr.h S9U_PW_* slots (BootLog "[s9u pwr] v1", kern.s9u_pwr in AppleARMBacklight.cpp). Zero without s9pwr=1.
extern "C" {volatile int32_t native_s9u_pwr[S9U_PW_SLOTS];}

namespace {
constexpr uint64_t kCore = 0xc400000, kObsrvr = 0xc440000, kChnls = 0xc500000, kIntr = 0xc4c0000, kCnfg = 0xc42d000, kPdc = 0xb220000;
constexpr uint64_t kTlmm = 0x0f100000;   // ss2: TLMM (pinctrl-sm8550), one 4 KiB page per pin; only GPIO 107's, read only
constexpr uint32_t kPonPpid = 0x013, kGpioPpid = 0x18d;
constexpr uint8_t kPowerBit = 1u << 7, kResinBit = 1u << 6, kGpioBit = 1u << 0;
constexpr uint32_t kAccEnable = 0x100, kIrqStatus = 0x104, kIrqClear = 0x108;
constexpr uint8_t kRtSts = 0x10, kSetType = 0x11, kPolHigh = 0x12, kPolLow = 0x13, kLatchedClr = 0x14, kEnSet = 0x15;
constexpr uint32_t kPdcPin = 1, kSpi = 481, kPdcVersion = 0x1000, kPdcCfg = 0x110, kPdcEnableBank = 0x10;
// Report 2 bits (NativeHidInput): 1 Power, 2 Volume Increment, 3 Volume Decrement.
constexpr uint32_t kReportPower = 1u << 1, kReportVolumeUp = 1u << 2, kReportVolumeDown = 1u << 3;

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gCore, gCnfg, gObs, gChn, gIntr, gPdc;
br_arbiter gArb;
int gPon = -1, gGpio = -1;
uint32_t gApids;
volatile uint32_t gEvents;
void (*volatile gSink)(void *, uint32_t);
// Set by sheng_buttons_sleep_check when the power key woke the system: the thread then reports neither that press nor its release.
int gSwallowPower;
// Set with it: the thread asks the power manager for user activity once, which makes the wake a full one (the press itself is not reported).
int gWakeUserActive;
void *volatile gSinkContext;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
volatile uint32_t *apidReg(int apid, uint32_t reg) {return gChn.va + (BR_CHNL_APID_STRIDE * (uint32_t)apid + reg) / 4;}
void fail(int step, int error) {native_buttons_stats[8] = error; native_buttons_stats[0] = -step;}
// ss2: the Power key / lid state (S9uPwr.h), its lock (the buttons thread, the synthetic press and the lid thread), the lid pin's page.
s9u_pwr gPwr;
IOLock *gPwrLock;
Window gLid;
// ss2: every report to the HID sink goes through here. Without s9pwr=1 (gPwr.mode 0) the sink gets the mask, as before ss2.
void deliver(void (*sink)(void *, uint32_t), uint32_t mask) {
    if (!gPwr.mode) {sink(gSinkContext, mask); return;}
    uint32_t out = 0;
    IOLockLock(gPwrLock);
    const int send = s9u_pwr_keys(&gPwr, mask, &out);
    IOLockUnlock(gPwrLock);
    if (send) sink(gSinkContext, out);
}

// The APID that serves ppid with its interrupts owned by this EE, as the mainline driver chooses it; -1 when there is none.
int findApid(uint32_t ppid) {
    int found = -1;
    for (uint32_t i = 0; i < gApids; ++i) {
        uint32_t map = gCore.va[(BR_APID_MAP + 4 * i) / 4];
        if (!map || ((map >> 8) & 0xfff) != ppid) continue;
        const bool irqOwner = (map >> 24) & 1;
        if (irqOwner && (gCnfg.va[(BR_CNFG_OWNER + 4 * i) / 4] & 7u) == gArb.ee) found = (int)i;
    }
    return found;
}
// Both edges of the given interrupt bits, latched state cleared, then enabled in the peripheral. A command that ends with an error is
// retried with the whole sequence: the peripheral answers NACK while its power state settles (kbd2: the PON reads failed this way once
// at boot, kbd1 the same code succeeded). Returns 0, or (step << 2) | rc of the last failure, step 1..8 within the sequence.
int armPeripheral(int apid, uint8_t bits) {
    for (unsigned attempt = 0; ; ++attempt) {
        uint8_t type = 0, high = 0, low = 0;
        int rc = br_read8(gObs.va, &gArb, apid, kSetType, &type);
        unsigned step = 1;
        if (!rc) {step = 2; rc = br_read8(gObs.va, &gArb, apid, kPolHigh, &high);}
        if (!rc) {step = 3; rc = br_read8(gObs.va, &gArb, apid, kPolLow, &low);}
        if (!rc) {step = 4; rc = br_write8(gChn.va, apid, kSetType, type | bits);}
        if (!rc) {step = 5; rc = br_write8(gChn.va, apid, kPolHigh, high | bits);}
        if (!rc) {step = 6; rc = br_write8(gChn.va, apid, kPolLow, low | bits);}
        if (!rc) {step = 7; rc = br_write8(gChn.va, apid, kLatchedClr, bits);}
        if (!rc) {step = 8; rc = br_write8(gChn.va, apid, kEnSet, bits);}
        if (!rc) {*apidReg(apid, kAccEnable) = 1; return 0;}
        if (attempt == 3) return (int)((step << 2) | (unsigned)rc);
        IOSleep(25);
    }
}

// Primary interrupt context: acknowledge in the arbiter and the peripheral, then wake the thread. An APID that is not ours but raised
// the line only gets its arbiter status cleared (mainline cleanup_irq): reading another APID's registers can end in a synchronous
// external abort (int-227 panicked reading ACC_ENABLE of APIDs it did not own).
void buttonsIrq(void *) {
    bool ours = false;
    for (uint32_t word = 0; word * 32 < gApids; ++word) {
        uint32_t pending = gIntr.va[word];
        while (pending) {
            const int apid = (int)(word * 32 + __builtin_ctz(pending));
            pending &= pending - 1;
            if (apid != gPon && apid != gGpio) {
                *apidReg(apid, kIrqClear) = 0xff;
                native_buttons_stats[6] = native_buttons_stats[6] + 1;
                continue;
            }
            const uint32_t status = *apidReg(apid, kIrqStatus);
            *apidReg(apid, kIrqClear) = status;
            if (status && br_write8(gChn.va, apid, kLatchedClr, (uint8_t)status)) native_buttons_diag[1] = native_buttons_diag[1] + 1;
            ours = true;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    // A line that keeps firing without one of our peripherals behind it would hold this core in the handler: after 1000 such interrupts
    // in a row the PDC pin is masked, which drops the line, and stage -9 records it.
    static uint32_t idle;
    if (!ours) {
        native_buttons_stats[9] = native_buttons_stats[9] + 1;
        if (++idle >= 1000) {
            gPdc.va[(kPdcCfg + 4 * kPdcPin) / 4] = 4u;
            __asm__ volatile("dsb sy" ::: "memory");
            native_buttons_stats[0] = -9;
        }
        return;
    }
    idle = 0;
    native_buttons_stats[1] = native_buttons_stats[1] + 1;
    __atomic_fetch_add(&gEvents, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gEvents);
}

uint32_t pressed() {
    uint8_t pon = 0, gpio = 0xff;
    uint32_t mask = 0;
    if (!br_read8(gObs.va, &gArb, gPon, kRtSts, &pon)) {
        if (pon & kPowerBit) mask |= kReportPower;
        if (pon & kResinBit) mask |= kReportVolumeDown;
    }
    if (gGpio >= 0 && !br_read8(gObs.va, &gArb, gGpio, kRtSts, &gpio) && !(gpio & kGpioBit)) mask |= kReportVolumeUp;
    return mask;
}

bool setup() {
#ifndef SHENG_BOARD_NO_PMIC
#define SHENG_BOARD_NO_PMIC 1   /* AYN Thor: no PMIC/SPMI access */
#endif
#if SHENG_BOARD_NO_PMIC != 0 && SHENG_BOARD_NO_PMIC != 1
#error "SHENG_BOARD_NO_PMIC must be 0 or 1"
#endif
#if SHENG_BOARD_NO_PMIC
    fail(1, -12); return false;   // Thor: no SPMI arbiter or PDC map (SHENG_BOARD_NO_PMIC)
#endif
#line 172
    gArb.ee = 0;
    if (!mapWindow(gCore, kCore, 0x3000) || !mapWindow(gCnfg, kCnfg, 0x4000) || !mapWindow(gIntr, kIntr, 0x1000) || !mapWindow(gPdc, kPdc, 0x2000)) {
        fail(1, -12); return false;
    }
    gArb.core = gCore.va; gArb.cnfg = gCnfg.va;
    const uint32_t version = gCore.va[0];
    gApids = gCore.va[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    if (version < BR_VERSION_V7_MIN || version >= BR_VERSION_V8_MIN || !gApids || gApids > 1024) {fail(2, (int)version); return false;}
    if (!mapWindow(gObs, kObsrvr, ((uint64_t)BR_OBS_APID_STRIDE * gApids + 0xfff) & ~0xfffull) ||
        !mapWindow(gChn, kChnls, (uint64_t)BR_CHNL_APID_STRIDE * gApids)) {fail(3, -12); return false;}
    native_buttons_stats[0] = 1;
    gPon = findApid(kPonPpid); gGpio = findApid(kGpioPpid);
    native_buttons_stats[4] = gPon; native_buttons_stats[5] = gGpio;
    if (gPon < 0) {fail(4, -2); return false;}
    int rc = armPeripheral(gPon, kPowerBit | kResinBit);
    if (!rc && gGpio >= 0) rc = armPeripheral(gGpio, kGpioBit);
    if (rc) {fail(5, rc); return false;}   // stats[8]: (step << 2) | rc, the peripheral's first failing command
    // PDC pin 1: level high, enabled.
    const uint32_t pdcVersion = gPdc.va[kPdcVersion / 4];
    native_buttons_stats[7] = (int32_t)pdcVersion;
    if (pdcVersion >= 0x30200) {
        gPdc.va[(kPdcCfg + 4 * kPdcPin) / 4] = (1u << 3) | 4u;
    } else {
        gPdc.va[(kPdcCfg + 4 * kPdcPin) / 4] = 4u;
        gPdc.va[(kPdcEnableBank + 4 * (kPdcPin / 32)) / 4] |= 1u << (kPdcPin % 32);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    native_buttons_stats[0] = 2;
    if (!armcpu_spi_attach) {fail(6, -78); return false;}
    // The probe runs before the interrupt controller driver has started (int-228: kIOReturnNotReady at 4 s), so wait for it, up to a minute.
    for (unsigned tries = 0;; ++tries) {
        rc = armcpu_spi_attach(32 + kSpi, false, buttonsIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 240) break;
        IOSleep(250);
    }
    if (rc) {fail(6, rc); return false;}
    native_buttons_stats[0] = 3;
    return true;
}

void buttonsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "buttons");
    if (!setup()) return;
    uint32_t seen = gEvents, last = 0;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    // macOS loginwindow ignores a power button press shorter than its 350 ms debounce; hold a brief tap to 420 ms so a short press sleeps.
    uint64_t powerHoldUntil = 0, powerHoldDelta = 0;
    nanoseconds_to_absolutetime(420ull * NSEC_PER_MSEC, &powerHoldDelta);
#endif
    for (;;) {
        uint32_t mask = pressed();
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        const bool physicalPower = (mask & kReportPower) != 0;
        if (__atomic_exchange_n(&gWakeUserActive, 0, __ATOMIC_ACQ_REL)) {
            if (IOPMrootDomain *root = IOService::getPMRootDomain()) root->requestUserActive(root, "sheng power key");
        }
#endif
        int swallow = __atomic_load_n(&gSwallowPower, __ATOMIC_ACQUIRE);
        if (swallow) {
            if (!sheng_sleep_swallow(&swallow, (mask & kReportPower) != 0)) mask &= ~kReportPower;
            __atomic_store_n(&gSwallowPower, swallow, __ATOMIC_RELEASE);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            powerHoldUntil = 0;
#endif
        }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        const uint64_t nowAbs = mach_absolute_time();
        if (!swallow && !gPwr.mode) {   // loginwindow debounce is for HID, not S9U display toggles
            if ((mask & kReportPower) && !(last & kReportPower)) {
                powerHoldUntil = nowAbs + powerHoldDelta;
            } else if (!(mask & kReportPower) && (last & kReportPower) && powerHoldUntil && nowAbs < powerHoldUntil) {
                mask |= kReportPower;
            } else if (!(mask & kReportPower) || nowAbs >= powerHoldUntil) {
                if (!(mask & kReportPower)) powerHoldUntil = 0;
            }
        }
#endif
        if (mask != last) {
            last = mask;
            native_buttons_stats[3] = (int32_t)mask;
            void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
            if (sink) {deliver(sink, mask); native_buttons_stats[2] = native_buttons_stats[2] + 1;}
        }
        // Read-only poll (the test thread wakes this loop once a second): what the PMIC and the arbiter hold for our two peripherals.
        {
            static int32_t irqAtPoll;
            uint8_t l = 0, e = 0, gl = 0, ge = 0;
            int rc = br_read8(gObs.va, &gArb, gPon, 0x18, &l);
            if (!rc) rc = br_read8(gObs.va, &gArb, gPon, kEnSet, &e);
            if (!rc && gGpio >= 0) {rc = br_read8(gObs.va, &gArb, gGpio, 0x18, &gl); if (!rc) rc = br_read8(gObs.va, &gArb, gGpio, kEnSet, &ge);}
            native_buttons_diag[7] = rc;
            native_buttons_diag[2] = (int32_t)(l << 8 | e); native_buttons_diag[3] = (int32_t)(gl << 8 | ge);
            native_buttons_diag[6] = (int32_t)((*apidReg(gPon, kIrqStatus) & 0xff) << 8 | (gGpio >= 0 ? (*apidReg(gGpio, kIrqStatus) & 0xff) : 0));
            native_buttons_diag[4] = native_buttons_diag[4] + 1;
            if (((l & (kPowerBit | kResinBit)) || (gl & kGpioBit)) && native_buttons_stats[1] == irqAtPoll) native_buttons_diag[5] = native_buttons_diag[5] + 1;
            irqAtPoll = native_buttons_stats[1];
        }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (powerHoldUntil && (last & kReportPower) && !physicalPower) {
            assert_wait_deadline((event_t)&gEvents, THREAD_UNINT, powerHoldUntil);
        } else {
            assert_wait((event_t)&gEvents, THREAD_UNINT);
        }
#else
        assert_wait((event_t)&gEvents, THREAD_UNINT);
#endif
        if (gEvents != seen) clear_wait(current_thread(), THREAD_AWAKENED);
        else thread_block(THREAD_CONTINUE_NULL);
        seen = gEvents;
    }
}
}  // namespace

namespace {
// The PMK8550 RTC (SPMI SID 0, peripheral 0x61, base 0x6100): RTC_CTRL 0x46 bit 7 enable, RTC_RDATA0..3 0x48..0x4b, little-endian seconds.
// Read-only: the counter is never written, the calendar is counter + the offset from the boot argument (the offset Linux keeps, measured
// against NTP). Reads go through EE 0's observer channel of the APID that maps PPID 0x061, as rtc-pm8xxx over spmi-pmic-arb reads them.
constexpr uint32_t kRtcPpid = 0x061;
constexpr uint8_t kRtcCtrl = 0x46, kRtcRdata0 = 0x48;
void rtcFail(int step, int error) {native_rtc_stats[5] = error; native_rtc_stats[0] = -step;}
int rtcRead(volatile uint32_t *obs, const br_arbiter *a, int apid, uint32_t *secs) {
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint8_t b[4], again = 0;
        for (int i = 0; i < 4; ++i) {int rc = br_read8(obs, a, apid, (uint8_t)(kRtcRdata0 + i), &b[i]); if (rc) return 10 + rc;}
        int rc = br_read8(obs, a, apid, kRtcRdata0, &again);
        if (rc) return 20 + rc;
        native_rtc_stats[6] = native_rtc_stats[6] + 1;
        if (again < b[0]) continue;   // the low byte rolled over between the reads: read all four again
        *secs = (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
        return 0;
    }
    return 30;
}
void rtcThread(void *, wait_result_t) {
#ifndef SHENG_BOARD_NO_PMIC
#define SHENG_BOARD_NO_PMIC 1   /* AYN Thor: no PMIC/SPMI access */
#endif
#if SHENG_BOARD_NO_PMIC != 0 && SHENG_BOARD_NO_PMIC != 1
#error "SHENG_BOARD_NO_PMIC must be 0 or 1"
#endif
#if SHENG_BOARD_NO_PMIC
    rtcFail(1, -1); return;   // Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC)
#endif
#line 306
    unsigned offset = 0;
    PE_parse_boot_argn("rtc-off", &offset, sizeof offset);
    Window core = {}, cnfg = {}, obs = {};
    br_arbiter a = {};
    a.ee = 0;
    if (!mapWindow(core, kCore, 0x3000) || !mapWindow(cnfg, kCnfg, 0x4000)) {rtcFail(1, -1); return;}
    a.core = core.va; a.cnfg = cnfg.va;
    const uint32_t version = core.va[0], apids = core.va[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    if (version < BR_VERSION_V7_MIN || version >= BR_VERSION_V8_MIN || !apids || apids > 1024) {rtcFail(2, (int)(version >> 16)); return;}
    if (!mapWindow(obs, kObsrvr, ((uint64_t)BR_OBS_APID_STRIDE * apids + 0xfff) & ~0xfffull)) {rtcFail(3, -1); return;}
    native_rtc_stats[0] = 2;
    int apid = -1;
    for (uint32_t i = 0; i < apids; ++i) {
        uint32_t map = core.va[(BR_APID_MAP + 4 * i) / 4];
        if (!map || ((map >> 8) & 0xfff) != kRtcPpid) continue;
        if (apid < 0 || (cnfg.va[(BR_CNFG_OWNER + 4 * i) / 4] & 7u) == a.ee) apid = (int)i;
    }
    if (apid < 0) {rtcFail(4, 0); return;}
    native_rtc_stats[1] = apid;
    native_rtc_stats[0] = 3;
    uint8_t ctrl = 0;
    int rc = br_read8(obs.va, &a, apid, kRtcCtrl, &ctrl);
    if (rc) {rtcFail(5, rc); return;}
    native_rtc_stats[3] = ctrl;
    if (!(ctrl & 0x80)) {rtcFail(6, ctrl); return;}
    // The calendar is initialised (to 0, no IORTC) in bsd_init before IOKitBSDInit publishes IOBSD; a set before that would be overwritten.
    IOService *bsd = IOService::waitForMatchingService(IOService::resourceMatching("IOBSD"), 120ull * NSEC_PER_SEC);
    if (!bsd) {rtcFail(7, 0); return;}
    bsd->release();
    uint32_t counter = 0;
    rc = rtcRead(obs.va, &a, apid, &counter);
    if (rc) {rtcFail(8, rc); return;}
    native_rtc_stats[2] = (int32_t)counter;
    native_rtc_stats[0] = 4;
    if (!offset) return;   // read-only diagnostics without an offset
    clock_set_calendar_microtime((clock_sec_t)counter + offset, 0);
    clock_sec_t now = 0; clock_usec_t us = 0;
    clock_get_calendar_microtime(&now, &us);
    native_rtc_stats[4] = (int32_t)(now & 0x7fffffff);
    native_rtc_stats[0] = 5;
}
void rtcStart() {
    unsigned enabled = 0;
    if (native_rtc_stats[0] || !PE_parse_boot_argn("rtc-off", &enabled, sizeof enabled)) return;
    native_rtc_stats[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(rtcThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else rtcFail(9, -12);
}
}  // namespace

namespace {
// SM5714 charger + fuel gauge (boot argument fg=1), read-only diagnostics, polled. The chip sits on i2c@9a0000, the I2C hub's
// SE8 ("qcom,geni-i2c-master-hub": FIFO only, no DMA), charger at 0x49 (8-bit registers), gauge at 0x71 (16-bit registers, SRAM
// window: write the word address to 0x8c, read the word at 0x8d), as the Ubuntu port's sm5714_battery.c reads them. UEFI's I2CDxe
// leaves the SE initialised (fb93: FW_REVISION 0x303 = I2C, IF_DISABLE 0, GENI_STATUS idle, M_CLK_CFG 0x21; GCC branches
// gcc_qupv3_i2c_s8/core on, s_ahb voted). Before any SE access the three CBCRs and their vote bits are read (single registers, no
// GCC writes); a branch that is off stops here. SE writes: packing/FIFO mode as Linux sets them, then plain FIFO transfers. Chip
// writes: only the gauge's SRAM address pointer (0x8c), as Linux does on every reading. Nothing on the charger is written.
// [0] stage (1 started, 2 mapped, 3 clocks on, 4 SE ready, 5 first reading, negative the failed step), [1] s8 CBCR, [2] core CBCR,
// [3] s_ahb CBCR, [4] vote 0x52008, [5] vote 0x52010, [6] SE dma_mode | status << 8 | packing0 low byte << 16, [7] charger id,
// [8] status1 | status2 << 8, [9] gauge id, [10] SOC raw (Q8.8 %), [11] VBAT raw, [12] current raw, [13] good cycles,
// [14] errors | last code << 16, [15] cycles
}  // namespace
extern "C" {volatile int32_t native_fg_stats[16]; volatile int32_t native_fg_bat[4];}   // fg4: battery stage mirror
extern "C" {volatile int32_t native_s9u_bat[16];}   // power1a: the record S9uBat.h describes (ShengBattery.cpp and BootLog.c read it)
namespace {
constexpr uint64_t kFgSe = 0x9a0000, kFgGcc = 0x100000;
Window gFgSe, gFgG17, gFgG23, gFgG52;
inline uint32_t fgSe(uint32_t r) {return gFgSe.va[r / 4];}
inline void fgSeW(uint32_t r, uint32_t v) {gFgSe.va[r / 4] = v; __asm__ volatile("dsb sy" ::: "memory");}
constexpr uint32_t kFgErr = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 10) | (1u << 12) | (1u << 13);
// One GENI I2C command in FIFO mode: 0 ok, 1 timeout, 2 NACK/bus error, 3 short read.
int fgXfer(bool rd, uint8_t addr, uint8_t *buf, uint32_t len, bool stretch) {
    if (len == 0 || len > 16) return 9;
    fgSeW(0x618, 0xFFFFFFFF);
    fgSeW(rd ? 0x270 : 0x26C, len);
    fgSeW(0x600, ((rd ? 2u : 1u) << 27) | ((uint32_t)addr << 9) | (stretch ? 4u : 0u));
    if (!rd) for (uint32_t i = 0; i < len; i += 4) {
        uint32_t w = 0;
        for (uint32_t j = 0; j < 4 && i + j < len; ++j) w |= (uint32_t)buf[i + j] << (8 * j);
        fgSeW(0x700, w);
    }
    uint32_t got = 0; int rc = 1;
    auto drain = [&]() {
        uint32_t wc = fgSe(0x804) & 0x1FFFFFF;
        while (wc--) {uint32_t w = fgSe(0x780); for (uint32_t j = 0; j < 4 && got < len; ++j) buf[got++] = (uint8_t)(w >> (8 * j));}
    };
    for (unsigned i = 0; i < 2000; ++i) {   // 20 ms
        IODelay(10);
        const uint32_t m = fgSe(0x610);
        if (rd) drain();
        if (m & kFgErr) {rc = 2; break;}
        if (m & 1) {if (rd) drain(); rc = (rd && got < len) ? 3 : 0; break;}
    }
    if (rc == 1 || rc == 2) {   // cancel, then abort (Linux geni_i2c_abort_xfer)
        unsigned i;
        fgSeW(0x604, 4);
        for (i = 0; i < 1000 && !(fgSe(0x610) & (1u << 4)); ++i) IODelay(10);
        if (i >= 1000) {fgSeW(0x604, 2); for (i = 0; i < 1000 && !(fgSe(0x610) & (1u << 5)); ++i) IODelay(10);}
        while (fgSe(0x804) & 0x1FFFFFF) (void)fgSe(0x780);
    }
    fgSeW(0x618, 0xFFFFFFFF);
    return rc;
}
int fgRead(uint8_t addr, uint8_t reg, uint8_t *out, uint32_t len) {
    int rc = fgXfer(false, addr, &reg, 1, true);
    if (rc) return 0x10 | rc;
    rc = fgXfer(true, addr, out, len, false);
    return rc ? (0x20 | rc) : 0;
}
int fgSram(uint8_t word, int32_t *out) {
    uint8_t w[3] = {0x8c, word, 0}, b[2] = {0, 0};
    int rc = fgXfer(false, 0x71, w, 3, false);
    if (rc) return 0x30 | rc;
    rc = fgRead(0x71, 0x8d, b, 2);
    if (rc) return rc | 0x40;
    *out = (int32_t)((uint32_t)b[0] | (uint32_t)b[1] << 8);
    return 0;
}
uint32_t fgUptime() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return (uint32_t)(ns / 1000000000ull);}
void fgFail(int step, int error) {native_fg_stats[14] = (int32_t)(((uint32_t)native_fg_stats[14] & 0xffff) + 1) | (error << 16); native_fg_stats[0] = -step;}
bool fgBranchOn(uint32_t cbcr, uint32_t vote, uint32_t bit) {return !(cbcr & (1u << 31)) || ((cbcr & 2u) && (vote & bit));}
void fgThread(void *, wait_result_t) {
    volatile int32_t *s = native_fg_stats;
    if (!mapWindow(gFgG17, kFgGcc + 0x17000, 0x1000) || !mapWindow(gFgG23, kFgGcc + 0x23000, 0x1000) ||
        !mapWindow(gFgG52, kFgGcc + 0x52000, 0x1000) || !mapWindow(gFgSe, kFgSe, 0x4000)) {fgFail(1, 0); return;}
    s[0] = 2;
    const uint32_t s8 = gFgG17.va[0xe4 / 4], core = gFgG23.va[0x144 / 4], sahb = gFgG23.va[0x140 / 4];
    const uint32_t v1 = gFgG52.va[0x008 / 4], v2 = gFgG52.va[0x010 / 4];
    s[1] = (int32_t)s8; s[2] = (int32_t)core; s[3] = (int32_t)sahb; s[4] = (int32_t)v1; s[5] = (int32_t)v2;
    if (!fgBranchOn(s8, v2, 1u << 14) || !fgBranchOn(core, v1, 1u << 8) || !fgBranchOn(sahb, v1, 1u << 7)) {fgFail(3, 0); return;}
    s[0] = 3;
    const uint32_t fw = fgSe(0x68), ifd = fgSe(0x64), gst = fgSe(0x40), dma = fgSe(0x258), pk0 = fgSe(0x260);
    s[6] = (int32_t)((dma & 0xff) | (gst & 0xff) << 8 | (pk0 & 0xff) << 16);
    if (((fw >> 8) & 0xff) != 3 || (ifd & 1)) {fgFail(4, (int)(fw & 0xffff)); return;}
    if (gst & 1) {fgFail(5, (int)gst); return;}
    fgSeW(0x260, 0x7F8FE); fgSeW(0x264, 0xFFEFE); fgSeW(0x284, 0x7F8FE); fgSeW(0x288, 0xFFEFE);
    fgSeW(0x254, 0);
    fgSeW(0x258, dma & ~1u);   // FIFO mode: the hub SE has no DMA
    fgSeW(0x614, fgSe(0x614) | 1u | kFgErr | (1u << 26) | (1u << 27));   // geni_se_select_fifo: done, errors, RX watermark/last visible in M_IRQ_STATUS
    s[0] = 4;
    volatile int32_t *bt = native_s9u_bat;
    S9uBatErr err = {0, 0};
    for (uint32_t cycle = 0;; ++cycle) {
        s[15] = (int32_t)(cycle + 1);
        uint8_t b[2] = {0, 0};
        int rc = 0;
        if (cycle == 0) {
            if ((rc = fgRead(0x49, 0x50, b, 1)) == 0) s[7] = b[0];
            if (!rc && (rc = fgRead(0x71, 0x00, b, 2)) == 0) s[9] = (int32_t)(b[0] | b[1] << 8);
        }
        uint8_t st1 = 0, st2 = 0;
        if (!rc) rc = fgRead(0x49, 0x0d, &st1, 1);
        if (!rc) rc = fgRead(0x49, 0x0e, &st2, 1);
        if (!rc) s[8] = st1 | st2 << 8;
        int32_t soc = 0, vb = 0, cur = 0, ocv = 0, vavg = 0;
        if (!rc) rc = fgSram(0x00, &soc);
        if (!rc) rc = fgSram(0x03, &vb);
        if (!rc) rc = fgSram(0x05, &cur);
        if (!rc) rc = fgSram(0x01, &ocv);    // power1a: OCV and VBAT_AVG, two more read-only SRAM words (the same 0x8c pointer write)
        if (!rc) rc = fgSram(0x08, &vavg);
        if (!rc) {
            bt[1] = ocv; bt[2] = vavg; bt[3] = (int32_t)fgUptime();
            if (!bt[15]) bt[15] = 0x10000 | (soc & 0xffff);   // the first good SOC (the judge compares it with Ubuntu's reading)
            s[10] = soc; s[11] = vb; s[12] = cur;
            __atomic_thread_fence(__ATOMIC_RELEASE);   // the readings land before the count ShengBattery.cpp watches
            s[13] = s[13] + 1; if (s[0] == 4) s[0] = 5;
        } else s[14] = (int32_t)(((uint32_t)s[14] & 0xffff) + 1) | (rc << 16);
        // power1a: the poll never returns. From S9U_BAT_CERR_MAX consecutive errors on (a good poll resets them) every wait is
        // S9U_BAT_BACKOFF_S; B4b109 and earlier returned after 8 errors counted over the boot, and macOS kept the last reading.
        const uint32_t wait = s9u_bat_next(&err, rc, s9u_bat_pct((uint32_t)s[10]), s9u_bat_mv((uint32_t)s[11]), s9u_bat_ext((uint32_t)s[8]), s[13] > 0);
        bt[4] = (int32_t)err.cerr; bt[5] = (int32_t)err.backoffs; bt[6] = (int32_t)wait; bt[7] = rc;
        IOSleep(wait * 1000u);
    }
}
void fgStart() {
    unsigned enabled = 0;
    if (native_fg_stats[0] || !PE_parse_boot_argn("fg", &enabled, sizeof enabled) || enabled != 1) return;
    native_fg_stats[0] = 1;
    native_s9u_bat[8] = -1; native_s9u_bat[12] = -1; native_s9u_bat[0] = 1;   // power1a: record v1
    thread_t thread = nullptr;
    if (kernel_thread_start(fgThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fgFail(9, -12);
}
}  // namespace

// Platform sleep (ShengSleep.cpp), on the boot core alone with interrupts masked: whether the power key was pressed, by its arbiter
// status (latched, so a short press already over counts) or its real-time status. That press stays latched for buttonsIrq after the
// wake, and the thread does not report it or its release. Every other status behind the line, the volume keys' included, is cleared
// as buttonsIrq does, so that the line drops while the system sleeps on.
extern "C" int sheng_buttons_sleep_check(void) {
    if (native_buttons_stats[0] != 3 || gPon < 0) return 0;
    int wake = 0;
    for (uint32_t word = 0; word * 32 < gApids; ++word) {
        uint32_t pending = gIntr.va[word];
        while (pending) {
            const int apid = (int)(word * 32 + __builtin_ctz(pending));
            pending &= pending - 1;
            if (apid != gPon && apid != gGpio) {
                *apidReg(apid, kIrqClear) = 0xff;
                native_buttons_stats[6] = native_buttons_stats[6] + 1;
                continue;
            }
            const uint32_t status = *apidReg(apid, kIrqStatus);
            uint8_t rt = 0;
            if (apid == gPon && (br_read8(gObs.va, &gArb, gPon, kRtSts, &rt), sheng_sleep_power_wakes(rt, status))) {wake = 1; continue;}
            *apidReg(apid, kIrqClear) = status;
            if (status) br_write8(gChn.va, apid, kLatchedClr, (uint8_t)status);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (wake) {
        __atomic_store_n(&gSwallowPower, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeUserActive, 1, __ATOMIC_RELEASE);
    }
    return wake;
}

extern "C" void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *context) {
    gSinkContext = context;
    __atomic_store_n(&gSink, sink, __ATOMIC_RELEASE);
}

// A synthetic press for unattended tests: the mask (report 2 bits) is held for `ms` milliseconds, then released. Returns false without a sink.
extern "C" bool sheng_buttons_press(uint32_t mask, uint32_t ms) {
    void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
    if (!sink) return false;
    deliver(sink, mask);
    IOSleep(ms);
    deliver(sink, 0);
    native_buttons_stats[2] = native_buttons_stats[2] + 2;
    return true;
}

// One event for the HID sink (AYN Thor, thor-ayn=1: ThorInputBoard.h THOR_AYN_DOWN/_UP), without a release of its own and past s9pwr's key
// filter, which knows report 2 bits only. Returns false without a sink.
extern "C" bool sheng_buttons_event(uint32_t event) {
    void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
    if (!sink) return false;
    sink(gSinkContext, event);
    return true;
}

// fg18 unattended test (boot argument bt=1): wakes the button loop once a second for its read-only poll, and sends a synthetic
// Power press (no PMIC access) 200, 260, 320 and 380 s after the probe: lock, wake, lock, wake.
namespace {
void buttonsTestThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "sheng-btn-test");
    for (unsigned second = 0;;) {
        IOSleep(1000);
        if (native_buttons_stats[0] != 3) continue;   // seconds are counted from the moment the buttons are armed
        ++second;
        __atomic_fetch_add(&gEvents, 1, __ATOMIC_RELEASE); thread_wakeup((event_t)&gEvents);
        if (second == 200 || second == 260 || second == 320 || second == 380)
            if (sheng_buttons_press(kReportPower, 120)) native_buttons_diag[0] = native_buttons_diag[0] + 1;
    }
}
}  // namespace

// ss2 (s9pwr=1): the book-cover lid, GPIO 107 (Linux devicetree gpio-keys "Book Cover", SW_LID, active low: high = open), every 250 ms
// through a read-only mapping of the pin's TLMM page: GPIO_IN_OUT (+4) bit 0 the level; GPIO_CFG (+0) read for the row. Nothing written.
namespace {
void lidThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9u-lid");
    for (;;) {
        const uint32_t ctl = gLid.va[0], io = gLid.va[1];
        native_s9u_pwr[S9U_PW_CTL] = (int32_t)ctl;
        IOLockLock(gPwrLock);
        s9u_lid_sample(&gPwr, io & 1u);
        IOLockUnlock(gPwrLock);
        IOSleep(S9U_LID_POLL_MS);
    }
}
}  // namespace

// ss2: a lid edge for unattended tests (AppleARMBacklight.cpp kern.s9u_dispw=3 close / 4 open, bt=2 and s9pwr=1 only). False when
// s9pwr is off or the lid already is in that state.
extern "C" bool sheng_lid_inject(int closed) {
    if (!gPwr.mode) return false;
    IOLockLock(gPwrLock);
    const int changed = s9u_lid_inject(&gPwr, closed);
    IOLockUnlock(gPwrLock);
    return changed != 0;
}

extern "C" void sheng_buttons_probe(void) {
    rtcStart();
    fgStart();
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("buttons", &enabled, sizeof enabled) || enabled != 1 || native_buttons_stats[0]) return;
    unsigned pwr = 0;   // buttons alone must not arm PMIC interrupts on S9U
    if (!PE_parse_boot_argn("s9pwr", &pwr, sizeof pwr) || !s9u_pwr_mode_of(pwr)) return;
    native_buttons_stats[0] = 1;
    thread_t thread = nullptr;
    if (!(gPwrLock = IOLockAlloc())) {fail(7, -12); return;}
    {
        s9u_pwr_init(&gPwr, native_s9u_pwr, pwr);
        native_s9u_pwr[S9U_PW_ST] = 1;
        IODeviceMemory *memory = IODeviceMemory::withRange(kTlmm + (uint64_t)S9U_LID_GPIO * 0x1000u, 0x1000);
        gLid.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
        if (memory) memory->release();
        gLid.va = gLid.map ? reinterpret_cast<volatile uint32_t *>(gLid.map->getVirtualAddress()) : nullptr;
        if (!gLid.va) native_s9u_pwr[S9U_PW_ST] = -1;
        else if (kernel_thread_start(lidThread, nullptr, &thread) == KERN_SUCCESS) {thread_deallocate(thread); native_s9u_pwr[S9U_PW_ST] = 2;}
        else native_s9u_pwr[S9U_PW_ST] = -2;
        thread = nullptr;
    }
    if (kernel_thread_start(buttonsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fail(7, -12);
    unsigned test = 0;
    if (PE_parse_boot_argn("bt", &test, sizeof test) && test == 1 && kernel_thread_start(buttonsTestThread, nullptr, &thread) == KERN_SUCCESS)
        thread_deallocate(thread);
}
