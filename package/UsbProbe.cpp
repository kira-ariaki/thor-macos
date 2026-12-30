// SPDX-License-Identifier: BSD-2-Clause-Patent
// sheng board entry of the QcomDwc3 driver: the controller's classes register here, after the hardware answered, the way a module
// load would register them (see HidInputProbe.cpp for the same deferred metaclass registration).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <IOKit/IODeviceMemory.h>
#include "S9uUsbRo.h"
#include "S9uUsbHost.h"
#include "ThorBatt.h"
extern kmod_info_t g_kernel_kmod_info;
extern "C" bool qcom_dwc3_bring_up(void);
extern "C" void qcom_dwc3_publish(void);
extern "C" void qcom_dwc3_diag(bool);
extern "C" void qcom_dwc3_static_init(void) __asm__("__GLOBAL__sub_I_QcomDwc3.cpp");
extern "C" volatile uint32_t native_usb_stats[54];
extern "C" void qcom_dwc3_host_load(int);
static void worker(void *, wait_result_t) {
    IOSleep(3000);
    if (qcom_dwc3_bring_up()) {
        // AppleUSBXDCI has no personality of its own, so nothing has loaded it: its constructors and metaclasses, and those of
        // IOUSBDeviceFamily below it, run on this load.
        const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.driver.AppleUSBXDCI");
        native_usb_stats[21] = (uint32_t)loaded;
        if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) {native_usb_stats[0] = (uint32_t)-9; thread_terminate(current_thread());}
        // The same for host mode: Apple's xHCI driver and the USB host family below it.
        qcom_dwc3_host_load((int)OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI"));
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) native_usb_stats[0] = (uint32_t)-10;
        else {
            qcom_dwc3_static_init();
            if (OSMetaClass::postModLoad(handle)) native_usb_stats[0] = (uint32_t)-11;
            else {
                qcom_dwc3_publish();
                unsigned mode = 0;
                PE_parse_boot_argn("usb", &mode, sizeof mode);
                if (mode == 2 || mode == 3) qcom_dwc3_diag(mode == 3);
            }
        }
    }
    thread_terminate(current_thread());
}
// usb1 (B4b81, mac-gpu/usb1/NOTES.md): the read-only USB state probe for S9U. s9usb=1 (builtin) without usb= starts it. Every access
// is a read, except the SPMI observer command word, the way every PMIC read on this arbiter is issued (BootResetCore.h br_read8). DWC3
// and eUSB2 PHY registers are read only when GCC reports both GDSCs on, the USB30 and QUSB2PHY blocks out of reset and the five branch
// clocks running (S9uUsbRo.h s9u_usb_core_readable); otherwise the row says so and nothing in those blocks is touched.
// native_s9u_usb: [0] stage (2 GCC read, core gated; 3 core read; -1 GCC map, -2 TLMM map, -3 core/PHY map), [1] samples, [2] GDSC
// USB30, [3] GDSC USB3 PHY, [4] USB30 BCR, [5] QUSB2PHY BCR, [6] running branches (bit i = s9u_usb_cbcr[i]), [7] GSNPSID, [8] GCTL,
// [9] DSTS, [10] GDBGLTSSM, [11] GUSB2PHYCFG, [12] PHY UTMI_CTRL5, [13] PHY CFG_CTRL_1, [14] APID of PPID 0x38b, [15] of 0x38c (-1 none,
// -2 arbiter layout unknown, -3 map failed), [16] [17] gpio4 block bytes 04 05 08 40 / 41 42 44 46, [18] [19] gpio5 block, [20] SPMI
// read failures, [21] GCC vote 0x52008, [22] vote 0x52010, [23] wrap1 SE6 CBCR, [24] wrap2 SE4 CBCR, [25..31] TLMM pins 48 49 2 3 89
// 133 175 (config low 16 | in/out << 16), [32] [33] gpio4 / gpio5 decoded (s9u_usb_pmic_state), [34] uptime s of the sample.
extern "C" {volatile uint32_t native_s9u_usb[35];}
namespace {
struct RoMap {IOMemoryMap *map; volatile uint32_t *va;};
bool roMap(RoMap &r, uint64_t pa, uint64_t bytes) {
    IODeviceMemory *d = IODeviceMemory::withRange(pa, bytes);
    r.map = d ? d->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(d);
    r.va = r.map ? reinterpret_cast<volatile uint32_t *>(r.map->getVirtualAddress()) : nullptr;
    return r.va != nullptr;
}
void roUnmap(RoMap &r) {if (r.map) r.map->release(); r.map = nullptr; r.va = nullptr;}
void roPmic() {
#ifndef SHENG_BOARD_NO_PMIC
#define SHENG_BOARD_NO_PMIC 1   /* AYN Thor: no PMIC/SPMI access */
#endif
#if SHENG_BOARD_NO_PMIC != 0 && SHENG_BOARD_NO_PMIC != 1
#error "SHENG_BOARD_NO_PMIC must be 0 or 1"
#endif
#if SHENG_BOARD_NO_PMIC
    return;   // Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC)
#endif
#line 67
    volatile uint32_t *s = native_s9u_usb;
    RoMap core = {}, obs = {};
    int apid[2] = {-3, -3};
    if (roMap(core, S9U_USB_SPMI_CORE, S9U_USB_SPMI_CORE_SIZE)) {
        apid[0] = s9u_usb_find_apid(core.va, S9U_USB_PPID_GPIO4);
        apid[1] = s9u_usb_find_apid(core.va, S9U_USB_PPID_GPIO5);
    }
    roUnmap(core);
    s[14] = (uint32_t)apid[0]; s[15] = (uint32_t)apid[1];
    const int top = apid[0] > apid[1] ? apid[0] : apid[1];
    if (top < 0) return;
    if (!roMap(obs, S9U_USB_SPMI_OBS, ((uint64_t)0x20 * (uint64_t)(top + 1) + 0xfff) & ~0xfffull)) {s[20] = s[20] + 1; return;}
    for (unsigned g = 0; g < 2; ++g) {
        if (apid[g] < 0) continue;
        uint8_t r[8] = {};
        for (unsigned i = 0; i < 8; ++i) if (s9u_usb_obs_read(obs.va, apid[g], s9u_usb_pmic_regs[i], &r[i], 100000)) s[20] = s[20] + 1;
        uint32_t lo = 0, hi = 0;
        s9u_usb_pack8(r, &lo, &hi);
        s[16 + 2 * g] = lo; s[17 + 2 * g] = hi; s[32 + g] = s9u_usb_pmic_state(lo, hi);
    }
    roUnmap(obs);
}
void roSample() {
    volatile uint32_t *s = native_s9u_usb;
    RoMap gcc = {}, tlmm = {}, win = {}, phy = {};
    if (!roMap(gcc, S9U_USB_GCC, S9U_USB_GCC_SIZE)) {s[0] = (uint32_t)-1; return;}
    const volatile uint32_t *g = gcc.va;
    s[2] = g[S9U_USB_GDSC_USB30 / 4]; s[3] = g[S9U_USB_GDSC_PHY / 4]; s[4] = g[S9U_USB_BCR / 4]; s[5] = g[0x12000 / 4];
    uint32_t cbcr[8];
    for (unsigned i = 0; i < 8; ++i) cbcr[i] = g[s9u_usb_cbcr[i] / 4];
    s[6] = s9u_usb_cbcr_mask(cbcr);
    s[21] = g[S9U_USB_VOTE8 / 4]; s[22] = g[S9U_USB_VOTE10 / 4]; s[23] = g[S9U_USB_W1S6_CBCR / 4]; s[24] = g[S9U_USB_W2S4_CBCR / 4];
    const bool readable = s9u_usb_core_readable(s[2], s[3], s[4], s[6]) && !(s[5] & 1u);
    roUnmap(gcc);
    if (!roMap(tlmm, S9U_USB_TLMM, 0xb0000)) {s[0] = (uint32_t)-2; return;}
    for (unsigned i = 0; i < 7; ++i) {
        const uint32_t pin = s9u_usb_pins[i];
        s[25 + i] = s9u_usb_pin_word(tlmm.va[pin * 0x1000 / 4], tlmm.va[(pin * 0x1000 + 4) / 4]);
    }
    roUnmap(tlmm);
    s[0] = 2;
    if (readable) {
        if (!roMap(win, S9U_USB_WINDOW, 0x1000) || !roMap(phy, S9U_USB_PHY, 0x1000)) {s[0] = (uint32_t)-3;}
        else {
            s[7] = win.va[S9U_USB_DWC_GSNPSID / 4]; s[8] = win.va[S9U_USB_DWC_GCTL / 4]; s[9] = win.va[S9U_USB_DWC_DSTS / 4];
            s[10] = win.va[S9U_USB_DWC_LTSSM / 4]; s[11] = win.va[S9U_USB_DWC_U2CFG / 4];
            s[12] = phy.va[S9U_USB_PHY_UTMI5 / 4]; s[13] = phy.va[S9U_USB_PHY_CFG1 / 4];
            s[0] = 3;
        }
        roUnmap(win); roUnmap(phy);
    }
    roPmic();
}
void roThread(void *, wait_result_t) {
    IOSleep(20000);
    for (unsigned n = 1; n <= 8; ++n) {
        roSample();
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        native_s9u_usb[34] = (uint32_t)(ns / 1000000000ull);
        native_s9u_usb[1] = n;
        if (n < 8) IOSleep(60000);
    }
    thread_terminate(current_thread());
}
void s9u_usb_ro_start() {
    unsigned on = 0;
    if (!PE_parse_boot_argn("s9usb", &on, sizeof on) || !on) return;
    native_s9u_usb[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(roThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
}  // namespace
// usb2 (B4b82, mac-gpu/usb2/NOTES.md): s9udev=<s> (builtin 680) without usb=: device mode on the S9U board. A thread waits for uptime s
// and for the read-only probe's 8th sample (at most s + 120), then runs the board bring-up (QcomDwc3.cpp qcom_dwc3_s9u_bring_up: a
// fail-closed gate, PTN3222, the controller), loads the USB kexts and registers the classes as the usb= worker does, publishes the
// controller (role pinned to device) and watches it for 900 s (native_s9u_udev, BootLog row [s9u udev]).
extern "C" bool qcom_dwc3_s9u_bring_up(void);
extern "C" void qcom_dwc3_s9u_watch(unsigned);
extern "C" volatile uint32_t native_s9u_udev[27];
namespace {
uint32_t udevUptime() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return (uint32_t)(ns / 1000000000ull);}
void udevWorker(void *arg, wait_result_t) {
    const uint32_t at = (uint32_t)(uintptr_t)arg;
    for (;;) {
        const uint32_t up = udevUptime(), ro = native_s9u_usb[0];
        if (up >= at && (!ro || ro >= 0x80000000u || native_s9u_usb[1] >= 8 || up >= at + 120)) break;
        IOSleep(1000);
    }
    if (qcom_dwc3_s9u_bring_up()) {
        const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.driver.AppleUSBXDCI");
        native_usb_stats[21] = (uint32_t)loaded;
        if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) {native_usb_stats[0] = (uint32_t)-9; native_s9u_udev[0] = (uint32_t)-50; thread_terminate(current_thread());}
        qcom_dwc3_host_load((int)OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI"));
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {native_usb_stats[0] = (uint32_t)-10; native_s9u_udev[0] = (uint32_t)-51;}
        else {
            qcom_dwc3_static_init();
            if (OSMetaClass::postModLoad(handle)) {native_usb_stats[0] = (uint32_t)-11; native_s9u_udev[0] = (uint32_t)-52;}
            else {
                qcom_dwc3_publish();
                if (native_usb_stats[0] == 12) {native_s9u_udev[0] = 5; qcom_dwc3_s9u_watch(900);}
                else native_s9u_udev[0] = (uint32_t)-53;
            }
        }
    }
    thread_terminate(current_thread());
}
void s9u_udev_start() {
    unsigned at = 0;
    if (!PE_parse_boot_argn("s9udev", &at, sizeof at) || !at) return;
    native_s9u_udev[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(udevWorker, reinterpret_cast<void *>((uintptr_t)at), &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
}  // namespace
// AYN Thor: kern.thor_usbhost (root), 0 at boot. 1: read GCC and the SMMU once. 2: also power, clocks, SMMU entry and eUSB2 PHY, no traffic.
// 3: also the host role while the port has power from outside and a device shows up (S9uUsbHost.h). Lowering it to 0 ends the host role; votes
// and clocks stay until reboot. No VBUS, no PMIC, no message to the ADSP: the port is the battery client's last USB online answer (thor-batt).
// native_thor_usbh: [0] level reached or negative failed step, [1] level asked, [2] S9uUsbHost.h state, [3] host starts, [4] online (2 unknown).
extern "C" bool qcom_dwc3_thor_bring_up(bool);
extern "C" void qcom_dwc3_s9u_host_role(bool);
extern "C" {
extern volatile uint32_t native_thor_batt[TBAT_WORDS] __attribute__((weak_import));
volatile uint32_t native_thor_usbh[5];
}
namespace {
unsigned thorUsbLevel, thorUsbStarted;
int thorUsbClasses() {
    const OSReturn dev = OSKextLoadKextWithIdentifier("com.apple.driver.AppleUSBXDCI");   // the driver's object holds both classes
    if (dev != kOSReturnSuccess && dev != kOSKextReturnStartStopError) return -3;
    const OSReturn host = OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI");
    qcom_dwc3_host_load((int)host);
    if (host != kOSReturnSuccess && host != kOSKextReturnStartStopError) return -4;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return -5;
    qcom_dwc3_static_init();
    if (OSMetaClass::postModLoad(handle)) return -6;
    qcom_dwc3_publish();
    return native_usb_stats[0] == 12 ? 0 : -7;
}
void thorUsbWorker(void *, wait_result_t) {
    s9u_host h = {};
    unsigned reached = 0;
    bool on = false;
    for (;; IOSleep(S9uHostTickMs)) {
        const unsigned level = __atomic_load_n(&thorUsbLevel, __ATOMIC_ACQUIRE);
        int r = 0;
        if (level >= 1 && reached < 1) {if (qcom_dwc3_thor_bring_up(false)) reached = 1; else r = -1;}
        if (!r && level >= 2 && reached < 2) {if (qcom_dwc3_thor_bring_up(true)) reached = 2; else r = -2;}
        if (!r && level >= 3 && reached < 3) {r = thorUsbClasses(); if (!r) reached = 3;}
        if (r) {native_thor_usbh[0] = (uint32_t)r; break;}   // off until the next boot
        native_thor_usbh[0] = reached;
        const bool known = &native_thor_batt && (native_thor_batt[TBAT_VALID] >> TBF_USB_ONLINE & 1u);
        const unsigned online = known && native_thor_batt[(unsigned)TBAT_VALUE + (unsigned)TBF_USB_ONLINE] == 1u;
        const bool device = on && ((native_usb_stats[49] | native_usb_stats[50]) & 1u);
        const bool want = s9u_host_step(&h, level >= 3, known, online, online, device);
        native_thor_usbh[2] = h.state; native_thor_usbh[3] = h.starts; native_thor_usbh[4] = known ? online : 2u;
        if (want != on) {
            native_usb_stats[49] = 0; native_usb_stats[50] = 0;
            qcom_dwc3_s9u_host_role(want);
            on = want;
        }
    }
    thread_terminate(current_thread());
}
}  // namespace
extern "C" int thor_usbhost_get(void) {return (int)__atomic_load_n(&thorUsbLevel, __ATOMIC_ACQUIRE);}
extern "C" int thor_usbhost_set(int level) {
    unsigned v = 0;
    if (level < 0 || level > 3) return 22;                                                       // EINVAL
    if (level && ((PE_parse_boot_argn("usb", &v, sizeof v) && v) || (PE_parse_boot_argn("s9udev", &v, sizeof v) && v))) return 45;   // ENOTSUP
    if (level == 3 && (!&native_thor_batt || !native_thor_batt[TBAT_COMPLETE])) return 45;       // the port must be known: thor-batt=1 or 2
    if (level && (int)native_thor_usbh[0] < 0) return 5;                                         // EIO: failed in this boot
    native_thor_usbh[1] = (uint32_t)level;
    __atomic_store_n(&thorUsbLevel, (unsigned)level, __ATOMIC_RELEASE);
    if (!level || __atomic_exchange_n(&thorUsbStarted, 1u, __ATOMIC_ACQ_REL)) return 0;
    thread_t thread = nullptr;
    if (kernel_thread_start(thorUsbWorker, nullptr, &thread) != KERN_SUCCESS) {
        __atomic_store_n(&thorUsbLevel, 0u, __ATOMIC_RELEASE); native_thor_usbh[1] = 0;
        __atomic_store_n(&thorUsbStarted, 0u, __ATOMIC_RELEASE);
        return 12;                                                                               // ENOMEM
    }
    thread_deallocate(thread);
    return 0;
}
extern "C" void sheng_usb_probe(void) {
#if SHENG_BOARD_NO_PMIC
    return;   // T80, Thor: no USB bring-up of any kind, whatever usb=, s9usb= and s9udev= say (QcomDwc3 maps the SPMI arbiter)
#endif
#line 184
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("usb", &enabled, sizeof enabled) || !enabled) {s9u_usb_ro_start(); s9u_udev_start(); return;}   // usb1: read-only probe; usb2: S9U device mode
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
