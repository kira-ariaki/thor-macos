// SPDX-License-Identifier: BSD-2-Clause-Patent
// Starts the battery power source (ShengBattery.cpp) whenever the audio DSP runs (adsp=2: the values come from the DSP's battery
// manager); battery=0 leaves it off, battery=1 asks for it without the DSP argument. It registers that file's classes with the
// kernel's module (its static initializer, which the build takes out of __mod_init_func), then creates the service, which is published
// once the first refresh is complete.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

// T62 AYN Thor: ShengBattery (sheng's property numbers, input-limit writes, UCSI, opcode 0x50) is never started for adsp=2 or battery=1, and
// a non-zero thor-adsp also skips the fg=1 source.
// -DTHOR_ADSP_LOCK=0 gives the S9U / sheng code back token for token (tools/thor-adsp-s9u-same.py).
#ifndef THOR_ADSP_LOCK
#define THOR_ADSP_LOCK 1
#endif
#if THOR_ADSP_LOCK != 0 && THOR_ADSP_LOCK != 1
#error "THOR_ADSP_LOCK must be 0 or 1"
#endif
#if THOR_ADSP_LOCK
#include "ThorAdsp.h"
extern "C" int thor_adsp_claims(void);   // ThorAdsp.cpp
extern "C" void thor_adsp_refuse(unsigned kind, uint32_t value);
#endif
extern kmod_info_t g_kernel_kmod_info;
extern "C" void native_battery_static_init(void) __asm__("__GLOBAL__sub_I_ShengBattery.cpp");
extern "C" void sheng_battery_start(void);
// See ShengBattery.cpp for the meaning of each entry.
extern "C" {volatile int32_t native_battery_stats[16];}

// fg2b: preModLoad holds sStalledClassesLock and postModLoad then takes the kext lock (OSKext::lookupKextWithIdentifier), while a kext
// load on the IOConfigThread holds the kext lock and calls preModLoad: the fg2 boot hung there (both threads, logfb93/untagged-f9b90f57),
// right after the touch probe published its HID service. With sheng-fg=1 the class registration therefore runs before the touch probe,
// and only once the service tree is quiet (no matching, so no kext load in flight); if it does not get quiet within 5 s it is skipped.
extern "C" {extern volatile int32_t native_fg_bat[4] __attribute__((weak_import));}
extern "C" {extern volatile int32_t native_battery_classes;}   // LegacyDisplayProbe.cpp, fg5
extern "C" void sheng_battery_probe_early(void) {
#if THOR_ADSP_LOCK
    if (thor_adsp_claims()) return;
#endif
    unsigned fg = 0;
    const bool arg = PE_parse_boot_argn("fg", &fg, sizeof fg);
    if (&native_fg_bat) native_fg_bat[0] = 100 + (arg ? 10 : 0) + (int)(fg & 7);
    IOLog("fg4 early: arg %d fg %u stage %d\n", arg, fg, native_battery_stats[0]);
    if (!arg || fg != 1 || native_battery_stats[0]) return;
    if (&native_fg_bat) native_fg_bat[1] = 0x500 + native_battery_classes;
    if (native_battery_classes != 2) {native_battery_stats[0] = -13; return;}   // classes are only registered with the display's batch
    native_battery_stats[14] = 0x44;   // 'D': classes registered in the display batch
    sheng_battery_start();
    IOLog("fg5 early: started, stage %d\n", native_battery_stats[0]);
    if (&native_fg_bat) native_fg_bat[2] = native_battery_stats[0];
    return;
    IOService *root = IOService::getServiceRoot();
    const IOReturn quiet = root ? root->waitQuiet(5000000000ULL) : kIOReturnNoDevice;
    IOLog("fg4 early: quiet %x\n", quiet);
    if (&native_fg_bat) native_fg_bat[1] = (int32_t)quiet;
    if (quiet != kIOReturnSuccess) {native_battery_stats[0] = -12; return;}
    native_battery_stats[14] = 0x51;   // 'Q': registered after a quiet tree
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {native_battery_stats[0] = -10; return;}
    native_battery_static_init();
    if (OSMetaClass::postModLoad(handle)) {native_battery_stats[0] = -11; return;}
    sheng_battery_start();
    IOLog("fg4 early: started, stage %d\n", native_battery_stats[0]);
    if (&native_fg_bat) native_fg_bat[2] = native_battery_stats[0];
}

extern "C" void sheng_battery_probe(void) {
#if THOR_ADSP_LOCK
    unsigned asked = 0;
    if (PE_parse_boot_argn("battery", &asked, sizeof asked) && asked) thor_adsp_refuse(THOR_ADSP_KIND_ARG, THOR_ADSP_R_BATTERY);
    return;
#endif
    unsigned enabled = 0, adsp = 0;
    if (!PE_parse_boot_argn("battery", &enabled, sizeof enabled)) enabled = PE_parse_boot_argn("adsp", &adsp, sizeof adsp) && adsp == 2;
    unsigned fg = 0;
    if (PE_parse_boot_argn("fg", &fg, sizeof fg) && fg == 1) return;   // sheng_battery_probe_early handles the SM5714 source
    if (enabled != 1 || native_battery_stats[0]) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {native_battery_stats[0] = -10; return;}
    native_battery_static_init();
    if (OSMetaClass::postModLoad(handle)) {native_battery_stats[0] = -11; return;}
    sheng_battery_start();
}
