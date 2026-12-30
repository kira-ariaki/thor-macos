// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor, "About this Mac" names (boot argument tpol, default 0: thor_polish_probe returns after reading the argument).
// ThorPolish.h has the levels, the three strings and the checks; this file only puts them into the registry. No device memory is
// mapped and no register is read or written. The strings are in memory only: a boot without tpol=1 shows the profile's names again.
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ThorPolish.h"

extern "C" {
volatile uint32_t native_thor_polish[TPOL_WORDS];
void thor_polish_probe(void);
}

extern "C" void thor_polish_probe(void) {
    volatile uint32_t *const w = native_thor_polish;
    if (w[TPOL_ST]) return;
    uint32_t value = 0;
    const int has = PE_parse_boot_argn(THOR_POLISH_ARG, &value, sizeof value);
    w[TPOL_ARG] = value;
    w[TPOL_ST] = 1;
    if (!thor_polish_level(has, value)) return;
    IORegistryEntry *product = IORegistryEntry::fromPath("/product", gIODTPlane);
    if (!product) {w[TPOL_ST] = 0xffffffffu; IOLog("[thor polish] no /product node\n"); return;}
    unsigned set = 0, refused = 0;
    for (unsigned i = 0; i < THOR_POLISH_PROPS; ++i) {
        const thor_polish_prop &p = thor_polish_props[i];
        const unsigned n = thor_polish_value_len(p.value);
        OSData *data = n && thor_polish_name_ok(p.name) ? OSData::withBytes(p.value, n + 1) : nullptr;   // with the NUL, as the device tree holds strings
        if (data && product->setProperty(p.name, data)) ++set; else ++refused;
        if (data) data->release();
    }
    product->release();
    w[TPOL_SET] = set; w[TPOL_REFUSED] = refused;
    w[TPOL_ST] = 2;
    IOLog("[thor polish] names set %u refused %u\n", set, refused);
}
