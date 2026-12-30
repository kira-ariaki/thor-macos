// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor telemetry: the battery client's words (ThorBattery.cpp, TBAT_*) in the form thor_tele_fill_battery takes, which is ShengBattery.cpp's.
// Memory only, no request to the DSP. Used only while macOS has been told a state and it is not "unknown": so the first pass after the channel came up
// and the firmware's defaults never show, and the level is the one in the menu bar. Host test: ThorTelemetryTests.cpp.
#ifndef THOR_TELEMETRY_BATT_H
#define THOR_TELEMETRY_BATT_H
#include "ThorBatt.h"
#include "ThorTelemetryFill.h"

static inline int thor_tele_batt_live(const uint32_t *k) {
    return k[TBAT_PUB] == 1u && !k[TBAT_PUB_STALE] && k[TBAT_COMPLETE] && k[TBAT_PUB_PCT] <= 100u;
}
// At file scope: thor-telemetry-no-access.py refuses the symbol of a table inside a function.
static const struct {uint8_t from, to;} thor_tele_batt_bits[] = {{TBF_STATUS, THOR_TB_STATUS}, {TBF_CAPACITY, THOR_TB_CAPACITY}, {TBF_VOLTAGE, THOR_TB_VOLTAGE},
    {TBF_CURRENT, THOR_TB_CURRENT}, {TBF_TEMPERATURE, THOR_TB_TEMP}, {TBF_USB_ONLINE, THOR_TB_USB_ONLINE}, {TBF_USB_VOLTAGE, THOR_TB_USB_VOLTAGE},
    {TBF_USB_CURRENT, THOR_TB_USB_CURRENT}};
static inline void thor_tele_from_batt(struct thor_tele_in *in, const uint32_t *k) {
    const int32_t *v = (const int32_t *)&k[TBAT_VALUE];
    memset(&in->bat, 0, sizeof in->bat);
    if (!thor_tele_batt_live(k)) return;
    uint32_t valid = 0;
    for (const auto &x : thor_tele_batt_bits) valid |= (k[TBAT_VALID] >> x.from & 1u) << x.to;
    in->bat.has = 1;
    in->bat.stats[0] = 4; in->bat.stats[1] = (int32_t)k[TBAT_PUB_PCT]; in->bat.stats[2] = v[TBF_VOLTAGE] / 1000; in->bat.stats[3] = v[TBF_CURRENT] / 1000;
    in->bat.stats[5] = 1 | (k[TBAT_PUB_CHG] == 1u ? 4 : 0); in->bat.stats[6] = (int32_t)k[TBAT_COMPLETE];
    in->bat.raw[5] = v[TBF_TEMPERATURE];   // 0.01 degrees: 3500 here while Armada reads 35.0
    in->bat.raw[7] = (int32_t)valid;
    in->bat.charger[0] = v[TBF_USB_ONLINE]; in->bat.charger[6] = v[TBF_USB_VOLTAGE] / 1000; in->bat.charger[7] = v[TBF_USB_CURRENT] / 1000;
    in->bat.charger[8] = v[TBF_STATUS];
}
#endif
