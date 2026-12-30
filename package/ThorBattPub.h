// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor battery, what macOS is told (thor-batt=2; thor-battery-adsp-design.md section 5, stage 3), the pure part: which passes are
// believed, when the state is unknown, unit conversion. No kernel headers, no I/O. The power source and the times between passes are in
// ThorBattery.cpp. Host tests: ThorBattTests.cpp, tests/thor_adsp_start_host.cpp.
//  1. Only a whole pass gets here: 18 answers in time, without error, in range. Of any other pass nothing is used.
//  2. A pass counts unless it is the first whole one after the channel came up, holds the firmware's defaults, says there is no battery, or
//     its CAPACITY is more than 3 points off its CHARGE/FULL.
//  3. It is told when it agrees with the counting pass before it: same external power, charge within 2 points, not more than 90 s from the
//     start of the one to the end of the other. A charge shown as 2 % or less (powerd's final warning) needs both passes, CHARGE/FULL too, there.
//  4. The first time, and after the state was unknown, 3 such passes are needed, none of before; the first time also 20 %. External power is not asked for:
//     a start on the battery (T218T) showed no battery in macOS for the whole session.
//  5. The state is unknown 120 s after the start of the older one of the last two passes that agreed: the later one may be the wrong one.
#ifndef THOR_BATT_PUB_H
#define THOR_BATT_PUB_H
#include "ThorBatt.h"

#define THOR_BATT_FIRST_PASSES 3u
#define THOR_BATT_FIRST_PCT 2000        // 1/100 %, compared before rounding
#define THOR_BATT_UNKNOWN_MS 120000u
#define THOR_BATT_PAIR_MS 90000u
#define THOR_BATT_NEAR 200              // 1/100 %
#define THOR_BATT_FIT 300               // 1/100 %
#define THOR_BATT_LOW 250               // 1/100 %: below this macOS shows 2 % or less
struct thor_batt_pass {int32_t value[TBF_FIELDS];};   // as sent
struct thor_batt_pub {
    uint32_t ups;                // the channel's up count at the latest whole pass
    uint32_t run;                // counting passes that agree, the latest included
    int ever, known;             // told once; what was told still holds
    uint64_t last_ms, told_ms;   // start of the latest counting pass; of the older one of the latest two that were told
    struct thor_batt_pass last;  // the latest counting pass; when it was told, what macOS has
};

// Conversions. Percent is rounded to the nearest; the others are cut to whole mV, mA, mAh. Current stays positive while charging, as macOS has it.
static inline int thor_batt_percent(int32_t hundredths) {return hundredths >= 10000 ? 100 : hundredths <= 0 ? 0 : (hundredths + 50) / 100;}
static inline int thor_batt_milli(int32_t micro) {return micro / 1000;}
// 1 yes, 0 no, -1 the firmware does not say (status 0, or a number that is not known).
static inline int thor_batt_state_is(const struct thor_batt_pass *s, int32_t wanted) {
    const int32_t status = s->value[TBF_STATUS];
    if (s->value[TBF_USB_ONLINE] != 1) return 0;   // without external power neither charging nor kept full
    return status < 1 || status > 4 ? -1 : status == wanted;
}
static inline int thor_batt_charging(const struct thor_batt_pass *s) {return thor_batt_state_is(s, 1);}
static inline int thor_batt_charged(const struct thor_batt_pass *s) {return thor_batt_state_is(s, 4);}

// After a start of the firmware (T153A-T157A). All three: each of them can be true by itself.
static inline int thor_batt_defaults(const struct thor_batt_pass *s) {
    return s->value[TBF_FULL] == 3500000 && s->value[TBF_CHARGE] == 3497000 && s->value[TBF_CYCLES] == 0;
}
static inline int thor_batt_fits(const struct thor_batt_pass *s) {
    const int64_t full = s->value[TBF_FULL], d = s->value[TBF_CAPACITY] * full - (int64_t)s->value[TBF_CHARGE] * 10000;
    return (d < 0 ? -d : d) <= THOR_BATT_FIT * full;
}
static inline int thor_batt_low(const struct thor_batt_pass *s) {
    return s->value[TBF_CAPACITY] < THOR_BATT_LOW && (int64_t)s->value[TBF_CHARGE] * 10000 < (int64_t)THOR_BATT_LOW * s->value[TBF_FULL];
}
static inline int thor_batt_agree(const struct thor_batt_pass *a, const struct thor_batt_pass *b) {
    const int32_t d = a->value[TBF_CAPACITY] - b->value[TBF_CAPACITY];
    return a->value[TBF_USB_ONLINE] == b->value[TBF_USB_ONLINE] && (d < 0 ? -d : d) <= THOR_BATT_NEAR &&
           (b->value[TBF_CAPACITY] >= THOR_BATT_LOW || (thor_batt_low(a) && thor_batt_low(b)));
}
// One whole pass. THOR_BATT_PUBLISHED: macOS is to be told p->last. Else nothing, and the number says why (THOR_BATT_W_*).
static inline int thor_batt_pub_pass(struct thor_batt_pub *p, const struct thor_batt_pass *s, uint32_t ups, uint64_t began_ms, uint64_t now_ms) {
    if (p->ups != ups) {p->ups = ups; p->run = 0; return THOR_BATT_W_SETTLE;}
    if (thor_batt_defaults(s)) return THOR_BATT_W_SETTLE;
    if (s->value[TBF_PRESENT] != 1) return THOR_BATT_W_ABSENT;
    if (!thor_batt_fits(s)) return THOR_BATT_W_CHARGE;
    p->run = p->run && now_ms - p->last_ms <= THOR_BATT_PAIR_MS && thor_batt_agree(&p->last, s) ? p->run + 1u : 1u;
    const uint64_t older_ms = p->last_ms;
    p->last = *s;
    p->last_ms = began_ms;
    if (p->run < (p->known ? 2u : THOR_BATT_FIRST_PASSES)) return THOR_BATT_W_SETTLE;
    if (!p->ever && s->value[TBF_CAPACITY] < THOR_BATT_FIRST_PCT) return THOR_BATT_W_LOW;
    p->ever = p->known = 1;
    p->told_ms = older_ms;
    return THOR_BATT_PUBLISHED;
}
// Between answers: 1 when the state has just become unknown.
static inline int thor_batt_pub_look(struct thor_batt_pub *p, uint64_t now_ms) {
    if (!p->known || now_ms - p->told_ms <= THOR_BATT_UNKNOWN_MS) return 0;
    p->known = 0;
    p->run = 0;
    return 1;
}
#endif
