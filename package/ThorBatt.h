// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor battery client, the pure part (thor-batt=1 or 2 with thor-adsp=2; thor-battery-adsp-design.md sections 2.2 and 5 stage 2): the property
// table, request encoding, answer decoding, range checks, the words and rows of the log. No kernel headers, no I/O. C and C++.
// Host tests: ThorBattTests.cpp.
//  - Property numbers are the common ones (linux qcom_battmgr.c:49-86, AYN's qti_battery_charger.c), not sheng's, which are one higher from 12 on.
//  - Units as sent: capacity 1/100 %, voltage uV, current uA, temperature 1/100 degree, charge uAh. Current is kept as reported: positive while
//    charging (one sample); no sample while discharging exists.
//  - Only reads exist here: opcode 0x30 (battery) and 0x32 (USB). sheng_adsp_send checks every message again (ThorAdsp.h).
#ifndef THOR_BATT_H
#define THOR_BATT_H
#include <stdint.h>
#include "ThorAdsp.h"

#define THOR_BATT_TIMEOUT_MS 2000u
#define THOR_BATT_PASS_MS 30000u
// thor-batt=2: after a pass that failed or brought something new the next one comes sooner, a few times in a row.
#define THOR_BATT_QUICK_MS 5000u
#define THOR_BATT_QUICK 6u
// thor-batt=2, after a timeout: nothing is sent until the answer came, or this long. Answers carry no number, so an old one can only be told from
// a new one while a single request is out. 90 s is the latest answer allowed for, 1 s the time a request may stay queued (THOR_ADSP_SEND_MS).
#define THOR_BATT_QUIET_MS 95000u
enum {
    TBF_STATUS, TBF_PRESENT, TBF_CHARGE_TYPE, TBF_CAPACITY, TBF_VOLTAGE, TBF_CURRENT, TBF_LIMIT, TBF_TEMPERATURE, TBF_CHARGE, TBF_CYCLES, TBF_DESIGN,
    TBF_FULL, TBF_USB_ONLINE, TBF_USB_VOLTAGE, TBF_USB_CURRENT, TBF_USB_ICL, TBF_USB_TYPE, TBF_USB_ADAPTER, TBF_FIELDS
};
#define THOR_BATT_ALL ((1u << TBF_FIELDS) - 1u)
struct thor_batt_field {uint8_t opcode, property; int32_t least, most;};   // outside least..most: counted, not used
static inline struct thor_batt_field thor_batt_field(unsigned i) {
    static const struct thor_batt_field f[TBF_FIELDS] = {
        {0x30, 0, 0, 16},                     // status: 0 unknown, 1 charging, 2 discharging, 3 not charging, 4 full
        {0x30, 2, 0, 1},                      // present
        {0x30, 3, 0, 16},                     // charge type
        {0x30, 4, 0, 10000},                  // capacity
        {0x30, 7, 2000000, 5000000},          // voltage, one cell
        {0x30, 9, -15000000, 15000000},       // current
        {0x30, 10, 0, 20000000},              // charge current limit, uA: 4680000 on Thor (T155A), as constant_charge_current in Armada
        {0x30, 12, -4000, 12000},             // temperature
        {0x30, 14, 0, 20000000},              // remaining charge
        {0x30, 15, 0, 100000},                // cycles
        {0x30, 16, 1, 20000000},              // design capacity
        {0x30, 17, 1, 20000000},              // full charge
        {0x32, 0, 0, 1},                      // USB online
        {0x32, 1, -100000, 30000000},         // USB voltage; a little below 0 without a cable (-1000: T164A)
        {0x32, 3, -10000000, 10000000},       // USB current
        {0x32, 5, 0, 10000000},               // input current limit, as the firmware set it
        {0x32, 6, 0, 32},                     // USB type
        {0x32, 7, 0, 32},                     // adapter type
    };
    return f[i < TBF_FIELDS ? i : 0u];
}

enum {
    TBAT_STATE,     // 0 off, 1 waiting for the channel, 2 channel up, 3 one pass was complete, 4 channel down again; -1 no channel, -2 no thread
    TBAT_VALID,     // a bit per TBF_* whose latest read was answered and in range
    TBAT_PASSES, TBAT_COMPLETE,   // passes done, passes with every field valid
    TBAT_AT,        // uptime s of the end of the latest pass
    TBAT_REQ, TBAT_ANS, TBAT_TMO, TBAT_ERR,   // requests queued, answers, timeouts, results other than 0 or requests not queued
    TBAT_REFUSED,   // requests the allow-list refused: must stay 0
    TBAT_UCSI, TBAT_NTF, TBAT_OTHER,          // messages of owners 32779 / 32780, notifications, anything else that is not our answer
    TBAT_RANGE, TBAT_RANGE_FIELD, TBAT_RANGE_VALUE,   // answers out of range, and the last one
    TBAT_VALUE,     // TBF_FIELDS words, as sent
    // thor-batt=2 only, all 0 otherwise. PCT, EXT, CHG: as macOS was told last, -1 not told or unknown.
    TBAT_PUB_ON = TBAT_VALUE + TBF_FIELDS, TBAT_PUB, TBAT_PUB_PCT, TBAT_PUB_EXT, TBAT_PUB_CHG, TBAT_PUB_STALE, TBAT_PUB_UPD,
    TBAT_WORDS
};
// TBAT_PUB: 0 no pass yet, 1 published, negative why not (after the first publication the word stays 1).
enum {
    THOR_BATT_PUBLISHED = 1,
    THOR_BATT_W_CLASS = -1,        // the class was not registered with the display's batch
    THOR_BATT_W_OBJECT = -2,       // the power source could not be made; not tried again
    THOR_BATT_W_SETTLE = -10,      // first pass, the defaults, or too few agreeing passes
    THOR_BATT_W_INCOMPLETE = -11, THOR_BATT_W_ABSENT = -12, THOR_BATT_W_NO_POWER = -13, THOR_BATT_W_LOW = -14,
    THOR_BATT_W_CHARGE = -15       // the charge does not fit CHARGE/FULL of its pass
};

static inline void thor_batt_put32(uint8_t *p, uint32_t v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);}
static inline void thor_batt_request(unsigned field, uint8_t out[THOR_ADSP_BM_BYTES]) {
    const struct thor_batt_field f = thor_batt_field(field);
    thor_batt_put32(out, THOR_ADSP_BM_OWNER);
    thor_batt_put32(out + 4, 1u);
    thor_batt_put32(out + 8, f.opcode);
    thor_batt_put32(out + 12, 0u);
    thor_batt_put32(out + 16, f.property);
    thor_batt_put32(out + 20, 0u);
}
static inline int thor_batt_request_ok(const uint8_t *message, uint32_t length) {return thor_adsp_bm_ok(message, length);}

// One received message while field is asked for (TBF_FIELDS: nothing is). Returns 1 when it is the answer, whatever its result.
// An answer is exactly {owner, type 1, the opcode, the property, value, result}.
static inline int thor_batt_receive(volatile uint32_t *k, unsigned field, const uint8_t *m, uint32_t length) {
    const uint32_t owner = length >= 12u ? thor_adsp_le32(m) : 0u;
    if (owner == THOR_ADSP_BM_OWNER + 1u || owner == THOR_ADSP_BM_OWNER + 2u) {k[TBAT_UCSI] = k[TBAT_UCSI] + 1u; return 0;}
    if (owner == THOR_ADSP_BM_OWNER && (thor_adsp_le32(m + 4) == 2u || thor_adsp_le32(m + 8) == 7u)) {k[TBAT_NTF] = k[TBAT_NTF] + 1u; return 0;}
    const struct thor_batt_field f = thor_batt_field(field);
    if (field >= TBF_FIELDS || length != 24u || owner != THOR_ADSP_BM_OWNER || thor_adsp_le32(m + 4) != 1u || thor_adsp_le32(m + 8) != f.opcode ||
        thor_adsp_le32(m + 12) != f.property) {
        k[TBAT_OTHER] = k[TBAT_OTHER] + 1u;
        return 0;
    }
    const int32_t value = (int32_t)thor_adsp_le32(m + 16);
    k[TBAT_ANS] = k[TBAT_ANS] + 1u;
    k[TBAT_VALID] = k[TBAT_VALID] & ~(1u << field);
    if (thor_adsp_le32(m + 20)) {k[TBAT_ERR] = k[TBAT_ERR] + 1u; return 1;}
    if (value < f.least || value > f.most) {
        k[TBAT_RANGE] = k[TBAT_RANGE] + 1u; k[TBAT_RANGE_FIELD] = field; k[TBAT_RANGE_VALUE] = (uint32_t)value;
        return 1;
    }
    k[TBAT_VALUE + field] = (uint32_t)value;
    k[TBAT_VALID] = k[TBAT_VALID] | 1u << field;
    return 1;
}
// A field without an answer: its old value is not shown as current.
static inline void thor_batt_missed(volatile uint32_t *k, unsigned field, unsigned counter) {
    k[counter] = k[counter] + 1u;
    k[TBAT_VALID] = k[TBAT_VALID] & ~(1u << field);
}

// Rows. A field that is not valid prints 0; valid= says which are. v1: 1/100 %, mV, mA (+ charging), 1/100 degree, mAh. u: the USB side, all as
// the firmware reports it; lim is the battery's charge current limit in mA.
static inline int thor_batt_value(const volatile uint32_t *k, unsigned field, int divide) {
    return (k[TBAT_VALID] >> field) & 1u ? (int)(int32_t)k[TBAT_VALUE + field] / divide : 0;
}
#define THOR_BATT_V_FMT "[thor batt] v1 st=%d pct=%d mv=%d ma=%d t=%d chg=%d full=%d dsn=%d cyc=%d stat=%d pres=%d ct=%d valid=%x"
#define THOR_BATT_V_ARGS(k) (int)(k)[TBAT_STATE], thor_batt_value(k, TBF_CAPACITY, 1), thor_batt_value(k, TBF_VOLTAGE, 1000), thor_batt_value(k, TBF_CURRENT, 1000), \
    thor_batt_value(k, TBF_TEMPERATURE, 1), thor_batt_value(k, TBF_CHARGE, 1000), thor_batt_value(k, TBF_FULL, 1000), thor_batt_value(k, TBF_DESIGN, 1000), \
    thor_batt_value(k, TBF_CYCLES, 1), thor_batt_value(k, TBF_STATUS, 1), thor_batt_value(k, TBF_PRESENT, 1), thor_batt_value(k, TBF_CHARGE_TYPE, 1), (k)[TBAT_VALID]
#define THOR_BATT_U_FMT "[thor batt] u on=%d mv=%d ma=%d icl=%d type=%d adap=%d lim=%d"
#define THOR_BATT_U_ARGS(k) thor_batt_value(k, TBF_USB_ONLINE, 1), thor_batt_value(k, TBF_USB_VOLTAGE, 1000), thor_batt_value(k, TBF_USB_CURRENT, 1000), \
    thor_batt_value(k, TBF_USB_ICL, 1000), thor_batt_value(k, TBF_USB_TYPE, 1), thor_batt_value(k, TBF_USB_ADAPTER, 1), thor_batt_value(k, TBF_LIMIT, 1000)
#define THOR_BATT_X_FMT "[thor batt] x pass=%u/%u at=%u req=%u ans=%u to=%u err=%u ref=%u ucsi=%u ntf=%u oth=%u rng=%u/%u/%d"
#define THOR_BATT_X_ARGS(k) (k)[TBAT_COMPLETE], (k)[TBAT_PASSES], (k)[TBAT_AT], (k)[TBAT_REQ], (k)[TBAT_ANS], (k)[TBAT_TMO], (k)[TBAT_ERR], (k)[TBAT_REFUSED], \
    (k)[TBAT_UCSI], (k)[TBAT_NTF], (k)[TBAT_OTHER], (k)[TBAT_RANGE], (k)[TBAT_RANGE_FIELD], (int)(k)[TBAT_RANGE_VALUE]
// thor-batt=2 only. pub: TBAT_PUB; pct in whole percent; stale 1: macOS was told that the state is unknown; upd: passes handed to macOS.
#define THOR_BATT_P_FMT "[thor batt] p pub=%d pct=%d ext=%d chg=%d stale=%u upd=%u"
#define THOR_BATT_P_ARGS(k) (int)(k)[TBAT_PUB], (int)(k)[TBAT_PUB_PCT], (int)(k)[TBAT_PUB_EXT], (int)(k)[TBAT_PUB_CHG], (k)[TBAT_PUB_STALE], (k)[TBAT_PUB_UPD]
#endif
