// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorBatt.h (requests, answers, ranges, row widths) ThorBattPub.h (when macOS is told what) and ThorLowBat.h (tests/thor_lowbat_pure.h). The expected numbers are written out here, not taken from the header.
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "ThorBattPub.h"
static unsigned gChecks, gFailures;
#define CHECK(x) do {++gChecks; if (!(x)) {if (++gFailures < 20) printf("FAIL line %d: %s\n", __LINE__, #x);}} while (0)
static volatile uint32_t k[TBAT_WORDS];
static void clear() {for (unsigned i = 0; i < TBAT_WORDS; ++i) k[i] = 0;}
static void put(uint8_t *m, unsigned word, uint32_t v) {for (unsigned i = 0; i < 4; ++i) m[4 * word + i] = (uint8_t)(v >> (8 * i));}
struct Row {unsigned field; uint32_t opcode, property;};
// linux v6.18 qcom_battmgr.c:49-86, as quoted in thor-battery-adsp-design.md section 2.2
static const Row kRows[18] = {
    {TBF_STATUS, 0x30, 0}, {TBF_PRESENT, 0x30, 2}, {TBF_CHARGE_TYPE, 0x30, 3}, {TBF_CAPACITY, 0x30, 4}, {TBF_VOLTAGE, 0x30, 7}, {TBF_CURRENT, 0x30, 9},
    {TBF_LIMIT, 0x30, 10}, {TBF_TEMPERATURE, 0x30, 12}, {TBF_CHARGE, 0x30, 14}, {TBF_CYCLES, 0x30, 15}, {TBF_DESIGN, 0x30, 16}, {TBF_FULL, 0x30, 17},
    {TBF_USB_ONLINE, 0x32, 0}, {TBF_USB_VOLTAGE, 0x32, 1}, {TBF_USB_CURRENT, 0x32, 3}, {TBF_USB_ICL, 0x32, 5}, {TBF_USB_TYPE, 0x32, 6}, {TBF_USB_ADAPTER, 0x32, 7}};
static int answer(unsigned asked, uint32_t opcode, uint32_t property, int32_t value, uint32_t result = 0, uint32_t length = 24, uint32_t owner = 32778, uint32_t type = 1) {
    uint8_t m[32] = {};
    put(m, 0, owner); put(m, 1, type); put(m, 2, opcode); put(m, 3, property); put(m, 4, (uint32_t)value); put(m, 5, result);
    return thor_batt_receive(k, asked, m, length);
}
// ---- ThorBattPub.h ----
// The passes of T155A, in the order of the fields: the first one after the start (defaults) and the second.
static const thor_batt_pass kFirst = {{2, 1, 1, 9994, 4317000, -1470000, 2000000, 3700, 3497000, 0, 5938000, 3500000, 0, 5194000, 356000, 100000, 0, 0}};
static const thor_batt_pass kReal = {{1, 1, 4, 10000, 4417000, 489000, 4680000, 3700, 6189000, 3, 5938000, 6189000, 1, 4708000, 2384000, 3000000, 1, 6}};
static thor_batt_pass with(thor_batt_pass s, unsigned field, int32_t value) {s.value[field] = value; return s;}
static thor_batt_pass charge(int32_t hundredths, int32_t raw) {return with(with(with(kReal, TBF_FULL, 6000000), TBF_CAPACITY, hundredths), TBF_CHARGE, 600 * raw);}
static thor_batt_pass charge(int32_t hundredths) {return charge(hundredths, hundredths);}
struct Pub {
    thor_batt_pub p = {};
    uint64_t now = 121000;
    uint32_t ups = 1;
    int pass(const thor_batt_pass &s) {const int r = thor_batt_pub_pass(&p, &s, ups, now, now + 1000); now += 30000; return r;}
    void begin(const thor_batt_pass &s = kReal) {pass(kFirst); pass(s); pass(s); CHECK(pass(s) == 1 && p.known && p.ever);}
};
static void publishing() {
    {Pub u; CHECK(u.pass(kFirst) == -10 && u.pass(kReal) == -10 && u.pass(kReal) == -10 && u.pass(kReal) == 1 && u.p.told_ms == 181000 && u.pass(kReal) == 1 && u.p.told_ms == 211000);}
    {Pub u; CHECK(u.pass(kReal) == -10 && u.pass(kReal) == -10 && u.pass(kReal) == -10 && u.pass(kReal) == 1);}   // the first pass does not count, whatever it holds
    // what the first publication asks for
    const thor_batt_pass off = with(kReal, TBF_USB_ONLINE, 0), gone = with(kReal, TBF_PRESENT, 0);
    const struct {thor_batt_pass s; int why;} no[] = {{off, 1}, {with(charge(1999), TBF_USB_ONLINE, 0), -14}, {with(charge(2000), TBF_USB_ONLINE, 0), 1}, {gone, -12}, {charge(1999), -14}, {with(kReal, TBF_CAPACITY, 9699), -15}, {kFirst, -10}, {charge(2000), 1}};
    for (const auto &x : no) {Pub u; u.pass(kFirst); u.pass(x.s); u.pass(x.s); CHECK(u.pass(x.s) == x.why && u.p.ever == (x.why == 1));}
    // two passes that agree: the power, and the charge within 2 points; a pass that does not count is no part of it
    const struct {thor_batt_pass a, b; int told;} two[] = {{off, off, 1}, {off, kReal, -10}, {charge(5000), charge(5200), 1}, {charge(5000), charge(4800), 1}, {charge(5000), charge(5201), -10},
        {charge(5000), charge(4799), -10}, {gone, gone, -12}, {kFirst, kFirst, -10}, {gone, off, -10}, {kFirst, off, -10}, {charge(5000, 5300), charge(5000, 4700), 1}, {charge(5000, 5301), charge(5000), -10}, {charge(5000), charge(5000, 4699), -15},
        // the final warning: both passes there, by both numbers
        {charge(249), charge(249), 1}, {charge(250), charge(250), 1}, {charge(250), charge(249), -10}, {charge(249), charge(250), 1}, {charge(249, 250), charge(249), -10}, {charge(249), charge(249, 250), -10}, {charge(0), charge(0), 1}};
    for (const auto &x : two) {Pub u; u.begin(); u.pass(x.a); CHECK(u.pass(x.b) == x.told);}
    {   // one wrong pass between right ones, and a pass between that does not count
        Pub u; u.begin();
        CHECK(u.pass(off) == -10 && u.pass(kReal) == -10 && u.pass(kReal) == 1 && u.pass(kFirst) == -10 && u.pass(kReal) == 1);
    }
    {   // the defaults are all three numbers; each of them can be true
        static const unsigned three[] = {TBF_FULL, TBF_CHARGE, TBF_CYCLES};
        for (unsigned f : three) {const thor_batt_pass s = with(kFirst, f, kFirst.value[f] + 1000); CHECK(!thor_batt_defaults(&s));}
        CHECK(thor_batt_defaults(&kFirst));
    }
    {   // the two passes: 90 s from the start of the one to the end of the other
        for (int late = 0; late < 2; ++late) {Pub u; u.begin(); u.pass(off); u.now += 59000 + late; CHECK(u.pass(off) == (late ? -10 : 1));}
    }
    {   // the channel came up again: the first pass does not count, nor does what was before it; what was told holds
        Pub u; u.begin(); u.pass(off); ++u.ups;
        CHECK(u.pass(off) == -10 && u.p.known && u.pass(off) == -10 && u.pass(off) == 1);
    }
    {   // unknown 120 s after the start of the older one of the last two passes told, once; back after 3 passes, power and 20 % not asked for
        Pub u; CHECK(!thor_batt_pub_look(&u.p, 1000000)); u.begin();   // told at 211 s, with the pass of 181 s
        u.now = 300000; u.pass(kFirst);
        CHECK(!thor_batt_pub_look(&u.p, 301000) && u.p.known && thor_batt_pub_look(&u.p, 301001) && !u.p.known && !thor_batt_pub_look(&u.p, 340000));
        const thor_batt_pass low = with(charge(900), TBF_USB_ONLINE, 0);
        CHECK(u.pass(low) == -10 && u.pass(low) == -10 && u.pass(low) == 1 && u.p.known && u.pass(low) == 1);
    }
    {   // passes that count but never agree do not keep the state
        Pub u; u.begin();
        CHECK(u.pass(off) == -10 && u.pass(kReal) == -10 && u.pass(off) == -10 && u.p.told_ms == 181000 && thor_batt_pub_look(&u.p, 301001));
    }
    {   // the same values before and after: the passes of before are no part of the three. Told at 211 s; then a pass at 291 s, told with the one of 211 s
        Pub u; u.begin(); u.now = 291000;
        CHECK(u.pass(kReal) == 1 && u.p.told_ms == 211000 && !thor_batt_pub_look(&u.p, 331000) && thor_batt_pub_look(&u.p, 331001) && u.p.ever);
        u.now = 332000;   // less than 90 s after the pass of 291 s
        CHECK(u.pass(kReal) == -10 && !u.p.known && u.pass(kReal) == -10 && !u.p.known && u.pass(kReal) == 1 && u.p.known);
    }
    // units
    const int percent[][2] = {{0, 0}, {49, 0}, {50, 1}, {249, 2}, {250, 3}, {1949, 19}, {1950, 20}, {9949, 99}, {9950, 100}, {9994, 100}, {10000, 100}, {10001, 100}, {-1, 0}};
    for (const auto &x : percent) CHECK(thor_batt_percent(x[0]) == x[1]);
    CHECK(thor_batt_milli(4417000) == 4417 && thor_batt_milli(-1470000) == -1470 && thor_batt_milli(489999) == 489 && thor_batt_milli(6189000) == 6189);
    // status 0 and unknown numbers are not turned into "no"
    for (int32_t status = 0; status <= 16; ++status) for (int32_t on = 0; on < 2; ++on) {
        const thor_batt_pass s = with(with(kReal, TBF_STATUS, status), TBF_USB_ONLINE, on);
        const bool known = status >= 1 && status <= 4;
        CHECK(thor_batt_charging(&s) == (!on ? 0 : !known ? -1 : status == 1) && thor_batt_charged(&s) == (!on ? 0 : !known ? -1 : status == 4));
    }
}
#include "tests/thor_lowbat_pure.h"
int main() {
    publishing();
    lowBattery();
    CHECK(TBF_FIELDS == 18 && THOR_BATT_ALL == 0x3ffffu);
    for (const Row &r : kRows) {
        uint8_t m[24], want[24] = {};
        memset(m, 0xa5, sizeof m);
        thor_batt_request(r.field, m);
        put(want, 0, 32778); put(want, 1, 1); put(want, 2, r.opcode); put(want, 4, r.property);
        CHECK(!memcmp(m, want, 24) && thor_batt_request_ok(m, 24) && !thor_batt_request_ok(m, 23) && !thor_batt_request_ok(m, 25));
        // only the answer to this very property is taken
        for (uint32_t op = 0; op < 256; ++op) for (uint32_t p = 0; p < 64; ++p) {
            clear();
            const bool same = op == r.opcode && p == r.property;
            CHECK(answer(r.field, op, p, 1) == (same ? 1 : 0) && k[TBAT_ANS] == (same ? 1u : 0u) && (same || !k[TBAT_VALID]));
        }
    }
    // The two values measured on this device (section 2.2): 4.419 V and +0.634 A while charging. The sign stays.
    clear();
    CHECK(answer(TBF_VOLTAGE, 0x30, 7, 4419000) == 1 && answer(TBF_CURRENT, 0x30, 9, 634000) == 1);
    char row[400];
    snprintf(row, sizeof row, THOR_BATT_V_FMT, THOR_BATT_V_ARGS(k));
    CHECK(!strcmp(row, "[thor batt] v1 st=0 pct=0 mv=4419 ma=634 t=0 chg=0 full=0 dsn=0 cyc=0 stat=0 pres=0 ct=0 valid=30"));
    CHECK(answer(TBF_CURRENT, 0x30, 9, -634000) == 1 && (int32_t)k[(unsigned)TBAT_VALUE + TBF_CURRENT] == -634000);
    // Units (:1429, :1448): 1/100 %, 1/100 degree. Made-up values.
    CHECK(answer(TBF_CAPACITY, 0x30, 4, 9950) == 1 && answer(TBF_TEMPERATURE, 0x30, 12, 2870) == 1);
    CHECK(thor_batt_value(k, TBF_CAPACITY, 1) == 9950 && thor_batt_value(k, TBF_TEMPERATURE, 1) == 2870);
    // An error, a value out of range and a timeout each take the old value out of sight.
    CHECK(answer(TBF_VOLTAGE, 0x30, 7, 4400000, 1) == 1 && k[TBAT_ERR] == 1 && !thor_batt_value(k, TBF_VOLTAGE, 1000));
    CHECK(answer(TBF_CAPACITY, 0x30, 4, 10001) == 1 && k[TBAT_RANGE] == 1 && k[TBAT_RANGE_FIELD] == TBF_CAPACITY && k[TBAT_RANGE_VALUE] == 10001 && !thor_batt_value(k, TBF_CAPACITY, 1));
    thor_batt_missed(k, TBF_CURRENT, TBAT_TMO);
    CHECK(k[TBAT_TMO] == 1 && !thor_batt_value(k, TBF_CURRENT, 1) && thor_batt_value(k, TBF_TEMPERATURE, 1) == 2870);
    const struct {unsigned field; int32_t in, out;} edge[] = {{TBF_CAPACITY, 0, -1}, {TBF_VOLTAGE, 5000000, 5000001}, {TBF_VOLTAGE, 2000000, 1999999},
        {TBF_TEMPERATURE, -4000, -4001}, {TBF_TEMPERATURE, 12000, 12001}, {TBF_FULL, 1, 0}, {TBF_CURRENT, -15000000, -15000001},
        {TBF_USB_VOLTAGE, -1000, -100001}, {TBF_USB_VOLTAGE, -100000, 30000001}};   // -1000: read on the Thor without a cable (T164A)
    for (const auto &e : edge) {
        clear();
        const struct thor_batt_field f = thor_batt_field(e.field);
        CHECK(answer(e.field, f.opcode, f.property, e.in) && k[TBAT_VALID] == 1u << e.field && !k[TBAT_RANGE]);
        CHECK(answer(e.field, f.opcode, f.property, e.out) && !k[TBAT_VALID] && k[TBAT_RANGE] == 1);
    }
    // Everything that is not an answer is counted and changes nothing else.
    clear();
    CHECK(!answer(0, 0x30, 0, 1, 0, 24, 32779) && !answer(0, 0x30, 0, 1, 0, 24, 32780) && k[TBAT_UCSI] == 2);
    CHECK(!answer(0, 0x30, 0, 1, 0, 24, 32778, 2) && !answer(0, 7, 0, 1) && k[TBAT_NTF] == 2);
    CHECK(!answer(0, 0x30, 0, 1, 0, 20) && !answer(0, 0x30, 0, 1, 0, 28) && !answer(0, 0x30, 0, 1, 0, 0) && !answer(0, 0x30, 0, 1, 0, 24, 1) &&
          !answer(0, 0x30, 0, 1, 0, 24, 32778, 3) && !answer(TBF_FIELDS, 0x30, 0, 1) && k[TBAT_OTHER] == 6);
    CHECK(!k[TBAT_ANS] && !k[TBAT_VALID] && !k[TBAT_ERR]);
    // No row is cut (BootLog.c has 240 bytes), with the widest numbers.
    for (unsigned i = 0; i < TBAT_WORDS; ++i) k[i] = 0x80000000u;
    k[TBAT_VALID] = 0xffffffffu;
    const int v = snprintf(row, sizeof row, THOR_BATT_V_FMT, THOR_BATT_V_ARGS(k)), u = snprintf(row, sizeof row, THOR_BATT_U_FMT, THOR_BATT_U_ARGS(k));
    const int x = snprintf(row, sizeof row, THOR_BATT_X_FMT, THOR_BATT_X_ARGS(k));
    const int p = snprintf(row, sizeof row, THOR_BATT_P_FMT, THOR_BATT_P_ARGS(k));
    CHECK(v < 240 && u < 240 && x < 240 && p < 240);
    printf("rows: v1 %d, u %d, x %d, p %d characters at the widest\n", v, u, x, p);
    printf("%s: %u checks, %u failures\n", gFailures ? "FAIL" : "PASS", gChecks, gFailures);
    return gFailures != 0;
}
