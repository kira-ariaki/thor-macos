// SPDX-License-Identifier: BSD-2-Clause-Patent
// Tests of ThorLowBat.h, part of ThorBattTests.cpp (gate5.sh builds that one). The limits are written out here, not taken from the header.
#include <algorithm>
#include <string>
#include "ThorLowBat.h"
struct Low {
    thor_lowbat s = {};
    uint64_t now = 200000;
    uint32_t ups = 1;
    Low() {pass(kReal);}
    int pass(const thor_batt_pass &p) {now += 10000; return thor_lowbat_step(&s, &p, ups, now);}
    int look(const thor_batt_pass *p, uint32_t took = 1000) {now += 5000; return thor_lowbat_look_step(&s, p, now - took, now);}
    void five(const thor_batt_pass &p) {CHECK(pass(p) == -1); for (int i = 0; i < 4; ++i) CHECK(look(&p) == 1); CHECK(look(&p) == 2 && s.looks == 5 && !s.done);}   // up to the row
    void end(const thor_batt_pass &p) {five(p); CHECK(look(&p) == 1 && s.looks == 6 && !s.done); CHECK(look(&p, 15000) == 3 && s.looks == 7 && s.done);}   // and the two after it
};
static thor_batt_pass battery(int32_t soc, int32_t raw, int32_t mv, int32_t usb, int32_t ma) {
    return with(with(with(charge(soc, raw), TBF_VOLTAGE, mv * 1000), TBF_USB_ONLINE, usb), TBF_CURRENT, ma * 1000);
}
static void lowBattery() {
    const thor_batt_pass low = battery(300, 300, 3550, 0, -900), high = battery(6000, 6000, 3800, 0, -900), plugged = battery(300, 300, 3550, 1, 500), zero = battery(0, 300, 3800, 0, -900);
    const struct {thor_batt_pass p; int why;} each[] = {
        {high, 0}, {low, 1}, {battery(500, 800, 3600, 0, -900), 1}, {battery(501, 500, 3600, 0, -900), 0}, {battery(500, 801, 3600, 0, -900), 0},
        {battery(6000, 6000, 3400, 0, -900), 2}, {battery(6000, 6000, 3401, 0, -900), 0}, {battery(300, 300, 3400, 0, -900), 2}, {battery(6000, 6000, 3300, 0, 0), 2},
        {battery(6000, 6000, 3400, 1, -1), 3}, {battery(6000, 6000, 3401, 1, -1500), 0}, {battery(6000, 6000, 3300, 1, 0), 0}, {battery(100, 100, 3300, 1, 900), 0},
        {battery(300, 300, 3700, 1, -900), 0}, {plugged, 0}, {zero, -1}, {battery(0, 0, 3501, 0, -900), -1}, {battery(0, 0, 3500, 0, -900), 1}, {battery(0, 0, 3300, 0, -900), 2},
        {battery(0, 0, 3800, 1, 500), 0},   // empty and on the charger: that is no bad read
        {battery(6000, 6000, 2499, 0, -900), -1}, {battery(6000, 6000, 2500, 0, -900), 2}, {battery(300, 300, 2400, 1, 500), 0}, {with(low, TBF_PRESENT, 0), -1}, {with(plugged, TBF_PRESENT, 0), -1}};
    for (const auto &x : each) CHECK(thor_lowbat_judge(&x.p) == x.why);
    {   // a low pass, five looks, the row, two more; once
        Low t; t.end(low); CHECK(t.s.checks == 1 && t.s.passes == 2);
        CHECK(!t.pass(low) && !t.pass(low) && t.s.passes == 2 && t.look(&low) == 0);
    }
    {   // each look by itself ends it, whatever is wrong with it, and nothing of before counts then
        const thor_batt_pass none[] = {high, plugged, zero, with(low, TBF_VOLTAGE, 2400000)};
        for (int at = 1; at <= 7; ++at) for (int n = 0; n < 6; ++n) {
            Low t;
            if (at >= 6) {t.five(low); if (at == 7) CHECK(t.look(&low) == 1);} else {CHECK(t.pass(low) == -1); for (int i = 1; i < at; ++i) CHECK(t.look(&low) == 1);}
            CHECK(t.look(n < 4 ? &none[n] : n == 4 ? nullptr : &low, n == 5 ? 15001 : 1000) == 0 && !t.s.looks && (int)t.s.ended == at && !t.s.done);
            CHECK(t.s.why == (n < 2 ? 0 : n < 4 ? -1 : -2));
            t.end(low); CHECK(t.s.checks == 2);
        }
    }
    {   // passes that start no check; the time of the next one
        Low t; CHECK(!t.pass(high) && !t.pass(kFirst) && t.s.why == -1 && !t.pass(zero) && !t.pass(with(low, TBF_PRESENT, 0)) && !t.pass(battery(500, 801, 3401, 1, 900)) && !t.s.checks);
        CHECK(!t.pass(with(kFirst, TBF_VOLTAGE, 3300000)));                    // the defaults, low by their voltage
        ++t.ups; CHECK(!t.pass(low) && t.s.why == -1 && t.pass(low) == -1);    // the first one of a channel start
        thor_lowbat s = {}; CHECK(!thor_lowbat_step(&s, &low, 1, 1000) && !s.checks);
        const thor_batt_pass mixed[] = {plugged, battery(300, 300, 3300, 1, 900), battery(300, 300, 3500, 1, -900), battery(6000, 6000, 3400, 1, 900)};
        for (const thor_batt_pass &p : mixed) {
            Low u; int least = 99999, most = 0, before = 0;
            for (int n = 0; n < 100; ++n) {const int ms = u.pass(p); CHECK(ms != before); before = ms; least = std::min(least, ms); most = std::max(most, ms);}
            CHECK(least == 10000 && most > 12500 && most <= 13000 && !u.s.checks);
        }
    }
    {   // the fake: the decision only, from its second on, looks too, not for a pass without verdict
        Low t; t.s.fake_s = 300; const thor_batt_pass real = kReal;
        t.now = 289999; CHECK(!t.pass(real) && t.s.last.value[TBF_CAPACITY] == 10000 && !t.s.faked);
        t.now = 290000; CHECK(t.pass(real) == -1 && t.s.why == 2 && t.s.last.value[TBF_CAPACITY] == 300 && t.s.last.value[TBF_VOLTAGE] == 3300000 && !t.s.last.value[TBF_USB_ONLINE] && t.s.last.value[TBF_CHARGE] == 185670);
        CHECK(t.s.faked && real.value[TBF_CAPACITY] == 10000 && !t.pass(kFirst) && t.s.why == -1); t.end(real);
        Low u; u.now = 1ull << 40; CHECK(!u.pass(real) && u.s.why == 0 && !u.s.faked && u.s.last.value[TBF_VOLTAGE] == 4417000);
    }
    const struct {uint64_t level; int batt, want;} policy[] = {{0, 0, 0}, {0, 2, 0}, {1, 1, 3}, {1, 2, 1}, {2, 2, 2}, {2, 1, 3}, {3, 2, 3}, {4, 2, 3}, {1, 0, 3}, {2, 0, 3}, {1, 3, 3}, {2, 3, 3}, {4294967298ull, 2, 3}, {0x6e6f, 2, 3}};
    for (const auto &x : policy) CHECK(thor_lowbat_policy(x.level, x.batt) == x.want);
    {   // the slot has the row: both lines whole, of the end of the looks, with that number
        const auto has = [](const char *text, uint32_t seq) {return thor_lowbat_log_has(text, strlen(text), seq);};
#define V3 "[thor lowbat] v1 st=3 m=2 fake=0\n"
        CHECK(has("# 7\n[a] b\n" V3 "[thor lowbat] x p=4 rv=0 lg=13/12 fk=0 end\n[z] 1\n", 13));
        const char *const no[] = {"", "[a] b\n", V3, "[thor lowbat] x p=4 lg=13/12 fk=0 end\n", "[thor lowbat] v1 st=2 m=2\n[thor lowbat] x p=4 lg=13/12 fk=0 end\n", "[thor lowbat] v1 st=31 m=2\n[thor lowbat] x p=4 lg=13/12 end\n",
                                  V3 "[thor lowbat] x p=4 lg=13/12 fk=0 end", V3 "[thor lowbat] x p=4 lg=13 end\n", V3 "[thor lowbat] x p=4 lg=1\n3/12 end\n", V3 "[thor lowbat] x p=4 lg=12/12 fk=0 end\n", V3 "[thor lowbat] x p=4 lg=132/12 fk=0 end\n", V3 "[thor lowbat] y lg=13/12 fk=0 end\n"};
        for (const char *text : no) CHECK(!has(text, 13));
        CHECK(!has(V3 "[thor lowbat] x p=4 lg=0/0 fk=0 end\n", 0));
    }
    {   // words and rows; every cut of BootLog.c's put(), which still ends the line, is seen
        volatile uint32_t w[TLOW_WORDS] = {};
        char row[400], x[400];
        Low t; t.five(battery(312, 355, 3421, 0, -912)); t.s.ended = 4;
        w[TLOW_STATE] = 3; w[TLOW_SEQ] = 13; w[TLOW_LOGGED] = 12; w[TLOW_MODE] = 2; w[TLOW_FAKE] = 7; w[TLOW_OFF_AT] = 234; thor_lowbat_words(w, &t.s, t.now);
        snprintf(row, sizeof row, THOR_LOWBAT_V_FMT, THOR_LOWBAT_V_ARGS(w));
        CHECK(!strcmp(row, "[thor lowbat] v1 st=3 m=2 fake=0 n=5 why=1 pct=312 raw=355 mv=3421 ma=-912 usb=0 up=245"));
        snprintf(x, sizeof x, THOR_LOWBAT_X_FMT, THOR_LOWBAT_X_ARGS(w));
        CHECK(!strcmp(x, "[thor lowbat] x p=2 chk=1/4 lg=13/12 fk=7 off=234 rc=0 fb=0/0 end"));
        const std::string all = std::string(row) + "\n" + x;
        for (size_t n = 0; n <= all.size(); ++n) {const std::string slot = all.substr(0, n) + "\n"; CHECK(thor_lowbat_log_has(slot.data(), slot.size(), 13) == (n == all.size()) && !thor_lowbat_log_has(all.data(), n, 13));}
        t.s.faked = 1; t.s.last = high; thor_lowbat_words(w, &t.s, t.now); CHECK(w[TLOW_MV] == 3800 && w[TLOW_FAKED] == 1);
        thor_lowbat_log_end(w, 0); CHECK(w[TLOW_LOGGED] == 12 && thor_lowbat_log_begin(w) == 13); thor_lowbat_log_end(w, 13); CHECK(w[TLOW_LOGGED] == 13);
        for (unsigned i = 0; i < TLOW_WORDS; ++i) w[i] = 0x80000000u;
        const int v = snprintf(row, sizeof row, THOR_LOWBAT_V_FMT, THOR_LOWBAT_V_ARGS(w)), l = snprintf(x, sizeof x, THOR_LOWBAT_X_FMT, THOR_LOWBAT_X_ARGS(w));
        CHECK(v < 240 && l < 240);
        printf("low battery rows: v1 %d, x %d characters at the widest\n", v, l);
    }
}
