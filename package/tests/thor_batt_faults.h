// SPDX-License-Identifier: BSD-2-Clause-Patent
// A battery that is known, and an ADSP that answers badly, within the fault model of batt153/BRIEF-rules3.md: any timeouts and errors, each
// property by itself; answers up to 90 s late; channel restarts with up to 5 passes of defaults; one wrong value in any 10 passes.
// wrongTold() compares one notification with the truth; BattRecord knows from the messages alone when two passes agreed. Used by thor_adsp_start_host.cpp; nothing in here comes from ThorBattPub.h.
#ifndef THOR_BATT_FAULTS_H
#define THOR_BATT_FAULTS_H
#include <stdint.h>
#include <vector>
#include "ThorBatt.h"
struct BattTruth {
    struct At {uint64_t ms; int32_t ext, soc;};
    std::vector<At> past;
    void set(uint64_t ms, int32_t ext, int32_t soc) {if (past.empty() || past.back().ext != ext || past.back().soc != soc) past.push_back({ms, ext, soc});}
    template <typename F> bool within(uint64_t ms, uint64_t span, F f) const {   // f held at some moment of the span before ms
        for (size_t i = past.size(); i--;) {
            if (past[i].ms <= ms && f(past[i])) return true;
            if (past[i].ms + span <= ms) break;   // true since before the span: nothing older counts
        }
        return false;
    }
    // 0, or what is wrong with this external power and this percentage: 1 power, 2 charge more than 3 points off, 3 powerd's final warning without cause
    int wrongTold(uint64_t ms, int32_t ext, int32_t percent, uint64_t span) const {
        if (!within(ms, span, [=](const At &x) {return x.ext == ext;})) return 1;
        if (!within(ms, span, [=](const At &x) {return percent * 100 - x.soc <= 300 && x.soc - percent * 100 <= 300;})) return 2;
        return percent <= 2 && !within(ms, span, [](const At &x) {return x.soc < 250;}) ? 3 : 0;
    }
    // Both at the same moment of the span; wrongTold() looks at each by itself.
    bool together(uint64_t ms, int32_t ext, int32_t percent, uint64_t span) const {
        return within(ms, span, [=](const At &x) {return x.ext == ext && percent * 100 - x.soc <= 300 && x.soc - percent * 100 <= 300;});
    }
};
// The simulator's own record: questions as the client sent them, answers as they were handed to it, channel starts. The rules are those of BRIEF-rules3.md, written
// out again. An answer that took 2000 ms or more is too late here as it is for the client.
struct BattRecord {
    static constexpr unsigned kBroken = 99;
    struct Pass {int32_t v[TBF_FIELDS]; uint64_t from;};
    Pass now = {}, before = {};
    uint64_t requests = 0, askedMs = 0;
    unsigned at = kBroken, have = kBroken;   // the field asked for; answers of this pass that are good, or kBroken
    bool settled = false, pair = false;      // a whole pass since the channel came up; before holds one that counts
    std::vector<uint64_t> agreed;            // ends of the passes that agreed with the one before
    struct Valid {uint64_t first, second; bool doubt;};
    std::vector<Valid> valid;                // start and end of each whole pass that says something: not the first of a start, not the defaults
    uint32_t late = 0;                       // a bit per field whose latest question was not answered in time
    bool replyDue = false, doubt = false;    // doubt: an answer of this pass followed such a question; thor-batt=1 does not use it, it may be the old one
    uint64_t asked(uint32_t opcode, uint32_t property, uint64_t ms) {
        if (replyDue && at < TBF_FIELDS) late |= 1u << at;
        replyDue = true;
        at = kBroken;
        for (unsigned i = 0; i < TBF_FIELDS; ++i) if (thor_batt_field(i).opcode == opcode && thor_batt_field(i).property == property) at = i;
        if (!at) {have = 0; now.from = ms; doubt = false;}
        else if (at != have) have = kBroken;
        askedMs = ms;
        return ++requests;
    }
    void restarted() {have = kBroken; settled = pair = false;}
    void replied(uint64_t request, uint64_t ms, int32_t value, uint32_t result) {
        if (request == requests && ms - askedMs < 2000 && at < TBF_FIELDS) {replyDue = false; doubt = doubt || (late >> at & 1u); late &= ~(1u << at);}
        if (request != requests || have == kBroken || at != have || ms - askedMs >= 2000 || result) return;
        const struct thor_batt_field lim = thor_batt_field(at);
        if (value < lim.least || value > lim.most) return;
        now.v[have++] = value;
        if (have == TBF_FIELDS) whole(ms);
    }
    static double raw(const Pass &p) {return 100.0 * p.v[TBF_CHARGE] / p.v[TBF_FULL];}
    static bool low(const Pass &p) {return p.v[TBF_CAPACITY] < 250 && raw(p) < 2.5 + 1e-9;}
    void whole(uint64_t ms) {
        if (!settled) {settled = true; return;}
        if (now.v[TBF_FULL] == 3500000 && now.v[TBF_CHARGE] == 3497000 && !now.v[TBF_CYCLES]) return;
        valid.push_back({now.from, ms, doubt});
        const double off = now.v[TBF_CAPACITY] / 100.0 - raw(now);
        if (now.v[TBF_PRESENT] != 1 || off > 3 + 1e-9 || off < -3 - 1e-9) return;
        const int32_t d = now.v[TBF_CAPACITY] - before.v[TBF_CAPACITY];
        if (pair && now.v[TBF_USB_ONLINE] == before.v[TBF_USB_ONLINE] && d <= 200 && d >= -200 && ms - before.from <= 90000 &&
            (now.v[TBF_CAPACITY] >= 250 || (low(now) && low(before)))) agreed.push_back(ms);
        before = now;
        pair = true;
    }
    // A state told at from and standing until to: 0, or the first moment at which no passes had agreed for 150 s. Needs no question after that.
    uint64_t tooLong(uint64_t from, uint64_t to) const {
        uint64_t limit = 0;
        for (size_t i = 0; i <= agreed.size(); ++i) {
            const uint64_t next = i < agreed.size() && agreed[i] < to ? agreed[i] : to, first = limit > from ? limit : from;
            if (first < next) return first;
            if (i < agreed.size()) limit = agreed[i] + 150000;
        }
        return 0;
    }
};
struct BattFaults {
    enum {kValue, kError, kTimeout, kLate};
    struct Reply {int kind; int32_t value; uint32_t ms;};
    BattTruth truth;
    uint64_t state, askMs, faultMs, stepMs;   // the latest question, the latest fault, the latest step of the truth
    uint32_t pass, wildPass, defaultsTo;   // defaults are answered in passes before defaultsTo
    unsigned quiet, calmFrom, rate[TBF_FIELDS][3], skip[TBF_FIELDS], wilds, restarts, steps;
    int32_t value[TBF_FIELDS];
    bool restart;                          // the channel is to come up again before this answer
    uint32_t roll(uint32_t n) {state ^= state << 13; state ^= state >> 7; state ^= state << 17; return (uint32_t)((state >> 20) % n);}
    void begin(uint32_t seed) {
        static const int32_t real[TBF_FIELDS] = {1, 1, 4, 0, 4417000, 489000, 4680000, 3700, 0, 3, 5938000, 6189000, 1, 4708000, 2384000, 3000000, 1, 6};
        static const unsigned rates[] = {1, 3, 10, 30};
        *this = BattFaults();
        state = seed * 0x9e3779b97f4a7c15ull | 1u;
        for (unsigned i = 0; i < 8; ++i) roll(2);
        for (unsigned i = 0; i < TBF_FIELDS; ++i) {
            value[i] = real[i];
            for (unsigned &x : rate[i]) x = roll(8) ? 0 : rates[roll(4)];
            skip[i] = roll(12) ? 0 : 2 + roll(6);   // also missing in every other pass, or every third, each property in its own phase
        }
        quiet = seed % 4 ? 9 : 0;   // passes without faults: most runs reach the first publication
        calmFrom = seed % 3 ? ~0u : 15 + roll(10);   // nothing goes wrong any more: what is told then has to be right, and there
        defaultsTo = 1 + roll(5);
        wilds = roll(2) * 25; restarts = roll(2) * 400; steps = roll(2) ? 90 : 900;
        pass = ~0u;
        value[TBF_CAPACITY] = 2200 + (int32_t)roll(7800);
        wildPass = 0;
    }
    void raw() {   // CHARGE as the gauge has it: up to 1.5 points off
        const int64_t c = (int64_t)value[TBF_CAPACITY] + (int32_t)roll(301) - 150;
        value[TBF_CHARGE] = (int32_t)((c < 0 ? 0 : c) * value[TBF_FULL] / 10000);
    }
    Reply ask(unsigned f, uint32_t nowPass, uint64_t ms) {
        static const int32_t start[TBF_FIELDS] = {2, 1, 1, 9994, 4317000, -1470000, 2000000, 3700, 3497000, 0, 5938000, 3500000, 0, 5194000, 356000, 100000, 0, 0};
        const bool first = nowPass != pass;
        pass = nowPass;
        restart = false;
        const bool calm = pass < quiet || pass >= calmFrom;
        if (!askMs) askMs = ms;
        if (!calm && !roll(steps)) {   // the truth moves at any moment, also inside a pass or while nothing is asked
            const uint32_t what = roll(5);   // 4: both at once
            if (what < 2 || what == 4) value[TBF_USB_ONLINE] ^= 1;
            if (what >= 2) value[TBF_CAPACITY] = (int32_t)roll(what == 2 ? 500 : 10001);
            stepMs = askMs + roll((uint32_t)(ms - askMs) + 1u);
            truth.set(stepMs, value[TBF_USB_ONLINE], value[TBF_CAPACITY]);
        }
        askMs = ms;
        if (first) {
            int32_t &soc = value[TBF_CAPACITY];
            soc += (value[TBF_USB_ONLINE] ? 1 : -1) * (int32_t)roll(20);
            soc = soc < 0 ? 0 : soc > 10000 ? 10000 : soc;
        }
        if (f == TBF_CAPACITY) raw();
        value[TBF_STATUS] = value[TBF_USB_ONLINE] ? 1 : 2;
        value[TBF_CURRENT] = value[TBF_USB_ONLINE] ? 489000 : -912000;
        truth.set(ms, value[TBF_USB_ONLINE], value[TBF_CAPACITY]);
        if (!calm && restarts && !roll(restarts)) {restart = true; defaultsTo = pass + 1u + roll(6); faultMs = ms;}
        Reply r = {kValue, pass < defaultsTo ? start[f] : value[f], roll(3) ? 0 : roll(200)};
        if (pass < defaultsTo) faultMs = ms;
        if (calm) return r;
        if ((skip[f] && (pass + f) % skip[f] == 0) || roll(100) < rate[f][0]) r.kind = roll(2) ? kTimeout : kError;
        else if (roll(100) < rate[f][1]) r.kind = kError;
        else if (roll(100) < rate[f][2]) {
            r.kind = kLate;
            const uint32_t passes = 1 + roll(3);   // into the same question of a later pass, or any time
            r.ms = roll(2) ? 30000 * passes + (passes == 3 ? 2000 : 50 * roll(40)) : 2001 + roll(90000);
        } else if (wilds && pass >= wildPass && !roll(wilds)) {
            static const int32_t bad[] = {0, 100, 200, 249, 5000, 10000};
            const struct thor_batt_field lim = thor_batt_field(f);
            const int32_t was = r.value;
            if (f == TBF_USB_ONLINE || f == TBF_PRESENT) r.value = !r.value;
            else if (f == TBF_CAPACITY) r.value = roll(2) ? bad[roll(6)] : (int32_t)roll(10001);
            else r.value = lim.least + (int32_t)roll((uint32_t)(lim.most - lim.least) + 1u);
            if (r.value != was) {wildPass = pass + 10; faultMs = ms;}
        }
        if (r.kind != kValue) faultMs = ms + (r.kind == kLate ? r.ms : 0);
        return r;
    }
};
#endif
