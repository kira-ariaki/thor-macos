// SPDX-License-Identifier: BSD-2-Clause-Patent
// A battery that runs down and is plugged in now and then, read through the faults of thor_batt_faults.h, and the judge of the power-off
// (thor-lowbat). The truth and the limits are written out here; nothing comes from ThorLowBat.h. Used by thor_adsp_start_host.cpp.
#ifndef THOR_LOWBAT_FAULTS_H
#define THOR_LOWBAT_FAULTS_H
#include "thor_batt_faults.h"
struct LowTruth {
    struct At {uint64_t ms; int32_t soc, mv, usb, ma;};
    std::vector<At> past;   // one a second
    uint64_t state = 1;
    double soc = 0, rate = 0;   // 1/100 %; the same per second and A
    int32_t ma = 0, usb = 0, supply = 0;
    uint32_t change = 0;    // s to the next change of load or charger
    uint32_t roll(uint32_t n) {state ^= state << 13; state ^= state >> 7; state ^= state << 17; return (uint32_t)((state >> 20) % n);}
    void begin(uint32_t seed) {
        *this = LowTruth(); state = seed * 0xd1342543de82ef95ull | 1u;
        for (unsigned i = 0; i < 8; ++i) roll(2);
        soc = roll(3) ? roll(2500) : roll(10001); rate = 0.2 + 0.1 * roll(12);
    }
    static int32_t open(double soc) {   // mV without load
        static const double at[][2] = {{0, 3250}, {300, 3420}, {500, 3520}, {1000, 3640}, {5000, 3850}, {10000, 4380}};
        for (unsigned i = 1; i < 6; ++i) if (soc <= at[i][0]) return (int32_t)(at[i - 1][1] + (soc - at[i - 1][0]) * (at[i][1] - at[i - 1][1]) / (at[i][0] - at[i - 1][0]));
        return 4380;
    }
    const At &to(uint64_t ms) {
        while (past.empty() || past.back().ms + 1000 <= ms) {
            if (!change--) {
                change = 20 + roll(roll(2) ? 60 : 900);
                usb = !roll(3); supply = 500 + (int32_t)roll(2500);
                ma = -200 - (int32_t)roll(roll(4) ? 1500 : 4500);
                if (usb) ma += supply;
                if (ma == -1470 || ma == 1470) ++ma;   // the default of a firmware start; the test takes it for one
            }
            soc += rate * ma / 1000; soc = soc < 0 ? 0 : soc > 10000 ? 10000 : soc;
            past.push_back({past.empty() ? ms : past.back().ms + 1000, (int32_t)soc, open(soc) + ma * 70 / 1000, usb, ma});
        }
        return past.back();
    }
    // Low by the brief. The simulated gauge gives charge, voltage and current as they are; CHARGE is up to 1.5 points off, within the 8 %.
    static bool low(const At &x) {return x.usb ? x.ma < 0 && x.mv <= 3400 : x.soc <= 500 || x.mv <= 3400;}
    // What the truth was at ms: since when it had been low (from), or for how long it had not been (ago; ~0: never low).
    struct Then {bool low, ever; uint64_t from, ago;};
    Then at(uint64_t ms) const {
        Then r = {false, false, 0, ~0ull};
        uint64_t last = 0;
        for (const At &x : past) {
            if (x.ms > ms) break;
            if (low(x)) {if (!r.low) r.from = x.ms; r.low = r.ever = true;}
            else {if (r.low) last = x.ms; r.low = false;}
        }
        if (r.low) r.ago = 0; else if (r.ever) r.ago = ms - last;
        return r;
    }
};
// Times in which every pass comes: broken(from, to) says when not. A wrong value is no break, the board has to go off in spite of it.
struct LowJudge {
    std::vector<std::pair<uint64_t, uint64_t>> breaks;
    unsigned looked = 0;
    void broken(uint64_t from, uint64_t to) {breaks.push_back({from, to});}
    // The first moment at which the truth had been low for limit ms with every pass coming, and no power-off up to then; 0: none.
    bool calm(uint64_t from, uint64_t to) const {for (const auto &x : breaks) if (x.first <= to && x.second >= from) return false; return true;}
    uint64_t missing(const LowTruth &t, uint64_t off, uint64_t limit) {
        uint64_t since = 0;
        size_t next = 0;
        std::sort(breaks.begin(), breaks.end());
        uint64_t until = 0;   // of the breaks that began
        for (const LowTruth::At &x : t.past) {
            while (next < breaks.size() && breaks[next].first <= x.ms) {until = std::max(until, breaks[next].second); ++next;}
            if (!LowTruth::low(x) || x.ms <= until) {since = 0; continue;}
            if (!since) since = x.ms;
            if (off && off <= x.ms) {++looked; return 0;}
            if (x.ms - since >= limit) {++looked; return x.ms;}
        }
        return 0;
    }
};
#endif
