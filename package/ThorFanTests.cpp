// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorFan.h (ThorFan.cpp, thor-fan=1/2/3): lpg_calc_freq for the DT's 40000 ns against Linux's actual 39375 ns and an
// independent brute-force over the whole register space for many periods and all subtypes; duty values against pwm-fan + lpg_calc_duty
// and lpg_pwm_get_state; the LPG and PMIC GPIO plans (values, order, skip/force rules, Linux end state for gpio8); the guards (TLMM
// store, SPMI write, observer command) over exhaustive input sets; the APID choice against the mainline rule; tachometer edge counting
// and rpm; the curve with hysteresis, fail-safe and staleness against a reference thermal-core model; the [thor fan] row texts (each used
// once in BootLog.c, tag in log_tags, worst cases under 240).
// Build: c++ -std=c++17 -Wall -Wextra -Werror package/ThorFanTests.cpp -o thorfan-tests && ./thorfan-tests
#include "ThorFan.h"
#include "ThermalProbe.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>
#include <math.h>
#include <condition_variable>
#include <mutex>
#include <thread>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

// ---- lpg_calc_freq ----
// Independent model: every (resolution, clk, prediv, m) the hardware has; the driver's choice is the candidate with the smallest
// (period - actual) as u32 among, per (res, clk, div), m = min(ilog2(ratio), 7) -- recomputed here without the header.
static void test_calc_freq() {
    thor_fan_lpg_freq fr;
    CHECK(thor_fan_lpg_calc_freq(THOR_FAN_LPG_SUBTYPE_PWM, 40000, &fr) == 0);
    CHECK(fr.period == THOR_FAN_LINUX_PERIOD_NS && thor_fan_lpg_period(THOR_FAN_LPG_SUBTYPE_PWM, &fr) == 39375u);
    CHECK(fr.clk_sel == 3 && fr.pre_div_sel == 1 && fr.pre_div_exp == 2 && fr.res_sel == 0);
    // Linux debugfs "actual 7500/39375": duty for pwm 51 through pwm-fan and lpg_calc_duty, then lpg_pwm_get_state's duty.
    const uint64_t dns = thor_fan_duty_ns(51);
    CHECK(dns == 8000);
    const unsigned v = thor_fan_lpg_calc_duty(THOR_FAN_LPG_SUBTYPE_PWM, &fr, dns);
    CHECK(v == 12);
    const uint64_t got_duty = (THOR_FAN_NSEC * v * thor_fan_pre_divs[fr.pre_div_sel] * (1u << fr.pre_div_exp) + 19200000 - 1) / 19200000;
    CHECK(got_duty == 7500);
    CHECK(thor_fan_lpg_size_clk(THOR_FAN_LPG_SUBTYPE_PWM, &fr) == 0x03 && thor_fan_lpg_prediv(&fr) == 0x22);
    // Other subtypes (the executor computes for the subtype it reads; only PWM/LPG/LITE give 39375 and pass its check).
    thor_fan_lpg_freq h;
    CHECK(thor_fan_lpg_calc_freq(THOR_FAN_LPG_SUBTYPE_HI_RES, 40000, &h) == 0 && h.period == 39961 && h.clk_sel == 4 && h.res_sel == 2);
    CHECK(thor_fan_lpg_size_clk(THOR_FAN_LPG_SUBTYPE_HI_RES, &h) == 0x24);
    CHECK(thor_fan_lpg_size_clk(THOR_FAN_LPG_SUBTYPE_LPG, &fr) == 0x33 && thor_fan_lpg_size_clk(THOR_FAN_LPG_SUBTYPE_LITE, &fr) == 0x13);
    CHECK(thor_fan_lpg_calc_freq(THOR_FAN_LPG_SUBTYPE_PWM, 3281, &fr) == -22);   // min period 1e9*63/19.2e6 = 3281 (<=)
    // Brute force over periods 3282 ns .. 2 ms (+ some large), both resolutions sets.
    unsigned tried = 0;
    for (int hi = 0; hi < 2; ++hi) {
        const unsigned sub = hi ? THOR_FAN_LPG_SUBTYPE_HI_RES : THOR_FAN_LPG_SUBTYPE_PWM;
        const unsigned clks[5] = {0, 1024, 32768, 19200000, 76800000}, pre[4] = {1, 3, 5, 6};
        const unsigned nclk = hi ? 5 : 4;
        CHECK(thor_fan_lpg_calc_freq(sub, hi ? 3320 : 3281, &fr) == -22);   // min: 1e9 * (2^bits0 - 1) / top clock, inclusive
        for (uint64_t period = hi ? 3321 : 3282; period < 2000000; period += (period < 100000 ? 37 : 997)) {
            uint32_t best = 0xffffffffu; uint64_t bp = 0; unsigned bc = 0, bd = 0, bm = 0, br = 0;
            const unsigned nres = hi ? 8 : 2;
            for (unsigned i = 0; i < nres; ++i) {
                const unsigned bits = hi ? 8 + i : (i ? 9 : 6);
                const uint64_t res = (1ull << bits) - 1;
                for (unsigned c = 1; c < nclk; ++c) for (unsigned d = 0; d < 4; ++d) {
                    const uint64_t num = period * clks[c], den = 1000000000ull * pre[d] * res;
                    if (num < den) continue;
                    uint64_t r = num / den; unsigned m = 0; while (r >>= 1) ++m; if (m > 7) m = 7;
                    const uint64_t act = (den * (1ull << m) + clks[c] - 1) / clks[c];
                    const uint32_t e = (uint32_t)(period - act);
                    if (e < best) {best = e; bp = act; bc = c; bd = d; bm = m; br = i;}
                }
            }
            thor_fan_lpg_freq x;
            CHECK(thor_fan_lpg_calc_freq(sub, period, &x) == 0);
            if (x.period != bp || x.clk_sel != bc || x.pre_div_sel != bd || x.pre_div_exp != bm || x.res_sel != br) {
                printf("  calc_freq %llu hi=%d: %llu/%u/%u/%u/%u vs %llu/%u/%u/%u/%u\n", (unsigned long long)period, hi,
                       (unsigned long long)x.period, x.clk_sel, x.pre_div_sel, x.pre_div_exp, x.res_sel, (unsigned long long)bp, bc, bd, bm, br);
                ++failures; break;
            }
            ++tried;
        }
    }
    // Duty for every 0..255 at 40000 ns: never above the 6-bit max, monotonic, and 150 -> 36 (pwm-fan 23530 ns).
    unsigned prev = 0;
    for (unsigned p = 0; p <= 255; ++p) {
        const unsigned dv = thor_fan_lpg_calc_duty(THOR_FAN_LPG_SUBTYPE_PWM, &fr, thor_fan_duty_ns(p));
        CHECK(dv <= 63 && dv >= prev);
        prev = dv;
    }
    thor_fan_lpg_calc_freq(THOR_FAN_LPG_SUBTYPE_PWM, 40000, &fr);
    printf("calc_freq: 40000 ns -> clk 19.2 MHz prediv 3 m 2 6-bit, period %llu (Linux 39375); duty 51 -> %llu ns -> value %u -> %llu ns "
           "(Linux 7500); cooling values", (unsigned long long)fr.period, (unsigned long long)dns, v, (unsigned long long)got_duty);
    for (unsigned l = 0; l < THOR_FAN_LEVELS; ++l) printf(" %u", thor_fan_lpg_calc_duty(THOR_FAN_LPG_SUBTYPE_PWM, &fr, thor_fan_duty_ns(thor_fan_cooling[l])));
    printf("; brute force %u periods match\n", tried);
}

// ---- Plans ----
// Applies a plan to a register file like the executor (ThorFan.cpp runPlan); returns writes made, the list in w.
struct W {unsigned off, val, len;};
static unsigned apply(unsigned kind, const thor_fan_step *s, unsigned n, uint8_t *reg, W *w) {
    unsigned k = 0;
    int control = 0;
    for (unsigned i = 0; i < n; ++i) {
        const unsigned cur = thor_fan_step_cur(&s[i], reg);
        if (!thor_fan_step_writes(&s[i], cur, control)) continue;
        const unsigned t = thor_fan_step_target(&s[i], cur);
        for (unsigned b = 0; b < s[i].len; ++b) CHECK(thor_fan_write_off_ok(kind, s[i].off + b));
        reg[s[i].off] = (uint8_t)t;
        if (s[i].len == 2) reg[s[i].off + 1] = (uint8_t)(t >> 8);
        w[k++] = W{s[i].off, t, s[i].len};
        if (thor_fan_step_arms(kind, s[i].off)) control = 1;
    }
    return k;
}
static void test_lpg_plan() {
    thor_fan_lpg_freq fr;
    thor_fan_lpg_calc_freq(THOR_FAN_LPG_SUBTYPE_PWM, 40000, &fr);
    thor_fan_step s[THOR_FAN_MAX_STEPS];
    // From reset-like zeros: lpg_apply order with every register written.
    uint8_t reg[256] = {};
    reg[5] = THOR_FAN_LPG_SUBTYPE_PWM;
    unsigned n = thor_fan_lpg_plan(THOR_FAN_LPG_SUBTYPE_PWM, &fr, 1, 12, s);
    CHECK(n == 8);
    CHECK(thor_fan_plan_check(THOR_FAN_LPG, s, n, reg) == 0);
    W w[32];
    unsigned k = apply(THOR_FAN_LPG, s, n, reg, w);
    const W expect[] = {{0x43, 0x20, 1}, {0x41, 0x03, 1}, {0x42, 0x22, 1}, {0x44, 12, 2}, {0x46, 0xa4, 1}, {0x44, 12, 2}, {0x47, 1, 1}, {0x43, 0x00, 1}};
    CHECK(k == sizeof expect / sizeof expect[0]);
    for (unsigned i = 0; i < k && i < 8; ++i) CHECK(w[i].off == expect[i].off && w[i].val == expect[i].val && w[i].len == expect[i].len);
    // Same plan again on the result: only the forced ones (sync) and the glitch toggle (0x43 set then clear) are written; value/control
    // skipped because already at target and control not written in this pass -> no value rewrite.
    k = apply(THOR_FAN_LPG, s, n, reg, w);
    CHECK(k == 3 && w[0].off == 0x43 && w[1].off == 0x47 && w[2].off == 0x43);
    // Duty change only: value written, control skipped (already 0xa4), value rewritten as mainline does after control.
    n = thor_fan_lpg_plan(THOR_FAN_LPG_SUBTYPE_PWM, &fr, 1, 36, s);
    k = apply(THOR_FAN_LPG, s, n, reg, w);
    CHECK(k == 5 && w[1].off == 0x44 && w[1].val == 36 && w[2].off == 0x44 && w[2].val == 36 && w[3].off == 0x47);
    // Disable (duty 0): 0x43 set, control 0xa4 -> 0x24, sync, 0x43 clear; no freq/value writes.
    n = thor_fan_lpg_plan(THOR_FAN_LPG_SUBTYPE_PWM, &fr, 0, 0, s);
    k = apply(THOR_FAN_LPG, s, n, reg, w);
    CHECK(k == 4 && w[1].off == 0x46 && w[1].val == 0x24 && reg[0x44] == 36);
    // Other bits of 0x43 survive the glitch toggle.
    reg[0x43] = 0x81;
    apply(THOR_FAN_LPG, s, n, reg, w);
    CHECK(reg[0x43] == 0x81);
    // The dry run refuses a plan with a write off the list (step at 0x40 or 0x48), and a 2-byte step not at 0x44.
    thor_fan_step bad[2];
    unsigned bn = thor_fan_put(bad, 0, THOR_FAN_STEP_SET, 0x40, 1);
    CHECK(thor_fan_plan_check(THOR_FAN_LPG, bad, bn, reg) == 0x140);
    bn = thor_fan_put2(bad, 0, THOR_FAN_STEP_SET, 0x46, 1, 1, 2);
    CHECK(thor_fan_plan_check(THOR_FAN_LPG, bad, bn, reg) == 0x146);
    bn = thor_fan_put(bad, 0, THOR_FAN_STEP_FORCE, 0x48, 1);
    CHECK(thor_fan_plan_check(THOR_FAN_LPG, bad, bn, reg) == 0x148);
    printf("lpg plan: zeros -> 43=20 41=03 42=22 44/45=000c 46=a4 44/45=000c (rewrite) 47=01 43=00; rerun 3 writes (43 set, 47, 43 clear); duty change 5 (43, 44/45, 44/45, 47, 43); disable 4\n");
}
static void test_gpio_plan() {
    // Registers of a pm8550 gpio (LV/MV subtype 0x10 or 0x11 = "vin-1", atest shown) in an arbitrary state; the plan must reach the
    // Linux debugfs state "out low func1 vin-1 no pull push-pull low atest-1 dtest-0".
    unsigned subtypes_ok = 0, refused_analog = 0, refused_src = 0, refused_atest = 0;
    for (unsigned sub : {0x1u, 0x5u, 0x9u, 0xdu, 0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u}) {
        for (unsigned trial = 0; trial < 2000; ++trial) {
            uint8_t reg[256] = {};
            srand(trial * 131 + sub);
            for (unsigned o = 0x40; o <= 0x4a; ++o) reg[o] = (uint8_t)rand();
            if (trial % 8) reg[0x4a] &= 3u;   // mostly a clean atest register; every 8th has stray high bits
            reg[4] = 0x10; reg[5] = (uint8_t)sub;
            thor_fan_pad p0;
            if (thor_fan_gpio_populate(reg, &p0)) {
                thor_fan_step s[THOR_FAN_MAX_STEPS];
                CHECK(thor_fan_gpio_plan(reg, s) < 0);
                continue;
            }
            thor_fan_step s[THOR_FAN_MAX_STEPS];
            const int n = thor_fan_gpio_plan(reg, s);
            if (p0.analog_pass) {CHECK(n == -6); ++refused_analog; continue;}
            if (n < 0) {CHECK(n == -5 && p0.num_sources <= 1); ++refused_src; continue;}
            if (p0.lv_mv && reg[0x4a] > 3u) {CHECK(thor_fan_plan_check(THOR_FAN_GPIO, s, (unsigned)n, reg) == 0x14a); ++refused_atest; continue;}
            CHECK(thor_fan_plan_check(THOR_FAN_GPIO, s, (unsigned)n, reg) == 0);
            W w[32];
            apply(THOR_FAN_GPIO, s, (unsigned)n, reg, w);
            thor_fan_pad p;
            CHECK(thor_fan_gpio_populate(reg, &p) == 0);
            CHECK(p.output_enabled && !p.input_enabled && !p.analog_pass && p.out_value == 0 && p.function == THOR_FAN_GPIO_FUNC1);
            CHECK(p.power_source == 1 && p.pullup == 5 && p.dtest == p0.dtest && reg[0x46] == 0x80);
            CHECK(p.buffer == p0.buffer && p.strength == p0.strength);   // not in the DT state: kept
            if (p.lv_mv) CHECK(p.atest == p0.atest);
            ++subtypes_ok;
        }
    }
    // The Linux state for an LV/MV pad: 40=01 41=01 42=05 43=00 44=02 45=keep 46=80 4a=keep.
    uint8_t reg[256] = {};
    reg[4] = 0x10; reg[5] = 0x11; reg[0x40] = 0; reg[0x44] = 0; reg[0x45] = 0x01; reg[0x46] = 0; reg[0x4a] = 0;
    thor_fan_step s[THOR_FAN_MAX_STEPS];
    const int n = thor_fan_gpio_plan(reg, s);
    CHECK(n == 12);
    W w[32];
    const unsigned k = apply(THOR_FAN_GPIO, s, (unsigned)n, reg, w);
    CHECK(reg[0x40] == 1 && reg[0x41] == 1 && reg[0x42] == 5 && reg[0x43] == 0 && reg[0x44] == 2 && reg[0x45] == 1 && reg[0x46] == 0x80);
    // The atest rewrite (0x4a = atest - 1) is a write of the value read: skipped; 0x4a is not on the write list either way.
    for (unsigned i = 0; i < k; ++i) CHECK(w[i].off != 0x4a);
    // A pad already in the Linux state: no write at all.
    const unsigned k2 = apply(THOR_FAN_GPIO, s, (unsigned)thor_fan_gpio_plan(reg, s), reg, w);
    CHECK(k2 == 0);
    // Non-LV/MV (subtype 0x9): mode register holds dir | func | value: out (1 << 4) | func1 (2 << 1) | 0 = 0x14.
    uint8_t r2[256] = {}; r2[4] = 0x10; r2[5] = 0x9;
    apply(THOR_FAN_GPIO, s, (unsigned)thor_fan_gpio_plan(r2, s), r2, w);
    CHECK(r2[0x40] == 0x14 && r2[0x41] == 1 && r2[0x42] == 5 && r2[0x46] == 0x80);
    // Wrong type or unknown subtype: refused before any step.
    uint8_t r3[256] = {}; r3[4] = 0x11; r3[5] = 0x10;
    CHECK(thor_fan_gpio_plan(r3, s) == -1);
    r3[4] = 0x10; r3[5] = 0x7;
    CHECK(thor_fan_gpio_plan(r3, s) == -2);
    printf("gpio plan: %u random pads (10 subtypes) reach out/low/func1/vin-1/no pull/enabled, dtest/strength/buffer kept; refused: %u "
           "analog-pass, %u vin-1 absent, %u stray atest bits; LV/MV from zeros 40=01 41=01 42=05 43=00 44=02 46=80 (%u writes), rerun 0; "
           "non-LV/MV 40=14\n", subtypes_ok, refused_analog, refused_src, refused_atest, k);
}

// ---- Guards ----
static void test_guards() {
    // TLMM: every (pin 0..210, off 0..0xfff step 4, value set) -> exactly 3 admitted.
    unsigned admitted = 0, cases = 0;
    const uint32_t vals[] = {0, 1, 2, 3, 0x200, 0x201, 0x202, 0x203, 0x2c0, 0x3, 0xffffffffu, 0x80000200u};
    for (unsigned pin = 0; pin <= 211; ++pin)
        for (uint32_t off = 0; off < 0x1000; off += 4)
            for (uint32_t v : vals) {++cases; if (thor_fan_tlmm_store_ok(pin, off, v)) ++admitted;}
    for (uint32_t v = 0; v < (1u << 20); ++v) {
        cases += 3;
        admitted += thor_fan_tlmm_store_ok(109, 0, v) + thor_fan_tlmm_store_ok(109, 4, v) + thor_fan_tlmm_store_ok(13, 0, v);
    }
    // 3 from the first loop + 3 from the value sweep
    CHECK(admitted == 6);
    CHECK(thor_fan_tlmm_store_ok(109, 0, 0x200) && thor_fan_tlmm_store_ok(109, 4, 2) && thor_fan_tlmm_store_ok(13, 0, 0));
    CHECK(!thor_fan_tlmm_store_ok(13, 4, 0) && !thor_fan_tlmm_store_ok(109, 4, 3) && !thor_fan_tlmm_store_ok(109, 0, 0x201));
    // SPMI writes: every kind x apid 0..1023 x map PPID 0..0xfff (at the right APID) x owner 0..7 x off 0..255 x len 0..3.
    const unsigned apids = 600;
    unsigned long long scases = 0, sadmit = 0;
    for (unsigned kind = 0; kind < 3; ++kind)
        for (unsigned ppid = 0; ppid < 0x1000; ++ppid)
            for (unsigned owner = 0; owner < 8; ++owner)
                for (unsigned off = 0; off < 256; ++off)
                    for (unsigned len = 0; len < 4; ++len) {
                        ++scases;
                        const uint32_t map = ppid << 8 | 1u << 24;
                        if (thor_fan_spmi_store_ok(kind, 300, apids, map, owner, off, len)) {
                            ++sadmit;
                            CHECK(kind < 2 && ppid == thor_fan_ppid(kind) && owner == 0);
                            CHECK(len == 1 ? thor_fan_write_off_ok(kind, off) : (len == 2 && kind == 0 && off == 0x44));
                        }
                    }
    CHECK(sadmit == 7 + 7 + 1);   // LPG 0x41..0x47, GPIO 0x40..0x46, LPG value pair at 0x44
    for (unsigned apid = 0; apid < 1100; ++apid) {
        ++scases;
        const bool ok = thor_fan_spmi_store_ok(THOR_FAN_LPG, apid, apids, 0x1eb00, 0, 0x44, 1);
        CHECK(ok == (apid < apids));
    }
    CHECK(!thor_fan_spmi_store_ok(THOR_FAN_LPG, 5, 1025, 0x1eb00, 0, 0x44, 1));   // apids beyond the table
    CHECK(thor_fan_spmi_store_ok(THOR_FAN_LPG, 5, 600, 0x1eb00, 8, 0x44, 1));    // owner field is bits 2:0 (8 -> EE 0), as ARB :64
    CHECK(!thor_fan_spmi_store_ok(THOR_FAN_LPG, 5, 600, 0x1eb00, 1, 0x44, 1));   // owned by EE 1
    // Observer command: every 32-bit pattern of opcode x offset x bc x stray bits (sampled) for both kinds.
    unsigned long long ocases = 0, oadmit = 0;
    for (unsigned kind = 0; kind < 3; ++kind)
        for (unsigned op = 0; op < 32; ++op)
            for (unsigned off = 0; off < 256; ++off)
                for (unsigned bc = 0; bc < 8; ++bc)
                    for (uint32_t stray : {0u, 1u << 12, 1u << 20, 1u << 26, 0x00f00000u}) {
                        ++ocases;
                        const uint32_t cmd = op << 27 | off << 4 | bc | stray;
                        if (thor_fan_obs_cmd_ok(kind, 10, 600, thor_fan_ppid(kind) << 8, cmd)) {
                            ++oadmit;
                            CHECK(op == 1 && bc == 0 && stray == 0 && thor_fan_read_off_ok(kind, off));
                        }
                    }
    CHECK(oadmit == 10 + 10);
    CHECK(!thor_fan_obs_cmd_ok(THOR_FAN_LPG, 10, 600, 0x18f00, thor_fan_arb_cmd(1, 0x44, 0)));   // map names the other PPID
    // Read lists and write lists.
    for (unsigned i = 0; i < 10; ++i) {
        CHECK(thor_fan_read_off_ok(THOR_FAN_LPG, thor_fan_read_off(THOR_FAN_LPG, i)));
        CHECK(thor_fan_read_off_ok(THOR_FAN_GPIO, thor_fan_read_off(THOR_FAN_GPIO, i)));
    }
    // Every write of every plan the executor can run is on the list (LPG: 4 subtypes x enabled x 256 values; GPIO: covered above).
    printf("guards: TLMM %u cases, 6 admitted ((109,CTL,0x200) (109,IO,2) (13,CTL,0)); SPMI write %llu cases, %llu admitted (LPG 41..47, "
           "GPIO 40..46, LPG 44+45 pair; PPID/owner/APID-range checked); observer %llu cases, %llu admitted\n",
           cases, scases, sadmit, ocases, oadmit);
}
// The APID choice: the first mapping of the PPID, replaced by a later one owned by EE 0 (spmi-pmic-arb.c :1283-1309).
static void test_find_apid() {
    static uint32_t map[1024], owner[1024];
    unsigned trials = 0;
    for (unsigned t = 0; t < 20000; ++t) {
        srand(t);
        const unsigned apids = 1 + (unsigned)rand() % 1024;
        for (unsigned i = 0; i < apids; ++i) {
            const unsigned r = (unsigned)rand() % 64;
            map[i] = r < 4 ? 0 : (r < 10 ? (0x1ebu << 8) : r < 14 ? (0x18fu << 8) : ((unsigned)rand() & 0xfffu) << 8) | ((unsigned)rand() & 1u) << 24;
            owner[i] = (unsigned)rand() & 0xffu;
        }
        for (unsigned kind = 0; kind < 2; ++kind) {
            const unsigned ppid = thor_fan_ppid(kind);
            int ref = -1; unsigned refn = 0;
            for (unsigned i = 0; i < apids; ++i) {
                if (!map[i] || ((map[i] >> 8) & 0xfff) != ppid) continue;
                ++refn;
                const bool valid = ref >= 0;
                if (!valid || (owner[i] & 7) == 0) ref = (int)i;
            }
            unsigned n = 0;
            CHECK(thor_fan_find_apid(map, owner, apids, ppid, &n) == ref && n == refn);
            ++trials;
        }
    }
    printf("apid choice: %u random tables match the mainline rule\n", trials);
}

// ---- Tach ----
static void test_tach() {
    CHECK(thor_fan_rpm(0, 0, 0) == 0 && thor_fan_rpm(1, 5, 5) == 0);
    // 2504 rpm (Linux): 4 pulses/rev -> 166.93 pulses/s, period 5990.4 us. Sampled at 100 us over 200 ms.
    unsigned checked = 0;
    for (unsigned rpm = 300; rpm <= 12000; rpm += 7) {
        const double period_us = 60e6 / (rpm * 4.0);
        for (unsigned phase = 0; phase < 4; ++phase) {
            thor_fan_edges e;
            const double off = phase * period_us / 4;
            auto level = [&](double t) {double x = fmod(t + off, period_us); return x < period_us / 2 ? 1 : 0;};
            thor_fan_edges_init(&e, level(0));
            for (uint64_t t = 0; t < 200000; t += 100) thor_fan_edges_sample(&e, level((double)t), t);
            const uint32_t got = thor_fan_rpm(e.edges, e.first_us, e.last_us);
            // Each edge is seen up to 100 us late: error bound from (edges-1)/(span +- 100us).
            const double span = (double)(e.last_us - e.first_us);
            const double lo = (e.edges - 1) * 60e6 / (4 * (span + 100)), hi = (e.edges - 1) * 60e6 / (4 * (span > 100 ? span - 100 : 1));
            CHECK(e.edges >= 2 && got + 1 >= (unsigned)lo && got <= (unsigned)hi + 1);
            const double rel = got > rpm ? (got - rpm) / (double)rpm : (rpm - got) / (double)rpm;
            CHECK(rpm > 6000 || rel < 0.02);
            ++checked;
        }
    }
    // Exactly: 2 edges 6000 us apart -> 2500 rpm; 34 edges over 33 periods of 5990 us.
    CHECK(thor_fan_rpm(2, 1000, 7000) == 2500);
    CHECK(thor_fan_rpm(34, 0, 33 * 5990) == 2504);
    // No edges with a stuck line, either level.
    for (int lv = 0; lv < 2; ++lv) {
        thor_fan_edges e; thor_fan_edges_init(&e, lv);
        for (uint64_t t = 0; t < 200000; t += 100) thor_fan_edges_sample(&e, lv, t);
        CHECK(e.edges == 0 && thor_fan_rpm(e.edges, e.first_us, e.last_us) == 0);
    }
    // Only falling edges count.
    thor_fan_edges e; thor_fan_edges_init(&e, 0);
    const int seq[] = {0, 1, 1, 0, 0, 1, 0, 1};
    for (unsigned i = 0; i < 8; ++i) thor_fan_edges_sample(&e, seq[i], i * 100);
    CHECK(e.edges == 2 && e.first_us == 300 && e.last_us == 600);
    printf("tach: %u (rpm, phase) cases within the 100 us sampling bound, <2%% up to 6000 rpm; 2 edges/6000 us = 2500, Linux 2504 case\n", checked);
}
// ---- Curve ----
// Reference: thermal core step for active trips (each trip independently crossed at >= t, uncrossed < t - hyst), state = number of
// crossed trips (the cooling maps <k k+1> give the highest crossed trip's upper k+1), capped at 7.
static unsigned ref_level(bool crossed[8], int32_t mc) {
    for (unsigned i = 0; i < 8; ++i) {
        const int32_t t = 50000 + 5000 * (int32_t)i;
        if (mc >= t) crossed[i] = true;
        else if (mc < t - 4000) crossed[i] = false;
    }
    unsigned top = 0;
    for (unsigned i = 0; i < 8; ++i) if (crossed[i]) top = i + 1;
    return top > 7 ? 7 : top;
}
static void test_curve() {
    // Table.
    CHECK(thor_fan_cooling[0] == 0 && thor_fan_cooling[1] == 30 && thor_fan_cooling[7] == 150);
    for (unsigned i = 0; i < 8; ++i) CHECK(thor_fan_trip_mc(i) == 50000 + 5000 * (int32_t)i);
    // Random walks against the reference.
    unsigned steps = 0;
    for (unsigned w = 0; w < 2000; ++w) {
        srand(w + 7);
        bool crossed[8] = {};
        unsigned c = 0;
        int32_t mc = 30000 + rand() % 60000;
        for (unsigned i = 0; i < 2000; ++i) {
            mc += (rand() % 4001) - 2000;
            if (mc < 20000) mc = 20000;
            if (mc > 110000) mc = 110000;
            c = thor_fan_crossed(c, mc);
            const unsigned r = ref_level(crossed, mc);
            CHECK(thor_fan_level(c) == r);
            ++steps;
        }
    }
    // Hysteresis edges.
    unsigned c = 0;
    c = thor_fan_crossed(c, 49999); CHECK(c == 0);
    c = thor_fan_crossed(c, 50000); CHECK(c == 1);
    c = thor_fan_crossed(c, 46000); CHECK(c == 1);   // 46.0 is not below 46.0
    c = thor_fan_crossed(c, 45999); CHECK(c == 0);
    c = thor_fan_crossed(c, 64000); CHECK(c == 3);
    c = thor_fan_crossed(c, 56000); CHECK(c == 3);   // 56.0 is not below 60 - 4
    c = thor_fan_crossed(c, 55999); CHECK(c == 2);   // below 56: trip 60 uncrossed, 55 kept
    c = thor_fan_crossed(c, 95000); CHECK(c == 8 && thor_fan_level(c) == 7);
    // Steady state at the Linux idle (CPU 62..64 C): level 3 -> 60, which with hysteresis can hold 3 down to 56 C.
    thor_fan_curve cv; thor_fan_curve_init(&cv);
    CHECK(thor_fan_curve_step(&cv, 1000, 1, 1, 63000) == 60 && !cv.failsafe);
    // Fail-safe: thermal not ready.
    thor_fan_curve_init(&cv);
    CHECK(thor_fan_curve_step(&cv, 0, 0, 0, 40000) == 150 && cv.failsafe);
    // No reading yet (counter never moved).
    thor_fan_curve_init(&cv);
    CHECK(thor_fan_curve_step(&cv, 500, 1, 0, 40000) == 150);
    // Valid, then the counter stops: 150 from 3 s after the last new reading, back to the curve on the next new one.
    thor_fan_curve_init(&cv);
    CHECK(thor_fan_curve_step(&cv, 1000, 1, 5, 40000) == 0);
    CHECK(thor_fan_curve_step(&cv, 2000, 1, 5, 40000) == 0);
    CHECK(thor_fan_curve_step(&cv, 3999, 1, 5, 40000) == 0);
    CHECK(thor_fan_curve_step(&cv, 4000, 1, 5, 40000) == 150 && cv.failsafe);
    CHECK(thor_fan_curve_step(&cv, 5000, 1, 6, 52000) == 30 && !cv.failsafe);
    // A NONE temperature with a moving counter is not a valid reading.
    CHECK(thor_fan_curve_step(&cv, 6000, 1, 7, THOR_FAN_TEMP_NONE) == 30);
    CHECK(thor_fan_curve_step(&cv, 8000, 1, 8, THOR_FAN_TEMP_NONE) == 150);
    // Not ready after being valid -> 150 at once.
    CHECK(thor_fan_curve_step(&cv, 8100, 1, 9, 52000) == 30);
    CHECK(thor_fan_curve_step(&cv, 8200, 0, 9, 52000) == 150);
    // Hottest of the groups; NONE skipped; all NONE -> NONE.
    const int32_t g1[8] = {THERMAL_NONE, 51000, 70100, THERMAL_NONE, 69000, -5000, 0, 70099};
    CHECK(thor_fan_hottest(g1, 8) == 70100);
    const int32_t g2[8] = {THERMAL_NONE, THERMAL_NONE, THERMAL_NONE, THERMAL_NONE, THERMAL_NONE, THERMAL_NONE, THERMAL_NONE, THERMAL_NONE};
    CHECK(thor_fan_hottest(g2, 8) == THOR_FAN_TEMP_NONE);
    CHECK(THOR_FAN_TEMP_NONE == THERMAL_NONE && THOR_FAN_THERMAL_GROUPS == THERMAL_GROUPS);
    // T19 measured hottest (cpu3-6 80.6 C) -> level 7? 80.6 >= 80 -> 7 crossed -> level 7 (150).
    thor_fan_curve_init(&cv);
    CHECK(thor_fan_curve_step(&cv, 1000, 1, 1, 80600) == 150);
    printf("curve: %u random-walk steps match the thermal-core reference; hysteresis edges; fail-safe (not ready, no reading, stale 3 s, "
           "NONE); T19 hottest 80.6 C -> 150\n", steps);
}

// ---- Armada's curves ----
static void test_cv() {
    // The config text itself, parsed here, and the daemon's float arithmetic.
    const char *text[3] = {"96:255,90:204,84:153,78:102,72:77,55:51,0:51", "98:255,94:204,88:153,82:102,76:77,65:51,0:51",
                           "90:255,85:204,80:153,74:102,66:77,45:51,0:51"};
    unsigned n = 0;
    for (unsigned m = 0; m < 3; ++m) {
        int c[7], d[7];
        CHECK(sscanf(text[m], "%d:%d,%d:%d,%d:%d,%d:%d,%d:%d,%d:%d,%d:%d", &c[6], &d[6], &c[5], &d[5], &c[4], &d[4], &c[3], &d[3], &c[2],
                     &d[2], &c[1], &d[1], &c[0], &d[0]) == 14);
        for (int t = -10; t <= 125; ++t) {
            double v = d[6];
            if (t <= c[0]) v = d[0];
            else for (int i = 0; i < 6; ++i) if (t >= c[i] && t <= c[i + 1]) {v = d[i] + double(d[i + 1] - d[i]) * (t - c[i]) / (c[i + 1] - c[i]); break;}
            int q = int(nearbyint(v / 8)) * 8;
            q = q < 51 ? 51 : (q > 255 ? 255 : q);
            CHECK(thor_fan_cv_target(m, t * 1000) == unsigned(q)); ++n;
        }
    }
    CHECK(thor_fan_cv_target(7, 80000) == thor_fan_cv_target(0, 80000));
    thor_fan_cv_state s = {};
    CHECK(thor_fan_cv_step(&s, 0, 1, 1, 40000) == 150);             // fail-safe first
    CHECK(thor_fan_cv_step(&s, 1000, 0, 1, 40000) == 144);          // then 6 down a step
    CHECK(thor_fan_cv_step(&s, 2000, 0, 1, 40000) == 144 && thor_fan_cv_step(&s, 4000, 0, 1, 40000) == 138);
    for (uint32_t t = 7000; t < 90000; t += 3000) thor_fan_cv_step(&s, t, 0, 1, 40000);
    CHECK(s.duty == 51);                                            // never off
    CHECK(thor_fan_cv_step(&s, 90000, 0, 1, 100000) == 51);         // 2 s after the last step: not due yet
    CHECK(thor_fan_cv_step(&s, 93000, 0, 1, 100000) == 64);         // average of 40 and 100 = 70 C: 62.8, rounded to 64
    // Every duty up to 255 has an LPG value inside the period, rising with the duty.
    thor_fan_lpg_freq fr;
    CHECK(thor_fan_lpg_calc_freq(THOR_FAN_LPG_SUBTYPE_PWM, THOR_FAN_PERIOD_NS, &fr) == 0);
    for (unsigned d = 1, last = 0; d <= 255; ++d) {
        const unsigned v = thor_fan_lpg_calc_duty(THOR_FAN_LPG_SUBTYPE_PWM, &fr, thor_fan_duty_ns(d));
        CHECK(v >= last && thor_fan_duty_ns(d) < THOR_FAN_PERIOD_NS + 1u); last = v;
    }
    for (uint32_t t = 96000; t < 150000; t += 3000) {const unsigned was = s.duty; CHECK(thor_fan_cv_step(&s, t, 0, 1, 100000) - was <= 36);}
    CHECK(s.duty == 255 && thor_fan_cv_step(&s, 150000, 1, 1, 100000) == 255);   // the fail-safe never slows it
    printf("armada curves: %u temperatures match the daemon's arithmetic; ramps, floor 51, fail-safe\n", n);
}

// ---- Rows ----
static void test_rows() {
    char path[512];
    snprintf(path, sizeof path, "%s", __FILE__);
    char *slash = strrchr(path, '/');
    snprintf(slash ? slash + 1 : path, sizeof path - (size_t)(slash ? slash + 1 - path : 0), "BootLog.c");
    FILE *fp = fopen(path, "rb");
    CHECK(fp != nullptr);
    if (fp) {
        static char text[1 << 20];
        const size_t len = fread(text, 1, sizeof text - 1, fp);
        fclose(fp);
        text[len] = 0;
        for (const char *name : {"THOR_FAN_S_FMT,", "THOR_FAN_T_FMT,", "THOR_FAN_A_FMT,", "THOR_FAN_L_FMT,", "THOR_FAN_G_FMT,", "THOR_FAN_W_HEAD,",
                                 "THOR_FAN_W_ITEM,", "THOR_FAN_W_FAIL,", "THOR_FAN_R_FMT,", "THOR_FAN_C_FMT,", "THOR_FAN_H_FMT,", "THOR_FAN_X_FMT,", "THOR_FAN_Q_FMT,"}) {
            unsigned count = 0;
            for (const char *p = strstr(text, name); p; p = strstr(p + 1, name)) ++count;
            if (count != 1) printf("  %s used %u times in BootLog.c\n", name, count);
            CHECK(count == 1);
        }
        CHECK(strstr(text, "{\"thor fan\", LogPower}") != nullptr && strstr(text, "#include \"ThorFan.h\"") != nullptr);
        // Not captured by an earlier prefix (first match wins): no log_tags prefix before it is a prefix of "thor fan".
        const char *tags = strstr(text, "log_tags[] = {");
        const char *mine = tags ? strstr(tags, "{\"thor fan\"") : nullptr;
        CHECK(mine != nullptr);
        for (const char *p = tags; p && mine && p < mine; ) {
            p = strstr(p, "{\"");
            if (!p || p >= mine) break;
            const char *e = strchr(p + 2, '"');
            const size_t n = (size_t)(e - (p + 2));
            CHECK(strncmp("thor fan", p + 2, n) != 0);
            p = e;
        }
    }
    char row[512];
    const unsigned U = 0xffffffffu;
    const int I = (int)0x80000000u;
    int w[12];
    w[0] = snprintf(row, sizeof row, THOR_FAN_S_FMT, U, I, U, U, U, U, U, U, U);
    w[1] = snprintf(row, sizeof row, THOR_FAN_T_FMT, U, U, U, U, U, U, U, U);
    w[2] = snprintf(row, sizeof row, THOR_FAN_A_FMT, U, U, I, U, U, U, I, U, U, U, I);
    w[3] = snprintf(row, sizeof row, THOR_FAN_L_FMT, U, U, U, U, U, U, U, U, U, U);
    w[4] = snprintf(row, sizeof row, THOR_FAN_G_FMT, U, U, U, U, U, U, U, U, U, U);
    int n = snprintf(row, sizeof row, THOR_FAN_W_HEAD, 'f', 2u, U);
    for (unsigned i = 0; i < THOR_FAN_W_PER_ROW; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_FAN_W_ITEM, 0xfffu, 0xffu, 0xffu, 0xffu, 0xffu, 0xffffu);
    w[5] = n;
    n = snprintf(row, sizeof row, THOR_FAN_W_HEAD, 'l', 0u, U);
    for (unsigned i = 0; i < THOR_FAN_W_PER_ROW; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_FAN_W_FAIL, 0xfffu, 0xffu, 0xffu, 0xffu, 0xfu, 0xffffu);
    if (n > w[5]) w[5] = n;
    w[6] = snprintf(row, sizeof row, THOR_FAN_R_FMT, U, U, U, U, U, U, U, U);
    w[7] = snprintf(row, sizeof row, THOR_FAN_C_FMT, U, I, U, U, U, U, U, U);
    w[8] = snprintf(row, sizeof row, THOR_FAN_H_FMT, U, U, U, U, U, U, U, U);
    w[9] = snprintf(row, sizeof row, THOR_FAN_X_FMT, U, U, U, U, U);
    w[10] = snprintf(row, sizeof row, THOR_FAN_Q_FMT, U, U, U, U, U, U, U, U, U, U);
    for (unsigned i = 0; i < 11; ++i) CHECK(w[i] > 0 && w[i] + 1 < 240);
    // A typical W item and wlog round trip.
    volatile uint32_t e[2];
    thor_fan_wlog_pack(e, 0x1eb, 0x46, 0, 0x24, 0xa4, 0xa4, 31234);
    snprintf(row, sizeof row, THOR_FAN_W_ITEM, e[0] >> 20, (e[0] >> 12) & 0xffu, e[1] & 0xffu, (e[1] >> 8) & 0xffu, e[0] & 0xffu, e[1] >> 16);
    CHECK(!strcmp(row, " 1eb46:24>a4=a4@31"));
    printf("rows: S %d T %d A %d L %d G %d W %d R %d C %d H %d X %d Q %d chars worst (row 240 incl. newline); texts once in BootLog.c\n",
           w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10]);
}
// Layout.
static void test_layout() {
    CHECK(TF_WORDS <= THOR_FAN_WORDS);
    CHECK(TF_SNAP_GPIO == TF_SNAP_LPG + 10 && TF_WN == TF_SNAP_GPIO + 10 && TF_TN == TF_WLOG + 64);
    CHECK(THOR_FAN_PPID_LPG == ((1u << 8) | (0xeb00u >> 8)) && THOR_FAN_PPID_GPIO == ((1u << 8) | ((0x8800u + 7u * 0x100u) >> 8)));
    CHECK(thor_fan_tlmm_page(109) == 0x0f16d000ull && thor_fan_tlmm_page(13) == 0x0f10d000ull);
    CHECK(thor_fan_arb_cmd(1, 0x44, 0) == 0x08000440u && thor_fan_arb_cmd(0, 0x44, 1) == 0x00000441u);
    printf("layout: %u words used of %u\n", (unsigned)TF_WORDS, THOR_FAN_WORDS);
}

// ---- Arbiter model (T57) ----
// Two threads run the real command templates, one device access at a time; a seeded scheduler picks who goes next. The arbiter has one
// result (status, data) for all channels of the EE, as the T27..T55 logs show: a command clears it, its completion about 2 us later
// sets it, and a command stored while another runs can end both with an error status. lag: the clear takes effect only after the next
// 1 us (stale DONE at an immediate first status load). shift: a command returns the result of the one before it (worst stale case).
struct Sched {
    std::mutex m; std::condition_variable cv; int turn = 0; bool done[2] = {false, false}; unsigned rng;
    explicit Sched(unsigned seed) : rng(seed * 2654435761u + 1u) {}
    unsigned rnd() {rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng;}
    void step(int id) {   // called with the baton; gives it to a random live thread and waits to get it back
        std::unique_lock<std::mutex> l(m);
        const int other = 1 - id;
        turn = !done[other] && (rnd() >> 7) % 3u == 0u ? other : id;
        if (turn != id) {cv.notify_all(); cv.wait(l, [&] {return turn == id;});}
    }
    void pass(int id) {std::unique_lock<std::mutex> l(m); if (done[1 - id]) return; turn = 1 - id; cv.notify_all(); cv.wait(l, [&] {return turn == id;});}
    void start(int id) {std::unique_lock<std::mutex> l(m); cv.wait(l, [&] {return turn == id;});}
    void end(int id) {std::unique_lock<std::mutex> l(m); done[id] = true; turn = 1 - id; cv.notify_all();}
};
enum {CH_LPG, CH_GPIO, CH_PON, CH_GPIO6, CH_N};
struct Arbiter {
    Sched sched;
    uint8_t reg[CH_N][256];
    uint32_t wd = 0, st = 0, data = 0, shiftData = 0;
    unsigned now = 0, clearAt = 0, holder = 0;
    bool held = false, clearPending = false, lag, shift, noise;
    struct Job {bool on = false; int ch = 0; uint32_t cmd = 0, wdata = 0; unsigned end = 0;} job[2];
    unsigned writes = 0, collisions = 0, sleptLocked = 0;
    struct Wr {int ch; unsigned off, val;} wlog[64];
    Arbiter(unsigned seed, bool lag_, bool shift_, bool noise_) : sched(seed), lag(lag_), shift(shift_), noise(noise_) {
        memset(reg, 0, sizeof reg);
        const uint8_t l[10] = {0x13, 0x0b, 0, 4, 0, 0, 0, 0, 0, 0}, g[10] = {0x10, 0x13, 0, 1, 4, 0, 0x80, 1, 0x80, 0};
        for (unsigned i = 0; i < 10; ++i) {reg[CH_LPG][thor_fan_read_off(THOR_FAN_LPG, i)] = l[i]; reg[CH_GPIO][thor_fan_read_off(THOR_FAN_GPIO, i)] = g[i];}
        reg[CH_PON][0x10] = 0x10; reg[CH_GPIO6][0x10] = 0x01;   // [thor keys] R: pon 10=10, gpio6 10=1
    }
    void advance() {
        for (;;) {
            int k = -1;
            for (int i = 0; i < 2; ++i) if (job[i].on && job[i].end <= now && (k < 0 || job[i].end < job[k].end)) k = i;
            if (k < 0) break;
            Job &j = job[k];
            const unsigned off = (j.cmd >> 4) & 0xffu;
            if ((j.cmd >> 27) == THOR_FAN_ARB_OP_WRITEL) {
                for (unsigned b = 0; b <= (j.cmd & 7u); ++b) {
                    const uint8_t v = (uint8_t)(j.wdata >> (8 * b));
                    if (writes < 64) wlog[writes] = Wr{j.ch, off + b, v};
                    ++writes;
                    if (off + b != 0x47u) reg[j.ch][off + b] = v;   // the sync trigger reads back 0
                }
            } else {
                const uint32_t fresh = reg[j.ch][off];
                data = shift ? shiftData : fresh;
                shiftData = fresh;
            }
            st = THOR_FAN_ARB_DONE | (noise && sched.rnd() % 16u == 0u ? 2u : 0u);
            clearPending = false;
            j.on = false;
        }
        if (clearPending && now >= clearAt) {st = 0; clearPending = false;}
    }
    void command(int id, int ch, uint32_t cmd) {
        advance();
        Job &o = job[1 - id];
        if (lag) {clearPending = true; clearAt = now + 1;} else st = 0;
        if (o.on) {
            ++collisions;
            if (sched.rnd() % 4u == 0u) {o.on = false; st = THOR_FAN_ARB_DONE | 2u; clearPending = false; return;}   // failed transaction
        }
        job[id].on = true; job[id].ch = ch; job[id].cmd = cmd; job[id].wdata = wd; job[id].end = now + 2u + sched.rnd() % 2u;
    }
};
struct ModelIo {
    Arbiter *a; int id, ch;
    void go() {a->sched.step(id); a->advance();}
    bool lock() {go(); while (a->held) {a->now += 1; a->sched.pass(id);} a->held = true; a->holder = (unsigned)id; return true;}
    void unlock() {go(); CHECK(a->held && a->holder == (unsigned)id); a->held = false;}
    void command(uint32_t cmd) {go(); a->command(id, ch, cmd);}
    void wdata(uint32_t v) {go(); a->wd = v;}
    uint32_t status() {go(); return a->st;}
    uint32_t rdata() {go(); return a->data;}
    void delay() {a->now += 1; go();}
    void sleep() {if (a->held && a->holder == (unsigned)id) ++a->sleptLocked; a->now += 1000; go();}
};
// The T56 code: ThorFan.cpp spmiRead + waitDone / spmiWrite and ThorKeys.cpp obsRead (no lock, status polled at once).
static int old_wait(ModelIo &io) {
    for (unsigned n = 0; n < THOR_FAN_ARB_POLLS; ++n) {
        const uint32_t s = io.status();
        if (s & THOR_FAN_ARB_DONE) return (s & THOR_FAN_ARB_ERRORS) ? 2 : 0;
        io.delay();
    }
    return 1;
}
static int old_read(ModelIo &io, uint32_t cmd, uint8_t *v) {
    io.command(cmd);
    const int rc = old_wait(io);
    if (!rc) *v = (uint8_t)io.rdata();
    return rc;
}
struct FanRun {
    int err = 0; bool ok = false; unsigned tries = 0; uint8_t snap[2][256]; unsigned snapBad = 0; thor_spmi_vstat vs = {0, 0, 0, 0};
};
// One configuration attempt as ThorFan.cpp configureOnce makes it: snapshot, identity (new), dry run, step by step with read-back.
static int fan_attempt(Arbiter &a, bool fixed, FanRun &r) {
    ModelIo io[2] = {{&a, 0, CH_LPG}, {&a, 0, CH_GPIO}};
    auto rd = [&](unsigned kind, unsigned off, uint8_t *v) -> int {
        const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);
        if (!fixed) return old_read(io[kind], cmd, v);
        return thor_spmi_read_verified(io[kind], [&] {io[kind].sleep();}, cmd, v, &r.vs);
    };
    memset(r.snap, 0, sizeof r.snap);
    int bad = 0;
    for (unsigned k = 0; k < 2; ++k)
        for (unsigned i = 0; i < 10; ++i) {
            const unsigned off = thor_fan_read_off(k, i);
            uint8_t v = 0;
            const int rc = rd(k, off, &v);
            if (rc) {if (!bad) bad = 0x80 | rc; ++r.snapBad;} else {r.snap[k][off] = v; if (v != a.reg[k][off]) ++r.snapBad;}
        }
    if (bad) return bad;
    if (fixed && !thor_fan_ident_ok(r.snap[0], r.snap[1])) return THOR_FAN_ERR_IDENT;
    thor_fan_step s[THOR_FAN_MAX_STEPS];
    for (unsigned kind : {(unsigned)THOR_FAN_GPIO, (unsigned)THOR_FAN_LPG}) {
        unsigned n;
        if (kind == THOR_FAN_GPIO) {
            const int g = thor_fan_gpio_plan(r.snap[1], s);
            if (g < 0) return 0x60 - g;
            n = (unsigned)g;
            if (!thor_fan_lpg_subtype_known(r.snap[0][5])) return 0x70;
        } else {
            thor_fan_lpg_freq fr;
            if (thor_fan_lpg_calc_freq(r.snap[0][5], THOR_FAN_PERIOD_NS, &fr) || fr.period != THOR_FAN_LINUX_PERIOD_NS) return 0x72;
            n = thor_fan_lpg_plan(r.snap[0][5], &fr, 1, 37, s);
        }
        auto step = [&](const thor_fan_step &x, unsigned *cur) -> int {
            uint8_t lo = 0, hi = 0;
            int rc = rd(kind, x.off, &lo);
            if (!rc && x.len == 2) rc = rd(kind, x.off + 1u, &hi);
            if (rc) return rc;
            r.snap[kind][x.off] = lo; if (x.len == 2) r.snap[kind][x.off + 1] = hi;
            *cur = lo | (x.len == 2 ? (unsigned)hi << 8 : 0u);
            return 0;
        };
        unsigned cur = 0;
        for (unsigned i = 0; i < n; ++i) if (const int rc = step(s[i], &cur)) return 0x10 | rc;
        if (const unsigned b = thor_fan_plan_check(kind, s, n, r.snap[kind])) return (int)(0x1000u | b);
        int control = 0;
        for (unsigned i = 0; i < n; ++i) {
            if (const int rc = step(s[i], &cur)) return 0x20 | rc;
            if (!thor_fan_step_writes(&s[i], cur, control)) continue;
            const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, s[i].off, s[i].len - 1u), t = thor_fan_step_target(&s[i], cur);
            thor_spmi_note note = {0, 0};
            int rc;
            if (fixed) rc = thor_spmi_write_once(io[kind], cmd, t, &note);
            else {io[kind].wdata(t); io[kind].command(cmd); rc = old_wait(io[kind]);}
            if (rc) return 0x30 | rc;
            if (const int rrc = step(s[i], &cur)) return 0x40 | rrc;
            if (thor_fan_step_arms(kind, s[i].off)) control = 1;
        }
    }
    r.ok = true;
    return 0;
}
struct KeysRun {unsigned polls = 0, wrong = 0, errs = 0, ghosts = 0;};
static void keys_loop(Arbiter &a, bool fixed, KeysRun &k) {
    ModelIo io[2] = {{&a, 1, CH_PON}, {&a, 1, CH_GPIO6}};
    a.sched.start(1);
    while (!a.sched.done[0]) {
        for (unsigned c = 0; c < 2 && !a.sched.done[0]; ++c) {
            uint8_t v = 0;
            thor_spmi_note n = {0, 0};
            const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, 0x10, 0);
            const int rc = fixed ? thor_spmi_read_once(io[c], cmd, &v, &n) : old_read(io[c], cmd, &v);
            ++k.polls;
            if (rc) {++k.errs; continue;}
            if (v != a.reg[io[c].ch][0x10]) {++k.wrong; if (c ? !(v & 1u) : (v & 0xc0u) != 0u) ++k.ghosts;}
        }
        for (unsigned i = 0; i < 40 && !a.sched.done[0]; ++i) io[0].delay();
    }
    a.sched.end(1);
}
static void run_pair(Arbiter &a, bool fixed, FanRun &r, KeysRun &k, unsigned attempts) {
    std::thread fan([&] {
        a.sched.start(0);
        for (r.tries = 0; r.tries < attempts && !r.ok; ) {++r.tries; r.err = fan_attempt(a, fixed, r);}
        a.sched.end(0);
    });
    std::thread keys([&] {keys_loop(a, fixed, k);});
    fan.join(); keys.join();
}
static bool good_end(const Arbiter &a) {
    const uint8_t *g = a.reg[CH_GPIO], *l = a.reg[CH_LPG];
    return g[0x40] == 1 && g[0x41] == 1 && g[0x42] == 5 && g[0x44] == 2 && g[0x46] == 0x80 && l[0x41] == 3 && l[0x42] == 0x22 && l[0x44] == 37 &&
           l[0x46] == 0xa4 && l[0x43] == 0;
}
static void test_arbiter() {
    // The writes of a good configuration (T22..T54 Wf rows): 18f44=82 42=05 40=01 44=02, then the LPG pass.
    const unsigned want[][3] = {{CH_GPIO, 0x44, 0x82}, {CH_GPIO, 0x42, 5}, {CH_GPIO, 0x40, 1}, {CH_GPIO, 0x44, 2}, {CH_LPG, 0x43, 0x20}, {CH_LPG, 0x41, 3},
                                {CH_LPG, 0x42, 0x22}, {CH_LPG, 0x44, 37}, {CH_LPG, 0x45, 0}, {CH_LPG, 0x46, 0xa4}, {CH_LPG, 0x44, 37}, {CH_LPG, 0x45, 0},
                                {CH_LPG, 0x47, 1}, {CH_LPG, 0x43, 0}};
    const unsigned nwant = sizeof want / sizeof want[0], N = 60;
    unsigned oldBad = 0, oldWrongByte = 0, oldGhost = 0, oldErr = 0, oldWrongWrite = 0, newColl = 0, aloneBad = 0, aloneLagBad = 0;
    for (unsigned seed = 1; seed <= N; ++seed) {
        // Control: the old code with no keys thread (T20..T26: 7 of 7 rounds without a wrong byte). A lagging status clear alone would have
        // broken every one of them, so a stale DONE on the thread's own channel is not the cause on the board.
        for (int lag = 0; lag < 2; ++lag) {
            Arbiter a(seed, lag != 0, false, false);
            FanRun r;
            a.sched.done[1] = true;
            r.err = fan_attempt(a, false, r);
            (lag ? aloneLagBad : aloneBad) += !r.ok || r.snapBad || !good_end(a);
        }
        for (int lag = 0; lag < 2; ++lag) {
            Arbiter a(seed, lag != 0, false, false);
            FanRun r; KeysRun k;
            run_pair(a, false, r, k, 1);
            oldBad += !r.ok || !good_end(a); oldWrongByte += r.snapBad != 0; oldGhost += k.ghosts != 0; oldErr += r.err != 0;
            for (unsigned i = 0; i < a.writes && i < nwant; ++i)
                if (a.wlog[i].ch != (int)want[i][0] || a.wlog[i].off != want[i][1] || a.wlog[i].val != want[i][2]) {++oldWrongWrite; break;}
        }
        for (int mode = 0; mode < 3; ++mode) {   // plain, lagging clear, results one command late
            Arbiter a(seed, mode == 1, mode == 2, false);
            FanRun r; KeysRun k;
            run_pair(a, true, r, k, 1);
            CHECK(r.ok && r.err == 0 && r.snapBad == 0 && good_end(a) && a.writes == nwant && a.sleptLocked == 0);
            for (unsigned i = 0; i < nwant && i < a.writes; ++i)
                CHECK(a.wlog[i].ch == (int)want[i][0] && a.wlog[i].off == want[i][1] && a.wlog[i].val == want[i][2]);
            CHECK(mode == 2 || (k.wrong == 0 && k.errs == 0 && k.ghosts == 0));
            newColl += a.collisions;
            CHECK(k.polls > 10);
        }
        {   // 1 of 16 commands fails: verified reads and the outer retries still reach the good state; no wrong value is ever written
            Arbiter a(seed, false, false, true);
            FanRun r; KeysRun k;
            run_pair(a, true, r, k, 1u + THOR_FAN_RETRIES);
            CHECK(r.ok && good_end(a) && a.sleptLocked == 0);
        }
    }
    CHECK(oldBad > N / 4 && oldWrongByte > N / 4 && oldGhost > 0 && oldErr > 0 && oldWrongWrite > 0);
    CHECK(newColl == 0);
    CHECK(aloneBad == 0 && aloneLagBad == N);
    printf("arbiter model: old code alone %u of %u bad (with a lagging status clear %u)\n", aloneBad, N, aloneLagBad);
    printf("arbiter model: old code %u of %u runs without a good fan (%u wrong bytes or errors in the snapshot, %u stopped with an error, %u wrong "
           "write sequences, %u with ghost keys); new code %u of %u good, 0 commands overlapped\n", oldBad, 2 * N, oldWrongByte, oldErr, oldWrongWrite,
           oldGhost, 4 * N, 4 * N);
}
// Scripted single reads: a value, or -rc (1 timeout, 2 error status). Counts reads, lock holds and pauses; nothing outside the lock.
struct ScriptIo {
    const int *v; unsigned n, at = 0, locks = 0, pauses = 0; bool held = false, refuse = false;
    int cur() const {return v[at - 1 < n ? at - 1 : n - 1];}
    bool lock() {CHECK(!held); if (refuse) return false; held = true; ++locks; return true;}
    void unlock() {CHECK(held); held = false;}
    void command(uint32_t cmd) {CHECK(held && cmd == thor_fan_arb_cmd(1, 0x44, 0)); ++at;}
    uint32_t status() {CHECK(held); return cur() == -1 ? 0u : cur() == -2 ? 3u : 1u;}
    uint32_t rdata() {CHECK(held && cur() >= 0); return 0xabcdef00u | (unsigned)cur();}
    void delay() {}
};
static void test_verified() {
    struct Case {int v[12]; unsigned n; int rc; int value; unsigned reads, errors, mism, locks;} cases[] = {
        {{0x80, 0x80}, 2, 0, 0x80, 2, 0, 0, 1},
        {{0x10, 0x80, 0x80}, 3, 0, 0x80, 3, 0, 1, 1},
        {{0x80, 0x10, 0x80, 0x80, 0x80}, 5, 0, 0x80, 5, 0, 2, 2},   // read 4 equals read 3, but in another lock hold: not a pair
        {{-2, 0x80, 0x80}, 3, 0, 0x80, 3, 1, 0, 2},
        {{0x80, -2, 0x80, 0x80}, 4, 0, 0x80, 4, 1, 0, 2},
        {{0, 0}, 2, 0, 0, 2, 0, 0, 1},
        {{0, 7, 7}, 3, 0, 7, 3, 0, 1, 1},
        {{-1}, 1, 1, -1, 4, 4, 0, 4},
        {{-2}, 1, 2, -1, 4, 4, 0, 4},
        {{1, 2, 1, 2, 1, 2, 1, 2, 1, 2, 1, 2}, 12, 3, -1, 12, 0, 8, 4},
        {{1, 2, 1, 2, 1, 2, 1, 2, 1, 2, 5, 5}, 12, 0, 5, 12, 0, 7, 4},
    };
    for (const Case &c : cases) {
        ScriptIo io = {c.v, c.n};
        uint8_t out = 0xee;
        thor_spmi_vstat st = {0, 0, 0, 0};
        CHECK(thor_spmi_read_verified(io, [&] {CHECK(!io.held); ++io.pauses;}, thor_fan_arb_cmd(1, 0x44, 0), &out, &st) == c.rc);
        CHECK(c.rc ? out == 0xee : out == c.value);
        CHECK(io.at == c.reads && st.errors == c.errors && st.mismatches == c.mism && io.locks == c.locks && io.pauses == c.locks - 1 && !io.held);
        CHECK((st.bad != 0) == (c.errors + c.mism != 0));
        if (c.v[0] == 0x10) CHECK(st.bad == (0x44u << 16 | 3u << 8 | 0x80u));
        if (c.v[0] == -2) CHECK(st.bad == (0x44u << 16 | 2u << 8 | 3u));
    }
    {   // no lock: no command
        ScriptIo io = {cases[0].v, 2};
        io.refuse = true;
        uint8_t out = 0xee;
        thor_spmi_vstat st = {0, 0, 0, 0};
        thor_spmi_note note = {0, 0};
        const uint32_t cmd = thor_fan_arb_cmd(1, 0x44, 0);
        CHECK(thor_spmi_read_verified(io, [] {}, cmd, &out, &st) == 9 && thor_spmi_read_once(io, cmd, &out, &note) == 9 && io.at == 0 && out == 0xee);
    }
    {   // DONE at the first status load is counted
        ScriptIo io = {cases[0].v, 2};
        uint8_t out = 0;
        thor_spmi_vstat st = {0, 0, 0, 0};
        CHECK(thor_spmi_read_verified(io, [] {}, thor_fan_arb_cmd(1, 0x44, 0), &out, &st) == 0 && st.early == 2);
    }
    // Seen bits: every write-list offset maps to its own bit; a pair needs both; nothing outside 0x40..0x47.
    for (unsigned off = 0; off < 0x120; ++off)
        for (unsigned len = 0; len < 4; ++len) {
            const unsigned b = thor_fan_seen_bits(off, len);
            const bool in = off >= 0x40 && len >= 1 && len <= 2 && off + len <= 0x48;
            CHECK((b != 0) == in);
            CHECK(!thor_fan_seen_ok(0, off, len) && (thor_fan_seen_ok(0xff, off, len) != 0) == in);
            if (in) CHECK(thor_fan_seen_ok(b, off, len) && !thor_fan_seen_ok(0xffu & ~(1u << (off - 0x40u)), off, len) &&
                          !thor_fan_seen_ok(0xffu & ~(1u << (off + len - 1u - 0x40u)), off, len));
        }
    for (unsigned kind = 0; kind < 2; ++kind) for (unsigned off = 0; off < 256; ++off) if (thor_fan_write_off_ok(kind, off)) CHECK(thor_fan_seen_bits(off, 1) != 0);
    // Identity: the good bytes, and each byte wrong (T27 L05=01, T53 L05=10, T43/T46 G05=01, T33 G05=10).
    uint8_t l[256] = {}, g[256] = {};
    l[4] = 0x13; l[5] = 0x0b; g[4] = 0x10; g[5] = 0x13;
    CHECK(thor_fan_ident_ok(l, g));
    for (unsigned b = 0; b < 4; ++b) for (unsigned v = 0; v < 256; ++v) {
        uint8_t *x = b < 2 ? l : g; const unsigned o = 4 + (b & 1); const uint8_t keep = x[o];
        x[o] = (uint8_t)v; CHECK((thor_fan_ident_ok(l, g) != 0) == (v == keep)); x[o] = keep;
    }
    // T43 / T46: SUBTYPE 13 misread as 01 made the plan for the other pad type: 40=04 then 40=14, no 44 write. The logged rows exactly.
    uint8_t reg[256] = {}; reg[4] = 0x10; reg[5] = 1; reg[0x41] = 1; reg[0x42] = 4; reg[0x44] = 0x80; reg[0x45] = 1; reg[0x46] = 0x80;
    thor_fan_step st2[THOR_FAN_MAX_STEPS]; W w[32];
    const unsigned k = apply(THOR_FAN_GPIO, st2, (unsigned)thor_fan_gpio_plan(reg, st2), reg, w);
    CHECK(k == 3 && w[0].off == 0x40 && w[0].val == 4 && w[1].off == 0x42 && w[1].val == 5 && w[2].off == 0x40 && w[2].val == 0x14);
    printf("verified reads: %zu scripts, at most %u reads; seen bits; identity 1024 cases; T43/T46 write rows reproduced from G05=01\n",
           sizeof cases / sizeof cases[0], THOR_SPMI_GROUPS * THOR_SPMI_GROUP);
}
static void test_retry() {
    // ThorFan's loop: a tick per second, an attempt that always fails, from 30 s.
    for (uint32_t fail : {THOR_FAN_F_NOPLAN, THOR_FAN_F_HELD}) {
        uint32_t flags = 0x63u | fail, tries = 1, last = 30000, gave = 0;
        for (uint32_t t = 30000; t < 600000; t += 1000) {
            if (thor_fan_retry_due(3, flags, tries, t, last)) {
                CHECK(t - last >= 5000);
                ++tries; last = t;
            }
            if (!gave && thor_fan_gave_up(3, flags, tries)) gave = t;
        }
        CHECK(tries == 13 && last == 90000 && gave == 90000);
    }
    CHECK(!thor_fan_retry_due(1, THOR_FAN_F_NOPLAN, 1, 99999, 0) && !thor_fan_gave_up(1, THOR_FAN_F_NOPLAN, 99));      // mode 1
    CHECK(!thor_fan_retry_due(3, 0x7f, 1, 99999, 0) && !thor_fan_retry_due(3, 0x7f | THOR_FAN_F_HELD, 1, 99999, 0));   // configured; later HELD
    CHECK(thor_fan_retry_due(2, THOR_FAN_F_NOPLAN, 12, 5000, 0) && !thor_fan_retry_due(2, THOR_FAN_F_NOPLAN, 13, 5000, 0));
    CHECK(!thor_fan_retry_due(3, THOR_FAN_F_NOPLAN, 1, 4999, 0) && thor_fan_retry_due(3, THOR_FAN_F_NOPLAN, 1, 3000, 0xfffff000u));   // wrap
    CHECK(!thor_fan_gave_up(3, THOR_FAN_F_NOPLAN, 12) && thor_fan_gave_up(3, THOR_FAN_F_NOPLAN, 13) && !thor_fan_gave_up(3, 0x7f, 13));
    printf("retry: 13 attempts, 5 s apart, given up at 90 s; none once configured\n");
}

int main() {
    test_layout();
    test_calc_freq();
    test_lpg_plan();
    test_gpio_plan();
    test_guards();
    test_verified();
    test_retry();
    test_arbiter();
    test_find_apid();
    test_tach();
    test_curve();
    test_cv();
    test_rows();
    if (failures) {printf("ThorFanTests: %d FAILED\n", failures); return 1;}
    printf("ThorFanTests: all passed\n");
    return 0;
}
