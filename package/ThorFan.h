// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor fan (thor-fan=1/2/3, ThorFan.cpp): the pure part. Pin and register facts, the store guards (TLMM, SPMI channel writes,
// observer read commands), the APID lookup, the pm8550 LPG and PMIC GPIO register plans as the mainline drivers compute them, the
// tachometer arithmetic, the fan curve and the native_thor_fan[] layout with its row texts. No kernel headers, no device access.
// Host-tested by ThorFanTests.cpp. C and C++ (BootLog.c includes it for the layout and the row texts).
// Sources (copies under ~/.hermes/cache/scratch):
//   LPG  = drivers/leds/rgb/leds-qcom-lpg.c (mainline): registers :20-45, lpg_calc_freq :421-526, lpg_calc_duty :528-546,
//          lpg_apply_freq :548-580, glitch :582-599, lpg_apply_pwm_value :601-610, lpg_apply_control :697-725, sync :727-734,
//          lpg_apply :788-800, lpg_pwm_apply :1229-1256, lpg_pwm_get_state :1258-1319, pm8350c_pwm_data :1804-1815 (ch 3 base 0xeb00).
//   PCG  = drivers/pinctrl/qcom/pinctrl-spmi-gpio.c (mainline): registers :28-114, set_mux :305-378, config_set :479-661,
//          populate :856-1012.
//   PWMF = drivers/hwmon/pwm-fan.c: duty = DIV_ROUND_UP(pwm * (period - 1), 255) :221, rpm = pulses * 60000 / (ppr * ms) :92.
//   ARB  = drivers/spmi/spmi-pmic-arb.c (mainline): v7 APID map core+0x2000+4n :1779-1782, owner cnfg+4n :1801-1805 (bits 2:0
//          :64), APID choice :1283-1309, observer 0x8000*ee+0x20*apid / channel 0x1000*apid :1500-1528, cmd v2 :1632-1635,
//          status v1 :305-330 (done bit 0, failed/denied/dropped bits 1..3), 1000 polls of 1 us :102, :383-412.
//   DT   = hw/thor/thor-live.dts :4040-4053 (arbiter, qcom,ee 0), :4068-4087 (pm8550 gpio@8800, fan-pwm-active-state), :4114-4119
//          (pm8550 pwm, qcom,pm8550-pwm + pm8350c-pwm, no nvmem/dtest), :5555-5561 (fan-int-state gpio13), :8182-8194 (pwm-fan:
//          pwms <pm8550_pwm 3 40000>, interrupts <13 falling>, pulses-per-revolution 4, cooling-levels 0 30 45 60 70 90 120 150),
//          :8288-8297 (vdd-fan-5v0, TLMM 109 active high). AYN LineageOS qcs8550-ayntec-common.dts :295-490: active trips 50..85 C
//          step 5, hysteresis 4 C, map k -> cooling states <k k+1>.
//   REF  = hw/thor/probe2/linux-fan-ref-20261215.txt: pwm-3 8000/40000 ns requested, 7500/39375 actual; gpio8 "out low func1 vin-1
//          no pull push-pull low atest-1 dtest-0"; TLMM 109 CTL 0x200 IO 3, TLMM 13 CTL 0 IO 1.
#ifndef THOR_FAN_H
#define THOR_FAN_H
#include <stdint.h>

// ---- TLMM ----
#define THOR_FAN_TLMM_BASE 0x0f100000ULL
#define THOR_FAN_TLMM_STRIDE 0x1000u
#define THOR_FAN_TLMM_CTL 0x0u
#define THOR_FAN_TLMM_IO 0x4u
#define THOR_FAN_PIN_SUPPLY 109u          // vdd_fan_5v0 enable (regulator-fixed, active high)
#define THOR_FAN_PIN_TACH 13u             // fan_int, falling edge, 4 pulses per revolution
#define THOR_FAN_SUPPLY_CTL 0x200u        // as Linux: OE (bit 9), func 0 gpio, drive 2 mA (bits 8:6 = 0), no pull (bits 1:0 = 0)
#define THOR_FAN_SUPPLY_IO 0x2u           // GPIO_OUT (bit 1) high
#define THOR_FAN_TACH_CTL 0x0u            // as Linux: input, func 0, 2 mA, no pull
static inline uint64_t thor_fan_tlmm_page(unsigned pin) {return THOR_FAN_TLMM_BASE + (uint64_t)pin * THOR_FAN_TLMM_STRIDE;}
// The only TLMM stores ThorFan makes: (109 CTL 0x200), (109 IO 2), (13 CTL 0).
static inline int thor_fan_tlmm_store_ok(unsigned pin, uint32_t off, uint32_t value) {
    if (pin == THOR_FAN_PIN_SUPPLY) return (off == THOR_FAN_TLMM_CTL && value == THOR_FAN_SUPPLY_CTL) || (off == THOR_FAN_TLMM_IO && value == THOR_FAN_SUPPLY_IO);
    if (pin == THOR_FAN_PIN_TACH) return off == THOR_FAN_TLMM_CTL && value == THOR_FAN_TACH_CTL;
    return 0;
}

// ---- SPMI arbiter v7 (ARB). The physical bases live only in ThorFan.cpp thor_fan_arb_phys (the gate's one allowed function). ----
#define THOR_FAN_ARB_EE 0u
#define THOR_FAN_ARB_V7_MIN 0x70000000u
#define THOR_FAN_ARB_V8_MIN 0x80000000u
#define THOR_FAN_ARB_FEATURES 0x4u
#define THOR_FAN_ARB_APIDS_MASK 0x7ffu      // PMIC_ARB_FEATURES_PERIPH_MASK, bus 0
#define THOR_FAN_ARB_MAX_APIDS 1024u        // 0x2000 + 4n < core size 0x3000, 4n < one cnfg page
#define THOR_FAN_ARB_MAP_OFF 0x2000u        // core + 0x2000 + 4 * apid: bits 19:8 PPID, bit 24 IRQ owner
#define THOR_FAN_ARB_OBS_STRIDE 0x20u
#define THOR_FAN_ARB_CHN_STRIDE 0x1000u
#define THOR_FAN_ARB_CMD 0x00u
#define THOR_FAN_ARB_STATUS 0x08u
#define THOR_FAN_ARB_WDATA0 0x10u
#define THOR_FAN_ARB_RDATA0 0x18u
#define THOR_FAN_ARB_OP_WRITEL 0u            // PMIC_ARB_OP_EXT_WRITEL
#define THOR_FAN_ARB_OP_READL 1u             // PMIC_ARB_OP_EXT_READL
#define THOR_FAN_ARB_DONE 1u
#define THOR_FAN_ARB_ERRORS 0xeu
#define THOR_FAN_ARB_POLLS 1000u
static inline uint32_t thor_fan_arb_cmd(unsigned op, unsigned off, unsigned bc) {return ((uint32_t)op << 27) | ((uint32_t)(off & 0xffu) << 4) | (bc & 7u);}
static inline unsigned thor_fan_map_ppid(uint32_t map) {return (map >> 8) & 0xfffu;}

// ---- One arbiter command (T57; ThorFan.cpp and ThorKeys.cpp both issue theirs through these templates) ----
// Mainline v6.18 drivers/spmi/spmi-pmic-arb.c holds one raw spinlock per bus (:142, :163) from the command store to the last data load:
// reads :458-460, writes :536-539. T27..T55 had none between the fan and the keys thread ("separate APIDs, separate channels"), and in
// 26 of 29 rounds one thread got the other's result: every wrong byte the fan saw was 10 or 01, the RT_STS bytes of PON and GPIO6 that
// the keys thread polls, and the keys thread logged key edges at the same 30.00-30.03 s that nobody made. So the channels of one EE do
// not hold independent results, and every command of ours runs under one lock (thor_spmi_lock, ThorFan.cpp).
// Barriers: mainline has none here (writel_relaxed :250 :256, readl_relaxed :309, __raw_readl :269; Device memory keeps the order of one
// thread's accesses). The dsb after the command store only makes sure it has left the CPU before the first poll's delay is counted.
// Stale DONE: the first status load comes 1 us after the command, not at once. An extended read is about 40 bus clocks (2 us at 19.2 MHz,
// from the SPMI frame lengths, not measured here), so DONE at the first load is counted (early; a
// preempted thread also gets there late). thor_spmi_read_verified also survives a
// result that lags one command behind: its reads of one register run back to back under one lock hold, so the second returns the first
// one's result, which is that register, and nobody else's command can come between.
#if defined(__aarch64__)
#define THOR_FAN_DSB() __asm__ volatile("dsb sy" ::: "memory")
#else
#define THOR_FAN_DSB() __asm__ volatile("" ::: "memory")   // host tests
#endif
#define THOR_SPMI_RC_TIMEOUT 1
#define THOR_SPMI_RC_STATUS 2                // failed / denied / dropped (ARB status bits 1..3)
#define THOR_SPMI_RC_UNSTABLE 3              // no two equal reads in a row
#define THOR_SPMI_RC_REFUSED 8               // 8 and 9: refused before any store; never retried here
#define THOR_SPMI_RC_NOTREADY 9
#define THOR_SPMI_GROUP 3u                   // reads of one register in one lock hold, at most (about 15 us; an error ends the group)
#define THOR_SPMI_GROUPS 4u                  // groups per verified read, at most
#define THOR_SPMI_PAUSE_MS 1u                // sleep between groups, lock not held
struct thor_spmi_note {uint32_t status; uint32_t early;};
struct thor_spmi_vstat {uint32_t errors, mismatches, early, bad;};   // bad: the first one, off << 16 | rc << 8 | (status or value) byte
#ifdef __cplusplus
// Io: bool lock(), unlock(), command(cmd), wdata(value), status(), rdata(), delay() (1 us).
template <class Io> __attribute__((always_inline)) inline int thor_spmi_wait(Io &io, thor_spmi_note *note) {
    for (unsigned n = 0; n < THOR_FAN_ARB_POLLS; ++n) {
        io.delay();
        const uint32_t s = io.status();
        if (!(s & THOR_FAN_ARB_DONE)) continue;
        note->status = s;
        note->early = n == 0 ? 1u : 0u;
        return (s & THOR_FAN_ARB_ERRORS) ? THOR_SPMI_RC_STATUS : 0;
    }
    return THOR_SPMI_RC_TIMEOUT;
}
// One read command and its data; the caller holds the lock.
template <class Io> __attribute__((always_inline)) inline int thor_spmi_read_locked(Io &io, uint32_t cmd, uint8_t *value, thor_spmi_note *note) {
    io.command(cmd);
    const int rc = thor_spmi_wait(io, note);
    if (!rc) *value = static_cast<uint8_t>(io.rdata() & 0xffu);
    return rc;
}
template <class Io> __attribute__((always_inline)) inline int thor_spmi_read_once(Io &io, uint32_t cmd, uint8_t *value, thor_spmi_note *note) {
    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;
    const int rc = thor_spmi_read_locked(io, cmd, value, note);
    io.unlock();
    return rc;
}
template <class Io> __attribute__((always_inline)) inline int thor_spmi_write_once(Io &io, uint32_t cmd, uint32_t value, thor_spmi_note *note) {
    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;
    io.wdata(value);
    io.command(cmd);
    const int rc = thor_spmi_wait(io, note);
    io.unlock();
    return rc;
}
// A read that counts: the same value from two reads in a row inside one lock hold, within THOR_SPMI_GROUPS groups of THOR_SPMI_GROUP
// reads. pause() sleeps THOR_SPMI_PAUSE_MS between groups. 0, or the last error (THOR_SPMI_RC_UNSTABLE when reads only differed); *value
// is written only on 0.
template <class Io, class Pause> __attribute__((always_inline)) inline int thor_spmi_read_verified(Io &io, Pause &&pause, uint32_t cmd, uint8_t *value,
                                                                                                   thor_spmi_vstat *st) {
    int err = THOR_SPMI_RC_UNSTABLE;
    for (unsigned g = 0; g < THOR_SPMI_GROUPS; ++g) {
        if (g) pause();
        if (!io.lock()) return THOR_SPMI_RC_NOTREADY;
        uint8_t v = 0, last = 0;
        int rc = 0;
        bool same = false;
        for (unsigned n = 0; n < THOR_SPMI_GROUP && !rc && !same; ++n) {
            thor_spmi_note note = {0, 0};
            last = v;
            rc = thor_spmi_read_locked(io, cmd, &v, &note);
            st->early = st->early + note.early;
            if (rc) {st->errors = st->errors + 1u; err = rc;}
            else if (n && v == last) same = true;
            else if (n) st->mismatches = st->mismatches + 1u;
            if (!st->bad && !same && (rc || n))
                st->bad = ((cmd >> 4) & 0xffu) << 16 | static_cast<unsigned>(rc ? rc : THOR_SPMI_RC_UNSTABLE) << 8 | (rc ? note.status & 0xffu : v);
        }
        io.unlock();
        if (same) {*value = v; return 0;}
    }
    return err;
}
#endif

// Peripherals: pm8550 = SPMI SID 1 (DT pmic@1). LPG channel 3 base 0xeb00 (LPG pm8350c_pwm_data) -> PPID 0x1eb; PMIC GPIO 8 at
// 0x8800 + (8 - 1) * 0x100 = 0x8f00 (PCG PMIC_GPIO_ADDRESS_RANGE, gpio@8800) -> PPID 0x18f.
enum {THOR_FAN_LPG, THOR_FAN_GPIO, THOR_FAN_PERIPHS};
#define THOR_FAN_PPID_LPG 0x1ebu
#define THOR_FAN_PPID_GPIO 0x18fu
static inline unsigned thor_fan_ppid(unsigned kind) {return kind == THOR_FAN_LPG ? THOR_FAN_PPID_LPG : kind == THOR_FAN_GPIO ? THOR_FAN_PPID_GPIO : 0xfffu;}
// Registers read through the observer channel (the mode-1 snapshot; nothing else is read).
#define THOR_FAN_LPG_NREAD 10u               // 0x04, 0x05, 0x40..0x47
#define THOR_FAN_GPIO_NREAD 10u              // 0x04, 0x05, 0x40..0x46, 0x4a
static inline unsigned thor_fan_read_off(unsigned kind, unsigned i) {
    if (i < 2u) return 4u + i;
    if (kind == THOR_FAN_LPG) return i < THOR_FAN_LPG_NREAD ? 0x40u + i - 2u : 0x100u;
    if (i < 9u) return 0x40u + i - 2u;
    return i == 9u ? 0x4au : 0x100u;
}
static inline int thor_fan_read_off_ok(unsigned kind, unsigned off) {
    if (kind == THOR_FAN_LPG) return off == 4u || off == 5u || (off >= 0x40u && off <= 0x47u);
    if (kind == THOR_FAN_GPIO) return off == 4u || off == 5u || (off >= 0x40u && off <= 0x46u) || off == 0x4au;
    return 0;
}
static inline int thor_fan_write_off_ok(unsigned kind, unsigned off) {
    if (kind == THOR_FAN_LPG) return off >= 0x41u && off <= 0x47u;
    if (kind == THOR_FAN_GPIO) return off >= 0x40u && off <= 0x46u;
    return 0;
}
// The one SPMI write ThorFan makes is a channel write of len (1 or 2) bytes from offset off through APID apid. Admitted only when the
// APID map word read back for that APID names the PPID of kind, the cnfg owner of that APID is EE 0, the APID is below the arbiter's
// count, and every byte written is on the kind's write list (LPG 0x41..0x47, GPIO 0x40..0x46). Two bytes only for the LPG value pair
// 0x44/0x45 (lpg_apply_pwm_value's regmap_bulk_write of the u16, one extended write with byte count 1 over regmap-spmi).
static inline int thor_fan_spmi_store_ok(unsigned kind, unsigned apid, unsigned apids, uint32_t map, uint32_t owner, unsigned off,
                                         unsigned len) {
    if (kind >= THOR_FAN_PERIPHS || apids > THOR_FAN_ARB_MAX_APIDS || apid >= apids) return 0;
    if (thor_fan_map_ppid(map) != thor_fan_ppid(kind) || (owner & 7u) != THOR_FAN_ARB_EE) return 0;
    if (len == 2u) return kind == THOR_FAN_LPG && off == 0x44u;
    return len == 1u && thor_fan_write_off_ok(kind, off);
}
// An observer-channel command: only an extended single-byte read of a snapshot register of kind, with the APID map naming its PPID.
static inline int thor_fan_obs_cmd_ok(unsigned kind, unsigned apid, unsigned apids, uint32_t map, uint32_t cmd) {
    if (kind >= THOR_FAN_PERIPHS || apids > THOR_FAN_ARB_MAX_APIDS || apid >= apids || thor_fan_map_ppid(map) != thor_fan_ppid(kind)) return 0;
    if ((cmd >> 27) != THOR_FAN_ARB_OP_READL || (cmd & 0x07fff00fu) != 0) return 0;   // opcode, no other field, byte count 0
    return thor_fan_read_off_ok(kind, (cmd >> 4) & 0xffu);
}
// T57: a write needs a verified read of the same bytes first. seen: one bit per offset 0x40..0x47 of the kind, set by a verified read,
// taken by the write. Every write-list offset lies in that range.
static inline unsigned thor_fan_seen_bits(unsigned off, unsigned len) {
    if (off < 0x40u || off > 0x47u || len < 1u || len > 2u || off + len > 0x48u) return 0;
    return (len == 2u ? 3u : 1u) << (off - 0x40u);
}
static inline int thor_fan_seen_ok(unsigned seen, unsigned off, unsigned len) {
    const unsigned need = thor_fan_seen_bits(off, len);
    return need != 0u && (seen & need) == need;
}
// The constant TYPE / SUBTYPE bytes of the two peripherals (every good round since T20). Nothing is planned unless all four match.
#define THOR_FAN_ID_LPG_TYPE 0x13u
#define THOR_FAN_ID_LPG_SUBTYPE 0x0bu
#define THOR_FAN_ID_GPIO_TYPE 0x10u
#define THOR_FAN_ID_GPIO_SUBTYPE 0x13u
static inline int thor_fan_ident_ok(const uint8_t *lpg, const uint8_t *gpio) {
    return lpg[4] == THOR_FAN_ID_LPG_TYPE && lpg[5] == THOR_FAN_ID_LPG_SUBTYPE && gpio[4] == THOR_FAN_ID_GPIO_TYPE &&
           gpio[5] == THOR_FAN_ID_GPIO_SUBTYPE;
}
// The APID of a PPID as ARB _pmic_arb_read_apid_map chooses it: the first mapping, replaced by a later one this EE owns. Returns the
// APID or -1; *count = mappings of the PPID.
static inline int thor_fan_find_apid(const uint32_t *map, const uint32_t *owner, unsigned apids, unsigned ppid, unsigned *count) {
    int apid = -1;
    unsigned n = 0;
    for (unsigned i = 0; i < apids && i < THOR_FAN_ARB_MAX_APIDS; ++i) {
        if (!map[i] || thor_fan_map_ppid(map[i]) != ppid) continue;
        ++n;
        if (apid < 0 || (owner[i] & 7u) == THOR_FAN_ARB_EE) apid = (int)i;
    }
    if (count) *count = n;
    return apid;
}

// ---- LPG (pm8550 = pm8350c data), channel 3 ----
#define THOR_FAN_LPG_SUBTYPE_LPG 0x2u
#define THOR_FAN_LPG_SUBTYPE_PWM 0xbu
#define THOR_FAN_LPG_SUBTYPE_HI_RES 0xcu
#define THOR_FAN_LPG_SUBTYPE_LITE 0x11u
#define THOR_FAN_LPG_SIZE_CLK 0x41u
#define THOR_FAN_LPG_PREDIV_CLK 0x42u
#define THOR_FAN_LPG_TYPE_CONFIG 0x43u
#define THOR_FAN_LPG_VALUE_LO 0x44u
#define THOR_FAN_LPG_VALUE_HI 0x45u
#define THOR_FAN_LPG_ENABLE 0x46u
#define THOR_FAN_LPG_SYNC 0x47u
#define THOR_FAN_LPG_GLITCH 0x20u            // LPG_ENABLE_GLITCH_REMOVAL BIT(5) (the bit set means glitch removal off)
#define THOR_FAN_LPG_EN_OUTPUT 0x80u
#define THOR_FAN_LPG_EN_TRISTATE 0x20u
#define THOR_FAN_LPG_EN_SRC_PWM 0x04u
#define THOR_FAN_PERIOD_NS 40000u            // DT pwms <&pm8550_pwm 3 40000>
#define THOR_FAN_LINUX_PERIOD_NS 39375u      // REF actual period: the computed one must equal it before any LPG write
#define THOR_FAN_NSEC 1000000000ull
struct thor_fan_lpg_freq {unsigned clk_sel, pre_div_sel, pre_div_exp, res_sel; uint64_t period;};
static const unsigned thor_fan_clk_rates[5] = {0, 1024, 32768, 19200000, 76800000};   // LPG :415-416 (hi-res has the 5th)
static const unsigned thor_fan_pre_divs[4] = {1, 3, 5, 6};                            // LPG :417
static const unsigned thor_fan_res[2] = {6, 9};                                       // LPG :418
static const unsigned thor_fan_res_hi[8] = {8, 9, 10, 11, 12, 13, 14, 15};            // LPG :419
static inline unsigned thor_fan_ilog2(uint64_t v) {unsigned r = 0; while (v >>= 1) ++r; return r;}
// lpg_calc_freq, line for line. Returns 0, or -22 (EINVAL) for a period at or below the minimum.
static inline int thor_fan_lpg_calc_freq(unsigned subtype, uint64_t period, struct thor_fan_lpg_freq *out) {
    const int hi = subtype == THOR_FAN_LPG_SUBTYPE_HI_RES;
    const unsigned clk_len = hi ? 5u : 4u, nres = hi ? 8u : 2u;
    const unsigned *res = hi ? thor_fan_res_hi : thor_fan_res;
    const uint64_t max_res = hi ? (1u << 15) : (1u << 9);
    unsigned best_clk = 0, best_div = 0, best_m = 0, best_res = 0;
    uint32_t best_err = 0xffffffffu;
    uint64_t best_period = 0;
    const uint64_t min_period = THOR_FAN_NSEC * ((1u << res[0]) - 1u) / thor_fan_clk_rates[clk_len - 1];
    if (period <= min_period) return -22;
    const uint64_t max_period = THOR_FAN_NSEC * max_res * 6u * (1u << 7) / 1024u;
    if (period > max_period) period = max_period;
    for (unsigned i = 0; i < nres; ++i) {
        const unsigned resolution = (1u << res[i]) - 1u;
        for (unsigned clk = 1; clk < clk_len; ++clk) {
            const uint64_t numerator = period * thor_fan_clk_rates[clk];
            for (unsigned div = 0; div < 4; ++div) {
                const uint64_t denominator = THOR_FAN_NSEC * thor_fan_pre_divs[div] * resolution;
                if (numerator < denominator) continue;
                unsigned m = thor_fan_ilog2(numerator / denominator);
                if (m > 7u) m = 7u;
                const uint64_t actual = (denominator * (1u << m) + thor_fan_clk_rates[clk] - 1u) / thor_fan_clk_rates[clk];
                const uint32_t error = (uint32_t)(period - actual);
                if (error < best_err) {best_err = error; best_div = div; best_m = m; best_clk = clk; best_period = actual; best_res = i;}
            }
        }
    }
    out->clk_sel = best_clk; out->pre_div_sel = best_div; out->pre_div_exp = best_m; out->period = best_period; out->res_sel = best_res;
    return 0;
}
// lpg_calc_duty.
static inline unsigned thor_fan_lpg_calc_duty(unsigned subtype, const struct thor_fan_lpg_freq *f, uint64_t duty) {
    const int hi = subtype == THOR_FAN_LPG_SUBTYPE_HI_RES;
    const unsigned max = (1u << (hi ? thor_fan_res_hi[f->res_sel] : thor_fan_res[f->res_sel])) - 1u;
    const uint64_t val = duty * thor_fan_clk_rates[f->clk_sel] / (THOR_FAN_NSEC * thor_fan_pre_divs[f->pre_div_sel] * (1u << f->pre_div_exp));
    return val < max ? (unsigned)val : max;
}
// lpg_pwm_get_state's period for a register setting (what Linux debugfs prints as "actual").
static inline uint64_t thor_fan_lpg_period(unsigned subtype, const struct thor_fan_lpg_freq *f) {
    const int hi = subtype == THOR_FAN_LPG_SUBTYPE_HI_RES;
    const unsigned res = hi ? thor_fan_res_hi[f->res_sel] : thor_fan_res[f->res_sel];
    const uint64_t clk = thor_fan_clk_rates[f->clk_sel];
    return clk ? (THOR_FAN_NSEC * ((1u << res) - 1u) * thor_fan_pre_divs[f->pre_div_sel] * (1u << f->pre_div_exp) + clk - 1u) / clk : 0;
}
// pwm-fan's duty for a 0..255 value over the DT period (PWMF :221), then lpg_calc_duty.
static inline uint64_t thor_fan_duty_ns(unsigned pwm) {return ((uint64_t)pwm * (THOR_FAN_PERIOD_NS - 1u) + 254u) / 255u;}
// lpg_apply_freq's two values.
static inline unsigned thor_fan_lpg_size_clk(unsigned subtype, const struct thor_fan_lpg_freq *f) {
    switch (subtype) {
    case THOR_FAN_LPG_SUBTYPE_LPG: return f->clk_sel | 0x30u;                   // GENMASK(5, 4)
    case THOR_FAN_LPG_SUBTYPE_PWM: return f->clk_sel | (f->res_sel << 2);        // PWM_SIZE_SELECT_MASK BIT(2)
    case THOR_FAN_LPG_SUBTYPE_HI_RES: return f->clk_sel | (f->res_sel << 4);     // PWM_SIZE_HI_RES_MASK GENMASK(6, 4)
    default: return f->clk_sel | 0x10u;                                          // LPG_LITE and default: BIT(4)
    }
}
static inline unsigned thor_fan_lpg_prediv(const struct thor_fan_lpg_freq *f) {return (f->pre_div_sel << 5) | f->pre_div_exp;}

// A register plan: steps in driver order. kind THOR_FAN_STEP_SET writes value; RMW_SET/RMW_CLR update bits of the current value;
// FORCE always writes (a trigger register or the post-enable value rewrite of lpg_apply_control). The executor skips a SET/RMW step
// whose register already holds the target.
enum {THOR_FAN_STEP_SET, THOR_FAN_STEP_RMW_SET, THOR_FAN_STEP_RMW_CLR, THOR_FAN_STEP_FORCE_IF_EN, THOR_FAN_STEP_FORCE};
struct thor_fan_step {uint8_t op, off, value, value2, len;};   // len 2: off and off + 1 in one write (value, value2)
#define THOR_FAN_MAX_STEPS 16u
static inline unsigned thor_fan_put2(struct thor_fan_step *s, unsigned n, unsigned op, unsigned off, unsigned value, unsigned value2,
                                     unsigned len) {
    if (n < THOR_FAN_MAX_STEPS) {s[n].op = (uint8_t)op; s[n].off = (uint8_t)off; s[n].value = (uint8_t)value; s[n].value2 = (uint8_t)value2;
                                 s[n].len = (uint8_t)len; ++n;}
    return n;
}
static inline unsigned thor_fan_put(struct thor_fan_step *s, unsigned n, unsigned op, unsigned off, unsigned value) {
    return thor_fan_put2(s, n, op, off, value, 0, 1);
}
// lpg_apply for a plain PWM channel (no LUT, no SDAM, no dtest; DT has none): disable_glitch, apply_freq (if enabled), apply_pwm_value
// (if enabled), apply_control (+ value again if enabled), apply_sync, enable_glitch. FORCE_IF_EN: the value rewrite after control
// (LPG :719-724 hardware bug note), made whenever the value or the control register was written earlier in the same pass
// (thor_fan_step_arms); mainline makes every write unconditionally, here a write whose register already holds its value is skipped.
static inline unsigned thor_fan_lpg_plan(unsigned subtype, const struct thor_fan_lpg_freq *f, int enabled, unsigned value,
                                         struct thor_fan_step *s) {
    unsigned n = 0;
    n = thor_fan_put(s, n, THOR_FAN_STEP_RMW_SET, THOR_FAN_LPG_TYPE_CONFIG, THOR_FAN_LPG_GLITCH);
    if (enabled) {
        n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_LPG_SIZE_CLK, (uint8_t)thor_fan_lpg_size_clk(subtype, f));
        n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_LPG_PREDIV_CLK, (uint8_t)thor_fan_lpg_prediv(f));
        n = thor_fan_put2(s, n, THOR_FAN_STEP_SET, THOR_FAN_LPG_VALUE_LO, value & 0xffu, value >> 8, 2);
    }
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_LPG_ENABLE,
                                    (uint8_t)(THOR_FAN_LPG_EN_TRISTATE | (enabled ? THOR_FAN_LPG_EN_OUTPUT : 0u) | THOR_FAN_LPG_EN_SRC_PWM));
    if (enabled) {
        n = thor_fan_put2(s, n, THOR_FAN_STEP_FORCE_IF_EN, THOR_FAN_LPG_VALUE_LO, value & 0xffu, value >> 8, 2);
    }
    n = thor_fan_put(s, n, THOR_FAN_STEP_FORCE, THOR_FAN_LPG_SYNC, 1u);
    n = thor_fan_put(s, n, THOR_FAN_STEP_RMW_CLR, THOR_FAN_LPG_TYPE_CONFIG, THOR_FAN_LPG_GLITCH);
    return n;
}
static inline int thor_fan_lpg_subtype_known(unsigned subtype) {
    return subtype == THOR_FAN_LPG_SUBTYPE_LPG || subtype == THOR_FAN_LPG_SUBTYPE_PWM || subtype == THOR_FAN_LPG_SUBTYPE_HI_RES ||
           subtype == THOR_FAN_LPG_SUBTYPE_LITE;
}

// ---- PMIC GPIO 8 (fan-pwm-active-state: func1, input-disable, output-enable, output-low, bias-disable, power-source 1) ----
#define THOR_FAN_GPIO_TYPE 0x10u
#define THOR_FAN_GPIO_MODE 0x40u
#define THOR_FAN_GPIO_VIN 0x41u
#define THOR_FAN_GPIO_PULL 0x42u
#define THOR_FAN_GPIO_DIG_IN 0x43u
#define THOR_FAN_GPIO_OUT_SRC 0x44u
#define THOR_FAN_GPIO_DIG_OUT 0x45u
#define THOR_FAN_GPIO_EN 0x46u
#define THOR_FAN_GPIO_ATEST 0x4au
#define THOR_FAN_GPIO_FUNC1 2u                 // PMIC_GPIO_FUNC_INDEX_FUNC1
#define THOR_FAN_GPIO_POWER_SOURCE 1u
#define THOR_FAN_GPIO_PULL_DISABLE 5u
struct thor_fan_pad {int lv_mv; unsigned num_sources, out_value, function, dir, power_source, pullup, dtest, strength, buffer, atest;
                     int input_enabled, output_enabled, analog_pass;};
static inline unsigned thor_fan_ffs(unsigned v) {for (unsigned i = 0; i < 32; ++i) if (v & (1u << i)) return i + 1u; return 0;}
// pmic_gpio_populate from register values r[off] (0x04, 0x05, 0x40..0x46, 0x4a). Returns 0, or a negative step for a refusal.
static inline int thor_fan_gpio_populate(const uint8_t *r, struct thor_fan_pad *p) {
    struct thor_fan_pad z = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    *p = z;
    if (r[0x04] != THOR_FAN_GPIO_TYPE) return -1;
    switch (r[0x05]) {
    case 0x1: case 0x5: p->num_sources = 4; break;
    case 0x9: case 0xd: p->num_sources = 8; break;
    case 0x10: p->num_sources = 1; p->lv_mv = 1; break;
    case 0x11: case 0x12: case 0x14: p->num_sources = 2; p->lv_mv = 1; break;
    case 0x13: case 0x15: p->num_sources = 3; p->lv_mv = 1; break;
    default: return -2;
    }
    if (p->lv_mv) {
        p->out_value = !!(r[THOR_FAN_GPIO_OUT_SRC] & 0x80u);
        p->function = r[THOR_FAN_GPIO_OUT_SRC] & 0xfu;
        p->dir = r[THOR_FAN_GPIO_MODE] & 0x3u;
    } else {
        p->out_value = r[THOR_FAN_GPIO_MODE] & 1u;
        p->dir = (r[THOR_FAN_GPIO_MODE] >> 4) & 0x7u;
        p->function = (r[THOR_FAN_GPIO_MODE] >> 1) & 0x7u;
    }
    switch (p->dir) {
    case 0: p->input_enabled = 1; break;
    case 1: p->output_enabled = 1; break;
    case 2: p->input_enabled = 1; p->output_enabled = 1; break;
    case 3: if (!p->lv_mv) return -3; p->analog_pass = 1; break;
    default: return -4;
    }
    p->power_source = r[THOR_FAN_GPIO_VIN] & 0x7u;
    p->pullup = r[THOR_FAN_GPIO_PULL] & 0x7u;
    if (p->lv_mv && (r[THOR_FAN_GPIO_DIG_IN] & 0x80u)) p->dtest = (r[THOR_FAN_GPIO_DIG_IN] & 0x7u) + 1u;
    else if (!p->lv_mv) p->dtest = thor_fan_ffs(r[THOR_FAN_GPIO_DIG_IN]);
    else p->dtest = 0;
    p->strength = r[THOR_FAN_GPIO_DIG_OUT] & 0x3u;
    p->buffer = (r[THOR_FAN_GPIO_DIG_OUT] >> 4) & 0x3u;
    if (p->lv_mv) p->atest = (r[THOR_FAN_GPIO_ATEST] & 0x3u) + 1u;
    return 0;
}
// Departures from mainline, both refusals (no write at all): a pad read in analog pass-through (set_mux/config_set would keep it there,
// PCG :336-337 :614-615, so the PWM would never reach the pin) -> -6; everything else follows mainline, including the dtest buffer and
// drive strength/buffer type kept as read (the DT state names neither). An atest register (0x4a) with bits above 1:0 set would make the
// plan rewrite 0x4a, which is not on the write list; thor_fan_plan_check then refuses the whole plan.
static inline unsigned thor_fan_gpio_mode_val(const struct thor_fan_pad *p) {
    return p->analog_pass ? 3u : (p->output_enabled && p->input_enabled) ? 2u : p->output_enabled ? 1u : 0u;
}
// The mode/source writes shared by set_mux (PCG :336-373) and config_set (PCG :614-651).
static inline unsigned thor_fan_gpio_mode_steps(const struct thor_fan_pad *p, struct thor_fan_step *s, unsigned n) {
    const unsigned val = thor_fan_gpio_mode_val(p);
    if (p->lv_mv) {
        n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_MODE, (uint8_t)val);
        n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_ATEST, (uint8_t)(p->atest - 1u));
        n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_OUT_SRC, (uint8_t)((p->out_value << 7) | (p->function & 0xfu)));
    } else {
        n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_MODE, (uint8_t)((val << 4) | (p->function << 1) | (p->out_value & 1u)));
    }
    return n;
}
// The pinctrl core applies the state's mux setting, then its config setting (pinctrl_commit_state; pinconf_generic_dt_node_to_map
// puts the function first). Returns the step count, or a negative refusal.
static inline int thor_fan_gpio_plan(const uint8_t *r, struct thor_fan_step *s) {
    struct thor_fan_pad p;
    const int rc = thor_fan_gpio_populate(r, &p);
    if (rc) return rc;
    if (p.analog_pass) return -6;
    unsigned n = 0;
    // set_mux(func1): non-LV/MV subtypes have func1 at the same index (only FUNC3/4 and DTESTx are remapped, PCG :323-332).
    p.function = THOR_FAN_GPIO_FUNC1;
    n = thor_fan_gpio_mode_steps(&p, s, n);
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_EN, 0x80u);   // is_enabled (populate sets it) << 7
    // config_set: is_enabled = true; input-disable, output-enable, output-low (output_enabled, out_value 0), bias-disable, power-source 1.
    if (THOR_FAN_GPIO_POWER_SOURCE >= p.num_sources) return -5;
    p.input_enabled = 0; p.output_enabled = 1; p.out_value = 0; p.pullup = THOR_FAN_GPIO_PULL_DISABLE; p.power_source = THOR_FAN_GPIO_POWER_SOURCE;
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_VIN, (uint8_t)p.power_source);
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_PULL, (uint8_t)p.pullup);
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_DIG_OUT, (uint8_t)((p.buffer << 4) | p.strength));
    const unsigned dig_in = !p.dtest ? 0u : p.lv_mv ? ((p.dtest - 1u) | 0x80u) : (1u << (p.dtest - 1u));
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_DIG_IN, (uint8_t)dig_in);
    n = thor_fan_gpio_mode_steps(&p, s, n);
    n = thor_fan_put(s, n, THOR_FAN_STEP_SET, THOR_FAN_GPIO_EN, 0x80u);
    return (int)n;
}
// The target of one step against the current register value(s) (cur = byte at off | byte at off + 1 << 8 for a 2-byte step), and
// whether the executor writes it (control_written: the enable register was written earlier in the same pass).
static inline unsigned thor_fan_step_target(const struct thor_fan_step *s, unsigned cur) {
    if (s->len == 2u) return s->value | (unsigned)s->value2 << 8;
    if (s->op == THOR_FAN_STEP_RMW_SET) return (cur | s->value) & 0xffu;
    if (s->op == THOR_FAN_STEP_RMW_CLR) return cur & ~(unsigned)s->value & 0xffu;
    return s->value;
}
static inline int thor_fan_step_writes(const struct thor_fan_step *s, unsigned cur, int control_written) {
    if (s->op == THOR_FAN_STEP_FORCE) return 1;
    if (s->op == THOR_FAN_STEP_FORCE_IF_EN && control_written) return 1;
    return thor_fan_step_target(s, cur) != (cur & (s->len == 2u ? 0xffffu : 0xffu));
}
// A written step that arms the FORCE_IF_EN rewrite: the LPG enable/control register or the value pair.
static inline int thor_fan_step_arms(unsigned kind, unsigned off) {
    return kind == THOR_FAN_LPG && (off == THOR_FAN_LPG_ENABLE || off == THOR_FAN_LPG_VALUE_LO);
}
static inline unsigned thor_fan_step_cur(const struct thor_fan_step *s, const uint8_t *reg) {
    return reg[s->off] | (s->len == 2u ? (unsigned)reg[(uint8_t)(s->off + 1u)] << 8 : 0u);
}
// Dry run over a shadow of the registers: 0 when every write the plan would make is on kind's write list; otherwise the first
// offending offset (| 0x100). The executor runs this first and makes no write at all when it fails.
static inline unsigned thor_fan_plan_check(unsigned kind, const struct thor_fan_step *s, unsigned n, const uint8_t *shadow_in) {
    uint8_t shadow[256];
    for (unsigned i = 0; i < 256; ++i) shadow[i] = shadow_in[i];
    int control = 0;
    for (unsigned i = 0; i < n; ++i) {
        const unsigned cur = thor_fan_step_cur(&s[i], shadow);
        if (!thor_fan_step_writes(&s[i], cur, control)) continue;
        if (!thor_fan_write_off_ok(kind, s[i].off) || (s[i].len == 2u && (kind != THOR_FAN_LPG || s[i].off != THOR_FAN_LPG_VALUE_LO)) ||
            (s[i].len != 1u && s[i].len != 2u)) return 0x100u | s[i].off;
        const unsigned t = thor_fan_step_target(&s[i], cur);
        shadow[s[i].off] = (uint8_t)t;
        if (s[i].len == 2u) shadow[(uint8_t)(s[i].off + 1u)] = (uint8_t)(t >> 8);
        if (thor_fan_step_arms(kind, s[i].off)) control = 1;
    }
    return 0;
}

// ---- Tachometer ----
#define THOR_FAN_PPR 4u                       // pulses-per-revolution
#define THOR_FAN_TACH_PERIOD_MS 10000u        // the window busy-polls: 1 % of one CPU
#define THOR_FAN_TACH_WINDOW_US 100000u
#define THOR_FAN_TACH_RECHECK_MS 2000u        // after a window that read 0 rpm while the fan should turn
#define THOR_FAN_TACH_RECHECK_DUTY 45u        // ThorThermalGuard.h THOR_GUARD_FAN_DUTY_MIN (host test checks)
// Time to the next window. The guard calls three zero windows in a row a fan fault: about 4 s after the first one, not 20 s.
static inline uint32_t thor_fan_tach_gap_ms(uint32_t duty, uint32_t rpm) {
    return duty >= THOR_FAN_TACH_RECHECK_DUTY && rpm == 0u ? THOR_FAN_TACH_RECHECK_MS : THOR_FAN_TACH_PERIOD_MS;
}
#define THOR_FAN_TACH_POLL_US 100u
// rpm from the falling edges of one window: (edges - 1) pulses between the first and the last edge. 0 with fewer than 2 edges.
static inline uint32_t thor_fan_rpm(uint32_t edges, uint64_t first_us, uint64_t last_us) {
    if (edges < 2u || last_us <= first_us) return 0;
    return (uint32_t)(((uint64_t)(edges - 1u) * 60000000ull) / ((uint64_t)THOR_FAN_PPR * (last_us - first_us)));
}
struct thor_fan_edges {uint32_t edges; uint64_t first_us, last_us; int prev;};
static inline void thor_fan_edges_init(struct thor_fan_edges *e, int level) {e->edges = 0; e->first_us = 0; e->last_us = 0; e->prev = level;}
static inline void thor_fan_edges_sample(struct thor_fan_edges *e, int level, uint64_t t_us) {
    if (e->prev && !level) {if (!e->edges) e->first_us = t_us; e->last_us = t_us; ++e->edges;}
    e->prev = level;
}

// ---- Curve (thor-fan=3) ----
#define THOR_FAN_LEVELS 8u
static const unsigned thor_fan_cooling[THOR_FAN_LEVELS] = {0, 30, 45, 60, 70, 90, 120, 150};   // DT cooling-levels
#define THOR_FAN_TRIPS 8u
#define THOR_FAN_TRIP0_MC 50000
#define THOR_FAN_TRIP_STEP_MC 5000
#define THOR_FAN_HYST_MC 4000
#define THOR_FAN_FAILSAFE_DUTY 150u
#define THOR_FAN_STALE_MS 3000u
#define THOR_FAN_TICK_MS 1000u
#define THOR_FAN_DUTY_DEFAULT 51u
#define THOR_FAN_DUTY_MAX 150u
#define THOR_FAN_THERMAL_GROUPS 8u            // ThermalProbe.h THERMAL_GROUPS (host test checks)
#define THOR_FAN_TEMP_NONE INT32_MIN          // ThermalProbe.h THERMAL_NONE
static inline int32_t thor_fan_trip_mc(unsigned i) {return THOR_FAN_TRIP0_MC + (int32_t)i * THOR_FAN_TRIP_STEP_MC;}
// Crossed trips with hysteresis (thermal core: crossed at temp >= trip, uncrossed below trip - hysteresis). Trips rise in order, so the
// crossed set is a prefix of length n. Level = n capped at 7 (map k -> cooling states <k k+1>, upper k+1, max state 7).
struct thor_fan_curve {unsigned crossed; int valid; uint32_t last_valid_ms; uint32_t last_samples; int failsafe;};
static inline void thor_fan_curve_init(struct thor_fan_curve *c) {c->crossed = 0; c->valid = 0; c->last_valid_ms = 0; c->last_samples = 0; c->failsafe = 1;}
static inline unsigned thor_fan_crossed(unsigned crossed, int32_t mc) {
    while (crossed < THOR_FAN_TRIPS && mc >= thor_fan_trip_mc(crossed)) ++crossed;
    while (crossed > 0 && mc < thor_fan_trip_mc(crossed - 1u) - THOR_FAN_HYST_MC) --crossed;
    return crossed;
}
static inline unsigned thor_fan_level(unsigned crossed) {return crossed < THOR_FAN_LEVELS - 1u ? crossed : THOR_FAN_LEVELS - 1u;}
// The hottest of the groups, THOR_FAN_TEMP_NONE when none has a reading.
static inline int32_t thor_fan_hottest(const int32_t *now, unsigned n) {
    int32_t h = THOR_FAN_TEMP_NONE;
    for (unsigned i = 0; i < n; ++i) if (now[i] != THOR_FAN_TEMP_NONE && (h == THOR_FAN_TEMP_NONE || now[i] > h)) h = now[i];
    return h;
}
// One tick. ready: thermal probe sampled at least once (native_thermal_info[0] == 2); samples: its sample counter; hottest: the hottest
// group. A reading counts as valid only when the counter moved since the last tick and the value is a temperature. Fail-safe (duty
// 150) when thermal is not ready, or no valid reading for THOR_FAN_STALE_MS (or none yet). Returns the duty (0..255).
static inline unsigned thor_fan_curve_step(struct thor_fan_curve *c, uint32_t now_ms, int ready, uint32_t samples, int32_t hottest) {
    if (ready && samples != c->last_samples && hottest != THOR_FAN_TEMP_NONE) {
        c->crossed = thor_fan_crossed(c->crossed, hottest);
        c->valid = 1;
        c->last_valid_ms = now_ms;
    }
    c->last_samples = samples;
    c->failsafe = !ready || !c->valid || (uint32_t)(now_ms - c->last_valid_ms) >= THOR_FAN_STALE_MS;
    return c->failsafe ? THOR_FAN_FAILSAFE_DUTY : thor_fan_cooling[thor_fan_level(c->crossed)];
}

// ---- Armada's three curves (thor-fan-curve=1 with thor-fan=3; default 0 keeps the trips above) ----
// /usr/share/armada/power-profiles.conf and armada-powerd fan_tick, read on the device 2026-12-28: linear between the points, value
// rounded to a multiple of 8 (half to even), 51 at least; every 3 s the temperature is averaged half and half with the last one and the
// duty moves by at most 36 up or 6 down. Difference: Armada averages its three hottest sensors, this takes the hottest group.
#define THOR_FAN_CV_POINTS 7u
#define THOR_FAN_CV_MIN 51u
#define THOR_FAN_CV_MAX 255u
#define THOR_FAN_CV_UP 36u
#define THOR_FAN_CV_DOWN 6u
#define THOR_FAN_CV_TICK_MS 3000u
struct thor_fan_point {uint8_t c, duty;};
// By kern.thor_perf_mode: 0 auto = moderate, 1 low power = relaxed, 2 high power = aggressive; anything else as 0.
static const struct thor_fan_point thor_fan_cv[3][THOR_FAN_CV_POINTS] = {
    {{0, 51}, {55, 51}, {72, 77}, {78, 102}, {84, 153}, {90, 204}, {96, 255}},
    {{0, 51}, {65, 51}, {76, 77}, {82, 102}, {88, 153}, {94, 204}, {98, 255}},
    {{0, 51}, {45, 51}, {66, 77}, {74, 102}, {80, 153}, {85, 204}, {90, 255}},
};
static inline unsigned thor_fan_cv_target(unsigned mode, int32_t mc) {
    const struct thor_fan_point *p = thor_fan_cv[mode < 3u ? mode : 0u];
    const int32_t c = mc / 1000;
    if (c <= p[0].c) return THOR_FAN_CV_MIN;
    if (c >= p[THOR_FAN_CV_POINTS - 1u].c) return THOR_FAN_CV_MAX;
    unsigned i = 1;
    while (c > p[i].c) ++i;
    const unsigned span = (unsigned)(p[i].c - p[i - 1u].c), den = 8u * span;
    const unsigned num = p[i - 1u].duty * span + (unsigned)(p[i].duty - p[i - 1u].duty) * ((unsigned)c - p[i - 1u].c);
    unsigned q = num / den;
    const unsigned rest = num % den;
    if (2u * rest > den || (2u * rest == den && (q & 1u))) ++q;
    const unsigned d = q * 8u;
    return d < THOR_FAN_CV_MIN ? THOR_FAN_CV_MIN : (d > THOR_FAN_CV_MAX ? THOR_FAN_CV_MAX : d);
}
struct thor_fan_cv_state {int have; int32_t smooth_mc; uint32_t at_ms; unsigned duty;};
// One tick after thor_fan_curve_step, which decides the fail-safe. In the fail-safe the duty is 150 or the last one if that is higher.
static inline unsigned thor_fan_cv_step(struct thor_fan_cv_state *s, uint32_t now_ms, int failsafe, unsigned mode, int32_t mc) {
    if (failsafe) {
        if (s->duty < THOR_FAN_FAILSAFE_DUTY) s->duty = THOR_FAN_FAILSAFE_DUTY;
        s->have = 0;
        return s->duty;
    }
    if (mc == THOR_FAN_TEMP_NONE || (s->have && (uint32_t)(now_ms - s->at_ms) < THOR_FAN_CV_TICK_MS)) return s->duty;
    s->smooth_mc = s->have ? s->smooth_mc / 2 + mc / 2 : mc;
    s->have = 1;
    s->at_ms = now_ms;
    const unsigned want = thor_fan_cv_target(mode, s->smooth_mc);
    if (want > s->duty) s->duty = want - s->duty > THOR_FAN_CV_UP ? s->duty + THOR_FAN_CV_UP : want;
    else s->duty = s->duty - want > THOR_FAN_CV_DOWN ? s->duty - THOR_FAN_CV_DOWN : want;
    if (s->duty < THOR_FAN_CV_MIN) s->duty = THOR_FAN_CV_MIN;
    return s->duty;
}

// ---- native_thor_fan[] layout ([thor fan] rows; BootLog.c, log-power group via log_tags "thor fan") ----
#define THOR_FAN_WLOG_FIRST 24u              // the first PMIC writes, kept in order
#define THOR_FAN_WLOG_LAST 8u                // the last PMIC writes (ring)
enum {
    TF_STATE,       // 0 never ran; 1 thread started; 2 running (loop); negative: stopped (ThorFan.cpp)
    TF_MODE, TF_T_MS, TF_FLAGS,
    TF_DUTY_ARG,    // thor-fan-duty after clamp (mode 2), or 150 (mode 3 start)
    TF_DUTY,        // duty (0..255) the LPG holds now (0 before any LPG write)
    TF_PWMVAL,      // its LPG value
    TF_FREQ,        // clk_sel | pre_div_sel << 8 | exp << 16 | res_sel << 24
    TF_PERIOD,      // computed period ns
    TF_T109_CTL0, TF_T109_IO0, TF_T109_CTL1, TF_T109_IO1, TF_T13_CTL0, TF_T13_IO0, TF_T13_CTL1, TF_T13_IO1,
    TF_VER, TF_APIDS,
    TF_APID,        // 2: per kind (LPG, GPIO), -1 none
    TF_MAP = TF_APID + 2, TF_OWNER = TF_MAP + 2, TF_NMAP = TF_OWNER + 2,
    TF_SPMI_ERR = TF_NMAP + 2,   // SPMI step that stopped (0 none)
    TF_SNAP_LPG,    // 10 words: 0x04, 0x05, 0x40..0x47 (byte, or 0x100 | rc when the read failed; 0x200 not read)
    TF_SNAP_GPIO = TF_SNAP_LPG + THOR_FAN_LPG_NREAD,   // 10 words: 0x04, 0x05, 0x40..0x46, 0x4a
    TF_WN = TF_SNAP_GPIO + THOR_FAN_GPIO_NREAD,        // PMIC writes made
    TF_WLOG,        // THOR_FAN_WLOG_FIRST x 2 words, then THOR_FAN_WLOG_LAST x 2 words (ring at TF_WN % 8)
    TF_TN = TF_WLOG + 2 * (THOR_FAN_WLOG_FIRST + THOR_FAN_WLOG_LAST),
    TF_RPM, TF_RPM_MIN, TF_RPM_MAX, TF_EDGES, TF_SPAN_US, TF_ZERO, TF_POLLS,
    TF_LEVEL, TF_TEMP, TF_FS, TF_FS_SECS, TF_CHG, TF_TICKS, TF_NOTREADY,
    TF_LVL_SECS,    // 8 counts
    TF_REF_TLMM = TF_LVL_SECS + THOR_FAN_LEVELS, TF_REF_SPMI, TF_REF_OBS, TF_RBMIS, TF_WERR,
    // T57 (Q row)
    TF_TRIES,       // configuration attempts (mode 2/3): 1 + retries
    TF_TRY_MS,      // uptime of the latest attempt
    TF_ERR1,        // TF_SPMI_ERR of the first failed attempt (0 none)
    TF_VERR, TF_VMIS, TF_VEARLY,   // verified reads: single reads that failed / differed, DONE seen at the first status load
    TF_VBAD,        // the first of those: kind << 24 | off << 16 | rc << 8 | status or value byte
    TF_LOCKS, TF_LOCK_BUSY,        // thor_spmi_lock: taken / found held by the other thread (both threads)
    TF_WORDS
};
#define THOR_FAN_WORDS 160u
// TF_FLAGS
#define THOR_FAN_F_TLMM 0x1u          // TLMM pages mapped
#define THOR_FAN_F_ARB 0x2u           // arbiter v7 read, both APIDs found
#define THOR_FAN_F_SNAP 0x4u          // both snapshots read without error
#define THOR_FAN_F_GPIO 0x8u          // GPIO 8 plan executed
#define THOR_FAN_F_LPG 0x10u          // LPG plan executed (enabled, duty)
#define THOR_FAN_F_SUPPLY 0x20u       // 109 stores made
#define THOR_FAN_F_TACH 0x40u         // 13 store made
#define THOR_FAN_F_NOPLAN 0x100u      // mode 2/3: no PMIC write (reason in TF_SPMI_ERR)
#define THOR_FAN_F_HELD 0x200u        // mode 2/3: a step failed after writes began; the LPG is left as read back
#define THOR_FAN_F_GAVEUP 0x400u      // mode 2/3: the first configuration failed on every attempt (ThorThermalGuard: fan fault)
// The first configuration (snapshot, both plans, first duty) is retried while it ends in NOPLAN or HELD: one attempt per
// THOR_FAN_RETRY_MS, THOR_FAN_RETRIES after the first. A later duty change that fails is not retried (HELD, as before T57).
#define THOR_FAN_RETRY_MS 5000u
#define THOR_FAN_RETRIES 12u
static inline int thor_fan_unconfigured(unsigned mode, uint32_t flags) {
    return mode >= 2u && !(flags & THOR_FAN_F_LPG) && (flags & (THOR_FAN_F_NOPLAN | THOR_FAN_F_HELD)) != 0u;
}
static inline int thor_fan_retry_due(unsigned mode, uint32_t flags, uint32_t tries, uint32_t now_ms, uint32_t last_ms) {
    return thor_fan_unconfigured(mode, flags) && tries <= THOR_FAN_RETRIES && now_ms - last_ms >= THOR_FAN_RETRY_MS;
}
static inline int thor_fan_gave_up(unsigned mode, uint32_t flags, uint32_t tries) {
    return thor_fan_unconfigured(mode, flags) && tries > THOR_FAN_RETRIES;
}
// TF_SPMI_ERR: 1..7 arbOpen step; 0x1r / 0x2r / 0x4r a plan's read failed (before the plan / at a step / read-back), 0x3r a write
// failed, r = THOR_SPMI_RC_*; 0x50 LPG not ready; 0x61..0x66 GPIO plan refused; 0x70..0x72 LPG subtype / frequency / period; 0x73
// TYPE/SUBTYPE mismatch; 0x8r snapshot read failed; 0x90 no channel page; 0x11xx plan writes an offset off the list.
#define THOR_FAN_ERR_IDENT 0x73u
#define THOR_FAN_ERR_SNAP 0x80u
#define THOR_FAN_ERR_CHN 0x90u
// One write log entry: w0 = ppid << 20 | off << 12 | rc << 8 | readback; w1 = old | new << 8 | uptime s << 16. A 2-byte write (LPG
// 0x44/0x45) logs two entries, off and off + 1, with the same rc and time.
static inline void thor_fan_wlog_pack(volatile uint32_t *e, unsigned ppid, unsigned off, unsigned rc, unsigned old, unsigned nw,
                                      unsigned rb, uint32_t ms) {
    e[0] = (ppid & 0xfffu) << 20 | (off & 0xffu) << 12 | (rc & 0xfu) << 8 | (rb & 0xffu);
    e[1] = (old & 0xffu) | (nw & 0xffu) << 8 | ((ms / 1000u) & 0xffffu) << 16;
}
// Rows (BootLog.c, tag "thor fan" in log_tags under LogPower). S: mode, state, start ms, flags, duty requested/held, LPG value,
// freq (clk | prediv << 8 | exp << 16 | res << 24), period ns. T: TLMM 109 and 13 CTL/IO before > after. A: arbiter version, APID count,
// per kind the APID (-1 none), its map word, cnfg owner, mappings of the PPID; err = SPMI step that stopped. L/G: the observer snapshot
// (byte, 1xx = read failed with rc xx, 200 = not read). Wf<r>/Wl<r>: PMIC writes, first 24 in order and last 8 (ring), 8 per row, each
// " PPIDOFF:old>new=readback@s" or " PPIDOFF:old>new!rc@s". R: tach windows, latest rpm, min, max, edges and first..last span us of
// the latest window, windows with 0 rpm, polls in the latest window. C/H: mode 3 level, hottest mC, duty, fail-safe now, fail-safe
// seconds, duty changes, ticks, ticks with thermal not ready; H seconds per level 0..7. X: refused TLMM stores, refused SPMI writes,
// refused observer commands, read-back mismatches, failed writes. Q (T57): configuration attempts, uptime ms of the latest, the first
// failed attempt's error, the error now (0 configured), verified-read counters (failed / differing single reads, early DONE), the
// first bad read (kind << 24 | off << 16 | rc << 8 | byte), arbiter lock taken / found busy.
#define THOR_FAN_S_FMT "[thor fan] S mode=%u st=%d t=%u fl=%x duty=%u/%u val=%u freq=%x per=%u"
#define THOR_FAN_T_FMT "[thor fan] T 109 %x/%x>%x/%x 13 %x/%x>%x/%x"
#define THOR_FAN_A_FMT "[thor fan] A ver=%x apids=%u lpg %d map=%x own=%x n=%u gpio %d map=%x own=%x n=%u err=%d"
#define THOR_FAN_L_FMT "[thor fan] L 04=%x 05=%x 40=%x 41=%x 42=%x 43=%x 44=%x 45=%x 46=%x 47=%x"
#define THOR_FAN_G_FMT "[thor fan] G 04=%x 05=%x 40=%x 41=%x 42=%x 43=%x 44=%x 45=%x 46=%x 4a=%x"
#define THOR_FAN_W_HEAD "[thor fan] W%c%u n=%u:"
#define THOR_FAN_W_ITEM " %03x%02x:%02x>%02x=%02x@%u"
#define THOR_FAN_W_FAIL " %03x%02x:%02x>%02x!%x@%u"
#define THOR_FAN_R_FMT "[thor fan] R n=%u rpm=%u min=%u max=%u edges=%u span=%u zero=%u polls=%u"
#define THOR_FAN_C_FMT "[thor fan] C lvl=%u t=%d duty=%u fs=%u fss=%u chg=%u ticks=%u nr=%u"
#define THOR_FAN_H_FMT "[thor fan] H s=%u,%u,%u,%u,%u,%u,%u,%u"
#define THOR_FAN_X_FMT "[thor fan] X ref tlmm=%u spmi=%u obs=%u rbmis=%u werr=%u"
#define THOR_FAN_Q_FMT "[thor fan] Q try=%u at=%u e1=%x err=%x rerr=%u mis=%u early=%u bad=%x lk=%u/%u"
#define THOR_FAN_W_PER_ROW 8u
#endif
