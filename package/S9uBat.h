/* S9uBat.h (power1a, B4b110; mac-gpu/power1a/NOTES.md 2): the decisions behind the battery ShengBattery.cpp publishes from the SM5714
 * readings ButtonProbe.cpp's fgThread takes (boot argument fg=1). Pure C, no hardware access: host-tested by power1a/test/battest.c.
 *
 * Conversions as the Ubuntu port's sm5714_battery.c (agcarbajo b962a455, mac-gpu/power1/ref/ubuntu): SOC is Q8.8 percent (rounded here,
 * as ShengBattery.cpp did since fg4), VBAT 2700 mV +- (raw & 0x7fff) * 10 / 109 (bit 15 the sign), current sign-magnitude
 * (raw & 0x7fff) * 1000 / 2044 mA (bit 15 set = discharging), OCV (raw * 1000) >> 11 mV. The status word is STATUS1 | STATUS2 << 8 of the
 * charger at 0x49 (bit 0 VBUS_POK, bit 11 CHG_ON, bit 13 TOPOFF).
 *
 * Poll: s9u_bat_next() after every poll returns the seconds to the next one and never 0, so the thread never stops. Consecutive errors
 * (reset by a good poll) up to S9U_BAT_CERR_MAX - 1 keep the normal interval; from S9U_BAT_CERR_MAX on every wait is S9U_BAT_BACKOFF_S
 * (B4b109 and earlier: the thread returned after 8 errors counted over the whole boot, and macOS kept the last reading without a sign).
 * Intervals from the last good reading: S9U_BAT_POLL_LOW_S at or below S9U_BAT_LOW_PCT or S9U_BAT_LOW_MV, S9U_BAT_POLL_BATT_S on battery
 * power, S9U_BAT_POLL_AC_S on external power (and before the first good reading).
 *
 * Low battery: s9u_bat_lb() = warn | critical << 1, both 0 while external power is connected.
 * Stale: a published reading older than S9U_BAT_STALE_S (or none) is stale: ShengBattery.cpp sets ErrorCondition = StaleGauge.
 *
 * native_s9u_bat[16] (defined in ButtonProbe.cpp, beside native_fg_stats): [0] 1 = fgStart ran (record v1), [1] OCV raw, [2] VBAT_AVG raw,
 * [3] uptime s of the last good reading (0 none), [4] consecutive errors, [5] backoff waits, [6] the wait before the next poll s, [7] the
 * last poll's code (0 good). Written by ShengBattery.cpp: [8] AppleRawExternalConnected as published (-1 not yet), [9] warn | critical << 1
 * as published, [10] uptime of the last [9] change, [11] 1 while ErrorCondition StaleGauge is set, [12] age of the reading at the last
 * timer tick s (-1 none), [13] stale changes, [14] DesignCapacity as published (0 not yet), [15] (ButtonProbe.cpp) the first good
 * SOC raw | 0x10000 (0 none), the macOS side of the cross-OS comparison with the Ubuntu reading taken before the boot.
 */
#ifndef S9U_BAT_H
#define S9U_BAT_H
#include <stdint.h>

enum {
    S9U_BAT_STALE_S = 120,
    S9U_BAT_CERR_MAX = 8,
    S9U_BAT_BACKOFF_S = 60,
    S9U_BAT_POLL_LOW_S = 10,
    S9U_BAT_POLL_BATT_S = 15,
    S9U_BAT_POLL_AC_S = 30,
    S9U_BAT_LOW_PCT = 15,
    S9U_BAT_LOW_MV = 3600,
    S9U_BAT_WARN_PCT = 10,
    S9U_BAT_CRIT_PCT = 5,
    S9U_BAT_DESIGN_MAH = 9800,   /* DT simple-battery charge-full-design-microamp-hours 9800000 (power1/raw/u1.out) */
};

static inline int s9u_bat_pct(uint32_t soc) {
    const int p = (int)(((soc & 0xffffu) + 128u) >> 8);
    return p > 100 ? 100 : p;
}
static inline int s9u_bat_mv(uint32_t raw) {
    raw &= 0xffffu;
    return (raw & 0x8000u) ? 2700 - (int)(((raw & 0x7fffu) * 10u) / 109u) : 2700 + (int)((raw * 10u) / 109u);
}
static inline int s9u_bat_ma(uint32_t raw) {
    raw &= 0xffffu;
    const int ma = (int)(((raw & 0x7fffu) * 1000u) / 2044u);
    return (raw & 0x8000u) ? -ma : ma;
}
static inline int s9u_bat_ocv(uint32_t raw) {return (int)(((raw & 0xffffu) * 1000u) >> 11);}
static inline int s9u_bat_ext(uint32_t sts) {return (int)(sts & 1u);}

typedef struct {uint32_t cerr, backoffs;} S9uBatErr;

/* rc: 0 = the poll read every word; pct / mv / ext: the last good reading (have = 0: none yet) */
static inline uint32_t s9u_bat_next(S9uBatErr *e, int rc, int pct, int mv, int ext, int have) {
    if (rc == 0) e->cerr = 0;
    else if (e->cerr < 0xffffffffu) e->cerr++;
    if (e->cerr >= S9U_BAT_CERR_MAX) {e->backoffs++; return S9U_BAT_BACKOFF_S;}
    if (!have) return S9U_BAT_POLL_AC_S;
    if (pct <= S9U_BAT_LOW_PCT || mv <= S9U_BAT_LOW_MV) return S9U_BAT_POLL_LOW_S;
    return ext ? S9U_BAT_POLL_AC_S : S9U_BAT_POLL_BATT_S;
}

static inline int s9u_bat_lb(int pct, int ext) {
    if (ext) return 0;
    return (pct <= S9U_BAT_WARN_PCT ? 1 : 0) | (pct <= S9U_BAT_CRIT_PCT ? 2 : 0);
}

/* now / last: uptime seconds; last 0 = no reading */
static inline int s9u_bat_stale(uint32_t now, uint32_t last) {
    if (last == 0) return 1;
    if (now < last) return 0;
    return now - last > S9U_BAT_STALE_S;
}
#endif
