/* S9uLowBat.h (power2d, B4b114; mac-gpu/power2d/NOTES.md): the low-battery fallback's decisions, pure C, no hardware access, host-tested
 * by power2d/test/lbtest.c (and on every historic [s9u bat] row by power2d/test/lbreplay.py). ShengBattery.cpp's fg timer hands it one
 * S9uLbIn per tick that saw the gauge's good-read count move, and calls s9u_lb_tick once per tick.
 *
 * Default on since power2d: act = 1 unless the boot argument s9lb=0 (ShengBattery.cpp). power2b (B4b112) was record-only unless s9lb=1.
 *
 * A reading counts only when it is fresh and valid:
 *   fresh   seq (ButtonProbe.cpp's good-read count, native_fg_stats[13]) differs from the last one seen and is not 0 (a repeat is ignored:
 *           it neither counts nor resets), and the reading's own uptime `last` (native_s9u_bat[3]) is set and at most S9U_LB_FRESH_S old.
 *           A poll that hit an I2C error does not move seq (ButtonProbe.cpp counts only rc == 0), so it never reaches the count.
 *           A delivery with a moved seq but an old or missing `last` is stale: counted in stl, the low count goes back to 0.
 *   valid   SOC raw not 0xFFFF; VBAT raw not 0 (it would read 2700 mV); VBAT in S9U_LB_MV_MIN .. S9U_LB_MV_MAX mV (raw 0xFFFF reads -306 mV
 *           and falls out here); SOC raw 0 only together with VBAT <= S9U_LB_MV (a SOC of 0 next to a healthy voltage is a bad read; both
 *           at empty is a real empty battery). An invalid reading is counted in inv and puts the low count back to 0.
 * Low: no external power (charger STATUS1 bit 0) and (SOC <= S9U_LB_PCT % or VBAT <= S9U_LB_MV mV), on S9U_LB_N consecutive fresh valid
 * readings, each at most S9U_LB_FRESH_S after the one before (a longer gap, e.g. minutes of I2C errors, restarts the count at 1). Any
 * fresh reading that is not low (valid and high, or external power) resets the count.
 * With act the third reading returns S9U_LB_DO_EMERG (kIOPMPowerEmergency) and starts the wait. During the wait a reading with external
 * power cancels (state CANCEL; the count starts again from 0), as in power2b; a valid reading that is not low does not. A tick at least
 * S9U_LB_WAIT_S after the emergency returns S9U_LB_DO_POFF once, but only while the newest fresh valid (hence low) reading is at most
 * S9U_LB_FRESH_S old: with the gauge silent the power-off waits. Without act the same readings only move the state to ENTER.
 * Fake source (boot argument s9lbfake=<s>): cfg.fake_at = s; from uptime s on, a fresh reading reaches the decision as SOC 3 % (raw 0x300)
 * without external power; VBAT stays real. Freshness is decided before the fake, so the fake never makes a repeat count. Only the
 * decision sees it; what macOS is told stays the real reading. fake_at 0 (no s9lbfake) leaves the inputs untouched.
 * Times are mach uptime seconds (ShengBattery.cpp sbUptime, ButtonProbe.cpp fgUptime: the same formula).
 */
#ifndef S9U_LOW_BAT_H
#define S9U_LOW_BAT_H
#include <stdint.h>
#include "S9uBat.h"

enum {S9U_LB_PCT = 5, S9U_LB_MV = 3400, S9U_LB_N = 3, S9U_LB_WAIT_S = 120, S9U_LB_FAKE_PCT = 3, S9U_LB_FRESH_S = S9U_BAT_STALE_S, S9U_LB_MV_MIN = 2500,
      S9U_LB_MV_MAX = 4700};
enum {S9U_LB_IDLE = 0, S9U_LB_ENTER = 1, S9U_LB_EMERG = 2, S9U_LB_POFF = 3, S9U_LB_FAILED = 4, S9U_LB_CANCEL = 9};
enum {S9U_LB_DO_EMERG = 1, S9U_LB_DO_POFF = 2};
enum {S9U_LB_K_REPEAT = 0, S9U_LB_K_STALE = 1, S9U_LB_K_OK = 2};

typedef struct {uint32_t act, fake_at;} S9uLbCfg;
typedef struct {uint32_t seq, last, soc, vb, sts;} S9uLbIn;   /* good-read count, its uptime, SOC / VBAT raw, charger STATUS1 | STATUS2 << 8 */
typedef struct {uint32_t state, n, t_change, t_emerg, cancels, seq, rd, inv, stl, t_valid, t_low;} S9uLb;

static inline uint32_t s9u_lb_fresh(const S9uLb *s, uint32_t now, const S9uLbIn *in) {
    if (in->seq == 0 || in->seq == s->seq) return S9U_LB_K_REPEAT;
    if (in->last == 0 || now < in->last || now - in->last > S9U_LB_FRESH_S) return S9U_LB_K_STALE;
    return S9U_LB_K_OK;
}

static inline int s9u_lb_valid(uint32_t soc, uint32_t vb) {
    soc &= 0xffffu; vb &= 0xffffu;
    if (soc == 0xffffu || vb == 0) return 0;   /* VBAT raw 0xFFFF converts to -306 mV: the range below refuses it */
    const int mv = s9u_bat_mv(vb);
    if (mv < S9U_LB_MV_MIN || mv > S9U_LB_MV_MAX) return 0;
    if (soc == 0 && mv > S9U_LB_MV) return 0;   /* SOC 0 counts only when VBAT agrees the battery is empty (a truly empty gauge reads 0) */
    return 1;
}

static inline void s9u_lb_input(const S9uLbCfg *c, uint32_t now, S9uLbIn *in) {
    if (c->fake_at != 0 && now >= c->fake_at) {in->soc = (uint32_t)S9U_LB_FAKE_PCT << 8; in->sts &= ~1u;}
}

static inline int s9u_lb_low(int pct, int mv, int ext) {return !ext && (pct <= S9U_LB_PCT || mv <= S9U_LB_MV);}

static inline void s9u_lb_cancel(S9uLb *s, uint32_t now) {s->state = S9U_LB_CANCEL; s->cancels++; s->t_change = now;}

static inline uint32_t s9u_lb_reading(S9uLb *s, const S9uLbCfg *c, uint32_t now, S9uLbIn in) {
    const uint32_t k = s9u_lb_fresh(s, now, &in);
    if (k == S9U_LB_K_REPEAT) return 0;
    s->seq = in.seq; s->rd++;
    s9u_lb_input(c, now, &in);
    const int ext = s9u_bat_ext(in.sts);
    if (ext && s->state == S9U_LB_EMERG) s9u_lb_cancel(s, now);
    if (k == S9U_LB_K_STALE) {s->stl++; s->n = 0; return 0;}
    if (!s9u_lb_valid(in.soc, in.vb)) {s->inv++; s->n = 0; return 0;}
    s->t_valid = now;
    if (!s9u_lb_low(s9u_bat_pct(in.soc), s9u_bat_mv(in.vb), ext)) {s->n = 0; return 0;}
    if (s->state != S9U_LB_IDLE && s->state != S9U_LB_CANCEL) return 0;
    if (s->n && now - s->t_low > S9U_LB_FRESH_S) s->n = 0;
    s->t_low = now;
    if (++s->n < S9U_LB_N) return 0;
    s->t_change = now;
    if (!c->act) {s->state = S9U_LB_ENTER; return 0;}
    s->state = S9U_LB_EMERG; s->t_emerg = now;
    return S9U_LB_DO_EMERG;
}

static inline uint32_t s9u_lb_tick(S9uLb *s, const S9uLbCfg *c, uint32_t now) {
    if (!c->act || s->state != S9U_LB_EMERG || now - s->t_emerg < S9U_LB_WAIT_S) return 0;
    if (now < s->t_valid || now - s->t_valid > S9U_LB_FRESH_S) return 0;
    s->state = S9U_LB_POFF; s->t_change = now;
    return S9U_LB_DO_POFF;
}
#endif
