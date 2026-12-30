// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor low-battery power-off (boot argument thor-lowbat, start build only), the pure part: what is low, the check, the words and rows of the log.
// No kernel headers, no I/O. C and C++. One thread reads and decides: the battery client's (ThorBattery.cpp). ThorLowBat.cpp keeps the state and
// has the power-off. Host tests: tests/thor_lowbat_pure.h (in ThorBattTests.cpp), tests/thor_lowbat_alone.cpp, tests/thor_adsp_start_host.cpp.
//  1. Low without external power: 3400 mV or less, or CAPACITY 5 % or less with CHARGE/FULL 8 % or less. With external power: 3400 mV or less while
//     the battery is drained (current below 0; charging is positive, T155A).
//  2. No verdict, as good as not low: no battery, a voltage below 2500 mV, a CAPACITY of exactly 0 next to more than 3500 mV; and of whole passes the
//     first one after the channel came up and the firmware's defaults.
//  3. A whole pass that is low starts a check at once: THOR_LOWBAT_LOOKS looks, THOR_LOWBAT_GAP_MS from start to start. A look asks again for the six
//     values of THOR_LOWBAT_FIELDS. After these the row is written and BootLog.c gets THOR_LOWBAT_LOG_MS, once; then THOR_LOWBAT_LAST more,
//     the first at once, the second THOR_LOWBAT_LAST_GAP_MS after the verdict of the first. All low: off.
//  4. Any look that is not low, or not whole and in time, ends the check. Nothing of it is kept; the next whole pass follows after THOR_LOWBAT_AGAIN_MS.
//  5. Once per boot, and final. thor-lowbat=1 goes the same way and only records it.
//  6. The values of a pass are of different moments. One that is not low although its charge or its voltage would be is followed by the next after
//     10 to 13 s, a time that changes. A cable or a load that changes in step with the reads can still hide a low battery.
#ifndef THOR_LOW_BAT_H
#define THOR_LOW_BAT_H
#include <string.h>
#include "ThorBattPub.h"

#define THOR_LOWBAT_SOC 500            // 1/100 %
#define THOR_LOWBAT_RAW 800            // 1/100 %, CHARGE/FULL
#define THOR_LOWBAT_UV 3400000
#define THOR_LOWBAT_UV_HEALTHY 3500000
#define THOR_LOWBAT_UV_LEAST 2500000
#define THOR_LOWBAT_LOOKS 5u           // before the row
#define THOR_LOWBAT_LAST 2u            // after it: a battery that got good during the wait and one wrong value do not power off
#define THOR_LOWBAT_LAST_GAP_MS 5000u  // from the verdict of the first of these to the start of the second, however slow the answers are. The gauge refreshes the
                                       // voltage every 1.96 s (measured; 2.05 s at the most), so an answer is up to one period old. One disturbance of up to 2 s
                                       // must not be in both: their samples have to lie more than 2 s apart, so more than two periods between the questions
#define THOR_LOWBAT_GAP_MS 5000u       // between the looks before the row, from start to start
#define THOR_LOWBAT_LOOK_MS 15000u     // from the start of a look to its verdict: six answers of up to 2 s, and a client that got the processor late
#define THOR_LOWBAT_AGAIN_MS 10000u
#define THOR_LOWBAT_SHIFT_MS 3000u
#define THOR_LOWBAT_FAKE_SOC 300
#define THOR_LOWBAT_FAKE_UV 3300000
#define THOR_LOWBAT_LOG_MS 10000u      // the longest wait for BootLog's word that the row is on the medium: a round that runs, 2 s, the next one
#define THOR_LOWBAT_LOG_LOOK_MS 200u
#define THOR_LOWBAT_OFF_MS 20000u      // s9u_poff_lowbat returned 0: still up after this is the fallback
#define THOR_LOWBAT_FIELDS (1u << TBF_CAPACITY | 1u << TBF_VOLTAGE | 1u << TBF_CURRENT | 1u << TBF_CHARGE | 1u << TBF_FULL | 1u << TBF_USB_ONLINE)

enum {THOR_LOWBAT_OFF = 0, THOR_LOWBAT_RECORD = 1, THOR_LOWBAT_ACT = 2, THOR_LOWBAT_REFUSED = 3};
// level is the whole 64-bit thor-lowbat; batt: the thor-batt in force with thor-adsp=2. Only thor-batt=2 never takes a late answer for a new one.
static inline int thor_lowbat_policy(uint64_t level, int batt) {
    return !level ? THOR_LOWBAT_OFF : level > 2u || batt != 2 ? THOR_LOWBAT_REFUSED : (int)level;
}

enum {THOR_LOWBAT_NONE = -2, THOR_LOWBAT_BAD = -1, THOR_LOWBAT_HIGH = 0, THOR_LOWBAT_CHARGE = 1, THOR_LOWBAT_VOLTAGE = 2, THOR_LOWBAT_DRAINED = 3};
static inline int thor_lowbat_charge(const int32_t *v) {
    return v[TBF_CAPACITY] <= THOR_LOWBAT_SOC && (int64_t)v[TBF_CHARGE] * 10000 <= (int64_t)THOR_LOWBAT_RAW * v[TBF_FULL];
}
static inline int thor_lowbat_judge(const struct thor_batt_pass *p) {
    const int32_t *v = p->value;
    const int external = v[TBF_USB_ONLINE] == 1;
    if (v[TBF_PRESENT] != 1) return THOR_LOWBAT_BAD;
    if (external && v[TBF_CURRENT] >= 0) return THOR_LOWBAT_HIGH;
    if (v[TBF_VOLTAGE] < THOR_LOWBAT_UV_LEAST) return THOR_LOWBAT_BAD;
    if (v[TBF_VOLTAGE] <= THOR_LOWBAT_UV) return external ? THOR_LOWBAT_DRAINED : THOR_LOWBAT_VOLTAGE;
    if (external) return THOR_LOWBAT_HIGH;
    if (v[TBF_CAPACITY] == 0 && v[TBF_VOLTAGE] > THOR_LOWBAT_UV_HEALTHY) return THOR_LOWBAT_BAD;
    return thor_lowbat_charge(v) ? THOR_LOWBAT_CHARGE : THOR_LOWBAT_HIGH;
}

struct thor_lowbat {
    uint32_t fake_s;                  // thor-lowbat-fake; 0: not given
    uint32_t ups;
    uint32_t passes, checks;          // whole passes; the low ones of them
    uint32_t looks, ended;            // low looks of this check; the look that ended the latest one, 1 the first
    int why, faked, done;             // of the latest pass or look; its values were replaced; the end was reached
    struct thor_batt_pass last;       // as the decision saw it
};
static inline int thor_lowbat_see(struct thor_lowbat *s, const struct thor_batt_pass *pass, uint64_t now_ms) {
    s->last = *pass;
    s->faked = s->fake_s && now_ms >= (uint64_t)s->fake_s * 1000u;
    if (s->faked) {
        s->last.value[TBF_CAPACITY] = THOR_LOWBAT_FAKE_SOC;
        s->last.value[TBF_CHARGE] = (int32_t)((int64_t)s->last.value[TBF_FULL] * THOR_LOWBAT_FAKE_SOC / 10000);
        s->last.value[TBF_VOLTAGE] = THOR_LOWBAT_FAKE_UV;
        s->last.value[TBF_USB_ONLINE] = 0;
    }
    return s->why = thor_lowbat_judge(&s->last);
}
// One whole pass. -1: check now. 0: nothing special. Else ms from its start to the start of the next one, as it contradicts itself.
static inline int thor_lowbat_step(struct thor_lowbat *s, const struct thor_batt_pass *pass, uint32_t ups, uint64_t now_ms) {
    const int skip = s->ups != ups || thor_batt_defaults(pass);
    if (s->done) return 0;
    s->ups = ups;
    s->passes++;
    s->looks = 0;
    if (thor_lowbat_see(s, pass, now_ms) > 0 && !skip) {s->checks++; return -1;}
    if (skip) s->why = THOR_LOWBAT_BAD;
    if (s->why || (!thor_lowbat_charge(s->last.value) && s->last.value[TBF_VOLTAGE] > THOR_LOWBAT_UV)) return 0;
    return (int)(THOR_LOWBAT_AGAIN_MS + s->passes % 31u * 1100u % (THOR_LOWBAT_SHIFT_MS + 1u));
}
// One look of the check; pass 0: not whole.
enum {THOR_LOWBAT_END, THOR_LOWBAT_MORE, THOR_LOWBAT_ROW, THOR_LOWBAT_GO};   // no power-off; the next look; the row and the wait, then the next look; power off
static inline int thor_lowbat_look_step(struct thor_lowbat *s, const struct thor_batt_pass *pass, uint64_t began_ms, uint64_t now_ms) {
    if (!pass || now_ms - began_ms > THOR_LOWBAT_LOOK_MS) s->why = THOR_LOWBAT_NONE;
    else thor_lowbat_see(s, pass, now_ms);
    s->looks++;
    if (s->why <= 0 || s->done) {s->ended = s->looks; s->looks = 0; return THOR_LOWBAT_END;}
    if (s->looks == THOR_LOWBAT_LOOKS) return THOR_LOWBAT_ROW;
    if (s->looks < THOR_LOWBAT_LOOKS + THOR_LOWBAT_LAST) return THOR_LOWBAT_MORE;
    s->done = 1;
    return THOR_LOWBAT_GO;
}

// ---- native_thor_lowbat[] (ThorLowBat.cpp writes, BootLog.c reads) ----
enum {
    TLOW_STATE,      // 0 off; 1 watching; 2 check; 3 its first looks were all low: the row, the wait for the log, the last two looks; 4 s9u_poff_lowbat started; 5 fallback
                     // reboot_kernel(RB_HALT) called; 6 that returned; 7 the end with thor-lowbat=1: recorded, nothing done; -9 no thread; -20 argument refused
    TLOW_MODE, TLOW_FAKE, TLOW_FAKED, TLOW_UP, TLOW_LOOKS, TLOW_WHY,
    TLOW_SOC, TLOW_RAW, TLOW_MV, TLOW_MA, TLOW_USB,   // latest pass or look as the decision saw it (thor-lowbat-fake shows here)
    TLOW_PASSES, TLOW_CHECKS, TLOW_ENDED,
    TLOW_SEQ, TLOW_LOGGED,   // number of the latest row; of the latest one BootLog.c has on the medium
    TLOW_OFF_AT, TLOW_RC, TLOW_FB_WHY, TLOW_FB_RC,   // as TGW_RC, TGW_FB_WHY and TGW_FB_RC of ThorThermalGuard.h
    TLOW_WORDS
};
static inline void thor_lowbat_words(volatile uint32_t *k, const struct thor_lowbat *s, uint64_t now_ms) {
    const int32_t *v = s->last.value;
    k[TLOW_FAKED] = (uint32_t)s->faked; k[TLOW_UP] = (uint32_t)(now_ms / 1000u); k[TLOW_LOOKS] = s->looks; k[TLOW_WHY] = (uint32_t)s->why;
    k[TLOW_SOC] = (uint32_t)v[TBF_CAPACITY]; k[TLOW_RAW] = v[TBF_FULL] > 0 ? (uint32_t)((int64_t)v[TBF_CHARGE] * 10000 / v[TBF_FULL]) : 0u;
    k[TLOW_MV] = (uint32_t)(v[TBF_VOLTAGE] / 1000); k[TLOW_MA] = (uint32_t)(v[TBF_CURRENT] / 1000); k[TLOW_USB] = (uint32_t)v[TBF_USB_ONLINE];
    k[TLOW_PASSES] = s->passes; k[TLOW_CHECKS] = s->checks; k[TLOW_ENDED] = s->ended;
}
// BootLog.c's writer: the number before it takes the messages and composes the slot; whether the slot it is about to write has the rows of that number;
// and, after slot, messages, header and sync all went well, the number, or 0 when it had not. SEQ and LOGGED are only used by atomic access.
static inline uint32_t thor_lowbat_log_begin(const volatile uint32_t *k) {return __atomic_load_n(&k[TLOW_SEQ], __ATOMIC_ACQUIRE);}
// The rows v1 with st=3 and, after it, x with lg=seq/, whole: BootLog.c's put() cuts a row where the slot ends and still ends the line, so x has a
// last word. The words do not change from before seq is counted up until the wait is over.
static inline int thor_lowbat_log_has(const char *text, size_t length, uint32_t seq) {
    static const char v[] = "[thor lowbat] v1 st=3 ", x[] = "[thor lowbat] x ", lg[] = " lg=", last[] = " end";
    int decision = 0;
    for (size_t at = 0, end; seq && at < length; at = end + 1) {
        for (end = at; end < length && text[end] != '\n'; ++end) {}
        if (end == length) return 0;
        if (end - at >= sizeof v && !strncmp(text + at, v, sizeof v - 1)) decision = 1;
        if (!decision || end - at < sizeof x + sizeof last || strncmp(text + at, x, sizeof x - 1)) continue;
        if (strncmp(text + end - (sizeof last - 1), last, sizeof last - 1)) return 0;
        for (; at + sizeof lg < end; ++at) if (!strncmp(text + at, lg, sizeof lg - 1)) {
            uint32_t n = 0;
            for (at += sizeof lg - 1; text[at] >= '0' && text[at] <= '9'; ++at) n = n * 10u + (uint32_t)(text[at] - '0');
            return text[at] == '/' && n == seq;
        }
    }
    return 0;
}
static inline void thor_lowbat_log_end(volatile uint32_t *k, uint32_t seq) {if (seq) __atomic_store_n(&k[TLOW_LOGGED], seq, __ATOMIC_RELEASE);}
// v1: st TLOW_STATE, m thor-lowbat, fake 1: the values of this row are thor-lowbat-fake's, not the battery's; n low looks of this check, why THOR_LOWBAT_* of the latest
// pass or look (-2 not whole or late, -1 no verdict, 0 not low, 1 charge, 2 voltage, 3 drained with external power), pct and raw in 1/100 %. x: whole passes, checks,
// the look that ended the latest one, lg (TLOW_SEQ / TLOW_LOGGED), fk thor-lowbat-fake, off uptime s of the row.
#define THOR_LOWBAT_V_FMT "[thor lowbat] v1 st=%d m=%u fake=%u n=%u why=%d pct=%d raw=%d mv=%d ma=%d usb=%d up=%u"
#define THOR_LOWBAT_V_ARGS(k) (int)(k)[TLOW_STATE], (k)[TLOW_MODE], (k)[TLOW_FAKED], (k)[TLOW_LOOKS], (int)(k)[TLOW_WHY], (int)(k)[TLOW_SOC], (int)(k)[TLOW_RAW], \
    (int)(k)[TLOW_MV], (int)(k)[TLOW_MA], (int)(k)[TLOW_USB], (k)[TLOW_UP]
#define THOR_LOWBAT_X_FMT "[thor lowbat] x p=%u chk=%u/%u lg=%u/%u fk=%u off=%u rc=%d fb=%u/%d end"
#define THOR_LOWBAT_X_ARGS(k) (k)[TLOW_PASSES], (k)[TLOW_CHECKS], (k)[TLOW_ENDED], __atomic_load_n(&(k)[TLOW_SEQ], __ATOMIC_ACQUIRE), \
    __atomic_load_n(&(k)[TLOW_LOGGED], __ATOMIC_ACQUIRE), (k)[TLOW_FAKE], (k)[TLOW_OFF_AT], (int)(k)[TLOW_RC], (k)[TLOW_FB_WHY], (int)(k)[TLOW_FB_RC]

#ifdef __cplusplus
extern "C" {
#endif
// ThorLowBat.cpp, called on the battery client's thread only, without a lock held.
int thor_lowbat_pass(const struct thor_batt_pass *pass, uint32_t ups);   // thor_lowbat_step's answer; 0 when thor-lowbat is off
int thor_lowbat_look(const struct thor_batt_pass *pass, uint64_t began_ms);   // ms from the start of this look to the start of the next, -1: the check is over. May wait for the log
#ifdef __cplusplus
}
#endif
#endif
