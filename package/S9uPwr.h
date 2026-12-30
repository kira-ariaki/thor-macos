/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * S9U syssleep1 ss2 (B4b126): the Power key and the book-cover lid as display sleep / wake requests. Plain C, no XNU headers:
 * mac-gpu/syssleep1/c/test/pwrtest.c builds it as is. ButtonProbe.cpp runs it only with boot argument s9pwr=1 (mode 1); with mode 0
 * s9u_pwr_keys hands every mask through unchanged and writes nothing, so the button path is the one before ss2.
 * Mode 1:
 *   keys  The Power bit (report 2 bit 1, ButtonProbe.cpp kReportPower) is taken out of what goes to the HID sink, so loginwindow never
 *         sees the key (no IOPMSleepSystem attempt, no shutdown panel after 1.5 s); its press and release edges are counted (pdn / pup).
 *         Volume bits pass. The sink is called only when the forwarded mask changes.
 *   lid   GPIO 107 (Linux devicetree gpio-keys "Book Cover", SW_LID, active low: high = open), read only: two equal reads in a row make
 *         the state; a change of state counts a close (lcl) or an open (lop). The first stable state counts nothing.
 *   inject (bt=2 tests, kern.s9u_dispw=3 / 4) A close or open edge without the magnet: the state and the counter move as for a real edge,
 *         and the reads are ignored until the raw level differs from the one seen at the injection.
 * The root daemon pwr1 (s9pwrd.sh) polls kern.s9u_pwr and turns a Power press into pmset displaysleepnow (panel lit) or caffeinate -u
 * (panel dark), a close into displaysleepnow, an open into caffeinate -u: macOS's own display sleep, so the panel follows the brightness
 * edge of ss1b (AppleARMBacklight.cpp dispDark). */
#ifndef S9U_PWR_H
#define S9U_PWR_H
#include <stdint.h>

#define S9U_PWR_KEY_POWER (1u << 1)
#define S9U_LID_GPIO 107u
#define S9U_LID_POLL_MS 250u
#define S9U_SELF_MAX_S 3600u
/* Counter slots (native_s9u_pwr, BootLog "[s9u pwr] v1", kern.s9u_pwr). */
enum {
    S9U_PW_ST = 0, S9U_PW_MODE, S9U_PW_PDN, S9U_PW_PUP, S9U_PW_FWD, S9U_PW_LID, S9U_PW_LCL, S9U_PW_LOP, S9U_PW_INJ, S9U_PW_RD,
    S9U_PW_FLIP, S9U_PW_CTL, S9U_PW_IO, S9U_PW_N
};
#define S9U_PW_SLOTS 16

struct s9u_pwr {
    volatile int32_t *c;
    uint32_t mode;        /* 0: nothing; 1: s9pwr=1 */
    uint32_t raw_keys;    /* the last mask seen */
    uint32_t fwd;         /* the last mask handed to the sink */
    int32_t last_raw;     /* lid: the last level read (-1 none) */
    uint32_t same;        /* reads in a row at last_raw */
    uint32_t hold;        /* an injected state holds while the level stays hold_raw */
    int32_t hold_raw;
};

static inline uint32_t s9u_pwr_mode_of(uint32_t arg) {return arg == 1 ? 1u : 0u;}
static inline void s9u_pwr_init(struct s9u_pwr *p, volatile int32_t *c, uint32_t arg) {
    p->c = c; p->mode = s9u_pwr_mode_of(arg); p->raw_keys = 0; p->fwd = 0; p->last_raw = -1; p->same = 0; p->hold = 0; p->hold_raw = -1;
    if (!p->mode) return;
    c[S9U_PW_MODE] = 1; c[S9U_PW_LID] = -1;
}
/* One key mask from the buttons thread or a synthetic press. Returns 1 when the sink is to be called with *out. Mode 0: *out = mask,
 * always 1, nothing written. */
static inline int s9u_pwr_keys(struct s9u_pwr *p, uint32_t mask, uint32_t *out) {
    if (!p->mode) {*out = mask; return 1;}
    volatile int32_t *c = p->c;
    const uint32_t was = p->raw_keys & S9U_PWR_KEY_POWER, now = mask & S9U_PWR_KEY_POWER;
    if (now && !was) c[S9U_PW_PDN] = c[S9U_PW_PDN] + 1;
    if (!now && was) c[S9U_PW_PUP] = c[S9U_PW_PUP] + 1;
    p->raw_keys = mask;
    *out = mask & ~S9U_PWR_KEY_POWER;
    if (*out == p->fwd) return 0;
    p->fwd = *out; c[S9U_PW_FWD] = c[S9U_PW_FWD] + 1;
    return 1;
}
/* One read of the lid level (1 high = open, 0 low = closed). Returns 1 when the state changed by an edge (counted). */
static inline int s9u_lid_sample(struct s9u_pwr *p, uint32_t level) {
    if (!p->mode) return 0;
    volatile int32_t *c = p->c;
    const int32_t raw = level ? 1 : 0;
    c[S9U_PW_RD] = c[S9U_PW_RD] + 1; c[S9U_PW_IO] = raw;
    if (p->last_raw >= 0 && raw != p->last_raw) c[S9U_PW_FLIP] = c[S9U_PW_FLIP] + 1;
    p->same = raw == p->last_raw ? p->same + 1 : 1; p->last_raw = raw;
    if (p->hold) {if (raw == p->hold_raw) return 0; p->hold = 0; p->same = 1;}
    if (p->same < 2 || raw == c[S9U_PW_LID]) return 0;
    const int32_t before = c[S9U_PW_LID];
    c[S9U_PW_LID] = raw;
    if (before < 0) return 0;   /* the first stable state */
    if (raw) c[S9U_PW_LOP] = c[S9U_PW_LOP] + 1; else c[S9U_PW_LCL] = c[S9U_PW_LCL] + 1;
    return 1;
}
/* A test edge (closed 1: a close, 0: an open). Returns 0 when it changed nothing (mode 0, or the lid already in that state). */
static inline int s9u_lid_inject(struct s9u_pwr *p, int closed) {
    if (!p->mode) return 0;
    volatile int32_t *c = p->c;
    const int32_t want = closed ? 0 : 1;
    if (c[S9U_PW_LID] == want) return 0;
    c[S9U_PW_LID] = want; c[S9U_PW_INJ] = c[S9U_PW_INJ] + 1;
    if (want) c[S9U_PW_LOP] = c[S9U_PW_LOP] + 1; else c[S9U_PW_LCL] = c[S9U_PW_LCL] + 1;
    p->hold = 1; p->hold_raw = p->last_raw;
    return 1;
}
/* The display self-on wait (AppleARMBacklight.cpp, ss1a's 120 s): s9dispself=<s> absent = 120 s, 0 = never, else s (at most an hour). */
static inline uint32_t s9u_self_ms(int given, uint32_t seconds, uint32_t dflt_ms) {
    if (!given) return dflt_ms;
    return (seconds > S9U_SELF_MAX_S ? S9U_SELF_MAX_S : seconds) * 1000u;
}
#endif
