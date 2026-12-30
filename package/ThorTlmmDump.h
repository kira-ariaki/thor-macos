// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor full TLMM dump (ThorInputProbe.cpp, boot argument thor-tlmm-dump=1): the pin walk, the storage layout and the row format
// BootLog.c prints. Nothing here touches hardware. C and C++ (BootLog.c, ThorInputProbe.cpp, ThorInputProbeTests.cpp).
// Pin count: ref/pogo/pinctrl-sm8550.c (torvalds d367c3c51f) defines PINGROUP 0..209 at ctl_reg = 0x1000 * id (:14, :34-35,
// :1495-1704); [210] is UFS_RESET at 0xde000 (:1705), not on the 0x1000 stride, and .ngpios = 211 (:1740) counts it. Thor DT
// pinctrl@f100000 reg <0xf100000 0x300000> (thor-live.dts:4572), gpio-ranges <0x4e 0 0 0xd3> (211). So the stride pins are 0..209,
// pages 0xf100000..0xf1d1fff, all inside the reg window; this dump reads those 210 minus gpio-reserved-ranges <0x20 0x08> = 202 pins.
// Row format = hw/thor/probe2/linux-tlmm-20261215.txt: "pin:ctl/io" lower-case hex without leading zeros, reserved pins "pin:-";
// a pin whose page did not map is "pin:?".
#ifndef THOR_TLMM_DUMP_H
#define THOR_TLMM_DUMP_H
#include <stdint.h>

#define THOR_TLMM_NPINS 210u               // stride pins 0..209
#define THOR_TLMM_RESERVED_FIRST 32u       // Thor DT gpio-reserved-ranges <0x20 0x08>: never mapped, never read
#define THOR_TLMM_RESERVED_LAST 39u
#define THOR_TLMM_NREAD 202u
#define THOR_TLMM_NSNAP 2u                 // A: right after the survey; B: after the thor-input>=2 sequence
#define THOR_TLMM_VALID_WORDS 7u           // ceil(210 / 32)
#define THOR_TLMM_READABLE(pin) ((pin) < THOR_TLMM_NPINS && !((pin) >= THOR_TLMM_RESERVED_FIRST && (pin) <= THOR_TLMM_RESERVED_LAST))
static inline int thor_tlmm_readable(unsigned pin) {return THOR_TLMM_READABLE(pin);}
// The pin walk: the first readable pin after prev (prev = -1 to start); -1 at the end. Never yields 32..39 or anything >= 210.
static inline int thor_tlmm_next(int prev) {
    for (int p = prev < 0 ? 0 : prev + 1; p < (int)THOR_TLMM_NPINS; ++p) if (THOR_TLMM_READABLE((unsigned)p)) return p;
    return -1;
}
#ifdef __cplusplus
constexpr bool thor_tlmm_walk_ok_ce() {
    unsigned n = 0;
    for (unsigned p = 0; p < 256; ++p) {
        if (THOR_TLMM_READABLE(p)) {
            if (p >= THOR_TLMM_NPINS || (p >= 32u && p <= 39u)) return false;
            ++n;
        }
    }
    return n == THOR_TLMM_NREAD;
}
static_assert(thor_tlmm_walk_ok_ce(), "TLMM dump walks exactly 202 pins, none of 32..39, none past 209");
static_assert(THOR_TLMM_RESERVED_FIRST == 32u && THOR_TLMM_RESERVED_LAST == 39u, "Thor gpio-reserved-ranges <32 8>");
#endif

// native_thor_tlmm_dump[]: snapshot s, pin p at [(s * 210 + p) * 2] = CTL, +1 = IO. Reserved slots stay 0 and are never printed.
#define THOR_TLMM_DUMP_WORDS (THOR_TLMM_NSNAP * THOR_TLMM_NPINS * 2u)
// One snapshot's words inside native_thor_tlmm_meta[].
enum {
    TTD_T_MS,       // uptime (ms) at its start
    TTD_US,         // its duration (us)
    TTD_READ,       // pins read (expected 202)
    TTD_FAIL,       // pins whose page did not map
    TTD_VALID,      // THOR_TLMM_VALID_WORDS: bit p = pin p read
    TTD_SNAP_WORDS = TTD_VALID + THOR_TLMM_VALID_WORDS
};
// native_thor_tlmm_meta[] layout: flags, then snapshot s at TTD_SNAP + s * TTD_SNAP_WORDS.
enum {
    TTD_FLAGS,      // THOR_TLMM_F_* below; 0 = feature off
    TTD_SNAP,
    TTD_WORDS = TTD_SNAP + THOR_TLMM_NSNAP * TTD_SNAP_WORDS
};
#define THOR_TLMM_META_WORDS 24u           // declared size of native_thor_tlmm_meta (>= TTD_WORDS)
#define THOR_TLMM_F_ARMED (1u << 0)        // thor-tlmm-dump=1 seen
#define THOR_TLMM_F_A (1u << 1)            // snapshot A done
#define THOR_TLMM_F_B (1u << 2)            // snapshot B done
#define THOR_TLMM_F_B_SKIP (1u << 3)       // no B: thor-input was not 2, 3 or 4, or its survey failed
#define THOR_TLMM_F_ONLY (1u << 4)         // thor-input off: a dump-only thread took A
static inline int thor_tlmm_valid(const volatile uint32_t *valid, unsigned pin) {
    return pin < THOR_TLMM_NPINS && ((valid[pin / 32u] >> (pin % 32u)) & 1u);
}
// The summary's count: pull field (CTL bits 1:0) = pull-up (3) and IO bit 0 (in) = 0.
static inline int thor_tlmm_pu_low(uint32_t ctl, uint32_t io) {return (ctl & 3u) == 3u && !(io & 1u);}

// Row text. Rows stay at most THOR_TLMM_ROW_MAX characters (plus the newline BootLog's put adds, under its 240-byte row).
#define THOR_TLMM_ROW_MAX 236u
static inline unsigned thor_tlmm_put_dec(char *b, unsigned v) {
    char t[10]; unsigned n = 0;
    do {t[n++] = (char)('0' + v % 10u); v /= 10u;} while (v);
    for (unsigned i = 0; i < n; ++i) b[i] = t[n - 1 - i];
    return n;
}
// No string literals in this header: in the kernel, BootLog.c keeps row text out of __TEXT,__cstring (BL_FMT), so the row prefix is
// the caller's and hex digits are computed.
static inline unsigned thor_tlmm_put_hex(char *b, uint32_t v) {
    char t[8]; unsigned n = 0;
    do {const unsigned d = v & 15u; t[n++] = (char)(d < 10u ? '0' + d : 'a' + d - 10u); v >>= 4;} while (v);
    for (unsigned i = 0; i < n; ++i) b[i] = t[n - 1 - i];
    return n;
}
// One item " pin:ctl/io" (or " pin:-" reserved, " pin:?" not read) into b (>= 24 bytes); returns its length.
static inline unsigned thor_tlmm_item(char *b, unsigned pin, const volatile uint32_t *words, const volatile uint32_t *valid) {
    unsigned n = 0;
    b[n++] = ' ';
    n += thor_tlmm_put_dec(b + n, pin);
    b[n++] = ':';
    if (!THOR_TLMM_READABLE(pin)) b[n++] = '-';
    else if (!thor_tlmm_valid(valid, pin)) b[n++] = '?';
    else {
        n += thor_tlmm_put_hex(b + n, words[2u * pin]);
        b[n++] = '/';
        n += thor_tlmm_put_hex(b + n, words[2u * pin + 1u]);
    }
    return n;
}
// Row number index of snapshot snap ('A' or 'B'): head (the caller's "[thor input] D", at most 32 characters), snap, index, then
// consecutive pins from *pin while the row stays within THOR_TLMM_ROW_MAX (and cap - 1). Advances *pin past the pins written (at
// least one while *pin < 210). words = the snapshot's 210 x 2 words, valid = its bitmap. Returns the row length; row is
// NUL-terminated (cap >= 64).
static inline unsigned thor_tlmm_row(char *row, unsigned cap, const char *head, char snap, unsigned index, unsigned *pin,
                                     const volatile uint32_t *words, const volatile uint32_t *valid) {
    unsigned n = 0;
    const unsigned limit = cap - 1u < THOR_TLMM_ROW_MAX ? cap - 1u : THOR_TLMM_ROW_MAX;
    for (unsigned i = 0; head[i] && i < 32u; ++i) row[n++] = head[i];
    row[n++] = snap;
    n += thor_tlmm_put_dec(row + n, index);
    while (*pin < THOR_TLMM_NPINS) {
        char item[24];
        const unsigned len = thor_tlmm_item(item, *pin, words, valid);
        if (n + len > limit) break;
        for (unsigned i = 0; i < len; ++i) row[n++] = item[i];
        ++*pin;
    }
    row[n] = 0;
    return n;
}
#endif
