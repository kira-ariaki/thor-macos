/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor audio: the register side of the headphone output and the microphones. LPASS pins, the VA / RX / TX macros, the two SoundWire
 * masters and the WCD9385 codec. No access to the speaker amplifiers (I2C 0x34 / 0x35, TLMM 100 / 103, LPI pins 12 13 17 18): none exists here.
 * Board values: hw/thor/thor-live.dts (ports, pins, 1.8 V mic bias, reset pin). Order and register fields: Linux v6.18 wcd938x.c,
 * wcd-clsh-v2.c, lpass-rx-macro.c, lpass-tx-macro.c, soundwire/qcom.c; the SM8550 start of the VA / TX macros and of a SoundWire master as
 * AudioProbe.cpp micBringUp does it. The codec's registers are reached through its TX device only.
 * Every store passes tah_ok / tah_codec_ok. The LPASS windows have no clock before the DSP granted the votes, and an access then can stop the
 * machine: tah_rd / tah_wr refuse them until the caller set voted. Pure, header only; host test tests/thor_aud_hw_host.cpp. */
#ifndef THOR_AUD_HW_H
#define THOR_AUD_HW_H
#include <stdint.h>

enum {TAH_TLMM, TAH_LPI, TAH_SLEW, TAH_VA, TAH_RXM, TAH_TXM, TAH_SWR_RX, TAH_SWR_TX, TAH_WINDOWS};
typedef struct {uint64_t phys; uint32_t bytes;} ThorAudWindow;
static const ThorAudWindow thor_aud_windows[TAH_WINDOWS] = {
    {0x0f16c000ull, 0x1000}, {0x06e80000ull, 0xf000}, {0x0725a000ull, 0x1000}, {0x06d44000ull, 0x1000},
    {0x06ac0000ull, 0x1000}, {0x06ae0000ull, 0x1000}, {0x06ad0000ull, 0x10000}, {0x06d30000ull, 0x10000}};
enum {   /* results */
    TAH_OK = 0, TAH_E_CORE = -20, TAH_E_MASTER = -21, TAH_E_LINK = -22, TAH_E_ATTACH = -23, TAH_E_ID = -24, TAH_E_CODEC = -25,
    TAH_E_REFUSED = -26, TAH_E_BACK = -27, TAH_E_RESET = -28
};
typedef struct {
    void *c;
    uint32_t (*rd)(void *c, unsigned window, uint32_t offset);
    void (*wr)(void *c, unsigned window, uint32_t offset, uint32_t value);
    void (*us)(void *c, uint32_t microseconds);
} ThorAudIo;
typedef struct {
    ThorAudIo io;
    uint32_t voted;                 /* the DSP granted macro, dcodec and both clocks */
    uint32_t refused, refused_last; /* stores the lists stopped: window << 16 | offset; codec: 0xff << 16 | register */
    uint32_t misses;                /* codec reads without an answer */
    uint32_t core, version[2], id[2][2], slaves[2];
    uint8_t cmd[2], dev[2];         /* [0] RX master, [1] TX master */
    uint8_t hph_cut;                /* headphone amplifier: 1.5 dB steps below 0 dB, 20 at most */
} ThorAudHw;

/* ---- what may be stored ---- */
static inline int tah_in(const uint16_t *list, unsigned n, uint32_t v) {for (unsigned i = 0; i < n; ++i) if (list[i] == v) return 1; return 0;}
#define TAH_IN(list, v) tah_in(list, sizeof list / sizeof list[0], v)
static inline int tah_ok(unsigned w, uint32_t off, uint32_t v) {
    static const uint16_t va[] = {0x0, 0x4, 0x8, 0x80, 0xd0, 0xd4, 0xd8}, txm[] = {0x0, 0x4, 0x8, 0x90, 0x100, 0x104, 0x400, 0x404, 0x40c};
    static const uint16_t rxm[] = {0x28, 0x3c, 0x100, 0x104, 0x108, 0x180, 0x184, 0x188, 0x18c, 0x200, 0x208, 0x20c, 0x21c, 0x220};
    static const uint16_t path[] = {0x0, 0x4, 0x8, 0xc, 0x10, 0x14, 0x34, 0x40};
    static const uint16_t swr[] = {0x4, 0x8, 0x18, 0x308, 0x314, 0x500, 0x101c, 0x1048, 0x5004, 0x5008, 0x5020, 0x5024, 0x5060};
    static const uint16_t port[] = {0x24, 0x28, 0x2c, 0x34, 0x38, 0x64, 0x68, 0x74, 0x78};
    switch (w) {
    case TAH_TLMM: return off == 0 ? v == (1u << 9 | 7u << 6) : off == 4 && !(v & ~2u);
    case TAH_LPI: return !(off & 0xfffu) && (off >> 12 <= 5 || off >> 12 == 14) && !(v & ~6u);
    case TAH_SLEW: return off == 0;
    case TAH_VA: return TAH_IN(va, off);
    case TAH_TXM: return TAH_IN(txm, off) && (off != 0x40c || v <= 16u);        /* at most +16 dB, UCM's DEC0 volume 100 */
    case TAH_RXM:
        if (off >= 0x400 && off < 0x580) {
            const uint32_t in = off >= 0x4c0 ? off - 0x4c0 : off - 0x400;
            return TAH_IN(path, in) && (in != 0x14 || !v || (v >= 0x80 && v <= 0xff));   /* a digital gain above 0 dB is never stored */
        }
        return TAH_IN(rxm, off);
    case TAH_SWR_RX: return TAH_IN(swr, off) || (off >= 0x1100 && off < 0x1300 && TAH_IN(port, off & 0xffu));    /* ports 1 and 2 */
    case TAH_SWR_TX: return TAH_IN(swr, off) || (off >= 0x1200 && off < 0x1400 && TAH_IN(port, off & 0xffu));    /* ports 2 and 3 */
    default: return 0;
    }
}
/* A device register through SoundWire. m 0: the RX device, its two playback ports and clock word only; 1: the codec's registers too. */
static inline int tah_codec_ok(unsigned m, uint16_t reg, uint8_t v) {
    static const uint16_t dp[] = {0x2, 0x3, 0x5, 0x20, 0x22, 0x24, 0x28, 0x30, 0x32, 0x34, 0x38};
    static const uint16_t codec[] = {
        0x3001, 0x3008, 0x3009, 0x300f, 0x3023, 0x3025, 0x3029, 0x306b, 0x306e, 0x3071, 0x3074, 0x308f, 0x3098, 0x3099, 0x30a5, 0x30a8, 0x30af,
        0x30bf, 0x30c7, 0x30d1, 0x30d3, 0x30d6, 0x30d9, 0x30dd, 0x30de, 0x30e2, 0x3103, 0x3127, 0x3128, 0x312a, 0x3132, 0x3133, 0x3136, 0x3138,
        0x313a, 0x3140, 0x3141, 0x31df, 0x31e1, 0x3408, 0x3409, 0x340d, 0x340e, 0x340f, 0x3410, 0x3414, 0x3417, 0x344e, 0x3457, 0x345a, 0x345b,
        0x345d, 0x3462, 0x3465, 0x3466, 0x34d0, 0x34d1, 0x34d2, 0x34d3, 0x34d4,
        0x3014, 0x3015, 0x3120, 0x3122, 0x31b1, 0x346b, 0x3471};
    if (reg == 0xe0 || reg == 0xf0) return v == 1;
    if (reg >= 0x100 && reg < 0x400) {
        const unsigned p = reg >> 8;
        return (m ? p == 1 || p == 3 : p == 1 || p == 2) && TAH_IN(dp, reg & 0xffu);
    }
    if (!m || !TAH_IN(codec, reg)) return 0;
    if (reg == 0x3023 || reg == 0x3025) return (v & 0x3fu) <= 0x10;   /* mic bias: 1 V + 50 mV steps, at most the board's 1.8 V */
    switch (reg) {   /* the socket's switch: no ground detection, no current source, no measurement, no interrupt but its own */
    case 0x3014: return !(v & 0x42u);
    case 0x3015: return !(v & 0xf6u);
    case 0x3120: return !(v & 0x7cu);
    case 0x3122: return (v & 0xfu) == 6;
    case 0x31b1: return (v & 0x1fu) == 8;
    case 0x346b: return v == 0xef;
    case 0x3471: return v == 0x10;
    default: break;
    }
    if (reg == 0x30d3 || reg == 0x30d6) return (v & 0x1fu) >= 4;      /* headphone gain, inverted: at most 0 dB */
    return 1;
}
static inline uint32_t tah_rd(ThorAudHw *h, unsigned w, uint32_t off) {
    if (w >= TAH_WINDOWS || (w != TAH_TLMM && !h->voted)) {h->refused++; h->refused_last = w << 16 | off; return 0;}
    return h->io.rd(h->io.c, w, off);
}
static inline int tah_wr(ThorAudHw *h, unsigned w, uint32_t off, uint32_t v) {
    if (!tah_ok(w, off, v) || (w != TAH_TLMM && !h->voted)) {h->refused++; h->refused_last = w << 16 | off; return -1;}
    h->io.wr(h->io.c, w, off, v);
    return 0;
}
static inline void tah_up(ThorAudHw *h, unsigned w, uint32_t off, uint32_t mask, uint32_t v) {(void)tah_wr(h, w, off, (tah_rd(h, w, off) & ~mask) | (v & mask));}

/* ---- SoundWire ---- */
static inline unsigned tah_swr(unsigned m) {return m ? TAH_SWR_TX : TAH_SWR_RX;}
static inline uint32_t tah_pack(ThorAudHw *h, unsigned m, uint8_t data, uint16_t reg) {
    h->cmd[m] = h->cmd[m] < 14 ? (uint8_t)(h->cmd[m] + 1) : 0;
    return reg | (uint32_t)h->cmd[m] << 16 | (uint32_t)h->dev[m] << 20 | (uint32_t)data << 24;
}
static inline int tah_dev_wr(ThorAudHw *h, unsigned m, uint16_t reg, uint8_t v) {
    const unsigned w = tah_swr(m);
    if (!tah_codec_ok(m, reg, v)) {h->refused++; h->refused_last = 0xffu << 16 | reg; return TAH_E_REFUSED;}
    unsigned i = 0;
    for (; ((tah_rd(h, w, 0x5050) >> 8) & 0x1f) >= 8; ++i) {if (i == 100) {h->misses++; return TAH_E_CODEC;} h->io.us(h->io.c, 50);}
    return tah_wr(h, w, 0x5020, tah_pack(h, m, v, reg)) ? TAH_E_REFUSED : 0;
}
static inline int tah_dev_rd(ThorAudHw *h, unsigned m, uint16_t reg, uint8_t *v) {
    const unsigned w = tah_swr(m);
    if (tah_wr(h, w, 0x5024, tah_pack(h, m, 1, reg))) return TAH_E_REFUSED;
    for (unsigned i = 0; i < 200; ++i) {
        if ((tah_rd(h, w, 0x5050) >> 16) & 0x1f) {
            const uint32_t a = tah_rd(h, w, 0x5040);
            if (((a >> 8) & 0xf) == h->cmd[m]) {*v = (uint8_t)a; return 0;}
            (void)tah_wr(h, w, 0x308, 1);   /* a stale answer: flush, give up */
            break;
        }
        h->io.us(h->io.c, 50);
    }
    h->misses++;
    return TAH_E_CODEC;
}
typedef struct {uint16_t reg; uint8_t mask, value; uint16_t us;} ThorAudStep;   /* us: the wait after it */
static inline int tah_run(ThorAudHw *h, const ThorAudStep *s, unsigned n) {
    for (unsigned i = 0; i < n; ++i) {
        uint8_t v = 0;
        int e = tah_dev_rd(h, 1, s[i].reg, &v);
        if (!e) e = tah_dev_wr(h, 1, s[i].reg, (uint8_t)((v & ~s[i].mask) | (s[i].value & s[i].mask)));
        if (e) return e;
        if (s[i].us) h->io.us(h->io.c, s[i].us);
    }
    return 0;
}
/* A teardown goes on after a failed step, so that one lost command does not leave the amplifier on. */
static inline int tah_run_all(ThorAudHw *h, const ThorAudStep *s, unsigned n) {
    int first = 0;
    for (unsigned i = 0; i < n; ++i) {const int e = tah_run(h, s + i, 1); if (e && !first) first = e;}
    return first;
}
#define TAH_RUN(h, t) tah_run(h, t, sizeof t / sizeof t[0])
#define TAH_RUN_ALL(h, t) tah_run_all(h, t, sizeof t / sizeof t[0])

/* The codec's reset, active low. Its 1.8 V rail is on. */
static inline int tah_codec_reset(ThorAudHw *h) {
    (void)tah_wr(h, TAH_TLMM, 4, 0);
    (void)tah_wr(h, TAH_TLMM, 0, 1u << 9 | 7u << 6);   /* GPIO, output, 16 mA (dts) */
    h->io.us(h->io.c, 20000);
    (void)tah_wr(h, TAH_TLMM, 4, 2);
    h->io.us(h->io.c, 20000);
    return (tah_rd(h, TAH_TLMM, 0) & 0x3fcu) == (1u << 9 | 7u << 6) && (tah_rd(h, TAH_TLMM, 4) & 3u) == 3u ? 0 : TAH_E_RESET;
}
/* Read only. The RX macro's path registers lie 0xc0 apart from codec version 2.5 on; SM8550 is 2.6. */
static inline int tah_identify(ThorAudHw *h) {
    h->core = (tah_rd(h, TAH_VA, 0xc0) & 0xffu) | (tah_rd(h, TAH_VA, 0xc4) & 0xffu) << 8 | (tah_rd(h, TAH_VA, 0xc8) & 0xffu) << 16;
    if (h->core != 0x600f02u && h->core != 0x610f02u) return TAH_E_CORE;
    for (unsigned m = 0; m < 2; ++m) h->version[m] = tah_rd(h, tah_swr(m), 0);
    return 0;
}
static inline int tah_master(ThorAudHw *h, unsigned m) {
    static const struct {uint16_t reg; uint32_t v;} start[] = {{0x018, 1}, {0x5060, 1}, {0x314, 7u | 1u << 31}, {0x004, 1}, {0x004, 2},
        {0x5008, 0xffffffffu}, {0x5004, 0x1ffff}, {0x004, 3}};
    const unsigned w = tah_swr(m);
    h->version[m] = tah_rd(h, w, 0);
    if (h->version[m] >> 24 != 2) return TAH_E_MASTER;
    (void)tah_wr(h, w, 0x008, 1);
    h->io.us(h->io.c, 1000);
    (void)tah_wr(h, w, 0x101c, 1u << 3 | 7u);   /* 50 rows, 16 columns */
    (void)tah_wr(h, w, 0x500, 1);
    tah_up(h, w, 0x1048, 0x1fu << 17, 0x1fu << 17);
    for (unsigned i = 0; i < sizeof start / sizeof start[0]; ++i) (void)tah_wr(h, w, start[i].reg, start[i].v);
    unsigned i = 0;
    for (; !(tah_rd(h, w, 0x5064) & 1u); ++i) {if (i == 500) return TAH_E_LINK; h->io.us(h->io.c, 1000);}
    /* The codec by its id: dts sdw20217010d00, unique id 4 on the RX master, 3 on the TX master. The RX bus has a second device,
     * 0217:f002, which Linux finds as number 1 with the codec as number 2 (measured on this Thor, 2026-12-25). */
    const uint32_t id1 = 0x01170220u | (m ? 3u : 4u);
    for (i = 0; i < 200; ++i) {
        h->slaves[m] = tah_rd(h, w, 0x1090);
        for (uint8_t dev = 1; dev <= 11; ++dev) {
            if (!((h->slaves[m] >> (2 * dev)) & 3u)) continue;
            h->id[m][0] = tah_rd(h, w, 0x530u + 8u * dev); h->id[m][1] = tah_rd(h, w, 0x534u + 8u * dev);
            if (h->id[m][0] == id1 && (h->id[m][1] & 0xffffu) == 0x000du) {h->dev[m] = dev; return 0;}
        }
        h->io.us(h->io.c, 5000);
    }
    return h->slaves[m] & 0xfffffcu ? TAH_E_ID : TAH_E_ATTACH;
}
/* Pins, macro clocks, both masters, the codec's start. Once per boot; nothing can be heard. */
static inline int tah_init(ThorAudHw *h) {
    static const struct {uint8_t pin, pull, slew;} pins[] = {{0, 0, 0}, {1, 2, 2}, {2, 2, 4}, {14, 2, 6}, {3, 0, 8}, {4, 2, 10}, {5, 2, 12}};
    static const ThorAudStep codec[] = {
        {0x3103, 0x0e, 0x0e, 0}, {0x3103, 0x80, 0x80, 1000}, {0x3103, 0x40, 0x40, 1000}, {0x312a, 0x10, 0, 0}, {0x3029, 0xf0, 0x80, 0},
        {0x3001, 0x80, 0x80, 0}, {0x3001, 0x40, 0x40, 10000}, {0x3001, 0x40, 0, 0}, {0x3132, 0xf0, 0, 0}, {0x3140, 0x1f, 0x15, 0},
        {0x3141, 0x1f, 0x15, 0}, {0x30dd, 0xc0, 0x80, 0}, {0x345b, 0x02, 0x02, 0}, {0x31e1, 0xff, 0x14, 0}, {0x31df, 0x1f, 0x08, 0},
        {0x34d0, 0xff, 0x55, 0}, {0x34d1, 0xff, 0x44, 0}, {0x34d2, 0xff, 0x11, 0}, {0x34d3, 0xff, 0, 0}, {0x34d4, 0xff, 0, 0},
        {0x306b, 0xe0, 0xe0, 0}, {0x306e, 0xe0, 0xe0, 0}, {0x3071, 0xe0, 0xe0, 0}, {0x3074, 0xe0, 0xe0, 0}, {0x308f, 0x01, 0, 0},
        {0x30e2, 0xc0, 0xc0, 0}, {0x3023, 0x3f, 0x10, 0}, {0x3025, 0x3f, 0x10, 0}};
    int e = tah_identify(h);
    if (e) return e;
    uint32_t slew = tah_rd(h, TAH_SLEW, 0);
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; ++i) {
        (void)tah_wr(h, TAH_LPI, pins[i].pin * 0x1000u, 1u << 2 | pins[i].pull);   /* function 1, 2 mA */
        slew = (slew & ~(3u << pins[i].slew)) | 1u << pins[i].slew;
    }
    (void)tah_wr(h, TAH_SLEW, 0, slew);
    tah_up(h, TAH_VA, 0x0, 1, 1); tah_up(h, TAH_VA, 0x4, 3, 3); tah_up(h, TAH_VA, 0x4, 3, 1); tah_up(h, TAH_VA, 0x80, 2, 2);
    for (uint32_t r = 0xd0; r <= 0xd8; r += 4) tah_up(h, TAH_VA, r, 0xee, 0xcc);
    tah_up(h, TAH_VA, 0x8, 2, 2); tah_up(h, TAH_VA, 0x8, 1, 1); tah_up(h, TAH_VA, 0x8, 2, 0);
    tah_up(h, TAH_TXM, 0x90, 1, 1); tah_up(h, TAH_TXM, 0x0, 1, 1); tah_up(h, TAH_TXM, 0x4, 1, 1);
    tah_up(h, TAH_TXM, 0x8, 2, 2); tah_up(h, TAH_TXM, 0x8, 1, 1); tah_up(h, TAH_TXM, 0x8, 2, 0);
    tah_up(h, TAH_RXM, 0x100, 3, 3); tah_up(h, TAH_RXM, 0x104, 2, 0); tah_up(h, TAH_RXM, 0x104, 1, 1);
    tah_up(h, TAH_RXM, 0x108, 2, 2); tah_up(h, TAH_RXM, 0x108, 1, 1); tah_up(h, TAH_RXM, 0x108, 2, 0);
    if ((e = tah_master(h, 1)) || (e = tah_master(h, 0))) return e;
    for (unsigned m = 0; m < 2; ++m) if ((e = tah_dev_wr(h, m, 0xe0, 1)) || (e = tah_dev_wr(h, m, 0xf0, 1))) return e;
    if ((e = TAH_RUN(h, codec))) return e;
    return h->refused ? TAH_E_REFUSED : 0;
}

/* One data port on the master and in the device, both banks. The device's ports are of the simple type: no second offset, no hctrl. */
typedef struct {uint8_t m, port, dport, interval, offset1, hctrl, word, pack, lane, channels;} ThorAudPort;   /* pack 0xff: not written */
static inline int tah_port(ThorAudHw *h, const ThorAudPort *p, int on) {
    const unsigned w = tah_swr(p->m);
    const uint32_t at = 0x1000u + 0x100u * p->port;
    const uint16_t dp = (uint16_t)(0x100u * p->dport);
    int e = 0;
    if (on) {
        e = tah_dev_wr(h, p->m, dp + 2, 0);
        if (!e) e = tah_dev_wr(h, p->m, dp + 3, p->word);
        for (uint16_t b = 0; b <= 0x10 && !e; b += 0x10)
            if (!(e = tah_dev_wr(h, p->m, dp + 0x22 + b, p->interval)) && !(e = tah_dev_wr(h, p->m, dp + 0x24 + b, p->offset1)))
                e = tah_dev_wr(h, p->m, dp + 0x28 + b, p->lane);
        if (!e) e = tah_dev_wr(h, p->m, dp + 5, p->channels);
    }
    for (uint16_t b = 0; b <= 0x10; b += 0x10) {const int f = tah_dev_wr(h, p->m, dp + 0x20 + b, on && !e ? p->channels : 0); if (!e) e = f;}
    for (uint32_t b = 0; b <= 0x40; b += 0x40) {
        if (on) {
            (void)tah_wr(h, w, at + 0x28 + b, p->lane);
            (void)tah_wr(h, w, at + 0x34 + b, p->hctrl);
            if (p->pack != 0xff) (void)tah_wr(h, w, at + 0x38 + b, p->pack);
        }
        (void)tah_wr(h, w, at + 0x24 + b, p->interval | (uint32_t)p->offset1 << 8 | (uint32_t)(on && !e ? p->channels : 0) << 24);
    }
    if (on) (void)tah_wr(h, w, at + 0x2c, p->word);
    return e;
}
static const ThorAudPort tah_ports_out[2] = {{0, 1, 1, 0x03, 0, 0xf0, 1, 0xff, 1, 3}, {0, 2, 2, 0x3f, 0, 0x63, 7, 0, 0, 1}};   /* HPH L R, CLSH */
static const ThorAudPort tah_ports_in[2] = {{1, 3, 3, 3, 1, 0xf0, 0, 0xff, 0, 8}, {1, 2, 1, 1, 0, 0xf0, 0, 0xff, 2, 2}};      /* DMIC3, ADC2 */

/* ---- headphones ---- */
static inline uint32_t tah_path(unsigned n) {return 0x400u + 0xc0u * n;}
static inline void tah_out_mute(ThorAudHw *h, int mute) {for (unsigned n = 0; n < 2; ++n) tah_up(h, TAH_RXM, tah_path(n), 0x10, mute ? 0x10 : 0);}
/* The digital path and the ports, muted. The macro's compander stays off: the codec's gain is a fixed register, so nothing would undo it. */
static inline int tah_out_path(ThorAudHw *h) {
    for (unsigned n = 0; n < 2; ++n) {
        const uint32_t p = tah_path(n);
        (void)tah_wr(h, TAH_RXM, 0x180 + 8 * n, 5 + n);   /* INTn_1 MIX1 INP0 = RXn */
        (void)tah_wr(h, TAH_RXM, 0x184 + 8 * n, 0);
        tah_up(h, TAH_RXM, p + 0x34, 7, 2);
        tah_up(h, TAH_RXM, p, 0x1f, 0x14);                /* muted, 48 kHz */
        tah_up(h, TAH_RXM, p + 0x40, 1, 1);
        tah_up(h, TAH_RXM, p + 0xc, 3, 3);
        tah_up(h, TAH_RXM, n ? 0x3c : 0x28, 0x80, 0x80);
        tah_up(h, TAH_RXM, p + 0x10, 3, 3);
        tah_up(h, TAH_RXM, 0x200, 1, 1);                  /* class H, 16 ohm */
        (void)tah_wr(h, TAH_RXM, 0x220, 0xc0);
        tah_up(h, TAH_RXM, 0x21c, 0xf, 0);
        tah_up(h, TAH_RXM, 0x20c, 0x3f, 0x1c);
        tah_up(h, TAH_RXM, 0x208, 7, 0);
        tah_up(h, TAH_RXM, p + 4, 0x42, 0x40);
        tah_up(h, TAH_RXM, p + 8, 1, 1);                  /* CLSH_DSM_OUT */
        (void)tah_wr(h, TAH_RXM, p + 0x14, 0);            /* 0 dB */
        tah_up(h, TAH_RXM, p, 0x20, 0x20);
    }
    for (unsigned i = 0; i < 2; ++i) {const int e = tah_port(h, tah_ports_out + i, 1); if (e) return e;}
    return h->refused ? TAH_E_REFUSED : 0;
}
static inline int tah_out_off(ThorAudHw *h) {
    static const ThorAudStep off[] = {
        {0x3009, 0x80, 0, 0}, {0x3009, 0x40, 0, 21000}, {0x3009, 0x20, 0, 0}, {0x3009, 0x10, 0, 0}, {0x3465, 7, 0, 0}, {0x3466, 7, 0, 0},
        {0x3009, 0x0c, 0, 0}, {0x30a5, 0xe0, 0xe0, 0}, {0x3008, 0x40, 0, 100}, {0x30af, 0xe0, 0xe0, 500}, {0x3008, 0x80, 0, 500},
        {0x3098, 0xff, 0x3a, 500}, {0x3138, 0x20, 0, 0}, {0x30bf, 0xf0, 0x80, 0}, {0x30d1, 0x0e, 0x06, 0}, {0x3008, 0x04, 0, 0},
        {0x30a8, 0xf0, 0x70, 0}, {0x3008, 0x08, 0, 0}, {0x3133, 0x1f, 1, 0}, {0x3136, 0x1f, 1, 0}, {0x344e, 0x0c, 0, 0}, {0x3409, 0x03, 0, 0},
        {0x3008, 0x01, 0, 0}, {0x3408, 0x02, 0, 0}, {0x3408, 0x01, 0, 0}};
    tah_out_mute(h, 1);
    h->io.us(h->io.c, 20000);
    int e = TAH_RUN_ALL(h, off);
    for (unsigned i = 0; i < 2; ++i) {const int f = tah_port(h, tah_ports_out + i, 0); if (!e) e = f;}
    for (unsigned n = 0; n < 2; ++n) {
        const uint32_t p = tah_path(n);
        tah_up(h, TAH_RXM, p + 0x40, 1, 0);
        tah_up(h, TAH_RXM, p, 0x20, 0); tah_up(h, TAH_RXM, p, 0x40, 0x40); tah_up(h, TAH_RXM, p, 0x40, 0);
        tah_up(h, TAH_RXM, p + 0xc, 3, 0);
        tah_up(h, TAH_RXM, p + 4, 0x40, 0);
        tah_up(h, TAH_RXM, p + 8, 1, 0);
        tah_up(h, TAH_RXM, n ? 0x3c : 0x28, 0x80, 0);
        (void)tah_wr(h, TAH_RXM, 0x180 + 8 * n, 0);
    }
    tah_up(h, TAH_RXM, 0x200, 1, 0);
    return e;
}
/* The codec's amplifier: class H in the mode of AYN's UCM (CLS_H_ULP), analog gain 0 dB less hph_cut. The DSP already sends silence. Undoes itself. */
static inline int tah_out_on(ThorAudHw *h) {
    static const ThorAudStep on[] = {
        {0x3408, 0x01, 0x01, 0}, {0x3008, 0x01, 0x01, 0}, {0x340d, 0x40, 0, 0}, {0x340e, 0x40, 0, 0}, {0x340f, 0x40, 0, 0}, {0x3408, 0x02, 0x02, 0},
        {0x3128, 0x10, 0x10, 0},
        {0x3409, 0x01, 0x01, 0}, {0x344e, 0x04, 0x04, 0}, {0x30d9, 0x80, 0, 0}, {0x3409, 0x02, 0x02, 0}, {0x344e, 0x08, 0x08, 0},
        {0x3133, 0x1f, 2, 0}, {0x3414, 0x02, 0, 0}, {0x30d3, 0x20, 0x20, 0}, {0x3136, 0x1f, 2, 0}, {0x3414, 0x01, 0, 0}, {0x30d6, 0x20, 0x20, 0},
        {0x3008, 0x02, 0, 0}, {0x3008, 0x04, 0, 0}, {0x30a8, 0xf0, 0x70, 0}, {0x30af, 0xe0, 0xa0, 100}, {0x3099, 0x02, 0x02, 0}, {0x3098, 0xff, 0x1c, 0},
        {0x30a5, 0xe0, 0xe0, 0}, {0x3008, 0x40, 0x40, 100}, {0x30af, 0xe0, 0xe0, 500}, {0x30c7, 0x0f, 0x0a, 0}, {0x30c7, 0xf0, 0xa0, 100},
        {0x3008, 0x08, 0, 0}, {0x3008, 0x80, 0x80, 500}, {0x3099, 0x02, 0, 0}, {0x3098, 0xff, 0x3a, 500},
        {0x3009, 0x0c, 0x08, 0}, {0x30de, 0x01, 0x01, 0}, {0x3009, 0x20, 0x20, 0}, {0x3009, 0x10, 0x10, 0}, {0x3009, 0x0c, 0x0c, 100},
        {0x3465, 7, 3, 0}, {0x3466, 7, 3, 0},
        {0x3009, 0x80, 0x80, 0}, {0x3009, 0x40, 0x40, 20000}, {0x30de, 0x01, 0, 0}, {0x313a, 0x02, 0x02, 0}};
    uint8_t hph = 0, left = 0, right = 0;
    const uint8_t g = (uint8_t)(4 + (h->hph_cut > 20 ? 20 : h->hph_cut));
    const ThorAudStep gain[] = {{0x30d3, 0x1f, g, 0}, {0x30d6, 0x1f, g, 0}};
    int e = TAH_RUN(h, gain);
    if (!e) e = TAH_RUN(h, on);
    if (!e && !(e = tah_dev_rd(h, 1, 0x3009, &hph)) && !(e = tah_dev_rd(h, 1, 0x30d3, &left)) && !(e = tah_dev_rd(h, 1, 0x30d6, &right)) &&
        ((hph & 0xfc) != 0xfc || (left & 0x3f) != (0x20 | g) || (right & 0x3f) != (0x20 | g))) e = TAH_E_BACK;
    if (e) (void)tah_out_off(h);
    return e;
}

/* A lost store leaves no trace of its own: is every stage of the headphone amplifier off? */
static inline int tah_out_quiet(ThorAudHw *h) {
    uint8_t hph = 0, supply = 0, clock = 0;
    const int e = tah_dev_rd(h, 1, 0x3009, &hph) || tah_dev_rd(h, 1, 0x3008, &supply) || tah_dev_rd(h, 1, 0x3408, &clock);
    return e ? TAH_E_CODEC : (hph & 0xf0) || (supply & 0xc0) || (clock & 3) ? TAH_E_BACK : 0;
}
/* ---- the socket: the switch in it, as Linux wcd_mbhc_initialise and mbhc_plug_detect_fn. The device tree names neither contact normally
 * closed, so both are normally open. The switch reports one direction at a time: bit 5 of 0x3014 set, a plug going in; clear, coming out.
 * What kind of plug it is, is not measured: that needs the mic bias and current sources. ---- */
static inline int tah_jack_on(ThorAudHw *h) {
    static const ThorAudStep on[] = {
        {0x31b1, 0x1f, 8, 0}, {0x3014, 0x10, 0x10, 0}, {0x3014, 0x08, 0x08, 0}, {0x3014, 0x01, 0x01, 0}, {0x3014, 0x20, 0x20, 0}, {0x3014, 0x04, 0x04, 0},
        {0x3122, 0x0f, 6, 0}, {0x3120, 0x03, 2, 0}, {0x3015, 0x01, 0x01, 0}, {0x3120, 0x80, 0x80, 0}, {0x346b, 0xff, 0xef, 0}, {0x3014, 0x80, 0x80, 0}};
    uint8_t mech = 0;
    int e = TAH_RUN(h, on);
    if (!e && !(e = tah_dev_rd(h, 1, 0x3014, &mech)) && (mech & 0xfd) != 0xbd) e = TAH_E_BACK;
    return e;
}
/* 0 nothing new, 1 a plug went in, 2 it came out, or an error. Acknowledged first, then turned round, as Linux does. */
static inline int tah_jack_event(ThorAudHw *h) {
    uint8_t status = 0, mech = 0;
    int e = tah_dev_rd(h, 1, 0x346e, &status);
    if (e || !(status & 0x10)) return e;
    if ((e = tah_dev_wr(h, 1, 0x3471, 0x10)) || (e = tah_dev_rd(h, 1, 0x3014, &mech))) return e;
    if ((mech & 0x9d) != 0x9d) return TAH_E_BACK;   /* the codec lost its settings */
    if ((e = tah_dev_wr(h, 1, 0x3014, (uint8_t)(mech ^ 0x20)))) return e;
    return mech & 0x20 ? 1 : 2;
}

/* ---- microphone: 0 the internal one (DMIC3 on mic bias 3), 1 the headset's (AMIC2 on mic bias 2, ADC2) ---- */
static inline void tah_in_mute(ThorAudHw *h, int mute) {tah_up(h, TAH_TXM, 0x400, 0x10, mute ? 0x10 : 0);}
static inline int tah_in_off(ThorAudHw *h, unsigned headset) {
    static const ThorAudStep dmic[] = {{0x345d, 0x08, 0, 0}, {0x3025, 0xc0, 0, 0}, {0x3417, 0x01, 0, 0}, {0x3408, 0x10, 0, 0}, {0x3409, 0xf0, 0, 0}};
    static const ThorAudStep amic[] = {{0x3410, 0xf0, 0, 0}, {0x3409, 0x20, 0, 0}, {0x3408, 0x08, 0, 0}, {0x3023, 0xc0, 0, 0}, {0x3417, 0x01, 0, 0},
        {0x3408, 0x10, 0, 0}, {0x3409, 0xf0, 0, 0}};
    tah_in_mute(h, 1);
    int e = headset ? TAH_RUN_ALL(h, amic) : TAH_RUN_ALL(h, dmic);
    const int f = tah_port(h, tah_ports_in + (headset ? 1 : 0), 0);
    tah_up(h, TAH_TXM, 0x400, 0x20, 0);
    (void)tah_wr(h, TAH_TXM, 0x100, 0);
    return e ? e : f;
}
static inline int tah_in_on(ThorAudHw *h, unsigned headset) {   /* leaves the decimator muted; undoes itself */
    static const ThorAudStep dmic[] = {{0x3409, 0xf0, 0xf0, 0}, {0x3408, 0x10, 0x10, 0}, {0x3417, 0x01, 0x01, 0}, {0x3025, 0xff, 0x50, 1000},
        {0x345a, 0x02, 0, 250}, {0x3462, 0xf0, 0x30, 0}, {0x345d, 0x08, 0x08, 0}, {0x345b, 0x06, 0x06, 0}};
    static const ThorAudStep amic[] = {{0x3409, 0xf0, 0xf0, 0}, {0x3408, 0x10, 0x10, 0}, {0x3417, 0x01, 0x01, 0}, {0x3023, 0xff, 0x50, 1000},
        {0x3127, 0x80, 0, 0}, {0x3408, 0x18, 0x18, 0}, {0x3457, 0x03, 0x02, 0}, {0x300f, 0x20, 0x20, 0}, {0x3410, 0xf0, 0x30, 0},
        {0x3409, 0x20, 0x20, 0}, {0x300f, 0x20, 0, 0}, {0x300f, 0x1f, 10, 0}};
    int e = headset ? TAH_RUN(h, amic) : TAH_RUN(h, dmic);
    if (!e) e = tah_port(h, tah_ports_in + (headset ? 1 : 0), 1);
    if (!e) {
        tah_up(h, TAH_TXM, 0x100, 0xf, headset ? 2 : 8);   /* SWR_MIC1 or SWR_MIC7 */
        tah_up(h, TAH_TXM, 0x104, 3, 1);
        tah_up(h, TAH_TXM, 0x404, 0x80 | 0x60 | 0x06, 0x40);   /* SWR, 150 Hz high-pass */
        tah_up(h, TAH_TXM, 0x400, 0x3f, 0x14);             /* muted, 48 kHz */
        tah_up(h, TAH_TXM, 0x400, 0x20, 0x20);
        (void)tah_wr(h, TAH_TXM, 0x40c, headset ? 0 : 16); /* UCM: DEC0 volume 100 for the internal microphone */
        if (h->refused) e = TAH_E_REFUSED;
    }
    if (e) (void)tah_in_off(h, headset);
    return e;
}
#endif
