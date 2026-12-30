/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor speakers: the register side. Two AW88166 amplifiers (I2C 0x34 left, 0x35 right) on I2C hub SE2, their reset pins TLMM 103 (left)
 * and 100 (right), the I2S pins LPI 12 13 17 18. Board values: hw/thor/thor-live.dts. Clocks: gcc-sm8550.c.
 *
 * Which reads can stop the machine: only those of a block without its clock.
 *   GCC      the clock controller itself; ThorInputProbe.cpp and ThorBtm.cpp read the same three pages on this device.
 *   TLMM     no clock of its own in the device tree; ThorBtm.cpp and ThorPad.cpp read other pins of the block on this device. 20, 21, 100, 103
 *            lie outside gpio-reserved-ranges (32 to 39).
 *   SE2      needs gcc_qupv3_i2c_s2_clk (vote bit 12, status 0x1703c), i2c_core (bit 8, 0x23144) and i2c_s_ahb (bit 7, 0x23140). The first
 *            two have no hardware gating, so with their vote in and CLK_OFF clear they run. s_ahb is hardware gated: its CLK_OFF is set
 *            between accesses, on SE3 of this device too (0x80000002 with working transfers), so for it only the vote counts. tsk_rd refuses SE2 until tsk_gate passed.
 *   LPI      needs the DSP's macro and dcodec votes; tsk_rd refuses it until the caller, who holds them, set lpass.
 *
 * Every store passes tsk_ok, every amplifier register tsk_amp_ok. Order, limits, stops and undo: SPEAKERS.md of the audio lane.
 *   thor-aud=6   registers of the ACF, powered and clocked, muted, chip DSP bypassed
 *   thor-aud=7   the same, unmuted at a fixed 320 steps (-30.1 dB) below full scale
 *   thor-aud=8   as 7 with the chip DSP: program and configuration loaded, both CRCs, 0x4a from the fuses, watchdog, then not bypassed
 *   thor-vol=1..4 with level 8 only: after that unmute at 320 steps the volume rises by at most 64 steps (6 dB) at a time, each time after a
 *                check of status, registers and watchdog that passed, to the end volume of ThorSpk.h
 * 0x44 stored while powered down reads back 0 (measured, T188C). Linux never stores 0x43, 0x44, 0x4a in that state. Here they are stored at the
 * second of its two places only: powered, PLL locked, before the CRCs. In that state Linux' values were read on this device. 0x4b goes with them.
 * The votes in 0x52008 are never taken back: ThorWcnUp.cpp stops the WiFi when a bit it saw set disappears.
 * Pure, header only. */
#ifndef THOR_SPK_HW_H
#define THOR_SPK_HW_H
#include <stdint.h>
#include "GeniI2c.h"
#include "ThorSpk.h"
#include "ThorSpkAcf.h"

enum {TSK_VOTE, TSK_S2, TSK_HALT, TSK_SE2, TSK_T20, TSK_T21, TSK_T100, TSK_T103, TSK_L12, TSK_L13, TSK_L17, TSK_L18, TSK_WINDOWS};
static const uint64_t thor_spk_windows[TSK_WINDOWS] = {   /* one 4 KiB page each */
    0x00152000ull, 0x00117000ull, 0x00123000ull, 0x00988000ull, 0x0f114000ull, 0x0f115000ull, 0x0f164000ull, 0x0f167000ull,
    0x06e8c000ull, 0x06e8d000ull, 0x06e91000ull, 0x06e92000ull};
#define TSK_VOTE_AT 0x008u
#define TSK_VOTE_S2 (1u << 12)
#define TSK_VOTE_SHARED (1u << 8 | 1u << 7)      /* hub core and s_ahb: the bottom touch needs them too */
#define TSK_VOTE_ALL (TSK_VOTE_S2 | TSK_VOTE_SHARED)
#define TSK_CLK_OFF 0x80000000u
enum {TSK_GATE_VOTE = 1, TSK_GATE_S2 = 2, TSK_GATE_CORE = 4, TSK_GATE_RCG = 8};
typedef struct {
    void *c;
    uint32_t (*rd)(void *c, unsigned window, uint32_t offset);
    void (*wr)(void *c, unsigned window, uint32_t offset, uint32_t value);
    void (*us)(void *c, uint32_t microseconds);
    int (*vote)(void *c, uint32_t bits);            /* sets bits of 0x52008 under the lock of the other users; 0: they read back */
    int (*settled)(void *c);                        /* the bottom touch, which votes without that lock, is over its setup */
    void (*tick)(void *tick_c);                     /* keeps silence queued for the DSP during a wait; may be null */
    void *tick_c;
} ThorSpkIo;
typedef struct {
    ThorSpkIo io;
    int open, lpass;               /* SE2 may be read; the LPI pins may be read */
    uint32_t refused;
    volatile uint32_t *k;          /* TSPK_WORDS */
    /* levels 6 and up */
    unsigned level;
    ThorSpkSide side[2];
    GeniI2c bus;
    int bus_ready, bus_bad, latched, pins_on;
    uint16_t ctl[2];               /* 0x04 as last stored */
    uint8_t dsp_ok[2];             /* level 8: both CRCs passed and the watchdog counted since the last load */
    uint16_t vcalb[2];             /* 0x4a as computed from the fuses, 0 before */
    uint8_t vol_ok[2];             /* the last access to 0x05 was a read that gave 320 steps or more */
    unsigned gain;                 /* thor-vol: how many steps the volume may rise above 320; 0 without it */
    uint16_t raised[2];            /* how many it has risen, from the attempt on */
    uint8_t checked[2];            /* tsk_check passed since the last store to 0x05 */
    uint32_t lpi_was[4], refused_last, transfers;
    int error;
    uint32_t error_at, error_value;   /* side << 8 | register, what was read */
    void (*idle)(void *idle_c);    /* with the microphone: takes its periods between two transfers; else null */
    void *idle_c;
} ThorSpk;

static inline uint32_t tsk_rd(ThorSpk *s, unsigned w, uint32_t off) {
    if (w >= TSK_WINDOWS || off > 0xffcu || (off & 3u) || (w == TSK_SE2 && !s->open) || (w >= TSK_L12 && !s->lpass)) {s->refused++; return 0;}
    return s->io.rd(s->io.c, w, off);
}
/* GCC only. 0: SE2 has its clocks, from the crystal; else why not. */
static inline uint32_t tsk_gate(ThorSpk *s) {
    const uint32_t vote = tsk_rd(s, TSK_VOTE, TSK_VOTE_AT), s2 = tsk_rd(s, TSK_S2, 0x03c), core = tsk_rd(s, TSK_HALT, 0x144), cfg = tsk_rd(s, TSK_S2, 0x044);
    s->k[TSPK_VOTE] = vote; s->k[TSPK_S2] = s2; s->k[TSPK_CORE] = core; s->k[TSPK_SAHB] = tsk_rd(s, TSK_HALT, 0x140);
    s->k[TSPK_RCG_CMD] = tsk_rd(s, TSK_S2, 0x040); s->k[TSPK_RCG_CFG] = cfg;
    const uint32_t g = ((vote & TSK_VOTE_ALL) != TSK_VOTE_ALL ? TSK_GATE_VOTE : 0u) | (s2 & TSK_CLK_OFF ? TSK_GATE_S2 : 0u) |
        (core & TSK_CLK_OFF ? TSK_GATE_CORE : 0u) | ((cfg & 0x71fu) > 1u ? TSK_GATE_RCG : 0u);
    s->k[TSPK_GATE] = g;
    s->open = !g;
    return g;
}
static inline void tsk_engine_words(ThorSpk *s) {
    static const uint16_t at[7] = {GENI_FW_REVISION, GENI_STATUS, GENI_IF_DISABLE, GENI_HW_PARAM_0, GENI_HW_PARAM_1, GENI_CLK_CFG, GENI_SCL_COUNTERS};
    for (unsigned i = 0; i < 7; ++i) s->k[TSPK_SE + i] = tsk_rd(s, TSK_SE2, at[i]);
}
/* ---- levels 6 and up ---- */
enum {   /* results */
    TSK_E_FILE = -40, TSK_E_TOUCH = -41, TSK_E_CLOCK = -42, TSK_E_ENGINE = -43, TSK_E_PIN = -44, TSK_E_LINE = -45, TSK_E_ID = -46, TSK_E_I2C = -47,
    TSK_E_BACK = -48, TSK_E_PLL = -49, TSK_E_BOOST = -50, TSK_E_VOLUME = -51, TSK_E_STATUS = -52, TSK_E_REFUSED = -53, TSK_E_MEMORY = -54, TSK_E_CRC = -55, TSK_E_WATCHDOG = -56, TSK_E_BATTERY = -57,
    TSK_E_LATCHED = -58
};
#define TSK_LV_MUTED 6u
#define TSK_LV_LOW 7u
#define TSK_LV_DSP 8u
#define TSK_CHIP 0x2066u
#define TSK_VOL_MIN 320u                         /* steps of 6.02 / 64 dB below full scale */
#define TSK_VOL_FADE 64u                         /* the largest rise at once, 6 dB */
#define TSK_VOL_LOW (0x8000u | TSK_VOL_MIN)
#define TSK_VOL_OFF 0x83ffu
#define TSK_HMUTE 0x100u
#define TSK_DSPBY 4u
#define TSK_AMPPD 2u
#define TSK_PWDN 1u
#define TSK_CTL 0x5240u                          /* 0x04 without those four: checked against the file */
#define TSK_CTL_MUTED (TSK_CTL | TSK_HMUTE | TSK_DSPBY)   /* powered, muted, chip DSP bypassed */
#define TSK_CTL_OFF (TSK_CTL | TSK_HMUTE | TSK_DSPBY | TSK_AMPPD | TSK_PWDN)
#define TSK_TXEN 0x200u                          /* 0x08 */
#define TSK_ST_CLOCK 0x011u                      /* 0x01: PLL locked, clocks stable */
#define TSK_ST_RUN 0x311u                        /* also boost finished, amplifier switching (Linux: noise gate off) */
#define TSK_ST_FAULT 0x482eu                     /* supply low, boost and amplifier over current, no clock, DVDD low, over temperature */
#define TSK_RESET_CTL 0x200u                     /* TLMM: GPIO, output, 2 mA, no pull */
#define TSK_I2C_CTL 0x007u                       /* TLMM: i2chub0_se2, 2 mA, pull-up (dts) */
#define TSK_LPI_CTL 0x2c8u                       /* LPI: i2s3, output enable, 8 mA, no pull (dts) */

static inline int tsk_ok(const ThorSpk *s, unsigned w, uint32_t off, uint32_t v) {
    static const uint16_t se[] = {0x20, 0x24, 0x28, 0x48, 0x254, 0x258, 0x260, 0x264, 0x26c, 0x270, 0x278, 0x284, 0x288, 0x604, 0x614, 0x618, 0x700, 0x80c, 0xe18, 0xe1c, 0xe30};
    if (s->level < TSK_LV_MUTED) return 0;
    switch (w) {
    case TSK_T100: case TSK_T103: return off == 0 ? v == TSK_RESET_CTL : off == 4 && (v == 0 || v == 2);
    case TSK_T20: case TSK_T21: return off == 0 && v == TSK_I2C_CTL;
    case TSK_L12: case TSK_L13: case TSK_L17: case TSK_L18:
        return s->lpass && (off == 0 ? v == TSK_LPI_CTL || (s->pins_on && v == s->lpi_was[w - TSK_L12]) : off == 4 && v == 2);
    case TSK_SE2: {
        if (!s->open) return 0;
        if (off == GENI_M_CMD0) {const uint32_t op = v >> 27, a = (v >> 9) & 0x7fu; return (op == GENI_OP_WRITE || op == GENI_OP_READ) && (a == 0x34u || a == 0x35u);}
        for (unsigned i = 0; i < sizeof se / sizeof se[0]; ++i) if (se[i] == off) return 1;
        return 0;
    }
    default: return 0;
    }
}
static inline int tsk_wr(ThorSpk *s, unsigned w, uint32_t off, uint32_t v) {
    if (!tsk_ok(s, w, off, v)) {s->refused++; s->refused_last = w << 16 | off; return TSK_E_REFUSED;}
    s->io.wr(s->io.c, w, off, v);
    return 0;
}
static inline int tsk_err(ThorSpk *s, int e, unsigned side, unsigned reg, uint32_t value) {
    if (!s->error) {s->error = e; s->error_at = side << 8 | reg; s->error_value = value;}
    return e;
}

static inline uint32_t tsk_crc_end(const ThorSpkSide *f, int cfg) {return cfg ? 0xd80u + f->cfg_bytes / 4u - 1u : 0x4c0u + f->fw_bytes / 4u - 1u;}
/* Louder than 320 steps: open, the chip DSP checked at the present volume, one fade step, within the end volume. */
static inline int tsk_raise_ok(const ThorSpk *s, unsigned side, unsigned up) {
    return s->level == TSK_LV_DSP && s->ctl[side] == TSK_CTL && s->dsp_ok[side] && s->vol_ok[side] && s->checked[side] &&
        up > s->raised[side] && up <= s->raised[side] + TSK_VOL_FADE && up <= s->gain;
}
/* What may be stored in an amplifier. The unmute needs a volume read back at 320 steps or more after its last store. */
static inline int tsk_amp_ok(const ThorSpk *s, unsigned side, unsigned reg, uint32_t v) {
    if (side > 1 || reg >= TSA_REGS || v > 0xffffu) return 0;
    const ThorSpkSide *f = &s->side[side];
    if (reg == 0x04) {
        if (v == TSK_CTL_OFF || v == (TSK_CTL_OFF & ~TSK_PWDN) || v == (TSK_CTL | TSK_HMUTE | TSK_DSPBY)) return 1;
        if (s->level == TSK_LV_DSP) return (v == (TSK_CTL | TSK_HMUTE) && s->vcalb[side]) || (v == TSK_CTL && s->dsp_ok[side] && s->vol_ok[side] && !s->raised[side]);
        return v == (TSK_CTL | TSK_DSPBY) && s->level == TSK_LV_LOW && s->vol_ok[side];
    }
    if (reg == 0x05) return (v & 0xfc00u) == 0x8000u && ((v & 0x3ffu) >= TSK_VOL_MIN || tsk_raise_ok(s, side, TSK_VOL_MIN - (v & 0x3ffu)));
    if (!(s->ctl[side] & TSK_HMUTE) || !f->has[reg]) return 0;      /* nothing else while it can be heard */
    if (reg == 0x08) return v == (f->value[reg] & ~TSK_TXEN);
    if (s->level == TSK_LV_DSP) {
        if (reg >= 0x43 && reg <= 0x4b && reg != 0x47 && (s->ctl[side] & (TSK_PWDN | TSK_AMPPD))) return 0;   /* would be lost */
        const uint32_t end = v & 0xfffu;
        if (reg == 0x17) return (v & ~1u) == (f->value[reg] & ~1u);              /* memory clock gate, for the CRC */
        if (reg == 0x18) return (v & ~0x8008u) == (f->value[reg] & ~0x8008u);    /* dither, memory clock source */
        if (reg == 0x4a) return v == f->value[reg] || (v && v == s->vcalb[side]);
        if (reg == 0x4b) return v == f->value[reg] || ((v & 0xc000u) == (f->value[reg] & 0xc000u) && (v & 0x3000u) != 0x3000u && (end == tsk_crc_end(f, 0) || end == tsk_crc_end(f, 1)));
    } else if (reg == 0x43 || reg == 0x44 || reg == 0x4a || reg == 0x4b) return 0;   /* the chip DSP's */
    return v == f->value[reg];
}
/* Runs the started transfer to its end. Any failure ends the use of the bus until the reboot. */
static inline int tsk_finish(ThorSpk *s, unsigned side, unsigned reg, int started, uint32_t step) {
    int r = started ? GeniFailed : GeniPending;
    ++s->transfers;
    for (unsigned part = 0; part < 4 && r == GeniPending; ++part) {   /* then cancel, abort, give up */
        for (uint32_t t = 0; t < 30000u && (r = geni_i2c_poll(&s->bus)) == GeniPending; t += step) s->io.us(s->io.c, step);
        if (r == GeniPending) r = geni_i2c_timeout(&s->bus);
    }
    if (r == GeniDone) {if (s->idle) s->idle(s->idle_c); return 0;}
    s->bus_bad = 1;
    return tsk_err(s, TSK_E_I2C, side, reg, s->bus.error_status);
}
static inline int tsk_amp_rd(ThorSpk *s, unsigned side, unsigned reg, uint32_t *v) {
    const uint8_t r = (uint8_t)reg;
    if (s->bus_bad || !s->bus_ready) return TSK_E_I2C;
    s->bus.address = (uint8_t)(0x34 + side);
    const int e = tsk_finish(s, side, reg, geni_i2c_start_read_bytes(&s->bus, &r, 1, 2), 20);
    if (e) return e;
    *v = (s->bus.rx & 0xffu) << 8 | ((s->bus.rx >> 8) & 0xffu);
    if (reg == 0x05) s->vol_ok[side] = (*v & 0xfc00u) == 0x8000u && (s->raised[side] ? (*v & 0x3ffu) == TSK_VOL_MIN - s->raised[side] : (*v & 0x3ffu) >= TSK_VOL_MIN);
    return 0;
}
static inline int tsk_amp_wr(ThorSpk *s, unsigned side, unsigned reg, uint32_t v) {
    if (s->bus_bad || !s->bus_ready) return TSK_E_I2C;
    if (!tsk_amp_ok(s, side, reg, v)) {s->refused++; s->refused_last = 0xff0000u | side << 8 | reg; return tsk_err(s, TSK_E_REFUSED, side, reg, v);}
    if (reg == 0x05) {s->vol_ok[side] = 0; s->checked[side] = 0; s->raised[side] = (uint16_t)((v & 0x3ffu) < TSK_VOL_MIN ? TSK_VOL_MIN - (v & 0x3ffu) : 0u);}
    const uint8_t b[3] = {(uint8_t)reg, (uint8_t)(v >> 8), (uint8_t)v};
    if (reg == 0x04) s->ctl[side] &= (uint16_t)(v | ~TSK_HMUTE);    /* counts as audible from the attempt on */
    s->bus.address = (uint8_t)(0x34 + side);
    const int e = tsk_finish(s, side, reg, geni_i2c_start_write_bytes(&s->bus, b, 3), 20);
    if (!e && reg == 0x04) s->ctl[side] = (uint16_t)v;
    return e;
}
static inline int tsk_amp_set(ThorSpk *s, unsigned side, unsigned reg, uint32_t v) {   /* store and read back */
    uint32_t got = 0;
    int e = tsk_amp_wr(s, side, reg, v);
    if (!e) e = tsk_amp_rd(s, side, reg, &got);
    return e ? e : got == v ? 0 : tsk_err(s, TSK_E_BACK, side, reg, got);
}
static inline int tsk_both(ThorSpk *s, unsigned reg, uint32_t v) {
    const int e = tsk_amp_set(s, 0, reg, v);
    return e ? e : tsk_amp_set(s, 1, reg, v);
}
static inline int tsk_reset(ThorSpk *s, uint32_t level) {   /* 0: both amplifiers in reset, silent, registers cleared; 2: released */
    (void)tsk_wr(s, TSK_T103, 4, level); (void)tsk_wr(s, TSK_T100, 4, level);
    (void)tsk_wr(s, TSK_T103, 0, TSK_RESET_CTL); (void)tsk_wr(s, TSK_T100, 0, TSK_RESET_CTL);
    int e = 0;
    for (unsigned i = 0; i < 2; ++i) {
        const unsigned w = i ? TSK_T100 : TSK_T103;
        if ((tsk_rd(s, w, 0) & 0x3ffu) != TSK_RESET_CTL || (tsk_rd(s, w, 4) & 3u) != (level ? 3u : 0u)) e = tsk_err(s, TSK_E_PIN, i, 0, tsk_rd(s, w, 4));
        if (!level) {s->ctl[i] = (uint16_t)TSK_CTL_OFF; s->vol_ok[i] = 0; s->dsp_ok[i] = 0; s->vcalb[i] = 0; s->raised[i] = 0; s->checked[i] = 0;}
    }
    return e;
}
static inline uint32_t tsk_bus_rd(void *c, uint32_t reg) {return tsk_rd((ThorSpk *)c, TSK_SE2, reg);}
static inline void tsk_bus_wr(void *c, uint32_t reg, uint32_t v) {(void)tsk_wr((ThorSpk *)c, TSK_SE2, reg, v);}
static inline int tsk_bus_up(ThorSpk *s) {
    if (s->bus_ready) return tsk_gate(s) ? tsk_err(s, TSK_E_CLOCK, 0, 0, s->k[TSPK_GATE]) : 0;
    if (!s->io.settled(s->io.c)) return tsk_err(s, TSK_E_TOUCH, 0, 0, 0);
    if ((tsk_rd(s, TSK_S2, 0x044) & 0x71fu) > 1u) return tsk_err(s, TSK_E_CLOCK, 0, 0, tsk_rd(s, TSK_S2, 0x044));   /* never written */
    if (s->io.vote(s->io.c, TSK_VOTE_ALL)) return tsk_err(s, TSK_E_CLOCK, 0, 1, tsk_rd(s, TSK_VOTE, TSK_VOTE_AT));
    for (unsigned i = 0; tsk_gate(s) && i < 100; ++i) s->io.us(s->io.c, 10);
    if (!s->open) return tsk_err(s, TSK_E_CLOCK, 0, 2, s->k[TSPK_GATE]);
    tsk_engine_words(s);
    if (((s->k[TSPK_SE] >> 8) & 0xffu) != GENI_PROTO_I2C || (s->k[TSPK_SE + 1] & 1u) || (s->k[TSPK_SE + 2] & 1u)) return tsk_err(s, TSK_E_ENGINE, 0, 0, s->k[TSPK_SE]);
    /* geni_se_io_init and qcom_geni_i2c_conf for 400 kHz from 19.2 MHz: divider 2, 5 high, 12 low, 24 in all */
    (void)tsk_wr(s, TSK_SE2, 0x28, tsk_rd(s, TSK_SE2, 0x28) | 0x7fu); (void)tsk_wr(s, TSK_SE2, 0xe30, tsk_rd(s, TSK_SE2, 0xe30) | 0xfu);
    (void)tsk_wr(s, TSK_SE2, 0x24, 0x7f); (void)tsk_wr(s, TSK_SE2, 0x20, 1); (void)tsk_wr(s, TSK_SE2, 0xe18, 0);
    (void)tsk_wr(s, TSK_SE2, GENI_CLK_CFG, 2u << 4 | 1u); (void)tsk_wr(s, TSK_SE2, GENI_SCL_COUNTERS, 5u << 20 | 12u << 10 | 24u);
    for (unsigned w = TSK_T20; w <= TSK_T21; ++w) {
        (void)tsk_wr(s, w, 0, TSK_I2C_CTL);
        if ((tsk_rd(s, w, 0) & 0x3ffu) != TSK_I2C_CTL) return tsk_err(s, TSK_E_PIN, 0, w, tsk_rd(s, w, 0));
    }
    s->io.us(s->io.c, 1000);
    for (unsigned w = TSK_T20; w <= TSK_T21; ++w) if (!(tsk_rd(s, w, 4) & 1u)) return tsk_err(s, TSK_E_LINE, 0, w, 0);
    const GeniIo io = {tsk_bus_rd, tsk_bus_wr, s};
    if (geni_i2c_prepare(&s->bus, &io, 0x34, 0)) return tsk_err(s, TSK_E_ENGINE, 0, 1, 0);
    s->bus_ready = 1;
    return 0;
}
/* ---- level 8: the chip DSP, in the order of aw88166.c ---- */
static inline void tsk_step(ThorSpk *s, unsigned side, unsigned step) {if (s->level == TSK_LV_DSP) s->k[TSPK_STEP] = side << 8 | step;}
/* Row D: the registers that tell why a step failed, read once, muted. 0x02 is left out: a read clears it. */
static inline void tsk_snap(ThorSpk *s) {
    static const uint8_t at[TSPK_SNAPS] = {0x01, 0x04, 0x17, 0x18, 0x20, 0x42, 0x43, 0x44, 0x4a, 0x4b};
    const unsigned side = (s->k[TSPK_STEP] >> 8) & 1u;
    const uint32_t kind = s->error ? 2u : 1u;                       /* a failure replaces the values of a good start */
    if (s->level != TSK_LV_DSP || s->k[TSPK_SNAPPED] >= kind || s->error == TSK_E_ID) return;
    for (unsigned i = 0; i < TSPK_SNAPS; ++i) {
        uint32_t v = 0;
        if (tsk_amp_rd(s, side, at[i], &v)) {s->k[TSPK_SNAPPED] = 3; return;}   /* a mix */
        s->k[TSPK_SNAP + i] = v;
    }
    s->k[TSPK_SNAPPED] = kind;
}
/* aw_dev_backup_sec_recovery: calibration start value and speaker resistance. */
static inline int tsk_sec(ThorSpk *s, unsigned i) {
    static const uint8_t at[3] = {0x4a, 0x43, 0x44};
    int e = 0;
    for (unsigned n = 0; n < 3 && !e; ++n) e = tsk_amp_set(s, i, at[n], s->side[i].value[at[n]]);
    return e;
}
/* The window into the chip's memory, muted only: 0x40 address, 0x41 data, high byte first, the address counts up. */
static inline int tsk_mem_at(ThorSpk *s, unsigned side, uint32_t at) {
    if (s->bus_bad || !s->bus_ready) return TSK_E_I2C;
    if (s->level != TSK_LV_DSP || !(s->ctl[side] & TSK_HMUTE) || (s->ctl[side] & TSK_PWDN) || (at != 0x1f40u && at != TSA_CFG_AT && at != TSA_FW_AT)) {
        s->refused++; s->refused_last = 0xff0000u | side << 8 | 0x40u; return tsk_err(s, TSK_E_REFUSED, side, 0x40, at);
    }
    const uint8_t b[3] = {0x40, (uint8_t)(at >> 8), (uint8_t)at};
    s->bus.address = (uint8_t)(0x34 + side);
    return tsk_finish(s, side, 0x40, geni_i2c_start_write_bytes(&s->bus, b, 3), 20);
}
/* One word per transfer, as the driver of this Thor's Linux does (snd-soc-aw88166.ko 7.2.6); upstream sends 128 bytes at once. */
static inline int tsk_mem_put(ThorSpk *s, unsigned side, uint32_t at, const uint8_t *data, uint32_t bytes) {
    int e = tsk_mem_at(s, side, at);
    for (uint32_t i = 0; i < bytes && !e; i += 2) {
        const uint8_t b[3] = {0x41, data[i + 1], data[i]};
        e = tsk_finish(s, side, 0x41, geni_i2c_start_write_bytes(&s->bus, b, 3), 20);
    }
    return e;
}
static inline int tsk_mem_is(ThorSpk *s, unsigned side, uint32_t at, uint32_t want) {
    uint32_t v = 0, id = 0;
    int e = tsk_mem_at(s, side, at);
    if (!e) e = tsk_amp_rd(s, side, 0x41, &v);
    if (!e) e = tsk_amp_rd(s, side, 0x00, &id);                     /* ends the chip's memory access */
    return e ? e : v == want ? 0 : tsk_err(s, TSK_E_MEMORY, side, 0x41, v);
}
/* As aw88166_dev_fw_update: powered (0x04 = 5344), muted, bypassed, memory on the oscillator, so no I2S clock is needed. */
static inline int tsk_dsp_load(ThorSpk *s, unsigned i) {
    static const uint8_t test[2] = {0x55, 0x55};
    const ThorSpkSide *f = &s->side[i];
    uint32_t v = 0;
    tsk_step(s, i, TSPK_AT_WAKE);
    int e = tsk_amp_set(s, i, 0x04, TSK_CTL_MUTED);
    s->io.us(s->io.c, 2000);
    if (e) return e;
    tsk_step(s, i, TSPK_AT_OSC);
    if ((e = tsk_amp_set(s, i, 0x18, f->value[0x18] & ~8u))) return e;
    tsk_step(s, i, TSPK_AT_ROM);
    if ((e = tsk_mem_is(s, i, 0x1f40, 0xff99))) return e;           /* the chip's ROM */
    tsk_step(s, i, TSPK_AT_RAM);
    e = tsk_mem_put(s, i, TSA_CFG_AT, test, 2);
    if (!e) e = tsk_amp_rd(s, i, 0x00, &v);                         /* ends the chip's memory access */
    if (!e) e = tsk_mem_is(s, i, TSA_CFG_AT, 0x5555);
    if (e) return e;
    tsk_step(s, i, TSPK_AT_FW);
    if ((e = tsk_mem_put(s, i, TSA_FW_AT, f->fw, f->fw_bytes))) return e;
    tsk_step(s, i, TSPK_AT_CFG);
    e = tsk_mem_put(s, i, TSA_CFG_AT, f->cfg, f->cfg_bytes);
    if (!e) e = tsk_mem_is(s, i, TSA_CFG_AT, tsa_16(f->cfg));
    if (e) return e;
    tsk_step(s, i, TSPK_AT_SLEEP);
    e = tsk_amp_set(s, i, 0x18, f->value[0x18] | 8u);
    if (!e) e = tsk_amp_set(s, i, 0x04, TSK_CTL_OFF & ~TSK_PWDN);
    return e ? e : tsk_amp_set(s, i, 0x04, TSK_CTL_OFF);
}
static inline int tsk_crc(ThorSpk *s, unsigned i, int cfg) {
    const uint32_t set = (s->side[i].value[0x4b] & 0xc000u) | tsk_crc_end(&s->side[i], cfg);
    uint32_t v = 0;
    int e = tsk_amp_set(s, i, 0x4b, set);
    if (!e) e = tsk_amp_wr(s, i, 0x4b, set | (cfg ? 0x1000u : 0x2000u));
    s->io.us(s->io.c, 2000);
    if (!e) e = tsk_amp_rd(s, i, 0x20, &v);
    if (!e) e = tsk_amp_set(s, i, 0x4b, set);
    return e ? e : ((v >> 12) & 7u) == 4u ? 0 : tsk_err(s, TSK_E_CRC, i, cfg ? 1 : 0, v);
}
/* aw88166_dev_set_vcalb: current and voltage sense calibration from the fuses 0x78 and 0x7a. */
static inline uint32_t tsk_vcalb(uint32_t m, uint32_t l, uint32_t debug, uint32_t start) {
    const int either = (debug & 4u) != 0;                           /* EF_DBMD: how the two copies are joined */
    const uint32_t ih = (l & 0x1f00u) >> 3, vh = (l & 0xe000u) >> 10;
    uint32_t i = m & 0x3ffu, v = m >> 10;
    i = either ? i | (ih & ~0x1fu) : i & (ih | 0x1fu);
    v = either ? v | (vh & ~7u) : v & (vh | 7u);
    const int32_t ik = 1000 + (i & 0x200u ? (int32_t)i - 0x400 : (int32_t)i), vk = 1000 + 2 * (v & 0x20u ? (int32_t)v - 0x40 : (int32_t)v);
    return ((uint32_t)(4096 * 65300 / 34667 * ik / vk * (int32_t)start) >> 12) & 0xffffu;
}
static inline int tsk_counts(ThorSpk *s, unsigned i) {              /* the watchdog's counter: Linux takes any value but 0 */
    uint32_t v = 0;
    for (unsigned n = 0; n < 5; ++n) {
        const int e = tsk_amp_rd(s, i, 0x42, &v);
        if (e) return e;
        if (v & 0xffu) return 0;
        s->io.us(s->io.c, 2000);
    }
    return tsk_err(s, TSK_E_WATCHDOG, i, 0x42, v);
}
static inline void tsk_tick(ThorSpk *s) {if (s->io.tick) s->io.tick(s->io.tick_c);}
/* Powered, clocked and muted: check what was loaded, calibrate, start. */
static inline int tsk_dsp_start(ThorSpk *s, unsigned i) {
    const ThorSpkSide *f = &s->side[i];
    uint32_t m = 0, l = 0;
    tsk_step(s, i, TSPK_AT_SEC);
    int e = tsk_amp_rd(s, i, 0x44, &m);
    if (!e) e = tsk_amp_rd(s, i, 0x4a, &l);
    s->k[TSPK_WAS + i] = m << 16 | l;                               /* before the first store, for the log */
    if (!e) e = tsk_sec(s, i);
    if (!e) e = tsk_amp_set(s, i, 0x17, f->value[0x17] | 1u);
    if (e) return e;
    tsk_tick(s);
    tsk_step(s, i, TSPK_AT_CRC_FW);
    if ((e = tsk_crc(s, i, 0))) return e;
    tsk_tick(s);
    tsk_step(s, i, TSPK_AT_CRC_CFG);
    e = tsk_crc(s, i, 1);
    if (!e) e = tsk_amp_set(s, i, 0x4b, f->value[0x4b]);
    if (!e) e = tsk_amp_set(s, i, 0x17, f->value[0x17] & ~1u);
    if (e) return e;
    tsk_step(s, i, TSPK_AT_VCALB);
    for (unsigned n = 0; n < 2 && !e; ++n) {                        /* twice: a wrong bit would give a wrong calibration */
        uint32_t a = 0, b = 0;
        if (!(e = tsk_amp_rd(s, i, 0x78, &a))) e = tsk_amp_rd(s, i, 0x7a, &b);
        if (!e && n && (a != m || b != l)) e = tsk_err(s, TSK_E_BACK, i, a != m ? 0x78 : 0x7a, a != m ? a : b);
        m = a; l = b;
    }
    if (e) return e;
    s->vcalb[i] = (uint16_t)tsk_vcalb(m, l, f->value[0x18], f->value[0x4a]);
    s->k[TSPK_VCALB] = i ? (s->k[TSPK_VCALB] & 0xffff0000u) | s->vcalb[i] : (uint32_t)s->vcalb[i] << 16;
    if ((e = tsk_amp_set(s, i, 0x4a, s->vcalb[i]))) return e;
    tsk_step(s, i, TSPK_AT_RUN);
    e = tsk_amp_set(s, i, 0x04, TSK_CTL | TSK_HMUTE);       /* the DSP runs, still muted */
    s->io.us(s->io.c, 1000);
    tsk_tick(s);
    if (!e) e = tsk_counts(s, i);
    if (!e) e = tsk_amp_set(s, i, 0x18, f->value[0x18]);
    if (!e) s->dsp_ok[i] = 1;
    return e;
}
/* Reset, identity, registers. Ends muted, bypassed and powered down. Needs no DSP. */
static inline int tsk_load(ThorSpk *s) {
    if (s->latched) return TSK_E_LATCHED;
    tsk_step(s, 0, TSPK_AT_REGS);
    int e = tsk_reset(s, 0);
    s->io.us(s->io.c, 1000);
    if (!e) e = tsk_bus_up(s);
    if (!e) e = tsk_reset(s, 2);
    s->io.us(s->io.c, 2000);
    for (unsigned i = 0; i < 2 && !e; ++i) {
        uint32_t id = 0;
        if (!(e = tsk_amp_rd(s, i, 0x00, &id)) && id != TSK_CHIP) e = tsk_err(s, TSK_E_ID, i, 0, id);
    }
    if (!e) e = tsk_both(s, 0x04, TSK_CTL_OFF);
    if (!e) e = tsk_both(s, 0x05, TSK_VOL_OFF);
    for (unsigned i = 0; i < 2; ++i) for (unsigned r = 0x03; r < TSA_REGS && !e; ++r) {
        if (!s->side[i].has[r] || r == 0x04 || r == 0x05 || r == 0x43 || r == 0x44 || r == 0x4a || r == 0x4b) continue;   /* those four: level 8, in tsk_dsp_start */
        tsk_step(s, i, TSPK_AT_REGS);
        e = tsk_amp_set(s, i, r, r == 0x08 ? s->side[i].value[r] & ~TSK_TXEN : s->side[i].value[r]);
    }
    for (unsigned i = 0; i < 2 && !e && s->level == TSK_LV_DSP; ++i) e = tsk_dsp_load(s, i);
    if (e) tsk_snap(s);
    return e;
}
static inline int tsk_status(ThorSpk *s, uint32_t want, int e) {   /* both, 10 tries of 2 ms */
    uint32_t v = 0;
    for (unsigned i = 0; i < 2; ++i) for (unsigned n = 0;; ++n) {
        if (s->io.tick) s->io.tick(s->io.tick_c);
        const int r = tsk_amp_rd(s, i, 0x01, &v);
        if (r) return r;
        if ((v & want) == want) {if (v & TSK_ST_FAULT) return tsk_err(s, TSK_E_STATUS, i, 1, v); break;}
        if (n == 9) return tsk_err(s, e, i, 1, v);
        s->io.us(s->io.c, 2000);
    }
    return 0;
}
/* The bit clock runs. Ends powered and muted. */
static inline int tsk_power(ThorSpk *s) {
    if (s->latched) return TSK_E_LATCHED;
    int e = 0;
    tsk_step(s, 0, TSPK_AT_PLL);
    for (unsigned i = 0; i < 2 && !e && s->level == TSK_LV_DSP; ++i) e = tsk_amp_set(s, i, 0x18, s->side[i].value[0x18] & ~0x8000u);
    if (!e) e = tsk_both(s, 0x04, TSK_CTL_OFF & ~TSK_PWDN);
    s->io.us(s->io.c, 2000);
    if (!e) e = tsk_status(s, TSK_ST_CLOCK, TSK_E_PLL);
    if (!e) tsk_step(s, 0, TSPK_AT_BOOST);
    if (!e) e = tsk_both(s, 0x04, TSK_CTL_MUTED);
    s->io.us(s->io.c, 1000);
    if (!e) e = tsk_status(s, TSK_ST_RUN, TSK_E_BOOST);
    for (unsigned i = 0; i < 2 && !e && s->level == TSK_LV_DSP; ++i) e = tsk_dsp_start(s, i);
    if (e) {
        if ((s->k[TSPK_STEP] & 0xffu) < TSPK_AT_SEC) tsk_step(s, s->error_at >> 8 & 1u, s->k[TSPK_STEP] & 0xffu);   /* both sides took that step */
    } else tsk_step(s, 0, TSPK_AT_DONE);
    tsk_snap(s);
    return e;
}
static inline int tsk_unmute(ThorSpk *s) {
    if (s->latched) return TSK_E_LATCHED;
    int e = tsk_both(s, 0x05, TSK_VOL_LOW);
    return e ? e : tsk_both(s, 0x04, s->ctl[0] & ~TSK_HMUTE);
}
/* One fade step on both sides. 1: more to do. */
static inline int tsk_raise(ThorSpk *s) {
    if (s->latched) return TSK_E_LATCHED;
    if (s->raised[0] >= s->gain && s->raised[1] >= s->gain) return 0;
    const unsigned up = s->gain - s->raised[0] > TSK_VOL_FADE ? s->raised[0] + TSK_VOL_FADE : s->gain;
    const int e = tsk_both(s, 0x05, 0x8000u | (TSK_VOL_MIN - up));
    if (e) return e;
    s->k[TSPK_RAISES] = s->k[TSPK_RAISES] + 1u;
    return up < s->gain;
}
/* For the log, no limit: supply voltage and die temperature of the chip (0x21, 0x22, 10 bits, the second signed). */
static inline int tsk_watch(ThorSpk *s, unsigned i) {
    uint32_t v = 0, t = 0;
    int e = tsk_amp_rd(s, i, 0x21, &v);
    if (!e) e = tsk_amp_rd(s, i, 0x22, &t);
    if (e) return e;
    const unsigned sh = i ? 0 : 16;
    const uint32_t b = s->k[TSPK_BATT] >> sh & 0xffffu, h = s->k[TSPK_TEMP] >> sh & 0xffffu;
    v &= 0x3ffu; t &= 0x3ffu;
    if (!b || v < b) s->k[TSPK_BATT] = (s->k[TSPK_BATT] & ~(0xffffu << sh)) | v << sh;
    if (!b || (t ^ 0x200u) > (h ^ 0x200u)) s->k[TSPK_TEMP] = (s->k[TSPK_TEMP] & ~(0xffffu << sh)) | t << sh;
    return 0;
}
/* Every 100 ms while powered; with thor-vol every 50 ms, and before each fade step. */
static inline int tsk_check(ThorSpk *s) {
    if (s->latched) return TSK_E_LATCHED;
    for (unsigned i = 0; i < 2; ++i) {
        uint32_t st = 0, ctl = 0, vol = 0;
        int e = tsk_amp_rd(s, i, 0x01, &st);
        if (!e) e = tsk_amp_rd(s, i, 0x04, &ctl);
        if (!e) e = tsk_amp_rd(s, i, 0x05, &vol);
        if (e) return e;
        s->k[TSPK_ST + i] = st; s->k[TSPK_CTL + i] = ctl << 16 | vol;
        if (!s->vol_ok[i]) return tsk_err(s, TSK_E_VOLUME, i, 5, vol);
        if (ctl != s->ctl[i]) return tsk_err(s, TSK_E_BACK, i, 4, ctl);
        if (s->level == TSK_LV_DSP && ((e = st & 0x40u ? tsk_err(s, TSK_E_WATCHDOG, i, 1, st) : tsk_counts(s, i)))) return e;
        if ((st & TSK_ST_FAULT) || (st & TSK_ST_CLOCK) != TSK_ST_CLOCK) return tsk_err(s, TSK_E_STATUS, i, 1, st);
        if (s->gain && (e = tsk_watch(s, i))) return e;
    }
    s->checked[0] = s->checked[1] = 1;
    s->k[TSPK_CHECKS] = s->k[TSPK_CHECKS] + 1u;
    return 0;
}
/* Undo, from any state. The first failed transfer goes straight to the resets. */
static inline int tsk_down(ThorSpk *s) {
    int e = s->bus_ready && !s->bus_bad ? 0 : TSK_E_I2C;
    for (unsigned i = 0; i < 2 && !e; ++i) e = tsk_amp_wr(s, i, 0x04, s->ctl[i] | TSK_HMUTE);
    for (unsigned i = 0; i < 2 && !e; ++i) e = tsk_amp_wr(s, i, 0x05, TSK_VOL_OFF);
    if (!e) s->io.us(s->io.c, 4000);
    if (!e && !(s->ctl[0] & s->ctl[1] & TSK_AMPPD)) for (unsigned i = 0; i < 2 && !e; ++i) e = tsk_amp_wr(s, i, 0x04, TSK_CTL_OFF & ~TSK_PWDN);
    for (unsigned i = 0; i < 2 && !e; ++i) e = tsk_amp_wr(s, i, 0x04, TSK_CTL_OFF);
    return tsk_reset(s, 0);
}
/* The caller holds the DSP's votes and just had an answer from it. */
static inline int tsk_pins(ThorSpk *s, int on) {
    int e = 0;
    if (!on && !s->pins_on) return 0;
    s->lpass = 1;
    for (unsigned i = 0; i < 4; ++i) {
        const unsigned w = TSK_L12 + i;
        if (on && !s->pins_on) s->lpi_was[i] = tsk_rd(s, w, 0);
        if (on) (void)tsk_wr(s, w, 4, 2);
        const uint32_t v = on ? TSK_LPI_CTL : s->lpi_was[i];
        (void)tsk_wr(s, w, 0, v);
        if (on && (tsk_rd(s, w, 0) & 0x3ffu) != v) e = tsk_err(s, TSK_E_PIN, 0, w, tsk_rd(s, w, 0));
    }
    s->lpass = 0;
    s->pins_on = on;
    return e;
}

/* thor-aud=9, first half: no store, no message. */
static inline void tsk_survey(ThorSpk *s) {
    for (unsigned i = 0; i < 8; ++i) s->k[TSPK_PIN + i] = tsk_rd(s, TSK_T20 + i / 2, i % 2 * 4);
    if (!tsk_gate(s)) tsk_engine_words(s);
    s->k[TSPK_REFUSED] = s->refused;
}
/* Second half: the caller holds the DSP's macro and dcodec votes. */
static inline void tsk_survey_lpi(ThorSpk *s) {
    s->lpass = 1;
    for (unsigned i = 0; i < 8; ++i) s->k[TSPK_LPI + i] = tsk_rd(s, TSK_L12 + i / 2, i % 2 * 4);
    s->lpass = 0;
    s->k[TSPK_LPI_READ] = 1;
}
#endif
