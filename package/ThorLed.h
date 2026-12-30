/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor stick lights: two HTR3212 12-channel LED drivers (boot argument tled, default 0). Logic over register callbacks; ThorLed.cpp
 * runs it on one thread, tests/thor_led_host.cpp on a register model. C and C++ (BootLog.c includes it for the layout and the rows).
 *   tled=1  reads only: pins, clock votes, branches, clock sources. No serial engine is read (its clock may be off).
 *        2  also clock votes, engine setup, pads, and one I2C write per chip: register 00 = 0, its reset value, with SDB low. Dark.
 *        3  also SDB high, the Linux init and the colour of kern.thor_led (0 at boot: dark).
 * Board (hw/thor/thor-live.dts): left = i2c@a80000 (QUP1 SE0), TLMM 28/29, SDB 55; right = i2c@890000 (QUP2 SE4), TLMM 2/3, SDB 56; both
 * chips at 0x3c, alone on their bus. Pads function 1, 2 mA, 2.2 kOhm pull-up. Supply vdd_mcu_3v3 = TLMM 99, owned by ThorPad.cpp: it is
 * only read here, and a chip without it is not touched.
 * Clocks: gcc-sm8550.c (Linux v6.12). Chip: HTR3212 datasheet V0.5; init values as leds-htr3212.c (ROCKNIX 0033) writes them.
 * The chip is write only (no ID register, no readback): the acknowledge at 0x3c is the only identity there is. */
#ifndef THOR_LED_H
#define THOR_LED_H
#include <stdint.h>
#include "GeniI2c.h"

enum {TL_W_SDA0, TL_W_SCL0, TL_W_SDB0, TL_W_SDA1, TL_W_SCL1, TL_W_SDB1, TL_W_SE0, TL_W_SE1, TL_W_RW,
      TL_W_T99 = TL_W_RW, TL_W_VOTE, TL_W_S0, TL_W_S4, TL_W_HALT, TL_NWIN};
/* One 4 KiB page each; the pages from TL_W_RW on are mapped read-only (votes go through sm8550_gcc_update32, under the GCC lock). */
static const uint64_t tl_win_phys[TL_NWIN] = {
    0x0f11c000ull, 0x0f11d000ull, 0x0f137000ull, 0x0f102000ull, 0x0f103000ull, 0x0f138000ull, 0x00a80000ull, 0x00890000ull,
    0x0f163000ull, 0x00152000ull, 0x00118000ull, 0x0011e000ull, 0x00123000ull};
#define TL_CTL 0x0u
#define TL_IO 0x4u                    /* bit 0 in, bit 1 out */
#define TL_CTL_I2C 0x2007u            /* function 1, 2 mA, pull-up, bit 13 the 2.2 kOhm one */
#define TL_CTL_SDB 0x201u             /* output, 2 mA, pull-down */
#define TL_IO_HIGH 0x2u
#define TL_CLK_OFF 0x80000000u
#define TL_ADDR 0x3cu
#define TL_CMD_WRITE ((GENI_OP_WRITE << 27) | (TL_ADDR << 9))
/* 100 kHz from 19.2 MHz, the words the bottom touch runs with on this device (ThorBtm.h) */
#define TL_CLK_CFG 0x71u
#define TL_SCL 0x00a0301au
#define TL_SE_FORCE_DEFAULT 0x020u
#define TL_SE_OUTPUT_CTRL 0x024u
#define TL_SE_CGC 0x028u
#define TL_SE_CLK_SEL 0x07cu
#define TL_SE_GSI_EVENT 0xe18u
#define TL_SE_DMA_GENERAL 0xe30u
struct tl_side_desc {uint8_t sda, scl, sdb, se, rcgw; uint16_t vote, cbcr, rcg, core, core2x; uint32_t bits;};
static const struct tl_side_desc tl_sides[2] = {
    {TL_W_SDA0, TL_W_SCL0, TL_W_SDB0, TL_W_SE0, TL_W_S0, 0x008, 0x004, 0x010, 0x284, 0x294, 0x00700000u},   /* S0 22, s_ahb 21, m_ahb 20 */
    {TL_W_SDA1, TL_W_SCL1, TL_W_SDB1, TL_W_SE1, TL_W_S4, 0x010, 0x4e4, 0x4f0, 0x3d4, 0x004, 0x00000106u},   /* S4 8, m_ahb 2, s_ahb 1 */
};

/* kern.thor_led: brightness 0..100 << 24 | red << 16 | green << 8 | blue. Both sticks show it. */
#define TL_VALUE_MAX 0x64ffffffu
static inline int tl_value_ok(int value) {return value >= 0 && (uint32_t)value <= TL_VALUE_MAX;}
/* PWM of channel 0..11 (R G B four times) */
static inline uint8_t tl_pwm(uint32_t value, unsigned channel) {
    return (uint8_t)(((value >> (16u - 8u * (channel % 3u))) & 0xffu) * (value >> 24) / 100u);
}

/* native_thor_led: common words, then TLS_WORDS per side */
enum {TL_LEVEL, TL_T_MS, TL_REFUSED, TL_REF_LAST, TL_RAIL_CTL, TL_RAIL_IO, TL_VALUE, TL_DARK, TL_SIDE,
      TLS_STATE = 0, TLS_ERR, TLS_VOTE0, TLS_VOTE1, TLS_CB0, TLS_CB1, TLS_CORE, TLS_CORE2X, TLS_CFG, TLS_DFSR, TLS_PERF, TLS_FW, TLS_STAT, TLS_SEL,
      TLS_PIN,                                   /* SDA, SCL, SDB x {CTL, IO} before, then after */
      TLS_XFER = TLS_PIN + 12, TLS_FAIL, TLS_LAST, TLS_ESTAT, TLS_SHOWN, TLS_WORDS,
      TL_WORDS = TL_SIDE + 2 * TLS_WORDS};
/* TLS_STATE: 1 read, 2 the chip answered, 3 lights running; negative: stopped there. TLS_ERR of the last failed transfer: GeniI2c error. */
#define TL_S_FMT "[thor led] S lvl=%u t=%u ref=%u/%x rail=%x/%x val=%x dark=%u"
#define TL_C_FMT "[thor led] %c st=%d vote=%x>%x cb=%x>%x core=%x/%x cfg=%x dfs=%x/%x fw=%x se=%x sel=%x"
#define TL_P_FMT "[thor led] %c pin %x/%x %x/%x %x/%x > %x/%x %x/%x %x/%x"
#define TL_X_FMT "[thor led] %c x=%u fail=%u err=%u last=%x irq=%x shown=%x"

typedef struct {
    void *c;
    uint32_t (*rd)(void *c, unsigned w, uint32_t off);
    void (*wr)(void *c, unsigned w, uint32_t off, uint32_t value);
    int (*vote)(void *c, uint32_t off, uint32_t bits);   /* sets bits of a vote word under the GCC lock; 0: they read back */
    void (*wait_us)(void *c, unsigned us);
} ThorLedIo;
struct ThorLed;
typedef struct {struct ThorLed *s; unsigned side;} ThorLedBus;
typedef struct ThorLed {
    ThorLedIo io;
    volatile uint32_t *k;
    unsigned level;
    uint8_t clocked[2], ready[2], answered[2], bad[2];   /* clocks on; engine set up; the chip acknowledged; failures in a row */
    ThorLedBus ctx[2];
    GeniI2c bus[2];
} ThorLed;

/* What may go over the wire: register | value << 8 of a two-byte write */
static inline int tl_wire_ok(unsigned level, uint32_t v) {
    const uint32_t reg = v & 0xffu, val = v >> 8;
    if (val > 0xffu || level < 2u) return 0;
    if (level == 2u) return v == 0u;
    if (reg >= 0x0du && reg <= 0x18u) return 1;
    if (reg >= 0x32u && reg <= 0x3du) return val == 3u;   /* on, half of the current the board's resistor sets, as Linux */
    return reg == 0x00u ? val <= 1u : reg == 0x4bu ? val == 1u : (reg == 0x25u || reg == 0x4au || reg == 0x4fu) && !val;
}
static inline int tl_se_ok(const ThorLed *s, unsigned side, uint32_t off, uint32_t v, uint32_t live) {
    if (!s->clocked[side]) return 0;
    switch (off) {
    case GENI_TX_LEN: return v == 2u;
    case GENI_M_CMD0: return v == TL_CMD_WRITE;
    case GENI_M_CMD_CTRL: return v == GENI_CMD_CTRL_CANCEL || v == GENI_CMD_CTRL_ABORT;
    case GENI_M_IRQ_CLEAR: return 1;
    case GENI_TX_FIFO: return tl_wire_ok(s->level, v);
    case GENI_TX_WATERMARK: return v <= 1u;
    default: break;
    }
    if (s->ready[side]) return 0;
    switch (off) {
    case TL_SE_CGC: return v == (live | 0x7fu);          /* geni_se_io_init */
    case TL_SE_DMA_GENERAL: return v == (live | 0xfu);
    case TL_SE_OUTPUT_CTRL: return v == 0x7fu;
    case TL_SE_FORCE_DEFAULT: return v == 1u;
    case TL_SE_GSI_EVENT: case GENI_DMA_MODE: case GENI_BYTE_GRAN: return v == 0u;
    case GENI_CLK_CFG: return v == TL_CLK_CFG;
    case GENI_SCL_COUNTERS: return v == TL_SCL;
    case GENI_TX_PACK0: case GENI_RX_PACK0: return v == 0x7f8feu;
    case GENI_TX_PACK1: case GENI_RX_PACK1: return v == 0xffefeu;
    case GENI_M_IRQ_EN: return v == GENI_M_IRQ_WANTED;
    case GENI_SE_IRQ_EN: return !((v ^ live) & ~GENI_SE_M_IRQ_EN);
    default: return 0;
    }
}
static inline int tl_store_ok(const ThorLed *s, unsigned w, uint32_t off, uint32_t v, uint32_t live) {
    if (s->level < 2u || s->level > 3u) return 0;
    for (unsigned i = 0; i < 2u; ++i) {
        const struct tl_side_desc *d = &tl_sides[i];
        if (w == d->se) return tl_se_ok(s, i, off, v, live);
        if (w == d->sda || w == d->scl) return s->ready[i] && off == TL_CTL && v == TL_CTL_I2C;
        if (w == d->sdb) return s->level == 3u && s->answered[i] && (off == TL_IO ? v == TL_IO_HIGH || !v : off == TL_CTL && v == TL_CTL_SDB);
    }
    return 0;
}
static inline uint32_t tl_rd(ThorLed *s, unsigned w, uint32_t off) {return s->io.rd(s->io.c, w, off);}
/* Every device store of this driver */
static inline int tl_wr(ThorLed *s, unsigned w, uint32_t off, uint32_t v) {
    const int se = w == TL_W_SE0 || w == TL_W_SE1;
    if (se && !s->clocked[w - TL_W_SE0]) {s->k[TL_REFUSED] = s->k[TL_REFUSED] + 1u; return 0;}
    if (!tl_store_ok(s, w, off, v, se ? tl_rd(s, w, off) : 0u)) {
        s->k[TL_REFUSED] = s->k[TL_REFUSED] + 1u; s->k[TL_REF_LAST] = w << 16 | off;
        return 0;
    }
    s->io.wr(s->io.c, w, off, v);
    return 1;
}
static inline uint32_t tl_bus_rd(void *c, uint32_t reg) {ThorLedBus *b = (ThorLedBus *)c; return tl_rd(b->s, tl_sides[b->side].se, reg);}
static inline void tl_bus_wr(void *c, uint32_t reg, uint32_t v) {ThorLedBus *b = (ThorLedBus *)c; tl_wr(b->s, tl_sides[b->side].se, reg, v);}
static inline volatile uint32_t *tl_words(ThorLed *s, unsigned side) {return s->k + TL_SIDE + side * TLS_WORDS;}

static inline void tl_pins(ThorLed *s, unsigned side, unsigned stage) {
    const struct tl_side_desc *d = &tl_sides[side];
    const unsigned w[3] = {d->sda, d->scl, d->sdb};
    volatile uint32_t *t = tl_words(s, side) + TLS_PIN + 6u * stage;
    for (unsigned i = 0; i < 3u; ++i) {t[2u * i] = tl_rd(s, w[i], TL_CTL); t[2u * i + 1u] = tl_rd(s, w[i], TL_IO);}
}
/* 19.2 MHz: source XO, no M/N, divider 1. Bits: hid 4:0, src 10:8, mode 13:12 */
static inline int tl_xo(uint32_t cfg) {return (cfg & 0x371fu) <= 1u;}
static inline void tl_survey(ThorLed *s, unsigned side) {
    const struct tl_side_desc *d = &tl_sides[side];
    volatile uint32_t *t = tl_words(s, side);
    s->k[TL_RAIL_CTL] = tl_rd(s, TL_W_T99, TL_CTL); s->k[TL_RAIL_IO] = tl_rd(s, TL_W_T99, TL_IO);
    t[TLS_VOTE0] = tl_rd(s, TL_W_VOTE, d->vote);
    t[TLS_CB0] = tl_rd(s, d->rcgw, d->cbcr);
    t[TLS_CORE] = tl_rd(s, TL_W_HALT, d->core); t[TLS_CORE2X] = tl_rd(s, TL_W_HALT, d->core2x);
    t[TLS_CFG] = tl_rd(s, d->rcgw, d->rcg + 0x4u); t[TLS_DFSR] = tl_rd(s, d->rcgw, d->rcg + 0x14u);
    t[TLS_PERF] = tl_rd(s, d->rcgw, d->rcg + 0x1cu + 4u * ((t[TLS_DFSR] >> 1) & 7u));
    tl_pins(s, side, 0);
}
static inline int tl_clocks(ThorLed *s, unsigned side) {
    const struct tl_side_desc *d = &tl_sides[side];
    volatile uint32_t *t = tl_words(s, side);
    /* The clock source is never written: it has to give 19.2 MHz already. */
    if (t[TLS_DFSR] & 1u ? (t[TLS_DFSR] >> 1 & 15u) > 7u || !tl_xo(t[TLS_PERF]) : !tl_xo(t[TLS_CFG])) return -21;
    if (s->io.vote(s->io.c, d->vote, d->bits)) return -22;
    unsigned n = 0;
    while ((tl_rd(s, d->rcgw, d->cbcr) & TL_CLK_OFF) && ++n < 1000u) s->io.wait_us(s->io.c, 1);
    s->io.wait_us(s->io.c, 10);
    t[TLS_VOTE1] = tl_rd(s, TL_W_VOTE, d->vote); t[TLS_CB1] = tl_rd(s, d->rcgw, d->cbcr);
    t[TLS_CORE] = tl_rd(s, TL_W_HALT, d->core); t[TLS_CORE2X] = tl_rd(s, TL_W_HALT, d->core2x);
    if ((t[TLS_CB1] | t[TLS_CORE] | t[TLS_CORE2X]) & TL_CLK_OFF) return -23;
    s->clocked[side] = 1;
    return 0;
}
static inline int tl_engine(ThorLed *s, unsigned side) {
    const unsigned w = tl_sides[side].se;
    volatile uint32_t *t = tl_words(s, side);
    t[TLS_FW] = tl_rd(s, w, GENI_FW_REVISION); t[TLS_STAT] = tl_rd(s, w, GENI_STATUS); t[TLS_SEL] = tl_rd(s, w, TL_SE_CLK_SEL);
    if (((t[TLS_FW] >> 8) & 0xffu) != GENI_PROTO_I2C) return -31;      /* no I2C firmware in the engine; none is loaded here */
    if ((t[TLS_STAT] & GENI_M_CMD_ACTIVE) || (tl_rd(s, w, GENI_IF_DISABLE) & 1u)) return -32;
    if ((t[TLS_DFSR] & 1u) && (t[TLS_SEL] & 7u) != (t[TLS_DFSR] >> 1 & 7u)) return -33;
    if (!tl_wr(s, w, TL_SE_CGC, tl_rd(s, w, TL_SE_CGC) | 0x7fu) || !tl_wr(s, w, TL_SE_DMA_GENERAL, tl_rd(s, w, TL_SE_DMA_GENERAL) | 0xfu) ||
        !tl_wr(s, w, TL_SE_OUTPUT_CTRL, 0x7fu) || !tl_wr(s, w, TL_SE_FORCE_DEFAULT, 1u) || !tl_wr(s, w, TL_SE_GSI_EVENT, 0u) ||
        !tl_wr(s, w, GENI_CLK_CFG, TL_CLK_CFG) || !tl_wr(s, w, GENI_SCL_COUNTERS, TL_SCL)) return -34;
    s->ctx[side].s = s; s->ctx[side].side = side;
    const GeniIo io = {tl_bus_rd, tl_bus_wr, &s->ctx[side]};
    if (geni_i2c_prepare(&s->bus[side], &io, TL_ADDR, 0)) return -35;
    /* polled: the engine's line to the interrupt controller goes back off */
    tl_wr(s, w, GENI_SE_IRQ_EN, tl_rd(s, w, GENI_SE_IRQ_EN) & ~GENI_SE_M_IRQ_EN);
    s->ready[side] = 1;
    return 0;
}
/* One register write; 0 when the chip acknowledged both bytes. */
static inline int tl_send(ThorLed *s, unsigned side, uint8_t reg, uint8_t value) {
    static const unsigned limit[3] = {250, 150, 150};                  /* polls of 20 us, then cancel, abort, give up */
    volatile uint32_t *t = tl_words(s, side);
    GeniI2c *g = &s->bus[side];
    if (!s->ready[side] || !tl_wire_ok(s->level, reg | (uint32_t)value << 8)) {s->k[TL_REFUSED] = s->k[TL_REFUSED] + 1u; return -1;}
    t[TLS_XFER] = t[TLS_XFER] + 1u;
    int r = geni_i2c_start_write(g, reg, value) ? GeniFailed : GeniPending;
    for (unsigned stage = 0; r == GeniPending && stage < 3u; ++stage) {
        for (unsigned n = 0; r == GeniPending && n < limit[stage]; ++n) {
            r = geni_i2c_poll(g);
            if (r == GeniPending) s->io.wait_us(s->io.c, 20);
        }
        if (r == GeniPending) r = geni_i2c_timeout(g);
    }
    if (r == GeniDone) return 0;
    t[TLS_FAIL] = t[TLS_FAIL] + 1u; t[TLS_ERR] = g->error; t[TLS_ESTAT] = g->error_status; t[TLS_LAST] = reg | (uint32_t)value << 8;
    return -1;
}
/* SDB low: the chip's outputs are off whatever its registers hold. */
static inline void tl_off(ThorLed *s, unsigned side) {if (s->level == 3u && s->answered[side]) tl_wr(s, tl_sides[side].sdb, TL_IO, 0u);}
static inline int tl_show(ThorLed *s, unsigned side, uint32_t value) {
    for (unsigned i = 0; i < 12u; ++i) if (tl_send(s, side, (uint8_t)(0x0du + i), tl_pwm(value, i))) return -1;
    if (tl_send(s, side, 0x25u, 0u)) return -1;
    tl_words(s, side)[TLS_SHOWN] = value;
    return 0;
}
static inline int tl_lights(ThorLed *s, unsigned side) {
    const unsigned w = tl_sides[side].sdb;
    if (!tl_wr(s, w, TL_IO, TL_IO_HIGH) || !tl_wr(s, w, TL_CTL, TL_CTL_SDB)) return -51;
    s->io.wait_us(s->io.c, 10000);
    int bad = tl_send(s, side, 0x4fu, 0u);
    for (unsigned i = 0; i < 12u && !bad; ++i) bad = tl_send(s, side, (uint8_t)(0x32u + i), 3u);
    if (bad || tl_show(s, side, 0u) || tl_send(s, side, 0x4bu, 1u) || tl_send(s, side, 0x4au, 0u) || tl_send(s, side, 0x00u, 1u)) {
        tl_off(s, side);
        return -52;
    }
    return 0;
}
static inline int tl_start_side(ThorLed *s, unsigned side) {
    const struct tl_side_desc *d = &tl_sides[side];
    volatile uint32_t *t = tl_words(s, side);
    tl_survey(s, side);
    if (s->level < 2u) return 1;
    if (s->k[TL_RAIL_CTL] != 0x201u || (s->k[TL_RAIL_IO] & 3u) != 3u) return -11;   /* ThorPad.cpp's 3.3 V is not on */
    if (t[TLS_PIN + 4] != 1u || (t[TLS_PIN + 5] & 1u)) return -12;                  /* SDB is not the idle low input of the handover */
    if ((t[TLS_PIN] & 0x238u) || (t[TLS_PIN + 2] & 0x238u)) return -13;             /* a pad is an output or another function */
    int rc = tl_clocks(s, side);
    if (!rc) rc = tl_engine(s, side);
    if (rc) return rc;
    if (!tl_wr(s, d->sda, TL_CTL, TL_CTL_I2C) || !tl_wr(s, d->scl, TL_CTL, TL_CTL_I2C)) return -41;
    s->io.wait_us(s->io.c, 1000);
    tl_pins(s, side, 1);
    if (!(t[TLS_PIN + 7] & t[TLS_PIN + 9] & 1u)) return -42;                        /* a line is held low: an acknowledge would mean nothing */
    if (tl_send(s, side, 0x00u, 0u)) return -43;
    s->answered[side] = 1;
    if (s->level < 3u) return 2;
    rc = tl_lights(s, side);
    tl_pins(s, side, 1);
    return rc ? rc : 3;
}
static inline void tl_start(ThorLed *s) {
    for (unsigned i = 0; i < 2u; ++i) tl_words(s, i)[TLS_STATE] = (uint32_t)tl_start_side(s, i);
}
/* Every 100 ms at level 3: a changed value goes out; three failures in a row switch that side off for the rest of the boot. */
static inline void tl_tick(ThorLed *s, uint32_t value, int dark) {
    s->k[TL_DARK] = dark ? 1u : 0u;
    if (dark) value = 0;
    for (unsigned i = 0; i < 2u; ++i) {
        volatile uint32_t *t = tl_words(s, i);
        if (t[TLS_STATE] != 3u || t[TLS_SHOWN] == value) continue;
        if (!tl_show(s, i, value)) {s->bad[i] = 0; continue;}
        if (++s->bad[i] >= 3u) {tl_off(s, i); t[TLS_STATE] = (uint32_t)-61;}
    }
}
#endif
