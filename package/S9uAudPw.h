/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* audio2 (B4b88): S9U CS35L45 power-up, identity read and power-down under macOS, as plain C with callbacks so the whole sequence
 * runs in the host test (mac-gpu/audio2/test/pwtest.c, mutants test/mut2.py). Facts: mac-gpu/audio2/NOTES.md section 1.
 *  - speaker_vdd = regulator-fixed on TLMM 19 (enable-active-high, always-on, boot-on), no microvolt, no vin-supply, no
 *    startup-delay-us (running DT, vendor_boot DTB, stock dtb0: same node). It is the only supply of all four amps (vdd-a and
 *    vdd-batt both point at it). Driving TLMM 19 high is what Linux does at boot; no PMIC output is changed.
 *  - Amp reset TLMM 42, shared, high = out of reset (reset-gpios flag 0). IRQ TLMM 14, level low, GPIO input.
 *  - Ubuntu pins: 19 and 42 out high func0 2 mA no pull (CTL 0x200), 14 in func0. macOS B4b87: 19 and 42 inputs reading low.
 *  - Mainline cs35l45_probe(): supplies on (vdd-batt first, the same switch here), reset requested OUT_LOW, RESET_HOLD_US 2000,
 *    reset high, RESET_US 2000, poll IRQ1_EINT_4 bit 1 OTP_BOOT_DONE every 1 ms up to 5 ms, then DEVID. Remove: reset low, then
 *    supplies off (vdd-batt last).
 *  - This sequence writes no amplifier register: reads only (DEVID 0x0, REVID 0x4, OTPID 0x10, GLOBAL_ENABLES 0x2014, IRQ1_EINT_1
 *    0xe010, IRQ1_EINT_4 0xe01c, IRQ1_EINT_18 0xe054 and the POR set below). GLOBAL_EN stays at its reset value 0, boost stays off.
 * Order (plan OFF, the B4b87 state): engine open (SE6 vote, I2C firmware check, timing; no pin touched; a refusal here never
 * touches 19/42), 42 driven low (reset held), 19 driven high (speaker_vdd on), 20 ms, 19 must read high, 42 driven high (reset
 * released), 2 ms, 42 must read high, pins 8/9 attached to the I2C function (only now: B4b87 read both low with the pull-down, so
 * their pull-ups are on the unpowered side and an earlier pull-up would feed an unpowered chip), per amp OTP_BOOT_DONE poll + reads,
 * close (pins back first, then the engine and the vote), 42 driven low, 1 ms, 42 back as found, 19 driven low, 1 ms, 19 back. Any refusal after power-up (bus, OTP, NACK, DEVID, fault, pins not high) still runs the close and the
 * power-down in that order. INTB (TLMM 14) is recorded, not judged: at POR the amp's GPIO2 is a high-impedance input
 * (INTB_GPIO2_MCLK_REF reset 5, GPIO_CTRL 0; Linux sets 2 = open-drain INT from the DT), so right after reset release the amps cannot
 * signal on it and its level only says whether the board pull-up is powered. Faults are read from the source instead: GLOBAL_ENABLES
 * and the error bits of IRQ1_EINT_1 / IRQ1_EINT_18, per amp. Plan ON (both already driven high by someone else): no TLMM 19/42 write at all. */
#ifndef S9U_AUD_PW_H
#define S9U_AUD_PW_H
#include <stdint.h>
#include "S9uAudRo.h"

enum {
  S9U_AUDPW_VDD = 19, S9U_AUDPW_RST = 42, S9U_AUDPW_IRQ = 14,
  S9U_AUDPW_CFG_OUT = 0x200,       /* TLMM CTL: function 0 (GPIO), pull none, 2 mA, OE: Ubuntu's value for both 19 and 42 */
  S9U_AUDPW_VDD_US = 20000,        /* speaker_vdd on -> reset release: max(DT startup-delay none = 0, mainline RESET_HOLD_US 2000)
                                    * = 2 ms, padded to 20 ms (Linux's own gap is seconds: the regulator is boot-on) */
  S9U_AUDPW_RESET_US = 2000,       /* reset release -> first access: mainline CS35L45_RESET_US */
  S9U_AUDPW_OTP_POLL_US = 1000,    /* mainline polls OTP_BOOT_DONE every 1 ms ... */
  S9U_AUDPW_OTP_POLLS = 20,        /* ... for 5 ms; 20 ms here */
  S9U_AUDPW_OFF_US = 1000,         /* reset low -> supply off, supply off -> pins back */
  S9U_AUDPW_AMPS = 4, S9U_AUDPW_NPOR = 12
};
/* Plan from the pins as found. */
enum {S9U_AUDPW_PL_OFF = 0, S9U_AUDPW_PL_ON = 1};
/* Stage codes (S9uAudRo.h has 1..4, -1..-4, -10..-18). */
enum {
  S9U_AUDPW_ST_PINS = -19,         /* 19/42/14 not GPIO, 14 an output, or 19/42 neither both off (inputs low) nor both on (driven high) */
  S9U_AUDPW_ST_OTP = -20,          /* OTP_BOOT_DONE not set within 20 ms */
  S9U_AUDPW_ST_NACK = -21,         /* an amplifier did not answer a read */
  S9U_AUDPW_ST_DEVID = -22,        /* DEVID not 0x35A450 / 0x35A460 */
  S9U_AUDPW_ST_FAULT = -23,        /* GLOBAL_ENABLES not 0, or an error interrupt flag (mainline's error IRQs) set */
  S9U_AUDPW_ST_RESTORE = -24,      /* after the power-down 19/42 did not read back as found */
  S9U_AUDPW_ST_HIGH = -26          /* after driving, 19 or 42 did not read high */
};
/* Mainline's error IRQs (cs35l45_reg_irqs): EINT_1 AMP_SHORT 31, UVLO_VDDBATT 29, TEMP 17, BST_SHORT 8, BST_UVP 7; EINT_18
 * GLOBAL_ERROR 15, UVLO_VDDLV 16. */
#define S9U_AUDPW_ERR1 0xA0020180u
#define S9U_AUDPW_ERR18 0x00018000u
#define S9U_AUDPW_OTP_DONE 0x2u
/* Restore bits (rs): 0x3f = TLMM 19 and 42 read back as found (CTL, output latch, input level); 0x80 = the power cycle was ours
 * (plan OFF). The bus (pins 8/9, SE6 interrupt enables, the GCC vote) is put back by the kernel's own close and judged there. */
enum {S9U_AUDPW_RS_VCFG = 1, S9U_AUDPW_RS_VOUT = 2, S9U_AUDPW_RS_VIN = 4, S9U_AUDPW_RS_RCFG = 8, S9U_AUDPW_RS_ROUT = 16,
      S9U_AUDPW_RS_RIN = 32, S9U_AUDPW_RS_OK = 0x3f, S9U_AUDPW_RS_OURS = 0x80};
/* The POR set read from the first amplifier: GLOBAL_ENABLES, BLOCK_ENABLES, BLOCK_ENABLES2, ERROR_RELEASE, INTB_GPIO2_MCLK_REF,
 * REFCLK_INPUT, GLOBAL_SAMPLE_RATE, DACPCM1_INPUT, HVLV_CONFIG, AMP_GAIN, IRQ1_STATUS, IRQ1_EINT_18. */
static const uint32_t s9u_audpw_por[S9U_AUDPW_NPOR] = {
  0x2014, 0x2018, 0x201c, 0x2034, 0x2434, 0x2c04, 0x2c0c, 0x4c00, 0x6400, 0x7800, 0xe004, 0xe054};

typedef struct {
  void *ctx;
  uint32_t (*rd)(void *ctx, unsigned pin, unsigned reg);              /* TLMM pin register: 0 CTL, 4 IO */
  void (*wr)(void *ctx, unsigned pin, unsigned reg, uint32_t value);
  void (*wait)(void *ctx, uint32_t us);                               /* at least us */
  uint32_t (*now)(void *ctx);                                         /* microseconds, monotonic */
  int (*open)(void *ctx);                                             /* I2C engine up (no pins): 0, or a stage code; may leave partial state */
  int (*attach)(void *ctx);                                           /* pins 8/9 to the I2C function: 0, or a stage code */
  int (*read)(void *ctx, unsigned amp, uint32_t reg, uint32_t *value);/* 0 = answered */
  void (*close)(void *ctx);                                           /* pins, engine, vote back as found; after every open, also a failed one */
} S9uAudPwOps;

typedef struct {
  int32_t st, plan;
  uint32_t t0;
  uint32_t p0[3], p1[3], p2[3];    /* pin words (CTL | IO << 16) of 19, 42, 14: as found, after power-up, after power-down */
  uint32_t t[6];                   /* us after the start + 1 (0 = not reached): vdd on, reset released, OTP done, reads done,
                                    * reset low, vdd off */
  uint32_t id[S9U_AUDPW_AMPS], rev, otp, ans, ob, ge, er, rs;
  uint32_t por[S9U_AUDPW_NPOR], e4[S9U_AUDPW_AMPS];
} S9uAudPwRes;

static inline uint32_t s9u_audpw_word(const S9uAudPwOps *o, unsigned pin) {
  return s9u_aud_pin_word(o->rd(o->ctx, pin, 0), o->rd(o->ctx, pin, 4));
}
static inline int s9u_audpw_oe(uint32_t w) {return (int)((w >> 9) & 1u);}
static inline int s9u_audpw_in(uint32_t w) {return (int)((w >> 16) & 1u);}
static inline int s9u_audpw_out(uint32_t w) {return (int)((w >> 17) & 1u);}
static inline int s9u_audpw_plan(uint32_t w19, uint32_t w42, uint32_t w14) {
  if (s9u_aud_pin_func(w19) || s9u_aud_pin_func(w42) || s9u_aud_pin_func(w14) || s9u_audpw_oe(w14)) return S9U_AUDPW_ST_PINS;
  if (!s9u_audpw_oe(w19) && !s9u_audpw_oe(w42) && !s9u_audpw_in(w19) && !s9u_audpw_in(w42)) return S9U_AUDPW_PL_OFF;
  if (s9u_audpw_oe(w19) && s9u_audpw_oe(w42) && s9u_audpw_in(w19) && s9u_audpw_in(w42) && s9u_audpw_out(w19) && s9u_audpw_out(w42))
    return S9U_AUDPW_PL_ON;
  return S9U_AUDPW_ST_PINS;
}
/* The bus gate of audio1 without its reset/vdd terms (those are the plan's job here). */
static inline int s9u_audpw_busgate(uint32_t votes, uint32_t sda_cfg, uint32_t sda_io, uint32_t scl_cfg, uint32_t scl_io) {
  return s9u_aud_gate(1u, 1u, votes, sda_cfg, sda_io, scl_cfg, scl_io);
}
/* Output value first, then OE: the pin never drives the old latch value. */
static inline void s9u_audpw_drive(const S9uAudPwOps *o, unsigned pin, int high) {
  o->wr(o->ctx, pin, 4, high ? 2u : 0u);
  o->wr(o->ctx, pin, 0, S9U_AUDPW_CFG_OUT);
}
/* CTL as found first (OE off for an input), then the output latch as found. */
static inline void s9u_audpw_put(const S9uAudPwOps *o, unsigned pin, uint32_t w) {
  o->wr(o->ctx, pin, 0, w & 0xffffu);
  o->wr(o->ctx, pin, 4, (w >> 16) & 2u);
}
static inline void s9u_audpw_mark(const S9uAudPwOps *o, S9uAudPwRes *r, unsigned i) {r->t[i] = o->now(o->ctx) - r->t0 + 1u;}
static inline int s9u_audpw_reads(const S9uAudPwOps *o, S9uAudPwRes *r) {
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    uint32_t v = 0;
    for (unsigned n = 0;; ++n) {
      if (o->read(o->ctx, a, 0xe01c, &v)) return S9U_AUDPW_ST_NACK;
      if ((v & S9U_AUDPW_OTP_DONE) || n + 1 >= S9U_AUDPW_OTP_POLLS) break;
      o->wait(o->ctx, S9U_AUDPW_OTP_POLL_US);
    }
    r->e4[a] = v;
    if (!(v & S9U_AUDPW_OTP_DONE)) return S9U_AUDPW_ST_OTP;
    r->ob |= 1u << a;
    if (a == 0) s9u_audpw_mark(o, r, 2);
    if (o->read(o->ctx, a, 0x0, &r->id[a])) return S9U_AUDPW_ST_NACK;
    r->ans |= 1u << a;
    if (!s9u_aud_devid_ok(r->id[a])) return S9U_AUDPW_ST_DEVID;
    uint32_t ge = 0, e1 = 0, e18 = 0;
    if (o->read(o->ctx, a, 0x2014, &ge) || o->read(o->ctx, a, 0xe010, &e1) || o->read(o->ctx, a, 0xe054, &e18)) return S9U_AUDPW_ST_NACK;
    r->ge |= ge; r->er |= (e1 & S9U_AUDPW_ERR1) | (e18 & S9U_AUDPW_ERR18);
    if (ge || (e1 & S9U_AUDPW_ERR1) || (e18 & S9U_AUDPW_ERR18)) return S9U_AUDPW_ST_FAULT;
    if (a == 0) {
      if (o->read(o->ctx, 0, 0x4, &r->rev) || o->read(o->ctx, 0, 0x10, &r->otp)) return S9U_AUDPW_ST_NACK;
      for (unsigned i = 0; i < S9U_AUDPW_NPOR; ++i)
        if (o->read(o->ctx, 0, s9u_audpw_por[i], &r->por[i])) return S9U_AUDPW_ST_NACK;
    }
  }
  return 0;
}
/* The whole step. on = power-up allowed (boot arg s9aup); without it a plan OFF is refused as audio1 did (st -10). */
static inline void s9u_audpw_run(const S9uAudPwOps *o, S9uAudPwRes *r, int on) {
  static const unsigned P[3] = {S9U_AUDPW_VDD, S9U_AUDPW_RST, S9U_AUDPW_IRQ};
  r->t0 = o->now(o->ctx);
  for (unsigned i = 0; i < 3; ++i) r->p0[i] = s9u_audpw_word(o, P[i]);
  r->plan = s9u_audpw_plan(r->p0[0], r->p0[1], r->p0[2]);
  if (r->plan < 0) {r->st = r->plan; return;}
  if (r->plan == S9U_AUDPW_PL_OFF && !on) {r->st = S9U_AUD_ST_RESET_LOW; return;}
  const int ours = r->plan == S9U_AUDPW_PL_OFF;
  int st = o->open(o->ctx), up = 0;
  if (!st && ours) {
    up = 1;
    s9u_audpw_drive(o, S9U_AUDPW_RST, 0);
    s9u_audpw_drive(o, S9U_AUDPW_VDD, 1); s9u_audpw_mark(o, r, 0);
    o->wait(o->ctx, S9U_AUDPW_VDD_US);
    if (!s9u_audpw_in(s9u_audpw_word(o, S9U_AUDPW_VDD))) st = S9U_AUDPW_ST_HIGH;   /* never release reset without the supply */
    else {
      s9u_audpw_drive(o, S9U_AUDPW_RST, 1); s9u_audpw_mark(o, r, 1);
      o->wait(o->ctx, S9U_AUDPW_RESET_US);
    }
  }
  for (unsigned i = 0; i < 3; ++i) r->p1[i] = s9u_audpw_word(o, P[i]);
  if (!st && (!s9u_audpw_in(r->p1[0]) || !s9u_audpw_in(r->p1[1]))) st = S9U_AUDPW_ST_HIGH;
  if (!st) st = o->attach(o->ctx);
  if (!st) st = s9u_audpw_reads(o, r);
  s9u_audpw_mark(o, r, 3);
  o->close(o->ctx);
  if (up) {
    s9u_audpw_drive(o, S9U_AUDPW_RST, 0); s9u_audpw_mark(o, r, 4);
    o->wait(o->ctx, S9U_AUDPW_OFF_US);
    s9u_audpw_put(o, S9U_AUDPW_RST, r->p0[1]);
    s9u_audpw_drive(o, S9U_AUDPW_VDD, 0); s9u_audpw_mark(o, r, 5);
    o->wait(o->ctx, S9U_AUDPW_OFF_US);
    s9u_audpw_put(o, S9U_AUDPW_VDD, r->p0[0]);
    o->wait(o->ctx, S9U_AUDPW_OFF_US);
  }
  for (unsigned i = 0; i < 3; ++i) r->p2[i] = s9u_audpw_word(o, P[i]);
  uint32_t rs = up ? S9U_AUDPW_RS_OURS : 0u;
  if ((r->p2[0] & 0xffffu) == (r->p0[0] & 0xffffu)) rs |= S9U_AUDPW_RS_VCFG;
  if (s9u_audpw_out(r->p2[0]) == s9u_audpw_out(r->p0[0])) rs |= S9U_AUDPW_RS_VOUT;
  if (s9u_audpw_in(r->p2[0]) == s9u_audpw_in(r->p0[0])) rs |= S9U_AUDPW_RS_VIN;
  if ((r->p2[1] & 0xffffu) == (r->p0[1] & 0xffffu)) rs |= S9U_AUDPW_RS_RCFG;
  if (s9u_audpw_out(r->p2[1]) == s9u_audpw_out(r->p0[1])) rs |= S9U_AUDPW_RS_ROUT;
  if (s9u_audpw_in(r->p2[1]) == s9u_audpw_in(r->p0[1])) rs |= S9U_AUDPW_RS_RIN;
  r->rs = rs;
  if (!st && (rs & S9U_AUDPW_RS_OK) != S9U_AUDPW_RS_OK) st = S9U_AUDPW_ST_RESTORE;
  r->st = st ? st : S9U_AUD_ST_DONE;
}
#endif
