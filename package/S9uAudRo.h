/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* audio1 (B4b87): S9U (gts9u) audio state probe under macOS, the board facts and the pure decisions, plain C for the host test
 * (mac-gpu/audio1/test/audtest.c). Facts: mac-gpu/audio1/NOTES.md section 1 (tablet Ubuntu 2026-12-03, gts9u-running.dts,
 * mainline gcc-sm8550.c / pinctrl-sm8550.c / cs35l45.c).
 *  - 4x CS35L45 at 0x30..0x33 on the I2C hub SE6 (0x998000), TLMM 8/9 function 1 (i2chub0_se6), pull-up; reset TLMM 42 (high = out of
 *    reset), IRQ TLMM 14, speaker_vdd enable TLMM 19 (high = supply on).
 *  - Hub clocks (GCC vote 0x52008): bit 7 hub S AHB (halt 0x23140, hardware gated), bit 8 hub core (0x23144), bit 16 hub SE6
 *    (0x170ac), RCG 0x170b0. The keyboard cover driver votes bits 7, 8 and 14 (hub SE4) in every macOS round.
 *  - CS35L45 registers: 32-bit address, 32-bit value, both big-endian on the wire. DEVID 0x0, REVID 0x4, OTPID 0x10. Mainline accepts
 *    DEVID 0x35A450 and 0x35A460; the tablet's four read 0x35A460, REVID 0xA0, OTPID 0xB.
 *  - ADSP: SMEM 0x81d00000 + 0x200000 (memfreq already reads it under macOS), apps/ADSP partition (remote pid 2): SMP2P items 443 (ADSP
 *    to apps) and 429 (apps to ADSP), GLINK 478/479/480; global partition: crash reason item 423. The ADSP's slave-kernel entry bits:
 *    0 fatal, 1 ready, 2 handover, 3 stop ack.
 * Nothing here touches hardware. */
#ifndef S9U_AUD_RO_H
#define S9U_AUD_RO_H
#include <stdint.h>

enum {
  S9U_AUD_SE6 = 0x998000, S9U_AUD_SE_SIZE = 0x4000,
  S9U_AUD_VOTE = 0x52008, S9U_AUD_VOTE_SAHB = 1 << 7, S9U_AUD_VOTE_CORE = 1 << 8, S9U_AUD_VOTE_SE6 = 1 << 16,
  S9U_AUD_HALT_SAHB = 0x23140, S9U_AUD_HALT_CORE = 0x23144, S9U_AUD_HALT_SE6 = 0x170ac, S9U_AUD_RCG = 0x170b0,
  S9U_AUD_PIN_SDA = 8, S9U_AUD_PIN_SCL = 9, S9U_AUD_PIN_IRQ = 14, S9U_AUD_PIN_VDD = 19, S9U_AUD_PIN_RESET = 42,
  S9U_AUD_CFG_I2C = 0x7,          /* pull-up (3) | function 1 << 2, 2 mA */
  S9U_AUD_AMP0 = 0x30, S9U_AUD_AMPS = 4,
  S9U_AUD_SMEM = 0x81d00000, S9U_AUD_SMEM_SIZE = 0x200000, S9U_AUD_PID = 2,
  S9U_AUD_ITEM_IN = 443, S9U_AUD_ITEM_OUT = 429, S9U_AUD_ITEM_GLINK = 478, S9U_AUD_ITEM_CRASH = 423
};
/* Stage codes ([0] of the probe's array; the BootLog row prints them as st=). Positive: progress. -1..-9: a map failed (nothing
 * learned, a probe fault). -10..-19: the I2C step refused on a measured board state, with the reason in the row, nothing written for it. */
enum {
  S9U_AUD_ST_STARTED = 1, S9U_AUD_ST_SURVEYED = 2, S9U_AUD_ST_GATE = 3, S9U_AUD_ST_DONE = 4,
  S9U_AUD_ST_MAP_GCC = -1, S9U_AUD_ST_MAP_TLMM = -2, S9U_AUD_ST_MAP_SMEM = -3, S9U_AUD_ST_MAP_SE = -4,
  S9U_AUD_ST_RESET_LOW = -10,     /* TLMM 42 reads low: the amps are held in reset; this round does not release it */
  S9U_AUD_ST_VDD_LOW = -11,       /* TLMM 19 reads low: speaker_vdd off; this round does not switch it on */
  S9U_AUD_ST_HUB_VOTES = -12,     /* hub S AHB / core not voted (keyboard cover driver absent): no vote of ours beyond SE6 */
  S9U_AUD_ST_PINS = -13,          /* TLMM 8/9 neither the I2C function nor an idle GPIO input */
  S9U_AUD_ST_CLOCK = -14,         /* SE6 branch did not run within 10 ms of the vote */
  S9U_AUD_ST_FW = -15,            /* SE6 serial engine not running the I2C firmware (protocol != 3) */
  S9U_AUD_ST_PREPARE = -16,       /* geni_i2c_prepare refused the engine after setup */
  S9U_AUD_ST_NO_AMP = -17,        /* no amplifier answered */
  S9U_AUD_ST_RCG = -18            /* hub SE6 RCG not on XO undivided: the 400 kHz counters assume 19.2 MHz */
};
/* The hub SE6 RCG CFG word (RCG + 4): source field 10:8 must be 0 (XO), divider 4:0 at most 1 (bypass or /1). */
static inline int s9u_aud_rcg_xo(uint32_t cfg) {return ((cfg >> 8) & 7u) == 0 && (cfg & 31u) <= 1;}
/* TLMM per pin: CTL bits 1:0 pull, 5:2 function, 8:6 drive, 9 OE; IO bit 0 input level, bit 1 output value. */
static inline uint32_t s9u_aud_pin_word(uint32_t cfg, uint32_t io) {return (cfg & 0xffffu) | (io & 3u) << 16;}
static inline uint32_t s9u_aud_pin_func(uint32_t cfg) {return (cfg >> 2) & 0xfu;}
static inline int s9u_aud_pin_high(uint32_t io) {return (int)(io & 1u);}
/* A bus pin may be (re)set to the I2C function when it already is that function (1), when it is an idle GPIO input (function 0, OE 0),
 * or when it is a GPIO output driven high (the idle level of an I2C line; usb2 found QUP1 SE6's pins left that way by the loader).
 * Any other function, or a GPIO driven low, is someone's line: refuse. */
static inline int s9u_aud_bus_pin_ok(uint32_t cfg, uint32_t io) {
  const uint32_t f = s9u_aud_pin_func(cfg);
  if (f == 1) return 1;
  if (f != 0) return 0;
  return !(cfg & (1u << 9)) || (io & 2u) != 0;
}
/* The I2C step's gate from the measured state, in order; 0 = proceed. votes = GCC 0x52008. */
static inline int s9u_aud_gate(uint32_t reset_io, uint32_t vdd_io, uint32_t votes, uint32_t sda_cfg, uint32_t sda_io, uint32_t scl_cfg,
                               uint32_t scl_io) {
  if (!s9u_aud_pin_high(reset_io)) return S9U_AUD_ST_RESET_LOW;
  if (!s9u_aud_pin_high(vdd_io)) return S9U_AUD_ST_VDD_LOW;
  if ((votes & (S9U_AUD_VOTE_SAHB | S9U_AUD_VOTE_CORE)) != (S9U_AUD_VOTE_SAHB | S9U_AUD_VOTE_CORE)) return S9U_AUD_ST_HUB_VOTES;
  if (!s9u_aud_bus_pin_ok(sda_cfg, sda_io) || !s9u_aud_bus_pin_ok(scl_cfg, scl_io)) return S9U_AUD_ST_PINS;
  return 0;
}
/* A GCC branch runs: CLK_OFF (bit 31) clear, or hardware gated (bit 1, reads CLK_OFF while idle). */
static inline int s9u_aud_branch_on(uint32_t cbcr) {return !(cbcr & 0x80000000u) || (cbcr & 2u);}
static inline int s9u_aud_se_i2c(uint32_t fwrev) {return ((fwrev >> 8) & 0xffu) == 3;}
/* The register address on the wire (big-endian) and a 4-byte read back (first byte in bits 7:0 of rx). */
static inline void s9u_aud_addr(uint32_t reg, uint8_t out[4]) {
  out[0] = (uint8_t)(reg >> 24); out[1] = (uint8_t)(reg >> 16); out[2] = (uint8_t)(reg >> 8); out[3] = (uint8_t)reg;
}
static inline uint32_t s9u_aud_be32(uint32_t rx) {
  return (rx & 0xffu) << 24 | (rx & 0xff00u) << 8 | (rx >> 8 & 0xff00u) | rx >> 24;
}
/* DEVID values mainline cs35l45_initialize() accepts. */
static inline int s9u_aud_devid_ok(uint32_t devid) {return devid == 0x35A450u || devid == 0x35A460u;}
/* The SMEM survey bits: 1 SMP2P in (443), 2 out (429), 4 GLINK descriptor (478), 8 the apps/ADSP partition, 16 the global partition,
 * 32 a crash reason item with text. */
enum {S9U_AUD_SM_IN = 1, S9U_AUD_SM_OUT = 2, S9U_AUD_SM_GLINK = 4, S9U_AUD_SM_PART = 8, S9U_AUD_SM_GLOBAL = 16, S9U_AUD_SM_CRASH = 32};
/* What the survey says about the ADSP: 0 no trace (no partition or no inbound item), 1 an inbound item without the ready bit,
 * 2 ready set (the DSP said ready at some point since SMEM was set up), 3 fatal set. */
static inline int s9u_aud_dsp_word(uint32_t smem_bits, int64_t slave) {
  if (!(smem_bits & S9U_AUD_SM_PART) || !(smem_bits & S9U_AUD_SM_IN) || slave < 0) return 0;
  if (slave & 1) return 3;
  if (slave & 2) return 2;
  return 1;
}
#endif
