/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* usb2 (B4b82): S9U (gts9u) board pieces of USB device mode under macOS, plain C for the host test (test/devtest.c).
 * Facts: mac-gpu/usb2/NOTES.md section 1 (Ubuntu 2026-12-03 reads, B4b81 macOS reads, gts9u-running.dts, Linux patches in adapt1/ref).
 *  - PTN3222 eUSB2 repeater, I2C 0x4f on QUP wrap1 SE6 (0xa98000), TLMM 48/49 function qup1_se6 (pin 48 function 2, pin 49 function 1),
 *    pull-up, 2 mA. Under macOS (B4b81) both pins are GPIO outputs driven high (config 0x200, io 3): the loader left them so.
 *  - SE6 clock: GCC vote 0x52008 bit 28 (halt 0x18754); wrap1 core 2x/core/m ahb/s ahb are bits 18..21 of the same vote.
 *  - Linux applies four DT overrides (qcom,param-override-seq = value, register pairs): 06=20 07=21 08=63 0a=01. Ubuntu's read of
 *    0x04..0x0a after them: 20 10 20 21 63 02 01; 04 and 05 are not overridden and serve as the identity check.
 *  - The reset line is PM8550VS_D gpio4 (block 0x8b00): it must already be a high output (S9uUsbRo.h s9u_usb_pmic_state == 0xf);
 *    this round never writes it.
 * Nothing here touches hardware. */
#ifndef S9U_USB_DEV_H
#define S9U_USB_DEV_H
#include <stdint.h>

enum {
  S9U_UDEV_SE6 = 0xa98000, S9U_UDEV_SE6_SIZE = 0x4000, S9U_UDEV_RCG = 0x18760, S9U_UDEV_CBCR = 0x18754, S9U_UDEV_VOTE = 0x52008,
  S9U_UDEV_VOTE_SE6 = 1 << 28, S9U_UDEV_VOTE_WRAP = (1 << 18) | (1 << 19) | (1 << 20) | (1 << 21),
  S9U_UDEV_PTN = 0x4f, S9U_UDEV_PIN_A = 48, S9U_UDEV_PIN_B = 49,
  S9U_UDEV_CFG_A = 0xb, S9U_UDEV_CFG_B = 0x7,   /* pull-up (3) | function << 2, drive 2 mA (0) */
  S9U_UDEV_CFG_GPIO_OUT = 0x200,                /* function 0, OE (bit 9), as macOS leaves them */
  S9U_UDEV_GPIO4_OK = 0xf                       /* GPIO peripheral, enabled, output, high */
};
/* PTN3222 registers read, in this order. */
static const uint8_t s9u_ptn_regs[7] = {0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a};
static const struct {uint8_t reg, value;} s9u_ptn_override[4] = {{0x06, 0x20}, {0x07, 0x21}, {0x08, 0x63}, {0x0a, 0x01}};
static inline int s9u_ptn_id_ok(const uint8_t r[7]) {return r[0] == 0x20 && r[1] == 0x10;}
/* Bit i set: override i differs from what was read and must be written. */
static inline unsigned s9u_ptn_plan(const uint8_t r[7]) {
  unsigned m = 0;
  for (unsigned i = 0; i < 4; ++i) if (r[s9u_ptn_override[i].reg - 0x04] != s9u_ptn_override[i].value) m |= 1u << i;
  return m;
}
static inline int s9u_ptn_done(const uint8_t r[7]) {return s9u_ptn_id_ok(r) && !s9u_ptn_plan(r);}
static inline uint32_t s9u_ptn_pack(const uint8_t r[7], unsigned half) {
  return half ? ((uint32_t)r[4] | (uint32_t)r[5] << 8 | (uint32_t)r[6] << 16)
              : ((uint32_t)r[0] | (uint32_t)r[1] << 8 | (uint32_t)r[2] << 16 | (uint32_t)r[3] << 24);
}
/* A bus pin may be switched when it is the GPIO output macOS left (driven high) or already the wanted function. */
static inline int s9u_pin_ok(uint32_t cfg, uint32_t io, uint32_t want) {
  const uint32_t c = cfg & 0x3ffu;
  return c == want || (c == S9U_UDEV_CFG_GPIO_OUT && (io & 3u) == 3u);
}
/* The DFS level that runs the serial engine from XO undivided (source 0, divider 0 or 1), as upstream retimerInit picks; 8 = none. */
static inline unsigned s9u_dfs_xo_level(const uint32_t dfsr[8]) {
  for (unsigned i = 0; i < 8; ++i) if (((dfsr[i] >> 8) & 7u) == 0 && (dfsr[i] & 31u) <= 1) return i;
  return 8;
}
/* GENI_FW_REVISION protocol field: 3 = I2C. A serial engine without I2C firmware is left alone. */
static inline int s9u_se_proto_i2c(uint32_t fwrev) {return ((fwrev >> 8) & 0xffu) == 3;}
/* IOUSBDeviceController CurrentState DeviceState as a code: 1 Disconnected, 2 Attached/Powered, 3 Default, 4 Addressed,
 * 5 Configured, 6 Suspended, 7 other, 0 none. */
static inline unsigned s9u_dev_state_code(const char *s) {
  if (!s || !s[0] || !s[1] || !s[2] || !s[3]) return s && s[0] ? 7 : 0;
  const char a = s[0], b = s[1], c = s[2], d = s[3];
  if (a == 'D' && b == 'i' && c == 's' && d == 'c') return 1;
  if ((a == 'A' && b == 't' && c == 't') || (a == 'P' && b == 'o' && c == 'w')) return 2;
  if (a == 'D' && b == 'e' && c == 'f') return 3;
  if (a == 'A' && b == 'd' && c == 'd') return 4;
  if (a == 'C' && b == 'o' && c == 'n' && d == 'f') return 5;
  if (a == 'S' && b == 'u' && c == 's') return 6;
  return 7;
}
/* What the controller shows, as event bits: 1 link on (DSTS DEVCTRLHLT clear, USBLNKST 0 = ON/U0: the host reset the bus and the
 * connection finished), 2 SET_ADDRESS (DCFG DEVADDR non-zero), 4 SET_CONFIGURATION (DALEPENA has an endpoint past EP0 in/out),
 * 8 DeviceState Configured, 16 OnBus, 32 DeviceState Addressed. */
static inline uint32_t s9u_uev_bits(uint32_t dsts, uint32_t dcfg, uint32_t dalepena, unsigned state, int onbus) {
  uint32_t e = 0;
  if (!(dsts & (1u << 22)) && ((dsts >> 18) & 0xfu) == 0) e |= 1;
  if ((dcfg >> 3) & 0x7fu) e |= 2;
  if (dalepena & ~3u) e |= 4;
  if (state == 5) e |= 8;
  if (onbus) e |= 16;
  if (state == 4) e |= 32;
  return e;
}
/* The tablet-side acceptance: the host configured the device. */
static inline int s9u_uev_configured(uint32_t ev) {return (ev & (4u | 8u)) != 0;}
#endif
