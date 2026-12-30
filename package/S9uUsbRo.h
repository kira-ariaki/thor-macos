/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* usb1 (B4b81): read-only USB state probe for S9U (gts9u) under macOS, plain C so a host test can drive it against register models.
 * Nothing here writes hardware except the SPMI observer-channel command word, which is how every PMIC read on this arbiter is issued
 * (the same read path as BootResetCore.h br_read8, used by BootReset.c, ButtonProbe.cpp and BoardClock.cpp).
 * Facts (mac-gpu/usb1/NOTES.md section 1, measured on the tablet's Ubuntu 2026-12-03 unless marked):
 *  - DWC3 at 0xa600000, Apple window +0xc000 (GSNPSID +0x120 there), eUSB2 PHY 0x88e3000; GCC USB30 GDSC 0x39004, USB3 PHY GDSC 0x50018,
 *    USB30 BCR 0x39000, branches 0x39088 0x39018 0x3908c 0x39024 0x39028 (cfg_noc, master, aggre axi, sleep, mock utmi; upstream QcomDwc3).
 *  - eUSB2 repeater PTN3222 (I2C 0x4f on wrap1 SE6 0xa98000, TLMM 48/49) with its reset on PM8550VS_D (SID 3) GPIO "gpio4" = block
 *    0x8b00: DT reset-gpios cell 4 is 1-based in pinctrl-spmi-gpio (PMIC_GPIO_PHYSICAL_OFFSET 1); Ubuntu: 8b40=02 8b44=80 8b08=81,
 *    debugfs pinmux names 14-004f as its owner; block 0x8c00 (gpio5) is an input with pull-down.
 *  - PS5169 redriver on wrap2 SE4 (TLMM 2/3), SM5714 PD on hub SE9 (TLMM 84/85, IRQ TLMM 133), otg-det TLMM 89, vbus-dischg TLMM 175.
 * DWC3 and PHY registers are read only when the probe has already read, from GCC, that both GDSCs report power on, the USB30 BCR is out
 * of reset and all five branch clocks run (CLK_OFF clear): an unclocked block can raise an SError, so the gate fails closed. */
#ifndef S9U_USB_RO_H
#define S9U_USB_RO_H
#include <stdint.h>

enum {
  S9U_USB_GCC = 0x100000, S9U_USB_GCC_SIZE = 0x1f0000,
  S9U_USB_TLMM = 0xf100000, S9U_USB_TLMM_SIZE = 0x300000,
  S9U_USB_WINDOW = 0xa60c000, S9U_USB_PHY = 0x88e3000,
  S9U_USB_GDSC_USB30 = 0x39004, S9U_USB_GDSC_PHY = 0x50018, S9U_USB_BCR = 0x39000,
  S9U_USB_VOTE8 = 0x52008, S9U_USB_VOTE10 = 0x52010, S9U_USB_W1S6_CBCR = 0x18754, S9U_USB_W2S4_CBCR = 0x1e4e4,
  S9U_USB_DWC_GSNPSID = 0x120, S9U_USB_DWC_GCTL = 0x110, S9U_USB_DWC_DSTS = 0x70c, S9U_USB_DWC_LTSSM = 0x164, S9U_USB_DWC_U2CFG = 0x200,
  S9U_USB_PHY_UTMI5 = 0x50, S9U_USB_PHY_CFG1 = 0x58,
  S9U_USB_SPMI_CORE = 0xc400000, S9U_USB_SPMI_CORE_SIZE = 0x3000, S9U_USB_SPMI_OBS = 0xc440000,
  S9U_USB_PPID_GPIO4 = 0x38b, S9U_USB_PPID_GPIO5 = 0x38c,   /* SID 3, peripherals 0x8b / 0x8c */
  S9U_USB_STATS = 32
};
/* The branch clocks the controller needs (upstream QcomDwc3 clocksAndResets), then the QMP pipe path (reported, not gating). */
static const uint32_t s9u_usb_cbcr[8] = {0x39088, 0x39018, 0x3908c, 0x39024, 0x39028, 0x39060, 0x39064, 0x39068};
#define S9U_USB_CBCR_NEEDED 0x1fu
/* TLMM pins read (config word, in/out word): 48 49 PTN3222 bus, 2 3 PS5169 bus, 89 otg-det, 133 SM5714 IRQ, 175 vbus-dischg.
 * None is in gpio-reserved-ranges (36..39). */
static const uint8_t s9u_usb_pins[7] = {48, 49, 2, 3, 89, 133, 175};
/* PMIC GPIO block registers read, in this order: TYPE, SUBTYPE, STATUS1, MODE_CTL, DIG_VIN_CTL, DIG_PULL_CTL, DIG_OUT_SRC_CTL, EN_CTL. */
static const uint8_t s9u_usb_pmic_regs[8] = {0x04, 0x05, 0x08, 0x40, 0x41, 0x42, 0x44, 0x46};

/* A branch runs when CLK_OFF (bit 31) is clear. Returns bit i for s9u_usb_cbcr[i]. */
static inline uint32_t s9u_usb_cbcr_mask(const uint32_t cbcr[8]) {
  uint32_t m = 0;
  for (unsigned i = 0; i < 8; ++i) if (!(cbcr[i] & 0x80000000u)) m |= 1u << i;
  return m;
}
/* GDSC power on is bit 31 (PWR_ON). The BCR holds the block in reset while bit 0 is set. */
static inline int s9u_usb_core_readable(uint32_t gdsc_usb30, uint32_t gdsc_phy, uint32_t bcr, uint32_t cbcr_mask) {
  return (gdsc_usb30 & 0x80000000u) && (gdsc_phy & 0x80000000u) && !(bcr & 1u) && (cbcr_mask & S9U_USB_CBCR_NEEDED) == S9U_USB_CBCR_NEEDED;
}
/* DWC3 core IDs QcomDwc3 accepts (GSNPSID high half): DWC3 2.x/3.x "U3", DWC31 "31", DWC32 "32". Ubuntu read 0x33313130. */
static inline int s9u_usb_id_ok(uint32_t id) {
  const uint32_t h = id & 0xffff0000u;
  return h == 0x55330000u || h == 0x33310000u || h == 0x33320000u;
}
/* APID of a PPID from the arbiter's map (core + 0x2000 + 4*i, bits 19:8): the first mapping, as br_find picks for EE 0's reads. -1 none. */
static inline int s9u_usb_find_apid(const volatile uint32_t *core, uint32_t ppid) {
  const uint32_t version = core[0], count = core[0x4 / 4] & 0x7ffu;
  if (version < 0x70000000u || version >= 0x80000000u || !count || count > 1024) return -2;
  for (uint32_t i = 0; i < count; ++i) {
    const uint32_t map = core[(0x2000 + 4 * i) / 4];
    if (map && ((map >> 8) & 0xfffu) == ppid) return (int)i;
  }
  return -1;
}
/* The observer read command word: EXT_READL (1) << 27 | address << 4 | byte count - 1 (0). */
static inline uint32_t s9u_usb_obs_cmd(uint8_t addr) {return (1u << 27) | ((uint32_t)addr << 4);}
/* One byte through EE 0's observer channel of apid (obs = channel base). 0 ok, 1 timeout, 2 error status. */
static inline int s9u_usb_obs_read(volatile uint32_t *obs, int apid, uint8_t addr, uint8_t *value, unsigned polls) {
  volatile uint32_t *ch = obs + (0x20u * (uint32_t)apid) / 4;
  ch[0] = s9u_usb_obs_cmd(addr);
  for (unsigned n = 0; n < polls; ++n) {
    const uint32_t s = ch[0x08 / 4];
    if (s & 1u) {if (s & 0xeu) return 2; *value = (uint8_t)ch[0x18 / 4]; return 0;}
  }
  return 1;
}
/* Eight register bytes as two words: r[0..3] and r[4..7], low byte first. */
static inline void s9u_usb_pack8(const uint8_t r[8], uint32_t *lo, uint32_t *hi) {
  *lo = (uint32_t)r[0] | (uint32_t)r[1] << 8 | (uint32_t)r[2] << 16 | (uint32_t)r[3] << 24;
  *hi = (uint32_t)r[4] | (uint32_t)r[5] << 8 | (uint32_t)r[6] << 16 | (uint32_t)r[7] << 24;
}
/* What a PMIC GPIO block's bytes say, for the row: 1 = GPIO peripheral (TYPE 0x10), | 2 enabled (EN_CTL bit 7), | 4 output enabled
 * (MODE_CTL bit 1, LV/MV: 0 input, 1 output, 2 both), | 8 level high (STATUS1 bit 0). */
static inline uint32_t s9u_usb_pmic_state(uint32_t lo, uint32_t hi) {
  const uint8_t type = (uint8_t)lo, status = (uint8_t)(lo >> 16), mode = (uint8_t)(lo >> 24), en = (uint8_t)(hi >> 24);
  uint32_t s = 0;
  if (type == 0x10) s |= 1;
  if (en & 0x80u) s |= 2;
  if ((mode & 3u) == 1 || (mode & 3u) == 2) s |= 4;
  if (status & 1u) s |= 8;
  return s;
}
/* A TLMM pin as config low 16 | in/out bits 1:0 << 16. */
static inline uint32_t s9u_usb_pin_word(uint32_t cfg, uint32_t io) {return (cfg & 0xffffu) | (io & 3u) << 16;}
#endif
