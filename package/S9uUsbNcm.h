/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* usb4 (B4b84, mac-gpu/usb4/NOTES.md): S9U USB device configuration choice and the NCM observation helpers, plain C for the host test
 * (usb4/test/ncmtest.c). Nothing here touches hardware or the registry.
 * Facts (usb4 NOTES section 1, the Mac build host reads of the 26C5035r kernelcache): IOUSBDeviceFamily has a configurator for standardBringup
 * (AppleUSBMux), ncmBringup (AppleUSBNCMControl + AppleUSBNCMData), iBridgeBringup (AppleUSBMux + both NCM functions), ncmAuxBringup
 * and ncmAuxOnlyBringup. AppleUSBDeviceNCM matches IOUSBDeviceInterface by USBDeviceFunction; its data driver classes are
 * AppleUSBDeviceNCM11Data (26C5035r) and AppleUSBDeviceNCMData (the Mac build host 26.7). IONetworkController IOLinkStatus: bit 0 valid, bit 1 active. */
#ifndef S9U_USB_NCM_H
#define S9U_USB_NCM_H
#include <stdint.h>

/* s9ucfg=<n> (not on the command line and not built in: default S9U_CFG_DEFAULT = ncmBringup, the two NCM functions only). Length passed to setProperty is sizeof, the trailing NUL included. */
static const char s9u_cfg0[] = "standardBringup";
static const char s9u_cfg1[] = "ncmBringup";
static const char s9u_cfg2[] = "iBridgeBringup";
enum {S9U_CFG_DEFAULT = 1, S9U_CFG_COUNT = 3, S9U_CFG_SEEN = 0x80u, S9U_CFG_ARG = 0x100u, S9U_CFG_BAD = 0x200u};

static inline int s9u_str_eq(const char *a, const char *b) {
  if (!a || !b) return 0;
  while (*a && *a == *b) {++a; ++b;}
  return *a == *b;
}
static inline int s9u_str_prefix(const char *s, const char *p) {
  if (!s || !p) return 0;
  while (*p) if (*s++ != *p++) return 0;
  return 1;
}
static inline int s9u_str_suffix(const char *s, const char *x) {
  unsigned n = 0, m = 0;
  if (!s || !x) return 0;
  while (s[n]) ++n;
  while (x[m]) ++m;
  if (m > n) return 0;
  return s9u_str_eq(s + n - m, x);
}
/* The configuration name for index i (out of range: the default) and its length with the NUL. */
static inline const char *s9u_cfg_name(unsigned i, unsigned *len) {
  if (i >= S9U_CFG_COUNT) i = S9U_CFG_DEFAULT;
  if (i == 0) {*len = sizeof s9u_cfg0; return s9u_cfg0;}
  if (i == 1) {*len = sizeof s9u_cfg1; return s9u_cfg1;}
  *len = sizeof s9u_cfg2; return s9u_cfg2;
}
/* The recorded word: index actually used | SEEN | ARG when s9ucfg was given | BAD when it was out of range. */
static inline uint32_t s9u_cfg_word(int given, unsigned value) {
  if (!given) return S9U_CFG_DEFAULT | S9U_CFG_SEEN;
  if (value >= S9U_CFG_COUNT) return S9U_CFG_DEFAULT | S9U_CFG_SEEN | S9U_CFG_ARG | S9U_CFG_BAD;
  return value | S9U_CFG_SEEN | S9U_CFG_ARG;
}
static inline unsigned s9u_cfg_index(uint32_t word) {return word & 0xfu;}
/* ConfigurationType the controller reports, as a code: 1 + index for ours, 15 another name, 0 none. */
static inline unsigned s9u_cfg_type_code(const char *s) {
  if (!s) return 0;
  if (s9u_str_eq(s, s9u_cfg0)) return 1;
  if (s9u_str_eq(s, s9u_cfg1)) return 2;
  if (s9u_str_eq(s, s9u_cfg2)) return 3;
  return 15;
}
/* USBDeviceFunction of an IOUSBDeviceInterface as a bit: 1 AppleUSBMux, 2 AppleUSBNCMControl, 4 AppleUSBNCMData, 8 any other, 0 none. */
static inline uint32_t s9u_ncm_func_bit(const char *f) {
  if (!f) return 0;
  if (s9u_str_eq(f, "AppleUSBMux")) return 1;
  if (s9u_str_eq(f, "AppleUSBNCMControl")) return 2;
  if (s9u_str_eq(f, "AppleUSBNCMData")) return 4;
  return 8;
}
/* Every function the configuration lists (the configurator's Interfaces array), as func bits. */
static inline uint32_t s9u_cfg_funcs(unsigned i) {
  if (i >= S9U_CFG_COUNT) i = S9U_CFG_DEFAULT;
  return i == 0 ? 1u : i == 1 ? 6u : 7u;
}
/* The NCM data driver under an IOEthernetInterface: class AppleUSBDeviceNCM...Data (not the Control class). */
static inline int s9u_ncm_is_data_class(const char *cls) {return s9u_str_prefix(cls, "AppleUSBDeviceNCM") && s9u_str_suffix(cls, "Data");}
/* IONetworkController IOLinkStatus: valid (1) and active (2). */
static inline int s9u_ncm_link_up(uint32_t status) {return (status & 3u) == 3u;}
/* The BSD interface as a word: unit + 1 in the low byte (0 none), the first character of the name prefix above it ('e' for en). */
static inline uint32_t s9u_ncm_if_word(uint32_t unit, const char *prefix) {
  return ((unit & 0xffu) + 1u) | (uint32_t)(prefix && prefix[0] ? (unsigned char)prefix[0] : 0u) << 8;
}
#endif
