/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* usb5 (B4b85, mac-gpu/usb5/NOTES.md): one boot, three USB device segments, plain C for the host test (usb5/test/segtest.c).
 * usb6 (B4b86, mac-gpu/usb6/NOTES.md section 2): S9U_SEG_SWITCH 0 is the baseline: one segment all boot, ncmBringup published at
 * s9udev (B4b85 proved it links and carries IPv6 both ways), no switch. S9U_SEG_SWITCH 1 (build with -DS9U_SEG_SWITCH=1) is B4b85's
 * A/B/C run, kept for a later A/B. Head word [2] = s9u_seg_mode() (bit 0 switching on, bits 8.. segment 0 configuration index).
 * Nothing here touches hardware or the registry.
 * A = standardBringup (as B4b83, published at s9udev), B = ncmBringup (as B4b84), C = standardBringup again. The watch switches at
 * S9U_SEG_B_AT and S9U_SEG_C_AT seconds after it starts: bus off (power state 0), a new description with the segment's Interfaces
 * list and AllowMultipleCreates (IOUSBDeviceController createUSBDevice refuses a second description without it: kIOReturnNotPermitted,
 * B4b83 fb=2e21; usb5/kc/createUSBDevice.dis), the functions' drivers finalized, bus on (power state 4).
 * native_s9u_useg: [0] segments begun (0..3), [1] samples, [2] s9u_seg_mode() (usb6); per segment i at S9U_SEG_HEAD + S9U_SEG_WORDS * i: [0] uptime begun,
 * [1] switch result (s9u_seg_res; 0 for A), [2] 250 ms ticks spent waiting for the functions, [3] udev event bits OR (S9uUsbDev.h),
 * [4] first uptime of link on, [5] first uptime of SET_CONFIGURATION, [6] [7] interrupt count at begin / last, [8] DCTL last,
 * [9] DSTS last, [10] functions active OR (S9uUsbNcm.h bits), [11] XDCI_POWER_ON count | XDCI_POWER_OFF count << 16 (last). */
#ifndef S9U_USB_SEG_H
#define S9U_USB_SEG_H
#include <stdint.h>

#ifndef S9U_SEG_SWITCH
#define S9U_SEG_SWITCH 0
#endif
enum {S9U_SEG_N = 3, S9U_SEG_HEAD = 3, S9U_SEG_WORDS = 12, S9U_SEG_B_AT = 160, S9U_SEG_C_AT = 400, S9U_SEG_WAIT_TICKS = 80};

/* The segment for the watch's elapsed seconds. */
static inline unsigned s9u_seg_at(unsigned secs) {
  if (!S9U_SEG_SWITCH) return 0u;
  return secs >= S9U_SEG_C_AT ? 2u : secs >= S9U_SEG_B_AT ? 1u : 0u;}
/* The S9uUsbNcm.h configuration index of a segment: 1 ncmBringup for B, 0 standardBringup otherwise; without switching 1 (usb6). */
static inline unsigned s9u_seg_cfg(unsigned seg) {return seg == 1 || !S9U_SEG_SWITCH ? 1u : 0u;}
/* usb6: the head word [2]: 1 when the segments switch, the segment 0 (published) configuration index << 8. */
static inline uint32_t s9u_seg_mode(void) {return (S9U_SEG_SWITCH ? 1u : 0u) | s9u_seg_cfg(0) << 8;}
/* The i-th Interfaces entry of the segment's configuration (IOUSBDeviceFamily's own configurator lists), NULL past the end. */
static inline const char *s9u_seg_iface(unsigned seg, unsigned i) {
  if (s9u_seg_cfg(seg) == 1) return i == 0 ? "AppleUSBNCMControl" : i == 1 ? "AppleUSBNCMData" : 0;
  return i == 0 ? "AppleUSBMux" : 0;
}
/* The switch result word: IOReturn of SetDeviceDescription low 24 bits, 1 << 24 the description started from the controller's own
 * DeviceDescription (else the built-in 05ac:1905 one), 1 << 28 description sent, 1 << 29 XDCI_POWER_OFF seen after the bus-off
 * request, 1 << 30 every function of the segment finalized before the bus-on request, 1 << 31 the bus-on request returned an error. */
static inline uint32_t s9u_seg_res(int sent, uint32_t ret, int off_seen, int funcs_ok, int on_bad, int copied) {
  return (ret & 0xffffffu) | (copied ? 1u << 24 : 0u) | (sent ? 1u << 28 : 0u) | (off_seen ? 1u << 29 : 0u) | (funcs_ok ? 1u << 30 : 0u) |
         (on_bad ? 1u << 31 : 0u);
}
static inline uint32_t s9u_seg_pw(uint32_t on, uint32_t off) {return (on & 0xffffu) | (off & 0xffffu) << 16;}
/* Start a segment's words (uptime 0 is stored as 1: 0 means not begun). */
static inline void s9u_seg_begin(volatile uint32_t *q, uint32_t up, uint32_t irq, uint32_t res, uint32_t wait) {
  q[0] = up ? up : 1u; q[1] = res; q[2] = wait; q[3] = 0; q[4] = 0; q[5] = 0; q[6] = irq; q[7] = irq; q[8] = 0; q[9] = 0; q[10] = 0; q[11] = 0;
}
/* One watch sample into the current segment. ev: S9uUsbDev.h s9u_uev_bits (1 link on, 2 address, 4 endpoint past EP0, 8 Configured). */
static inline void s9u_seg_note(volatile uint32_t *q, uint32_t up, uint32_t ev, uint32_t irq, uint32_t dctl, uint32_t dsts, uint32_t act, uint32_t pw) {
  q[3] = q[3] | ev;   /* no compound assignment on volatile (C++20 deprecates it; the kernel builds C++ with -Werror) */
  if ((ev & 1u) && !q[4]) q[4] = up;
  if ((ev & 12u) && !q[5]) q[5] = up;
  q[7] = irq; q[8] = dctl; q[9] = dsts; q[10] = q[10] | act; q[11] = pw;
}
#endif
