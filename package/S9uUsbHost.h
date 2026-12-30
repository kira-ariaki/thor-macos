/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* usbhost: when the S9U may be a USB host. Plain C, no hardware; tests/policy.c. Port facts come from the read-only s9dp observer:
 * SM5714 CC_STATUS bits 2:0 (1 = the partner supplies power, 2 = the partner wants power) and STATUS1 bit 0 (VBUS present).
 * A Mac and a powered hub look the same there, so a host that sees no device gives up until the next plug. */
#ifndef S9U_USB_HOST_H
#define S9U_USB_HOST_H
#include <stdint.h>
enum { S9uHostTickMs = 250, S9uHostSettle = 4, S9uHostGone = 2, S9uHostEmpty = 60 };   /* 1 s stable, 0.5 s gone, 15 s without a device */
enum { S9uHostIdle, S9uHostOn, S9uHostGaveUp, S9uHostNeedsPower };
struct s9u_host { unsigned state, good, gone, empty, starts; };
/* known: the observer has a valid sample. device: a root port shows a connection. Returns 1 while the host role is wanted. */
static inline int s9u_host_step(struct s9u_host *h, int armed, int known, uint32_t cc, uint32_t pok, int device) {
  if (!armed) { h->state = S9uHostIdle; h->good = h->gone = h->empty = 0; return 0; }
  if (!known) return h->state == S9uHostOn;   /* a missed sample changes nothing */
  const unsigned who = cc & 7u;
  const int powered = who == 1u && (pok & 1u);
  if (!powered) {
    h->good = 0;
    if (++h->gone >= S9uHostGone) { h->gone = S9uHostGone; h->empty = 0; h->state = who == 2u ? S9uHostNeedsPower : S9uHostIdle; }
    return h->state == S9uHostOn;
  }
  h->gone = 0;
  if (h->state == S9uHostOn) {
    if (device) h->empty = 0;
    else if (++h->empty >= S9uHostEmpty) h->state = S9uHostGaveUp;
  } else if (h->state != S9uHostGaveUp && ++h->good >= S9uHostSettle) {
    h->state = S9uHostOn; h->good = h->empty = 0; ++h->starts;
  }
  return h->state == S9uHostOn;
}
#endif
