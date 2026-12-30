/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Which part of AWDL a boot gets. awdl=1 is the whole stack (it transmits, and any awdl= other than 0 lets wifip2pd run).
 * awdlt is the trial before it and is ignored with awdl=1: 1 makes the interface awdl0 and nothing else, 2 also creates and deletes
 * a second firmware vdev once while en0 is connected. Without either argument nothing changes. */
#ifndef SHENG_WIFI_AWDL_TRIAL_H
#define SHENG_WIFI_AWDL_TRIAL_H
struct sheng_awdl_plan {
    bool interface;    /* awdl0 is made */
    bool stack;        /* en0 announces AWDL and the stack behind awdl0 runs */
    unsigned trial;    /* what the Wi-Fi module is given: 0 or 2 */
};
static inline struct sheng_awdl_plan sheng_awdl_plan_for(unsigned awdl, unsigned awdlt) {
    struct sheng_awdl_plan p = {false, false, 0u};
    if (awdl == 1u) { p.interface = p.stack = true; return p; }
    if (awdlt == 1u || awdlt == 2u) p.interface = true;
    if (awdlt == 2u) p.trial = 2u;
    return p;
}
#endif
