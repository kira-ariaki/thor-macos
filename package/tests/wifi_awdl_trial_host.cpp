// SPDX-License-Identifier: BSD-2-Clause-Patent
// awdl= and awdlt=: which part of AWDL a boot gets. Run by scripts/check-wifi-awdl-trial-host.py.
#include <cstdio>
#include <cstdlib>
#include "WifiAwdlTrial.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1); } } while (0)
int main() {
    for (unsigned awdl = 0; awdl < 6; awdl++) for (unsigned t = 0; t < 6; t++) {
        const sheng_awdl_plan p = sheng_awdl_plan_for(awdl, t);
        CHECK(p.stack == (awdl == 1));                                  // only awdl=1 starts the stack, whatever awdlt says
        CHECK(p.interface == (awdl == 1 || t == 1 || t == 2));
        CHECK(p.trial == (awdl != 1 && t == 2 ? 2u : 0u));
    }
    puts("PASS: awdl / awdlt plan");
}
