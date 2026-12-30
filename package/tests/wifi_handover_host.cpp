// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of who owns the association when macOS asks for a network (wfix). The functions come from WifiNet.cpp itself:
// scripts/check-wifi-handover-host.py puts them in front of this file.
int main() {
    for (unsigned keep = 0; keep < 2; ++keep) for (gArg = -1; gArg <= 4; ++gArg) {
        gKeepJoin = keep; gUserJoin = gLinkSuppressed = false; gState = NW_STA_UP; gLeft = 0;
        const bool over = keep && gArg >= 1 && gArg <= 3;
        disconnect_user();                                   // the daemon's own leave: refused in the test join, with wfix too
        CHECK(gLeft == (keep ? 0u : 1u) && gKeepJoin == !!keep);
        gState = NW_STA_UP; gLeft = 0;
        hand_over_join();
        CHECK(gKeepJoin == (keep && !over));
        const int error = drain_disconnect();                // what kAssociate does next
        CHECK(error == (keep && !over ? ETIMEDOUT : 0) && gLeft == (keep && !over ? 0u : 1u));
        CHECK((gUserJoin && !gKeepJoin) == (!keep || over)); // autoJoin stops
    }
    printf("handover: wfix off or out of range as before, 1 to 3 let macOS replace the test join\n");
    return 0;
}
