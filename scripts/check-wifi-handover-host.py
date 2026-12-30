#!/usr/bin/env python3
"""Host test of the hand-over from the unattended join to macOS (package/tests/wifi_handover_host.cpp, functions from WifiNet.cpp)."""
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'
source = (PACKAGE / 'WifiNet.cpp').read_text()


def function(head):
    found = re.findall(r'^' + re.escape(head) + r' \{\n.*?^\}\n', source, re.S | re.M)
    assert len(found) == 1, head
    return found[0]


join = source[source.index('    case kAssociate: {'):source.index('    case kDisassociate:')]
order = [join.index(x) for x in ('sheng_wifi_join_allowed()', 'if (!gPower) return ENETDOWN;', 'hand_over_join();', 'drain_disconnect()', 'nw_wifi_connect(')]
assert order == sorted(order), 'kAssociate order'
assert source.count('if (gUserJoin && !gKeepJoin) {') == 1, 'autoJoin'
prelude = r"""
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "line %d: %s (wfix %d)\n", __LINE__, #x, gArg); exit(1);}} while (0)
enum {NW_STA_IDLE, NW_STA_AUTH = 3, NW_STA_UP = 6}; enum {kAssocFailed = 1};
struct nw_wifi_status {int state;};
int gArg, gState, gAssocResult; unsigned gLeft; bool gKeepJoin, gUserJoin, gLinkSuppressed, gJoinPending;
void log(int, const char *, ...) {}
bool PE_parse_boot_argn(const char *n, void *v, size_t s) {if (strcmp(n, "wfix") || gArg < 0) return false; memcpy(v, &gArg, s); return true;}
void nw_wifi_disconnect() {++gLeft; gState = NW_STA_IDLE;}
void nw_wifi_status_get(nw_wifi_status *s) {s->state = gState;}
int nw_wifi_teardown_pending() {return 0;}
void sheng_wifi_wake() {} void IOSleep(unsigned) {} void post_link_down(bool, int) {} void post_association_result() {}
"""
body = ''.join(function(h) for h in ('void disconnect_user()', 'int wait_teardown()', 'void hand_over_join()', 'int drain_disconnect()'))
with tempfile.TemporaryDirectory() as tmp:
    cpp, exe = Path(tmp) / 't.cpp', Path(tmp) / 't'
    cpp.write_text(prelude + body + (PACKAGE / 'tests/wifi_handover_host.cpp').read_text())
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-g', '-fsanitize=address,undefined', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: wifi handover host test')
