// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
enum {
  kPEHaltCPU, kPERestartCPU, kPEHangCPU, kPEUPSDelayHaltCPU,
  kPEPanicRestartCPU, kPEPanicSync, kPEPagingOff, kPEPanicBegin,
  kPEPanicEnd, kPEPanicRestartCPUNoCallouts, kPEPanicDiagnosticsDone,
  kPEPanicDiagnosticsInProgress
};
#include "../BootPower.h"
static unsigned calls;
static uint32_t last;
static int invoke(uint32_t fid) { ++calls; last = fid; return -7; }
static unsigned char marks[8];
static unsigned nmarks;
static void mark(uint8_t m) { if (nmarks < sizeof marks) marks[nmarks] = m; ++nmarks; }
static int seq(const unsigned char *want, unsigned n) {
  if (nmarks != n) return 0;
  for (unsigned i = 0; i < n; ++i) if (marks[i] != want[i]) return 0;
  return 1;
}
int main(void) {
  const unsigned off[] = {kPEHaltCPU, kPEUPSDelayHaltCPU};
  const unsigned reset[] = {kPERestartCPU, kPEPanicRestartCPU, kPEPanicRestartCPUNoCallouts};
  for (unsigned i = 0; i < sizeof off / sizeof off[0]; ++i) {
    unsigned before = calls;
    assert(boot_power_dispatch(off[i], 0, 1, invoke) == -1 && calls == before);
    assert(boot_power_dispatch(off[i], 1, 0, invoke) == -7 && calls == before + 1);
    assert(last == 0x84000008u);
  }
  for (unsigned i = 0; i < sizeof reset / sizeof reset[0]; ++i) {
    unsigned before = calls;
    assert(boot_power_dispatch(reset[i], 1, 0, invoke) == -1 && calls == before);
    assert(boot_power_dispatch(reset[i], 0, 1, invoke) == -7 && calls == before + 1);
    assert(last == 0x84000009u);
  }
  const unsigned notifications[] = {kPEPanicSync, kPEPagingOff, kPEPanicBegin, kPEPanicEnd,
                                    kPEPanicDiagnosticsDone, kPEPanicDiagnosticsInProgress};
  unsigned before = calls;
  for (unsigned i = 0; i < sizeof notifications / sizeof notifications[0]; ++i)
    assert(boot_power_dispatch(notifications[i], 1, 1, invoke) == 0);
  assert(boot_power_dispatch(kPEHangCPU, 1, 1, invoke) == -1);
  assert(boot_power_dispatch(999, 1, 1, invoke) == -1 && calls == before);
  /* power3a: the marks around the dispatch */
  assert(BootHaltRecMagic == 0x00483262u);
  const unsigned char halt_ok[] = {0xC0, 0xC2, 0xC4}, reset_ok[] = {0xC1, 0xC3, 0xC4};
  const unsigned char halt_na[] = {0xC0, 0xC5}, reset_na[] = {0xC1, 0xC5};
  for (unsigned i = 0; i < sizeof off / sizeof off[0]; ++i) {
    nmarks = 0; before = calls;
    assert(boot_power_marked(off[i], 1, 0, invoke, mark) == -7 && calls == before + 1 && last == 0x84000008u && seq(halt_ok, 3));
    nmarks = 0; before = calls;
    assert(boot_power_marked(off[i], 0, 1, invoke, mark) == -1 && calls == before && seq(halt_na, 2));
  }
  nmarks = 0; before = calls;
  assert(boot_power_marked(kPERestartCPU, 0, 1, invoke, mark) == -7 && calls == before + 1 && last == 0x84000009u && seq(reset_ok, 3));
  nmarks = 0; before = calls;
  assert(boot_power_marked(kPERestartCPU, 1, 0, invoke, mark) == -1 && calls == before && seq(reset_na, 2));
  const unsigned unmarked[] = {kPEPanicRestartCPU, kPEPanicRestartCPUNoCallouts, kPEHangCPU, kPEPanicSync, kPEPagingOff,
                               kPEPanicBegin, kPEPanicEnd, kPEPanicDiagnosticsDone, kPEPanicDiagnosticsInProgress, 999};
  for (unsigned i = 0; i < sizeof unmarked / sizeof unmarked[0]; ++i) {
    nmarks = 0;
    assert(boot_power_marked(unmarked[i], 1, 1, invoke, mark) == boot_power_dispatch(unmarked[i], 1, 1, invoke) && nmarks == 0);
  }
  nmarks = 0; before = calls;
  assert(boot_power_marked(kPEHaltCPU, 1, 1, invoke, NULL) == -7 && calls == before + 1 && nmarks == 0);
  puts("PASS: platform power dispatch, unsupported calls and notification isolation; power3a marks C0..C5");
}
