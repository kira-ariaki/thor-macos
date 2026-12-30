// SPDX-License-Identifier: MIT
#ifndef SHENG_BOOT_POWER_H
#define SHENG_BOOT_POWER_H
#include <stdint.h>

enum { BootPowerOff = 0x84000008u, BootPowerReset = 0x84000009u };

/* Notifications must not issue a firmware transition. The platform calls this
 * only after XNU has synchronized filesystems and completed driver shutdown. */
static int boot_power_dispatch(unsigned type, int off_available, int reset_available,
                               int (*invoke)(uint32_t)) {
  switch (type) {
    case kPEHaltCPU:
    case kPEUPSDelayHaltCPU:
      return off_available ? invoke(BootPowerOff) : -1;
    case kPERestartCPU:
    case kPEPanicRestartCPU:
    case kPEPanicRestartCPUNoCallouts:
      return reset_available ? invoke(BootPowerReset) : -1;
    case kPEPanicSync:
    case kPEPagingOff:
    case kPEPanicBegin:
    case kPEPanicEnd:
    case kPEPanicDiagnosticsDone:
    case kPEPanicDiagnosticsInProgress:
      return 0;
    default:
      return -1;
  }
}

/* power3a (B4b115): the halt / restart marks. SDAM record 0x7F70..73 = 62 32 48 00 (BootHaltRecMagic, written by NativeUfs.cpp
 * s9u_halt_mark), 0x7F74 = the newest mark: C0 halt request, C1 restart request, C2 SYSTEM_OFF next, C3 SYSTEM_RESET next, C4 the
 * PSCI call returned, C5 the call is not available (PSCI FEATURES < 0: nothing issued). Panic types and notifications are not marked:
 * bs51 (sheng_panic_sdam) owns the panic record. */
enum { BootHaltRecMagic = 0x00483262u };
enum { BootMarkHalt = 0xC0, BootMarkRestart = 0xC1, BootMarkOffNext = 0xC2, BootMarkResetNext = 0xC3, BootMarkReturned = 0xC4,
       BootMarkUnavailable = 0xC5 };
static int boot_power_marked(unsigned type, int off_available, int reset_available, int (*invoke)(uint32_t),
                             void (*mark)(uint8_t)) {
  const int halt = type == kPEHaltCPU || type == kPEUPSDelayHaltCPU;
  const int marked = mark && (halt || type == kPERestartCPU);
  if (marked) {   /* one boot_power_dispatch call site: the PSCI call is not duplicated by inlining */
    mark(halt ? BootMarkHalt : BootMarkRestart);
    if (!(halt ? off_available : reset_available)) {
      mark(BootMarkUnavailable);
      return -1;
    }
    mark(halt ? BootMarkOffNext : BootMarkResetNext);
  }
  const int status = boot_power_dispatch(type, off_available, reset_available, invoke);
  if (marked) mark(BootMarkReturned);
  return status;
}
#endif
