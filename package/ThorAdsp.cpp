// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor audio DSP survey (T62; boot argument thor-adsp, default 0). thor-battery-adsp-design.md section 5, stage 0.
//   thor-adsp=1   once, at uptime thor-adsp-at (default 120 s): compare the DSP's two carve-outs with the kernel's memory (two kernel tables),
//                 map SMEM 0x81d00000, the AOSS message RAM 0xc300000 and the apps RSC DRV 2 page 0x17a20000 read-only, read the shared
//                 items, the DSP's slave-kernel word, five mailbox words and the RSC id, and unmap them.
//   other values  refused with a reason ([thor adsp] x row and the message log). Starting the DSP is not approved.
//   A build with THOR_ADSP_START defined (never the default) also takes thor-adsp=2: the same survey, then, only if it found the
//   carve-outs clean and SMEM item 443 absent, the DSP start (AdspProbe.cpp thor_adsp_bringup); thor-batt=1 adds the read-only battery client, thor-batt=2 also tells macOS.
// Any non-zero thor-adsp makes AdspProbe.cpp and BatteryProbe.cpp ignore adsp=, s9adsp= and battery=.
// The DSP cannot be started from here or from AdspProbe.cpp on Thor: THOR_ADSP_LOCK there compiles the secure calls and every start step
// out. Every mapping in this file is kIOMapReadOnly and every device access is a 32-bit load (win32 and QcomSmem.c / QcomSmp2p.c's
// readers). No SMEM lock or allocation, no doorbell, no mailbox write, no RPMh vote, no SPMI, no secure call, no pin access (TLMM 17 is
// taken from words ThorInputProbe.cpp or ThorKeys.cpp already read). Gate: tools/thor-adsp-lock.py.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "ThorAdsp.h"
#include "ThorInputBoard.h"
#include "ThorKeys.h"

extern "C" {
volatile uint32_t native_thor_adsp[TA_WORDS];   // TA_* ([thor adsp] rows, BootLog.c)
extern unsigned long gPhysBase, gPhysSize;
bool arm_vm_outside_range(unsigned int index, uint64_t *base, uint64_t *end) __attribute__((weak_import));
extern volatile uint32_t native_thor_input_keys[THOR_IN_KEYS_WORDS] __attribute__((weak_import));   // ThorInputProbe.cpp
extern volatile uint32_t native_thor_keys[THOR_KEYS_WORDS] __attribute__((weak_import));            // ThorKeys.cpp
int thor_adsp_claims(void);
int thor_adsp_probe(void);
void thor_adsp_refuse(unsigned kind, uint32_t value);
}

#ifdef THOR_ADSP_START
#define THOR_ADSP_POLICY thor_adsp_policy_start
#else
#define THOR_ADSP_POLICY thor_adsp_policy
#endif

#ifdef THOR_ADSP_START
extern "C" void thor_adsp_bringup(int batt);   // AdspProbe.cpp
#endif

namespace {
volatile uint32_t *const k = native_thor_adsp;

struct Win {IOMemoryMap *map; volatile uint8_t *va;};
// Inlined at each call, so that the object shows every window with its constant address and options (thor-adsp-lock.py 3c-3e).
__attribute__((always_inline)) inline bool mapRead(Win &w, uint64_t phys, uint32_t bytes) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, bytes);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmap(Win &w) {if (w.map) w.map->release(); w.map = nullptr; w.va = nullptr;}
uint32_t win32(const Win &w, uint32_t off) {return *reinterpret_cast<const volatile uint32_t *>(w.va + off);}
uint32_t uptimeS() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000000ull);}
int run(unsigned index, uint64_t *base, uint64_t *end) {return arm_vm_outside_range(index, base, end) ? 1 : 0;}

uint64_t level() {
    uint64_t value = 0;   // 64 bits: a longer number or a text is not cut down to 1
    return PE_parse_boot_argn("thor-adsp", &value, sizeof value) ? value : 0u;
}

#ifdef THOR_ADSP_START
int gBatt;   // thor-batt next to thor-adsp=2: THOR_BATT_OFF, _READ or _PUBLISH
// thor-batt= is read whatever thor-adsp says: a refused value is counted and logged.
void battArgument(uint64_t value) {
    uint64_t batt = 0;
    if (!PE_parse_boot_argn("thor-batt", &batt, sizeof batt)) batt = 0;
    const int policy = thor_batt_policy(value, batt);
    gBatt = policy == THOR_BATT_REFUSED ? THOR_BATT_OFF : policy;
    if (policy != THOR_BATT_REFUSED) return;
    thor_adsp_refuse(THOR_ADSP_KIND_ARG, THOR_ADSP_R_BATT);
    IOLog("[thor adsp] thor-batt=%llu refused: only 1 and 2 are allowed, and only with thor-adsp=2\n", static_cast<unsigned long long>(batt));
}
#endif

void surveyThread(void *arg, wait_result_t) {
    const uint32_t at = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    thread_set_thread_name(current_thread(), "thor-adsp");
    while (uptimeS() < at) IOSleep(1000);
    k[TA_UP] = uptimeS();
    uint32_t runs = 0;
    k[TA_MEM] = thor_adsp_mem_check(gPhysBase, gPhysSize, THOR_ADSP_SIZE, arm_vm_outside_range ? run : nullptr, &runs);
    k[TA_RUNS] = runs;
    char source = '-';
    const bool polling = &native_thor_input_keys && native_thor_input_keys[TIK_STATE] == 1u && native_thor_input_keys[TIK_POLLS];
    const bool taken = &native_thor_keys && native_thor_keys[TK_LID_T];
    k[TA_LID] = static_cast<uint32_t>(thor_adsp_lid(polling, polling ? native_thor_input_keys[TIK_LID_LEVEL] : 0u, taken,
                                                    taken ? native_thor_keys[TK_T17_IO] : 0u, &source));
    k[TA_LID_SRC] = static_cast<uint32_t>(source);
    Win smem = {}, aoss = {}, rsc = {};
    const bool ok = mapRead(smem, THOR_ADSP_SMEM_PHYS, THOR_ADSP_SMEM_BYTES) && mapRead(aoss, THOR_ADSP_AOSS_PHYS, THOR_ADSP_AOSS_BYTES) &&
                    mapRead(rsc, THOR_ADSP_RSC_PHYS, THOR_ADSP_RSC_BYTES);
    if (ok) {
        const QcomSmem region = {smem.va, THOR_ADSP_SMEM_BYTES};
        thor_adsp_view v = {};
        thor_adsp_survey_smem(&region, &v);
        k[TA_SLAVE] = v.slave;
        k[TA_ITEMS] = v.items;
        k[TA_QMP] = thor_adsp_qmp_bits(win32(aoss, 0), win32(aoss, 0xc), win32(aoss, 0x24), win32(aoss, 0x14), win32(aoss, 0x2c));
        k[TA_RSC] = win32(rsc, 0);
    }
    unmap(smem); unmap(aoss); unmap(rsc);
    __atomic_store_n(&k[TA_STATE], ok ? 2u : ~0u, __ATOMIC_RELEASE);
#ifdef THOR_ADSP_START
    if (k[TA_LEVEL] == 2u) thor_adsp_bringup(gBatt);
#endif
}
}  // namespace

// Non-zero when thor-adsp is set, whatever its value: adsp=, s9adsp= and battery= are then ignored.
extern "C" int thor_adsp_claims(void) {return level() != 0u;}

// Counts what the Thor build refused, for the x row.
extern "C" void thor_adsp_refuse(unsigned kind, uint32_t value) {
    if (kind == THOR_ADSP_KIND_ARG) __atomic_fetch_or(&k[TA_ARGS], value, __ATOMIC_RELAXED);
    else if (kind == THOR_ADSP_KIND_SEND) {__atomic_fetch_add(&k[TA_SENDS], 1u, __ATOMIC_RELAXED); k[TA_SEND_OP] = value;}
    else __atomic_fetch_add(&k[TA_SCMS], 1u, __ATOMIC_RELAXED);
}

// Called first by sheng_adsp_probe. Returns thor_adsp_claims().
extern "C" int thor_adsp_probe(void) {
    const uint64_t value = level();
    const int policy = THOR_ADSP_POLICY(value);
#ifdef THOR_ADSP_START
    if (!k[TA_STATE]) battArgument(value);
#endif
    if (policy == THOR_ADSP_OFF) return 0;
    if (k[TA_STATE]) return 1;   // once
    k[TA_LEVEL] = value > 0xffffffffull ? 0xffffffffu : static_cast<uint32_t>(value);
    k[TA_SLAVE] = THOR_ADSP_NO_ENTRY;   // not looked at yet: never the "443 is absent" value
    k[TA_LID] = ~0u;
    if (policy == THOR_ADSP_REFUSED) {
        k[TA_STATE] = static_cast<uint32_t>(-20);
        thor_adsp_refuse(THOR_ADSP_KIND_ARG, THOR_ADSP_R_LEVEL);
        IOLog("[thor adsp] thor-adsp=%llu refused: only 1 (read-only survey) is allowed, starting the ADSP is not approved\n",
              static_cast<unsigned long long>(value));
        return 1;
    }
    uint64_t at = 0;
    const int present = PE_parse_boot_argn("thor-adsp-at", &at, sizeof at) ? 1 : 0;
    k[TA_STATE] = 1;
    thread_t thread = nullptr;
    void *arg = reinterpret_cast<void *>(static_cast<uintptr_t>(thor_adsp_at(present, at)));
    if (kernel_thread_start(surveyThread, arg, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else k[TA_STATE] = static_cast<uint32_t>(-7);
    return 1;
}
