// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor screenshots (thor-shot=1, default off): the read-only, root-only sysctls kern.thor_shot_top and kern.thor_shot_bottom hand out the
// memory the two screens show. Layout, errors and what each picture is: ThorShot.h.
//
// Memory reads only: no register, cache maintenance, SPMI or mapping call, no lock of the display path, nothing stored outside this file's own
// record, the bounce buffer and the reader's buffer (gate5: tools/thor-shot-no-access.py). Direct scanout is off on Thor (the driver refuses it
// while sheng-fb-rotate is set), so the boot framebuffer is what the top panel shows.
//
// thor_shot_tick runs on the boot log's thread, once a round, next to thor_telemetry_tick. Its first call reads the boot argument; with any
// value but 1 nothing is allocated or registered, then or later. XNU takes the bare word "thor-shot" for 1.
//
// XNU neither wires nor bounds a reader's buffer (bsd/kern/kern_newsysctl.c: sysctl_old_user is one copyout per SYSCTL_OUT), so a picture of
// 8.3 MB goes out in one read through a 32 KiB bounce buffer. EAGAIN must not be returned: userland_sysctl would call the handler again forever.
#ifndef THOR_SHOT_HOST   // ThorShotTests.cpp brings its own
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#endif
#include "ThorShot.h"
#include "ThorSecond.h"

extern "C" {
void thor_shot_tick(void);
#ifndef SHOT_WEAK
#define SHOT_WEAK __attribute__((weak_import))
#endif
extern volatile uint32_t native_legacy_stage SHOT_WEAK;                                                  // LegacyDisplayProbe.cpp
extern volatile uint64_t native_legacy_gop_virtual SHOT_WEAK, native_legacy_gop_bytes SHOT_WEAK, native_legacy_copy_n SHOT_WEAK;
extern volatile uint32_t native_legacy_gop_width SHOT_WEAK, native_legacy_gop_height SHOT_WEAK;
extern struct thor_second_rec *volatile native_thor_second SHOT_WEAK;                                    // ThorSecond.cpp
}

namespace {
// Strings in __DATA_CONST, as ThorSecond.cpp TS_STR (the kernel's __cstring has little room before the next retained segment).
#ifndef SHOT_STR
#define SHOT_STR(lit) ({static const char s_[] __attribute__((section("__DATA_CONST,__const"))) = lit; s_;})
#endif
struct State {
    sysctl_oid oid[2];      // THOR_SHOT_TOP, THOR_SHOT_BOTTOM
    uint32_t rotation;      // sheng-fb-rotate
    uint32_t busy;          // a read is running
};
State *gState;              // null: off
bool gAsked;

uint64_t uptimeMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000u;}

// Stage 10: the top display has started and stays. A display that failed to start has released its mapping, and the GOP words keep the old
// address.
bool findTop(const State &state, thor_shot_source &s) {
    if (!&native_legacy_stage || !&native_legacy_gop_virtual || !&native_legacy_gop_bytes || !&native_legacy_copy_n || !&native_legacy_gop_width ||
        !&native_legacy_gop_height) return false;
    if (__atomic_load_n(&native_legacy_stage, __ATOMIC_ACQUIRE) != 10u) return false;
    s.va = native_legacy_gop_virtual; s.bytes = native_legacy_gop_bytes; s.count = native_legacy_copy_n;
    thor_shot_top_shape(&s, native_legacy_gop_width, native_legacy_gop_height, state.rotation);
    return true;
}
// State 2: the second display runs, and its buffer is kept until reboot (ThorSecond.cpp).
bool findBottom(thor_shot_source &s) {
    const thor_second_rec *rec = &native_thor_second ? __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE) : nullptr;
    if (!rec || __atomic_load_n(&rec->k[TS_STATE], __ATOMIC_ACQUIRE) != 2u) return false;
    s.va = __atomic_load_n(&rec->buf_va, __ATOMIC_ACQUIRE); s.bytes = rec->buf_bytes; s.count = rec->k[TS_COPIES];
    s.width = THOR_SECOND_WIDTH; s.height = THOR_SECOND_HEIGHT; s.stride = rec->buf_stride; s.flags = THOR_SHOT_F_BEFORE_TURN;
    return true;
}

int copyRows(struct sysctl_req *req, const thor_shot_source &s) {
    uint64_t *bounce = static_cast<uint64_t *>(IOMallocData(THOR_SHOT_CHUNK));
    if (!bounce) return ENOBUFS;
    const uint64_t total = thor_shot_data_bytes(&s);
    int error = 0;
    for (uint64_t at = 0; at < total && !error;) {
        const uint32_t n = total - at < THOR_SHOT_CHUNK ? static_cast<uint32_t>(total - at) : THOR_SHOT_CHUNK;
        thor_shot_load(bounce, reinterpret_cast<const volatile uint64_t *>(static_cast<uintptr_t>(s.va + at)), n);
        error = SYSCTL_OUT(req, bounce, n);
        at += n;
    }
    IOFreeData(bounce, THOR_SHOT_CHUNK);
    return error;
}

int shotSysctl(struct sysctl_oid *, void *, int screen, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    if (kauth_cred_getuid(kauth_cred_get()) != 0) return EPERM;
    State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!state) return ENOENT;
    thor_shot_source s = {};
    s.screen = static_cast<uint32_t>(screen);
    if (!(screen == THOR_SHOT_TOP ? findTop(*state, s) : findBottom(s)) || !thor_shot_source_ok(&s)) return ENXIO;
    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, thor_shot_total(&s));   // the size only
    if (req->oldlen < req->oldidx || req->oldlen - req->oldidx < thor_shot_total(&s)) return ENOMEM;
    if (__atomic_exchange_n(&state->busy, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
    thor_shot_header h;
    thor_shot_fill(&h, &s, uptimeMs());
    int error = SYSCTL_OUT(req, &h, sizeof h);
    if (!error) error = copyRows(req, s);
    __atomic_store_n(&state->busy, 0u, __ATOMIC_RELEASE);
    return error;
}
}  // namespace

extern "C" void thor_shot_tick(void) {
    if (gAsked) return;
    gAsked = true;
    uint64_t on = 0;
    if (!PE_parse_boot_argn("thor-shot", &on, sizeof on) || on != 1u) return;
    State *state = static_cast<State *>(IOMallocZero(sizeof(State)));
    if (!state) return;
    uint32_t rotate = 0;
    PE_parse_boot_argn("sheng-fb-rotate", &rotate, sizeof rotate);
    state->rotation = thor_shot_rotation(rotate);
    sysctl_oid *o = state->oid;
    o[THOR_SHOT_TOP].oid_name = SHOT_STR("thor_shot_top"); o[THOR_SHOT_TOP].oid_descr = SHOT_STR("AYN Thor top screen picture, struct thor_shot_header and rows (root, read only)");
    o[THOR_SHOT_BOTTOM].oid_name = SHOT_STR("thor_shot_bottom"); o[THOR_SHOT_BOTTOM].oid_descr = SHOT_STR("AYN Thor bottom screen picture before its final turn (root, read only)");
    for (int i = 0; i < 2; ++i) {
        // As ThorTelemetry.cpp: CTLFLAG_OID2 with oid_descr and oid_version (arm64 panics without them). CTLFLAG_MASKED: "sysctl -a" skips it.
        o[i].oid_parent = &sysctl__kern_children; o[i].oid_number = OID_AUTO; o[i].oid_arg2 = i;
        o[i].oid_kind = static_cast<int>(CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_MASKED | CTLFLAG_OID2);
        o[i].oid_handler = shotSysctl; o[i].oid_fmt = SHOT_STR("S,thor_shot_header"); o[i].oid_version = SYSCTL_OID_VERSION;
    }
    __atomic_store_n(&gState, state, __ATOMIC_RELEASE);
    for (int i = 0; i < 2; ++i) sysctl_register_oid(&o[i]);
}
