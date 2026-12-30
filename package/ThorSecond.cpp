// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor second display instance, round T49 / B7a (boot argument legacy-second=1; default 0: thor_second_probe returns before
// anything, no row). Decision, record and rows: ThorSecond.h (host-tested by ThorSecondTests.cpp).
// Called once from LegacyDisplayProbe.cpp right after the top display reached stage 10, on the boot thread, before launchd starts
// WindowServer:
//   1. thor_second_decide: refuse (logged) with thor-bdisp set, or unless the top display is up with offline-legacy-phase=4 and
//      offline-legacy-register=1.
//   2. IOBufferMemoryDescriptor of THOR_SECOND_BYTES ordinary kernel memory (pageable = no, not physically contiguous, no device memory).
//   3. A second NativeLegacyDisplay (native_legacy_display_allocate), init, native_legacy_display_set_secondary (buffer, 1240 x 1080,
//      stride THOR_SECOND_STRIDE).
//   4. Its own IOService nub "NativeBottomFramebuffer" (no device memory; dot-pitch, width, height, stride properties) on the resources,
//      named gop-display1 in the device-tree plane under /arm-io with device_type ext-display-subsystem: IOMobileFramebuffer.framework
//      counts /arm-io children of type display-subsystem / ext-display-subsystem at runtime (iomfb_populate_all_display_infos), so it
//      expects two services and waits for this one (at most 30 s). The node exists only in this boot's live registry and only when
//      legacy-second=1 set it up: no ADT or DarwinBoot change.
//   5. probe / attach / start. The display publishes external = true before registerService (NativeLegacyDisplay registerSecond).
// The second display's events (start, registration, swaps, copies, the buffer hash, clients, PM) arrive in
// native_legacy_second_observed. Nothing here maps or touches a device: no display controller, DSI, panel power, PMIC/SPMI, regulator,
// GCC, RPMh, TLMM, SMMU (gate5: thor-second-no-write.py).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <string.h>
#include "ThorSecond.h"

extern "C" {
// The record (ThorSecond.h struct thor_second_rec: TS_* words, client name, second object): IOMallocZero'd on the first run with
// legacy-second set, published with a release store and never freed. The only static of this file (see ThorSecond.h on __DATA room).
struct thor_second_rec *volatile native_thor_second;
void thor_second_probe(uint32_t top_stage);
void native_legacy_second_observed(unsigned event, uint64_t a, uint64_t b);
IOService *native_legacy_display_allocate(void);
void thor_bmem_b7_notify(void);   // T56: ThorBmem.cpp (the same board image), the blit thread's copy wake-up (round B7b); no-op until B7 starts
bool native_legacy_display_set_secondary(IOService *display, IOMemoryDescriptor *memory, uint32_t width, uint32_t height, uint32_t stride);
void proc_selfname(char *buf, int size);
// osfmk/kern/thread.h declares it under MACH_KERNEL_PRIVATE only (BootLog.c, an osfmk-flag C file, calls it); the kernel exports it to the
// prelinked board objects. kernel_thread_start runs a thread at BASEPRI_KERNEL (81), above WindowServer: T52 threads ask for less.
kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority, thread_t *new_thread);
int proc_selfpid(void);
}

namespace {
uint32_t nowMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return static_cast<uint32_t>(ns / 1000000u);}
// T52: seconds of the architectural counter (the round deadline thor-b6-undo-at counts these, as ThorBdsi.cpp's B6 does).
uint32_t cntSeconds() {
    uint64_t v, f;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(v));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f ? static_cast<uint32_t>(v / f) : 0u;
}
// T52: the statistics of the second display's buffer as it is now (reads only: the IOBufferMemoryDescriptor's kernel view).
bool frameStats(thor_second_rec *rec, uint32_t n, uint32_t *e) {
    const uint64_t va = rec->buf_va;
    uint64_t t0 = 0, t1 = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &t0);
    e[TSF_N] = n; e[TSF_T] = static_cast<uint32_t>(t0 / 1000000u);
    const bool ok = va && thor_second_f_stats(reinterpret_cast<const volatile uint32_t *>(static_cast<uintptr_t>(va)), rec->buf_bytes,
                                              rec->buf_stride, THOR_SECOND_WIDTH, THOR_SECOND_HEIGHT, e);
    absolutetime_to_nanoseconds(mach_absolute_time(), &t1);
    e[TSF_US] = static_cast<uint32_t>((t1 - t0) / 1000u);
    return ok;
}
// T52: the L entry: at the round deadline, the buffer's statistics with the copy count unchanged across the pass (the last copy before
// the deadline), at most THOR_SECOND_F_TRIES passes. A kernel thread of its own: never on the display's work loop.
void lastThread(void *param, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-second-last");
    thor_second_rec *rec = static_cast<thor_second_rec *>(param);
    const uint32_t deadline = rec->q[TSQ_DEADLINE];
    while (cntSeconds() < deadline) IOSleep(250);
    uint32_t e[THOR_SECOND_F_WORDS] = {}, tries = 0;
    bool steady = false;
    while (!steady && tries < THOR_SECOND_F_TRIES) {
        ++tries;
        const uint32_t n0 = rec->k[TS_COPIES];
        if (!n0) break;
        frameStats(rec, n0, e);
        steady = rec->k[TS_COPIES] == n0;
    }
    if (e[TSF_N]) thor_second_f_put(&rec->f[THOR_SECOND_F_LAST][0], e);
    rec->q[TSQ_LASTN] = steady ? tries : (0x80u | tries);
}
void fail(volatile uint32_t *k, int step) {k[TS_STATE] = static_cast<uint32_t>(THOR_SECOND_STEP_FAIL(step)); IOLog("thor-second: setup failed at step %d\n", step);}
bool setData(IORegistryEntry *e, const char *key, const void *bytes, unsigned len) {
    OSData *d = OSData::withBytes(bytes, len);
    const bool ok = d && e->setProperty(key, d);
    OSSafeReleaseNULL(d);
    return ok;
}
// Strings in __DATA_CONST, as BootLog.c BL_FMT (the kernel's __cstring has little room before the next retained segment).
#define TS_STR(lit) ({static const char s_[] __attribute__((section("__DATA_CONST,__const"))) = lit; s_;})
// ---- T74: two sysctls (T75: two more), registered once the second display runs. Memory only.
// kern.thor_fence_ms (read: all, write: root, no CTLFLAG_ANYBODY): the longest wait for the GPU's fence before a copy, 1..250 ms; every other
// value or size is EINVAL. The next swap that starts to wait takes it. Starts as legacy-second-fence-ms.
int fenceMsSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    thor_second_rec *rec = __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE);
    if (!rec) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int ms = static_cast<int>(thor_second_lim_us(rec->sy) / 1000u);
    const int error = sysctl_handle_int(oidp, &ms, 0, req);
    if (error || !req->newptr) return error;
    return thor_second_lim_set(rec->sy, ms) ? 0 : EINVAL;
}
// T75: kern.thor_settle_ms (0..80) and kern.thor_recheck (0, 1), both 0 at the start; read: all, write: root. word: TSY_SETTLE or TSY_RECHECK
// (oid_arg2). The next swap that arrives takes the settle time, the next copy the recheck.
int switchSysctl(struct sysctl_oid *oidp, void *, int word, struct sysctl_req *req) {
    thor_second_rec *rec = __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE);
    if (!rec) return ENOENT;
    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;
    int value = static_cast<int>(thor_second_switch(rec->sy, static_cast<unsigned>(word)));
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    return thor_second_switch_set(rec->sy, static_cast<unsigned>(word), value) ? 0 : EINVAL;
}
// kern.thor_second (read only): one line, THOR_SECOND_LIVE_FMT.
int liveSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    thor_second_rec *rec = __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE);
    if (!rec) return ENOENT;
    uint32_t v[THOR_SECOND_LIVE_WORDS];
    thor_second_live(rec, nowMs(), v);
    char row[THOR_SECOND_LIVE_CAP];
#define TS_LIVE_ARGS v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15], v[16], v[17], v[18], v[19], v[20], v[21], \
                     v[22], v[23], v[24], v[25], v[26], v[27], v[28], v[29], v[30], v[31], v[32], v[33], v[34], v[35]
    (void)sizeof(snprintf(row, sizeof row, THOR_SECOND_LIVE_FMT, TS_LIVE_ARGS));   // -Wformat on the literal, no code
    const int n = snprintf(row, sizeof row, TS_STR(THOR_SECOND_LIVE_FMT), TS_LIVE_ARGS);
    return n > 0 && n < static_cast<int>(sizeof row) ? SYSCTL_OUT(req, row, static_cast<size_t>(n) + 1u) : EIO;
}
// The four objects are on the heap (one static in this file, see above) and never freed. CTLFLAG_OID2 with oid_descr and oid_version: arm64
// panics without them (ShengBattery.cpp).
__attribute__((noinline)) void registerSysctls(thor_second_rec *rec) {
    if (!thor_second_lim_us(rec->sy)) return;   // no fence timer: nothing waits
    sysctl_oid *o = static_cast<sysctl_oid *>(IOMallocZero(4 * sizeof(sysctl_oid)));
    if (!o) return;
    o[0].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[0].oid_name = TS_STR("thor_fence_ms"); o[0].oid_handler = fenceMsSysctl; o[0].oid_fmt = TS_STR("I");
    o[0].oid_descr = TS_STR("AYN Thor bottom display: longest wait for the GPU before a copy, 1..250 ms");
    o[1].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[1].oid_name = TS_STR("thor_second"); o[1].oid_handler = liveSysctl; o[1].oid_fmt = TS_STR("A");
    o[1].oid_descr = TS_STR("AYN Thor bottom display: frame counters since boot (read only)");
    o[2].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[2].oid_name = TS_STR("thor_settle_ms"); o[2].oid_handler = switchSysctl; o[2].oid_arg2 = TSY_SETTLE; o[2].oid_fmt = TS_STR("I");
    o[2].oid_descr = TS_STR("AYN Thor bottom display test: wait after a swap before its GPU fence is taken, 0..80 ms");
    o[3].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    o[3].oid_name = TS_STR("thor_recheck"); o[3].oid_handler = switchSysctl; o[3].oid_arg2 = TSY_RECHECK; o[3].oid_fmt = TS_STR("I");
    o[3].oid_descr = TS_STR("AYN Thor bottom display test: look at a copied frame again after 30 ms, 0 or 1");
    for (unsigned i = 0; i < 4u; ++i) {
        o[i].oid_parent = &sysctl__kern_children; o[i].oid_number = OID_AUTO; o[i].oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&o[i]);
    }
}
// ---- T74 end
}  // namespace

extern "C" void native_legacy_second_observed(unsigned event, uint64_t a, uint64_t b) {
    thor_second_rec *rec = __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE);
    if (!rec) return;
    if (event >= THOR_SECOND_EV_GATE && event <= THOR_SECOND_EV_RECHECK) {   // T63, T74, T75
        thor_second_sync_event(rec->sy, event, a, b);
        return;
    }
    if (event == THOR_SECOND_EV_RAW) {       // T52: raw source words of one row, a = their address on the display's stack (copied here)
        thor_second_raw(rec->q, &rec->raw[0][0], reinterpret_cast<const uint32_t *>(static_cast<uintptr_t>(a)));
        return;
    }
    if (event == THOR_SECOND_EV_REQUEST) {   // T54: a non-full request and its plan, a = its words on the display's stack (copied here)
        thor_second_request(&rec->rq[0][0], &rec->rq_n, reinterpret_cast<const uint32_t *>(static_cast<uintptr_t>(a)));
        return;
    }
    if (event == THOR_SECOND_EV_DAMAGE) {    // T54: the rectangle the coming copy changed; filed at its copy event below
        rec->dmg_next = thor_second_dmg_clip(a) ? thor_second_dmg_clip(a) : THOR_SECOND_DMG_FULL;
        thor_second_load_event(rec->ld, &rec->ld_px, &rec->ld_us, event, a, b);
        return;
    }
    if (event == THOR_SECOND_EV_LOAD) {
        thor_second_load_event(rec->ld, &rec->ld_px, &rec->ld_us, event, a, b);
        return;
    }
    if (event == THOR_SECOND_EV_COPY) {      // T54: copy n's damage into the ring before the count says n (the blit reads n acquire)
        const uint32_t next = rec->k[TS_COPIES] + 1u;
        rec->dmg[next % THOR_SECOND_DMG] = rec->dmg_next ? rec->dmg_next : THOR_SECOND_DMG_FULL;   // none sent: blank fill, the whole display
        rec->dmg_next = 0;
        __atomic_thread_fence(__ATOMIC_RELEASE);
    }
    if (event == THOR_SECOND_EV_VALIDATE || event == THOR_SECOND_EV_COPY) thor_second_load_event(rec->ld, &rec->ld_px, &rec->ld_us, event, a, b);
    if (event == THOR_SECOND_EV_VALIDATE || event == THOR_SECOND_EV_RETIRE || event == THOR_SECOND_EV_DEFER) {   // T56: the pacing words
        uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        thor_second_pace_event(rec->pace, &rec->pace_last, event, a, b, ns / 1000u);
        if (event == THOR_SECOND_EV_DEFER) return;
    }
    if (event == THOR_SECOND_EV_SURFACE) {   // T50: the checked surface, a = its words on the display's stack (read here, not kept)
        thor_second_surface(rec->k, &rec->v[0][0], reinterpret_cast<const uint32_t *>(static_cast<uintptr_t>(a)), b != 0);
        return;
    }
    if (event == THOR_SECOND_EV_CLIENT) {
        char name[sizeof rec->client] = {};
        proc_selfname(name, sizeof name);
        for (unsigned i = 0; i < sizeof name; ++i) rec->client[i] = name[i];
        rec->k[TS_CLIENT_PID] = static_cast<uint32_t>(proc_selfpid());
    }
    thor_second_apply(rec->k, event, a, b);
    // T63: the copy is out of the buffer, after its damage and its number are filed and before the blit is woken
    if (event == THOR_SECOND_EV_COPY || event == THOR_SECOND_EV_FAIL) thor_second_gate_leave(rec->sy, THOR_SECOND_IN_COPY);
    if (event == THOR_SECOND_EV_COPY) thor_bmem_b7_notify();   // T56: after the count says n (the blit reads it)
    if (event == THOR_SECOND_EV_COPY) {      // T52: the frame statistics of this copy when due (copies 1-16, then every 8th)
        const uint32_t n = rec->k[TS_COPIES];
        const int slot = thor_second_f_slot(n);
        uint32_t e[THOR_SECOND_F_WORDS] = {};
        if (slot >= 0 && frameStats(rec, n, e)) {thor_second_f_put(&rec->f[slot][0], e); rec->q[TSQ_TAKEN] = rec->q[TSQ_TAKEN] + 1u;}
    }
}

extern "C" void thor_second_probe(uint32_t top_stage) {
    uint32_t arg = 0, bdisp = 0, phase = 0, reg = 0;
    const int hasArg = PE_parse_boot_argn("legacy-second", &arg, sizeof arg);
    const int hasBdisp = PE_parse_boot_argn("thor-bdisp", &bdisp, sizeof bdisp);
    PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof phase);
    PE_parse_boot_argn("offline-legacy-register", &reg, sizeof reg);
    const int d = thor_second_decide(hasArg, arg, hasBdisp, bdisp, top_stage, phase, reg);
    if (d == 0 || __atomic_load_n(&native_thor_second, __ATOMIC_ACQUIRE)) return;
    thor_second_rec *rec = static_cast<thor_second_rec *>(IOMallocZero(sizeof(thor_second_rec)));
    if (!rec) {IOLog("thor-second: no record\n"); return;}
    volatile uint32_t *const k = rec->k;
    k[TS_T_MS] = nowMs();
    uint32_t excl = 1u;   // T63: the copy and the blit take turns in the buffer (0: they may overlap, as before)
    PE_parse_boot_argn("legacy-second-excl", &excl, sizeof excl);
    rec->sy[TSY_EXCL] = excl != 0u;
    __atomic_store_n(&native_thor_second, rec, __ATOMIC_RELEASE);
    if (d < 0) {
        k[TS_WHY] = static_cast<uint32_t>(-d); k[TS_STATE] = static_cast<uint32_t>(d);
        IOLog("thor-second: refused, why=%x (thor-bdisp=%u set=%d stage=%u phase=%u register=%u)\n", (unsigned)-d, bdisp, hasBdisp, top_stage, phase, reg);
        return;
    }
    k[TS_STATE] = 1;
    // 1: the buffer, ordinary wired kernel memory.
    IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut, THOR_SECOND_BYTES, 16384);
    if (!buffer || buffer->getLength() < THOR_SECOND_BYTES) {OSSafeReleaseNULL(buffer); fail(k, 1); return;}
    bzero(buffer->getBytesNoCopy(), static_cast<size_t>(THOR_SECOND_BYTES));
    k[TS_BUF] = 1;
    // 2, 3: the second display over it.
    IOService *display = native_legacy_display_allocate();
    if (!display || !display->init()) {OSSafeReleaseNULL(display); OSSafeReleaseNULL(buffer); fail(k, 2); return;}
    if (!native_legacy_display_set_secondary(display, buffer, THOR_SECOND_WIDTH, THOR_SECOND_HEIGHT, THOR_SECOND_STRIDE)) {
        display->release(); OSSafeReleaseNULL(buffer); fail(k, 3); return;
    }
    rec->object2 = reinterpret_cast<uintptr_t>(display);
    // 4: its own nub, no device memory.
    IOService *parent = IOService::getResourceService();
    IOService *nub = new IOService;
    bool nubAttached = false, nubStarted = false, dt = false, attached = false, started = false;
    IORegistryEntry *armio = nullptr;
    do {
        if (!nub || !parent || !nub->init()) {fail(k, 4); break;}
        nub->setName("NativeBottomFramebuffer");
        const uint32_t dpi = THOR_SECOND_DOT_PITCH, w = THOR_SECOND_WIDTH, h = THOR_SECOND_HEIGHT, stride = THOR_SECOND_STRIDE;
        if (!setData(nub, "dot-pitch", &dpi, 4) || !setData(nub, "width", &w, 4) || !setData(nub, "height", &h, 4) ||
            !setData(nub, "stride", &stride, 4)) {fail(k, 4); break;}
        nubAttached = nub->attach(parent);
        nubStarted = nubAttached && nub->start(parent);
        if (!nubStarted) {fail(k, 4); break;}
        k[TS_NUB] = 1;
        armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
        const char type[] = "ext-display-subsystem";
        if (!armio || !setData(nub, "device_type", type, sizeof type)) {fail(k, 5); break;}
        nub->setName("gop-display1", gIODTPlane);
        dt = nub->attachToParent(armio, gIODTPlane);
        if (!dt) {fail(k, 5); break;}
        k[TS_DT] = 1;
        SInt32 score = 0;
        if (display->probe(nub, &score) != display) {fail(k, 6); break;}
        k[TS_PROBE] = 1;
        attached = display->attach(nub);
        if (!attached) {fail(k, 7); break;}
        k[TS_ATTACH] = 1;
        started = display->start(nub);
        k[TS_START] = started;
        if (!started) {fail(k, 8); break;}
        rec->display = display; rec->nub = nub; rec->buffer = buffer;
        // T52: the buffer's kernel view for the frame statistics (and round B7b's blit, ThorBmem.cpp), published before state 2.
        rec->buf_bytes = static_cast<uint32_t>(THOR_SECOND_BYTES); rec->buf_stride = THOR_SECOND_STRIDE;
        __atomic_store_n(&rec->buf_va, static_cast<uint64_t>(reinterpret_cast<uintptr_t>(buffer->getBytesNoCopy())), __ATOMIC_RELEASE);
        __atomic_store_n(&k[TS_STATE], 2u, __ATOMIC_RELEASE);
        uint32_t deadline = 570u;           // T52: the L row at the round deadline (thor-b6-undo-at, as round B6; 0 = no L row)
        PE_parse_boot_argn("thor-b6-undo-at", &deadline, sizeof deadline);
        rec->q[TSQ_DEADLINE] = deadline;
        thread_t last = nullptr;
        // priority 31 (BASEPRI_DEFAULT): never ahead of WindowServer or the display's work loop
        if (deadline && kernel_thread_start_priority(lastThread, rec, 31, &last) == KERN_SUCCESS) {thread_deallocate(last); rec->q[TSQ_THREAD] = 1;}
        registerSysctls(rec);   // T74
        OSSafeReleaseNULL(armio);
        IOLog("thor-second: second display started, registered %u, external %u, hw %u\n", k[TS_REG], k[TS_EXT], k[TS_HW]);
        return;
    } while (false);
    if (started) display->stop(nub);
    if (attached) display->detach(nub);
    if (dt) nub->detachFromParent(armio, gIODTPlane);
    if (nubStarted) nub->stop(parent);
    if (nubAttached) nub->detach(parent);
    OSSafeReleaseNULL(armio);
    OSSafeReleaseNULL(nub);
    rec->object2 = 0;
    display->release();
    OSSafeReleaseNULL(buffer);
}
