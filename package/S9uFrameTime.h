// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9uFrameTime.h (fps5, fps4 section 3.3 / E2c): splits each selector-5 call (swap_submit) of a timed framebuffer user client into the
// stretches between our own driver's entry and exit points. Observation only: reads mach_absolute_time, adds counters; no call, argument,
// result or hardware register changes.
//   arm(thread)            s9u_uc_want (XNU hook, before IOUserClient::callExternalMethod dispatches a timed client's call): the calling
//                          thread gets a slot with every mark cleared
//   mark(thread, k, now)   NativeLegacyDisplay: V validateSwap entry, K kickSwapQueue entry (outermost), C0/C1 just before/after
//                          IOMobileFramebufferLegacy::completeCurrentSwap() in retireSwap, KO kickSwapQueue exit (outermost). V/K/C0/C1
//                          keep the first time, KO the last; a repeated V/K/C0/C1 counts in extra. A thread without a slot (the GPU
//                          completion thread, the vsync timer) is ignored.
//   close(thread, sel, tin, tout, ...)   s9u_uc_done: selector 5 with success -> one record, else other; the slot is released.
// Record classes: sync = C0 seen (our kick offered the frame and early-retired the previous one inside the call), async = no C0.
// Segments (us, 10 us bins 0..99, bin 100 = >= 1000 us): inv in->V, vk V->K, kc0 K->C0, c0c1 C0->C1, c1ko C1->KO, koout KO->out,
// kko K->KO, inout in->out. A record missing V, K or KO, or with marks out of order, goes to partial (mask of the marks it had) instead.
// Callers per (pid, tid) of selector-5 records in who (first kWho pairs; later pairs count in whomore).
// Host-testable (fps5/test/ft_host.cpp): plain C++, GCC/Clang atomics, snprintf, no kernel headers.
#pragma once
#if defined(KERNEL)
#include <libkern/libkern.h>
#else
#include <stdint.h>
#include <stdio.h>
#endif
namespace s9uft {
enum {kSlots = 8, kMarks = 5, kSeg = 8, kBins = 101, kBinUs = 10, kWho = 8};
enum {V = 0, K = 1, C0 = 2, C1 = 3, KO = 4};
enum {Inv = 0, Vk, Kc0, C0c1, C1ko, Koout, Kko, Inout};
static const char *const kSegName[kSeg] = {"inv", "vk", "kc0", "c0c1", "c1ko", "koout", "kko", "inout"};
struct Slot {
    const void *thread;
    uint64_t t[kMarks];
};
struct Who {
    int32_t pid;
    uint64_t tid, n;
    char name[20];
};
struct Table {
    Slot s[kSlots];
    uint64_t hist[2][kSeg][kBins], sum[2][kSeg], n[2];
    uint64_t partial, disorder, other, noslot, extra, armed, whomore;
    uint64_t maskn[32];
    Who who[kWho];
    uint32_t whon, armedNow;
};
typedef uint64_t (*ToNs)(uint64_t);
typedef void (*NameFn)(char *, int);
inline Slot *slotOf(Table &t, const void *thread) {
    if (!__atomic_load_n(&t.armedNow, __ATOMIC_RELAXED)) return nullptr;
    for (unsigned i = 0; i < kSlots; ++i)
        if (__atomic_load_n(&t.s[i].thread, __ATOMIC_ACQUIRE) == thread) return &t.s[i];
    return nullptr;
}
inline void arm(Table &t, const void *thread) {
    if (!thread) return;
    Slot *s = nullptr;
    for (unsigned i = 0; i < kSlots && !s; ++i)
        if (__atomic_load_n(&t.s[i].thread, __ATOMIC_RELAXED) == thread) s = &t.s[i];
    for (unsigned i = 0; i < kSlots && !s; ++i) {
        const void *e = nullptr;
        if (__atomic_compare_exchange_n(&t.s[i].thread, &e, thread, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            s = &t.s[i]; __atomic_add_fetch(&t.armedNow, 1, __ATOMIC_RELAXED);
        }
    }
    if (!s) { __atomic_add_fetch(&t.noslot, 1, __ATOMIC_RELAXED); return; }
    for (unsigned k = 0; k < kMarks; ++k) s->t[k] = 0;
    __atomic_add_fetch(&t.armed, 1, __ATOMIC_RELAXED);
}
inline void mark(Table &t, const void *thread, unsigned k, uint64_t now) {
    if (k >= kMarks) return;
    Slot *s = slotOf(t, thread);
    if (!s) return;
    if (k == KO) { s->t[k] = now; return; }
    if (s->t[k]) { __atomic_add_fetch(&t.extra, 1, __ATOMIC_RELAXED); return; }
    s->t[k] = now;
}
inline void addSeg(Table &t, int c, int g, uint64_t us) {
    const unsigned b = us / kBinUs < kBins - 1 ? (unsigned)(us / kBinUs) : kBins - 1;
    __atomic_add_fetch(&t.hist[c][g][b], 1, __ATOMIC_RELAXED);
    __atomic_add_fetch(&t.sum[c][g], us, __ATOMIC_RELAXED);
}
inline void noteWho(Table &t, int pid, uint64_t tid, NameFn nameFn) {
    uint32_t n = __atomic_load_n(&t.whon, __ATOMIC_ACQUIRE);
    if (n > kWho) n = kWho;
    for (uint32_t i = 0; i < n; ++i)
        if (t.who[i].pid == pid && t.who[i].tid == tid) { __atomic_add_fetch(&t.who[i].n, 1, __ATOMIC_RELAXED); return; }
    if (n >= kWho) { __atomic_add_fetch(&t.whomore, 1, __ATOMIC_RELAXED); return; }
    // only the closing threads write here and selector 5 comes from one thread per client, so a plain append is enough; a race at
    // worst splits one (pid, tid) over two rows, which the reader adds up
    Who &w = t.who[n];
    w.pid = pid; w.tid = tid; w.name[0] = 0;
    if (nameFn) { char nm[20] = {}; nameFn(nm, sizeof nm); unsigned k = 0; for (; k + 1 < sizeof w.name && nm[k]; ++k) w.name[k] = nm[k]; w.name[k] = 0; }
    __atomic_store_n(&w.n, 1, __ATOMIC_RELAXED);
    __atomic_store_n(&t.whon, n + 1, __ATOMIC_RELEASE);
}
// sel: the selector; ok: the call succeeded; tin/tout: mach time before dispatch (the hook's wall0) and after it.
inline void close(Table &t, const void *thread, uint32_t sel, bool ok, uint64_t tin, uint64_t tout, int pid, uint64_t tid, NameFn nameFn, ToNs ns) {
    Slot *s = slotOf(t, thread);
    if (!s) return;
    uint64_t m[kMarks];
    for (unsigned k = 0; k < kMarks; ++k) m[k] = s->t[k];
    __atomic_store_n(&s->thread, (const void *)nullptr, __ATOMIC_RELEASE);
    __atomic_sub_fetch(&t.armedNow, 1, __ATOMIC_RELAXED);
    if (sel != 5 || !ok) { __atomic_add_fetch(&t.other, 1, __ATOMIC_RELAXED); return; }
    noteWho(t, pid, tid, nameFn);
    unsigned mask = 0;
    for (unsigned k = 0; k < kMarks; ++k) if (m[k]) mask |= 1u << k;
    const bool full = (mask & ((1u << V) | (1u << K) | (1u << KO))) == ((1u << V) | (1u << K) | (1u << KO));
    const bool sync = mask & (1u << C0);
    bool order = tin <= m[V] && m[V] <= m[K] && m[K] <= m[KO] && m[KO] <= tout;
    if (sync) order = order && (mask & (1u << C1)) && m[K] <= m[C0] && m[C0] <= m[C1] && m[C1] <= m[KO];
    if (!full || (sync && !(mask & (1u << C1)))) { __atomic_add_fetch(&t.partial, 1, __ATOMIC_RELAXED); __atomic_add_fetch(&t.maskn[mask & 31], 1, __ATOMIC_RELAXED); return; }
    if (!order) { __atomic_add_fetch(&t.disorder, 1, __ATOMIC_RELAXED); return; }
    const int c = sync ? 0 : 1;
    __atomic_add_fetch(&t.n[c], 1, __ATOMIC_RELAXED);
    auto us = [&](uint64_t a, uint64_t b) { return ns(b - a) / 1000; };
    addSeg(t, c, Inv, us(tin, m[V])); addSeg(t, c, Vk, us(m[V], m[K])); addSeg(t, c, Kko, us(m[K], m[KO]));
    addSeg(t, c, Koout, us(m[KO], tout)); addSeg(t, c, Inout, us(tin, tout));
    if (sync) { addSeg(t, c, Kc0, us(m[K], m[C0])); addSeg(t, c, C0c1, us(m[C0], m[C1])); addSeg(t, c, C1ko, us(m[C1], m[KO])); }
}
// Text for kern.s9u_ft:
//   [s9u ft] v1 up=<ms> sync=<n> async=<n> partial=<n> disorder=<n> other=<n> noslot=<n> extra=<n> armed=<n> whomore=<n>
//   [s9u ft] who pid=<pid> tid=<tid> name=<name> n=<records>
//   [s9u ft] mask m<mask> n=<partial records with exactly these marks>      (bits V=1 K=2 C0=4 C1=8 KO=16)
//   [s9u ft] <sync|async> <seg> n=<records> sum=<us> h=<bin>:<count>,...    (nonzero bins only; bin b = [10b, 10b+10) us, 100 = >= 1000)
inline unsigned dump(const Table &t, char *out, unsigned cap, uint64_t upms) {
    if (!cap) return 0;
    out[0] = 0;
    unsigned at = 0;
    auto put = [&](int w) { if (w > 0) at = (at + (unsigned)w < cap) ? at + (unsigned)w : cap - 1; };
    auto L = [&](const uint64_t &v) { return (unsigned long long)__atomic_load_n(&v, __ATOMIC_RELAXED); };
    put(snprintf(out + at, cap - at, "[s9u ft] v1 up=%llu sync=%llu async=%llu partial=%llu disorder=%llu other=%llu noslot=%llu extra=%llu armed=%llu whomore=%llu\n",
                 (unsigned long long)upms, L(t.n[0]), L(t.n[1]), L(t.partial), L(t.disorder), L(t.other), L(t.noslot), L(t.extra), L(t.armed), L(t.whomore)));
    uint32_t wn = __atomic_load_n(&t.whon, __ATOMIC_ACQUIRE);
    if (wn > kWho) wn = kWho;
    for (uint32_t i = 0; i < wn && at + 1 < cap; ++i)
        put(snprintf(out + at, cap - at, "[s9u ft] who pid=%d tid=%llu name=%s n=%llu\n", t.who[i].pid, (unsigned long long)t.who[i].tid,
                     t.who[i].name[0] ? t.who[i].name : "-", L(t.who[i].n)));
    for (unsigned k = 0; k < 32 && at + 1 < cap; ++k)
        if (L(t.maskn[k])) put(snprintf(out + at, cap - at, "[s9u ft] mask m%u n=%llu\n", k, L(t.maskn[k])));
    for (int c = 0; c < 2; ++c)
        for (int g = 0; g < kSeg && at + 1 < cap; ++g) {
            uint64_t n = 0;
            for (int b = 0; b < kBins; ++b) n += L(t.hist[c][g][b]);
            if (!n) continue;
            put(snprintf(out + at, cap - at, "[s9u ft] %s %s n=%llu sum=%llu h=", c ? "async" : "sync", kSegName[g], (unsigned long long)n, L(t.sum[c][g])));
            bool first = true;
            for (int b = 0; b < kBins && at + 1 < cap; ++b) {
                const unsigned long long v = L(t.hist[c][g][b]);
                if (!v) continue;
                put(snprintf(out + at, cap - at, first ? "%d:%llu" : ",%d:%llu", b, v)); first = false;
            }
            put(snprintf(out + at, cap - at, "\n"));
        }
    return at;
}
}  // namespace s9uft
