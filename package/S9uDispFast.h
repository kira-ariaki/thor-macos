// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9uDispFast.h (fps6, E2b-1a): keep the IOSurface memory descriptors of the compositor's swap surfaces prepared (wired) between frames,
// so the family's per-frame surface_map -> md->prepare() and surface_unmap -> md->complete() only move the descriptor's wire count instead
// of building and tearing down a 22 MB UPL every frame. One extra reference of our own: the IOSurface device lock, IOSurface::prepare/
// complete counts, use counts and the family's DMA command stay exactly as the family drives them. No hardware register is touched.
//   kern.s9u_dfast=0 (default): want() counts the swap (v0) and returns false: no gate, no descriptor call. Pins left from mode 1 make
//                               want() return true once, and gated() then drops them all (complete + release).
//   kern.s9u_dfast=1: want() returns true; the caller runs gated() inside the display work loop's gate on the swapping thread, before the
//                     family's surface_map: it reads the descriptor's preparation ID (XNU: 0 = not wired, the family is about to build a
//                     UPL), then retains + prepares a descriptor not yet pinned. At most kPins, least recently used evicted; a pin unused
//                     for more than kIdleSwaps accepted swaps is dropped.
// Why inside the gate: the family's own md->complete (surface_unmap) runs inside that gate and its md->prepare (surface_map) runs on the
// swapping thread right after validateSwap, so every prepare/complete on these descriptors stays serialised exactly as before.
// unw: gated calls whose descriptor was not wired at entry; punw: the same counted only for a descriptor we are about to pin. With the
// premise true, punw ~ pins (each new surface arrives unwired); punw = 0 with pins > 0 means the family's descriptors were already wired
// between frames and the lever saves nothing (fps6 NOTES 1.5). Mode 0 makes no descriptor call at all, so it has no unw of its own.
// Host-testable (fps6/test/df_host.cpp): plain C++, GCC/Clang atomics, snprintf, no kernel headers.
#pragma once
#if defined(KERNEL)
#include <libkern/libkern.h>
#else
#include <stdint.h>
#include <stdio.h>
#endif
namespace s9udf {
enum {kPins = 4, kIdleSwaps = 240};
struct Pin {
    void *md;         // retained + prepared by us while non-null
    uint64_t used;    // gated-call sequence number of the last swap that used it
    uint64_t bytes;
};
struct Ops {
    int (*prepare)(void *md);        // 0 = success (kIOReturnSuccess)
    void (*complete)(void *md);
    void (*retain)(void *md);
    void (*release)(void *md);
    uint64_t (*length)(void *md);
    uint64_t (*prepId)(void *md);    // IOMemoryDescriptor::getPreparationID: 0 = not wired
};
struct Table {
    Pin p[kPins];
    uint64_t v0;                                       // swaps that took the mode-0 fast return
    uint64_t seq, v1, unw, punw, hits, pins, unpins, pinfail, evict, idle, drops;   // gated() calls and what they did
    uint64_t tmo, efail;                               // display kext counters copied in by the caller (swap timeouts, early GPU failures)
    uint32_t mode, gen, nlive;                         // mode as last set; gen = mode changes; nlive = live pins (want() reads it)
};
inline int find(const Table &t, const void *md) {
    for (int i = 0; i < kPins; ++i) if (md && t.p[i].md == md) return i;
    return -1;
}
inline uint64_t wiredBytes(const Table &t) {uint64_t b = 0; for (int i = 0; i < kPins; ++i) if (t.p[i].md) b += t.p[i].bytes; return b;}
// sysctl write. false for a value other than 0/1.
inline bool setMode(Table &t, uint32_t m) {
    if (m > 1) return false;
    if (m != __atomic_load_n(&t.mode, __ATOMIC_RELAXED)) { __atomic_store_n(&t.mode, m, __ATOMIC_RELEASE); __atomic_add_fetch(&t.gen, 1, __ATOMIC_RELAXED); }
    return true;
}
// Any thread, any lock state: true = call gated() inside the gate for this swap.
inline bool want(Table &t) {
    if (__atomic_load_n(&t.mode, __ATOMIC_ACQUIRE) || __atomic_load_n(&t.nlive, __ATOMIC_ACQUIRE)) return true;
    __atomic_add_fetch(&t.v0, 1, __ATOMIC_RELAXED);
    return false;
}
inline void unpin(Table &t, int i, const Ops &ops) {
    void *md = t.p[i].md;
    if (!md) return;
    t.p[i].md = nullptr; t.p[i].used = 0; t.p[i].bytes = 0;
    __atomic_sub_fetch(&t.nlive, 1, __ATOMIC_RELEASE);
    ops.complete(md); ops.release(md);
    ++t.unpins;
}
// Inside the gate only (all Pin state and the gated counters are changed here).
inline void gated(Table &t, void *md, const Ops &ops) {
    if (!__atomic_load_n(&t.mode, __ATOMIC_ACQUIRE)) {
        for (int i = 0; i < kPins; ++i) if (t.p[i].md) { unpin(t, i, ops); ++t.drops; }
        __atomic_add_fetch(&t.v0, 1, __ATOMIC_RELAXED);
        return;
    }
    if (!md) return;
    const uint64_t s = ++t.seq;
    ++t.v1;
    if (!ops.prepId(md)) ++t.unw;
    for (int i = 0; i < kPins; ++i)
        if (t.p[i].md && s - t.p[i].used > kIdleSwaps) { unpin(t, i, ops); ++t.idle; }   // checked every call: md's own pin is never stale here
    const int k = find(t, md);
    if (k >= 0) { t.p[k].used = s; ++t.hits; return; }
    if (!ops.prepId(md)) ++t.punw;   // the premise: before our pin, the family would have built this descriptor's UPL
    int slot = -1;
    for (int i = 0; i < kPins && slot < 0; ++i) if (!t.p[i].md) slot = i;
    if (slot < 0) {
        slot = 0;
        for (int i = 1; i < kPins; ++i) if (t.p[i].used < t.p[slot].used) slot = i;
        unpin(t, slot, ops); ++t.evict;
    }
    ops.retain(md);
    if (ops.prepare(md) != 0) { ops.release(md); ++t.pinfail; return; }
    t.p[slot].md = md; t.p[slot].used = s; t.p[slot].bytes = ops.length(md);
    __atomic_add_fetch(&t.nlive, 1, __ATOMIC_RELEASE);
    ++t.pins;
}
// Display stop: inside the gate.
inline void dropAll(Table &t, const Ops &ops) {
    for (int i = 0; i < kPins; ++i) if (t.p[i].md) { unpin(t, i, ops); ++t.drops; }
}
// Text for kern.s9u_df (one line):
//   [s9u df] v1 up=<ms> mode=<m> gen=<g> v0=<n> seq=<n> v1=<n> unw=<n> punw=<n> hits=<n> pins=<n> unpins=<n> pinfail=<n> evict=<n> idle=<n>
//            drops=<n> live=<n> wiredk=<KiB> rej=<n> tmo=<n> efail=<n> gfb=<n>
inline unsigned dump(const Table &t, char *out, unsigned cap, uint64_t upms, uint64_t rej, uint64_t gfb) {
    if (!cap) return 0;
    auto L = [](const uint64_t &v) { return (unsigned long long)__atomic_load_n(&v, __ATOMIC_RELAXED); };
    const int w = snprintf(out, cap,
        "[s9u df] v1 up=%llu mode=%u gen=%u v0=%llu seq=%llu v1=%llu unw=%llu punw=%llu hits=%llu pins=%llu unpins=%llu pinfail=%llu evict=%llu "
        "idle=%llu drops=%llu live=%u wiredk=%llu rej=%llu tmo=%llu efail=%llu gfb=%llu\n",
        (unsigned long long)upms, __atomic_load_n(&t.mode, __ATOMIC_RELAXED), __atomic_load_n(&t.gen, __ATOMIC_RELAXED), L(t.v0), L(t.seq),
        L(t.v1), L(t.unw), L(t.punw), L(t.hits), L(t.pins), L(t.unpins), L(t.pinfail), L(t.evict), L(t.idle), L(t.drops),
        __atomic_load_n(&t.nlive, __ATOMIC_RELAXED), (unsigned long long)(wiredBytes(t) >> 10), (unsigned long long)rej,
        L(t.tmo), L(t.efail), (unsigned long long)gfb);
    if (w < 0) { out[0] = 0; return 0; }
    return (unsigned)w < cap ? (unsigned)w : cap - 1;
}
}  // namespace s9udf
