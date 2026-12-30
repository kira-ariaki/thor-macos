// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9uGf.h (fps8, B4b76): one record per successful swap_submit (selector 5) of a timed framebuffer user client, taken in s9u_uc_done
// on the calling thread: mach time, the thread's run time (thread_get_runtime_self), the GMU GPU-busy XO counter (read only, the pair
// of counter words gpuDcvsThread reads every 16 ms), the thread id and the spin applied after this record. Differences of neighbouring
// records give, per frame and on one clock: the frame interval, the swap thread's CPU and the GPU busy time.
// kern.s9u_gfd (root writes 0..kSpinMax us, default 0): after the record, the same thread busy-waits that long (a known CPU cost added
// to every frame, for the causal test; nothing else changes, the picture is the same). kern.s9u_gf: read-only text, newest kRecs rows.
// Host-testable (fps8/test/gf_host.cpp): plain C++, GCC/Clang atomics, snprintf, no kernel headers.
#pragma once
#if defined(KERNEL)
#include <libkern/libkern.h>
#else
#include <stdint.h>
#include <stdio.h>
#endif
namespace s9ugf {
enum : uint32_t {kRecs = 512, kSpinMax = 3000};
struct Rec {uint64_t seq, t, cpu, busy, tid; uint32_t spin, pad;};
struct Table {
    Rec r[kRecs];
    uint64_t seq;        // records written
    uint32_t spin;       // us, set by kern.s9u_gfd
    uint32_t sets;       // successful writes of kern.s9u_gfd
    uint64_t tid0;       // thread of the first record
    uint64_t busy0;      // counter at the first record
    uint64_t torn;       // records whose slot was overwritten while being written (two writers): seq mismatch at dump
};
inline bool setSpin(Table &g, uint32_t us) {
    if (us > kSpinMax) return false;
    __atomic_store_n(&g.spin, us, __ATOMIC_RELEASE);
    __atomic_add_fetch(&g.sets, 1, __ATOMIC_RELAXED);
    return true;
}
// Returns the spin (us) the caller applies after this record.
inline uint32_t record(Table &g, uint64_t t, uint64_t cpu, uint64_t busy, uint64_t tid) {
    const uint32_t spin = __atomic_load_n(&g.spin, __ATOMIC_ACQUIRE);
    const uint64_t s = __atomic_fetch_add(&g.seq, 1, __ATOMIC_RELAXED);
    if (s == 0) {g.tid0 = tid; g.busy0 = busy;}
    Rec &r = g.r[s % kRecs];
    __atomic_store_n(&r.seq, 0, __ATOMIC_RELAXED);
    r.t = t; r.cpu = cpu; r.busy = busy; r.tid = tid; r.spin = spin;
    __atomic_store_n(&r.seq, s + 1, __ATOMIC_RELEASE);
    return spin;
}
typedef uint64_t (*ToNs)(uint64_t);
// T59: the times (us, oldest first) of the newest records at or after since_us into out. Reads only. Returns how many, -1 while nothing
// was ever recorded.
inline int times(const Table &g, uint64_t *out, unsigned cap, uint64_t since_us, ToNs ns) {
    const uint64_t n = __atomic_load_n(&g.seq, __ATOMIC_ACQUIRE);
    if (!n) return -1;
    const uint64_t recs = kRecs, keep = n < recs ? n : recs;
    unsigned at = 0;
    for (uint64_t s = n - (keep < cap ? keep : cap); s < n; ++s) {
        const Rec &r = g.r[s % kRecs];
        if (__atomic_load_n(&r.seq, __ATOMIC_ACQUIRE) != s + 1) continue;
        const uint64_t t = r.t;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&r.seq, __ATOMIC_RELAXED) != s + 1) continue;
        const uint64_t us = ns(t) / 1000;
        if (us >= since_us) out[at++] = us;
    }
    return static_cast<int>(at);
}
// Text for kern.s9u_gf:
//   [s9u gf] v1 up=<ms> n=<records> spin=<us> sets=<n> tid0=<tid> busy0=<ticks> rows=<k> torn=<n>
//   r <seq> <t us> <cpu us> <busy ticks> <tid> <spin us>     (oldest first, at most kRecs; busy is the raw 19.2 MHz counter)
// Returns the length written (always NUL-terminated, rows cut at cap).
inline unsigned dump(Table &g, char *out, unsigned cap, ToNs ns, uint64_t upms) {
    if (!cap) return 0;
    out[0] = 0;
    unsigned at = 0;
    auto put = [&](int w) { if (w > 0) at = (at + (unsigned)w < cap) ? at + (unsigned)w : cap - 1; };
    const uint64_t n = __atomic_load_n(&g.seq, __ATOMIC_ACQUIRE);
    const uint64_t first = n > kRecs ? n - kRecs : 0;
    uint64_t torn = 0, rows = 0;
    static const unsigned kRow = 96;
    // header first with a placeholder count, rewritten at the end (same width)
    put(snprintf(out + at, cap - at, "[s9u gf] v1 up=%llu n=%llu spin=%u sets=%u tid0=%llu busy0=%llu rows=%6llu torn=%6llu\n",
                 (unsigned long long)upms, (unsigned long long)n, __atomic_load_n(&g.spin, __ATOMIC_RELAXED),
                 __atomic_load_n(&g.sets, __ATOMIC_RELAXED), (unsigned long long)g.tid0, (unsigned long long)g.busy0, 0ull, 0ull));
    const unsigned head = at;
    for (uint64_t s = first; s < n && at + kRow < cap; ++s) {
        const Rec &r = g.r[s % kRecs];
        if (__atomic_load_n(&r.seq, __ATOMIC_ACQUIRE) != s + 1) {++torn; continue;}
        const uint64_t t = r.t, c = r.cpu, b = r.busy, d = r.tid; const uint32_t sp = r.spin;
        if (__atomic_load_n(&r.seq, __ATOMIC_ACQUIRE) != s + 1) {++torn; continue;}
        put(snprintf(out + at, cap - at, "r %llu %llu %llu %llu %llu %u\n", (unsigned long long)s, (unsigned long long)(ns(t) / 1000),
                     (unsigned long long)(ns(c) / 1000), (unsigned long long)b, (unsigned long long)d, sp));
        ++rows;
    }
    __atomic_add_fetch(&g.torn, torn, __ATOMIC_RELAXED);
    char tail[40];
    const int w = snprintf(tail, sizeof tail, "rows=%6llu torn=%6llu\n", (unsigned long long)(rows > 999999 ? 999999 : rows),
                           (unsigned long long)(torn > 999999 ? 999999 : torn));
    if (w > 0 && head >= (unsigned)w) for (int k = 0; k < w; ++k) out[head - (unsigned)w + (unsigned)k] = tail[k];
    return at;
}
}  // namespace s9ugf
