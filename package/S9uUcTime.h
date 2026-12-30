// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9uUcTime.h (fps3, E2a; fps5 re-registration fix): per-selector timing of chosen IOUserClients' external methods. Kernel side: the XNU
// patch zzzzzzzzzzzzzzzzzzz-s9u-uc-time.patch calls s9u_uc_want(client) before IOUserClient::callExternalMethod dispatches and
// s9u_uc_done(...) after it; LegacyDisplayProbe.cpp keeps one Table, adds every framebuffer user client its display creates
// (native_legacy_client_observed) and prints the table through the read-only sysctl kern.s9u_fb. Observation only: nothing here
// changes a call, its arguments or its result, and no hardware is touched.
// Host-testable (fps5/test/uc_host2.cpp): plain C++, GCC/Clang atomics, snprintf, no kernel headers.
// fps5: add() is called once per client object that newUserClient created, so a pointer already in the table belongs to a client that
// has been freed (B4b71: WindowServer's swap client reused the address of pid 42 IOMFB_FDR_Loader's and was counted under that row).
// add() retires the old row (live=0, its counts kept, never matched again) and opens a new row for the new owner, with its own pid,
// name and zeroed counters. The new row is published before newUserClient returns the client, so no call of the new client can be
// counted in the old row. When all kClients rows are used, the old row of that pointer is reset in place for the new owner (full=).
#pragma once
#if defined(KERNEL)
#include <libkern/libkern.h>   // snprintf, stdint types
#else
#include <stdint.h>
#include <stdio.h>
#endif
namespace s9uuc {
enum {kClients = 16, kSel = 96};   // selector >= kSel - 1 is counted in the last bucket
struct Stat {
    const void *client;   // nullptr once retired
    int32_t pid;
    uint32_t reg;         // registration number (1, 2, ...), in add() order
    uint32_t live;        // 1 while client is the newest owner of its address
    char name[20];
    uint64_t calls[kSel], fails[kSel], wall[kSel], cpu[kSel], wmax[kSel];   // wall/cpu/wmax in mach time units
};
struct Table {
    Stat c[kClients];
    uint32_t reserve, count, regs, retired, full;
};
inline int find(const Table &t, const void *client) {
    if (!client) return -1;
    uint32_t n = __atomic_load_n(&t.count, __ATOMIC_ACQUIRE);
    if (n > kClients) n = kClients;
    for (uint32_t i = 0; i < n; ++i)
        if (__atomic_load_n(&t.c[i].client, __ATOMIC_ACQUIRE) == client) return (int)i;
    return -1;
}
inline void owner(Stat &s, int pid, const char *name, uint32_t reg) {
    s.pid = pid;
    unsigned k = 0;
    if (name) for (; k + 1 < sizeof s.name && name[k]; ++k) s.name[k] = name[k];
    s.name[k] = 0;
    s.reg = reg;
    __atomic_store_n(&s.live, 1u, __ATOMIC_RELAXED);
}
// Registers a client object newUserClient just created; false when client is null or the table is full and the pointer is new.
// name: the process name (copied, at most 19 chars).
inline bool add(Table &t, const void *client, int pid, const char *name) {
    if (!client) return false;
    const uint32_t reg = __atomic_add_fetch(&t.regs, 1, __ATOMIC_RELAXED);
    const int old = find(t, client);
    const uint32_t i = __atomic_fetch_add(&t.reserve, 1, __ATOMIC_RELAXED);
    if (i >= kClients) {
        if (old < 0) return false;
        // full: the freed client's row is reset for the new owner (no call of either client can run now)
        Stat &s = t.c[old];
        for (unsigned k = 0; k < kSel; ++k) s.calls[k] = s.fails[k] = s.wall[k] = s.cpu[k] = s.wmax[k] = 0;
        owner(s, pid, name, reg);
        __atomic_add_fetch(&t.full, 1, __ATOMIC_RELAXED);
        return true;
    }
    owner(t.c[i], pid, name, reg);
    if (old >= 0) {   // retire the freed client's row first, so find() never sees two rows for one address
        __atomic_store_n(&t.c[old].live, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&t.c[old].client, (const void *)nullptr, __ATOMIC_RELEASE);
        __atomic_add_fetch(&t.retired, 1, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&t.c[i].client, client, __ATOMIC_RELEASE);
    uint32_t n = __atomic_load_n(&t.count, __ATOMIC_RELAXED);
    while (n < i + 1 && !__atomic_compare_exchange_n(&t.count, &n, i + 1, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {}
    return true;
}
inline void done(Table &t, const void *client, uint32_t selector, uint64_t wall, uint64_t cpu, bool failed) {
    const int i = find(t, client);
    if (i < 0) return;
    Stat &s = t.c[i];
    const uint32_t k = selector < kSel - 1 ? selector : kSel - 1;
    __atomic_fetch_add(&s.calls[k], 1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&s.wall[k], wall, __ATOMIC_RELAXED);
    __atomic_fetch_add(&s.cpu[k], cpu, __ATOMIC_RELAXED);
    if (failed) __atomic_fetch_add(&s.fails[k], 1, __ATOMIC_RELAXED);
    uint64_t m = __atomic_load_n(&s.wmax[k], __ATOMIC_RELAXED);
    while (wall > m && !__atomic_compare_exchange_n(&s.wmax[k], &m, wall, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
}
typedef uint64_t (*ToNs)(uint64_t);
// Text for kern.s9u_fb, one row per line:
//   [s9u fb] v2 up=<ms> swaps=<validated> kicks=<n> flips=<n> clients=<rows> regs=<registrations> retired=<n> full=<n>
//   [s9u fb] c<i> pid=<pid> name=<name> calls=<all selectors> reg=<k> live=<0|1>
//   [s9u fb] c<i> s<sel> n=<calls> f=<fails> wus=<wall us> cus=<on-core us> wmax=<us>      (selectors with calls only)
// Returns the length written (always NUL-terminated, rows cut at cap).
inline unsigned dump(const Table &t, char *out, unsigned cap, ToNs ns, uint64_t upms, uint32_t swaps, uint32_t kicks, uint32_t flips) {
    if (!cap) return 0;
    out[0] = 0;
    unsigned at = 0;
    auto put = [&](int w) { if (w > 0) at = (at + (unsigned)w < cap) ? at + (unsigned)w : cap - 1; };
    uint32_t n = __atomic_load_n(&t.count, __ATOMIC_ACQUIRE);
    if (n > kClients) n = kClients;
    put(snprintf(out + at, cap - at, "[s9u fb] v2 up=%llu swaps=%u kicks=%u flips=%u clients=%u regs=%u retired=%u full=%u\n",
                 (unsigned long long)upms, swaps, kicks, flips, n, __atomic_load_n(&t.regs, __ATOMIC_RELAXED),
                 __atomic_load_n(&t.retired, __ATOMIC_RELAXED), __atomic_load_n(&t.full, __ATOMIC_RELAXED)));
    for (uint32_t i = 0; i < n && at + 1 < cap; ++i) {
        const Stat &s = t.c[i];
        uint64_t all = 0;
        for (unsigned k = 0; k < kSel; ++k) all += __atomic_load_n(&s.calls[k], __ATOMIC_RELAXED);
        put(snprintf(out + at, cap - at, "[s9u fb] c%u pid=%d name=%s calls=%llu reg=%u live=%u\n", i, s.pid, s.name[0] ? s.name : "-",
                     (unsigned long long)all, s.reg, __atomic_load_n(&s.live, __ATOMIC_RELAXED)));
        for (unsigned k = 0; k < kSel && at + 1 < cap; ++k) {
            const uint64_t c = __atomic_load_n(&s.calls[k], __ATOMIC_RELAXED);
            if (!c) continue;
            put(snprintf(out + at, cap - at, "[s9u fb] c%u s%u n=%llu f=%llu wus=%llu cus=%llu wmax=%llu\n", i, k, (unsigned long long)c,
                         (unsigned long long)__atomic_load_n(&s.fails[k], __ATOMIC_RELAXED),
                         (unsigned long long)(ns(__atomic_load_n(&s.wall[k], __ATOMIC_RELAXED)) / 1000),
                         (unsigned long long)(ns(__atomic_load_n(&s.cpu[k], __ATOMIC_RELAXED)) / 1000),
                         (unsigned long long)(ns(__atomic_load_n(&s.wmax[k], __ATOMIC_RELAXED)) / 1000)));
        }
    }
    return at;
}
}  // namespace s9uuc
