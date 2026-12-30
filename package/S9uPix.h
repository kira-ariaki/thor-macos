// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9uPix.h (fps7): still-frame samples of the panel's scanout memory for the dfast on/off picture check. kern.s9u_pxc (root writes 1..3)
// copies the scanout memory that the display path last wrote into slot k, sampled exactly as BootDiagExport's s9-shot (every second
// pixel of every second row: 1480 x 924 BGRX from the 2960 x 1848 panel, row pitch 11840 bytes), only when the GOP mapping is the one
// the presenter validated (physical 0xB8000000, at least 11840 x 1848 bytes). kern.s9u_px (read only) prints each slot's capture time,
// validated-swap count, FNV-1a of the RGB bytes and luma range, and for each slot pair the number of differing pixels (RGB compared,
// the X byte ignored) and their bounding box. Reads DRAM only: no register, no display state, no allocation in any frame path.
// The three slots are one heap buffer allocated at the first capture (rule 16) and kept to reboot. One capture or dump at a time
// (busy flag; a second caller gets EBUSY). Host-testable (fps7/test/px_host.cpp): plain C++, GCC/Clang atomics, snprintf.
#pragma once
#if defined(KERNEL)
#include <libkern/libkern.h>
#else
#include <stdint.h>
#include <stdio.h>
#endif
namespace s9upx {
enum : uint32_t {kW = 1480, kH = 924, kSlots = 3, kPitch = 11840};
static const uint64_t kPhys = 0xB8000000ull, kMinBytes = 11840ull * 1848, kSlotPix = uint64_t(kW) * kH, kBufBytes = kSlotPix * 4 * kSlots;
struct Slot {
    uint64_t up, sw, fnv;
    uint32_t lmin, lmax, ok;
};
struct Table {
    uint32_t *buf;            // kSlots * kSlotPix pixels, allocated by the caller at the first capture
    Slot s[kSlots];
    uint64_t captures, refused;
    uint32_t busy, last;
};
inline bool lock(Table &t) {uint32_t z = 0; return __atomic_compare_exchange_n(&t.busy, &z, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);}
inline void unlock(Table &t) {__atomic_store_n(&t.busy, 0u, __ATOMIC_RELEASE);}
// The mapping BootDiagExport's s9-shot accepts: the presenter's own, validated against the hand-off geometry.
inline bool geomOk(uint64_t phys, uint64_t virt, uint64_t bytes) {return virt && phys == kPhys && bytes >= kMinBytes;}
inline uint32_t luma(uint32_t p) {return (((p >> 16) & 255) * 77 + ((p >> 8) & 255) * 150 + (p & 255) * 29) >> 8;}
// Inside lock(). k = 0..kSlots-1. base = the scanout mapping (nullptr: geometry refused). true = slot k now holds a sample.
inline bool capture(Table &t, uint32_t k, const volatile uint32_t *base, uint64_t upms, uint64_t sw) {
    if (k >= kSlots || !t.buf) return false;
    Slot &s = t.s[k];
    s.ok = 0; s.up = upms; s.sw = sw; s.fnv = 0; s.lmin = 0; s.lmax = 0;
    t.last = k + 1;
    if (!base) { ++t.refused; return false; }
    uint32_t *out = t.buf + uint64_t(k) * kSlotPix;
    uint64_t h = 1469598103934665603ull;
    uint32_t lo = 255, hi = 0;
    for (uint32_t y = 0; y < kH; ++y) {
        const volatile uint32_t *in = base + uint64_t(y) * 2 * (kPitch / 4);
        uint32_t *o = out + uint64_t(y) * kW;
        for (uint32_t x = 0; x < kW; ++x) {
            const uint32_t p = in[x * 2] & 0x00ffffffu;
            o[x] = p;
            for (int b = 0; b < 3; ++b) { h ^= (p >> (8 * b)) & 255; h *= 1099511628211ull; }
            const uint32_t l = luma(p);
            if (l < lo) lo = l;
            if (l > hi) hi = l;
        }
    }
    s.fnv = h; s.lmin = lo; s.lmax = hi; s.ok = 1;
    ++t.captures;
    return true;
}
struct Diff {uint64_t n; uint32_t x0, y0, x1, y1;};
// Inside lock(). false when either slot holds no sample.
inline bool diff(const Table &t, uint32_t a, uint32_t b, Diff &d) {
    d.n = 0; d.x0 = kW; d.y0 = kH; d.x1 = 0; d.y1 = 0;
    if (a >= kSlots || b >= kSlots || !t.buf || !t.s[a].ok || !t.s[b].ok) return false;
    const uint32_t *pa = t.buf + uint64_t(a) * kSlotPix, *pb = t.buf + uint64_t(b) * kSlotPix;
    for (uint32_t y = 0; y < kH; ++y)
        for (uint32_t x = 0; x < kW; ++x)
            if ((pa[uint64_t(y) * kW + x] ^ pb[uint64_t(y) * kW + x]) & 0x00ffffffu) {
                ++d.n;
                if (x < d.x0) d.x0 = x;
                if (y < d.y0) d.y0 = y;
                if (x > d.x1) d.x1 = x;
                if (y > d.y1) d.y1 = y;
            }
    return true;
}
// Text for kern.s9u_px. Inside lock().
//   [s9u px] v1 up=<ms> geom=<0|1> alloc=<0|1> captures=<n> refused=<n> last=<k>
//   [s9u px] s<k> ok=<0|1> up=<ms> sw=<n> fnv=<16 hex> lmin=<l> lmax=<l>          (k = 1..3)
//   [s9u px] d<a><b> diff=<n|na> tot=1367520 bbox=<x0>,<y0>,<x1>,<y1>|none        (12, 23, 13)
inline unsigned dump(const Table &t, char *out, unsigned cap, uint64_t upms, bool geom) {
    if (!cap) return 0;
    unsigned n = 0;
    auto put = [&](int w) { if (w > 0) n = (n + unsigned(w) < cap) ? n + unsigned(w) : cap - 1; };
    put(snprintf(out, cap, "[s9u px] v1 up=%llu geom=%u alloc=%u captures=%llu refused=%llu last=%u\n", (unsigned long long)upms, geom ? 1u : 0u,
                 t.buf ? 1u : 0u, (unsigned long long)t.captures, (unsigned long long)t.refused, t.last));
    for (uint32_t k = 0; k < kSlots && n + 1 < cap; ++k)
        put(snprintf(out + n, cap - n, "[s9u px] s%u ok=%u up=%llu sw=%llu fnv=%016llx lmin=%u lmax=%u\n", k + 1, t.s[k].ok, (unsigned long long)t.s[k].up,
                     (unsigned long long)t.s[k].sw, (unsigned long long)t.s[k].fnv, t.s[k].lmin, t.s[k].lmax));
    static const uint32_t pr[3][2] = {{0, 1}, {1, 2}, {0, 2}};
    for (int i = 0; i < 3 && n + 1 < cap; ++i) {
        Diff d;
        if (diff(t, pr[i][0], pr[i][1], d)) {
            if (d.n) put(snprintf(out + n, cap - n, "[s9u px] d%u%u diff=%llu tot=%llu bbox=%u,%u,%u,%u\n", pr[i][0] + 1, pr[i][1] + 1, (unsigned long long)d.n,
                                  (unsigned long long)kSlotPix, d.x0, d.y0, d.x1, d.y1));
            else put(snprintf(out + n, cap - n, "[s9u px] d%u%u diff=0 tot=%llu bbox=none\n", pr[i][0] + 1, pr[i][1] + 1, (unsigned long long)kSlotPix));
        } else put(snprintf(out + n, cap - n, "[s9u px] d%u%u diff=na tot=%llu bbox=none\n", pr[i][0] + 1, pr[i][1] + 1, (unsigned long long)kSlotPix));
    }
    out[n] = 0;
    return n;
}
}  // namespace s9upx
