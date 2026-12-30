// SPDX-License-Identifier: BSD-2-Clause-Patent
// tear1 (mac-gpu/tear1/RECON.md, PLAN.md): the GPU scanout copy against the display's fetch of the same memory. The display driver
// (NativeLegacyDisplay.cpp, kern.s9u_tear bit 0) samples six MDP registers (NativeTearSlots.h kSample: INTF1 frame count 0xac, line count
// 0xb0, tear check write pointer 0x2b0 and read pointer 0x298, VIG0 source address, CTL0 flush) at each copy's offer and end, and the
// write pointer again ntear::kGapUs later; the client reports when it began the copy. This file only counts. Pure: no kernel call, so
// mac-gpu/tear1/test/tear_host.cpp compiles it on the host (the includer provides snprintf).
//
// The model (RECON.md section 4): with autorefresh on every TE the DPU fetches rows 0..vd-1 top to bottom in X ns once per period P; the
// fetch is "active" while the write pointer is inside (0, vd) (Linux dpu_hw_intf_disable_autorefresh polls this as "frame transfer
// ongoing"). The copy writes the frame top to bottom inside [S, E] (S: the client's start, before the GPU's; E: the driver's sample, after
// the GPU's end). P comes from the frame count against time, X from the double sample, and the phase from the newest active sample
// (the anchor). Per copy into the memory the pipes fetch ("same"):
//   ov  some fetch overlaps [S, E]: necessary for a torn frame (upper bound);
//   tl  one fetch is active at S and still at E: the copy's write front passes that fetch's read front (lower bound);
//   agree  the model's guess of "active at E" (from the previous anchor) equals the register: the model's own check.
// seen (bits 1 f, 2 l, 4 w, 8 r, 16 src) says which registers moved at all: a probe whose w never moved is blind, not clean.
// tear3 (mac-gpu/tear3/PLAN.md): every kern.s9u_tear write starts a segment (reset): B4b162 accumulated one clock over a 60 Hz
// stretch and two 120 Hz ones and printed P = 19.1 ms, which is no rate the panel ran at.
#pragma once
#include <stdint.h>

namespace s9utear {

enum : uint32_t {kF = 0, kL = 1, kW = 2, kR = 3, kSrc = 4, kFlush = 5, kRegs = 6, kWords = 25};
enum : uint32_t {kFix = 1, kSlot1 = 2, kStart = 4, kOk = 8};   // record flags (NativeTearSlots.h kFlag*)
constexpr uint32_t kRing = 512, kMinPairs = 8, kMinFrames = 120;
typedef unsigned long long ull;

struct Rec {uint32_t seq, flags, target, w2, f2; uint64_t offerUs, startUs, endUs, end2Us; uint32_t o[kRegs], e[kRegs];};
struct Clock {uint64_t f0, t0, f1, t1, pairs, dW, dT, faNs, faFirstNs, kSpan, pRefNs; bool any, anchor;};
struct Bucket {uint64_t n, ok, same, unk, ov, tl, as, ae, agree, judged, act, samples, cs, dUs, wUs; uint32_t seen, last[kRegs]; bool any;};
struct Table {
    uint32_t mode, sets, vdisp, refused, cfg[8];
    uint64_t flips, latchUs, latchMax, late, toBoot;
    Clock c;
    Bucket b[2];   // [0] one slot (the copy into the memory on screen), [1] the two-slot copy
    uint32_t count;
    Rec ring[kRing];
    uint32_t seg;      // tear3: segments started (kern.s9u_tear writes since boot)
    uint64_t segUs;    // tear3: when the current segment started (probe clock, us)
};

// The display driver's words (NativeTearSlots.h pack): seq, flags, target, w2, f2, offer/start/end/end2 as low, high, then o[6], e[6].
inline bool unpack(const uint32_t *w, Rec &r) {
    if (!w) return false;
    r.seq = w[0]; r.flags = w[1]; r.target = w[2]; r.w2 = w[3]; r.f2 = w[4];
    uint64_t t[4];
    for (uint32_t i = 0; i < 4; ++i) t[i] = uint64_t(w[5 + 2 * i]) | uint64_t(w[6 + 2 * i]) << 32;
    r.offerUs = t[0]; r.startUs = t[1]; r.endUs = t[2]; r.end2Us = t[3];
    for (uint32_t i = 0; i < kRegs; ++i) {r.o[i] = w[13 + i]; r.e[i] = w[19 + i];}
    return true;
}
inline bool active(uint32_t w, uint32_t vd) {const uint32_t v = w & 0xffffu; return v > 0 && v < vd;}
inline uint32_t moved(const uint32_t *a, const uint32_t *b) {
    uint32_t m = 0;
    if (a[kF] != b[kF]) m |= 1;
    if (a[kL] != b[kL]) m |= 2;
    if ((a[kW] & 0xffffu) != (b[kW] & 0xffffu)) m |= 4;
    if (a[kR] != b[kR]) m |= 8;
    if (a[kSrc] != b[kSrc]) m |= 16;
    return m;
}
inline int64_t floordiv(int64_t a, int64_t b) {int64_t q = a / b; if ((a % b) && ((a < 0) != (b < 0))) --q; return q;}
// The period: from the fetch starts (anchors) once they span kMinFrames frames, else from the frame count against time (which can be one
// frame off at either end, so its phase drifts by up to a period over the run; the anchors' does not).
inline uint64_t periodNs(const Clock &c) {
    if (c.pRefNs) return c.pRefNs;
    const uint64_t fr = uint32_t(c.f1 - c.f0);
    return fr >= kMinFrames && c.t1 > c.t0 ? (c.t1 - c.t0) * 1000 / fr : 0;
}
inline uint64_t transferNs(const Clock &c, uint32_t vd) {return c.pairs >= kMinPairs && c.dW ? uint64_t(vd) * c.dT * 1000 / c.dW : 0;}
inline void config(Table &T, const uint32_t *cfg, uint32_t vd) {for (uint32_t i = 0; i < 8; ++i) T.cfg[i] = cfg[i]; T.vdisp = vd;}
// A flip of the two-slot copy: kind 0 latched after us, 1 not latched after 50 ms (taken as latched), 2 back to slot 0 for the CPU,
// 3 the two-slot copy refused for good (us = the reason: 1 the boot loader's pipes differ, 2 the pipes left our address, 4 a slot 1
// copy failed).
inline void flip(Table &T, uint32_t us, uint32_t kind) {
    if (kind == 3) {T.refused = us; return;}
    if (kind == 2) {++T.toBoot; return;}
    ++T.flips; T.latchUs += us; if (us > T.latchMax) T.latchMax = us;
    if (kind == 1) ++T.late;
}

// tear3: a segment starts. The clock, both buckets, the ring and the flip counters start over; the switch, the configuration, the
// refusal and the write count stay, so a segment's P, X, buckets and flips come from its own copies only.
inline void reset(Table &T, uint64_t nowUs) {
    T.c = Clock{}; T.b[0] = Bucket{}; T.b[1] = Bucket{}; T.count = 0;
    T.flips = 0; T.latchUs = 0; T.latchMax = 0; T.late = 0; T.toBoot = 0;
    ++T.seg; T.segUs = nowUs;
}

inline void note(Table &T, Rec r) {
    const uint32_t vd = T.vdisp;
    if (!vd || r.endUs < r.offerUs) return;
    if (!(r.startUs >= r.offerUs && r.startUs <= r.endUs)) r.flags &= ~uint32_t(kStart);
    T.ring[T.count % kRing] = r; ++T.count;
    Bucket &B = T.b[(r.flags & kFix) ? 1 : 0];
    Clock &C = T.c;
    ++B.n;
    const bool ok = r.flags & kOk;   // a failed copy wrote an unknown part of the frame: clock only, no verdict
    if (ok) ++B.ok;
    if (B.any) B.seen |= moved(B.last, r.o);
    B.seen |= moved(r.o, r.e);
    for (uint32_t i = 0; i < kRegs; ++i) B.last[i] = r.e[i];
    B.any = true;
    B.samples += 2; B.act += uint64_t(active(r.o[kW], vd)) + uint64_t(active(r.e[kW], vd));
    B.wUs += r.endUs - r.offerUs;
    if (r.flags & kStart) {++B.cs; B.dUs += r.endUs - r.startUs;}
    // The clock: the frame count against time, and the fetch's line rate from the double sample (same frame, both active).
    if (!C.any) {C.f0 = r.e[kF]; C.t0 = r.endUs; C.any = true;}
    C.f1 = r.e[kF]; C.t1 = r.endUs;
    const uint32_t we = r.e[kW] & 0xffffu, w2 = r.w2 & 0xffffu;
    if (r.f2 == r.e[kF] && active(we, vd) && active(w2, vd) && w2 > we && r.end2Us > r.endUs) {
        ++C.pairs; C.dW += w2 - we; C.dT += r.end2Us - r.endUs;
    }
    const uint64_t P = periodNs(C), X = transferNs(C, vd);
    const bool ae = active(we, vd);
    // Judged on the previous anchor, so "agree" is a prediction; the anchor moves to this sample afterwards.
    if (ok && r.e[kSrc] == r.target && !(r.e[kFlush] & 3u)) {
        ++B.same;
        if (ae) ++B.ae;
        if (!(r.flags & kStart) || !P || !X || X > P || !C.anchor) ++B.unk;
        else {
            const int64_t ds = int64_t(r.startUs * 1000) - int64_t(C.faNs), de = int64_t(r.endUs * 1000) - int64_t(C.faNs);
            const int64_t ks = floordiv(ds, int64_t(P)), ke = floordiv(de, int64_t(P));
            const uint64_t ps = uint64_t(ds - ks * int64_t(P)), pe = uint64_t(de - ke * int64_t(P));
            const bool as = ps < X, aem = pe < X;
            ++B.judged;
            if (aem == ae) ++B.agree;
            if (as) ++B.as;
            if (as || ae || ks != ke) ++B.ov;
            if (as && ae && aem && ks == ke) ++B.tl;
        }
    }
    // The anchors: the fetch start of every active sample (offer, end, end + kGapUs), and the period refined from the first one.
    if (X) {
        const uint64_t at[3] = {r.offerUs, r.endUs, r.end2Us};
        const uint32_t ws[3] = {r.o[kW] & 0xffffu, we, w2};
        for (uint32_t i = 0; i < 3; ++i) {
            if (!active(ws[i], vd) || at[i] * 1000 < uint64_t(ws[i]) * X / vd) continue;
            const uint64_t fa = at[i] * 1000 - uint64_t(ws[i]) * X / vd;
            if (!C.anchor) {C.faFirstNs = fa; C.kSpan = 0; C.anchor = true;}
            else if (fa > C.faFirstNs && periodNs(C)) {
                const uint64_t Pu = periodNs(C), k = (fa - C.faFirstNs + Pu / 2) / Pu;
                if (k >= C.kSpan) {C.kSpan = k; if (k >= kMinFrames) C.pRefNs = (fa - C.faFirstNs) / k;}
            }
            if (fa > C.faNs) C.faNs = fa;
        }
    }
}

inline uint32_t clampn(int n, uint32_t cap) {return n < 0 ? 0 : uint32_t(n) >= cap ? cap - 1 : uint32_t(n);}
// BootLog rows ([s9u tear], each under 240 bytes): 0 the switch, clock and flips, 1 the tear check configuration, 2 and 3 the buckets
// that saw a copy. 0: no such row.
inline uint32_t row(const Table &T, uint32_t i, char *out, uint32_t cap) {
    if (!out || !cap) return 0;
    out[0] = 0;
    const Clock &C = T.c;
    if (i == 0 && !T.vdisp && !T.sets && !T.count && !T.mode) return 0;   // never switched on: no row (tear3: boots on, so a row)
    if (i == 0)
        return clampn(snprintf(out, cap, "[s9u tear] v2 m=%u sets=%u seg=%u vd=%u P=%lluns X=%lluns pairs=%llu frames=%llu flips=%llu "
                               "latch=%llu/%lluus late=%llu boot=%llu ref=%u recs=%u", T.mode, T.sets, T.seg, T.vdisp, (ull)periodNs(C),
                               (ull)transferNs(C, T.vdisp), (ull)C.pairs, (ull)uint32_t(C.f1 - C.f0), (ull)T.flips,
                               (ull)(T.flips ? T.latchUs / T.flips : 0), (ull)T.latchMax, (ull)T.late, (ull)T.toBoot, T.refused,
                               T.count), cap);
    if (i == 1 && !T.vdisp) return 0;
    if (i == 1)
        return clampn(snprintf(out, cap, "[s9u tear] v1 cfg te=%x sync=%x h=%x init=%x th=%x start=%x rd=%x ar=%x", T.cfg[0], T.cfg[1],
                               T.cfg[2], T.cfg[3], T.cfg[4], T.cfg[5], T.cfg[6], T.cfg[7]), cap);
    if (i == 2 || i == 3) {
        const Bucket &B = T.b[i - 2];
        if (!B.n) return 0;
        return clampn(snprintf(out, cap, "[s9u tear] v1 b=%u n=%llu ok=%llu same=%llu unk=%llu ov=%llu tl=%llu as=%llu ae=%llu "
                               "agree=%llu/%llu act=%llu/%llu D=%lluus W=%lluus cs=%llu seen=%x", i - 2, (ull)B.n, (ull)B.ok, (ull)B.same,
                               (ull)B.unk, (ull)B.ov, (ull)B.tl, (ull)B.as, (ull)B.ae, (ull)B.agree, (ull)B.judged, (ull)B.act,
                               (ull)B.samples, (ull)(B.cs ? B.dUs / B.cs : 0), (ull)(B.n ? B.wUs / B.n : 0), (ull)B.cs, B.seen), cap);
    }
    return 0;
}
// kern.s9u_teard: "now=", the rows, then the newest copies oldest first, one "r" line each: seq flags target offer start end end2 w2 f2,
// then o[0..5] and e[0..5] in hex (mac-gpu/tear1/ana/tearread.py reads it). Returns the bytes written, without the terminating NUL.
inline uint32_t dump(const Table &T, char *out, uint32_t cap, uint64_t nowUs) {
    if (!out || cap < 1024) return 0;
    uint32_t at = clampn(snprintf(out, cap, "now=%llu\n", (ull)nowUs), cap);
    at += clampn(snprintf(out + at, cap - at, "seg=%u t0=%llu\n", T.seg, (ull)T.segUs), cap - at);   // tear3
    for (uint32_t i = 0; i < 4; ++i) {
        if (cap - at < 320) break;
        const uint32_t n = row(T, i, out + at, cap - at - 2);
        if (n) {at += n; out[at++] = '\n'; out[at] = 0;}
    }
    const uint32_t have = T.count < kRing ? T.count : kRing;
    for (uint32_t k = 0; k < have; ++k) {
        if (cap - at < 320) break;
        const Rec &r = T.ring[(T.count - have + k) % kRing];
        at += clampn(snprintf(out + at, cap - at, "r %u %x %x %llu %llu %llu %llu %x %x %x %x %x %x %x %x %x %x %x %x %x %x\n", r.seq,
                              r.flags, r.target, (ull)r.offerUs, (ull)r.startUs, (ull)r.endUs, (ull)r.end2Us, r.w2, r.f2, r.o[0], r.o[1],
                              r.o[2], r.o[3], r.o[4], r.o[5], r.e[0], r.e[1], r.e[2], r.e[3], r.e[4], r.e[5]), cap - at);
    }
    return at;
}

}  // namespace s9utear
