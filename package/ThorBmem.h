// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom display buffer, round T43 (boot argument thor-bmem=1, default 0): the record DarwinBoot hands over in
// /chosen/darwinboot-bdisp-buffer (base, size; u64 little-endian; DarwinBootPkg/Driver/BdispBuffer.h in
// patches-external/DarwinBoot), its validation, the test pattern, the sample set and the boot-log rows, as pure functions. No
// device access and no kernel headers; host-tested by ThorBmemTests.cpp. C and C++ (BootLog.c includes it with THOR_BMEM_ROWS).
// The probe (ThorBmem.cpp) touches only DRAM: no display controller, DSI, panel power, PMIC/SPMI, regulator, SMMU, GCC or RPMh.
#ifndef THOR_BMEM_H
#define THOR_BMEM_H
#include <stdint.h>
#ifndef THOR_BMEM_CONST
#define THOR_BMEM_CONST
#endif

// ---- The buffer: 1080 x 4 bytes = 4320-byte rows, 1240 rows = 0x51BD00, rounded up to 16 KiB (the kernel page). Must equal
// BdispBuffer.h DARWIN_BDISP_SIZE. ----
#define THOR_BMEM_SIZE 0x51C000ull
#define THOR_BMEM_ALIGN 0x4000ull
#define THOR_BMEM_LIMIT 0x100000000ull        // the buffer ends at or below 4 GiB
// Static allow-list: the only physical range the probe may map lies in the low DRAM bank below 4 GiB (dts/thor.dts memory
// 0x80000000; dram-base of the ADT), and it is exactly the validated record.
#define THOR_BMEM_DRAM_LO 0x80000000ull
#define THOR_BMEM_SPLASH_BASE 0xB8000000ull   // splash_region (dts/thor.dts): GOP framebuffer + firmware BSData behind it
#define THOR_BMEM_SPLASH_SIZE 0x2B00000ull
#define THOR_BMEM_MAX_TABLE 64u               // kept / outside entries read from /chosen
#define THOR_BMEM_START_MS 40000u             // uptime when the probe validates and maps
#define THOR_BMEM_RECHECK_MS 10000u           // second read of the samples, after this many ms
#define THOR_BMEM_STEP 256u                   // one sample per this many bytes, plus every word of the first and last 4 KiB
                                              // and the last word of every 4 KiB page
#if defined(__cplusplus)
static_assert(THOR_BMEM_SIZE == 0x51C000ull && THOR_BMEM_SIZE >= 4320ull * 1240ull && (THOR_BMEM_SIZE & (THOR_BMEM_ALIGN - 1)) == 0,
              "buffer size");
static_assert((THOR_BMEM_STEP & 3u) == 0 && THOR_BMEM_STEP <= 4096u, "at least one sample per 4 KiB");
#endif

// ---- Why the probe refuses (bits of TBM_WHY). ----
#define THOR_BMEM_WHY_NOREC   0x0001u   // no /chosen/darwinboot-bdisp-buffer, or its length is not 16
#define THOR_BMEM_WHY_ZERO    0x0002u   // the record is zero: DarwinBoot did not verify the buffer
#define THOR_BMEM_WHY_SIZE    0x0004u   // size != THOR_BMEM_SIZE
#define THOR_BMEM_WHY_ALIGN   0x0008u   // base not 16 KiB aligned
#define THOR_BMEM_WHY_LIMIT   0x0010u   // ends above 4 GiB, wraps, or starts below the low DRAM bank
#define THOR_BMEM_WHY_SPLASH  0x0020u   // overlaps the splash region
#define THOR_BMEM_WHY_KEPT    0x0040u   // overlaps a darwinboot-memory-outside-kept range
#define THOR_BMEM_WHY_OUTSIDE 0x0080u   // overlaps a darwinboot-memory-outside entry (free memory XNU may adopt)
#define THOR_BMEM_WHY_WINDOW  0x0100u   // overlaps the kernel window
#define THOR_BMEM_WHY_NOWIN   0x0200u   // no window: darwinboot-memory-size missing or zero, or no physical base
#define THOR_BMEM_WHY_RUN     0x0400u   // overlaps a run the kernel adopted (arm_vm_outside_range)
#define THOR_BMEM_WHY_MANAGED 0x0800u   // a page of it is a kernel-managed page (pmap_valid_page)
#define THOR_BMEM_WHY_TABLE   0x1000u   // a kept or outside table is malformed (length not a multiple of 16, or too long)

static inline int thor_bmem_overlap(uint64_t a, uint64_t as, uint64_t b, uint64_t bs) {
    if (!as || !bs) return 0;
    const uint64_t ae = as > ~0ull - a ? ~0ull : a + as;
    const uint64_t be = bs > ~0ull - b ? ~0ull : b + bs;
    return a < be && b < ae;
}

static inline uint64_t thor_bmem_u64(const uint8_t *p) {
    uint64_t v = 0;
    for (unsigned i = 0; i < 8; ++i) v |= (uint64_t)p[i] << (8u * i);
    return v;
}

// The facts the validation reads, gathered by ThorBmem.cpp from /chosen and the kernel.
struct thor_bmem_in {
    int have_record;          // the property exists
    uint32_t record_len;      // its length
    uint64_t base, size;      // the record
    uint64_t win_base;        // gPhysBase
    uint64_t win_size;        // gPhysSize
    uint64_t db_mem_size;     // /chosen/darwinboot-memory-size, 0 when missing
    const uint8_t *kept; uint32_t kept_len;        // /chosen/darwinboot-memory-outside-kept, (base, size) pairs
    const uint8_t *outside; uint32_t outside_len;  // /chosen/darwinboot-memory-outside
    const uint64_t *runs; uint32_t nruns;          // arm_vm_outside_range: base, end pairs
    int (*managed)(void *ctx, uint64_t pa);        // pmap_valid_page of the page at pa; may be 0
    void *ctx;
    uint64_t page;                                 // kernel page size for the managed walk
};

static inline uint32_t thor_bmem_table_why(const uint8_t *t, uint32_t len, uint64_t base, uint64_t size, uint32_t bit) {
    uint32_t why = 0;
    if (len % 16u || len > 16u * THOR_BMEM_MAX_TABLE) return THOR_BMEM_WHY_TABLE;
    for (uint32_t i = 0; t && i + 16u <= len; i += 16u)
        if (thor_bmem_overlap(base, size, thor_bmem_u64(t + i), thor_bmem_u64(t + i + 8))) why |= bit;
    return why;
}

// 0 = the record names exactly the buffer, at a place nothing else owns. Every check runs, so the bits say all that is wrong.
static inline uint32_t thor_bmem_validate(const struct thor_bmem_in *in) {
    if (!in->have_record || in->record_len != 16u) return THOR_BMEM_WHY_NOREC;
    const uint64_t base = in->base, size = in->size;
    if (!base && !size) return THOR_BMEM_WHY_ZERO;
    uint32_t why = 0;
    if (size != THOR_BMEM_SIZE) why |= THOR_BMEM_WHY_SIZE;
    if (base & (THOR_BMEM_ALIGN - 1)) why |= THOR_BMEM_WHY_ALIGN;
    if (!size || base < THOR_BMEM_DRAM_LO || base > THOR_BMEM_LIMIT || size > THOR_BMEM_LIMIT - base) why |= THOR_BMEM_WHY_LIMIT;
    if (thor_bmem_overlap(base, size, THOR_BMEM_SPLASH_BASE, THOR_BMEM_SPLASH_SIZE)) why |= THOR_BMEM_WHY_SPLASH;
    why |= thor_bmem_table_why(in->kept, in->kept_len, base, size, THOR_BMEM_WHY_KEPT);
    why |= thor_bmem_table_why(in->outside, in->outside_len, base, size, THOR_BMEM_WHY_OUTSIDE);
    if (!in->win_base || (!in->win_size && !in->db_mem_size)) why |= THOR_BMEM_WHY_NOWIN;
    if (thor_bmem_overlap(base, size, in->win_base, in->win_size) || thor_bmem_overlap(base, size, in->win_base, in->db_mem_size))
        why |= THOR_BMEM_WHY_WINDOW;
    for (uint32_t i = 0; in->runs && i < in->nruns; ++i) {
        const uint64_t b = in->runs[2u * i], e = in->runs[2u * i + 1u];
        if (e > b && thor_bmem_overlap(base, size, b, e - b)) why |= THOR_BMEM_WHY_RUN;
    }
    // The managed walk only over a range that already passed the address checks (never a page walk of a wrapped range).
    if (!why && in->managed && in->page) {
        for (uint64_t off = 0; off < size; off += in->page)
            if (in->managed(in->ctx, base + off)) {why |= THOR_BMEM_WHY_MANAGED; break;}
    }
    return why;
}

// The static allow-list of the one map helper: the size is the buffer's, the address is the validated one, in the low bank.
static inline int thor_bmem_map_ok(uint64_t pa, uint64_t size, uint64_t validated, uint32_t why) {
    return why == 0 && validated != 0 && pa == validated && size == THOR_BMEM_SIZE && !(pa & (THOR_BMEM_ALIGN - 1)) &&
           pa >= THOR_BMEM_DRAM_LO && pa <= THOR_BMEM_LIMIT - THOR_BMEM_SIZE &&
           !thor_bmem_overlap(pa, size, THOR_BMEM_SPLASH_BASE, THOR_BMEM_SPLASH_SIZE);
}
// The store guard: a whole aligned word inside the buffer.
static inline int thor_bmem_off_ok(uint64_t off) {return !(off & 3u) && off <= THOR_BMEM_SIZE - 4u;}

// The pattern: a word that differs from its neighbours, from the same offset in other 4 KiB pages, and from zero/all-ones fill.
static inline uint32_t thor_bmem_pattern(uint64_t off) {
    const uint32_t w = (uint32_t)(off >> 2);
    return (w * 2654435761u) ^ 0x5bd1e995u ^ ((uint32_t)(off >> 12) * 0x01000193u);
}
// Whether the readback samples the word at off.
static inline int thor_bmem_is_sample(uint64_t off) {
    return off < 4096u || off >= THOR_BMEM_SIZE - 4096u || off % THOR_BMEM_STEP == 0 || off % 4096u == 4092u;
}

// ---- Round B5 (thor-bdisp=7): the same record, validated by thor_bmem_validate, mapped only through the same thor_bmem_map_ok map site,
// filled with the ThorBcard.h test card, cleaned to PoC, verified through the uncached view, then sealed: from then on (whether or not
// ThorBdsi.cpp's SRC0 store ever happens) ThorBmem.cpp neither stores to nor unmaps nor releases the buffer until reboot, because neither
// FLUSH nor the timing engine off proves the DMA stopped reading it. thor_bmem_b5_run is the order over callbacks (ThorBmem.cpp: mapBuf,
// store, clean_dcache, loads); host-tested by ThorBmemTests.cpp. A failure before the seal unmaps and returns a why bit; nothing was
// stored to a device. ----
#include "ThorBcard.h"
#if defined(__cplusplus)
static_assert(THOR_BCARD_MAP_BYTES <= THOR_BMEM_SIZE && THOR_BMEM_SIZE - THOR_BCARD_MAP_BYTES < 0x4000u && THOR_BCARD_BYTES <= THOR_BMEM_SIZE,
              "the card fits the record's buffer");
#endif
#define THOR_BMEM_B5_WHY_EXCL   0x00010000u   // thor-bmem is also set (its probe writes the same buffer): B5 refuses
#define THOR_BMEM_B5_WHY_CMAP   0x00020000u   // cacheable map failed or refused (thor_bmem_map_ok)
#define THOR_BMEM_B5_WHY_FILL   0x00040000u   // a card store refused
#define THOR_BMEM_B5_WHY_CLEAN  0x00080000u   // clean to PoC unavailable or failed
#define THOR_BMEM_B5_WHY_UMAP   0x00100000u   // uncached map failed or refused
#define THOR_BMEM_B5_WHY_VERIFY 0x00200000u   // a sample differs from the card (uncached or cacheable read)
#define THOR_BMEM_B5_WHY_AGAIN  0x00400000u   // already ran this boot (sealed or refused): never twice
#define THOR_BMEM_B5_WHY_NOIMPL 0x00800000u   // ThorBmem.o's B5 entry missing (weak import)
// The verify samples, inside the card's 0x51BD00 bytes: every word of the first and the last row, the first and last word of every row,
// one word per 256 bytes and the last word of every 4 KiB page.
static inline int thor_bmem_b5_is_sample(uint64_t off) {
    if ((off & 3u) || off >= THOR_BCARD_BYTES) return 0;
    const uint64_t col = off % THOR_BCARD_STRIDE;
    return off < THOR_BCARD_STRIDE || off >= THOR_BCARD_BYTES - THOR_BCARD_STRIDE || col == 0u || col == THOR_BCARD_STRIDE - 4u ||
           off % 256u == 0u || off % 4096u == 4092u;
}
static inline uint32_t thor_bmem_b5_expect(uint64_t off) {
    return thor_bcard_pixel((uint32_t)((off % THOR_BCARD_STRIDE) / 4u), (uint32_t)(off / THOR_BCARD_STRIDE));
}
struct thor_bmem_b5_ops {
    int (*map)(void *ctx, int cached);                     // map the validated record (cached 1: kIOMapCopybackCache, 0: kIOMapInhibitCache)
    void (*unmap)(void *ctx, int cached);                  // only before the seal
    int (*store)(void *ctx, uint64_t off, uint32_t value); // through the cacheable view; refuses once sealed
    int (*clean)(void *ctx);                               // the cacheable view to PoC, then dsb
    uint32_t (*load)(void *ctx, int cached, uint64_t off);
    void (*seal)(void *ctx);                               // keep the uncached view; no store, unmap or release until reboot
};
// st: TB5_B_* of the B5 buffer stats (samples, bad uncached, first bad offset / value, bad cacheable). Returns 0 and *pa once sealed.
enum {THOR_BMEM_B5_SAMPLES, THOR_BMEM_B5_BAD, THOR_BMEM_B5_BAD_OFF, THOR_BMEM_B5_BAD_VAL, THOR_BMEM_B5_CBAD, THOR_BMEM_B5_NST};
static inline uint32_t thor_bmem_b5_run(const struct thor_bmem_b5_ops *o, void *ctx, const struct thor_bmem_in *in, uint32_t *st, uint64_t *pa) {
    *pa = 0;
    uint32_t why = thor_bmem_validate(in);
    if (why) return why;
    if (!o->map(ctx, 1)) return THOR_BMEM_B5_WHY_CMAP;
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y)
        for (uint32_t x = 0; x < THOR_BCARD_W; ++x)
            if (!o->store(ctx, (uint64_t)y * THOR_BCARD_STRIDE + 4u * x, thor_bcard_pixel(x, y))) {o->unmap(ctx, 1); return THOR_BMEM_B5_WHY_FILL;}
    if (!o->clean(ctx)) {o->unmap(ctx, 1); return THOR_BMEM_B5_WHY_CLEAN;}
    uint32_t n = 0, cbad = 0, bad = 0;
    for (uint64_t off = 0; off < THOR_BCARD_BYTES; off += 4u)
        if (thor_bmem_b5_is_sample(off) && o->load(ctx, 1, off) != thor_bmem_b5_expect(off)) ++cbad;
    st[THOR_BMEM_B5_CBAD] = cbad;
    o->unmap(ctx, 1);                                      // the cacheable view goes before the uncached one is made (no alias kept)
    if (!o->map(ctx, 0)) return THOR_BMEM_B5_WHY_UMAP;
    for (uint64_t off = 0; off < THOR_BCARD_BYTES; off += 4u) {
        if (!thor_bmem_b5_is_sample(off)) continue;
        ++n;
        const uint32_t v = o->load(ctx, 0, off);
        if (v != thor_bmem_b5_expect(off)) {
            if (!bad) {st[THOR_BMEM_B5_BAD_OFF] = (uint32_t)off; st[THOR_BMEM_B5_BAD_VAL] = v;}
            ++bad;
        }
    }
    st[THOR_BMEM_B5_SAMPLES] = n; st[THOR_BMEM_B5_BAD] = bad;
    if (bad || cbad || !n) {o->unmap(ctx, 0); return THOR_BMEM_B5_WHY_VERIFY;}
    o->seal(ctx);
    *pa = in->base;
    return 0;
}

// ---- Round B7b (thor-bdisp=9 with legacy-second=1, T52): the second display's frames into the sealed buffer while the panel is lit.
// Source: the second instance's kernel buffer (ThorSecond.h rec->buf_va), the landscape picture 1240 x 1080 BGRA (bytes B, G, R, A; word
// A << 24 | R << 16 | G << 8 | B). Destination: the sealed record's cacheable view (ThorBmem.cpp gB5c, mapped only through mapBuf /
// thor_bmem_map_ok), portrait 1080 x 1240 XBGR8888 (bytes R, G, B, X) as the card. Native pixel (x, y) shows view pixel
// thor_bcard_native_to_view(x, y) = (y, 1079 - x) (T46/T47, measured), so native (x, y) takes source (vx = y, vy = 1079 - x). The loop
// runs over native rows in tiles of THOR_BMEM_B7_TILE rows (one 64-byte line of the source row = 16 native rows), all 1080 x of a tile
// before the next: every source line is read once, the stores of a tile fill 16 native rows. R and B swap, alpha dropped (X = 0, as the
// card). Every store lands at y * THOR_BCARD_STRIDE + 4 * x with y < THOR_BCARD_H and x < THOR_BCARD_W, inside the card's 0x51BD00 bytes
// of the buffer; the call refuses (stores nothing) unless dst_bytes covers them and the source holds 1080 rows of src_stride bytes.
// stop(ctx) is asked before every tile: nonzero ends the blit there (the undo started). Returns the native rows written (THOR_BCARD_H =
// the whole frame), -1 refused. ----
#define THOR_BMEM_B7_VIEW_W 1240u
#define THOR_BMEM_B7_VIEW_H 1080u
#define THOR_BMEM_B7_TILE 16u
#if defined(__cplusplus)
static_assert(THOR_BMEM_B7_VIEW_W == THOR_BCARD_VIEW_W && THOR_BMEM_B7_VIEW_H == THOR_BCARD_VIEW_H, "B7 view = the card's view");
#endif
static inline uint32_t thor_bmem_b7_pixel(uint32_t bgra) {return (bgra & 0xffu) << 16 | (bgra & 0xff00u) | ((bgra >> 16) & 0xffu);}
// FNV-1a over the card's bytes of the buffer (the B7 row's scanout hash; byte order as GopFramebuffer nls_fnv1a).
static inline uint32_t thor_bmem_b7_fnv(const volatile uint8_t *p, uint64_t bytes) {
    uint32_t h = 2166136261u;
    for (uint64_t i = 0; p && i < bytes; ++i) h = (h ^ p[i]) * 16777619u;
    return h;
}
// The throttle: a blit of copy n is due when n is a copy not yet blitted and THOR_BMEM_B7_MIN_US passed since the last blit began (or
// none did): at most 30 blits/s (T52; T56: thor_bmem_b7_due_us with the thor-b7-hz cap, default 60). Copies that arrive faster are not blitted (thor_bmem_b7_skipped counts them at the next blit).
#define THOR_BMEM_B7_MIN_US 33334u
#define THOR_BMEM_B7_POLL_MS 4u
static inline int thor_bmem_b7_due(uint32_t n, uint32_t last_n, uint64_t now_us, uint64_t last_us, int blitted) {
    return n != 0u && n != last_n && (!blitted || now_us - last_us >= THOR_BMEM_B7_MIN_US);
}
// T56: the cap from boot argument thor-b7-hz (absent or 0: 60; at most 60; 1..60 blits/s): the shortest us between two blit starts.
#define THOR_BMEM_B7_HZ_DEFAULT 60u
#define THOR_BMEM_B7_HZ_MAX 60u
static inline uint32_t thor_bmem_b7_min_us(int has, uint32_t hz) {
    if (!has || !hz) hz = THOR_BMEM_B7_HZ_DEFAULT;
    if (hz > THOR_BMEM_B7_HZ_MAX) hz = THOR_BMEM_B7_HZ_MAX;
    return (1000000u + hz - 1u) / hz;
}
// T56: due with the cap in us (min_us 0: THOR_BMEM_B7_MIN_US, the T52 30/s).
static inline int thor_bmem_b7_due_us(uint32_t n, uint32_t last_n, uint64_t now_us, uint64_t last_us, int blitted, uint32_t min_us) {
    return n != 0u && n != last_n && (!blitted || now_us - last_us >= (min_us ? min_us : THOR_BMEM_B7_MIN_US));
}
// T56: how long the thread waits when no blit is due. A copy waiting for the cap: until the cap passes (ms, rounded up, at least 1).
// No copy: until the next copy wakes it, at most THOR_BMEM_B7_IDLE_MS (the fallback when a wake-up is lost).
#define THOR_BMEM_B7_IDLE_MS 100u
static inline uint32_t thor_bmem_b7_wait_ms(uint32_t n, uint32_t last_n, uint64_t now_us, uint64_t last_us, int blitted, uint32_t min_us) {
    if (n == last_n || !n) return THOR_BMEM_B7_IDLE_MS;
    const uint32_t cap = min_us ? min_us : THOR_BMEM_B7_MIN_US;
    const uint64_t gone = blitted && now_us >= last_us ? now_us - last_us : cap;
    const uint64_t left = gone >= cap ? 0u : cap - gone;
    const uint32_t ms = (uint32_t)((left + 999u) / 1000u);
    return ms ? ms : 1u;
}
static inline uint32_t thor_bmem_b7_skipped(uint32_t n, uint32_t last_n) {return n - last_n > 1u ? n - last_n - 1u : 0u;}
#define THOR_BMEM_B7_FNV_EVERY 60u
// The B7 words (the caller's IOMallocZero'd record: ThorBdsi.h TB7, THOR_BMEM_B7_WORDS words; ThorBmem.cpp keeps no static of its own).
enum {
    B7W_STATE,     // 0 not started; 1 thread running; 2 stopped (undo started) and out; -1 refused (B7W_WHY)
    B7W_WHY,       // THOR_BMEM_B7_WHY_*
    B7W_ONCE,      // start claimed (compare-exchange)
    B7W_STOP,      // set once by thor_bmem_b7_stop: the blit ends at its next tile and never runs again
    B7W_RUN,       // 1 while the thread may store (cleared after its last store)
    B7W_BLITS, B7W_SKIP, B7W_PART, B7W_LAST_US, B7W_MAX_US, B7W_CLEAN_US, B7W_CERR, B7W_FNV, B7W_FNV_AT, B7W_FNV_N, B7W_SEEN,
    B7W_T_FIRST_MS, B7W_T_STOP_MS, B7W_STOP_WAIT_MS, B7W_WAIT_SECOND,
    // T54: blitted pixels (64-bit, lo / hi), blit us summed, blits of a part of the frame (the second display's damage), copies whose
    // damage was empty (nothing blitted); the longest wait of any blit (from the last poll that had not seen its copy to the blit's
    // start: the throttle plus the thread's lateness); the phases of the longest blit (us = copy + clean, as T52): copy (the
    // rotation), clean, its longest 16-row tile, its native rows; the longest poll overshoot (how much later than asked an
    // IOSleep(THOR_BMEM_B7_POLL_MS) returned).
    B7W_PX_LO, B7W_PX_HI, B7W_SUM_US, B7W_DIRTY, B7W_NOOP, B7W_MAX_WAIT, B7W_MAX_COPY, B7W_MAX_CLEAN, B7W_MAX_TILE, B7W_MAX_ROWS, B7W_SLEEP_OVER,
    // T56 (thor_bmem_b7_start sets HZ / MIN_US before the thread starts): the cap, waits that ended by a copy's wake-up, by the timeout,
    // the thread's priority, the wait mechanism (1 semaphore, 0 none: IOSleep polling as T54), the longest wake-up latency (us from the
    // copy's signal to the thread running)
    B7W_HZ, B7W_MIN_US, B7W_WAKES, B7W_TMOS, B7W_PRI, B7W_EVENT, B7W_MAX_LAT,
    B7W_USED
};
#define THOR_BMEM_B7_WORDS 40u
#if defined(__cplusplus)
static_assert(B7W_USED <= THOR_BMEM_B7_WORDS, "B7 words");
#endif
#define THOR_BMEM_B7_WHY_ARG    0x01u   // not thor-bdisp=9 with legacy-second=1
#define THOR_BMEM_B7_WHY_SEAL   0x02u   // the buffer is not sealed (B5 prepare did not pass): nothing to blit into
#define THOR_BMEM_B7_WHY_VIEW   0x04u   // the cacheable view could not be made (mapBuf refused or failed)
#define THOR_BMEM_B7_WHY_THREAD 0x08u   // no kernel thread
#define THOR_BMEM_B7_WHY_AGAIN  0x10u   // already started this boot
#define THOR_BMEM_B7_WHY_SRC    0x40u   // the second display's buffer did not pass thor_bmem_b7_rotate's bounds (nothing stored; the thread ends)
#define THOR_BMEM_B7_WHY_STOP   0x20u   // the undo had started before the start
// The blit loop (ThorBmem.cpp b7Thread runs it on its own kernel thread; the host tests drive it with a model clock). io: the second
// display's state (its buffer and copy count; src 0 while it is not up), the destination (the sealed record's cacheable view, its size),
// clean to PoC, the clock and the sleep. Ends (and never stores again) once w[B7W_STOP] is set, after a source refused by
// thor_bmem_b7_rotate, or after max_polls (host tests; 0 = until stopped). Returns the polls made.
struct thor_bmem_b7_io {
    void (*source)(void *ctx, const volatile uint32_t **src, uint32_t *bytes, uint32_t *stride, uint32_t *copies);
    volatile uint32_t *(*dst)(void *ctx, uint64_t *bytes);
    int (*clean)(void *ctx);
    uint64_t (*now_us)(void *ctx);
    void (*sleep_ms)(void *ctx, uint32_t ms);
    void *ctx;
    // T54: the view rectangle the second display changed in copies last+1 .. n (ThorSecond.h thor_second_dmg_since, packed x | y << 16 |
    // w << 32 | h << 48; 0 = nothing; null = always the whole frame), and the clean of a byte range of the destination (null: clean()).
    uint64_t (*damage)(void *ctx, uint32_t last, uint32_t n);
    int (*clean_range)(void *ctx, uint64_t off, uint64_t len);
    // T56: wait at most ms for the next copy's wake-up (ThorSecond's copy event signals it); 1 woken, 0 timed out. Null: sleep_ms
    // polling every THOR_BMEM_B7_POLL_MS as T54. *lat_us: us from the copy's wake-up to the thread running (woken only).
    int (*wait)(void *ctx, uint32_t ms, uint32_t *lat_us);
    // T63: the source buffer's gate (ThorSecond.h thor_second_gate_try): enter returns 0 while a copy is inside (waited: us since the first
    // refusal; force: enter anyway); leave after the last read of the source. Null: no gate (T56).
    int (*enter)(void *ctx, uint32_t waited, int force);
    void (*leave)(void *ctx);
};
#define THOR_BMEM_B7_GATE_US 30000u   // the longest a blit waits for a copy to leave (T58b: a copy takes 2.6-13.9 ms), then it blits anyway
#define THOR_BMEM_B7_GATE_MS 2u       // one wait between two tries (the copy's end wakes it sooner)
// ---- T54: the blit of the changed part only. A view rectangle (the second display's damage, landscape 1240 x 1080) is the native
// rectangle x in [1080 - vy - vh, 1080 - vy), y in [vx, vx + vw) (the inverse of thor_bcard_native_to_view: native (x, y) shows view
// (y, 1079 - x)). thor_bmem_b7_rotate_rect stores only those native pixels, tile by tile (16 native rows), with the same source and
// destination bounds as thor_bmem_b7_rotate and the same pixel; stop(ctx) before each tile; tile_us (may be null) gets the longest tile
// (now: the clock, may be null). Returns the native rows written (y1 - y0 = the whole rectangle), -1 refused (nothing stored). ----
struct thor_bmem_b7_nrect {uint32_t x0, x1, y0, y1;};
#define THOR_BMEM_B7_FULL ((uint64_t)THOR_BMEM_B7_VIEW_W << 32 | (uint64_t)THOR_BMEM_B7_VIEW_H << 48)
static inline int thor_bmem_b7_native_rect(uint64_t view, struct thor_bmem_b7_nrect *n) {
    const uint32_t vx = (uint32_t)(view & 0x7fffu), vy = (uint32_t)((view >> 16) & 0x7fffu);
    const uint32_t vw = (uint32_t)((view >> 32) & 0x7fffu), vh = (uint32_t)((view >> 48) & 0x7fffu);
    if (!n || !vw || !vh || vx >= THOR_BMEM_B7_VIEW_W || vy >= THOR_BMEM_B7_VIEW_H || vw > THOR_BMEM_B7_VIEW_W - vx || vh > THOR_BMEM_B7_VIEW_H - vy) return 0;
    n->y0 = vx; n->y1 = vx + vw; n->x0 = THOR_BCARD_W - vy - vh; n->x1 = THOR_BCARD_W - vy;
    return 1;
}
static inline int thor_bmem_b7_rotate_rect(volatile uint32_t *dst, uint64_t dst_bytes, const volatile uint32_t *src, uint64_t src_bytes,
                                           uint32_t src_stride, const struct thor_bmem_b7_nrect *r, int (*stop)(void *ctx), void *ctx,
                                           uint64_t (*now)(void *ctx), void *now_ctx, uint32_t *tile_us) {
    if (!dst || !src || !r || dst_bytes < THOR_BCARD_BYTES || (src_stride & 3u) || src_stride < THOR_BMEM_B7_VIEW_W * 4u ||
        (uint64_t)src_stride * (THOR_BMEM_B7_VIEW_H - 1u) + THOR_BMEM_B7_VIEW_W * 4u > src_bytes ||
        r->x0 >= r->x1 || r->x1 > THOR_BCARD_W || r->y0 >= r->y1 || r->y1 > THOR_BCARD_H) return -1;
    const uint64_t sw = src_stride / 4u, dw = THOR_BCARD_STRIDE / 4u;
    uint32_t rows = 0, longest = 0;   // unsigned: the kernel build's -fsanitize=signed-integer-overflow (minimal) would add a ubsan call
    uint64_t t = now ? now(now_ctx) : 0u;
    for (uint32_t y0 = r->y0; y0 < r->y1; y0 += THOR_BMEM_B7_TILE) {
        if (stop && stop(ctx)) break;
        const uint32_t n = r->y1 - y0 < THOR_BMEM_B7_TILE ? r->y1 - y0 : THOR_BMEM_B7_TILE;
        for (uint32_t x = r->x0; x < r->x1; ++x) {
            const volatile uint32_t *s = src + (uint64_t)(THOR_BCARD_W - 1u - x) * sw + y0;   // view row vy = 1079 - x, columns vx = y0..
            volatile uint32_t *d = dst + (uint64_t)y0 * dw + x;
            for (uint32_t i = 0; i < n; ++i) d[(uint64_t)i * dw] = thor_bmem_b7_pixel(s[i]);
        }
        rows += n;
        if (now) {const uint64_t t2 = now(now_ctx); const uint64_t d = t2 - t; if (d > longest) longest = d > 0xffffffffull ? 0xffffffffu : (uint32_t)d; t = t2;}
    }
    if (tile_us) *tile_us = longest;
    return (int)rows;
}
// The whole frame (T52's blit): the rectangle that is the card. Returns 1240 when it completed, fewer when stop cut it short, -1 refused.
static inline int thor_bmem_b7_rotate(volatile uint32_t *dst, uint64_t dst_bytes, const volatile uint32_t *src, uint64_t src_bytes,
                                      uint32_t src_stride, int (*stop)(void *ctx), void *ctx) {
    const struct thor_bmem_b7_nrect all = {0u, THOR_BCARD_W, 0u, THOR_BCARD_H};
    return thor_bmem_b7_rotate_rect(dst, dst_bytes, src, src_bytes, src_stride, &all, stop, ctx, 0, 0, 0);
}
static inline int thor_bmem_b7_stopped(void *w) {return __atomic_load_n((uint32_t *)w + B7W_STOP, __ATOMIC_ACQUIRE) != 0u;}
static inline uint32_t thor_bmem_b7_loop(volatile uint32_t *w, const struct thor_bmem_b7_io *io, uint32_t max_polls) {
    void *const wv = (void *)(uintptr_t)w;
    uint32_t last_n = 0, polls = 0;
    uint64_t last_us = 0, pend_at = 0, slept_at = 0, prev_poll = 0;
    uint32_t slept_ms = 0;
    int blitted = 0, pending = 0;
    uint64_t gate_at = 0;
    while (!thor_bmem_b7_stopped(wv) && (!max_polls || polls < max_polls)) {
        ++polls;
        const volatile uint32_t *src = 0;
        uint32_t sbytes = 0, sstride = 0, n = 0;
        io->source(io->ctx, &src, &sbytes, &sstride, &n);
        if (!src) {w[B7W_WAIT_SECOND] = w[B7W_WAIT_SECOND] + 1u; io->sleep_ms(io->ctx, 100u); slept_ms = 0; continue;}
        const uint64_t t0 = io->now_us(io->ctx);
        if (slept_ms) {   // T54: how much later than asked the last poll's sleep returned
            const uint64_t over = t0 - slept_at > (uint64_t)slept_ms * 1000u ? t0 - slept_at - (uint64_t)slept_ms * 1000u : 0u;
            if (over > w[B7W_SLEEP_OVER]) w[B7W_SLEEP_OVER] = over > 0xffffffffull ? 0xffffffffu : (uint32_t)over;
            slept_ms = 0;
        }
        // T54: wait = from the last poll that did not see this copy yet (it arrived after that poll) to the blit's start
        if (n != last_n && !pending) {pending = 1; pend_at = prev_poll ? prev_poll : t0;}
        prev_poll = t0;
        const uint32_t min_us = w[B7W_MIN_US];
        if (!thor_bmem_b7_due_us(n, last_n, t0, last_us, blitted, min_us)) {
            if (!io->wait) {slept_at = t0; slept_ms = THOR_BMEM_B7_POLL_MS; io->sleep_ms(io->ctx, THOR_BMEM_B7_POLL_MS); continue;}
            // T56: wait for the next copy (or the cap); overshoot is measured only for a wait that had a copy pending (the cap's timer)
            const uint32_t ms = thor_bmem_b7_wait_ms(n, last_n, t0, last_us, blitted, min_us);
            uint32_t lat = 0;
            const int woken = io->wait(io->ctx, ms, &lat);
            if (woken) {w[B7W_WAKES] = w[B7W_WAKES] + 1u; if (lat > w[B7W_MAX_LAT]) w[B7W_MAX_LAT] = lat;} else w[B7W_TMOS] = w[B7W_TMOS] + 1u;
            if (n != last_n && !woken) {slept_at = t0; slept_ms = ms;}
            continue;
        }
        if (io->enter) {
            const uint64_t held = gate_at && t0 > gate_at ? t0 - gate_at : 0u;
            if (!io->enter(io->ctx, held > 0xffffffffull ? 0xffffffffu : (uint32_t)held, held >= THOR_BMEM_B7_GATE_US)) {
                uint32_t lat = 0;
                if (!gate_at) gate_at = t0 ? t0 : 1u;
                if (io->wait) (void)io->wait(io->ctx, THOR_BMEM_B7_GATE_MS, &lat); else io->sleep_ms(io->ctx, THOR_BMEM_B7_GATE_MS);
                continue;
            }
            gate_at = 0;
            io->source(io->ctx, &src, &sbytes, &sstride, &n);   // again: a copy may have ended between the first look and the gate
        }
        if (blitted) w[B7W_SKIP] = w[B7W_SKIP] + thor_bmem_b7_skipped(n, last_n);
        // T54: the part of the frame copies last_n+1 .. n changed (the whole frame for the first blit or without a damage source)
        const uint64_t view = blitted && io->damage ? io->damage(io->ctx, last_n, n) : THOR_BMEM_B7_FULL;
        if (!view && io->leave) io->leave(io->ctx);
        if (!view) {w[B7W_NOOP] = w[B7W_NOOP] + 1u; last_n = n; w[B7W_SEEN] = n; pending = 0; continue;}
        struct thor_bmem_b7_nrect nr;
        if (!thor_bmem_b7_native_rect(view, &nr)) {nr.x0 = 0; nr.x1 = THOR_BCARD_W; nr.y0 = 0; nr.y1 = THOR_BCARD_H;}
        const int whole = nr.x0 == 0u && nr.x1 == THOR_BCARD_W && nr.y0 == 0u && nr.y1 == THOR_BCARD_H;
        uint64_t dbytes = 0;
        volatile uint32_t *dst = io->dst(io->ctx, &dbytes);
        uint32_t tile = 0;
        const int rows = thor_bmem_b7_rotate_rect(dst, dbytes, src, sbytes, sstride, &nr, thor_bmem_b7_stopped, wv, io->now_us, io->ctx, &tile);
        if (io->leave) io->leave(io->ctx);   // whole, cut short or refused: nothing reads the source after this
        if (rows < 0) {w[B7W_WHY] = w[B7W_WHY] | THOR_BMEM_B7_WHY_SRC; break;}
        const uint64_t t1 = io->now_us(io->ctx);
        // what was stored reaches PoC, also after a cut-short blit: only the native rows written (T54), else the whole view
        const int cleaned = io->clean_range ? io->clean_range(io->ctx, (uint64_t)nr.y0 * THOR_BCARD_STRIDE, (uint64_t)(nr.y1 - nr.y0) * THOR_BCARD_STRIDE)
                                            : io->clean(io->ctx);
        if (!cleaned) w[B7W_CERR] = w[B7W_CERR] + 1u;
        const uint64_t t2 = io->now_us(io->ctx);
        last_n = n; last_us = t0; blitted = 1; prev_poll = t2;   // a copy that lands during this blit waits from its end
        w[B7W_SEEN] = n;
        const uint32_t us = (uint32_t)(t2 - t0), wait = pending && t0 >= pend_at ? (uint32_t)(t0 - pend_at) : 0u;
        pending = 0;
        w[B7W_LAST_US] = us; w[B7W_CLEAN_US] = (uint32_t)(t2 - t1);
        w[B7W_SUM_US] = w[B7W_SUM_US] + us;
        if (wait > w[B7W_MAX_WAIT]) w[B7W_MAX_WAIT] = wait;
        const uint64_t px = (uint64_t)(nr.x1 - nr.x0) * (uint32_t)rows, sum = ((uint64_t)w[B7W_PX_HI] << 32 | w[B7W_PX_LO]) + px;
        w[B7W_PX_LO] = (uint32_t)sum; w[B7W_PX_HI] = (uint32_t)(sum >> 32);
        if (us > w[B7W_MAX_US]) {
            w[B7W_MAX_US] = us; w[B7W_MAX_COPY] = (uint32_t)(t1 - t0); w[B7W_MAX_CLEAN] = (uint32_t)(t2 - t1);
            w[B7W_MAX_TILE] = tile; w[B7W_MAX_ROWS] = (uint32_t)rows;
        }
        if (rows != (int)(nr.y1 - nr.y0)) {w[B7W_PART] = w[B7W_PART] + 1u; break;}   // cut short: the undo started
        if (!whole) w[B7W_DIRTY] = w[B7W_DIRTY] + 1u;
        const uint32_t b = w[B7W_BLITS] + 1u;
        w[B7W_BLITS] = b;
        if (b == 1u) w[B7W_T_FIRST_MS] = (uint32_t)(t0 / 1000u);
        if (b % THOR_BMEM_B7_FNV_EVERY == 0u) {
            w[B7W_FNV] = thor_bmem_b7_fnv((const volatile uint8_t *)dst, THOR_BCARD_BYTES); w[B7W_FNV_AT] = b; w[B7W_FNV_N] = w[B7W_FNV_N] + 1u;
        }
    }
    if (gate_at && io->leave) io->leave(io->ctx);   // stopped while waiting for its turn
    return polls;
}
#define THOR_BMEM_B7_STOP_MS 2000u      // thor_bmem_b7_stop waits at most this long for the thread's last store (one tile after the stop)
#define THOR_BMEM_B7_PRI 47             // T56: the blit thread's priority: BASEPRI_FOREGROUND (was 31, BASEPRI_DEFAULT); below the work loops (81)

// ---- native_thor_bmem (ThorBmem.cpp), read by BootLog.c. ----
enum {
    TBM_STATE,     // 0 off; 1 started; 2 validated; 3 mapped; 4 written and cleaned; 5 read; 6 rechecked and unmapped;
                   // -1 refused (TBM_WHY); -2 cacheable map failed; -3 uncached map failed; -4 no thread; -5 map helper refused;
                   // B5 (thor-bdisp=7, thor_bmem_b5_prepare): 7 card written, cleaned, verified and sealed; -6 B5 refused (TBM_WHY)
    TBM_T_MS,      // uptime at validation
    TBM_PA_HI, TBM_PA_LO, TBM_SIZE,
    TBM_WHY,
    TBM_KEPT, TBM_OUTSIDE, TBM_RUNS,                    // entries read
    TBM_WIN_HI, TBM_WIN_LO, TBM_WIN_MB, TBM_DBMEM_MB,   // gPhysBase, gPhysSize and darwinboot-memory-size in MiB
    TBM_WRITE_US, TBM_CLEAN_US, TBM_READ_US,
    TBM_SAMPLES, TBM_BAD, TBM_BAD_OFF, TBM_BAD_VAL,
    TBM_CBAD,      // mismatches of the same samples read through the cacheable mapping (before the uncached read)
    TBM_RE_MS, TBM_RE_BAD, TBM_RE_US,
    TBM_MAPS,      // mappings made (at most 2)
    TBM_UNMAPPED,  // bits: 1 cacheable released, 2 uncached released
    TBM_WORDS_USED
};
#define THOR_BMEM_WORDS 32u
#if defined(__cplusplus)
static_assert(TBM_WORDS_USED <= THOR_BMEM_WORDS, "native_thor_bmem layout");
#endif

#define THOR_BMEM_S_FMT "[thor bmem] S st=%d t=%u pa=%x%08x size=%x why=%x kept=%u out=%u runs=%u win=%x%08x/%uM dbmem=%uM maps=%u unmap=%x"
#define THOR_BMEM_T_FMT "[thor bmem] T w=%uus c=%uus r=%uus n=%u bad=%u first=%x:%x cbad=%u re=%u@%ums reus=%u"
#endif  // THOR_BMEM_H
// The rows: their own guard, so a file that defines THOR_BMEM_ROWS gets them even when ThorBdsi.h included this header first.
#if defined(THOR_BMEM_ROWS) && !defined(THOR_BMEM_ROWS_DONE)
#define THOR_BMEM_ROWS_DONE
#ifndef THOR_BMEM_SN
#define THOR_BMEM_SN snprintf
#endif
typedef void (*thor_bmem_emit_fn)(void *ctx, const char *row, unsigned size);
static inline void thor_bmem_rows(const volatile uint32_t *k, thor_bmem_emit_fn emit, void *ctx) {
    char row[240];
    if (!k[TBM_STATE]) return;
    THOR_BMEM_SN(row, sizeof row, THOR_BMEM_S_FMT, (int)k[TBM_STATE], k[TBM_T_MS], k[TBM_PA_HI], k[TBM_PA_LO], k[TBM_SIZE], k[TBM_WHY],
                 k[TBM_KEPT], k[TBM_OUTSIDE], k[TBM_RUNS], k[TBM_WIN_HI], k[TBM_WIN_LO], k[TBM_WIN_MB], k[TBM_DBMEM_MB], k[TBM_MAPS],
                 k[TBM_UNMAPPED]);
    emit(ctx, row, sizeof row);
    if ((int)k[TBM_STATE] < 3 && (int)k[TBM_STATE] > -2) return;
    THOR_BMEM_SN(row, sizeof row, THOR_BMEM_T_FMT, k[TBM_WRITE_US], k[TBM_CLEAN_US], k[TBM_READ_US], k[TBM_SAMPLES], k[TBM_BAD],
                 k[TBM_BAD_OFF], k[TBM_BAD_VAL], k[TBM_CBAD], k[TBM_RE_BAD], k[TBM_RE_MS], k[TBM_RE_US]);
    emit(ctx, row, sizeof row);
}
#endif
