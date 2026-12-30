// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorBmem.h (ThorBmem.cpp, thor-bmem=1, round T43):
//   validate  the record from DarwinBoot's R01..R05 replay (0xA8000000 + 0x51C000) against mac41's /chosen tables and window passes;
//             every refusal reason sets its bit: no record, wrong length, zero record, size, alignment, 4 GiB crossing, wrap, below
//             the low bank, splash (incl. the banned 0xB8800000), kept, outside, window (gPhysBase/gPhysSize and darwinboot-memory-size),
//             no window, adopted run, managed page, malformed tables; the managed walk covers every page and runs only when the rest
//             passed;
//   allow     thor_bmem_map_ok admits exactly the validated base at exactly the buffer size; thor_bmem_off_ok admits every word in the
//             buffer and nothing past it;
//   pattern   distinct neighbours and pages, never 0 or ~0 runs; samples: every word of the first and last 4 KiB, at least one per
//             4 KiB page, the last word of every page, the last word of the buffer;
//   rows      BootLog.c includes the header with BL_SN and calls thor_bmem_rows after the B3 rows; "thor bmem" is in log_tags; worst cases
//             under 240.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorBmemTests.cpp -o thorbmem-tests && ./thorbmem-tests [--root <board>]
#define THOR_BMEM_ROWS
#include <stdio.h>
#include "ThorBmem.h"
#include "ThorSecond.h"   // T54: the damage ring the blit reads
#include <string.h>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <algorithm>

static int failures, checks;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

static const uint64_t kBase = 0xA8000000ull;   // T42 bootmap-0400 replay of R01..R05 (results.json "reserved")
// board.toml owned_memory_outside_reserved, as the payload ADT carries it.
static const uint64_t kKept[][2] = {
    {0x80000000, 0x1cf5000}, {0x81d00000, 0x220000}, {0x82600000, 0x200000}, {0x9b09a000, 0x2000}, {0x9b100000, 0x200000},
    {0x9bb00000, 0x6f80000}, {0xa7601000, 0x1000}, {0xa7605000, 0x8000}, {0xb8000000, 0x2b00000}, {0xc3d19000, 0x72000},
    {0xc48e9000, 0x1e000}, {0xc4a5c000, 0x11000}, {0xc4f37000, 0xe000}, {0xc4f4b000, 0x8000}, {0xc6f19000, 0x9000},
    {0xc6f52000, 0x8000}, {0xc7414000, 0x78000}, {0xd8000000, 0x9bb0000}, {0xe6440000, 0x2dd000}, {0xfce00000, 0x3000000},
    {0x880000000, 0x40000000}};
// The outside table DarwinBoot writes from the final map once the buffer is loader data (T42 results.json R01 after the split).
static const uint64_t kOutside[][2] = {{0xa8520000, 0xfae0000}, {0xbab00000, 0x5d00000}, {0xc09c0000, 0xf90000},
                                       {0x880000000, 0x38400000}, {0xac0000000, 0xdfff0000}};

static std::vector<uint8_t> pack(const uint64_t (*t)[2], size_t n) {
    std::vector<uint8_t> out(16 * n);
    for (size_t i = 0; i < n; ++i)
        for (unsigned b = 0; b < 8; ++b) {out[16 * i + b] = (uint8_t)(t[i][0] >> (8 * b)); out[16 * i + 8 + b] = (uint8_t)(t[i][1] >> (8 * b));}
    return out;
}

struct Fx {
    std::vector<uint8_t> kept = pack(kKept, sizeof kKept / sizeof kKept[0]);
    std::vector<uint8_t> outside = pack(kOutside, sizeof kOutside / sizeof kOutside[0]);
    std::vector<uint64_t> runs = {0xa8520000, 0xb8000000, 0xbab00000, 0xc0800000, 0xc09c0000, 0xc1950000};   // XNU's adopted runs (T42)
    std::vector<uint64_t> managedPages;   // pages the fake pmap calls managed
    std::vector<uint64_t> asked;          // pages the walk asked about
    thor_bmem_in in{};
    Fx() {
        in.have_record = 1; in.record_len = 16; in.base = kBase; in.size = THOR_BMEM_SIZE;
        in.win_base = 0x8c0000000ull; in.win_size = 0x272000000ull; in.db_mem_size = 0x272000000ull;
        in.page = 0x4000; in.ctx = this; in.managed = managed;
        sync();
    }
    void sync() {
        in.kept = kept.data(); in.kept_len = (uint32_t)kept.size();
        in.outside = outside.data(); in.outside_len = (uint32_t)outside.size();
        in.runs = runs.data(); in.nruns = (uint32_t)(runs.size() / 2);
    }
    static int managed(void *ctx, uint64_t pa) {
        Fx *f = static_cast<Fx *>(ctx);
        f->asked.push_back(pa);
        for (uint64_t p : f->managedPages) if (p == pa) return 1;
        return 0;
    }
    uint32_t why() {sync(); asked.clear(); return thor_bmem_validate(&in);}
};

static void testValidate() {
    {Fx f; CHECK(f.why() == 0); CHECK(f.asked.size() == THOR_BMEM_SIZE / 0x4000); CHECK(f.asked.front() == kBase);
     CHECK(f.asked.back() == kBase + THOR_BMEM_SIZE - 0x4000);}
    {Fx f; f.in.have_record = 0; CHECK(f.why() == THOR_BMEM_WHY_NOREC);}
    {Fx f; f.in.record_len = 8; CHECK(f.why() == THOR_BMEM_WHY_NOREC);}
    {Fx f; f.in.record_len = 32; CHECK(f.why() == THOR_BMEM_WHY_NOREC);}
    {Fx f; f.in.base = 0; f.in.size = 0; CHECK(f.why() == THOR_BMEM_WHY_ZERO);}
    {Fx f; f.in.size = THOR_BMEM_SIZE - 0x4000; CHECK(f.why() == THOR_BMEM_WHY_SIZE); CHECK(f.asked.empty());}
    {Fx f; f.in.size = 0x51BD00; CHECK(f.why() == THOR_BMEM_WHY_SIZE);}
    {Fx f; f.in.size = THOR_BMEM_SIZE + 0x4000; CHECK(f.why() == THOR_BMEM_WHY_SIZE);}
    {Fx f; f.in.base = kBase + 0x1000; CHECK(f.why() == THOR_BMEM_WHY_ALIGN);}
    {Fx f; f.in.base = kBase + 0x2000; CHECK(f.why() & THOR_BMEM_WHY_ALIGN);}
    // 4 GiB: ending exactly at it passes the limit check; one page over does not.
    {Fx f; f.in.base = THOR_BMEM_LIMIT - THOR_BMEM_SIZE; f.kept.resize(16 * 19); CHECK((f.why() & THOR_BMEM_WHY_LIMIT) == 0);}
    {Fx f; f.in.base = THOR_BMEM_LIMIT - THOR_BMEM_SIZE + 0x4000; CHECK(f.why() & THOR_BMEM_WHY_LIMIT);}
    {Fx f; f.in.base = THOR_BMEM_LIMIT; CHECK(f.why() & THOR_BMEM_WHY_LIMIT);}
    {Fx f; f.in.base = 0xFFFFFFFFFFFFC000ull; CHECK(f.why() & THOR_BMEM_WHY_LIMIT); CHECK(f.asked.empty());}
    {Fx f; f.in.size = ~0ull; CHECK(f.why() & THOR_BMEM_WHY_LIMIT);}
    {Fx f; f.in.base = 0x7FFFC000ull; CHECK(f.why() & THOR_BMEM_WHY_LIMIT);}
    {Fx f; f.in.base = THOR_BMEM_DRAM_LO; f.kept.clear(); CHECK((f.why() & THOR_BMEM_WHY_LIMIT) == 0);}
    // The banned splash tail and the splash edges.
    {Fx f; f.in.base = 0xB8800000ull; CHECK(f.why() & THOR_BMEM_WHY_SPLASH);}
    {Fx f; f.in.base = 0xB8800000ull; f.kept.clear(); f.outside.clear(); f.runs.clear(); CHECK(f.why() == THOR_BMEM_WHY_SPLASH);}
    {Fx f; f.in.base = 0xB8000000ull - THOR_BMEM_SIZE; f.kept.clear(); f.outside.clear(); f.runs.clear(); CHECK(f.why() == 0);}
    {Fx f; f.in.base = 0xB8000000ull - THOR_BMEM_SIZE + 0x4000; f.kept.clear(); f.outside.clear(); f.runs.clear();
     CHECK(f.why() == THOR_BMEM_WHY_SPLASH);}
    {Fx f; f.in.base = 0xBAB00000ull; f.kept.clear(); f.outside.clear(); f.runs.clear(); CHECK(f.why() == 0);}
    {Fx f; f.in.base = 0xBAB00000ull - 0x4000; f.kept.clear(); f.outside.clear(); f.runs.clear(); CHECK(f.why() == THOR_BMEM_WHY_SPLASH);}
    // Kept: an entry at the last page, an entry at the first page, an entry next to it.
    {Fx f; const uint64_t k[][2] = {{kBase + THOR_BMEM_SIZE - 0x1000, 0x1000}}; f.kept = pack(k, 1); CHECK(f.why() == THOR_BMEM_WHY_KEPT);}
    {Fx f; const uint64_t k[][2] = {{kBase - 0x1000, 0x1001}}; f.kept = pack(k, 1); CHECK(f.why() == THOR_BMEM_WHY_KEPT);}
    {Fx f; const uint64_t k[][2] = {{kBase - 0x1000, 0x1000}, {kBase + THOR_BMEM_SIZE, 0x1000}}; f.kept = pack(k, 2); CHECK(f.why() == 0);}
    {Fx f; const uint64_t k[][2] = {{0xFFFFFFFFFFFFF000ull, 0x2000}}; f.kept = pack(k, 1); CHECK(f.why() == 0);}   // wrapping entry
    {Fx f; const uint64_t k[][2] = {{kBase - 0x1000, ~0ull}}; f.kept = pack(k, 1); CHECK(f.why() == THOR_BMEM_WHY_KEPT);}   // to the top
    {Fx f; const uint64_t k[][2] = {{kBase + 0x4000, 0}}; f.kept = pack(k, 1); CHECK(f.why() == 0);}   // an unused (size 0) pair inside
    {Fx f; f.in.base = kBase + 1; CHECK(f.why() & THOR_BMEM_WHY_ALIGN);}
    {Fx f; f.in.base = 0; CHECK(f.why() & THOR_BMEM_WHY_LIMIT); CHECK(!(f.why() & THOR_BMEM_WHY_ZERO));}   // half a record is not "zero"
    {Fx f; f.in.size = 0; CHECK(f.why() & THOR_BMEM_WHY_SIZE); CHECK(!(f.why() & THOR_BMEM_WHY_ZERO));}
    {Fx f; f.kept.push_back(0); CHECK(f.why() & THOR_BMEM_WHY_TABLE);}
    {Fx f; f.kept.assign(16 * (THOR_BMEM_MAX_TABLE + 1), 0); CHECK(f.why() & THOR_BMEM_WHY_TABLE);}
    // Outside: the stale table (before the split) still lists the buffer as free memory.
    {Fx f; const uint64_t o[][2] = {{0xa8000000, 0x10000000}}; f.outside = pack(o, 1); CHECK(f.why() == THOR_BMEM_WHY_OUTSIDE);}
    {Fx f; const uint64_t o[][2] = {{kBase + THOR_BMEM_SIZE - 0x4000, 0x10000}}; f.outside = pack(o, 1); CHECK(f.why() == THOR_BMEM_WHY_OUTSIDE);}
    {Fx f; f.outside.push_back(1); CHECK(f.why() & THOR_BMEM_WHY_TABLE);}
    // Window: from the boot args, and from darwinboot-memory-size when the kernel's own size is smaller.
    {Fx f; f.in.win_base = kBase + THOR_BMEM_SIZE - 0x4000; f.runs.clear(); CHECK(f.why() == THOR_BMEM_WHY_WINDOW);}
    {Fx f; f.in.win_base = kBase - 0x10000000ull; f.in.win_size = 0x8000000; f.in.db_mem_size = 0x10000000; f.runs.clear();
     CHECK(f.why() == 0);}
    {Fx f; f.in.win_base = kBase - 0x10000000ull; f.in.win_size = 0x8000000; f.in.db_mem_size = 0x10004000; f.runs.clear();
     CHECK(f.why() == THOR_BMEM_WHY_WINDOW);}
    {Fx f; f.in.win_base = 0; CHECK(f.why() & THOR_BMEM_WHY_NOWIN);}
    {Fx f; f.in.win_size = 0; f.in.db_mem_size = 0; CHECK(f.why() == THOR_BMEM_WHY_NOWIN);}
    {Fx f; f.in.db_mem_size = 0; CHECK(f.why() == 0);}
    // Adopted runs.
    {Fx f; f.runs = {kBase + 0x4000, kBase + 0x8000}; CHECK(f.why() == THOR_BMEM_WHY_RUN);}
    {Fx f; f.runs = {kBase + THOR_BMEM_SIZE, kBase + THOR_BMEM_SIZE + 0x4000}; CHECK(f.why() == 0);}
    {Fx f; f.runs = {kBase + 0x8000, kBase + 0x4000}; CHECK(f.why() == 0);}   // an empty/reversed run is no run
    // Managed pages: the first, the last, none; the walk runs only when the rest passed.
    {Fx f; f.managedPages = {kBase}; CHECK(f.why() == THOR_BMEM_WHY_MANAGED); CHECK(f.asked.size() == 1);}
    {Fx f; f.managedPages = {kBase + THOR_BMEM_SIZE - 0x4000}; CHECK(f.why() == THOR_BMEM_WHY_MANAGED);}
    {Fx f; f.managedPages = {kBase + THOR_BMEM_SIZE}; CHECK(f.why() == 0);}
    {Fx f; f.managedPages = {kBase}; f.in.base = kBase + 0x1000; CHECK(f.why() == THOR_BMEM_WHY_ALIGN); CHECK(f.asked.empty());}
    // Several reasons at once are all reported.
    {Fx f; f.in.base = 0xB8801000ull; f.in.size = 0x1000; uint32_t w = f.why();
     CHECK((w & (THOR_BMEM_WHY_SIZE | THOR_BMEM_WHY_ALIGN | THOR_BMEM_WHY_SPLASH | THOR_BMEM_WHY_KEPT)) ==
           (THOR_BMEM_WHY_SIZE | THOR_BMEM_WHY_ALIGN | THOR_BMEM_WHY_SPLASH | THOR_BMEM_WHY_KEPT));}
}

static void testAllow() {
    CHECK(thor_bmem_map_ok(kBase, THOR_BMEM_SIZE, kBase, 0));
    CHECK(!thor_bmem_map_ok(kBase, THOR_BMEM_SIZE, kBase, THOR_BMEM_WHY_KEPT));
    CHECK(!thor_bmem_map_ok(kBase, THOR_BMEM_SIZE, 0, 0));
    CHECK(!thor_bmem_map_ok(kBase + 0x4000, THOR_BMEM_SIZE, kBase, 0));
    CHECK(!thor_bmem_map_ok(kBase, THOR_BMEM_SIZE + 0x4000, kBase, 0));
    CHECK(!thor_bmem_map_ok(kBase, THOR_BMEM_SIZE - 0x4000, kBase, 0));
    CHECK(!thor_bmem_map_ok(0xB8800000ull, THOR_BMEM_SIZE, 0xB8800000ull, 0));
    CHECK(!thor_bmem_map_ok(0x8c0000000ull, THOR_BMEM_SIZE, 0x8c0000000ull, 0));
    CHECK(!thor_bmem_map_ok(THOR_BMEM_LIMIT - THOR_BMEM_SIZE + 0x4000, THOR_BMEM_SIZE, THOR_BMEM_LIMIT - THOR_BMEM_SIZE + 0x4000, 0));
    CHECK(thor_bmem_map_ok(THOR_BMEM_LIMIT - THOR_BMEM_SIZE, THOR_BMEM_SIZE, THOR_BMEM_LIMIT - THOR_BMEM_SIZE, 0));
    CHECK(!thor_bmem_map_ok(0x7FFFC000ull, THOR_BMEM_SIZE, 0x7FFFC000ull, 0));
    CHECK(!thor_bmem_map_ok(kBase + 0x1000, THOR_BMEM_SIZE, kBase + 0x1000, 0));
    CHECK(thor_bmem_off_ok(0));
    CHECK(thor_bmem_off_ok(THOR_BMEM_SIZE - 4));
    CHECK(!thor_bmem_off_ok(THOR_BMEM_SIZE - 3));
    CHECK(!thor_bmem_off_ok(THOR_BMEM_SIZE));
    CHECK(!thor_bmem_off_ok(2));
    CHECK(!thor_bmem_off_ok(~0ull - 3));
    unsigned admitted = 0;
    for (uint64_t off = 0; off < THOR_BMEM_SIZE + 64; ++off) admitted += thor_bmem_off_ok(off);
    CHECK(admitted == THOR_BMEM_SIZE / 4);
}

static void testPattern() {
    unsigned same = 0, zero = 0, ones = 0, pageSame = 0;
    for (uint64_t off = 0; off < THOR_BMEM_SIZE; off += 4) {
        const uint32_t v = thor_bmem_pattern(off);
        same += off && v == thor_bmem_pattern(off - 4);
        pageSame += off >= 4096 && v == thor_bmem_pattern(off - 4096);
        zero += v == 0; ones += v == ~0u;
    }
    CHECK(same == 0); CHECK(pageSame == 0); CHECK(zero <= 1); CHECK(ones <= 1);
    CHECK(thor_bmem_pattern(0) != 0);
    // Samples.
    unsigned n = 0;
    std::vector<unsigned> perPage(THOR_BMEM_SIZE / 4096, 0);
    for (uint64_t off = 0; off < THOR_BMEM_SIZE; off += 4) if (thor_bmem_is_sample(off)) {++n; ++perPage[off / 4096];}
    for (unsigned p = 0; p < perPage.size(); ++p) CHECK(perPage[p] >= 2);
    for (uint64_t off = 0; off < 4096; off += 4) CHECK(thor_bmem_is_sample(off));
    for (uint64_t off = THOR_BMEM_SIZE - 4096; off < THOR_BMEM_SIZE; off += 4) CHECK(thor_bmem_is_sample(off));
    for (uint64_t p = 0; p < THOR_BMEM_SIZE; p += 4096) CHECK(thor_bmem_is_sample(p) && thor_bmem_is_sample(p + 4092));
    CHECK(thor_bmem_is_sample(THOR_BMEM_SIZE - 4));
    CHECK(n > THOR_BMEM_SIZE / THOR_BMEM_STEP);
    printf("samples: %u words (%u pages)\n", n, (unsigned)perPage.size());
}


// ---- Round B5 (thor-bdisp=7): thor_bmem_b5_run over a fake buffer (host RAM standing in for the record's pages; no physical memory).
// The order is validate -> cacheable map -> fill the card -> clean -> cached readback -> unmap cached -> uncached map -> verify -> seal;
// every failure before the seal unmaps every view and seals nothing; once sealed nothing is stored or unmapped. ----
#include <memory>
#include <set>
struct B5Fake {
    enum Fault {None, CMap, Fill, Clean, UMap, Stale, Flip, FlipCached, NoClean} fault = None;
    std::unique_ptr<uint32_t[]> ram{new uint32_t[THOR_BMEM_SIZE / 4]};     // memory (what the uncached view reads)
    std::unique_ptr<uint32_t[]> cache{new uint32_t[THOR_BMEM_SIZE / 4]};   // the cacheable view's lines (written back by clean)
    bool cmapped = false, umapped = false, cleaned = false, sealed = false;
    unsigned stores = 0, storesAfterSeal = 0, unmapsAfterSeal = 0, maps = 0, failStoreAt = ~0u;
    std::string events;
    B5Fake() {for (size_t i = 0; i < THOR_BMEM_SIZE / 4; ++i) ram[i] = cache[i] = 0xa5a5a5a5u;}
    static B5Fake *f(void *c) {return static_cast<B5Fake *>(c);}
    static int map(void *c, int cached) {
        B5Fake *x = f(c); ++x->maps; x->events += cached ? 'M' : 'U';
        if ((cached && x->fault == CMap) || (!cached && x->fault == UMap)) return 0;
        CHECK(!(cached ? x->cmapped : x->umapped) && !(cached && x->umapped) && !(!cached && x->cmapped));   // never both views at once
        (cached ? x->cmapped : x->umapped) = true;
        return 1;
    }
    static void unmap(void *c, int cached) {
        B5Fake *x = f(c);
        if (x->sealed) {++x->unmapsAfterSeal; return;}
        x->events += cached ? 'm' : 'u';
        (cached ? x->cmapped : x->umapped) = false;
    }
    static int store(void *c, uint64_t off, uint32_t v) {
        B5Fake *x = f(c);
        if (x->sealed) {++x->storesAfterSeal; return 0;}
        CHECK(x->cmapped && !x->umapped && thor_bmem_off_ok(off));
        if (x->fault == Fill && x->stores == x->failStoreAt) return 0;
        ++x->stores;
        x->cache[off / 4] = v;
        return 1;
    }
    static int clean(void *c) {
        B5Fake *x = f(c); x->events += 'C';
        CHECK(x->cmapped && x->stores == THOR_BCARD_W * THOR_BCARD_H);
        if (x->fault == Clean) return 0;
        if (x->fault != NoClean) memcpy(x->ram.get(), x->cache.get(), THOR_BMEM_SIZE);
        if (x->fault == Flip) x->ram[(THOR_BCARD_BYTES - 4) / 4] ^= 1u;                 // the last pixel differs in memory
        x->cleaned = true;
        return 1;
    }
    static uint32_t load(void *c, int cached, uint64_t off) {
        B5Fake *x = f(c);
        CHECK(cached ? x->cmapped : x->umapped);
        if (cached && x->fault == FlipCached && off == 0) return 0;
        return cached ? x->cache[off / 4] : x->ram[off / 4];
    }
    static void seal(void *c) {B5Fake *x = f(c); x->events += 'S'; CHECK(x->umapped && !x->cmapped && x->cleaned); x->sealed = true;}
};
static const thor_bmem_b5_ops kB5Ops = {B5Fake::map, B5Fake::unmap, B5Fake::store, B5Fake::clean, B5Fake::load, B5Fake::seal};
static void testB5() {
    unsigned cases = 0;
    // good: the card in memory, every pixel; the samples cover every row's ends, both end rows, every 4 KiB page
    {
        Fx fx; B5Fake b; uint32_t st[THOR_BMEM_B5_NST] = {}; uint64_t pa = 1;
        fx.sync();
        const uint32_t why = thor_bmem_b5_run(&kB5Ops, &b, &fx.in, st, &pa);
        CHECK(why == 0 && pa == kBase && b.sealed && b.umapped && !b.cmapped && b.events == "MCmUS" && b.maps == 2);
        CHECK(st[THOR_BMEM_B5_BAD] == 0 && st[THOR_BMEM_B5_CBAD] == 0 && st[THOR_BMEM_B5_SAMPLES] > 1240u * 2u);
        unsigned wrong = 0;
        for (uint32_t y = 0; y < THOR_BCARD_H; ++y) for (uint32_t x = 0; x < THOR_BCARD_W; ++x)
            if (b.ram[(y * THOR_BCARD_STRIDE + 4u * x) / 4] != thor_bcard_pixel(x, y)) ++wrong;
        CHECK(wrong == 0);
        for (uint64_t off = THOR_BCARD_BYTES; off < THOR_BMEM_SIZE; off += 4) CHECK(b.ram[off / 4] == 0xa5a5a5a5u);   // tail untouched
        std::set<uint64_t> rows, pages;
        unsigned n = 0;
        for (uint64_t off = 0; off < THOR_BMEM_SIZE + 64; off += 4) if (thor_bmem_b5_is_sample(off)) {
            CHECK(off < THOR_BCARD_BYTES); ++n;
            if (off % THOR_BCARD_STRIDE == 0) rows.insert(off / THOR_BCARD_STRIDE);
            if (off % THOR_BCARD_STRIDE == THOR_BCARD_STRIDE - 4) rows.insert(100000 + off / THOR_BCARD_STRIDE);
            pages.insert(off / 4096);
        }
        CHECK(n == st[THOR_BMEM_B5_SAMPLES] && rows.size() == 2u * THOR_BCARD_H && pages.size() == (THOR_BCARD_BYTES + 4095) / 4096);
        for (uint64_t off = 0; off < THOR_BCARD_STRIDE; off += 4) CHECK(thor_bmem_b5_is_sample(off) && thor_bmem_b5_is_sample(THOR_BCARD_BYTES - 4 - off));
        for (uint64_t off = 4092; off < THOR_BCARD_BYTES; off += 4096) CHECK(thor_bmem_b5_is_sample(off));   // every page's last word
        // once sealed: no store, no unmap
        CHECK(!B5Fake::store(&b, 0, 0) && b.storesAfterSeal == 1u);
        B5Fake::unmap(&b, 0); CHECK(b.unmapsAfterSeal == 1u && b.umapped);
        printf("b5 buffer: card %ux%u stride %u in %#llx + %#llx, %u samples, events %s\n", THOR_BCARD_W, THOR_BCARD_H, THOR_BCARD_STRIDE,
               (unsigned long long)kBase, (unsigned long long)THOR_BMEM_SIZE, n, b.events.c_str());
        ++cases;
    }
    // every failure before the seal: no seal, every view released, pa 0, its own why bit; record refusals touch nothing at all
    struct {const char *what; B5Fake::Fault fault; uint32_t why; const char *events;} fails[] = {
        {"cacheable map failure", B5Fake::CMap, THOR_BMEM_B5_WHY_CMAP, "M"},
        {"fill store refused", B5Fake::Fill, THOR_BMEM_B5_WHY_FILL, "Mm"},
        {"clean failure", B5Fake::Clean, THOR_BMEM_B5_WHY_CLEAN, "MCm"},
        {"uncached map failure", B5Fake::UMap, THOR_BMEM_B5_WHY_UMAP, "MCmU"},
        {"readback mismatch (memory)", B5Fake::Flip, THOR_BMEM_B5_WHY_VERIFY, "MCmUu"},
        {"readback mismatch (cacheable)", B5Fake::FlipCached, THOR_BMEM_B5_WHY_VERIFY, "MCmUu"},
        {"no clean reached memory", B5Fake::NoClean, THOR_BMEM_B5_WHY_VERIFY, "MCmUu"},
    };
    for (auto &c : fails) {
        Fx fx; B5Fake b; b.fault = c.fault; b.failStoreAt = 777777u; uint32_t st[THOR_BMEM_B5_NST] = {}; uint64_t pa = 1;
        const uint32_t why = thor_bmem_b5_run(&kB5Ops, &b, &fx.in, st, &pa);
        if (why != c.why || b.events != c.events) printf("  b5 %s: why %x events %s\n", c.what, why, b.events.c_str());
        CHECK(why == c.why && pa == 0 && !b.sealed && !b.cmapped && !b.umapped && b.events == c.events);
        if (c.fault == B5Fake::Flip) CHECK(st[THOR_BMEM_B5_BAD] == 1u && st[THOR_BMEM_B5_BAD_OFF] == THOR_BCARD_BYTES - 4);
        ++cases;
    }
    // stale / wrong record (the validation the probe uses): nothing mapped, nothing stored
    struct {const char *what; void (*set)(Fx &); uint32_t bit;} recs[] = {
        {"no record", [](Fx &f) {f.in.have_record = 0;}, THOR_BMEM_WHY_NOREC},
        {"zero record", [](Fx &f) {f.in.base = 0; f.in.size = 0;}, THOR_BMEM_WHY_ZERO},
        {"wrong pa 0xb8800000 (splash)", [](Fx &f) {f.in.base = 0xb8800000ull;}, THOR_BMEM_WHY_SPLASH},
        {"stale pa in the outside table", [](Fx &f) {f.in.base = 0xa8520000ull;}, THOR_BMEM_WHY_OUTSIDE},
        {"wrong size", [](Fx &f) {f.in.size = THOR_BCARD_BYTES;}, THOR_BMEM_WHY_SIZE},
        {"unaligned", [](Fx &f) {f.in.base = kBase + 0x1000;}, THOR_BMEM_WHY_ALIGN},
        {"managed page", [](Fx &f) {f.managedPages.push_back(kBase + 0x4000);}, THOR_BMEM_WHY_MANAGED},
    };
    for (auto &r : recs) {
        Fx fx; r.set(fx); fx.sync(); B5Fake b; uint32_t st[THOR_BMEM_B5_NST] = {}; uint64_t pa = 1;
        const uint32_t why = thor_bmem_b5_run(&kB5Ops, &b, &fx.in, st, &pa);
        if (!(why & r.bit)) printf("  b5 record %s: why %x\n", r.what, why);
        CHECK((why & r.bit) && pa == 0 && b.events.empty() && !b.stores && !b.sealed);
        ++cases;
    }
    printf("b5 buffer cases: %u (good, 7 failures before the seal, 7 record refusals)\n", cases);
}
static std::string rowsOut;
static void emit(void *, const char *row, unsigned size) {CHECK(strlen(row) + 1 < size); rowsOut += row; rowsOut += '\n';}

static void testRows(const char *root) {
    uint32_t k[THOR_BMEM_WORDS] = {};
    rowsOut.clear(); thor_bmem_rows(k, emit, nullptr); CHECK(rowsOut.empty());
    for (unsigned i = 0; i < THOR_BMEM_WORDS; ++i) k[i] = 0xffffffffu;
    k[TBM_STATE] = 6;
    rowsOut.clear(); thor_bmem_rows(k, emit, nullptr);
    size_t worst = 0, at = 0;
    while (at < rowsOut.size()) {size_t e = rowsOut.find('\n', at); worst = std::max(worst, e - at); at = e + 1;}
    CHECK(worst < 240);
    CHECK(rowsOut.find("[thor bmem] S st=6") == 0 && rowsOut.find("[thor bmem] T ") != std::string::npos);
    k[TBM_STATE] = (uint32_t)-1; rowsOut.clear(); thor_bmem_rows(k, emit, nullptr);
    CHECK(rowsOut.find("[thor bmem] T") == std::string::npos);
    k[TBM_STATE] = (uint32_t)-3; rowsOut.clear(); thor_bmem_rows(k, emit, nullptr);
    CHECK(rowsOut.find("[thor bmem] T") != std::string::npos);
    printf("rows: worst %zu characters (limit 240)\n", worst);
    if (!root) return;
    auto read = [&](const char *rel) {std::ifstream s(std::string(root) + "/" + rel); std::stringstream b; b << s.rdbuf(); return b.str();};
    const std::string log = read("package/BootLog.c"), ldp = read("package/LegacyDisplayProbe.cpp"), build = read("scripts/build-gop-legacy-display-27.py");
    CHECK(log.find("#define THOR_BMEM_SN BL_SN") != std::string::npos);
    CHECK(log.find("thor_bmem_rows(native_thor_bmem, thor_bdisp_put, &c);") != std::string::npos);
    CHECK(log.find("{\"thor bmem\", LogPower}") != std::string::npos);
    CHECK(log.find("thor_bmem_rows(") > log.find("thor_bdsi_rows(thor_bdsi_rec"));
    CHECK(ldp.find("if (thor_bmem_probe) thor_bmem_probe();") != std::string::npos);
    CHECK(ldp.find("thor_bmem_probe(void) __attribute__((weak_import))") != std::string::npos);
    CHECK(build.find("('ThorBmem', ())") != std::string::npos);
}

// ---- T52 round B7b: the blit (thor_bmem_b7_rotate), its loop (thor_bmem_b7_loop: throttle, stop) and the wiring. ----
namespace b7 {
const uint32_t VW = 1240u, VH = 1080u, SSTRIDE = 4992u, SW = SSTRIDE / 4u;
// The destination: the whole buffer plus 64 KiB guard on each side, poisoned; every store must land inside the card's bytes.
const size_t GUARD = 16384u;
struct Dst {std::vector<uint32_t> mem; volatile uint32_t *buf() {return mem.data() + GUARD;} Dst() : mem(GUARD * 2 + THOR_BMEM_SIZE / 4, 0x5a5a5a5au) {}};
static std::vector<uint32_t> picture(uint32_t seed) {   // BGRA words, distinct per pixel, padding poisoned
    std::vector<uint32_t> p((size_t)SW * VH, 0xdeadbeefu);
    for (uint32_t y = 0; y < VH; ++y) for (uint32_t x = 0; x < VW; ++x) p[(size_t)y * SW + x] = 0xff000000u | ((x * 7u + seed) & 255u) << 16 | ((y * 3u + seed) & 255u) << 8 | ((x ^ y) & 255u);
    return p;
}
// Independent reference: viewed (vx, vy) of native (x, y) per ThorBcard.h; the panel's word is R | G << 8 | B << 16.
static uint32_t expect(const std::vector<uint32_t> &src, uint32_t x, uint32_t y) {
    uint32_t vx, vy; thor_bcard_native_to_view(x, y, &vx, &vy);
    const uint32_t p = src[(size_t)vy * SW + vx];
    return ((p >> 16) & 255u) | (((p >> 8) & 255u) << 8) | ((p & 255u) << 16);
}
static unsigned tests;
static void rotate() {
    const std::vector<uint32_t> src = picture(11);
    Dst d;
    const int rows = thor_bmem_b7_rotate(d.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, nullptr, nullptr);
    CHECK(rows == (int)THOR_BCARD_H);
    size_t bad = 0;
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y) for (uint32_t x = 0; x < THOR_BCARD_W; ++x) bad += d.buf()[(size_t)y * (THOR_BCARD_STRIDE / 4u) + x] != expect(src, x, y);
    CHECK(bad == 0); ++tests;
    // nothing outside the card's bytes: the guards and the page-rounding tail keep their poison
    size_t outside = 0;
    for (size_t i = 0; i < GUARD; ++i) outside += d.mem[i] != 0x5a5a5a5au;
    for (size_t i = GUARD + THOR_BCARD_BYTES / 4; i < d.mem.size(); ++i) outside += d.mem[i] != 0x5a5a5a5au;
    CHECK(outside == 0); ++tests;
    // T47 orientation: a landscape picture with the card's own layout (thor_bcard_view_pixel as BGRA) blits to exactly the card
    std::vector<uint32_t> card((size_t)SW * VH, 0);
    for (uint32_t vy = 0; vy < VH; ++vy) for (uint32_t vx = 0; vx < VW; ++vx) {
        const uint32_t c = thor_bcard_view_pixel(vx, vy);   // XBGR: R low byte
        card[(size_t)vy * SW + vx] = 0xff000000u | (c & 255u) << 16 | (c & 0xff00u) | ((c >> 16) & 255u);
    }
    Dst d2;
    thor_bmem_b7_rotate(d2.buf(), THOR_BMEM_SIZE, card.data(), card.size() * 4u, SSTRIDE, nullptr, nullptr);
    size_t cbad = 0;
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y) for (uint32_t x = 0; x < THOR_BCARD_W; ++x) cbad += d2.buf()[(size_t)y * (THOR_BCARD_STRIDE / 4u) + x] != thor_bcard_pixel(x, y);
    CHECK(cbad == 0); ++tests;
    // the T46 view (independent: viewed (vx, vy) = native (x = 1079 - vy, y = vx)) of the blitted buffer equals the source picture
    size_t vbad = 0;
    for (uint32_t vy = 0; vy < VH; vy += 7) for (uint32_t vx = 0; vx < VW; vx += 5) {
        const uint32_t w = d.buf()[(size_t)vx * (THOR_BCARD_STRIDE / 4u) + (1079u - vy)], p = src[(size_t)vy * SW + vx];
        vbad += w != (((p >> 16) & 255u) | (p & 0xff00u) | ((p & 255u) << 16));
    }
    CHECK(vbad == 0); ++tests;
    // refusals: nothing stored
    Dst d3;
    CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BCARD_BYTES - 1u, src.data(), src.size() * 4u, SSTRIDE, nullptr, nullptr) == -1);
    CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BMEM_SIZE, src.data(), (uint64_t)SSTRIDE * (VH - 1u) + VW * 4u - 1u, SSTRIDE, nullptr, nullptr) == -1);
    CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, VW * 4u - 4u, nullptr, nullptr) == -1);
    {   // an unaligned stride is refused even with a source long enough for it
        std::vector<uint32_t> big((size_t)SW * VH + 4096u, 0u);
        CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BMEM_SIZE, big.data(), big.size() * 4u, 4994u, nullptr, nullptr) == -1);
        CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BMEM_SIZE, big.data(), big.size() * 4u, 4996u, nullptr, nullptr) == (int)THOR_BCARD_H);
        for (auto &v : d3.mem) v = 0x5a5a5a5au;
    }
    CHECK(thor_bmem_b7_rotate(nullptr, THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, nullptr, nullptr) == -1);
    CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BMEM_SIZE, nullptr, src.size() * 4u, SSTRIDE, nullptr, nullptr) == -1);
    size_t touched = 0; for (uint32_t v : d3.mem) touched += v != 0x5a5a5a5au;
    CHECK(touched == 0); ++tests;
    // exactly the source rows a 1080-row picture needs: the minimum length passes
    CHECK(thor_bmem_b7_rotate(d3.buf(), THOR_BCARD_BYTES, src.data(), (uint64_t)SSTRIDE * (VH - 1u) + VW * 4u, SSTRIDE, nullptr, nullptr) == (int)THOR_BCARD_H);
    printf("b7 rotate: %u x %u native pixels equal thor_bcard_native_to_view of the source, card picture -> T47 card, T46 view = source, 0 stores outside\n",
           THOR_BCARD_W, THOR_BCARD_H);
}
// The loop on a model clock. Copies arrive at copy_us intervals; the stop is set at stop_us (or never), the undo then checks the store log.
struct Sim {
    std::vector<uint32_t> src; Dst dst; uint64_t t = 0, copyUs = 16667, stopUs = ~0ull, upAt = 0; uint32_t blitUs = 9000, cleanUs = 1500;
    volatile uint32_t *w = nullptr; bool storesAfterStop = false; int cleanFail = 0; uint32_t cleans = 0; bool srcBad = false;
    uint64_t stopSetAt = ~0ull; std::vector<uint32_t> atStop; bool stopInDst = false; std::vector<uint64_t> blitAt;
    std::vector<uint32_t> src2; uint64_t swapAt = ~0ull;   // T54: the picture the second display shows from swapAt on
    bool jumpArmed = false; int jumpCalls = 0;              // T54: a 3.3 s preemption inside the next rotation
};
static Sim *gS;
static uint32_t copies() {return gS->t < gS->upAt ? 0u : (uint32_t)((gS->t - gS->upAt) / gS->copyUs);}
static void tick(uint64_t us) {
    gS->t += us;
    if (gS->t >= gS->stopUs && gS->stopSetAt == ~0ull) {   // the undo starts: STOP set; from here on no store may land
        __atomic_store_n((uint32_t *)(uintptr_t)gS->w + B7W_STOP, 1u, __ATOMIC_RELEASE);
        gS->stopSetAt = gS->t; gS->atStop.assign(gS->dst.mem.begin(), gS->dst.mem.end());
    }
}
static void source(void *, const volatile uint32_t **src, uint32_t *bytes, uint32_t *stride, uint32_t *n) {
    if (gS->t < gS->upAt) return;
    if (gS->t >= gS->swapAt && !gS->src2.empty()) gS->src.swap(gS->src2), gS->swapAt = ~0ull;
    *src = gS->src.data(); *bytes = (uint32_t)(gS->src.size() * 4u) - (gS->srcBad ? 36u : 0u); *stride = SSTRIDE; *n = copies();
}
static volatile uint32_t *dstFn(void *, uint64_t *bytes) {   // stopInDst: the undo starts between the due check and the rotation
    if (gS->stopInDst) {__atomic_store_n((uint32_t *)(uintptr_t)gS->w + B7W_STOP, 1u, __ATOMIC_RELEASE); gS->atStop.assign(gS->dst.mem.begin(), gS->dst.mem.end());}
    gS->blitAt.push_back(gS->t);
    if (gS->t > 2000000ull && !gS->jumpCalls) {gS->jumpArmed = true; gS->jumpCalls = 1;}
    *bytes = THOR_BMEM_SIZE; return gS->dst.buf();
}
static int clean(void *) {tick(gS->cleanUs); ++gS->cleans; return gS->cleanFail ? 0 : 1;}
static uint64_t now(void *) {return gS->t;}
static void sleepMs(void *, uint32_t ms) {tick(1000ull * ms);}
static const thor_bmem_b7_io kIo = {source, dstFn, clean, now, sleepMs, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};   // T52 shape: whole frames
// T54: the damage ring of the second display (ThorSecond.h) and a range clean that logs what it was asked
static std::vector<uint64_t> gDmg(THOR_SECOND_DMG, 0);
static std::vector<std::pair<uint64_t, uint64_t>> gCleans;
static bool gDmgEmpty = false;
static uint64_t damage(void *, uint32_t last, uint32_t n) {return gDmgEmpty ? 0u : thor_second_dmg_since(gDmg.data(), last, n, n);}
static int cleanRange(void *, uint64_t off, uint64_t len) {gCleans.push_back({off, len}); tick(gS->cleanUs); return 1;}
static const thor_bmem_b7_io kIoD = {source, dstFn, clean, now, sleepMs, nullptr, damage, cleanRange, nullptr, nullptr, nullptr};
// T56: the copy wake-up. The second display's next copy signals (latency latUs); lost: no signal ever arrives (the timeout fallback).
static bool gLost = false; static uint64_t gLatUs = 300; static uint32_t gWaits = 0, gSleeps = 0; static std::vector<uint32_t> gWaitMs;
static int waitFn(void *, uint32_t ms, uint32_t *lat) {
    ++gWaits; gWaitMs.push_back(ms);
    const uint64_t next = gS->t < gS->upAt ? gS->upAt + gS->copyUs : gS->upAt + (uint64_t)(copies() + 1u) * gS->copyUs;
    if (!gLost && next + gLatUs <= gS->t + 1000ull * ms) {tick(next + gLatUs - gS->t); *lat = (uint32_t)gLatUs; return 1;}
    tick(1000ull * ms); return 0;
}
static void sleepCount(void *, uint32_t ms) {++gSleeps; tick(1000ull * ms);}
static const thor_bmem_b7_io kIoE = {source, dstFn, clean, now, sleepCount, nullptr, damage, cleanRange, waitFn, nullptr, nullptr};
}  // namespace b7
static uint32_t b7loop(volatile uint32_t *w, uint32_t polls) {return thor_bmem_b7_loop(w, &b7::kIo, polls);}
static uint32_t b7loopD(volatile uint32_t *w, uint32_t polls) {return thor_bmem_b7_loop(w, &b7::kIoD, polls);}
// ---- T54: the dirty-rect blit. ----
static void testB7Dirty() {
    using namespace b7;
    unsigned t54 = 0;
    // view -> native rectangle: every native pixel of the rectangle maps (thor_bcard_native_to_view) into the view rectangle, and the
    // counts match: the native rectangle is exactly the preimage
    {
        const uint64_t views[] = {THOR_BMEM_B7_FULL, (100ull | 200ull << 16 | 300ull << 32 | 40ull << 48), (0ull | 0ull << 16 | 1ull << 32 | 1ull << 48),
                                  (1239ull | 1079ull << 16 | 1ull << 32 | 1ull << 48), (1200ull | 1000ull << 16 | 40ull << 32 | 80ull << 48)};
        for (uint64_t v : views) {
            thor_bmem_b7_nrect r = {}; CHECK(thor_bmem_b7_native_rect(v, &r));
            const uint32_t vx = v & 0x7fff, vy = (v >> 16) & 0x7fff, vw = (v >> 32) & 0x7fff, vh = (v >> 48) & 0x7fff;
            size_t in = 0, out = 0;
            for (uint32_t y = 0; y < THOR_BCARD_H; y += (vw > 64 ? 7 : 1)) for (uint32_t x = 0; x < THOR_BCARD_W; x += (vh > 64 ? 5 : 1)) {
                uint32_t a, b; thor_bcard_native_to_view(x, y, &a, &b);
                const bool inView = a >= vx && a < vx + vw && b >= vy && b < vy + vh, inNat = x >= r.x0 && x < r.x1 && y >= r.y0 && y < r.y1;
                in += inView && inNat; out += inView != inNat;
            }
            CHECK(out == 0 && in > 0 && (uint64_t)(r.x1 - r.x0) * (r.y1 - r.y0) == (uint64_t)vw * vh);
        }
        thor_bmem_b7_nrect r;
        CHECK(thor_bmem_b7_native_rect(THOR_BMEM_B7_FULL, &r) && r.x0 == 0 && r.x1 == THOR_BCARD_W && r.y0 == 0 && r.y1 == THOR_BCARD_H);
        // refusals: empty, off the view, one past
        CHECK(!thor_bmem_b7_native_rect(0, &r) && !thor_bmem_b7_native_rect(1240ull | 1ull << 32 | 1ull << 48, &r) &&
              !thor_bmem_b7_native_rect(0ull | 1080ull << 16 | 1ull << 32 | 1ull << 48, &r) && !thor_bmem_b7_native_rect(1ull | 1240ull << 32 | 1ull << 48, &r) &&
              !thor_bmem_b7_native_rect(0ull | 1ull << 16 | 1ull << 32 | 1080ull << 48, &r) && !thor_bmem_b7_native_rect(THOR_BMEM_B7_FULL, nullptr));
        ++t54;
    }
    // the rect rotation equals the full rotation inside the rectangle and leaves every other byte alone
    {
        const std::vector<uint32_t> src = picture(21);
        Dst full; CHECK(thor_bmem_b7_rotate(full.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, nullptr, nullptr) == (int)THOR_BCARD_H);
        const uint64_t v = 100ull | 200ull << 16 | 300ull << 32 | 40ull << 48;
        thor_bmem_b7_nrect r; thor_bmem_b7_native_rect(v, &r);
        Dst d; uint32_t tile = 7;
        const int rows = thor_bmem_b7_rotate_rect(d.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, &r, nullptr, nullptr, nullptr, nullptr, &tile);
        CHECK(rows == (int)(r.y1 - r.y0) && tile == 0u);
        // tile_us is the longest single tile, not the time since the rotation began: a clock that advances 7 us per read gives 7
        {
            struct Step {static uint64_t now(void *c) {return *(uint64_t *)c += 7u;}};
            Dst d2; uint64_t clk = 1000u; uint32_t tile2 = 0;
            const thor_bmem_b7_nrect all = {0u, THOR_BCARD_W, 0u, THOR_BCARD_H};
            CHECK(thor_bmem_b7_rotate_rect(d2.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, &all, nullptr, nullptr, Step::now, &clk,
                                           &tile2) == (int)THOR_BCARD_H && tile2 == 7u && clk > 1000u + 7u * 2u);
        }
        size_t bad = 0, stray = 0;
        for (size_t i = 0; i < d.mem.size(); ++i) {
            const int64_t o = (int64_t)i - (int64_t)GUARD;
            const bool inCard = o >= 0 && o < (int64_t)(THOR_BCARD_BYTES / 4);
            const uint32_t y = inCard ? (uint32_t)(o / (THOR_BCARD_STRIDE / 4)) : 0, x = inCard ? (uint32_t)(o % (THOR_BCARD_STRIDE / 4)) : 0;
            const bool inR = inCard && x >= r.x0 && x < r.x1 && y >= r.y0 && y < r.y1;
            if (inR) bad += d.mem[i] != full.mem[i]; else stray += d.mem[i] != 0x5a5a5a5au;
        }
        CHECK(bad == 0 && stray == 0);
        // the full rectangle equals thor_bmem_b7_rotate byte for byte
        Dst d2; thor_bmem_b7_nrect all = {0, THOR_BCARD_W, 0, THOR_BCARD_H};
        CHECK(thor_bmem_b7_rotate_rect(d2.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, &all, nullptr, nullptr, nullptr, nullptr, nullptr) == (int)THOR_BCARD_H &&
              d2.mem == full.mem);
        // refusals store nothing: bad rectangles, the T52 bounds
        Dst d3; const thor_bmem_b7_nrect bads[] = {{0, 0, 0, 1}, {0, 1, 5, 5}, {0, THOR_BCARD_W + 1, 0, 1}, {0, 1, 0, THOR_BCARD_H + 1}, {3, 2, 0, 1}};
        for (auto &b : bads) CHECK(thor_bmem_b7_rotate_rect(d3.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, &b, nullptr, nullptr, nullptr, nullptr, nullptr) == -1);
        CHECK(thor_bmem_b7_rotate_rect(d3.buf(), THOR_BCARD_BYTES - 1u, src.data(), src.size() * 4u, SSTRIDE, &r, nullptr, nullptr, nullptr, nullptr, nullptr) == -1);
        CHECK(thor_bmem_b7_rotate_rect(d3.buf(), THOR_BMEM_SIZE, src.data(), (uint64_t)SSTRIDE * (VH - 1u) + VW * 4u - 1u, SSTRIDE, &r, nullptr, nullptr, nullptr, nullptr, nullptr) == -1);
        CHECK(thor_bmem_b7_rotate_rect(d3.buf(), THOR_BMEM_SIZE, src.data(), src.size() * 4u, SSTRIDE, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr) == -1);
        size_t touched = 0; for (uint32_t x : d3.mem) touched += x != 0x5a5a5a5au;
        CHECK(touched == 0); ++t54;
    }
    // the damage ring: union, clip, lapping, first blit whole
    {
        std::vector<uint64_t> ring(THOR_SECOND_DMG, 0);
        const uint64_t a = 10ull | 20ull << 16 | 5ull << 32 | 5ull << 48, b = 100ull | 2ull << 16 | 10ull << 32 | 1ull << 48;
        ring[3] = a; ring[4] = b;
        CHECK(thor_second_dmg_since(ring.data(), 2, 4, 4) == (10ull | 2ull << 16 | 100ull << 32 | 23ull << 48));
        CHECK(thor_second_dmg_since(ring.data(), 3, 4, 4) == b && thor_second_dmg_since(ring.data(), 4, 4, 4) == 0u);
        CHECK(thor_second_dmg_since(ring.data(), 0, 4, 4) == THOR_SECOND_DMG_FULL && thor_second_dmg_since(nullptr, 3, 4, 4) == THOR_SECOND_DMG_FULL);
        CHECK(thor_second_dmg_since(ring.data(), 1, 1 + THOR_SECOND_DMG, 1 + THOR_SECOND_DMG) == thor_second_dmg_since(ring.data(), 1, 1 + THOR_SECOND_DMG, 1 + THOR_SECOND_DMG) &&
              thor_second_dmg_since(ring.data(), 1, 2 + THOR_SECOND_DMG, 2 + THOR_SECOND_DMG) == THOR_SECOND_DMG_FULL &&
              thor_second_dmg_since(ring.data(), 3, 4, 4 + THOR_SECOND_DMG) == THOR_SECOND_DMG_FULL);
        CHECK(thor_second_dmg_clip(1230ull | 1075ull << 16 | 50ull << 32 | 50ull << 48) == (1230ull | 1075ull << 16 | 10ull << 32 | 5ull << 48) &&
              thor_second_dmg_clip(1240ull | 1ull << 32 | 1ull << 48) == 0u && thor_second_dmg_clip(5ull | 5ull << 16) == 0u);
        CHECK(THOR_SECOND_DMG_FULL == THOR_BMEM_B7_FULL); ++t54;
    }
    // the loop with damage: the first blit is whole, later ones only the damage; the destination equals a full rotation of the
    // latest source in the damaged part and keeps the older picture elsewhere; clean asked only for the rows written
    {
        Sim s; gS = &s; s.src = picture(30); s.src2 = picture(31); s.swapAt = 80000ull; uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w;
        s.blitUs = 0; s.cleanUs = 100; s.copyUs = 50000; s.stopUs = 400000ull;
        gCleans.clear(); gDmgEmpty = false;
        const uint64_t v = 100ull | 200ull << 16 | 300ull << 32 | 40ull << 48;
        for (auto &x : gDmg) x = v;
        const std::vector<uint32_t> old = s.src, now2 = s.src2;
        b7loopD(w, 0);
        thor_bmem_b7_nrect r; thor_bmem_b7_native_rect(v, &r);
        CHECK(w[B7W_BLITS] >= 5u && w[B7W_DIRTY] == w[B7W_BLITS] - 1u && gCleans.size() == w[B7W_BLITS] &&
              gCleans[0].first == 0 && gCleans[0].second == (uint64_t)THOR_BCARD_H * THOR_BCARD_STRIDE &&
              gCleans.back().first == (uint64_t)r.y0 * THOR_BCARD_STRIDE && gCleans.back().second == (uint64_t)(r.y1 - r.y0) * THOR_BCARD_STRIDE);
        size_t bad = 0;
        for (uint32_t y = 0; y < THOR_BCARD_H; ++y) for (uint32_t x = 0; x < THOR_BCARD_W; ++x) {
            const bool inR = x >= r.x0 && x < r.x1 && y >= r.y0 && y < r.y1;
            bad += s.dst.buf()[(size_t)y * (THOR_BCARD_STRIDE / 4u) + x] != expect(inR ? now2 : old, x, y);
        }
        const uint64_t px = (uint64_t)w[B7W_PX_HI] << 32 | w[B7W_PX_LO];
        CHECK(bad == 0 && px == (uint64_t)THOR_BCARD_W * THOR_BCARD_H + (uint64_t)(w[B7W_BLITS] - 1u) * 300u * 40u && w[B7W_SUM_US] > 0u); ++t54;
    }
    // empty damage after the first blit: nothing blitted, counted, the destination keeps the first frame although the source changed
    {
        Sim s; gS = &s; s.src = picture(36); s.src2 = picture(37); s.swapAt = 80000ull; uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w;
        s.blitUs = 0; s.cleanUs = 0; s.copyUs = 50000; s.stopUs = 400000ull; gDmgEmpty = true;
        const std::vector<uint32_t> first = s.src;
        b7loopD(w, 0);
        gDmgEmpty = false;
        size_t bad = 0;
        for (uint32_t y = 0; y < THOR_BCARD_H; y += 3) for (uint32_t x = 0; x < THOR_BCARD_W; x += 3) bad += s.dst.buf()[(size_t)y * (THOR_BCARD_STRIDE / 4u) + x] != expect(first, x, y);
        if (!(w[B7W_BLITS] == 1u && w[B7W_NOOP] >= 5u && bad == 0 && w[B7W_SEEN] + 1u >= copies()))
            printf("  empty damage: blits %u noop %u bad %zu seen %u copies %u\n", w[B7W_BLITS], w[B7W_NOOP], bad, w[B7W_SEEN], copies());
        CHECK(w[B7W_BLITS] == 1u && w[B7W_NOOP] >= 5u && bad == 0 && w[B7W_SEEN] + 1u >= copies()); ++t54;
    }
    // the throttle holds with damage: at most 30 blits in any second, the cap unchanged
    {
        Sim s; gS = &s; s.src = picture(32); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0; s.stopUs = 5000000ull;
        for (auto &x : gDmg) x = 0ull | 0ull << 16 | 64ull << 32 | 64ull << 48;
        b7loopD(w, 0);
        unsigned perSecMax = 0; uint64_t minGap = ~0ull;
        for (size_t i = 1; i < s.blitAt.size(); ++i) minGap = std::min(minGap, s.blitAt[i] - s.blitAt[i - 1]);
        for (size_t i = 0; i < s.blitAt.size(); ++i) {unsigned c = 0; for (size_t j = i; j < s.blitAt.size() && s.blitAt[j] < s.blitAt[i] + 1000000ull; ++j) ++c; perSecMax = std::max(perSecMax, c);}
        CHECK(perSecMax <= 30u && minGap >= THOR_BMEM_B7_MIN_US && w[B7W_BLITS] > 100u); ++t54;
    }
    // the phases of the longest blit: a late wake (sleep returns 3 s late once), a slow tile, a slow clean are each attributed
    {
        struct Late {static void sleep(void *, uint32_t ms) {tick(1000ull * ms + (gS->t > 1000000ull && gS->t < 1010000ull ? 3000000ull : 0u));}};
        static const thor_bmem_b7_io late = {source, dstFn, clean, now, Late::sleep, nullptr, damage, cleanRange, nullptr, nullptr, nullptr};
        Sim s; gS = &s; s.src = picture(33); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 2000; s.stopUs = 6000000ull;
        for (auto &x : gDmg) x = THOR_SECOND_DMG_FULL;
        thor_bmem_b7_loop(w, &late, 0);
        CHECK(w[B7W_SLEEP_OVER] >= 3000000u && w[B7W_MAX_WAIT] >= 3000000u - 40000u && w[B7W_MAX_COPY] == 0u && w[B7W_MAX_CLEAN] == 2000u &&
              w[B7W_MAX_US] >= w[B7W_MAX_COPY] + w[B7W_MAX_CLEAN] && w[B7W_MAX_ROWS] == THOR_BCARD_H);
        printf("b7 phases (late wake): max us %u = copy %u + clean %u, wait %u, tile %u, sleep over %u\n", w[B7W_MAX_US], w[B7W_MAX_COPY], w[B7W_MAX_CLEAN],
               w[B7W_MAX_WAIT], w[B7W_MAX_TILE], w[B7W_SLEEP_OVER]);
        // a slow tile: the clock jumps 3.3 s inside one tile (the thread preempted mid-blit) -> max copy and max tile carry it
        struct Slow {static uint64_t now(void *) {if (gS->jumpArmed && ++gS->jumpCalls == 3) {gS->jumpArmed = false; tick(3300000ull);} return gS->t;}};
        static const thor_bmem_b7_io slow = {source, dstFn, clean, Slow::now, sleepMs, nullptr, damage, cleanRange, nullptr, nullptr, nullptr};
        Sim s2; gS = &s2; s2.src = picture(34); uint32_t w2[THOR_BMEM_B7_WORDS] = {}; s2.w = w2; s2.blitUs = 0; s2.cleanUs = 500; s2.stopUs = 8000000ull;
        thor_bmem_b7_loop(w2, &slow, 0);
        CHECK(w2[B7W_MAX_US] >= 3300000u && w2[B7W_MAX_COPY] >= 3300000u && w2[B7W_MAX_TILE] >= 3300000u && w2[B7W_MAX_CLEAN] == 500u && w2[B7W_MAX_WAIT] < 40000u);
        printf("b7 phases (preempted tile): max us %u = copy %u (tile %u) + clean %u, wait %u\n", w2[B7W_MAX_US], w2[B7W_MAX_COPY], w2[B7W_MAX_TILE],
               w2[B7W_MAX_CLEAN], w2[B7W_MAX_WAIT]);
        ++t54;
    }
    // the stop mid-blit with damage: rows cut short count as part, the loop ends
    {
        Sim s; gS = &s; s.src = picture(35); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0; s.stopInDst = true;
        for (auto &x : gDmg) x = THOR_SECOND_DMG_FULL;
        const uint32_t p = b7loopD(w, 1000u);
        size_t touched = 0; for (uint32_t v : s.dst.mem) touched += v != 0x5a5a5a5au;
        CHECK(touched == 0 && w[B7W_PART] == 1u && w[B7W_BLITS] == 0u && p < 1000u); ++t54;
    }
    CHECK(B7W_USED <= THOR_BMEM_B7_WORDS && THOR_BMEM_B7_WORDS == 40u);
    printf("b7 T54: %u check groups (view->native, rect rotation, damage ring, dirty loop, empty damage, throttle, phases, stop)\n", t54);
}
static void testB7() {
    using namespace b7;
    rotate();
    // throttle: copies at 60/s for 10 s of model time -> at most 30 blits/s, every new copy either blitted or counted as skipped
    {
        Sim s; gS = &s; s.src = picture(3); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w;
        s.blitUs = 0; s.cleanUs = 0; s.stopUs = 10000000ull;   // the loop keeps its throttle state for one call: run it until the stop
        b7loop(w, 0);
        const uint32_t n = copies();
        CHECK(w[B7W_BLITS] >= 250u && w[B7W_BLITS] <= 301u &&   // 4 ms polls: about 36 ms apart at 60 copies/s, never under 33.334
               w[B7W_PART] == 0u && w[B7W_CERR] == 0u);
        CHECK(w[B7W_BLITS] + w[B7W_SKIP] + (n - w[B7W_SEEN]) == n && w[B7W_SKIP] > 250u); ++tests;
        // and the rate check directly: due only 33.334 ms after the last blit began, never for the same copy twice
        CHECK(!thor_bmem_b7_due(5, 5, 1000000, 0, 1) && thor_bmem_b7_due(6, 5, 33334, 0, 1) && !thor_bmem_b7_due(6, 5, 33333, 0, 1) &&
              thor_bmem_b7_due(1, 0, 0, 0, 0) && !thor_bmem_b7_due(0, 0, 1000000, 0, 0)); ++tests;
        CHECK(thor_bmem_b7_skipped(10, 7) == 2u && thor_bmem_b7_skipped(8, 7) == 0u && thor_bmem_b7_skipped(7, 7) == 0u); ++tests;
        // the scanout FNV every 60th blit equals the FNV of the card bytes as blitted
        CHECK(w[B7W_FNV_N] == w[B7W_BLITS] / 60u && w[B7W_FNV_AT] == 60u * w[B7W_FNV_N] &&
              w[B7W_FNV] == thor_bmem_b7_fnv((const volatile uint8_t *)s.dst.buf(), THOR_BCARD_BYTES)); ++tests;
        uint64_t minGap = ~0ull; unsigned perSecMax = 0;
        for (size_t i = 1; i < s.blitAt.size(); ++i) minGap = std::min(minGap, s.blitAt[i] - s.blitAt[i - 1]);
        for (size_t i = 0; i < s.blitAt.size(); ++i) {unsigned c = 0; for (size_t j = i; j < s.blitAt.size() && s.blitAt[j] < s.blitAt[i] + 1000000ull; ++j) ++c; perSecMax = std::max(perSecMax, c);}
        CHECK(minGap >= THOR_BMEM_B7_MIN_US && perSecMax <= 30u && s.blitAt.size() == w[B7W_BLITS]); ++tests;
        printf("b7 throttle: blits at least %llu us apart, at most %u in any 1 s window\n", (unsigned long long)minGap, perSecMax);
        printf("b7 throttle: %u copies in 10 s -> %u blits, %u skipped, fnv rows %u\n", n, w[B7W_BLITS], w[B7W_SKIP], w[B7W_FNV_N]);
    }
    // slow copies (10/s): every copy blitted, none skipped
    {
        Sim s; gS = &s; s.src = picture(4); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.copyUs = 100000; s.blitUs = 0; s.cleanUs = 0;
        s.stopUs = 5000000ull; b7loop(w, 0);
        if (w[B7W_SKIP] || w[B7W_BLITS] + 1u < copies()) printf("  b7 slow: blits %u skip %u copies %u seen %u\n", w[B7W_BLITS], w[B7W_SKIP], copies(), w[B7W_SEEN]);
        CHECK(w[B7W_SKIP] == 0u && w[B7W_BLITS] == w[B7W_SEEN] && w[B7W_BLITS] + 1u >= copies()); ++tests;   // the stop may land before the last copy
    }
    // the second display not up yet: waits, no store; up later: blits
    {
        Sim s; gS = &s; s.src = picture(5); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.upAt = 2000000; s.blitUs = 0; s.cleanUs = 0;
        b7loop(w, 19u);   // 19 polls of 100 ms while the second display is not up
        size_t touched = 0; for (uint32_t v : s.dst.mem) touched += v != 0x5a5a5a5au;
        CHECK(touched == 0 && w[B7W_BLITS] == 0u && w[B7W_WAIT_SECOND] == 19u && s.t < s.upAt);
        s.stopUs = 3000000ull; b7loop(w, 0);
        CHECK(w[B7W_BLITS] > 20u); ++tests;
    }
    // stop after undo: STOP set at 3 s; the loop returns; no store after the stop; a later loop call does nothing
    {
        Sim s; gS = &s; s.src = picture(6); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.stopUs = 3000000; s.blitUs = 0;
        const uint32_t polls = b7loop(w, 0);   // runs until the stop
        CHECK(polls > 0u && s.stopSetAt != ~0ull && s.dst.mem == s.atStop && w[B7W_BLITS] > 50u);
        const std::vector<uint32_t> after(s.dst.mem);
        s.src = picture(7);
        CHECK(b7loop(w, 1000u) == 0u && s.dst.mem == after); ++tests;
    }
    // the stop lands during a blit (the rotation sees it at its next tile): part counted, the rest of the frame not written, no store after
    {
        Sim s; gS = &s; s.src = picture(8); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0;
        s.stopUs = 1000000ull; b7loop(w, 0);
        const uint32_t blits = w[B7W_BLITS];
        // one direct rotation with a stop after 10 tiles: 160 rows written, the rest untouched
        Dst d; int tiles = 0;
        auto stopAfter = [](void *c) -> int {int *t = (int *)c; return ++*t > 10;};
        const int rows = thor_bmem_b7_rotate(d.buf(), THOR_BMEM_SIZE, s.src.data(), s.src.size() * 4u, SSTRIDE, stopAfter, &tiles);
        size_t past = 0; for (size_t i = 160u * (THOR_BCARD_STRIDE / 4u); i < THOR_BCARD_BYTES / 4; ++i) past += d.buf()[i] != 0x5a5a5a5au;
        CHECK(rows == 160 && past == 0 && blits > 0u); ++tests;
        // the loop, the undo starting after its due check and before its rotation: no store at all, part 1, the loop ends
        Sim s2; gS = &s2; s2.src = picture(9); uint32_t w2[THOR_BMEM_B7_WORDS] = {}; s2.w = w2; s2.blitUs = 0; s2.cleanUs = 0; s2.stopInDst = true;
        const uint32_t p2 = b7loop(w2, 1000u);
        size_t touched = 0; for (uint32_t v : s2.dst.mem) touched += v != 0x5a5a5a5au;
        CHECK(touched == 0 && w2[B7W_BLITS] == 0u && w2[B7W_PART] == 1u && p2 < 1000u && s2.dst.mem == s2.atStop); ++tests;
    }
    // a source shorter than 1080 rows: refused, nothing stored, the thread ends with WHY_SRC
    {
        Sim s; gS = &s; s.src = picture(10); s.srcBad = true; uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w;
        const uint32_t polls = b7loop(w, 1000u);
        size_t touched = 0; for (uint32_t v : s.dst.mem) touched += v != 0x5a5a5a5au;
        CHECK(touched == 0 && (w[B7W_WHY] & THOR_BMEM_B7_WHY_SRC) && polls < 1000u && w[B7W_BLITS] == 0u); ++tests;
    }
    // clean failures counted, the blit goes on; durations: last / max / clean
    {
        Sim s; gS = &s; s.src = picture(12); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.cleanFail = 1; s.blitUs = 0; s.cleanUs = 1500;
        s.stopUs = 1000000ull; b7loop(w, 0);
        CHECK(w[B7W_CERR] == w[B7W_BLITS] && w[B7W_BLITS] > 10u && w[B7W_CLEAN_US] == 1500u && w[B7W_LAST_US] == 1500u && w[B7W_MAX_US] == 1500u); ++tests;
    }
    printf("b7: %u check groups (rotate, throttle, not-up, stop after undo, stop mid-blit, short source, clean errors)\n", tests);
}

// T56: thor-b7-hz, the event wait and its timeout fallback (no IOSleep polling while the wait exists).
static void testB7Event() {
    using namespace b7;
    rotate();
    CHECK(thor_bmem_b7_min_us(0, 0) == 16667u && thor_bmem_b7_min_us(1, 0) == 16667u && thor_bmem_b7_min_us(1, 60) == 16667u &&
          thor_bmem_b7_min_us(1, 61) == 16667u && thor_bmem_b7_min_us(1, 1000) == 16667u && thor_bmem_b7_min_us(1, 30) == 33334u &&
          thor_bmem_b7_min_us(1, 1) == 1000000u && thor_bmem_b7_min_us(1, 45) == 22223u); ++tests;
    CHECK(thor_bmem_b7_due_us(6, 5, 16667, 0, 1, 16667) && !thor_bmem_b7_due_us(6, 5, 16666, 0, 1, 16667) &&
          thor_bmem_b7_due_us(6, 5, 33334, 0, 1, 0) && !thor_bmem_b7_due_us(6, 5, 33333, 0, 1, 0) && !thor_bmem_b7_due_us(5, 5, 99999999, 0, 1, 16667) &&
          thor_bmem_b7_due_us(1, 0, 0, 0, 0, 16667) && !thor_bmem_b7_due_us(0, 0, 99999999, 0, 0, 16667)); ++tests;
    CHECK(thor_bmem_b7_wait_ms(5, 5, 0, 0, 1, 16667) == THOR_BMEM_B7_IDLE_MS && thor_bmem_b7_wait_ms(0, 0, 0, 0, 0, 16667) == THOR_BMEM_B7_IDLE_MS &&
          thor_bmem_b7_wait_ms(6, 5, 10000, 0, 1, 16667) == 7u && thor_bmem_b7_wait_ms(6, 5, 16000, 0, 1, 16667) == 1u &&
          thor_bmem_b7_wait_ms(6, 5, 16666, 0, 1, 16667) == 1u && thor_bmem_b7_wait_ms(6, 5, 0, 0, 1, 0) == 34u &&
          thor_bmem_b7_wait_ms(6, 5, 100, 0, 1, 16667) == 17u &&
          thor_bmem_b7_wait_ms(6, 5, 20000, 0, 1, 16667) == 1u && thor_bmem_b7_wait_ms(6, 5, 5, 10, 1, 16667) == 1u); ++tests;   // never 0 ms
    // 60 copies/s, cap 60: about 60 blits/s, each blit at most the wake latency after its copy, no IOSleep
    {
        Sim s; gS = &s; s.src = picture(5); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0; s.stopUs = 10000000ull;
        w[B7W_MIN_US] = thor_bmem_b7_min_us(0, 0); gLost = false; gWaits = gSleeps = 0; gWaitMs.clear();
        thor_bmem_b7_loop(w, &kIoE, 0);
        const uint32_t n = copies();
        CHECK(w[B7W_BLITS] >= 560u && w[B7W_BLITS] <= 601u && gSleeps == 0u && w[B7W_WAKES] >= 550u && w[B7W_MAX_LAT] == gLatUs); ++tests;
        CHECK(w[B7W_BLITS] + w[B7W_SKIP] + (n - w[B7W_SEEN]) == n); ++tests;
        uint64_t minGap = ~0ull; unsigned perSecMax = 0;
        for (size_t i = 1; i < s.blitAt.size(); ++i) minGap = std::min(minGap, s.blitAt[i] - s.blitAt[i - 1]);
        for (size_t i = 0; i < s.blitAt.size(); ++i) {unsigned c = 0; for (size_t j = i; j < s.blitAt.size() && s.blitAt[j] < s.blitAt[i] + 1000000ull; ++j) ++c; perSecMax = std::max(perSecMax, c);}
        CHECK(minGap >= 16667u && perSecMax <= 60u); ++tests;
        printf("b7 event: %u copies -> %u blits (%u wakes, %u timeouts, %u sleeps), gap >= %llu us, <= %u/s\n", n, w[B7W_BLITS], w[B7W_WAKES], w[B7W_TMOS], gSleeps,
               (unsigned long long)minGap, perSecMax);
    }
    // the same at 30 copies/s with thor-b7-hz=30
    {
        Sim s; gS = &s; s.src = picture(6); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0; s.stopUs = 5000000ull; s.copyUs = 33334;
        w[B7W_MIN_US] = thor_bmem_b7_min_us(1, 30); gLost = false; gWaits = gSleeps = 0;
        thor_bmem_b7_loop(w, &kIoE, 0);
        CHECK(w[B7W_BLITS] >= 140u && w[B7W_BLITS] <= 151u && gSleeps == 0u); ++tests;
    }
    // lost wake-ups: the timeout alone still blits each copy, at most THOR_BMEM_B7_IDLE_MS late
    {
        Sim s; gS = &s; s.src = picture(7); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0; s.stopUs = 5000000ull; s.copyUs = 230011;
        w[B7W_MIN_US] = thor_bmem_b7_min_us(0, 0); gLost = true; gWaits = gSleeps = 0; gWaitMs.clear();
        thor_bmem_b7_loop(w, &kIoE, 0);
        CHECK(w[B7W_WAKES] == 0u && w[B7W_TMOS] > 0u && gSleeps == 0u && w[B7W_BLITS] + 1u >= copies() && w[B7W_SKIP] == 0u); ++tests;
        uint64_t worst = 0;
        for (uint64_t c = 1; c * s.copyUs < s.stopUs - 230011; ++c) {
            uint64_t first = ~0ull; for (uint64_t at : s.blitAt) if (at >= c * s.copyUs) {first = at; break;}
            worst = std::max(worst, first - c * s.copyUs);
        }
        CHECK(worst <= 1000ull * THOR_BMEM_B7_IDLE_MS); ++tests;
        bool allIdle = true; for (uint32_t ms : gWaitMs) allIdle = allIdle && ms >= 1u && ms <= THOR_BMEM_B7_IDLE_MS;
        CHECK(allIdle); ++tests;
        printf("b7 lost wake-ups: %u blits of %u copies, worst %llu us after its copy\n", w[B7W_BLITS], copies(), (unsigned long long)worst);
        gLost = false;
    }
    // stop still ends the loop at once from a wait (no store after the undo started)
    {
        Sim s; gS = &s; s.src = picture(8); uint32_t w[THOR_BMEM_B7_WORDS] = {}; s.w = w; s.blitUs = 0; s.cleanUs = 0; s.stopUs = 1000000ull;
        w[B7W_MIN_US] = thor_bmem_b7_min_us(0, 0);
        thor_bmem_b7_loop(w, &kIoE, 0);
        CHECK(s.stopSetAt != ~0ull && s.atStop == std::vector<uint32_t>(s.dst.mem.begin(), s.dst.mem.end())); ++tests;
    }
    // no wait (null): T54's IOSleep polling and its 30/s cap, unchanged
    CHECK(kIo.wait == nullptr && kIoD.wait == nullptr); ++tests;
    CHECK(THOR_BMEM_B7_PRI == 47 && B7W_USED <= THOR_BMEM_B7_WORDS); ++tests;
}

int main(int argc, char **argv) {
    const char *root = nullptr;
    for (int i = 1; i + 1 < argc; ++i) if (!strcmp(argv[i], "--root")) root = argv[i + 1];
    testValidate();
    testAllow();
    testPattern();
    testRows(root);
    testB5();
    testB7();
    testB7Dirty();
    testB7Event();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
