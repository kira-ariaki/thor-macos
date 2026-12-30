// SPDX-License-Identifier: BSD-2-Clause-Patent
// GT9916 (Goodix Berlin, Samsung 6936 firmware) touch for gts9uwifi, polled over QUP1 SE4 I2C (SE-DMA), default off.
// Boot-arg `gt9916=<n>` (native_touch_probe hands over to gt9916_touch_start and skips the Novatek path):
//   1  read-only checks: GCC branch state of the QUP1 S4 path, apps SMMU mapping of stream 0xa3, SDA/SCL/INT levels;
//      then SE init (same writes as UEFI) and two identification reads (FW version 0x10014, IC info 0x10070)
//   2  stage 1, then the event loop: INT (GPIO25, active low) low -> read 26 bytes at touch_data_addr, second read if the
//      parser asks, acknowledge, publish to the HID seqlock through native_touch_publish_mapped
// Options: gt9916-poll-ms (INT-high sleep, default 1), gt9916-ack-idle (ack status-0 reads with INT low, default 1 as UEFI
// fb89-fb91 did), gt9916-smmu-write (1 = allow the SmmuBypass.h planner to add the mapping if UEFI's is gone; default 0 =
// stop with an error).
// Not done here, on purpose: no GCC writes (clocks come from UEFI ClockDxe; a gated branch stops the probe before any SE
// access), no TLMM writes (pins as UEFI left them), no regulator/reset GPIO, no interrupt controller attach.
// Register sequences are copied from UniXNU DarwinBootPkg DarwinBoot.c (fb92), which read this chip on the device:
//   S9uGeniXfer 582-621, S9uBerlinRd 627-639, SE init 857-873, IC info parse 878-892, poll/ack 684-736.
// Every value below is either from there or from TouchBoard.h; nothing in this file has run on the device yet.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <string.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "TouchBoard.h"
#include "SmmuBypass.h"
#include "gt9916_evt.h"
void native_touch_publish_mapped(unsigned count, const int *ids, const int *xs, const int *ys);
}

// Diagnostics, read by BootLog.c ([gt9916] rows). Index meanings in BootLog.c next to the rows.
extern "C" {
volatile uint32_t native_gt9916_stats[32];
volatile uint32_t native_gt9916_hist[12];      // frames by touch count n = 0..10, [11] = n > 10
volatile uint8_t native_gt9916_bad[2][26];     // first header-checksum failure, first data-checksum failure (first 26 bytes)
volatile uint32_t native_gt9916_badn[12];      // data-checksum failures by touch count n (gt2)
volatile uint8_t native_gt9916_badraw[8][76];  // first eight data-checksum failures, whole frame (8 + 4*16 + 2 = 74 bytes max kept)
volatile uint32_t native_gt9916_badlen[8];     // need_len | n << 8 | early-mask << 12 | intlow-at-capture << 16
volatile uint8_t native_gt9916_reraw[8][76];   // single-transaction re-read of the same frame, taken before the ack
volatile uint32_t native_gt9916_diag[40];      // gt2/gt3 diagnostics, D_* below
}

namespace {
enum {
    S_ARG, S_STEP, S_ERR, S_VOTE, S_CB_S4, S_CB_CORE, S_CB_CORE2X, S_CB_MAHB, S_CB_SAHB, S_SMMU, S_DMA_LO, S_DMA_HI, S_DIF,
    S_PINS, S_ID, S_TDA, S_POLLS, S_INTLOW, S_XERR, S_EVENTS, S_IDLE, S_BADH, S_BADD, S_BADN, S_ACKS, S_PUB, S_BACKOFF,
    S_MAXHELD, S_IDMASK, S_LASTXY, S_FRAMES, S_KEPT
};
volatile uint32_t *const st = native_gt9916_stats;
// gt2 diagnostics (Fable review 2026-11-10): no change to the read strategy, only counters and one extra read on a bad frame.
enum {
    D_XFER_OK, D_EARLY, D_BUSY_BEFORE, D_N_EQ, D_N_NE, D_RR, D_RR_HDR_CHG, D_RR_TAIL_CHG_OK, D_RR_TAIL_CHG_BAD, D_RR_SAME,
    D_RR_XERR, D_PEEK, D_PEEK_NZ, D_PEEK_HOK, D_PEEK_TOUCH, D_PEEK_OK2, D_PEEK_OK1, D_PEEK_XERR, D_TRUNC, D_FIRST_EARLY,
    D_SECOND_EARLY, D_RR_A5,
    // gt3: single-transaction frame reads, torn-frame retries
    D_BIG, D_RETRY, D_RETRY_OK, D_RETRY_FAIL, D_MAXK,
    // gt3b: header-checksum retries (gt3 saw 7 torn headers inside one transaction: byte 1 counter read one step behind its
    // checksum), and raw coordinate extremes for the corner test
    D_HRETRY, D_HRETRY_OK, D_XMIN, D_XMAX, D_YMIN, D_YMAX
};
volatile uint32_t *const dg = native_gt9916_diag;
unsigned gEarlyMask;   // bit per transfer of the current frame that returned through the "DMA done + 500 us" path
void step(uint32_t s) {st[S_STEP] = s;}
void fail(uint32_t s, int code) {st[S_STEP] = s; st[S_ERR] = static_cast<uint32_t>(code);}

struct Region {OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0;};
bool mapRegion(uint64_t phys, uint64_t length, Region &region) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}
inline uint32_t rd32(uintptr_t base, uint32_t reg) {return *reinterpret_cast<volatile uint32_t *>(base + reg);}
inline void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
uint32_t smmuRd(void *ctx, unsigned o) {return rd32(reinterpret_cast<uintptr_t>(ctx), o);}
void smmuWr(void *ctx, unsigned o, uint32_t v) {wr32(reinterpret_cast<uintptr_t>(ctx), o, v);}

// DarwinBoot S9uCacheFlush: clean+invalidate by line over the range.
void cacheFlush(const void *p, size_t len) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    size_t line = 4u << ((ctr >> 16) & 15);
    uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1), end = reinterpret_cast<uintptr_t>(p) + len;
    for (; a < end; a += line) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}
uint64_t ticks() {uint64_t t; __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(t) :: "memory"); return t;}
uint64_t tickHz() {uint64_t f; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f)); return f ? f : 19200000;}
void spinUs(unsigned us) {
    const uint64_t t0 = ticks(), n = tickHz() * us / 1000000 + 1;
    while (ticks() - t0 < n) {}
}

constexpr uint64_t kGcc = TB_GCC_BASE;
constexpr uint64_t kTlmm = TB_TLMM_BASE;
constexpr uint32_t kIntIo = 0x4;            // TLMM io_reg = ctl + 4 (TouchBoard.h tb_tlmm_io); bit 0 = input level
constexpr uint32_t kRxOff = 64;             // DarwinBoot page layout: [0..7] address/ack bytes, [64..) read data

struct Session {
    Region gccS4, gccHalt, gccVote, tlmmInt, tlmmI2c, se, smmu;
    IOBufferMemoryDescriptor *dma = nullptr;
    uint8_t *page = nullptr;
    uint64_t phys = 0;
    uint32_t tda = 0;
};
Session gS;

inline uint32_t se(uint32_t reg) {return rd32(gS.se.va, reg);}
inline void seW(uint32_t reg, uint32_t v) {wr32(gS.se.va, reg, v);}
inline uint32_t intLevel() {return rd32(gS.tlmmInt.va, kIntIo) & 1;}

// DarwinBoot S9uGeniXfer (582-621): 0 ok, 1 timeout, 2 NACK/failure, 4 DMA AHB error. Same registers, same order. The 20 ms
// budget is a counter deadline; the first 200 us spin in 10 us steps (a 5-byte write finishes inside that), then 100 us
// blocking waits so a 26-byte read does not keep a core busy.
bool gLastEarly;
uint32_t geniXfer(bool rd, uint64_t buf, uint32_t len, bool stretch) {
    uint32_t m = 0, dm = 0, rc = 1;
    bool early = false;
    const uint32_t dOff = rd ? 0xD00 : 0xC00;
    if (se(0x40) & 1) dg[D_BUSY_BEFORE] = dg[D_BUSY_BEFORE] + 1;   // SE_GENI_STATUS bit 0: previous command still active
    seW(0x618, 0xFFFFFFFF); seW(0xC44, 0xFFFFFFFF); seW(0xD44, 0xFFFFFFFF);
    seW(rd ? 0x270 : 0x26C, len);
    seW(0x600, ((rd ? 2U : 1U) << 27) | (0x5DU << 9) | (stretch ? 4U : 0U));
    seW(dOff + 0x4C, 7);
    seW(dOff + 0x30, static_cast<uint32_t>(buf));
    seW(dOff + 0x34, static_cast<uint32_t>(buf >> 32));
    seW(dOff + 0x38, rd ? 0 : 1);
    seW(dOff + 0x3C, len);
    const uint64_t t0 = ticks(), hz = tickHz(), limit = hz / 50, earlyT = hz / 2000;   // 20 ms, 500 us
    for (unsigned i = 0;; ++i) {
        if (i < 20) spinUs(10); else IODelay(100);
        m = se(0x610); dm = se(dOff + 0x40);
        if (dm & 4) {rc = 4; break;}
        if (m & ((1U << 3) | (1U << 5) | (1U << 10) | (1U << 12) | (1U << 13) | (1U << 2) | (1U << 1))) {rc = 2; break;}
        if ((dm & 1) && (m & 1)) {rc = 0; break;}
        if ((dm & 1) && ticks() - t0 > earlyT) {rc = 0; early = true; break;}   // DarwinBoot 604: DMA done and > 50 polls
        if (ticks() - t0 > limit) {rc = 1; break;}
    }
    if (rc) {   // cancel, then abort, then DMA FSM reset (DarwinBoot 609-618)
        unsigned i;
        seW(0x604, 4);
        for (i = 0; i < 1000 && !(se(0x610) & (1U << 4)); ++i) spinUs(10);
        if (i >= 1000) {
            seW(0x604, 2);
            for (i = 0; i < 1000 && !(se(0x610) & (1U << 5)); ++i) spinUs(10);
        }
        seW(dOff + 0x58, 1);
        for (i = 0; i < 1000 && !(se(dOff + 0x40) & (1U << 3)); ++i) spinUs(10);
    }
    seW(0x618, 0xFFFFFFFF); seW(0xC44, 0xFFFFFFFF); seW(0xD44, 0xFFFFFFFF);
    if (rc == 0) {dg[D_XFER_OK] = dg[D_XFER_OK] + 1; if (early) dg[D_EARLY] = dg[D_EARLY] + 1;}
    gLastEarly = early;
    return rc;
}
void putAddr(uint32_t reg) {
    gS.page[0] = static_cast<uint8_t>(reg >> 24); gS.page[1] = static_cast<uint8_t>(reg >> 16);
    gS.page[2] = static_cast<uint8_t>(reg >> 8); gS.page[3] = static_cast<uint8_t>(reg);
}
// DarwinBoot S9uBerlinRd (627-639): 4-byte BE address write (stretch), then len bytes into page+64+at.
uint32_t berlinRd(uint32_t reg, uint32_t len, uint32_t at) {
    putAddr(reg);
    memset(gS.page + kRxOff + at, 0xA5, len);
    cacheFlush(gS.page, 4096);
    uint32_t rc = geniXfer(false, gS.phys, 4, true);
    if (rc) return 0x10 | rc;
    const bool e1 = gLastEarly;
    rc = geniXfer(true, gS.phys + kRxOff + at, len, false);
    gEarlyMask = (gEarlyMask << 2) | (e1 ? 1u : 0u) | (gLastEarly ? 2u : 0u);
    cacheFlush(gS.page, 4096);
    return rc ? (0x20 | rc) : 0;
}
// goodix_berlin_ack: write 0 to touch_data_addr (DarwinBoot 733-735).
uint32_t berlinAck() {
    putAddr(gS.tda); gS.page[4] = 0;
    cacheFlush(gS.page, 4096);
    return geniXfer(false, gS.phys, 5, false);
}
// DarwinBoot S9uSumOk: checksum plus Linux's dummy-data test, used for the FW version and IC info blocks.
bool blockOk(const uint8_t *d, uint32_t n) {
    bool live = false;
    for (uint32_t i = 0; i + 2 < n; ++i) if (d[i] != 0 && d[i] != 0xFF) live = true;
    return live && gt_checksum_valid(d, n);
}

// A QUP branch counts as running when CLK_OFF is clear, or when it is hardware-gated (bit 1) and its vote bit is set.
// Stricter than TouchProbe's enable() (which accepts bit 1 alone): a gated branch with no vote would hang the first SE read.
bool branchOn(uint32_t cbcr, uint32_t vote, uint32_t bit) {
    return !(cbcr & TB_CBCR_CLK_OFF) || ((cbcr & 2u) && (vote & bit));
}

int checks(unsigned smmuWrite) {
    step(10);
    if (!mapRegion(kGcc + 0x18000, 0x1000, gS.gccS4) || !mapRegion(kGcc + 0x23000, 0x1000, gS.gccHalt) ||
        !mapRegion(kGcc + 0x52000, 0x1000, gS.gccVote) || !mapRegion(kTlmm + tb_tlmm_ctl(TB_GPIO_IRQ), 0x1000, gS.tlmmInt) ||
        !mapRegion(kTlmm + tb_tlmm_ctl(44), 2 * TB_GPIO_STRIDE, gS.tlmmI2c)) return -12;
    // Single-register reads only.
    const uint32_t vote = rd32(gS.gccVote.va, TB_GCC_VOTE_ENABLE & 0xfff);
    const uint32_t s4 = rd32(gS.gccS4.va, TB_HALT_S4 & 0xfff), core = rd32(gS.gccHalt.va, TB_HALT_CORE & 0xfff),
                   core2x = rd32(gS.gccHalt.va, TB_HALT_CORE_2X & 0xfff), mahb = rd32(gS.gccHalt.va, TB_HALT_M_AHB & 0xfff),
                   sahb = rd32(gS.gccHalt.va, TB_HALT_S_AHB & 0xfff);
    st[S_VOTE] = vote; st[S_CB_S4] = s4; st[S_CB_CORE] = core; st[S_CB_CORE2X] = core2x; st[S_CB_MAHB] = mahb; st[S_CB_SAHB] = sahb;
    if (!branchOn(s4, vote, TB_VOTE_WRAP1_S4) || !branchOn(core, vote, TB_VOTE_WRAP1_CORE) ||
        !branchOn(mahb, vote, TB_VOTE_WRAP1_M_AHB) || !branchOn(sahb, vote, TB_VOTE_WRAP1_S_AHB)) return -110;
    step(11);
    const uint32_t sda = rd32(gS.tlmmI2c.va, kIntIo) & 1, scl = rd32(gS.tlmmI2c.va, TB_GPIO_STRIDE + kIntIo) & 1;
    st[S_PINS] = sda | (scl << 1) | (intLevel() << 2);
    if (!sda || !scl) return -5;                                         // DarwinBoot 826: both must idle high
    step(12);
    // One 4 KiB page below 4 GiB, as UEFI's AllocatePages(AllocateMaxAddress 0xFFFFFFFF). Cached; coherence by cacheFlush.
    gS.dma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous), 4096, 0xFFFFF000ULL);
    if (!gS.dma || gS.dma->prepare() != kIOReturnSuccess) return -12;
    addr64_t segLen = 0;
    gS.phys = gS.dma->getPhysicalSegment(0, &segLen);
    gS.page = static_cast<uint8_t *>(gS.dma->getBytesNoCopy());
    st[S_DMA_LO] = static_cast<uint32_t>(gS.phys); st[S_DMA_HI] = static_cast<uint32_t>(gS.phys >> 32);
    if (!gS.page || !gS.phys || segLen < 4096) return -14;
    memset(gS.page, 0, 4096);
    cacheFlush(gS.page, 4096);
    step(13);
    if (!mapRegion(TB_APPS_SMMU_BASE, TB_APPS_SMMU_SIZE, gS.smmu)) return -12;
    struct smmu_io io = {reinterpret_cast<void *>(gS.smmu.va), smmuRd, smmuWr};
    struct smmu_plan plan = smmu_plan_bypass(&io, TB_QUP_SMMU_SID, gS.phys, 4096);
    uint32_t wrote = 0;
    if (!plan.error && !(plan.reuse && plan.bank_ready)) {
        if (!smmuWrite) plan.error = "UEFI mapping gone";
        else if (const char *e = smmu_configure_bypass(&io, &plan, TB_QUP_SMMU_SID)) plan.error = e;
        else wrote = 1;
    }
    st[S_SMMU] = (plan.slot & 0xff) | ((plan.bank & 0xff) << 8) | (static_cast<uint32_t>(plan.reuse) << 16) |
                 (static_cast<uint32_t>(plan.bank_ready) << 17) | (wrote << 18) | (plan.error ? (1u << 31) : 0);
    if (plan.error) return -100;
    step(14);   // next access is the first SE register: a hang here means the SE is not clocked after all
    if (!mapRegion(TB_SE_BASE, TB_SE_SIZE, gS.se)) return -12;
    const uint32_t dif = se(0xE20);                                      // DMA_IF_EN_RO, read only
    st[S_DIF] = dif;
    if (!(dif & 1)) return -6;
    step(15);
    // SE init, DarwinBoot 857-873 verbatim (geni_se_init + packing + 100 kHz from 19.2 MHz {div 7, high 10, low 12, cycle 26}).
    seW(0xE18, 0);
    seW(0x618, 0xFFFFFFFF); seW(0x648, 0xFFFFFFFF);
    seW(0xC44, 0xFFFFFFFF); seW(0xD44, 0xFFFFFFFF);
    seW(0xE1C, 0xFFFFFFFF);
    seW(0x28, se(0x28) | 0x7F);
    seW(0xE30, se(0xE30) | 0xF);
    seW(0x24, 0x7F);
    seW(0x20, 1);
    seW(0xE1C, se(0xE1C) | 0xF);
    seW(0x260, 0x7F8FE); seW(0x264, 0xFFEFE);
    seW(0x284, 0x7F8FE); seW(0x288, 0xFFEFE);
    seW(0x254, 0);
    seW(0x7C, 0);
    seW(0x48, (7U << 4) | 1U);
    seW(0x278, (10U << 20) | (12U << 10) | 26U);
    seW(0x614, se(0x614) & ~((1U << 0) | (1U << 30) | (1U << 26) | (1U << 27)));
    seW(0x258, se(0x258) | 1);
    step(16);
    // Identification, DarwinBoot 878-892.
    uint8_t *b = gS.page + kRxOff;
    uint32_t rc = berlinRd(0x10014, 28, 0);
    const uint32_t fwOk = (rc == 0) && blockOk(b, 28);
    st[S_ID] = fwOk | (rc << 1);
    if (!fwOk) return -20;
    rc = berlinRd(0x10070, 2, 0);
    if (rc) return -21;
    const uint32_t icLen = b[0] | (b[1] << 8);
    st[S_ID] |= icLen << 8;
    if (icLen <= 64 || icLen >= 1024) return -22;
    rc = berlinRd(0x10070, icLen, 0);
    if (rc || !blockOk(b, icLen)) return -23;
    uint32_t off = 2 + 16 + 10 + 4;
    for (unsigned j = 0; j < 5 && off < icLen; ++j) off += 1 + 2 * b[off];
    if (off + 48 > icLen) return -24;
    gS.tda = b[off + 44] | (b[off + 45] << 8) | (b[off + 46] << 16) | (static_cast<uint32_t>(b[off + 47]) << 24);
    st[S_TDA] = gS.tda;
    if (gS.tda == 0 || gS.tda >= 0x100000) return -25;
    return 0;
}

gt_state gState;
gt_event gEv;

void keepBad(unsigned which, const uint8_t *d) {
    static bool kept[2];
    if (kept[which]) return;
    kept[which] = true;
    for (unsigned k = 0; k < 26; ++k) native_gt9916_bad[which][k] = d[k];
}

constexpr uint32_t kReOff = 512;   // re-read lands at page + kRxOff + 512, clear of the 170-byte frame buffer

// Bad data checksum: before the ack, read the whole frame again in ONE transaction and compare (Fable plan, item 6.3).
//   header (first 8) changed      -> firmware rewrote the buffer: torn read between the two transfers is possible
//   header same, tail changed, ok -> transfer problem (GENI early stop / DMA)
//   byte-identical, still bad     -> parser/layout error
void keepBadFull(const uint8_t *d, unsigned need, unsigned n, bool reread) {
    static unsigned kept;
    native_gt9916_badn[n > 10 ? 11 : n] = native_gt9916_badn[n > 10 ? 11 : n] + 1;
    const unsigned frameEarly = gEarlyMask & 0xf;
    if (frameEarly & 3) dg[D_FIRST_EARLY] = dg[D_FIRST_EARLY] + 1;
    if (frameEarly & 0xc) dg[D_SECOND_EARLY] = dg[D_SECOND_EARLY] + 1;
    if (need > GT_EVENT_MAX_LEN) need = GT_EVENT_MAX_LEN;
    uint32_t rc = 0xEE;
    if (reread) {dg[D_RR] = dg[D_RR] + 1; rc = berlinRd(gS.tda, need, kReOff);}
    const uint8_t *r = gS.page + kRxOff + kReOff;
    bool hdrChg = false, tailChg = false, a5 = false;
    if (rc) {if (reread) dg[D_RR_XERR] = dg[D_RR_XERR] + 1;}
    else {
        for (unsigned k = 0; k < need; ++k) {
            if (r[k] != d[k]) {if (k < GT_HDR_LEN) hdrChg = true; else tailChg = true;}
            if (k >= GT_FIRST_READ_LEN && d[k] == 0xA5) a5 = true;
        }
        if (a5) dg[D_RR_A5] = dg[D_RR_A5] + 1;
        const bool ok = gt_checksum_valid(r, GT_HDR_LEN) && n && (r[2] & 0xf) == n &&
                        gt_checksum_valid(r + GT_HDR_LEN, n * GT_REC_LEN + GT_CSUM_LEN);
        if (hdrChg) dg[D_RR_HDR_CHG] = dg[D_RR_HDR_CHG] + 1;
        else if (tailChg) {if (ok) dg[D_RR_TAIL_CHG_OK] = dg[D_RR_TAIL_CHG_OK] + 1; else dg[D_RR_TAIL_CHG_BAD] = dg[D_RR_TAIL_CHG_BAD] + 1;}
        else dg[D_RR_SAME] = dg[D_RR_SAME] + 1;
    }
    if (kept >= 8) return;
    const unsigned len = need > 76 ? 76 : need;
    for (unsigned k = 0; k < len; ++k) {native_gt9916_badraw[kept][k] = d[k]; native_gt9916_reraw[kept][k] = rc ? 0xEE : r[k];}
    native_gt9916_badlen[kept] = need | (n << 8) | (frameEarly << 12) | ((st[S_INTLOW] & 0xffff) << 16);
    ++kept;
}

// INT high: every 16th poll, read without ack or publish, and score the frame with both count bytes (attribution 2x2).
void peek() {
    uint8_t *b = gS.page + kRxOff + kReOff;
    dg[D_PEEK] = dg[D_PEEK] + 1;
    if (berlinRd(gS.tda, GT_FIRST_READ_LEN, kReOff)) {dg[D_PEEK_XERR] = dg[D_PEEK_XERR] + 1; return;}
    if (b[0] == 0) return;
    dg[D_PEEK_NZ] = dg[D_PEEK_NZ] + 1;
    if (!gt_checksum_valid(b, GT_HDR_LEN)) return;
    dg[D_PEEK_HOK] = dg[D_PEEK_HOK] + 1;
    if (!(b[0] & GT_STATUS_TOUCH)) return;
    dg[D_PEEK_TOUCH] = dg[D_PEEK_TOUCH] + 1;
    const unsigned n2 = b[2] & 0xf, n1 = b[1] & 0xf, nm = n1 > n2 ? n1 : n2;
    if (nm > GT_MAX_TOUCH) return;
    if (nm > 1 && berlinRd(gS.tda, static_cast<uint32_t>(gt_event_len(nm)), kReOff)) {dg[D_PEEK_XERR] = dg[D_PEEK_XERR] + 1; return;}
    if (n2 && n2 <= GT_MAX_TOUCH && gt_checksum_valid(b + GT_HDR_LEN, n2 * GT_REC_LEN + GT_CSUM_LEN)) dg[D_PEEK_OK2] = dg[D_PEEK_OK2] + 1;
    if (n1 && gt_checksum_valid(b + GT_HDR_LEN, n1 * GT_REC_LEN + GT_CSUM_LEN)) dg[D_PEEK_OK1] = dg[D_PEEK_OK1] + 1;
}

void publishState() {
    int32_t xs[GT_MAX_TOUCH], ys[GT_MAX_TOUCH], ids[GT_MAX_TOUCH];
    const unsigned n = gt_state_snapshot(&gState, xs, ys, ids, GT_MAX_TOUCH);
    int ix[GT_MAX_TOUCH], iy[GT_MAX_TOUCH], ii[GT_MAX_TOUCH];
    for (unsigned i = 0; i < n; ++i) {ix[i] = xs[i]; iy[i] = ys[i]; ii[i] = ids[i];}
    native_touch_publish_mapped(n, ii, ix, iy);
    st[S_PUB] = st[S_PUB] + 1;
    if (n > st[S_MAXHELD]) st[S_MAXHELD] = n;
}

void loop(unsigned pollMs, unsigned ackIdle, unsigned peekEvery) {
    step(20);
    gt_state_init(&gState, GT_POLICY_LINUX);
    dg[D_XMIN] = 0xFFFF; dg[D_YMIN] = 0xFFFF;
    uint8_t *b = gS.page + kRxOff;
    unsigned run = 0, peekTick = 0, k = 2;   // k: records to pre-read, starts at Linux's 2
    constexpr unsigned kTries = 3;
    for (;;) {
        st[S_POLLS] = st[S_POLLS] + 1;
        if (intLevel()) {
            if (peekEvery && ++peekTick >= peekEvery) {peekTick = 0; peek();}
            IOSleep(pollMs);
            continue;
        }
        gEarlyMask = 0;
        st[S_INTLOW] = st[S_INTLOW] + 1;
        // gt3 (gt2 data, 2026-11-10): the firmware rewrites the frame buffer without waiting for the ack (header byte 1 is a
        // frame counter that moved on every re-read), so the old two-transfer read joined two different frames: all 95 bad
        // frames were n=4, each one's stored checksum matched the next frame's records. Read the whole frame in one
        // transaction, sized from the previous frame's count, and on a bad data checksum re-read up to kTries times before
        // the ack (frames are full snapshots, so the newest good one replaces the torn one).
        const unsigned firstLen = static_cast<unsigned>(gt_event_len(k));
        uint32_t rc = berlinRd(gS.tda, firstLen, 0);
        if (rc) {
            st[S_XERR] = st[S_XERR] + 1;
            if (++run >= 16) {st[S_BACKOFF] = st[S_BACKOFF] + 1; run = 0; IOSleep(500);} else IOSleep(2);
            continue;
        }
        run = 0;
        gt_result r = gt_event_decode(b, firstLen, &gEv);
        if (r == GT_NEED_MORE) dg[D_BIG] = dg[D_BIG] + 1;
        bool retried = false;
        bool hretried = false;
        for (unsigned t = 0; (r == GT_NEED_MORE || r == GT_E_DATA_CSUM || r == GT_E_HDR_CSUM) && t < kTries; ++t) {
            if (r == GT_E_HDR_CSUM) {dg[D_HRETRY] = dg[D_HRETRY] + 1; hretried = true;}
            if (r == GT_E_DATA_CSUM) {
                if (!retried) keepBadFull(b, static_cast<unsigned>(gEv.need_len), gEv.n, false);
                dg[D_RETRY] = dg[D_RETRY] + 1; retried = true;
            }
            const unsigned need = r == GT_E_HDR_CSUM ? firstLen
                                : static_cast<unsigned>(gEv.need_len > GT_EVENT_MAX_LEN ? GT_EVENT_MAX_LEN : gEv.need_len);
            rc = berlinRd(gS.tda, need, 0);
            if (rc) {st[S_XERR] = st[S_XERR] + 1; r = GT_E_TRUNC; break;}
            r = gt_event_decode(b, need, &gEv);
        }
        if (retried) {if (r == GT_OK) dg[D_RETRY_OK] = dg[D_RETRY_OK] + 1; else dg[D_RETRY_FAIL] = dg[D_RETRY_FAIL] + 1;}
        if (hretried && r == GT_OK) dg[D_HRETRY_OK] = dg[D_HRETRY_OK] + 1;
        if (r == GT_OK && gEv.touch) {
            k = gEv.n < 2 ? 2 : gEv.n;
            if (k > dg[D_MAXK]) dg[D_MAXK] = k;
        }
        bool ack = gEv.ack;
        if (r != GT_IDLE && r != GT_E_HDR_CSUM && r != GT_E_TRUNC && gEv.touch) {
            if ((gEv.hdr_byte1 & 0xf) == (gEv.request_type & 0xf)) dg[D_N_EQ] = dg[D_N_EQ] + 1; else dg[D_N_NE] = dg[D_N_NE] + 1;
        }
        switch (r) {
        case GT_IDLE: st[S_IDLE] = st[S_IDLE] + 1; ack = ackIdle != 0; break;
        case GT_E_HDR_CSUM: st[S_EVENTS] = st[S_EVENTS] + 1; st[S_BADH] = st[S_BADH] + 1; keepBad(0, b); break;
        case GT_E_DATA_CSUM: st[S_EVENTS] = st[S_EVENTS] + 1; st[S_BADD] = st[S_BADD] + 1; keepBad(1, b);
            if (!retried) keepBadFull(b, static_cast<unsigned>(gEv.need_len), gEv.n, false);
            break;
        case GT_E_COUNT: st[S_EVENTS] = st[S_EVENTS] + 1; st[S_BADN] = st[S_BADN] + 1; keepBad(0, b); break;
        case GT_E_TRUNC: dg[D_TRUNC] = dg[D_TRUNC] + 1; ack = true; IOSleep(2); break;   // Linux: remaining-contacts read fails, still out_clear
        default: st[S_EVENTS] = st[S_EVENTS] + 1; break;
        }
        if (r == GT_OK && gEv.touch) {
            native_gt9916_hist[gEv.n > 10 ? 11 : gEv.n] = native_gt9916_hist[gEv.n > 10 ? 11 : gEv.n] + 1;
            for (unsigned k = 0; k < gEv.n && k < GT_MAX_TOUCH; ++k) {
                if (gEv.rec[k].event_id != 0) continue;
                if (gEv.rec[k].id < 32) st[S_IDMASK] = st[S_IDMASK] | (1u << gEv.rec[k].id);
                st[S_LASTXY] = (static_cast<uint32_t>(gEv.rec[k].x) << 16) | gEv.rec[k].y;
                if (gEv.rec[k].x < dg[D_XMIN]) dg[D_XMIN] = gEv.rec[k].x;
                if (gEv.rec[k].x > dg[D_XMAX]) dg[D_XMAX] = gEv.rec[k].x;
                if (gEv.rec[k].y < dg[D_YMIN]) dg[D_YMIN] = gEv.rec[k].y;
                if (gEv.rec[k].y > dg[D_YMAX]) dg[D_YMAX] = gEv.rec[k].y;
            }
            if (gt_state_apply(&gState, &gEv, r)) {st[S_FRAMES] = st[S_FRAMES] + 1; publishState();}
            else st[S_KEPT] = st[S_KEPT] + 1;
        }
        if (ack) {
            if (berlinAck() == 0) st[S_ACKS] = st[S_ACKS] + 1; else st[S_XERR] = st[S_XERR] + 1;
            IODelay(300);   // DarwinBoot 736: let INT deassert
        }
    }
}

void touchThread(void *arg, wait_result_t) {
    const unsigned stage = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    unsigned pollMs = 1, ackIdle = 1, smmuWrite = 0, peekEvery = 0;
    PE_parse_boot_argn("gt9916-poll-ms", &pollMs, sizeof pollMs);
    PE_parse_boot_argn("gt9916-ack-idle", &ackIdle, sizeof ackIdle);
    PE_parse_boot_argn("gt9916-smmu-write", &smmuWrite, sizeof smmuWrite);
    PE_parse_boot_argn("gt9916-peek", &peekEvery, sizeof peekEvery);   // 0 = off
    if (pollMs < 1) pollMs = 1;
    if (pollMs > 50) pollMs = 50;
    const int rc = checks(smmuWrite);
    if (rc) {fail(st[S_STEP], rc); return;}
    step(19);
    if (stage >= 2) loop(pollMs, ackIdle, peekEvery);
}
}  // namespace

extern "C" int gt9916_touch_start(unsigned stage) {
    static bool started;
    if (started) return 0;
    started = true;
    if (stage > 2) stage = 2;
    st[S_ARG] = stage;
    step(1);
    thread_t thread = nullptr;
    if (kernel_thread_start(touchThread, reinterpret_cast<void *>(uintptr_t(stage)), &thread) != KERN_SUCCESS) {fail(1, -12); return -12;}
    thread_deallocate(thread);
    return 0;
}
