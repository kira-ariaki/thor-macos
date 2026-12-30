// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor gamepad MCU on QUP2 SE7 UART (boot argument thor-pad, default 0: thor_pad_probe returns before anything).
// docs/thor-input-next-plan.md section 1; approval the device owner 2026-12-16 Q1 (TLMM 99/12 power, SE7 clock votes and 115200, the two Armada
// init frames). Pure logic, the store allow-list, the parser, decode, HID report and the rows: ThorPad.h (host-tested by ThorPadTests.cpp).
// One kernel thread from uptime 25 s (after thor-tlmm-dump A and the thor-input survey at 20 s):
//   Map   one 4 KiB uncached page per window (ThorPad.h thor_pad_win_phys): TLMM 12/74/75/99, GCC 0x152000 (votes), GCC 0x11e000 (S7
//         CBCR and RCG), SE7 0x89c000 read-write; GCC 0x123000 (QUP2 wrapper CBCRs) read-only. Nothing else is mapped.
//   Power TLMM 74/75 CTL 0x3 (GPIO input, pull-up), 99 IO 2 then CTL 0x201, 10 ms, 12 IO 2 then CTL 0x201 (msm_gpio_direction_output
//         order; the Linux values), 100 ms (rsinput's wait after enable).
//   Line  TLMM 75 IO bit 0 sampled before the mux (reads): 10 windows of 5 ms, 100 ms apart, and one 50 ms window; low samples and
//         bursts (a low after >= 500 us high). Answers "does the MCU send before any command" without the UART.
//   Clock vote 0x52010 |= bit 17 S7, bit 2 m_ahb, bit 1 s_ahb (read-modify-write; the Linux set minus SE6's bit 10), poll S7 and s_ahb
//         CLK_OFF clear (<= 1 ms). Then, DFSR bit 0 read 0 (DFS off, never written), the S7 RCG M 0x180, N 0xc476, D 0xc2f6, CFG 0x2601,
//         CMD UPDATE, poll UPDATE clear (<= 1 ms): 7372800 Hz, the Linux readback and the S9U kit's 115200 case. (The plan's order is
//         RCG first; the vote comes first here, as the S9U Bluetooth probe does on SE6, so the RCG update runs with its branch on.)
//   SE7   Only when FW_REVISION says UART (protocol 2), GENI_STATUS is idle and IF_DISABLE bit 0 (FIFO interface off) is clear: the
//         ThorPad.h thor_pad_se_cfg stores (Linux readback values, DMA_MODE 0 = FIFO, polled; M/S_IRQ_EN only while SE_IRQ_EN's M and S
//         lines read 0, so nothing can reach the GIC), readback compared; TLMM 74/75 CTL 0xb (qup2_se7, pull-up); S_CMD0 0x08000080
//         (UART_START_READ, RFR open). No GIC attach, no DMA, no SMMU.
//   RX    Every 4 ms: RX_FIFO_STATUS, RX FIFO words, S/M_IRQ_STATUS (error counts, cleared with all-ones); bytes into the rsinput parser
//         (resync on garbage), STATUS frames decoded as rsinput does, COMMOD replies recorded.
//   TX    thor-pad=2/3 only, once, 3 s after RX starts: the version request (10 bytes), 100 ms, Armada's SET_PAR (19 bytes). Each frame:
//         TX_TRANS_LEN, M_CMD0 UART_START_TX, its FIFO words, M_CMD_DONE polled (<= 10 ms), M_IRQ cleared. Byte-exact constants in
//         ThorPad.h; the guard admits no other TX word, length or command.
//   HID   thor-pad=3: a GD Game Pad IOHIDDevice (ThorGamepadHid.cpp, KeyboardCover's pattern) created before the hardware sequence; each
//         decoded STATUS that changes the report goes to it. thor-pad=4: the same, as an Xbox 360 wired controller, plus kern.thor_pad
//         (state) and kern.thor_pad_ctl (face button layout, desktop mode). Its device stores are exactly those of 3.
// Every device store goes through thor_pad_store, which calls thor_pad_guard (ThorPad.h thor_pad_store_ok: exact window, offset and
// value; TX words only for mode >= 2) and stores nothing when it refuses. No SPMI, PMIC, RPMh, ADSP, remoteproc or other SE register.
// No teardown: Linux keeps the MCU powered; the round's watchdog ends the boot.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSMetaClass.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <string.h>
#include <sys/sysctl.h>
#include "ThorPad.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
volatile uint32_t native_thor_pad[THOR_PAD_WORDS];   // TP_* ([thor pad] rows, BootLog.c)
kern_return_t OSKextLoadKextWithIdentifier(const char *);
void thor_gamepad_hid_static_init(void) __asm__("__GLOBAL__sub_I_ThorGamepadHid.cpp");
IOService *thor_gamepad_hid_allocate(void);
IOService *thor_gamepad_xbox_allocate(void);
int thor_gamepad_hid_submit(IOService *, const uint8_t *, uint32_t);
void thor_pad_probe(void);
int thor_pad_output(const uint8_t *bytes, uint32_t length);
bool thor_pad_guard(unsigned w, uint32_t off, uint32_t value, uint32_t ctx);
bool thor_pad_store(unsigned w, uint32_t off, uint32_t value, uint32_t ctx);
}

namespace {
static_assert(TP_WORDS_USED <= THOR_PAD_WORDS, "native_thor_pad layout");
static_assert(THOR_PAD_PIN_EN != 32u && !(THOR_PAD_PIN_TX >= 32u && THOR_PAD_PIN_TX <= 39u) && !(THOR_PAD_PIN_RX >= 32u && THOR_PAD_PIN_RX <= 39u) &&
              !(THOR_PAD_PIN_PWR >= 32u && THOR_PAD_PIN_PWR <= 39u) && !(THOR_PAD_PIN_EN >= 32u && THOR_PAD_PIN_EN <= 39u), "TLMM 32..39 reserved");
constexpr uint32_t kStartMs = 25000;
constexpr uint32_t kPollMs = 4;
volatile uint32_t *const k = native_thor_pad;
unsigned gMode;     // hardware mode 1..3 (thor-pad=4 runs as 3)
bool gXbox;         // thor-pad=4

struct Win {IOMemoryMap *map = nullptr; uintptr_t va = 0; uint64_t phys = 0;};
Win gWin[THOR_PAD_NWIN];
bool mapWindow(unsigned w) {
    if (w >= THOR_PAD_NWIN) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(thor_pad_win_phys[w], 0x1000);
    if (!memory) return false;
    gWin[w].map = memory->map(kIOMapAnywhere | kIOMapInhibitCache | (thor_pad_win_rw(w) ? 0 : kIOMapReadOnly));
    memory->release();
    gWin[w].va = gWin[w].map ? static_cast<uintptr_t>(gWin[w].map->getVirtualAddress()) : 0;
    gWin[w].phys = gWin[w].va ? thor_pad_win_phys[w] : 0;
    return gWin[w].va != 0;
}
inline uint32_t rd(unsigned w, uint32_t off) {
    if (w >= THOR_PAD_NWIN || !gWin[w].va || off > 0xffcu) return ~0u;
    return *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off);
}
uint64_t uptimeUs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000ull;}
uint32_t uptimeMs() {return static_cast<uint32_t>(uptimeUs() / 1000ull);}
inline void bump(unsigned i) {k[i] = k[i] + 1u;}
}  // namespace

// The guard of every device store: the window is mapped read-write at its own page, the offset is word-aligned inside it, and
// (window, offset, value, ctx) is on ThorPad.h's allow-list for this mode; an SE7 TX store must also be the next one of the TX budget
// (thor_pad_tx_take: each init frame's stores once, in order). External and noinline so tools/thor-pad-no-write.py can find the call
// before the one device store.
static struct thor_pad_tx_budget gTxBudget;
extern "C" __attribute__((noinline)) bool thor_pad_guard(unsigned w, uint32_t off, uint32_t value, uint32_t ctx) {
    if (w >= THOR_PAD_NWIN || !thor_pad_win_rw(w) || !gWin[w].va || gWin[w].phys != thor_pad_win_phys[w] || off > 0xffcu || (off & 3u)) return false;
    // The vote word: the value must be the word as it reads now plus THOR_PAD_VOTE_BITS (the caller's ctx is not trusted).
    if (w == THOR_PAD_W_VOTE) ctx = rd(THOR_PAD_W_VOTE, THOR_PAD_VOTE_OFF);
    return thor_pad_store_ok(w, off, value, ctx, gMode) != 0 && thor_pad_tx_take(&gTxBudget, w, off, ctx) != 0;
}
// The only device store in this file.
extern "C" __attribute__((noinline)) bool thor_pad_store(unsigned w, uint32_t off, uint32_t value, uint32_t ctx) {
    if (!thor_pad_guard(w, off, value, ctx)) return false;
    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

namespace {
bool st(unsigned w, uint32_t off, uint32_t value, uint32_t ctx = 0) {
    if (thor_pad_store(w, off, value, ctx)) return true;
    bump(TP_REF);
    k[TP_REF_LAST] = w << 16 | (off & 0xffffu);
    return false;
}
void setFlag(uint32_t f) {k[TP_FLAGS] = k[TP_FLAGS] | f;}
const unsigned kPinWin[THOR_PAD_NPINS] = {THOR_PAD_W_T12, THOR_PAD_W_T74, THOR_PAD_W_T75, THOR_PAD_W_T99};
void pins(unsigned stage) {
    for (unsigned i = 0; i < THOR_PAD_NPINS; ++i) {
        k[TP_PIN + 6 * i + 2 * stage] = rd(kPinWin[i], THOR_PAD_CTL);
        k[TP_PIN + 6 * i + 2 * stage + 1] = rd(kPinWin[i], THOR_PAD_IO);
    }
}

// ---- Line sampling of TLMM 75 before the mux (reads only) ----
void sampleLine() {
    struct thor_pad_burst b;
    unsigned windows = 0;
    uint32_t samples = 0, low = 0, bursts = 0;
    k[TP_G_T] = uptimeMs();
    for (unsigned w = 0; w < 10; ++w) {
        thor_pad_burst_init(&b);
        const uint64_t t0 = uptimeUs();
        for (uint64_t t = t0; t - t0 < 5000; t = uptimeUs()) thor_pad_burst_sample(&b, rd(THOR_PAD_W_T75, THOR_PAD_IO), static_cast<uint32_t>(t - t0));
        samples += b.samples; low += b.low; bursts += b.bursts; windows += b.bursts ? 1u : 0u;
        IOSleep(95);
    }
    k[TP_G_SAMPLES] = samples; k[TP_G_LOW] = low; k[TP_G_BURSTS] = bursts; k[TP_G_WIN_BURST] = windows;
    thor_pad_burst_init(&b);
    const uint64_t t0 = uptimeUs();
    for (uint64_t t = t0; t - t0 < 50000; t = uptimeUs()) thor_pad_burst_sample(&b, rd(THOR_PAD_W_T75, THOR_PAD_IO), static_cast<uint32_t>(t - t0));
    k[TP_G50_SAMPLES] = b.samples; k[TP_G50_LOW] = b.low; k[TP_G50_BURSTS] = b.bursts;
    k[TP_G50_SPAN_US] = b.bursts > 1 ? b.last_us - b.first_us : 0u;
    k[TP_G50_MINGAP_US] = b.bursts > 1 ? b.min_gap_us : 0u;
}

// ---- Clocks ----
int clocks() {
    k[TP_VOTE0] = rd(THOR_PAD_W_VOTE, THOR_PAD_VOTE_OFF);
    k[TP_S7CB0] = rd(THOR_PAD_W_S7, THOR_PAD_S7_CBCR);
    k[TP_SAHB0] = rd(THOR_PAD_W_HALT, THOR_PAD_HALT_SAHB);
    for (unsigned i = 0; i < 6; ++i) k[TP_RCG0 + i] = rd(THOR_PAD_W_S7, THOR_PAD_RCG_CMD + 4u * i);
    const uint32_t vote = rd(THOR_PAD_W_VOTE, THOR_PAD_VOTE_OFF);
    if (!st(THOR_PAD_W_VOTE, THOR_PAD_VOTE_OFF, vote | THOR_PAD_VOTE_BITS, vote)) return -30;
    setFlag(THOR_PAD_F_VOTE);
    k[TP_CB_US] = ~0u;
    const uint64_t t0 = uptimeUs();
    for (unsigned n = 0; n < 1000; ++n) {
        // Only the SE7 branch is waited on. wrap2 s_ahb is hardware-gated: Armada reads 0x80000002 (CLK_OFF set) while SE7 is
        // running (probe2/linux-gamepad-20261216.txt), and T29 timed out at -31 on it with S7 already on (80004000>4000).
        if (!(rd(THOR_PAD_W_S7, THOR_PAD_S7_CBCR) & THOR_PAD_CLK_OFF)) {
            k[TP_CB_US] = static_cast<uint32_t>(uptimeUs() - t0);
            break;
        }
        IODelay(1);
    }
    k[TP_VOTE1] = rd(THOR_PAD_W_VOTE, THOR_PAD_VOTE_OFF);
    k[TP_S7CB1] = rd(THOR_PAD_W_S7, THOR_PAD_S7_CBCR);
    k[TP_SAHB1] = rd(THOR_PAD_W_HALT, THOR_PAD_HALT_SAHB);
    k[TP_MAHB] = rd(THOR_PAD_W_HALT, THOR_PAD_HALT_MAHB);
    k[TP_CORE] = rd(THOR_PAD_W_HALT, THOR_PAD_HALT_CORE);
    k[TP_CORE2X] = rd(THOR_PAD_W_HALT, THOR_PAD_HALT_CORE2X);
    if (k[TP_CB_US] == ~0u) return -31;
    if ((k[TP_MAHB] | k[TP_CORE] | k[TP_CORE2X]) & THOR_PAD_CLK_OFF) return -32;
    setFlag(THOR_PAD_F_CLK);
    // RCG: DFS must be off already (never written here), then M, N, D, CFG, UPDATE.
    if (rd(THOR_PAD_W_S7, THOR_PAD_RCG_DFSR) & 1u) return -33;
    if (!st(THOR_PAD_W_S7, THOR_PAD_RCG_M, THOR_PAD_M_115200) || !st(THOR_PAD_W_S7, THOR_PAD_RCG_N, THOR_PAD_N_115200) ||
        !st(THOR_PAD_W_S7, THOR_PAD_RCG_D, THOR_PAD_D_115200) || !st(THOR_PAD_W_S7, THOR_PAD_RCG_CFG, THOR_PAD_CFG_115200) ||
        !st(THOR_PAD_W_S7, THOR_PAD_RCG_CMD, THOR_PAD_CMD_UPDATE)) return -34;
    k[TP_RCG_US] = ~0u;
    const uint64_t t1 = uptimeUs();
    for (unsigned n = 0; n < 1000; ++n) {
        if (!(rd(THOR_PAD_W_S7, THOR_PAD_RCG_CMD) & THOR_PAD_CMD_UPDATE)) {k[TP_RCG_US] = static_cast<uint32_t>(uptimeUs() - t1); break;}
        IODelay(1);
    }
    for (unsigned i = 0; i < 6; ++i) k[TP_RCG1 + i] = rd(THOR_PAD_W_S7, THOR_PAD_RCG_CMD + 4u * i);
    if (k[TP_RCG_US] == ~0u) return -35;
    if ((k[TP_RCG1 + 1] & 0xffffu) != THOR_PAD_CFG_115200 || (k[TP_RCG1 + 2] & 0xffffu) != THOR_PAD_M_115200 ||
        (k[TP_RCG1 + 3] & 0xffffu) != THOR_PAD_N_115200 || (k[TP_RCG1 + 4] & 0xffffu) != THOR_PAD_D_115200) return -36;
    setFlag(THOR_PAD_F_RCG);
    return 0;
}

// ---- SE7 configuration and the read command ----
int engine() {
    k[TP_FW] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_FWREV);
    k[TP_SFW] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_SFWREV);
    k[TP_ST0] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_STATUS);
    k[TP_IFDIS] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_IFDIS);
    k[TP_HW0] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_HW0);
    k[TP_HW1] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_HW1);
    k[TP_SEIRQ] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_IRQ_EN);
    k[TP_CLKSEL] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_CLKSEL);
    k[TP_DMA0] = rd(THOR_PAD_W_SE7, THOR_PAD_SE_DMA_MODE);
    if (((k[TP_FW] >> 8) & 0xffu) != 2u) return -40;          // no UART protocol in SE7
    setFlag(THOR_PAD_F_FW);
    if (k[TP_ST0] & ((1u << 0) | (1u << 12))) return -41;     // a sequencer is active
    if (k[TP_IFDIS] & 1u) return -42;                         // FIFO interface disabled
    // M/S_IRQ_EN only while SE_IRQ_EN keeps both lines from the GIC (bits 2, 3).
    const bool irqEn = !(k[TP_SEIRQ] & 0xcu);
    uint32_t mis = 0;
    for (unsigned i = 0; i < THOR_PAD_NCFG; ++i) {
        const uint32_t off = thor_pad_se_cfg[i][0], value = thor_pad_se_cfg[i][1];
        if ((off == THOR_PAD_SE_M_IRQ_EN || off == THOR_PAD_SE_S_IRQ_EN) && !irqEn) continue;
        if (!st(THOR_PAD_W_SE7, off, value)) return -43;
        if (off != THOR_PAD_SE_M_CLEAR && off != THOR_PAD_SE_S_CLEAR && rd(THOR_PAD_W_SE7, off) != value) mis |= 1u << i;
    }
    k[TP_RBMIS] = mis | (irqEn ? 0u : 1u << 31);
    setFlag(THOR_PAD_F_CFG);
    return 0;
}
int mux() {
    if (!st(THOR_PAD_W_T74, THOR_PAD_CTL, THOR_PAD_CTL_UART) || !st(THOR_PAD_W_T75, THOR_PAD_CTL, THOR_PAD_CTL_UART)) return -50;
    setFlag(THOR_PAD_F_MUX);
    k[TP_T_MUX] = uptimeMs();
    IOSleep(1);
    pins(2);
    return 0;
}

// ---- RX ----
struct thor_pad_parser gParser;
struct thor_pad_rate gRate;
uint8_t gFrame[THOR_PAD_MAX_FRAME];
uint32_t gLastStatusMs, gTxDone;
int gSeq = -1;
IOService *gHid;
uint8_t gHidLast[THOR_PAD_XBOX_LEN];
bool gHidHave;
static_assert(THOR_PAD_XBOX_LEN >= THOR_PAD_HID_LEN, "gHidLast holds either report");

// ---- thor-pad=4: kern.thor_pad and kern.thor_pad_ctl. Memory only; no path from here to a device store. ----
struct Shared {IOLock *lock; struct thor_pad_state now; uint32_t at, frames, ctl, written; struct thor_pad_gate gate; sysctl_oid oid[2];};
Shared *gShared;
int padSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    struct thor_pad_live out = {};
    Shared *s = gShared;
    IOLockLock(s->lock);
    const uint32_t now = uptimeMs();
    out.magic = THOR_PAD_LIVE_MAGIC; out.frames = s->frames; out.age_ms = s->frames ? now - s->at : ~0u;
    out.ctl = thor_pad_ctl_now(s->ctl, s->written, now);
    out.buttons = s->now.buttons; out.lt = s->now.lt; out.rt = s->now.rt;
    out.lx = s->now.lx; out.ly = s->now.ly; out.rx = s->now.rx; out.ry = s->now.ry;
    IOLockUnlock(s->lock);
    return SYSCTL_OUT(req, &out, sizeof out);
}
int ctlSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    Shared *s = gShared;
    IOLockLock(s->lock);
    int value = static_cast<int>(thor_pad_ctl_now(s->ctl, s->written, uptimeMs()));
    IOLockUnlock(s->lock);
    const int error = sysctl_handle_int(oidp, &value, 0, req);   // may block on user memory: not under the lock
    if (error || !req->newptr) return error;
    if (!thor_pad_ctl_ok(value)) return EINVAL;
    IOLockLock(s->lock);
    s->ctl = static_cast<uint32_t>(value); s->written = uptimeMs();
    IOLockUnlock(s->lock);
    return 0;
}
void sharedCreate() {
    Shared *s = static_cast<Shared *>(IOMallocZero(sizeof(Shared)));
    if (!s) return;
    s->lock = IOLockAlloc();
    if (!s->lock) {IOFree(s, sizeof(Shared)); return;}
    s->ctl = THOR_PAD_CTL_DEFAULT;
    // As ThorTelemetry.cpp: CTLFLAG_OID2 with oid_descr and oid_version (arm64 panics without them).
    for (sysctl_oid &o : s->oid) {o.oid_parent = &sysctl__kern_children; o.oid_number = OID_AUTO; o.oid_version = SYSCTL_OID_VERSION;}
    s->oid[0].oid_kind = static_cast<int>(CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    s->oid[0].oid_name = const_cast<char *>("thor_pad"); s->oid[0].oid_handler = padSysctl; s->oid[0].oid_fmt = const_cast<char *>("S,thor_pad_live");
    s->oid[0].oid_descr = const_cast<char *>("AYN Thor game pad state, struct thor_pad_live (read only)");
    s->oid[1].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED | CTLFLAG_OID2);
    s->oid[1].oid_name = const_cast<char *>("thor_pad_ctl"); s->oid[1].oid_handler = ctlSysctl; s->oid[1].oid_fmt = const_cast<char *>("I");
    s->oid[1].oid_descr = const_cast<char *>("AYN Thor game pad: 1 buttons by position, 2 desktop mode (2 s lease)");
    __atomic_store_n(&gShared, s, __ATOMIC_RELEASE);
    for (sysctl_oid &o : s->oid) sysctl_register_oid(&o);
}

void keep(unsigned base, unsigned nIndex, const uint8_t *f, unsigned len, uint32_t now) {
    const uint32_t n = k[nIndex];
    if (n >= THOR_PAD_KEEP) return;
    volatile uint32_t *e = k + base + 10u * n;
    e[0] = len; e[1] = now;
    for (unsigned i = 0; i < 8u; ++i) {
        uint32_t w = 0;
        for (unsigned b = 0; b < 4u; ++b) if (4u * i + b < len) w |= static_cast<uint32_t>(f[4u * i + b]) << (8u * b);
        e[2 + i] = w;
    }
    k[nIndex] = n + 1u;
}
void axisRange(unsigned i, int v) {
    if (!k[TP_STATUSF] || v < static_cast<int>(k[TP_MIN + i])) k[TP_MIN + i] = static_cast<uint32_t>(v);
    if (!k[TP_STATUSF] || v > static_cast<int>(k[TP_MAX + i])) k[TP_MAX + i] = static_cast<uint32_t>(v);
    k[TP_AX + i] = static_cast<uint32_t>(v);
}
void status(const uint8_t *f, unsigned len, uint32_t now) {
    struct thor_pad_state s;
    if (!thor_pad_decode(f, len, &s)) {bump(TP_SHORT); return;}
    if (gSeq >= 0 && f[4] != static_cast<uint8_t>(gSeq + 1)) bump(TP_SEQ_GAPS);
    gSeq = f[4];
    k[TP_SEQ_LAST] = f[4];
    if (k[TP_STATUSF] && now - gLastStatusMs > k[TP_GAPF_MAX]) k[TP_GAPF_MAX] = now - gLastStatusMs;
    gLastStatusMs = now;
    const int ax[THOR_PAD_NAX] = {s.lt, s.rt, s.lx, s.ly, s.rx, s.ry};
    for (unsigned i = 0; i < THOR_PAD_NAX; ++i) axisRange(i, ax[i]);
    if (k[TP_STATUSF] && s.buttons != (k[TP_BTN] & 0xffffu)) {
        bump(TP_BTN_CHG);
        const uint32_t n = k[TP_EV_N];
        if (n < THOR_PAD_EVENTS) {k[TP_EV + 2 * n] = s.buttons; k[TP_EV + 2 * n + 1] = now; k[TP_EV_N] = n + 1u;}
    }
    k[TP_BTN] = s.buttons;
    k[TP_BTN_EVER] = k[TP_BTN_EVER] | s.buttons;
    bump(TP_STATUSF);
    thor_pad_rate_tick(&gRate, now, 1);
    struct thor_pad_state seen = s;
    unsigned ctl = 0;
    if (Shared *const p = gShared) {
        IOLockLock(p->lock);
        p->now = s; p->at = now; ++p->frames;
        ctl = thor_pad_ctl_now(p->ctl, p->written, now);
        seen = thor_pad_gate_step(&p->gate, ctl, &s);
        IOLockUnlock(p->lock);
    }
    if (gHid) {
        uint8_t r[THOR_PAD_XBOX_LEN];
        const uint32_t n = gXbox ? THOR_PAD_XBOX_LEN : THOR_PAD_HID_LEN;
        if (gXbox) thor_pad_xbox_report(&seen, ctl, r); else thor_pad_hid_report(&s, r);
        if (gHidHave && !memcmp(r, gHidLast, n)) {bump(TP_H_SAME); return;}
        memcpy(gHidLast, r, n);
        gHidHave = true;
        if (thor_gamepad_hid_submit(gHid, r, n) == 0) bump(TP_H_SENT); else bump(TP_H_FAIL);
    }
}
void commod(const uint8_t *f, unsigned len, uint32_t now) {
    keep(TP_CM, TP_CM_N, f, len, now);
    const unsigned plen = static_cast<unsigned>(f[6]) | static_cast<unsigned>(f[7]) << 8;
    const uint8_t sub = plen ? f[8] : 0xffu;
    if (sub == THOR_PAD_SUB_VERSION) {
        bump(TP_VER);
        const unsigned n = plen > 1u ? (plen - 1u < THOR_PAD_VER_BYTES ? plen - 1u : THOR_PAD_VER_BYTES) : 0u;
        for (unsigned i = 0; i < THOR_PAD_VER_BYTES / 4u; ++i) {
            uint32_t w = 0;
            for (unsigned b = 0; b < 4u; ++b) if (4u * i + b < n) w |= static_cast<uint32_t>(f[9u + 4u * i + b]) << (8u * b);
            k[TP_VTXT + i] = w;
        }
        k[TP_VLEN] = n;
    } else if (sub == THOR_PAD_SUB_SETPAR) bump(TP_SETPAR);
    else if (sub == 0x01u) bump(TP_SUB01);
    else bump(TP_SUBX);
}
void frame(const uint8_t *f, unsigned len, uint32_t now) {
    bump(TP_FRAMES);
    if (!k[TP_T_F1]) k[TP_T_F1] = now;
    k[TP_T_FL] = now;
    if (!gTxDone) bump(TP_PRE_FRAMES);
    keep(TP_FR, TP_FR_N, f, len, now);
    if (f[5] == THOR_PAD_CMD_STATUS) status(f, len, now);
    else if (f[5] == THOR_PAD_CMD_COMMOD) {bump(TP_COMMOD); commod(f, len, now);}
    else bump(TP_OTHER);
}
void byte(uint8_t b, uint32_t now) {
    const uint32_t n = k[TP_BYTES];
    if (!n) k[TP_T_BYTE1] = now;
    if (n < THOR_PAD_RAW_BYTES) {
        k[TP_RAW + n / 4u] = k[TP_RAW + n / 4u] | static_cast<uint32_t>(b) << (8u * (n % 4u));
        k[TP_RAW_N] = n + 1u;
    }
    k[TP_BYTES] = n + 1u;
    if (!gTxDone) bump(TP_PRE_BYTES);
    thor_pad_push(&gParser, b);
    for (unsigned len; (len = thor_pad_next(&gParser, gFrame)) != 0;) frame(gFrame, len, now);
    k[TP_CKSUM] = gParser.cksum; k[TP_BADLEN] = gParser.badlen; k[TP_JUNK] = gParser.junk;
}
void rxPoll(uint32_t now) {
    bump(TP_POLLS);
    const uint32_t s = rd(THOR_PAD_W_SE7, THOR_PAD_SE_RX_STATUS);
    uint32_t wc = THOR_PAD_RX_WC(s);
    if (wc > k[TP_WC_MAX]) k[TP_WC_MAX] = wc;
    if (wc > THOR_PAD_RX_FIFO_WORDS) wc = THOR_PAD_RX_FIFO_WORDS;
    for (uint32_t i = 0; i < wc; ++i) {
        const uint32_t w = rd(THOR_PAD_W_SE7, THOR_PAD_SE_RX_FIFO);
        unsigned n = 4;
        if (i + 1u == wc && THOR_PAD_RX_LAST(s)) {
            const unsigned last = THOR_PAD_RX_LASTB(s);
            if (last) {n = last; bump(TP_PARTIAL);}
        }
        bump(TP_WORDS);
        for (unsigned b = 0; b < n; ++b) byte(static_cast<uint8_t>(w >> (8u * b)), now);
    }
    const uint32_t si = rd(THOR_PAD_W_SE7, THOR_PAD_SE_S_IRQ), mi = rd(THOR_PAD_W_SE7, THOR_PAD_SE_M_IRQ);
    k[TP_SIRQ_OR] = k[TP_SIRQ_OR] | si;
    k[TP_MIRQ_OR] = k[TP_MIRQ_OR] | mi;
    if (si & THOR_PAD_S_PARITY) bump(TP_PAR);
    if (si & THOR_PAD_S_FRAMING) bump(TP_FRM);
    if (si & THOR_PAD_S_BREAK) bump(TP_BRK);
    if (si & THOR_PAD_S_WR_ERR) bump(TP_OVR);
    if (si & THOR_PAD_S_RD_ERR) bump(TP_RDERR);
    if (si) st(THOR_PAD_W_SE7, THOR_PAD_SE_S_CLEAR, THOR_PAD_CLEAR_ALL);
    if (mi) st(THOR_PAD_W_SE7, THOR_PAD_SE_M_CLEAR, THOR_PAD_CLEAR_ALL);
    thor_pad_rate_tick(&gRate, now, 0);
    k[TP_SEC_MIN] = gRate.full ? gRate.min : 0u; k[TP_SEC_MAX] = gRate.max; k[TP_SECS] = gRate.full;
}

// ---- TX (thor-pad=2/3): frame f of ThorPad.h's two, once each, in order ----
int send(unsigned f) {
    if (gMode < 2u || f >= THOR_PAD_NTX || (gTxDone & (1u << f)) || (f && !(gTxDone & 1u))) return 8;
    const uint64_t t0 = uptimeUs();
    k[TP_TX_T + f] = uptimeMs();
    if (rd(THOR_PAD_W_SE7, THOR_PAD_SE_STATUS) & 1u) return 9;   // M sequencer busy
    gTxDone |= 1u << f;   // counted as sent from here: never retried
    if (!st(THOR_PAD_W_SE7, THOR_PAD_SE_TX_LEN, thor_pad_tx_len(f), thor_pad_tx_ctx(f, 0)) ||
        !st(THOR_PAD_W_SE7, THOR_PAD_SE_M_CMD, THOR_PAD_START_TX, thor_pad_tx_ctx(f, 0))) return 8;
    for (unsigned i = 0; i < thor_pad_tx_words(f); ++i)
        if (!st(THOR_PAD_W_SE7, THOR_PAD_SE_TX_FIFO, thor_pad_tx_word(f, i), thor_pad_tx_ctx(f, i))) return 8;
    int rc = 1;
    uint32_t mi = 0;
    for (unsigned n = 0; n < 10000; ++n) {
        mi = rd(THOR_PAD_W_SE7, THOR_PAD_SE_M_IRQ);
        if (mi & THOR_PAD_M_DONE) {rc = 0; break;}
        IODelay(1);
    }
    k[TP_TX_MIRQ + f] = mi;
    k[TP_TX_US + f] = static_cast<uint32_t>(uptimeUs() - t0);
    st(THOR_PAD_W_SE7, THOR_PAD_SE_M_CLEAR, THOR_PAD_CLEAR_ALL);
    setFlag(f ? THOR_PAD_F_TX1 : THOR_PAD_F_TX0);
    return rc;
}

// ---- HID (thor-pad=3) ----
}  // namespace
// T56: the class registration, once per boot for both users (thor-pad=3 here, thor-btm=4 in ThorBtm.cpp): 0 registered, else the
// failing step (-1 kext, -2 preModLoad, -3 postModLoad). The first caller registers; a concurrent one waits for its result.
// One byte, as the bool it replaces (gClassRegistered): __DATA does not grow.
static volatile uint8_t gHidClass;   // 0 never, 1 registering, 2 done, 0x80 | step failed
extern "C" int thor_hid_class_register(void) {
    uint8_t zero = 0;
    uint8_t *const c = const_cast<uint8_t *>(&gHidClass);
    if (__atomic_compare_exchange_n(c, &zero, static_cast<uint8_t>(1u), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        int step = 0;
        if (OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily")) step = -1;
        void *handle = step ? nullptr : OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!step && !handle) step = -2;
        if (!step) {thor_gamepad_hid_static_init(); if (OSMetaClass::postModLoad(handle)) step = -3;}
        __atomic_store_n(c, static_cast<uint8_t>(step ? 0x80u | static_cast<unsigned>(-step) : 2u), __ATOMIC_RELEASE);
    }
    for (unsigned i = 0; i < 5000u && __atomic_load_n(c, __ATOMIC_ACQUIRE) == 1u; ++i) IOSleep(1);
    const unsigned v = __atomic_load_n(c, __ATOMIC_ACQUIRE);
    return v == 2u ? 0 : v == 1u ? -4 : -static_cast<int>(v & 0x7fu);
}
namespace {
void hidCreate() {
    k[TP_H_STATE] = 1;
    if (const int rc = thor_hid_class_register()) {k[TP_H_STATE] = static_cast<uint32_t>(rc > -4 ? rc : -3); return;}
    OSDictionary *match = IOService::serviceMatching("IOHIDResource");
    IOService *resource = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    IOService *device = !resource ? nullptr : gXbox ? thor_gamepad_xbox_allocate() : thor_gamepad_hid_allocate();
    bool attached = false, started = false;
    if (device && device->init()) {
        attached = device->attach(resource);
        started = attached && device->start(resource);
    }
    if (!started && device) {
        if (attached) device->detach(resource);
        OSSafeReleaseNULL(device);
    }
    OSSafeReleaseNULL(resource);
    OSSafeReleaseNULL(match);
    if (!device) {k[TP_H_STATE] = static_cast<uint32_t>(-4); return;}
    gHid = device;
    k[TP_H_T] = uptimeMs();
    k[TP_H_STATE] = 2;
    setFlag(THOR_PAD_F_HID);
}

void padThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thor-pad");
    const uint32_t now = uptimeMs();
    if (now < kStartMs) IOSleep(kStartMs - now);
    k[TP_T_MS] = uptimeMs();
    if (gXbox) sharedCreate();
    if (gMode == 3u) hidCreate();
    for (unsigned w = 0; w < THOR_PAD_NWIN; ++w)
        if (!mapWindow(w)) {k[TP_ERR] = 10u + w; k[TP_STATE] = static_cast<uint32_t>(-10); return;}
    setFlag(THOR_PAD_F_MAPPED);
    pins(0);
    // Power: UART pads to pull-up inputs, 3V3 on, 10 ms, enable on, 100 ms.
    if (!st(THOR_PAD_W_T74, THOR_PAD_CTL, THOR_PAD_CTL_GPIO_PU) || !st(THOR_PAD_W_T75, THOR_PAD_CTL, THOR_PAD_CTL_GPIO_PU)) {
        k[TP_STATE] = static_cast<uint32_t>(-20); return;
    }
    setFlag(THOR_PAD_F_PINS_PU);
    if (!st(THOR_PAD_W_T99, THOR_PAD_IO, THOR_PAD_IO_HIGH) || !st(THOR_PAD_W_T99, THOR_PAD_CTL, THOR_PAD_CTL_OUT)) {
        k[TP_STATE] = static_cast<uint32_t>(-21); return;
    }
    setFlag(THOR_PAD_F_POWER);
    k[TP_T_PWR] = uptimeMs();
    IOSleep(10);
    if (!st(THOR_PAD_W_T12, THOR_PAD_IO, THOR_PAD_IO_HIGH) || !st(THOR_PAD_W_T12, THOR_PAD_CTL, THOR_PAD_CTL_OUT)) {
        k[TP_STATE] = static_cast<uint32_t>(-22); return;
    }
    setFlag(THOR_PAD_F_ENABLE);
    IOSleep(100);
    pins(1);
    k[TP_STATE] = 2;
    sampleLine();
    int rc = clocks();
    if (!rc) rc = engine();
    if (!rc) rc = mux();
    if (!rc && !st(THOR_PAD_W_SE7, THOR_PAD_SE_S_CMD, THOR_PAD_START_READ)) rc = -51;
    k[TP_ST1] = gWin[THOR_PAD_W_SE7].va && (k[TP_FLAGS] & THOR_PAD_F_CLK) ? rd(THOR_PAD_W_SE7, THOR_PAD_SE_STATUS) : ~0u;
    if (rc) {k[TP_ERR] = static_cast<uint32_t>(rc); k[TP_STATE] = static_cast<uint32_t>(rc); return;}
    setFlag(THOR_PAD_F_READ);
    thor_pad_parser_init(&gParser);
    thor_pad_rate_init(&gRate);
    const uint32_t rxStart = uptimeMs();
    k[TP_T_RX] = rxStart;
    k[TP_STATE] = 3;
    uint32_t next = rxStart, last = 0, tx1At = 0;
    for (;;) {
        const uint32_t t = uptimeMs();
        if (last && t - last > k[TP_GAP_MAX]) k[TP_GAP_MAX] = t - last;
        last = t;
        rxPoll(t);
        if (gMode >= 2u && !(gTxDone & 1u) && t - rxStart >= THOR_PAD_TX_AFTER_RX_MS) {
            k[TP_TX_RC] = static_cast<uint32_t>(send(0));
            tx1At = uptimeMs() + THOR_PAD_TX_GAP_MS;
        } else if (gMode >= 2u && (gTxDone & 1u) && !(gTxDone & 2u) && static_cast<int32_t>(uptimeMs() - tx1At) >= 0) {
            k[TP_TX_RC + 1] = static_cast<uint32_t>(send(1));
        }
        next += kPollMs;
        const uint32_t after = uptimeMs();
        if (static_cast<int32_t>(next - after) <= 0) next = after + 1u;
        IOSleep(next - after);
    }
}
}  // namespace

// Where rumble ends until its hardware writes are decided (docs/thor-rumble-design.md): counted, nothing is driven.
static void rumble(uint8_t low, uint8_t high) {
    const uint32_t v = static_cast<uint32_t>(low) << 8 | high;
    k[TP_R_LAST] = v; k[TP_R_T] = uptimeMs();
    if (v > k[TP_R_MAX]) k[TP_R_MAX] = v;
    bump(TP_R_N);
}
// An output report of the Xbox pad (ThorGamepadHid.cpp setReport): 1 taken. Without trum=1 always 0, as before.
extern "C" int thor_pad_output(const uint8_t *bytes, uint32_t length) {
    uint8_t low = 0, high = 0;
    if (!k[TP_R_ON]) return 0;
    if (!thor_pad_rumble_of(bytes, length, &low, &high)) {bump(TP_R_BAD); return 0;}
    rumble(low, high);
    return 1;
}

extern "C" void thor_pad_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("thor-pad", &mode, sizeof mode) || mode < 1 || mode > 4 || k[TP_STATE]) return;
    gXbox = mode == 4u;
    gMode = gXbox ? 3u : mode;
    k[TP_MODE] = mode;
    unsigned trum = 0;
    k[TP_R_ON] = gXbox && PE_parse_boot_argn("trum", &trum, sizeof trum) && trum == 1u;
    k[TP_STATE] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(padThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else k[TP_STATE] = static_cast<uint32_t>(-9);
}
