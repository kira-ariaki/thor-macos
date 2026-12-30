// SPDX-License-Identifier: BSD-2-Clause-Patent
// S9U (Galaxy Tab S9 Ultra): the Samsung Book Cover Keyboard (EF-DX900 and the other pogo covers) behind the tablet's STM32 pogo
// controller, as the sheng keyboard cover's HID device (KeyboardCover.cpp). Boot argument s9pogo=1.
//
// Facts from the tablet under Ubuntu (2026-11-13, devicetree, /sys/kernel/debug/gpio, dmesg, an I2C trace of the working driver) and the
// Ubuntu driver agcarbajo/ubuntu-galaxy-tab-s9-ultra kernel/drivers/samsung_stm32_pogo.c:
//   STM32 at 0x2a on QUP2 SE7 (i2c@89c000, gpio72/106 function 2, pull-up, 100 kHz); MAX77816 booster at 0x18 on the I2C hub SE4
//   (i2c@990000, gpio4/5 function 1, pull-up, 400 kHz). Pins (tlmm): VDDO enable gpio10 (high on), BOOT0 gpio12 (low = main flash),
//   NRST gpio13 (active low), connected gpio62 (high while a cover is on the pogo pins), data-ready gpio75 (active low).
//   Clocks (gcc-sm8550.c): 0x52010 bit 0 wrap2 core, 1 S AHB, 2 M AHB, 3 core 2x, 17 SE7; 0x52008 bit 7 hub S AHB, 8 hub core, 14 hub SE4.
// One kernel thread, polled (no interrupt is attached): every 4 ms while a cover is attached it samples data-ready and reads one event;
// otherwise it samples the connection line every 50 ms. The order is the Ubuntu driver's:
//   start: BOOT0 low, NRST pulsed 3 ms, 150 ms (the STM32 stays silent without it)
//   connect: VDDO on, booster CONFIG2 0x70 then CONFIG1 0x8e, 50 ms, then events
//   event: write {3, 0, 1}, read the 3-byte header {le16 total, type}; total <= 3 is the attach event carrying the model, then VERSION
//          and the application handshake (GET_MODE, 200 ms, CRC, touch VERSION, touch CRC, touch RESOLUTION); else total - 3 payload bytes
//   disconnect: VDDO off at once (the STM32 repeats its connection pulses until VDDO drops), keys released
//   three failed reads while connected: NRST pulsed 3 ms, 10 ms, the model forgotten
// Pogo.c turns the packets into the HID device's keyboard, consumer and touchpad reports.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/c++/OSMetaClass.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
extern "C" {
#include "TouchBoard.h"
#include "Pogo.h"
}

extern kmod_info_t g_kernel_kmod_info;
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern "C" void sheng_keyboard_cover_static_init(void) __asm__("__GLOBAL__sub_I_KeyboardCover.cpp");
extern "C" IOService *sheng_keyboard_cover_allocate(void);
extern "C" void sheng_keyboard_cover_input(IOService *, const uint8_t *, uint32_t);
extern "C" bool sm8550_gcc_update32(volatile uint32_t *, uint32_t, uint32_t) __attribute__((weak_import));

// [0] stage (1 pins, 2 clocks, 3 buses, 4 started, 5 waiting for a cover, 6 powered, 7 identified, 8 initialized; negative: the step
// that failed), [1] its detail, [2] SE7 protocol << 24 | clock config, [3] hub SE4 the same, [4] model, [5] application version (bytes
// 0..3, first in bits 7:0), [6] connects | disconnects << 16, [7] events read, [8] key events | keyboard reports << 16,
// [9] touchpad frames | malformed << 16, [10] I2C failures | last code << 16 (bus << 12 | code: 1 timeout, 2 NACK, 3 short), [11] lid closed | hall
// events << 8, [12] HID devices started | failed << 8 | consumer reports << 16, [13] mode | init result << 8, [14] touch X << 16 | Y,
// [15] pins at the last change: connected | data-ready << 1 | NRST << 2 | VDDO << 3 | BOOT0 << 4, [16] resets, [17] polls (low 31 bits)
extern "C" {volatile int32_t s9u_pogo_stats[18];}
// mac25 (s9tap=<uptime s>): scripted touches for the System Settings freeze of mac24b. From that uptime a thread opens System Settings
// from the Dock and taps and drags in its window the way the device owner did by hand, through the GT9916 publication path. Coordinates are those
// of the 1480x924 diag screenshot (half the panel) in the digitizer's HID units (30480 x 20320 over 2960 x 1848 px, gt9916_evt.c
// gt_map_hid). B4b19 (fi1): the four drags (steps 6, 7, 10, 11) are windows 1..4 of the [s9u fi] frame-interval report (fi1-core).
// s9u_tap_stats: [0] the step started (14 = all done, -1 = no thread), [1] frames published, [2..15] uptime ms when step
// 0..13 started. From 60 s before the first touch a second thread runs the process stack capture (BootProcessProbe.c, which traces
// WindowServer and System Settings when s9tap is set) every 2 s, without the boot-ui-trace argument the boot arguments have no room for.
extern "C" {volatile int32_t s9u_tap_stats[16];}
extern "C" {   // remote3: the processes' kind 2 notes (NativeAdrenoPublish.cpp), for kern.s9u_sw
extern volatile uint32_t *native_adreno_pipe_log __attribute__((weak_import));
extern volatile uint32_t native_adreno_pipe_count __attribute__((weak_import));
}
// ==== S9U-FI1 core begin ====
// fi1 (s9tap): the interval between the frames the display driver accepts (on macOS every frame is one validated swap that takes the
// copy path), kept only inside the four scripted window drags, so that a round without gpu-trace or diag still reports the drags' frame
// pacing. The driver calls s9u_fi_frame() once per accepted swap (LegacyDisplayProbe.cpp native_legacy_swap_validation_observed).
// Outside a window that is two loads; inside one it is an exchange, a clock read and a division. No lock and no allocation on the
// frame path: the state is allocated once when the tap thread starts, the frame path is its only writer (a busy flag drops a frame
// validated on a second CPU at the same moment and counts it in col), and the tap thread writes only open and each window's at/until.
// An interval runs from the previous frame of the same window. 100 ms or more is a gap and stays out of the histogram (pipe1's drag runs
// split there); the histogram has 0.5 ms buckets from 0 to 50 ms and bucket 100 for 50..100 ms.
enum {S9uFiWindows = 4, S9uFiBuckets = 100, S9uFiPerRow = 20, S9uFiParts = (S9uFiBuckets + S9uFiPerRow) / S9uFiPerRow,
      S9uFiRows = 5 + S9uFiWindows * S9uFiParts};
struct S9uFiWindow {
    uint32_t frames, intervals, gaps, over, le8, le16;
    uint64_t sumTicks, maxTicks, at, until;
    uint16_t hist[S9uFiBuckets + 1];
};
struct S9uFi {
    uint64_t tpb, t8, t16, tgap;   // ticks per 0.5 ms bucket, in 8.333 ms, 16.7 ms and 100 ms
    uint64_t last;
    uint32_t open, cur, busy, col, seq;
    S9uFiWindow w[S9uFiWindows];
};
static inline void s9uFiNote(S9uFi *s, uint64_t now) {
    const uint32_t o = __atomic_load_n(&s->open, __ATOMIC_ACQUIRE);
    const uint32_t k = o & 0xffu;
    if (!k || k > S9uFiWindows) return;
    if (__atomic_exchange_n(&s->busy, 1u, __ATOMIC_ACQUIRE)) {__atomic_fetch_add(&s->col, 1u, __ATOMIC_RELAXED); return;}
    S9uFiWindow *w = &s->w[k - 1];
    if (o != s->cur) {s->cur = o; s->last = 0;}
    w->frames = w->frames + 1;
    if (s->last && now > s->last) {
        const uint64_t d = now - s->last;
        if (d >= s->tgap) w->gaps = w->gaps + 1;
        else {
            uint64_t b = d / s->tpb;
            if (b >= S9uFiBuckets) {b = S9uFiBuckets; w->over = w->over + 1;}
            w->hist[b] = (uint16_t)(w->hist[b] + 1);
            w->intervals = w->intervals + 1;
            w->sumTicks += d;
            if (d > w->maxTicks) w->maxTicks = d;
            if (d <= s->t8) w->le8 = w->le8 + 1;
            if (d <= s->t16) w->le16 = w->le16 + 1;
        }
    }
    s->last = now;
    __atomic_store_n(&s->busy, 0u, __ATOMIC_RELEASE);
}
// The tap thread: window k (1..4) opens before its drag and closes 300 ms after it.
static inline void s9uFiOpen(S9uFi *s, uint32_t k, uint64_t now) {
    if (!k || k > S9uFiWindows) return;
    s->w[k - 1].at = now;
    s->seq = s->seq + 1;
    __atomic_store_n(&s->open, (s->seq << 8) | k, __ATOMIC_RELEASE);
}
static inline void s9uFiClose(S9uFi *s, uint32_t k, uint64_t now) {
    __atomic_store_n(&s->open, 0u, __ATOMIC_RELEASE);
    if (!k || k > S9uFiWindows) return;
    s->w[k - 1].until = now;
}
static inline uint64_t s9uFiUs(const S9uFi *s, uint64_t ticks) {return s->tpb ? ticks * 500u / s->tpb : 0;}
// The q-th percentile (q in percent) in microseconds: the element pipe1's pct() takes (index q * n / 100, at most n - 1), placed
// inside its 0.5 ms bucket by its rank there (the bucket's c elements at (2j + 1) / 2c of its width); the 50..100 ms bucket spans
// 50 ms to the longest interval.
static inline uint32_t s9uFiPct(const S9uFi *s, const S9uFiWindow *w, uint32_t q) {
    const uint32_t n = w->intervals;
    if (!n) return 0;
    uint32_t idx = (uint32_t)((uint64_t)q * n / 100u);
    if (idx >= n) idx = n - 1;
    uint32_t cum = 0;
    for (uint32_t b = 0; b <= S9uFiBuckets; ++b) {
        const uint32_t c = w->hist[b];
        if (idx < cum + c) {
            const uint64_t lo = (uint64_t)b * 500u;
            const uint64_t hi = b < S9uFiBuckets ? lo + 500u : s9uFiUs(s, w->maxTicks);
            const uint64_t span = hi > lo ? hi - lo : 0;
            return (uint32_t)(lo + span * (2u * (idx - cum) + 1u) / (2u * c));
        }
        cum += c;
    }
    return 0;
}
// Row i of the [s9u fi] report into out (cap bytes); 0 when row i has nothing to say. Row 0: the clock, the open window and collisions.
// Rows 1..4: window k's frames, intervals, gaps, overflow, mean/p10/p50/p90/max (us), intervals at or under 8.333 and 16.7 ms, and
// its open time and length (us since boot). Rows 5 + S9uFiParts (k - 1) + p: window k's non-empty buckets, the p-th group
// of S9uFiPerRow, as bucket:count (bucket b = b/2..b/2 + 0.5 ms; 100 = 50..100 ms). Every row fits 240 bytes (fi1 test).
static inline uint32_t s9uFiRow(const S9uFi *s, uint32_t i, char *out, uint32_t cap) {
    if (!cap) return 0;
    out[0] = 0;
    int n = 0;
    if (i == 0) {
        n = snprintf(out, cap, "[s9u fi] v1 tpb=%llu t8=%llu t16=%llu gap=%llu open=%x col=%u", (unsigned long long)s->tpb,
                     (unsigned long long)s->t8, (unsigned long long)s->t16, (unsigned long long)s->tgap, s->open, s->col);
    } else if (i <= S9uFiWindows) {
        const S9uFiWindow *w = &s->w[i - 1];
        if (!w->at) return 0;   // never opened
        const uint64_t mean = w->intervals ? s9uFiUs(s, w->sumTicks) / w->intervals : 0;
        const uint64_t at = s9uFiUs(s, w->at), len = w->until > w->at ? s9uFiUs(s, w->until - w->at) : 0;
        n = snprintf(out, cap, "[s9u fi] d%u n=%u iv=%u gap=%u ov=%u mean=%llu p10=%u p50=%u p90=%u max=%llu le8=%u le16=%u at=%llu+%llu", i,
                     w->frames, w->intervals, w->gaps, w->over, (unsigned long long)mean, s9uFiPct(s, w, 10), s9uFiPct(s, w, 50),
                     s9uFiPct(s, w, 90), (unsigned long long)s9uFiUs(s, w->maxTicks), w->le8, w->le16, (unsigned long long)at,
                     (unsigned long long)len);
    } else if (i < S9uFiRows) {
        const uint32_t k = (i - 5) / S9uFiParts, part = (i - 5) % S9uFiParts;
        const S9uFiWindow *w = &s->w[k];
        if (!w->at) return 0;
        uint32_t seen = 0, put = 0;
        for (uint32_t b = 0; b <= S9uFiBuckets; ++b) {
            if (!w->hist[b]) continue;
            if (seen++ < part * S9uFiPerRow) continue;
            if (put == S9uFiPerRow) break;
            if (!put) {
                n = snprintf(out, cap, "[s9u fi] h%u.%u", k + 1, part);
                if (n < 0 || (uint32_t)n >= cap) return 0;
            }
            const int m = snprintf(out + n, cap - (uint32_t)n, "%s%u:%u", put ? "," : " ", b, (uint32_t)w->hist[b]);
            if (m < 0 || (uint32_t)(n + m) >= cap) return 0;
            n += m;
            ++put;
        }
        if (!put) return 0;
    }
    return n > 0 && (uint32_t)n < cap ? (uint32_t)n : 0;
}
// ==== S9U-FI1 core end ====
// ==== S9U-FIR core begin ====
// remote2 (kern.s9u_tap): repeat runs of the scripted drags in one boot. Each run counts into its own S9uFi (the fi1 core above, unchanged)
// and keeps the raw frame ticks of its windows; when the run ends its result becomes one immutable text block: a run row, then every fi1
// row of that run's S9uFi with "[s9u fi] " replaced by "[s9u fir] r=<run> " (so the rows never read as the 600 s run's [s9u fi] rows, and a
// reader that puts "[s9u fi] " back parses them with fiparse exactly as ficheck/fi-vs do), then raw rows: per window the frames' intervals
// in us (sorted ticks, consecutive pairs with a later tick, gaps of 100 ms and more included), at most S9uFirPerRaw values a row.
// Run row: [s9u fir] r=<run> run mode=<1 full script | 2 drags only> req=<uptime ms of the request> frames=<touch reports> col=<fi1
// collisions> raw=<raw frames noted> t=<14 step start uptimes ms (index = step), 0 = step not in this mode>.
enum {S9uFirRaw = 512, S9uFirBlock = 6144, S9uFirSteps = 14, S9uFirPerRaw = 24};
enum {S9uFirRefX = 370, S9uFirRefY = 129, S9uFirMaxShift = 200, S9uFirScreenW = 1480, S9uFirScreenH = 924, S9uFirOrgBias = 512};   // wd3
enum {S9uFirOrgNone = 0, S9uFirOrgUsed = 1, S9uFirOrgBad = 2, S9uFirOrgLegacy = 255};   // wd3: run row org= field
struct S9uFirRawRing {
    uint32_t n, pad;
    uint64_t t[S9uFirRaw];
    uint8_t k[S9uFirRaw];
};
// The display driver's frame path, window k open: one claimed slot (lock-free; a frame past the ring is counted in n only).
static inline void s9uFirRawNote(S9uFirRawRing *r, uint32_t k, uint64_t now) {
    const uint32_t i = __atomic_fetch_add(&r->n, 1u, __ATOMIC_RELAXED);
    if (i < S9uFirRaw) {r->t[i] = now; r->k[i] = (uint8_t)k;}
}
static inline uint32_t s9uFirAppend(char *out, uint32_t at, uint32_t cap, const char *row) {
    const uint32_t n = (uint32_t)strlen(row);
    if (at + n + 2 > cap) return at;
    memcpy(out + at, row, n); at += n; out[at++] = '\n'; out[at] = 0;
    return at;
}
// The block of run `run` into out (cap bytes, NUL-terminated); returns its length. Rows that do not fit are left out whole.
static inline uint32_t s9uFirFormatOrg(const S9uFi *s, S9uFirRawRing *raw, uint32_t run, uint32_t mode, const int32_t *steps, uint32_t reqMs,
                                       uint32_t frames, char *out, uint32_t cap, uint32_t org, int32_t ox, int32_t oy) {
    if (!cap) return 0;
    out[0] = 0;
    uint32_t at = 0;
    char row[320];
    const uint32_t got = raw->n < (uint32_t)S9uFirRaw ? raw->n : (uint32_t)S9uFirRaw;
    snprintf(row, sizeof row, "[s9u fir] r=%u run mode=%u req=%u frames=%u col=%u raw=%u t=%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d", run, mode,
             reqMs, frames, s->col, raw->n, steps[0], steps[1], steps[2], steps[3], steps[4], steps[5], steps[6], steps[7], steps[8], steps[9],
             steps[10], steps[11], steps[12], steps[13]);
    if (org != (uint32_t)S9uFirOrgLegacy) {   // wd3
        const size_t l = strlen(row);
        if (mode == 1) snprintf(row + l, sizeof row - l, " org=-");   // bt5: mode 4 carries org= as mode 2
        else if (org == (uint32_t)S9uFirOrgUsed) snprintf(row + l, sizeof row - l, " org=%d,%d", (int)ox, (int)oy);
        else if (org == (uint32_t)S9uFirOrgBad) snprintf(row + l, sizeof row - l, " org=bad%d,%d", (int)ox, (int)oy);
        else snprintf(row + l, sizeof row - l, " org=abs");
    }
    at = s9uFirAppend(out, at, cap, row);
    static const char kTag[] = "[s9u fi] ";
    for (uint32_t i = 0; i < S9uFiRows; ++i) {
        char fi[240];
        if (!s9uFiRow(s, i, fi, sizeof fi) || strncmp(fi, kTag, sizeof kTag - 1)) continue;
        snprintf(row, sizeof row, "[s9u fir] r=%u %s", run, fi + sizeof kTag - 1);
        at = s9uFirAppend(out, at, cap, row);
    }
    // raw: insertion sort by tick (at most S9uFirRaw), then per window the consecutive intervals
    for (uint32_t i = 1; i < got; ++i)
        for (uint32_t j = i; j > 0 && raw->t[j - 1] > raw->t[j]; --j) {
            const uint64_t t = raw->t[j]; raw->t[j] = raw->t[j - 1]; raw->t[j - 1] = t;
            const uint8_t k = raw->k[j]; raw->k[j] = raw->k[j - 1]; raw->k[j - 1] = k;
        }
    for (uint32_t k = 1; k <= S9uFiWindows; ++k) {
        uint64_t last = 0;
        uint32_t put = 0, part = 0, n = 0;
        for (uint32_t i = 0; i < got; ++i) {
            if (raw->k[i] != k) continue;
            if (last && raw->t[i] > last) {   // as s9uFiNote: an interval only when the clock moved
                uint64_t us = s9uFiUs(s, raw->t[i] - last);
                if (us > 9999999u) us = 9999999u;
                if (!put) n = (uint32_t)snprintf(row, sizeof row, "[s9u fir] r=%u raw d%u.%u", run, k, part);
                if (n < sizeof row - 16) n += (uint32_t)snprintf(row + n, sizeof row - n, "%s%llu", put ? "," : " ", (unsigned long long)us);
                if (++put == S9uFirPerRaw) {at = s9uFirAppend(out, at, cap, row); put = 0; ++part;}
            }
            last = raw->t[i];
        }
        if (put) at = s9uFirAppend(out, at, cap, row);
    }
    return at;
}
// remote2's formatter (no org field): the host tests (remote2 run_kernel_test.py, firhost.cpp) call it; the kernel no longer does
__attribute__((unused)) static inline uint32_t s9uFirFormat(const S9uFi *s, S9uFirRawRing *raw, uint32_t run, uint32_t mode, const int32_t *steps,
                                                           uint32_t reqMs, uint32_t frames, char *out, uint32_t cap) {
    return s9uFirFormatOrg(s, raw, run, mode, steps, reqMs, frames, out, cap, S9uFirOrgLegacy, 0, 0);
}
// A kern.s9u_tap value: <start uptime s> * 10 + <mode>; mode 1 the whole script (steps 1..13, about 62 s), 2 the drags (steps 5..11:
// the Energy pane, then the four drags with the two taps between them, about 25 s; System Settings must be open, as after a mode 1 run or
// the 600 s run). Start 0 = at once; at most 3600 s. Returns false for anything else.
static inline bool s9uFirDecode(int value, uint32_t *mode, uint64_t *startMs) {
    if (value <= 0) return false;
    const uint32_t m = (uint32_t)value % 10u, s = (uint32_t)value / 10u;
    if ((m != 1 && m != 2) || s > 3600) return false;
    *mode = m; *startMs = 1000ull * s;
    return true;
}
// wd3: mode 2 at the window. The script's points are for System Settings' window at (370, 129) (mac24b). A request value
// v % 10 == 3 is a mode 2 run at once carrying the window origin the host read just before it (CGWindowListCopyWindowInfo,
// mac-gpu/wd3/round/aba.sh): v / 10 = (x + 512) * 2048 + (y + 512), x and y in -512..1535. The run shifts every touch by
// (x - 370, y - 129), so each run grabs the window where it is now (B4b63: the window lags the finger by 1..13 px a run and from
// run 6 on the drags missed it). The shift is used only when it is within S9uFirMaxShift px each way and every mode 2 point stays
// on the screen; otherwise the run uses the absolute points. The run row ends in org=<x>,<y> (shift used), org=abs (mode 2 without
// an origin), org=bad<x>,<y> (origin refused, absolute points) or org=- (mode 1). The 600 s run never shifts.
// tapScript steps 5..11 in order: tap, drag from/to, drag from/to, tap, tap, drag from/to, drag from/to (host test compares it)
static const int16_t kS9uFirPts2[11][2] = {{437, 465}, {850, 155}, {1000, 255}, {1000, 255}, {850, 155}, {855, 440}, {433, 337},
                                           {850, 155}, {700, 250}, {700, 250}, {850, 155}};
static inline bool s9uFirOrgOk(int32_t x, int32_t y) {
    const int32_t dx = x - S9uFirRefX, dy = y - S9uFirRefY;
    if (dx > S9uFirMaxShift || dx < -S9uFirMaxShift || dy > S9uFirMaxShift || dy < -S9uFirMaxShift) return false;
    for (uint32_t i = 0; i < 11; ++i) {
        const int32_t px = kS9uFirPts2[i][0] + dx, py = kS9uFirPts2[i][1] + dy;
        if (px < 0 || py < 0 || px >= S9uFirScreenW || py >= S9uFirScreenH) return false;
    }
    return true;
}
// bt5: mode 4 (value % 10 == 4, the same origin encoding): no taps, the title bar only. Steps 5..11 keep mode 2's slots and sleeps;
// steps 5, 8 and 9 tap nothing (a 88 ms wait, a tap's length), and the four drags run along the toolbar row (window-relative y 26):
// d1 +150 px, d2 back, d3 -150 px, d4 back. A drag that falls short leaves the next grab a few px off in x, still on the toolbar
// (mode 2's d2/d4 start 100 px lower and need the previous drag to have carried the window all the way; mode 2's taps land on
// sidebar and content rows, which B4b66/67/69 showed open other panes: Apple Account, About). mac-gpu/bt5/NOTES.md.
// The origin check is mode 2's s9uFirOrgOk: mode 4's points (x 700..1000, y 155) lie inside the box of mode 2's (x 433..1000,
// y 155..465), so the same shifts keep them on the screen.
static inline bool s9uFirDecodeOrg(int value, uint32_t *mode, uint64_t *startMs, int32_t *x, int32_t *y, uint32_t *org) {
    if (value <= 0) return false;
    if (value % 10 == 3 || value % 10 == 4) {   // bt5: 4 = mode 4
        const uint32_t v = (uint32_t)value / 10u;
        if (v >= 2048u * 2048u) return false;
        *mode = value % 10 == 4 ? 4u : 2u; *startMs = 0;
        *x = (int32_t)(v / 2048u) - S9uFirOrgBias; *y = (int32_t)(v % 2048u) - S9uFirOrgBias;
        *org = s9uFirOrgOk(*x, *y) ? (uint32_t)S9uFirOrgUsed : (uint32_t)S9uFirOrgBad;
        return true;
    }
    *x = 0; *y = 0; *org = S9uFirOrgNone;
    return s9uFirDecode(value, mode, startMs);
}
static inline uint64_t s9uFirRunMs(uint32_t mode) {return mode == 1 ? 65000 : 28000;}
// Before the 600 s run (at = its start, ms): a request runs only if it ends 2 s before at; its start is max(now, startMs).
static inline bool s9uFirBefore(uint64_t nowMs, uint64_t startMs, uint32_t mode, uint64_t atMs) {
    const uint64_t s = startMs > nowMs ? startMs : nowMs;
    return s + s9uFirRunMs(mode) + 2000 <= atMs;
}
// ==== S9U-FIR core end ====
// ==== S9U-SWQ core begin ====
// remote3 (kern.s9u_sw): the plugin's and the frontend's switch notes as text, read in the running system. The rows are the processes'
// kind 2 notes (NativeAdrenoPublish.cpp native_adreno_pipe_log: 512 rows of 32 words, [0] words used, [1] pid, [2..17] the note), the same
// ring BootLog.c prints its [s9u sw] rows from. Every note with 16 words and word 0 0x53575431 still in the ring, the newest S9uSwMax, oldest
// first, one row each: BootLog's [s9u sw] row text, then " tk=<word 2 bits 24..27>" (free-wakeup: 0 taken by the begin hook, 1 by the
// reporter while idle). Whole rows only, NUL-terminated within cap; returns the length. A reader that laps a writer sees one torn row at worst.
// fps12: sw 3 (the e-prime switch) prints sw=ep and, after tk=, kt=<note words 11..14> as BootLog does.
enum {S9uSwRing = 512, S9uSwRowWords = 32, S9uSwMax = 24, S9uSwBuf = 8192};
static inline uint32_t s9uSwRows(const volatile uint32_t *rows, uint32_t total, char *out, uint32_t cap) {
    uint32_t at = 0;
    if (!cap) return 0;
    out[0] = 0;
    if (!rows || !total) return 0;
    const uint32_t span = total < (uint32_t)S9uSwRing ? total : (uint32_t)S9uSwRing;
    uint32_t all = 0, seen = 0;
    for (uint32_t k = 0; k < span; ++k) {
        const volatile uint32_t *r = rows + ((total - 1 - k) % S9uSwRing) * S9uSwRowWords;
        if (r[0] == 16 && r[2] == 0x53575431u) ++all;
    }
    for (uint32_t k = span; k-- > 0;) {
        const volatile uint32_t *r = rows + ((total - 1 - k) % S9uSwRing) * S9uSwRowWords;
        if (r[0] != 16 || r[2] != 0x53575431u) continue;
        if (all - seen++ > S9uSwMax) continue;
        const uint32_t sw = r[4];
        char row[256];
        const int n = (sw & 0xff) == 3 ?
            snprintf(row, sizeof row, "[s9u sw] v1 seq=%u sw=ep st=%u mode=%u aoff=%u same=%u win=%u-%u margin=%u up=%u gen=%u c=%u/%u/%u/%u pid=%u tk=%u kt=%u/%u/%u/%u",
                     r[3], (sw >> 8) & 0xf, (sw >> 12) & 0xf, (sw >> 16) & 0xf, (sw >> 20) & 0xf, r[5] & 0xffff, r[5] >> 16, r[6], r[7], r[8], r[9],
                     r[10], r[11], r[12], r[1], (sw >> 24) & 0xf, r[13], r[14], r[15], r[16]) :
            snprintf(row, sizeof row, "[s9u sw] v1 seq=%u sw=%s st=%u mode=%u aoff=%u same=%u win=%u-%u margin=%u up=%u gen=%u c=%u/%u/%u/%u pid=%u tk=%u",
                               r[3], (sw & 0xff) == 1 ? "cw" : (sw & 0xff) == 2 ? "fw" : "?", (sw >> 8) & 0xf, (sw >> 12) & 0xf, (sw >> 16) & 0xf,
                               (sw >> 20) & 0xf, r[5] & 0xffff, r[5] >> 16, r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[1], (sw >> 24) & 0xf);
        if (n <= 0 || (uint32_t)n >= sizeof row) continue;
        if (at + (uint32_t)n + 2 > cap) break;
        memcpy(out + at, row, (size_t)n);
        at += (uint32_t)n;
        out[at++] = '\n';
        out[at] = 0;
    }
    return at;
}
// ==== S9U-SWQ core end ====
// fi1 state, allocated when the tap thread starts (null without s9tap: s9u_fi_frame is then one load).
static S9uFi *volatile gFi;
static const char kFi1Mark[] = "[S9U-FI1 v1] frame interval";
// remote2 state: the run in progress counts into gFiR (null until the first repeat run; each run gets a new one, the old ones are never
// freed, so a frame path that loaded an old pointer writes into memory nobody reads again) and its raw ring gFirRaw (set before gFiR).
static S9uFi *volatile gFiR;
static S9uFirRawRing *volatile gFirRaw;
enum {S9uFirMax = 24, S9uFirLog = 4};   // wd3: 24 runs a boot (remote2: 16)
static char *gFirBlocks[S9uFirMax];   // written once, then published by gFirCount (release)
static volatile uint32_t gFirCount;
// LegacyDisplayProbe.cpp, once per swap the display driver accepts.
extern "C" void s9u_fi_frame(void) {
    S9uFi *s = gFi;
    if (s && __atomic_load_n(&s->open, __ATOMIC_RELAXED)) s9uFiNote(s, mach_absolute_time());
    S9uFi *r = __atomic_load_n(&gFiR, __ATOMIC_ACQUIRE);   // remote2: null until a repeat run was requested
    if (!r) return;
    const uint32_t o = __atomic_load_n(&r->open, __ATOMIC_ACQUIRE);
    if (!o) return;
    const uint64_t now = mach_absolute_time();
    s9uFiNote(r, now);
    if (S9uFirRawRing *w = __atomic_load_n(&gFirRaw, __ATOMIC_ACQUIRE)) s9uFirRawNote(w, o & 0xffu, now);
}
// BootLog.c, each round: row i of the [s9u fi] report (0 when there is none).
extern "C" uint32_t s9u_fi_row(uint32_t i, char *out, uint32_t cap) {
    const S9uFi *s = gFi;
    return s ? s9uFiRow(s, i, out, cap) : 0;
}
// BootLog.c, each round (remote2): row i over the newest S9uFirLog run blocks, raw rows left out (they are in kern.s9u_fi and msgbuf);
// 0 past the last row.
extern "C" uint32_t s9u_fir_row(uint32_t i, char *out, uint32_t cap) {
    if (!cap) return 0;
    const uint32_t n = __atomic_load_n(&gFirCount, __ATOMIC_ACQUIRE);
    uint32_t seen = 0;
    for (uint32_t b = n > S9uFirLog ? n - S9uFirLog : 0; b < n; ++b)
        for (const char *line = gFirBlocks[b]; line && *line;) {
            const char *end = strchr(line, '\n');
            const uint32_t len = end ? (uint32_t)(end - line) : (uint32_t)strlen(line);
            bool raw = false;   // " raw d" inside the line (strstr is not an exported kernel symbol)
            for (uint32_t c = 0; c + 6 <= len && !raw; ++c) raw = !memcmp(line + c, " raw d", 6);
            if (!raw && seen++ == i) {
                const uint32_t m = len < cap - 1 ? len : cap - 1;
                memcpy(out, line, m); out[m] = 0;
                return m;
            }
            if (!end) break;
            line = end + 1;
        }
    return 0;
}
extern "C" void native_touch_publish_mapped(unsigned, const int *, const int *, const int *) __attribute__((weak_import));
extern "C" void boot_process_capture(void) __attribute__((weak_import));

namespace {
constexpr uint64_t kGcc = 0x00100000ULL, kTlmm = 0x0f100000ULL, kSe7 = 0x0089c000ULL, kHub4 = 0x00990000ULL, kSeSize = 0x4000;
constexpr uint32_t kVote8 = 0x52008, kVote10 = 0x52010, kGpll0Vote = 0x52018;
constexpr uint32_t kVote10Bits = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 17);
constexpr uint32_t kVote8Bits = (1u << 7) | (1u << 8) | (1u << 14);
// Halt (CBCR) registers of those branches: wrap2 core, S AHB, M AHB, core 2x, SE7; hub S AHB, core, SE4.
constexpr uint32_t kHalts[] = {0x233d4, 0x233d0, 0x233cc, 0x23004, 0x1e88c, 0x23140, 0x23144, 0x17074};
constexpr uint32_t kSe7Rcg = 0x1e898;      // DFS
constexpr uint8_t kStmAddress = 0x2a, kBoosterAddress = 0x18;
constexpr unsigned kHubSda = 4, kHubScl = 5, kVddo = 10, kBoot = 12, kReset = 13, kConnected = 62, kSda = 72, kDataReady = 75, kScl = 106;
// TLMM per pin (pinctrl-sm8550.c): CTL bits 1:0 pull (1 down, 3 up), 5:2 function, 8:6 drive (0 = 2 mA), 9 output enable; IO bit 0 in,
// bit 1 out.
constexpr uint32_t kCtl = 0x0, kIo = 0x4, kIntrCfg = 0x8, kIntrStatus = 0xc;
// GENI (i2c-qcom-geni.c, qcom-geni-se.h).
constexpr uint32_t kFwRevision = 0x68, kIfDisable = 0x64, kGeniStatus = 0x40, kClkCfg = 0x48, kClkSel = 0x7c, kByteGran = 0x254,
                   kDmaMode = 0x258, kTxPack0 = 0x260, kTxPack1 = 0x264, kTxLen = 0x26c, kRxLen = 0x270, kSclCounters = 0x278,
                   kRxPack0 = 0x284, kRxPack1 = 0x288, kCmd0 = 0x600, kCmdCtrl = 0x604, kMStatus = 0x610, kMEnable = 0x614,
                   kMClear = 0x618, kTxFifo = 0x700, kRxFifo = 0x780, kRxFifoStatus = 0x804;
constexpr uint32_t kMDone = 1u << 0, kMCancel = 1u << 4, kMAbort = 1u << 5;
constexpr uint32_t kMErrors = (1u << 1) | (1u << 2) | (1u << 3) | (0x3fu << 9);
constexpr uint32_t kMWanted = kMDone | kMErrors | kMCancel | kMAbort | (1u << 26) | (1u << 27);
constexpr uint32_t kMaxPayload = 100;
// Ubuntu driver constants.
constexpr uint8_t kBoosterConfig1 = 0x02, kBoosterConfig2 = 0x03, kBoosterLimit3p1A = 0x8e, kBoosterOutputEnable = 0x70;
constexpr uint8_t kEventTouchpad = 2, kEventKeys = 3, kEventHall = 4, kHallLidOpen = 2;
constexpr uint8_t kAppMcu = 1, kAppTouchpad = 2, kCmdGetMode = 0x01, kCmdVersion = 0x02, kCmdCrc = 0x03, kCmdAbort = 0x17,
                  kCmdTcVersion = 0x18, kCmdTcCrc = 0x19, kCmdTcResolution = 0x1a, kModeApp = 1, kModeException = 3;
constexpr unsigned kRetries = 3;

struct Region {OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0;};
bool mapRegion(uint64_t phys, uint64_t length, Region &region) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}
uint32_t rd32(uintptr_t base, uint32_t reg) {return *reinterpret_cast<volatile uint32_t *>(base + reg);}
void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
void stage(int step) {s9u_pogo_stats[0] = step;}
bool fail(int step, int32_t detail) {s9u_pogo_stats[1] = detail; s9u_pogo_stats[0] = -step; return false;}
void add(unsigned index, int32_t by) {s9u_pogo_stats[index] = s9u_pogo_stats[index] + by;}

enum Pin {PinHubSda, PinHubScl, PinVddo, PinBoot, PinReset, PinConnected, PinSda, PinDataReady, PinScl, PinCount};
constexpr unsigned kPins[PinCount] = {kHubSda, kHubScl, kVddo, kBoot, kReset, kConnected, kSda, kDataReady, kScl};

struct Bus {Region se; uint8_t id;};
struct Pogo {
    Region gcc0, gcc17, gcc1e, gcc23, gcc52;
    Region pin[PinCount];
    Bus stm, hub;
    bool attached, powered, lid, classRegistered;
    uint8_t model, button;
    uint16_t maxX, maxY;
    uint64_t lowSince;              // ms the connection line has been low, 0 while high
    uint64_t hidRetry;              // ms of the next HID device attempt after a failed one
    IOService *hid;
    pogo_keys keys;
    uint8_t payload[kMaxPayload];
};
Pogo *gPogo;

uint64_t nowMs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}
uintptr_t pin(Pin p) {return gPogo->pin[p].va;}
bool level(Pin p) {return rd32(pin(p), kIo) & 1u;}
void setOutput(Pin p, bool high) {wr32(pin(p), kIo, high ? 2u : 0u);}
void notePins() {
    s9u_pogo_stats[15] = (level(PinConnected) ? 1 : 0) | (level(PinDataReady) ? 2 : 0) | (level(PinReset) ? 4 : 0) |
                         (level(PinVddo) ? 8 : 0) | (level(PinBoot) ? 16 : 0);
}

bool setupPins() {
    for (unsigned i = 0; i < PinCount; ++i)
        if (!mapRegion(kTlmm + tb_tlmm_ctl(kPins[i]), 0x1000, gPogo->pin[i])) return fail(1, (int32_t)kPins[i]);
    // Outputs: the level first, then the direction, so no pin glitches. NRST stays released (high) until the start pulse.
    setOutput(PinReset, true); wr32(pin(PinReset), kCtl, 1u << 9);
    setOutput(PinBoot, false); wr32(pin(PinBoot), kCtl, 1u << 9);
    setOutput(PinVddo, false); wr32(pin(PinVddo), kCtl, 1u << 9);
    // Inputs, no pull, their interrupts off: this driver polls them and no handler owns them.
    // A pin left enabled with its status set would hold the shared TLMM summary interrupt (touch, Bluetooth) up.
    static const Pin inputs[] = {PinConnected, PinDataReady};
    for (Pin i : inputs) {wr32(pin(i), kIntrCfg, rd32(pin(i), kIntrCfg) & ~1u); wr32(pin(i), kIntrStatus, 0); wr32(pin(i), kCtl, 0);}
    wr32(pin(PinSda), kCtl, 3u | 2u << 2); wr32(pin(PinScl), kCtl, 3u | 2u << 2);           // qup2_se7, pull-up
    wr32(pin(PinHubSda), kCtl, 3u | 1u << 2); wr32(pin(PinHubScl), kCtl, 3u | 1u << 2);     // i2chub0_se4, pull-up
    notePins();
    return true;
}

bool vote(Region &region, uint32_t reg, uint32_t bits) {
    volatile uint32_t *word = reinterpret_cast<volatile uint32_t *>(region.va + (reg & 0xfff));
    if (sm8550_gcc_update32) return sm8550_gcc_update32(word, 0, bits);
    wr32(region.va, reg & 0xfff, rd32(region.va, reg & 0xfff) | bits);
    return true;
}
uint32_t halt(uint32_t reg) {
    Pogo *p = gPogo;
    const uintptr_t base = (reg >> 12) == 0x17 ? p->gcc17.va : (reg >> 12) == 0x1e ? p->gcc1e.va : p->gcc23.va;
    return rd32(base, reg & 0xfff);
}

bool setupClocks() {
    Pogo *p = gPogo;
    if (!mapRegion(kGcc, 0x1000, p->gcc0) || !mapRegion(kGcc + 0x17000, 0x1000, p->gcc17) || !mapRegion(kGcc + 0x1e000, 0x1000, p->gcc1e) ||
        !mapRegion(kGcc + 0x23000, 0x1000, p->gcc23) || !mapRegion(kGcc + 0x52000, 0x1000, p->gcc52)) return fail(2, -12);
    if (!vote(p->gcc52, kGpll0Vote, 1u)) return fail(2, -5);
    for (unsigned i = 0; i < 10000 && !(rd32(p->gcc0.va, TB_GCC_GPLL0_MODE) & (1u << 31)); ++i) IODelay(10);
    if (!vote(p->gcc52, kVote10, kVote10Bits) || !vote(p->gcc52, kVote8, kVote8Bits)) return fail(2, -5);
    for (unsigned i = 0; i < 2000; ++i) {
        unsigned off = 0;
        for (unsigned h = 0; h < sizeof kHalts / sizeof *kHalts; ++h) {
            // A hardware-gated branch (HW_CTL, bit 1) reads CLK_OFF while idle (the hub S AHB: 0x80000002 on mac23).
            const uint32_t v = halt(kHalts[h]);
            if ((v & TB_CBCR_CLK_OFF) && !(v & 2u)) off |= 1u << h;
        }
        if (!off) return true;
        if (i == 1999) return fail(2, (int32_t)off);   // never touch an engine without running clocks
        IODelay(10);
    }
    return false;
}

// The engine in FIFO mode at the given speed from 19.2 MHz (i2c-qcom-geni.c geni_i2c_clk_map_19p2mhz: 100 kHz divider 7, high 10,
// low 12, cycle 26; 400 kHz 2, 5, 11, 22). A configuration the boot loader left (clock on, counters set) is kept. rcg: the SE clock's
// DFS RCG, or 0 for a fixed 19.2 MHz source (the hub).
bool setupBus(Bus &bus, uint64_t phys, uint32_t rcg, unsigned khz, unsigned statIndex, int step) {
    if (!mapRegion(phys, kSeSize, bus.se)) return fail(step, -12);
    const uintptr_t se = bus.se.va;
    const uint32_t proto = (rd32(se, kFwRevision) >> 8) & 0xff;
    s9u_pogo_stats[statIndex] = (int32_t)(proto << 24 | (rd32(se, kClkCfg) & 0xffffff));
    if (proto != 3) return fail(step, (int32_t)(0x100 | proto));
    if (rd32(se, kIfDisable) & 1u) return fail(step, 0x200);
    if (rd32(se, kGeniStatus) & 1u) return fail(step, 0x300);
    if (!(rd32(se, kClkCfg) & 1u) || !rd32(se, kSclCounters)) {
        unsigned level = 0;
        if (rcg) {
            level = 0xff;
            const uintptr_t r = gPogo->gcc1e.va + (rcg & 0xfff);
            for (unsigned l = 0; l < TB_DFS_LEVELS && level == 0xff; ++l)
                if (tb_dfs_level_hz(rd32(r, TB_RCG_PERF_CFG(l)), rd32(r, TB_RCG_PERF_M(l)), rd32(r, TB_RCG_PERF_N(l))) == 19200000ULL) level = l;
            if (level == 0xff) return fail(step, 0x400);
        }
        const uint32_t divider = khz == 400 ? 2 : 7;
        const uint32_t counters = khz == 400 ? (5u << 20 | 11u << 10 | 22u) : (10u << 20 | 12u << 10 | 26u);
        wr32(se, 0x28, rd32(se, 0x28) | 0x7fu);             // clock gating controls on
        wr32(se, 0xe30, rd32(se, 0xe30) | 0xfu);            // DMA clock gating controls on
        wr32(se, 0x24, 0x7fu);                              // default output control
        wr32(se, 0x20, 1u);                                 // force default
        wr32(se, 0xe18, 0);                                 // no GSI events
        wr32(se, kClkSel, level);
        wr32(se, kClkCfg, divider << 4 | 1u);
        wr32(se, kSclCounters, counters);
        s9u_pogo_stats[statIndex] = (int32_t)(proto << 24 | 1u << 23 | (rd32(se, kClkCfg) & 0x7fffff));
    }
    wr32(se, kTxPack0, 0x7f8fe); wr32(se, kTxPack1, 0xffefe); wr32(se, kRxPack0, 0x7f8fe); wr32(se, kRxPack1, 0xffefe);
    wr32(se, kByteGran, 0);
    wr32(se, kDmaMode, rd32(se, kDmaMode) & ~1u);
    wr32(se, kMClear, 0xffffffffu);
    wr32(se, kMEnable, rd32(se, kMEnable) | kMWanted);      // status bits latch only when enabled; no interrupt is attached
    return true;
}

// One GENI I2C command, polled: 0 ok, 1 timeout, 2 NACK or bus error, 3 short read. hold: no stop condition after it.
int transfer(Bus &bus, uint8_t address, bool read, uint8_t *bytes, uint32_t length, bool hold) {
    const uintptr_t se = bus.se.va;
    if (!length || length > kMaxPayload + 4) return 9;
    wr32(se, kMClear, 0xffffffffu);
    wr32(se, read ? kRxLen : kTxLen, length);
    wr32(se, kCmd0, (read ? 2u : 1u) << 27 | (uint32_t)address << 9 | (hold ? 4u : 0u));
    if (!read)
        for (uint32_t i = 0; i < length; i += 4) {
            uint32_t w = 0;
            for (uint32_t j = 0; j < 4 && i + j < length; ++j) w |= (uint32_t)bytes[i + j] << (8 * j);
            wr32(se, kTxFifo, w);
        }
    uint32_t got = 0;
    int rc = 1;
    auto drain = [&]() {
        for (uint32_t words = rd32(se, kRxFifoStatus) & 0x1ffffff; words; --words) {
            const uint32_t w = rd32(se, kRxFifo);
            for (uint32_t j = 0; j < 4 && got < length; ++j) bytes[got++] = (uint8_t)(w >> (8 * j));
        }
    };
    // 100 kHz: 9 bits per byte; 20 ms besides.
    const unsigned polls = 2000 + length * 10;
    for (unsigned i = 0; i < polls; ++i) {
        IODelay(10);
        const uint32_t m = rd32(se, kMStatus);
        if (read) drain();
        if (m & kMErrors) {rc = 2; break;}
        if (m & kMDone) {if (read) drain(); rc = read && got < length ? 3 : 0; break;}
    }
    if (rc == 1 || rc == 2) {   // cancel, then abort (i2c-qcom-geni.c geni_i2c_abort_xfer)
        unsigned i;
        wr32(se, kCmdCtrl, 4);
        for (i = 0; i < 1000 && !(rd32(se, kMStatus) & kMCancel); ++i) IODelay(10);
        if (i >= 1000) {wr32(se, kCmdCtrl, 2); for (i = 0; i < 1000 && !(rd32(se, kMStatus) & kMAbort); ++i) IODelay(10);}
        while (rd32(se, kRxFifoStatus) & 0x1ffffff) (void)rd32(se, kRxFifo);
    }
    wr32(se, kMClear, 0xffffffffu);
    if (rc) s9u_pogo_stats[10] = (int32_t)(((uint32_t)s9u_pogo_stats[10] & 0xffff) + 1) | (int32_t)((bus.id << 12 | rc) << 16);
    return rc;
}

bool boosterWrite(uint8_t reg, uint8_t value) {
    for (unsigned t = 0; t < 3; ++t) {    // kbd_i2c_write_ex retries each write three times
        uint8_t b[2] = {reg, value};
        if (!transfer(gPogo->hub, kBoosterAddress, false, b, 2, false)) return true;
    }
    return false;
}
bool send(const uint8_t *bytes, uint32_t length) {
    uint8_t copy[8];
    for (unsigned t = 0; t < kRetries; ++t) {
        memcpy(copy, bytes, length);
        if (!transfer(gPogo->stm, kStmAddress, false, copy, length, false)) return true;
        IODelay(1200);
    }
    return false;
}
void releaseInputs();
bool recv(uint8_t *bytes, uint32_t length) {
    for (unsigned t = 0; t < kRetries; ++t) {
        if (!transfer(gPogo->stm, kStmAddress, true, bytes, length, false)) return true;
        releaseInputs();   // Samsung releases every key on the first failed read
        IOSleep(10);
    }
    return false;
}
bool appRead(uint8_t id, uint8_t reg, uint8_t *data, uint32_t length) {
    const uint8_t header[3] = {4, 0, id};
    uint8_t response[3];
    if (!send(header, 3) || !send(&reg, 1) || !recv(response, 3)) return false;
    if ((uint32_t)(response[0] | response[1] << 8) != length + 3 || response[2] != id) return false;
    return recv(data, length);
}
bool appWrite(uint8_t id, uint8_t reg) {
    const uint8_t header[3] = {4, 0, id};
    return send(header, 3) && send(&reg, 1);
}

// The HID class registers once, after its family (as KeyboardProbe.cpp does; never with keyboard=1 as well).
bool registerClass() {
    Pogo *p = gPogo;
    if (p->classRegistered) return true;
    if (OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily")) return false;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return false;
    sheng_keyboard_cover_static_init();
    if (OSMetaClass::postModLoad(handle)) return false;
    p->classRegistered = true;
    return true;
}
IOService *createHid() {
    if (!registerClass()) return nullptr;
    OSDictionary *match = IOService::serviceMatching("IOHIDResource");
    IOService *resource = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    IOService *device = resource ? sheng_keyboard_cover_allocate() : nullptr;
    bool started = false, attached = false;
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
    return device;
}
void destroyHid() {
    Pogo *p = gPogo;
    if (IOService *hid = p->hid) {
        p->hid = nullptr;
        hid->terminate();
        hid->release();
    }
}

void submit(const uint8_t *report, uint32_t length) {if (gPogo->hid) sheng_keyboard_cover_input(gPogo->hid, report, length);}
void releaseInputs() {
    Pogo *p = gPogo;
    pogo_keys_reset(&p->keys);
    uint8_t k[POGO_KEYBOARD_REPORT], c[POGO_CONSUMER_REPORT], t[POGO_TOUCHPAD_REPORT] = {POGO_TOUCHPAD_ID};
    pogo_keyboard_report(&p->keys, k);
    pogo_consumer_report(&p->keys, c);
    for (unsigned slot = 0; slot < 3; ++slot) t[3 + 6 * slot] = (uint8_t)slot;
    p->button = 0;
    submit(k, sizeof k); submit(c, sizeof c); submit(t, sizeof t);
}

void startApplication(bool reset) {
    setOutput(PinBoot, false);
    setOutput(PinReset, false);
    IODelay(3000);
    setOutput(PinReset, true);
    IOSleep(reset ? 10 : 150);
    notePins();
}

void powerOff() {
    Pogo *p = gPogo;
    if (!p->powered) return;
    setOutput(PinVddo, false);
    p->powered = false;
    notePins();
}
bool powerOn() {
    Pogo *p = gPogo;
    if (p->powered) return true;
    setOutput(PinVddo, true);
    p->powered = true;
    if (!boosterWrite(kBoosterConfig2, kBoosterOutputEnable) || !boosterWrite(kBoosterConfig1, kBoosterLimit3p1A)) {powerOff(); return false;}
    notePins();
    return true;
}

// The application handshake after the attach event (samsung_pogo_initialize_application). 0, or the step that failed.
int initializeApplication() {
    Pogo *p = gPogo;
    uint8_t mode = 0, crc[4], tcVersion[6], tcCrc[2], tcResolution[4];
    if (!appRead(kAppMcu, kCmdGetMode, &mode, 1)) return 1;
    s9u_pogo_stats[13] = mode;
    if (mode != kModeApp && mode != kModeException && !appWrite(kAppMcu, kCmdAbort)) return 2;
    IOSleep(200);
    if (!appRead(kAppMcu, kCmdCrc, crc, 4)) return 3;
    if (!appRead(kAppTouchpad, kCmdTcVersion, tcVersion, 6)) return 4;
    if (p->maxX && ((tcVersion[2] | tcVersion[3] << 8) != 0xff || (tcVersion[4] | tcVersion[5] << 8) != 0)) {
        if (!appRead(kAppTouchpad, kCmdTcCrc, tcCrc, 2) || !appRead(kAppTouchpad, kCmdTcResolution, tcResolution, 4)) return 5;
        s9u_pogo_stats[14] = (int32_t)((uint32_t)(tcResolution[2] | tcResolution[3] << 8) << 16 | (uint32_t)(tcResolution[0] | tcResolution[1] << 8));
    }
    return 0;
}

void identify(uint8_t model) {
    Pogo *p = gPogo;
    p->model = model;
    s9u_pogo_stats[4] = model;
    uint8_t version[4] = {};
    if (!appRead(kAppMcu, kCmdVersion, version, 4)) return;
    s9u_pogo_stats[5] = (int32_t)(version[0] | version[1] << 8 | version[2] << 16 | (uint32_t)version[3] << 24);
    pogo_touchpad_size(model, &p->maxX, &p->maxY);
    stage(7);
    // Ubuntu schedules the handshake 10 ms after VERSION; the HID device (which may wait for IOHIDFamily) comes after it here.
    IOSleep(10);
    const int init = initializeApplication();
    s9u_pogo_stats[13] = (s9u_pogo_stats[13] & 0xff) | init << 8;
    if (!init) stage(8);
    if (!p->hid) {
        p->hid = createHid();
        add(12, p->hid ? 1 : 0x100);
        p->hidRetry = nowMs() + 5000;
    }
}

void handleKeys(const uint8_t *payload, uint32_t length) {
    Pogo *p = gPogo;
    unsigned changed = 0;
    for (uint32_t o = 0; o + 2 <= length; o += 2) {
        const unsigned r = pogo_key_event(&p->keys, (uint16_t)(payload[o] | payload[o + 1] << 8));
        if (!(r & POGO_KEYS_IGNORED)) add(8, 1);
        changed |= r;
    }
    if (changed & POGO_KEYS_KEYBOARD) {
        uint8_t k[POGO_KEYBOARD_REPORT];
        pogo_keyboard_report(&p->keys, k);
        submit(k, sizeof k);
        add(8, 0x10000);
    }
    if (changed & POGO_KEYS_CONSUMER) {
        uint8_t c[POGO_CONSUMER_REPORT];
        pogo_consumer_report(&p->keys, c);
        submit(c, sizeof c);
        add(12, 0x10000);
    }
}

// One event (samsung_pogo_read_event). False when the controller did not answer.
bool readEvent() {
    Pogo *p = gPogo;
    static const uint8_t header[3] = {3, 0, 1};
    uint8_t h[3];
    if (!send(header, 3) || !recv(h, 3)) return false;
    add(7, 1);
    const uint32_t total = h[0] | h[1] << 8;
    if (total <= 3 || total - 3 > kMaxPayload) {
        if (h[2] && h[2] != 0xff) identify(h[2]);   // the attach event carries the model
        return true;
    }
    const uint32_t length = total - 3;
    if (!recv(p->payload, length)) return false;
    switch (h[2]) {
    case kEventTouchpad: {
        uint8_t t[POGO_TOUCHPAD_REPORT];
        if (pogo_touchpad_report(p->payload, length, p->maxX, p->maxY, &p->button, t) < 0) add(9, 0x10000);
        else {submit(t, sizeof t); add(9, 1);}
        break;
    }
    case kEventKeys: handleKeys(p->payload, length); break;
    case kEventHall:
        releaseInputs();
        if (length) {p->lid = p->payload[0] != kHallLidOpen; s9u_pogo_stats[11] = (p->lid ? 1 : 0) | ((s9u_pogo_stats[11] & ~0xff) + 0x100);}
        break;
    default: break;
    }
    return true;
}

void connect() {
    Pogo *p = gPogo;
    if (!powerOn()) return;   // the failed booster write is counted in [10]; retried on the next poll
    IOSleep(50);
    p->attached = true;
    p->model = 0;
    pogo_keys_reset(&p->keys);
    add(6, 1);
    stage(6);
}
void disconnect() {
    Pogo *p = gPogo;
    releaseInputs();
    destroyHid();
    p->attached = false;
    p->model = 0;
    p->lid = false;
    add(6, 0x10000);
    stage(5);
}

void serve() {
    Pogo *p = gPogo;
    unsigned burst = 0, failures = 0;
    for (;;) {
        s9u_pogo_stats[17] = (s9u_pogo_stats[17] + 1) & 0x7fffffff;
        const bool connected = level(PinConnected);
        if (!connected) {
            // VDDO off at once: the STM32 repeats its connection pulses until it drops. The cover counts as gone after 250 ms.
            if (p->powered) {powerOff(); releaseInputs();}
            if (!p->lowSince) p->lowSince = nowMs();
            if (p->attached && nowMs() - p->lowSince >= 250) disconnect();
        } else {
            p->lowSince = 0;
            if (!p->attached) connect();
            else if (!p->powered) powerOn();
        }
        if (p->attached && p->powered && !level(PinDataReady) && burst < 32) {
            if (readEvent()) failures = 0;
            else if (level(PinConnected)) {
                releaseInputs();
                p->model = 0;
                startApplication(true);
                add(16, 1);
                if (++failures >= 5) {IOSleep(1000); failures = 0;}   // a dead bus is not hammered
            }
            ++burst;
            continue;   // drain while data-ready stays asserted, at most 32 events before a pause
        }
        burst = 0;
        // A HID device that could not start (IOHIDFamily not loaded yet) is tried again every 5 s while the cover is identified.
        if (p->attached && p->model && !p->hid && nowMs() >= p->hidRetry) {
            p->hid = createHid();
            add(12, p->hid ? 1 : 0x100);
            p->hidRetry = nowMs() + 5000;
        }
        IOSleep(p->attached ? 4 : 50);
    }
}

void pogoThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9u-pogo");
    stage(1);
    if (!setupPins()) return;
    stage(2);
    if (!setupClocks()) return;
    stage(3);
    gPogo->stm.id = 1; gPogo->hub.id = 2;
    if (!setupBus(gPogo->stm, kSe7, kSe7Rcg, 100, 2, 3) || !setupBus(gPogo->hub, kHub4, 0, 400, 3, 3)) return;
    stage(4);
    startApplication(false);
    stage(5);
    serve();
}
int hidX(int px) {return px * 30480 / 1480;}
int hidY(int py) {return py * 20320 / 924;}
// remote2: 0 while the 600 s run (or no run) is in progress, the repeat run's number (1..) while one is; its touch reports and step times go
// to the run's own counters, so s9u_tap_stats (the [s9tap] row the fi1 windows are checked against) stays the 600 s run's.
uint32_t gTapRun, gFirFrames;
int32_t gTapDx, gTapDy;   // wd3: the repeat run's shift to the window (0 outside a shifted mode 2 run; the tap thread only)
int32_t gFirSteps[S9uFirSteps];
void touchFrame(unsigned count, int px, int py) {
    const int id = 1, x = hidX(px + gTapDx), y = hidY(py + gTapDy);
    native_touch_publish_mapped(count, &id, &x, &y);
    if (gTapRun) gFirFrames = gFirFrames + 1;
    else s9u_tap_stats[1] = s9u_tap_stats[1] + 1;
}
// One finger from (x0, y0) to (x1, y1) in frames+1 reports 8 ms apart, then lifted; a tap is ten reports at one point (80 ms).
void drag(int x0, int y0, int x1, int y1, unsigned frames) {
    for (unsigned f = 0; f <= frames; ++f) {
        touchFrame(1, x0 + (x1 - x0) * (int)f / (int)frames, y0 + (y1 - y0) * (int)f / (int)frames);
        IOSleep(8);
    }
    touchFrame(0, x1, y1);
}
void tap(int x, int y) {drag(x, y, x, y, 10);}
// fi1: window k around a drag, closed 300 ms after the finger lifts.
void fiDrag(uint32_t k, int x0, int y0, int x1, int y1, unsigned frames) {
    S9uFi *s = gTapRun ? gFiR : gFi;
    if (s) s9uFiOpen(s, k, mach_absolute_time());
    drag(x0, y0, x1, y1, frames);
    IOSleep(300);
    if (s) s9uFiClose(s, k, mach_absolute_time());
}
void tapStep(unsigned n) {
    if (gTapRun) {if (n < S9uFirSteps) gFirSteps[n] = (int32_t)nowMs(); return;}
    s9u_tap_stats[0] = (int32_t)n; if (n < 14) s9u_tap_stats[2 + n] = (int32_t)nowMs();
}
// Steps lo..hi of the script (1..13), each with its own sleep, in order: the 600 s run is 1..13, a repeat run 1..13 (mode 1) or 5..11
// (mode 2: the Energy pane as before the first drag of the script, then the four drags with the two taps between them).
void tapScript(unsigned lo, unsigned hi) {
    // mac24b screenshot: Dock gear (1235, 879); System Settings window (370, 129)-(1110, 752), its toolbar (850, 155), sidebar Wi-Fi
    // (433, 337), Bluetooth (445, 369), Network (441, 401), Energy (437, 465), content pane (855, 440).
    for (unsigned n = lo; n <= hi; ++n) {
        tapStep(n);
        switch (n) {
        case 1:  tap(1235, 879);                    IOSleep(15000); break;
        case 2:  tap(433, 337);                     IOSleep(4000); break;
        case 3:  tap(445, 369);                     IOSleep(4000); break;
        case 4:  tap(441, 401);                     IOSleep(4000); break;
        case 5:  tap(437, 465);                     IOSleep(4000); break;
        case 6:  fiDrag(1, 850, 155, 1000, 255, 60);     IOSleep(2700); break;
        case 7:  fiDrag(2, 1000, 255, 850, 155, 60);     IOSleep(2700); break;
        case 8:  tap(855, 440);                     IOSleep(3000); break;
        case 9:  tap(433, 337);                     IOSleep(4000); break;
        case 10: fiDrag(3, 850, 155, 700, 250, 60);      IOSleep(2700); break;
        case 11: fiDrag(4, 700, 250, 850, 155, 60);      IOSleep(2700); break;
        case 12: tap(1235, 879);                    IOSleep(5000); break;
        case 13: tap(445, 369);                     IOSleep(3000); break;
        default: break;
        }
    }
}
// bt5: mode 4, steps 5..11 in mode 2's slots: no taps (88 ms waits), four horizontal title-bar drags (windows 1..4).
void tapDrag4() {
    for (unsigned n = 5; n <= 11; ++n) {
        tapStep(n);
        switch (n) {
        case 5:  IOSleep(88);                       IOSleep(4000); break;
        case 6:  fiDrag(1, 850, 155, 1000, 155, 60);     IOSleep(2700); break;
        case 7:  fiDrag(2, 1000, 155, 850, 155, 60);     IOSleep(2700); break;
        case 8:  IOSleep(88);                       IOSleep(3000); break;
        case 9:  IOSleep(88);                       IOSleep(4000); break;
        case 10: fiDrag(3, 850, 155, 700, 155, 60);      IOSleep(2700); break;
        case 11: fiDrag(4, 700, 155, 850, 155, 60);      IOSleep(2700); break;
        default: break;
        }
    }
}
// remote2 repeat runs (kern.s9u_tap): requests are queued by the sysctl (gTapReq, gTapMode, gTapReqMs under gTapLock) and run by the tap
// thread one at a time: before the 600 s run only when the run ends at least 2 s before it (so the 600 s run starts on time), else after it.
// gTapState: 1 waiting for the 600 s run, 2 the 600 s run, 3 idle after it, 4 a repeat run.
IOLock *gTapLock;
volatile uint32_t gTapReq, gTapDone, gTapState;
uint32_t gTapMode[S9uFirMax], gTapReqMs[S9uFirMax];
uint32_t gTapOrg[S9uFirMax];   // wd3: S9uFirOrgNone / Used / Bad
int32_t gTapOrgX[S9uFirMax], gTapOrgY[S9uFirMax];
uint64_t gTapStartMs[S9uFirMax];
void tapRepeat() {
    const uint32_t r = gTapDone, mode = gTapMode[r];
    while (nowMs() < gTapStartMs[r]) {const uint64_t d = gTapStartMs[r] - nowMs(); IOSleep(d > 1000 ? 1000 : (uint32_t)d);}
    const uint32_t prev = gTapState;
    gTapState = 4;
    S9uFi *s = static_cast<S9uFi *>(IOMallocZero(sizeof(S9uFi)));
    S9uFirRawRing *raw = static_cast<S9uFirRawRing *>(IOMallocZero(sizeof(S9uFirRawRing)));
    char *block = static_cast<char *>(IOMallocZero(S9uFirBlock));
    const S9uFi *base = gFi;
    if (s && raw && block && base) {
        s->tpb = base->tpb; s->t8 = base->t8; s->t16 = base->t16; s->tgap = base->tgap;
        __atomic_store_n(&gFirRaw, raw, __ATOMIC_RELEASE);
        __atomic_store_n(&gFiR, s, __ATOMIC_RELEASE);
        for (unsigned i = 0; i < S9uFirSteps; ++i) gFirSteps[i] = 0;
        gFirFrames = 0;
        IOLog("[s9u fir] r=%u start mode=%u up=%llu\n", r + 1, mode, (unsigned long long)nowMs());
        gTapRun = r + 1;
        const bool shift = (mode == 2 || mode == 4) && gTapOrg[r] == (uint32_t)S9uFirOrgUsed;   // wd3; bt5: mode 4
        gTapDx = shift ? gTapOrgX[r] - S9uFirRefX : 0; gTapDy = shift ? gTapOrgY[r] - S9uFirRefY : 0;
        if (mode == 1) tapScript(1, 13); else if (mode == 4) tapDrag4(); else tapScript(5, 11);   // bt5
        gTapDx = 0; gTapDy = 0;
        gTapRun = 0;
        IOSleep(100);   // a frame path that read an open window just before it closed has finished
        s9uFirFormatOrg(s, raw, r + 1, mode, gFirSteps, gTapReqMs[r], gFirFrames, block, S9uFirBlock, gTapOrg[r], gTapOrgX[r], gTapOrgY[r]);
        gFirBlocks[r] = block;
        __atomic_store_n(&gFirCount, r + 1, __ATOMIC_RELEASE);
        for (const char *line = block; *line;) {   // msgbuf: root reads these with dmesg (kern.s9u_fi has the same block)
            const char *end = strchr(line, '\n');
            const size_t len = end ? (size_t)(end - line) : strlen(line);
            char one[336];
            const size_t m = len < sizeof one - 1 ? len : sizeof one - 1;
            memcpy(one, line, m); one[m] = 0;
            IOLog("%s\n", one);
            if (!end) break;
            line = end + 1;
        }
    } else {
        IOLog("[s9u fir] r=%u failed (no memory or no fi1 clock)\n", r + 1);
        if (s) IOFree(s, sizeof(S9uFi));
        if (raw) IOFree(raw, sizeof(S9uFirRawRing));
        if (block) IOFree(block, S9uFirBlock);
    }
    __atomic_store_n(&gTapDone, r + 1, __ATOMIC_RELEASE);
    gTapState = prev;
}
void tapThread(void *parameter, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9u-tap");
    const uint64_t at = 1000ull * (uintptr_t)parameter;
    gTapState = 1;
    while (nowMs() < at) {
        const uint32_t q = __atomic_load_n(&gTapReq, __ATOMIC_ACQUIRE);
        if (q != gTapDone && s9uFirBefore(nowMs(), gTapStartMs[gTapDone], gTapMode[gTapDone], at)) {tapRepeat(); continue;}
        IOSleep(1000);
    }
    gTapState = 2;
    tapStep(0);
    tapScript(1, 13);
    s9u_tap_stats[0] = 14;
    gTapState = 3;
    if (!gTapLock) return;
    for (;;) {
        IOLockLock(gTapLock);
        while (gTapDone == __atomic_load_n(&gTapReq, __ATOMIC_ACQUIRE)) IOLockSleep(gTapLock, (void *)&gTapReq, THREAD_UNINT);
        IOLockUnlock(gTapLock);
        tapRepeat();
    }
}
// kern.s9u_tap (root writes, anyone reads): writing <start s> * 10 + <mode> (s9uFirDecode) queues a repeat run; runs go in request order.
// wd3: or ((x + 512) * 2048 + (y + 512)) * 10 + 3, a mode 2 run at once at the window origin (x, y) (s9uFirDecodeOrg).
// bt5: ... * 10 + 4, the same for mode 4 (title-bar drags only, no taps).
// Reading answers requests | done << 8 | state << 16. EINVAL for a bad value, EBUSY with 4 runs queued, ENOSPC after S9uFirMax runs.
int tapSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int value = (int)((gTapReq & 0xffu) | (gTapDone & 0xffu) << 8 | (gTapState & 0xffu) << 16);
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    uint32_t mode = 0, org = 0;
    int32_t ox = 0, oy = 0;
    uint64_t startMs = 0;
    if (!s9uFirDecodeOrg(value, &mode, &startMs, &ox, &oy, &org)) return EINVAL;   // wd3: % 10 == 3 carries the window origin
    int rc = 0;
    IOLockLock(gTapLock);
    const uint32_t q = gTapReq;
    if (q >= S9uFirMax) rc = ENOSPC;
    else if (q - gTapDone >= 4) rc = EBUSY;
    else {
        gTapMode[q] = mode; gTapStartMs[q] = startMs; gTapReqMs[q] = (uint32_t)nowMs();
        gTapOrg[q] = org; gTapOrgX[q] = ox; gTapOrgY[q] = oy;   // wd3
        __atomic_store_n(&gTapReq, q + 1, __ATOMIC_RELEASE);
        IOLockWakeup(gTapLock, (void *)&gTapReq, false);
    }
    IOLockUnlock(gTapLock);
    return rc;
}
// kern.s9u_fi (read only): every finished repeat run's block, raw rows included, oldest first, NUL-terminated.
int firSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    const uint32_t n = __atomic_load_n(&gFirCount, __ATOMIC_ACQUIRE);
    int error = 0;
    for (uint32_t i = 0; i < n && !error; ++i) error = SYSCTL_OUT(req, gFirBlocks[i], strlen(gFirBlocks[i]));
    return error ? error : SYSCTL_OUT(req, "", 1);
}
// remote3: kern.s9u_sw (read only): the switch notes as text (s9uSwRows), NUL-terminated.
int swSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char *buf = static_cast<char *>(IOMallocZero(S9uSwBuf));
    if (!buf) return ENOMEM;
    volatile uint32_t *const *slot = &native_adreno_pipe_log;
    const volatile uint32_t *count = &native_adreno_pipe_count;
    const uint32_t total = count ? *count : 0;
    const uint32_t n = s9uSwRows(slot ? *slot : nullptr, total, buf, S9uSwBuf);
    const int error = SYSCTL_OUT(req, buf, n + 1);
    IOFree(buf, S9uSwBuf);
    return error;
}
struct sysctl_oid gTapOid, gFirOid, gSwOid;
void tapRegister() {
    // CTLFLAG_OID2: the structure carries oid_descr and oid_version (VtParavirt.cpp: arm64 panics without it)
    gTapOid.oid_parent = &sysctl__kern_children; gTapOid.oid_number = OID_AUTO;
    gTapOid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gTapOid.oid_name = "s9u_tap"; gTapOid.oid_handler = tapSysctl; gTapOid.oid_fmt = "I";
    gTapOid.oid_descr = "S9U scripted drag run: start s * 10 + mode (1 script, 2 drags; 3 drags, 4 title-bar drags at a window origin)"; gTapOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gTapOid);
    gFirOid.oid_parent = &sysctl__kern_children; gFirOid.oid_number = OID_AUTO;
    gFirOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gFirOid.oid_name = "s9u_fi"; gFirOid.oid_handler = firSysctl; gFirOid.oid_fmt = "A";
    gFirOid.oid_descr = "S9U repeat drag frame intervals"; gFirOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gFirOid);
    gSwOid.oid_parent = &sysctl__kern_children; gSwOid.oid_number = OID_AUTO;   // remote3
    gSwOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gSwOid.oid_name = "s9u_sw"; gSwOid.oid_handler = swSysctl; gSwOid.oid_fmt = "A";
    gSwOid.oid_descr = "S9U plugin switch reloads (newest 24)"; gSwOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gSwOid);
}
void stackThread(void *parameter, wait_result_t) {
    thread_set_thread_name(current_thread(), "s9u-stacks");
    const uint64_t at = 1000ull * (uintptr_t)parameter;
    while (nowMs() + 60000 < at) IOSleep(1000);
    for (;;) {boot_process_capture(); IOSleep(2000);}
}
}  // namespace

extern "C" void s9u_pogo_probe(void) {
    static bool tapStarted;
    unsigned tapAt = 0;
    if (!tapStarted && PE_parse_boot_argn("s9tap", &tapAt, sizeof tapAt) && tapAt) {
        tapStarted = true;
        if (!gFi) {
            S9uFi *s = static_cast<S9uFi *>(IOMallocZero(sizeof(S9uFi)));
            if (s) {
                nanoseconds_to_absolutetime(500000ull, &s->tpb);
                nanoseconds_to_absolutetime(8333333ull, &s->t8);
                nanoseconds_to_absolutetime(16700000ull, &s->t16);
                nanoseconds_to_absolutetime(100000000ull, &s->tgap);
                if (s->tpb) {__atomic_store_n(&gFi, s, __ATOMIC_RELEASE); IOLog("%s: tpb %llu\n", kFi1Mark, (unsigned long long)s->tpb);}
                else IOFree(s, sizeof(S9uFi));
            }
        }
        thread_t sampler = nullptr;
        if (boot_process_capture && kernel_thread_start(stackThread, reinterpret_cast<void *>(uintptr_t(tapAt)), &sampler) == KERN_SUCCESS)
            thread_deallocate(sampler);
        thread_t tapper = nullptr;
        if (native_touch_publish_mapped && gFi && (gTapLock = IOLockAlloc())) tapRegister();   // remote2: the repeat-run sysctls
        if (native_touch_publish_mapped && kernel_thread_start(tapThread, reinterpret_cast<void *>(uintptr_t(tapAt)), &tapper) == KERN_SUCCESS)
            thread_deallocate(tapper);
        else s9u_tap_stats[0] = -1;
    }
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("s9pogo", &enabled, sizeof enabled) || enabled != 1 || gPogo) return;
    Pogo *p = static_cast<Pogo *>(IOMallocType(Pogo));
    if (!p) {fail(9, -12); return;}
    bzero(p, sizeof *p);
    gPogo = p;
    thread_t thread = nullptr;
    if (kernel_thread_start(pogoThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fail(9, -12);
}
