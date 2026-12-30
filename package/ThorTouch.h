// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor top touch (FT5426 at 0x38 on QUP1 SE4), thor-input=6: frame decode, contact tracking, orientation map, HID scaling, the
// hardened frame read policy, the SE4 store guard of the touch thread and the [thor touch] row formats. Pure: no kernel headers, no
// device access. Host-tested by ThorInputProbeTests.cpp. C and C++.
// Sources:
//   EDT = drivers/input/touchscreen/edt-ft5x06.c, torvalds master (copy: ~/.hermes/cache/scratch/edt-ft5x06.c, fetched 2026-12-15).
//   AU  = projects/s9-unixnu/docs/thor-input-audit.md.
//   HID = board/drivers/ShengHidInput/NativeHidInput.cpp on the Mac build host (the build directory/board, NativeHidInput chord patch applied).
//   GOP = unixnu/drivers/GopFramebuffer/NativeLegacyRequest.h on the Mac build host (the build directory/unixnu) + patches-external/GopFramebuffer/
//         0001-thor-sheng-fb-rotate.patch.
//   PDS = azka.li/pocketds ("The bug of the port"): same FT5426 behind a hinge; 2-point 15-byte reads, 4 retries with backoff.
#ifndef THOR_TOUCH_H
#define THOR_TOUCH_H
#include <stdint.h>
#include "GeniI2c.h"

// ---- Frame (EDT GENERIC_FT) ----
// edt_ft5x06_ts_set_tdata_parameters (EDT:1025-1043), non-M06 branch (EDT:1035-1039): tdata_cmd 0x00, tdata_offset 3, point_len 6, no
// CRC. compatible "focaltech,ft5426" -> edt_ft5506_data (EDT:1507), max_support_points 10 (EDT:1465-1467). A8 = 0x8d is none of the
// EV_FT/M09 ids of edt_ft5x06_ts_identify (EDT:905-938: 0x59 -> EV_FT), so the version is GENERIC_FT (EDT:900) and the isr does not
// swap x/y (EDT:329-331).
#define THOR_TOUCH_REG 0x00u                // tdata_cmd (EDT:1036)
#define THOR_TOUCH_OFFSET 3u                // tdata_offset (EDT:1037)
#define THOR_TOUCH_POINT_LEN 6u             // point_len (EDT:1038)
#define THOR_TOUCH_MAX_ID 10u               // max_support_points of edt_ft5506_data (EDT:1466); id >= this is skipped (EDT:333-335)
// PDS fix 1: only 2 points, never the 63-byte frame (EDT:302 rdbuf[63], tdata_len 3 + 6 * 10 = 63).
#define THOR_TOUCH_POINTS 2u
#define THOR_TOUCH_FRAME_BYTES (THOR_TOUCH_OFFSET + THOR_TOUCH_POINTS * THOR_TOUCH_POINT_LEN)   // 15
#define THOR_TOUCH_EVENT_DOWN 0u            // EDT:66-69
#define THOR_TOUCH_EVENT_UP 1u
#define THOR_TOUCH_EVENT_ON 2u
#define THOR_TOUCH_EVENT_RESERVED 3u
#define THOR_TOUCH_TD_STATUS 2u             // frame byte 2 = FocalTech TD_STATUS (reg 0x02), low nibble = touch points

struct thor_touch_point {uint8_t type, id; uint16_t x, y;};
// One record as the EDT isr reads it (EDT:316-333): type = buf[0] >> 6, x = be16(buf) & 0x0fff, y = be16(buf + 2) & 0x0fff,
// id = (buf[2] >> 4) & 0x0f. No swap (GENERIC_FT).
static inline void thor_touch_record(const uint8_t *buf, struct thor_touch_point *p) {
    p->type = (uint8_t)(buf[0] >> 6);
    p->x = (uint16_t)((((unsigned)buf[0] << 8) | buf[1]) & 0x0fffu);
    p->y = (uint16_t)((((unsigned)buf[2] << 8) | buf[3]) & 0x0fffu);
    p->id = (uint8_t)((buf[2] >> 4) & 0x0fu);
}
// The two records of a 15-byte frame: record i at THOR_TOUCH_OFFSET + i * THOR_TOUCH_POINT_LEN (EDT:316).
static inline void thor_touch_decode(const uint8_t *frame, struct thor_touch_point pts[THOR_TOUCH_POINTS]) {
    for (unsigned i = 0; i < THOR_TOUCH_POINTS; ++i) thor_touch_record(frame + THOR_TOUCH_OFFSET + i * THOR_TOUCH_POINT_LEN, &pts[i]);
}

// ---- Contacts ----
// Slot state by hardware id, as input_mt slots in EDT: a record of type 3 (reserved) or with id >= 10 changes nothing (EDT:320-321,
// 333-335); type 1 (up) ends the id's contact; type 0/2 (down/on) sets it at x,y (EDT:337-341). Additions:
//   - TD_STATUS low nibble 11..14: the frame is dropped whole (PDS fix 4, impossible touch count) and counted as bad.
//   - TD_STATUS low nibble 15 (THOR_TOUCH_COUNT_UNKNOWN): count unknown, EDT semantics only (EDT ignores TD_STATUS, EDT:315-341). Thor's
//     FT5426 reads reg 0x00 as 00 ff ff .. ff when idle (Linux i2ctransfer, hw/thor/probe2; T16: all 59896 frames had this nibble), so
//     an idle frame is two reserved records and changes nothing.
//   - TD_STATUS <= 2: every contact is among the two records read, so an id still active but not in a down/on record is ended (its
//     up record was in a frame that failed or was not read; NativeHidInput then sends its tip-up). With TD_STATUS 0 that ends all.
//   - TD_STATUS 3..10: EDT semantics only (ids beyond the two records are invisible to a 2-point read and keep their last position).
struct thor_touch_state {uint16_t x[THOR_TOUCH_MAX_ID], y[THOR_TOUCH_MAX_ID]; uint16_t active;};
#define THOR_TOUCH_APPLY_BAD (-1)
#define THOR_TOUCH_COUNT_UNKNOWN 0x0fu
// Returns THOR_TOUCH_APPLY_BAD for a dropped frame, else the mask of ids that went down in this frame (not active before).
static inline int thor_touch_apply(struct thor_touch_state *s, const uint8_t *frame) {
    const unsigned count = frame[THOR_TOUCH_TD_STATUS] & 0x0fu;
    if (count > THOR_TOUCH_MAX_ID && count != THOR_TOUCH_COUNT_UNKNOWN) return THOR_TOUCH_APPLY_BAD;
    struct thor_touch_point pts[THOR_TOUCH_POINTS];
    thor_touch_decode(frame, pts);
    const uint16_t before = s->active;
    uint16_t seen = 0;
    for (unsigned i = 0; i < THOR_TOUCH_POINTS; ++i) {
        const struct thor_touch_point *p = &pts[i];
        if (p->type == THOR_TOUCH_EVENT_RESERVED || p->id >= THOR_TOUCH_MAX_ID) continue;
        if (p->type == THOR_TOUCH_EVENT_UP) {s->active = (uint16_t)(s->active & ~(1u << p->id)); continue;}
        s->active = (uint16_t)(s->active | (1u << p->id));
        s->x[p->id] = p->x; s->y[p->id] = p->y;
        seen = (uint16_t)(seen | (1u << p->id));
    }
    if (count <= THOR_TOUCH_POINTS) s->active = (uint16_t)(s->active & seen);
    return (int)(s->active & ~before & 0x3ffu);
}
static inline unsigned thor_touch_count(uint16_t mask) {unsigned n = 0; for (; mask; mask &= (uint16_t)(mask - 1)) ++n; return n;}
// A report is published when a contact was down before this frame or is down now (count 0 once after the last lift).
static inline int thor_touch_publish_needed(uint16_t before, uint16_t after) {return before || after;}
// Idle frame of this firmware: bytes 1..14 all 0xff (byte 0, DEVICE_MODE, is not looked at). Everything else is "non-idle" and is a
// candidate for the raw log (F rows).
static inline int thor_touch_idle(const uint8_t *frame) {
    for (unsigned i = 1; i < THOR_TOUCH_FRAME_BYTES; ++i) if (frame[i] != 0xffu) return 0;
    return 1;
}
// Bytes kept in native_thor_touch words, little-endian, 4 per word (a 15-byte frame in 4 words, a 16-byte register block in 4).
static inline void thor_touch_pack(const uint8_t *bytes, unsigned n, volatile uint32_t *words) {
    for (unsigned w = 0; w < (n + 3u) / 4u; ++w) {
        uint32_t v = 0;
        for (unsigned k = 0; k < 4u && 4u * w + k < n; ++k) v |= (uint32_t)bytes[4u * w + k] << (8u * k);
        words[w] = v;
    }
}
static inline unsigned thor_touch_byte(const volatile uint32_t *words, unsigned i) {return (words[i / 4u] >> (8u * (i % 4u))) & 0xffu;}

// ---- Orientation ----
// Raw touch range: Linux reports ABS_X 0..1079, ABS_Y 0..1919 for this controller (AU:55; DT touchscreen-size-x 1080, size-y 1920),
// i.e. the axes of the natively portrait 1080x1920 panel.
#define THOR_TOUCH_RAW_W 1080u
#define THOR_TOUCH_RAW_H 1920u
// thor-touch-map=<0..7>, applied to raw before scaling, in the order Linux touchscreen_apply_prop_to_x_y uses for the DT flags:
//   bit 1 invert X (x = 1079 - x), bit 2 invert Y (y = 1919 - y), then bit 0 swap (system X from raw y, system Y from raw x).
// Default derivation for sheng-fb-rotate=3 (Thor runs 3):
//   macOS is told a landscape 1920x1080 display (W = 1920, H = 1080). native_legacy_rotate_pixels mode 3 (GOP:60-80, the two lines at
//   GOP:79-80) puts system pixel (sx, sy) at panel pixel (dx, dy) = (H - 1 - sy, sx) of the 1080x1920 portrait scanout.
//   Taking raw touch (rx, ry) = panel pixel (dx, dy) [inf: touch axes = panel axes, as ABS_X 0..1079 / ABS_Y 0..1919 suggest]:
//   rx = 1079 - sy, ry = sx  =>  sx = ry, sy = 1079 - rx: invert raw X, then swap = bits 1|0 = 3.
//   Cross-check: the base AYN Thor DT carries exactly touchscreen-inverted-x + touchscreen-swapped-x-y for this node (AU:56, AU:153:
//   x = py, y = 1079 - px), i.e. the same map 3. Confirmed only by a tap per corner on hardware; the [thor touch] D row logs the first
//   8 touch-downs raw for that, and thor-touch-map overrides without a rebuild.
#define THOR_TOUCH_MAP_DEFAULT 3u
#define THOR_TOUCH_MAP_SWAP 1u
#define THOR_TOUCH_MAP_INVX 2u
#define THOR_TOUCH_MAP_INVY 4u
// HID units of native_touch_publish_mapped (package/TouchProbe.cpp:1076): x 0..30479 along the landscape long side, y 0..20319 along
// the short side. NativeHidInput scales them to the descriptor's 0..32767 (HID:59 logical max 0x7fff) with transformCoordinate(x, 30480)
// and (y, 20320) (HID:270-273, 297-302), clamping to maximum - 1; S9uPogoProbe.cpp:906-907 maps a full 1480x924 screen to the same
// 30480 x 20320. So full-scale is 30479 / 20319 and both edges reach 0 and 32767.
#define THOR_TOUCH_HID_X_MAX 30479
#define THOR_TOUCH_HID_Y_MAX 20319
// Out-of-range raw values (the controller can report up to 0x0fff) are clamped to the panel, never dropped. Returns 1 when one was.
static inline int thor_touch_map(unsigned map, unsigned rx, unsigned ry, int *hx, int *hy) {
    int clamped = 0;
    if (rx > THOR_TOUCH_RAW_W - 1u) {rx = THOR_TOUCH_RAW_W - 1u; clamped = 1;}
    if (ry > THOR_TOUCH_RAW_H - 1u) {ry = THOR_TOUCH_RAW_H - 1u; clamped = 1;}
    if (map & THOR_TOUCH_MAP_INVX) rx = THOR_TOUCH_RAW_W - 1u - rx;
    if (map & THOR_TOUCH_MAP_INVY) ry = THOR_TOUCH_RAW_H - 1u - ry;
    unsigned a, amax, b, bmax;
    if (map & THOR_TOUCH_MAP_SWAP) {a = ry; amax = THOR_TOUCH_RAW_H - 1u; b = rx; bmax = THOR_TOUCH_RAW_W - 1u;}
    else {a = rx; amax = THOR_TOUCH_RAW_W - 1u; b = ry; bmax = THOR_TOUCH_RAW_H - 1u;}
    *hx = (int)((uint64_t)a * THOR_TOUCH_HID_X_MAX / amax);
    *hy = (int)((uint64_t)b * THOR_TOUCH_HID_Y_MAX / bmax);
    return clamped;
}
// The boot-arg value: 0..7 as given; anything else (or absent) the default. *bad set for a present out-of-range value.
static inline unsigned thor_touch_map_arg(int present, unsigned value, int *bad) {
    *bad = present && value > 7u;
    return present && value <= 7u ? value : THOR_TOUCH_MAP_DEFAULT;
}

// ---- Bus policy (PDS fix 2) ----
// One frame read: the transfer, and on failure up to 4 retries with a short doubling backoff (1, 2, 4, 8 ms; 15 ms at most). No reset
// toggling, ever (PDS fix 3 is not taken: pin 24 stays as W3 left it). Returns 1 when a transfer completed.
#define THOR_TOUCH_RETRIES 4u
static inline unsigned thor_touch_backoff_ms(unsigned retry) {return 1u << (retry - 1u);}   // retry 1..4
struct thor_touch_bus {uint32_t transfers, errors, retries, giveups;};
static inline int thor_touch_read(struct thor_touch_bus *b, int (*xfer)(void *), void (*sleep_ms)(void *, unsigned), void *ctx) {
    for (unsigned attempt = 0; attempt <= THOR_TOUCH_RETRIES; ++attempt) {
        if (attempt) {++b->retries; sleep_ms(ctx, thor_touch_backoff_ms(attempt));}
        ++b->transfers;
        if (xfer(ctx) == GeniDone) return 1;
        ++b->errors;
    }
    ++b->giveups;
    return 0;
}
#define THOR_TOUCH_POLL_MS 8u               // INT 25 sampled (and, with thor-touch-poll=1, a frame read) every 8 ms
#define THOR_TOUCH_HELD_MS 16u              // with a contact down and INT high this long, one frame is read anyway: guards a lift (or
                                            // a report) whose INT pulse fell between two 8 ms samples
#define THOR_TOUCH_QUIET_AFTER 16u          // consecutive give-ups before the loop slows to THOR_TOUCH_QUIET_MS
#define THOR_TOUCH_QUIET_MS 1000u
// Transfer ladder of a frame read (same cancel/abort steps as the identity read's transfer(), shorter first stage: 15 bytes at
// 400 kHz take about 0.45 ms).
#define THOR_TOUCH_STAGE0_US 5000u
#define THOR_TOUCH_STAGE_US 3000u

// ---- Register snapshot (T17) ----
// 16 bytes from each of 0x80, 0x90, 0xA0, 0xB0 at 0x38, the blocks of hw/thor/probe2/linux-ft5426-regs-20261215.txt (Linux
// i2ctransfer -f -y 4 w1@0x38 <base> r16), in that order: "a" right after the loop start, before the first frame; "b" once when the
// uptime reaches THOR_TOUCH_SNAP_B_MS. Reads only (a 1-byte register write then a 16-byte read, as for a frame).
#define THOR_TOUCH_SNAP_BLOCKS 4u
#define THOR_TOUCH_SNAP_BYTES 16u
#define THOR_TOUCH_SNAP_B_MS 300000u
static inline uint8_t thor_touch_snap_base(unsigned block) {return (uint8_t)(0x80u + 0x10u * block);}
// The only (register, length) pairs the thread reads: a frame (0x00, 15) or a snapshot block (0x80/0x90/0xA0/0xB0, 16). Checked before
// each transfer starts; thor_touch_store_ok below guards each store on its own.
static inline int thor_touch_read_ok(unsigned reg, unsigned len) {
    if (reg == THOR_TOUCH_REG) return len == THOR_TOUCH_FRAME_BYTES;
    return len == THOR_TOUCH_SNAP_BYTES && (reg == 0x80u || reg == 0x90u || reg == 0xa0u || reg == 0xb0u);
}

// ---- The touch thread's SE4 stores ----
// The touch thread keeps the GeniI2c state of the identity read (no second geni_i2c_prepare, so none of its configuration stores) and
// makes only the stores the GeniI2c core issues for one buffered read of THOR_TOUCH_FRAME_BYTES from register 0x00 at 0x38, or (T17
// snapshot, thor_touch_read_ok pairs) of THOR_TOUCH_SNAP_BYTES from 0x80/0x90/0xA0/0xB0
// (geni_i2c_start_read_buffer / event / poll / timeout; GeniI2c.c line numbers per entry). Each is checked here before it is made.
//   TX_LEN 1                               write_command  GeniI2c.c:45
//   M_CMD0 write 0x38 with stop stretch    write_command  GeniI2c.c:46
//   TX_WATERMARK 1 / 0                     GeniI2c.c:47, 137, 173, 227
//   TX_FIFO 0x00 (frame) or 0x80/0x90/0xA0/0xB0 (snapshot; the register byte, one byte per word)   GeniI2c.c:172
//   RX_WATERMARK, RX_RFR_WATERMARK         GeniI2c.c:189-191 (FIFO depth - 1 and depth, from HW_PARAM_1; 1..64)
//   M_IRQ_EN WANTED | RX_WM | RX_LAST      GeniI2c.c:192; back to WANTED at finish GeniI2c.c:141
//   RX_LEN 15 (frame) or 16 (snapshot)     GeniI2c.c:193
//   M_CMD0 read 0x38                       GeniI2c.c:195
//   M_IRQ_CLEAR <status read>              geni_i2c_poll GeniI2c.c:209
//   M_CMD_CTRL cancel / abort              geni_i2c_timeout GeniI2c.c:219, 228
// The identity read made all of these registers' stores too (single-byte path), except RX_WATERMARK and RX_RFR_WATERMARK, the FIFO
// thresholds of a buffered read, and the RX_WM/RX_LAST variant of M_IRQ_EN. SE_IRQ_EN stays as the identity read left it (M line
// off): no interrupt reaches the GIC, M_IRQ_STATUS is polled.
#define THOR_TOUCH_CMD_WRITE ((GENI_OP_WRITE << 27) | (0x38u << 9) | GENI_STOP_STRETCH)
#define THOR_TOUCH_CMD_READ ((GENI_OP_READ << 27) | (0x38u << 9))
static inline int thor_touch_store_ok(uint32_t reg, uint32_t value) {
    switch (reg) {
    case GENI_TX_LEN: return value == 1u;
    case GENI_RX_LEN: return value == THOR_TOUCH_FRAME_BYTES || value == THOR_TOUCH_SNAP_BYTES;
    case GENI_M_CMD0: return value == THOR_TOUCH_CMD_WRITE || value == THOR_TOUCH_CMD_READ;
    case GENI_M_CMD_CTRL: return value == GENI_CMD_CTRL_CANCEL || value == GENI_CMD_CTRL_ABORT;
    case GENI_M_IRQ_EN: return value == GENI_M_IRQ_WANTED || value == (GENI_M_IRQ_WANTED | GENI_M_RX_WATERMARK | GENI_M_RX_LAST);
    case GENI_M_IRQ_CLEAR: return 1;
    case GENI_TX_FIFO: return value == THOR_TOUCH_REG || value == 0x80u || value == 0x90u || value == 0xa0u || value == 0xb0u;
    case GENI_TX_WATERMARK: return value <= 1u;
    case GENI_RX_WATERMARK: case GENI_RX_RFR_WATERMARK: return value >= 1u && value <= 64u;
    default: return 0;
    }
}

// ---- native_thor_touch[] layout ([thor touch] rows) ----
// One register snapshot: TT_SNAP_STATE 0 not taken, 1 taken; uptime ms; TT_SNAP_OK bit b = block b (base 0x80 + 0x10 * b) read;
// TT_SNAP_ERR failed transfers (retries included); TT_SNAP_DATA 4 blocks x 4 words (16 bytes each, thor_touch_pack).
enum {TT_SNAP_STATE, TT_SNAP_MS, TT_SNAP_OK, TT_SNAP_ERR, TT_SNAP_DATA, TT_SNAP_WORDS = TT_SNAP_DATA + THOR_TOUCH_SNAP_BLOCKS * 4};
enum {
    TT_STATE,       // 0 not started, 1 thread started, 2 running; negative: why it did not start (ThorInputProbe.cpp startTouch)
    TT_T_MS,        // uptime ms when the loop started
    TT_MAP,         // map used | 0x10 from thor-touch-map | 0x20 thor-touch-map out of range (default used)
    TT_POLL,        // 1: thor-touch-poll=1 (read every 8 ms regardless of INT)
    TT_LOOPS,       // INT samples
    TT_INT_LOW,     // samples with TLMM 25 IO bit 0 low
    TT_FRAMES,      // frames read (transfer done)
    TT_ERRORS,      // failed transfers
    TT_RETRIES,     // retries used
    TT_GIVEUPS,     // frames given up after 1 + 4 attempts
    TT_PUBLISHED,   // native_touch_publish_mapped calls
    TT_MAXPTS,      // most contacts down at once
    TT_BAD,         // frames dropped (TD_STATUS low nibble 11..14)
    TT_OOR,         // raw points clamped to the panel
    TT_HELD,        // frames read with INT high because a contact was down (THOR_TOUCH_HELD_MS)
    TT_NOSINK,      // native_touch_publish_mapped absent
    TT_REFUSED,     // SE4 stores refused by thor_touch_store_ok, and reads refused by thor_touch_read_ok (expected 0)
    TT_QUIET,       // times the loop slowed after THOR_TOUCH_QUIET_AFTER give-ups in a row
    TT_XMIN, TT_XMAX, TT_YMIN, TT_YMAX,   // raw x/y of down/on records seen (min 0xffff until one is)
    TT_LAST_N,      // contacts in the last publication
    TT_LAST_X, TT_LAST_Y,                 // HID x/y of its first contact (-1 none)
    TT_DOWN_N,      // touch-downs recorded (at most 8)
    TT_DOWN,        // 8 x {raw x | raw y << 16, uptime ms}
    TT_IDLE = TT_DOWN + 16,   // frames read that were idle (thor_touch_idle)
    TT_NONIDLE,     // frames read that were not
    TT_RAW_N,       // non-idle frames kept raw (at most THOR_TOUCH_NRAW)
    TT_RAW,         // THOR_TOUCH_NRAW x {uptime ms, 4 words frame bytes}: the first non-idle frames
    TT_LAST_RAW = TT_RAW + 5 * 8,   // {uptime ms, 4 words}: the most recent non-idle frame
    TT_HIST = TT_LAST_RAW + 5,      // 16 counts: frames read by TD_STATUS low nibble
    TT_SNAP = TT_HIST + 16,         // 2 snapshots (a, b) x TT_SNAP_WORDS
    TT_WORDS = TT_SNAP + 2 * TT_SNAP_WORDS
};
#define THOR_TOUCH_WORDS 160u               // declared size of native_thor_touch (>= TT_WORDS)
#define THOR_TOUCH_NDOWN 8u
#define THOR_TOUCH_NRAW 8u
// Raw capture of one frame read (every frame that completed, before the decode): idle/non-idle counts, the TD_STATUS nibble histogram,
// the first THOR_TOUCH_NRAW non-idle frames and the most recent one, each with its uptime ms.
static inline void thor_touch_log_frame(volatile uint32_t *t, const uint8_t *frame, uint32_t ms) {
    const unsigned nib = frame[THOR_TOUCH_TD_STATUS] & 0x0fu;
    t[TT_HIST + nib] = t[TT_HIST + nib] + 1u;
    if (thor_touch_idle(frame)) {t[TT_IDLE] = t[TT_IDLE] + 1u; return;}
    t[TT_NONIDLE] = t[TT_NONIDLE] + 1u;
    const uint32_t n = t[TT_RAW_N];
    if (n < THOR_TOUCH_NRAW) {
        t[TT_RAW + 5u * n] = ms;
        thor_touch_pack(frame, THOR_TOUCH_FRAME_BYTES, t + TT_RAW + 5u * n + 1u);
        t[TT_RAW_N] = n + 1u;
    }
    t[TT_LAST_RAW] = ms;
    thor_touch_pack(frame, THOR_TOUCH_FRAME_BYTES, t + TT_LAST_RAW + 1u);
}
// The rows BootLog.c prints (log-input=1; tag "thor touch" in log_tags, LogInput). The host test checks each text appears once in
// BootLog.c and its worst case (every field at its widest) stays under the 240-byte row including the newline.
#define THOR_TOUCH_S_FMT "[thor touch] S st=%d t=%u map=%x poll=%u loops=%u intlo=%u fr=%u err=%u rty=%u gup=%u"
#define THOR_TOUCH_P_FMT "[thor touch] P pub=%u max=%u bad=%u oor=%u held=%u ns=%u ref=%u q=%u"
#define THOR_TOUCH_X_FMT "[thor touch] X raw x=%u..%u y=%u..%u last n=%u hid=%d,%d downs=%u"
#define THOR_TOUCH_D_HEAD "[thor touch] D"
#define THOR_TOUCH_D_ITEM " %u,%u@%u.%03u"
// D row: up to THOR_TOUCH_NDOWN items, raw x,y of a touch-down and its uptime in seconds with milliseconds.
// C row: idle / non-idle frames read. H row: 16 counts, frames read by TD_STATUS low nibble 0..15.
#define THOR_TOUCH_C_FMT "[thor touch] C idle=%u non=%u kept=%u"
#define THOR_TOUCH_H_HEAD "[thor touch] H"
#define THOR_TOUCH_H_ITEM " %u"
// F rows: F0..F7 the first non-idle frames, F8 the most recent one; uptime s.ms then the 15 bytes as " %02x" (THOR_TOUCH_BYTE).
#define THOR_TOUCH_F_HEAD "[thor touch] F%u t=%u.%03u"
#define THOR_TOUCH_BYTE " %02x"
// G rows per snapshot (a, b): a header, then one row per block "G<a|b> 80: 70 4b .." (the Linux file's lines without the 0x
// prefixes); a block that did not read prints " --" instead of its bytes.
#define THOR_TOUCH_GS_FMT "[thor touch] G%c t=%u.%03u ok=%x err=%u"
#define THOR_TOUCH_G_HEAD "[thor touch] G%c %02x:"
#define THOR_TOUCH_G_FAIL " --"
#endif
