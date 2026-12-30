// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom touch (FT5452 at 0x38 on the I2C hub SE3), thor-btm=1/2/3 (ThorBtm.cpp): the pure part. Window table, the store
// guard (an ordered one-shot list for the TLMM and GCC vote stores, an exact SE3 register/value list split into a setup phase and a
// transfer phase, FT5452 register bytes per mode), the frame decode of mainline edt-ft5x06 for this chip, the native_thor_btm[]
// layout and the [thor btm] row texts. No kernel headers, no device access. Host-tested by ThorBtmTests.cpp. C and C++ (BootLog.c
// includes it for the layout and the row texts).
// Approval: the device owner 2026-12-16 Q2 (docs/thor-input-next-plan.md section 5 and "2026-12-16 10:3x the device owner decisions"): raise TLMM 102/144
// to power the bottom touch, release reset 14, vote clocks for I2C hub SE3 (0x52008 bits 7/8/13). The bottom screen is for PocketDeck
// (direct touch on a second display), so this logs only: no HID, no pointer.
// Sources:
//   PLAN = projects/s9-unixnu/docs/thor-input-next-plan.md section 4 (4.1 chain, 4.2 state, 4.4 stores).
//   LNX  = hw/thor/probe2/linux-bottom-20261216.txt (Armada: ctl/io 14:2c3/3 15:c3/1 22:7/1 23:7/1 102:201/3 144:201/3; vote
//          0x52008 0x4000023f suspended; hub CBCRs s3 0x80000000 core 0x80004000 s_ahb 0x80000002 suspended; ft5452 fw 0x01).
//   DT   = hw/thor/thor-live.dts:1644-1678 (i2c@98c000 qcom,geni-i2c-master-hub, clock-frequency 100000; touchscreen@38
//          focaltech,ft5452, reset-gpios 14 active low, irq 15 falling, no-regmap-bulk-read), :4947-4952 (22/23 i2chub0_se3, pull-up,
//          2 mA), :5603-5632 (14/15 gpio, pull-up, 8 mA), :8485-8503 (vdd_ts_3v0 = TLMM 144, vdd_ts_1v8 = TLMM 102, active high).
//   EDT  = drivers/input/touchscreen/edt-ft5x06.c, torvalds master fetched 2026-12-17 (cache/scratch/t33btm/edt-ft5x06.c): isr
//          :298-349, identify GENERIC_FT / 0xA8 switch :890-944, tdata :1026-1044, probe power and reset :1180-1230, ft5452 data
//          max_support_points 5 :1461-1463, "focaltech,ft5452" :1508.
//   NRB  = ROCKNIX 0053-edt-ft5x06-add-no_regmap_bulk_read-option.patch (edt_bulk_read: one regmap_read per byte, 3 tries, 2-4 ms sleep
//          after -ETIMEDOUT/-EAGAIN).
//   GENI = drivers/i2c/busses/i2c-qcom-geni.c (19.2 MHz map {100000, 7, 10, 12, 26} :191-196, qcom_geni_i2c_conf :253-268,
//          i2c_master_hub no_dma_support, tx_fifo_depth 16 :1351-1358); drivers/soc/qcom/qcom-geni-se.c geni_se_io_init :328-343.
//   GCC  = ref/pogo/gcc-sm8550.c (gcc_qupv3_i2c_s3_clk 0x17058 bit 13 :2032-2037, i2c_core 0x23144 bit 8 :1965-1970, i2c_s_ahb
//          0x23140 bit 7 hwcg :2158-2171, s3 RCG 0x1705c clk_rcg2, not DFS :573-585).
#ifndef THOR_BTM_H
#define THOR_BTM_H
#include <stdint.h>
#include "GeniI2c.h"

// ---- Windows (one 4 KiB page each). Read-write: the six TLMM pin pages, the GCC vote page, SE3. Read-only: GCC S3 page, GCC halt. ----
enum {THOR_BTM_W_T102, THOR_BTM_W_T144, THOR_BTM_W_T14, THOR_BTM_W_T15, THOR_BTM_W_T22, THOR_BTM_W_T23, THOR_BTM_W_VOTE, THOR_BTM_W_SE3,
      THOR_BTM_W_RW, THOR_BTM_W_S3 = THOR_BTM_W_RW, THOR_BTM_W_HALT, THOR_BTM_NWIN};
#define THOR_BTM_TLMM_BASE 0x0f100000ULL
#define THOR_BTM_SE3_BASE 0x0098c000ULL   // i2c@98c000 (DT reg <0x98c000 0x4000>; only its first page is mapped)
#define THOR_BTM_NPINS 6u
static const unsigned thor_btm_pin[THOR_BTM_NPINS] = {102u, 144u, 14u, 15u, 22u, 23u};   // windows 0..5, in this order
static const uint64_t thor_btm_win_phys[THOR_BTM_NWIN] = {
    THOR_BTM_TLMM_BASE + 102u * 0x1000u, THOR_BTM_TLMM_BASE + 144u * 0x1000u, THOR_BTM_TLMM_BASE + 14u * 0x1000u,
    THOR_BTM_TLMM_BASE + 15u * 0x1000u, THOR_BTM_TLMM_BASE + 22u * 0x1000u, THOR_BTM_TLMM_BASE + 23u * 0x1000u,
    0x00152000ULL, THOR_BTM_SE3_BASE, 0x00117000ULL, 0x00123000ULL};
static inline int thor_btm_win_rw(unsigned w) {return w < THOR_BTM_W_RW;}
// Other engines on this board, never ours: QUP1 SE4 (top touch, ThorInputProbe.cpp) and QUP2 SE7 (gamepad, ThorPad.cpp).
#define THOR_BTM_SE4_BASE 0x00a90000ULL
#define THOR_BTM_SE7_BASE 0x0089c000ULL
// TLMM: CTL +0 (pull 1:0, func 5:2, drive 8:6, OE 9), IO +4 (bit 0 in, bit 1 out).
#define THOR_BTM_CTL 0x0u
#define THOR_BTM_IO 0x4u
#define THOR_BTM_CTL_RAIL 0x201u     // OE, GPIO, 2 mA, pull-down: LNX 102/144 "201"
#define THOR_BTM_CTL_INT 0xc3u       // GPIO input, 8 mA, pull-up: LNX 15 "c3" (DT ts-s-int-default)
#define THOR_BTM_CTL_RST 0x2c3u      // OE, GPIO, 8 mA, pull-up: LNX 14 "2c3" (DT ts-s-rst-default)
#define THOR_BTM_CTL_I2C 0x7u        // function 1 (i2chub0_se3), 2 mA, pull-up: LNX 22/23 "7"
#define THOR_BTM_IO_HIGH 0x2u
#define THOR_BTM_IO_LOW 0x0u
// GCC (base 0x100000; offsets inside each page).
#define THOR_BTM_VOTE_OFF 0x008u     // 0x52008
#define THOR_BTM_VOTE_BITS 0x00002180u   // bit 13 S3, bit 8 hub core, bit 7 hub s_ahb
#define THOR_BTM_S3_CBCR 0x058u      // 0x17058, CLK_OFF bit 31: the SE's own branch, the only one waited on
#define THOR_BTM_RCG_CMD 0x05cu      // 0x1705c, never written
#define THOR_BTM_RCG_CFG 0x060u      // 0x17060, never written
#define THOR_BTM_HALT_SAHB 0x140u    // 0x23140, hardware-gated (hwcg): logged only
#define THOR_BTM_HALT_CORE 0x144u    // 0x23144, no hwcg: Linux waits for it (BRANCH_HALT_VOTED); checked once before any SE3 access
#define THOR_BTM_CLK_OFF 0x80000000u
// S3 RCG CFG: SRC_SEL 10:8 = 0 (XO, 19.2 MHz) and HID 4:0 = 0 or 1 (bypass, divide by 1). The handover reads 0x100000 (LNX: s3_clk_src
// 19200000). Anything else stops btm=2 before SE3; the RCG is never written.
static inline int thor_btm_rcg_xo(uint32_t cfg) {return (cfg & 0x71fu) == 0u || (cfg & 0x71fu) == 1u;}
// SE3 (GENI; GeniI2c.h names the transfer registers).
#define THOR_BTM_SE_FORCE_DEFAULT 0x020u
#define THOR_BTM_SE_OUTPUT_CTRL 0x024u
#define THOR_BTM_SE_CGC 0x028u
#define THOR_BTM_SE_STATUS 0x040u    // bit 0 M_GENI_CMD_ACTIVE
#define THOR_BTM_SE_SFWREV 0x06cu
#define THOR_BTM_SE_CLK_SEL 0x07cu
#define THOR_BTM_SE_GSI_EVENT 0xe18u
#define THOR_BTM_SE_DMA_GENERAL 0xe30u
// 100 kHz from the 19.2 MHz XO, GENI's own table: clk_div 7, t_high 10, t_low 12, t_cycle 26.
#define THOR_BTM_I2C_DIV 7u
#define THOR_BTM_CLK_CFG ((THOR_BTM_I2C_DIV << 4) | 1u)                 // 0x71
#define THOR_BTM_SCL ((10u << 20) | (12u << 10) | 26u)                   // 0x00a0301a
#define THOR_BTM_FT_ADDR 0x38u
#define THOR_BTM_CMD_WRITE ((GENI_OP_WRITE << 27) | (THOR_BTM_FT_ADDR << 9) | GENI_STOP_STRETCH)   // register byte, then repeated start
#define THOR_BTM_CMD_READ ((GENI_OP_READ << 27) | (THOR_BTM_FT_ADDR << 9))

// ---- The ordered one-shot list: every TLMM and GCC vote store, in this order, each once. ----
#define THOR_BTM_VOTE_RMW 0xffffffffu   // value marker: the vote word as it reads at store time | THOR_BTM_VOTE_BITS
struct thor_btm_step {uint8_t w; uint8_t mode; uint16_t off; uint32_t value;};
#define THOR_BTM_NSEQ 11u
#define THOR_BTM_SEQ_VOTE 8u            // index of the vote; SE3 stores only after it
static const struct thor_btm_step thor_btm_seq[THOR_BTM_NSEQ] = {
    {THOR_BTM_W_T102, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH}, {THOR_BTM_W_T102, 1, THOR_BTM_CTL, THOR_BTM_CTL_RAIL},   // iovcc first (EDT)
    {THOR_BTM_W_T144, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH}, {THOR_BTM_W_T144, 1, THOR_BTM_CTL, THOR_BTM_CTL_RAIL},   // then vcc
    {THOR_BTM_W_T15, 1, THOR_BTM_CTL, THOR_BTM_CTL_INT},
    {THOR_BTM_W_T14, 1, THOR_BTM_IO, THOR_BTM_IO_LOW}, {THOR_BTM_W_T14, 1, THOR_BTM_CTL, THOR_BTM_CTL_RST},       // reset asserted
    {THOR_BTM_W_T14, 1, THOR_BTM_IO, THOR_BTM_IO_HIGH},                                                          // released
    {THOR_BTM_W_VOTE, 2, THOR_BTM_VOTE_OFF, THOR_BTM_VOTE_RMW},
    {THOR_BTM_W_T22, 2, THOR_BTM_CTL, THOR_BTM_CTL_I2C}, {THOR_BTM_W_T23, 2, THOR_BTM_CTL, THOR_BTM_CTL_I2C},
};
// 1 when (w, off, value) is entry *next of the list for this mode (live: the vote word read at store time); *next advances.
static inline int thor_btm_seq_take(unsigned *next, unsigned w, uint32_t off, uint32_t value, uint32_t live, unsigned mode) {
    if (mode < 1u || mode > 3u || *next >= THOR_BTM_NSEQ) return 0;
    const struct thor_btm_step *s = &thor_btm_seq[*next];
    if (w != s->w || off != s->off || mode < s->mode) return 0;
    const uint32_t want = s->value == THOR_BTM_VOTE_RMW ? (live | THOR_BTM_VOTE_BITS) : s->value;
    if (value != want) return 0;
    ++*next;
    return 1;
}

// ---- FT5452 registers read (single-register reads only: a 1-byte register-address write, then a 1-byte read). ----
// Frame (EDT GENERIC_FT/M09/EV_FT): tdata_cmd 0x00, tdata_offset 3, point_len 6, no CRC, max_support_points 5 (edt_ft5452_data), so
// tdata_len 33: registers 0x00..0x20, one byte each (NRB). Identity and register snapshot: 0x80..0xBF.
#define THOR_BTM_MAX_POINTS 5u
#define THOR_BTM_TDATA_CMD 0x00u
#define THOR_BTM_TDATA_OFFSET 3u
#define THOR_BTM_POINT_LEN 6u
#define THOR_BTM_FRAME_BYTES (THOR_BTM_TDATA_OFFSET + THOR_BTM_POINT_LEN * THOR_BTM_MAX_POINTS)   // 33
#define THOR_BTM_FRAME_LAST (THOR_BTM_TDATA_CMD + THOR_BTM_FRAME_BYTES - 1u)                       // 0x20
#define THOR_BTM_NID 5u
static const uint8_t thor_btm_id_regs[THOR_BTM_NID] = {0xa3u, 0x9fu, 0xa6u, 0xa8u, 0xa4u};
#define THOR_BTM_ID_A6 2u
#define THOR_BTM_ID_A8 3u
#define THOR_BTM_SNAP_BLOCKS 4u
#define THOR_BTM_SNAP_BYTES 16u
#define THOR_BTM_SNAP_B_MS 300000u
static inline uint8_t thor_btm_snap_base(unsigned block) {return (uint8_t)(0x80u + 0x10u * block);}
static inline int thor_btm_reg_ok(unsigned reg, unsigned mode) {
    if (mode < 2u || mode > 3u) return 0;
    if (reg >= 0x80u && reg <= 0xbfu) return 1;
    return mode == 3u && reg <= THOR_BTM_FRAME_LAST;
}

// ---- The SE3 store guard. phase 0: engine setup (once, before the first transfer) plus transfers; phase 1: transfers only. ----
// live: the register as it reads at store time (CGC, DMA_GENERAL_CFG, SE_IRQ_EN only). Transfer stores are those of GeniI2c.c's
// single-byte read (geni_i2c_start_read / event / poll / timeout): TX_LEN 1, M_CMD0 write-with-stretch or read at 0x38, TX_WATERMARK
// 1/0, TX_FIFO the register byte, RX_LEN 1, M_IRQ_CLEAR (status bits), M_CMD_CTRL cancel/abort.
static inline int thor_btm_se_ok(uint32_t off, uint32_t value, uint32_t live, unsigned mode, unsigned phase) {
    if (mode < 2u || mode > 3u || phase > 1u) return 0;
    switch (off) {
    case GENI_TX_LEN: case GENI_RX_LEN: return value == 1u;
    case GENI_M_CMD0: return value == THOR_BTM_CMD_WRITE || value == THOR_BTM_CMD_READ;
    case GENI_M_CMD_CTRL: return value == GENI_CMD_CTRL_CANCEL || value == GENI_CMD_CTRL_ABORT;
    case GENI_M_IRQ_CLEAR: return 1;
    case GENI_TX_FIFO: return value <= 0xffu && thor_btm_reg_ok(value, mode);
    case GENI_TX_WATERMARK: return value <= 1u;
    default: break;
    }
    if (phase != 0u) return 0;
    switch (off) {
    case THOR_BTM_SE_CGC: return value == (live | 0x7fu);                 // geni_se_io_init
    case THOR_BTM_SE_DMA_GENERAL: return value == (live | 0xfu);
    case THOR_BTM_SE_OUTPUT_CTRL: return value == 0x7fu;
    case THOR_BTM_SE_FORCE_DEFAULT: return value == 1u;
    case THOR_BTM_SE_GSI_EVENT: return value == 0u;
    case GENI_CLK_CFG: return value == THOR_BTM_CLK_CFG;                 // qcom_geni_i2c_conf without the CLK_SEL write (not DFS)
    case GENI_SCL_COUNTERS: return value == THOR_BTM_SCL;
    case GENI_DMA_MODE: case GENI_BYTE_GRAN: return value == 0u;          // geni_i2c_prepare
    case GENI_TX_PACK0: case GENI_RX_PACK0: return value == 0x7f8feu;
    case GENI_TX_PACK1: case GENI_RX_PACK1: return value == 0xffefeu;
    case GENI_M_IRQ_EN: return value == GENI_M_IRQ_WANTED;
    case GENI_SE_IRQ_EN: return ((value ^ live) & ~GENI_SE_M_IRQ_EN) == 0u;   // only the M line bit changes
    default: return 0;
    }
}

// ---- The whole guard. TLMM and vote windows: the ordered list (thor_btm_seq_take). SE3: only after the vote has been stored, and
// only thor_btm_se_ok's list. Read-only and unknown windows: nothing. ----
static inline int thor_btm_store_ok(unsigned *next, unsigned w, uint32_t off, uint32_t value, uint32_t live, unsigned mode, unsigned phase) {
    if (w == THOR_BTM_W_SE3) return *next > THOR_BTM_SEQ_VOTE && thor_btm_se_ok(off, value, live, mode, phase);
    if (w < THOR_BTM_W_SE3) return thor_btm_seq_take(next, w, off, value, live, mode);
    return 0;
}

// ---- Frame decode: edt_ft5x06_ts_isr for this chip (EDT:315-341). ----
// version from 0xA8 as edt_ft5x06_ts_identify's GENERIC_FT branch decides it (EDT:917-944). M06/M12 are named from the 0xBB string,
// which this probe does not read; Armada's fw_version (0xA6 = 0x01) is the GENERIC/M09 path's.
enum {THOR_BTM_VER_GENERIC, THOR_BTM_VER_M09, THOR_BTM_VER_EV_FT};
static inline unsigned thor_btm_version(uint8_t a8) {
    switch (a8) {
    case 0x11: case 0x35: case 0x43: case 0x50: case 0x57: case 0x70: case 0xa1: return THOR_BTM_VER_M09;
    case 0x59: return THOR_BTM_VER_EV_FT;
    default: return THOR_BTM_VER_GENERIC;
    }
}
#define THOR_BTM_EVENT_DOWN 0u
#define THOR_BTM_EVENT_UP 1u
#define THOR_BTM_EVENT_ON 2u
#define THOR_BTM_EVENT_RESERVED 3u
struct thor_btm_rec {uint8_t type, id; uint16_t x, y;};
// Record i of a frame: type = buf[0] >> 6, x = be16(buf) & 0xfff, y = be16(buf + 2) & 0xfff, swapped for EV_FT, id = buf[2] >> 4.
static inline void thor_btm_record(const uint8_t *frame, unsigned i, unsigned version, struct thor_btm_rec *r) {
    const uint8_t *b = frame + i * THOR_BTM_POINT_LEN + THOR_BTM_TDATA_OFFSET;
    unsigned x = (((unsigned)b[0] << 8) | b[1]) & 0x0fffu, y = (((unsigned)b[2] << 8) | b[3]) & 0x0fffu;
    if (version == THOR_BTM_VER_EV_FT) {const unsigned t = x; x = y; y = t;}
    r->type = (uint8_t)(b[0] >> 6);
    r->x = (uint16_t)x; r->y = (uint16_t)y;
    r->id = (uint8_t)((b[2] >> 4) & 0x0fu);
}
// Slot state as input_mt keeps it: a record that is not reserved and has id < max_support_points sets slot id active (type != UP)
// with its position, or inactive (type UP). Returns the mask of slots that became active; *ups the mask that became inactive;
// *seen (optional) the records that reported active positions, in order (at most THOR_BTM_MAX_POINTS).
// An UP record is in one frame only and can be missed. An active slot that no record names in two frames in a row is lifted as well
// (two, because a frame is read byte by byte and can be torn). missed: the active slots the last frame did not name.
struct thor_btm_slots {uint8_t active, missed; uint16_t x[THOR_BTM_MAX_POINTS], y[THOR_BTM_MAX_POINTS];};
static inline unsigned thor_btm_apply(struct thor_btm_slots *s, const uint8_t *frame, unsigned version, unsigned *ups,
                                      struct thor_btm_rec *seen, unsigned *nseen) {
    const uint8_t before = s->active;
    unsigned named = 0;
    if (nseen) *nseen = 0;
    for (unsigned i = 0; i < THOR_BTM_MAX_POINTS; ++i) {
        struct thor_btm_rec r;
        thor_btm_record(frame, i, version, &r);
        if (r.type == THOR_BTM_EVENT_RESERVED || r.id >= THOR_BTM_MAX_POINTS) continue;
        named |= 1u << r.id;
        if (r.type == THOR_BTM_EVENT_UP) {s->active = (uint8_t)(s->active & ~(1u << r.id)); continue;}
        s->active = (uint8_t)(s->active | (1u << r.id));
        s->x[r.id] = r.x; s->y[r.id] = r.y;
        if (seen && nseen) seen[(*nseen)++] = r;
    }
    const unsigned missing = s->active & ~named & 0x1fu;
    s->active = (uint8_t)(s->active & ~(missing & s->missed));
    s->missed = (uint8_t)(missing & s->active);
    *ups = before & ~s->active & 0x1fu;
    return s->active & ~before & 0x1fu;
}

// ---- Idle look: register 2 is the number of fingers (0xff until the first touch after the reset, 0 once the last finger is up). ----
// With no finger and no active slot only that byte is read. The whole frame is read while it names a finger, while a slot is active
// (so the up record is seen), when the byte could not be read, and every THOR_BTM_FULL_MS in any case.
#define THOR_BTM_STATUS_REG 2u
#define THOR_BTM_FULL_MS 250u
static inline int thor_btm_need_full(int read_ok, uint8_t status, uint8_t active, uint32_t since_full_ms) {
    if (!read_ok || active || since_full_ms >= THOR_BTM_FULL_MS) return 1;
    return status != 0u && status != 0xffu;
}

// ---- One register read the way edt_bulk_read does it (NRB): up to 3 tries; a timed-out try sleeps 2 ms before the next. ----
#define THOR_BTM_TRIES 3u
#define THOR_BTM_TIMEOUT_SLEEP_MS 2u
struct thor_btm_bus {uint32_t reads, errors, retries, timeouts, giveups;};
// xfer returns GeniDone, or GeniFailed with *err the GeniI2c error (GeniErrTimeout sleeps).
static inline int thor_btm_read_reg(struct thor_btm_bus *b, int (*xfer)(void *, unsigned *), void (*sleep_ms)(void *, unsigned), void *ctx) {
    for (unsigned t = 0; t < THOR_BTM_TRIES; ++t) {
        unsigned err = 0;
        if (t) ++b->retries;
        ++b->reads;
        if (xfer(ctx, &err) == GeniDone) return 1;
        ++b->errors;
        if (err == GeniErrTimeout) {++b->timeouts; sleep_ms(ctx, THOR_BTM_TIMEOUT_SLEEP_MS);}
    }
    ++b->giveups;
    return 0;
}
// Transfer ladder of one single-byte read (the identity read's cancel/abort steps). At 100 kHz a read takes about 0.4 ms.
#define THOR_BTM_STAGE0_US 5000u
#define THOR_BTM_STAGE_US 3000u
#define THOR_BTM_POLL_MS 8u              // a frame read starts every 8 ms; one that overruns is followed by THOR_BTM_MIN_GAP_MS
#define THOR_BTM_MIN_GAP_MS 1u
#define THOR_BTM_QUIET_AFTER 16u         // frames failed in a row before one THOR_BTM_QUIET_MS pause
#define THOR_BTM_QUIET_MS 1000u
#define THOR_BTM_START_MS 30000u         // after thor-input (20 s) and thor-pad (25 s)

// ---- native_thor_btm[] layout ([thor btm] rows; BootLog.c, tag "thor btm" in log_tags under LogPower). ----
#define THOR_BTM_NSTAGE 4u               // pin states: before, rails on (+10 ms), reset released (+300 ms), after the mux
#define THOR_BTM_NRAW 12u                // frames that differ from the one before, kept raw
#define THOR_BTM_NDOWN 16u
#define THOR_BTM_FRAME_WORDS 10u         // uptime ms + 9 words (33 bytes)
enum {TBS_STATE, TBS_MS, TBS_OK, TBS_ERR, TBS_DATA, TBS_WORDS = TBS_DATA + THOR_BTM_SNAP_BLOCKS * 4};
enum {
    TB_STATE,       // 0 never ran; 1 thread started; 2 powered and released; 3 I2C up (identity read); 4 frame loop; negative: stopped there
    TB_MODE, TB_T_MS, TB_ERR, TB_FLAGS, TB_REF, TB_REF_LAST,   // REF: refused stores and reads; REF_LAST window << 16 | offset
    TB_T_PWR, TB_T_RST, TB_T_MUX, TB_T_LOOP, TB_STUCK,          // STUCK: 22 or 23 read low after the reset release
    TB_PIN,                                                     // 6 pins x 4 stages x {CTL, IO}
    TB_VOTE0 = TB_PIN + 2 * THOR_BTM_NSTAGE * THOR_BTM_NPINS, TB_VOTE1, TB_S3CB0, TB_S3CB1, TB_CORE0, TB_CORE1, TB_SAHB0, TB_SAHB1,
    TB_RCG0, TB_RCG1 = TB_RCG0 + 2, TB_CB_US = TB_RCG1 + 2,    // RCG: CMD, CFG before / after; us until S3 CLK_OFF cleared (~0 timeout)
    TB_FW, TB_SFW, TB_ST0, TB_IFDIS, TB_HW0, TB_HW1, TB_SEIRQ0, TB_SEIRQ1, TB_CLKSEL0, TB_CLK0, TB_CLK1, TB_SCL0, TB_SCL1, TB_PREP, TB_CONFIG,
    TB_ID, TB_IDERR = TB_ID + THOR_BTM_NID, TB_VER = TB_IDERR + THOR_BTM_NID,   // IDERR: tries << 8 | last GeniI2c error
    TB_SNAP,                                                    // 2 snapshots (a after the identity, b at 300 s) x TBS_WORDS
    TB_FRAMES = TB_SNAP + 2 * TBS_WORDS, TB_FAIL, TB_READS, TB_BERR, TB_RETRY, TB_TMO, TB_QUIET, TB_ACTIVE, TB_CHANGED, TB_LOOPS, TB_INTLO,
    TB_US_MIN, TB_US_MAX, TB_US_AVG, TB_DOWNS, TB_UPS, TB_MAXPTS,
    TB_HIST,                                                    // 16: frames by TD_STATUS (byte 2) low nibble (logged, not decoded)
    TB_RANGE = TB_HIST + 16,                                    // 5 ids x {records, x min, x max, y min, y max} of active records
    TB_DOWN_N = TB_RANGE + 5 * THOR_BTM_MAX_POINTS, TB_DOWN,    // 16 x {id << 28 | y << 12 | x, uptime ms}
    TB_BASE = TB_DOWN + 2 * THOR_BTM_NDOWN,                     // the first frame read
    TB_RAW_N = TB_BASE + THOR_BTM_FRAME_WORDS, TB_RAW,          // the first frames that differ from the frame before
    TB_LAST = TB_RAW + THOR_BTM_NRAW * THOR_BTM_FRAME_WORDS,    // the latest frame with an active record
    // T56 thor-btm=4 (the touch screen of the second display): HID state (0 off; 1 waiting for the class / the display's UUID; 2
    // published; negative: stopped there), ms published, reports sent / refused, frames whose finger set did not change, the
    // orientation (thor-btm-map), the display UUID's first 8 characters, the last native x, y and the HID X, Y sent; the fingers of
    // the last report (mask of ids, then x / y of each id, the HID values, for the tip-up of a lifted finger)
    TB_HID_STATE = TB_LAST + THOR_BTM_FRAME_WORDS, TB_HID_T, TB_HID_SENT, TB_HID_FAIL, TB_HID_SAME, TB_HID_MAP, TB_HID_UUID, TB_HID_LAST = TB_HID_UUID + 2,
    TB_HID_MASK = TB_HID_LAST + 4, TB_HID_PX, TB_HID_PY = TB_HID_PX + THOR_BTM_MAX_POINTS, TB_HID_MAXC = TB_HID_PY + THOR_BTM_MAX_POINTS,
    // the device pointer (lo, hi: no static in ThorBtm.cpp, __DATA does not grow) and the slots of the last report (active, x[5], y[5])
    TB_HID_DEV, TB_HID_SENT_ACT = TB_HID_DEV + 2, TB_HID_SENT_X, TB_HID_SENT_Y = TB_HID_SENT_X + THOR_BTM_MAX_POINTS,
    // T58: thor-btm-bind and the registry chain below the touch screen's device (THOR_BTM_G_* words, thor_touch_hid_observe)
    TB_BIND = TB_HID_SENT_Y + THOR_BTM_MAX_POINTS, TB_G,
    TB_WORDS_USED = TB_G + 40
};
#define THOR_BTM_WORDS 512u
// TB_FLAGS bits.
#define THOR_BTM_F_MAPPED 0x1u
#define THOR_BTM_F_RAILS 0x2u
#define THOR_BTM_F_RESET 0x4u
#define THOR_BTM_F_VOTE 0x8u
#define THOR_BTM_F_CLK 0x10u
#define THOR_BTM_F_FW 0x20u
#define THOR_BTM_F_IOINIT 0x40u
#define THOR_BTM_F_MUX 0x80u
#define THOR_BTM_F_PREP 0x100u
#define THOR_BTM_F_ID 0x200u
#define THOR_BTM_F_A6 0x400u             // 0xA6 read 0x01 (Armada's fw_version)
#define THOR_BTM_F_LOOP 0x800u
#define THOR_BTM_F_CORE_OFF 0x1000u      // hub core CBCR still CLK_OFF after the vote: stopped before SE3
// Bytes kept in words, little-endian, 4 per word.
static inline void thor_btm_pack(const uint8_t *bytes, unsigned n, volatile uint32_t *words) {
    for (unsigned w = 0; w < (n + 3u) / 4u; ++w) {
        uint32_t v = 0;
        for (unsigned k = 0; k < 4u && 4u * w + k < n; ++k) v |= (uint32_t)bytes[4u * w + k] << (8u * k);
        words[w] = v;
    }
}
static inline unsigned thor_btm_byte(const volatile uint32_t *words, unsigned i) {return (words[i / 4u] >> (8u * (i % 4u))) & 0xffu;}
static inline uint32_t thor_btm_down_word(unsigned id, unsigned x, unsigned y) {return (id & 0xfu) << 28 | (y & 0xfffu) << 12 | (x & 0xfffu);}
// Rows (BootLog.c). S: mode, state, start ms, stopped step, flags, refused (last window << 16 | offset), ms of rails, reset release,
// mux, frame loop start, SDA/SCL low after the release. P (three rows): pin, CTL/IO before > rails on > released > after the mux, two
// pins per row (102 144, 14 15, 22 23). K: vote 0x52008 before/after, S3/core/s_ahb CBCR before/after, S3 RCG CMD/CFG before/after, us
// to S3 on. E: FW_REV, S_FW_REV, GENI_STATUS, IF_DISABLE, HW_PARAM_0/1, SE_IRQ_EN before/after, CLK_SEL before, M_CLK_CFG and
// SCL_COUNTERS before/after, geni_i2c_prepare result and config word. V: 0xA3 0x9F 0xA6 0xA8 0xA4, decode version (0 generic, 1 M09,
// 2 EV_FT), per register tries << 8 | error. G (Ga after the identity, Gb at 300 s): blocks read, errors; then "G<a|b> 80: .." per block.
// F (btm=3): frames read / failed, register reads, failed reads, retries, timeouts, quiet pauses, frames with an active record, frames
// that changed, loops, INT (15) low samples, frame time us min..max and average. M: slot downs, ups, most slots at once. H: frames by
// TD_STATUS low nibble. X: per id "id:n<records> x<min>..<max> y<min>..<max>". D0/D1: the first 16 downs "id:x,y@s.ms". B: the first frame
// read; R0..R11: frames that differed from the frame before; L: the latest frame with an active record (uptime s.ms + 33 bytes).
#define THOR_BTM_S_FMT "[thor btm] S mode=%u st=%d t=%u err=%d fl=%x ref=%u/%x pwr=%u rst=%u mux=%u loop=%u stuck=%u"
#define THOR_BTM_P_FMT "[thor btm] P %u %x/%x>%x/%x>%x/%x>%x/%x %u %x/%x>%x/%x>%x/%x>%x/%x"
#define THOR_BTM_K_FMT "[thor btm] K vote %x>%x s3 %x>%x core %x>%x sahb %x>%x rcg %x/%x>%x/%x us=%u"
#define THOR_BTM_E_FMT "[thor btm] E fw=%x sfw=%x st=%x ifdis=%x hw=%x/%x seirq=%x>%x clksel=%x clk=%x>%x scl=%x>%x prep=%d cfg=%x"
#define THOR_BTM_V_FMT "[thor btm] V a3=%x 9f=%x a6=%x a8=%x a4=%x ver=%u e=%x,%x,%x,%x,%x"
#define THOR_BTM_GS_FMT "[thor btm] G%c t=%u.%03u ok=%x err=%u"
#define THOR_BTM_G_HEAD "[thor btm] G%c %02x:"
#define THOR_BTM_G_FAIL " --"
#define THOR_BTM_BYTE " %02x"
#define THOR_BTM_F_FMT "[thor btm] F fr=%u fail=%u rd=%u berr=%u rty=%u tmo=%u q=%u act=%u chg=%u loops=%u intlo=%u us=%u..%u avg=%u"
#define THOR_BTM_M_FMT "[thor btm] M downs=%u ups=%u max=%u"
#define THOR_BTM_H_HEAD "[thor btm] H"
#define THOR_BTM_H_ITEM " %u"
#define THOR_BTM_X_HEAD "[thor btm] X"
#define THOR_BTM_X_ITEM " %u:n%u x%u..%u y%u..%u"
#define THOR_BTM_D_HEAD "[thor btm] D%u n=%u:"
#define THOR_BTM_D_ITEM " %u:%u,%u@%u.%03u"
#define THOR_BTM_R_HEAD "[thor btm] %s t=%u.%03u:"

// ---- T56 thor-btm=4: thor-btm=3 (the same pins, votes, SE3 setup and single-register reads: ThorBtm.cpp runs mode 3's hardware path,
// thor_btm_hw_mode) plus a HID digitizer (Digitizer / Touch Screen) bound to the second display: displayUUID and kUSBContainerID are
// the second NativeLegacyDisplay's IOMFBUUID, read at run time (as erhai drivers/board/erhai/touch/Nt36536.cpp:101-120 does for its
// panel; yzddmr6/onepluspad-2pro-macos 190aa67), the properties and finger layout of the top touch screen's digitizer (UniXNU/
// ShengHidInput 1140614 NativeHidInput.cpp:52-65 touchDescriptor, :297-330 report, :427-468 container properties; BSD-2-Clause-Patent)
// with 5 fingers (the FT5452's max_support_points). Direct touch, not a trackpad. ----
static inline unsigned thor_btm_hw_mode(unsigned mode) {return mode == 4u ? 3u : mode;}
// Native panel coordinates (x 0..1079, y 0..1239; DT touchscreen-size-x 1080 / -y 1240, the scan axes: T54b X row x39..1067 y1..1239)
// to the second display's landscape view 1240 x 1080 through the T47 mount (thor_bcard_native_to_view: view (y, 1079 - x)). map
// (thor-btm-map, default 0): bit 0 mirrors the view's x, bit 1 its y, for a touch axis that runs against the scan axis (not measured).
#define THOR_BTM_NAT_W 1080u
#define THOR_BTM_NAT_H 1240u
#define THOR_BTM_VIEW_W 1240u
#define THOR_BTM_VIEW_H 1080u
static inline void thor_btm_view_of(unsigned map, unsigned x, unsigned y, unsigned *vx, unsigned *vy) {
    if (x >= THOR_BTM_NAT_W) x = THOR_BTM_NAT_W - 1u;
    if (y >= THOR_BTM_NAT_H) y = THOR_BTM_NAT_H - 1u;
    unsigned a = y, b = THOR_BTM_NAT_W - 1u - x;
    if (map & 1u) a = THOR_BTM_VIEW_W - 1u - a;
    if (map & 2u) b = THOR_BTM_VIEW_H - 1u - b;
    *vx = a; *vy = b;
}
// view pixel to the HID logical range 0..32767 (the descriptor's; 0 = the first pixel, 32767 = the last)
#define THOR_BTM_HID_MAX 32767u
static inline unsigned thor_btm_hid_norm(unsigned v, unsigned size) {return v >= size - 1u ? THOR_BTM_HID_MAX : (v * THOR_BTM_HID_MAX + (size - 1u) / 2u) / (size - 1u);}
// Report 3: 5 x {tip (bit 0) | touch valid (bit 1), contact id, X lo/hi, Y lo/hi}, contact count. Fingers down first (by id), then the
// ids that lifted since the last report (tip 0, valid 1, their last position), as NativeHidInput.cpp:313-324.
#define THOR_BTM_HID_ID 3u
#define THOR_BTM_HID_FINGER 6u
#define THOR_BTM_HID_LEN (1u + THOR_BTM_MAX_POINTS * THOR_BTM_HID_FINGER + 1u)   // 32
// Fill r (THOR_BTM_HID_LEN bytes) from the slots; prev: the TB_HID_MASK / _PX / _PY words of the last report (updated). Returns the
// contacts in the report (0: nothing down and nothing lifted, no report due).
static inline unsigned thor_btm_hid_pack(uint8_t *r, const struct thor_btm_slots *s, unsigned map, volatile uint32_t *prev_mask,
                                         volatile uint32_t *px, volatile uint32_t *py) {
    for (unsigned i = 0; i < THOR_BTM_HID_LEN; ++i) r[i] = 0;
    r[0] = THOR_BTM_HID_ID;
    unsigned n = 0;
    const unsigned down = s->active & 0x1fu, lifted = *prev_mask & ~down & 0x1fu;
    for (unsigned pass = 0; pass < 2u; ++pass)
        for (unsigned id = 0; id < THOR_BTM_MAX_POINTS; ++id) {
            const unsigned bit = 1u << id;
            if (!((pass ? lifted : down) & bit)) continue;
            unsigned X, Y;
            if (!pass) {
                unsigned vx, vy;
                thor_btm_view_of(map, s->x[id], s->y[id], &vx, &vy);
                X = thor_btm_hid_norm(vx, THOR_BTM_VIEW_W); Y = thor_btm_hid_norm(vy, THOR_BTM_VIEW_H);
                px[id] = X; py[id] = Y;
            } else {X = px[id] & 0xffffu; Y = py[id] & 0xffffu;}
            uint8_t *f = r + 1u + n * THOR_BTM_HID_FINGER;
            f[0] = (uint8_t)(pass ? 2u : 3u); f[1] = (uint8_t)id;
            f[2] = (uint8_t)X; f[3] = (uint8_t)(X >> 8); f[4] = (uint8_t)Y; f[5] = (uint8_t)(Y >> 8);
            ++n;
        }
    r[THOR_BTM_HID_LEN - 1u] = (uint8_t)n;
    *prev_mask = down;
    return n;
}
#if defined(THOR_BTM_HID_DESCRIPTOR)
// NativeHidInput.cpp:56-65's FINGER_DESC and collection, 5 fingers: Digitizer / Touch Screen, report 3.
#define THOR_BTM_FINGER_DESC \
    0x09,0x22,0xa1,0x02, 0x09,0x42,0x15,0x00,0x25,0x01,0x75,0x01,0x95,0x01,0x81,0x02, 0x09,0x47,0x81,0x02, 0x75,0x06,0x95,0x01,0x81,0x03, \
    0x09,0x51,0x75,0x08,0x95,0x01,0x15,0x00,0x26,0xff,0x00,0x81,0x02, \
    0x05,0x01,0x09,0x30,0x15,0x00,0x26,0xff,0x7f,0x75,0x10,0x95,0x01,0x81,0x02, 0x09,0x31,0x81,0x02, 0x05,0x0d, 0xc0,
static const unsigned char thor_btm_hid_descriptor[] = {
    0x05,0x0d,0x09,0x04,0xa1,0x01,0x85,THOR_BTM_HID_ID,
    THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC THOR_BTM_FINGER_DESC
    0x09,0x54,0x75,0x08,0x95,0x01,0x15,0x00,0x26,0xff,0x00,0x81,0x02,0xc0
};
#endif
// ---- T58: thor-btm-bind=<n> (with thor-btm=4), how the touch screen is tied to the bottom display. The reason is in GopFramebuffer
// NativeLegacySecond.h (nls_bind_keep_uuid, which reads the same argument): WindowServer gives an external display a random UUID.
//   0  T56: the device carries the bottom display's IOMFBUUID; nothing on the display or the event driver
//   1  (default, and any value above 3) the bottom display keeps its IOMFBUUID as WindowServer's display UUID, and displayUUID /
//      DisplayIntegrated are set on the event driver and its interface too (as erhai Nt36536.cpp eventServicePublished)
//   2  diagnosis: as 3 with the TOP display's UUID: touches of the bottom screen act on the top one if only the UUID was wrong
//   3  as 1 without the display's properties
#define THOR_BTM_BIND_DEFAULT 1u
static inline unsigned thor_btm_bind_of(unsigned arg) {return arg > 3u ? THOR_BTM_BIND_DEFAULT : arg;}
static inline int thor_btm_bind_publish(unsigned bind) {return bind != 0u;}
static inline int thor_btm_bind_top(unsigned bind) {return bind == 2u;}
// The chain, THOR_BTM_G_WORDS words at TB_G. States are IOService::getState() (bit 1 registered, bit 2 matched); -1 a property that is absent.
enum {
    THOR_BTM_G_IF_ST, THOR_BTM_G_EV_ST, THOR_BTM_G_UC, THOR_BTM_G_AT, THOR_BTM_G_BI, THOR_BTM_G_DI, THOR_BTM_G_PP, THOR_BTM_G_PU, THOR_BTM_G_ENQ,
    THOR_BTM_G_PV, THOR_BTM_G_DU, THOR_BTM_G_DSP = THOR_BTM_G_DU + 2, THOR_BTM_G_IF = THOR_BTM_G_DSP + 2, THOR_BTM_G_EV = THOR_BTM_G_IF + 7,
    THOR_BTM_G_WHO = THOR_BTM_G_EV + 7, THOR_BTM_G_WORDS = THOR_BTM_G_WHO + 7
};
#define THOR_BTM_G_TEXT 28u   // bytes of a class name / client creator, zero-terminated inside them
// text into n words (4n bytes), always terminated, bytes outside 0x20..0x7e as '?'
static inline void thor_btm_g_text(uint32_t *w, unsigned n, const char *text) {
    for (unsigned i = 0; i < n; ++i) w[i] = 0;
    for (unsigned i = 0; text && text[i] && i + 1u < 4u * n; ++i) {
        const unsigned c = (unsigned char)text[i];
        w[i / 4u] |= (uint32_t)(c < 0x20u || c > 0x7eu ? '?' : c) << (8u * (i % 4u));
    }
}
// The number after the key "EnqueueEventCount" in a serialized DebugState (IOHIDEventServiceUserClient.cpp serializeDebugState:
// <key>EnqueueEventCount</key><integer size="64" ID="3">0x2a</integer>); 0 when absent (the kernel leaves out a zero count).
static inline uint32_t thor_btm_enq_of(const char *t) {
    static const char key[] = "EnqueueEventCount</key>";
    for (; t && *t; ++t) {
        unsigned i = 0;
        while (key[i] && t[i] == key[i]) ++i;
        if (key[i]) continue;
        t += i;
        while (*t && *t != '>') ++t;
        if (t[0] != '>' || t[1] != '0' || t[2] != 'x') return 0u;
        uint64_t v = 0;
        for (t += 3; ; ++t) {
            const unsigned c = (unsigned char)*t;
            const unsigned d = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10u : 16u;
            if (d > 15u) break;
            v = v << 4 | d;
        }
        return v > 0xffffffffu ? 0xffffffffu : (uint32_t)v;
    }
    return 0u;
}
// G: bind, interface class:state > event service class:state, its user clients and the last one's creator, ms first seen.
// U: on the event service Built-In, DisplayIntegrated, usage pair, displayUUID; events queued to its clients; on the bottom display
// IOMFBUUID and pv (bit 0 ParavirtDisplayPrefs, bit 1 IOClassNameOverride).
#define THOR_BTM_G_FMT "[thor btm] G bind=%u if=%.27s:%x ev=%.27s:%x uc=%u by=%.27s at=%u"
#define THOR_BTM_U_FMT "[thor btm] U bi=%d di=%d pu=%x/%x du=%.8s enq=%u dsp=%.8s pv=%x"
// T row (thor-btm=4): HID state, ms published, reports sent / refused, unchanged frames, orientation, UUID head, the last native x, y
// and the HID X, Y, the most contacts in one report.
#define THOR_BTM_T_FMT "[thor btm] T hid=%d t=%u sent=%u fail=%u same=%u map=%u uuid=%.8s last=%u,%u>%u,%u maxc=%u"
#endif
