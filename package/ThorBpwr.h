// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor bottom panel power, round B2 (thor-bdisp=2, ThorBpwr.cpp): the pure part. Window table, the ordered store list (TLMM
// 70/143/133 and the three L13B requests), the TLMM sequence guard, the RSC store guard, the plan that runs the list over callbacks,
// the native_thor_bpwr[] layout, the verdict and the "[thor bdisp] B2" rows. No kernel headers, no device access. Host-tested by
// ThorBpwrTests.cpp. C and C++ (BootLog.c includes it with THOR_BPWR_ROWS for the row writer).
// Approval: the device owner 2026-12-17 Q6-2 (docs/thor-bottom-display-plan.md section 4, round B2): raise TLMM 70 (vdd_disp_1v8) and 143
// (vdd_disp2_2v8), vote L13B at its DT voltage 3.0 V, operate the panel reset 133. No DSI/panel command (the panel stays dark), rails
// held about 2 s, then reset low and every rail off.
// Sources:
//   PLAN  = projects/s9-unixnu/docs/thor-bottom-display-plan.md 1.3 (reset polarity), 3 (write classes), 4 (B2).
//   PANEL = ref/thor-bottom/panel-chipwealth-ch13726a.c: supplies vdd1v2/vddio/vdd/avdd :21-26 (bulk, no order), ch13726a_reset
//           :51-58 (logical 0,1,0 with usleep_range(10000, 11000) after each; reset-gpios ACTIVE_LOW, so physical high, low, high),
//           prepare :102-129 (regulators, reset, init), unprepare :131-139 (reset asserted = physical low, then regulators off).
//   DT    = hw/thor/thor-live.dts: vdd-disp-1v8 regulator-fixed gpio 0x46 (70) active high :8455-8463, vdd-disp2-2v8 gpio 0x8f (143)
//           :8475-8483; ldo13 vreg_l13b_3p0 min = max 3000000 uV, initial-mode 3 (HPM) :6027-6035; dsi-p-rst-active gpio133 gpio
//           drive 8 bias-disable :5474-5480.
//   ARM   = Armada /sys/kernel/debug/gpio + /dev/mem (hw/thor/probe2/linux-bottom-20261216.txt:70-91): bottom off "70:201/0 133:2c0/0
//           143:201/0"; B0 lit (PLAN "B0 done"): 70/133/143 out high; regulator_summary lit vreg_l13b_3p0 use 1 3000 mV
//           (btmdisp/linux-btmdisp-ON-probe-btm4-20261217.txt:4276), off use 0 (linux-btmdisp-raw4.txt:4194).
//   MAC   = T13 handover dump under macOS (hw/thor/probe2/T13): 70:1/0 133:1/0 143:1/0 (GPIO input, pull-down, low).
//   CMDDB = Thor cmd-db (Linux debugfs, docs/thor-input-next-plan.md:305): ldob13 0x41700.
//   RPMH  = the T12/T14 thor-input vote path (ThorInputProbe.cpp railRequest/rscStore, ThorInputBoard.h thor_in_rsc_store_ok): active
//           TCS 2 of apps RSC DRV 2 (0x17a20000, TCS block +0xd00), one command per request with response, TCS idle before, poll for
//           IRQ_STATUS bit 2 or CMD_STATUS completed, then qcom_rpmh_finish. Acked on Thor for ldob15/ldob12 (T12) and ldob14 (T14).
//           qcom-rpmh-regulator.c VRM offsets: voltage +0 (mV), enable +4.
#ifndef THOR_BPWR_H
#define THOR_BPWR_H
#include <stdint.h>
#include "QcomRpmh.h"
#ifndef THOR_BPWR_CONST
#define THOR_BPWR_CONST
#endif

// ---- Windows. Read-write: the three TLMM pin pages and the RSC DRV 2 window. Read-only: the cmd-db (copied once). ----
enum {THOR_BPWR_W_T70, THOR_BPWR_W_T143, THOR_BPWR_W_T133, THOR_BPWR_W_RSC, THOR_BPWR_W_RW, THOR_BPWR_W_DB = THOR_BPWR_W_RW, THOR_BPWR_NWIN};
#define THOR_BPWR_TLMM_BASE 0x0f100000ULL
#define THOR_BPWR_NPINS 3u
#define THOR_BPWR_PIN_LIST 70u, 143u, 133u   // windows 0..2, in this order (vdd_disp_1v8, vdd_disp2_2v8, panel reset)
#define THOR_BPWR_PIN_PAGE(p) (THOR_BPWR_TLMM_BASE + 0x1000ULL * (p))
static const unsigned thor_bpwr_pin[THOR_BPWR_NPINS] THOR_BPWR_CONST = {THOR_BPWR_PIN_LIST};
static const uint64_t thor_bpwr_win_phys[THOR_BPWR_NWIN] THOR_BPWR_CONST = {THOR_BPWR_PIN_PAGE(70u), THOR_BPWR_PIN_PAGE(143u),
                                                                         THOR_BPWR_PIN_PAGE(133u), 0x17a20000ULL, 0x81c60000ULL};
static const uint32_t thor_bpwr_win_bytes[THOR_BPWR_NWIN] THOR_BPWR_CONST = {0x1000u, 0x1000u, 0x1000u, 0x10000u, 0x20000u};
static inline int thor_bpwr_win_rw(unsigned w) {return w < THOR_BPWR_W_RW;}
#define THOR_BPWR_RESERVED_FIRST 32u     // DT gpio-reserved-ranges <32 8>: never mapped
#define THOR_BPWR_RESERVED_LAST 39u
// TLMM: CTL +0 (pull 1:0, func 5:2, drive 8:6, OE 9), IO +4 (bit 0 in, bit 1 out).
#define THOR_BPWR_CTL 0x0u
#define THOR_BPWR_IO 0x4u
#define THOR_BPWR_CTL_RAIL 0x201u        // OE, GPIO, 2 mA, pull-down: ARM 70/143 "201"
#define THOR_BPWR_CTL_RESET 0x2c0u       // OE, GPIO, 8 mA, no pull: ARM 133 "2c0" (DT dsi-p-rst-active)
#define THOR_BPWR_IO_HIGH 0x2u
#define THOR_BPWR_IO_LOW 0x0u
static inline unsigned thor_bpwr_func(uint32_t ctl) {return (ctl >> 2) & 0xfu;}
// RSC / cmd-db.
#define THOR_BPWR_RSC_TCS_BLOCK 0xd00u
#define THOR_BPWR_CMD_DB_BYTES 0x20000u
#define THOR_BPWR_TCS 2u                  // active TCS 2, as thor-input's rail votes (0: WiFi, 1: ADSP proxy votes; both off on Thor)
#define THOR_BPWR_L13_ADDR 0x41700u       // CMDDB ldob13; nothing is sent unless the run-time lookup gives exactly this
#define THOR_BPWR_VRM_SLAVE 4u
#define THOR_BPWR_VOLTAGE 0x0u            // VRM request offsets
#define THOR_BPWR_ENABLE 0x4u
#define THOR_BPWR_L13_MV 3000u            // DT min = max
#define THOR_BPWR_RSC_MSGID 0x10108u      // QcomRpmh.c MSGID_WRITE_RESPONSE
#define THOR_BPWR_RSC_CTL_ACTIVE (1u << 16)
#define THOR_BPWR_RSC_CTL_TRIGGER (1u << 24)
#define THOR_BPWR_RSC_CMD_ISSUED (1u << 8)
#define THOR_BPWR_RSC_CMD_COMPL (1u << 16)
#define THOR_BPWR_POLL_MS 100u            // per request
#define THOR_BPWR_IDLE_US 5000u           // TCS 2 must read idle within this before each request
static const char thor_bpwr_l13_name[8] THOR_BPWR_CONST = "ldob13";
static inline int thor_bpwr_l13_address_ok(uint32_t address) {
    return address == THOR_BPWR_L13_ADDR && ((address >> 16) & 7u) == THOR_BPWR_VRM_SLAVE && !(address & 0xffu);
}

// ---- The ordered store list. TLMM entries are stores; RPMH entries are one RPMh request each (offset from ldob13, value). ----
// Steps 0..10 bring the panel's supplies up and pulse the reset (PANEL prepare without the init); 11..14 are the teardown (PANEL
// unprepare: reset asserted, then supplies off, in reverse order). delay_us follows each step. needs: a teardown step runs only when
// that earlier step went out (stored, or for RPMH sent).
enum {THOR_BPWR_K_TLMM, THOR_BPWR_K_RPMH};
struct thor_bpwr_step {uint8_t kind, w, off; int8_t needs; uint32_t value, delay_us;};
#define THOR_BPWR_NSTEP 15u
#define THOR_BPWR_RELEASE 10u             // the reset release: the hold is measured from it
#define THOR_BPWR_TEAR 11u                // first teardown step
#define THOR_BPWR_HOLD_MS 2000u
#define THOR_BPWR_AFTER_MS 1000u          // last touch sample this long after the end readback
#define THOR_BPWR_START_MS 40000u
static const struct thor_bpwr_step thor_bpwr_seq[THOR_BPWR_NSTEP] THOR_BPWR_CONST = {
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_LOW, 0u},         //  0 reset held: output low (ARM off state)
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RESET, 1000u},  //  1
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 0u},          //  2 vddio (vdd_disp_1v8)
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RAIL, 1000u},     //  3
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_VOLTAGE, -1, THOR_BPWR_L13_MV, 0u},      //  4 vdd (L13B) 3000 mV
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, -1, 1u, 1000u},                  //  5 L13B enable
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 0u},         //  6 avdd (vdd_disp2_2v8)
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_CTL, -1, THOR_BPWR_CTL_RAIL, 10000u},   //  7 then 10 ms
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 10000u},     //  8 reset H, 10 ms (PANEL :53-54)
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_LOW, 10000u},      //  9 L, 10 ms
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, -1, THOR_BPWR_IO_HIGH, 10000u},     // 10 H (released), 10 ms; hold 2 s
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T133, THOR_BPWR_IO, 1, THOR_BPWR_IO_LOW, 1000u},        // 11 reset asserted (low)
    {THOR_BPWR_K_RPMH, THOR_BPWR_W_RSC, THOR_BPWR_ENABLE, 5, 0u, 1000u},                   // 12 L13B disable
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T143, THOR_BPWR_IO, 6, THOR_BPWR_IO_LOW, 1000u},        // 13 avdd off
    {THOR_BPWR_K_TLMM, THOR_BPWR_W_T70, THOR_BPWR_IO, 2, THOR_BPWR_IO_LOW, 10000u},        // 14 vddio off; 10 ms before the readback
};
static const char thor_bpwr_step_name[THOR_BPWR_NSTEP][12] THOR_BPWR_CONST = {
    "133 io 0", "133 ctl 2c0", "70 io 2", "70 ctl 201", "l13b 3000mV", "l13b en 1", "143 io 2", "143 ctl 201", "133 io 2", "133 io 0",
    "133 io 2", "133 io 0", "l13b en 0", "143 io 0", "70 io 0"};
// The sequence guard. Entry step, with exactly its (kind, w, off, value), is admitted only when it is entry *next of the list, or a
// teardown entry (step >= THOR_BPWR_TEAR) after *next: an on-phase failure jumps straight to the teardown. The caller names the step
// because the tuple alone is ambiguous (the pulse's low, step 9, and the teardown's reset low, step 11, are the same store). Between
// *next and step, a TLMM teardown entry may be passed over only when the step it undoes was never admitted (*done: bit per admitted
// entry), so a rail that went up is switched off in the list's order; the RPMh disable may be passed over (its enable may have been
// admitted and then not sent). Each entry at most once, nothing goes back. mode must be 2. *next becomes step + 1.
static inline int thor_bpwr_seq_take(unsigned *next, uint32_t *done, unsigned step, unsigned kind, unsigned w, uint32_t off, uint32_t value,
                                     unsigned mode) {
    if (mode != 2u || step >= THOR_BPWR_NSTEP || step < *next) return 0;
    const struct thor_bpwr_step *s = &thor_bpwr_seq[step];
    if (s->kind != kind || s->w != w || s->off != off || s->value != value) return 0;
    if (step != *next && step < THOR_BPWR_TEAR) return 0;
    for (unsigned j = *next > THOR_BPWR_TEAR ? *next : THOR_BPWR_TEAR; j < step; ++j)
        if (thor_bpwr_seq[j].kind == THOR_BPWR_K_TLMM && thor_bpwr_seq[j].needs >= 0 && ((*done >> (unsigned)thor_bpwr_seq[j].needs) & 1u)) return 0;
    *next = step + 1u;
    *done |= 1u << step;
    return 1;
}
// The three requests the probe may send, as (command address, data).
static inline int thor_bpwr_vote_ok(uint32_t cmd_address, uint32_t cmd_value) {
    return (cmd_address == THOR_BPWR_L13_ADDR + THOR_BPWR_VOLTAGE && cmd_value == THOR_BPWR_L13_MV) ||
           (cmd_address == THOR_BPWR_L13_ADDR + THOR_BPWR_ENABLE && (cmd_value == 1u || cmd_value == 0u));
}
// Every RSC store, as an offset in the DRV window and a value: only what qcom_rpmh_active_request (one command) and qcom_rpmh_finish
// produce for TCS 2, with the command's address and data equal to the open request, which must be one of the three votes.
static inline int thor_bpwr_rsc_store_ok(const QcomRscLayout *l, uint32_t win_off, uint32_t value, uint32_t cmd_address, uint32_t cmd_value) {
    if (win_off < THOR_BPWR_RSC_TCS_BLOCK || (win_off & 3u) || (uint64_t)win_off + 4u > 0x10000u) return 0;
    if (!thor_bpwr_vote_ok(cmd_address, cmd_value)) return 0;
    const uint32_t off = win_off - THOR_BPWR_RSC_TCS_BLOCK, base = l->tcs_stride * THOR_BPWR_TCS;
    if (off == l->irq_clear) return value == (1u << THOR_BPWR_TCS);
    if (off == base + l->control) return value == 0 || value == THOR_BPWR_RSC_CTL_ACTIVE || value == (THOR_BPWR_RSC_CTL_ACTIVE | THOR_BPWR_RSC_CTL_TRIGGER);
    if (off == base + l->wait_for_cmpl) return value == 1u;
    if (off == base + l->cmd_enable) return value == 0 || value == 1u;
    if (off == base + l->cmd_msgid) return value == THOR_BPWR_RSC_MSGID;
    if (off == base + l->cmd_addr) return value == cmd_address;
    if (off == base + l->cmd_data) return value == cmd_value;
    return 0;
}
// TCS 2 registers in the DRV window (read only for the readback rows).
static inline uint32_t thor_bpwr_tcs(const QcomRscLayout *l, uint32_t reg) {return THOR_BPWR_RSC_TCS_BLOCK + l->tcs_stride * THOR_BPWR_TCS + reg;}
static inline uint32_t thor_bpwr_cmd_status(const QcomRscLayout *l) {return thor_bpwr_tcs(l, l->cmd_data + 4u);}   // CMD_STATUS of command 0
// One request's result word, the same bits as ThorInputBoard.h thor_in_rail_req_word (host test: identical): tenths of a millisecond
// polled (capped 0xfff), bit 12 TCS 2 IRQ_STATUS seen, 13 completed, 14 issued, 15 sent (every store of the request went out), 16 the
// completed bit was already set before the trigger and never read clear (stale). Done (the AOP's ack) = bit 12, or bit 13 without 16.
#define THOR_BPWR_RQ_IRQ (1u << 12)
#define THOR_BPWR_RQ_COMPL (1u << 13)
#define THOR_BPWR_RQ_ISSUED (1u << 14)
#define THOR_BPWR_RQ_SENT (1u << 15)
#define THOR_BPWR_RQ_STALE (1u << 16)
static inline uint32_t thor_bpwr_req_word(uint32_t us, int irq, uint32_t cmd_status, int sent, uint32_t status_before_trigger) {
    const uint32_t t = us / 100u > 0xfffu ? 0xfffu : us / 100u;
    return t | (irq ? THOR_BPWR_RQ_IRQ : 0) | (cmd_status & THOR_BPWR_RSC_CMD_COMPL ? THOR_BPWR_RQ_COMPL : 0) |
           (cmd_status & THOR_BPWR_RSC_CMD_ISSUED ? THOR_BPWR_RQ_ISSUED : 0) | (sent ? THOR_BPWR_RQ_SENT : 0) |
           (status_before_trigger & THOR_BPWR_RSC_CMD_COMPL ? THOR_BPWR_RQ_STALE : 0);
}
static inline int thor_bpwr_req_done(uint32_t word) {
    return (word & THOR_BPWR_RQ_IRQ) || ((word & THOR_BPWR_RQ_COMPL) && !(word & THOR_BPWR_RQ_STALE));
}

// ---- native_thor_bpwr[] layout ([thor bdisp] B2 rows, BootLog.c). ----
#define THOR_BPWR_NSTAGE 3u               // pin/TCS readbacks: 0 before, 1 end of the hold, 2 after the teardown
#define THOR_BPWR_NTOUCH 4u               // touch samples: before, hold, end, end + THOR_BPWR_AFTER_MS
#define THOR_BPWR_TOUCH_WORDS 6u          // uptime ms, thor-btm state, frames, failed frames, bus errors, timeouts
enum {THOR_BPWR_T_STATUS, THOR_BPWR_T_IRQ, THOR_BPWR_T_CONTROL, THOR_BPWR_T_ENABLE, THOR_BPWR_T_ADDR, THOR_BPWR_T_DATA, THOR_BPWR_T_CMDST,
      THOR_BPWR_TCS_WORDS};
enum {
    TBP_STATE,       // 0 never ran; 1 started; 2 pins read; 3 on (steps 0..10 done); 4 hold read back; 5 done; negative: stopped (see S row)
    TBP_T_MS, TBP_FLAGS, TBP_REF, TBP_REF_LAST, TBP_NEXT, TBP_MAGIC, TBP_ADDR, TBP_AUX, TBP_DRV, TBP_HOLD_US, TBP_SNAP_US, TBP_FAIL_STEP,
    TBP_PIN,                                                     // 3 stages x 3 pins x {CTL, IO}
    TBP_PIN_US = TBP_PIN + 2 * THOR_BPWR_NSTAGE * THOR_BPWR_NPINS, // 3 stage uptimes (us, low 32 bits)
    TBP_STEP = TBP_PIN_US + THOR_BPWR_NSTAGE,                     // 15 steps x {uptime us (0: not run), result}
    TBP_TCS = TBP_STEP + 2 * THOR_BPWR_NSTEP,                     // 3 stages x THOR_BPWR_TCS_WORDS
    TBP_TOUCH = TBP_TCS + THOR_BPWR_NSTAGE * THOR_BPWR_TCS_WORDS, // 4 samples x THOR_BPWR_TOUCH_WORDS
    TBP_WORDS_USED = TBP_TOUCH + THOR_BPWR_NTOUCH * THOR_BPWR_TOUCH_WORDS
};
#define THOR_BPWR_WORDS 128u
// TBP_FLAGS.
#define THOR_BPWR_F_MAPPED 0x001u
#define THOR_BPWR_F_DB 0x002u             // cmd-db magic and ldob13 found
#define THOR_BPWR_F_ADDR 0x004u           // ldob13 = THOR_BPWR_L13_ADDR
#define THOR_BPWR_F_ON 0x008u             // steps 0..10 all went out (RPMh acked)
#define THOR_BPWR_F_HOLD 0x010u           // the hold callback ran
#define THOR_BPWR_F_OFF 0x020u            // every teardown step that was due went out (RPMh acked)
#define THOR_BPWR_F_EARLY 0x040u          // an on-phase step failed: teardown at once, no hold
#define THOR_BPWR_F_NOLOCK 0x080u         // the TCS 2 owner lock was not available
#define THOR_BPWR_F_BUSY 0x100u           // TCS 2 not idle within THOR_BPWR_IDLE_US
#define THOR_BPWR_F_PRE 0x200u            // a pin was not a GPIO at the start: stopped before any store
// Step result words. TLMM: R_OK or R_REFUSED | the IO of 70/143/133 read just after (thor_bpwr_iopack). RPMH: the request word.
#define THOR_BPWR_R_OK 0x10000u
#define THOR_BPWR_R_REFUSED 0x20000u
static inline uint32_t thor_bpwr_iopack(uint32_t io70, uint32_t io143, uint32_t io133) {
    return (io70 & 3u) | (io143 & 3u) << 4 | (io133 & 3u) << 8;
}

// ---- The plan: the list run over callbacks (ThorBpwr.cpp: the guarded store, the RPMh request, window reads, IOSleep/IODelay). ----
struct thor_bpwr_ops {
    int (*store)(void *ctx, unsigned step, unsigned w, uint32_t off, uint32_t value);   // list entry step, a TLMM store through the guard
    uint32_t (*vote)(void *ctx, unsigned step, uint32_t off, uint32_t value);           // list entry step, one ldob13 request; its word
    uint32_t (*read)(void *ctx, unsigned w, uint32_t off);
    uint32_t (*now_us)(void *ctx);
    void (*sleep_us)(void *ctx, uint32_t us);
    void (*observe)(void *ctx, unsigned stage);                         // touch sample stage 0..3; TCS readback for stages 0..2
    void (*hold)(void *ctx);                                            // once during the hold (the display snapshot)
};
static inline void thor_bpwr_pins(const struct thor_bpwr_ops *o, void *ctx, volatile uint32_t *k, unsigned stage) {
    for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p) {
        k[TBP_PIN + 2u * (THOR_BPWR_NPINS * stage + p)] = o->read(ctx, p, THOR_BPWR_CTL);
        k[TBP_PIN + 2u * (THOR_BPWR_NPINS * stage + p) + 1u] = o->read(ctx, p, THOR_BPWR_IO);
    }
    k[TBP_PIN_US + stage] = o->now_us(ctx);
}
// One step: stores or votes, records uptime and result. Returns 1 when it went out (TLMM stored; RPMH acked) and *sent when an RPMH
// request went out at all.
static inline int thor_bpwr_step_run(const struct thor_bpwr_ops *o, void *ctx, volatile uint32_t *k, unsigned i, int *sent) {
    const struct thor_bpwr_step *s = &thor_bpwr_seq[i];
    const uint32_t t = o->now_us(ctx);
    uint32_t r;
    int ok;
    if (s->kind == THOR_BPWR_K_TLMM) {
        ok = o->store(ctx, i, s->w, s->off, s->value) != 0;
        r = (ok ? THOR_BPWR_R_OK : THOR_BPWR_R_REFUSED) |
            thor_bpwr_iopack(o->read(ctx, THOR_BPWR_W_T70, THOR_BPWR_IO), o->read(ctx, THOR_BPWR_W_T143, THOR_BPWR_IO),
                             o->read(ctx, THOR_BPWR_W_T133, THOR_BPWR_IO));
        *sent = ok;
    } else {
        r = o->vote(ctx, i, s->off, s->value);
        ok = thor_bpwr_req_done(r);
        *sent = (r & THOR_BPWR_RQ_SENT) != 0;
    }
    k[TBP_STEP + 2u * i] = t ? t : 1u;
    k[TBP_STEP + 2u * i + 1u] = r;
    return ok;
}
// The whole round. Returns k[TBP_STATE].
static inline int thor_bpwr_plan(const struct thor_bpwr_ops *o, void *ctx, volatile uint32_t *k) {
    thor_bpwr_pins(o, ctx, k, 0);
    o->observe(ctx, 0);
    for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p)
        if (thor_bpwr_func(k[TBP_PIN + 2u * p]) != 0u) {
            k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_PRE;
            k[TBP_STATE] = (uint32_t)-20;
            return -20;
        }
    k[TBP_STATE] = 2;
    int went[THOR_BPWR_NSTEP] = {0};
    int failed = -1;
    uint32_t release = 0;
    for (unsigned i = 0; i < THOR_BPWR_TEAR; ++i) {
        int sent = 0;
        const int ok = thor_bpwr_step_run(o, ctx, k, i, &sent);
        went[i] = sent;
        if (!ok) {failed = (int)i; break;}
        if (i == THOR_BPWR_RELEASE) release = k[TBP_STEP + 2u * i];
        if (thor_bpwr_seq[i].delay_us) o->sleep_us(ctx, thor_bpwr_seq[i].delay_us);
    }
    if (failed < 0) {
        k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_ON;
        k[TBP_STATE] = 3;
        const uint32_t h0 = o->now_us(ctx);
        o->hold(ctx);
        k[TBP_SNAP_US] = o->now_us(ctx) - h0;
        k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_HOLD;
        const uint32_t elapsed = o->now_us(ctx) - release;
        if (elapsed < THOR_BPWR_HOLD_MS * 1000u) o->sleep_us(ctx, THOR_BPWR_HOLD_MS * 1000u - elapsed);
        k[TBP_HOLD_US] = o->now_us(ctx) - release;
        thor_bpwr_pins(o, ctx, k, 1);
        o->observe(ctx, 1);
        k[TBP_STATE] = 4;
    } else {
        k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_EARLY;
        k[TBP_FAIL_STEP] = (uint32_t)failed;
    }
    int off = 1;
    for (unsigned i = THOR_BPWR_TEAR; i < THOR_BPWR_NSTEP; ++i) {
        if (!went[(unsigned)thor_bpwr_seq[i].needs]) continue;
        int sent = 0;
        if (!thor_bpwr_step_run(o, ctx, k, i, &sent)) off = 0;
        went[i] = sent;
        if (thor_bpwr_seq[i].delay_us) o->sleep_us(ctx, thor_bpwr_seq[i].delay_us);
    }
    if (off) k[TBP_FLAGS] = k[TBP_FLAGS] | THOR_BPWR_F_OFF;
    thor_bpwr_pins(o, ctx, k, 2);
    o->observe(ctx, 2);
    o->sleep_us(ctx, THOR_BPWR_AFTER_MS * 1000u);
    o->observe(ctx, 3);
    k[TBP_STATE] = failed < 0 ? 5u : (uint32_t)(-30 - failed);
    return (int)k[TBP_STATE];
}

// ---- Verdict. on: at the end of the hold the three pins are outputs reading high with the written CTL; off: after the teardown they read
// low with the same CTL; ack: the AOP acked 3000 mV, enable and disable; touch: 1 frames kept coming (across the hold and the last
// second) with no new failures across the four samples, 0 they stopped or failed, 2 thor-btm not in its frame loop at some sample (not judged, so no pass).
// pass = on && off && ack == 7 && ref == 0 && touch == 1. ----
enum {TBPV_PASS, TBPV_ON, TBPV_OFF, TBPV_ACK, TBPV_TOUCH, TBPV_WORDS};
#define THOR_BPWR_BTM_LOOP 4u              // ThorBtm.h TB_STATE 4: frame loop
static inline void thor_bpwr_verdict(const volatile uint32_t *k, uint32_t *v) {
    static const uint32_t ctl[THOR_BPWR_NPINS] THOR_BPWR_CONST = {THOR_BPWR_CTL_RAIL, THOR_BPWR_CTL_RAIL, THOR_BPWR_CTL_RESET};
    uint32_t on = k[TBP_STATE] == 5u || k[TBP_STATE] == 4u, off = k[TBP_STATE] == 5u;
    for (unsigned p = 0; p < THOR_BPWR_NPINS; ++p) {
        const volatile uint32_t *h = k + TBP_PIN + 2u * (THOR_BPWR_NPINS * 1u + p), *e = k + TBP_PIN + 2u * (THOR_BPWR_NPINS * 2u + p);
        if ((h[0] & 0x3ffu) != ctl[p] || (h[1] & 3u) != 3u) on = 0;
        if ((e[0] & 0x3ffu) != ctl[p] || (e[1] & 3u) != 0u) off = 0;
    }
    if (!(k[TBP_FLAGS] & THOR_BPWR_F_OFF)) off = 0;
    uint32_t ack = 0;
    static const unsigned req[3] THOR_BPWR_CONST = {4u, 5u, 12u};
    for (unsigned r = 0; r < 3; ++r) if (k[TBP_STEP + 2u * req[r]] && thor_bpwr_req_done(k[TBP_STEP + 2u * req[r] + 1u])) ack |= 1u << r;
    uint32_t touch = 1;
    for (unsigned s = 0; s < THOR_BPWR_NTOUCH; ++s) if (k[TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * s + 1u] != THOR_BPWR_BTM_LOOP) touch = 2;
    // Frames must advance across the hold (sample 0 -> 1, about 2 s) and across the last second (2 -> 3); 1 -> 2 is only the ~25 ms
    // teardown, shorter than two frames, so only its failures count. Failed frames must not grow anywhere.
    if (touch == 1)
        for (unsigned s = 1; s < THOR_BPWR_NTOUCH; ++s) {
            const volatile uint32_t *a = k + TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * (s - 1u), *b = a + THOR_BPWR_TOUCH_WORDS;
            if ((s != 2u && b[2] == a[2]) || b[3] != a[3]) touch = 0;
        }
    v[TBPV_ON] = on; v[TBPV_OFF] = off; v[TBPV_ACK] = ack; v[TBPV_TOUCH] = touch;
    v[TBPV_PASS] = on && off && ack == 7u && k[TBP_REF] == 0 && touch == 1u;
}

// ---- Rows ("[thor bdisp] B2 ...", tag "thor bdisp"). Every row under 240 characters (ThorBpwrTests.cpp). ----
// S: state, start ms, flags (THOR_BPWR_F_*), refused stores / last refused (window << 16 | offset), sequence index reached, failed step
//    (-1 none), cmd-db magic, ldob13 address from cmd-db, its aux data (first 16-bit word | count << 16: the PMIC SID/peripheral, logged
//    only; the PMIC itself is not read), RSC DRV id, hold (s.ms from the reset release to the hold readback), snapshot h duration (s.ms).
// P0/Ph/Pe: uptime s.us, pin:CTL/IO before, at the end of the hold, after the teardown (the format of scripts/thor-pin-state.sh dump).
// E00..E14: uptime s.us of the step (or "--" not run), its name, result (TLMM: 10000 stored / 20000 refused | IO 70 | 143 << 4 |
//    133 << 8 read just after; RPMh: request word, ThorInputBoard.h bits: 1000 irq 2000 completed 4000 issued 8000 sent 10000 stale).
// R0/Rh/Re: TCS 2 DRV status (bit 0 idle), IRQ_STATUS, CONTROL, CMD_ENABLE, command 0 ADDR/DATA/STATUS (the last request).
// T0..T3: touch sample (before, end of the hold, after the teardown, 1 s later): uptime s.ms, thor-btm state (4 = frame loop), frames,
//    failed frames, bus errors, timeouts (native_thor_btm, read only).
// V: pass, on, off, acks (bit 0 3000 mV, 1 enable, 2 disable), touch (1 ok, 0 stopped or failed, 2 not running).
#define THOR_BPWR_S_FMT "[thor bdisp] B2 S st=%d t=%u fl=%x ref=%u/%x next=%u fail=%d db=%x l13b=%x aux=%x drv=%x hold=%u.%03u snap=%u.%03u"
#define THOR_BPWR_P_FMT "[thor bdisp] B2 P%c t=%u.%06u 70:%x/%x 143:%x/%x 133:%x/%x"
#define THOR_BPWR_E_FMT "[thor bdisp] B2 E%02u t=%u.%06u %s r=%x"
#define THOR_BPWR_E_SKIP "[thor bdisp] B2 E%02u -- %s"
#define THOR_BPWR_R_FMT "[thor bdisp] B2 R%c st=%x irq=%x ctl=%x en=%x cmd=%x/%x/%x"
#define THOR_BPWR_T_FMT "[thor bdisp] B2 T%u t=%u.%03u st=%d fr=%u fail=%u berr=%u tmo=%u"
#define THOR_BPWR_V_FMT "[thor bdisp] B2 V pass=%u on=%u off=%u ack=%x touch=%u"
static const char thor_bpwr_stage_letter[THOR_BPWR_NSTAGE + 1u] THOR_BPWR_CONST = "0he";

#ifdef THOR_BPWR_ROWS
#ifndef THOR_BPWR_SN
#define THOR_BPWR_SN snprintf
#endif
typedef void (*thor_bpwr_emit_fn)(void *ctx, const char *row, unsigned size);
static inline void thor_bpwr_rows(const volatile uint32_t *k, thor_bpwr_emit_fn emit, void *ctx) {
    char row[240];
    if (!k[TBP_STATE]) return;
    THOR_BPWR_SN(row, sizeof row, THOR_BPWR_S_FMT, (int)k[TBP_STATE], k[TBP_T_MS], k[TBP_FLAGS], k[TBP_REF], k[TBP_REF_LAST], k[TBP_NEXT],
                 k[TBP_FLAGS] & THOR_BPWR_F_EARLY ? (int)k[TBP_FAIL_STEP] : -1, k[TBP_MAGIC], k[TBP_ADDR], k[TBP_AUX], k[TBP_DRV], k[TBP_HOLD_US] / 1000000u,
                 k[TBP_HOLD_US] / 1000u % 1000u, k[TBP_SNAP_US] / 1000000u, k[TBP_SNAP_US] / 1000u % 1000u);
    emit(ctx, row, sizeof row);
    for (unsigned s = 0; s < THOR_BPWR_NSTAGE; ++s) {
        if (!k[TBP_PIN_US + s]) continue;
        const volatile uint32_t *p = k + TBP_PIN + 2u * THOR_BPWR_NPINS * s;
        THOR_BPWR_SN(row, sizeof row, THOR_BPWR_P_FMT, thor_bpwr_stage_letter[s], k[TBP_PIN_US + s] / 1000000u, k[TBP_PIN_US + s] % 1000000u,
                     p[0], p[1], p[2], p[3], p[4], p[5]);
        emit(ctx, row, sizeof row);
    }
    for (unsigned i = 0; i < THOR_BPWR_NSTEP; ++i) {
        const uint32_t t = k[TBP_STEP + 2u * i];
        if (t) THOR_BPWR_SN(row, sizeof row, THOR_BPWR_E_FMT, i, t / 1000000u, t % 1000000u, thor_bpwr_step_name[i], k[TBP_STEP + 2u * i + 1u]);
        else THOR_BPWR_SN(row, sizeof row, THOR_BPWR_E_SKIP, i, thor_bpwr_step_name[i]);
        emit(ctx, row, sizeof row);
    }
    for (unsigned s = 0; s < THOR_BPWR_NSTAGE; ++s) {
        if (!k[TBP_PIN_US + s]) continue;
        const volatile uint32_t *r = k + TBP_TCS + THOR_BPWR_TCS_WORDS * s;
        THOR_BPWR_SN(row, sizeof row, THOR_BPWR_R_FMT, thor_bpwr_stage_letter[s], r[THOR_BPWR_T_STATUS], r[THOR_BPWR_T_IRQ], r[THOR_BPWR_T_CONTROL],
                     r[THOR_BPWR_T_ENABLE], r[THOR_BPWR_T_ADDR], r[THOR_BPWR_T_DATA], r[THOR_BPWR_T_CMDST]);
        emit(ctx, row, sizeof row);
    }
    for (unsigned s = 0; s < THOR_BPWR_NTOUCH; ++s) {
        const volatile uint32_t *t = k + TBP_TOUCH + THOR_BPWR_TOUCH_WORDS * s;
        if (!t[0]) continue;
        THOR_BPWR_SN(row, sizeof row, THOR_BPWR_T_FMT, s, t[0] / 1000u, t[0] % 1000u, (int)t[1], t[2], t[3], t[4], t[5]);
        emit(ctx, row, sizeof row);
    }
    uint32_t v[TBPV_WORDS];
    thor_bpwr_verdict(k, v);
    THOR_BPWR_SN(row, sizeof row, THOR_BPWR_V_FMT, v[TBPV_PASS], v[TBPV_ON], v[TBPV_OFF], v[TBPV_ACK], v[TBPV_TOUCH]);
    emit(ctx, row, sizeof row);
}
#endif
#endif
