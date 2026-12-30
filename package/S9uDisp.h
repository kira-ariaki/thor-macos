/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * S9U syssleep1 (ss1a / B4b124, ss1b / B4b125): panel off / on for the ana38407 OLED over the DSI0 command DMA, and the DCS get_power_mode
 * read. Plain C, no XNU headers: mac-gpu/syssleep1/b/test/disptest.c builds it as is. AppleARMBacklight.cpp runs it only with boot argument
 * s9disp=1 or 2. ss1b: macOS display sleep reaches the driver as a brightness of zero nits or less (setProperties brightness-nits; B4b124
 * L rows: goal 0 at each pmset displaysleepnow, goal 614 at each wake), so s9u_disp_dark_ask turns that edge into an off and the next
 * non-zero brightness into an on (syssleep1/NOTES.md section 9).
 * Packets, Linux v6.12 drivers/gpu/drm/msm/dsi/dsi_host.c dsi_cmd_dma_add byte order (header[1], header[2], header[0], flags; flags bit 7
 * last packet, bit 5 a read; header[0] = virtual channel 0 << 6 | data type, mipi_dsi_create_packet):
 *   DCS short write without parameter (type 0x05): 0x28 set_display_off, 0x29 set_display_on, 0x10 enter_sleep_mode, 0x11 exit_sleep_mode
 *   SET_MAXIMUM_RETURN_PACKET_SIZE (type 0x37) of 1, bytes 01 00: msm_dsi_host_cmd_rx sends it before every read
 *   DCS read without parameter (type 0x06) of 0x0a get_power_mode (mipi_dsi_dcs_get_power_mode: one byte back)
 * No other command can be built: s9u_dcs_packet returns 0 for anything else, and the caller sends nothing.
 * The answer (dsi_cmd_dma_rx with rx_byte 4: RDBK_DATA0 through ntohl, then msm_dsi_host_cmd_rx): byte 0 the data type, byte 1 the value.
 * 0x21 (DCS short read response, 1 byte) and 0x11 (generic, 1 byte) carry the value; 0x02 is an acknowledge-and-error report.
 * get_power_mode bits (MIPI DCS 1.3): 2 display on, 4 sleep out.
 * Sequences, Linux panel-samsung-ana38407.c (ana38407_disable 0x28 then 20 ms; ana38407_sleep_in 0x10 then 120 ms; ana38407_on 0x11 then
 * 120 ms; ana38407_enable 0x29 then 20 ms):
 *   off: 0x28, 20 ms [, 0x10, 120 ms]      on: [0x11, 120 ms,] 0x29, 20 ms      [..] = deep: s9disp=2, or one deep off asked by sysctl
 * With reads armed, 0x28, 0x10 and 0x29 are each followed (after their wait) by SET_MAXIMUM_RETURN_PACKET_SIZE and a read of 0x0a, checked
 * against the write: 0x28 display-on bit clear, 0x10 sleep-out bit clear, 0x29 display-on and sleep-out both set. 0x11 gets no read of its
 * own: the read after 0x29 carries its sleep-out bit, and no read stands between 0x11 and 0x29, so a read that hangs the command DMA can
 * never keep 0x29 from going out. Reads are armed only by the probe read that
 * runs right before the first off of the boot, on the lit panel: a valid one-byte answer with display-on and sleep-out both set arms them.
 * Any read or SET_MAXIMUM_RETURN_PACKET_SIZE that times out, and any answer that is not a valid one-byte answer, disarms them for the boot
 * and drops the reads left in the running sequence. A write that times out is counted and the sequence goes on: an on sequence always
 * reaches 0x29. None of this touches the brightness path's timeout count. */
#ifndef S9U_DISP_H
#define S9U_DISP_H
#include <stdint.h>

#define S9U_DCS_DISPLAY_OFF 0x28u
#define S9U_DCS_DISPLAY_ON 0x29u
#define S9U_DCS_SLEEP_IN 0x10u
#define S9U_DCS_SLEEP_OUT 0x11u
#define S9U_DCS_GET_POWER_MODE 0x0au
#define S9U_PM_DISPLAY_ON 0x04u
#define S9U_PM_SLEEP_OUT 0x10u
/* Window registers the read uses (dsi.xml v6.12; window offset = S9U_DSI_IO + x, as S9uDsiCmd.h). */
#define S9U_DSI_RDBK_DATA0 0x068u
#define S9U_DSI_RDBK_DATA_CTRL 0x1d0u
#define S9U_DSI_RDBK_CLR 1u
/* The packet sits this far into the brightness packet page (16-byte aligned, inside the page the brightness path checked). */
#define S9U_DISP_PKT_OFFSET 64u
#define S9U_DISP_PAGE_NEED 128u
#define S9U_DISP_SELFON_MS 120000u

/* The ops a sequence is made of. */
enum {S9U_OP_END = 0, S9U_OP_WRITE = 1, S9U_OP_WAIT = 2, S9U_OP_MAXRET = 3, S9U_OP_READ = 4};
/* What the driver is asked for. */
enum {S9U_ASK_NONE = 0, S9U_ASK_OFF = 1, S9U_ASK_ON = 2, S9U_ASK_DEEP = 3, S9U_ASK_PROBE = 4, S9U_ASK_SELFON = 5};
/* The panel as the sequences left it. */
enum {S9U_DS_ON = 0, S9U_DS_GOING_OFF = 1, S9U_DS_OFF = 2, S9U_DS_GOING_ON = 3};
/* Reads: 0 the probe has not answered, 1 armed, 2 disarmed for the boot. */
enum {S9U_RD_UNKNOWN = 0, S9U_RD_ARMED = 1, S9U_RD_OFF = 2};
/* What s9u_disp_next hands the driver. */
enum {S9U_ACT_NONE = 0, S9U_ACT_DMA = 1, S9U_ACT_WAIT = 2};
/* Counter slots (native_s9u_disp, BootLog "[s9u disp] v1"). */
enum {
    S9U_DC_STAGE = 0, S9U_DC_MODE, S9U_DC_STATE, S9U_DC_RD, S9U_DC_PV, S9U_DC_OFFREQ, S9U_DC_ONREQ, S9U_DC_DEEPREQ, S9U_DC_PROBEREQ,
    S9U_DC_SENT, S9U_DC_DONE, S9U_DC_TMO, S9U_DC_ERR, S9U_DC_BLK, S9U_DC_BUSY, S9U_DC_RDOK, S9U_DC_RDBAD, S9U_DC_RDTMO, S9U_DC_PE,
    S9U_DC_LAST, S9U_DC_ACK, S9U_DC_SELF, S9U_DC_OFFS, S9U_DC_ONS, S9U_DC_MSOFF, S9U_DC_PM0, S9U_DC_PM1, S9U_DC_SYSW, S9U_DC_PRESS,
    S9U_DC_NOOP, S9U_DC_RAW, S9U_DC_BR0, S9U_DC_BR1, S9U_DC_N
};
/* native_s9u_disp holds this many slots (S9U_DC_N used). */
#define S9U_DC_SLOTS 40
#define S9U_PLAN_MAX 12u

struct s9u_op {uint8_t kind, arg;};
struct s9u_act {uint32_t kind, ms, len, read, lp; uint8_t cmd, pkt[4];};
struct s9u_disp {
    volatile int32_t *c;          /* S9U_DC_N counters */
    uint32_t mode;                /* 0: nothing runs; 1 or 2 (s9disp) */
    uint32_t deep;                /* the last off was deep: the on sequence starts with 0x11 */
    uint32_t want;                /* the ask the running sequence carries out */
    uint32_t pending;             /* the newest ask that came while a sequence ran */
    uint32_t n, pc;               /* ops in the running sequence (0: none), the next one */
    uint64_t wait_until, off_at;  /* ms */
    struct s9u_op plan[S9U_PLAN_MAX];
};

static inline int s9u_dcs_write_allowed(uint32_t cmd) {
    return cmd == S9U_DCS_DISPLAY_OFF || cmd == S9U_DCS_DISPLAY_ON || cmd == S9U_DCS_SLEEP_IN || cmd == S9U_DCS_SLEEP_OUT;
}
/* Fills out[4] with the packet for op kind / arg; returns the DMA length (4), or 0 (nothing to send) for any command not listed above. */
static inline uint32_t s9u_dcs_packet(uint8_t out[4], uint32_t kind, uint32_t arg) {
    uint8_t h0, h1, h2, flags = 0x80;
    if (kind == S9U_OP_WRITE && s9u_dcs_write_allowed(arg)) {h0 = 0x05; h1 = (uint8_t)arg; h2 = 0x00;}
    else if (kind == S9U_OP_MAXRET && arg == 1) {h0 = 0x37; h1 = 0x01; h2 = 0x00;}
    else if (kind == S9U_OP_READ) {h0 = 0x06; h1 = S9U_DCS_GET_POWER_MODE; h2 = 0x00; flags |= 0x20;}
    else return 0;
    out[0] = h1; out[1] = h2; out[2] = h0; out[3] = flags;
    return 4;
}
/* RDBK_DATA0 as read: 0 and *value for a one-byte read answer; -1 an acknowledge-and-error report; -2 anything else. */
static inline int s9u_dcs_answer(uint32_t rdbk0, uint8_t *value) {
    const uint8_t type = (uint8_t)(rdbk0 >> 24), byte = (uint8_t)(rdbk0 >> 16);
    if (type == 0x21 || type == 0x11) {*value = byte; return 0;}
    return type == 0x02 ? -1 : -2;
}
/* 1 when the power mode read after write cmd agrees with it. */
static inline int s9u_pm_agrees(uint32_t cmd, uint32_t pm) {
    switch (cmd) {
    case S9U_DCS_DISPLAY_OFF: return !(pm & S9U_PM_DISPLAY_ON);
    case S9U_DCS_DISPLAY_ON: return (pm & (S9U_PM_DISPLAY_ON | S9U_PM_SLEEP_OUT)) == (S9U_PM_DISPLAY_ON | S9U_PM_SLEEP_OUT);
    case S9U_DCS_SLEEP_IN: return !(pm & S9U_PM_SLEEP_OUT);
    case S9U_DCS_SLEEP_OUT: return (pm & S9U_PM_SLEEP_OUT) != 0;
    default: return 0;
    }
}
static inline uint32_t s9u_disp_mode_of(uint32_t arg) {return arg == 1 || arg == 2 ? arg : 0;}

static inline uint32_t s9u_plan_write(struct s9u_op *p, uint32_t n, uint8_t cmd, uint8_t ms, int reads) {
    p[n].kind = S9U_OP_WRITE; p[n++].arg = cmd;
    p[n].kind = S9U_OP_WAIT; p[n++].arg = ms;
    if (reads) {p[n].kind = S9U_OP_MAXRET; p[n++].arg = 1; p[n].kind = S9U_OP_READ; p[n++].arg = cmd;}   /* READ.arg: the write it checks */
    return n;
}
/* The sequence for an ask; returns its op count (p[count] = END). */
static inline uint32_t s9u_disp_plan(struct s9u_op *p, uint32_t ask, int deep, int reads) {
    uint32_t n = 0;
    if (ask == S9U_ASK_PROBE) {
        p[n].kind = S9U_OP_MAXRET; p[n++].arg = 1; p[n].kind = S9U_OP_READ; p[n++].arg = 0;   /* READ.arg 0: the probe */
    } else if (ask == S9U_ASK_OFF || ask == S9U_ASK_DEEP) {
        n = s9u_plan_write(p, n, S9U_DCS_DISPLAY_OFF, 20, reads);
        if (deep) n = s9u_plan_write(p, n, S9U_DCS_SLEEP_IN, 120, reads);
    } else if (ask == S9U_ASK_ON || ask == S9U_ASK_SELFON) {
        if (deep) n = s9u_plan_write(p, n, S9U_DCS_SLEEP_OUT, 120, 0);   /* no read before 0x29 */
        n = s9u_plan_write(p, n, S9U_DCS_DISPLAY_ON, 20, reads);
    }
    p[n].kind = S9U_OP_END; p[n].arg = 0;
    return n;
}

static inline void s9u_disp_init(struct s9u_disp *d, volatile int32_t *c, uint32_t arg) {
    d->c = c; d->mode = s9u_disp_mode_of(arg); d->deep = 0; d->want = 0; d->pending = 0; d->n = 0; d->pc = 0; d->wait_until = 0; d->off_at = 0;
    if (!d->mode) return;
    c[S9U_DC_MODE] = (int32_t)d->mode; c[S9U_DC_STATE] = S9U_DS_ON; c[S9U_DC_RD] = S9U_RD_UNKNOWN; c[S9U_DC_PV] = -1;
}
/* Starts the sequence for ask now (no sequence running); 1 when one started, 0 when there is nothing to do (counted as noop). */
static inline int s9u_disp_start(struct s9u_disp *d, uint32_t ask, uint64_t now) {
    volatile int32_t *c = d->c;
    const int32_t st = c[S9U_DC_STATE];
    int deep = 0;
    if (ask == S9U_ASK_PROBE) {
        if (st != S9U_DS_ON || c[S9U_DC_RD] == S9U_RD_OFF) {c[S9U_DC_NOOP] = c[S9U_DC_NOOP] + 1; return 0;}
    } else if (ask == S9U_ASK_OFF || ask == S9U_ASK_DEEP) {
        if (st == S9U_DS_OFF) {c[S9U_DC_NOOP] = c[S9U_DC_NOOP] + 1; return 0;}
        deep = ask == S9U_ASK_DEEP || d->mode == 2;
        d->deep = (uint32_t)deep; c[S9U_DC_STATE] = S9U_DS_GOING_OFF;
    } else if (ask == S9U_ASK_ON || ask == S9U_ASK_SELFON) {
        if (st == S9U_DS_ON) {c[S9U_DC_NOOP] = c[S9U_DC_NOOP] + 1; return 0;}
        deep = (int)d->deep; c[S9U_DC_STATE] = S9U_DS_GOING_ON;
    } else return 0;
    d->n = s9u_disp_plan(d->plan, ask, deep, ask == S9U_ASK_PROBE || c[S9U_DC_RD] == S9U_RD_ARMED);
    d->pc = 0; d->want = ask; d->wait_until = now;
    return 1;
}
/* An ask from the hook, the sysctl or the self-on timer. While a sequence runs the newest ask waits for its end. */
static inline void s9u_disp_ask(struct s9u_disp *d, uint32_t ask, uint64_t now) {
    volatile int32_t *c;
    if (!d->mode) return;
    c = d->c;
    switch (ask) {
    case S9U_ASK_OFF: c[S9U_DC_OFFREQ] = c[S9U_DC_OFFREQ] + 1; break;
    case S9U_ASK_ON: c[S9U_DC_ONREQ] = c[S9U_DC_ONREQ] + 1; break;
    case S9U_ASK_DEEP: c[S9U_DC_DEEPREQ] = c[S9U_DC_DEEPREQ] + 1; break;
    case S9U_ASK_PROBE: c[S9U_DC_PROBEREQ] = c[S9U_DC_PROBEREQ] + 1; break;
    case S9U_ASK_SELFON: c[S9U_DC_SELF] = c[S9U_DC_SELF] + 1; break;
    default: return;
    }
    if (d->n) {d->pending = ask; return;}
    /* The first off of the boot reads the lit panel first (the probe arms the reads), then goes off. */
    if ((ask == S9U_ASK_OFF || ask == S9U_ASK_DEEP) && c[S9U_DC_RD] == S9U_RD_UNKNOWN && c[S9U_DC_STATE] == S9U_DS_ON) {
        c[S9U_DC_PROBEREQ] = c[S9U_DC_PROBEREQ] + 1;
        if (s9u_disp_start(d, S9U_ASK_PROBE, now)) {d->pending = ask; return;}
    }
    s9u_disp_start(d, ask, now);
}
/* True while the display path owns, or is about to own, the command DMA, or the panel is not lit: the brightness path waits. */
static inline int s9u_disp_holds(const struct s9u_disp *d) {return d->mode && (d->n || d->c[S9U_DC_STATE] != S9U_DS_ON);}
/* Transport. Writes (0x28 / 0x29 / 0x10 / 0x11) go out with the brightness send's CMD_DMA_CTRL / TRIG_CTRL (S9uDsiCmd.h: high speed,
 * software trigger, between frames), the one configuration measured on this panel (B4b80 ..). SET_MAXIMUM_RETURN_PACKET_SIZE and the read
 * go in low power (CMD_DMA_CTRL bit 26 set) as the panel's Linux driver reads (panel-samsung-ana38407.c sets MIPI_DSI_MODE_LPM before its
 * DCS reads; msm_dsi_host_xfer_prepare keeps LOW_POWER for a message with MIPI_DSI_MSG_USE_LPM). The probe read runs on the lit panel
 * before any off, so a low-power read that fails shows there, with the panel still lit. */
static inline uint32_t s9u_disp_dma_ctrl(uint32_t for_send, uint32_t lp) {return lp ? (for_send | (1u << 26)) : for_send;}
/* Asks from other threads (the display's PM callback, the sysctl) reach the work loop through one word: the newest ask wins (an off then
 * an on before the work loop runs leaves the on, which finds the panel lit: a no-op). */
/* The sequence ended: the state it leaves, then the waiting ask, if any. */
static inline void s9u_disp_end(struct s9u_disp *d, uint64_t now) {
    volatile int32_t *c = d->c;
    uint32_t next;
    if (d->want == S9U_ASK_OFF || d->want == S9U_ASK_DEEP) {c[S9U_DC_STATE] = S9U_DS_OFF; c[S9U_DC_OFFS] = c[S9U_DC_OFFS] + 1; d->off_at = now;}
    else if (d->want == S9U_ASK_ON || d->want == S9U_ASK_SELFON) {
        c[S9U_DC_STATE] = S9U_DS_ON; c[S9U_DC_ONS] = c[S9U_DC_ONS] + 1; c[S9U_DC_MSOFF] = (int32_t)(now - d->off_at);
    }
    d->n = 0; d->pc = 0; d->want = 0;
    next = d->pending; d->pending = 0;
    if (next) s9u_disp_start(d, next, now);
}
/* The next thing to do. ACT_DMA: send a->pkt (a->len bytes; a->read: a read), then call s9u_disp_done; asking again before that returns
 * the same packet. ACT_WAIT: come back after a->ms. ACT_NONE: nothing runs. */
static inline uint32_t s9u_disp_next(struct s9u_disp *d, struct s9u_act *a, uint64_t now) {
    a->kind = S9U_ACT_NONE; a->ms = 0; a->len = 0; a->read = 0; a->lp = 0; a->cmd = 0;
    if (!d->mode) return S9U_ACT_NONE;
    for (unsigned guard = 0; guard < 4 * S9U_PLAN_MAX; ++guard) {
        if (!d->n) return S9U_ACT_NONE;
        if (now < d->wait_until) {a->kind = S9U_ACT_WAIT; a->ms = (uint32_t)(d->wait_until - now); return a->kind;}
        if (d->pc >= d->n) {s9u_disp_end(d, now); continue;}
        const struct s9u_op op = d->plan[d->pc];
        if (op.kind == S9U_OP_WAIT) {d->wait_until = now + op.arg; d->pc++; continue;}
        if ((op.kind == S9U_OP_MAXRET || op.kind == S9U_OP_READ) && d->c[S9U_DC_RD] == S9U_RD_OFF) {d->pc++; continue;}
        a->len = s9u_dcs_packet(a->pkt, op.kind, op.arg);
        if (!a->len) {d->c[S9U_DC_BLK] = d->c[S9U_DC_BLK] + 1; d->pc++; continue;}
        a->kind = S9U_ACT_DMA; a->read = op.kind == S9U_OP_READ; a->lp = op.kind != S9U_OP_WRITE; a->cmd = op.kind == S9U_OP_WRITE ? op.arg : op.kind == S9U_OP_READ ? S9U_DCS_GET_POWER_MODE : 0x37;
        return a->kind;
    }
    return S9U_ACT_NONE;
}
/* The packet s9u_disp_next handed out went (done 1: CMD_DMA_DONE seen) or timed out (done 0). ack: ACK_ERR_STATUS after it; rdbk0:
 * RDBK_DATA0 after a read that went. */
static inline void s9u_disp_done(struct s9u_disp *d, int done, uint32_t ack, uint32_t rdbk0) {
    volatile int32_t *c = d->c;
    if (!d->n || d->pc >= d->n) return;
    const struct s9u_op op = d->plan[d->pc++];
    c[S9U_DC_LAST] = (int32_t)(op.kind << 8 | op.arg);
    if (!done) {
        c[S9U_DC_TMO] = c[S9U_DC_TMO] + 1;
        if (op.kind == S9U_OP_READ || op.kind == S9U_OP_MAXRET) {c[S9U_DC_RDTMO] = c[S9U_DC_RDTMO] + 1; c[S9U_DC_RD] = S9U_RD_OFF;}
        return;
    }
    c[S9U_DC_DONE] = c[S9U_DC_DONE] + 1; c[S9U_DC_ACK] = (int32_t)ack;
    if (ack) c[S9U_DC_ERR] = c[S9U_DC_ERR] + 1;
    if (op.kind != S9U_OP_READ) return;
    uint8_t v = 0;
    c[S9U_DC_RAW] = (int32_t)rdbk0;
    if (s9u_dcs_answer(rdbk0, &v)) {c[S9U_DC_RDBAD] = c[S9U_DC_RDBAD] + 1; c[S9U_DC_RD] = S9U_RD_OFF; return;}
    c[S9U_DC_RDOK] = c[S9U_DC_RDOK] + 1; c[S9U_DC_PV] = v;
    if (op.arg == 0) c[S9U_DC_RD] = (v & (S9U_PM_DISPLAY_ON | S9U_PM_SLEEP_OUT)) == (S9U_PM_DISPLAY_ON | S9U_PM_SLEEP_OUT) ? S9U_RD_ARMED : S9U_RD_OFF;
    else if (!s9u_pm_agrees(op.arg, v)) c[S9U_DC_PE] = c[S9U_DC_PE] + 1;
}
/* ss1b: one brightness request (dark: zero nits or less) given the dark flag it replaced (prev). An edge asks: lit -> dark an off
 * (br0 + 1), dark -> lit an on (br1 + 1); the same state again asks nothing (a ramp sends many non-zero values). */
static inline uint32_t s9u_disp_dark_ask(volatile int32_t *c, uint32_t prev, int dark) {
    if (!prev == !dark) return S9U_ASK_NONE;
    if (dark) {c[S9U_DC_BR0] = c[S9U_DC_BR0] + 1; return S9U_ASK_OFF;}
    c[S9U_DC_BR1] = c[S9U_DC_BR1] + 1; return S9U_ASK_ON;
}
/* The self-on timer fired: 1 when the panel is still off and nothing is running (then the driver asks S9U_ASK_SELFON). */
static inline int s9u_disp_selfon_due(const struct s9u_disp *d) {return d->mode && !d->n && d->c[S9U_DC_STATE] == S9U_DS_OFF;}
#endif
