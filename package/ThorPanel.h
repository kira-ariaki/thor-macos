// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor: both panels off and on (boot argument thor-pwr, default 0). Pure logic over register callbacks; ThorPanel.cpp runs it on one
// thread, ThorPanelTests.cpp on a register model.
//   thor-pwr=1  reads only: DSI0 / DSI1 identity
//           2   DCS 28 (off) and 29 (on)
//           4   also DCS 10 (sleep in) after 28 and 11 (sleep out) before 29
//           3   also DCS 51 (brightness)
//           5   also stops the top panel's refresh and the four DSI1 clock branches while it is dark
//           6   light sleep: also reads touch every 100 ms instead of 8 while the user has the panels dark (no new hardware access);
//               tools/thor-sleep puts macOS's display to sleep with it. The cores keep running, the system never sleeps.
//           7   after a minute dark the bottom panel's whole path goes down (ThorBdsi.cpp's undo: link, PLL, fetch, rails) and is started
//               again with the panels; it also comes back after a system sleep. No new register: the lists of every boot
// Each level includes the lower ones.
// Panels: top = Chipone ICNA3520 on DSI1, command mode (thor-live.dts:3815; armada-os/armada dfed5d61e344 patch 0028: disable = 28, 50 ms,
// 10, 120 ms, high speed; enable = 11, 120 ms, .. 29, low power). Bottom = Chipwealth CH13726A on DSI0, video mode (patch 0057: disable =
// 28, 50 ms, 10; on = 11, 29; ThorBdsi.h sends the same packets in low power, measured).
// Packets go through the controller's TPG DMA FIFO (ThorBdsi.h thor_bdsi_pkt_store_x), so the controller fetches nothing from memory.
// A panel that stays dark is the failure designed against:
//   - before its first off of the boot a panel gets 29 while lit; if that send does not complete, the panel is never turned off;
//   - an off that fails turns everything on again, and no panel is turned off for the rest of the boot;
//   - an on that fails is tried again until it succeeds.
#ifndef THOR_PANEL_H
#define THOR_PANEL_H
#include <stdint.h>
#ifndef THOR_PANEL_CONST
#define THOR_PANEL_CONST
#endif

enum {THOR_PANEL_TOP, THOR_PANEL_BOT, THOR_PANEL_N};
enum {THOR_PANEL_W_TOP, THOR_PANEL_W_BOT, THOR_PANEL_W_CC, THOR_PANEL_W_CTL, THOR_PANEL_W_INTF, THOR_PANEL_W_PHY, THOR_PANEL_NWIN};   // window of panel p is p
#define THOR_PANEL_CC_PHYS 0x0af08000u     // DISP_CC branches
#define THOR_PANEL_CTL_PHYS 0x0ae16000u    // CTL_0, the top panel's
#define THOR_PANEL_INTF_PHYS 0x0ae37000u   // INTF_2, the top panel's
#define THOR_PANEL_DSI1_PHYS 0x0ae96000u
#define THOR_PANEL_PHY_PHYS 0x0ae97000u    // DSI1 PHY, one register
#define THOR_PANEL_DSI0_PHYS 0x0ae94000u
// DSI window offsets (dsi.xml + 4, as ThorBdsi.h THOR_BDSI_D_*)
#define TPN_HW 0x000u
#define TPN_CTRL 0x004u
#define TPN_STATUS0 0x008u
#define TPN_DMA_CTRL 0x03cu
#define TPN_DMA_LEN 0x04cu
#define TPN_ACK_ERR 0x068u
#define TPN_TRIG_CTRL 0x084u
#define TPN_TRIG_DMA 0x090u
#define TPN_INTR 0x110u
#define TPN_TPG_CTRL 0x15cu
#define TPN_TPG_FIFO 0x17cu
#define TPN_FIFO_RESET 0x1ecu
#define TPN_HW_V2_7 0x20070000u
#define TPN_CTRL_TOP 0x1f5u        // measured (T172L Dh 0ae96000): enable, command mode, four lanes, clock lane
#define TPN_CTRL_BOT 0x1f3u        // THOR_BDSI4_CTRL_VID: enable, video mode
#define TPN_CTRL_BOT_CMD 0x1f7u    // the same with command mode on while a packet goes out
#define TPN_DMA_BUSY 0x2u
#define TPN_LANE_STATUS 0x0a8u     // bits 0..3 data lanes, 4 clock lane in the stop state
#define TPN_LANE_CTRL 0x0acu
#define TPN_LANE_FORCE 0x10000000u // measured: clock lane held in high speed
// Level 5. Words as measured on this Thor under macOS (T172L and 100 more rounds, rows Dh / Da 0ae37280, 0ae160e0, 0af08004, 0af08024).
#define TPP_LANE_CTRL1 0x0a4u     // PHY CMN
#define TPP_CLK_CONT 0x60u        // measured in every dump: bits 5, 6, continuous clock (Linux dsi_7nm_set_continuous_clock)
#define TPC_AHB 0x0a4u
#define TPC_MDP 0x00cu
#define TPC_OFF 0x80000000u
#define TPT_FLUSH 0x018u
#define TPT_START 0x01cu
#define TPT_INTF_ACTIVE 0x0f4u     // 4: INTF_2 alone
#define TPI_FRAMES 0x0acu
#define TPI_TEAR_ON 0x284u
#define TPI_SYNC 0x288u
#define TPI_START_POS 0x2a0u
#define TPI_LINE 0x2b0u
#define TPI_AUTO 0x2b4u
#define TPI_SYNC_WORD 0x1800a6u    // bit 20: the panel's TE
#define TPI_SYNC_NO_TE 0x0800a6u
#define TPI_AUTO_WORD 0x80000001u
#define TPI_LINES 1920u
#define TPN_DMA_HS 0x10000000u     // FROM_FRAME_BUFFER, high speed
#define TPN_DMA_LP 0x14000000u     // the same, low power
#define TPN_TPG_ON 0x30006u
#define TPN_INTR_EN 0xaaaaaaaau    // enable bits (odd); status bits are even, write 1 to clear
#define TPN_DONE_US 200000u
#define TPN_BUSY_US 100000u

#define THOR_PANEL_E_ID (-19)      // not the controller state this code knows: nothing written
#define THOR_PANEL_E_BUSY (-16)    // command DMA busy: nothing written
#define THOR_PANEL_E_TMO (-60)     // no CMD_DMA_DONE; registers restored

struct thor_panel_io {
    uint32_t (*rd)(void *ctx, unsigned w, uint32_t off);
    int (*wr)(void *ctx, unsigned w, uint32_t off, uint32_t v);   // 0: refused
    uint32_t (*now_us)(void *ctx);
    void (*sleep_us)(void *ctx, uint32_t us);
    int (*enter)(void *ctx, unsigned p);    // 1: panel p's controller is ours until leave; 0: not available now
    void (*leave)(void *ctx, unsigned p);
    int (*lit)(void *ctx);                  // 1: somebody wants the panels on (looked at between the steps of an off)
    void *ctx;
};
struct thor_panel {
    uint32_t level;
    uint32_t proven;                 // bit p: a packet completed on the lit panel this boot
    uint32_t bad;                    // bit p: the proof failed, never turned off
    uint32_t dark, slept;            // bit p: 28 / 10 may have reached it (set before the send)
    uint32_t disabled;               // an off failed: no more offs this boot
    uint32_t offs, ons, sent, fails, retries, ackerr, on_us;
    int32_t err;                     // last error
    uint32_t bl_sent[THOR_PANEL_N], bl_fail[THOR_PANEL_N], bl_n;   // brightness: last value sent (0: send again), failures in a row, packets
    uint32_t rf_off, clk_off;        // the top panel's refresh / clock branches may be stopped (set before the first write)
    uint32_t clk_why;                // why the clocks are not stopped any more this boot (THOR_CLK_*), 0 none
    uint32_t gates, ungates, clk_retry;
    uint32_t had;                    // avail at the last look
    uint32_t clk_lane;               // LANE_STATUS at the end of the last wait for the stop state
};
enum {THOR_CLK_OK, THOR_CLK_WORDS, THOR_CLK_DRAIN, THOR_CLK_LANES, THOR_CLK_HALT, THOR_CLK_ON, THOR_CLK_FRAMES};
static inline uint32_t thor_panel_branch(unsigned i) {return i == 0 ? 0x08u : i == 1 ? 0x34u : i == 2 ? 0x30u : 0x3cu;}   // pclk1 byte1_intf byte1 esc1

static inline int thor_panel_dcs_ok(uint32_t c) {return c == 0x28u || c == 0x29u || c == 0x10u || c == 0x11u;}
// Every store this file may make: only the packet registers of the two controllers. pkt: FIFO words are judged by the sender.
static inline int thor_panel_store_ok(uint32_t level, unsigned w, uint32_t off, uint32_t v) {
    if (level >= 5u) {
        if (w == THOR_PANEL_W_CC) return v <= 1u && (off == 0x08u || off == 0x34u || off == 0x30u || off == 0x3cu);
        if (w == THOR_PANEL_W_CTL) return off == TPT_START && v == 1u;
        if (w == THOR_PANEL_W_INTF) return (off == TPI_SYNC && (v == TPI_SYNC_WORD || v == TPI_SYNC_NO_TE)) || (off == TPI_AUTO && (v == TPI_AUTO_WORD || v == 0u));
        if (w == THOR_PANEL_W_PHY) return off == TPP_LANE_CTRL1 && (v == 0u || v == TPP_CLK_CONT);
        if (w == THOR_PANEL_W_TOP && off == TPN_LANE_CTRL) return v == 0u || v == TPN_LANE_FORCE;
    }
    if (level < 2u || w > THOR_PANEL_W_BOT) return 0;
    switch (off) {
    case TPN_CTRL: return w == THOR_PANEL_W_BOT && (v == TPN_CTRL_BOT || v == TPN_CTRL_BOT_CMD);
    case TPN_DMA_CTRL: case TPN_TRIG_CTRL: return w == THOR_PANEL_W_TOP;
    case TPN_DMA_LEN: return v == 4u || v == 8u;
    case TPN_TRIG_DMA: return v == 1u;
    case TPN_INTR: return (v & ~TPN_INTR_EN) == 1u;
    case TPN_TPG_CTRL: return v == TPN_TPG_ON || v == 0u;
    case TPN_FIFO_RESET: return v <= 1u;
    case TPN_TPG_FIFO: return 1;
    default: return 0;
    }
}
// One packet of n words (1 or 2) to panel p. hs: high speed (top only; the bottom's DMA_CTRL stays at ThorBdsi's low power).
static inline int thor_panel_send(struct thor_panel *s, const struct thor_panel_io *io, unsigned p, const uint32_t *pkt, unsigned n, int hs) {
    void *c = io->ctx;
    int rc = 0;
    if (p == THOR_PANEL_TOP && s->clk_off) return THOR_PANEL_E_ID;
    if (!io->enter(c, p)) return THOR_PANEL_E_ID;
    const uint32_t want = p == THOR_PANEL_TOP ? TPN_CTRL_TOP : TPN_CTRL_BOT;
    if (io->rd(c, p, TPN_HW) != TPN_HW_V2_7 || io->rd(c, p, TPN_CTRL) != want) {io->leave(c, p); return THOR_PANEL_E_ID;}
    uint32_t t0 = io->now_us(c);
    while (io->rd(c, p, TPN_STATUS0) & TPN_DMA_BUSY) {
        if (io->now_us(c) - t0 >= TPN_BUSY_US) {io->leave(c, p); return THOR_PANEL_E_BUSY;}
        io->sleep_us(c, 100);
    }
    const uint32_t trig = io->rd(c, p, TPN_TRIG_CTRL), dma = io->rd(c, p, TPN_DMA_CTRL);
    const uint32_t ack = (io->rd(c, p, TPN_INTR) & TPN_INTR_EN) | 1u;
    if (p == THOR_PANEL_TOP) {
        io->wr(c, p, TPN_TRIG_CTRL, (trig & ~7u) | 4u | 1u << 12);   // software trigger, between frames
        io->wr(c, p, TPN_DMA_CTRL, hs ? TPN_DMA_HS : TPN_DMA_LP);
    } else io->wr(c, p, TPN_CTRL, TPN_CTRL_BOT_CMD);
    io->wr(c, p, TPN_INTR, ack);
    io->wr(c, p, TPN_TPG_CTRL, TPN_TPG_ON);
    for (unsigned i = 0; i < n; ++i) io->wr(c, p, TPN_TPG_FIFO, pkt[i]);
    if (n & 1u) io->wr(c, p, TPN_TPG_FIFO, 0u);
    io->wr(c, p, TPN_DMA_LEN, 4u * n);
    io->wr(c, p, TPN_TRIG_DMA, 1u);
    ++s->sent;
    t0 = io->now_us(c);
    while (!(io->rd(c, p, TPN_INTR) & 1u)) {
        if (io->now_us(c) - t0 >= TPN_DONE_US) {rc = THOR_PANEL_E_TMO; break;}
        io->sleep_us(c, 50);
    }
    if (io->rd(c, p, TPN_ACK_ERR)) ++s->ackerr;                    // counted, no reason to stop: it may be older than this packet
    io->wr(c, p, TPN_INTR, ack);
    io->wr(c, p, TPN_TPG_CTRL, 0u);
    io->wr(c, p, TPN_FIFO_RESET, 1u);
    io->wr(c, p, TPN_FIFO_RESET, 0u);
    if (p == THOR_PANEL_TOP) {io->wr(c, p, TPN_DMA_CTRL, dma); io->wr(c, p, TPN_TRIG_CTRL, trig);}
    else io->wr(c, p, TPN_CTRL, TPN_CTRL_BOT);
    io->leave(c, p);
    return rc;
}
static inline int thor_panel_dcs(struct thor_panel *s, const struct thor_panel_io *io, unsigned p, uint32_t cmd) {
    if (!thor_panel_dcs_ok(cmd) || (cmd < 0x20u && s->level < 4u && !(s->slept >> p & 1u))) return THOR_PANEL_E_ID;
    const uint32_t w = 0x80050000u | cmd;
    const int rc = thor_panel_send(s, io, p, &w, 1u, cmd == 0x28u || cmd == 0x10u);
    if (rc) {s->err = rc; ++s->fails;}
    return rc;
}
static inline void thor_panel_init(struct thor_panel *s, uint32_t level) {
    *s = thor_panel();
    s->level = level;
}

// ---- Level 5: refresh and clocks of the top panel. The sequence is Linux's dpu_hw_intf_disable_autorefresh, then the clock lane out of forced
// high speed (patch 0028 runs this panel with MIPI_DSI_CLOCK_NON_CONTINUOUS), then the branches. AHB, MDP, PLL, clock sources, GDSC and
// supplies stay. The bottom panel is video mode on its own controller and is not touched. DSI registers answer with these branches off
// (measured on DSI0, rounds Dh / Da). Every MDP access first looks at the AHB and MDP branches. ----
static inline int thor_panel_mdp_runs(const struct thor_panel_io *io) {
    const uint32_t a = io->rd(io->ctx, THOR_PANEL_W_CC, TPC_AHB), m = io->rd(io->ctx, THOR_PANEL_W_CC, TPC_MDP);
    return (a & 1u) && (m & 1u) && !((a | m) & TPC_OFF);
}
// The four branches on and the clock lane as found. 1: they run (or were never stopped).
static inline int thor_panel_clk_on(struct thor_panel *s, const struct thor_panel_io *io) {
    void *c = io->ctx;
    if (!s->clk_off) return 1;
    int ok = 1;
    for (unsigned i = 4; i-- > 0;) {
        const uint32_t o = thor_panel_branch(i);
        io->wr(c, THOR_PANEL_W_CC, o, 1u);
        unsigned n = 0;
        while ((io->rd(c, THOR_PANEL_W_CC, o) & TPC_OFF) && ++n < 200u) io->sleep_us(c, 2);
        if (io->rd(c, THOR_PANEL_W_CC, o) != 1u) ok = 0;
    }
    if (!ok) {s->clk_why = THOR_CLK_ON; ++s->clk_retry; return 0;}
    io->wr(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1, TPP_CLK_CONT);
    if (io->rd(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1) != TPP_CLK_CONT) {s->clk_why = THOR_CLK_ON; ++s->clk_retry; return 0;}
    io->wr(c, THOR_PANEL_W_TOP, TPN_LANE_CTRL, TPN_LANE_FORCE);
    s->clk_off = 0; ++s->ungates;
    return 1;
}
static inline int thor_panel_frames(const struct thor_panel_io *io, unsigned need) {
    const uint32_t f = io->rd(io->ctx, THOR_PANEL_W_INTF, TPI_FRAMES);
    for (unsigned i = 0; i < 60u; ++i) {
        io->sleep_us(io->ctx, 1000u);
        if (io->rd(io->ctx, THOR_PANEL_W_INTF, TPI_FRAMES) - f >= need) return 1;
    }
    return 0;
}
// The refresh as found: TE connected, one CTL_0 start, autorefresh. Only after sleep out: a sleeping panel gives no TE. 1: frames move.
static inline int thor_panel_refresh_on(struct thor_panel *s, const struct thor_panel_io *io) {
    void *c = io->ctx;
    if (!s->rf_off) return 1;
    if (s->clk_off || !thor_panel_mdp_runs(io)) {s->clk_why = THOR_CLK_ON; ++s->clk_retry; return 0;}
    io->wr(c, THOR_PANEL_W_INTF, TPI_SYNC, TPI_SYNC_WORD);
    if (io->rd(c, THOR_PANEL_W_INTF, TPI_AUTO) != TPI_AUTO_WORD || !thor_panel_frames(io, 3)) {   // a try before may have worked by now
        io->wr(c, THOR_PANEL_W_CTL, TPT_START, 1u);
        (void)thor_panel_frames(io, 1);
        io->wr(c, THOR_PANEL_W_INTF, TPI_AUTO, TPI_AUTO_WORD);
        if (!thor_panel_frames(io, 3)) {s->clk_why = THOR_CLK_FRAMES; ++s->clk_retry; return 0;}
    }
    s->rf_off = 0;
    return 1;
}
static inline int thor_panel_no_gate(struct thor_panel *s, const struct thor_panel_io *io, uint32_t why) {
    s->clk_why = why;
    (void)thor_panel_clk_on(s, io);   // a stopped refresh stays stopped until the panel wakes (no TE now)
    return 0;
}
// After a complete off. 1: the clocks are stopped. 0: they are not; the panel is dark all the same.
static inline int thor_panel_gate(struct thor_panel *s, const struct thor_panel_io *io) {
    void *c = io->ctx;
    if (s->level < 5u || s->clk_why || s->clk_off || s->rf_off || s->disabled || !(s->slept >> THOR_PANEL_TOP & 1u)) return 0;
    static const struct {uint8_t w; uint16_t off; uint32_t v;} kWant[] THOR_PANEL_CONST = {
        {THOR_PANEL_W_CC, 0x08, 1}, {THOR_PANEL_W_CC, 0x34, 1}, {THOR_PANEL_W_CC, 0x30, 1}, {THOR_PANEL_W_CC, 0x3c, 1},
        {THOR_PANEL_W_TOP, TPN_HW, TPN_HW_V2_7}, {THOR_PANEL_W_TOP, TPN_CTRL, TPN_CTRL_TOP}, {THOR_PANEL_W_TOP, TPN_LANE_CTRL, TPN_LANE_FORCE},
        {THOR_PANEL_W_PHY, TPP_LANE_CTRL1, TPP_CLK_CONT},
        {THOR_PANEL_W_CTL, TPT_INTF_ACTIVE, 4}, {THOR_PANEL_W_CTL, TPT_FLUSH, 0}, {THOR_PANEL_W_INTF, TPI_TEAR_ON, 1},
        {THOR_PANEL_W_INTF, TPI_SYNC, TPI_SYNC_WORD}, {THOR_PANEL_W_INTF, TPI_START_POS, TPI_LINES}, {THOR_PANEL_W_INTF, TPI_AUTO, TPI_AUTO_WORD}};
    if (!thor_panel_mdp_runs(io)) {s->clk_why = THOR_CLK_WORDS; return 0;}
    for (unsigned i = 0; i < sizeof kWant / sizeof kWant[0]; ++i)
        if (io->rd(c, kWant[i].w, kWant[i].off) != kWant[i].v) {s->clk_why = THOR_CLK_WORDS; return 0;}   // nothing was written
    s->rf_off = 1;
    io->wr(c, THOR_PANEL_W_INTF, TPI_SYNC, TPI_SYNC_NO_TE);
    io->wr(c, THOR_PANEL_W_INTF, TPI_AUTO, 0u);
    int idle = 0;
    for (unsigned i = 0; i < 100u && !idle; ++i) {
        io->sleep_us(c, 1000u);
        const uint32_t line = io->rd(c, THOR_PANEL_W_INTF, TPI_LINE) & 0xffffu;
        idle = line == 0u || line >= TPI_LINES;
    }
    io->wr(c, THOR_PANEL_W_INTF, TPI_SYNC, TPI_SYNC_WORD);
    const uint32_t f = io->rd(c, THOR_PANEL_W_INTF, TPI_FRAMES);
    io->sleep_us(c, 20000u);
    if (!idle || io->rd(c, THOR_PANEL_W_INTF, TPI_FRAMES) != f || io->rd(c, THOR_PANEL_W_INTF, TPI_AUTO) != 0u ||
        (io->rd(c, THOR_PANEL_W_TOP, TPN_STATUS0) & 0x1fu)) return thor_panel_no_gate(s, io, THOR_CLK_DRAIN);
    s->clk_off = 1;
    io->wr(c, THOR_PANEL_W_TOP, TPN_LANE_CTRL, 0u);
    io->wr(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1, 0u);   // both hold the clock lane in high speed (T190F: the first alone is not enough)
    unsigned n = 0;
    while ((io->rd(c, THOR_PANEL_W_TOP, TPN_LANE_STATUS) & 0x1fu) != 0x1fu && ++n < 100u) io->sleep_us(c, 100u);
    s->clk_lane = io->rd(c, THOR_PANEL_W_TOP, TPN_LANE_STATUS);
    if (n >= 100u || io->rd(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1) != 0u) return thor_panel_no_gate(s, io, THOR_CLK_LANES);
    for (unsigned i = 0; i < 4u; ++i) {
        const uint32_t o = thor_panel_branch(i);
        io->wr(c, THOR_PANEL_W_CC, o, 0u);
        for (n = 0; !(io->rd(c, THOR_PANEL_W_CC, o) & TPC_OFF) && n < 200u; ++n) io->sleep_us(c, 2);
        if (io->rd(c, THOR_PANEL_W_CC, o) != TPC_OFF) return thor_panel_no_gate(s, io, THOR_CLK_HALT);
    }
    ++s->gates;
    return 1;
}
// A panel its owner started again has the owner's brightness, not the last one sent.
static inline void thor_panel_seen(struct thor_panel *s, uint32_t avail) {
    for (unsigned p = 0; p < THOR_PANEL_N; ++p) if ((avail & ~s->had) >> p & 1u) s->bl_sent[p] = 0;
    s->had = avail;
}
// Level 7: the bottom path may go down: both panels asleep, wanted dark for THOR_DOWN_MS.
#define THOR_DOWN_MS 60000u
static inline int thor_panel_down_due(const struct thor_panel *s, uint32_t want, uint64_t dark_ms) {
    return s->level >= 7u && want && !s->disabled && s->dark == 3u && s->slept == 3u && dark_ms >= THOR_DOWN_MS;
}
// The bottom panel may be started: its precheck needs the top panel's frames.
static inline int thor_panel_top_runs(const struct thor_panel *s, uint32_t want) {
    return !want && !(s->dark & 1u << THOR_PANEL_TOP) && !s->rf_off && !s->clk_off;
}
// avail: bit p set while panel p can be reached (the bottom only while ThorBdsi keeps it lit).
// All panels that are dark on again. 1: nothing is dark any more. A panel that is no longer reachable was taken down by its owner.
static inline int thor_panel_on(struct thor_panel *s, const struct thor_panel_io *io, uint32_t avail) {
    s->dark &= avail; s->slept &= avail;
    if (!s->dark && !s->rf_off && !s->clk_off) return 1;
    const uint32_t t0 = io->now_us(io->ctx);
    uint32_t ready = 0;
    int woke = 0;
    (void)thor_panel_clk_on(s, io);   // not on: the top panel's packets are refused below, the caller comes again
    for (unsigned p = 0; p < THOR_PANEL_N; ++p) {
        if (!(s->dark >> p & 1u)) continue;
        if (!(s->slept >> p & 1u)) {ready |= 1u << p; continue;}
        if (!thor_panel_dcs(s, io, p, 0x11u)) {ready |= 1u << p; woke = 1;}
    }
    if (woke) io->sleep_us(io->ctx, 120000u);
    if ((ready | ~s->dark) & 1u << THOR_PANEL_TOP) (void)thor_panel_refresh_on(s, io);   // frames before 29; 29 is sent without them too
    for (unsigned p = 0; p < THOR_PANEL_N; ++p)
        if ((ready >> p & 1u) && !thor_panel_dcs(s, io, p, 0x29u)) {s->dark &= ~(1u << p); s->slept &= ~(1u << p);}
    if (s->dark || s->rf_off || s->clk_off) {++s->retries; return 0;}
    s->bl_sent[THOR_PANEL_TOP] = s->bl_sent[THOR_PANEL_BOT] = 0;   // the brightness once more after every on
    ++s->ons;
    s->on_us = io->now_us(io->ctx) - t0;
    return 1;
}
// Panels that are lit, reachable and proven off. 1 done (or nothing to do), 0 something failed: the caller turns everything on.
static inline int thor_panel_off(struct thor_panel *s, const struct thor_panel_io *io, uint32_t avail) {
    if (s->level < 2u || s->disabled) return 0;
    uint32_t todo = 0;
    for (unsigned p = 0; p < THOR_PANEL_N; ++p) {
        const uint32_t bit = 1u << p;
        if (!(avail & bit) || (s->dark & bit) || (s->bad & bit)) continue;
        if (!(s->proven & bit)) {
            if (thor_panel_dcs(s, io, p, 0x29u)) {s->bad |= bit; continue;}
            s->proven |= bit;
        }
        todo |= bit;
    }
    if (s->bad & 1u << THOR_PANEL_TOP) {s->disabled = 1; return 0;}   // the bottom alone is not turned off: the key would not bring it back
    if (!todo) return 1;
    for (unsigned p = 0; p < THOR_PANEL_N; ++p) {
        if (!(todo >> p & 1u)) continue;
        s->dark |= 1u << p;
        if (thor_panel_dcs(s, io, p, 0x28u)) {s->disabled = 1; return 0;}
    }
    ++s->offs;
    io->sleep_us(io->ctx, 50000u);
    if (s->level < 4u || io->lit(io->ctx)) return 1;
    for (unsigned p = 0; p < THOR_PANEL_N; ++p) {
        if (!(todo >> p & 1u)) continue;
        s->slept |= 1u << p;
        if (thor_panel_dcs(s, io, p, 0x10u)) {s->disabled = 1; io->sleep_us(io->ctx, 120000u); return 0;}
    }
    io->sleep_us(io->ctx, 120000u);
    return 1;
}

// ---- Brightness, DCS 51. Top: 12 bits, high byte first, high speed (patch 0028 icna35xx_bl_update_status). Bottom: 8 bits, low byte first
// (patch 0057, ThorBdsi.h packet "51 40"). Luminance of the top panel goes with (DBV / 4096) ^ 2.2, so equal steps of light need the table
// below: armada-os/armada dfed5d61e344 patch 0060 (measured numbers), end 3413 = the vendor's ceiling, which the panel itself does not
// enforce. The same curve is assumed for the bottom panel. The floors keep the lowest setting visible. ----
#define THOR_PANEL_TOP_MAX 3413u
#define THOR_PANEL_TOP_MIN 150u
#define THOR_PANEL_BOT_MAX 255u
#define THOR_PANEL_BOT_MIN 8u
static const uint16_t thor_panel_levels[129] THOR_PANEL_CONST = {
    0, 376, 516, 620, 707, 782, 849, 911, 968, 1021, 1072, 1118, 1164, 1207, 1248, 1288,
    1327, 1363, 1399, 1434, 1468, 1501, 1533, 1564, 1595, 1625, 1654, 1682, 1711, 1738, 1765, 1791,
    1817, 1843, 1868, 1893, 1917, 1941, 1965, 1988, 2011, 2034, 2056, 2079, 2101, 2122, 2143, 2165,
    2186, 2206, 2226, 2246, 2266, 2286, 2306, 2325, 2344, 2363, 2381, 2401, 2419, 2436, 2455, 2473,
    2491, 2508, 2526, 2543, 2561, 2577, 2594, 2611, 2627, 2644, 2661, 2676, 2693, 2709, 2725, 2741,
    2756, 2772, 2787, 2803, 2818, 2834, 2849, 2864, 2879, 2893, 2908, 2923, 2937, 2951, 2966, 2981,
    2995, 3009, 3023, 3037, 3051, 3065, 3078, 3092, 3106, 3119, 3133, 3146, 3160, 3173, 3186, 3199,
    3212, 3225, 3238, 3251, 3264, 3276, 3289, 3301, 3315, 3327, 3340, 3351, 3364, 3376, 3389, 3401,
    3413,
};
// value of max, linear in light, to the top panel's DBV
static inline uint32_t thor_panel_top_dbv(uint32_t value, uint32_t max) {
    if (!max) return THOR_PANEL_TOP_MAX;
    if (value > max) value = max;
    const uint64_t pos = (uint64_t)value * 128u * 256u / max;
    const uint32_t i = (uint32_t)(pos >> 8), f = (uint32_t)(pos & 255u);
    const uint32_t dbv = i >= 128u ? thor_panel_levels[128] : thor_panel_levels[i] + (uint32_t)(thor_panel_levels[i + 1u] - thor_panel_levels[i]) * f / 256u;
    return dbv < THOR_PANEL_TOP_MIN ? THOR_PANEL_TOP_MIN : dbv;
}
static inline uint32_t thor_panel_bot_dbv(uint32_t top_dbv) {
    const uint32_t v = top_dbv * THOR_PANEL_BOT_MAX / THOR_PANEL_TOP_MAX;
    return v < THOR_PANEL_BOT_MIN ? THOR_PANEL_BOT_MIN : v > THOR_PANEL_BOT_MAX ? THOR_PANEL_BOT_MAX : v;
}
// Sends want[p] where it differs from what panel p has; 0 = leave it. Never to a dark panel (patch 0028: a 51 to a panel that is not enabled
// can wedge the command engine). Three failures in a row end it for that panel. 1: something is left to send.
static inline int thor_panel_bl(struct thor_panel *s, const struct thor_panel_io *io, uint32_t avail, const uint32_t want[THOR_PANEL_N]) {
    int left = 0;
    for (unsigned p = 0; p < THOR_PANEL_N; ++p) {
        uint32_t v = want[p];
        if (s->level < 3u || !(avail >> p & 1u) || (s->dark >> p & 1u) || !v || s->bl_fail[p] >= 3u) continue;
        if (p == THOR_PANEL_TOP) v = v < THOR_PANEL_TOP_MIN ? THOR_PANEL_TOP_MIN : v > THOR_PANEL_TOP_MAX ? THOR_PANEL_TOP_MAX : v;
        else v = v < THOR_PANEL_BOT_MIN ? THOR_PANEL_BOT_MIN : v > THOR_PANEL_BOT_MAX ? THOR_PANEL_BOT_MAX : v;
        if (v == s->bl_sent[p]) continue;
        const uint32_t pkt[2] = {0xc0390003u, p == THOR_PANEL_TOP ? 0xff000051u | (v >> 8) << 8 | (v & 0xffu) << 16 : 0xff000051u | v << 8};
        const int rc = thor_panel_send(s, io, p, pkt, 2u, 1);
        if (rc) {s->err = rc; ++s->fails; ++s->bl_fail[p]; left = 1; continue;}
        s->bl_sent[p] = v; s->bl_fail[p] = 0; ++s->bl_n;
    }
    return left;
}

// ---- Who wants the panels dark. User (power key, lid, sysctl) and macOS (display sleep, a later step) are separate; dark while either is
// set. A key press while dark clears both and its release does nothing. ----
#define THOR_WANT_USER 1u
#define THOR_WANT_OS 2u
struct thor_want {uint32_t dark, swallow, lid_open_seen, lid, lid_same; uint32_t keys, lids;};
#define THOR_IDLE_POLL_MS 100u
// The touch threads' period: ms as it is, or the slow one in light sleep.
static inline uint32_t thor_panel_period(uint32_t level, uint32_t want, uint32_t dark, uint32_t ms) {
    return level >= 6u && (want & THOR_WANT_USER) && dark && ms < THOR_IDLE_POLL_MS ? THOR_IDLE_POLL_MS : ms;
}
enum {THOR_KEY_PRESS, THOR_KEY_SHORT, THOR_KEY_LONG};   // pressed; released after a short press; released after a long one
// macOS's own display sleep (its brightness goes to zero) and wake. Edges only: after a key press the panels stay lit although it still says 0.
static inline void thor_want_os(struct thor_want *w, uint32_t *was, int dark) {
    if (!*was == !dark) return;
    *was = dark ? 1u : 0u;
    if (dark) w->dark |= THOR_WANT_OS; else w->dark &= ~THOR_WANT_OS;
}
static inline void thor_want_key(struct thor_want *w, unsigned ev) {
    if (ev == THOR_KEY_PRESS) {
        if (w->dark) {w->dark = 0; w->swallow = 1; ++w->keys;}
        return;
    }
    if (w->swallow) {w->swallow = 0; return;}
    if (ev == THOR_KEY_SHORT) {w->dark |= THOR_WANT_USER; ++w->keys;}
}
// One look at the lid level (1 open, 0 closed). TLMM 17 has read 0 in every macOS round so far, lid open or not, so a closed level counts
// only after an open one was seen; three equal looks make a state.
static inline void thor_want_lid(struct thor_want *w, uint32_t level) {
    level &= 1u;
    if (level != w->lid) {w->lid = level; w->lid_same = 0;}
    if (++w->lid_same != 3u) return;
    if (level) {if (w->lid_open_seen) {w->dark = 0; ++w->lids;} w->lid_open_seen = 1;}
    else if (w->lid_open_seen) {w->dark |= THOR_WANT_USER; ++w->lids;}
}
#endif
