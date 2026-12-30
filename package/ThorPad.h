// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor gamepad MCU on QUP2 SE7 UART (thor-pad=1/2/3, ThorPad.cpp): the pure part. Window table, the store guard (exact
// address/value allow-list per window, TX only the two Armada init frames, byte-exact), the rsinput frame parser with resync, the
// STATUS decode, the GPIO burst counter, the per-second rate counter, the HID game pad report and descriptor, and the
// native_thor_pad[] layout with its row texts. No kernel headers, no device access. Host-tested by ThorPadTests.cpp. C and C++
// (BootLog.c includes it for the layout and the row texts).
// Approval: the device owner 2026-12-16 Q1 (docs/thor-input-next-plan.md section 5 and "2026-12-16 10:3x the device owner decisions"): raise TLMM 99/12 to
// power the MCU, vote clocks for QUP2 SE7 and configure 115200, then send the two init frames Armada sends on every boot.
// Sources:
//   PLAN = projects/s9-unixnu/docs/thor-input-next-plan.md section 1 (1.1 chain, 1.4 stores).
//   LNX  = hw/thor/probe2/linux-gamepad-20261216.txt (Armada readback: TLMM 12/99 201/3, 74/75 b, vote 0x52010 0x20406, S7 RCG
//          0 2601 180 c476 c2f6 8020, SE7 config words, rsinput.ko SET_PAR bytes 05 01 00 00 00 06 00 00 00 02 at 0x1b10, tx: 29).
//   RSI  = ROCKNIX patches/linux/0031_input--Add-driver-for-RSInput-Gamepad.patch (rsinput.c): frame :137-167, compute_checksum and
//          rsinput_send_command :193-230, init :232-271, handle_cmd_commod :273-297, handle_cmd_status :298-370, process :372-410.
//   KIT  = the Mac build host out/feeds/UniXNU-sm8550-common-d37b04b3/kits/Sm8550Platform/Sm8550GeniUart.c (115200: m 384, n 15625,
//          7372800 Hz = 300 MHz x 384 / 15625; M = m, N = ~(n - m), D = ~n, CFG SRC_SEL 6 HID_DIV 1 MODE 2).
//   GENI = Linux geni-se.h / qcom_geni_serial.c via the Mac build host QcaBluetooth src/qbt_geni_regs.h (register offsets, S_IRQ bits: GP_IRQ_0
//          parity 9, GP_IRQ_1 framing 10, GP_IRQ_2/3 break 11/12, RX_FIFO_RD_ERR 24, RX_FIFO_WR_ERR 25; RX_FIFO_STATUS word count
//          24:0, RX_LAST 31, last byte count 30:28).
//   HIDF = IOHIDFamily IOHIDEventDriver.cpp (cache/scratch/thor-input-next): game pad elements :3046-3115, AC Home :2143-2146,
//          buttons 1..8 + DPad all present :1019-1021, mapping :3330-3385.
#ifndef THOR_PAD_H
#define THOR_PAD_H
#include <stdint.h>

// ---- Windows (one 4 KiB page each). Writable: the four TLMM pin pages, the GCC vote page, the GCC S7 RCG page, the SE7 page. ----
enum {THOR_PAD_W_T12, THOR_PAD_W_T74, THOR_PAD_W_T75, THOR_PAD_W_T99, THOR_PAD_W_VOTE, THOR_PAD_W_S7, THOR_PAD_W_SE7, THOR_PAD_W_RW,
      THOR_PAD_W_HALT = THOR_PAD_W_RW, THOR_PAD_NWIN};   // HALT (GCC 0x123000, wrapper branch CBCRs) is mapped read-only
#define THOR_PAD_TLMM_BASE 0x0f100000ULL
#define THOR_PAD_PIN_EN 12u          // MCU enable (DT mcu-en-active: gpio, pull-down; driven high)
#define THOR_PAD_PIN_TX 74u          // SoC TX -> MCU RX (qup2_se7 function 2)
#define THOR_PAD_PIN_RX 75u          // MCU TX -> SoC RX
#define THOR_PAD_PIN_PWR 99u         // vdd_mcu_3v3 regulator-fixed enable, active high, 10 ms startup
static const uint64_t thor_pad_win_phys[THOR_PAD_NWIN] = {
    THOR_PAD_TLMM_BASE + 12u * 0x1000u, THOR_PAD_TLMM_BASE + 74u * 0x1000u, THOR_PAD_TLMM_BASE + 75u * 0x1000u,
    THOR_PAD_TLMM_BASE + 99u * 0x1000u, 0x00152000ULL, 0x0011e000ULL, 0x0089c000ULL, 0x00123000ULL};
static inline int thor_pad_win_rw(unsigned w) {return w < THOR_PAD_W_RW;}
// TLMM: CTL +0 (pull 1:0, func 5:2, drive 8:6, OE 9), IO +4 (bit 0 in, bit 1 out).
#define THOR_PAD_CTL 0x0u
#define THOR_PAD_IO 0x4u
#define THOR_PAD_CTL_GPIO_PU 0x3u    // GPIO input, pull-up (step A: both UART pads idle high before the mux)
#define THOR_PAD_CTL_UART 0xbu       // function 2 (qup2_se7), pull-up, 2 mA: LNX 74/75 "b"
#define THOR_PAD_CTL_OUT 0x201u      // OE, GPIO, 2 mA, pull-down: LNX 12/99 "201"
#define THOR_PAD_IO_HIGH 0x2u        // GPIO_OUT high
// GCC (base 0x100000; offsets inside the page).
#define THOR_PAD_VOTE_OFF 0x010u     // 0x52010: QUP2 branch votes
#define THOR_PAD_VOTE_BITS 0x00020006u   // bit 17 S7, bit 2 wrap2 m_ahb, bit 1 wrap2 s_ahb (LNX 0x20406 minus SE6's bit 10)
#define THOR_PAD_S7_CBCR 0x88cu      // 0x1e88c, CLK_OFF bit 31
#define THOR_PAD_RCG_CMD 0x898u      // 0x1e898: UPDATE bit 0, ROOT_EN bit 1, ROOT_OFF bit 31 (read-only)
#define THOR_PAD_RCG_CFG 0x89cu
#define THOR_PAD_RCG_M 0x8a0u
#define THOR_PAD_RCG_N 0x8a4u
#define THOR_PAD_RCG_D 0x8a8u
#define THOR_PAD_RCG_DFSR 0x8acu     // DFS enable bit 0 must read 0 (LNX 0x8020); never written here
#define THOR_PAD_M_115200 0x180u     // 384
#define THOR_PAD_N_115200 0xc476u    // ~(15625 - 384) & 0xffff
#define THOR_PAD_D_115200 0xc2f6u    // ~15625 & 0xffff
#define THOR_PAD_CFG_115200 0x2601u  // SRC_SEL 6 (GPLL0 out even, 300 MHz), HID_DIV 1 (no division), MODE 2 (dual edge): LNX CFG
#define THOR_PAD_CMD_UPDATE 0x1u
#define THOR_PAD_HZ 7372800u         // = 16 x 115200 x 4 (CLK_CFG divider 4)
#define THOR_PAD_HALT_SAHB 0x3d0u    // 0x233d0 wrap2 s_ahb
#define THOR_PAD_HALT_MAHB 0x3ccu
#define THOR_PAD_HALT_CORE 0x3d4u
#define THOR_PAD_HALT_CORE2X 0x004u
#define THOR_PAD_CLK_OFF 0x80000000u
// SE7 (GENI).
#define THOR_PAD_SE_OUTPUT 0x024u
#define THOR_PAD_SE_CGC 0x028u
#define THOR_PAD_SE_STATUS 0x040u    // bit 0 M active, bit 12 S active
#define THOR_PAD_SE_MCLK 0x048u
#define THOR_PAD_SE_SCLK 0x04cu
#define THOR_PAD_SE_IFDIS 0x064u
#define THOR_PAD_SE_FWREV 0x068u     // protocol 15:8 (2 = UART)
#define THOR_PAD_SE_SFWREV 0x06cu
#define THOR_PAD_SE_CLKSEL 0x07cu
#define THOR_PAD_SE_DMA_MODE 0x258u
#define THOR_PAD_SE_TX_LEN 0x270u
#define THOR_PAD_SE_M_CMD 0x600u
#define THOR_PAD_SE_M_IRQ 0x610u
#define THOR_PAD_SE_M_IRQ_EN 0x614u
#define THOR_PAD_SE_M_CLEAR 0x618u
#define THOR_PAD_SE_S_CMD 0x630u
#define THOR_PAD_SE_S_IRQ 0x640u
#define THOR_PAD_SE_S_IRQ_EN 0x644u
#define THOR_PAD_SE_S_CLEAR 0x648u
#define THOR_PAD_SE_TX_FIFO 0x700u
#define THOR_PAD_SE_RX_FIFO 0x780u
#define THOR_PAD_SE_TX_STATUS 0x800u
#define THOR_PAD_SE_RX_STATUS 0x804u
#define THOR_PAD_SE_IRQ_EN 0xe1cu    // read only here
#define THOR_PAD_SE_HW0 0xe24u
#define THOR_PAD_SE_HW1 0xe28u
#define THOR_PAD_START_READ 0x08000080u   // UART_START_READ (1 << 27) | UART_PARAM_RFR_OPEN (bit 7): LNX S_CMD0
#define THOR_PAD_START_TX 0x08000000u     // UART_START_TX (1 << 27): LNX M_CMD0
#define THOR_PAD_CLEAR_ALL 0xffffffffu
#define THOR_PAD_M_DONE 0x1u
#define THOR_PAD_RX_WC(s) ((s) & 0x1ffffffu)
#define THOR_PAD_RX_LAST(s) (((s) >> 31) & 1u)
#define THOR_PAD_RX_LASTB(s) (((s) >> 28) & 7u)
#define THOR_PAD_S_PARITY (1u << 9)
#define THOR_PAD_S_FRAMING (1u << 10)
#define THOR_PAD_S_BREAK ((1u << 11) | (1u << 12))
#define THOR_PAD_S_RD_ERR (1u << 24)
#define THOR_PAD_S_WR_ERR (1u << 25)    // RX FIFO overrun
#define THOR_PAD_RX_FIFO_WORDS 32u
// SE7 configuration: LNX readback values, except DMA_MODE 0 (FIFO, polled). Written in this order, then the pins are muxed, then
// S_CMD0 starts the read. Two clears first (geni_se_irq_clear).
#define THOR_PAD_NCFG 24u
static const uint32_t thor_pad_se_cfg[THOR_PAD_NCFG][2] = {
    {0x618, 0xffffffffu}, {0x648, 0xffffffffu},                     // M/S_IRQ_CLEAR
    {0x028, 0x7f}, {0x024, 0x7f},                                   // CGC, OUTPUT_CTRL
    {0x048, 0x41}, {0x04c, 0x41},                                   // M/S_CLK_CFG: divider 4, enabled
    {0x258, 0x0},                                                   // DMA_MODE_EN: FIFO
    {0x25c, 0x2}, {0x268, 0x8}, {0x26c, 0x0},                       // TX_TRANS_CFG (CTS ignored), TX_WORD_LEN, TX_STOP_BIT
    {0x280, 0x0}, {0x28c, 0x8}, {0x294, 0xa0},                      // RX_TRANS_CFG, RX_WORD_LEN, RX_STALE
    {0x2a4, 0x0}, {0x2a8, 0x0}, {0x2ac, 0x0},                       // TX/RX parity, MANUAL_RFR
    {0x260, 0x4380e}, {0x264, 0xc3e0e}, {0x284, 0x4380e}, {0x288, 0xc3e0e},   // packing: 4 bytes per word, low byte first
    {0x810, 0x2}, {0x814, 0x1e},                                    // RX_WATERMARK, RX_RFR_WATERMARK
    {0x614, 0x33c0007eu}, {0x644, 0x03003e3eu},                     // M/S_IRQ_EN as Linux (the GIC line stays unattached)
};

// ---- The two init frames (Armada rsinput.ko, seq 0 and 1): the only bytes ever transmitted. ----
#define THOR_PAD_NTX 2u
#define THOR_PAD_TX0_LEN 10u
#define THOR_PAD_TX1_LEN 19u
static const uint8_t thor_pad_tx0[THOR_PAD_TX0_LEN] = {0xa5, 0xd3, 0x5a, 0x3d, 0x00, 0x01, 0x01, 0x00, 0x02, 0x02};
static const uint8_t thor_pad_tx1[THOR_PAD_TX1_LEN] = {0xa5, 0xd3, 0x5a, 0x3d, 0x01, 0x01, 0x0a, 0x00,
                                                       0x05, 0x01, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x02, 0x0a};
#define THOR_PAD_TX_GAP_MS 100u      // RSI: msleep(100) between the version request and SET_PAR
#define THOR_PAD_TX_AFTER_RX_MS 3000u   // mode 2/3: listen this long first (the pre-init window)
static inline unsigned thor_pad_tx_len(unsigned f) {return f == 0 ? THOR_PAD_TX0_LEN : f == 1 ? THOR_PAD_TX1_LEN : 0u;}
static inline unsigned thor_pad_tx_words(unsigned f) {return (thor_pad_tx_len(f) + 3u) / 4u;}
// FIFO word i of frame f: bytes 4i..4i+3 low first, zero past the end (TX_TRANS_LEN bounds what goes out).
static inline uint32_t thor_pad_tx_word(unsigned f, unsigned i) {
    const uint8_t *b = f == 0 ? thor_pad_tx0 : f == 1 ? thor_pad_tx1 : (const uint8_t *)0;
    const unsigned n = thor_pad_tx_len(f);
    uint32_t w = 0;
    if (!b) return 0;
    for (unsigned k = 0; k < 4u; ++k) if (4u * i + k < n) w |= (uint32_t)b[4u * i + k] << (8u * k);
    return w;
}
// ctx of a TX store: frame << 8 | FIFO word index (TX_LEN and M_CMD use word index 0).
static inline uint32_t thor_pad_tx_ctx(unsigned f, unsigned i) {return (f << 8) | (i & 0xffu);}

// ---- The store guard. Every device store of ThorPad.cpp passes this first (thor_pad_store_guard there). ----
// w window, off offset inside its page, value the word, ctx: the vote word read just before (VOTE) or thor_pad_tx_ctx (TX stores),
// mode the thor-pad mode (TX stores need mode >= 2). Returns 1 only for an entry of the allow-list below.
static inline int thor_pad_store_ok(unsigned w, uint32_t off, uint32_t value, uint32_t ctx, unsigned mode) {
    if (mode < 1u || mode > 3u) return 0;
    switch (w) {
    case THOR_PAD_W_T74: case THOR_PAD_W_T75:
        return off == THOR_PAD_CTL && (value == THOR_PAD_CTL_GPIO_PU || value == THOR_PAD_CTL_UART);
    case THOR_PAD_W_T99: case THOR_PAD_W_T12:
        return (off == THOR_PAD_IO && value == THOR_PAD_IO_HIGH) || (off == THOR_PAD_CTL && value == THOR_PAD_CTL_OUT);
    case THOR_PAD_W_VOTE:
        return off == THOR_PAD_VOTE_OFF && value == (ctx | THOR_PAD_VOTE_BITS);
    case THOR_PAD_W_S7:
        return (off == THOR_PAD_RCG_M && value == THOR_PAD_M_115200) || (off == THOR_PAD_RCG_N && value == THOR_PAD_N_115200) ||
               (off == THOR_PAD_RCG_D && value == THOR_PAD_D_115200) || (off == THOR_PAD_RCG_CFG && value == THOR_PAD_CFG_115200) ||
               (off == THOR_PAD_RCG_CMD && value == THOR_PAD_CMD_UPDATE);
    case THOR_PAD_W_SE7:
        for (unsigned i = 0; i < THOR_PAD_NCFG; ++i) if (off == thor_pad_se_cfg[i][0] && value == thor_pad_se_cfg[i][1]) return 1;
        if (off == THOR_PAD_SE_S_CMD) return value == THOR_PAD_START_READ;
        if (off == THOR_PAD_SE_TX_LEN || off == THOR_PAD_SE_M_CMD || off == THOR_PAD_SE_TX_FIFO) {
            const unsigned f = ctx >> 8, i = ctx & 0xffu;
            if (mode < 2u || f >= THOR_PAD_NTX) return 0;
            if (off == THOR_PAD_SE_TX_LEN) return i == 0 && value == thor_pad_tx_len(f);
            if (off == THOR_PAD_SE_M_CMD) return i == 0 && value == THOR_PAD_START_TX;
            return i < thor_pad_tx_words(f) && value == thor_pad_tx_word(f, i);
        }
        return 0;
    default:
        return 0;
    }
}

// The TX budget: each init frame goes out once, in order, and each store of it once. Frame f: TX_TRANS_LEN, then M_CMD0, then its FIFO
// words 0, 1, ... in order; frame 1 only after every store of frame 0. thor_pad_tx_take marks and returns 1 when the store (an SE7 TX
// store that already passed thor_pad_store_ok) is the next one due; 0 otherwise. Any other store returns 1 untouched.
struct thor_pad_tx_budget {uint32_t used;};   // bit f * 8 + 0 TX_LEN, + 1 M_CMD, + 2 + i word i
static inline int thor_pad_tx_take(struct thor_pad_tx_budget *b, unsigned w, uint32_t off, uint32_t ctx) {
    if (w != THOR_PAD_W_SE7 || (off != THOR_PAD_SE_TX_LEN && off != THOR_PAD_SE_M_CMD && off != THOR_PAD_SE_TX_FIFO)) return 1;
    const unsigned f = ctx >> 8, i = ctx & 0xffu;
    if (f >= THOR_PAD_NTX) return 0;
    const uint32_t all0 = ((1u << (2u + thor_pad_tx_words(0))) - 1u);
    if (f == 1u && (b->used & all0) != all0) return 0;
    const unsigned base = 8u * f;
    unsigned bit;
    if (off == THOR_PAD_SE_TX_LEN) bit = 0;
    else if (off == THOR_PAD_SE_M_CMD) bit = 1;
    else bit = 2u + i;
    if (bit >= 2u + thor_pad_tx_words(f) || (b->used >> (base + bit)) & 1u) return 0;
    if (bit && !((b->used >> (base + bit - 1u)) & 1u)) return 0;   // the store before it in the frame
    b->used |= 1u << (base + bit);
    return 1;
}

// ---- rsinput frames: A5 D3 5A 3D, seq, cmd, len LE16, payload, XOR of seq..last payload byte. ----
#define THOR_PAD_CMD_COMMOD 0x01u
#define THOR_PAD_CMD_STATUS 0x02u
#define THOR_PAD_SUB_VERSION 0x02u
#define THOR_PAD_SUB_SETPAR 0x05u
#define THOR_PAD_MAX_PAYLOAD 64u      // the version reply carries 34 bytes; STATUS 14
#define THOR_PAD_MAX_FRAME (9u + THOR_PAD_MAX_PAYLOAD)
#define THOR_PAD_BUF 128u
static inline uint8_t thor_pad_xor(const uint8_t *f, unsigned frame_len) {   // RSI compute_checksum(data, frame_length)
    uint8_t x = 0;
    for (unsigned i = 4; i + 1u < frame_len; ++i) x ^= f[i];
    return x;
}
// rsinput_send_command into out (>= 9 + len bytes); returns the frame length.
static inline unsigned thor_pad_build(uint8_t seq, uint8_t cmd, const uint8_t *payload, unsigned len, uint8_t *out) {
    unsigned n = 0;
    out[n++] = 0xa5; out[n++] = 0xd3; out[n++] = 0x5a; out[n++] = 0x3d;
    out[n++] = seq; out[n++] = cmd; out[n++] = (uint8_t)(len & 0xffu); out[n++] = (uint8_t)((len >> 8) & 0xffu);
    for (unsigned i = 0; i < len; ++i) out[n++] = payload[i];
    out[n] = thor_pad_xor(out, n + 1u);
    return n + 1u;
}
// Streaming parser. Unlike rsinput (which skips a whole frame length on a bad checksum and needs a chunk to start on a header), a bad
// header, an over-long length or a bad checksum drops one byte and searches again, so frames resync after garbage or a lost byte.
struct thor_pad_parser {
    uint8_t buf[THOR_PAD_BUF];
    unsigned n;
    uint32_t frames, cksum, badlen, junk;
};
static inline void thor_pad_parser_init(struct thor_pad_parser *p) {p->n = 0; p->frames = p->cksum = p->badlen = p->junk = 0;}
static inline void thor_pad_drop(struct thor_pad_parser *p, unsigned k) {
    for (unsigned i = k; i < p->n; ++i) p->buf[i - k] = p->buf[i];
    p->n -= k;
}
static inline void thor_pad_push(struct thor_pad_parser *p, uint8_t b) {
    if (p->n >= THOR_PAD_BUF) {thor_pad_drop(p, 1); ++p->junk;}   // never reached when thor_pad_next runs after every push
    p->buf[p->n++] = b;
}
// The next whole frame, copied to out (THOR_PAD_MAX_FRAME bytes); returns its length, 0 when none is complete yet.
static inline unsigned thor_pad_next(struct thor_pad_parser *p, uint8_t *out) {
    static const uint8_t hdr[4] = {0xa5, 0xd3, 0x5a, 0x3d};
    for (;;) {
        unsigned bad = 0;
        for (unsigned i = 0; i < 4u && i < p->n; ++i) if (p->buf[i] != hdr[i]) {bad = 1; break;}
        if (bad) {thor_pad_drop(p, 1); ++p->junk; continue;}
        if (p->n < 8u) return 0;
        const unsigned len = (unsigned)p->buf[6] | (unsigned)p->buf[7] << 8;
        if (len > THOR_PAD_MAX_PAYLOAD) {++p->badlen; thor_pad_drop(p, 1); ++p->junk; continue;}
        const unsigned total = 9u + len;
        if (p->n < total) return 0;
        if (thor_pad_xor(p->buf, total) != p->buf[total - 1u]) {++p->cksum; thor_pad_drop(p, 1); ++p->junk; continue;}
        for (unsigned i = 0; i < total; ++i) out[i] = p->buf[i];
        thor_pad_drop(p, total);
        ++p->frames;
        return total;
    }
}

// ---- STATUS decode (RSI handle_cmd_status with the Thor parameters: no invert-* in the DT, every deadzone/antideadzone/center 0,
// trigger max 1552). ----
#define THOR_PAD_STATUS_PAYLOAD 14u
#define THOR_PAD_TRIGGER_MAX 1552
#define THOR_PAD_AXIS_MAX 1408
// Button bits (RSI keymap): 0 DPAD_UP 1 DPAD_DOWN 2 DPAD_LEFT 3 DPAD_RIGHT 4 NORTH 5 WEST 6 EAST 7 SOUTH 8 TL 9 TR 10 SELECT 11 START
// 12 THUMBL 13 THUMBR 14 MODE 15 BACK.
enum {THOR_PAD_B_UP, THOR_PAD_B_DOWN, THOR_PAD_B_LEFT, THOR_PAD_B_RIGHT, THOR_PAD_B_NORTH, THOR_PAD_B_WEST, THOR_PAD_B_EAST,
      THOR_PAD_B_SOUTH, THOR_PAD_B_TL, THOR_PAD_B_TR, THOR_PAD_B_SELECT, THOR_PAD_B_START, THOR_PAD_B_THUMBL, THOR_PAD_B_THUMBR,
      THOR_PAD_B_MODE, THOR_PAD_B_BACK};
struct thor_pad_state {uint16_t buttons; int16_t lt, rt, lx, ly, rx, ry;};
static inline int16_t thor_pad_le16(const uint8_t *b) {return (int16_t)(uint16_t)((unsigned)b[0] | (unsigned)b[1] << 8);}
// RSI: int16_t raw_x = -(int16_t)(lo | hi << 8): the negation in int, stored back in int16 (wraps for -32768).
static inline int16_t thor_pad_neg16(int16_t v) {return (int16_t)(uint16_t)(-(int32_t)v);}
// f: a whole frame (header at 0). Returns 1 and fills s for a STATUS frame whose payload has the 14 bytes rsinput reads (RSI reads
// data[8..21] for any payload >= 6, past a shorter payload; this decodes only a full one).
static inline int thor_pad_decode(const uint8_t *f, unsigned frame_len, struct thor_pad_state *s) {
    if (frame_len < 9u || f[5] != THOR_PAD_CMD_STATUS) return 0;
    const unsigned len = (unsigned)f[6] | (unsigned)f[7] << 8;
    if (len < THOR_PAD_STATUS_PAYLOAD || frame_len != 9u + len) return 0;
    s->buttons = (uint16_t)((unsigned)f[8] | (unsigned)f[9] << 8);
    // RSI: z = trigger_left_max - raw (int16), then z < deadzone (0) ? 0 : z - antideadzone (0): a negative value reads 0.
    s->lt = (int16_t)(THOR_PAD_TRIGGER_MAX - thor_pad_le16(f + 10));
    s->rt = (int16_t)(THOR_PAD_TRIGGER_MAX - thor_pad_le16(f + 12));
    if (s->lt < 0) s->lt = 0;
    if (s->rt < 0) s->rt = 0;
    s->lx = thor_pad_neg16(thor_pad_le16(f + 14));
    s->ly = thor_pad_neg16(thor_pad_le16(f + 16));
    s->rx = thor_pad_neg16(thor_pad_le16(f + 18));
    s->ry = thor_pad_neg16(thor_pad_le16(f + 20));
    return 1;
}

// ---- HID game pad (thor-pad=3; ThorGamepadHid.cpp). Report 1, 15 bytes:
//   [0] id 1  [1..2] buttons 1-6 (bits 0-5), 9-16 (bits 6-13), 2 pad bits  [3] button 7 (L2)  [4] button 8 (R2), 0..255
//   [5] DPad up/down/right/left (bits 0-3, usages 0x90..0x93), 4 pad bits  [6] AC Home bit 0, 7 pad bits
//   [7..14] X, Y, Z, Rz signed 16-bit LE, logical -1408..1408 (left stick X/Y, right stick Z/Rz).
// Map: SOUTH 1, EAST 2, WEST 3, NORTH 4, TL 5, TR 6, triggers 7/8, THUMBL 9, THUMBR 10, SELECT 13, START 14, BACK 15, MODE AC Home. ----
#define THOR_PAD_HID_ID 1u
#define THOR_PAD_HID_LEN 15u
static inline uint8_t thor_pad_trigger8(int v) {
    if (v <= 0) return 0;
    if (v >= THOR_PAD_TRIGGER_MAX) return 255;
    return (uint8_t)((v * 255 + THOR_PAD_TRIGGER_MAX / 2) / THOR_PAD_TRIGGER_MAX);
}
static inline int16_t thor_pad_axis(int v) {return (int16_t)(v < -THOR_PAD_AXIS_MAX ? -THOR_PAD_AXIS_MAX : v > THOR_PAD_AXIS_MAX ? THOR_PAD_AXIS_MAX : v);}
static inline void thor_pad_hid_report(const struct thor_pad_state *s, uint8_t *r) {
    const unsigned b = s->buttons;
#define TPB(bit) ((b >> (bit)) & 1u)
    const unsigned hb = TPB(THOR_PAD_B_SOUTH) | TPB(THOR_PAD_B_EAST) << 1 | TPB(THOR_PAD_B_WEST) << 2 | TPB(THOR_PAD_B_NORTH) << 3 |
                        TPB(THOR_PAD_B_TL) << 4 | TPB(THOR_PAD_B_TR) << 5 |
                        TPB(THOR_PAD_B_THUMBL) << 6 | TPB(THOR_PAD_B_THUMBR) << 7 |   // buttons 9, 10
                        TPB(THOR_PAD_B_SELECT) << 10 | TPB(THOR_PAD_B_START) << 11 | TPB(THOR_PAD_B_BACK) << 12;   // 13, 14, 15
    r[0] = THOR_PAD_HID_ID;
    r[1] = (uint8_t)(hb & 0xffu); r[2] = (uint8_t)(hb >> 8);
    r[3] = thor_pad_trigger8(s->lt); r[4] = thor_pad_trigger8(s->rt);
    r[5] = (uint8_t)(TPB(THOR_PAD_B_UP) | TPB(THOR_PAD_B_DOWN) << 1 | TPB(THOR_PAD_B_RIGHT) << 2 | TPB(THOR_PAD_B_LEFT) << 3);
    r[6] = (uint8_t)TPB(THOR_PAD_B_MODE);
#undef TPB
    const int16_t ax[4] = {thor_pad_axis(s->lx), thor_pad_axis(s->ly), thor_pad_axis(s->rx), thor_pad_axis(s->ry)};
    for (unsigned i = 0; i < 4u; ++i) {r[7 + 2 * i] = (uint8_t)((uint16_t)ax[i] & 0xffu); r[8 + 2 * i] = (uint8_t)((uint16_t)ax[i] >> 8);}
}
#ifdef THOR_PAD_HID_DESCRIPTOR
// GD Game Pad application collection, report 1 (layout above). Every game controller element is inside the Game Pad collection, without
// NoPreferred/Relative flags (HIDF checkGameControllerElement); buttons 1-8 and the four DPad usages are all present and AC Home is
// declared, which IOHIDEventDriver needs before it dispatches game controller events (HIDF :1019-1021, :2143-2146, :3280).
static const uint8_t thor_pad_hid_descriptor[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x85, THOR_PAD_HID_ID,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x06, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x06, 0x81, 0x02,   // buttons 1-6
    0x19, 0x09, 0x29, 0x10, 0x95, 0x08, 0x81, 0x02,                                                 // buttons 9-16
    0x95, 0x02, 0x81, 0x03,                                                                         // pad
    0x19, 0x07, 0x29, 0x08, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02,                   // buttons 7, 8: 0..255
    0x05, 0x01, 0x09, 0x90, 0x09, 0x91, 0x09, 0x92, 0x09, 0x93, 0x25, 0x01, 0x75, 0x01, 0x95, 0x04, 0x81, 0x02,   // DPad
    0x95, 0x04, 0x81, 0x03,
    0x05, 0x0c, 0x0a, 0x23, 0x02, 0x95, 0x01, 0x81, 0x02,                                           // AC Home
    0x95, 0x07, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35, 0x16, 0x80, 0xfa, 0x26, 0x80, 0x05,
    0x75, 0x10, 0x95, 0x04, 0x81, 0x02,                                                             // X Y Z Rz
    0xc0,
};
#endif

// ---- thor-pad=4: the same hardware access as 3, but the HID device is an Xbox 360 wired controller, its face buttons follow a layout
// that can change while running, and user space can take the pad over to drive the pointer. ----
// Position and printed label are two facts. Position: rsinput's BTN_NORTH/WEST/EAST/SOUTH for bits 4..7. Label: the owner, device in hand
// (2026-12-25): A right, B bottom, X top, Y left; T32's first presses 40 80 10 20 agree with A B X Y. Not proven by a named single press.
#define THOR_PAD_LABEL_A THOR_PAD_B_EAST
#define THOR_PAD_LABEL_B THOR_PAD_B_SOUTH
#define THOR_PAD_LABEL_X THOR_PAD_B_NORTH
#define THOR_PAD_LABEL_Y THOR_PAD_B_WEST
// kern.thor_pad_ctl (int, read and write by any user; memory only).
#define THOR_PAD_CTL_POSITION 0x1u   // 0: the button printed A is A; 1: the bottom button is A (Xbox positions)
#define THOR_PAD_CTL_DESKTOP 0x2u    // user space drives the pointer: games see an idle pad. Ends THOR_PAD_LEASE_MS after the last write
#define THOR_PAD_CTL_ALL 0x3u
#define THOR_PAD_CTL_DEFAULT 0u   // at start: by printed label, the owner's choice (2026-12-28)
#define THOR_PAD_LEASE_MS 2000u
static inline int thor_pad_ctl_ok(int v) {return v >= 0 && ((unsigned)v & ~THOR_PAD_CTL_ALL) == 0;}
// The control word in force: desktop only while its lease (uptime ms of the last write) is fresh.
static inline unsigned thor_pad_ctl_now(unsigned ctl, uint32_t written_ms, uint32_t now_ms) {
    return (ctl & THOR_PAD_CTL_DESKTOP) && now_ms - written_ms >= THOR_PAD_LEASE_MS ? ctl & ~THOR_PAD_CTL_DESKTOP : ctl;
}
// MCU bits that act as Xbox A, B, X, Y (in this order) as a 4-bit mask.
static inline unsigned thor_pad_face(unsigned buttons, unsigned ctl) {
    static const uint8_t bit[2][4] = {{THOR_PAD_LABEL_A, THOR_PAD_LABEL_B, THOR_PAD_LABEL_X, THOR_PAD_LABEL_Y},
                                      {THOR_PAD_B_SOUTH, THOR_PAD_B_EAST, THOR_PAD_B_WEST, THOR_PAD_B_NORTH}};
    unsigned m = 0;
    for (unsigned i = 0; i < 4u; ++i) m |= ((buttons >> bit[ctl & THOR_PAD_CTL_POSITION][i]) & 1u) << i;
    return m;
}
// What games see. While the desktop has the pad, and after any change of the control word until every button and trigger is up, the pad is
// idle, so a press never reaches both sides and a held button never changes its meaning.
struct thor_pad_gate {unsigned ctl; int wait;};
static inline struct thor_pad_state thor_pad_gate_step(struct thor_pad_gate *g, unsigned ctl, const struct thor_pad_state *s) {
    static const struct thor_pad_state idle = {0, 0, 0, 0, 0, 0, 0};
    if (ctl != g->ctl) {g->ctl = ctl; g->wait = 1;}
    if (g->wait && !s->buttons && s->lt < THOR_PAD_TRIGGER_MAX / 8 && s->rt < THOR_PAD_TRIGGER_MAX / 8) g->wait = 0;
    return (ctl & THOR_PAD_CTL_DESKTOP) || g->wait ? idle : *s;
}
// Xbox 360 wired input report, 20 bytes: 0 type 0, 1 length 20, 2 up down left right start back L3 R3, 3 LB RB guide - A B X Y, 4 LT, 5 RT,
// 6..13 LX LY RX RY signed 16-bit LE with up positive (the MCU state follows Linux: up negative), 14..19 zero. XboxGamepad.dext of macOS
// passes this wire report through unchanged with the descriptor below. BACK (bit 15) has no Xbox button.
#define THOR_PAD_XBOX_VID 0x045eu
#define THOR_PAD_XBOX_PID 0x028eu
#define THOR_PAD_XBOX_LEN 20u
static inline int16_t thor_pad_axis16(int v) {return (int16_t)((int)thor_pad_axis(v) * 32767 / THOR_PAD_AXIS_MAX);}
static inline void thor_pad_xbox_report(const struct thor_pad_state *s, unsigned ctl, uint8_t *r) {
    static const uint8_t low[8] = {THOR_PAD_B_UP, THOR_PAD_B_DOWN, THOR_PAD_B_LEFT, THOR_PAD_B_RIGHT,
                                   THOR_PAD_B_START, THOR_PAD_B_SELECT, THOR_PAD_B_THUMBL, THOR_PAD_B_THUMBR};
    const unsigned b = s->buttons;
    for (unsigned i = 0; i < THOR_PAD_XBOX_LEN; ++i) r[i] = 0;
    r[1] = THOR_PAD_XBOX_LEN;
    for (unsigned i = 0; i < 8u; ++i) r[2] |= (uint8_t)(((b >> low[i]) & 1u) << i);
    r[3] = (uint8_t)(((b >> THOR_PAD_B_TL) & 1u) | ((b >> THOR_PAD_B_TR) & 1u) << 1 | ((b >> THOR_PAD_B_MODE) & 1u) << 2 | thor_pad_face(b, ctl) << 4);
    r[4] = thor_pad_trigger8(s->lt); r[5] = thor_pad_trigger8(s->rt);
    const int16_t ax[4] = {thor_pad_axis16(s->lx), thor_pad_axis16(-(int)s->ly), thor_pad_axis16(s->rx), thor_pad_axis16(-(int)s->ry)};
    for (unsigned i = 0; i < 4u; ++i) {r[6 + 2 * i] = (uint8_t)((uint16_t)ax[i] & 0xffu); r[7 + 2 * i] = (uint8_t)((uint16_t)ax[i] >> 8);}
}
// Rumble (trum=1 with thor-pad=4): the Xbox 360 output report 00 08 00 M0 M1 00 00 00, motors 0..255. macOS 26.7.2's
// XboxGamepadHIDServicePlugin (arm64e, 0x2c30: 8 bytes, report ID 0, output) and SDL (SDL_hidapi_xbox360.c RumbleJoystick: M0 low
// frequency, M1 high) send the same bytes. 1 and the motors when it is one; 01 03 xx (the ring light) and anything else is 0.
#define THOR_PAD_RUMBLE_LEN 8u
static inline int thor_pad_rumble_of(const uint8_t *r, uint32_t length, uint8_t *low, uint8_t *high) {
    if (length != THOR_PAD_RUMBLE_LEN || r[0] || r[1] != THOR_PAD_RUMBLE_LEN || r[2]) return 0;
    *low = r[3]; *high = r[4];
    return 1;
}
#ifdef THOR_PAD_HID_DESCRIPTOR
// The input layout macOS publishes for the Xbox 360 wired controller (XboxGamepad.dext, Xbox360Gamepad::newReportDescriptor), without its
// vendor output report: buttons 12-15 9 10 7 8, 5 6 11, 1-4, Z/Rz triggers, X/Y, Rx/Ry.
static const uint8_t thor_pad_xbox_descriptor[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x05, 0x01, 0x09, 0x3a, 0xa1, 0x02,
    0x75, 0x08, 0x95, 0x02, 0x05, 0x01, 0x09, 0x3f, 0x09, 0x3b, 0x81, 0x01,                         // type, length
    0x75, 0x01, 0x15, 0x00, 0x25, 0x01, 0x35, 0x00, 0x45, 0x01, 0x95, 0x04, 0x05, 0x09, 0x19, 0x0c, 0x29, 0x0f, 0x81, 0x02,
    0x95, 0x04, 0x09, 0x09, 0x09, 0x0a, 0x09, 0x07, 0x09, 0x08, 0x81, 0x02,
    0x95, 0x03, 0x09, 0x05, 0x09, 0x06, 0x09, 0x0b, 0x81, 0x02, 0x95, 0x01, 0x81, 0x01,
    0x95, 0x04, 0x19, 0x01, 0x29, 0x04, 0x81, 0x02,
    0x75, 0x08, 0x15, 0x00, 0x26, 0xff, 0x00, 0x35, 0x00, 0x46, 0xff, 0x00, 0x95, 0x02, 0x05, 0x01, 0x09, 0x32, 0x09, 0x35, 0x81, 0x02,
    0x75, 0x10, 0x16, 0x00, 0x80, 0x26, 0xff, 0x7f, 0x36, 0x00, 0x80, 0x46, 0xff, 0x7f,
    0x09, 0x01, 0xa1, 0x00, 0x95, 0x02, 0x09, 0x30, 0x09, 0x31, 0x81, 0x02, 0xc0,
    0x09, 0x01, 0xa1, 0x00, 0x95, 0x02, 0x09, 0x33, 0x09, 0x34, 0x81, 0x02, 0xc0,
    0x75, 0x08, 0x95, 0x06, 0x81, 0x01, 0xc0, 0xc0,
};
#endif
// kern.thor_pad (read only): the pad as the MCU reports it, untouched by layout and gate. PocketDeck reads it for the pointer mode.
#define THOR_PAD_LIVE_MAGIC 0x31504154u   // "TAP1"
struct thor_pad_live {uint32_t magic, frames, age_ms, ctl; uint16_t buttons; int16_t lt, rt, lx, ly, rx, ry, zero;};

// ---- GPIO sampling of TLMM 75 before the mux (PLAN pad=1). A burst is a low sample after at least THOR_PAD_IDLE_US of high. ----
#define THOR_PAD_IDLE_US 500u
struct thor_pad_burst {uint32_t samples, low, bursts, first_us, last_us, min_gap_us; uint32_t high_since_us; int prev;};
static inline void thor_pad_burst_init(struct thor_pad_burst *b) {
    b->samples = b->low = b->bursts = b->first_us = b->last_us = 0; b->min_gap_us = 0xffffffffu; b->high_since_us = 0; b->prev = -1;
}
static inline void thor_pad_burst_sample(struct thor_pad_burst *b, unsigned level, uint32_t t_us) {
    ++b->samples;
    if (level & 1u) {
        if (b->prev != 1) b->high_since_us = t_us;
        b->prev = 1;
        return;
    }
    ++b->low;
    if (b->prev == 1 && t_us - b->high_since_us >= THOR_PAD_IDLE_US) {
        if (b->bursts) {const uint32_t g = t_us - b->last_us; if (g < b->min_gap_us) b->min_gap_us = g;}
        else b->first_us = t_us;
        b->last_us = t_us;
        ++b->bursts;
    }
    b->prev = 0;
}

// ---- Frame rate: STATUS frames per whole second of uptime, min/max over the full seconds since the first one. ----
struct thor_pad_rate {uint32_t sec, count, min, max, full; int started;};
static inline void thor_pad_rate_init(struct thor_pad_rate *r) {r->sec = r->count = r->max = r->full = 0; r->min = 0xffffffffu; r->started = 0;}
static inline void thor_pad_rate_close(struct thor_pad_rate *r) {   // the second r->sec is complete
    if (r->count < r->min) r->min = r->count;
    if (r->count > r->max) r->max = r->count;
    ++r->full;
}
// One frame at t_ms (or count 0 frames to advance the clock: frame = 0).
static inline void thor_pad_rate_tick(struct thor_pad_rate *r, uint32_t t_ms, int frame) {
    const uint32_t s = t_ms / 1000u;
    if (!r->started) {
        if (!frame) return;
        r->started = 1; r->sec = s + 1u; r->count = 0;   // the partial first second is not counted
        return;
    }
    if (s < r->sec) return;
    while (r->sec < s) {thor_pad_rate_close(r); r->count = 0; ++r->sec;}
    if (frame) ++r->count;
}

// ---- native_thor_pad[] layout ([thor pad] rows; BootLog.c, tag "thor pad" in log_tags under LogPower). ----
#define THOR_PAD_RAW_BYTES 32u
#define THOR_PAD_KEEP 4u                 // first frames kept raw (any), and first COMMOD frames kept raw
#define THOR_PAD_KEEP_BYTES 32u
#define THOR_PAD_VER_BYTES 48u
#define THOR_PAD_EVENTS 8u
#define THOR_PAD_NPINS 4u                // 12, 74, 75, 99
#define THOR_PAD_NAX 6u                  // LT RT LX LY RX RY
enum {
    TP_STATE,       // 0 never ran; 1 thread started; 2 powered/sampling; 3 RX running; negative: stopped at that step
    TP_MODE, TP_T_MS, TP_ERR, TP_FLAGS, TP_REF, TP_REF_LAST,   // REF: refused stores; REF_LAST: window << 16 | offset
    TP_T_PWR, TP_T_MUX, TP_T_RX,
    TP_PIN,         // 4 pins x {CTL, IO before; CTL, IO after power; CTL, IO after mux}
    TP_VOTE0 = TP_PIN + 6 * THOR_PAD_NPINS, TP_VOTE1, TP_S7CB0, TP_S7CB1, TP_SAHB0, TP_SAHB1, TP_MAHB, TP_CORE, TP_CORE2X,
    TP_CB_US,       // us until S7 and s_ahb CLK_OFF cleared (0xffffffff timeout)
    TP_RCG0,        // 6: CMD CFG M N D DFSR before
    TP_RCG1 = TP_RCG0 + 6, TP_RCG_US = TP_RCG1 + 6,   // after; us until UPDATE cleared
    TP_FW, TP_SFW, TP_ST0, TP_IFDIS, TP_HW0, TP_HW1, TP_SEIRQ, TP_CLKSEL, TP_DMA0, TP_ST1, TP_RBMIS,   // RBMIS: config entries reading back different
    TP_G_SAMPLES, TP_G_LOW, TP_G_BURSTS, TP_G_WIN_BURST,   // 10 windows of 5 ms: samples, low, bursts, windows with a burst
    TP_G50_SAMPLES, TP_G50_LOW, TP_G50_BURSTS, TP_G50_SPAN_US, TP_G50_MINGAP_US, TP_G_T,
    TP_POLLS, TP_BYTES, TP_WORDS, TP_WC_MAX, TP_PARTIAL, TP_MIRQ_OR, TP_SIRQ_OR, TP_PAR, TP_FRM, TP_BRK, TP_OVR, TP_RDERR, TP_GAP_MAX,
    TP_T_BYTE1,
    TP_FRAMES, TP_STATUSF, TP_COMMOD, TP_OTHER, TP_CKSUM, TP_BADLEN, TP_JUNK, TP_SHORT, TP_VER, TP_SETPAR, TP_SUB01, TP_SUBX,
    TP_T_F1, TP_T_FL, TP_GAPF_MAX, TP_SEC_MIN, TP_SEC_MAX, TP_SECS, TP_PRE_FRAMES, TP_PRE_BYTES, TP_SEQ_GAPS, TP_SEQ_LAST,
    TP_RAW_N, TP_RAW,                                              // first THOR_PAD_RAW_BYTES bytes received, 4 per word
    TP_FR_N = TP_RAW + THOR_PAD_RAW_BYTES / 4, TP_FR,              // per kept frame: length, uptime ms, 8 words (32 bytes)
    TP_CM_N = TP_FR + THOR_PAD_KEEP * 10, TP_CM,
    TP_VLEN = TP_CM + THOR_PAD_KEEP * 10, TP_VTXT,                 // version reply payload after the sub-command byte
    TP_TX_T = TP_VTXT + THOR_PAD_VER_BYTES / 4,                    // 2: uptime ms of each send
    TP_TX_RC = TP_TX_T + 2, TP_TX_MIRQ = TP_TX_RC + 2, TP_TX_US = TP_TX_MIRQ + 2,   // rc (0 done, 1 timeout, 8 refused, 9 busy), M_IRQ, us
    TP_BTN = TP_TX_US + 2, TP_BTN_EVER, TP_BTN_CHG, TP_AX,         // TP_AX: 6 axes now (int)
    TP_MIN = TP_AX + THOR_PAD_NAX, TP_MAX = TP_MIN + THOR_PAD_NAX,
    TP_EV_N = TP_MAX + THOR_PAD_NAX, TP_EV,                        // per event: buttons, uptime ms
    TP_H_STATE = TP_EV + 2 * THOR_PAD_EVENTS, TP_H_SENT, TP_H_FAIL, TP_H_SAME, TP_H_T,
    TP_R_ON, TP_R_N, TP_R_BAD, TP_R_LAST, TP_R_MAX, TP_R_T,        // trum: on, rumble reports, other output reports, low << 8 | high (last, largest), ms
    TP_WORDS_USED
};
#define THOR_PAD_WORDS 320u
// TP_FLAGS bits.
#define THOR_PAD_F_MAPPED 0x1u
#define THOR_PAD_F_PINS_PU 0x2u
#define THOR_PAD_F_POWER 0x4u
#define THOR_PAD_F_ENABLE 0x8u
#define THOR_PAD_F_VOTE 0x10u
#define THOR_PAD_F_CLK 0x20u
#define THOR_PAD_F_FW 0x40u
#define THOR_PAD_F_RCG 0x80u
#define THOR_PAD_F_CFG 0x100u
#define THOR_PAD_F_MUX 0x200u
#define THOR_PAD_F_READ 0x400u
#define THOR_PAD_F_TX0 0x800u
#define THOR_PAD_F_TX1 0x1000u
#define THOR_PAD_F_HID 0x2000u
// Rows (BootLog.c). S: mode, state, start ms, stopped step, flags, refused stores (last window << 16 | offset), ms of power, mux, RX
// start. P (two rows): pin, CTL/IO before, after power, after mux, for 12 and 74, then 75 and 99. K: vote 0x52010 before/after, S7
// CBCR before/after, s_ahb before/after, m_ahb, core, core_2x, us to clocks on. RCG: CMD CFG M N D DFSR before / after, us to update. E: FW_REV, S_FW_REV, GENI_STATUS
// before config, IF_DISABLE, HW_PARAM_0/1, SE_IRQ_EN, CLK_SEL, DMA_MODE before, STATUS after, readback mismatch mask. G: 75 before the
// mux, 10 x 5 ms windows (samples, low, bursts, windows with a burst), one 50 ms window (samples, low, bursts, span first..last burst
// us, smallest gap us). B: polls, bytes, words, most words at once, partial words, M/S_IRQ seen (OR), parity, framing, break, RX
// overrun, RX read error, longest poll gap ms, first byte ms. Q: frames, STATUS, COMMOD, other cmd, checksum errors, bad lengths, bytes
// dropped resyncing, short STATUS, COMMOD version/SET_PAR/0x01/other replies. T: first and last frame ms, longest STATUS gap ms, STATUS
// per full second min/max over n seconds, frames and bytes before the first send, STATUS seq gaps, last seq. R: the first 32 bytes. F0..3: the first
// frames (length, ms, up to 32 bytes). C0..3: the first COMMOD frames. V: version text. X: per send uptime, rc, M_IRQ, us. D: buttons
// now / ever OR / changes (16-bit), LT RT LX LY RX RY now, min..max (int16). EV: first button changes (mask@ms). H (thor-pad=3): HID state, reports
// sent / failed / skipped unchanged, uptime of the device start.
#define THOR_PAD_S_FMT "[thor pad] S mode=%u st=%d t=%u err=%d fl=%x ref=%u/%x pwr=%u mux=%u rx=%u"
#define THOR_PAD_P_FMT "[thor pad] P %u %x/%x>%x/%x>%x/%x %u %x/%x>%x/%x>%x/%x"
#define THOR_PAD_K_FMT "[thor pad] K vote %x>%x s7 %x>%x sahb %x>%x mahb %x core %x/%x us=%u"
#define THOR_PAD_RCG_FMT "[thor pad] RCG %x %x %x %x %x %x > %x %x %x %x %x %x us=%u"
#define THOR_PAD_E_FMT "[thor pad] E fw=%x sfw=%x st=%x ifdis=%x hw=%x/%x seirq=%x clksel=%x dma=%x st1=%x rbmis=%x"
#define THOR_PAD_G_FMT "[thor pad] G t=%u w10 %u/%u/%u/%u w50 %u/%u/%u span=%u gap=%u"
#define THOR_PAD_B_FMT "[thor pad] B polls=%u bytes=%u words=%u wcmax=%u part=%u mirq=%x sirq=%x par=%u frm=%u brk=%u ovr=%u rderr=%u gap=%u t1=%u"
#define THOR_PAD_Q_FMT "[thor pad] Q fr=%u st=%u cm=%u oth=%u ck=%u blen=%u junk=%u short=%u ver/par/01/x=%u/%u/%u/%u"
#define THOR_PAD_T_FMT "[thor pad] T t=%u..%u gap=%u sec=%u..%u/%u pre=%u/%u seqgap=%u seq=%u"
#define THOR_PAD_HEX_HEAD "[thor pad] %s n=%u t=%u:"
#define THOR_PAD_HEX_ITEM " %02x"
#define THOR_PAD_V_FMT "[thor pad] V n=%u \"%s\""
#define THOR_PAD_X_FMT "[thor pad] X t=%u/%u rc=%d/%d mirq=%x/%x us=%u/%u"
#define THOR_PAD_D_FMT "[thor pad] D btn=%x ever=%x chg=%u lt %d %d..%d rt %d %d..%d lx %d %d..%d ly %d %d..%d rx %d %d..%d ry %d %d..%d"
#define THOR_PAD_EV_HEAD "[thor pad] EV n=%u:"
#define THOR_PAD_EV_ITEM " %x@%u"
#define THOR_PAD_H_FMT "[thor pad] H st=%d sent=%u fail=%u same=%u t=%u"
#define THOR_PAD_R_FMT "[thor pad] R rumble n=%u other=%u last=%x max=%x t=%u"
#endif
