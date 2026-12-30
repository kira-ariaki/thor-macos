/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * S9U adapt3: the DSI0 command-DMA packet for the ana38407 OLED's brightness (DCS 0x51, 11 bits), the controller check, and the check
 * on the page the controller fetches the packet from. Plain C, no XNU headers, so the host test builds it as is. Byte layout follows
 * Linux drivers/gpu/drm/msm/dsi/dsi_host.c dsi_cmd_dma_add (v6.12): header bytes reordered as header[1], header[2], header[0], then a
 * flags byte (bit 7 last packet, bit 6 long packet), payload padded with 0xff to a multiple of 4.
 * Register map (v6.12 dsi.xml + dsi_host.c dsi_get_version): the 6G controller's window starts with 6G_HW_VERSION at window offset 0;
 * every other register REG_x sits at window offset 4 + x (io_offset = DSI_6G_REG_SHIFT = 4). REG_DSI_VERSION (x = 0x1f0, read at
 * 0x1f4) holds only MAJOR in bits 24..31, 3 on every 6G controller. sm8550 is 6G_HW_VERSION 0x20070000 (dsi_cfg.c: V2_7_0 ->
 * sm8550_dsi_cfg, matched exactly). B4b79 measured hw=20070000 ver=3000104.
 * DMA_BASE (0x044) is one 32-bit register and the display SMMU streams are in bypass (adapt1), so the packet must sit at a physical
 * address below 4 GiB, all of it. B4b79 stopped at the page check (st=-3, err=-14): the page IOKit gave was above 4 GiB (adapt3 NOTES). */
#ifndef S9U_DSI_CMD_H
#define S9U_DSI_CMD_H
#include <stdint.h>
#define S9U_DSI0_BASE 0x0ae94000u
#define S9U_DSI_IO 4u
#define S9U_DSI_WIN_HW_VERSION 0u                    /* window offset, not shifted by S9U_DSI_IO */
enum {
    S9U_DSI_CTRL = 0x000, S9U_DSI_STATUS0 = 0x004, S9U_DSI_CMD_DMA_CTRL = 0x038, S9U_DSI_DMA_BASE = 0x044, S9U_DSI_DMA_LEN = 0x048,
    S9U_DSI_ACK_ERR = 0x064, S9U_DSI_TRIG_CTRL = 0x080, S9U_DSI_TRIG_DMA = 0x08c, S9U_DSI_PHY_ERR = 0x0b0, S9U_DSI_TIMEOUT = 0x0bc,
    S9U_DSI_INTR_CTRL = 0x10c, S9U_DSI_VERSION = 0x1f0
};
#define S9U_DSI_CTRL_ENABLE (1u << 0)
#define S9U_DSI_CTRL_VID_MODE (1u << 1)
#define S9U_DSI_CTRL_CMD_MODE (1u << 2)
#define S9U_DSI_STATUS0_DMA_BUSY (1u << 1)
#define S9U_DSI_DMA_LOW_POWER (1u << 26)
#define S9U_DSI_DMA_FROM_FB (1u << 28)
#define S9U_DSI_TRIG_DMA_MASK 7u
#define S9U_DSI_TRIG_SW 4u
#define S9U_DSI_TRIG_BLOCK_IN_FRAME (1u << 12)
#define S9U_DSI_IRQ_DMA_DONE 1u
/* INTR_CTRL pairs a status bit (even, write 1 to clear) with its enable bit (odd): dsi.xml names 0/1, 8/9, 16/17, 20/21, 24/25. The
 * loader leaves odd bits 11, 13, 15, 27, 29, 31 on as well (B4b78 intr=aa20af02); they are kept as read too. */
#define S9U_DSI_INTR_ENABLES 0xaaaaaaaau
#define S9U_DSI_MAJOR_6G 3u
#define S9U_DSI_HW_V2_7 0x2007u
#define S9U_OLED_MAX 0x7ffu
/* The longest packet this file builds (s9u_dsi_brightness_packet): the bytes that must be physically contiguous below 4 GiB. */
#define S9U_DSI_PACKET_MAX 8u
/* The level the panel gets: 1..0x7ff (0 would blank it; bit 11 would wrap the DDIC's 11-bit range). */
static inline uint32_t s9u_oled_clamp(uint32_t level) {return level == 0 ? 1u : level > S9U_OLED_MAX ? S9U_OLED_MAX : level;}
/* Fills out[8]; returns the DMA length (8). DCS long write, virtual channel 0: DI 0x39, word count 3, payload 51 hi lo. */
static inline uint32_t s9u_dsi_brightness_packet(uint8_t out[8], uint32_t level) {
    const uint32_t v = s9u_oled_clamp(level);
    const uint8_t header[3] = {0x39, 0x03, 0x00};
    out[0] = header[1]; out[1] = header[2]; out[2] = header[0]; out[3] = 0x80 | 0x40;
    out[4] = 0x51; out[5] = (uint8_t)(v >> 8); out[6] = (uint8_t)v; out[7] = 0xff;
    return 8;
}
/* The register values for one send, from what the boot loader left: only the named bits change. */
static inline uint32_t s9u_dsi_dma_ctrl_for_send(uint32_t was) {return (was & ~S9U_DSI_DMA_LOW_POWER) | S9U_DSI_DMA_FROM_FB;}
static inline uint32_t s9u_dsi_trig_for_send(uint32_t was) {return (was & ~S9U_DSI_TRIG_DMA_MASK) | S9U_DSI_TRIG_SW | S9U_DSI_TRIG_BLOCK_IN_FRAME;}
/* The INTR_CTRL write that clears CMD_DMA_DONE: every enable as read, no other status bit cleared. */
static inline uint32_t s9u_dsi_intr_ack_dma(uint32_t intr) {return (intr & S9U_DSI_INTR_ENABLES) | S9U_DSI_IRQ_DMA_DONE;}
/* What sheng_backlight_start reads, all at start. */
struct s9u_dsi_regs {uint32_t hw, ver, ctrl, trig, dma, intr, st0;};
/* 0: drive it. -22: not a 6G v2.7 controller (MAJOR at 0x1f4 must be 3 and 6G_HW_VERSION 0x2007xxxx). -19: not a running command-mode
 * controller (enabled, command mode on, video mode off). */
static inline int s9u_dsi_check(const struct s9u_dsi_regs *r) {
    if ((r->ver >> 24) != S9U_DSI_MAJOR_6G || (r->hw >> 16) != S9U_DSI_HW_V2_7) return -22;
    if ((r->ctrl & (S9U_DSI_CTRL_ENABLE | S9U_DSI_CTRL_VID_MODE | S9U_DSI_CTRL_CMD_MODE)) != (S9U_DSI_CTRL_ENABLE | S9U_DSI_CTRL_CMD_MODE)) return -19;
    return 0;
}
/* rd(ctx, o) returns the 32-bit word at window offset o (the window starts at S9U_DSI0_BASE). Reads only. */
typedef uint32_t (*s9u_dsi_rd32)(void *ctx, uint32_t window_offset);
static inline int s9u_dsi_probe(s9u_dsi_rd32 rd, void *ctx, struct s9u_dsi_regs *r) {
    r->hw = rd(ctx, S9U_DSI_WIN_HW_VERSION);
    r->ver = rd(ctx, S9U_DSI_IO + S9U_DSI_VERSION);
    r->ctrl = rd(ctx, S9U_DSI_IO + S9U_DSI_CTRL);
    r->trig = rd(ctx, S9U_DSI_IO + S9U_DSI_TRIG_CTRL);
    r->dma = rd(ctx, S9U_DSI_IO + S9U_DSI_CMD_DMA_CTRL);
    r->intr = rd(ctx, S9U_DSI_IO + S9U_DSI_INTR_CTRL);
    r->st0 = rd(ctx, S9U_DSI_IO + S9U_DSI_STATUS0);
    return s9u_dsi_check(r);
}
/* The packet page check (adapt3). Every failing condition sets its bit, so the row names all of them; 0 = usable.
 *   bit 0  no kernel virtual address                bit 1  physical address 0
 *   bit 2  the physically contiguous length from the packet's start (getPhysicalSegment's length) is shorter than the packet
 *   bit 3  some packet byte lies at or above 4 GiB    bit 4  physical address not 16-byte aligned (both sources give a page start;
 *          16 is a conservative floor, the controller's own requirement is not documented)
 *   bit 5  the CPU's translation of the packet's virtual address (kvtophys) is not pa: the bytes written would not be the bytes fetched
 * Only the packet's own bytes must be contiguous: B4b79 asked for a whole 4 KiB segment. */
#define S9U_DMA_NO_VA 1u
#define S9U_DMA_NO_PA 2u
#define S9U_DMA_SHORT 4u
#define S9U_DMA_HIGH 8u
#define S9U_DMA_ALIGN 16u
#define S9U_DMA_VA_PA 32u
static inline uint32_t s9u_dsi_dma_page_check(int has_va, uint64_t pa, uint64_t seg_len, uint32_t packet_len, uint64_t va_pa) {
    uint32_t bad = 0;
    if (!has_va) bad |= S9U_DMA_NO_VA;
    if (!pa) bad |= S9U_DMA_NO_PA;
    if (packet_len == 0 || seg_len < packet_len) bad |= S9U_DMA_SHORT;
    if (pa >> 32 || ((pa + (packet_len ? packet_len : 1) - 1) >> 32)) bad |= S9U_DMA_HIGH;
    if (pa & 15) bad |= S9U_DMA_ALIGN;
    if (!has_va || va_pa != pa) bad |= S9U_DMA_VA_PA;
    return bad;
}
/* A run of DRAM outside the kernel's span ([base, end), from arm_vm_outside_range) can give the packet page at its first page when
 * that page is whole inside the run and below 4 GiB. Returns the page's physical address, or 0. */
static inline uint64_t s9u_dsi_dma_candidate(uint64_t base, uint64_t end) {
    if (!base || (base & 4095) || end < base || end - base < 4096 || base + 4096 > (UINT64_C(1) << 32)) return 0;
    return base;
}
#endif
