// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorBcard.h (round B5 test card and DPU words; docs/thor-b5-notes.md):
//   t46     the T44-T46 native-drawn card through the T46-observed CCW view reproduces the photo (green TL, white TR, red BL, blue BR,
//           arrow in BL pointing left): pins the rotation direction;
//   card    the T47 card through the same view: the four quadrant colours, each of the four 16 px white border sides, the black 'up'
//           arrow (tip above its base, only in the viewed top-left quadrant); thor_bcard_native_to_view equals that view on every pixel;
//           byte order in memory R, G, B, X; what the panel shows if the DMA0 format reads the bytes as XRGB instead (R/B swapped);
//   format  SRC_FORMAT / UNPACK recomputed from the upstream XBGR8888 entry (mdp_format.c:358-360) with the SSPP :291-307 formula;
//   words   CTL layer / flush / INTF_MUX / prog fetch recomputed from the upstream formulas; prog fetch equals B0 INTF_1 0x170;
//   buffer  the card range (page-rounded) lies inside splash_region and the ADT outside-kept range, after the GOP framebuffer.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorBcardTests.cpp -o thorbcard-tests && ./thorbcard-tests
#define THOR_BCARD_LAYOUT_TEST
#include "ThorBcard.h"
#include <stdio.h>
#include <string.h>
#include <vector>

static int failures;
#define CHECK(...) do {if (!(__VA_ARGS__)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #__VA_ARGS__); ++failures;}} while (0)

// T46 observation (thor-bdisp=7, photo 2026-12-20 20:34): the viewer, holding Thor in landscape, sees the portrait scanout (native
// 1080 x 1240) rotated 90 deg counter-clockwise. Written here independently of thor_bcard_native_to_view: viewed (vx, vy) shows
// native (x = 1079 - vy, y = vx). The view is 1240 wide x 1080 tall.
static const uint32_t VW = 1240u, VH = 1080u;
static std::vector<uint32_t> view_of(const std::vector<uint32_t> &nat, uint32_t stride_words) {
    std::vector<uint32_t> v(VW * VH);
    for (uint32_t vy = 0; vy < VH; ++vy)
        for (uint32_t vx = 0; vx < VW; ++vx) v[vy * VW + vx] = nat[vx * stride_words + (1079u - vy)];
    return v;
}
// The T44-T46 card, drawn in native coordinates (the definition that was on screen in T46), kept here to reproduce the photo.
static uint32_t old_pixel(uint32_t x, uint32_t y) {
    if (x < 16u || y < 16u || x >= 1080u - 16u || y >= 1240u - 16u) return THOR_BCARD_WHITE;
    bool arrow;
    if (y >= 60u && y < 260u) {const uint32_t half = (y - 60u) * 120u / 200u; arrow = x + half >= 200u && x <= 200u + half;}
    else arrow = y >= 260u && y < 480u && x + 40u >= 200u && x <= 240u;
    if (arrow) return THOR_BCARD_BLACK;
    const bool right = x >= 540u, bottom = y >= 620u;
    return bottom ? (right ? THOR_BCARD_WHITE : THOR_BCARD_BLUE) : (right ? THOR_BCARD_GREEN : THOR_BCARD_RED);
}
struct Black {unsigned n = 0, outside = 0; uint32_t x0 = ~0u, x1 = 0, y0 = ~0u, y1 = 0;};
static Black black_in(const std::vector<uint32_t> &v) {
    Black b;
    for (uint32_t vy = 0; vy < VH; ++vy)
        for (uint32_t vx = 0; vx < VW; ++vx)
            if (v[vy * VW + vx] == THOR_BCARD_BLACK) {
                ++b.n;
                if (vx < b.x0) b.x0 = vx;
                if (vx > b.x1) b.x1 = vx;
                if (vy < b.y0) b.y0 = vy;
                if (vy > b.y1) b.y1 = vy;
            }
    return b;
}
static unsigned row_black(const std::vector<uint32_t> &v, uint32_t vy) {unsigned n = 0; for (uint32_t vx = 0; vx < VW; ++vx) n += v[vy * VW + vx] == THOR_BCARD_BLACK; return n;}
static unsigned col_black(const std::vector<uint32_t> &v, uint32_t vx) {unsigned n = 0; for (uint32_t vy = 0; vy < VH; ++vy) n += v[vy * VW + vx] == THOR_BCARD_BLACK; return n;}

// The old card through the T46 view reproduces the photo: green TL, white TR, red BL, blue BR, the arrow in BL pointing left.
// This pins the direction of the observed rotation that the new card cancels.
static void test_t46_reproduced() {
    std::vector<uint32_t> nat(1080u * 1240u);
    for (uint32_t y = 0; y < 1240u; ++y) for (uint32_t x = 0; x < 1080u; ++x) nat[y * 1080u + x] = old_pixel(x, y);
    const std::vector<uint32_t> v = view_of(nat, 1080u);
    auto px = [&](uint32_t vx, uint32_t vy) {return v[vy * VW + vx];};
    CHECK(px(310, 270) == THOR_BCARD_GREEN && px(930, 270) == THOR_BCARD_WHITE && px(310, 810) == THOR_BCARD_RED && px(930, 810) == THOR_BCARD_BLUE);
    const Black b = black_in(v);
    CHECK(b.n > 40000u && b.x1 < VW / 2u && b.y0 >= VH / 2u);                   // in the bottom-left quadrant
    // pointing left: the narrow apex column is the leftmost, the wide base and the stem to its right
    CHECK(b.x0 == 60u && b.x1 == 479u && col_black(v, 65u) < 10u && col_black(v, 259u) > 200u && col_black(v, 479u) == 81u);
    // and the new card's native buffer differs from the old one (T47 changes the picture)
    unsigned diff = 0;
    for (uint32_t y = 0; y < 1240u; y += 7u) for (uint32_t x = 0; x < 1080u; x += 7u) diff += thor_bcard_pixel(x, y) != old_pixel(x, y);
    CHECK(diff > 10000u);
    printf("t46: old card through the CCW view = green TL, white TR, red BL, blue BR, arrow in BL pointing left (the photo)\n");
}

// The new card, filled into the native buffer and seen through the T46 view: upright.
static void test_card() {
    CHECK(THOR_BCARD_VIEW_W == VW && THOR_BCARD_VIEW_H == VH);
    std::vector<uint32_t> buf(THOR_BCARD_W * THOR_BCARD_H, 0xdeadbeefu);
    thor_bcard_fill(buf.data(), THOR_BCARD_W);
    const std::vector<uint32_t> v = view_of(buf, THOR_BCARD_W);
    auto px = [&](uint32_t vx, uint32_t vy) {return v[vy * VW + vx];};
    // the mapping function agrees with the observed view on every pixel, and with its documented inverse
    unsigned mapbad = 0;
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y)
        for (uint32_t x = 0; x < THOR_BCARD_W; ++x) {
            uint32_t vx, vy;
            thor_bcard_native_to_view(x, y, &vx, &vy);
            if (vx >= VW || vy >= VH || 1079u - vy != x || vx != y || px(vx, vy) != buf[y * THOR_BCARD_W + x]) ++mapbad;
        }
    CHECK(mapbad == 0u);
    // viewed quadrant centres away from the marker
    CHECK(px(450, 400) == THOR_BCARD_RED);
    CHECK(px(930, 270) == THOR_BCARD_GREEN);
    CHECK(px(310, 810) == THOR_BCARD_BLUE);
    CHECK(px(930, 810) == THOR_BCARD_WHITE);
    // quadrant edges just inside the border (halves at vx 620, vy 540)
    CHECK(px(16, 539) == THOR_BCARD_RED && px(619, 16) == THOR_BCARD_RED && px(620, 16) == THOR_BCARD_GREEN && px(1223, 539) == THOR_BCARD_GREEN);
    CHECK(px(16, 540) == THOR_BCARD_BLUE && px(619, 1063) == THOR_BCARD_BLUE && px(620, 540) == THOR_BCARD_WHITE && px(1223, 1063) == THOR_BCARD_WHITE);
    // every viewed pixel belongs to the expected quadrant colour, border or marker
    unsigned wrongq = 0;
    for (uint32_t vy = 16; vy < VH - 16u; ++vy)
        for (uint32_t vx = 16; vx < VW - 16u; ++vx) {
            const uint32_t want = vy < 540u ? (vx < 620u ? THOR_BCARD_RED : THOR_BCARD_GREEN) : (vx < 620u ? THOR_BCARD_BLUE : THOR_BCARD_WHITE);
            const uint32_t c = px(vx, vy);
            if (c != want && !(c == THOR_BCARD_BLACK && vx < 620u && vy < 540u)) ++wrongq;
        }
    CHECK(wrongq == 0u);
    // border: 16 px white on each of the four viewed sides, counted per side; the 17th pixel is the quadrant colour
    unsigned side[4] = {0, 0, 0, 0}, sidebad[4] = {0, 0, 0, 0};
    for (uint32_t vy = 0; vy < VH; ++vy)
        for (uint32_t vx = 0; vx < VW; ++vx) {
            const bool w = px(vx, vy) == THOR_BCARD_WHITE;
            if (vy < 16u) {++side[0]; sidebad[0] += !w;}              // top
            if (vy >= VH - 16u) {++side[1]; sidebad[1] += !w;}        // bottom
            if (vx < 16u) {++side[2]; sidebad[2] += !w;}              // left
            if (vx >= VW - 16u) {++side[3]; sidebad[3] += !w;}        // right
        }
    CHECK(side[0] == 16u * VW && side[1] == 16u * VW && side[2] == 16u * VH && side[3] == 16u * VH);
    CHECK(sidebad[0] == 0u && sidebad[1] == 0u && sidebad[2] == 0u && sidebad[3] == 0u);
    CHECK(px(300, 16) == THOR_BCARD_RED && px(900, 1063) == THOR_BCARD_WHITE && px(16, 300) == THOR_BCARD_RED && px(1223, 300) == THOR_BCARD_GREEN);
    CHECK(px(300, 1063) == THOR_BCARD_BLUE && px(1223, 900) == THOR_BCARD_WHITE);
    // arrow: black, all in the viewed top-left quadrant interior, apex (tip) above its base, stem below, pointing up
    const Black b = black_in(v);
    CHECK(b.n > 40000u && b.x0 >= 16u && b.y0 >= 16u && b.x1 < VW / 2u && b.y1 < VH / 2u);
    CHECK(b.y0 == THOR_BCARD_ARROW_TOP && b.y1 == THOR_BCARD_STEM_END - 1u);
    const unsigned tipw = row_black(v, THOR_BCARD_ARROW_TOP + 5u), basew = row_black(v, THOR_BCARD_ARROW_BASE - 1u), stemw = row_black(v, THOR_BCARD_STEM_END - 1u);
    CHECK(tipw > 0u && tipw < 10u && basew > 200u && stemw == 2u * THOR_BCARD_STEM_HALF + 1u && stemw < basew);
    uint32_t tipy = VH, basey = 0;   // tip = topmost black row, base = widest triangle row: tip above base in viewed coords
    unsigned widest = 0;
    for (uint32_t vy = 0; vy < VH; ++vy) {const unsigned w = row_black(v, vy); if (w && vy < tipy) tipy = vy; if (w > widest) {widest = w; basey = vy;}}
    CHECK(tipy < basey && basey < b.y1);
    unsigned asym = 0;   // mirror-symmetric about column ARROW_CX
    for (uint32_t vy = THOR_BCARD_ARROW_TOP; vy < THOR_BCARD_STEM_END; ++vy)
        for (uint32_t d = 1; d < 160u; ++d)
            if ((px(THOR_BCARD_ARROW_CX - d, vy) == THOR_BCARD_BLACK) != (px(THOR_BCARD_ARROW_CX + d, vy) == THOR_BCARD_BLACK)) ++asym;
    CHECK(asym == 0u);
    // native side: the buffer is 1080 x 1240 words, every word written; viewed TL red lands at native top-right
    unsigned untouched = 0;
    for (uint32_t i = 0; i < THOR_BCARD_W * THOR_BCARD_H; ++i) untouched += buf[i] == 0xdeadbeefu;
    CHECK(untouched == 0u && buf[100u * THOR_BCARD_W + 1000u] == THOR_BCARD_RED && buf[1100u * THOR_BCARD_W + 100u] == THOR_BCARD_WHITE);
    // byte order in memory: R, G, B, X
    uint8_t by[4];
    const uint32_t r = THOR_BCARD_RED, g = THOR_BCARD_GREEN, bl = THOR_BCARD_BLUE;
    memcpy(by, &r, 4); CHECK(by[0] == 0xff && by[1] == 0 && by[2] == 0 && by[3] == 0);
    memcpy(by, &g, 4); CHECK(by[0] == 0 && by[1] == 0xff && by[2] == 0);
    memcpy(by, &bl, 4); CHECK(by[0] == 0 && by[1] == 0 && by[2] == 0xff);
    // if DMA0 read the same bytes as XRGB8888 (byte 0 = B): R and B swap, green and white stay
    auto asXrgb = [](uint32_t w) {return ((w & 0xffu) << 16) | (w & 0xff00u) | ((w >> 16) & 0xffu);};
    CHECK(asXrgb(THOR_BCARD_RED) == THOR_BCARD_BLUE && asXrgb(THOR_BCARD_BLUE) == THOR_BCARD_RED && asXrgb(THOR_BCARD_GREEN) == THOR_BCARD_GREEN &&
          asXrgb(THOR_BCARD_WHITE) == THOR_BCARD_WHITE);
    printf("card (viewed 1240x1080): quadrants R/G/B/W, 4 border sides white (%u/%u/%u/%u px), arrow %u px rows %u-%u, tip row %u above base row %u\n",
           side[0], side[1], side[2], side[3], b.n, b.y0, b.y1, tipy, basey);
    // a padded stride (B0 Armada used 0x1100 B = 1088 words): every row starts at y * stride and the padding words stay untouched
    const uint32_t sw = THOR_BCARD_W + 8u;
    std::vector<uint32_t> pad(sw * THOR_BCARD_H, 0xdeadbeefu);
    thor_bcard_fill(pad.data(), sw);
    unsigned padbad = 0, rowbad = 0;
    for (uint32_t y = 0; y < THOR_BCARD_H; ++y) {
        for (uint32_t x = THOR_BCARD_W; x < sw; ++x) if (pad[y * sw + x] != 0xdeadbeefu) ++padbad;
        for (uint32_t x = 0; x < THOR_BCARD_W; x += 97u) if (pad[y * sw + x] != thor_bcard_pixel(x, y)) ++rowbad;
    }
    CHECK(padbad == 0u && rowbad == 0u);
    CHECK(view_of(pad, sw) == v);
}

static void test_format() {
    // mdp_common.xml.h / mdp_format.h enums; XBGR8888 = INTERLEAVED_RGBX_FMT(.., BPC8A, BPC8, BPC8, BPC8, C2_R_Cr, C0_G_Y, C1_B_Cb, C3_ALPHA)
    const uint32_t BPC8 = 3, BPC8A = 3, C0 = 0, C1 = 1, C2 = 2, C3 = 3;
    const uint32_t bpc_a = BPC8A, bpc_r = BPC8, bpc_g = BPC8, bpc_b = BPC8, e[4] = {C2, C0, C1, C3};
    const uint32_t chroma = 0, fetch = 0, unpack_count = 4, tight = 1, msb = 0, bpp = 4, alpha = 0;
    uint32_t src = (chroma << 23) | (fetch << 19) | (bpc_a << 6) | (bpc_r << 4) | (bpc_b << 2) | bpc_g;
    if (alpha) src |= 1u << 8;
    src |= ((unpack_count - 1u) << 12) | (tight << 17) | (msb << 18) | ((bpp - 1u) << 9);
    const uint32_t unpack = (e[3] << 24) | (e[2] << 16) | (e[1] << 8) | e[0];
    CHECK(src == THOR_B5_SRC_FORMAT && unpack == THOR_B5_UNPACK);
    CHECK(!(THOR_B5_SRC_FORMAT & (1u << 8)) && !(THOR_B5_SRC_FORMAT & (3u << 30)) && !(THOR_B5_SRC_FORMAT & (1u << 15)));   // no alpha, linear, RGB
    CHECK(THOR_B5_UNPACK == 0x03010002u);   // B0 sspp_8 0x34 = 0x03010002 (the same element order Linux used)
    // element 0 = C2 (R) = memory byte 0, the byte thor_bcard_pixel puts red in
    CHECK((THOR_B5_UNPACK & 0xffu) == C2 && (THOR_BCARD_RED & 0xffu) == 0xffu);
    printf("format: SRC_FORMAT %#x UNPACK %#x (XBGR8888, byte 0 R)\n", THOR_B5_SRC_FORMAT, THOR_B5_UNPACK);
}

static void test_words() {
    CHECK(THOR_B5_SIZE == 0x04d80438u);
    const uint32_t stage = 1u /* DPU_STAGE_0 */, shift_dma0 = 18u;
    CHECK(THOR_B5_CTL_LAYER == ((1u << 24) | ((stage + 1u) & 7u) << shift_dma0));   // CTL :535 mix = (i + 1) & 7, i = stage index 1
    CHECK(THOR_B5_CTL_LAYER == 0x01080000u);   // B0 ctl_1 0x008 = 0x01080000 (LAYER(LM_2) at 0x8)
    CHECK(THOR_B5_CTL_FLUSH == ((1u << 31) | (1u << 17) | (1u << 11) | (1u << 8)));
    CHECK(THOR_B5_CTL_TOP == (0xfu << 28) && THOR_B5_CTL_INTF_ACTIVE == 2u && THOR_B5_CTL_FETCH_ACTIVE == 1u);
    CHECK(THOR_B5_LM_OP_MODE == (1u << stage) && THOR_B5_LM_BLEND_OP == 0x100u && THOR_B5_LM_CONST_ALPHA == 0x00ff0000u);
    CHECK(THOR_B5_INTF_MUX == ((0x000f000fu & ~0xfu) | 2u));
    // VID :171-200 with INTF_1 timing: vtotal 1268, vsync 4 + back porch 8 = 12 start lines (DISPLAY_V_START 12), worst case 24
    const uint32_t vtotal = 1268u, htotal = 1148u, sof = 12u, worst = 24u, vfp = vtotal - THOR_BCARD_H - sof;
    const uint32_t lines = sof >= worst ? 0u : (vfp < worst - sof ? vfp : worst - sof);
    CHECK(lines == 12u && THOR_B5_PROG_FETCH == (vtotal - lines) * htotal + 1u && THOR_B5_PROG_FETCH == 0x00160061u);   // B0 intf_1 0x170
    CHECK(THOR_B5_DMA0 == 0x0ae01000u + 0x24000u && THOR_B5_CTL1 == 0x0ae01000u + 0x16000u && THOR_B5_LM2 == 0x0ae01000u + 0x46000u &&
          THOR_B5_PP2 == 0x0ae01000u + 0x6b000u);
    printf("words: CTL layer %#x flush %#x, prog fetch %#x\n", THOR_B5_CTL_LAYER, THOR_B5_CTL_FLUSH, THOR_B5_PROG_FETCH);
}

static void test_buffer() {
    CHECK(THOR_BCARD_BYTES == 0x51BD00u && THOR_BCARD_MAP_BYTES == 0x51C000u && THOR_BCARD_STRIDE == 4320u);
    CHECK((THOR_BCARD_PHYS & 0xfffu) == 0u);
    CHECK(THOR_BCARD_PHYS >= THOR_BCARD_GOP_END);
    CHECK(THOR_BCARD_PHYS >= THOR_BCARD_SPLASH_BASE && THOR_BCARD_PHYS + THOR_BCARD_MAP_BYTES <= THOR_BCARD_SPLASH_BASE + THOR_BCARD_SPLASH_BYTES);
    printf("excluded historical fixture (not a DMA source): %#llx + %#x (page-rounded) inside splash_region / outside-kept, after the GOP end %#llx\n",
           (unsigned long long)THOR_BCARD_PHYS, THOR_BCARD_MAP_BYTES, (unsigned long long)THOR_BCARD_GOP_END);
}

int main() {
    test_t46_reproduced();
    test_card();
    test_format();
    test_words();
    test_buffer();
    printf("%s: %d failure(s)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
