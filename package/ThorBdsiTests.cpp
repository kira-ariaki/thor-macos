// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorBdsi.h (ThorBdsi.cpp, thor-bdisp=3 round B3 and thor-bdisp=6 round B4c; the b4 sections test B4c):
//   b0       every final bring-up value for DSI0 and PHY0 (CMN, lanes, PLL) equals the B0 golden dump (tests/thor-bdisp/b0-dsi0.txt, parsed
//            here), except CTRL 0x1f5 vs B0 0x1f3 (command mode instead of video mode: bit 2 instead of bit 1, the rest equal);
//   values   windows; the dispcc stores are only *0 registers and the RCG sources only DSI0's PLL (1/2) or XO; no store address in the
//            DSI1/PHY1/INTF_2/CTL_0/LM_0/VIG0/DSC ranges or the dispcc *1/mdp/ahb registers; the static allow-list on a sweep;
//   list     the order the task fixes: esc0 before the PHY, PHY before the PLL, PLL lock before the RCGs and the link branches, the
//            controller after the clocks, teardown in reverse; every poll bounded; the PLL dividers give 524.03 MHz bit / 87.34 MHz pixel;
//   dcs      the packet words against an independent encoder (MIPI header bytes, ECC not needed: the controller adds it), the order
//            F0 50, B9 00, 11, 51 40 00, 28, 10, no 29; 0A read before and after;
//   guard    thor_bdsi_seq_take against an independent rule on every (position, entry, candidate); thor_bdsi_dcs_take only after the
//            whole bring-up, in order, mode 3 only;
//   plan     thor_bdsi_plan on a register model: the guard on every store, nothing stored outside the allow-list, every single failure
//            (a store refused, each poll timing out, each packet failing) tears down exactly what went up and still samples INTF_2;
//   verdict  pass / lock / dcs / pm / off / intf / touch on good and broken records, INTF_2 stop flagged;
//   rows     BootLog.c includes the header with BL_SN, loads the record pointer with acquire and calls thor_bdsi_rows once after the B2
//            rows; worst cases under 240.
//   b5 raw  T45 thor-b5-dry: the raw-value index map equals the precheck's read order, raw values equal the stubbed reads, dry mode
//            stores nothing and never reaches B2 in every case, non-dry B5 traces hash-identical to T44 (T46: with DMA0 +0x134's restore
//            0xf mapped back to T44's 0; the unmapped traces pinned by a T46 hash). T46: the T45 device raw rows pass the precheck,
//            +0x134 idle 0 refuses (bit 36), on 0x9 / off 0xf.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorBdsiTests.cpp -o thorbdsi-tests && ./thorbdsi-tests [B0-FILE]
#define THOR_BDSI_ROWS
#include <stdio.h>
#include <stdarg.h>
// Every row goes through this snprintf: it records the length the row would have had untruncated.
static int gRowWant;
static int rowSn(char *b, size_t n, const char *fmt, ...) {
    va_list ap; va_start(ap, fmt); const int r = vsnprintf(b, n, fmt, ap); va_end(ap);
    if (r > gRowWant) gRowWant = r;
    return r;
}
#define THOR_BDSI_SN rowSn
// T52 round B7b: the blit start / stop hooks of ThorBdsi.h's B6 plan, recorded (the kernel's are ThorBmem's thread, ThorBdsi.cpp).
#include <stdint.h>
static void b7Start(volatile uint32_t *k);
static void b7Stop(volatile uint32_t *k);
#define THOR_BDSI7_START(k) b7Start(k)
#define THOR_BDSI7_STOP(k) b7Stop(k)
#include "ThorBdsi.h"
#include <stdlib.h>
#include <string.h>
#include <functional>
// T52: what the plan's B7 hooks saw (store attempts so far, the B6 state and once words at the call).
struct B7Probe {int starts = 0, stops = 0; size_t startAt = 0, stopAt = 0; uint32_t startState = 0, stopState = 0, stopOnce = 0;};
static B7Probe gB7;
static std::function<size_t()> gB7Count;
static void b7Start(volatile uint32_t *k) {++gB7.starts; gB7.startAt = gB7Count ? gB7Count() : 0; gB7.startState = k[TB6_STATE];}
static void b7Stop(volatile uint32_t *k) {++gB7.stops; gB7.stopAt = gB7Count ? gB7Count() : 0; gB7.stopState = k[TB6_STATE]; gB7.stopOnce = k[TB6_ONCE];}
#include <map>
#include <set>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>

static int failures;
#define CHECK(...) do {if (!(__VA_ARGS__)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #__VA_ARGS__); ++failures;}} while (0)
static std::string gRoot = ".";

// ---- B0 golden dump ----
static std::map<std::pair<unsigned, uint32_t>, uint32_t> loadB0(const std::string &path) {
    std::map<std::pair<unsigned, uint32_t>, uint32_t> m;
    std::ifstream f(path);
    std::string line;
    int sec = -1;
    while (std::getline(f, line)) {
        if (line.find("dsi0_ctrl") != std::string::npos) {sec = 0; continue;}
        if (line.find("dsi0_phy") != std::string::npos) {sec = 1; continue;}
        if (line.find("dsi0_pll") != std::string::npos) {sec = 2; continue;}
        if (line.find("dsi0_lane") != std::string::npos) {sec = 3; continue;}
        if (line.rfind("====", 0) == 0) {sec = -1; continue;}
        if (sec < 0 || line.rfind("0x", 0) != 0) continue;
        std::istringstream in(line);
        std::string a, colon;
        in >> a >> colon;
        uint32_t base = (uint32_t)strtoul(a.c_str(), nullptr, 16), i = 0;
        std::string w;
        while (in >> w) {
            uint32_t off = base + 4u * i++;
            unsigned win = sec == 0 ? THOR_BDSI_W_DSI : THOR_BDSI_W_PHY;
            uint32_t woff = sec == 0 ? off + 4u : sec == 1 ? off : sec == 2 ? off + 0x500u : off + 0x200u;
            m[{win, woff}] = (uint32_t)strtoul(w.c_str(), nullptr, 16);
        }
    }
    return m;
}
static void test_b0(const char *file) {
    auto b0 = loadB0(file);
    CHECK(b0.size() > 600);
    CHECK(b0[{THOR_BDSI_W_DSI, 0x004u}] == 0x1f3u && b0[{THOR_BDSI_W_PHY, THOR_BDSI_PLL_STATUS}] == 0x51u);   // fixture sanity
    std::map<std::pair<unsigned, uint32_t>, uint32_t> fin;
    for (unsigned i = 0; i < THOR_BDSI_TEAR; ++i)
        if (thor_bdsi_seq[i].kind == THOR_BDSI_K_ST && thor_bdsi_seq[i].w != THOR_BDSI_W_CC) fin[{thor_bdsi_seq[i].w, thor_bdsi_seq[i].off}] = thor_bdsi_seq[i].value;
    unsigned compared = 0;
    for (auto &kv : fin) {
        auto it = b0.find(kv.first);
        // Write-only / self-clearing registers B0 cannot show as written: RESET (0 after), PHY_RESET (0 after), SPARE4 (0 after).
        if (kv.first == std::make_pair((unsigned)THOR_BDSI_W_DSI, THOR_BDSI_D_RESET) || kv.first == std::make_pair((unsigned)THOR_BDSI_W_DSI, THOR_BDSI_D_PHY_RESET) ||
            kv.first == std::make_pair((unsigned)THOR_BDSI_W_PHY, 0x128u)) {CHECK(kv.second == 0u); continue;}
        if (kv.first == std::make_pair((unsigned)THOR_BDSI_W_DSI, THOR_BDSI_D_INTR)) {CHECK(kv.second == THOR_BDSI_INTR_ACK); continue;}
        CHECK(it != b0.end());
        if (it == b0.end()) {printf("  no B0 word for w%u +%x\n", kv.first.first, kv.first.second); continue;}
        if (kv.first == std::make_pair((unsigned)THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL)) {
            CHECK(kv.second == 0x1f5u && (it->second & ~0x6u) == (kv.second & ~0x6u) && (it->second & 2u) && (kv.second & 4u) && !(kv.second & 2u));
        } else {
            if (kv.second != it->second) printf("  B0 differs: w%u +%x list %x B0 %x\n", kv.first.first, kv.first.second, kv.second, it->second);
            CHECK(kv.second == it->second);
        }
        ++compared;
    }
    CHECK(compared > 100);
    printf("b0: %u final DSI0/PHY0 values equal the golden dump (CTRL: command mode for video mode)\n", compared);
}

// ---- values ----
static bool forbiddenPhys(uint64_t a) {
    return (a >= 0x0ae96000u && a < 0x0ae98000u) ||        // DSI1, PHY1 (+PLL1)
           (a >= 0x0ae37000u && a < 0x0ae38000u) ||        // INTF_2
           (a >= 0x0ae16000u && a < 0x0ae17000u) ||        // CTL_0
           (a >= 0x0ae44000u && a < 0x0ae45000u) ||        // LM_0
           (a >= 0x0ae05000u && a < 0x0ae07000u) ||        // VIG0
           (a >= 0x0ae80000u && a < 0x0aeb0000u && !(a >= 0x0ae94000u && a < 0x0ae96000u)) ||   // DSC/DCE blocks
           a == 0x0af080c0u || a == 0x0af080c4u || a == 0x0af08124u || a == 0x0af08128u || a == 0x0af08158u || a == 0x0af0815cu ||
           a == 0x0af0813cu || a == 0x0af080d8u || a == 0x0af080dcu || a == 0x0af0800cu || a == 0x0af080a4u || a == 0x0af08008u ||
           a == 0x0af08030u || a == 0x0af08034u || a == 0x0af0803cu || a == 0x0af08024u || a == 0x0af08120u || a == 0x0af08140u || a == 0x0af08144u;
}
static void test_values() {
    CHECK(thor_bdsi_win_phys[THOR_BDSI_W_CC] == 0x0af08000u && thor_bdsi_win_phys[THOR_BDSI_W_DSI] == 0x0ae94000u &&
          thor_bdsi_win_phys[THOR_BDSI_W_PHY] == 0x0ae95000u && thor_bdsi_win_phys[THOR_BDSI_W_INTF2] == 0x0ae37000u);
    CHECK(!thor_bdsi_win_rw(THOR_BDSI_W_INTF2) && thor_bdsi_win_rw(THOR_BDSI_W_CC) && thor_bdsi_win_rw(THOR_BDSI_W_DSI) && thor_bdsi_win_rw(THOR_BDSI_W_PHY));
    for (unsigned w = 0; w < THOR_BDSI_NWIN; ++w) {
        CHECK(thor_bdsi_win_bytes[w] == 0x1000u);
        for (unsigned mode : {0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, ~0u}) {
            const bool common = w <= THOR_BDSI_W_PHY || w == THOR_BDSI_W_INTF2;
            CHECK(thor_bdsi_win_mode(w, mode) == (mode == 7u || (mode == 6u && (common || w == THOR_BDSI_W_I1)) || (mode == 3u && common)));
        }
    }
    // every list store and every DCS store: allowed by the allow-list, never forbidden
    std::set<uint32_t> ccOffs;
    for (unsigned i = 0; i < THOR_BDSI_NSTEP; ++i) {
        const thor_bdsi_step &s = thor_bdsi_seq[i];
        CHECK(s.w < THOR_BDSI_W_RW);
        if (s.kind == THOR_BDSI_K_POLL) {CHECK(s.us > 0u && s.us <= 10000u && s.mask != 0u); continue;}
        CHECK(thor_bdsi_addr_ok(s.w, s.off, s.value));
        CHECK(!forbiddenPhys(thor_bdsi_win_phys[s.w] + s.off));
        CHECK(s.off < thor_bdsi_win_limit[s.w]);
        if (s.w == THOR_BDSI_W_CC) ccOffs.insert(s.off);
        if (s.w == THOR_BDSI_W_CC && (s.off == THOR_BDSI_CC_PCLK0_CFG || s.off == THOR_BDSI_CC_BYTE0_CFG)) {
            const unsigned src = thor_bdsi_rcg_src(s.value);
            CHECK(src == 0u || src == (s.off == THOR_BDSI_CC_PCLK0_CFG ? 1u : 2u));
        }
    }
    CHECK((ccOffs == std::set<uint32_t>{0x004u, 0x028u, 0x02cu, 0x038u, 0x0a8u, 0x0acu, 0x108u, 0x10cu}));
    for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p)
        for (unsigned i = 0; i < thor_bdsi_pkt_stores(p); ++i) {
            uint32_t off = 0, v = 0;
            CHECK(thor_bdsi_pkt_store(p, i, &off, &v));
            CHECK(thor_bdsi_addr_ok(THOR_BDSI_W_DSI, off, v) && !forbiddenPhys(0x0ae94000u + off));
            CHECK(off != THOR_BDSI_D_CTRL && off != THOR_BDSI_D_CLK_CTRL && off != THOR_BDSI_D_DMA_CTRL);   // DCS never changes the mode
        }
    // allow-list sweep: dispcc only the 8 offsets, CFG sources never 3/4 (DSI1); windows other than the three never.
    unsigned admitted = 0;
    for (uint32_t off = 0; off < 0x1000u; off += 4)
        for (uint32_t v : {0u, 1u, 2u, 0x100u, 0x201u, 0x300u, 0x401u, 0x200u, 0x101u, 0x80000000u}) {
            const int ok = thor_bdsi_addr_ok(THOR_BDSI_W_CC, off, v);
            if (ok) {
                ++admitted;
                CHECK(ccOffs.count(off) == 1);
                if (off == THOR_BDSI_CC_PCLK0_CFG || off == THOR_BDSI_CC_BYTE0_CFG) CHECK(thor_bdsi_rcg_src(v) != 3u && thor_bdsi_rcg_src(v) != 4u);
            }
            CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_INTF2, off, v) && !thor_bdsi_addr_ok(THOR_BDSI_NWIN, off, v));
            if (off >= 0x400u) CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_DSI, off, v));
            if (off >= 0x800u) CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_PHY, off, v));
        }
    CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_DSI, THOR_BDSI_D_HW, 0) && !thor_bdsi_addr_ok(THOR_BDSI_W_DSI, 0x6u, 0));
    CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_CC, THOR_BDSI_CC_PCLK0_CFG, 0x300u) && !thor_bdsi_addr_ok(THOR_BDSI_W_CC, THOR_BDSI_CC_BYTE0_CFG, 0x401u));
    // PLL arithmetic: VCO = 19.2 MHz x 2 x (dec + frac / 2^18); B0 rates (CLK file) 1048067871 / 524033936 / 87338990 / 65504242.
    uint32_t dec = 0, fl = 0, fm = 0, fh = 0, outdiv = 0, cfg0 = 0;
    for (unsigned i = 0; i < THOR_BDSI_TEAR; ++i) {
        const thor_bdsi_step &s = thor_bdsi_seq[i];
        if (s.w != THOR_BDSI_W_PHY || s.kind != THOR_BDSI_K_ST) continue;
        if (s.off == 0x5e0u) dec = s.value;
        if (s.off == 0x5e4u) fl = s.value;
        if (s.off == 0x5e8u) fm = s.value;
        if (s.off == 0x5ecu) fh = s.value;
        if (s.off == 0x654u) outdiv = s.value;
        if (s.off == 0x010u) cfg0 = s.value;
    }
    const double frac = fl | fm << 8 | fh << 16;
    const double vco = 38400000.0 * (dec + frac / 262144.0), bit = vco / (1u << outdiv) / (cfg0 & 0xfu);
    const double pix = bit / ((cfg0 >> 4) & 0xfu), byte = bit / 8.0;
    CHECK(vco > 1048067000.0 && vco < 1048069000.0);
    CHECK(bit > 524033000.0 && bit < 524035000.0 && pix > 87338000.0 && pix < 87340000.0 && byte > 65504000.0 && byte < 65505000.0);
    printf("values: VCO %.0f Hz, bit %.0f, pclk0 %.0f, byte0 %.0f; %u dispcc allow-list admits, all on *0 registers\n", vco, bit, pix, byte, admitted);
}

// ---- list order ----
static int firstAt(unsigned w, uint32_t off) {for (unsigned i = 0; i < THOR_BDSI_NSTEP; ++i) if (thor_bdsi_seq[i].w == w && thor_bdsi_seq[i].off == off) return (int)i; return -1;}
static void test_list() {
    const int esc = firstAt(THOR_BDSI_W_CC, THOR_BDSI_CC_ESC0_CBCR), refgen = firstAt(THOR_BDSI_W_PHY, 0x1acu), pllStart = THOR_BDSI_LOCK_POLL - 1;
    const int rcg = firstAt(THOR_BDSI_W_CC, THOR_BDSI_CC_PCLK0_CFG), link = firstAt(THOR_BDSI_W_CC, THOR_BDSI_CC_BYTE0_CBCR);
    const int ctrl = firstAt(THOR_BDSI_W_DSI, THOR_BDSI_D_CLK_CTRL), en = (int)THOR_BDSI_UP_NEXT - 1;
    CHECK(esc >= 0 && esc < refgen && refgen < pllStart && pllStart < rcg && rcg < link && link < ctrl && ctrl < en);
    CHECK(thor_bdsi_seq[pllStart].off == THOR_BDSI_P_PLL_CNTRL && thor_bdsi_seq[pllStart].value == 1u);
    CHECK(thor_bdsi_seq[THOR_BDSI_LOCK_POLL].kind == THOR_BDSI_K_POLL && thor_bdsi_seq[THOR_BDSI_LOCK_POLL].off == THOR_BDSI_PLL_STATUS &&
          thor_bdsi_seq[THOR_BDSI_LOCK_POLL].us == 5000u);
    CHECK(thor_bdsi_seq[en].off == THOR_BDSI_D_CTRL && thor_bdsi_seq[en].value == 0x1f5u);
    CHECK(thor_bdsi_seq[THOR_BDSI_STOP_POLL].kind == THOR_BDSI_K_POLL && thor_bdsi_seq[THOR_BDSI_STOP_POLL].off == THOR_BDSI_D_LANE_STATUS);
    for (unsigned i = THOR_BDSI_UP_NEXT; i < THOR_BDSI_TEAR; ++i) CHECK(thor_bdsi_seq[i].kind == THOR_BDSI_K_POLL);
    // Teardown: every entry needs a bring-up store with the same window; the order of the undone stores is the reverse of the bring-up
    // classes: controller, RCG park, link branches, PLL, PHY, esc0.
    int lastNeeds = 1 << 30;
    unsigned lastClass = 0;
    for (unsigned i = THOR_BDSI_TEAR; i < THOR_BDSI_NSTEP; ++i) {
        const thor_bdsi_step &s = thor_bdsi_seq[i];
        CHECK(s.needs >= 0 && (unsigned)s.needs < THOR_BDSI_TEAR && thor_bdsi_seq[s.needs].kind == THOR_BDSI_K_ST && thor_bdsi_seq[s.needs].w == s.w);
        CHECK(s.grp >= THOR_BDSI_G_FIRST_TEAR && s.grp >= lastClass);
        lastClass = s.grp;
        (void)lastNeeds;
    }
    // The final teardown state equals T34 (macOS at handover) for every register B3 touched that T34 read.
    struct {unsigned w; uint32_t off, t34;} handover[] = {
        {THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, 0u}, {THOR_BDSI_W_DSI, THOR_BDSI_D_INTR, 0xaa20aa02u}, {THOR_BDSI_W_DSI, THOR_BDSI_D_CLK_CTRL, 0u},
        {THOR_BDSI_W_PHY, 0x024u, 0u}, {THOR_BDSI_W_PHY, 0x0a0u, 0u}, {THOR_BDSI_W_PHY, 0x014u, 0x10u}, {THOR_BDSI_W_PHY, 0x03cu, 0u},
        {THOR_BDSI_W_CC, 0x004u, 0u}, {THOR_BDSI_W_CC, 0x028u, 0u}, {THOR_BDSI_W_CC, 0x02cu, 0u}, {THOR_BDSI_W_CC, 0x038u, 0u},
        {THOR_BDSI_W_CC, 0x0acu, 0u}, {THOR_BDSI_W_CC, 0x10cu, 0u},
    };
    for (auto &h : handover) {
        int last = -1;
        for (unsigned i = 0; i < THOR_BDSI_NSTEP; ++i) if (thor_bdsi_seq[i].kind == THOR_BDSI_K_ST && thor_bdsi_seq[i].w == h.w && thor_bdsi_seq[i].off == h.off) last = (int)i;
        CHECK(last >= (int)THOR_BDSI_TEAR && thor_bdsi_seq[last].value == h.t34);   // CBCRs: value 0 = enable off (T34 0x80000000 is CLK_OFF)
    }
    printf("list: %u entries, bring-up %u, teardown %u; order esc0 < PHY < PLL lock < RCG < link < controller\n", THOR_BDSI_NSTEP, THOR_BDSI_TEAR,
           THOR_BDSI_NSTEP - THOR_BDSI_TEAR);
}

// ---- DCS ----
static uint32_t word(uint8_t di, uint8_t b1, uint8_t b2, bool lng, bool rd) {return (uint32_t)b1 | (uint32_t)b2 << 8 | (uint32_t)di << 16 | 0x80000000u | (lng ? 0x40000000u : 0) | (rd ? 0x20000000u : 0);}
static void test_dcs() {
    // MIPI DSI data types: 0x05 DCS short write 0, 0x15 DCS short write 1, 0x23 generic short write 2, 0x06 DCS read, 0x37 max return
    // size, 0x39 DCS long write. Generic 2-byte writes F0 50 / B9 00 (mipi_dsi_generic_write: 2 bytes -> 0x23).
    const uint32_t want[THOR_BDSI_NPKT][2] = {
        {word(0x37, 1, 0, false, false), 0}, {word(0x06, 0x0a, 0, false, true), 0}, {word(0x23, 0xf0, 0x50, false, false), 0},
        {word(0x23, 0xb9, 0x00, false, false), 0}, {word(0x05, 0x11, 0, false, false), 0},
        {word(0x39, 3, 0, true, false), 0x51u | 0x40u << 8 | 0x00u << 16 | 0xffu << 24}, {word(0x06, 0x0a, 0, false, true), 0},
        {word(0x05, 0x28, 0, false, false), 0}, {word(0x05, 0x10, 0, false, false), 0}, {word(0x06, 0x0a, 0, false, true), 0}};
    for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p) {
        CHECK(thor_bdsi_pkts[p].w[0] == want[p][0]);
        CHECK(thor_bdsi_pkts[p].words == (want[p][1] ? 2u : 1u) && (thor_bdsi_pkts[p].words == 1u || thor_bdsi_pkts[p].w[1] == want[p][1]));
        CHECK(!!thor_bdsi_pkts[p].read == ((want[p][0] >> 16 & 0x3fu) == 0x06u));
        // never DCS 29 (display on) in any byte position of a command
        CHECK(((thor_bdsi_pkts[p].w[0] >> 16) & 0x3fu) == 0x39u || (thor_bdsi_pkts[p].w[0] & 0xffu) != 0x29u);
    }
    CHECK(thor_bdsi_pkts[4].after_us >= 120000u && thor_bdsi_pkts[7].after_us >= 50000u && thor_bdsi_pkts[8].after_us >= 120000u);
    CHECK(THOR_BDSI_PKT_BEFORE < 4u && THOR_BDSI_PKT_AFTER > 5u && THOR_BDSI_PKT_AFTER < 7u && THOR_BDSI_PKT_OFF > 8u);
    // brightness 0x40 <= 255 / 4 (Q6-5)
    CHECK(((thor_bdsi_pkts[5].w[1] >> 8) & 0xffu) == 0x40u && 0x40u * 4u <= 0x100u);
    // per-packet stores: reads clear RDBK first; FIFO word count even; DMA_LEN = 4 x words; one trigger; FIFO cleaned after.
    for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p) {
        unsigned fifo = 0, trig = 0, rdbk = 0, len = 0;
        bool afterTrig = false, cleaned = false;
        for (unsigned i = 0; i < thor_bdsi_pkt_stores(p); ++i) {
            uint32_t off = 0, v = 0;
            thor_bdsi_pkt_store(p, i, &off, &v);
            if (off == THOR_BDSI_D_TPG_FIFO) {CHECK(!afterTrig); ++fifo;}
            if (off == THOR_BDSI_D_TRIG_DMA) {++trig; afterTrig = true; CHECK(v == 1u);}
            if (off == THOR_BDSI_D_RDBK_CTRL) {CHECK(!afterTrig); ++rdbk;}
            if (off == THOR_BDSI_D_DMA_LEN) {len = v; CHECK(!afterTrig);}
            if (off == THOR_BDSI_D_TPG_CTRL && afterTrig) CHECK(v == 0u);
            if (off == THOR_BDSI_D_FIFO_RESET && v == 0u) cleaned = afterTrig;
        }
        CHECK(fifo % 2u == 0u && fifo >= thor_bdsi_pkts[p].words && trig == 1u && len == 4u * thor_bdsi_pkts[p].words && cleaned);
        CHECK(rdbk == (thor_bdsi_pkts[p].read ? 2u : 0u));
    }
    printf("dcs: %u packets, no 29; 0A read before 11, after 11/51, after 10\n", THOR_BDSI_NPKT);
}

// ---- guard ----
static bool ruleModel(unsigned next, const uint32_t *done, unsigned step, unsigned w, uint32_t off, uint32_t value) {
    if (step >= THOR_BDSI_NSTEP || step < next) return false;
    const thor_bdsi_step &s = thor_bdsi_seq[step];
    if (s.kind != THOR_BDSI_K_ST || s.w != w || s.off != off || s.value != value) return false;
    auto isDone = [&](int i) {return i >= 0 && ((done[i / 32] >> (i % 32)) & 1u);};
    if (step < THOR_BDSI_TEAR) {
        for (unsigned j = next; j < step; ++j) if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST) return false;
        return true;
    }
    if (!isDone(s.needs)) return false;
    for (unsigned j = std::max(next, (unsigned)THOR_BDSI_TEAR); j < step; ++j)
        if (thor_bdsi_seq[j].kind == THOR_BDSI_K_ST && isDone(thor_bdsi_seq[j].needs)) return false;
    return true;
}
static void test_guard() {
    unsigned checked = 0, admitted = 0;
    // positions: after each bring-up prefix, and after the full bring-up with a few teardown prefixes
    for (unsigned prefix = 0; prefix <= THOR_BDSI_NSTEP; ++prefix) {
        uint32_t done[THOR_BDSI_DONE_WORDS] = {};
        unsigned next = 0;
        for (unsigned i = 0; i < prefix; ++i) {
            if (thor_bdsi_seq[i].kind != THOR_BDSI_K_ST) {next = i + 1; continue;}
            if (i >= THOR_BDSI_TEAR && !((done[thor_bdsi_seq[i].needs / 32] >> (thor_bdsi_seq[i].needs % 32)) & 1u)) continue;
            done[i / 32] |= 1u << (i % 32); next = i + 1;
        }
        for (unsigned step = 0; step < THOR_BDSI_NSTEP + 2; ++step) {
            std::vector<std::pair<uint32_t, uint32_t>> cands = {{0, 0}, {0x1, 1}};
            if (step < THOR_BDSI_NSTEP) {const thor_bdsi_step &s = thor_bdsi_seq[step]; cands.push_back({s.off, s.value}); cands.push_back({s.off, s.value ^ 1u}); cands.push_back({s.off + 4u, s.value});}
            for (unsigned w = 0; w < THOR_BDSI_NWIN; ++w)
                for (auto &c : cands) {
                    unsigned n = next; uint32_t d[THOR_BDSI_DONE_WORDS]; memcpy(d, done, sizeof d);
                    const bool got = thor_bdsi_seq_take(&n, d, step, w, c.first, c.second, 3) != 0;
                    const bool want = ruleModel(next, done, step, w, c.first, c.second);
                    CHECK(got == want);
                    if (got) {CHECK(n == step + 1u && ((d[step / 32] >> (step % 32)) & 1u)); ++admitted;}
                    {unsigned n4 = next; uint32_t d4[THOR_BDSI_DONE_WORDS]; memcpy(d4, done, sizeof d4);   // mode 6 = B3's list unchanged
                     CHECK((thor_bdsi_seq_take(&n4, d4, step, w, c.first, c.second, 6) != 0) == want);}
                    for (unsigned m : {0u, 1u, 2u, 4u, 5u}) {unsigned n2 = next; uint32_t d2[THOR_BDSI_DONE_WORDS]; memcpy(d2, done, sizeof d2); CHECK(!thor_bdsi_seq_take(&n2, d2, step, w, c.first, c.second, m));}
                    ++checked;
                }
        }
    }
    // DCS guard: not before the bring-up, not after a teardown store, only in order, only mode 3.
    {
        uint32_t done[THOR_BDSI_DONE_WORDS] = {};
        unsigned pkt = 0, idx = 0;
        uint32_t off = 0, v = 0;
        thor_bdsi_pkt_store(0, 0, &off, &v);
        CHECK(!thor_bdsi_dcs_take(0, done, &pkt, &idx, THOR_BDSI_W_DSI, off, v, 3));
        for (unsigned i = 0; i < THOR_BDSI_TEAR; ++i) if (thor_bdsi_seq[i].kind == THOR_BDSI_K_ST) done[i / 32] |= 1u << (i % 32);
        CHECK(!thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &pkt, &idx, THOR_BDSI_W_DSI, off, v, 2));
        CHECK(!thor_bdsi_dcs_take(THOR_BDSI_TEAR + 1u, done, &pkt, &idx, THOR_BDSI_W_DSI, off, v, 3));
        CHECK(!thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &pkt, &idx, THOR_BDSI_W_PHY, off, v, 3));
        uint32_t partial[THOR_BDSI_DONE_WORDS]; memcpy(partial, done, sizeof partial); partial[0] &= ~1u;
        CHECK(!thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, partial, &pkt, &idx, THOR_BDSI_W_DSI, off, v, 3));
        unsigned total = 0;
        for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p)
            for (unsigned i = 0; i < thor_bdsi_pkt_stores(p); ++i) {
                thor_bdsi_pkt_store(p, i, &off, &v);
                CHECK(!thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &pkt, &idx, THOR_BDSI_W_DSI, off, v ^ 0x100u, 3));
                CHECK(thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &pkt, &idx, THOR_BDSI_W_DSI, off, v, 3));
                ++total;
            }
        CHECK(pkt == THOR_BDSI_NPKT && idx == 0);
        CHECK(!thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &pkt, &idx, THOR_BDSI_W_DSI, THOR_BDSI_D_INTR, THOR_BDSI_INTR_ACK, 3));
        // mode 6: B3 packets 0..1 only (the init goes out from B4c's list in video mode); modes 4 / 5 (retired B4 / B4b): none
        unsigned p5 = 0, i5 = 0;
        for (unsigned p = 0; p < THOR_BDSI_PKT_B4B; ++p)
            for (unsigned i = 0; i < thor_bdsi_pkt_stores(p); ++i) {
                thor_bdsi_pkt_store(p, i, &off, &v);
                for (unsigned rm : {4u, 5u}) {unsigned p4 = p5, i4 = i5; CHECK(!thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &p4, &i4, THOR_BDSI_W_DSI, off, v, rm));}
                CHECK(thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &p5, &i5, THOR_BDSI_W_DSI, off, v, 6));
            }
        thor_bdsi_pkt_store(THOR_BDSI_PKT_B4B, 0, &off, &v);
        CHECK(p5 == THOR_BDSI_PKT_B4B && !thor_bdsi_dcs_take(THOR_BDSI_UP_NEXT, done, &p5, &i5, THOR_BDSI_W_DSI, off, v, 6));
        printf("guard: %u (position, step, window, candidate) checks against the independent rule, %u admitted; dcs %u stores in order\n", checked, admitted, total);
    }
}

// ---- plan on a register model ----
struct Model {
    // B5 (mode 7): the real guard thor_bdsi5_admit, then a fallible sink (failAt: the store at that attempt index is refused after
    // admission, i.e. it did not take effect); the buffer ThorBmem holds sealed (sealed), no buffer access by the plan at all.
    thor_bdsi5_g g5 = {};
    uint64_t sealed = 0;
    std::vector<std::vector<uint32_t>> attempts;
    unsigned failAt = ~0u, hits = 0, reads = 0, clears = 0, flushes = 0, guardRefused = 0, srcWrites = 0;
    bool pending = false, stall = false, srcZeroed = false, srcBad = false;
    std::map<std::pair<unsigned, uint32_t>, uint32_t> inject;
    std::map<std::pair<unsigned, uint32_t>, uint32_t> reg;
    std::vector<std::pair<unsigned, uint32_t>> stores;
    std::vector<std::vector<uint32_t>> log;       // every admitted store: step, window, offset, value, model time
    thor_bdsi_gs gs = {};
    unsigned mode = 3;
    bool b4 = false, lit = false, slept = false;        // B4 panel model: 29 seen, 10 seen
    uint64_t teOn = 0; uint32_t f1Base = 0;
    int refuse4 = -1;                // B4 list entry to refuse (its first store)
    int sampleBad = -1;              // hold sample to break, with what
    int badKind = 0;                 // 1 FIFO underflow, 2 INTF_1 at 30 Hz, 3 INTF_2 stopped, 4 0A 0x98, 5 DLN0 error, 6 ACK error, 7 touch, 8 INTF_2 at half rate
    unsigned litPm = 0x9cu;          // 0A once 29 went out (T38/T39 measured 0x98: display-on never reported)
    unsigned hold = 0;
    uint64_t t = 1000000;
    int refuseStore = -1;            // list entry to refuse
    int pollFail = -1;               // list poll entry that never succeeds
    int pktFail = -1;                // packet with no DMA done
    int pktErr = -1;                 // packet with ACK_ERR set
    int pktPhyErr = -1;              // packet with a DLN0_PHY_ERR error bit set
    unsigned pmBefore = 0x08, pmAfter = 0x98, pmOff = 0x08;   // 0A: booster on; after 11 + sleep out, normal mode; display off
    bool intfStops = false, intfUnread = false;
    unsigned touchState = 4;
    bool touchStops = false, touchFails = false;
    uint32_t readDi = 0x21u;
    uint32_t f2 = 1000;
    unsigned curPkt = 0;
    bool bad = false;
    bool outside = false;            // a store outside the static allow-list or into a forbidden (top-path) address
    int i1Status = -1;               // >= 0: INTF_1 STATUS reads this (pre-check cases)
    bool i1Volatile = false;         // INTF_1 0x08c alternates 0x00 / 0x10 between reads (T40)
    unsigned i1VolReads = 0;
    bool mdpOff = false;             // dispcc MDP CBCR reads off
};
static uint32_t mRead(void *c, unsigned w, uint32_t off) {
    Model *m = (Model *)c;
    CHECK(thor_bdsi_win_mode(w, m->mode) && !(off & 3u) && off < thor_bdsi_win_bytes[w]);
    ++m->reads;
    if (m->mode == 7u) {
        // DMA0 PE / CDP / MULTIRECT words and PINGPONG_2 are outside T34: the fixture must name them, else they read all-ones.
        if (((w == THOR_BDSI_W_DMA0 && off >= 0x100u) || w == THOR_BDSI_W_PP2) && !m->reg.count({w, off})) return ~0u;
        if (m->inject.count({w, off})) return m->inject.at({w, off});
        if (m->teOn && m->reg[{THOR_BDSI_W_I1, 0u}]) {
            if (w == THOR_BDSI_W_TOP && off == 0x14u && m->sampleBad == (int)m->hold - 1)
                return m->reg[{w, off}] | (m->badKind == 9 ? 1u << 28 : m->badKind == 10 ? 1u << 26 : 0u);
            if (w == THOR_BDSI_W_I1 && off == 0x184u) return (uint32_t)(m->t - m->teOn);
        }
    }
    for (unsigned i = 0; i < THOR_BDSI_TEAR; ++i)
        if ((int)i == m->pollFail && thor_bdsi_seq[i].w == w && thor_bdsi_seq[i].off == off) return ~thor_bdsi_seq[i].value & thor_bdsi_seq[i].mask;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_HW) return THOR_BDSI_HW_6G_V2_7;
    const uint64_t since = m->teOn ? m->t - m->teOn : 0u;
    const bool bad = m->sampleBad >= 0 && m->teOn && since >= thor_bdsi4_sample_at_us[m->sampleBad] && since < thor_bdsi4_sample_at_us[m->sampleBad] + 1000000u;
    if (w == THOR_BDSI_W_I1) {
        auto it = m->reg.find({w, off});
        const uint32_t te = m->reg.count({w, 0u}) ? m->reg[{w, 0u}] : 0u;
        if (off == THOR_BDSI_I_STATUS) return m->i1Status >= 0 ? (uint32_t)m->i1Status : te & 1u;
        if (off == THOR_BDSI_I_FRAMES) {
            if (!(te & 1u)) return m->f1Base;
            return m->f1Base + (uint32_t)((m->t - m->teOn) * (bad && m->badKind == 2 ? 30u : 60u) / 1000000u);
        }
        if (it == m->reg.end()) {   // T34 (macOS handover) values, bdisp-diff-vs-B0.txt :509-552; 0x0b8 = 0x10 as in every B0 INTF;
            if (off == 0x060u) return 0x110u;   // 0x08c volatile (T40: 0x10 and 0x00): m->i1Volatile flips it on every read
            if (off == 0x004u) return 0x00800000u;
            if (off == 0x08cu) return m->i1Volatile ? (++m->i1VolReads & 1u ? 0x00u : 0x10u) : 0x10u;
            if (off == 0x0b8u) return 0x10u;
            if (off == 0x090u) return 0x2100u;
            if (off == 0x094u) return 0x01234567u;
        }
        return it == m->reg.end() ? 0u : it->second;
    }
    if (w == THOR_BDSI_W_INTF2 && off == THOR_BDSI_INTF2_FRAMES) return bad && m->badKind == 3 ? 7u : (uint32_t)(m->t * (bad && m->badKind == 8 ? 60u : 120u) / 1000000u);
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_FIFO && bad && m->badKind == 1) return 0x11111010u | 0x8u;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_FIFO) return 0x11111010u;     // T37 value: EMPTY bits only
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_INTR && !m->reg.count({w, off})) return THOR_BDSI_INTR_INHERITED;
    if (w == THOR_BDSI_W_CC && off == THOR_BDSI_CC_AHB_CBCR) return 0x1u;
    if (w == THOR_BDSI_W_CC && off == THOR_BDSI_CC_MDP_CBCR) return m->mdpOff ? 0x80000000u : 0x1u;
    if (w == THOR_BDSI_W_CC && (off == 0x004u || off == 0x028u || off == 0x02cu || off == 0x038u)) {
        auto it = m->reg.find({w, off});
        return it != m->reg.end() && (it->second & 1u) ? 0x1u : 0x80000000u;
    }
    if (w == THOR_BDSI_W_CC && (off == 0x0a8u || off == 0x108u)) return 0u;             // update done at once
    if (w == THOR_BDSI_W_PHY && off == 0x140u) return 1u;
    if (w == THOR_BDSI_W_PHY && off == THOR_BDSI_PLL_STATUS) return m->reg[{w, THOR_BDSI_P_PLL_CNTRL}] & 1u ? 0x51u : 0x50u;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_LANE_STATUS) return m->reg[{w, THOR_BDSI_D_CTRL}] & 1u ? 0x1f1fu : 0u;
    if (w == THOR_BDSI_W_PHY && off == THOR_BDSI_P_LANE_STATUS0) return 0x1fu;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_INTR) return (int)m->curPkt == m->pktFail ? THOR_BDSI_INTR_INHERITED : m->reg[{w, off}] | 1u;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_ACK_ERR) return ((int)m->curPkt == m->pktErr && !m->b4) || (bad && m->badKind == 6) ? 0x10000u : 0u;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_TIMEOUT) return 1u;            // B0 (lit) reads 1: recorded, not judged
    // DLN0_PHY_ERR: T36 and B0 (Armada, lit) both read 0x00088888 (non-error bits); an error adds a dsi_host.c:1620 bit.
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_PHY_ERR) return ((int)m->curPkt == m->pktPhyErr && !m->b4) || (bad && m->badKind == 5) ? 0x88888u | 0x1000u : 0x88888u;
    if (w == THOR_BDSI_W_DSI && off == THOR_BDSI_D_RDBK0) {
        unsigned pm = m->curPkt == THOR_BDSI_PKT_BEFORE ? m->pmBefore : m->curPkt == THOR_BDSI_PKT_AFTER ? m->pmAfter : m->pmOff;
        if (m->b4) pm = m->slept ? 0x08u : m->lit ? (bad && m->badKind == 4 ? 0x98u : m->litPm) : 0x98u;
        return m->readDi << 24 | pm << 16;
    }
    auto it = m->reg.find({w, off});
    return it == m->reg.end() ? 0u : it->second;
}
static bool forbiddenPhys(uint64_t a);
static int mStore(void *c, unsigned step, unsigned w, uint32_t off, uint32_t value) {
    Model *m = (Model *)c;
    if (m->mode == 7u) {
        // Independent of the guard: SRC0 only the sealed buffer, then 0, once each; everything else the static mode-7 allow-list.
        const bool src = w == THOR_BDSI_W_DMA0 && off == THOR_BDSI5_SRC0;
        const bool valid = src ? (value && value == m->sealed && !m->srcWrites) || (!value && m->srcWrites == 1u)
                               : thor_bdsi_addr_mode(w, off, value, 7u) != 0;
        thor_bdsi5_g g = m->g5; thor_bdsi_gs gs = m->gs;
        if (!thor_bdsi5_admit(&gs, &g, step, w, off, value, 7u, m->sealed)) {++m->guardRefused; return 0;}
        m->g5 = g; m->gs = gs;
        if (!valid || w >= THOR_BDSI_W_RW || forbiddenPhys(thor_bdsi_win_phys[w] + off)) {m->bad = m->outside = true; if (src) m->srcBad = true; return 0;}
        if (src && m->srcZeroed) m->srcBad = true;
        m->attempts.push_back({step, w, off, value});
        if (m->attempts.size() - 1u == m->failAt) {++m->hits; if (src) ++m->srcWrites; if (src && !value) m->srcZeroed = true; return 0;}
        if (src) {++m->srcWrites; if (!value) m->srcZeroed = true;}
        if (step == THOR_BDSI_DCS_STEP && off == THOR_BDSI_D_TPG_CTRL && value) m->curPkt = m->reg.count({w, THOR_BDSI_D_RDBK_CTRL}) ? 1u : 0u;
    } else if (!thor_bdsi_addr_ok(w, off, value) || w >= THOR_BDSI_W_RW || forbiddenPhys(thor_bdsi_win_phys[w] + off)) {m->bad = m->outside = true; return 0;}
    if ((int)step == m->refuseStore) return 0;
    if (m->refuse4 >= 0 && step == THOR_BDSI4_STEP + (unsigned)m->refuse4) return 0;
    if (m->mode != 7u) {
        thor_bdsi_gs before = m->gs;
        if (!thor_bdsi_admit(&m->gs, step, w, off, value, m->mode)) {m->bad = true; return 0;}
        if (step == THOR_BDSI_DCS_STEP && off == THOR_BDSI_D_TPG_CTRL && value) m->curPkt = before.pkt;
    }
    const bool b4step = (step >= THOR_BDSI4_STEP && step < THOR_BDSI4_STEP + THOR_BDSI4_N) || step == THOR_BDSI4_HOLD_STEP;
    if (b4step) m->b4 = true;
    if (off == THOR_BDSI_D_TPG_FIFO && value == 0x80050029u && b4step) m->lit = true;
    if (off == THOR_BDSI_D_TPG_FIFO && value == 0x80050010u && b4step) m->slept = true;
    if (step == THOR_BDSI4_HOLD_STEP && off == THOR_BDSI_D_CTRL && value == THOR_BDSI4_CTRL_VIDCMD) ++m->hold;
    if (w == THOR_BDSI_W_I1 && off == THOR_BDSI_I_TE) {
        if (value) m->teOn = m->t; else m->f1Base = mRead(c, w, THOR_BDSI_I_FRAMES);
    }
    if (w == THOR_BDSI_W_DMA0 && off == 0x138u && m->mode == 7u) {++m->clears; m->reg[{w, off}] = 0u;}             // write-1-to-clear
    else if (w == THOR_BDSI_W_CTL1 && off == 0x018u) {++m->flushes; m->reg[{w, off}] = m->pending ? value : 0u;}    // self-clearing
    else if (!(w == THOR_BDSI_W_CTL1 && off == 0x110u)) m->reg[{w, off}] = value;
    m->stores.push_back({w, off});
    m->log.push_back({step, w, off, value, (uint32_t)m->t});
    return 1;
}
static uint32_t mNow(void *c) {return (uint32_t)((Model *)c)->t;}
static void mSleep(void *c, uint32_t us) {
    Model *m = (Model *)c;
    m->t += m->stall && us == 1000000u ? 55000000u : us ? us : 1u;   // stall: the first hold wait oversleeps past the 55 s cap
}
static volatile uint32_t *gK;
static void mIntf(void *c, unsigned stage) {
    Model *m = (Model *)c;
    volatile uint32_t *i = gK + TBD_I + THOR_BDSI_I_WORDS * stage;
    i[0] = (uint32_t)(m->t / 1000u);
    if (m->intfUnread) return;
    i[1] = m->f2;
    m->f2 += (stage == 1u && m->intfStops) ? 0u : 24u;
    i[2] = m->f2; i[3] = 200000u;
}
static void mTouch(void *c, unsigned stage) {
    Model *m = (Model *)c;
    CHECK(stage <= 4u);
    volatile uint32_t *t = gK + thor_bdsi_touch_at(stage);
    const uint64_t since = m->teOn ? m->t - m->teOn : 0u;
    const bool bad = stage >= 2u && m->sampleBad >= 0 && m->badKind == 7 && since >= thor_bdsi4_sample_at_us[m->sampleBad] &&
                     since < thor_bdsi4_sample_at_us[m->sampleBad] + 1000000u;
    t[0] = (uint32_t)(m->t / 1000u); t[1] = m->touchState; t[2] = stage == 1u && m->touchStops ? 50u : 50u + 40u * stage;
    t[3] = (stage == 1u && m->touchFails) || bad ? 1u : 0u; t[4] = 0;
}
static const thor_bdsi_ops kOps = {mStore, mRead, mNow, mSleep, mIntf, mTouch};
static uint32_t gRec[THOR_BDSI_WORDS];
static int runPlan(Model &m) {
    memset(gRec, 0, sizeof gRec);
    gK = gRec;
    gRec[TBD_MODE] = m.mode;
    return thor_bdsi_plan(&kOps, &m, gRec);
}
static bool allTornDown(const Model &m) {
    // after the plan every register B3 brought up is back to the T34 value
    auto v = [&](unsigned w, uint32_t off) {auto it = m.reg.find({w, off}); return it == m.reg.end() ? 0u : it->second;};
    return v(THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL) == 0u && v(THOR_BDSI_W_DSI, THOR_BDSI_D_CLK_CTRL) == 0u && v(THOR_BDSI_W_PHY, 0x024u) == 0u &&
           v(THOR_BDSI_W_PHY, 0x03cu) == 0u && v(THOR_BDSI_W_CC, 0x004u) == 0u && v(THOR_BDSI_W_CC, 0x028u) == 0u &&
           v(THOR_BDSI_W_CC, 0x02cu) == 0u && v(THOR_BDSI_W_CC, 0x038u) == 0u && v(THOR_BDSI_W_CC, 0x0acu) == 0u && v(THOR_BDSI_W_CC, 0x10cu) == 0u &&
           v(THOR_BDSI_W_PHY, 0x0a0u) == 0u && v(THOR_BDSI_W_PHY, 0x528u) == 0u && v(THOR_BDSI_W_PHY, 0x1acu) == 0u;
}
static void test_plan() {
    {
        Model m;
        const int st = runPlan(m);
        CHECK(st == 5 && !m.bad && gRec[TBD_REF] == 0);
        CHECK((gRec[TBD_FLAGS] & (THOR_BDSI_F_LOCK | THOR_BDSI_F_UP | THOR_BDSI_F_DCS | THOR_BDSI_F_OFF)) ==
              (THOR_BDSI_F_LOCK | THOR_BDSI_F_UP | THOR_BDSI_F_DCS | THOR_BDSI_F_OFF));
        CHECK(allTornDown(m));
        uint32_t v[TBDV_WORDS];
        thor_bdsi_verdict(gRec, v);
        if (!v[TBDV_PASS]) printf("  b3 good: lock %u dcs %u pm %u off %u intf %u touch %u st %d\n", v[1], v[2], v[3], v[4], v[5], v[6], (int)gRec[TBD_STATE]);
        CHECK(v[TBDV_PASS] == 1u && v[TBDV_PM] == 1u && v[TBDV_INTF] == 1u && v[TBDV_TOUCH] == 1u);
        // every list store went through, in list order, DCS between bring-up and teardown
        unsigned listStores = 0;
        for (unsigned i = 0; i < THOR_BDSI_NSTEP; ++i) listStores += thor_bdsi_seq[i].kind == THOR_BDSI_K_ST;
        unsigned dcs = 0;
        for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p) dcs += thor_bdsi_pkt_stores(p);
        CHECK(m.stores.size() == listStores + dcs);
        // timing: 11 -> next >= 120 ms; 28 -> 10 >= 50 ms; reset toggle 20 ms
        CHECK(gRec[TBD_D + THOR_BDSI_D_WORDS * 5] - gRec[TBD_D + THOR_BDSI_D_WORDS * 4] >= 120000u);
        CHECK(gRec[TBD_D + THOR_BDSI_D_WORDS * 8] - gRec[TBD_D + THOR_BDSI_D_WORDS * 7] >= 50000u);
    }
    // every single failure: a refused bring-up store, each bring-up poll timing out
    unsigned cases = 0;
    for (unsigned f = 0; f < THOR_BDSI_TEAR; ++f) {
        Model m;
        if (thor_bdsi_seq[f].kind == THOR_BDSI_K_ST) m.refuseStore = (int)f; else m.pollFail = (int)f;
        const int st = runPlan(m);
        CHECK(!m.bad);
        CHECK(st == -30 - (int)f);
        CHECK((gRec[TBD_FLAGS] & THOR_BDSI_F_EARLY) && gRec[TBD_FAIL_STEP] == f);
        CHECK(allTornDown(m));
        CHECK(gRec[TBD_D] == 0u);                                          // no DCS without the full bring-up
        CHECK(gRec[TBD_I + THOR_BDSI_I_WORDS] != 0u);                      // INTF_2 still sampled after
        uint32_t v[TBDV_WORDS];
        thor_bdsi_verdict(gRec, v);
        CHECK(v[TBDV_PASS] == 0u);
        if (f < THOR_BDSI_LOCK_POLL) CHECK(v[TBDV_LOCK] == 0u);
        // teardown stored only what went up: every teardown store's needs was stored
        ++cases;
    }
    for (unsigned p = 0; p < THOR_BDSI_NPKT; ++p)
        for (int kind = 0; kind < 3; ++kind) {
            Model m;
            if (kind == 2) m.pktPhyErr = (int)p; else if (kind) m.pktErr = (int)p; else m.pktFail = (int)p;
            const int st = runPlan(m);
            CHECK(!m.bad && st == -200 - (int)p && allTornDown(m));
            uint32_t v[TBDV_WORDS];
            thor_bdsi_verdict(gRec, v);
            CHECK(v[TBDV_PASS] == 0u && v[TBDV_DCS] == 0u && v[TBDV_LOCK] == 1u && v[TBDV_OFF] == 1u);
            for (unsigned q = p + 1u; q < THOR_BDSI_NPKT; ++q) CHECK(gRec[TBD_D + THOR_BDSI_D_WORDS * q] == 0u);   // stop at the first failure
            ++cases;
        }
    // preconditions: DSI0 already on, or PHY on, or RCG already on DSI1: nothing stored
    for (int pre = 0; pre < 4; ++pre) {
        Model m;
        if (pre == 0) m.reg[{THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL}] = 0x1f5u;
        if (pre == 1) m.reg[{THOR_BDSI_W_PHY, 0x024u}] = 0x7fu;
        if (pre == 2) m.reg[{THOR_BDSI_W_CC, 0x0acu}] = 0x300u;
        if (pre == 3) m.reg[{THOR_BDSI_W_DSI, THOR_BDSI_D_INTR}] = 0x3u;
        const size_t before = m.stores.size();
        CHECK(runPlan(m) == -20 && m.stores.size() == before && (gRec[TBD_FLAGS] & THOR_BDSI_F_PRE));
        ++cases;
    }
    printf("plan: good run passes; %u failure cases tear down exactly what went up, no store outside the guard\n", cases);
}

// ---- verdict ----
static void test_verdict() {
    struct {const char *name; void (*set)(Model &); unsigned field, want;} cases[] = {
        {"0A sleep-out set before 11", [](Model &m) {m.pmBefore = 0x18;}, TBDV_PM, 0},
        {"0A sleep-out not set after 11", [](Model &m) {m.pmAfter = 0x08;}, TBDV_PM, 0},
        {"0A display-on set (29 never sent)", [](Model &m) {m.pmAfter = 0x1c;}, TBDV_PM, 0},
        {"INTF_2 stopped", [](Model &m) {m.intfStops = true;}, TBDV_INTF, 0},
        {"INTF_2 unread", [](Model &m) {m.intfUnread = true;}, TBDV_INTF, 2},
        {"touch not running", [](Model &m) {m.touchState = 3;}, TBDV_TOUCH, 2},
        {"touch stopped", [](Model &m) {m.touchStops = true;}, TBDV_TOUCH, 0},
        {"touch failed frames", [](Model &m) {m.touchFails = true;}, TBDV_TOUCH, 0},
        {"read response not a 1-byte DCS read (0x02 ack/error report)", [](Model &m) {m.readDi = 0x02u;}, TBDV_DCS, 0},
    };
    for (auto &c : cases) {
        Model m; c.set(m);
        runPlan(m);
        uint32_t v[TBDV_WORDS];
        thor_bdsi_verdict(gRec, v);
        if (v[c.field] != c.want || v[TBDV_PASS]) printf("  verdict %s: field %u = %u, pass %u\n", c.name, c.field, v[c.field], v[TBDV_PASS]);
        CHECK(v[c.field] == c.want && v[TBDV_PASS] == 0u);
    }
    {
        Model m; m.intfStops = true; runPlan(m);
        CHECK(gRec[TBD_FLAGS] & THOR_BDSI_F_INTF2_STOP);
    }
    printf("verdict: %zu broken records fail, the good one passes\n", sizeof cases / sizeof cases[0]);
}

// ---- rows ----
struct Emit {std::vector<std::string> rows; size_t widest = 0;};
static void emitRow(void *c, const char *row, unsigned) {Emit *e = (Emit *)c; e->rows.push_back(row); e->widest = std::max(e->widest, strlen(row));}
static void test_rows(const char *emitPath) {
    Model m; m.intfStops = true; runPlan(m);
    Emit e;
    thor_bdsi_rows(gRec, emitRow, &e);
    CHECK(e.rows.size() == 2u + THOR_BDSI_NGRP + THOR_BDSI_NPKT + 1u + 2u + 2u + 1u);
    bool stopped = false, v = false, p = false;
    for (auto &r : e.rows) {
        CHECK(r.rfind("[thor bdisp] B3 ", 0) == 0);
        if (r.find("STOPPED") != std::string::npos) stopped = true;
        if (r.rfind("[thor bdisp] B3 V ", 0) == 0) v = true;
        if (r.find(" P 0a=08>98>08 sleepout=0>1>0 dispon=0>0>0 no29") != std::string::npos) p = true;
    }
    CHECK(stopped && v && p);
    // worst case: every word at its maximum
    static uint32_t big[THOR_BDSI_WORDS];
    for (unsigned i = 0; i < THOR_BDSI_WORDS; ++i) big[i] = 0xffffffffu;
    big[TBD_STATE] = (uint32_t)-2147483647;
    Emit w;
    gRowWant = 0;
    thor_bdsi_rows(big, emitRow, &w);
    CHECK(w.widest + 1 <= 240 && gRowWant + 1 <= 240);
    static uint32_t z[THOR_BDSI_WORDS];
    Emit off;
    thor_bdsi_rows(z, emitRow, &off);
    CHECK(off.rows.empty());
    // BootLog.c: the include and one call after the B2 rows
    std::ifstream f(gRoot + "/package/BootLog.c");
    std::stringstream ss; ss << f.rdbuf();
    const std::string b = ss.str();
    const size_t inc = b.find("#include \"ThorBdsi.h\""), call = b.find("thor_bdsi_rows(thor_bdsi_rec, thor_bdisp_put, &c);"),
                 b2 = b.find("thor_bpwr_rows(native_thor_bpwr, thor_bdisp_put, &c);");
    CHECK(inc != std::string::npos && b.find("#define THOR_BDSI_SN BL_SN") < inc && call != std::string::npos && b2 != std::string::npos && b2 < call);
    CHECK(b.find("thor_bdsi_rows(", call + 1) == std::string::npos);
    CHECK(b.find("__atomic_load_n(&native_thor_bdsi, __ATOMIC_ACQUIRE)") < call && b.find("extern volatile uint32_t *volatile native_thor_bdsi") < call);
    CHECK(b.find("#define THOR_BDSI_CONST __attribute__((section(\"__DATA_CONST,__const\")))") != std::string::npos &&
          b.find("#define THOR_BDSI_CONST __attribute__((section(\"__DATA_CONST,__const\")))") < inc);
    if (emitPath) {FILE *o = fopen(emitPath, "w"); if (o) {for (auto &r : e.rows) fprintf(o, "%s\n", r.c_str()); fclose(o);}}
    printf("rows: %zu rows, widest %zu (worst case %zu) under 240\n", e.rows.size(), e.widest, w.widest);
}

// ---- B4c (thor-bdisp=6) ----
static std::map<uint32_t, uint32_t> loadIntf1(const std::string &path) {
    std::map<uint32_t, uint32_t> m;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.rfind("0x", 0) != 0) continue;
        std::istringstream in(line);
        std::string a, colon, w;
        in >> a >> colon;
        uint32_t base = (uint32_t)strtoul(a.c_str(), nullptr, 16), i = 0;
        while (in >> w) m[base + 4u * i++] = (uint32_t)strtoul(w.c_str(), nullptr, 16);
    }
    return m;
}
static uint32_t i1On(uint32_t off) {for (auto &r : thor_bdsi_i1_regs) if (r[0] == off) return r[1]; return 0xdeadu;}
static int b4Entry(unsigned w, uint32_t off, bool up) {   // the bring-up (or teardown) list entry storing (w, off), -1 none
    for (unsigned i = up ? 0u : THOR_BDSI4_NUP; i < (up ? THOR_BDSI4_NUP : THOR_BDSI4_N); ++i)
        if (thor_bdsi4_seq[i].kind == THOR_BDSI_K_ST && thor_bdsi4_seq[i].w == w && thor_bdsi4_seq[i].off == off) return (int)i;
    return -1;
}
static void test_b4_values(const char *b0dsi, const char *b0intf) {
    auto b0 = loadB0(b0dsi);
    auto i1 = loadIntf1(b0intf);
    CHECK(i1.size() == 192u && i1[0x0u] == 1u && i1[0x26cu] == 1u);   // fixture: intf_1 0x0-0x2fc, B0 running
    // 1. INTF_1 like B0: the bring-up INTF_1 stores are exactly every non-zero B0 intf_1 register at 0x000-0x0bc except the counters
    //    FRAME_COUNT 0x0ac / LINE_COUNT 0x0b0 and the three INTF does not name (0x08c volatile, 0x094 constant, 0x0b8: B4c never writes
    //    them), plus FRAME_LINE_COUNT_EN 0x0a8 = 3 (upstream INTF :257; B0 reads it 0). Each with B0's value, except UNDERFLOW_COLOR (red
    //    instead of 0xff). No TPG register.
    std::set<uint32_t> want, got;
    for (auto &kv : i1)
        if (kv.first <= 0x0bcu && kv.second && kv.first != 0x0acu && kv.first != 0x0b0u && kv.first != 0x08cu && kv.first != 0x094u && kv.first != 0x0b8u)
            want.insert(kv.first);
    want.insert(0x0a8u);
    CHECK(i1[0x08cu] == 0x11u && i1[0x094u] == 0x01234567u && i1[0x0b8u] == 0x10u);   // the fixture still has them; B4c skips them
    CHECK(want.size() == 13u && want.count(0x004u) && want.count(0x090u) && !want.count(0x08cu) && !want.count(0x094u) && !want.count(0x0b8u));
    unsigned nI1 = 0, nDsi = 0, nPkt = 0;
    for (unsigned i = 0; i < THOR_BDSI4_NUP; ++i) {
        const thor_bdsi_step &s = thor_bdsi4_seq[i];
        CHECK(s.needs == -1);
        if (s.kind == THOR_BDSI_K_PKT) {++nPkt; continue;}
        CHECK(thor_bdsi_addr_ok(s.w, s.off, s.value) && s.w < THOR_BDSI_W_RW && !forbiddenPhys(thor_bdsi_win_phys[s.w] + s.off));
        if (s.w == THOR_BDSI_W_I1) {
            ++nI1;
            CHECK(!got.count(s.off));
            got.insert(s.off);
            CHECK(s.off < 0x100u && s.off != 0x08cu && s.off != 0x094u && s.off != 0x0b8u);   // no TPG register (INTF :56-63), no unknown
            if (s.off == 0x0a8u) CHECK(s.value == 3u && i1[0x0a8u] == 0u);
            else if (s.off == 0x048u) CHECK(s.value == THOR_BDSI_UNDERFLOW_RED && i1[0x048u] == 0xffu);
            else {if (i1[s.off] != s.value) printf("  B0 intf_1 differs +%x: %x vs %x\n", s.off, s.value, i1[s.off]); CHECK(i1[s.off] == s.value);}
        } else {
            CHECK(s.w == THOR_BDSI_W_DSI);
            ++nDsi;
            if (s.off == THOR_BDSI_D_CTRL) CHECK(b0[{THOR_BDSI_W_DSI, s.off}] == 0x1f3u && (s.value == 0x1f3u || s.value == (0x1f3u | 0x4u)));   // B0 :7 | CMD_MODE_EN
            else CHECK(b0[{THOR_BDSI_W_DSI, s.off}] == s.value);   // VID_CFG0, timing: B0 :7-9
        }
    }
    CHECK(got == want && nI1 == 13u && nPkt == 5u);
    // In INTF :243-271 order (setup_timing_engine), TIMING_ENGINE_EN the last bring-up entry.
    const uint32_t order[] = {0x008u, 0x00cu, 0x014u, 0x03cu, 0x01cu, 0x024u, 0x048u, 0x0a8u, 0x004u, 0x090u, 0x060u, 0x064u, 0x000u};
    int prev = -1;
    for (uint32_t o : order) {const int e = b4Entry(THOR_BDSI_W_I1, o, true); CHECK(e > prev); prev = e;}
    CHECK(prev == (int)THOR_BDSI4_TE && THOR_BDSI4_TE + 1u == THOR_BDSI4_NUP && thor_bdsi4_seq[THOR_BDSI4_TE].value == 1u);
    CHECK(b4Entry(THOR_BDSI_W_I1, 0x008u, true) == (int)THOR_BDSI4_I1_FIRST);
    // 2. UNDERFLOW_COLOR: red = 0xff in bits 16..23 (C2 = R in PANEL_FORMAT's packing, INTF :232-234; unverified), the other bytes 0, not
    //    B0's 0xff; written only at INTF_1 0xae36048, never INTF_2's 0xae37048; every INTF_1 allow-listed offset is under 0x300, so no
    //    INTF_1 store reaches INTF_2.
    CHECK(THOR_BDSI_UNDERFLOW_RED == 0x00ff0000u && i1On(0x048u) == THOR_BDSI_UNDERFLOW_RED);
    CHECK(thor_bdsi_win_phys[THOR_BDSI_W_I1] + THOR_BDSI_I_UNDERFLOW == 0x0ae36048u && forbiddenPhys(0x0ae37048u));
    for (auto &r : thor_bdsi_i1_regs) CHECK(r[0] < 0x300u && thor_bdsi_win_phys[THOR_BDSI_W_I1] + r[0] < thor_bdsi_win_phys[THOR_BDSI_W_INTF2]);
    for (uint32_t off = 0; off < 0x1000u; off += 4) CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_INTF2, off, THOR_BDSI_UNDERFLOW_RED) && !thor_bdsi_addr_ok(THOR_BDSI_W_INTF2, off, 0u));
    // Upstream arithmetic from the panel mode (PANEL 60 Hz: 1080 + 28 + 4 + 36, 1240 + 16 + 4 + 8) gives the same numbers (INTF :128-166).
    const uint32_t hp = 1080 + 28 + 4 + 36, vp = 1240 + 16 + 4 + 8;
    CHECK(i1On(0x008u) == (hp << 16 | 4u) && i1On(0x00cu) == hp * vp && i1On(0x014u) == 4u * hp);
    CHECK(i1On(0x01cu) == (4u + 8u) * hp && i1On(0x024u) == (vp - 16u) * hp - 1u);
    CHECK(i1On(0x03cu) == ((hp - 28u - 1u) << 16 | (36u + 4u)) && i1On(0x064u) == i1On(0x03cu));
    // PANEL_FORMAT: 0x21 << 8 as INTF :252-256 (B0 and T34 both read 0x2100, copied as is); CONFIG bit 31 PROG_FETCH as B0 (INTF :296-305).
    CHECK(i1On(0x090u) == 0x2100u && (i1On(0x004u) >> 31) == 1u && (i1On(0x060u) & 0x10u));
    const double hz = 87338990.0 / (hp * vp);
    CHECK(hz > 59.9 && hz < 60.1 && 55000u < (uint32_t)(hz * 1000) && (uint32_t)(hz * 1000) < 65000u);
    // Teardown values: T34 (macOS handover) for INTF_1 and DSI0 video registers; every on-store has its undo, keyed to it.
    struct {unsigned w; uint32_t off, t34;} t34[] = {
        {THOR_BDSI_W_I1, 0x000u, 0u}, {THOR_BDSI_W_I1, 0x004u, 0x00800000u}, {THOR_BDSI_W_I1, 0x008u, 0u}, {THOR_BDSI_W_I1, 0x00cu, 0u},
        {THOR_BDSI_W_I1, 0x014u, 0u}, {THOR_BDSI_W_I1, 0x01cu, 0u}, {THOR_BDSI_W_I1, 0x024u, 0u}, {THOR_BDSI_W_I1, 0x03cu, 0u},
        {THOR_BDSI_W_I1, 0x048u, 0u}, {THOR_BDSI_W_I1, 0x060u, 0x110u}, {THOR_BDSI_W_I1, 0x064u, 0u},
        {THOR_BDSI_W_I1, 0x090u, 0x2100u}, {THOR_BDSI_W_I1, 0x0a8u, 0u},
        {THOR_BDSI_W_DSI, 0x010u, 0x20008000u}, {THOR_BDSI_W_DSI, 0x024u, 0u}, {THOR_BDSI_W_DSI, 0x028u, 0u}, {THOR_BDSI_W_DSI, 0x02cu, 0u},
        {THOR_BDSI_W_DSI, 0x030u, 0u}, {THOR_BDSI_W_DSI, 0x038u, 0u}};
    unsigned nt = 0;
    for (auto &h : t34) {
        ++nt;
        const int on = b4Entry(h.w, h.off, true), last = b4Entry(h.w, h.off, false);
        CHECK(on >= 0 && last >= 0 && thor_bdsi4_seq[last].value == h.t34 && thor_bdsi4_seq[last].needs == on);
        if (h.w == THOR_BDSI_W_I1) {bool off = false; for (auto &r : thor_bdsi_i1_regs) if (r[0] == h.off) off = r[2] == h.t34; CHECK(off);}
    }
    CHECK(nt == 13u + 6u);
    // 0x08c / 0x094 / 0x0b8: in no list entry (bring-up or teardown) and refused by the allow-list for every value.
    for (unsigned i = 0; i < THOR_BDSI4_N; ++i)
        CHECK(!(thor_bdsi4_seq[i].w == THOR_BDSI_W_I1 && (thor_bdsi4_seq[i].off == 0x08cu || thor_bdsi4_seq[i].off == 0x094u || thor_bdsi4_seq[i].off == 0x0b8u)));
    for (uint32_t off : {0x08cu, 0x094u, 0x0b8u})
        for (uint32_t v : {0u, 0x10u, 0x11u, 0x01234567u, 0xffffffffu}) CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_I1, off, v));
    // INTF_1 allow-list: exactly the thirteen offsets, each with its on and off value only; counters, TPG, INTF_MUX never.
    unsigned adm = 0;
    for (uint32_t off = 0; off < 0x1000u; off += 4)
        for (uint32_t v : {0u, 1u, 3u, 5u, 0x10u, 0x11u, 0x100u, 0x110u, 0xffu, 0x2100u, 0x00404040u, 0x00ff0000u, 0x00800000u, 0x80800000u, 0x01234567u,
                           0x047c0004u, 0x045f0028u, 0x0015ee6fu, 0xffffffffu}) {
            if (thor_bdsi_addr_ok(THOR_BDSI_W_I1, off, v)) {
                ++adm;
                bool listed = false;
                for (auto &r : thor_bdsi_i1_regs) if (r[0] == off && (r[1] == v || r[2] == v)) listed = true;
                CHECK(listed && off < 0x300u);
            }
        }
    CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x25cu, 0xfu) && !thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x170u, 0x160061u) &&
          !thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x048u, 0xffu) && !thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x0acu, 0x90fu) && !thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x0b0u, 0x118u));
    for (uint32_t off = 0x100u; off < 0x120u; off += 4) for (uint32_t v : {0u, 1u, 5u, 0x100u}) CHECK(!thor_bdsi_addr_ok(THOR_BDSI_W_I1, off, v));
    CHECK(thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x004u, 0x80800000u) && thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x090u, 0x2100u) && !thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x08cu, 0x11u) &&
          thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x048u, 0x00ff0000u) && !thor_bdsi_addr_ok(THOR_BDSI_W_I1, 0x048u, 0x00404040u));
    CHECK(thor_bdsi_win_phys[THOR_BDSI_W_I1] == 0x0ae36000u && thor_bdsi_win_rw(THOR_BDSI_W_I1) && thor_bdsi_win_limit[THOR_BDSI_W_I1] == 0x300u);
    // DCS: B4c sends the init (the same words as B3's f0 50 / b9 00 / 11 / 51 40 00) and 29 once in the bring-up, 28 / 10 / 0A in the
    // teardown; brightness stays 0x40 (Q6-5).
    CHECK(thor_bdsi4_pkts[0].w[0] == word(0x05, 0x29, 0, false, false) && thor_bdsi4_pkts[1].w[0] == word(0x05, 0x28, 0, false, false) &&
          thor_bdsi4_pkts[2].w[0] == word(0x05, 0x10, 0, false, false) && thor_bdsi4_pkts[3].w[0] == word(0x06, 0x0a, 0, false, true));
    for (unsigned p = 4; p < 8u; ++p)
        CHECK(thor_bdsi4_pkts[p].words == thor_bdsi_pkts[p - 2u].words && thor_bdsi4_pkts[p].w[0] == thor_bdsi_pkts[p - 2u].w[0] &&
              thor_bdsi4_pkts[p].w[1] == thor_bdsi_pkts[p - 2u].w[1] && !thor_bdsi4_pkts[p].read);
    CHECK(thor_bdsi4_pkts[7].w[1] == 0xff004051u && thor_bdsi4_pkts[1].after_us >= 50000u && thor_bdsi4_pkts[2].after_us >= 120000u);
    CHECK(THOR_BDSI_PKT_B4B == 2u);
    // 3. Order (upstream): DSI video registers, host video mode (CTRL 0x1f3), then each init packet and 29 inside CTRL 0x1f7 ... 0x1f3,
    //    11 before 51 before 29, 120 ms after 11 and 28 ms after 29 (on the CTRL restore entry), then INTF_1 setup, timing engine last.
    CHECK(thor_bdsi4_seq[THOR_BDSI4_VIDEO].w == THOR_BDSI_W_DSI && thor_bdsi4_seq[THOR_BDSI4_VIDEO].off == THOR_BDSI_D_CTRL &&
          thor_bdsi4_seq[THOR_BDSI4_VIDEO].value == 0x1f3u);
    for (unsigned i = 0; i < THOR_BDSI4_VIDEO; ++i) CHECK(thor_bdsi4_seq[i].w == THOR_BDSI_W_DSI && thor_bdsi4_seq[i].off != THOR_BDSI_D_CTRL);
    int pos[8]; for (int &x : pos) x = -1;
    for (unsigned i = 0; i < THOR_BDSI4_NUP; ++i) {
        const thor_bdsi_step &s = thor_bdsi4_seq[i];
        if (s.kind != THOR_BDSI_K_PKT) continue;
        CHECK(i > THOR_BDSI4_VIDEO && i + 1u < THOR_BDSI4_I1_FIRST && pos[s.value] < 0);
        pos[s.value] = (int)i;
        const thor_bdsi_step &b = thor_bdsi4_seq[i - 1u], &a = thor_bdsi4_seq[i + 1u];
        CHECK(b.w == THOR_BDSI_W_DSI && b.off == THOR_BDSI_D_CTRL && b.value == 0x1f7u && a.w == THOR_BDSI_W_DSI && a.off == THOR_BDSI_D_CTRL && a.value == 0x1f3u);
    }
    CHECK(pos[4] >= 0 && pos[4] < pos[5] && pos[5] < pos[6] && pos[6] < pos[7] && pos[7] < pos[0] && pos[1] < 0 && pos[2] < 0 && pos[3] < 0);
    CHECK(pos[6] == (int)THOR_BDSI4_PKT11 && pos[0] == (int)THOR_BDSI4_PKT29 && thor_bdsi4_seq[THOR_BDSI4_PKT11 + 1u].us >= 120000u &&
          thor_bdsi4_seq[THOR_BDSI4_PKT29 + 1u].us >= 28000u);
    for (unsigned i = THOR_BDSI4_I1_FIRST; i < THOR_BDSI4_NUP; ++i) CHECK(thor_bdsi4_seq[i].w == THOR_BDSI_W_I1);
    // Status masks: only upstream error bits; the lit B0 values are not errors.
    CHECK((0x00001010u & THOR_BDSI_FIFO_ERR_MASK) == 0u && (0x11111010u & THOR_BDSI_FIFO_ERR_MASK) == 0u && (0x88888u & THOR_BDSI_PHY_ERR_MASK) == 0u);
    CHECK((THOR_BDSI_FIFO_ERR_MASK & 0x8u) && (THOR_BDSI_FIFO_ERR_MASK & 0x80u) && (THOR_BDSI_FIFO_ERR_MASK & 0x80000000u) && !(THOR_BDSI_FIFO_ERR_MASK & 0x10u));
    printf("b4c values: %u INTF_1 (= B0 0x000-0x0bc non-zero minus counters and 0x08c/0x094/0x0b8, UNDERFLOW red) + %u DSI0 stores, %u packets; INTF_1 %.3f Hz; %u allow-list admits\n",
           nI1, nDsi, nPkt, hz, adm);
}
static void test_b4_guard() {
    // set up: B3 bring-up all done, packets 0..1 taken
    thor_bdsi_gs base = {};
    for (unsigned i = 0; i < THOR_BDSI_TEAR; ++i) if (thor_bdsi_seq[i].kind == THOR_BDSI_K_ST) CHECK(thor_bdsi_admit(&base, i, thor_bdsi_seq[i].w, thor_bdsi_seq[i].off, thor_bdsi_seq[i].value, 6));
    auto take = [](thor_bdsi_gs &g, unsigned step, unsigned w, uint32_t off, uint32_t v, unsigned mode) {return thor_bdsi_admit(&g, step, w, off, v, mode) != 0;};
    const thor_bdsi_step &e0 = thor_bdsi4_seq[0];
    {thor_bdsi_gs g = base; CHECK(!take(g, THOR_BDSI4_STEP, e0.w, e0.off, e0.value, 6));}          // before packets 0..1
    thor_bdsi_gs g3 = base;
    for (unsigned p = 0; p < THOR_BDSI_PKT_B4B; ++p)
        for (unsigned i = 0; i < thor_bdsi_pkt_stores(p); ++i) {uint32_t o = 0, v = 0; thor_bdsi_pkt_store(p, i, &o, &v); CHECK(take(g3, THOR_BDSI_DCS_STEP, THOR_BDSI_W_DSI, o, v, 6));}
    {uint32_t o = 0, v = 0; thor_bdsi_pkt_store(2, 0, &o, &v); thor_bdsi_gs g = g3; CHECK(!take(g, THOR_BDSI_DCS_STEP, THOR_BDSI_W_DSI, o, v, 6));}   // no B3 F0 50 in mode 6
    for (unsigned m : {3u, 4u, 5u}) {
        {thor_bdsi_gs g = g3; CHECK(!take(g, THOR_BDSI4_STEP, e0.w, e0.off, e0.value, m));}
        {thor_bdsi_gs g = g3; CHECK(!thor_bdsi4_take(&g.g4, g.next, g.done, g.pkt, g.idx, THOR_BDSI4_STEP, e0.w, e0.off, e0.value, m));}   // the B4c guard itself: mode 6 only
    }
    {thor_bdsi_gs g = g3; CHECK(!take(g, THOR_BDSI4_STEP + 1u, thor_bdsi4_seq[1].w, thor_bdsi4_seq[1].off, thor_bdsi4_seq[1].value, 6));}   // skip ahead
    {thor_bdsi_gs g = g3; CHECK(!take(g, THOR_BDSI4_STEP, e0.w, e0.off, e0.value ^ 1u, 6));}       // wrong value
    {thor_bdsi_gs g = g3; CHECK(!take(g, 0x500u, e0.w, e0.off, e0.value, 6));}                     // not a B4c step, not a B3 entry
    {thor_bdsi_gs g = g3; CHECK(!take(g, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, THOR_BDSI4_CTRL_VIDCMD, 6));}   // hold read before lit
    // the I1 window outside mode 6 (3, retired 5), and the INTF_2 window never (whatever the step, whatever the mode)
    for (unsigned m : {3u, 5u}) {thor_bdsi_gs g = g3; const thor_bdsi_step &f = thor_bdsi4_seq[THOR_BDSI4_I1_FIRST]; CHECK(!take(g, THOR_BDSI4_STEP + THOR_BDSI4_I1_FIRST, THOR_BDSI_W_I1, f.off, f.value, m));}
    for (unsigned m : {3u, 5u, 6u})
        for (unsigned i = 0; i < THOR_BDSI4_N; ++i) {thor_bdsi_gs g = g3; CHECK(!take(g, THOR_BDSI4_STEP + i, THOR_BDSI_W_INTF2, thor_bdsi4_seq[i].off, thor_bdsi4_seq[i].value, m));}
    // the full bring-up in order, then hold reads (at most 3), B3 teardown refused while B4c is open
    thor_bdsi_gs g = g3;
    unsigned stores = 0;
    for (unsigned i = 0; i < THOR_BDSI4_NUP; ++i) {
        const thor_bdsi_step &s = thor_bdsi4_seq[i];
        if (s.kind == THOR_BDSI_K_PKT) {
            const thor_bdsi_pkt *pk = &thor_bdsi4_pkts[s.value];
            for (unsigned j = 0; j < thor_bdsi_pkt_stores_x(pk); ++j) {uint32_t o = 0, v = 0; thor_bdsi_pkt_store_x(pk, j, &o, &v); CHECK(take(g, THOR_BDSI4_STEP + i, THOR_BDSI_W_DSI, o, v, 6)); ++stores;}
        } else {
            {thor_bdsi_gs x = g; CHECK(!take(x, THOR_BDSI4_STEP + i, s.w, s.off, s.value ^ 0x100u, 6));}   // the value is part of the entry
            CHECK(take(g, THOR_BDSI4_STEP + i, s.w, s.off, s.value, 6)); ++stores;
        }
        CHECK(!take(g, THOR_BDSI4_STEP + i, s.w, s.off, s.value, 6) || s.kind == THOR_BDSI_K_PKT);   // no repeat
    }
    {thor_bdsi_gs x = g; const thor_bdsi_step &t = thor_bdsi_seq[THOR_BDSI_TEAR]; CHECK(!take(x, THOR_BDSI_TEAR, t.w, t.off, t.value, 6));}   // B3 CTRL 0 under the lit panel
    const thor_bdsi_pkt *rd = &thor_bdsi4_pkts[THOR_BDSI4_PKT_RD];
    for (unsigned h = 0; h < 4u; ++h) {
        thor_bdsi_gs x = g;
        bool ok = take(x, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, THOR_BDSI4_CTRL_VIDCMD, 6);
        for (unsigned j = 0; ok && j < thor_bdsi_pkt_stores_x(rd); ++j) {uint32_t o = 0, v = 0; thor_bdsi_pkt_store_x(rd, j, &o, &v); ok = take(x, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, o, v, 6);}
        ok = ok && take(x, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, THOR_BDSI4_CTRL_VID, 6);
        CHECK(ok == (h < 3u));
        {thor_bdsi_gs y = g; CHECK(!take(y, THOR_BDSI4_HOLD_STEP, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, 0x1f5u, 6));}   // CTRL only 0x1f7 / 0x1f3
        g = x;
        if (!ok) break;
    }
    // teardown: each due entry in order; B3 teardown after B4c's teardown
    for (unsigned i = THOR_BDSI4_NUP; i < THOR_BDSI4_N; ++i) {
        const thor_bdsi_step &s = thor_bdsi4_seq[i];
        if (s.kind == THOR_BDSI_K_PKT) {
            const thor_bdsi_pkt *pk = &thor_bdsi4_pkts[s.value];
            for (unsigned j = 0; j < thor_bdsi_pkt_stores_x(pk); ++j) {uint32_t o = 0, v = 0; thor_bdsi_pkt_store_x(pk, j, &o, &v); CHECK(take(g, THOR_BDSI4_STEP + i, THOR_BDSI_W_DSI, o, v, 6));}
        } else CHECK(take(g, THOR_BDSI4_STEP + i, s.w, s.off, s.value, 6));
        CHECK(!take(g, THOR_BDSI4_STEP, e0.w, e0.off, e0.value, 6));        // never back to the bring-up
    }
    {const thor_bdsi_step &t = thor_bdsi_seq[THOR_BDSI_TEAR]; CHECK(take(g, THOR_BDSI_TEAR, t.w, t.off, t.value, 6));}
    {thor_bdsi_gs x = g; CHECK(!take(x, THOR_BDSI4_STEP + THOR_BDSI4_N - 1u, thor_bdsi4_seq[THOR_BDSI4_N - 1u].w, thor_bdsi4_seq[THOR_BDSI4_N - 1u].off, 0u, 6));}  // closed for good
    // B4c never started (0A precondition failed): only 10 and the read are due, then B3's teardown.
    {
        thor_bdsi_gs x = g3;
        const thor_bdsi_step &t = thor_bdsi4_seq[THOR_BDSI4_NUP];
        CHECK(!take(x, THOR_BDSI4_STEP + THOR_BDSI4_NUP, t.w, t.off, t.value, 6));    // CTRL 0x1f7 needs the video mode entry
        unsigned i10 = 0;
        for (unsigned i = THOR_BDSI4_NUP; i < THOR_BDSI4_N; ++i) if (thor_bdsi4_seq[i].needs == -2 && !i10) i10 = i;
        const thor_bdsi_pkt *p10 = &thor_bdsi4_pkts[thor_bdsi4_seq[i10].value];
        CHECK(p10->w[0] == 0x80050010u);
        for (unsigned j = 0; j < thor_bdsi_pkt_stores_x(p10); ++j) {uint32_t o = 0, v = 0; thor_bdsi_pkt_store_x(p10, j, &o, &v); CHECK(take(x, THOR_BDSI4_STEP + i10, THOR_BDSI_W_DSI, o, v, 6));}
        const thor_bdsi_step &b = thor_bdsi_seq[THOR_BDSI_TEAR];
        CHECK(take(x, THOR_BDSI_TEAR, b.w, b.off, b.value, 6));
    }
    printf("b4c guard: %u bring-up stores in order, 3 hold reads, teardown in order, B3 teardown only after B4c's; modes 3/4/5 and INTF_2 refused\n", stores);
}
static bool b4Restored(const Model &m) {
    auto v = [&](unsigned w, uint32_t off, uint32_t dflt) {auto it = m.reg.find({w, off}); return it == m.reg.end() ? dflt : it->second;};
    for (auto &r : thor_bdsi_i1_regs) if (v(THOR_BDSI_W_I1, r[0], r[2]) != r[2]) return false;
    return v(THOR_BDSI_W_DSI, 0x010u, 0x20008000u) == 0x20008000u && v(THOR_BDSI_W_DSI, 0x024u, 0u) == 0u && v(THOR_BDSI_W_DSI, 0x02cu, 0u) == 0u &&
           v(THOR_BDSI_W_DSI, 0x038u, 0u) == 0u && v(THOR_BDSI_W_DSI, 0x030u, 0u) == 0u && v(THOR_BDSI_W_DSI, 0x028u, 0u) == 0u;
}
static bool anyI1(const Model &m) {for (auto &s : m.stores) if (s.first == THOR_BDSI_W_I1) return true; return false;}
// Index in m.log of the first store of (step, w, off, value) (value ~0: any), -1 none.
static int logAt(const Model &m, uint32_t step, unsigned w, uint32_t off, uint32_t value) {
    for (size_t i = 0; i < m.log.size(); ++i)
        if (m.log[i][0] == step && m.log[i][1] == w && m.log[i][2] == off && (value == ~0u || m.log[i][3] == value)) return (int)i;
    return -1;
}
static void test_b4_plan() {
    unsigned cases = 0;
    uint32_t litMs = 0;
    for (unsigned litPm : {0x9cu, 0x98u}) {   // 0x98: what T38/T39 read after 29; the hold must not stop on it
        Model m; m.mode = 6; m.litPm = litPm;
        const int st = runPlan(m);
        uint32_t v[TB4V_WORDS];
        thor_bdsi4_verdict(gRec, v);
        if (!v[TB4V_PASS]) printf("  b4c good (0A %x): st %d b4 %d fl %x dcs %u pm %u hz1 %u i2 %u err %u touch %u off %u lit %u ref %u bad %d\n", litPm, st,
                                  (int)gRec[TB4_STATE], gRec[TB4_FLAGS], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], gRec[TBD_REF], m.bad);
        CHECK(st == 5 && !m.bad && gRec[TBD_REF] == 0 && gRec[TB4_STATE] == 4u && v[TB4V_PASS] == 1u && v[TB4V_PM] == (litPm == 0x9cu ? 1u : 0u) &&
              gRec[TB4_PRE_WHY] == 0u);
        CHECK(allTornDown(m) && b4Restored(m) && !(gRec[TB4_FLAGS] & THOR_BDSI4_F_BAD) && (gRec[TB4_FLAGS] & THOR_BDSI4_F_HOLD));
        // lit time: under the cap, the hold >= 30 s; samples at 1 s, 10 s, 29 s after the timing engine; all logged 0A
        CHECK(gRec[TB4_LIT_US] >= 30000000u && gRec[TB4_LIT_US] <= THOR_BDSI4_LIT_CAP_US && gRec[TB4_HOLDS] == 3u);
        litMs = gRec[TB4_LIT_MS];
        const uint32_t on = gRec[TB4_R];
        for (unsigned h = 0; h < 3u; ++h) {
            const uint32_t *x = gRec + TB4_H + THOR_BDSI4_H_WORDS * h;
            CHECK(x[TB4H_T] - on >= thor_bdsi4_sample_at_us[h] && x[TB4H_T] - on < thor_bdsi4_sample_at_us[h] + 300000u && x[TB4H_WHY] == 0u);
            CHECK(((gRec[TB4_D + THOR_BDSI_D_WORDS * (4u + h) + THOR_BDSI_DR_RDBK] >> 16) & 0xffu) == litPm);
            CHECK(gRec[thor_bdsi_touch_at(2u + h)] != 0u);
        }
        // the B3 verdict in mode 6 (packets 0..1) still passes; no B3 init / 28 / 10 sent, B4c's 10 sent
        uint32_t w3[TBDV_WORDS]; thor_bdsi_verdict(gRec, w3);
        CHECK(w3[TBDV_PASS] == 1u && gRec[TBD_D + THOR_BDSI_D_WORDS * 2u] == 0u && gRec[TBD_D + THOR_BDSI_D_WORDS * 7u] == 0u && m.slept);
        // Enable order on the device (model time): video mode on, then 11 (120 ms), 51, 29 (28 ms) inside CTRL 0x1f7 / 0x1f3, then the INTF_1
        // setup (no TPG register, UNDERFLOW_COLOR red), the timing engine last; nothing on INTF_2, nothing on 0x08c / 0x094 / 0x0b8.
        const int video = logAt(m, THOR_BDSI4_STEP + THOR_BDSI4_VIDEO, THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, 0x1f3u),
                  p11 = logAt(m, THOR_BDSI4_STEP + THOR_BDSI4_PKT11, THOR_BDSI_W_DSI, THOR_BDSI_D_TPG_FIFO, 0x80050011u),
                  p29 = logAt(m, THOR_BDSI4_STEP + THOR_BDSI4_PKT29, THOR_BDSI_W_DSI, THOR_BDSI_D_TPG_FIFO, 0x80050029u),
                  i1a = logAt(m, THOR_BDSI4_STEP + THOR_BDSI4_I1_FIRST, THOR_BDSI_W_I1, 0x008u, ~0u),
                  ufl = logAt(m, THOR_BDSI4_STEP + THOR_BDSI4_I1_FIRST + 6u, THOR_BDSI_W_I1, THOR_BDSI_I_UNDERFLOW, THOR_BDSI_UNDERFLOW_RED),
                  te = logAt(m, THOR_BDSI4_STEP + THOR_BDSI4_TE, THOR_BDSI_W_I1, THOR_BDSI_I_TE, 1u);
        CHECK(video >= 0 && video < p11 && p11 < p29 && p29 < i1a && i1a < ufl && ufl < te && te >= 0);
        CHECK(m.log[(size_t)i1a][4] - m.log[(size_t)p29][4] >= 28000u && m.log[(size_t)p29][4] - m.log[(size_t)p11][4] >= 120000u);
        for (auto &e : m.log) {
            CHECK(e[1] != THOR_BDSI_W_INTF2 && !(e[1] == THOR_BDSI_W_I1 && e[2] >= 0x100u && e[2] < 0x120u));
            CHECK(!(e[1] == THOR_BDSI_W_I1 && (e[2] == 0x08cu || e[2] == 0x094u || e[2] == 0x0b8u)));
            if (e[1] == THOR_BDSI_W_I1 && e[2] == THOR_BDSI_I_UNDERFLOW) CHECK(e[3] == THOR_BDSI_UNDERFLOW_RED || e[3] == 0u);
        }
        // the panel's every packet in video mode went out with CTRL 0x1f7 (command engine open) and the CTRL went back to 0x1f3 after
        for (size_t i = 0; i < m.log.size(); ++i)
            if (m.log[i][1] == THOR_BDSI_W_DSI && m.log[i][2] == THOR_BDSI_D_TRIG_DMA && (int)i > video && (int)i < te) {
                int c = -1; for (size_t j = 0; j < i; ++j) if (m.log[j][1] == THOR_BDSI_W_DSI && m.log[j][2] == THOR_BDSI_D_CTRL) c = (int)j;
                CHECK(c >= 0 && m.log[(size_t)c][3] == 0x1f7u);
            }
        ++cases;
    }
    // every single B4c entry refused: teardown of what went up, B3 teardown after, verdict fails
    for (unsigned f = 0; f < THOR_BDSI4_N; ++f) {
        Model m; m.mode = 6; m.refuse4 = (int)f;
        runPlan(m);
        uint32_t v[TB4V_WORDS];
        thor_bdsi4_verdict(gRec, v);
        CHECK(!m.outside && v[TB4V_PASS] == 0u);
        CHECK(gRec[TBD_I + THOR_BDSI_I_WORDS] != 0u);
        if (f < THOR_BDSI4_NUP) {
            CHECK(!m.bad && allTornDown(m));
            CHECK(gRec[TB4_FAIL] == f && (int32_t)gRec[TB4_STATE] == -100 - (int)f && b4Restored(m) && m.slept);
            if (f <= THOR_BDSI4_PKT29) CHECK(!anyI1(m));                 // INTF_1 untouched when the panel init did not complete
        } else {
            // A refused teardown entry stays due: the strictly ordered guard refuses every later B4c entry (never skips one), the
            // first refusal is recorded, and B3's teardown runs once B4c is past its first teardown entry (thor_bdsi4_closed).
            CHECK(gRec[TB4_TFAIL] == f + 1u && !(gRec[TB4_FLAGS] & THOR_BDSI4_F_OFF));
            if (f > THOR_BDSI4_NUP) CHECK(allTornDown(m));
        }
        ++cases;
    }
    // Hold samples: real errors (3 INTF_2 stopped, 8 INTF_2 at half rate, 5 DLN0_PHY_ERR bit, 6 ACK_ERR, 7 touch failed) stop the hold at once and tear down;
    // the rest (1 FIFO underflow, 2 INTF_1 at 30 Hz, 4 0A 0x98) are logged, the hold runs its full 30 s, the verdict field still fails.
    for (int kind = 1; kind <= 8; ++kind)
        for (int h = 0; h < 3; ++h) {
            Model m; m.mode = 6; m.sampleBad = h; m.badKind = kind;
            runPlan(m);
            uint32_t v[TB4V_WORDS];
            thor_bdsi4_verdict(gRec, v);
            const bool real = kind == 3 || kind == 5 || kind == 6 || kind == 7 || kind == 8;
            const bool bad = (gRec[TB4_FLAGS] & THOR_BDSI4_F_BAD) != 0;
            const uint32_t why = gRec[TB4_H + THOR_BDSI4_H_WORDS * (unsigned)h + TB4H_WHY];
            if (bad != real) printf("  b4c sample kind %d at H%d: flags %x pass %u holds %u why %x\n", kind, h, gRec[TB4_FLAGS], v[TB4V_PASS], gRec[TB4_HOLDS], why);
            CHECK(!m.bad && bad == real && allTornDown(m) && b4Restored(m));
            if (real) {
                CHECK(gRec[TB4_HOLDS] == (uint32_t)h + 1u && gRec[TB4_LIT_US] < thor_bdsi4_sample_at_us[h] + 2000000u && v[TB4V_PASS] == 0u);
                CHECK(why == (kind == 3 || kind == 8 ? THOR_BDSI4_WHY_INTF2 : kind == 5 ? THOR_BDSI4_WHY_PHY : kind == 6 ? THOR_BDSI4_WHY_ACK : THOR_BDSI4_WHY_TOUCH));
                CHECK((int32_t)gRec[TB4_STATE] == -3);
            } else {
                CHECK(gRec[TB4_HOLDS] == 3u && gRec[TB4_LIT_US] >= 30000000u && gRec[TB4_STATE] == 4u && why == 0u);
                CHECK(kind == 4 ? v[TB4V_PASS] == 1u : v[TB4V_PASS] == 0u);   // pm is informational
            }
            const unsigned field = kind == 1 || kind == 5 || kind == 6 ? TB4V_ERR : kind == 2 ? TB4V_HZ1 : kind == 3 || kind == 8 ? TB4V_INTF2 :
                                   kind == 7 ? TB4V_TOUCH : TB4V_PM;
            CHECK(v[field] == 0u);
            ++cases;
        }
    // B3's precondition for B4c: 0A before 11 with sleep-out or display-on set: no INTF_1 store, 10 still sent
    for (unsigned pm : {0x18u, 0x0cu}) {
        Model m; m.mode = 6; m.pmBefore = pm;
        runPlan(m);
        CHECK(!anyI1(m) && !m.bad && allTornDown(m) && (int32_t)gRec[TB4_STATE] == -1 && m.slept);
        uint32_t v[TB4V_WORDS]; thor_bdsi4_verdict(gRec, v); CHECK(v[TB4V_PASS] == 0u);
        ++cases;
    }
    // INTF_1 not as macOS hands it over: B4c does not start, no INTF_1 store, and why= names exactly the conditions that failed.
    struct {const char *what; uint32_t why; void (*set)(Model &);} pres[] = {
        {"TE on and running", THOR_BDSI4_PRE_TE | THOR_BDSI4_PRE_RUN, [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0u}] = 1u;}},
        {"TE on, not yet running", THOR_BDSI4_PRE_TE, [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0u}] = 1u; m.i1Status = 0;}},
        {"running with TE 0", THOR_BDSI4_PRE_RUN, [](Model &m) {m.i1Status = 1;}},
        {"TPG on", THOR_BDSI4_PRE_TPG, [](Model &m) {m.reg[{THOR_BDSI_W_I1, THOR_BDSI_I_TPG_EN}] = 1u;}},
        {"CONFIG2 0x10", THOR_BDSI4_PRE_CFG2, [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0x060u}] = 0x10u;}},
        {"CONFIG 0x80800000", THOR_BDSI4_PRE_CFG, [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0x004u}] = 0x80800000u;}},
        {"PANEL_FORMAT 0x213f", THOR_BDSI4_PRE_FMT, [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0x090u}] = 0x213fu;}},
        {"INTF_2 unsampled", THOR_BDSI4_PRE_INTF2, [](Model &m) {m.intfUnread = true;}},
        {"MDP clock off", THOR_BDSI4_PRE_MDPCLK, [](Model &m) {m.mdpOff = true;}},
        {"MDP clock off, INTF_2 unsampled", THOR_BDSI4_PRE_MDPCLK | THOR_BDSI4_PRE_INTF2, [](Model &m) {m.mdpOff = true; m.intfUnread = true;}},
        {"CONFIG2 + CONFIG + PANEL_FORMAT", THOR_BDSI4_PRE_CFG2 | THOR_BDSI4_PRE_CFG | THOR_BDSI4_PRE_FMT,
         [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0x060u}] = 0u; m.reg[{THOR_BDSI_W_I1, 0x004u}] = 0u; m.reg[{THOR_BDSI_W_I1, 0x090u}] = 0u;}},
        {"all INTF_1 conditions", THOR_BDSI4_PRE_TE | THOR_BDSI4_PRE_RUN | THOR_BDSI4_PRE_TPG | THOR_BDSI4_PRE_CFG2 | THOR_BDSI4_PRE_CFG | THOR_BDSI4_PRE_FMT,
         [](Model &m) {m.reg[{THOR_BDSI_W_I1, 0u}] = 1u; m.reg[{THOR_BDSI_W_I1, THOR_BDSI_I_TPG_EN}] = 1u; m.reg[{THOR_BDSI_W_I1, 0x060u}] = 0u;
                       m.reg[{THOR_BDSI_W_I1, 0x004u}] = 0u; m.reg[{THOR_BDSI_W_I1, 0x090u}] = 0u;}},
    };
    // the eight bits are distinct single bits
    {const uint32_t bits[] = {THOR_BDSI4_PRE_INTF2, THOR_BDSI4_PRE_MDPCLK, THOR_BDSI4_PRE_TE, THOR_BDSI4_PRE_RUN, THOR_BDSI4_PRE_TPG,
                              THOR_BDSI4_PRE_CFG2, THOR_BDSI4_PRE_CFG, THOR_BDSI4_PRE_FMT};
     uint32_t all = 0; for (uint32_t b : bits) {CHECK(b && !(b & (b - 1u)) && !(all & b)); all |= b;} CHECK(all == 0xffu);}
    for (auto &c : pres) {
        Model m; m.mode = 6; c.set(m);
        runPlan(m);
        if (gRec[TB4_PRE_WHY] != c.why) printf("  b4c pre %s: why %x, want %x\n", c.what, gRec[TB4_PRE_WHY], c.why);
        CHECK(!anyI1(m) && !m.bad && allTornDown(m) && (gRec[TB4_FLAGS] & THOR_BDSI4_F_PRE) && m.slept && gRec[TB4_PRE_WHY] == c.why &&
              (int32_t)gRec[TB4_STATE] == -2);
        Emit e; thor_bdsi_rows(gRec, emitRow, &e);
        char want[32]; snprintf(want, sizeof want, " why=%x", c.why);
        bool row = false; for (auto &r : e.rows) if (r.rfind("[thor bdisp] B4c S ", 0) == 0 && r.size() >= strlen(want) && r.compare(r.size() - strlen(want), strlen(want), want) == 0) row = true;
        CHECK(row);
        ++cases;
    }
    // 0x08c (volatile: T40 read 0x10 and 0x00), 0x094 and 0x0b8 are not preconditions: whatever they read, B4c lights and passes, why 0,
    // and none of them is read by the precondition or written by anything.
    for (int odd = 0; odd < 5; ++odd) {
        Model m; m.mode = 6;
        if (odd == 0) m.reg[{THOR_BDSI_W_I1, 0x08cu}] = 0x11u;
        if (odd == 1) m.reg[{THOR_BDSI_W_I1, 0x08cu}] = 0x00u;
        if (odd == 2) m.i1Volatile = true;
        if (odd == 3) m.reg[{THOR_BDSI_W_I1, 0x094u}] = 0u;
        if (odd == 4) m.reg[{THOR_BDSI_W_I1, 0x0b8u}] = 0u;
        const int st = runPlan(m);
        uint32_t v[TB4V_WORDS]; thor_bdsi4_verdict(gRec, v);
        CHECK(st == 5 && !m.bad && gRec[TB4_PRE_WHY] == 0u && !(gRec[TB4_FLAGS] & THOR_BDSI4_F_PRE) && gRec[TB4_STATE] == 4u && v[TB4V_PASS] == 1u);
        if (odd == 2) CHECK(m.i1VolReads == 0u);
        for (auto &x : m.log) CHECK(!(x[1] == THOR_BDSI_W_I1 && (x[2] == 0x08cu || x[2] == 0x094u || x[2] == 0x0b8u)));
        ++cases;
    }
    // mode 3 never touches INTF_1 and still sends its init, 28 / 10; modes 4 / 5 (B4 / B4b, retired) store nothing at all
    {Model m; runPlan(m); CHECK(!anyI1(m) && gRec[TB4_STATE] == 0u && gRec[TBD_D + THOR_BDSI_D_WORDS * 8u] != 0u);}
    for (unsigned rm : {4u, 5u}) {Model m; m.mode = rm; runPlan(m); CHECK(m.stores.empty() && gRec[TB4_STATE] == 0u);}
    printf("b4c plan: good run passes (lit %u ms, also with 0A 0x98); %u cases tear down, INTF_1 / DSI0 video back to T34\n", litMs, cases);
}

// ---- B5 (mode 7) on the real header: thor_bdsi5_begin (buffer result + read-only precheck), thor_bdsi5_plan, every store through the
// real guard thor_bdsi5_admit and then a fallible sink. The buffer itself (fill / clean / uncached verify / seal) is ThorBmem.h's
// thor_bmem_b5_run, tested in ThorBmemTests.cpp; here the plan only ever sees its sealed pa. ----
namespace b5 {
constexpr unsigned D = THOR_BDSI_W_DMA0, C = THOR_BDSI_W_CTL1, L = THOR_BDSI_W_LM2, I = THOR_BDSI_W_I1;
constexpr unsigned P = THOR_BDSI_W_PP2, M = THOR_BDSI_W_TOP;
constexpr uint64_t PA = 0xa8000000ull;   // T43's device-proven reservation (any validated pa works; never a literal in the kernel)
struct Res {int begin = 0, st = 0; uint32_t why = 0, flags = 0, step = 0, holds = 0, terr = 0, lit = 0;
            bool pass() const {return st == 5 && (flags & THOR_BDSI5_F_PASS);}};
static Model fixture() {
    Model m; m.mode = 7; m.litPm = 0x98;
    m.reg[{C, 0x14}] = 0xf0000000; m.reg[{I, 0x25c}] = 0xf000f; m.reg[{D, 0x38}] = 0x80000000;   // T34
    m.reg[{M, 0x14}] = 0x100; m.reg[{I, 0x180}] = 0x1000000;                                     // T34 top :30, intf_1 :554
    // Synthetic only: T34 does not cover these offsets. The fixture names their idle reads explicitly; unnamed they read ~0.
    for (unsigned off : {0x100, 0x104, 0x108, 0x110, 0x114, 0x118, 0x120, 0x124, 0x128, 0x138, 0x170}) m.reg[{D, off}] = 0;
    m.reg[{D, 0x134}] = 0xf;   // CDP_CNTL idle: measured T45 (B5 M n=1 36=D134:0000000f), no longer synthetic
    m.reg[{P, 0xe0}] = 0;
    return m;
}
static Res run(Model &m, uint64_t pa = PA, uint32_t bwhy = 0, uint64_t sealed = ~0ull, uint32_t why = 0) {
    memset(gRec, 0, sizeof gRec); gK = gRec; gRec[TBD_MODE] = m.mode;
    m.sealed = sealed == ~0ull ? pa : sealed;
    const uint32_t st[THOR_BMEM_B5_NST] = {24257u, 0u, 0u, 0u, 0u};
    Res r;
    r.begin = thor_bdsi5_begin(&kOps, &m, gRec, &m.g5, why, bwhy, pa, m.sealed, st, 0u);
    if (r.begin) r.st = thor_bdsi5_plan(&kOps, &m, gRec, m.g5.pa);
    else r.st = (int)gRec[TB5_STATE];
    r.why = gRec[TB5_WHY]; r.flags = gRec[TB5_FLAGS]; r.step = gRec[TB5_STEP]; r.holds = gRec[TB5_HOLDS]; r.terr = gRec[TB5_TERR];
    r.lit = gRec[TB5_LIT_US];
    return r;
}
static bool pipeIdle(const Model &m) {   // every DPU register B5 programs is back at its T34 word (FLUSH self-clears in the model)
    Model z = fixture();
    for (auto &a : thor_bdsi5_regs) {
        if (a[1] == 0x110u && a[0] == C) continue;
        auto get = [&](const Model &x) {auto it = x.reg.find({a[0], a[1]}); return it == x.reg.end() ? 0u : it->second;};
        if (get(m) != get(z)) return false;
    }
    return true;
}
static std::vector<std::vector<uint32_t>> gold;
static std::map<std::pair<unsigned, uint32_t>, uint32_t> goldReg;
static unsigned goldSrc, goldHold, goldTear;
static void good() {
    Model m = fixture();
    const Res r = run(m);
    if (!r.pass()) printf("  b5 good: st %d why %x step %x flags %x terr %u holds %u guardRefused %u bad %d\n", r.st, r.why, r.step, r.flags,
                          r.terr, r.holds, m.guardRefused, m.bad);
    CHECK(r.begin == 1 && r.pass() && !r.why && !m.bad && !m.guardRefused && m.clears == 1u && m.flushes == 2u && m.hold == 3u);
    CHECK(allTornDown(m) && b4Restored(m) && pipeIdle(m) && m.slept && !m.reg[{I, 0}] && m.srcWrites == 2u && m.srcZeroed && !m.srcBad);
    CHECK(r.lit >= 30000000u && r.lit <= THOR_BDSI4_LIT_CAP_US && r.holds == 3u);
    CHECK(gRec[TB5_PA_HI] == 0u && gRec[TB5_PA_LO] == (uint32_t)PA && gRec[TB5_SRC_RB] == 1u && gRec[TB5_SRC_AFTER] == 0u);
    for (unsigned u = 0; u < THOR_BDSI5_NGRP; ++u) CHECK(thor_bdsi5_undo(gRec, u) == 1u);
    gold = m.attempts;
    goldReg = m.reg;
    goldSrc = goldHold = goldTear = 0;
    for (unsigned j = 0; j < gold.size(); ++j) {
        if (gold[j][0] == THOR_BDSI5_UP && !goldSrc) goldSrc = j;
        if (gold[j][0] == THOR_BDSI4_HOLD_STEP && !goldHold) goldHold = j;
        if (gold[j][0] == THOR_BDSI4_STEP + 35u && !goldTear) goldTear = j;
    }
    // The order, against an independent list: DMA0 / LM_2 / CTL_1 layer after 29, before INTF_1's setup; CTL top / INTF_ACTIVE / MUX /
    // PROG_FETCH / INTF_FLUSH / FLUSH after it; INTF_1's TE last; undo: CTRL 0x1f7, 28, TE off, CTL_1 clear, fresh flush pair, MUX/PROG,
    // LM_2, DMA0 (SRC0 = 0 last), then B4c's own teardown and B3's.
    std::vector<std::vector<unsigned>> pipe;
    std::vector<unsigned> cmds;
    for (auto &a : gold) {
        if (a[1] == THOR_BDSI_W_DSI && a[2] == THOR_BDSI_D_TPG_FIFO && a[3]) cmds.push_back(a[3]);
        if (a[1] >= I && a[1] < THOR_BDSI_W_RW) pipe.push_back({a[1], a[2], a[3]});
    }
    CHECK(cmds == std::vector<unsigned>({0x80370001, 0xa006000a, 0x802350f0, 0x802300b9, 0x80050011, 0xc0390003, 0xff004051, 0x80050029,
                                         0xa006000a, 0xa006000a, 0xa006000a, 0x80050028, 0x80050010, 0xa006000a}));
    const unsigned size = 0x4d80438;
    std::vector<std::vector<unsigned>> up = {
        {D, 20, (unsigned)PA}, {D, 36, 4320}, {D, 0, size}, {D, 12, size}, {D, 0x108, size}, {D, 0x118, size}, {D, 0x128, size},
        {D, 48, 0x236ff}, {D, 52, 0x3010002}, {D, 56, 0x80000000}, {D, 0x138, 0x80000000}, {D, 0x134, 9},
        {L, 4, size}, {L, 36, 0xff0000}, {L, 32, 0x100}, {L, 0, 2}, {C, 0xfc, 1}, {C, 8, 0x1080000}};
    for (auto &a : thor_bdsi_i1_regs) if (a[0]) up.push_back({I, a[0], a[1]});
    up.insert(up.end(), {{C, 20, 0xf0000000}, {C, 0xf4, 2}, {I, 0x25c, 0xf0002}, {I, 0x170, 0x160061}, {C, 0x110, 2}, {C, 24, 0x80020900}, {I, 0, 1}});
    std::vector<std::vector<unsigned>> expected = up;
    expected.insert(expected.end(), {{I, 0, 0}, {C, 8, 0}, {C, 0xfc, 0}, {C, 0xf4, 0}, {C, 20, 0xf0000000}, {C, 0x110, 2}, {C, 24, 0x80020900},
                                     {I, 0x25c, 0xf000f}, {I, 0x170, 0}});
    for (int j = 15; j >= 0; --j) if (j != 10) expected.push_back({up[j][0], up[j][1], j == 9 ? 0x80000000u : j == 11 ? 0xfu : 0u});   // 11 CDP_CNTL: T45 0xf
    for (auto &a : thor_bdsi_i1_regs) if (a[0]) expected.push_back({I, a[0], a[2]});
    CHECK(pipe == expected);
    if (pipe != expected) printf("  b5 pipe: %zu stores, expected %zu\n", pipe.size(), expected.size());
    // The static allow-list against that independent trace, whole pages: nothing else in DMA0 / CTL_1 / LM_2 / INTF_1; SRC0 never, even 0.
    for (unsigned w : {I, C, L, D}) for (unsigned off = 0; off < 0x1000u; off += 4u) {
        std::set<unsigned> allowed;
        if (!(w == D && off == 0x14u)) for (auto &a : expected) if (a[0] == w && a[1] == off) allowed.insert(a[2]);
        for (auto &a : expected) CHECK(thor_bdsi_addr_mode(w, off, a[2], 7u) == (int)allowed.count(a[2]));
        CHECK(!thor_bdsi_addr_mode(w, off, 0xdeadbeefu, 7u));
    }
    // never written: CTL_1 +0xe4/+0xe0, INTF_1 0x08c/0x094/0x0b8, INTF_2, PINGPONG_2, MDP top
    for (auto &a : gold) {
        CHECK(!(a[1] == C && (a[2] == 0xe4u || a[2] == 0xe0u)) && !(a[1] == I && (a[2] == 0x08cu || a[2] == 0x094u || a[2] == 0x0b8u)));
        CHECK(a[1] != THOR_BDSI_W_INTF2 && a[1] != P && a[1] != M && a[1] < THOR_BDSI_W_RW);
    }
    // Row: the S row carries why, step, lit_ms, pa, the readback, each undo group's result; every B5 row under 240.
    Emit e; thor_bdsi_rows(gRec, emitRow, &e);
    unsigned b5rows = 0; size_t widest = 0;
    for (auto &row : e.rows) if (row.rfind("[thor bdisp] B5 ", 0) == 0) {++b5rows; widest = std::max(widest, row.size());}
    bool srow = false;
    char want[96]; snprintf(want, sizeof want, "why=0 bwhy=0 step=0 lit_ms=%u pa=0a8000000 rb=24257/0/0 holds=3 terr=0 fl=9", r.lit / 1000u);
    for (auto &row : e.rows) if (row.rfind("[thor bdisp] B5 S st=5 ", 0) == 0 && row.find(want) != std::string::npos) srow = true;
    CHECK(srow && b5rows == 6u + 5u && widest < 240u);   // T45: + 5 R rows (65 raw reads, 16 per row), no M row (nothing failed)
    for (auto &row : e.rows) if (row.rfind("[thor bdisp] B5 ", 0) == 0 || row.rfind("[thor bdisp] B3 S", 0) == 0) printf("  %s\n", row.c_str());
    {   // worst case: every B5 field all-ones (and every undo group 0xff)
        uint32_t save[THOR_BDSI_WORDS]; memcpy(save, gRec, sizeof save);
        for (unsigned i = TB5_STATE; i < TB5_WORDS_USED; ++i) gRec[i] = 0xffffffffu;
        gRec[TB5_HOLDS] = 3u;
        gRowWant = 0; Emit w; thor_bdsi_rows(gRec, emitRow, &w);
        size_t worst = 0; unsigned n = 0;
        for (auto &row : w.rows) if (row.rfind("[thor bdisp] B5 ", 0) == 0) {++n; worst = std::max(worst, row.size());}
        CHECK(n == 6u + 5u + 6u && worst < 240u && gRowWant < 240);   // T45: + 5 R rows, + 6 M rows (65 failed reads, 12 per row)
        printf("b5 rows: %u rows, worst case %zu (untruncated %d) under 240\n", n, worst, gRowWant);
        memcpy(gRec, save, sizeof save);
    }
    // The guard against out-of-order stores the plan never makes: replay the good run through a fresh guard up to a point, then offer a
    // store from later in the run (or B3's teardown); it must be refused and leave the state as it was.
    {
        auto at = [&](unsigned upto, thor_bdsi_gs &gs, thor_bdsi5_g &g) {
            gs = {}; g = {}; thor_bdsi5_arm(&g, PA);
            for (unsigned j = 0; j < upto; ++j) CHECK(thor_bdsi5_admit(&gs, &g, gold[j][0], gold[j][1], gold[j][2], gold[j][3], 7u, PA));
        };
        auto first = [&](unsigned from, auto pred) {for (unsigned j = from; j < gold.size(); ++j) if (pred(gold[j])) return j; return (unsigned)gold.size();};
        const unsigned te = first(0, [](const std::vector<uint32_t> &a) {return a[0] == THOR_BDSI4_STEP + THOR_BDSI4_TE;});
        const unsigned top = first(0, [](const std::vector<uint32_t> &a) {return a[0] == THOR_BDSI5_UP + thor_bdsi5_up_order[THOR_BDSI5_NUP1];});
        const unsigned i1 = first(0, [](const std::vector<uint32_t> &a) {return a[0] == THOR_BDSI4_STEP + THOR_BDSI4_I1_FIRST;});
        const unsigned b3t = first(0, [](const std::vector<uint32_t> &a) {return a[0] >= THOR_BDSI_TEAR && a[0] < THOR_BDSI_NSTEP;});
        const unsigned dcs = first(0, [](const std::vector<uint32_t> &a) {return a[0] == THOR_BDSI_DCS_STEP;});
        unsigned refused = 0;
        auto offer = [&](unsigned upto, unsigned j, const char *what) {
            thor_bdsi_gs gs; thor_bdsi5_g g; at(upto, gs, g);
            const thor_bdsi_gs gs0 = gs; const thor_bdsi5_g g0 = g;
            const int ok = thor_bdsi5_admit(&gs, &g, gold[j][0], gold[j][1], gold[j][2], gold[j][3], 7u, PA);
            if (ok) printf("  b5 order: %s admitted (at %u, store %u)\n", what, upto, j);
            CHECK(!ok && !memcmp(&gs, &gs0, sizeof gs) && !memcmp(&g, &g0, sizeof g));
            ++refused;
        };
        CHECK(te < gold.size() && top < te && i1 < top && b3t > goldTear && dcs < goldSrc);
        for (unsigned p = top; p < te; ++p) offer(p, te, "TE before the CTL_1 top / INTF_ACTIVE / MUX / PROG_FETCH / flush stores");
        for (unsigned p = goldSrc; p < i1; ++p) offer(p, i1, "INTF_1 setup before the DMA0 / LM_2 / CTL_1 layer stores");
        for (unsigned p = 0; p < goldSrc; p += 11u) offer(p, goldSrc, "SRC0 before B4c's 29");
        // (the guard holds B3's teardown behind the pipe / 28 / TE undo slots; B4c's own restores after them are ordered by the plan)
        const unsigned b4t = first(goldTear, [](const std::vector<uint32_t> &a) {return a[0] == THOR_BDSI4_STEP + 37u;});
        CHECK(b4t < b3t);
        for (unsigned p = goldSrc + 1u; p < b4t; ++p) offer(p, b3t, "B3 teardown while the pipe / 28 / TE undo is due");
        for (unsigned p = goldSrc + 1u; p < goldTear; p += 7u) offer(p, goldSrc, "SRC0 a second time");
        for (unsigned p = goldSrc + 1u; p < goldHold; p += 5u) offer(p, goldHold, "hold read before the pipe is up");
        for (unsigned p = goldSrc; p < goldTear; p += 9u) offer(p, dcs, "B3 DCS after B5 started");
        printf("b5 order: %u out-of-order stores refused by the guard (state unchanged)\n", refused);
    }
    printf("b5 good: %zu stores (SRC0 #%u, hold from #%u, undo from #%u), %zu DPU stores, lit %u ms\n", gold.size(), goldSrc + 1u, goldHold + 1u,
           goldTear + 1u, pipe.size(), r.lit / 1000u);
}
// Every single store of the good run refused once (after the guard admitted it: it did not take effect, or for SRC0 its outcome is
// unknown). Before SRC0 nothing reached the pipe; from SRC0 on the SRC0 undo (0) is always issued, the buffer stays sealed (never in the
// plan's reach), every later undo step is still attempted, and the pipe / INTF_1 / DSI0 / B3 end at T34.
static void faults() {
    unsigned before = 0, after = 0, n = 0;
    for (unsigned f = 0; f < gold.size(); ++f) {
        Model m = fixture(); m.failAt = f;
        const Res r = run(m);
        ++n;
        // Before the undo: everything ends at T34. In the undo: everything but the one refused register ends where the good run ends.
        bool restored = allTornDown(m) && b4Restored(m) && pipeIdle(m) && !m.reg[{I, 0}];
        if (f >= goldTear) {
            restored = true;
            // the refused register and the rest of its packet (an abandoned packet is never resumed) may differ
            std::set<std::pair<unsigned, uint32_t>> skip = {{gold[f][1], gold[f][2]}};
            for (unsigned j = f + 1; j < gold.size() && gold[j][0] == gold[f][0]; ++j) skip.insert({gold[j][1], gold[j][2]});
            for (auto &kv : goldReg) if (!skip.count(kv.first) && m.reg[kv.first] != kv.second) restored = false;
        }
        const bool ok = !r.pass() && m.hits == 1u && !m.bad && !m.outside && !m.srcBad && m.attempts.size() > f &&
                        std::equal(gold.begin(), gold.begin() + f + 1, m.attempts.begin()) && restored && (r.flags & THOR_BDSI5_F_STORE);
        if (!ok) printf("  b5 fault %u (step %x w %u off %x): st %d step %x terr %u hits %u bad %d src %u/%d allTorn %d b4 %d pipe %d\n", f, gold[f][0],
                        gold[f][1], gold[f][2], r.st, r.step, r.terr, m.hits, m.bad, m.srcWrites, m.srcBad, allTornDown(m), b4Restored(m), pipeIdle(m));
        CHECK(ok);
        if (f < goldSrc) {CHECK(m.srcWrites == 0u); ++before;}
        else {CHECK(m.srcWrites == 2u && m.srcZeroed && gRec[TB5_SRC_RB] == 1u); ++after;}
        for (unsigned j = f + 1; j < m.attempts.size(); ++j) {
            const unsigned st = m.attempts[j][0];
            if (f < goldTear && !(st == THOR_BDSI4_HOLD_STEP && j == f + 1u) && !((st >= THOR_BDSI_TEAR && st < THOR_BDSI_NSTEP) || (st >= THOR_BDSI4_STEP + 35u && st < THOR_BDSI4_STEP + THOR_BDSI4_N) ||
                                  (st >= THOR_BDSI5_DOWN && st < THOR_BDSI5_DOWN + THOR_BDSI5_NREG)))
                printf("  b5 fault %u: attempt %u step %x after the failure\n", f, j, st);
            if (f < goldTear && !(st == THOR_BDSI4_HOLD_STEP && j == f + 1u)) CHECK((st >= THOR_BDSI_TEAR && st < THOR_BDSI_NSTEP) || (st >= THOR_BDSI4_STEP + 35u && st < THOR_BDSI4_STEP + THOR_BDSI4_N) ||
                                    (st >= THOR_BDSI5_DOWN && st < THOR_BDSI5_DOWN + THOR_BDSI5_NREG));
        }
        if (f >= goldTear) {   // a refused undo store: the rest of the undo still runs (only the refused packet's remaining words are skipped)
            unsigned next = f + 1;
            while (next < gold.size() && gold[next][0] == gold[f][0] && gold[f][0] >= THOR_BDSI4_STEP && gold[f][0] < THOR_BDSI4_STEP + THOR_BDSI4_N) ++next;
            CHECK(r.terr >= 1u && m.attempts.size() == f + 1u + gold.size() - next && std::equal(gold.begin() + next, gold.end(), m.attempts.begin() + f + 1));
        } else if (f >= goldHold) {
            // A refused hold-read store: the sample still restores CTRL 0x1f3 when the guard admits it (B4c's sample), then the undo.
            unsigned extra = 0;
            if (m.attempts.size() > f + 1u && f + 1u < goldTear && m.attempts[f + 1] == gold[f + 1] && gold[f + 1][0] == THOR_BDSI4_HOLD_STEP &&
                gold[f + 1][2] == THOR_BDSI_D_CTRL && gold[f + 1][3] == THOR_BDSI4_CTRL_VID) extra = 1;
            CHECK(m.attempts.size() == f + 1u + extra + gold.size() - goldTear &&
                  std::equal(gold.begin() + goldTear, gold.end(), m.attempts.begin() + f + 1 + extra));
        }
        if (f < goldTear) CHECK(r.terr == 0u && r.st == -2);
    }
    CHECK(n == gold.size());
    printf("b5 faults: %u single-store failures (%u up, %u hold, %zu undo); %u before SRC0, %u from SRC0 on (SRC0 undo issued)\n", n, goldHold,
           goldTear - goldHold, gold.size() - goldTear, before, after);
}
static void checks() {
    CHECK(THOR_BDSI_NWIN == 10 && THOR_BDSI_W_RW == 7 && TB5_WORDS_USED <= THOR_BDSI_WORDS);
    CHECK(!thor_bdsi_addr_mode(D, 0x14, (uint32_t)PA, 7) && !thor_bdsi_addr_mode(D, 0x14, 0, 7) && !thor_bdsi_addr_mode(D, 0x14, 0xb8800000u, 7));
    const unsigned limits[] = {0x1000, 0x400, 0x800, 0x300, 0x344, 0x290, 0x400};
    for (unsigned w = 0; w < 7; ++w) {
        CHECK(thor_bdsi_win_limit[w] == limits[w]);
        for (unsigned off : {limits[w], ~0u, ~3u, 1u}) CHECK(!thor_bdsi_addr_mode(w, off, 0, 7));
    }
    CHECK(thor_bdsi_win_phys[D] == 0xae25000 && thor_bdsi_win_phys[C] == 0xae17000 && thor_bdsi_win_phys[L] == 0xae47000 &&
          thor_bdsi_win_phys[M] == 0xae01000 && thor_bdsi_win_phys[P] == 0xae6c000 && thor_bdsi_win_phys[THOR_BDSI_W_INTF2] == 0xae37000);
    for (unsigned w : {P, M, (unsigned)THOR_BDSI_W_INTF2, ~0u})
        for (unsigned off = 0; off < 4096; off += 4) CHECK(!thor_bdsi_addr_mode(w, off, 0, 7) && !thor_bdsi_addr_mode(w, off, 1, 7));
    // Unknown modes: thor_bdsi_plan reads and stores nothing; the B5 guard refuses every store outside mode 7.
    for (unsigned mode : {0u, 1u, 2u, 4u, 5u, 7u, 8u, ~0u}) {
        Model m = fixture(); m.mode = mode == 7u ? 7u : mode;
        memset(gRec, 0, sizeof gRec); gK = gRec; gRec[TBD_MODE] = mode;
        CHECK(thor_bdsi_plan(&kOps, &m, gRec) == -20 && !m.reads && m.stores.empty());
        for (auto &a : thor_bdsi5_regs) for (int j : {2, 3}) CHECK(mode == 7u || !thor_bdsi_addr_mode(a[0], a[1], a[j], mode));
        thor_bdsi_gs gs = {}; thor_bdsi5_g g = {}; thor_bdsi5_arm(&g, PA);
        if (mode != 7u) CHECK(!thor_bdsi5_admit(&gs, &g, 0, THOR_BDSI_W_CC, 0x038, 1, mode, PA));
    }
    for (unsigned mode : {3u, 6u}) for (auto &a : thor_bdsi5_regs) CHECK(a[0] == I ? 1 : !thor_bdsi_addr_mode(a[0], a[1], a[2], mode) || a[0] == I);
    // Buffer outcomes from ThorBmem (bwhy), the sealed pa (stale / wrong / unvalidatable) and the window / gate failures: refused before
    // any read, no store, TB5_STATE -1, why names it.
    struct {const char *what; uint64_t pa; uint32_t bwhy; uint64_t sealed; uint32_t why, want;} bufs[] = {
        {"map failure", 0, THOR_BMEM_B5_WHY_CMAP, 0, 0, THOR_BDSI5_WHY_BUF}, {"uncached map", 0, THOR_BMEM_B5_WHY_UMAP, 0, 0, THOR_BDSI5_WHY_BUF},
        {"clean failure", 0, THOR_BMEM_B5_WHY_CLEAN, 0, 0, THOR_BDSI5_WHY_BUF}, {"readback mismatch", 0, THOR_BMEM_B5_WHY_VERIFY, 0, 0, THOR_BDSI5_WHY_BUF},
        {"fill refused", 0, THOR_BMEM_B5_WHY_FILL, 0, 0, THOR_BDSI5_WHY_BUF}, {"record invalid", 0, THOR_BMEM_WHY_SPLASH, 0, 0, THOR_BDSI5_WHY_BUF},
        {"bwhy with a pa", PA, THOR_BMEM_B5_WHY_VERIFY, PA, 0, THOR_BDSI5_WHY_BUF}, {"thor-bmem too", 0, THOR_BMEM_B5_WHY_EXCL, 0, 0, THOR_BDSI5_WHY_BUF},
        {"no ThorBmem", 0, THOR_BMEM_B5_WHY_NOIMPL, 0, 0, THOR_BDSI5_WHY_BUF},
        {"stale pa (not the sealed one)", PA, 0, PA + 0x4000, 0, THOR_BDSI5_WHY_BUF}, {"nothing sealed", PA, 0, 0, 0, THOR_BDSI5_WHY_BUF},
        {"splash 0xb8800000", 0xb8800000ull, 0, 0xb8800000ull, 0, THOR_BDSI5_WHY_BUF}, {"splash base", 0xb8000000ull, 0, 0xb8000000ull, 0, THOR_BDSI5_WHY_BUF},
        {"unaligned", PA + 0x1000, 0, PA + 0x1000, 0, THOR_BDSI5_WHY_BUF}, {"below DRAM", 0x7ffe4000ull, 0, 0x7ffe4000ull, 0, THOR_BDSI5_WHY_BUF},
        {"above 4 GiB", 0x100000000ull, 0, 0x100000000ull, 0, THOR_BDSI5_WHY_BUF}, {"ends above 4 GiB", 0xffae8000ull, 0, 0xffae8000ull, 0, THOR_BDSI5_WHY_BUF},
        {"MMIO", 0x0ae24000ull, 0, 0x0ae24000ull, 0, THOR_BDSI5_WHY_BUF}, {"zero", 0, 0, 0, 0, THOR_BDSI5_WHY_BUF},
        {"window map failed", PA, 0, PA, THOR_BDSI5_WHY_MAP, THOR_BDSI5_WHY_MAP}, {"gates", PA, 0, PA, THOR_BDSI5_WHY_GATES, THOR_BDSI5_WHY_GATES},
    };
    unsigned nb = 0;
    for (auto &b : bufs) {
        Model m = fixture();
        const Res r = run(m, b.pa, b.bwhy, b.sealed, b.why);
        if (r.why != b.want || r.begin) printf("  b5 buffer case %s: why %x begin %d\n", b.what, r.why, r.begin);
        CHECK(!r.begin && r.st == -1 && r.why == b.want && !m.reads && m.attempts.empty() && m.stores.empty() && !m.g5.pa &&
              gRec[TB5_BWHY] == b.bwhy);
        ++nb;
    }
    // The real guard on SRC0, isolated: only at its position, only the armed pa, only while that pa is the one sealed now, once; its undo
    // only after it was issued; never through any other step.
    {
        thor_bdsi_gs gs = {}; thor_bdsi5_g g = {}; thor_bdsi5_arm(&g, PA);
        CHECK(g.pa == (uint32_t)PA);
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP, D, 0x14, (uint32_t)PA, 7, PA));   // B3 not up yet
        gs.next = THOR_BDSI_UP_NEXT; gs.g4.next = THOR_BDSI4_I1_FIRST;
        for (uint64_t v : {0ull, 0xb8800000ull, (unsigned long long)(PA + 0x4000), 0x94000000ull}) CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP, D, 0x14, (uint32_t)v, 7, PA));
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP, D, 0x14, (uint32_t)PA, 7, PA + 0x4000));   // ThorBmem holds another buffer
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP, D, 0x14, (uint32_t)PA, 7, 0));            // nothing sealed
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_DOWN, D, 0x14, 0, 7, PA));                    // undo before it was issued
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP + 1u, D, 0x14, (uint32_t)PA, 7, PA));      // another step naming SRC0
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP + 1u, D, 0x24, 0x10e0, 7, PA));            // out of order
        CHECK(thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP, D, 0x14, (uint32_t)PA, 7, PA) && g.src == 1u);
        CHECK(!thor_bdsi5_admit(&gs, &g, THOR_BDSI5_UP, D, 0x14, (uint32_t)PA, 7, PA));           // never twice
        thor_bdsi5_g z = {}; thor_bdsi5_arm(&z, 0xb8800000ull); CHECK(!z.pa);
        thor_bdsi5_arm(&z, PA + 0x1000); CHECK(!z.pa);
        thor_bdsi5_arm(&z, 0x100000000ull); CHECK(!z.pa);
    }
    // Precheck: each comparison alone sets exactly one detail bit and its why group; no store; the lone failures are all distinct.
    std::set<std::pair<uint64_t, uint64_t>> seen;
    auto reject = [&](Model &m, uint32_t why) {
        const Res r = run(m);
        const uint64_t d0 = gRec[TB5_DETAIL] | (uint64_t)gRec[TB5_DETAIL + 1] << 32, d1 = gRec[TB5_DETAIL + 2] | (uint64_t)gRec[TB5_DETAIL + 3] << 32;
        if (r.why != why) printf("  b5 precheck want %x got %x\n", why, r.why);
        CHECK(!r.begin && r.why == why && !m.bad && m.stores.empty() && m.attempts.empty());
        CHECK(__builtin_popcountll(d0) + __builtin_popcountll(d1) == 1 && seen.emplace(d0, d1).second);
    };
    auto flip = [&](unsigned w, unsigned off, uint32_t why, uint32_t mask = 1) {Model m = fixture(); m.inject[{w, off}] = mRead(&m, w, off) ^ mask; reject(m, why);};
    flip(0, 0xa4, 0x10000, 1u << 31); flip(0, 0xc, 2, 1u << 31);
    {Model m = fixture(); m.intfUnread = true; reject(m, 1);}
    {Model m = fixture(); m.touchState = 0; reject(m, 0x20000);}
    for (unsigned off : {0, 4, 0x110}) flip(1, off, 0x10000);
    flip(2, 0x24, 0x10000, 0x10000); flip(2, 0x3c, 0x10000); flip(0, 0xac, 0x10000); flip(0, 0x10c, 0x10000);
    flip(I, 0, 4); flip(I, 0x26c, 8); flip(I, 0x100, 16); flip(I, 0x60, 32); flip(I, 4, 64); flip(I, 0x90, 128);
    for (unsigned off : {8, 12, 20, 60, 28, 36, 72, 168, 100}) flip(I, off, 0x40000);
    for (unsigned off : {8, 0x14, 0x18, 0xf4, 0xfc, 0x110, 0x48, 0x78, 0xa8, 0xc0, 0xe4, 0xe8, 0xec, 0xf0}) flip(C, off, 0x100);
    for (unsigned off : {0, 4, 32, 36}) flip(L, off, 0x200);
    for (unsigned off : {0, 8, 12, 16, 20, 36, 48, 52, 56, 0x100, 0x104, 0x108, 0x110, 0x114, 0x118, 0x120, 0x124, 0x128, 0x134, 0x170}) flip(D, off, 0x400);
    flip(I, 0x25c, 0x800); flip(I, 0x170, 0x800); flip(P, 0xe0, 0x8000);
    {Model m = fixture(); m.reg[{D, 0}] = m.reg[{C, 8}] = m.reg[{L, 4}] = m.reg[{I, 0x170}] = 1; CHECK(run(m).why == 0xf00 && m.attempts.empty());}
    {Model m = fixture(); m.reg.erase({D, 0x134}); CHECK(run(m).why == 0x400 && m.attempts.empty());}
    {Model m = fixture(); m.reg.erase({P, 0xe0}); CHECK(run(m).why == 0x8000 && m.attempts.empty());}
    // Late: 0A not asleep after packet 1 -> the link goes down, nothing on INTF_1 or the pipe, SRC0 never written.
    {Model m = fixture(); m.pmBefore = 0x98; const Res r = run(m);
     CHECK(r.begin && r.why == THOR_BDSI5_WHY_PM && r.st == -2 && !anyI1(m) && allTornDown(m) && !m.srcWrites && pipeIdle(m) && !r.terr);}
    printf("b5 pre: %zu isolated comparison bits; %u buffer / pa / window cases refused before any read; late 0A refused\n", seen.size(), nb);
}
static void samples() {
    unsigned n = 0;
    for (int j = 0; j < 3; ++j) for (int kind = 1; kind <= 10; ++kind) {
        Model m = fixture(); m.sampleBad = j; m.badKind = kind;
        const Res r = run(m);
        const unsigned why[] = {0, 0, 0, 4, 0, 2, 1, 8, 4, 16, 0};
        const uint32_t sw = gRec[TB5_S + THOR_BDSI5_S_WORDS * (unsigned)j + 6u];
        if (sw != why[kind]) printf("  b5 sample H%d kind %d: why %x holds %u st %d\n", j, kind, sw, r.holds, r.st);
        CHECK(!m.bad && allTornDown(m) && pipeIdle(m) && m.slept && m.flushes == 2u && !m.reg[{I, 0}] && m.srcWrites == 2u);
        CHECK(r.holds == (why[kind] ? (unsigned)j + 1u : 3u) && sw == why[kind] && r.terr == 0u);
        CHECK(r.pass() == (kind == 4 || kind == 10));   // 0A 0x98 and the inherited-level bit 26 are logged, never a stop
        if (kind == 10) CHECK(gRec[TB5_S + THOR_BDSI5_S_WORDS * (unsigned)j + 1u] & (1u << 26));
        ++n;
    }
    Model stalled = fixture(); stalled.stall = true;
    const Res cap = run(stalled);
    CHECK(!cap.pass() && (cap.flags & THOR_BDSI5_F_CAP) && !cap.holds && stalled.slept && stalled.flushes == 2u && allTornDown(stalled) &&
          pipeIdle(stalled) && cap.step == 0x4000u);
    Model m = fixture(); m.pending = true; m.reg[{M, 20}] |= 1u << 28; m.reg[{D, 0x138}] = 0x55;
    const Res r = run(m);
    CHECK(r.pass() && r.holds == 3u && m.clears == 1u && m.reg[{D, 0x138}] == 0u);
    const unsigned at[] = {1200000, 10200000, 29200000};
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t *b = gRec + TB5_S + THOR_BDSI5_S_WORDS * i;
        CHECK(b[5] == 1u && b[1] == 0x10000100u && b[0] == 0x80020900u && !b[2] && b[3] == 0x1000000u && b[4] == at[i] && !b[6]);
    }
    // FLUSH still pending after the undo: logged only; the result is the same (the buffer stays sealed either way).
    CHECK(gRec[TB5_FL_AFTER] == 0x80020900u);
    printf("b5 samples: %u variants (5 real errors stop the hold, bit 28 new only), 55 s cap, pending FLUSH logged\n", n);
}

// ---- T45 thor-b5-dry and the raw precheck values. ----
// Read trace through a logging ops table (same model, same store sink).
static std::vector<std::pair<unsigned, uint32_t>> gReads;
static std::vector<uint32_t> gReadVals;
static uint32_t lRead(void *c, unsigned w, uint32_t off) {const uint32_t v = mRead(c, w, off); gReads.push_back({w, off}); gReadVals.push_back(v); return v;}
static const thor_bdsi_ops lOps = {mStore, lRead, mNow, mSleep, mIntf, mTouch};
struct Dry {int begin = 0, plan = 0; uint32_t why = 0, rn = 0;};
static Dry begin5(Model &m, unsigned dry, uint64_t pa = PA, uint32_t bwhy = 0, uint64_t sealed = ~0ull, uint32_t why = 0) {
    memset(gRec, 0, sizeof gRec); gK = gRec; gRec[TBD_MODE] = m.mode; gRec[TBD_STATE] = 1;   // as thor_bdsi5_pre
    m.sealed = sealed == ~0ull ? pa : sealed;
    gReads.clear(); gReadVals.clear();
    const uint32_t st[THOR_BMEM_B5_NST] = {24257u, 0u, 0u, 0u, 0u};
    Dry d;
    d.begin = thor_bdsi5_begin(&lOps, &m, gRec, &m.g5, why, bwhy, pa, m.sealed, st, dry);
    d.why = gRec[TB5_WHY]; d.rn = gRec[TB5_RN];
    return d;
}
// The caller in ThorBdsi.cpp: thor_bdsi5_pre returns 1 (ThorBdisp runs B2, then thor_bdsi5_hold -> plan) only when begin passed and
// thor-b5-dry is off; thor_bdsi5_hold refuses in dry mode anyway. Modelled here so every dry case counts B2 / plan calls.
static int preModel(Model &m, unsigned dry, unsigned *b2, uint64_t pa = PA, uint32_t bwhy = 0, uint64_t sealed = ~0ull, uint32_t why = 0) {
    const Dry d = begin5(m, dry, pa, bwhy, sealed, why);
    const int ret = d.begin && !dry;
    if (ret) {++*b2; thor_bdsi5_plan(&kOps, &m, gRec, m.g5.pa);}
    return ret;
}
// Independent of thor_bdsi5_raw_map: the read order derived from the check's tables.
static std::vector<std::pair<unsigned, uint32_t>> expectedOrder() {
    std::vector<std::pair<unsigned, uint32_t>> v = {{0, 0xa4}, {0, 0x0c}, {1, 0}, {1, 4}, {1, 0x110}, {2, 0x24}, {2, 0x3c}, {0, 0xac}, {0, 0x10c},
                                                    {I, 0}, {I, 0x26c}, {I, 0x100}, {I, 0x60}, {I, 4}, {I, 0x90}};
    for (auto &a : thor_bdsi_i1_regs) if (a[0] && a[0] != 4u && a[0] != 0x60u && a[0] != 0x90u) v.push_back({I, a[0]});
    for (unsigned i = 0; i < THOR_BDSI5_NREG; ++i) if (i != 10u && i != 20u && i != 21u) v.push_back({thor_bdsi5_regs[i][0], thor_bdsi5_regs[i][1]});
    for (uint32_t off : {0x018, 0x110, 0x048, 0x078, 0x0a8, 0x0c0, 0x0e4, 0x0e8, 0x0ec, 0x0f0}) v.push_back({C, off});
    for (uint32_t off : {0x008, 0x010, 0x100, 0x104, 0x110, 0x114, 0x120, 0x124, 0x170}) v.push_back({D, off});
    v.push_back({P, 0xe0});
    return v;
}
static uint64_t fnv(uint64_t h, uint32_t v) {for (int i = 0; i < 4; ++i) {h ^= (v >> (8 * i)) & 0xffu; h *= 0x100000001b3ull;} return h;}
static void raw() {
    // 1 the index map: 65 entries = the model's read trace of the precheck = the order derived from the tables
    const auto order = expectedOrder();
    std::vector<std::pair<unsigned, uint32_t>> map;
    for (auto &e : thor_bdsi5_raw_map) map.push_back({e[0], e[1]});
    CHECK(THOR_BDSI5_NRAW == 65u && order.size() == THOR_BDSI5_NRAW && map == order);
    Model g = fixture();
    Dry d = begin5(g, 0);
    CHECK(d.begin == 1 && d.rn == THOR_BDSI5_NRAW && gReads == map && gReads.size() == THOR_BDSI5_NRAW);
    for (unsigned r = 0; r < THOR_BDSI5_NRAW && r < gReadVals.size(); ++r) CHECK(gRec[TB5_RAW + r] == gReadVals[r]);
    CHECK(thor_bdsi5_raw_win(0) == 'A' && thor_bdsi5_raw_win(2) == 'S' && thor_bdsi5_raw_win(5) == 'P' && thor_bdsi5_raw_win(9) == 'I' &&
          thor_bdsi5_raw_win(34) == 'D' && thor_bdsi5_raw_win(35) == 'L' && thor_bdsi5_raw_win(39) == 'C' && thor_bdsi5_raw_win(64) == 'Q' &&
          thor_bdsi5_raw_win(65) == '?');
    // the documented T44 case: detail bit 36 = raw index 34 = DMA0 +0x134
    CHECK(thor_bdsi5_raw_bit(34) == 36u && thor_bdsi5_raw_map[34][0] == D && thor_bdsi5_raw_map[34][1] == 0x134u);
    // 2 every raw value equals the stubbed read, in order: each of the 65 reads gets its own distinct value (CBCR bit 31 clear so the
    // check goes on), dry and not dry; and each read failing alone sets exactly detail bit raw_bit(r)
    unsigned distinct = 0, bits = 0;
    for (unsigned dry : {0u, 1u}) {
        Model m = fixture();
        for (unsigned r = 0; r < THOR_BDSI5_NRAW; ++r) m.inject[map[r]] = (0x5a000000u + r * 0x01010101u) & (r < 2u ? 0x7fffffffu : ~0u);
        const Dry x = begin5(m, dry);
        bool same = x.rn == THOR_BDSI5_NRAW && gReadVals.size() == THOR_BDSI5_NRAW;
        for (unsigned r = 0; same && r < THOR_BDSI5_NRAW; ++r) same = gRec[TB5_RAW + r] == m.inject[map[r]] && gReadVals[r] == m.inject[map[r]];
        CHECK(same && !x.begin && m.attempts.empty() && m.stores.empty());
        distinct += same;
    }
    for (unsigned r = 2; r < THOR_BDSI5_NRAW; ++r) {
        Model m = fixture();
        const uint32_t want = mRead(&m, map[r].first, map[r].second);
        m.inject[map[r]] = want ^ (map[r] == std::make_pair((unsigned)I, 0x26cu) || map[r] == std::make_pair(2u, 0x3cu) ? 1u : 0x00010001u);
        begin5(m, 0);
        const unsigned b = thor_bdsi5_raw_bit(r);
        uint32_t set = 0; for (unsigned w = 0; w < 4u; ++w) set += (uint32_t)__builtin_popcount(gRec[TB5_DETAIL + w]);
        const bool ok = set == 1u && ((gRec[TB5_DETAIL + b / 32u] >> (b % 32u)) & 1u) && gRec[TB5_RAW + r] == m.inject[map[r]];
        if (!ok) printf("  b5 raw: read %u (w %u off %x) detail bits %u\n", r, map[r].first, map[r].second, set);
        CHECK(ok);
        bits += ok;
    }
    {   // a second check on the same record records its own reads from index 0 (the count is reset per check)
        Model m = fixture();
        CHECK(begin5(m, 0).rn == THOR_BDSI5_NRAW);   // passes: why 0, 65 recorded
        m.inject[map[40]] = 0x12345678u; m.inject[map[0]] = 0x3u;
        thor_bdsi5_check(&kOps, &m, gRec);
        CHECK(gRec[TB5_RN] == THOR_BDSI5_NRAW && gRec[TB5_RAW + 40u] == 0x12345678u && gRec[TB5_RAW] == 0x3u && m.stores.empty());
    }
    // 3 clock-gated: only the two CBCRs are read and recorded, count THOR_BDSI5_RAW_CLK, the R row says gated
    for (unsigned which : {0u, 1u}) for (unsigned dry : {0u, 1u}) {
        Model m = fixture(); m.inject[map[which]] = 0x80000001u + which;
        const Dry x = begin5(m, dry);
        CHECK(!x.begin && x.rn == THOR_BDSI5_RAW_CLK && gReads.size() == 2u && gReads[0] == map[0] && gReads[1] == map[1] && m.stores.empty());
        CHECK(gRec[TB5_RAW + which] == 0x80000001u + which && gRec[TB5_RAW + 2u] == 0u);
        Emit e; thor_bdsi_rows(gRec, emitRow, &e);
        unsigned rrows = 0; bool gated = false;
        for (auto &row : e.rows) if (row.rfind("[thor bdisp] B5 R ", 0) == 0) {++rrows; gated = row.rfind("[thor bdisp] B5 R i=0/2 gated ", 0) == 0;}
        CHECK(rrows == 1u && gated);
    }
    // 4 dry: zero stores and zero B2 / plan calls in every case, why DRY added, guard disarmed, same reads as the non-dry run
    unsigned dryCases = 0, b2 = 0;
    auto dryCase = [&](const char *what, Model base, uint64_t pa = PA, uint32_t bwhy = 0, uint64_t sealed = ~0ull, uint32_t why = 0) {
        Model n = base;
        unsigned b2n = 0;
        preModel(n, 0, &b2n, pa, bwhy, sealed, why);
        const uint32_t nwhy = gRec[TB5_WHY];
        const auto nreads = gReads;
        Model m = base;
        const int ret = preModel(m, 1, &b2, pa, bwhy, sealed, why);
        const auto dreads = gReads;
        const bool readsSame = b2n ? std::equal(dreads.begin(), dreads.end(), nreads.begin()) : dreads == nreads;
        const bool ok = !ret && m.attempts.empty() && m.stores.empty() && !m.guardRefused && !m.g5.pa && (int)gRec[TB5_STATE] == -1 &&
                        (gRec[TB5_WHY] & THOR_BDSI5_WHY_DRY) && (gRec[TB5_WHY] & ~THOR_BDSI5_WHY_DRY) == (b2n ? 0u : nwhy) && readsSame;
        // a plan call after a dry refusal (as thor_bdsi5_hold would make if ever reached) stores nothing either
        const int pl = thor_bdsi5_plan(&kOps, &m, gRec, PA);
        if (!ok || pl != -1 || !m.attempts.empty()) printf("  b5 dry %s: ret %d attempts %zu why %x state %d\n", what, ret, m.attempts.size(), gRec[TB5_WHY], (int)gRec[TB5_STATE]);
        CHECK(ok && pl == -1 && m.attempts.empty() && m.stores.empty());
        ++dryCases;
    };
    dryCase("good (precheck passes)", fixture());
    {Model m = fixture(); m.reg[{D, 0x134}] = 0x9; dryCase("T44: CDP_CNTL 9", m);}
    {Model m = fixture(); m.mdpOff = true; dryCase("MDP clock off", m);}
    {Model m = fixture(); m.inject[{0, 0xa4}] = 0x80000000u; dryCase("AHB off", m);}
    {Model m = fixture(); m.intfUnread = true; dryCase("INTF_2 unsampled", m);}
    {Model m = fixture(); m.touchState = 0; dryCase("touch", m);}
    for (unsigned r = 2; r < THOR_BDSI5_NRAW; ++r) {Model m = fixture(); m.inject[map[r]] = mRead(&m, map[r].first, map[r].second) ^ 0x00010001u; dryCase("one read", m);}
    struct {uint64_t pa; uint32_t bwhy; uint64_t sealed; uint32_t why;} bufs[] = {
        {0, THOR_BMEM_B5_WHY_CMAP, 0, 0}, {0, THOR_BMEM_B5_WHY_VERIFY, 0, 0}, {PA, THOR_BMEM_B5_WHY_VERIFY, PA, 0}, {0, THOR_BMEM_B5_WHY_NOIMPL, 0, 0},
        {PA, 0, PA + 0x4000, 0}, {PA, 0, 0, 0}, {0xb8800000ull, 0, 0xb8800000ull, 0}, {PA + 0x1000, 0, PA + 0x1000, 0},
        {PA, 0, PA, THOR_BDSI5_WHY_MAP}, {PA, 0, PA, THOR_BDSI5_WHY_GATES}};
    for (auto &b : bufs) dryCase("buffer / pa / window", fixture(), b.pa, b.bwhy, b.sealed, b.why);
    uint32_t seed = 0x7445u;
    for (unsigned i = 0; i < 200u; ++i) {   // random read values on a random subset of the 65 reads
        Model m = fixture();
        for (unsigned r = 0; r < THOR_BDSI5_NRAW; ++r) {seed = seed * 1103515245u + 12345u; if (seed >> 29 == 0u) m.inject[map[r]] = seed;}
        dryCase("random", m);
    }
    CHECK(b2 == 0u);
    // 5 rows: R rows carry every raw value in map order (parsed back), M rows name each failed read with its raw value; T44's refusal
    Model t44 = fixture(); t44.reg[{D, 0x134}] = 0x9;
    const Dry x = begin5(t44, 0);
    CHECK(!x.begin && x.why == 0x400u && gRec[TB5_DETAIL + 1u] == 0x10u && gRec[TB5_RAW + 34u] == 0x9u);
    Emit e; thor_bdsi_rows(gRec, emitRow, &e);
    std::vector<uint32_t> parsed; unsigned rrows = 0, mrows = 0; bool mT44 = false; size_t widest = 0;
    for (auto &row : e.rows) {
        if (row.rfind("[thor bdisp] B5 R i=", 0) == 0) {
            ++rrows; widest = std::max(widest, row.size());
            unsigned i0 = 0, n = 0; CHECK(sscanf(row.c_str(), "[thor bdisp] B5 R i=%u/%u", &i0, &n) == 2 && i0 == parsed.size() && n == THOR_BDSI5_NRAW);
            std::istringstream is(row.substr(row.find('/') + 1)); std::string tok; is >> tok;
            while (is >> tok) parsed.push_back((uint32_t)strtoul(tok.c_str(), nullptr, 16));
        }
        if (row.rfind("[thor bdisp] B5 M ", 0) == 0) {++mrows; widest = std::max(widest, row.size()); mT44 = row == "[thor bdisp] B5 M n=1 36=D134:00000009";}
    }
    bool same = parsed.size() == THOR_BDSI5_NRAW;
    for (unsigned r = 0; same && r < THOR_BDSI5_NRAW; ++r) same = parsed[r] == gReadVals[r];
    CHECK(rrows == 5u && mrows == 1u && mT44 && same && widest < 240u);
    for (auto &row : e.rows) if (row.rfind("[thor bdisp] B5 S", 0) == 0 || row.rfind("[thor bdisp] B5 P", 0) == 0 || row.rfind("[thor bdisp] B5 R", 0) == 0 ||
                                 row.rfind("[thor bdisp] B5 M", 0) == 0) printf("  %s\n", row.c_str());
    {   // dry on the T44 state: same rows plus the DRY why bit; S says st=-1 why=1000400
        Model m = fixture(); m.reg[{D, 0x134}] = 0x9; begin5(m, 1);
        Emit de; thor_bdsi_rows(gRec, emitRow, &de);
        bool s = false; for (auto &row : de.rows) if (row.rfind("[thor bdisp] B5 S st=-1 why=1000400 ", 0) == 0) s = true;
        CHECK(s);
    }
    // 6 non-dry identity with T44: the good run and every single-store fault through the plan hash to the value the T44 header gave
    // (store attempts, admitted store log, guard refusals, sink failures, read count, record words 0..452 = T44's TB5_WORDS_USED).
    // T46: the only intended change is DMA0 +0x134's off word 0 -> 0xf (precheck idle, undo restore). The T44 hash is taken with that one
    // value mapped back to 0 (store (D, 0x134, 0xf) at a THOR_BDSI5_DOWN step -> 0, and the fixture's idle read 0), so every other attempt,
    // log entry, refusal, count and record word must be T44's exactly; the unmapped run is pinned by its own T46 hash.
    uint64_t h = 0xcbf29ce484222325ull, h46 = 0xcbf29ce484222325ull;
    unsigned nf = 0, mapped = 0;
    auto t44v = [&](const std::vector<uint32_t> &a, unsigned j) -> uint32_t {
        if (j == 3u && a.size() >= 4u && a[0] == THOR_BDSI5_DOWN + 11u && a[1] == D && a[2] == 0x134u && a[3] == 0xfu) {++mapped; return 0u;}
        return a[j];
    };
    auto one = [&](Model &m) {
        memset(gRec, 0, sizeof gRec); gK = gRec; gRec[TBD_MODE] = 7; m.sealed = PA;
        const uint32_t st[THOR_BMEM_B5_NST] = {24257u, 0u, 0u, 0u, 0u};
        const int b = thor_bdsi5_begin(&kOps, &m, gRec, &m.g5, 0, 0, PA, m.sealed, st, 0u);
        const uint32_t pl = b ? (uint32_t)thor_bdsi5_plan(&kOps, &m, gRec, m.g5.pa) : 0u;
        h = fnv(h, (uint32_t)b); h46 = fnv(h46, (uint32_t)b);
        if (b) {h = fnv(h, pl); h46 = fnv(h46, pl);}
        for (auto &a : m.attempts) for (unsigned j = 0; j < a.size(); ++j) {h = fnv(h, t44v(a, j)); h46 = fnv(h46, a[j]);}
        for (auto &a : m.log) for (unsigned j = 0; j < a.size(); ++j) {h = fnv(h, t44v(a, j)); h46 = fnv(h46, a[j]);}
        h = fnv(h, m.guardRefused); h = fnv(h, m.hits); h = fnv(h, m.reads);
        h46 = fnv(h46, m.guardRefused); h46 = fnv(h46, m.hits); h46 = fnv(h46, m.reads);
        for (unsigned i = 0; i < 453u; ++i) {h = fnv(h, gRec[i]); h46 = fnv(h46, gRec[i]);}
    };
    {Model m = fixture(); one(m);}
    for (unsigned f = 0; f < gold.size(); ++f) {Model m = fixture(); m.failAt = f; one(m); ++nf;}
    if (h != 0xb54c54dd636aff03ull) printf("  b5 identity: hash %016llx\n", (unsigned long long)h);
    CHECK(nf == 394u && h == 0xb54c54dd636aff03ull && TB5_RN == 453u);
    // 7 ThorBdsi.cpp wiring (the kernel side the model stands in for): dry from the boot arg, begin gets it, 1 only when not dry, the guard
    // and thor_bdsi5_hold refuse in dry mode
    std::ifstream f(gRoot + "/package/ThorBdsi.cpp"); std::stringstream ss; ss << f.rdbuf(); const std::string c = ss.str();
    CHECK(c.find("if (PE_parse_boot_argn(\"thor-b5-dry\", &dry, sizeof dry) && dry) gDry = 1u;") != std::string::npos &&
          c.find("if (thor_bdsi5_begin(&kOps, nullptr, k, &gG5, why, bwhy, pa, sealedPa(), st, gDry) && !gDry) return 1;") != std::string::npos &&
          c.find("(gMode != 3u && gMode != 6u && gMode != 7u) || gDry || w >= THOR_BDSI_W_RW") != std::string::npos &&
          c.find("if (!k || gMode != 7u || gDry || k[TB5_STATE] != 2u) return;") != std::string::npos);
    // 8 T46: DMA0 +0x134 CDP_CNTL idle = 0xf (T45 measured). The T45 device raw rows replayed read for read: every comparison passes (non-dry
    // begin 1, why 0; dry why = DRY only, state -1, no store). The same rows with +0x134 = 0 (the old synthetic idle) refuse with why 0x400
    // and exactly detail bit 36, M row "36=D134:00000000"; and the table: on 0x9 (upstream PRELOAD_AHEAD_64 | ENABLE), off 0xf, the allow-list
    // admits 0x9 and 0xf there and nothing else (0 refused now).
    static const uint32_t t45[THOR_BDSI5_NRAW] = {
        0x00000001, 0x00000001, 0x20070000, 0x00000000, 0xaa20aa02, 0, 0, 0, 0, 0, 0, 0, 0x00000110, 0x00800000, 0x00002100, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0x00000000, 0x80000000, 0x0000000f, 0, 0, 0, 0, 0, 0, 0xf0000000, 0, 0x000f000f, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0};
    unsigned t46 = 0;
    for (unsigned dry : {0u, 1u}) {
        Model m = fixture();
        for (unsigned r = 0; r < THOR_BDSI5_NRAW; ++r) m.inject[map[r]] = t45[r];
        const Dry x = begin5(m, dry);
        bool same = x.rn == THOR_BDSI5_NRAW;
        for (unsigned r = 0; same && r < THOR_BDSI5_NRAW; ++r) same = gRec[TB5_RAW + r] == t45[r];
        const uint32_t dsum = gRec[TB5_DETAIL] | gRec[TB5_DETAIL + 1] | gRec[TB5_DETAIL + 2] | gRec[TB5_DETAIL + 3];
        const bool ok = same && !dsum && m.stores.empty() && m.attempts.empty() &&
                        (dry ? !x.begin && x.why == THOR_BDSI5_WHY_DRY && (int)gRec[TB5_STATE] == -1 : x.begin == 1 && x.why == 0u);
        if (!ok) printf("  b5 T45 replay dry %u: begin %d why %x detail %08x/%08x\n", dry, x.begin, x.why, gRec[TB5_DETAIL], gRec[TB5_DETAIL + 1]);
        CHECK(ok); t46 += ok;
    }
    for (unsigned dry : {0u, 1u}) {
        Model m = fixture();
        for (unsigned r = 0; r < THOR_BDSI5_NRAW; ++r) m.inject[map[r]] = t45[r];
        m.inject[map[34]] = 0u;
        const Dry x = begin5(m, dry);
        Emit ze; thor_bdsi_rows(gRec, emitRow, &ze);
        unsigned mrows0 = 0; bool m0 = false;
        for (auto &row : ze.rows) if (row.rfind("[thor bdisp] B5 M ", 0) == 0) {++mrows0; m0 = row == "[thor bdisp] B5 M n=1 36=D134:00000000";}
        const bool ok = !x.begin && x.why == (0x400u | (dry ? THOR_BDSI5_WHY_DRY : 0u)) && gRec[TB5_DETAIL] == 0u && gRec[TB5_DETAIL + 1u] == 0x10u &&
                        !gRec[TB5_DETAIL + 2u] && !gRec[TB5_DETAIL + 3u] && gRec[TB5_RAW + 34u] == 0u && mrows0 == 1u && m0 && m.stores.empty() &&
                        m.attempts.empty();
        if (!ok) printf("  b5 T46 idle 0 dry %u: begin %d why %x detail %08x/%08x M %u\n", dry, x.begin, x.why, gRec[TB5_DETAIL], gRec[TB5_DETAIL + 1], mrows0);
        CHECK(ok); t46 += ok;
    }
    {   // the plain fixture with +0x134 = 0 refuses too (bit 36 only); with 0xf (the fixture default) the full run passes and restores 0xf
        Model z = fixture(); z.reg[{D, 0x134}] = 0u;
        const Dry x = begin5(z, 0);
        const bool ok0 = !x.begin && x.why == 0x400u && gRec[TB5_DETAIL] == 0u && gRec[TB5_DETAIL + 1u] == 0x10u && z.attempts.empty();
        Model f = fixture();
        const Res r = run(f);
        unsigned on = 0, off = 0, other = 0;
        for (auto &a : f.attempts) if (a[1] == D && a[2] == 0x134u) {
            if (a[0] == THOR_BDSI5_UP + 11u && a[3] == 0x9u) ++on;
            else if (a[0] == THOR_BDSI5_DOWN + 11u && a[3] == 0xfu) ++off;
            else ++other;
        }
        const bool ok1 = r.pass() && on == 1u && off == 1u && !other && f.reg[{D, 0x134}] == 0xfu;
        const bool tab = thor_bdsi5_regs[11][0] == D && thor_bdsi5_regs[11][1] == 0x134u && thor_bdsi5_regs[11][2] == 0x9u && thor_bdsi5_regs[11][3] == 0xfu;
        bool allow = true;
        for (uint32_t v = 0; v < 0x40u; ++v) allow = allow && thor_bdsi_addr_mode(D, 0x134u, v, 7u) == (v == 0x9u || v == 0xfu);
        allow = allow && !thor_bdsi_addr_mode(D, 0x134u, 0x9u, 6u) && !thor_bdsi_addr_mode(D, 0x134u, 0xfu, 6u) && !thor_bdsi_addr_mode(D, 0x134u, 0xbu, 7u);
        if (!ok0 || !ok1 || !tab || !allow) printf("  b5 T46: idle0 %d run %d (on %u off %u other %u) table %d allow %d\n", ok0, ok1, on, off, other, tab, allow);
        CHECK(ok0 && ok1 && tab && allow); t46 += ok0 + ok1 + tab + allow;
    }
    if (h46 != 0xcc02981c70882d0cull) printf("  b5 T46 hash %016llx (T44-mapped stores %u)\n", (unsigned long long)h46, mapped);
    CHECK(t46 == 8u && mapped == 335u && h46 == 0xcc02981c70882d0cull);
    printf("b5 raw: map = read trace (65), %u distinct-value runs, %u single-read detail bits, gated 2 reads; dry: %u cases, 0 stores, %u B2;"
           " T44 identity over good + %u faults; T46 CDP_CNTL idle 0xf: %u/8 (T45 replay passes, idle 0 refuses bit 36)\n",
           distinct, bits, dryCases, b2, nf, t46);
}
static void test() {
    good();
    checks();
    samples();
    faults();
    raw();
}
}  // namespace b5
// ---- T48 round B6 (thor-bdisp=8): mode 7's run with no hold end and no cap, the undo once from a trigger. ----
namespace b6 {
using b5::PA; using b5::fixture; using b5::gold; using b5::goldTear;
constexpr unsigned I = THOR_BDSI_W_I1;
struct Trig {Model *m; uint64_t fireT = ~0ull; uint32_t bits = THOR_BDSI6_R_OFF; uint32_t calls = 0, firstFire = 0; size_t litAttempts = ~(size_t)0;
             int32_t guard[THOR_GUARD_WORDS] = {}; bool useGuard = false; int hookAt = -1; struct thor_bdsi5_run *run = nullptr; int hookRc = 0;
             bool whenLit = false;   // the request arrives only once the lit loop runs (TB6_STATE 2)
             bool hookInLit = false; // the hook arrives during the bring-up / samples (TB6_STATE 1)
};
static uint32_t eSleepNow(Trig *t) {return (uint32_t)(t->m->t / 1000u);}
static void envSleep(void *c, uint32_t ms) {((Trig *)c)->m->t += 1000ull * ms;}
static uint32_t envNow(void *c) {return eSleepNow((Trig *)c);}
static unsigned gB2Polls;   // B2 reads its teardown state (5) only on the 4th poll: the hook must wait for it
static int32_t envB2(void *) {return ++gB2Polls >= 4u ? 5 : 3;}
static uint32_t gRounds;
static uint32_t envRounds(void *) {return ++gRounds;}
static uint32_t why(void *c) {
    Trig *t = (Trig *)c;
    ++t->calls;
    if (t->whenLit && gRec[TB6_STATE] == 2u) thor_bdsi6_request(gRec, t->bits);
    if (t->hookInLit && gRec[TB6_STATE] == 1u && !t->hookRc && t->run) {
        const thor_bdsi6_env e = {envSleep, envNow, envB2, envRounds, t};
        t->hookRc = 100 + thor_bdsi6_hook(t->run, gRec, THOR_BDSI6_R_OFF, &e);
    }
    if (t->hookAt >= 0 && gRec[TB6_STATE] == 2u && !t->hookRc && t->run) {   // the PM thread's hook arrives while the lit thread polls
        const thor_bdsi6_env e = {envSleep, envNow, envB2, envRounds, t};
        t->hookRc = thor_bdsi6_hook(t->run, gRec, THOR_BDSI6_R_RESTART, &e);
    }
    if (t->m->t >= t->fireT) thor_bdsi6_request(gRec, t->bits);
    const uint32_t w = thor_bdsi6_why(gRec, t->useGuard ? t->guard : nullptr, (uint32_t)(t->m->t / 1000000u), (uint32_t)(t->m->t / 1000u));
    if (w && !t->firstFire) t->firstFire = t->calls;
    return w;
}
static thor_bdsi5_run gRun;
struct R {int begin = 0, st = 0; size_t attempts = 0;};
static R run8(Model &m, Trig &t, uint32_t maxPolls = 0u, uint32_t mode6 = 8u) {
    memset(gRec, 0, sizeof gRec); gK = gRec; gRec[TBD_MODE] = 7u; gRec[TB6_MODE] = mode6;
    gB7 = B7Probe(); gB7Count = [&m]() {return m.attempts.size();};
    m.sealed = PA;
    const uint32_t st[THOR_BMEM_B5_NST] = {24257u, 0u, 0u, 0u, 0u};
    R r;
    memset(&gRun, 0x5a, sizeof gRun);
    t.run = &gRun;
    r.begin = thor_bdsi5_begin(&kOps, &m, gRec, &m.g5, 0, 0, PA, m.sealed, st, 0u);
    if (r.begin) r.st = thor_bdsi6_plan(&gRun, &kOps, &m, gRec, m.g5.pa, why, &t, maxPolls);
    r.attempts = m.attempts.size();
    return r;
}
static unsigned undoAttempts(const Model &m) {
    unsigned n = 0;
    for (auto &a : m.attempts) if (a[0] >= THOR_BDSI5_DOWN && a[0] < THOR_BDSI5_DOWN + THOR_BDSI5_NREG) ++n;
    return n;
}
static unsigned tests;
static void lit_until_trigger() {
    // 25 min lit (no 30 s end, no 55 s cap), then a power-off request: the undo once, the attempts are mode 7's exactly.
    Model m = fixture(); Trig t; t.m = &m; t.fireT = 1000000ull + 1500000000ull;
    const R r = run8(m, t);
    const bool same = m.attempts == gold;
    const uint32_t lit = gRec[TB6_LIT_S];
    const bool ok = r.begin == 1 && r.st == 5 && same && (gRec[TB5_FLAGS] & THOR_BDSI5_F_PASS) && !(gRec[TB5_FLAGS] & THOR_BDSI5_F_CAP) &&
                    gRec[TB6_STATE] == 4u && gRec[TB6_ONCE] == 1u && gRec[TB6_DUP] == 0u && gRec[TB6_WHY] == THOR_BDSI6_R_OFF && !m.bad &&
                    m.srcWrites == 2u && m.srcZeroed && !m.srcBad && allTornDown(m) && b4Restored(m) && b5::pipeIdle(m) && lit >= 1400u &&
                    gRec[TB6_SNAPS] >= 23u && gRec[TB6_KEPT] == 12u && gRec[TB6_UNDER] == 0u && gRec[TB5_HOLDS] == 3u;
    if (!ok) printf("  b6 lit: begin %d st %d same %d flags %x state %d once %u dup %u why %x bad %d lit %u snaps %u kept %u under %u\n", r.begin, r.st,
                    same, gRec[TB5_FLAGS], (int)gRec[TB6_STATE], gRec[TB6_ONCE], gRec[TB6_DUP], gRec[TB6_WHY], m.bad, lit, gRec[TB6_SNAPS],
                    gRec[TB6_KEPT], gRec[TB6_UNDER]);
    CHECK(ok); ++tests;
    for (unsigned u = 0; u < THOR_BDSI5_NGRP; ++u) CHECK(thor_bdsi5_undo(gRec, u) == 1u);
    Emit e; thor_bdsi_rows(gRec, emitRow, &e);
    unsigned b6rows = 0; size_t widest = 0;
    for (auto &row : e.rows) if (row.rfind("[thor bdisp] B6 ", 0) == 0) {++b6rows; widest = std::max(widest, row.size()); printf("  %s\n", row.c_str());}
    CHECK(b6rows == 1u + 12u && widest < 240u); ++tests;
    {   // worst case: every B6 word all-ones, 16 H rows
        uint32_t save[THOR_BDSI_WORDS]; memcpy(save, gRec, sizeof save);
        for (unsigned i = TB6_STATE; i < TB6_WORDS_USED; ++i) gRec[i] = 0xffffffffu;
        gRec[TB6_MODE] = 8u; gRec[TB6_KEPT] = THOR_BDSI6_NROW;
        gRowWant = 0; Emit w; thor_bdsi_rows(gRec, emitRow, &w);
        size_t worst = 0; unsigned n = 0;
        for (auto &row : w.rows) if (row.rfind("[thor bdisp] B6 ", 0) == 0) {++n; worst = std::max(worst, row.size());}
        CHECK(n == 1u + THOR_BDSI6_NROW && worst < 240u && gRowWant < 240); ++tests;
        printf("b6 rows: %u rows, worst case %zu (untruncated %d) under 240\n", n, worst, gRowWant);
        memcpy(gRec, save, sizeof save);
    }
    // mode 7 records (TB6_MODE 0) print no B6 row
    {Model z = fixture(); b5::run(z); Emit e7; thor_bdsi_rows(gRec, emitRow, &e7); unsigned n = 0;
     for (auto &row : e7.rows) n += row.rfind("[thor bdisp] B6 ", 0) == 0;
     CHECK(n == 0u); ++tests;}
    printf("b6 lit: %zu stores = mode 7's 394 in order, lit %u s, undo once on power-off\n", m.attempts.size(), lit);
}
static void no_undo_before_hook() {
    // No trigger: after the lit phase and 4000 polls (1000 s) not one undo store, TE still on, SRC0 still the buffer; the snapshots store nothing.
    Model m = fixture(); Trig t; t.m = &m;
    const R r = run8(m, t, 4000u);
    size_t up = 0; while (up < gold.size() && up < m.attempts.size() && m.attempts[up] == gold[up]) ++up;
    const bool ok = r.begin == 1 && m.attempts.size() == goldTear && up == goldTear && undoAttempts(m) == 0u && m.reg[{I, 0}] == 1u &&
                    m.srcWrites == 1u && !m.srcZeroed && gRec[TB6_ONCE] == 0u && gRec[TB6_STATE] == 2u && gRec[TB6_SNAPS] >= 16u &&
                    gRec[TB5_STATE] == 3u && m.log.size() == goldTear;
    if (!ok) printf("  b6 no-undo: attempts %zu (lit %zu) undo %u te %u src %u once %u state %d snaps %u st5 %d\n", m.attempts.size(), (size_t)goldTear,
                    undoAttempts(m), m.reg[{I, 0}], m.srcWrites, gRec[TB6_ONCE], (int)gRec[TB6_STATE], gRec[TB6_SNAPS], (int)gRec[TB5_STATE]);
    CHECK(ok); ++tests;
    // The snapshot alone: reads only (the model's store counters do not move).
    const size_t a0 = m.attempts.size(), l0 = m.log.size(); const unsigned g0 = m.guardRefused;
    uint32_t prev = 0, f1 = 0;
    for (unsigned i = 0; i < 100u; ++i) {m.t += 60000000u; thor_bdsi6_snap(&kOps, &m, gRec, &prev, &f1, i);}
    CHECK(m.attempts.size() == a0 && m.log.size() == l0 && m.guardRefused == g0 && gRec[TB6_KEPT] == THOR_BDSI6_NROW); ++tests;
    // the row cap: the first rows stay (row 0 = snapshot 1), the last slot holds the newest kept one (every 10th: n - 1 divisible by 10)
    {
        const volatile uint32_t *last = gRec + TB6_ROW + THOR_BDSI6_ROW_WORDS * (THOR_BDSI6_NROW - 1u);
        const uint32_t n = gRec[TB6_SNAPS], newest = 1u + 10u * ((n - 1u) / 10u);
        CHECK(gRec[TB6_ROW] == 1u && gRec[TB6_ROW + THOR_BDSI6_ROW_WORDS * 9u] == 10u && last[0] == newest && n > 60u); ++tests;
    }
    gB2Polls = 0;
    // then the hook: the lit thread is not polling here, so after 1 s the hook's fallback runs the undo itself, exactly once
    const thor_bdsi6_env e = {envSleep, envNow, envB2, envRounds, &t};
    const int s1 = thor_bdsi6_hook(&gRun, gRec, THOR_BDSI6_R_OFF, &e);
    const size_t after1 = m.attempts.size();
    const int s2 = thor_bdsi6_hook(&gRun, gRec, THOR_BDSI6_R_RESTART, &e);   // fires twice
    const bool ok2 = s1 == 5 && s2 == 5 && m.attempts == gold && after1 == gold.size() && gRec[TB6_ONCE] == 1u && gRec[TB6_HOOK] == 2u &&
                     (gRec[TB6_WHY] & THOR_BDSI6_R_FALLBACK) && (gRec[TB6_WHY] & THOR_BDSI6_R_OFF) && gRec[TB6_B2] == 0x105u &&
                     gRec[TB6_FLUSH] >= 2u && (gRec[TB6_REQ] & THOR_BDSI6_R_RESTART) && m.srcWrites == 2u && allTornDown(m);
    // and the lit thread's own undo afterwards is refused (counted)
    const int again = thor_bdsi6_undo(&gRun, gRec, THOR_BDSI6_R_OFF);
    if (!ok2 || again) printf("  b6 hook: s1 %d s2 %d attempts %zu once %u hook %u why %x b2 %x flush %u again %d\n", s1, s2, m.attempts.size(),
                              gRec[TB6_ONCE], gRec[TB6_HOOK], gRec[TB6_WHY], gRec[TB6_B2], gRec[TB6_FLUSH], again);
    CHECK(ok2 && !again && gRec[TB6_DUP] == 1u && m.attempts.size() == gold.size()); ++tests;
    printf("b6 no-undo: %zu lit stores, 0 undo stores over 1000 s and 100 snapshots; hook twice -> fallback undo once, B2 down seen, %u log rounds\n",
           (size_t)goldTear, gRec[TB6_FLUSH]);
}
static void races() {
    // The hook arrives while the lit thread polls (inside why): the hook asks; the lit thread sees the request at once and runs the undo; the
    // hook's own fallback is not used. Then a thermal trigger and a second hook find it done. Undo exactly once.
    {
        // (the model runs the hook synchronously inside the lit thread's poll, so the lit thread cannot answer: the hook's fallback runs
        // the undo after 1 s, and the lit thread's own undo call that follows is refused: DUP 1)
        Model m = fixture(); Trig t; t.m = &m; t.hookAt = 1;
        const R r = run8(m, t, 0u);
        (void)r;
        const bool ok = m.attempts == gold && gRec[TB6_ONCE] == 1u && gRec[TB6_STATE] >= 4u && (gRec[TB6_REQ] & THOR_BDSI6_R_RESTART) &&
                        gRec[TB6_DUP] == 1u && (gRec[TB6_WHY] & THOR_BDSI6_R_FALLBACK) && t.hookRc == 5;
        CHECK(ok); ++tests;
        if (!ok) printf("  b6 race hook-in-poll: attempts %zu once %u state %d req %x why %x\n", m.attempts.size(), gRec[TB6_ONCE], (int)gRec[TB6_STATE], gRec[TB6_REQ], gRec[TB6_WHY]);
        t.useGuard = true; t.guard[TGW_FIRED] = 1; t.guard[TGW_STATE] = 3;
        const int u2 = thor_bdsi6_undo(&gRun, gRec, why(&t));
        const thor_bdsi6_env e = {envSleep, envNow, envB2, envRounds, &t};
        thor_bdsi6_hook(&gRun, gRec, THOR_BDSI6_R_OFF, &e);
        CHECK(!u2 && m.attempts == gold && gRec[TB6_DUP] == 2u && (gRec[TB6_REQ] & THOR_BDSI6_R_TRIP) && gRec[TB6_HOOK] == 2u); ++tests;
    }
    // The hook during the bring-up / samples (TB6_STATE 1): it only asks (never undoes mid-sequence); the lit thread stops at its next
    // check (step 0x4002) and runs the undo itself: no fallback bit, no duplicate, every due undo slot once, pipe / B3 at T34.
    {
        Model m = fixture(); Trig t; t.m = &m; t.hookInLit = true;
        run8(m, t);
        const bool ok = t.hookRc >= 100 && gRec[TB5_STEP] == 0x4002u && gRec[TB6_ONCE] == 1u && gRec[TB6_DUP] == 0u &&
                        !(gRec[TB6_WHY] & THOR_BDSI6_R_FALLBACK) && (gRec[TB6_WHY] & THOR_BDSI6_R_OFF) && allTornDown(m) && b5::pipeIdle(m) &&
                        m.reg[{I, 0}] == 0u && !m.bad && m.srcZeroed && !m.srcBad && gRec[TB6_HOOK] == 1u;
        if (!ok) printf("  b6 hook in bring-up: rc %d step %x once %u dup %u why %x\n", t.hookRc, gRec[TB5_STEP], gRec[TB6_ONCE], gRec[TB6_DUP], gRec[TB6_WHY]);
        CHECK(ok); ++tests;
    }
    // Thermal: the guard fired (or its hottest >= its limit) during the lit phase -> undo first, nothing else needed.
    struct {const char *what; int32_t st, fired, mc, hot; uint32_t want;} g[] = {
        {"guard fired", 3, 1, 105000, 0, THOR_BDSI6_R_TRIP}, {"guard state 4", 4, 0, 105000, 0, THOR_BDSI6_R_TRIP},
        {"hottest >= limit", 2, 0, 105000, 105000, THOR_BDSI6_R_HOT}, {"hottest 1 below", 2, 0, 105000, 104999, 0u},
        {"guard off (hot)", 0, 0, 105000, 120000, 0u}};
    unsigned ng = 0;
    for (auto &c : g) {
        Model m = fixture(); Trig t; t.m = &m; t.useGuard = true;
        t.guard[TGW_STATE] = c.st; t.guard[TGW_FIRED] = c.fired; t.guard[TGW_MC] = c.mc; t.guard[TGW_HOT] = c.hot;
        const R r = run8(m, t, c.want ? 0u : 200u);
        (void)r;
        const bool ok = c.want ? (gRec[TB6_WHY] & c.want) && gRec[TB6_ONCE] == 1u && m.attempts.size() < gold.size() + 1u &&
                                 undoAttempts(m) > 0u && allTornDown(m) && m.srcZeroed
                               : gRec[TB6_ONCE] == 0u && undoAttempts(m) == 0u && m.attempts.size() == goldTear;
        if (!ok) printf("  b6 thermal %s: why %x once %u attempts %zu undo %u\n", c.what, gRec[TB6_WHY], gRec[TB6_ONCE], m.attempts.size(), undoAttempts(m));
        CHECK(ok); ++ng; ++tests;
    }
    // Hot from the start: the trigger is seen in the lit phase (before TE or between the samples): undo at once, step 0x4002.
    {
        Model m = fixture(); Trig t; t.m = &m; t.useGuard = true; t.guard[TGW_STATE] = 3; t.guard[TGW_FIRED] = 1;
        const R r = run8(m, t);
        CHECK(r.begin == 1 && gRec[TB5_STEP] == 0x4002u && gRec[TB6_ONCE] == 1u && (gRec[TB6_WHY] & THOR_BDSI6_R_FAIL) && allTornDown(m) &&
              b5::pipeIdle(m) && m.reg[{I, 0}] == 0u && undoAttempts(m) > 0u && m.srcZeroed && !m.srcBad); ++tests;
    }
    // Deadline: thor-b6-undo-at (architectural counter seconds) reached -> undo.
    {
        Model m = fixture(); Trig t; t.m = &m;
        memset(gRec, 0, sizeof gRec);
        gRec[TB6_UNDO_AT] = 0u; CHECK(!thor_bdsi6_why(gRec, nullptr, 100000u, 1u)); ++tests;
        gRec[TB6_UNDO_AT] = 570u; CHECK(!thor_bdsi6_why(gRec, nullptr, 569u, 1u) && thor_bdsi6_why(gRec, nullptr, 570u, 1u) == THOR_BDSI6_R_DEADLINE); ++tests;
    }
    printf("b6 races: hook during the poll -> one undo; thermal %u cases (fired / state / hottest >= limit undo; below / guard off do not); "
           "deadline 570 s\n", ng);
}
static void faults() {
    // Every single store of the mode-8 start sequence (and its undo) refused once: the attempts and the final registers equal mode 7's for the
    // same refusal; a refused undo slot does not stop the rest; SRC0 undo always issued once SRC0 went out.
    unsigned n = 0, same = 0;
    for (unsigned f = 0; f < gold.size(); ++f) {
        Model a = fixture(); a.failAt = f; b5::run(a);
        uint32_t st7 = gRec[TB5_STATE], terr7 = gRec[TB5_TERR];
        Model b = fixture(); b.failAt = f; Trig t; t.m = &b; t.whenLit = true;   // the trigger arrives once the lit loop runs
        run8(b, t);
        const bool ok = b.attempts == a.attempts && b.reg == a.reg && b.hits == 1u && !b.bad && !b.srcBad && gRec[TB5_TERR] == terr7 &&
                        gRec[TB5_STATE] == st7 && gRec[TB6_ONCE] == 1u && gRec[TB6_DUP] == 0u && b.srcWrites == a.srcWrites;
        if (!ok) printf("  b6 fault %u: attempts %zu/%zu reg %d terr %u/%u st %d/%d\n", f, b.attempts.size(), a.attempts.size(), b.reg == a.reg,
                        gRec[TB5_TERR], terr7, (int)gRec[TB5_STATE], (int)st7);
        CHECK(ok); ++n; same += ok;
    }
    ++tests;
    printf("b6 faults: %u single-store failures, %u identical to mode 7 (attempts, registers, terr, state)\n", n, same);
}
static void wiring() {
    std::ifstream f(gRoot + "/package/ThorBdsi.cpp"); std::stringstream ss; ss << f.rdbuf(); const std::string c = ss.str();
    std::ifstream fd(gRoot + "/package/ThorBdisp.cpp"); std::stringstream sd; sd << fd.rdbuf(); const std::string d = sd.str();
    std::ifstream fh(gRoot + "/package/ThorBdsi.h"); std::stringstream sh; sh << fh.rdbuf(); const std::string h = sh.str();
    const auto body = [&](const std::string &t, const char *sig) {
        const size_t a = t.find(sig); if (a == std::string::npos) return std::string();
        const size_t b = t.find("\n}\n", a); return t.substr(a, b == std::string::npos ? std::string::npos : b - a);
    };
    CHECK(c.find("const uint32_t r6 = (gDry ? 1u : 0u) | (PE_parse_boot_argn(\"thor-bmem\", &bmem, sizeof bmem) && bmem ? 2u : 0u) |") != std::string::npos &&
          c.find("registerPrioritySleepWakeInterest(b6Message, nullptr, nullptr)") != std::string::npos &&
          c.find("if (r6) {gDry = 1u;") != std::string::npos && c.find("if (gB6) {b6Run(); return;}") != std::string::npos &&
          c.find("(mode != 7u && mode != 8u && mode != 9u) || k) return 0;") != std::string::npos &&
          d.find("if (gMode == 8u && thor_bdsi5_hold) thor_bdsi5_hold();") != std::string::npos &&
          d.find("mode < 1 || mode > 9 || mode == 4 || mode == 5") != std::string::npos); ++tests;
    // the buffer is never released or rewritten by B6: no ThorBmem entry, no fill / map / unmap in any B6 function
    for (const char *sig : {"static inline int thor_bdsi6_plan(", "static inline int thor_bdsi6_undo(", "static inline int thor_bdsi6_hook(",
                            "static inline uint32_t thor_bdsi6_wait(", "static inline uint32_t thor_bdsi6_snap(", "static inline int thor_bdsi5_finish("}) {
        const std::string b = body(h, sig);
        CHECK(!b.empty() && b.find("thor_bmem") == std::string::npos && b.find("thor_bcard") == std::string::npos && b.find("unmap") == std::string::npos);
    }
    const std::string sn = body(h, "static inline uint32_t thor_bdsi6_snap(");
    const std::string wt = body(h, "static inline uint32_t thor_bdsi6_wait(");
    CHECK(sn.find("store") == std::string::npos && wt.find("store") == std::string::npos); ++tests;
    printf("b6 wiring: hook registered, dry / thor-bmem refuse, ThorBdisp mode 8; B6 bodies touch no buffer, snapshot + wait store nothing\n");
}
// ---- T52 round B7b (thor-bdisp=9): B6's run with the blit started once lit and stopped as the undo starts. The register trace is mode 8's
// exactly (no register write added); the hooks run only in mode 9; the stop comes before the first undo store, once. ----
static void b7() {
    // mode 9 lit 25 min then power-off: the attempts equal mode 8's (= mode 7's gold); start once after the lit phase's last store and
    // before the lit loop; stop once with TB6_STATE 3 (the undo claimed) before its first store
    Model m = fixture(); Trig t; t.m = &m; t.fireT = 1000000ull + 1500000000ull;
    const R r = run8(m, t, 0u, 9u);
    const bool same = m.attempts == gold;
    const bool ok = r.begin == 1 && r.st == 5 && same && gB7.starts == 1 && gB7.stops == 1 && gB7.startAt == (size_t)goldTear &&
                    gB7.startState == 1u && gB7.stopAt == (size_t)goldTear && gB7.stopState == 3u && gB7.stopOnce == 1u && gRec[TB6_ONCE] == 1u &&
                    m.srcWrites == 2u && m.srcZeroed && allTornDown(m);
    if (!ok) printf("  b7 lit: begin %d st %d same %d starts %d stops %d startAt %zu stopAt %zu (lit %zu) state %u/%u\n", r.begin, r.st, same, gB7.starts,
                    gB7.stops, gB7.startAt, gB7.stopAt, (size_t)goldTear, gB7.startState, gB7.stopState);
    CHECK(ok); ++tests;
    // the B7 words are their own: writing all of them changes no B6 / B5 row (layout: TB7 past every B6 word)
    {
        Emit before; thor_bdsi_rows(gRec, emitRow, &before);
        for (unsigned i = 0; i < THOR_BMEM_B7_WORDS; ++i) gRec[TB7 + i] = 0xa5a5a5a5u + i;
        Emit after; thor_bdsi_rows(gRec, emitRow, &after);
        std::vector<std::string> b6a, b6b;
        for (auto &row : before.rows) if (row.rfind("[thor bdisp] B7 ", 0) != 0 && row.rfind("[thor bdisp] B7P ", 0) != 0 &&
                                         row.rfind("[thor bdisp] B7E ", 0) != 0) b6a.push_back(row);   // T56: B7E too   // T54: B7P too
        for (auto &row : after.rows) if (row.rfind("[thor bdisp] B7 ", 0) != 0 && row.rfind("[thor bdisp] B7P ", 0) != 0 &&
                                         row.rfind("[thor bdisp] B7E ", 0) != 0) b6b.push_back(row);   // T56: B7E too
        CHECK(!b6a.empty() && b6a == b6b && TB7 >= TB6_WORDS_USED); ++tests;
    }
    // the B7 row prints in mode 9 only, after the B6 rows, under 240
    {
        for (unsigned i = 0; i < THOR_BMEM_B7_WORDS; ++i) gRec[TB7 + i] = 0xffffffffu;
        gRowWant = 0; Emit e; thor_bdsi_rows(gRec, emitRow, &e);
        unsigned n7 = 0, n6 = 0; size_t worst = 0, at7 = 0, at6 = 0;
        for (size_t i = 0; i < e.rows.size(); ++i) {
            if (e.rows[i].rfind("[thor bdisp] B7 ", 0) == 0) {++n7; worst = std::max(worst, e.rows[i].size()); at7 = i;}
            if (e.rows[i].rfind("[thor bdisp] B6 S ", 0) == 0) {++n6; at6 = i;}
        }
        CHECK(n7 == 1u && n6 == 1u && at7 > at6 && worst < 240u && gRowWant < 240); ++tests;
        // T54: the B7P row (blit load, phases of the longest blit) right after B7, under 240 at every field's widest
        {
            size_t at7p = 0, n7p = 0, w7p = 0;
            for (size_t i = 0; i < e.rows.size(); ++i) if (e.rows[i].rfind("[thor bdisp] B7P ", 0) == 0) {++n7p; at7p = i; w7p = e.rows[i].size();}
            CHECK(n7p == 1u && at7p == at7 + 1u && w7p < 239u);
            printf("b7p row: %zu characters (limit 240)\n", w7p);
        }
        {   // T56: the B7E row (cap, wake-ups, timeouts, latency, priority) right after B7P, under 240
            size_t at7e = 0, n7e = 0, w7e = 0;
            for (size_t i = 0; i < e.rows.size(); ++i) if (e.rows[i].rfind("[thor bdisp] B7E ", 0) == 0) {++n7e; at7e = i; w7e = e.rows[i].size();}
            CHECK(n7e == 1u && at7e == at7 + 2u && w7e < 239u);
            printf("b7e row: %zu characters (limit 240)\n", w7e);
        }
        printf("b7 row: worst %zu (untruncated %d) under 240\n", worst, gRowWant);
        gRec[TB6_MODE] = 8u; Emit e8; thor_bdsi_rows(gRec, emitRow, &e8);
        unsigned m7 = 0; for (auto &row : e8.rows) m7 += row.rfind("[thor bdisp] B7 ", 0) == 0;
        CHECK(m7 == 0u); ++tests;
    }
    // mode 8: no hook at all (B6 unchanged)
    {Model z = fixture(); Trig tz; tz.m = &z; tz.fireT = 1000000ull + 120000000ull; run8(z, tz, 0u, 8u);
     CHECK(gB7.starts == 0 && gB7.stops == 0 && z.attempts == gold); ++tests;}
    // single-store failures: mode 9's trace equals mode 8's; started only when lit; the undo stops it (before its first store)
    {
        unsigned nf = 0, okf = 0;
        for (unsigned f = 0; f < goldTear; f += 7u) {
            Model a = fixture(); a.failAt = f; Trig ta; ta.m = &a; ta.whenLit = true; run8(a, ta, 0u, 8u);
            const auto att8 = a.attempts; const auto reg8 = a.reg;
            Model b = fixture(); b.failAt = f; Trig tb; tb.m = &b; tb.whenLit = true; run8(b, tb, 0u, 9u);
            const bool ok9 = b.attempts == att8 && b.reg == reg8 && gB7.starts <= 1 && gB7.stops == 1 && gB7.stopState == 3u &&
                             (gB7.starts == 0 || gB7.startAt == (size_t)goldTear) && (gB7.starts == 1) == (gRec[TB6_T_LIT_MS] != 0u);
            if (!ok9) printf("  b7 fault %u: attempts %zu/%zu starts %d stops %d\n", f, b.attempts.size(), att8.size(), gB7.starts, gB7.stops);
            ++nf; okf += ok9;
        }
        CHECK(okf == nf); ++tests;
        printf("b7 faults: %u single-store failures, mode 9 trace = mode 8 trace, blit started only when lit, stopped before the undo\n", nf);
    }
    // wiring: ThorBdsi.cpp maps the hooks onto ThorBmem's entries before including the header; mode 9 refuses without legacy-second
    {
        std::ifstream f(gRoot + "/package/ThorBdsi.cpp"); std::stringstream ss; ss << f.rdbuf(); const std::string c = ss.str();
        const size_t st = c.find("#define THOR_BDSI7_START(k) do {if (thor_bmem_b7_start) thor_bmem_b7_start((k) + TB7);} while (0)"),
                     sp = c.find("#define THOR_BDSI7_STOP(k) do {if (thor_bmem_b7_stop) thor_bmem_b7_stop((k) + TB7);} while (0)"),
                     inc = c.find("#include \"ThorBdsi.h\"");
        CHECK(st != std::string::npos && sp != std::string::npos && st < inc && sp < inc &&
              c.find("(b7 && !(PE_parse_boot_argn(\"legacy-second\", &second, sizeof second) && second == 1u) ? THOR_BDSI6_WHY_B7ARG : 0u);") != std::string::npos &&
              c.find("k[TB6_MODE] = b7 ? 9u : 8u;") != std::string::npos); ++tests;
        CHECK(TB7_WORDS_USED <= THOR_BDSI_WORDS); ++tests;
    }
    printf("b7: trace = mode 8, blit start once lit, stop before the undo's first store\n");
}
// ---- Relight (thor-pwr >= 7): sleep, wake, and the bottom panel is lit again, five times. Built against a header without THOR_BDSI8_AGAIN this
// runs the same expectations without the re-arm and fails: that is the fault it was written for. ----
static Model after(const Model &o) {   // the same hardware after the undo; leftovers as in the Db dumps
    Model m = fixture();
    m.reg = o.reg; m.reg.erase({THOR_BDSI_W_DSI, THOR_BDSI_D_RDBK_CTRL});
    m.reg[{THOR_BDSI_W_CTL1, 0x018u}] = 0x80020900u; m.reg[{THOR_BDSI_W_CTL1, 0x110u}] = 2u;
    m.t = o.t + 3600000000ull; m.f1Base = o.f1Base; m.f2 = o.f2; m.sealed = PA; m.gs = o.gs; m.g5 = o.g5;
    return m;
}
static bool again(Model &m, Trig &t) {
    t = Trig(); t.m = &m; t.run = &gRun; t.whenLit = true; t.bits = THOR_BDSI6_R_SLEEP;
    gB7 = B7Probe(); gB7Count = [&m]() {return m.attempts.size();};
#ifdef THOR_BDSI8_AGAIN
    if (thor_bdsi8_next(gRec, 5, 1) != 1 || !thor_bdsi8_rearm(gRec, 7u)) return false;
    m.gs = thor_bdsi_gs();
#endif
    if (!thor_bdsi5_begin(&kOps, &m, gRec, &m.g5, 0, 0, PA, PA, nullptr, 0u)) return false;
    thor_bdsi6_plan(&gRun, &kOps, &m, gRec, m.g5.pa, why, &t, 0u);
    return true;
}
static void relight() {
    Model m = fixture(); Trig t; t.m = &m; t.whenLit = true; t.bits = THOR_BDSI6_R_SLEEP;
    run8(m, t, 0u, 9u);
    CHECK(m.attempts == gold && gRec[TB6_STATE] == 4u);
#ifdef THOR_BDSI8_AGAIN
    CHECK(thor_bdsi8_next(gRec, 5, 1) == -1);   // below level 7: never
    gRec[TBR_ON] = 1u;
#endif
    const size_t one = (goldTear - b5::goldHold) / 3u;
    std::vector<std::vector<uint32_t>> want(gold.begin(), gold.begin() + (long)(b5::goldHold + one));
    want.insert(want.end(), gold.begin() + goldTear, gold.end());
    unsigned good = 0;
    for (unsigned n = 1; n <= 5u; ++n) {
        (gRec + TB7)[B7W_ONCE] = (gRec + TB7)[B7W_STOP] = 1u; (gRec + TB7)[B7W_STATE] = 2u;   // as the ended blit thread leaves them
        Model q = after(m);
        const bool went = again(q, t);
        const bool ok = went && q.attempts == want && gRec[TB5_HOLDS] == 1u && gRec[TB5_STATE] == 5u && gRec[TB6_ONCE] == 1u && !gRec[TB6_DUP] &&
                        gB7.starts == 1 && gB7.stops == 1 && !(gRec + TB7)[B7W_ONCE] && !(gRec + TB7)[B7W_STOP] && !q.bad && !q.srcBad && q.srcZeroed &&
                        !q.guardRefused && allTornDown(q) && b4Restored(q);
        if (!ok) printf("  relight %u: went %d why %x detail stores %zu/%zu st5 %d step %x\n", n, went, gRec[TB5_WHY], q.attempts.size(), want.size(),
                        (int)gRec[TB5_STATE], gRec[TB5_STEP]);
        CHECK(ok); good += ok;
        m = q;
    }
    ++tests;
#ifdef THOR_BDSI8_AGAIN
    static uint32_t keep[THOR_BDSI_WORDS]; memcpy(keep, gRec, sizeof keep);
    const auto back = [&]() {memcpy(gRec, keep, sizeof keep);};
    CHECK(gRec[TBR_N] == 5u && thor_bdsi8_next(gRec, 5, 1) == 1 && thor_bdsi8_next(gRec, 5, 0) == 0);
    gRec[TBR_ASLEEP] = 1u; CHECK(thor_bdsi8_next(gRec, 5, 1) == 0 && !thor_bdsi8_rearm(gRec, 1u) && gRec[TB6_ONCE] == 1u && gRec[TBR_N] == 5u); back();
    (gRec + TB7)[B7W_STATE] = 1u; CHECK(thor_bdsi8_next(gRec, 5, 1) == 0); back();
    gRec[TB6_STATE] = 3u; CHECK(thor_bdsi8_next(gRec, 5, 1) == 0); back();
    for (uint32_t b : {THOR_BDSI6_R_OFF, THOR_BDSI6_R_RESTART, THOR_BDSI6_R_TRIP, THOR_BDSI6_R_HOT, THOR_BDSI6_R_DEADLINE}) {
        gRec[TB6_REQ] |= b; CHECK(thor_bdsi8_next(gRec, 5, 1) == -1 && gRec[TBR_WHY] == 1u && !thor_bdsi8_rearm(gRec, 1u) && gRec[TB6_ONCE] == 1u); back();
    }
    for (int32_t b2 : {0, 4, -20, -34}) {CHECK(thor_bdsi8_next(gRec, b2, 1) == -1); back();}
    gRec[TB5_TERR] = 1u; CHECK(thor_bdsi8_next(gRec, 5, 1) == -1 && gRec[TBR_WHY] == 8u); back();
    gRec[TB5_STATE] = (uint32_t)-2; gRec[TB5_STEP] = 0x4001u; CHECK(thor_bdsi8_next(gRec, 5, 1) == -1);
    gRec[TB5_STEP] = 0x4002u; CHECK(thor_bdsi8_next(gRec, 5, 1) == 1); back();
    gRec[TB6_STATE] = 1u; gRec[TB6_ONCE] = 0u; CHECK(thor_bdsi8_next(gRec, -34, 1) == -1 && gRec[TB6_STATE] == ~0u && gRec[TB6_ONCE] == 1u); back();
    // a trigger between the re-arm and the first power: nothing is powered; sleep: lit after the wake, power-off: never
    CHECK(thor_bdsi8_rearm(gRec, 1u) && !thor_bdsi8_cancel(gRec) && gRec[TB6_STATE] == 1u);
    gRec[TBR_ASLEEP] = 1u; gRec[TB6_REQ] |= THOR_BDSI6_R_SLEEP;
    CHECK(thor_bdsi8_cancel(gRec) && gRec[TB6_STATE] == 4u && gRec[TB6_ONCE] == 1u && thor_bdsi8_next(gRec, 5, 1) == 0);
    gRec[TBR_ASLEEP] = 0u; {Model q = after(m); Trig u; CHECK(again(q, u) && q.attempts == want);} back();
    CHECK(thor_bdsi8_rearm(gRec, 1u)); gRec[TB6_REQ] |= THOR_BDSI6_R_OFF; CHECK(thor_bdsi8_cancel(gRec) && thor_bdsi8_next(gRec, 5, 1) == -1 && gRec[TBR_WHY] == 1u); back();
    // only the exact leftovers pass, and only on a relight
    struct {unsigned w; uint32_t off, v;} odd[] = {{THOR_BDSI_W_CTL1, 0x018u, 0x80020901u}, {THOR_BDSI_W_CTL1, 0x110u, 6u}, {THOR_BDSI_W_CTL1, 0x0e4u, 2u},
                                                   {THOR_BDSI_W_DMA0, 0x014u, (uint32_t)PA}, {THOR_BDSI_W_DSI, THOR_BDSI_D_INTR, 0x8a20aa02u},
                                                   {THOR_BDSI_W_DMA0, 0x134u, 9u}, {THOR_BDSI_W_DSI, THOR_BDSI_D_CTRL, 1u}};
    for (auto &x : odd) {
        Model q = after(m); q.inject[{x.w, x.off}] = x.v; Trig u;
        CHECK(!again(q, u) && q.attempts.empty() && gRec[TB5_WHY]);
        thor_bdsi8_refused(gRec); CHECK(gRec[TB6_STATE] == ~0u && thor_bdsi8_next(gRec, 5, 1) == -1); back();
    }
    {Model q = after(m); memset(gRec, 0, sizeof gRec); gRec[TBD_MODE] = 7u;   // a first start with the leftovers: refused as before
     CHECK(!thor_bdsi5_begin(&kOps, &q, gRec, &q.g5, 0, 0, PA, PA, nullptr, 0u) && q.attempts.empty()); back();}
    // a refused store in the undo of a relight: no further one
    {Model q = after(m); q.failAt = (unsigned)want.size() - 3u; Trig u; CHECK(again(q, u) && gRec[TB5_TERR] && thor_bdsi8_next(gRec, 5, 1) == -1); back();}
    // sleep comes back during the lit phase: undone at 0x4002, and the next wake lights it
    {Model q = after(m); Trig u; CHECK(thor_bdsi8_next(gRec, 5, 1) == 1 && thor_bdsi8_rearm(gRec, 1u)); q.gs = thor_bdsi_gs();
     CHECK(thor_bdsi5_begin(&kOps, &q, gRec, &q.g5, 0, 0, PA, PA, nullptr, 0u)); u.m = &q; u.fireT = 0; u.bits = THOR_BDSI6_R_SLEEP;
     thor_bdsi6_plan(&gRun, &kOps, &q, gRec, q.g5.pa, why, &u, 0u);
     CHECK(gRec[TB5_STEP] == 0x4002u && allTornDown(q) && q.srcZeroed); Model z = after(q); CHECK(again(z, u) && z.attempts == want); back();}
    {gRowWant = 0; for (unsigned i = TBR_ON; i < TBR_WORDS_USED; ++i) gRec[i] = ~0u; Emit e; thor_bdsi_rows(gRec, emitRow, &e); unsigned n = 0;
     for (auto &r : e.rows) n += r.rfind("[thor bdisp] B8 ", 0) == 0;
     CHECK(n == 1u && gRowWant < 240); back();}
    std::ifstream f(gRoot + "/package/ThorBdsi.cpp"); std::stringstream ss; ss << f.rdbuf(); const std::string c = ss.str();
    const size_t slp = c.find("k + TBR_ASLEEP), 1u"), hook = c.find("thor_bdsi6_hook(&gRun");
    CHECK(slp != std::string::npos && slp < hook && c.find("gGs = thor_bdsi_gs();") != std::string::npos && c.find("thor_bpwr_rearm()) return 1;") != std::string::npos);
    CHECK(c.find("if (!thor_bdsi8_cancel(k)) break;") != std::string::npos);
    const size_t look = c.find("(void)b6Why(nullptr);"), ask = c.find("const int n = thor_bdsi8_next(");
    CHECK(look != std::string::npos && ask != std::string::npos && look < ask);   // too hot while down: not powered again
#endif
    printf("relight: %u of 5 sleep / wake rounds lit the bottom panel again\n", good);
}
static void test() {
    lit_until_trigger();
    no_undo_before_hook();
    races();
    faults();
    wiring();
    b7();
    relight();
    printf("b6: %u checks groups\n", tests);
}
}  // namespace b6
static void test_b4_verdict() {
    Model m; m.mode = 6; runPlan(m);
    static uint32_t good[THOR_BDSI_WORDS];
    memcpy(good, gRec, sizeof good);
    uint32_t v[TB4V_WORDS];
    thor_bdsi4_verdict(good, v);
    CHECK(v[TB4V_PASS] == 1u);
    unsigned n = 0;
    auto broken = [&](const char *what, unsigned field, void (*f)(uint32_t *)) {
        static uint32_t r[THOR_BDSI_WORDS];
        memcpy(r, good, sizeof r);
        f(r);
        uint32_t w[TB4V_WORDS];
        thor_bdsi4_verdict(r, w);
        if (w[TB4V_PASS] || (field && w[field])) printf("  b4c verdict: %s not caught\n", what);
        CHECK(w[TB4V_PASS] == 0u && (!field || w[field] == 0u));
        ++n;
    };
    broken("B4c state 3 (hold not finished)", 0, [](uint32_t *r) {r[TB4_STATE] = 3u;});
    CHECK(THOR_BDSI4_LIT_CAP_US <= 55000000u);                                          // Q6-5: lit <= 60 s, cap held under 55 s
    broken("lit 56 s (past the 55 s cap)", TB4V_LIT, [](uint32_t *r) {r[TB4_LIT_US] = 56000000u;});
    broken("ACK error at H1", TB4V_ERR, [](uint32_t *r) {r[TB4_H + THOR_BDSI4_H_WORDS * 1u + TB4H_ACK] = 0x10000u;});
    broken("FIFO underflow at H2", TB4V_ERR, [](uint32_t *r) {r[TB4_H + THOR_BDSI4_H_WORDS * 2u + TB4H_FIFO] |= 0x8u;});
    broken("INTF_2 stopped at H1", TB4V_INTF2, [](uint32_t *r) {uint32_t *x = r + TB4_H + THOR_BDSI4_H_WORDS * 1u; x[TB4H_F2B] = x[TB4H_F2A];});
    broken("INTF_1 at 30 Hz at H0", TB4V_HZ1, [](uint32_t *r) {uint32_t *x = r + TB4_H; x[TB4H_F1B] = x[TB4H_F1A] + 6u;});
    broken("touch failed frame at H1", TB4V_TOUCH, [](uint32_t *r) {r[thor_bdsi_touch_at(3u) + 3u] = 1u;});
    broken("touch left its loop at H2", TB4V_TOUCH, [](uint32_t *r) {r[thor_bdsi_touch_at(4u) + 1u] = 3u;});
    broken("11 not done (init packet)", TB4V_DCS, [](uint32_t *r) {r[TB4_D + THOR_BDSI_D_WORDS * thor_bdsi4_dslot(6u) + THOR_BDSI_DR_RES] &= ~THOR_BDSI_DR_DONE;});
    broken("29 never sent", TB4V_DCS, [](uint32_t *r) {r[TB4_D + THOR_BDSI_D_WORDS * thor_bdsi4_dslot(0u)] = 0u;});
    broken("mode 3 record", 0, [](uint32_t *r) {r[TBD_MODE] = 3u;});
    broken("mode 4 record (retired B4)", 0, [](uint32_t *r) {r[TBD_MODE] = 4u;});
    broken("mode 5 record (retired B4b)", 0, [](uint32_t *r) {r[TBD_MODE] = 5u;});
    broken("B3 PLL lock flag lost (B3 verdict fails alone)", 0, [](uint32_t *r) {r[TBD_FLAGS] &= ~THOR_BDSI_F_LOCK;});
    {   // mode 6 B3 pm: the 0A before (slot 1) must show sleep-out and display-on clear; either set fails B3's pm and pass
        for (uint32_t pm : {0x18u, 0x0cu}) {
            static uint32_t r[THOR_BDSI_WORDS];
            memcpy(r, good, sizeof r);
            r[TBD_D + THOR_BDSI_D_WORDS * THOR_BDSI_PKT_BEFORE + THOR_BDSI_DR_RDBK] = 0x21000000u | pm << 16;
            uint32_t w3[TBDV_WORDS], w[TB4V_WORDS];
            thor_bdsi_verdict(r, w3); thor_bdsi4_verdict(r, w);
            CHECK(w3[TBDV_PM] == 0u && w3[TBDV_PASS] == 0u && w[TB4V_PASS] == 0u);
        }
    }
    {   // 0A 0x98 at every hold sample (T38/T39): pm 0, informational, pass stays 1
        static uint32_t r[THOR_BDSI_WORDS];
        memcpy(r, good, sizeof r);
        for (unsigned h = 0; h < 3u; ++h) r[TB4_D + THOR_BDSI_D_WORDS * (4u + h) + THOR_BDSI_DR_RDBK] = 0x21980000u;
        uint32_t w[TB4V_WORDS];
        thor_bdsi4_verdict(r, w);
        CHECK(w[TB4V_PM] == 0u && w[TB4V_PASS] == 1u);
    }
    printf("b4c verdict: good record passes, %u single-field breaks fail, 0A 0x98 is pm=0 only\n", n);
}
static void test_b4_rows() {
    Model m; m.mode = 6; runPlan(m);
    Emit e;
    thor_bdsi_rows(gRec, emitRow, &e);
    unsigned b4 = 0; bool v = false;
    for (auto &r : e.rows) {CHECK(r.find("B4b") == std::string::npos); if (r.rfind("[thor bdisp] B4c ", 0) == 0) {++b4; if (r.rfind("[thor bdisp] B4c V pass=1 ", 0) == 0) v = true;}}
    CHECK(b4 == 1u + 2u + THOR_BDSI4_ND + 3u + 1u && v);
    static uint32_t big[THOR_BDSI_WORDS];
    for (unsigned i = 0; i < THOR_BDSI_WORDS; ++i) big[i] = 0xffffffffu;
    big[TBD_STATE] = (uint32_t)-2147483647; big[TBD_MODE] = 6u; big[TB4_STATE] = (uint32_t)-2147483647;
    Emit w; gRowWant = 0;
    thor_bdsi_rows(big, emitRow, &w);
    CHECK(w.widest + 1 <= 240 && gRowWant + 1 <= 240);
    for (auto &r : e.rows) if (r.rfind("[thor bdisp] B4c H0", 0) == 0 || r.rfind("[thor bdisp] B4c V", 0) == 0 || r.rfind("[thor bdisp] B4c S", 0) == 0) printf("  %s\n", r.c_str());
    printf("b4c rows: %u B4c rows, worst case %zu under 240\n", b4, w.widest);
}

int main(int argc, char **argv) {
    const char *b0 = "package/tests/thor-bdisp/b0-dsi0.txt";
    const char *emit = nullptr;
    std::string intf1 = "package/tests/thor-bdisp/b0-intf1.txt";
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--root") && i + 1 < argc) gRoot = argv[++i];
        else if (!strcmp(argv[i], "--emit") && i + 1 < argc) emit = argv[++i];
        else if (!strcmp(argv[i], "--intf1") && i + 1 < argc) intf1 = argv[++i];
        else b0 = argv[i];
    }
    test_b0(b0);
    test_values();
    test_list();
    test_dcs();
    test_guard();
    test_plan();
    test_verdict();
    test_rows(emit);
    if (intf1.rfind("package/", 0) == 0) intf1 = gRoot + "/" + intf1;
    test_b4_values(b0, intf1.c_str());
    test_b4_guard();
    test_b4_plan();
    test_b4_verdict();
    test_b4_rows();
    b5::test();
    b6::test();
    printf("%s: %d failure(s)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
