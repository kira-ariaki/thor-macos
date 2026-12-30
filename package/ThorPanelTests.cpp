// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorPanel.h on a model of two DSI controllers and two panels. Build: c++ -std=c++17 -I package package/ThorPanelTests.cpp
#include <stdio.h>
#include <string.h>
#include <vector>
#include "ThorPanel.h"
static int failures;
#define CHECK(x) do {if (!(x)) {++failures; printf("FAIL %d: %s\n", __LINE__, #x);}} while (0)
struct Panel {bool on = true, awake = true; uint32_t wokeAt = 0, sleptAt = 0;};
struct Model {
    uint32_t reg[THOR_PANEL_NWIN][256] = {}; std::vector<uint32_t> fifo[2]; Panel panel[2]; std::vector<uint32_t> log;
    uint32_t t = 0, level = 4, refused = 0, held = 0, avail = 3, sends = 0; uint64_t failMask = 0; bool lit = false, early = false, badMode = false;
    uint32_t start[THOR_PANEL_NWIN][256], frames = 100, frameT = 0; int stuckOn = 0; bool lanesBusy = false, noHalt = false, noFrames = false, phyStuck = false; uint32_t len[2] = {}, bl[2] = {};
    Model() {
        for (int w = 0; w < 2; ++w) {
            reg[w][0] = TPN_HW_V2_7; reg[w][TPN_CTRL / 4] = w ? 0x1f3 : 0x1f5; reg[w][TPN_INTR / 4] = 0xaa20aa02;
            reg[w][TPN_DMA_CTRL / 4] = 0x14000000; reg[w][TPN_TRIG_CTRL / 4] = w ? 0x80001004 : 0x80000000;
        }
        reg[0][TPN_LANE_CTRL / 4] = TPN_LANE_FORCE; reg[THOR_PANEL_W_PHY][TPP_LANE_CTRL1 / 4] = TPP_CLK_CONT;
        for (uint32_t o : {0x08u, 0x34u, 0x30u, 0x3cu, TPC_AHB, TPC_MDP}) reg[THOR_PANEL_W_CC][o / 4] = 1;
        reg[THOR_PANEL_W_CTL][TPT_INTF_ACTIVE / 4] = 4;
        uint32_t *i = reg[THOR_PANEL_W_INTF];
        i[TPI_TEAR_ON / 4] = 1; i[TPI_SYNC / 4] = TPI_SYNC_WORD; i[TPI_START_POS / 4] = i[TPI_LINE / 4] = 1920; i[TPI_AUTO / 4] = TPI_AUTO_WORD;
        memcpy(start, reg, sizeof reg);
    }
    bool clocks() {for (uint32_t o : {0x08u, 0x34u, 0x30u, 0x3cu}) if (reg[THOR_PANEL_W_CC][o / 4] != 1) return false; return true;}
    void run() {   // frames go out on the panel's TE
        const uint32_t *i = reg[THOR_PANEL_W_INTF];
        const uint32_t n = (t - frameT) / 8333u; frameT += n * 8333u;
        if ((i[TPI_AUTO / 4] >> 31) && i[TPI_SYNC / 4] == TPI_SYNC_WORD && panel[0].awake && clocks() && !noFrames) frames += n;
    }
    bool restored() {return !memcmp(start, reg, sizeof reg) && !held;}
};
static uint32_t rd(void *c, unsigned w, uint32_t o) {
    Model &m = *static_cast<Model *>(c);
    if (w == THOR_PANEL_W_INTF && o == TPI_FRAMES) {m.run(); return m.frames;}
    if (!w && o == TPN_LANE_STATUS) return 0x1f0fu | (m.reg[0][TPN_LANE_CTRL / 4] || m.reg[THOR_PANEL_W_PHY][TPP_LANE_CTRL1 / 4] || m.lanesBusy ? 0u : 0x10u);
    return m.reg[w][o / 4];
}
static int wr(void *c, unsigned w, uint32_t o, uint32_t v) {
    Model &m = *static_cast<Model *>(c);
    if (!thor_panel_store_ok(m.level, w, o, v)) {++m.refused; return 0;}
    if (w > 1 || o == TPN_LANE_CTRL) {
        m.run();
        if (w == THOR_PANEL_W_CC) {
            const bool idle = !(m.reg[THOR_PANEL_W_INTF][TPI_AUTO / 4] >> 31) && !m.reg[0][TPN_LANE_CTRL / 4] && !m.reg[THOR_PANEL_W_PHY][TPP_LANE_CTRL1 / 4];
            if (!v && !idle) m.badMode = true;                                   // a branch stopped under a running lane
            if (v ? m.stuckOn > 0 && m.stuckOn-- : m.noHalt) return 1;
            m.reg[w][o / 4] = v ? 1u : TPC_OFF;
        } else if (w == THOR_PANEL_W_PHY) {
            if (m.reg[0][TPN_LANE_CTRL / 4]) m.badMode = true;                   // Linux: the PHY first on the way up, so last on the way down
            if (!v || !m.phyStuck) m.reg[w][o / 4] = v;
        } else if (w == THOR_PANEL_W_CTL) {if (!m.clocks()) m.badMode = true; if (m.panel[0].awake) ++m.frames;}
        else m.reg[w][o / 4] = v;
        return 1;
    }
    CHECK(m.held == 1u << w);
    if (!w && !m.clocks()) m.badMode = true;                                     // a packet without clocks
    if (o == TPN_INTR) {m.reg[w][o / 4] = (v & 0xaaaaaaaa) | (m.reg[w][o / 4] & 0x55555555 & ~v); return 1;}
    if (o == TPN_TPG_FIFO) {m.fifo[w].push_back(v); return 1;}
    if (o == TPN_FIFO_RESET) {if (v) m.fifo[w].clear(); return 1;}
    if (o == TPN_DMA_LEN) {m.len[w] = v; return 1;}
    if (o != TPN_TRIG_DMA) {m.reg[w][o / 4] = v; return 1;}
    const bool fail = m.failMask >> m.sends++ & 1u;
    const bool wide = !m.fifo[w].empty() && (m.fifo[w][0] >> 16 & 0xff) == 0x39;
    const uint32_t cmd = m.fifo[w].empty() ? 0 : wide ? m.fifo[w][1] & 0xff : m.fifo[w][0] & 0xff;
    if (m.reg[w][TPN_TPG_CTRL / 4] != TPN_TPG_ON || m.fifo[w].size() != 2 || m.len[w] != ((m.fifo[w][0] >> 16 & 0xff) == 0x39 ? 8u : 4u) || (w && m.reg[w][1] != 0x1f7)) m.badMode = true;
    if (((m.reg[w][TPN_DMA_CTRL / 4] >> 26 & 1u) == 0) != (!w && (cmd == 0x28 || cmd == 0x10 || cmd == 0x51))) m.badMode = true;
    if (fail) return 1;                                   // the packet is lost
    m.log.push_back(w << 8 | cmd); m.reg[w][TPN_INTR / 4] |= 1u;
    Panel &p = m.panel[w];
    if (cmd == 0x51) {const uint32_t x = m.fifo[w][1]; CHECK(m.fifo[w][0] == 0xc0390003 && x >> 24 == 0xff && p.on && p.awake); m.bl[w] = w ? (x >> 8 & 0xffff) : (x >> 8 & 0xff) << 8 | (x >> 16 & 0xff);}
    if (cmd == 0x28) p.on = false;
    if (cmd == 0x10) {if (p.on || m.t - p.wokeAt < 120000) m.early = true; p.awake = false; p.sleptAt = m.t;}
    if (cmd == 0x11) {if (m.t - p.sleptAt < 120000) m.early = true; p.awake = true; p.wokeAt = m.t;}
    if (cmd == 0x29) {if (!p.awake || m.t - p.wokeAt < 120000) m.early = true; else p.on = true;}
    return 1;
}
static uint32_t now(void *c) {return static_cast<Model *>(c)->t;}
static void slp(void *c, uint32_t us) {static_cast<Model *>(c)->t += us;}
static int enter(void *c, unsigned p) {Model &m = *static_cast<Model *>(c); if (!(m.avail >> p & 1)) return 0; CHECK(!m.held); m.held = 1u << p; return 1;}
static void leave(void *c, unsigned p) {Model &m = *static_cast<Model *>(c); CHECK(m.held == 1u << p); m.held = 0;}
static int lit(void *c) {return static_cast<Model *>(c)->lit;}
static thor_panel_io io(Model &m) {return {rd, wr, now, slp, enter, leave, lit, &m};}
static bool bothOn(const Model &m) {return m.panel[0].on && m.panel[0].awake && m.panel[1].on && m.panel[1].awake;}

static void cycles() {
    for (uint32_t level : {2u, 4u, 5u}) {
        Model m; m.level = level; m.t = 1000000; thor_panel s; thor_panel_init(&s, level); const thor_panel_io o = io(m);
        for (int i = 0; i < 3; ++i) {
            CHECK(thor_panel_off(&s, &o, 3)); CHECK(!m.panel[0].on && !m.panel[1].on && m.panel[0].awake == (level == 2));
            CHECK(s.dark == 3 && m.restored()); CHECK(thor_panel_off(&s, &o, 3));   // again: nothing
            CHECK(thor_panel_gate(&s, &o) == (level == 5) && m.clocks() == (level != 5)); CHECK(!thor_panel_gate(&s, &o));
            slp(&m, 5000000);
            CHECK(thor_panel_on(&s, &o, 3)); CHECK(bothOn(m) && !s.dark && !s.slept && m.restored());
        }
        const std::vector<uint32_t> two = {0x029, 0x129, 0x028, 0x128, 0x029, 0x129}, four = {0x029, 0x129, 0x028, 0x128, 0x010, 0x110, 0x011, 0x111, 0x029, 0x129};
        const std::vector<uint32_t> &want = level == 2 ? two : four;
        CHECK(std::vector<uint32_t>(m.log.begin(), m.log.begin() + want.size()) == want);
        CHECK(!m.refused && !m.early && !m.badMode && s.offs == 3 && s.ons == 3 && !s.fails);
    }
}
// The clocks: every way the stop can go wrong leaves them running, and both panels come back with the refresh on.
static void clocks() {
    for (int k = 0; k < 11; ++k) {
        Model m; m.level = 5; m.t = 1000000; thor_panel s; thor_panel_init(&s, 5); const thor_panel_io o = io(m);
        CHECK(!thor_panel_gate(&s, &o) && !s.clk_why);                           // lit: nothing
        CHECK(thor_panel_off(&s, &o, 3));
        uint32_t why = THOR_CLK_WORDS;
        if (k == 0) m.reg[THOR_PANEL_W_INTF][TPI_AUTO / 4] = 0x80000002;
        if (k == 1) m.reg[THOR_PANEL_W_CC][0x30 / 4] = 3;
        if (k == 2) m.reg[THOR_PANEL_W_CC][TPC_MDP / 4] = TPC_OFF;
        if (k == 3) {m.reg[THOR_PANEL_W_INTF][TPI_LINE / 4] = 7; why = THOR_CLK_DRAIN;}
        if (k == 4) {m.reg[0][TPN_STATUS0 / 4] = 4; why = THOR_CLK_DRAIN;}
        if (k == 5) {m.lanesBusy = true; why = THOR_CLK_LANES;}
        if (k == 6) {m.noHalt = true; why = THOR_CLK_HALT;}
        if (k == 7) {CHECK(thor_panel_gate(&s, &o)); m.stuckOn = 9; why = THOR_CLK_ON;}
        if (k == 8) {CHECK(thor_panel_gate(&s, &o)); m.noFrames = true; why = THOR_CLK_FRAMES;}
        if (k == 9) {CHECK(thor_panel_gate(&s, &o)); m.phyStuck = true; why = THOR_CLK_ON;}
        if (k == 10) m.reg[THOR_PANEL_W_PHY][TPP_LANE_CTRL1 / 4] = 0x20;      // not the word found in the dumps: nothing written
        if (k < 7 || k == 10) {CHECK(!thor_panel_gate(&s, &o) && s.clk_why == why && !s.clk_off); if (k != 1) CHECK(m.clocks());}
        if (k < 3 || k == 10) {CHECK(!s.rf_off && !m.refused && m.sends == s.sent); memcpy(m.reg, m.start, sizeof m.reg); m.reg[1][1] = 0x1f3;}
        if (k == 3) m.reg[THOR_PANEL_W_INTF][TPI_LINE / 4] = 1920;
        if (k == 4) m.reg[0][TPN_STATUS0 / 4] = 0;
        int n = 0;
        while (!thor_panel_on(&s, &o, 3) && ++n < 40) {if (k == 8) CHECK(bothOn(m)); if (n == 6) m.noFrames = m.phyStuck = false; slp(&m, 1000000);}
        CHECK(n < 40 && bothOn(m) && m.restored() && !m.badMode && !m.early && !m.refused);
        if (k >= 7 && k < 10) CHECK(n && s.clk_why == why);
        const uint32_t f = rd(&m, THOR_PANEL_W_INTF, TPI_FRAMES); slp(&m, 100000); CHECK(rd(&m, THOR_PANEL_W_INTF, TPI_FRAMES) - f >= 10);
        CHECK(thor_panel_off(&s, &o, 3) && !thor_panel_gate(&s, &o) && m.clocks());   // not again this boot
        CHECK(thor_panel_on(&s, &o, 3) && bothOn(m));
    }
}
// Every combination of lost packets in the first 12 sends: both panels are lit again in the end, registers as found.
static void lost() {
    for (uint64_t mask = 0; mask < 4096; ++mask) {
        Model m; m.t = 1000000; m.failMask = mask; thor_panel s; thor_panel_init(&s, 4); const thor_panel_io o = io(m);
        thor_panel_off(&s, &o, 3); CHECK(m.restored());
        int n = 0; while (!thor_panel_on(&s, &o, 3) && ++n < 40) slp(&m, 1000000);
        CHECK(n < 40 && bothOn(m) && m.restored() && !m.early);
        if (mask & 1) CHECK((s.bad & 1) && s.disabled);                    // the proof was lost: the top never went dark
        if ((mask & 3) == 0 && (mask & 0x3c)) {CHECK(s.disabled); const uint32_t sent = s.sent; CHECK(!thor_panel_off(&s, &o, 3) && s.sent == sent);}
    }
}
static void edges() {
    {Model m; m.t = 1000000; m.lit = true; thor_panel s; thor_panel_init(&s, 4); const thor_panel_io o = io(m);   // asked on during the off: no sleep-in
     CHECK(thor_panel_off(&s, &o, 3) && !s.slept && m.panel[0].awake); CHECK(thor_panel_on(&s, &o, 3) && bothOn(m));}
    {Model m; m.t = 1000000; thor_panel s; thor_panel_init(&s, 4); thor_panel_io o = io(m);   // bottom not lit by its owner
     m.avail = 1; CHECK(thor_panel_off(&s, &o, 1) && m.panel[1].on && !m.panel[0].on); CHECK(thor_panel_on(&s, &o, 1));}
    {Model m; m.t = 1000000; thor_panel s; thor_panel_init(&s, 4); thor_panel_io o = io(m);   // bottom taken down while dark
     CHECK(thor_panel_off(&s, &o, 3)); m.avail = 1; CHECK(thor_panel_on(&s, &o, 1) && !s.dark && m.panel[0].on);}
    {Model m; m.t = 1000000; m.reg[0][1] = 0x1f1; thor_panel s; thor_panel_init(&s, 4); const thor_panel_io o = io(m);   // unknown state: no store
     CHECK(!thor_panel_off(&s, &o, 3) && s.bad == 1 && s.disabled && !s.dark && bothOn(m));}
    {Model m; m.t = 1000000; m.reg[1][TPN_STATUS0 / 4] = 2; thor_panel s; thor_panel_init(&s, 4); const thor_panel_io o = io(m);
     CHECK(thor_panel_off(&s, &o, 2) && s.err == THOR_PANEL_E_BUSY && !s.sent && !m.held);}
}
static void bright() {
    uint32_t last = 0;
    for (uint32_t v = 0; v <= 2047; ++v) {const uint32_t d = thor_panel_top_dbv(v, 2047); CHECK(d >= last && d >= 150 && d <= 3413); last = d; CHECK(thor_panel_bot_dbv(d) >= 8 && thor_panel_bot_dbv(d) <= 255);}
    CHECK(last == 3413 && thor_panel_bot_dbv(last) == 255 && thor_panel_top_dbv(1024, 2048) == 2491 && thor_panel_top_dbv(9999, 2047) == 3413);
    Model m; m.t = 1000000; thor_panel s; thor_panel_init(&s, 4); const thor_panel_io o = io(m);
    uint32_t w[2] = {0x9ab, 0x40};
    CHECK(!thor_panel_bl(&s, &o, 3, w) && m.bl[0] == 0x9ab && m.bl[1] == 0x40 && m.restored() && !m.badMode);
    uint32_t n = s.sent; thor_panel_bl(&s, &o, 3, w); CHECK(s.sent == n);               // the same value: nothing
    w[0] = 5000; w[1] = 999; thor_panel_bl(&s, &o, 3, w); CHECK(m.bl[0] == 3413 && m.bl[1] == 255);
    thor_panel_off(&s, &o, 3); n = s.sent; w[0] = 600; thor_panel_bl(&s, &o, 3, w); CHECK(s.sent == n);   // dark: held back
    thor_panel_on(&s, &o, 3); m.bl[1] = 0; thor_panel_bl(&s, &o, 3, w); CHECK(m.bl[0] == 600 && m.bl[1] == 255);
    m.failMask = ~0ull; w[0] = 700; w[1] = 0; for (int i = 0; i < 9; ++i) thor_panel_bl(&s, &o, 3, w);
    CHECK(s.bl_fail[0] == 3 && m.restored());
    {Model q; q.level = 2; thor_panel z; thor_panel_init(&z, 2); const thor_panel_io p = io(q); w[1] = 99; thor_panel_bl(&z, &p, 3, w); CHECK(!z.sent);}
    thor_want x = {}; uint32_t was = 0;
    thor_want_os(&x, &was, 0); CHECK(!x.dark); thor_want_os(&x, &was, 1); CHECK(x.dark == THOR_WANT_OS);
    thor_want_key(&x, THOR_KEY_PRESS); thor_want_os(&x, &was, 1); CHECK(!x.dark);       // still 0 after the key: stays lit
    thor_want_os(&x, &was, 0); thor_want_os(&x, &was, 1); x.dark |= THOR_WANT_USER; thor_want_os(&x, &was, 0); CHECK(x.dark == THOR_WANT_USER);
}
static void down() {
    Model m; m.level = 7; m.t = 1000000; thor_panel s; thor_panel_init(&s, 7); const thor_panel_io o = io(m);
    CHECK(thor_panel_top_runs(&s, 0) && !thor_panel_top_runs(&s, 1) && !thor_panel_down_due(&s, 1, 99999999));
    CHECK(thor_panel_off(&s, &o, 3) && thor_panel_gate(&s, &o));
    CHECK(!thor_panel_down_due(&s, 1, 59999) && thor_panel_down_due(&s, 1, 60000) && !thor_panel_down_due(&s, 0, 60000) && !thor_panel_top_runs(&s, 0));
    s.slept = 1; CHECK(!thor_panel_down_due(&s, 1, 60000)); s.slept = 3;
    s.level = 6; CHECK(!thor_panel_down_due(&s, 1, 60000)); s.level = 7;
    m.avail = 1; thor_panel_seen(&s, 1);                                         // its owner took it down
    CHECK(thor_panel_on(&s, &o, 1) && thor_panel_top_runs(&s, 0) && !s.dark && m.panel[0].on);
    m.panel[1] = Panel(); m.bl[1] = 0; m.avail = 3; s.bl_sent[1] = 0x55; thor_panel_seen(&s, 3);   // started again: the brightness is sent again
    const uint32_t w[2] = {0, 0x55}; CHECK(!thor_panel_bl(&s, &o, 3, w) && m.bl[1] == 0x55 && !m.badMode && !m.refused);
    CHECK(thor_panel_off(&s, &o, 3) && s.dark == 3 && thor_panel_on(&s, &o, 3) && bothOn(m));
}
static void guard() {
    for (uint32_t off = 0; off < 0x400; off += 4)
        for (unsigned w = 0; w < 3; ++w) for (uint32_t v : {0u, 1u, 4u, 0x1f3u, 0x1f5u, 0x1f7u, 0x30006u}) {
            CHECK(!thor_panel_store_ok(1, w, off, v) && !thor_panel_store_ok(0, w, off, v));
            const bool pkt = off == TPN_CTRL || off == TPN_DMA_CTRL || off == TPN_TRIG_CTRL || off == TPN_DMA_LEN || off == TPN_TRIG_DMA ||
                             off == TPN_INTR || off == TPN_TPG_CTRL || off == TPN_FIFO_RESET || off == TPN_TPG_FIFO;
            if (!pkt || w > 1 || (w == 0 && off == TPN_CTRL)) CHECK(!thor_panel_store_ok(4, w, off, v));
        }
    unsigned stores = 0;   // level 5, the four new windows: 4 branches x 2, one start, two words x 2, one PHY word x 2
    for (unsigned w = 2; w < THOR_PANEL_NWIN; ++w) for (uint32_t off = 0; off < 0x1000; off += 4)
        for (uint32_t v : {0u, 1u, 2u, 3u, TPI_SYNC_WORD, TPI_SYNC_NO_TE, TPI_AUTO_WORD, 0x80000002u, TPN_LANE_FORCE, 0x20u, 0x40u, TPP_CLK_CONT}) stores += thor_panel_store_ok(5, w, off, v);
    CHECK(stores == 15);
    CHECK(!thor_panel_store_ok(5, 1, TPN_LANE_CTRL, 0) && !thor_panel_store_ok(4, 0, TPN_LANE_CTRL, 0) && thor_panel_store_ok(5, 0, TPN_LANE_CTRL, 0));
    thor_panel s; thor_panel_init(&s, 4); Model m; const thor_panel_io o = io(m);
    for (uint32_t c = 0; c < 256; ++c) if (c != 0x28 && c != 0x29 && c != 0x10 && c != 0x11) CHECK(thor_panel_dcs(&s, &o, 0, c) && !s.sent);
    thor_panel_init(&s, 2); CHECK(thor_panel_dcs(&s, &o, 0, 0x10) && !s.sent);
}
static void want() {
    CHECK(thor_panel_period(6, THOR_WANT_USER, 3, 8) == 100 && thor_panel_period(5, THOR_WANT_USER, 3, 8) == 8 && thor_panel_period(6, THOR_WANT_OS, 3, 8) == 8);
    CHECK(thor_panel_period(6, 0, 3, 8) == 8 && thor_panel_period(6, THOR_WANT_USER, 0, 8) == 8 && thor_panel_period(6, THOR_WANT_USER, 3, 500) == 500);
    thor_want w = {};
    thor_want_key(&w, THOR_KEY_PRESS); CHECK(!w.dark); thor_want_key(&w, THOR_KEY_SHORT); CHECK(w.dark);
    thor_want_key(&w, THOR_KEY_PRESS); CHECK(!w.dark); thor_want_key(&w, THOR_KEY_SHORT); CHECK(!w.dark);    // the waking press
    thor_want_key(&w, THOR_KEY_PRESS); thor_want_key(&w, THOR_KEY_LONG); CHECK(!w.dark);
    w.dark = THOR_WANT_OS; thor_want_key(&w, THOR_KEY_PRESS); CHECK(!w.dark);
    w = {}; for (int i = 0; i < 100; ++i) thor_want_lid(&w, 0);
    CHECK(!w.dark);       // stuck at closed, as measured
    for (int i = 0; i < 3; ++i) thor_want_lid(&w, 1);
    CHECK(!w.dark);
    thor_want_lid(&w, 0); thor_want_lid(&w, 0);
    CHECK(!w.dark); thor_want_lid(&w, 0);
    CHECK(w.dark);
    for (int i = 0; i < 100; ++i) thor_want_lid(&w, 0);
    thor_want_key(&w, THOR_KEY_PRESS); for (int i = 0; i < 100; ++i) thor_want_lid(&w, 0);
    CHECK(!w.dark);   // the key wins over a closed lid
    w.dark = 1; for (int i = 0; i < 3; ++i) thor_want_lid(&w, 1);
    CHECK(!w.dark);
}
int main() {
    cycles(); clocks(); lost(); edges(); bright(); guard(); want(); down();
    printf("%s: %d failure(s)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
