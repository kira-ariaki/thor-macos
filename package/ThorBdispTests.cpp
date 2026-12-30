// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorBdisp.h (ThorBdisp.cpp, thor-bdisp=1 and the snapshot h of thor-bdisp=2):
//   layout  spans sorted by gate class, no overlap, NWORDS/NSPANS match the table, every span inside its class's window and inside a DT
//           reg range (dsi_ctrl 0x400, dsi_phy 0x200, dsi_pll 0x400 at +0x500, mdp 0x8f000, dispcc 0x20000, apps_smmu 0x100000); DISPCC
//           spans only in the 0xaf08xxx page (no GDSC 0x9000, no PLL 0x0000/0x1000); windows = the eight read-only ranges;
//   gates   thor_bdisp_snapshot over every combination of gcc disp_ahb / mdss_ahb / mdp CBCR / PHY CTRL_0 values against an independent
//           model of which address ranges may be touched: no read outside it, every allowed span read, the skip reason per span;
//   smmu    thor_bdisp_smmu against an SMMU model: SMR match with and without extended IDs, bypass / translate / fault S2CR, a bank's
//           SCTLR M bit, unmatched streams under USFCFG 0/1, the bank page read only for a translating S2CR, cb_phys bounds;
//   verdict B0 fixtures (package/tests/thor-bdisp/b0-on.txt and b0-off.txt, trimmed by tools/thor-bdisp-diff.py --trim from the Armada
//           devcoredumps): lit bottom = CTL_1 -> LM_2 -> DMA0 -> INTF_1 on DSI0, nothing free; dark bottom = all five free; top = CTL_0,
//           INTF_2, command mode, DSC 0x3; the layer decode agrees with FETCH_PIPE_ACTIVE; rate arithmetic with wrap; diff skips counters;
//   rows    BootLog.c includes the header with BL_SN and calls thor_bdisp_rows once, tag in log_tags after no swallowing prefix; worst
//           cases under 240; bytes per slot; every page of the dump over consecutive slots, each D row once.
// --emit FILE writes the rows of every slot page for the B0-on fixture (snapshot a = b = the fixture) for gate5's end-to-end check:
//   tools/thor-bdisp-diff.py --b0 package/tests/thor-bdisp/b0-on.txt --check FILE.
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorBdispTests.cpp -o thorbdisp-tests && ./thorbdisp-tests
#define THOR_BDISP_ROWS
#include <stdio.h>
#include "ThorBdisp.h"
#include <stdlib.h>
#include <string.h>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <initializer_list>
#include <algorithm>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

static std::string here(const char *name) {
    std::string p = __FILE__;
    const size_t s = p.rfind('/');
    return (s == std::string::npos ? std::string() : p.substr(0, s + 1)) + name;
}

// ---- layout ----
struct Range {uint64_t base, bytes;};
static bool inside(uint64_t a, uint64_t b, const Range &r) {return a >= r.base && b <= r.base + r.bytes;}
static void test_layout() {
    unsigned words = 0, prevCls = 0;
    uint64_t prevEnd = 0;
    std::vector<std::pair<uint64_t, uint64_t>> iv;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
        const thor_bdisp_span &p = thor_bdisp_spans[s];
        words += p.words;
        CHECK(p.words > 0 && p.cls < THOR_BDISP_NCLASS);
        CHECK(p.cls >= prevCls);                                       // classes in gate order
        if (s && p.cls == prevCls) CHECK(p.phys >= prevEnd);          // ascending inside a class
        prevCls = p.cls; prevEnd = p.phys + 4ull * p.words;
        iv.push_back({p.phys, p.phys + 4ull * p.words});
        // its class's window, and the window found by address agree
        uint32_t off = 0;
        const unsigned w = thor_bdisp_win_of(p.phys, &off), w2 = thor_bdisp_win_of(p.phys + 4ull * (p.words - 1), nullptr);
        CHECK(w == thor_bdisp_class_win(p.cls) && w2 == w);
        // DT reg ranges (thor-live.dts)
        const uint64_t a = p.phys, b = p.phys + 4ull * p.words;
        switch (p.cls) {
        case THOR_BDISP_C_GCC: CHECK(inside(a, b, {0x127004, 0x18})); break;
        case THOR_BDISP_C_DISPCC: CHECK(inside(a, b, {0xaf08000, 0x1000})); break;   // the page S9U db62 read safely; no GDSC, no PLL
        case THOR_BDISP_C_DSI0: CHECK(inside(a, b, {0xae94000, 0x400})); break;
        case THOR_BDISP_C_DSI1: CHECK(inside(a, b, {0xae96000, 0x400})); break;
        case THOR_BDISP_C_PHY0: CHECK(inside(a, b, {0xae95000, 0x200})); break;
        case THOR_BDISP_C_PHY1: CHECK(inside(a, b, {0xae97000, 0x200})); break;
        case THOR_BDISP_C_PLL0: CHECK(inside(a, b, {0xae95500, 0x400})); break;
        case THOR_BDISP_C_PLL1: CHECK(inside(a, b, {0xae97500, 0x400})); break;
        case THOR_BDISP_C_MDP: CHECK(inside(a, b, {0xae01000, 0x8f000})); break;
        }
    }
    std::sort(iv.begin(), iv.end());
    for (size_t i = 1; i < iv.size(); ++i) CHECK(iv[i - 1].second <= iv[i].first);
    CHECK(words == THOR_BDISP_NWORDS);
    const uint64_t wantPhys[THOR_BDISP_NFIXED] = {0x127000, 0xaf08000, 0xae01000, 0xae94000, 0xae95000, 0xae96000, 0xae97000, 0x15000000};
    const uint32_t wantBytes[THOR_BDISP_NFIXED] = {0x1000, 0x1000, 0x8f000, 0x1000, 0x1000, 0x1000, 0x1000, 0x2000};
    for (unsigned w = 0; w < THOR_BDISP_NFIXED; ++w) CHECK(thor_bdisp_win_phys[w] == wantPhys[w] && thor_bdisp_win_bytes[w] == wantBytes[w]);
    CHECK(TD_WORDS_USED <= THOR_BDISP_WORDS);
    CHECK(THOR_BDISP_STATE_WORDS * 4u >= THOR_BDISP_NSPANS);
    uint8_t st[THOR_BDISP_NSPANS], back[THOR_BDISP_NSPANS];
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) st[s] = (uint8_t)(s * 7u % 5u);
    uint32_t packed[THOR_BDISP_SNAP_WORDS] = {};
    thor_bdisp_pack_state(st, packed + THOR_BDISP_NWORDS);
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) back[s] = (uint8_t)thor_bdisp_state_of(packed, s);
    CHECK(!memcmp(st, back, sizeof st));
    printf("layout: %u spans, %u words, %u dump rows per snapshot, %u of %u words used\n", THOR_BDISP_NSPANS, words, thor_bdisp_dump_rows(),
           (unsigned)TD_WORDS_USED, THOR_BDISP_WORDS);
}

// ---- gates ----
struct Dev {
    std::map<uint32_t, uint32_t> v;
    std::vector<uint32_t> reads;
};
static uint32_t devRead(void *ctx, uint32_t phys, int *ok) {
    Dev *d = static_cast<Dev *>(ctx);
    d->reads.push_back(phys);
    *ok = 1;
    auto it = d->v.find(phys);
    return it == d->v.end() ? 0u : it->second;
}
// The independent rule, by address range alone.
struct Cfg {uint32_t gcc, ahb, mdp, phy0, phy1;};
static bool allowedModel(uint32_t a, const Cfg &c) {
    const bool gccOk = !(c.gcc & 0x80000000u) || (c.gcc & 1u);
    const bool ahbOn = gccOk && !(c.ahb & 0x80000000u);
    const bool mdpOk = gccOk ? (ahbOn && !(c.mdp & 0x80000000u)) : true;
    if (a >= 0x127000 && a < 0x128000) return true;
    if (a >= 0xaf08000 && a < 0xaf09000) return gccOk;
    if (a >= 0xae94000 && a < 0xae95500) return ahbOn;
    if (a >= 0xae95500 && a < 0xae96000) return ahbOn && (c.phy0 & 0x20u);
    if (a >= 0xae96000 && a < 0xae97500) return ahbOn;
    if (a >= 0xae97500 && a < 0xae98000) return ahbOn && (c.phy1 & 0x20u);
    if (a >= 0xae01000 && a < 0xae90000) return mdpOk;
    return false;
}
static void test_gates() {
    unsigned combos = 0;
    static uint32_t words[THOR_BDISP_NWORDS];
    static uint8_t state[THOR_BDISP_NSPANS];
    for (uint32_t gcc : {0x80000000u, 0x80000001u, 0x00000001u, 0x80000004u})
        for (uint32_t ahb : {0x00000001u, 0x80000001u})
            for (uint32_t mdp : {0x00000001u, 0x80000000u})
                for (uint32_t phy0 : {0x00u, 0x20u, 0x7fu, 0x5fu})
                    for (uint32_t phy1 : {0x00u, 0x7fu}) {
                        ++combos;
                        const Cfg c = {gcc, ahb, mdp, phy0, phy1};
                        Dev d;
                        d.v[0x127004] = gcc; d.v[0xaf080a4] = ahb; d.v[0xaf0800c] = mdp; d.v[0xae95024] = phy0; d.v[0xae97024] = phy1;
                        uint32_t nread = 0;
                        const uint32_t g = thor_bdisp_snapshot(devRead, &d, words, state, &nread);
                        for (uint32_t a : d.reads) {
                            if (!allowedModel(a, c)) printf("  gates: read %08x not allowed (gcc %x ahb %x mdp %x phy %x/%x)\n", a, gcc, ahb, mdp, phy0, phy1);
                            CHECK(allowedModel(a, c));
                        }
                        std::set<uint32_t> got(d.reads.begin(), d.reads.end());
                        CHECK(got.size() == d.reads.size());   // each word once
                        unsigned want = 0;
                        for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
                            const thor_bdisp_span &p = thor_bdisp_spans[s];
                            const bool ok = allowedModel(p.phys, c);
                            if (ok) want += p.words;
                            CHECK((state[s] == THOR_BDISP_S_READ) == ok);
                            for (unsigned i = 0; i < p.words; ++i) CHECK(got.count(p.phys + 4u * i) == (ok ? 1u : 0u));
                            const bool pll = p.cls == THOR_BDISP_C_PLL0 || p.cls == THOR_BDISP_C_PLL1;
                            const bool phyOk = allowedModel(p.cls == THOR_BDISP_C_PLL0 ? 0xae95000u : 0xae97000u, c);
                            if (!ok) CHECK(state[s] == (pll && phyOk ? THOR_BDISP_S_PLLOFF : THOR_BDISP_S_CLKOFF));
                        }
                        CHECK(nread == want);
                        const bool gccOk = !(gcc & 0x80000000u) || (gcc & 1u);
                        CHECK(((g & THOR_BDISP_G_ASSUMED) != 0) == !gccOk);
                        CHECK(((g & THOR_BDISP_G_DSI0) != 0) == allowedModel(0xae94000, c));
                    }
    // Nothing is read at all past GCC when the GCC word itself cannot be read.
    printf("gates: %u clock combinations, no read outside the model\n", combos);
}

// ---- smmu ----
struct Smmu {
    std::map<uint32_t, uint32_t> g;              // global space offsets
    std::map<uint64_t, uint32_t> cb;             // physical bank page + offset
    std::vector<uint64_t> cbReads;
};
static uint32_t smmuGr(void *ctx, uint32_t off, int *ok) {
    Smmu *s = static_cast<Smmu *>(ctx);
    *ok = off < 0x2000u;
    auto it = s->g.find(off);
    return it == s->g.end() ? 0u : it->second;
}
static uint32_t smmuCb(void *ctx, uint64_t phys, uint32_t off, int *ok) {
    Smmu *s = static_cast<Smmu *>(ctx);
    s->cbReads.push_back(phys + off);
    *ok = 1;
    auto it = s->cb.find(phys + off);
    return it == s->cb.end() ? 0u : it->second;
}
static void test_smmu() {
    const uint32_t idr1 = (5u << 28) | 24u;     // NUMPAGENDXB 5: 64 global pages, 24 banks
    CHECK(thor_bdisp_cb_phys(idr1, 3) == 0x15000000ull + (64 + 3) * 0x1000ull);
    CHECK(thor_bdisp_cb_phys(idr1, 24) == 0);
    CHECK(thor_bdisp_cb_phys(idr1 | 0x80000000u, 3) == 0);
    CHECK(thor_bdisp_cb_phys((7u << 28) | 24u, 3) == 0);               // 256 + 3 pages: past the 1 MiB DT range
    uint32_t out[TSM_WORDS];
    // 1: SMR 0 invalid but matching, SMR 1 valid other stream, SMR 2 valid 0x1c00 mask 2: bypass.
    {
        Smmu s;
        s.g[0x0] = 0x002f0406u; s.g[0x20] = 3u; s.g[0x24] = idr1;
        s.g[0x800] = 0x00001c00u; s.g[0x804] = 0x80000060u; s.g[0x808] = 0x80021c00u;
        s.g[0xc00] = 0x00000003u; s.g[0xc04] = 0x00000005u; s.g[0xc08] = 0x00010000u;
        thor_bdisp_smmu(smmuGr, smmuCb, &s, out);
        CHECK(out[TSM_CLASS] == THOR_BDISP_SMMU_BYPASS && out[TSM_M0] == (0x8000u | 2u) && out[TSM_M1] == (0x8000u | 2u) && out[TSM_VALID] == 2);
        CHECK(s.cbReads.empty() && out[TSM_CBPHYS] == 0);
    }
    // 2: translate to bank 3, SCTLR 0xe0 (M clear, i562 on S9U): xlate-off; the bank page read.
    for (uint32_t sctlr : {0xe0u, 0xe1u}) {
        Smmu s;
        s.g[0x0] = 0x002f0406u; s.g[0x20] = 2u; s.g[0x24] = idr1;
        s.g[0x804] = 0x80011c00u; s.g[0xc04] = 0x00000003u; s.g[0x100c] = 0x00010000u; s.g[0x180c] = 1u;
        const uint64_t page = thor_bdisp_cb_phys(idr1, 3);
        s.cb[page] = sctlr; s.cb[page + 0x20] = 0x12345000u; s.cb[page + 0x58] = 0;
        thor_bdisp_smmu(smmuGr, smmuCb, &s, out);
        CHECK(out[TSM_CLASS] == (sctlr & 1u ? THOR_BDISP_SMMU_XLATE_ON : THOR_BDISP_SMMU_XLATE_OFF));
        CHECK(out[TSM_CBAR] == 0x00010000u && out[TSM_CBA2R] == 1u && out[TSM_CBPHYS] == (uint32_t)page && out[TSM_TTBR0L] == 0x12345000u);
        for (uint64_t a : s.cbReads) CHECK(a >= page && a < page + 0x1000);
        CHECK(out[TSM_M1] == 0);     // mask 1 does not cover 0x1c02
    }
    // 3: fault type; 4: no match under USFCFG 1 / 0.
    {
        Smmu s;
        s.g[0x20] = 1u; s.g[0x24] = idr1; s.g[0x800] = 0x80001c00u; s.g[0xc00] = 0x00020000u;
        thor_bdisp_smmu(smmuGr, smmuCb, &s, out);
        CHECK(out[TSM_CLASS] == THOR_BDISP_SMMU_FAULT && s.cbReads.empty());
    }
    for (uint32_t scr0 : {0x400u, 0x0u}) {
        Smmu s;
        s.g[0x0] = scr0; s.g[0x20] = 1u; s.g[0x24] = idr1; s.g[0x800] = 0x80000060u;
        thor_bdisp_smmu(smmuGr, smmuCb, &s, out);
        CHECK(out[TSM_CLASS] == (scr0 ? THOR_BDISP_SMMU_NOMATCH_FAULT : THOR_BDISP_SMMU_NOMATCH_BYPASS));
    }
    // 5: extended IDs: valid is S2CR.EXIDVALID; SMR bit 31 is a mask bit.
    {
        Smmu s;
        s.g[0x0] = 0x8u; s.g[0x20] = 2u; s.g[0x24] = idr1;
        s.g[0x800] = 0x00001c00u; s.g[0xc00] = 0x00010000u;                 // EXIDVALID clear: ignored
        s.g[0x804] = 0x00021c00u; s.g[0xc04] = 0x00010400u;                 // valid, mask 2: both SIDs, bypass
        thor_bdisp_smmu(smmuGr, smmuCb, &s, out);
        CHECK(out[TSM_VALID] == 1 && out[TSM_M0] == (0x8000u | 1u) && out[TSM_M1] == (0x8000u | 1u) && out[TSM_CLASS] == THOR_BDISP_SMMU_BYPASS);
    }
    // 6: NUMSMRG above 128 is capped.
    {
        Smmu s;
        s.g[0x20] = 255u; s.g[0x24] = idr1;
        thor_bdisp_smmu(smmuGr, smmuCb, &s, out);
        CHECK(out[TSM_NSMR] == THOR_BDISP_SMR_MAX);
    }
    printf("smmu: match, bypass, translate (M on/off), fault, unmatched, extended IDs, bank page bounds\n");
}

// ---- B0 fixtures ----
static uint32_t blockBase(const std::string &n) {
    const uint32_t mdp = 0xae01000u;
    unsigned i = 0, j = 0;
    char kind[16] = {};
    if (sscanf(n.c_str(), "dsi%u_%15s", &i, kind) == 2) {
        const std::string k = kind;
        const uint32_t b = k == "ctrl" ? 0xae94004u : k == "phy" ? 0xae95000u : k == "lane" ? 0xae95200u : k == "pll" ? 0xae95500u : 0u;
        return b ? b + 0x2000u * i : 0u;
    }
    if (sscanf(n.c_str(), "ctl_%u", &i) == 1 && n.size() == 5) return mdp + 0x15000u + 0x1000u * i;
    if (sscanf(n.c_str(), "intf_%u", &i) == 1 && n.size() == 6) return mdp + 0x34000u + 0x1000u * i;
    if (sscanf(n.c_str(), "lm_%u", &i) == 1 && n.size() == 4) return mdp + 0x44000u + 0x1000u * i;
    if (sscanf(n.c_str(), "sspp_%u", &i) == 1 && n.find('_', 5) == std::string::npos) return i < 4 ? mdp + 0x4000u + 0x2000u * i : mdp + 0x24000u + 0x2000u * (i - 8);
    if (n == "top") return mdp;
    if (sscanf(n.c_str(), "dce_%u_%u", &i, &j) == 2) {
        const uint32_t b = mdp + 0x80000u + 0x1000u * i;
        if (n.size() > 7 && n.substr(7) == "_enc") return b + (j ? 0x200u : 0x100u);
        if (n.size() > 7 && n.substr(7) == "_ctl") return b + (j ? 0xf80u : 0xf00u);
        return j ? 0u : b;
    }
    return 0;
}
static bool loadFixture(const char *name, std::map<uint32_t, uint32_t> &out) {
    FILE *fp = fopen(here(name).c_str(), "r");
    CHECK(fp != nullptr);
    if (!fp) return false;
    char line[512];
    uint32_t base = 0;
    while (fgets(line, sizeof line, fp)) {
        if (line[0] == '=') {
            char *a = line; while (*a == '=') ++a;
            char *b = strchr(a, '='); if (b) *b = 0;
            base = blockBase(a);
            continue;
        }
        unsigned off = 0, v = 0;
        if (base && sscanf(line, "0x%x : %x", &off, &v) == 2) out[base + off] = v;
    }
    fclose(fp);
    return !out.empty();
}
struct Snap {uint32_t words[THOR_BDISP_NWORDS]; uint8_t state[THOR_BDISP_NSPANS]; uint32_t gates;};
static void snapFixture(const std::map<uint32_t, uint32_t> &fx, Snap &s) {
    Dev d;
    d.v = fx;
    d.v[0x127004] = 0x80000001u;   // hwcg idle, EN set (the S9U db56 reading)
    d.v[0xaf080a4] = 0x00000001u; d.v[0xaf0800c] = 0x00000001u;
    uint32_t n = 0;
    s.gates = thor_bdisp_snapshot(devRead, &d, s.words, s.state, &n);
}
static void test_verdict() {
    std::map<uint32_t, uint32_t> on, off;
    if (!loadFixture("tests/thor-bdisp/b0-on.txt", on) || !loadFixture("tests/thor-bdisp/b0-off.txt", off)) return;
    static Snap a, b;
    snapFixture(on, a);
    snapFixture(off, b);
    CHECK((a.gates & (THOR_BDISP_G_MDP | THOR_BDISP_G_DSI0 | THOR_BDISP_G_DSI1 | THOR_BDISP_G_PLL0 | THOR_BDISP_G_PLL1)) ==
          (THOR_BDISP_G_MDP | THOR_BDISP_G_DSI0 | THOR_BDISP_G_DSI1 | THOR_BDISP_G_PLL0 | THOR_BDISP_G_PLL1));
    CHECK(!(b.gates & THOR_BDISP_G_PLL0) && (b.gates & THOR_BDISP_G_PLL1));   // dark bottom: PHY0 CTRL_0 0 -> PLL0 not read (as Linux)
    uint32_t v[TV_WORDS], w[TV_WORDS];
    thor_bdisp_verdict(a.words, a.state, v);
    thor_bdisp_verdict(b.words, b.state, w);
    for (const uint32_t *x : {v, w}) {   // the top path is the same lit or dark
        CHECK(x[TV_TOPCTL] == 0 && x[TV_TOPINTF] == 4 && x[TV_TOPCMD] == 1 && x[TV_TOPDSC] == 3 && x[TV_TOPFETCH] == 0x70000 && x[TV_TOPLM] == 3);
        CHECK(x[TV_TOPPIPE] == ((x[TV_TOPFETCH] >> 16) & 0xfu));            // layer decode agrees with FETCH_PIPE_ACTIVE (VIGs)
        CHECK(x[TV_DSI1CTRL] == 0x1f5 && x[TV_INTF2MUX] == 0xf0000 && x[TV_UNKNOWN] == 0);
    }
    CHECK(v[TV_FREE] == 0 && v[TV_CTLUSED] == 3 && v[TV_DSI0CTRL] == 0x1f3 && v[TV_INTF1TG] == 1);
    CHECK(w[TV_FREE] == THOR_BDISP_F_ALL && w[TV_CTLUSED] == 1 && w[TV_DSI0CTRL] == 0 && w[TV_INTF1TG] == 0 && w[TV_INTF1MUX] == 0xf000f);
    // CTL_1 on the lit bottom: LM_2 with DMA0 (bits 8), fetch DMA0, INTF_1.
    uint32_t l[5];
    int ok = 0;
    for (unsigned e = 0; e < 5; ++e) l[e] = thor_bdisp_get(a.words, a.state, THOR_BDISP_CTL(1) + thor_bdisp_layer_off(2, e), &ok);
    CHECK(thor_bdisp_lm_pipes(l) == (1u << 8));
    CHECK(thor_bdisp_get(a.words, a.state, THOR_BDISP_CTL(1) + THOR_BDISP_CTL_FETCH, &ok) == 1u);
    // Every pipe position of ctl_blend_config decodes to its own bit.
    struct {unsigned bit; unsigned word, shift, width;} pos[] = {
        {0, 0, 0, 3}, {1, 0, 3, 3}, {2, 0, 6, 3}, {3, 0, 26, 3}, {8, 0, 18, 3}, {9, 0, 21, 3}, {10, 2, 0, 4}, {11, 2, 4, 4}, {12, 4, 0, 4},
        {13, 4, 4, 4}, {0, 3, 0, 4}, {1, 3, 4, 4}, {2, 3, 8, 4}, {3, 3, 12, 4}, {8, 2, 8, 4}, {9, 2, 12, 4}, {10, 2, 16, 4}, {11, 2, 20, 4},
        {12, 4, 8, 4}, {13, 4, 12, 4}, {0, 1, 0, 1}, {1, 1, 2, 1}, {2, 1, 4, 1}, {3, 1, 6, 1}, {8, 1, 16, 1}, {9, 1, 18, 1}};
    for (auto &p : pos) {
        uint32_t m[5] = {};
        m[p.word] = 1u << p.shift;
        CHECK(thor_bdisp_lm_pipes(m) == (1u << p.bit));
    }
    uint32_t border[5] = {1u << 24, 0, 0, 0, 0};
    CHECK(thor_bdisp_lm_pipes(border) == 0);
    // Free-block edges on the dark fixture, one field at a time.
    auto verdictWith = [&](uint32_t addr, uint32_t value, uint32_t *out) {
        static Snap t;
        memcpy(&t, &b, sizeof t);
        unsigned at2 = 0;
        for (unsigned s2 = 0; s2 < THOR_BDISP_NSPANS; ++s2) {
            const thor_bdisp_span &p = thor_bdisp_spans[s2];
            if (addr >= p.phys && addr < p.phys + 4u * p.words) t.words[at2 + (addr - p.phys) / 4u] = value;
            at2 += p.words;
        }
        thor_bdisp_verdict(t.words, t.state, out);
    };
    uint32_t x[TV_WORDS];
    verdictWith(THOR_BDISP_INTF(1) + THOR_BDISP_INTF_MUX, 0xf0001u, x);          // a PP muxed onto INTF_1, engine off
    CHECK(!(x[TV_FREE] & THOR_BDISP_F_INTF1) && (x[TV_FREE] & THOR_BDISP_F_DMA0));
    verdictWith(THOR_BDISP_CTL(2) + thor_bdisp_layer_off(3, 2), 1u << 8, x);     // DMA0 staged on CTL_2 LM_3 (EXT2), not fetched
    CHECK(!(x[TV_FREE] & THOR_BDISP_F_DMA0) && (x[TV_CTLUSED] & 4u));
    verdictWith(THOR_BDISP_CTL(3) + thor_bdisp_layer_off(2, 0), 1u << 18, x);    // LM_2 staged by CTL_3
    CHECK(!(x[TV_FREE] & THOR_BDISP_F_LM2));
    verdictWith(THOR_BDISP_CTL(1) + THOR_BDISP_CTL_FLUSH, 0x40u, x);             // CTL_1 flushed
    CHECK(!(x[TV_FREE] & THOR_BDISP_F_CTL1));
    verdictWith(THOR_BDISP_DSI0_CTRL, 0x100u, x);                                // DSI0 clock lane only
    CHECK(!(x[TV_FREE] & THOR_BDISP_F_DSI0));
    {   // MDP not read: every MDP block unknown, none free, no top CTL.
        static Snap t;
        memcpy(&t, &b, sizeof t);
        for (unsigned s2 = 0; s2 < THOR_BDISP_NSPANS; ++s2) if (thor_bdisp_spans[s2].cls == THOR_BDISP_C_MDP) t.state[s2] = THOR_BDISP_S_CLKOFF;
        thor_bdisp_verdict(t.words, t.state, x);
        CHECK(x[TV_UNKNOWN] == (THOR_BDISP_F_INTF1 | THOR_BDISP_F_CTL1 | THOR_BDISP_F_LM2 | THOR_BDISP_F_DMA0) && x[TV_FREE] == THOR_BDISP_F_DSI0);
        CHECK(x[TV_TOPCTL] == 0xeu);
    }
    // Rates.
    CHECK(thor_bdisp_mhz(100, 160, 1000000) == 60000);
    CHECK(thor_bdisp_mhz(0xffffffc4u, 0x00000000u, 1000000) == 60000);
    CHECK(thor_bdisp_mhz(5, 125, 1000500) == 119940);
    CHECK(thor_bdisp_mhz(1, 2, 0) == 0);
    // Diff: a frame count moving is counted but not listed; a CTL word is listed.
    static Snap c;
    memcpy(&c, &a, sizeof c);
    unsigned at = 0, fcAt = 0, flAt = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS; ++s) {
        const thor_bdisp_span &p = thor_bdisp_spans[s];
        for (unsigned i = 0; i < p.words; ++i) {
            if (p.phys + 4u * i == THOR_BDISP_INTF(2) + THOR_BDISP_INTF_FRAMES) fcAt = at + i;
            if (p.phys + 4u * i == THOR_BDISP_CTL(1) + THOR_BDISP_CTL_FLUSH) flAt = at + i;
        }
        at += p.words;
    }
    c.words[fcAt] += 60; c.words[flAt] ^= 0x100u;
    uint32_t count = 0, real = 0, addr[THOR_BDISP_NDIFF] = {};
    thor_bdisp_diff(a.words, a.state, c.words, c.state, &count, &real, addr, THOR_BDISP_NDIFF);
    CHECK(count == 2 && real == 1 && addr[0] == THOR_BDISP_CTL(1) + THOR_BDISP_CTL_FLUSH);
    printf("verdict: lit bottom CTL_1/LM_2/DMA0/INTF_1/DSI0 in use (free %x), dark bottom free %x; top ctl0 intf %x cmd dsc %x pipes %x\n",
           v[TV_FREE], w[TV_FREE], v[TV_TOPINTF], v[TV_TOPDSC], v[TV_TOPPIPE]);
}

// ---- rows ----
struct Emit {std::vector<std::string> rows; size_t bytes = 0; int widest = 0; std::string widestRow;};
static void emitRow(void *ctx, const char *row, unsigned size) {
    Emit *e = static_cast<Emit *>(ctx);
    const size_t n = strnlen(row, size);
    CHECK(n < size);                                  // no truncation into the 240-byte buffer
    e->rows.push_back(std::string(row, n));
    e->bytes += n + 1;
    if ((int)n > e->widest) {e->widest = (int)n; e->widestRow = std::string(row, n);}
}
static void fillK(uint32_t *k, uint32_t value) {
    for (unsigned i = 0; i < THOR_BDISP_WORDS; ++i) k[i] = value;
    k[TD_STATE] = 3;
    for (unsigned g = 0; g < THOR_BDISP_NSNAP; ++g) k[TD_SNAP + g * TDS_WORDS + TDS_STATE] = 1;
}
static void test_rows(const char *emitPath) {
    FILE *fp = fopen(here("BootLog.c").c_str(), "rb");
    CHECK(fp != nullptr);
    if (fp) {
        static char text[1 << 21];
        const size_t len = fread(text, 1, sizeof text - 1, fp);
        fclose(fp);
        text[len] = 0;
        unsigned calls = 0;
        for (const char *p = strstr(text, "thor_bdisp_rows("); p; p = strstr(p + 1, "thor_bdisp_rows(")) ++calls;
        CHECK(calls == 1);
        CHECK(strstr(text, "#define THOR_BDISP_SN BL_SN\n#define THOR_BDISP_ROWS\n#include \"ThorBdisp.h\"") != nullptr);
        CHECK(strstr(text, "#define THOR_BDISP_CONST __attribute__((section(\"__DATA_CONST,__const\")))") != nullptr);
        const char *tags = strstr(text, "log_tags[] = {");
        const char *mine = tags ? strstr(tags, "{\"thor bdisp\", LogPower}") : nullptr;
        CHECK(mine != nullptr);
        for (const char *p = tags; p && mine && p < mine;) {
            p = strstr(p, "{\"");
            if (!p || p >= mine) break;
            const char *e = strchr(p + 2, '"');
            CHECK(strncmp("thor bdisp", p + 2, (size_t)(e - (p + 2))) != 0);
            p = e;
        }
    }
    // Worst case: every word 0xffffffff, every span read, all pages, all three snapshots (a, b and thor-bdisp=2's h).
    static uint32_t k[THOR_BDISP_WORDS], dump[THOR_BDISP_NSNAP * THOR_BDISP_SNAP_WORDS];
    fillK(k, 0xffffffffu);
    k[TD_STATE] = 0x80000000u;
    for (unsigned g = 0; g < THOR_BDISP_NSNAP; ++g) {
        k[TD_SNAP + g * TDS_WORDS + TDS_STATE] = 1;
        for (unsigned i = 0; i < THOR_BDISP_NWORDS; ++i) dump[g * THOR_BDISP_SNAP_WORDS + i] = 0xffffffffu;
        for (unsigned i = 0; i < THOR_BDISP_STATE_WORDS; ++i) dump[g * THOR_BDISP_SNAP_WORDS + THOR_BDISP_NWORDS + i] = 0x01010101u;
    }
    const unsigned total = THOR_BDISP_NSNAP * thor_bdisp_dump_rows(), pages = (total + THOR_BDISP_PAGE_ROWS - 1u) / THOR_BDISP_PAGE_ROWS;
    size_t worstSlot = 0;
    int widest = 0;
    std::string widestRow;
    std::map<std::string, unsigned> dHeads;
    for (unsigned slot = 0; slot < pages; ++slot) {
        Emit e;
        thor_bdisp_rows(k, dump, slot, emitRow, &e);
        worstSlot = e.bytes > worstSlot ? e.bytes : worstSlot;
        if (e.widest > widest) {widest = e.widest; widestRow = e.widestRow;}
        for (auto &r : e.rows) {
            CHECK(r.rfind("[thor bdisp] ", 0) == 0);
            if (r.rfind("[thor bdisp] D", 0) == 0) ++dHeads[r.substr(0, 26)];
        }
    }
    CHECK(dHeads.size() == total);
    for (auto &h : dHeads) CHECK(h.second == 1);
    CHECK(widest + 1 <= 240);
    // Full rows, measured independently of the 240-byte buffer: a full D row is the head and 16 words; the fixed rows by their formats.
    {
        char big[1024];
        int n = snprintf(big, sizeof big, THOR_BDISP_D_HEAD, 'b', 0xffffffffu);
        for (unsigned i = 0; i < THOR_BDISP_ROW_WORDS; ++i) n += snprintf(big + n, sizeof big - (size_t)n, THOR_BDISP_D_WORD, 0xffffffffu);
        CHECK(n + 1 <= 240);
        const unsigned U = 0xffffffffu;
        const int I = (int)0x80000000u;
        int r[8];
        r[0] = snprintf(big, sizeof big, THOR_BDISP_S_FMT, U, I, U, I, U, U, U);
        r[1] = snprintf(big, sizeof big, THOR_BDISP_G_FMT, 'b', U / 1000u, 999u, U, U, U, U, U, U, U, U, U, U, U, U, U, U, U, U, U);
        r[2] = snprintf(big, sizeof big, THOR_BDISP_R_FMT, 'b', U, U, U, U, U, U, U, U / 1000u, 999u, U / 1000u, 999u, U / 1000u, 999u, U, U);
        r[3] = snprintf(big, sizeof big, THOR_BDISP_M_FMT, 'b', U, U, U, U, U, U, U, U, U, U, U, U);
        r[4] = snprintf(big, sizeof big, THOR_BDISP_N_FMT, 'b', U, U, U, U, U, U, U, U);
        r[5] = snprintf(big, sizeof big, THOR_BDISP_V_FMT, 'b', U, U, "video", U, U, U, U, U, U, U, U, U, U, U, U, U, U);
        n = snprintf(big, sizeof big, THOR_BDISP_C_FMT, 'b', U, U);
        for (unsigned i = 0; i < THOR_BDISP_NDIFF; ++i) n += snprintf(big + n, sizeof big - (size_t)n, THOR_BDISP_C_ITEM, U);
        r[6] = n;
        r[7] = snprintf(big, sizeof big, THOR_BDISP_P_FMT, U, U, U);
        for (int w : r) CHECK(w > 0 && w + 1 <= 240);
        printf("rows: S %d G %d R %d M %d N %d V %d C %d P %d D %d chars worst (limit 239 + newline)\n", r[0], r[1], r[2], r[3], r[4], r[5], r[6],
               r[7], (int)strlen(THOR_BDISP_D_HEAD) + 2 + 9 * THOR_BDISP_ROW_WORDS);
    }
    // Skipped spans: every state text, on the page holding snapshot a's first DSI0 span.
    unsigned dsiRow = 0;
    for (unsigned s = 0; s < THOR_BDISP_NSPANS && thor_bdisp_spans[s].cls != THOR_BDISP_C_DSI0; ++s)
        dsiRow += (thor_bdisp_spans[s].words + THOR_BDISP_ROW_WORDS - 1u) / THOR_BDISP_ROW_WORDS;
    const char *want[5] = {"0ae94000: ?", "0ae94000: ffffffff", "0ae94000: clk off", "0ae94000: pll off", "0ae94000: --"};
    for (unsigned st : {0u, 1u, 2u, 3u, 4u}) {
        for (unsigned g = 0; g < THOR_BDISP_NSNAP; ++g)
            for (unsigned i = 0; i < THOR_BDISP_STATE_WORDS; ++i) dump[g * THOR_BDISP_SNAP_WORDS + THOR_BDISP_NWORDS + i] = st * 0x01010101u;
        Emit e;
        thor_bdisp_rows(k, dump, dsiRow / THOR_BDISP_PAGE_ROWS, emitRow, &e);
        CHECK(e.widest + 1 <= 240);
        bool found = false;
        for (auto &r : e.rows) if (r.find(std::string("Da ") + want[st]) != std::string::npos) found = true;
        CHECK(found);
    }
    // Off: no rows.
    {
        static uint32_t z[THOR_BDISP_WORDS];
        Emit e;
        thor_bdisp_rows(z, dump, 0, emitRow, &e);
        CHECK(e.rows.empty());
    }
    printf("rows: widest %d chars + newline (limit 240): %.40s...; %u dump rows over %u pages of %u; worst slot %zu bytes\n", widest,
           widestRow.c_str(), total, pages, THOR_BDISP_PAGE_ROWS, worstSlot);
    // Budget: the 64 KiB slot carries ~38 KB of T23..T33 rows; this adds under 8 KiB per slot (S..C rows plus one 40-row page).
    CHECK(worstSlot <= 8192);
    CHECK(THOR_BDISP_PAGE_ROWS * (strlen(THOR_BDISP_D_HEAD) + 2 + 9 * THOR_BDISP_ROW_WORDS) <= 7000);

    // End to end: the B0-on fixture as snapshots a and b, every page.
    std::map<uint32_t, uint32_t> on;
    if (!loadFixture("tests/thor-bdisp/b0-on.txt", on)) return;
    static Snap s;
    snapFixture(on, s);
    static uint32_t k2[THOR_BDISP_WORDS], dump2[THOR_BDISP_NSNAP * THOR_BDISP_SNAP_WORDS];
    k2[TD_STATE] = 3; k2[TD_MODE] = 1; k2[TD_MAPPED] = 0xff; k2[TD_FLAGS] = 1;
    for (unsigned g = 0; g < 2; ++g) {
        uint32_t *m = k2 + TD_SNAP + g * TDS_WORDS;
        m[TDS_STATE] = 1; m[TDS_MS] = g ? 300000 : 35000; m[TDS_GATES] = s.gates;
        thor_bdisp_verdict(s.words, s.state, m + TDS_V);
        memcpy(dump2 + g * THOR_BDISP_SNAP_WORDS, s.words, sizeof s.words);
        thor_bdisp_pack_state(s.state, dump2 + g * THOR_BDISP_SNAP_WORDS + THOR_BDISP_NWORDS);
    }
    FILE *out = emitPath ? fopen(emitPath, "w") : nullptr;
    if (emitPath) CHECK(out != nullptr);
    for (unsigned slot = 0; slot < pages; ++slot) {
        Emit e;
        thor_bdisp_rows(k2, dump2, slot, emitRow, &e);
        if (out) {fprintf(out, "#slot %u\n", slot); for (auto &r : e.rows) fprintf(out, "%s\n", r.c_str());}
    }
    if (out) fclose(out);
}


// ---- thor-bdisp=2: snapshot h (index 2) is optional; with it, its G..V and C rows use letter h and C lists TD_DIFFH, D rows Dh. ----
static void test_h_rows() {
    static uint32_t k[THOR_BDISP_WORDS], dump[THOR_BDISP_NSNAP * THOR_BDISP_SNAP_WORDS];
    memset(k, 0, sizeof k); memset(dump, 0, sizeof dump);
    k[TD_STATE] = 3; k[TD_MODE] = 2;
    for (unsigned g = 0; g < THOR_BDISP_NSNAP; ++g) {
        k[TD_SNAP + g * TDS_WORDS + TDS_STATE] = 1;
        for (unsigned i = 0; i < THOR_BDISP_STATE_WORDS; ++i) dump[g * THOR_BDISP_SNAP_WORDS + THOR_BDISP_NWORDS + i] = 0x01010101u;
        for (unsigned i = 0; i < THOR_BDISP_NWORDS; ++i) dump[g * THOR_BDISP_SNAP_WORDS + i] = 0xa0000000u + g;
    }
    k[TD_SNAP + 1 * TDS_WORDS + TDS_DIFF1] = 1; k[TD_DIFFA] = 0x0ae17018u;
    k[TD_SNAP + 2 * TDS_WORDS + TDS_DIFF1] = 1; k[TD_DIFFH] = 0x0ae36000u;
    const unsigned total = THOR_BDISP_NSNAP * thor_bdisp_dump_rows(), pages = (total + THOR_BDISP_PAGE_ROWS - 1u) / THOR_BDISP_PAGE_ROWS;
    std::map<std::string, unsigned> heads;
    std::set<std::string> fixed;
    unsigned hd = 0;
    for (unsigned slot = 0; slot < pages; ++slot) {
        Emit e;
        thor_bdisp_rows(k, dump, slot, emitRow, &e);
        for (auto &r : e.rows) {
            if (r.rfind("[thor bdisp] D", 0) == 0) {
                ++heads[r.substr(0, 26)];
                if (r.rfind("[thor bdisp] Dh ", 0) == 0) {++hd; CHECK(r.find("a0000002") != std::string::npos);}
            } else if (r.rfind("[thor bdisp] P ", 0) != 0) fixed.insert(r.substr(0, 15));
            if (r.rfind("[thor bdisp] Cb", 0) == 0) CHECK(r.find(" 0ae17018") != std::string::npos && r.find("0ae36000") == std::string::npos);
            if (r.rfind("[thor bdisp] Ch", 0) == 0) CHECK(r.find(" 0ae36000") != std::string::npos && r.find("0ae17018") == std::string::npos);
        }
    }
    CHECK(heads.size() == total && hd == thor_bdisp_dump_rows());
    for (auto &h : heads) CHECK(h.second == 1);
    for (const char *x : {"[thor bdisp] Gh", "[thor bdisp] Rh", "[thor bdisp] Mh", "[thor bdisp] Nh", "[thor bdisp] Vh", "[thor bdisp] Ch",
                          "[thor bdisp] Ca", "[thor bdisp] Cb"})
        CHECK(fixed.count(x) == (strcmp(x, "[thor bdisp] Ca") ? 1u : 0u));
    // Without h (thor-bdisp=1): no h rows, and the page count is the T34 one.
    k[TD_SNAP + 2 * TDS_WORDS + TDS_STATE] = 0;
    const unsigned pages1 = (2u * thor_bdisp_dump_rows() + THOR_BDISP_PAGE_ROWS - 1u) / THOR_BDISP_PAGE_ROWS;
    for (unsigned slot = 0; slot < pages1; ++slot) {
        Emit e;
        thor_bdisp_rows(k, dump, slot, emitRow, &e);
        for (auto &r : e.rows) CHECK(r.rfind("[thor bdisp] Dh", 0) != 0 && r.rfind("[thor bdisp] Gh", 0) != 0);
        CHECK(e.rows.size() > 1 && e.rows[e.rows.size() > 7 ? 7 : 0].size() > 0);
    }
    CHECK(TD_DIFFH == TD_DIFFA + THOR_BDISP_NDIFF && thor_bdisp_diff_at(1) == TD_DIFFA && thor_bdisp_diff_at(2) == TD_DIFFH);
    printf("h rows: %u dump rows over %u pages with h (%u without); Gh..Vh, Ch from TD_DIFFH\n", total, pages, pages1);
}

int main(int argc, char **argv) {
    const char *emit = argc == 3 && !strcmp(argv[1], "--emit") ? argv[2] : nullptr;
    test_layout();
    test_gates();
    test_smmu();
    test_verdict();
    test_rows(emit);
    test_h_rows();
    if (failures) {printf("ThorBdispTests: %d FAILED\n", failures); return 1;}
    printf("ThorBdispTests: all passed\n");
    return 0;
}
