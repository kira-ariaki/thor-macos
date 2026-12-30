// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorKeys.h (ThorKeys.cpp, thor-keys=1/2): PPIDs against the PMIC address rules; the per-PPID read allow-list and the
// observer command guard over exhaustive inputs (offset, opcode, byte count, stray bits, map PPID, cnfg owner, APID range) against an
// independent model; the arbiter-window guard (never chnls); key decode over every (PON, GPIO) byte pair; the 2-sample debounce against
// a reference model on random sequences plus hand cases; power short/long and what each mode publishes; the edge log packing; the APID
// choice on a model arbiter where a key PPID has an EE 0 and a foreign-owner mapping; the [thor keys] row texts (each used once in
// BootLog.c, tag in log_tags and not captured by an earlier prefix, worst cases under 240).
// Build: c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorKeysTests.cpp -o thorkeys-tests && ./thorkeys-tests
#include "ThorKeys.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>

static int failures;
#define CHECK(c) do {if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

static uint32_t rng = 12345u;
static uint32_t rnd() {rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng;}

// ---- PPIDs ----
static unsigned ppid_of(unsigned sid, unsigned base) {return sid << 8 | base >> 8;}
static void test_ppids() {
    CHECK(thor_keys_ppid(THOR_KEYS_PON) == ppid_of(0, 0x1300));                        // pmic@0 pon@1300
    CHECK(thor_keys_ppid(THOR_KEYS_GPIO6) == ppid_of(1, 0x8800 + (6 - 1) * 0x100));      // pmic@1 gpio@8800, GPIO 6
    const unsigned ldo[4] = {2, 6, 7, 16};
    for (unsigned i = 0; i < 4; ++i) CHECK(thor_keys_ppid(THOR_KEYS_L2 + i) == ppid_of(1, 0x4000 + (ldo[i] - 1) * 0x100));
    CHECK(thor_keys_ppid(THOR_KEYS_PERIPHS) == 0xfffu);
    // The S9U mic1 read of the same PMIC model: L10B = PPID 0x149 (TYPE 09 SUBTYPE 04, equal to Ubuntu regmap).
    CHECK(ppid_of(1, 0x4000 + 9 * 0x100) == 0x149u);
    // ButtonProbe.cpp kPonPpid / kGpioPpid.
    CHECK(THOR_KEYS_PPID_PON == 0x013u && THOR_KEYS_PPID_GPIO6 == 0x18du);
    for (unsigned k = 0; k < THOR_KEYS_PERIPHS; ++k)
        CHECK(thor_keys_ppid(k) != THOR_FAN_PPID_LPG && thor_keys_ppid(k) != THOR_FAN_PPID_GPIO);
    printf("ppids: pon %03x gpio6 %03x l2 %03x l6 %03x l7 %03x l16 %03x\n", thor_keys_ppid(0), thor_keys_ppid(1), thor_keys_ppid(2),
           thor_keys_ppid(3), thor_keys_ppid(4), thor_keys_ppid(5));
}

// ---- Allow-list and guard ----
static int model_off_ok(unsigned kind, unsigned off) {
    static const unsigned key[] = {0x04, 0x05, 0x10}, ldo[] = {0x04, 0x05, 0x08, 0x09, 0x46};
    if (kind == 0 || kind == 1) {for (unsigned o : key) if (o == off) return 1; return 0;}
    if (kind >= 2 && kind <= 5) {for (unsigned o : ldo) if (o == off) return 1; return 0;}
    return 0;
}
static void test_guard() {
    unsigned admitted = 0, cases = 0;
    for (unsigned kind = 0; kind < 8; ++kind)
        for (unsigned off = 0; off < 256; ++off) {
            CHECK(thor_keys_off_ok(kind, off) == model_off_ok(kind, off));
            admitted += (unsigned)thor_keys_off_ok(kind, off);
        }
    CHECK(admitted == 2 * 3 + 4 * 5);
    // The register tables the thread reads are exactly the allow-list.
    for (unsigned i = 0; i < THOR_KEYS_KEY_NREAD; ++i) CHECK(thor_keys_off_ok(THOR_KEYS_PON, thor_keys_key_regs[i]) && thor_keys_off_ok(THOR_KEYS_GPIO6, thor_keys_key_regs[i]));
    for (unsigned i = 0; i < THOR_KEYS_LDO_NREAD; ++i) for (unsigned k = THOR_KEYS_L2; k <= THOR_KEYS_L16; ++k) CHECK(thor_keys_off_ok(k, thor_keys_ldo_regs[i]));
    // Nothing in the interrupt or control range (ButtonProbe's armPeripheral 0x11..0x15, LDO VSET/MODE/EN 0x40..0x46 except EN_CTL read).
    for (unsigned k = 0; k < THOR_KEYS_PERIPHS; ++k) for (unsigned off = 0x11; off <= 0x1f; ++off) CHECK(!thor_keys_off_ok(k, off));
    // Full guard: kind x apid x map x owner x cmd.
    unsigned ok = 0;
    const unsigned apids = 768;
    for (unsigned kind = 0; kind < 7; ++kind)
        for (unsigned apid : {0u, 560u, 767u, 768u, 1023u})
            for (unsigned mppid : {thor_keys_ppid(kind <= 5 ? kind : 0), 0x013u, 0x18du, 0x1ebu, 0x18fu, 0x141u, 0x14fu, 0x000u})
                for (unsigned owner = 0; owner < 8; ++owner)
                    for (unsigned off = 0; off < 256; ++off)
                        for (unsigned v = 0; v < 6; ++v) {
                            uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);
                            if (v == 1) cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, off, 0);
                            if (v == 2) cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 1);
                            if (v == 3) cmd |= 1u << 20;                       // a SID / address-high field
                            if (v == 4) cmd = (2u << 27) | (off << 4);         // another opcode
                            if (v == 5) cmd |= 0x8u;                           // byte count bit 3
                            const uint32_t map = (mppid << 8) | (1u << 24);
                            const int want = kind < THOR_KEYS_PERIPHS && apid < apids && mppid == thor_keys_ppid(kind) && owner == 0 && v == 0 &&
                                             model_off_ok(kind, off);
                            const int got = thor_keys_read_ok(kind, apid, apids, map, owner, cmd);
                            ++cases;
                            if (got != want) {CHECK(got == want); goto out;}
                            ok += (unsigned)got;
                        }
out:
    CHECK(thor_keys_read_ok(0, 560, 2000, 0x1300 | (1u << 24), 0, thor_fan_arb_cmd(1, 0x10, 0)) == 0);   // apids above the limit
    // Owner bits above 2:0 do not matter, bits 2:0 must be 0.
    CHECK(thor_keys_read_ok(0, 560, 768, 0x01301300u & 0x0100ff00u, 0x10u, thor_fan_arb_cmd(1, 0x10, 0)) == 1);
    CHECK(thor_keys_read_ok(0, 560, 768, 0x1300, 1u, thor_fan_arb_cmd(1, 0x10, 0)) == 0);
    // Window guard: core, cnfg, obsrvr only.
    for (unsigned w = 0; w < 16; ++w) CHECK(thor_keys_win_ok(w) == (w <= 2u));
    printf("guard: %u cases, %u admitted (%u offsets: PON 04 05 10, GPIO6 04 05 10, L2/L6/L7/L16 04 05 08 09 46), windows 0..2 only\n",
           cases, ok, admitted);
}

// ---- Decode ----
static void test_decode() {
    for (unsigned pon = 0; pon < 256; ++pon)
        for (unsigned gpio = 0; gpio < 256; ++gpio) {
            CHECK(thor_keys_pressed(THOR_KEYS_KPWR, pon, gpio) == (int)((pon >> 7) & 1));
            CHECK(thor_keys_pressed(THOR_KEYS_KDN, pon, gpio) == (int)((pon >> 6) & 1));
            CHECK(thor_keys_pressed(THOR_KEYS_KUP, pon, gpio) == !(gpio & 1));
            if (failures) return;
        }
    // Linux released state: gpio6 "in high" -> not pressed; PON with no key -> neither.
    CHECK(!thor_keys_pressed(THOR_KEYS_KUP, 0, 0x01) && !thor_keys_pressed(THOR_KEYS_KPWR, 0, 1) && !thor_keys_pressed(THOR_KEYS_KDN, 0, 1));
    // S9U fg17/sheng-bt row "pon=c0": both power and resin bits.
    CHECK(thor_keys_pressed(THOR_KEYS_KPWR, 0xc0, 1) && thor_keys_pressed(THOR_KEYS_KDN, 0xc0, 1));
    CHECK(thor_keys_hid_bit(THOR_KEYS_KPWR) == 2u && thor_keys_hid_bit(THOR_KEYS_KUP) == 4u && thor_keys_hid_bit(THOR_KEYS_KDN) == 8u);
    for (unsigned key = 0; key < THOR_KEYS_NKEYS; ++key) CHECK((thor_keys_hid_bit(key) & ~0xeu) == 0);   // NativeHidInput keeps mask & 0xe
    printf("decode: 65536 (pon, gpio) pairs x 3 keys match bit 7 / bit 6 / !bit 0\n");
}

// ---- Debounce ----
struct RefDb {int last = -1, run = 0, state = -1; unsigned edges = 0, presses = 0, releases = 0;};
static int ref_sample(RefDb &r, int p, int *raw) {
    *raw = r.last >= 0 && r.last != p;
    if (*raw) ++r.edges;
    r.run = (r.last == p) ? r.run + 1 : 1;
    r.last = p;
    if (r.run >= 2 && p != r.state) {
        const int was = r.state;
        r.state = p;
        if (was < 0) return 0;
        if (p) {++r.presses; return 1;}
        ++r.releases; return 2;
    }
    return 0;
}
static void test_debounce() {
    thor_keys_db d; int raw = 0;
    // First stable state counts nothing, even pressed.
    thor_keys_db_init(&d);
    CHECK(thor_keys_db_sample(&d, 1, &raw) == THOR_KEYS_EV_NONE && !raw);
    CHECK(thor_keys_db_sample(&d, 1, &raw) == THOR_KEYS_EV_NONE && d.state == 1 && d.presses == 0);
    CHECK(thor_keys_db_sample(&d, 0, &raw) == THOR_KEYS_EV_NONE && raw);
    CHECK(thor_keys_db_sample(&d, 0, &raw) == THOR_KEYS_EV_RELEASE && d.releases == 1);
    // One-sample glitch: two raw edges, no event.
    thor_keys_db_init(&d);
    thor_keys_db_sample(&d, 0, &raw); thor_keys_db_sample(&d, 0, &raw);
    CHECK(thor_keys_db_sample(&d, 1, &raw) == THOR_KEYS_EV_NONE && raw);
    CHECK(thor_keys_db_sample(&d, 0, &raw) == THOR_KEYS_EV_NONE && raw);
    CHECK(d.edges == 2 && d.presses == 0 && d.state == 0);
    // Two samples (40 ms at 20 ms) make a press; the third does not repeat it.
    CHECK(thor_keys_db_sample(&d, 1, &raw) == THOR_KEYS_EV_NONE);
    CHECK(thor_keys_db_sample(&d, 1, &raw) == THOR_KEYS_EV_PRESS && d.presses == 1);
    CHECK(thor_keys_db_sample(&d, 1, &raw) == THOR_KEYS_EV_NONE && !raw);
    // Random sequences against the reference.
    unsigned steps = 0;
    for (unsigned seq = 0; seq < 2000; ++seq) {
        thor_keys_db_init(&d);
        RefDb r;
        const unsigned bias = rnd() % 4;
        for (unsigned i = 0; i < 400; ++i, ++steps) {
            int p = (int)(rnd() % 8 < 4 + bias ? (r.last > 0) : !(r.last > 0));
            if (seq % 3 == 0) p = (int)(rnd() & 1);
            int raw2 = 0;
            const int e1 = thor_keys_db_sample(&d, p, &raw), e2 = ref_sample(r, p, &raw2);
            if (e1 != e2 || raw != raw2 || d.state != r.state || d.edges != r.edges || d.presses != r.presses || d.releases != r.releases) {
                CHECK(!"debounce diverges from the reference");
                return;
            }
            // Presses and releases alternate: never more than one apart.
            CHECK(d.presses == d.releases || d.presses == d.releases + 1 || d.releases == d.presses + 1);
        }
    }
    printf("debounce: %u random steps match the 2-sample reference; glitch, first-state and hold cases\n", steps);
}

// ---- Power short/long and publishing ----
static void test_power_publish() {
    thor_keys_pwr p; thor_keys_pwr_init(&p);
    CHECK(thor_keys_pwr_release(&p, 100) == 0 && p.shorts == 0 && p.longs == 0);   // a release without a press
    thor_keys_pwr_press(&p, 1000); CHECK(thor_keys_pwr_release(&p, 1999) == 1 && p.shorts == 1);
    thor_keys_pwr_press(&p, 3000); CHECK(thor_keys_pwr_release(&p, 4000) == 0 && p.longs == 1 && p.hold_max_ms == 1000);
    thor_keys_pwr_press(&p, 0xfffffc00u); CHECK(thor_keys_pwr_release(&p, 0x100u) == 0 && p.longs == 2);   // across the wrap: 1280 ms, long
    thor_keys_pwr_init(&p);
    thor_keys_pwr_press(&p, 0xffffff00u); CHECK(thor_keys_pwr_release(&p, 0x100u) == 1 && p.hold_max_ms == 0x200u);   // 512 ms across wrap
    thor_keys_pwr_press(&p, 5000); CHECK(thor_keys_pwr_release(&p, 5000 + 10 * 1000) == 0 && p.longs == 1);        // a 10 s hold
    // What each mode publishes.
    uint32_t ms = 0;
    for (unsigned key = 0; key < THOR_KEYS_NKEYS; ++key)
        for (int ev = 0; ev < 3; ++ev)
            for (int s = 0; s < 2; ++s) {
                CHECK(thor_keys_publish(1, key, ev, s, &ms) == 0 && ms == 0);
                CHECK(thor_keys_publish(0, key, ev, s, &ms) == 0 && thor_keys_publish(3, key, ev, s, &ms) == 0);
                const uint32_t m = thor_keys_publish(2, key, ev, s, &ms);
                uint32_t want = 0, wms = 0;
                if (key != THOR_KEYS_KPWR && ev == THOR_KEYS_EV_PRESS) {want = thor_keys_hid_bit(key); wms = 100;}
                if (key == THOR_KEYS_KPWR && ev == THOR_KEYS_EV_RELEASE && s) {want = 2; wms = 500;}
                CHECK(m == want && ms == wms);
            }
    // A long power press publishes nothing at either end.
    CHECK(thor_keys_publish(2, THOR_KEYS_KPWR, THOR_KEYS_EV_PRESS, 0, &ms) == 0);
    CHECK(thor_keys_publish(2, THOR_KEYS_KPWR, THOR_KEYS_EV_RELEASE, 0, &ms) == 0);
    CHECK(THOR_KEYS_PWR_PRESS_MS > 350u && THOR_KEYS_PWR_PRESS_MS < 1500u);   // past loginwindow's debounce, below its dialog hold
    // End to end, 20 ms samples: a 300 ms power press publishes one Power at release; a 1.2 s press publishes nothing.
    for (unsigned hold : {300u, 1200u}) {
        thor_keys_db d; thor_keys_db_init(&d); thor_keys_pwr_init(&p);
        unsigned pubs = 0; int raw = 0;
        for (uint32_t t = 0; t < 5000; t += 20) {
            const int pressed = t >= 1000 && t < 1000 + hold;
            const int ev = thor_keys_db_sample(&d, pressed, &raw);
            int sh = 0;
            if (ev == THOR_KEYS_EV_PRESS) thor_keys_pwr_press(&p, t);
            if (ev == THOR_KEYS_EV_RELEASE) sh = thor_keys_pwr_release(&p, t);
            pubs += thor_keys_publish(2, THOR_KEYS_KPWR, ev, sh, &ms) ? 1u : 0u;
        }
        CHECK(pubs == (hold < 1000 ? 1u : 0u) && d.presses == 1 && d.releases == 1);
    }
    printf("power/publish: short < 1000 ms only (wrap-safe), long never; mode 1 publishes nothing; mode 2 volume at press, power at short release\n");
}

// ---- Edges ----
static void test_edges() {
    for (unsigned i = 0; i < 100000; ++i) {
        const unsigned key = rnd() % 3; const int pr = (int)(rnd() & 1); const uint32_t ms = rnd() & 0x1fffffffu;
        const uint32_t e = thor_keys_edge_pack(key, pr, ms);
        CHECK((e >> 30) == key && (int)((e >> 29) & 1u) == pr && (e & 0x1fffffffu) == ms);
        if (failures) return;
    }
    CHECK(thor_keys_key_letter(0) == 'P' && thor_keys_key_letter(1) == 'U' && thor_keys_key_letter(2) == 'D');
    printf("edges: 100000 pack round trips\n");
}

// ---- APID choice on a model arbiter ----
static void test_apid() {
    static uint32_t map[768], owner[768];
    memset(map, 0, sizeof map); memset(owner, 0, sizeof owner);
    map[100] = 0x013u << 8; owner[100] = 3;              // PON mapped first for another EE
    map[560] = 0x013u << 8 | 1u << 24; owner[560] = 0;    // then EE 0's (the Linux APID 560)
    map[583] = 0x18du << 8 | 1u << 24; owner[583] = 0;
    map[600] = 0x141u << 8; owner[600] = 2;               // L2 only for EE 2
    unsigned n = 0;
    CHECK(thor_fan_find_apid(map, owner, 768, THOR_KEYS_PPID_PON, &n) == 560 && n == 2);
    CHECK(thor_fan_find_apid(map, owner, 768, THOR_KEYS_PPID_GPIO6, &n) == 583 && n == 1);
    const int l2 = thor_fan_find_apid(map, owner, 768, THOR_KEYS_PPID_L2, &n);
    CHECK(l2 == 600);
    // The guard then refuses every read of that foreign-owned APID.
    for (unsigned i = 0; i < THOR_KEYS_LDO_NREAD; ++i)
        CHECK(!thor_keys_read_ok(THOR_KEYS_L2, (unsigned)l2, 768, map[l2], owner[l2], thor_fan_arb_cmd(1, thor_keys_ldo_regs[i], 0)));
    CHECK(thor_keys_read_ok(THOR_KEYS_PON, 560, 768, map[560], owner[560], thor_fan_arb_cmd(1, 0x10, 0)));
    CHECK(!thor_keys_read_ok(THOR_KEYS_GPIO6, 560, 768, map[560], owner[560], thor_fan_arb_cmd(1, 0x10, 0)));   // PON's APID for GPIO6
    printf("apid: EE 0 mapping wins (pon 560 of 2), foreign-owned L2 refused on every register\n");
}

// ---- Rows ----
static void test_rows() {
    char path[512];
    snprintf(path, sizeof path, "%s", __FILE__);
    char *slash = strrchr(path, '/');
    snprintf(slash ? slash + 1 : path, sizeof path - (size_t)(slash ? slash + 1 - path : 0), "BootLog.c");
    FILE *fp = fopen(path, "rb");
    CHECK(fp != nullptr);
    if (fp) {
        static char text[1 << 20];
        const size_t len = fread(text, 1, sizeof text - 1, fp);
        fclose(fp);
        text[len] = 0;
        for (const char *name : {"THOR_KEYS_S_FMT,", "THOR_KEYS_A_FMT,", "THOR_KEYS_AL_FMT,", "THOR_KEYS_R_FMT,", "THOR_KEYS_K_FMT,", "THOR_KEYS_E_HEAD,",
                                 "THOR_KEYS_E_ITEM,", "THOR_KEYS_H_FMT,", "THOR_KEYS_L_FMT,"}) {
            unsigned count = 0;
            for (const char *p = strstr(text, name); p; p = strstr(p + 1, name)) ++count;
            if (count != 1) printf("  %s used %u times in BootLog.c\n", name, count);
            CHECK(count == 1);
        }
        CHECK(strstr(text, "{\"thor keys\", LogPower}") != nullptr && strstr(text, "#include \"ThorKeys.h\"") != nullptr);
        const char *tags = strstr(text, "log_tags[] = {");
        const char *mine = tags ? strstr(tags, "{\"thor keys\"") : nullptr;
        CHECK(mine != nullptr);
        for (const char *p = tags; p && mine && p < mine; ) {
            p = strstr(p, "{\"");
            if (!p || p >= mine) break;
            const char *e = strchr(p + 2, '"');
            const size_t n = (size_t)(e - (p + 2));
            CHECK(strncmp("thor keys", p + 2, n) != 0);
            p = e;
        }
    }
    char row[1024];
    const unsigned U = 0xffffffffu;
    const int I = (int)0x80000000u;
    int w[9];
    w[0] = snprintf(row, sizeof row, THOR_KEYS_S_FMT, U, I, U, I, U, U, U, U, U, U, U);
    w[1] = snprintf(row, sizeof row, THOR_KEYS_A_FMT, I, U, U, U, I, U, U, U, U, U);
    w[2] = snprintf(row, sizeof row, THOR_KEYS_AL_FMT, I, U, U, I, U, U, I, U, U, I, U, U);
    const unsigned R = 0x3ffu;   // THOR_KEYS_REG_PRINT caps register words at 3 hex digits
    w[3] = snprintf(row, sizeof row, THOR_KEYS_R_FMT, R, R, R, R, R, R);
    w[4] = snprintf(row, sizeof row, THOR_KEYS_K_FMT, U, U, U, I, U, U, U, I, U, U, U, I, U, U, U);
    int n = snprintf(row, sizeof row, THOR_KEYS_E_HEAD, U);
    for (unsigned i = 0; i < THOR_KEYS_EDGES; ++i) n += snprintf(row + n, sizeof row - (size_t)n, THOR_KEYS_E_ITEM, 'P', '+', 0x1fffffffu);
    w[5] = n;
    w[6] = snprintf(row, sizeof row, THOR_KEYS_H_FMT, U, U, U, U, U, U, U, U);
    w[7] = snprintf(row, sizeof row, THOR_KEYS_L_FMT, U, R, R, R, R, R, R, R, R, R, R, R, R, R, R, R, R, R, R, R, R, U, U);
    w[8] = 0;
    for (unsigned i = 0; i < 8; ++i) CHECK(w[i] > 0 && w[i] + 1 < 240);
    CHECK(THOR_KEYS_REG_PRINT(0x1ffu) == 0x1ffu && THOR_KEYS_REG_PRINT(0xffffffffu) == 0x3ffu && THOR_KEYS_REG_PRINT(0x42u) == 0x42u);
    // A typical E row.
    n = snprintf(row, sizeof row, THOR_KEYS_E_HEAD, 2u);
    const uint32_t e = thor_keys_edge_pack(THOR_KEYS_KUP, 1, 61234);
    snprintf(row + n, sizeof row - (size_t)n, THOR_KEYS_E_ITEM, thor_keys_key_letter(e >> 30), (e >> 29) & 1u ? '+' : '-', e & 0x1fffffffu);
    CHECK(!strcmp(row, "[thor keys] E n=2: U+@61234"));
    printf("rows: S %d A %d AL %d R %d K %d E %d H %d L %d chars worst (row 240 incl. newline); texts once in BootLog.c\n",
           w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
}

static void test_layout() {
    CHECK(TK_WORDS <= THOR_KEYS_WORDS);
    CHECK(TK_MAP == TK_APID + 6 && TK_RAW + 6 == TK_POLLS && TK_PSHORT == TK_DB + 12 && TK_HPUB == TK_EDGE + 8 && TK_T17_CTL == TK_LDO + 20);
    CHECK(thor_fan_tlmm_page(THOR_KEYS_LID_PIN) == 0x0f111000ull);
    CHECK(thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, 0x10, 0) == 0x08000100u);
    printf("layout: %u words used of %u\n", (unsigned)TK_WORDS, THOR_KEYS_WORDS);
}

int main() {
    test_layout();
    test_ppids();
    test_guard();
    test_decode();
    test_debounce();
    test_power_publish();
    test_edges();
    test_apid();
    test_rows();
    if (failures) {printf("ThorKeysTests: %d FAILED\n", failures); return 1;}
    printf("ThorKeysTests: all passed\n");
    return 0;
}
