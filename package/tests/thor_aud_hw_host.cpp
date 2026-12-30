// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorAudHw.h against a register model.   package/tests/thor_aud_host.sh
#include "thor_aud_sim.h"
static ThorAudHw make(Sim &s) {ThorAudHw h; memset(&h, 0, sizeof h); h.io = simIo(&s); return h;}
int main() {
    {   // the lists
        CHECK(!tah_codec_ok(1, 0x3025, 0x50 + 1) && tah_codec_ok(1, 0x3025, 0x50));      // mic bias above 1.8 V
        CHECK(!tah_codec_ok(1, 0x3023, 0x3f) && !tah_codec_ok(1, 0x30d3, 0x23) && tah_codec_ok(1, 0x30d3, 0x24));
        CHECK(!tah_codec_ok(0, 0x3009, 0) && !tah_codec_ok(1, 0x3024, 0) && !tah_codec_ok(1, 0x0400, 0));
        CHECK(!tah_ok(TAH_RXM, 0x414, 1) && !tah_ok(TAH_RXM, 0x4d4, 0x7f) && tah_ok(TAH_RXM, 0x4d4, 0xff) && !tah_ok(TAH_TXM, 0x40c, 17));
        for (unsigned pin : {12, 13, 17, 18}) CHECK(!tah_ok(TAH_LPI, pin * 0x1000u, 6));    // the speakers' I2S pins
        CHECK(thor_aud_windows[TAH_TLMM].phys == 0x0f100000ull + 108 * 0x1000);
        for (uint32_t off = 0; off < 0x1000; off += 4) if (off != 0 && off != 4) CHECK(!tah_ok(TAH_TLMM, off, 0));
    }
    {   // no clock, no access
        Sim s; ThorAudHw h = make(s);
        CHECK(tah_codec_reset(&h) == 0 && s.reg[TAH_TLMM][4] == 2 && s.reg[TAH_TLMM][0] == 0x3c0);
        CHECK(tah_init(&h) == TAH_E_CORE && s.hangs == 0 && h.refused);
        (void)tah_out_off(&h); (void)tah_in_off(&h, 0);
        CHECK(s.hangs == 0);
    }
    {   // the whole way
        Sim s; s.clocks = true; ThorAudHw h = make(s); h.voted = 1;
        CHECK(tah_init(&h) == 0 && h.dev[0] == 2 && h.dev[1] == 1 && !h.refused && !h.misses);
        CHECK((s.dev[1][0x3023] & 0x3f) == 0x10 && (s.dev[1][0x3025] & 0x3f) == 0x10 && simQuiet(s) && simMicOff(s));
        CHECK(s.reg[TAH_LPI][3 * 0x1000] == 4 && s.reg[TAH_LPI][5 * 0x1000] == 6 && !s.reg[TAH_LPI].count(12 * 0x1000));
        for (int round = 0; round < 2; ++round) {
            CHECK(tah_out_path(&h) == 0 && (s.reg[TAH_RXM][0x400] & 0x3f) == 0x34 && (s.reg[TAH_RXM][0x4c0] & 0x3f) == 0x34);
            CHECK(s.reg[TAH_RXM][0x180] == 5 && s.reg[TAH_RXM][0x188] == 6 && s.dev[0][0x120] == 3 && s.dev[0][0x130] == 3 && s.dev[0][0x220] == 1);
            CHECK(s.reg[TAH_SWR_RX][0x1124] == 0x03000003 && s.reg[TAH_SWR_RX][0x1164] == 0x03000003 && s.reg[TAH_SWR_RX][0x1128] == 1);
            CHECK(tah_out_on(&h) == 0 && (s.dev[1][0x3009] & 0xfc) == 0xfc && !s.loud && !h.refused);
            CHECK((s.dev[1][0x30d3] & 0x3f) == 0x24 && (s.dev[1][0x30d6] & 0x3f) == 0x24);
            tah_out_mute(&h, 0);
            CHECK(!(s.reg[TAH_RXM][0x400] & 0x10));
            CHECK(tah_out_off(&h) == 0 && simQuiet(s) && (s.reg[TAH_RXM][0x400] & 0x30) == 0x10 && !s.loud);
            CHECK(!s.dev[0][0x120] && !s.dev[0][0x130] && !s.dev[0][0x220] && s.reg[TAH_SWR_RX][0x1124] == 3);
            for (unsigned hs = 0; hs < 2; ++hs) {
                CHECK(tah_in_on(&h, hs) == 0 && (s.reg[TAH_TXM][0x400] & 0x30) == 0x30 && s.reg[TAH_TXM][0x100] == (hs ? 2u : 8u));
                CHECK(s.reg[TAH_TXM][0x40c] == (hs ? 0u : 16u) && s.dev[1][hs ? 0x120 : 0x320] == (hs ? 2 : 8));
                CHECK((s.dev[1][hs ? 0x3023 : 0x3025] & 0xc0) == 0x40 && (s.dev[1][hs ? 0x3023 : 0x3025] & 0x3f) == 0x10);
                CHECK(s.reg[TAH_SWR_TX][hs ? 0x1224 : 0x1324] == (hs ? 0x02000001u : 0x08000103u));
                CHECK(tah_in_off(&h, hs) == 0 && simMicOff(s) && !s.reg[TAH_TXM][0x100] && !s.dev[1][0x120] && !s.dev[1][0x320]);
            }
        }
        CHECK(!h.refused && !h.misses);
        tah_wr(&h, TAH_RXM, 0x414, 5); CHECK(h.refused == 1 && !s.reg[TAH_RXM][0x414]);
    }
    {   // wrong part, wrong place, nothing there
        for (int k = 0; k < 4; ++k) {
            Sim s; s.clocks = true; ThorAudHw h = make(s); h.voted = 1;
            if (k == 0) s.reg[TAH_VA][0xc8] = 0x50;
            if (k == 1) s.reg[TAH_SWR_RX][0x544 - 4] = 0x01170223;
            if (k == 2) s.reg[TAH_SWR_TX][0x1090] = 0;
            if (k == 3) s.reg[TAH_SWR_TX][0] = 0x01000000;
            const int want[] = {TAH_E_CORE, TAH_E_ID, TAH_E_ATTACH, TAH_E_MASTER};
            const unsigned before = s.writes;
            CHECK(tah_init(&h) == want[k] && s.order.empty());
            if (k == 0) CHECK(s.writes == before);
        }
    }
    {   // the socket: the filter, the start, both directions, a plug that is in already
        for (unsigned v = 0; v < 256; ++v) {
            CHECK(tah_codec_ok(1, 0x3014, (uint8_t)v) == !(v & 0x42) && tah_codec_ok(1, 0x3015, (uint8_t)v) == !(v & 0xf6) && !tah_codec_ok(1, 0x3016, (uint8_t)v));
            CHECK(tah_codec_ok(1, 0x346b, (uint8_t)v) == (v == 0xef) && tah_codec_ok(1, 0x3471, (uint8_t)v) == (v == 0x10) && !tah_codec_ok(0, 0x3014, (uint8_t)v));
        }
        for (int in = 0; in < 2; ++in) {
            Sim s; s.clocks = true; ThorAudHw h = make(s); h.voted = 1; s.plug = in;
            CHECK(!tah_init(&h)); s.dev[1][0x3014] = 0x39; s.dev[1][0x3015] = 0x08; s.dev[1][0x3120] = 0x02; s.dev[1][0x3122] = 0xe9;   // reset values
            CHECK(!tah_jack_on(&h) && s.dev[1][0x3014] == 0xbd && s.dev[1][0x3015] == 0x09 && s.dev[1][0x3120] == 0x82 && s.dev[1][0x3122] == 0xe6 && s.dev[1][0x31b1] == 8);
            CHECK(tah_jack_event(&h) == in && !tah_jack_event(&h)); s.insert(true); CHECK(tah_jack_event(&h) == !in && !tah_jack_event(&h));
            for (int i = 0; i < 3; ++i) {s.insert(false); CHECK(tah_jack_event(&h) == 2 && !tah_jack_event(&h)); s.insert(true); CHECK(tah_jack_event(&h) == 1 && !tah_jack_event(&h));}
            CHECK(!h.refused && simQuiet(s) && simMicOff(s) && !s.hph_max);
            s.insert(false); s.dev[1][0x3014] = 0x39; CHECK(tah_jack_event(&h) == TAH_E_BACK);
        }
        for (uint8_t cut : {0, 8, 20, 200}) {
            Sim s; s.clocks = true; ThorAudHw h = make(s); h.voted = 1; h.hph_cut = cut;
            CHECK(!tah_init(&h) && !tah_out_path(&h) && !tah_out_on(&h) && (s.dev[1][0x30d3] & 0x1f) == 4 + (cut > 20 ? 20 : cut) && s.dev[1][0x30d6] == s.dev[1][0x30d3]);
        }
    }
    unsigned lost = 0;
    for (int n = 0;; ++n) {   // each codec command of a switch-on lost in turn: an error or the full state, and quiet after switch-off
        Sim s; s.clocks = true; ThorAudHw h = make(s); h.voted = 1;
        CHECK(tah_init(&h) == 0 && tah_out_path(&h) == 0);
        s.commands = 0; s.lose = n;
        const int e = tah_out_on(&h);
        const bool hit = (int)s.commands > n;
        if (e) {CHECK(simQuiet(s) || h.misses > 1); ++lost;}
        s.lose = -1;
        CHECK(tah_out_off(&h) == 0 && simQuiet(s) && !s.loud);
        if (!hit) {CHECK(e == 0); break;}
    }
    CHECK(lost > 40);
    printf("lost commands seen: %u\n%s: %lu checks, %lu failures\n", lost, failures ? "FAILED" : "PASS", checks, failures);
    return failures != 0;
}
