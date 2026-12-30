// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of ThorSd.h: a controller and card model behind the real store guard.
//   c++ -std=c++17 -Wall -Wextra -Werror -I package package/ThorSdTests.cpp package/QcomRpmh.c
#include "ThorSd.h"
#include <cstdio>
#include <cstring>
#include <set>
#include <vector>
static int checks, bad;
#define OK(x) do {++checks; if (!(x)) {++bad; printf("FAIL %d: %s\n", __LINE__, #x);}} while (0)

struct Model {
    bool present = true, sdhc = true, hs = true, hsCorrupt = false, hsStuck = false, v2 = true;
    int failReads = 0;            // this many read commands end with a data CRC error
    unsigned level = 3, plan = 0, refused = 0, stops = 0, sent = 0;
    uint64_t csize = 60000;       // CSD v2 C_SIZE
    uint32_t mode = 0, arg = 0, size = 0, count = 0, ints = 0, rsp[4] = {}, state = 0, pwr = 0, host = 0;
    bool app = false, inHs = false, acked = true, four = false;
    std::vector<uint8_t> fifo; size_t at = 0;
    std::set<uint32_t> commands;
    unsigned maxKhz = 0;
    static uint8_t content(uint64_t lba, unsigned i) {return static_cast<uint8_t>(lba * 7 + i * 3 + (lba >> 8));}
    uint32_t r(uint32_t off, unsigned width) {
        switch (off) {
            case SDR_INT: if (at < fifo.size()) return ints | SDI_READ; return ints;
            case SDR_PRESENT: case SDR_RESET: case SDR_VENDOR3: case SDR_DLL: return 0;
            case SDR_VENDOR: return 0x10a9c;            // pads left at 1.8 V by somebody else
            case SDR_CLOCK: return 2;
            case SDR_PWR_ST: return pwr;
            case SDR_DATA: {
                uint32_t v = 0;
                for (int k = 0; k < 4; ++k) v |= uint32_t(at < fifo.size() ? fifo[at++] : 0xee) << (8 * k);
                if (at >= fifo.size()) ints |= SDI_END;
                return v;
            }
        }
        OK(width == 4 && off >= SDR_RSP && off < SDR_RSP + 16);
        return rsp[(off - SDR_RSP) / 4 & 3];
    }
    void w(uint32_t off, unsigned width, uint32_t v) {
        const uint32_t ctx = off == SDR_CMD ? arg : off == SDR_VENDOR ? 0x10a9cu : 0;
        if (!thor_sd_store_ok(level, THOR_SD_W_SDC, off, width, v, ctx, mode)) {++refused; printf("refused %x %u %x\n", off, width, v); return;}
        switch (off) {
            case SDR_ARG: arg = v; break;
            case SDR_MODE: mode = v; break;
            case SDR_BLKSZ: size = v; break;
            case SDR_BLKCNT: count = v; break;
            case SDR_HOST: host = v; break;
            case SDR_INT: ints &= ~v; break;
            case SDR_RESET: fifo.clear(); at = 0; ints = 0; if (v == 1) {host = 0; pwr = 0;} break;
            case SDR_POWER: pwr = 2; acked = false; break;
            case SDR_PWR_CLR: pwr &= ~v; break;
            case SDR_PWR_CTL: acked = v & 1; break;
            case SDR_VENDOR: OK((v >> 15 & 3) == 1); break;
            case SDR_CMD: run(v); break;
        }
    }
    bool clock(unsigned p) {plan = p; if (thor_sd_plans[p].khz > maxKhz) maxKhz = thor_sd_plans[p].khz; return true;}
    void us(unsigned) {}
    void put(uint64_t lba, unsigned n) {fifo.resize(512 * n); at = 0; for (unsigned b = 0; b < n; ++b) for (unsigned i = 0; i < 512; ++i) fifo[512 * b + i] = content(lba + b, i);}
    void run(uint32_t c) {
        ++sent; commands.insert(c);
        const unsigned index = c >> 8;
        const bool wasApp = app; app = false;
        if (!present || !acked) {ints = 1u << 16 | 1u << 15; return;}
        ints = SDI_RSP; memset(rsp, 0, sizeof rsp);
        switch (index) {
            case 0: state = 0; inHs = false; four = false; break;
            case 8: if (!v2) ints = 1u << 16; rsp[0] = 0x1aa; break;
            case 55: app = true; break;
            case 41: OK(wasApp); rsp[0] = (++polls > 3 ? 1u << 31 : 0) | (sdhc ? 1u << 30 : 0) | 0xff8000; break;
            case 2: state = 2; break;
            case 3: state = 3; rsp[0] = 0xabcd0000; break;
            case 9: OK(arg == 0xabcd0000);
                if (sdhc) {rsp[3] = 1u << 22; rsp[1] = uint32_t(csize) << 8;}
                else {rsp[2] = 9u << 8 | (4000u >> 10); rsp[1] = (4000u & 1023) << 22 | 7u << 7;} break;
            case 7: state = 4; ints |= SDI_END; break;
            case 13: if (arg != 0xabcd0000) ints = 1u << 16; rsp[0] = state << 9; break;
            case 16: break;
            case 6:
                if (wasApp) {four = true; break;}
                OK(size == 64 && count == 1);
                fifo.assign(64, 0); at = 0; fifo[13] = hs ? 3 : 1; fifo[16] = hs && !(hsStuck && arg >> 31) ? 1 : 0; if (arg >> 31 && hs && !hsStuck) inHs = true; break;
            case 12: ++stops; ints |= SDI_END; break;
            case 17: case 18: {
                OK(state == 4 && size == 512 && ((host & 2) != 0) == four && (index == 18) == (count > 1));
                if (failReads) {--failReads; ints |= 1u << 21; break;}
                put(sdhc ? arg : arg / 512, count); if (!sdhc) OK(arg % 512 == 0);
                if (plan == 2) {OK(inHs && host == 6); if (hsCorrupt) fifo[100] ^= 1;}
                break;}
            default: OK(!"command the model does not know");
        }
    }
    unsigned polls = 0;
};
static bool same(const std::vector<uint8_t> &b, uint64_t lba, unsigned n) {
    for (unsigned k = 0; k < n; ++k) for (unsigned i = 0; i < 512; ++i) if (b[512 * k + i] != Model::content(lba + k, i)) return false;
    return true;
}

int main() {
    std::vector<uint8_t> b(512 * 128);
    {   // SDHC card, 37.5 MHz
        Model m; ThorSdCard<Model> c(m);
        OK(c.controller()); OK(c.identify() == SD_OK); OK(c.blocks == 60001ull * 1024); OK(c.khz == 37500 && m.maxKhz == 37500);
        OK(c.read(5, 128, b.data()) && same(b, 5, 128)); OK(c.read(c.blocks - 1, 1, b.data()) && same(b, c.blocks - 1, 1));
        OK(!c.read(c.blocks, 1, b.data())); OK(!c.read(c.blocks - 1, 2, b.data())); OK(!c.read(0, 129, b.data())); OK(!c.read(~0ull, 2, b.data()));
        m.failReads = 2; OK(c.read(9, 8, b.data()) && same(b, 9, 8)); OK(m.stops >= 2);
        m.failReads = 3; OK(!c.read(9, 8, b.data())); m.failReads = 0;
        OK(c.alive()); m.present = false; OK(!c.alive()); OK(!c.read(0, 1, b.data())); OK(c.identify() == SD_NO_CARD);
        m.present = true; m.polls = 0; OK(c.identify() == SD_OK && c.read(3, 2, b.data()) && same(b, 3, 2));
        OK(m.refused == 0);
        for (uint32_t x : m.commands) {const unsigned i = x >> 8; OK(i != 24 && i != 25 && i != 27 && i != 28 && i != 32 && i != 33 && i != 38 && i != 42 && i != 56);}
    }
    {Model m; m.hsCorrupt = true; ThorSdCard<Model> c(m); OK(c.controller() && c.identify() == SD_OK && c.khz == 25000 && m.host == 2 && c.read(1, 1, b.data()) && same(b, 1, 1));}
    {Model m; m.hs = false; ThorSdCard<Model> c(m); OK(c.controller() && c.identify() == SD_OK && c.khz == 25000 && m.maxKhz == 25000);}
    {Model m; m.hsStuck = true; ThorSdCard<Model> c(m); OK(c.controller() && c.identify() == SD_OK && c.khz == 25000);}
    {Model m; m.sdhc = false; m.v2 = false; ThorSdCard<Model> c(m); OK(c.controller() && c.identify() == SD_OK); OK(c.blocks == 4001ull * 512);
     OK(c.read(77, 3, b.data()) && same(b, 77, 3));}
    {Model m; m.present = false; ThorSdCard<Model> c(m); OK(c.controller() && c.identify() == SD_NO_CARD && m.sent < 5);}

    // Commands: exhaustive over all 65536 command words against a list written here on its own.
    const std::set<uint32_t> allowed = {0x0000, 0x0209, 0x031a, 0x061a, 0x063a, 0x071b, 0x081a, 0x0909, 0x0cdb, 0x0d1a, 0x101a, 0x113a, 0x123a, 0x2902, 0x371a};
    unsigned wrong = 0;
    for (uint32_t c = 0; c < 65536; ++c) {
        bool any = false;
        for (uint32_t a : {0u, 2u, 0x1aau, 512u, 0x40ff8000u, THOR_SD_HS_SET}) for (uint32_t md : {0u, 0x12u, 0x36u, 0x02u, 0x26u}) {
            const bool ok = thor_sd_store_ok(3, THOR_SD_W_SDC, SDR_CMD, 2, c, a, md);
            any |= ok;
            if (ok && (c & 0x20) && !(md & 0x10)) ++wrong;      // data out
        }
        if (any != (allowed.count(c) != 0)) ++wrong;
    }
    OK(wrong == 0);
    OK(!thor_sd_cmd_ok(0x0d1a, 0, 0x12u)); OK(!thor_sd_cmd_ok(0x0cdb, 0, 0x02u));   // no data mode left on a command without data
    OK(!thor_sd_cmd_ok(0x2902, 0x41ff8000u, 0));                // 1.8 V request
    for (unsigned width : {1u, 2u, 4u}) for (uint32_t v : {0u, 1u, ~0u}) OK(!thor_sd_store_ok(3, THOR_SD_W_SDC, SDR_DATA, width, v, 0, 0));
    for (uint32_t md : {0x02u, 0x22u, 0x26u, 0x01u, 0x13u}) OK(!thor_sd_store_ok(3, THOR_SD_W_SDC, SDR_MODE, 2, md, 0, 0));
    OK(!thor_sd_store_ok(3, THOR_SD_W_SDC, SDR_POWER, 1, 0xb, 0, 0)); OK(!thor_sd_store_ok(3, THOR_SD_W_SDC, 0x3e, 2, 8, 0, 0));
    // Level 1 stores nothing.
    for (unsigned w = 0; w < THOR_SD_NWIN; ++w) for (uint32_t off = 0; off < 0x300; ++off) for (unsigned width : {1u, 2u, 4u}) for (uint32_t v : {0u, 1u, 2u, 0xfu, THOR_SD_PIN_VALUE})
        if (thor_sd_store_ok(1, w, off, width, v, 0, 0) || thor_sd_store_ok(0, w, off, width, v, 0, 0)) {OK(!"store below level 2");}
    // GCC: SM8550 offsets, reset line and the Odin's offsets refused.
    OK(thor_sd_win_phys[THOR_SD_W_GCC] + SDG_CMD == 0x114018 && thor_sd_win_phys[THOR_SD_W_GCC] + SDG_AHB == 0x114010);
    for (uint32_t off : {0x00u, 0x08u, 0x0cu, 0x14u, 0x2cu}) OK(!thor_sd_store_ok(3, THOR_SD_W_GCC, off, 4, 1, 0, 0));
    OK(!thor_sd_store_ok(3, THOR_SD_W_GCC, SDG_CFG, 4, 11u | 6u << 8, 0, 0));        // 50 MHz, above the DT limit
    OK(thor_sd_store_ok(3, THOR_SD_W_GCC, SDG_CFG, 4, 0x60fu, 0, 0) && thor_sd_plans[0].cfg == 0x2017 && THOR_SD_N == 0xfc && THOR_SD_D == 0xfb);
    // Pads: clk 16 mA no pull, cmd and data 10 mA pull-up, the other bits kept.
    OK(THOR_SD_PIN_VALUE == 0x1fc4u + 0x20u); OK(thor_sd_store_ok(2, THOR_SD_W_PIN, 0, 4, 0xffff0000u | 0x2000u | THOR_SD_PIN_VALUE, ~0u, 0));
    OK(!thor_sd_store_ok(2, THOR_SD_W_PIN, 0, 4, THOR_SD_PIN_VALUE, ~0u, 0)); OK(!thor_sd_store_ok(2, THOR_SD_W_PIN, 4, 4, THOR_SD_PIN_VALUE, 0, 0));
    // Rails.
    const uint32_t l8 = 0x41200, l9 = 0x41300;
    for (uint32_t rail : {l8, l9}) {
        OK(thor_sd_vote_ok(l8, l9, rail, 2960)); OK(thor_sd_vote_ok(l8, l9, rail + 4, 1)); OK(thor_sd_vote_ok(l8, l9, rail + 4, 0)); OK(thor_sd_vote_ok(l8, l9, rail + 8, 7));
        for (uint32_t mv : {0u, 1800u, 2952u, 3008u, 3300u}) OK(!thor_sd_vote_ok(l8, l9, rail, mv));
        OK(!thor_sd_vote_ok(l8, l9, rail + 12, 1)); OK(!thor_sd_vote_ok(l8, l9, rail + 4, 2));
    }
    OK(!thor_sd_vote_ok(l8, l9, 0x41700, 2960)); OK(!thor_sd_vote_ok(l8, l8, l8, 2960)); OK(!thor_sd_vote_ok(0, l9, 0, 2960)); OK(!thor_sd_vote_ok(0x30000, l9, l9, 2960));
    for (uint32_t id : {0x20000u, 0x30000u}) {   // the whole request passes its guard, TCS 1 and 3 do not
        const QcomRscLayout l = qcom_rsc_layout(id);
        const uint32_t a = l9 + 4, v = 1; QcomRpmhWrite w[16];
        for (unsigned tcs = 1; tcs < 4; ++tcs) {
            const unsigned n = qcom_rpmh_active_request(&l, tcs, &a, &v, 1, w, 16); unsigned pass = 0;
            for (unsigned i = 0; i < n; ++i) pass += thor_sd_rsc_ok(&l, 0xd00 + w[i].offset, w[i].value, a, v) != 0;
            OK(tcs == 2 ? pass == n && n == 9 : pass == 0);
        }
        OK(!thor_sd_rsc_ok(&l, 0xd00 + l.tcs_stride * 2 + l.cmd_data, 0, a, v));
    }
    {uint32_t t[TSD_WORDS]; for (auto &x : t) x = ~0u; char row[400]; const int n = snprintf(row, sizeof row, THOR_SD_FMT, THOR_SD_ARGS(t)); printf("row %d\n", n); OK(n < 240);}
    printf("ThorSd: %d checks, %d failed\n", checks, bad);
    return bad != 0;
}
