// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorSpk.cpp and ThorSpkHw.h over simulated registers.   package/tests/thor_aud_host.sh
#include <map>
#include <stdlib.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wextra"
#ifndef __clang__
#pragma GCC diagnostic ignored "-Wvolatile"
#endif
#include "../ThorSpk.cpp"
#pragma GCC diagnostic pop
static unsigned long checks, failures;
#define CHECK(x) do {++checks; if (!(x)) {++failures; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x);}} while (0)
// thor-aud=9: a read of a block without its clock is a hang
struct Regs {
    std::map<uint32_t, uint32_t> r[TSK_WINDOWS];
    bool lpass = false;
    unsigned hangs = 0, se = 0, lpi = 0;
};
static uint32_t regRd(void *c, unsigned w, uint32_t off) {
    Regs &g = *(Regs *)c;
    if (w == TSK_SE2) {++g.se; if ((g.r[TSK_VOTE][8] & 0x1180) != 0x1180 || g.r[TSK_S2][0x3c] >> 31 || g.r[TSK_HALT][0x144] >> 31) ++g.hangs;}
    if (w >= TSK_L12) {++g.lpi; if (!g.lpass) ++g.hangs;}
    return g.r[w][off];
}
static void survey() {
    for (unsigned bits = 0; bits < 128; ++bits) {   // each vote, each branch, the clock source
        Regs g; uint32_t k[TSPK_WORDS] = {}; ThorSpk s = {}; s.k = k; s.io = {&g, regRd};
        g.r[TSK_VOTE][8] = 0x443c0200u | (bits & 1 ? 1u << 12 : 0) | (bits & 2 ? 1u << 8 : 0) | (bits & 4 ? 1u << 7 : 0);
        g.r[TSK_S2][0x3c] = bits & 8 ? 0 : 0x80000000u; g.r[TSK_HALT][0x144] = bits & 16 ? 0x4000 : 0x80004000u; g.r[TSK_HALT][0x140] = 0x80000002u;
        g.r[TSK_S2][0x44] = bits & 32 ? 0x100000 : 0x100500; g.r[TSK_SE2][0x68] = 0x302; g.r[TSK_T100][0] = 0x201; g.r[TSK_L12][0] = 0x2c8;
        g.lpass = bits & 64;
        tsk_survey(&s);
        const bool on = (bits & 63) == 63;
        CHECK(!g.hangs && !s.refused && g.se == (on ? 7u : 0u) && !k[TSPK_GATE] == on && k[TSPK_SE] == (on ? 0x302u : 0u) && k[TSPK_PIN + 4] == 0x201 && !g.lpi);
        if (g.lpass) {tsk_survey_lpi(&s); CHECK(k[TSPK_LPI_READ] == 1 && k[TSPK_LPI] == 0x2c8 && g.lpi == 8 && !g.hangs);}
        const unsigned lpi = g.lpi, se = g.se;
        CHECK(!tsk_rd(&s, TSK_L12, 0) && g.lpi == lpi);
        s.open = 0; CHECK(!tsk_rd(&s, TSK_SE2, 0x68) && g.se == se && s.refused == 2);
    }
}
// ---- levels 6 and up: SE2 with the GENI command registers, two amplifiers, pins. A made-up file: no value of the real one is here. ----
#include <vector>
static std::vector<uint8_t> gFile;
static void w32(std::vector<uint8_t> &f, uint32_t at, uint32_t v) {for (unsigned i = 0; i < 4; ++i) f[at + i] = (uint8_t)(v >> (8 * i));}
static void sumPart(std::vector<uint8_t> &f, uint32_t at, uint32_t n) {uint32_t s = 0; for (uint32_t i = 4; i < n; ++i) s += f[at + i]; w32(f, at, s);}
static const uint32_t kAt[4] = {0x150, 0x8f24, 0xa80c, 0x135e0}, kLen[4] = {0x8dd4, 0x18e8, 0x8dd4, 0x18e8};
static std::vector<uint8_t> makeFile() {
    std::vector<uint8_t> f(TSA_BYTES);
    w32(f, 0, 0x0a15f908); w32(f, 0x34, 0x100); w32(f, 0x38, 4); w32(f, 0x3c, 0x50);
    for (unsigned i = 0; i < 4; ++i) {
        const uint32_t d = 0x50 + 64 * i, b = kAt[i];
        w32(f, d, 2); w32(f, d + 20, 0xffff0000u | i / 2); w32(f, d + 24, (i & 1 ? 10u : 0u) << 16 | 0xffffu); w32(f, d + 28, 7); w32(f, d + 32, kLen[i]); w32(f, d + 36, b);
        if (i & 1) continue;
        w32(f, b + 4, 0x01000000); w32(f, b + 8, 0x2000); w32(f, b + 16, kLen[i] - 60); w32(f, b + 60, 4);
        const uint32_t type[4] = {0, 0x10, 0x21, 0x12}, len[4] = {60 + 4 + 4 * 20, 60 + 12 + 400, 60 + 12 + 600, 0};
        uint32_t off = 36;
        for (unsigned p = 0; p < 4; ++p) {
            const uint32_t n = p == 3 ? kLen[i] - 60 - off : len[p], at = b + 60 + off;
            w32(f, b + 64 + 8 * p, off); w32(f, b + 68 + 8 * p, n);
            w32(f, at + 4, 0x01000000); w32(f, at + 8, type[p]); w32(f, at + 16, n - 60);
            for (uint32_t j = 72; j < n; ++j) f[at + j] = (uint8_t)(j * 7 + i);
            if (p == 0) {
                static const uint16_t r[20][2] = {{3, 0x1111}, {4, 0x5240}, {5, 0x8000}, {6, 0x0101}, {8, 0x2e08}, {9, 0x9999}, {0x14, 0x1414}, {0x16, 0x86ba}, {0x17, 0x4412}, {0x18, 0x900f},
                    {0x38, 0x3838}, {0x43, 0}, {0x44, 0x7000}, {0x47, 0x4747}, {0x4a, 0x1000}, {0x4b, 0x08ab}, {0x51, 0x5151}, {0x52, 0x5252}, {0x60, 0x6060}, {0x6d, 0x6d6d}};
                w32(f, at + 60, 20);
                for (unsigned k = 0; k < 20; ++k) w32(f, at + 64 + 4 * k, r[k][0] | (uint32_t)(r[k][1] + (r[k][0] == 6 ? i : 0)) << 16);
            }
            if (p == 1) {w32(f, at + 60, 0x9b00); w32(f, at + 64, (n - 72) / 4); w32(f, at + 68, 4);}
            if (p == 2) {w32(f, at + 60, 0xffff0005); w32(f, at + 64, 0x8980); w32(f, at + 68, n - 72);}
            sumPart(f, at, n); off += n;
        }
        sumPart(f, b, kLen[i]);
    }
    return f;
}
struct Chip {uint16_t r[128]; bool up; uint32_t at; std::map<uint32_t, uint16_t> mem;};
static ThorSpkSide gSides[2];
struct Board {
    std::map<uint32_t, uint32_t> reg[TSK_WINDOWS];
    Chip a[2] = {};
    bool bitclk = true, touch = true, vote_bad = false, stuck_low = false, no_ack_cancel = false, lpass = true;
    uint32_t irq = 0; std::vector<uint8_t> tx; std::vector<uint32_t> rx; uint8_t ptr[2] = {0, 0};
    unsigned transfers = 0, loud = 0, hangs = 0, stores = 0, open_us = 0;
    uint64_t us = 0;
    int nack = -1, silent = -1, corrupt = -1, vol_lost = -1;   // transfer numbers
    uint32_t wrong_id = 0, status_or = 0, status_and = 0xffff; int status_from = 1 << 30;
    int cmd = 0;
    int bad_mem = -1, crc_bad = 0; bool wdt_stop = false, wds = false, rom_bad = false; unsigned mem_open = 0;   // the memory word that is lost
    // When a store in 0x43 0x44 0x4a 0x4b is taken; elsewhere it is acknowledged and ignored. Measured (T188C): 0x44, powered down, reads 0.
    // Which condition it is, and that the other three behave alike, is assumed; the code has to pass under each but NEVER.
    enum {AWAKE, MEMCLK, RUNNING, NEVER} sec = RUNNING;
    bool sec_lost = false, mem_run = false;             // those four are cleared by a power down; the memory answers in Linux' state (0x04 = 5344) only
    unsigned early = 0;                                 // the chip DSP ran with a wrong 0x43, 0x44 or 0x4a
    bool one_word = false;                              // of a longer store to 0x41 only the first word is taken
    unsigned floor = 320; int last_vol = -1; unsigned jumps = 0;   // the loudest volume allowed; the largest rise while open, in steps
    std::vector<uint32_t> wire;                         // every transfer and wait
    std::vector<bool> bulk;                             // transfer n carried a word of the program or configuration
};
static bool secTaken(const Board &b, const Chip &c) {
    const bool awake = !(c.r[4] & 1), clock = awake && b.bitclk && b.reg[TSK_L12].count(0) && b.reg[TSK_L12].at(0) == 0x2c8;   // no bit clock before the I2S pins are set
    return b.sec == Board::AWAKE ? awake : b.sec == Board::MEMCLK ? awake && (clock || !(c.r[0x18] & 8)) : b.sec == Board::RUNNING ? clock && !(c.r[4] & 2) : false;
}
static void chipReset(Chip &c, bool up) {memset(c.r, 0, sizeof c.r); c.r[0] = 0x2066; c.r[4] = 0x0107; c.r[0x78] = 0xd00c; c.r[0x7a] = 0xc0f8; c.up = up; c.mem.clear(); c.mem[0x1f40] = 0xff99;}   // reset: muted, powered down, volume field 0 (data sheet)
static bool audible(const Chip &c) {return c.up && !(c.r[4] & 0x103);}
static void look(Board &b) {for (auto &c : b.a) if (audible(c) && (c.r[5] & 0x3ff) < b.floor) ++b.loud;}
static uint16_t chipRead(Board &b, unsigned i, unsigned r) {
    Chip &c = b.a[i];
    if (r == 0 && b.wrong_id == i + 1) return 0x2055;
    if (r == 0x41) return (b.rom_bad && c.at == 0x1f40) || (b.mem_run && (c.r[4] & 3)) ? 0 : c.mem.count(c.at) ? c.mem[c.at] : 0;
    if (r == 0x21) return 0x2eb;
    if (r == 0x22) return i ? 0x3f0 : 0x019;
    if (r == 0x42) return b.wdt_stop || (c.r[4] & 5) ? 0x5400 : 0x5467;
    if (r == 0x20) {   // the check covers what was loaded: every word of the file's part, at its place
        const uint32_t on = c.r[0x4b] & 0x3000;
        const ThorSpkSide &f = gSides[i];
        const bool cfg = on == 0x1000;
        const uint32_t base = cfg ? 0x9b00 : 0x8980, bytes = cfg ? f.cfg_bytes : f.fw_bytes; const uint8_t *d = cfg ? f.cfg : f.fw;
        bool good = (on == 0x1000 || on == 0x2000) && (c.r[0x17] & 1) && (c.r[4] & 0x107) == 0x104 && (c.r[0x4b] & 0xfff) == (cfg ? 0xd80 : 0x4c0) + bytes / 4 - 1;
        for (uint32_t k = 0; k < bytes / 2 && good; ++k) good = c.mem.count(base + k) && c.mem[base + k] == (d[2 * k] | d[2 * k + 1] << 8);
        return good && b.crc_bad != (cfg ? 2 : 1) ? 0x4500 : 0x3500;
    }
    if (r == 1) {
        uint32_t v = c.r[4] & 1 ? 0 : b.bitclk ? 0x011 : 0x020;
        if (!(c.r[4] & 3) && b.bitclk) v |= 0x300;
        if ((int)b.transfers >= b.status_from) v = (v | b.status_or) & b.status_and;
        if (b.wds) v |= 0x40;
        return (uint16_t)v;
    }
    return c.r[r];
}
static void finishWrite(Board &b) {
    const unsigned i = ((b.reg[TSK_SE2][0x600] >> 9) & 0x7f) - 0x34;
    if (i > 1 || !b.a[i].up) {b.irq |= 1u << 10 | GENI_M_CMD_DONE; return;}
    if (b.tx.empty()) {CHECK(false); return;}
    b.ptr[i] = b.tx[0];
    b.bulk.resize(b.transfers); b.bulk[b.transfers - 1] = b.tx[0] == 0x41 && b.tx.size() > 1;
    b.wire.push_back(0x1000000u | i << 16 | (uint32_t)b.tx.size());
    for (uint8_t x : b.tx) b.wire.push_back(x);
    Chip &chip = b.a[i];
    if (b.tx[0] == 0x40 || b.tx[0] == 0x41) {
        if (b.tx.size() > 1 && (audible(chip) || (chip.r[4] & 1) || (chip.r[0x18] & 8))) ++b.mem_open;   // only muted, powered, on the oscillator
        if (b.tx[0] == 0x40) {CHECK(b.tx.size() == 3); chip.at = (uint32_t)(b.tx[1] << 8 | b.tx[2]);}
        else for (size_t k = 1; k + 1 < b.tx.size() && (!b.one_word || k < 3); k += 2, ++chip.at) if ((int)chip.at != b.bad_mem) chip.mem[chip.at] = (uint16_t)(b.tx[k] << 8 | b.tx[k + 1]);
    } else if (b.tx.size() == 3) {
        const unsigned r = b.tx[0] & 127;
        if (r == 5 && audible(chip)) {const unsigned was = chip.r[5] & 0x3ff, to = (unsigned)(b.tx[1] << 8 | b.tx[2]) & 0x3ff; if (was > to && was - to > b.jumps) b.jumps = was - to;}
        if ((r != 0x43 && r != 0x44 && r != 0x4a && r != 0x4b) || secTaken(b, chip)) chip.r[r] = (uint16_t)(b.tx[1] << 8 | b.tx[2]);
        if (r == 4 && (chip.r[4] & 1) && b.sec_lost) chip.r[0x43] = chip.r[0x44] = chip.r[0x4a] = chip.r[0x4b] = 0;
    }
    else CHECK(b.tx.size() == 1);
    if (audible(chip) && !(chip.r[4] & 4) && chip.r[0x4a] != 0x1f3f) ++b.loud;   // the chip DSP without its calibration
    if (!(chip.r[4] & 5) && (chip.r[0x43] != gSides[i].value[0x43] || chip.r[0x44] != gSides[i].value[0x44] || chip.r[0x4a] != 0x1f3f)) ++b.early;
    look(b);
    b.irq |= GENI_M_CMD_DONE;
}
static uint32_t boardRd(void *c, unsigned w, uint32_t off) {
    Board &b = c ? *(Board *)c : *(Board *)nullptr;
    if (w == TSK_SE2) {
        if ((b.reg[TSK_VOTE][8] & 0x1180) != 0x1180) ++b.hangs;
        if (off == GENI_M_IRQ_STATUS) return b.irq | (b.reg[w][GENI_TX_WATERMARK] && b.cmd == 1 ? GENI_M_TX_WATERMARK : 0);
        if (off == GENI_RX_FIFO_STATUS) return (uint32_t)b.rx.size();
        if (off == GENI_RX_FIFO) {if (b.rx.empty()) return 0; const uint32_t v = b.rx.front(); b.rx.erase(b.rx.begin()); return v;}
        if (off == GENI_TX_FIFO_STATUS || off == GENI_STATUS) return 0;
    }
    if (w >= TSK_L12 && !b.lpass) ++b.hangs;
    if (w >= TSK_T20 && off == 4) {const uint32_t ctl = b.reg[w][0]; return ctl & 0x200 ? (b.reg[w][4] & 2) | (b.reg[w][4] & 2) >> 1 : b.stuck_low ? 0u : 1u;}
    if (w == TSK_S2 && off == 0x3c) return b.reg[TSK_VOTE][8] & 1u << 12 ? 0u : 0x80000000u;
    if (w == TSK_HALT && off == 0x144) return b.reg[TSK_VOTE][8] & 1u << 8 ? 0x4000u : 0x80004000u;
    return b.reg[w][off];
}
static void boardWr(void *c, unsigned w, uint32_t off, uint32_t v) {
    Board &b = *(Board *)c;
    ++b.stores; b.reg[w][off] = v;
    if (w >= TSK_L12 && !b.lpass) ++b.hangs;
    for (unsigned i = 0; i < 2; ++i) {   // the reset pins
        const unsigned p = i ? TSK_T100 : TSK_T103;
        const bool up = !(b.reg[p][0] & 0x200) || (b.reg[p][4] & 2);
        if (up != b.a[i].up) chipReset(b.a[i], up);
    }
    if (w != TSK_SE2) return;
    if (off == GENI_M_IRQ_CLEAR) b.irq &= ~v;
    if (off == GENI_M_CMD_CTRL) {if (!b.no_ack_cancel) b.irq |= v & 4 ? GENI_M_CMD_CANCEL : GENI_M_CMD_ABORT; b.cmd = 0;}
    if (off == GENI_TX_FIFO) {
        for (unsigned k = 0; k < 4 && b.tx.size() < b.reg[w][GENI_TX_LEN]; ++k) b.tx.push_back((uint8_t)(v >> (8 * k)));
        if (b.tx.size() == b.reg[w][GENI_TX_LEN]) {b.cmd = 0; finishWrite(b);}
    }
    if (off != GENI_M_CMD0) return;
    const bool read = v >> 27 == GENI_OP_READ;
    const unsigned i = ((v >> 9) & 0x7f) - 0x34;
    CHECK(i < 2);
    if (!read) {
        const int n = (int)b.transfers++;
        if (b.vol_lost >= 0 && n >= b.vol_lost) for (auto &a : b.a) a.r[5] &= 0xfc00;
        b.tx.clear(); b.cmd = 1;
        if (n == b.nack) {b.cmd = 0; b.irq |= 1u << 10 | GENI_M_CMD_DONE;}
        if (n == b.silent) b.cmd = 0;
        return;
    }
    b.wire.push_back(0x2000000u | i << 16 | b.reg[w][GENI_RX_LEN]);
    uint16_t value = chipRead(b, i, b.ptr[i]);
    if ((int)b.transfers - 1 == b.corrupt) value ^= 0x0400;
    CHECK(b.reg[w][GENI_RX_LEN] == 2);
    b.rx.push_back(value >> 8 | (value & 0xffu) << 8); b.irq |= GENI_M_CMD_DONE;
}
static void boardUs(void *c, uint32_t us) {Board &b = *(Board *)c; b.us += us; b.wire.push_back(0x3000000u | us); for (auto &a : b.a) if (audible(a)) b.open_us += us;}
static int boardVote(void *c, uint32_t bits) {Board &b = *(Board *)c; if (b.vote_bad) return -1; b.reg[TSK_VOTE][8] |= bits; return 0;}
static int boardTouch(void *c) {return ((Board *)c)->touch;}
struct Rig {
    Board b; ThorSpk s = {}; uint32_t k[TSPK_WORDS] = {};
    explicit Rig(unsigned level) {
        for (auto &a : b.a) chipReset(a, true);
        b.reg[TSK_VOTE][8] = 0x443c0200; b.reg[TSK_S2][0x44] = 0x100000; b.reg[TSK_SE2][0x68] = 0x302;
        for (unsigned i = 0; i < 4; ++i) b.reg[TSK_L12 + i][0] = 0x101 + i;
        s.k = k; s.level = level; s.io = {&b, boardRd, boardWr, boardUs, boardVote, boardTouch, nullptr, nullptr};
        for (unsigned i = 0; i < 2; ++i) {CHECK(!thor_spk_acf(gFile.data(), TSA_BYTES, i, &s.side[i])); gSides[i] = s.side[i];}
    }
    bool off() {return !(boardRd(&b, TSK_T100, 4) & 1) && !(boardRd(&b, TSK_T103, 4) & 1) && (b.reg[TSK_T100][0] & 0x200) && (b.reg[TSK_T103][0] & 0x200);}
};
static const unsigned kSteps = 7;
static int step(Rig &r, unsigned n) {   // the calls of ThorAudCore.h in its order
    switch (n) {
    case 0: return tsk_load(&r.s);
    case 1: return tsk_pins(&r.s, 1);
    case 2: return tsk_power(&r.s);
    case 3: return r.s.level > TSK_LV_MUTED ? tsk_unmute(&r.s) : 0;
    default: return tsk_check(&r.s);
    }
}
static int runAll(Rig &r, unsigned steps = kSteps) {
    int e = 0;
    for (unsigned i = 0; i < steps && !e; ++i) e = step(r, i);
    return e;
}
static void over(Rig &r, bool fault) {   // as ThorAudCore.h does it: amplifiers, then pins
    (void)tsk_down(&r.s); if (fault) r.s.latched = 1; (void)tsk_pins(&r.s, 0);
    CHECK(r.off() && !r.b.loud && !r.b.hangs && !r.b.early);
    for (unsigned i = 0; i < 4; ++i) CHECK(r.b.reg[TSK_L12 + i][0] == 0x101 + i);
    if (!fault) return;
    const unsigned stores = r.b.stores, transfers = r.b.transfers;
    CHECK(tsk_load(&r.s) == TSK_E_LATCHED && tsk_power(&r.s) == TSK_E_LATCHED && tsk_unmute(&r.s) == TSK_E_LATCHED && tsk_check(&r.s) == TSK_E_LATCHED);
    CHECK(r.b.stores == stores && r.b.transfers == transfers);
}
// Start, checks, pause, start, stop: every byte on the bus and every wait.
static const uint64_t kWire6 = 0x32e973504cc983b9ull, kWire7 = 0xb3f2f0ba20e2f8feull, kWire8 = 0xb5780ab39b9660aaull;
static uint64_t wireSum(unsigned level, void (*idle)(void *) = nullptr) {
    Rig r(level); r.s.idle = idle;
    CHECK(!runAll(r)); (void)tsk_down(&r.s); (void)tsk_pins(&r.s, 0); CHECK(!runAll(r)); (void)tsk_down(&r.s); (void)tsk_pins(&r.s, 0);
    uint64_t h = 0xcbf29ce484222325ull;
    for (uint32_t v : r.b.wire) for (unsigned i = 0; i < 4; ++i) h = (h ^ (uint8_t)(v >> (8 * i))) * 0x100000001b3ull;
    const int full = (int)r.b.transfers;
    for (int how = 0; how < 3; ++how) for (int n = 0; n < full / 2; n += level == 8 ? 97 : 1) {   // the same with a NACK, silence or a wrong read at transfer n
        Rig q(level); q.s.idle = idle; (how == 0 ? q.b.nack : how == 1 ? q.b.silent : q.b.corrupt) = n;
        (void)runAll(q); (void)tsk_down(&q.s); (void)tsk_pins(&q.s, 0);
        for (uint32_t v : q.b.wire) for (unsigned i = 0; i < 4; ++i) h = (h ^ (uint8_t)(v >> (8 * i))) * 0x100000001b3ull;
    }
    if (getenv("THOR_WIRE")) printf("wire level %u: %zu words, %016llx\n", level, r.b.wire.size(), (unsigned long long)h);
    return h;
}
// Recorded with ThorSpkHw.h of b8e8b22, whose levels 6 and 7 passed on the device.
// Level 8 with that of dacd879, which passed in rounds T189A and T189C. With the microphone's idle call the bytes are the same.
static unsigned gIdles;
static void wireSame() {
    CHECK(wireSum(6) == kWire6); CHECK(wireSum(7) == kWire7); CHECK(wireSum(8) == kWire8);
    CHECK(wireSum(8, [](void *) {++gIdles;}) == kWire8 && gIdles > 12000);
}
static void levels(unsigned level) {
    int full = 0;
    std::vector<bool> bulk;
    auto skip = [&](int n) {return n < (int)bulk.size() && bulk[n] && n % 41;};   // of the DSP data every 41st word
    {
        Rig r(level);
        CHECK(!runAll(r) && !r.s.refused && !r.s.error);
        for (unsigned i = 0; i < 2; ++i) {
            CHECK(r.b.a[i].r[4] == (level == 6 ? 0x5344 : level == 7 ? 0x5244 : 0x5240) && r.b.a[i].r[5] == (level == 6 ? 0x83ff : 0x8140) && r.b.a[i].r[8] == 0x2c08);
            if (level == 8) CHECK(r.b.a[i].r[0x4a] == 0x1f3f && r.s.vcalb[i] == 0x1f3f && r.s.dsp_ok[i] && !r.b.mem_open);
            for (unsigned x = 9; x < 0x7e; ++x) if (x != 0x78 && x != 0x7a && (level != 8 || x != 0x4a)) CHECK(r.b.a[i].r[x] == (r.s.side[i].has[x] && (level == 8 || (x != 0x43 && x != 0x44 && x != 0x4a && x != 0x4b)) ? r.s.side[i].value[x] : 0));
        }
        CHECK(r.b.a[0].r[6] != r.b.a[1].r[6] && (level != 6 || !r.b.open_us) && r.b.reg[TSK_L12][0] == 0x2c8);
        full = (int)r.b.transfers; bulk = r.b.bulk;
        over(r, false);
        CHECK(!runAll(r)); over(r, false);   // again after a pause
        CHECK((r.b.reg[TSK_VOTE][8] & 0x443c0200) == 0x443c0200);
    }
    for (unsigned n = 0; n <= kSteps; ++n) for (int f = 0; f < 2; ++f) {Rig r(level); CHECK(!runAll(r, n)); over(r, f);}   // undo after each step
    for (int how = 0; how < 4; ++how) for (int n = 0; n < full; ++n) if (!skip(n)) {   // a NACK, no answer, no answer to the cancel either, a wrong read
        Rig r(level);
        (how == 0 ? r.b.nack : how == 3 ? r.b.corrupt : r.b.silent) = n; r.b.no_ack_cancel = how == 2;
        const int e = runAll(r);
        if (how < 3) {CHECK(e == TSK_E_I2C && r.s.bus_bad && (int)r.b.transfers == n + 1); over(r, true); CHECK((int)r.b.transfers == n + 1);}
        else over(r, e != 0);
    }
    for (int n = 0; n < full + 8; ++n) for (int how = 0; how < 2 && !skip(n); ++how) {   // a NACK or silence during the undo
        Rig r(level); (how ? r.b.silent : r.b.nack) = n; (void)runAll(r); over(r, true);
    }
    for (uint32_t bit : {1u << 14, 1u << 11, 1u << 5, 1u << 3, 1u << 2, 1u << 1}) for (int n = 0; n < full; n += level == 8 ? 23 : 3) {   // each fault bit, from any time on
        Rig r(level); r.b.status_or = bit; r.b.status_from = n;
        int e = runAll(r); if (!e && n > full - 4) e = tsk_check(&r.s);   // after the last read of 0x01
        CHECK(e == TSK_E_STATUS); over(r, true);
    }
    for (uint32_t bit : {1u, 1u << 4, 1u << 8, 1u << 9}) {   // a state that never comes
        Rig r(level); r.b.status_and = ~bit; r.b.status_from = 0;
        CHECK(runAll(r) == (bit & 0x11 ? TSK_E_PLL : TSK_E_BOOST) && r.b.a[0].r[5] == 0x83ff); over(r, true);
    }
    for (int n = 0; n < full; ++n) if (!skip(n)) {   // the volume field falls to 0 dB
        Rig r(level); r.b.vol_lost = n;
        int e = runAll(r);
        const bool heard = r.b.loud;   // the model lost it while open: the next check must see it
        if (!e) {CHECK(n == full - 1); e = tsk_check(&r.s);}   // lost after the last read of 0x05
        CHECK(e); r.b.loud = 0; (void)tsk_down(&r.s); CHECK(r.off() && (!heard || r.s.error == TSK_E_VOLUME));
    }
    if (level == 8) {
        for (auto sec : {Board::AWAKE, Board::MEMCLK, Board::RUNNING}) for (int more = 0; more < 8; ++more) {   // whichever condition the chip has
            Rig r(8); r.b.sec = sec; r.b.sec_lost = more & 1; r.b.mem_run = more & 2; r.b.one_word = more & 4;
            CHECK(!runAll(r) && !r.s.refused && r.k[TSPK_STEP] == TSPK_AT_DONE && r.k[TSPK_SNAPPED] == 1 && r.k[TSPK_SNAP + 7] == 0x7000 && r.k[TSPK_SNAP + 1] == 0x5340);
            over(r, false); CHECK(!runAll(r)); over(r, false);
        }
        {   // never taken: stops at the first of the three, muted, bypassed, and the row says so
            Rig r(8); r.b.sec = Board::NEVER;
            CHECK(runAll(r) == TSK_E_BACK && r.s.error_at == 0x4a && !r.s.error_value && r.k[TSPK_STEP] == TSPK_AT_SEC && r.k[TSPK_SNAPPED] == 2 && r.k[TSPK_SNAP] == 0x311 && r.k[TSPK_SNAP + 1] == 0x5344 && !r.b.open_us);
            over(r, true);
        }
        {Rig r(8); CHECK(!tsk_load(&r.s) && r.b.a[0].r[4] == 0x5347); for (unsigned x : {0x43u, 0x44u, 0x4au, 0x4bu}) CHECK(!r.b.a[0].r[x] && tsk_amp_wr(&r.s, 0, x, r.s.side[0].value[x]) == TSK_E_REFUSED); CHECK(tsk_mem_at(&r.s, 0, 0x9b00) == TSK_E_REFUSED);}
        {   // powered with the boost off is too early as well: Linux stores them with 0x04 = 5344
            Rig r(8); CHECK(!tsk_load(&r.s) && !tsk_amp_set(&r.s, 0, 4, 0x5346));
            for (unsigned x : {0x43u, 0x44u, 0x4au, 0x4bu}) CHECK(!tsk_amp_ok(&r.s, 0, x, r.s.side[0].value[x]));
            CHECK(!tsk_amp_set(&r.s, 0, 4, 0x5344)); for (unsigned x : {0x43u, 0x44u, 0x4au, 0x4bu}) CHECK(tsk_amp_ok(&r.s, 0, x, r.s.side[0].value[x]));
        }
        for (int part = 1; part < 3; ++part) {Rig r(8); r.b.crc_bad = part; (void)runAll(r); CHECK(r.k[TSPK_STEP] == (part == 1 ? TSPK_AT_CRC_FW : TSPK_AT_CRC_CFG) && r.k[TSPK_SNAPPED] == 2 && r.k[TSPK_SNAP + 4] == 0x3500);}
        for (int part = 1; part < 3; ++part) {Rig r(8); r.b.crc_bad = part; CHECK(runAll(r) == TSK_E_CRC && r.s.error_at == (unsigned)part - 1 && !r.b.open_us && !r.s.dsp_ok[0]); over(r, true);}
        for (int at : {0x8980, 0x8a00, 0x8aab, 0x9b01, 0x9b80, 0x9bc7}) {Rig r(8); r.b.bad_mem = at; CHECK(runAll(r) == TSK_E_CRC && !r.b.open_us); over(r, true);}   // one lost word
        {Rig r(8); r.b.bad_mem = 0x9b00; CHECK(runAll(r) == TSK_E_MEMORY); over(r, true);}
        {Rig r(8); r.b.rom_bad = true; CHECK(runAll(r) == TSK_E_MEMORY); over(r, true);}
        {Rig r(8); r.b.wdt_stop = true; CHECK(runAll(r) == TSK_E_WATCHDOG && !r.b.open_us); over(r, true);}
        {Rig r(8); CHECK(!runAll(r)); r.b.wdt_stop = true; CHECK(tsk_check(&r.s) == TSK_E_WATCHDOG); over(r, true);}
        {Rig r(8); CHECK(!runAll(r)); r.b.wds = true; r.b.status_from = 0; CHECK(tsk_check(&r.s) == TSK_E_WATCHDOG); over(r, true);}
        {Rig r(8); CHECK(!runAll(r, 3)); r.s.dsp_ok[1] = 0; CHECK(tsk_unmute(&r.s) == TSK_E_REFUSED && r.b.a[1].r[4] == 0x5340); over(r, true);}
        {Rig r(8); CHECK(!runAll(r)); CHECK(tsk_mem_at(&r.s, 0, 0x9b00) == TSK_E_REFUSED);}
        {Rig r(8); CHECK(!runAll(r, 1)); CHECK(tsk_mem_at(&r.s, 0, 0x9b02) == TSK_E_REFUSED);}
        CHECK(tsk_vcalb(0xd00c, 0xc0f8, 0x900f, 0x1000) == 0x1f3f && tsk_vcalb(0xd08a, 0xc400, 0x900f, 0x1000) == 0x2323);   // both of this Thor, measured
    } else {Rig r(level); CHECK(tsk_mem_at(&r.s, 0, 0x9b00) == TSK_E_I2C && !runAll(r, 1) && tsk_mem_at(&r.s, 0, 0x9b00) == TSK_E_REFUSED);}
    {Rig r(level); r.b.bitclk = false; CHECK(runAll(r) == TSK_E_PLL); over(r, true);}
    {Rig r(level); CHECK(!runAll(r)); r.b.bitclk = false; CHECK(tsk_check(&r.s) == TSK_E_STATUS); over(r, true);}
    {Rig r(level); CHECK(!runAll(r)); chipReset(r.b.a[1], true); CHECK(tsk_check(&r.s) == TSK_E_VOLUME); (void)tsk_down(&r.s); r.b.early = 0; over(r, true);}   // the undo mutes a chip that lost its registers
    for (unsigned i = 1; i < 3; ++i) {Rig r(level); r.b.wrong_id = i; CHECK(runAll(r) == TSK_E_ID && r.b.transfers == i); over(r, true);}
    {Rig r(level); r.b.touch = false; CHECK(runAll(r) == TSK_E_TOUCH && !r.b.transfers && r.b.reg[TSK_VOTE][8] == 0x443c0200); over(r, true);}
    {Rig r(level); r.b.vote_bad = true; CHECK(runAll(r) == TSK_E_CLOCK && !r.b.transfers); over(r, true);}
    {Rig r(level); r.b.reg[TSK_S2][0x44] = 0x500; CHECK(runAll(r) == TSK_E_CLOCK && r.b.reg[TSK_VOTE][8] == 0x443c0200); over(r, true);}
    {Rig r(level); r.b.stuck_low = true; CHECK(runAll(r) == TSK_E_LINE && !r.b.transfers); over(r, true);}
    {Rig r(level); r.b.reg[TSK_SE2][0x68] = 0x202; CHECK(runAll(r) == TSK_E_ENGINE && !r.b.transfers); over(r, true);}
}
// thor-vol
struct Loud : Rig {explicit Loud(unsigned vol) : Rig(8) {s.gain = 320 - thor_spk_volume(vol); b.floor = thor_spk_volume(vol);}};
static int rise(Rig &r, int *steps = nullptr) {   // as tac_spk_watch: a check, then a raise
    int e = runAll(r, 4), more = 1;
    for (int n = 0; !e && more && n < 20; ++n) {if ((e = tsk_check(&r.s))) break; more = tsk_raise(&r.s); if (more < 0) e = more; else if (steps) ++*steps;}
    return e ? e : tsk_check(&r.s);
}
static void volume() {
    CHECK(thor_spk_volume(0) == 320 && thor_spk_volume(1) == 192 && thor_spk_volume(2) == 96 && !thor_spk_volume(3) && !thor_spk_volume(4) && thor_spk_volume(5) == 320);
    {   // without thor-vol there is nothing to raise and nothing is sent
        Rig r(8); CHECK(!runAll(r)); const unsigned n = r.b.transfers; CHECK(!tsk_raise(&r.s) && r.b.transfers == n);
        for (uint32_t v = 0x8000; v < 0x8140; ++v) CHECK(!tsk_amp_ok(&r.s, 0, 5, v));
    }
    for (unsigned vol = 1; vol <= 4; ++vol) {
        const unsigned end = thor_spk_volume(vol);
        Loud r(vol); CHECK(!runAll(r, 4) && r.b.a[0].r[5] == 0x8140);        // opened at 320 steps
        const int from = (int)r.b.transfers;
        CHECK(tsk_raise(&r.s) == TSK_E_REFUSED && r.b.a[0].r[5] == 0x8140); over(r, true);   // not before a check
        Loud q(vol); int steps = 0; CHECK(!rise(q, &steps) && steps == (int)(320 - end + 63) / 64 && q.k[TSPK_RAISES] == (unsigned)steps && q.b.jumps == 64 && !q.s.refused);
        for (unsigned i = 0; i < 2; ++i) CHECK(q.b.a[i].r[5] == (0x8000 | end) && q.b.a[i].r[4] == 0x5240);
        CHECK(q.k[TSPK_BATT] == 0x02eb02eb && q.k[TSPK_TEMP] == 0x001903f0);
        for (uint32_t v = 0; v < 0x10000; ++v) CHECK(tsk_amp_ok(&q.s, 0, 5, v) == (v >= 0x8140 && v <= 0x83ff));   // at the end: only quieter, never louder
        const int full = (int)q.b.transfers;
        over(q, false); CHECK(!q.s.raised[0] && !rise(q)); over(q, false);
        {Loud x(vol); CHECK(!runAll(x, 5) && tsk_raise(&x.s) >= 0 && tsk_raise(&x.s) == TSK_E_REFUSED); over(x, true);}   // two raises on one check
        {   // the filter: one fade step, within the end volume, open, checked, DSP proved
            Loud x(vol); CHECK(!runAll(x, 5));
            for (uint32_t v = 0; v < 0x10000; ++v) CHECK(tsk_amp_ok(&x.s, 1, 5, v) == (v >= 0x8100 && v <= 0x83ff));
            for (unsigned how = 0; how < 5; ++how) {
                ThorSpk t = x.s; if (how == 0) t.checked[1] = 0; if (how == 1) t.dsp_ok[1] = 0; if (how == 2) t.vol_ok[1] = 0; if (how == 3) t.ctl[1] = 0x5340; if (how == 4) t.level = 7;
                CHECK(!tsk_amp_ok(&t, 1, 5, 0x8100) && !tsk_amp_ok(&t, 1, 5, 0x813f));
            }
            ThorSpk t = x.s; t.raised[1] = 64; t.ctl[1] = 0x5340; CHECK(!tsk_amp_ok(&t, 1, 4, 0x5240));   // no unmute at a raised volume
            t = x.s; t.raised[1] = (uint16_t)(320 - end - 10); CHECK(tsk_amp_ok(&t, 1, 5, 0x8000 | end) && (!end || !tsk_amp_ok(&t, 1, 5, 0x8000 | (end - 1))));
        }
        for (int how = 0; how < 3; ++how) for (int n = from; n < full; ++n) {   // a NACK, silence or a wrong read during the fade
            Loud x(vol); (how == 0 ? x.b.nack : how == 1 ? x.b.silent : x.b.corrupt) = n; const int e = rise(x);
            CHECK(how == 2 || e == TSK_E_I2C); over(x, e != 0);
        }
        for (uint32_t bit : {1u << 14, 1u << 11, 1u << 5, 1u << 3, 1u << 2, 1u << 1}) for (int n = from; n < full; n += 3) {
            Loud x(vol); x.b.status_or = bit; x.b.status_from = n; int e = rise(x); if (!e) e = tsk_check(&x.s); CHECK(e == TSK_E_STATUS); over(x, true);
        }
        for (int at = 0; at <= steps; ++at) for (int how = 0; how < 3; ++how) {   // the chip DSP stops, its watchdog bites, or the chip loses its volume, after each step
            Loud x(vol); int e = runAll(x, 4);
            for (int n = 0; n < at && !e; ++n) {e = tsk_check(&x.s); if (!e && (e = tsk_raise(&x.s)) > 0) e = 0;}
            CHECK(!e);
            const uint16_t was = x.b.a[1].r[5];
            if (how == 0) x.b.wdt_stop = true;
            if (how == 1) {x.b.wds = true; x.b.status_from = 0;}
            if (how == 2) x.b.a[1].r[5] = (uint16_t)(was == 0x8000 ? 0x8001 : was - 1);
            const unsigned sent = x.b.transfers;
            CHECK(tsk_check(&x.s) == (how == 2 ? TSK_E_VOLUME : TSK_E_WATCHDOG) && x.b.transfers - sent < 60);
            if (how == 2) {(void)tsk_down(&x.s); CHECK(x.off()); x.b.loud = 0;}   // the model itself made it louder
            over(x, true);
        }
    }
}
static void filter() {
    Rig r(7);
    CHECK(!runAll(r, 3));
    CHECK(tsk_amp_ok(&r.s, 0, 4, 0x5244));                                    // 0x05 was read back, at 1023 steps
    unsigned ok = 0;
    r.s.vol_ok[0] = 0;
    for (uint32_t v = 0; v < 0x10000; ++v) {
        const bool a = tsk_amp_ok(&r.s, 0, 4, v), b = tsk_amp_ok(&r.s, 0, 5, v);
        CHECK(a == (v == 0x5347 || v == 0x5346 || v == 0x5344) && b == (v >= 0x8140 && v <= 0x83ff)); ok += a;
    }
    CHECK(ok == 3);
    for (unsigned x : {0u, 1u, 2u, 0x40u, 0x41u, 0x43u, 0x44u, 0x4au, 0x4bu, 0x7eu}) for (uint32_t v = 0; v < 0x10000; v += 0x101) CHECK(!tsk_amp_ok(&r.s, 0, x, v));
    CHECK(tsk_amp_wr(&r.s, 0, 4, 0x5244) == TSK_E_REFUSED && r.b.a[0].r[4] == 0x5344);
    {uint32_t v = 0; CHECK(!tsk_amp_rd(&r.s, 0, 5, &v) && r.s.vol_ok[0]);}
    CHECK(!tsk_amp_wr(&r.s, 0, 5, 0x8140) && !r.s.vol_ok[0]);                 // a store ends the proof
    {Rig m(6); CHECK(!runAll(m) && m.s.vol_ok[0]); for (uint32_t v = 0; v < 0x10000; ++v) if (!(v & TSK_HMUTE)) CHECK(!tsk_amp_ok(&m.s, 0, 4, v));}   // level 6 never unmutes
    Rig q(7); CHECK(!runAll(q));
    for (unsigned x = 0; x < 0x7e; ++x) if (x != 4 && x != 5) CHECK(!tsk_amp_ok(&q.s, 0, x, q.s.side[0].value[x]));   // nothing else while it is open
    for (unsigned w = 0; w < TSK_WINDOWS; ++w) for (uint32_t off = 0; off < 0x1000; off += 4) for (uint32_t v : {0u, 1u, 2u, 7u, 0x200u, 0x2c8u, 0xffffffffu}) {
        q.s.lpass = 0;
        if (w == TSK_VOTE || w == TSK_S2 || w == TSK_HALT || w >= TSK_L12) CHECK(!tsk_ok(&q.s, w, off, v));
        if (w == TSK_T20 || w == TSK_T21) CHECK(tsk_ok(&q.s, w, off, v) == (!off && v == 7));
        if (w == TSK_T100 || w == TSK_T103) CHECK(tsk_ok(&q.s, w, off, v) == ((!off && v == 0x200) || (off == 4 && (v == 0 || v == 2))));
        q.s.level = 0; CHECK(!tsk_ok(&q.s, w, off, v)); q.s.level = 7;
    }
}
static void files() {
    ThorSpkSide o;
    for (unsigned i = 0; i < 2; ++i) CHECK(!thor_spk_acf(gFile.data(), TSA_BYTES, i, &o) && o.cfg_bytes == 400 && o.fw_bytes == 600 && o.has[6] && o.value[6] == 0x0101 + 2 * i);
    CHECK(thor_spk_acf(gFile.data(), TSA_BYTES, 2, &o));
    for (uint32_t n = 0; n < TSA_BYTES; n += n < 700 ? 1 : 997) {std::vector<uint8_t> cut(gFile.begin(), gFile.begin() + n); CHECK(thor_spk_acf(cut.data(), n, 0, &o));}   // the address sanitizer watches
    const uint32_t limit = 0x150 + 60 + 36 + 144 + 472 + 672 + 64;
    unsigned seen = 0;
    for (uint32_t at = 0; at < limit; ++at) for (uint8_t bit : {0x01, 0x80}) {   // any damage to a part shows in its sum; to a header, never an access outside
        auto f = gFile; f[at] ^= bit;
        const int r = thor_spk_acf(f.data(), TSA_BYTES, 0, &o); seen += r != 0;
        if (at >= 0x150 + 60 + 36 && at < limit - 64) CHECK(r);
        if (!r) CHECK(o.cfg + o.cfg_bytes <= f.data() + f.size() && o.fw + o.fw_bytes <= f.data() + f.size());
    }
    CHECK(seen > 2 * 1288);
    for (uint32_t v : {0u, 1u, 2u, 0x40u, 0x41u, 0x7eu, 4u}) {auto f = gFile; const uint32_t p = 0x150 + 60 + 36; f[p + 64] = (uint8_t)v; sumPart(f, p, 144); CHECK(thor_spk_acf(f.data(), TSA_BYTES, 0, &o) == -5);}
    if (const char *real = getenv("THOR_ACF")) {   // the Thor's own file, when the caller has it
        FILE *h = fopen(real, "rb"); std::vector<uint8_t> f(TSA_BYTES + 1); CHECK(h && fread(f.data(), 1, f.size(), h) == TSA_BYTES); if (h) fclose(h);
        for (unsigned i = 0; i < 2; ++i) {CHECK(!thor_spk_acf(f.data(), TSA_BYTES, i, &o) && (o.value[4] | 0x107u) == TSK_CTL_OFF && o.value[5] == 0x8000); printf("real file, side %u: %u and %u bytes\n", i, o.cfg_bytes, o.fw_bytes);}
    }
}
static std::map<uint64_t, uint32_t *> gPages;
static int gNoMap = -1;
static unsigned gMaps;
static bool gReadOnly = true;
extern "C" {
int IOLog(const char *, ...) {return 0;}
static unsigned gSlept;
void IOSleep(unsigned ms) {gSlept += ms;}
void IODelay(unsigned) {}
void *IOMallocData(size_t n) {return malloc(n);}
void IOFreeData(void *p, size_t) {free(p);}
volatile uint32_t native_thor_btm[THOR_BTM_WORDS], native_thor_batt[TBAT_WORDS];
bool sm8550_gcc_update32(volatile uint32_t *r, uint32_t c, uint32_t s) {*r = (*r & ~c) | s; return true;}
static int gOpenFails, gReadFails, gBadSum, gClosed; static uint64_t gSize = TSA_BYTES;
int sheng_fw_open(const char *path, void **h, uint64_t *size) {
    CHECK(!strcmp(path, "/private/var/ngpu/firmware/qcom/sm8550/thor/aw883xx_acf.bin"));
    if (gOpenFails) {--gOpenFails; return 2;}
    *h = &gSize; *size = gSize; return 0;
}
int sheng_fw_read(void *, uint64_t at, void *to, size_t n) {CHECK(!at && n == TSA_BYTES); if (gReadFails) return 5; memcpy(to, gFile.data(), n); return 0;}
void sheng_fw_close(void *) {++gClosed;}
void SHA256_Init(SHA256_CTX *c) {c->bytes = 0;}
void SHA256_Update(SHA256_CTX *c, const void *, size_t n) {c->bytes += n;}
void SHA256_Final(void *d, SHA256_CTX *c) {memcpy(d, kAmpSha, 32); if (gBadSum || c->bytes != TSA_BYTES) ((uint8_t *)d)[31] ^= 1;}   // the made-up file has another sum
}
IOVirtualAddress IOMemoryMap::getVirtualAddress() {return (IOVirtualAddress)va;}
void IOMemoryMap::release() {delete this;}
IOMemoryMap *IOMemoryDescriptor::map(IOOptionBits o) {
    if (!(o & kIOMapReadOnly)) gReadOnly = false;
    if ((int)gMaps++ == gNoMap) return nullptr;
    if (!gPages[phys]) gPages[phys] = (uint32_t *)calloc(1, 0x1000);
    IOMemoryMap *m = new IOMemoryMap; m->va = gPages[phys]; m->bytes = bytes; return m;
}
IOReturn IOMemoryDescriptor::prepare(IOOptionBits) {return 0;}
uint64_t IOMemoryDescriptor::getPhysicalSegment(IOByteCount, IOByteCount *, IOOptionBits) {return 0;}
void IOMemoryDescriptor::release() {delete this;}
void IOMemoryDescriptor::retain() {}
IODeviceMemory *IODeviceMemory::withRange(IOPhysicalAddress p, IOPhysicalLength n) {CHECK(n == 0x1000); IODeviceMemory *d = new IODeviceMemory; d->phys = p; d->bytes = n; return d;}
static void glue() {
    gNoMap = 3; CHECK(thor_spk_survey() == -1 && native_thor_spk[TSPK_STATE] == ~0u); gNoMap = -1; gMaps = 0;
    for (auto &p : gPages) for (unsigned i = 0; i < 1024; ++i) p.second[i] = 0;
    CHECK(!thor_spk_survey() && gMaps == TSK_WINDOWS && gReadOnly && native_thor_spk[TSPK_STATE] == 2 && native_thor_spk[TSPK_GATE] == TSK_GATE_VOTE);
}
static void glueSpeakers() {
    auto fresh = [] {gS = ThorSpk{}; memset((void *)native_thor_spk, 0, sizeof native_thor_spk); gMaps = 0; gClosed = 0; gSlept = 0;};
    fresh(); gOpenFails = 1000; CHECK(!thor_spk_prepare(6) && (int)native_thor_spk[TSPK_FILE] == -1 && !gMaps && gSlept == 59000 && (int)native_thor_spk[TSPK_ERROR] == TSK_E_FILE); gOpenFails = 0;
    fresh(); gSize = TSA_BYTES - 1; CHECK(!thor_spk_prepare(6) && (int)native_thor_spk[TSPK_FILE] == -2 && gClosed == 1 && !gMaps); gSize = TSA_BYTES;
    fresh(); gReadFails = 1; CHECK(!thor_spk_prepare(6) && (int)native_thor_spk[TSPK_FILE] == -3 && !gMaps); gReadFails = 0;
    fresh(); gBadSum = 1; CHECK(!thor_spk_prepare(6) && (int)native_thor_spk[TSPK_FILE] == -4 && !gMaps); gBadSum = 0;
    {   // the right sum with other contents: 0x04 and 0x05 outside the fixed lists
        const auto keep = gFile; const uint32_t p = 0x150 + 60 + 36;
        for (uint32_t at : {p + 64 + 4 + 2, p + 64 + 8 + 3}) {gFile[at] ^= 0x10; sumPart(gFile, p, 144); fresh(); CHECK(!thor_spk_prepare(6) && (int)native_thor_spk[TSPK_FILE] == -6 && !gMaps); gFile = keep;}
    }
    fresh(); gNoMap = 5; CHECK(!thor_spk_prepare(6) && gS.level == 0); gNoMap = -1;
    for (unsigned lv = 6; lv <= 8; ++lv) for (unsigned vol = 0; vol < 6; ++vol) {   // thor-vol needs the chip DSP
        fresh(); const bool good = !vol || (lv == 8 && vol <= 4);
        CHECK(!!thor_spk_prepare(lv, vol) == good && gS.gain == (good ? 320 - thor_spk_volume(vol) : 0) && native_thor_spk[TSPK_VOL] == (good ? vol : 0));
    }
    fresh(); gOpenFails = 3; const ThorSpkOps *o = thor_spk_prepare(7);
    CHECK(o && gS.level == 7 && native_thor_spk[TSPK_FILE] == 1 && gSlept == 3000 && gMaps == TSK_WINDOWS);
    if (!o) return;
    Rig r(7); gS.io = r.s.io;   // the operations over the model board
    auto tick = [](void *c) {++*(unsigned *)c;};
    unsigned ticks = 0;
    unsigned idles = 0; o->idle(tick, &idles);
    CHECK(!o->load() && !o->pins(1) && !o->power(tick, &ticks) && ticks >= 4 && !gS.io.tick && idles == gS.transfers);
    o->down(0); (void)o->pins(0); CHECK(r.off() && native_thor_spk[TSPK_DOWNS] == 1 && native_thor_spk[TSPK_STAGE] == 7);
    CHECK(!o->load() && !o->pins(1) && !tsk_power(&gS) && !o->unmute());
    for (uint32_t st : {0u, 1u, 2u, 3u}) {native_thor_batt[TBAT_STATE] = st; CHECK(!o->check());}
    native_thor_batt[TBAT_STATE] = 4; CHECK(o->check() == TSK_E_BATTERY); native_thor_batt[TBAT_STATE] = 0;
    o->down(1); CHECK(r.off() && o->load() == TSK_E_LATCHED && native_thor_spk[TSPK_STAGE] == 1 && (int)native_thor_spk[TSPK_ERROR] == TSK_E_BATTERY);
    for (uint32_t st : {1u, 2u}) for (uint32_t mode : {1u, 2u, 3u}) {native_thor_btm[TB_STATE] = st; native_thor_btm[TB_MODE] = mode; CHECK(spkSettled(nullptr) == (st == 2 && mode == 1));}
    native_thor_btm[TB_STATE] = 1; gSlept = 0; CHECK(!spkSettled(nullptr) && gSlept == 60000);   // the touch starts at 30 s
    for (uint32_t st : {3u, 4u, ~0u}) {native_thor_btm[TB_STATE] = st; CHECK(spkSettled(nullptr));}
}
// THOR_ACF: the row of a device round, with the Thor's own file. Level 8 over a model that takes 0x44 as sec says.
static void row(int sec) {
    const auto keep = gFile;
    FILE *h = fopen(getenv("THOR_ACF"), "rb"); gFile.resize(TSA_BYTES); CHECK(h && fread(gFile.data(), 1, TSA_BYTES, h) == TSA_BYTES); if (h) fclose(h);
    gS = ThorSpk{}; memset((void *)native_thor_spk, 0, sizeof native_thor_spk);
    Rig r(8); r.b.sec = decltype(r.b.sec)(sec);
    const ThorSpkOps *o = thor_spk_prepare(8); gS.io = r.s.io; gS.io.c = &r.b;
    int e = o->load(); const bool first = e != 0;
    if (!e) {o->down(0); e = o->load(); if (!e) e = o->pins(1); if (!e) e = o->power(nullptr, nullptr); if (!e) e = o->unmute(); if (!e) e = o->check();}
    if (e) {o->down(1); (void)o->pins(0);}
    printf("sec=%d %s\n" THOR_SPK_L_FMT "\n" THOR_SPK_A_FMT "\n", sec, first ? "first load failed" : e ? "start failed" : "runs", THOR_SPK_L_ARGS(native_thor_spk), THOR_SPK_A_ARGS(native_thor_spk));
#ifdef THOR_SPK_D_FMT
    printf(THOR_SPK_D_FMT "\n", THOR_SPK_D_ARGS(native_thor_spk));
#endif
    gFile = keep;
}
int main() {
    gFile = makeFile();
    if (getenv("THOR_ROW")) {for (int i = 0; i < 4; ++i) row(i); wireSum(6); wireSum(7); wireSum(8); return failures != 0;}
    survey();
    files();
    filter();
    wireSame();
    levels(6);
    levels(7);
    levels(8);
    volume();
    glue();
    glueSpeakers();
    printf("%s: %lu checks, %lu failures\n", failures ? "FAILED" : "PASS", checks, failures);
    return failures != 0;
}
