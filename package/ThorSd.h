// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor microSD slot (thor-sd=1/2/3, default off): the pure part. Store guard, SD card engine over an IO interface, RPMh vote guard,
// log row. No kernel headers, no device access. Host-tested by ThorSdTests.cpp. BootLog.c includes it for the row only.
// READ ONLY BY CONSTRUCTION: thor_sd_cmd_ok lists every command that may leave the controller. No write, erase, lock or register-program
// command (24, 25, 27, 28, 32, 33, 38, 42, 56) is in it, the data port is never stored to, and a data transfer must carry the read bit.
// Levels: 1 reads GCC, TLMM and the command DB (the controller only when its AHB clock already runs); 2 adds clocks, pads, the two card
// rails and identification, and reads block 0; 3 adds the macOS disk.
// Sources:
//   DT   = hw/thor/thor-live.dts: mmc@8804000 :3253-3304 (4 bits, max-sd-hs-hz 37500000, vmmc L9B, vqmmc L8B, card detect on a PMIC GPIO),
//          sdc2-default-state :5452-5472 (clk 16 mA no pull, cmd/data 10 mA pull-up), L8B 1.8-3.008 V and L9B 2.96-3.008 V :5987-6005.
//          Nothing but mmc@8804000 uses L8B or L9B.
//   GCC  = Linux v6.12 gcc-sm8550.c:1007-1030,2573-2602. The offsets differ from SM8750 (Odin 3).
//   PIN  = Linux v6.12 pinctrl-sm8550.c:1709-1711 (0xd6000: clk pull 14 drive 6, cmd 11/3, data 9/0).
//   MSM  = Linux v6.12 sdhci-msm.c (v5 offsets :182-210, power handshake, pad switch).
//   ODIN = darkplace/UniXNU-Odin3 drivers/OdinSd (BSD-2-Clause-Patent): command order and the polled power handshake follow it.
#ifndef THOR_SD_H
#define THOR_SD_H
#include <stdint.h>

enum {THOR_SD_W_GCC, THOR_SD_W_PIN, THOR_SD_W_SDC, THOR_SD_W_RSC, THOR_SD_W_RW, THOR_SD_W_DB = THOR_SD_W_RW, THOR_SD_NWIN};
// native_thor_sd[] (heap record) and the row.
enum {TSD_LEVEL, TSD_STATE, TSD_STEP, TSD_GCC_APPS, TSD_GCC_AHB, TSD_GCC_CFG, TSD_PIN, TSD_L8, TSD_L9, TSD_VOTE, TSD_PRESENT, TSD_OCR, TSD_MB,
      TSD_KHZ, TSD_READS, TSD_ERRORS, TSD_REFUSED, TSD_CARDS, TSD_LAST, TSD_WORDS};
// state: 1 started, 2 survey done, 3 rails and clocks up, 4 no card, 5 card read, 6 disk published, 7 ejected; negative: stopped.
// l level, s state, p step, g GCC apps/ahb/cfg before, t pads before, L ldob8/ldob9, v votes (a bit each, 1 acked), P present state before,
// o OCR, m MiB, k kHz, r reads, e errors, x refused stores, c cards seen, i last interrupt status.
#define THOR_SD_FMT "[thor sd] l%u s%d p%u g%x/%x/%x t%x L%x/%x v%x P%x o%x m%u k%u r%u e%u x%u c%u i%x\n"
#define THOR_SD_ARGS(t) t[TSD_LEVEL], (int)t[TSD_STATE], t[TSD_STEP], t[TSD_GCC_APPS], t[TSD_GCC_AHB], t[TSD_GCC_CFG], t[TSD_PIN], t[TSD_L8], t[TSD_L9], \
    t[TSD_VOTE], t[TSD_PRESENT], t[TSD_OCR], t[TSD_MB], t[TSD_KHZ], t[TSD_READS], t[TSD_ERRORS], t[TSD_REFUSED], t[TSD_CARDS], t[TSD_LAST]

#ifdef __cplusplus
#include "QcomRpmh.h"
static constexpr uint64_t thor_sd_win_phys[THOR_SD_NWIN] = {0x00114000ULL, 0x0f1d6000ULL, 0x08804000ULL, 0x17a20000ULL, 0x81c60000ULL};
static constexpr uint32_t thor_sd_win_bytes[THOR_SD_NWIN] = {0x1000u, 0x1000u, 0x1000u, 0x10000u, 0x20000u};

// ---- GCC (offsets in the 0x114000 page) ----
enum : uint32_t {SDG_APPS = 0x04, SDG_AHB = 0x10, SDG_CMD = 0x18, SDG_CFG = 0x1c, SDG_M = 0x20, SDG_N = 0x24, SDG_D = 0x28};
static constexpr uint32_t THOR_SD_BRANCH_OFF = 1u << 31, THOR_SD_CFG_MASK = 0x1fu | 7u << 8 | 3u << 12 | 1u << 20;
struct thor_sd_plan {uint32_t khz, cfg;};
// 19.2 MHz / 12 with M/N 1/4; GPLL0_EVEN (300 MHz) / 12; / 8. DT max-sd-hs-hz forbids the 50 MHz the SD high-speed mode would allow.
static constexpr thor_sd_plan thor_sd_plans[3] = {{400u, 23u | 2u << 12}, {25000u, 23u | 6u << 8}, {37500u, 15u | 6u << 8}};
static constexpr uint32_t THOR_SD_M = 1u, THOR_SD_N = ~3u & 0xffu, THOR_SD_D = ~4u & 0xffu;
// ---- TLMM ----
static constexpr uint32_t THOR_SD_PIN_MASK = 0xdfffu, THOR_SD_PIN_VALUE = 7u << 6 | 4u << 3 | 3u << 11 | 4u | 3u << 9;
// ---- SDHCI ----
enum : uint32_t {SDR_BLKSZ = 0x04, SDR_BLKCNT = 0x06, SDR_ARG = 0x08, SDR_MODE = 0x0c, SDR_CMD = 0x0e, SDR_RSP = 0x10, SDR_DATA = 0x20, SDR_PRESENT = 0x24,
                 SDR_HOST = 0x28, SDR_POWER = 0x29, SDR_CLOCK = 0x2c, SDR_TMO = 0x2e, SDR_RESET = 0x2f, SDR_INT = 0x30, SDR_INTEN = 0x34, SDR_SIGEN = 0x38,
                 SDR_DLL = 0x200, SDR_VENDOR = 0x20c, SDR_PWR_ST = 0x240, SDR_PWR_MASK = 0x244, SDR_PWR_CLR = 0x248, SDR_PWR_CTL = 0x24c, SDR_VENDOR3 = 0x250};
static constexpr uint32_t SDI_RSP = 1u, SDI_END = 2u, SDI_READ = 0x20u, SDI_ERR = 0xffff8000u, SDI_ENABLE = 0x03ff0033u, THOR_SD_HS_CHECK = 0x00fffff1u,
                          THOR_SD_HS_SET = 0x80fffff1u, THOR_SD_MAX_BLOCKS = 128u;
// Pads at 3 V: switch enabled (bit 15), 1.8 V select (bit 16) off; default host clock select, no DLL input select.
static constexpr uint32_t thor_sd_vendor(uint32_t v) {return (v & ~(3u << 8 | 1u << 16 | 1u << 18 | 7u << 19)) | 2u << 8 | 1u << 15;}

// The complete list of commands, with the exact flags. arg: the word in ARGUMENT; mode: the word in TRANSFER_MODE.
static inline int thor_sd_cmd_ok(uint32_t command, uint32_t arg, uint32_t mode) {
    const bool data = command & 0x20u;
    if (data ? !(mode & 0x10u) : mode != 0) return 0;
    switch (command) {
        case 0x0000: return arg == 0;
        case 0x0209: case 0x371a: case 0x0909: case 0x0d1a: case 0x071b: return 1;   // CID, APP_CMD, CSD, status, select
        case 0x031a: return arg == 0;
        case 0x061a: return arg == 2u;                                                // ACMD6: four data lines
        case 0x063a: return (arg == THOR_SD_HS_CHECK || arg == THOR_SD_HS_SET) && mode == 0x12u;
        case 0x081a: return arg == 0x1aau;
        case 0x0cdb: return arg == 0;
        case 0x101a: return arg == 512u;
        case 0x113a: return mode == 0x12u;
        case 0x123a: return mode == 0x36u;
        case 0x2902: return arg == 0x40ff8000u;                                       // ACMD41: high capacity, never 1.8 V
    }
    return 0;
}
// Every store outside the RSC. ctx: the register read just before (read-modify-write registers), or for COMMAND the argument word; mode:
// the last TRANSFER_MODE stored.
static inline int thor_sd_store_ok(unsigned level, unsigned w, uint32_t off, unsigned width, uint32_t v, uint32_t ctx, uint32_t mode) {
    if (level < 2 || level > 3) return 0;
    if (w == THOR_SD_W_GCC) {
        if (width != 4) return 0;
        switch (off) {
            case SDG_APPS: case SDG_AHB: case SDG_CMD: return v == (ctx | 1u);
            case SDG_CFG: for (const auto &p : thor_sd_plans) if (v == ((ctx & ~THOR_SD_CFG_MASK) | p.cfg)) return 1; return 0;
            case SDG_M: return v == THOR_SD_M;
            case SDG_N: return v == THOR_SD_N;
            case SDG_D: return v == THOR_SD_D;
        }
        return 0;
    }
    if (w == THOR_SD_W_PIN) return width == 4 && off == 0 && v == ((ctx & ~THOR_SD_PIN_MASK) | THOR_SD_PIN_VALUE);
    if (w != THOR_SD_W_SDC) return 0;
    if (width == 1) return (off == SDR_HOST && (v == 0 || v == 2u || v == 6u)) || (off == SDR_POWER && (v == 0 || v == 0xfu)) || (off == SDR_TMO && v == 0xeu) ||
                           (off == SDR_RESET && (v == 1u || v == 6u));
    if (width == 2) return (off == SDR_BLKSZ && (v == 512u || v == 64u)) || (off == SDR_BLKCNT && v >= 1u && v <= THOR_SD_MAX_BLOCKS) ||
                           (off == SDR_MODE && (v == 0 || v == 0x12u || v == 0x36u)) || (off == SDR_CLOCK && (v == 0 || v == 1u || v == 7u)) ||
                           (off == SDR_CMD && thor_sd_cmd_ok(v, ctx, mode));
    if (width != 4) return 0;
    switch (off) {
        case SDR_ARG: case SDR_INT: return 1;
        case SDR_INTEN: return v == SDI_ENABLE;
        case SDR_SIGEN: return v == 0;
        case SDR_DLL: return v == (ctx | 1u << 30) || v == (ctx | 1u << 29);
        case SDR_VENDOR: return v == thor_sd_vendor(ctx);
        case SDR_VENDOR3: return v == (ctx & ~8u);
        case SDR_PWR_MASK: return v == 0xfu;
        case SDR_PWR_CLR: return v && v <= 0xfu;
        case SDR_PWR_CTL: return v == 1u || v == 4u || v == 5u;
    }
    return 0;
}

// ---- Rails: L9B (card) and L8B (lines), both 2960 mV: L9B's DT minimum, inside L8B's DT range, and what Linux asks for at 3.3 V signalling.
// The addresses come from the running machine's command DB by name; nothing is sent when they do not look like two PMIC regulators. ----
static inline int thor_sd_rail_address_ok(uint32_t l8, uint32_t l9) {
    return l8 != l9 && ((l8 >> 16) & 7u) == 4u && ((l9 >> 16) & 7u) == 4u && !(l8 & 0xffu) && !(l9 & 0xffu) && !(l8 >> 19) && !(l9 >> 19);
}
static inline int thor_sd_vote_ok(uint32_t l8, uint32_t l9, uint32_t address, uint32_t value) {
    if (!thor_sd_rail_address_ok(l8, l9)) return 0;
    const uint32_t off = address & 0xffu, base = address & ~0xffu;
    if (base != l8 && base != l9) return 0;
    return (off == 0 && value == 2960u) || (off == 4u && value <= 1u) || (off == 8u && value == 7u);
}
static inline int thor_sd_rsc_ok(const QcomRscLayout *l, uint32_t win_off, uint32_t v, uint32_t address, uint32_t value) {
    if (win_off < 0xd00u || (win_off & 3u)) return 0;
    const uint32_t off = win_off - 0xd00u, base = l->tcs_stride * 2u;      // TCS 2 only
    if (off == l->irq_clear) return v == 4u;
    if (off == base + l->control) return v == 0 || v == 1u << 16 || v == (1u << 16 | 1u << 24);
    if (off == base + l->wait_for_cmpl) return v == 1u;
    if (off == base + l->cmd_enable) return v <= 1u;
    if (off == base + l->cmd_msgid) return v == 0x10108u;
    if (off == base + l->cmd_addr) return v == address;
    if (off == base + l->cmd_data) return v == value;
    return 0;
}

// ---- Card engine. IO: uint32_t r(off, width); void w(off, width, value); bool clock(plan index); void us(n). ----
enum thor_sd_result {SD_OK, SD_NO_CARD, SD_FAILED};
template <class IO> struct ThorSdCard {
    IO &io;
    uint32_t rca = 0, ocr = 0, last = 0, khz = 0, step = 0, errors = 0;
    uint64_t blocks = 0;
    uint8_t host = 0;
    bool high = false, ready = false;
    explicit ThorSdCard(IO &i) : io(i) {}

    // Polls INT_STATUS; true when wanted came without an error.
    bool wait(uint32_t wanted, uint32_t ms) {
        for (uint32_t t = 0; t <= ms * 100u; ++t) {
            last = io.r(SDR_INT, 4);
            if (last & SDI_ERR) return false;
            if (last & wanted) return true;
            io.us(t < 50u ? 1 : 10);
        }
        last |= 1u << 16;
        return false;
    }
    bool reset(uint8_t bits) {
        io.w(SDR_RESET, 1, bits);
        for (unsigned i = 0; i < 1000; ++i) {if (!(io.r(SDR_RESET, 1) & bits)) return true; io.us(100);}
        return false;
    }
    // Qualcomm core: a change of bus power or line voltage waits until the driver acknowledges it. The rails are already at 3 V.
    void power(unsigned ms) {
        for (unsigned idle = 0, n = 0; idle <= ms && n < 200; ++n) {
            const uint32_t s = io.r(SDR_PWR_ST, 4) & 0xfu;
            if (!s) {++idle; io.us(1000); continue;}
            for (unsigned i = 0; i < 10 && (io.r(SDR_PWR_ST, 4) & s); ++i) {io.w(SDR_PWR_CLR, 4, s); io.us(10);}
            io.w(SDR_PWR_CTL, 4, (s & 3u ? 1u : 0u) | (s & 0xcu || s & 3u ? 4u : 0u));
            idle = 0;
        }
    }
    bool clock(unsigned plan) {
        io.w(SDR_CLOCK, 2, 0);
        if (!io.clock(plan)) return false;
        io.w(SDR_CLOCK, 2, 1);
        for (unsigned i = 0; !(io.r(SDR_CLOCK, 2) & 2u); ++i) {if (i >= 1000) return false; io.us(100);}
        io.w(SDR_CLOCK, 2, 7);
        khz = thor_sd_plans[plan].khz;
        io.us(1000);
        return true;
    }
    bool command(uint32_t cmd, uint32_t arg, uint32_t mode = 0, uint32_t ms = 100) {
        const uint32_t busy = (cmd & 0x20u) || (cmd & 3u) == 3u ? 3u : 1u;
        if (cmd != 0x0cdbu)
            for (unsigned i = 0; io.r(SDR_PRESENT, 4) & busy; ++i) {if (i >= 1000) {last = 1u << 16; return false;} io.us(100);}
        io.w(SDR_INT, 4, ~0u);
        io.w(SDR_MODE, 2, mode);
        io.w(SDR_ARG, 4, arg);
        io.w(SDR_CMD, 2, cmd);
        bool ok = wait(SDI_RSP, ms);
        if (ok && (cmd & 0x23u) == 3u) ok = wait(SDI_END, 1000);
        if (!ok) {++errors; const uint32_t why = last; reset(6); last = why;}
        return ok;
    }
    uint32_t response(unsigned i = 0) {return io.r(SDR_RSP + 4u * i, 4);}
    // count blocks of size bytes into out.
    bool data(uint32_t cmd, uint32_t arg, uint32_t size, uint32_t count, uint8_t *out) {
        io.w(SDR_BLKSZ, 2, size);
        io.w(SDR_BLKCNT, 2, count);
        bool ok = command(cmd, arg, count > 1 ? 0x36u : 0x12u);
        for (uint32_t b = 0; ok && b < count; ++b) {
            if (!(ok = wait(SDI_READ, 1000))) break;
            io.w(SDR_INT, 4, SDI_READ);
            for (uint32_t i = 0; i < size; i += 4) {
                const uint32_t v = io.r(SDR_DATA, 4);
                for (unsigned k = 0; k < 4; ++k) *out++ = static_cast<uint8_t>(v >> (8 * k));
            }
        }
        ok = ok && wait(SDI_END, 1000);
        if (!ok) {
            ++errors;
            const uint32_t why = last;
            reset(6);
            command(0x0cdb, 0, 0, 100);      // stop the card; it may already have stopped
            last = why;
        }
        return ok;
    }
    bool app(uint32_t cmd, uint32_t arg) {return command(0x371a, rca) && command(cmd, arg);}
    bool alive() {return ready && command(0x0d1a, rca) && ((response() >> 9) & 15u) == 4u;}   // transfer state

    // Rails up, pads set. The controller from reset to 400 kHz.
    bool controller() {
        step = 1;
        ready = false; host = 0;
        io.w(SDR_PWR_MASK, 4, 0xf);
        if (!reset(1)) return false;
        power(5);
        io.w(SDR_VENDOR3, 4, io.r(SDR_VENDOR3, 4) & ~8u);
        io.w(SDR_VENDOR, 4, thor_sd_vendor(io.r(SDR_VENDOR, 4)));
        io.w(SDR_DLL, 4, io.r(SDR_DLL, 4) | 1u << 30);
        io.w(SDR_DLL, 4, io.r(SDR_DLL, 4) | 1u << 29);
        io.w(SDR_POWER, 1, 0xf);
        power(20);
        io.w(SDR_TMO, 1, 0xe);
        io.w(SDR_HOST, 1, 0);
        io.w(SDR_INTEN, 4, SDI_ENABLE);
        io.w(SDR_SIGEN, 4, 0);
        step = 2;
        return clock(0);
    }
    thor_sd_result identify() {
        ready = false; rca = 0; blocks = 0; ocr = 0;
        step = 3;
        if (host) {io.w(SDR_HOST, 1, 0); host = 0;}
        if (khz != 400u && !clock(0)) return SD_FAILED;
        command(0x0000, 0);
        io.us(1000);
        const bool v2 = command(0x081a, 0x1aa) && (response() & 0xfffu) == 0x1aau;
        step = 4;
        for (unsigned i = 0;; ++i) {
            if (!command(0x371a, 0)) return i || v2 ? SD_FAILED : SD_NO_CARD;
            if (!command(0x2902, 0x40ff8000u)) return SD_FAILED;
            ocr = response();
            if (ocr >> 31) break;
            if (i >= 100) return SD_FAILED;
            io.us(10000);
        }
        high = ocr >> 30 & 1u;
        step = 5;
        if (!command(0x0209, 0) || !command(0x031a, 0)) return SD_FAILED;
        rca = response() & 0xffff0000u;
        step = 6;
        if (!command(0x0909, rca)) return SD_FAILED;
        // The controller drops the CRC byte: CSD bit n is response bit n - 8.
        const uint32_t r1 = response(1), r2 = response(2), kind = response(3) >> 22 & 3u;
        if (kind == 1) blocks = (static_cast<uint64_t>(r1 >> 8 & 0x3fffffu) + 1u) * 1024u;
        else if (kind == 0) {
            const unsigned shift = (r1 >> 7 & 7u) + 2u + (r2 >> 8 & 15u);
            if (shift < 9) return SD_FAILED;
            blocks = (static_cast<uint64_t>((r2 & 3u) << 10 | r1 >> 22) + 1u) << (shift - 9);
        } else return SD_FAILED;
        step = 7;
        if (!command(0x071b, rca) || !command(0x101a, 512)) return SD_FAILED;
        if (app(0x061a, 2)) {host = 2; io.w(SDR_HOST, 1, host);}
        step = 8;
        if (!clock(1)) return SD_FAILED;
        uint8_t before[512], now[512];
        if (!data(0x113a, 0, 512, 1, before)) return SD_FAILED;
        // High speed: taken only when the card confirms it and block 0 reads the same; otherwise 25 MHz.
        uint8_t s[64];
        if (host && data(0x063a, THOR_SD_HS_CHECK, 64, 1, s) && (s[13] & 2u) && (s[16] & 15u) == 1u && data(0x063a, THOR_SD_HS_SET, 64, 1, s) &&
            (s[16] & 15u) == 1u) {
            io.w(SDR_HOST, 1, 6);
            bool same = clock(2) && data(0x113a, 0, 512, 1, now);
            for (unsigned i = 0; same && i < 512; ++i) same = before[i] == now[i];
            if (!same) {io.w(SDR_HOST, 1, 2); if (!clock(1) || !data(0x113a, 0, 512, 1, now)) return SD_FAILED;}
        }
        step = 9;
        ready = true;
        return SD_OK;
    }
    bool read(uint64_t lba, uint32_t count, uint8_t *out) {
        if (!ready || !count || count > THOR_SD_MAX_BLOCKS || lba >= blocks || count > blocks - lba) return false;
        if (!high && (lba + count) * 512u > 0xffffffffull) return false;
        const uint32_t arg = static_cast<uint32_t>(high ? lba : lba * 512u);
        for (unsigned attempt = 0; attempt < 3; ++attempt)
            if (data(count > 1 ? 0x123a : 0x113a, arg, 512, count, out)) return true;
        return false;
    }
};
#endif
#endif
