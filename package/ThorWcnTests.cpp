// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorWcn.h and ThorWcn.cpp (thor-wcn, round T61):
//   policy   wifi= against thor-wcn= exhaustively over small values: wifi>=2 is refused at every level this build implements;
//   list     the read allow-list against an independent copy written out here, over all PPID kinds x 256 offsets, and every other command form;
//   verdict  identity, on, range, go;
//   run      ThorWcn.cpp itself, compiled against package/tests/thor-wcn-host, on an arbiter model: the exact set of (PPID, offset) it
//            reads, only the READL opcode, only under the lock, never while sleeping with it; one writable mapping per peripheral (its
//            observer page); no read before 60 s or before the fan is configured; a foreign TYPE stops after two reads; errors; memory freed;
//   power    thor_wcn_power_get fails and thor_wcn_power_put counts, without a mapping or a command;
//   source   WifiProbe.cpp: the Thor side of the WCN power code, rail names only outside it, the wifi>=2 gate before the thread;
//            NativeUfs patch: same built level; BootLog.c: rows once, tag;
//   rows     worst cases under 240.
// Build: cc -c package/QcomRpmh.c -o q.o && c++ -std=c++17 -Wall -Wextra -Werror -I package/tests/thor-wcn-host -I package
//        package/ThorWcnTests.cpp q.o -o t && ./t --root .
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <map>
#include <functional>
#include <set>
#include <string>
#include <utility>
#include <vector>
#define THOR_WCN_CONST
#define THOR_WCN_ROWS
namespace host {void poke(uintptr_t va, uint32_t value); uint32_t peek(uintptr_t va);}
#define THOR_WCN_POKE(va, value) host::poke(va, value)
#define THOR_WCN_PEEK(va) host::peek(va)
#define THOR_WCN_WEAK __attribute__((weak))
#include "ThorWcn.cpp"
#include "ThorWcnUp.cpp"
#include "ThorWcnClk.cpp"

static int failures;
#define CHECK(c) do {if (!(c)) {++failures; if (failures < 40) printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c);}} while (0)

static unsigned at(unsigned word, unsigned kind) {return word + kind;}

// ---- The approved list, written out independently of ThorWcn.h ----
typedef std::set<std::pair<unsigned, unsigned>> Reads;
static Reads approved() {
    Reads r;
    for (unsigned off : {0x04u, 0x05u, 0x40u, 0x41u, 0x42u, 0x44u, 0x46u}) r.insert({0x0bau, off});
    for (unsigned ppid : {0x4a4u, 0x6a4u, 0x6aau, 0x69eu, 0x6a7u})
        for (unsigned off : {0x04u, 0x05u, 0x08u, 0x40u, 0x41u, 0x46u}) r.insert({ppid, off});
    return r;
}

// ---- Model: arbiter v7, command database, clock, lock ----
namespace host {
std::map<std::string, unsigned> args;
std::string cmdline;
void upReset();
uintptr_t upMap(uint64_t phys, uint64_t len, unsigned options);
void upUnmap(uintptr_t va);
void upLate();   // called at every clock advance
uint32_t fanState, fanMode, fanFlags, fanAtMs;
uint64_t nowUs;
long allocated;
int lockDepth, maps, threads;
bool lockInit = true, lockWorks = true, threadStarts = true;
unsigned sleepsLocked, commandsUnlocked, badCommands, commands, failOff = 0x100, flaky;
uint32_t firstCommandMs;
Reads reads;
std::map<unsigned, std::map<unsigned, uint8_t>> regs;    // PPID -> offset -> value
std::map<std::pair<unsigned, unsigned>, uint8_t> flip;   // {PPID, offset} -> bits that change with every read of it
unsigned flips;
struct Map {uint64_t phys, len; unsigned options;};
std::vector<Map> mapped;
alignas(4096) uint32_t core[0x3000 / 4], cnfg[0x1000 / 4], obs[THOR_FAN_ARB_MAX_APIDS * 8], db[THOR_WCN_DB_BYTES / 4];
constexpr uint64_t kCore = 0x1000000, kCnfg = 0x2000000, kObs = 0x3000000, kChnls = 0x4000000;   // not the real addresses

// EE 0's write channel of gpio3's APID, and what was written to PMICs through it.
struct SpmiWrite {unsigned ppid, off, value; size_t stores; bool operator==(const SpmiWrite &o) const {return ppid == o.ppid && off == o.off && value == o.value;}};
alignas(4096) uint32_t chn[0x1000 / 4]; std::vector<SpmiWrite> spmiWrites; unsigned chnMaps, chnFail, chnDrop, noArb; std::function<void(unsigned)> onSpmi; size_t storeCount();
constexpr unsigned kClkApid = 575;           // W1 on the Thor: G 0ba apid=575 own=0
void map(unsigned apid, unsigned ppid, unsigned owner) {core[(0x2000 + 4 * apid) / 4] = ppid << 8; cnfg[apid] = owner;}
void dbEntry(unsigned i, const char *id, uint32_t address, unsigned len, unsigned off) {
    uint8_t *e = reinterpret_cast<uint8_t *>(db) + 144 + 24 * i;
    memset(e, 0, 24); memcpy(e, id, strlen(id)); memcpy(e + 16, &address, 4);
    e[20] = static_cast<uint8_t>(len); e[22] = static_cast<uint8_t>(off);
}
void reset() {
    flip.clear(); flips = 0; memset(chn, 0, sizeof chn); spmiWrites.clear(); chnMaps = chnFail = chnDrop = noArb = 0; onSpmi = nullptr;
    args.clear(); args["thor-wcn"] = 1; cmdline = "-v thor-wcn=1 thor-wd=1";
    fanState = 2; fanMode = 3; fanFlags = THOR_FAN_F_LPG | THOR_FAN_F_ARB; fanAtMs = 0;
    nowUs = 5000000; lockDepth = 0; maps = 0; threads = 0;
    lockInit = lockWorks = threadStarts = true;
    sleepsLocked = commandsUnlocked = badCommands = commands = flaky = 0; failOff = 0x100; firstCommandMs = 0;
    reads.clear(); regs.clear(); mapped.clear();
    memset(core, 0, sizeof core); memset(cnfg, 0, sizeof cnfg); memset(obs, 0, sizeof obs); memset(db, 0, sizeof db);
    core[0] = 0x70000001; core[1] = 768;
    map(575, 0x0ba, 0); map(300, 0x4a4, 3); map(410, 0x6a4, 3); map(411, 0x6aa, 3); map(412, 0x69e, 3); map(700, 0x6a7, 3);
    upReset();
    map(1, 0x013, 0); map(2, 0x1eb, 0); map(3, 0x4a1, 0); map(4, 0x6a1, 0);   // neighbours that must never be read
    regs[0x0ba] = {{4, 0x10}, {5, 0x12}, {0x40, 0}, {0x41, 0}, {0x42, 4}, {0x44, 0}, {0x46, 0x80}};   // this and the rails: W1 on the Thor, 2026-12-21
    auto smps = [](unsigned mv, bool on) {
        return std::map<unsigned, uint8_t>{{4, 0x1c}, {5, 0x11}, {8, static_cast<uint8_t>(on ? 0x8f : 3)}, {0x40, static_cast<uint8_t>(mv & 0xff)},
                                           {0x41, static_cast<uint8_t>(mv >> 8)}, {0x46, static_cast<uint8_t>(on ? 0x80 : 0)}};
    };
    regs[0x4a4] = smps(964, true); regs[0x6a4] = smps(1256, true); regs[0x6aa] = smps(1856, true); regs[0x69e] = smps(852, false); regs[0x6a7] = smps(852, false);
    db[1] = QCOM_CMD_DB_MAGIC;
    uint8_t *h = reinterpret_cast<uint8_t *>(db) + 8;
    h[0] = 4; h[2] = 0; h[4] = 5 * 24; h[6] = 5;
    dbEntry(0, "smpg5", 0x44000, 0, 0); dbEntry(1, "smpg2", 0x40400, 0, 0); dbEntry(2, "ldob15", 0x40b00, 0, 0); dbEntry(3, "SN7", 0x5002c, 8, 0);
    dbEntry(4, "smpe4", 0x36a00, 0, 0);
    uint8_t *data = reinterpret_cast<uint8_t *>(db) + 144 + 5 * 24;
    data[0] = 0x50; data[1] = 0x16; data[2] = 8; data[4] = 0x10; data[6] = 1;   // lv=4/1650/8/10
    native_thor_wcn = nullptr;
}
void fanTick() {
    const bool up = nowUs / 1000 >= fanAtMs;
    native_thor_fan[TF_STATE] = up ? fanState : 1u; native_thor_fan[TF_MODE] = fanMode; native_thor_fan[TF_FLAGS] = up ? fanFlags : 0u;
}
// Every pending command word in the observer window runs now (called from IODelay: the driver polls after each command).
void arbiter() {
    if (chn[0]) {
        const uint32_t cmd = chn[0], ppid = (core[(0x2000 + 4 * kClkApid) / 4] >> 8) & 0xfff, off = (cmd >> 4) & 0xff;
        chn[0] = 0;
        if ((cmd >> 27) != 0 || (cmd & 0x07fff00fu) || (chn[4] >> 8) || (cnfg[kClkApid] & 7)) ++badCommands;
        if (lockDepth != 1) ++commandsUnlocked;
        for (unsigned w : {1u, 3u, 5u, 6u, 7u}) if (chn[w]) ++badCommands;
        spmiWrites.push_back({ppid, off, chn[4], storeCount()});
        const unsigned n = static_cast<unsigned>(spmiWrites.size());
        chn[2] = n == chnFail ? 3 : 1;
        if (n != chnFail && n != chnDrop) regs[ppid][off] = static_cast<uint8_t>(chn[4]);
        if (onSpmi) onSpmi(n);
    }
    for (unsigned apid = 0; apid < THOR_FAN_ARB_MAX_APIDS; ++apid) {
        uint32_t *ch = obs + 8 * apid;
        if (!ch[0]) continue;
        const uint32_t cmd = ch[0], map = core[(0x2000 + 4 * apid) / 4];
        ch[0] = 0;
        ++commands;
        if (!firstCommandMs) firstCommandMs = static_cast<uint32_t>(nowUs / 1000);
        const unsigned ppid = (map >> 8) & 0xfff, off = (cmd >> 4) & 0xff;
        if ((cmd >> 27) != 1 || (cmd & 0x07fff00fu)) ++badCommands;
        if (lockDepth != 1) ++commandsUnlocked;
        reads.insert({ppid, off});
        ch[2] = off == failOff ? 3 : 1;
        uint8_t v = regs[ppid].count(off) ? regs[ppid][off] : 0xee;
        if (flaky && !(commands % flaky)) v ^= 0x55;
        if (flip.count({ppid, off}) && (flips++ & 1)) v ^= flip[{ppid, off}];
        ch[6] = 0xabcdef00u | v;
        for (unsigned w : {1u, 3u, 4u, 5u, 7u}) if (ch[w]) ++badCommands;   // anything else stored in the channel
    }
}
}  // namespace host
extern "C" {
volatile uint32_t native_thor_fan[THOR_FAN_WORDS];
namespace host {struct End {int unused = 0;}; uint64_t endUs; void endAt() {if (endUs && nowUs >= endUs) {endUs = 0; throw End{};}}}      // level 6 does not return: the test ends the run
void IOSleep(unsigned ms) {if (host::lockDepth) ++host::sleepsLocked; host::nowUs += 1000ull * ms; host::fanTick(); host::upLate(); host::endAt();}
void IODelay(unsigned us) {host::nowUs += us; host::arbiter(); host::upLate();}
bool PE_parse_boot_argn(const char *name, void *value, int size) {
    auto it = host::args.find(name);
    if (it == host::args.end() || size != 4) return false;
    memcpy(value, &it->second, 4);
    return true;
}
char *PE_boot_args(void) {return const_cast<char *>(host::cmdline.c_str());}
uint64_t mach_absolute_time(void) {return host::nowUs;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000;}
kern_return_t kernel_thread_start(thread_continue_t f, void *arg, thread_t *) {if (!host::threadStarts) return 5; ++host::threads; f(arg, 0); return KERN_SUCCESS;}
void thread_deallocate(thread_t) {}
void thread_set_thread_name(thread_t, const char *) {}
thread_t current_thread(void) {return nullptr;}
uint64_t thor_fan_arb_phys(unsigned which) {const uint64_t w[] = {host::kCore, host::kCnfg, host::kObs, host::kChnls}; return which < 4 ? w[which] : 0;}
bool thor_spmi_lock_init(void) {return host::lockInit;}
bool thor_spmi_lock(void) {if (!host::lockWorks) return false; ++host::lockDepth; return true;}
void thor_spmi_unlock(void) {--host::lockDepth;}
}
void *host_alloc(size_t bytes, bool zero) {host::allocated += static_cast<long>(bytes); void *p = malloc(bytes); if (p) memset(p, zero ? 0 : 0xa5, bytes); return p;}
void host_free(void *p, size_t bytes) {host::allocated -= static_cast<long>(bytes); free(p);}
IODeviceMemory *IODeviceMemory::withRange(uint64_t phys, uint64_t len) {return new IODeviceMemory{phys, len};}
void IODeviceMemory::release() {delete this;}
IOMemoryMap *IODeviceMemory::map(unsigned options) {
    host::mapped.push_back({phys, len, options});
    uintptr_t va = 0;
    if (phys == host::kCore && len == 0x3000) va = reinterpret_cast<uintptr_t>(host::core);
    if (phys == host::kCnfg && len == 0x1000) va = reinterpret_cast<uintptr_t>(host::cnfg);
    if (phys == 0x81c60000ull && len == 0x20000) va = reinterpret_cast<uintptr_t>(host::db);
    if (phys >= host::kObs && phys + len <= host::kObs + sizeof host::obs) va = reinterpret_cast<uintptr_t>(host::obs) + (phys - host::kObs);
    if (phys == host::kChnls + 0x1000ull * host::kClkApid && len == 0x1000 && !(options & kIOMapReadOnly)) {++host::chnMaps; va = reinterpret_cast<uintptr_t>(host::chn);}
    if (host::noArb && phys >= host::kCore && phys < host::kChnls + 0x1000000 && (phys >> 24) == host::noArb) return nullptr;
    if (!va) va = host::upMap(phys, len, options);
    if (!va) return nullptr;
    ++host::maps;
    return new IOMemoryMap{va};
}
void IOMemoryMap::release() {--host::maps; host::upUnmap(va); delete this;}

static void test_policy() {
    for (unsigned wcn = 0; wcn < 40; ++wcn)
        for (unsigned wifi = 0; wifi < 40; ++wifi)
            for (int present = 0; present < 2; ++present) CHECK(thor_wcn_wifi_ok(wifi, thor_wcn_level(present, wcn)) == (wifi < 2 || (present && (wcn == 6 || (wifi == 2 && wcn == 5)))));
    CHECK(thor_wcn_level(1, 0xffffffffu) == 1u && thor_wcn_level(1, THOR_WCN_BUILT + 1u) == 1u && thor_wcn_level(1, THOR_WCN_BUILT) == THOR_WCN_BUILT && thor_wcn_level(0, 6) == 0u && thor_wcn_level(1, 0) == 0u && thor_wcn_level(1, 1) == 1u);
    CHECK(!thor_wcn_wifi_ok(0xffffffffu, thor_wcn_level(1, 0xffffffffu)));
    // The requirement itself, for a later build: wifi=2 from level 4, wifi>=3 from level 6.
    for (unsigned lvl = 0; lvl < 9; ++lvl)
        for (unsigned wifi = 0; wifi < 9; ++wifi) CHECK(thor_wcn_wifi_ok(wifi, lvl) == (wifi < 2 || (wifi == 2 && lvl >= 5) || lvl >= 6));
    for (unsigned w = 0; w < 9; ++w) CHECK(thor_wcn_win_ok(w) == (w < 3));
    CHECK(thor_wcn_arb_phys(3) == 0 && thor_wcn_arb_phys(4) == 0 && thor_wcn_arb_phys(2) == host::kObs);
    printf("policy: wifi=2 at level 5 only, wifi>=3 refused at every level of this build\n");
}

static void test_list() {
    const Reads want = approved();
    Reads listed, admitted;
    CHECK(want.size() == 37);
    for (unsigned kind = 0; kind < THOR_WCN_PERIPHS; ++kind) {
        for (unsigned i = 0; i < thor_wcn_nread(kind); ++i) listed.insert({thor_wcn_ppid(kind), thor_wcn_reg(kind, i)});
        CHECK(thor_wcn_reg(kind, 0) == 4 && thor_wcn_reg(kind, 1) == 5 && thor_wcn_reg(kind, thor_wcn_nread(kind)) == 0x100);
        const uint32_t map = thor_wcn_ppid(kind) << 8;
        for (unsigned off = 0; off < 256; ++off) {
            if (thor_wcn_read_ok(kind, 10, 768, map, 1u << 27 | off << 4)) admitted.insert({thor_wcn_ppid(kind), off});
            for (uint32_t bad : {0u, 2u << 27, 3u << 27, 5u << 27, 1u << 27 | 1u, 1u << 27 | 7u, 1u << 27 | 8u, 1u << 27 | 1u << 12, 1u << 27 | 1u << 26})
                CHECK(!thor_wcn_read_ok(kind, 10, 768, map, bad | off << 4));
        }
        CHECK(!thor_wcn_read_ok(kind, 768, 768, map, 1u << 27 | 4u << 4) && thor_wcn_read_ok(kind, 767, 768, map, 1u << 27 | 4u << 4));
        CHECK(!thor_wcn_read_ok(kind, 10, 1025, map, 1u << 27 | 4u << 4));
        for (unsigned ppid = 0; ppid < 4096; ++ppid)
            CHECK(thor_wcn_read_ok(kind, 10, 768, ppid << 8, 1u << 27 | 4u << 4) == (ppid == thor_wcn_ppid(kind)));
    }
    CHECK(listed == want && admitted == want);
    CHECK(!thor_wcn_read_ok(THOR_WCN_PERIPHS, 10, 768, 0xfffu << 8, 1u << 27 | 4u << 4) && thor_wcn_ppid(THOR_WCN_PERIPHS) == 0xfff);
    printf("list: %zu reads (6 PPIDs), nothing else admitted\n", want.size());
}

static void test_verdict() {
    uint32_t g[7] = {0x10, 0x12, 1, 0, 5, 2, 0x80};
    CHECK(thor_wcn_verdict(THOR_WCN_GPIO3, g) == 3);
    g[6] = 0; CHECK(thor_wcn_verdict(THOR_WCN_GPIO3, g) == 1); g[6] = 0x80;
    g[2] = 0; CHECK(thor_wcn_verdict(THOR_WCN_GPIO3, g) == 1); g[2] = 1;
    g[5] = 0; CHECK(thor_wcn_verdict(THOR_WCN_GPIO3, g) == 1); g[5] = 2;
    for (unsigned s = 0; s < 256; ++s) {g[1] = s; CHECK((thor_wcn_verdict(THOR_WCN_GPIO3, g) != 0) == (s >= 0x10 && s <= 0x13));}
    g[1] = 0x12; g[4] = 0x102; CHECK(thor_wcn_verdict(THOR_WCN_GPIO3, g) == 0);
    const unsigned lo[6] = {0, 904, 1200, 1800, 800, 500}, hi[6] = {0, 984, 1352, 2000, 1000, 1004};   // Thor DT, mV
    for (unsigned kind = 1; kind < 6; ++kind)
        for (unsigned mv = 0; mv < 2100; ++mv) {
            uint32_t r[7] = {0x1c, 0x11, 0x87, mv & 0xff, mv >> 8, 0x80, THOR_WCN_REG_NONE};
            const uint32_t in = mv >= lo[kind] && mv <= hi[kind] ? 4u : 0u;
            CHECK(thor_wcn_verdict(kind, r) == (3u | in));
            r[2] = 7; CHECK(thor_wcn_verdict(kind, r) == (1u | in)); r[2] = 0x87;
            r[5] = 0; CHECK(thor_wcn_verdict(kind, r) == (1u | in)); r[5] = 0x80;
            r[1] = 0x12; CHECK(thor_wcn_verdict(kind, r) == 0); r[1] = 0x11;
            r[0] = 0x04; CHECK(thor_wcn_verdict(kind, r) == 0);
        }
    CHECK(thor_wcn_mv(0x101, 3) == 0 && thor_wcn_mv(0xc4, 3) == 964);
    uint32_t v[6] = {0, 7, 7, 7, 5, 5};
    CHECK(thor_wcn_go(v));
    for (unsigned k = 1; k < 6; ++k) for (uint32_t x = 0; x < 8; ++x) {
        const uint32_t keep = v[k]; v[k] = x;
        CHECK(thor_wcn_go(v) == (k <= 3 ? x == 7 : (x & 1u) != 0)); v[k] = keep;
    }
    CHECK(thor_wcn_ready(59999, 2, 3, THOR_FAN_F_LPG) == 0 && thor_wcn_ready(60000, 2, 3, THOR_FAN_F_LPG) == 1);
    CHECK(thor_wcn_ready(60000, 1, 3, THOR_FAN_F_LPG) == 0 && thor_wcn_ready(60000, 2, 1, THOR_FAN_F_LPG) == 0 && thor_wcn_ready(60000, 2, 3, ~THOR_FAN_F_LPG) == 0);
    CHECK(thor_wcn_ready(179999, 0, 0, 0) == 0 && thor_wcn_ready(180000, 0, 0, 0) == -1 && thor_wcn_ready(180000, 2, 2, THOR_FAN_F_LPG) == 1);
    printf("verdict: identity, on, DT range, go, start condition\n");
}

static void clean() {
    CHECK(host::lockDepth == 0 && host::maps == 0 && host::sleepsLocked == 0 && host::commandsUnlocked == 0 && host::badCommands == 0);
    CHECK(host::allocated == (native_thor_wcn ? static_cast<long>(TW_WORDS * 4) : 0));
    if (native_thor_wcn) {IOFree(const_cast<uint32_t *>(native_thor_wcn), TW_WORDS * 4); native_thor_wcn = nullptr;}
}
static void test_run() {
    host::reset();
    thor_wcn_probe();
    const volatile uint32_t *w = native_thor_wcn;
    CHECK(w != nullptr);
    if (!w) return;
    CHECK(w[TW_STATE] == 2 && w[TW_ERR] == 0 && w[TW_GO] == 1 && w[TW_REFUSED] == 0 && w[TW_VERR] == 0 && w[TW_VMIS] == 0);
    CHECK(host::reads == approved() && host::commands == 74 && host::firstCommandMs >= 60000 && host::threads == 1);   // two equal reads each
    CHECK(w[TW_APID] == 575 && w[at(TW_APID, THOR_WCN_S5G)] == 700 && w[at(TW_OWNER, THOR_WCN_S4E)] == 3 && w[at(TW_NMAP, THOR_WCN_S4G)] == 1);
    CHECK(w[TW_V] == 1 && w[at(TW_V, THOR_WCN_S4E)] == 7 && w[at(TW_V, THOR_WCN_S2G)] == 5);
    CHECK(w[TW_REG + 4] == 4 && w[TW_REG + 6] == 0x80 && w[TW_REG + 7 * THOR_WCN_S6G + 4] == 7 && w[TW_REG + 7 * THOR_WCN_S6G + 6] == 0x200);
    CHECK(w[TW_DB_RC] == 0 && w[TW_DB_ADDR] == 0x44000 && w[TW_DB_ADDR + 1] == 0x40400 && w[TW_DB_ADDR + 2] == 0x40b00 && w[TW_DB_ADDR + 3] == 0x5002c);
    CHECK(w[TW_DB_LV] == 4 && w[TW_DB_LV + 1] == 0x1650 && w[TW_DB_LV + 2] == 8 && w[TW_DB_LV + 3] == 0x10);
    std::set<uint64_t> rw;
    for (const host::Map &m : host::mapped) {
        if (!(m.options & kIOMapReadOnly)) {rw.insert(m.phys); CHECK(m.len == 0x1000 && m.phys >= host::kObs && m.phys < host::kChnls);}
        CHECK(m.phys != host::kChnls && (m.options & kIOMapInhibitCache));
    }
    CHECK(rw == (std::set<uint64_t>{host::kObs + 0x2000, host::kObs + 0x3000, host::kObs + 0x4000, host::kObs + 0x5000}));
    thor_wcn_probe(); CHECK(host::threads == 1);   // once
    clean();
    // off: thor-wcn unset or 0 does nothing at all
    for (int zero = 0; zero < 2; ++zero) {
        host::reset(); if (zero) host::args["thor-wcn"] = 0; else host::args.erase("thor-wcn");
        thor_wcn_probe(); CHECK(!native_thor_wcn && !host::commands && host::mapped.empty() && !host::threads); clean();
    }
    // a larger argument reads as level 1 and is refused by its own reason
    host::reset(); host::args["thor-wcn"] = 7; thor_wcn_probe();
    CHECK(host::reads == approved() && native_thor_wcn[TW_ARG] == 7 && native_thor_wcn[TW_LEVEL] == 1 && static_cast<int>(native_thor_wcn[TWU_STATE]) == -1 && native_thor_wcn[TWU_WHY] == 4); clean();
    // the fan late (100 s), never, or not driven (thor-fan=1)
    host::reset(); host::fanAtMs = 100000; thor_wcn_probe(); CHECK(host::firstCommandMs >= 100000 && host::firstCommandMs < 102000 && native_thor_wcn[TW_STATE] == 2); clean();
    for (int k = 0; k < 2; ++k) {
        host::reset(); if (k) host::fanMode = 1; else host::fanFlags = THOR_FAN_F_NOPLAN | THOR_FAN_F_GAVEUP;
        thor_wcn_probe(); CHECK(static_cast<int>(native_thor_wcn[TW_STATE]) == -3 && !host::commands && host::mapped.empty()); clean();
    }
    // a foreign TYPE: two reads of that PPID, no more
    host::reset(); host::regs[0x6a4][4] = 0x04; thor_wcn_probe();
    {Reads some = approved(); for (unsigned off : {8u, 0x40u, 0x41u, 0x46u}) some.erase({0x6a4, off}); CHECK(host::reads == some);}
    CHECK(native_thor_wcn[TW_ERR] == (THOR_WCN_S4G << 8 | 0x20u) && !native_thor_wcn[TW_GO] && native_thor_wcn[TW_REG + 7 * THOR_WCN_S4G + 2] == 0x200); clean();
    // a missing PPID, a failing register, an unstable bus, no lock
    host::reset(); host::map(300, 0x4a1, 0); thor_wcn_probe(); CHECK(native_thor_wcn[TW_ERR] == (THOR_WCN_S4E << 8 | 0x30u) && !native_thor_wcn[TW_GO]);
    for (const auto &r : host::reads) CHECK(r.first != 0x4a4 && r.first != 0x4a1);
    clean();
    host::reset(); host::failOff = 0x46; thor_wcn_probe(); CHECK(native_thor_wcn[TW_ERR] == 2 && native_thor_wcn[TW_REG + 6] == 0x102 && !native_thor_wcn[TW_GO] && native_thor_wcn[TW_VERR] && native_thor_wcn[TW_VBAD]); clean();
    host::reset(); host::flaky = 7; thor_wcn_probe(); CHECK(native_thor_wcn[TW_VMIS] > 0 && native_thor_wcn[TW_GO] == 1); clean();
    host::reset(); host::lockWorks = false; thor_wcn_probe(); CHECK(!host::commands && native_thor_wcn[TW_ERR] == 9); clean();
    host::reset(); host::lockInit = false; thor_wcn_probe(); CHECK(!host::threads && static_cast<int>(native_thor_wcn[TW_STATE]) == -21); clean();
    host::reset(); host::threadStarts = false; thor_wcn_probe(); CHECK(static_cast<int>(native_thor_wcn[TW_STATE]) == -20); clean();
    host::reset(); host::core[0] = 0x80000000; thor_wcn_probe(); CHECK(native_thor_wcn[TW_ERR] == 3 && !host::commands); clean();
    host::reset(); host::db[1] = 0; thor_wcn_probe(); CHECK(native_thor_wcn[TW_DB_RC] == 3 && host::reads == approved()); clean();
    host::reset(); host::dbEntry(1, "smpx2", 1, 0, 0); thor_wcn_probe(); CHECK(native_thor_wcn[TW_DB_RC] == 0x200 && native_thor_wcn[TW_DB_ADDR + 1] == 0); clean();
    printf("run: 37 registers read on the arbiter model, READL only, locked, after 60 s and the fan\n");
}

static void test_power() {
    host::reset(); host::args.clear();
    for (unsigned radio = 0; radio < 2; ++radio) {CHECK(thor_wcn_power_get(radio) > 0); CHECK(thor_wcn_power_put(radio) == 0);}
    CHECK(thor_wcn_power_put(0) == 0 && native_thor_wcn && native_thor_wcn[TW_GETS] == 2 && native_thor_wcn[TW_PUTS] == 3);
    CHECK(host::mapped.empty() && !host::commands && host::nowUs == 5000000);
    CHECK(thor_wcn_wifi_allowed(1) == 1 && native_thor_wcn[TW_WIFI] == 0 && thor_wcn_wifi_allowed(5) == 0 && native_thor_wcn[TW_WIFI] == 5);
    clean();
    for (unsigned wcn = 0; wcn < 9; ++wcn) {host::reset(); host::args["thor-wcn"] = wcn; CHECK(thor_wcn_wifi_allowed(2) == (wcn == 5 || wcn == 6) && thor_wcn_wifi_allowed(3) == (wcn == 6) && thor_wcn_wifi_allowed(5) == (wcn == 6) && thor_wcn_wifi_allowed(0)); clean();}
    printf("power: get fails, put only counts, wifi>=3 only at level 6\n");
}

static std::string slurp(const std::string &path) {
    std::string s; FILE *f = fopen(path.c_str(), "rb");
    if (!f) {printf("cannot open %s\n", path.c_str()); return s;}
    char b[65536]; for (size_t n; (n = fread(b, 1, sizeof b, f));) s.append(b, n);
    fclose(f); return s;
}
static unsigned times(const std::string &s, const std::string &k) {unsigned n = 0; for (size_t p = 0; (p = s.find(k, p)) != std::string::npos; p += k.size()) ++n; return n;}
// The text a Thor build (thor = true) or another board compiles: only the SHENG_BOARD_NO_PMIC conditionals are evaluated. Comments dropped.
static std::string side(const std::string &s, bool thor) {
    std::string out; std::vector<int> st;   // 1 keep, 0 drop, 2 other conditional
    for (size_t p = 0; p < s.size();) {
        size_t e = s.find('\n', p); if (e == std::string::npos) e = s.size();
        std::string l = s.substr(p, e - p); p = e + 1;
        const size_t c = l.find("//"); if (c != std::string::npos) l.erase(c);
        while (!l.empty() && l.back() == ' ') l.pop_back();
        if (!l.compare(0, 3, "#if")) st.push_back(l == "#if SHENG_BOARD_NO_PMIC" ? thor : l == "#if !SHENG_BOARD_NO_PMIC" ? !thor : 2);
        else if (l == "#else" && !st.empty() && st.back() != 2) st.back() = !st.back();
        else if (l == "#endif" && !st.empty()) st.pop_back();
        else {bool keep = true; for (int x : st) keep = keep && x; if (keep) out += l + "\n";}
    }
    return out;
}
static void test_source(const std::string &root) {
    const std::string wifi = slurp(root + "/package/WifiProbe.cpp"), on = side(wifi, true), off = side(wifi, false);
    for (const char *k : {"powerRails", "pmicPrepare", "kRails", "\"smp", "\"ldo", "\"SN7\"", "kRscDrv", "qcom_rpmh", "qcom_cmd_db_find", "br_write8", "gWcnOwners"}) {
        if (times(on, k)) printf("  Thor side of WifiProbe.cpp has %s\n", k);
        CHECK(times(on, k) == 0 && times(off, k) >= 1);
    }
    CHECK(times(on, "extern \"C\" int sheng_wcn_power_get(unsigned radio) {return radio > SHENG_WCN_BLUETOOTH ? EINVAL : thor_wcn_power_get(radio);}\n") == 1);
    CHECK(times(on, "extern \"C\" int sheng_wcn_power_put(unsigned radio) {return radio > SHENG_WCN_BLUETOOTH ? EINVAL : thor_wcn_power_put(radio);}\n") == 1);
    CHECK(times(on, "sheng_wcn_power_get(") == 1 && times(off, "sheng_wcn_power_get(") >= 1 && times(on, "sheng_wcn_power_put(") == 1);
    const size_t probe = on.find("extern \"C\" void sheng_wifi_probe(void) {");
    const size_t gate = on.find("if (stage >= 2) {if (!thor_wcn_wifi_allowed(stage)) native_wifi_stats[0] = static_cast<uint32_t>(-9); return;}", probe);
    const size_t start = on.find("kernel_thread_start(wifiThread", probe);
    CHECK(probe != std::string::npos && gate != std::string::npos && gate < start && times(on, "kernel_thread_start(wifiThread") == 1);
    // The bring-up, the endpoint probe and the grant are not in the Thor build of this file (T69).
    for (const char *k : {"bringUp(", "endpointProbe(", "native_ufs_thor_wifi_grant", "mapTlmm("}) CHECK(times(on, k) == 0);
    CHECK(times(off, "bringUp(") == 2 && times(off, "endpointProbe(") == 2);
    // Level 6: the driver thread, its configuration space only through the guard, no MSI receiver, no RAM dump text in the log, no mapping by address.
    for (const char *k : {"        rddmScan();\n", "msiAttach();", "int msiAttach(", "void rddmScan() {", "gMsiDbi", "boot_log_export_put(generation"}) CHECK(times(on, k) == 0 && times(off, k) >= 1);
    CHECK(times(on, "thor_wcn_cfg_write(gThorCtx, o & ~3u, thor_wcn_cfg_merge(cfgWord(o & ~3u), o, size, v))") == 1 && times(on, "thor_wcn_cfg_write(gThorCtx") == 1 && times(off, "thor_wcn_cfg_write(gThorCtx") == 0);
    CHECK(times(on, "return thor_wcn_cfg_read(gThorCtx, off & ~3u);") == 1 && times(on, "board.map_phys = [](uint64_t, size_t) -> void * {return nullptr;};") == 1 && times(on, "const int msi = -1;") == 1);
    CHECK(times(on, "void pSleep(unsigned ms) {thorCheck(); IOSleep(ms); thorCheck();}") == 1 && times(on, "void pPoll() {\n    thorCheck();\n") == 1 && times(on, "        thorCheck();\n") == 1 && times(on, "    if (r) return;\n") == 1);
    CHECK(times(on, "&& current_thread() == gThorThread && !get_preemption_level()) thorPark(0);}") == 1 && times(on, "while (get_preemption_level() > 0) _enable_preemption();") == 1);
    // wmsi=1: the loop follows the line; the interrupt side stores nothing to the device; a stop wakes the loop. wips=0 only when given.
    CHECK(times(on, "        if (const bool now = __atomic_load_n(&gMsiAttached, __ATOMIC_ACQUIRE); now != delivered) {\n            delivered = now;\n            nw_wifi_irq_mode(now);\n") == 1);
    CHECK(times(on, "        __atomic_fetch_or(&gMsiPending, vectors, __ATOMIC_RELEASE);\n    }\n    __atomic_store_n(&gMsiAttached, vectors != 0, __ATOMIC_RELEASE);\n    sheng_wifi_wake();\n}\n") == 1);
    CHECK(times(on, "{__atomic_store_n(&gThorStop, 1u, __ATOMIC_RELEASE); sheng_wifi_wake();}") == 1 && times(on, " = armcpu_spi_attach(") == 0 && times(on, "armcpu_spi_mask(kMsi") == 0);
    CHECK(times(on, "    unsigned idlePs = 1;\n    board.no_idle_ps = PE_parse_boot_argn(\"wips\", &idlePs, sizeof idlePs) && !idlePs;\n") == 1 && times(off, "no_idle_ps") == 0);
    CHECK(times(on, "kernel_thread_start(thorThread") == 1 && on.find("kernel_thread_start(thorThread") > on.find("int sheng_wifi_thor_start("));
    CHECK(times(on, "return PE_parse_boot_argn(\"wifi-aj\", &aj, sizeof aj) && aj;") == 1);
    {
        const std::string net = slurp(root + "/package/WifiNet.cpp");
        const size_t join = net.find("if (!sheng_wifi_join_allowed()) {"), next = net.find("nw_wifi_connect(", join), before = net.rfind("nw_wifi_connect(", join);
        CHECK(join != std::string::npos && next != std::string::npos && before == std::string::npos && times(net, "nw_wifi_connect(") == 2 && times(net, "if (aj && kernel_thread_start(autoJoin") == 2);
    }
    CHECK(thor_wcn_cfg_merge(0x00092810, 0x78, 2, 0x0810) == 0x0810 && thor_wcn_cfg_merge(0x10120003, 0x80, 2, 0) == 0 && thor_wcn_cfg_merge(0x11223344, 0x82, 2, 0xaabb) == 0xaabb3344 &&
          thor_wcn_cfg_merge(0x11223344, 0x81, 1, 0x155) == 0x11225544 && thor_wcn_cfg_merge(0x11223344, 0x80, 4, 5) == 5 && thor_wcn_cfg_merge(0xffffffff, 0x78, 2, 0x12345) == 0x2345);
    for (const char *f : {"BluetoothProbe.cpp"}) {const std::string b = slurp(root + "/package/" + f); CHECK(!b.empty() && !times(b, "qcom_rpmh") && !times(b, "powerRails"));}
    // The storage driver's copy of the level rule: the patch in this repository.
    const std::string patch = slurp(root + "/patches-external/ShengUfs.patch");
    CHECK(times(patch, "+static const uint32_t kThorUfsWcnBuilt = " + std::to_string(THOR_WCN_BUILT) + "u, kThorUfsWcnStream = 5u;\n") == 1);
    const std::string log = slurp(root + "/package/BootLog.c");
    for (const char *k : {"THOR_WCN_S_FMT,", "THOR_WCN_V_FMT,", "THOR_WCN_G_FMT,", "THOR_WCN_P_FMT,", "THOR_WCN_C_FMT,", "{\"thor wcn\", LogWifi}", "#include \"ThorWcn.h\""}) CHECK(times(log, k) == 1);
    const size_t tags = log.find("log_tags[] = {"), mine = log.find("{\"thor wcn\"", tags);
    CHECK(tags != std::string::npos && mine != std::string::npos);
    for (size_t p = log.find("{\"", tags); p < mine; p = log.find("{\"", p + 2)) CHECK(strncmp("thor wcn", log.c_str() + p + 2, log.find('"', p + 2) - p - 2) != 0);
    CHECK(times(slurp(root + "/package/LegacyDisplayProbe.cpp"), "    if (thor_wcn_probe) thor_wcn_probe();\n") == 1);
    printf("source: WifiProbe Thor side has no rail vote; gate before the thread; UFS patch, rows, tag\n");
}

static void test_rows() {
    char row[600]; const unsigned U = 0xffffffffu, R = 0x3ff; const int I = static_cast<int>(0x80000000u); int n[5];
    n[0] = snprintf(row, sizeof row, THOR_WCN_S_FMT, U, U, I, U, U, U, U, U, U, U, U, U, U);
    n[1] = snprintf(row, sizeof row, THOR_WCN_V_FMT, U, U, U, U);
    n[2] = snprintf(row, sizeof row, THOR_WCN_G_FMT, I, U, U, R, R, R, R, R, R, R, U);
    n[3] = snprintf(row, sizeof row, THOR_WCN_P_FMT, 0xfffu, 6u, 'G', I, U, U, R, R, R, R, R, R, 65535u, U);
    n[4] = snprintf(row, sizeof row, THOR_WCN_C_FMT, U, U, U, U, U, U, U, U, U, U);
    for (int x : n) CHECK(x > 0 && x + 1 < 240);
    CHECK(TWU_STATE == TW_DB_LV + 4 && TWU_REQ == TWU_ADDR + THOR_WCN_NRES && TWU_RAIL == TWU_REQ + THOR_WCN_NVOTE && TW_REG == TW_V + 6 && TW_DB_RC == TW_REG + 42);
    const char id[7] = "?EGGGG"; const unsigned num[6] = {0, 4, 4, 6, 2, 5};
    for (unsigned k = 1; k < 6; ++k) CHECK(thor_wcn_rail_id(k) == id[k] && thor_wcn_rail_n(k) == num[k]);
    printf("rows: S %d V %d G %d P %d C %d chars worst; record %u words\n", n[0], n[1], n[2], n[3], n[4], static_cast<unsigned>(TW_WORDS));
}

#include "ThorWcnUpTests.h"

int main(int argc, char **argv) {
    const std::string root = argc == 3 && !strcmp(argv[1], "--root") ? argv[2] : ".";
    test_policy(); test_list(); test_verdict(); test_run(); test_power(); test_source(root); test_rows(); test_up(root);
    if (failures) {printf("ThorWcnTests: %d FAILED\n", failures); return 1;}
    printf("ThorWcnTests: all passed\n");
    return 0;
}
