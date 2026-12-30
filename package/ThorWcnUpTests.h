// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of thor-wcn levels 2 and up (round T66), included by ThorWcnTests.cpp, whose arbiter and command database model they share.
// ThorWcnUp.cpp runs unchanged on a register model that records every store in order. The expected stores are written out here as physical
// addresses and values, without using ThorWcnUp.h. The start state is what W1 measured on the Thor (2026-12-21).
#include <functional>

typedef std::vector<std::pair<uint64_t, uint32_t>> Stores;
volatile uint32_t native_thor_btm[THOR_BTM_WORDS];
volatile uint32_t native_thor_wd[THOR_WD_WORDS];
namespace host {bool behindGdsc(uint64_t phys);}
namespace host {
struct Region {uint64_t phys; uint32_t bytes; bool rw; std::vector<uint32_t> mem;};
std::vector<Region> regions;
struct Mapped {uint64_t phys; bool rw;};
std::map<uintptr_t, Mapped> live;            // mapped windows of ThorWcnUp.cpp by address (an address range is never reused)
uintptr_t nextVa;
Stores stores;
size_t storeCount() {return stores.size();}
std::vector<uint64_t> storeUs;               // when
unsigned badAccess;                          // outside a mapping, a store to a read-only one, or RSC access without its lock
bool appsLock, appsHeld;
unsigned rpmhSilent, requests;               // rpmhSilent: the request with this number (from 1) is never answered
bool rscBusy, sticky;                        // sticky: an old completed bit never clears
std::string noMap;                           // unused windows fail to map: "phys" in hex
std::map<uint32_t, uint32_t> votes;          // resource address -> data, as the AOP holds them
unsigned aopFloor;                           // what S5G and S2G do not go below while on, mV: 852 as W2 measured on the Thor
std::function<void(uint32_t, uint32_t)> onVote;
std::function<void()> late;

uint32_t *cell(uint64_t phys) {
    for (Region &r : regions) if (phys >= r.phys && phys + 4 <= r.phys + r.bytes && !(phys & 3)) return &r.mem[(phys - r.phys) / 4];
    return nullptr;
}
uint32_t reg(uint64_t phys) {uint32_t *c = cell(phys); return c ? *c : ~0u;}
void region(uint64_t phys, uint32_t bytes) {regions.push_back({phys, bytes, true, std::vector<uint32_t>(bytes / 4)});}
unsigned peeks;                              // device reads
// The MSI line: thor-live.dts pcie@1c00000 interrupts <0 0x8d 4> "msi0": INTID 32 + 0x8d, level. The receiver's reset values were not measured on
// the Thor; msiDirt starts it with other ones.
struct Spi {void (*handler)(void *) = nullptr; void *ctx = nullptr; uint32_t intid = 0; int rc = 0; unsigned attaches = 0, masks = 0, calls = 0; uint64_t atUs = 0; bool edge = false, masked = true, in = false; std::vector<uint32_t> told;} spi;
bool msiDirt, ackDead;
unsigned regStores, dropStore;               // stores outside the RSC; the one with this number (from 1) does not stick
bool gdscStays, gdscDead, phyGdscDead, rcgStuck, parfOnes;
uint32_t deadBranches;                       // bit per branch, WifiProbe.cpp's order
bool btmRuns;
bool phyDead, linkDead;                      // level 4: PHYSTATUS stays high; no link
bool noGrant, noFaultRegs, barDead; uint32_t smmu[10], barMask; std::vector<uint32_t> asked;   // level 5: NativeUfs.cpp's answers, the endpoint's BAR0
bool wlanSeen; uint64_t railsBackUs; unsigned railLagMs;      // W4: the shared supplies rise with WLAN_EN and fall back railLagMs after it
uint64_t ltssmUs; unsigned linkForMs, epLate;    // link up 30 ms after LTSSM and PERST#, for linkForMs (0: stays); first endpoint reads answered with a retry
constexpr uint64_t kRsc = 0x17a20000, kTcs = kRsc + 0xd00 + 2 * 672;
// The values after a reset of the controller and of the PHY.
void blockReset() {
    for (Region &r : regions) if (r.phys == 0x1c00000 || r.phys == 0x60000000 || r.phys == 0x60001000) for (uint32_t &v : r.mem) v = 0;
    *cell(0x1c00000) = 0x20000365; *cell(0x1c00020) = 0x30; *cell(0x1c00040) = 0x11; *cell(0x1c001a8) = 7; *cell(0x1c001b0) = 0x40;
    for (Region &r : regions) if (r.phys == 0x1c02000) for (uint32_t &v : r.mem) v = 0x5a5a5a5a;     // the table: anything; bypass on
    *cell(0x1c02c00) = 1;
    *cell(0x60000000) = 0x011317cb; *cell(0x60000004) = 0x100000; *cell(0x60000018) = 0xab000000;
}
void endpointReset() {*cell(0x60100004) = 0x100000; *cell(0x60100010) = 4; *cell(0x60100014) = 0; *cell(0x6010002c) = 0x110717cb;}
void phyReset() {for (Region &r : regions) if (r.phys == 0x1c06000) for (uint32_t &v : r.mem) v = 0; *cell(0x1c06200) = 1; *cell(0x1c06214) = 0x40;}
bool phyRuns() {
    return !phyDead && (*cell(0x1c06240) & 3) == 3 && !(*cell(0x1c06200) & 1) && (*cell(0x1c06244) & 3) == 3 && !(*cell(0x16b070) & 3) && (*cell(0x1fd5100) & 1) && !(*cell(0x16c01c) & 1);
}
bool linkUp() {
    if (linkDead || !ltssmUs || !phyRuns() || *cell(0x1c01000) != 4 || !(*cell(0x1c001b0) & 0x100)) return false;
    if (*cell(0xf15e000) != 0x201 || !(*cell(0xf15e004) & 2) || *cell(0xf150000) != 0x2c1 || !(*cell(0xf150004) & 2) || *cell(0xf15f000) != 7) return false;
    return nowUs >= ltssmUs + 30000 && (!linkForMs || nowUs < ltssmUs + 30000 + 1000ull * linkForMs);
}
// What the hardware makes of the registers: GDSC state, halted branches, RCG update bits.
void settle() {
    auto bit = [](uint64_t phys, bool on) {uint32_t *c = cell(phys); *c = on ? *c | 0x80000000u : *c & 0x7fffffffu;};
    const uint32_t collapse = *cell(0x152020), v8 = *cell(0x152008), v0 = *cell(0x152000);
    const bool on = !(collapse & 1) && !gdscDead, phyOn = !(collapse & 8) && !phyGdscDead;
    bit(0x16b004, on || (gdscStays && (*cell(0x16b004) >> 31))); bit(0x16c000, phyOn);
    const uint64_t cb[10] = {0x16b020, 0x16b02c, 0x16b038, 0x16b03c, 0x16b048, 0x16b01c, 0x110030, 0x11003c, 0x11004c, 0x16b054};
    const bool vote[10] = {(v8 & 1) != 0, (v8 & 2) != 0, (v8 & 4) != 0, (v8 & 8) != 0, (v8 & 0x10) && phyRuns(), (v8 & 0x20) != 0, (v8 & 0x40) != 0, (v0 & 0x1000) != 0, (v0 & 0x80000) != 0, (v0 & 0x400000) != 0};
    for (unsigned i = 0; i < 10; ++i) bit(cb[i], !(vote[i] && on && phyOn) || ((deadBranches >> i) & 1));
    if (!rcgStuck) {*cell(0x16b074) &= ~1u; *cell(0x16b058) &= ~1u;}
    if (*cell(0x16b000) & 1) blockReset();
    if (*cell(0x16c01c) & 1) phyReset();
    *cell(0x1c06214) = phyRuns() ? 0x10 : 0x40;
    ltssmUs = !(*cell(0x1c001b0) & 0x100) ? 0 : ltssmUs ? ltssmUs : nowUs;
}
bool pcieAlive() {return (*cell(0x16b004) & *cell(0x16c000) & 0x80000000u) && !(*cell(0x16b020) >> 31) && !(*cell(0x16b038) >> 31) && !(*cell(0x16b000) & 1);}
void upReset() {
    regions.clear(); live.clear(); stores.clear(); storeUs.clear(); votes.clear(); noMap.clear(); onVote = nullptr; late = nullptr;
    nextVa = 0x100000000000ull; badAccess = 0; appsLock = true; appsHeld = false; rpmhSilent = requests = 0; rscBusy = sticky = false; aopFloor = 852;
    for (unsigned i = 0; i < THOR_WD_WORDS; ++i) native_thor_wd[i] = 0;
    region(kRsc, 0x10000);
    *cell(kRsc) = 0x30000;                   // T12: drv=30000
    spi = Spi(); msiDirt = ackDead = false; peeks = 0;
    // W1: v8=443c0200, with ThorBtm's bits 443c2380; v0=e0257f; gdsc=22f801; every branch off. The rest is assumed.
    regStores = dropStore = 0; gdscStays = gdscDead = phyGdscDead = rcgStuck = parfOnes = false; deadBranches = 0; btmRuns = true;
    for (uint64_t p : {0x152000ull, 0x16b000ull, 0x16c000ull, 0x110000ull, 0x1fd5000ull}) region(p, 0x1000);
    region(0x1c00000, 0x2000);
    *cell(0x152000) = 0xe0257f; *cell(0x152008) = 0x443c2380; *cell(0x152020) = 0xf; *cell(0x16b004) = 0x22f801; *cell(0x16c000) = 0x22f801;
    *cell(0x16b078) = 0x203; *cell(0x16b05c) = 0x101; *cell(0x1fd5100) = 0x30; *cell(0x1c001b0) = 0x40;
    for (unsigned i = 0; i < THOR_BTM_WORDS; ++i) native_thor_btm[i] = 0;
    native_thor_btm[TB_STATE] = 4; native_thor_btm[TB_MODE] = 4;
    // Pins as measured (T13, T20, T29): CTL / IO 80 1/0, 94 1/0, 95 3/1.
    phyDead = linkDead = false; ltssmUs = 0; linkForMs = epLate = 0;
    for (uint64_t p : {0xf150000ull, 0xf15e000ull, 0xf15f000ull, 0x60000000ull, 0x60001000ull, 0x60100000ull}) region(p, 0x1000);
    region(0x1c06000, 0x2000); region(0x1c02000, 0x1000); region(0x60400000, 0x200000);
    wlanSeen = false; railsBackUs = 0; railLagMs = 0;
    noGrant = noFaultRegs = barDead = false; barMask = 0xffe00004; asked.clear(); for (uint32_t &v : smmu) v = 0;
    smmu[0] = 0x2; smmu[2] = 0x400;          // an old global fault of somebody else, the format bit
    {const uint32_t mhi[7][2] = {{0, 0x1000}, {8, 0x1000000}, {0x10, 0}, {0x28, 0x100}, {0x2c, 0x200}, {0x38, 0}, {0x48, 0xff04}}; for (const auto &m : mhi) *cell(0x60400000 + m[0]) = m[1];}
    *cell(0x60400128) = 0;
    *cell(0xf150000) = 1; *cell(0xf15e000) = 1; *cell(0xf15f000) = 3; *cell(0xf15f004) = 1;
    blockReset(); phyReset(); endpointReset();
    settle();
    *cell(kTcs + 0x28) = 1;                  // idle
}
uintptr_t upMap(uint64_t phys, uint64_t len, unsigned options) {
    char hex[20]; snprintf(hex, sizeof hex, "%llx", static_cast<unsigned long long>(phys));
    if (noMap == hex) return 0;
    for (const Region &r : regions) if (phys == r.phys && len == r.bytes) {
        const uintptr_t va = nextVa; nextVa += 0x1000000;
        live[va] = {phys, !(options & kIOMapReadOnly)};
        return va;
    }
    ++badAccess;                             // a window the model does not have
    return 0;
}
void upUnmap(uintptr_t va) {live.erase(va);}   // a later access counts as bad
void rail(unsigned ppid, bool on, unsigned mv);
void sharedRails(bool high) {rail(0x4a4, true, 964); rail(0x6a4, true, high ? 1330 : 1256); rail(0x6aa, true, high ? 1880 : 1856);}
// The endpoint signals vectors: a memory write the root port takes only with the link up, the master bits on, the address set.
void message(uint32_t vectors) {
    if (linkUp() && (reg(0x60100004) & 4) && (reg(0x60000004) & 4) && reg(0x60000820) == 0x10000000 && !reg(0x60000824)) *cell(0x60000830) |= vectors & reg(0x60000828);
}
bool line() {return pcieAlive() && (reg(0x60000830) & reg(0x60000828) & ~reg(0x6000082c));}
void dispatch() {
    for (unsigned n = 0; spi.handler && !spi.masked && !spi.in && line() && n < 100; ++n) {spi.in = true; ++spi.calls; spi.handler(spi.ctx); spi.in = false;}
}
void upLate() {
    dispatch();
    if (railsBackUs && nowUs >= railsBackUs) {railsBackUs = 0; sharedRails(false);}
    if (btmRuns && native_thor_btm[TB_STATE] == 4) native_thor_btm[TB_FRAMES] = static_cast<uint32_t>(nowUs / 8000);
    if (late) late();
}
void rail(unsigned ppid, bool on, unsigned mv) {
    regs[ppid][0x46] = on ? 0x80 : 0; regs[ppid][8] = on ? 0x8f : 3;
    regs[ppid][0x40] = static_cast<uint8_t>(mv); regs[ppid][0x41] = static_cast<uint8_t>(mv >> 8);
}
// What the AOP does with a request for S5G or S2G. The set point moves with the voltage vote, on or off.
void aop(uint32_t address, uint32_t data) {
    votes[address] = data;
    for (const auto &s : {std::make_pair(0x44000u, 0x6a7u), std::make_pair(0x40400u, 0x69eu)}) {
        if ((address & ~0xffu) != s.first) continue;
        const unsigned set = regs[s.second][0x40] | regs[s.second][0x41] << 8;
        unsigned mv = votes.count(s.first) ? votes[s.first] : set;
        if (mv < aopFloor) mv = aopFloor;
        if (wlanSeen && address == 0x44004 && !data) mv = 500;      // W4: S5G off at 500
        rail(s.second, votes.count(s.first + 4) && votes[s.first + 4], mv);
    }
    if (onVote) onVote(address, data);
}
void sideEffects(uint64_t phys, uint32_t value);
void poke(uintptr_t va, uint32_t value) {
    auto it = live.upper_bound(va);
    if (it == live.begin()) {++badAccess; return;}
    --it;
    const uint64_t phys = it->second.phys + (va - it->first);
    uint32_t *c = cell(phys);
    if (!it->second.rw || !c) {++badAccess; return;}
    stores.push_back({phys, value}); storeUs.push_back(nowUs);
    if (phys >= kRsc && phys < kRsc + 0x10000) {
        if (!appsHeld) ++badAccess;
        *c = value;
        if (phys == kRsc + 0xd08) {*cell(kRsc + 0xd04) &= ~value; *c = 0;}
        if (phys == kTcs + 0x24 && !value && !sticky) *cell(kTcs + 0x40) = 0;
        if (phys == kTcs + 0x24 && value == 0x1010000) {
            ++requests;
            if (requests == rpmhSilent) return;
            *cell(kTcs + 0x40) = 0x10100; *cell(kRsc + 0xd04) |= 4;
            aop(reg(kTcs + 0x38), reg(kTcs + 0x3c));
        }
        return;
    }
    if (phys == 0x60000830) {if (!ackDead) *c &= ~value;}                 // write 1 to clear; not one of the steps' stores
    else if (++regStores != dropStore) {*c = value; sideEffects(phys, value);}
    if (behindGdsc(phys) && !pcieAlive()) ++badAccess;
    if (phys >= 0x60000000 && !phyRuns()) ++badAccess;
    if (phys >= 0x60100000 && !linkUp()) ++badAccess;
    if (phys >= 0x60400000) ++badAccess;     // level 5 only reads the BAR
}
bool behindGdsc(uint64_t phys);
void onRead(uint64_t phys);
uint32_t peek(uintptr_t va) {
    ++peeks;
    if (va >= reinterpret_cast<uintptr_t>(db) && va < reinterpret_cast<uintptr_t>(db) + sizeof db) return *reinterpret_cast<const uint32_t *>(va);
    auto it = live.upper_bound(va);
    if (it == live.begin()) {++badAccess; return ~0u;}
    --it;
    const uint64_t phys = it->second.phys + (va - it->first);
    onRead(phys);
    if (phys == kTcs + 0x28 && rscBusy) return 0;
    if (behindGdsc(phys) && !pcieAlive()) {++badAccess; return ~0u;}
    if (phys >= 0x1c00000 && phys < 0x1c02000 && parfOnes) return ~0u;
    if (phys >= 0x60000000 && !phyRuns()) {++badAccess; return ~0u;}
    if (phys == 0x60000728) return linkUp() ? 0x11 : 0x3;
    if (phys == 0x6000072c) return linkUp() ? 0x10 : 0;
    if (phys >= 0x60400000) {
        const uint32_t want[9] = {0, 0x80000000, 0x60300000, 0, 0x63ffffff, 0x60300000, 0, 0, 0};
        if (!linkUp() || reg(0x60100010) != 0x60400004 || reg(0x60100014)) {++badAccess; return ~0u;}
        for (unsigned i = 0; i < 9; ++i) if (reg(0x60001200 + 4 * i) != want[i]) return ~0u;
        return barDead || !(reg(0x60100004) & 2) || !(reg(0x60000004) & 2) || reg(0x60000020) != 0x63f06030 ? ~0u : reg(phys);
    }
    if (phys >= 0x60100000) {
        if (!linkUp()) {++badAccess; return ~0u;}
        const uint32_t want[9] = {4, 0x80000000, 0x60100000, 0, 0x601fffff, 0x1000000, 0, 0, 0};
        for (unsigned i = 0; i < 9; ++i) if (reg(0x60001000 + 4 * i) != want[i]) return ~0u;
        if (epLate) {--epLate; return 0xffff0001;}
        return reg(phys);
    }
    uint32_t *c = cell(phys);
    if (!c) {++badAccess; return ~0u;}
    return *c;
}
void sideEffects(uint64_t phys, uint32_t value) {
    if (phys < 0x2000000) settle();
    if (phys == 0xf15e004 && !(value & 2)) endpointReset();
    if (phys == 0xf150004 && (value & 2)) {wlanSeen = true; sharedRails(true); rail(0x69e, true, 930); rail(0x6a7, true, 830);}
    if (phys == 0xf150004 && !(value & 2) && wlanSeen) {if (railLagMs) railsBackUs = nowUs + 1000ull * railLagMs; else sharedRails(false);}
    if (phys == 0x60000004 && (value & 4) && msiDirt) {*cell(0x60000820) = 0x1234; *cell(0x60000824) = 1; *cell(0x6000082c) = 0xffffffff; *cell(0x60000828) = 0x80000000;}
    if (phys == 0x60100010) *cell(phys) = (value & barMask & ~0xfu) | (barMask & 0xf);
    if (phys == 0x60100004) *cell(phys) = 0x100000 | (value & 7);
}
bool behindGdsc(uint64_t phys) {return (phys >= 0x1c00000 && phys < 0x1c08000) || phys >= 0x60000000;}
void onRead(uint64_t) {}
}  // namespace host
extern "C" bool sm8550_apps_smmu_lock(void) {if (!host::appsLock) return false; if (host::appsHeld) ++host::badAccess; host::appsHeld = true; return true;}
extern "C" void sm8550_apps_smmu_unlock(void) {if (!host::appsHeld) ++host::badAccess; host::appsHeld = false;}

// NativeUfs.cpp (ShengUfs 0020), on the model. The values are written out here, not taken from ThorWifiStream.h.
extern "C" int native_ufs_thor_wifi_grant(uint32_t step, uint32_t root, uint32_t endpoint, uint32_t debug0) {
    host::asked = {step, root, endpoint, debug0};
    return !host::noGrant && step == 17 && root == 0x011317cb && endpoint == 0x110717cb && (debug0 & 0x3f) == 0x11;
}
extern "C" int native_ufs_extra_fault(uint32_t *out) {if (host::noFaultRegs) return 0; for (unsigned i = 0; i < 10; ++i) out[i] = host::smmu[i]; return 1;}
// Sm8550Gcc.c, on the model.
extern "C" bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set) {
    const uintptr_t va = reinterpret_cast<uintptr_t>(reg);
    host::poke(va, (host::peek(va) & ~clear) | set);
    const uint32_t v = host::peek(va);
    return (v & set) == set && !(v & (clear & ~set));
}

// ---- Level 2, expected stores: one request is twelve stores, all in TCS 2 (0x17a21240) but the interrupt clear (0x17a20d08). ----
static void request(Stores &s, uint32_t address, uint32_t data) {
    const Stores one = {{0x17a21264, 0}, {0x17a20d08, 4}, {0x17a21274, 0x10108}, {0x17a21278, address}, {0x17a2127c, data}, {0x17a21260, 1},
                        {0x17a2126c, 1}, {0x17a21264, 0x10000}, {0x17a21264, 0x1010000}, {0x17a20d08, 4}, {0x17a21264, 0}, {0x17a2126c, 0}};
    s.insert(s.end(), one.begin(), one.end());
}
// unit 0x81650 = 530000, width 16 (W1): 2000000 kB/s * 16 / 16 * 1000 / 530000 = 3773.6 -> 3774 = 0xebe, as gts9u sent (sn7=80040ebe).
static const uint32_t kSn7 = 0x60000000u | 0xebeu << 14 | 0xebeu;
static const std::vector<std::pair<uint32_t, uint32_t>> kUpVotes = {{0x40b08, 7}, {0x40b00, 1800}, {0x40b04, 1}, {0x44008, 7}, {0x44000, 500}, {0x44004, 1},
                                                                    {0x40408, 7}, {0x40400, 800}, {0x40404, 1}, {0x5002c, kSn7}};
static Stores expectVotes(unsigned up, bool s2gOff, bool s5gOff) {
    Stores s;
    for (unsigned i = 0; i < up; ++i) request(s, kUpVotes[i].first, kUpVotes[i].second);
    if (s2gOff) request(s, 0x40404, 0);
    if (s5gOff) request(s, 0x44004, 0);
    return s;
}
static void start(unsigned wcn) {host::reset(); host::args["thor-wcn"] = wcn; if (wcn == 4 || wcn == 5) host::args["wifi"] = 2; if (wcn == 6) host::args["wifi"] = 5; *host::cell(0x60100000) = 0x110717cb;
    *host::cell(0x60100034) = 0x40; *host::cell(0x60100040) = 0xc8035001; *host::cell(0x60100050) = 0x010a7005; *host::cell(0x60100070) = 0x0002b010; *host::cell(0x601000b0) = 0x11;}
static const volatile uint32_t *go() {thor_wcn_probe(); return native_thor_wcn;}
// After every run: the locks free, nothing outside the windows, no command but approved reads, S4E / S4G / S6G never addressed, L15B never
// voted off.
static void upClean(const char *what) {
    CHECK(host::args.count("w32k") || (host::spmiWrites.empty() && !host::chnMaps));           // no PMIC write channel without the argument
    CHECK(!host::badAccess && !host::appsHeld && host::reads == approved() && host::live.empty());
    for (const auto &v : host::votes) {
        const uint32_t base = v.first == 0x5002c ? v.first : v.first & ~0xffu;
        CHECK(base == 0x44000 || base == 0x40400 || base == 0x40b00 || base == 0x5002c);
    }
    CHECK(!host::votes.count(0x40b04) || host::votes[0x40b04] == 1);
    CHECK(!host::votes.count(0x44004) || host::votes[0x44004] == 0);
    CHECK(!host::votes.count(0x40404) || host::votes[0x40404] == 0);
    if (failures) printf("  after: %s\n", what);
    clean();
}
static void refusedStart(const char *what, unsigned why) {
    const volatile uint32_t *w = go();
    CHECK(w[TW_STATE] == 2 && static_cast<int>(w[TWU_STATE]) == -1 && w[TWU_WHY] == why && host::stores.empty() && host::live.empty() && host::votes.empty());
    CHECK(!host::badAccess);
    if (failures) printf("  after: %s\n", what);
    clean();
}

// ---- T73: thor-wd=2 ----
// Round T72L1's command line (the page as logged, the nonce was not logged) and ThorWatchdog.cpp's words of its row S.
#define T72L1 "thor-bdisp=9 thor-wd=2 thor-wcn=6 wifi=5 log-wifi=1 wips=0 w32k=1 wifi-aj=2 thor-wdl=2:00000000c38fc000:1a2b3c4d"
static void beat(uint32_t st, uint32_t bad, uint32_t seen) {
    host::cmdline = T72L1; native_thor_wd[TW_REQ] = 2; native_thor_wd[TW_LOADER] = 2; native_thor_wd[TW_WHY] = 1;
    native_thor_wd[TW_ST] = st; native_thor_wd[TW_BAD] = bad; native_thor_wd[TW_SEEN] = seen; native_thor_wd[TW_HB] = seen + 1u;
}
static void test_reset() {
    // The rule over every combination, against the text of the task written out again.
    for (unsigned req = 0; req < 4; ++req) for (unsigned why = 0; why < 5; ++why) for (unsigned loader = 0; loader < 4; ++loader)
        for (int st = -2; st < 5; ++st) for (unsigned bad : {0u, 1u, 16u, 128u}) for (unsigned seen : {0u, 1u, 152u, ~0u}) {
            const bool plain = req == 1 && loader == 1 && (why == 0 || why == 1), hb = req == 2 && loader == 2 && why == 1 && !bad;
            const int want = plain ? 1 : hb && st == 2 && seen ? 1 : hb && (st == 1 || (st == 2 && !seen)) ? -1 : 0;
            CHECK(thor_wcn_timed(req, why, loader, static_cast<uint32_t>(st), bad, seen) == want);
        }
    const volatile uint32_t *w;
    start(2); w = go(); const uint32_t plainT0 = w[TWU_T0]; clean();
    start(2); beat(2, 0, 11); w = go(); CHECK(w[TWU_STATE] == 2 && !w[TWU_WHY] && w[TWU_T0] == plainT0); upClean("T72L1, level 2");   // no wait
    start(3); beat(2, 0, 11); w = go(); CHECK(w[TWU_STATE] == 2); upClean("T72L1, level 3");
    start(4); beat(2, 0, 11); w = go(); CHECK(w[TWU_STATE] == 2); upClean("T72L1, level 4");
    start(5); beat(2, 0, 11); w = go(); CHECK(w[TWU_STATE] == 2 && w[TWU_OK] == 0x3c); upClean("T72L1, level 5");
    // Refused at once: page refused, no thread, stopped after a panic, probe not run, words that contradict each other.
    const struct {int st; uint32_t bad, seen;} no[] = {{-1, 128, 0}, {-1, 16, 0}, {-2, 0, 0}, {3, 0, 11}, {0, 0, 0}, {0, 0, 11}, {2, 1, 11}, {4, 0, 11}, {-1, 0, 11}, {1, 8, 0}};
    for (const auto &n : no) {
        start(2); beat(static_cast<uint32_t>(n.st), n.bad, n.seen); w = go(); CHECK(host::nowUs < (plainT0 + 1000ull) * 1000ull);
        CHECK(static_cast<int>(w[TWU_STATE]) == -1 && w[TWU_WHY] == 6 && w[TWU_RUN] == 2 && host::stores.empty() && host::votes.empty()); clean();
    }
    for (unsigned lvl = 3; lvl <= 5; ++lvl) {start(lvl); beat(static_cast<uint32_t>(-1), 128, 0); refusedStart("page refused", 6);}
    // Not yet: waited for, at most 20 s.
    for (uint32_t st : {1u, 2u}) {
        start(2); beat(st, 0, 0); w = go(); CHECK(host::nowUs >= (plainT0 + 20000ull) * 1000ull && host::nowUs < (plainT0 + 21500ull) * 1000ull);
        CHECK(static_cast<int>(w[TWU_STATE]) == -1 && w[TWU_WHY] == 6 && host::stores.empty()); clean();
        start(2); beat(st, 0, 0); host::late = [plainT0] {if (host::nowUs >= (plainT0 + 13000ull) * 1000ull) {native_thor_wd[TW_ST] = 2; native_thor_wd[TW_SEEN] = 1;}};
        w = go(); CHECK(w[TWU_STATE] == 2 && w[TWU_T0] >= plainT0 + 12900 && w[TWU_T0] < plainT0 + 14500); upClean("late heartbeat");
        start(2); beat(st, 0, 0); host::late = [plainT0] {if (host::nowUs >= (plainT0 + 5000ull) * 1000ull) {native_thor_wd[TW_BAD] = 16; native_thor_wd[TW_ST] = static_cast<uint32_t>(-1);}};
        w = go(); CHECK(static_cast<int>(w[TWU_STATE]) == -1 && w[TWU_WHY] == 6 && host::nowUs < (plainT0 + 6500ull) * 1000ull && host::stores.empty()); clean();
    }
    // The command line decides first: running heartbeat words do not help a bad one, and there is no wait.
#define HB "thor-wdl=2:00000000c38fc000:1a2b3c4d"
    for (const char *line : {"thor-wd=2", HB, "thor-wd=1 " HB, "thor-wd=0 " HB, "thor-wd=3 " HB, "thor-wd " HB, "thor-wd=2 thor-wd=2 " HB, "thor-wd=2 thor-wd=1 " HB, "thor-wd=2 " HB " " HB,
                             "thor-wd=2 " HB " thor-wdl=0", "thor-wd=2 thor-wdl=0", "thor-wd=2 thor-wdl", "thor-wd=2 thor-wdl=2:00000000c38fc000", "thor-wd=2 thor-wdl=2:00000000c38fc000:1a2b3c4",
                             "thor-wd=2 thor-wdl=2:00000000C38FC000:1a2b3c4d", "thor-wd=2 thor-wdl=1:00000000c38fc000:1a2b3c4d", "thor-wd=0 thor-wdl=0", "thor-wd=0", "thor-wd=7"}) {
        const bool alone = !strcmp(line, HB) || !strcmp(line, "thor-wd=1 " HB);      // ThorWd.h: the report is not looked at, the 75-beat limit is assumed
        start(2); beat(2, 0, 11); host::cmdline = line;
        if (alone) {w = go(); CHECK(w[TWU_STATE] == 2); upClean(line);} else {refusedStart(line, 2); CHECK(host::nowUs < (plainT0 + 1000ull) * 1000ull);}
    }
#undef HB
    // thor-wd absent or 1: the words are not looked at.
    for (const char *line : {"", "thor-wd=1"}) {start(2); beat(static_cast<uint32_t>(-1), 128, 0); host::cmdline = line; w = go(); CHECK(w[TWU_STATE] == 2 && w[TWU_T0] == plainT0); upClean(line);}
    printf("reset: thor-wd=2 with a seen heartbeat runs, without one why=6 after at most 20 s\n");
}

static void test_level2() {
    start(2);
    uint64_t s5gOn = 0, s2gOn = 0, s5gOff = 0;
    bool wrongVoltage = false;
    host::onVote = [&](uint32_t a, uint32_t d) {
        if (a == 0x44004 && d) {s5gOn = host::nowUs; wrongVoltage |= host::votes[0x44000] != 500;}
        if (a == 0x40404 && d) {s2gOn = host::nowUs; wrongVoltage |= host::votes[0x40400] != 800;}
        if (a == 0x44004 && !d) s5gOff = host::nowUs;
    };
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 2 && w[TWU_RUN] == 2 && w[TWU_OK] == 4 && !w[TWU_FAIL] && !w[TWU_FL] && !w[TWU_REF]);
    CHECK(host::stores == expectVotes(10, true, true) && w[TWU_STORES] == 144 && host::requests == 12);
    CHECK(!wrongVoltage && s5gOn && s2gOn >= s5gOn && s5gOff - s2gOn >= 5000000 && s5gOff - s2gOn < 6000000);
    CHECK(host::commands == 74 + 4 * 60);                       // level 1, then four readings of the five SMPS, each byte read twice
    CHECK(w[TWU_RAIL + 3] == (3u << 24 | 852) && w[TWU_RAIL + 5 + 3] == (0x8f800000u | 852) && w[TWU_RAIL + 10 + 4] == (0x8f800000u | 852));
    CHECK(w[TWU_RAIL + 15 + 3] == (3u << 24 | 852) && w[TWU_RAIL + 15 + 4] == (3u << 24 | 852) && w[TWU_RAIL + 15 + 1] == (0x8f800000u | 1256));
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        CHECK(rows.size() == 9 && rows[1] == "[thor wcn] R S5G a=44000 req=3 ack=3 ms=0.0 off=f000 want=500" &&
              rows[4] == "[thor wcn] R SN7 a=5002c req=1 ack=1 ms=0.0 off=0 want=3774" && rows[3] == "[thor wcn] R L15B a=40b00 req=3 ack=3 ms=0.0 off=0 want=1800" &&
              rows[7] == "[thor wcn] Q h S4E=8f/80/964 S4G=8f/80/1256 S6G=8f/80/1856 S2G=8f/80/852 S5G=8f/80/852 same=1 lim=1" &&
              rows[8] == "[thor wcn] Q u S4E=8f/80/964 S4G=8f/80/1256 S6G=8f/80/1856 S2G=3/0/852 S5G=3/0/852 same=1 lim=1");
        for (const std::string &r : rows) {CHECK(r.size() < 239); if (failures) printf("    %s\n", r.c_str());}
    }
    upClean("level 2");

    // Another client asks for more on S5G: accepted and logged. More than the DT maximum: not.
    start(2); host::aopFloor = 700; w = go(); CHECK(w[TWU_STATE] == 2 && !(w[TWU_FL] & THOR_WCN_UF_EXACT) && (w[TWU_RAIL + 14] & 0xffff) == 700); upClean("floor 700");
    start(2); host::aopFloor = 0; w = go(); CHECK(w[TWU_STATE] == 2 && w[TWU_FL] == THOR_WCN_UF_EXACT && (w[TWU_RAIL + 14] & 0xffff) == 500); upClean("exact");
    start(2); host::aopFloor = 1008; w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_RAIL) && host::stores == expectVotes(10, true, true)); upClean("floor 1008");
    // The other voltage sets, and a set that does not exist.
    for (unsigned set = 1; set < 3; ++set) {
        start(2); host::args["thor-wcn-mv"] = set; w = go();
        CHECK(w[TWU_STATE] == 2 && host::votes[0x44000] == (set == 1 ? 852 : 1000) && host::votes[0x40400] == (set == 1 ? 852 : 980)); upClean("set");
    }
    start(2); host::args["thor-wcn-mv"] = 3; refusedStart("set 3", 3);

    // Not started: level 1 failed in this boot, or no reset by the loader's core is armed (thor-wd=2: test_reset).
    for (const char *line : {"thor-wd=0 thor-wdl=0", "thor-wd=0", "thor-wd=2", "thor-wd=7", "thor-wd", "thor-wd=1 thor-wd=1", "thor-wd=1 thor-wd=0"}) {
        start(2); host::cmdline = line; refusedStart(line, 2);
    }
    for (const char *line : {"", "-v wifi=1", "thor-wd=1", "x thor-wd=1 y"}) {start(2); host::cmdline = line; w = go(); CHECK(w[TWU_STATE] == 2); upClean(line);}
    start(2); host::rail(0x6a4, false, 1256); refusedStart("S4G off", 1);
    start(2); host::rail(0x4a4, true, 900); refusedStart("S4E low", 1);
    start(2); host::regs[0x0ba][4] = 0; {const volatile uint32_t *q = go(); CHECK(static_cast<int>(q[TWU_STATE]) == -1 && q[TWU_WHY] == 1 && host::stores.empty()); clean();}
    start(2); host::dbEntry(3, "SNx", 1, 0, 0); refusedStart("no SN7", 1);
    start(2); host::regs[0x0ba][0x46] = 0; w = go(); CHECK(w[TWU_STATE] == 2); upClean("gpio3 off does not matter");
    start(1); w = go(); CHECK(w[TWU_STATE] == 0 && host::stores.empty()); clean();
    // An address that is not the one W1 read, for each name.
    const char *names[4] = {"smpg5", "smpg2", "ldob15", "SN7"};
    for (unsigned r = 0; r < 4; ++r) {
        start(2); host::dbEntry(r, names[r], r == 3 ? 0x50030 : 0x40200, r == 3 ? 8 : 0, 0); w = go();
        CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_ADDR) && w[TWU_AT] == r && host::stores.empty()); upClean("foreign address");
    }
    start(2); host::dbEntry(3, "SN7", 0x5002c, 0, 0); w = go(); CHECK(w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_AUX) && host::stores.empty()); upClean("no aux data");

    // Every request unanswered in turn: the undo sends off votes for exactly the enables that went out. An unanswered undo vote does not
    // stop the next one.
    for (unsigned n = 1; n <= 12; ++n) {
        start(2); host::rpmhSilent = n; w = go();
        CHECK(w[TWU_STATE] == 3 && host::stores == expectVotes(n < 10 ? n : 10, n >= 9, n >= 6));
        CHECK(n > 10 ? (w[TWU_FL] & THOR_WCN_UF_UNDO) != 0 : w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_ACK) && w[TWU_AT] == n - 1);
        CHECK(!host::badAccess && !host::appsHeld && host::votes.count(0x40b04) == (n > 3)); clean();
    }
    // The completed bit of an older command, never clear: not an answer.
    start(2); host::sticky = true; *host::cell(host::kTcs + 0x40) = 0x10100; host::rpmhSilent = 1; w = go();
    CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_ACK) && !w[TWU_AT] && (w[TWU_REQ] & THOR_WCN_RQ_STALE) && host::stores == expectVotes(1, false, false)); upClean("stale bit");
    start(2); host::appsLock = false; w = go(); CHECK(w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_NOLOCK) && host::stores.empty()); upClean("no lock");
    start(2); host::rscBusy = true; w = go(); CHECK(w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_BUSY) && host::stores.empty()); upClean("TCS busy");
    start(2); host::noMap = "17a20000"; w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_MAP) && host::stores.empty()); upClean("no RSC window");

    // A shared supply moves when S5G comes on, during the hold, or only with the undo; a private one does not come on, drops, or stays on.
    for (unsigned ppid : {0x4a4u, 0x6a4u, 0x6aau}) {
        const unsigned mv = ppid == 0x4a4 ? 964 : ppid == 0x6a4 ? 1256 : 1856;
        start(2); host::onVote = [=](uint32_t a, uint32_t d) {if (a == 0x44004 && d) host::rail(ppid, true, mv - 4);};
        w = go(); CHECK(w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_SHARED) && w[TWU_AT] == 1 && host::stores == expectVotes(10, true, true)); upClean("shared moved");
        start(2); host::onVote = [=](uint32_t a, uint32_t) {if (a == 0x5002c) {const uint64_t t = host::nowUs + 2000000; host::late = [=] {if (host::nowUs > t) host::rail(ppid, false, mv);};}};
        w = go(); CHECK(w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_SHARED) && w[TWU_AT] == 2 && host::stores == expectVotes(10, true, true)); upClean("shared dropped");
        start(2); host::onVote = [=](uint32_t a, uint32_t d) {if (a == 0x44004 && !d) host::rail(ppid, true, mv + 4);};
        w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_SHARED) && w[TWU_AT] == 3 && (w[TWU_FL] & THOR_WCN_UF_SHARED)); upClean("shared after undo");
    }
    for (unsigned ppid : {0x69eu, 0x6a7u}) {
        const uint32_t base = ppid == 0x69e ? 0x40400 : 0x44000;
        start(2); host::onVote = [=](uint32_t, uint32_t) {host::rail(ppid, false, 852);};
        w = go(); CHECK(w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_RAIL) && w[TWU_AT] == 1 && host::stores == expectVotes(10, true, true)); upClean("not on");
        start(2); host::onVote = [=](uint32_t, uint32_t) {if (host::votes.count(base + 4) && host::votes[base + 4]) host::rail(ppid, true, ppid == 0x69e ? 796 : 496);};
        w = go(); CHECK(w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_RAIL) && w[TWU_AT] == 1); upClean("below the vote");
        start(2); host::onVote = [=](uint32_t a, uint32_t) {if (a == 0x5002c) {const uint64_t t = host::nowUs + 2000000; host::late = [=] {if (host::nowUs > t) host::rail(ppid, false, 800);};}};
        w = go(); CHECK(w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_RAIL) && w[TWU_AT] == 2 && host::stores == expectVotes(10, true, true)); upClean("dropped in the hold");
        start(2); host::onVote = [=](uint32_t a, uint32_t d) {if (!d && (a & 0xff) == 4) host::rail(ppid, true, 800);};
        w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_RAIL) && w[TWU_AT] == 3 && (w[TWU_FL] & THOR_WCN_UF_UNDO)); upClean("stays on");
    }
    printf("level 2: 12 requests (144 stores) as listed, every request, reading and precondition failed in turn, undo checked\n");
}

// The guards on their own: no request but the listed ones for any resource, offset and value near them; no list entry out of order.
static void test_guard2() {
    thor_wcn_up u = {};
    uint32_t words[TW_WORDS] = {}; u.w = words; u.level = 2; u.addrs = true; u.bcm = kSn7;
    const uint32_t a[4] = {0x44000, 0x40400, 0x40b00, 0x5002c};
    memcpy(u.addr, a, sizeof a);
    std::set<std::pair<uint32_t, uint32_t>> ok;
    std::vector<uint32_t> addresses, values = {0, 1, 2, 3, 6, 7, 8, 0xffffffffu, kSn7, kSn7 & ~(1u << 30), kSn7 - 1};
    for (uint32_t v = 490; v < 2100; ++v) values.push_back(v);
    for (uint32_t p = 0x30000; p < 0x60000; p += 4) addresses.push_back(p);
    for (uint32_t p : addresses) for (uint32_t v : values) if (thor_wcn_request_ok(u.addr, u.bcm, p, v)) ok.insert({p, v});
    std::set<std::pair<uint32_t, uint32_t>> want = {{0x44008, 7}, {0x44004, 0}, {0x44004, 1}, {0x40408, 7}, {0x40404, 0}, {0x40404, 1}, {0x40b08, 7}, {0x40b04, 1}, {0x40b00, 1800}, {0x5002c, kSn7}};
    for (uint32_t v = 500; v <= 1004; ++v) want.insert({0x44000, v});
    for (uint32_t v = 800; v <= 1000; ++v) want.insert({0x40400, v});
    CHECK(ok == want);
    for (unsigned first = 1; first < 12; ++first) {thor_wcn_up q = u; const thor_wcn_vote &v = thor_wcn_votes[first]; CHECK(!thor_wcn_vote_take(&q, first, a[v.res] + v.off, thor_wcn_vote_data(first, 0, kSn7)));}
    {thor_wcn_up q = u; q.next = 10; q.sent = 1u << 8 | 1u << 5; CHECK(!thor_wcn_vote_take(&q, 11, 0x44004, 0) && thor_wcn_vote_take(&q, 10, 0x40404, 0) && !thor_wcn_vote_take(&q, 10, 0x40404, 0) && thor_wcn_vote_take(&q, 11, 0x44004, 0));}
    {thor_wcn_up q = u; q.level = 1; CHECK(!thor_wcn_vote_take(&q, 0, 0x40b08, 7)); q.level = 2; q.addrs = false; CHECK(!thor_wcn_vote_take(&q, 0, 0x40b08, 7));}
    // RSC stores: exactly eleven (offset, value) pairs for one open request.
    const QcomRscLayout l = qcom_rsc_layout(0x30000);
    Stores got, one; request(one, 0x44000, 500);
    for (uint32_t off = 0; off < 0x10000; ++off) for (uint32_t v : {0u, 1u, 2u, 4u, 0x10108u, 0x10000u, 0x1000000u, 0x1010000u, 0x44000u, 500u, 0x44004u, 0xffffffffu})
        if (thor_wcn_rsc_store_ok(&l, off, v, 0x44000, 500)) got.push_back({0x17a20000 + off, v});
    std::set<std::pair<uint64_t, uint32_t>> g(got.begin(), got.end()), o(one.begin(), one.end());
    CHECK(g == o);
    // Nothing is stored without an open request, without the window, or by a level below the window's.
    u.win[THOR_WCN_W_RSC].va = 1; u.layout = l; u.reqAddr = 0x44000; u.reqData = 500;
    CHECK(!thor_wcn_up_guard(&u, THOR_WCN_W_RSC, 0xd08, 4)); u.open = true; CHECK(thor_wcn_up_guard(&u, THOR_WCN_W_RSC, 0xd08, 4));
    CHECK(!thor_wcn_up_guard(&u, THOR_WCN_W_RSC, 0xd09, 4) && !thor_wcn_up_guard(&u, THOR_WCN_NWIN, 0xd08, 4)); u.level = 1; CHECK(!thor_wcn_up_guard(&u, THOR_WCN_W_RSC, 0xd08, 4));
    u.level = 2; u.reqAddr = 0x40b04; u.reqData = 0; CHECK(!thor_wcn_up_guard(&u, THOR_WCN_W_RSC, 0xd08, 4));
    u.win[THOR_WCN_W_DB].va = 1; u.reqData = 1; CHECK(!thor_wcn_up_guard(&u, THOR_WCN_W_DB, 0xd08, 4));
    // The store function itself: a refused store does not reach the register, an admitted one does.
    host::reset(); host::appsHeld = true; u.win[THOR_WCN_W_RSC].va = host::upMap(0x17a20000, 0x10000, kIOMapAnywhere | kIOMapInhibitCache); u.open = false;
    CHECK(!thor_wcn_up_store(&u, THOR_WCN_W_RSC, 0xd08, 4)); u.open = true; CHECK(!thor_wcn_up_store(&u, THOR_WCN_W_RSC, 0xd08, 8) && host::stores.empty());
    CHECK(thor_wcn_up_store(&u, THOR_WCN_W_RSC, 0xd08, 4) && host::stores == Stores({{0x17a20d08, 4}}) && !host::badAccess); host::reset();
    CHECK(thor_wcn_up_run(words, 1, 0) == 0 && thor_wcn_up_run(words, THOR_WCN_BUILT + 1, 0) == 0 && thor_wcn_up_run(words, 2, 3) == 0 && !words[TWU_STATE]);
    printf("guard 2: %zu admitted requests, no off vote for L15B, 9 store pairs per request\n", ok.size());
}

// ---- Level 3, expected register stores, from W1's words ----
static const Stores kUp3 = {{0x152020, 6}, {0x16b078, 0}, {0x16b074, 1}, {0x16b05c, 0x605}, {0x16b058, 1}, {0x16b070, 2}, {0x152008, 0x443c23ff},
                            {0x152000, 0xe8357f}, {0x1fd5100, 0x31}, {0x16b000, 1}, {0x16b000, 0}, {0x16c01c, 1}, {0x16c01c, 0}};
struct Down {uint64_t phys; uint32_t value; unsigned need;};   // need: goes out when at least this many up stores went out
static const std::vector<Down> kDown3 = {{0x16c01c, 0, 12}, {0x16b000, 0, 10}, {0x1fd5100, 0x30, 9}, {0x152000, 0xe0257f, 8}, {0x152008, 0x443c2380, 7}, {0x16b070, 0, 6},
                                         {0x16b05c, 0x101, 4}, {0x16b058, 1, 4}, {0x16b078, 0x203, 2}, {0x16b074, 1, 2}, {0x152020, 0xf, 1}};
static Stores expect3(unsigned up) {
    Stores s = expectVotes(10, false, false);
    s.insert(s.end(), kUp3.begin(), kUp3.begin() + up);
    for (const Down &d : kDown3) if (up >= d.need) s.push_back({d.phys, d.value});
    request(s, 0x40404, 0); request(s, 0x44004, 0);
    return s;
}
// The registers as W1 found them.
static bool asFound() {
    return host::reg(0x152000) == 0xe0257f && host::reg(0x152008) == 0x443c2380 && host::reg(0x152020) == 0xf && host::reg(0x16b004) == 0x22f801 && host::reg(0x16c000) == 0x22f801 &&
           host::reg(0xf150000) == 1 && !host::reg(0xf150004) && host::reg(0xf15e000) == 1 && !host::reg(0xf15e004) && host::reg(0xf15f000) == 3 && host::reg(0xf15f004) == 1 &&
           host::reg(0x16b078) == 0x203 && host::reg(0x16b05c) == 0x101 && !host::reg(0x16b070) && host::reg(0x1fd5100) == 0x30 && !host::reg(0x16b000) && !host::reg(0x16c01c);
}
static void failed3(const char *what, unsigned code, unsigned at, unsigned up) {
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 4 && w[TWU_FAIL] == (3u << 8 | code) && w[TWU_AT] == at && host::stores == expect3(up));
    if (failures) printf("  got state %u ok %x fail %x at %u fl %x stores %zu (want %zu)\n", w[TWU_STATE], w[TWU_OK], w[TWU_FAIL], w[TWU_AT], w[TWU_FL], host::stores.size(), expect3(up).size());
    upClean(what);
}
// The first store that differs, after a failure.
static void differ(const Stores &want) {
    if (!failures) return;
    for (size_t i = 0; i < want.size() || i < host::stores.size(); ++i) {
        const auto a = i < host::stores.size() ? host::stores[i] : std::make_pair(uint64_t(0), 0u), b = i < want.size() ? want[i] : std::make_pair(uint64_t(0), 0u);
        if (a != b) {printf("  store %zu: %llx=%x, want %llx=%x\n", i, (unsigned long long)a.first, a.second, (unsigned long long)b.first, b.second); return;}
    }
}
// f once, ms after SN7 was voted for (5.0 s of hold, then level 3).
static void at(unsigned ms, std::function<void()> f) {
    host::onVote = [=](uint32_t a, uint32_t) {
        if (a != 0x5002c) return;
        const uint64_t t = host::nowUs + 1000ull * ms;
        host::late = [=] {if (host::nowUs >= t) {const std::function<void()> once = f; host::late = nullptr; once();}};
    };
}
// STATUS1 differs at every single read: no level fails while bit 7 stays, and the row shows a byte that was read. Bit 7 itself moving, or any
// other register, still ends as unstable (rc 3).
static void test_live_status() {
    for (unsigned level = 1; level < 6u; ++level) {
        start(level); for (unsigned ppid : {0x4a4u, 0x6a4u, 0x6aau, 0x69eu, 0x6a7u}) host::flip[{ppid, 8}] = 0x08;
        const volatile uint32_t *w = go();
        CHECK(w[TW_GO] == 1 && !w[TW_ERR] && !w[TW_VMIS] && (w[TW_REG + THOR_WCN_NREG * THOR_WCN_S4E + 2] & ~8u) == 0x87);
        CHECK(level < 2 ? !w[TWU_STATE] : w[TWU_STATE] == 2 && w[TWU_OK] == (2u << level) - 4u && !w[TWU_FAIL]);
        clean();
    }
    start(2); host::flip[{0x4a4, 8}] = 0x80;
    {const volatile uint32_t *w = go(); CHECK(w[TW_ERR] == (THOR_WCN_S4E << 8 | 3u) && static_cast<int>(w[TWU_STATE]) == -1 && w[TWU_WHY] == 1 && host::stores.empty()); clean();}
    for (unsigned kind = 0; kind < THOR_WCN_PERIPHS; ++kind) for (unsigned i = 0; i < thor_wcn_nread(kind); ++i) {
        const unsigned off = thor_wcn_reg(kind, i);
        CHECK(thor_wcn_agree(kind, off) == (kind && off == 8 ? 0x80u : 0xffu));
        if (kind && off == 8) continue;
        start(2); host::flip[{thor_wcn_ppid(kind), off}] = 0x01;
        const volatile uint32_t *w = go(); CHECK((w[TW_ERR] & 0xff) == 3 && static_cast<int>(w[TWU_STATE]) == -1 && host::stores.empty()); clean();
    }
    printf("live STATUS1: 12 of 12 reads different pass on bit 7; every other register must read the same twice\n");
}
static void test_level3() {
    start(3);
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 2 && w[TWU_RUN] == 3 && w[TWU_OK] == 0xc && !w[TWU_FAIL] && !w[TWU_FL] && !w[TWU_REF]);
    CHECK(host::stores == expect3(13) && w[TWU_STORES] == 144 + 24); differ(expect3(13));
    CHECK(asFound()); CHECK(host::live.empty());
    CHECK(w[TWK_PARF] == 0x40 && !w[TWK_LOST] && w[TWK_FR1] > w[TWK_FR0] + 100);
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        CHECK(rows.size() == 11 && rows[9] == "[thor wcn] K v8=443c2380>443c23ff>443c2380 v0=e0257f>e8357f>e0257f v20=f>6>f gdsc=22f801>8022f801>22f801 phy=22f801>8022f801>22f801 off=3ff>10>3ff" &&
              rows[10].find("[thor wcn] M btm=4/4 fr=") == 0 && rows[10].find(" aux=203 rch=101 mux=0 tcsr=30 us=0 parf=40 lost=0") != std::string::npos);
        for (const std::string &r : rows) CHECK(r.size() < 239);
        if (failures) for (const std::string &r : rows) printf("    %s\n", r.c_str());
    }
    upClean("level 3");
    // GDSCs already on at handoff: they stay on.
    start(3); *host::cell(0x152020) = 6; host::settle(); w = go();
    CHECK(w[TWU_STATE] == 2 && host::reg(0x152020) == 6 && (host::reg(0x16b004) >> 31)); upClean("already on");
    // Level 2 fails: nothing of level 3.
    for (unsigned n = 1; n <= 10; ++n) {start(3); host::rpmhSilent = n; w = go(); CHECK(w[TWU_STATE] == 3 && !w[TWU_OK] && host::stores == expectVotes(n < 10 ? n : 10, n >= 9, n >= 6) && !host::regStores); clean();}
    start(3); host::cmdline = "thor-wd=2"; refusedStart("level 3, thor-wd=2", 2);

    for (unsigned above : {THOR_WCN_BUILT + 1u, 7u, 8u, 0xffffffffu}) {start(above); refusedStart("a level that is not built", 4);}
    start(THOR_WCN_BUILT + 1u); host::cmdline = "thor-wd=2"; refusedStart("not built comes first", 4);

    // ThorBtm: waited for, at most 10 s; not needed when it was never asked for or has stopped.
    start(3); native_thor_btm[TB_STATE] = 2; failed3("btm in setup", THOR_WCN_E_BTM, 0, 0);
    start(3); native_thor_btm[TB_STATE] = 1; native_thor_btm[TB_MODE] = 1; failed3("btm starting", THOR_WCN_E_BTM, 0, 0);
    start(3); native_thor_btm[TB_STATE] = 2; *host::cell(0x152008) = 0x443c0200;
    at(8000, [] {*host::cell(0x152008) |= 0x2180; native_thor_btm[TB_STATE] = 4;}); w = go();
    CHECK(w[TWU_STATE] == 2 && host::stores == expect3(13) && asFound()); upClean("btm late");
    for (const auto &s : {std::make_pair(0, 0u), std::make_pair(2, 1u), std::make_pair(3, 2u), std::make_pair(-32, 4u)}) {
        start(3); native_thor_btm[TB_STATE] = static_cast<uint32_t>(s.first); native_thor_btm[TB_MODE] = s.second; w = go(); CHECK(w[TWU_STATE] == 2); upClean("btm over");
    }
    start(3); at(5000, [] {host::btmRuns = false;}); failed3("touch frames stop", THOR_WCN_E_TOUCH, 0, 13);

    // Every up store does not stick, in turn. The two CMD stores are not read back: there the update bit hangs.
    for (unsigned i = 0; i < 13; ++i) if (i != 2 && i != 4) {start(3); host::dropStore = i + 1; failed3("up store dropped", THOR_WCN_E_BACK, i, i + 1);}
    {start(3); host::rcgStuck = true; w = go(); CHECK(w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_RCG) && w[TWU_AT] == 2 && (w[TWU_FL] & THOR_WCN_UF_UNDO) && host::stores == expect3(5)); upClean("RCG stuck");}
    start(3); host::gdscDead = true; failed3("PCIe GDSC", THOR_WCN_E_GDSC, 0, 1);
    start(3); host::phyGdscDead = true; failed3("PHY GDSC", THOR_WCN_E_GDSC, 0, 1);
    for (unsigned b = 0; b < 10; ++b) if (b != 4) {start(3); host::deadBranches = 1u << b; failed3("branch off", THOR_WCN_E_CLK, 8, 9);}
    const char *pages[] = {"152000", "16b000", "16c000", "110000", "1fd5000"};
    for (unsigned p = 0; p < 5; ++p) {start(3); host::noMap = pages[p]; failed3(pages[p], THOR_WCN_E_MAP, THOR_WCN_W_VOTE + p, 0);}
    start(3); host::noMap = "1c00000"; failed3("no PARF", THOR_WCN_E_MAP, THOR_WCN_W_PARF, 13);
    start(3); host::parfOnes = true; failed3("PARF ones", THOR_WCN_E_PARF, 0, 13);
    // Every undo store does not stick, in turn: the others still go out, and so do the off votes.
    for (unsigned i = 0; i < 11; ++i) {
        start(3); host::dropStore = 14 + i; w = go();
        const bool seen = i >= 2 && i != 7 && i != 9;       // a reset already released and a CMD bit look the same
        CHECK(host::stores == expect3(13) && w[TWU_STATE] == (seen ? 3 : 2) && w[TWU_OK] == 0xc && (!seen || (w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_BACK) && (w[TWU_FL] & THOR_WCN_UF_UNDO))));
        upClean("undo store dropped");
    }
    start(3); host::gdscStays = true; w = go();
    CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_GDSC) && (w[TWU_FL] & THOR_WCN_UF_UNDO) && host::stores == expect3(13)); upClean("GDSC stays on");
    // Somebody else's bit in a shared register disappears, or a new one appears: the first is a failure, the second survives the undo.
    for (const auto &r : {std::make_pair(0x152008ull, 0x2000u), std::make_pair(0x152000ull, 0x1u), std::make_pair(0x152020ull, 0x2u)}) {
        start(3); at(5500, [=] {*host::cell(r.first) &= ~r.second;}); w = go();
        CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_LOST) && w[TWU_AT] == 1 && w[TWU_OK] == 4 && w[TWK_LOST] == r.second); upClean("foreign bit lost");
        start(3); at(5500, [=] {*host::cell(r.first) |= 0x08000000;}); w = go();
        CHECK(w[TWU_STATE] == 2 && (host::reg(r.first) & 0x08000000)); upClean("foreign bit new");
    }
    // The supplies during level 3.
    start(3); at(5500, [] {host::rail(0x6a4, true, 1240);}); w = go(); CHECK(w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_SHARED) && host::stores == expect3(13) && asFound()); upClean("S4G in level 3");
    start(3); at(5500, [] {host::rail(0x6a7, false, 500);}); failed3("S5G in level 3", THOR_WCN_E_RAIL, 2, 13);
    printf("level 3: 13 up and 11 undo stores as listed, each dropped in turn; ThorBtm, GDSC, branch, map and shared-bit failures undone\n");
}
// ---- Level 4, expected stores ----
// Linux v6.12 phy-qcom-qmp-pcie.c sm8550_qmp_gen3x2_pcie_{serdes,tx,rx,pcs,pcs_misc}_tbl with the block offsets added; tx and rx go to both lanes.
static const std::vector<std::pair<uint32_t, uint32_t>> kPhySerdes = {
    {0xc0, 0x01}, {0xcc, 0x62}, {0xd0, 0x02}, {0x60, 0xf8}, {0x64, 0x01}, {0x0, 0x93}, {0x4, 0x01}, {0xe0, 0x90}, {0xe4, 0x82}, {0xf4, 0x07},
    {0x70, 0x02}, {0x10, 0x02}, {0x74, 0x16}, {0x14, 0x16}, {0x78, 0x36}, {0x18, 0x36}, {0x110, 0x08}, {0xbc, 0x0a}, {0x120, 0x42}, {0x80, 0x04},
    {0x84, 0x0d}, {0x20, 0x0a}, {0x24, 0x1a}, {0x88, 0x41}, {0x28, 0x34}, {0x90, 0xab}, {0x94, 0xaa}, {0x98, 0x01}, {0x30, 0x55}, {0x34, 0x55},
    {0x38, 0x01}, {0x140, 0x14}, {0x164, 0x34}, {0x3c, 0x01}, {0x1c, 0x04}, {0x174, 0x16}, {0x1bc, 0x0f}, {0x170, 0xa0}},
    kPhyTx = {{0xe84, 0x15}, {0xe90, 0x3f}, {0xee4, 0x02}, {0xe40, 0x06}, {0xe3c, 0x18}},
    kPhyRx = {
    {0x11a4, 0x38}, {0x10dc, 0x11}, {0x1160, 0xbf}, {0x1164, 0xbf}, {0x1168, 0xb7}, {0x116c, 0xea}, {0x115c, 0x3f}, {0x1174, 0x5c}, {0x1178, 0x9c}, {0x117c, 0x1a},
    {0x1180, 0x89}, {0x1170, 0xdc}, {0x1188, 0x94}, {0x118c, 0x5b}, {0x1190, 0x1a}, {0x1194, 0x89}, {0x10cc, 0x00}, {0x1008, 0x09}, {0x1014, 0x05}, {0x104c, 0x08},
    {0x1050, 0x08}, {0x10d8, 0x0f}, {0x1118, 0x1c}, {0x10f8, 0x07}, {0x11f8, 0x08}},
    kPhyPcs = {{0x2dc, 0x05}, {0x388, 0x77}, {0x398, 0x0b}, {0x3e0, 0x0f}, {0x3d0, 0x8c}, {0x6a4, 0x1e}, {0x6f4, 0x27}, {0x60c, 0x1d}, {0x614, 0x07}, {0x620, 0xc1}, {0x694, 0x00}};
static Stores phyStores() {
    Stores s;
    for (const auto &e : kPhySerdes) s.push_back({0x1c06000 + e.first, e.second});
    for (const auto *t : {&kPhyTx, &kPhyRx}) for (const auto &e : *t) {s.push_back({0x1c06000 + e.first, e.second}); s.push_back({0x1c06800 + e.first, e.second});}
    for (const auto &e : kPhyPcs) s.push_back({0x1c06000 + e.first, e.second});
    return s;
}
static Stores up4() {
    Stores s = {{0xf15e004, 0}, {0xf15e000, 0x201}, {0xf15f000, 7}, {0xf150004, 0}, {0xf150000, 0x2c1}, {0xf150004, 2},
                {0x1c01000, 4}, {0x1c00040, 0x10}, {0x1c00350, 0x60000000}, {0x1c00354, 0}, {0x1c00634, 0x60001000}, {0x1c00638, 0}, {0x1c00358, 0}, {0x1c0035c, 0x80000000},
                {0x1c00000, 0x365}, {0x1c00174, 0x10}, {0x1c00020, 0x10}, {0x1c001a8, 0x80000007}, {0x1c06240, 3}};
    const Stores t = phyStores(), e = {{0x16b070, 0}, {0x1c06200, 0}, {0x1c06244, 3}, {0x60000018, 0xab010100}, {0x60000004, 0x100002}, {0xf15e004, 2}, {0x1c001b0, 0x140},
                                       {0x60001008, 0x60100000}, {0x6000100c, 0}, {0x60001010, 0x601fffff}, {0x60001020, 0}, {0x60001014, 0x1000000}, {0x60001018, 0}, {0x60001000, 4},
                                       {0x60001004, 0x80000000}};
    s.insert(s.end(), t.begin(), t.end()); s.insert(s.end(), e.begin(), e.end());
    return s;
}
static const unsigned kPhyStart = 131, kLtssm = 135, kUp4 = 143;       // level 4 up stores until the PHY starts, until LTSSM, all
static const std::vector<Down> kDown4 = {{0x60001004, 0, 143}, {0x1c001b0, 0x40, 135}, {0xf15e004, 0, 134}, {0x16b070, 2, 129}, {0x1c06200, 1, 130}, {0x1c06244, 0, 131}, {0x1c06240, 0, 19},
                                         {0x16b000, 1, 7}, {0x16b000, 0, 7}, {0x16c01c, 1, 19}, {0x16c01c, 0, 19}, {0xf150004, 0, 6}, {0xf150000, 1, 5}, {0xf15f000, 3, 3}, {0xf15e000, 1, 2}};
static Stores expect4(unsigned up) {
    Stores s = expectVotes(10, false, false);
    const Stores u = up4();
    s.insert(s.end(), kUp3.begin(), kUp3.end()); s.insert(s.end(), u.begin(), u.begin() + up);
    for (const Down &d : kDown4) if (up >= d.need) s.push_back({d.phys, d.value});
    for (const Down &d : kDown3) s.push_back({d.phys, d.value});
    request(s, 0x40404, 0); request(s, 0x44004, 0);
    return s;
}
static void failed4(const char *what, unsigned code, unsigned at, unsigned up, int st) {
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0xc && w[TWU_FAIL] == (4u << 8 | code) && w[TWU_AT] == at && static_cast<int>(w[TWL_ST]) == st && !(w[TWU_FL] & THOR_WCN_UF_UNDO));
    CHECK(host::stores == expect4(up)); CHECK(asFound()); differ(expect4(up));
    if (failures) printf("  got state %u ok %x fail %x at %u fl %x st %d mis %u\n", w[TWU_STATE], w[TWU_OK], w[TWU_FAIL], w[TWU_AT], w[TWU_FL], static_cast<int>(w[TWL_ST]), w[TWL_MIS]);
    upClean(what);
}
static uint64_t whenStored(uint64_t phys, uint32_t value) {
    for (size_t i = 0; i < host::stores.size(); ++i) if (host::stores[i] == std::make_pair(phys, value)) return host::storeUs[i];
    return 0;
}
static void test_level4() {
    CHECK(up4().size() == kUp4 && THOR_WCN_NUP4 - THOR_WCN_NUP3 == kUp4 && THOR_WCN_S_PHY_START - THOR_WCN_NUP3 + 1 == kPhyStart && THOR_WCN_S_LTSSM - THOR_WCN_NUP3 + 1 == kLtssm);
    start(4);
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 2 && w[TWU_RUN] == 4 && w[TWU_OK] == 0x1c && !w[TWU_FAIL] && !w[TWU_FL] && !w[TWU_REF] && !w[TWL_MIS] && !w[TW_WIFI]);
    CHECK(host::stores == expect4(kUp4) && w[TWU_STORES] == 144 + 24 + 143 + 15 && asFound() && host::live.empty()); differ(expect4(kUp4));
    CHECK(w[TWL_ST] == 17 && w[TWL_ID] == 0x011317cb && w[TWL_EP] == 0x110717cb && w[TWL_DBG0] == 0x11 && w[TWL_DBG1] == 0x10 && w[TWL_EARLY] == 3 && w[TWL_MS] == 30);
    const uint64_t low = whenStored(0xf150000, 0x2c1), high = whenStored(0xf150004, 2), parf = whenStored(0x1c01000, 4), phy = whenStored(0x1c06244, 3), perst = whenStored(0xf15e004, 2);
    CHECK(high - low >= 150000 && parf - high >= 50000 && perst - phy >= 100000 && whenStored(0xf15e000, 0x201) <= low && whenStored(0x60001004, 0x80000000) - perst >= 100000);
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        CHECK(rows.size() == 14 && rows[11] == "[thor wcn] L st=17 id=11317cb ep=110717cb pcs=10 pipe=0 dbg0=3/11 dbg1=10 ms=30 ltssm=140 lnk=0 mis=0/0" &&
              rows[12] == "[thor wcn] N t80=1/0>2c1/2>1/0 t94=1/0>201/2>1/0 t95=3/1>7/1>3/1");
        std::vector<uint32_t> worst(TW_WORDS, ~0u); worst[TWU_STATE] = 3;
        thor_wcn_up_rows(worst.data(), [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        for (const std::string &r : rows) {CHECK(r.size() < 239); if (failures) printf("    %s\n", r.c_str());}
    }
    upClean("level 4");
    // Without wifi=2, or with a wifi= that asks for more: refused before any store.
    for (int wifi : {-1, 0, 1, 3, 5}) {start(4); if (wifi < 0) host::args.erase("wifi"); else host::args["wifi"] = static_cast<unsigned>(wifi); refusedStart("wifi", 5);}
    CHECK(!thor_wcn_wifi_ok(2, 4) && thor_wcn_wifi_ok(1, 4));                 // WifiProbe.cpp's own bring-up stays refused
    // Level 3 fails: nothing of level 4.
    start(4); host::gdscDead = true; w = go(); CHECK(w[TWU_OK] == 4 && w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_GDSC) && host::stores == expect3(1) && !w[TWL_ST]); upClean("level 3 failed");
    // Also when it fails at its very end, with every clock step done.
    start(4); at(5000, [] {host::btmRuns = false;}); w = go();
    CHECK(w[TWU_OK] == 4 && w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_TOUCH) && host::stores == expect3(13) && !w[TWL_ST] && asFound()); upClean("level 3 failed at its end");

    const char *pages[] = {"f150000", "f15e000", "f15f000", "1c06000"};
    for (unsigned p = 0; p < 4; ++p) {start(4); host::noMap = pages[p]; failed4(pages[p], THOR_WCN_E_MAP, THOR_WCN_W_T80 + p, 0, 0);}
    start(4); host::noMap = "60000000"; failed4("no DBI", THOR_WCN_E_MAP, THOR_WCN_W_DBI, kPhyStart, 13);
    start(4); host::noMap = "60001000"; failed4("no iATU", THOR_WCN_E_MAP, THOR_WCN_W_ATU, kLtssm, 16);
    start(4); host::noMap = "60100000"; failed4("no config", THOR_WCN_E_MAP, THOR_WCN_W_CFG, kLtssm, 16);
    start(4); host::phyDead = true; failed4("PHY not ready", THOR_WCN_E_PHY, THOR_WCN_S_PHY_START, kPhyStart, -14);
    start(4); *host::cell(0x60000000) = 0; at(0, [] {}); {
        host::onVote = [](uint32_t a, uint32_t) {if (a == 0x5002c) host::late = [] {if (host::reg(0x1c06244) == 3) *host::cell(0x60000000) = 0x12345678;};};
        failed4("foreign root port", THOR_WCN_E_ROOT, 0, kPhyStart, -15);
    }
    start(4); host::linkDead = true; failed4("no link", THOR_WCN_E_LINK, THOR_WCN_S_LTSSM, kLtssm, -16);
    start(4); host::linkForMs = 50; failed4("link lost before the read", THOR_WCN_E_EP, 0, kUp4, -17);
    start(4); *host::cell(0x60100000) = 0x110317cb; failed4("foreign endpoint", THOR_WCN_E_EP, 0, kUp4, -17);
    start(4); host::epLate = 100; failed4("endpoint never ready", THOR_WCN_E_EP, 0, kUp4, -17);
    start(4); host::epLate = 3; w = go(); CHECK(w[TWU_STATE] == 2 && w[TWL_EP] == 0x110717cb); upClean("endpoint late");

    // Every up store does not stick, in turn. Pins and the mux must read back; a PARF, PHY, DBI or iATU register that does not is counted, and
    // the hardware decides.
    unsigned passes = 0;
    const Stores u4 = up4();
    for (unsigned i = 0; i < kUp4; ++i) {
        const uint64_t p = u4[i].first;
        const bool strict = p == 0x16b070 || (p >> 20) == 0xf1, same = i == 0 || i == 3;       // PERST# and WLAN_EN were low already
        start(4); host::dropStore = 14 + i;
        if (strict && !same) {failed4("up store dropped", THOR_WCN_E_BACK, THOR_WCN_NUP3 + i, i + 1, i < 6 ? 0 : i == kLtssm - 2 ? 14 : 13); continue;}
        w = go();
        const int st = static_cast<int>(w[TWL_ST]);
        const unsigned up = st == -14 ? kPhyStart : st == -16 ? kLtssm : kUp4;
        CHECK(host::stores == expect4(up) && asFound() && (st == 17) == (w[TWU_STATE] == 2)); differ(expect4(up));
        if (st == 17) ++passes;
        upClean("up store dropped, counted");
    }
    CHECK(passes >= 100 && passes < 140);
    start(4); host::dropStore = 14 + 25; w = go(); CHECK(w[TWU_STATE] == 2 && w[TWL_MIS] == 1 && w[TWL_MISAT] == (THOR_WCN_W_PHY << 16 | 0x4)); upClean("one PHY store lost");
    // Every undo store does not stick, in turn: all the others still go out, and so do the clocks' undo and the off votes.
    for (unsigned i = 0; i < 15; ++i) {
        start(4); host::dropStore = 14 + kUp4 + i; w = go();
        const bool strict = i == 2 || i == 3 || i >= 7;
        const Stores want = expect4(kUp4);
        CHECK(host::stores.size() == want.size() && w[TWU_OK] == 0x1c && w[TWU_STATE] == (strict ? 3 : 2));
        CHECK(strict ? w[TWU_FAIL] == (4 << 8 | THOR_WCN_E_BACK) && w[TWU_AT] == THOR_WCN_D4 + i && (w[TWU_FL] & THOR_WCN_UF_UNDO) : w[TWL_MIS] == 1u && asFound());
        upClean("undo store dropped");
    }
    // The power domain goes off while the link trains: no further access to the PCIe windows, everything else is undone.
    start(4); host::linkDead = true;
    host::onVote = [](uint32_t a, uint32_t) {if (a == 0x5002c) host::late = [] {if (host::ltssmUs && host::nowUs > host::ltssmUs + 200000) {host::late = nullptr; host::gdscDead = true; host::settle();}};};
    w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (4 << 8 | THOR_WCN_E_LINK) && (w[TWU_FL] & THOR_WCN_UF_UNDO) && host::votes[0x44004] == 0 && host::reg(0xf150004) == 0 && host::reg(0xf15e004) == 0);
    upClean("GDSC lost in training");
    // Shared supplies and shared bits during the link.
    for (int k = 0; k < 2; ++k) {
        start(4);
        host::onVote = [=](uint32_t a, uint32_t) {
            if (a == 0x5002c) host::late = [=] {if (host::ltssmUs) {const int which = k; host::late = nullptr; if (which) *host::cell(0x152008) &= ~0x100u; else host::rail(0x4a4, true, 985);}};
        };
        w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0xc && w[TWU_FAIL] == (4u << 8 | static_cast<unsigned>(k ? THOR_WCN_E_LOST : THOR_WCN_E_SHARED)) && host::stores.size() == expect4(kUp4).size());
        upClean("shared, in level 4");
    }
    printf("level 4: 143 up and 15 undo stores as listed, each dropped in turn (%u of the unchecked ones do not matter to the model); PHY, link, id, map and GDSC failures undone\n", passes);
}
// ---- The supplies while WLAN_EN is high (W4, 2026-12-21) ----
struct Limit {unsigned kind, ppid, lo, hi, up;};              // DT limits written out here; what W4 read
static const Limit kLimits[3] = {{THOR_WCN_S4E, 0x4a4, 904, 984, 964}, {THOR_WCN_S4G, 0x6a4, 1200, 1352, 1330}, {THOR_WCN_S6G, 0x6aa, 1800, 2000, 1880}};
static void test_rails4() {
    const auto word = [](bool on, unsigned mv) {return (on ? 0x8f800000u : 0x03000000u) | mv;};
    const uint32_t first[5] = {word(true, 964), word(true, 1256), word(true, 1856), word(false, 852), word(false, 852)};
    const uint32_t held[5] = {word(true, 964), word(true, 1330), word(true, 1880), word(true, 930), word(true, 830)};
    const uint32_t undone[5] = {first[0], first[1], first[2], word(false, 852), word(false, 500)};
    start(4); const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 2 && w[TWU_OK] == 0x1c && !w[TWU_FAIL] && !(w[TWU_FL] & THOR_WCN_UF_SHARED) && w[TWR_BACK] == 20 && !w[TWR_N]);
    for (unsigned k = 0; k < 5; ++k) CHECK(w[TWU_RAIL + k] == first[k] && w[TWU_RAIL + 10 + k] == held[k] && w[TWU_RAIL + 15 + k] == undone[k]);
    std::vector<std::string> rows;
    thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
    CHECK(rows[7] == "[thor wcn] Q h S4E=8f/80/964 S4G=8f/80/1330 S6G=8f/80/1880 S2G=8f/80/930 S5G=8f/80/830 same=0 lim=1");
    CHECK(rows[8] == "[thor wcn] Q u S4E=8f/80/964 S4G=8f/80/1256 S6G=8f/80/1856 S2G=3/0/852 S5G=3/0/500 same=1 lim=1");
    upClean("W4 as measured");
    // f at the end of level 4, before the reading.
    const auto at4 = [](std::function<void()> f) {
        host::onVote = [=](uint32_t a, uint32_t) {if (a == 0x5002c) host::late = [=] {if (native_thor_wcn[TWL_ST] == 16) {const std::function<void()> once = f; host::late = nullptr; once();}};};
    };
    for (const Limit &l : kLimits) {
        for (int k = 0; k < 8; ++k) {
            const unsigned mv = k == 0 ? l.lo : k == 1 ? l.hi : k == 2 ? l.lo - 1 : k == 3 ? l.hi + 1 : l.up;
            start(4); at4([=] {
                host::rail(l.ppid, k != 4, mv);
                if (k == 5) host::regs[l.ppid][8] = 0x0f;      // enabled, not regulating
                if (k == 6) host::regs[l.ppid][0x46] = 0;      // regulating, not enabled
                if (k == 7) host::regs[l.ppid][4] = 0;         // not the peripheral it should be
            });
            w = go();
            if (k < 2) CHECK(w[TWU_STATE] == 2 && w[TWU_OK] == 0x1c);
            else CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0xc && (w[TWU_FAIL] == (4 << 8 | THOR_WCN_E_SHARED) || (k == 7 && w[TWU_FAIL] == (4 << 8 | THOR_WCN_E_READ))) && w[TWU_AT] == 2 && host::stores == expect4(kUp4));
            if (k == 7) host::regs[l.ppid][4] = 0x1c;
            upClean("a shared supply at the end of level 4");
        }
        // It does not come back after the undo, by 1 mV or by staying up; levels 2 and 3 stay exact inside the limits too.
        for (unsigned mv : {l.up == 964 ? 965u : l.up, l.kind == THOR_WCN_S4E ? 963u : l.kind == THOR_WCN_S4G ? 1257u : 1855u}) {
            start(4); host::onVote = [=](uint32_t a, uint32_t d) {if (a == 0x44004 && !d) host::rail(l.ppid, true, mv);};
            w = go(); CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0x1c && (w[TWU_FL] & THOR_WCN_UF_SHARED) && !(w[TWU_FL] & THOR_WCN_UF_UNDO) && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_SHARED) && w[TWU_AT] == 3 && w[TWR_BACK] >= 1000 && w[TWR_BACK] <= 1010);
            upClean("not back after the undo");
        }
        start(3); host::onVote = [=](uint32_t a, uint32_t) {if (a == 0x5002c) host::late = [=] {if (host::reg(0x1fd5100) & 1) host::rail(l.ppid, true, l.up == 964 ? 965 : l.up);};};
        w = go(); CHECK(w[TWU_OK] == 4 && w[TWU_FAIL] == (3 << 8 | THOR_WCN_E_SHARED) && w[TWU_AT] == 2); upClean("level 3 stays exact");
    }
    // The way back takes time: accepted within a second, and the time is on record; not after it.
    start(4); host::railLagMs = 600; w = go(); CHECK(w[TWU_STATE] == 2 && w[TWR_BACK] >= 400 && w[TWR_BACK] <= 620); upClean("back after 0.6 s");
    start(4); host::railLagMs = 3000; w = go(); CHECK(w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_SHARED) && w[TWR_BACK] >= 1000 && w[TWR_BACK] <= 1010); upClean("back after 3 s");
    start(4); host::onVote = [](uint32_t a, uint32_t d) {if (a == 0x44004 && !d) host::rail(0x6a7, true, 500);};
    w = go(); CHECK(w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_UNDO) && !(w[TWU_FL] & THOR_WCN_UF_SHARED) && w[TWU_FAIL] == (2 << 8 | THOR_WCN_E_RAIL)); upClean("S5G stays on");
    printf("supplies: W4's readings pass; DT limits to the millivolt with WLAN_EN high; exact before it and after the undo\n");
}
// ---- Level 5, expected stores ----
static Stores up5() {
    Stores s;
    for (unsigned i = 0; i < 256; ++i) s.push_back({0x1c02000 + 4 * i, i == 0x15 ? 0x01000100 : 0});     // S9U: hash 0x15, stream offset 1
    const Stores e = {{0x1c02c00, 0}, {0x60000020, 0x63f06030}, {0x60001208, 0x60300000}, {0x6000120c, 0}, {0x60001210, 0x63ffffff}, {0x60001220, 0}, {0x60001214, 0x60300000},
                      {0x60001218, 0}, {0x60001200, 0}, {0x60001204, 0x80000000}, {0x60100010, 0xffffffff}, {0x60100010, 0x60400004}, {0x60100014, 0}, {0x60100004, 0x100002}};
    s.insert(s.end(), e.begin(), e.end());
    return s;
}
static const unsigned kUp5 = 270, kSidOff = 257, kRegion1 = 266, kSized = 267;     // stores until the bypass is off, region 1 is on, BAR0 was sized
static Stores expect5(unsigned up) {
    Stores s = expectVotes(10, false, false);
    const Stores u = up4(), v = up5();
    s.insert(s.end(), kUp3.begin(), kUp3.end()); s.insert(s.end(), u.begin(), u.end()); s.insert(s.end(), v.begin(), v.begin() + up);
    if (up >= kRegion1) s.push_back({0x60001204, 0});
    if (up >= kSidOff) s.push_back({0x1c02c00, 1});
    for (const Down &d : kDown4) s.push_back({d.phys, d.value});
    for (const Down &d : kDown3) s.push_back({d.phys, d.value});
    request(s, 0x40404, 0); request(s, 0x44004, 0);
    return s;
}
static void failed5(const char *what, unsigned code, unsigned at, unsigned up, unsigned st) {
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0x1c && w[TWU_FAIL] == (5u << 8 | code) && w[TWU_AT] == at && w[TWE_ST] == st && !(w[TWU_FL] & THOR_WCN_UF_UNDO));
    CHECK(host::stores == expect5(up)); CHECK(asFound()); differ(expect5(up));
    if (failures) printf("  got state %u ok %x fail %x at %u fl %x st %u mis %u\n", w[TWU_STATE], w[TWU_OK], w[TWU_FAIL], w[TWU_AT], w[TWU_FL], w[TWE_ST], w[TWL_MIS]);
    upClean(what);
}
// f once, as soon as level 5 reached step st (at the next sleep).
static void at5(unsigned st, std::function<void()> f) {
    host::onVote = [=](uint32_t a, uint32_t) {
        if (a == 0x5002c) host::late = [=] {if (native_thor_wcn[TWE_ST] >= st) {const std::function<void()> once = f; host::late = nullptr; once();}};
    };
}
static void test_level5() {
    CHECK(up5().size() == kUp5 && THOR_WCN_NUP5 - THOR_WCN_NUP4 == kUp5);
    start(5);
    const volatile uint32_t *w = go();
    CHECK(w[TWU_STATE] == 2 && w[TWU_RUN] == 5 && w[TWU_OK] == 0x3c && !w[TWU_FAIL] && !w[TWU_FL] && !w[TWU_REF] && !w[TWL_MIS] && !w[TW_WIFI]);
    CHECK(host::stores == expect5(kUp5) && w[TWU_STORES] == 144 + 24 + 158 + 272 && asFound() && host::live.empty()); differ(expect5(kUp5));
    CHECK(host::asked == (std::vector<uint32_t>{17, 0x011317cb, 0x110717cb, 0x11}));
    const uint64_t cmd = whenStored(0x60100004, 0x100002), off = whenStored(0x60001204, 0);
    CHECK(off - cmd >= 10000000 && off - cmd < 12000000);
    for (const auto &s : host::stores) CHECK((s.first != 0x60000004 && s.first != 0x60100004) || !(s.second & 4));     // never a bus master
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        CHECK(rows.size() == 16 && rows[13].find("[thor wcn] T back=20 n=10 S4E=964-964 S4G=1330-1330 S6G=1880-1880 S2G=930-930 S5G=830-830") == 0 && rows[14] == "[thor wcn] E st=7 sid=1000100/0 mask=ffe00004 bar=60400004 cmd=100002 rpm=63f06030 mhi=1000/1000000/0/100/200/0/ff04 ee=0" &&
              rows[15] == "[thor wcn] F hold=10 sub=110717cb gfsr=2>2 fsr=400>400 far=0.00000000 fsynr=0");
        std::vector<uint32_t> worst(TW_WORDS, ~0u); worst[TWU_STATE] = 3;
        thor_wcn_up_rows(worst.data(), [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        for (const std::string &r : rows) {CHECK(r.size() < 239); if (failures) printf("    %s\n", r.c_str());}
    }
    upClean("level 5");
    for (int wifi : {-1, 0, 1, 3, 5}) {start(5); if (wifi < 0) host::args.erase("wifi"); else host::args["wifi"] = static_cast<unsigned>(wifi); refusedStart("wifi", 5);}
    start(5); host::cmdline = "thor-wd=2"; refusedStart("level 5, thor-wd=2", 2);
    // Level 4 fails: the stream is not asked for.
    start(5); host::linkDead = true; w = go(); CHECK(w[TWU_OK] == 0xc && w[TWU_FAIL] == (4 << 8 | THOR_WCN_E_LINK) && host::asked.empty() && !w[TWE_ST] && host::stores == expect4(kLtssm)); upClean("level 4 failed");
    start(5); host::onVote = [](uint32_t a, uint32_t) {if (a == 0x5002c) host::late = [] {if (native_thor_wcn[TWL_ST] == 16) {host::late = nullptr; host::rail(0x4a4, true, 985);}};};
    w = go(); CHECK(w[TWU_OK] == 0xc && w[TWU_FAIL] == (4 << 8 | THOR_WCN_E_SHARED) && host::asked.empty() && host::stores == expect4(kUp4)); upClean("level 4 failed at its end");
    // The stream and its fault registers.
    start(5); host::noGrant = true; failed5("no stream", THOR_WCN_E_GRANT, 0x11, 0, 1);
    start(5); host::noFaultRegs = true; failed5("fault registers unreadable", THOR_WCN_E_FAULT, 0, 0, 2);
    start(5); host::smmu[2] = 0x402; failed5("fault before", THOR_WCN_E_FAULT, 0, 0, 2);
    for (const auto &f : {std::make_pair(2, 0x402u), std::make_pair(2, 0x80000400u), std::make_pair(0, 0x82u)}) {
        start(5); at5(6, [=] {host::smmu[f.first] = f.second;}); failed5("fault in the hold", THOR_WCN_E_FAULT, 1, kUp5, 6);
    }
    start(5); at5(6, [] {host::smmu[0] = 0;}); w = go(); CHECK(w[TWU_STATE] == 2); upClean("old global fault cleared");
    const char *pages[] = {"1c02000", "60400000"};
    start(5); host::noMap = pages[0]; failed5("no requester table", THOR_WCN_E_MAP, THOR_WCN_W_SID, 0, 2);
    start(5); host::noMap = pages[1]; failed5("no BAR window", THOR_WCN_E_MAP, THOR_WCN_W_BAR, kUp5, 5);
    // BAR0 of another size or kind, registers that do not answer, a BHI offset that is not one.
    for (uint32_t m : {0xfff00004u, 0xffe0000cu, 0xffe00000u, 0u, 0xffc00004u}) {start(5); host::barMask = m; failed5("BAR0", THOR_WCN_E_BAR, 0, kSized, 4);}
    start(5); host::barDead = true; failed5("BAR0 dead", THOR_WCN_E_BAR, 1, kUp5, 5);
    for (uint32_t b : {0u, 0x102u, 0x1ffc0u, 0xfffffffcu}) {start(5); *host::cell(0x60400028) = b; failed5("BHI offset", THOR_WCN_E_BAR, 1, kUp5, 5);}
    // The hold: link lost, somebody turns a bus master on, supplies, shared bits.
    start(5); at5(6, [] {host::linkDead = true;}); w = go();
    CHECK(w[TWU_STATE] == 3 && w[TWU_FAIL] == (5 << 8 | THOR_WCN_E_HOLD) && !w[TWU_AT] && !w[TWE_HOLD] && host::stores == expect5(kUp5) && asFound()); upClean("link lost in the hold");
    for (uint64_t p : {0x60000004ull, 0x60100004ull}) {start(5); at5(6, [=] {*host::cell(p) |= 4;}); w = go(); CHECK(w[TWU_FAIL] == (5 << 8 | THOR_WCN_E_MASTER) && w[TWU_STATE] == 3 && asFound()); upClean("bus master in the hold");}
    // The supplies in the hold: the first reading outside ends it; inside the limits they may move, lowest and highest are kept.
    for (const auto &l : kLimits) for (int k = 0; k < 6; ++k) {
        const unsigned mv = k == 0 ? l.lo : k == 1 ? l.hi : k == 2 ? l.lo - 1 : k == 3 ? l.hi + 1 : l.lo + 40;
        start(5); at5(6, [=] {const uint64_t t = host::nowUs + 3500000; host::late = [=] {if (host::nowUs > t) {host::rail(l.ppid, k < 4, mv); if (k == 5) host::regs[l.ppid][8] = 0x8f;}};}); w = go();
        if (k < 2) CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0x3c && (w[TWU_FL] & THOR_WCN_UF_SHARED) && w[TWR_MIN + l.kind - 1] == (k ? l.up : l.lo) && w[TWR_MAX + l.kind - 1] == (k ? l.hi : l.up) && w[TWR_N] == 10);
        else CHECK(w[TWU_STATE] == 3 && w[TWU_OK] == 0x1c && w[TWU_FAIL] == (5 << 8 | THOR_WCN_E_SHARED) && w[TWU_AT] >= 13 && w[TWU_AT] <= 14 && w[TWE_HOLD] == w[TWU_AT] - 10 && w[TWR_N] == w[TWE_HOLD] + 1 && host::stores == expect5(kUp5));
        upClean("a shared supply in the hold");
    }
    start(5); at5(6, [] {host::rail(0x6a7, true, 499);}); w = go(); CHECK(w[TWU_FAIL] == (5 << 8 | THOR_WCN_E_RAIL) && w[TWU_AT] == 10 && host::stores == expect5(kUp5) && asFound()); upClean("S5G in the hold");
    start(5); at5(6, [] {host::regs[0x6a4].erase(0x40); host::flaky = 1;}); w = go(); CHECK(w[TWU_FAIL] == (5 << 8 | THOR_WCN_E_READ) && w[TWU_AT] == 10 && !w[TWR_N]); host::flaky = 0; upClean("unreadable in the hold");
    start(5); *host::cell(0x60400000) = ~0u; failed5("MHI length all ones", THOR_WCN_E_BAR, 1, kUp5, 5);
    start(5); at5(6, [] {*host::cell(0x152008) &= ~0x2000u;}); w = go();
    Stores less = expect5(kUp5);           // the undo leaves the foreign bit as it is then: off
    for (size_t k = less.size() - 40; k < less.size(); ++k) if (less[k].first == 0x152008) less[k].second &= ~0x2000u;
    CHECK(w[TWU_FAIL] == (5 << 8 | THOR_WCN_E_LOST) && w[TWK_LOST] == 0x2000 && host::stores == less); differ(less); upClean("shared bit in level 5");
    // Every up store does not stick, in turn.
    for (unsigned i = 0; i < kUp5; ++i) {
        start(5); host::dropStore = 14 + kUp4 + i;
        const unsigned at = THOR_WCN_NUP4 + i;
        if (i <= 257 || i == 267 || i == 269) {failed5("up store dropped", THOR_WCN_E_BACK, at, i + 1, i < 257 ? 2 : i == 257 ? 3 : 4); continue;}
        if (i == 265) {failed5("region 1 never on", THOR_WCN_E_BACK, at, i + 1, 3); continue;}
        if (i == 266) {failed5("BAR0 not sized", THOR_WCN_E_BAR, 0, i + 1, 4); continue;}
        const uint32_t was = i == 259 || i == 261 || i == 263 || i == 264 || i == 268;     // the register held that value already
        if (was) {w = go(); CHECK(w[TWU_STATE] == 2 && !w[TWL_MIS]); upClean("same value"); continue;}
        failed5("region 1 wrong", THOR_WCN_E_BAR, 1, kUp5, 5);
    }
    // Every undo store does not stick, in turn: the others still go out.
    for (unsigned i = 0; i < 17; ++i) {
        start(5); host::dropStore = 14 + kUp4 + kUp5 + i; w = go();
        const bool strict = i == 4 || i == 5 || i >= 9;
        const Stores want = expect5(kUp5);
        CHECK(host::stores.size() == want.size() && w[TWU_OK] == 0x3c && w[TWU_STATE] == (strict ? 3 : 2) && (strict || w[TWL_MIS] == 1u));
        upClean("undo store dropped, level 5");
    }
    printf("level 5: 270 up and 2 undo stores as listed, each dropped in turn; stream, fault, BAR, hold and bus master failures undone; the BAR is only read\n");
}
// The windows level 5 adds: BAR0 only when set and with the link, the table with the GDSCs, the configuration space writable from level 5 on.
static void test_guard5() {
    start(5); uint32_t words[TW_WORDS] = {};
    thor_wcn_up q = {}; q.w = words; q.level = 5; q.pcie = q.phy = q.link = true;
    for (unsigned w = 2; w < THOR_WCN_NWIN; ++w) q.win[w].va = host::upMap(thor_wcn_windows[w].phys, thor_wcn_windows[w].bytes, thor_wcn_windows[w].rw ? 0 : kIOMapReadOnly);
    *host::cell(0x152020) = 6; *host::cell(0x152008) |= 0x7f; *host::cell(0x152000) |= 0x481000; *host::cell(0x1c06240) = 3; *host::cell(0x1c06200) = 0; *host::cell(0x1c06244) = 3;
    *host::cell(0x1fd5100) |= 1; *host::cell(0x1c01000) = 4; *host::cell(0x1c001b0) |= 0x100; *host::cell(0xf15e000) = 0x201; *host::cell(0xf15e004) = 2; *host::cell(0xf150000) = 0x2c1;
    {const uint32_t r0[8] = {4, 1u << 31, 0x60100000, 0, 0x601fffff, 0x1000000, 0, 0}; for (unsigned i = 0; i < 8; ++i) *host::cell(0x60001000 + 4 * i) = r0[i];}
    *host::cell(0xf150004) = 2; *host::cell(0xf15f000) = 7; host::settle(); host::nowUs += 100000;
    CHECK(host::linkUp() && thor_wcn_up_read(&q, THOR_WCN_W_BAR, 0) == ~0u && !host::badAccess);             // not set yet: not read
    q.cur = static_cast<int>(THOR_WCN_S_EP_CMD) + 1; q.level = 4; CHECK(!thor_wcn_up_store(&q, THOR_WCN_W_CFG, 4, thor_wcn_up_read(&q, THOR_WCN_W_CFG, 4) | 2));
    q.level = 5; const uint32_t live = thor_wcn_up_read(&q, THOR_WCN_W_CFG, 4);
    CHECK(!thor_wcn_up_store(&q, THOR_WCN_W_CFG, 4, live | 6) && !thor_wcn_up_store(&q, THOR_WCN_W_BAR, 0x38, 2) && host::stores.empty() && thor_wcn_up_store(&q, THOR_WCN_W_CFG, 4, live | 2));
    q.bar = true; host::linkDead = true; CHECK(thor_wcn_up_read(&q, THOR_WCN_W_BAR, 0) == ~0u && thor_wcn_up_read(&q, THOR_WCN_W_CFG, 0) == ~0u && !host::badAccess);
    q.pcie = false; CHECK(thor_wcn_up_read(&q, THOR_WCN_W_SID, 0xc00) == ~0u && !host::badAccess);
    thor_wcn_up t = {}; t.w = words; t.level = 4; t.next = 10; t.up = THOR_WCN_NUP4; CHECK(!thor_wcn_reg_take(&t, THOR_WCN_NUP4)); t.level = 5; CHECK(thor_wcn_reg_take(&t, THOR_WCN_NUP4));
    host::reset();
    printf("guard 5: BAR0 read-only and only with the link; no bus master through the rule\n");
}
// ---- Level 6: the driver as ThorWcnUp.cpp sees it (WifiProbe.cpp sheng_wifi_thor_*) ----
namespace host {
struct Drv {int prep = 0; uint64_t prepMs = 0; bool startFails = false, parks = true; uint32_t fail = 0; unsigned parkMs = 200; void *ctx = nullptr; unsigned preps = 0, stops = 0; uint64_t startUs = 0, stopUs = 0; size_t startAt = 0, stopAt = 0; bool sane = true, done = false;} drv;
}
extern "C" int sheng_wifi_thor_prepare(void) {if (!host::drv.preps++) host::drv.prepMs = host::drv.prepMs * 1000 + host::nowUs; return host::nowUs < host::drv.prepMs || host::drv.prepMs == ~0ull ? host::drv.prep : 0;}
extern "C" int sheng_wifi_thor_start(void *ctx, uintptr_t bar, uint32_t bytes) {
    host::Drv &d = host::drv;
    d.sane = d.sane && !d.ctx && ctx && bytes == 0x200000 && host::live.count(bar) && host::live[bar].phys == 0x60400000 && host::live[bar].rw && host::reg(0x60000004) == 0x100006 && host::reg(0x60100004) == 0x100006;
    d.ctx = ctx; d.startUs = host::nowUs; d.startAt = host::stores.size();
    return !d.startFails;
}
extern "C" void sheng_wifi_thor_stop(void) {
    host::Drv &d = host::drv; ++d.stops; d.stopUs = host::nowUs; d.stopAt = host::stores.size();
    d.sane = d.sane && !(host::reg(0x60000004) & 4) && thor_wcn_cfg_read(d.ctx, 0) == ~0u && !thor_wcn_cfg_write(d.ctx, 0x54, 0x10000000);     // off, and closed to the driver
}
extern "C" void sheng_wifi_thor_irq(uint32_t vectors) {host::spi.told.push_back(vectors);}
extern "C" int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context, uint32_t *, uint64_t *) {
    host::Spi &s = host::spi; ++s.attaches; s.intid = intid; s.edge = edge; s.atUs = host::nowUs;
    if (!s.rc) {s.handler = handler; s.ctx = context; s.masked = false;}
    return s.rc;
}
extern "C" int armcpu_spi_mask(uint32_t intid, bool masked) {host::Spi &s = host::spi; ++s.masks; if (intid != 32 + 141) ++host::badAccess; s.masked = masked; return 0;}
extern "C" uint32_t sheng_wifi_thor_state(void) {
    const host::Drv &d = host::drv;
    uint32_t s = 1;
    if (host::nowUs >= d.startUs + 2500000) s |= d.fail ? d.fail : 2u;
    if (d.stops && d.parks && host::nowUs >= d.stopUs + 1000ull * d.parkMs) s |= 16;
    return s;
}
static void start6() {start(6); host::drv = host::Drv();}
// Runs until ms after the driver started or the function returns. True: it returned.
static bool run6(unsigned ms) {
    bool back = true;
    const std::function<void()> inner = host::late;
    host::late = [=] {if (inner) inner(); if (host::drv.startAt && !host::endUs) host::endUs = host::drv.startUs + 1000ull * ms;};
    try {go();} catch (const host::End &) {back = false;}
    host::late = nullptr; host::endUs = 0;
    return back;
}
static void dropRun() {CHECK(host::args.count("w32k") || (host::spmiWrites.empty() && !host::chnMaps)); host::live.clear(); host::maps = 0; clean();}            // the run was cut off: its mappings with it
static Stores expect6(unsigned up, unsigned down, bool rest) {
    Stores s = expectVotes(10, false, false);
    const Stores u = up4(), v = up5();
    s.insert(s.end(), kUp3.begin(), kUp3.end()); s.insert(s.end(), u.begin(), u.end()); s.insert(s.end(), v.begin(), v.end());
    if (up > 0) s.push_back({0x60000004, 0x100006});
    if (up > 1) s.push_back({0x60100004, 0x100006});
    if (down && up > 1) s.push_back({0x60100004, 0x100002});
    if (down && up > 0) s.push_back({0x60000004, 0x100002});
    if (!rest) return s;
    if (up > 0) s.push_back({0xf15e004, 0});
    const Stores all = expect5(kUp5);
    s.insert(s.end(), all.begin() + static_cast<long>(expect6(0, 0, false).size()), all.end());
    return s;
}
// after: sleeps of the run since the driver started, in ms, at which f happens.
static void at6(unsigned after, std::function<void()> f) {
    host::late = [=] {if (host::drv.startAt && host::nowUs >= host::drv.startUs + 1000ull * after) {if (!host::drv.done) {host::drv.done = true; f();}}};
}
static void failed6(const char *what, unsigned code, unsigned up, bool parked, const Stores &want) {
    const bool back = run6(400000); const volatile uint32_t *w = native_thor_wcn;
    CHECK(back && w[TWU_STATE] == 3 && w[TWU_FAIL] == (6u << 8 | code) && (w[TWU_OK] & 0x3c) == 0x3c && !(w[TWU_FL] & THOR_WCN_UF_STUCK) && host::drv.sane);
    CHECK(host::stores == want && asFound() && host::drv.stops == (parked ? 1u : 0u)); differ(want);
    if (parked) CHECK(host::drv.stopAt == expect6(up, 1, false).size() - (want.size() < expect6(up, 1, true).size() ? 1 : 0));   // masters off, then the driver stops, then PERST#
    if (failures) printf("  got back %d state %u ok %x fail %x at %u fl %x st %u drv %x\n", back, w[TWU_STATE], w[TWU_OK], w[TWU_FAIL], w[TWU_AT], w[TWU_FL], w[TWD_ST], w[TWD_DRV]);
    upClean(what);
}
static void test_level6() {
    CHECK(THOR_WCN_NUP - THOR_WCN_NUP5 == 6 && THOR_WCN_D5 - THOR_WCN_NUP == 4);
    // Up and staying up: nothing is undone.
    start6(); bool back = run6(65500); const volatile uint32_t *w = native_thor_wcn;
    CHECK(!back && w[TWU_STATE] == 1 && w[TWU_OK] == 0x7c && !w[TWU_FAIL] && !w[TWU_FL] && !w[TWU_REF] && w[TWD_ST] == 5 && w[TWD_DRV] == 3 && w[TWD_S] == 65 && !w[TWD_GAP] && host::drv.sane && !host::drv.stops);
    CHECK(!host::spi.attaches && !host::spi.masks && !w[TWM_ARG] && !w[TWM_ST]);
    CHECK(host::stores == expect6(2, 0, false) && w[TWU_STORES] == 120 + 13 + 143 + 270 + 2 && w[TWR_N] == 10 + 1 + 6 && !host::badAccess); differ(expect6(2, 0, false));
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        CHECK(rows.size() == 17 && rows.back() == "[thor wcn] D st=5 prep=0 s=65 drv=3 gap=0 cap=70/50 cfg=0/0/0 cmd=100006/100006");
        if (failures) printf("    %s\n", rows.back().c_str());
    }
    dropRun();
    // What the driver may store to the configuration space: its own five words, never the command, BAR0 or another MSI address.
    start6(); at6(4000, [] {
        void *c = host::drv.ctx; const size_t n = host::stores.size();
        CHECK(thor_wcn_cfg_read(c, 0) == 0x110717cb && thor_wcn_cfg_read(c, 0x1000) == ~0u && thor_wcn_cfg_read(c, 2) == ~0u && thor_wcn_cfg_read(nullptr, 0) == ~0u && !thor_wcn_cfg_write(nullptr, 0x54, 0x10000000));
        *host::cell(0x60100078) = 0x00092810; *host::cell(0x60100080) = 0x10120003;
        const std::vector<std::pair<uint32_t, uint32_t>> good = {{0x78, 0x0810}, {0x80, 0x0000}, {0x80, 0x0003}, {0x54, 0x10000000}, {0x58, 0}, {0x50, 0x015b7005}};
        const std::vector<std::pair<uint32_t, uint32_t>> bad = {{0x04, 0x100006}, {0x04, 0x100002}, {0x04, 0x100007}, {0x10, 0x60400004}, {0x10, 0}, {0x14, 1}, {0x54, 0x10000004}, {0x54, 0}, {0x54, 0x20000000}, {0x58, 1}, {0x5c, 0}, {0x5c, 1},
            {0x50, 0x01597005}, {0x50, 0x01db7005}, {0x50, 0x015b7006}, {0x78, 0x00092810}, {0x78, 0x0811}, {0x78, 0x8810}, {0x80, 0x10120003}, {0x80, 0x0043}, {0x60, 0}, {0x7c, 0}, {0xb0, 0x80000011}, {0x700, 0}, {0x55, 0x10000000}, {0x1054, 0x10000000}};
        for (const auto &x : good) CHECK(thor_wcn_cfg_write(c, x.first, x.second) == 1 && host::stores.back() == (std::pair<uint64_t, uint32_t>{0x60100000 + x.first, x.second}));
        CHECK(host::stores.size() == n + good.size());
        for (const auto &x : bad) CHECK(!thor_wcn_cfg_write(c, x.first, x.second));
        CHECK(host::stores.size() == n + good.size() && native_thor_wcn[TWD_CFGW] == good.size() && native_thor_wcn[TWD_CFGREF] == bad.size() && native_thor_wcn[TWD_CFGAT] == 0x1054);
        host::linkDead = true; CHECK(thor_wcn_cfg_read(c, 0) == ~0u && !thor_wcn_cfg_write(c, 0x54, 0x10000000)); host::linkDead = false;
    });
    back = run6(6000); CHECK(!back && !host::badAccess); dropRun();
    // The 64-bit layout: data at +0xc.
    start6(); *host::cell(0x60100050) = 0x018a7005; at6(4000, [] {
        void *c = host::drv.ctx;
        CHECK(thor_wcn_cfg_write(c, 0x54, 0x10000000) && thor_wcn_cfg_write(c, 0x58, 0) && thor_wcn_cfg_write(c, 0x5c, 0) && thor_wcn_cfg_write(c, 0x50, 0x01db7005));
        CHECK(!thor_wcn_cfg_write(c, 0x5c, 1) && !thor_wcn_cfg_write(c, 0x58, 1) && !thor_wcn_cfg_write(c, 0x60, 0) && native_thor_wcn[TWD_CFGW] == 4);
    });
    back = run6(6000); CHECK(!back && !host::badAccess && native_thor_wcn[TWD_CFGW] == 4); dropRun();
    // Firmware or buffer missing: no bus master, no driver.
    for (int rc = 1; rc <= 4; ++rc) {start6(); host::drv.prep = rc; host::drv.prepMs = 1000000000; failed6("no firmware", THOR_WCN_E_FW, 0, false, expect6(0, 0, true));}
    start6(); host::drv.prep = 2; host::drv.prepMs = 60000; back = run6(5000); w = native_thor_wcn; CHECK(!back && w[TWU_OK] == 0x7c && !w[TWD_PREP] && host::drv.preps > 50 && host::drv.preps < 70); dropRun();
    // Waiting for it: a fault, a supply, the link.
    for (int k = 0; k < 3; ++k) {
        start6(); host::drv.prep = 2; host::drv.prepMs = 1000000000;
        host::onVote = [=](uint32_t a, uint32_t) {if (a == 0x5002c) host::late = [=] {if (native_thor_wcn[TWD_ST] == 1 && host::drv.preps == 15) {if (k == 0) host::smmu[2] = 0x402; if (k == 1) host::rail(0x6aa, true, 2001); if (k == 2) host::linkDead = true;}};};
        const bool r = run6(400000); w = native_thor_wcn;
        CHECK(r && w[TWU_FAIL] == (6u << 8 | (k == 0 ? THOR_WCN_E_FAULT : k == 1 ? THOR_WCN_E_SHARED : THOR_WCN_E_HOLD)) && host::drv.preps < 25 && !host::drv.startAt && host::stores == expect6(0, 0, true) && asFound()); upClean("waiting for firmware");
    }
    // Capabilities.
    for (int k = 0; k < 8; ++k) {
        start6();
        if (k == 7) {*host::cell(0x60100040) = 0xc803f401; *host::cell(0x601000f4) = 0x010a7005;}      // MSI capability past the end
        if (k == 0) *host::cell(0x60100034) = 0;
        if (k == 1) {*host::cell(0x60100050) = 0x010a6005; *host::cell(0x60100060) = 0x0002b010;}      // PCI Express on the vector mask's pending word
        if (k == 2) *host::cell(0x60100070) = 0x0002b011;      // no PCI Express capability
        if (k == 3) *host::cell(0x60100070) = 0x00020011;
        if (k == 4) *host::cell(0x60100040) = 0xc8034001;      // a loop
        if (k == 5) {*host::cell(0x60100050) = 0x018a5c05; *host::cell(0x6010005c) = 0x0002b010;}      // one inside the other
        if (k == 6) {*host::cell(0x60100050) = 0x018af805; *host::cell(0x601000f8) = 0x00020010;}
        failed6("capabilities", THOR_WCN_E_CAPS, 0, false, expect6(0, 0, true));
    }
    // Each bus master store does not stick; the driver does not start.
    for (unsigned i = 0; i < 2; ++i) {
        start6(); host::dropStore = 14 + kUp4 + kUp5 + i; Stores want = expect6(i + 1, 1, true);
        failed6("bus master dropped", THOR_WCN_E_BACK, i + 1, false, want); CHECK(!host::drv.startAt);
    }
    start6(); host::drv.startFails = true; failed6("no thread", THOR_WCN_E_DRV, 2, false, expect6(2, 1, true));
    // The driver gives up, hits a bug, or parks by itself.
    for (uint32_t f : {8u, 4u, 16u, 24u}) {start6(); host::drv.fail = f; if (f & 16) host::drv.parkMs = 0; failed6("driver stopped", THOR_WCN_E_DRV, 2, true, expect6(2, 1, true));}
    // A fault, another global fault, supplies.
    for (const auto &f : {std::make_pair(2, 0x402u), std::make_pair(2, 0x80000400u), std::make_pair(0, 0x82u)}) {start6(); at6(12000, [=] {host::smmu[f.first] = f.second;}); failed6("fault with the driver up", THOR_WCN_E_FAULT, 2, true, expect6(2, 1, true));}
    for (const Limit &l : kLimits) for (int k = 0; k < 3; ++k) {
        start6(); at6(12000, [=] {host::rail(l.ppid, k < 2, k == 0 ? l.lo - 1 : k == 1 ? l.hi + 1 : l.up);});
        const bool r = run6(400000); w = native_thor_wcn;
        CHECK(r && w[TWU_STATE] == 3 && w[TWU_FAIL] == (6u << 8 | THOR_WCN_E_SHARED) && w[TWD_S] == 20 && host::stores == expect6(2, 1, true) && host::drv.stops == 1 && host::drv.sane); upClean("supply with the driver up");
    }
    // The endpoint does not answer: up to 4 s are the chip's own reset, 5 s are not. Its bus master bit cannot be reached then; PERST# clears it.
    start6(); at6(12000, [] {*host::cell(0x60100000) = ~0u; host::onVote = nullptr;}); {
        const auto f = host::late; host::late = [=] {f(); if (host::drv.startAt && host::nowUs >= host::drv.startUs + 16000000) *host::cell(0x60100000) = 0x110717cb;};
        back = run6(30000); w = native_thor_wcn; CHECK(!back && w[TWU_STATE] == 1 && w[TWD_GAP] >= 3 && w[TWD_GAP] <= 4); dropRun(); }
    {
        start6(); at6(12000, [] {host::linkDead = true;}); back = run6(400000); w = native_thor_wcn;
        Stores want = expect6(2, 1, true); want.erase(want.begin() + static_cast<long>(expect6(2, 0, false).size()));
        CHECK(back && w[TWU_FAIL] == (6u << 8 | THOR_WCN_E_HOLD) && (w[TWU_FL] & THOR_WCN_UF_UNDO) && w[TWD_GAP] == 5 && host::stores == want && asFound() && host::drv.stops == 1 && w[TWU_REF] == 1); differ(want); upClean("link lost with the driver up");
    }
    // The driver does not park: bus masters off, and nothing else, for good.
    start6(); host::drv.parks = false; at6(12000, [] {host::smmu[2] = 0x402;}); back = run6(200000); w = native_thor_wcn;
    CHECK(!back && w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_STUCK) && w[TWD_ST] == 7 && host::stores == expect6(2, 1, false) && w[TWU_FAIL] == (6u << 8 | THOR_WCN_E_FAULT)); differ(expect6(2, 1, false)); dropRun();
    start6(); host::drv.parkMs = 35000; host::drv.fail = 8; failed6("parks late", THOR_WCN_E_DRV, 2, true, expect6(2, 1, true));
    // Undo stores that do not stick: the rest still goes out.
    for (unsigned i = 0; i < 3; ++i) {
        start6(); host::drv.fail = 8; host::dropStore = 14 + kUp4 + kUp5 + 2 + i; host::drv.sane = true; back = run6(400000); w = native_thor_wcn;
        CHECK(back && w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_UNDO) && host::stores.size() == expect6(2, 1, true).size() && host::drv.stops == 1); upClean("undo store dropped, level 6");
    }
    // A lower level fails: no driver. The argument needs wifi=5 and the timed reset.
    start6(); host::linkDead = true; w = go(); CHECK(w[TWU_OK] == 0xc && !w[TWD_ST] && !host::drv.preps && host::stores == expect4(kLtssm)); upClean("level 4 failed");
    start6(); at5(6, [] {host::smmu[2] = 0x402;}); w = go(); CHECK(w[TWU_OK] == 0x1c && w[TWU_FAIL] == (5u << 8 | THOR_WCN_E_FAULT) && !host::drv.preps && host::stores == expect5(kUp5)); upClean("level 5 failed");
    start(5); host::drv = host::Drv(); w = go(); CHECK(w[TWU_STATE] == 2 && !host::drv.preps); upClean("level 5 alone");
    for (int wifi : {-1, 0, 1, 2, 3, 4, 6}) {start6(); if (wifi < 0) host::args.erase("wifi"); else host::args["wifi"] = static_cast<unsigned>(wifi); refusedStart("wifi", 5);}
    start6(); host::cmdline = "thor-wd=2"; refusedStart("level 6, thor-wd=2", 2);
    start6(); beat(2, 0, 11); back = run6(65500); w = native_thor_wcn; CHECK(!back && w[TWU_STATE] == 1 && w[TWU_OK] == 0x7c && !w[TWU_FAIL] && !w[TWU_WHY]); dropRun();   // T73, round T72L1's line
    start6(); beat(static_cast<uint32_t>(-1), 128, 0); refusedStart("level 6, page refused", 6); CHECK(!host::drv.preps && host::asked.empty());
    printf("level 6: bus masters only with firmware, buffer and capabilities; driver stores by rule; failures: masters off, driver parked, PERST#, the rest\n");
}
// ---- wmsi=1: the endpoint's MSIs as an interrupt ----
static const Stores kMsiUp = {{0x60000820, 0x10000000}, {0x60000824, 0}, {0x6000082c, 0}, {0x60000828, 0xffff}};
static void startMsi() {start6(); host::args["wmsi"] = 1; host::msiDirt = true;}
static thor_wcn_irq *irqOf() {return static_cast<thor_wcn_irq *>(host::spi.ctx);}
// Up stores with the receiver's first n, the handler's acknowledgements, then the undo; rest as expect6.
static Stores expectMsi(unsigned n, const Stores &acks, bool down, bool rest) {
    Stores s = expect6(2, 0, false);
    s.insert(s.end(), kMsiUp.begin(), kMsiUp.begin() + n); s.insert(s.end(), acks.begin(), acks.end());
    if (!down) return s;
    if (n == 4) s.push_back({0x60000828, 0});
    const Stores all = expect6(2, 1, rest);
    s.insert(s.end(), all.begin() + static_cast<long>(expect6(2, 0, false).size()), all.end());
    return s;
}
// The context is never freed once attached (ArmCpu keeps the pointer): the only allocation left over, and closed.
static void keptContext() {
    if (!host::spi.handler) return;
    host::allocated -= static_cast<long>(sizeof(thor_wcn_irq));
}
static void lateCall(const char *what) {              // the line comes once more after the undo: masked, no device access
    const unsigned peeks = host::peeks, masks = host::spi.masks; const size_t n = host::stores.size();
    host::spi.masked = false; host::spi.handler(host::spi.ctx);
    CHECK(host::peeks == peeks && host::stores.size() == n && host::spi.masks == masks + 1 && host::spi.masked && !irqOf()->open && !irqOf()->busy);
    if (failures) printf("  late call: %s\n", what);
}
// The supplies lent to Bluetooth: only while the driver runs, and no off vote before they are back.
static void test_loan() {
    volatile uint32_t l = THOR_WCN_LOAN_CLOSED;
    CHECK(!thor_wcn_loan_take(&l) && !thor_wcn_loan_return(&l) && thor_wcn_loan_close(&l) && l == THOR_WCN_LOAN_CLOSED);
    l = THOR_WCN_LOAN_OPEN; CHECK(thor_wcn_loan_take(&l) && !thor_wcn_loan_take(&l) && l == THOR_WCN_LOAN_LENT && thor_wcn_loan_return(&l) && l == THOR_WCN_LOAN_OPEN && !thor_wcn_loan_return(&l));
    CHECK(thor_wcn_loan_take(&l) && !thor_wcn_loan_close(&l) && l == THOR_WCN_LOAN_RECALLED && !thor_wcn_loan_take(&l) && !thor_wcn_loan_close(&l) && thor_wcn_loan_return(&l) && l == THOR_WCN_LOAN_CLOSED && thor_wcn_loan_close(&l));
    // Not before the driver runs; Wi-Fi's own radio number never gets it; taking and returning it makes no store and no vote.
    static unsigned early, off, offLent; early = off = offLent = 0;
    start6(); host::late = [] {if (native_thor_wcn && native_thor_wcn[TWD_ST] < 5u && thor_wcn_power_get(1) == 0) ++early;};
    bool back = run6(20000); CHECK(!back && !early && thor_wcn_loan() == THOR_WCN_LOAN_OPEN && thor_wcn_power_get(0) == ENOTSUP && thor_wcn_loan() == THOR_WCN_LOAN_OPEN);
    CHECK(thor_wcn_power_get(1) == 0 && thor_wcn_loan() == THOR_WCN_LOAN_LENT && thor_wcn_power_put(0) == 0 && thor_wcn_loan() == THOR_WCN_LOAN_LENT && thor_wcn_power_put(1) == 0 && thor_wcn_loan() == THOR_WCN_LOAN_OPEN);
    CHECK(host::stores == expect6(2, 0, false)); dropRun();
    // Wi-Fi fails while Bluetooth has them: returned after 0.1 s, 3 s, 39 s, or never.
    for (int ms : {100, 3000, 39000, -1}) {
        off = offLent = 0;
        start6(); static uint64_t recalled; recalled = 0; static bool took; took = false;
        host::onVote = [](uint32_t a, uint32_t v) {if (!v && (a == 0x44004 || a == 0x40404)) {++off; if (thor_wcn_loan() != THOR_WCN_LOAN_CLOSED) ++offLent;}};
        host::late = [=] {
            if (!host::drv.startAt) return;
            if (!took && host::nowUs >= host::drv.startUs + 5000000) took = thor_wcn_power_get(1) == 0;
            if (host::nowUs >= host::drv.startUs + 12000000) host::smmu[2] = 0x402;
            if (thor_wcn_loan() == THOR_WCN_LOAN_RECALLED && !recalled) recalled = host::nowUs;
            if (recalled && ms >= 0 && host::nowUs >= recalled + 1000ull * static_cast<unsigned>(ms)) thor_wcn_power_put(1);
        };
        back = run6(400000); const volatile uint32_t *w = native_thor_wcn;
        CHECK(back && took && recalled && w[TWU_STATE] == 3 && w[TWU_FAIL] == (6u << 8 | THOR_WCN_E_FAULT) && !offLent && host::live.empty() && !host::appsHeld);
        if (ms >= 0) {CHECK(off == 2 && host::stores == expect6(2, 1, true) && asFound() && !(w[TWU_FL] & THOR_WCN_UF_LENT) && thor_wcn_power_get(1) == ENOTSUP); upClean("loan returned");}
        else {CHECK(!off && (w[TWU_FL] & THOR_WCN_UF_LENT) && thor_wcn_loan() == THOR_WCN_LOAN_RECALLED && host::votes[0x44004] == 1 && host::votes[0x40404] == 1); clean();}
    }
    printf("loan: open only with the driver running; no off vote while Bluetooth has the supplies; never returned: they stay on\n");
}

static void test_msi() {
    const uint32_t id = 32 + 0x8d;
    // Messages arrive: acknowledged and passed on; the line attached after the driver runs, the receiver on before the driver started.
    startMsi(); at6(4000, [] {host::message(0x0002); host::dispatch(); host::message(0x8001); host::dispatch();});
    bool back = run6(65500); const volatile uint32_t *w = native_thor_wcn;
    const Stores two = {{0x60000830, 0x0002}, {0x60000830, 0x8001}};
    CHECK(!back && w[TWU_STATE] == 1 && w[TWU_OK] == 0x7c && !w[TWU_FAIL] && !w[TWU_FL] && !w[TWU_REF] && w[TWD_ST] == 5 && !host::badAccess);
    CHECK(host::stores == expectMsi(4, two, false, false) && host::drv.startAt == expectMsi(4, {}, false, false).size()); differ(expectMsi(4, two, false, false));
    CHECK(host::spi.attaches == 1 && host::spi.intid == id && !host::spi.edge && !host::spi.masked && !host::spi.masks && host::spi.atUs >= host::drv.startUs + 2500000 && host::spi.atUs < host::drv.startUs + 2600000);
    CHECK(host::spi.told == (std::vector<uint32_t>{2, 0x8001}) && host::spi.calls == 2 && w[TWM_ARG] == 1 && w[TWM_ST] == 3 && !w[TWM_WHY] && w[TWM_N] == 2 && w[TWM_BITS] == 0x8003 && !w[TWM_EMPTY] && w[TWM_PEAK] == 2);
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(w, [](void *c, const char *r, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(r);}, &rows);
        CHECK(rows.size() == 18 && rows.back() == "[thor wcn] I arg=1 st=3 why=0 rc=0 n=2 vec=8003 empty=0 peak=2");
        if (failures) printf("    %s\n", rows.back().c_str());
    }
    keptContext(); dropRun();
    // None arrives: attached, the driver polls on (it was told nothing).
    startMsi(); back = run6(20000); w = native_thor_wcn; CHECK(!back && w[TWM_ST] == 2 && !w[TWM_WHY] && !w[TWM_N] && host::spi.told.empty() && host::stores == expectMsi(4, {}, false, false)); keptContext(); dropRun();
    // One that came before the line was attached is not lost.
    startMsi(); at6(500, [] {host::message(4); CHECK(!host::spi.handler && host::line());}); back = run6(20000); CHECK(!back && host::spi.told == (std::vector<uint32_t>{4})); keptContext(); dropRun();
    // Only the value 1 asks for it.
    for (unsigned v : {0u, 2u, 3u, 0x101u, ~0u}) {start6(); host::args["wmsi"] = v; back = run6(5000); w = native_thor_wcn; CHECK(!back && !host::spi.attaches && !w[TWM_ARG] && !w[TWM_ST] && host::stores == expect6(2, 0, false)); dropRun();}
    // Every failure undone: handler closed, line masked, receiver off, bus masters, driver parked, PERST#, the rest.
    for (int k = 0; k < 3; ++k) {
        startMsi(); at6(12000, [=] {host::message(1); host::dispatch(); if (k == 0) host::smmu[2] = 0x402; if (k == 1) host::rail(0x6aa, true, 2001); if (k == 2) host::drv.fail = 8;});
        back = run6(400000); w = native_thor_wcn;
        const Stores want = expectMsi(4, {{0x60000830, 1}}, true, true);
        CHECK(back && w[TWU_STATE] == 3 && w[TWU_FAIL] == (6u << 8 | (k == 0 ? THOR_WCN_E_FAULT : k == 1 ? THOR_WCN_E_SHARED : THOR_WCN_E_DRV)) && !(w[TWU_FL] & (THOR_WCN_UF_UNDO | THOR_WCN_UF_STUCK)));
        CHECK(host::stores == want && asFound() && host::drv.sane && host::drv.stops == 1 && w[TWM_ST] == 5 && w[TWM_N] == 1 && host::spi.masked && host::spi.masks == 1); differ(want);
        CHECK(host::spi.told == (std::vector<uint32_t>{1, 0}) && !irqOf()->open);
        lateCall("after the undo"); keptContext(); upClean("failure with the line attached");
    }
    // The line is masked before the receiver goes off, and the handler is seen idle: a message in between touches nothing.
    startMsi(); {
        bool seen = false;
        at6(12000, [] {irqOf()->busy = irqOf()->busy + 1; host::drv.fail = 8;});       // a handler is under way on another CPU
        const auto f = host::late; host::late = [&seen, f] {
            f();
            if (!host::spi.handler || !host::spi.masked || !irqOf()->busy) return;
            seen = true; CHECK(host::reg(0x60000828) == 0xffff && host::stores == expectMsi(4, {}, false, false)); irqOf()->busy = 0;
        };
        back = run6(400000); w = native_thor_wcn;
        CHECK(back && seen && !(w[TWU_FL] & THOR_WCN_UF_STUCK) && w[TWM_ST] == 5 && host::stores == expectMsi(4, {}, true, true)); keptContext(); upClean("handler drained");
    }
    // It never ends: receiver and bus masters off, nothing else, for good.
    startMsi(); at6(12000, [] {irqOf()->busy = 1; host::drv.fail = 8;}); back = run6(200000); w = native_thor_wcn;
    CHECK(!back && w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_STUCK) && w[TWD_ST] == 7 && w[TWM_ST] != 5 && host::drv.stops == 1 && host::stores == expectMsi(4, {}, true, false)); differ(expectMsi(4, {}, true, false)); keptContext(); dropRun();
    // Bounds: interrupts without a status bit, too many in one second, an acknowledgement that does nothing, the link, the power domain.
    startMsi(); at6(4000, [] {
        for (unsigned i = 0; i < 64; ++i) host::spi.handler(host::spi.ctx);
        CHECK(irqOf()->open && !host::spi.masked); host::message(8); host::dispatch(); CHECK(!irqOf()->run && irqOf()->empty == 64);
        for (unsigned i = 0; i < 64; ++i) host::spi.handler(host::spi.ctx);
        CHECK(irqOf()->open && !host::spi.masked); host::spi.handler(host::spi.ctx); CHECK(!irqOf()->open && host::spi.masked && host::spi.told.back() == 0);
        const unsigned peeks = host::peeks; host::spi.handler(host::spi.ctx); CHECK(host::peeks == peeks);
    });
    back = run6(20000); w = native_thor_wcn; CHECK(!back && w[TWU_STATE] == 1 && w[TWM_ST] == 4 && w[TWM_WHY] == 4 && w[TWM_EMPTY] == 129 && w[TWM_N] == 130 && host::stores == expectMsi(4, {{0x60000830, 8}}, false, false)); keptContext(); dropRun();
    startMsi(); at6(4000, [] {
        host::nowUs = (host::nowUs / 1000000 + 1) * 1000000;
        for (unsigned s = 0; s < 2; ++s, host::nowUs += 1000000) for (unsigned i = 0; i < 20000; ++i) {host::message(1); host::spi.handler(host::spi.ctx);}
        host::nowUs -= 1000000; CHECK(irqOf()->open && !host::spi.masked && irqOf()->peak == 20000);
        host::message(1); host::spi.handler(host::spi.ctx); CHECK(!irqOf()->open && host::spi.masked && host::spi.told.back() == 0);
    });
    back = run6(20000); w = native_thor_wcn; CHECK(!back && w[TWU_STATE] == 1 && w[TWM_ST] == 4 && w[TWM_WHY] == 5 && w[TWM_PEAK] == 20001 && w[TWM_N] == 40001); keptContext(); dropRun();
    startMsi(); host::ackDead = true; at6(4000, [] {for (unsigned i = 0; i < 300; ++i) {host::message(1); host::dispatch();}}); back = run6(20000); w = native_thor_wcn;
    CHECK(!back && w[TWU_STATE] == 1 && w[TWM_ST] == 4 && w[TWM_WHY] == 5 && host::spi.masked && w[TWM_N] == 20001); keptContext(); dropRun();
    for (int k = 0; k < 2; ++k) {
        startMsi(); at6(4000, [=] {
            host::message(1); const size_t n = host::stores.size();
            if (k) {*host::cell(0x16b004) &= 0x7fffffff; *host::cell(0x16c000) &= 0x7fffffff;} else host::linkDead = true;
            host::spi.handler(host::spi.ctx); CHECK(host::stores.size() == n && !host::badAccess && !irqOf()->open && host::spi.masked && irqOf()->why == 6);
            host::linkDead = false; *host::cell(0x16b004) |= 0x80000000; *host::cell(0x16c000) |= 0x80000000; });
        back = run6(20000); w = native_thor_wcn; CHECK(!back && w[TWU_STATE] == 1 && w[TWM_ST] == 4 && w[TWM_WHY] == 6 && !w[TWM_N] && !host::badAccess); keptContext(); dropRun();
    }
    // No line, no memory, no running driver: level 6 goes on polling; the context is freed when nothing was attached.
    startMsi(); host::spi.rc = 5; back = run6(20000); w = native_thor_wcn; CHECK(!back && w[TWU_STATE] == 1 && w[TWU_OK] == 0x7c && w[TWM_ST] == 4 && w[TWM_WHY] == 2 && w[TWM_RC] == 5 && host::allocated == static_cast<long>(TW_WORDS * 4)); dropRun();
    startMsi(); host::drv.fail = 8; back = run6(400000); w = native_thor_wcn; CHECK(back && w[TWM_WHY] == 3 && w[TWM_ST] == 4 && !host::spi.attaches && host::stores == expectMsi(4, {}, true, true)); upClean("driver failed before the line");
    // Each receiver store does not stick: no driver, no line; only what was switched on goes off.
    for (unsigned i = 0; i < 4; ++i) {
        startMsi(); host::dropStore = 14 + kUp4 + kUp5 + 2 + i; back = run6(400000); w = native_thor_wcn;
        const Stores want = expectMsi(i + 1, {}, true, true);
        CHECK(back && w[TWU_FAIL] == (6u << 8 | THOR_WCN_E_BACK) && host::stores == want && !host::drv.startAt && !host::spi.attaches && !w[TWM_ST] && asFound()); differ(want); upClean("receiver store dropped");
    }
    // The undo's store does not stick: the rest still goes out.
    startMsi(); at6(12000, [] {host::drv.fail = 8;}); host::dropStore = 14 + kUp4 + kUp5 + 6; back = run6(400000); w = native_thor_wcn;
    CHECK(back && w[TWU_STATE] == 3 && (w[TWU_FL] & THOR_WCN_UF_UNDO) && host::stores == expectMsi(4, {}, true, true)); keptContext(); upClean("receiver off dropped");
    // The rule of the handler's store.
    {
        thor_wcn_up u = {}; u.up = THOR_WCN_NUP;
        CHECK(thor_wcn_msi_ack_ok(&u, 0xffff, 0x8001) && thor_wcn_msi_ack_ok(&u, 5, 5) && !thor_wcn_msi_ack_ok(&u, 5, 7) && !thor_wcn_msi_ack_ok(&u, 5, 0) && !thor_wcn_msi_ack_ok(&u, ~0u, 0x10000));
        u.down = THOR_WCN_NUP; CHECK(!thor_wcn_msi_ack_ok(&u, 5, 5)); u.down = 0; u.up = THOR_WCN_NUP - 1u; CHECK(!thor_wcn_msi_ack_ok(&u, 5, 5));
    }
    printf("msi: receiver before the driver, line after it; acknowledged, bounded, closed and drained before the receiver, the masters, PERST#\n");
}
// ---- w32k=1: the 32 kHz sleep clock ----
typedef std::vector<host::SpmiWrite> Writes;
static const Writes kClock = {{0xba, 0x42, 5, 0}, {0xba, 0x41, 0, 0}, {0xba, 0x44, 2, 0}, {0xba, 0x40, 1, 0}, {0xba, 0x46, 0x80, 0}};
static const unsigned kW1[5] = {4, 0, 0, 0, 0x80};    // T71 rounds on the Thor: 42=4 41=0 44=0 40=0 46=80
static Writes firstOf(unsigned n) {return Writes(kClock.begin(), kClock.begin() + n);}
// The function alone, on the arbiter model. Returns why.
static int clockOnly(uint32_t *w, std::function<void()> f) {
    host::reset(); host::args["w32k"] = 1;
    memset(w, 0, TW_WORDS * 4); w[TW_APID] = 575;
    f();
    const int why = thor_wcn_sleep_clock(w);
    CHECK(!host::maps && !host::lockDepth && !host::commandsUnlocked && !host::badCommands && !host::sleepsLocked && !host::badAccess && host::stores.empty());
    CHECK(static_cast<unsigned>(why) == w[TWC_WHY] && w[TWC_ST] == (why ? 3u : 2u));
    for (const auto &r : host::reads) CHECK(r.first == 0xba && (r.second == 4 || r.second == 5 || r.second == 0x40 || r.second == 0x41 || r.second == 0x42 || r.second == 0x44 || r.second == 0x46));
    return why;
}
static void test_clock() {
    static uint32_t w[TW_WORDS];
    // The five writes, in this order, once each.
    CHECK(clockOnly(w, [] {}) == 0 && host::spmiWrites == kClock && w[TWC_N] == 5 && !w[TWC_AT]);
    for (unsigned i = 0; i < 5; ++i) CHECK(w[TWC_OLD + i] == kW1[i] && w[TWC_NEW + i] == kClock[i].value && host::regs[0xba][kClock[i].off] == kClock[i].value);
    // Already on: nothing written, the write channel not mapped. Any mix of W1's and the target values: all five.
    CHECK(clockOnly(w, [] {for (const auto &k : kClock) host::regs[0xba][k.off] = static_cast<uint8_t>(k.value);}) == 0 && host::spmiWrites.empty() && !host::chnMaps && !w[TWC_N]);
    for (unsigned m = 0; m < 31; ++m) CHECK(clockOnly(w, [=] {for (unsigned i = 0; i < 5; ++i) if (m >> i & 1) host::regs[0xba][kClock[i].off] = static_cast<uint8_t>(kClock[i].value);}) == 0 &&
                                             host::spmiWrites == ((m & 13) == 13 ? Writes() : kClock));
    // Any other value of any of the five: nothing written.
    for (unsigned i = 0; i < 5; ++i) for (unsigned v = 0; v < 256; ++v) {
        const bool known = v == kW1[i] || v == kClock[i].value;
        CHECK((clockOnly(w, [=] {host::regs[0xba][kClock[i].off] = static_cast<uint8_t>(v);}) == 0) == known && (known || (w[TWC_WHY] == 5 && w[TWC_AT] == kClock[i].off && host::spmiWrites.empty() && !host::chnMaps)));
    }
    // Another TYPE or SUBTYPE: only 10 / 12.
    for (unsigned v = 0; v < 256; ++v) for (unsigned off : {4u, 5u}) {
        const bool own = v == (off == 4 ? 0x10u : 0x12u);
        CHECK((clockOnly(w, [=] {host::regs[0xba][off] = static_cast<uint8_t>(v);}) == 0) == own && (own || (w[TWC_WHY] == 4 && host::spmiWrites.empty() && !host::chnMaps)));
    }
    // The APID: names another peripheral, another owner, out of range, not found.
    for (unsigned ppid : {0u, 0xb9u, 0xbbu, 0x1bau, 0x4a4u}) CHECK(clockOnly(w, [=] {host::map(575, ppid, 0);}) == 3 && host::spmiWrites.empty() && !host::commands);
    for (unsigned own = 1; own < 8; ++own) CHECK(clockOnly(w, [=] {host::map(575, 0xba, own);}) == 3 && host::spmiWrites.empty() && !host::commands);
    for (uint32_t apid : {0u, 574u, 576u, 768u, 1024u, 0xffffffffu}) CHECK(clockOnly(w, [=] {w[TW_APID] = apid;}) == 3 && w[TWC_AT] == apid && host::spmiWrites.empty() && !host::commands);
    // The arbiter's version and size.
    for (uint32_t v : {0u, 0x6fffffffu, 0x80000000u, 0xffffffffu}) CHECK(clockOnly(w, [=] {host::core[0] = v;}) == 2 && !host::commands);
    for (uint32_t n : {0u, 1025u, 0x7ffu}) CHECK(clockOnly(w, [=] {host::core[1] = n;}) == 2 && !host::commands);
    CHECK(clockOnly(w, [] {host::core[1] = 575;}) == 3 && !host::commands);
    // No window (core, cnfg, obsrvr, chnls), no lock.
    for (unsigned k = 1; k <= 4; ++k) CHECK(clockOnly(w, [=] {host::noArb = k;}) == 1 && host::spmiWrites.empty());
    CHECK(clockOnly(w, [] {host::lockWorks = false;}) == 4 && w[TWC_AT] == (0x109u << 16 | 0x109u) && !host::commands);
    // Each write fails, or does not stick: nothing after it.
    for (unsigned k = 1; k <= 5; ++k) {
        CHECK(clockOnly(w, [=] {host::chnFail = k;}) == 6 && w[TWC_AT] == (0x200u | kClock[k - 1].off) && w[TWC_N] == k - 1 && host::spmiWrites == firstOf(k));
        const bool seen = kW1[k - 1] != kClock[k - 1].value;
        CHECK(clockOnly(w, [=] {host::chnDrop = k;}) == (seen ? 7 : 0) && host::spmiWrites == firstOf(seen ? k : 5) && (!seen || w[TWC_AT] == kClock[k - 1].off));
    }
    // Something changes on the way: the register about to be written, one already written, the owner, the map.
    for (unsigned k = 1; k < 5; ++k) {
        CHECK(clockOnly(w, [=] {host::onSpmi = [=](unsigned n) {if (n == k) host::regs[0xba][kClock[k].off] = 0x33;};}) == 6 && w[TWC_AT] == (0x800u | kClock[k].off) && host::spmiWrites == firstOf(k));
        CHECK(clockOnly(w, [=] {host::onSpmi = [=](unsigned n) {if (n == k) host::cnfg[575] = 3;};}) == 6 && host::spmiWrites == firstOf(k));
        CHECK(clockOnly(w, [=] {host::onSpmi = [=](unsigned n) {if (n == k) host::map(575, 0xbb, 0);};}) == 7 && host::spmiWrites == firstOf(k));
    }
    for (unsigned k = 0; k < 4; ++k) CHECK(clockOnly(w, [=] {host::onSpmi = [=](unsigned n) {if (n == 5) host::regs[0xba][kClock[k].off] ^= 8;};}) == 7 && w[TWC_AT] == kClock[k].off && host::spmiWrites == kClock);
    // The rule: over every offset, opcode, length and value, and both identities, exactly the five.
    unsigned admitted = 0;
    for (unsigned i = 0; i < 7; ++i) for (unsigned off = 0; off < 256; ++off) for (uint32_t extra : {0u, 1u, 7u, 1u << 27, 2u << 27, 1u << 12, 1u << 3}) for (unsigned v = 0; v < 256; ++v)
        if (thor_wcn_clk_write_ok(575, 768, 0xba00, 0, 0x10, 0x12, i, i < 5 ? kW1[i] : 0, off << 4 | extra, v)) {++admitted; CHECK(i < 5 && off == kClock[i].off && v == kClock[i].value && !extra);}
    CHECK(admitted == 5);
    for (unsigned ppid = 0; ppid < 4096; ++ppid) CHECK(thor_wcn_clk_write_ok(575, 768, ppid << 8, 0, 0x10, 0x12, 0, 4, 0x420, 5) == (ppid == 0xba) && thor_wcn_clk_read_ok(575, 768, ppid << 8, 4) == (ppid == 0xba));
    CHECK(!thor_wcn_clk_write_ok(575, 768, 0xba00, 1, 0x10, 0x12, 0, 4, 0x420, 5) && !thor_wcn_clk_write_ok(575, 768, 0xba00, 0, 0x11, 0x12, 0, 4, 0x420, 5) && !thor_wcn_clk_write_ok(575, 768, 0xba00, 0, 0x10, 0x10, 0, 4, 0x420, 5) &&
          !thor_wcn_clk_write_ok(575, 768, 0xba00, 0, 0x10, 0x12, 0, 6, 0x420, 5) && !thor_wcn_clk_write_ok(575, 768, 0xba00, 0, 0x10, 0x12, 0, 0x104, 0x420, 5) && !thor_wcn_clk_write_ok(768, 768, 0xba00, 0, 0x10, 0x12, 0, 4, 0x420, 5));
    for (unsigned off = 0; off < 0x200; ++off) CHECK(thor_wcn_clk_read_ok(575, 768, 0xba00, off) == (off == 4 || off == 5 || off == 0x40 || off == 0x41 || off == 0x42 || off == 0x44 || off == 0x46));
    host::reset();
    // Level 6 with it: after level 3, before any pin of level 4; everything else as without it.
    start6(); host::args["w32k"] = 1; bool back = run6(20000); const volatile uint32_t *r = native_thor_wcn;
    CHECK(!back && r[TWU_STATE] == 1 && r[TWU_OK] == 0x7c && host::spmiWrites == kClock && host::stores == expect6(2, 0, false) && r[TWC_ARG] == 1 && r[TWC_ST] == 2);
    for (const auto &s : host::spmiWrites) CHECK(s.stores == expectVotes(10, false, false).size() + kUp3.size());
    {
        std::vector<std::string> rows;
        thor_wcn_up_rows(r, [](void *c, const char *t, unsigned) {static_cast<std::vector<std::string> *>(c)->push_back(t);}, &rows);
        CHECK(rows.size() == 18 && rows.back() == "[thor wcn] W st=2 why=0 at=0 n=5 old=4/0/0/0/80 new=5/0/2/1/80");
        if (failures) printf("    %s\n", rows.back().c_str());
    }
    dropRun();
    // A later failure: the clock stays, no further PMIC write.
    start6(); host::args["w32k"] = 1; host::drv.fail = 8; back = run6(400000); r = native_thor_wcn;
    CHECK(back && r[TWU_FAIL] == (6u << 8 | THOR_WCN_E_DRV) && host::spmiWrites == kClock && host::stores == expect6(2, 1, true) && asFound() && host::regs[0xba][0x40] == 1); upClean("clock on, driver failed");
    // The clock is not certain: no level 4, WLAN_EN never touched, levels 3 and 2 undone.
    for (int k = 0; k < 3; ++k) {
        start6(); host::args["w32k"] = 1; if (k == 0) host::chnFail = 1; if (k == 1) host::chnDrop = 4; if (k == 2) host::regs[0xba][0x44] = 1;
        back = run6(400000); r = native_thor_wcn;
        CHECK(back && r[TWU_STATE] == 3 && r[TWU_FAIL] == (6u << 8 | THOR_WCN_E_W32K) && r[TWU_FAIL] == 0x61e && r[TWU_AT] == (k == 0 ? 6u : k == 1 ? 7u : 5u) && r[TWU_OK] == 0xc && r[TWC_ST] == 3);
        CHECK(host::stores == expect3(13) && !host::wlanSeen && !host::drv.preps && !r[TWD_ST] && host::spmiWrites == firstOf(k == 0 ? 1 : k == 1 ? 4 : 0) && asFound()); upClean("no clock");
    }
    // Only the value 1, only level 6, only after level 3.
    for (unsigned v : {0u, 2u, 0x101u, ~0u}) {start6(); host::args["w32k"] = v; back = run6(5000); CHECK(!back && host::spmiWrites.empty() && !host::chnMaps && !native_thor_wcn[TWC_ARG]); dropRun();}
    for (unsigned l = 1; l < 6; ++l) {start(l); host::args["w32k"] = 1; r = go(); CHECK(host::spmiWrites.empty() && !host::chnMaps && !r[TWC_ST] && (l == 1 || r[TWU_STATE] == 2)); if (l > 1) upClean("clock below level 6"); else clean();}
    start6(); host::args["w32k"] = 1; host::gdscDead = true; r = go(); CHECK(r[TWU_OK] == 4 && host::spmiWrites.empty() && !host::chnMaps); upClean("clock after a failed level 3");
    printf("clock: five writes to 0x0ba only, from W1's or the target values, read back; before WLAN_EN; any doubt ends the run before level 4\n");
}
// Order and window rules of level 4.
static void test_guard4() {
    thor_wcn_up u = {}; uint32_t words[TW_WORDS] = {}; u.w = words; u.level = 4; u.next = 10; u.sent = 0x3ff; u.up = THOR_WCN_NUP4; u.pcie = true;
    CHECK(!thor_wcn_reg_take(&u, THOR_WCN_D4 + 1) && !thor_wcn_reg_take(&u, THOR_WCN_NUP));
    for (unsigned i = THOR_WCN_D4; i < THOR_WCN_D_RESET; ++i) CHECK(thor_wcn_reg_take(&u, i));
    CHECK(!thor_wcn_reg_take(&u, THOR_WCN_D_RESET)); u.pcie = false; CHECK(thor_wcn_reg_take(&u, THOR_WCN_D_RESET));     // resets only with the windows closed
    CHECK(!thor_wcn_reg_take(&u, THOR_WCN_NREGS - 1));                                                                     // GDSCs last
    {thor_wcn_up q = {}; q.w = words; q.level = 3; q.next = 10; q.up = THOR_WCN_NUP3; CHECK(!thor_wcn_reg_take(&q, THOR_WCN_NUP3)); q.level = 4; CHECK(thor_wcn_reg_take(&q, THOR_WCN_NUP3));}
    start(4); thor_wcn_up q = {}; q.w = words; q.level = 4; q.pcie = true;
    for (unsigned w = 2; w < THOR_WCN_NWIN; ++w) q.win[w].va = host::upMap(thor_wcn_windows[w].phys, thor_wcn_windows[w].bytes, 0);
    *host::cell(0x152020) = 6; *host::cell(0x152008) |= 0x7f; *host::cell(0x152000) |= 0x481000; host::settle();
    CHECK(thor_wcn_up_read(&q, THOR_WCN_W_DBI, 0) == ~0u && thor_wcn_up_read(&q, THOR_WCN_W_ATU, 0) == ~0u && thor_wcn_up_read(&q, THOR_WCN_W_CFG, 0) == ~0u);
    q.phy = true; q.link = true; *host::cell(0x1c06240) = 3; *host::cell(0x1c06200) = 0; *host::cell(0x1c06244) = 3; *host::cell(0x1fd5100) |= 1; host::settle();
    CHECK(thor_wcn_up_read(&q, THOR_WCN_W_DBI, 0) == 0x011317cb && thor_wcn_up_read(&q, THOR_WCN_W_CFG, 0) == ~0u && !host::badAccess);     // no link: not read
    // Bus master is in no step below level 6, at the root port and at the endpoint; no step stores to the BAR.
    for (unsigned i = 0; i < THOR_WCN_NREGS; ++i) {const thor_wcn_step e = thor_wcn_reg_at(i); CHECK((e.level == 6 || (!(e.win == THOR_WCN_W_DBI && e.off == 4 && (e.set & 4)) && !(e.win == THOR_WCN_W_CFG && e.off == 4 && (e.set & 4)))) && e.win != THOR_WCN_W_BAR && (e.level >= 5 || (e.win != THOR_WCN_W_CFG && e.win != THOR_WCN_W_SID)));}
    CHECK(!thor_wcn_reg_bits(THOR_WCN_W_DBI, 0x10) && thor_wcn_windows[THOR_WCN_W_BAR].rw == 6 && thor_wcn_windows[THOR_WCN_W_CFG].rw == 5 && thor_wcn_windows[THOR_WCN_W_SID].rw == 5);
    host::reset();
    printf("guard 4: windows open only with GDSC, PHY and link; no bus master, no BAR\n");
}
// The rule for one register store against an own list of the bits PCIe0 may change, over every window and offset; the order rules.
static void test_guard3() {
    std::map<std::pair<unsigned, uint32_t>, uint32_t> got;
    for (unsigned win = 0; win < THOR_WCN_NWIN; ++win) for (uint32_t off = 0; off < thor_wcn_windows[win].bytes; off += 4) if (win > 1) if (const uint32_t b = thor_wcn_reg_bits(win, off)) got[{win, off}] = b;
    const std::map<std::pair<unsigned, uint32_t>, uint32_t> want = {{{2, 0}, 0x481000}, {{2, 8}, 0x7f}, {{2, 0x20}, 9}, {{3, 0}, 1}, {{3, 0x58}, 1}, {{3, 0x5c}, ~0u}, {{3, 0x70}, 3},
                                                                  {{3, 0x74}, 1}, {{3, 0x78}, ~0u}, {{4, 0x1c}, 1}, {{6, 0x100}, 1}};
    std::map<std::pair<unsigned, uint32_t>, uint32_t> all = want;
    for (const auto &b : std::vector<std::pair<uint32_t, uint32_t>>{{0, 1u << 29}, {0x20, 0x20}, {0x40, 1}, {0x174, 0x10}, {0x1a8, 1u << 31}, {0x1b0, 0x100}, {0x350, ~0u}, {0x354, ~0u},
                                                                    {0x358, ~0u}, {0x35c, ~0u}, {0x634, ~0u}, {0x638, ~0u}, {0x1000, ~0u}}) all[{7, b.first}] = b.second;
    all[{8, 0}] = all[{9, 0}] = all[{10, 0}] = 0x3ff; all[{8, 4}] = all[{9, 4}] = 2;
    for (const auto &e : phyStores()) all[{11, static_cast<uint32_t>(e.first - 0x1c06000)}] = ~0u;
    all[{11, 0x200}] = 1; all[{11, 0x240}] = all[{11, 0x244}] = 3; all[{12, 0x18}] = 0xffffff; all[{12, 4}] = 6; all[{12, 0x20}] = ~0u; for (uint32_t off : {0x820u, 0x824u, 0x828u, 0x82cu}) all[{12, off}] = ~0u;     // not the status, 0x830
    for (uint32_t off : {0u, 4u, 8u, 0xcu, 0x10u, 0x14u, 0x18u, 0x20u}) all[{13, off}] = all[{13, 0x200 + off}] = ~0u;
    all[{14, 4}] = 6; all[{14, 0x10}] = all[{14, 0x14}] = ~0u; for (uint32_t off = 0; off < 0x400; off += 4) all[{16, off}] = ~0u;
    all[{16, 0xc00}] = 1;
    CHECK(got == all);
    for (unsigned i = 0; i < THOR_WCN_NREGS; ++i) {const thor_wcn_step e = thor_wcn_reg_at(i); CHECK(!((e.clear | e.set) & ~thor_wcn_reg_bits(e.win, e.off)) && (i < THOR_WCN_NUP) == (e.need < 0));}
    thor_wcn_up u = {}; uint32_t words[TW_WORDS] = {}; u.w = words; u.level = 3; u.addrs = true; u.bcm = kSn7;
    const uint32_t a[4] = {0x44000, 0x40400, 0x40b00, 0x5002c}; memcpy(u.addr, a, sizeof a);
    CHECK(!thor_wcn_reg_take(&u, 0));                                   // votes not held
    u.next = 10; u.sent = 0x3ff;
    {thor_wcn_up q = u; q.level = 2; CHECK(!thor_wcn_reg_take(&q, 0));}
    for (unsigned i = 1; i < THOR_WCN_NREGS; ++i) {thor_wcn_up q = u; CHECK(!thor_wcn_reg_take(&q, i));}
    CHECK(thor_wcn_reg_take(&u, 0) && !thor_wcn_reg_take(&u, 0));
    {thor_wcn_up q = u; CHECK(!thor_wcn_vote_take(&q, 10, 0x40404, 0));}      // S2G off only after the undo of the GDSCs
    {thor_wcn_up q = u; q.pcie = true; CHECK(!thor_wcn_reg_take(&q, THOR_WCN_NREGS - 1)); q.pcie = false; CHECK(thor_wcn_reg_take(&q, THOR_WCN_NREGS - 1) && !thor_wcn_reg_take(&q, 1) &&
                                                  thor_wcn_vote_take(&q, 10, 0x40404, 0));}
    CHECK(thor_wcn_reg_take(&u, 1) && !thor_wcn_reg_take(&u, THOR_WCN_NREGS - 1));     // the collapse votes only after the RCG
    // Stores through the guard: only the open step's, only its value; the vote page never through the plain store.
    host::reset(); u.up = 0; u.down = 0; u.cur = 0;
    for (unsigned w = 2; w < 8; ++w) u.win[w].va = host::upMap(thor_wcn_windows[w].phys, thor_wcn_windows[w].bytes, thor_wcn_windows[w].rw ? 0 : kIOMapReadOnly);
    CHECK(!thor_wcn_up_store(&u, THOR_WCN_W_PCIE, 0x78, 0)); u.cur = 2; CHECK(!thor_wcn_up_store(&u, THOR_WCN_W_PCIE, 0x78, 1) && !thor_wcn_up_store(&u, THOR_WCN_W_PCIE, 0x5c, 0));
    CHECK(host::stores.empty() && thor_wcn_up_store(&u, THOR_WCN_W_PCIE, 0x78, 0));
    u.cur = 1; CHECK(!thor_wcn_up_store(&u, THOR_WCN_W_VOTE, 0x20, 6) && !thor_wcn_up_shared(&u, 0x20, 0xb, 0) && !thor_wcn_up_shared(&u, 8, 9, 0) && !thor_wcn_up_shared(&u, 0x24, 0, 0));
    CHECK(thor_wcn_up_shared(&u, 0x20, 9, 0) && host::reg(0x152020) == 6);
    // PARF: not before the branches were seen, not with a GDSC off.
    CHECK(thor_wcn_up_read(&u, THOR_WCN_W_PARF, 0x1b0) == ~0u); u.pcie = true; *host::cell(0x152008) |= 0x7f; host::settle(); CHECK(thor_wcn_up_read(&u, THOR_WCN_W_PARF, 0x1b0) == 0x40);
    *host::cell(0x152020) |= 8; host::settle(); CHECK(thor_wcn_up_read(&u, THOR_WCN_W_PARF, 0x1b0) == ~0u); CHECK(!host::badAccess);
    for (const auto &t : {std::make_pair(0u, 1u), std::make_pair(1u, 4u), std::make_pair(2u, 4u), std::make_pair(2u, 2u), std::make_pair(1u, 1u)}) CHECK(!thor_wcn_btm_over(t.first, t.second));
    host::reset();
    printf("guard 3: 11 registers may change, own bits only; order and PARF rules hold\n");
}

static void test_up(const std::string &root) {
    const std::string log = slurp(root + "/package/BootLog.c");
    CHECK(times(log, "thor_wcn_up_rows(t, thor_bdisp_put, &c);") == 1 && times(log, "#define THOR_WCN_ROWS") == 1);
    test_guard2(); test_level2(); test_reset();
    if (failures) return;                    // a level 6 that is not refused would not return
    test_live_status(); test_guard3(); test_level3(); test_guard4(); test_level4(); test_rails4(); test_guard5(); test_level5(); test_level6(); test_loan(); test_msi(); test_clock();
}
