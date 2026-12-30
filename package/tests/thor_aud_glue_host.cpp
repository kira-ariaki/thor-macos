// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorAud.cpp's own hardware access over simulated memory: the argument, the rail vote, the DSP buffer and the SMMU streams.
// The kernel's declarations are those of tests/thor-adsp-host.   package/tests/thor_aud_host.sh
#include <map>
#include <vector>
#include <stdlib.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#ifndef __clang__
#pragma GCC diagnostic ignored "-Wvolatile"
#endif
#include "../ThorAud.cpp"
#pragma GCC diagnostic pop
static unsigned long checks, failures;
#define CHECK(x) do {++checks; if (!(x)) {++failures; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x);}} while (0)
static std::map<uint64_t, std::vector<uint32_t>> gMem;
static uint64_t gArg, gVol;
static std::vector<std::pair<uint64_t, uint64_t>> gRuns;      // the loader's
static std::map<uint32_t, int> gRefuse;                       // page: what the kernel answers
static std::vector<uint32_t> gTaken;                          // pages adopted
static uint64_t gBroken;                                      // a page whose mapping leads elsewhere
static unsigned gAsked, gAus, gAusAt;
alignas(4096) static uint8_t gRam[THOR_AUD_SHM_BYTES];
static bool gHave, gLockFree = true, gNoChannel, gAck = true;
static unsigned gChannels, gThreads, gLocked, gUnlocked;
static std::vector<std::pair<uint32_t, uint32_t>> gVotes;
static uint32_t *mem(uint64_t phys, size_t bytes) {auto &m = gMem[phys]; if (m.size() < bytes / 4) m.resize(bytes / 4); return m.data();}
task_t kernel_task;
extern "C" {
int IOLog(const char *, ...) {return 0;}
void IOSleep(unsigned) {}
// The TCS answers while the caller waits: a trigger left in the control register becomes one recorded vote.
void IODelay(unsigned) {
    if (!gMem.count(0x17a20000)) return;
    uint32_t *r = mem(0x17a20000, 0x10000);
    const QcomRscLayout l = qcom_rsc_layout(r[0]);
    const uint32_t b = 0xd00 + 2 * l.tcs_stride;
    r[(0xd00 + l.irq_status) / 4] &= ~r[(0xd00 + l.irq_clear) / 4]; r[(0xd00 + l.irq_clear) / 4] = 0;
    if (gAck && (r[(b + l.control) / 4] & (1u << 24)) && r[(b + l.cmd_enable) / 4]) {
        r[(b + l.control) / 4] &= ~(1u << 24);
        gVotes.push_back({r[(b + l.cmd_addr) / 4], r[(b + l.cmd_data) / 4]});
        r[(b + l.cmd_data + 4) / 4] |= 1u << 16; r[(0xd00 + l.irq_status) / 4] |= 4;   // too fast to be seen clear
    }
}
void *IOMallocData(size_t n) {return malloc(n);}
void IOFreeData(void *p, size_t) {free(p);}
IOLock *IOLockAlloc(void) {return (IOLock *)&gThreads;}
void IOLockLock(IOLock *) {}
void IOLockUnlock(IOLock *) {}
boolean_t PE_parse_boot_argn(const char *n, void *v, int size) {CHECK(size == 8); if (!strcmp(n, "thor-vol")) {if (gVol) memcpy(v, &gVol, 8); return gVol != 0;} CHECK(!strcmp(n, "thor-aud")); if (gHave) memcpy(v, &gArg, 8); return gHave;}
kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *) {++gThreads; return KERN_SUCCESS;}
void thread_deallocate(thread_t) {}
kern_return_t thread_terminate(thread_t) {return 0;}
void thread_set_thread_name(thread_t, const char *) {}
thread_t current_thread(void) {return nullptr;}
void thread_wakeup(event_t) {}
wait_result_t assert_wait_timeout(event_t, int, uint32_t, uint32_t) {return 0;}
kern_return_t clear_wait(thread_t, wait_result_t) {return 0;}
wait_result_t thread_block(thread_continue_t) {return 0;}
uint64_t mach_absolute_time(void) {return 0;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *n) {*n = t;}
bool sm8550_apps_smmu_lock(void) {if (gLockFree) ++gLocked; return gLockFree;}
void sm8550_apps_smmu_unlock(void) {++gUnlocked;}
ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t size, uint32_t count, int initiator, const ShengAdspClient *c, void *) {
    CHECK(!strcmp(name, "adsp_apps") && size == 512 && count == 20 && !initiator && c->state && c->receive); ++gChannels;
    return gNoChannel ? nullptr : (ShengAdspChannel *)&gChannels;
}
int sheng_adsp_send(ShengAdspChannel *, const void *, uint32_t) {return 0;}
int thor_aus_start(uint32_t at) {++gAus; gAusAt = at; return 0;}
bool arm_vm_outside_range(unsigned i, uint64_t *b, uint64_t *e) {++gAsked; if (i >= gRuns.size()) return false; *b = gRuns[i].first; *e = gRuns[i].second; return true;}
int pmap_adopt_outside_page(unsigned pn) {
    bool in = false;
    for (auto &r : gRuns) in |= pn >= r.first >> 12 && pn < r.second >> 12;
    CHECK(in);
    if (gRefuse.count(pn)) return gRefuse[pn];
    for (uint32_t t : gTaken) if (t == pn) return KERN_ALREADY_IN_SET;
    gTaken.push_back(pn); return 0;
}
vm_offset_t phystokv(uint64_t pa) {CHECK(pa == gLowPa); return (vm_offset_t)gRam;}
uint64_t kvtophys(vm_offset_t va) {const uint64_t pa = gLowPa + (va - (vm_offset_t)gRam); return pa == gBroken ? pa + 0x100000 : pa;}
int s9u_aus_in_want(void) {return 0;}
int s9u_aus_in_ring(int, int16_t **, uint32_t *, volatile uint64_t **) {return -1;}
uint64_t s9u_aus_now_frames(void) {return 0;}
int thor_spk_survey(void) {return 0;}
void thor_spk_survey_lpi(void) {}
const ThorSpkOps *thor_spk_prepare(unsigned, unsigned) {return nullptr;}
}
IOVirtualAddress IOMemoryMap::getVirtualAddress() {return (IOVirtualAddress)va;}
void IOMemoryMap::release() {delete this;}
IOMemoryMap *IOMemoryDescriptor::map(IOOptionBits) {IOMemoryMap *m = new IOMemoryMap; m->va = mem(phys, bytes); m->bytes = bytes; return m;}
IOReturn IOMemoryDescriptor::prepare(IOOptionBits) {return 0;}
uint64_t IOMemoryDescriptor::getPhysicalSegment(IOByteCount, IOByteCount *n, IOOptionBits) {*n = bytes; return phys;}
void IOMemoryDescriptor::release() {delete this;}
void IOMemoryDescriptor::retain() {}
IODeviceMemory *IODeviceMemory::withRange(IOPhysicalAddress p, IOPhysicalLength n) {IODeviceMemory *d = new IODeviceMemory; d->phys = p; d->bytes = n; return d;}

// One early boot: which level, which runs, which pages are refused.
static int reserve(bool have, uint64_t v, std::vector<std::pair<uint64_t, uint64_t>> runs, std::map<uint32_t, int> refuse = {}) {
    memset((void *)native_thor_aud, 0, sizeof native_thor_aud); gLowPa = 0; gBroken = 0; gAsked = 0; gTaken.clear();
    gHave = have; gArg = v; gRuns = runs; gRefuse = refuse;
    thor_aud_reserve();
    return (int)native_thor_aud[TAU_BUF];
}
static void took(uint64_t pa) {   // these eight pages were taken, last and in order
    CHECK(gLowPa == pa && native_thor_aud[TAU_PHYS] == (uint32_t)pa && gTaken.size() >= 8);
    for (unsigned i = 0; i < 8 && gTaken.size() >= 8; ++i) CHECK(gTaken[gTaken.size() - 8 + i] == (pa >> 12) + i);
}

static void start(bool have, uint64_t v) {
    memset((void *)native_thor_aud, 0, sizeof native_thor_aud); memset((void *)&gA, 0, sizeof gA); gAlways = false; gLock = nullptr;
    gHave = have; gArg = v; gChannels = gThreads = 0;
    thor_aud_start();
}
static void database(const char *name, uint32_t address) {   // one slave, one entry
    uint8_t *b = (uint8_t *)mem(0x81c60000, 0x20000);
    memset(b, 0, 0x20000);
    const uint32_t magic = QCOM_CMD_DB_MAGIC;
    const uint16_t head[4] = {4, 0, 0x100, 1};
    memcpy(b + 4, &magic, 4); memcpy(b + 8, head, 8);
    memcpy(b + 144, name, strlen(name)); memcpy(b + 144 + 16, &address, 4);
}
static void smmuFresh() {
    uint32_t *r = mem(0x15000000, 0xd0000);
    memset(r, 0, 0xd0000);
    r[0x20 / 4] = 1u << 30 | 128; r[0x24 / 4] = 6u << 28 | 64; r[0x28 / 4] = 1u << 12 | 0x222;
    for (unsigned b = 0; b < 64; ++b) r[(0x1000 + 4 * b) / 4] = 0;
}
int main() {
    start(false, 0); CHECK(!gChannels && !gThreads && !native_thor_aud[TAU_STATE] && !thor_aud_ops());
    start(true, 0); CHECK(!gChannels && !gThreads && !native_thor_aud[TAU_STATE]);
    for (uint64_t v : {10ull, 11ull, 1ull << 32, (1ull << 32) + 4, ~0ull}) {start(true, v); CHECK(!gChannels && !gThreads && native_thor_aud[TAU_STATE] == ~0u);}
    for (uint64_t v = 1; v <= 5; ++v) {
        start(true, v);
        CHECK(gChannels == 1 && gThreads == 1 && native_thor_aud[TAU_STATE] == 1 && gA.level == (v > 4 ? 4 : v) && gA.headset == (v == 5));
        thor_aud_start(); CHECK(gChannels == 1);
    }
    for (uint64_t v : {6ull, 7ull, 8ull}) {start(true, v); CHECK(gChannels == 1 && gThreads == 1 && gA.level == 3 && !gA.spk && native_thor_aud[TAU_LEVEL] == v);}
    for (uint64_t v = 1; v <= 9; ++v) {start(true, v); CHECK(!gA.spk_mic);}
    start(true, 18); CHECK(gChannels == 1 && gThreads == 1 && gA.level == 3 && gA.spk_mic && !gA.headset && native_thor_aud[TAU_LEVEL] == 18);
    CHECK(!gA.spk_ahead);
    start(true, 28); CHECK(gChannels == 1 && gThreads == 1 && gA.level == 3 && gA.spk_ahead && !gA.spk_mic && !gA.headset && !thor_aud_start_ms());   // no wait before it serves
    gServing = 1; CHECK(thor_aud_start_ms() == THOR_AUD_START_MS); start(true, 8); CHECK(!thor_aud_start_ms() && !gA.spk_ahead); gServing = 0;
    for (uint64_t v : {16ull, 17ull, 19ull, 20ull, 27ull, 29ull, 30ull, 31ull, 37ull, 39ull, 47ull, 49ull, 57ull, 59ull, 68ull, (1ull << 32) + 18, (1ull << 32) + 28, (1ull << 32) + 38}) {start(true, v); CHECK(!gThreads && !gA.spk_mic && !gA.spk_ahead);}
    for (uint64_t v = 1; v <= 40; ++v) for (uint64_t vol : {1ull, 4ull, 5ull, 320ull, (1ull << 32) + 1}) {   // thor-vol: 1 to 4 with 8 or 18, else no sound at all
        gVol = vol; start(true, v); gVol = 0;
        const bool good = vol <= 4 && (v == 8 || v == 18 || v == 28 || v == 38);
        CHECK(gThreads == good && gChannels == good && gA.spk_vol == (good ? (int)vol : 0) && native_thor_aud[TAU_STATE] == (good ? 1u : ~0u));
    }
    start(true, 8); CHECK(!gA.spk_vol);
    // the device that always exists
    const auto early = [&](bool have, uint64_t v) {start(false, 0); gAus = 0; gHave = have; gArg = v; thor_aud_early();};
    const int16_t period[2 * THOR_AUD_PERIOD_FRAMES] = {1};
    early(false, 38); CHECK(!gAus && !thor_aud_ops() && !gLock);
    for (uint64_t v = 0; v <= 60; ++v) if (v != 30 && v != 38 && v != 48 && v != 58) {early(true, v); CHECK(!gAus && !thor_aud_ops() && !gLock && !gAlways); for (unsigned i = 0; i < TAU_WORDS; ++i) CHECK(!native_thor_aud[i]);}
    for (uint64_t v : {30ull, 38ull, 48ull, 58ull}) {
        early(true, v); CHECK(gAus == 1 && gAusAt == THOR_AUD_DEVICE_S && !gChannels && !gThreads && thor_aud_ops() && native_thor_aud[TAU_LEVEL] == v && !thor_aud_start_ms());
        CHECK((int)native_thor_aud[TAU_STATE] == (v == 30 ? 3 : 0));
        thor_aud_early(); CHECK(gAus == 1);
        const S9uAusOps *o = thor_aud_ops();
        CHECK(!o->power(nullptr, 1) && gA.want_out && !o->write(nullptr, period, THOR_AUD_PERIOD_FRAMES, 0) && !gA.writes && !o->power(nullptr, 0) && !gA.want_out);
        thor_aud_start(); CHECK(gThreads == (v != 30) && gChannels == (v != 30) && gA.jack_on == (v >= 48) && gA.jack_out == (v == 58) && gAus == 1);           // 30: no channel to the DSP
        if (v == 30) continue;
        CHECK(!o->power(nullptr, 1) && gA.want_out && gA.spk_ahead && !gA.spk_mic);
        gServing = 1; CHECK(o->power(nullptr, 1) == 1 && thor_aud_start_ms() == THOR_AUD_START_MS);     // serves: the start waits for the amplifiers
        gA.error = -47; CHECK(!o->power(nullptr, 1) && !o->write(nullptr, period, THOR_AUD_PERIOD_FRAMES, 0) && !gA.writes);   // a fault: silent, not refused
        gServing = 0;
    }
    start(true, 28); gServing = 1; gA.error = -47; CHECK(gOps.power(nullptr, 1) == -1 && gOps.write(nullptr, period, THOR_AUD_PERIOD_FRAMES, 0) == -1); gServing = 0;   // without it: as before
    start(true, 9); CHECK(gChannels == 1 && gThreads == 1 && gA.level == 1 && native_thor_aud[TAU_LEVEL] == 9);
    gNoChannel = true; start(true, 4); CHECK(!gThreads && (int)native_thor_aud[TAU_STATE] == -3); gNoChannel = false;
    // the buffer and the streams
    CHECK(!strcmp(host_startup_thor_aud_reserve, "EARLY_BOOT STARTUP_RANK_FOURTH"));   // after the backlight's page, before the VM gets the runs
    const std::vector<std::pair<uint64_t, uint64_t>> good = {{0xc8000000, 0xc8100000}};
    // without thor-aud, or at a level without a buffer: the runs are not even read
    CHECK(!reserve(false, 6, good) && !gAsked && gTaken.empty() && !gLowPa);
    for (uint64_t v : {0ull, 1ull, 2ull, 9ull, 10ull, 30ull, (1ull << 32) + 6}) {
        CHECK(!reserve(true, v, good) && !gAsked && gTaken.empty() && !gLowPa);
        for (unsigned i = 0; i < TAU_WORDS; ++i) CHECK(!native_thor_aud[i]);
    }
    for (uint64_t v = 3; v <= 8; ++v) {CHECK(reserve(true, v, good) == TAB_RESERVED && gTaken.size() == 8); took(0xc8000000);}
    for (uint64_t v : {18ull, 28ull, 38ull, 48ull, 58ull}) CHECK(reserve(true, v, good) == TAB_RESERVED && gTaken.size() == 8);
    thor_aud_reserve(); CHECK(gTaken.size() == 8);                          // once
    smmuFresh();
    const uint32_t *none = mem(0x15000000, 0xd0000);
    const auto off = [&](int step, uint32_t why) {CHECK((int)native_thor_aud[TAU_BUF] == step && native_thor_aud[TAU_BUF_WHY] == why && !gLowPa && !buffer() && !none[0x800 / 4]);};
    CHECK(reserve(true, 6, {}) == TAB_E_NO_RUNS); off(TAB_E_NO_RUNS, 0);
    CHECK(reserve(true, 6, {{1ull << 32, 0x140000000}, {0x880000000, 0x8b8400000}}) == TAB_E_HIGH && gTaken.empty()); off(TAB_E_HIGH, 2);
    CHECK(reserve(true, 6, {{0xc8000000, 0xc8007000}}) == TAB_E_SMALL && gTaken.empty()); off(TAB_E_SMALL, 1);
    CHECK(reserve(true, 6, {{0xc8001000, 0xc800f000}}) == TAB_E_SMALL && gTaken.empty()); off(TAB_E_SMALL, 1);   // 56 KiB without an aligned 32
    CHECK(reserve(true, 6, {{0xffffc000, 0x100010000}}) == TAB_E_SMALL && gTaken.empty()); off(TAB_E_SMALL, 1);   // the aligned part is above 4 GiB
    CHECK(reserve(true, 6, {{0xffff8000, 0x100010000}}) == TAB_RESERVED); took(0xffff8000);                       // the last one below
    CHECK(reserve(true, 6, {{0xffff8000, 0x100010000}}, {{0xffffb, 11}}) == TAB_E_PAGE); for (uint32_t t : gTaken) CHECK(t < 0x100000); off(TAB_E_PAGE, 11);
    CHECK(reserve(true, 6, {{0xc8001000, 0xc8010000}}) == TAB_RESERVED); took(0xc8008000);
    CHECK(reserve(true, 6, {{0x880000000, 0x8b8400000}, {0xc4f45000, 0xc4f4b000}, {0xc8000000, 0xc8008000}}) == TAB_RESERVED); took(0xc8000000);
    CHECK(reserve(true, 6, good, {{0xc8000, 11}}) == TAB_RESERVED && native_thor_aud[TAU_BUF_WHY] == 2); took(0xc8008000);   // the backlight's page
    CHECK(reserve(true, 6, good, {{0xc8007, 11}}) == TAB_RESERVED); took(0xc8008000);
    CHECK(reserve(true, 6, {good[0], {0xd1000000, 0xd1008000}}, {{0xc8003, 2}}) == TAB_RESERVED && gTaken.size() == 11); took(0xd1000000);   // another owner's: the next run
    CHECK(reserve(true, 6, good, {{0xc8003, 2}}) == TAB_E_PAGE && gTaken.size() == 3); off(TAB_E_PAGE, 2);
    {std::map<uint32_t, int> all; for (uint32_t p = 0xc8000; p < 0xc8100; ++p) all[p] = 11; CHECK(reserve(true, 6, good, all) == TAB_E_PAGE && gTaken.empty()); off(TAB_E_PAGE, 11);}
    CHECK(reserve(true, 6, good) == TAB_RESERVED); gBroken = 0xc8005000; CHECK(!buffer() && (int)native_thor_aud[TAU_BUF] == TAB_E_CONTIGUOUS && native_thor_aud[TAU_BUF_WHY] == 0x5000 && !none[0x800 / 4]);
    for (uint64_t bad : {0x1c8000000ull, 0xc8001000ull}) {gBroken = 0; gLowPa = bad; CHECK(!buffer() && (int)native_thor_aud[TAU_BUF] == TAB_E_ADDRESS && !none[0x800 / 4]);}
    const auto refusedAt = [&](uint32_t why) {CHECK((int)native_thor_aud[TAU_BUF] == TAB_E_SMMU && native_thor_aud[TAU_BUF_WHY] == why);};
    CHECK(reserve(true, 6, good) == TAB_RESERVED); memset(gRam, 0xa5, sizeof gRam);
    smmuFresh(); CHECK(buffer() && gA.shm == gRam && native_thor_aud[TAU_BUF] == TAB_READY && native_thor_aud[TAU_BUF_WHY] == 1);
    for (uint8_t b : gRam) if (b) {CHECK(!"cleared"); break;}
    // the SMMU as this Thor's registers read in round R04: 105 groups, 70 banks, 36 bits; UFS on the shared bank 69
    smmuFresh(); {uint32_t *w = mem(0x15000000, 0xd0000); w[0x20 / 4] = 0x4c017e69; w[0x24 / 4] = 0x60000046; w[0x28 / 4] = 0x5111;
        w[0x800 / 4] = 0x80000060; w[0xc00 / 4] = 69; w[(0x1000 + 4 * 69) / 4] = 0x10000; w[(0x1800 + 4 * 69) / 4] = 1;
        CHECK(buffer() && w[0x804 / 4] == 0x80001001 && w[0xc04 / 4] == 69 && w[0x80c / 4] == 0x80001061 && w[0x800 / 4] == 0x80000060 && w[0xc00 / 4] == 69);}
    smmuFresh(); CHECK(buffer() && gA.dsp == (1ull << 32 | 0xc8000000u) && native_thor_aud[TAU_SMMU] == 7);
    const uint32_t *r = mem(0x15000000, 0xd0000);
    unsigned found = 0;
    for (unsigned i = 0; i < 128; ++i) if (r[(0x800 + 4 * i) / 4]) {const uint32_t m = r[(0x800 + 4 * i) / 4]; CHECK(m == 0x80001001 || m == 0x80001081 || m == 0x80001061); ++found;}
    CHECK(found == 3 && gLocked == gUnlocked);
    CHECK(buffer());                                                       // again: reused
    smmuFresh(); mem(0x15000000, 0xd0000)[0x800 / 4] = 0x80001001; mem(0x15000000, 0xd0000)[0xc00 / 4] = 3; CHECK(!buffer()); refusedAt(0x10013);   // the stream belongs to another
    {   // Bluetooth, video and USB came first: slots 0 to 6 taken by others. 7, 8, then 10: never 9
        smmuFresh(); uint32_t *w = mem(0x15000000, 0xd0000);
        for (unsigned i = 0; i < 7; ++i) {w[(0x800 + 4 * i) / 4] = 0x80000040u + i; w[(0xc00 + 4 * i) / 4] = i;}
        CHECK(buffer() && w[(0x800 + 28) / 4] == 0x80001001 && w[(0x800 + 32) / 4] == 0x80001081 && !w[(0x800 + 36) / 4] && !w[(0xc00 + 36) / 4] && w[(0x800 + 40) / 4] == 0x80001061);
        for (unsigned i = 0; i < 7; ++i) CHECK(w[(0x800 + 4 * i) / 4] == 0x80000040u + i && w[(0xc00 + 4 * i) / 4] == i);
    }
    smmuFresh(); gLockFree = false; CHECK(!buffer() && !r[0x800 / 4]); refusedAt(2); gLockFree = true;
    // the rail: no entry, no vote
    mem(0x17a20000, 0x10000)[0] = 3u << 16;
    const QcomRscLayout l = qcom_rsc_layout(3u << 16);
    uint32_t *rsc = mem(0x17a20000, 0x10000), *idle = rsc + (0xd00 + 2 * l.tcs_stride + l.status) / 4;
    *idle = 1;
    database("ldob13", 0x41700); CHECK(audRail(nullptr) && gVotes.empty());
    database("ldob15", 0x41900); CHECK(audRail(nullptr) && gVotes.empty());   // not the address read on the Thor
    database("ldob15", 0x40b00); gLockFree = false; CHECK(audRail(nullptr) && gVotes.empty()); gLockFree = true;
    *idle = 0; CHECK(audRail(nullptr) && gVotes.empty()); *idle = 1;
    CHECK(audRail(nullptr) == 0 && gVotes.size() == 3 && native_thor_aud[TAU_RAIL] == 0xf);
    const std::vector<std::pair<uint32_t, uint32_t>> want = {{0x40b08, 7}, {0x40b00, 1800}, {0x40b04, 1}};
    CHECK(gVotes == want && gLocked == gUnlocked);
    gVotes.clear(); CHECK(audRail(nullptr) == 0 && gVotes == want);   // after an earlier, completed request
    gVotes.clear(); gAck = false; rsc[(0xd00 + 2 * l.tcs_stride + l.cmd_data + 4) / 4] = 0;
    CHECK(audRail(nullptr) && gVotes.empty() && native_thor_aud[TAU_RAIL] == 1);   // no answer to the first: the others are not sent
    printf("%s: %lu checks, %lu failures\n", failures ? "FAILED" : "PASS", checks, failures);
    return failures != 0;
}
