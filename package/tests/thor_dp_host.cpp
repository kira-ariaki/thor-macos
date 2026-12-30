// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of thor-dp: the real ShengDp.cpp (register access routed here by tools/thor-dp-test.py) over simulated registers with a screen that
// answers on AUX, and the pure rules of ThorDp.h. One process per level: thor_dp_host LEVEL. No timing, no analogue behaviour.
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>
static int bad, ran;
#define CHECK(c) do {++ran; if (!(c)) {++bad; printf("FAIL %d %s\n", __LINE__, #c);}} while (0)
static unsigned level, maps, loops;
static bool screen = true, noLock; static unsigned topRate; static void (*tick)();
static std::map<uint64_t, uint32_t> reg;
static std::vector<std::pair<uint64_t, uint32_t>> writes;
static uint8_t edid[128], auxHdr[20], auxOut[16];
static unsigned auxN, auxRead;
constexpr uint64_t AHB = 0xae90000, AUX = 0xae90200, LNK = 0xae90400, PHY = 0x88e8000, DPU = 0xae00000;
static void aux(uint32_t tc) {
    const bool rd = auxHdr[0] & 0x10, i2c = tc & 0x100; const uint32_t a = (auxHdr[0] & 15u) << 16 | auxHdr[1] << 8 | auxHdr[2];
    static unsigned at; memset(auxOut, 0, sizeof auxOut); auxRead = 0;
    if (!screen) {reg[AHB + 0x20] = 1u << 9; return;}
    if (i2c && a == 0x50) {if (rd) {memcpy(auxOut, edid + at % 128, 16);} else at = auxHdr[4];}
    if (!i2c && rd && a == 0) {const uint8_t d[] = {0x14, 0x1e, 0xc4, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; memcpy(auxOut, d, 16);}   // offers 8.1 Gbit/s x 4
    if (!i2c && !rd && a == 0x100 && auxHdr[4] > topRate) topRate = auxHdr[4];
    if (!i2c && rd && a == 0x200) auxOut[0] = 0x41;
    if (!i2c && rd && a == 0x202) {auxOut[0] = auxOut[1] = noLock ? 0 : 0x77; auxOut[2] = 1;}
    reg[AHB + 0x20] = 1u << 3;
}
static uint32_t simRd(uint64_t a) {
    if (a == AUX + 0x34) {const unsigned i = auxRead++; return i && i <= 16 ? (uint32_t)auxOut[i - 1] << 8 : 0;}
    if (a == LNK + 0x40) return ~0u;
    return reg[a];
}
static void simWr(uint64_t a, uint32_t v) {
    writes.push_back({a, v});
    if (a == AHB + 0x20) {reg[a] = 0; return;}
    if (a == AUX + 0x34) {if (v >> 31) auxN = 0; if (auxN < 20) auxHdr[auxN++] = v >> 8; return;}
    if (a == AUX + 0x38 && (v & 0x200)) aux(v);
    if (a == 0xaf08170 || a == 0xaf0818c || a == 0xaf081bc) v &= ~1u;                      // RCG update done
    if (a == 0xf10b004 || a == 0xf18c004 || a == 0xf18d004) v |= (v >> 1) & 1u;
    reg[a] = v;
}
struct IOMemoryMap {uint64_t pa; uint64_t getVirtualAddress() {return pa;} void release() {delete this;}};
struct IODeviceMemory {uint64_t pa; static IODeviceMemory *withRange(uint64_t p, uint64_t) {++maps; return new IODeviceMemory{p};}
                       IOMemoryMap *map(unsigned) {return new IOMemoryMap{pa};} void release() {delete this;}};
enum {kIOMapAnywhere = 1, kIOMapInhibitCache = 2, KERN_SUCCESS = 0};
struct IOLock {int held;}; typedef void *thread_t; typedef int wait_result_t;
struct Stop {};
static IOLock *IOLockAlloc() {return new IOLock{0};}
static void IOLockLock(IOLock *l) {if (l->held++) {printf("lock taken twice\n"); exit(1);}}
static void IOLockUnlock(IOLock *l) {if (l->held-- != 1) {printf("lock not held\n"); exit(1);}}
static void *IOMallocData(size_t n) {return malloc(n);}
static void IOFreeData(void *p, size_t) {free(p);}
static void IOLog(const char *, ...) {}
static void IODelay(unsigned) {}
static void IOSleep(unsigned ms) {if (ms == 1000 && tick) tick(); if (ms >= 100 && !loops--) throw Stop();}
static thread_t current_thread() {return nullptr;}
static void thread_set_thread_name(thread_t, const char *) {}
static void thread_deallocate(thread_t) {}
static std::vector<void (*)(void *, wait_result_t)> threads; static void *threadArg;
static int kernel_thread_start(void (*f)(void *, wait_result_t), void *a, thread_t *t) {threads.push_back(f); threadArg = a; *t = &maps; return 0;}
static bool PE_parse_boot_argn(const char *n, void *v, unsigned) {if (strcmp(n, "thor-dp") || !level) return false; *(unsigned *)v = level; return true;}
#include "dp.inc"
extern "C" {volatile uint32_t native_thor_batt[TBAT_WORDS], native_thor_usbh[5];}
static int qmpOn = -1; static bool qmpRev;
extern "C" int qcom_qmp_set_dp_mode(bool on, bool four, bool rev) {CHECK(!four || !on); qmpOn = on; qmpRev = rev; return 0;}
extern "C" int qcom_ps5169_set_mode(uint8_t, bool, uint16_t *) {CHECK(!"retimer on Thor"); return 0;}
extern "C" int sheng_i2c_hub2_xfer(uint8_t, uint8_t, uint8_t *, int) {CHECK(!"I2C on Thor"); return 0;}
static bool shown; static unsigned plugs, unplugs;
static void hot(bool on, void *) {
    if (on) {++plugs; ShengDpTiming m; CHECK(sheng_dp_get_active_mode(&m) && m.h_active == 1920 && m.v_active == 1080 && m.pixel_clock_khz == 148500);
             shown = sheng_dp_dpu_start(&m, 0xb7000000u, 7680, true);}
    else {++unplugs; sheng_dp_dpu_stop(); shown = false;}
}
static void turn(unsigned f, unsigned n) {loops = n; try {threads[f](threadArg, 0);} catch (Stop) {}}
static unsigned second;
static void both() {   // the port watcher's second: the worker runs, then the script
    const unsigned keep = loops; turn(0, 3); loops = keep;
    if (++second == 8) CHECK(sheng_dp_is_ready() == (level >= 3) && shown == (level == 4));
    if (second == 8) thor_dp_set(0);
}
static bool in(uint64_t a, uint64_t b, uint64_t n) {return a >= b && a < b + n;}
static bool allowed(uint64_t a) {   // every store of the DisplayPort path on Thor
    if (a == 0xf18c000 || a == 0xf18c004 || a == 0xf18d000 || a == 0xf18d004) return level >= 2;
    if (in(a, PHY, 0x3000) || in(a, AHB, 0x400) || a == 0xaf08058 || in(a, 0xaf081bc, 8)) return level >= 2;
    if (in(a, LNK, 0x1000) || a == 0xaf08040 || a == 0xaf08048 || a == 0xaf08050 || in(a, 0xaf08170, 8) || in(a, 0xaf0818c, 20)) return level >= 3;
    return level >= 4 && (in(a, DPU + 0x18000, 0x1000) || in(a, DPU + 0x2d000, 0x344) || in(a, DPU + 0x35000, 0x300) || in(a, DPU + 0x49000, 0x100) ||
                          in(a, DPU + 0x51000, 8) || in(a, DPU + 0x6e000, 0x100));
}
static void le64(uint8_t *p, uint64_t v) {for (unsigned i = 0; i < 8; ++i) p[i] = v >> (8 * i);}
static void pure() {
    CHECK(thor_dp_pin_ok(0x3c0) && thor_dp_pin_ok(1) && !thor_dp_pin_ok(0x204) && !thor_dp_pin_ok(0x201) && !thor_dp_pin_ok(8));
    uint8_t o[32] = {}, k[16]; le64(o + 16, 0xa851c000); le64(o + 24, 0xfae4000); le64(k, 0xb7000000); le64(k + 8, 0x1000000);
    const uint64_t W = 0x8c0004000, S = 0x272000000;
    CHECK(!thor_dp_fb_why(o, 32, k, 16, 0xa8000000, 0x51c000, W, S));
    CHECK(thor_dp_fb_why(o, 16, k, 16, 0, 0, W, S) == 1); CHECK(thor_dp_fb_why(nullptr, 0, k, 16, 0, 0, W, S) == 1);
    CHECK(thor_dp_fb_why(o, 32, k, 0, 0, 0, W, S) == 2); CHECK(thor_dp_fb_why(o, 32, k, 16, 0xb7ff0000, 0x51c000, W, S) == 3);
    CHECK(thor_dp_fb_why(o, 32, k, 16, 0, 0, 0xb0000000, S) == 4); CHECK(thor_dp_fb_why(o, 32, k, 16, 0, 0, 0, 0) == 4);
    le64(o + 24, 0xeae4000); CHECK(thor_dp_fb_why(o, 32, k, 16, 0, 0, W, S) == 1);          // ends inside our range
    thor_dp_port p = {}; CHECK(thor_dp_step(&p, 0, 1, 0) == 0 && thor_dp_step(&p, 1, 0, 0) == 0); CHECK(thor_dp_step(&p, 1, 1, 0) == THOR_DP_PLUG);
    unsigned tries = 1; for (unsigned s = 0; s < 600; ++s) tries += thor_dp_step(&p, 1, 1, 0) == THOR_DP_PLUG;
    CHECK(tries >= 10 && tries <= 20);                                                      // nobody there: no busy loop, never given up
    p = {}; thor_dp_step(&p, 1, 1, 0); for (unsigned s = 0; s < 100; ++s) CHECK(!thor_dp_step(&p, 1, 1, 1));
    CHECK(!thor_dp_step(&p, 1, 1, 0) && !thor_dp_step(&p, 1, 1, 0) && thor_dp_step(&p, 1, 1, 0) == THOR_DP_UNPLUG);
    p = {}; thor_dp_step(&p, 1, 1, 0); CHECK(thor_dp_step(&p, 0, 1, 1) == THOR_DP_UNPLUG);
}
int main(int argc, char **argv) {
    level = argc > 1 ? atoi(argv[1]) : 0; const int variant = argc > 2 ? atoi(argv[2]) : 0;   // 1 reversed plug, 2 DPU path used, 3 pin used, 4 no screen
    const uint8_t dtd4k[18] = {0x4d, 0xd0, 0x00, 0xa0, 0xf0, 0x70, 0x3e, 0x80, 0x30, 0x20, 0x35, 0, 0x55, 0x50, 0x21, 0, 0, 0x1a};
    const uint8_t head[8] = {0, 255, 255, 255, 255, 255, 255, 0}; memcpy(edid, head, 8); memcpy(edid + 54, dtd4k, 18);
    uint8_t sum = 0; for (unsigned i = 0; i < 127; ++i) sum += edid[i]; edid[127] = -sum;
    reg[0xaf09000] = 0x80000000u; reg[PHY + SHENG_QMP_DP_SERDES_OFF + SHENG_QMP_SERDES_C_READY_STATUS] = 3; reg[PHY + SHENG_QMP_DP_SERDES_OFF + SHENG_QMP_SERDES_CMN_STATUS] = 3;
    reg[PHY + SHENG_QMP_DP_PHY_OFF + SHENG_QMP_DP_PHY_STATUS] = 3; reg[0xf10b000] = 1; reg[0xf18c000] = 0x3c0; reg[0xf18d000] = 0x3c0;
    reg[DPU + 0x160f4] = 4; reg[DPU + 0x170f4] = 2; reg[DPU + 0x170fc] = 1;                 // both panels lit
    if (variant == 1) reg[0xf10b004] = 1;
    if (variant == 2) reg[DPU + 0x180f4] = 1;
    if (variant == 3) reg[0xf18d000] = 0x208;
    if (variant == 4) screen = false;
    if (variant == 6) noLock = true;
    if (variant == 5) reg[0xaf09000] = 0;
    pure();
    sheng_dp_probe();
    if (!level) {CHECK(!maps && threads.empty() && writes.empty() && thor_dp_set(1) == 45); printf("level 0: %d checks, %d failed\n", ran, bad); return bad != 0;}
    CHECK(threads.size() == (level > 1 ? 2u : 1u)); sheng_dp_set_hotplug_cb(hot, nullptr);
    if (level > 1) {CHECK(thor_dp_set(1) == 6); turn(1, 20); turn(0, 5); CHECK(!maps && writes.empty()); native_thor_usbh[0] = 2;}
    CHECK(thor_dp_set(2) == 22 && thor_dp_set(1) == 0);
    if (level > 1) turn(1, 0);
    turn(0, 3);
    for (auto &w : writes) if (!allowed(w.first)) {CHECK(!"store outside the list"); printf("  %llx = %x\n", (unsigned long long)w.first, w.second); break;}
    char text[4096]; sheng_dp_format_report(text, sizeof text);
    if (level == 1) {CHECK(writes.empty() && maps && strstr(text, "dpu=80")); printf("level 1: %d checks, %d failed\n", ran, bad); return bad != 0;}
    if (variant == 3 || variant == 5) {CHECK(qmpOn != 1 && !plugs); if (variant == 3) CHECK(writes.empty());}
    else if (variant == 4) {CHECK(qmpOn == 1 && !plugs && !strstr(text, "edid=1"));}
    else if (variant == 6) CHECK(!plugs && topRate == 0x0a);                              // training fails: no step above 2.7 Gbit/s
    else {
        CHECK(qmpOn == 1 && qmpRev == (variant == 1)); CHECK(((reg[0xf18d004] >> 1) & 1u) == (variant == 1) && !(reg[0xf18c004] & 2u));
        ShengDpTiming m[16]; CHECK(sheng_dp_get_modes(m, 16) == 1 && m[0].h_active == 1920);   // 3840x2160 is over the limits
        CHECK(sheng_dp_is_ready() == (level >= 3)); CHECK(plugs == (level == 4));
        if (level >= 3) CHECK(sheng_dp_max_pclk_khz() >= 148500 && gDp->snap.link_rate_khz == 270000 && gDp->snap.link_lanes == 2);
        CHECK(shown == (level == 4 && variant != 2));
        if (variant == 2) for (auto &w : writes) CHECK(!in(w.first, DPU, 0x80000));
        if (shown) {
            CHECK(reg[DPU + 0x180f4] == 1 && reg[DPU + 0x180fc] == 0x10 && reg[DPU + 0x35000] == 1 && reg[DPU + 0x2d014] == 0xb7000000u);
            CHECK(sheng_dp_dpu_flip(0xb7800000u, 7680, 1920, 1080, false) && reg[DPU + 0x2d014] == 0xb7800000u);
        }
        if (variant != 2) {                                                                    // on, then off: everything goes down again
            tick = both; turn(1, 12); tick = nullptr;
            CHECK(second >= 10 && qmpOn == 0 && !shown && unplugs == plugs && !sheng_dp_is_ready() && (reg[0xf18c004] & 2u));
            if (level == 4) CHECK(reg[DPU + 0x35000] == 0 && reg[DPU + 0x180f4] == 0 && reg[DPU + 0x180fc] == 0);
        }
        for (auto &w : writes) CHECK(allowed(w.first));
    }
    CHECK(reg[DPU + 0x160f4] == 4 && reg[DPU + 0x170f4] == 2 && reg[DPU + 0x170fc] == 1);
    printf("level %u variant %d: %d checks, %d failed\n", level, variant, ran, bad);
    return bad != 0;
}
