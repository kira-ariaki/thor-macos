// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of kern.thor_usbhost: the real powerRails() and bringUpThor() (QcomDwc3.cpp) and the real worker and setter (UsbProbe.cpp), cut out
// by tools/thor-usbhost-test.py, over simulated registers. Checks which hardware each level may touch, the exact votes, and the port rule.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "QcomRpmh.h"
#include "S9uUsbRo.h"
#include "S9uUsbHost.h"
#include "ThorBatt.h"
static int bad, ran;
#define CHECK(c) do {++ran; if (!(c)) {++bad; printf("FAIL %d %s\n", __LINE__, #c);}} while (0)
static std::vector<std::string> steps;
static std::string failAt;
static bool did(const char *n) {steps.push_back(n); return failAt != n;}
static uint32_t rsc[0x4000], db[0x8000], gcc[0x7c000], window[0x400], other[0x400];
static std::vector<std::pair<uint32_t, uint32_t>> votes;
static bool irqOn = true, lockHeld, answer = true;
static unsigned unlocked, clocksSlept;
constexpr uint32_t B = 0xd00 + 2 * 672;
struct Cell {
    uint32_t *p;
    operator uint32_t() const {return *p;}
    void operator=(uint32_t v) const {
        *p = v;
        if (p < rsc || p >= rsc + 0x4000) {did("raw store"); return;}
        const uint32_t o = (uint32_t)((p - rsc) * 4);
        if (!lockHeld) ++unlocked;
        if (o == 0xd08) rsc[0xd04 / 4] &= ~v;
        if (o == B + 0x24 && v == 0x1010000) {
            votes.push_back({rsc[(B + 0x38) / 4], rsc[(B + 0x3c) / 4]});
            rsc[(B + 0x40) / 4] = answer ? 0x10100 : 0;
            if (irqOn && answer) rsc[0xd04 / 4] |= 4;
        }
    }
};
struct Va {uint32_t *b = nullptr; Cell operator[](size_t i) const {return {b + i};} explicit operator bool() const {return b;} void operator+=(size_t n) {b += n;}
           operator const volatile uint32_t *() const {return b;}};
struct IOMemoryMap {void release() {}} theMap;
struct Region {IOMemoryMap *map; Va va;};
static Region gGcc, gTcsrMap, gPhy, gScratch;
static uint32_t native_usb_stats[54];
constexpr uint64_t kCore = 0x0a600000, kAppleWindow = kCore + 0xc000, kQscratch = kCore + 0xf8800, kGcc = 0x100000, kTcsr = 0x1fd5000, kPhy = 0x088e3000,
    kRsc = 0x17a20000, kCmdDb = 0x81c60000;
constexpr uint32_t kCmdDbSize = 0x20000;
constexpr unsigned kOwnedTcs = 2;
static bool mapRegion(Region &r, uint64_t pa, uint64_t) {
    r.map = &theMap;
    r.va.b = pa == kRsc ? rsc : pa == kCmdDb ? db : pa == kGcc ? gcc : pa == kAppleWindow ? window : other;
    if (pa == kAppleWindow) did("core window");
    return true;
}
static bool sm8550_apps_smmu_lock() {return lockHeld = true;}
struct AppsSmmuLock {AppsSmmuLock() {lockHeld = true;} ~AppsSmmuLock() {lockHeld = false;} bool ready() const {return true;}};
static void *IOMallocData(size_t n) {return malloc(n);}
static void IOFreeData(void *p, size_t) {free(p);}
static bool gThorHost, gThorDp, gSuperSpeed = true, gUsbSsDisabled, gUsbHostOnly;
static bool s9uBoard() {return false;}
static void stage(int v) {native_usb_stats[0] = (uint32_t)v;}
static bool s9uSmmuLook() {return did("smmu look");}
static bool s9uSmmuIdentity() {return did("smmu entry");}
static bool gdsc(uint32_t o, unsigned) {return did(o == 0x50018 ? "gdsc phy" : o == 0x39004 ? "gdsc usb" : "gdsc ?");}
static bool clocksAndResets() {return did("clocks");}
static void phyInit() {did("phy");}
static void selectUtmiClock() {did("utmi");}
// ---- worker side ----
struct Stop {};
typedef int wait_result_t; typedef void *thread_t; typedef int OSReturn;
enum {kOSReturnSuccess = 0, kOSKextReturnStartStopError = 7, KERN_SUCCESS = 0};
static struct {const char *name;} g_kernel_kmod_info = {"kernel"};
static volatile uint32_t native_thor_batt[TBAT_WORDS];
static std::vector<std::string> args;
static bool PE_parse_boot_argn(const char *n, void *v, unsigned) {for (auto &a : args) if (a == n) {*(unsigned *)v = 1; return true;} return false;}
static unsigned threads;
static void (*body)(void *, wait_result_t);
static int kernel_thread_start(void (*f)(void *, wait_result_t), void *, thread_t *) {body = f; ++threads; return 0;}
static void thread_deallocate(thread_t) {}
static thread_t current_thread() {return nullptr;}
static void thread_terminate(thread_t) {throw Stop();}
static OSReturn OSKextLoadKextWithIdentifier(const char *n) {return did(strstr(n, "XHCI") ? "load xhci" : "load xdci") ? 0 : 1;}
static void qcom_dwc3_host_load(int) {}
struct OSMetaClass {static void *preModLoad(const char *) {return &theMap;} static int postModLoad(void *) {return 0;}};
static void qcom_dwc3_static_init() {}
static void qcom_dwc3_publish() {native_usb_stats[0] = did("publish") ? 12 : 0;}
static std::vector<bool> roles;
static void qcom_dwc3_s9u_host_role(bool on) {roles.push_back(on);}
static unsigned ticksLeft;
static void IOSleep(unsigned ms) {if (ms == S9uHostTickMs && !lockHeld && body) {if (!ticksLeft--) throw Stop();} else clocksSlept += ms;}
#include "driver.inc"
static bool qcom_dwc3_thor_bring_up(bool full) {gThorHost = true; return bringUpThor(full);}
#include "worker.inc"
static void init() {
    memset(rsc, 0, sizeof rsc); memset(db, 0, sizeof db); memset(gcc, 0, sizeof gcc); memset(native_usb_stats, 0, sizeof native_usb_stats);
    db[1] = QCOM_CMD_DB_MAGIC; db[2] = 1; db[3] = 7u << 16;
    static const struct {const char *n; uint32_t a;} e[] = {{"xo.lvl", 0x30080}, {"SN2", 0x50010}, {"ldoe1", 0x41000}, {"ldoe3", 0x41200}, {"ldob15", 0x41900}, {"ldob5", 0x40f00}, {"ldof3", 0x42200}};
    for (unsigned i = 0; i < 7; ++i) {memcpy(db + 36 + 6 * i, e[i].n, strlen(e[i].n)); db[40 + 6 * i] = e[i].a;}
    rsc[0] = 3u << 16; rsc[(B + 0x28) / 4] = 1; rsc[0xd00 / 4] = irqOn ? 4 : 0;
    window[0x120 / 4] = 0x33313130; steps.clear(); votes.clear(); failAt.clear(); gThorHost = true; gGcc = {}; unlocked = 0; body = nullptr; answer = true;
}
static bool has(const char *n) {for (auto &s : steps) if (s == n) return true; return false;}
static void fresh() {init(); thorUsbLevel = thorUsbStarted = 0; memset((void *)native_thor_usbh, 0, sizeof native_thor_usbh); memset((void *)native_thor_batt, 0, sizeof native_thor_batt);
                     roles.clear(); args.clear(); threads = 0;}
static void online(int v) {native_thor_batt[TBAT_COMPLETE] = 1; native_thor_batt[TBAT_VALID] = v < 0 ? 0 : 1u << TBF_USB_ONLINE; native_thor_batt[(unsigned)TBAT_VALUE + (unsigned)TBF_USB_ONLINE] = v > 0;}
static bool run(unsigned ticks) {ticksLeft = ticks; auto f = thorUsbWorker; body = f; try {f(nullptr, 0);} catch (Stop) {} return true;}
int main() {
    const std::vector<std::pair<uint32_t, uint32_t>> want = {{0x41008, 7}, {0x41000, 880}, {0x41004, 1}, {0x41208, 7}, {0x41200, 1200}, {0x41204, 1}, {0x41908, 7}, {0x41900, 1800},
        {0x41904, 1}, {0x40f08, 7}, {0x40f00, 3104}, {0x40f04, 1}, {0x30080, 3}, {0x50010, 3u << 29 | 0x400 << 14 | 0x400}};
    for (int irq = 1; irq >= 0; --irq) {irqOn = irq; init(); CHECK(powerRails()); CHECK(votes == want); CHECK(!unlocked);}   // device tree values, nothing else
    init(); irqOn = false; rsc[0xd00 / 4] = 0; answer = false; CHECK(!powerRails()); CHECK(votes.size() == 1);               // no answer: one request, then stop
    irqOn = true; init(); rsc[(B + 0x2c) / 4] = 1; CHECK(!powerRails()); CHECK(votes.empty());                               // TCS in use by somebody
    init(); memset(db + 54, 0, 8); CHECK(!powerRails()); for (auto &v : votes) CHECK(v.first == 0x41000 || v.first == 0x41004 || v.first == 0x41008);
    init(); gThorDp = true; CHECK(powerRails()); gThorDp = false; CHECK(votes.size() == 17 && votes[13].second == 880);   // L3F for the screen: 880, not 912
    // level 1: no vote, no store, no controller register
    init(); CHECK(bringUpThor(false)); CHECK(votes.empty() && steps == std::vector<std::string>{"smmu look"});
    // level 2: order, and every failure stops there
    const std::vector<std::string> order = {"smmu look", "gdsc phy", "gdsc usb", "clocks", "smmu entry", "phy", "utmi", "core window"};
    init(); CHECK(bringUpThor(true)); CHECK(steps == order && votes.size() == 14); CHECK(!gSuperSpeed && gUsbSsDisabled && gUsbHostOnly);
    for (const char *f : {"smmu look", "gdsc phy", "gdsc usb", "clocks", "smmu entry"}) {
        init(); failAt = f; CHECK(!bringUpThor(true)); CHECK(steps.back() == f); CHECK((int)native_usb_stats[0] < 0);
        if (failAt == "smmu look") CHECK(votes.empty());
    }
    init(); window[0x120 / 4] = 0; CHECK(!bringUpThor(true));
    // the switch
    fresh(); CHECK(thor_usbhost_set(4) == 22 && thor_usbhost_set(-1) == 22); CHECK(thor_usbhost_set(3) == 45 && !threads);   // port unknown
    args = {"usb"}; CHECK(thor_usbhost_set(1) == 45); args = {"s9udev"}; CHECK(thor_usbhost_set(1) == 45 && !threads); args.clear();
    CHECK(thor_usbhost_set(0) == 0 && !threads);
    CHECK(thor_usbhost_set(1) == 0 && thor_usbhost_set(1) == 0 && threads == 1); run(100); CHECK(steps.size() == 1 && votes.empty() && roles.empty() && native_thor_usbh[0] == 1);
    fresh(); online(1); thor_usbhost_set(2); run(100); CHECK(steps.size() == 9 && !has("load xhci") && roles.empty() && native_thor_usbh[0] == 2);
    fresh(); online(0); CHECK(thor_usbhost_set(3) == 0); run(400); CHECK(has("publish") && roles.empty());                      // nothing on the port: no host role
    fresh(); online(1); thor_usbhost_set(3); run(2); CHECK(roles.empty()); run(20); CHECK(roles == std::vector<bool>{true});
    fresh(); online(1); thor_usbhost_set(3); run(100); CHECK((roles == std::vector<bool>{true, false}) && native_thor_usbh[2] == S9uHostGaveUp);   // charger or Mac
    fresh(); online(1); thor_usbhost_set(3); for (int i = 0; i < 3; ++i) {run(30); online(-1);} CHECK(roles.size() >= 1 && roles[0]);
    fresh(); failAt = "clocks"; online(1); thor_usbhost_set(3); run(100); CHECK((int)native_thor_usbh[0] == -2 && roles.empty() && !has("publish")); CHECK(thor_usbhost_set(3) == 5);
    fresh(); failAt = "publish"; online(1); thor_usbhost_set(3); run(100); CHECK((int)native_thor_usbh[0] == -7 && roles.empty());
    printf("thor-usbhost: %d checks, %d failed\n", ran, bad);
    return bad != 0;
}
