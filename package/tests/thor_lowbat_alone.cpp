// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorLowBat.cpp by itself: its arguments, the check, its thread and the way off, with counters for the power-off and the reboot. The test
// is the battery client; when it has nothing more to say the thread runs until its time is over. IOSleep moves the clock. With THOR_LOWBAT_NO_POFF s9u_poff_lowbat is missing from the image.
// Run by thor_adsp_start_host.sh.
#include "thor-adsp-host/kernel.h"
#include <stdarg.h>
#include <stdlib.h>
#include <functional>
#include <string>
#include <vector>
#include "ThorLowBat.cpp"
static unsigned gChecks, gFailures;
#define CHECK(x) do {++gChecks; if (!(x)) {if (++gFailures < 20) printf("FAIL line %d: %s\n", __LINE__, #x);}} while (0)
struct Over {};
static uint64_t gNow, gEnd;   // ms
static bool gNoThread;
static const char *gArgs;
static thread_continue_t gThread;
static int gOffRc, gHaltRc;
static std::vector<uint64_t> gOff, gHalt;
static std::vector<std::string> gLog;
static std::string gRowAtOff;
static uint32_t gLoggedAfter;   // the word for the row when the wait is over
static uint64_t gLogMs = 2000;         // BootLog's rounds: what a round saw at its start is on the medium when the next one starts; 0: no log
static uint32_t gLogSeq;
static bool gLogRow = true;            // the slot has room for the row
static uint64_t gLateMs;                // each sleep takes this much longer
static std::string row() {char t[400]; snprintf(t, sizeof t, THOR_LOWBAT_V_FMT, THOR_LOWBAT_V_ARGS(k)); return t;}
static void bootLog() {
    if (!gLogMs || gNow % gLogMs) return;
    thor_lowbat_log_end(k, gLogSeq); gLogSeq = thor_lowbat_log_begin(k);
    char x[400]; snprintf(x, sizeof x, THOR_LOWBAT_X_FMT, THOR_LOWBAT_X_ARGS(k));
    const std::string slot = "# slot\n" + (gLogRow ? row() + "\n" + x + "\n" : "");
    if (!thor_lowbat_log_has(slot.data(), slot.size(), gLogSeq)) gLogSeq = 0;
}
extern "C" {
int IOLog(const char *f, ...) {char t[512]; va_list a; va_start(a, f); vsnprintf(t, sizeof t, f, a); va_end(a); gLog.push_back(t); return 0;}
void IOSleep(unsigned ms) {
    CHECK(ms);
    ms += (unsigned)gLateMs;
    for (const uint64_t until = gNow + ms; gNow < until;) {
        gNow += until - gNow < 200 ? until - gNow : 200;
        if (gNow >= gEnd) throw Over();
        bootLog();
    }
}
uint64_t mach_absolute_time(void) {return gNow;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000000ull;}
kern_return_t kernel_thread_start(thread_continue_t f, void *, thread_t *) {if (gNoThread) return 5; CHECK(!gThread); gThread = f; return 0;}
void thread_deallocate(thread_t) {}
void thread_set_thread_name(thread_t, const char *) {}
thread_t current_thread(void) {return nullptr;}
boolean_t PE_parse_boot_argn(const char *name, void *to, int max) {
    const std::string all = std::string(" ") + gArgs + " ", key = std::string(" ") + name + "=";
    const size_t at = all.find(key);
    if (at == std::string::npos) return 0;
    const long long v = strtoll(all.c_str() + at + key.size(), nullptr, 0);
    memcpy(to, &v, max == 8 ? 8 : 4);
    return 1;
}
int reboot_kernel(int how, char *why) {CHECK(how == 8 && !strcmp(why, "thor-lowbat") && k[TLOW_STATE] == 5); gHalt.push_back(gNow); return gHaltRc;}
#ifndef THOR_LOWBAT_NO_POFF
int s9u_poff_lowbat(void) {gOff.push_back(gNow); gRowAtOff = row(); return gOffRc;}
#endif
}
static thor_batt_pass battery(int32_t soc, int32_t mv, int32_t usb, int32_t ma) {return {{2, 1, 1, soc, mv * 1000, ma * 1000, 0, 2500, soc * 600, 5, 5938000, 6000000, usb, 0, 0, 0, 0, 0}};}
static const thor_batt_pass kLow = battery(300, 3550, 0, -900), kHigh = battery(6000, 3900, 0, -900);
static void boot(const char *args, const std::function<void()> &client = {}, uint64_t last = 100000) {
    for (unsigned i = 0; i < TLOW_WORDS; ++i) k[i] = 0;
    gState = {}; gOn = gGo = false; gThread = nullptr;
    gOff.clear(); gHalt.clear(); gLog.clear(); gRowAtOff.clear();
    gLogSeq = 0;
    gArgs = args; gNow = 30000; gEnd = ~0ull;
    thor_lowbat_probe();
    if (client) client();
    gEnd = gNow + last;
    if (gThread) try {gThread(nullptr, 0);} catch (const Over &) {}
    gLogMs = 2000; gLogRow = true; gOffRc = gHaltRc = 0; gNoThread = false; gLateMs = 0;
}
// The client: a pass, and when it is told to, looks as often as it is told; the look with the number bad is not low (or not whole), 0: none.
static uint64_t gRow, gAfter, gLast;   // the start of the wait for the log; of look 6, the first after it; of look 7, the last
static int gLooks;
static int check(const thor_batt_pass &pass, int bad = 0, bool whole = true) {
    IOSleep(10000);
    const int next = thor_lowbat_pass(&pass, 1);
    gLooks = 0;
    if (next >= 0) return next;
    for (int gap = 0; gap >= 0;) {
        const uint64_t start = gNow;
        ++gLooks;
        if (gLooks == 6) {gAfter = start; gLoggedAfter = k[TLOW_LOGGED];}
        if (gLooks == 7) gLast = start;
        IOSleep(600);
        if (gLooks == 5) gRow = gNow;
        gap = thor_lowbat_look(gLooks == bad ? whole ? &kHigh : nullptr : &pass, start);
        CHECK(gap == (gLooks == bad || gLooks == 7 ? -1 : gLooks == 5 ? 0 : gLooks == 6 ? 5600 + (int)gLateMs : 5000));
        if (gap > 0) IOSleep((unsigned)(start + (uint64_t)gap - gNow));
    }
    return -1;
}
static void low() {(void)check(kHigh); (void)check(kLow);}
#define ON "thor-adsp=2 thor-batt=2 "
int main() {
    const char *const off[] = {"", ON, ON "thor-lowbat=0", ON "thor-lowbat=0 thor-lowbat-fake=60", ON "thor-lowbat-fake=60"};
    for (const char *args : off) {
        boot(args);
        CHECK(!gThread && gLog.empty() && !thor_lowbat_pass(&kLow, 1) && !thor_lowbat_pass(&kLow, 1));
        for (unsigned i = 0; i < TLOW_WORDS; ++i) CHECK(!k[i]);
    }
    const char *const no[] = {"thor-lowbat=2", "thor-lowbat=2 thor-adsp=2", "thor-lowbat=2 thor-batt=2", "thor-lowbat=1 thor-adsp=1 thor-batt=1", "thor-lowbat=2 thor-adsp=2 thor-batt=1", "thor-lowbat=1 thor-adsp=2 thor-batt=1", ON "thor-lowbat=3",
                              ON "thor-lowbat=4294967298", "thor-lowbat=2 thor-adsp=2 thor-batt=3", "thor-lowbat=2 thor-adsp=2 thor-batt=0"};
    for (const char *args : no) {boot(args); CHECK(!gThread && (int)k[TLOW_STATE] == -20 && gLog.size() == 1 && !thor_lowbat_pass(&kLow, 1) && !thor_lowbat_pass(&kLow, 1));}
    gNoThread = true; boot(ON "thor-lowbat=2"); CHECK((int)k[TLOW_STATE] == -9 && !gThread && !thor_lowbat_pass(&kLow, 1) && !thor_lowbat_pass(&kLow, 1));
    // 1: no thread that could power off; the end is recorded, and nothing follows it
    boot(ON "thor-lowbat=1", [] {low(); CHECK(gLooks == 7); const std::string end = row(); CHECK(!check(kLow) && !check(kHigh) && row() == end);});
    CHECK(!gThread && gOff.empty() && gHalt.empty() && k[TLOW_STATE] == 7 && k[TLOW_MODE] == 1 && k[TLOW_OFF_AT] == gRow / 1000 && gLog.size() == 3 && k[TLOW_LOGGED] == 1);   // the check, its row, its end
#ifdef THOR_LOWBAT_NO_POFF
    boot(ON "thor-lowbat=2", low);
    CHECK(gHalt.size() == 1 && gHalt[0] >= gLast + 600 && gHalt[0] <= gLast + 1600 && k[TLOW_STATE] == 6 && k[TLOW_FB_WHY] == 2);
#else
    boot(ON "thor-lowbat=2", [] {low(); const std::string end = row(); CHECK(!check(kLow) && !check(kHigh) && row() == end);}, 10000);
    CHECK(gOff.size() == 1 && gHalt.empty() && k[TLOW_STATE] == 4 && k[TLOW_LOGGED] == 1 && gLog.size() == 3 && gAfter >= gRow + 200 && gAfter <= gRow + 4200 && gLast == gAfter + 5600);
    CHECK(gLog[1].find("st=3 m=2 fake=0 n=5 why=1 pct=300 raw=300 mv=3550 ma=-900 usb=0") != std::string::npos && gRowAtOff.find("st=3 m=2 fake=0 n=7 ") != std::string::npos);
    gHaltRc = -500;   // still up 20 s after it said 0; and once is once
    boot(ON "thor-lowbat=2", low);
    CHECK(gOff.size() == 1 && gOff[0] <= gLast + 1600 && gHalt.size() == 1 && gHalt[0] == gOff[0] + 20000 && k[TLOW_STATE] == 6 && k[TLOW_FB_WHY] == 3 && (int)k[TLOW_FB_RC] == -99);
    gOffRc = -1;
    boot(ON "thor-lowbat=2", low);
    CHECK(gOff.size() == 1 && gHalt.size() == 1 && gHalt[0] == gOff[0] && (int)k[TLOW_RC] == -1 && k[TLOW_FB_WHY] == 1 && k[TLOW_STATE] == 6);
    // every look can end it, also the two after the row; the next check starts from zero and waits for a row of its own
    for (int bad = 1; bad <= 7; ++bad) for (int whole = 0; whole < 2; ++whole) {
        static int at, is; at = bad; is = whole;
        boot(ON "thor-lowbat=2", [] {(void)check(kHigh); (void)check(kLow, at, is); CHECK(gLooks == at && k[TLOW_STATE] == 1 && !k[TLOW_OFF_AT] && k[TLOW_ENDED] == (unsigned)at && !gGo); for (int i = 0; i < 20; ++i) CHECK(!check(kHigh));});
        CHECK(gOff.empty() && gHalt.empty() && k[TLOW_SEQ] == (bad >= 6 ? 1u : 0u));
        boot(ON "thor-lowbat=2", [] {(void)check(kHigh); (void)check(kLow, at, is); (void)check(kLow); CHECK(gLooks == 7);});
        CHECK(gOff.size() == 1 && k[TLOW_LOGGED] == (bad >= 6 ? 2u : 1u) && k[TLOW_SEQ] == k[TLOW_LOGGED] && gAfter >= gRow + 200);
    }
    // the wait: 10 s without a log, or when the row is not in the slot (cut, or log-power=0), or with slow rounds; not much longer when the client runs late
    const struct {uint64_t log; bool row; uint64_t late, least, most;} waits[] = {{0, true, 0, 10000, 10000}, {2000, false, 0, 10000, 10000}, {4000, true, 0, 4000, 8200}, {0, true, 3000, 10000, 13200}, {12000, true, 0, 10000, 10000}};
    for (const auto &w : waits) {
        gLogMs = w.log; gLogRow = w.row; gLateMs = w.late;
        boot(ON "thor-lowbat=2", low);
        CHECK(gOff.size() == 1 && gAfter - gRow >= w.least && gAfter - gRow <= w.most && (gLoggedAfter == 1) == (w.log == 4000));
    }
    // the fake input: only with its argument, only the decision
    const auto healthy = [] {for (int i = 0; i < 40; ++i) if (check(kHigh) < 0) return;};
    boot(ON "thor-lowbat=2 thor-lowbat-fake=300", healthy);
    CHECK(gOff.size() == 1 && gOff[0] >= 320000 && gOff[0] <= 341000 && k[TLOW_FAKE] == 300 && gRowAtOff.find(" fake=1 ") != std::string::npos && gLog[1].find(" fake=1 ") != std::string::npos && k[TLOW_MV] == 3300 && kHigh.value[TBF_VOLTAGE] == 3900000);
    const char *const real[] = {ON "thor-lowbat=2", ON "thor-lowbat=2 thor-lowbat-fake=0"};
    for (const char *args : real) {boot(args, healthy); CHECK(gOff.empty() && !k[TLOW_FAKE] && k[TLOW_MV] == 3900 && k[TLOW_STATE] == 1);}
#endif
    printf("%s: low battery thread, %u checks, %u failures\n", gFailures ? "FAIL" : "PASS", gChecks, gFailures);
    return gFailures != 0;
}
