// SPDX-License-Identifier: BSD-2-Clause-Patent
// Panel brightness for S9U (Galaxy Tab S9 Ultra, adapt1 / B4b78; boot argument backlight=1, started by BacklightProbe.cpp). The panel is
// the ana38407 OLED on DSI0 (command mode, 4 lanes, DSC): there is no backlight chip. Brightness is the DCS long write 0x51 with an
// 11-bit level, high byte first, sent in high-speed mode, as Linux panel-samsung-ana38407.c ana38407_write_brightness_locked does. The
// boot loader leaves DSI0 running (PHY PLL locked, controller in command mode, MDP INTF1 autorefresh driving frames); this file sends
// that one packet through the controller's command DMA (S9uDsiCmd.h: Linux dsi_host.c dsi_cmd_dma_add / dsi_cmd_dma_tx layout) and
// touches nothing else: no PHY, clock, MDP, GPIO, rail or panel reset. The 8-byte packet sits in one page below 4 GiB (the display
// SMMU streams are in bypass, measured), cleaned from the cache before each trigger. TRIG_CTRL gets DMA_TRIGGER = SW and
// BLOCK_DMA_WITHIN_FRAME (the packet goes between frames) and CMD_DMA_CTRL loses LOW_POWER, both only for the send: the boot loader's
// values come back when CMD_DMA_DONE is seen or after a 50 ms deadline. Three timeouts in a row stop the sends (stage -9). INTR_CTRL's
// mask bits are left as the boot loader set them (no interrupt is attached); if the done bit only latches with its mask set, the row shows
// tmo with STATUS0 not busy and the visible sweep still tells whether the packets arrived.
// s9oled: 1 reads the controller and stops (nothing published, nothing written), 2 (default) publishes and sends on request, 3 adds a
// sweep at 300 s uptime (0x7ff, 0x200, 0x7ff, 3 s each, then back to the published level) for a person to see.
// The service surface (ShengBacklight answering AppleARMBacklight, IODisplayParameters, calibration, setProperties, the fade) is
// upstream sheng package/AppleARMBacklight.cpp; the sandbox grant for backboardd, WindowServer and corebrightnessd and
// force-brightness-control are upstream UniXNU-sheng #146 (5b83cb72).
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <kern/startup.h>
#include "ShengPowerPolicy.h"
#include "S9uDsiCmd.h"
#include "S9uDisp.h"   // syssleep1 (ss1a): panel off / on and the power-mode read, s9disp=1|2 only
#include "S9uPwr.h"    // ss2: s9u_self_ms (s9dispself), the S9U_PW_* slots of kern.s9u_pwr
#include <sys/sysctl.h>
#include <sys/errno.h>

// adapt3: XNU arm64 (osfmk). The loader's runs of free DRAM outside the kernel's span (all below 4 GiB on S9U), the call that
// makes one of their pages a kernel page (mapped in the physical aperture, read probed, marked; ml_adopt_outside_memory skips a
// marked page), and the aperture address of a physical one. kvtophys checks that the address the CPU writes is the one the
// controller reads.
extern "C" bool arm_vm_outside_range(unsigned int index, uint64_t *base, uint64_t *end);
extern "C" int pmap_adopt_outside_page(unsigned int pn);
extern "C" vm_offset_t phystokv(uint64_t pa);
extern "C" uint64_t kvtophys(vm_offset_t va);

// native_backlight_stats (BacklightProbe.cpp, BootLog "L" rows): [0] stage, as native_oled_stats[0]; [1] brightness requests; [2] last
// level the panel acknowledged by CMD_DMA_DONE; [9] last error. The rest stay 0 (they were upstream's I2C engines).
extern "C" {extern volatile int32_t native_backlight_stats[16];}
// The last brightness asked for: [0] level, [1] fade in milliseconds; [2] request timer runs, [3] fades begun from a request.
extern "C" {volatile int32_t native_backlight_request[6];}
// No discrete BL_EN devices: report gate disabled to BootDiagExport.
extern "C" {volatile uint32_t native_backlight_bl_en[6];}
extern "C" void sheng_als_notify_manual(int32_t nits_16_16) __attribute__((weak_import));
extern "C" void sheng_als_notify_display(int active) __attribute__((weak_import));
// BootLog "[s9u oled]": [0] stage (1 mapped, 2 controller usable, 3 published, 4 published as AppleARMBacklight, 5 read only (s9oled=1),
// negative: the step that failed, -9 sends stopped after timeouts), [1] VERSION, [2] CTRL, [3] TRIG_CTRL, [4] CMD_DMA_CTRL, [5] INTR_CTRL,
// [6] STATUS0, all at start ([6] again at the last timeout); [7] packet page physical address (low word), [8] sends, [9] CMD_DMA_DONE seen, [10] timeouts, [11] last level
// sent, [12] ACK_ERR_STATUS after the last send, [13] TIMEOUT_STATUS (low half) | DLN0_PHY_ERR << 16 after it, [14] sweep step,
// [15] sends put off because the command DMA was busy, [16] 6G_HW_VERSION (window offset 0, read at start; adapt2).
// adapt3, the packet page: [17] source (1 the page reserved at early boot, 2 an IOBMD page, 0 none), [18] its physical address
// high word ([7] the low word), [19] contiguous length from the packet start, [20] s9u_dsi_dma_page_check bits, [21] the early
// reservation (1 ours; 0 never ran or backlight off; -2 s9oled not 2/3; -3 no outside run with a whole page below 4 GiB; 100 +
// pmap_adopt_outside_page result when it refused), [22] IOBMD pages tried, [23] the error of the failing step (fail()).
extern "C" {volatile int32_t native_oled_stats[24];}
// daily3c: [0] brightness sends with target 0 (they go out as 1, s9u_oled_clamp), [1] kicks that found that clamped level already
// written while target differed (each one a resend the B4b126 guard made: B4b124 / B4b128, ~230 packets/s); [2] [3] 0. BootLog
// "[s9u oledz] v1".
extern "C" {volatile int32_t native_oled_zero[4];}
// syssleep1 (ss1a): the panel off / on path (S9uDisp.h S9U_DC_* slots; BootLog "[s9u disp] v1", kern.s9u_disp). Zero, and no row, without
// s9disp=1|2. The synthetic Power press of kern.s9u_dispw=9 (bt=2 only) goes through ButtonProbe.cpp's sink (no PMIC access).
extern "C" {volatile int32_t native_s9u_disp[S9U_DC_SLOTS];}   // ss1b: 40 slots (br0 / br1 added)
extern "C" bool sheng_buttons_press(uint32_t mask, uint32_t ms);
// ss2: ButtonProbe.cpp, s9pwr=1: the Power key / lid counters (read for kern.s9u_pwr) and the test lid edge (kern.s9u_dispw=3 / 4).
extern "C" {extern volatile int32_t native_s9u_pwr[S9U_PW_SLOTS];}
extern "C" bool sheng_lid_inject(int closed);
extern "C" {
int thor_panel_bright_on(void) __attribute__((weak_import));                       // ThorPanel.cpp, thor-pwr>=3: the AYN Thor's panels
void thor_panel_bright(uint32_t value, uint32_t max) __attribute__((weak_import));
void thor_panel_os_dark(int dark) __attribute__((weak_import));
}

namespace {
// The range CoreBrightness works in (upstream's). The panel's luminance has not been measured: these set the slider's scale.
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
constexpr uint32_t kMinNits = 1, kMinMilliNits = 1355;
constexpr uint32_t kMidNits = 114, kMaxNits = 500;
#else
constexpr uint32_t kMinNits = 2;
constexpr uint32_t kMidNits = 140, kMaxNits = 500;
#endif
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#ifdef __APPLE__
#define SHENG_BL_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define SHENG_BL_RO_CONST
#endif
// CoreBrightness slider samples in signed 16.16 nits, not panel drive codes.
static const int32_t kMacMarketingTable[17] SHENG_BL_RO_CONST = {
    0x00015ae1, 0x0001f646, 0x0002d53f, 0x00041a5e,
    0x0005f127, 0x0008947b, 0x000c6d50, 0x0011ff3b,
    0x001a10e5, 0x0025a2d1, 0x0036824e, 0x004ef1aa,
    0x0071fcee, 0x00a516c9, 0x00ef18d5, 0x01593ba6,
    (int32_t)(kMaxNits << 16),
};
#endif
constexpr uint32_t kMaxLevel = S9U_OLED_MAX, kStepMs = 16, kPollMs = 1, kDoneMs = 50, kMaxTimeoutsInRow = 3;
constexpr uint32_t kSweepAtMs = 300000, kSweepStepMs = 3000;
constexpr uint32_t kSweepLevels[3] = {0x7ff, 0x200, 0x7ff};

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gDsi;
IOBufferMemoryDescriptor *gPage;
uint8_t *gPacket;
uint64_t gPacketPa;
// The page sheng_backlight_reserve took at early boot (0 if none): physical and aperture address.
uint64_t gReservedPa;
uint8_t *gReservedVa;
constexpr uint32_t kPageTries = 32;
// The newest brightness asked for: goal << 16 | fade milliseconds, with bit 63 set while the work loop has not taken it.
volatile uint64_t gRequest;
bool gThor;   // the levels go to ThorPanel.cpp, linear in light; no DSI window, packet or page of this file is used
// syssleep1: the display state machine (work loop only), the asks from other threads, the bt=2 press switch.
s9u_disp gDisp;
volatile uint32_t gDispAsk;   // the newest ask from another thread (0 none), taken by dispFired
volatile uint32_t gDispDark;   // ss1b: 1 after a brightness of zero nits or less, 0 after a non-zero one (s9u_disp_dark_ask)
uint32_t gDispPress;
constexpr uint32_t kDispBusyPolls = 500;   // ~0.5 s of 1 ms polls
uint32_t gSelfMs = S9U_DISP_SELFON_MS;   // ss2: the self-on wait; s9dispself=<s> sets it (0: never), absent leaves ss1a's 120 s
uint32_t gPwrOn;   // ss2: s9pwr=1 (with s9disp): kern.s9u_pwr registered, kern.s9u_dispw takes 3 / 4
constexpr uint32_t kPressMask = 1u << 1, kPressMs = 500;   // ButtonProbe.cpp kReportPower; past loginwindow's 350 ms debounce

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t dsiRd(uint32_t reg) {return gDsi.va[(S9U_DSI_IO + reg) / 4];}
// s9u_dsi_probe reader: window offsets (6G_HW_VERSION at 0 sits before the shifted registers).
uint32_t winRd(void *, uint32_t offset) {return gDsi.va[offset / 4];}
void dsiWr(uint32_t reg, uint32_t value) {gDsi.va[(S9U_DSI_IO + reg) / 4] = value; __asm__ volatile("dsb sy" ::: "memory");}
void fail(int step, int error) {native_backlight_stats[9] = error; native_oled_stats[23] = error; native_backlight_stats[0] = -step; native_oled_stats[0] = -step;}
void stage(int value) {native_oled_stats[0] = value; native_backlight_stats[0] = value;}
void bump(int index) {native_backlight_stats[index] = native_backlight_stats[index] + 1;}
void obump(int index) {native_oled_stats[index] = native_oled_stats[index] + 1;}
// The controller fetches the packet from memory: clean it to the point of coherency first (the page is cached).
void cacheClean(const void *p, size_t len) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1), end = reinterpret_cast<uintptr_t>(p) + len; a < end; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}
}  // namespace

class ShengBacklight : public IOService {
    OSDeclareDefaultStructors(ShengBacklight)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr, *tick = nullptr, *request = nullptr, *sweep = nullptr;
    IOTimerEventSource *disp = nullptr, *selfon = nullptr;   // syssleep1: created only with s9disp=1|2
    bool dispBusy = false;
    uint32_t dispSavedTrig = 0, dispSavedDma = 0;
    int32_t selfonFor = -1;
    uint32_t dispBusyPolls = 0;   // polls of STATUS0 busy before the current display packet; past kDispBusyPolls the packet counts as timed out
    uint64_t dispDeadline = 0;
    s9u_act act = {};
    uint32_t level = 0, from = 0, to = 0, target = 0, sending = 0, savedTrig = 0, savedDma = 0, timeoutsInRow = 0, sweepStep = 0;
    int32_t written = -1;
    uint64_t start = 0, period = 0, deadline = 0;
    bool hasRequest = false;
    bool published = false, busy = false, usable = false;

    static uint64_t now() {return mach_absolute_time();}
    static uint64_t after(uint32_t ms) {uint64_t delta = 0; nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &delta); return now() + delta;}

    // Sends the newest level when the controller is free; the tick timer watches for CMD_DMA_DONE.
    void kick() {
        if (!usable || busy || written == (int32_t)target) return;
        if (gThor) {
            written = (int32_t)target;
            if (target) thor_panel_bright(target, kMaxLevel);   // 0: display sleep, handed over by queueBrightness
            native_backlight_stats[2] = (int32_t)target;
            return;
        }
        if (s9u_disp_holds(&gDisp) || dispBusy) return;   // syssleep1: never with s9disp unset (mode 0)
        // daily3c: written holds the clamped level (finish), so target 0 compared unequal forever and every CMD_DMA_DONE sent 1 again.
        const uint32_t value = s9u_oled_clamp(target);
        if (written == (int32_t)value) {native_oled_zero[1] = native_oled_zero[1] + 1; return;}
        if (dsiRd(S9U_DSI_STATUS0) & S9U_DSI_STATUS0_DMA_BUSY) {obump(15); tick->setTimeoutMS(kPollMs); return;}
        if (target == 0) native_oled_zero[0] = native_oled_zero[0] + 1;
        const uint32_t len = s9u_dsi_brightness_packet(gPacket, value);
        cacheClean(gPacket, len);
        const uint32_t intr = dsiRd(S9U_DSI_INTR_CTRL);
        if (intr & S9U_DSI_IRQ_DMA_DONE) dsiWr(S9U_DSI_INTR_CTRL, s9u_dsi_intr_ack_dma(intr));
        savedDma = dsiRd(S9U_DSI_CMD_DMA_CTRL);
        savedTrig = dsiRd(S9U_DSI_TRIG_CTRL);
        dsiWr(S9U_DSI_CMD_DMA_CTRL, s9u_dsi_dma_ctrl_for_send(savedDma));
        dsiWr(S9U_DSI_TRIG_CTRL, s9u_dsi_trig_for_send(savedTrig));
        dsiWr(S9U_DSI_DMA_BASE, (uint32_t)gPacketPa);
        dsiWr(S9U_DSI_DMA_LEN, len);
        dsiWr(S9U_DSI_TRIG_DMA, 1);
        sending = value;
        busy = true;
        deadline = after(kDoneMs);
        obump(8);
        native_oled_stats[11] = (int32_t)value;
        tick->setTimeoutMS(kPollMs);
    }
    void finish(bool done) {
        dsiWr(S9U_DSI_TRIG_CTRL, savedTrig);
        dsiWr(S9U_DSI_CMD_DMA_CTRL, savedDma);
        native_oled_stats[12] = (int32_t)dsiRd(S9U_DSI_ACK_ERR);
        native_oled_stats[13] = (int32_t)((dsiRd(S9U_DSI_TIMEOUT) & 0xffff) | dsiRd(S9U_DSI_PHY_ERR) << 16);
        busy = false;
        written = (int32_t)sending;   // a level that timed out is not sent again until a newer one is asked for
        if (done) {obump(9); timeoutsInRow = 0; native_backlight_stats[2] = (int32_t)sending; return;}
        obump(10);
        native_oled_stats[6] = (int32_t)dsiRd(S9U_DSI_STATUS0);   // busy still set: stuck; clear: sent without the done bit
        if (++timeoutsInRow >= kMaxTimeoutsInRow) {usable = false; stage(-9);}
    }
    static void tickFired(OSObject *owner, IOTimerEventSource *sender) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self) return;
        if (!self->busy) {self->kick(); return;}
        const uint32_t intr = dsiRd(S9U_DSI_INTR_CTRL);
        if (intr & S9U_DSI_IRQ_DMA_DONE) {
            dsiWr(S9U_DSI_INTR_CTRL, s9u_dsi_intr_ack_dma(intr));
            self->finish(true);
            self->kick();
            return;
        }
        if (now() >= self->deadline) {self->finish(false); self->kick(); return;}
        sender->setTimeoutMS(kPollMs);
    }
    // A brightness request on the work loop (setProperties arms this timer at once): the newest one asked for, if not yet taken.
    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self) return;
        native_backlight_request[2] = native_backlight_request[2] + 1;
        const uint64_t request = __atomic_exchange_n(&gRequest, 0ull, __ATOMIC_ACQUIRE);
        if (request >> 63) {native_backlight_request[3] = native_backlight_request[3] + 1; self->beginFade((uint32_t)(request >> 16) & 0xffff, (uint32_t)request & 0xffff);}
        // Policy refresh shares the timer, never replaces a queued user request.
        if (self->hasRequest) self->setLevel(self->level);
    }
    // s9oled=3: three levels a person can see, then the published level again. The fade is not touched; a request meanwhile wins.
    static void sweepFired(OSObject *owner, IOTimerEventSource *sender) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self || !self->usable) return;
        const uint32_t step = self->sweepStep++;
        native_oled_stats[14] = (int32_t)self->sweepStep;
        self->setLevel(step < 3 ? kSweepLevels[step] : self->level);
        if (step < 3) sender->setTimeoutMS(kSweepStepMs);
    }

    // syssleep1 (ss1a). Everything below runs on the work loop and only with s9disp=1|2 (gDisp.mode). The display packets use the
    // brightness send's register handling (S9uDsiCmd.h) at S9U_DISP_PKT_OFFSET in the same checked page.
    static uint64_t nowMs() {uint64_t ns = 0; absolutetime_to_nanoseconds(now(), &ns); return ns / NSEC_PER_MSEC;}
    void dispSend() {
        uint8_t *p = gPacket + S9U_DISP_PKT_OFFSET;
        memcpy(p, act.pkt, act.len);
        cacheClean(p, act.len);
        const uint32_t intr = dsiRd(S9U_DSI_INTR_CTRL);
        if (intr & S9U_DSI_IRQ_DMA_DONE) dsiWr(S9U_DSI_INTR_CTRL, s9u_dsi_intr_ack_dma(intr));
        dispSavedDma = dsiRd(S9U_DSI_CMD_DMA_CTRL);
        dispSavedTrig = dsiRd(S9U_DSI_TRIG_CTRL);
        dsiWr(S9U_DSI_CMD_DMA_CTRL, s9u_disp_dma_ctrl(s9u_dsi_dma_ctrl_for_send(dispSavedDma), act.lp));
        dsiWr(S9U_DSI_TRIG_CTRL, s9u_dsi_trig_for_send(dispSavedTrig));
        if (act.read) {dsiWr(S9U_DSI_RDBK_DATA_CTRL, S9U_DSI_RDBK_CLR); dsiWr(S9U_DSI_RDBK_DATA_CTRL, 0);}   // Linux msm_dsi_host_cmd_rx
        dsiWr(S9U_DSI_DMA_BASE, (uint32_t)(gPacketPa + S9U_DISP_PKT_OFFSET));
        dsiWr(S9U_DSI_DMA_LEN, act.len);
        dsiWr(S9U_DSI_TRIG_DMA, 1);
        dispBusy = true;
        dispDeadline = after(kDoneMs);
        native_s9u_disp[S9U_DC_SENT] = native_s9u_disp[S9U_DC_SENT] + 1;
    }
    void dispFinish(bool done) {
        dsiWr(S9U_DSI_TRIG_CTRL, dispSavedTrig);
        dsiWr(S9U_DSI_CMD_DMA_CTRL, dispSavedDma);
        const uint32_t ack = dsiRd(S9U_DSI_ACK_ERR);
        const uint32_t rd = act.read && done ? dsiRd(S9U_DSI_RDBK_DATA0) : 0;
        dispBusy = false;
        s9u_disp_done(&gDisp, done, ack, rd);
    }
    void dispStep() {
        for (unsigned guard = 0; guard < 64; ++guard) {
            if (dispBusy) {
                const uint32_t intr = dsiRd(S9U_DSI_INTR_CTRL);
                if (intr & S9U_DSI_IRQ_DMA_DONE) {dsiWr(S9U_DSI_INTR_CTRL, s9u_dsi_intr_ack_dma(intr)); dispFinish(true); continue;}
                if (now() >= dispDeadline) {dispFinish(false); continue;}
                disp->setTimeoutMS(kPollMs);
                return;
            }
            if (busy) {disp->setTimeoutMS(kPollMs); return;}   // a brightness packet is on its way
            switch (s9u_disp_next(&gDisp, &act, nowMs())) {
            case S9U_ACT_DMA:
                if (dsiRd(S9U_DSI_STATUS0) & S9U_DSI_STATUS0_DMA_BUSY) {
                    native_s9u_disp[S9U_DC_BUSY] = native_s9u_disp[S9U_DC_BUSY] + 1;
                    if (++dispBusyPolls < kDispBusyPolls) {disp->setTimeoutMS(kPollMs); return;}
                    dispBusyPolls = 0; s9u_disp_done(&gDisp, 0, 0, 0); continue;   // never sent: a read disarms, a write is counted and skipped
                }
                dispBusyPolls = 0;
                dispSend();
                disp->setTimeoutMS(kPollMs);
                return;
            case S9U_ACT_WAIT:
                disp->setTimeoutMS(act.ms ? act.ms : 1);
                return;
            default:
                if (native_s9u_disp[S9U_DC_STATE] == S9U_DS_OFF) {
                    if (selfonFor != native_s9u_disp[S9U_DC_OFFS]) {selfonFor = native_s9u_disp[S9U_DC_OFFS]; if (gSelfMs) selfon->setTimeoutMS(gSelfMs);}   // ss2: s9dispself=0 never
                } else {
                    selfon->cancelTimeout(); selfonFor = -1;
                    kick();   // the newest brightness, held while the panel was off
                }
                return;
            }
        }
    }
    static void dispFired(OSObject *owner, IOTimerEventSource *) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self) return;
        const uint32_t ask = __atomic_exchange_n(&gDispAsk, 0u, __ATOMIC_ACQ_REL);
        if (ask) s9u_disp_ask(&gDisp, ask, nowMs());
        self->dispStep();
    }
    static void selfonFired(OSObject *owner, IOTimerEventSource *) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self || !s9u_disp_selfon_due(&gDisp)) return;
        s9u_disp_ask(&gDisp, S9U_ASK_SELFON, nowMs());
        self->dispStep();
    }
public:
    // From any thread (the display's PM callback, the sysctl): queue the ask, wake the work loop.
    void dispAsk(uint32_t ask) {__atomic_store_n(&gDispAsk, ask, __ATOMIC_RELEASE); if (disp) disp->setTimeoutUS(1);}
    // ss1b: setProperties calls this (s9disp=1|2 only) with every brightness request: zero nits or less is macOS putting the display to
    // sleep (B4b124: goal 0 at each pmset displaysleepnow, the level back at each wake), so the edge turns the panel off, the next
    // non-zero request turns it on. The brightness itself is still recorded and published as before; the panel shows it once lit.
    void dispDark(bool dark) {
        const uint32_t prev = __atomic_exchange_n(&gDispDark, dark ? 1u : 0u, __ATOMIC_ACQ_REL);
        const uint32_t ask = s9u_disp_dark_ask(native_s9u_disp, prev, dark);
        if (ask) dispAsk(ask);
    }
private:

    void setLevel(uint32_t value) {
        target = value;
        kick();
    }
    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self) return;
        const uint64_t elapsed = now() - self->start;
        uint32_t next = self->to;
        if (elapsed < self->period)
            next = (uint32_t)((int64_t)self->from + ((int64_t)self->to - (int64_t)self->from) * (int64_t)elapsed / (int64_t)self->period);
        if (next != self->level) {self->setLevel(next); self->level = next;}
        if (next != self->to) sender->setTimeoutMS(kStepMs);
    }
    // On the work loop: a fade from the level now shown to goal.
    void beginFade(uint32_t goal, uint32_t milliseconds) {
        hasRequest = true;
        fade->cancelTimeout();
        from = level;
        to = goal;
        start = now();
        nanoseconds_to_absolutetime((uint64_t)milliseconds * NSEC_PER_MSEC, &period);
        fadeStep(this, fade);
    }
    static IOReturn begin(OSObject *owner, void *, void *, void *, void *) {
        ShengBacklight *self = static_cast<ShengBacklight *>(owner);   // see impersonate()
        if (!self) return kIOReturnBadArgument;
        self->publishFirst();
        uint32_t mode = 2;
        PE_parse_boot_argn("s9oled", &mode, sizeof mode);
        if (mode == 3 && !gThor) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(now(), &ns);
            const uint64_t up = ns / NSEC_PER_MSEC;
            self->sweep->setTimeoutMS(up < kSweepAtMs ? (uint32_t)(kSweepAtMs - up) : 1);
        }
        return kIOReturnSuccess;
    }
    void publish(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3), *milliNits = OSDictionary::withCapacity(3), *parameters = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32), *max = OSNumber::withNumber(kMaxLevel, 32), *current = OSNumber::withNumber(value, 32);
        OSNumber *minMilli = OSNumber::withNumber(
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            kMinMilliNits
#else
            kMinNits * 1000ULL
#endif
            , 32), *maxMilli = OSNumber::withNumber(kMaxNits * 1000ULL, 32);
        OSNumber *currentMilli = OSNumber::withNumber(milliNitsForLevel(value), 32);
        if (brightness && milliNits && parameters && min && max && current && minMilli && maxMilli && currentMilli) {
            brightness->setObject("min", min); brightness->setObject("max", max); brightness->setObject("value", current);
            milliNits->setObject("min", minMilli); milliNits->setObject("max", maxMilli); milliNits->setObject("value", currentMilli);
            parameters->setObject("brightness", brightness);
            // BrightnessControl takes the nits range and the current nits from here on iPadOS 27.
            parameters->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min); OSSafeReleaseNULL(max); OSSafeReleaseNULL(current); OSSafeReleaseNULL(minMilli); OSSafeReleaseNULL(maxMilli);
        OSSafeReleaseNULL(currentMilli); OSSafeReleaseNULL(brightness); OSSafeReleaseNULL(milliNits); OSSafeReleaseNULL(parameters);
    }
    // CoreBrightness's Display.m fails without a marketing table (equally spaced slider samples, signed 16.16 nits), and without calibration
    // parameters it reads that table before loading it. Both describe the same range as BrightnessMilliNits. BrightnessControl takes the
    // product luminances from their own properties, not from the calibration dictionary: at zero the table rescales to infinity and every
    // slider position means the maximum.
    void publishCalibration() {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (OSData *marketing = OSData::withBytes(kMacMarketingTable, sizeof kMacMarketingTable)) {
            setProperty("backlight-marketing-table", marketing);
            marketing->release();
        }
        // LmaxProduct is read as 4 bytes of 16.16. LmidProduct and LminProduct take a number as it is; as data they would be read as a float.
        if (OSData *value = OSData::withBytes(&kMacMarketingTable[16], sizeof kMacMarketingTable[16])) {
            setProperty("LmaxProduct", value);
            value->release();
        }
#else
        const int32_t table[] = {(int32_t)(kMinNits << 16), (int32_t)(kMidNits << 16), (int32_t)(kMaxNits << 16)};
        if (OSData *marketing = OSData::withBytes(table, sizeof table)) {
            setProperty("backlight-marketing-table", marketing);
            marketing->release();
        }
        // LmaxProduct is read as 4 bytes of 16.16. LmidProduct and LminProduct take a number as it is; as data they would be read as a float.
        if (OSData *value = OSData::withBytes(&table[2], sizeof table[2])) {
            setProperty("LmaxProduct", value);
            value->release();
        }
#endif
        const struct {const char *key; uint32_t nits;} products[] = {{"LminProduct", kMinNits}, {"LmidProduct", kMidNits}};
        for (const auto &product : products) {
            if (OSNumber *value = OSNumber::withNumber(product.nits, 32)) {
                setProperty(product.key, value);
                value->release();
            }
        }
        OSDictionary *calibration = OSDictionary::withCapacity(6);
        if (!calibration) return;
        const struct {const char *key; uint32_t nits;} fields[] = {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            {"lMinProduct", (uint32_t)kMacMarketingTable[0]}, {"lMidProduct", (uint32_t)kMacMarketingTable[12]},
            {"lMaxProduct", (uint32_t)kMacMarketingTable[16]}, {"lMinPanel", (uint32_t)kMacMarketingTable[0]},
            {"lMidPanel", (uint32_t)kMacMarketingTable[12]}, {"lMaxPanel", (uint32_t)kMacMarketingTable[16]}
#else
            {"lMinProduct", kMinNits << 16}, {"lMidProduct", kMidNits << 16}, {"lMaxProduct", kMaxNits << 16},
            {"lMinPanel", kMinNits << 16}, {"lMidPanel", kMidNits << 16}, {"lMaxPanel", kMaxNits << 16}
#endif
        };
        for (const auto &field : fields) {
            if (OSNumber *number = OSNumber::withNumber(field.nits, 32)) {
                calibration->setObject(field.key, number);
                number->release();
            }
        }
        setProperty("backlight-calibration-parameters", calibration);
        calibration->release();
    }
    // The service presents itself as AppleARMBacklight (AppleARMPlatform's class, loaded but without a device on this board): its
    // vtable is copied and getMetaClass (slot 7) answers that metaclass. IOObjectConformsTo and the sandbox both go through it: the
    // sandbox decides iokit-set-properties by walking getMetaClass's superclass chain by name, and backboardd's profile lets it set
    // the brightness keys on AppleARMBacklight only (int-275: "deny iokit-set-properties iokit-class:ShengBacklight property:FadePeriod").
    // AppleARMBacklight and IOService stay in that chain, so OSDynamicCast to IOService works; to ShengBacklight it does not, which is
    // why the event source actions cast statically. No loaded kext looks this class up (AppleSPU, AppleEmbeddedLightSensor and
    // AppleM68Buttons do, and are not part of this kernel), and the service is never freed.
    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;
    static const OSMetaClass *appleMetaClass(const OSMetaClassBase *) {return gAppleClass;}
    bool impersonate() {
        enum {kSlots = 320, kGetMetaClass = 7};
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
#if __has_feature(ptrauth_calls)
        // arm64e: the vtable pointer and its entries are signed, so a copied vtable would not authenticate. getMetaClass itself
        // answers the AppleARMBacklight metaclass once this flag is set (its definition below the class).
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
#endif
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) return false;
        memcpy(copy, *reinterpret_cast<uintptr_t **>(this), kSlots * sizeof(uintptr_t));
        copy[kGetMetaClass] = reinterpret_cast<uintptr_t>(&appleMetaClass);
        __asm__ volatile("dmb ish" ::: "memory");
        *reinterpret_cast<uintptr_t **>(this) = copy;
        return true;
    }
    // Publish the level CoreBrightness starts from and let it find the service. The panel's level cannot be read back without the DSI
    // read path, so the published level is the middle of the range and nothing is sent until the first request.
    void publishFirst() {
        published = true;
        level = to = target = kMaxLevel / 2;
        written = (int32_t)target;
        // CoreBrightness finds the backlight by backlight-control = true and takes it for the built-in display's only when
        // IOObjectConformsTo(service, "AppleARMBacklight") holds (CBDisplayContaineriOS findBacklight). int-236 published backlight-control
        // without the conformance: the libEDR server never started and the screen stopped updating. backlight-control=0 leaves both out.
        uint32_t control = 1;
        PE_parse_boot_argn("backlight-control", &control, sizeof control);
        // Upstream #146: backboardd, WindowServer and corebrightnessd may set this service's properties (the sandbox grant of
        // zzwb-native-sandbox-grant-set-properties.patch), and force-brightness-control makes macOS treat the panel as brightness-controlled.
        if (control == 1 && impersonate()) {
            setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");
            setProperty("backlight-control", true);
            const uint8_t force = 1;
            if (OSData *data = OSData::withBytes(&force, sizeof force)) {
                setProperty("force-brightness-control", data);
                data->release();
            }
        }
        const bool impersonated = control == 1 && gAppleClass;
        publishCalibration();
        publish(level);
        registerService();
        stage(impersonated ? 4 : 3);
    }
public:
    static inline ShengBacklight *gSelf = nullptr;   // syssleep1: set once the work loop runs (the hook and the sysctl find it here)
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &ShengBacklight::fadeStep);
        tick = IOTimerEventSource::timerEventSource(this, &ShengBacklight::tickFired);
        request = IOTimerEventSource::timerEventSource(this, &ShengBacklight::requestFired);
        sweep = IOTimerEventSource::timerEventSource(this, &ShengBacklight::sweepFired);
        if (!loop || !fade || !tick || !request || !sweep) return false;
        if (loop->addEventSource(fade) || loop->addEventSource(tick) || loop->addEventSource(request) || loop->addEventSource(sweep)) return false;
        if (gDisp.mode) {   // syssleep1: a failure here leaves the display path off (stage -4), the brightness path as without s9disp
            disp = IOTimerEventSource::timerEventSource(this, &ShengBacklight::dispFired);
            selfon = IOTimerEventSource::timerEventSource(this, &ShengBacklight::selfonFired);
            if (!disp || !selfon || loop->addEventSource(disp) || loop->addEventSource(selfon)) {gDisp.mode = 0; native_s9u_disp[S9U_DC_STAGE] = -4;}
        }
        usable = true;
        loop->runAction(&ShengBacklight::begin, this);
        if (gDisp.mode) __atomic_store_n(&gSelf, this, __ATOMIC_RELEASE);
        __atomic_store_n(&service, this, __ATOMIC_RELEASE);
        return true;
    }
    // OLED drive remains proportional rather than using an LED chip's exponential curve.
    static uint32_t milliNitsForLevel(uint32_t value) {
        const uint32_t milli = (uint32_t)((uint64_t)value * kMaxNits * 1000 / kMaxLevel);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (value && milli < kMinMilliNits) return kMinMilliNits;
#endif
        return milli;
    }
    static uint32_t levelForNits(int32_t fixed) {
        if (fixed <= 0) return 0;
        const uint64_t scale = (uint64_t)kMaxNits << 16;
        const uint64_t scaled = ((uint64_t)fixed * kMaxLevel + scale / 2) / scale;
        return scaled < 1 ? 1 : scaled > kMaxLevel ? kMaxLevel : (uint32_t)scaled;
    }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
        if (!dictionary) return kIOReturnBadArgument;
        // iPadOS 27 sends signed 16.16 nits and ramps them itself (zero or less is the display going dark); iPadOS 17 sends a level and a
        // fade period in 16.16 seconds.
        uint32_t goal;
        uint64_t milliseconds = 0;
        if (OSNumber *nits = OSDynamicCast(OSNumber, dictionary->getObject("brightness-nits"))) {
            const int32_t requestedNits = (int32_t)nits->unsigned32BitValue();
            goal = levelForNits(requestedNits);
            if (&sheng_als_notify_manual && requestedNits > 0) sheng_als_notify_manual(requestedNits);
        } else if (OSNumber *brightness = OSDynamicCast(OSNumber, dictionary->getObject("brightness"))) {
            OSNumber *fadePeriod = OSDynamicCast(OSNumber, dictionary->getObject("FadePeriod"));
            const int32_t requested = (int32_t)brightness->unsigned32BitValue();
            goal = requested < 0 ? 0 : (uint32_t)requested > kMaxLevel ? kMaxLevel : (uint32_t)requested;
            milliseconds = fadePeriod ? ((uint64_t)fadePeriod->unsigned32BitValue() * 1000) >> 16 : 0;
            if (milliseconds > 5000) milliseconds = 5000;
            if (&sheng_als_notify_manual && goal > 0) {
                sheng_als_notify_manual((int32_t)(((uint64_t)milliNitsForLevel(goal) << 16) / 1000u));
            }
        } else {
            return kIOReturnSuccess;
        }
        queueBrightness(goal, milliseconds);
        return kIOReturnSuccess;
    }
    void queueBrightness(uint32_t goal, uint64_t milliseconds) {
        bump(1);
        native_backlight_request[0] = (int32_t)goal;
        native_backlight_request[1] = (int32_t)milliseconds;
        // Handed to the work loop without waiting for it (a runAction here blocks backboardd's brightness thread on the work loop's
        // gate; int-277 got 53 requests in the first 41 s and none after): a newer request replaces one not yet taken. The request timer, not
        // the interrupt source, carries it: int-278 signalled the interrupt source for 345 requests and wrote none.
        __atomic_store_n(&gRequest, 1ull << 63 | (uint64_t)goal << 16 | milliseconds, __ATOMIC_RELEASE);
        request->setTimeoutUS(1);
        publish(goal);
        if (gThor) thor_panel_os_dark(goal == 0);
        if (gDisp.mode) dispDark(goal == 0);   // ss1b: display sleep / wake (S9uDisp.h s9u_disp_dark_ask)
    }
    void refreshPolicy() {request->setTimeoutUS(1);}
    static inline ShengBacklight *service = nullptr;  // published for the lifetime of the kernel
};
#if __has_feature(ptrauth_calls)
// OSDefineMetaClassAndStructors(ShengBacklight, IOService) with getMetaClass answering the AppleARMBacklight metaclass after impersonate().
ShengBacklight::MetaClass ShengBacklight::gMetaClass;
const OSMetaClass * const ShengBacklight::metaClass = &ShengBacklight::gMetaClass;
const OSMetaClass * const ShengBacklight::superClass = &IOService::gMetaClass;
ShengBacklight::ShengBacklight(const OSMetaClass *meta) : IOService(meta) {}
ShengBacklight::~ShengBacklight() {}
const OSMetaClass *ShengBacklight::getMetaClass() const
{
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(ShengBacklight, IOService, )
OSDefineDefaultStructors(ShengBacklight, IOService)
#else
OSDefineMetaClassAndStructors(ShengBacklight, IOService)
#endif

// S9U owns no hub-2 I2C engine. Fail even if a DP client asks for access.
extern "C" int sheng_i2c_hub2_xfer(uint8_t, uint8_t, uint8_t *, int) {return -19;}

extern "C" uint64_t sheng_als_now_ms(void) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / NSEC_PER_MSEC;
}

extern "C" void sheng_backlight_set_als(int32_t nits) {
    ShengBacklight *self = __atomic_load_n(&ShengBacklight::service, __ATOMIC_ACQUIRE);
    if (self && nits > 0) self->queueBrightness(ShengBacklight::levelForNits(nits), 0);
}
extern "C" void sheng_backlight_policy_refresh(void) {
    ShengBacklight *self = __atomic_load_n(&ShengBacklight::service, __ATOMIC_ACQUIRE);
    if (self) self->refreshPolicy();
}

// Swap and lid events inform ALS only. Panel power stays with the opt-in s9disp state machine.
static uint32_t gInactive;
static void notifyInactive(uint32_t bit, bool inactive) {
    if (!sheng_als_notify_display) return;
    const uint32_t old = inactive ? __atomic_fetch_or(&gInactive, bit, __ATOMIC_RELAXED)
                                  : __atomic_fetch_and(&gInactive, ~bit, __ATOMIC_RELAXED);
    const uint32_t next = inactive ? old | bit : old & ~bit;
    if ((!old) != (!next)) sheng_als_notify_display(!next);
}
extern "C" void sheng_backlight_lid(bool closed) {notifyInactive(1u, closed);}
extern "C" void sheng_backlight_display(bool on) {notifyInactive(2u, !on);}

// syssleep1 (ss1a). LegacyDisplayProbe.cpp native_legacy_pm_observed calls this for every accepted setPowerState of the display (stage 3,
// before the family's own setter): ordinal 0 off, 1 on. Nothing happens without s9disp=1|2 (gSelf stays null).
extern "C" void sheng_backlight_display_pm(unsigned long ordinal) {
    ShengBacklight *self = __atomic_load_n(&ShengBacklight::gSelf, __ATOMIC_ACQUIRE);
    if (!self || ordinal > 1) return;
    native_s9u_disp[ordinal ? S9U_DC_PM1 : S9U_DC_PM0] = native_s9u_disp[ordinal ? S9U_DC_PM1 : S9U_DC_PM0] + 1;
    self->dispAsk(ordinal ? S9U_ASK_ON : S9U_ASK_OFF);
}
// kern.s9u_disp (read): the counters as the BootLog row. kern.s9u_dispw (root, write): 0 off, 1 on, 2 deep off (0x28 + 0x10), 9 one
// synthetic Power press of 500 ms through ButtonProbe.cpp's HID sink (bt=2 only; no PMIC access). Registered only with s9disp=1|2.
namespace {
struct sysctl_oid gDispOid, gDispWOid, gPwrOid;
int dispRow(char *b, size_t n) {
    const volatile int32_t *c = native_s9u_disp;
    return snprintf(b, n, "[s9u dispk] v2 st=%d mode=%d ds=%d rd=%d pv=%x off=%d on=%d deep=%d probe=%d sent=%d done=%d tmo=%d err=%d blk=%d "
                    "busy=%d rdok=%d rdbad=%d rdtmo=%d pe=%d last=%x ack=%x self=%d offs=%d ons=%d msoff=%d pm0=%d pm1=%d sysw=%d press=%d noop=%d raw=%x br0=%d br1=%d",
                    c[0], c[1], c[2], c[3], (unsigned)c[4], c[5], c[6], c[7], c[8], c[9], c[10], c[11], c[12], c[13], c[14], c[15], c[16], c[17],
                    c[18], (unsigned)c[19], (unsigned)c[20], c[21], c[22], c[23], c[24], c[25], c[26], c[27], c[28], c[29], (unsigned)c[30], c[31], c[32]);
}
int dispSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char b[512];
    const int n = dispRow(b, sizeof b);
    return n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
}
// ss2: kern.s9u_pwr (read, s9pwr=1): ButtonProbe.cpp's counters and the self-on wait in ms (self=0: s9dispself=0).
int pwrSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    const volatile int32_t *w = native_s9u_pwr;
    char b[256];
    const int n = snprintf(b, sizeof b, "[s9u pwrk] v1 st=%d mode=%d pdn=%d pup=%d fwd=%d lid=%d lcl=%d lop=%d inj=%d rd=%d flip=%d ctl=%x io=%d self=%u",
                           w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10], (unsigned)w[11], w[12], gSelfMs);
    return n > 0 ? SYSCTL_OUT(req, b, (size_t)n + 1) : EIO;
}
int dispWSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int value = -1;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    ShengBacklight *self = __atomic_load_n(&ShengBacklight::gSelf, __ATOMIC_ACQUIRE);
    if (!self) return ENOENT;
    if (value == 9) {
        if (gDispPress != 2) return EPERM;
        native_s9u_disp[S9U_DC_PRESS] = native_s9u_disp[S9U_DC_PRESS] + 1;
        return sheng_buttons_press(kPressMask, kPressMs) ? 0 : ENXIO;
    }
    if (gPwrOn && (value == 3 || value == 4)) {   // ss2: a lid close (3) / open (4) edge for unattended tests (bt=2 only)
        if (gDispPress != 2) return EPERM;
        return sheng_lid_inject(value == 3) ? 0 : EALREADY;
    }
    if (value < 0 || value > 2) return EINVAL;
    native_s9u_disp[S9U_DC_SYSW] = native_s9u_disp[S9U_DC_SYSW] + 1;
    self->dispAsk(value == 0 ? S9U_ASK_OFF : value == 1 ? S9U_ASK_ON : S9U_ASK_DEEP);
    return 0;
}
void dispRegister() {
    // CTLFLAG_OID2: the structure carries oid_descr and oid_version (arm64 panics without them; ShengBattery.cpp gBatOid)
    gDispOid.oid_parent = &sysctl__kern_children; gDispOid.oid_number = OID_AUTO;
    gDispOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gDispOid.oid_name = (char *)"s9u_disp"; gDispOid.oid_handler = dispSysctl; gDispOid.oid_fmt = (char *)"A";
    gDispOid.oid_descr = (char *)"S9U panel off / on state and counters (syssleep1, read only)"; gDispOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gDispOid);
    gDispWOid.oid_parent = &sysctl__kern_children; gDispWOid.oid_number = OID_AUTO;
    gDispWOid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gDispWOid.oid_name = (char *)"s9u_dispw"; gDispWOid.oid_handler = dispWSysctl; gDispWOid.oid_fmt = (char *)"I";
    gDispWOid.oid_descr = (char *)"S9U panel: 0 off, 1 on, 2 deep off, 9 one synthetic Power press (bt=2)"; gDispWOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gDispWOid);
    if (!gPwrOn) return;   // ss2: only with s9pwr=1
    gPwrOid.oid_parent = &sysctl__kern_children; gPwrOid.oid_number = OID_AUTO;
    gPwrOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gPwrOid.oid_name = (char *)"s9u_pwr"; gPwrOid.oid_handler = pwrSysctl; gPwrOid.oid_fmt = (char *)"A";
    gPwrOid.oid_descr = (char *)"S9U Power key and lid counters (ss2, read only)"; gPwrOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gPwrOid);
}
}  // namespace

// adapt3: early boot, before ml_adopt_outside_memory (EARLY_BOOT, rank MIDDLE) hands the outside runs to the VM. Takes the first
// whole 4 KiB page below 4 GiB of the first run that has one; ml_adopt_outside_memory then meets KERN_ALREADY_IN_SET for it and
// counts it under left (the [memory outside] row reads left 1). Only with backlight=1 and s9oled 2 or 3; reads and maps RAM only.
extern "C" void sheng_backlight_reserve(void) {
    uint32_t enabled = 0, mode = 2;
    if (!PE_parse_boot_argn("backlight", &enabled, sizeof enabled) || enabled != 1) return;
    PE_parse_boot_argn("s9oled", &mode, sizeof mode);
    if (mode < 2 || mode > 3) {native_oled_stats[21] = -2; return;}
    uint64_t base = 0, end = 0, pa = 0;
    for (unsigned int i = 0; !pa && arm_vm_outside_range(i, &base, &end); ++i) pa = s9u_dsi_dma_candidate(base, end);
    if (!pa) {native_oled_stats[21] = -3; return;}
    const int kr = pmap_adopt_outside_page(static_cast<unsigned int>(pa >> 12));
    if (kr) {native_oled_stats[21] = 100 + kr; return;}
    gReservedVa = reinterpret_cast<uint8_t *>(phystokv(pa));
    gReservedPa = pa;
    native_oled_stats[21] = 1;
}
STARTUP(EARLY_BOOT, STARTUP_RANK_THIRD, sheng_backlight_reserve);

// Called by BacklightProbe.cpp once this file's classes are registered (its static initializer runs between preModLoad and postModLoad).
// Reads DSI0 (read only), checks that the controller is the running 6G v2.7 command-mode one, takes the packet page, then publishes.
// adapt2: the version is 6G_HW_VERSION at window offset 0 (0x2007xxxx) plus MAJOR 3 at 0x1f4 (S9uDsiCmd.h s9u_dsi_probe).
extern "C" void sheng_backlight_start(void) {
    if (thor_panel_bright_on && thor_panel_bright && thor_panel_os_dark && thor_panel_bright_on()) {
        gThor = true;
        ShengBacklight *backlight = OSTypeAlloc(ShengBacklight);
        if (!backlight || !backlight->init() || !backlight->attach(IOService::getPlatform()) || !backlight->startBacklight()) fail(4, -19);
        if (backlight) backlight->release();
        return;
    }
    uint32_t mode = 2;
    PE_parse_boot_argn("s9oled", &mode, sizeof mode);
    if (!mapWindow(gDsi, S9U_DSI0_BASE, 0x400)) {fail(1, -12); return;}
    stage(1);
    struct s9u_dsi_regs r;
    const int verdict = s9u_dsi_probe(winRd, nullptr, &r);
    native_oled_stats[16] = (int32_t)r.hw; native_oled_stats[1] = (int32_t)r.ver; native_oled_stats[2] = (int32_t)r.ctrl;
    native_oled_stats[3] = (int32_t)r.trig; native_oled_stats[4] = (int32_t)r.dma; native_oled_stats[5] = (int32_t)r.intr;
    native_oled_stats[6] = (int32_t)r.st0;
    if (mode == 1) {stage(5); return;}
    if (mode < 2 || mode > 3) {fail(2, (int)mode); return;}
    if (verdict) {fail(2, verdict); return;}
    // The packet page (adapt3). DMA_BASE is 32 bits and the display streams' SMMU context is in bypass, so every packet byte must sit
    // below 4 GiB. IOKit's physical mask does not give that here: it becomes KMA_LOMEM, which only i386 honours (vm_lopage_needed),
    // and the kernel's span starts above 4 GiB (B4b79: Gt9916's page from the same call is 0x8_a3b61000). The page reserved at
    // early boot comes first; failing that, up to kPageTries IOBMD pages, kept only if below 4 GiB (the rest held, then released).
    IOByteCount segLen = 0;
    if (gReservedPa && gReservedVa) {
        native_oled_stats[17] = 1;
        gPacketPa = gReservedPa; gPacket = gReservedVa; segLen = 4096;   // one whole 4 KiB page of our own
    } else {
        native_oled_stats[17] = 2;
        IOBufferMemoryDescriptor *held[kPageTries] = {};
        for (uint32_t i = 0; i < kPageTries && !gPage; ++i) {
            native_oled_stats[22] = (int32_t)(i + 1);
            IOBufferMemoryDescriptor *page = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous), 4096, 0xFFFFF000ULL);
            if (!page) break;
            if (page->prepare() != kIOReturnSuccess) {page->release(); break;}
            IOByteCount len = 0;
            const addr64_t at = page->getPhysicalSegment(0, &len, kIOMemoryMapperNone);
            gPacketPa = at; segLen = len;
            if (at && !(at >> 32)) {gPage = page; gPacket = static_cast<uint8_t *>(page->getBytesNoCopy()); break;}
            held[i] = page;
        }
        for (IOBufferMemoryDescriptor *page : held) if (page) {page->complete(); page->release();}
    }
    native_oled_stats[7] = (int32_t)gPacketPa; native_oled_stats[18] = (int32_t)(gPacketPa >> 32); native_oled_stats[19] = (int32_t)segLen;
    const uint32_t bad = s9u_dsi_dma_page_check(gPacket != nullptr, gPacketPa, segLen, S9U_DSI_PACKET_MAX,
                                                gPacket ? kvtophys(reinterpret_cast<vm_offset_t>(gPacket)) : 0);
    native_oled_stats[20] = (int32_t)bad;
    if (bad) {fail(3, -14); return;}
    memset(gPacket, 0, 4096);
    cacheClean(gPacket, 4096);
    stage(2);
    uint32_t dispArg = 0;   // syssleep1: s9disp=1|2 turns the panel off / on path on; anything else (or none) leaves gDisp.mode 0
    PE_parse_boot_argn("s9disp", &dispArg, sizeof dispArg);
    s9u_disp_init(&gDisp, native_s9u_disp, dispArg);
    if (gDisp.mode && segLen < S9U_DISP_PKT_OFFSET + S9U_DISP_PAGE_NEED) {gDisp.mode = 0; native_s9u_disp[S9U_DC_STAGE] = -3;}   // the packet's room
    if (gDisp.mode) {PE_parse_boot_argn("bt", &gDispPress, sizeof gDispPress); native_s9u_disp[S9U_DC_STAGE] = 1;}
    if (gDisp.mode) {   // ss2: s9dispself=<s> (absent: 120 s as ss1a; 0: no self-on) and s9pwr=1, read only with s9disp
        uint32_t self = 0, pwr = 0;
        const bool given = PE_parse_boot_argn("s9dispself", &self, sizeof self);
        gSelfMs = s9u_self_ms(given, self, S9U_DISP_SELFON_MS);
        PE_parse_boot_argn("s9pwr", &pwr, sizeof pwr);
        gPwrOn = s9u_pwr_mode_of(pwr);
    }
    ShengBacklight *backlight = OSTypeAlloc(ShengBacklight);
    if (!backlight || !backlight->init() || !backlight->attach(IOService::getPlatform()) || !backlight->startBacklight()) {
        if (backlight) backlight->release();
        fail(4, -19); return;
    }
    if (gDisp.mode) {dispRegister(); native_s9u_disp[S9U_DC_STAGE] = 2;}
    backlight->release();
}
