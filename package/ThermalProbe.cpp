// SPDX-License-Identifier: BSD-2-Clause-Patent
// Read-only temperature measurement for the sheng board, off by default. `thermal=1` maps the three SM8550 TSENS controllers and the
// three EPSS frequency domains and samples them whenever the boot log asks (sheng_thermal_sample, once a log round);
// `thermal-ms=<n>` adds a thread that samples every n milliseconds, which is what gives the limit statistics below enough samples.
// Nothing is written to any of these blocks and no interrupt is taken.
// S9U B4b8 adds the one exception, off unless ddrpin=<bits> is set (the macOS built-in arguments set ddrpin=1): a single RPMh BCM
// request that votes the DDR to its highest level for the rest of the boot (ddrPin below, ThermalProbe.h for the encoding).
//
// Why: the firmware lowers the CPU clusters under load (the governor's throttle count in CpuFreqProbe.cpp: the domain state register
// under 80 % of the vote while the cluster is busy), and nothing in the package read the SoC's own sensors, so whether that limit is
// thermal was not known. The battery row's temperature does not answer it: it is the pack's, and the charging firmware refreshes the
// value it reports only every several minutes (ShengBattmgr.c reads it in every 60 s cycle and gets the same number; macOS runs 49 and
// 51 show one step each, 32.0 to 34.5 and 25.3 to 32.5 degrees, 480 s into the run, together with the capacity and three firmware
// notifications; run 61 ended at 458 s without one). This probe puts the die temperatures next to the frequency the hardware runs:
//   - every sensor of the three controllers in millidegrees, and the hottest of each group (ThermalProbe.h has the register layout,
//     the sensor table and its sources);
//   - per frequency domain the running frequency (qcom-cpufreq-hw.c "epss": reg_domain_state 0x20, bits 7:0 times 19.2 MHz, the
//     register its LMh code reads as the throttled frequency) and the voted one (reg_perf_state 0x320, one row per CPU when
//     reg_dcvs_ctrl 0xb0 bit 0 is set, looked up in reg_freq_lut 0x100);
//   - per domain, whether the firmware's limit interrupt is pending in the interrupt controller. sm8550.dtsi gives cpufreq@17d91000
//     three level interrupts "dcvsh-irq-0..2" (SPI 30, 31, 19); the Linux driver takes one when the hardware limits the domain and
//     clears it by writing reg_intr_clr 0x308. Nothing here handles or clears it, so a pending bit (GICD_ISPENDR of the distributor at
//     0x17100000) says the hardware has limited that domain at least once since it was last cleared. A clear bit proves nothing:
//     whether the block has the interrupt enabled is not known;
//   - the three words next to that clear register (0x300, 0x304, 0x30c), raw: mainline names only 0x308, so their meaning is not
//     established; they are logged so that a status bit that follows the pending interrupt can be recognised;
//   - the limit statistics (ThermalProbe.h thermal_limit): the temperature of a domain's hottest core in the samples where its
//     busiest CPU was at least 90 % busy and it ran under 80 % of its vote, against the busy samples where it did not.
// The mainline device tree's trip points for comparison: CPU cores 90 and 95 degrees (passive) and 110 (critical), GPU 85, 90, 110.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/errno.h>
#include "ThermalProbe.h"
#include "QcomSmem.h"
#include "QcomRpmh.h"
#include "AppsSmmuLock.h"

extern "C" {
// [0] stage (0 off, 1 mapped, 2 sampled; 0x10 + n: window n did not map, n = controller for TM, 3 + controller for SROT),
// [1] samples, [2] thermal | thermal-ms << 8, [3..5] SROT hardware version per controller, [6..8] SROT control word.
volatile uint32_t native_thermal_info[9];
// Every sensor in millidegrees Celsius, THERMAL_NONE (INT32_MIN) when disabled or without a stable value.
volatile int32_t native_thermal_mc[THERMAL_CONTROLLERS][THERMAL_SENSORS];
// Per controller, the sensors whose status word reports a threshold crossed: bits 15:0 upper, bits 31:16 critical or max.
volatile uint32_t native_thermal_over[THERMAL_CONTROLLERS];
// The hottest sensor of each group (ThermalProbe.h thermal_group_name) at the last sample, and since boot.
volatile int32_t native_thermal_now[THERMAL_GROUPS], native_thermal_peak[THERMAL_GROUPS];
// Per frequency domain: [0] running kHz, [1] voted kHz, [2] enable register bit 0, [3] dcvs control, [4..6] the words at 0x300, 0x304
// and 0x30c, [7] limit interrupt pending (0 or 1; 2: the distributor is not mapped).
volatile uint32_t native_thermal_lmh[3][8];
// Per frequency domain, the limit statistics: [0] busy samples, [1] limited ones, [2..4] minimum, mean and maximum temperature over
// the limited samples, [5..6] mean and maximum over the busy samples that were not limited (millidegrees, THERMAL_NONE when there is
// no such sample), [7] the lowest running frequency in a limited sample (kHz).
volatile int32_t native_thermal_limit[3][8];
// S9U B4b7: the memory clocks (ThermalProbe.h native_memfreq layout; memfreq=<bits>, see sheng_memfreq_probe).
volatile uint32_t native_memfreq[MEMFREQ_WORDS];
// SMEM item 603's size and its words from +0x48 (ThermalProbe.h thermal_row_mem_smem), copied once when memfreq bit 1 found it.
volatile uint32_t native_memfreq_smem[1 + MEMFREQ_SMEM_WORDS];
// S9U B4b8: the DDR pin vote (ThermalProbe.h native_ddrpin layout; ddrpin=<bits>, see ddrPin).
volatile int32_t native_ddrpin[DDRPIN_WORDS];
// Idle time of a CPU since boot in mach units (the kernel helper the governor uses).
uint64_t sheng_cpu_idle_mach(int cpu) __attribute__((weak_import));
// The scheduler's number of the core with this MPIDR, -1 for a core it does not run (mac64: cpu2, the loader's watchdog core).
int ml_get_cpu_number(uint32_t phys_id);
extern volatile uint32_t sheng_system_sleeping __attribute__((weak_import));
extern volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern volatile uint32_t native_external_display_active __attribute__((weak_import));
extern volatile uint32_t sheng_thermal_pressure_level __attribute__((weak_import));
void sheng_thermal_level_tick(void) __attribute__((weak_import));
void sheng_thermal_probe(void);
void sheng_thermal_sample(void);
unsigned sheng_thermal_row(unsigned index, char *row, unsigned size);
bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *out);
}

namespace {
static const uint64_t kDomainBase[3] SHENG_THERMAL_RO_CONST = {0x17d91000, 0x17d92000, 0x17d93000};
static const unsigned kDomainFirstCpu[3] SHENG_THERMAL_RO_CONST = {0, 3, 7};
static const unsigned kDomainCpus[3] SHENG_THERMAL_RO_CONST = {3, 4, 1};
constexpr unsigned kCpus = 8;
constexpr uint32_t kRegEnable = 0x0, kRegDomainState = 0x20, kRegDcvsCtrl = 0xb0, kRegFreqLut = 0x100, kRegPerfState = 0x320;
static const uint32_t kRegNearIntrClr[3] SHENG_THERMAL_RO_CONST = {0x300, 0x304, 0x30c};
constexpr unsigned kLutEntries = 40;
constexpr uint32_t kXoKHz = 19200;
// The distributor's set-pending register that holds interrupt IDs 32 to 63, and the three limit interrupts in it (SPI n is ID 32 + n).
constexpr uint64_t kGicd = 0x17100000;
constexpr uint32_t kGicdIspendr1 = 0x204;
static const unsigned kLimitSpi[3] SHENG_THERMAL_RO_CONST = {30, 31, 19};

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gTm[THERMAL_CONTROLLERS], gSrot[THERMAL_CONTROLLERS], gDomain[3], gGicd;
uint32_t gCtrl[THERMAL_CONTROLLERS];
bool gReady;
volatile uint8_t gBusy;                 // one sampler at a time: a second caller leaves the values of the one in progress
unsigned gPeriodMs;
uint64_t gLastAbs, gLastIdle[kCpus];
thermal_limit gLimit[3];

bool mapWindow(Window &w, uint64_t base, uint64_t length = THERMAL_WINDOW) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, length);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint32_t reg) {return w.va[reg / 4];}

void sampleTemperatures() {
    int32_t mc[THERMAL_CONTROLLERS][THERMAL_SENSORS];
    for (unsigned c = 0; c < THERMAL_CONTROLLERS; ++c) {
        uint32_t upper = 0, critical = 0;
        for (unsigned s = 0; s < THERMAL_SENSORS; ++s) {
            mc[c][s] = THERMAL_NONE;
            if (!thermal_sensor_enabled(gCtrl[c], s)) continue;
            uint32_t status[THERMAL_READ_TRIES];
            unsigned reads = 0;
            do status[reads] = rd(gTm[c], THERMAL_TM_STATUS + 4 * s);
            while (!(status[reads++] & THERMAL_STATUS_VALID) && reads < THERMAL_READ_TRIES);
            int32_t value = THERMAL_NONE;
            if (thermal_pick(status, reads, &value)) mc[c][s] = value;
            native_thermal_mc[c][s] = mc[c][s];
            // threshold bits of the last word read: bit 2 upper, bits 3 and 4 critical and max
            const uint32_t flags = (status[reads - 1] >> THERMAL_STATUS_FLAGS_SHIFT) & THERMAL_STATUS_FLAGS_MASK;
            if (flags & 4) upper |= 1u << s;
            if (flags & 0x18) critical |= 1u << s;
        }
        native_thermal_over[c] = upper | critical << 16;
    }
    int32_t now[THERMAL_GROUPS];
    thermal_groups(mc, now);
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {
        native_thermal_now[g] = now[g];
        if (now[g] != THERMAL_NONE && (native_thermal_peak[g] == THERMAL_NONE || now[g] > native_thermal_peak[g])) native_thermal_peak[g] = now[g];
    }
}

// The busiest CPU of each domain over the time since the last sample, in per mille; false when there is no interval to measure over.
bool busyShares(unsigned busy[3]) {
    if (!sheng_cpu_idle_mach) return false;
    const uint64_t t = mach_absolute_time(), dt = t - gLastAbs;
    const bool measured = gLastAbs != 0 && dt != 0;
    gLastAbs = t;
    for (unsigned d = 0; d < 3; ++d) {
        busy[d] = 0;
        for (unsigned c = kDomainFirstCpu[d]; c < kDomainFirstCpu[d] + kDomainCpus[d]; ++c) {
            // c is the physical core (MPIDR Aff1); its scheduler number differs once a core is left out of the topology.
            const int logical = ml_get_cpu_number(c << 8);
            if (logical < 0) continue;
            const uint64_t idle = sheng_cpu_idle_mach(logical), spent = idle - gLastIdle[c];
            gLastIdle[c] = idle;
            if (!measured) continue;
            const unsigned share = spent >= dt ? 0 : (unsigned)(1000 - spent * 1000 / dt);
            if (share > busy[d]) busy[d] = share;
        }
    }
    return measured;
}

void sampleDomains() {
    unsigned busy[3] = {0, 0, 0};
    const bool measured = busyShares(busy);
    const uint32_t pending = gGicd.va ? rd(gGicd, kGicdIspendr1) : 0;
    for (unsigned d = 0; d < 3; ++d) {
        const Window &w = gDomain[d];
        if (!w.va) continue;
        const uint32_t enable = rd(w, kRegEnable) & 1, ctrl = rd(w, kRegDcvsCtrl);
        const uint32_t running = (rd(w, kRegDomainState) & 0xff) * kXoKHz;
        uint32_t voted = 0;
        const unsigned rows = (ctrl & 1) ? kDomainCpus[d] : 1;
        for (unsigned i = 0; i < rows; ++i) {
            const uint32_t level = rd(w, kRegPerfState + 4 * i);
            if (level >= kLutEntries) continue;
            const uint32_t khz = thermal_lut_khz(rd(w, kRegFreqLut + 4 * level));
            if (khz > voted) voted = khz;
        }
        native_thermal_lmh[d][0] = running;
        native_thermal_lmh[d][1] = voted;
        native_thermal_lmh[d][2] = enable;
        native_thermal_lmh[d][3] = ctrl;
        for (unsigned i = 0; i < 3; ++i) native_thermal_lmh[d][4 + i] = rd(w, kRegNearIntrClr[i]);
        native_thermal_lmh[d][7] = gGicd.va ? (pending >> kLimitSpi[d] & 1) : 2;
        if (!enable || !measured) continue;
        thermal_limit &l = gLimit[d];
        thermal_limit_add(&l, busy[d], running, voted, native_thermal_now[THERMAL_GROUP_CPU_D0 + d]);
        native_thermal_limit[d][0] = (int32_t)l.busy;
        native_thermal_limit[d][1] = (int32_t)l.limited;
        native_thermal_limit[d][2] = l.limited_min;
        native_thermal_limit[d][3] = thermal_limit_limited_mean(&l);
        native_thermal_limit[d][4] = l.limited_max;
        native_thermal_limit[d][5] = thermal_limit_free_mean(&l);
        native_thermal_limit[d][6] = l.free_max;
        native_thermal_limit[d][7] = (int32_t)l.lowest_khz;
    }
}

// B4b7 (memfreq): read only. The windows stay mapped for the run; SMEM is unmapped once the pointer is read.
Window gL3, gMccc, gStats;
uint32_t gMemBits;
unsigned gMemSmemRows;

void releaseWindow(Window &w) {if (w.map) w.map->release(); w.map = nullptr; w.va = nullptr;}

void memProbe() {
    uint32_t stage = 0;
    if ((gMemBits & 1) && mapWindow(gL3, memfreq_l3_base)) {
        stage |= 1;
        uint32_t lut[MEMFREQ_LUT_ROWS];
        for (unsigned i = 0; i < MEMFREQ_LUT_ROWS; ++i) lut[i] = rd(gL3, MEMFREQ_L3_LUT + 4 * i);
        native_memfreq[9] = memfreq_lut_rows(lut, MEMFREQ_LUT_ROWS);
    }
    if (gMemBits & 2) {
        Window smem = {};
        QcomSmemPartition global;
        uint32_t at = 0, bytes = 0;
        if (!mapWindow(smem, memfreq_smem_base, memfreq_smem_size)) stage |= 0x80;
        else {
            QcomSmem s = {reinterpret_cast<volatile uint8_t *>(smem.va), memfreq_smem_size};
            if (qcom_smem_partition(&s, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) stage |= 0x80;
            else if (!qcom_smem_find(&s, &global, MEMFREQ_SMEM_ITEM, &at, &bytes) && bytes >= MEMFREQ_SMEM_PERIOD_POINTER + 8) {
                stage |= 2;
                native_memfreq_smem[0] = bytes;
                for (unsigned i = 0; i < MEMFREQ_SMEM_WORDS && MEMFREQ_SMEM_FROM + 4 * i + 4 <= bytes; ++i)
                    native_memfreq_smem[1 + i] = qcom_smem_read32(&s, at + MEMFREQ_SMEM_FROM + 4 * i);
                const uint64_t pointer = qcom_smem_read32(&s, at + MEMFREQ_SMEM_PERIOD_POINTER) |
                                         (uint64_t)qcom_smem_read32(&s, at + MEMFREQ_SMEM_PERIOD_POINTER + 4) << 32;
                native_memfreq[10] = (uint32_t)pointer;
                // Only the address the firmware itself reads the period from: anything else leaves the DDR part unread.
                if (pointer == memfreq_mccc_period) {
                    stage |= 4;
                    if (mapWindow(gMccc, memfreq_mccc_page)) stage |= 8;
                }
            }
            releaseWindow(smem);
        }
    }
    if ((gMemBits & 4) && mapWindow(gStats, memfreq_stats_base) && rd(gStats, MEMFREQ_STATS_DDR) == MEMFREQ_STATS_MAGIC) stage |= 0x10;
    native_memfreq[0] = (gMemBits & 0xff) | stage << 8;
}

void memSample() {
    if (gL3.va) {
        const uint32_t running = (rd(gL3, MEMFREQ_L3_STATE) & 0xff) * kXoKHz, vote = rd(gL3, MEMFREQ_L3_VOTE);
        native_memfreq[2] = rd(gL3, MEMFREQ_L3_ENABLE) & 1;
        native_memfreq[3] = running;
        native_memfreq[4] = vote;
        native_memfreq[5] = vote < MEMFREQ_LUT_ROWS ? thermal_lut_khz(rd(gL3, MEMFREQ_L3_LUT + 4 * vote)) : 0;
        native_memfreq[6] = rd(gL3, MEMFREQ_L3_PERF);
        if (!native_memfreq[7] || running < native_memfreq[7]) native_memfreq[7] = running;
        if (running > native_memfreq[8]) native_memfreq[8] = running;
    }
    if (gMccc.va) {
        const uint32_t period = rd(gMccc, MEMFREQ_MCCC_PERIOD_OFFSET), mhz = memfreq_ddr_mhz(period);
        native_memfreq[11] = period;
        native_memfreq[12] = mhz;
        if (mhz && (!native_memfreq[13] || mhz < native_memfreq[13])) native_memfreq[13] = mhz;
        if (mhz > native_memfreq[14]) native_memfreq[14] = mhz;
    }
    if (gStats.va && (native_memfreq[0] >> 8 & 0x10)) {
        const uint32_t modes = rd(gStats, MEMFREQ_STATS_DDR + 4);
        native_memfreq[15] = modes;
        unsigned k = 0;
        for (uint32_t i = 0; i < modes && i < MEMFREQ_STATS_MODES && k < MEMFREQ_FREQS; ++i) {
            const uint32_t e = MEMFREQ_STATS_DDR + 8 + 16 * i, key = memfreq_freq_key(rd(gStats, e));
            if (!key) continue;
            native_memfreq[16 + 2 * k] = key;
            native_memfreq[17 + 2 * k] = rd(gStats, e + 4);
            ++k;
        }
        for (; k < MEMFREQ_FREQS; ++k) {native_memfreq[16 + 2 * k] = 0; native_memfreq[17 + 2 * k] = 0;}
    }
    native_memfreq[1] = native_memfreq[1] + 1;
}

// B4b8 (ddrpin): the one write this probe makes. Bit 0: one active-only BCM request, MC0 and ACV at the interconnect core's initial
// INT_MAX vote, on TCS 2 of the apps RSC (ThermalProbe.h has the encoding and its sources). Sent once; any failure is recorded in
// native_ddrpin[0] and nothing is retried. The TCS is returned to idle (qcom_rpmh_finish) whatever happened. The vote stays in the BCM
// until the next boot: nothing here lowers it. Bit 1 (off unless asked): the EPSS L3 vote register to the last LUT row.
uint32_t gPinBits;

uint32_t ddrMhzNow() {return gMccc.va ? memfreq_ddr_mhz(rd(gMccc, MEMFREQ_MCCC_PERIOD_OFFSET)) : 0;}

int ddrPinVote(int level = 0) {   // 0: the top vote of ddrpin; 1, 2: ddrvote_kbps
    struct DbCopy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(DDRPIN_CMD_DB_BYTES)); ~DbCopy() {if (bytes) IOFreeData(bytes, DDRPIN_CMD_DB_BYTES);}} copy;
    if (!copy.bytes) return DdrpinNoMemory;
    Window db = {}, rsc = {};
    if (!mapWindow(db, ddrpin_cmd_db_base, DDRPIN_CMD_DB_BYTES)) return DdrpinNoDbMap;
    for (uint32_t i = 0; i < DDRPIN_CMD_DB_BYTES; i += 4) {const uint32_t w = rd(db, i); memcpy(copy.bytes + i, &w, 4);}
    releaseWindow(db);
    ddrpin_bcm mc0 = {}, acv = {};
    int rc = ddrpin_cmd_db_bcm(copy.bytes, DDRPIN_CMD_DB_BYTES, "MC0", &mc0);
    native_ddrpin[1] = (int32_t)mc0.address;
    if (rc) return rc;
    rc = ddrpin_cmd_db_bcm(copy.bytes, DDRPIN_CMD_DB_BYTES, "ACV", &acv);
    native_ddrpin[2] = (int32_t)acv.address;
    if (rc) return rc;
    native_ddrpin[10] = (int32_t)mc0.unit;
    native_ddrpin[11] = (int32_t)(mc0.width | (uint32_t)mc0.vcd << 16);
    native_ddrpin[12] = acv.vcd;
    uint32_t address[2] = {0, 0}, data[2] = {0, 0};
    unsigned mc0At = 0;
    rc = level ? ddrvote_plan(level, &mc0, &acv, address, data, &mc0At) : ddrpin_plan(&mc0, &acv, address, data, &mc0At);
    native_ddrpin[3] = (int32_t)data[mc0At];
    native_ddrpin[4] = (int32_t)data[1 - mc0At];
    if (rc) return rc;
    if (!mapWindow(rsc, ddrpin_rsc_base, DDRPIN_RSC_BYTES)) return DdrpinNoRsc;
    const uint32_t drvId = rd(rsc, 0);
    native_ddrpin[19] = (int32_t)drvId;
    // The command status register is at 0x40 only in the version 3 layout (rpmh-rsc.c rpmh_rsc_reg_offset_ver_3_0); bs84 read 0x30000.
    if (((drvId >> 16) & 0xff) < 3) {releaseWindow(rsc); return DdrpinRscVersion;}
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const uint32_t base = DDRPIN_RSC_TCS + layout.tcs_stride * DDRPIN_TCS;
    rc = DdrpinNoLock;
    {
        AppsSmmuLock owner;   // the keyboard, microphone, USB and video rails send on TCS 2 under this lock
        if (owner.ready() && sm8550_apps_smmu_lock) {
            const uint32_t status = rd(rsc, base + layout.status), control = rd(rsc, base + layout.control),
                           enable = rd(rsc, base + layout.cmd_enable), cmdStatus = 0x40;
            native_ddrpin[15] = (int32_t)((status & 0xff) | (control & 0xff) << 8 | (enable & 0xffff) << 16);
            native_ddrpin[16 + mc0At] = (int32_t)rd(rsc, base + cmdStatus);
            native_ddrpin[17 - mc0At] = (int32_t)rd(rsc, base + layout.cmd_stride + cmdStatus);
            // Idle as Linux v5.4 tcs_is_free read it (RSC_DRV_STATUS non-zero; bs84 read st=1 on every TCS), nothing triggered, no
            // command enabled.
            if (!(status & 1) || control || enable) {
                rc = DdrpinTcsBusy;
            } else {
                QcomRpmhWrite writes[16];
                const unsigned n = qcom_rpmh_active_request(&layout, DDRPIN_TCS, address, data, 2, writes, 16);
                if (!n) rc = DdrpinNoRequest;
                else {
                    for (unsigned i = 0; i < n; ++i) rsc.va[(DDRPIN_RSC_TCS + writes[i].offset) / 4] = writes[i].value;
                    __asm__ volatile("dsb sy" ::: "memory");
                    const uint32_t both = DDRPIN_CMD_ISSUED | DDRPIN_CMD_COMPL, bit = 1u << DDRPIN_TCS;
                    uint32_t s0 = 0, s1 = 0, us = 0;
                    for (; us < DDRPIN_WAIT_US; us += 100) {
                        s0 = rd(rsc, base + cmdStatus);
                        s1 = rd(rsc, base + layout.cmd_stride + cmdStatus);
                        if ((s0 & both) == both && (s1 & both) == both) break;
                        IODelay(100);
                    }
                    native_ddrpin[5] = (int32_t)(mc0At ? s1 : s0);
                    native_ddrpin[6] = (int32_t)(mc0At ? s0 : s1);
                    native_ddrpin[9] = (int32_t)us;
                    native_ddrpin[18] = (int32_t)(((rd(rsc, DDRPIN_RSC_TCS + layout.irq_status) & bit) ? 1u : 0u) |
                                                  ((rd(rsc, DDRPIN_RSC_TCS + 0) & bit) ? 2u : 0u));   // IRQ_ENABLE at +0
                    rc = us < DDRPIN_WAIT_US ? DdrpinDone : DdrpinUnconfirmed;
                }
                const unsigned m = qcom_rpmh_finish(&layout, DDRPIN_TCS, writes, 16);
                for (unsigned i = 0; i < m; ++i) rsc.va[(DDRPIN_RSC_TCS + writes[i].offset) / 4] = writes[i].value;
                __asm__ volatile("dsb sy" ::: "memory");
            }
        }
    }
    releaseWindow(rsc);
    return rc;
}

void ddrPin() {
    native_ddrpin[13] = -1;
    native_ddrpin[14] = (int32_t)gPinBits;
    native_ddrpin[0] = DdrpinStarted;
    if (gPinBits & 1) {
        native_ddrpin[7] = (int32_t)ddrMhzNow();
        native_ddrpin[0] = ddrPinVote();
        if (native_ddrpin[0] > 0) {
            IOSleep(DDRPIN_SETTLE_MS);
            native_ddrpin[8] = (int32_t)ddrMhzNow();
        }
    } else native_ddrpin[0] = DdrpinOff;
    // Bit 1, separately approved only: osm-l3.c writes the index of the first LUT row at or above the request, the last row for more.
    if ((gPinBits & 2) && gL3.va && native_memfreq[9] && (rd(gL3, MEMFREQ_L3_ENABLE) & 1)) {
        const uint32_t index = native_memfreq[9] - 1;
        gL3.va[MEMFREQ_L3_VOTE / 4] = index;
        __asm__ volatile("dsb sy" ::: "memory");
        native_ddrpin[13] = (int32_t)index;
    }
}

uint32_t gDdrVoteOn;            // ddr-vote=1
volatile int gDdrVoteLevel;     // the last step that was confirmed, 0 before the first
volatile uint8_t gDdrVoteBusy;

IOLock *gBoostLock = nullptr;
IOLock *gBoostSnapLock = nullptr; // Release-published after gBoostLock is initialized and the first sample is published.
ShengThermalBoostSnapshot gBoostSnap = {};

uint32_t readSleeping() {
    return (&sheng_system_sleeping && __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0) ? 1u : 0u;
}

void publishBoostSnapshot(uint32_t sampleCount) {
    if (!gBoostLock) return;
    uint64_t doneNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &doneNs);
    const uint32_t effPeriodMs = gPeriodMs;
    IOLockLock(gBoostLock);
    gBoostSnap.sample_ns = doneNs;
    gBoostSnap.period_ms = effPeriodMs;
    gBoostSnap.sample_count = sampleCount;
    gBoostSnap.over_any = (native_thermal_over[0] | native_thermal_over[1] | native_thermal_over[2]) != 0 ? 1u : 0u;
    for (unsigned d = 0; d < 3; ++d) {
        gBoostSnap.cpu_mc[d] = native_thermal_now[THERMAL_GROUP_CPU_D0 + d];
        gBoostSnap.lmh_pending[d] = native_thermal_lmh[d][7];
    }
    gBoostSnap.gpu_mc = native_thermal_now[THERMAL_GROUP_GPU];
    gBoostSnap.mem_mc = native_thermal_mc[1][9];
    gBoostSnap.pressure_level = &sheng_thermal_pressure_level
        ? __atomic_load_n(&sheng_thermal_pressure_level, __ATOMIC_ACQUIRE) : 0u;
    IOLockUnlock(gBoostLock);
}

void samplerThread(void *, wait_result_t) {
    bool wasSleeping = false;
    unsigned tickAccumMs = 500u;
    for (;;) {
        const uint32_t sleeping = readSleeping();
        // S9U keeps sampling at the requested rate even with the panel off.
        const uint32_t period = thermal_sampler_period_ms(gPeriodMs, sleeping, 0u);
        if (period == 0u) {
            wasSleeping = true;
            IOSleep(100);
            continue;
        }
        if (wasSleeping) {
            wasSleeping = false;
            gLastAbs = 0;
            tickAccumMs = 500u;
        }
        IOSleep(period);
        if (readSleeping()) {
            wasSleeping = true;
            continue;
        }
        sheng_thermal_sample();
        tickAccumMs += period;
        if (tickAccumMs >= 500u) {
            tickAccumMs = 0u;
            if (sheng_thermal_level_tick) sheng_thermal_level_tick();
        }
    }
}

}  // namespace

extern "C" bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *out) {
    if (!out) return false;
    IOLock *lock = __atomic_load_n(&gBoostSnapLock, __ATOMIC_ACQUIRE);
    if (!lock) return false;
    IOLockLock(lock);
    const ShengThermalBoostSnapshot copy = gBoostSnap;
    IOLockUnlock(lock);
    if (copy.sample_count == 0 || copy.sample_ns == 0) return false;
    *out = copy;
    return true;
}

extern "C" void sheng_thermal_sample(void) {
    if (!gReady || readSleeping() || __atomic_test_and_set(&gBusy, __ATOMIC_ACQUIRE)) return;
    sampleTemperatures();
    sampleDomains();
    if (gMemBits) memSample();
    const uint32_t count = native_thermal_info[1] + 1;
    native_thermal_info[1] = count;
    native_thermal_info[0] = 2;
    publishBoostSnapshot(count);
    __atomic_clear(&gBusy, __ATOMIC_RELEASE);
}

extern "C" void sheng_thermal_probe(void) {
    unsigned mode = 0, periodMs = 0, cpufreqBoost = 0;
    const bool hasThermal = PE_parse_boot_argn("thermal", &mode, sizeof(mode)) != 0;
    PE_parse_boot_argn("thermal-ms", &periodMs, sizeof(periodMs));
    if (!hasThermal && PE_parse_boot_argn("cpufreq-boost", &cpufreqBoost, sizeof(cpufreqBoost)) && cpufreqBoost) {
        mode = 1;
        if (!periodMs) periodMs = 200;
    }
    if (!mode || gReady || native_thermal_info[0]) return;
    native_thermal_info[2] = (mode & 0xff) | periodMs << 8;
    for (unsigned c = 0; c < THERMAL_CONTROLLERS; ++c) {
        if (!mapWindow(gTm[c], thermal_tm_base[c])) {native_thermal_info[0] = 0x10 + c; return;}
        if (!mapWindow(gSrot[c], thermal_srot_base[c])) {native_thermal_info[0] = 0x13 + c; return;}
        native_thermal_info[3 + c] = rd(gSrot[c], THERMAL_SROT_VERSION);
        gCtrl[c] = rd(gSrot[c], THERMAL_SROT_CTRL);
        native_thermal_info[6 + c] = gCtrl[c];
        for (unsigned s = 0; s < THERMAL_SENSORS; ++s) native_thermal_mc[c][s] = THERMAL_NONE;
    }
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {native_thermal_now[g] = THERMAL_NONE; native_thermal_peak[g] = THERMAL_NONE;}
    for (unsigned d = 0; d < 3; ++d) {
        mapWindow(gDomain[d], kDomainBase[d]);
        thermal_limit_init(&gLimit[d]);
        for (unsigned i = 2; i < 7; ++i) native_thermal_limit[d][i] = THERMAL_NONE;
    }
    mapWindow(gGicd, kGicd);
    // B4b7: memfreq=<bits> (bit 0 L3, bit 1 DDR clock, bit 2 DDR stats counts); BootWatchdogPolicy.c sets 1.
    PE_parse_boot_argn("memfreq", &gMemBits, sizeof(gMemBits));
    gMemBits &= 7;
    if (gMemBits) memProbe();
    // B4b8: ddrpin=<bits> (bit 0 the DDR vote, bit 1 the L3 vote); BootWatchdogPolicy.c sets 1. After memProbe, so the DDR clock is
    // read before and after when memfreq bit 1 is on.
    PE_parse_boot_argn("ddrpin", &gPinBits, sizeof(gPinBits));
    gPinBits &= 3;
    if (gPinBits) ddrPin();
    if (!PE_parse_boot_argn("ddr-vote", &gDdrVoteOn, sizeof(gDdrVoteOn)) || gDdrVoteOn != 1 || gPinBits) gDdrVoteOn = 0;
    gBoostLock = IOLockAlloc();
    if (periodMs) gPeriodMs = periodMs < 10 ? 10 : periodMs;   // a sample is about seventy register reads; faster than this measures the probe
    native_thermal_info[0] = 1;
    gReady = true;
    sheng_thermal_sample();
    if (gBoostLock) __atomic_store_n(&gBoostSnapLock, gBoostLock, __ATOMIC_RELEASE);
    if (periodMs) {
        thread_t thread = nullptr;
        if (kernel_thread_start(samplerThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    }
}

// kern.thor_ddr_vote. No vote is sent before the first write; after one only the other step or a reset changes it.
extern "C" int thor_ddr_vote_get(void) {return gDdrVoteLevel;}
extern "C" int thor_ddr_vote_set(int level) {
    if (!gReady || !gDdrVoteOn || !gMccc.va) return ENOTSUP;      // memfreq bit 1 is needed: no vote without the read back
    if (!ddrvote_kbps(level)) return EINVAL;
    if (__atomic_exchange_n(&gDdrVoteBusy, 1, __ATOMIC_ACQUIRE)) return EBUSY;
    native_ddrpin[14] = 4;
    native_ddrpin[7] = (int32_t)ddrMhzNow();
    const int rc = ddrPinVote(level);
    native_ddrpin[0] = rc;
    if (rc > 0) {IOSleep(DDRPIN_SETTLE_MS); native_ddrpin[8] = (int32_t)ddrMhzNow();}
    if (rc == DdrpinDone) gDdrVoteLevel = level;
    __atomic_store_n(&gDdrVoteBusy, 0, __ATOMIC_RELEASE);
    return rc == DdrpinDone ? 0 : EIO;
}
// kern.thor_temps: the hottest group now in millidegrees (-1 none), the sample count, the DDR clock now (0 not read), the vote state.
extern "C" int thor_temps_text(char *out, size_t size) {
    int32_t hot = THERMAL_NONE;
    if (gReady) for (unsigned g = 0; g < THERMAL_GROUPS; ++g) if (native_thermal_now[g] != THERMAL_NONE && native_thermal_now[g] > hot) hot = native_thermal_now[g];
    return snprintf(out, size, "hot_mc=%d samples=%u ddr_mhz=%u vote=%d st=%d", hot == THERMAL_NONE ? -1 : hot, native_thermal_info[1],
                    gReady ? ddrMhzNow() : 0u, gDdrVoteLevel, native_ddrpin[0]);
}

// The boot log's rows, one per index from 0 (ThermalProbe.h describes each): [thermal], [thermal lmh], [thermal limit], one
// [thermal raw] per controller and (B4b7, memfreq set) [thermal mem], then [thermal mem smem] in the first four rounds when
// memfreq bit 1 found SMEM item 603. BootLog.c asks for indices 0..7, so these are the last two it can take. Returns the row's length, 0 when there is no row with that index.
extern "C" unsigned sheng_thermal_row(unsigned index, char *row, unsigned size) {
    if (!gReady || !row || size < 2) return 0;
    if (index == 0) {
        int32_t now[THERMAL_GROUPS], peak[THERMAL_GROUPS];
        for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {now[g] = native_thermal_now[g]; peak[g] = native_thermal_peak[g];}
        return thermal_row_groups(row, size, native_thermal_info[1], now, peak);
    }
    if (index == 1) {
        uint32_t lmh[3][8];
        for (unsigned d = 0; d < 3; ++d) for (unsigned i = 0; i < 8; ++i) lmh[d][i] = native_thermal_lmh[d][i];
        return thermal_row_lmh(row, size, lmh);
    }
    if (index == 2) {
        int32_t limit[3][8];
        for (unsigned d = 0; d < 3; ++d) for (unsigned i = 0; i < 8; ++i) limit[d][i] = native_thermal_limit[d][i];
        return thermal_row_limit(row, size, limit);
    }
    if (index == 3 + THERMAL_CONTROLLERS) {
        // B4b7: [thermal mem], once a log round; the lowest/highest pairs restart after it. B4b8: the pin vote's fields at the end.
        if (!gMemBits && !gPinBits) return 0;
        uint32_t m[MEMFREQ_WORDS];
        for (unsigned i = 0; i < MEMFREQ_WORDS; ++i) m[i] = native_memfreq[i];
        native_memfreq[7] = 0; native_memfreq[8] = 0; native_memfreq[13] = 0; native_memfreq[14] = 0;
        int32_t p[DDRPIN_WORDS];
        for (unsigned i = 0; i < DDRPIN_WORDS; ++i) p[i] = native_ddrpin[i];
        return thermal_row_mem_pin(row, thermal_row_mem(row, size, m), size, p);
    }
    if (index == 4 + THERMAL_CONTROLLERS) {
        if (!(native_memfreq[0] >> 8 & 2) || gMemSmemRows >= 4) return 0;
        ++gMemSmemRows;
        uint32_t w[MEMFREQ_SMEM_WORDS];
        for (unsigned i = 0; i < MEMFREQ_SMEM_WORDS; ++i) w[i] = native_memfreq_smem[1 + i];
        return thermal_row_mem_smem(row, size, native_memfreq_smem[0], w);
    }
    const unsigned c = index - 3;
    if (c >= THERMAL_CONTROLLERS) return 0;
    int32_t mc[THERMAL_SENSORS];
    for (unsigned s = 0; s < THERMAL_SENSORS; ++s) mc[s] = native_thermal_mc[c][s];
    return thermal_row_raw(row, size, c, native_thermal_info[3 + c], native_thermal_info[6 + c], native_thermal_over[c], mc);
}
