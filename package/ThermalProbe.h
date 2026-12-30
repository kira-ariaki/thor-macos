/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The SM8550 temperature sensors, as data and arithmetic a host test can run (tests/thermal_host.c); ThermalProbe.cpp does the register
 * access. Everything here is read only.
 *
 * Three TSENS v2 controllers (sm8550.dtsi thermal-sensor@c271000, @c272000, @c273000, "qcom,tsens-v2", 16 sensors each). Each has a TM
 * block and an SROT block. tsens-v2.c: TM Sn_STATUS at 0xa0 + 4 * n holds the last temperature in bits 11:0 (signed, tenths of a degree
 * Celsius), the valid bit 21 and the threshold bits 16 to 20 (min, lower, upper, critical, max: 1 = violated); SROT 0x0 is the hardware
 * version (major in 31:28, minor in 27:16), SROT 0x4 the control word (bit 0 controller enabled, bits 18:3 one enable per sensor).
 * tsens.c reads a status word up to three times until the valid bit is set, and otherwise takes a value two consecutive reads agree on.
 *
 * What each sensor measures is the thermal-zones table of sm8550.dtsi. That table names sensors 4 to 7 of the third controller twice
 * (cdsp0..3 and gpuss-3..6) and gives no zone to sensors 4 to 7 of the second and 9 to 15 of the third; those are kept as unnamed. The
 * CPU numbers are the device tree's, which are XNU's: cpus 0 to 2 are frequency domain 0, cpus 3 to 6 domain 1, cpu 7 domain 2
 * (qcom,freq-domain in sm8550.dtsi). The zones' trip points there: CPU cores 90 and 95 degrees passive, 110 critical; GPU 85 passive,
 * 90 hot, 110 critical. */
#ifndef SHENG_THERMAL_PROBE_H
#define SHENG_THERMAL_PROBE_H
#include <stdint.h>
#include <stdarg.h>
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#endif

enum {
    THERMAL_CONTROLLERS = 3, THERMAL_SENSORS = 16,
    THERMAL_TM_STATUS = 0xa0,                       /* + 4 * sensor */
    THERMAL_STATUS_TEMP_MASK = 0xfff, THERMAL_STATUS_VALID = 1u << 21,
    THERMAL_STATUS_FLAGS_SHIFT = 16, THERMAL_STATUS_FLAGS_MASK = 0x1f,   /* min, lower, upper, critical, max */
    THERMAL_SROT_VERSION = 0x0, THERMAL_SROT_CTRL = 0x4,
    THERMAL_CTRL_ENABLE = 1u << 0, THERMAL_CTRL_SENSOR_SHIFT = 3,
    THERMAL_WINDOW = 0x1000,
    THERMAL_READ_TRIES = 3,
    THERMAL_NONE = INT32_MIN                        /* no reading: sensor disabled, or no stable value */
};
#ifdef __APPLE__
#define SHENG_THERMAL_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define SHENG_THERMAL_RO_CONST
#endif
/* TM and SROT bases of the three controllers. */
static const uint64_t thermal_tm_base[THERMAL_CONTROLLERS] SHENG_THERMAL_RO_CONST = {0x0c271000, 0x0c272000, 0x0c273000};
static const uint64_t thermal_srot_base[THERMAL_CONTROLLERS] SHENG_THERMAL_RO_CONST = {0x0c222000, 0x0c223000, 0x0c224000};

/* The groups a row reports: the hottest sensor of each. The first three are the CPU frequency domains in order. */
enum {
    THERMAL_GROUP_CPU_D0, THERMAL_GROUP_CPU_D1, THERMAL_GROUP_CPU_D2, THERMAL_GROUP_CPUSS, THERMAL_GROUP_GPU, THERMAL_GROUP_MODEM,
    THERMAL_GROUP_OTHER, THERMAL_GROUP_UNNAMED, THERMAL_GROUPS
};
static const char *const thermal_group_name[THERMAL_GROUPS] = {"cpu0-2", "cpu3-6", "cpu7", "cpuss", "gpu", "modem", "other", "unnamed"};

/* The group of each sensor, [controller][sensor]. */
#define TG(x) THERMAL_GROUP_##x
static const uint8_t thermal_group_of[THERMAL_CONTROLLERS][THERMAL_SENSORS] SHENG_THERMAL_RO_CONST = {
    /* aoss0, cpuss0..3, cpu3 top/bottom, cpu4, cpu5, cpu6, cpu7 top/middle/bottom */
    {TG(OTHER), TG(CPUSS), TG(CPUSS), TG(CPUSS), TG(CPUSS), TG(CPU_D1), TG(CPU_D1), TG(CPU_D1), TG(CPU_D1), TG(CPU_D1), TG(CPU_D1),
     TG(CPU_D1), TG(CPU_D1), TG(CPU_D2), TG(CPU_D2), TG(CPU_D2)},
    /* aoss1, cpu0..2, four without a zone, video, mem, modem0..3, camera0..1 */
    {TG(OTHER), TG(CPU_D0), TG(CPU_D0), TG(CPU_D0), TG(UNNAMED), TG(UNNAMED), TG(UNNAMED), TG(UNNAMED), TG(OTHER), TG(OTHER), TG(MODEM),
     TG(MODEM), TG(MODEM), TG(MODEM), TG(OTHER), TG(OTHER)},
    /* aoss2, gpuss-0..7, seven without a zone */
    {TG(OTHER), TG(GPU), TG(GPU), TG(GPU), TG(GPU), TG(GPU), TG(GPU), TG(GPU), TG(GPU), TG(UNNAMED), TG(UNNAMED), TG(UNNAMED),
     TG(UNNAMED), TG(UNNAMED), TG(UNNAMED), TG(UNNAMED)},
};
#undef TG

/* Millidegrees Celsius of a status word's temperature field. */
static inline int32_t thermal_status_mc(uint32_t status)
{
    const uint32_t field = status & THERMAL_STATUS_TEMP_MASK;
    const int32_t tenths = (field & 0x800) ? (int32_t)field - 0x1000 : (int32_t)field;
    return tenths * 100;
}

/* One sensor from up to three reads of its status word, in the order read: the first valid one, otherwise the value two consecutive
 * reads agree on (the later of the two), otherwise none. Returns 1 with *mc set, 0 for none. */
static inline int thermal_pick(const uint32_t *status, unsigned reads, int32_t *mc)
{
    for (unsigned i = 0; i < reads; ++i)
        if (status[i] & THERMAL_STATUS_VALID) {*mc = thermal_status_mc(status[i]); return 1;}
    for (unsigned i = 1; i < reads; ++i)
        if ((status[i] & THERMAL_STATUS_TEMP_MASK) == (status[i - 1] & THERMAL_STATUS_TEMP_MASK)) {*mc = thermal_status_mc(status[i]); return 1;}
    return 0;
}

/* Whether a controller's control word enables a sensor. */
static inline int thermal_sensor_enabled(uint32_t ctrl, unsigned sensor)
{
    return (ctrl & THERMAL_CTRL_ENABLE) && ((ctrl >> (THERMAL_CTRL_SENSOR_SHIFT + sensor)) & 1u);
}

/* The hottest reading of each group; a group without a reading is THERMAL_NONE. */
static inline void thermal_groups(const int32_t mc[THERMAL_CONTROLLERS][THERMAL_SENSORS], int32_t out[THERMAL_GROUPS])
{
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) out[g] = THERMAL_NONE;
    for (unsigned c = 0; c < THERMAL_CONTROLLERS; ++c)
        for (unsigned s = 0; s < THERMAL_SENSORS; ++s) {
            const unsigned g = thermal_group_of[c][s];
            if (mc[c][s] != THERMAL_NONE && (out[g] == THERMAL_NONE || mc[c][s] > out[g])) out[g] = mc[c][s];
        }
}

/* The frequency limit against the temperature, per CPU frequency domain. A sample is busy when the domain's busiest CPU was at least
 * 90 % busy over the sampling interval, and limited when the domain then ran under 80 % of the frequency voted for it. The running
 * frequency also drops while a whole cluster idles, and it is read at one instant; a cluster with a CPU that busy is rarely all idle
 * at that instant (the reasoning of the governor's ramp count, CpuFreqProbe.cpp), which a half-busy one over these longer intervals
 * would be. Limited samples at a low temperature say the limit is not thermal; limited samples only near the trip points, and free
 * ones below them, say it is. Temperatures are the domain's hottest core sensor. */
struct thermal_limit {
    uint32_t busy, limited;                 /* samples */
    int32_t limited_min, limited_max;       /* millidegrees over the limited samples; THERMAL_NONE while there is none */
    int64_t limited_sum;
    int32_t free_max;                       /* over the busy samples that were not limited */
    int64_t free_sum;
    uint32_t lowest_khz;                    /* lowest running frequency in a limited sample */
};
static inline void thermal_limit_init(struct thermal_limit *l)
{
    l->busy = l->limited = 0;
    l->limited_min = l->limited_max = l->free_max = THERMAL_NONE;
    l->limited_sum = l->free_sum = 0;
    l->lowest_khz = 0;
}
/* busy_pm: the busiest CPU's busy share in per mille. Returns 1 when the sample counted as limited. */
static inline int thermal_limit_add(struct thermal_limit *l, unsigned busy_pm, uint32_t running_khz, uint32_t voted_khz, int32_t mc)
{
    if (busy_pm < 900 || !voted_khz || !running_khz || mc == THERMAL_NONE) return 0;
    l->busy++;
    if ((uint64_t)running_khz * 5 >= (uint64_t)voted_khz * 4) {
        if (l->free_max == THERMAL_NONE || mc > l->free_max) l->free_max = mc;
        l->free_sum += mc;
        return 0;
    }
    l->limited++;
    if (l->limited_min == THERMAL_NONE || mc < l->limited_min) l->limited_min = mc;
    if (l->limited_max == THERMAL_NONE || mc > l->limited_max) l->limited_max = mc;
    l->limited_sum += mc;
    if (!l->lowest_khz || running_khz < l->lowest_khz) l->lowest_khz = running_khz;
    return 1;
}
static inline int32_t thermal_limit_limited_mean(const struct thermal_limit *l)
{
    return l->limited ? (int32_t)(l->limited_sum / (int64_t)l->limited) : THERMAL_NONE;
}
static inline int32_t thermal_limit_free_mean(const struct thermal_limit *l)
{
    return l->busy > l->limited ? (int32_t)(l->free_sum / (int64_t)(l->busy - l->limited)) : THERMAL_NONE;
}

/* A frequency LUT row of an EPSS domain in kHz (qcom-cpufreq-hw.c: bits 31:30 the source, 7:0 the multiple of the 19.2 MHz reference;
 * source 0 is GPLL0 / 2). */
static inline uint32_t thermal_lut_khz(uint32_t row)
{
    return (row >> 30) ? 19200u * (row & 0xff) : 300000u;
}

/* The boot log's rows. Each function writes one row into row (size bytes, always terminated) and returns its length. */
static inline unsigned thermal_put(char *row, unsigned n, unsigned size, const char *format, ...) __attribute__((format(printf, 4, 5)));
static inline unsigned thermal_put(char *row, unsigned n, unsigned size, const char *format, ...)
{
    if (n + 1 >= size) return n;
    va_list arguments;
    va_start(arguments, format);
    const int written = vsnprintf(row + n, size - n, format, arguments);
    va_end(arguments);
    if (written < 0) return n;
    return (unsigned)written >= size - n ? size - 1 : n + (unsigned)written;
}
/* "45.3" for 45300 millidegrees, "-" for no reading. */
static inline unsigned thermal_put_degrees(char *row, unsigned n, unsigned size, int32_t mc)
{
    if (mc == THERMAL_NONE) return thermal_put(row, n, size, "-");
    const int32_t tenths = mc / 100, magnitude = tenths < 0 ? -tenths : tenths;
    return thermal_put(row, n, size, "%s%d.%d", tenths < 0 ? "-" : "", magnitude / 10, magnitude % 10);
}
/* [thermal] n=<samples> then per group "<name> <now>/<hottest since boot>", degrees Celsius. */
static inline unsigned thermal_row_groups(char *row, unsigned size, uint32_t samples, const int32_t now[THERMAL_GROUPS],
                                          const int32_t peak[THERMAL_GROUPS])
{
    static const char fmt_head[] SHENG_THERMAL_RO_CONST = "[thermal] n=%u";
    unsigned n = thermal_put(row, 0, size, fmt_head, samples);
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {
        n = thermal_put(row, n, size, " %s ", thermal_group_name[g]);
        n = thermal_put_degrees(row, n, size, now[g]);
        n = thermal_put(row, n, size, "/");
        n = thermal_put_degrees(row, n, size, peak[g]);
    }
    return n;
}
/* [thermal lmh] per frequency domain "d<n> <running>/<voted> MHz en<enable> ctl<dcvs control> irq<limit interrupt pending>
 * <0x300>/<0x304>/<0x30c>"; lmh is ThermalProbe.cpp's native_thermal_lmh. */
static inline unsigned thermal_row_lmh(char *row, unsigned size, const uint32_t lmh[3][8])
{
    static const char fmt_head[] SHENG_THERMAL_RO_CONST = "[thermal lmh]";
    static const char fmt_dom[] SHENG_THERMAL_RO_CONST = " d%u %u/%u MHz en%u ctl%x irq%u %x/%x/%x%s";
    unsigned n = thermal_put(row, 0, size, fmt_head);
    for (unsigned d = 0; d < 3; ++d)
        n = thermal_put(row, n, size, fmt_dom, d, lmh[d][0] / 1000, lmh[d][1] / 1000, lmh[d][2], lmh[d][3],
                        lmh[d][7], lmh[d][4], lmh[d][5], lmh[d][6], d < 2 ? " |" : "");
    return n;
}
/* [thermal limit] per frequency domain "d<n> <busy samples>/<limited> at <min>/<mean>/<max> free <mean>/<max> low <MHz>": the
 * temperature of the domain's hottest core over the limited samples, over the busy samples that were not limited, and the lowest
 * running frequency in a limited sample; limit is ThermalProbe.cpp's native_thermal_limit. */
static inline unsigned thermal_row_limit(char *row, unsigned size, const int32_t limit[3][8])
{
    static const char fmt_head[] SHENG_THERMAL_RO_CONST = "[thermal limit]";
    static const char fmt_dom[] SHENG_THERMAL_RO_CONST = " d%u %d/%d at ";
    static const char fmt_free[] SHENG_THERMAL_RO_CONST = " free ";
    static const char fmt_low[] SHENG_THERMAL_RO_CONST = " low %d MHz%s";
    unsigned n = thermal_put(row, 0, size, fmt_head);
    for (unsigned d = 0; d < 3; ++d) {
        n = thermal_put(row, n, size, fmt_dom, d, limit[d][0], limit[d][1]);
        n = thermal_put_degrees(row, n, size, limit[d][2]);
        n = thermal_put(row, n, size, "/");
        n = thermal_put_degrees(row, n, size, limit[d][3]);
        n = thermal_put(row, n, size, "/");
        n = thermal_put_degrees(row, n, size, limit[d][4]);
        n = thermal_put(row, n, size, fmt_free);
        n = thermal_put_degrees(row, n, size, limit[d][5]);
        n = thermal_put(row, n, size, "/");
        n = thermal_put_degrees(row, n, size, limit[d][6]);
        n = thermal_put(row, n, size, fmt_low, limit[d][7] / 1000, d < 2 ? " |" : "");
    }
    return n;
}
/* S9U B4b7: the memory clocks, read only (ThermalProbe.cpp memfreq=<bits> has the sources). native_memfreq words:
 *   [0] memfreq bits | stage << 8 (1 L3 mapped, 2 SMEM item 603 found, 4 its pointer is 0x240ba050, 8 the MCCC page mapped,
 *       0x10 the DDR stats magic matched, 0x80 SMEM not mapped or no global partition), [1] samples,
 *   [2] L3 enable bit 0, [3] L3 running kHz (state 0x20), [4] L3 vote index (0x90), [5] the vote's kHz (LUT), [6] perf state (0x320),
 *   [7] [8] lowest and highest running kHz since the last row, [9] LUT rows until two equal ones (osm-l3.c),
 *   [10] the pointer SMEM item 603 holds at +0xc0 (low 32 bits), [11] the DDR clock period word, [12] DDR MHz (1000000 / period),
 *   [13] [14] lowest and highest DDR MHz since the last row,
 *   [15] DDR stats modes, [16 + 2k] [17 + 2k] for k < 8: a frequency entry (MHz << 16 | clock plan) and its count. */
enum {
    MEMFREQ_WORDS = 32, MEMFREQ_FREQS = 8,
    MEMFREQ_L3_ENABLE = 0x0, MEMFREQ_L3_STATE = 0x20, MEMFREQ_L3_VOTE = 0x90, MEMFREQ_L3_LUT = 0x100, MEMFREQ_L3_PERF = 0x320,
    MEMFREQ_LUT_ROWS = 40,
    MEMFREQ_STATS_DDR = 0xb8, MEMFREQ_STATS_MODES = 20,
    MEMFREQ_SMEM_ITEM = 603, MEMFREQ_SMEM_PERIOD_POINTER = 0xc0,
    MEMFREQ_MCCC_PERIOD_OFFSET = 0x50,
};
#define MEMFREQ_STATS_MAGIC 0xa1157a75u
static const uint64_t memfreq_l3_base = 0x17d90000, memfreq_stats_base = 0x0c3f0000, memfreq_mccc_page = 0x240ba000;
static const uint64_t memfreq_mccc_period = 0x240ba050, memfreq_smem_base = 0x81d00000;
static const uint32_t memfreq_smem_size = 0x200000;

/* MHz of a DDR clock period word (picoseconds: DDRInfoDxe divides 1000000 by it); 0 for none. */
static inline uint32_t memfreq_ddr_mhz(uint32_t period) {return period ? 1000000u / period : 0;}
/* A DDR stats entry name that is a frequency entry (qcom_stats.c: bits 15:8 = 1) with a frequency: MHz << 16 | clock plan; else 0. */
static inline uint32_t memfreq_freq_key(uint32_t name)
{
    if (((name >> 8) & 0xff) != 1 || !(name >> 16)) return 0;
    return (name & 0xffff0000u) | (name & 0x1f);
}
/* Rows of an EPSS LUT up to two equal frequencies in a row (osm-l3.c), at most MEMFREQ_LUT_ROWS. */
static inline unsigned memfreq_lut_rows(const uint32_t *lut, unsigned n)
{
    unsigned i = 0;
    for (uint32_t prev = 0; i < n; ++i) {
        const uint32_t khz = thermal_lut_khz(lut[i]);
        if (i && khz == prev) break;
        prev = khz;
    }
    return i;
}
/* [thermal mem] n=<samples> st=<stage> | l3 en<e> <running>/<vote> MHz v<index> p<perf> <lo>-<hi> rows<r> | ddr <MHz> MHz
 * <lo>-<hi> period <ps> at <pointer> | stats <modes>: <MHz>/<plan>x<count> ...; a part whose bit is off prints "off". */
static inline unsigned thermal_row_mem(char *row, unsigned size, const uint32_t m[MEMFREQ_WORDS])
{
    const uint32_t bits = m[0] & 0xff, stage = m[0] >> 8;
    unsigned n = thermal_put(row, 0, size, "[thermal mem] n=%u st=%x |", m[1], stage);
    if (bits & 1) n = thermal_put(row, n, size, " l3 en%u %u/%u MHz v%u p%u %u-%u rows%u", m[2], m[3] / 1000, m[5] / 1000, m[4], m[6], m[7] / 1000,
                                  m[8] / 1000, m[9]);
    else n = thermal_put(row, n, size, " l3 off");
    if (bits & 2) n = thermal_put(row, n, size, " | ddr %u MHz %u-%u period %u at %x", m[12], m[13], m[14], m[11], m[10]);
    else n = thermal_put(row, n, size, " | ddr off");
    if (bits & 4) {
        n = thermal_put(row, n, size, " | stats %u:", m[15]);
        for (unsigned k = 0; k < MEMFREQ_FREQS && m[16 + 2 * k]; ++k)
            n = thermal_put(row, n, size, " %u/%ux%u", m[16 + 2 * k] >> 16, m[16 + 2 * k] & 0x1f, m[17 + 2 * k]);
    } else n = thermal_put(row, n, size, " | stats off");
    return n;
}
/* [thermal mem smem] item 603 <bytes>: the words at +0x48..+0xd4 in hex (DDRInfoDxe's table: its GetDDRFreq follows the pointer at
 * +0xc0; the maximum enabled frequency walks 8-byte rows from +0x48 with the current index in the byte at +0xb8), printed in the
 * first four log rounds so the SHUB/LLCC fields can be decoded offline. */
enum {MEMFREQ_SMEM_FROM = 0x48, MEMFREQ_SMEM_WORDS = 36};
static inline unsigned thermal_row_mem_smem(char *row, unsigned size, uint32_t bytes, const uint32_t w[MEMFREQ_SMEM_WORDS])
{
    unsigned n = thermal_put(row, 0, size, "[thermal mem smem] item 603 %u:", bytes);
    for (unsigned i = 0; i < MEMFREQ_SMEM_WORDS; ++i) n = thermal_put(row, n, size, " %x", w[i]);
    return n;
}
/* S9U B4b8: ddrpin=<bits> (ThermalProbe.cpp ddrPin has the sequence). Bit 0 votes the DDR to its highest level once per boot: one
 * active-only request on TCS 2 of the apps RSC (DRV 2 at 0x17a20000, TCSs at +0xd00; shared with the keyboard, microphone, USB and video
 * rails under AppsSmmuLock) carrying the two BCMs of the ebi node, exactly as Linux's interconnect driver builds them:
 *   - sm8550.c: ebi (channels 4, buswidth 4) has the BCMs ACV (enable_mask 0x8) and MC0 (keepalive), in mc_virt_bcms order;
 *   - icc-rpmh.c qcom_icc_bcm_init: address and aux data (unit, width, vcd) from the command database, vote_scale 1000;
 *   - bcm-voter.c bcm_aggregate / bcm_aggregate_mask, then tcs_cmd_gen (BCM_TCS_CMD of tcs.h: commit 30, valid 29, x 27:14, y 13:0,
 *     each vote clamped to 0x3fff) in the order of tcs_list_gen (list stably sorted by vcd, commit on the last BCM of each vcd);
 *   - the bandwidth is INT_MAX kBps for both average and peak: the interconnect core's initial vote (core.c icc_node_add when the
 *     provider has no get_bw, as in the tablet's 7.2.0-rc3; master since 11a44c6087c6 reads the firmware's vote back instead), and
 *     what any consumer asking for the most gets. Tablet Ubuntu keeps that vote on mc_virt because its sync_state never ran
 *     (interconnect-1 state_synced=0, measured 2026-11-23), and ftrace there showed it on the wire: MC0 0x50000 = 0x6fffffff,
 *     ACV 0x50068 = 0x60000008.
 * The BCM takes the lowest level whose threshold reaches the vote, the top one when the vote is above all of them, so a clamped vote
 * is the highest DDR level the AOP allows; ddrpin_plan refuses (DdrpinNotTop) when the aux data would give anything else. Bit 1 (default off, needs its own approval) writes the EPSS L3 vote register 0x90 with the
 * last LUT row, as osm-l3.c qcom_osm_l3_set does for a bandwidth above every row. Nothing here touches hardware; the .cpp does.
 * native_ddrpin words:
 *   [0] status (DdrpinStatus), [1] [2] MC0 and ACV addresses, [3] [4] the data words sent to them, [5] [6] their TCS command status
 *   after the request (bit 8 issued, bit 16 completed; rpmh-rsc.c CMD_STATUS_*), [7] [8] DDR MHz before and 5 ms after (0: memfreq bit 1
 *   off), [9] microseconds until both commands read completed (or the 20 ms limit), [10] MC0 aux unit, [11] MC0 aux width | vcd << 16,
 *   [12] ACV aux vcd, [13] the L3 index voted (-1 none), [14] the ddrpin bits asked, [15] TCS 2's status | control << 8 | enable << 16
 *   as found before the request, [16] [17] MC0 and ACV command status before the trigger (a completed bit left by the last user of
 *   TCS 2 would read as done; these show whether the bits were already set), [18] the DRV's interrupt status bit of TCS 2 after the
 *   wait | its interrupt enable bit << 1 (the latch needs the enable; nothing here changes it), [19] the DRV id register. */
enum {
    DDRPIN_WORDS = 20,
    DDRPIN_TCS = 2, DDRPIN_RSC_TCS = 0xd00, DDRPIN_RSC_BYTES = 0x10000, DDRPIN_CMD_DB_BYTES = 0x20000,
    DDRPIN_EBI_CHANNELS = 4, DDRPIN_EBI_BUSWIDTH = 4, DDRPIN_ACV_ENABLE = 0x8, DDRPIN_VOTE_SCALE = 1000,
    DDRPIN_HW_BCM = 5,                       /* cmd-db.h CMD_DB_HW_BCM, the slave id in address bits 18:16 */
    DDRPIN_VOTE_MASK = 0x3fff,               /* tcs.h BCM_TCS_CMD_VOTE_MASK */
    DDRPIN_CMD_ISSUED = 1 << 8, DDRPIN_CMD_COMPL = 1 << 16,
    DDRPIN_WAIT_US = 20000, DDRPIN_SETTLE_MS = 5,
};
#define DDRPIN_KBPS 0x7fffffffu              /* INT_MAX */
static const uint64_t ddrpin_rsc_base = 0x17a20000, ddrpin_cmd_db_base = 0x81c60000;
typedef enum {
    DdrpinOff = 0, DdrpinStarted = 1, DdrpinDone = 2, DdrpinUnconfirmed = 3,   /* 3: sent, completion not read within 20 ms */
    DdrpinNoMemory = -1, DdrpinNoDbMap = -2, DdrpinNoDb = -3, DdrpinMissing = -4, DdrpinBadAux = -5, DdrpinNoRsc = -6,
    DdrpinRscVersion = -7, DdrpinNoLock = -8, DdrpinTcsBusy = -9, DdrpinNoRequest = -10, DdrpinNotTop = -11,
} DdrpinStatus;

/* A BCM's command database entry: address and aux data (icc-rpmh.h struct bcm_db: le32 unit, le16 width, u8 vcd, u8 reserved). */
typedef struct {uint32_t address, unit, length; uint16_t width; uint8_t vcd;} ddrpin_bcm;

static inline uint32_t ddrpin_le16(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8;}
static inline uint32_t ddrpin_le32(const uint8_t *p) {return ddrpin_le16(p) | ddrpin_le16(p + 2) << 16;}
/* cmd-db.c cmd_db_get_header + cmd_db_read_addr + cmd_db_read_aux_data on a copy of the database: header u32 version, u8 magic[4]
 * (db 30 03 0c), 8 resource headers of 16 bytes (le16 slv_id, header_offset, data_offset, cnt, version, reserved[3]), u32 checksum,
 * u32 reserved, data from byte 144; entries 24 bytes (id[8], le32 priority[2], le32 addr, le16 len, le16 offset). Stricter than Linux:
 * every offset is bounds-checked and an aux shorter than the 8 bytes Linux copies is refused. */
static inline int ddrpin_cmd_db_bcm(const uint8_t *db, size_t bytes, const char *name, ddrpin_bcm *out)
{
    if (!db || !name || !out || bytes < 144 || db[4] != 0xdb || db[5] != 0x30 || db[6] != 0x03 || db[7] != 0x0c) return DdrpinNoDb;
    uint8_t query[8] = {0};
    for (unsigned i = 0; i < 8 && name[i]; ++i) query[i] = (uint8_t)name[i];
    for (unsigned s = 0; s < 8; ++s) {
        const uint8_t *h = db + 8 + 16 * s;
        if (!ddrpin_le16(h)) break;
        const size_t heads = 144 + (size_t)ddrpin_le16(h + 2), data = 144 + (size_t)ddrpin_le16(h + 4), count = ddrpin_le16(h + 6);
        for (size_t j = 0; j < count; ++j) {
            const size_t e = heads + 24 * j;
            if (e + 24 > bytes) return DdrpinNoDb;
            unsigned same = 1;
            for (unsigned i = 0; i < 8; ++i) same &= db[e + i] == query[i];
            if (!same) continue;
            const size_t at = data + ddrpin_le16(db + e + 22);
            ddrpin_bcm b = {ddrpin_le32(db + e + 16), 0, ddrpin_le16(db + e + 20), 0, 0};
            if (b.length < 8 || at + 8 > bytes) {*out = b; return DdrpinBadAux;}
            b.unit = ddrpin_le32(db + at);
            b.width = (uint16_t)ddrpin_le16(db + at + 4);
            b.vcd = db[at + 6];
            *out = b;
            return 0;
        }
    }
    return DdrpinMissing;
}
/* icc-common.h qcom_bw_div */
static inline uint64_t ddrpin_bw_div(uint64_t num, uint32_t base) {return num && num < base ? 1 : num / base;}
/* bcm-voter.c bcm_aggregate for a BCM with one node, one bucket. */
static inline void ddrpin_aggregate(uint64_t sum_avg, uint64_t max_peak, uint32_t buswidth, uint32_t channels, const ddrpin_bcm *b,
                                    uint64_t vote_scale, int keepalive, uint64_t *x, uint64_t *y)
{
    const uint64_t avg = ddrpin_bw_div(sum_avg * b->width, buswidth * channels), peak = ddrpin_bw_div(max_peak * b->width, buswidth);
    *x = ddrpin_bw_div(avg * vote_scale, b->unit);
    *y = ddrpin_bw_div(peak * vote_scale, b->unit);
    if (keepalive && !*x && !*y) {*x = 1; *y = 1;}
}
/* bcm-voter.c bcm_aggregate_mask for a BCM with one node, one bucket. */
static inline void ddrpin_aggregate_mask(uint64_t sum_avg, uint64_t max_peak, uint32_t enable_mask, int keepalive, uint64_t *x, uint64_t *y)
{
    *x = 0; *y = 0;
    if (sum_avg || max_peak) *y = enable_mask;
    if (keepalive) {*x = enable_mask; *y = enable_mask;}
}
/* bcm-voter.c tcs_cmd_gen's data word. */
static inline uint32_t ddrpin_bcm_cmd(uint64_t x, uint64_t y, int commit)
{
    const uint32_t valid = x || y;
    if (x > DDRPIN_VOTE_MASK) x = DDRPIN_VOTE_MASK;
    if (y > DDRPIN_VOTE_MASK) y = DDRPIN_VOTE_MASK;
    return (commit ? 1u << 30 : 0) | valid << 29 | (uint32_t)x << 14 | (uint32_t)y;
}
/* The request for avg and peak kBps on ebi, in the order Linux sends it: [0] [1] address and data, *mc0_at the index of MC0. */
static inline int ddrpin_encode(const ddrpin_bcm *mc0, const ddrpin_bcm *acv, uint32_t avg, uint32_t peak, uint32_t address[2],
                                uint32_t data[2], unsigned *mc0_at)
{
    if (!mc0->unit || !mc0->width || ((mc0->address >> 16) & 7) != DDRPIN_HW_BCM || ((acv->address >> 16) & 7) != DDRPIN_HW_BCM ||
        mc0->address == acv->address)
        return DdrpinBadAux;
    uint64_t mx, my, ax, ay;
    ddrpin_aggregate(avg, peak, DDRPIN_EBI_BUSWIDTH, DDRPIN_EBI_CHANNELS, mc0, DDRPIN_VOTE_SCALE, 1, &mx, &my);
    ddrpin_aggregate_mask(avg, peak, DDRPIN_ACV_ENABLE, 0, &ax, &ay);
    /* The commit list holds ACV then MC0; list_sort is stable and cmp_vcd is vcd_a - vcd_b, so MC0 goes first only for a lower vcd.
     * tcs_list_gen commits the last BCM of each vcd: MC0 is always the last of its vcd, ACV only when the vcds differ. */
    *mc0_at = acv->vcd > mc0->vcd ? 0 : 1;
    address[*mc0_at] = mc0->address;
    address[1 - *mc0_at] = acv->address;
    data[*mc0_at] = ddrpin_bcm_cmd(mx, my, 1);
    data[1 - *mc0_at] = ddrpin_bcm_cmd(ax, ay, acv->vcd != mc0->vcd);
    return 0;
}
/* ddrpin_encode at INT_MAX, sent only when it is the top code: both MC0 votes clamped (Ubuntu's 0x6fffffff, or 0x2fffffff with the
 * commit bit on ACV), ACV x = 0, y = 0x8, and the last command of the request committing. */
static inline int ddrpin_plan(const ddrpin_bcm *mc0, const ddrpin_bcm *acv, uint32_t address[2], uint32_t data[2], unsigned *mc0_at)
{
    const int rc = ddrpin_encode(mc0, acv, DDRPIN_KBPS, DDRPIN_KBPS, address, data, mc0_at);
    if (rc) return rc;
    if ((data[*mc0_at] & 0x2fffffffu) != 0x2fffffffu || (data[1 - *mc0_at] & 0x2fffffffu) != (0x20000000u | DDRPIN_ACV_ENABLE) ||
        !(data[1] & 1u << 30))
        return DdrpinNotTop;
    return 0;
}
/* ddr-vote=1 (default off), kern.thor_ddr_vote: ONE of two fixed steps, no other value and never 0. kBps per channel from the GPU table of
 * the device tree: 6074218 = the 1555 MHz step, 10687500 = the 2736 MHz step macOS was found on (T210H). Peak only, ACV kept at 0x8.
 * The OPPO port reports UFS read errors at DDR <= 4.8 GB/s with ACV 0 (SM8845, their statement); both steps are above that. */
static inline uint32_t ddrvote_kbps(int level) {return level == 1 ? 6074218u : level == 2 ? 10687500u : 0u;}
static inline int ddrvote_plan(int level, const ddrpin_bcm *mc0, const ddrpin_bcm *acv, uint32_t address[2], uint32_t data[2], unsigned *mc0_at)
{
    const uint32_t kbps = ddrvote_kbps(level);
    if (!kbps) return DdrpinNoRequest;
    const int rc = ddrpin_encode(mc0, acv, 0, kbps, address, data, mc0_at);
    if (rc) return rc;
    const uint32_t y = data[*mc0_at] & DDRPIN_VOTE_MASK;
    /* the vote must be a real one inside the field, ACV on, the last command committing */
    if (y < 2 || y >= DDRPIN_VOTE_MASK || (data[1 - *mc0_at] & 0x2fffffffu) != (0x20000000u | DDRPIN_ACV_ENABLE) || !(data[1] & 1u << 30))
        return DdrpinBadAux;
    return 0;
}
/* The [thermal mem] row's pin part: " | pin off", or " | pin s<status> <MC0 addr>=<data> <ACV addr>=<data> c<MC0 cmd status>/<ACV>
 * pre<MC0>/<ACV> i<irq> <MHz before>><MHz after> MHz t<us>", then " l3v<index>" when bit 1 was asked. */
static inline unsigned thermal_row_mem_pin(char *row, unsigned n, unsigned size, const int32_t p[DDRPIN_WORDS])
{
    if (!p[14]) return thermal_put(row, n, size, " | pin off");
    n = thermal_put(row, n, size, " | pin s%d %x=%x %x=%x c%x/%x pre%x/%x i%u %u>%u MHz t%u", p[0], (unsigned)p[1], (unsigned)p[3],
                    (unsigned)p[2], (unsigned)p[4], (unsigned)p[5], (unsigned)p[6], (unsigned)p[16], (unsigned)p[17], (unsigned)p[18],
                    (unsigned)p[7], (unsigned)p[8], (unsigned)p[9]);
    if (p[14] & 2) n = thermal_put(row, n, size, " l3v%d", p[13]);
    return n;
}
/* [thermal raw] t<controller> v=<SROT version> ctl=<SROT control> over=<threshold bits>: the sixteen sensors in tenths of a degree. */
static inline unsigned thermal_row_raw(char *row, unsigned size, unsigned controller, uint32_t version, uint32_t ctrl, uint32_t over,
                                       const int32_t mc[THERMAL_SENSORS])
{
    static const char fmt_head[] SHENG_THERMAL_RO_CONST = "[thermal raw] t%u v=%x ctl=%x over=%x:";
    unsigned n = thermal_put(row, 0, size, fmt_head, controller, version, ctrl, over);
    for (unsigned s = 0; s < THERMAL_SENSORS; ++s)
        n = mc[s] == THERMAL_NONE ? thermal_put(row, n, size, " -") : thermal_put(row, n, size, " %d", mc[s] / 100);
    return n;
}

/* Consistent thermal snapshot published by ThermalProbe after each completed sample for CPU Turbo admission. */
typedef struct {
    uint64_t sample_ns;     /* completion timestamp in nanoseconds (mach_absolute_time -> ns) */
    uint32_t period_ms;     /* sampler period in ms (0 if one-shot) */
    uint32_t sample_count;  /* monotonic completed sample counter */
    uint32_t over_any;      /* non-zero if any TSENS controller reported upper/critical over-temp */
    int32_t  cpu_mc[3];     /* hottest millidegrees for d0, d1, d2 (THERMAL_NONE when unavailable) */
    uint32_t lmh_pending[3];/* 0 clear, 1 pending, 2 GIC distributor unmapped/unknown */
    int32_t  gpu_mc;        /* hottest GPU TSENS reading in millidegrees (THERMAL_NONE when unavailable) */
    int32_t  mem_mc;        /* TSENS1 sensor 9 (mem-thermal) in millidegrees (THERMAL_NONE when unavailable) */
    uint32_t pressure_level;/* fused multi-source OSThermalPressureLevel (0..4) from ThermalLevel */
} ShengThermalBoostSnapshot;

/* Effective TSENS sampling period in milliseconds: 0 while the system is sleeping (pause all TSENS MMIO),
 * at least 1000 ms while the display panel is off, otherwise the configured base period. */
static inline uint32_t thermal_sampler_period_ms(uint32_t base_ms, uint32_t sleeping, uint32_t panel_off)
{
    if (sleeping) return 0u;
    if (panel_off) return base_ms < 1000u ? 1000u : base_ms;
    return base_ms;
}

#endif
