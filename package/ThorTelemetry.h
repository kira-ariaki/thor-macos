/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor telemetry ABI, round T59: the one structure behind the read-only sysctl kern.thor_telemetry. Plain C, <stdint.h> only, so the
 * hardware-monitor app includes this file as it is. The producer is ThorTelemetry.cpp, the rules are ThorTelemetryFill.h.
 *
 * Reading: sysctlbyname("kern.thor_telemetry", &t, &size, NULL, 0) with size = sizeof t. A buffer shorter than the structure gets ENOMEM and
 * no data, a write gets EPERM, a kernel without the sysctl (or before uptime 60 s) ENOENT. Check magic, version and size with
 * thor_telemetry_ok(). Later versions only append fields and raise size; version changes when a field changes its meaning.
 *
 * Validity: every field below the masks names its bit in the comment after it. A field whose bit is clear holds the sentinel of its type
 * (all ones for unsigned, INT32_MIN for signed), never 0; a 0 with its bit set is a reading of 0.
 *
 * Fields marked [w] come from a window of about 1 s that is sampled only while somebody reads the sysctl: they are invalid on the first
 * reads, become valid after about 2 s, and stop 10 s after the last read.
 *
 * The idea of a versioned telemetry block behind a sysctl follows UniXNU's OPD2515 port (ee6cb56f:board/opd2515/package/
 * Opd2515TelemetryProto.h:78-168, BSD-2-Clause-Patent); the layout and the code here are this board's own. */
#ifndef THOR_TELEMETRY_H
#define THOR_TELEMETRY_H
#include <stdint.h>

#define THOR_TELEMETRY_SYSCTL "kern.thor_telemetry"
#define THOR_TELEMETRY_MAGIC 0x544c4554u /* "TELT" in memory */
#define THOR_TELEMETRY_VERSION 1u
#define THOR_TELEMETRY_NONE_U32 0xffffffffu
#define THOR_TELEMETRY_NONE_U64 0xffffffffffffffffull
#define THOR_TELEMETRY_NONE_S32 ((int32_t)(-2147483647 - 1))

#define THOR_TELEMETRY_SENSORS 48u /* controller * 16 + sensor, ThermalProbe.h thermal_group_of */
#define THOR_TELEMETRY_GROUPS 8u   /* cpu0-2, cpu3-6, cpu7, cpuss, gpu, modem, other, unnamed */
#define THOR_TELEMETRY_CPUS 8u     /* physical core number */
#define THOR_TELEMETRY_DOMAINS 3u  /* cpu0-2, cpu3-6, cpu7 */

/* Bits of thor_telemetry.valid. */
enum {
    THOR_TV_THERMAL_SAMPLES, THOR_TV_THERMAL_LEVEL, THOR_TV_THERMAL_FLOOR, THOR_TV_CPU_LOAD, THOR_TV_LOAD_LEVEL, THOR_TV_LOAD_TEMP,
    THOR_TV_GPU_STAGE, THOR_TV_GPU_OPP, THOR_TV_GPU_BW, THOR_TV_GPU_CLOCK, THOR_TV_GPU_DCVS, THOR_TV_GPU_BUSY, THOR_TV_GPU_BUSY_SAMPLES,
    THOR_TV_GPU_HW_BUSY, THOR_TV_GPU_RESTARTS,
    THOR_TV_FAN_STATE, THOR_TV_FAN_MODE, THOR_TV_FAN_FLAGS, THOR_TV_FAN_DUTY, THOR_TV_FAN_RPM, THOR_TV_FAN_LEVEL, THOR_TV_FAN_FAILSAFE, THOR_TV_FAN_START,
    THOR_TV_GUARD_STATE, THOR_TV_GUARD_FIRED, THOR_TV_GUARD_FAN, THOR_TV_GUARD_HOT, THOR_TV_GUARD_MAX,
    THOR_TV_TOP_SWAPS, THOR_TV_TOP_FPS, THOR_TV_TOP_INTERVALS, THOR_TV_TOP_P50, THOR_TV_TOP_P90, THOR_TV_TOP_P99, THOR_TV_TOP_MAX,
    THOR_TV_SECOND_STATE, THOR_TV_SECOND_SWAPS, THOR_TV_SECOND_COPIES, THOR_TV_SECOND_FPS, THOR_TV_SECOND_WINDOW, THOR_TV_SECOND_INTERVALS, THOR_TV_SECOND_P50,
    THOR_TV_SECOND_P90, THOR_TV_SECOND_MAX, THOR_TV_SECOND_RETIRE_AVG, THOR_TV_SECOND_RETIRE_MAX, THOR_TV_BOTTOM_BLIT_FPS,
    THOR_TV_BAT_LEVEL, THOR_TV_BAT_VOLTAGE, THOR_TV_BAT_CURRENT, THOR_TV_BAT_TEMP, THOR_TV_BAT_STATUS, THOR_TV_BAT_CHARGING, THOR_TV_BAT_AGE,
    THOR_TV_USB_ONLINE, THOR_TV_USB_VOLTAGE, THOR_TV_USB_CURRENT, THOR_TV_BAT_POWER, THOR_TV_USB_POWER, THOR_TV_SYS_POWER_EST,
    THOR_TV_SYS_POWER_BASIS, THOR_TV_COUNT
};
/* Bits of cpu_valid: kind * 8 + core. Bits of domain_valid: kind * 3 + domain. */
enum {THOR_TC_IDLE_NS, THOR_TC_IDLE_PM, THOR_TC_KINDS};
enum {THOR_TD_CLOCK, THOR_TD_VOTE, THOR_TD_BUSY, THOR_TD_LIMITED, THOR_TD_LOW, THOR_TD_IRQ, THOR_TD_GOV_MHZ, THOR_TD_GOV_BUSY, THOR_TD_KINDS};
/* sys_power_basis */
enum {THOR_TELEMETRY_BASIS_BATTERY = 1, THOR_TELEMETRY_BASIS_USB = 2};

typedef struct thor_telemetry {
    uint32_t magic, version, size, reads; /* always valid; reads: reads of this sysctl since boot */
    uint64_t uptime_ms;                   /* always valid */
    uint64_t valid;                       /* THOR_TV_* */
    uint64_t sensor_valid;                /* bit per sensor_mc entry */
    uint32_t group_valid;                 /* bit g: group_mc[g], bit 8 + g: group_peak_mc[g] */
    uint32_t cpu_valid;                   /* THOR_TC_* */
    uint32_t domain_valid;                /* THOR_TD_* */
    uint32_t reserved;                    /* 0 */

    uint64_t cpu_idle_ns[THOR_TELEMETRY_CPUS]; /* IDLE_NS: idle time since boot (WFI is the only idle state this kernel enters) */

    /* unsigned */
    uint32_t cpu_idle_pm[THOR_TELEMETRY_CPUS];          /* IDLE_PM [w]: idle share, per mille */
    uint32_t cpu_khz[THOR_TELEMETRY_DOMAINS];           /* CLOCK: the frequency the hardware ran at the last sample */
    uint32_t cpu_vote_khz[THOR_TELEMETRY_DOMAINS];      /* VOTE: the frequency asked for */
    uint32_t cpu_busy_samples[THOR_TELEMETRY_DOMAINS];  /* BUSY: samples since boot with a CPU at 90 % or more */
    uint32_t cpu_limited[THOR_TELEMETRY_DOMAINS];       /* LIMITED: those that ran under 80 % of the vote (throttled) */
    uint32_t cpu_limited_low_khz[THOR_TELEMETRY_DOMAINS]; /* LOW: the lowest frequency in a throttled sample */
    uint32_t cpu_limit_irq[THOR_TELEMETRY_DOMAINS];     /* IRQ: the firmware's limit interrupt is pending, 0 or 1 */
    uint32_t cpu_gov_mhz[THOR_TELEMETRY_DOMAINS];       /* GOV_MHZ: mean vote over 10 s, governor only (cpufreq=4) */
    uint32_t cpu_gov_busy_pct[THOR_TELEMETRY_DOMAINS];  /* GOV_BUSY: mean busy share of the busiest CPU over 10 s, governor only */
    uint32_t thermal_samples;     /* THERMAL_SAMPLES */
    uint32_t thermal_level;       /* THERMAL_LEVEL: the pressure level macOS was given, 0 nominal .. 4 */
    uint32_t thermal_floor;       /* THERMAL_FLOOR: the least level the thermal guard allows now */
    uint32_t cpu_load_pm;         /* CPU_LOAD: all threads over the last finished 60 s window, 1000 = one CPU */
    uint32_t load_level_x100;     /* LOAD_LEVEL: mean pressure level over that window, times 100 */
    uint32_t gpu_stage;           /* GPU_STAGE: GpuPowerProbe.cpp native_gpu_power_stage */
    uint32_t gpu_opp;             /* GPU_OPP: the operating point voted for, 1..8 */
    uint32_t gpu_bw;              /* GPU_BW: the bandwidth index voted with it */
    uint32_t gpu_clock_khz;       /* GPU_CLOCK: that operating point's frequency. A vote, not a measurement */
    uint32_t gpu_dcvs;            /* GPU_DCVS: 1 the frequency governor runs, 0 the vote is fixed */
    uint32_t gpu_busy_pm;         /* GPU_BUSY [w]: share of samples with a submitted job not finished, per mille. An estimate: a job
                                   * counts from its submission, so it reads a little above the hardware's own counter */
    uint32_t gpu_busy_samples;    /* GPU_BUSY_SAMPLES [w] */
    uint32_t gpu_hw_busy_pct;     /* GPU_HW_BUSY: the hardware counter over 10 s, governor only (gpu-dcvs=1) */
    uint32_t gpu_restarts;        /* GPU_RESTARTS: restarts after a hang */
    uint32_t fan_mode;            /* FAN_MODE: thor-fan, 1 read only, 2 fixed duty, 3 curve */
    uint32_t fan_flags;           /* FAN_FLAGS: ThorFan.h THOR_FAN_F_* */
    uint32_t fan_duty;            /* FAN_DUTY: 0..255 */
    uint32_t fan_rpm;             /* FAN_RPM */
    uint32_t fan_level;           /* FAN_LEVEL: curve step, mode 3 */
    uint32_t fan_failsafe;        /* FAN_FAILSAFE: 1 the curve runs without usable temperatures, mode 3 */
    uint32_t fan_tries;           /* FAN_START, modes 2 and 3: attempts to configure the fan's PWM, 1 = no retry (at most 13) */
    uint32_t fan_first_error;     /* FAN_START: ThorFan.h TF_SPMI_ERR code of the first failed attempt, 0 none failed */
    uint32_t fan_error;           /* FAN_START: that code now, 0 none */
    uint32_t fan_never_started;   /* FAN_START: 1 every attempt failed and the driver gave up; the PWM was never configured */
    uint32_t guard_fired;         /* GUARD_FIRED: the over-temperature shutdown was started */
    uint32_t guard_fan;           /* GUARD_FAN: 0 the fan is well, 1 fault, 2 clear but the floor is still held */
    uint32_t top_swaps;           /* TOP_SWAPS: frames accepted since boot */
    uint32_t top_fps_x10;         /* TOP_FPS [w]: over the last 2 s; 0 = the picture did not change */
    uint32_t top_intervals;       /* TOP_INTERVALS [w]: frame intervals behind the four values below */
    uint32_t top_p50_us, top_p90_us, top_p99_us, top_max_us; /* TOP_P50 TOP_P90 TOP_P99 TOP_MAX [w]: a still picture makes long intervals */
    uint32_t second_swaps;        /* SECOND_SWAPS: frames accepted since boot */
    uint32_t second_copies;       /* SECOND_COPIES */
    uint32_t second_fps_x10;      /* SECOND_FPS [w] */
    uint32_t second_window_s;     /* SECOND_WINDOW: length of the finished log window the next six and bottom_blit describe, about 10 s */
    uint32_t second_intervals;    /* SECOND_INTERVALS: frame intervals behind the next three */
    uint32_t second_p50_ms, second_p90_ms; /* SECOND_P50 SECOND_P90: upper edges of 2 ms buckets */
    uint32_t second_max_ms;       /* SECOND_MAX */
    uint32_t second_retire_avg_us, second_retire_max_us; /* SECOND_RETIRE_AVG SECOND_RETIRE_MAX: arrival to retirement */
    uint32_t bottom_blit_fps_x10; /* BOTTOM_BLIT_FPS: frames put on the bottom panel per second */
    uint32_t bat_level_pct;       /* BAT_LEVEL */
    uint32_t bat_status;          /* BAT_STATUS: 0 unknown, 1 charging, 2 discharging, 3 not charging, 4 full */
    uint32_t bat_charging;        /* BAT_CHARGING: 0 or 1 */
    uint32_t bat_age_s;           /* BAT_AGE: since the battery manager's last finished refresh was seen */
    uint32_t usb_online;          /* USB_ONLINE: 0 or 1 */
    uint32_t sys_power_basis;     /* SYS_POWER_BASIS: how sys_power_est_mw was made, THOR_TELEMETRY_BASIS_* */

    /* signed */
    int32_t sensor_mc[THOR_TELEMETRY_SENSORS];    /* sensor_valid: millidegrees Celsius */
    int32_t group_mc[THOR_TELEMETRY_GROUPS];      /* group_valid: the group's hottest sensor */
    int32_t group_peak_mc[THOR_TELEMETRY_GROUPS]; /* group_valid: since boot */
    int32_t load_mean_mc, load_max_mc; /* LOAD_TEMP: hottest sensor over the cpu_load_pm window, mean and maximum */
    int32_t fan_state;            /* FAN_STATE: 1 started, 2 running, negative stopped */
    int32_t guard_state;          /* GUARD_STATE: ThorThermalGuard.h TGW_STATE */
    int32_t guard_hot_mc, guard_max_mc; /* GUARD_HOT GUARD_MAX: hottest now and since boot, as the guard saw it */
    int32_t second_state;         /* SECOND_STATE: 2 started and registered, negative refused or failed */
    int32_t bat_mv;               /* BAT_VOLTAGE */
    int32_t bat_ma;               /* BAT_CURRENT: positive while the battery takes charge */
    int32_t bat_temp_cc;          /* BAT_TEMP: hundredths of a degree Celsius */
    int32_t usb_mv, usb_ma;       /* USB_VOLTAGE USB_CURRENT */
    int32_t bat_power_mw;         /* BAT_POWER: bat_mv x bat_ma, positive while charging. Never the firmware's power field */
    int32_t usb_power_mw;         /* USB_POWER: usb_mv x usb_ma */
    int32_t sys_power_est_mw;     /* SYS_POWER_EST: an ESTIMATE. On battery: the battery's discharge power. On USB: usb_power_mw less
                                   * bat_power_mw, which includes the charger's loss */
    int32_t reserved2;            /* INT32_MIN */
} thor_telemetry;

#if defined(__cplusplus)
static_assert(THOR_TV_COUNT <= 64, "thor_telemetry.valid");
static_assert(sizeof(thor_telemetry) == 768, "thor_telemetry v1 size");
#else
_Static_assert(THOR_TV_COUNT <= 64, "thor_telemetry.valid");
_Static_assert(sizeof(thor_telemetry) == 768, "thor_telemetry v1 size");
#endif

static inline int thor_telemetry_ok(const thor_telemetry *t, uint64_t bytes) {
    return bytes >= sizeof *t && t->magic == THOR_TELEMETRY_MAGIC && t->version == THOR_TELEMETRY_VERSION && t->size >= sizeof *t;
}
static inline int thor_telemetry_has(const thor_telemetry *t, unsigned bit) {return bit < THOR_TV_COUNT && ((t->valid >> bit) & 1u);}
static inline int thor_telemetry_has_sensor(const thor_telemetry *t, unsigned s) {
    return s < THOR_TELEMETRY_SENSORS && ((t->sensor_valid >> s) & 1u);
}
static inline int thor_telemetry_has_cpu(const thor_telemetry *t, unsigned kind, unsigned cpu) {
    return kind < THOR_TC_KINDS && cpu < THOR_TELEMETRY_CPUS && ((t->cpu_valid >> (kind * 8u + cpu)) & 1u);
}
static inline int thor_telemetry_has_domain(const thor_telemetry *t, unsigned kind, unsigned d) {
    return kind < THOR_TD_KINDS && d < THOR_TELEMETRY_DOMAINS && ((t->domain_valid >> (kind * 3u + d)) & 1u);
}
#endif
