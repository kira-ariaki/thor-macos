/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor audio (boot argument thor-aud, ThorAud.cpp): levels, the words of the [thor aud] row and its text (BootLog.c). */
#ifndef THOR_AUD_H
#define THOR_AUD_H
#include <stdint.h>
/* thor-aud: 0 off (default). 1 asks the DSP whether its framework is ready. 2 also the codec's rail, reset, clocks and registers, silent.
 * 3 also headphones. 4 also the internal microphone. 5 as 4 with the headset's microphone in place of the internal one.
 * 6 the speakers in place of all that: amplifiers set up, powered and clocked, muted. 7 the same with sound at a fixed low level.
 * 8 as 7 with the amplifiers' own DSP loaded, checked and running.
 * 18 as 8 with the internal microphone of level 4 beside the speakers.
 * 28 as 8 without the lost start of a sound: the amplifiers are loaded ahead, and the start of the output returns when it plays.
 * 38 as 28, and the output device exists from THOR_AUD_DEVICE_S on whatever becomes of the DSP and the amplifiers: without them it is silent.
 * 48 as 38, and the codec runs and the headphone socket is watched ([thor aud] j1); sound stays on the speakers.
 * 58 as 48, and a plug in the socket takes the sound, at -12 dB with the speakers' sample limit of -12 dBFS.
 * 30 that silent device alone: no DSP, no register. It needs no thor-adsp.
 * 9 reads the state of the speakers' clock, serial engine and pins, writes no register, plays nothing (ThorSpk.cpp). Others: refused. */
#define THOR_AUD_LV_SPK 6u
#define THOR_AUD_LV_SPK_LAST 8u
#define THOR_AUD_LV_SURVEY 9u
 /* thor-vol=1..4, with 8, 18, 28, 38, 48 or 58 only: louder speakers (ThorSpk.h). Anything else with it is refused and there is no sound. */
#define THOR_AUD_SPK_MIC 18u
#define THOR_AUD_SPK_AHEAD 28u
#define THOR_AUD_SILENT 30u
#define THOR_AUD_SPK_ALWAYS 38u
#define THOR_AUD_JACK 48u
#define THOR_AUD_JACK_OUT 58u
#define THOR_AUD_DEVICE_S 20u     /* uptime; the plug-in looks for the service once a second */
#define THOR_AUD_START_MS 1500u   /* 28: how long the start of the output may wait; a load that is under way takes 0.8 s, the power-up 0.1 s */
static inline int thor_aud_mic(uint64_t v) {return v == THOR_AUD_SPK_MIC;}
static inline int thor_aud_jack(uint64_t v) {return v == THOR_AUD_JACK || v == THOR_AUD_JACK_OUT;}
static inline int thor_aud_ahead(uint64_t v) {return v == THOR_AUD_SPK_AHEAD || v == THOR_AUD_SPK_ALWAYS || thor_aud_jack(v);}
static inline int thor_aud_always(uint64_t v) {return v == THOR_AUD_SILENT || v == THOR_AUD_SPK_ALWAYS || thor_aud_jack(v);}
static inline int thor_aud_vol_ok(uint64_t aud, uint64_t vol) {return !vol || (vol <= 4u && (aud == THOR_AUD_LV_SPK_LAST || thor_aud_mic(aud) || thor_aud_ahead(aud)));}
static inline unsigned thor_aud_level(uint64_t v) {if (thor_aud_mic(v) || thor_aud_ahead(v)) return THOR_AUD_LV_SPK_LAST; return (v >= 1 && v <= THOR_AUD_LV_SPK_LAST) || v == THOR_AUD_LV_SURVEY ? (unsigned)v : 0u;}
enum {
    TAU_STATE,    /* 0 off, 1 registered, 2 thread runs, 3 the silent device alone; -1 refused value, -2 memory, -3 channel, -4 thread */
    TAU_LEVEL,    /* the argument as given */
    TAU_SESSION, TAU_ERROR, TAU_KIND, TAU_STATUS, TAU_RAIL, TAU_SMMU, TAU_PHYS, TAU_CORE, TAU_IDS, TAU_DEVS, TAU_REFUSED, TAU_REF_LAST,
    TAU_MISSES, TAU_OUTS, TAU_WRITES, TAU_DONE, TAU_DROPPED, TAU_INS, TAU_READS, TAU_PEAK, TAU_JUMPS, TAU_STRANGE, TAU_SERVICE,
    TAU_BUF, TAU_BUF_WHY,    /* the DSP's 32 KiB: TAB_*, detail */
    TAU_JACK,                /* 0 not watched, 1 empty, 2 a plug is in, -1 given up */
    TAU_JACK_ERROR, TAU_JACK_EVENTS, TAU_HPH,
    TAU_WORDS
};
enum {   /* TAU_BUF; the detail in TAU_BUF_WHY */
    TAB_NONE, TAB_RESERVED, TAB_READY,          /* not asked for; taken at early boot (tries); checked and open to the DSP (tries) */
    TAB_E_NO_RUNS = -1,                         /* allocation: the loader listed no free memory outside the window */
    TAB_E_HIGH = -2,                            /* allocation: every run starts at 4 GiB or above (runs) */
    TAB_E_SMALL = -3,                           /* allocation: no aligned 32 KiB in a run below 4 GiB (runs) */
    TAB_E_PAGE = -4,                            /* allocation: a page refused (kern_return_t: 2 not ours to read, 11 in use) */
    TAB_E_ADDRESS = -5, TAB_E_CONTIGUOUS = -6,  /* the address (high word); the mapping (offset) */
    TAB_E_SMMU = -7                             /* 1 not mapped, 2 no lock, stream << 4 | 3 plan or 4 configuration */
};
#define THOR_AUD_V_FMT "[thor aud] v1 st=%d lv=%u ses=%d err=%d kind=%d dsp=%x rail=%x smmu=%x pa=%x core=%x id=%x dev=%x ref=%u/%x miss=%u svc=%d"
#define THOR_AUD_V_ARGS(a) (int)(a)[TAU_STATE], (a)[TAU_LEVEL], (int)(a)[TAU_SESSION], (int)(a)[TAU_ERROR], (int)(a)[TAU_KIND], (a)[TAU_STATUS], \
    (a)[TAU_RAIL], (a)[TAU_SMMU], (a)[TAU_PHYS], (a)[TAU_CORE], (a)[TAU_IDS], (a)[TAU_DEVS], (a)[TAU_REFUSED], (a)[TAU_REF_LAST], (a)[TAU_MISSES], \
    (int)(a)[TAU_SERVICE]
#define THOR_AUD_B_FMT "[thor aud] b1 buf=%d why=%x pa=%x smmu=%x"
#define THOR_AUD_B_ARGS(a) (int)(a)[TAU_BUF], (a)[TAU_BUF_WHY], (a)[TAU_PHYS], (a)[TAU_SMMU]
#define THOR_AUD_J_FMT "[thor aud] j1 jack=%d err=%d ev=%u hph=%u"
#define THOR_AUD_J_ARGS(a) (int)(a)[TAU_JACK], (int)(a)[TAU_JACK_ERROR], (a)[TAU_JACK_EVENTS], (a)[TAU_HPH]
#define THOR_AUD_S_FMT "[thor aud] s1 out=%u wr=%u/%u drop=%u in=%u rd=%u pk=%u jump=%u odd=%u end"
#define THOR_AUD_S_ARGS(a) (a)[TAU_OUTS], (a)[TAU_WRITES], (a)[TAU_DONE], (a)[TAU_DROPPED], (a)[TAU_INS], (a)[TAU_READS], (a)[TAU_PEAK], (a)[TAU_JUMPS], \
    (a)[TAU_STRANGE]
#endif
