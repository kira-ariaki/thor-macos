/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor speakers (thor-aud=6..9, ThorSpk.cpp): the words of the [thor spk] rows and their texts (BootLog.c). */
#ifndef THOR_SPK_H
#define THOR_SPK_H
#include <stdint.h>
enum {
    TSPK_STATE,    /* 0 not asked, 1 mapped, 2 surveyed; -1 a window did not map */
    TSPK_VOTE, TSPK_S2, TSPK_CORE, TSPK_SAHB, TSPK_RCG_CMD, TSPK_RCG_CFG, TSPK_GATE,   /* gate: TSK_GATE_*, 0 open */
    TSPK_PIN,                                       /* TLMM 20 21 100 103: control, level */
    TSPK_LPI = TSPK_PIN + 8, TSPK_LPI_READ = TSPK_LPI + 8,   /* LPI 12 13 17 18: control, level; 1 when they were read */
    TSPK_SE, TSPK_REFUSED = TSPK_SE + 7,              /* firmware, status, interface, FIFO depths, clock, SCL counters */
    TSPK_LEVEL, TSPK_FILE, TSPK_ACF, TSPK_ERROR, TSPK_ERROR_AT, TSPK_ERROR_VALUE, TSPK_REF_LAST,   /* file: 1 read and right, negative: why not */
    TSPK_STAGE, TSPK_LOADS, TSPK_UNMUTES, TSPK_DOWNS, TSPK_CHECKS, TSPK_TRANSFERS, TSPK_ST, TSPK_CTL = TSPK_ST + 2,   /* 0x01; 0x04 << 16 | 0x05 */
    TSPK_VCALB = TSPK_CTL + 2,       /* level 8: 0x4a left << 16 | right */
    TSPK_STEP,                       /* level 8: side << 8 | TSPK_AT_*, the last step begun */
    TSPK_WAS, TSPK_SNAPPED = TSPK_WAS + 2, TSPK_SNAP,   /* 0x44 << 16 | 0x4a before their first store; row D's registers: 1 of a good start, 2 of a failure, 3 the bus failed meanwhile */
    TSPK_SNAPS = 10, TSPK_VOL = TSPK_SNAP + TSPK_SNAPS,   /* thor-vol */
    TSPK_CAP, TSPK_RAISES, TSPK_BATT, TSPK_TEMP,          /* its end volume; raises done; 0x21 lowest and 0x22 highest seen, left << 16 | right */
    TSPK_WORDS
};
enum {   /* load */ TSPK_AT_REGS = 1, TSPK_AT_WAKE, TSPK_AT_OSC, TSPK_AT_ROM, TSPK_AT_RAM, TSPK_AT_FW, TSPK_AT_CFG, TSPK_AT_SLEEP,
    /* start */ TSPK_AT_PLL = 0x11, TSPK_AT_BOOST, TSPK_AT_SEC, TSPK_AT_CRC_FW, TSPK_AT_CRC_CFG, TSPK_AT_VCALB, TSPK_AT_RUN, TSPK_AT_DONE = 0x20};
/* thor-vol, with the chip DSP only (thor-aud=8 or 18): the volume the speakers are raised to after the unmute at 320, in steps of 6.02 / 64 dB
 * below full scale. 0 is Armada's value. 4 has the volume of 3 and lets samples up to -6 dBFS through in place of -12 (ThorAudCore.h). */
#define THOR_SPK_VOL_LAST 4u
#define THOR_SPK_VOL_FULL 4u
static inline unsigned thor_spk_volume(unsigned vol) {return vol == 1 ? 192u : vol == 2 ? 96u : vol == 3 || vol == 4 ? 0u : 320u;}
/* What the audio session calls (ThorAudCore.h). 0 or a TSK_E_* code; after a fault only down does anything, until the reboot. */
typedef struct {
    int (*load)(void);             /* reset, identity, registers: muted, powered down. No DSP needed */
    int (*pins)(int on);           /* I2S pins; the DSP holds the LPASS clocks */
    int (*power)(void (*tick)(void *), void *c);   /* the bit clock runs: powered, muted */
    int (*unmute)(void);
    int (*check)(void);
    void (*down)(int fault);       /* mute, power down, both resets low; needs no DSP. fault: nothing works after it */
    int (*raise)(void);            /* thor-vol: one fade step louder, after a check that passed. 1 more to do, 0 at the end volume */
    void (*idle)(void (*f)(void *), void *c);   /* f is called after every I2C transfer: the load takes most of a second */
} ThorSpkOps;
#define THOR_SPK_L_FMT "[thor spk] L lv=%u file=%d acf=%d err=%d at=%x val=%x stage=%u load=%u open=%u down=%u chk=%u i2c=%u ref=%u/%x"
#define THOR_SPK_L_ARGS(k) (k)[TSPK_LEVEL], (int)(k)[TSPK_FILE], (int)(k)[TSPK_ACF], (int)(k)[TSPK_ERROR], (k)[TSPK_ERROR_AT], (k)[TSPK_ERROR_VALUE], (k)[TSPK_STAGE], \
    (k)[TSPK_LOADS], (k)[TSPK_UNMUTES], (k)[TSPK_DOWNS], (k)[TSPK_CHECKS], (k)[TSPK_TRANSFERS], (k)[TSPK_REFUSED], (k)[TSPK_REF_LAST]
#define THOR_SPK_A_FMT "[thor spk] A L 01=%04x 04=%04x 05=%04x R 01=%04x 04=%04x 05=%04x 4a=%04x/%04x"
#define THOR_SPK_A_ARGS(k) (k)[TSPK_ST], (k)[TSPK_CTL] >> 16, (k)[TSPK_CTL] & 0xffffu, (k)[TSPK_ST + 1], (k)[TSPK_CTL + 1] >> 16, (k)[TSPK_CTL + 1] & 0xffffu, \
    (k)[TSPK_VCALB] >> 16, (k)[TSPK_VCALB] & 0xffffu
#define THOR_SPK_D_FMT "[thor spk] D step=%x was=%08x/%08x snap=%u 01=%04x 04=%04x 17=%04x 18=%04x 20=%04x 42=%04x 43=%04x 44=%04x 4a=%04x 4b=%04x"
#define THOR_SPK_D_ARGS(k) (k)[TSPK_STEP], (k)[TSPK_WAS], (k)[TSPK_WAS + 1], (k)[TSPK_SNAPPED], (k)[TSPK_SNAP], (k)[TSPK_SNAP + 1], (k)[TSPK_SNAP + 2], (k)[TSPK_SNAP + 3], \
    (k)[TSPK_SNAP + 4], (k)[TSPK_SNAP + 5], (k)[TSPK_SNAP + 6], (k)[TSPK_SNAP + 7], (k)[TSPK_SNAP + 8], (k)[TSPK_SNAP + 9]
#define THOR_SPK_V_FMT "[thor spk] V vol=%u cap=%u up=%u 21=%03x/%03x 22=%03x/%03x"
#define THOR_SPK_V_ARGS(k) (k)[TSPK_VOL], (k)[TSPK_CAP], (k)[TSPK_RAISES], (k)[TSPK_BATT] >> 16, (k)[TSPK_BATT] & 0xffffu, (k)[TSPK_TEMP] >> 16, (k)[TSPK_TEMP] & 0xffffu
#define THOR_SPK_G_FMT "[thor spk] G st=%d vote=%x s2=%x core=%x sahb=%x rcg=%x/%x gate=%x ref=%u"
#define THOR_SPK_G_ARGS(k) (int)(k)[TSPK_STATE], (k)[TSPK_VOTE], (k)[TSPK_S2], (k)[TSPK_CORE], (k)[TSPK_SAHB], (k)[TSPK_RCG_CMD], (k)[TSPK_RCG_CFG], (k)[TSPK_GATE], (k)[TSPK_REFUSED]
#define THOR_SPK_P_FMT "[thor spk] P t20=%x/%x t21=%x/%x t100=%x/%x t103=%x/%x lpi=%u l12=%x/%x l13=%x/%x l17=%x/%x l18=%x/%x"
#define THOR_SPK_P_ARGS(k) (k)[TSPK_PIN], (k)[TSPK_PIN + 1], (k)[TSPK_PIN + 2], (k)[TSPK_PIN + 3], (k)[TSPK_PIN + 4], (k)[TSPK_PIN + 5], (k)[TSPK_PIN + 6], (k)[TSPK_PIN + 7], \
    (k)[TSPK_LPI_READ], (k)[TSPK_LPI], (k)[TSPK_LPI + 1], (k)[TSPK_LPI + 2], (k)[TSPK_LPI + 3], (k)[TSPK_LPI + 4], (k)[TSPK_LPI + 5], (k)[TSPK_LPI + 6], (k)[TSPK_LPI + 7]
#define THOR_SPK_E_FMT "[thor spk] E fw=%x st=%x if=%x hw=%x/%x clk=%x scl=%x"
#define THOR_SPK_E_ARGS(k) (k)[TSPK_SE], (k)[TSPK_SE + 1], (k)[TSPK_SE + 2], (k)[TSPK_SE + 3], (k)[TSPK_SE + 4], (k)[TSPK_SE + 5], (k)[TSPK_SE + 6]
#endif
