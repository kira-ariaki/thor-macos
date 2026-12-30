/* S9uMic.h (mic1a B4b132 .. mic1e B4b136, mic2a B4b137; mac-gpu/mic1/NOTES.md sections 1, 8, 11, 13 .. 17): the S9U internal DMIC self-test,
 * boot arg s9mic=<level>. Pure C, no kernel header: host-tested in mac-gpu/mic1/e/test (test_mic.c, mut_mic.py, gprdiff.py).
 * Level 1: the three PRM requests (HW_MACRO, HW_DCODEC, TX_CORE_MCLK 19.2 MHz); only when all three answer 0 the VA macro CORE_ID, the
 *   write set's initial values, the LPI pins and the L10B bytes (SPMI observer, read only) are read; everything is released.
 * Level 2 (mic1e): first the ldob10 RPMh vote (mode HPM 7, 1800 mV, enable 1: the DT's fixed 1.8 V and initial-mode 3), 20 ms, then
 *   Linux's capture as ub15 recorded it (graph) with Linux's VA writes in ub16's order (mic1/raw/ub16-wr.out: two regcache syncs around
 *   the fs-gen requests, SWR clock, decimators 0 and 1, DMIC0 enable after both, unmute). E0: 3 s; ch0 zero: E3 (enable 0, 100 ms,
 *   the vote again, 20 ms, 3 s). mic1b's P1 / N1 / N2 / P2 on the first with a nonzero ch0 sample. The teardown takes Linux's order
 *   (ub16), restores every written register, and withdraws our vote (enable 0).
 * mic2a (s9mic=3): after the level 2 self-test the thread serves the HAL's input: s9u_mic_serve runs level 2's setup (s9u_mic_setup, the
 *   same writes and graph), streams READs and puts each READ's ch0 (DMIC0) into the input ring the s9u_mic_pm.ring hook hands out (the
 *   ring of a host-checked StartInput only: ShengAudioService.cpp, S9uAudHost.h), until the HAL's request ends; then the teardown.
 * Privacy: the low buffer is the only sample memory. Its bytes go to s9u_mic_acc() (aggregate sums), s9u_mic_nzb() (counts of nonzero
 *   bytes), s9u_mic_zero() and (mic2a) s9u_mic_put() into the hook's ring and nowhere else (test/privgate.py); every slot is zeroed before its READ and the mic area at the end. */
#ifndef S9U_MIC_H
#define S9U_MIC_H
#include <stdint.h>
#include "S9uAmp.h"

enum {
  S9U_MIC_VA = 0x6d44000, S9U_MIC_VA_BYTES = 0x1000,                 /* lpass_vamacro codec@6d44000 (gts9u-running.dts:3410) */
  S9U_MIC_LPI = 0x6e80000, S9U_MIC_LPI_BYTES = 0x14000,              /* pinctrl@6e80000, pins 0..19 (0x1000 each: CFG +0, VALUE +4) */
  /* mic1d: the graph Linux builds (mic1/raw/ub15-gpr-decoded.txt, ub15-gpr.out): device SG 0x4008 = CODEC_DMA_SOURCE 0x6080 ->
   * DATA_LOGGING 0x6081; stream SG 0x4004 = DATA_LOGGING 0x6030 -> MFC 0x6031 -> PCM_CNV 0x6032 -> PCM_ENC 0x6033 -> RD_SHMEM 0x6034,
   * fed from 0x6081. mic2i (B4b152): Linux's MultiMedia4 stream (mic1/NOTES.md 175); 0x4003 / 0x6022..0x6024 is the play engine's IMON
   * stream (S9uAmp.h S9U_AMP_SG_CAP), which runs beside the microphone now. The device subgraph 0x4008 is the microphone's only */
  S9U_MIC_SG_DEV = 0x4008, S9U_MIC_IID_DMA = 0x6080, S9U_MIC_IID_DLOG = 0x6081,
  S9U_MIC_SG = 0x4004, S9U_MIC_IID_LOG = 0x6030, S9U_MIC_IID_MFC = 0x6031, S9U_MIC_IID_CNV = 0x6032, S9U_MIC_IID_ENC = 0x6033,
  S9U_MIC_IID_SHMEM = 0x6034,
  S9U_MIC_MOD_LOG = 0x0700101A, S9U_MIC_MOD_MFC = 0x07001015,      /* MODULE_ID_DATA_LOGGING, MODULE_ID_MFC (audioreach.h) */
  S9U_MIC_LPAIF_VA = 3, S9U_MIC_INTF = 1, S9U_MIC_CHMASK = 0x3,      /* CODEC_DMA_INTF {lpaif_type 3, intf_index 1, active_channels_mask 3} (ub15) */
  S9U_MIC_PID_HW_EP_MF = 0x08001017, S9U_MIC_PID_FSF = 0x08001018, S9U_MIC_PID_CDMA_INTF = 0x08001063, S9U_MIC_PID_POWER = 0x08001176,
  S9U_MIC_PID_PCM_OUT = 0x08001008, S9U_MIC_MEDIA_PCM = 0x09001000,
  S9U_MIC_PID_ENABLE = 0x08001026, S9U_MIC_PID_LOGCFG = 0x08001031, S9U_MIC_PID_MFC = 0x08001024,
  S9U_MIC_LOG_DEV = 0x19ab, S9U_MIC_LOG_ST = 0x19af,                 /* the logging codes Linux sends to 0x6081 / 0x6020 (ub15) */
  S9U_MIC_CLK = 0x30c, S9U_MIC_CLK_HZ = 19200000,                     /* PRM TX_CORE_MCLK, 2 x 9.6 MHz (NOTES 1.6) */
  S9U_MIC_RATE = 48000, S9U_MIC_BITS = 16, S9U_MIC_CH = 2,
  /* mic2i: READ slots in the low buffer between the play engine's capture slot and its metadata (S9uAmp.h: PLAY 0..19200, CAP
   * 32768..42368, MD 61568..63616): 4 READs of 4800 B (25 ms) in flight (Linux keeps 4); the 200 ms head = 8 READs */
  S9U_MIC_SHM = 42368, S9U_MIC_AREA = 19200,
  S9U_MIC_RD_FRAMES = 1200, S9U_MIC_RD_BYTES = 4800, S9U_MIC_NQ = 4, S9U_MIC_HEAD_RD = 8, S9U_MIC_PH_RD = 64,
  /* mic1e: the ldob10 vote (vreg_l10b_1p8: gts9u-running.dts:6206-6213, PM8550 pmic-id "b"; resource "ldob10" = qcom-rpmh-regulator.c:59
   * "ldo%s%d"; VRM registers +0 voltage mV, +4 enable, +8 mode (:64-70); initial-mode 3 -> PMIC5_LDO_MODE_HPM 7 (:89, :669)) */
  S9U_MIC_L10_MV = 1800, S9U_MIC_L10_MODE = 7, S9U_MIC_RAIL_SETTLE_US = 20000, S9U_MIC_E3_OFF_US = 100000,
  S9U_MIC_NL10 = 5, S9U_MIC_NRL = 4,
  S9U_MIC_NPH = 4, S9U_MIC_BAD_MAX = 8,
  S9U_MIC_TOKEN0 = 0x01000000, S9U_MIC_RTOK0 = 0x01100000, S9U_MIC_NRQ = 16,  /* mic2i: commands (gMicBox); READs (s9u_mic_q); above every play token */
  S9U_MIC_ID = 0x40600f02,                                          /* CORE_ID_0..3 = 02 0f 60 40 (NOTES 1.5) */
  S9U_MIC_PIN_CLK = 6, S9U_MIC_PIN_DATA = 7,
  S9U_MIC_CFG_CLK = 0x2c4, S9U_MIC_VAL_CLK = 0x2, S9U_MIC_CFG_DATA = 0x0c4,   /* Linux's fields: func 1 dmic1, 8 mA, OE (clk) / input (data) */
  S9U_MIC_NREG = 23, S9U_MIC_NREG_C = 19,   /* 19 written (allow table), 4 read only (0x360 / 0x380 / 0x410 / 0x490) */ S9U_MIC_NPIN = 8, S9U_MIC_NG = 18,
  S9U_MIC_LV_ID = 1, S9U_MIC_LV_CAP = 2,
  S9U_MIC_NV = 2, S9U_MIC_NVA = 361,                                /* E0 (vote, Linux's graph and writes), E3 (vote again); VA 0x000..0x5a0 */
  S9U_MIC_SWR_MASK = 0xee, S9U_MIC_SWR_DIV1 = 0xcc,                 /* SWR_MIC_CTL0..2 CLK_SEL_0_1 (lpass-va-macro.c:79-83, probe :1657-1667) */
  S9U_MIC_DMIC_CFG = 0x094, S9U_MIC_RESET_ALL = 0x80,              /* DMIC_CFG RESET_ALL_DMICS (:50-52), cleared at DMIC enable (:665-667) */
  S9U_MIC_LPI_FIELDS = 0x3ff,                                       /* pull 1:0, function 5:2, strength 8:6, OE 9 (pinctrl-lpass-lpi.h:25-28) */
  S9U_MIC_PMIC_PPID = 0x149                                         /* L10B (PM8550 SID 1, LDO10 0x49): read only */
};
/* st: 2 waiting for uptime, 3 running, 10 level 1 done, 20 level 2 done; negative = stopped there (teardown done) */
enum {
  S9U_MIC_ST_WAIT = 2, S9U_MIC_ST_RUN = 3, S9U_MIC_ST_L1_DONE = 10, S9U_MIC_ST_L2_DONE = 20,
  S9U_MIC_ST_LEVEL = -1, S9U_MIC_ST_BUSY = -2, S9U_MIC_ST_NO_DSP = -3, S9U_MIC_ST_MAPIO = -4, S9U_MIC_ST_NO_SHM = -5,
  S9U_MIC_ST_PRM0 = -6, S9U_MIC_ST_PRM1 = -7, S9U_MIC_ST_PRM2 = -8, S9U_MIC_ST_ID = -9, S9U_MIC_ST_PIN = -10, S9U_MIC_ST_INIT = -11,
  S9U_MIC_ST_HWON = -12, S9U_MIC_ST_MAP = -13, S9U_MIC_ST_GRAPH = -14, S9U_MIC_ST_WRITE = -15, S9U_MIC_ST_READ = -16, S9U_MIC_ST_RB = -17,
  S9U_MIC_ST_THREAD = -18, S9U_MIC_ST_SEND = -19,
  /* mic1e: the ldob10 vote stopped the run: no ldob10 in cmd-db, a TCS that did not complete in 20 ms, an incomplete command (CMD_STATUS
   * without ISSUED and COMPL: rpmh-rsc.c tcs_tx_done), anything else (no hook, RSC version, TCS busy, lock) */
  S9U_MIC_ST_RAIL_ADDR = -20, S9U_MIC_ST_RAIL_TMO = -21, S9U_MIC_ST_RAIL_ERR = -22, S9U_MIC_ST_RAIL = -23,
  /* mic2a: a served session: done (the HAL stopped asking), no ring (the hook refused: no host-checked StartInput) */
  S9U_MIC_ST_SV_DONE = 30, S9U_MIC_ST_RING = -24
};
/* mic2a: the served input. A READ's frames go to the ring at the capture position; the position starts one READ behind the timeline's
 * now and moves one READ per READ; once it is more than S9U_MIC_SV_DRIFT frames off now it is set again (the frames between zeroed). */
enum {S9U_MIC_LV_SVC = 3, S9U_MIC_SV_DRIFT = 4800, S9U_MIC_SV_WAIT_MS = 1000, S9U_MIC_SV_HEAD_FR = 9600};   /* mic2i: 200 ms head zeroed for the HAL */
S9U_SA((int)S9U_MIC_SHM >= (int)S9U_AMP_SHM_CAP + (int)S9U_AMP_CAP_BYTES && (int)S9U_MIC_SHM + (int)S9U_MIC_AREA <= (int)S9U_AMP_SHM_MD,
       "mic2i: the mic area lies between the play engine's capture slot and its metadata slot");
S9U_SA(S9U_AMP_SHM_MD + S9U_AMP_MD_BYTES <= S9U_AMP_SHM_BYTES, "inside the mapped low buffer");
S9U_SA(S9U_MIC_NQ * S9U_MIC_RD_BYTES <= S9U_MIC_AREA, "the slots fit");
S9U_SA(S9U_MIC_RD_BYTES == S9U_MIC_RD_FRAMES * S9U_MIC_CH * 2, "16-bit stereo frames");
S9U_SA(S9U_MIC_RD_FRAMES * 40 == S9U_MIC_RATE && S9U_MIC_HEAD_RD * S9U_MIC_RD_FRAMES == S9U_MIC_RATE / 5, "25 ms READs, 200 ms head");
S9U_SA(S9U_MIC_RAIL_SETTLE_US >= 20000 && S9U_MIC_E3_OFF_US >= 100000, "20 ms after a vote, 100 ms off in E3");
S9U_SA(S9U_MIC_LPI_BYTES >= 19 * 0x1000 + 8, "pin 18's CFG and VALUE inside the LPI map");
S9U_SA((uint32_t)S9U_MIC_TOKEN0 >= 0x01000000u && (uint32_t)S9U_MIC_TOKEN0 + 0x10000u <= (uint32_t)S9U_MIC_RTOK0,
       "mic2i: own ranges above the play engine's (commands 0x40000..0xff000, WRITEs from 0x200000 per power-up: 40 h of output to reach 0x01000000)");
S9U_SA(S9U_MIC_CFG_CLK == (1u << 2 | (8u / 2u - 1u) << 6 | 1u << 9), "pinctrl-lpass-lpi.h: function 1, 8 mA, OE");
S9U_SA(S9U_MIC_CFG_DATA == (1u << 2 | (8u / 2u - 1u) << 6), "function 1, 8 mA, input");
S9U_SA(((0xeeu & ~(unsigned)S9U_MIC_SWR_MASK) | S9U_MIC_SWR_DIV1) == 0xcc, "update_bits(0xee, 0xcc) of the POR 0xee is 0xcc");
S9U_SA(((unsigned)S9U_MIC_CFG_CLK & ~(unsigned)S9U_MIC_LPI_FIELDS) == 0 && ((unsigned)S9U_MIC_CFG_DATA & ~(unsigned)S9U_MIC_LPI_FIELDS) == 0, "the pin words stay in Linux's fields");
S9U_SA(((0x401u & ~(unsigned)S9U_MIC_LPI_FIELDS) | S9U_MIC_CFG_CLK) == 0x6c4 && ((0x401u & ~(unsigned)S9U_MIC_LPI_FIELDS) | S9U_MIC_CFG_DATA) == 0x4c4, "B4b133 pins 0x401: Linux leaves 0x6c4 / 0x4c4");
S9U_SA(S9U_MIC_NVA == 0x5a0 / 4 + 1, "0x000..0x5a0");
S9U_SA(S9U_MIC_NQ < S9U_MIC_NRQ, "READ answer ring holds every READ in flight");
S9U_SA(S9U_MIC_NG == 18, "graph steps 0..17");

/* The VA macro write set and every value a write may carry (NOTES 1.5: Linux defaults, Ubuntu idle, Ubuntu recording, negB).
 * s9u_mic_w() refuses anything else; level 1 also requires each initial value to be in its list, so the restore is allowed too. */
typedef struct {uint16_t reg; uint8_t n; uint8_t v[5];} S9uMicAllow;
static const S9uMicAllow s9u_mic_allow[S9U_MIC_NREG] = {
  {0x000, 2, {0x00, 0x01}},             /* CLK_RST_CTRL_MCLK_CONTROL: MCLK_CONTROL_EN */
  {0x004, 3, {0x00, 0x01, 0x03}},       /* FS_CNT_CONTROL: FS_CONTROL_EN, FS_COUNTER_CLR */
  {0x008, 2, {0x00, 0x01}},             /* SWR_CONTROL: SWR_CLK_EN (sm8550 has_swr_master) */
  {0x080, 2, {0x00, 0x02}},             /* TOP_CSR_TOP_CFG0: FS_BROADCAST_EN */
  {0x084, 2, {0x00, 0x01}},             /* TOP_CSR_DMIC0_CTL: DMIC_ENABLE, CLK_SEL 0 = DIV_2 */
  {0x100, 2, {0x00, 0x10}},             /* INP_MUX_ADC_MUX0_CFG0: zero / DMIC0 */
  {0x108, 3, {0x00, 0x20, 0x80}},       /* INP_MUX_ADC_MUX1_CFG0: zero / DMIC1 / DMIC7 */
  {0x400, 4, {0x04, 0x14, 0x24, 0x34}}, /* TX0_TX_PATH_CTL: 48 kHz, PGA_MUTE bit 4, CLK_EN bit 5 */
  {0x404, 2, {0x10, 0xd0}},             /* TX0_TX_PATH_CFG0: DMIC bit 7, 150 Hz HPF */
  {0x40c, 2, {0x00, 0x0f}},             /* TX0_TX_VOL_CTL: +15 dB */
  {0x418, 2, {0x00, 0x01}},             /* TX0_TX_PATH_SEC2: HPF zero gate bit 0 */
  {0x480, 4, {0x04, 0x14, 0x24, 0x34}}, /* TX1 */
  {0x484, 2, {0x10, 0xd0}},
  {0x48c, 2, {0x00, 0x0f}},
  {0x498, 2, {0x00, 0x01}},
  /* mic1c: appended (indices 0..14 unchanged): POR / Linux values only */
  {0x094, 2, {0x80, 0x00}},             /* TOP_CSR_DMIC_CFG: POR 0x80 (lpass-va-macro.c:289), Linux 0x00 (ub8 idle / pos) */
  {0x0d0, 2, {0xee, 0xcc}},             /* TOP_CSR_SWR_MIC_CTL0: POR 0xee (:299), Linux 0xcc (:1659, ub8) */
  {0x0d4, 2, {0xee, 0xcc}},             /* SWR_MIC_CTL1 */
  {0x0d8, 2, {0xee, 0xcc}},             /* SWR_MIC_CTL2 */
  /* mic1e: read only (no value allowed; E1 is gone). Linux never writes them (ub16). 0x410 / 0x490 (TX0 / TX1_TX_PATH_SEC0) change by
   * themselves once the path runs (B4b135: 0 -> 4), so they are reported, not held to their level 1 reading (S9U_MIC_RB_SKIP) */
  {0x360, 0, {0}},
  {0x380, 0, {0}},
  {0x410, 0, {0}},
  {0x490, 0, {0}},
};
/* registers whose teardown reading is reported only (indices in s9u_mic_allow): 0x410, 0x490 */
#define S9U_MIC_RB_SKIP ((1u << 21) | (1u << 22))
S9U_SA(S9U_MIC_NREG == 23, "0x410 / 0x490 are entries 21 / 22");
static inline int s9u_mic_idx(uint32_t reg) {
  for (int i = 0; i < S9U_MIC_NREG; ++i) if (s9u_mic_allow[i].reg == reg) return i;
  return -1;
}
static inline int s9u_mic_allowed(uint32_t reg, uint32_t v) {
  const int i = s9u_mic_idx(reg);
  if (i < 0) return 0;
  for (unsigned j = 0; j < s9u_mic_allow[i].n; ++j) if (s9u_mic_allow[i].v[j] == v) return 1;
  return 0;
}
/* mic1c: Linux's VA macro registers 0x000..0x5a0 while recording (mic1/raw/ub8-mic2.out "capture pos", Ubuntu regmap
 * 6d44000.codec-va_macro, 2026-12-13; generated by mic1/c/test/mklx.py), compared with ours after the V0 setup. Register metadata,
 * no sample. Index = register / 4. */
static const uint8_t s9u_mic_lx[S9U_MIC_NVA] = {
  0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x02, 0x0f, 0x60, 0x40, 0xcc, 0xcc, 0xcc, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x10, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x24, 0xd0, 0x0b, 0x0f, 0x00, 0x00, 0x01, 0x3c, 0x20, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x24, 0xd0, 0x0b, 0x0f, 0x00, 0x00, 0x01, 0x3c, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x04, 0x10, 0x0b, 0x00, 0x00, 0x00, 0x01, 0x3c, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x04, 0x10, 0x0b, 0x00, 0x00, 0x00, 0x01, 0x3c, 0x20,
};
/* LPI pins read at level 1: dmic1..4 clk / data */
static const uint8_t s9u_mic_pins[S9U_MIC_NPIN] = {6, 7, 8, 9, 12, 13, 17, 18};
/* GPIO input (function 0, OE 0: the POR state, Ubuntu's 'in 0 2mA pull down') or already the dmic1 configuration */
static inline int s9u_mic_pin_ok(unsigned pin, uint32_t cfg) {
  if (!((cfg >> 2) & 0xfu) && !(cfg >> 9 & 1u)) return 1;
  return (cfg & S9U_MIC_LPI_FIELDS) == (pin == S9U_MIC_PIN_CLK ? (uint32_t)S9U_MIC_CFG_CLK : (uint32_t)S9U_MIC_CFG_DATA);
}

/* register steps: write v, then wait us */
typedef struct {uint16_t reg; uint8_t v; uint16_t us;} S9uMicStep;
/* mic1e: Linux's VA writes in the order ub16 recorded them (mic1/raw/ub16-wr.out, kprobe on regmap_mmio_write, the VA regmap only;
 * test_mic.c compares the run's whole VA write sequence with test/ub16fix.h). s1 = the first regcache sync, before the graph is opened. */
static const S9uMicStep s9u_mic_s1[] = {
  {0x094, 0x00, 0}, {0x0d0, 0xcc, 0}, {0x0d4, 0xcc, 0}, {0x0d8, 0xcc, 0}, {0x100, 0x10, 0}, {0x108, 0x20, 0},
  {0x400, 0x14, 0}, {0x404, 0xd0, 0}, {0x40c, 0x0f, 0}, {0x480, 0x14, 0}, {0x484, 0xd0, 0}, {0x48c, 0x0f, 0},
};
/* s2 = after the graph is prepared: the fs-gen request twice (va_clk_rsc_fs_gen_request :470-484), the second regcache sync, the SWR
 * clock (:1370-1372); then the decimators and DMIC0 */
static const S9uMicStep s9u_mic_s2[] = {
  {0x000, 0x01, 0}, {0x004, 0x03, 0}, {0x004, 0x01, 0}, {0x080, 0x02, 0}, {0x000, 0x01, 0}, {0x004, 0x01, 0}, {0x080, 0x02, 0},
  {0x094, 0x00, 0}, {0x0d0, 0xcc, 0}, {0x0d4, 0xcc, 0}, {0x0d8, 0xcc, 0}, {0x100, 0x10, 0}, {0x108, 0x20, 0},
  {0x400, 0x14, 0}, {0x404, 0xd0, 0}, {0x40c, 0x0f, 0}, {0x480, 0x14, 0}, {0x484, 0xd0, 0}, {0x48c, 0x0f, 0},
  {0x008, 0x01, 0},
};
/* decimator n (+0x80 n): CLK_EN with the mute on, HPF zero gate, 2 ms, no gate, 6 ms, gain (:745-816; ub16 418 = 0, +2 ms, 1, +6 ms) */
static const S9uMicStep s9u_mic_dec[] = {{0x400, 0x34, 0}, {0x418, 0x00, 2000}, {0x418, 0x01, 6000}, {0x40c, 0x0f, 0}};
static const S9uMicStep s9u_mic_dmic0[] = {{0x084, 0x01, 0}};   /* ub16: DMIC0 enable after both decimators (:662-674) */
static const S9uMicStep s9u_mic_unmute[] = {{0x400, 0x24, 0}};   /* mute_stream (:929-950) */
/* ub16's teardown after the mute: DMIC0 off, both decimators' clock off, SWR clock off, fs-gen release */
static const S9uMicStep s9u_mic_down1[] = {{0x084, 0x00, 0}, {0x400, 0x14, 0}, {0x480, 0x14, 0}, {0x008, 0x00, 0}, {0x000, 0x00, 0}, {0x004, 0x00, 0}, {0x080, 0x00, 0}};
static const S9uMicStep s9u_mic_mute[] = {{0x400, 0x34, 0}};
static const S9uMicStep s9u_mic_n1[] = {{0x108, 0x00, 0}, {0x480, 0x04, 0}};   /* Linux negB: ch1 MUX zero, TX1 clock off */
static const S9uMicStep s9u_mic_n2[] = {{0x108, 0x80, 0}};
static const S9uMicStep s9u_mic_p2[] = {{0x108, 0x20, 0}};
#define S9U_MIC_N(a) ((unsigned)(sizeof(a) / sizeof((a)[0])))

/* ---- the DSP packets (mic1d: Linux's, ub15; test/gprdiff.py compares every one word by word) ---- */
/* device subgraph 0x4008: CODEC_DMA_SOURCE 0x6080 (in 0, out 1) -> DATA_LOGGING 0x6081 (in 1, out 1); TX, record, global position */
static inline uint32_t s9u_mic_open_dev(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token) {
  const S9uAmpMod m[2] = {{AR_MOD_CODEC_DMA_SOURCE, S9U_MIC_IID_DMA, 0, 1}, {S9U_MIC_MOD_LOG, S9U_MIC_IID_DLOG, 1, 1}};
  const uint32_t l[1][2] = {{S9U_MIC_IID_DMA, S9U_MIC_IID_DLOG}};
  return s9u_amp_open_g(out, cap, port, token, S9U_MIC_SG_DEV, 1, 2, 4, m, 2, l, 1);
}
/* audioreach_codec_dma_set_media_format: HW_EP_MF {48000, 16, 2, 1}, FRAME_SIZE_FACTOR {1} (8 B), CODEC_DMA_INTF {lpaif, intf, mask}
 * (16 B), POWER_MODE {0} (8 B) */
static inline uint32_t s9u_mic_cfg_dev(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_SET_CFG);
  const uint32_t cmd = w.n;
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  uint32_t at = s9u_amp_pbegin(&w, S9U_MIC_IID_DMA, S9U_MIC_PID_HW_EP_MF);
  s9u_amp_put32(&w, S9U_MIC_RATE); s9u_amp_put16(&w, S9U_MIC_BITS); s9u_amp_put16(&w, S9U_MIC_CH); s9u_amp_put32(&w, 1);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, S9U_MIC_IID_DMA, S9U_MIC_PID_FSF);
  s9u_amp_put32(&w, 1);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, S9U_MIC_IID_DMA, S9U_MIC_PID_CDMA_INTF);
  s9u_amp_put32(&w, S9U_MIC_LPAIF_VA); s9u_amp_put32(&w, S9U_MIC_INTF); s9u_amp_put32(&w, S9U_MIC_CHMASK);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, S9U_MIC_IID_DMA, S9U_MIC_PID_POWER);
  s9u_amp_put32(&w, 0);
  s9u_amp_pend(&w, at);
  s9u_amp_set32(&w, cmd + 12, w.n - cmd - 16u);
  return s9u_amp_finish(&w);
}
/* one parameter of exactly n words, no padding (Linux: ENABLE 4 B, LOGGING_CONFIG 12 B, MFC 12 B) */
static inline uint32_t s9u_mic_cfg_one(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t iid, uint32_t pid, const uint32_t *v, unsigned n) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_SET_CFG);
  const uint32_t cmd = w.n;
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  s9u_amp_put32(&w, iid); s9u_amp_put32(&w, pid); s9u_amp_put32(&w, 4u * n); s9u_amp_put32(&w, 0);
  for (unsigned i = 0; i < n; ++i) s9u_amp_put32(&w, v[i]);
  s9u_amp_set32(&w, cmd + 12, w.n - cmd - 16u);
  return s9u_amp_finish(&w);
}
/* stream subgraph 0x4003: 0x6081 -> LOG 0x6020 -> MFC 0x6021 -> CNV 0x6022 -> ENC 0x6023 -> RD_SHMEM 0x6024 */
static inline uint32_t s9u_mic_open_st(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token) {
  const S9uAmpMod m[5] = {{S9U_MIC_MOD_LOG, S9U_MIC_IID_LOG, 1, 1}, {S9U_MIC_MOD_MFC, S9U_MIC_IID_MFC, 1, 1}, {AR_MOD_PCM_CNV, S9U_MIC_IID_CNV, 1, 1},
                          {AR_MOD_PCM_ENC, S9U_MIC_IID_ENC, 1, 1}, {AR_MOD_RD_SHMEM, S9U_MIC_IID_SHMEM, 1, 0}};
  const uint32_t l[5][2] = {{S9U_MIC_IID_DLOG, S9U_MIC_IID_LOG}, {S9U_MIC_IID_LOG, S9U_MIC_IID_MFC}, {S9U_MIC_IID_MFC, S9U_MIC_IID_CNV},
                            {S9U_MIC_IID_CNV, S9U_MIC_IID_ENC}, {S9U_MIC_IID_ENC, S9U_MIC_IID_SHMEM}};
  return s9u_amp_open_g(out, cap, port, token, S9U_MIC_SG, 1, 2, 4, m, 5, l, 5);
}
/* PCM_OUTPUT_FORMAT_CFG, one module per packet as Linux: fixed point, PCM, 16 / 1 / 16 / Q15, little endian, interleaved, 2 ch {1, 2} */
static inline uint32_t s9u_mic_cfg_pcm(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t iid) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_SET_CFG);
  const uint32_t cmd = w.n;
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  const uint32_t at = s9u_amp_pbegin(&w, iid, S9U_MIC_PID_PCM_OUT);
  s9u_amp_put32(&w, 1); s9u_amp_put32(&w, S9U_MIC_MEDIA_PCM); s9u_amp_put32(&w, (16u + S9U_MIC_CH + 3u) & ~3u);
  s9u_amp_put16(&w, S9U_MIC_BITS); s9u_amp_put16(&w, 1); s9u_amp_put16(&w, S9U_MIC_BITS); s9u_amp_put16(&w, S9U_MIC_BITS - 1u);
  s9u_amp_put16(&w, 1); s9u_amp_put16(&w, 1); s9u_amp_put16(&w, 0); s9u_amp_put16(&w, S9U_MIC_CH);
  for (unsigned i = 0; i < S9U_MIC_CH; ++i) s9u_amp_put8(&w, i + 1);
  s9u_amp_pend(&w, at);
  s9u_amp_set32(&w, cmd + 12, w.n - cmd - 16u);
  return s9u_amp_finish(&w);
}
/* READ into a slot, to the RD_SHMEM endpoint (Linux q6apm_read: address, handle, size, then four zero words) */
static inline uint32_t s9u_mic_read(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint64_t addr, uint32_t handle, uint32_t bytes) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_READ);
  s9u_amp_set32(&w, 12, S9U_MIC_IID_SHMEM);
  s9u_amp_put32(&w, (uint32_t)addr); s9u_amp_put32(&w, (uint32_t)(addr >> 32)); s9u_amp_put32(&w, handle); s9u_amp_put32(&w, bytes);
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  return s9u_amp_finish(&w);
}
/* graph step i (S9uMicRes.g), Linux's order (ub15 packets 1..13, 18, 36..39): 0 open dev, 1 open stream, 2 cfg 0x6080, 3 enable 0x6081,
 * 4 logging 0x6081, 5 prepare dev, 6 enable 0x6020, 7 logging 0x6020, 8 MFC 0x6021, 9 PCM 0x6022, 10 PCM 0x6023, 11 prepare stream,
 * 12 start stream, 13 start dev (after the first READs), 14 stop dev, 15 close dev, 16 stop stream, 17 close stream */
static inline uint32_t s9u_mic_gpk(uint8_t *b, uint32_t cap, uint32_t t, unsigned i) {
  static const uint32_t en[1] = {1}, ldev[3] = {S9U_MIC_LOG_DEV, 1, 0}, lst[3] = {S9U_MIC_LOG_ST, 1, 0},
                        mfc[3] = {S9U_MIC_RATE, S9U_MIC_BITS | S9U_MIC_CH << 16, 1u | 2u << 16};   /* rate, bits | channels << 16, channel types 1 2 */
  switch (i) {
  case 0: return s9u_mic_open_dev(b, cap, S9U_AMP_PORT, t);
  case 1: return s9u_mic_open_st(b, cap, S9U_AMP_PORT, t);
  case 2: return s9u_mic_cfg_dev(b, cap, S9U_AMP_PORT, t);
  case 3: return s9u_mic_cfg_one(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_DLOG, S9U_MIC_PID_ENABLE, en, 1);
  case 4: return s9u_mic_cfg_one(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_DLOG, S9U_MIC_PID_LOGCFG, ldev, 3);
  case 6: return s9u_mic_cfg_one(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_LOG, S9U_MIC_PID_ENABLE, en, 1);
  case 7: return s9u_mic_cfg_one(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_LOG, S9U_MIC_PID_LOGCFG, lst, 3);
  case 8: return s9u_mic_cfg_one(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_MFC, S9U_MIC_PID_MFC, mfc, 3);
  case 9: return s9u_mic_cfg_pcm(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_CNV);
  case 10: return s9u_mic_cfg_pcm(b, cap, S9U_AMP_PORT, t, S9U_MIC_IID_ENC);
  case 5: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_PREPARE, S9U_MIC_SG_DEV);
  case 11: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_PREPARE, S9U_MIC_SG);
  case 12: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_START, S9U_MIC_SG);
  case 13: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_START, S9U_MIC_SG_DEV);
  case 14: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_STOP, S9U_MIC_SG_DEV);
  case 15: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_CLOSE, S9U_MIC_SG_DEV);
  case 16: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_STOP, S9U_MIC_SG);
  case 17: return ar_graph_command(b, cap, S9U_AMP_PORT, t, AR_OP_GRAPH_CLOSE, S9U_MIC_SG);
  default: return 0;
  }
}

/* ---- READ answers (mic1d): READs are queued without waiting (Linux keeps several in flight); gprReceive hands every packet with a token
 * in [S9U_MIC_RTOK0, +0x10000) to s9u_mic_post, which keeps the answer's first ten payload words (metadata, no sample). One producer
 * (the GPR receive path), one consumer (the mic thread). ---- */
typedef struct {uint32_t tok, op, st, pb, w[10];} S9uMicRd;
typedef struct {volatile uint32_t head, tail, drop, bad; S9uMicRd e[S9U_MIC_NRQ];} S9uMicQ;
static S9uMicQ s9u_mic_q;
static inline int s9u_mic_post(S9uMicQ *q, const uint8_t *data, uint32_t length) {
  GprPacket p;
  if (gpr_decode(data, length, &p) != GprOk || p.token < (uint32_t)S9U_MIC_RTOK0 || p.token >= (uint32_t)S9U_MIC_RTOK0 + 0x10000u) return 0;
  const uint32_t t = __atomic_load_n(&q->tail, __ATOMIC_RELAXED), h = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
  if (t - h >= (uint32_t)S9U_MIC_NRQ) {q->drop = q->drop + 1; return 1;}
  S9uMicRd *e = &q->e[t % S9U_MIC_NRQ];
  e->tok = p.token; e->op = p.opcode; e->pb = p.payload_bytes;
  for (unsigned i = 0; i < 10; ++i)
    e->w[i] = 4u * i + 4u <= p.payload_bytes ? (uint32_t)p.payload[4 * i] | (uint32_t)p.payload[4 * i + 1] << 8 | (uint32_t)p.payload[4 * i + 2] << 16 |
                                                 (uint32_t)p.payload[4 * i + 3] << 24 : 0u;
  e->st = p.opcode == AR_OP_READ_DONE && p.payload_bytes >= 20 ? e->w[0] : 0xfdu;
  if (e->st == 0xfdu) q->bad = q->bad + 1;
  __atomic_store_n(&q->tail, t + 1, __ATOMIC_RELEASE);
  return 1;
}

/* ---- statistics: aggregate sums per phase, nothing per sample is kept ---- */
typedef struct {
  uint32_t reads, shortr, bad, n, hn;         /* READs with data, short / odd answers, failed READs, body frames, head frames */
  int64_t sum[2]; uint64_t sq[2]; int64_t xy;  /* per channel sum and sum of squares, cross sum ch0 * ch1 */
  uint32_t nz[2], pk[2], hnz[2], hpk[2];       /* non-zero samples, |peak| (body); the same over the 200 ms head */
  uint32_t zb, big, odd, stn;                  /* mic1b: READ answers of size 0, over the slot (cut), size not a multiple of 4 (cut), status != 0 */
  uint32_t fop, fw4, fw5, fst, fset;           /* mic1b: the first answer of the phase: opcode, payload words 4 and 5, status (metadata) */
  uint32_t away, nz8, b8, anz, to;             /* mic1d: answers for another address; nonzero bytes among each READ's first 8 (sum) and READs with
                                                  any; nonzero bytes in the whole low buffer once the phase's slots are zero; answer timeouts */
} S9uMicPh;
static inline void s9u_mic_acc(S9uMicPh *p, const int16_t *x, uint32_t frames, int head) {
  for (uint32_t i = 0; i < frames; ++i) {
    const int32_t a = x[2 * i], c = x[2 * i + 1];
    const uint32_t ua = (uint32_t)(a < 0 ? -a : a), uc = (uint32_t)(c < 0 ? -c : c);
    if (head) {
      if (a) p->hnz[0]++;
      if (c) p->hnz[1]++;
      if (ua > p->hpk[0]) p->hpk[0] = ua;
      if (uc > p->hpk[1]) p->hpk[1] = uc;
      continue;
    }
    p->sum[0] += a; p->sum[1] += c;
    p->sq[0] += (uint64_t)((int64_t)a * a); p->sq[1] += (uint64_t)((int64_t)c * c);
    p->xy += (int64_t)a * c;
    if (a) p->nz[0]++;
    if (c) p->nz[1]++;
    if (ua > p->pk[0]) p->pk[0] = ua;
    if (uc > p->pk[1]) p->pk[1] = uc;
  }
  if (head) p->hn += frames; else p->n += frames;
}
static inline void s9u_mic_zero(uint8_t *p, uint32_t n) {
  volatile uint8_t *q = p;
  for (uint32_t i = 0; i < n; ++i) q[i] = 0;
}
static inline uint32_t s9u_mic_nzb(const uint8_t *p, uint32_t n) {   /* a count of nonzero bytes */
  const volatile uint8_t *q = p;
  uint32_t c = 0;
  for (uint32_t i = 0; i < n; ++i) c += q[i] != 0;
  return c;
}

/* ---- the run ---- */
typedef struct {uint32_t st, bytes, off, handle, op, w4;} S9uMicAns;   /* a command's answer (status; MEM_MAP: handle) */
typedef struct {
  void *ctx;
  uint32_t (*va_rd)(void *ctx, uint32_t off);
  void (*va_wr)(void *ctx, uint32_t off, uint32_t v);
  uint32_t (*lpi_rd)(void *ctx, uint32_t off);
  void (*lpi_wr)(void *ctx, uint32_t off, uint32_t v);
  int (*cmd)(void *ctx, const uint8_t *pk, uint32_t n, S9uMicAns *a);   /* 0 = answered (any status) */
  void (*wait)(void *ctx, uint32_t us);
  uint32_t (*now)(void *ctx);                                           /* us */
  uint8_t *shm;                                                         /* the low buffer, mapped */
  uint64_t shm_dsp;                                                     /* its DSP address */
  uint32_t shm_bytes, level;
} S9uMicOps;
/* mic1e: one ldob10 request set through the apps RSC (on: mode, voltage, enable; off: enable 0), each a TCS active request waited for:
 * rc 0 done; -1 no ldob10 in cmd-db; -2 no RSC / RSC version < 3; -3 TCS lock; -4 TCS not idle; -5 no request; -6 not complete in 20 ms;
 * -7 complete without ISSUED + COMPL. sent: requests triggered; st / us: CMD_STATUS and the wait of each; irq: IRQ_STATUS bit of each */
typedef struct {int32_t rc; uint32_t sent, n, st[3], us[3], irq;} S9uMicRl;
/* mic2a: the input ring (ShengAudioAbi.h memory type 2: 16-bit mono, sample time t at frame t % frames) and its in_written */
typedef struct S9uMicRing {int16_t *ring; uint32_t frames; volatile uint64_t *written;} S9uMicRing;
/* mic2h: per-block statistics of a served session (ch0, the channel the HAL gets): one block = S9U_MIC_BLK_FR frames (100 ms) counted
 * from the session's first READ; n, sum, sum of squares, |peak|, nonzero count and, as the only per-sample values, the block's first
 * S9U_MIC_BLK_RAW 16-bit words as the slot holds them (frames 0..3, ch0 / ch1 interleaved). The last S9U_MIC_BLK_SES sessions are kept. */
enum {S9U_MIC_BLK_FR = 4800, S9U_MIC_BLK_N = 32, S9U_MIC_BLK_SES = 8, S9U_MIC_BLK_RAW = 8};
S9U_SA(S9U_MIC_BLK_RAW == 8 && S9U_MIC_BLK_FR == 4 * S9U_MIC_RD_FRAMES && S9U_MIC_BLK_N * S9U_MIC_BLK_FR <= 4 * S9U_MIC_RATE,
       "8 words per 100 ms block, at most 4 s per session");
typedef struct {uint32_t n, nz, pk, pad; int64_t sum; uint64_t sq; int32_t raw[S9U_MIC_BLK_RAW];} S9uMicBlk;
typedef struct {uint32_t ses, nb, t0, t1; uint64_t fr; S9uMicBlk b[S9U_MIC_BLK_N];} S9uMicBlkS;
/* mic2a: served sessions, aggregate only (ph: sums over every served READ, as a self-test phase) */
typedef struct {
  uint32_t sessions, ends, st, reads, away, zb, to, resync, skipped, ringfail, busy;
  uint32_t hd, hot, hotok, cold, coldok, pf, mapf, maphot;   /* mic2i: head frames zeroed; sessions begun with the play engine HOT / not
                                                              * (and those that ended SV_DONE); play faults during a session; map refusals */
  uint64_t frames, pos;
  S9uMicPh ph;
  uint64_t sfr;                                /* mic2h: frames of the current session */
  S9uMicBlkS *blk;                             /* mic2h: S9U_MIC_BLK_SES session records (the caller's allocation), or none */
} S9uMicSv;
/* hooks set by the caller before s9u_mic_run; they get S9uMicOps.ctx */
typedef struct {
  int (*pmic)(void *ctx, uint32_t reg, uint32_t *v);                    /* one L10B byte through the SPMI observer; 0 = read */
  int (*send)(void *ctx, const uint8_t *pk, uint32_t n);                /* mic1d: a packet queued without waiting (READs); 0 = sent */
  int (*rail)(void *ctx, int on, S9uMicRl *out);                        /* mic1e: the ldob10 vote; returns out->rc */
  int (*want)(void *ctx);                                               /* mic2a: 1 while the HAL asks for input */
  int (*ring)(void *ctx, int open, struct S9uMicRing *g);               /* mic2a: open 1: 0 = g is the host-checked input ring; open 0: closed */
  uint64_t (*clock)(void *ctx);                                         /* mic2a: now, frames on the service timeline */
} S9uMicPm;
static S9uMicPm s9u_mic_pm;
typedef struct {
  int st; uint32_t lv, up, held, smmu;
  uint32_t prmsent, prm[3], rel[3];            /* requests sent (bits), request / release statuses (0xff none, 0xfe no answer) */
  uint32_t id, pin[S9U_MIC_NPIN][2];           /* CORE_ID bytes, LPI CFG / VALUE */
  uint32_t init[S9U_MIC_NREG], rb[S9U_MIC_NREG], rbbad, pinrb, wrote, pinw, writes, notallowed, nohold;
  uint32_t maph, mapst, sgo, sgs, g[S9U_MIC_NG], gfail, t[4], slotnz;   /* slotnz: nonzero bytes in the buffer after the teardown */
  S9uMicPh ph[S9U_MIC_NPH];
  S9uMicPh vph[S9U_MIC_NV];                    /* mic1e: E0, E3, 3 s each */
  int vwin;                                    /* the first of them with a nonzero ch0 sample (-1 none) */
  uint32_t vrun, vskip, vcfg, vrb[5];          /* ran / skipped (bits); 0; read backs: SWR_MIC_CTL, DMIC_CFG, pins, 0, 0 */
  uint32_t vaall[S9U_MIC_NVA], nd;             /* VA 0x000..0x5a0 after E0; registers unlike Linux's */
  uint32_t pinv0[2], pinlx[2];                 /* pins 6 / 7 CFG as read after the writes; what Linux's set_mux + config_set leave */
  uint32_t l10[S9U_MIC_NL10][2], l10apid, l10addr;   /* L10B bytes (SPMI, report only): level 1, end, after the vote, E3 off, E3 on; APID; ldob10 */
  uint32_t l10st, voted, railon, railoff;      /* mic1e: 0; our vote is in (requests sent, not withdrawn); first / last rc */
  S9uMicRl rl[S9U_MIC_NRL];                    /* mic1e: the vote, E3 off, E3 on, the teardown's enable 0 */
  uint32_t rtok, rsent, rdone, drained;        /* READs sent, answered, answers taken after the stop */
  uint32_t x1set, x1tok, x1sent[2], x1[8];     /* the first READ_DONE: token, the address of the first READ sent, its first 8 payload words */
  uint32_t qdrop, qbad, aud;                   /* answer ring overflows / non READ_DONE answers; native_audio_stats[0] at the start (set by the caller) */
} S9uMicRes;

static inline uint32_t s9u_mic_r(const S9uMicOps *o, S9uMicRes *r, uint32_t reg) {
  if (!r->held || reg + 4u > S9U_MIC_VA_BYTES) {r->nohold++; return 0xffffffffu;}
  return o->va_rd(o->ctx, reg);
}
static inline int s9u_mic_w(const S9uMicOps *o, S9uMicRes *r, uint32_t reg, uint32_t v) {
  if (!r->held) {r->nohold++; return -1;}
  if (!s9u_mic_allowed(reg, v)) {r->notallowed++; return -1;}
  r->wrote = 1;
  o->va_wr(o->ctx, reg, v);
  r->writes++;
  return 0;
}
static inline uint32_t s9u_mic_pr(const S9uMicOps *o, S9uMicRes *r, unsigned pin, unsigned reg) {
  if (!r->held || pin * 0x1000u + reg + 4u > S9U_MIC_LPI_BYTES) {r->nohold++; return 0xffffffffu;}
  return o->lpi_rd(o->ctx, pin * 0x1000u + reg);
}
/* what lpi_gpio_set_mux + lpi_config_set leave in a CFG word: Linux replaces function, pull, strength and OE (pinctrl-lpass-lpi.h:25-28,
 * pinctrl-lpass-lpi.c:162-167, 330-336) and keeps every other bit of the word it read */
static inline uint32_t s9u_mic_pin_lx(uint32_t init, uint32_t fields) {return (init & ~(uint32_t)S9U_MIC_LPI_FIELDS) | fields;}
/* pins 6 / 7 only: CFG to Linux's read-modify-write of the level 1 word or back to it; the clock's VALUE to 2 (output high) or back */
static inline int s9u_mic_pw(const S9uMicOps *o, S9uMicRes *r, unsigned pin, unsigned reg, uint32_t v) {
  if (!r->held) {r->nohold++; return -1;}
  if (pin != S9U_MIC_PIN_CLK && pin != S9U_MIC_PIN_DATA) {r->notallowed++; return -1;}
  const unsigned k = pin - S9U_MIC_PIN_CLK;
  const uint32_t want = reg ? (pin == S9U_MIC_PIN_CLK ? (uint32_t)S9U_MIC_VAL_CLK : r->pin[k][1])
                            : s9u_mic_pin_lx(r->pin[k][0], pin == S9U_MIC_PIN_CLK ? (uint32_t)S9U_MIC_CFG_CLK : (uint32_t)S9U_MIC_CFG_DATA);
  if ((reg != 0 && reg != 4) || (v != want && v != r->pin[k][reg ? 1 : 0])) {r->notallowed++; return -1;}
  r->pinw = 1;
  o->lpi_wr(o->ctx, pin * 0x1000u + reg, v);
  r->writes++;
  return 0;
}
static inline int s9u_mic_seq(const S9uMicOps *o, S9uMicRes *r, const S9uMicStep *s, unsigned n, uint32_t base) {
  for (unsigned i = 0; i < n; ++i) {
    if (s9u_mic_w(o, r, s[i].reg + base, s[i].v)) return S9U_MIC_ST_WRITE;
    if (s[i].us) o->wait(o->ctx, s[i].us);
  }
  return 0;
}
static inline int s9u_mic_cmd(const S9uMicOps *o, uint8_t *b, uint32_t n, S9uMicAns *a) {
  a->st = 0xfe; a->bytes = a->off = a->handle = a->op = a->w4 = 0;
  if (!n || o->cmd(o->ctx, b, n, a)) {a->st = 0xfe; return -1;}
  return a->st ? -1 : 0;
}
static inline int s9u_mic_g(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, uint32_t *tok, unsigned i) {
  const uint32_t n = s9u_mic_gpk(b, cap, ++*tok, i);
  if (i == 0) r->sgo |= 1u;
  if (i == 1) r->sgo |= 2u;
  if (i == 12) r->sgs |= 2u;
  if (i == 13) r->sgs |= 1u;
  S9uMicAns a;
  const int e = s9u_mic_cmd(o, b, n, &a);
  r->g[i] = a.st;
  return e;
}
/* mic1e: the ldob10 vote k (0 the vote, 1 E3 off, 2 E3 on, 3 the teardown's withdrawal); a stop code when it did not complete */
static inline int s9u_mic_rail(const S9uMicOps *o, S9uMicRes *r, unsigned k, int on) {
  S9uMicRl *l = &r->rl[k];
  l->rc = -8; l->sent = l->n = l->irq = 0;
  for (unsigned i = 0; i < 3; ++i) l->st[i] = l->us[i] = 0;
  const int rc = s9u_mic_pm.rail ? s9u_mic_pm.rail(o->ctx, on, l) : -8;
  l->rc = rc;
  if (on && l->sent) r->voted = 1;
  if (!on && !rc) r->voted = 0;
  if (k == 0) r->railon = (uint32_t)rc;
  if (k == 3) r->railoff = (uint32_t)rc;
  return rc == 0 ? 0 : rc == -1 ? S9U_MIC_ST_RAIL_ADDR : rc == -6 ? S9U_MIC_ST_RAIL_TMO : rc == -7 ? S9U_MIC_ST_RAIL_ERR : S9U_MIC_ST_RAIL;
}
/* the L10B bytes (TYPE, SUBTYPE, STATUS1, STATUS2, VSET_LB, VSET_UB, MODE, EN_CTL) packed low byte first; read only */
static const uint8_t s9u_mic_pmic_regs[8] = {0x04, 0x05, 0x08, 0x09, 0x40, 0x41, 0x45, 0x46};
static inline int s9u_mic_l10(const S9uMicOps *o, uint32_t w[2]) {
  w[0] = w[1] = 0xffffffffu;
  if (!s9u_mic_pm.pmic) return -1;
  uint32_t lo = 0, hi = 0;
  for (unsigned i = 0; i < 8; ++i) {
    uint32_t v = 0;
    if (s9u_mic_pm.pmic(o->ctx, s9u_mic_pmic_regs[i], &v)) return -1;
    if (i < 4) lo |= (v & 0xffu) << (8u * i); else hi |= (v & 0xffu) << (8u * (i - 4u));
  }
  w[0] = lo; w[1] = hi;
  return 0;
}
/* ---- READs: queued without waiting, answers through s9u_mic_q ---- */
static inline int s9u_mic_rsend(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, unsigned s) {
  const uint32_t bytes = S9U_MIC_RD_BYTES;
  s9u_mic_zero(o->shm + S9U_MIC_SHM + s * bytes, bytes);
  S9U_AMP_BAR();   /* the zeros reach memory before the DSP is asked to fill */
  const uint64_t da = o->shm_dsp + S9U_MIC_SHM + (uint64_t)s * bytes;
  if (!r->rsent) {r->x1sent[0] = (uint32_t)da; r->x1sent[1] = (uint32_t)(da >> 32);}
  const uint32_t n = s9u_mic_read(b, cap, S9U_AMP_PORT, (uint32_t)S9U_MIC_RTOK0 + (r->rtok++ & 0xffffu), da, r->maph, bytes);
  r->rsent++;
  return n && s9u_mic_pm.send && !s9u_mic_pm.send(o->ctx, b, n) ? 0 : -1;
}
static inline int s9u_mic_rwait(const S9uMicOps *o, S9uMicRd *e, uint32_t ms) {   /* the next answer within ms; metadata only */
  for (uint32_t i = 0; i <= ms; ++i) {
    const uint32_t h = __atomic_load_n(&s9u_mic_q.head, __ATOMIC_RELAXED);
    if (__atomic_load_n(&s9u_mic_q.tail, __ATOMIC_ACQUIRE) != h) {
      *e = s9u_mic_q.e[h % S9U_MIC_NRQ];
      __atomic_store_n(&s9u_mic_q.head, h + 1, __ATOMIC_RELEASE);
      return 0;
    }
    if (i < ms) o->wait(o->ctx, 1000);
  }
  return -1;
}
/* one phase: 9600 B x 4 in flight, 64 READs. The answers come in order; answer k
 * belongs to slot k % nq, and it is summed only when its address is that slot's (else away). startdev: START 0x4008 after the first
 * READs are queued (Linux: START 0x4003, READ x4, START 0x4008). */
static inline int s9u_mic_phase(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, uint32_t *tok, S9uMicPh *p, int startdev) {
  const uint32_t bytes = S9U_MIC_RD_BYTES, nq = S9U_MIC_NQ, nrd = S9U_MIC_PH_RD, head = S9U_MIC_HEAD_RD;
  uint32_t sent = 0;
  for (; sent < nq; ++sent) if (s9u_mic_rsend(o, r, b, cap, sent)) return S9U_MIC_ST_SEND;
  if (startdev && s9u_mic_g(o, r, b, cap, tok, 13)) {r->gfail = 14u | (r->g[13] & 0xffu) << 8; return S9U_MIC_ST_GRAPH;}
  for (uint32_t k = 0; k < nrd; ++k) {
    S9uMicRd e;
    if (s9u_mic_rwait(o, &e, 1000)) {p->to++; return S9U_MIC_ST_READ;}
    S9U_AMP_BAR();   /* READ_DONE seen before the slot is read */
    r->rdone++;
    if (!r->x1set) {r->x1set = 1; r->x1tok = e.tok; for (unsigned i = 0; i < 8; ++i) r->x1[i] = e.w[i];}
    if (!p->fset) {p->fset = 1; p->fop = e.op; p->fw4 = e.w[4]; p->fw5 = e.w[5]; p->fst = e.st;}
    if (e.st) p->stn++;
    const unsigned s = k % nq;
    const uint64_t a = (uint64_t)e.w[1] | (uint64_t)e.w[2] << 32;
    if (a != o->shm_dsp + S9U_MIC_SHM + (uint64_t)s * bytes) p->away++;
    else {
      uint32_t nb = e.w[4];
      if (!nb) p->zb++;
      if (nb > bytes) {p->big++; nb = bytes;}
      if (nb & 3u) {p->odd++; nb &= ~3u;}
      if (nb) {
        if (nb != bytes) p->shortr++;
        const uint32_t c8 = s9u_mic_nzb(o->shm + S9U_MIC_SHM + s * bytes, 8u);
        p->nz8 += c8; if (c8) p->b8++;
        s9u_mic_acc(p, (const int16_t *)(o->shm + S9U_MIC_SHM + s * bytes), nb / 4u, k < head);
        p->reads++;
      }
    }
    if (sent < nrd) {if (s9u_mic_rsend(o, r, b, cap, s)) return S9U_MIC_ST_SEND; ++sent;}
    else s9u_mic_zero(o->shm + S9U_MIC_SHM + s * bytes, bytes);
  }
  s9u_mic_zero(o->shm + S9U_MIC_SHM, S9U_MIC_AREA);
  p->anz = s9u_mic_nzb(o->shm + S9U_AMP_PLAY_BYTES, S9U_AMP_SHM_CAP - S9U_AMP_PLAY_BYTES);   /* mic2i: what the DSP wrote in the gap no one owns */
  return 0;
}
/* mic2a: level 1 and level 2's setup (as mic1e: PRM, the vote, map, pins, writes in ub16's order, graph, START 0x4003); 0 = ready for READs
 * (level 2) or level 1 done */
static inline int s9u_mic_setup(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, uint32_t *tok) {
  if (o->level != S9U_MIC_LV_ID && o->level != S9U_MIC_LV_CAP) return S9U_MIC_ST_LEVEL;
  if (!o->shm || o->shm_bytes < S9U_AMP_SHM_BYTES) return S9U_MIC_ST_NO_SHM;
  /* the three PRM requests; nothing of the VA macro or the LPI is touched unless all three answered 0 */
  for (unsigned i = 0; i < 3; ++i) {
    const uint32_t t = ++*tok;
    const uint32_t n = i == 0 ? ar_prm_vote(b, cap, S9U_AMP_PORT, t, AR_HW_MACRO, 1) : i == 1 ? ar_prm_vote(b, cap, S9U_AMP_PORT, t, AR_HW_DCODEC, 1)
                                                                                     : ar_prm_clock_attr(b, cap, S9U_AMP_PORT, t, S9U_MIC_CLK, S9U_MIC_CLK_HZ, 1);
    r->prmsent |= 1u << i;
    S9uMicAns a;
    (void)s9u_mic_cmd(o, b, n, &a);
    r->prm[i] = a.st;
    if (a.st) return S9U_MIC_ST_PRM0 - (int)i;
  }
  r->held = 1;
  r->t[0] = o->now(o->ctx);
  /* level 1: identity, initial values, pins, L10B (read only) */
  r->id = 0;
  for (unsigned i = 0; i < 4; ++i) r->id |= (s9u_mic_r(o, r, 0x0c0u + 4u * i) & 0xffu) << (8u * i);
  for (unsigned i = 0; i < S9U_MIC_NREG; ++i) r->init[i] = s9u_mic_r(o, r, s9u_mic_allow[i].reg);
  for (unsigned i = 0; i < S9U_MIC_NPIN; ++i) {r->pin[i][0] = s9u_mic_pr(o, r, s9u_mic_pins[i], 0); r->pin[i][1] = s9u_mic_pr(o, r, s9u_mic_pins[i], 4);}
  (void)s9u_mic_l10(o, r->l10[0]);
  if (r->id != (uint32_t)S9U_MIC_ID) return S9U_MIC_ST_ID;
  if (!s9u_mic_pin_ok(S9U_MIC_PIN_CLK, r->pin[0][0]) || !s9u_mic_pin_ok(S9U_MIC_PIN_DATA, r->pin[1][0])) return S9U_MIC_ST_PIN;
  for (unsigned i = 0; i < S9U_MIC_NREG_C; ++i) if (!s9u_mic_allowed(s9u_mic_allow[i].reg, r->init[i])) return S9U_MIC_ST_INIT;   /* E1 apart */
  if ((r->init[0] & 1u) || (r->init[4] & 1u) || (r->init[7] & 0x20u) || (r->init[11] & 0x20u)) return S9U_MIC_ST_HWON;
  if (o->level == S9U_MIC_LV_ID) return 0;
  /* level 2 (mic1e): the ldob10 vote first (nothing of the VA macro is written before it completes), its SPMI bytes, 20 ms; then map,
   * pins, ub16's first regcache sync, the graph as ub15, ub16's fs-gen / second sync / SWR clock, decimators 0 and 1, DMIC0, unmute */
  int e = s9u_mic_rail(o, r, 0, 1);
  (void)s9u_mic_l10(o, r->l10[2]);
  if (e) return e;
  o->wait(o->ctx, S9U_MIC_RAIL_SETTLE_US);
  {
    S9uMicAns a;
    r->mapst = 0xff;
    if (s9u_mic_cmd(o, b, ar_map(b, cap, S9U_AMP_PORT, ++*tok, o->shm_dsp, S9U_AMP_SHM_BYTES), &a) || !a.handle) {r->mapst = a.st; return S9U_MIC_ST_MAP;}
    r->maph = a.handle; r->mapst = 0;
  }
  s9u_mic_zero(o->shm + S9U_MIC_SHM, S9U_MIC_AREA);   /* mic2i: our area only; the play engine's slots stay as they are */
  r->pinlx[0] = s9u_mic_pin_lx(r->pin[0][0], S9U_MIC_CFG_CLK); r->pinlx[1] = s9u_mic_pin_lx(r->pin[1][0], S9U_MIC_CFG_DATA);
  if (s9u_mic_pw(o, r, S9U_MIC_PIN_CLK, 4, S9U_MIC_VAL_CLK) || s9u_mic_pw(o, r, S9U_MIC_PIN_DATA, 0, r->pinlx[1]) ||
      s9u_mic_pw(o, r, S9U_MIC_PIN_CLK, 0, r->pinlx[0])) return S9U_MIC_ST_WRITE;
  for (unsigned i = 0; i < 2; ++i) r->pinv0[i] = s9u_mic_pr(o, r, s9u_mic_pins[i], 0);
  r->vrb[2] = (r->pinv0[0] & 0xffffu) | (r->pinv0[1] & 0xffffu) << 16;
  if ((e = s9u_mic_seq(o, r, s9u_mic_s1, S9U_MIC_N(s9u_mic_s1), 0))) return e;
  r->vrb[0] = 0;
  for (unsigned i = 0; i < 3; ++i) r->vrb[0] |= (s9u_mic_r(o, r, 0x0d0u + 4u * i) & 0xffu) << (8u * i);
  r->vrb[1] = s9u_mic_r(o, r, S9U_MIC_DMIC_CFG);
  for (unsigned i = 0; i < 12; ++i) if (s9u_mic_g(o, r, b, cap, tok, i)) {r->gfail = (i + 1) | (r->g[i] & 0xffu) << 8; return S9U_MIC_ST_GRAPH;}
  if ((e = s9u_mic_seq(o, r, s9u_mic_s2, S9U_MIC_N(s9u_mic_s2), 0)) || (e = s9u_mic_seq(o, r, s9u_mic_dec, S9U_MIC_N(s9u_mic_dec), 0)) ||
      (e = s9u_mic_seq(o, r, s9u_mic_dec, S9U_MIC_N(s9u_mic_dec), 0x80)) || (e = s9u_mic_seq(o, r, s9u_mic_dmic0, 1, 0))) return e;
  if ((e = s9u_mic_seq(o, r, s9u_mic_unmute, 1, 0)) || (e = s9u_mic_seq(o, r, s9u_mic_unmute, 1, 0x80))) return e;
  if (s9u_mic_g(o, r, b, cap, tok, 12)) {r->gfail = 13u | (r->g[12] & 0xffu) << 8; return S9U_MIC_ST_GRAPH;}
  r->t[1] = o->now(o->ctx);
  return 0;
}
static inline int s9u_mic_body(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, uint32_t *tok) {
  int e = s9u_mic_setup(o, r, b, cap, tok);
  if (e || o->level == S9U_MIC_LV_ID) return e;
  /* E0, then (ch0 zero) E3: the vote withdrawn, 100 ms, the vote again, 20 ms, 3 s more. START 0x4008 inside E0 after its first READs */
  r->vwin = -1;
  for (unsigned v = 0; v < S9U_MIC_NV && r->vwin < 0; ++v) {
    if (v == 1) {
      e = s9u_mic_rail(o, r, 1, 0);
      (void)s9u_mic_l10(o, r->l10[3]);
      if (e) return e;
      o->wait(o->ctx, S9U_MIC_E3_OFF_US);
      e = s9u_mic_rail(o, r, 2, 1);
      (void)s9u_mic_l10(o, r->l10[4]);
      if (e) return e;
      o->wait(o->ctx, S9U_MIC_RAIL_SETTLE_US);
    }
    r->vrun |= 1u << v;
    if ((e = s9u_mic_phase(o, r, b, cap, tok, &r->vph[v], v == 0))) return e;
    if (v == 0) {   /* the whole VA register file against Linux's while recording */
      r->nd = 0;
      for (unsigned i = 0; i < S9U_MIC_NVA; ++i) {r->vaall[i] = s9u_mic_r(o, r, 4u * i); if (r->vaall[i] != s9u_mic_lx[i]) r->nd++;}
    }
    if (r->vph[v].nz[0]) r->vwin = (int)v;
  }
  if (r->vwin < 0) {r->t[2] = o->now(o->ctx); return 0;}   /* all zero: no main phases */
  for (unsigned k = 0; k < S9U_MIC_NPH; ++k) {
    if (k == 1) e = s9u_mic_seq(o, r, s9u_mic_n1, S9U_MIC_N(s9u_mic_n1), 0);
    if (k == 2 && !(e = s9u_mic_seq(o, r, s9u_mic_n2, S9U_MIC_N(s9u_mic_n2), 0)) && !(e = s9u_mic_seq(o, r, s9u_mic_dec, S9U_MIC_N(s9u_mic_dec), 0x80)))
      e = s9u_mic_seq(o, r, s9u_mic_unmute, 1, 0x80);
    if (k == 3) e = s9u_mic_seq(o, r, s9u_mic_p2, S9U_MIC_N(s9u_mic_p2), 0);
    if (e) return e;
    if ((e = s9u_mic_phase(o, r, b, cap, tok, &r->ph[k], 0))) return e;
  }
  r->t[2] = o->now(o->ctx);
  return 0;
}
/* the teardown: runs after any body outcome, undoes what was reached (Linux's order: STOP / CLOSE 0x4008, then 0x4003) */
static inline void s9u_mic_down(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, uint32_t *tok) {
  if (r->held && r->wrote) {
    (void)s9u_mic_seq(o, r, s9u_mic_mute, 1, 0);
    (void)s9u_mic_seq(o, r, s9u_mic_mute, 1, 0x80);
  }
  if (r->sgs & 1u) (void)s9u_mic_g(o, r, b, cap, tok, 14);
  if (r->sgo & 1u) (void)s9u_mic_g(o, r, b, cap, tok, 15);
  if (r->sgs & 2u) (void)s9u_mic_g(o, r, b, cap, tok, 16);
  if (r->sgo & 2u) (void)s9u_mic_g(o, r, b, cap, tok, 17);
  if (r->rsent) {   /* READs the stop handed back (metadata dropped), then every slot zero */
    S9uMicRd e;
    while (!s9u_mic_rwait(o, &e, 200)) r->drained++;
  }
  if (r->held && r->wrote) {
    (void)s9u_mic_seq(o, r, s9u_mic_down1, S9U_MIC_N(s9u_mic_down1), 0);   /* ub16's order */
    /* every written register back to its level 1 reading, in reverse table order (DMIC_CFG / SWR_MIC_CTL, decimators, MUX, DMIC0, SWR, FS,
     * MCLK); the four read only registers are not written */
    for (unsigned i = S9U_MIC_NREG_C; i-- > 0;)
      if (s9u_mic_r(o, r, s9u_mic_allow[i].reg) != r->init[i]) (void)s9u_mic_w(o, r, s9u_mic_allow[i].reg, r->init[i]);
  }
  if (r->maph) {
    S9uMicAns a;
    (void)s9u_mic_cmd(o, b, ar_unmap(b, cap, S9U_AMP_PORT, ++*tok, r->maph), &a);
    r->mapst |= (a.st & 0xffu) << 8;
  }
  if (r->held && r->pinw) {   /* pins back to the level 1 words: data, then the clock's CFG before its VALUE */
    (void)s9u_mic_pw(o, r, S9U_MIC_PIN_DATA, 0, r->pin[1][0]);
    (void)s9u_mic_pw(o, r, S9U_MIC_PIN_CLK, 0, r->pin[0][0]);
    (void)s9u_mic_pw(o, r, S9U_MIC_PIN_CLK, 4, r->pin[0][1]);
  }
  if (r->voted) (void)s9u_mic_rail(o, r, 3, 0);   /* mic1e: our ldob10 vote withdrawn (enable 0), whatever the outcome */
  if (r->held) {   /* read back while the PRM votes are still held; 0x410 / 0x490 reported only */
    for (unsigned i = 0; i < S9U_MIC_NREG; ++i) {r->rb[i] = s9u_mic_r(o, r, s9u_mic_allow[i].reg); if (r->rb[i] != r->init[i] && !(S9U_MIC_RB_SKIP >> i & 1u)) r->rbbad++;}
    for (unsigned i = 0; i < 2; ++i) if (s9u_mic_pr(o, r, s9u_mic_pins[i], 0) != r->pin[i][0]) r->pinrb |= 1u << i;
    (void)s9u_mic_l10(o, r->l10[1]);
  }
  r->held = 0;
  for (unsigned i = 3; i-- > 0;) {   /* clock, dcodec, macro: every request that was sent is released */
    if (!(r->prmsent >> i & 1u)) continue;
    const uint32_t t = ++*tok;
    const uint32_t n = i == 0 ? ar_prm_vote(b, cap, S9U_AMP_PORT, t, AR_HW_MACRO, 0) : i == 1 ? ar_prm_vote(b, cap, S9U_AMP_PORT, t, AR_HW_DCODEC, 0)
                                                                                     : ar_prm_clock_attr(b, cap, S9U_AMP_PORT, t, S9U_MIC_CLK, 0, 1);
    S9uMicAns a;
    (void)s9u_mic_cmd(o, b, n, &a);
    r->rel[i] = a.st;
  }
  r->qdrop = s9u_mic_q.drop; r->qbad = s9u_mic_q.bad;
  if (o->shm && o->shm_bytes >= S9U_AMP_SHM_BYTES) {
    s9u_mic_zero(o->shm + S9U_MIC_SHM, S9U_MIC_AREA);
    r->slotnz = s9u_mic_nzb(o->shm + S9U_MIC_SHM, S9U_MIC_AREA);   /* mic2i: our area only */
  }
}
static inline void s9u_mic_reset(const S9uMicOps *o, S9uMicRes *r) {
  r->slotnz = 0xffffffffu;
  r->vwin = -1; r->vrun = r->vskip = r->vcfg = r->nd = 0; r->l10st = r->voted = r->railon = r->railoff = 0; r->vrb[3] = r->vrb[4] = 0; r->rtok = r->rsent = r->rdone = r->drained = r->x1set = 0;
  for (unsigned i = 0; i < S9U_MIC_NL10; ++i) r->l10[i][0] = r->l10[i][1] = 0xffffffffu;
  for (unsigned k = 0; k < S9U_MIC_NRL; ++k) {r->rl[k].rc = 1; r->rl[k].sent = r->rl[k].n = r->rl[k].irq = 0; for (unsigned i = 0; i < 3; ++i) r->rl[k].st[i] = r->rl[k].us[i] = 0;}   /* rc 1: not tried */
  r->lv = o->level; r->held = 0; r->prmsent = 0; r->maph = 0; r->sgo = r->sgs = 0; r->wrote = r->pinw = 0;
  for (unsigned i = 0; i < 3; ++i) r->prm[i] = r->rel[i] = 0xff;
  for (unsigned i = 0; i < S9U_MIC_NG; ++i) r->g[i] = 0xff;
  s9u_mic_q.head = 0; s9u_mic_q.tail = 0;
  r->st = S9U_MIC_ST_RUN;
}
static inline void s9u_mic_run(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap) {
  uint32_t tok = S9U_MIC_TOKEN0;
  s9u_mic_reset(o, r);
  const int e = s9u_mic_body(o, r, b, cap, &tok);
  s9u_mic_down(o, r, b, cap, &tok);
  int st = e ? e : o->level == S9U_MIC_LV_ID ? S9U_MIC_ST_L1_DONE : S9U_MIC_ST_L2_DONE;
  if (!e && (r->rbbad || r->pinrb || r->notallowed || r->nohold || r->slotnz)) st = S9U_MIC_ST_RB;
  r->t[3] = o->now(o->ctx);
  r->st = st;
}

/* ---- mic2a: the served input (s9mic=3) ---- */
/* frames of ch0 (DMIC0; the slot is 16-bit stereo) into the ring at sample time pos, then in_written; the ring is the only place */
static inline void s9u_mic_put(S9uMicRing *g, const int16_t *x, uint32_t frames, uint64_t pos) {
  for (uint32_t i = 0; i < frames; ++i) g->ring[(pos + i) % g->frames] = x[2 * i];
  S9U_AMP_BAR();   /* the frames before the mark */
  __atomic_store_n(g->written, pos + frames, __ATOMIC_RELEASE);
}
/* mic2i: frames zeros into the ring at pos, then in_written (the 200 ms power-up head of a session: the HAL's timeline goes on) */
static inline void s9u_mic_put0(S9uMicRing *g, uint32_t frames, uint64_t pos) {
  for (uint32_t i = 0; i < frames; ++i) g->ring[(pos + i) % g->frames] = 0;
  S9U_AMP_BAR();   /* the zeros before the mark */
  __atomic_store_n(g->written, pos + frames, __ATOMIC_RELEASE);
}
/* ring frames [from, to) zeroed (a skipped stretch: never last lap's frames under the mark) */
static inline void s9u_mic_gap(S9uMicRing *g, uint64_t from, uint64_t to) {
  if (to <= from) return;
  if (to - from >= g->frames) {s9u_mic_zero((uint8_t *)g->ring, g->frames * 2u); return;}
  for (uint64_t t = from; t < to; ++t) g->ring[t % g->frames] = 0;
}
/* mic2h: frames [at, at + frames) of the session into its block record (blocks past S9U_MIC_BLK_N are not kept; fr counts them all) */
static inline void s9u_mic_blk(S9uMicBlkS *bs, const int16_t *x, uint32_t frames, uint64_t at) {
  for (uint32_t i = 0; i < frames; ++i) {
    const uint64_t t = at + i, k = t / S9U_MIC_BLK_FR, j = t % S9U_MIC_BLK_FR;
    if (k >= S9U_MIC_BLK_N) break;
    S9uMicBlk *b = &bs->b[k];
    const int32_t a = x[2 * i];
    const uint32_t ua = (uint32_t)(a < 0 ? -a : a);
    if (j < S9U_MIC_BLK_RAW / 2) {b->raw[2 * j] = a; b->raw[2 * j + 1] = x[2 * i + 1];}
    b->n++; b->sum += a; b->sq += (uint64_t)((int64_t)a * a);
    if (a) b->nz++;
    if (ua > b->pk) b->pk = ua;
    if (k + 1 > bs->nb) bs->nb = (uint32_t)(k + 1);
  }
  bs->fr += frames;
}
/* mic2h: a new session's record (the oldest of the S9U_MIC_BLK_SES replaced) */
static inline S9uMicBlkS *s9u_mic_blk_begin(S9uMicSv *sv, uint32_t now) {
  sv->sfr = 0;
  if (!sv->blk) return 0;
  S9uMicBlkS *bs = &sv->blk[(sv->sessions - 1u) % S9U_MIC_BLK_SES];
  s9u_mic_zero((uint8_t *)bs, (uint32_t)sizeof *bs);
  bs->ses = sv->sessions; bs->t0 = now;
  return bs;
}
/* READs until the HAL stops asking: each in-slot answer's ch0 to the ring, statistics to sv->ph, the slot zeroed and asked again */
static inline int s9u_mic_stream(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, uint32_t *tok, S9uMicSv *sv, S9uMicRing *g) {
  const uint32_t bytes = S9U_MIC_RD_BYTES, nq = S9U_MIC_NQ;
  S9uMicBlkS *const bs = s9u_mic_blk_begin(sv, o->now(o->ctx));   /* mic2h */
  for (uint32_t s = 0; s < nq; ++s) if (s9u_mic_rsend(o, r, b, cap, s)) return S9U_MIC_ST_SEND;
  if (s9u_mic_g(o, r, b, cap, tok, 13)) {r->gfail = 14u | (r->g[13] & 0xffu) << 8; return S9U_MIC_ST_GRAPH;}
  int have = 0;
  for (uint32_t k = 0; s9u_mic_pm.want(o->ctx); ++k) {
    S9uMicRd e;
    if (s9u_mic_rwait(o, &e, S9U_MIC_SV_WAIT_MS)) {sv->to++; return S9U_MIC_ST_READ;}
    S9U_AMP_BAR();   /* READ_DONE seen before the slot is read */
    r->rdone++;
    const unsigned s = k % nq;
    const uint64_t a = (uint64_t)e.w[1] | (uint64_t)e.w[2] << 32;
    if (e.st || a != o->shm_dsp + S9U_MIC_SHM + (uint64_t)s * bytes) sv->away++;
    else {
      uint32_t nb = e.w[4];
      if (nb > bytes) nb = bytes;
      nb &= ~3u;
      if (!nb) sv->zb++;
      else {
        const uint32_t fr = nb / 4u;
        const uint64_t now = s9u_mic_pm.clock(o->ctx), want = now > fr ? now - fr : 0;
        if (!have || sv->pos + S9U_MIC_SV_DRIFT < want || sv->pos > want + S9U_MIC_SV_DRIFT) {
          if (have) {sv->resync++; if (want > sv->pos) {sv->skipped += (uint32_t)(want - sv->pos); s9u_mic_gap(g, sv->pos, want);}}
          sv->pos = want; have = 1;
        }
        s9u_mic_acc(&sv->ph, (const int16_t *)(o->shm + S9U_MIC_SHM + s * bytes), fr, 0);
        if (bs) s9u_mic_blk(bs, (const int16_t *)(o->shm + S9U_MIC_SHM + s * bytes), fr, sv->sfr);   /* mic2h */
        const int hd = sv->sfr < S9U_MIC_SV_HEAD_FR;   /* mic2i: the head as zeros (micblk above keeps the raw numbers) */
        if (hd) {s9u_mic_put0(g, fr, sv->pos); sv->hd += fr;}
        if (!hd) s9u_mic_put(g, (const int16_t *)(o->shm + S9U_MIC_SHM + s * bytes), fr, sv->pos);
        sv->pos += fr; sv->frames += fr; sv->sfr += fr; sv->reads++;
      }
    }
    if (s9u_mic_rsend(o, r, b, cap, s)) return S9U_MIC_ST_SEND;   /* zeroes the slot first */
  }
  return 0;
}
/* one session: the ring (host-checked) first, nothing of the hardware before it; setup as level 2, the stream, the teardown (mic1e's), the
 * ring zeroed and in_written 0, the ring handed back. The HAL reads zeros (silence) from then on. */
static inline int s9u_mic_serve(const S9uMicOps *o, S9uMicRes *r, uint8_t *b, uint32_t cap, S9uMicSv *sv) {
  uint32_t tok = S9U_MIC_TOKEN0;
  S9uMicRing g = {0, 0, 0};
  sv->sessions++;
  s9u_mic_reset(o, r);
  if (!s9u_mic_pm.want || !s9u_mic_pm.clock || !s9u_mic_pm.ring || s9u_mic_pm.ring(o->ctx, 1, &g) || !g.ring || !g.frames || !g.written) {
    sv->ringfail++; r->st = S9U_MIC_ST_RING; sv->st = (uint32_t)S9U_MIC_ST_RING; return S9U_MIC_ST_RING;
  }
  int e = o->level == S9U_MIC_LV_CAP ? s9u_mic_setup(o, r, b, cap, &tok) : S9U_MIC_ST_LEVEL;
  if (!e) e = s9u_mic_stream(o, r, b, cap, &tok, sv, &g);
  s9u_mic_down(o, r, b, cap, &tok);
  s9u_mic_zero((uint8_t *)g.ring, g.frames * 2u);
  __atomic_store_n(g.written, 0, __ATOMIC_RELEASE);
  (void)s9u_mic_pm.ring(o->ctx, 0, &g);
  int st = e ? e : S9U_MIC_ST_SV_DONE;
  if (!e && (r->rbbad || r->pinrb || r->notallowed || r->nohold || r->slotnz)) st = S9U_MIC_ST_RB;
  r->t[3] = o->now(o->ctx);
  if (sv->blk && sv->blk[(sv->sessions - 1u) % S9U_MIC_BLK_SES].ses == sv->sessions) sv->blk[(sv->sessions - 1u) % S9U_MIC_BLK_SES].t1 = r->t[3];   /* mic2h */
  r->st = st; sv->st = (uint32_t)st; sv->ends++;
  return e;
}
#endif
