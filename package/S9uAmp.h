/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* audio7b (B4b101): level 8 (S9U_AMP_LV_RAMP, no boot arg: S9uRamp.h drives it) = level 7's power-up up to the enable, no hold, no
 * slot proof (S9uRamp.h proves each measured amp's slots itself, as level 5). No new register value: the ramp uses level 5's monitor
 * set (VDD_BATTMON then VMON on TX1, IMON on TX2, one amp transmitting) and level 6's asynchronous WRITEs (audio7b/NOTES.md 3). */
/* audio6b (B4b99): level 7 (S9U_AMP_LV_PLAY, no boot arg: the resident playback engine S9uPlay.h drives it) = level 6 up to the
 * enable with no hold, then pass 0's slot proof (left amp 0 IMON in slot 0, right amp 2 IMON in slot 1, each proven with VDD_BATTMON
 * and drained, then the IMON floor) and it returns with the amplifiers enabled and the graphs running. s9u_amp_run is split into
 * s9u_amp_start (validation, power, the body) and s9u_amp_stop (the teardown, as before); s9u_amp_run = start + stop, byte for byte
 * the same sequence for levels 2..6 (audio6b/test: audio5b's amptest, 118 cases, against this file). The tone's pass prefix is
 * s9u_tone_slots, shared by level 6 and level 7. Level 7 reads every amp's GLOBAL_EN back after the teardown's all-off (r->geoff). */
/* audio5b (B4b97): level 6 (S9U_AMP_LV_TONE, boot arg s9amp=6) = level 5 up to the hold and the READ probe, then the first sound:
 * a 1 kHz sine at -40 dBFS (peak 328, static_assert), 0.5 s segments with 10 ms raised-cosine fades, sequence silence / left (RX1,
 * amps 0 and 1) / silence / right (RX2, amps 2 and 3) / silence, played twice. Two amps transmit at once in the two I2S slots (Ubuntu's
 * FRAME_CONTROL1 0x03020100: TX1 slot 0, TX2 slot 1; ASP_CONTROL3 3: DOUT hi-Z in the other slot): pass p has left amp p on slot 0
 * (ASPTX1 = IMON, TX1 only) and right amp 2 + p on slot 1 (ASPTX2 = IMON, TX2 only). Each slot is first proven with that amp's
 * VDD_BATTMON (a slot clash fails here, -63, before any tone) and drained as B4b96 after the switch to IMON; the IMON floor is read,
 * then the sequence plays: WRITEs from the table (6 slots of 25 ms in the playback half, at most 4 queued, sent without waiting; their
 * WRITE_DONE answers are counted by the mailbox) while READs capture both IMONs. Every playback buffer is filled from the table and
 * checked before its WRITE (each sample equal to the table and |x| <= 328, <= 48000 non-zero frames per sequence, <= 57600 = 1.2 s per
 * amp in the run: else -65 / -66, nothing sent, GLOBAL_EN 0). Every captured sample is bounded: 3277 until the channel's own tone
 * onset + 10 ms, then min(4 x that measured peak, 3277), never under 20 x the B4b96 IMON floor peak of the amp. WRITE answers missing for
 * 0.5 s, refused or still out at the end: -67. Statistics per segment core (100 ms cut at each end, shifted by the measured latency):
 * rms, peak, Goertzel at 500 Hz / 1 kHz / 2 kHz in the tone segments. Rows [s9u ampt] / [s9u amps] / [s9u ampg] v1. No microphone.
 * mac-gpu/audio5b/NOTES.md. */
/* audio5a3 (B4b96): level 5 as B4b95 with the VMON window's start drained. B4b95 (AMP5A2_NOT_OK, st -60, lim 6e2001 = amp 0,
 * channel 0, |x| 28192) proved the capture path (A0 READ works, data_size 576 taken, BATTMON 28343 on channel 0, spread 224) and then
 * tripped the limit in the first READ after TX1 went from VDD_BATTMON to VMON. 28192 lies inside that BATTMON block's own range
 * (mean 28343, max - min 224); a VMON with zero input is near 0. B4b95's READ count (rt 4, 2 short) places it: settle block = one
 * short READ (the frames pending after the idle hold) + one full one, count block = one full READ, then the first VMON READ, short,
 * tripped. A short READ returns what the endpoint holds when the READ arrives; the frames captured before the TX1 write took effect
 * were still pending, and the 20 ms wait did not remove them (no READ was queued to take them). So the residue is the pending frames
 * of one short READ, under 2400; the DSP does not keep more (after the 5 s hold without READs the settle block's first READ was
 * short and the count block was clean BATTMON, spread 224).
 * Now, after TX1 = VMON and the 20 ms wait, a drain reads and discards frames: at least S9U_AMP_DRAIN_MIN (4800 = 100 ms, twice the
 * bound) and at least S9U_AMP_DRAIN_MARGIN (2400) beyond the last frame whose channel 0 is BATTMON-like (|x - BATTMON mean| <=
 * 4 x its spread, clamped to 256..2048); more than S9U_AMP_DRAIN_MAX (9600 = 200 ms) or 256 READs without an end = -64, GLOBAL_EN 0
 * first. During the drain IMON (channel 1) is bounded at 3277 on every sample as always; a channel 0 sample above 3277 that is not
 * BATTMON-like is counted, and more than S9U_AMP_ODD_MAX (64) of them trip -60 at once. After the drain both channels are bounded at
 * 3277 on every sample, as in B4b95. A trip records where: window (1 / 2 BATTMON blocks, 3 drain, 4 / 5 VMON blocks), READ index in
 * it, frame index, the READ's data_size and frames f-2..f+1; per amp the drained frames, the measured residue depth (last BATTMON-like
 * frame + 1) and the residue / odd counts. BootLog adds [s9u ampd] v1. mac-gpu/audio5a3/NOTES.md. */
/* audio5a2 (B4b95): level 5 as B4b94 with the READ path measured and made tolerant. B4b94 (AMP5A_NOT_OK, st -59, r=10000) stopped at
 * its first READ and its record could not tell a refusal, a READ_DONE with a non-zero status and a short buffer apart. Its t_on
 * (5572557 us for a 5 s hold with five zero WRITEs of 100 ms each) leaves under 0.6 s for that READ, so the 1 s no-answer wait is
 * excluded: the DSP answered. B4b94 then refused a READ_DONE with a non-zero status, any buffer under 1920 bytes, and treated size 0
 * as a full buffer; Linux q6apm (graph_callback) and upstream AudioProbe take every READ_DONE whatever its status, q6apm-dai counts
 * whole periods, and SPF rd_sh_mem_ep_api.h says the endpoint with num_frames_per_buffer 0 fills whole frames as it can (upstream
 * i514: 956.6 bytes on average for 960). Now a READ_DONE with data counts whatever its status (the status is recorded; the data are
 * judged by the BATTMON proof and the limit as before), size 0 is no data, and every READ records how it ended (answer opcode and port,
 * status, wait, data_size, payload words 5 8 9, payload bytes: Linux's done struct has an offset word where SPF's header has
 * timestamp_lsw, so the offset is not used: the data start at the buffer, as Linux reads them). Right after the four subgraphs start and the first two
 * zero WRITEs, before the pad check and any amplifier enable (GLOBAL_EN 0 everywhere, no monitor on, every amp's DOUT hi-Z), up to four
 * READ attempts run in order, each up to 4 READs, until one READ returns READ_DONE with data_size > 0:
 *   A0 the B4b94 READ (upstream ar_read, no metadata buffer)
 *   A1 the same READ with a 2 KiB metadata buffer in the capture half (SPF: media format metadata is an endpoint control flag)
 *   A2 SET_CFG PARAM_ID_RD_SH_MEM_CFG 0x08001007 {num_frames_per_buffer 0, metadata_control_flags 0} on RD_SHMEM 0x6024, then A0
 *   A3 capture stream 0x4003 stop and start, then A0 at once (Linux q6apm-dai and upstream queue capture buffers right after start)
 * A failed attempt is recorded and the next one runs; none working = -59 and the same teardown. The monitor blocks use the working
 * attempt's READ and gather returned buffers (data from offset 0, data_size bytes, as Linux reads them) until 2400 frames, at most 64
 * READs per block, every buffer under the limit. Nothing else changes: zero WRITEs only, the same monitors, the same restore.
 * mac-gpu/audio5a2/NOTES.md. */
/* audio5a (B4b94): level 5 (S9U_AMP_LV_MON, boot arg s9amp=5) = level 3 (B4b93 AMP4D_HELD_OK) with the data path and the amplifiers'
 * own monitors, still in digital silence. New: the DSP maps a 64 KiB low buffer (glue: SMMU pass-through, upstream AudioProbe.cpp), a
 * playback stream subgraph (WR_SHMEM, PCM decoder, converter into the PRIMARY_MI2S sink) fed with all-zero buffers only (every byte of
 * the playback region is checked zero before each WRITE), a PRIMARY_MI2S TX device subgraph (I2S source, SD0 = pin 127) and a capture
 * stream (converter, encoder, RD_SHMEM). After the lock and a 5 s hold, one amplifier at a time (four amps share the one TX data line;
 * the others keep DOUT hi-Z, ASP_CONTROL3 3 = Ubuntu and DT asp-sdout-hiz-ctrl) turns on IMON / VMON / VDD_BATTMON (BLOCK_ENABLES bits
 * 13 / 12 / 8: mainline cs35l45.c DAPM supplies IMON_EN, VMON_EN, VDD_BATTMON_EN; all three are set in the chip's POR value 0x3323
 * B4b88 measured, Ubuntu's DAPM leaves them off: 0x23) and ASP TX1 / TX2 (mainline DAPM AIF_OUT bits); TX1 first carries VDD_BATTMON
 * (mux value 0x28, mainline cs35l45_asp_tx_val; Ubuntu's ASPTX4 value), a known non-zero DC that proves the capture path, then VMON
 * (0x18, Ubuntu); TX2 IMON (0x19, Ubuntu). TX width / word length 16 = mainline cs35l45_asp_hw_params for a 16-bit capture. Every
 * captured VMON / IMON sample is bounded: |x| > 3277 (-20 dBFS of the monitor) stops at once (GLOBAL_EN 0 first). mac-gpu/audio5a/NOTES.md.
 */
/* audio4d (B4b93): level 3 (S9U_AMP_LV_FULL = 3, boot arg s9amp=3) is the full sequence below, built on what B4b91 (DSP half: PRM 0x0,
 * graph open / cfg / close 0) and B4b92 (amplifier half: 332 writes read back, sweep 292/0, REFCLK 0x370, restored) proved. New this
 * round and recorded in S9uAmpRes: the failing graph step and its status or no answer (gfail), the pad level changes after prepare and
 * before start (pre[], recorded only), the PLL lock time (t_lock), a per-sample pass mask of the 30 s hold (okmask) and the EINT_1 bits
 * outside mainline's error set (e1clr, e1pre, e1st): faults are only the mainline error bits EINT_1 0xA0020180 and EINT_18 0x18000;
 * status bits such as 22 (MSM_GLOBAL_EN_ASSERT) and 23 (B4b92: 0x800000 at rest, Ubuntu 0xc04000 at rest) are recorded, never a stop.
 * mac-gpu/audio4d/NOTES.md.
 * audio4c (B4b92): level 3a (S9U_AMP_LV_CFG = 4, boot arg s9amp=4): steps 1..5 of the sequence below and nothing after: power-up as
 * B4b88, OTP / DEVID, mainline patch, the Ubuntu idle set, REFCLK_INPUT's five register steps to 0x370, DACPCM routing, each write
 * through the table and read back; then a sweep that reads every configured register again, a fault read per amp (EINT_1, EINT_18,
 * IRQ1_STS_3, GLOBAL_EN must be 0, REFCLK_INPUT) and the reverse power-down. No TLMM 126..129 write, no PRM, no graph, no ASP_EN, no
 * GLOBAL_EN write. The PLL lock (step 9, needs BCLK and GLOBAL_EN) is the step it stops before. mac-gpu/audio4c/NOTES.md.
 * audio4b (B4b91): B4b90 panicked in the kernel glue reading TLMM 128 through a 0x2b000-byte map (pins 0..42 only). Every TLMM pin this
 * file touches must now lie inside ops->tlmm_bytes (checked before the first access, st -55), the glue maps S9U_AMP_TLMM_BYTES, and
 * ops->level selects the stage: 2 = DSP only (TLMM reads, PRM request/release, graph open/config/close; no amplifier power, no I2C, no
 * TLMM write), 3 = the full B4b90 sequence. Any other level: nothing. mac-gpu/audio4b/NOTES.md.
 * audio4 (B4b90): S9U CS35L45 configuration, digital-silence power-on and restore under macOS, as plain C with callbacks so the whole
 * sequence runs in the host test (mac-gpu/audio4/test/amptest.c, mutants test/mut4.py). Facts and sources: mac-gpu/audio4/NOTES.md.
 * Order (every step fail-closed; any failure after power-up runs the same teardown from the step it reached, in reverse):
 *   1  pins 19/42/14 as B4b88 (S9uAudPw.h plan OFF only), I2C engine up, 42 low, 19 high, 20 ms, 42 high, 2 ms, pins 8/9 to I2C
 *   2  per amp OTP_BOOT_DONE, DEVID, no fault (B4b88's reads), clear the OTP flags as mainline cs35l45_initialize does
 *   3  mainline cs35l45_patch[] byte for byte, then every final patch value read back (the two test-key registers are not read)
 *   4  the Ubuntu idle register set (audio1/ana/cs35l45-ubuntu-regs.tsv, identical on all four amps), each write read back; REFCLK_INPUT
 *      by mainline cs35l45_set_pll's bit steps from the POR value to Ubuntu's 0x370 (PLL ref = BCLK 1.536 MHz)
 *   5  DACPCM1_INPUT per amp: left pair (0x30 Rear Left, 0x31 Front Left) ASP_RX1, right pair (0x32 Rear Right, 0x33 Front Right) ASP_RX2:
 *      the retained right-channel quirk of the Ubuntu port (ref/linux/audio-startup.md, ref/pogo/development-notes.md)
 *   6  TLMM 126..129 to i2s0 (function 1, 2 mA, no pull; 126/129 output high as the Ubuntu DT says), only from idle GPIO inputs
 *   7  PRM: hardware-core vote LPASS macro (PRM's own command; Linux holds this vote on the tablet), held until the teardown
 *   8  the PRIMARY_MI2S device subgraph only (topology: SG 0x4006, I2S sink 0x0700100A IID 0x6061, intf 0 SD line 2, 48 kHz 16-bit 2 ch):
 *      open, set config, prepare, start. No shared memory, no stream graph, no write command exists in this file: the DSP has no
 *      sample source, so the I2S data line can only carry the endpoint's own fill (inferred: zero).
 *   9  ASP_EN, ASP_RX1/RX2 enable (mainline DAPM bits), sticky IRQ flags cleared (write back as read), GLOBAL_EN = 1, then within 20 ms
 *      every amp must read GLOBAL_EN 1, PLL locked (IRQ1_STS_3 bit 1) and not unlocked (bit 4), no error flag; else GLOBAL_EN = 0 at once
 *  10  hold: every second, every amp: GLOBAL_EN still 1, PLL still locked, no error flag, no PLL-unlock event; any miss stops the hold
 *  11  GLOBAL_EN = 0 (3 ms after the decision, mainline PRE_GLOBAL_DIS), ASP enables back to the idle values, graph stop and close,
 *      TLMM 126..129 back as found, pins 8/9 / engine / vote back, 42 low, 1 ms, 42 as found, 19 low, 1 ms, 19 as found. */
#ifndef S9U_AMP_H
#define S9U_AMP_H
#include <stdint.h>
#include "S9uAudPw.h"
#include "ShengGpr.h"
#include "ShengAudioReach.h"

enum {
  S9U_AMP_HOLD_S = 30, S9U_AMP_LOCK_POLLS = 20, S9U_AMP_POST_EN_US = 5000, S9U_AMP_PRE_DIS_US = 3000,
  S9U_AMP_SG = 0x4006, S9U_AMP_IID = 0x6061, S9U_AMP_INTF = 0, S9U_AMP_SD_LINE = 2, S9U_AMP_RATE = 48000, S9U_AMP_BITS = 16, S9U_AMP_CH = 2,
  S9U_AMP_PIN_MAX = 129, S9U_AMP_TLMM_BYTES = (S9U_AMP_PIN_MAX + 1) * 0x1000, S9U_AMP_LV_DSP = 2, S9U_AMP_LV_FULL = 3, S9U_AMP_LV_CFG = 4,
  S9U_AMP_PORT = 0x2001,             /* our GPR port (audio3 and upstream use it; the DSP answered there in B4b89); the question is over by then */
  S9U_AMP_NPIN = 4,
  /* audio5a */
  S9U_AMP_LV_MON = 5, S9U_AMP_HOLD_MON_S = 5, S9U_AMP_SG_PLAY = 0x4001, S9U_AMP_SG_TX = 0x400a, S9U_AMP_SG_CAP = 0x4003,
  S9U_AMP_IID_TX = 0x60a0, S9U_AMP_SD_LINE_TX = 1,   /* I2S_SD0 = data0 = TLMM 127 (DT tdm0_din i2s0_data0) */
  S9U_AMP_SHM_PLAY = 0, S9U_AMP_PLAY_BYTES = 19200, S9U_AMP_SHM_CAP = 32768, S9U_AMP_CAP_SKIP = 3840, S9U_AMP_CAP_BYTES = 9600,
  S9U_AMP_SHM_BYTES = 65536, S9U_AMP_MON_LIMIT = 3277, S9U_AMP_BM_MIN = 64,
  /* audio5a2 */
  S9U_AMP_RA_N = 4, S9U_AMP_SHM_MD = 61568, S9U_AMP_MD_BYTES = 2048, S9U_AMP_BLK_FRAMES = 2400, S9U_AMP_RD_MAX = 64,
  S9U_AMP_IID_CAP_SHMEM = 0x6024, S9U_AMP_PID_RD_CFG = 0x08001007,
  /* audio5a3 */
  S9U_AMP_DRAIN_MIN = 4800, S9U_AMP_DRAIN_MARGIN = 2400, S9U_AMP_DRAIN_MAX = 9600, S9U_AMP_DRAIN_RD = 256,
  S9U_AMP_RES_K = 4, S9U_AMP_RES_MIN = 256, S9U_AMP_RES_MAX = 2048, S9U_AMP_ODD_MAX = 64,
  /* audio5b */
  S9U_AMP_LV_TONE = 6,
  S9U_AMP_LV_PLAY = 7,               /* audio6b: resident playback (S9uPlay.h), never a boot arg */
  S9U_AMP_LV_RAMP = 8,               /* audio7b: the level ramp (S9uRamp.h), never a boot arg */
  /* audio5b: the tone. 1 kHz = 48 points per period at 48 kHz; -40 dBFS = 32768 x 10^(-40/20) = 327.7 -> peak 328; 0.5 s segments with
   * 10 ms raised-cosine fades; sequence silence, left (RX1 = I2S slot 0 = amps 0 / 1), silence, right (RX2 = slot 1 = amps 2 / 3), silence.
   * One enum with the S9U_AMP_ names: C++20 rejects arithmetic between two anonymous enums (-Wdeprecated-anon-enum-enum-conversion). */
  S9U_TONE_PER = 48, S9U_TONE_FADE = 480, S9U_TONE_SEG = 24000, S9U_TONE_NSEG = 5, S9U_TONE_PEAK = 328,
  S9U_TONE_FRAMES = S9U_TONE_SEG * S9U_TONE_NSEG,
  S9U_TONE_NZ_MAX = 48000,          /* non-zero frames per sequence: 2 x 0.5 s x 48000 */
  S9U_TONE_AMP_MAX = 57600,         /* non-zero frames sent to any one amplifier in the whole run: 1.2 s */
  S9U_TONE_WR_FRAMES = 1200, S9U_TONE_SLOTS = 6, S9U_TONE_INFLIGHT = 4,   /* 25 ms per WRITE, up to 100 ms queued (upstream kInFlight 4) */
  S9U_TONE_GUARD = 4800,            /* 100 ms cut from each end of a segment for the statistics (latency, fades) */
  S9U_TONE_TAIL = 9600, S9U_TONE_LAT_MAX = 9600, S9U_TONE_EST = 480, S9U_TONE_RD_MAX = 1024, S9U_TONE_PASSES = 2,
  S9U_TONE_LIM_K = 4, S9U_TONE_FLOOR_K = 20, S9U_TONE_ONSET_MIN = 64, S9U_TONE_STALL_US = 500000, S9U_TONE_END_RD = 16, S9U_TONE_CHK_US = 1000000,
  S9U_TONE_TOKEN0 = 0x100000        /* asynchronous WRITEs: their answers are counted by the mailbox, never armed */
};
#ifdef __cplusplus
#define S9U_SA static_assert
#else
#define S9U_SA _Static_assert
#endif
S9U_SA(S9U_TONE_PEAK == 328, "-40 dBFS of 16-bit full scale is 327.7: peak 328");
S9U_SA(S9U_TONE_SEG == 24000 && S9U_AMP_RATE == 48000, "0.5 s per segment at 48 kHz");
S9U_SA(S9U_AMP_RATE / S9U_TONE_PER == 1000, "1 kHz");
S9U_SA(S9U_TONE_FADE * 100 == S9U_AMP_RATE, "10 ms fades");
S9U_SA(S9U_TONE_SLOTS * S9U_TONE_WR_FRAMES * 4 <= S9U_AMP_SHM_CAP, "the WRITE slots stay in the playback half");
S9U_SA(S9U_TONE_INFLIGHT < S9U_TONE_SLOTS, "a slot is reused only after its WRITE is done");
S9U_SA(S9U_TONE_PASSES * 2 * (S9U_TONE_SEG / 2) <= S9U_TONE_AMP_MAX, "two passes stay under 1.2 s per amplifier");
static const int16_t s9u_tone_sin[S9U_TONE_PER] = {
  0, 43, 85, 126, 164, 200, 232, 260, 284, 303, 317, 325, 328, 325, 317, 303,
  284, 260, 232, 200, 164, 126, 85, 43, 0, -43, -85, -126, -164, -200, -232, -260,
  -284, -303, -317, -325, -328, -325, -317, -303, -284, -260, -232, -200, -164, -126, -85, -43};
static const uint16_t s9u_tone_fade[S9U_TONE_FADE] = {
  0, 0, 1, 3, 6, 9, 13, 17, 22, 28, 35, 42, 51, 59, 69, 79, 90, 101, 114, 127,
  140, 155, 170, 185, 202, 219, 237, 255, 274, 294, 315, 336, 358, 381, 404, 428, 453, 478, 504, 531,
  558, 586, 615, 645, 675, 705, 737, 769, 802, 835, 869, 904, 940, 976, 1013, 1050, 1088, 1127, 1166, 1206,
  1247, 1289, 1331, 1373, 1416, 1460, 1505, 1550, 1596, 1643, 1690, 1737, 1786, 1835, 1884, 1935, 1985, 2037, 2089, 2142,
  2195, 2249, 2303, 2359, 2414, 2471, 2528, 2585, 2643, 2702, 2761, 2821, 2882, 2943, 3004, 3066, 3129, 3192, 3256, 3321,
  3386, 3451, 3517, 3584, 3651, 3719, 3787, 3856, 3926, 3995, 4066, 4137, 4208, 4280, 4353, 4426, 4499, 4574, 4648, 4723,
  4799, 4875, 4951, 5028, 5106, 5184, 5263, 5342, 5421, 5501, 5581, 5662, 5743, 5825, 5907, 5990, 6073, 6157, 6241, 6325,
  6410, 6495, 6581, 6667, 6754, 6841, 6928, 7016, 7104, 7193, 7282, 7371, 7461, 7551, 7641, 7732, 7823, 7915, 8007, 8099,
  8192, 8285, 8378, 8472, 8566, 8661, 8755, 8850, 8946, 9042, 9138, 9234, 9331, 9427, 9525, 9622, 9720, 9818, 9917, 10015,
  10114, 10213, 10313, 10413, 10512, 10613, 10713, 10814, 10915, 11016, 11118, 11219, 11321, 11423, 11525, 11628, 11731, 11834, 11937, 12040,
  12144, 12247, 12351, 12455, 12559, 12664, 12768, 12873, 12978, 13083, 13188, 13293, 13398, 13504, 13609, 13715, 13821, 13927, 14033, 14139,
  14245, 14352, 14458, 14565, 14671, 14778, 14885, 14992, 15099, 15205, 15312, 15419, 15527, 15634, 15741, 15848, 15955, 16062, 16170, 16277,
  16384, 16491, 16598, 16706, 16813, 16920, 17027, 17134, 17241, 17349, 17456, 17563, 17669, 17776, 17883, 17990, 18097, 18203, 18310, 18416,
  18523, 18629, 18735, 18841, 18947, 19053, 19159, 19264, 19370, 19475, 19580, 19685, 19790, 19895, 20000, 20104, 20209, 20313, 20417, 20521,
  20624, 20728, 20831, 20934, 21037, 21140, 21243, 21345, 21447, 21549, 21650, 21752, 21853, 21954, 22055, 22155, 22256, 22355, 22455, 22555,
  22654, 22753, 22851, 22950, 23048, 23146, 23243, 23341, 23437, 23534, 23630, 23726, 23822, 23918, 24013, 24107, 24202, 24296, 24390, 24483,
  24576, 24669, 24761, 24853, 24945, 25036, 25127, 25217, 25307, 25397, 25486, 25575, 25664, 25752, 25840, 25927, 26014, 26101, 26187, 26273,
  26358, 26443, 26527, 26611, 26695, 26778, 26861, 26943, 27025, 27106, 27187, 27267, 27347, 27426, 27505, 27584, 27662, 27740, 27817, 27893,
  27969, 28045, 28120, 28194, 28269, 28342, 28415, 28488, 28560, 28631, 28702, 28773, 28842, 28912, 28981, 29049, 29117, 29184, 29251, 29317,
  29382, 29447, 29512, 29576, 29639, 29702, 29764, 29825, 29886, 29947, 30007, 30066, 30125, 30183, 30240, 30297, 30354, 30409, 30465, 30519,
  30573, 30626, 30679, 30731, 30783, 30833, 30884, 30933, 30982, 31031, 31078, 31125, 31172, 31218, 31263, 31308, 31352, 31395, 31437, 31479,
  31521, 31562, 31602, 31641, 31680, 31718, 31755, 31792, 31828, 31864, 31899, 31933, 31966, 31999, 32031, 32063, 32093, 32123, 32153, 32182,
  32210, 32237, 32264, 32290, 32315, 32340, 32364, 32387, 32410, 32432, 32453, 32474, 32494, 32513, 32531, 32549, 32566, 32583, 32598, 32613,
  32628, 32641, 32654, 32667, 32678, 32689, 32699, 32709, 32717, 32726, 32733, 32740, 32746, 32751, 32755, 32759, 32762, 32765, 32767, 32768};
/* B4b96 (AMP5A3_MON_OK) silence floor per amp, IMON rms and peak (ampw row) */
static const uint32_t s9u_tone_b96_ir[4] = {13, 6, 2, 9}, s9u_tone_b96_ip[4] = {22, 14, 10, 18};
/* Stage codes: positive progress, negative = the step that refused. */
enum {
  S9U_AMP_ST_POWER = 1, S9U_AMP_ST_PATCHED = 2, S9U_AMP_ST_CONFIGURED = 3, S9U_AMP_ST_PINS_I2S = 4, S9U_AMP_ST_PRM = 5,
  S9U_AMP_ST_GRAPH = 6, S9U_AMP_ST_STARTED = 7, S9U_AMP_ST_ENABLED = 8, S9U_AMP_ST_DONE = 9, S9U_AMP_ST_DSP_DONE = 10, S9U_AMP_ST_CFG_DONE = 11,
  S9U_AMP_ST_PLAN = -40,            /* 19/42 not both idle inputs reading low (someone else powers the amps): nothing done */
  S9U_AMP_ST_I2S_PINS = -41,        /* 126..129 not idle GPIO inputs nor already i2s0: not ours to take */
  S9U_AMP_ST_WRITE = -42,           /* an I2C write failed */
  S9U_AMP_ST_READBACK = -43,        /* a value read back differs from the one written */
  S9U_AMP_ST_NOT_ALLOWED = -44,     /* a write outside the allowed table (never expected; the guard of the guard) */
  S9U_AMP_ST_GRAPH_FAIL = -46,      /* a graph command was not answered with status 0 */
  S9U_AMP_ST_NO_ENABLE = -47,       /* GLOBAL_EN did not read 1 on every amp */
  S9U_AMP_ST_NO_CLOCK = -48,        /* PLL not locked within 20 ms of GLOBAL_EN */
  S9U_AMP_ST_FAULT = -49,           /* an error flag after GLOBAL_EN (or before it) */
  S9U_AMP_ST_LOST = -50,            /* during the hold: GLOBAL_EN dropped, PLL unlocked or an unlock event */
  S9U_AMP_ST_RESTORE = -51,         /* after teardown a pin did not read back as found */
  S9U_AMP_ST_NO_DSP = -52,          /* the kernel glue: the APM did not report ready, the step never started */
  S9U_AMP_ST_DATA = -53,            /* a data pad toggled after the graph start: not digital silence, no amplifier enable */
  S9U_AMP_ST_NO_PADS = -54,         /* BCLK or WS did not toggle on the pads: the data check proves nothing, no amplifier enable */
  S9U_AMP_ST_WINDOW = -55,          /* a pin this file touches lies outside the caller's TLMM map: nothing read, nothing done */
  S9U_AMP_ST_LEVEL = -56,           /* level not 2, 3 or 4: nothing done */
  S9U_AMP_ST_CFG_STATE = -57,       /* level 3a: after configuration a register of the sweep or the state read differs (GLOBAL_EN not 0, REFCLK) */
  S9U_AMP_ST_MAP = -58,             /* level 5: the DSP did not map the buffer (no answer, status or handle 0) */
  S9U_AMP_ST_SHM = -59,             /* level 5: a WRITE refused or unanswered; no READ attempt worked; a monitor READ failed or 64 READs gave
                                     * under 2400 frames (audio5a2: the record says which: ra rk rst rx) */
  S9U_AMP_ST_MON_LIMIT = -60,       /* level 5: a VMON / IMON sample above S9U_AMP_MON_LIMIT: GLOBAL_EN 0 at once */
  S9U_AMP_ST_NOT_ZERO = -61,        /* level 5: the playback region held a non-zero byte before a WRITE: nothing sent */
  S9U_AMP_ST_NO_SHM = -62,          /* level 5, glue: no SMMU pass-through or no low buffer: nothing done */
  S9U_AMP_ST_MON_MAP = -63,         /* level 5: VDD_BATTMON not found on exactly one capture channel (or on another one than amp 0's) */
  S9U_AMP_ST_DRAIN = -64,           /* level 5 (audio5a3): the drain after TX1 = VMON did not end within 9600 frames or 256 READs */
  S9U_AMP_ST_PLAY_GUARD = -65,      /* level 6: a playback buffer not equal to the tone table, a sample above 328 or more than 48000 non-zero
                                     * frames in a sequence: that WRITE is not sent */
  S9U_AMP_ST_TONE_TIME = -66,       /* level 6: an amplifier would get more than 1.2 s of non-zero samples: that WRITE is not sent */
  S9U_AMP_ST_PLAY_STALL = -67,      /* level 6: a WRITE not queued, answered with a status, no WRITE done for 0.5 s, or still out at the end */
  S9U_AMP_ST_TORN = -69,            /* audio7d, level 8 only, r->trn_on set (S9uRamp.h slot windows) and r->trn_left > 0: a torn READ
                                     * (s9u_amp_torn); the READ is discarded, GLOBAL_EN stays, the fault bits are checked; never returned by the
                                     * block / drain loops (they drop that READ and read the next one) */
  S9U_AMP_TORN_TAIL = 4,            /* audio7d: a torn READ has at least 4 all-zero frames after the triggering frame */
  S9U_AMP_TORN_CR = 1,              /* audio7e: only READs 0 and 1 (r->cr) of a window that follows a monitor switch (r->cw 1 proof, 3 drain)
                                     * can be torn (B4b102 / B4b103: cw 1 cr 0) */
  S9U_AMP_TORN_TOT = 24,            /* audio7e: torn READs dropped per run at most (4 amps x 6 levels, one each); r->trn_v[] holds them */
  S9U_AMP_ST_GLITCH = -68           /* audio7c, level 8 only, r->gthr set (S9uRamp.h slot windows): one monitor sample exactly -32768 whose
                                     * same-channel neighbours (previous and next frame, same READ) are both under r->gthr: not a trip, GLOBAL_EN
                                     * stays (no tone is queued in a slot window); the ramp redoes that amp's slot once, a second one locks */
};
/* Registers (mainline cs35l45.h). */
enum {
  S9U_AMP_R_GLOBAL_EN = 0x2014, S9U_AMP_R_BLOCK_EN2 = 0x201c, S9U_AMP_R_REFCLK = 0x2c04, S9U_AMP_R_ASP_EN1 = 0x4800,
  S9U_AMP_R_DACPCM1 = 0x4c00, S9U_AMP_R_EINT1 = 0xe010, S9U_AMP_R_EINT3 = 0xe018, S9U_AMP_R_EINT4 = 0xe01c, S9U_AMP_R_EINT18 = 0xe054,
  S9U_AMP_R_STS3 = 0xe098, S9U_AMP_R_ASPTX2 = 0x4c24
};
#define S9U_AMP_SRC_IMON 0x19u          /* mainline CS35L45_PCM_SRC_IMON (Ubuntu ASPTX2_INPUT) */
#define S9U_AMP_TX1_EN 0x1u             /* ASP_ENABLES1 ASP_TX1_EN (mainline DAPM AIF_OUT ASP_TX1) */
#define S9U_AMP_TX2_EN 0x2u             /* ASP_TX2_EN (AIF_OUT ASP_TX2) */
#define S9U_AMP_DATA(o) ((o)->level == S9U_AMP_LV_MON || (o)->level == S9U_AMP_LV_TONE || (o)->level == S9U_AMP_LV_PLAY || (o)->level == S9U_AMP_LV_RAMP)
#define S9U_AMP_ASYNC(o) ((o)->level == S9U_AMP_LV_TONE || (o)->level == S9U_AMP_LV_PLAY || (o)->level == S9U_AMP_LV_RAMP)   /* audio6b: WRITEs through ops->send */
#define S9U_AMP_PLL_LOCK 0x2u           /* IRQ1_EINT_3 / STS_3 bit 1 PLL_LOCK_FLAG */
#define S9U_AMP_PLL_UNLOCK 0x10u        /* bit 4 PLL_UNLOCK_FLAG(_RISE) */
#define S9U_AMP_ASP_EN 0x08000000u      /* BLOCK_ENABLES2 bit 27 ASP_EN (mainline DAPM supply) */
#define S9U_AMP_BLOCK_EN2_IDLE 0x10u    /* Ubuntu idle */
#define S9U_AMP_RX1_EN 0x10000u         /* ASP_ENABLES1 bit 16 */
#define S9U_AMP_RX2_EN 0x20000u         /* bit 17 */
#define S9U_AMP_SRC_RX1 0x8u            /* CS35L45_PCM_SRC_ASP_RX1 */
#define S9U_AMP_SRC_RX2 0x9u
/* audio5a: the monitor path (mainline cs35l45.h / cs35l45.c, see the head of this file) */
#define S9U_AMP_R_BLOCK_EN 0x2018u
#define S9U_AMP_BE_IDLE 0x23u           /* Ubuntu */
#define S9U_AMP_BE_MON 0x3123u          /* + IMON_EN 13, VMON_EN 12, VDD_BATTMON_EN 8 (mainline DAPM; set in the POR value 0x3323) */
#define S9U_AMP_R_ASPTX1 0x4c20u
#define S9U_AMP_SRC_VMON 0x18u          /* Ubuntu ASPTX1_INPUT */
#define S9U_AMP_SRC_BATTMON 0x28u       /* mainline CS35L45_PCM_SRC_VDD_BATTMON (Ubuntu ASPTX4_INPUT) */
#define S9U_AMP_R_ASP_CTL2 0x4808u
#define S9U_AMP_ASP_CTL2_TX16 0x10100200u   /* Ubuntu 0x10180200 with WIDTH_TX 16 (mainline asp_hw_params, capture, 16 bit) */
#define S9U_AMP_R_ASP_DATA1 0x4830u
#define S9U_AMP_ASP_WL16 0x10u          /* ASP_DATA_CONTROL1 ASP_WL 16 (Ubuntu 0x18) */
#define S9U_AMP_TX_EN 0x3u              /* ASP_ENABLES1 ASP_TX1_EN | ASP_TX2_EN */
#define S9U_AMP_MOD_I2S_SOURCE 0x0700100Bu   /* mainline audioreach.h MODULE_ID_I2S_SOURCE */
#define S9U_AMP_ASP_CTL2_UB 0x10180200u
#define S9U_AMP_ASP_WL_UB 0x18u

typedef struct {uint32_t reg, value;} S9uAmpReg;
/* mainline cs35l45-tables.c cs35l45_patch[], in order. 0x40/0x44 are the test-key unlock registers. */
static const S9uAmpReg s9u_amp_patch[19] = {
  {0x0040, 0x00000055}, {0x0040, 0x000000AA}, {0x0044, 0x00000055}, {0x0044, 0x000000AA}, {0x6480, 0x0830500A}, {0x7C60, 0x1000850B},
  {0x382C, 0x007000D0}, {0x6404, 0x0001B636}, {0x2C08, 0x00000009}, {0x6850, 0x0A30FFC4}, {0x3820, 0x00040100}, {0x3824, 0x00000000},
  {0x7CFC, 0x62870004}, {0x7C60, 0x1001850B}, {0x0040, 0x00000000}, {0x0044, 0x00000000}, {0x3808, 0xF0000003}, {0x380C, 0x08710220},
  {0x2034, 0x00200000}};
/* The Ubuntu idle set (cs35l45-ubuntu-regs.tsv, all four amps equal), minus identity/status registers, GLOBAL_ENABLES (the switch),
 * ASP_ENABLES1 (stream time), REFCLK_INPUT (set by the PLL steps), DACPCM1_INPUT (per amp, step 5) and the IRQ flag registers. */
static const S9uAmpReg s9u_amp_ubuntu[57] = {
  {0x2018, 0x00000023}, {0x201c, 0x00000010}, {0x2034, 0x00200000}, {0x2430, 0x00200007}, {0x2434, 0x00200005}, {0x2438, 0x00000005},
  {0x2900, 0x00000000}, {0x2904, 0x00000008}, {0x2908, 0x00000030}, {0x2c0c, 0x00000003}, {0x4804, 0x00000028}, {0x4808, 0x10180200},
  {0x480c, 0x00000003}, {0x4810, 0x03020100}, {0x4814, 0x00000004}, {0x4820, 0x00000100}, {0x4830, 0x00000018}, {0x4840, 0x00000010},
  {0x4c20, 0x00000018}, {0x4c24, 0x00000019}, {0x4c28, 0x00000020}, {0x4c2c, 0x00000028}, {0x4c30, 0x00000048}, {0x4c40, 0x00000008},
  {0x4c44, 0x00000009}, {0x4c48, 0x00000018}, {0x4c4c, 0x00000019}, {0x4c50, 0x00000020}, {0x4c54, 0x00000028}, {0x4c58, 0x0000003a},
  {0x4c5c, 0x00000028}, {0x6400, 0x00440017}, {0x7000, 0x00100016}, {0x7004, 0x00000000}, {0x7800, 0x00002300}, {0xe000, 0x00000000},
  {0xe110, 0x1fedfe3f}, {0xe114, 0xffdfffef}, {0xe118, 0xfdff87ed}, {0xe11c, 0xf8ffffff}, {0xe120, 0x0ef80000}, {0xe124, 0x00000000},
  {0xe128, 0xffffff78}, {0xe12c, 0x00003fff}, {0xe130, 0x00000000}, {0xe134, 0x00000000}, {0xe138, 0x00000000}, {0xe13c, 0x00000000},
  {0xe140, 0x00000000}, {0xe144, 0x00000001}, {0xe148, 0x00000000}, {0xe14c, 0x00000000}, {0xe150, 0x00000000}, {0xe154, 0x3fe450ff},
  {0xf008, 0x81000001}, {0xf00c, 0x81000001}, {0xf010, 0x81000001}};
/* mainline cs35l45_set_pll from the POR value 0x510 (B4b88 measured, = mainline default) to freq id 0x1B (1536000 Hz, Ubuntu 0x370):
 * set OPEN_LOOP (bit 11), freq field 10:5 = 0x1B, clear REFCLK_EN (bit 4), clear OPEN_LOOP, set REFCLK_EN. */
static const uint32_t s9u_amp_pll[5] = {0x00000D10, 0x00000B70, 0x00000B60, 0x00000360, 0x00000370};
#define S9U_AMP_REFCLK_POR 0x510u
static const unsigned s9u_amp_i2s_pins[S9U_AMP_NPIN] = {126, 127, 128, 129};
/* Ubuntu (debugfs gpio + the DT's tdm0 states): 126 sck and 129 ws out high func1 2 mA no pull, 127/128 data func1 2 mA no pull. */
static const uint32_t s9u_amp_i2s_cfg[S9U_AMP_NPIN] = {0x204, 0x004, 0x004, 0x204};

typedef struct {
  const S9uAudPwOps *pw;
  int (*write)(void *ctx, unsigned amp, uint32_t reg, uint32_t value);             /* 0 = acknowledged */
  /* Sends one GPR packet and waits for its answer (the basic result for result_opcode, or the PRM done answer); 0 = answered,
   * status gets the answer's status. */
  int (*command)(void *ctx, const uint8_t *packet, uint32_t length, uint32_t opcode, uint32_t *status);
  uint32_t hold_s;                                                                 /* S9U_AMP_HOLD_S in the kernel */
  uint32_t tlmm_bytes;                                                             /* bytes of TLMM the pw->rd/wr callbacks can reach */
  uint32_t level;                                                                  /* S9U_AMP_LV_DSP, S9U_AMP_LV_FULL or S9U_AMP_LV_CFG */
  /* audio5a, level 5: the low buffer (kernel view, the DSP's address = physical | stream index 1 << 32) and the answer mailbox the
   * command callback fills (handle of a map, size of a read) */
  uint8_t *shm; uint64_t shm_dsp; uint32_t shm_bytes; const struct S9uAmpBoxS *box;
  /* audio5b, level 6: queue one GPR packet without waiting (0 = queued); its answer reaches the mailbox's WRITE-done counters */
  int (*send)(void *ctx, const uint8_t *packet, uint32_t length);
} S9uAmpOps;
#define S9U_AMP_HAS_TLMM_BYTES 1

typedef struct {
  int32_t st, reached;
  S9uAudPwRes pw;                       /* B4b88's record of the power step (pins, OTP, DEVID) */
  uint32_t writes, wfail, mism, mreg, mval, notallowed;
  uint32_t i2s0[S9U_AMP_NPIN], i2s2[S9U_AMP_NPIN];   /* pin words as found, after restore */
  uint32_t prm, prmbad, voted, prmsent, graph;          /* PRM on | off << 8 (0xff none); graph nibbles open cfg prepare start stop close (f none) */
  uint32_t bck, ws, data;               /* level changes in 4096 reads after the graph start: 126 BCLK, 129 WS, 127 | 128 << 16 data */
  uint32_t en, lock, err1, err18, eint3, samples, held, t_en, t_on, fault, rs;
  uint32_t sts3[4], e1[4];
  uint32_t e18[4], refclk[4], ge, swreads, swmism;   /* level 3a: per amp EINT_18 and REFCLK_INPUT, GLOBAL_EN mask, sweep reads / mismatches */
  /* audio4d (B4b93, level 3): gfail = graph step that failed (1 open, 2 cfg, 3 prepare, 4 start) | its status << 8 (ff = no answer
   * within 1 s); pre[] = pad level changes in 1024 reads after prepare, before start (126, 129, 127 | 128 << 16; recorded only);
   * t_lock = us from the first GLOBAL_EN 1 write to all four PLL locked; okmask bit s = hold sample s + 1 passed on every amp
   * (GLOBAL_EN 1, locked, no unlock event, no error bit); e1clr = error bits cleared by the w1c before GLOBAL_EN, e1pre = EINT_1 status
   * bits after that clear, e1st = EINT_1 status bits seen after GLOBAL_EN (bit 22 MSM_GLOBAL_EN_ASSERT, bit 23 ...): recorded, not faults. */
  uint32_t gfail, pre[3], t_lock, okmask, e1clr, e1pre, e1st;
  /* audio5a (level 5): map handle, map status | unmap status << 8 (ff none), graph nibbles (open cfg prepare start stop close) of the
   * playback stream, TX device and capture stream, subgraph open / start commands sent (bits 0 RX device, 1 play, 2 TX device, 3 capture),
   * WRITEs done / refused, READs done / refused, the BATTMON channel (0 / 1, ff unknown), the limit trip (amp + 1 | channel << 4 | peak
   * << 8), amps whose monitors are on (0 after the windows); per amp the BATTMON mean and spread, VMON / IMON rms and peak. */
  uint32_t maph, mapst, g5[3], sgo, sgs, wrok, wrbad, rdok, rdbad, bch, lim, monon;
  int32_t bm[4], bn[4]; uint32_t bsp[4], vr[4], vp[4], ir[4], ip[4];
  /* audio5a2: READ attempts A0..A3: ra = the one that worked (f none) | tried mask << 4; per attempt kind (1 READ_DONE, 2 another
   * answer (basic result), 3 no answer but another opcode with our token, 4 no answer, 6 its setup command refused), status, wait us,
   * data_size, payload words 5 8 9, payload bytes. rop / rsp the last monitor READ's answer opcode and source port, wop / wsp / wus the
   * last WRITE's answer opcode, source port and wait; rtot / rshort monitor READs and short ones; rx the failing monitor READ (kind |
   * status << 8; 7 = 64 READs without 2400 frames). */
  uint32_t ra, rk[4], rst[4], rus[4], rn[4], rw5[4], rw8[4], rw9[4], rpb[4], rop, rsp, wop, wsp, wus, rtot, rshort, rx;
  uint32_t rc[4], rbs;   /* per attempt READs sent | READs with data << 8; monitor READs with a non-zero status | the last one << 8 */
  /* audio5a3: cw / cr / cf / cn the current window (1 BATTMON settle, 2 BATTMON count, 3 drain, 4 / 5 VMON blocks), READ index in it,
   * frames before this READ in it, this READ's data_size. A trip: tw = window | READ index << 8 | (amp + 1) << 24, tf = frame index in
   * the window, tn = data_size, ts[] = frames f-2..f+1 as (uint16) ch0 | ch1 << 16 (0x80008000 outside the buffer). Per amp: dd drained
   * frames, dl last BATTMON-like frame + 1 in the drain (the measured residue depth; 0 none), dr residue frames | odd frames << 16. */
  uint32_t cw, cr, cf, cn, tw, tf, tn, ts[4], dd[4], dl[4], dr[4];
  /* audio5b (level 6): tst passes done | pass started << 4 | step << 8 (1 slots proven, 2 drained, 3 playing, 4 done); tws / twd / twbad
   * asynchronous WRITEs sent / done / refused or answered with a status; tun queue-empty moments inside a sequence; tnza[] non-zero
   * frames sent to each amp in the run; tnzp of the current sequence. Per pass (tp[]): onset (capture frame - segment start + 1, 0 none)
   * of the tone on each channel (0 none), per channel the measured peak E (first 480 frames = 10 ms from its onset) and the limit in force after
   * it, BATTMON means of slot 0 / 1, the two drains (frames, residue depth), the IMON floor of each channel just before the sequence
   * (rms, peak), rms and peak of each segment's core per channel ([w][c] = 2w + c), Goertzel amplitudes x16 of the cores of segments 1
   * and 3 per channel at 500 Hz, 1 kHz, 2 kHz ([s][c][f] = 6s + 3c + f). */
  uint32_t tst, tws, twd, twbad, tun, tnza[4], tnzp;
  struct {uint32_t on[2], e[2], lim[2], lat; int32_t bm[2]; uint32_t dd[2], dl[2], fr[2], fp[2], rms[10], pk[10], g[12];} tp[2];
  uint32_t geoff;                       /* audio6b, level 7: amps whose GLOBAL_EN read 1 after the teardown's all-off (ff unread) */
  /* audio7c (B4b102): tx[] the tripped channel's samples at frames f-4..f+4 of a trip (65536 = outside the READ); gthr the glitch
   * threshold per channel (0 = no glitch rule: every level but 8, and level 8 outside its slot windows); gw / gf / gn / gx[] a glitch's window word,
   * frame, data_size and samples f-4..f+4, as for a trip. */
  int32_t tx[9];
  uint32_t gthr[2], gw, gf, gn;
  int32_t gx[9];
  /* audio7d (B4b103): ty[] the other channel's samples at f-4..f+4 of a trip, tfz the trip READ's first frame from which every later frame is
   * zero on both channels (n / 2 when the last frame is not); trn_on the torn rule armed (S9uRamp.h slot windows), trn_left torn READs still
   * allowed (S9uRamp.h: one per level), trn_n torn READs discarded, trn_w / trn_f / trn_sz / trn_fz / trn_x[] the latest one's window word,
   * frame, data_size, first zero frame (in the READ) and samples f-4..f+4 of the triggering channel; fn0 the data_size of the first READ
   * after fnset was cleared; rfr frames returned by all monitor READs, tcum rfr at the latest trip (its READ included). */
  int32_t ty[9];
  uint32_t tfz, trn_on, trn_left, trn_n, trn_w, trn_f, trn_sz, trn_fz;
  int32_t trn_x[9];
  uint32_t fn0, fnset, rfr, tcum;
  /* audio7e (B4b104): trn_k the level being measured (set by S9uRamp.h), trnm the amp / level pairs with a dropped READ (amp a bit
   * 8a + k), trn_v[] every dropped READ's trigger value in order (trn_n of them) */
  uint32_t trn_k, trnm;
  int32_t trn_v[S9U_AMP_TORN_TOT];
} S9uAmpRes;

/* ---- the allowed-write table: every write passes here first ---- */
static inline int s9u_amp_in(const S9uAmpReg *t, unsigned n, uint32_t reg, uint32_t value) {
  for (unsigned i = 0; i < n; ++i) if (t[i].reg == reg && t[i].value == value) return 1;
  return 0;
}
/* w1c: the value is one just read from the same register (sticky flag clear), checked by the caller. */
static inline int s9u_amp_allowed(unsigned amp, uint32_t reg, uint32_t value, int w1c) {
  if (w1c) return reg == S9U_AMP_R_EINT1 || reg == S9U_AMP_R_EINT3 || reg == S9U_AMP_R_EINT4 || reg == S9U_AMP_R_EINT18;
  if (s9u_amp_in(s9u_amp_patch, 19, reg, value) || s9u_amp_in(s9u_amp_ubuntu, 57, reg, value)) return 1;
  if (reg == S9U_AMP_R_REFCLK) {for (unsigned i = 0; i < 5; ++i) if (s9u_amp_pll[i] == value) return 1; return 0;}
  if (reg == S9U_AMP_R_DACPCM1) return value == (amp < 2 ? S9U_AMP_SRC_RX1 : S9U_AMP_SRC_RX2);
  if (reg == S9U_AMP_R_BLOCK_EN2) return value == (S9U_AMP_ASP_EN | S9U_AMP_BLOCK_EN2_IDLE);
  if (reg == S9U_AMP_R_ASP_EN1 && value == (amp < 2 ? S9U_AMP_RX1_EN | S9U_AMP_TX1_EN : S9U_AMP_RX2_EN | S9U_AMP_TX2_EN)) return 1;   /* audio5b */
  if (reg == S9U_AMP_R_ASP_EN1) return value == 0 || value == (amp < 2 ? S9U_AMP_RX1_EN : S9U_AMP_RX2_EN) ||
                                        value == ((amp < 2 ? S9U_AMP_RX1_EN : S9U_AMP_RX2_EN) | S9U_AMP_TX_EN);
  if (reg == S9U_AMP_R_BLOCK_EN && value == S9U_AMP_BE_MON) return 1;          /* audio5a: mainline DAPM monitor supplies */
  if (reg == S9U_AMP_R_ASPTX1 && value == S9U_AMP_SRC_BATTMON) return 1;
  if (reg == S9U_AMP_R_ASP_CTL2 && value == S9U_AMP_ASP_CTL2_TX16) return 1;  /* mainline asp_hw_params capture */
  if (reg == S9U_AMP_R_ASP_DATA1 && value == S9U_AMP_ASP_WL16) return 1;
  /* audio5b, level 6: per pass one left amp transmits IMON in slot 0 (ASPTX1 = IMON, TX1 only) and one right amp in slot 1 (ASPTX2 =
   * IMON, Ubuntu's value, TX2 only), Ubuntu's FRAME_CONTROL1 0x03020100 and ASP_CONTROL3 3 (DOUT hi-Z in unused slots); first both carry
   * VDD_BATTMON (mainline mux value) to prove the two slots. Mainline values only (cs35l45.h PCM_SRC_*, DAPM AIF_OUT bits). */
  if (reg == S9U_AMP_R_ASPTX1 && value == S9U_AMP_SRC_IMON) return 1;
  if (reg == S9U_AMP_R_ASPTX2 && value == S9U_AMP_SRC_BATTMON) return 1;
  if (reg == S9U_AMP_R_GLOBAL_EN) return value == 0 || value == 1;
  return 0;
}
static inline int s9u_amp_w(const S9uAmpOps *o, S9uAmpRes *r, unsigned amp, uint32_t reg, uint32_t value, int w1c) {
  if (!s9u_amp_allowed(amp, reg, value, w1c)) {r->notallowed++; return S9U_AMP_ST_NOT_ALLOWED;}
  r->writes++;
  if (o->write(o->pw->ctx, amp, reg, value)) {r->wfail++; return S9U_AMP_ST_WRITE;}
  return 0;
}
static inline int s9u_amp_rd(const S9uAmpOps *o, unsigned amp, uint32_t reg, uint32_t *v) {
  return o->pw->read(o->pw->ctx, amp, reg, v) ? S9U_AMP_ST_WRITE : 0;
}
/* write, read back, compare */
static inline int s9u_amp_wv(const S9uAmpOps *o, S9uAmpRes *r, unsigned amp, uint32_t reg, uint32_t value) {
  int e = s9u_amp_w(o, r, amp, reg, value, 0);
  uint32_t v = 0;
  if (!e) e = s9u_amp_rd(o, amp, reg, &v);
  if (!e && v != value) {r->mism++; r->mreg = amp << 24 | reg; r->mval = v; e = S9U_AMP_ST_READBACK;}
  return e;
}
/* GLOBAL_EN 0 on every amp, whatever failed before (each attempted even when an earlier one fails). */
static inline void s9u_amp_all_off(const S9uAmpOps *o, S9uAmpRes *r) {
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) (void)s9u_amp_w(o, r, a, S9U_AMP_R_GLOBAL_EN, 0, 0);
}

/* ---- GPR packets: the device subgraph (upstream ShengAudioReach graph_open / ar_config_speaker_device with the subgraph, module
 * instance and interface as parameters; the host test proves byte equality with upstream for upstream's own values) ---- */
typedef struct {uint8_t *p; uint32_t n, cap; int bad;} S9uAmpW;
static inline void s9u_amp_put8(S9uAmpW *w, uint32_t v) {if (w->n + 1 > w->cap) {w->bad = 1; return;} w->p[w->n++] = (uint8_t)v;}
static inline void s9u_amp_put16(S9uAmpW *w, uint32_t v) {s9u_amp_put8(w, v); s9u_amp_put8(w, v >> 8);}
static inline void s9u_amp_put32(S9uAmpW *w, uint32_t v) {s9u_amp_put16(w, v); s9u_amp_put16(w, v >> 16);}
static inline void s9u_amp_set32(S9uAmpW *w, uint32_t at, uint32_t v) {
  if (at + 4 <= w->n) {w->p[at] = (uint8_t)v; w->p[at + 1] = (uint8_t)(v >> 8); w->p[at + 2] = (uint8_t)(v >> 16); w->p[at + 3] = (uint8_t)(v >> 24);}
}
static inline void s9u_amp_begin(S9uAmpW *w, uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t opcode) {
  w->p = out; w->n = 0; w->cap = cap < GPR_MAX_PACKET ? cap : GPR_MAX_PACKET; w->bad = 0;
  s9u_amp_put32(w, 0); s9u_amp_put32(w, GPR_DOMAIN_ADSP | GPR_DOMAIN_APPS << 8); s9u_amp_put32(w, port); s9u_amp_put32(w, AR_APM_IID);
  s9u_amp_put32(w, token); s9u_amp_put32(w, opcode);
}
static inline uint32_t s9u_amp_finish(S9uAmpW *w) {
  if (w->bad) return 0;
  s9u_amp_set32(w, 0, (GPR_VERSION & 0xfu) | (GPR_HEADER_BYTES / 4) << 4 | w->n << 8);
  return w->n;
}
static inline uint32_t s9u_amp_pbegin(S9uAmpW *w, uint32_t iid, uint32_t id) {
  uint32_t at = w->n; s9u_amp_put32(w, iid); s9u_amp_put32(w, id); s9u_amp_put32(w, 0); s9u_amp_put32(w, 0); return at;
}
static inline void s9u_amp_pend(S9uAmpW *w, uint32_t at) {
  const uint32_t end = at + ((w->n - at + 7u) & ~7u);
  while (!w->bad && w->n < end) s9u_amp_put8(w, 0);
  s9u_amp_set32(w, at + 8, w->n - at - 16u);
}
/* One subgraph with one container (as upstream graph_open): modules m[] (module id, instance, inputs, outputs), links l[] (from, to). */
typedef struct {uint32_t mod, iid, in, out;} S9uAmpMod;
static inline uint32_t s9u_amp_open_g(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t sg, uint32_t dir, uint32_t scen,
                                      uint32_t pos, const S9uAmpMod *m, unsigned nm, const uint32_t (*l)[2], unsigned nl) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_GRAPH_OPEN);
  const uint32_t cmd = w.n;
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  uint32_t at = s9u_amp_pbegin(&w, AR_APM_IID, 0x08001001u);          /* sub-graph config: perf low latency, direction, scenario */
  s9u_amp_put32(&w, 1); s9u_amp_put32(&w, sg); s9u_amp_put32(&w, 3);
  s9u_amp_put32(&w, 0x0800100Eu); s9u_amp_put32(&w, 4); s9u_amp_put32(&w, 2);
  s9u_amp_put32(&w, 0x0800100Fu); s9u_amp_put32(&w, 4); s9u_amp_put32(&w, dir);
  s9u_amp_put32(&w, 0x08001010u); s9u_amp_put32(&w, 4); s9u_amp_put32(&w, scen);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, AR_APM_IID, 0x08001000u);                    /* container: GC, position, 8 KiB stack, ADSP */
  s9u_amp_put32(&w, 1); s9u_amp_put32(&w, sg); s9u_amp_put32(&w, 4);
  s9u_amp_put32(&w, 0x08001011u); s9u_amp_put32(&w, 8); s9u_amp_put32(&w, 1); s9u_amp_put32(&w, 0x0B001001u);
  s9u_amp_put32(&w, 0x08001012u); s9u_amp_put32(&w, 4); s9u_amp_put32(&w, pos);
  s9u_amp_put32(&w, 0x08001013u); s9u_amp_put32(&w, 4); s9u_amp_put32(&w, 8192);
  s9u_amp_put32(&w, 0x08001014u); s9u_amp_put32(&w, 4); s9u_amp_put32(&w, 2);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, AR_APM_IID, 0x08001002u);                    /* module list */
  s9u_amp_put32(&w, 1); s9u_amp_put32(&w, sg); s9u_amp_put32(&w, sg); s9u_amp_put32(&w, nm);
  for (unsigned i = 0; i < nm; ++i) {s9u_amp_put32(&w, m[i].mod); s9u_amp_put32(&w, m[i].iid);}
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, AR_APM_IID, 0x08001003u);                    /* module properties: ports */
  s9u_amp_put32(&w, nm);
  for (unsigned i = 0; i < nm; ++i) {
    s9u_amp_put32(&w, m[i].iid); s9u_amp_put32(&w, 1); s9u_amp_put32(&w, 0x08001015u); s9u_amp_put32(&w, 8);
    s9u_amp_put32(&w, m[i].in); s9u_amp_put32(&w, m[i].out);
  }
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, AR_APM_IID, 0x08001004u);                    /* connections: output port 1 to input port 2 */
  s9u_amp_put32(&w, nl);
  for (unsigned i = 0; i < nl; ++i) {s9u_amp_put32(&w, l[i][0]); s9u_amp_put32(&w, 1); s9u_amp_put32(&w, l[i][1]); s9u_amp_put32(&w, 2);}
  s9u_amp_pend(&w, at);
  s9u_amp_set32(&w, cmd + 12, w.n - cmd - 16u);
  return s9u_amp_finish(&w);
}
/* the device subgraph: the I2S sink alone (B4b91..B4b93) */
static inline uint32_t s9u_amp_open(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t sg, uint32_t iid) {
  const S9uAmpMod m[1] = {{AR_MOD_I2S_SINK, iid, 1, 0}};
  return s9u_amp_open_g(out, cap, port, token, sg, 1, 1, 1, m, 1, 0, 0);
}
/* audio5a: the playback stream (tablet tplg stream0 instances 0x6001..0x6003, upstream ar_open_playback_stream) into the sink iid */
static inline uint32_t s9u_amp_open_play(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t sink) {
  const S9uAmpMod m[3] = {{AR_MOD_WR_SHMEM, AR_IID_PLAY_SHMEM, 0, 1}, {AR_MOD_PCM_DEC, AR_IID_PLAY_DEC, 1, 1}, {AR_MOD_PCM_CNV, AR_IID_PLAY_CNV, 1, 1}};
  const uint32_t l[3][2] = {{AR_IID_PLAY_SHMEM, AR_IID_PLAY_DEC}, {AR_IID_PLAY_DEC, AR_IID_PLAY_CNV}, {AR_IID_PLAY_CNV, sink}};
  return s9u_amp_open_g(out, cap, port, token, S9U_AMP_SG_PLAY, 2, 1, 1, m, 3, l, 3);
}
/* audio5a: a TX device subgraph with one source module (I2S source here; upstream's microphone uses codec DMA) */
static inline uint32_t s9u_amp_open_src(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t sg, uint32_t mod, uint32_t iid) {
  const S9uAmpMod m[1] = {{mod, iid, 0, 1}};
  return s9u_amp_open_g(out, cap, port, token, sg, 1, 2, 4, m, 1, 0, 0);
}
/* audio5a: the capture stream (tablet tplg stream2 instances 0x6022..0x6024, upstream ar_open_capture_stream) from the source iid */
static inline uint32_t s9u_amp_open_cap(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t src) {
  const S9uAmpMod m[3] = {{AR_MOD_PCM_CNV, AR_IID_CAP_CNV, 1, 1}, {AR_MOD_PCM_ENC, AR_IID_CAP_ENC, 1, 1}, {AR_MOD_RD_SHMEM, AR_IID_CAP_SHMEM, 1, 0}};
  const uint32_t l[3][2] = {{src, AR_IID_CAP_CNV}, {AR_IID_CAP_CNV, AR_IID_CAP_ENC}, {AR_IID_CAP_ENC, AR_IID_CAP_SHMEM}};
  return s9u_amp_open_g(out, cap, port, token, S9U_AMP_SG_CAP, 1, 2, 4, m, 3, l, 3);
}
static inline uint32_t s9u_amp_config(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint32_t iid, uint32_t intf, uint32_t sd_line,
                                      uint32_t rate, uint32_t bits, uint32_t channels) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_SET_CFG);
  const uint32_t cmd = w.n;
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  uint32_t at = s9u_amp_pbegin(&w, iid, 0x08001019u);                  /* I2S interface: LPAIF, interface, SD line, WS internal */
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, intf); s9u_amp_put16(&w, sd_line); s9u_amp_put16(&w, 1);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, iid, 0x08001017u);                           /* hardware endpoint media format, fixed point */
  s9u_amp_put32(&w, rate); s9u_amp_put16(&w, bits); s9u_amp_put16(&w, channels); s9u_amp_put32(&w, 1);
  s9u_amp_pend(&w, at);
  at = s9u_amp_pbegin(&w, iid, 0x08001018u);                           /* frame size factor 1 */
  s9u_amp_put32(&w, 1);
  s9u_amp_pend(&w, at);
  s9u_amp_set32(&w, cmd + 12, w.n - cmd - 16u);
  return s9u_amp_finish(&w);
}

/* ---- the answer mailbox (B4b91: moved here from AdspProbe.cpp gprReceive so the host test runs it on real ar_parse) ----
 * One command in flight. post() is called from the GPR receive callback with every packet whose token is >= S9U_AMP_TOKEN0; it keeps
 * the status of a basic result or PRM done answer whose token equals the armed one. Returns 1 when it took the packet. */
enum {S9U_AMP_TOKEN0 = 0x40000};
/* audio5a2: the answer's opcode, source port, payload bytes and first ten payload words are kept with it; an answer of another
 * opcode with the armed token (none expected) is noted in odd and never completes the command. */
typedef struct S9uAmpBoxS {volatile uint32_t tok, got, status, seen, bad, handle, bytes, offset; volatile uint32_t opc, sport, pbytes, odd, w[10];
  volatile uint32_t wdn, wdbad;} S9uAmpBox;   /* audio5b: WRITE_DONE answers to asynchronous WRITEs (tokens >= S9U_TONE_TOKEN0), with a status */
static inline void s9u_amp_box_arm(S9uAmpBox *x, uint32_t token) {
  __atomic_store_n(&x->got, 0u, __ATOMIC_RELEASE);
  x->odd = 0; x->opc = 0; x->sport = 0; x->pbytes = 0;
  __atomic_store_n(&x->tok, token, __ATOMIC_RELEASE);
}
static inline int s9u_amp_box_post(S9uAmpBox *x, const uint8_t *data, uint32_t length) {
  ArAnswer a;
  const int k = ar_parse(data, length, &a);
  if (k == ArBad) {x->bad = x->bad + 1; return 0;}
  if (a.token < S9U_AMP_TOKEN0) return 0;
  x->seen = x->seen + 1;
  if (k == ArWriteDone && a.token >= S9U_TONE_TOKEN0) {   /* audio5b: an asynchronous WRITE, never the armed command */
    if (a.status) __atomic_store_n(&x->wdbad, x->wdbad + 1, __ATOMIC_RELEASE);
    __atomic_store_n(&x->wdn, x->wdn + 1, __ATOMIC_RELEASE);
    return 1;
  }
  if ((k == ArBasicResult || k == ArPrmDone || k == ArMapped || k == ArWriteDone || k == ArReadDone) &&
      a.token == __atomic_load_n(&x->tok, __ATOMIC_ACQUIRE)) {
    x->status = k == ArMapped ? 0u : a.status;   /* audio5a: a map answer carries the handle, a read answer its size */
    x->handle = k == ArMapped ? a.handle : 0u; x->bytes = k == ArReadDone ? a.data_bytes : 0u; x->offset = k == ArReadDone ? a.offset : 0u;
    GprPacket p;
    x->opc = a.opcode; x->sport = a.src_port; x->pbytes = 0;
    for (unsigned i = 0; i < 10; ++i) x->w[i] = 0;
    if (gpr_decode(data, length, &p) == GprOk) {
      x->pbytes = p.payload_bytes;
      for (unsigned i = 0; i < 10 && 4u * i + 4u <= p.payload_bytes; ++i)
        x->w[i] = (uint32_t)p.payload[4 * i] | (uint32_t)p.payload[4 * i + 1] << 8 | (uint32_t)p.payload[4 * i + 2] << 16 | (uint32_t)p.payload[4 * i + 3] << 24;
    }
    __atomic_store_n(&x->got, a.token, __ATOMIC_RELEASE);
  } else if (k == ArUnknown && a.token == __atomic_load_n(&x->tok, __ATOMIC_ACQUIRE)) {
    x->odd = a.opcode;
  }
  return 1;
}
/* 1 when the armed command was answered; *status its status (truncated to 8 bits by the caller's record only). */
static inline int s9u_amp_box_done(const S9uAmpBox *x, uint32_t token, uint32_t *status) {
  if (__atomic_load_n(&x->got, __ATOMIC_ACQUIRE) != token) return 0;
  *status = x->status;
  return 1;
}

/* ---- the run ---- */
static inline int s9u_amp_i2s_idle(uint32_t w) {   /* GPIO input (func 0, OE 0) or already i2s0 (func 1) */
  const uint32_t f = s9u_aud_pin_func(w);
  return f == 1 || (f == 0 && !s9u_audpw_oe(w));
}
static inline int s9u_amp_cmd(const S9uAmpOps *o, uint8_t *b, uint32_t n, uint32_t opcode, uint32_t *status) {
  if (!n) return -1;
  *status = 0xff;
  if (o->command(o->pw->ctx, b, n, opcode, status)) {*status = 0xff; return -1;}
  return *status ? -1 : 0;
}
static inline uint32_t s9u_amp_nib(uint32_t s) {return s > 0xe ? 0xf : s;}
/* Per amp checks after GLOBAL_EN (phase 0) and in the hold (phase 1). Returns 0 or a stage code. */
static inline int s9u_amp_check(const S9uAmpOps *o, S9uAmpRes *r, int hold) {
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    uint32_t ge = 0, e1 = 0, e3 = 0, e18 = 0, s3 = 0;
    if (s9u_amp_rd(o, a, S9U_AMP_R_GLOBAL_EN, &ge) || s9u_amp_rd(o, a, S9U_AMP_R_EINT1, &e1) || s9u_amp_rd(o, a, S9U_AMP_R_EINT3, &e3) ||
        s9u_amp_rd(o, a, S9U_AMP_R_EINT18, &e18) || s9u_amp_rd(o, a, S9U_AMP_R_STS3, &s3)) {r->fault = a + 1; return S9U_AMP_ST_WRITE;}
    r->e1[a] = e1; r->sts3[a] = s3; r->e1st |= e1 & ~S9U_AUDPW_ERR1;   /* status bits only recorded (B4b92: 0x800000 at rest) */
    r->err1 |= e1 & S9U_AUDPW_ERR1; r->err18 |= e18 & S9U_AUDPW_ERR18; r->eint3 |= e3;
    if (ge & 1u) r->en |= 1u << a;
    if ((s3 & S9U_AMP_PLL_LOCK) && !(s3 & S9U_AMP_PLL_UNLOCK)) r->lock |= 1u << a;
    if ((e1 & S9U_AUDPW_ERR1) || (e18 & S9U_AUDPW_ERR18)) {r->fault = (a + 1) | 1u << 8; return S9U_AMP_ST_FAULT;}
    if (!(ge & 1u)) {r->fault = (a + 1) | 2u << 8; return hold ? S9U_AMP_ST_LOST : S9U_AMP_ST_NO_ENABLE;}
    if (hold && ((e3 & S9U_AMP_PLL_UNLOCK) || !(s3 & S9U_AMP_PLL_LOCK) || (s3 & S9U_AMP_PLL_UNLOCK))) {r->fault = (a + 1) | 3u << 8; return S9U_AMP_ST_LOST;}
  }
  return 0;
}
static inline int s9u_amp_locked(const S9uAmpOps *o, S9uAmpRes *r) {
  for (unsigned n = 0; n < S9U_AMP_LOCK_POLLS; ++n) {
    unsigned ok = 0;
    for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
      uint32_t s3 = 0;
      if (s9u_amp_rd(o, a, S9U_AMP_R_STS3, &s3)) return S9U_AMP_ST_WRITE;
      r->sts3[a] = s3;
      if ((s3 & S9U_AMP_PLL_LOCK) && !(s3 & S9U_AMP_PLL_UNLOCK)) ok |= 1u << a;
    }
    r->lock = ok;
    if (ok == 0xfu) {r->t_lock = o->pw->now(o->pw->ctx) - r->pw.t0 - r->t_en; return 0;}
    o->pw->wait(o->pw->ctx, 1000);
  }
  return S9U_AMP_ST_NO_CLOCK;
}
/* Steps 2..10 with the amps powered and the bus attached. Returns the first refusal (0 = held to the end). The graph state and the
 * enable state are left in r->reached for the teardown. */
/* Level 3a: every configured register read again (final patch values, the Ubuntu set, REFCLK 0x370, DACPCM), then per amp the state:
 * GLOBAL_EN 0, no error flag in EINT_1 / EINT_18. IRQ1_STS_3 is recorded only: Ubuntu at rest reads 0x20000010 (PLL unlocked, no BCLK). */
static inline int s9u_amp_cfg_state(const S9uAmpOps *o, S9uAmpRes *r) {
  int e = 0;
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    uint32_t v = 0;
    for (unsigned i = 4; i < 19; ++i) {
      const uint32_t reg = s9u_amp_patch[i].reg;
      if (reg == 0x40 || reg == 0x44) continue;
      uint32_t want = 0;
      for (unsigned j = 0; j < 19; ++j) if (s9u_amp_patch[j].reg == reg) want = s9u_amp_patch[j].value;
      for (unsigned j = 0; j < 57; ++j) if (s9u_amp_ubuntu[j].reg == reg) want = s9u_amp_ubuntu[j].value;   /* written after the patch */
      if ((e = s9u_amp_rd(o, a, reg, &v))) return e;
      r->swreads++;
      if (v != want) {r->swmism++; r->mreg = a << 24 | reg; r->mval = v;}
    }
    for (unsigned i = 0; i < 57; ++i) {
      if ((e = s9u_amp_rd(o, a, s9u_amp_ubuntu[i].reg, &v))) return e;
      r->swreads++;
      if (v != s9u_amp_ubuntu[i].value) {r->swmism++; r->mreg = a << 24 | s9u_amp_ubuntu[i].reg; r->mval = v;}
    }
    if ((e = s9u_amp_rd(o, a, S9U_AMP_R_DACPCM1, &v))) return e;
    r->swreads++;
    if (v != (a < 2 ? S9U_AMP_SRC_RX1 : S9U_AMP_SRC_RX2)) {r->swmism++; r->mreg = a << 24 | S9U_AMP_R_DACPCM1; r->mval = v;}
    uint32_t ge = 0;
    if ((e = s9u_amp_rd(o, a, S9U_AMP_R_REFCLK, &r->refclk[a])) || (e = s9u_amp_rd(o, a, S9U_AMP_R_GLOBAL_EN, &ge)) ||
        (e = s9u_amp_rd(o, a, S9U_AMP_R_EINT1, &r->e1[a])) || (e = s9u_amp_rd(o, a, S9U_AMP_R_EINT18, &r->e18[a])) ||
        (e = s9u_amp_rd(o, a, S9U_AMP_R_STS3, &r->sts3[a]))) return e;
    r->swreads += 2;
    if (ge & 1u) r->ge |= 1u << a;
    r->err1 |= r->e1[a] & S9U_AUDPW_ERR1; r->err18 |= r->e18[a] & S9U_AUDPW_ERR18;
    if (((r->e1[a] & S9U_AUDPW_ERR1) || (r->e18[a] & S9U_AUDPW_ERR18)) && !r->fault) r->fault = (a + 1) | 5u << 8;
  }
  if (r->fault) return S9U_AMP_ST_FAULT;
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) if (r->refclk[a] != 0x370u) r->swmism++;
  if (r->swmism || r->ge) return S9U_AMP_ST_CFG_STATE;
  return 0;
}
/* reads of the TLMM IN bits of 126..129: level changes per pin (the I2S pads; inferred: the IN bit follows the pad in function 1) */
static inline void s9u_amp_pads(const S9uAmpOps *o, unsigned reads, uint32_t n[4]) {
  uint32_t l[4];
  for (unsigned k = 0; k < S9U_AMP_NPIN; ++k) {n[k] = 0; l[k] = o->pw->rd(o->pw->ctx, s9u_amp_i2s_pins[k], 4) & 1u;}
  for (unsigned i = 0; i < reads; ++i)
    for (unsigned k = 0; k < S9U_AMP_NPIN; ++k) {
      const uint32_t v = o->pw->rd(o->pw->ctx, s9u_amp_i2s_pins[k], 4) & 1u;
      n[k] += v != l[k]; l[k] = v;
    }
}
/* ---- audio5a, level 5: shared memory, the four subgraphs, the zero feed and the monitor windows ---- */
/* 1 when every byte of [at, at + n) of the low buffer is zero */
static inline int s9u_amp_zero(const S9uAmpOps *o, uint32_t at, uint32_t n) {
  for (uint32_t i = 0; i < n; ++i) if (o->shm[at + i]) return 0;
  return 1;
}
/* one playback buffer: only when the whole playback region reads zero (else nothing is sent: -61) */
static inline int s9u_amp_zw(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token) {
  if (!s9u_amp_zero(o, S9U_AMP_SHM_PLAY, S9U_AMP_PLAY_BYTES)) return S9U_AMP_ST_NOT_ZERO;
  uint32_t st = 0xff;
  const uint32_t t0 = o->pw->now(o->pw->ctx);
  const int e = s9u_amp_cmd(o, b, ar_write(b, cap, S9U_AMP_PORT, ++*token, o->shm_dsp + S9U_AMP_SHM_PLAY, r->maph, S9U_AMP_PLAY_BYTES), AR_OP_WRITE, &st);
  r->wus = o->pw->now(o->pw->ctx) - t0; r->wop = o->box->opc; r->wsp = o->box->sport;
  if (e) {r->wrbad++; return S9U_AMP_ST_SHM;}
  r->wrok++;
  return 0;
}
/* audio5a2: one READ of S9U_AMP_CAP_BYTES into the zeroed capture region, md = with the metadata buffer (A1). md 0 sends upstream's
 * ar_read packet byte for byte (B4b94's). The outcome goes to q whatever it is; data = READ_DONE with data_size > 0 (any status). */
typedef struct {uint32_t kind, st, us, n, w5, w8, w9, pb, op, sp;} S9uAmpRd;
static inline uint32_t s9u_amp_read_pk(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token, uint64_t addr, uint32_t handle, uint32_t bytes,
                                       uint64_t md, uint32_t mdbytes) {
  if (!mdbytes) return ar_read(out, cap, port, token, addr, handle, bytes);
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_READ);
  s9u_amp_set32(&w, 12, S9U_AMP_IID_CAP_SHMEM);   /* to the RD_SHMEM endpoint, as ar_read and Linux q6apm_read */
  s9u_amp_put32(&w, (uint32_t)addr); s9u_amp_put32(&w, (uint32_t)(addr >> 32)); s9u_amp_put32(&w, handle); s9u_amp_put32(&w, bytes);
  s9u_amp_put32(&w, (uint32_t)md); s9u_amp_put32(&w, (uint32_t)(md >> 32)); s9u_amp_put32(&w, handle); s9u_amp_put32(&w, mdbytes);
  return s9u_amp_finish(&w);
}
/* A2: APM SET_CFG of PARAM_ID_RD_SH_MEM_CFG on the RD_SHMEM endpoint: num_frames_per_buffer 0 (as many whole frames as fit, the SPF
 * default), metadata_control_flags 0 (no metadata) */
static inline uint32_t s9u_amp_rdcfg(uint8_t *out, uint32_t cap, uint32_t port, uint32_t token) {
  S9uAmpW w;
  s9u_amp_begin(&w, out, cap, port, token, AR_OP_SET_CFG);
  const uint32_t cmd = w.n;
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  const uint32_t at = s9u_amp_pbegin(&w, S9U_AMP_IID_CAP_SHMEM, S9U_AMP_PID_RD_CFG);
  s9u_amp_put32(&w, 0); s9u_amp_put32(&w, 0);
  s9u_amp_pend(&w, at);
  s9u_amp_set32(&w, cmd + 12, w.n - cmd - 16u);
  return s9u_amp_finish(&w);
}
/* audio7d: the low buffer is mapped write-combined (normal non-cacheable, AdspProbe.cpp kIOMapWriteCombineCache): no cache line to clean or
 * invalidate, but the zero fill must be complete before the READ goes out and the DSP's data must be read only after its READ_DONE was
 * seen. A full-system DSB at both points (the host build uses a sequentially consistent fence). */
#if defined(__aarch64__)
#define S9U_AMP_BAR() __asm__ volatile("dsb sy" ::: "memory")
#else
#define S9U_AMP_BAR() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
static inline int s9u_amp_rd_ok(const S9uAmpRd *q) {return q->kind == 1 && q->n > 0;}
static inline void s9u_amp_rd1(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, S9uAmpRd *q) {
  for (uint32_t i = 0; i < S9U_AMP_CAP_BYTES; ++i) o->shm[S9U_AMP_SHM_CAP + i] = 0;   /* stale data cannot pass as a reading */
  S9U_AMP_BAR();   /* audio7d: the zeros reach memory before the DSP is asked to fill */
  const uint32_t tk = ++*token;
  const uint32_t n = s9u_amp_read_pk(b, cap, S9U_AMP_PORT, tk, o->shm_dsp + S9U_AMP_SHM_CAP, r->maph, S9U_AMP_CAP_BYTES,
                                     md ? o->shm_dsp + S9U_AMP_SHM_MD : 0, md ? S9U_AMP_MD_BYTES : 0);
  q->kind = 4; q->st = 0xff; q->n = q->w5 = q->w8 = q->w9 = q->pb = q->op = q->sp = 0;
  const uint32_t t0 = o->pw->now(o->pw->ctx);
  uint32_t st = 0xff, s2 = 0xff;
  if (n) (void)o->command(o->pw->ctx, b, n, AR_OP_READ, &st);
  q->us = o->pw->now(o->pw->ctx) - t0;
  if (!n || !s9u_amp_box_done(o->box, tk, &s2)) {if (n && o->box->odd) {q->kind = 3; q->op = o->box->odd;} return;}
  S9U_AMP_BAR();   /* audio7d: READ_DONE seen before any byte of the buffer is read */
  q->st = s2; q->op = o->box->opc; q->sp = o->box->sport; q->pb = o->box->pbytes;
  if (q->op == AR_OP_READ_DONE) {q->kind = 1; q->n = o->box->w[4]; q->w5 = o->box->w[5]; q->w8 = o->box->w[8]; q->w9 = o->box->w[9];}
  else q->kind = 2;
}
/* A0..A3 in order (no amp transmitting, the monitors off): the first that works sets *md for the monitor blocks */
static inline int s9u_amp_probe(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned *md) {
  r->ra = 0xfu;
  for (unsigned i = 0; i < S9U_AMP_RA_N; ++i) {
    r->ra |= 1u << (4 + i);
    uint32_t st = 0xff;
    int pre = 0;
    if (i == 2) pre = s9u_amp_cmd(o, b, s9u_amp_rdcfg(b, cap, S9U_AMP_PORT, ++*token), AR_OP_SET_CFG, &st);
    if (i == 3) {
      pre = s9u_amp_cmd(o, b, ar_graph_command(b, cap, S9U_AMP_PORT, ++*token, AR_OP_GRAPH_STOP, S9U_AMP_SG_CAP), AR_OP_GRAPH_STOP, &st);
      if (!pre) pre = s9u_amp_cmd(o, b, ar_graph_command(b, cap, S9U_AMP_PORT, ++*token, AR_OP_GRAPH_START, S9U_AMP_SG_CAP), AR_OP_GRAPH_START, &st);
    }
    if (pre) {r->rk[i] = 6; r->rst[i] = st; continue;}
    for (unsigned j = 0; j < 4; ++j) {   /* the first READ of the attempt is recorded; the first buffer may carry no data */
      S9uAmpRd q;
      s9u_amp_rd1(o, r, b, cap, token, i == 1, &q);
      r->rc[i]++;
      if (!j) {r->rk[i] = q.kind; r->rst[i] = q.st; r->rus[i] = q.us; r->rn[i] = q.n; r->rw5[i] = q.w5; r->rw8[i] = q.w8; r->rw9[i] = q.w9; r->rpb[i] = q.pb;}
      if (q.kind != 1) break;   /* no READ_DONE: this attempt does not work */
      if (s9u_amp_rd_ok(&q)) {r->rc[i] += 1u << 8; r->ra = (r->ra & ~0xfu) | i; *md = i == 1; return 0;}
    }
  }
  return S9U_AMP_ST_SHM;
}
static inline uint32_t s9u_amp_isqrt(uint64_t v) {uint64_t x = 0, bit = 1ull << 62; while (bit > v) bit >>= 2;
  while (bit) {if (v >= x + bit) {v -= x + bit; x = (x >> 1) + bit;} else x >>= 1; bit >>= 2;} return (uint32_t)x;}
/* per channel c of an interleaved stereo block: mean, max - min, rms, peak |x| */
static inline void s9u_amp_stat(const int16_t *x, uint32_t n, unsigned c, int32_t *mean, uint32_t *spread, uint32_t *rms, uint32_t *peak) {
  int64_t sum = 0; uint64_t sq = 0; int32_t lo = 32767, hi = -32768; uint32_t pk = 0, k = 0;
  for (uint32_t i = c; i < n; i += 2) {const int32_t v = x[i]; sum += v; sq += (uint64_t)((int64_t)v * v); if (v < lo) lo = v; if (v > hi) hi = v;
    const uint32_t a = (uint32_t)(v < 0 ? -v : v); if (a > pk) pk = a; ++k;}
  *mean = k ? (int32_t)(sum / (int64_t)k) : 0; *spread = k ? (uint32_t)(hi - lo) : 0; *rms = k ? s9u_amp_isqrt(sq / k) : 0; *peak = pk;
}
/* audio7c: sample i (interleaved stereo index) and its channel's neighbours: samples at frames f-4..f+4 into d[], 65536 outside the READ */
static inline void s9u_amp_ctx(int32_t *d, const int16_t *x, uint32_t n, uint32_t i) {
  for (uint32_t k = 0; k < 9; ++k) {const uint32_t s = i + 2u * k; d[k] = s >= 8u && s - 8u < n ? (int32_t)x[s - 8u] : 65536;}
}
/* audio7c: the glitch rule (level 8, gthr set): x[i] is exactly -32768 and the same channel's previous and next frames in this READ are both
 * under gthr in magnitude. Anything else above the limit is a trip as before. */
/* audio7d: the first frame from which every later frame of the READ is zero on both channels (n / 2 when the last frame is not zero) */
static inline uint32_t s9u_amp_fz(const int16_t *x, uint32_t n) {
  uint32_t f = n / 2;
  while (f && !x[2u * f - 2u] && !x[2u * f - 1u]) --f;
  return f;
}
/* audio7d: a torn READ (B4b101 -32768, B4b102 -16384, both in a slot window before any tone of the level): level 8, the rule armed, x[i]
 * has its low 14 bits zero, i's frame is the READ's last non-zero frame and at least S9U_AMP_TORN_TAIL all-zero frames follow it (the
 * capture region is zeroed before every READ, so those frames were never written).
 * audio7e: B4b103 tore with -4096 (0xF000, low 14 bits not zero): the low 8 bits zero instead (0x8000 / 0xC000 / 0xF000 all have them),
 * and only READ 0 or 1 (r->cr <= S9U_AMP_TORN_CR) of a window right after a monitor switch (r->cw 1 or 3; B4b102 and B4b103 both cw 1
 * cr 0). The caller still requires |x| > 3277. */
static inline int s9u_amp_torn(const S9uAmpOps *o, const S9uAmpRes *r, const int16_t *x, uint32_t n, uint32_t i) {
  if (o->level != S9U_AMP_LV_RAMP || !r->trn_on || (r->cw != 1u && r->cw != 3u) || r->cr > S9U_AMP_TORN_CR || (x[i] & 0xff) != 0) return 0;
  const uint32_t fz = s9u_amp_fz(x, n);
  return fz == i / 2 + 1 && n / 2 - fz >= S9U_AMP_TORN_TAIL;
}
static inline int s9u_amp_glitch(const S9uAmpOps *o, const S9uAmpRes *r, const int16_t *x, uint32_t n, uint32_t i) {
  const uint32_t g = r->gthr[i & 1u];
  if (o->level != S9U_AMP_LV_RAMP || !g || x[i] != -32768 || i < 2u || i + 2u >= n) return 0;
  const int32_t p = x[i - 2u], q = x[i + 2u];
  return (uint32_t)(p < 0 ? -p : p) < g && (uint32_t)(q < 0 ? -q : q) < g;
}
/* the limit on every VMON / IMON sample of a block: GLOBAL_EN 0 at once on a trip (the teardown repeats it) */
/* audio5a3: GLOBAL_EN 0 first, then where it happened: frame f of this READ (n samples, interleaved stereo) */
static inline int s9u_amp_trip(const S9uAmpOps *o, S9uAmpRes *r, unsigned a, const int16_t *x, uint32_t n, uint32_t f, unsigned c, uint32_t v) {
  s9u_amp_all_off(o, r);
  s9u_amp_ctx(r->tx, x, n, 2u * f + c);   /* audio7c */
  s9u_amp_ctx(r->ty, x, n, 2u * f + (c ^ 1u)); r->tfz = s9u_amp_fz(x, n); r->tcum = r->rfr;   /* audio7d */
  r->lim = (a + 1) | c << 4 | v << 8;
  r->tw = (r->cw & 0xffu) | (r->cr & 0xffffu) << 8 | (a + 1) << 24; r->tf = r->cf + f; r->tn = r->cn;
  for (unsigned k = 0; k < 4; ++k) {
    const uint32_t g = f + k;   /* frames f-2..f+1 */
    r->ts[k] = g >= 2 && g - 2 < n / 2 ? (uint32_t)(uint16_t)x[2 * (g - 2)] | (uint32_t)(uint16_t)x[2 * (g - 2) + 1] << 16 : 0x80008000u;
  }
  return S9U_AMP_ST_MON_LIMIT;
}
static inline int s9u_amp_limit(const S9uAmpOps *o, S9uAmpRes *r, unsigned a, const int16_t *x, uint32_t n, unsigned c0, unsigned c1) {
  for (uint32_t i = 0; i < n; ++i) {
    const unsigned c = i & 1u;
    if (c != c0 && c != c1) continue;
    const uint32_t v = (uint32_t)(x[i] < 0 ? -x[i] : x[i]);
    const int torn = v > S9U_AMP_MON_LIMIT && s9u_amp_torn(o, r, x, n, i);   /* audio7d */
    if (torn && r->trn_left && r->trn_n < S9U_AMP_TORN_TOT) {   /* the whole READ is dropped by the caller; GLOBAL_EN stays; fault bits first */
      r->trn_left--; r->trn_v[r->trn_n] = x[i]; r->trnm |= 1u << (8u * a + r->trn_k); r->trn_n++;   /* audio7e: every value, amp / level */
      r->trn_w = (r->cw & 0xffu) | (r->cr & 0xffffu) << 8 | (a + 1) << 24 | c << 28;   /* as tw, channel in bit 28 */ r->trn_f = r->cf + i / 2; r->trn_sz = r->cn;
      r->trn_fz = s9u_amp_fz(x, n); s9u_amp_ctx(r->trn_x, x, n, i);
      const int e = s9u_amp_check(o, r, 1);
      return e ? e : S9U_AMP_ST_TORN;
    }
    if (torn) return s9u_amp_trip(o, r, a, x, n, i / 2, c, v);   /* a second torn READ for this amp in the level: a trip, no glitch rule */
    if (v > S9U_AMP_MON_LIMIT && s9u_amp_glitch(o, r, x, n, i)) {   /* audio7c: GLOBAL_EN stays; the ramp decides (one retry) */
      r->gw = (r->cw & 0xffu) | (r->cr & 0xffffu) << 8 | (a + 1) << 24 | c << 20; r->gf = r->cf + i / 2; r->gn = r->cn;
      s9u_amp_ctx(r->gx, x, n, i);
      return S9U_AMP_ST_GLITCH;
    }
    if (v > S9U_AMP_MON_LIMIT) return s9u_amp_trip(o, r, a, x, n, i / 2, c, v);
  }
  return 0;
}
/* audio5a2: one monitor block: READs until S9U_AMP_BLK_FRAMES frames (at most S9U_AMP_RD_MAX), each returned buffer taken from
 * offset 0 for data_size bytes (whole frames), each bounded on channels c0 / c1 at once; per channel mean, spread, rms, peak. */
typedef struct {int64_t sum[2]; uint64_t sq[2]; int32_t lo[2], hi[2]; uint32_t pk[2], k;} S9uAmpAcc;
/* audio5a3: one monitor READ (blocks and drain): i = READ index in the window, k = frames before it; the returned samples at *x, *n
 * (interleaved stereo, whole frames, data_size capped at the buffer) */
static inline int s9u_amp_take(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned i, uint32_t k,
                               const int16_t **x, uint32_t *n) {
  S9uAmpRd q;
  r->cr = i; r->cf = k;
  s9u_amp_rd1(o, r, b, cap, token, md, &q);
  r->cn = q.n;
  if (!r->fnset) {r->fn0 = q.n; r->fnset = 1;}   /* audio7d */
  r->rtot++; r->rop = q.op; r->rsp = q.sp;
  if (q.kind != 1) {r->rdbad++; r->rx = q.kind | (q.st & 0xffffffu) << 8; return S9U_AMP_ST_SHM;}
  r->rdok++;
  r->rfr += q.n / 4u;   /* audio7d */
  if (q.st) r->rbs = ((r->rbs & 0xffu) + 1u > 0xffu ? 0xffu : (r->rbs & 0xffu) + 1u) | (q.st & 0xffffffu) << 8;
  const uint32_t bytes = q.n < S9U_AMP_CAP_BYTES ? q.n : S9U_AMP_CAP_BYTES;
  if (bytes < S9U_AMP_CAP_BYTES) r->rshort++;
  *x = (const int16_t *)(const void *)(o->shm + S9U_AMP_SHM_CAP);
  *n = (bytes / 4) * 2;
  return 0;
}
static inline int s9u_amp_blk(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned a,
                              unsigned c0, unsigned c1, S9uAmpAcc *acc) {
  for (unsigned c = 0; c < 2; ++c) {acc->sum[c] = 0; acc->sq[c] = 0; acc->lo[c] = 32767; acc->hi[c] = -32768; acc->pk[c] = 0;}
  acc->k = 0;
  int e = 0;
  for (unsigned i = 0; i < S9U_AMP_RD_MAX && acc->k < S9U_AMP_BLK_FRAMES; ++i) {
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, acc->k, &x, &n))) return e;
    if ((e = s9u_amp_limit(o, r, a, x, n, c0, c1))) {if (e == S9U_AMP_ST_TORN) {e = 0; continue;} return e;}   /* audio7d: dropped */
    for (uint32_t j = 0; j < n; ++j) {
      const unsigned c = j & 1u; const int32_t v = x[j];
      acc->sum[c] += v; acc->sq[c] += (uint64_t)((int64_t)v * v);
      if (v < acc->lo[c]) acc->lo[c] = v;
      if (v > acc->hi[c]) acc->hi[c] = v;
      const uint32_t m = (uint32_t)(v < 0 ? -v : v);
      if (m > acc->pk[c]) acc->pk[c] = m;
    }
    acc->k += n / 2;
  }
  if (acc->k < S9U_AMP_BLK_FRAMES) {r->rx = 7; return S9U_AMP_ST_SHM;}
  return 0;
}
static inline void s9u_amp_accst(const S9uAmpAcc *acc, unsigned c, int32_t *mean, uint32_t *spread, uint32_t *rms, uint32_t *peak) {
  const int64_t k = acc->k;
  *mean = k ? (int32_t)(acc->sum[c] / k) : 0; *spread = k ? (uint32_t)(acc->hi[c] - acc->lo[c]) : 0;
  *rms = k ? s9u_amp_isqrt(acc->sq[c] / (uint64_t)k) : 0; *peak = acc->pk[c];
}
/* the four subgraphs: k 0 RX device (r->graph), 1 playback stream, 2 TX device, 3 capture stream (r->g5[k - 1]); nibbles open cfg
 * prepare start stop close; a step that already holds a non-zero status keeps it */
static inline void s9u_amp_g5set(S9uAmpRes *r, unsigned k, unsigned step, uint32_t st) {
  uint32_t *g = k ? &r->g5[k - 1] : &r->graph;
  const uint32_t cur = (*g >> (4 * step)) & 0xfu;
  if (cur == 0xfu || cur == 0) *g = (*g & ~(0xfu << (4 * step))) | s9u_amp_nib(st) << (4 * step);
}
static inline uint32_t s9u_amp_sg5(unsigned k) {
  return k == 0 ? S9U_AMP_SG : k == 1 ? S9U_AMP_SG_PLAY : k == 2 ? S9U_AMP_SG_TX : S9U_AMP_SG_CAP;
}
static inline int s9u_amp_graphs5(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token) {
  uint32_t st = 0xff;
  for (uint32_t i = 0; i < S9U_AMP_SHM_BYTES; ++i) o->shm[i] = 0;
  r->mapst = 0xffffu;
  if (s9u_amp_cmd(o, b, ar_map(b, cap, S9U_AMP_PORT, ++*token, o->shm_dsp, S9U_AMP_SHM_BYTES), AR_OP_MEM_MAP, &st) || !o->box->handle) {
    r->mapst = (r->mapst & ~0xffu) | (st & 0xffu); return S9U_AMP_ST_MAP;
  }
  r->maph = o->box->handle; r->mapst = 0xff00u;
  const ArFormat f = {S9U_AMP_RATE, S9U_AMP_BITS, S9U_AMP_CH};
  r->g5[0] = r->g5[1] = r->g5[2] = 0xffffffu;
  /* sequence index i: 0..8 opens and configs, 9..12 prepares, 13..16 starts (pads read before 13) */
  for (unsigned i = 0; i < 17; ++i) {
    unsigned k, step; uint32_t n, op;
    switch (i) {
    case 0: k = 0; step = 0; op = AR_OP_GRAPH_OPEN; n = s9u_amp_open(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_SG, S9U_AMP_IID); break;
    case 1: k = 0; step = 1; op = AR_OP_SET_CFG; n = s9u_amp_config(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_IID, S9U_AMP_INTF, S9U_AMP_SD_LINE, S9U_AMP_RATE, S9U_AMP_BITS, S9U_AMP_CH); break;
    case 2: k = 1; step = 0; op = AR_OP_GRAPH_OPEN; n = s9u_amp_open_play(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_IID); break;
    case 3: k = 1; step = 1; op = AR_OP_SET_CFG; n = ar_config_playback_stream(b, cap, S9U_AMP_PORT, ++*token, &f); break;
    case 4: k = 1; step = 1; op = AR_OP_SET_CFG; n = ar_config_playback_shmem(b, cap, S9U_AMP_PORT, ++*token, &f); break;
    case 5: k = 2; step = 0; op = AR_OP_GRAPH_OPEN; n = s9u_amp_open_src(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_SG_TX, S9U_AMP_MOD_I2S_SOURCE, S9U_AMP_IID_TX); break;
    case 6: k = 2; step = 1; op = AR_OP_SET_CFG; n = s9u_amp_config(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_IID_TX, S9U_AMP_INTF, S9U_AMP_SD_LINE_TX, S9U_AMP_RATE, S9U_AMP_BITS, S9U_AMP_CH); break;
    case 7: k = 3; step = 0; op = AR_OP_GRAPH_OPEN; n = s9u_amp_open_cap(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_IID_TX); break;
    case 8: k = 3; step = 1; op = AR_OP_SET_CFG; n = ar_config_capture_stream(b, cap, S9U_AMP_PORT, ++*token, &f); break;
    default: k = (i - 9) & 3u; step = i < 13 ? 2 : 3; op = i < 13 ? AR_OP_GRAPH_PREPARE : AR_OP_GRAPH_START;
      n = ar_graph_command(b, cap, S9U_AMP_PORT, ++*token, op, s9u_amp_sg5(k)); break;
    }
    if (i == 13) {uint32_t q[4]; s9u_amp_pads(o, 1024, q); r->pre[0] = q[0]; r->pre[1] = q[3]; r->pre[2] = q[1] | q[2] << 16;}   /* before start */
    if (step == 0) {r->sgo |= 1u << k; r->reached = S9U_AMP_ST_GRAPH;}   /* sent = closed in the teardown, answered or not */
    if (step == 3) r->sgs |= 1u << k;
    const int ge = s9u_amp_cmd(o, b, n, op, &st);
    s9u_amp_g5set(r, k, step, st);
    if (ge) {r->gfail = (i + 1) | (st & 0xffu) << 8; return S9U_AMP_ST_GRAPH_FAIL;}
  }
  return 0;
}
/* audio5a3: the drain after TX1 = VMON. Frames are read and discarded until at least S9U_AMP_DRAIN_MIN and S9U_AMP_DRAIN_MARGIN
 * beyond the last BATTMON-like channel 0 frame; IMON (channel 1) bounded on every sample; a channel 0 sample above the limit that is
 * not BATTMON-like counted (more than S9U_AMP_ODD_MAX trip at once); no end within S9U_AMP_DRAIN_MAX frames / S9U_AMP_DRAIN_RD READs = -64. */
static inline int s9u_amp_drain(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned a,
                                int32_t bm, uint32_t bsp) {
  uint32_t tol = S9U_AMP_RES_K * bsp;
  if (tol < S9U_AMP_RES_MIN) tol = S9U_AMP_RES_MIN;
  if (tol > S9U_AMP_RES_MAX) tol = S9U_AMP_RES_MAX;
  uint32_t k = 0, last = 0, res = 0, odd = 0;
  int e = 0;
  r->cw = 3;
  for (unsigned i = 0; i < S9U_AMP_DRAIN_RD; ++i) {
    const uint32_t need = last + S9U_AMP_DRAIN_MARGIN > S9U_AMP_DRAIN_MIN ? last + S9U_AMP_DRAIN_MARGIN : S9U_AMP_DRAIN_MIN;
    if (k >= need) break;
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, k, &x, &n))) {r->dd[a] = k; return e;}
    if ((e = s9u_amp_limit(o, r, a, x, n, 1, 1))) {if (e == S9U_AMP_ST_TORN) {e = 0; continue;} r->dd[a] = k; return e;}   /* IMON: always; audio7d: a torn READ dropped */
    for (uint32_t j = 0; j < n; j += 2) {
      const int32_t v = x[j], d = v - bm;
      const uint32_t m = (uint32_t)(v < 0 ? -v : v), ad = (uint32_t)(d < 0 ? -d : d);
      if (ad <= tol) {res++; last = k + j / 2 + 1;}
      else if (m > S9U_AMP_MON_LIMIT && ++odd > S9U_AMP_ODD_MAX) {
        r->dd[a] = k + j / 2; r->dl[a] = last; r->dr[a] = (res & 0xffffu) | (odd & 0xffffu) << 16;
        return s9u_amp_trip(o, r, a, x, n, j / 2, 0, m);
      }
    }
    k += n / 2;
    if (k >= S9U_AMP_DRAIN_MAX) break;
  }
  r->dd[a] = k; r->dl[a] = last; r->dr[a] = (res > 0xffffu ? 0xffffu : res) | (odd & 0xffffu) << 16;
  const uint32_t need = last + S9U_AMP_DRAIN_MARGIN > S9U_AMP_DRAIN_MIN ? last + S9U_AMP_DRAIN_MARGIN : S9U_AMP_DRAIN_MIN;
  if (k < need || need > S9U_AMP_DRAIN_MAX) {s9u_amp_all_off(o, r); return S9U_AMP_ST_DRAIN;}   /* never ended inside the cap */
  return 0;
}
/* one amplifier at a time: monitors on, TX1 = VDD_BATTMON (a known DC: the capture path carries this amp's data), then TX1 = VMON;
 * TX2 = IMON throughout; then everything back to Ubuntu's values. Each write read back; every VMON / IMON sample under the limit. */
static inline int s9u_amp_mon(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token) {
  int e = 0;
  const unsigned md = (r->ra & 0xfu) == 1u;   /* audio5a2: the attempt s9u_amp_probe found working before the enable (the body
                                               * reaches this only after a working one) */
  S9uAmpAcc acc;
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    const uint32_t rx = a < 2 ? S9U_AMP_RX1_EN : S9U_AMP_RX2_EN;
    r->monon |= 1u << a;
    if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_MON)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_BATTMON)) ||
        (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_TX16)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL16)) ||
        (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_EN1, rx | S9U_AMP_TX_EN))) return e;
    o->pw->wait(o->pw->ctx, 20000);
    int32_t m0 = 0, m1 = 0; uint32_t sp0 = 0, sp1 = 0, q = 0, pk = 0;
    for (unsigned w = 0; w < 2; ++w) {   /* the first block settles, the second counts; IMON (channel 1) bounded in both */
      r->cw = 1 + w;
      if ((e = s9u_amp_blk(o, r, b, cap, token, md, a, 1, 1, &acc))) return e;
    }
    s9u_amp_accst(&acc, 0, &m0, &sp0, &q, &pk); s9u_amp_accst(&acc, 1, &m1, &sp1, &q, &pk);
    r->bm[a] = m0; r->bn[a] = m1; r->bsp[a] = sp0;
    /* VDD_BATTMON is the large DC: on channel 0 (ASP_FRAME_CONTROL1 0x03020100: TX1 in slot 0) and at least 4x channel 1 (IMON at rest) */
    const uint32_t a0 = (uint32_t)(m0 < 0 ? -m0 : m0), a1 = (uint32_t)(m1 < 0 ? -m1 : m1);
    const uint32_t ch = a0 >= S9U_AMP_BM_MIN && a0 >= 4u * a1 ? 0u : a1 >= S9U_AMP_BM_MIN && a1 >= 4u * a0 ? 1u : 0xffu;
    r->bch = ch;
    if (ch != 0u) {r->bch = ch | (a + 1) << 8; return S9U_AMP_ST_MON_MAP;}
    if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_VMON))) return e;
    o->pw->wait(o->pw->ctx, 20000);
    if ((e = s9u_amp_drain(o, r, b, cap, token, md, a, m0, sp0))) return e;   /* audio5a3: the pre-switch frames out first */
    for (unsigned w = 0; w < 2; ++w) {   /* both channels bounded on every sample */
      r->cw = 4 + w;
      if ((e = s9u_amp_blk(o, r, b, cap, token, md, a, 0, 1, &acc))) return e;
    }
    s9u_amp_accst(&acc, 0, &m0, &sp0, &r->vr[a], &r->vp[a]); s9u_amp_accst(&acc, 1, &m1, &sp1, &r->ir[a], &r->ip[a]);
    if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_EN1, rx)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_IDLE)) ||
        (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_UB)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL_UB))) return e;
    r->monon &= ~(1u << a);
    if ((e = s9u_amp_check(o, r, 1))) return e;
  }
  return 0;
}

/* ---- audio5b, level 6: the tone (mac-gpu/audio5b/NOTES.md) ---- */
static const int16_t s9u_tone_cos[96] = {
  16384, 16349, 16244, 16069, 15826, 15515, 15137, 14694, 14189, 13623, 12998, 12318, 11585, 10803, 9974, 9102,
  8192, 7246, 6270, 5266, 4240, 3196, 2139, 1072, 0, -1072, -2139, -3196, -4240, -5266, -6270, -7246,
  -8192, -9102, -9974, -10803, -11585, -12318, -12998, -13623, -14189, -14694, -15137, -15515, -15826, -16069, -16244, -16349,
  -16384, -16349, -16244, -16069, -15826, -15515, -15137, -14694, -14189, -13623, -12998, -12318, -11585, -10803, -9974, -9102,
  -8192, -7246, -6270, -5266, -4240, -3196, -2139, -1072, 0, 1072, 2139, 3196, 4240, 5266, 6270, 7246,
  8192, 9102, 9974, 10803, 11585, 12318, 12998, 13623, 14189, 14694, 15137, 15515, 15826, 16069, 16244, 16349};
static const int16_t s9u_tone_sinq[96] = {
  0, 1072, 2139, 3196, 4240, 5266, 6270, 7246, 8192, 9102, 9974, 10803, 11585, 12318, 12998, 13623,
  14189, 14694, 15137, 15515, 15826, 16069, 16244, 16349, 16384, 16349, 16244, 16069, 15826, 15515, 15137, 14694,
  14189, 13623, 12998, 12318, 11585, 10803, 9974, 9102, 8192, 7246, 6270, 5266, 4240, 3196, 2139, 1072,
  0, -1072, -2139, -3196, -4240, -5266, -6270, -7246, -8192, -9102, -9974, -10803, -11585, -12318, -12998, -13623,
  -14189, -14694, -15137, -15515, -15826, -16069, -16244, -16349, -16384, -16349, -16244, -16069, -15826, -15515, -15137, -14694,
  -14189, -13623, -12998, -12318, -11585, -10803, -9974, -9102, -8192, -7246, -6270, -5266, -4240, -3196, -2139, -1072};
static const int32_t s9u_tone_gq[3] = {2142885721, 2129111628, 2074309917};   /* 2 cos(2 pi f / 48000) x 2^30: 500 Hz, 1 kHz, 2 kHz */
/* sample c (0 left = RX1, 1 right = RX2) of frame f of the sequence: only from the tables, |x| <= 328 */
static inline int16_t s9u_tone_at(uint32_t f, unsigned c) {
  if (f >= S9U_TONE_FRAMES) return 0;
  const uint32_t seg = f / S9U_TONE_SEG, i = f % S9U_TONE_SEG;
  if (!((seg == 1 && c == 0) || (seg == 3 && c == 1))) return 0;
  const int32_t g = i < S9U_TONE_FADE ? s9u_tone_fade[i] : i >= S9U_TONE_SEG - S9U_TONE_FADE ? s9u_tone_fade[S9U_TONE_SEG - 1 - i] : 32768;
  return (int16_t)((int32_t)s9u_tone_sin[i % S9U_TONE_PER] * g / 32768);
}
static inline int16_t s9u_tone_rd16(const uint8_t *p) {return (int16_t)(uint16_t)(p[0] | p[1] << 8);}
/* the guard, before every WRITE: each sample of the slot as it reads back from the buffer is |x| <= 328 and equals the table; the
 * non-zero frames of this sequence stay <= 48000 and each amplifier's non-zero frames in the run <= 57600 (1.2 s). Else nothing is
 * sent: -65 (level / table / sequence) or -66 (time); the reason goes to tst bits 12..15: 1 level, 2 table, 3 sequence, 4 time. */
static inline int s9u_tone_guard(const S9uAmpOps *o, S9uAmpRes *r, uint32_t at, uint32_t f0, uint32_t nf) {
  uint32_t nz = 0, nl = 0, nr = 0;
  for (uint32_t j = 0; j < nf; ++j) {
    int16_t x[2];
    for (unsigned c = 0; c < 2; ++c) {
      x[c] = s9u_tone_rd16(o->shm + at + 4u * j + 2u * c);
      if (x[c] > S9U_TONE_PEAK || x[c] < -S9U_TONE_PEAK) {r->tst = (r->tst & ~0xf000u) | 1u << 12; return S9U_AMP_ST_PLAY_GUARD;}
      if (x[c] != s9u_tone_at(f0 + j, c)) {r->tst = (r->tst & ~0xf000u) | 2u << 12; return S9U_AMP_ST_PLAY_GUARD;}
    }
    nz += x[0] || x[1]; nl += x[0] != 0; nr += x[1] != 0;
  }
  if (r->tnzp + nz > S9U_TONE_NZ_MAX) {r->tst = (r->tst & ~0xf000u) | 3u << 12; return S9U_AMP_ST_PLAY_GUARD;}
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a)
    if (r->tnza[a] + (a < 2 ? nl : nr) > S9U_TONE_AMP_MAX) {r->tst = (r->tst & ~0xf000u) | 4u << 12; return S9U_AMP_ST_TONE_TIME;}
  r->tnzp += nz;
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) r->tnza[a] += a < 2 ? nl : nr;
  return 0;
}
/* one asynchronous WRITE of frames f0 .. f0 + 1199 from slot (filled from the table, then the guard) */
static inline int s9u_tone_write(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *tk, uint32_t f0, unsigned slot) {
  const uint32_t at = S9U_AMP_SHM_PLAY + slot * S9U_TONE_WR_FRAMES * 4u;
  for (uint32_t j = 0; j < S9U_TONE_WR_FRAMES; ++j)
    for (unsigned c = 0; c < 2; ++c) {
      const uint16_t v = (uint16_t)s9u_tone_at(f0 + j, c);
      o->shm[at + 4u * j + 2u * c] = (uint8_t)v; o->shm[at + 4u * j + 2u * c + 1u] = (uint8_t)(v >> 8);
    }
  const int e = s9u_tone_guard(o, r, at, f0, S9U_TONE_WR_FRAMES);
  if (e) {s9u_amp_all_off(o, r); return e;}
  __atomic_thread_fence(__ATOMIC_SEQ_CST);   /* the slot reaches memory before the DSP is told */
  const uint32_t n = ar_write(b, cap, S9U_AMP_PORT, (*tk)++, o->shm_dsp + at, r->maph, S9U_TONE_WR_FRAMES * 4u);
  if (!n || o->send(o->pw->ctx, b, n)) {s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
  r->tws++;
  return 0;
}
/* the limit with two transmitting amps: channel 0 = aL's slot, 1 = aR's; channels in mask, limits l0 / l1 */
static inline int s9u_tone_lim(const S9uAmpOps *o, S9uAmpRes *r, unsigned aL, unsigned aR, const int16_t *x, uint32_t n, unsigned mask,
                               uint32_t l0, uint32_t l1) {
  for (uint32_t i = 0; i < n; ++i) {
    const unsigned c = i & 1u;
    if (!(mask >> c & 1u)) continue;
    const uint32_t v = (uint32_t)(x[i] < 0 ? -x[i] : x[i]);
    if (v > (c ? l1 : l0)) return s9u_amp_trip(o, r, c ? aR : aL, x, n, i / 2, c, v);
  }
  return 0;
}
/* a 2400-frame block (settle or count), channels in mask bounded at 3277 */
static inline int s9u_tone_blk(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned aL,
                               unsigned aR, unsigned mask, S9uAmpAcc *acc) {
  for (unsigned c = 0; c < 2; ++c) {acc->sum[c] = 0; acc->sq[c] = 0; acc->lo[c] = 32767; acc->hi[c] = -32768; acc->pk[c] = 0;}
  acc->k = 0;
  int e = 0;
  for (unsigned i = 0; i < S9U_AMP_RD_MAX && acc->k < S9U_AMP_BLK_FRAMES; ++i) {
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, acc->k, &x, &n))) return e;
    if ((e = s9u_tone_lim(o, r, aL, aR, x, n, mask, S9U_AMP_MON_LIMIT, S9U_AMP_MON_LIMIT))) return e;
    for (uint32_t j = 0; j < n; ++j) {
      const unsigned c = j & 1u; const int32_t v = x[j];
      acc->sum[c] += v; acc->sq[c] += (uint64_t)((int64_t)v * v);
      if (v < acc->lo[c]) acc->lo[c] = v;
      if (v > acc->hi[c]) acc->hi[c] = v;
      const uint32_t m = (uint32_t)(v < 0 ? -v : v);
      if (m > acc->pk[c]) acc->pk[c] = m;
    }
    acc->k += n / 2;
  }
  if (acc->k < S9U_AMP_BLK_FRAMES) {r->rx = 7; return S9U_AMP_ST_SHM;}
  return 0;
}
/* the drain after channel cs left VDD_BATTMON (mean bm, spread bsp): as s9u_amp_drain on that channel; the other channel bounded at
 * 3277 when ob (IMON), not when it now carries VDD_BATTMON */
static inline int s9u_tone_drain(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned aL,
                                 unsigned aR, unsigned cs, int32_t bm, uint32_t bsp, unsigned ob, uint32_t *dd, uint32_t *dl) {
  uint32_t tol = S9U_AMP_RES_K * bsp;
  if (tol < S9U_AMP_RES_MIN) tol = S9U_AMP_RES_MIN;
  if (tol > S9U_AMP_RES_MAX) tol = S9U_AMP_RES_MAX;
  uint32_t k = 0, last = 0, odd = 0;
  int e = 0;
  r->cw = 3;
  for (unsigned i = 0; i < S9U_AMP_DRAIN_RD; ++i) {
    const uint32_t need = last + S9U_AMP_DRAIN_MARGIN > S9U_AMP_DRAIN_MIN ? last + S9U_AMP_DRAIN_MARGIN : S9U_AMP_DRAIN_MIN;
    if (k >= need) break;
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, k, &x, &n))) {*dd = k; return e;}
    if (ob && (e = s9u_tone_lim(o, r, aL, aR, x, n, 1u << (cs ^ 1u), S9U_AMP_MON_LIMIT, S9U_AMP_MON_LIMIT))) {*dd = k; return e;}
    for (uint32_t j = cs; j < n; j += 2) {
      const int32_t v = x[j], d = v - bm;
      const uint32_t m = (uint32_t)(v < 0 ? -v : v), ad = (uint32_t)(d < 0 ? -d : d);
      if (ad <= tol) last = k + j / 2 + 1;
      else if (m > S9U_AMP_MON_LIMIT && ++odd > S9U_AMP_ODD_MAX) {*dd = k + j / 2; *dl = last; return s9u_amp_trip(o, r, cs ? aR : aL, x, n, j / 2, cs, m);}
    }
    k += n / 2;
    if (k >= S9U_AMP_DRAIN_MAX) break;
  }
  *dd = k; *dl = last;
  const uint32_t need = last + S9U_AMP_DRAIN_MARGIN > S9U_AMP_DRAIN_MIN ? last + S9U_AMP_DRAIN_MARGIN : S9U_AMP_DRAIN_MIN;
  if (k < need || need > S9U_AMP_DRAIN_MAX) {s9u_amp_all_off(o, r); return S9U_AMP_ST_DRAIN;}
  return 0;
}
static inline uint32_t s9u_tone_ld(const volatile uint32_t *p) {return __atomic_load_n(p, __ATOMIC_ACQUIRE);}
/* the limit of channel c from its measured peak e: min(4 e, 3277), not under 20 x the B4b96 IMON floor peak of its amp, never over 3277 */
static inline uint32_t s9u_tone_limit_of(uint32_t e, uint32_t fpk) {
  uint32_t l = S9U_TONE_LIM_K * e;
  if (l > S9U_AMP_MON_LIMIT) l = S9U_AMP_MON_LIMIT;
  if (l < S9U_TONE_FLOOR_K * fpk) l = S9U_TONE_FLOOR_K * fpk;
  if (l > S9U_AMP_MON_LIMIT) l = S9U_AMP_MON_LIMIT;
  return l;
}
/* one sequence of pass p: WRITEs from the table kept 4 ahead, READs at the same time; every sample bounded (3277 until the channel's
 * own estimate, then its limit), statistics per segment core, Goertzel in the tone segments; then every WRITE done */
static inline int s9u_tone_seq(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned p,
                               unsigned aL, unsigned aR) {
  int64_t s1[12], s2[12]; uint64_t sq[10]; uint32_t pk[10];
  for (unsigned i = 0; i < 12; ++i) {s1[i] = 0; s2[i] = 0;}
  for (unsigned i = 0; i < 10; ++i) {sq[i] = 0; pk[i] = 0;}
  int e = 0;
  uint32_t tk = S9U_TONE_TOKEN0 + (p << 16), wf = 0, sent = 0, k = 0, emax[2] = {0, 0}, lim[2] = {S9U_AMP_MON_LIMIT, S9U_AMP_MON_LIMIT};
  unsigned done_e[2] = {0, 0};
  const uint32_t fpk[2] = {s9u_tone_b96_ip[aL], s9u_tone_b96_ip[aR]};
  const uint32_t d0 = s9u_tone_ld(&o->box->wdn), b0 = s9u_tone_ld(&o->box->wdbad);
  uint32_t last = 0, t_prog = o->pw->now(o->pw->ctx), lat = 0xffffffffu, t_chk = t_prog;
  r->tnzp = 0;
  for (unsigned i = 0; k < S9U_TONE_FRAMES + S9U_TONE_TAIL; ++i) {
    r->cw = 6;
    if (i >= S9U_TONE_RD_MAX) {r->rx = 7; s9u_amp_all_off(o, r); return S9U_AMP_ST_SHM;}
    const uint32_t dn = s9u_tone_ld(&o->box->wdn) - d0;
    if (s9u_tone_ld(&o->box->wdbad) != b0) {r->twbad = s9u_tone_ld(&o->box->wdbad) - b0; s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
    if (wf && wf < S9U_TONE_FRAMES && dn >= sent) r->tun++;   /* the queue ran empty inside the sequence */
    while (wf < S9U_TONE_FRAMES && sent - dn < S9U_TONE_INFLIGHT) {
      if ((e = s9u_tone_write(o, r, b, cap, &tk, wf, sent % S9U_TONE_SLOTS))) return e;
      wf += S9U_TONE_WR_FRAMES; sent++;
    }
    const uint32_t now = o->pw->now(o->pw->ctx);
    if (now - t_chk >= S9U_TONE_CHK_US) {   /* every second, as the hold: GLOBAL_EN, lock, no error flag on every amp */
      t_chk = now;
      if ((e = s9u_amp_check(o, r, 1))) {s9u_amp_all_off(o, r); return e;}
    }
    if (dn != last) {last = dn; t_prog = now;}
    else if (sent > dn && now - t_prog > S9U_TONE_STALL_US) {s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, k, &x, &n))) {s9u_amp_all_off(o, r); return e;}
    for (uint32_t j = 0; j < n; ++j) {
      const unsigned c = j & 1u; const uint32_t q = k + j / 2; const int32_t v = x[j];
      const uint32_t m = (uint32_t)(v < 0 ? -v : v);
      if (m > lim[c]) return s9u_amp_trip(o, r, c ? aR : aL, x, n, j / 2, c, m);
      /* onset of the tone on channel c inside its own segment (latency up to 200 ms): above max(64, 4 x the B4b96 floor peak). E = the
       * peak of channel 0 over the 10 ms from its onset (the end of the fade-in: the measured expected peak); from then on both
       * channels are bounded at min(4 E, 3277), never under 20 x their floor peak. Channel 1's own first 10 ms peak is recorded. */
      const uint32_t ts = c ? 3u * S9U_TONE_SEG : S9U_TONE_SEG;
      const uint32_t on_th = S9U_TONE_ONSET_MIN > 4u * fpk[c] ? S9U_TONE_ONSET_MIN : 4u * fpk[c];
      if (!r->tp[p].on[c] && !done_e[c] && q >= ts && q < ts + S9U_TONE_SEG + S9U_TONE_LAT_MAX && m > on_th) r->tp[p].on[c] = q + 1;
      if (!done_e[c]) {
        if (r->tp[p].on[c] && m > emax[c]) emax[c] = m;
        if ((r->tp[p].on[c] && q + 1 >= r->tp[p].on[c] + S9U_TONE_EST - 1) || q + 1 >= ts + S9U_TONE_SEG + S9U_TONE_LAT_MAX) {
          done_e[c] = 1; r->tp[p].e[c] = emax[c];
          if (!c) {lim[0] = r->tp[p].lim[0] = s9u_tone_limit_of(emax[0], fpk[0]); lim[1] = r->tp[p].lim[1] = s9u_tone_limit_of(emax[0], fpk[1]);}
        }
      }
      /* the latency L: the left onset - the left segment start (capped at 200 ms), or 200 ms when none by then; the segment cores are
       * taken L frames late (segment 0 needs none: it is all before any tone) */
      if (lat == 0xffffffffu && r->tp[p].on[0] && r->tp[p].on[0] - 1u - S9U_TONE_SEG <= S9U_TONE_LAT_MAX) lat = r->tp[p].on[0] - 1u - S9U_TONE_SEG;
      if (lat == 0xffffffffu && q >= S9U_TONE_SEG + S9U_TONE_LAT_MAX) lat = S9U_TONE_LAT_MAX;
      const uint32_t qs = q < S9U_TONE_SEG ? q : lat == 0xffffffffu || q < S9U_TONE_SEG + lat ? 0xffffffffu : q - lat;
      const uint32_t w = qs / S9U_TONE_SEG, i2 = qs % S9U_TONE_SEG;
      if (qs != 0xffffffffu && w < S9U_TONE_NSEG && i2 >= S9U_TONE_GUARD && i2 < S9U_TONE_SEG - S9U_TONE_GUARD) {
        const unsigned s = 2u * w + c;
        sq[s] += (uint64_t)((int64_t)v * v);
        if (m > pk[s]) pk[s] = m;
        if (w == 1 || w == 3) {
          const int64_t u = v > 4096 ? 4096 : v < -4096 ? -4096 : v;
          for (unsigned f = 0; f < 3; ++f) {
            const unsigned g = 6u * (w == 3) + 3u * c + f;
            const int64_t y = u + ((int64_t)s9u_tone_gq[f] * s1[g]) / 1073741824 - s2[g];
            s2[g] = s1[g]; s1[g] = y;
          }
        }
      }
    }
    k += n / 2;
  }
  for (unsigned i = 0; i < S9U_TONE_END_RD && s9u_tone_ld(&o->box->wdn) - d0 < sent; ++i) {   /* the last WRITEs still out: their answers */
    r->cw = 7;
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, k, &x, &n))) {s9u_amp_all_off(o, r); return e;}
    if ((e = s9u_tone_lim(o, r, aL, aR, x, n, 3u, lim[0], lim[1]))) return e;
    k += n / 2;
  }
  for (uint32_t i = 0; i < S9U_TONE_SLOTS * S9U_TONE_WR_FRAMES * 4u; ++i) o->shm[S9U_AMP_SHM_PLAY + i] = 0;   /* all WRITEs done: slots back to zero */
  r->twd += s9u_tone_ld(&o->box->wdn) - d0;
  r->tp[p].lat = lat;
  if (s9u_tone_ld(&o->box->wdn) - d0 < sent || s9u_tone_ld(&o->box->wdbad) != b0) {s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
  const uint64_t nc = S9U_TONE_SEG - 2u * S9U_TONE_GUARD;
  for (unsigned s = 0; s < 10; ++s) {r->tp[p].rms[s] = s9u_amp_isqrt(sq[s] / nc); r->tp[p].pk[s] = pk[s];}
  for (unsigned g = 0; g < 12; ++g) {
    const int64_t a = s1[g], c2 = s2[g], ca = ((int64_t)s9u_tone_gq[g % 3] * a) / 1073741824;
    const int64_t pw = a * a + c2 * c2 - ca * c2;
    r->tp[p].g[g] = (uint32_t)(32u * (uint64_t)s9u_amp_isqrt(pw > 0 ? (uint64_t)pw : 0u) / nc);
  }
  return 0;
}
/* level 6: per pass p (0, 1) the left amp p in slot 0 and the right amp 2 + p in slot 1. The slots are proven with VDD_BATTMON (slot 0
 * from aL, then slot 1 from aR, each drained after), then both carry IMON, the floor is read, the sequence plays, everything goes back
 * to Ubuntu's values and the fault check runs. */
/* audio6b: the pass prefix (shared with level 7): both slots proven with VDD_BATTMON and drained, both on IMON, the floor read */
static inline int s9u_tone_slots(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned p,
                                 unsigned aL, unsigned aR) {
  int e = 0;
  S9uAmpAcc acc;
  {
    r->tst = (r->tst & 0xfu) | (p + 1u) << 4 | 1u << 8;
    r->monon |= 1u << aL | 1u << aR;
    if ((e = s9u_amp_wv(o, r, aL, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_MON)) || (e = s9u_amp_wv(o, r, aL, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_BATTMON)) ||
        (e = s9u_amp_wv(o, r, aL, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_TX16)) || (e = s9u_amp_wv(o, r, aL, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL16)) ||
        (e = s9u_amp_wv(o, r, aL, S9U_AMP_R_ASP_EN1, S9U_AMP_RX1_EN | S9U_AMP_TX1_EN))) return e;
    if ((e = s9u_amp_wv(o, r, aR, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_MON)) || (e = s9u_amp_wv(o, r, aR, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_TX16)) ||
        (e = s9u_amp_wv(o, r, aR, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL16)) || (e = s9u_amp_wv(o, r, aR, S9U_AMP_R_ASP_EN1, S9U_AMP_RX2_EN | S9U_AMP_TX2_EN))) return e;
    o->pw->wait(o->pw->ctx, 20000);
    /* slot 0: aL's VDD_BATTMON, slot 1 aR's IMON at rest */
    int32_t m0 = 0, m1 = 0; uint32_t sp0 = 0, sp1 = 0, q = 0, pk = 0;
    for (unsigned w = 0; w < 2; ++w) {r->cw = 1 + w; if ((e = s9u_tone_blk(o, r, b, cap, token, md, aL, aR, 2u, &acc))) return e;}
    s9u_amp_accst(&acc, 0, &m0, &sp0, &q, &pk); s9u_amp_accst(&acc, 1, &m1, &sp1, &q, &pk);
    uint32_t a0 = (uint32_t)(m0 < 0 ? -m0 : m0), a1 = (uint32_t)(m1 < 0 ? -m1 : m1);
    r->tp[p].bm[0] = m0;
    if (!(a0 >= S9U_AMP_BM_MIN && a0 >= 4u * a1)) {r->bch = 0xffu | (aL + 1) << 8; return S9U_AMP_ST_MON_MAP;}
    /* slot 0 to IMON, slot 1 to aR's VDD_BATTMON; drain slot 0's residue */
    if ((e = s9u_amp_wv(o, r, aL, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_IMON)) || (e = s9u_amp_wv(o, r, aR, S9U_AMP_R_ASPTX2, S9U_AMP_SRC_BATTMON))) return e;
    o->pw->wait(o->pw->ctx, 20000);
    r->tst = (r->tst & ~0xf00u) | 2u << 8;
    if ((e = s9u_tone_drain(o, r, b, cap, token, md, aL, aR, 0, m0, sp0, 0, &r->tp[p].dd[0], &r->tp[p].dl[0]))) return e;
    for (unsigned w = 0; w < 2; ++w) {r->cw = 1 + w; if ((e = s9u_tone_blk(o, r, b, cap, token, md, aL, aR, 1u, &acc))) return e;}
    s9u_amp_accst(&acc, 0, &m0, &sp0, &q, &pk); s9u_amp_accst(&acc, 1, &m1, &sp1, &q, &pk);
    a0 = (uint32_t)(m0 < 0 ? -m0 : m0); a1 = (uint32_t)(m1 < 0 ? -m1 : m1);
    r->tp[p].bm[1] = m1;
    if (!(a1 >= S9U_AMP_BM_MIN && a1 >= 4u * a0)) {r->bch = 0xfeu | (aR + 1) << 8; return S9U_AMP_ST_MON_MAP;}
    /* slot 1 back to IMON; drain its residue; both channels bounded from here on */
    if ((e = s9u_amp_wv(o, r, aR, S9U_AMP_R_ASPTX2, S9U_AMP_SRC_IMON))) return e;
    o->pw->wait(o->pw->ctx, 20000);
    if ((e = s9u_tone_drain(o, r, b, cap, token, md, aL, aR, 1, m1, sp1, 1, &r->tp[p].dd[1], &r->tp[p].dl[1]))) return e;
    r->cw = 2;
    if ((e = s9u_tone_blk(o, r, b, cap, token, md, aL, aR, 3u, &acc))) return e;
    s9u_amp_accst(&acc, 0, &m0, &sp0, &r->tp[p].fr[0], &r->tp[p].fp[0]); s9u_amp_accst(&acc, 1, &m1, &sp1, &r->tp[p].fr[1], &r->tp[p].fp[1]);
  }
  return 0;
}
static inline int s9u_tone(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token) {
  int e = 0;
  const unsigned md = (r->ra & 0xfu) == 1u;
  for (unsigned p = 0; p < S9U_TONE_PASSES; ++p) {
    const unsigned aL = p, aR = 2u + p;
    if ((e = s9u_tone_slots(o, r, b, cap, token, md, p, aL, aR))) return e;
    r->tst = (r->tst & ~0xf00u) | 3u << 8;
    if ((e = s9u_tone_seq(o, r, b, cap, token, md, p, aL, aR))) return e;
    r->tst = (r->tst & ~0xf00u) | 4u << 8;
    if ((e = s9u_amp_wv(o, r, aL, S9U_AMP_R_ASP_EN1, S9U_AMP_RX1_EN)) || (e = s9u_amp_wv(o, r, aR, S9U_AMP_R_ASP_EN1, S9U_AMP_RX2_EN))) return e;
    for (unsigned j = 0; j < 2; ++j) {
      const unsigned a = j ? aR : aL;
      if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_IDLE)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_VMON)) ||
          (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_UB)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL_UB))) return e;
    }
    r->monon &= ~(1u << aL | 1u << aR);
    if ((e = s9u_amp_check(o, r, 1))) return e;
    r->tst = (r->tst & ~0xfu) | (p + 1u);
  }
  return 0;
}
static inline int s9u_amp_body(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token) {
  int e = s9u_audpw_reads(o->pw, &r->pw);   /* OTP_BOOT_DONE, DEVID, no fault (B4b88) */
  if (e) return e;
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    uint32_t v = 0;
    if ((e = s9u_amp_rd(o, a, S9U_AMP_R_EINT4, &v)) || (e = s9u_amp_w(o, r, a, S9U_AMP_R_EINT4, v & 3u, 1))) return e;   /* mainline clears OTP_BOOT_DONE | OTP_BUSY */
    for (unsigned i = 0; i < 19; ++i) if ((e = s9u_amp_w(o, r, a, s9u_amp_patch[i].reg, s9u_amp_patch[i].value, 0))) return e;
    for (unsigned i = 4; i < 19; ++i) {   /* final value of every non-key patch register */
      const uint32_t reg = s9u_amp_patch[i].reg;
      if (reg == 0x40 || reg == 0x44) continue;
      uint32_t want = 0;
      for (unsigned j = 0; j < 19; ++j) if (s9u_amp_patch[j].reg == reg) want = s9u_amp_patch[j].value;
      if ((e = s9u_amp_rd(o, a, reg, &v))) return e;
      if (v != want) {r->mism++; r->mreg = a << 24 | reg; r->mval = v; return S9U_AMP_ST_READBACK;}
    }
  }
  r->reached = S9U_AMP_ST_PATCHED;
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    for (unsigned i = 0; i < 57; ++i) if ((e = s9u_amp_wv(o, r, a, s9u_amp_ubuntu[i].reg, s9u_amp_ubuntu[i].value))) return e;
    uint32_t v = 0;
    if ((e = s9u_amp_rd(o, a, S9U_AMP_R_REFCLK, &v))) return e;
    if (v != S9U_AMP_REFCLK_POR) {r->mism++; r->mreg = a << 24 | S9U_AMP_R_REFCLK; r->mval = v; return S9U_AMP_ST_READBACK;}
    for (unsigned i = 0; i < 5; ++i) if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_REFCLK, s9u_amp_pll[i]))) return e;
    if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_DACPCM1, a < 2 ? S9U_AMP_SRC_RX1 : S9U_AMP_SRC_RX2))) return e;
  }
  r->reached = S9U_AMP_ST_CONFIGURED;
  if (o->level == S9U_AMP_LV_CFG) return s9u_amp_cfg_state(o, r);   /* level 3a ends here: no pins, PRM, graph, ASP or GLOBAL_EN */
  for (unsigned i = 0; i < S9U_AMP_NPIN; ++i) {
    o->pw->wr(o->pw->ctx, s9u_amp_i2s_pins[i], 4, (s9u_amp_i2s_cfg[i] >> 9 & 1u) ? 2u : 0u);
    o->pw->wr(o->pw->ctx, s9u_amp_i2s_pins[i], 0, s9u_amp_i2s_cfg[i]);
  }
  r->reached = S9U_AMP_ST_PINS_I2S;
  uint32_t st = 0;
  /* PRM's own command (mainline q6prm_vote_lpass_core_hw, Q6PRM_HW_CORE_ID_LPASS): Linux holds this vote while the card is up (clk_summary
   * LPASS_HW_MACRO enable 2). Held through the graph, released in the teardown. A refusal is recorded, not a stop. */
  r->reached = S9U_AMP_ST_PRM;
  r->prmsent = 1;   /* B4b91: released whenever sent; a lost answer may hide a held vote */
  if (s9u_amp_cmd(o, b, ar_prm_vote(b, cap, S9U_AMP_PORT, ++*token, AR_HW_MACRO, 1), AR_OP_PRM_REQUEST, &st)) r->prmbad = 1;
  else r->voted = 1;
  r->prm = (r->prm & ~0xffu) | (st & 0xffu);
  r->graph = 0xffffffu;
  static const uint32_t ops[4] = {AR_OP_GRAPH_OPEN, AR_OP_SET_CFG, AR_OP_GRAPH_PREPARE, AR_OP_GRAPH_START};
  if (S9U_AMP_DATA(o)) {   /* audio5a: map, four subgraphs, then two zero buffers before the pads are read */
    if ((e = s9u_amp_graphs5(o, r, b, cap, token))) return e;
    r->reached = S9U_AMP_ST_STARTED;
    for (unsigned i = 0; i < 2; ++i) if ((e = s9u_amp_zw(o, r, b, cap, token))) return e;
    unsigned md = 0;   /* audio5a2: which READ works, while GLOBAL_EN is 0 on every amp (A3 restarts the capture stream) */
    if ((e = s9u_amp_probe(o, r, b, cap, token, &md))) return e;
  }
  for (unsigned i = 0; i < 4 && !S9U_AMP_DATA(o); ++i) {
    if (i == 3) {uint32_t q[4]; s9u_amp_pads(o, 1024, q); r->pre[0] = q[0]; r->pre[1] = q[3]; r->pre[2] = q[1] | q[2] << 16;}   /* before start */
    uint32_t n = i == 0 ? s9u_amp_open(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_SG, S9U_AMP_IID)
               : i == 1 ? s9u_amp_config(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_IID, S9U_AMP_INTF, S9U_AMP_SD_LINE, S9U_AMP_RATE, S9U_AMP_BITS, S9U_AMP_CH)
               : ar_graph_command(b, cap, S9U_AMP_PORT, ++*token, ops[i], S9U_AMP_SG);
    if (i == 0) r->reached = S9U_AMP_ST_GRAPH;   /* B4b91: once the open is sent the teardown closes it, answered or not (a lost answer
                                                  * may hide an opened graph; closing one that does not exist is refused and changes nothing) */
    const int ge = s9u_amp_cmd(o, b, n, ops[i], &st);
    r->graph = (r->graph & ~(0xfu << (4 * i))) | s9u_amp_nib(st) << (4 * i);
    if (ge) {r->gfail = (i + 1) | (st & 0xffu) << 8; return S9U_AMP_ST_GRAPH_FAIL;}
  }
  r->reached = S9U_AMP_ST_STARTED;
  {   /* the pads (inferred: the TLMM input bit follows the pad in function 1 too). BCLK/WS toggles are recorded; any toggle on a data
       * line (127 data0, 128 data1 = SD line mask 2) means the DSP is not sending zeros: stop before any amplifier enable. */
    uint32_t n[4];
    s9u_amp_pads(o, 4096, n);
    r->bck = n[0]; r->ws = n[3]; r->data = n[1] | n[2] << 16;
    if (n[1] || n[2]) return S9U_AMP_ST_DATA;
    if (!n[0] || !n[3]) return S9U_AMP_ST_NO_PADS;   /* the pads cannot be observed: silence unproven, no enable */
  }
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
    uint32_t v = 0;
    if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_BLOCK_EN2, S9U_AMP_ASP_EN | S9U_AMP_BLOCK_EN2_IDLE))) return e;
    if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_EN1, a < 2 ? S9U_AMP_RX1_EN : S9U_AMP_RX2_EN))) return e;
    static const uint32_t flags[3] = {S9U_AMP_R_EINT1, S9U_AMP_R_EINT3, S9U_AMP_R_EINT18};
    for (unsigned k = 0; k < 3; ++k) {
      if ((e = s9u_amp_rd(o, a, flags[k], &v))) return e;
      if (k == 0) r->e1clr |= v & S9U_AUDPW_ERR1;   /* a stale sticky error from power-up: cleared once, recorded */
      if ((e = s9u_amp_w(o, r, a, flags[k], v, 1))) return e;
    }
    if ((e = s9u_amp_rd(o, a, S9U_AMP_R_EINT1, &v))) return e;
    r->e1pre |= v & ~S9U_AUDPW_ERR1;
    uint32_t v18 = 0;
    if ((e = s9u_amp_rd(o, a, S9U_AMP_R_EINT18, &v18))) return e;
    if ((v & S9U_AUDPW_ERR1) || (v18 & S9U_AUDPW_ERR18)) {r->err1 |= v & S9U_AUDPW_ERR1; r->err18 |= v18 & S9U_AUDPW_ERR18; r->fault = (a + 1) | 4u << 8; return S9U_AMP_ST_FAULT;}
  }
  r->t_en = o->pw->now(o->pw->ctx) - r->pw.t0;
  r->reached = S9U_AMP_ST_ENABLED;   /* from here the teardown writes GLOBAL_EN 0 first */
  for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) if ((e = s9u_amp_w(o, r, a, S9U_AMP_R_GLOBAL_EN, 1, 0))) return e;
  o->pw->wait(o->pw->ctx, S9U_AMP_POST_EN_US);
  if ((e = s9u_amp_locked(o, r))) return e;
  if ((e = s9u_amp_check(o, r, 0))) return e;
  const uint32_t hold = o->level == S9U_AMP_LV_PLAY || o->level == S9U_AMP_LV_RAMP ? 0u : S9U_AMP_DATA(o) ? S9U_AMP_HOLD_MON_S : o->hold_s;   /* audio6b: no hold */
  for (uint32_t s = 0; s < hold; ++s) {
    o->pw->wait(o->pw->ctx, 1000000);
    r->samples++;
    if ((e = s9u_amp_check(o, r, 1))) return e;
    if (S9U_AMP_DATA(o) && (e = s9u_amp_zw(o, r, b, cap, token))) return e;   /* audio5a: keep the stream fed with zeros */
    r->okmask |= 1u << s;
    r->held = s + 1;
  }
  if (o->level == S9U_AMP_LV_TONE) return s9u_tone(o, r, b, cap, token);
  if (o->level == S9U_AMP_LV_PLAY) return s9u_tone_slots(o, r, b, cap, token, (r->ra & 0xfu) == 1u, 0, 0, 2);   /* audio6b: left amp 0, right amp 2 */
  if (o->level == S9U_AMP_LV_MON) return s9u_amp_mon(o, r, b, cap, token);
  return 0;
}
/* One TLMM register (pin * 0x1000 + reg, 4 bytes) inside a map of bytes. The kernel callbacks check every access with it. */
static inline int s9u_amp_tlmm_in(uint32_t bytes, unsigned pin, unsigned reg) {return (uint64_t)pin * 0x1000u + reg + 4u <= bytes;}
/* Every TLMM pin of this file (power 19/42/14, bus 8/9, I2S 126..129), CTL and IO registers, inside [0, bytes). */
static inline int s9u_amp_window_ok(uint32_t bytes) {
  static const unsigned pins[9] = {S9U_AUDPW_VDD, S9U_AUDPW_RST, S9U_AUDPW_IRQ, S9U_AUD_PIN_SDA, S9U_AUD_PIN_SCL, 126, 127, 128, 129};
  for (unsigned i = 0; i < 9; ++i) if (!s9u_amp_tlmm_in(bytes, pins[i], 4)) return 0;
  return 1;
}
/* Level 2: the GPR command path alone. TLMM reads only (already done by the caller: p0, i2s0), PRM request and release, the device
 * subgraph open, config and close (no prepare, no start: nothing reaches the pads). No amplifier power, no I2C, no TLMM write. */
static inline void s9u_amp_dsp(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, uint32_t *token) {
  uint32_t st = 0xff, s2 = 0xff;
  r->prmsent = 1;
  if (!s9u_amp_cmd(o, b, ar_prm_vote(b, cap, S9U_AMP_PORT, ++*token, AR_HW_MACRO, 1), AR_OP_PRM_REQUEST, &st)) r->voted = 1;
  else r->prmbad = 1;
  if (r->prmsent) (void)s9u_amp_cmd(o, b, ar_prm_vote(b, cap, S9U_AMP_PORT, ++*token, AR_HW_MACRO, 0), AR_OP_PRM_RELEASE, &s2);
  r->prm = (st & 0xffu) | (s2 & 0xffu) << 8;
  uint32_t so = 0xff, sc = 0xff, sx = 0xff;
  (void)s9u_amp_cmd(o, b, s9u_amp_open(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_SG, S9U_AMP_IID), AR_OP_GRAPH_OPEN, &so);
  if (!so) (void)s9u_amp_cmd(o, b, s9u_amp_config(b, cap, S9U_AMP_PORT, ++*token, S9U_AMP_IID, S9U_AMP_INTF, S9U_AMP_SD_LINE, S9U_AMP_RATE,
                                                    S9U_AMP_BITS, S9U_AMP_CH), AR_OP_SET_CFG, &sc);
  /* always close once the open was sent: a lost answer may hide an opened graph */
  (void)s9u_amp_cmd(o, b, ar_graph_command(b, cap, S9U_AMP_PORT, ++*token, AR_OP_GRAPH_CLOSE, S9U_AMP_SG), AR_OP_GRAPH_CLOSE, &sx);
  r->graph = s9u_amp_nib(so) | s9u_amp_nib(sc) << 4 | 0xffu << 8 | 0xfu << 16 | s9u_amp_nib(sx) << 20;
  for (unsigned i = 0; i < S9U_AMP_NPIN; ++i) r->i2s2[i] = s9u_audpw_word(o->pw, s9u_amp_i2s_pins[i]);
  r->st = S9U_AMP_ST_DSP_DONE;
}
/* audio6b: the run's two halves. live = the teardown is owed (the power step began); st / up / token carry over to it. */
typedef struct {uint32_t token; int st, up, live;} S9uAmpSess;
static inline void s9u_amp_start(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, S9uAmpSess *s) {
  const S9uAudPwOps *p = o->pw;
  static const unsigned P[3] = {S9U_AUDPW_VDD, S9U_AUDPW_RST, S9U_AUDPW_IRQ};
  s->token = S9U_AMP_TOKEN0; s->st = 0; s->up = 0; s->live = 0;
  uint32_t token = S9U_AMP_TOKEN0;
  r->pw.t0 = p->now(p->ctx);
  if (!s9u_amp_window_ok(o->tlmm_bytes)) {r->st = S9U_AMP_ST_WINDOW; return;}
  if (o->level != S9U_AMP_LV_DSP && o->level != S9U_AMP_LV_FULL && o->level != S9U_AMP_LV_CFG && o->level != S9U_AMP_LV_MON &&
      o->level != S9U_AMP_LV_TONE && o->level != S9U_AMP_LV_PLAY && o->level != S9U_AMP_LV_RAMP) {r->st = S9U_AMP_ST_LEVEL; return;}
  if (S9U_AMP_DATA(o) && (!o->shm || !o->box || o->shm_bytes < S9U_AMP_SHM_BYTES)) {r->st = S9U_AMP_ST_NO_SHM; return;}
  if (S9U_AMP_ASYNC(o) && !o->send) {r->st = S9U_AMP_ST_NO_SHM; return;}
  for (unsigned i = 0; i < 3; ++i) r->pw.p0[i] = s9u_audpw_word(p, P[i]);
  for (unsigned i = 0; i < S9U_AMP_NPIN; ++i) r->i2s0[i] = s9u_audpw_word(p, s9u_amp_i2s_pins[i]);
  r->pw.plan = s9u_audpw_plan(r->pw.p0[0], r->pw.p0[1], r->pw.p0[2]);
  if (o->level == S9U_AMP_LV_DSP) {s9u_amp_dsp(o, r, b, cap, &token); s->token = token; return;}
  if (o->level == S9U_AMP_LV_CFG) {r->graph = 0xffffffu; r->prm = 0xffffu;}   /* level 3a sends no command */
  if (S9U_AMP_DATA(o)) {r->g5[0] = r->g5[1] = r->g5[2] = 0xffffffu; r->mapst = 0xffffu; r->bch = 0xffu; r->ra = 0xfu;}
  if (r->pw.plan != S9U_AUDPW_PL_OFF) {r->st = S9U_AMP_ST_PLAN; return;}   /* only our own power cycle (B4b88's plan OFF) */
  for (unsigned i = 0; i < S9U_AMP_NPIN; ++i) if (!s9u_amp_i2s_idle(r->i2s0[i])) {r->st = S9U_AMP_ST_I2S_PINS; return;}   /* before any write */
  int st = p->open(p->ctx), up = 0;
  s->live = 1;
  if (!st) {
    up = 1;
    s9u_audpw_drive(p, S9U_AUDPW_RST, 0);
    s9u_audpw_drive(p, S9U_AUDPW_VDD, 1); s9u_audpw_mark(p, &r->pw, 0);
    p->wait(p->ctx, S9U_AUDPW_VDD_US);
    if (!s9u_audpw_in(s9u_audpw_word(p, S9U_AUDPW_VDD))) st = S9U_AUDPW_ST_HIGH;
    else {s9u_audpw_drive(p, S9U_AUDPW_RST, 1); s9u_audpw_mark(p, &r->pw, 1); p->wait(p->ctx, S9U_AUDPW_RESET_US);}
    for (unsigned i = 0; i < 3; ++i) r->pw.p1[i] = s9u_audpw_word(p, P[i]);
    if (!st && (!s9u_audpw_in(r->pw.p1[0]) || !s9u_audpw_in(r->pw.p1[1]))) st = S9U_AUDPW_ST_HIGH;
    if (!st) st = p->attach(p->ctx);
    if (!st) {r->reached = S9U_AMP_ST_POWER; st = s9u_amp_body(o, r, b, cap, &token);}
  }
  s->token = token; s->st = st; s->up = up;
}
static inline void s9u_amp_stop(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap, S9uAmpSess *s) {
  if (!s->live) return;
  s->live = 0;
  const S9uAudPwOps *p = o->pw;
  static const unsigned P[3] = {S9U_AUDPW_VDD, S9U_AUDPW_RST, S9U_AUDPW_IRQ};
  uint32_t token = s->token;
  int st = s->st;
  const int up = s->up;
  /* teardown, in reverse of what was reached */
  const uint32_t on_at = p->now(p->ctx);
  if (r->reached >= S9U_AMP_ST_ENABLED) {
    p->wait(p->ctx, S9U_AMP_PRE_DIS_US);
    s9u_amp_all_off(o, r);
    r->t_on = on_at - r->pw.t0 - r->t_en;
    if (o->level == S9U_AMP_LV_PLAY || o->level == S9U_AMP_LV_RAMP) {   /* audio6b: GLOBAL_EN read back 0 on every amp (a failed read counts as still on) */
      r->geoff = 0;
      for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {uint32_t g = 1; if (s9u_amp_rd(o, a, S9U_AMP_R_GLOBAL_EN, &g) || (g & 1u)) r->geoff |= 1u << a;}
    }
  }
  if (r->reached >= S9U_AMP_ST_CONFIGURED && o->level != S9U_AMP_LV_CFG)   /* level 3a never sets ASP: nothing to undo, no ASP write */
    for (unsigned a = 0; a < S9U_AUDPW_AMPS; ++a) {
      (void)s9u_amp_w(o, r, a, S9U_AMP_R_ASP_EN1, 0, 0);
      (void)s9u_amp_w(o, r, a, S9U_AMP_R_BLOCK_EN2, S9U_AMP_BLOCK_EN2_IDLE, 0);
      if (S9U_AMP_DATA(o)) {   /* audio5a: monitors off and the ASP format back to Ubuntu's, on every amp */
        if (S9U_AMP_ASYNC(o)) (void)s9u_amp_w(o, r, a, S9U_AMP_R_ASPTX2, S9U_AMP_SRC_IMON, 0);   /* audio5b: Ubuntu's ASPTX2 (audio6b: level 7 too) */
        (void)s9u_amp_w(o, r, a, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_IDLE, 0); (void)s9u_amp_w(o, r, a, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_VMON, 0);
        (void)s9u_amp_w(o, r, a, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_UB, 0); (void)s9u_amp_w(o, r, a, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL_UB, 0);
      }
    }
  if (S9U_AMP_DATA(o)) {
    r->monon = 0;
    for (unsigned j = 0; j < 2; ++j)   /* stop every subgraph whose open was sent, streams first; then close them in the same order */
      for (unsigned k = 4; k-- > 0;) {
        if (!(r->sgo >> k & 1u)) continue;
        const uint32_t sg = k == 0 ? S9U_AMP_SG : k == 1 ? S9U_AMP_SG_PLAY : k == 2 ? S9U_AMP_SG_TX : S9U_AMP_SG_CAP;
        const uint32_t op = j ? AR_OP_GRAPH_CLOSE : AR_OP_GRAPH_STOP;
        uint32_t sx = 0xff;
        (void)s9u_amp_cmd(o, b, ar_graph_command(b, cap, S9U_AMP_PORT, ++token, op, sg), op, &sx);
        s9u_amp_g5set(r, k, 4 + j, sx);
      }
    if (r->maph) {
      uint32_t su = 0xff;
      (void)s9u_amp_cmd(o, b, ar_unmap(b, cap, S9U_AMP_PORT, ++token, r->maph), AR_OP_MEM_UNMAP, &su);
      r->mapst = (r->mapst & 0xffu) | (su & 0xffu) << 8;
    }
  }
  if (r->reached >= S9U_AMP_ST_GRAPH && !S9U_AMP_DATA(o)) {
    uint32_t s1 = 0xff, s2 = 0xff;
    (void)s9u_amp_cmd(o, b, ar_graph_command(b, cap, S9U_AMP_PORT, ++token, AR_OP_GRAPH_STOP, S9U_AMP_SG), AR_OP_GRAPH_STOP, &s1);   /* also after a
     * start that was not answered; a stop of a graph that never ran is refused by the DSP and changes nothing */
    (void)s9u_amp_cmd(o, b, ar_graph_command(b, cap, S9U_AMP_PORT, ++token, AR_OP_GRAPH_CLOSE, S9U_AMP_SG), AR_OP_GRAPH_CLOSE, &s2);
    r->graph = (r->graph & 0xffffu) | s9u_amp_nib(s1) << 16 | s9u_amp_nib(s2) << 20;
  }
  {
    uint32_t s3 = 0xff;
    if (r->prmsent) (void)s9u_amp_cmd(o, b, ar_prm_vote(b, cap, S9U_AMP_PORT, ++token, AR_HW_MACRO, 0), AR_OP_PRM_RELEASE, &s3);
    r->prm = (r->prm & 0xffu) | (s3 & 0xffu) << 8;
  }
  if (r->reached >= S9U_AMP_ST_PINS_I2S)
    for (unsigned i = 0; i < S9U_AMP_NPIN; ++i) s9u_audpw_put(p, s9u_amp_i2s_pins[i], r->i2s0[i]);
  s9u_audpw_mark(p, &r->pw, 3);
  p->close(p->ctx);
  if (up) {
    s9u_audpw_drive(p, S9U_AUDPW_RST, 0); s9u_audpw_mark(p, &r->pw, 4);
    p->wait(p->ctx, S9U_AUDPW_OFF_US);
    s9u_audpw_put(p, S9U_AUDPW_RST, r->pw.p0[1]);
    s9u_audpw_drive(p, S9U_AUDPW_VDD, 0); s9u_audpw_mark(p, &r->pw, 5);
    p->wait(p->ctx, S9U_AUDPW_OFF_US);
    s9u_audpw_put(p, S9U_AUDPW_VDD, r->pw.p0[0]);
    p->wait(p->ctx, S9U_AUDPW_OFF_US);
  }
  for (unsigned i = 0; i < 3; ++i) r->pw.p2[i] = s9u_audpw_word(p, P[i]);
  uint32_t rs = up ? S9U_AUDPW_RS_OURS : 0u;
  if ((r->pw.p2[0] & 0xffffu) == (r->pw.p0[0] & 0xffffu)) rs |= S9U_AUDPW_RS_VCFG;
  if (s9u_audpw_out(r->pw.p2[0]) == s9u_audpw_out(r->pw.p0[0])) rs |= S9U_AUDPW_RS_VOUT;
  if (s9u_audpw_in(r->pw.p2[0]) == s9u_audpw_in(r->pw.p0[0])) rs |= S9U_AUDPW_RS_VIN;
  if ((r->pw.p2[1] & 0xffffu) == (r->pw.p0[1] & 0xffffu)) rs |= S9U_AUDPW_RS_RCFG;
  if (s9u_audpw_out(r->pw.p2[1]) == s9u_audpw_out(r->pw.p0[1])) rs |= S9U_AUDPW_RS_ROUT;
  if (s9u_audpw_in(r->pw.p2[1]) == s9u_audpw_in(r->pw.p0[1])) rs |= S9U_AUDPW_RS_RIN;
  for (unsigned i = 0; i < S9U_AMP_NPIN; ++i) {
    r->i2s2[i] = s9u_audpw_word(p, s9u_amp_i2s_pins[i]);
    if ((r->i2s2[i] & 0xffffu) == (r->i2s0[i] & 0xffffu)) rs |= 0x100u << i;   /* CTL as found */
  }
  r->rs = rs;
  if (!st && ((rs & S9U_AUDPW_RS_OK) != S9U_AUDPW_RS_OK || (rs & 0xf00u) != 0xf00u)) st = S9U_AMP_ST_RESTORE;
  r->st = st ? st : o->level == S9U_AMP_LV_CFG ? S9U_AMP_ST_CFG_DONE : S9U_AMP_ST_DONE;
}
static inline void s9u_amp_run(const S9uAmpOps *o, S9uAmpRes *r, uint8_t *b, uint32_t cap) {
  S9uAmpSess s;
  s9u_amp_start(o, r, b, cap, &s);
  s9u_amp_stop(o, r, b, cap, &s);
}
#endif
