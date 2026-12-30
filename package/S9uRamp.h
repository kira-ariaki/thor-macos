/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* audio7e (B4b104, mac-gpu/audio7e/NOTES.md): B4b103 passed level 2 on amps 0..2 and stopped in amp 3 level 2 proof, first READ (tw
 * 4000001, tf 39, tn 576), IMON -4096 (0xF000) then zeros: torn, but its low 14 bits are not zero. S9uAmp.h now takes the low 8 bits
 * zero and only READs 0 / 1 of a window; one drop per amp and level (r->trn_left set before each amp's slot, r->trn_k = the level),
 * 24 per run at most, every trigger value kept (r->trn_v[], r->trnm). Windows, tail, limits and the tone rules unchanged.
 * audio7d (B4b103, mac-gpu/audio7d/NOTES.md): B4b102 stopped again in amp 0 level 2 proof, first READ (tw 1000001, tf 111, tn 576), IMON
 * -16384 followed by zeros on both channels (B4b101: -32768, the same place). S9uAmp.h now puts a DSB after the zero fill and after
 * READ_DONE, and in the slot windows only (q->ph proof / drain / floor) arms the torn-READ rule: a sample over 3277 whose low 14 bits are zero,
 * on the READ's last non-zero frame, followed by at least 4 all-zero frames, makes the whole READ dropped (fault bits checked, GLOBAL_EN
 * stays). One such READ per level (r->trn_left = 1 at each level); a second one trips. Recorded: r->trn_n and the latest one's context.
 * Tone / tail windows, levels, caps, clip and the glitch rule unchanged.
 * audio7c (B4b102, mac-gpu/audio7c/NOTES.md): B4b101 stopped with MON_LIMIT (-60) in a slot window of amp 0 level 2, IMON = -32768, no tone
 * of that level sent (tnz 55156 = two levels exactly). Now: the phase of every stop (q->ph: 1 proof, 2 drain, 3 floor, 4 tone, 5 tail,
 * 6 judge, 7 unslot, 8 power-up / teardown), the stop's window word / frame / data_size and the tripped channel's samples at f-4..f+4
 * (r->tw tf tn tx[]); in the slot windows only (proof, drain, floor) one monitor sample exactly -32768 whose same-channel neighbours are both
 * under 4 x that channel's floor peak from the amp's previous level (S9uAmp.h s9u_amp_glitch; level 0: no floor yet, no rule) is a glitch:
 * the fault check runs and the slot (proof, drain, floor) is redone once for that amp and level (q->rr, q->rrm[a] bit k); a second glitch
 * there stops the ramp with S9U_AMP_ST_GLITCH (-68), locked. Every other sample over 3277 is a trip as before. Tone and tail windows: unchanged
 * (clip at |x| >= 32767, IMON bound), the CLIP stop now records the same context.
 * S9uRamp.h (audio7b, B4b101; mac-gpu/audio7b/NOTES.md 3): the level ramp, generated in the kernel. Pure C, host-tested (test/ramptest.inc
 * on amptest's fake). One run per boot, from the s9play thread while the playback engine is cold (S9uPlay.h untouched, its -20 dBFS
 * clamp unchanged this round). S9uAmp level 8 powers the four amplifiers up as level 7 (B4b88 power-up, mainline patch, Ubuntu set,
 * i2s0, PRM vote, four subgraphs, zero WRITEs, READ probe, GLOBAL_EN 1, lock and fault check), then the ladder:
 *   for each level k (-20, -16, -12, -8, -4, 0 dBFS: peak P_k = 32767 x 10^(L/20)), for each amp a (0, 1 left = RX1; 2, 3 right = RX2):
 *     the slot proof of level 5 (amp a alone transmits: TX1 = VDD_BATTMON proven on slot 0, then TX1 = VMON, drained; TX2 = IMON on slot 1,
 *     Ubuntu's value), the floor (VMON / IMON rms and peak at rest), then one sequence: 0.2 s silence, 0.3 s 1 kHz at P_k on a's side
 *     (10 ms fades; the other side zero), 0.3 s silence; then a's monitors back to Ubuntu's values and the fault check.
 *   A level is played only after all four amps passed the one below (q->kok). Any refusal stops the whole ramp at once: GLOBAL_EN 0 on
 *   all four, the S9uAmp teardown, lock; nothing louder follows in this boot.
 * Per sample of every capture (fail closed):
 *   clip: |VMON| or |IMON| >= 32767 (the 16-bit capture's end: the true value is unknown) -> S9U_RAMP_F_CLIP;
 *   IMON bound lim_k = min(9/5 P_k + 20 x max(floor peak, 8), cap_k), cap_k = min(4 x 1.2 x P_k, 32766) (B4b99's 4 x 1.2 x 3277 recomputed
 *   per level; from -13.6 dBFS on the cap is the 16-bit range and the clip rule carries it) -> S9U_AMP_ST_MON_LIMIT.
 * Per sequence (S9U_RAMP_FRAMES capture frames from its first READ; the tone lies inside for a latency up to 0.3 s): energy per channel
 * minus the floor's, rms over the tone length: ir (IMON), vr (VMON); peaks ip, vp. Judged:
 *   level 0: ir in 1050 .. 4200 (B4b99: IMON rms about 2100 at -20 dBFS, x 1/2 .. x 2) else S9U_RAMP_F_REF; vr >= max(64, 4 x VMON floor
 *   rms) else S9U_RAMP_F_VREF (VMON must respond to be checked);
 *   level k > 0: ir / P_k and vr / P_k each within 15 % of that amp's level 0 ratio, else S9U_RAMP_F_LIN.
 * Every WRITE slot is read back before it is sent: each sample equals the table for (k, side), |x| <= P_k <= S9U_RAMP_CEIL, k <= q->kok,
 * and each amp's non-zero frames stay <= S9U_RAMP_AMP_MAX (its own and its side-mate's sequences, 6 levels x 0.3 s x 2): else nothing
 * is sent. Sound: at most 24 sequences x 0.3 s = 7.2 s in all, 3.6 s per amp; 0 dBFS at most 2 x 0.3 s per amp. No microphone. */
#ifndef S9U_RAMP_H
#define S9U_RAMP_H
#include <stdint.h>
#include "S9uAmp.h"

enum {
  S9U_RAMP_STEPS = 6, S9U_RAMP_AMPS = 4,
  S9U_RAMP_P0 = 3277, S9U_RAMP_P1 = 5193, S9U_RAMP_P2 = 8231, S9U_RAMP_P3 = 13045, S9U_RAMP_P4 = 20675, S9U_RAMP_P5 = 32767,
  S9U_RAMP_CEIL = 32767,                  /* min(U, 0 dBFS) = 0 dBFS (audio7/NOTES.md 2: Ubuntu's 100 % reaches the ASP at 0 dBFS) */
  S9U_RAMP_LEAD = 9600, S9U_RAMP_TONE = 14400, S9U_RAMP_TAIL = 14400, S9U_RAMP_FRAMES = 38400, S9U_RAMP_FADE = 480,
  S9U_RAMP_AMP_MAX = 172800,              /* 2 x 6 x 14400: each amp plays in its own and its side-mate's sequences */
  S9U_RAMP_LIN_PCT = 15, S9U_RAMP_REF_LO = 1050, S9U_RAMP_REF_HI = 4200, S9U_RAMP_VMIN = 64,
  S9U_RAMP_CLIP = 32767, S9U_RAMP_LIM_MAX = 32766, S9U_RAMP_FLOOR_MIN = 8,
  S9U_RAMP_TOKEN0 = 0x300000,             /* >= S9U_TONE_TOKEN0: WRITE_DONE answers counted by the mailbox */
  S9U_RAMP_F_LIN = -80,                   /* a level's IMON or VMON per drive off level 0's by more than 15 % */
  S9U_RAMP_F_CLIP = -81,                  /* a VMON or IMON sample at the capture's end (|x| >= 32767) */
  S9U_RAMP_F_GUARD = -82,                 /* a WRITE slot not the table, above P_k or the ceiling, or a level not yet allowed: nothing sent */
  S9U_RAMP_F_TIME = -83,                  /* an amp would get more than S9U_RAMP_AMP_MAX non-zero frames: nothing sent */
  S9U_RAMP_F_REF = -84,                   /* level 0 IMON rms outside 1050 .. 4200 */
  S9U_RAMP_F_VREF = -85,                  /* level 0 VMON rms under max(64, 4 x its floor rms) */
  S9U_RAMP_F_UP = -86,                    /* the power-up did not reach the enabled state with a map */
  S9U_RAMP_F_RESTORE = -87,               /* after the teardown GLOBAL_EN read 1 or a pin not as found */
  S9U_RAMP_PH_PROOF = 1, S9U_RAMP_PH_DRAIN = 2, S9U_RAMP_PH_FLOOR = 3, S9U_RAMP_PH_TONE = 4, S9U_RAMP_PH_TAIL = 5, S9U_RAMP_PH_JUDGE = 6,
  S9U_RAMP_PH_UNSLOT = 7, S9U_RAMP_PH_UPDOWN = 8,
  S9U_RAMP_GLITCH_K = 4, S9U_RAMP_RETRY_MAX = 1,  /* glitch: neighbours under 4 x the floor peak; one slot redo per amp and level */
  S9U_RAMP_TORN_MAX = 1                   /* audio7e: torn READs dropped per amp and level; the next one for that amp trips */
};
#ifdef __cplusplus
#define S9U_RAMP_SA static_assert
#else
#define S9U_RAMP_SA _Static_assert
#endif
S9U_RAMP_SA(S9U_RAMP_P0 == 3277, "level 0 = -20 dBFS = the engine's clamp (S9uPlay.h S9U_PLAY_MAX)");
S9U_RAMP_SA(S9U_RAMP_P0 < S9U_RAMP_P1 && S9U_RAMP_P1 < S9U_RAMP_P2 && S9U_RAMP_P2 < S9U_RAMP_P3 && S9U_RAMP_P3 < S9U_RAMP_P4 && S9U_RAMP_P4 < S9U_RAMP_P5,
              "levels rise");
S9U_RAMP_SA(S9U_RAMP_P5 <= S9U_RAMP_CEIL && S9U_RAMP_CEIL <= 32767, "no level above min(U, 0 dBFS)");
S9U_RAMP_SA(S9U_RAMP_LEAD + S9U_RAMP_TONE + S9U_RAMP_TAIL == S9U_RAMP_FRAMES, "0.2 s + 0.3 s + 0.3 s");
S9U_RAMP_SA(S9U_RAMP_TONE == 14400 && (uint32_t)S9U_AMP_RATE == 48000u, "0.3 s per level");
S9U_RAMP_SA(S9U_RAMP_AMP_MAX == 2 * S9U_RAMP_STEPS * S9U_RAMP_TONE, "3.6 s per amp");
S9U_RAMP_SA((uint32_t)S9U_RAMP_FRAMES % (uint32_t)S9U_TONE_WR_FRAMES == 0, "whole WRITEs");
static const int32_t s9u_ramp_p[S9U_RAMP_STEPS] = {S9U_RAMP_P0, S9U_RAMP_P1, S9U_RAMP_P2, S9U_RAMP_P3, S9U_RAMP_P4, S9U_RAMP_P5};
/* round(32767 sin(2 pi i / 48)): 1 kHz at 48 kHz, full scale */
static const int16_t s9u_ramp_sin[48] = {
  0, 4277, 8481, 12539, 16383, 19947, 23170, 25996, 28377, 30273, 31650, 32487, 32767, 32487, 31650, 30273,
  28377, 25996, 23170, 19947, 16383, 12539, 8481, 4277, 0, -4277, -8481, -12539, -16383, -19947, -23170, -25996,
  -28377, -30273, -31650, -32487, -32767, -32487, -31650, -30273, -28377, -25996, -23170, -19947, -16384, -12539, -8481, -4277};

typedef struct {
  int32_t st;                             /* 0 not run, 1 every level passed on every amp, < 0 the refusal (S9U_RAMP_F_ or S9U_AMP_ST_) */
  uint32_t kok;                           /* levels passed by all four amps (0 .. 6): the next allowed level index */
  uint32_t lock, fa, fk;                  /* lock 1 after any refusal; the amp and level being measured then */
  uint32_t clip, tun, up_us, geoff, rs, last_st;
  uint32_t ph, rr, rrm[S9U_RAMP_AMPS];     /* audio7c: phase at the stop; slot redos after a glitch (total, per amp bit k) */
  uint32_t tnz[S9U_RAMP_AMPS];            /* non-zero frames sent to each amp (its side) */
  uint32_t done[S9U_RAMP_AMPS];           /* levels each amp passed */
  uint32_t fv[S9U_RAMP_AMPS], fvp[S9U_RAMP_AMPS], fi[S9U_RAMP_AMPS], fip[S9U_RAMP_AMPS];   /* floor rms / peak at the latest slot proof */
  int32_t bm[S9U_RAMP_AMPS];
  uint32_t lim[S9U_RAMP_STEPS], cap[S9U_RAMP_STEPS];   /* IMON bound in force per level (the largest over the amps) and the cap */
  uint32_t ir[S9U_RAMP_AMPS][S9U_RAMP_STEPS], ip[S9U_RAMP_AMPS][S9U_RAMP_STEPS], vr[S9U_RAMP_AMPS][S9U_RAMP_STEPS], vp[S9U_RAMP_AMPS][S9U_RAMP_STEPS];
  S9uAmpRes r; S9uAmpSess s;
} S9uRamp;

static inline uint32_t s9u_ramp_cap(uint32_t p) {const uint32_t c = 4u * 12u * p / 10u; return c > S9U_RAMP_LIM_MAX ? S9U_RAMP_LIM_MAX : c;}
static inline uint32_t s9u_ramp_lim(uint32_t p, uint32_t fpk) {
  const uint32_t f = fpk > S9U_RAMP_FLOOR_MIN ? fpk : S9U_RAMP_FLOOR_MIN;
  const uint32_t l = 9u * p / 5u + 20u * f, c = s9u_ramp_cap(p);
  return l < c ? l : c;
}
/* sample c (0 left = RX1, 1 right = RX2) of frame f of level k's sequence on side s: only from the tables, |x| <= P_k */
static inline int16_t s9u_ramp_at(uint32_t f, unsigned k, unsigned s, unsigned c) {
  if (k >= S9U_RAMP_STEPS || c != s || f < S9U_RAMP_LEAD || f >= S9U_RAMP_LEAD + S9U_RAMP_TONE) return 0;
  const uint32_t i = f - S9U_RAMP_LEAD;
  const int32_t g = i < S9U_RAMP_FADE ? s9u_tone_fade[i] : i >= S9U_RAMP_TONE - S9U_RAMP_FADE ? s9u_tone_fade[S9U_RAMP_TONE - 1 - i] : 32768;
  return (int16_t)((int32_t)s9u_ramp_sin[i % 48] * s9u_ramp_p[k] / 32767 * g / 32768);
}
/* before every WRITE: the slot as the DSP will read it */
static inline int s9u_ramp_guard(const S9uAmpOps *o, S9uRamp *q, uint32_t at, uint32_t f0, uint32_t nf, unsigned k, unsigned s) {
  if (k >= S9U_RAMP_STEPS || k > q->kok || s9u_ramp_p[k] > S9U_RAMP_CEIL) return S9U_RAMP_F_GUARD;
  uint32_t nz = 0;
  for (uint32_t j = 0; j < nf; ++j)
    for (unsigned c = 0; c < 2; ++c) {
      const int32_t x = (int16_t)(uint16_t)(o->shm[at + 4u * j + 2u * c] | o->shm[at + 4u * j + 2u * c + 1u] << 8);
      const int32_t m = x < 0 ? -x : x;
      if (m > s9u_ramp_p[k] || m > S9U_RAMP_CEIL || x != s9u_ramp_at(f0 + j, k, s, c)) return S9U_RAMP_F_GUARD;
      if (c == s) nz += x != 0;
    }
  for (unsigned a = 2u * s; a < 2u * s + 2u; ++a) if (q->tnz[a] + nz > S9U_RAMP_AMP_MAX) return S9U_RAMP_F_TIME;
  for (unsigned a = 2u * s; a < 2u * s + 2u; ++a) q->tnz[a] += nz;
  return 0;
}
/* amp a alone transmits: TX1 = VDD_BATTMON proven on slot 0, TX1 = VMON (drained), TX2 = IMON on slot 1; the floor of both */
static inline int s9u_ramp_slot(const S9uAmpOps *o, S9uRamp *q, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned a) {
  S9uAmpRes *r = &q->r;
  S9uAmpAcc acc;
  int e = 0;
  const uint32_t rx = a < 2 ? S9U_AMP_RX1_EN : S9U_AMP_RX2_EN;
  r->monon |= 1u << a;
  /* audio7c: the glitch thresholds from this amp's floor at its previous level (none at level 0: strict) */
  r->gthr[0] = q->done[a] ? S9U_RAMP_GLITCH_K * (q->fvp[a] > S9U_RAMP_FLOOR_MIN ? q->fvp[a] : S9U_RAMP_FLOOR_MIN) : 0u;
  r->gthr[1] = q->done[a] ? S9U_RAMP_GLITCH_K * (q->fip[a] > S9U_RAMP_FLOOR_MIN ? q->fip[a] : S9U_RAMP_FLOOR_MIN) : 0u;
  q->ph = S9U_RAMP_PH_PROOF;
  r->trn_on = 1; r->fnset = 0;   /* audio7d: torn rule in the slot windows; the first READ's data_size recorded */
  if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_MON)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_BATTMON)) ||
      (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_TX16)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL16)) ||
      (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_EN1, rx | S9U_AMP_TX_EN))) return e;
  o->pw->wait(o->pw->ctx, 20000);
  int32_t m0 = 0, m1 = 0; uint32_t sp0 = 0, sp1 = 0, x = 0, pk = 0;
  for (unsigned w = 0; w < 2; ++w) {r->cw = 1 + w; if ((e = s9u_amp_blk(o, r, b, cap, token, md, a, 1, 1, &acc))) return e;}
  s9u_amp_accst(&acc, 0, &m0, &sp0, &x, &pk); s9u_amp_accst(&acc, 1, &m1, &sp1, &x, &pk);
  const uint32_t a0 = (uint32_t)(m0 < 0 ? -m0 : m0), a1 = (uint32_t)(m1 < 0 ? -m1 : m1);
  q->bm[a] = m0;
  if (!(a0 >= S9U_AMP_BM_MIN && a0 >= 4u * a1)) {r->bch = 0xffu | (a + 1) << 8; return S9U_AMP_ST_MON_MAP;}
  if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASPTX1, S9U_AMP_SRC_VMON))) return e;
  o->pw->wait(o->pw->ctx, 20000);
  q->ph = S9U_RAMP_PH_DRAIN;
  if ((e = s9u_amp_drain(o, r, b, cap, token, md, a, m0, sp0))) return e;
  r->cw = 4; q->ph = S9U_RAMP_PH_FLOOR;
  if ((e = s9u_amp_blk(o, r, b, cap, token, md, a, 0, 1, &acc))) return e;
  r->gthr[0] = r->gthr[1] = 0; r->trn_on = 0;
  s9u_amp_accst(&acc, 0, &m0, &sp0, &q->fv[a], &q->fvp[a]); s9u_amp_accst(&acc, 1, &m1, &sp1, &q->fi[a], &q->fip[a]);
  return 0;
}
/* amp a's monitors back to Ubuntu's values (TX1 already VMON), then the fault check on all four */
static inline int s9u_ramp_unslot(const S9uAmpOps *o, S9uRamp *q, unsigned a) {
  S9uAmpRes *r = &q->r;
  int e = 0;
  if ((e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_EN1, a < 2 ? S9U_AMP_RX1_EN : S9U_AMP_RX2_EN)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_BLOCK_EN, S9U_AMP_BE_IDLE)) ||
      (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_CTL2, S9U_AMP_ASP_CTL2_UB)) || (e = s9u_amp_wv(o, r, a, S9U_AMP_R_ASP_DATA1, S9U_AMP_ASP_WL_UB))) return e;
  r->monon &= ~(1u << a);
  return s9u_amp_check(o, r, 1);
}
/* one sample: the clip rule on both channels, the IMON bound on channel 1 */
static inline int s9u_ramp_sample(const S9uAmpOps *o, S9uRamp *q, unsigned a, const int16_t *x, uint32_t n, uint32_t j, uint32_t lim, uint32_t kf) {
  const int32_t v = x[j];
  const uint32_t m = (uint32_t)(v < 0 ? -v : v), c = j & 1u;
  if (m >= S9U_RAMP_CLIP) {
    S9uAmpRes *r = &q->r;
    s9u_amp_all_off(o, r); q->clip = (a + 1) | c << 4 | (kf + j / 2) << 8;
    s9u_amp_ctx(r->tx, x, n, j); r->tw = (r->cw & 0xffu) | (r->cr & 0xffffu) << 8 | (a + 1) << 24; r->tf = kf + j / 2; r->tn = r->cn;   /* audio7c */
    return S9U_RAMP_F_CLIP;
  }
  if (c == 1 && m > lim) return s9u_amp_trip(o, &q->r, a, x, n, j / 2, c, m);
  return 0;
}
/* level k on amp a: WRITEs kept S9U_TONE_INFLIGHT ahead, READs at the same time, every sample checked, the statistics; then every WRITE done */
static inline int s9u_ramp_seq(const S9uAmpOps *o, S9uRamp *q, uint8_t *b, uint32_t cap, uint32_t *token, unsigned md, unsigned a, unsigned k) {
  S9uAmpRes *r = &q->r;
  const unsigned s = a < 2 ? 0u : 1u;
  const uint32_t P = (uint32_t)s9u_ramp_p[k], lim = s9u_ramp_lim(P, q->fip[a]);
  if (lim > q->lim[k]) q->lim[k] = lim;
  q->cap[k] = s9u_ramp_cap(P);
  uint64_t sq[2] = {0, 0}; uint32_t pk[2] = {0, 0};
  uint32_t tk = S9U_RAMP_TOKEN0 + ((a * 8u + k) << 12), wf = 0, sent = 0, kf = 0;
  const uint32_t d0 = s9u_tone_ld(&o->box->wdn), b0 = s9u_tone_ld(&o->box->wdbad);
  uint32_t last = 0, t_prog = o->pw->now(o->pw->ctx), t_chk = t_prog;
  int e = 0;
  r->gthr[0] = r->gthr[1] = 0; r->trn_on = 0; q->ph = S9U_RAMP_PH_TONE;   /* audio7c: no glitch rule while a tone can be queued; audio7d: no torn rule */
  for (unsigned i = 0; kf < S9U_RAMP_FRAMES; ++i) {
    r->cw = 6;
    if (i >= S9U_TONE_RD_MAX) {r->rx = 7; s9u_amp_all_off(o, r); return S9U_AMP_ST_SHM;}
    const uint32_t dn = s9u_tone_ld(&o->box->wdn) - d0;
    if (s9u_tone_ld(&o->box->wdbad) != b0) {r->twbad = s9u_tone_ld(&o->box->wdbad) - b0; s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
    if (wf && wf < S9U_RAMP_FRAMES && dn >= sent) q->tun++;
    while (wf < S9U_RAMP_FRAMES && sent - dn < S9U_TONE_INFLIGHT) {
      const uint32_t at = S9U_AMP_SHM_PLAY + (sent % S9U_TONE_SLOTS) * S9U_TONE_WR_FRAMES * 4u;
      for (uint32_t j = 0; j < S9U_TONE_WR_FRAMES; ++j)
        for (unsigned c = 0; c < 2; ++c) {
          const uint16_t v = (uint16_t)s9u_ramp_at(wf + j, k, s, c);
          o->shm[at + 4u * j + 2u * c] = (uint8_t)v; o->shm[at + 4u * j + 2u * c + 1u] = (uint8_t)(v >> 8);
        }
      if ((e = s9u_ramp_guard(o, q, at, wf, S9U_TONE_WR_FRAMES, k, s))) {s9u_amp_all_off(o, r); return e;}
      __atomic_thread_fence(__ATOMIC_SEQ_CST);   /* the slot reaches memory before the DSP is told */
      const uint32_t n = ar_write(b, cap, S9U_AMP_PORT, tk++, o->shm_dsp + at, r->maph, S9U_TONE_WR_FRAMES * 4u);
      if (!n || o->send(o->pw->ctx, b, n)) {s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
      r->tws++; wf += S9U_TONE_WR_FRAMES; sent++;
    }
    const uint32_t now = o->pw->now(o->pw->ctx);
    if (now - t_chk >= S9U_TONE_CHK_US) {t_chk = now; if ((e = s9u_amp_check(o, r, 1))) {s9u_amp_all_off(o, r); return e;}}
    if (dn != last) {last = dn; t_prog = now;}
    else if (sent > dn && now - t_prog > S9U_TONE_STALL_US) {s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, kf, &x, &n))) {s9u_amp_all_off(o, r); return e;}
    for (uint32_t j = 0; j < n; ++j) {
      if ((e = s9u_ramp_sample(o, q, a, x, n, j, lim, kf))) return e;
      if (kf + j / 2 < S9U_RAMP_FRAMES) {
        const int32_t v = x[j]; const uint32_t m = (uint32_t)(v < 0 ? -v : v);
        sq[j & 1u] += (uint64_t)((int64_t)v * v);
        if (m > pk[j & 1u]) pk[j & 1u] = m;
      }
    }
    kf += n / 2;
  }
  q->ph = S9U_RAMP_PH_TAIL;
  for (unsigned i = 0; i < S9U_TONE_END_RD && s9u_tone_ld(&o->box->wdn) - d0 < sent; ++i) {   /* the last WRITEs still out */
    r->cw = 7;
    const int16_t *x; uint32_t n;
    if ((e = s9u_amp_take(o, r, b, cap, token, md, i, kf, &x, &n))) {s9u_amp_all_off(o, r); return e;}
    for (uint32_t j = 0; j < n; ++j) if ((e = s9u_ramp_sample(o, q, a, x, n, j, lim, kf))) return e;
    kf += n / 2;
  }
  for (uint32_t i = 0; i < S9U_TONE_SLOTS * S9U_TONE_WR_FRAMES * 4u; ++i) o->shm[S9U_AMP_SHM_PLAY + i] = 0;
  r->twd += s9u_tone_ld(&o->box->wdn) - d0;
  if (s9u_tone_ld(&o->box->wdn) - d0 < sent || s9u_tone_ld(&o->box->wdbad) != b0) {s9u_amp_all_off(o, r); return S9U_AMP_ST_PLAY_STALL;}
  const uint64_t fl[2] = {(uint64_t)S9U_RAMP_FRAMES * q->fv[a] * q->fv[a], (uint64_t)S9U_RAMP_FRAMES * q->fi[a] * q->fi[a]};
  const uint32_t rr[2] = {s9u_amp_isqrt((sq[0] > fl[0] ? sq[0] - fl[0] : 0u) / S9U_RAMP_TONE), s9u_amp_isqrt((sq[1] > fl[1] ? sq[1] - fl[1] : 0u) / S9U_RAMP_TONE)};
  q->vr[a][k] = rr[0]; q->ir[a][k] = rr[1]; q->vp[a][k] = pk[0]; q->ip[a][k] = pk[1];
  return 0;
}
/* the level's judgement for amp a: level 0 against B4b99's IMON, every other level against level 0's ratio */
static inline int s9u_ramp_judge(const S9uRamp *q, unsigned a, unsigned k) {
  const uint64_t ir = q->ir[a][k], vr = q->vr[a][k];
  if (k == 0) {
    if (ir < S9U_RAMP_REF_LO || ir > S9U_RAMP_REF_HI) return S9U_RAMP_F_REF;
    if (vr < S9U_RAMP_VMIN || vr < 4u * (uint64_t)q->fv[a]) return S9U_RAMP_F_VREF;
    return 0;
  }
  const uint64_t p0 = (uint64_t)s9u_ramp_p[0], pk = (uint64_t)s9u_ramp_p[k], i0 = q->ir[a][0], v0 = q->vr[a][0];
  if (100u * ir * p0 < (100u - S9U_RAMP_LIN_PCT) * i0 * pk || 100u * ir * p0 > (100u + S9U_RAMP_LIN_PCT) * i0 * pk) return S9U_RAMP_F_LIN;
  if (100u * vr * p0 < (100u - S9U_RAMP_LIN_PCT) * v0 * pk || 100u * vr * p0 > (100u + S9U_RAMP_LIN_PCT) * v0 * pk) return S9U_RAMP_F_LIN;
  return 0;
}
/* the whole ramp: power-up, the ladder level by level over the four amps, the teardown. q zeroed by the caller. */
static inline void s9u_ramp_run(const S9uAmpOps *o, S9uRamp *q, uint8_t *b, uint32_t cap) {
  S9uAmpRes *r = &q->r;
  if (o->level != S9U_AMP_LV_RAMP) {q->st = S9U_AMP_ST_LEVEL; return;}
  const uint32_t t0 = o->pw->now(o->pw->ctx);
  q->ph = S9U_RAMP_PH_UPDOWN;
  s9u_amp_start(o, r, b, cap, &q->s);
  int e = q->s.st;
  if (!e && (r->reached < S9U_AMP_ST_ENABLED || !r->maph)) e = S9U_RAMP_F_UP;
  q->up_us = o->pw->now(o->pw->ctx) - t0;
  if (!e) {
    uint32_t token = q->s.token;
    const unsigned md = (r->ra & 0xfu) == 1u;
    for (unsigned k = 0; k < S9U_RAMP_STEPS && !e; ++k) {
      for (unsigned a = 0; a < S9U_RAMP_AMPS && !e; ++a) {
        q->fa = a; q->fk = k;
        r->trn_left = S9U_RAMP_TORN_MAX; r->trn_k = k;   /* audio7e: one torn READ per amp and level (a glitch redo does not reset it) */
        for (unsigned tries = 0;; ++tries) {   /* audio7c: a glitch in a slot window: fault check, then the slot once more; a second one stops */
          e = s9u_ramp_slot(o, q, b, cap, &token, md, a);
          if (e != S9U_AMP_ST_GLITCH || tries >= S9U_RAMP_RETRY_MAX) break;
          q->rr++; q->rrm[a] |= 1u << k;
          if ((e = s9u_amp_check(o, r, 1))) break;
        }
        if (e) break;
        if ((e = s9u_ramp_seq(o, q, b, cap, &token, md, a, k))) break;
        q->ph = S9U_RAMP_PH_JUDGE;
        if ((e = s9u_ramp_judge(q, a, k))) break;
        q->ph = S9U_RAMP_PH_UNSLOT;
        if ((e = s9u_ramp_unslot(o, q, a))) break;
        q->done[a] = k + 1;
      }
      if (!e) q->kok = k + 1;
    }
    q->s.token = token;
  }
  r->trn_on = 0;
  if (e) {s9u_amp_all_off(o, r); q->lock = 1;}
  if (!e) q->ph = S9U_RAMP_PH_UPDOWN;
  s9u_amp_stop(o, r, b, cap, &q->s);
  q->geoff = r->geoff; q->rs = r->rs; q->last_st = (uint32_t)r->st;
  if (!e && (r->geoff || r->st == S9U_AMP_ST_RESTORE)) {e = S9U_RAMP_F_RESTORE; q->lock = 1;}
  if (!e) q->ph = 0;   /* audio7c: no stop */
  q->st = e ? e : 1;
}
#endif
