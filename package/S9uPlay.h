/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* S9uPlay.h (audio6b, B4b99; mac-gpu/audio6b/NOTES.md): the resident playback engine between the ShengAudio back end (S9uAus.h level 2:
 * each ring period clamped to -6 dBFS since audio8a and checked) and the amplifier path (S9uAmp.h level 7). Pure C, host-tested (test/playtest.c).
 * Two callers, two sets of fields:
 *   the writer (the s9aus thread, every 10 ms while output runs): s9u_play_write = one 480-frame period into a playback slot of the low
 *     buffer, every sample read back from the buffer and checked |x| <= S9U_PLAY_MAX (16423: the third check after the clamp and
 *     S9uAus's inside()), then one asynchronous WRITE. It never touches I2C, TLMM or a synchronous command. A sample over the bound sets
 *     kill (nothing more is sent) and the monitor tears down at its next step; a full GLINK queue drops the period (sfail).
 *   the monitor (the s9play thread and the request path, under the caller's hardware lock): s9u_play_up (cold -> hot: S9uAmp level 7
 *     start = B4b88 power-up, mainline patch + Ubuntu set, i2s0 pins, PRM vote, four subgraphs, two zero WRITEs, READ probe, GLOBAL_EN 1
 *     on all four, lock and fault check, then pass 0's slot proof: left amp 0 IMON in slot 0, right amp 2 IMON in slot 1, each proven with
 *     VDD_BATTMON and drained, and the IMON floor) and s9u_play_tick (kill, WRITE answers, zero periods while idle, monitor READs, the 1 s
 *     fault check, the idle power-down S9U_PLAY_IDLE_US after the output stopped). Any refusal or fault: GLOBAL_EN 0 on all four first,
 *     the S9uAmp teardown (graphs, PRM, pins, power) with every GLOBAL_EN read back, and the engine latches the fault until reboot.
 * The writer's slot fill and send run under the caller's write lock (wlock callbacks), which the monitor takes for its zero feed and
 * around every teardown, so no WRITE is sent while the graph closes.
 * IMON bound per channel c (amp 0 for c 0 = left, amp 2 for c 1 = right), on every captured sample:
 *     |IMON| <= S9U_PLAY_LIM_NUM / S9U_PLAY_LIM_DEN x (largest |sample| written to side c in the last S9U_PLAY_WIN periods)
 *               + S9U_PLAY_FLOOR_K x (that amp's IMON floor peak measured at this power-up, at least S9U_PLAY_FLOOR_MIN)
 *   = 1.2 (B4b97: IMON peak 375..396 for a 328 drive, 1 kHz) x 1.5 margin (audio6/NOTES.md section 5; measured at 1 kHz only: other
 *   frequencies may draw more and trip it, which fails closed), plus 20 x the floor; never above S9U_PLAY_LIM_CAP.
 *   audio8a (B4b105, mac-gpu/audio8a/NOTES.md 3): the clamp is -6 dBFS (16423). B4b104's ramp measured IMON peak / drive peak per amp
 *   1.12 .. 1.18 at -20 dBFS, 1.08 .. 1.15 at -8, 0.99 .. 1.06 at -4 (the amp compresses: the ratio falls as the drive rises), so
 *   9/5 = 1.8 >= 1.5 x 1.178 still holds at every drive up to the clamp and compression only moves IMON further below the bound.
 *   S9U_PLAY_LIM_CAP = 9/5 x 16423 = 29561 (was 4 x 1.2 x 3277 = 15729; 4 x 1.2 x 16423 would be above full scale): the floor term
 *   cannot lift the bound past the drive-following bound at the clamp, and a full-scale IMON sample (32767) always trips.
 *   Over it: GLOBAL_EN 0 on all four at once, then the teardown, FAULT. The window (64 periods = 640 ms) covers the DSP queue (<= 6
 *   periods) and the capture latency (B4b97: 295..389 frames).
 * Statistics per play (the S9uAus play index the caller passes while output runs): per channel IMON energy, peak, and per frequency
 * (500 Hz / 1 kHz / 2 kHz) the Goertzel amplitude summed over 0.1 s blocks / 16 (input clipped to +-4096, as S9uAmp's tone): silence
 * around a tone adds only noise blocks; mx = the largest whole block's amplitude x16 (IMON codes; a steady tone of IMON peak A gives
 * 16 A), which compares two plays whatever their length. */
#ifndef S9U_PLAY_H
#define S9U_PLAY_H
#include <stdint.h>
#include "S9uAmp.h"

enum {
  S9U_PLAY_PERIOD = 480, S9U_PLAY_SLOTS = 10, S9U_PLAY_SLOT_BYTES = S9U_PLAY_PERIOD * 4, S9U_PLAY_INFLIGHT = 8,
  S9U_PLAY_MAX = 16423,                   /* audio8a: -6 dBFS, the clamp's bound (S9uAus.h S9U_AUS_CLAMP_MAX; AdspProbe.cpp asserts equal) */
  S9U_PLAY_IDLE_US = 10000000,            /* power-down 10 s after output stopped */
  S9U_PLAY_CHK_US = 1000000, S9U_PLAY_STALL_US = 500000, S9U_PLAY_FEED = 1,   /* zero periods kept queued while hot and idle */
  S9U_PLAY_WIN = 64, S9U_PLAY_RD_MAX = 4, S9U_PLAY_LIM_NUM = 9, S9U_PLAY_LIM_DEN = 5, S9U_PLAY_FLOOR_K = 20, S9U_PLAY_FLOOR_MIN = 8, S9U_PLAY_LIM_CAP = 29561,
  S9U_PLAY_PLAYS = 8, S9U_PLAY_GBLK = 4800,   /* Goertzel block: 0.1 s; a play's amplitude is the sum over its blocks */
  S9U_PLAY_TOKEN0 = 0x200000,             /* >= S9U_TONE_TOKEN0: the mailbox counts their WRITE_DONE answers (wdn / wdbad) */
  S9U_PLAY_CMD_WRAP = 0xff000,            /* synchronous command tokens wrap below S9U_TONE_TOKEN0 */
  S9U_PLAY_ST_COLD = 0, S9U_PLAY_ST_HOT = 1,
  S9U_PLAY_F_GUARD = -70,                 /* a sample in a playback slot above S9U_PLAY_MAX: nothing sent */
  S9U_PLAY_F_SEND = -71,                  /* a WRITE packet could not be built */
  S9U_PLAY_F_WDBAD = -72,                 /* a WRITE answered with a status */
  S9U_PLAY_F_STALL = -73,                 /* WRITEs out and no answer for 0.5 s */
  S9U_PLAY_F_READ = -74,                  /* a monitor READ failed */
  S9U_PLAY_F_RESTORE = -77,              /* a power-down left GLOBAL_EN 1 on an amp or a pin not as found */
  S9U_PLAY_F_UP = -75,                    /* the power-up did not reach the enabled state (its own stage code in up_st) */
  S9U_PLAY_F_CLAMP = -76                  /* S9uAus's check after the clamp refused a period */
};
#ifdef __cplusplus
#define S9U_PLAY_SA static_assert
#else
#define S9U_PLAY_SA _Static_assert
#endif
S9U_PLAY_SA(S9U_PLAY_SLOTS * S9U_PLAY_SLOT_BYTES <= S9U_AMP_PLAY_BYTES, "the slots stay in the region the power-up WRITE proved zero (19200 B)");
S9U_PLAY_SA(S9U_PLAY_INFLIGHT < S9U_PLAY_SLOTS, "a slot is reused only after its WRITE is done");
S9U_PLAY_SA((uint32_t)S9U_PLAY_TOKEN0 >= (uint32_t)S9U_TONE_TOKEN0 && (uint32_t)S9U_PLAY_CMD_WRAP < (uint32_t)S9U_TONE_TOKEN0, "token ranges");
S9U_PLAY_SA(S9U_PLAY_MAX == 16423, "audio8a: -6 dBFS");
S9U_PLAY_SA(S9U_PLAY_LIM_CAP == S9U_PLAY_LIM_NUM * S9U_PLAY_MAX / S9U_PLAY_LIM_DEN, "the hard IMON cap: 9/5 x the clamp");
S9U_PLAY_SA(S9U_PLAY_LIM_CAP < 32767, "a full-scale IMON sample always trips");
S9U_PLAY_SA(S9U_PLAY_LIM_NUM * 1000 >= 1767 * S9U_PLAY_LIM_DEN, "9/5 >= 1.5 x 1.178 (B4b104: the largest IMON / drive, amp 2 at -20 dBFS)");

typedef struct {uint32_t idx, n, pk[2], g[2][3], mx[2][3], lim[2], wpk[2]; uint64_t sq[2], gs[2][3];} S9uPlayRec;
typedef struct {
  const S9uAmpOps *o; uint8_t *pk, *wpk_buf; uint32_t cap;
  void (*wlock)(void *ctx, int take);    /* the writer's lock: take 1 / release 0 (host test: counts) */
  void *wctx;
  S9uAmpRes r; S9uAmpSess s;
  /* shared (atomic) */
  volatile int32_t state;                 /* S9U_PLAY_ST_COLD / _HOT, or the latched fault (< 0) */
  volatile int32_t kill;                  /* the writer's fault, for the monitor */
  volatile uint32_t sent;                 /* WRITEs queued (this power-up) */
  volatile uint32_t idle, idle_at;        /* output stopped at (us); the writer's caller sets it through s9u_play_power */
  volatile uint32_t want_up, asks;        /* a start asked for the power-up (the monitor does it) */
  /* writer */
  uint32_t tok, wi, ovr, nzp, wmax, wn, sfail;
  volatile uint16_t wpk[2][S9U_PLAY_WIN]; /* per side: largest |sample| written in each of the last S9U_PLAY_WIN periods */
  /* monitor */
  uint32_t ups, downs, refused, up_us, up_st, idle_ms, d0, b0, lastdn, t_prog, t_chk, zw, rd, rdfr, trip, limmax[2], fpk[2], frms[2];
  uint32_t fault_re, fault_st, geoff, rs, last_st, nrec, wraps, kept;
  int cur; int64_t s1[2][3], s2[2][3]; uint32_t gn[2];
  S9uPlayRec rec[S9U_PLAY_PLAYS];
} S9uPlay;

static inline void s9u_play_init(S9uPlay *p, const S9uAmpOps *o, uint8_t *pk, uint8_t *wpk, uint32_t cap, void (*wlock)(void *, int), void *wctx) {
  for (uint32_t i = 0; i < sizeof *p; ++i) ((uint8_t *)p)[i] = 0;
  p->o = o; p->pk = pk; p->wpk_buf = wpk; p->cap = cap; p->wlock = wlock; p->wctx = wctx; p->cur = -1; p->geoff = 0xff;
}
static inline int32_t s9u_play_state(const S9uPlay *p) {return __atomic_load_n(&p->state, __ATOMIC_ACQUIRE);}
static inline uint32_t s9u_play_done(const S9uPlay *p) {return __atomic_load_n(&p->o->box->wdn, __ATOMIC_ACQUIRE) - p->d0;}
static inline uint32_t s9u_play_lim(const S9uPlay *p, unsigned c) {
  uint32_t m = 0;
  for (unsigned i = 0; i < S9U_PLAY_WIN; ++i) if (p->wpk[c][i] > m) m = p->wpk[c][i];
  uint32_t l = (S9U_PLAY_LIM_NUM * m) / S9U_PLAY_LIM_DEN + S9U_PLAY_FLOOR_K * p->fpk[c];
  return l > S9U_PLAY_LIM_CAP ? S9U_PLAY_LIM_CAP : l;
}
/* one channel's Goertzel block closed: |X| per frequency added to the play's sums, the state reset */
static inline void s9u_play_gblk(S9uPlay *p, S9uPlayRec *q, unsigned c) {
  for (unsigned f = 0; f < 3; ++f) {
    const int64_t a = p->s1[c][f], b = p->s2[c][f], ca = ((int64_t)s9u_tone_gq[f] * a) / 1073741824;
    const int64_t pw = a * a + b * b - ca * b;
    const uint32_t x = s9u_amp_isqrt(pw > 0 ? (uint64_t)pw : 0u);
    q->gs[c][f] += x;
    if (p->gn[c] == S9U_PLAY_GBLK) {const uint32_t m = (uint32_t)((32ull * x) / S9U_PLAY_GBLK); if (m > q->mx[c][f]) q->mx[c][f] = m;}   /* whole blocks: amplitude x16 */
    p->s1[c][f] = 0; p->s2[c][f] = 0;
  }
  p->gn[c] = 0;
}
/* closes the current play record: g = the summed block amplitudes / 16 (a 1 s tone of IMON peak A: about A x 24000 / 16 = 1500 A) */
static inline void s9u_play_finish(S9uPlay *p) {
  if (p->cur < 0) return;
  S9uPlayRec *q = &p->rec[(uint32_t)p->cur % S9U_PLAY_PLAYS];
  for (unsigned c = 0; c < 2; ++c) {
    if (p->gn[c]) s9u_play_gblk(p, q, c);
    for (unsigned f = 0; f < 3; ++f) q->g[c][f] = q->gs[c][f] >> 4 > 0xffffffffull ? 0xffffffffu : (uint32_t)(q->gs[c][f] >> 4);
  }
  p->cur = -1;
}
/* monitor: every GLOBAL_EN 0 at once (fault), the writer locked out, the whole teardown; the engine keeps code (< 0: latched) */
static inline void s9u_play_down(S9uPlay *p, int32_t code) {
  if (code < 0 && p->s.live) s9u_amp_all_off(p->o, &p->r);
  p->wlock(p->wctx, 1);
  if (code == S9U_PLAY_ST_COLD && s9u_play_state(p) == S9U_PLAY_ST_HOT && !__atomic_load_n(&p->idle, __ATOMIC_ACQUIRE)) {p->wlock(p->wctx, 0); p->kept++; return;}   /* a start came in */
  __atomic_store_n(&p->state, code < 0 ? code : S9U_PLAY_ST_COLD, __ATOMIC_RELEASE);   /* no WRITE from here on */
  p->wlock(p->wctx, 0);
  if (p->s.live) {
    p->fault_re = (uint32_t)p->r.reached;
    s9u_amp_stop(p->o, &p->r, p->pk, p->cap, &p->s);
    p->geoff = p->r.geoff; p->rs = p->r.rs; p->last_st = (uint32_t)p->r.st; p->downs++;
    if (code >= 0 && (p->geoff || p->r.st == S9U_AMP_ST_RESTORE)) {   /* the teardown did not put everything back: latch */
      code = S9U_PLAY_F_RESTORE;
      p->wlock(p->wctx, 1); __atomic_store_n(&p->state, code, __ATOMIC_RELEASE); p->wlock(p->wctx, 0);
    }
  }
  if (code < 0) p->fault_st = (uint32_t)code;
  __atomic_store_n(&p->idle, 0u, __ATOMIC_RELEASE);
  s9u_play_finish(p);
}
/* monitor: cold -> hot. 0 hot (also when already hot), -1 refused (a latched fault, or this power-up failed and latched one). now: us.
 * The caller then sets idle (s9u_play_power(p, 0, now)) unless output starts: an unused power-up goes down after the idle time too. */
static inline int s9u_play_up(S9uPlay *p, uint32_t now) {
  const int32_t st = s9u_play_state(p);
  if (st < 0) {p->refused++; return -1;}
  if (st == S9U_PLAY_ST_HOT) return 0;
  for (uint32_t i = 0; i < sizeof p->r; ++i) ((uint8_t *)&p->r)[i] = 0;
  __atomic_store_n(&p->kill, 0, __ATOMIC_RELEASE);
  s9u_amp_start(p->o, &p->r, p->pk, p->cap, &p->s);
  p->up_st = (uint32_t)p->s.st; p->last_st = (uint32_t)p->s.st;
  if (p->s.st || p->o->level != S9U_AMP_LV_PLAY || p->r.reached < S9U_AMP_ST_ENABLED || !p->r.maph) {
    s9u_play_down(p, S9U_PLAY_F_UP);
    return -1;
  }
  p->tok = S9U_PLAY_TOKEN0; __atomic_store_n(&p->sent, 0u, __ATOMIC_RELEASE);
  p->d0 = __atomic_load_n(&p->o->box->wdn, __ATOMIC_ACQUIRE); p->b0 = __atomic_load_n(&p->o->box->wdbad, __ATOMIC_ACQUIRE);
  p->lastdn = 0; p->t_prog = now; p->t_chk = now;
  for (unsigned c = 0; c < 2; ++c) {p->fpk[c] = p->r.tp[0].fp[c] > S9U_PLAY_FLOOR_MIN ? p->r.tp[0].fp[c] : S9U_PLAY_FLOOR_MIN;   /* a 0 floor never makes a 0 bound */
    p->frms[c] = p->r.tp[0].fr[c]; for (unsigned i = 0; i < S9U_PLAY_WIN; ++i) p->wpk[c][i] = 0;}
  for (uint32_t i = 0; i < S9U_PLAY_SLOTS * S9U_PLAY_SLOT_BYTES; ++i) p->o->shm[S9U_AMP_SHM_PLAY + i] = 0;
  p->ups++; p->up_us = p->o->pw->now(p->o->pw->ctx) - now;
  __atomic_store_n(&p->idle_at, p->o->pw->now(p->o->pw->ctx), __ATOMIC_RELEASE); __atomic_store_n(&p->idle, 1u, __ATOMIC_RELEASE);   /* until a start uses it */
  __atomic_store_n(&p->state, S9U_PLAY_ST_HOT, __ATOMIC_RELEASE);
  return 0;
}
/* monitor: a refusal before any power-up (the caller's bus gate): want_up cleared, the engine latches code (< 0), nothing to tear down */
static inline void s9u_play_latch(S9uPlay *p, int32_t code) {
  __atomic_store_n(&p->want_up, 0u, __ATOMIC_RELEASE);
  if (code >= 0 || p->s.live || s9u_play_state(p) != S9U_PLAY_ST_COLD) return;
  p->wlock(p->wctx, 1); __atomic_store_n(&p->state, code, __ATOMIC_RELEASE); p->wlock(p->wctx, 0);
  p->fault_st = (uint32_t)code; p->refused++;
}
/* the S9uAus ops->power: 1 = output runs (0 when hot, -1 when latched, 1 = pending when cold: the monitor powers up and S9uAus retries),
 * 0 = output stopped (idle from now), -1 = the clamp check refused (kill) */
static inline int s9u_play_power(S9uPlay *p, int on, uint32_t now) {
  if (on < 0) {__atomic_store_n(&p->kill, (int32_t)S9U_PLAY_F_CLAMP, __ATOMIC_RELEASE); return 0;}   /* S9uAus's clamp check refused */
  if (on) {   /* under wlock: an idle power-down either sees idle 0 and stays up, or ends first and this answers pending */
    p->wlock(p->wctx, 1);
    const int32_t st = s9u_play_state(p);
    if (st == S9U_PLAY_ST_HOT) __atomic_store_n(&p->idle, 0u, __ATOMIC_RELEASE);
    p->wlock(p->wctx, 0);
    if (st < 0) return -1;
    if (st == S9U_PLAY_ST_COLD) {if (!__atomic_load_n(&p->want_up, __ATOMIC_ACQUIRE)) __atomic_fetch_add(&p->asks, 1u, __ATOMIC_ACQ_REL); __atomic_store_n(&p->want_up, 1u, __ATOMIC_RELEASE); return 1;}   /* pending */
    return 0;
  }
  if (!__atomic_load_n(&p->idle, __ATOMIC_ACQUIRE)) {__atomic_store_n(&p->idle_at, now, __ATOMIC_RELEASE); __atomic_store_n(&p->idle, 1u, __ATOMIC_RELEASE);}   /* the first stop starts the clock */
  return 0;
}
static inline int16_t s9u_play_rd16(const uint8_t *b) {return (int16_t)(uint16_t)(b[0] | b[1] << 8);}
/* writer, under wlock: one period (interleaved stereo, n = S9U_PLAY_PERIOD frames; x 0 = zeros). 0 sent or dropped, -1 refused. */
static inline int s9u_play_write_locked(S9uPlay *p, const int16_t *x, uint32_t n) {
  if (s9u_play_state(p) != S9U_PLAY_ST_HOT || __atomic_load_n(&p->kill, __ATOMIC_ACQUIRE) || n != S9U_PLAY_PERIOD) return -1;
  const uint32_t sent = __atomic_load_n(&p->sent, __ATOMIC_ACQUIRE);
  if (sent - s9u_play_done(p) >= S9U_PLAY_INFLIGHT) {p->ovr++; return 0;}
  const uint32_t at = S9U_AMP_SHM_PLAY + (sent % S9U_PLAY_SLOTS) * S9U_PLAY_SLOT_BYTES;
  for (uint32_t i = 0; i < 2 * n; ++i) {const uint16_t v = x ? (uint16_t)x[i] : 0u; p->o->shm[at + 2 * i] = (uint8_t)v; p->o->shm[at + 2 * i + 1] = (uint8_t)(v >> 8);}
  uint32_t pk[2] = {0, 0};
  for (uint32_t i = 0; i < 2 * n; ++i) {   /* the third check, on what the DSP will read */
    const int32_t v = s9u_play_rd16(p->o->shm + at + 2 * i);
    const uint32_t m = (uint32_t)(v < 0 ? -v : v);
    if (m > S9U_PLAY_MAX) {__atomic_store_n(&p->kill, (int32_t)S9U_PLAY_F_GUARD, __ATOMIC_RELEASE); return -1;}
    if (m > pk[i & 1u]) pk[i & 1u] = m;
  }
  const uint32_t wi = (p->wi + 1) % S9U_PLAY_WIN;   /* the bound learns the drive before the DSP gets it */
  p->wpk[0][wi] = (uint16_t)pk[0]; p->wpk[1][wi] = (uint16_t)pk[1]; p->wi = wi;
  if (pk[0] > p->wmax) p->wmax = pk[0];
  if (pk[1] > p->wmax) p->wmax = pk[1];
  if (pk[0] || pk[1]) p->nzp++;
  __atomic_thread_fence(__ATOMIC_SEQ_CST);   /* the slot reaches memory before the DSP is told */
  const uint32_t k = ar_write(p->wpk_buf, p->cap, S9U_AMP_PORT, p->tok++, p->o->shm_dsp + at, p->r.maph, n * 4u);
  if (!k) {__atomic_store_n(&p->kill, (int32_t)S9U_PLAY_F_SEND, __ATOMIC_RELEASE); return -1;}
  if (p->o->send(p->o->pw->ctx, p->wpk_buf, k)) {p->sfail++; return 0;}   /* the GLINK queue full: this period dropped (a dead DSP shows as a stall or a lost lock) */
  p->wn++;
  __atomic_store_n(&p->sent, sent + 1u, __ATOMIC_RELEASE);
  return 0;
}
/* the S9uAus ops->write */
static inline int s9u_play_write(S9uPlay *p, const int16_t *x, uint32_t n) {
  p->wlock(p->wctx, 1);
  const int e = s9u_play_write_locked(p, x, n);
  p->wlock(p->wctx, 0);
  return e;
}
/* monitor: one READ, every sample bounded, the play's statistics. 1 full (more may wait), 0 short, -1 fault (torn down) */
static inline int s9u_play_read(S9uPlay *p) {
  const int16_t *x; uint32_t n;
  if (p->s.token >= S9U_PLAY_CMD_WRAP) {p->s.token = S9U_AMP_TOKEN0; p->wraps++;}
  if (s9u_amp_take(p->o, &p->r, p->pk, p->cap, &p->s.token, (p->r.ra & 0xfu) == 1u, 0, 0, &x, &n)) {s9u_play_down(p, S9U_PLAY_F_READ); return -1;}
  p->rd++; p->rdfr += n / 2;
  const uint32_t lim[2] = {s9u_play_lim(p, 0), s9u_play_lim(p, 1)};
  for (unsigned c = 0; c < 2; ++c) if (lim[c] > p->limmax[c]) p->limmax[c] = lim[c];
  S9uPlayRec *q = p->cur >= 0 ? &p->rec[(uint32_t)p->cur % S9U_PLAY_PLAYS] : 0;
  for (uint32_t i = 0; i < n; ++i) {
    const unsigned c = i & 1u; const int32_t v = x[i]; const uint32_t m = (uint32_t)(v < 0 ? -v : v);
    if (m > lim[c]) {
      p->trip = (c ? 3u : 1u) | c << 4 | m << 8;   /* amp + 1 | channel << 4 | |x| << 8 */
      s9u_play_down(p, S9U_AMP_ST_MON_LIMIT);   /* GLOBAL_EN 0 on all four first */
      return -1;
    }
    if (q) {
      q->sq[c] += (uint64_t)((int64_t)v * v);
      if (m > q->pk[c]) q->pk[c] = m;
      const int64_t u = v > 4096 ? 4096 : v < -4096 ? -4096 : v;
      for (unsigned f = 0; f < 3; ++f) {
        const int64_t y = u + ((int64_t)s9u_tone_gq[f] * p->s1[c][f]) / 1073741824 - p->s2[c][f];
        p->s2[c][f] = p->s1[c][f]; p->s1[c][f] = y;
      }
      if (++p->gn[c] >= S9U_PLAY_GBLK) s9u_play_gblk(p, q, c);
    }
  }
  if (q) {q->n += n / 2; for (unsigned c = 0; c < 2; ++c) if (lim[c] > q->lim[c]) q->lim[c] = lim[c];}
  return n >= S9U_AMP_CAP_BYTES / 2 ? 1 : 0;
}
/* monitor, about every 10 ms: a pending power-up first (want_up), then the hot work. */
static inline void s9u_play_tick(S9uPlay *p, uint32_t now, int running, uint32_t play);
static inline void s9u_play_monitor(S9uPlay *p, uint32_t now, int running, uint32_t play) {
  if (__atomic_exchange_n(&p->want_up, 0u, __ATOMIC_ACQ_REL) && s9u_play_state(p) == S9U_PLAY_ST_COLD) {
    (void)s9u_play_up(p, now);
    now = p->o->pw->now(p->o->pw->ctx);   /* the power-up takes seconds */
  }
  s9u_play_tick(p, now, running, play);
}
/* monitor, about every 10 ms while hot. now: us; running: S9uAus output running; play: its play index (valid while running). */
static inline void s9u_play_tick(S9uPlay *p, uint32_t now, int running, uint32_t play) {
  if (s9u_play_state(p) != S9U_PLAY_ST_HOT) return;
  const int32_t k = __atomic_load_n(&p->kill, __ATOMIC_ACQUIRE);
  if (k) {s9u_play_down(p, k); return;}
  if (running && (p->cur < 0 || (uint32_t)p->cur != play)) {   /* a new play: a new record */
    s9u_play_finish(p);
    p->cur = (int)play;
    S9uPlayRec *q = &p->rec[play % S9U_PLAY_PLAYS];
    for (uint32_t i = 0; i < sizeof *q; ++i) ((uint8_t *)q)[i] = 0;
    q->idx = play;
    for (unsigned c = 0; c < 2; ++c) {p->gn[c] = 0; for (unsigned f = 0; f < 3; ++f) {p->s1[c][f] = 0; p->s2[c][f] = 0;}}
    if (play + 1 > p->nrec) p->nrec = play + 1;
  }
  if (!running && p->cur >= 0) s9u_play_finish(p);
  if (p->cur >= 0) {S9uPlayRec *q = &p->rec[(uint32_t)p->cur % S9U_PLAY_PLAYS]; for (unsigned c = 0; c < 2; ++c) for (unsigned i = 0; i < S9U_PLAY_WIN; ++i) if (p->wpk[c][i] > q->wpk[c]) q->wpk[c] = p->wpk[c][i];}
  const uint32_t dn = s9u_play_done(p);
  if (__atomic_load_n(&p->o->box->wdbad, __ATOMIC_ACQUIRE) != p->b0) {s9u_play_down(p, S9U_PLAY_F_WDBAD); return;}
  if (dn != p->lastdn) {p->lastdn = dn; p->t_prog = now;}
  else if (__atomic_load_n(&p->sent, __ATOMIC_ACQUIRE) > dn && (int32_t)(now - p->t_prog) > (int32_t)S9U_PLAY_STALL_US) {s9u_play_down(p, S9U_PLAY_F_STALL); return;}
  if (!running && __atomic_load_n(&p->idle, __ATOMIC_ACQUIRE)) {   /* hot and idle: digital silence queued */
    p->wlock(p->wctx, 1);
    while (__atomic_load_n(&p->sent, __ATOMIC_ACQUIRE) - s9u_play_done(p) < S9U_PLAY_FEED && !s9u_play_write_locked(p, 0, S9U_PLAY_PERIOD)) p->zw++;
    p->wlock(p->wctx, 0);
    const int32_t k2 = __atomic_load_n(&p->kill, __ATOMIC_ACQUIRE);
    if (k2) {s9u_play_down(p, k2); return;}
  }
  for (unsigned i = 0; i < S9U_PLAY_RD_MAX; ++i) {
    const int e = s9u_play_read(p);
    if (e < 0) return;
    if (!e) break;
  }
  if ((int32_t)(now - p->t_chk) >= (int32_t)S9U_PLAY_CHK_US) {
    p->t_chk = now;
    const int e = s9u_amp_check(p->o, &p->r, 1);
    if (e) {s9u_play_down(p, e); return;}
  }
  const uint32_t ia = __atomic_load_n(&p->idle_at, __ATOMIC_ACQUIRE);
  if (!running && __atomic_load_n(&p->idle, __ATOMIC_ACQUIRE) && (int32_t)(now - ia) >= (int32_t)S9U_PLAY_IDLE_US) {   /* signed: an older now never counts */
    const uint32_t ms = (now - p->idle_at) / 1000u;
    s9u_play_down(p, S9U_PLAY_ST_COLD);
    if (s9u_play_state(p) == S9U_PLAY_ST_COLD) p->idle_ms = ms;
  }
}
#endif
