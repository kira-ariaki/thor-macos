/* S9uAus.h (audio6a, B4b98; mac-gpu/audio6/NOTES.md): the S9U back end of upstream's ShengAudio service.
 *
 * The audio server plug-in (hal/ShengAudioPlugIn.c, unchanged, already in the payload) writes 16-bit stereo frames into the playback
 * ring at sample time t % ring_frames of one timeline anchored at service start (package/ShengAudioAbi.h). s9u_aus_tick takes
 * 480-frame periods out of the ring S9U_AUS_LEAD_TAKE frames before they play, as upstream AudioProbe.cpp submit() does for the DSP,
 * clears what it took and counts: periods, late periods, holes, starts and stops, per channel peak and non-zero frames, the peak the
 * clamp would send (-6 dBFS since audio8a), the plug-in's write-ahead and the take's lag; per uptime second the same (kern.s9u_aus).
 * Level 1 (audio6a, the only level B4b98 builds) calls no operation of the ops table: no power, no WRITE. Level 2 (audio6b) clamps
 * every sample, checks the clamp again before the write and calls ops->power / ops->write.
 * The clamp scales, not clips: y = (x * S9U_AUS_CLAMP_NUM) >> 15, |y| <= S9U_AUS_CLAMP_MAX for every int16 x. audio8a (B4b105):
 * 16423 = -6 dBFS of 16-bit full scale (B4b104 ramp: linear to -8 dBFS, IMON 8 % compressed at -4, clipped at 0; the device owner's daily
 * ceiling between them, mac-gpu/audio8a/NOTES.md 2). B4b99 .. B4b104: 3277 (-20 dBFS).
 * audio6b (B4b99): level 2 is built (AdspProbe.cpp kAusLevel). ops->power(1) may answer > 0 = pending (the amplifiers power up on
 * another thread): want stays, the start is retried at the next tick. While pending the periods are drained as a running take would
 * (cleared at the same lead, counted in pend, nothing written): the plug-in adds its mix into the ring, so a period left there would
 * be added to one lap (1.36 s) later. The sound of the power-up time is lost (audio6b/NOTES.md). ops->power(-1) = the clamp check
 * refused a period (the engine latches a fault); a failed write stops the output as the guard does. A resync clears the frames it
 * skips behind the play position, never those the plug-in may already have written ahead (S9U_AUS_LEAD_PUB + one period past now).
 * Pure C, no kernel headers: host-tested by test/austest.c. */
#ifndef S9U_AUS_H
#define S9U_AUS_H
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
#define S9U_AUS_SA static_assert
#else
#define S9U_AUS_SA _Static_assert
#endif

enum {
    S9U_AUS_PERIOD = 480,             /* SHENG_AUDIO_PERIOD_FRAMES, 10 ms */
    S9U_AUS_RING = 65536,             /* SHENG_AUDIO_RING_FRAMES */
    S9U_AUS_CH = 2,                   /* SHENG_AUDIO_OUT_CHANNELS: left = ASP RX1 (amps 0/1), right = RX2 (amps 2/3) in audio6b */
    S9U_AUS_LEAD_TAKE = 4 * 480,      /* a period is taken this many frames before it plays (upstream's measured DSP lead 1600..2000) */
    S9U_AUS_LEAD_PUB = 30 * 480,      /* lead_frames published to the plug-in (upstream kLeadFrames, 300 ms) */
    S9U_AUS_DRIFT = 3 * 480,          /* a take later than this resynchronises (upstream kDriftLimit) */
    S9U_AUS_BURST = 16,               /* periods one tick may take */
    S9U_AUS_CLAMP_NUM = 16423,        /* audio8a: -6 dBFS: 32768 x 10^(-6/20) = 16422.9 (B4b99 .. B4b104: 3277, -20 dBFS) */
    S9U_AUS_CLAMP_MAX = 16423,        /* |(x * 16423) >> 15| <= 16423 for every int16 x (-32768 -> -16423) */
    S9U_AUS_PLAYS = 8,
    S9U_AUS_GAP = 64,                 /* audio7: an interior silent run this long is a gap (as a hole's 64) */
    S9U_AUS_SECS = 128,               /* one bucket per uptime second, the newest 128 (kern.s9u_aus prints them) */
    S9U_AUS_LV_COUNT = 1,             /* audio6a: count only */
    S9U_AUS_LV_PLAY = 2,              /* audio6b: clamp, power, write */
    S9U_AUS_ST_PUBLISHED = 4          /* native_s9u_aus[0] once the service is up */
};
S9U_AUS_SA(S9U_AUS_RING % S9U_AUS_PERIOD != 0, "the ring is not a multiple of the period: takes wrap (upstream i531)");
S9U_AUS_SA(S9U_AUS_LEAD_TAKE < S9U_AUS_LEAD_PUB, "periods are taken after the plug-in wrote them");
/* audio8c: the take line (a period is taken once its end is this close to now) and the margin the plug-in's write-ahead keeps over it
 * with its constant 2400-frame safety offset (hal/ShengAudioPlugIn.c kSafetyOffset); B4b100 .. B4b107 measured 2385 .. 2432 (0 .. 32). */
enum {S9U_AUS_TAKE_LINE = S9U_AUS_LEAD_TAKE + S9U_AUS_PERIOD, S9U_AUS_WA_MARGIN = 240};
S9U_AUS_SA(S9U_AUS_TAKE_LINE == 2400 && S9U_AUS_WA_MARGIN == S9U_AUS_PERIOD / 2, "take line 2400, margin 5 ms");
S9U_AUS_SA(S9U_AUS_CLAMP_NUM == 16423 && S9U_AUS_CLAMP_MAX == S9U_AUS_CLAMP_NUM, "audio8a: -6 dBFS");
/* 16423 is the integer nearest 32768 x 10^(-0.3): (2N - 1)^2 < 4 x 32768^2 x 10^(-0.6) < (2N + 1)^2, 10^(-0.6) = 0.25118864.. */
S9U_AUS_SA((2ull * S9U_AUS_CLAMP_NUM - 1) * (2ull * S9U_AUS_CLAMP_NUM - 1) * 100000000ull < 4ull * 32768 * 32768 * 25118864ull &&
           (2ull * S9U_AUS_CLAMP_NUM + 1) * (2ull * S9U_AUS_CLAMP_NUM + 1) * 100000000ull > 4ull * 32768 * 32768 * 25118865ull, "-6 dBFS, rounded");

/* S9U_AUS_TEST_CLAMP_NUM: host test only (test/austest.c second build), a broken clamp that proves the second check before a write
 * refuses; test/static6a.py checks no kernel file defines it. */
#ifdef S9U_AUS_TEST_CLAMP_NUM
#define S9U_AUS_CN S9U_AUS_TEST_CLAMP_NUM
#else
#define S9U_AUS_CN S9U_AUS_CLAMP_NUM
#endif
static inline int16_t s9u_aus_clamp(int16_t x) {return (int16_t)(((int32_t)x * S9U_AUS_CN) >> 15);}

typedef struct {
    int (*power)(void *cookie, int on);   /* on 1: 0 running, > 0 pending (retry), < 0 refused; on 0 stopped; on -1 the clamp check refused */
    int (*write)(void *cookie, const int16_t *frames, uint32_t count, uint64_t period);   /* 0 sent */
    void *cookie;
} S9uAusOps;

/* audio7 (B4b100): per play also lp (periods holding sound), gap (silent runs of S9U_AUS_GAP frames or more with sound before and after,
 * across periods: leading and trailing silence never count), gx (the longest such run), and the plug-in's written frames against the
 * timeline over the play: w0 / w1 out_written at the first / last take, n0 / n1 those takes' period numbers (wf = w1 - w0,
 * tf = (n1 - n0) x period). srun / snd: the open silent run and whether sound was seen.
 * audio7b (B4b101): w0 / n0 are taken at the first take after the plug-in's first fresh write of this play (out_written above ws, its
 * value when the play started; fw set then). B4b100 took them at the play's first take, before the plug-in had written, so w0 held the
 * previous play's end and wf carried the idle time between plays (wf / tf 1.1842 for lg). */
typedef struct {uint32_t t, periods, pkl, pkr, nzl, nzr, lp, gap, gx, srun, snd, fw; uint64_t w0, w1, n0, n1, ws;} S9uAusPlay;
/* Per uptime second: a reader brackets a play with two uptime reads and sums the seconds between, so reads never reset anything. */
typedef struct {uint32_t sec, periods, pkl, pkr, ck, nzl, nzr, late; int32_t wa; uint32_t wa_seen;} S9uAusSec;   /* audio8c: wa per second */

typedef struct {
    uint32_t level;
    uint32_t req[4], refused;         /* plug-in requests by selector (ShengAudioAbi.h 0..3) and refused ones */
    uint32_t want;                    /* bit 0 output (ShengAudioOutputRunning), bit 1 input */
    uint32_t running;
    uint64_t next;                    /* the next period to take */
    uint32_t starts, stops, periods, late, holes, resyncs, fail, guard;
    uint32_t pkl, pkr, ck, nzl, nzr;  /* over the boot */
    int32_t wa_min, wa_max, lag_max;  /* plug-in write-ahead (frames past now) at takes it had written recently; worst take lag */
    uint32_t wa_seen, nplays;
    uint32_t skipped;                 /* audio6b: frames a start or resync skipped (and cleared) */
    uint32_t pend, wfail, pticks;     /* audio6b: periods drained while a start waited for the power-up; failed writes; such ticks */
    uint64_t pnext;                   /* audio6b: the next period to drain while pending (0: not pending) */
    S9uAusPlay plays[S9U_AUS_PLAYS];
    uint32_t sec;                     /* uptime second of the current take (set by the caller of s9u_aus_tick) */
    S9uAusSec secs[S9U_AUS_SECS];
    int16_t scratch[S9U_AUS_PERIOD * S9U_AUS_CH];
} S9uAus;

/* The shared view a take needs: the ring and the plug-in's marks (ShengAudioControl fields). */
typedef struct {
    int16_t *ring;
    volatile uint64_t *out_written, *out_written_host, *out_frames;
    volatile uint32_t *state;
} S9uAusShared;

static inline void s9u_aus_init(S9uAus *a, uint32_t level) {memset(a, 0, sizeof *a); a->level = level;}

static inline S9uAusSec *s9u_aus_bucket(S9uAus *a) {
    S9uAusSec *b = &a->secs[a->sec % S9U_AUS_SECS];
    if (b->sec != a->sec) {memset(b, 0, sizeof *b); b->sec = a->sec;}
    return b;
}

/* 0 accepted, -1 refused (an unknown selector). Runs in the plug-in's StartIO / StopIO call. A start of a stopped output clears the
 * ring here, before StartIO returns and so before the audio server writes its first IO cycle (the plug-in adds each IO context's mix
 * into the ring, so frames left from the last run must go; clearing it at the thread's next tick instead lost the first 300 ms). */
static inline int s9u_aus_req(S9uAus *a, const S9uAusShared *s, uint32_t selector) {
    if (selector > 3) {a->refused++; return -1;}
    a->req[selector]++;
    if (selector == 0 && !a->running && s && s->ring) memset(s->ring, 0, (size_t)S9U_AUS_RING * S9U_AUS_CH * 2);
    if (selector == 0) __atomic_or_fetch(&a->want, 1u, __ATOMIC_ACQ_REL);
    else if (selector == 1) __atomic_and_fetch(&a->want, ~1u, __ATOMIC_ACQ_REL);
    else if (selector == 2) __atomic_or_fetch(&a->want, 2u, __ATOMIC_ACQ_REL);
    else __atomic_and_fetch(&a->want, ~2u, __ATOMIC_ACQ_REL);
    return 0;
}

/* Takes period n out of the ring into scratch, clears the ring there, counts. recent: how old (host ticks) the plug-in's last write
 * may be for a period it has not written to count as late (upstream: 100 ms). */
static inline void s9u_aus_take(S9uAus *a, const S9uAusShared *s, uint64_t n, uint64_t now_host, uint64_t recent) {
    const uint32_t at = (uint32_t)((n * S9U_AUS_PERIOD) % S9U_AUS_RING);
    const uint32_t head = S9U_AUS_RING - at < S9U_AUS_PERIOD ? S9U_AUS_RING - at : S9U_AUS_PERIOD;
    int16_t *d = a->scratch;
    memcpy(d, s->ring + at * S9U_AUS_CH, head * S9U_AUS_CH * 2);
    memset(s->ring + at * S9U_AUS_CH, 0, head * S9U_AUS_CH * 2);
    if (head < S9U_AUS_PERIOD) {
        memcpy(d + head * S9U_AUS_CH, s->ring, (S9U_AUS_PERIOD - head) * S9U_AUS_CH * 2);
        memset(s->ring, 0, (S9U_AUS_PERIOD - head) * S9U_AUS_CH * 2);
    }
    const uint64_t written = *s->out_written, end = (n + 1) * S9U_AUS_PERIOD;
    const int fresh = now_host - *s->out_written_host < recent;
    S9uAusSec *b = s9u_aus_bucket(a);
    if (fresh && written < end) {a->late++; b->late++;}
    S9uAusPlay *pp = a->nplays ? &a->plays[(a->nplays - 1) % S9U_AUS_PLAYS] : (S9uAusPlay *)0;   /* audio7 */
    if (pp && !pp->fw && written > pp->ws) {pp->fw = 1; pp->w0 = written; pp->n0 = n;}   /* audio7b: the plug-in has written in this play */
    if (pp && pp->fw) {pp->w1 = written; pp->n1 = n;}
    uint32_t pl = 0, pr = 0, nl = 0, nr = 0, ck = 0, run = 0, longest = 0, loud = 0;
    for (uint32_t i = 0; i < S9U_AUS_PERIOD; ++i) {
        const int16_t l = d[2 * i], r = d[2 * i + 1];
        const uint32_t al = (uint32_t)(l < 0 ? -(int32_t)l : l), ar = (uint32_t)(r < 0 ? -(int32_t)r : r);
        if (al > pl) pl = al;
        if (ar > pr) pr = ar;
        nl += l != 0; nr += r != 0;
        const int quiet = l == 0 && r == 0;
        run = quiet ? run + 1 : 0;
        if (run > longest) longest = run;
        loud += !quiet;
        if (pp) {   /* audio7: interior gaps across periods */
            if (quiet) pp->srun++;
            else {
                if (pp->snd && pp->srun >= S9U_AUS_GAP) {pp->gap++; if (pp->srun > pp->gx) pp->gx = pp->srun;}
                pp->srun = 0; pp->snd = 1;
            }
        }
        const int16_t cl = s9u_aus_clamp(l), cr = s9u_aus_clamp(r);
        const uint32_t acl = (uint32_t)(cl < 0 ? -(int32_t)cl : cl), acr = (uint32_t)(cr < 0 ? -(int32_t)cr : cr);
        if (acl > ck) ck = acl;
        if (acr > ck) ck = acr;
        if (a->level >= S9U_AUS_LV_PLAY) {d[2 * i] = cl; d[2 * i + 1] = cr;}
    }
    if (written >= end && longest >= 64 && loud) a->holes++;
    a->periods++; b->periods++;
    if (pl > a->pkl) a->pkl = pl;
    if (pr > a->pkr) a->pkr = pr;
    if (ck > a->ck) a->ck = ck;
    a->nzl += nl; a->nzr += nr;
    if (pl > b->pkl) b->pkl = pl;
    if (pr > b->pkr) b->pkr = pr;
    if (ck > b->ck) b->ck = ck;
    b->nzl += nl; b->nzr += nr;
    if (a->nplays) {
        S9uAusPlay *p = &a->plays[(a->nplays - 1) % S9U_AUS_PLAYS];
        p->periods++; p->nzl += nl; p->nzr += nr; p->lp += loud != 0;
        if (pl > p->pkl) p->pkl = pl;
        if (pr > p->pkr) p->pkr = pr;
    }
    if (s->out_frames) *s->out_frames += S9U_AUS_PERIOD;
}

/* audio6b: clear the ring frames [from, to) a resync skips, but never a ring position that a frame the plug-in may have written ahead
 * (up to S9U_AUS_LEAD_PUB + one period past now) shares; at most one ring. */
static inline void s9u_aus_clear(S9uAus *a, const S9uAusShared *s, uint64_t from, uint64_t to, uint64_t now_frames) {
    const uint64_t keep = now_frames + S9U_AUS_LEAD_PUB + S9U_AUS_PERIOD;
    uint64_t lo = keep > S9U_AUS_RING && keep - S9U_AUS_RING > from ? keep - S9U_AUS_RING : from;
    if (to > from) a->skipped += (uint32_t)(to - from);
    for (; lo < to; ++lo) {const uint32_t i = (uint32_t)(lo % S9U_AUS_RING); s->ring[2 * i] = 0; s->ring[2 * i + 1] = 0;}
}

/* 1 when every sample of scratch is inside the clamp (checked again before a write, audio6b). */
static inline int s9u_aus_inside(const S9uAus *a) {
    for (uint32_t i = 0; i < S9U_AUS_PERIOD * S9U_AUS_CH; ++i)
        if (a->scratch[i] > S9U_AUS_CLAMP_MAX || a->scratch[i] < -S9U_AUS_CLAMP_MAX) return 0;
    return 1;
}

/* One step of the service thread. now_frames: the timeline frame that plays now; t: uptime s (play records). */
static inline void s9u_aus_tick(S9uAus *a, const S9uAusShared *s, uint64_t now_frames, uint64_t now_host, uint64_t recent,
                                const S9uAusOps *ops, uint32_t t) {
    a->sec = t;
    const int play = a->level >= S9U_AUS_LV_PLAY && ops;
    const uint32_t want = __atomic_load_n(&a->want, __ATOMIC_ACQUIRE) & 1u;
    if (!want && a->pnext) a->pnext = 0;   /* audio6b: a stop while pending ends the drain */
    if (want && !a->running) {
        if (play) {
            const int pr = ops->power(ops->cookie, 1);
            if (pr < 0) {a->fail++; __atomic_and_fetch(&a->want, ~1u, __ATOMIC_ACQ_REL); return;}
            if (pr > 0) {   /* audio6b: powering up elsewhere: drain at the take's lead */
                a->pticks++;
                if (!a->pnext) a->pnext = (now_frames + S9U_AUS_PERIOD - 1) / S9U_AUS_PERIOD;
                if ((int64_t)now_frames - (int64_t)(a->pnext * S9U_AUS_PERIOD) > S9U_AUS_DRIFT) a->pnext = (now_frames + S9U_AUS_PERIOD - 1) / S9U_AUS_PERIOD;
                for (unsigned k = 0; k < S9U_AUS_BURST && a->pnext * S9U_AUS_PERIOD <= now_frames + S9U_AUS_LEAD_TAKE; ++k, ++a->pnext) {
                    s9u_aus_clear(a, s, a->pnext * S9U_AUS_PERIOD, (a->pnext + 1) * S9U_AUS_PERIOD, 0); a->pend++;
                }
                return;
            }
        }
        a->running = 1; a->starts++;
        a->next = (now_frames + S9U_AUS_PERIOD - 1) / S9U_AUS_PERIOD;
        if (a->pnext > a->next) a->next = a->pnext;   /* audio6b: never take a period the drain already cleared */
        a->pnext = 0;
        S9uAusPlay *p = &a->plays[a->nplays % S9U_AUS_PLAYS];
        memset(p, 0, sizeof *p); p->t = t; p->ws = s->out_written ? *s->out_written : 0; a->nplays++;   /* audio7b: ws */
        if (s->state) __atomic_or_fetch(s->state, 1u, __ATOMIC_ACQ_REL);
    } else if (!want && a->running) {
        a->running = 0; a->stops++;
        if (play) ops->power(ops->cookie, 0);
        if (s->state) __atomic_and_fetch(s->state, ~1u, __ATOMIC_ACQ_REL);
    }
    if (!a->running) return;
    /* lag: how long ago the next untaken period started to play (<= 0 while the thread keeps up) */
    const int64_t lag = (int64_t)now_frames - (int64_t)(a->next * S9U_AUS_PERIOD);
    if (lag > a->lag_max) a->lag_max = (int32_t)lag;
    if (lag > S9U_AUS_DRIFT) {
        a->resyncs++;
        const uint64_t nn = (now_frames + S9U_AUS_PERIOD - 1) / S9U_AUS_PERIOD;
        s9u_aus_clear(a, s, a->next * S9U_AUS_PERIOD, nn * S9U_AUS_PERIOD, now_frames);   /* audio6b */
        a->next = nn;
    }
    for (unsigned k = 0; k < S9U_AUS_BURST && a->next * S9U_AUS_PERIOD <= now_frames + S9U_AUS_LEAD_TAKE; ++k) {
        if (now_host - *s->out_written_host < recent) {
            const int32_t wa = (int32_t)((int64_t)*s->out_written - (int64_t)now_frames);
            if (!a->wa_seen || wa < a->wa_min) a->wa_min = wa;
            if (!a->wa_seen || wa > a->wa_max) a->wa_max = wa;
            a->wa_seen++;
            S9uAusSec *wb = s9u_aus_bucket(a);   /* audio8c: the least write-ahead in this uptime second */
            if (!wb->wa_seen || wa < wb->wa) wb->wa = wa;
            wb->wa_seen++;
        }
        s9u_aus_take(a, s, a->next, now_host, recent);
        if (play) {
            if (!s9u_aus_inside(a)) {
                a->guard++; __atomic_and_fetch(&a->want, ~1u, __ATOMIC_ACQ_REL); a->running = 0; a->stops++; ops->power(ops->cookie, -1);
                if (s->state) __atomic_and_fetch(s->state, ~1u, __ATOMIC_ACQ_REL);
                return;
            }
            if (ops->write(ops->cookie, a->scratch, S9U_AUS_PERIOD, a->next)) {   /* audio6b: the engine refused: stop */
                a->fail++; a->wfail++; __atomic_and_fetch(&a->want, ~1u, __ATOMIC_ACQ_REL); a->running = 0; a->stops++; ops->power(ops->cookie, 0);
                if (s->state) __atomic_and_fetch(s->state, ~1u, __ATOMIC_ACQ_REL);
                return;
            }
        }
        a->next++;
    }
}

/* The start of the output is decided: it runs, or it was refused or taken back. Read without the lock. */
static inline int s9u_aus_settled(const S9uAus *a) {return __atomic_load_n(&a->running, __ATOMIC_ACQUIRE) || !(__atomic_load_n(&a->want, __ATOMIC_ACQUIRE) & 1u);}

/* Sum of the buckets for seconds t0..t1 (both included) that are still held: periods, peaks (max), non-zero frames, clamp peak. */
static inline S9uAusSec s9u_aus_range(const S9uAus *a, uint32_t t0, uint32_t t1) {
    S9uAusSec s; memset(&s, 0, sizeof s); s.sec = t0;
    for (uint32_t i = 0; i < S9U_AUS_SECS; ++i) {
        const S9uAusSec *b = &a->secs[i];
        if (!b->periods || b->sec < t0 || b->sec > t1) continue;
        s.periods += b->periods; s.nzl += b->nzl; s.nzr += b->nzr; s.late += b->late;
        if (b->pkl > s.pkl) s.pkl = b->pkl;
        if (b->pkr > s.pkr) s.pkr = b->pkr;
        if (b->ck > s.ck) s.ck = b->ck;
    }
    return s;
}

#endif
