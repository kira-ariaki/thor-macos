/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor audio: the session with the audio DSP and the order of everything around it. One thread (ThorAud.cpp) runs tac_start once and
 * tac_step for ever; tac_receive runs on the DSP thread, tac_power and tac_write on the service thread of AdspProbe.cpp (S9uAus.h ops).
 * A command that gets no answer means that the DSP may be gone and with it the clocks of the LPASS registers: from then on no such
 * register is touched, and the codec is silenced with its reset pin. A refused command is undone in order. Both latch until the reboot.
 * Host test: tests/thor_aud_core_host.cpp. */
#ifndef THOR_AUD_CORE_H
#define THOR_AUD_CORE_H
#include <string.h>
#include "ShengAudioReach.h"
#include "ThorAudGpr.h"
#include "ThorAudHw.h"
#include "ThorSpk.h"

enum {TAC_LV_ASK = 1, TAC_LV_CODEC = 2, TAC_LV_OUT = 3, TAC_LV_IN = 4};
enum {   /* state */
    TAC_OFF, TAC_WAIT, TAC_READY, TAC_CODEC, TAC_SERVING,
    TAC_E_CHANNEL = -1, TAC_E_SPF = -2, TAC_E_COMMAND = -3, TAC_E_LOST = -4, TAC_E_PLATFORM = -5, TAC_E_STREAM = -6   /* the codec's: TAH_E_* */
};
#define TAC_WAIT_MS 2000u
#define TAC_KEEP_MS 5000u        /* the headphone path stays up this long after the last sound */
#define TAC_STALL_MS 1000u
#define TAC_SPK_MS 100u
#define TAC_SPK_VOL_MS 50u        /* the same with thor-vol */
#define TAC_SPK_RISE_MS 20u       /* between two fade steps */
#define TAC_SPK_PEAK 8211         /* -12 dBFS */
#define TAC_SPK_PEAK_FULL 16423   /* -6 dBFS, the service's own limit: thor-vol=4 only */
#define TAC_JACK_MS 250u          /* between two looks at the socket */
#define TAC_HPH_CUT 8            /* the headphone amplifier 12 dB below 0 dB */
#define TAC_IN_JUMP 4800         /* frames the capture position may be off the timeline */
typedef struct {
    void *c;
    int (*send)(void *c, const void *packet, uint32_t bytes);       /* 0 queued */
    void (*wait)(void *c, uint32_t ms);                             /* until tac_receive, tac_power or ms */
    void (*lock)(void *c, int take);
    uint64_t (*ms)(void *c);
    void (*sync)(void *c, void *at, uint32_t bytes);                /* clean and invalidate the CPU's cache */
    int (*rail)(void *c);                                           /* the codec's 1.8 V */
    int (*in_want)(void *c);
    int (*in_ring)(void *c, int open, int16_t **ring, uint32_t *frames, volatile uint64_t **written);
    uint64_t (*now_frames)(void *c);
} ThorAudOps;
typedef struct {
    ThorAudOps o;
    ThorAudHw hw;
    const ThorSpkOps *spk;         /* thor-aud=6 and up: the speakers in place of codec, headphones and microphones; else null */
    int spk_mic;                   /* thor-aud=18: the internal microphone beside the speakers */
    int spk_silent, spk_clock;     /* level 6: only zeros are sent; the I2S bit clock is granted */
    int spk_vol;                   /* thor-vol, 0 without it */
    int spk_ahead;                 /* thor-aud=28: loaded ahead of the sound without thor-vol too */
    int jack_on, jack_out;         /* thor-aud=48 and 58: the socket is watched; 58: a plug in it takes the sound */
    int plugged, hph, jack_error;  /* a plug is in; the graph ends at the headphones; why the socket is no longer watched */
    uint32_t jack_events; uint64_t jack_at;
    int spk_loaded, spk_rising;    /* with either: loaded ahead of the sound, off and muted; the volume is still rising */
    uint64_t spk_at, spk_rise_at;  /* the last check of the amplifiers; the last fade step */
    unsigned level;
    int state, error, failed_kind;
    uint32_t status;               /* the DSP's last refusal */
    uint8_t *shm;                  /* THOR_AUD_SHM_BYTES */
    uint64_t dsp;                  /* the same, as the DSP addresses it */
    uint32_t handle, token, opened;   /* opened: bit 0 playback, 1 capture */
    /* under the lock */
    int up, want_out, out_on, dead;
    uint32_t wait_token;           /* the command waited for */
    int answered;
    GprCommand expect;
    ArAnswer got;
    uint32_t out_token[THOR_AUD_OUT_SLOTS], in_token[THOR_AUD_IN_SLOTS], in_bytes[THOR_AUD_IN_SLOTS];   /* 0: free; in_bytes: filled */
    uint64_t out_at;               /* the last answer to a WRITE, or the first WRITE after a pause */
    /* the audio thread's */
    int in_on, in_live, in_error, headset, headset_on, asked_off;   /* in_live: READs are queued */
    uint64_t off_at, in_at, in_pos;
    unsigned in_next;
    int16_t *ring;
    uint32_t ring_frames;
    volatile uint64_t *written;
    /* counters */
    uint32_t writes, write_done, dropped, reads, read_done, jumps, strange, outs, ins, in_peak;
    ArAnswer scratch;              /* the DSP thread's */
} ThorAud;

static inline void tac_lock(ThorAud *a, int take) {a->o.lock(a->o.c, take);}
static inline uint32_t tac_token(ThorAud *a) {const uint32_t t = __atomic_add_fetch(&a->token, 1u, __ATOMIC_RELAXED); return t ? t : __atomic_add_fetch(&a->token, 1u, __ATOMIC_RELAXED);}
static inline void tac_up(ThorAud *a, int up) {
    tac_lock(a, 1);
    if (!up && a->up) a->dead = 1;   /* the DSP closed the channel: not expected while it lives */
    a->up = up;
    tac_lock(a, 0);
}
/* The DSP thread: one packet. */
static inline void tac_receive(ThorAud *a, const uint8_t *data, uint32_t length) {
    ArAnswer *n = &a->scratch;
    const int kind = ar_parse(data, length, n);
    if (kind == ArBad || n->src_domain != GPR_DOMAIN_ADSP || (n->dst_port != THOR_AUD_PORT && n->dst_port != THOR_AUD_PRM_PORT)) {a->strange++; return;}
    tac_lock(a, 1);
    int known = 0;
    if (a->wait_token && !a->answered && n->token == a->wait_token) {
        const int state = kind == ArFrameworkState;
        const int matched = state ? 0 : ar_answer_matches(&a->expect, n);
        /* a good basic result to a command that has an answer of its own is not that answer yet */
        if (state || matched == GprMatchedResponse || (matched == GprMatchedBasic && (n->status || a->expect.expected_opcode == GPR_OP_BASIC_RESULT))) {
            a->got = *n; a->answered = 1;
        }
        known = 1;
    }
    for (unsigned i = 0; i < THOR_AUD_OUT_SLOTS && !known; ++i)
        if (a->out_token[i] && a->out_token[i] == n->token) {
            known = 1;
            if (kind == ArWriteDone || (kind == ArBasicResult && n->status)) {
                a->out_token[i] = 0; a->write_done++; a->out_at = a->o.ms(a->o.c);
                if (n->status) a->status = n->status;
            }
        }
    for (unsigned i = 0; i < THOR_AUD_IN_SLOTS && !known; ++i)
        if (a->in_token[i] && a->in_token[i] == n->token) {
            known = 1;
            if (kind == ArReadDone || (kind == ArBasicResult && n->status)) {
                a->in_bytes[i] = kind == ArReadDone && !n->status && !n->offset && n->data_bytes == THOR_AUD_IN_BYTES ? THOR_AUD_IN_BYTES : 1u;
                a->read_done++;
            }
        }
    if (!known) a->strange++;
    tac_lock(a, 0);
}

static inline int tac_fail(ThorAud *a, int e) {if (!a->error) a->error = e; return e;}
static inline int tac_command(ThorAud *a, unsigned kind) {
    uint8_t b[THOR_AUD_MAX];
    const uint32_t token = tac_token(a), n = thor_aud_build(b, kind, token, kind == TAG_MAP ? a->dsp : 0, a->handle);
    const uint32_t response = kind == TAG_MAP ? AR_OP_MEM_MAP_DONE : tag_opcode(kind) == AR_OP_PRM_REQUEST ? AR_OP_PRM_REQUEST_DONE :
        tag_opcode(kind) == AR_OP_PRM_RELEASE ? AR_OP_PRM_RELEASE_DONE : GPR_OP_BASIC_RESULT;
    if (!n || gpr_command_init(&a->expect, b, n, response) != GprOk) {a->failed_kind = (int)kind; return TAC_E_COMMAND;}
    tac_lock(a, 1);
    a->answered = 0; a->wait_token = token;
    int dead = a->dead || !a->up;
    tac_lock(a, 0);
    const uint64_t end = a->o.ms(a->o.c) + TAC_WAIT_MS;
    int sent = 0, answered = 0;
    while (!dead) {
        if (!sent) sent = !a->o.send(a->o.c, b, n);
        a->o.wait(a->o.c, sent ? 100 : 5);
        tac_lock(a, 1);
        answered = a->answered; dead = a->dead;
        tac_lock(a, 0);
        if (answered || a->o.ms(a->o.c) >= end) break;
    }
    tac_lock(a, 1);
    a->wait_token = 0;
    if (!answered && kind != TAG_SPF) a->dead = 1;
    tac_lock(a, 0);
    if (!answered) {a->failed_kind = (int)kind; return TAC_E_LOST;}
    if (kind == TAG_SPF) return a->got.kind == ArFrameworkState && a->got.status == 1 ? 0 : TAC_E_SPF;
    if (a->got.status) {a->status = a->got.status; a->failed_kind = (int)kind; return TAC_E_COMMAND;}
    if (kind == TAG_MAP && !(a->handle = a->got.handle)) {a->failed_kind = (int)kind; return TAC_E_COMMAND;}
    return 0;
}
static inline int tac_commands(ThorAud *a, unsigned from, unsigned to) {
    for (unsigned k = from; k <= to; ++k) {const int e = tac_command(a, k); if (e) return e;}
    return 0;
}
/* Asks the DSP for a sign of life. Before every group of LPASS accesses that follows a pause: a DSP that died took the clocks along. */
static inline int tac_alive(ThorAud *a) {
    const int e = tac_command(a, TAG_SPF);
    if (e) {tac_lock(a, 1); a->dead = 1; tac_lock(a, 0);}
    return e ? TAC_E_LOST : 0;
}
/* The amplifiers first, over I2C, which needs no DSP. The I2S pins are touched only while the DSP answers. */
static inline int tac_spk_down(ThorAud *a, int fault) {
    tac_lock(a, 1); a->out_on = 0; const int dead = a->dead; tac_lock(a, 0);
    a->spk_loaded = a->spk_rising = 0;
    a->spk->down(fault);
    if (dead) return TAC_E_LOST;
    int e = a->spk_clock ? tac_command(a, TAG_SPK_STOP) : tac_alive(a);
    if (e == TAC_E_LOST) return e;
    const int p = a->spk->pins(0);
    if (!e) e = p;
    if (a->spk_clock) {a->spk_clock = 0; const int f = tac_command(a, TAG_BITCLK_OFF); if (!e) e = f;}
    return e;
}
/* After an error: with the DSP answering, back in order; else only the codec's reset pin. */
static inline void tac_silence(ThorAud *a) {
    tac_lock(a, 1); const int hph_on = a->hph && a->out_on; tac_lock(a, 0);
    if (a->spk) {(void)tac_spk_down(a, 1); if (!a->spk_mic && !a->jack_on) return;}   /* the amplifiers first, whichever side failed */
    tac_lock(a, 1);
    int dead = a->dead;
    const int on = a->out_on || hph_on;
    a->out_on = 0;
    tac_lock(a, 0);
    if (!dead && a->hw.voted) dead = tac_alive(a) != 0;
    if (dead) {a->hw.voted = 0; if (a->level >= TAC_LV_CODEC && a->state >= TAC_READY) (void)tah_wr(&a->hw, TAH_TLMM, 4, 0);}
    else if (a->hw.voted) {
        if (on) (void)tah_out_off(&a->hw);
        if (a->in_on) (void)tah_in_off(&a->hw, (unsigned)a->headset_on);
        if (on) (void)tac_command(a, TAG_OUT_STOP);
        if (a->in_on) (void)tac_command(a, TAG_IN_STOP);
    }
    if (a->jack_on && a->state >= TAC_READY) {a->hw.voted = 0; (void)tah_wr(&a->hw, TAH_TLMM, 4, 0);}   /* whatever was lost on the way */
    if (a->in_on) {
        memset(a->ring, 0, a->ring_frames * 2u);
        if (a->spk) {memset(a->shm + THOR_AUD_IN_AT, 0, THOR_AUD_IN_SLOTS * THOR_AUD_IN_BYTES); a->o.sync(a->o.c, a->shm + THOR_AUD_IN_AT, THOR_AUD_IN_SLOTS * THOR_AUD_IN_BYTES);}
        a->in_live = 0;
        __atomic_store_n(a->written, 0, __ATOMIC_RELEASE);
        (void)a->o.in_ring(a->o.c, 0, 0, 0, 0);
        a->in_on = 0;
    }
}

/* ---- the service thread ---- */
static inline int tac_power(ThorAud *a, int on) {   /* 0 running or stopped, 1 not yet, -1 refused */
    tac_lock(a, 1);
    a->want_out = on > 0;
    const int r = on <= 0 ? 0 : a->error || a->dead ? -1 : a->out_on ? 0 : 1;
    tac_lock(a, 0);
    return r;
}
static inline int tac_put(ThorAud *a, const int16_t *frames, uint32_t count, int early) {   /* one period; 0: sent or dropped. early: silence before out_on */
    if (count != THOR_AUD_PERIOD_FRAMES) return -1;
    const uint32_t token = tac_token(a);
    const uint64_t now = a->o.ms(a->o.c);
    unsigned slot = THOR_AUD_OUT_SLOTS, busy = 0;
    tac_lock(a, 1);
    const int on = (a->out_on || early) && !a->dead;
    for (unsigned i = 0; i < THOR_AUD_OUT_SLOTS; ++i) {if (a->out_token[i]) ++busy; else if (slot == THOR_AUD_OUT_SLOTS) slot = i;}
    if (!busy) a->out_at = now;
    const int stalled = busy && now - a->out_at > TAC_STALL_MS;
    if (on && !stalled && slot < THOR_AUD_OUT_SLOTS) a->out_token[slot] = token;
    tac_lock(a, 0);
    if (!on || stalled) return -1;
    if (slot == THOR_AUD_OUT_SLOTS) {a->dropped++; return 0;}
    uint8_t *at = a->shm + slot * THOR_AUD_OUT_BYTES, b[128];
    if (!a->spk) memcpy(at, frames, THOR_AUD_OUT_BYTES);
    else for (uint32_t i = 0; i < 2u * THOR_AUD_PERIOD_FRAMES; ++i) {   /* half of what came (-6 dBFS at most), and never above -12 dBFS; thor-vol=4: what came, never above -6 */
        const int full = a->spk_vol == (int)THOR_SPK_VOL_FULL && !a->hph, top = full ? TAC_SPK_PEAK_FULL : TAC_SPK_PEAK;
        const int32_t v = a->spk_silent || early ? 0 : full ? frames[i] : frames[i] / 2;
        ((int16_t *)(void *)at)[i] = (int16_t)(v > top ? top : v < -top ? -top : v);
    }
    a->o.sync(a->o.c, at, THOR_AUD_OUT_BYTES);
    const uint32_t n = thor_aud_build(b, TAG_WRITE, token, a->dsp + slot * THOR_AUD_OUT_BYTES, a->handle);
    if (!n || a->o.send(a->o.c, b, n)) {tac_lock(a, 1); a->out_token[slot] = 0; tac_lock(a, 0); a->dropped++; return 0;}
    a->writes++;
    return 0;
}
static inline int tac_write(ThorAud *a, const int16_t *frames, uint32_t count) {return tac_put(a, frames, count, 0);}

/* ---- the audio thread ---- */
/* thor-aud=18: rail, codec and capture graph as at level 4, after the speakers' votes, buffer and graph. The two votes and the buffer are
 * shared and never given back; the playback slots end at 0x3c00, the capture slots start at 0x4000. No headphone command is sent. */
static inline int tac_codec_start(ThorAud *a) {
    if (a->o.rail(a->o.c)) return TAC_E_PLATFORM;
    int e = tah_codec_reset(&a->hw);
    if (!e) e = tac_commands(a, TAG_TXCLK_ON, TAG_TXCLK_ON);
    if (!e) e = tac_command(a, TAG_RXCLK_ON);
    if (!e) {a->hw.voted = 1; e = tah_init(&a->hw);}
    return e;
}
static inline int tac_mic_start(ThorAud *a) {
    int e = tac_codec_start(a);
    if (!e) e = tac_commands(a, TAG_IN_OPEN_DEV, TAG_IN_CFG);
    if (!e) a->opened |= 2;
    return e;
}
static inline int tac_in_take(ThorAud *a);
/* The socket is given up, the speakers go on: the codec back into reset. Only a DSP that is gone, or a fault under the headphones, ends all. */
static inline int tac_jack_off(ThorAud *a, int e) {
    if (e == TAC_E_LOST || a->hph) return e;
    a->jack_error = e; a->jack_on = a->plugged = 0; a->hw.voted = 0;
    (void)tah_wr(&a->hw, TAH_TLMM, 4, 0);
    return 0;
}
/* The stopped playback graph is taken down and built again with the other end. */
static inline int tac_route(ThorAud *a, int hph) {
    int e = tac_command(a, hph ? TAG_SPK_CLOSE : TAG_OUT_CLOSE);
    if (!e) e = hph ? tac_commands(a, TAG_OUT_OPEN_DEV, TAG_OUT_OPEN) : tac_commands(a, TAG_SPK_OPEN_DEV, TAG_SPK_OPEN);
    if (!e) e = tac_commands(a, TAG_OUT_CFG, TAG_OUT_CFG_SHM);
    if (!e) a->hph = hph;
    return e;
}
/* Between two I2C transfers: the DSP holds 40 ms of capture, the load of the amplifiers takes most of a second. The result waits for tac_step. */
static inline void tac_spk_idle(void *c) {
    ThorAud *a = (ThorAud *)c;
    if (a->in_live && !a->error && !a->in_error) a->in_error = tac_in_take(a);
}
/* The speakers: registers first (muted, powered down), then the DSP's side. No codec, no rail without the microphone. */
static inline int tac_spk_start(ThorAud *a) {
    int e = a->spk->load();
    if (!e) e = tac_commands(a, TAG_MACRO_ON, TAG_MACRO_ON);
    if (!e) e = tac_command(a, TAG_DCODEC_ON);
    if (!e) e = tac_command(a, TAG_MAP);
    if (!e) e = tac_commands(a, TAG_SPK_OPEN_DEV, TAG_SPK_OPEN);
    if (!e) e = tac_commands(a, TAG_OUT_CFG, TAG_OUT_CFG_SHM);
    if (e) {(void)tac_fail(a, e); tac_silence(a); return e;}
    if (a->spk_vol || a->spk_ahead) a->spk_loaded = 1;   /* the load of 0.8 s is done before the first sound asks */
    else a->spk->down(0);            /* in reset until the first sound */
    if (a->spk_mic) {
        if ((e = tac_mic_start(a))) {(void)tac_fail(a, e); tac_silence(a); return e;}
        a->spk->idle(tac_spk_idle, a);
    }
    if (a->jack_on) {
        a->hw.hph_cut = TAC_HPH_CUT;
        if (!(e = tac_codec_start(a))) e = tah_jack_on(&a->hw);
        if (e && (e = tac_jack_off(a, e))) {(void)tac_fail(a, e); tac_silence(a); return e;}
    }
    a->opened |= 1;
    a->state = TAC_SERVING;
    return 0;
}
/* While the amplifiers start: silence for the DSP, two periods ahead at most. */
static inline void tac_spk_tick(void *c) {
    ThorAud *a = (ThorAud *)c;
    static const int16_t none[2u * THOR_AUD_PERIOD_FRAMES] = {0};
    for (unsigned i = 0; i < 2; ++i) (void)tac_put(a, none, THOR_AUD_PERIOD_FRAMES, 1);
}
static inline int tac_spk_up(ThorAud *a) {   /* the caller silences after an error */
    int e = a->spk_loaded ? 0 : a->spk->load();
    a->spk_loaded = 0;
    if (!e) e = tac_alive(a);
    if (!e) e = a->spk->pins(1);
    if (!e) e = tac_command(a, TAG_BITCLK_ON);
    if (!e) {a->spk_clock = 1; e = tac_commands(a, TAG_SPK_PREPARE, TAG_SPK_START);}
    if (e) return e;
    tac_lock(a, 1);
    for (unsigned i = 0; i < THOR_AUD_OUT_SLOTS; ++i) a->out_token[i] = 0;
    tac_lock(a, 0);
    tac_spk_tick(a);
    e = a->spk->power(tac_spk_tick, a);
    if (!e && !a->spk_silent) e = a->spk->unmute();
    if (!e) e = a->spk->check();
    if (e) return e;
    a->outs++;
    a->spk_at = a->spk_rise_at = a->o.ms(a->o.c);
    a->spk_rising = a->spk_vol != 0;
    tac_lock(a, 1); a->out_on = 1; tac_lock(a, 0);
    return 0;
}
static inline int tac_spk_watch(ThorAud *a, uint64_t now) {
    if (a->spk_rising && now - a->spk_rise_at >= TAC_SPK_RISE_MS) {   /* it plays at 320 steps already: check, then 6 dB more */
        a->spk_at = a->spk_rise_at = now;
        const int e = a->spk->check();
        if (e) return e;
        a->spk_rising = a->spk->raise();
        return a->spk_rising < 0 ? a->spk_rising : 0;
    }
    if (now - a->spk_at < (a->spk_vol ? TAC_SPK_VOL_MS : TAC_SPK_MS)) return 0;
    a->spk_at = now;
    unsigned busy = 0;
    tac_lock(a, 1);
    for (unsigned i = 0; i < THOR_AUD_OUT_SLOTS; ++i) busy += a->out_token[i] != 0;
    const int stalled = busy && now > a->out_at && now - a->out_at > TAC_STALL_MS;
    tac_lock(a, 0);
    return stalled ? TAC_E_STREAM : a->hph ? 0 : a->spk->check();
}
static inline int tac_start(ThorAud *a) {
    a->state = TAC_WAIT;
    int e = TAC_E_SPF;
    for (unsigned i = 0; i < 240 && e; ++i) {   /* the DSP opens the channel seconds after its start */
        tac_lock(a, 1);
        const int up = a->up, dead = a->dead;
        tac_lock(a, 0);
        if (dead) {e = TAC_E_LOST; break;}
        e = up ? tac_command(a, TAG_SPF) : TAC_E_CHANNEL;
        if (e) a->o.wait(a->o.c, 500);
    }
    if (e) return tac_fail(a, e);
    a->state = TAC_READY;
    if (a->spk) return tac_spk_start(a);
    if (a->level < TAC_LV_CODEC) return 0;
    if (a->o.rail(a->o.c)) return tac_fail(a, TAC_E_PLATFORM);
    e = tah_codec_reset(&a->hw);
    if (!e) e = tac_command(a, TAG_MACRO_ON);
    if (!e) e = tac_command(a, TAG_DCODEC_ON);
    if (!e) e = tac_command(a, TAG_TXCLK_ON);
    if (!e) e = tac_command(a, TAG_RXCLK_ON);
    if (!e) {a->hw.voted = 1; e = tah_init(&a->hw);}
    if (e) {(void)tac_fail(a, e); tac_silence(a); return e;}
    a->state = TAC_CODEC;
    if (a->level < TAC_LV_OUT) return 0;
    e = tac_command(a, TAG_MAP);
    if (!e) e = tac_commands(a, TAG_OUT_OPEN_DEV, TAG_OUT_CFG_SHM);
    if (!e) a->opened |= 1;
    if (!e && a->level >= TAC_LV_IN && !(e = tac_commands(a, TAG_IN_OPEN_DEV, TAG_IN_CFG))) a->opened |= 2;
    if (e) {(void)tac_fail(a, e); tac_silence(a); return e;}
    a->state = TAC_SERVING;
    return 0;
}
/* thor-aud=9: the LPASS pins need the DSP's two votes; they are given back. No register is written. */
static inline int tac_survey(ThorAud *a, void (*look)(void)) {
    int e = tac_start(a);
    if (e) return e;
    if (!(e = tac_command(a, TAG_MACRO_ON))) {
        if (!(e = tac_command(a, TAG_DCODEC_ON))) {look(); e = tac_command(a, TAG_DCODEC_OFF);}
        if (e != TAC_E_LOST) {const int f = tac_command(a, TAG_MACRO_OFF); if (!e) e = f;}
    }
    return e ? tac_fail(a, e) : 0;
}
static inline int tac_out_up(ThorAud *a) {
    if (a->spk && !a->hph) return tac_spk_up(a);
    int e = tah_out_path(&a->hw);
    if (!e) e = tac_commands(a, TAG_OUT_PREPARE, TAG_OUT_START);
    if (!e) e = tah_out_on(&a->hw);
    if (e) {
        tac_lock(a, 1); const int dead = a->dead; tac_lock(a, 0);
        if (!dead) (void)tah_out_off(&a->hw);
        return e;
    }
    tah_out_mute(&a->hw, 0);
    a->outs++;
    a->spk_at = a->o.ms(a->o.c);
    tac_lock(a, 1);
    for (unsigned i = 0; i < THOR_AUD_OUT_SLOTS; ++i) a->out_token[i] = 0;
    a->out_on = 1;
    tac_lock(a, 0);
    return 0;
}
static inline int tac_out_down(ThorAud *a) {
    if (a->spk && !a->hph) {
        int e = tac_spk_down(a, 0);
        if (!e && (a->spk_vol || a->spk_ahead)) {e = a->spk->load(); a->spk_loaded = !e;}   /* for the next sound */
        return e;
    }
    tac_lock(a, 1); a->out_on = 0; tac_lock(a, 0);
    int e = tah_out_off(&a->hw);
    if (a->jack_on && (e || tah_out_quiet(&a->hw))) {(void)tah_out_off(&a->hw); e = tah_out_quiet(&a->hw);}
    const int f = tac_command(a, TAG_OUT_STOP);
    return e ? e : f;
}
static inline int tac_read(ThorAud *a, unsigned slot) {
    uint8_t b[128];
    const uint32_t token = tac_token(a), n = thor_aud_build(b, TAG_READ, token, a->dsp + THOR_AUD_IN_AT + slot * THOR_AUD_IN_BYTES, a->handle);
    a->o.sync(a->o.c, a->shm + THOR_AUD_IN_AT + slot * THOR_AUD_IN_BYTES, THOR_AUD_IN_BYTES);
    tac_lock(a, 1); a->in_bytes[slot] = 0; a->in_token[slot] = token; tac_lock(a, 0);
    for (unsigned i = 0; n && i < 20; ++i) {if (!a->o.send(a->o.c, b, n)) {a->reads++; return 0;} a->o.wait(a->o.c, 2);}
    return TAC_E_STREAM;
}
static inline int tac_in_up(ThorAud *a) {
    if (a->o.in_ring(a->o.c, 1, &a->ring, &a->ring_frames, &a->written) || !a->ring || !a->ring_frames || !a->written) return 0;   /* not asked by the audio server */
    a->headset_on = a->headset != 0;
    a->in_on = 1; a->in_next = 0; a->in_pos = 0;
    int e = tah_in_on(&a->hw, (unsigned)a->headset_on);
    if (!e) e = tac_commands(a, TAG_IN_PREPARE, TAG_IN_START);
    if (e) return e;
    if (!a->spk) a->hw.io.us(a->hw.io.c, 100000);
    else for (unsigned i = 0; i < 5; ++i) {   /* the amplifiers are watched meanwhile */
        a->hw.io.us(a->hw.io.c, 20000);
        if (a->out_on && (e = tac_spk_watch(a, a->o.ms(a->o.c)))) return e;
    }
    tah_in_mute(&a->hw, 0);
    a->ins++;
    a->in_at = a->o.ms(a->o.c);
    for (unsigned i = 0; i < THOR_AUD_IN_SLOTS && !e; ++i) e = tac_read(a, i);
    a->in_live = !e;
    return e;
}
static inline int tac_in_down(ThorAud *a) {
    a->in_live = 0;
    const int e = tah_in_off(&a->hw, (unsigned)a->headset_on), f = tac_command(a, TAG_IN_STOP);
    tac_lock(a, 1); for (unsigned i = 0; i < THOR_AUD_IN_SLOTS; ++i) a->in_token[i] = 0; tac_lock(a, 0);
    memset(a->ring, 0, a->ring_frames * 2u);   /* no recorded sample stays behind */
    memset(a->shm + THOR_AUD_IN_AT, 0, THOR_AUD_IN_SLOTS * THOR_AUD_IN_BYTES);
    a->o.sync(a->o.c, a->shm + THOR_AUD_IN_AT, THOR_AUD_IN_SLOTS * THOR_AUD_IN_BYTES);
    __atomic_store_n(a->written, 0, __ATOMIC_RELEASE);
    (void)a->o.in_ring(a->o.c, 0, 0, 0, 0);
    a->in_on = 0;
    return e ? e : f;
}
static inline int tac_in_take(ThorAud *a) {
    for (unsigned n = 0; n < THOR_AUD_IN_SLOTS; ++n) {
        const unsigned s = a->in_next;
        tac_lock(a, 1); const uint32_t bytes = a->in_bytes[s]; tac_lock(a, 0);
        if (!bytes) break;
        if (bytes != THOR_AUD_IN_BYTES) return TAC_E_STREAM;
        const uint64_t now = a->o.now_frames(a->o.c), want = now > THOR_AUD_PERIOD_FRAMES ? now - THOR_AUD_PERIOD_FRAMES : 0;
        const int64_t off = (int64_t)(want - a->in_pos);
        if (off > TAC_IN_JUMP || off < -TAC_IN_JUMP) {
            if (a->in_pos) {a->jumps++; memset(a->ring, 0, a->ring_frames * 2u);}
            a->in_pos = want;
        }
        int16_t *from = (int16_t *)(void *)(a->shm + THOR_AUD_IN_AT + s * THOR_AUD_IN_BYTES);
        a->o.sync(a->o.c, from, THOR_AUD_IN_BYTES);
        for (uint32_t i = 0; i < THOR_AUD_PERIOD_FRAMES; ++i) {
            const int32_t v = from[i], m = v < 0 ? -v : v;
            if ((uint32_t)m > a->in_peak) a->in_peak = (uint32_t)m;
            a->ring[(a->in_pos + i) % a->ring_frames] = from[i];
        }
        a->in_pos += THOR_AUD_PERIOD_FRAMES;
        __atomic_store_n(a->written, a->in_pos, __ATOMIC_RELEASE);
        a->in_at = a->o.ms(a->o.c);
        a->in_next = (s + 1) % THOR_AUD_IN_SLOTS;
        const int e = tac_read(a, s);
        if (e) return e;
    }
    return a->o.ms(a->o.c) - a->in_at > TAC_STALL_MS ? TAC_E_STREAM : 0;
}
/* The socket, four times a second. A change stops the running side, and the next round starts the other one when sound is still wanted.
 * The speakers are not loaded again here: that would hold the headphones up for 0.8 s. */
static inline int tac_jack(ThorAud *a, uint64_t now) {
    if (now - a->jack_at < TAC_JACK_MS) return 0;
    a->jack_at = now;
    int e = tac_alive(a);
    if (e) return e;
    const int r = tah_jack_event(&a->hw);
    if (r < 0) return tac_jack_off(a, r);
    if (r) {a->jack_events++; a->plugged = r == 1;}
    if (!a->jack_out || a->plugged == a->hph) return 0;
    if (a->out_on) {
        if (!a->hph) e = tac_spk_down(a, 0);
        else e = tac_out_down(a);
    }
    return e ? e : tac_route(a, a->plugged);
}
/* One round; the caller waits between rounds. A fault ends all sound until the reboot. */
static inline int tac_step(ThorAud *a) {
    if (a->state != TAC_SERVING || a->error) return a->error;
    tac_lock(a, 1);
    const int want = a->want_out, dead = a->dead;
    int on = a->out_on;
    tac_lock(a, 0);
    const uint64_t now = a->o.ms(a->o.c);
    int e = dead ? TAC_E_LOST : a->in_error;
    if (!e && a->spk && on) e = tac_spk_watch(a, now);
    if (!e && a->jack_on) {e = tac_jack(a, now); tac_lock(a, 1); on = a->out_on; tac_lock(a, 0);}
    if (want) a->asked_off = 0;
    else if (on && !a->asked_off) {a->asked_off = 1; a->off_at = now;}
    if (!e && want && !on && !(e = tac_alive(a))) e = tac_out_up(a);
    if (!e && !want && on && now - a->off_at >= TAC_KEEP_MS && !(e = tac_alive(a))) e = tac_out_down(a);
    if (!e && (a->opened & 2)) {
        const int in = a->o.in_want(a->o.c);
        if (a->in_on && (!in || (a->headset != 0) != a->headset_on) && !(e = tac_alive(a))) e = tac_in_down(a);
        if (!e && in && !a->in_on && !(e = tac_alive(a))) e = tac_in_up(a);
        if (!e && a->in_on) e = tac_in_take(a);
    }
    if (e) {(void)tac_fail(a, e); tac_silence(a);}
    return e;
}
#endif
