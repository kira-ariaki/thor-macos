// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorAudCore.h: the real packets against a model DSP that answers, refuses, falls silent or dies, over the register model of
// thor_aud_sim.h, whose LPASS clocks live as long as the DSP's votes.   package/tests/thor_aud_host.sh
#include <algorithm>
#include <deque>
#include <memory>
#include "thor_aud_sim.h"
#include "../ThorAudCore.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wextra"   // as AdspProbe.cpp compiles it
#ifndef __clang__
#pragma GCC diagnostic ignored "-Wvolatile"
#endif
#include "../S9uAus.h"
#pragma GCC diagnostic pop
struct World {
    Sim s;
    ThorAud a;
    std::deque<std::vector<uint8_t>> answers;
    std::vector<uint8_t> shm = std::vector<uint8_t>(THOR_AUD_SHM_BYTES);
    std::vector<int16_t> ring = std::vector<int16_t>(4800);
    volatile uint64_t written = 0;
    uint64_t ms = 1000, io_next = 0;
    int refuse = -1, mute_at = -1, die_at = -1, sent = 0;   // command numbers, WRITE and READ not counted
    bool dead = false, bitclk = false, out_run = false, in_run = false, want_in = false, rail_bad = false;
    unsigned votes = 0, bad_order = 0;
    int graph = 0;   // which playback graph is open
    int locked = 0;
    std::deque<std::pair<uint32_t, uint64_t>> writes, reads;
    std::vector<int> kinds;
    void die() {dead = true; s.clocks = false;}
    void answer(uint32_t op, uint32_t src, uint32_t dst, uint32_t token, std::vector<uint32_t> p) {
        std::vector<uint8_t> b(256);
        GprPacket g = {}; g.dst_domain = 3; g.src_domain = 2; g.src_port = src; g.dst_port = dst; g.token = token; g.opcode = op;
        const uint32_t n = gpr_encode(b.data(), 256, &g, p.data(), (uint32_t)p.size() * 4);
        CHECK(n); b.resize(n); answers.push_back(b);
    }
};
static int wSend(void *c, const void *packet, uint32_t n) {
    World &w = *(World *)c;
    const uint8_t *m = (const uint8_t *)packet;
    const int kind = thor_aud_kind(m, n);
    CHECK(kind >= 0 && !w.locked);
    if (w.dead) return 0;
    const uint32_t token = tag_get(m, 16), src = tag_get(m, 12), dst = tag_get(m, 8), op = tag_get(m, 20);
    if (kind == TAG_WRITE) {w.writes.push_back({token, 0}); return 0;}
    if (kind == TAG_READ) {w.reads.push_back({token, tag_get(m, 24)}); return 0;}
    const int number = w.sent++;
    w.kinds.push_back(kind);
    if (number == w.die_at) {w.die(); return 0;}
    if (number == w.mute_at) return 0;
    if (kind == TAG_SPF) {w.answer(GPR_OP_APM_SPF_STATE, src, dst, token, {1}); return 0;}
    const uint32_t status = number == w.refuse ? 2 : 0;
    if (tag_is_prm(kind)) {
        if (!status && (kind == TAG_BITCLK_ON || kind == TAG_BITCLK_OFF)) w.bitclk = kind == TAG_BITCLK_ON;
        if (!status && kind != TAG_BITCLK_ON && kind != TAG_BITCLK_OFF) {if (tag_opcode((unsigned)kind) == AR_OP_PRM_RELEASE) --w.votes; else ++w.votes; w.s.clocks = w.votes == 4;}
        w.answer(tag_opcode((unsigned)kind) == AR_OP_PRM_RELEASE ? AR_OP_PRM_RELEASE_DONE : AR_OP_PRM_REQUEST_DONE, src, dst, token, {0, status});
        return 0;
    }
    if (status || kind != TAG_MAP) w.answer(GPR_OP_BASIC_RESULT, src, dst, token, {op, status});
    else {w.answer(GPR_OP_BASIC_RESULT, src, dst, token, {op, 0}); w.answer(AR_OP_MEM_MAP_DONE, src, dst, token, {0x77});}
    if (status) return 0;
    if (kind == TAG_SPK_OPEN || kind == TAG_OUT_OPEN) {if (w.graph) ++w.bad_order; w.graph = kind;}
    if (kind == TAG_SPK_CLOSE || kind == TAG_OUT_CLOSE) {if (w.out_run || w.graph != (kind == TAG_SPK_CLOSE ? TAG_SPK_OPEN : TAG_OUT_OPEN)) ++w.bad_order; w.graph = 0;}
    if ((kind == TAG_SPK_START && w.graph != TAG_SPK_OPEN) || (kind == TAG_OUT_START && w.graph != TAG_OUT_OPEN)) ++w.bad_order;
    if (kind == TAG_SPK_START) w.out_run = true;
    if (kind == TAG_SPK_STOP) {w.out_run = false; w.writes.clear();}
    if (kind == TAG_OUT_START) {w.out_run = true; if (!w.kinds.size() || w.kinds[w.kinds.size() - 2] != TAG_OUT_PREPARE) ++w.bad_order;}
    if (kind == TAG_OUT_STOP) {w.out_run = false; w.writes.clear();}
    if (kind == TAG_IN_START) w.in_run = true;
    if (kind == TAG_IN_STOP) {w.in_run = false; w.reads.clear();}
    return 0;
}
static void run(World &w, uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
        ++w.ms;
        if (w.ms % 10 == 0 && !w.dead) {
            if (w.out_run && !w.writes.empty()) {
                w.answer(AR_OP_WRITE_DONE, TAG_IID_WRSH, THOR_AUD_PORT, w.writes.front().first, {0, 1, 0x77, 0}); w.writes.pop_front();
            }
            if (w.in_run && !w.reads.empty()) {
                int16_t *to = (int16_t *)(void *)(w.shm.data() + (w.reads.front().second & (THOR_AUD_SHM_BYTES - 1)));
                const bool open = (w.s.reg[TAH_TLMM][4] & 2) && !simMicOff(w.s) && !(w.s.reg[TAH_TXM][0x400] & 0x10);   // sound only from a powered, unmuted microphone
                for (unsigned k = 0; k < THOR_AUD_PERIOD_FRAMES; ++k) to[k] = open ? (int16_t)(1000 + k) : (int16_t)0;
                w.answer(AR_OP_READ_DONE, TAG_IID_RDSH, THOR_AUD_PORT, w.reads.front().first, {0, (uint32_t)w.reads.front().second, 1, 0x77, THOR_AUD_IN_BYTES, 0, 0});
                w.reads.pop_front();
            }
        }
        while (!w.answers.empty()) {auto b = w.answers.front(); w.answers.pop_front(); tac_receive(&w.a, b.data(), (uint32_t)b.size());}
    }
}
static void wWait(void *c, uint32_t ms) {World &w = *(World *)c; CHECK(!w.locked); if (w.answers.empty()) run(w, ms); else run(w, 1);}
static void wLock(void *c, int take) {World &w = *(World *)c; CHECK(w.locked == !take); w.locked = take;}
static uint64_t wMs(void *c) {return ((World *)c)->ms;}
static void wSync(void *, void *, uint32_t) {}
static int wRail(void *c) {return ((World *)c)->rail_bad ? -1 : 0;}
static int wWant(void *c) {return ((World *)c)->want_in;}
static int wRing(void *c, int open, int16_t **r, uint32_t *n, volatile uint64_t **at) {
    World &w = *(World *)c;
    if (!open) return 0;
    *r = w.ring.data(); *n = (uint32_t)w.ring.size(); *at = &w.written;
    return 0;
}
static uint64_t wNow(void *c) {return ((World *)c)->ms * 48;}
static std::unique_ptr<World> make(unsigned level) {
    auto w = std::make_unique<World>();
    memset(&w->a, 0, sizeof w->a);
    w->a.o = {w.get(), wSend, wWait, wLock, wMs, wSync, wRail, wWant, wRing, wNow};
    w->a.hw.io = simIo(&w->s);
    w->a.level = level; w->a.shm = w->shm.data();
    w->a.dsp = 1ull << 32 | 0xfff00000u;
    tac_up(&w->a, 1);
    return w;
}
static int16_t sound[THOR_AUD_PERIOD_FRAMES * 2];
// ms of life with the service writing a period each 10 ms while it is on; the steps as ThorAud.cpp makes them
static void live(World &w, uint32_t ms, bool out) {
    for (uint32_t i = 0; i < ms; i += 5) {
        const int p = tac_power(&w.a, out ? 1 : 0);
        if (out && !p && w.ms % 10 < 5) (void)tac_write(&w.a, sound, THOR_AUD_PERIOD_FRAMES);
        (void)tac_step(&w.a);
        run(w, 5);
    }
}
static bool quiet(World &w) {return w.dead ? !(w.s.reg[TAH_TLMM][4] & 2) : simQuiet(w.s) && simMicOff(w.s);}
// The amplifiers' side of the session: what was called, in which state of the DSP.
struct Amp {World *w; bool loaded, pins, powered, open, latched; int fail_at, calls; unsigned faults, bad, checks; void (*idle)(void *); void *idle_c; unsigned slow, loads; int up, top; uint64_t check_ms, rise_ms; void (*every)(void *); void *every_c;};
static Amp A;
static int ampCall(bool order) {if (!order || A.w->locked) ++A.bad; return A.latched ? -58 : A.calls++ == A.fail_at ? -47 : 0;}
static void aBusy(unsigned ms) {for (unsigned i = 0; A.idle && i < ms; i += 5) {run(*A.w, 5); A.idle(A.idle_c);}}   // I2C transfers
static void aSlow(unsigned ms) {for (unsigned i = 0; i < ms; i += 5) {run(*A.w, 5); if (A.every) A.every(A.every_c);}}
static int aLoad() {++A.loads; if (!A.idle) aSlow(A.slow); aBusy(A.slow); const int e = ampCall(!A.powered); if (!e) A.loaded = true; return e;}
static int aPins(int on) {if (!on && !A.pins) return 0; if (A.w->dead || A.w->votes < 2) ++A.bad; if (!on) {A.pins = false; return 0;} const int e = ampCall(A.loaded); A.pins = true; return e;}
static int aPower(void (*tick)(void *), void *c) {
    const int e = ampCall(A.loaded && A.pins && A.w->bitclk && A.w->out_run);
    for (int i = 0; i < 5; ++i) {tick(c); run(*A.w, 2);}
    A.powered = true; return e;
}
static int aUnmute() {const int e = ampCall(A.powered); A.open = true; return e;}
static int aRaise() {   // after a check in the same round, 20 ms apart, while the service already plays
    const int e = ampCall(A.open && A.up < A.top && A.check_ms == A.w->ms && A.w->ms - A.rise_ms >= 20 && A.w->a.out_on);
    A.rise_ms = A.w->ms; if (e) return e; return ++A.up < A.top;
}
static int aCheck() {++A.checks; A.check_ms = A.w->ms; return ampCall(A.powered && (A.w->dead || A.w->bitclk));}
static void aIdle(void (*f)(void *), void *c) {A.idle = f; A.idle_c = c;}
static void aDown(int fault) {A.up = 0; A.loaded = A.powered = A.open = false; if (fault) {A.latched = true; ++A.faults;}}
static const ThorSpkOps ampOps = {aLoad, aPins, aPower, aUnmute, aCheck, aDown, aRaise, aIdle};
static std::unique_ptr<World> speakers(bool silent) {
    auto w = make(TAC_LV_OUT); A = {}; A.w = w.get(); A.fail_at = -1; w->a.spk = &ampOps; w->a.spk_silent = silent; return w;
}
static int peak(World &w) {int p = 0; for (unsigned i = 0; i < THOR_AUD_IN_AT / 2; ++i) {const int v = ((int16_t *)(void *)w.shm.data())[i]; p = v > p ? v : -v > p ? -v : p;} return p;}
static void speakerRuns() {
    for (int silent = 0; silent < 2; ++silent) {
        auto w = speakers(silent);
        CHECK(!tac_start(&w->a) && w->a.state == TAC_SERVING && !A.loaded && !A.powered && !w->bitclk);
        for (unsigned i = 0; i < 2 * THOR_AUD_PERIOD_FRAMES; ++i) sound[i] = i & 1 ? 32767 : -32768;   // more than the service's clamp lets through
        live(*w, 1000, true);
        CHECK(w->a.out_on && A.powered && A.open == !silent && A.checks > 5 && w->a.write_done > 60 && peak(*w) == (silent ? 0 : TAC_SPK_PEAK));
        for (auto &x : sound) x = 5000;
        live(*w, 500, true); CHECK(peak(*w) == (silent ? 0 : 2500));
        live(*w, 2000, false); CHECK(A.powered); live(*w, 6000, false);
        CHECK(!A.powered && !A.pins && !w->bitclk && !w->out_run && !w->a.error);
        live(*w, 500, true); live(*w, 6000, false);
        CHECK(w->a.outs == 2 && !w->a.error && !A.bad && !A.faults && !w->s.writes && !w->s.hangs && !w->a.strange);
        for (int kind : w->kinds) CHECK(kind != TAG_RXCLK_ON && kind != TAG_TXCLK_ON && !(kind >= TAG_OUT_OPEN_DEV && kind <= TAG_OUT_OPEN) && !(kind >= TAG_OUT_PREPARE && kind <= TAG_IN_CLOSE));
        const int calls = A.calls, full = w->sent;
        unsigned faults = 0;
        for (int how = 0; how < 4; ++how) for (int n = 0; n < (how ? full : calls); ++n) {   // an amplifier fault, a refusal, no answer, a dead DSP
            auto x = speakers(silent);
            (how == 0 ? A.fail_at : how == 1 ? x->refuse : how == 2 ? x->mute_at : x->die_at) = n;
            if (!tac_start(&x->a)) {live(*x, 1000, true); live(*x, 6000, false); live(*x, 500, true); live(*x, 6000, false);}
            CHECK(!A.bad && !A.powered && !A.open && !x->s.writes && !x->s.hangs);
            if (!x->a.error) continue;
            ++faults;
            CHECK(A.faults == 1 || x->a.state < TAC_READY);
            const int sent = x->sent, before = A.calls; live(*x, 3000, true); CHECK(x->sent == sent && A.calls == before && !A.powered && tac_power(&x->a, 1) == -1);
        }
        CHECK(faults > 60);
        for (int when = 0; when < 30; ++when) {   // the DSP dies during sound: muted within the stall time
            auto x = speakers(silent);
            CHECK(!tac_start(&x->a)); live(*x, 1000 + 7 * (uint32_t)when, true); CHECK(A.powered); x->die(); live(*x, 1300, true);
            CHECK(x->a.error && !A.powered && A.faults == 1 && !A.bad);
        }
    }
}
// thor-aud=18: the internal microphone beside the speakers
static std::unique_ptr<World> both() {auto w = speakers(false); w->a.spk_mic = 1; A.slow = 800; return w;}
static bool micGone(World &w) {
    for (int16_t v : w.ring) if (v) return false;
    for (unsigned i = THOR_AUD_IN_AT; i < THOR_AUD_SHM_BYTES; ++i) if (w.shm[i]) return false;
    return !w.a.in_on && !w.a.in_live && !w.written && (!(w.s.reg[TAH_TLMM][4] & 2) || (!w.dead && simMicOff(w.s)));   // the codec in reset, or its microphone off
}
static void bothLife(World &w) {   // each side starts and stops while the other runs
    w.want_in = true; live(w, 500, false); live(w, 1500, true); w.want_in = false; live(w, 300, true); w.want_in = true; live(w, 300, true);
    live(w, 6000, false); w.want_in = false; live(w, 300, false);
}
static void microphoneBeside() {
    for (auto &x : sound) x = 5000;
    int full = 0, calls = 0;
    {
        auto w = both();
        CHECK(!tac_start(&w->a) && w->a.state == TAC_SERVING && w->a.opened == 3 && w->votes == 4 && !A.powered && simMicOff(w->s));
        const int at = w->sent;
        w->want_in = true; live(*w, 500, false);
        CHECK(w->a.in_on && w->written && !w->a.out_on && !A.powered && w->a.in_peak == 1479 && (w->s.dev[1][0x3025] & 0xff) == 0x50);   // 1.8 V, enabled
        const uint32_t reads = w->a.read_done;
        live(*w, 1500, true);
        CHECK(w->a.out_on && A.open && A.checks > 3 && !w->a.jumps && w->a.read_done - reads > 200 && peak(*w) == 2500);   // the load of 800 ms cost no capture
        CHECK(w->ms * 48 - w->written < 4800);
        w->want_in = false; live(*w, 100, true); CHECK(micGone(*w) && w->a.out_on && A.powered && !w->a.error);
        w->want_in = true; live(*w, 300, true); CHECK(w->a.in_on && w->a.ins == 2 && A.powered);
        live(*w, 6000, false); CHECK(!A.powered && !w->bitclk && w->a.in_on && !w->a.jumps && w->written);              // the speakers stop, the microphone goes on
        w->want_in = false; live(*w, 100, false); CHECK(micGone(*w) && !w->a.error && !A.bad && !w->s.hangs && !w->a.strange && !w->a.hw.refused);
        CHECK(!w->s.hph_max && simQuiet(w->s) && w->votes == 4 && at < w->sent);
        for (int kind : w->kinds) CHECK(!(kind >= TAG_OUT_OPEN_DEV && kind <= TAG_OUT_OPEN) && !(kind >= TAG_OUT_PREPARE && kind <= TAG_OUT_CLOSE) && kind != TAG_MACRO_OFF && kind != TAG_DCODEC_OFF && kind != TAG_UNMAP);
    }
    {   // never asked for the microphone: the speakers' part is that of level 8, the capture is opened and never started
        auto w = both(), v = speakers(false); (void)v; A.w = w.get(); A.slow = 0; w->a.spk = &ampOps;
        CHECK(!tac_start(&w->a)); live(*w, 1000, true); CHECK(!w->a.ins && w->a.out_on && simMicOff(w->s) && !w->a.error);
    }
    {auto w = both(); CHECK(!tac_start(&w->a)); bothLife(*w); CHECK(!w->a.error); full = w->sent; calls = A.calls;}
    unsigned faults = 0;
    for (int how = 0; how < 4; ++how) for (int n = 0; n < (how ? full : calls); ++n) {   // a fault of either side ends both
        auto w = both(); A.slow = 100;
        (how == 0 ? A.fail_at : how == 1 ? w->refuse : how == 2 ? w->mute_at : w->die_at) = n;
        if (!tac_start(&w->a)) bothLife(*w);
        CHECK(!A.bad && !A.powered && !A.open && !w->s.hangs && micGone(*w));
        if (!w->a.error) continue;
        ++faults;
        CHECK(A.faults == 1 || w->a.state < TAC_READY);
        const int sent = w->sent; const unsigned stores = w->s.writes; w->want_in = true; live(*w, 2000, true); CHECK(w->sent == sent && w->s.writes == stores && !A.powered);
    }
    CHECK(faults > 100);
    int last = 0; {auto w = both(); CHECK(!tac_start(&w->a)); w->want_in = true; live(*w, 1500, true); last = (int)w->s.commands;}
    for (int n = 0; n < last; ++n) {   // a lost codec command: at the start, or while the speakers play
        auto w = both(); A.slow = 0; w->s.lose = n;
        if (!tac_start(&w->a)) {live(*w, 500, true); w->want_in = true; live(*w, 500, true);}
        CHECK(!w->s.hangs && !A.bad && (!w->a.error || (!A.powered && A.faults == 1)));
    }
    for (int when = 0; when < 30; ++when) {   // the DSP dies while both run
        auto w = both(); A.slow = 100; CHECK(!tac_start(&w->a)); w->want_in = true; live(*w, 1000 + 7 * (uint32_t)when, true); CHECK(A.powered && w->a.in_on);
        w->die(); live(*w, 1400, true); CHECK(w->a.error && !A.powered && A.faults == 1 && !A.bad && micGone(*w) && !w->s.hangs);
    }
    {auto w = both(); CHECK(!tac_start(&w->a)); w->want_in = true; live(*w, 1000, true); CHECK(A.powered); w->a.in_error = TAC_E_STREAM; CHECK(tac_step(&w->a) == TAC_E_STREAM && !A.powered && micGone(*w));}   // what the idle call found ends the next round
    {auto w = both(); w->rail_bad = true; CHECK(tac_start(&w->a) == TAC_E_PLATFORM && !w->s.writes && A.faults == 1 && !A.powered);}
}
// thor-vol: loaded ahead, raised in steps after the unmute, one of the two sample limits
static std::unique_ptr<World> louder(int vol, bool mic) {
    auto w = speakers(false); w->a.spk_vol = vol; w->a.spk_mic = mic; A.slow = 100; A.top = vol == 1 ? 2 : vol == 2 ? 4 : 5; return w;
}
static void volumes() {
    for (int vol = 1; vol <= 4; ++vol) for (int mic = 0; mic < 2; ++mic) {
        const auto life = [&](World &w) {w.want_in = mic; live(w, 1000, true); live(w, 6000, false); live(w, 500, true); live(w, 6000, false); w.want_in = false; live(w, 100, false);};
        auto w = louder(vol, mic); A.slow = 800;
        CHECK(!tac_start(&w->a) && A.loads == 1 && A.loaded && !A.powered && !A.open);
        for (auto &x : sound) x = 16423;
        w->want_in = mic;
        const uint64_t t0 = w->ms;
        while (!w->a.out_on && w->ms < t0 + 2000) live(*w, 5, true);
        CHECK(w->ms - t0 < 250 && A.loads == 1 && !A.up);                     // no load between the request and the sound; it starts at the low volume
        live(*w, 300, true); CHECK(A.up == A.top && !w->a.spk_rising && !w->a.error);
        CHECK(peak(*w) >= (vol == 4 ? 16423 : 8211) && (mic || peak(*w) == (vol == 4 ? 16423 : 8211)));
        for (unsigned i = 0; i < 2 * THOR_AUD_PERIOD_FRAMES; ++i) sound[i] = i & 1 ? 32767 : -32768;
        live(*w, 300, true); {int p = 0; for (unsigned i = 0; i < THOR_AUD_OUT_SLOTS * THOR_AUD_OUT_BYTES / 2; ++i) p = std::max(p, abs((int)((int16_t *)(void *)w->shm.data())[i])); CHECK(p == (vol == 4 ? 16423 : 8211));}
        const unsigned c = A.checks; live(*w, 1000, true); CHECK(A.checks - c >= 15);
        live(*w, 6000, false); CHECK(!A.powered && !A.open && !A.up && A.loaded && A.loads == 2 && !w->a.error);   // off, muted, loaded for the next sound
        live(*w, 500, true); CHECK(A.up == A.top && A.loads == 2); live(*w, 6000, false); CHECK(!w->a.error && !A.bad && A.loads == 3 && w->a.outs == 2);
        for (auto &x : sound) x = 5000;
        auto l = louder(vol, mic); CHECK(!tac_start(&l->a)); life(*l); CHECK(!l->a.error);
        const int calls = A.calls, full = l->sent; unsigned faults = 0;
        for (int how = 0; how < 4; ++how) for (int n = 0; n < (how ? full : calls); ++n) {
            auto x = louder(vol, mic); (how == 0 ? A.fail_at : how == 1 ? x->refuse : how == 2 ? x->mute_at : x->die_at) = n;
            if (!tac_start(&x->a)) life(*x);
            CHECK(!A.bad && !A.powered && !A.open && !A.up && !x->s.hangs && (!mic || micGone(*x)));
            CHECK(how || x->a.error);   // no failure of the amplifiers passes unseen
            if (!x->a.error) continue;
            ++faults; CHECK((A.faults == 1 && !A.loaded) || x->a.state < TAC_READY);
            const int before = A.calls; live(*x, 1000, true); CHECK(A.calls == before && !A.powered);
        }
        CHECK(faults > 40);
        for (int when = 0; when < 30; ++when) {   // the DSP dies during the fade or after it
            auto x = louder(vol, mic); CHECK(!tac_start(&x->a)); live(*x, 20 + 9 * (uint32_t)when, true); x->die(); live(*x, 1600, true);
            CHECK(x->a.error && !A.powered && !A.up && A.faults == 1 && !A.bad);
        }
    }
}
// The whole way of a sound: plug-in, service (S9uAus.h), session. Which frames of it reach the DSP. The plug-in starts to write when its
// StartIO returned, 2907 frames ahead (measured, T189A), and every sample is the number of its frame.
struct Way {
    World &w; S9uAus s; std::vector<int16_t> ring = std::vector<int16_t>(S9U_AUS_RING * 2); uint64_t written = 0, host = 0, frames = 0; uint32_t state = 0;
    S9uAusShared view = {ring.data(), &written, &host, &frames, &state}; S9uAusOps ops;
    uint64_t first = 0, at = 0, next_tick = 0; bool playing = false; std::vector<int> heard; long started = -1;
    static int power(void *c, int on) {return tac_power(&((Way *)c)->w.a, on);}
    static int write(void *c, const int16_t *f, uint32_t n, uint64_t) {
        Way &y = *(Way *)c; const uint32_t lost = y.w.a.dropped; const int e = tac_write(&y.w.a, f, n);
        if (!e && y.w.a.dropped == lost) for (uint32_t i = 0; i < n; ++i) if (f[2 * i]) y.heard.push_back(f[2 * i]);
        return e;
    }
    explicit Way(World &world) : w(world) {s9u_aus_init(&s, S9U_AUS_LV_PLAY); ops = {power, write, this}; A.every = [](void *c) {((Way *)c)->pass();}; A.every_c = this;}
    ~Way() {A.every = nullptr;}
    void pass() {   // the service's thread and the audio server's, at any time, also while the audio thread loads
        const uint64_t now = w.ms * 48;
        if (playing) for (; at < now + 2907; ++at) {const int v = 2 * (int)(at - first + 1); const int16_t x = v < 32000 ? (int16_t)v : (int16_t)0; ring[2 * (at % S9U_AUS_RING)] = ring[2 * (at % S9U_AUS_RING) + 1] = x; written = at + 1; host = w.ms;}
        if (w.ms < next_tick) return;
        s9u_aus_tick(&s, &view, now, w.ms, 100, &ops, 0); next_tick = w.ms + 5;
    }
    void go(uint32_t ms) {for (uint32_t i = 0; i < ms; i += 5) {(void)tac_step(&w.a); run(w, 5); pass();}}
    void start(bool wait) {
        heard.clear(); const uint64_t t = w.ms; CHECK(!s9u_aus_req(&s, &view, 0)); next_tick = w.ms;
        while (wait && !s9u_aus_settled(&s) && w.ms - t < 1500) go(5);
        started = (long)(w.ms - t); first = at = w.ms * 48 + 2907; playing = true;
    }
    void stop(uint32_t ms) {playing = false; (void)s9u_aus_req(&s, &view, 1); go(ms);}
    int lost() {return heard.empty() ? 1 << 20 : heard[0] * 32768 / 16423 / 2 - 1;}   // frames at the front, before the clamp
    bool whole() {for (size_t i = 1; i < heard.size(); ++i) if (heard[i] - heard[i - 1] > 2) return false; return heard.size() > 15000;}
};
static void startOfSound() {
    {   // as today at level 8: 0.8 s are missing
        auto w = speakers(false); A.slow = 800; CHECK(!tac_start(&w->a)); Way y(*w); y.go(100); y.start(false); y.go(1000); CHECK(y.lost() > 700 * 48);
    }
    for (int vol = 0; vol < 2; ++vol) {
        auto w = speakers(false); A.slow = 800; A.top = 2; w->a.spk_ahead = 1; w->a.spk_vol = vol; CHECK(!tac_start(&w->a) && A.loads == 1 && A.loaded && !A.powered && !A.open);
        Way y(*w); y.go(100);
        y.start(true); y.go(500); CHECK(y.started < 200 && y.lost() <= 1 && y.whole() && A.loads == 1 && A.open);
        y.stop(2000); CHECK(A.open); y.start(true); y.go(500); CHECK(y.started <= 5 && y.lost() <= 1 && y.whole() && w->a.outs == 1);          // inside the hold
        y.stop(7000); CHECK(!A.powered && !A.open && A.loaded && A.loads == 2 && !w->bitclk);                                                // off, and loaded for the next one
        y.start(true); y.go(500); CHECK(y.started < 200 && y.lost() <= 1 && y.whole() && A.loads == 2 && w->a.outs == 2);
        y.stop(5000); for (int i = 0; i < 400 && A.loads == 2; ++i) y.go(5);
        CHECK(!w->a.error && !A.bad && !w->a.strange && y.s.guard == 0);
    }
    {   // the sound comes while the load for it still runs: late, and whole
        auto w = speakers(false); A.slow = 800; w->a.spk_ahead = 1; CHECK(!tac_start(&w->a)); Way y(*w); y.start(true); y.go(300); y.stop(0);
        while (A.powered) y.go(5);
        w->a.spk_loaded = 0; A.loaded = false; y.start(true); y.go(500); CHECK(y.started > 700 && y.started < 1500 && y.lost() <= 1 && y.whole());
    }
    {auto w = speakers(false); w->a.spk_ahead = 1; CHECK(!tac_start(&w->a)); Way y(*w); A.fail_at = A.calls; y.start(true); CHECK(y.started < 100 && w->a.error && !A.powered && !(y.s.want & 1));}   // refused: no wait to the limit
    {   // every fault with the load ahead
        const auto life = [](World &w) {live(w, 1000, true); live(w, 6000, false); live(w, 500, true); live(w, 6000, false);};
        auto w = speakers(false); w->a.spk_ahead = 1; CHECK(!tac_start(&w->a)); life(*w); CHECK(!w->a.error); const int calls = A.calls, full = w->sent;
        for (int how = 0; how < 4; ++how) for (int n = 0; n < (how ? full : calls); ++n) {
            auto x = speakers(false); x->a.spk_ahead = 1; (how == 0 ? A.fail_at : how == 1 ? x->refuse : how == 2 ? x->mute_at : x->die_at) = n;
            if (!tac_start(&x->a)) life(*x);
            CHECK(!A.bad && !A.powered && !A.open && (how || x->a.error) && (!x->a.error || !A.loaded));
        }
    }
}
// thor-aud=48 and 58: the socket
static std::unique_ptr<World> socketed(int out) {auto w = speakers(false); w->a.spk_ahead = 1; w->a.jack_on = 1; w->a.jack_out = out; A.slow = 100; return w;}
static bool hphOn(World &w) {return (w.s.dev[1][0x3009] & 0xc0) == 0xc0;}
static void both1(World &w) {CHECK(!(hphOn(w) && A.powered));}                      // never both at once
static void walk(World &w) {   // in and out, while it plays and in silence
    const auto l = [&](uint32_t ms, bool out) {for (uint32_t i = 0; i < ms; i += 100) {live(w, 100, out); both1(w);}};
    l(500, true); w.s.insert(true); l(1000, true); w.s.insert(false); l(1000, true); w.s.insert(true); l(500, true); l(6000, false); w.s.insert(false); l(500, false); l(500, true); l(6000, false);
}
static void headphoneSocket() {
    for (auto &x : sound) x = 32767;
    {
        auto w = socketed(1); w->a.spk_vol = 4; A.top = 5;
        CHECK(!tac_start(&w->a) && w->a.jack_on && !w->a.jack_error && w->votes == 4 && A.loaded && simQuiet(w->s));
        live(*w, 500, true); CHECK(A.powered && A.open && !w->a.hph && !hphOn(*w) && peak(*w) == 16423);
        w->s.insert(true); live(*w, 700, true);
        CHECK(w->a.hph && hphOn(*w) && !A.powered && !A.open && !w->bitclk && w->a.out_on && !(w->s.reg[TAH_RXM][0x400] & 0x10) && (w->s.dev[1][0x30d3] & 0x1f) == 12);
        const uint32_t d = w->a.write_done; memset(w->shm.data(), 0, THOR_AUD_IN_AT); live(*w, 500, true); CHECK(w->a.write_done - d > 40 && peak(*w) == TAC_SPK_PEAK);   // the lower limit, whatever thor-vol says
        w->s.insert(false); live(*w, 1000, true); CHECK(!w->a.hph && !hphOn(*w) && simQuiet(w->s) && A.powered && A.open && w->a.jack_events == 2);
        live(*w, 6000, false); CHECK(!A.powered && A.loaded);
        const unsigned loads = A.loads; w->s.insert(true); live(*w, 500, false); CHECK(w->a.hph && !hphOn(*w) && A.loads == loads);   // in silence nothing is switched on
        live(*w, 500, true); CHECK(hphOn(*w) && !A.powered); live(*w, 6000, false); CHECK(!hphOn(*w) && simQuiet(w->s) && !w->out_run);
        CHECK(!w->a.error && !A.bad && !w->bad_order && !w->s.hangs && !w->s.loud && !w->a.strange && !w->a.hw.refused && simMicOff(w->s));
    }
    {   // a plug that is in at the start
        auto w = socketed(1); w->s.plug = true; CHECK(!tac_start(&w->a)); live(*w, 1000, true); CHECK(w->a.hph && hphOn(*w) && !A.powered && !w->a.error);
    }
    {   // 48 only reports
        auto w = socketed(0); CHECK(!tac_start(&w->a)); live(*w, 500, true); w->s.insert(true); live(*w, 1000, true);
        CHECK(w->a.plugged && w->a.jack_events == 1 && !w->a.hph && A.powered && !w->s.hph_max && !w->a.error);
    }
    {   // the stream stands still under the headphones: an end, not silence for ever
        auto w = socketed(1); w->s.plug = true; CHECK(!tac_start(&w->a)); live(*w, 1000, true); w->out_run = false; live(*w, 2000, true); CHECK(w->a.error == TAC_E_STREAM && quiet(*w));
    }
    {auto w = socketed(1); w->rail_bad = true; CHECK(!tac_start(&w->a) && w->a.jack_error == TAC_E_PLATFORM && !w->a.jack_on); live(*w, 1000, true); CHECK(A.powered && A.open && !w->a.error);}   // no codec: the speakers play
    int full = 0, calls = 0, codec = 0;
    {auto w = socketed(1); CHECK(!tac_start(&w->a)); walk(*w); CHECK(!w->a.error && !A.bad && !w->bad_order); full = w->sent; calls = A.calls; codec = (int)w->s.commands;}
    unsigned faults = 0, given = 0;
    for (int how = 0; how < 4; ++how) for (int n = 0; n < (how ? full : calls); ++n) {
        auto w = socketed(1); (how == 0 ? A.fail_at : how == 1 ? w->refuse : how == 2 ? w->mute_at : w->die_at) = n;
        if (!tac_start(&w->a)) walk(*w);
        CHECK(!A.bad && !w->s.hangs && !w->s.loud && !w->bad_order);
        if (!w->a.error) {CHECK(!A.powered && (w->a.jack_on ? simQuiet(w->s) : !(w->s.reg[TAH_TLMM][4] & 2))); continue;}
        ++faults; CHECK(!A.powered && !A.open && (quiet(*w) || !(w->s.reg[TAH_TLMM][4] & 2)));
        const int sent = w->sent; const unsigned stores = w->s.writes; live(*w, 1000, true); CHECK(w->sent == sent && w->s.writes == stores && !A.powered);
    }
    CHECK(faults > 100);
    for (int n = 0; n < codec; ++n) {   // each codec command lost in turn: never both, never on after the end; the speakers survive unless the headphones had the sound
        auto w = socketed(1); w->s.lose = n;
        if (!tac_start(&w->a)) walk(*w);
        CHECK(!A.bad && !w->s.hangs && !w->s.loud && !w->bad_order && !A.powered);
        CHECK(simQuiet(w->s) || !(w->s.reg[TAH_TLMM][4] & 2));
        given += w->a.jack_error != 0;
    }
    CHECK(given > 40);
    for (int when = 0; when < 60; ++when) {   // the DSP dies around a change
        auto w = socketed(1); CHECK(!tac_start(&w->a)); live(*w, 500, true); w->s.insert(true); live(*w, 10 * (uint32_t)when, true); w->die(); live(*w, 6000, true);
        CHECK(w->a.error && !A.powered && quiet(*w) && !w->s.hangs && !A.bad);
    }
    for (auto &x : sound) x = 5000;
}
static World *gLook; static unsigned gLooks;
static void look() {CHECK(gLook->votes == 2 && !gLook->dead); ++gLooks;}
int main() {
    for (auto &x : sound) x = 5000;
    int full = 0;
    {   // levels
        auto w = make(TAC_LV_ASK);
        CHECK(tac_start(&w->a) == 0 && w->a.state == TAC_READY && w->sent == 1 && !w->s.writes);
        live(*w, 100, true); CHECK(!w->s.writes && w->sent == 1 && tac_power(&w->a, 1) == 1);
        w = make(TAC_LV_CODEC);
        CHECK(tac_start(&w->a) == 0 && w->a.state == TAC_CODEC && !w->s.hangs && quiet(*w) && !w->s.hph_max);
        w = make(TAC_LV_OUT); w->want_in = true;
        CHECK(tac_start(&w->a) == 0 && w->a.opened == 1);
        live(*w, 500, true); CHECK(w->a.outs == 1 && !w->a.ins && w->a.writes > 30);
    }
    {   // playback, a pause shorter and longer than the hold, capture, both microphones
        auto w = make(TAC_LV_IN);
        CHECK(tac_start(&w->a) == 0 && w->a.state == TAC_SERVING && w->a.handle == 0x77);
        live(*w, 1000, true);
        CHECK(w->a.out_on && (w->s.dev[1][0x3009] & 0xfc) == 0xfc && !(w->s.reg[TAH_RXM][0x400] & 0x10) && w->a.write_done > 80 && !w->a.dropped);
        live(*w, 2000, false); CHECK(w->a.out_on); live(*w, 500, true); CHECK(w->a.outs == 1);
        live(*w, 6000, false); CHECK(!w->a.out_on && quiet(*w) && !w->out_run);
        w->want_in = true; live(*w, 1000, true);
        CHECK(w->a.outs == 2 && w->a.ins == 1 && w->written && w->ring[0] >= 1000 && w->a.in_peak == 1479);
        const uint64_t late = w->ms * 48 - w->written; CHECK(late < 4800);
        CHECK(!(w->s.reg[TAH_TXM][0x400] & 0x10) && (w->s.dev[1][0x345d] & 8));
        w->a.headset = 1; live(*w, 1000, true);
        CHECK(w->a.ins == 2 && !(w->s.dev[1][0x345d] & 8) && (w->s.dev[1][0x3409] & 0x20));
        w->want_in = false; live(*w, 50, true);
        CHECK(!w->a.in_on && simMicOff(w->s) && !w->written && !w->ring[0] && w->a.out_on);
        for (unsigned i = THOR_AUD_IN_AT; i < THOR_AUD_SHM_BYTES; ++i) if (w->shm[i]) {CHECK(false); break;}
        w->want_in = true; live(*w, 500, true); w->want_in = false; live(*w, 6000, false);
        CHECK(!w->a.error && quiet(*w) && !w->s.hangs && !w->s.loud && !w->bad_order && !w->a.hw.refused && !w->a.strange);
        full = w->sent;
    }
    for (int how = 0; how < 4; ++how) for (int n = 0; n < 5; ++n) {   // thor-aud=9: both votes held while looking, given back, no register written
        auto w = make(TAC_LV_ASK); gLook = w.get(); gLooks = 0;
        if (how) (how == 1 ? w->refuse : how == 2 ? w->mute_at : w->die_at) = n;
        const int e = tac_survey(&w->a, look);
        const bool blind = how && (n == 1 || n == 2 || (n == 0 && how == 3));   // a vote not granted, or no DSP: no look
        CHECK(!w->s.writes && !w->s.hangs && gLooks == (blind ? 0u : 1u));
        CHECK(how || (!e && !w->votes));
        if (how == 1 && n == 2) CHECK(e && !w->votes);
    }
    speakerRuns();
    microphoneBeside();
    volumes();
    startOfSound();
    headphoneSocket();
    unsigned faults = 0;
    for (int how = 0; how < 3; ++how) for (int n = 0; n < full; ++n) {   // each command refused, unanswered, or the DSP's last
        auto w = make(TAC_LV_IN);
        (how == 0 ? w->refuse : how == 1 ? w->mute_at : w->die_at) = n;
        const int e = tac_start(&w->a);
        if (!e) {
            live(*w, 1000, true); live(*w, 6000, false);
            w->want_in = true; live(*w, 1000, true); w->a.headset = 1; live(*w, 1000, true); w->want_in = false; live(*w, 6000, false);
        }
        CHECK(!w->s.hangs && !w->s.loud);
        if (w->a.error) {
            ++faults;
            CHECK(tac_power(&w->a, 1) == -1 && !w->a.out_on && !w->a.in_on);
            CHECK(w->a.state < TAC_READY || quiet(*w) || !(w->s.reg[TAH_TLMM][4] & 2));
            const int sent = w->sent; const unsigned writes = w->s.writes;
            live(*w, 3000, true); CHECK(w->sent == sent && w->s.writes == writes);
        } else CHECK(quiet(*w) && (n >= w->sent || n == 0 || w->kinds[n] == TAG_SPF));   // not reached, or a question for life, which has no refusal
    }
    CHECK(faults > 60);
    for (int when = 0; when < 40; ++when) {   // the DSP dies during sound: no register without a clock after the silence is noticed
        auto w = make(TAC_LV_IN);
        CHECK(!tac_start(&w->a)); w->want_in = true; live(*w, 1000 + 7 * (uint32_t)when, true);
        w->die(); live(*w, 8000, when & 1);
        CHECK(w->a.error && quiet(*w) && !w->s.hangs);
    }
    for (int again = 0; again < 2; ++again) {   // playback only: it dies in the pause, then the hold ends or the sound comes back
        auto w = make(TAC_LV_IN);
        CHECK(!tac_start(&w->a)); live(*w, 1000, true); live(*w, again ? 6000 : 500, false);
        w->die(); live(*w, 8000, again);
        CHECK(w->a.error == TAC_E_LOST && quiet(*w) && !w->s.hangs && !w->a.hw.voted);
    }
    {
        auto w = make(TAC_LV_IN); w->rail_bad = true; CHECK(tac_start(&w->a) == TAC_E_PLATFORM && !w->s.hangs && w->sent == 1);
        w = make(TAC_LV_IN); tac_up(&w->a, 0); CHECK(tac_start(&w->a) == TAC_E_LOST);
        w = make(TAC_LV_IN); w->a.up = 0; CHECK(tac_start(&w->a) == TAC_E_CHANNEL && !w->sent);
        w = make(TAC_LV_IN); CHECK(!tac_start(&w->a));
        uint8_t junk[64]; memset(junk, 0xff, sizeof junk); tac_receive(&w->a, junk, sizeof junk); tac_receive(&w->a, junk, 3); CHECK(w->a.strange == 2);
    }
    printf("commands in a full run: %d, faults seen: %u\n%s: %lu checks, %lu failures\n", full, faults, failures ? "FAILED" : "PASS", checks, failures);
    return failures != 0;
}
