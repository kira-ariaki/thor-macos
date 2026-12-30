// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef THOR_WD_H
#define THOR_WD_H
// AYN Thor, round T60: the boot argument thor-wd, shared by the loader (DarwinBoot, DB_BOARD=THOR; its copy of this file is identical)
// and the kernel (ThorWatchdog.cpp). Pure logic, no includes, host-tested by ThorWdTests.cpp.
//   thor-wd absent or 1  the loader's watchdog core resets the board after 75 beats of 8 s, as before T60
//   thor-wd=0            no watchdog core, no timed reset
//   thor-wd=2            the core resets only when the kernel's heartbeat word stops changing for 15 beats (120 s); until the kernel's
//                        first heartbeat the 75-beat limit holds
// Every other value, a bare name and a repeated argument mean 1.
// The loader reports what it did in a second token it appends to the kernel's command line: thor-wdl=0, or
// thor-wdl=2:<page, 16 hex digits>:<nonce, 8 hex digits>. The kernel relaxes its own limits only when that token agrees with thor-wd,
// so an older loader, a core that did not start or a full command line leave every limit as it was.

#define THOR_WD_OFF 0u
#define THOR_WD_ON 1u
#define THOR_WD_HB 2u
#define THOR_WD_BEATS 75u         // beats of 8 s without any heartbeat (DB_WD_BEATS)
#define THOR_WD_STALE 15u         // beats of 8 s with an unchanged heartbeat word
#define THOR_WD_CMDLINE 1024u     // boot_args CommandLine
// The core's page (EfiReservedMemoryType, below the kernel's window; the firmware may take it from either DRAM bank, T65). 0x000 code, 0x800 the parameters of DbWdCore, then:
#define THOR_WD_P_MAGIC 0x840u    // THOR_WD_MAGIC, nonce (loader)
#define THOR_WD_P_NONCE 0x844u
#define THOR_WD_P_HB 0x880u       // the heartbeat word (kernel); 0 = never started
#define THOR_WD_P_BEAT 0x8C0u     // the core's beat, age and last heartbeat seen (core)
#define THOR_WD_P_AGE 0x8C4u
#define THOR_WD_P_SEEN 0x8C8u
#define THOR_WD_PAGE 0x1000u
#define THOR_WD_MAGIC 0x32445754u // "TWD2"

enum {THOR_WD_WHY_ABSENT, THOR_WD_WHY_OK, THOR_WD_WHY_VALUE, THOR_WD_WHY_TWICE};

static inline int thor_wd_sep(char c) {return c == ' ' || c == '\t' || c == 0;}   // pexpert/gen/bootargs.c isargsep

// Tokens whose name is exactly `name` (with or without '='). *value: the first one's text after '=', or 0 for a bare name.
static inline unsigned thor_wd_find(const char *args, const char *name, const char **value) {
    unsigned n = 0;
    *value = 0;
    for (const char *p = args; *p;) {
        while (*p && thor_wd_sep(*p)) ++p;
        const char *q = p, *m = name;
        while (*m && *q == *m) {++q; ++m;}
        if (*p && !*m && (*q == '=' || thor_wd_sep(*q))) {
            if (!n && *q == '=') *value = q + 1;
            ++n;
        }
        while (!thor_wd_sep(*p)) ++p;
    }
    return n;
}

// The mode thor-wd asks for: 0 and 2 only for the exact texts "0" and "2", given once.
static inline unsigned thor_wd_request(const char *args, unsigned *why) {
    const char *v;
    const unsigned n = thor_wd_find(args, "thor-wd", &v);
    *why = n == 0u ? THOR_WD_WHY_ABSENT : n > 1u ? THOR_WD_WHY_TWICE : THOR_WD_WHY_VALUE;
    if (n != 1u || !v || *v < '0' || *v > '2' || !thor_wd_sep(v[1])) return THOR_WD_ON;
    *why = THOR_WD_WHY_OK;
    return (unsigned)*v - (unsigned)'0';
}

// Loader: a thor-wdl token that came with the entry's arguments is not the loader's; its first letter is changed. Returns how many.
static inline unsigned thor_wd_defang(char *args) {
    unsigned n = 0;
    const char *v;
    while (thor_wd_find(args, "thor-wdl", &v)) {
        for (char *p = args; *p;) {
            while (*p && thor_wd_sep(*p)) ++p;
            const char *m = "thor-wdl";
            char *q = p;
            while (*m && *q == *m) {++q; ++m;}
            if (*p && !*m && (*q == '=' || thor_wd_sep(*q))) {*p = 'x'; ++n;}
            while (!thor_wd_sep(*p)) ++p;
        }
    }
    return n;
}

static inline char *thor_wd_hex(char *p, unsigned long long v, unsigned digits) {
    while (digits--) *p++ = "0123456789abcdef"[(v >> (4u * digits)) & 15u];
    return p;
}

// Loader: append the report. 0 (and nothing written) when it does not fit in cap bytes with its NUL.
static inline int thor_wd_report(char *args, unsigned cap, unsigned mode, unsigned long long page, unsigned nonce) {
    const char *head = mode == THOR_WD_HB ? " thor-wdl=2:" : " thor-wdl=0";
    unsigned len = 0, need = 0;
    while (args[len]) ++len;
    while (head[need]) ++need;
    if (mode == THOR_WD_HB) need += 25u;
    if (len + need + 1u > cap) return 0;
    char *p = args + len;
    while (*head) *p++ = *head++;
    if (mode == THOR_WD_HB) {p = thor_wd_hex(p, page, 16u); *p++ = ':'; p = thor_wd_hex(p, nonce, 8u);}
    *p = 0;
    return 1;
}

static inline const char *thor_wd_unhex(const char *p, unsigned digits, unsigned long long *v) {
    *v = 0;
    for (; digits; --digits, ++p) {
        const char c = *p;
        if (c >= '0' && c <= '9') *v = *v << 4 | ((unsigned long long)c - (unsigned long long)'0');
        else if (c >= 'a' && c <= 'f') *v = *v << 4 | ((unsigned long long)c - (unsigned long long)'a' + 10ull);
        else return 0;
    }
    return p;
}

// Kernel: what the loader runs. THOR_WD_ON unless its one report agrees with thor-wd.
struct thor_wd_boot {unsigned req, why, loader, nonce; unsigned long long page;};
static inline void thor_wd_read(const char *args, struct thor_wd_boot *b) {
    const char *v;
    unsigned long long page = 0, nonce = 0;
    b->req = thor_wd_request(args, &b->why);
    b->loader = THOR_WD_ON; b->nonce = 0; b->page = 0;
    if (thor_wd_find(args, "thor-wdl", &v) != 1u || !v) return;
    if (b->req == THOR_WD_OFF && v[0] == '0' && thor_wd_sep(v[1])) {b->loader = THOR_WD_OFF; return;}
    if (b->req != THOR_WD_HB || v[0] != '2' || v[1] != ':') return;
    if (!(v = thor_wd_unhex(v + 2, 16u, &page)) || *v != ':' || !(v = thor_wd_unhex(v + 1, 8u, &nonce)) || !thor_wd_sep(*v)) return;
    b->loader = THOR_WD_HB; b->page = page; b->nonce = (unsigned)nonce;
}

// Kernel: may the timed limits (bs48 after publication, the bottom panel's 570 s) be dropped? seen: the core's THOR_WD_P_SEEN, nonzero
// once the core itself has left its 75-beat limit.
static inline int thor_wd_hold(unsigned loader, unsigned seen) {
    return loader == THOR_WD_OFF || (loader == THOR_WD_HB && seen != 0u);
}

// Kernel: is the reported page one the heartbeat may be written to? 0, or why not (bits). Checked before the page is mapped; the magic
// and the nonce are compared after mapping it, before the first store.
#define THOR_WD_BAD_ALIGN 1u
#define THOR_WD_BAD_WINDOW 2u     // not wholly below the kernel's window
#define THOR_WD_BAD_RUN 4u        // inside memory the kernel took over outside its window
#define THOR_WD_BAD_MANAGED 8u    // a page the kernel's allocator manages
#define THOR_WD_BAD_MAGIC 16u
#define THOR_WD_BAD_MAP 32u
#define THOR_WD_BAD_CARVE 64u     // overlaps a range the devicetree reserves, or the audio driver's fixed buffer
#define THOR_WD_BAD_DRAM 128u     // not wholly inside one memory range of the devicetree
#define THOR_WD_RUNS 64u          // ARM_VM_OUTSIDE_RANGES (arm_vm_init.c)
// T65: Thor's devicetree (thor-live.dts; tools/thor-wd-dt-check.py compares both tables with it), [base, end) pairs. Until T65 only the
// high bank was accepted; the firmware gave 0xc38fd000 (round T60), so the kernel sent no heartbeat.
static inline int thor_wd_in_dram(unsigned long long page) {
    static const unsigned long long dram[] = {   // /memory reg, without its empty entry
        0x80000000ull, 0x80e00000ull, 0x811d0000ull, 0xd8000000ull, 0xd8140000ull, 0xd8160000ull, 0xe1bb0000ull, 0x100000000ull,
        0x880000000ull, 0x8b8400000ull, 0x8c0000000ull, 0xa00000000ull, 0xa00000000ull, 0xc00000000ull};
    for (unsigned i = 0; i < sizeof dram / sizeof dram[0]; i += 2u)
        if (page >= dram[i] && page < dram[i + 1u] && dram[i + 1u] - page >= THOR_WD_PAGE) return 1;
    return 0;
}
static inline int thor_wd_in_carveout(unsigned long long page) {
    static const unsigned long long carve[] = {   // /reserved-memory, every node with a reg; neighbours joined
        0x80000000ull, 0x81200000ull,   // hyp, cpusys-vm, hyp-tags, hyp-tags-reserved
        0x81a00000ull, 0x81cf5000ull,   // xbl-dt-log, aop-cmd-db, aop-config, chipinfo
        0x81d00000ull, 0x81f20000ull,   // smem, adsp-mhi
        0x82600000ull, 0x82800000ull,   // global-sync, tz-stat
        0x9b09a000ull, 0x9b09c000ull,   // gpu-micro-code
        0x9b100000ull, 0x9b300000ull,   // spss, spu-secure-shared-memory
        0x9bb00000ull, 0xa2a80000ull,   // video, cvp, cdsp, q6-cdsp-dtb, q6-adsp-dtb, adspslpi
        0xb8000000ull, 0xbab00000ull,   // splash
        0xd8100000ull, 0xd8800000ull,   // xbl-sc, cpucp-fw, qtee
        0xe6440000ull, 0xe671d000ull,   // hwfence-shbuf
        0xfce00000ull, 0xffe00000ull,   // hyp-ext-tags, hyp-ext-reserved, llcc_lpi
        0xd0000000ull, 0xd0010000ull};  // not in the devicetree: AudioProbe.cpp kLowBuffer, AdspProbe.cpp kAmpLow
    for (unsigned i = 0; i < sizeof carve / sizeof carve[0]; i += 2u)
        if (page < carve[i + 1u] && carve[i] < page + THOR_WD_PAGE) return 1;
    return 0;
}
static inline unsigned thor_wd_page_bad(unsigned long long page, unsigned long long win, const unsigned long long *runs, unsigned nruns, int managed) {
    unsigned bad = 0;
    if (page & (THOR_WD_PAGE - 1u)) bad |= THOR_WD_BAD_ALIGN;
    if (page >= win || win - page < THOR_WD_PAGE) bad |= THOR_WD_BAD_WINDOW;
    if (!thor_wd_in_dram(page)) bad |= THOR_WD_BAD_DRAM;
    if (thor_wd_in_carveout(page)) bad |= THOR_WD_BAD_CARVE;
    for (unsigned i = 0; i < nruns; ++i)
        if (page < runs[2u * i + 1u] && runs[2u * i] < page + THOR_WD_PAGE) bad |= THOR_WD_BAD_RUN;
    if (managed) bad |= THOR_WD_BAD_MANAGED;
    return bad;
}

// Kernel: send a heartbeat now? Not after a panic (for good: the panic screen parks one CPU, the others and this thread run on), and not
// while the boot log's writer, in its running state, has finished no round for THOR_WD_LOG_MS (its rounds write to the UFS every 2 s).
#define THOR_WD_LOG_MS 120000u
#define THOR_WD_PERIOD_MS 5000u
enum {THOR_WD_BEAT, THOR_WD_SKIP, THOR_WD_PANIC};
struct thor_wd_live {unsigned rounds; unsigned long long since_ms;};
static inline int thor_wd_alive(struct thor_wd_live *l, int panicked, unsigned log_state, unsigned rounds, unsigned long long now_ms) {
    if (panicked) return THOR_WD_PANIC;
    if (log_state != 2u || rounds != l->rounds) {l->rounds = rounds; l->since_ms = now_ms; return THOR_WD_BEAT;}
    return now_ms - l->since_ms >= THOR_WD_LOG_MS ? THOR_WD_SKIP : THOR_WD_BEAT;
}

static inline unsigned thor_wd_next(unsigned hb) {return hb + 1u ? hb + 1u : 1u;}   // never 0

// The heartbeat core's decision at one beat: the reference for Entry.S DbWdHbCore, which tools/thor-wd-loader-check.py runs against it.
struct thor_wd_core {unsigned beat, age, seen;};
static inline int thor_wd_beat(struct thor_wd_core *c, unsigned hb) {
    ++c->beat;
    if (hb != 0u && hb != c->seen) {c->seen = hb; c->age = 0;}
    else if (c->seen) ++c->age;
    return c->seen ? c->age >= THOR_WD_STALE : c->beat >= THOR_WD_BEATS;
}

// Kernel: native_thor_wd (ThorWatchdog.cpp) and its row (BootLog.c). bs48, bottom: the limit in force in seconds, 0 none.
// st: 1 no heartbeat needed, 2 heartbeat running, 3 stopped after a panic, -1 page refused (bad = THOR_WD_BAD_*), -2 no thread.
enum {TW_ST, TW_REQ, TW_WHY, TW_LOADER, TW_HOLD, TW_BS48, TW_BOTTOM, TW_BAD, TW_PA_HI, TW_PA_LO, TW_HB, TW_SEEN, TW_BEAT, TW_AGE, TW_SKIP, THOR_WD_WORDS};
#define THOR_WD_S_FMT "[thor wd] S req=%u why=%u loader=%u bs48=%us bottom=%us st=%d bad=%x pa=%x%08x hb=%u seen=%u beat=%u age=%u skip=%u"
static inline unsigned thor_wd_bs48_s(int hold, int arg0) {return hold || arg0 ? 0u : 1300u;}
static inline unsigned thor_wd_bottom_s(int hold, int given, unsigned value) {return given ? value : hold ? 0u : 570u;}
#endif
