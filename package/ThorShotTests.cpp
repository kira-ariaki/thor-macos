// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ThorShot.h and ThorShot.cpp itself (thor-shot=1), compiled against the stand-ins below:
//   geometry  every refusal of thor_shot_source_ok, the overflow cases, the top screen's shape for each rotation;
//   gate      boot argument absent / 0 / 2 / 2^32+1: nothing allocated, nothing registered, also on later ticks;
//   access    write, non-root read and non-root size query: EPERM with no byte out and before anything else is looked at;
//   states    not ready, missing buffer, bad shapes: ENXIO; short buffer: ENOMEM with nothing copied out; second reader: EBUSY;
//   bytes     both screens byte for byte, with padding, the memory ending at an unmapped page; chunks of at most 32 KiB;
//   failures  no bounce buffer, a copy-out that fails halfway: error, nothing leaked, the next read works.
// Build: c++ -std=c++17 (and gnu++2b) -Wall -Wextra -Werror -I package package/ThorShotTests.cpp -o t && ./t [--root <board>]
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

// ---- The kernel, as far as ThorShot.cpp uses it. The macros keep clear of a macOS SDK's own declarations.
#define mach_absolute_time host_mach_absolute_time
#define absolutetime_to_nanoseconds host_absolutetime_to_nanoseconds
#define sysctl_register_oid host_sysctl_register_oid
#undef CTLTYPE_OPAQUE
#undef CTLFLAG_RD
#undef CTLFLAG_LOCKED
#undef CTLFLAG_MASKED
#undef CTLFLAG_OID2
#undef OID_AUTO
#undef SYSCTL_OUT
enum : uint32_t {CTLTYPE_OPAQUE = 5, CTLFLAG_RD = 0x80000000u, CTLFLAG_LOCKED = 0x00800000u, CTLFLAG_MASKED = 0x04000000u, CTLFLAG_OID2 = 0x00400000u};
enum {OID_AUTO = -1, SYSCTL_OID_VERSION = 1};
struct sysctl_req {
    uint64_t oldptr; size_t oldlen, oldidx;
    int (*oldfunc)(struct sysctl_req *, const void *, size_t);
    uint64_t newptr; size_t newlen;
};
#define SYSCTL_OUT(r, p, l) (r->oldfunc)(r, p, l)
struct sysctl_oid_list {int none;};
struct sysctl_oid {
    sysctl_oid_list *oid_parent; int oid_number, oid_kind; void *oid_arg1; int oid_arg2; const char *oid_name;
    int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *); const char *oid_fmt, *oid_descr; int oid_version, oid_refcnt;
};
static sysctl_oid_list sysctl__kern_children;

namespace host {
std::map<std::string, uint64_t> args;
std::vector<sysctl_oid *> oids;
long allocated; unsigned allocations, parses; bool noMemory;
unsigned uid; uint64_t ns = 1234567890123ull;
std::vector<size_t> outs; int failOut; std::function<void()> onOut;
void *alloc(size_t n, bool zero) {
    if (noMemory) return nullptr;
    allocated += static_cast<long>(n); ++allocations;
    void *p = malloc(n); memset(p, zero ? 0 : 0xa5, n); return p;
}
void release(void *p, size_t n) {allocated -= static_cast<long>(n); free(p);}
// bsd/kern/kern_newsysctl.c sysctl_old_user
int out(struct sysctl_req *r, const void *p, size_t l) {
    if (r->oldptr) {
        outs.push_back(l);
        if (onOut) onOut();
        if (failOut && static_cast<int>(outs.size()) == failOut) return EFAULT;
        if (r->oldlen - r->oldidx < l) return ENOMEM;
        memcpy(reinterpret_cast<void *>(static_cast<uintptr_t>(r->oldptr + r->oldidx)), p, l);
    }
    r->oldidx += l;
    return 0;
}
}  // namespace host
#define IOMallocZero(n) host::alloc(n, true)
#define IOMallocData(n) host::alloc(n, false)
#define IOFreeData(p, n) host::release(p, n)
typedef int kauth_cred_t;
static kauth_cred_t kauth_cred_get() {return 1;}
static unsigned kauth_cred_getuid(kauth_cred_t) {return host::uid;}
static uint64_t mach_absolute_time() {return host::ns;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
static void sysctl_register_oid(sysctl_oid *o) {host::oids.push_back(o);}
static bool PE_parse_boot_argn(const char *name, void *value, int size) {
    ++host::parses;
    const auto it = host::args.find(name);
    if (it == host::args.end()) return false;
    memcpy(value, &it->second, static_cast<size_t>(size)); return true;   // little endian, as argnumcpy
}
#define THOR_SHOT_HOST
#define SHOT_WEAK __attribute__((weak))
#define SHOT_STR(lit) lit
#include "ThorShot.cpp"

extern "C" {
volatile uint32_t native_legacy_stage; volatile uint64_t native_legacy_gop_virtual, native_legacy_gop_bytes, native_legacy_copy_n;
volatile uint32_t native_legacy_gop_width, native_legacy_gop_height; struct thor_second_rec *volatile native_thor_second;
}

static int failures, checks;
#define CHECK(c) do {++checks; if (!(c)) {if (failures < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures;}} while (0)

// Memory whose last byte is followed by an unmapped page.
struct Fenced {
    uint8_t *base, *p; size_t span;
    explicit Fenced(size_t n) {
        const size_t page = static_cast<size_t>(sysconf(_SC_PAGESIZE)), body = (n + page - 1) / page * page;
        span = body + page;
        base = static_cast<uint8_t *>(mmap(nullptr, span, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0));
        if (base == MAP_FAILED || mprotect(base + body, page, PROT_NONE)) {printf("mmap failed\n"); exit(2);}
        p = base + body - n;
        uint32_t x = 0x12345678u;
        for (size_t i = 0; i < n; ++i) {x = x * 1664525u + 1013904223u; p[i] = static_cast<uint8_t>(x >> 24);}
    }
    ~Fenced() {munmap(base, span);}
    uint64_t va() const {return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p));}
};

struct Result {int error; size_t idx; std::vector<uint8_t> data;};
static Result get(unsigned which, size_t room, bool sizeOnly = false, uint64_t newptr = 0) {
    Result r; r.data.assign(room + 16, 0xee);
    sysctl_req q = {}; q.oldfunc = host::out; q.newptr = newptr; q.newlen = newptr ? 4 : 0;
    if (!sizeOnly) {q.oldptr = reinterpret_cast<uintptr_t>(r.data.data()); q.oldlen = room;}
    host::outs.clear();
    sysctl_oid *o = host::oids[which];
    r.error = o->oid_handler(o, o->oid_arg1, o->oid_arg2, &q);
    r.idx = q.oldidx;
    for (size_t i = room; i < room + 16; ++i) CHECK(r.data[i] == 0xee);
    CHECK(host::allocated == static_cast<long>(sizeof(State)));   // the bounce buffer is gone
    CHECK(gState->busy == 0u || host::onOut);
    return r;
}
static bool untouched(const Result &r) {for (uint8_t b : r.data) if (b != 0xee) return false; return r.idx == 0 && host::outs.empty();}

static void testLayout() {
    CHECK(sizeof(thor_shot_header) == 64 && offsetof(thor_shot_header, header_bytes) == 8 && offsetof(thor_shot_header, width) == 16);
    CHECK(offsetof(thor_shot_header, stride) == 24 && offsetof(thor_shot_header, rotation) == 32 && offsetof(thor_shot_header, data_bytes) == 40);
    CHECK(offsetof(thor_shot_header, count) == 48 && offsetof(thor_shot_header, uptime_ms) == 56);
    const uint32_t m = THOR_SHOT_MAGIC, f = THOR_SHOT_BGRA;
    CHECK(!memcmp(&m, "SHOT", 4) && !memcmp(&f, "BGRA", 4));
}
static thor_shot_source good() {
    thor_shot_source s = {}; s.va = 0x10000; s.width = 1080; s.height = 1920; s.stride = 4320; s.bytes = 4320ull * 1920; return s;
}
static void testGeometry() {
    thor_shot_source s = good(); CHECK(thor_shot_source_ok(&s));
    CHECK(thor_shot_data_bytes(&s) == 8294400u && thor_shot_total(&s) == 8294464u);
#define BAD(change) do {s = good(); change; CHECK(!thor_shot_source_ok(&s));} while (0)
#define OK(change) do {s = good(); change; CHECK(thor_shot_source_ok(&s));} while (0)
    BAD(s.va = 0); BAD(s.va += 4); BAD(s.va += 1); OK(s.va += 8);
    BAD(s.width = 0); BAD(s.height = 0); BAD(s.stride = 0); BAD(s.bytes = 0);
    BAD(--s.bytes); OK(++s.bytes); BAD(++s.height);
    BAD(++s.width); BAD(s.stride -= 8); BAD(s.stride = 4324; s.bytes *= 2); OK(s.stride = 4328; s.bytes *= 2);
    OK(s.width = 16384; s.stride = 65536; s.bytes = 65536ull * 1920); BAD(s.width = 16385; s.stride = 65544; s.bytes = ~0ull);
    BAD(s.width = 16; s.stride = 65544; s.bytes = ~0ull);
    OK(s.height = 16384; s.bytes = ~0ull); BAD(s.height = 16385; s.bytes = ~0ull);
    // products that wrap in 32 bits
    BAD(s.width = 0x40000000u; s.bytes = ~0ull); BAD(s.width = 0x40000001u; s.stride = 8; s.bytes = ~0ull);
    BAD(s.stride = 0x80000000u; s.height = 2; s.bytes = ~0ull); BAD(s.height = 0xffffffffu; s.bytes = ~0ull);
    // the end of the address space
    BAD(s.va = ~0ull - 7u); BAD(s.va = 0ull - 8294400u + 8u); OK(s.va = 0ull - 8294400u - 8u);

    CHECK(thor_shot_rotation(0) == 0 && thor_shot_rotation(1) == 1 && thor_shot_rotation(2) == 0 && thor_shot_rotation(3) == 3 && thor_shot_rotation(4) == 0);
    s = good(); s.width = s.height = s.stride = 0;
    thor_shot_top_shape(&s, 1920, 1080, 3); CHECK(s.width == 1080 && s.height == 1920 && s.stride == 4320 && s.rotation == 3 && thor_shot_source_ok(&s));
    thor_shot_top_shape(&s, 1920, 1080, 1); CHECK(s.width == 1080 && s.height == 1920 && s.stride == 4320 && s.rotation == 1);
    thor_shot_top_shape(&s, 1080, 1920, 0); CHECK(s.width == 1080 && s.height == 1920 && s.stride == 4320 && s.rotation == 0);
    thor_shot_top_shape(&s, 1920, 1080, 0); CHECK(s.width == 1920 && s.stride == 7680 && thor_shot_source_ok(&s));
    s.bytes += 8; thor_shot_top_shape(&s, 1920, 1080, 3); CHECK(s.stride == 0 && !thor_shot_source_ok(&s));   // not whole rows
    s.bytes = 1ull << 45; thor_shot_top_shape(&s, 1u << 13, 1080, 3); CHECK(s.stride == 0);                    // 2^32 a row
    s.bytes = ((1ull << 32) + 4320u) * 1920u; thor_shot_top_shape(&s, 1920, 1080, 3); CHECK(s.stride == 0);     // 4320 in the low 32 bits
    thor_shot_top_shape(&s, 0, 0, 3); CHECK(s.stride == 0 && !thor_shot_source_ok(&s));
}

static void testOff() {
    for (int form = 0; form < 4; ++form) {
        gAsked = false; host::args.clear(); host::args["sheng-fb-rotate"] = 3;
        if (form == 1) host::args["thor-shot"] = 0;
        if (form == 2) host::args["thor-shot"] = 2;
        if (form == 3) host::args["thor-shot"] = 0x100000001ull;
        host::parses = 0;
        thor_shot_tick(); host::args["thor-shot"] = 1; thor_shot_tick();
        CHECK(host::parses == 1 && host::allocations == 0 && host::oids.empty() && !gState);
    }
}
static void testOn() {
    gAsked = false; host::args["thor-shot"] = 1;
    thor_shot_tick(); thor_shot_tick();
    CHECK(host::oids.size() == 2 && host::allocations == 1 && gState && gState->rotation == 3);
    if (host::oids.size() != 2) {printf("no sysctls\n"); exit(1);}
    const char *names[2] = {"thor_shot_top", "thor_shot_bottom"};
    for (int i = 0; i < 2; ++i) {
        const sysctl_oid *o = host::oids[static_cast<size_t>(i)];
        CHECK(!strcmp(o->oid_name, names[i]) && o->oid_arg2 == i && o->oid_parent == &sysctl__kern_children && o->oid_number == OID_AUTO);
        CHECK(static_cast<uint32_t>(o->oid_kind) == (CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_MASKED | CTLFLAG_OID2));
        CHECK(o->oid_descr && *o->oid_descr && o->oid_version == SYSCTL_OID_VERSION && o->oid_fmt && o->oid_handler);
    }
}
static thor_second_rec *gRec;
static void setTop(const Fenced &m, uint32_t w, uint32_t h, size_t bytes) {
    native_legacy_gop_virtual = m.va(); native_legacy_gop_bytes = bytes; native_legacy_gop_width = w; native_legacy_gop_height = h; native_legacy_stage = 10;
}
static void testAccess(size_t total) {   // both screens ready
    for (unsigned w = 0; w < 2; ++w) {
        host::uid = 0; Result r = get(w, total, false, 0x1000); CHECK(r.error == EPERM && untouched(r));
        r = get(w, 0, true, 0x1000); CHECK(r.error == EPERM && r.idx == 0);
        host::uid = 501; r = get(w, total); CHECK(r.error == EPERM && untouched(r));
        r = get(w, 0, true); CHECK(r.error == EPERM && r.idx == 0);
        r = get(w, 8); CHECK(r.error == EPERM && untouched(r));
        const uint32_t stage = native_legacy_stage; thor_second_rec *rec = native_thor_second;   // not ready: still EPERM
        native_legacy_stage = 0; native_thor_second = nullptr; r = get(w, total); CHECK(r.error == EPERM && untouched(r));
        native_legacy_stage = stage; native_thor_second = rec; host::uid = 0;
    }
}
static void picture(unsigned which, const Fenced &m, uint32_t w, uint32_t h, uint32_t stride, uint32_t rotation, uint32_t flags, uint64_t count) {
    const size_t data = static_cast<size_t>(stride) * h, total = data + 64;
    Result r = get(which, 0, true); CHECK(r.error == 0 && r.idx == total);
    for (size_t room : {total, total + 1, total * 2}) {
        r = get(which, room); CHECK(r.error == 0 && r.idx == total);
        thor_shot_header t; memcpy(&t, r.data.data(), sizeof t);
        CHECK(t.magic == THOR_SHOT_MAGIC && t.version == 1 && t.header_bytes == 64 && t.screen == which && t.width == w && t.height == h && t.stride == stride);
        CHECK(t.format == THOR_SHOT_BGRA && t.rotation == rotation && t.flags == flags && t.data_bytes == data && t.count == count && t.uptime_ms == 1234567u);
        CHECK(!memcmp(r.data.data() + 64, m.p, data));
        for (size_t i = total; i < room; ++i) if (r.data[i] != 0xee) {CHECK(false); break;}
        for (size_t n : host::outs) CHECK(n <= 32768u);
        CHECK(host::outs.size() == 1 + (data + 32767) / 32768);
        // no kernel address in the header
        for (size_t at = 0; at + 8 <= 64; ++at) {uint64_t v; memcpy(&v, r.data.data() + at, 8); CHECK(v != m.va());}
    }
    for (size_t room : {total - 1, total - 8, static_cast<size_t>(64), static_cast<size_t>(1), static_cast<size_t>(0)}) {
        r = get(which, room); CHECK(r.error == ENOMEM && untouched(r));
    }
}
static void testScreens() {
    Fenced top(4320u * 1920u), bottom(THOR_SECOND_BYTES);
    gRec = static_cast<thor_second_rec *>(calloc(1, sizeof *gRec));
    // not ready
    for (unsigned w = 0; w < 2; ++w) {Result r = get(w, 4096); CHECK(r.error == ENXIO && untouched(r)); r = get(w, 0, true); CHECK(r.error == ENXIO && r.idx == 0);}
    setTop(top, 1920, 1080, 4320u * 1920u); native_legacy_copy_n = 0x100000007ull;
    for (uint32_t stage : {0u, 5u, 6u, 8u, 9u, 11u}) {native_legacy_stage = stage; CHECK(get(0, 0, true).error == ENXIO);}
    native_legacy_stage = 10;
    native_legacy_gop_virtual = 0; CHECK(get(0, 0, true).error == ENXIO); setTop(top, 1920, 1080, 4320u * 1920u);
    native_legacy_gop_bytes = 4320u * 1920u - 8; CHECK(get(0, 0, true).error == ENXIO); setTop(top, 1920, 1080, 4320u * 1920u);
    native_thor_second = gRec;
    gRec->buf_va = bottom.va(); gRec->buf_bytes = static_cast<uint32_t>(THOR_SECOND_BYTES); gRec->buf_stride = THOR_SECOND_STRIDE; gRec->k[TS_COPIES] = 42;
    for (uint32_t st : {0u, 1u, 3u, 0xffffffffu}) {gRec->k[TS_STATE] = st; CHECK(get(1, 0, true).error == ENXIO);}
    gRec->k[TS_STATE] = 2;
    gRec->buf_va = 0; CHECK(get(1, 0, true).error == ENXIO); gRec->buf_va = bottom.va();
    gRec->buf_bytes = 4992u * 1080u - 1; CHECK(get(1, 0, true).error == ENXIO); gRec->buf_bytes = static_cast<uint32_t>(THOR_SECOND_BYTES);
    // the known pictures
    picture(0, top, 1080, 1920, 4320, 3, 0, 0x100000007ull);
    picture(1, bottom, 1240, 1080, 4992, 0, THOR_SHOT_F_BEFORE_TURN, 42);
    testAccess(4320u * 1920u + 64);
    {   // rows with padding on the top screen, a last chunk of a few bytes, and no turn
        Fenced m(4352u * 100u); setTop(m, 100, 1080, 4352u * 100u); picture(0, m, 1080, 100, 4352, 3, 0, 0x100000007ull);
        gState->rotation = 0; setTop(m, 1080, 100, 4352u * 100u); picture(0, m, 1080, 100, 4352, 0, 0, 0x100000007ull); gState->rotation = 3;
        Fenced t(8u * 4097u); setTop(t, 4097, 2, 8u * 4097u); picture(0, t, 2, 4097, 8, 3, 0, 0x100000007ull);
        setTop(top, 1920, 1080, 4320u * 1920u);
    }
    {   // a second reader while the first copies
        const size_t total = 4992u * 1080u + 64; int inner[2] = {-1, -1}; size_t innerOut = 1; bool once = false;
        host::onOut = [&] {
            if (once || host::outs.size() != 3) return;
            once = true; std::vector<uint8_t> buf(4320u * 1920u + 64, 0xee);
            for (unsigned w = 0; w < 2; ++w) {
                sysctl_req q = {}; q.oldfunc = host::out; q.oldptr = reinterpret_cast<uintptr_t>(buf.data()); q.oldlen = buf.size();
                inner[w] = host::oids[w]->oid_handler(host::oids[w], nullptr, static_cast<int>(w), &q); innerOut = w ? innerOut + q.oldidx : q.oldidx;
            }
        };
        Result r = get(1, total); host::onOut = nullptr;
        CHECK(once && inner[0] == EBUSY && inner[1] == EBUSY && innerOut == 0 && r.error == 0 && !memcmp(r.data.data() + 64, bottom.p, total - 64));
        CHECK(gState->busy == 0 && get(0, 4320u * 1920u + 64).error == 0);
        host::failOut = 1; r = get(1, total); CHECK(r.error == EFAULT && r.idx == 0 && host::outs.size() == 1);
        host::failOut = 5; r = get(1, total); CHECK(r.error == EFAULT && r.idx == 64 + 3 * 32768u && host::outs.size() == 5); host::failOut = 0;
        CHECK(get(1, total).error == 0);
        host::noMemory = true; r = get(1, total); host::noMemory = false; CHECK(r.error == ENOBUFS && r.idx == 64);
        CHECK(get(1, total).error == 0);
    }
    native_thor_second = nullptr; CHECK(get(1, 0, true).error == ENXIO); free(gRec);
}
static std::string slurp(const std::string &p) {std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str();}
static unsigned count(const std::string &s, const char *t) {unsigned n = 0; for (size_t at = 0; (at = s.find(t, at)) != std::string::npos; ++at) ++n; return n;}
static void testSources(const std::string &root) {
    const std::string log = slurp(root + "/package/BootLog.c"), build = slurp(root + "/scripts/build-gop-legacy-display-27.py"), ldp = slurp(root + "/package/LegacyDisplayProbe.cpp");
    CHECK(count(log, "    if (&thor_shot_tick) thor_shot_tick();") == 1 && count(log, "extern void thor_shot_tick(void) __attribute__((weak_import));") == 1);
    CHECK(count(build, "('ThorShot', ()),") == 1 && count(build, "('ThorShot.cpp', 'ThorShot.h')") == 1);
    // what findTop relies on
    CHECK(count(ldp, "native_legacy_stage=10;") == 1 && count(ldp, "native_legacy_gop_width=width;native_legacy_gop_height=height;") == 1);
    CHECK(count(ldp, "volatile uint64_t native_legacy_copy_n,") == 1);
}
int main(int argc, char **argv) {
    testLayout(); testGeometry(); testOff(); testOn(); testScreens();
    if (argc == 3 && !strcmp(argv[1], "--root")) testSources(argv[2]);
    printf("thor shot: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
