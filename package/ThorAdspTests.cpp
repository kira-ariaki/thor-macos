// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of ThorAdsp.h (T62): argument policy, carve-outs against Thor's memory map, the SMEM survey over built images (in memory the
// survey can only read), the send allow-list over every opcode and property, the rows. Links QcomSmem.c, QcomSmp2p.c, ShengBattmgr.c.
#include <stdio.h>
#include <stdlib.h>
#include <initializer_list>
#include <string.h>
#include <sys/mman.h>
#include "ThorAdsp.h"
#include "ShengBattmgr.h"
static unsigned failures, checks;
#define CHECK(x) do {++checks; if (!(x)) {if (++failures < 20) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x);}} while (0)

static void test_policy() {
    CHECK(thor_adsp_policy(0) == THOR_ADSP_OFF && thor_adsp_policy(1) == THOR_ADSP_SURVEY);
    for (uint64_t v = 2; v < 70000; ++v) CHECK(thor_adsp_policy(v) == THOR_ADSP_REFUSED);
    for (unsigned b = 1; b < 64; ++b) CHECK(thor_adsp_policy(1ull << b) == THOR_ADSP_REFUSED && thor_adsp_policy(1ull << b | 1u) == THOR_ADSP_REFUSED);
    CHECK(thor_adsp_policy(~0ull) == THOR_ADSP_REFUSED);
#ifdef THOR_ADSP_START
    CHECK(thor_adsp_policy_start(0) == THOR_ADSP_OFF && thor_adsp_policy_start(1) == THOR_ADSP_SURVEY && thor_adsp_policy_start(2) == THOR_ADSP_DSP);
    for (uint64_t v = 3; v < 70000; ++v) CHECK(thor_adsp_policy_start(v) == THOR_ADSP_REFUSED);
    for (unsigned b = 2; b < 64; ++b) for (uint64_t low = 0; low < 4; ++low) CHECK(thor_adsp_policy_start(1ull << b | low) == THOR_ADSP_REFUSED);
    for (uint64_t level : {0ull, 1ull, 2ull, 3ull, 0x100000002ull}) for (uint64_t batt : {0ull, 1ull, 2ull, 3ull, 0x100000001ull, ~0ull})
        CHECK(thor_batt_policy(level, batt) == (!batt ? THOR_BATT_OFF : level == 2 && batt == 1 ? THOR_BATT_READ : level == 2 && batt == 2 ? THOR_BATT_PUBLISH : THOR_BATT_REFUSED));
#endif
    CHECK(thor_adsp_at(0, 300) == 120 && thor_adsp_at(1, 0) == 120 && thor_adsp_at(1, 1) == 1 && thor_adsp_at(1, 300) == 300);
    CHECK(thor_adsp_at(1, 540) == 540 && thor_adsp_at(1, 541) == 120 && thor_adsp_at(1, 0x100000001ull) == 120);
}

struct Run {uint64_t base, end;};
static Run gRuns[80];
static unsigned gRunCount;
static int run(unsigned i, uint64_t *base, uint64_t *end) {
    if (i >= gRunCount) return 0;
    *base = gRuns[i].base; *end = gRuns[i].end;
    return 1;
}
static uint32_t mem(uint64_t win, uint64_t size, uint64_t dsp = THOR_ADSP_SIZE) {uint32_t n = 0; const uint32_t bad = thor_adsp_mem_check(win, size, dsp, run, &n); CHECK(n == gRunCount || n == 64); return bad;}
static void test_mem() {
    CHECK(THOR_ADSP_BASE + THOR_ADSP_SIZE == 0xa2a80000ull && THOR_ADSP_DTB_BASE + THOR_ADSP_DTB_SIZE == THOR_ADSP_BASE);
    CHECK(THOR_ADSP_BASE + 0x4680000ull == 0xa3080000ull && THOR_ADSP_BASE + 0x59b4000ull == 0xa43b4000ull);
    // Thor: window from 0x8c0004000, the loader's runs on both sides of the kept range 0x9bb00000..0xa2a80000 (MEMMAP.TXT rows 5 and 7).
    const uint64_t win = 0x8c0004000ull, size = 0x272000000ull;
    gRunCount = 2; gRuns[0] = {0x9b300000, 0x9bb00000}; gRuns[1] = {0xa2a80000, 0xa7000000};
    CHECK(mem(win, size) == 0);
    CHECK(mem(win, size, 0x4680000) == THOR_ADSP_MEM_RUN_DSP && mem(win, size, 0x59b4000) == THOR_ADSP_MEM_RUN_DSP);   // sheng, S9U sizes
    CHECK(mem(win, 0) == THOR_ADSP_MEM_NO_WIN);
    // Every page edge around both regions, against a page-set model.
    const uint64_t edge[] = {0x9e97f000, 0x9e980000, 0x9e981000, 0x9e9ff000, 0x9ea00000, 0x9ea01000, 0xa2a7f000, 0xa2a80000, 0xa2a81000};
    for (uint64_t a : edge) for (uint64_t b : edge) {
        bool dtb = false, dsp = false;
        for (uint64_t p = a; p < b; p += 0x1000) {dtb |= p >= 0x9e980000 && p < 0x9ea00000; dsp |= p >= 0x9ea00000 && p < 0xa2a80000;}
        gRunCount = 2; gRuns[0] = {0x90000000, 0x90001000}; gRuns[1] = {a, b};
        CHECK(mem(win, size) == ((dtb ? 4u : 0u) | (dsp ? 8u : 0u)));
        gRunCount = 0;
        if (b > a) CHECK(mem(a, b - a) == ((dtb ? 1u : 0u) | (dsp ? 2u : 0u)));
    }
    uint32_t n = 9;
    CHECK(thor_adsp_mem_check(win, size, THOR_ADSP_SIZE, nullptr, &n) == THOR_ADSP_MEM_NO_TABLE && n == 0);
    gRunCount = 80; for (Run &r : gRuns) r = {0x1000, 0x2000};
    CHECK(mem(win, size) == THOR_ADSP_MEM_NO_TABLE);
}

// ---- SMEM images ----
static uint8_t *gRam;
static void w32(uint32_t at, uint32_t v) {memcpy(gRam + at, &v, 4);}
static const uint32_t kPart = 0x10000, kPartSize = 0x8000, kGlobal = 0x4000, kToc = THOR_ADSP_SMEM_BYTES - 0x1000;
static uint32_t gFree;
static void partition(unsigned index, uint32_t at, uint32_t size, uint32_t hosts) {
    const uint32_t e = kToc + 32 + 48 * index;
    w32(e, at); w32(e + 4, size); w32(e + 12, hosts); w32(e + 16, 0);
    w32(at, 0x54525024); w32(at + 4, hosts); w32(at + 8, size); w32(at + 12, 32); w32(at + 16, size);
}
static void smem_fresh(bool ours = true) {
    mprotect(gRam, THOR_ADSP_SMEM_BYTES, PROT_READ | PROT_WRITE);
    memset(gRam, 0, THOR_ADSP_SMEM_BYTES);
    w32(kToc, 0x434f5424); w32(kToc + 4, 1); w32(kToc + 8, 2);
    partition(0, kGlobal, 0x4000, 0xfffefffe);
    partition(1, kPart, kPartSize, ours ? 0x00020000 : 0x00050000);
    gFree = 32;
}
static uint32_t smem_item(uint16_t id, uint32_t size) {
    const uint32_t e = kPart + gFree;
    w32(e, 0xa5a5u | (uint32_t)id << 16); w32(e + 4, size); w32(e + 8, 0);
    gFree += 16 + size;
    w32(kPart + 12, gFree);
    return e + 16;
}
static void smp2p(uint32_t at, uint32_t value, const char *name = "slave-kernel") {
    w32(at, QCOM_SMP2P_MAGIC); w32(at + 4, 1); w32(at + 8, 2); w32(at + 12, 16 | 1u << 16);
    char text[16] = {}; memcpy(text, name, strlen(name));
    memcpy(gRam + at + 20, text, 16); w32(at + 36, value);
}
static thor_adsp_view survey() {
    CHECK(!mprotect(gRam, THOR_ADSP_SMEM_BYTES, PROT_READ));   // a store would end the test with SIGSEGV
    const QcomSmem smem = {gRam, THOR_ADSP_SMEM_BYTES};
    thor_adsp_view v = {1, 1, 1, 1};
    thor_adsp_survey_smem(&smem, &v);
    mprotect(gRam, THOR_ADSP_SMEM_BYTES, PROT_READ | PROT_WRITE);
    return v;
}
static void test_smem() {
    gRam = static_cast<uint8_t *>(mmap(nullptr, THOR_ADSP_SMEM_BYTES, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0));
    CHECK(gRam != MAP_FAILED);
    smem_fresh();
    thor_adsp_view v = survey();
    CHECK(v.slave == 0xffffffffu && v.items == 0x300);   // never started
    const uint16_t ids[] = {443, 429, 478, 479, 480};
    for (unsigned mask = 0; mask < 32; ++mask) {
        smem_fresh();
        smem_item(500, 24);
        for (unsigned i = 0; i < 5; ++i) if (mask >> i & 1) {const uint32_t at = smem_item(ids[i], 344); if (!i) smp2p(at, 6);}
        v = survey();
        CHECK(v.items == (0x300 | mask) && v.slave == (mask & 1 ? 6u : 0xffffffffu));
    }
    for (uint32_t value : {0u, 1u, 2u, 7u, 0x80000000u}) {smem_fresh(); smp2p(smem_item(443, 344), value); CHECK(survey().slave == value);}
    // 443 there without a usable word is never "absent".
    smem_fresh(); smem_item(443, 344); CHECK(survey().slave == THOR_ADSP_NO_ENTRY);
    smem_fresh(); smp2p(smem_item(443, 344), 2, "other"); CHECK(survey().slave == THOR_ADSP_NO_ENTRY);
    smem_fresh(); smp2p(smem_item(443, 64), 2); CHECK(survey().slave == THOR_ADSP_NO_ENTRY);   // too short for the entries
    smem_fresh(false); v = survey(); CHECK(v.slave == THOR_ADSP_NO_ENTRY && v.items == 0x200);  // no partition of ours
    smem_fresh(); smem_item(478, 32); w32(kPart + 32, 0); v = survey(); CHECK(v.slave == THOR_ADSP_NO_ENTRY && v.items == 0x700);
    smem_fresh(); w32(kToc, 0); v = survey(); CHECK(v.slave == THOR_ADSP_NO_ENTRY && v.items == 0x400);
    // Random damage: the walk ends and stays inside the region.
    srand(62);
    for (unsigned n = 0; n < 20000; ++n) {
        smem_fresh(); smp2p(smem_item(443, 344), 2); smem_item(478, 32);
        for (unsigned k = 0; k < 3; ++k) {
            const uint32_t area = rand() % 3 ? kPart : kToc;
            w32(area + 4u * ((unsigned)rand() % 110u), rand() % 2 ? (uint32_t)rand() * 2u : (uint32_t)rand() % 0x9000u);
        }
        v = survey(); CHECK((v.items & ~0x71fu) == 0);
    }
    CHECK(thor_adsp_qmp_bits(0x4d41494c, 0xffff, 0xffff, 0xffff, 0xffff) == 0x1f00 && thor_adsp_qmp_bits(0, 0, 0, 0, 0) == 0);
    CHECK(thor_adsp_qmp_bits(1, 0xffff, 1, 1, 1) == 0x100 && thor_adsp_qmp_bits(1, 1, 0xffff, 1, 1) == 0x200);
    CHECK(thor_adsp_qmp_bits(1, 1, 1, 0xffff, 1) == 0x400 && thor_adsp_qmp_bits(1, 1, 1, 1, 0xffff) == 0x800);
    char s = 0;
    CHECK(thor_adsp_lid(1, 1, 1, 0, &s) == 1 && s == 'i' && thor_adsp_lid(1, 0, 1, 1, &s) == 0 && s == 'i');
    CHECK(thor_adsp_lid(0, 1, 1, 2, &s) == 0 && s == 'k' && thor_adsp_lid(0, 0, 1, 3, &s) == 1 && s == 'k');
    CHECK(thor_adsp_lid(0, 1, 1, ~0u, &s) == -1 && s == '-' && thor_adsp_lid(0, 1, 0, 1, &s) == -1 && s == '-');
}

// ---- the allow-list ----
static void put(uint8_t *m, unsigned word, uint32_t v) {for (unsigned i = 0; i < 4; ++i) m[4 * word + i] = (uint8_t)(v >> (8 * i));}
// Independent copy of section 2.3.
static bool wanted(uint32_t op, uint32_t property) {
    static const uint32_t battery[] = {0, 2, 3, 4, 7, 9, 10, 12, 14, 15, 16, 17}, usb[] = {0, 1, 3, 5, 6, 7};
    if (op == 0x30) for (uint32_t p : battery) if (p == property) return true;
    if (op == 0x32) for (uint32_t p : usb) if (p == property) return true;
    return false;
}
#ifdef THOR_ADSP_START
static const int kAudioPasses = 0;
#else
static const int kAudioPasses = 1;
#endif
// Every opcode 0x00..0xff and property 0..63 for every owner and type on the channel, and some that are not.
static void test_owners() {
    unsigned passed = 0, seen = 0;
    for (uint32_t owner : {32778u, 32779u, 32780u, 32776u, 32777u, 32781u, 0u, 10u, 0xffffffffu}) for (uint32_t type : {0u, 1u, 2u, 3u, 0x101u, 0x80000001u})
        for (uint32_t op = 0; op < 256; ++op) for (uint32_t p = 0; p < 64; ++p) {
            uint8_t m[24] = {};
            put(m, 0, owner); put(m, 1, type); put(m, 2, op); put(m, 4, p);
            const int ok = thor_adsp_send_ok("PMIC_RTR_ADSP_APPS", m, 24);
            CHECK(ok == (owner == 32778 && type == 1 && wanted(op, p)));
            passed += ok; ++seen;
        }
    CHECK(passed == 18);
    printf("allow-list: %u messages of 9 owners x 6 types x 256 opcodes x 64 properties, %u pass\n", seen, passed);
}
static void test_send() {
    const char *pmic = "PMIC_RTR_ADSP_APPS";
    uint8_t m[560] = {};
    put(m, 0, 32778); put(m, 1, 1);
    unsigned passed = 0;
    for (uint32_t op = 0; op < 0x400; ++op) for (uint32_t p = 0; p < 0x200; ++p) {
        put(m, 2, op); put(m, 4, p);
        const int ok = thor_adsp_send_ok(pmic, m, 24);
        CHECK(ok == (wanted(op, p) ? 1 : 0));
        passed += ok;
    }
    CHECK(passed == 18);
    // Every opcode and property bit above that range.
    for (unsigned b = 5; b < 32; ++b) {put(m, 2, 0x30); put(m, 4, 1u << b | 4u); CHECK(!thor_adsp_send_ok(pmic, m, 24));}
    for (unsigned b = 8; b < 32; ++b) {put(m, 2, 1u << b | 0x30); put(m, 4, 4); CHECK(!thor_adsp_send_ok(pmic, m, 24));}
    // Each allowed message with every single bit of every other field flipped, and every other length.
    for (uint32_t op : {0x30u, 0x32u}) for (uint32_t p = 0; p < 32; ++p) {
        if (!wanted(op, p)) continue;
        put(m, 2, op); put(m, 4, p);
        for (unsigned word : {0u, 1u, 3u, 5u}) for (unsigned b = 0; b < 32; ++b) {
            m[4 * word + b / 8] ^= (uint8_t)(1u << (b % 8)); CHECK(!thor_adsp_send_ok(pmic, m, 24)); m[4 * word + b / 8] ^= (uint8_t)(1u << (b % 8));
        }
        for (uint32_t n = 0; n <= sizeof m; ++n) CHECK(thor_adsp_send_ok(pmic, m, n) == (n == 24));
        for (uint32_t owner : {32779u, 32780u, 0u}) {put(m, 0, owner); CHECK(!thor_adsp_send_ok(pmic, m, 24));}
        put(m, 0, 32778);
    }
    // Channels: only the router link and the audio packets pass unfiltered.
    CHECK(thor_adsp_send_ok("IPCRTR", m, 5) && thor_adsp_send_ok("adsp_apps", m, 560) == kAudioPasses);
    for (const char *c : {"", "PMIC_RTR_ADSP_APP", "PMIC_RTR_ADSP_APPS2", "PMIC_LOGS_ADSP_APPS", "IPCRT", "IPCRTR2", "adsp_app", "adsp_apps1", "ipcrtr"})
        CHECK(!thor_adsp_send_ok(c, m, 24));
    // The sheng client's own messages: its notification request, its input-limit write and every opcode 0x50 read are refused.
    ShengBattmgr b;
    sheng_battmgr_init(&b);
    uint8_t out[SHENG_BATTMGR_ENABLE_BYTES] = {};
    CHECK(!thor_adsp_send_ok(pmic, out, sheng_battmgr_enable_request(out)));
    sheng_battmgr_refresh(&b, 1);
    unsigned board = 0, set = 0, get = 0, shifted = 0;
    for (unsigned guard = 0; guard < 200; ++guard) {
        const uint32_t n = sheng_battmgr_next(&b, out);
        if (!n) break;
        const uint32_t op = out[8], p = out[16];
        const int ok = thor_adsp_send_ok(pmic, out, n);
        if (op == 0x50) {++board; CHECK(!ok);}
        else if (op == 0x33) {++set; CHECK(!ok);}
        else {get += ok; shifted += !ok;}
        uint8_t answer[24] = {};
        memcpy(answer, out, 12); put(answer, 3, p); put(answer, 4, op == 0x32 && p == 7 ? 3 : 0);   // a CDP port: the 1.5 A write follows
        if (op == 0x33) put(answer, 5, 0);
        const int r = sheng_battmgr_receive(&b, answer, 24);
        if (r == BmCycleDone && set) break;
    }
    CHECK(board == 20 && set == 1 && get > 0 && shifted > 0);   // two cycles of ten 0x50 reads (T80: December adds smart_chg 0x70): the write is read back by a second cycle
    printf("allow-list: 1024 x 512 opcodes x properties, %u pass; sheng client: 0x50 x %u, 0x33 x %u refused, %u of its reads pass, %u refused\n",
           passed, board, set, get, shifted);
}

static void test_rows() {
    char row[400];
    uint32_t t[TA_WORDS];
    for (uint32_t &w : t) w = ~0u;
    t[TA_LID_SRC] = 'i'; t[TA_LID] = 0x80000000u; t[TA_STATE] = 0x80000000u;
    const int a = snprintf(row, sizeof row, THOR_ADSP_S_FMT, THOR_ADSP_S_ARGS(t));
    const int b = snprintf(row, sizeof row, THOR_ADSP_X_FMT, THOR_ADSP_X_ARGS(t));
    CHECK(a > 0 && a < 240 && b > 0 && b < 240);
    int32_t n[16], f[3] = {INT32_MIN, INT32_MIN, INT32_MIN};
    for (int32_t &w : n) w = INT32_MIN;
    char text[97]; memset(text, 'w', 96); text[96] = 0;
    t[TA_GO] = t[TA_HVOTE] = 0x80000000u;
    const int c = snprintf(row, sizeof row, THOR_ADSP_A_FMT, THOR_ADSP_A_ARGS(t, n, f)), g = snprintf(row, sizeof row, THOR_ADSP_G_FMT, THOR_ADSP_G_ARGS(n, n));
    const int e = snprintf(row, sizeof row, THOR_ADSP_T_FMT, text, text);
    CHECK(c > 0 && g > 0 && g < 240 && e > 0 && e < 240);
    printf("rows: S %d, X %d, A %d (impossible values; cut at 239), G %d, T %d characters at the widest\n", a, b, c, g, e);
    memset(t, 0, sizeof t);
    t[TA_LEVEL] = 1; t[TA_STATE] = 2; t[TA_UP] = 120; t[TA_RUNS] = 9; t[TA_SLAVE] = ~0u; t[TA_ITEMS] = 0x300; t[TA_QMP] = 0x1f00; t[TA_RSC] = 0x30010; t[TA_LID_SRC] = 'i';
    snprintf(row, sizeof row, THOR_ADSP_S_FMT, THOR_ADSP_S_ARGS(t));
    CHECK(!strcmp(row, "[thor adsp] v1 lvl=1 st=2 up=120 mem=0/9 slave=ffffffff items=300 qmp=1f00 rsc=30010 lid17=0/i"));
    t[TA_ARGS] = THOR_ADSP_R_LEVEL;
    snprintf(row, sizeof row, THOR_ADSP_X_FMT, THOR_ADSP_X_ARGS(t));
    CHECK(!strcmp(row, "[thor adsp] x why=start-not-approved args=1 send=0 op=0 start=0"));
    CHECK(!strcmp(thor_adsp_why(2), "no-start-on-thor") && !strcmp(thor_adsp_why(4), "no-start-on-thor") && !strcmp(thor_adsp_why(8), "no-battery-client") &&
          !strcmp(thor_adsp_why(0), "-"));
}
int main() {
    test_policy(); test_mem(); test_smem(); test_owners(); test_send(); test_rows();
    printf("%s: %u checks, %u failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
