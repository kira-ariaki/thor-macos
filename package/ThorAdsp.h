// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor and the audio DSP (T62, thor-battery-adsp-design.md sections 2.1, 2.3 and 5 stage 0). Pure: no kernel headers, no device access
// of its own. Host-tested by ThorAdspTests.cpp. C and C++.
//  1. Boot argument policy: thor-adsp=1 is the read-only survey, every other non-zero value is refused. Starting the DSP is not approved.
//  2. The carve-outs: Thor's devicetree gives adspslpi 0x9ea00000 + 0x4080000 (thor-live.dts:953-957). The sheng size 0x4680000 and the S9U
//     size 0x59b4000 reach past 0xa2a80000 into memory the kernel adopts.
//  3. The survey: SMEM items the DSP and we share, its slave-kernel word, the AOSS mailbox's link words, the RSC id. Loads only.
//  4. The send allow-list of sheng_adsp_send: on the battery manager's channel only property reads pass.
//  5. The [thor adsp] rows (BootLog.c).
#ifndef THOR_ADSP_H
#define THOR_ADSP_H
#include <stdint.h>
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#ifdef THOR_ADSP_START
#include "ThorAudGpr.h"
#endif

// ---- 1. arguments ----
#define THOR_ADSP_AT_S 120u        // thor-adsp-at default
#define THOR_ADSP_AT_MAX_S 540u    // the loader watchdog resets at about 600 s
enum {THOR_ADSP_OFF = 0, THOR_ADSP_SURVEY = 1, THOR_ADSP_REFUSED = 2};
// level is the whole 64-bit argument, so that 4294967297 is not taken for 1.
static inline int thor_adsp_policy(uint64_t level) {return !level ? THOR_ADSP_OFF : level == 1u ? THOR_ADSP_SURVEY : THOR_ADSP_REFUSED;}
// THOR_ADSP_START (batt153): only a build that defines it takes thor-adsp=2 (start the DSP), thor-batt=1 (read the battery through it)
// and thor-batt=2 (the same, and tell macOS).
// The default build does not define it: 2 stays refused and thor-batt= is not read.
#ifdef THOR_ADSP_START
#if THOR_ADSP_START + 0 != 1
#error "THOR_ADSP_START must be 1 or not defined"
#endif
enum {THOR_ADSP_DSP = 3};
static inline int thor_adsp_policy_start(uint64_t level) {return level == 2u ? THOR_ADSP_DSP : thor_adsp_policy(level);}
enum {THOR_BATT_OFF = 0, THOR_BATT_READ = 1, THOR_BATT_PUBLISH = 2, THOR_BATT_REFUSED = 3};
// batt is the whole 64-bit thor-batt; 1 and 2 count only next to thor-adsp=2.
static inline int thor_batt_policy(uint64_t level, uint64_t batt) {
    if (!batt) return THOR_BATT_OFF;
    if (batt > 2u || thor_adsp_policy_start(level) != THOR_ADSP_DSP) return THOR_BATT_REFUSED;
    return batt == 2u ? THOR_BATT_PUBLISH : THOR_BATT_READ;
}
#endif
static inline uint32_t thor_adsp_at(int present, uint64_t at) {return present && at && at <= THOR_ADSP_AT_MAX_S ? (uint32_t)at : THOR_ADSP_AT_S;}

// ---- 2. the carve-outs against the kernel's memory ----
#define THOR_ADSP_DTB_BASE 0x9e980000ull
#define THOR_ADSP_DTB_SIZE 0x80000ull
#define THOR_ADSP_BASE 0x9ea00000ull
#define THOR_ADSP_SIZE 0x4080000ull
#define THOR_ADSP_MAX_RUNS 64u
enum {
    THOR_ADSP_MEM_WIN_DTB = 1, THOR_ADSP_MEM_WIN_DSP = 2, THOR_ADSP_MEM_RUN_DTB = 4, THOR_ADSP_MEM_RUN_DSP = 8, THOR_ADSP_MEM_NO_WIN = 16,
    THOR_ADSP_MEM_NO_TABLE = 32,   // arm_vm_outside_range missing or longer than THOR_ADSP_MAX_RUNS: not every run was compared
};
typedef int (*ThorAdspRun)(unsigned index, uint64_t *base, uint64_t *end);   // arm_vm_outside_range: 0 past the last run
static inline int thor_adsp_overlap(uint64_t a, uint64_t asize, uint64_t b, uint64_t bsize) {return a < b + bsize && b < a + asize;}
// The bits of S9uAdsp.h s9u_adsp_mem_check, for a DSP region of dsp_size bytes at THOR_ADSP_BASE. 0: nothing of the kernel's overlaps.
static inline uint32_t thor_adsp_mem_check(uint64_t win, uint64_t win_size, uint64_t dsp_size, ThorAdspRun run, uint32_t *runs) {
    uint32_t bad = 0, i = 0;
    uint64_t base = 0, end = 0;
    if (!win_size) bad |= THOR_ADSP_MEM_NO_WIN;
    if (thor_adsp_overlap(win, win_size, THOR_ADSP_DTB_BASE, THOR_ADSP_DTB_SIZE)) bad |= THOR_ADSP_MEM_WIN_DTB;
    if (thor_adsp_overlap(win, win_size, THOR_ADSP_BASE, dsp_size)) bad |= THOR_ADSP_MEM_WIN_DSP;
    for (; run && i < THOR_ADSP_MAX_RUNS && run(i, &base, &end); ++i) {
        if (end <= base) continue;
        if (thor_adsp_overlap(base, end - base, THOR_ADSP_DTB_BASE, THOR_ADSP_DTB_SIZE)) bad |= THOR_ADSP_MEM_RUN_DTB;
        if (thor_adsp_overlap(base, end - base, THOR_ADSP_BASE, dsp_size)) bad |= THOR_ADSP_MEM_RUN_DSP;
    }
    if (!run || i == THOR_ADSP_MAX_RUNS) bad |= THOR_ADSP_MEM_NO_TABLE;
    *runs = i;
    return bad;
}

// ---- 3. the survey ----
// The three windows ThorAdsp.cpp maps, all read-only.
#define THOR_ADSP_SMEM_PHYS 0x81d00000ull   // thor-live.dts:984-986
#define THOR_ADSP_SMEM_BYTES 0x200000u
#define THOR_ADSP_AOSS_PHYS 0xc300000ull    // thor-live.dts:4024-4026
#define THOR_ADSP_AOSS_BYTES 0x400u
#define THOR_ADSP_RSC_PHYS 0x17a20000ull    // apps RSC DRV 2, thor-live.dts:5812-5815
#define THOR_ADSP_RSC_BYTES 0x1000u
#define THOR_ADSP_PID 2u
#define THOR_ADSP_ITEM_IN 443u              // the DSP's SMP2P item (thor-live.dts:1015)
#define THOR_ADSP_QMP_MAGIC 0x4d41494cu
#define THOR_ADSP_NO_ITEM 0xffffffffu       // slave: item 443 is not there
#define THOR_ADSP_NO_ENTRY 0xfffffffeu      // slave: 443 has no usable slave-kernel entry, or our partition is missing or did not parse
enum {THOR_ADSP_I_PART = 1 << 8, THOR_ADSP_I_GLOBAL = 1 << 9, THOR_ADSP_I_BROKEN = 1 << 10};
struct thor_adsp_view {uint32_t slave, items, qmp, rsc;};
// items: bit 0 443, 1 429, 2 478, 3 479, 4 480, 8 our partition, 9 the global one, 10 a partition or list that did not parse.
static inline void thor_adsp_survey_smem(const QcomSmem *smem, struct thor_adsp_view *v) {
    static const uint16_t ids[5] = {THOR_ADSP_ITEM_IN, 429, 478, 479, 480};
    QcomSmemPartition part, global;
    uint32_t items = 0, in = 0;
    int rc = qcom_smem_partition(smem, QCOM_SMEM_HOST_APPS, THOR_ADSP_PID, &part);
    if (!rc) {
        items |= THOR_ADSP_I_PART;
        for (unsigned i = 0; i < 5; ++i) {
            uint32_t at = 0, bytes = 0;
            rc = qcom_smem_find(smem, &part, ids[i], &at, &bytes);
            if (rc && rc != QcomSmemMissing) items |= THOR_ADSP_I_BROKEN;
            // Every SMP2P word is read at a 4-byte aligned address inside the item.
            if (rc) continue;
            items |= 1u << i;
            if (!i && !(at & 3u) && bytes >= QCOM_SMP2P_ITEM_BYTES) in = at;
        }
    } else if (rc != QcomSmemNoPartition) items |= THOR_ADSP_I_BROKEN;
    if (!qcom_smem_partition(smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) items |= THOR_ADSP_I_GLOBAL;
    v->items = items;
    // "443 is absent" is said only when our partition was walked to its end without it.
    v->slave = (items & (THOR_ADSP_I_PART | THOR_ADSP_I_BROKEN | 1u)) == THOR_ADSP_I_PART ? THOR_ADSP_NO_ITEM : THOR_ADSP_NO_ENTRY;
    if (in) {
        QcomSmp2p view = {0, 0, 0, 0, 0, 0, 0, {0}, 0};
        view.in = (volatile uint32_t *)(smem->base + in);
        view.remote_pid = THOR_ADSP_PID;
        const int index = qcom_smp2p_check_in(view.in, 0, THOR_ADSP_PID) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (index >= 0) v->slave = qcom_smp2p_in_value(&view, index);
    }
}
// qmp, as [adsp] prints it: bit 12 the descriptor's magic; bits 8..11 the words 0xc, 0x24, 0x14, 0x2c read 0xffff (up).
static inline uint32_t thor_adsp_qmp_bits(uint32_t magic, uint32_t wc, uint32_t w24, uint32_t w14, uint32_t w2c) {
    return (magic == THOR_ADSP_QMP_MAGIC ? 1u << 12 : 0u) | (wc == 0xffffu ? 1u << 8 : 0u) | (w24 == 0xffffu ? 1u << 9 : 0u) |
           (w14 == 0xffffu ? 1u << 10 : 0u) | (w2c == 0xffffu ? 1u << 11 : 0u);
}
// TLMM 17 (the hall lid) from what other board code already read: thor-input's debounced level (live, 'i'), else thor-keys' IO word of its
// 30 s snapshot (bit 0, 'k'), else -1 ('-').
static inline int thor_adsp_lid(int input_polling, uint32_t input_level, int keys_taken, uint32_t keys_io, char *source) {
    if (input_polling) {*source = 'i'; return (int)(input_level & 1u);}
    if (keys_taken && keys_io != 0xffffffffu) {*source = 'k'; return (int)(keys_io & 1u);}
    *source = '-';
    return -1;
}

// ---- 4. the send allow-list ----
#define THOR_ADSP_PMIC_CHANNEL "PMIC_RTR_ADSP_APPS"
#define THOR_ADSP_SEND_REFUSED (-3)
#define THOR_ADSP_BM_BYTES 24u
#define THOR_ADSP_BM_OWNER 32778u          // PMIC_GLINK_OWNER_BATTMGR; 32779 (UCSI) and 32780 (altmode) never pass
#define THOR_ADSP_BM_BATTERY_GET 0x30u
#define THOR_ADSP_BM_USB_GET 0x32u
#define THOR_ADSP_BM_BATTERY_PROPS 0x3d69du // 0 2 3 4 7 9 10 12 14 15 16 17 (linux qcom_battmgr.c:49-67)
#define THOR_ADSP_BM_USB_PROPS 0xebu        // 0 1 3 5 6 7 (:79-86)
static inline uint32_t thor_adsp_le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static inline int thor_adsp_same(const char *a, const char *b) {
    for (; *a && *a == *b; ++a, ++b) {}
    return *a == *b;
}
// One battmgr message: exactly {owner, type 1, GET opcode, battery 0, property, value 0}.
static inline int thor_adsp_bm_ok(const uint8_t *m, uint32_t length) {
    if (length != THOR_ADSP_BM_BYTES || thor_adsp_le32(m) != THOR_ADSP_BM_OWNER || thor_adsp_le32(m + 4) != 1u) return 0;
    if (thor_adsp_le32(m + 12) != 0u || thor_adsp_le32(m + 20) != 0u) return 0;
    const uint32_t opcode = thor_adsp_le32(m + 8), property = thor_adsp_le32(m + 16);
    const uint32_t props = opcode == THOR_ADSP_BM_BATTERY_GET ? THOR_ADSP_BM_BATTERY_PROPS : opcode == THOR_ADSP_BM_USB_GET ? THOR_ADSP_BM_USB_PROPS : 0u;
    return property < 32u && ((props >> property) & 1u);
}
// The router link and the audio packets pass unchanged; the battery manager's channel is filtered; no other channel sends.
static inline int thor_adsp_send_ok(const char *channel, const uint8_t *message, uint32_t length) {
    if (thor_adsp_same(channel, THOR_ADSP_PMIC_CHANNEL)) return thor_adsp_bm_ok(message, length);
#ifdef THOR_ADSP_START
    if (thor_adsp_same(channel, "adsp_apps")) return thor_aud_kind(message, length) >= 0;   // only what ThorAudGpr.h builds
    return thor_adsp_same(channel, "IPCRTR");
#else
    return thor_adsp_same(channel, "IPCRTR") || thor_adsp_same(channel, "adsp_apps");
#endif
}

// ---- 5. record and rows ----
enum {
    TA_LEVEL,       // thor-adsp (values above 32 bits: 0xffffffff)
    TA_STATE,       // 0 off; 1 waiting for thor-adsp-at; 2 survey done; -1 a window did not map; -7 no thread; -20 level refused
    TA_UP,          // uptime of the survey, s
    TA_MEM, TA_RUNS, TA_SLAVE, TA_ITEMS, TA_QMP, TA_RSC, TA_LID, TA_LID_SRC,
    TA_ARGS,        // THOR_ADSP_R_*: arguments refused or ignored
    TA_SENDS,       // messages sheng_adsp_send refused, TA_SEND_OP the last one's opcode
    TA_SEND_OP,
    TA_SCMS,        // secure calls or start steps refused (0: nothing tried)
    // thor-adsp=2 (start build), all 0 otherwise:
    TA_GO,          // 1 checks passed so far, 2 the DSP was released; negative: refused by the survey (THOR_ADSP_E_*)
    TA_FATAL,       // uptime s of the DSP's fatal bit
    TA_HAND,        // uptime s of its handover bit
    TA_HVOTE,       // result of taking the rail votes back
    TA_SHUT,        // requests to stop the DSP; counted, never done
    TA_WORDS
};
enum {THOR_ADSP_R_LEVEL = 1, THOR_ADSP_R_ADSP = 2, THOR_ADSP_R_S9ADSP = 4, THOR_ADSP_R_BATTERY = 8, THOR_ADSP_R_BATT = 16};   // 16: thor-batt= (start build only)
enum {THOR_ADSP_KIND_ARG, THOR_ADSP_KIND_SEND, THOR_ADSP_KIND_START};   // thor_adsp_refuse
#define THOR_ADSP_S_FMT "[thor adsp] v1 lvl=%u st=%d up=%u mem=%x/%u slave=%x items=%x qmp=%x rsc=%x lid17=%d/%c"
#define THOR_ADSP_S_ARGS(t) (t)[TA_LEVEL], (int)(t)[TA_STATE], (t)[TA_UP], (t)[TA_MEM], (t)[TA_RUNS], (t)[TA_SLAVE], (t)[TA_ITEMS], (t)[TA_QMP], \
    (t)[TA_RSC], (int)(t)[TA_LID], (t)[TA_LID_SRC] ? (char)(t)[TA_LID_SRC] : '-'
// thor-adsp=2 only (TA_GO not 0). a: native_adsp_stats / native_s9u_adsp_fw, g: GLINK and the router link, t: the DSP's text and services.
#define THOR_ADSP_A_FMT "[thor adsp] a go=%d st=%d err=%d fw=%d/%d/%d kb=%d sl=%x scm=%d/%x rdy=%d votes=%x hv=%d hand=%u irq=%d fatal=%u shut=%u"
#define THOR_ADSP_A_ARGS(t, a, f) (int)(t)[TA_GO], (a)[0], (a)[1], (f)[0], (f)[1], (f)[2], (a)[7], (unsigned)(a)[3], (a)[13], (unsigned)(a)[14], (a)[8], \
    (unsigned)(a)[15], (int)(t)[TA_HVOTE], (t)[TA_HAND], (a)[2], (t)[TA_FATAL], (t)[TA_SHUT]
#define THOR_ADSP_G_FMT "[thor adsp] g ch=%x unk=%d rx=%d tx=%d qr=%d loc=%d/%d svcs=%d ups=%d/%d bad=%d ref=%d"
#define THOR_ADSP_G_ARGS(a, q) (unsigned)(a)[11], (a)[12], (a)[9], (a)[10], (q)[0], (q)[6], (q)[7], (q)[9], (q)[10], (q)[11], (q)[3], (q)[5]
#define THOR_ADSP_T_FMT "[thor adsp] t text=%.95s | svcs=%.95s"
// Printed only when something was refused or ignored.
#define THOR_ADSP_X_FMT "[thor adsp] x why=%s args=%x send=%u op=%x start=%u"
#define THOR_ADSP_X_ARGS(t) thor_adsp_why((t)[TA_ARGS]), (t)[TA_ARGS], (t)[TA_SENDS], (t)[TA_SEND_OP], (t)[TA_SCMS]
#ifndef THOR_ADSP_STR
#define THOR_ADSP_STR(lit) lit   // BootLog.c: BL_FMT, out of the __TEXT budget
#endif
static inline const char *thor_adsp_why(uint32_t args) {
    if (args & THOR_ADSP_R_LEVEL) return THOR_ADSP_STR("start-not-approved");
    if (args & (THOR_ADSP_R_ADSP | THOR_ADSP_R_S9ADSP)) return THOR_ADSP_STR("no-start-on-thor");
    if (args & THOR_ADSP_R_BATT) return THOR_ADSP_STR("thor-batt-refused");
    return args & THOR_ADSP_R_BATTERY ? THOR_ADSP_STR("no-battery-client") : THOR_ADSP_STR("-");
}
#endif
