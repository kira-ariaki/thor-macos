// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor: the rules of the DSP start (thor-adsp=2, only in a build with THOR_ADSP_START; thor-battery-adsp-design.md section 5, stage 1).
// Pure: no kernel headers, no device access of its own. The steps are in ThorAdspRun.inc. Host tests: ThorAdspStartTests.cpp. C++ only.
#ifndef THOR_ADSP_START_H
#define THOR_ADSP_START_H
#ifdef THOR_ADSP_START
#include "QcomMdt.h"
#include "QcomScm.h"
#include "ThorAdsp.h"

// Reasons of a refusal: native_adsp_stats[1] is minus this, TA_GO minus this when the survey already said no.
#define THOR_ADSP_SEND_MS 1000u   // a battery request still queued after this is dropped; with the 250 ms look that is before its client gives up (2 s)
enum {
    THOR_ADSP_E_SURVEY = 111,   // the survey did not finish, or the mailbox has no descriptor
    THOR_ADSP_E_MEM = 112,      // a carve-out overlaps the kernel's memory, or that could not be decided
    THOR_ADSP_E_SMEM = 113,     // our partition is missing or did not parse
    THOR_ADSP_E_RUNNING = 114,  // item 443 or 480 (made by the DSP) exists: it runs or ran in this boot
    THOR_ADSP_E_ITEM = 115,     // an item a boot stage left (429, 478, 479) has a size we cannot use
    THOR_ADSP_E_DSP_IMAGE = 116, THOR_ADSP_E_DTB_IMAGE = 117,   // address, span or a segment outside the carve-out
    THOR_ADSP_E_DSP_FW = 118, THOR_ADSP_E_DTB_FW = 119,         // not the firmware Armada starts on this device
    THOR_ADSP_E_CLIENT = 120,   // the router link or its lock could not be made
    THOR_ADSP_E_VOTE = 121,     // the TCS was busy, or the power controller did not acknowledge the rail vote
};
static inline int thor_adsp_survey_verdict(int state, uint32_t mem, uint32_t slave, uint32_t items, uint32_t qmp) {
    if (state != 2 || !(qmp & 1u << 12)) return THOR_ADSP_E_SURVEY;
    if (mem) return THOR_ADSP_E_MEM;
    if (items & (1u | 1u << 4)) return THOR_ADSP_E_RUNNING;
    if (!(items & THOR_ADSP_I_PART) || (items & THOR_ADSP_I_BROKEN)) return THOR_ADSP_E_SMEM;
    return slave == THOR_ADSP_NO_ITEM ? 0 : THOR_ADSP_E_RUNNING;
}
// The same question on the shared memory as it is now, plus the sizes of items that are there already (T62: 478 and 479 are).
#define THOR_ADSP_FIFO_MIN 0x400u
#define THOR_ADSP_FIFO_MAX 0x10000u
static inline int thor_adsp_smem_verdict(const QcomSmem *smem, uint32_t *fifo) {
    static const struct {uint16_t id; uint8_t refuse; uint32_t least, most;} want[] = {
        {THOR_ADSP_ITEM_IN, 1, 0, 0}, {480, 1, 0, 0}, {429, 0, QCOM_SMP2P_ITEM_BYTES, 0x1000}, {478, 0, 32, 0x1000}, {479, 0, THOR_ADSP_FIFO_MIN, THOR_ADSP_FIFO_MAX}};
    QcomSmemPartition part;
    *fifo = 0;
    if (qcom_smem_partition(smem, QCOM_SMEM_HOST_APPS, THOR_ADSP_PID, &part)) return THOR_ADSP_E_SMEM;
    for (const auto &w : want) {
        uint32_t at = 0, bytes = 0;
        const int rc = qcom_smem_find(smem, &part, w.id, &at, &bytes);
        if (rc == QcomSmemMissing) continue;
        if (rc) return THOR_ADSP_E_SMEM;
        if (w.refuse) return THOR_ADSP_E_RUNNING;
        if ((at & 7u) || (bytes & 3u) || bytes < w.least || bytes > w.most || at > smem->size || bytes > smem->size - at) return THOR_ADSP_E_ITEM;
        if (w.id == 479) {*fifo = bytes; if (bytes & 7u) return THOR_ADSP_E_ITEM;}
    }
    return 0;
}
// Every loadable segment inside the carve-out, the DSP image exactly filling its own.
static inline int thor_adsp_segments_fit(const QcomMdtImage *m, uint64_t base, uint64_t size) {
    unsigned loads = 0;
    for (unsigned i = 0; i < m->count; ++i) {
        uint64_t at = 0;
        if (!m->segment[i].load) continue;
        if (qcom_mdt_place(m, i, base, size, &at)) return 0;
        ++loads;
    }
    return loads != 0;
}
static inline int thor_adsp_image_verdict(const QcomMdtImage *dtb, const QcomMdtImage *dsp) {
    if (!dsp->relocatable || dsp->min_address != THOR_ADSP_BASE || qcom_mdt_span(dsp) != THOR_ADSP_SIZE ||
        !thor_adsp_segments_fit(dsp, THOR_ADSP_BASE, THOR_ADSP_SIZE)) return THOR_ADSP_E_DSP_IMAGE;
    if ((dtb->min_address & 0xfffu) || qcom_mdt_span(dtb) > THOR_ADSP_DTB_SIZE || !thor_adsp_segments_fit(dtb, THOR_ADSP_DTB_BASE, THOR_ADSP_DTB_SIZE))
        return THOR_ADSP_E_DTB_IMAGE;
    return 0;
}
// SHA-256 of the firmware this device runs under Armada (design section 6; the whole-file values were read back on the device 2026-12-24).
// [image][0] the headers followed by the hash segment, which is what the secure world authenticates; [image][1] the whole .mbn.
enum {THOR_ADSP_FW_DSP = 0, THOR_ADSP_FW_DTB = 1};
static const uint8_t kThorAdspFw[2][2][32] = {
    {{0x5c, 0x6c, 0x62, 0x22, 0xf9, 0x01, 0x01, 0xe7, 0x2e, 0xcd, 0x29, 0x10, 0x0b, 0x3a, 0xc9, 0xdc, 0x17, 0x6e, 0xdc, 0x87, 0xc6, 0x90, 0x73, 0x18, 0xac, 0x0c, 0x5b, 0x51, 0x71, 0x00, 0xcc, 0x72},
     {0xe7, 0x71, 0xab, 0x96, 0x73, 0x10, 0xbc, 0x21, 0x01, 0x47, 0xd5, 0xd0, 0xf9, 0xe4, 0x55, 0x80, 0x2c, 0x35, 0x56, 0x45, 0x84, 0xd1, 0xed, 0x26, 0xe6, 0x4a, 0x2e, 0xb4, 0xe9, 0xc2, 0x47, 0x0c}},
    {{0xcc, 0x85, 0x31, 0x52, 0xa4, 0xff, 0xef, 0xa4, 0x61, 0xb7, 0x98, 0x1b, 0x5d, 0x05, 0x82, 0x53, 0xe3, 0x07, 0xad, 0x17, 0x46, 0x6f, 0x20, 0xe2, 0xeb, 0x7f, 0xa8, 0x9b, 0x05, 0xb5, 0xfb, 0x0d},
     {0x66, 0x0f, 0xd8, 0xf2, 0x05, 0x1b, 0xd2, 0xdd, 0x86, 0x94, 0xd1, 0xb3, 0x6b, 0x70, 0xbc, 0x33, 0x9f, 0xaf, 0x6d, 0x86, 0xb0, 0xf8, 0x04, 0x62, 0x39, 0x5e, 0x8d, 0x22, 0x9f, 0x37, 0x64, 0x77}},
};
static inline int thor_adsp_fw_ok(unsigned image, unsigned whole, const uint8_t digest[32]) {
    uint8_t differ = 0;
    if (image > 1u || whole > 1u) return 0;
    for (unsigned i = 0; i < 32; ++i) differ |= (uint8_t)(digest[i] ^ kThorAdspFw[image][whole][i]);
    return !differ;
}
// The only secure calls: init_image, mem_setup and auth_and_reset, for the DSP (1) and its devicetree (36), at Thor's addresses. Stopping
// an image is not among them.
#define THOR_ADSP_PAS_DSP 1u
#define THOR_ADSP_PAS_DTB 36u
static inline int thor_adsp_scm_ok(uint32_t command, uint32_t arginfo, uint64_t pas, uint64_t b, uint64_t c) {
    if (pas != THOR_ADSP_PAS_DSP && pas != THOR_ADSP_PAS_DTB) return 0;
    const int dsp = pas == THOR_ADSP_PAS_DSP;
    if (command == QCOM_SCM_PAS_INIT_IMAGE) return arginfo == qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0) && b && !c;
    if (command == QCOM_SCM_PAS_MEM_SETUP)
        return arginfo == qcom_scm_args(3, 0, 0, 0) && (dsp ? b == THOR_ADSP_BASE && c == THOR_ADSP_SIZE : b == THOR_ADSP_DTB_BASE && c && c <= THOR_ADSP_DTB_SIZE);
    return command == QCOM_SCM_PAS_AUTH_AND_RESET && arginfo == qcom_scm_args(1, 0, 0, 0) && !b && !c;
}
#endif
#endif
