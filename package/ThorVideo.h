/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor: what has to match before VideoProbe.cpp may touch the VPU, and its two RPMh requests. No register access of its own: everything goes
 * through callbacks, host tested (package/tests/thor_video_host.cpp). The request path follows S9uVideoHw.c.
 *
 * Boot argument tvid: absent or 0 nothing; 1 reads only; 2 the SMMU domain, the queues and the interrupt; 3 the rails, the clocks and the one
 * start of the VPU firmware; 4 VideoToolbox, published only after that start passed.
 * The firmware (PAS 9) is started at most once in a boot and never unloaded through the PAS: a failure or a crash keeps the VPU off until the
 * next boot. */
#ifndef THOR_VIDEO_H
#define THOR_VIDEO_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* thor-live.dts video-region@9bb00000 */
constexpr uint64_t kThorVideoMem = 0x9bb00000ull, kThorVideoMemSize = 0x700000ull;
/* thor-live.dts video-codec@aa00000, opp-240000000: core 240 MHz = MVS0 720 MHz / 3, MXC 128, MMCX 64. MXC is asked for at 256, the level of its
 * 533 MHz point, so a boot vote up to that is not lowered. MMCX is not requested: the lit display needs the same 64 (opp-200000000) and a request
 * from this RSC would replace the one that holds it. */
constexpr uint32_t kThorVideoMvs0Hz = 720000000u, kThorVideoMvs0Div = 3u, kThorVideoMxcLevel = 256u;
constexpr uint32_t kThorVideoMm1 = 1u << 30 | 1u << 29 | 1u;   /* BCM command: commit, valid, vote y = 1 */
constexpr uint32_t kThorVideoTcs = 2u, kThorVideoTcsBase = 0xd00u, kThorVideoVoteUs = 20000u;
/* Device addresses for the VPU: above the firmware's own range (0..0x25800000) and clear of the display bank's 0x10000000..0x50000000 and
 * 0x80000000..0xffffffff, whose entries are global (ShengUfs dpuEnable). The Wi-Fi window starts at 0x10000000. */
constexpr uint32_t kThorVideoIova = 0x50000000u, kThorVideoIovaEnd = 0x80000000u;

/* qcom/vpu/vpu30_p4.mbn of the Linux installed on this Thor (video-firmware.3.1-815e912a). Linux 7.2.6 opened its decoder there; that it loaded
 * this file, not the vpu30_p4_s7.mbn beside it, follows from the loader's order and was not logged. */
constexpr uint64_t kThorVideoFwBytes = 2306664u;
constexpr uint8_t kThorVideoFwSha256[32] = {
    0xf5, 0x9f, 0xec, 0x39, 0xdc, 0x69, 0xb3, 0x41, 0x30, 0xfb, 0xf0, 0xb5, 0xcd, 0x72, 0xdb, 0x26,
    0x6e, 0x58, 0x50, 0x71, 0x32, 0x4a, 0x1a, 0x3e, 0x38, 0x41, 0x46, 0xbb, 0x19, 0xf5, 0x3e, 0x66};

/* 0: the video memory is clear of the kernel's window and of every run the kernel adopted. 1 no window, 2 window, 4 a run, 8 too many runs. */
template <class Run> uint32_t thorVideoMemory(uint64_t window, uint64_t size, Run run)
{
    const auto overlap = [](uint64_t base, uint64_t end) {return base < kThorVideoMem + kThorVideoMemSize && kThorVideoMem < end;};
    uint32_t bad = size ? 0u : 1u;
    if (overlap(window, window + size)) bad |= 2u;
    uint64_t base = 0, end = 0;
    unsigned i = 0;
    for (; i < 128 && run(i, &base, &end); ++i) if (end > base && overlap(base, end)) bad |= 4u;
    return i == 128 ? bad | 8u : bad;
}

struct ThorVideoVotes {uint32_t mxc, mxcIndex, mm1;};
/* From a copy of the command database. 0, or what is missing: 1 mxc.lvl, 2 its level of exactly 256, 4 MM1. */
inline uint32_t thorVideoVotesFind(const uint8_t *db, size_t bytes, ThorVideoVotes *v)
{
    QcomRpmhResource mxc = {}, mm1 = {};
    uint32_t missing = 0, index = 0;
    *v = {};
    if (qcom_cmd_db_find(db, bytes, "mxc.lvl", &mxc)) missing |= 1u;
    else if (qcom_rpmh_level_index(&mxc, kThorVideoMxcLevel, &index) || mxc.levels[index] != kThorVideoMxcLevel) missing |= 2u;
    if (qcom_cmd_db_find(db, bytes, "MM1", &mm1)) missing |= 4u;
    if (!missing) *v = {mxc.address, index, mm1.address};
    return missing;
}

enum {ThorVoteOk = 0, ThorVoteUnknown = -1, ThorVoteVersion = -2, ThorVoteBusy = -3, ThorVoteTimeout = -4};
/* Io: read(offset), write(offset, value), delay(us) on the apps RSC. The caller holds the apps SMMU lock, which TCS 2's users share. */
template <class Io> bool thorVideoRscIdle(Io &io, const QcomRscLayout &l)
{
    const uint32_t base = kThorVideoTcsBase + l.tcs_stride * kThorVideoTcs;
    return (io.read(base + l.status) & 1u) && !io.read(base + l.control) && !io.read(base + l.cmd_enable);
}
template <class Io> int thorVideoSend(Io &io, const QcomRscLayout &l, uint32_t address, uint32_t value)
{
    if (!thorVideoRscIdle(io, l)) return ThorVoteBusy;
    QcomRpmhWrite w[16];
    const unsigned n = qcom_rpmh_active_request(&l, kThorVideoTcs, &address, &value, 1, w, 16);
    if (!n) return ThorVoteUnknown;
    const uint32_t cmdStatus = kThorVideoTcsBase + l.tcs_stride * kThorVideoTcs + l.cmd_data + 4u;
    bool cleared = false;
    for (unsigned i = 0; i < n; ++i) {
        if (i == n - 1) cleared = !(io.read(cmdStatus) & 1u << 16);   /* before the trigger */
        io.write(kThorVideoTcsBase + w[i].offset, w[i].value);
    }
    int rc = ThorVoteTimeout;
    /* TCS 2's interrupt is not enabled in this RSC (CpuFreqProbe.cpp memBcmTcsComplete), so its status bit may stay clear. The command's own
     * completion bit counts as well, as for the other users of TCS 2, but only after it was seen clear: a set one may be left from the
     * request before. The request cleared the interrupt bit, so a set one is this request's. */
    for (uint32_t us = 0; us < kThorVideoVoteUs; us += 100) {
        const uint32_t status = io.read(cmdStatus);
        if ((io.read(kThorVideoTcsBase + l.irq_status) & 1u << kThorVideoTcs) || (cleared && (status & 1u << 16))) {rc = ThorVoteOk; break;}
        if (!(status & 1u << 16)) cleared = true;
        io.delay(100);
    }
    const unsigned m = qcom_rpmh_finish(&l, kThorVideoTcs, w, 16);
    for (unsigned i = 0; i < m; ++i) io.write(kThorVideoTcsBase + w[i].offset, w[i].value);
    return rc;
}
/* MXC, then MM1; the first failure stops. done: requests confirmed. */
template <class Io> int thorVideoVote(Io &io, const ThorVideoVotes &v, uint32_t *done)
{
    *done = 0;
    if (!v.mxc || !v.mxcIndex || !v.mm1) return ThorVoteUnknown;
    const uint32_t id = io.read(0);
    if ((id >> 16 & 0xffu) != 3u) return ThorVoteVersion;
    const QcomRscLayout l = qcom_rsc_layout(id);
    int rc = thorVideoSend(io, l, v.mxc, v.mxcIndex);
    if (rc) return rc;
    *done = 1;
    rc = thorVideoSend(io, l, v.mm1, kThorVideoMm1);
    if (!rc) *done = 2;
    return rc;
}
#endif
