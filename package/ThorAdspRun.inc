// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor: the DSP start of thor-adsp=2 (thor-battery-adsp-design.md section 5, stage 1). Included by AdspProbe.cpp inside its anonymous
// namespace, only in a build with THOR_ADSP_START. Rules and numbers: ThorAdspStart.h.
//  - Every refusal happens before the step it protects: the survey's verdict, the shared items and the two images are judged before the
//    first store anywhere.
//  - The DSP is never stopped. A failure before its auth_and_reset takes the rail votes back; from that call on votes, memory and shared
//    items stay as they are, nothing more is sent, and the thread only reads the DSP's state word.
//  - Rail votes go through TCS 1 polled, as ThorBpwr.cpp does on TCS 2: no RSC interrupt is enabled or attached.
#ifdef THOR_ADSP_START
bool gThorRun;    // set once every check passed: wr() stores and scm() calls only then. Never cleared: the interrupt handler must acknowledge
bool gThorHold;   // the start failed, or the DSP reported a fatal error: no secure call, message or vote any more
void thorNote(unsigned word, uint32_t value) {native_thor_adsp[word] = value;}

ScmResult thorSmc(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
#ifdef THOR_ADSP_HOST_SMC
    return THOR_ADSP_HOST_SMC(command, arginfo, a, b, c);
#else
    ScmResult result = {-1, 0};
    for (unsigned busy = 0; busy < 20; ++busy) {
        uint64_t function = qcom_scm_fn(QCOM_SCM_SVC_PIL, command), session = 0;
        unsigned resumes = 0;
        sheng_scm_lock();
        for (;;) {
            register uint64_t x0 __asm__("x0") = function, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a, x3 __asm__("x3") = b,
                              x4 __asm__("x4") = c, x5 __asm__("x5") = 0, x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = {(int64_t)x0, x1};
            if ((int64_t)x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000) break;
            function = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        sheng_scm_unlock();
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    return result;
#endif
}
ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    if (!gThorRun || gThorHold || !thor_adsp_scm_ok(command, arginfo, a, b, c)) {thorRefuse(THOR_ADSP_KIND_START, command); return {-1, 0};}
    const ScmResult result = thorSmc(command, arginfo, a, b, c);
    native_adsp_stats[13] = (int32_t)result.x0;
    native_adsp_stats[14] = (int32_t)result.x1;
    return result;
}

// Both rails in one request on TCS 1. 0: acknowledged; -16: the TCS was not idle, nothing was sent; -60: no acknowledgement in 100 ms.
int thorVote(uint32_t lcx, uint32_t lmx) {
    constexpr uint32_t kTcs = 1, kCompleted = 1u << 16;
    const uint32_t base = kRscTcs + gLayout.tcs_stride * kTcs;
    const uint32_t state[2] = {base + gLayout.cmd_data + 4u, base + gLayout.cmd_stride + gLayout.cmd_data + 4u};   // CMD_STATUS
    for (unsigned i = 0; !(rd(gRsc, base + gLayout.status) & 1u); ++i) {
        if (i == 10) return -16;
        IOSleep(1);
    }
    const uint32_t addresses[2] = {gLcx.address, gLmx.address}, values[2] = {lcx, lmx};
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, kTcs, addresses, values, 2, writes, 16);
    if (!n) return -22;
    // A completed bit counts once it was seen clear: the one of an earlier request is not an answer to this one.
    // Read just before the trigger, as ThorBpwr.cpp does.
    // The TCS's interrupt bit counts too, when it read clear before the trigger: a request done before the first look shows only there.
    bool clear[2] = {false, false}, irqClear = false, done = false;
    for (unsigned i = 0; i < n; ++i) {
        if (i == n - 1) {
            for (unsigned c = 0; c < 2; ++c) clear[c] = !(rd(gRsc, state[c]) & kCompleted);
            for (unsigned look = 0; look < 20 && !(irqClear = !(rd(gRsc, kRscTcs + gLayout.irq_status) & 1u << kTcs)); ++look) IODelay(50);
        }
        wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    }
    for (unsigned i = 0; i < 119 && !done; ++i) {   // 20 looks 50 us apart, then one each ms
        if (i < 20) IODelay(50); else IOSleep(1);
        done = true;
        for (unsigned c = 0; c < 2; ++c) {
            const bool completed = rd(gRsc, state[c]) & kCompleted;
            if (!completed) clear[c] = true;
            done = done && completed && clear[c];
        }
        done = done || (irqClear && (rd(gRsc, kRscTcs + gLayout.irq_status) & 1u << kTcs));
    }
    const unsigned m = qcom_rpmh_finish(&gLayout, kTcs, writes, 16);
    for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    native_adsp_stats[15] = (int32_t)(lcx | lmx << 8 | (done ? 0 : 1u << 15));
    return done ? 0 : -60;
}

bool thorDigest(Image &image, unsigned which, bool whole) {
    constexpr size_t kChunk = 256 * 1024;
    const QcomMdtImage &m = image.mdt;
    const uint64_t meta = qcom_mdt_metadata_size(&m);
    if (meta > kChunk) return false;
    uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(kChunk));
    if (!bytes) return false;
    uint8_t digest[SHA256_DIGEST_LENGTH];
    bool ok = !qcom_mdt_metadata(&m, fileRead, image.file, bytes, kChunk);
    if (ok) {
        SHA256_CTX hash;
        SHA256_Init(&hash); SHA256_Update(&hash, bytes, (size_t)meta); SHA256_Final(digest, &hash);
        ok = thor_adsp_fw_ok(which, 0, digest);
    }
    if (ok && whole) {
        SHA256_CTX hash;
        SHA256_Init(&hash);
        for (uint64_t at = 0; ok && at < image.size;) {
            const size_t n = image.size - at < kChunk ? (size_t)(image.size - at) : kChunk;
            ok = !fileRead(image.file, at, bytes, n);
            if (ok) SHA256_Update(&hash, bytes, n);
            at += n;
        }
        SHA256_Final(digest, &hash);
        ok = ok && thor_adsp_fw_ok(which, 1, digest);
    }
    IOFreeData(bytes, kChunk);
    return ok;
}

// Up to, not including, the DSP's auth_and_reset. voted: the rails were asked for.
int thorPrepare(Image &dtb, Image &adsp, bool &voted, int &step) {
    char dir[80] = "", path[112] = "";
    // One source: adsp-fw=DIR (DIR/adsp.mbn, DIR/adsp_dtb.mbn), else the device's own partition.
    if (!PE_parse_boot_argn("adsp-fw", dir, sizeof dir) || !dir[0]) strlcpy(dir, "modem:", sizeof dir);
    const bool files = strcmp(dir, "modem:") != 0;
    step = StFirmware;
    int rc = openFirmware(dtb, adsp, path, sizeof path, dir);
    if (rc) {note("fw: ", path); return rc;}
    native_adsp_stats[7] = (int32_t)(adsp.size >> 10);
    if ((rc = thor_adsp_image_verdict(&dtb.mdt, &adsp.mdt))) return -rc;
    if (!thorDigest(dtb, THOR_ADSP_FW_DTB, files)) return -THOR_ADSP_E_DTB_FW;
    if (!thorDigest(adsp, THOR_ADSP_FW_DSP, files)) return -THOR_ADSP_E_DSP_FW;
    // Opening the files can take two minutes: the shared memory is judged again right before the first store.
    uint32_t fifo = 0;
    if ((rc = thor_adsp_smem_verdict(&gSmem, &fifo))) return -rc;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) return -THOR_ADSP_E_SMEM;
    stage(StFirmware);

    gThorRun = true;
    step = StSmp2p;
    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) return rc;
    uint32_t outSize = 0;
    volatile uint8_t *out = item(kItemOut, &outSize);
    if (!out || outSize < QCOM_SMP2P_ITEM_BYTES || (reinterpret_cast<uintptr_t>(out) & 3u)) return -THOR_ADSP_E_ITEM;
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(out), 0, kRemotePid);
    gStopEntry = qcom_smp2p_add_entry(&gP2p, "master-kernel");   // its stop bit is never set
    stage(StSmp2p);
    step = StDoorbells;
    if (!attachIrqs()) return native_adsp_stats[1] ? native_adsp_stats[1] : -19;
    kickSmp2p();
    stage(StDoorbells);

    step = StLoadState;
    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), 0x400, kickAop, nullptr);
    for (int phase = 0; phase < 4 && qcom_qmp_step(&gQmp) > 0 && gQmp.state != QcomQmpOpen; ++phase)
        waitUntil(1000, [] {return qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0;});
    native_adsp_stats[5] = (native_adsp_stats[5] & ~0xff) | (gQmp.state & 0xff);
    if (gQmp.state != QcomQmpOpen) return gQmp.state > 0 ? -60 : gQmp.state;
    if (qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: adsp, val: on}") != QcomQmpSending) return -16;
    if (!waitUntil(1000, [] {return qcom_qmp_step(&gQmp) == QcomQmpOpen;})) {qcom_qmp_abandon(&gQmp); return -60;}
    stage(StLoadState);

    step = StRails;
    uint32_t lcx = 0, lmx = 0;
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    const bool found = db && readCmdDb(db) && !qcom_cmd_db_find(db, kCmdDbSize, "lcx.lvl", &gLcx) && !qcom_cmd_db_find(db, kCmdDbSize, "lmx.lvl", &gLmx) &&
                       !qcom_rpmh_level_index(&gLcx, 0xffffffffu, &lcx) && !qcom_rpmh_level_index(&gLmx, 0xffffffffu, &lmx);
    if (db) IOFreeData(db, kCmdDbSize);
    if (!found) return -2;
    rc = thorVote(lcx, lmx);
    voted = !rc || rc == -60;   // unacknowledged: it may have arrived
    if (rc) return -THOR_ADSP_E_VOTE;
    stage(StRails);

    step = StDtb;
    if ((rc = authenticateHeader(dtb, kPasDtb, kDtbBase)) || (rc = loadSegments(dtb, kDtbBase, kDtbSize))) return rc;
    if (!scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0))) return -3;
    stage(StDtb);
    step = StLoaded;
    if ((rc = authenticateHeader(adsp, kPasAdsp, kAdspBase)) || (rc = loadSegments(adsp, kAdspBase, kAdspSize))) return rc;
    stage(StLoaded);
    return 0;
}

// From here nothing is taken back.
int thorRelease(int &step) {
    step = StStarted;
    const uint64_t began = mach_absolute_time();
    thorNote(TA_GO, 2);
    if (!scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0))) return -3;
    stage(StStarted);
    step = StReady;
    uint64_t ns = 0;
    do {   // on the doorbell, and a look every 100 ms
        service(waitEvents(100) | kEvSmp2p);
        absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    } while (!(gSlave & (kReady | kFatal)) && ns < 5000000000ull);
    native_adsp_stats[8] = (int32_t)(ns / 1000000);
    if (gSlave & kFatal) return -5;
    if (!(gSlave & kReady)) return -60;
    stage(StReady);
    return 0;
}

// A failure before the release: the votes back, the doorbells off, no further step.
void thorBackOut(bool voted) {
    if (voted) thorNote(TA_HVOTE, (uint32_t)thorVote(0, 0));
    __atomic_store_n(&gThorHold, true, __ATOMIC_RELEASE);
    if (!gIrq) return;
    const uint32_t ids[3] = {qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P), qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP),
                             qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)};
    for (uint32_t id : ids) wr(gIpcc, QCOM_IPCC_RECV_DISABLE, id);
}

// The state after a failure or a fatal error: reads only, once a second, so that a late change is in the log.
void thorWatch() {
    for (;;) {
        if (!gP2p.in) gP2p.in = remoteIn();
        const int index = !gP2p.in || qcom_smp2p_check_in(gP2p.in, 0, kRemotePid) ? -1 : qcom_smp2p_find_in(&gP2p, "slave-kernel");
        if (index >= 0) {
            const uint32_t now = qcom_smp2p_in_value(&gP2p, index);
            native_adsp_stats[3] = (int32_t)now;
            if ((now & kFatal) && !native_thor_adsp[TA_FATAL]) {thorNote(TA_FATAL, uptimeS()); readCrashReason();}
        }
#ifdef THOR_ADSP_HOST_WATCH
        if (THOR_ADSP_HOST_WATCH()) return;
#endif
        IOSleep(1000);
    }
}
#endif
