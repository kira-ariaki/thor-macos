// The cases of thor_video_host.cpp; included at its end.
static void refused(const char *bad) {start(4); CHECK(untouched()); CHECK(state("st=-1/")); CHECK(state(bad));}
static bool quiet() {return vpuOff() && gMasked && !D.published && !QcomIrisDeviceReady() && !smcs(Shutdown) && smcs(InitImage) <= 1 && smcs(Auth) <= 1;}
struct qcom_iris_core *hostCore();
// A later session must not start anything: the clocks, the votes and the secure world stay as they are.
static bool staysOff()
{
    const auto n = D.smc.size(), w = D.votes.size();
    const unsigned stores = D.stores;
    IOLockLock(nullptr);
    struct qcom_iris_core *c = hostCore();
    const int rc = qcom_iris_core_get(c) ? -1 : qcom_iris_core_init(c);
    IOLockUnlock(nullptr);
    return rc != 0 && D.smc.size() == n && D.votes.size() == w && D.stores == stores && vpuOff();
}
static std::vector<uint8_t> load(const char *p) {std::vector<uint8_t> b; if (FILE *f = fopen(p, "rb")) {int c; while ((c = fgetc(f)) != EOF) b.push_back(c); fclose(f);} return b;}
typedef std::vector<uint32_t> Words;
#define VL(...) do {IOLockLock(nullptr); __VA_ARGS__; IOLockUnlock(nullptr);} while (0)
static void worker(uint64_t ms) {gNs += ms * 1000000; run(gThreads[2]);}
struct Case {const char *name; void (*f)();};
static const Case cases[] = {
 {"off_is_nothing", [] {start(0); CHECK(untouched() && !D.maps && !D.opens && gThreads.empty() && row().empty()); start(5); CHECK(untouched() && !D.maps && gThreads.empty() && row().empty());}},
 {"level1_reads_only", [] {start(1); CHECK(untouched()); CHECK(D.maps && D.opens == 1); CHECK(state("st=1/0 bad=0")); CHECK(state("bank=2")); CHECK(!QcomIrisDeviceReady());}},
 {"level2_domain_only", [] {start(2); CHECK(state("st=2/0")); CHECK(D.writes.size() == 1 && wrote("smmu")); CHECK(routes(0x1940) == 1 && routes(0x1947) == 1); CHECK(gMasked && D.smc.empty() && D.votes.empty() && !D.published && !QcomIrisDeviceReady());}},
 {"level3_boots_firmware", [] {
     start(3); CHECK(state("st=3/0")); CHECK(state("vote=0/2 div=3 pas=1/1 blk=0")); CHECK(gInits == 1 && !strncmp(native_video_text, "video-firmware.3.1-model", 24)); CHECK(!D.published && !QcomIrisDeviceReady());
     CHECK(D.votes.size() == 2 && D.votes[0] == std::make_pair(0x30090u, 5u) && D.votes[1] == std::make_pair(0x50010u, 0x60000001u));   // MXC index 5 = 256; no MMCX
     const Words want = {InitImage, MemSetup, Auth, MpVar}; CHECK(D.smc == want && D.metaOk);
     CHECK(D.memSetup[0] == 0x9bb00000 && D.memSetup[1] <= 0x700000 && D.mpVar[1] == 0x25800000 && D.mpVar[2] == 0x01000000 && D.mpVar[3] == 0x24800000);
     CHECK((reg(Vcc, 0x10) & 0xffff) == 37 && reg(Vcc, 0x14) == 0x8000);}},   // PLL0 19.2 MHz * 37.5 = 720 MHz
 {"queues_clear_of_display_window", [] {start(3); const uint32_t q = reg(Vpu, 0xa0054); CHECK(q >= 0x50000000 && q < 0x80000000);}},
 {"level4_publishes", [] {start(4); CHECK(state("st=4/0")); CHECK(D.published == 1 && QcomIrisDeviceReady());}},
 {"second_probe_ignored", [] {start(3); const auto n = D.smc.size(); const auto k = gThreads.size(); sheng_video_probe(); CHECK(gThreads.size() == k && D.smc.size() == n);}},
 {"locks_held", [] {start(4); CHECK(!D.rscUnlocked && !D.smmuGlobalUnlocked && !D.smcUnlocked && !gSmmuLock && !gScmLock && !gHeld);}},
 {"addon_never_mounts", [] {native_gpu_addon_stage = 0; start(4); CHECK(untouched() && !D.maps); CHECK(state("st=-1/-110"));}},
 {"stream_taken", [] {reg(Smmu, 0x810) = 1u << 31 | 0x1947; refused("bad=8");}},
 {"stream_covered_by_mask", [] {reg(Smmu, 0x810) = 1u << 31 | 0x7f << 16 | 0x1900; refused("bad=8");}},
 {"slot_9_avoided", [] {
     for (int i = 0; i < 128; ++i) if (i != 9 && i != 40 && i != 41) reg(Smmu, 0x800 + 4 * i) = 1u << 31 | (0x100 + i);
     start(2); CHECK(state("st=2/0")); CHECK(!reg(Smmu, 0x824) && routes(0x1940) == 1 && reg(Smmu, 0x8a0) >> 31 && reg(Smmu, 0x8a4) >> 31);}},
 {"smmu_full", [] {for (int i = 0; i < 128; ++i) reg(Smmu, 0x800 + 4 * i) = 1u << 31 | (0x100 + i); refused("bad=8");}},
 {"memory_in_window", [] {gPhysBase = 0x9c000000; refused("mem=2");}},
 {"memory_in_run", [] {gRuns[1][0] = 0x9c1ff000; gRuns[1][1] = 0x9c200000; gRunCount = 2; refused("mem=4");}},
 {"memory_beside_run", [] {gRuns[1][0] = 0x9c200000; gRuns[1][1] = 0x9c300000; gRuns[2][0] = 0x9ba00000; gRuns[2][1] = 0x9bb00000; gRunCount = 3; start(1); CHECK(state("bad=0 mem=0"));}},
 {"memory_unknown", [] {gPhysSize = 0; refused("mem=1");}},
 {"too_many_runs", [] {gRunCount = 129; refused("mem=8");}},
 {"rpmh_resource_missing", [] {memcpy(gWin[Db].va + 144 + 24, "xxx.lvl", 7); refused("db=1");}},
 {"rpmh_level_missing", [] {put16(gWin[Db].va + 144 + 1024 + 10 + 10, 272); refused("db=2");}},
 {"rsc_other_version", [] {reg(Rsc, 0) = 2u << 16; refused("bad=4");}},
 {"rsc_busy", [] {F.busyTcs = true; refused("bad=4");}},
 {"firmware_missing", [] {F.openFails = true; refused("bad=10");}},
 {"firmware_wrong", [] {gFile[0x100000] ^= 1; refused("fw=-22");}},
 {"firmware_other_size", [] {gFile.push_back(0); refused("bad=10");}},
 {"firmware_swapped_after_survey", [] {F.swapAt = 2; start(4); CHECK(state("st=-3/")); CHECK(D.smc.empty() && quiet() && staysOff());}},
 {"route_does_not_stick", [] {F.smrStuck = true; start(4); CHECK(state("st=-2/")); CHECK(!routes(0x1940) && !routes(0x1947)); CHECK(!wrote("rsc") && !wrote("vpu") && !wrote("videocc") && D.smc.empty());}},
 {"display_mapping_untouched", [] {const uint32_t a = reg(Smmu, 0x800), b = reg(Smmu, 0xc00), c = reg(Smmu, 129 * 4096); start(4); CHECK(reg(Smmu, 0x800) == a && reg(Smmu, 0xc00) == b && reg(Smmu, 129 * 4096) == c && reg(Smmu, 0) == 1u << 10);}},
 {"interrupt_refused", [] {F.attachFails = true; start(4); CHECK(state("st=-2/")); CHECK(D.smc.empty() && !wrote("rsc") && !wrote("vpu"));}},
 {"vote_times_out", [] {F.rscStuck = true; start(4); CHECK(state("st=-3/")); CHECK(state("vote=-4/0")); CHECK(D.votes.size() == 1 && D.smc.empty() && !wrote("videocc") && !wrote("vpu"));}},
 {"rsc_busy_at_the_vote", [] {F.busyAfterSurvey = true; start(4); CHECK(state("st=-3/")); CHECK(state("vote=-3/0")); CHECK(!wrote("rsc") && !wrote("videocc") && D.smc.empty());}},
 {"vote_old_status", [] {F.rscStuck = true; reg(Rsc, T2 + 0x40) = 0x10101; start(4); CHECK(state("vote=-4/0")); CHECK(D.votes.size() == 1 && D.smc.empty() && !wrote("videocc"));}},
 {"vote_without_interrupt_bit", [] {start(4); CHECK(state("vote=0/2")); CHECK(D.votes.size() == 2 && !(reg(Rsc, 0xd04) & 4));}},
 {"vote_with_interrupt_bit", [] {F.irqBit = true; start(4); CHECK(state("vote=0/2")); CHECK(D.votes.size() == 2);}},
 {"other_divider", [] {reg(Vcc, 0x80c4) = 1; start(4); CHECK(state("st=-3/")); CHECK(D.smc.empty() && !wrote("vpu") && staysOff());}},
 {"pll_never_locks", [] {F.pllStuck = true; start(4); CHECK(state("st=-3/")); CHECK(D.smc.empty() && quiet() && staysOff());}},
 {"core_domain_stuck", [] {F.gdscStuck = true; start(4); CHECK(state("st=-3/")); CHECK(D.smc.empty() && quiet() && staysOff());}},
 {"pas_refuses_image", [] {F.scmFail = InitImage; start(4); CHECK(state("st=-3/")); CHECK(!smcs(MemSetup) && !smcs(Auth) && quiet()); F.scmFail = 0; CHECK(staysOff());}},
 {"pas_refuses_memory", [] {
     F.scmFail = MemSetup; start(4); CHECK(!smcs(Auth) && !wrote("carveout") && quiet());
     for (uint32_t i = 0; i < 0x700000; i += 4096) if (gWin[Carve].va[i]) {CHECK(!"carveout written"); break;}
     F.scmFail = 0; CHECK(staysOff());}},
 {"pas_refuses_signature", [] {F.scmFail = Auth; start(4); CHECK(smcs(Auth) == 1 && !smcs(MpVar) && !smcs(Remote) && quiet()); F.scmFail = 0; CHECK(staysOff());}},
 {"content_protection_refused", [] {F.scmFail = MpVar; start(4); CHECK(D.remote == Words{0} && quiet()); F.scmFail = 0; CHECK(staysOff());}},
 {"firmware_silent", [] {F.silent = true; start(4); CHECK(state("st=-3/-110")); CHECK(D.remote == Words{0} && quiet()); F.silent = false; CHECK(staysOff());}},
 {"scm_busy_then_ok", [] {F.scmBusy = true; start(3); CHECK(state("st=3/0")); CHECK(smcs(InitImage) == 1);}},
 {"scm_interrupted", [] {F.scmInterrupted = true; start(3); CHECK(state("st=3/0")); CHECK(D.resumes == 3 && smcs(Auth) == 1);}},
 {"suspend_and_resume_without_pas", [] {
     start(4); run(gThreads[2]); F.pcReady = true; gNs += 2000000000ull; run(gThreads[2]);
     CHECK(native_video_stats[8] == 1 && D.remote == Words{0}); CHECK(vpuOff() && gMasked && routes(0x1940) == 1);
     IOLockLock(nullptr); CHECK(!qcom_iris_core_get(QcomIrisDeviceCore())); IOLockUnlock(nullptr);
     CHECK((D.remote == Words{0, 1})); CHECK(smcs(InitImage) == 1 && smcs(Auth) == 1 && !smcs(Shutdown) && !vpuOff());}},
 {"crash_ends_video_for_this_boot", [] {
     start(4); run(gThreads[2]); interrupt(1u << 3);
     for (int i = 0; i < 5; ++i) {gNs += 20000000; run(gThreads[2]);}
     CHECK(state("blk=1")); CHECK(vpuOff() && smcs(Auth) == 1 && smcs(InitImage) == 1 && !smcs(Shutdown)); CHECK(D.remote == Words{0} && staysOff());}},
 {"buffer_life_normal", [] {
     start(4); QcomIrisBuffer b; VL(CHECK(!QcomIrisDeviceAllocate(1 << 20, &b))); const uint32_t at = b.iova; CHECK(device(at) && device(at + (1 << 20) - 1));
     VL(QcomIrisDeviceRelease(&b)); CHECK(!device(at) && !b.memory && state("held=0"));}},
 {"fault_holds_buffers_until_off", [] {
     start(4); run(gThreads[2]); QcomIrisBuffer b, c; VL(CHECK(!QcomIrisDeviceAllocate(1 << 20, &b))); const int32_t live = native_video_stats[17]; const uint32_t at = b.iova;
     fault(0x80000402, 0x12345000); VL(QcomIrisDeviceRelease(&b)); CHECK(device(at) && state("held=1") && native_video_stats[17] == live);
     VL(CHECK(QcomIrisDeviceAllocate(4096, &c) == -EIO)); CHECK(!vpuOff());
     worker(200); CHECK(state("held=0 flt=80000402/11@12345000") && state("off=1/0") && native_video_stats[17] == live - 1 && vpuOff() && smcs(Auth) == 1 && staysOff());}},
 {"fault_seen_at_an_interrupt", [] {start(4); run(gThreads[2]); fault(0x402, 0x1000); interrupt(1u << 2); worker(200); CHECK(state("blk=1 off=1/0") && vpuOff());}},
 {"crash_holds_buffers_until_off", [] {
     start(4); run(gThreads[2]); QcomIrisBuffer b; VL(CHECK(!QcomIrisDeviceAllocate(65536, &b))); const uint32_t at = b.iova;
     interrupt(1u << 3); VL(QcomIrisDeviceRelease(&b)); CHECK(device(at) && state("held=1")); worker(200); CHECK(state("held=0") && vpuOff());}},
 {"no_answer_to_close", [] {
     start(4); run(gThreads[2]); static qcom_iris_session s; s.state = QcomIrisError; s.responded = false;
     QcomIrisBuffer b; VL(CHECK(!QcomIrisDeviceAllocate(65536, &b))); const uint32_t at = b.iova; F.silent = true;
     VL(CHECK(!QcomIrisDeviceWait(&s, 1000)); QcomIrisDeviceRelease(&b)); CHECK(device(at) && state("held=1")); worker(200); CHECK(state("held=0") && vpuOff());}},
 {"not_off_keeps_everything", [] {
     start(4); run(gThreads[2]); QcomIrisBuffer b, c; VL(CHECK(!QcomIrisDeviceAllocate(65536, &b)); CHECK(!QcomIrisDeviceAllocate(65536, &c))); const uint32_t at = b.iova, ct = c.iova;
     fault(0x402, 0x1000); VL(QcomIrisDeviceRelease(&b)); F.stuckOn = true; worker(200); VL(QcomIrisDeviceRelease(&c));
     CHECK(state("off=0/1 held=2") && device(at) && device(ct) && routes(0x1940) == 1); worker(5000); CHECK(state("held=2") && smcs(Auth) == 1);
     VL(CHECK(QcomIrisDeviceAllocate(4096, &b) == -EIO));}},
};
int main(int argc, char **argv)
{
    gFile = load(argc > 1 ? argv[1] : "");
    if (gFile.size() != kThorVideoFwBytes) {printf("FAIL setup: usage: PROGRAM vpu30_p4.mbn\n"); return 1;}
    unsigned bad = 0, n = 0;
    for (auto &c : cases) {
        fflush(stdout); ++n; const pid_t p = fork();
        if (!p) {alarm(120); world(); c.f(); fflush(stdout); _exit(gFailed ? 1 : 0);}
        int s; waitpid(p, &s, 0);
        if (s) {printf("FAIL %s%s\n", c.name, WIFSIGNALED(s) ? " (signal)" : ""); ++bad;} else printf("ok %s\n", c.name);
    }
    printf("page %d: %u of %u cases passed\n", TEST_PAGE, n - bad, n);
    return bad != 0;
}
