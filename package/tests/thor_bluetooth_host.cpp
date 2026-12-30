// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of BluetoothProbe.cpp on the Thor: the real file against plain memory for the registers, a clock that only sleeps move, and stand-ins for
// the protocol core and the UART engine. Every store ends in a barrier, and the barrier compares the memory with the rules below.
// Run by scripts/check-thor-bluetooth-host.py. Each case is a process of its own: the file keeps its state in statics.
#include "bt_host.h"
#include <stdarg.h>
#include <functional>
#include <sys/wait.h>
#include <unistd.h>
static void hostBarrier();
static int hostPrintf(const char *, ...) __attribute__((format(printf, 1, 2)));
#define BT_BARRIER() hostBarrier()
#define printf hostPrintf
#include BLUETOOTH_PROBE
#undef printf

#define CHECK(x) do {if (!(x)) {fprintf(stderr, "FAIL %s:%d %s\n", scene, __LINE__, #x); _exit(1);}} while (0)
static const char *scene = "";
struct Done {};
static struct Host {
    uint64_t ns = 0, endNs = 90000000000ull;
    std::map<std::string, unsigned> args;
    std::map<uint64_t, std::vector<uint32_t>> mem, was;
    std::map<uint64_t, bool> writable;
    std::vector<thread_continue_t> threads;
    std::function<void()> tick;
    std::string out;
    volatile uint32_t loan = THOR_WCN_LOAN_CLOSED;
    unsigned takes = 0, gives = 0, boots = 0, highs = 0, stores = 0, kills = 0, resultOn = 0, resultOff = 0;
    int lastError = 0, bootError = 0;
    unsigned bootMs = 1700;
    bool stuck = false, inTick = false, enabled = false, loopFails = false;
    uint8_t bootAddress[6] = {};
    IORegistryEntry chosen, node;
    std::vector<uint8_t> loop;
    qbt_info info = {};
} h;
constexpr uint64_t kTlmmAt = 0xf100000, kGccAt = 0x100000, kSmmuAt = 0x15000000;
static uint32_t &reg(uint64_t base, uint32_t off) {return h.mem[base][off / 4];}
static void advance(uint64_t ns) {
    h.ns += ns;
    if (h.tick && !h.inTick) {h.inTick = true; h.tick(); h.inTick = false;}
    if (h.ns >= h.endNs) throw Done();
}
static void hostBarrier() {
    auto now = h.mem.find(kTlmmAt);
    if (now == h.mem.end()) return;
    if (h.stuck && h.enabled) reg(kTlmmAt, 81 * 4096 + 4) |= 2u;
    for (auto &m : h.mem) {
        auto &old = h.was[m.first];
        for (size_t i = 0; i < m.second.size(); ++i) {
            if (old[i] == m.second[i]) continue;
            ++h.stores;
            const uint32_t off = static_cast<uint32_t>(i * 4);
            CHECK(h.writable[m.first]);
            if (m.first == kTlmmAt) {
                const uint32_t gpio = off / 4096;
                CHECK((gpio >= 76 && gpio <= 79) || gpio == 81);          // never WLAN_EN (80) or SW_CTRL (82)
                CHECK(h.loan == THOR_WCN_LOAN_LENT || h.loan == THOR_WCN_LOAN_RECALLED);
            }
            if (m.first == kGccAt) CHECK(off == 0x52010 || off == 0x52018 || (off >= 0x1e760 && off < 0x1e778));
            old[i] = m.second[i];
        }
    }
    const bool high = reg(kTlmmAt, 81 * 4096 + 4) & 2u;
    if (high && !h.enabled) ++h.highs;
    h.enabled = high;
}
static int hostPrintf(const char *f, ...) {
    char line[512]; va_list a; va_start(a, f); int n = vsnprintf(line, sizeof line, f, a); va_end(a); h.out += line; return n;
}
int gIODTPlane, kernel_task;
static uint8_t dmaBytes[32768];
IORegistryEntry *IORegistryEntry::fromPath(const char *p, int) {return !strcmp(p, "/chosen") ? &h.chosen : !strcmp(p, "/arm-io/bluetooth") ? &h.node : nullptr;}
IOService *IOService::getPlatform() {static IOService s; return &s;}
IODeviceMemory *IODeviceMemory::withRange(uint64_t p, uint64_t n) {return new IODeviceMemory{p, n};}
IOMemoryMap *IODeviceMemory::map(unsigned options) {
    CHECK(h.loan == THOR_WCN_LOAN_OPEN);                                  // nothing is mapped before Wi-Fi runs
    auto &m = h.mem[phys];
    if (m.empty()) {
        m.assign(len / 4, 0);
        if (phys == kGccAt) {m[0] = 1u << 31; m[0x52010 / 4] = 0x20006;}   // the gamepad's votes
        if (phys == kTlmmAt) m[(80 * 4096 + 4) / 4] = 2;
        if (phys == SM8550_UART14_BASE) m[0x68 / 4] = 0x200;
        if (phys == SM8550_QUP2_BASE) m[1] = 0x20090000;
        if (phys == kSmmuAt) {m[0x20 / 4] = 1u << 30 | 1u << 27 | 16; m[0x24 / 4] = 0x40000008; m[0x28 / 4] = 0x1111; if (h.args["conflict"]) {m[0x800 / 4] = 0x80000423; m[0xc00 / 4] = 1;}
            for (unsigned i = 0; h.args["full"] && i < 9; ++i) {m[0x800 / 4 + i] = 0x80000000u | (0x700 + i); m[0xc00 / 4 + i] = 1;}}
        h.was[phys] = m;
    }
    h.writable[phys] = !(options & kIOMapReadOnly);
    return new IOMemoryMap{reinterpret_cast<uintptr_t>(m.data())};
}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithOptions(int, IOOptionBits, size_t n, size_t) {CHECK(n <= sizeof dmaBytes); return new IOBufferMemoryDescriptor;}
void *IOBufferMemoryDescriptor::getBytesNoCopy() {return dmaBytes;}
struct proc {const char *name; int pid;};
const char *proc_best_name(struct proc *p) {return p->name;}
static uint64_t waitTo;
extern "C" {
volatile int native_gpu_addon_stage = 1;
void IOSleep(unsigned ms) {advance(ms * 1000000ull);}
void IODelay(unsigned us) {advance(us * 1000ull);}
uint64_t mach_absolute_time(void) {return h.ns;}
bool PE_parse_boot_argn(const char *n, void *v, int size) {auto i = h.args.find(n); if (i == h.args.end()) return false; memcpy(v, &i->second, static_cast<size_t>(size)); return true;}
void thread_wakeup(event_t) {}
void assert_wait(event_t, int) {waitTo = UINT64_MAX;}
void assert_wait_deadline(event_t, int, uint64_t t) {waitTo = t;}
void clear_wait(thread_t, int) {}
int thread_block(thread_continue_t) {const uint64_t step = waitTo > h.ns ? waitTo - h.ns : 1000; advance(step < 100000000ull ? step : 100000000ull); return 0;}
void thread_yield_to_preemption(void) {advance(1000);}
kern_return_t kernel_thread_start(thread_continue_t f, void *, thread_t *) {h.threads.push_back(f); return KERN_SUCCESS;}
void proc_iterate(unsigned, int (*f)(struct proc *, void *), void *arg, int (*)(struct proc *, void *), void *) {static struct proc p[] = {{"launchd", 1}, {"bluetoothd", 321}, {"WindowServer", 400}}; for (auto &x : p) if (x.pid != 321 || !h.args["nodaemon"]) f(&x, arg);}
int proc_pid(struct proc *p) {return p->pid;}
void proc_signal(int pid, int s) {CHECK(pid == 321 && s == 9 && h.enabled); ++h.kills;}
uint32_t thor_wcn_loan(void) {return h.loan;}
int sheng_wcn_power_get(unsigned r) {CHECK(r == 1); if (!thor_wcn_loan_take(&h.loan)) return ENOTSUP; ++h.takes; return 0;}
int sheng_wcn_power_put(unsigned r) {CHECK(r == 1 && !h.enabled); CHECK(thor_wcn_loan_return(&h.loan)); ++h.gives; return 0;}
int armcpu_spi_attach(uint32_t i, bool, void (*)(void *), void *, uint32_t *, uint64_t *) {CHECK(i == 493); return 0;}
int armcpu_spi_share(uint32_t, void (*)(void *), void *) {CHECK(!"INTID 240 must stay alone"); return 1;}
int armcpu_spi_mask(uint32_t i, bool) {CHECK(i == 493); return 0;}
bool sm8550_apps_smmu_lock(void) {return true;}
void sm8550_apps_smmu_unlock(void) {}
bool sm8550_gcc_update32(volatile uint32_t *r, uint32_t c, uint32_t s) {*r = (*r & ~c) | s; hostBarrier(); return true;}
bool sm8550_geni_uart14_vote(volatile uint32_t *r, bool on) {CHECK(h.ns >= 40000000000ull); *r = on ? *r | 0x40f : *r & ~0x400u; hostBarrier(); return true;}
int sm8550_geni_uart14_source(const sm8550_geni_clock_io *, uint32_t baud, uint32_t *hz) {*hz = baud * 16; return 0;}
int sheng_bt_firmware_read(const char *, uint8_t **, size_t *) {return ENOENT;}
void sheng_bt_firmware_release(uint8_t *, size_t) {}
// The UART engine: the state machine only. Loopback bytes come back through receive.
int qbt_geni_prepare(qbt_geni *g, const qbt_geni_ops *o, const qbt_dma_buffer *, const qbt_dma_buffer *) {memset(g, 0, sizeof *g); g->ops = *o; g->state = QBT_GENI_STOPPED; return 0;}
int qbt_geni_set_rate(qbt_geni *g, uint32_t b, uint32_t, unsigned) {CHECK(g->state == QBT_GENI_STOPPED); g->baud = b; return 0;}
int qbt_geni_start(qbt_geni *g) {g->state = QBT_GENI_RUN; return 0;}
int qbt_geni_resume(qbt_geni *g) {g->state = QBT_GENI_RUN; return 0;}
int qbt_geni_quiesce(qbt_geni *g) {g->state = QBT_GENI_STOPPED; return 0;}
void qbt_geni_irq(qbt_geni *) {}
bool qbt_geni_drained(qbt_geni *) {return true;}
void qbt_geni_set_flow(qbt_geni *, bool) {}
uint64_t qbt_geni_deadline(const qbt_geni *) {return UINT64_MAX;}
size_t qbt_geni_write(qbt_geni *, const uint8_t *p, size_t n) {CHECK(!h.enabled); h.loop.assign(p, p + n); return n;}
bool qbt_geni_service(qbt_geni *g) {if (h.loop.empty() || h.loopFails) return false; auto b = h.loop; h.loop.clear(); g->ops.receive(nullptr, b.data(), b.size()); return true;}
// The protocol core
static qbt_platform core;
struct qbt *qbt_create(const qbt_platform *p) {core = *p; return reinterpret_cast<struct qbt *>(&core);}
size_t qbt_receive(struct qbt *, const uint8_t *, size_t n) {return n;}
int qbt_transmit(struct qbt *, const uint8_t *, size_t) {return 0;}
size_t qbt_transmit_capacity(const struct qbt *) {return 0;}
void qbt_step(struct qbt *) {}
uint64_t qbt_deadline(const struct qbt *) {return UINT64_MAX;}
void qbt_set_service(struct qbt *, bool) {}
void qbt_rx_wake(struct qbt *) {}
void qbt_fail(struct qbt *, int e) {h.info.state = 3; h.info.error = e;}
int qbt_boot(struct qbt *, uint32_t baud, const uint8_t a[6]) {
    CHECK(baud == 3200000 && h.enabled && h.loan != THOR_WCN_LOAN_CLOSED);
    ++h.boots; memcpy(h.bootAddress, a, 6); h.info = {}; h.info.state = 1;
    for (unsigned ms = 0; ms < h.bootMs; ms += 10) {core.pump(nullptr); if (h.info.error) return h.info.error; core.wait_until(nullptr, h.ns + 10000000ull);}
    h.info.state = h.bootError ? 3 : 2; h.info.error = h.bootError; return h.bootError;
}
int qbt_shutdown(struct qbt *) {h.info.state = 0; return 0;}
void qbt_get_info(const struct qbt *, qbt_info *i) {*i = h.info;}
void qbt_get_stats(const struct qbt *, qbt_stats *s) {memset(s, 0, sizeof *s);}
void qbt_set_wifi_coex(struct qbt *, bool) {}
static qbt_transport_ops transportOps;
int qbt_transport_init(const qbt_transport_ops *o) {transportOps = *o; return 0;}
void qbt_transport_power_result(bool on, int e, const char *, uint32_t) {(on ? h.resultOn : h.resultOff)++; h.lastError = e;}
uint32_t qbt_transport_receive(const uint8_t *, uint32_t n) {return n;}
uint32_t qbt_transport_tx_pending(void) {return 0;}
uint32_t qbt_transport_tx_take(uint8_t *, uint32_t) {return 0;}
bool qbt_transport_active(void) {return false;}
}
static void run(unsigned tbt) {
    h.args["tbt"] = tbt;
    const uint8_t seed[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x08};
    if (!h.args["noseed"]) h.chosen.setProperty("unique-chip-id", seed, 8);
    const uint32_t one = 1, baud = 3200000;
    h.node.setProperty("transport-encoding", &one, 4); h.node.setProperty("transport-speed", &baud, 4);
    auto user = h.tick;
    h.tick = [user] {if (h.ns >= 30000000000ull && h.loan == THOR_WCN_LOAN_CLOSED && !h.args["nowifi"] && !h.args["opened"]) {h.args["opened"] = 1; h.loan = THOR_WCN_LOAN_OPEN;} if (user) user();};
    sheng_bluetooth_probe(); sheng_bluetooth_probe();
    CHECK(h.threads.size() <= 1 + (tbt >= 20));
    if (h.threads.empty()) return;
    try {h.threads[0](nullptr, 0);} catch (Done &) {}
}
static uint64_t recalled, returned;
static void recallAt(uint64_t ns) {
    h.tick = [ns] {
        if (h.ns >= ns && !recalled) {recalled = h.ns; (void)thor_wcn_loan_close(&h.loan);}
        if (recalled && !returned && h.loan == THOR_WCN_LOAN_CLOSED) {returned = h.ns; CHECK(!h.enabled);}
    };
}
static void quietAboutAddress() {
    const uint8_t *a = h.bootAddress; char s[4][24];
    snprintf(s[0], 24, "%02x:%02x:%02x", a[3], a[4], a[5]); snprintf(s[1], 24, "%02x%02x%02x", a[3], a[4], a[5]);
    snprintf(s[2], 24, "%02x:%02x:%02x", a[5], a[4], a[3]); snprintf(s[3], 24, "%02x%02x%02x", a[5], a[4], a[3]);
    for (auto &x : s) CHECK(h.out.find(x) == std::string::npos);
}
int main() {
    struct Case {const char *name; std::function<void()> f;};
    const std::vector<Case> cases = {
        {"off", [] {for (unsigned v : {0u, 4u, 10u, 27u}) {run(v); CHECK(h.threads.empty() && h.mem.empty() && h.out.empty());}}},
        {"no Wi-Fi", [] {h.args["nowifi"] = 1; run(3); CHECK(h.mem.empty() && !h.takes && !h.resultOn);}},
        {"level 1 reads", [] {run(1); CHECK(h.mem.size() == 2 && !h.stores && !h.takes && native_bluetooth_stats[0] == 4 && native_bluetooth_boot_state[10] == 0x20006); for (auto &w : h.writable) CHECK(!w.second);}},
        {"level 2 loopback", [] {run(2); CHECK(!h.highs && !h.boots && h.takes == 1 && h.gives == 1 && h.loan == THOR_WCN_LOAN_OPEN && native_bluetooth_stats[0] == 4 && (native_bluetooth_stats[30] >> 17 & 1));
            CHECK(!(reg(kGccAt, 0x52010) & 0x400) && (reg(kGccAt, 0x52010) & 0x20006) == 0x20006);}},
        {"level 2 loopback fails", [] {h.loopFails = true; run(2); CHECK(!h.highs && native_bluetooth_stats[0] == 3 && h.loan == THOR_WCN_LOAN_OPEN);}},
        {"level 3", [] {run(3); CHECK(h.boots == 1 && h.highs == 1 && h.enabled && h.loan == THOR_WCN_LOAN_LENT && h.kills == 1 && h.resultOn == 1 && !h.lastError);
            const uint8_t *a = h.bootAddress; CHECK((a[0] & 3) == 2 && !(a[0] == 0 && a[1] == 3)); quietAboutAddress();
            for (unsigned g = 76; g <= 79; ++g) CHECK((reg(kTlmmAt, g * 4096) & 0x3ff) == (g >= 78 ? 7u : 5u));   // as Linux: func1, 2 mA, 76/77 down, 78/79 up
            CHECK((reg(kTlmmAt, 81 * 4096) & 0x3ff) == 0x3c0 && reg(kTlmmAt, 80 * 4096 + 4) == 2);
            const uint8_t want[6] = {0x52, 0x9b, 0xb, 0x98, 0x2, 0x83}; CHECK(!memcmp(a, want, 6));}},                             // a changed address loses every pairing
        {"level 3 logged", [] {run(23); CHECK(h.boots == 1 && h.enabled); quietAboutAddress();}},
        {"no chip id", [] {h.args["noseed"] = 1; run(3); CHECK(h.threads.empty() && h.mem.empty() && native_bluetooth_stats[0] == 3);}},
        {"recall while running", [] {recallAt(60000000000ull); run(3); CHECK(returned && returned - recalled < 2000000000ull && !h.enabled && h.boots == 1 && h.gives == 1 && h.loan == THOR_WCN_LOAN_CLOSED && h.lastError);}},
        {"recall in the download", [] {h.bootMs = 20000; recallAt(45000000000ull); run(3); CHECK(returned && returned - recalled < 2000000000ull && !h.enabled && h.boots == 1 && !h.kills);}},
        {"recall in sleep", [] {recallAt(60000000000ull); auto t = h.tick; h.tick = [t] {if (h.ns >= 55000000000ull) bt.sleep_requested = 1; t();}; run(3); CHECK(returned && returned - recalled < 3000000000ull && !h.enabled);}},
        {"on after the recall", [] {recallAt(60000000000ull); auto t = h.tick; h.tick = [t] {t(); static bool asked; if (returned && h.ns > returned + 5000000000ull && !asked) {asked = true; h.stores = 0; CHECK(!transportOps.power(nullptr, true));}};
            run(3); CHECK(h.resultOn == 2 && h.lastError && !h.stores && h.highs == 1 && h.boots == 1);}},
        {"off and on", [] {h.tick = [] {static unsigned n; if (!n && h.ns > 60000000000ull) {++n; transportOps.power(nullptr, false);} if (n == 1 && h.ns > 65000000000ull) {++n; CHECK(!h.enabled && h.loan == THOR_WCN_LOAN_OPEN); transportOps.power(nullptr, true);}};
            run(3); CHECK(h.boots == 2 && h.enabled && h.kills == 1 && h.takes == 2 && h.gives == 1);}},
        {"boot fails, then works", [] {h.bootError = -EIO; h.tick = [] {static bool asked; if (h.ns > 60000000000ull && !asked) {asked = true; CHECK(!h.enabled && h.loan == THOR_WCN_LOAN_OPEN && !h.kills); h.bootError = 0; transportOps.power(nullptr, true);}};
            run(3); CHECK(h.boots == 2 && h.enabled && h.kills == 1);}},
        {"no daemon alive", [] {h.args["nodaemon"] = 1; run(3); CHECK(h.boots == 1 && h.enabled && !h.kills && h.out.find("no bluetoothd alive") != std::string::npos && h.out.find("starts again") == std::string::npos);}},
        {"daemon alive", [] {run(3); CHECK(h.kills == 1 && h.out.find("bluetoothd pid 321 starts again") != std::string::npos && h.out.find("no bluetoothd alive") == std::string::npos);}},
        {"BT_EN stays high", [] {h.stuck = true; recallAt(60000000000ull); run(3); CHECK(!h.gives && !returned && h.loan == THOR_WCN_LOAN_RECALLED);}},
        {"slot 9 left alone", [] {h.args["full"] = 1; run(2); CHECK(native_bluetooth_stats[0] == 4 && !reg(kSmmuAt, 0x824) && !reg(kSmmuAt, 0xc24) && reg(kSmmuAt, 0x828) >> 31);}},
        {"stream 0x423 taken", [] {h.args["conflict"] = 1; run(3); CHECK(!h.stores && !h.takes && !h.boots && h.lastError && h.loan == THOR_WCN_LOAN_OPEN);}},
    };
    unsigned bad = 0;
    for (auto &c : cases) {
        fflush(stdout); const pid_t p = fork();
        if (!p) {scene = c.name; alarm(60); c.f(); _exit(0);}
        int st = 0; waitpid(p, &st, 0); if (st) {++bad; fprintf(stderr, "FAILED case: %s (status %x)\n", c.name, st);}
    }
    if (bad) return 1;
    printf("thor_bluetooth_host: %zu cases passed\n", cases.size());
}
