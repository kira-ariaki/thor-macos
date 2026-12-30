// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor power and volume keys (thor-keys=1/2, ThorKeys.cpp): the pure part. Peripheral table, the per-PPID read allow-list and the
// observer-read guard, key decode, the 2-sample debounce, the power short/long rule, the edge log packing and the native_thor_keys[]
// layout with its row texts. No kernel headers, no device access. Host-tested by ThorKeysTests.cpp. C and C++ (BootLog.c includes it).
// Approval: the device owner 2026-12-16 (docs/thor-input-next-plan.md "2026-12-16 10:3x the device owner decisions"): Q3 a read-only SPMI exception that
// only polls PON 0x013 and pm8550 GPIO6 0x18d, Q4 in the same exception the pm8550 L2/L6/L7/L16 status registers. Nothing here or in
// ThorKeys.cpp writes a PMIC register: the only arbiter store is the observer channel's command word, the read mechanism ThorFan.cpp
// mode 1 uses (thor_fan_arb_cmd READL, RDATA0, STATUS DONE/ERRORS: ThorFan.h ARB). The arbiter window bases come only from ThorFan.cpp
// thor_fan_arb_phys (core, cnfg, obsrvr; never chnls), so this object holds no arbiter immediate.
// Sources:
//   PW   = mac-gpu/reset1/ref/pm8941-pwrkey.c (mainline): PON_RT_STS 0x10 :33, gen3 KPDPWR_N_SET bit 7 :37, RESIN_N_SET bit 6 :36,
//          pmk8350 pwrkey/resin data :446,:456 (Thor DT pon@1300 is qcom,pmk8350-pon).
//   PCG  = drivers/pinctrl/qcom/pinctrl-spmi-gpio.c (mainline): TYPE 0x04, SUBTYPE 0x05 :30-31, RT_STS 0x10 bit 0 the input level
//          :48-49 :788-804; PMIC GPIO n at 0x8800 + (n - 1) * 0x100 (gpio@8800, PMIC_GPIO_ADDRESS_RANGE).
//   DT   = hw/thor/thor-live.dts :4473-4491 (pon@1300 on pmic@0: pwrkey irq <0 0x13 7>, resin irq <0 0x13 6>), :8121-8133 (gpio-keys
//          Volume Up = pm8550_gpios 6 ACTIVE_LOW, pull-up), :8428-8440 (hall lid TLMM 17, active low).
//   LNX  = hw/thor/probe2/linux-keys-20261216.txt (pmic_pwrkey/resin hwirq SID 0 periph 0x13 APID 560; pm8550 gpio6 "in high pull-up").
//   LDO  = pm8550 (SID 1) LDO n peripheral at 0x4000 + (n - 1) * 0x100 (the qcom_spmi-regulator.c layout of every SPMI PMIC; S9U mic1
//          read PPID 0x149 as L10B on the same PMIC model and got TYPE 09 SUBTYPE 04, byte-equal to Ubuntu's regmap 0x4904/0x4905:
//          mac-gpu/mic1/NOTES.md 14.3 and :929). For L2/L6/L7/L16 the address is that rule; the type/subtype read logs it.
//          Not from cmd-db: its aux words for ldob1..ldob17 ([01 44]..[01 54], thor-input-next/survey2.txt) run on across pmics
//          c..g (ldoc1 [01 55] ...), a global regulator index, not a PPID. Registers: TYPE 0x04, SUBTYPE 0x05, STATUS1 0x08, STATUS2 0x09,
//          EN_CTL 0x46 (qcom_spmi-regulator.c :186-195, enable bit 7 :257). Under RPMh, EN_CTL reads 0 on a rail that is on (S9U L10B:
//          EN_CTL 00 while Linux had it enabled), so EN_CTL alone does not say off; STATUS1 is logged beside it.
#ifndef THOR_KEYS_H
#define THOR_KEYS_H
#include <stdint.h>
#include "ThorFan.h"   // arbiter v7 constants, thor_fan_arb_cmd, thor_fan_map_ppid, thor_fan_find_apid, thor_fan_tlmm_page

// ---- Peripherals ----
enum {THOR_KEYS_PON, THOR_KEYS_GPIO6, THOR_KEYS_L2, THOR_KEYS_L6, THOR_KEYS_L7, THOR_KEYS_L16, THOR_KEYS_PERIPHS};
#define THOR_KEYS_POLLED 2u                  // PON and GPIO6 are polled; the four LDOs are read once (lid snapshot)
#define THOR_KEYS_PPID_PON 0x013u            // PMK8550 (SID 0) PON 0x1300
#define THOR_KEYS_PPID_GPIO6 0x18du          // PM8550 (SID 1) GPIO 6 at 0x8800 + 5 * 0x100
#define THOR_KEYS_PPID_L2 0x141u             // PM8550 L2B  0x4100 (vreg_l2b_3p0)
#define THOR_KEYS_PPID_L6 0x145u             // PM8550 L6B  0x4500 (vreg_l6b_1p8)
#define THOR_KEYS_PPID_L7 0x146u             // PM8550 L7B  0x4600 (vreg_l7b_1p8)
#define THOR_KEYS_PPID_L16 0x14fu            // PM8550 L16B 0x4f00 (vreg_l16b_2p8)
static inline unsigned thor_keys_ppid(unsigned kind) {
    switch (kind) {
    case THOR_KEYS_PON: return THOR_KEYS_PPID_PON;
    case THOR_KEYS_GPIO6: return THOR_KEYS_PPID_GPIO6;
    case THOR_KEYS_L2: return THOR_KEYS_PPID_L2;
    case THOR_KEYS_L6: return THOR_KEYS_PPID_L6;
    case THOR_KEYS_L7: return THOR_KEYS_PPID_L7;
    case THOR_KEYS_L16: return THOR_KEYS_PPID_L16;
    default: return 0xfffu;
    }
}
// Registers read, per kind (the allow-list). PON/GPIO6: TYPE, SUBTYPE, RT_STS. LDO: TYPE, SUBTYPE, STATUS1, STATUS2, EN_CTL.
#define THOR_KEYS_RT_STS 0x10u
#define THOR_KEYS_KEY_NREAD 3u
#define THOR_KEYS_LDO_NREAD 5u
static const uint8_t thor_keys_key_regs[THOR_KEYS_KEY_NREAD] = {0x04, 0x05, 0x10};
static const uint8_t thor_keys_ldo_regs[THOR_KEYS_LDO_NREAD] = {0x04, 0x05, 0x08, 0x09, 0x46};
static inline int thor_keys_off_ok(unsigned kind, unsigned off) {
    if (kind == THOR_KEYS_PON || kind == THOR_KEYS_GPIO6) return off == 0x04u || off == 0x05u || off == THOR_KEYS_RT_STS;
    if (kind >= THOR_KEYS_L2 && kind < THOR_KEYS_PERIPHS) return off == 0x04u || off == 0x05u || off == 0x08u || off == 0x09u || off == 0x46u;
    return 0;
}
// The one arbiter store ThorKeys makes: the command word of EE 0's observer channel of apid. Admitted only for an extended single-byte
// read (opcode READL, byte count 0, no other field) of an allow-listed offset of kind, when the APID is below the arbiter's count, the
// APID map word read back for it names kind's PPID, and its cnfg owner (bits 2:0) is EE 0.
static inline int thor_keys_read_ok(unsigned kind, unsigned apid, unsigned apids, uint32_t map, uint32_t owner, uint32_t cmd) {
    if (kind >= THOR_KEYS_PERIPHS || apids > THOR_FAN_ARB_MAX_APIDS || apid >= apids) return 0;
    if (thor_fan_map_ppid(map) != thor_keys_ppid(kind) || (owner & 7u) != THOR_FAN_ARB_EE) return 0;
    if ((cmd >> 27) != THOR_FAN_ARB_OP_READL || (cmd & 0x07fff00fu) != 0) return 0;
    return thor_keys_off_ok(kind, (cmd >> 4) & 0xffu);
}
// The arbiter windows ThorKeys may ask thor_fan_arb_phys for: core (0), cnfg (1), obsrvr (2). Never chnls (3).
static inline int thor_keys_win_ok(unsigned which) {return which <= 2u;}

// ---- Keys ----
enum {THOR_KEYS_KPWR, THOR_KEYS_KUP, THOR_KEYS_KDN, THOR_KEYS_NKEYS};
#define THOR_KEYS_PON_PWR 0x80u               // PW gen3 KPDPWR_N_SET
#define THOR_KEYS_PON_RESIN 0x40u             // PW gen3 RESIN_N_SET (volume down)
#define THOR_KEYS_GPIO_IN 0x01u               // PCG RT_STS bit 0; volume up is active low
// Pressed state of key from the RT_STS bytes (pon, gpio).
static inline int thor_keys_pressed(unsigned key, unsigned pon, unsigned gpio) {
    if (key == THOR_KEYS_KPWR) return (pon & THOR_KEYS_PON_PWR) != 0;
    if (key == THOR_KEYS_KDN) return (pon & THOR_KEYS_PON_RESIN) != 0;
    if (key == THOR_KEYS_KUP) return (gpio & THOR_KEYS_GPIO_IN) == 0;
    return 0;
}
// Report 2 bits of NativeHidInput (descriptor Consumer 0x40 Menu, 0x30 Power, 0xE9 Volume Increment, 0xEA Volume Decrement; its
// buttonsAction keeps mask & 0xe): ButtonProbe.cpp kReportPower / kReportVolumeUp / kReportVolumeDown.
#define THOR_KEYS_HID_POWER (1u << 1)
#define THOR_KEYS_HID_VOLUP (1u << 2)
#define THOR_KEYS_HID_VOLDN (1u << 3)
static inline uint32_t thor_keys_hid_bit(unsigned key) {
    return key == THOR_KEYS_KPWR ? THOR_KEYS_HID_POWER : key == THOR_KEYS_KUP ? THOR_KEYS_HID_VOLUP : key == THOR_KEYS_KDN ? THOR_KEYS_HID_VOLDN : 0u;
}
#define THOR_KEYS_POLL_MS 20u
#define THOR_KEYS_DEBOUNCE 2u                 // equal samples in a row that make a state
#define THOR_KEYS_LONG_MS 1000u               // power held this long or longer: a long press, never published
#define THOR_KEYS_VOL_PRESS_MS 100u           // a published volume press
#define THOR_KEYS_PWR_PRESS_MS 500u           // a published power press: past loginwindow's 0.35 s debounce, below its 1.5 s dialog
                                              // (AppleARMBacklight.cpp kPressMs, S9U syssleep1)
// Debounce of one key: raw edges counted on every change between consecutive good samples; a state change needs THOR_KEYS_DEBOUNCE equal
// samples in a row. The first stable state counts nothing (it may be a key held at start).
struct thor_keys_db {int last; unsigned same; int state; uint32_t edges, presses, releases;};
static inline void thor_keys_db_init(struct thor_keys_db *d) {d->last = -1; d->same = 0; d->state = -1; d->edges = 0; d->presses = 0; d->releases = 0;}
enum {THOR_KEYS_EV_NONE, THOR_KEYS_EV_PRESS, THOR_KEYS_EV_RELEASE};
// One sample (pressed 0/1). Sets *raw_edge when the level differs from the previous sample. Returns the debounced event.
static inline int thor_keys_db_sample(struct thor_keys_db *d, int pressed, int *raw_edge) {
    const int p = pressed ? 1 : 0;
    *raw_edge = d->last >= 0 && p != d->last;
    if (*raw_edge) ++d->edges;
    d->same = p == d->last ? d->same + 1u : 1u;
    d->last = p;
    if (d->same < THOR_KEYS_DEBOUNCE || p == d->state) return THOR_KEYS_EV_NONE;
    const int before = d->state;
    d->state = p;
    if (before < 0) return THOR_KEYS_EV_NONE;
    if (p) {++d->presses; return THOR_KEYS_EV_PRESS;}
    ++d->releases;
    return THOR_KEYS_EV_RELEASE;
}
// The power key: a short press (debounced press, then release less than THOR_KEYS_LONG_MS later) is the only power event that may be
// published, and only at its release. Returns 1 for a short press, 0 for a long one (or a release without a press seen).
struct thor_keys_pwr {int down; uint32_t down_ms, shorts, longs, hold_max_ms;};
static inline void thor_keys_pwr_init(struct thor_keys_pwr *p) {p->down = 0; p->down_ms = 0; p->shorts = 0; p->longs = 0; p->hold_max_ms = 0;}
static inline void thor_keys_pwr_press(struct thor_keys_pwr *p, uint32_t ms) {p->down = 1; p->down_ms = ms;}
static inline int thor_keys_pwr_release(struct thor_keys_pwr *p, uint32_t ms) {
    if (!p->down) return 0;
    p->down = 0;
    const uint32_t held = ms - p->down_ms;
    if (held > p->hold_max_ms) p->hold_max_ms = held;
    if (held < THOR_KEYS_LONG_MS) {++p->shorts; return 1;}
    ++p->longs;
    return 0;
}
// What thor-keys=mode publishes for a debounced event: a HID mask (0 nothing) and the press length.
static inline uint32_t thor_keys_publish(unsigned mode, unsigned key, int ev, int pwr_short, uint32_t *ms) {
    *ms = 0;
    if (mode != 2u) return 0;
    if ((key == THOR_KEYS_KUP || key == THOR_KEYS_KDN) && ev == THOR_KEYS_EV_PRESS) {*ms = THOR_KEYS_VOL_PRESS_MS; return thor_keys_hid_bit(key);}
    if (key == THOR_KEYS_KPWR && ev == THOR_KEYS_EV_RELEASE && pwr_short) {*ms = THOR_KEYS_PWR_PRESS_MS; return THOR_KEYS_HID_POWER;}
    return 0;
}
// Edge log entry: key << 30 | pressed << 29 | uptime ms (29 bits).
static inline uint32_t thor_keys_edge_pack(unsigned key, int pressed, uint32_t ms) {return (key & 3u) << 30 | (pressed ? 1u : 0u) << 29 | (ms & 0x1fffffffu);}
static inline char thor_keys_key_letter(unsigned key) {return key == THOR_KEYS_KPWR ? 'P' : key == THOR_KEYS_KUP ? 'U' : key == THOR_KEYS_KDN ? 'D' : '?';}

// ---- Lid snapshot (Q4) ----
#define THOR_KEYS_LID_PIN 17u                 // DT hall lid, active low; read only (CTL, IO)
#define THOR_KEYS_LID_AT_MS 30000u

// ---- native_thor_keys[] layout ([thor keys] rows; BootLog.c, tag "thor keys" in log_tags under LogPower) ----
#define THOR_KEYS_EDGES 8u
#define THOR_KEYS_BYTE_NONE 0x200u            // a register word not read (or refused before the read)
enum {
    TK_STATE,       // 0 never ran; 1 thread started; 2 polling; negative: stopped at that step
    TK_MODE, TK_T_MS, TK_ERR,
    TK_VER, TK_APIDS,
    TK_APID,        // THOR_KEYS_PERIPHS: APID per kind (-1 none)
    TK_MAP = TK_APID + THOR_KEYS_PERIPHS, TK_OWNER = TK_MAP + THOR_KEYS_PERIPHS, TK_NMAP = TK_OWNER + THOR_KEYS_PERIPHS,
    TK_SID1_MAP = TK_NMAP + THOR_KEYS_PERIPHS,   // bit n: PPID 0x140 + n has an APID map entry (arbiter core reads only)
    TK_SID1_EE0,    // bit n: ... and the chosen APID's cnfg owner is EE 0
    TK_RAW,         // 6 words: PON 04 05 10, GPIO6 04 05 10 at start (byte, 0x100 | rc failed, 0x200 not read)
    TK_POLLS = TK_RAW + 2 * THOR_KEYS_KEY_NREAD, TK_RERR, TK_RERR_LAST, TK_REFUSED, TK_GAP_MAX,
    TK_DB,          // per key (P, U, D): edges, presses, releases, state now (-1 unknown)
    TK_PSHORT = TK_DB + 4 * THOR_KEYS_NKEYS, TK_PLONG, TK_PHOLD,
    TK_EN, TK_EDGE, // THOR_KEYS_EDGES packed edges (the first ones)
    TK_HPUB = TK_EDGE + THOR_KEYS_EDGES, TK_HFAIL, TK_HDROP, TK_HSPAWN, TK_HINFL, TK_HKEY,   // TK_HKEY: 3 per-key published counts
    TK_LID_T = TK_HKEY + THOR_KEYS_NKEYS,   // uptime ms of the lid snapshot (0 not yet)
    TK_LDO,         // 4 x THOR_KEYS_LDO_NREAD words (L2, L6, L7, L16)
    TK_T17_CTL = TK_LDO + 4 * THOR_KEYS_LDO_NREAD, TK_T17_IO,
    TK_WORDS
};
#define THOR_KEYS_WORDS 128u
// Rows (BootLog.c). S: mode, state, start ms, stopped step, arbiter version, APID count, polls, read errors, last error rc, refused reads,
// longest gap between polls (ms). A: PON / GPIO6 APID, map word, cnfg owner, mappings; sid1 = PPIDs 0x140..0x15f mapped (bit n), ee0 =
// those whose chosen APID is EE 0's. AL: the four LDOs' APID/owner/mappings. R: PON and GPIO6 TYPE, SUBTYPE, RT_STS at start. K: per key
// raw edges / debounced presses / releases / state now; power short and long presses and the longest hold (ms). E: the first 8 raw edges
// (key P power, U up, D down; + pressed, - released; uptime ms). H (thor-keys=2): HID presses sent / sink refused / dropped (4 in flight)
// / thread failures / most in flight; per key. L: the lid snapshot, each LDO's 04 05 08 09 46 (1xx read failed, 200 not read), TLMM 17
// CTL/IO.
#define THOR_KEYS_S_FMT "[thor keys] S mode=%u st=%d t=%u err=%d ver=%x apids=%u polls=%u rerr=%u last=%x ref=%u gap=%u"
#define THOR_KEYS_A_FMT "[thor keys] A pon %d map=%x own=%x n=%u gpio %d map=%x own=%x n=%u sid1=%x ee0=%x"
#define THOR_KEYS_AL_FMT "[thor keys] AL l2 %d/%x/%u l6 %d/%x/%u l7 %d/%x/%u l16 %d/%x/%u"
#define THOR_KEYS_R_FMT "[thor keys] R pon 04=%x 05=%x 10=%x gpio6 04=%x 05=%x 10=%x"
#define THOR_KEYS_K_FMT "[thor keys] K pwr %u/%u/%u/%d up %u/%u/%u/%d dn %u/%u/%u/%d short=%u long=%u hold=%u"
#define THOR_KEYS_E_HEAD "[thor keys] E n=%u:"
#define THOR_KEYS_E_ITEM " %c%c@%u"
#define THOR_KEYS_H_FMT "[thor keys] H pub=%u fail=%u drop=%u spawn=%u infl=%u pwr=%u up=%u dn=%u"
#define THOR_KEYS_L_FMT "[thor keys] L t=%u l2 %x %x %x %x %x l6 %x %x %x %x %x l7 %x %x %x %x %x l16 %x %x %x %x %x t17 %x/%x"
#define THOR_KEYS_REG_PRINT(v) ((v) & 0x3ffu)   // a register word as printed: byte, 1xx failed, 200 not read
#endif
