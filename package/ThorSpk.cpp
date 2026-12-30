// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor speakers: the kernel side of ThorSpkHw.h. Linked in a start build only, reached only from ThorAud.cpp with thor-aud=6..9.
//   thor-aud=9   reads clock, serial engine and pins once and reports them ([thor spk] G P E). Every window is mapped read-only.
//   thor-aud=6..8 the amplifiers' operations for ThorAudCore.h ([thor spk] L A G P E).
// The amplifiers' file comes from the Data addon. Another size or SHA-256, or no file: the speakers stay off.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/crypto/sha2.h>
#include "ThorSpkHw.h"
#include "ThorBtm.h"
#include "ThorBatt.h"

extern const char kAmpFile[];
const char kAmpFile[] = "/private/var/ngpu/firmware/qcom/sm8550/thor/aw883xx_acf.bin";

extern "C" {
volatile uint32_t native_thor_spk[TSPK_WORDS];
int thor_spk_survey(void);
void thor_spk_survey_lpi(void);
const ThorSpkOps *thor_spk_prepare(unsigned level, unsigned vol = 0);
extern volatile uint32_t native_thor_btm[THOR_BTM_WORDS] __attribute__((weak_import));    // ThorBtm.cpp, read only here
extern volatile uint32_t native_thor_batt[TBAT_WORDS] __attribute__((weak_import));       // ThorBattery.cpp, read only here
bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set);           // Sm8550Gcc.c, under the GCC lock
int sheng_fw_open(const char *path, void **handle, uint64_t *size);                       // AdspFirmware.c
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void sheng_fw_close(void *handle);
}
namespace {
constexpr uint8_t kAmpSha[32] = {0xec, 0xb5, 0x41, 0x90, 0x11, 0x07, 0x8e, 0x91, 0x78, 0xd2, 0x59, 0x63, 0xed, 0x78, 0x80, 0x03,
                                 0xc1, 0x1c, 0x2c, 0x5b, 0x12, 0xcb, 0xcf, 0xaa, 0x8a, 0x98, 0xce, 0x7e, 0xff, 0x30, 0x28, 0xaf};
ThorSpk gS;
volatile uint8_t *gVa[TSK_WINDOWS];
uint32_t spkRd(void *, unsigned w, uint32_t off) {return *reinterpret_cast<volatile uint32_t *>(gVa[w] + off);}
void spkWr(void *, unsigned w, uint32_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(gVa[w] + off) = v;
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}
void spkUs(void *, uint32_t us) {if (us <= 100) IODelay(us); else IOSleep((us + 999) / 1000);}
int spkVote(void *, uint32_t bits) {return sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(gVa[TSK_VOTE] + TSK_VOTE_AT), 0, bits) ? 0 : -1;}
int spkSettled(void *) {   // as thor_wcn_btm_over: never asked for, stopped, or past its last vote
    if (!&native_thor_btm) return 1;
    for (unsigned i = 0;; ++i) {
        const int32_t st = static_cast<int32_t>(native_thor_btm[TB_STATE]);
        const uint32_t mode = native_thor_btm[TB_MODE];
        if (st < 0 || st >= 3 || (!st && !mode) || (st == 2 && mode == 1u)) return 1;
        if (i == 600) return 0;   // its thread sleeps until 30 s after the start of the kernel
        IOSleep(100);
    }
}
bool mapAll(IOOptionBits extra) {   // the mappings stay
    for (unsigned w = 0; w < TSK_WINDOWS; ++w) {
        IODeviceMemory *memory = IODeviceMemory::withRange(thor_spk_windows[w], 0x1000);
        IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | (w == TSK_S2 || w == TSK_HALT ? static_cast<IOOptionBits>(kIOMapReadOnly) : extra)) : nullptr;
        if (memory) memory->release();
        if (!map) return false;
        gVa[w] = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
    }
    return true;
}
// 0, or -1 no file (yet), -2 size, -3 read, -4 SHA-256, -5 memory, -6 contents. The buffer stays: the DSP data is sent from it.
int readFile() {
    void *file = nullptr;
    uint64_t size = 0;
    if (sheng_fw_open(kAmpFile, &file, &size)) return -1;
    uint8_t *data = nullptr;
    int rc = size != TSA_BYTES ? -2 : (data = static_cast<uint8_t *>(IOMallocData(TSA_BYTES))) ? 0 : -5;
    if (!rc && sheng_fw_read(file, 0, data, TSA_BYTES)) rc = -3;
    sheng_fw_close(file);
    if (!rc) {
        SHA256_CTX ctx;
        uint8_t digest[32], differ = 0;
        SHA256_Init(&ctx); SHA256_Update(&ctx, data, TSA_BYTES); SHA256_Final(digest, &ctx);
        for (unsigned i = 0; i < 32; ++i) differ |= static_cast<uint8_t>(digest[i] ^ kAmpSha[i]);
        if (differ) rc = -4;
    }
    for (unsigned i = 0; i < 2 && !rc; ++i) {
        const int r = thor_spk_acf(data, TSA_BYTES, i, &gS.side[i]);
        gS.k[TSPK_ACF] = static_cast<uint32_t>(r);
        // 0x04 and 0x05 are stored from fixed lists; the file must agree with them.
        if (r || (gS.side[i].value[0x04] | TSK_HMUTE | TSK_DSPBY | TSK_AMPPD | TSK_PWDN) != TSK_CTL_OFF || (gS.side[i].value[0x05] & 0xfc00u) != 0x8000u) rc = -6;
    }
    if (rc && data) IOFreeData(data, TSA_BYTES);
    return rc;
}
int note(int e, unsigned stage) {
    volatile uint32_t *k = gS.k;
    k[TSPK_STAGE] = stage;
    k[TSPK_ERROR] = static_cast<uint32_t>(gS.error); k[TSPK_ERROR_AT] = gS.error_at; k[TSPK_ERROR_VALUE] = gS.error_value;
    k[TSPK_REFUSED] = gS.refused; k[TSPK_REF_LAST] = gS.refused_last; k[TSPK_TRANSFERS] = gS.transfers;
    return e;
}
int opLoad() {gS.k[TSPK_LOADS] = gS.k[TSPK_LOADS] + 1u; return note(tsk_load(&gS), 1);}
int opPins(int on) {return note(tsk_pins(&gS, on), on ? 2 : gS.latched ? 9 : 7);}
int opPower(void (*tick)(void *), void *c) {
    gS.io.tick = tick; gS.io.tick_c = c;
    const int e = tsk_power(&gS);
    gS.io.tick = nullptr;
    return note(e, 3);
}
int opUnmute() {gS.k[TSPK_UNMUTES] = gS.k[TSPK_UNMUTES] + 1u; return note(tsk_unmute(&gS), 4);}
int opRaise() {const int r = tsk_raise(&gS); (void)note(0, 5); return r;}
int opCheck() {
    if (&native_thor_batt) {   // the battery client shares the DSP session: when it lost its channel, sound ends
        const int32_t st = static_cast<int32_t>(native_thor_batt[TBAT_STATE]);
        if (st < 0 || st == 4) return note(tsk_err(&gS, TSK_E_BATTERY, 0, 0, static_cast<uint32_t>(st)), 5);
    }
    return note(tsk_check(&gS), 5);
}
void opDown(int fault) {
    gS.k[TSPK_DOWNS] = gS.k[TSPK_DOWNS] + 1u;
    (void)tsk_down(&gS);
    if (fault) gS.latched = 1;
    (void)note(0, fault ? 9 : 6);
}
void opIdle(void (*f)(void *), void *c) {gS.idle_c = c; gS.idle = f;}
const ThorSpkOps gSpkOps = {opLoad, opPins, opPower, opUnmute, opCheck, opDown, opRaise, opIdle};
}  // namespace

// Reads the file and maps the registers; nothing is stored in one. Null: the speakers stay off.
extern "C" const ThorSpkOps *thor_spk_prepare(unsigned level, unsigned vol) {
    gS.k = native_thor_spk;
    if (vol > THOR_SPK_VOL_LAST || (vol && level != TSK_LV_DSP)) return nullptr;
    gS.k[TSPK_LEVEL] = level;
    int rc = -1;
    for (unsigned i = 0; i < 60 && rc == -1; ++i) {if (i) IOSleep(1000); rc = readFile();}   // the Data addon is mounted during the start of macOS
    gS.k[TSPK_FILE] = static_cast<uint32_t>(rc ? rc : 1);
    if (rc) {(void)note(tsk_err(&gS, TSK_E_FILE, 0, 0, static_cast<uint32_t>(rc)), 0); return nullptr;}
    gS.io = {nullptr, spkRd, spkWr, spkUs, spkVote, spkSettled, nullptr, nullptr};
    if (!mapAll(0)) {gS.k[TSPK_STATE] = ~0u; return nullptr;}
    gS.k[TSPK_STATE] = 1;
    gS.level = level;
    gS.gain = TSK_VOL_MIN - thor_spk_volume(vol);
    gS.k[TSPK_VOL] = vol; gS.k[TSPK_CAP] = thor_spk_volume(vol);
    return &gSpkOps;
}

extern "C" int thor_spk_survey(void) {
    gS.k = native_thor_spk;
    gS.io = {nullptr, spkRd, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    if (!mapAll(kIOMapReadOnly)) {gS.k[TSPK_STATE] = ~0u; return -1;}
    gS.k[TSPK_STATE] = 1;
    tsk_survey(&gS);
    gS.k[TSPK_STATE] = 2;
    return 0;
}
extern "C" void thor_spk_survey_lpi(void) {tsk_survey_lpi(&gS);}
