/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host model of the Thor's audio registers for thor_aud_hw_host.cpp and thor_aud_core_host.cpp: the windows of ThorAudHw.h, two SoundWire
 * masters with the devices measured on the Thor (RX bus: 0217:f002 as 1, the codec as 2; TX bus: the codec as 1), the codec's registers. */
#ifndef THOR_AUD_SIM_H
#define THOR_AUD_SIM_H
#include <map>
#include <vector>
#include <stdio.h>
#include <string.h>
#include "../ThorAudHw.h"
static unsigned long checks, failures;
#define CHECK(x) do {++checks; if (!(x)) {++failures; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x);}} while (0)
struct Sim {
    std::map<uint32_t, uint32_t> reg[TAH_WINDOWS];
    std::map<uint16_t, uint8_t> dev[2];       // RX device, codec through the TX device
    std::vector<uint32_t> fifo[2];
    int codec_at[2] = {2, 1};
    bool clocks = false;                      // an LPASS access without them stops the machine
    unsigned hangs = 0, writes = 0, commands = 0;
    int lose = -1;                            // the codec command (counted) that gets no answer
    uint64_t us = 0;
    std::vector<uint16_t> order;              // codec registers written
    uint8_t hph_max = 0;
    bool plug = false, event = false;         // the socket: a plug is in; the switch's latched report
    void socket() {if ((dev[1][0x3014] & 0x9d) == 0x9d && (dev[1][0x3015] & 1) && (dev[1][0x3120] & 0x80) && plug == !!(dev[1][0x3014] & 0x20)) event = true;}
    void insert(bool in) {if (in != plug) {plug = in; socket();}}
    bool loud = false;                        // the amplifier came on while its digital path was not muted
    Sim() {
        reg[TAH_VA][0xc0] = 0x02; reg[TAH_VA][0xc4] = 0x0f; reg[TAH_VA][0xc8] = 0x60;
        for (unsigned m = 0; m < 2; ++m) {
            auto &r = reg[m ? TAH_SWR_TX : TAH_SWR_RX];
            r[0] = 0x02000000; r[0x5064] = 1;
            r[0x1090] = m ? 1u << 2 : 1u << 2 | 1u << 4;
            if (!m) {r[0x538] = 0xf0170220; r[0x53c] = 0x0002;}
            const uint32_t d = (uint32_t)codec_at[m];
            r[0x530 + 8 * d] = 0x01170220u | (m ? 3 : 4); r[0x534 + 8 * d] = 0x000d;
        }
        for (uint16_t a : {0x30d3, 0x30d6}) dev[1][a] = 0x18;
    }
};
static uint32_t simRd(void *c, unsigned w, uint32_t off) {
    Sim &s = *(Sim *)c;
    if (w != TAH_TLMM && !s.clocks) {s.hangs++; return 0;}
    if (w == TAH_SWR_RX || w == TAH_SWR_TX) {
        auto &f = s.fifo[w == TAH_SWR_TX];
        if (off == 0x5050) return (uint32_t)f.size() << 16;
        if (off == 0x5040) {if (f.empty()) return 0; const uint32_t v = f.front(); f.erase(f.begin()); return v;}
    }
    uint32_t v = s.reg[w][off];
    if (w == TAH_TLMM && off == 4) v = (v & 2) | (v >> 1 & 1);
    return v;
}
static void simWr(void *c, unsigned w, uint32_t off, uint32_t v) {
    Sim &s = *(Sim *)c;
    s.writes++;
    if (w != TAH_TLMM && !s.clocks) {s.hangs++; return;}
    CHECK(tah_ok(w, off, v));
    if (w == TAH_SWR_RX || w == TAH_SWR_TX) {
        const unsigned m = w == TAH_SWR_TX;
        if (off == 0x308) {s.fifo[m].clear(); return;}
        if (off == 0x5020 || off == 0x5024) {
            const bool lost = (int)s.commands++ == s.lose || (int)(v >> 20 & 15) != s.codec_at[m];
            const uint16_t r = (uint16_t)v;
            if (m && r == 0x346e) s.dev[1][r] = s.event ? 0x10 : 0;
            if (off == 0x5024) {if (!lost) s.fifo[m].push_back((v >> 16 & 15) << 8 | s.dev[m][r]); return;}
            if (lost) return;
            s.dev[m][r] = (uint8_t)(v >> 24);
            if (m) s.order.push_back(r);
            if (m && r == 0x3471) s.event = false;
            if (m && r == 0x3014) s.socket();
            if (m && r == 0x3009) {
                const uint8_t on = s.dev[1][0x3009];
                s.hph_max |= on;
                if ((on & 0xc0) && (!(s.reg[TAH_RXM][0x400] & 0x10) || !(s.reg[TAH_RXM][0x4c0] & 0x10))) s.loud = true;
            }
            return;
        }
    }
    s.reg[w][off] = v;
}
static void simUs(void *c, uint32_t us) {((Sim *)c)->us += us;}
static inline ThorAudIo simIo(Sim *s) {ThorAudIo io = {s, simRd, simWr, simUs}; return io;}
static inline bool simQuiet(Sim &s) {return !(s.dev[1][0x3009] & 0xf0) && !(s.dev[1][0x3008] & 0xc0) && !(s.dev[1][0x3408] & 3);}
static inline bool simMicOff(Sim &s) {return !(s.dev[1][0x3023] & 0xc0) && !(s.dev[1][0x3025] & 0xc0) && !(s.dev[1][0x345d] & 8);}
#endif
