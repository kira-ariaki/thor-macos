// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorAudGpr.h and the adsp_apps branch of thor_adsp_send_ok (start build).
#include "../ThorAdsp.h"
#include "../ThorAudGpr.h"
#include "../ShengAudioReach.h"
#include <stdio.h>
#include <string.h>
#include <initializer_list>
static unsigned checks, failures;
#define CHECK(x) do {++checks; if (!(x)) {++failures; printf("FAIL %d: %s\n", __LINE__, #x);}} while (0)
static const uint64_t kBase = 0x1c1230000ull;
static uint64_t addressOf(unsigned k) {return k == TAG_MAP ? kBase : k == TAG_WRITE ? kBase + THOR_AUD_OUT_BYTES : k == TAG_READ ? kBase + THOR_AUD_IN_AT + THOR_AUD_IN_BYTES : 0;}
static void same(unsigned k, const uint8_t *ref, uint32_t n, const char *what) {
    uint8_t m[512];
    const uint32_t got = thor_aud_build(m, k, 7, addressOf(k), 9);
    CHECK(got == n && n && !memcmp(m, ref, n));
    if (got != n || memcmp(m, ref, n)) printf("  %s: %u against %u bytes\n", what, got, n);
}
int main() {
    uint8_t m[512], r[512];
    const char *const ch = "adsp_apps";
    const ArFormat stereo = {48000, 16, 2}, mono = {48000, 16, 1};
    // Against the encoder that already runs on the sheng and S9U DSPs, where it has the same packet.
    same(TAG_MACRO_ON, r, ar_prm_vote(r, 512, 2, 7, AR_HW_MACRO, 1), "macro on");
    same(TAG_MACRO_OFF, r, ar_prm_vote(r, 512, 2, 7, AR_HW_MACRO, 0), "macro off");
    same(TAG_DCODEC_ON, r, ar_prm_vote(r, 512, 2, 7, AR_HW_DCODEC, 1), "dcodec on");
    same(TAG_DCODEC_OFF, r, ar_prm_vote(r, 512, 2, 7, AR_HW_DCODEC, 0), "dcodec off");
    same(TAG_TXCLK_ON, r, ar_prm_clock(r, 512, 2, 7, 0x30c, 19200000), "tx clock");
    same(TAG_TXCLK_OFF, r, ar_prm_clock(r, 512, 2, 7, 0x30c, 0), "tx clock off");
    same(TAG_RXCLK_ON, r, ar_prm_clock(r, 512, 2, 7, 0x312, 19200000), "rx clock");
    same(TAG_RXCLK_OFF, r, ar_prm_clock(r, 512, 2, 7, 0x312, 0), "rx clock off");
    same(TAG_MAP, r, ar_map(r, 512, 0x2001, 7, kBase, THOR_AUD_SHM_BYTES), "map");
    same(TAG_UNMAP, r, ar_unmap(r, 512, 0x2001, 7, 9), "unmap");
    same(TAG_OUT_CFG, r, ar_config_playback_stream_ids(r, 512, 0x2001, 7, 0x6011, 0x6012, &stereo), "playback formats");
    same(TAG_OUT_CFG_SHM, r, ar_config_playback_shmem_id(r, 512, 0x2001, 7, 0x6010, &stereo), "playback endpoint");
    same(TAG_IN_CFG_DEV, r, ar_config_mic_device(r, 512, 0x2001, 7, &mono, 1), "mic device");
    same(TAG_IN_CFG, r, ar_config_capture_stream(r, 512, 0x2001, 7, &mono), "capture formats");
    same(TAG_WRITE, r, ar_write_endpoint(r, 512, 0x2001, 7, 0x6010, addressOf(TAG_WRITE), 9, THOR_AUD_OUT_BYTES), "write");
    same(TAG_READ, r, ar_read(r, 512, 0x2001, 7, addressOf(TAG_READ), 9, THOR_AUD_IN_BYTES), "read");
    const uint32_t out[2] = {0x4002, 0x4006}, in[2] = {0x4003, 0x4007}, op[4] = {AR_OP_GRAPH_PREPARE, AR_OP_GRAPH_START, AR_OP_GRAPH_STOP, AR_OP_GRAPH_CLOSE};
    for (unsigned i = 0; i < 4; ++i) {
        same(TAG_OUT_PREPARE + i, r, ar_graph_command_list(r, 512, 0x2001, 7, op[i], out, 2), "playback command");
        same(TAG_IN_PREPARE + i, r, ar_graph_command_list(r, 512, 0x2001, 7, op[i], in, 2), "capture command");
    }
    // The opens: the sheng packet with its numbers replaced by the Thor topology's.
    auto renumber = [&](uint32_t n, const uint32_t (*map)[2], unsigned count) {
        for (uint32_t at = 24; at + 4 <= n; at += 4) for (unsigned i = 0; i < count; ++i) if (tag_get(r, at) == map[i][0]) {
            for (unsigned b = 0; b < 4; ++b) r[at + b] = (uint8_t)(map[i][1] >> (8 * b));
            break;
        }
        return n;
    };
    const uint32_t mdev[][2] = {{0x4e07, 0x4007}}, mstr[][2] = {{0x4e03, 0x4003}};
    const uint32_t hdev[][2] = {{0x4005, 0x4006}, {AR_MOD_I2S_SINK, 0x07001023}, {0x6051, 0x6062}};
    const uint32_t hstr[][2] = {{0x4001, 0x4002}, {0x6001, 0x6010}, {0x6002, 0x6011}, {0x6003, 0x6012}, {0x6051, 0x6062}};
    same(TAG_IN_OPEN_DEV, r, renumber(ar_open_mic_device(r, 512, 0x2001, 7), mdev, 1), "mic open");
    same(TAG_IN_OPEN, r, renumber(ar_open_capture_stream(r, 512, 0x2001, 7), mstr, 1), "capture open");
    same(TAG_OUT_OPEN_DEV, r, renumber(ar_open_speaker_device(r, 512, 0x2001, 7), hdev, 3), "headphone open");
    same(TAG_OUT_OPEN, r, renumber(ar_open_playback_stream(r, 512, 0x2001, 7), hstr, 5), "playback open");
    // The speakers: the sheng I2S graph with the Thor's interface (LPAIF_AUD, primary, SD0), subgraphs and clock.
    const uint32_t sstr[][2] = {{0x4001, 0x4002}, {0x6001, 0x6010}, {0x6002, 0x6011}, {0x6003, 0x6012}}, spk[2] = {0x4002, 0x4005};
    same(TAG_BITCLK_ON, r, ar_prm_clock(r, 512, 2, 7, 0x10d, 1536000), "bit clock");
    same(TAG_BITCLK_OFF, r, ar_prm_clock(r, 512, 2, 7, 0x10d, 0), "bit clock off");
    same(TAG_SPK_OPEN_DEV, r, ar_open_speaker_device(r, 512, 0x2001, 7), "speaker open");
    same(TAG_SPK_OPEN, r, renumber(ar_open_playback_stream(r, 512, 0x2001, 7), sstr, 4), "speaker playback open");
    for (unsigned i = 0; i < 4; ++i) same(TAG_SPK_PREPARE + i, r, ar_graph_command_list(r, 512, 0x2001, 7, op[i], spk, 2), "speaker command");
    {
        const uint32_t n = ar_config_speaker_device(r, 512, 0x2001, 7, &stereo);
        CHECK(tag_get(r, 56) == 0 && tag_get(r, 60) == 1 && tag_get(r, 64) == 0x10002);
        r[56] = 5; r[60] = 0; r[64] = 1;
        same(TAG_SPK_CFG_DEV, r, n, "speaker device");
    }

    // The filter: each packet passes as built; any other bit or length does not. Free fields: token, handle, and the page of a mapped buffer or slot.
    unsigned longest = 0, flips = 0, passed = 0, siblings = 0;
    for (unsigned k = 0; k < TAG_KINDS; ++k) {
        const uint32_t n = thor_aud_build(m, k, 0x01020304, addressOf(k), 0x55);
        CHECK(n >= 24 && n <= 512 && thor_aud_kind(m, n) == (int)k && thor_adsp_send_ok(ch, m, n));
        if (n > longest) longest = n;
        for (uint32_t bit = 0; bit < 8 * n; ++bit) {
            const uint32_t at = bit / 32 * 4;
            m[bit / 8] ^= (uint8_t)(1u << (bit % 8));
            const int ok = thor_adsp_send_ok(ch, m, n);
            const bool data = k == TAG_WRITE || k == TAG_READ;
            const bool free = at == 16 || (k == TAG_UNMAP && at == 24) || (data && at == 32) || (at == 32 && k == TAG_MAP && bit % 32 >= 15) || (data && at == 24 && bit % 32 >= 15);
            ++flips; passed += ok != 0;
            // prepare, start and stop differ in one opcode bit: such a change is another whole command of the same two subgraphs
            const uint32_t now = tag_get(m, 20);
            const bool command = (k >= TAG_OUT_PREPARE && k <= TAG_OUT_STOP) || (k >= TAG_IN_PREPARE && k <= TAG_IN_STOP) || (k >= TAG_SPK_PREPARE && k <= TAG_SPK_STOP);
            const bool sibling = at == 20 && command && now >= AR_OP_GRAPH_PREPARE && now <= AR_OP_GRAPH_STOP;
            siblings += sibling;
            CHECK((ok != 0) == (free || sibling));
            m[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        }
        for (uint32_t l = 0; l <= 512; ++l) if (l != n) CHECK(!thor_adsp_send_ok(ch, m, l));
        CHECK(!thor_adsp_send_ok("PMIC_RTR_ADSP_APPS", m, n) && !thor_adsp_send_ok("adsp_apps1", m, n) && !thor_adsp_send_ok("fastrpcglink-apps-dsp", m, n));
        CHECK(!thor_aud_build(m, k, 0, addressOf(k), 0x55));
    }
    CHECK(siblings == 12);
    // Buffers: outside the 4 GiB window, unaligned, other slots.
    for (uint64_t a : {0ull, 0xc1230000ull, 0x2c1230000ull, 0x1c1231000ull, 0x1c1230004ull, 0x100000000ull}) CHECK(!thor_aud_build(m, TAG_MAP, 7, a, 0));
    unsigned slots = 0;
    for (uint32_t o = 0; o < THOR_AUD_SHM_BYTES; o += 4) for (unsigned k : {(unsigned)TAG_WRITE, (unsigned)TAG_READ}) slots += thor_aud_build(m, k, 7, kBase + o, 9) != 0;
    CHECK(slots == THOR_AUD_OUT_SLOTS + THOR_AUD_IN_SLOTS && THOR_AUD_OUT_SLOTS * THOR_AUD_OUT_BYTES <= THOR_AUD_IN_AT && THOR_AUD_IN_AT + THOR_AUD_IN_SLOTS * THOR_AUD_IN_BYTES <= THOR_AUD_SHM_BYTES);
    CHECK(!thor_aud_build(m, TAG_WRITE, 7, kBase, 0) && !thor_aud_build(m, TAG_UNMAP, 7, 0, 0) && !thor_aud_build(m, TAG_KINDS, 7, 0, 0));
    // The packets of the other ports: their I2S interface, their subgraph numbers.
    CHECK(!thor_adsp_send_ok(ch, r, ar_config_speaker_device(r, 512, 0x2001, 7, &stereo)));
    CHECK(!thor_adsp_send_ok(ch, r, ar_open_playback_stream(r, 512, 0x2001, 7)) && !thor_adsp_send_ok(ch, r, ar_graph_command(r, 512, 0x2001, 7, AR_OP_GRAPH_START, 0x4005)));
    printf("%u kinds, longest %u bytes, %u single bit changes, %u pass\n%s: %u checks, %u failures\n", (unsigned)TAG_KINDS, longest, flips, passed, failures ? "FAIL" : "PASS", checks, failures);
    return failures != 0;
}
