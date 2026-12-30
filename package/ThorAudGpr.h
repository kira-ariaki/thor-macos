/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AYN Thor audio: every packet this port may send to the audio DSP on "adsp_apps", and the check sheng_adsp_send applies to them.
 * The check rebuilds the packet from its own token, address and handle and compares all bytes, so a packet that thor_aud_build cannot
 * produce does not pass. TAG_SPK_*: the speakers' I2S device (Primary MI2S) in place of the headphones, sent with thor-aud=6 and up only.
 * Graph numbers: AYNTechnologies/audioreach-topology SM8550-AYN.m4 (37be591). The volume, MFC and logging modules of that topology are
 * left out, as in the sheng graphs of ShengAudioReach.c: both ends run 48 kHz, 16 bit. Pure, header only. */
#ifndef THOR_AUD_GPR_H
#define THOR_AUD_GPR_H
#include <stdint.h>

#define THOR_AUD_PORT 0x2001u              /* our GPR port */
#define THOR_AUD_PRM_PORT 2u               /* PRM requests leave from the PRM client's port */
#define THOR_AUD_MAX 512u                  /* one GLINK intent */
#define THOR_AUD_PERIOD_FRAMES 480u        /* 10 ms at 48 kHz */
#define THOR_AUD_OUT_BYTES (THOR_AUD_PERIOD_FRAMES * 4u)   /* stereo, 16 bit */
#define THOR_AUD_IN_BYTES (THOR_AUD_PERIOD_FRAMES * 2u)    /* mono, 16 bit */
#define THOR_AUD_OUT_SLOTS 8u
#define THOR_AUD_IN_SLOTS 4u
#define THOR_AUD_IN_AT 0x4000u             /* capture slots start here in the shared buffer */
#define THOR_AUD_SHM_BYTES 0x8000u
#define THOR_AUD_MCLK_HZ 19200000u

enum {
    TAG_SPF,                                                       /* is the framework ready */
    TAG_MACRO_ON, TAG_MACRO_OFF, TAG_DCODEC_ON, TAG_DCODEC_OFF,    /* LPASS votes */
    TAG_TXCLK_ON, TAG_TXCLK_OFF, TAG_RXCLK_ON, TAG_RXCLK_OFF,
    TAG_MAP, TAG_UNMAP,
    TAG_OUT_OPEN_DEV, TAG_OUT_CFG_DEV, TAG_OUT_OPEN, TAG_OUT_CFG, TAG_OUT_CFG_SHM,
    TAG_OUT_PREPARE, TAG_OUT_START, TAG_OUT_STOP, TAG_OUT_CLOSE,
    TAG_IN_OPEN_DEV, TAG_IN_CFG_DEV, TAG_IN_OPEN, TAG_IN_CFG,
    TAG_IN_PREPARE, TAG_IN_START, TAG_IN_STOP, TAG_IN_CLOSE,
    TAG_WRITE, TAG_READ,
    TAG_BITCLK_ON, TAG_BITCLK_OFF, TAG_SPK_OPEN_DEV, TAG_SPK_CFG_DEV, TAG_SPK_OPEN, TAG_SPK_PREPARE, TAG_SPK_START, TAG_SPK_STOP, TAG_SPK_CLOSE,
    TAG_KINDS
};
enum {
    TAG_SG_OUT = 0x4002, TAG_SG_IN = 0x4003, TAG_SG_SPK = 0x4005, TAG_SG_HPH = 0x4006, TAG_SG_MIC = 0x4007,
    TAG_IID_WRSH = 0x6010, TAG_IID_DEC = 0x6011, TAG_IID_OCNV = 0x6012, TAG_IID_HPH = 0x6062, TAG_IID_SPK = 0x6051,
    TAG_IID_ICNV = 0x6022, TAG_IID_ENC = 0x6023, TAG_IID_RDSH = 0x6024, TAG_IID_MIC = 0x6070,
    TAG_CLK_I2S = 0x10d,                                           /* SEN_MI2S_IBIT, 48000 x 2 x 16 (dts) */
    TAG_CLK_TX = 0x30c, TAG_CLK_RX = 0x312                         /* q6prm.h TX_CORE_MCLK, RX_CORE_TX_MCLK (device tree index 0x40) */
};

typedef struct {uint8_t *p; uint32_t n;} ThorAudW;
static inline void tag_16(ThorAudW *w, uint32_t v) {if (w->n + 2u <= THOR_AUD_MAX) {w->p[w->n] = (uint8_t)v; w->p[w->n + 1] = (uint8_t)(v >> 8);} w->n += 2u;}
static inline void tag_32(ThorAudW *w, uint32_t v) {tag_16(w, v & 0xffffu); tag_16(w, v >> 16);}
static inline void tag_set(ThorAudW *w, uint32_t at, uint32_t v) {const uint32_t n = w->n; w->n = at; tag_32(w, v); w->n = n;}
static inline uint32_t tag_get(const uint8_t *p, uint32_t at) {
    return (uint32_t)p[at] | (uint32_t)p[at + 1] << 8 | (uint32_t)p[at + 2] << 16 | (uint32_t)p[at + 3] << 24;
}
static inline void tag_words(ThorAudW *w, const uint32_t *v, uint32_t n) {for (uint32_t i = 0; i < n; ++i) tag_32(w, v[i]);}
static inline uint32_t tag_param(ThorAudW *w, uint32_t iid, uint32_t id) {const uint32_t at = w->n; tag_32(w, iid); tag_32(w, id); tag_32(w, 0); tag_32(w, 0); return at;}
static inline void tag_end(ThorAudW *w, uint32_t at, int pad) {
    while (pad && ((w->n - at) & 7u)) tag_16(w, 0);
    tag_set(w, at + 8u, w->n - at - 16u);
}
static inline void tag_one(ThorAudW *w, uint32_t iid, uint32_t id, const uint32_t *v, uint32_t n) {
    const uint32_t at = tag_param(w, iid, id);
    tag_words(w, v, n);
    tag_end(w, at, 1);
}
/* one subgraph, one container; m: {module, instance, inputs, outputs}; l: {from, to} */
static inline void tag_open(ThorAudW *w, uint32_t sg, uint32_t dir, uint32_t scenario, uint32_t pos, const uint32_t (*m)[4], uint32_t nm,
                            const uint32_t (*l)[2], uint32_t nl) {
    const uint32_t s[12] = {1, sg, 3, 0x0800100Eu, 4, 2, 0x0800100Fu, 4, dir, 0x08001010u, 4, scenario};
    const uint32_t c[16] = {1, sg, 4, 0x08001011u, 8, 1, 0x0B001001u, 0x08001012u, 4, pos, 0x08001013u, 4, 8192, 0x08001014u, 4, 2};
    tag_one(w, 1, 0x08001001u, s, 12);
    tag_one(w, 1, 0x08001000u, c, 16);
    uint32_t at = tag_param(w, 1, 0x08001002u);
    tag_32(w, 1); tag_32(w, sg); tag_32(w, sg); tag_32(w, nm);
    for (uint32_t i = 0; i < nm; ++i) tag_words(w, m[i], 2);
    tag_end(w, at, 1);
    at = tag_param(w, 1, 0x08001003u);
    tag_32(w, nm);
    for (uint32_t i = 0; i < nm; ++i) {tag_32(w, m[i][1]); tag_32(w, 1); tag_32(w, 0x08001015u); tag_32(w, 8); tag_32(w, m[i][2]); tag_32(w, m[i][3]);}
    tag_end(w, at, 1);
    at = tag_param(w, 1, 0x08001004u);
    tag_32(w, nl);
    for (uint32_t i = 0; i < nl; ++i) {tag_32(w, l[i][0]); tag_32(w, 1); tag_32(w, l[i][1]); tag_32(w, 2);}
    tag_end(w, at, 1);
}
static inline void tag_dma(ThorAudW *w, uint32_t iid, uint32_t channels, uint32_t index) {
    const uint32_t mf[3] = {48000, 16u | channels << 16, 1}, one = 1, intf[3] = {1, index, (1u << channels) - 1u}, zero = 0;   /* LPAIF RXTX */
    tag_one(w, iid, 0x08001017u, mf, 3);
    tag_one(w, iid, 0x08001018u, &one, 1);
    tag_one(w, iid, 0x08001063u, intf, 3);
    tag_one(w, iid, 0x08001176u, &zero, 1);
}
static inline void tag_pcm(ThorAudW *w, uint32_t iid, uint32_t channels, uint32_t interleaving) {
    const uint32_t at = tag_param(w, iid, 0x08001008u);
    tag_32(w, 1); tag_32(w, 0x09001000u); tag_32(w, 20);
    tag_16(w, 16); tag_16(w, 1); tag_16(w, 16); tag_16(w, 15); tag_16(w, 1); tag_16(w, interleaving); tag_16(w, 0); tag_16(w, channels);
    tag_16(w, channels == 2 ? 0x0201u : 1u);
    tag_end(w, at, 1);
}
static inline int tag_is_prm(unsigned kind) {return (kind >= TAG_MACRO_ON && kind <= TAG_RXCLK_OFF) || kind == TAG_BITCLK_ON || kind == TAG_BITCLK_OFF;}
static inline uint32_t tag_opcode(unsigned kind) {
    switch (kind) {
    case TAG_SPF: return 0x01001021u;
    case TAG_MACRO_ON: case TAG_DCODEC_ON: case TAG_TXCLK_ON: case TAG_RXCLK_ON: case TAG_BITCLK_ON: return 0x0100100Fu;
    case TAG_MACRO_OFF: case TAG_DCODEC_OFF: case TAG_TXCLK_OFF: case TAG_RXCLK_OFF: case TAG_BITCLK_OFF: return 0x01001010u;
    case TAG_MAP: return 0x0100100Cu;
    case TAG_UNMAP: return 0x0100100Du;
    case TAG_OUT_OPEN_DEV: case TAG_OUT_OPEN: case TAG_IN_OPEN_DEV: case TAG_IN_OPEN: case TAG_SPK_OPEN_DEV: case TAG_SPK_OPEN: return 0x01001000u;
    case TAG_OUT_PREPARE: case TAG_IN_PREPARE: case TAG_SPK_PREPARE: return 0x01001001u;
    case TAG_OUT_START: case TAG_IN_START: case TAG_SPK_START: return 0x01001002u;
    case TAG_OUT_STOP: case TAG_IN_STOP: case TAG_SPK_STOP: return 0x01001003u;
    case TAG_OUT_CLOSE: case TAG_IN_CLOSE: case TAG_SPK_CLOSE: return 0x01001004u;
    case TAG_WRITE: return 0x0400100Au;
    case TAG_READ: return 0x0400100Bu;
    default: return 0x01001006u;
    }
}
static inline uint32_t tag_dst(unsigned kind) {
    return tag_is_prm(kind) ? 2u : kind == TAG_WRITE || kind == TAG_OUT_CFG_SHM ? (uint32_t)TAG_IID_WRSH : kind == TAG_READ ? (uint32_t)TAG_IID_RDSH : 1u;
}
/* The shared buffer lies below 4 GiB; the DSP's address carries its stream id 1 above bit 32. */
static inline int tag_base_ok(uint64_t base) {return (base >> 32) == 1u && !(base & 4095u) && (uint32_t)base && (uint32_t)base <= 0u - THOR_AUD_SHM_BYTES;}
static inline int tag_slot_ok(unsigned kind, uint64_t address) {
    const uint32_t in = (uint32_t)address & (THOR_AUD_SHM_BYTES - 1u), from = kind == TAG_READ ? THOR_AUD_IN_AT : 0u;
    const uint32_t bytes = kind == TAG_READ ? THOR_AUD_IN_BYTES : THOR_AUD_OUT_BYTES;
    return (address >> 32) == 1u && in >= from && !((in - from) % bytes) && (in - from) / bytes < (kind == TAG_READ ? THOR_AUD_IN_SLOTS : THOR_AUD_OUT_SLOTS);
}
/* out: THOR_AUD_MAX bytes. address: the DSP address (TAG_MAP: the buffer, aligned to its size; TAG_WRITE / TAG_READ: a slot), handle: the
 * map's. Returns the size, or 0 when an argument is not allowed. */
static inline uint32_t thor_aud_build(uint8_t *out, unsigned kind, uint32_t token, uint64_t address, uint32_t handle) {
    static const uint32_t hph[1][4] = {{0x07001023u, TAG_IID_HPH, 1, 0}}, mic[1][4] = {{0x07001024u, TAG_IID_MIC, 0, 1}}, spk[1][4] = {{0x0700100Au, TAG_IID_SPK, 1, 0}};
    static const uint32_t play[3][4] = {{0x07001000u, TAG_IID_WRSH, 0, 1}, {0x07001005u, TAG_IID_DEC, 1, 1}, {0x07001003u, TAG_IID_OCNV, 1, 1}};
    static const uint32_t rec[3][4] = {{0x07001003u, TAG_IID_ICNV, 1, 1}, {0x07001004u, TAG_IID_ENC, 1, 1}, {0x07001001u, TAG_IID_RDSH, 1, 0}};
    static const uint32_t playl[3][2] = {{TAG_IID_WRSH, TAG_IID_DEC}, {TAG_IID_DEC, TAG_IID_OCNV}, {TAG_IID_OCNV, TAG_IID_HPH}};
    static const uint32_t spkl[3][2] = {{TAG_IID_WRSH, TAG_IID_DEC}, {TAG_IID_DEC, TAG_IID_OCNV}, {TAG_IID_OCNV, TAG_IID_SPK}};
    static const uint32_t recl[3][2] = {{TAG_IID_MIC, TAG_IID_ICNV}, {TAG_IID_ICNV, TAG_IID_ENC}, {TAG_IID_ENC, TAG_IID_RDSH}};
    if (kind >= TAG_KINDS || !token) return 0;
    if (kind == TAG_MAP && (!tag_base_ok(address) || (address & (THOR_AUD_SHM_BYTES - 1u)))) return 0;
    if ((kind == TAG_WRITE || kind == TAG_READ) && !tag_slot_ok(kind, address)) return 0;
    if ((kind == TAG_WRITE || kind == TAG_READ || kind == TAG_UNMAP) && !handle) return 0;
    ThorAudW w = {out, 0};
    tag_32(&w, 0); tag_32(&w, 2u | 3u << 8); tag_32(&w, tag_is_prm(kind) ? THOR_AUD_PRM_PORT : THOR_AUD_PORT);
    tag_32(&w, tag_dst(kind)); tag_32(&w, token); tag_32(&w, tag_opcode(kind));
    if (kind == TAG_MAP) {
        tag_32(&w, 3u | 1u << 16); tag_32(&w, 0); tag_32(&w, (uint32_t)address); tag_32(&w, (uint32_t)(address >> 32)); tag_32(&w, THOR_AUD_SHM_BYTES);
        for (unsigned i = 0; i < 4; ++i) tag_32(&w, 0);
    } else if (kind == TAG_UNMAP) {
        tag_32(&w, handle);
        for (unsigned i = 0; i < 4; ++i) tag_32(&w, 0);
    } else if (kind == TAG_WRITE || kind == TAG_READ) {
        tag_32(&w, (uint32_t)address); tag_32(&w, (uint32_t)(address >> 32)); tag_32(&w, handle);
        tag_32(&w, kind == TAG_READ ? THOR_AUD_IN_BYTES : THOR_AUD_OUT_BYTES);
        for (unsigned i = 0; i < (kind == TAG_READ ? 4u : 7u); ++i) tag_32(&w, 0);
    } else if (kind != TAG_SPF) {
        const uint32_t cmd = w.n;
        for (unsigned i = 0; i < 4; ++i) tag_32(&w, 0);
        switch (kind) {
        case TAG_MACRO_ON: case TAG_MACRO_OFF: case TAG_DCODEC_ON: case TAG_DCODEC_OFF: {
            const uint32_t at = tag_param(&w, 2, 0x08001032u);
            tag_32(&w, kind <= TAG_MACRO_OFF ? 1 : 2);
            tag_end(&w, at, 0);
            break;
        }
        case TAG_TXCLK_ON: case TAG_TXCLK_OFF: case TAG_RXCLK_ON: case TAG_RXCLK_OFF: {
            const uint32_t at = tag_param(&w, 2, 0x0800102Cu);
            tag_32(&w, 1); tag_32(&w, kind <= TAG_TXCLK_OFF ? TAG_CLK_TX : TAG_CLK_RX);
            if (kind == TAG_TXCLK_ON || kind == TAG_RXCLK_ON) {tag_32(&w, THOR_AUD_MCLK_HZ); tag_32(&w, 1); tag_32(&w, 0);}
            tag_end(&w, at, 0);
            break;
        }
        case TAG_BITCLK_ON: case TAG_BITCLK_OFF: {
            const uint32_t at = tag_param(&w, 2, 0x0800102Cu);
            tag_32(&w, 1); tag_32(&w, TAG_CLK_I2S);
            if (kind == TAG_BITCLK_ON) {tag_32(&w, 1536000u); tag_32(&w, 1); tag_32(&w, 0);}
            tag_end(&w, at, 0);
            break;
        }
        case TAG_SPK_OPEN_DEV: tag_open(&w, TAG_SG_SPK, 1, 1, 1, spk, 1, 0, 0); break;
        case TAG_SPK_OPEN: tag_open(&w, TAG_SG_OUT, 2, 1, 1, play, 3, spkl, 3); break;
        case TAG_SPK_CFG_DEV: {   /* LPAIF_AUD, primary, SD0, word select from this side */
            const uint32_t intf[3] = {5, 0, 1u | 1u << 16}, mf[3] = {48000, 16u | 2u << 16, 1}, one = 1;
            tag_one(&w, TAG_IID_SPK, 0x08001019u, intf, 3);
            tag_one(&w, TAG_IID_SPK, 0x08001017u, mf, 3);
            tag_one(&w, TAG_IID_SPK, 0x08001018u, &one, 1);
            break;
        }
        case TAG_OUT_OPEN_DEV: tag_open(&w, TAG_SG_HPH, 1, 1, 1, hph, 1, 0, 0); break;
        case TAG_OUT_OPEN: tag_open(&w, TAG_SG_OUT, 2, 1, 1, play, 3, playl, 3); break;
        case TAG_IN_OPEN_DEV: tag_open(&w, TAG_SG_MIC, 1, 2, 4, mic, 1, 0, 0); break;
        case TAG_IN_OPEN: tag_open(&w, TAG_SG_IN, 1, 2, 4, rec, 3, recl, 3); break;
        case TAG_OUT_CFG_DEV: tag_dma(&w, TAG_IID_HPH, 2, 1); break;      /* CODEC_INTF_IDX_RX0 */
        case TAG_IN_CFG_DEV: tag_dma(&w, TAG_IID_MIC, 1, 4); break;       /* CODEC_INTF_IDX_TX3 */
        case TAG_OUT_CFG: tag_pcm(&w, TAG_IID_DEC, 2, 1); tag_pcm(&w, TAG_IID_OCNV, 2, 3); break;
        case TAG_IN_CFG: tag_pcm(&w, TAG_IID_ICNV, 1, 1); tag_pcm(&w, TAG_IID_ENC, 1, 1); break;
        case TAG_OUT_CFG_SHM: {
            const uint32_t at = tag_param(&w, TAG_IID_WRSH, 0x0800100Cu);
            tag_32(&w, 1); tag_32(&w, 0x09001000u); tag_32(&w, 36); tag_32(&w, 48000);
            tag_16(&w, 16); tag_16(&w, 1); tag_16(&w, 16); tag_16(&w, 15); tag_16(&w, 1); tag_16(&w, 2); tag_16(&w, 0x0201u);
            tag_end(&w, at, 1);
            break;
        }
        default: {   /* prepare, start, stop, close: both subgraphs in one command */
            const int s = kind >= TAG_SPK_PREPARE;
            const uint32_t v[3] = {2, s || kind <= TAG_OUT_CLOSE ? TAG_SG_OUT : TAG_SG_IN, s ? TAG_SG_SPK : kind <= TAG_OUT_CLOSE ? TAG_SG_HPH : TAG_SG_MIC};
            tag_one(&w, 1, 0x08001005u, v, 3);
        }
        }
        tag_set(&w, cmd + 12u, w.n - cmd - 16u);
    }
    if (w.n > THOR_AUD_MAX) return 0;
    tag_set(&w, 0, 6u << 4 | w.n << 8);
    return w.n;
}
/* The kind of a packet this file can build, or -1. */
static inline int thor_aud_kind(const uint8_t *m, uint32_t length) {
    if (!m || length < 24u || length > THOR_AUD_MAX) return -1;
    const uint32_t token = tag_get(m, 16), opcode = tag_get(m, 20);
    uint8_t mine[THOR_AUD_MAX];
    for (unsigned kind = 0; kind < TAG_KINDS; ++kind) {
        if (tag_opcode(kind) != opcode) continue;
        uint64_t address = 0;
        uint32_t handle = 0;
        if (kind == TAG_MAP && length >= 40u) address = tag_get(m, 32) | (uint64_t)tag_get(m, 36) << 32;
        if (kind == TAG_UNMAP && length >= 28u) handle = tag_get(m, 24);
        if ((kind == TAG_WRITE || kind == TAG_READ) && length >= 36u) {address = tag_get(m, 24) | (uint64_t)tag_get(m, 28) << 32; handle = tag_get(m, 32);}
        if (thor_aud_build(mine, kind, token, address, handle) != length) continue;
        uint32_t differ = 0;
        for (uint32_t i = 0; i < length; ++i) differ |= (uint32_t)(mine[i] ^ m[i]);
        if (!differ) return (int)kind;
    }
    return -1;
}
#endif
