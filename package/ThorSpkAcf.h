/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The amplifiers' configuration file (ACF) of the AYN Thor: parser with strict bounds. The file is read at run time and pinned by size and
 * SHA-256 (ThorSpk.cpp); none of its register tables or DSP data is in this source. Layout: Linux v6.18 aw88395_lib.c. Pure, header only. */
#ifndef THOR_SPK_ACF_H
#define THOR_SPK_ACF_H
#include <stdint.h>
#define TSA_BYTES 85704u
#define TSA_REGS 0x7eu
#define TSA_CFG_AT 0x9b00u
#define TSA_FW_AT 0x8980u
typedef struct {
    uint16_t value[TSA_REGS];
    uint8_t has[TSA_REGS];
    const uint8_t *cfg, *fw;           /* 16-bit words, low byte first; the wire takes the high byte first */
    uint32_t cfg_bytes, fw_bytes;
} ThorSpkSide;
static inline uint32_t tsa_16(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8;}
static inline uint32_t tsa_32(const uint8_t *p) {return tsa_16(p) | tsa_16(p + 2) << 16;}
/* One part: a 60-byte header {sum, version, type, _, data bytes ...} and its data. n: bytes of the part. */
static inline int tsa_part(const uint8_t *p, uint32_t n, ThorSpkSide *o, unsigned *seen) {
    if (n < 64u || tsa_32(p + 4) != 0x01000000u || tsa_32(p + 16) != n - 60u) return -1;
    uint32_t sum = 0;
    for (uint32_t i = 4; i < n; ++i) sum += p[i];
    if (sum != tsa_32(p)) return -2;
    const uint32_t type = tsa_32(p + 8), bytes = n - 60u;
    const uint8_t *d = p + 60;
    const unsigned bit = type == 0 ? 1u : type == 0x10u ? 2u : type == 0x21u ? 4u : type == 0x12u ? 8u : 0u;
    if (!bit || (*seen & bit)) return -3;
    *seen |= bit;
    if (type == 0) {
        const uint32_t count = tsa_32(d);
        if (!count || count > TSA_REGS || bytes != 4u + 4u * count) return -4;
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t reg = tsa_16(d + 4 + 4 * i);
            /* never: identity, status, interrupt status, the window into the chip's memory */
            if (reg >= TSA_REGS || reg < 3u || reg == 0x40u || reg == 0x41u || o->has[reg]) return -5;
            o->has[reg] = 1; o->value[reg] = (uint16_t)tsa_16(d + 6 + 4 * i);
        }
    } else if (type == 0x10u) {
        if (bytes <= 12u || (bytes & 3u) || bytes > 0x1000u || tsa_32(d) != TSA_CFG_AT || tsa_32(d + 8) != 4u || tsa_32(d + 4) != (bytes - 12u) / 4u) return -6;
        o->cfg = d + 12; o->cfg_bytes = bytes - 12u;
    } else if (type == 0x21u) {
        if (bytes <= 12u || (bytes & 3u) || bytes > 0x1000u || tsa_32(d + 4) != TSA_FW_AT || tsa_32(d + 8) != bytes - 12u) return -7;
        o->fw = d + 12; o->fw_bytes = bytes - 12u;
    }
    return 0;
}
/* side 0 left, 1 right; profile 0. 0, or why the file is not usable. */
static inline int thor_spk_acf(const uint8_t *f, uint32_t n, unsigned side, ThorSpkSide *o) {
    static const uint8_t need[] = {0x04, 0x05, 0x08, 0x16, 0x17, 0x18, 0x43, 0x44, 0x4a, 0x4b};
    for (uint32_t i = 0; i < sizeof *o; ++i) ((uint8_t *)o)[i] = 0;
    if (!f || side > 1 || n != TSA_BYTES || tsa_32(f) != 0x0a15f908u || tsa_32(f + 0x34) != 0x100u || tsa_32(f + 0x38) != 4u || tsa_32(f + 0x3c) != 0x50u) return -20;
    const uint8_t *e = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const uint8_t *d = f + 0x50 + 64 * i;
        if (tsa_16(d + 20) != side || tsa_16(d + 26) != 0) continue;
        if (e) return -21;
        e = d;
    }
    if (!e || tsa_32(e) != 2u || tsa_32(e + 28) != 7u) return -22;
    const uint32_t bytes = tsa_32(e + 32), at = tsa_32(e + 36);
    if (at < 0x150u || at > n || bytes > n - at || bytes < 96u) return -23;
    const uint8_t *b = f + at;
    if (tsa_32(b + 4) != 0x01000000u || tsa_32(b + 8) != 0x2000u || tsa_32(b + 16) != bytes - 60u || tsa_32(b + 60) != 4u) return -24;
    unsigned seen = 0;
    uint32_t next = 36;                    /* the parts follow the table without a gap */
    for (unsigned i = 0; i < 4; ++i) {
        const uint32_t off = tsa_32(b + 64 + 8 * i), len = tsa_32(b + 68 + 8 * i);
        if (off != next || off > bytes - 60u || len > bytes - 60u - off) return -25;
        const int r = tsa_part(b + 60 + off, len, o, &seen);
        if (r) return r;
        next = off + len;
    }
    if (next != bytes - 60u || (seen & 7u) != 7u) return -26;
    for (unsigned i = 0; i < sizeof need; ++i) if (!o->has[need[i]]) return -27;
    return 0;
}
#endif
