/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* audio3 (B4b89, mac-gpu/audio3/NOTES.md): S9U pieces of the audio DSP bring-up that need no kernel: pure functions over callbacks, so
 * the same code runs in the kernel (AdspFirmware.c, AdspProbe.cpp) and in the host tests (audio3/test/fwtest.c on a dd copy of the
 * tablet's apnhlos partition, audio3/test/mut3.py).
 *  1. Reading the firmware partition in place. S9U keeps the DSP image split (image/adsp.b00..) on apnhlos, a FAT16 volume with 4096-byte
 *     sectors whose boot sector claims 81920 sectors (320 MiB) on a 150 MiB partition; FatVolume.c refuses a volume larger than the size
 *     it is given. s9u_fw_mount gives fat_mount the larger of the real and the claimed size, and s9u_fw_part_read, the only read callback,
 *     refuses every byte past the partition's real end, so no read can reach the next partition whatever the volume claims.
 *  2. The carve-outs are not kernel memory. Before anything is written, every page of the DSP's two reserved regions must lie outside the
 *     kernel window and outside every run of loader memory the kernel adopted (arm_vm_outside_range). Reads of two kernel tables only. */
#ifndef S9U_ADSP_H
#define S9U_ADSP_H
#include <stddef.h>
#include <stdint.h>
#include "FatVolume.h"
#ifdef __cplusplus
extern "C" {
#endif

/* ---- 1. the firmware partition ---- */
/* native_ufs_part_read's shape: 4096-byte blocks from lba of the LUN; returns nonzero on success. */
typedef int (*S9uBlockRead)(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst);
typedef struct {
    S9uBlockRead read;
    uint32_t lun;
    uint64_t first;   /* the partition's first block */
    uint64_t bytes;   /* the partition's real size: no byte at or past it is ever read */
    uint64_t cached;  /* block in block (UINT64_MAX: none) */
    uint8_t block[4096];
} S9uFwPart;

static inline int s9u_fw_in_part(uint64_t offset, uint64_t length, uint64_t bytes) {return offset <= bytes && length <= bytes - offset;}

/* FatRead callback over the partition: whole blocks straight into to, the ends through the one-block cache. 0 ok, 5 (EIO) refused. */
static inline int s9u_fw_part_read(void *context, uint64_t offset, void *to, size_t length)
{
    S9uFwPart *p = (S9uFwPart *)context;
    uint8_t *out = (uint8_t *)to;
    if (!s9u_fw_in_part(offset, length, p->bytes)) return 5;
    while (length) {
        const uint64_t lba = offset / 4096;
        const size_t within = (size_t)(offset % 4096);
        if (!within && length >= 4096) {
            const uint32_t n = length / 4096 > 256 ? 256 : (uint32_t)(length / 4096);
            if (!p->read(p->lun, p->first + lba, n, out)) return 5;
            out += (size_t)n * 4096; offset += (uint64_t)n * 4096; length -= (size_t)n * 4096;
            continue;
        }
        if (p->cached != lba) {
            p->cached = UINT64_MAX;
            if (!p->read(p->lun, p->first + lba, 1, p->block)) return 5;
            p->cached = lba;
        }
        const size_t take = 4096 - within < length ? 4096 - within : length;
        for (size_t i = 0; i < take; ++i) out[i] = p->block[within + i];
        out += take; offset += take; length -= take;
    }
    return 0;
}

/* The size handed to fat_mount: the boot sector's claimed size (sectors x bytes per sector) when it is a FAT boot sector claiming more than
 * the partition holds (at most 4 GiB), else the real size. */
static inline uint64_t s9u_fat_mount_size(const uint8_t *bs, size_t n, uint64_t real)
{
    if (n < 512 || bs[510] != 0x55 || bs[511] != 0xaa) return real;
    const uint32_t bps = (uint32_t)bs[11] | (uint32_t)bs[12] << 8;
    const uint32_t t16 = (uint32_t)bs[19] | (uint32_t)bs[20] << 8;
    const uint32_t t32 = (uint32_t)bs[32] | (uint32_t)bs[33] << 8 | (uint32_t)bs[34] << 16 | (uint32_t)bs[35] << 24;
    const uint64_t claimed = (uint64_t)(t16 ? t16 : t32) * bps;
    return claimed > real && claimed <= (1ull << 32) ? claimed : real;
}

/* Mounts the partition's FAT volume. Returns fat_mount's result; *claimed gets the size handed to it. */
static inline int s9u_fw_mount(FatVolume *v, S9uFwPart *p, uint64_t *claimed)
{
    uint8_t bs[512];
    p->cached = UINT64_MAX;
    if (s9u_fw_part_read(p, 0, bs, sizeof bs)) return FatReadError;
    const uint64_t size = s9u_fat_mount_size(bs, sizeof bs, p->bytes);
    if (claimed) *claimed = size;
    return fat_mount(v, size, s9u_fw_part_read, p);
}

/* ---- 2. the carve-outs against the kernel's memory ---- */
#define S9U_ADSP_DTB_BASE 0x9e980000ull
#define S9U_ADSP_DTB_SIZE 0x80000ull
#define S9U_ADSP_BASE 0x9ea00000ull
#define S9U_ADSP_SIZE 0x59b4000ull   /* S9U DT adspslpi; the reference board's 0x4680000 is too small for this image (span 0x59b4000) */
enum {S9U_ADSP_MEM_WIN_DTB = 1, S9U_ADSP_MEM_WIN_DSP = 2, S9U_ADSP_MEM_RUN_DTB = 4, S9U_ADSP_MEM_RUN_DSP = 8, S9U_ADSP_MEM_NO_WIN = 16};
typedef int (*S9uOutsideRange)(unsigned index, uint64_t *base, uint64_t *end);   /* arm_vm_outside_range: 0 past the last run */
static inline int s9u_overlap(uint64_t a, uint64_t asize, uint64_t b, uint64_t bsize) {return a < b + bsize && b < a + asize;}
/* 0: both regions clear of the window [win, win + win_size) and of every outside run; else the S9U_ADSP_MEM_* bits that failed.
 * *runs gets the number of runs read (at most 64). A window of size 0 is refused (nothing to compare against). */
static inline uint32_t s9u_adsp_mem_check(uint64_t win, uint64_t win_size, S9uOutsideRange outside, unsigned *runs)
{
    uint32_t bad = 0;
    unsigned i = 0;
    if (!win_size) bad |= S9U_ADSP_MEM_NO_WIN;
    if (s9u_overlap(win, win_size, S9U_ADSP_DTB_BASE, S9U_ADSP_DTB_SIZE)) bad |= S9U_ADSP_MEM_WIN_DTB;
    if (s9u_overlap(win, win_size, S9U_ADSP_BASE, S9U_ADSP_SIZE)) bad |= S9U_ADSP_MEM_WIN_DSP;
    uint64_t base = 0, end = 0;
    for (; outside && i < 64 && outside(i, &base, &end); ++i) {
        if (end <= base) continue;
        if (s9u_overlap(base, end - base, S9U_ADSP_DTB_BASE, S9U_ADSP_DTB_SIZE)) bad |= S9U_ADSP_MEM_RUN_DTB;
        if (s9u_overlap(base, end - base, S9U_ADSP_BASE, S9U_ADSP_SIZE)) bad |= S9U_ADSP_MEM_RUN_DSP;
    }
    if (runs) *runs = i;
    return bad;
}

#ifdef __cplusplus
}
#endif
#endif
