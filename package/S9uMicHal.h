// SPDX-License-Identifier: BSD-2-Clause-Patent
// mic2b (B4b138, mac-gpu/mic1/NOTES.md 18): the HAL plug-in's Microphone counters, on the control page's spare diag bytes between the end
// of ShengAudioDiag (2048 + 416) and the property trace (SHENG_AUDIO_TRACE_OFFSET 2560). The plug-in writes them (only once it is
// connected: the page is mapped by connectService), the kernel reads them for kern.s9u_michal. Counters and status codes only: no sample,
// no pointer, no name. Both sides include this header; the page is zeroed when the service creates it (AdspProbe.cpp ausBuffers).
#ifndef S9U_MIC_HAL_H
#define S9U_MIC_HAL_H
#include <stdint.h>
#include "ShengAudioAbi.h"
#define S9U_MICHAL_OFFSET 2464u
#define S9U_MICHAL_MAGIC 0x6d683262u   /* 'mh2b': the plug-in that writes these counters (mic2b) */
typedef struct {
    volatile uint32_t magic;
    volatile uint32_t starts, start_ok, start_fail;   /* micStartIO calls; returned 0; returned an error */
    volatile uint32_t conn_fail, last_step;           /* connectService failures seen by micStartIO; the last failing step: 1 connect, 2 no page / ring, 3 StartInput refused */
    volatile int32_t last_r;                          /* micStartIO's last result (OSStatus) */
    volatile uint32_t stops, reads, prop_fail;        /* micStopIO calls; micReadInput calls; Microphone property reads that failed */
    volatile uint32_t last_prop_sel, last_prop_obj;   /* the last failing property: selector, object << 24 | scope's first byte << 16 | low 16 bits of the error */
} S9uMicHal;
#ifdef __cplusplus
static_assert(sizeof(S9uMicHal) == 48, "S9uMicHal: 12 words (kern.s9u_michal reads 12)");
static_assert(SHENG_AUDIO_DIAG_OFFSET + sizeof(ShengAudioDiag) <= S9U_MICHAL_OFFSET, "S9uMicHal overlaps ShengAudioDiag");
static_assert(S9U_MICHAL_OFFSET + sizeof(S9uMicHal) <= SHENG_AUDIO_TRACE_OFFSET, "S9uMicHal overlaps the property trace");
#else
_Static_assert(sizeof(S9uMicHal) == 48, "S9uMicHal: 12 words (kern.s9u_michal reads 12)");
_Static_assert(SHENG_AUDIO_DIAG_OFFSET + sizeof(ShengAudioDiag) <= S9U_MICHAL_OFFSET, "S9uMicHal overlaps ShengAudioDiag");
_Static_assert(S9U_MICHAL_OFFSET + sizeof(S9uMicHal) <= SHENG_AUDIO_TRACE_OFFSET, "S9uMicHal overlaps the property trace");
#endif
#endif
