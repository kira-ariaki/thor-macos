/* mic2i (B4b152, mac-gpu/mic2/i/PLAN-B4b152.md 2, R4): the PRM hardware-core vote (AR_HW_MACRO) shared by the play engine
 * (S9uAmp.h s9u_amp_start / stop, tokens below 0x01000000) and the microphone (S9uMic.h setup / teardown, tokens from S9U_SHARE_MIC_TOK0).
 * Linux counts users per resource (DAPM) and sends one REQUEST for the first and one RELEASE for the last; the DSP does not count. Here
 * AdspProbe.cpp ampCommand (under its command lock) asks s9u_share_kind / s9u_share_skip before sending and s9u_share_done after:
 *   REQUEST while the other client holds the vote: answered here with status 0, not sent;
 *   RELEASE while the other client holds it: answered here, not sent (the vote stays for the other);
 *   RELEASE from a client that holds nothing while the other holds it: answered here (its request failed: nothing of its own to release);
 *   everything else is sent as before. Any packet that is not a MACRO vote passes untouched (kind 0).
 * Pure C, no kernel call: host-tested by mic2/i/test/test_share.c with the real ar_prm_vote. */
#ifndef S9U_AUD_SHARE_H
#define S9U_AUD_SHARE_H
#include <stdint.h>
#include "ShengAudioReach.h"
enum {S9U_SHARE_PLAY = 1, S9U_SHARE_MIC = 2, S9U_SHARE_MIC_TOK0 = 0x01000000, S9U_SHARE_PID_CORE = 0x08001032,
      S9U_SHARE_AT_TOK = 16, S9U_SHARE_AT_OP = 20, S9U_SHARE_AT_PID = 44, S9U_SHARE_AT_HW = 56};
typedef struct {uint32_t held, sent, sup, unb, max;} S9uShare;
static inline uint32_t s9u_share_rd(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
/* 1 = a MACRO REQUEST, 2 = a MACRO RELEASE, 0 = anything else; *client from the token */
static inline int s9u_share_kind(const uint8_t *pk, uint32_t n, uint32_t *client) {
  if (n < S9U_SHARE_AT_HW + 4u) return 0;
  const uint32_t op = s9u_share_rd(pk + S9U_SHARE_AT_OP);
  if (op != AR_OP_PRM_REQUEST && op != AR_OP_PRM_RELEASE) return 0;
  if (s9u_share_rd(pk + S9U_SHARE_AT_PID) != S9U_SHARE_PID_CORE || s9u_share_rd(pk + S9U_SHARE_AT_HW) != AR_HW_MACRO) return 0;
  *client = s9u_share_rd(pk + S9U_SHARE_AT_TOK) >= (uint32_t)S9U_SHARE_MIC_TOK0 ? (uint32_t)S9U_SHARE_MIC : (uint32_t)S9U_SHARE_PLAY;
  return op == AR_OP_PRM_REQUEST ? 1 : 2;
}
/* before sending: 1 = answered here (status 0, nothing sent), 0 = send it and call s9u_share_done */
static inline void s9u_share_max(S9uShare *s) {const uint32_t k = (s->held & 1u) + (s->held >> 1 & 1u); if (k > s->max) s->max = k;}
static inline int s9u_share_skip(S9uShare *s, int kind, uint32_t c) {
  const uint32_t other = s->held & ~c;
  if (!kind || !other) return 0;
  if (kind == 1) {s->held |= c; s->sup++; s9u_share_max(s); return 1;}
  if (!(s->held & c)) s->unb++;
  s->held &= ~c; s->sup++;
  return 1;
}
static inline void s9u_share_done(S9uShare *s, int kind, uint32_t c, int ok) {
  if (!kind) return;
  s->sent++;
  if (kind == 1 && ok) s->held |= c;
  if (kind == 2) s->held &= ~c;   /* released whatever the answer */
  s9u_share_max(s);
}
/* mic2k (mac-gpu/mic2/k/RECON.md): the low buffer's MEM_MAP shared by the same two clients. B4b155: both served microphone sessions began
 * while the play engine powered up (Voice Memos starts output and input together); the play engine mapped the 64 KiB at 0xd0000000 and the
 * microphone's own MEM_MAP of the same range was refused (S9U_MIC_ST_MAP, twice). The self-test (play engine cold) and B4b151 (no play
 * engine) mapped it. Linux maps one buffer per PCM and never one range twice. Here one DSP mapping serves both; ampCommand (under its
 * command lock) asks s9u_share_map_kind / s9u_share_map_skip before sending and s9u_share_map_done after:
 *   MEM_MAP of the range the other client holds mapped: answered here, status 0 and the live handle, not sent;
 *   MEM_UNMAP of the live handle while the other client holds it: answered here, not sent (the mapping stays for the other);
 *   everything else is sent as before (the first MAP, the last UNMAP, another range, another handle). */
enum {S9U_SHARE_AT_UHANDLE = 24, S9U_SHARE_AT_MADDR = 32, S9U_SHARE_AT_MBYTES = 40, S9U_SHARE_MAP_MIN = 44, S9U_SHARE_UNMAP_MIN = 28};
typedef struct {uint32_t held, handle, lo, hi, bytes, sup, sent, unb;} S9uShareMap;
/* 1 = a MEM_MAP, 2 = a MEM_UNMAP, 0 = anything else; *client from the token */
static inline int s9u_share_map_kind(const uint8_t *pk, uint32_t n, uint32_t *client) {
  if (n < S9U_SHARE_AT_OP + 4u) return 0;
  const uint32_t op = s9u_share_rd(pk + S9U_SHARE_AT_OP);
  int k = 0;
  if (op == AR_OP_MEM_MAP && n >= S9U_SHARE_MAP_MIN) k = 1;
  else if (op == AR_OP_MEM_UNMAP && n >= S9U_SHARE_UNMAP_MIN) k = 2;
  if (k) *client = s9u_share_rd(pk + S9U_SHARE_AT_TOK) >= (uint32_t)S9U_SHARE_MIC_TOK0 ? (uint32_t)S9U_SHARE_MIC : (uint32_t)S9U_SHARE_PLAY;
  return k;
}
static inline int s9u_share_map_same(const S9uShareMap *m, const uint8_t *pk) {
  return s9u_share_rd(pk + S9U_SHARE_AT_MADDR) == m->lo && s9u_share_rd(pk + S9U_SHARE_AT_MADDR + 4) == m->hi && s9u_share_rd(pk + S9U_SHARE_AT_MBYTES) == m->bytes;
}
/* before sending: 1 = answered here (status 0; a MAP's handle in *handle), 0 = send it and call s9u_share_map_done */
static inline int s9u_share_map_skip(S9uShareMap *m, int kind, uint32_t c, const uint8_t *pk, uint32_t *handle) {
  const uint32_t others = m->held & ~c;
  *handle = 0;
  if (!kind || !others || !m->handle) return 0;
  if (kind == 1) {
    if (!s9u_share_map_same(m, pk)) return 0;   /* another range: the DSP decides */
    m->held |= c; m->sup++; *handle = m->handle; return 1;
  }
  if (s9u_share_rd(pk + S9U_SHARE_AT_UHANDLE) != m->handle) return 0;   /* another handle: sent */
  if (!(m->held & c)) m->unb++;
  m->held &= ~c; m->sup++;
  return 1;
}
static inline void s9u_share_map_done(S9uShareMap *m, int kind, uint32_t c, const uint8_t *pk, int ok, uint32_t handle) {
  if (!kind) return;
  m->sent++;
  if (kind == 1) {
    if (!ok || !handle || (m->held & ~c)) return;   /* refused, or the other's mapping of another range stays tracked */
    m->held = c; m->handle = handle;
    m->lo = s9u_share_rd(pk + S9U_SHARE_AT_MADDR); m->hi = s9u_share_rd(pk + S9U_SHARE_AT_MADDR + 4); m->bytes = s9u_share_rd(pk + S9U_SHARE_AT_MBYTES);
    return;
  }
  if (s9u_share_rd(pk + S9U_SHARE_AT_UHANDLE) != m->handle) return;
  m->held &= ~c;   /* unmapped whatever the answer */
  if (!m->held) m->handle = 0;
}
#endif
