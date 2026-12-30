/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* usb3 (B4b83): the apps SMMU (0x15000000) identity context for the S9U USB stream (SID 0x40), plain C over register callbacks for
 * the host test (test/smmutest.c, test/mut.py). Used in place of upstream smmuIdentity() on the S9U board only (QcomDwc3.cpp, s9uBoard()).
 * Facts (mac-gpu/usb3/NOTES.md section 1):
 *  - B4b82 stopped in upstream smmuIdentity() (st=-41); its seven refusals leave no record.
 *  - Geometry of this SMMU read from the loader (fb84): IDR0 4c017e69 (105 groups), IDR1 60000046 (70 banks, 128 pages).
 *  - The loader firmware leaves exact (mask 0) SMRs behind for the streams its DXE drivers used, with a translate S2CR to a bank of
 *    its own: UFS 0x60 (bs24 code 5; ShengUfs SmmuTakeover.h takes that slot over, proven bs25). UsbConfigDxe in the same firmware
 *    attaches a HAL IOMMU domain for USB, and the loader ships it patched with its IOMMU detach at ExitBootServices removed
 *    (Binaries/gts9wifi/README.md, UsbConfigDxe); B4b81 found the USB core powered and clocked after hand-off. Upstream refuses any
 *    existing entry for 0x40 (stream already mapped). Linux (arm-smmu-qcom.c qcom_smmu_cfg_probe, arm_smmu_find_sme) keeps the
 *    boot SMRs and reuses an exact one for the same stream.
 *  - A TYPE=BYPASS S2CR write reads back as FAULT on this firmware (NativeUfs.cpp), so a leftover is translate (0) or fault (2).
 *  - sm8550 DT: only usb@a600000 names stream 0x40 (iommus = <&apps_smmu 0x40 0x0>), so an exact 0x40 entry covers USB alone.
 * Rules (fail closed, nothing written on a refusal):
 *  - Every valid SMR that matches 0x40 must be exact (mask 0, id 0x40); a masked one also routes other streams: refused (-4), no
 *    split. S2CR type 3, or a translate bank past the last bank: refused (-5). More than four matches: refused (-6).
 *  - The first exact match is taken over in place: its S2CR is pointed at our bank, its SMR stays as it is (already valid | 0x40),
 *    so 0x40 is never unmatched. Further exact duplicates (at most three) have their SMR cleared first (a duplicate match faults).
 *  - Our bank: the highest bank below the shared bypass bank (banks - 1) that no valid translate S2CR names (the taken-over entry
 *    included, so the firmware's bank is never reused) and whose SCTLR.M is clear; the search reads banks top down and stops at the
 *    first free one, as upstream does. The firmware's old bank is never written; of a live bank SCTLR and the ASIDs are read.
 *  - usb3: a bank that is off but whose CBAR or CBA2R is not 0 may belong to somebody who set it up and has not turned it on: skipped,
 *    the kit's rule (Sm8550AppsSmmu.c); the next clean bank down is taken, -8 when there is none.
 *  - When a live bank (on, or named by a valid slot) holds the chosen bank's ASID in TTBR0 or TTBR1: refused (-16), nothing written. Only the
 *    low 8 ASID bits are compared: TCR2.AS is 0 in our bank. TTBRs of banks that are off and unnamed, and of the
 *    bypass bank (named, but off for good: nobody wrote its TTBRs), may hold rubbish and do not count. Banks 6 and 69 read 0/0 here before their first use (NOTES.md); 66 was never logged.
 *  - Writes, each checked: duplicates' SMR 0; our bank's CBA2R, CBAR, TCR2, TCR, TTBR0/1, MAIR0/1, TLBIASID, TLBSYNC, FSR (W1C),
 *    SCTLR (upstream's identity context unchanged); the slot's S2CR = bank; on a fresh slot (no match) then its SMR = valid | 0x40.
 * usb2: one wrong register read or a stuck TLB sync must not reach another client.
 *  - s9u_smmu_program repeats the whole plan and stores only when both agree in every field (-14 otherwise). With at most one wrong read one
 *    of the two scans is right, so a plan both agree on is the right one: its slot is free or holds the exact 0x40 entry, its duplicates are
 *    exact 0x40 entries, its bank is off and unnamed. The caller holds AppsSmmuLock from the plan to the return of s9u_smmu_program.
 *  - The bank is read back before SCTLR.M is set (-15). The stream is routed only after TLBSTATUS read idle twice in a row; after 1000 waits of
 *    10 us the step fails (-13) with the bank still off and the stream where it was.
 *  - Every failure after the first store puts back what was found: SMR and S2CR of the slot, the duplicates' SMRs, then our bank off. Each is
 *    read back and tried three times. When the route cannot be put back the bank stays on, because the stream may still lead to it: the
 *    caller must keep the table. CBA2R, CBAR, TCR, TTBR and MAIR of our bank keep our values; nothing uses them while M is clear.
 *  The USB core is halted and was just reset (clocksAndResets pulses USB30_PRIM_BCR) while this runs, so no USB DMA is in flight. */
#ifndef S9U_USB_SMMU_H
#define S9U_USB_SMMU_H
#include <stdint.h>

struct s9u_smmu_io {
  void *ctx;
  uint32_t (*rd)(void *ctx, uint32_t offset);
  void (*wr)(void *ctx, uint32_t offset, uint32_t value);   /* completes the store (barrier) before returning */
  void (*delay)(void *ctx, unsigned us);                    /* may be 0 on the host */
};
/* sm codes (native_s9u_usmmu[0], row field sm): 1 fresh slot, 2 firmware entry taken over; negative = the refusal or failed step. */
enum {
  S9U_SM_FRESH = 1, S9U_SM_TAKEOVER = 2,
  S9U_SM_MAP = -1, S9U_SM_LOCK = -2, S9U_SM_GEOMETRY = -3, S9U_SM_MASKED = -4, S9U_SM_TYPE = -5, S9U_SM_TOO_MANY = -6,
  S9U_SM_NO_SLOT = -7, S9U_SM_NO_BANK = -8, S9U_SM_TABLE = -9, S9U_SM_INVALIDATE = -10, S9U_SM_S2CR = -11, S9U_SM_READBACK = -12,
  S9U_SM_SYNC = -13, S9U_SM_CHANGED = -14, S9U_SM_BANK = -15, S9U_SM_ASID_HELD = -16
};
#define S9U_SM_MAX_MATCH 4u
#define S9U_SM_NONE 0xffffffffu
/* undo: 0 no store was made or none had to be undone; else S9U_SM_UNDONE, with the parts that did not go back */
enum {S9U_SM_UNDONE = 1, S9U_SM_LEFT_ROUTE = 2, S9U_SM_LEFT_DUP = 4, S9U_SM_LEFT_BANK = 8,
      S9U_SM_LEFT_S2CR = 16 /* the slot is invalid and routes nothing, but holds our S2CR instead of the one found */};
struct s9u_smmu_plan {
  int code;                       /* 0 = plan ok; after s9u_smmu_program S9U_SM_FRESH / S9U_SM_TAKEOVER, else negative */
  uint32_t idr0, idr1;
  unsigned groups, banks, pages;
  unsigned matches, mslot[S9U_SM_MAX_MATCH];
  uint32_t msmr, ms2cr;           /* the first matching entry as found (0 when none) */
  unsigned slot, bank;            /* the slot we program, the bank we take (S9U_SM_NONE = none) */
  int takeover;
  unsigned tried;                 /* banks skipped before ours (used by a translate S2CR or SCTLR.M set) */
  unsigned valid, translate;      /* valid SMRs, and those with a translate S2CR */
  uint32_t rb_s2cr, rb_smr, rb_sctlr;                    /* read back after programming */
  uint64_t used[2];               /* banks named by a valid translate S2CR */
  uint32_t dup_smr[S9U_SM_MAX_MATCH];                    /* the matching entries' SMRs as found */
  uint32_t old_smr, old_s2cr;     /* the slot's two registers as found, for the undo */
  unsigned undo;                  /* S9U_SM_UNDONE and S9U_SM_LEFT_* */
};
/* The bank's own ASID. The kit gives out the lowest free ones from 1 (Sm8550AppsSmmu.c) and storage and display use 0, so 128 and up is free.
 * With it, and the table's blocks marked not global, no cached translation of USB's can serve another bank. The reverse stays open for
 * the display: its blocks for 2 to 4 GiB are global (NativeUfs.cpp dpuEnable), same addresses but not cacheable. */
#define S9U_SM_ASID(bank) (128u + (bank))
static inline unsigned s9u_sm_cb(const struct s9u_smmu_plan *p, unsigned bank) {return (p->pages + bank) * 4096u;}
/* Reads only. */
static inline struct s9u_smmu_plan s9u_smmu_plan_usb(const struct s9u_smmu_io *io, uint16_t sid) {
  struct s9u_smmu_plan p;
  uint64_t asids[4] = {0, 0, 0, 0};   /* held by live banks */
  unsigned i, b;
  unsigned freeslot = S9U_SM_NONE;
  p.code = 0; p.idr0 = 0; p.idr1 = 0; p.groups = 0; p.banks = 0; p.pages = 0; p.matches = 0; p.msmr = 0; p.ms2cr = 0;
  p.slot = S9U_SM_NONE; p.bank = S9U_SM_NONE; p.takeover = 0; p.tried = 0; p.valid = 0; p.translate = 0;
  p.rb_s2cr = 0; p.rb_smr = 0; p.rb_sctlr = 0;
  p.used[0] = p.used[1] = 0; p.old_smr = 0; p.old_s2cr = 0; p.undo = 0;
  for (i = 0; i < S9U_SM_MAX_MATCH; ++i) {p.mslot[i] = S9U_SM_NONE; p.dup_smr[i] = 0;}
  p.idr0 = io->rd(io->ctx, 0x20); p.idr1 = io->rd(io->ctx, 0x24);
  p.groups = p.idr0 & 255u; if (p.groups > 128) p.groups = 128;
  p.banks = p.idr1 & 255u; p.pages = 1u << (((p.idr1 >> 28) & 7u) + 1);
  if ((p.idr1 >> 31) || !p.groups || p.banks < 2 || p.banks > 128 || p.pages > 128 || (p.pages + p.banks) * 4096u > 0xd0000u) {
    p.code = S9U_SM_GEOMETRY; return p;
  }
  for (i = 0; i < p.groups; ++i) {
    const uint32_t smr = io->rd(io->ctx, 0x800 + 4 * i);
    uint32_t s2cr, mask, type;
    if (!(smr & 0x80000000u)) {if (freeslot == S9U_SM_NONE) freeslot = i; continue;}
    s2cr = io->rd(io->ctx, 0xc00 + 4 * i);
    ++p.valid;
    mask = (smr >> 16) & 0x7fffu; type = (s2cr >> 16) & 3u;
    if (type == 0) {++p.translate; p.used[(s2cr & 127u) / 64] |= 1ull << ((s2cr & 127u) % 64);}
    if (((smr ^ sid) & 0xffffu & ~mask) != 0) continue;
    if (!p.matches) {p.msmr = smr; p.ms2cr = s2cr;}
    if (p.matches >= S9U_SM_MAX_MATCH) {p.matches++; if (!p.code) p.code = S9U_SM_TOO_MANY; continue;}
    p.dup_smr[p.matches] = smr; p.mslot[p.matches++] = i;
    if (!p.code && (mask || (smr & 0xffffu) != sid)) p.code = S9U_SM_MASKED;
    if (!p.code && (type == 3 || (type == 0 && (s2cr & 255u) >= p.banks))) p.code = S9U_SM_TYPE;
  }
  if (p.code) return p;   /* the scan finishes first so the counts are complete */
  if (p.matches) {p.slot = p.mslot[0]; p.takeover = 1;} else p.slot = freeslot;
  if (p.slot == S9U_SM_NONE) {p.code = S9U_SM_NO_SLOT; return p;}
  for (b = 0; b < p.banks; ++b) {
    if ((b == p.banks - 1 || !((p.used[b / 64] >> (b % 64)) & 1u)) && !(io->rd(io->ctx, s9u_sm_cb(&p, b)) & 1u)) continue;
    for (i = 0x24; i <= 0x2c; i += 8) {   /* TTBR0, TTBR1, high words */
      const uint32_t asid = (io->rd(io->ctx, s9u_sm_cb(&p, b) + i) >> 16) & 255u;
      asids[asid / 64] |= 1ull << (asid % 64);
    }
  }
  for (b = p.banks - 1; b-- > 0;) {
    if ((p.used[b / 64] >> (b % 64)) & 1u) {++p.tried; continue;}
    if (io->rd(io->ctx, s9u_sm_cb(&p, b)) & 1u) {++p.tried; continue;}
    if (io->rd(io->ctx, 0x1000 + 4 * b) || io->rd(io->ctx, 0x1800 + 4 * b)) {++p.tried; continue;}
    p.bank = b;
    break;
  }
  if (p.bank == S9U_SM_NONE) {p.code = S9U_SM_NO_BANK; return p;}
  if ((asids[(S9U_SM_ASID(p.bank) & 255u) / 64] >> (S9U_SM_ASID(p.bank) % 64)) & 1u) {p.code = S9U_SM_ASID_HELD; return p;}
  p.old_smr = p.takeover ? p.msmr : io->rd(io->ctx, 0x800 + 4 * p.slot);
  p.old_s2cr = p.takeover ? p.ms2cr : io->rd(io->ctx, 0xc00 + 4 * p.slot);
  if (!p.takeover && (p.old_smr & 0x80000000u)) p.code = S9U_SM_CHANGED;   /* read as free, now valid: one of the two reads is wrong */
  return p;
}
/* 1 when two plans agree in everything that decides a store or an undo. */
static inline int s9u_smmu_same(const struct s9u_smmu_plan *a, const struct s9u_smmu_plan *b) {
  unsigned i;
  for (i = 0; i < S9U_SM_MAX_MATCH; ++i) if (a->mslot[i] != b->mslot[i] || a->dup_smr[i] != b->dup_smr[i]) return 0;
  return a->code == b->code && a->idr0 == b->idr0 && a->idr1 == b->idr1 && a->matches == b->matches && a->msmr == b->msmr &&
         a->ms2cr == b->ms2cr && a->slot == b->slot && a->bank == b->bank && a->takeover == b->takeover && a->valid == b->valid &&
         a->used[0] == b->used[0] && a->used[1] == b->used[1] && a->old_smr == b->old_smr && a->old_s2cr == b->old_s2cr;
}
/* Writes a register back until it reads as wanted under mask, three times at most. Returns 1 when it does. */
static inline int s9u_smmu_put(const struct s9u_smmu_io *io, uint32_t off, uint32_t value, uint32_t mask) {
  unsigned k;
  for (k = 0; k < 3; ++k) {
    io->wr(io->ctx, off, value);
    if (((io->rd(io->ctx, off) ^ value) & mask) == 0) return 1;
  }
  return 0;
}
/* Undo after a failed step. dups: duplicates cleared so far; s2cr, smr, on: whether the slot's S2CR, its SMR and SCTLR were written. An invalid
 * slot routes nothing, so on a fresh slot only the match counts as a route left over. Returns code. */
static inline int s9u_smmu_undo(const struct s9u_smmu_io *io, struct s9u_smmu_plan *p, int code, unsigned dups, int s2cr, int smr, int on) {
  unsigned k;
  int gone = 1;
  p->undo = S9U_SM_UNDONE;
  if (smr) gone = s9u_smmu_put(io, 0x800 + 4 * p->slot, p->old_smr, 0x80000000u);
  /* A fresh slot whose match does not go away keeps our S2CR: the old one could name somebody else's bank. An old type other
   * than translate only has to read as not translate: this firmware reads bypass back as fault. */
  if (s2cr && gone) {
    int back = 0;
    for (k = 0; k < 3 && !back; ++k) {
      uint32_t now;
      io->wr(io->ctx, 0xc00 + 4 * p->slot, p->old_s2cr);
      now = io->rd(io->ctx, 0xc00 + 4 * p->slot);
      back = (p->old_s2cr >> 16 & 3u) ? (now >> 16 & 3u) != 0 : (now & 0x300ffu) == (p->old_s2cr & 0x300ffu);
    }
    if (p->takeover) gone = back;
    else if (!back) p->undo |= S9U_SM_LEFT_S2CR;
  }
  if (!gone) p->undo |= S9U_SM_LEFT_ROUTE;
  for (k = 1; k <= dups; ++k)
    if (!s9u_smmu_put(io, 0x800 + 4 * p->mslot[k], p->dup_smr[k], 0xffffffffu)) p->undo |= S9U_SM_LEFT_DUP;
  if (on && (!gone || !s9u_smmu_put(io, s9u_sm_cb(p, p->bank), 0, 1u))) p->undo |= S9U_SM_LEFT_BANK;
  return p->code = code;
}
/* Programs a plan whose code is 0. tablePa: the identity table (one 4 KiB page of level 1 blocks, cleaned to memory). Sets p->code to
 * S9U_SM_FRESH / S9U_SM_TAKEOVER or the failed step and returns it. */
static inline int s9u_smmu_program(const struct s9u_smmu_io *io, struct s9u_smmu_plan *p, uint16_t sid, uint64_t tablePa) {
  unsigned k, cb, bank, idle;
  uint32_t fsr;
  struct s9u_smmu_plan again;
  if (p->code) return p->code;
  if (p->bank == S9U_SM_NONE || p->slot == S9U_SM_NONE) return p->code = S9U_SM_NO_BANK;
  if (!tablePa || (tablePa & 0xfffu) || (tablePa >> 40)) return p->code = S9U_SM_TABLE;
  again = s9u_smmu_plan_usb(io, sid);
  if (!s9u_smmu_same(p, &again)) return p->code = S9U_SM_CHANGED;
  cb = s9u_sm_cb(p, p->bank); bank = p->bank;
  for (k = 1; k < p->matches; ++k) {
    io->wr(io->ctx, 0x800 + 4 * p->mslot[k], 0);
    if (io->rd(io->ctx, 0x800 + 4 * p->mslot[k]) & 0x80000000u) return s9u_smmu_undo(io, p, S9U_SM_INVALIDATE, k, 0, 0, 0);
  }
  /* upstream smmuIdentity's context, unchanged */
  io->wr(io->ctx, 0x1800 + 4 * bank, 1);                                       /* CBA2R: AArch64 */
  io->wr(io->ctx, 0x1000 + 4 * bank, 1u << 16 | 0xfu << 12 | 3u << 8);         /* CBAR: stage 1 with stage 2 bypass */
  io->wr(io->ctx, cb + 0x10, 2u | 7u << 15);                                   /* TCR2: 40-bit output, upstream sign extension */
  io->wr(io->ctx, cb + 0x30, 28u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23);  /* TCR: T0SZ 28, cacheable inner shareable walks */
  io->wr(io->ctx, cb + 0x20, (uint32_t)tablePa); io->wr(io->ctx, cb + 0x24, (uint32_t)(tablePa >> 32) | S9U_SM_ASID(bank) << 16);
  io->wr(io->ctx, cb + 0x28, 0); io->wr(io->ctx, cb + 0x2c, 0);
  io->wr(io->ctx, cb + 0x38, 0xff); io->wr(io->ctx, cb + 0x3c, 0);            /* MAIR attribute 0: Normal write-back */
  io->wr(io->ctx, cb + 0x610, S9U_SM_ASID(bank));                                              /* TLBIASID */
  io->wr(io->ctx, cb + 0x618, 0);                                              /* TLBIALL (this bank's VMID; NativeUfs dpuTlbFlush) */
  io->wr(io->ctx, cb + 0x7f0, 0);                                              /* TLBSYNC */
  for (k = 0, idle = 0; idle < 2;) {
    if (!(io->rd(io->ctx, cb + 0x7f4) & 1u)) {++idle; continue;}
    idle = 0;
    if (k++ == 1000) return s9u_smmu_undo(io, p, S9U_SM_SYNC, p->matches ? p->matches - 1 : 0, 0, 0, 0);
    if (io->delay) io->delay(io->ctx, 10);
  }
  /* Not compared: CBAR 9:8, TCR2 6:5 (S9uCam.c smmuBank: they read differently on this SMMU), TCR2 2:0 (40 bits asked of a 36 bit SMMU) and
   * TCR 11:8 (the walks' cacheability: the table is cleaned to memory, either works). */
  if (io->rd(io->ctx, 0x1800 + 4 * bank) != 1u || ((io->rd(io->ctx, 0x1000 + 4 * bank) ^ 0x1f300u) & ~0x300u) ||
      ((io->rd(io->ctx, cb + 0x10) ^ 7u << 15) & ~0x67u) || ((io->rd(io->ctx, cb + 0x30) ^ (28u | 3u << 12 | 1u << 23)) & ~0xf00u) ||
      io->rd(io->ctx, cb + 0x20) != (uint32_t)tablePa || io->rd(io->ctx, cb + 0x24) != ((uint32_t)(tablePa >> 32) | S9U_SM_ASID(bank) << 16) ||
      io->rd(io->ctx, cb + 0x38) != 0xffu)
    return s9u_smmu_undo(io, p, S9U_SM_BANK, p->matches ? p->matches - 1 : 0, 0, 0, 0);
  fsr = io->rd(io->ctx, cb + 0x58); io->wr(io->ctx, cb + 0x58, fsr);
  io->wr(io->ctx, cb, 1u | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 12);            /* SCTLR: M, TRE, AFE, CFRE, ASIDPNE */
  io->wr(io->ctx, 0xc00 + 4 * p->slot, bank);                                  /* S2CR: translate to the bank */
  if ((io->rd(io->ctx, 0xc00 + 4 * p->slot) & 0x300ffu) != bank)
    return s9u_smmu_undo(io, p, S9U_SM_S2CR, p->matches ? p->matches - 1 : 0, 1, 0, 1);
  if (!p->takeover) io->wr(io->ctx, 0x800 + 4 * p->slot, 0x80000000u | sid);   /* a fresh slot: the match last */
  p->rb_sctlr = io->rd(io->ctx, cb); p->rb_s2cr = io->rd(io->ctx, 0xc00 + 4 * p->slot); p->rb_smr = io->rd(io->ctx, 0x800 + 4 * p->slot);
  if (!(p->rb_sctlr & 1u) || (p->rb_s2cr & 0x300ffu) != bank || p->rb_smr != (0x80000000u | sid))
    return s9u_smmu_undo(io, p, S9U_SM_READBACK, p->matches ? p->matches - 1 : 0, 1, !p->takeover, 1);
  return p->code = p->takeover ? S9U_SM_TAKEOVER : S9U_SM_FRESH;
}
#endif
