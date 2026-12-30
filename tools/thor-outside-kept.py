#!/usr/bin/env python3
"""Thor owned_memory_outside_reserved: the complement of Linux's System RAM (iomem, b0-recon.out) inside the low DRAM
bank, plus the splash region, coalesced to whole 4 KiB pages. Cross-checked against the R01 EFI map: every byte of
EfiConventionalMemory below 4 GiB that Linux does not list as System RAM must be inside a kept range.

  python3 tools/thor-outside-kept.py B0_RECON_OUT MEMMAP_TXT
"""
import re
import sys

LOW, HIGH = 0x80000000, 0x100000000          # the low DRAM bank (nominal memory@80000000, 2 GiB)
SPLASH = (0xb8000000, 0xb8000000 + 0x2b00000)
PAGE = 0x1000

recon, memmap = sys.argv[1], sys.argv[2]
ram = []
for line in open(recon):
    m = re.match(r'([0-9a-f]+)-([0-9a-f]+) : System RAM', line.strip())
    if m:
        ram.append((int(m[1], 16), int(m[2], 16) + 1))
ram.sort()
print(f'iomem System RAM runs: {len(ram)}, total {sum(e - s for s, e in ram) / 2**30:.3f} GiB')
low_ram = [(max(s, LOW), min(e, HIGH)) for s, e in ram if s < HIGH and e > LOW]
print(f'  inside [{LOW:#x}, {HIGH:#x}): {len(low_ram)} runs, {sum(e - s for s, e in low_ram) / 2**20:.1f} MiB')

# Complement of System RAM inside the low bank.
comp, cursor = [], LOW
for s, e in low_ram:
    if s > cursor:
        comp.append((cursor, s))
    cursor = max(cursor, e)
if cursor < HIGH:
    comp.append((cursor, HIGH))
print(f'complement: {len(comp)} ranges, {sum(e - s for s, e in comp) / 2**20:.1f} MiB')

# Plus the splash region, then merge and round outward to pages (a kept page partly System RAM stays kept: safe side).
ranges = sorted(comp + [SPLASH])
merged = []
for s, e in ranges:
    s, e = s & ~(PAGE - 1), (e + PAGE - 1) & ~(PAGE - 1)
    if merged and s <= merged[-1][1]:
        merged[-1] = (merged[-1][0], max(merged[-1][1], e))
    else:
        merged.append((s, e))
splash_in = any(s <= SPLASH[0] and SPLASH[1] <= e for s, e in comp)
print(f'splash {SPLASH[0]:#x}+{SPLASH[1] - SPLASH[0]:#x} already inside the complement: {splash_in}')

# R01 EFI map cross-check.
desc = []
for line in open(memmap):
    m = re.match(r'\s*\d+\s+(\d+)\s+(\S+)\s+0x([0-9A-Fa-f]+)-0x([0-9A-Fa-f]+)\s+(\d+)', line)
    if m:
        desc.append((int(m[1]), m[2], int(m[3], 16), int(m[4], 16) + 1))


def covered(a, b, table):
    left = b - a
    for s, e in table:
        left -= max(0, min(e, b) - max(s, a))
    return left


conv_low = [(s, e) for t, _, s, e in desc if t == 7 and s < HIGH]
uncovered = 0
for s, e in conv_low:
    not_ram = covered(s, e, low_ram)          # bytes of this Conventional run that Linux does not call System RAM
    if not_ram:
        missing = covered(s, e, low_ram + merged)
        uncovered += missing
        print(f'  Conventional {s:#x}-{e:#x}: {not_ram / 2**20:.2f} MiB not System RAM, uncovered by kept: {missing}')
print(f'EFI Conventional below 4 GiB: {len(conv_low)} runs, {sum(e - s for s, e in conv_low) / 2**20:.1f} MiB; '
      f'bytes neither System RAM nor kept: {uncovered}')
usable_low = [(s, e) for t, _, s, e in desc if t in (1, 2, 4, 7) and s < HIGH]
nr = sum(covered(s, e, low_ram) for s, e in usable_low)
print(f'EFI Loader/BS/Conventional below 4 GiB not System RAM: {nr / 2**20:.1f} MiB '
      f'(uncovered by kept: {sum(covered(s, e, low_ram + merged) for s, e in usable_low)})')
assert uncovered == 0
print(f'kept list: {len(merged)} ranges, {sum(e - s for s, e in merged) / 2**20:.1f} MiB')
print('"owned_memory_outside_reserved" = [' + ', '.join(f'"{s:#x}:{e - s:#x}"' for s, e in merged) + ']')
