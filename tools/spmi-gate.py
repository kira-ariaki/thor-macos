#!/usr/bin/env python3
"""Post-build gate: no SPMI arbiter address in Thor's kernel objects.

For each Mach-O object, archive or linked kernel given, disassembles __TEXT and reports
  * an immediate that builds an arbiter address: mov/movz #0xc4xxxxx..0xc8xxxxx, or movk #0xc4x..0xc8x, lsl #16 (the high half of
    0xc42d000 and friends), and
  The gate is the immediates. Also listed, for a human to look at, not gating: the arbiter window bases (0x0c400000 core,
  0x0c42d000 cnfg, 0x0c440000 obsrvr, 0x0c4c0000 intr, 0x0c500000 chnls) as 8-byte-aligned 64-bit little-endian words (a constant
  table); unaligned or 32-bit matches are mostly unrelated bytes (a first version matched 0x0c4c0000 at an odd offset of a clean
  object).
Exit 1 if any input has an immediate; --expect-hits inverts it for the control (an S9U object must hit).

--allow OBJ:FUNC=IMM[,IMM...] (T20, thor-fan): hits in function FUNC (symbol as printed, e.g. _thor_fan_arb_phys) of the input whose
file name is OBJ (e.g. ThorFan.o) are not counted when the instruction's immediate is one of the IMMs; any other immediate there, the
same function in another file, or another function in OBJ still counts. Only the thor-fan PWM (package/ThorFan.cpp, approved by the device owner
2026-12-15 for the fan alone) is meant to use it: its one function naming the arbiter windows is thor_fan_arb_phys, and every SPMI
access in ThorFan.cpp goes through the guards of ThorFan.h. An allowance that matches nothing prints WARN (stale), not gating.

  spmi-gate.py [--objdump llvm-objdump] [--expect-hits] [--allow OBJ:FUNC=IMM,...]... FILE...
"""
import argparse
import re
import struct
import subprocess
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--objdump', default='llvm-objdump')
parser.add_argument('--expect-hits', action='store_true')
parser.add_argument('--allow', action='append', default=[], metavar='OBJ:FUNC=IMM,...')
parser.add_argument('files', nargs='+', type=Path)
args = parser.parse_args()
ALLOW = {}
for spec in args.allow:
    m = re.fullmatch(r'([^:=]+):([^:=]+)=(0x[0-9a-f]+(?:,0x[0-9a-f]+)*)', spec, re.I)
    if not m:
        raise SystemExit(f'--allow {spec!r}: want OBJ:FUNC=IMM[,IMM...]')
    ALLOW[(m.group(1), m.group(2))] = {int(x, 16) for x in m.group(3).split(',')}
used = set()
IMM = re.compile(r'\b(mov|movz)\s+[wx]\d+, #0xc[4-8][0-9a-f]{5}\b|\bmovk\s+[wx]\d+, #0xc[4-8][0-9a-f], lsl #16\b', re.I)
BASES = (0x0c400000, 0x0c42d000, 0x0c440000, 0x0c4c0000, 0x0c500000)
WORDS = [struct.pack('<Q', b) for b in BASES]
bad = 0
for path in args.files:
    dis = subprocess.run([args.objdump, '--macho', '-d', '--no-show-raw-insn', str(path)], capture_output=True, text=True)
    if dis.returncode:
        raise SystemExit(f'{path}: {args.objdump} failed: {dis.stderr[-500:]}')
    where, hits = '?', []
    for line in dis.stdout.splitlines():
        if re.match(r'^\S.*:$', line):
            where = line[:-1]
        elif IMM.search(line):
            imm = int(re.search(r'#(0x[0-9a-f]+)', IMM.search(line).group(0), re.I).group(1), 16)
            key = (path.name, where)
            if imm in ALLOW.get(key, ()):
                used.add(key)
                print(f'    allowed {path.name} {where}: {line.strip()}')
            else:
                hits.append(f'{where}: {line.strip()}')
    data = path.read_bytes()
    words = sorted(f'{BASES[i]:#x}@{at:#x}' for i, w in enumerate(WORDS)
                   for at in (m.start() for m in re.finditer(re.escape(w), data)) if at % 8 == 0)
    hit = bool(hits)
    bad += hit != args.expect_hits
    print(f'{"HIT " if hit else "none"} {path}: {len(hits)} immediates; aligned 64-bit data words (not gating) {words}')
    for h in hits[:20]:
        print(f'    {h}')
for key in sorted(set(ALLOW) - used):
    print(f'    WARN allowed {key[0]} {key[1]}: 0 hits (stale allow-list entry)')
print('GATE PASS' if not bad else f'GATE FAIL ({bad} file(s))')
raise SystemExit(1 if bad else 0)
