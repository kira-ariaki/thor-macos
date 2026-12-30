#!/usr/bin/env python3
"""Read only: the size of start.s's bootstrap table pool in a built kernel: add xD, x25, #N, lsl #12 followed by cmp / b.hs, and
the clear loop's count mov x2, #N. usage: pool-in-kernel.py kernel.macho"""
import struct, sys
b = open(sys.argv[1], 'rb').read()
found = []
for o in range(0, len(b) - 12, 4):
    w = struct.unpack_from('<I', b, o)[0]
    # ADD (imm) 64-bit, shift 12, Rn = x25
    if w & 0xffc003e0 == 0x91400000 | 25 << 5:
        n, rd = w >> 10 & 0xfff, w & 31
        c, h = struct.unpack_from('<II', b, o + 4)
        # cmp xN, x<rd> = subs xzr, xN, x<rd>; b.hs = 0x54.....2
        if c & 0xfffffc1f == 0xeb00001f | rd << 16 and h & 0xff00001f == 0x54000002:
            found.append((o, n))
print(sys.argv[1].split('/')[-5] if sys.argv[1].count('/') > 5 else '', [(hex(o), n) for o, n in found])
sys.exit(0 if len(found) == 2 and len({n for _, n in found}) == 1 else 1)
