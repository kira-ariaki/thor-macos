#!/usr/bin/env python3
"""T65 (Linux): ThorWd.h's two address tables against the board's own devicetree. thor-wd-dt-check.py THOR_LIVE_DTS THORWD_H [PAGE ...]
  1 thor_wd_in_dram's table = /memory reg without its empty entry
  2 thor_wd_in_carveout's table = every /reserved-memory node with a reg, neighbours joined, plus the audio buffer 0xd0000000 + 0x10000
  3 each PAGE (4 KiB) lies in one memory range and overlaps no reserved range (computed from the dts, not from the header)
"""
import pathlib, re, sys
dts, hdr = (pathlib.Path(p).read_text() for p in sys.argv[1:3]); fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print('PASS' if ok else 'FAIL', text)
def block(name):
    i = re.search(rf'\n\t{name}[^\s{{]* \{{', dts).end(); d, j = 1, i
    while d:
        d += {'{': 1, '}': -1}.get(dts[j], 0); j += 1
    return dts[i:j - 1]
def ranges(text):
    v = [int(x, 0) for r in re.findall(r'\breg = <([^>]*)>', text) for x in r.split()]
    assert len(v) % 4 == 0
    return sorted((v[i] << 32 | v[i + 1], (v[i] << 32 | v[i + 1]) + (v[i + 2] << 32 | v[i + 3])) for i in range(0, len(v), 4) if v[i + 2] | v[i + 3])
def table(name):
    t = re.sub(r'//[^\n]*', '', re.search(rf'{name}\[\] = \{{(.*?)\}};', hdr, re.S)[1])
    v = [int(x, 16) for x in re.findall(r'0x([0-9a-f]+)ull', t)]
    return list(zip(v[::2], v[1::2]))
def join(r):
    out = []
    for s, e in sorted(r):
        if out and s <= out[-1][1]: out[-1] = (out[-1][0], max(e, out[-1][1]))
        else: out.append((s, e))
    return out
resv = block('reserved-memory')
names = re.findall(r'\n\t\t([^\s{}=;]+) \{(.*?)\n\t\t\};', resv, re.S)
noreg = [n for n, b in names if not re.search(r'\breg = <', b)]
mem, res = ranges(block('memory')), ranges(resv)
report(table('dram') == mem, f'1 memory: {len(mem)} ranges')
report(noreg == ['adsp-rpc-remote-heap'] and join(table('carve')) == join(res + [(0xd0000000, 0xd0010000)]), f'2 reserved: {len(res)} nodes with a reg in {len(join(res))} ranges, without: {noreg}')
for p in (int(x, 0) for x in sys.argv[3:]):
    inside = [r for r in mem if r[0] <= p and p + 0x1000 <= r[1]]; hit = [r for r in res if p < r[1] and r[0] < p + 0x1000]
    below = max((r[1] for r in res if r[1] <= p), default=0); above = min((r[0] for r in res if r[0] > p), default=0)
    report(len(inside) == 1 and not hit, f'3 {p:#x}: in {[tuple(map(hex, r)) for r in inside]}, reserved overlaps {hit}; nearest reserved end {below:#x}, start {above:#x}')
print('thor-wd-dt-check:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
sys.exit(1 if fails else 0)
