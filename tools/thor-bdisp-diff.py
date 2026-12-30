#!/usr/bin/env python3
"""T34 thor-bdisp: side-by-side of the macOS [thor bdisp] rows against the Linux B0 snapshot (msm kms devcoredump).

Inputs:
  LOG    any text holding [thor bdisp] rows: slots.txt, latest.txt, a read-sheng-log.py dump, or several (D rows of every page are
         merged; a page seen twice must agree, else the later wins and a conflict is counted).
  --b0   the Linux devcoredump (hw/thor/probe2/btmdisp/linux-btmdisp-ON-probe-btm4-20261217.txt by default name; the panel-off baseline
         linux-btmdisp-raw4.txt with --b0-off). Block-relative offsets are turned into physical addresses with the bases of
         ref/linux-dpu/dpu_9_0_sm8550.h and the DT (dsi*_ctrl at +4: dsi_host.c io_offset = DSI_6G_REG_SHIFT).
Output: per block, every address read on both sides: macOS a, macOS b, macOS h (thor-bdisp=2: during round B2's rail hold), B0
(and B0-off), marked '=' equal, '*' different, '.' macOS
did not read it (clk off / pll off / not mapped), then the S/G/R/M/N/V/C rows decoded. --only-diff prints the differing rows only.
  --trim OUT    writes the B0 words that fall inside ThorBdisp.h's spans as a small devcoredump (package/tests fixtures).
  --check       exit 1 when an address read on both sides differs (snapshot a) or nothing overlaps; for gate5's end-to-end test on rows
                that ThorBdispTests.cpp produced from the trimmed fixture.
  thor-bdisp-diff.py [--b0 FILE] [--b0-off FILE] [--header package/ThorBdisp.h] [--snap a|b] [--only-diff] [--check] [--trim OUT] LOG...
"""
import argparse, collections, os, re, sys

MDP = 0x0ae01000


def block_base(name):
    m = re.fullmatch(r'dsi(\d)_(ctrl|phy|lane|pll)', name)
    if m:
        return {'ctrl': 0x0ae94004, 'phy': 0x0ae95000, 'lane': 0x0ae95200, 'pll': 0x0ae95500}[m.group(2)] + 0x2000 * int(m.group(1))
    m = re.fullmatch(r'ctl_(\d)', name)
    if m: return MDP + 0x15000 + 0x1000 * int(m.group(1))
    m = re.fullmatch(r'intf_(\d)', name)
    if m: return MDP + 0x34000 + 0x1000 * int(m.group(1))
    m = re.fullmatch(r'lm_(\d)', name)
    if m: return MDP + 0x44000 + 0x1000 * int(m.group(1))
    m = re.fullmatch(r'sspp_(\d+)', name)
    if m:
        n = int(m.group(1))
        if n < 4: return MDP + 0x4000 + 0x2000 * n
        if 8 <= n <= 13: return MDP + 0x24000 + 0x2000 * (n - 8)
        return None
    if name == 'top': return MDP
    m = re.fullmatch(r'dce_(\d)_(\d)(_enc|_ctl)?', name)
    if m:
        i, j, kind = int(m.group(1)), int(m.group(2)), m.group(3)
        b = MDP + 0x80000 + 0x1000 * i
        if kind == '_enc': return b + (0x100 if j == 0 else 0x200)
        if kind == '_ctl': return b + (0xf00 if j == 0 else 0xf80)
        return b if j == 0 else None   # dce_i_1 repeats the common word of dce_i_0
    return None


def parse_b0(path):
    """{physical address: value} and {block name: physical base} of a devcoredump."""
    words, bases, cur = {}, {}, None
    for line in open(path, errors='replace'):
        s = line.strip()
        m = re.fullmatch(r'=+\s*([A-Za-z0-9_ ]+?)\s*=+', s)
        if m:
            cur = m.group(1)
            b = block_base(cur)
            cur = cur if b is not None else None
            if cur: bases[cur] = b
            continue
        m = re.fullmatch(r'0x([0-9a-f]+)\s*:\s*(.*)', s)
        if m and cur:
            off = int(m.group(1), 16)
            for i, w in enumerate(m.group(2).split()):
                if re.fullmatch(r'[0-9a-f]{8}', w):
                    words[bases[cur] + off + 4 * i] = int(w, 16)
    return words, bases


def parse_spans(header):
    """ThorBdisp.h's span table: [(phys, words)] in table order."""
    text = open(header).read()
    m = re.search(r'thor_bdisp_spans\[THOR_BDISP_NSPANS\][^{]*\{(.*?)\n\};', text, re.S)
    spans = [(int(a, 16), int(n)) for a, n in re.findall(r'\{0x([0-9a-f]+)u,\s*(\d+)u,\s*THOR_BDISP_C_\w+\}', m.group(1))] if m else []
    return spans


ROW = re.compile(r'\[thor bdisp\] (\S+)(.*)$')


def parse_log(paths):
    """Merged D words per snapshot letter, the other rows (last seen of each kind) and the conflict count."""
    dump = {'a': {}, 'b': {}, 'h': {}}
    skipped = {'a': {}, 'b': {}, 'h': {}}
    rows, conflicts, pages = collections.OrderedDict(), 0, set()
    for path in paths:
        for line in open(path, errors='replace'):
            m = ROW.search(line.rstrip('\n'))
            if not m: continue
            kind, rest = m.group(1), m.group(2)
            if kind in ('Da', 'Db', 'Dh'):
                letter = kind[1]
                mm = re.match(r' ([0-9a-f]{8}):(.*)$', rest)
                if not mm: continue
                addr, tail = int(mm.group(1), 16), mm.group(2).strip()
                if re.fullmatch(r'([0-9a-f]{8} ?)+', tail):
                    for i, w in enumerate(tail.split()):
                        old = dump[letter].get(addr + 4 * i)
                        if old is not None and old != int(w, 16): conflicts += 1
                        dump[letter][addr + 4 * i] = int(w, 16)
                else:
                    skipped[letter][addr] = tail or '?'
            elif kind == 'P':
                mm = re.match(r' (\d+)/(\d+)', rest)
                if mm: pages.add((int(mm.group(1)), int(mm.group(2))))
            elif kind == 'B2':
                continue   # round B2 rows (ThorBpwr.h): not part of the register diff
            else:
                rows[kind] = rest.strip()
    return dump, skipped, rows, conflicts, pages


def block_of(addr, bases):
    best = None
    for name, b in bases.items():
        if b <= addr < b + 0x1000 and (best is None or b > bases[best]): best = name
    return best


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument('--b0', default=None)
    ap.add_argument('--b0-off', default=None)
    ap.add_argument('--header', default=os.path.join(here, '..', 'package', 'ThorBdisp.h'))
    ap.add_argument('--snap', default='a', choices=('a', 'b', 'h'))
    ap.add_argument('--only-diff', action='store_true')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--trim', default=None)
    ap.add_argument('log', nargs='*')
    a = ap.parse_args()
    spans = parse_spans(a.header)
    if not spans: sys.exit(f'no span table in {a.header}')
    inside = set(p + 4 * i for p, n in spans for i in range(n))
    b0, bases = parse_b0(a.b0) if a.b0 else ({}, {})
    off, _ = parse_b0(a.b0_off) if a.b0_off else ({}, {})

    if a.trim:
        if not a.b0: sys.exit('--trim needs --b0')
        with open(a.trim, 'w') as f:
            f.write(f'thor-bdisp-diff.py --trim of {os.path.basename(a.b0)}: the words inside ThorBdisp.h spans, block-relative as the source\n')
            for name, b in bases.items():
                lines = []
                for addr in sorted(x for x in b0 if b <= x < b + 0x1000 and x in inside and block_of(x, bases) == name):
                    lines.append(f'0x{addr - b:x} : {b0[addr]:08x}')
                if lines:
                    f.write(f'===================={name}================\n' + '\n'.join(lines) + '\n')
        print(f'trim: {sum(1 for x in b0 if x in inside)} words inside spans of {len(b0)} -> {a.trim}')
        if not a.log: return 0

    dump, skipped, rows, conflicts, pages = parse_log(a.log)
    for kind in sorted(rows):
        print(f'[thor bdisp] {kind} {rows[kind]}')
    allp = {p for _, p in pages}
    seen = {i for i, _ in pages}
    if allp:
        total = max(allp)
        print(f'pages: {len(seen)}/{total} seen{"" if len(seen) == total else " (missing " + ",".join(str(i) for i in range(total) if i not in seen) + ")"}; conflicts {conflicts}')
    for letter in ('a', 'b', 'h'):
        if skipped[letter]:
            reasons = collections.Counter(skipped[letter].values())
            print(f'snapshot {letter}: spans not read: ' + ', '.join(f'{r} x{c}' for r, c in reasons.items()))
    mine = dump[a.snap]
    both = sorted(x for x in mine if x in b0)
    same = sum(1 for x in both if mine[x] == b0[x])
    print(f'overlap {a.snap} vs B0: {len(both)} words, {same} equal, {len(both) - same} different; macOS words {len(mine)}, B0 words inside spans '
          f'{sum(1 for x in b0 if x in inside)}')
    cur = None
    for addr in sorted(set(mine) | {x for x in b0 if x in inside}):
        name = block_of(addr, bases) or f'{addr & ~0xfff:08x}'
        va, vb, vh = dump['a'].get(addr), dump['b'].get(addr), dump['h'].get(addr)
        vz, vo = b0.get(addr), off.get(addr)
        mv = mine.get(addr)
        mark = '.' if mv is None else ('=' if vz is None or mv == vz else '*')
        if a.only_diff and mark != '*': continue
        if name != cur:
            print(f'-- {name}  (addr  macOS-a  macOS-b  macOS-h  B0-on' + ('  B0-off' if off else '') + ')')
            cur = name
        f = lambda v: f'{v:08x}' if v is not None else '--------'
        print(f'{mark} {addr:08x}  {f(va)}  {f(vb)}  {f(vh)}  {f(vz)}' + (f'  {f(vo)}' if off else ''))
    if a.check:
        bad = len(both) - same
        ok = both and not bad and not conflicts
        print('CHECK ' + ('PASS' if ok else f'FAIL ({bad} different, {conflicts} conflicts, {len(both)} overlap)'))
        return 0 if ok else 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
