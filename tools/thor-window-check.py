#!/usr/bin/env python3
"""Host check of board.toml's macOS memory window (owned_memory_size) on Thor. Reads only.

  thor-window-check.py --loader DIR --memmap MEMMAP.TXT [--memmap ...] --iomem b0-recon.out --dts thor-live.dts [--size N] [--high] [--above] [--xnu DIR] [--breaks]

DIR holds the loader's MemoryWindow.h and WindowSize.h: both are compiled here and run on the firmware's map. Checked: the start the loader
picks, that no byte of the window is excluded, not System RAM or reserved by the device tree; the same for the low-bank runs the kernel adopts
(arm_vm_outside_init's rules); start.s's bootstrap tables; the kernel's address space (model, calibrated on S9U rounds mac1 and mac17).
"""
import argparse, re, struct, subprocess, sys, tempfile, tomllib
from pathlib import Path
G, M = 1 << 30, 1 << 20
ap = argparse.ArgumentParser()
for n in ('loader', 'iomem', 'dts'): ap.add_argument('--' + n, required=True)
ap.add_argument('--memmap', action='append', required=True)
ap.add_argument('--board', default=str(Path(__file__).resolve().parents[1] / 'board.toml'))
ap.add_argument('--size', type=lambda s: int(s, 0)); ap.add_argument('--breaks', action='store_true')
ap.add_argument('--high', action='store_true', help='check with range 1 on, although board.toml has it off')
ap.add_argument('--above', action='store_true', help='check the memory above the window at level 3, although board.toml has it off')
ap.add_argument('--xnu', help='patched xnu tree without thor-outside-high-group.patch: the kernel code itself gives the runs')
a = ap.parse_args()
BOARD = Path(a.board).read_text(); OS = tomllib.loads(BOARD)['os_overrides']['macos-27.3-26C5035r']; adt = OS['payload']['adt']
HIGH_HEX = OS.get('adt', {}).get('chosen', {}).get('bytes', {}).get('darwinboot-memory-outside-high')
if a.high and not HIGH_HEX: HIGH_HEX = re.search(r'^# "darwinboot-memory-outside-high" = "([0-9a-f]+)"$', BOARD, re.M)[1]
HIGH = struct.unpack('<QQ', bytes.fromhex(HIGH_HEX)) if HIGH_HEX else None
ABOVE_HEX = OS.get('adt', {}).get('chosen', {}).get('bytes', {}).get('darwinboot-memory-above') or (a.above and re.search(r'^# "darwinboot-memory-above" = "([0-9a-f]+)"$', BOARD, re.M)[1])
ABOVE = struct.unpack('<QQQ', bytes.fromhex(ABOVE_HEX)) if ABOVE_HEX else None
KEPT = [tuple(int(x, 0) for x in r.split(':')) for r in adt['owned_memory_outside_reserved']]
SIZE = a.size or int(adt['owned_memory_size'], 0)
SCREEN = (0xb7000000, 0xb8000000)
SHIM = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define STATIC static __attribute__((unused))
#define CONST const
#define VOID void
#define TRUE 1
#define FALSE 0
#define MAX_UINT64 UINT64_MAX
#define EFI_PAGE_SIZE 4096
typedef uint8_t UINT8; typedef uint32_t UINT32; typedef uint64_t UINT64; typedef uint64_t UINTN; typedef uint8_t BOOLEAN; typedef uint16_t CHAR16;
typedef uint64_t EFI_PHYSICAL_ADDRESS;
typedef struct {UINT32 Type; UINT64 PhysicalStart, VirtualStart, NumberOfPages, Attribute;} EFI_MEMORY_DESCRIPTOR;
enum {EfiReservedMemoryType, EfiLoaderCode, EfiLoaderData, EfiBootServicesCode, EfiBootServicesData, EfiRuntimeServicesCode,
      EfiRuntimeServicesData, EfiConventionalMemory};
static UINT64 ReadUnaligned64(const UINT64 *p) {UINT64 v; memcpy(&v, p, 8); return v;}
static void WriteUnaligned64(UINT64 *p, UINT64 v) {memcpy(p, &v, 8);}
#define DB_BOARD_THOR 1
#include "WindowSize.h"
#include "MemoryWindow.h"
int main(int c, char **v) {
  UINT64 size = strtoull(v[1], 0, 0), head = strtoull(v[2], 0, 0), usable = 0, ex = 0, out = 0; (void)c;
  static EFI_MEMORY_DESCRIPTOR m[512]; UINTN n = 0; unsigned t; unsigned long long s, e;
  while (n < 512 && scanf("%u %llx %llx", &t, &s, &e) == 3) {m[n].Type = t; m[n].PhysicalStart = s; m[n].NumberOfPages = (e - s) / 4096; ++n;}
  static UINT8 x[64 * 16], o[64 * 16]; const UINTN b = n * sizeof *m, k = sizeof *m;
  UINT64 at = DarwinWindowStart(m, b, k, 0x200000, 0x4000, head + DARWIN_WINDOW_RESERVE(size), size, MAX_UINT64, 0, &usable);
  printf("%d %llu %llu\n", DarwinWindowSizeValid(size), (unsigned long long)at, (unsigned long long)usable);
  if (!at) return 0;
  UINTN nx = DarwinWindowExclusions(m, b, k, at, size, x, 64, &ex), no = DarwinOutsideRanges(m, b, k, at, size, 65536, 1 << 20, o, 64, &out);
  for (UINTN i = 0; i < nx; ++i) printf("x %llu %llu\n", (unsigned long long)DarwinRangeBase(x, i), (unsigned long long)DarwinRangeSize(x, i));
  for (UINTN i = 0; i < no; ++i) printf("o %llu %llu\n", (unsigned long long)DarwinRangeBase(o, i), (unsigned long long)DarwinRangeSize(o, i));
}
'''
tmp = tempfile.TemporaryDirectory(); T = Path(tmp.name)
(T / 't.c').write_text(SHIM)
subprocess.run(['gcc', '-std=gnu11', '-w', '-O1', '-fsanitize=address,undefined', '-I', a.loader, str(T / 't.c'), '-o', str(T / 't')], check=True)

def memmap(path):
    out = []
    for l in open(path):
        m = re.match(r'\s*\d+\s+(\d+)\s+\S+\s+0x([0-9A-Fa-f]+)-0x([0-9A-Fa-f]+)\s+\d+', l)
        if m: out.append((int(m[1]), int(m[2], 16), int(m[3], 16) + 1))
    assert len(out) > 50, path
    return out
def reserved(path):
    t = Path(path).read_text(errors='replace'); i = t.index('reserved-memory {'); d, j = 0, i
    while True:
        d += (t[j] == '{') - (t[j] == '}')
        if t[j] == '}' and not d: break
        j += 1
    out = []
    for v in re.findall(r'\breg = <([^>]*)>', t[i:j]):
        c = [int(x, 16) for x in v.split()]
        out += [(c[k] << 32 | c[k + 1], (c[k] << 32 | c[k + 1]) + (c[k + 2] << 32 | c[k + 3])) for k in range(0, len(c), 4)]
    assert len(out) > 15, path
    return out
RAM = sorted((int(x, 16), int(y, 16) + 1) for x, y in re.findall(r'^([0-9a-f]+)-([0-9a-f]+) : System RAM', Path(a.iomem).read_text(errors='replace'), re.M))
DT = reserved(a.dts)
hit = lambda s, e, table: [r for r in table if r[0] < e and s < r[1]]
def not_in(s, e, table):
    left = e - s
    for x, y in table: left -= max(0, min(e, y) - max(s, x))
    return left

def cut(runs, kept):
    for b, n in kept:
        runs = [p for s, e in runs for p in (((s, e),) if b + n <= s or b >= e else ((s, min(e, b)), (max(s, b + n), e))) if p[0] < p[1]]
    return runs

# start.s create_bootstrap_mapping: one table per 1 GiB of address touched, for V=P and for the kernel's addresses, and two roots.
VBASE, VMAX = 0xfffffff007004000, 0xfffffffc00000000
def tables(pa, size):
    n = size >> 21
    span = lambda at: ((at + (n << 21) - 1) >> 30) - (at >> 30) + 1
    asm = 2 + span(pa & ~0x1fffff) + max(span(v) for v in range(0, G, 2 * M))   # any 2 MiB position of the kernel in its GiB
    worst = size + G + 9 * 2 * M + 512 * M                                      # arm_vm_init.c's own rule: 1 GiB slide, block slack, image
    return max(asm, 2 * (1 + (worst + G - 1) // G + 1))

# vm_kern.c kmem_add_extra_claims: what the fixed claims leave is split in three (pointer, private data, shared data).
def ptr_range(size, maxmem, slide, zones=16 * G, swap=G, image=256 * M):
    start = VBASE + image + slide + size + 18 * M
    comp = (maxmem // 69632 + swap // 69632) * 69632
    fixed = zones + comp + G + 1536 * M + (96 + 128 + 65 + 32 + 8 + 8 + 16) * M     # kmem_io, IOKit pageable, mb, zone_meta, the small ones
    return (VMAX - start - fixed) // 3

KERNEL = KERNEL_ABOVE = None
if a.xnu:
    from thor_outside_kernel import Kernel
    KERNEL = Kernel(a.xnu)
    if ABOVE:
        import thor_above_kernel
        KERNEL_ABOVE = thor_above_kernel.Kernel(a.xnu)

def adopted(out, at, kept, high):
    """The kernel's two groups: runs inside the DRAM the tree names, then those inside the named high range."""
    low = cut([r for r in out if r[0] >= 0x80000000 and r[1] <= 1 << 32], kept)
    if not high: return low, []
    f, t = high[0], high[0] + high[1]
    if not low or f < 1 << 32 or t > at or t <= f: return low, []
    return low, cut([r for r in out if r[0] >= f and r[1] <= t], [(b, n) for b, n in kept if not (b <= f and b + n >= t)])

def check(size, maps, kept, pool=34, zones=16 * G, dt=DT, quiet=False, high=HIGH, above=ABOVE):
    bad = []
    # The loader's own map differs from the probe's in the low bank (the device adopted 370 MiB, this map gives 349), so the kept list must
    # hold for any map: whatever it leaves of the low bank is System RAM and no reserved-memory node.
    for s, e in cut([(0x80000000, 1 << 32)], kept):
        if not_in(s, e, RAM): bad.append(f'low bank left open: {s:#x}..{e:#x} is not all System RAM')
        if hit(s, e, dt): bad.append(f'low bank left open: {s:#x}..{e:#x} hits a reserved-memory node')
    say = (lambda *x: None) if quiet else print
    for name, m in maps:
        text = '\n'.join(f'{t} {s:x} {e:x}' for t, s, e in m)
        r = subprocess.run([str(T / 't'), hex(size), hex(256 * M)], input=text, capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        rows = [l.split() for l in r.stdout.splitlines()]
        ok, at, usable = map(int, rows[0])
        if not ok: bad.append('loader refuses the size'); continue
        if not at: bad.append('no window'); continue
        ex = [(int(b), int(n)) for k, b, n in rows[1:] if k == 'x']; out = [(int(b), int(b) + int(n)) for k, b, n in rows[1:] if k == 'o']
        end = at + size
        if at != 0x8c0004000: bad.append(f'start moved to {at:#x}')
        if ex: bad.append(f'{len(ex)} excluded ranges, {sum(n for _, n in ex) / M:.0f} MiB')
        if not_in(at, end, RAM): bad.append(f'window: {not_in(at, end, RAM):#x} bytes not System RAM')
        if hit(at, end, dt): bad.append('window hits a reserved-memory node')
        if end > 1 << 36: bad.append('window above 36 bits')
        low, up = adopted(out, at, kept, high)
        if KERNEL:
            real = KERNEL.run([(s, e - s) for s, e in out], kept, high, at, size)[0]
            if sorted(real) != sorted(low + up): bad.append('the kernel code adopts other runs than this model')
        runs = low + up
        got = sum(e - s for s, e in runs)
        if high and not up: bad.append('high range named, nothing adopted from it')
        if not high and any(r[1] > 1 << 32 and r[1] <= at for r in cut([r for r in out if r[1] <= at], kept)): bad.append('high strip neither kept nor named')
        if up and sum(max(e for _, e in g) - min(s for s, _ in g) for g in (low, up)) > 4 * G: bad.append('both groups above 4 GiB: high one dropped')
        if any(s < at + size and at < e for s, e in runs): bad.append('adopted: inside the window')
        if not low or max(e for _, e in low) - min(s for s, _ in low) > 4 * G: bad.append('adopted runs span more than 4 GiB: none adopted')
        if any(not_in(s, e, RAM) for s, e in runs): bad.append('adopted: not System RAM')
        if any(hit(s, e, dt) for s, e in runs): bad.append('adopted: reserved-memory node')
        if any(hit(s, e, [SCREEN]) for s, e in runs): bad.append('adopted: the external screen')
        if above:
            f, t = above[0], above[0] + above[1]
            top = cut([(max(s, f), min(e, t)) for s, e in out if s < t and e > f], kept)
            if f <= end or t > 1 << 36 or (f | t) & 0x1fffff: bad.append('above: range refused by the kernel')
            if any(not_in(s, e, RAM) for s, e in top): bad.append('above: not System RAM')
            if any(hit(s, e, dt) for s, e in top): bad.append('above: reserved-memory node')
            if any(not_in(s, e, [(x, y) for k, x, y in m if k == 7]) for s, e in top): bad.append('above: not free in the firmware map')
            if KERNEL_ABOVE and f > end:
                d = KERNEL_ABOVE.go([(s, e - s) for s, e in out], kept, high, (above[0], above[1], 3), phys=at, size=size)[1]
                if sorted(d['runs']) != sorted(top): bad.append('above: the kernel code takes other runs than this model')
            n = sum(e - s for s, e in top)
            say(f'  above the window: {len(top)} runs {[(hex(s), hex(e)) for s, e in top]}, {n / M:.1f} MiB, left out {(t - f - n) / M:.1f} MiB; all together {(usable + got + n) / G:.3f} GiB')
        # The compressor is sized (STARTUP KMEM) before the runs are adopted (EARLY_BOOT): only the window's memory counts.
        n, low = tables(at, size), ptr_range(size, usable, G, zones)
        if n > pool: bad.append(f'{n} bootstrap tables, pool {pool}')
        if low < 512 * M: bad.append(f'kmem range {low / M:.0f} MiB')
        say(f'{name}: window {at:#x}..{end:#x} usable {usable / G:.3f} GiB, excluded {len(ex)}; adopted about {len(runs)} runs {got / M:.0f} MiB; '
            f'tables {n}/{pool}; kmem range at the worst slide {low / M:.0f} MiB')
        if not quiet and hit(0xd0000000, 0xd0010000, runs): say('  note: 0xd0000000 (AudioProbe.cpp kLowBuffer, S9U path) is in an adopted run')
    return sorted(set(bad))

maps = [('/'.join(Path(p).parts[-2:]), memmap(p)) for p in a.memmap]
# Calibration: the logged ptr range of two S9U rounds must be reached by a slide inside 0..1 GiB.
for tag, size, zones, seen in (('mac1', 6 * G, 24 * G, 983 * M), ('mac17', 15 * G // 2, 24 * G, 97 * M)):
    lo, hi = ptr_range(size, size, G, zones, 5 * G), ptr_range(size, size, 0, zones, 5 * G)
    print(f'calibration {tag}: model {lo / M:.0f}..{hi / M:.0f} MiB, logged {seen // M}')
    if not lo - 64 * M <= seen <= hi + 64 * M: print('FAIL calibration'); sys.exit(1)
bad = check(SIZE, maps, KEPT)
print(f'size {SIZE:#x}:', 'OK' if not bad else 'FAIL ' + '; '.join(bad))
if a.breaks:
    first = maps[:1]; mid = 0xb00000000
    split = lambda t: [('x', [r for d in first[0][1] for r in ([d] if not d[1] < mid < d[2] else [(d[0], d[1], mid), (t, mid, mid + 2 * M), (d[0], mid + 2 * M, d[2])])])]
    no = lambda b: [k for k in KEPT if k[0] != b]
    cases = [('window past the firmware memory at 0xb9ffff000', dict(size=0x300000000), 'excluded'), ('size not in 2 MiB steps', dict(size=SIZE + M), 'refuses'),
             ('size above 16 GiB', dict(size=0x400200000), 'refuses'), ('reserved block inside the window', dict(maps=split(0)), 'excluded'),
             ('boot services block inside the window', dict(maps=split(4)), 'excluded'), ('device tree node inside the window', dict(dt=DT + [(mid, mid + M)]), 'window hits'),
             ('external screen not kept', dict(kept=no(0xb7000000)), 'external screen'), ('high strip not kept', dict(kept=no(0x880000000), high=None), 'neither kept nor named'),
             ('low carve-outs not kept', dict(kept=[k for k in KEPT if k[0] in (0xb7000000, 0x880000000)]), 'low bank left open'),
             ('old pool of 8 tables', dict(pool=8), 'bootstrap'), ('pool one short', dict(pool=tables(0x8c0004000, SIZE) - 1), 'bootstrap'),
             ('zones 24 GiB with a 12 GiB window', dict(size=0x2fe000000, zones=24 * G), 'kmem range')]
    S = (0x880000000, 0x38400000)
    cases += [('high range past the strip into the hole', dict(high=(S[0], 0x40000000), maps=[('x', first[0][1] + [(7, 0x8b8400000, 0x8b8600000)])]), 'not System RAM'),
              ('reserved node inside the strip', dict(high=S, dt=DT + [(0x890000000, 0x890100000)]), 'reserved-memory node'),
              ('high range smaller than the free run', dict(high=(S[0], 0x10000000)), 'nothing adopted'),
              ('high range inside the window', dict(high=(0x8d0000000, 0x10000000)), 'nothing adopted')]
    if ABOVE:
        r = [d for d in first[0][1] if d[1] < 0xb90000000] + [(7, 0xb90000000, 0xc00000000)]
        X = (0xb9e200000, 0x61e00000, 3); on = dict(maps=[('x', r)], above=X)
        cases += [('above: reserved node inside', dict(on, dt=DT + [(0xbc0000000, 0xbc0001000)]), 'above: reserved-memory node'),
                  ('above: range starts in the window', dict(on, above=(0xb9e000000, 0x62000000, 3)), 'above: range refused'),
                  ('above: range past the DRAM', dict(on, maps=[('x', r + [(7, 0xc00000000, 0xc10000000)])], above=(X[0], X[1] + 0x10000000, 3)), 'above: not System RAM')]
    missed = 0
    for name, kw, want in cases:
        got = check(kw.get('size', SIZE), kw.get('maps', first), kw.get('kept', KEPT), kw.get('pool', 34), kw.get('zones', 16 * G), kw.get('dt', DT), True, kw.get('high', HIGH), kw.get('above', ABOVE))
        seen = any(want in g for g in got); missed += not seen
        print(('caught ' if seen else 'MISSED ') + name + ': ' + '; '.join(got))
    print(f'breaks: {len(cases) - missed} of {len(cases)} caught')
    if missed: sys.exit(1)
sys.exit(1 if bad else 0)
