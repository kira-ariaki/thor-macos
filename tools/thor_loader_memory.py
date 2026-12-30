#!/usr/bin/env python3
"""Host check of the unused loader memory: patches-external/ThorLoader.patch (LoaderMemory.h) and patches/xnu-12377/thor-memory-loader.patch.

  thor_loader_memory.py --xnu DIR --memmap MEMMAP.TXT [--memmap ...] --iomem b0-recon.out --dts thor-live.dts --loader DIR

DIR of --xnu: as for thor_outside_kernel.py; of --loader: the patched loader's DarwinBootPkg/Driver (thor-loader of scripts/fetch-thor-sources.sh). Reads only. The loader's header
runs on the firmware's maps, the kernel's code on the table the header gives. Without the properties the kernel must give what it gives
without the patch. The named ranges of board.toml are compared with Linux, the device tree and the addresses our drivers use. Then faults.
"""
import argparse, re, struct, subprocess, sys, tempfile, tomllib
from pathlib import Path
import thor_above_kernel as up
import thor_outside_kernel as low
from thor_outside_kernel import G, M, STRIP, between, cut
ROOT = Path(__file__).resolve().parents[1]
# Never to be named: refused on sheng (hardware lock, VM, TZ tags; package/GpuMemoryPool.cpp, uefi-sheng MemoryMapLib.c) or used by our drivers.
OUT = [(0x9bb00000, 0xa2a80000, 'video, CVP, CDSP and ADSP carve-outs'), (0xb7000000, 0xbab00000, 'external screen and splash'),
       (0xd0000000, 0xd0011000, 'audio buffer and display standby page'), (0xd4d00000, 0xe3940000, 'DSM, TZ and its tags'), (0xe6440000, 1 << 32, 'fence buffer, VM, FastRPC heap')]

SHIM = r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define STATIC static __attribute__((unused))
#define CONST const
#define VOID void
#define TRUE 1
#define FALSE 0
#define MAX_UINT64 UINT64_MAX
#define EFI_PAGE_SIZE 4096
typedef uint8_t UINT8; typedef uint32_t UINT32; typedef uint64_t UINT64; typedef uint64_t UINTN; typedef uint8_t BOOLEAN;
typedef struct {UINT32 Type; UINT64 PhysicalStart, VirtualStart, NumberOfPages, Attribute;} EFI_MEMORY_DESCRIPTOR;
enum {EfiReservedMemoryType, EfiLoaderCode, EfiLoaderData, EfiBootServicesCode, EfiBootServicesData, EfiRuntimeServicesCode, EfiRuntimeServicesData, EfiConventionalMemory};
static UINT64 ReadUnaligned64(const UINT64 *p) {UINT64 v; memcpy(&v, p, 8); return v;}
static void WriteUnaligned64(UINT64 *p, UINT64 v) {memcpy(p, &v, 8);}
#include "LoaderMemory.h"
static EFI_MEMORY_DESCRIPTOR m[2][256]; static UINTN n[2];
int main(void) {
  unsigned long long a, b, c, d; UINT64 bytes; UINT8 marks[DARWIN_LOADER_MARKS * 16], avoid[64] = {0}, table[64 * 16]; unsigned k, cap;
  for (k = 0; k < 2; k++) {if (scanf("%llu", &a) != 1) return 9; n[k] = a; for (UINTN i = 0; i < n[k]; i++) {if (scanf("%llu %llx %llx %llx", &a, &b, &c, &d) != 4) return 9;
    m[k][i].Type = a; m[k][i].PhysicalStart = b; m[k][i].NumberOfPages = c; m[k][i].Attribute = d;}}
  for (k = 0; k < 4; k++) {if (scanf("%llx %llx", &a, &b) != 2) return 9; DarwinRangeSet(avoid, k, a, b);}
  if (scanf("%u", &cap) != 1) return 9;
  memset(table, 0xee, sizeof table);
  UINTN marked = DarwinLoaderMark(m[0], n[0] * sizeof **m, sizeof **m, marks);
  UINTN got = DarwinLoaderRanges(m[1], n[1] * sizeof **m, sizeof **m, marks, marked, avoid, 4, table, cap, &bytes);
  UINT64 sum = 0; UINTN used = 0;
  for (UINTN i = 0; i < cap; i++) {sum += DarwinRangeSize(table, i); if (DarwinRangeSize(table, i)) {++used; printf("%llx %llx\n", (unsigned long long)DarwinRangeBase(table, i), (unsigned long long)DarwinRangeSize(table, i));}}
  return used != got || sum != bytes || (cap < 64 && table[cap * 16] != 0xee) ? 5 : 0;
}
"""

class Loader:
    def __init__(self, src, mutate=None):
        self.tmp = tempfile.TemporaryDirectory(); t = Path(self.tmp.name); d = t / 'DarwinBootPkg/Driver'; d.mkdir(parents=True)
        for f in Path(src).iterdir():
            if f.is_file(): (d / f.name).write_bytes(f.read_bytes())
        if mutate:
            h = d / 'LoaderMemory.h'; s = h.read_text(); assert s.count(mutate[0]) == 1, mutate; h.write_text(s.replace(*mutate))
        (t / 't.c').write_text(SHIM); self.exe = str(t / 't')
        subprocess.run(['gcc', '-std=gnu11', '-w', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-I', str(d), str(t / 't.c'), '-o', self.exe], check=True)
    def run(self, first, last, avoid=(), cap=16):
        av = [*avoid, *[(0, 0)] * 4][:4]
        text = '\n'.join([f'{len(m)}\n' + '\n'.join(f'{t} {s:x} {(e - s) >> 12:x} {a:x}' for t, s, e, a in m) for m in (first, last)] + [f'{b:x} {n:x}' for b, n in av] + [str(cap)])
        r = subprocess.run([self.exe], input=text, capture_output=True, text=True)
        if r.returncode: raise RuntimeError(f'rc {r.returncode} ' + r.stderr[:200])
        return [tuple(int(x, 16) for x in l.split()) for l in r.stdout.splitlines()]

def memmap(path):
    out = []
    for l in open(path):
        m = re.match(r'\s*\d+\s+(\d+)\s+\S+\s+0x([0-9A-Fa-f]+)-0x([0-9A-Fa-f]+)\s+\d+\s+0x([0-9A-Fa-f]+)', l)
        if m: out.append((int(m[1]), int(m[2], 16), int(m[3], 16) + 1, int(m[4], 16)))
    assert len(out) > 50, path
    return out

def blocks(m):   # the model: OpenABL's blocks of 1 MiB or more, inward to 64 KiB
    return [((s + 0xffff) & ~0xffff, (e & ~0xffff) - ((s + 0xffff) & ~0xffff)) for t, s, e, a in m if t == 2 and a == 0xf and e <= 4 * G and e - s >= M]

def verify_loader(ld, maps):
    bad = []
    def attempt(name, want, *a, **k):
        try:
            got = ld.run(*a, **k)
            if got != want: bad.append(f'{name}: {[(hex(b), hex(n)) for b, n in got]}')
        except RuntimeError as e: bad.append(f'{name}: {e}')
    for name, m in maps: attempt(name, blocks(m), m, m)
    m = maps[0][1]; w = blocks(m); less = lambda *at: [b for b in w if b[0] not in at]
    B = (0xa8000000, 0xa851c000)
    free = [d for d in m if not (d[0] == 7 and d[1] <= B[0] < d[2])]
    attempt('own buffer cut from free memory', w, m, free + [(2, *B, 0x100f)])
    attempt('own buffer, attributes as OpenABL gives them', w, m, free + [(2, *B, 0xf)])
    attempt('earlier loader data in free memory', w, free + [(2, *B, 0x100f)], free + [(2, *B, 0x100f)])
    big = next(d for d in m if d[1] == 0x82800000)
    rest = [d for d in m if d is not big]
    attempt('block cut by an allocation', less(big[1]), m, rest + [(2, big[1], 0x90000000, 0xf), (4, 0x90000000, big[2], 0xf)])
    attempt('block shrunk', less(big[1]), m, rest + [(2, big[1], big[2] - 0x1000, 0xf)])
    attempt('block grown', less(big[1]), m, rest + [(2, big[1], big[2] + 0x1000, 0xf)])
    attempt('block of another type at the end', less(big[1]), m, rest + [(4, *big[1:])])
    attempt('second descriptor inside a block', less(big[1]), m, m + [(6, 0x90000000, 0x90001000, 0x100f)])
    attempt('block listed twice', less(big[1]), m, m + [big])
    for i in range(4): attempt(f'avoided range {i}', less(big[1]), m, m, avoid=[(0, 0)] * i + [(0x90000000, 0x1000)])
    attempt('avoided last byte', less(big[1]), m, m, avoid=[(big[2] - 1, 1)])
    attempt('avoided neighbours', w, m, m, avoid=[(big[2], 0x1000), (big[1] - 0x1000, 0x1000)])
    attempt('table too small', [], m, m, cap=3); attempt('no block at the start', [], rest[:0], m)
    hole = [(2, 0x8b9000000, 0x8ba000000, 0xf)]   # an address no other descriptor covers
    attempt('block above 4 GiB', w, m + hole, m + hole)
    attempt('block gone from the last map', less(big[1]), m, rest)
    many = [(2, 0x80000000 + i * 0x400000, 0x80200000 + i * 0x400000, 0xf) for i in range(33)]
    attempt('more blocks than marks', [], many, many, cap=64)
    return bad

LOADER_MUTANTS = [('attributes not asked', '(Descriptor->Attribute == DARWIN_LOADER_ATTRIBUTE) &&', '1 &&'), ('type not asked', '(Descriptor->Type == EfiLoaderData) &&', '1 &&'),
    ('4 GiB limit gone', '#define DARWIN_LOADER_LIMIT      0x100000000ULL', '#define DARWIN_LOADER_LIMIT      0x1000000000ULL'),
    ('size not compared', '(Descriptor->NumberOfPages == Size / EFI_PAGE_SIZE)', '1'), ('gone block kept', '(Same != 1) || ', '(Same > 1) || '),
    ('double kept', '(Same != 1) || ', '(Same < 1) || '), ('overlap ignored', '(Other != 0) || ', ''), ('avoid list ignored', ' || DarwinLoaderHits (Base, Size, Avoid, AvoidCount)', ''),
    ('avoid off by one', '(Base < Start + Length)', '(Base <= Start + Length)'), ('marks overflow', 'if (Count == DARWIN_LOADER_MARKS) { return 0; }', 'if (Count == DARWIN_LOADER_MARKS) { return Count; }'),
    ('table not cleared', '  for (Index = 0; Index < Capacity; Index++) { DarwinRangeSet (Table, Index, 0, 0); }\n  for (Index = 0; Index < MarkCount', '  for (Index = 0; Index < MarkCount')]

SIM = r"""
static unsigned nUse, nTab, nRef, nWr; static uint8_t tUse[1024], tTab[1024]; static uint64_t refs[8], wrs[8][2]; static int wrDone[8];
"""
HOOKS = r"""
static uint8_t *lram; static uint64_t lwaits, lstart, lgiven, sizesAt;
static uint64_t loaderKv(uint64_t pa) {if (pa < 0x80000000ull || pa >= 1ull << 32) {printf("bad address %llx\n", (unsigned long long)pa); exit(4);} return (uint64_t)(uintptr_t)lram + (pa - 0x80000000ull);}
static int loaderAdopt(ppnum_t pn) {for (unsigned i = 0; i < nRef; i++) if (refs[i] == ptoa(pn)) return 2; return pmap_adopt_outside_page(pn);}
static void loaderFlush(uint64_t va, uint64_t n) {const uint64_t pa = va - (uint64_t)(uintptr_t)lram + 0x80000000ull;
  for (unsigned i = 0; i < nWr; i++) if (!wrDone[i] && waits - lwaits >= wrs[i][1] && wrs[i][0] >= pa && wrs[i][0] < pa + n) {*(uint8_t *)(uintptr_t)loaderKv(wrs[i][0]) ^= 1; wrDone[i] = 1;}}
static void loaderGive(ppnum_t pn) {if (waits == lwaits) {printf("bad page given early\n"); exit(4);} if (!lgiven) sizesAt = max_mem; ++lgiven; vm_page_create_canonical(pn);}
#define phystokv loaderKv
#define pmap_adopt_outside_page loaderAdopt
#define FlushPoC_DcacheRegion loaderFlush
#define vm_page_create_canonical loaderGive
"""
CHECK = r"""
#undef phystokv
#undef pmap_adopt_outside_page
static void loaderMore(uint64_t outside) {
  uint64_t b, e, n = 0; const uint64_t before = max_mem;
  printf("loader level %x ready %x runs", arm_vm_loader_level, arm_vm_loader_ready);
  for (unsigned i = 0; arm_vm_loader_range(i, &b, &e); i++) printf(" %llx-%llx", (unsigned long long)b, (unsigned long long)e);
  lwaits = waits; started = 0; lram = mmap(0, 1ull << 31, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
  uint64_t valid = 0; for (uint64_t pa = 0x80000000ull; pa < 1ull << 32; pa += PAGE_SIZE) valid += pa_valid(pa);
  ml_loader_memory_start();
  if (started != (int)arm_vm_loader_ready) bad("thread", started);
  printf("\nstate %u rounds %u adopted %u waits %llu mem %llx\n", ml_loader_memory_state, ml_loader_memory_rounds, ml_loader_memory_adopted, (unsigned long long)(waits - lwaits), (unsigned long long)(max_mem - before));
  if (lgiven != ml_loader_memory_adopted) bad("given", lgiven);
  uint8_t *seen = calloc(total_pages + 1, 1);
  for (unsigned i = 0; arm_vm_outside_range(i, &b, &e); i++) for (uint64_t pa = b; pa < e; pa += PAGE_SIZE) seen[pa_index(pa)] = 1;
  for (unsigned i = 0; arm_vm_loader_range(i, &b, &e); i++) {
    printf("r %u %u %u %llx\n", ml_loader_memory_run[i][0], ml_loader_memory_run[i][1], ml_loader_memory_run[i][2], (unsigned long long)ml_loader_memory_first[i][0]);
    for (uint64_t pa = b; pa < e; pa += PAGE_SIZE) {
      const int in = arm_vm_loader_ready && pa < b + ptoa(ml_loader_memory_run[i][0]);
      if (pa_valid(pa) != in) bad("loader page validity", pa);
      if (!in) continue;
      const unsigned x = pa_index(pa); ++n;
      if (x < atop(mem_size) || x >= total_pages || ptoa((uint64_t)x) >= object_size()) bad("loader index out of the tables", pa);
      if (seen[x]++) bad("loader index shared", pa);
      if (pai_to_pa(x) != pa) bad("loader index does not lead back", pa);
      const uint64_t va = kv(pa);
      if (va < arm_vm_outside_va || va >= arm_vm_outside_va_end || (va ^ pa) & 0x1fffff) bad("loader aperture", pa);
      if (!vm_page_find_canonical(atop(pa)) != !lgiven) bad("loader page lookup", pa);
    }
  }
  for (uint64_t pa = 0x80000000ull; pa < 1ull << 32; pa += PAGE_SIZE) valid -= pa_valid(pa);
  if (valid + n) bad("valid pages", n);
}
"""

class Kernel(up.Kernel):
    def __init__(self, xnu, mutate=None): low.Kernel.__init__(self, xnu, True, mutate, True, True)
    def with_above(self, c):
        c = super().with_above(c); ml = self.extra[0]
        t = between(ml, 'enum {\n\tML_LOADER_NONE', 'STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, ml_loader_memory_start);')
        t = re.sub(r'^extern [^\n]*;\n', '', t, flags=re.M)
        c = c.replace('static int SecureDTLookupEntry', SIM + 'static int SecureDTLookupEntry', 1)
        c = c.replace('  return 1;}\nstatic void PE_parse', '  if (!strcmp(n, "darwinboot-memory-loader") && nTab) {*p = tTab; *s = nTab; return 0;}\n'
                      '  if (!strcmp(n, "darwinboot-memory-loader-use") && nUse) {*p = tUse; *s = nUse; return 0;}\n  return 1;}\nstatic void PE_parse', 1)
        c = c.replace('int main(void) {', HOOKS + t + CHECK + 'int main(void) {', 1)
        c = c.replace('  vm_first_phys = gPhysBase;', '  nUse = 8 * (unsigned)rd(); for (unsigned i = 0; i < nUse; i += 8) {uint64_t v = rd(); memcpy(tUse + i, &v, 8);}\n'
                      '  nTab = 8 * (unsigned)rd(); for (unsigned i = 0; i < nTab; i += 8) {uint64_t v = rd(); memcpy(tTab + i, &v, 8);}\n'
                      '  nRef = (unsigned)rd(); for (unsigned i = 0; i < nRef; i++) refs[i] = rd();\n'
                      '  nWr = (unsigned)rd(); for (unsigned i = 0; i < nWr; i++) {wrs[i][0] = rd(); wrs[i][1] = rd();}\n  vm_first_phys = gPhysBase;', 1)
        assert c.count(' more(pages);\n') == 1
        return c.replace(' more(pages);\n', ' more(pages); loaderMore(pages);\n')
    def load(self, out, kept, use=(), table=(), refuse=(), write=(), high=STRIP, above=(), arg=1, phys=0x8c0004000, size=0x2de000000):
        flat = lambda r: [x for p in r for x in p]
        w = [0x80000000, 0x80000000, phys, size, arg, high is not None, 8 * len(high or ()), *(high or ()), len(out), *flat(out), len(kept), *flat(kept),
             8 * len(above), *above, 0, 0, 1, 0, len(use), *use, 2 * len(table), *flat(table), len(refuse), *refuse, len(write), *flat(write)]
        r = subprocess.run([self.exe], input=' '.join(f'{x:x}' for x in w), capture_output=True, text=True, env={'ASAN_OPTIONS': 'detect_leaks=0'})
        if r.returncode: raise RuntimeError((r.stdout.splitlines() or ['?'])[-1] + ' ' + r.stderr[:300])
        l = r.stdout.splitlines(); i = next(k for k, x in enumerate(l) if x.startswith('loader level')); f = l[i].split(); v = l[i + 1].split()
        d = dict(level=int(f[2], 16), ready=int(f[4], 16), runs=[tuple(int(x, 16) for x in p.split('-')) for p in f[6:]], **{v[k]: int(v[k + 1], 16 if v[k] == 'mem' else 10) for k in range(0, len(v), 2)})
        d['each'] = [(int(a), int(b), int(c), int(e, 16)) for _, a, b, c, e in (x.split() for x in l[i + 2:])]
        return l[:i], d

def old_lines(old, out, kept, high=STRIP, above=(), arg=1):
    w = [0x80000000, 0x80000000, 0x8c0004000, 0x2de000000, arg, high is not None, 8 * len(high or ()), *(high or ()), len(out), *(x for r in out for x in r),
         len(kept), *(x for r in kept for x in r), 8 * len(above), *above, 0, 0, 1, 0]
    r = subprocess.run([old.exe], input=' '.join(f'{x:x}' for x in w), capture_output=True, text=True, env={'ASAN_OPTIONS': 'detect_leaks=0'})
    assert r.returncode == 0, r.stdout + r.stderr
    return r.stdout.splitlines()

def named(names, table, kept):
    return cut([(max(b, f), min(b + n, f + s)) for f, s in names for b, n in table if b < f + s and b + n > f], kept)

def verify_kernel(k, old, kept, names, table, quick=False):
    bad = []
    lows = [(0xa8000000, 0xf000000), (0xbab00000, 0x8df0000)]; out = lows + [STRIP]; TOP = (0xbffe00000, 0x200000, 3); FREE = (0xbffe00000, 0x1d0000)
    use = lambda level, r=names: (level, *(x for p in r for x in p))
    def attempt(name, f):
        try:
            why = f()
            if why: bad.append(f'{name}: {why}')
        except RuntimeError as e: bad.append(f'{name}: {e}')
    plain = old_lines(old, out, kept)
    def off(name, *a, o=out, level=0, **kw):
        def f():
            got, d = k.load(o, kept, *a, **kw)
            if got != old_lines(old, o, kept, **{x: y for x, y in kw.items() if x in ('high', 'above', 'arg')}): return 'the other memory differs from the kernel without the patch'
            if d['ready'] or d['state'] or d['adopted'] or d['level'] != level or (not level and d['runs']): return f'not refused: {d}'
        attempt(name, f)
    off('off'); off('off, no high group', high=None); off('off, above on', o=out + [FREE], above=TOP); off('table without names', (), table); off('names without table', use(3))
    small = [(0x82900000, 0x40000), (0xa2a80000, 0x23000), (0xe4000000, 0x30000)]; S = named(names, small, kept); pages = [(e - b) >> 12 for b, e in S]; total = sum(pages)
    assert len(S) == 3
    def level(name, tab, lv, o=out, **kw):
        w = named(names, tab, kept); n = sum(e - b for b, e in w) >> 12
        def f():
            got, d = k.load(o, kept, use(lv), tab, **kw)
            runs = lambda l: [x for x in l if x.startswith(('run', 'above', 'state'))]
            if runs(got) != runs(old_lines(old, o, kept, **kw)): return 'another group changed'
            if lv == 1 and got != old_lines(old, o, kept, **kw): return 'level 1 is not only a report'
            exp = dict(level=lv, ready=int(lv > 1), runs=w, state=(0, 3, 4)[lv - 1], rounds=(0, 10, 1)[lv - 1], waits=(0, 10, 1)[lv - 1], adopted=n * (lv == 3), mem=(n << 12) * (lv == 3))
            if any(d[x] != y for x, y in exp.items()): return f'{d} want {exp}'
            if any(e != ((b1 - b0) >> 12 if lv > 1 else 0, 0, 0, 0) for e, (b0, b1) in zip(d['each'], w)): return str(d['each'])
        attempt(f'{name}, level {lv}', f)
    for lv in (1, 2, 3): level('small', small, lv)
    level('above on', small, 3, out + [FREE], above=TOP); level('no high group', small, 3, high=None)
    level('blocks wider than the names', [(0xd0010000, 0x30000), (0xd4cf0000, 0x30000)], 3)
    if not quick: level('map', table, 1); level('map', table, 3)
    a, b, c = S
    def result(name, lv, state, each, **kw):
        def f():
            d = k.load(out, kept, use(lv), small, **kw)[1]
            if (d['state'], d['adopted'], d['mem'], d['rounds']) != (state, 0, 0, 1 if lv == 3 else 10) or d['each'] != each: return str(d)
        attempt(name, f)
    whole = [(p, 0, 0, 0) for p in pages]
    for lv, at in ((3, 1), (2, 1), (2, 10)):
        for i, (s, e) in enumerate(S):
            for where in (s, e - 1):
                n = 1 if lv == 3 else 11 - at
                result(f'late write at {where:#x}, level {lv}, round {at}', lv, 5, [(p, n * (i == j), 0, (where & ~7) * (i == j)) for j, p in enumerate(pages)], write=[(where, at)])
    result('two bad runs', 3, 5, [(pages[0], 1, 0, a[0]), whole[1], (pages[2], 1, 0, c[1] - 8)], write=[(a[0], 1), (c[1] - 8, 1)])
    result('two bad pages in one run', 3, 5, [(pages[0], 2, 0, a[0] + 0x1000), whole[1], whole[2]], write=[(a[0] + 0x1000, 1), (a[0] + 0x5000, 1)])
    result('refused first page', 3, 6, [whole[0], (0, 0, pages[1], b[0]), whole[2]], refuse=[b[0]])
    result('refused and bad', 2, 5, [(2, 0, pages[0] - 2, a[0] + 0x2000), whole[1], (pages[2], 10, 0, c[0] + 8)], refuse=[a[0] + 0x2000], write=[(c[0] + 8, 1)])
    for name, u in (('level 0', use(0)), ('level 4', use(4)), ('no names', (3,)), ('half a pair', use(3)[:-1]), ('empty name', use(3, [(0x82900000, 0)])), ('name wraps', use(3, [(0x82900000, (1 << 64) - 0x1000)])),
                    ('name not in pages', use(3, [(0x82900800, 0x10000)])), ('name above the DRAM', use(3, [(0xe4000000, 0x20000000)])), ('second name bad', use(3, [names[0], (0x40000000, 0x1000)]))): off(name, u, small)
    off('memory-outside=0', use(3), small, arg=0); off('run also free', use(3, [(0xa8000000, 0x100000)]), [(0xa8000000, 0x100000)])
    off('named twice', use(3, [names[1], names[1]]), small); off('more runs than 16', use(3), [(0x82900000 + i * 0x20000, 0x10000) for i in range(17)])
    off('no first group', use(3), small, o=[STRIP], level=3); off('nothing in the table', use(3), [(0, 0)] * 16, level=3)
    return bad

I, L = 0, 4
MUTANTS = [('level 1 maps', I, 'if (level < 2 || found == 0 || arm_vm_outside_end == 0) {\n\t\treturn;\n\t}\n\tlow &=', 'if (found == 0 || arm_vm_outside_end == 0) {\n\t\treturn;\n\t}\n\tlow &='),
    ('no first group needed', I, 'found == 0 || arm_vm_outside_end == 0) {\n\t\treturn;\n\t}\n\tlow &=', 'found == 0) {\n\t\treturn;\n\t}\n\tlow &='),
    ('unknown level', I, 'level > ARM_VM_LOADER_LEVEL_MAX', '0'), ('length not checked', I, ' ||\n\t    use_size < 3 * sizeof(uint64_t) || (use_size - sizeof(uint64_t)) % (2 * sizeof(uint64_t)) != 0', ''),
    ('names not checked', I, 'if (to <= from || ((from | to) & PAGE_MASK) != 0 || from < gDramBase || to > gPhysBase || to - gDramBase > gDramSize) {', 'if (0) {'),
    ('shared pages taken', I, 'arm_vm_outside_table[j].base < arm_vm_outside_table[i].end) {\n\t\t\t\tgood = false;', 'arm_vm_outside_table[j].base < arm_vm_outside_table[i].end) {'),
    ('too many runs taken', I, ' || found > ARM_VM_LOADER_RUNS) {', ' || found > ARM_VM_OUTSIDE_RANGES) {'), ('runs not cut to the names', I, '\t\t\tarm_vm_outside_add(MAX(base, from), MIN(end, to), reserved, reserved_size, 0);\n\t\t}\n\t}\n\t/* The first groups', '\t\t\tarm_vm_outside_add(base, end, reserved, reserved_size, 0);\n\t\t}\n\t}\n\t/* The first groups'),
    ('runs left in the shared table', I, '\tarm_vm_outside_count = first;\n\tif (!good) {', '\tif (!good) {'), ('span not wider below', I, 'low = MIN(low, arm_vm_loader_table[i].base);', ''),
    ('span not wider above', I, 'high = MAX(high, arm_vm_loader_table[i].end);', ''),
    ('difference ignored', L, 'if (bad != 0 || refused != 0) {', 'if (refused != 0) {'), ('refusal ignored', L, 'if (bad != 0 || refused != 0) {', 'if (bad != 0) {'),
    ('refusal ends the other runs', L, 'ml_loader_memory_first[i][0] = pa;\n\t\t\t\tbreak;', 'ml_loader_memory_first[i][0] = pa;\n\t\t\t\treturn;'),
    ('compared with the cache', L, '\t\t\tFlushPoC_DcacheRegion(va, PAGE_SIZE);\n\t\t\tfor (unsigned int w = 0; w < PAGE_SIZE / sizeof(uint64_t); w++) {\n\t\t\t\tconst uint64_t want = ml_above_pattern(pa + w * sizeof(uint64_t));\n\t\t\t\tconst uint64_t got = words[w];\n\n\t\t\t\tif (__improbable(got != want)) {\n\t\t\t\t\t/*', '\t\t\tfor (unsigned int w = 0; w < PAGE_SIZE / sizeof(uint64_t); w++) {\n\t\t\t\tconst uint64_t want = ml_above_pattern(pa + w * sizeof(uint64_t));\n\t\t\t\tconst uint64_t got = words[w];\n\n\t\t\t\tif (__improbable(got != want)) {\n\t\t\t\t\t/*'),
    ('level 2 uses the pages', L, 'if (arm_vm_loader_level < 3) {', 'if (0) {'), ('address of the last difference', L, 'ml_loader_memory_run[i][1]++ == 0 &&', '++ml_loader_memory_run[i][1] &&'),
    ('no wait', L, '\t\tml_loader_wait();\n\t\tstart', '\t\tstart'), ('sizes not raised', L, 'const uint64_t bytes = ptoa_64(ml_loader_memory_adopted);', 'const uint64_t bytes = 0;')]

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    for n in ('xnu', 'iomem', 'dts', 'loader'): ap.add_argument('--' + n, required=True)
    ap.add_argument('--memmap', action='append', required=True); a = ap.parse_args()
    text = (ROOT / 'board.toml').read_text(); adt = tomllib.loads(text)['os_overrides']['macos-27.3-26C5035r']['payload']['adt']
    kept = [tuple(int(x, 0) for x in r.split(':')) for r in adt['owned_memory_outside_reserved']]
    raw = bytes.fromhex(re.search(r'^(?:# )?"darwinboot-memory-loader-use" = "([0-9a-f]+)"$', text, re.M)[1]); v = struct.unpack(f'<{len(raw) // 8}Q', raw)
    slots = re.search(r'^(?:# )?"darwinboot-memory-loader" = "(0+)"$', text, re.M)[1]; assert len(slots) == 512
    names = list(zip(v[1::2], v[2::2])); print('board.toml: level', v[0], 'names', [(hex(b), hex(b + n)) for b, n in names])
    ram = [(int(x, 16), int(y, 16) + 1) for x, y in re.findall(r'^([0-9a-f]+)-([0-9a-f]+) : System RAM', Path(a.iomem).read_text(errors='replace'), re.M)]
    dts = Path(a.dts).read_text(errors='replace'); dts = dts[dts.index('reserved-memory {'):]; dt = []
    for r in re.findall(r'@[0-9a-f]+ \{[^{}]*?\breg = <0x00 (0x[0-9a-f]+) 0x00 (0x[0-9a-f]+)>', dts[:dts.index('\n\t};')]): dt.append((int(r[0], 16), int(r[0], 16) + int(r[1], 16)))
    assert len(dt) > 25, len(dt)
    maps = [('/'.join(Path(p).parts[-2:]), memmap(p)) for p in a.memmap]; bad = []; ld = Loader(a.loader)
    def ranges(names):
        why = []
        for name, m in maps:
            runs = named(names, ld.run(m, m), kept)
            for s, e in runs:
                if not any(x <= s and e <= y for x, y in ram): why.append(f'{name}: {s:#x}..{e:#x} not System RAM')
                if any(s < y and x < e for x, y in dt): why.append(f'{name}: {s:#x}..{e:#x} in a reserved-memory node')
        for b, n in names: why += [f'{b:#x}..{b + n:#x} touches {w}' for x, y, w in OUT if b < y and x < b + n]
        return why
    for name, m in maps:
        t = ld.run(m, m); r = named(names, t, kept); size = sum(e - s for s, e in r)
        print(f'{name}: loader lists {len(t)} blocks, {sum(n for _, n in t) / M:.1f} MiB; taken {len(r)} runs, {size / M:.1f} MiB {[(hex(s), hex(e), round((e - s) / M, 1)) for s, e in r]}')
    bad += ranges(names) + verify_loader(ld, maps)
    old, new = up.Kernel(a.xnu), Kernel(a.xnu); bad += verify_kernel(new, old, kept, names, ld.run(maps[-1][1], maps[-1][1]))
    print('loader memory:', 'OK' if not bad else 'FAIL'); print(*bad, sep='\n', end='\n' if bad else '')
    if bad: sys.exit(1)
    missed = 0; count = 0
    def tell(name, got):
        global missed, count
        count += 1; missed += not got; print('caught' if got else 'MISSED', name + (f' ({len(got)}): {got[0][:120]}' if got else ''))
    for b, n, w in ((0x9c900000, 0x100000, 'CDSP'), (0xd0000000, 0x20000, 'audio buffer'), (0xe1bb0000, 0x100000, 'TZ tags'), (0xe671d000, 0x100000, 'refused on sheng')): tell('named: ' + w, ranges(names + [(b, n)]))
    for name, *m in LOADER_MUTANTS: tell('loader: ' + name, verify_loader(Loader(a.loader, m), maps))
    for name, *m in MUTANTS: tell('kernel: ' + name, verify_kernel(Kernel(a.xnu, m), old, kept, names, [], True))
    print(f'faults: {count - missed} of {count} caught'); sys.exit(bool(missed))
