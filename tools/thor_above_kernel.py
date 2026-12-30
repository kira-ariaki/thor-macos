#!/usr/bin/env python3
"""Runs the kernel's own code for the memory above the window (patches/xnu-12377/thor-memory-above.patch) on the host: the range and its
runs, index, tables and aperture (as thor_outside_kernel.py), the page tree of vm_resident.c, and the check thread of
machine_routines.c against simulated memory with a cache, a late writer and refused loads.

  thor_above_kernel.py --xnu DIR     DIR: as for thor_outside_kernel.py. Reads only.

Without the property the result must equal that of the kernel without this patch. Then faults on purpose.
"""
import argparse, random, re, subprocess, sys, tomllib
from pathlib import Path
import thor_outside_kernel as low
from thor_outside_kernel import G, M, STRIP, between, cut, function, model
TOP = (0xb9e200000, 0x61e00000)
FREE = (0xb9e010000, 0xbfffd0000 - 0xb9e010000)   # the loader's run above the window with the map of R05, 64 KiB steps

TREE = r"""
typedef struct vm_page {int x;} *vm_page_t; typedef uint64_t vm_offset_t; typedef uint32_t vm_page_packed_t;
#define VM_PAGE_NULL ((vm_page_t)0)
#define VM_PAGE_PACKED_PTR 0
#define VM_PAGE_PACKED_PTR_ALIGNMENT 64
#define ZALIGN_64 63
#define __startup_func
#define fls(x) (32 - __builtin_clz(x))
#define assert(x) do {if (!(x)) {printf("bad assert " #x "\n"); exit(4);}} while (0)
#define VM_ASSERT_POINTER_PACKABLE(a, b)
#define os_atomic_store(p, v, m) (*(p) = (v))
#define LCK_GRP_DECLARE(a, b) int a
#define LCK_MTX_DECLARE(a, b) int a
#define lck_mtx_lock(x)
#define lck_mtx_unlock(x)
#define __abortlike
#define __mockable
#define __unused
#include <sys/mman.h>
static uint8_t *arena, *arenaAt; static vm_page_t pageArray; static ppnum_t vm_pages_first_pnum, pmap_first_pnum; static uint32_t vm_pages_count;
static void *zalloc_permanent(uint64_t n, uint64_t mask) {arenaAt = (uint8_t *)(((uintptr_t)arenaAt + mask) & ~(uintptr_t)mask); void *p = arenaAt; arenaAt += n + 64;
  if (n > 64) {memset((uint8_t *)p + n, 0xff, 1024); arenaAt += 1024;}   /* behind a tree node lies somebody else's data */
  return p;}
static uint32_t VM_PACK_POINTER(uint64_t p, int k) {(void)k; return p ? (uint32_t)((p - (uintptr_t)arena) >> 6) : 0;}
static uint64_t VM_UNPACK_POINTER(uint32_t p, int k) {(void)k; return p ? (uint64_t)(uintptr_t)arena + ((uint64_t)p << 6) : 0;}
#define VM_PAGE_PACK_PTR(p) VM_PACK_POINTER((uint64_t)(uintptr_t)(p), 0)
#define VM_PAGE_UNPACK_PTR(p) VM_UNPACK_POINTER(p, 0)
static int vm_page_in_array(vm_page_t p) {(void)p; return 0;}
static vm_page_t vm_page_get(uint32_t i) {return pageArray + i;}
"""
THREAD = r"""
#undef __improbable
#define __improbable(x) (x)
typedef int wait_result_t; typedef void *event_t; typedef void *thread_t;
#define NSEC_PER_MSEC 1000000ull
#define NSEC_PER_SEC 1000000000u
#define THREAD_UNINT 0
#define THREAD_CONTINUE_NULL 0
#define ptoa_64(x) ((uint64_t)(x) << PAGE_SHIFT)
static uint64_t max_mem, max_mem_actual, mem_actual, sane_size; static struct {uint64_t max_mem;} machine_info;
static uint8_t *ram; static uint64_t now, refuseAt, writeAt, writeRound, waits, started, simBase, adoptedEarly; static int writeDone, noGpu;
static volatile uint32_t gpuWord = 1;
#define native_adreno_owned_above (*(noGpu == 1 ? (volatile uint32_t *)0 : &gpuWord))
static uint64_t mach_absolute_time(void) {return now += 1000000;}
static void absolutetime_to_nanoseconds(uint64_t a, uint64_t *b) {*b = a;}
static uint64_t simkv(uint64_t pa) {return (uint64_t)(uintptr_t)ram + (pa - simBase);}
static uint64_t cleaned;
/* A device's write reaches the CPU only once the line has left the cache: at the next flush of the page. */
static void FlushPoC_DcacheRegion(uint64_t va, uint64_t n) {uint64_t pa = va - (uint64_t)(uintptr_t)ram + simBase; ++cleaned;
  if (writeAt && !writeDone && waits >= writeRound && writeAt >= pa && writeAt < pa + n) {*(uint8_t *)(uintptr_t)simkv(writeAt) ^= 1; writeDone = 1;}}
static void assert_wait_timeout(event_t e, int a, uint32_t t, uint32_t s) {(void)e; (void)a; if (t < 60 || s != NSEC_PER_SEC) {printf("bad wait\n"); exit(4);} ++waits;}
static void thread_block(int x) {(void)x;}
static int sim_adopt(ppnum_t pn) {if (refuseAt && ptoa(pn) == refuseAt) return 2; return pmap_adopt_outside_page(pn);}
static uint64_t given; static void vm_page_create_canonical(ppnum_t pn) {if (!pa_valid(ptoa(pn)) || !waits) {printf("bad page given early\n"); exit(4);} vm_pages_radix_insert(pn, (vm_page_t)zalloc_permanent(8, 63)); ++given;}
static void thread_deallocate(thread_t t) {(void)t;}
static int kernel_thread_start(void (*f)(void *, wait_result_t), void *p, thread_t *t) {(void)t; started = 1; f(p, 0); return 0;}
#define pmap_adopt_outside_page sim_adopt
#define phystokv simkv
"""
RUN = r"""
#undef pmap_adopt_outside_page
#undef phystokv
static void more(uint64_t pages) {
  uint64_t b, e, n = 0, inserted = 0; const uint64_t span = (arm_vm_outside_end - arm_vm_outside_base) + (arm_vm_outside_high_end - arm_vm_outside_high_base);
  printf("above level %x runs", arm_vm_above_level);
  for (unsigned i = 0; arm_vm_above_range(i, &b, &e); i++) printf(" %llx-%llx", (unsigned long long)b, (unsigned long long)e);
  printf("\nabove end %llx\n", (unsigned long long)arm_vm_above_end);
  arena = arenaAt = mmap(0, 1ull << 32, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0); arenaAt += 4096;
  pageArray = mmap(0, 1ull << 26, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
  pmap_first_pnum = atop(gDramBase); vm_pages_first_pnum = atop(gPhysBase) + 5000; vm_pages_count = atop(mem_size) - 5000;
  vm_pages_radix_startup();
  if (arm_vm_above_end == 0) {
    ml_above_memory_start(); if (started) bad("thread without the group", 0);
    if (vm_page_find_canonical(atop(gPhysBase + mem_size)) || vm_page_find_canonical(atop(0xbc0000000ull))) bad("page above the array", 0);
    if (vm_page_find_canonical(vm_pages_first_pnum + 7) != pageArray + 7) bad("array page", 0);
    return;
  }
  for (unsigned i = 0; arm_vm_outside_range(i, &b, &e); i++) for (uint64_t pa = b; pa < e; pa += PAGE_SIZE) {vm_pages_radix_insert(atop(pa), (vm_page_t)zalloc_permanent(8, 63)); ++inserted;}
  if (atop(arm_vm_above_end) > atop(1ull << 36)) bad("reach", 0);
  const uint32_t top = total_pages; uint8_t *seen = calloc(top + 1, 1);
  if (pa_valid(arm_vm_above_base) || pa_valid(arm_vm_above_end)) bad("valid before", 0);
  if (pmap_has_managed_page(atop(arm_vm_above_base), atop(arm_vm_above_end) - 1)) bad("managed before", 0);
  simBase = arm_vm_above_base; ram = mmap(0, arm_vm_above_end - arm_vm_above_base, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
  max_mem = 1000; ml_above_memory_start(); if (!started) bad("no thread", 0);
  printf("state %u written %u rounds %u bad %u adopted %u first %llx waits %llu mem %llx\n", ml_above_memory_state, ml_above_memory_pages, ml_above_memory_rounds, ml_above_memory_bad,
         ml_above_memory_adopted, (unsigned long long)ml_above_memory_first[0], (unsigned long long)waits, (unsigned long long)(max_mem - 1000));
  if (given != ml_above_memory_adopted) bad("given", given);
  if (ml_above_memory_state == ML_ABOVE_REFUSED) return;
  for (unsigned i = 0; arm_vm_above_range(i, &b, &e); i++) for (uint64_t pa = b; pa < e; pa += PAGE_SIZE) {
    const unsigned x = pa_index(pa); ++n;
    if (!pa_valid(pa)) bad("above not valid", pa);
    if (x < atop(mem_size) + atop(span) || x >= top || ptoa((uint64_t)x) >= object_size()) bad("above index out of the tables", pa);
    if (seen[x]++) bad("above index shared", pa);
    if (pai_to_pa(x) != pa) bad("above index does not lead back", pa);
    const uint64_t va = kv(pa);
    if (va < arm_vm_outside_va + span || va >= arm_vm_outside_va_end || (va ^ pa) & 0x1fffff) bad("above aperture", pa);
    if (!pmap_has_managed_page(atop(pa), atop(pa))) bad("above has_managed", pa);
    if (!vm_page_find_canonical(atop(pa)) != !given) bad("above page lookup", pa);
  }
  uint64_t count = 0;
  for (uint64_t pa = gPhysBase + mem_size; pa < 1ull << 36; pa += PAGE_SIZE) {count += pa_valid(pa); if (!pa_valid(pa) && vm_page_find_canonical(atop(pa))) bad("lookup of a page left out", pa);}
  if (count != n) bad("valid pages above", count);
  uint32_t cursor = 0; ppnum_t pn, prev = 0; uint64_t walked = 0;
  while (vm_pages_radix_next(&cursor, &pn)) {if (pn <= prev) bad("walk order", pn); prev = pn; ++walked;}
  if (walked != inserted + given) bad("walk", walked);
  if (vm_page_find_canonical(vm_pages_first_pnum + 7) != pageArray + 7) bad("array page", 0);
}
"""

class Kernel(low.Kernel):
    def with_above(self, c):
        ml, vm = (re.sub(r'\n#if DEBUG \|\| DEVELOPMENT\n.*?\n#endif /\* DEBUG \|\| DEVELOPMENT \*/\n', '\n', x, flags=re.S) for x in self.extra)
        c = c.replace('static uint8_t tOut[1024]', '#define real_phys_size mem_size\nstatic uint8_t tAbove[64]; static unsigned nAbove;\nstatic uint8_t tOut[1024]')
        c = c.replace('  return 1;}\nstatic void PE_parse', '  if (!strcmp(n, "darwinboot-memory-above") && nAbove) {*p = tAbove; *s = nAbove; return 0;}\n  return 1;}\nstatic void PE_parse')
        tree = re.sub(r'STARTUP\([^;]*;\n', '', between(vm, '/*\n * The tree also holds the pages above', '__startup_func') + between(vm, '#define VM_PAGE_RADIX_FANOUT_SHIFT', '/*\n * The tree also holds')
                      + between(vm, '__startup_func\n__attribute__((noinline))\nstatic vm_page_radix_node_t', '\nvm_page_t\nvm_page_create('))
        tree = tree.replace('extern uint64_t arm_vm_above_base, arm_vm_above_end;\n', '')
        i = tree.rfind('/*'); j = tree.rfind('}\n'); tree = tree[:j + 2] if i > j else tree
        t = between(ml, 'enum {\n\tML_ABOVE_NONE', 'STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, ml_above_memory_start);')
        t = re.sub(r'^extern [^\n]*;\n', '', t, flags=re.M)
        i = c.index('int main(void) {')
        c = c[:i] + TREE + tree + THREAD + t + RUN + c[i:]
        c = c.replace('  vm_first_phys = gPhysBase;', '  nAbove = (unsigned)rd(); for (unsigned i = 0; i < nAbove; i += 8) {uint64_t v = rd(); memcpy(tAbove + i, &v, 8);}\n'
                      '  refuseAt = rd(); writeAt = rd(); writeRound = rd(); noGpu = (int)rd(); gpuWord = noGpu != 2;\n  vm_first_phys = gPhysBase;', 1)
        return c.replace('  printf("adopted %llx\\n", (unsigned long long)pages);\n', '  printf("adopted %llx\\n", (unsigned long long)pages); more(pages);\n')
    def __init__(self, xnu, mutate=None): super().__init__(xnu, True, mutate, True)
    def go(self, out, kept, high=STRIP, above=None, refuse=0, write=0, at=1, nogpu=0, phys=0x8c0004000, size=0x2de000000, arg=1):
        """-> (lines of the kernel without this patch, dict of the rest)"""
        a = above or ()
        w = [0x80000000, 0x80000000, phys, size, arg, high is not None, 8 * len(high or ()), *(high or ()), len(out), *(x for r in out for x in r),
             len(kept), *(x for r in kept for x in r), 8 * len(a), *a, refuse, write, at, nogpu]
        r = subprocess.run([self.exe], input=' '.join(f'{x:x}' for x in w), capture_output=True, text=True, env={'ASAN_OPTIONS': 'detect_leaks=0'})
        if r.returncode: raise RuntimeError((r.stdout.splitlines() or ['?'])[-1] + ' ' + r.stderr[:300])
        l = r.stdout.splitlines(); i = next(k for k, x in enumerate(l) if x.startswith('above level')); f = l[i].split()
        d = dict(level=int(f[2], 16), runs=[tuple(int(x, 16) for x in p.split('-')) for p in f[4:]], end=int(l[i + 1].split()[2], 16))
        if len(l) > i + 2: v = l[i + 2].split(); d |= {v[k]: int(v[k + 1], 16 if v[k] in ('first', 'mem') else 10) for k in range(0, len(v), 2)}
        return ([tuple(int(y, 16) for y in x.split()[1:]) for x in l[:i] if x.startswith('run')], [x for x in l[:i] if not x.startswith('run')]), d

def want(out, kept, above):
    f, t = above[0], above[0] + above[1]
    return sorted(cut([(max(b, f), min(b + n, t)) for b, n in out if b < t and b + n > f], kept))

def verify(new, old, kept):
    bad = []
    def attempt(name, f):
        try:
            why = f()
            if why: bad.append(f'{name}: {why}')
        except RuntimeError as e: bad.append(f'{name}: {e}')
    lows = [(0xc8000000, 0x10000000)]; base = lows + [STRIP, FREE]
    def off(name, out, k, above=None, high=STRIP, level=0, **kw):
        def f():
            got, d = new.go(out, k, high, above, **kw)
            if got != old.run(out, k, high, **kw): return 'the other groups differ from the kernel without the patch'
            if d['end'] or d['level'] != level or (not level and d['runs']): return f'not refused: {d}'
        attempt(name, f)
    for name, out, k, high in low.cases(kept, random.Random(5)): off(name + ', off', out + [FREE], k, None, high)
    small = [(0xbb0000000, 0x400000), (0xbc0010000, 0x210000), (0xbffe00000, 0x1d0000)]
    maps = [('R05', [FREE], []), ('three runs', small, []), ('kept block', small, [(0xbb0100000, 0x3000), (0xbc0000000, 0x20000)]), ('menu start', [], [])]
    def total(r): return sum(e - b for b, e in r) >> 12
    for name, runs, k in maps:
        out = lows + [STRIP] + runs; w = want(out, kept + k, TOP); n = total(w)
        for level, state, rounds, given in ((1, None, 0, 0), (2, 3, 10, 0), (3, 4, 1, n)):
            def f():
                got, d = new.go(out, kept + k, STRIP, (*TOP, level))
                plain = old.run(out, kept + k, STRIP)
                if got[0] != plain[0]: return 'arm_vm_outside_range changed'
                if d['level'] != level or sorted(d['runs']) != w: return f'level or runs {d}'
                if level == 1 or not n: return 'level 1 is not only a report' if d['end'] or got != plain else None
                exp = dict(state=state, written=n, rounds=rounds, bad=0, adopted=given, waits=rounds, mem=given << 12)
                if any(d.get(x) != y for x, y in exp.items()): return f'{d} want {exp}'
            attempt(f'{name}, level {level}', f)
    out = lows + [STRIP] + small; w = want(out, kept, TOP); n = total(w)
    for level, at in ((3, 1), (2, 1), (2, 7), (2, 10)):
        for where in (w[0][0], w[1][0] + 0x5ff8, w[-1][1] - 1):
            def f():
                d = new.go(out, kept, STRIP, (*TOP, level), write=where, at=at)[1]
                if (d['state'], d['adopted'], d['mem'], d['rounds'], d['bad'], d['first']) != (5, 0, 0, at, 1, where & ~7): return f'late write not handled: {d}'
            attempt(f'late write at {where:#x}, level {level}, round {at}', f)
    def f():
        d = new.go(out, kept, STRIP, (*TOP, 3), refuse=w[1][0])[1]
        if (d['state'], d['adopted'], d['waits'], d['first']) != (6, 0, 0, w[1][0]): return str(d)
    attempt('refused load', f)
    for kind, name in ((1, 'absent'), (2, 'zero default')):
        def f():
            d = new.go(out, kept, STRIP, (*TOP, 3), nogpu=kind)[1]
            if (d['state'], d['adopted'], d['mem']) != (7, 0, 0): return str(d)
        attempt('GPU driver without the map, marker ' + name, f)
    off('level 0', base, kept, (*TOP, 0)); off('level 4', base, kept, (*TOP, 4)); off('short property', base, kept, TOP); off('long property', base, kept, (*TOP, 3, 0))
    off('memory-outside=0', base, kept, (*TOP, 3), arg=0); off('not in 2 MiB steps', base, kept, (TOP[0] + 0x1000, TOP[1] - 0x1000, 3))
    off('range touches the window', base, kept, (0xb9e000000, 0x62000000, 3)); off('range below the window', base, kept, (0x880000000, 0x38400000, 3))
    off('range above 36 bits', base + [(0xff0000000, 0x20000000)], kept, (0xff0000000, 0x20000000, 3)); off('range above 2 GiB', base, kept, (0xba0000000, 0x80200000, 3), size=0x2d0000000)
    off('range wraps', base, kept, (TOP[0], (1 << 64) - 0x200000, 3)); off('empty range', base, kept, (TOP[0], 0, 3))
    many = [(0xba0000000 + i * 0x400000, 0x200000) for i in range(62)]
    off('more runs than the table holds', lows + [STRIP] + many, kept, (*TOP, 3)); off('no low runs', [FREE], kept, (*TOP, 3), level=3)
    return bad

I, P, D, H, L, V = range(6)
MUTANTS = [
    ('level 1 maps the range', I, 'if (level < 2 || found == 0', 'if (found == 0'),
    ('group without a run', I, 'level < 2 || found == 0 ||', 'level < 2 ||'),
    ('group without a first group', I, 'found == 0 || arm_vm_outside_end == 0)', 'found == 0)'),
    ('runs left in the other table', I, '\tarm_vm_outside_count = first;\n\tif (full) {', '\tif (full) {'),
    ('full table accepted', I, '\tif (full) {', '\tif (0) {'),
    ('range may touch the window', I, 'from <= gPhysBase + real_phys_size || ', ''),
    ('no size limit', I, 'to - from > ((uint64_t)2 << 30) || ', ''),
    ('no 36-bit limit', I, ' || to > (1ULL << 36)', ''),
    ('alignment not checked', I, 'to <= from || ((from | to) & ARM_TT_TWIG_OFFMASK) != 0', 'to <= from'),
    ('unknown level accepted', I, 'level > ARM_VM_ABOVE_LEVEL_MAX || ', ''),
    ('property size not checked', I, 'range_size != 3 * sizeof(uint64_t)', 'range_size < 3 * sizeof(uint64_t)'),
    ('runs not cut to the range', I, 'arm_vm_outside_add(MAX(base, from), MIN(end, to)', 'arm_vm_outside_add(base, end'),
    ('aperture on the second group', I, '\t\ttemp_ptov_table[ptov_index].va = arm_vm_outside_va + (arm_vm_outside_end - arm_vm_outside_base) +\n\t\t    (arm_vm_outside_high_end - arm_vm_outside_high_base);', '\t\ttemp_ptov_table[ptov_index].va = arm_vm_outside_va + (arm_vm_outside_end - arm_vm_outside_base);'),
    ('aperture too short', I, ' + (arm_vm_above_end - arm_vm_above_base);\n#if', ';\n#if'),
    ('pmap object too small', P, ' + outside_high_size + above_size,', ' + outside_high_size,'),
    ('has_managed ignores the group', P, 'pa <= ptoa(last) && pa < vm_above_last_phys', '0'),
    ('tables too short', D, 'outside_below_pages + (unsigned int)atop(arm_vm_above_end - arm_vm_above_base);', 'outside_below_pages;'),
    ('index on the second group', D, 'vm_outside_first_index + outside_below_pages;', 'vm_outside_first_index + outside_low_pages;'),
    ('pa_valid ends at the window', H, '(pa >= vm_first_phys) && (pa < vm_above_first_phys)', 'pa >= vm_first_phys'),
    ('pa_index without the group', H, 'if (__improbable(pa >= vm_above_first_phys)) {', 'if (0) {'),
    ('pai_to_pa without the group', H, 'if (pai >= vm_above_first_index) {', 'if (0) {'),
    ('bits shared with the first group', H, '*page = (vm_above_first_index - vm_outside_first_index) + (unsigned int)', '*page = (unsigned int)'),
    ('page tree not wider', V, '\tif (__improbable(arm_vm_above_end != 0)) {', '\tif (0) {'),
    ('lookup ends at the array', V, 'if (pnum < atop(arm_vm_above_base) || pnum >= atop(arm_vm_above_end)) {', 'if (1) {'),
    ('lookup never ends', V, 'if (pnum < atop(arm_vm_above_base) || pnum >= atop(arm_vm_above_end)) {', 'if (0) {'),
    ('walk ends at the array', V, 'const uint32_t max_index = vm_pages_radix_indexes();', 'const uint32_t max_index = vm_pages_first_pnum - pmap_first_pnum;'),
    ('difference ignored', L, 'if (ml_above_memory_bad != 0) {', 'if (0) {'),
    ('compared with the cache', L, '\t\t\tFlushPoC_DcacheRegion(va, PAGE_SIZE);\n\t\t\tfor', '\t\t\tfor'),
    ('last word not compared', L, 'w++) {\n\t\t\t\tconst uint64_t want', 'w += 2) {\n\t\t\t\tconst uint64_t want'),
    ('level 2 uses the pages', L, 'if (arm_vm_above_level < 3) {', 'if (0) {'),
    ('no wait', L, '\t\tassert_wait_timeout((event_t)&ml_above_memory_state, THREAD_UNINT, ML_ABOVE_WAIT_SECONDS, NSEC_PER_SEC);\n', ''),
    ('refused load ignored', L, 'if (!ml_above_write()) {', 'ml_above_write(); if (0) {'),
    ('GPU driver not asked', L, 'if (&native_adreno_owned_above == NULL || native_adreno_owned_above == 0) {', 'if (0) {'),
    ('zero default taken for a driver', L, ' || native_adreno_owned_above == 0) {', ') {'),
    ('memory size not raised', L, '\tmax_mem += bytes;\n\tmax_mem_actual += bytes;\n\tmem_actual += bytes;\n\tsane_size += bytes;\n\tmachine_info.max_mem += bytes;\n}\n\nstatic void\nml_above_memory_thread', '}\n\nstatic void\nml_above_memory_thread'),
]

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--xnu', required=True); a = ap.parse_args()
    adt = tomllib.loads((Path(__file__).resolve().parents[1] / 'board.toml').read_text())['os_overrides']['macos-27.3-26C5035r']['payload']['adt']
    kept = [tuple(int(x, 0) for x in r.split(':')) for r in adt['owned_memory_outside_reserved']]
    old, new = low.Kernel(a.xnu), Kernel(a.xnu)
    bad = verify(new, old, kept)
    print('kernel code, memory above:', 'OK' if not bad else 'FAIL'); print(*bad, sep='\n', end='\n' if bad else '')
    if bad: sys.exit(1)
    missed = 0
    for name, *m in MUTANTS:
        got = verify(Kernel(a.xnu, m), old, kept); missed += not got
        print('caught' if got else 'MISSED', name + (f' ({len(got)}): {got[0][:120]}' if got else ''))
    print(f'faults: {len(MUTANTS) - missed} of {len(MUTANTS)} caught')
    sys.exit(bool(missed))
