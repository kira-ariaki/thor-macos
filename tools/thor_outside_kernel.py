#!/usr/bin/env python3
"""Runs the kernel's own code for memory outside the window on the host: arm_vm_outside_* and the aperture (arm_vm_init.c), the index
functions (pmap_data.h), the table sizes (pmap_data.c), pmap_has_managed_page and the head of pmap_adopt_outside_page (pmap.c), cut out
of the source by text.

  thor_outside_kernel.py --xnu DIR     DIR: the build's patched xnu tree without thor-outside-high-group.patch (osfmk/...). Reads only.

Compared: without the property the patched code gives what the unpatched code gives; with it, against a model. Then faults on purpose.
"""
import argparse, random, re, shutil, struct, subprocess, sys, tempfile
from pathlib import Path
G, M = 1 << 30, 1 << 20
PATCH = Path(__file__).resolve().parents[1] / 'patches/xnu-12377/thor-outside-high-group.patch'
ABOVE = PATCH.with_name('thor-memory-above.patch')     # used by thor_above_kernel.py
LOADER = PATCH.with_name('thor-memory-loader.patch')   # used by thor_loader_memory.py
FILES = ('osfmk/arm64/arm_vm_init.c', 'osfmk/arm/pmap/pmap.c', 'osfmk/arm/pmap/pmap_data.c', 'osfmk/arm/pmap/pmap_data.h')
STRIP = (0x880000000, 0x38400000)

HEAD = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <limits.h>
typedef uint64_t pmap_paddr_t, vm_map_address_t, vm_map_size_t, vm_size_t; typedef uint32_t ppnum_t; typedef int boolean_t, kern_return_t; typedef int DTEntry;
#define SECURITY_READ_ONLY_LATE(t) t
#define PAGE_SHIFT 12
#define PAGE_SIZE 4096ull
#define PAGE_MASK 4095ull
#define atop(x) ((uint64_t)(x) >> PAGE_SHIFT)
#define ptoa(x) ((uint64_t)(x) << PAGE_SHIFT)
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define TRUE 1
#define FALSE 0
#define __probable(x) (x)
#define __improbable(x) (x)
#define os_atomic_load(p, m) (*(p))
#define kSuccess 0
#define KERN_SUCCESS 0
#define KERN_INVALID_ARGUMENT 4
#define KERN_ALREADY_IN_SET 11
#define ARM_TT_TWIG_OFFMASK 0x1fffffull
#define ARM_TT_L1_OFFMASK 0x3fffffffull
#define ROUND_L1(x) (((x) + ARM_TT_L1_OFFMASK) & ~ARM_TT_L1_OFFMASK)
#define VM_MIN_KERNEL_AND_KEXT_ADDRESS 0xffffffe000000000ull
#define PTOV_TABLE_SIZE 8
#define panic(...) do {printf("panic\n"); exit(3);} while (0)
typedef struct {pmap_paddr_t base, end;} arm_vm_excluded_range_t;
typedef struct {pmap_paddr_t pa; vm_map_address_t va; vm_size_t len;} ptov_table_entry;
static uint64_t gDramBase, gDramSize, gPhysBase, mem_size, gVirtBase = 0xfffffff007004000ull; static uint32_t argOutside = 1;
static uint8_t tOut[1024], tKept[1024], tHigh[64]; static unsigned nOut, nKept, nHigh, hasHigh;
static int SecureDTLookupEntry(void *a, const char *b, DTEntry *c) {(void)a; (void)b; *c = 1; return 0;}
static int SecureDTGetProperty(DTEntry e, const char *n, void const **p, unsigned *s) {(void)e;
  if (!strcmp(n, "darwinboot-memory-outside")) {*p = tOut; *s = nOut; return 0;}
  if (!strcmp(n, "darwinboot-memory-outside-kept") && nKept) {*p = tKept; *s = nKept; return 0;}
  if (!strcmp(n, "darwinboot-memory-outside-high") && hasHigh) {*p = tHigh; *s = nHigh; return 0;}
  return 1;}
static void PE_parse_boot_argn(const char *n, void *v, int s) {(void)s; if (!strcmp(n, "memory-outside")) *(uint32_t *)v = argOutside;}
"""
MAIN = r"""
static ptov_table_entry temp_ptov_table[PTOV_TABLE_SIZE]; static size_t ptov_index = 2;
static unsigned total_pages;
static void place(void) {
@PLACE@
}
static void aperture(void) {
@PTOV@
}
static void tables(void) {
@SIZES@
  if (outside_pages != 0) vm_outside_valid = calloc(outside_valid_size / 8 + 1, 8);
  uint64_t *const keep = vm_outside_valid; const uint64_t avail_start = 0;
#define phystokv(x) (keep)
@FIRST@
#undef phystokv
  total_pages = npages;
}
static uint64_t object_size(void) {uint64_t got = 0;
#define _vm_object_allocate(s, o, x) (got = (s))
@OBJECT@
  return got;}
static uint64_t kv(uint64_t pa) {for (size_t i = 2; i < ptov_index; i++) if (pa >= temp_ptov_table[i].pa && pa < temp_ptov_table[i].pa + temp_ptov_table[i].len) return pa - temp_ptov_table[i].pa + temp_ptov_table[i].va; return 0;}
static uint64_t rd(void) {unsigned long long v; if (scanf("%llx", &v) != 1) exit(9); return v;}
static void bad(const char *w, uint64_t at) {printf("bad %s %llx\n", w, (unsigned long long)at); exit(4);}
int main(void) {
  gDramBase = rd(); gDramSize = rd(); gPhysBase = rd(); mem_size = rd(); argOutside = (uint32_t)rd();
  hasHigh = (unsigned)rd(); nHigh = (unsigned)rd(); for (unsigned i = 0; i < nHigh; i += 8) {uint64_t v = rd(); memcpy(tHigh + i, &v, 8);}
  nOut = (unsigned)rd() * 16; for (unsigned i = 0; i < nOut; i += 8) {uint64_t v = rd(); memcpy(tOut + i, &v, 8);}
  nKept = (unsigned)rd() * 16; for (unsigned i = 0; i < nKept; i += 8) {uint64_t v = rd(); memcpy(tKept + i, &v, 8);}
  vm_first_phys = gPhysBase; vm_last_phys = gPhysBase + mem_size;
  place(); aperture(); tables();
  uint64_t b, e, pages = 0, last = 0;
  for (unsigned i = 0; arm_vm_outside_range(i, &b, &e); i++) printf("run %llx %llx\n", (unsigned long long)b, (unsigned long long)e);
  printf("span %llx %llx va %llx %llx pages %x object %llx\n", (unsigned long long)arm_vm_outside_base, (unsigned long long)arm_vm_outside_end,
         (unsigned long long)arm_vm_outside_va, (unsigned long long)arm_vm_outside_va_end, total_pages, (unsigned long long)object_size());
  uint8_t *seen = calloc(total_pages + 1, 1);
  for (unsigned i = 0; arm_vm_outside_range(i, &b, &e); i++) for (uint64_t pa = b; pa < e; pa += PAGE_SIZE) {
    if (pa_valid(pa)) bad("valid before adoption", pa);
    if (pmap_adopt_outside_page((ppnum_t)atop(pa))) bad("adoption refused", pa);
    if (!pa_valid(pa) || !pa_valid(pa + 4095)) bad("not valid after adoption", pa);
    if (pmap_adopt_outside_page((ppnum_t)atop(pa)) != KERN_ALREADY_IN_SET) bad("adopted twice", pa);
    const unsigned x = pa_index(pa);
    if (x < atop(mem_size) || x >= total_pages || ptoa((uint64_t)x) >= object_size()) bad("index out of the tables", pa);
    if (seen[x]++) bad("index shared", pa);
    if (pai_to_pa(x) != pa) bad("index does not lead back", pa);
    const uint64_t va = kv(pa);
    if (va < arm_vm_outside_va || va >= arm_vm_outside_va_end || (va ^ pa) & 0x1fffff) bad("aperture", pa);
    if (pages && va == last) bad("aperture shared", pa);
    last = va; ++pages;
    if (!pmap_has_managed_page((ppnum_t)atop(pa), (ppnum_t)atop(pa))) bad("has_managed", pa);
  }
  uint64_t count = 0;                       /* every page below the window: valid exactly when adopted */
  for (uint64_t pa = 0x80000000ull; pa < gPhysBase; pa += PAGE_SIZE) count += pa_valid(pa);
  if (count != pages) bad("valid pages", count);
  for (size_t i = 2; i < ptov_index; i++) for (size_t j = 2; j < i; j++)
    if (temp_ptov_table[i].va < temp_ptov_table[j].va + temp_ptov_table[j].len && temp_ptov_table[j].va < temp_ptov_table[i].va + temp_ptov_table[i].len) bad("aperture overlap", i);
  if (pa_index(gPhysBase) != 0 || pai_to_pa(0) != gPhysBase || !pa_valid(gPhysBase) || pa_valid(gPhysBase + mem_size)) bad("window", 0);
  printf("adopted %llx\n", (unsigned long long)pages);
}
"""

def between(text, start, end, keep_end=False):
    i = text.index(start); j = text.index(end, i + len(start))
    return text[i:j + (len(end) if keep_end else 0)]

def function(text, name):
    m = list(re.finditer(r'^' + name + r'\(', text, re.M)); assert len(m) == 1, name
    i = text.rindex('\n\n', 0, m[0].start()) + 2; body = text[i:text.index('\n}\n', m[0].start()) + 3]
    return re.sub(r'/\*.*?\*/', '', body, flags=re.S)

class Kernel:
    """The code of one source tree, compiled. patched: with the group patch. mutate: (file index, old text, new text)."""
    def __init__(self, xnu, patched=True, mutate=None, above=False, loader=False):
        self.tmp = tempfile.TemporaryDirectory(); t = Path(self.tmp.name)
        for f in FILES:
            (t / f).parent.mkdir(parents=True, exist_ok=True); shutil.copy(Path(xnu) / f, t / f)
        if patched: subprocess.run(['patch', '-s', '-p1', '-F0', '-i', str(PATCH)], cwd=t, check=True)
        if above:
            for f in ('osfmk/arm64/machine_routines.c', 'osfmk/vm/vm_resident.c'):
                (t / f).parent.mkdir(parents=True, exist_ok=True); shutil.copy(Path(xnu) / f, t / f)
            subprocess.run(['patch', '-s', '-p1', '-F0', '-i', str(ABOVE)], cwd=t, check=True)
        if loader: subprocess.run(['patch', '-s', '-p1', '-F0', '-i', str(LOADER)], cwd=t, check=True)
        s = [(t / f).read_text() for f in FILES + (('osfmk/arm64/machine_routines.c', 'osfmk/vm/vm_resident.c') if above else ())]
        if mutate:
            n, old, new = mutate; assert s[n].count(old) == 1, (s[n].count(old), old); s[n] = s[n].replace(old, new)
        init, pmap, data, head = s[:4]; self.extra = s[4:]
        c = HEAD + between(init, '#define ARM_VM_OUTSIDE_RANGES', '\n/*\n * Bounds of the kernelcache')
        c += 'static pmap_paddr_t vm_first_phys, vm_last_phys;\n'
        c += re.sub(r'\s+= [^;]*;', lambda m: m[0], between(pmap, 'SECURITY_READ_ONLY_LATE(pmap_paddr_t)   vm_outside_first_phys', '\nSECURITY_READ_ONLY_LATE(boolean_t)      pmap_initialized'))
        c += '\n'
        for f in ('pa_outside_page',) * patched + ('pa_valid', 'pa_index', 'pai_to_pa'): c += function(head, f)
        for f in ('arm_vm_outside_pair', 'arm_vm_outside_add', 'arm_vm_outside_init') + ('arm_vm_outside_high_init',) * patched + ('arm_vm_above_init', 'arm_vm_above_range') * above + ('arm_vm_loader_init', 'arm_vm_loader_range') * loader + ('arm_vm_outside_range',):
            c += function(init, f)
        c += function(pmap, 'pmap_has_managed_page')
        c += between(function(pmap, 'pmap_adopt_outside_page'), 'kern_return_t', 'const vm_map_address_t va') + '  vm_outside_valid[page / 64] |= bit; return KERN_SUCCESS;\n}\n'
        sizes = between(data, '\textern pmap_paddr_t arm_vm_outside_base', '\t/* The pv_head_table and pp_attr_table both')
        first = between(data, '\tif (outside_pages != 0) {', '\tavail_start = PMAP_ALIGN(avail_start + outside_valid_size')
        obj = pmap.index('pmap_object, VM_MAP_SERIAL_SPECIAL);'); obj0 = pmap.index('*/\n', pmap.rindex('/* A page\'s offset in the object', 0, obj)) + 3
        c += MAIN.replace('@PLACE@', between(init, '\tarm_vm_outside_init();\n', '#endif // ARM_LARGE_MEMORY')) \
                 .replace('@PTOV@', between(init, '\tif (arm_vm_outside_end != 0) {\n\t\t/* The span of memory outside: translated', '\t// Sort in descending')) \
                 .replace('@SIZES@', sizes).replace('@FIRST@', first).replace('@OBJECT@', pmap[obj0:pmap.index('\n', obj)])
        if above: c = self.with_above(c)
        (t / 'k.c').write_text(c); self.exe = str(t / 'k')
        subprocess.run(['gcc', '-std=gnu11', '-w', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', str(t / 'k.c'), '-o', self.exe], check=True)
    def run(self, out, kept, high=None, phys=0x8c0004000, size=0x2de000000, dram=(0x80000000, 0x80000000), arg=1):
        """out, kept: (base, size) lists; high: None or a tuple of u64 values, normally (base, size). -> (list of (base, end), other lines)"""
        w = [*dram, phys, size, arg, high is not None, 8 * len(high or ()), *(high or ()), len(out), *(x for r in out for x in r), len(kept), *(x for r in kept for x in r)]
        r = subprocess.run([self.exe], input=' '.join(f'{int(x):x}' for x in w), capture_output=True, text=True, env={'ASAN_OPTIONS': 'detect_leaks=0'})
        if r.returncode: raise RuntimeError((r.stdout.splitlines() or ['?'])[-1] + ' ' + r.stderr[:200])
        l = r.stdout.splitlines()
        return [tuple(int(x, 16) for x in x.split()[1:]) for x in l if x.startswith('run')], [x for x in l if not x.startswith('run')]

def cut(runs, kept):
    for b, n in kept:
        runs = [p for s, e in runs for p in (((s, e),) if b + n <= s or b >= e else ((s, min(e, b)), (max(s, b + n), e))) if p[0] < p[1]]
    return runs

def model(out, kept, high):
    low = cut([(b, b + n) for b, n in out if b >= 2 * G and b + n <= 4 * G], kept)
    if not low or not high: return low
    f, t = high[0], high[0] + high[1]
    return low + cut([(b, b + n) for b, n in out if b >= f and b + n <= t], [(b, n) for b, n in kept if not (b <= f and b + n >= t)])

def cases(kept, rng):
    """(name, out, kept, property)"""
    low = [(0x81c00000, 0x100000), (0x9b300000, 0x800000), (0xc8000000, 0x10000000)]
    yield 'thor', low + [STRIP], kept, STRIP
    yield 'reset page at the top of the strip', low + [(STRIP[0], STRIP[1] - 0x10000)], kept, STRIP
    yield 'strip in two', low + [(0x880000000, 0x10000000), (0x890200000, 0x28200000)], kept, STRIP
    yield 'kept block inside the strip', low + [STRIP], kept + [(0x890000000, 0x3000)], STRIP
    yield 'kept block at the edge of the strip', low + [STRIP], kept + [(0x8b8000000, 0x1000000)], STRIP
    yield 'run past the named range', low + [(0x880000000, 0x38600000)], kept, STRIP
    for i in range(12):
        def some(a, b, n):
            at = sorted(rng.sample(range(a >> 16, b >> 16), 2 * n)); return [(x << 16, (y - x) << 16) for x, y in zip(at[::2], at[1::2])]
        o = some(2 * G, 4 * G, rng.randint(1, 6)) + some(STRIP[0], sum(STRIP), rng.randint(1, 5))
        k = [(b << 12, rng.randint(1, 3000) << 12) for b in rng.sample(range(2 * G >> 12, 4 * G >> 12), 5)] + [(b << 12, rng.randint(1, 3000) << 12) for b in rng.sample(range(STRIP[0] >> 12, sum(STRIP) >> 12), 3)]
        k = [(b, n) for b, n in k if b + n <= 4 * G or b > 4 * G]
        yield f'random {i}', o, k + [(0x880000000, 0x40000000)], STRIP

def verify(new, old, kept):
    """-> list of faults"""
    bad = []
    def attempt(name, f):
        try:
            why = f()
            if why: bad.append(f'{name}: {why}')
        except RuntimeError as e: bad.append(f'{name}: {e}')
    rng = random.Random(191)
    for name, out, k, high in cases(kept, rng):
        attempt(name + ', off', lambda: None if new.run(out, k) == old.run(out, k) else 'differs from the unpatched kernel')
        def on():
            got, want = new.run(out, k, high)[0], model(out, k, high)
            return None if sorted(got) == sorted(want) else f'runs {[(hex(a), hex(b)) for a, b in got][-3:]} want {[(hex(a), hex(b)) for a, b in want][-3:]}'
        attempt(name + ', on', on)
    low = [(0xc8000000, 0x10000000)]; out = low + [STRIP]
    same = lambda o, k, high, **kw: (lambda: None if new.run(o, k, high, **kw) == old.run(o, k, **kw) else 'group not refused')
    attempt('no low runs', same([STRIP], kept, STRIP)); attempt('memory-outside=0', same(out, kept, STRIP, arg=0))
    attempt('short property', same(out, kept, STRIP[:1])); attempt('long property', same(out, kept, STRIP * 2))
    attempt('empty range', same(out, kept, (STRIP[0], 0))); attempt('range wraps', same(out, kept, (STRIP[0], (1 << 64) - 0x1000)))
    attempt('range not in pages', same(out, kept, (STRIP[0], STRIP[1] + 0x800)))
    attempt('range inside the named DRAM', same(low + [(0xe0000000, 0x100000)], [(0xe0000000, 0x100000)], (0xe0000000, 0x100000)))
    attempt('range reaches the window', same(out + [(0x8c0000000, 0x100000)], [], (STRIP[0], 0x40100000)))
    big = (0x700000000, 0x180000000)
    attempt('both groups above 4 GiB', same(low + [(0x80000000, 0x100000), big], [], big))
    many = [(0x880000000 + i * 0x400000, 0x200000) for i in range(63)]
    attempt('more runs than the table holds', same(low + many, [], STRIP))
    return bad

MUTANTS = [
    ('group on without the property', 0, 'arm_vm_outside_high_base = low;', 'arm_vm_outside_high_base = low + 0x200000;'),
    ('kept entries ignored in the strip', 0, 'r_base <= arm_vm_outside_release_from && r_end >= arm_vm_outside_release_to', 'r_base >= arm_vm_outside_release_from'),
    ('kept entry not released', 0, 'arm_vm_outside_release_to = to;', 'arm_vm_outside_release_to = 0;'),
    ('runs past the range taken', 0, 'base < from || end > to) {', 'base < from) {'),
    ('range not bound to the window', 0, 'to > gPhysBase || ((from', '((from'),
    ('range may lie in the named DRAM', 0, 'from < gDramBase + gDramSize || ', ''),
    ('no limit on the addresses', 0, ' ||\n	    (high - low) + (arm_vm_outside_end - arm_vm_outside_base) > ((pmap_paddr_t)4 << 30)', ''),
    ('group without a first group', 0, 'arm_vm_outside_end == 0 || arm_vm_outside_count >=', 'arm_vm_outside_count >='),
    ('full table accepted', 0, 'arm_vm_outside_count >= ARM_VM_OUTSIDE_RANGES || low <', 'low <'),
    ('count not put back', 0, '((pmap_paddr_t)4 << 30)) {\n		arm_vm_outside_count = first;', '((pmap_paddr_t)4 << 30)) {'),
    ('property size not checked', 0, 'range_size != 2 * sizeof(uint64_t) || ', ''),
    ('page alignment not checked', 0, ' || ((from | to) & PAGE_MASK) != 0', ''),
    ('aperture of the second group on the first', 0, 'arm_vm_outside_va + (arm_vm_outside_end - arm_vm_outside_base);', 'arm_vm_outside_va;'),
    ('aperture too short', 0, ' +\n		    (arm_vm_outside_high_end - arm_vm_outside_high_base);', ';'),
    ('second index on the first', 2, 'vm_outside_first_index + outside_low_pages;', 'vm_outside_first_index;'),
    ('tables too short', 2, 'outside_low_pages + (unsigned int)atop(arm_vm_outside_high_end - arm_vm_outside_high_base);', 'outside_low_pages;'),
    ('valid bits shared', 3, '*page = (vm_outside_high_first_index - vm_outside_first_index) +\n		    (unsigned int)', '*page = (unsigned int)'),
    ('pa_index without the group', 3, 'if (pa >= vm_outside_high_first_phys) {', 'if (0) {'),
    ('pai_to_pa without the group', 3, 'if (pai >= vm_outside_high_first_index) {', 'if (0) {'),
    ('pmap object too small', 1, '(vm_outside_last_phys - vm_outside_first_phys) + outside_high_size,', '(vm_outside_last_phys - vm_outside_first_phys),'),
    ('has_managed stops at the first group', 1, 'MAX(vm_outside_last_phys, vm_outside_high_last_phys)', 'vm_outside_last_phys'),
    ('default index not the largest', 1, 'vm_outside_high_first_index = UINT_MAX;', 'vm_outside_high_first_index = 0;'),
]

if __name__ == '__main__':
    import tomllib
    ap = argparse.ArgumentParser(); ap.add_argument('--xnu', required=True); a = ap.parse_args()
    adt = tomllib.loads((Path(__file__).resolve().parents[1] / 'board.toml').read_text())['os_overrides']['macos-27.3-26C5035r']['payload']['adt']
    kept = [tuple(int(x, 0) for x in r.split(':')) for r in adt['owned_memory_outside_reserved']]
    old, new = Kernel(a.xnu, False), Kernel(a.xnu)
    bad = verify(new, old, kept)
    print('patched kernel code:', 'OK' if not bad else 'FAIL'); print(*bad, sep='\n', end='\n' if bad else '')
    missed = 0
    for name, *m in MUTANTS:
        got = verify(Kernel(a.xnu, True, m), old, kept); missed += not got
        print('caught' if got else 'MISSED', name + (f' ({len(got)}): {got[0][:110]}' if got else ''))
    print(f'faults: {len(MUTANTS) - missed} of {len(MUTANTS)} caught')
    sys.exit(bool(bad or missed))
