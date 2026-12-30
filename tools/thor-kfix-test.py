#!/usr/bin/env python3
"""Host test of the kfix patches: the real functions, cut from the kernel source before and after the patches, over small stand-ins.
  thor-kfix-test.py XNU_TREE_WITHOUT_KFIX      (only read; the patches are applied to copies of the files)
Level 0 must behave as the source without the patches. Then deliberate breaks, each of which must fail."""
import os, pathlib, re, shutil, subprocess as sp, sys, tempfile
PATCHES = sorted((pathlib.Path(__file__).resolve().parent.parent / 'patches/xnu-12377').glob('thor-kfix-*.patch'))
SR, DY, UB = 'osfmk/vm/vm_shared_region_pager.c', 'osfmk/vm/vm_dyld_pager.c', 'bsd/kern/ubc_subr.c'
MS, ML, MIB, VF = 'osfmk/vm/vm_map_store.c', 'bsd/kern/mach_loader.c', 'bsd/kern/kern_mib.c', 'osfmk/vm/vm_fault.c'

def func(s, name):
    m = re.search(r'^(?:static )?[\w ]+\n' + name + r'\s*\(', s, re.M)
    return s[m.start():s.index('\n}\n', m.start()) + 3]
def span(s, a, b):
    i = s.index(a); return s[i:s.index(b, i)]

STUB = r"""
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
uint32_t thor_kfix;
static int fails, checks;
#define CK(c) do { checks++; if (!(c)) { fails++; if (fails < 20) printf("FAIL level %u line %d: %s\n", thor_kfix, __LINE__, #c); } } while (0)
#undef PAGE_SIZE
#undef __unused
#define __unused
#define PAGE_SIZE 4096
#define PAGE_SHIFT 12
#define PAGE_MASK 4095
#define SIXTEENK_PAGE_SHIFT 14
#define SIXTEENK_PAGE_MASK 0x3fffULL
#undef __arm64__
#define __arm64__ 1
#define __ARM_16K_PG__ 0
#define DEVELOPMENT 1
enum { KERN_SUCCESS, KERN_NO_SPACE = 3, KERN_FAILURE = 5, KERN_RESOURCE_SHORTAGE = 6, KERN_MEMORY_ERROR = 10, KERN_ALREADY_WAITING = 37,
	KERN_CODESIGN_ERROR = 50, MACH_SEND_INTERRUPTED = 0x10000007 };
typedef int kern_return_t; typedef int vm_prot_t; typedef uint64_t vm_object_offset_t, vm_offset_t, vm_map_offset_t, vm_map_size_t;
typedef uint64_t memory_object_offset_t, mach_vm_offset_t, pmap_paddr_t, vm_size_t;
typedef enum { VM_FAULT_SUCCESS, VM_FAULT_RETRY, VM_FAULT_INTERRUPTED, VM_FAULT_MEMORY_SHORTAGE, VM_FAULT_MEMORY_ERROR,
	VM_FAULT_SUCCESS_NO_VM_PAGE, VM_FAULT_BUSY } vm_fault_return_t;
struct vm_object { bool code_signed; int paging; }; typedef struct vm_object *vm_object_t;
struct vm_page { bool vmp_cs_tainted; int vmp_q_state; }; typedef struct vm_page *vm_page_t;
struct vm_object_fault_info { uint64_t lo_offset, hi_offset; int interruptible; };
#define VM_PAGE_NULL ((vm_page_t)0)
#define VM_PROT_READ 1
#define FALSE 0
#define TRUE 1
#define VM_PAGE_ON_SPECULATIVE_Q 1
static struct vm_object obj; static struct vm_page pg = { false, 1 }; static _Alignas(8) char page_data[PAGE_SIZE];
static vm_fault_return_t script[4]; static int nscript, waits; static uint64_t seen_lo[4], seen_hi[4];
static vm_fault_return_t vm_fault_page(vm_object_t o, uint64_t off, int a, int b, int c, vm_prot_t *p, vm_page_t *m, vm_page_t *top, void *d,
    kern_return_t *e, int f, struct vm_object_fault_info *fi, void *h) {
	vm_fault_return_t r = script[nscript]; seen_lo[nscript] = fi->lo_offset; seen_hi[nscript] = fi->hi_offset; nscript++;
	fi->lo_offset += 0x100000; fi->hi_offset += 0x100000;     /* as the walk along a shadow chain does */
	if (r == VM_FAULT_SUCCESS) { *m = &pg; *top = VM_PAGE_NULL; } else if (r != VM_FAULT_SUCCESS_NO_VM_PAGE) { o->paging--; }
	return r; }
static bool vm_page_wait(int i) { return waits-- > 0; }
#define vm_page_grab_prime()
#define vm_object_lock(o)
#define vm_object_unlock(o)
#define vm_object_paging_begin(o) ((o)->paging++)
#define vm_object_paging_end(o) ((o)->paging--)
#define VM_PAGE_OBJECT(p) (&obj)
#define VM_PAGE_GET_PHYS_PAGE(p) 1u
#define phystokv(a) ((uintptr_t)page_data)
#define vm_page_validate_cs_mapped(a, b, c, d)
#define vm_page_lockspin_queues()
#define vm_page_unlock_queues()
#define vm_page_speculate(a, b)
#define vm_page_wakeup_done(a, b)
#define VM_PAGE_FREE(p)
#undef bcopy
#define bcopy(a, b, n) memcpy(b, a, n)
#define ktriage_record(...)
#define panic(...) (panics++)
static int panics, panic_on_dyld_issue = 1;
typedef struct { vm_object_t srp_backing_object; } *shared_region_pager_t;
static int shared_region_pager_slid_error, shared_region_pager_slid;
"""

def source(t):
    r = lambda f: (t / f).read_text(errors='surrogateescape')
    sr, dy, ub, ms, ml, mib, vf = map(r, (SR, DY, UB, MS, ML, MIB, VF))
    o = STUB + func(sr, 'shared_region_pager_peek') + func(dy, 'dyld_pager_peek').replace('printf(', '(void)(')
    # the two callers, from the call to the end of the error handling
    o += '''
static kern_return_t part_kr;
#define shared_region_pager_slide_part(...) part_kr
static kern_return_t sr_caller(void) { kern_return_t kr, retval = KERN_SUCCESS;
	for (int once = 0; once < 1; once++) { {
''' + span(sr, '				kr = shared_region_pager_slide_part(pager, dst_vaddr', '				continue;       /* the source page') + '''
	} }
	goto done;
done:	return retval; }
#define dyld_pager_peek(...) part_kr
#define fixup_page(...) KERN_SUCCESS
static kern_return_t dy_caller(void) { kern_return_t kr, retval = KERN_SUCCESS; uint32_t i, part = 0, mwli_page_size = 16384;
	static char buf[16384], dst[4096]; void *fixup_buffer = buf; vm_offset_t dst_vaddr = (vm_offset_t)dst; uint64_t userVA = 0;
	for (int once = 0; once < 1; once++) { {
''' + span(dy, '			retval = KERN_SUCCESS;\n			for (i = 0; i < mwli_page_size', '		} else if (fixup_page(dst_vaddr') + '		}\n' + \
        span(dy, '		if (retval != KERN_SUCCESS) {\n			ktriage_record', '		if (src_page == VM_PAGE_NULL) {') + '''
	}
	goto done;
done:	return retval; }
#undef dyld_pager_peek
struct sysctl_oid; struct sysctl_req;
enum { HW_LOCAL_FREQUENCY, HW_LOCAL_FREQUENCY_MIN, HW_LOCAL_FREQUENCY_MAX, HW_LOCAL_FREQUENCY_CLOCK_RATE };
static struct { int cpu_frequency_hz, cpu_frequency_min_hz, cpu_frequency_max_hz, cpu_clock_rate_hz; } gPEClockFrequencyInfo;
#define SYSCTL_RETURN(r, v) (v)
#define SYSCTL_OUT(r, p, n) (*(p))
''' + func(mib, 'sysctl_cpu_frequency')
    o += '''
struct vnode { const char *v_name; };
#define NULLVP ((struct vnode *)0)
struct cs_text_fixup { const char *name; uint64_t offset; uint32_t length; };
static struct cs_text_fixup cs_text_fixups[2] = { { "QuartzCore", 0x5134, 8 }, { "QuartzCore", 0x8000, 4 } }; static uint32_t cs_text_fixup_count = 2;
static bool scaled; bool ml_timebase_user_scaled(void) { return scaled; }
''' + func(ub, 'cs_timebase_fixup_match_at') + func(ub, 'cs_timebase_fixup_present')
    if 'cs_text_fixup_page_wanted' in ub:
        o += func(ub, 'cs_text_fixup_page_wanted')
    o += '''
#define VMP_CS_ALL_TRUE 1
#define VMP_CS_ALL_FALSE 0
static bool enters_bitmap(struct vnode *vnode, uint64_t mo_offset, int valid, int taint) {
	struct { int vmp_cs_validated, vmp_cs_tainted; } P = { valid, taint }, *page = &P;
''' + span(vf, '	if (page->vmp_cs_validated == VMP_CS_ALL_TRUE &&\n	    page->vmp_cs_tainted == VMP_CS_ALL_FALSE',
           '		vnode_pager_cs_check_validation_bitmap(object->pager,\n		    mo_offset,\n		    CS_BITMAP_SET') + '''		return true; }
	return false; }
#define os_add_overflow(a, b, r) __builtin_add_overflow(a, b, r)
struct mach_vm_range { uint64_t min_address, max_address; }; typedef struct { int shift; } *vm_map_t; typedef struct { uint64_t a; } vm_map_store_rsv_t;
typedef struct { uint64_t end; } vms_slot_t;
#define VM_MAP_PAGE_MASK(m) ((1ULL << (m)->shift) - 1)
#define VM_MAP_PAGE_ALIGNED(a, m) (((a) & (m)) == 0)
#define vm_map_trunc_page(a, m) ((a) & ~(uint64_t)(m))
#undef assert
#define assert(x) CK(x)
static uint64_t rnd_state;
static uint64_t early_random(void) { rnd_state = rnd_state * 6364136223846793005ULL + 1442695040888963407ULL; return rnd_state >> 7; }
#define random() ((long)(early_random() >> 8))
static uint64_t found; static vms_slot_t vm_map_store_lookup(vm_map_t m, uint64_t a) { found = a; return (vms_slot_t){ ~0ULL }; }
#define vms_slot_is_null(s) true
#define vms_end(s) ((s).end)
'''
    rf = func(ms, 'vm_map_store_find_space_random')
    k = rf.index('if (vms_slot_is_null(slot) && address + size <= vms_end(slot)) {')
    o += rf[:k] + 'return KERN_SUCCESS;\n	}\n	return KERN_NO_SPACE;\n}\n'
    m = ms.index('return vm_map_store_find_space_random(map')
    call = ms[m:ms.index(';', m) + 1]
    o += 'static kern_return_t find_random(vm_map_t map, struct mach_vm_range range, uint64_t size, uint64_t mask) {\n	vm_map_store_rsv_t *rsv = 0;\n	mask |= VM_MAP_PAGE_MASK(map);\n	' + call + '\n}\n'
    head = '	if (!(imgp->ip_flags & IMGPF_DISABLE_ASLR)) {'
    a = ml.index(head) + len(head)
    o += '''
#define vm_map_page_shift(m) ((m)->shift)
#define vm_map_get_max_aslr_slide_pages(m) (1ULL << 16)
#define vm_map_get_max_loader_aslr_slide_pages(m) (1ULL << 16)
#define vm_map_get_max_aslr_slide_section(m, o, s) (*(o) = 4, *(s) = 0x2000000)
static void slides(vm_map_t map, bool is64, int64_t *prog, int64_t *dyld) {
	struct { bool is_64bit_addr; } R = { is64 }, *result = &R;
	int64_t aslr_section_offset = 0, aslr_section_size = 0, aslr_page_offset = 0, dyld_aslr_page_offset = 0;
''' + ml[a:ml.index('		aslr_page_offset += aslr_section_offset;', a)] + '''
	*prog = aslr_page_offset; *dyld = dyld_aslr_page_offset; }
'''
    return o + MAIN

MAIN = r"""
static kern_return_t peek(int which, int n, const vm_fault_return_t *s) {
	memcpy(script, s, n * sizeof(*s)); nscript = 0; obj.paging = 0;
	struct vm_object_fault_info fi = { 0x1000, 0x9000, 1 }; static char buf[PAGE_SIZE]; typeof(*(shared_region_pager_t)0) P = { &obj };
	kern_return_t k = which == 2 ? shared_region_pager_peek(&P, 0x3000, buf, &fi) : dyld_pager_peek(&obj, 0x3000, buf, &fi);
	CK(obj.paging == 0); return k; }
#define PEEK(w, ...) peek(w, sizeof((vm_fault_return_t[]){ __VA_ARGS__ }) / sizeof(vm_fault_return_t), (vm_fault_return_t[]){ __VA_ARGS__ })
int main(void) {
	for (int l = 0; l <= 5; l++) {
		thor_kfix = PATCHED ? l : 0;
		uint32_t v = thor_kfix; typeof(*(vm_map_t)0) M4 = { 12 }, M16 = { 14 }; vm_map_t m4 = &M4, m16 = &M16;
		for (int f = 0; f < 4; f++) CK(sysctl_cpu_frequency(0, 0, f, 0) == (v >= 1 ? ENOENT : 0));
		for (int w = 2; w <= 3; w++) {
			bool on = v >= (uint32_t)w;
			CK(PEEK(w, VM_FAULT_SUCCESS) == KERN_SUCCESS);
			CK(PEEK(w, VM_FAULT_INTERRUPTED) == (on ? MACH_SEND_INTERRUPTED : KERN_MEMORY_ERROR));
			CK(PEEK(w, VM_FAULT_BUSY) == (on ? KERN_ALREADY_WAITING : KERN_MEMORY_ERROR));
			CK(PEEK(w, VM_FAULT_MEMORY_ERROR) == KERN_MEMORY_ERROR);
			CK(PEEK(w, VM_FAULT_SUCCESS_NO_VM_PAGE) == KERN_MEMORY_ERROR);
			waits = 0; CK(PEEK(w, VM_FAULT_MEMORY_SHORTAGE) == (on ? MACH_SEND_INTERRUPTED : KERN_RESOURCE_SHORTAGE));
			waits = 1; CK(PEEK(w, VM_FAULT_MEMORY_SHORTAGE, VM_FAULT_SUCCESS) == KERN_SUCCESS);
			CK(PEEK(w, VM_FAULT_RETRY, VM_FAULT_RETRY, VM_FAULT_SUCCESS) == KERN_SUCCESS && nscript == 3);
			if (on) for (int i = 0; i < 3; i++) CK(seen_lo[i] == 0x3000 && seen_hi[i] == 0x4000);
			int codes[] = { KERN_SUCCESS, MACH_SEND_INTERRUPTED, KERN_ALREADY_WAITING, KERN_MEMORY_ERROR, KERN_CODESIGN_ERROR };
			for (int i = 0; i < 5; i++) {
				bool soft = i == 1 || i == 2; part_kr = codes[i]; panics = shared_region_pager_slid_error = 0;
				kern_return_t k = w == 2 ? sr_caller() : dy_caller();
				CK(k == (i == 0 || w == 3 || (on && soft) ? codes[i] : KERN_MEMORY_ERROR));
				CK(panics == (i == 0 || (on && soft) ? 0 : 1));
				if (w == 2) CK(shared_region_pager_slid_error == panics);
			}
		}
		struct vnode q = { "QuartzCore" }, other = { "libfoo" }, noname = { 0 }; memset(page_data, 0, sizeof(page_data)); scaled = true;
		CK(enters_bitmap(&q, 0x5000, 1, 0) == (v < 4)); CK(enters_bitmap(&q, 0x8000, 1, 0) == (v < 4));
		CK(enters_bitmap(&q, 0x4000, 1, 0) && enters_bitmap(&q, 0x6000, 1, 0) && enters_bitmap(&q, 0x7000, 1, 0));
		CK(enters_bitmap(&other, 0x5000, 1, 0) && enters_bitmap(&noname, 0x5000, 1, 0) && enters_bitmap(NULLVP, 0x5000, 1, 0));
		CK(!enters_bitmap(&other, 0x5000, 0, 0) && !enters_bitmap(&other, 0x5000, 1, 1));
		static const uint32_t tb[10] = { 0xd5033fdf, 0xf9400061, 0xd53be040, 0xf9400062, 0xeb02003f, 0x54ffff81, 0x8b400800, 0x8b010000, 0xd65f03c0, 0xd53be0c0 };
		memcpy(page_data + 0x120, tb, sizeof(tb)); CK(enters_bitmap(&other, 0x5000, 1, 0) == (v < 4));
		scaled = false; CK(enters_bitmap(&other, 0x5000, 1, 0)); memset(page_data, 0, sizeof(page_data));
		uint64_t sum = 0; bool odd = false, podd = false;
		for (int i = 0; i < 4000; i++) {
			rnd_state = i; struct mach_vm_range r = { 0x100001000ULL, 0x100101000ULL };
			CK(find_random(m4, r, 0x5000, 0x3fff) == KERN_SUCCESS); CK(found >= r.min_address && found + 0x5000 <= r.max_address);
			sum = sum * 31 + found; if (found & 0x3fff) odd = true; if (v >= 5) CK((found & 0x3fff) == 0);
			int64_t p, d; slides(m4, true, &p, &d); CK(p > 0 && d > 0 && p <= 0x10000000 && d <= 0x10000000); sum = sum * 31 + p; sum = sum * 31 + d;
			if ((p | d) & 0x3fff) podd = true; if (v >= 5) CK(((p | d) & 0x3fff) == 0);
			slides(m4, false, &p, &d); sum = sum * 31 + p; slides(m16, true, &p, &d); CK(((p | d) & 0x3fff) == 0);
		}
		if (v < 5) CK(odd && podd);
		struct mach_vm_range small = { 0x1000, 0x5000 }; CK(find_random(m4, small, 0x4000, 0) == KERN_NO_SPACE); CK(find_random(m4, small, 0x9000, 0) == KERN_NO_SPACE);
		if (l == 0) printf("placement %016llx\n", (unsigned long long)sum);
	}
	printf("%d checks, %d failures\n", checks, fails); return fails != 0; }
"""

def run(t, tmp, patched, san=True):
    c = tmp / 't.c'; c.write_text(source(t), errors='surrogateescape')
    b = sp.run([os.environ.get('CC') or shutil.which('clang') or 'gcc', '-std=gnu11', '-w', '-g', '-O1', f'-DPATCHED={patched}',
                *(['-fsanitize=address,undefined', '-fno-sanitize-recover=all'] if san else []), str(c), '-o', str(tmp / 't')], capture_output=True, text=True)
    if b.returncode: return None, b.stderr[:3000]
    r = sp.run([str(tmp / 't')], capture_output=True, text=True, timeout=120, env={'ASAN_OPTIONS': 'detect_leaks=0'})
    return r.returncode, r.stdout + r.stderr[:1500]

def placement(out): return [l for l in out.splitlines() if l.startswith('placement')]

BREAKS = [
    (MIB, 'thor_kfix >= 1', 'thor_kfix >= 9'),
    (SR, 'case VM_FAULT_INTERRUPTED:\n\t\treturn thor_kfix >= 2 ? MACH_SEND_INTERRUPTED', 'case VM_FAULT_INTERRUPTED:\n\t\treturn thor_kfix >= 2 ? KERN_MEMORY_ERROR'),
    (SR, 'local_fault = *fault_info;\n', 'if (nscript == 0) local_fault = *fault_info;\n\t\tif (nscript == 0)\n'),
    (SR, '\t\t\t\t\tretval = kr;\n\t\t\t\t\tgoto done;', '\t\t\t\t\tretval = KERN_MEMORY_ERROR;\n\t\t\t\t\tgoto done;'),
    (SR, 'if (thor_kfix >= 2 && (kr ==', 'if ((kr =='),
    (DY, 'return thor_kfix >= 3 ? KERN_ALREADY_WAITING', 'return thor_kfix >= 3 ? KERN_FAILURE'),
    (DY, 'if (thor_kfix >= 3 && (retval ==', 'if (thor_kfix >= 9 && (retval =='),
    (VF, 'thor_kfix < 4 ||', 'thor_kfix < 9 ||'),
    (VF, 'thor_kfix < 4 ||', 'thor_kfix == 9 ||'),
    (UB, 'return cs_timebase_fixup_present(page_offset, (const uint8_t *)kva, PAGE_SIZE);', 'return false;'),
    (UB, 'if (vp != NULLVP && vp->v_name != NULL && strcmp(vp->v_name, f->name) == 0) {\n\t\t\treturn true;', 'if (vp != NULLVP && vp->v_name != NULL) {\n\t\t\treturn true;'),
    (MS, 'thor_kfix >= 5 ? mask :', 'thor_kfix >= 9 ? mask :'),
    (MS, 'thor_kfix >= 5 ? mask :', 'thor_kfix != 9 ? mask :'),
    (MS, '(total_size - size))) & ~mask', '(total_size))) & ~mask'),
    (ML, 'aslr_page_offset <<= aslr_shift;\n\n', 'aslr_page_offset <<= vm_map_page_shift(map);\n\n'),
    (ML, 'if (thor_kfix >= 5 && result->is_64bit_addr && aslr', 'if (result->is_64bit_addr && aslr')]

def main():
    tree = pathlib.Path(sys.argv[1]).resolve()
    with tempfile.TemporaryDirectory() as d:
        d = pathlib.Path(d); base, new = d / 'base', d / 'new'
        if len(PATCHES) != 5: sys.exit('expected 5 kfix patches')
        files = sorted({l[6:].split('\t')[0] for p in PATCHES for l in p.read_text(errors='surrogateescape').splitlines() if l.startswith('+++ b/')})
        for r in (base, new):
            for f in files:
                (r / f).parent.mkdir(parents=True, exist_ok=True); (r / f).write_bytes((tree / f).read_bytes())
        for p in PATCHES:
            a = sp.run(['git', 'apply', '-p1', str(p)], cwd=new, capture_output=True, text=True, env={**os.environ, 'GIT_CEILING_DIRECTORIES': str(d)})
            if a.returncode: sys.exit(f'{p.name}: {a.stderr}')
        if all((base / f).read_bytes() == (new / f).read_bytes() for f in files): sys.exit('FAILED: the patches changed nothing')
        rb, ob = run(base, d, 0); rn, on = run(new, d, 1)
        print('before:', ob.strip()); print('after: ', on.strip())
        if rb != 0 or rn != 0: sys.exit('FAILED')
        if placement(ob) != placement(on): sys.exit('FAILED: placement at level 0 differs from the source without the patches')
        bad = 0
        for f, o, n in BREAKS:
            s = (new / f).read_text(errors='surrogateescape')
            if o not in s: print('NOT FOUND', f, repr(o[:70])); bad += 1; continue
            (new / f).write_text(s.replace(o, n, 1), errors='surrogateescape')
            rc, out = run(new, d, 1, False)
            (new / f).write_text(s, errors='surrogateescape')
            if rc is None: bad += 1; print('NOT COMPILED', f, repr(o[:70]), out[:400])
            elif rc == 0: bad += 1; print('NOT CAUGHT', f, repr(o[:70]))
        print(f'{len(BREAKS) - bad} of {len(BREAKS)} breaks caught'); sys.exit(bad != 0)
main()
