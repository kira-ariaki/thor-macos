#!/usr/bin/env python3
"""T43 thor-bmem: proof that ThorBmem.o touches no device and maps only the validated DRAM buffer. Fails closed. Blocking step of gate5.

ThorBmem.cpp maps physical memory only in mapBuf (IOMemoryDescriptor::withAddressRange of the record DarwinBoot handed over, after
thor_bmem_map_ok), stores to it only in store() (after thor_bmem_off_ok), and cleans it with clean_dcache (osfmk/arm/caches.c).

Checks on the compiled object (llvm-objdump --macho -d -r):
  1. no SPMI arbiter immediate; no msr/dc/ic/at/tlbi/sys instruction (cache maintenance goes through clean_dcache);
  2. every relocated external symbol is on the allow-list below: no IODeviceMemory, withPhysicalAddress, ml_io_map, ml_phys_*, pmap_enter,
     IOMapPages, thor_fan_arb_phys, SPMI/PMIC/RPMh/TLMM/GENI symbol; withAddressRange is referenced (the probe is built);
  3. every withAddressRange call is preceded in its function by a call of thor_bmem_map_ok (inlined: by the compare against gValidated,
     i.e. a load relocated to gValidated) and gWhy;
Checks on the source:
  4. ThorBmem.cpp: one withAddressRange, inside mapBuf, whose first statement refuses unless thor_bmem_map_ok; mapBuf is called exactly
     twice, with gValidated and THOR_BMEM_SIZE, once kIOMapCopybackCache and once kIOMapInhibitCache; the only store through a mapping is
     store()'s, guarded by thor_bmem_off_ok; no physical address literal; no forbidden identifier;
  5. ThorBmem.h: THOR_BMEM_SIZE 0x51C000, the splash region 0xB8000000 + 0x2B00000, the 4 GiB limit, and thor_bmem_map_ok compares
     pa == validated and size == THOR_BMEM_SIZE.
  6. T52 round B7b (thor-bdisp=9): the blit's only destination is the sealed record's cacheable view gB5c, made by b5Map(nullptr, 1) =
     mapBuf(gB5c, gValidated, THOR_BMEM_SIZE, kIOMapCopybackCache) (no new mapBuf call: 4b still counts four); thor_bmem_b7_start maps it only
     after the seal (gSealed, gValidated), with thor-bdisp=9 and legacy-second=1, once (compare-exchange); b7Dst hands out gB5c.va at
     THOR_BMEM_SIZE and nothing else; the source is the second display's record read only (no store through rec / buf_va); the thread runs
     at THOR_BMEM_B7_PRI 31 (kernel_thread_start_priority), never kernel_thread_start; ThorBmem.h thor_bmem_b7_rotate is the only store
     loop of the B7 path, refuses unless dst_bytes >= THOR_BCARD_BYTES (<= THOR_BMEM_SIZE) and every store index is y * stride/4 + x with
     y < THOR_BCARD_H, x < THOR_BCARD_W (bounded loops); thor_bmem_b7_loop asks thor_bmem_b7_stopped before each blit and the rotation
     before each tile; no store of the B7 path outside thor_bmem_b7_rotate's d[...] and the record's w[...] words; no register symbol.
     In the object: the B7 entries _thor_bmem_b7_start / _thor_bmem_b7_stop are defined; no new device symbol (2).
     T54: the loop blits through thor_bmem_b7_rotate_rect (the native rectangle of the second display's damage): the same source and
     destination bounds as thor_bmem_b7_rotate plus x0 < x1 <= THOR_BCARD_W, y0 < y1 <= THOR_BCARD_H, the same single store
     d[(uint64_t)i * dw], the stop per tile (6h); b7Damage only reads the second record (6d covers it); b7CleanRange cleans gB5c only,
     offset below THOR_BMEM_SIZE and length cut to the rest of the view, through clean_dcache (6i).
  thor-bmem-no-write.py --objdump llvm-objdump OBJECT SOURCE HEADER
"""
import argparse, re, subprocess
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('obj'); p.add_argument('src'); p.add_argument('hdr')
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

dis = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', a.obj], capture_output=True, text=True)
if dis.returncode:
    raise SystemExit(f'objdump failed: {dis.stderr[-400:]}')
funcs, where, relocs, in_rel = {}, None, {}, False
for line in dis.stdout.splitlines():
    if line.startswith('Relocation information'):
        in_rel = True; continue
    if in_rel:
        m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
        if m and m.group(4) != 'ADDEND':
            relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
        continue
    m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
    if m:
        where = m.group(1); funcs[where] = []; continue
    m = re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)
    if m and where:
        funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
n_insn = sum(len(v) for v in funcs.values())
report(n_insn > 150 and len(relocs) > 10, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')

# 1
imms = [(f, op, ar) for f, ins in funcs.items() for _, op, ar in ins
        if (op in ('mov', 'movz') and re.search(r', #0xc[4-8][0-9a-f]{5}\b', ar)) or (op == 'movk' and re.search(r', #0xc[4-8][0-9a-f], lsl #16\b', ar))]
report(not imms, f'1a no SPMI arbiter immediate ({imms[:4]})')
sysw = [(f, op, ar) for f, ins in funcs.items() for _, op, ar in ins if op in ('msr', 'dc', 'ic', 'at', 'tlbi', 'sys', 'sysl')]
report(not sysw, f'1b no msr/dc/ic/at/tlbi/sys ({sysw[:4]})')

# 2
ALLOW = re.compile(r'^(_IOSleep|_PAGE_SHIFT_CONST|_PE_parse_boot_argn|__ZN15IORegistryEntry8fromPath\w*|__ZN15OSMetaClassBase12safeMetaCast\w*|'
                   r'__ZN18IOMemoryDescriptor16withAddressRangeEyyjP4task|__ZN6OSData9metaClassE|___stack_chk_fail|___stack_chk_guard|'
                   r'_absolutetime_to_nanoseconds|_arm_vm_outside_range|_bzero|_memset|_clean_dcache|_current_thread|_gIODTPlane|_gPhysBase|'
                   r'_gPhysSize|_IOLockAlloc|_IOLockLock|_IOLockUnlock|_lck_mtx_lock|_lck_mtx_unlock|_IOLockWakeup|_IOLockSleepDeadline|_clock_interval_to_deadline|_kernel_thread_start|_kernel_thread_start_priority|_native_thor_second|_mach_absolute_time|_pmap_valid_page|_thread_deallocate|_thread_set_thread_name|'
                   r'_native_thor_bmem|_thor_bmem_probe|_thor_bmem_b5_prepare|_thor_bmem_b5_sealed_pa|_thor_bmem_b7_start|_thor_bmem_b7_stop|_thor_bmem_b7_notify|__ZN\w*12_GLOBAL__N_1\w*|ltmp\d+|l_\w+|_gValidated|_gWhy|__ZL\w+|'
                   r'__ZTV\w*|__ZN\d+OS\w*|__ZNK\d+OS\w*|__ZN\d+IO\w*(release|retain)\w*)$')
syms = sorted({r for rs in relocs.values() for r in rs})
extern = [s for s in syms if not re.match(r'^(ltmp\d+|l_\.str(\.\d+)?)$', s)]
# A weak import is reached through an authenticated pointer l_<symbol>$auth_ptr$...: judged as <symbol>.
extern = sorted({('_' + m.group(1)) if (m := re.match(r'^l_(\w+)\$auth_ptr\$', s)) else s for s in extern})
bad = [s for s in extern if not ALLOW.match(s) or re.search(r'IODeviceMemory|withPhysicalAddress|ml_io|ml_phys|pmap_enter|IOMapPages|'
                                                               r'thor_fan|spmi|pmic|rpmh|tlmm|geni', s, re.I)]
report(not bad and any('withAddressRange' in s for s in extern), f'2 relocated symbols all allow-listed ({len(extern)}); refused: {bad}')
print('      symbols:', ' '.join(extern))

# 3
sites = [(f, i) for f, fins in funcs.items() for i, (ad, op, ar) in enumerate(fins)
         if op == 'bl' and any('withAddressRange' in r for r in relocs.get(ad, []))]
guarded = []
for f, i in sites:
    before = [r for ad, _, _ in funcs[f][:i] for r in relocs.get(ad, [])]
    guarded.append(any('gValidated' in r for r in before) and any('gWhy' in r for r in before) or
                   any('thor_bmem_map_ok' in r for r in before))
report(sites and all(guarded) and len(sites) <= 2,
       f'3 {len(sites)} withAddressRange call site(s), each after gValidated/gWhy are read (thor_bmem_map_ok): {[(f, g) for (f, _), g in zip(sites, guarded)]}')

# 4
code = re.sub(r'//[^\n]*', '', open(a.src).read())
mapbuf = re.search(r'bool mapBuf\(Buf &b, uint64_t pa, uint64_t size, IOOptionBits cache\) \{\n(.*?)\n\}', code, re.S)
report(code.count('withAddressRange') == 1 and mapbuf and 'withAddressRange' in mapbuf.group(1) and
       mapbuf.group(1).split('\n')[1].strip().startswith('if (!thor_bmem_map_ok(pa, size, gValidated, gWhy))'),
       '4a one withAddressRange, in mapBuf, behind thor_bmem_map_ok')
calls = re.findall(r'mapBuf\((\w+), ([^,\n()]+), ([^,\n()]+), (\w+)\)', code)
report(sorted(c[1:] for c in calls) == sorted([('gValidated', 'THOR_BMEM_SIZE', 'kIOMapCopybackCache'), ('gValidated', 'THOR_BMEM_SIZE', 'kIOMapInhibitCache')] * 2),
       f'4b mapBuf called four times (probe and T44 B5: cacheable, uncached), on the validated record only: {calls}')
stores = [l.strip() for l in code.splitlines() if re.search(r'reinterpret_cast<volatile [^>]*\*>\([^)]*\)\s*=[^=]|\*reinterpret_cast<volatile', l)]
storefn = re.search(r'bool store\(const Buf &b, uint64_t off, uint32_t value\) \{\n(.*?)\n\}', code, re.S)
report(len(stores) == 1 and storefn and stores[0] in storefn.group(1) and
       storefn.group(1).strip().startswith('if (!b.va || !thor_bmem_off_ok(off) || __atomic_load_n(&gSealed, __ATOMIC_ACQUIRE)) return false;'),
       f'4c one store through a mapping, store()\'s, behind thor_bmem_off_ok and the B5 seal: {stores}')
other = [l.strip() for l in code.splitlines() if re.search(r'\.va\s*\[[^]]*\]\s*[-+|&^]?=[^=]|\bmemset\b|\bmemcpy\b|\bbzero\b|\bmemmove\b', l)]
report(not other, f'4d no other write through the mapping: {other}')
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', code)) - {'0x100000', '0xffffffff'})   # clean chunk; why's initial all-ones
report(not lits, f'4e no physical address literal in ThorBmem.cpp: {lits}')
forbidden = [w for w in ('IODeviceMemory', 'withPhysicalAddress', 'ml_io_map', 'ml_phys_write', 'thor_fan_arb_phys', 'spmi', 'pmic', 'rpmh',
                         'tlmm', 'geni', 'regulator', 'dispcc', 'mdss', 'dsi_') if w.lower() in code.lower()]
report(not forbidden, f'4f no device identifiers: {forbidden}')

# 5
hdr = open(a.hdr).read()
need = ['#define THOR_BMEM_SIZE 0x51C000ull', '#define THOR_BMEM_SPLASH_BASE 0xB8000000ull', '#define THOR_BMEM_SPLASH_SIZE 0x2B00000ull',
        '#define THOR_BMEM_LIMIT 0x100000000ull', 'pa == validated && size == THOR_BMEM_SIZE', 'return !(off & 3u) && off <= THOR_BMEM_SIZE - 4u;']
report(all(n in hdr for n in need), f'5 ThorBmem.h constants and allow-list: {[n for n in need if n not in hdr]}')

# 6 T52 round B7b
def fbody(text, sig):
    m = re.search(re.escape(sig) + r'[^{]*\{(.*?)\n\}', text, re.S)
    return m.group(1) if m else ''
report('_thor_bmem_b7_start' in funcs and '_thor_bmem_b7_stop' in funcs, '6a ThorBmem.o defines _thor_bmem_b7_start and _thor_bmem_b7_stop')
kts = sorted({s for rs in relocs.values() for s in rs if 'kernel_thread_start' in s})
st7 = fbody(code, 'extern "C" void thor_bmem_b7_start(volatile uint32_t *w)')
s7 = re.sub(r'\s+', ' ', st7)
order7 = [s7.find(x) for x in ('__atomic_compare_exchange_n(wa + B7W_ONCE', 'bdisp != 9u', 'second != 1u', "if (!__atomic_load_n(&gSealed, __ATOMIC_ACQUIRE) || !gValidated) why |= THOR_BMEM_B7_WHY_SEAL;",
                              'if (!why && (!b5Map(nullptr, 1) || !gB5c.va)) why |= THOR_BMEM_B7_WHY_VIEW;', 'kernel_thread_start_priority(b7Thread, wa, THOR_BMEM_B7_PRI, &thread)')]
report(all(x >= 0 for x in order7) and order7 == sorted(order7) and code.count('kernel_thread_start_priority(') == 2 and code.count('kern_return_t kernel_thread_start_priority(') == 1 and
       code.count('kernel_thread_start(') == 1 and 'kernel_thread_start(bmemThread, nullptr, &thread)' in code and '#define THOR_BMEM_B7_PRI 47 ' in hdr,
       f'6b thor_bmem_b7_start: once, thor-bdisp=9 + legacy-second=1, only after the seal, the view through b5Map, then the thread at priority 47 ({kts})')
# T56: the copy wake-up. thor_bmem_b7_notify and b7Wait touch only the second display's IOMallocZero'd record (b7_lock / b7_pending /
# b7_sig_us) and the IOLock calls; neither maps, cleans or stores to the scanout buffer or a device. The blit loop waits through io->wait
# (null keeps T54's IOSleep path); the cap comes from thor-b7-hz through thor_bmem_b7_min_us (at most 60/s).
nt = re.sub(r'\s+', ' ', fbody(code, 'extern "C" void thor_bmem_b7_notify(void)'))
wt = re.sub(r'\s+', ' ', fbody(code, 'int b7Wait(void *, uint32_t ms, uint32_t *lat_us)'))
nfc = {s for a in [ad for ad, _, _ in funcs.get('_thor_bmem_b7_notify', [])] for s in relocs.get(a, [])}
report(nt and wt and 'IOLockWakeup(lock, const_cast<uint32_t *>(&rec->b7_pending), true);' in nt and 'IOLockSleepDeadline(lock' in wt and
       not re.search(r'gB5c|b5Map|clean|thor_bmem_b7_rotate|IOSleep|PE_parse', nt) and not re.search(r'gB5c|b5Map|clean|thor_bmem_b7_rotate', wt) and
       not any(re.search(r'clean_dcache|withAddressRange|IOSleep|thread_start', s) for s in nfc) and
       'const thor_bmem_b7_io kB7 = {b7Source, b7Dst, b7Clean, b7Now, b7Sleep, nullptr, b7Damage, b7CleanRange, b7Wait, b7Enter, b7Leave};' in code and
       'w[B7W_MIN_US] = thor_bmem_b7_min_us(hasHz, hz);' in code and '#define THOR_BMEM_B7_HZ_MAX 60u' in hdr and
       'if (!io->wait) {slept_at = t0; slept_ms = THOR_BMEM_B7_POLL_MS; io->sleep_ms(io->ctx, THOR_BMEM_B7_POLL_MS); continue;}' in hdr,
       f'6g T56 copy wake-up: notify sets b7_pending under the record lock and wakes; b7Wait sleeps on it with a deadline; neither touches the buffer or a device ({sorted(nfc)})')
dst7 = fbody(code, 'volatile uint32_t *b7Dst(void *, uint64_t *bytes)')
report(re.sub(r'\s+', ' ', dst7).strip() == '*bytes = gB5c.va ? THOR_BMEM_SIZE : 0u; return reinterpret_cast<volatile uint32_t *>(gB5c.va);',
       '6c b7Dst: only the sealed record\'s cacheable view gB5c, at THOR_BMEM_SIZE')
b7sec = code[code.find('namespace {\nint b7Stopped(void *w)'):]
# T56: the copy wake-up's own words of the record (b7_pending, b7_sig_us; 6g checks them) are the only record stores allowed here
recst = [l.strip() for l in b7sec.splitlines() if re.search(r'\brec->\w+(\[[^]]*\])?\s*=[^=]|buf_va\s*=[^=]|\*src\s*\[|\bsrc\s*\[[^]]*\]\s*=[^=]', l)
         and re.sub(r'\brec->b7_(pending|sig_us)\s*=[^;]*;', '', l).strip() == l.strip()]
b7st = [l.strip() for l in b7sec.splitlines() if re.search(r'reinterpret_cast<volatile [^>]*\*>\([^)]*\)\s*(\[[^]]*\])?\s*=[^=]|\bva\s*\[[^]]*\]\s*=[^=]|\bd\s*\[', l)]
report(len(b7sec) > 1500 and not recst and not b7st and 'thor_bmem_b7_loop(w, &kB7, 0u);' in b7sec,
       f'6d the B7 code in ThorBmem.cpp stores neither through the source record nor into the buffer itself (the loop is ThorBmem.h): {recst} {b7st}')
rot = fbody(hdr, 'static inline int thor_bmem_b7_rotate(')
rs = re.sub(r'\s+', ' ', rot)
stores_h = re.findall(r'(\w+)\[[^\]]*\]\s*=[^=]', rot)
# T54: thor_bmem_b7_rotate is the whole card through thor_bmem_b7_rotate_rect (its bounds, store and stop per tile are 6h), nothing else
report(rs.strip() == 'const struct thor_bmem_b7_nrect all = {0u, THOR_BCARD_W, 0u, THOR_BCARD_H}; '
       'return thor_bmem_b7_rotate_rect(dst, dst_bytes, src, src_bytes, src_stride, &all, stop, ctx, 0, 0, 0);' and not stores_h and
       '#define THOR_BCARD_BYTES' in open(a.hdr.replace('ThorBmem.h', 'ThorBcard.h')).read(),
       f'6e thor_bmem_b7_rotate: the whole card {{0, W, 0, H}} through thor_bmem_b7_rotate_rect (6h), no store of its own ({stores_h})')
rr = fbody(hdr, 'static inline int thor_bmem_b7_rotate_rect(')
rrs = re.sub(r'\s+', ' ', rr)
stores_r = re.findall(r'(\w+)\[[^\]]*\]\s*=[^=]', rr)
report(rrs.strip().startswith('if (!dst || !src || !r || dst_bytes < THOR_BCARD_BYTES || (src_stride & 3u) || src_stride < THOR_BMEM_B7_VIEW_W * 4u ||') and
       '(uint64_t)src_stride * (THOR_BMEM_B7_VIEW_H - 1u) + THOR_BMEM_B7_VIEW_W * 4u > src_bytes ||' in rrs and
       'r->x0 >= r->x1 || r->x1 > THOR_BCARD_W || r->y0 >= r->y1 || r->y1 > THOR_BCARD_H) return -1;' in rrs and
       'for (uint32_t y0 = r->y0; y0 < r->y1; y0 += THOR_BMEM_B7_TILE) {' in rrs and 'if (stop && stop(ctx)) break;' in rrs and
       'for (uint32_t x = r->x0; x < r->x1; ++x) {' in rrs and 'volatile uint32_t *d = dst + (uint64_t)y0 * dw + x;' in rrs and
       'for (uint32_t i = 0; i < n; ++i) d[(uint64_t)i * dw] = thor_bmem_b7_pixel(s[i]);' in rrs and stores_r == ['d'] and
       'const uint32_t n = r->y1 - y0 < THOR_BMEM_B7_TILE ? r->y1 - y0 : THOR_BMEM_B7_TILE;' in rrs and
       'const uint64_t sw = src_stride / 4u, dw = THOR_BCARD_STRIDE / 4u;' in rrs,
       f'6h T54 thor_bmem_b7_rotate_rect: the T52 bounds plus the rectangle inside the card, stores only d[(y0 + i) * stride/4 + x], stop per tile ({stores_r})')
cr = re.sub(r'\s+', ' ', fbody(code, 'int b7CleanRange(void *, uint64_t off, uint64_t len)'))
report(cr.strip().startswith('if (!gB5c.va || !clean_dcache || off >= THOR_BMEM_SIZE) return 0;') and
       'if (len > THOR_BMEM_SIZE - off) len = THOR_BMEM_SIZE - off;' in cr and
       'clean_dcache(reinterpret_cast<vm_offset_t>(gB5c.va + off + at), static_cast<unsigned>(n), FALSE);' in cr and code.count('b7CleanRange') == 2,
       '6i T54 b7CleanRange: clean_dcache over gB5c only, inside THOR_BMEM_SIZE')
lp = fbody(hdr, 'static inline uint32_t thor_bmem_b7_loop(')
lst = sorted(set(re.findall(r'(\w+)\[[^\]]*\]\s*=[^=]', lp)))
report(lst == ['w'] and 'while (!thor_bmem_b7_stopped(wv) && (!max_polls || polls < max_polls)) {' in lp and
       'thor_bmem_b7_rotate_rect(dst, dbytes, src, sbytes, sstride, &nr, thor_bmem_b7_stopped, wv, io->now_us, io->ctx, &tile);' in lp and
       'thor_bmem_b7_rotate(' not in lp and
       "if (rows != (int)(nr.y1 - nr.y0)) {w[B7W_PART] = w[B7W_PART] + 1u; break;}" in lp and 'if (rows < 0) {w[B7W_WHY] = w[B7W_WHY] | THOR_BMEM_B7_WHY_SRC; break;}' in lp,
       f'6f thor_bmem_b7_loop: only the record words w[] stored, stop before each blit and in each tile, a cut-short or refused blit ends the thread ({lst})')
sp7 = re.sub(r'\s+', ' ', fbody(code, 'extern "C" void thor_bmem_b7_stop(volatile uint32_t *w)'))
report(sp7.find('__atomic_store_n(wa + B7W_STOP, 1u, __ATOMIC_RELEASE);') >= 0 and
       sp7.find('__atomic_store_n(wa + B7W_STOP, 1u, __ATOMIC_RELEASE);') < sp7.find('while (__atomic_load_n(wa + B7W_RUN, __ATOMIC_ACQUIRE) && waited < THOR_BMEM_B7_STOP_MS)'),
       '6g thor_bmem_b7_stop: STOP set first, then waits (bounded) for the thread\'s last store')
print('thor-bmem-no-write:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
raise SystemExit(1 if fails else 0)
