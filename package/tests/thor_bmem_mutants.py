#!/usr/bin/env python3
"""Mutation check for T43: each mutant is one comparison changed in package/ThorBmem.h (run against ThorBmemTests.cpp) or in
DarwinBoot's BdispBuffer.h (run against Test/test-bdisp-buffer.py with the R01..R05 fixtures). The tests must fail on every mutant;
the originals are restored and compared byte for byte afterwards.
  package/tests/thor_bmem_mutants.py --darwinboot <DarwinBoot checkout> --fixtures <bootmap-0400/fixtures> [--cc <wrapper>] [--docker IMG]
Without --darwinboot only the kernel-side mutants run.
"""
import argparse, filecmp, os, shutil, subprocess, sys, tempfile
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
KERNEL = [
    ('overlap: <= instead of <', 'return a < be && b < ae;', 'return a <= be && b < ae;'),
    ('overlap: clamp removed', 'const uint64_t be = bs > ~0ull - b ? ~0ull : b + bs;', 'const uint64_t be = b + bs;'),
    ('size: != dropped to <', 'if (size != THOR_BMEM_SIZE) why |= THOR_BMEM_WHY_SIZE;', 'if (size < THOR_BMEM_SIZE) why |= THOR_BMEM_WHY_SIZE;'),
    ('align: mask off by one', 'if (base & (THOR_BMEM_ALIGN - 1)) why |= THOR_BMEM_WHY_ALIGN;', 'if (base & (THOR_BMEM_ALIGN - 2)) why |= THOR_BMEM_WHY_ALIGN;'),
    ('limit: > instead of >=', 'size > THOR_BMEM_LIMIT - base) why |= THOR_BMEM_WHY_LIMIT;', 'size >= THOR_BMEM_LIMIT - base) why |= THOR_BMEM_WHY_LIMIT;'),
    ('limit: unchecked wrap', '|| base > THOR_BMEM_LIMIT || size > THOR_BMEM_LIMIT - base)', '|| base + size > THOR_BMEM_LIMIT)'),
    ('limit: low bank', 'base < THOR_BMEM_DRAM_LO ||', 'base < 0x7FFFC000ull ||'),
    ('zero record: && to ||', 'if (!base && !size) return THOR_BMEM_WHY_ZERO;', 'if (!base || !size) return THOR_BMEM_WHY_ZERO;'),
    ('record length', 'in->record_len != 16u) return THOR_BMEM_WHY_NOREC;', 'in->record_len < 16u) return THOR_BMEM_WHY_NOREC;'),
    ('table: len check', 'if (len % 16u || len > 16u * THOR_BMEM_MAX_TABLE) return THOR_BMEM_WHY_TABLE;', 'if (len > 16u * THOR_BMEM_MAX_TABLE) return THOR_BMEM_WHY_TABLE;'),
    ('table: last entry skipped', 'i + 16u <= len; i += 16u)', 'i + 16u < len; i += 16u)'),
    ('window: db size ignored', ' || thor_bmem_overlap(base, size, in->win_base, in->db_mem_size))', ')'),
    ('no window: && to ||', '(!in->win_size && !in->db_mem_size)', '(!in->win_size || !in->db_mem_size)'),
    ('runs: e > b to e < b', 'if (e > b && thor_bmem_overlap(base, size, b, e - b))', 'if (e < b && thor_bmem_overlap(base, size, b, e - b))'),
    ('runs: last run skipped', 'i < in->nruns; ++i) {', 'i + 1u < in->nruns; ++i) {'),
    ('managed: last page skipped', 'for (uint64_t off = 0; off < size; off += in->page)', 'for (uint64_t off = 0; off + in->page < size; off += in->page)'),
    ('managed: walks a refused range', 'if (!why && in->managed && in->page) {', 'if (in->managed && in->page) {'),
    ('map_ok: other base', 'pa == validated && size == THOR_BMEM_SIZE', 'size == THOR_BMEM_SIZE'),
    ('map_ok: other size', 'pa == validated && size == THOR_BMEM_SIZE', 'pa == validated && size >= THOR_BMEM_SIZE'),
    ('map_ok: why ignored', 'return why == 0 && validated != 0', 'return validated != 0'),
    ('map_ok: 4 GiB', 'pa <= THOR_BMEM_LIMIT - THOR_BMEM_SIZE', 'pa < THOR_BMEM_LIMIT'),
    ('off_ok: one past', 'return !(off & 3u) && off <= THOR_BMEM_SIZE - 4u;', 'return !(off & 3u) && off <= THOR_BMEM_SIZE;'),
    ('samples: no page tail', 'off % THOR_BMEM_STEP == 0 || off % 4096u == 4092u;', 'off % THOR_BMEM_STEP == 0;'),
    ('b5: samples no page tail', 'off % 256u == 0u || off % 4096u == 4092u;', 'off % 256u == 0u;'),
    ('samples: last 4 KiB halved', 'off >= THOR_BMEM_SIZE - 4096u', 'off >= THOR_BMEM_SIZE - 2048u'),
    ('pattern: word term gone', 'return (w * 2654435761u) ^', 'return (w * 0u) ^'),
    ('splash: size', '#define THOR_BMEM_SPLASH_SIZE 0x2B00000ull', '#define THOR_BMEM_SPLASH_SIZE 0x800000ull'),
    # T44 round B5 (thor_bmem_b5_run)
    ('b5: no validation', '    uint32_t why = thor_bmem_validate(in);\n    if (why) return why;\n    if (!o->map(ctx, 1))', '    uint32_t why = 0;\n    if (!o->map(ctx, 1))'),
    ('b5: no clean', '    if (!o->clean(ctx)) {o->unmap(ctx, 1); return THOR_BMEM_B5_WHY_CLEAN;}', ''),
    ('b5: clean failure ignored', '    if (!o->clean(ctx)) {o->unmap(ctx, 1); return THOR_BMEM_B5_WHY_CLEAN;}', '    o->clean(ctx);'),
    ('b5: cacheable view kept (alias)', '    o->unmap(ctx, 1);                                      // the cacheable view', '    // the cacheable view'),
    ('b5: uncached readback mismatch ignored', '    if (bad || cbad || !n) {o->unmap(ctx, 0); return THOR_BMEM_B5_WHY_VERIFY;}', '    if (cbad || !n) {o->unmap(ctx, 0); return THOR_BMEM_B5_WHY_VERIFY;}'),
    ('b5: seal before verify', '    st[THOR_BMEM_B5_CBAD] = cbad;\n', '    st[THOR_BMEM_B5_CBAD] = cbad;\n    o->seal(ctx);\n'),
    ('b5: fill failure leaves the view', 'thor_bcard_pixel(x, y))) {o->unmap(ctx, 1); return THOR_BMEM_B5_WHY_FILL;}', 'thor_bcard_pixel(x, y))) {return THOR_BMEM_B5_WHY_FILL;}'),
    ('b5: pa handed out on failure', '    *pa = 0;\n    uint32_t why = thor_bmem_validate(in);', '    uint32_t why = thor_bmem_validate(in);'),
    ('b5: samples skip row ends', 'col == 0u || col == THOR_BCARD_STRIDE - 4u ||', ''),
    # T52 round B7b (thor_bmem_b7_rotate / _due / _loop)
    ('b7: native x not mirrored', 'src + (uint64_t)(THOR_BCARD_W - 1u - x) * sw + y0;', 'src + (uint64_t)x * sw + y0;'),
    ('b7: view row off by one', 'src + (uint64_t)(THOR_BCARD_W - 1u - x) * sw + y0;', 'src + (uint64_t)(THOR_BCARD_W - x) * sw + y0;'),
    ('b7: axes swapped (transpose)', 'volatile uint32_t *d = dst + (uint64_t)y0 * dw + x;\n            for (uint32_t i = 0; i < n; ++i) d[(uint64_t)i * dw] = thor_bmem_b7_pixel(s[i]);',
     'volatile uint32_t *d = dst + (uint64_t)y0 * dw + x;\n            for (uint32_t i = 0; i < n; ++i) d[(uint64_t)i * dw] = thor_bmem_b7_pixel(s[(uint64_t)i * sw]);'),
    ('b7: R/B not swapped', 'return (bgra & 0xffu) << 16 | (bgra & 0xff00u) | ((bgra >> 16) & 0xffu);', 'return bgra & 0xffffffu;'),
    ('b7: alpha kept', 'return (bgra & 0xffu) << 16 | (bgra & 0xff00u) | ((bgra >> 16) & 0xffu);', 'return (bgra & 0xff000000u) | (bgra & 0xffu) << 16 | (bgra & 0xff00u) | ((bgra >> 16) & 0xffu);'),
    # T54: thor_bmem_b7_rotate is the rectangle rotation over the card (one copy of the loop and the bounds)
    ('b7: dst bound dropped', 'if (!dst || !src || !r || dst_bytes < THOR_BCARD_BYTES ||', 'if (!dst || !src || !r ||'),
    ('b7: whole frame one native row short', 'const struct thor_bmem_b7_nrect all = {0u, THOR_BCARD_W, 0u, THOR_BCARD_H};', 'const struct thor_bmem_b7_nrect all = {0u, THOR_BCARD_W, 0u, THOR_BCARD_H - 1u};'),
    ('b7: src length one row short', '(uint64_t)src_stride * (THOR_BMEM_B7_VIEW_H - 1u) + THOR_BMEM_B7_VIEW_W * 4u > src_bytes', '(uint64_t)src_stride * (THOR_BMEM_B7_VIEW_H - 2u) + THOR_BMEM_B7_VIEW_W * 4u > src_bytes'),
    ('b7: stride alignment ignored', '(src_stride & 3u) || ', ''),
    ('b7: stop not checked per tile', '        if (stop && stop(ctx)) break;\n', ''),
    ('b7: throttle < instead of >=', '(!blitted || now_us - last_us >= THOR_BMEM_B7_MIN_US)', '(!blitted || now_us - last_us > THOR_BMEM_B7_MIN_US - 2u)'),
    ('b7: throttle gone', '(!blitted || now_us - last_us >= THOR_BMEM_B7_MIN_US)', '1'),
    ('b7: same copy blitted again', 'return n != 0u && n != last_n &&', 'return n != 0u &&'),
    ('b7: min interval 30 ms', '#define THOR_BMEM_B7_MIN_US 33334u', '#define THOR_BMEM_B7_MIN_US 30000u'),
    ('b7: loop ignores stop', 'while (!thor_bmem_b7_stopped(wv) && (!max_polls || polls < max_polls)) {', 'while (!max_polls || polls < max_polls) {'),
    ('b7: cut-short blit not ended', "        if (rows != (int)(nr.y1 - nr.y0)) {w[B7W_PART] = w[B7W_PART] + 1u; break;}   // cut short: the undo started\n", "        if (rows != (int)(nr.y1 - nr.y0)) {w[B7W_PART] = w[B7W_PART] + 1u;}\n"),
    ('b7: refused source retried', "        if (rows < 0) {w[B7W_WHY] = w[B7W_WHY] | THOR_BMEM_B7_WHY_SRC; break;}", "        if (rows < 0) {w[B7W_WHY] = w[B7W_WHY] | THOR_BMEM_B7_WHY_SRC; continue;}"),
    ('b7: clean error not counted', "if (!cleaned) w[B7W_CERR] = w[B7W_CERR] + 1u;", "(void)cleaned;"),
    # T54 (dirty-rect blit: thor_bmem_b7_native_rect / _rotate_rect, the damage source, the range clean, phase times)
    ('b7 T54: native rect x not mirrored', 'n->x0 = THOR_BCARD_W - vy - vh; n->x1 = THOR_BCARD_W - vy;', 'n->x0 = vy; n->x1 = vy + vh;'),
    ('b7 T54: native rect y off by one', 'n->y0 = vx; n->y1 = vx + vw;', 'n->y0 = vx + 1u; n->y1 = vx + vw + 1u;'),
    ('b7 T54: view rect may pass the right edge', 'vw > THOR_BMEM_B7_VIEW_W - vx ||', 'vw > THOR_BMEM_B7_VIEW_W - vx + 1u ||'),
    ('b7 T54: view rect may pass the bottom', 'vh > THOR_BMEM_B7_VIEW_H - vy) return 0;', 'vh > THOR_BMEM_B7_VIEW_H + 1u - vy) return 0;'),
    ('b7 T54: rect rotate bound dropped', 'r->x0 >= r->x1 || r->x1 > THOR_BCARD_W || r->y0 >= r->y1 || r->y1 > THOR_BCARD_H) return -1;', 'r->x0 >= r->x1 || r->y0 >= r->y1) return -1;'),
    ('b7 T54: rect rotate last tile overruns (1240 = 77 x 16 + 8)', 'const uint32_t n = r->y1 - y0 < THOR_BMEM_B7_TILE ? r->y1 - y0 : THOR_BMEM_B7_TILE;', 'const uint32_t n = THOR_BMEM_B7_TILE;'),
    ('b7 T54: rect rotate starts at row 0', 'for (uint32_t y0 = r->y0; y0 < r->y1; y0 += THOR_BMEM_B7_TILE) {', 'for (uint32_t y0 = 0; y0 < r->y1; y0 += THOR_BMEM_B7_TILE) {'),
    ('b7 T54: rect rotate starts at column 0', 'for (uint32_t x = r->x0; x < r->x1; ++x) {', 'for (uint32_t x = 0; x < r->x1; ++x) {'),
    ('b7 T54: damage ignored (always whole)', 'const uint64_t view = blitted && io->damage ? io->damage(io->ctx, last_n, n) : THOR_BMEM_B7_FULL;', 'const uint64_t view = THOR_BMEM_B7_FULL;'),
    ('b7 T54: first blit partial', 'const uint64_t view = blitted && io->damage ? io->damage(io->ctx, last_n, n) : THOR_BMEM_B7_FULL;', 'const uint64_t view = io->damage ? io->damage(io->ctx, last_n, n) : THOR_BMEM_B7_FULL;'),
    ('b7 T54: empty damage blits all', "        if (!view) {w[B7W_NOOP] = w[B7W_NOOP] + 1u; last_n = n; w[B7W_SEEN] = n; pending = 0; continue;}\n", ''),
    ('b7 T54: empty damage not marked seen', 'if (!view) {w[B7W_NOOP] = w[B7W_NOOP] + 1u; last_n = n; w[B7W_SEEN] = n; pending = 0; continue;}', 'if (!view) {w[B7W_NOOP] = w[B7W_NOOP] + 1u; pending = 0; io->sleep_ms(io->ctx, THOR_BMEM_B7_POLL_MS); continue;}'),
    ('b7 T54: clean range from row 0', 'io->clean_range(io->ctx, (uint64_t)nr.y0 * THOR_BCARD_STRIDE,', 'io->clean_range(io->ctx, 0u,'),
    ('b7 T54: clean range one row short', '(uint64_t)(nr.y1 - nr.y0) * THOR_BCARD_STRIDE)', '(uint64_t)(nr.y1 - nr.y0 - 1u) * THOR_BCARD_STRIDE)'),
    ('b7 T54: dirty blits not counted', '        if (!whole) w[B7W_DIRTY] = w[B7W_DIRTY] + 1u;\n', ''),
    ('b7 T54: pixels counted as the frame', 'const uint64_t px = (uint64_t)(nr.x1 - nr.x0) * (uint32_t)rows,', 'const uint64_t px = (uint64_t)THOR_BCARD_W * (uint32_t)rows,'),
    ('b7 T54: max copy phase = clean', 'w[B7W_MAX_COPY] = (uint32_t)(t1 - t0);', 'w[B7W_MAX_COPY] = (uint32_t)(t2 - t1);'),
    ('b7 T54: max tile not kept', 'w[B7W_MAX_TILE] = tile;', 'w[B7W_MAX_TILE] = 0;'),
    ('b7 T54: tile clock not advanced', 'if (d > longest) longest = d > 0xffffffffull ? 0xffffffffu : (uint32_t)d; t = t2;}', 'if (d > longest) longest = d > 0xffffffffull ? 0xffffffffu : (uint32_t)d;}'),
    ('b7 T54: wait not kept', '        if (wait > w[B7W_MAX_WAIT]) w[B7W_MAX_WAIT] = wait;\n', ''),
    ('b7 T54: sleep overshoot not measured', 'slept_at = t0; slept_ms = THOR_BMEM_B7_POLL_MS; io->sleep_ms', 'slept_at = t0; slept_ms = 0; io->sleep_ms'),
    ('b7: skipped miscounted', 'return n - last_n > 1u ? n - last_n - 1u : 0u;', 'return n - last_n;'),
    ('b7: fnv every 64th', '#define THOR_BMEM_B7_FNV_EVERY 60u', '#define THOR_BMEM_B7_FNV_EVERY 64u'),
    ('b7: not-up source handed to the rotation', "        if (!src) {w[B7W_WAIT_SECOND]", "        if (!src && 0) {w[B7W_WAIT_SECOND]"),
]
DARWINBOOT = [
    ('overlap: < to <=', 'return (ABase < BEnd) && (BBase < AEnd);', 'return (ABase <= BEnd) && (BBase < AEnd);'),
    ('overlap: wrap clamp removed', 'AEnd = (ASize > MAX_UINT64 - ABase) ? MAX_UINT64 : ABase + ASize;', 'AEnd = ABase + ASize;'),
    ('fits: 4 GiB > to >=', '(DARWIN_BDISP_SIZE > DARWIN_BDISP_LIMIT - Candidate)', '(DARWIN_BDISP_SIZE >= DARWIN_BDISP_LIMIT - Candidate)'),
    ('fits: no alignment check', '(Candidate & (DARWIN_BDISP_ALIGN - 1)) ||', ''),
    ('fits: run != to <', 'Candidate + DARWIN_BDISP_SIZE) != Candidate + DARWIN_BDISP_SIZE) {', 'Candidate + DARWIN_BDISP_SIZE) < Candidate) {'),
    ('fits: avoid ignored', 'return DarwinBdispAvoid (Candidate, DARWIN_BDISP_SIZE, Kept, KeptCount, Inputs, InputCount) == 0;', 'return TRUE;'),
    ('avoid: last kept skipped', 'for (Index = 0; Index < KeptCount; Index++) {', 'for (Index = 1; Index < KeptCount; Index++) {'),
    ('select: candidate < to <=', 'if (((Best == 0) || (Candidate < Best)) &&\n        DarwinBdispFits (Map, MapSize, Stride, Candidate, Kept, KeptCount, Inputs, InputCount)) { Best = Candidate; }\n  }\n  for',
     'if (((Best == 0) || (Candidate > Best)) &&\n        DarwinBdispFits (Map, MapSize, Stride, Candidate, Kept, KeptCount, Inputs, InputCount)) { Best = Candidate; }\n  }\n  for'),
    ('select: no range-end candidates', 'for (Index = 0; Index < KeptCount + InputCount + 1; Index++) {', 'for (Index = 0; Index < 0; Index++) {'),
    ('verify: size != to <', 'if ((Base == 0) || (Size != DARWIN_BDISP_SIZE)) { Why |= DARWIN_BDISP_WHY_RANGE; }', 'if ((Base == 0) || (Size < DARWIN_BDISP_SIZE)) { Why |= DARWIN_BDISP_WHY_RANGE; }'),
    ('verify: limit > to >=', '(Size > DARWIN_BDISP_LIMIT - Base)) { return Why | DARWIN_BDISP_WHY_LIMIT; }', '(Size >= DARWIN_BDISP_LIMIT - Base + 1)) { return Why | DARWIN_BDISP_WHY_LIMIT; }\n  if (0) {'),
    ('verify: cover accepts any type', '      if ((Descriptor->Type != EfiLoaderData) || (Descriptor->NumberOfPages == 0) ||', '      if ((Descriptor->NumberOfPages == 0) ||'),
    ('verify: free overlap ignored', 'if ((Descriptor->NumberOfPages == 0) || (Descriptor->Type == EfiLoaderData)) { continue; }', 'if ((Descriptor->NumberOfPages == 0) || (Descriptor->Type != EfiBootServicesData)) { continue; }'),
    ('verify: window ignored', 'if ((WinSize == 0) || DarwinBdispOverlap (Base, Size, WinBase, WinSize)) { Why |= DARWIN_BDISP_WHY_WINDOW; }', 'if (WinSize == 0) { Why |= DARWIN_BDISP_WHY_WINDOW; }'),
    ('record: not zeroed first', '  DarwinRangeSet (Record, 0, 0, 0);\n  Why = DarwinBdispVerify', '  Why = DarwinBdispVerify'),
    ('record: written on failure', 'if (Why == 0) { DarwinRangeSet (Record, 0, Base, DARWIN_BDISP_SIZE); }', 'if (Why != DARWIN_BDISP_WHY_WINDOW) { DarwinRangeSet (Record, 0, Base, DARWIN_BDISP_SIZE); }'),
    ('splash base', '#define DARWIN_BDISP_SPLASH_BASE  0xB8000000ULL', '#define DARWIN_BDISP_SPLASH_BASE  0xB8800000ULL'),
]


def run_kernel(d, cxx):
    exe = os.path.join(d, 't')
    if subprocess.run([cxx, '-std=c++17', '-O1', '-w', '-I', d, '-o', exe, os.path.join(d, 'ThorBmemTests.cpp')], capture_output=True).returncode:
        return 'compile'
    try:
        return subprocess.run([exe, '--root', root], capture_output=True, timeout=60).returncode
    except subprocess.TimeoutExpired:
        return 'timeout'


def run_db(d, args):
    test = os.path.join(d, 'Test/test-bdisp-buffer.py')
    if args.docker:
        rel = os.path.relpath(d, args.work)
        cmd = ['docker', 'run', '--rm', '-u', f'{os.getuid()}:{os.getgid()}', '-e', 'HOME=/tmp', '-e', 'PYTHONDONTWRITEBYTECODE=1',
               '-e', 'BDISP_FIXTURES=/fx', '-v', f'{args.fixtures}:/fx:ro', '-v', f'{args.work}:/w']
        if args.cc:
            cmd += ['-v', f'{os.path.dirname(os.path.abspath(args.cc))}:/cc:ro', '-e', f'CC=/cc/{os.path.basename(args.cc)}']
        cmd += [args.docker, 'python3', f'/w/{rel}/Test/test-bdisp-buffer.py']
    else:
        cmd = [sys.executable, test]
    env = dict(os.environ, BDISP_FIXTURES=args.fixtures or '', PYTHONDONTWRITEBYTECODE='1')
    if args.cc and not args.docker:
        env['CC'] = args.cc
    try:
        return subprocess.run(cmd, capture_output=True, env=env, timeout=300).returncode
    except subprocess.TimeoutExpired:
        return 'timeout'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--darwinboot'); ap.add_argument('--fixtures'); ap.add_argument('--cc'); ap.add_argument('--docker')
    ap.add_argument('--cxx', default='c++')
    args = ap.parse_args()
    args.work = tempfile.mkdtemp(prefix='tbmmut.', dir=os.environ.get('TMPDIR'))
    killed = bad = total = 0
    try:
        base = os.path.join(args.work, 'k'); os.makedirs(base)
        for f in ('ThorBmem.h', 'ThorBmemTests.cpp', 'ThorBcard.h', 'ThorSecond.h'): shutil.copy(os.path.join(root, 'package', f), base)   # ThorBcard.h: T44 B5; ThorSecond.h: T54 damage ring
        if run_kernel(base, args.cxx): print('KERNEL BASELINE FAILS'); return 2
        sets = [('kernel', KERNEL, base, 'ThorBmem.h', lambda d: run_kernel(d, args.cxx))]
        if args.darwinboot:
            dbase = os.path.join(args.work, 'db'); shutil.copytree(args.darwinboot, dbase, ignore=shutil.ignore_patterns('.git', '__pycache__'))
            if run_db(dbase, args): print('DARWINBOOT BASELINE FAILS'); return 2
            sets.append(('darwinboot', DARWINBOOT, dbase, 'DarwinBootPkg/Driver/BdispBuffer.h', lambda d: run_db(d, args)))
        for label, mutants, b, rel, run in sets:
            for name, old, new in mutants:
                total += 1
                d = b + '.m'; shutil.rmtree(d, ignore_errors=True); shutil.copytree(b, d)
                p = os.path.join(d, rel); t = open(p).read()
                if t.count(old) != 1: print(f'NOT APPLIED ({t.count(old)}): {label}: {name}'); bad += 1; continue
                open(p, 'w').write(t.replace(old, new))
                rc = run(d)
                if rc: killed += 1; print(f'killed ({rc}): {label}: {name}')
                else: print(f'SURVIVED: {label}: {name}'); bad += 1
                shutil.rmtree(d)
            src = os.path.join(root, 'package', 'ThorBmem.h') if label == 'kernel' else os.path.join(args.darwinboot, rel)
            same = filecmp.cmp(os.path.join(b, rel), src, shallow=False)
            print(f'{label}: working copy {"==" if same else "!="} original after the run ({src})')
            bad += 0 if same else 1
        print(f'{killed}/{total} mutants killed')
        return 1 if bad else 0
    finally:
        shutil.rmtree(args.work, ignore_errors=True)


sys.exit(main())
