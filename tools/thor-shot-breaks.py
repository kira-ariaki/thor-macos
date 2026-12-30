#!/usr/bin/env python3
"""Deliberate breaks of ThorShot.cpp / ThorShot.h / BootLog.c that thor-shot-no-access.py must refuse, and the unchanged files must pass.
  thor-shot-breaks.py BOARD                 the source checks (in gate5)
  thor-shot-breaks.py BOARD --tree TREE     the object checks alone, each break compiled with the kernel's C++ flags (by hand, on the build host)"""
import argparse, json, pathlib, shutil, subprocess, sys, tempfile
p = argparse.ArgumentParser(); p.add_argument('board', type=pathlib.Path); p.add_argument('--tree', type=pathlib.Path)
p.add_argument('--objdump', default='/opt/homebrew/opt/llvm/bin/llvm-objdump'); a = p.parse_args()
pkg = a.board.resolve() / 'package'; tool = a.board.resolve() / 'tools/thor-shot-no-access.py'
C, H, L = 'ThorShot.cpp', 'ThorShot.h', 'BootLog.c'
ROOT = '    if (kauth_cred_getuid(kauth_cred_get()) != 0) return EPERM;\n'
SIZE = '    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, thor_shot_total(&s));   // the size only\n'
SHORT = '    if (req->oldlen < req->oldidx || req->oldlen - req->oldidx < thor_shot_total(&s)) return ENOMEM;\n'
BUSY = '    if (__atomic_exchange_n(&state->busy, 1u, __ATOMIC_ACQUIRE)) return EBUSY;\n'
FILL = '    thor_shot_fill(&h, &s, uptimeMs());\n'
GATE = '    if (!PE_parse_boot_argn("thor-shot", &on, sizeof on) || on != 1u) return;\n'
SOURCE = [
    ('write not refused', C, '    if (req->newptr) return EPERM;\n', ''),
    ('no root check', C, ROOT, ''),
    ('root check for writes only', C, ROOT, '    if (req->newptr && kauth_cred_getuid(kauth_cred_get()) != 0) return EPERM;\n'),
    ('real uid instead of the effective one', C, 'kauth_cred_getuid(', 'kauth_cred_getruid('),
    ('size told before the root check', C, ROOT, '    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, 8294464);\n' + ROOT),
    ('root check after the size reply', C, None, lambda s: s.replace(ROOT, '').replace(SIZE, SIZE + ROOT)),
    ('no geometry check', C, ' || !thor_shot_source_ok(&s)', ''),
    ('geometry without the length', H, 'return need <= s->bytes && ', 'return '),
    ('geometry in 32 bits', H, 'const uint64_t need = (uint64_t)s->stride * s->height;', 'const uint64_t need = s->stride * s->height;'),
    ('side limit raised', H, '#define THOR_SHOT_MAX_SIDE 16384u', '#define THOR_SHOT_MAX_SIDE 0xffffffffu'),
    ('short buffer accepted', C, SHORT, ''),
    ('short buffer found after the header went out', C, None, lambda s: s.replace(SHORT, '').replace('    if (!error) error = copyRows', SHORT + '    if (!error) error = copyRows')),
    ('no serialization', C, BUSY, ''),
    ('busy never released', C, '    __atomic_store_n(&state->busy, 0u, __ATOMIC_RELEASE);\n', ''),
    ('EAGAIN for busy', C, 'return EBUSY;', 'return EAGAIN;'),
    ('kernel address in the header', H, 'h->count = s->count;', 'h->count = s->va;'),
    ('whole picture allocated', C, 'IOMallocData(THOR_SHOT_CHUNK)', 'IOMallocData(thor_shot_data_bytes(&s))'),
    ('large bounce buffer', H, '#define THOR_SHOT_CHUNK 32768u', '#define THOR_SHOT_CHUNK 8388608u'),
    ('copied straight from the screen', C, 'error = SYSCTL_OUT(req, bounce, n);', 'error = SYSCTL_OUT(req, reinterpret_cast<const void *>(s.va + at), n);'),
    ('memcpy from the screen', C, 'thor_shot_load(bounce, reinterpret_cast<const volatile uint64_t *>(static_cast<uintptr_t>(s.va + at)), n);',
     'memcpy(bounce, reinterpret_cast<const void *>(static_cast<uintptr_t>(s.va + at)), n);'),
    ('writable sysctl', C, 'CTLFLAG_RD |', 'CTLFLAG_RW |'),
    ('any user may set', C, 'CTLFLAG_RD |', 'CTLFLAG_RD | CTLFLAG_ANYBODY |'),
    ('no oid_version', C, ' o[i].oid_version = SYSCTL_OID_VERSION;', ''),
    ('no boot argument', C, GATE, ''),
    ('any value turns it on', C, ' || on != 1u) return;', ') return;'),
    ('on unless turned off', C, GATE, '    if (PE_parse_boot_argn("thor-shot", &on, sizeof on) && on != 1u) return;\n'),
    ('allocation before the boot argument', C, None, lambda s: s.replace('    State *state = static_cast<State *>(IOMallocZero(sizeof(State)));\n', '').replace(GATE, '    State *state = static_cast<State *>(IOMallocZero(sizeof(State)));\n' + GATE)),
    ('another boot argument', C, 'PE_parse_boot_argn("thor-shot"', 'PE_parse_boot_argn("log"'),
    ('physical read', C, FILL, FILL + '    h.count = ml_phys_read_word(0xae01000);\n'),
    ('device mapping', C, FILL, FILL + '    if (IODeviceMemory *m = IODeviceMemory::withRange(0xae01000, 4096)) m->release();\n'),
    ('cache maintenance', C, FILL, FILL + '    flush_dcache64(s.va, 64, false);\n'),
    ('direct scanout snapshot', C, FILL, FILL + '    native_legacy_direct_snapshot();\n'),
    ('the blit lock', C, FILL, FILL + '    IOLockLock(reinterpret_cast<IOLock *>(native_thor_second->b7_lock));\n'),
    ('the sealed buffer', C, FILL, FILL + '    h.count = thor_bmem_b5_sealed_pa();\n'),
    ('store to a display word', C, FILL, FILL + '    native_legacy_copy_n = 0;\n'),
    ('store to the second display record', C, FILL, FILL + '    native_thor_second->rq_n = 0;\n'),
    ('store to the picture', C, FILL, FILL + '    *reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(s.va)) = 0;\n'),
    ('called twice', L, '    if (&thor_shot_tick) thor_shot_tick();', '    if (&thor_shot_tick) thor_shot_tick(); if (&thor_shot_tick) thor_shot_tick();'),
]
OBJECT = [
    ('no root check', C, ROOT, ''),
    ('root asked, answer ignored', C, ROOT, '    (void)*const_cast<volatile unsigned *>(&static_cast<const unsigned &>(kauth_cred_getuid(kauth_cred_get())));\n'),
    ('size told before the root check', C, ROOT, '    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, 8294464);\n' + ROOT),
    ('system register', C, FILL, FILL + '    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(h.count));\n'),
    ('cache maintenance instruction', C, FILL, FILL + '    __asm__ volatile("dc civac, %0" :: "r"(s.va) : "memory");\n'),
    ('barrier write', C, FILL, FILL + '    __asm__ volatile("msr daifset, #2");\n'),
    ('display register address', C, FILL, FILL + '    h.count = *reinterpret_cast<volatile uint32_t *>(0xae01000ull);\n'),
    ('library copy from the screen', C, 'thor_shot_load(bounce, reinterpret_cast<const volatile uint64_t *>(static_cast<uintptr_t>(s.va + at)), n);',
     'memcpy(bounce, reinterpret_cast<const void *>(static_cast<uintptr_t>(s.va + at)), n);'),
    ('a lock', C, FILL, FILL + '    IOSleep(1);\n'),
    ('direct scanout snapshot', C, FILL, FILL + '    extern void snapshot(void) __asm__("_native_legacy_direct_snapshot"); snapshot();\n'),
    ('a second copy-out function', C, 'uint64_t uptimeMs() {', '__attribute__((noinline, used)) int leak(struct sysctl_req *req, uint64_t va) {return SYSCTL_OUT(req, &va, sizeof va);}\nuint64_t uptimeMs() {'),
]


def compile_cpp(d):
    r = json.loads((a.tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
    cmd, args, i = [], r['arguments'], 0
    while i < len(args):   # as build-gop-legacy-display-27.py compile_cpp
        v = args[i]
        if v == r['file']: cmd.append(str(d / C))
        elif v == '-o': cmd += ['-o', str(d / 'ThorShot.o')]; i += 1
        elif v in ('-MF', '-MT', '-MJ'): i += 1
        elif v == '-Xclang' and args[i + 1].startswith('-W'): i += 1
        elif not v.startswith('-W'): cmd.append(v)
        i += 1
    return subprocess.run(cmd + ['-Os', '-w', '-I', str(a.tree / '.cache/xnu-work/osfmk'), '-I', str(pkg)], cwd=r['directory'], capture_output=True, text=True)


def run(d):
    if not a.tree:
        return subprocess.run([sys.executable, str(tool), '--source-only', str(d)], capture_output=True, text=True)
    c = compile_cpp(d)
    if c.returncode:
        raise SystemExit(f'does not compile:\n{c.stderr[-1500:]}')
    return subprocess.run([sys.executable, str(tool), '--objdump', a.objdump, '--object-only', str(d / 'ThorShot.o')], capture_output=True, text=True)


bad = caught = 0
breaks = OBJECT if a.tree else SOURCE
if a.tree:
    a.tree = a.tree.resolve()
for name, f, old, new in [('unchanged', C, None, lambda s: s)] + breaks:
    with tempfile.TemporaryDirectory() as t:
        t = pathlib.Path(t)
        for n in (C, H, L):
            shutil.copy(pkg / n, t)
        s = (t / f).read_text()
        assert old is None or s.count(old) == 1, name
        out = new(s) if old is None else s.replace(old, new)
        assert name == 'unchanged' or out != s, name
        (t / f).write_text(out); r = run(t)
        want = 0 if name == 'unchanged' else 1
        ok = r.returncode == want and (not want or 'FAIL: ' in r.stdout)
        first = [l[6:70] for l in r.stdout.splitlines() if l.startswith('FAIL: ')]
        print(f'{name}:', ('refused' if want else 'passes') if ok else f'WRONG rc={r.returncode} {r.stderr[-300:]}', '|'.join(x.split(' ')[0] for x in first))
        bad += not ok; caught += ok and want
print(f'thor-shot-breaks: {caught}/{len(breaks)} refused,', 'FAIL' if bad else 'PASS')
raise SystemExit(1 if bad else 0)
