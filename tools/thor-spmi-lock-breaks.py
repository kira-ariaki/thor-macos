#!/usr/bin/env python3
"""T57 break tests for tools/thor-spmi-lock.py: compile mutated copies of package/ThorFan.cpp / ThorKeys.cpp / ThorFan.h with the kernel C++
flags of the board build (as tools/thor-keys-breaks.py), run the proof on the objects, and require it to FAIL. The unmutated sources must
PASS. Run on the Mac build host from the build directory:
  python3 board/tools/thor-spmi-lock-breaks.py out/thor/macos-27.3-26C5035r/thor_macos/tree [package dir]
"""
import json, subprocess, sys, tempfile
from pathlib import Path
tree = Path(sys.argv[1]).resolve()
tools = Path(__file__).resolve().parent
pkg = Path(sys.argv[2]).resolve() if len(sys.argv) > 2 else tools.parent / 'package'
objdump = '/opt/homebrew/opt/llvm/bin/llvm-objdump'
r = json.loads((tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))


def compile_cpp(src, dst):
    cmd, args, i = [], r['arguments'], 0
    while i < len(args):
        v = args[i]
        if v == r['file']: cmd.append(str(src))
        elif v == '-o': cmd += ['-o', str(dst)]; i += 1
        elif v in ('-MF', '-MT', '-MJ'): i += 1
        elif v == '-Xclang' and args[i + 1].startswith('-W'): i += 1
        elif not v.startswith('-W'): cmd.append(v)
        i += 1
    cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier', '-Wno-c99-designator',
            '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion', '-I', str(tree / '.cache/xnu-work/osfmk'), '-I', str(src.parent)]
    return subprocess.run(cmd, cwd=r['directory'], capture_output=True, text=True)


FAN, KEYS, HDR = 'ThorFan.cpp', 'ThorKeys.cpp', 'ThorFan.h'
SEEN = 'if (!gIdent || !thor_fan_seen_ok(gSeen[kind], off, len)) {bump(TF_REF_SPMI); return 8;}'
MUT = [
    ('baseline (must PASS)', None, None, None),
    ('fan: command without the lock', FAN, 'bool lock() {return thor_spmi_lock();}\n    void unlock() {thor_spmi_unlock();}', 'bool lock() {return true;}\n    void unlock() {}'),
    ('keys: command without the lock', KEYS, 'bool lock() {return thor_spmi_lock();}\n    void unlock() {thor_spmi_unlock();}', 'bool lock() {return true;}\n    void unlock() {}'),
    ('lock result ignored', HDR, '    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;\n    io.wdata(value);', '    (void)io.lock();\n    io.wdata(value);'),
    ('data word stored before the lock', HDR, '    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;\n    io.wdata(value);', '    io.wdata(value);\n    if (!io.lock()) return THOR_SPMI_RC_NOTREADY;'),
    ('unlock before the next group read', HDR, '        io.unlock();\n        if (same)', '        if (same) io.unlock();\n        if (same)'),
    ('sleep with the lock held', HDR, '        if (g) pause();\n        if (!io.lock()) return THOR_SPMI_RC_NOTREADY;', '        if (!io.lock()) return THOR_SPMI_RC_NOTREADY;\n        if (g) pause();'),
    ('write without a verified read', FAN, SEEN, ''),
    ('write without the identity bytes', FAN, SEEN, SEEN.replace('!gIdent || ', '')),
    ('identity assumed', FAN, 'gIdent = thor_fan_ident_ok(gReg[THOR_FAN_LPG], gReg[THOR_FAN_GPIO]) != 0;', 'gIdent = true;'),
    ('a byte counts as seen after a failed read', FAN, 'if (!rc) gSeen[kind] =', 'gSeen[kind] ='),
    ('seen bits survive the write', FAN, 'gSeen[kind] = static_cast<uint8_t>(gSeen[kind] & ~thor_fan_seen_bits(off, len));', ''),
    ('plan without the identity bytes', FAN, 'if (!gIdent) {f[TF_FLAGS]', 'if (false) {f[TF_FLAGS]'),
    ('keys thread starts without the lock', KEYS, ' || !thor_spmi_lock_init()) {', ') {'),
    ('more retries', HDR, '#define THOR_FAN_RETRIES 12u', '#define THOR_FAN_RETRIES 60u'),
]
fails = 0
with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    for h in pkg.glob('*.h'): (d / h.name).write_bytes(h.read_bytes())
    base = {n: (pkg / n).read_text() for n in (FAN, KEYS, HDR)}
    for name, f, old, new in MUT:
        for n in base: (d / n).write_text(base[n])
        if f:
            if base[f].count(old) != 1:
                print(f'NOT APPLIED: {name} ({base[f].count(old)} matches)'); fails += 1; continue
            (d / f).write_text(base[f].replace(old, new))
        c = [compile_cpp(d / n, d / n.replace('.cpp', '.o')) for n in (FAN, KEYS)]
        err = next((x.stderr for x in c if x.returncode), None)
        if err is not None:
            line = next((x for x in err.splitlines() if 'error' in x), err[:200])
            print(f'DOES NOT COMPILE (not counted as caught): {name}\n    {line[:220]}'); fails += 1; continue
        p = subprocess.run(['python3', str(tools / 'thor-spmi-lock.py'), '--objdump', objdump] +
                           [str(d / n) for n in ('ThorFan.o', 'ThorKeys.o', FAN, KEYS, HDR)], capture_output=True, text=True)
        bad = [x for x in p.stdout.splitlines() if x.startswith('FAIL')]
        ok = p.returncode == 0 if f is None else p.returncode != 0 and bool(bad)
        fails += not ok
        print(f'{"ok  " if ok else "BAD "} {name}: rc {p.returncode}' + (f' {bad[0][:200]}' if bad else ''))
        if f is None: print(p.stdout + p.stderr[-1500:])
print('BREAKS OK' if not fails else f'{fails} BREAK TESTS BAD')
sys.exit(1 if fails else 0)
