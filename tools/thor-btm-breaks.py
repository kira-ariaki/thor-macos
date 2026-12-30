#!/usr/bin/env python3
"""T33 break tests for tools/thor-btm-no-write.py: compile mutated copies of package/ThorBtm.cpp with the exact kernel C++ flags the board
build uses (as tools/thor-pad-breaks.py does), run the proof on each object, and require it to FAIL. The unmutated source must PASS.
Run on the Mac build host from the build directory:
  python3 board/tools/thor-btm-breaks.py out/thor/macos-27.3-26C5035r/thor_macos/tree
"""
import json, os, re, shutil, subprocess, sys, tempfile
from pathlib import Path
tree = Path(sys.argv[1]).resolve()
board = Path(__file__).resolve().parents[1]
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
base = (board / 'package/ThorBtm.cpp').read_text()
MUT = [
    ('baseline (must PASS)', None, None),
    ('store without the guard',
     '    if (!thor_btm_guard(w, off, value)) return false;\n    *reinterpret_cast', '    *reinterpret_cast'),
    ('a second device store in thor_btm_store',
     '    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;\n',
     '    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value;\n    *reinterpret_cast<volatile uint32_t *>(gWin[w].va + off) = value ^ 1u;\n'),
    ('a direct store to TLMM 14 from power() (bypasses the guard)',
     '    setFlag(THOR_BTM_F_RESET);\n', '    setFlag(THOR_BTM_F_RESET);\n    *reinterpret_cast<volatile uint32_t *>(gWin[THOR_BTM_W_T14].va + 4u) = 0u;\n'),
    ('an SPMI arbiter page mapped',
     '    k[TB_T_MS] = uptimeMs();\n', '    k[TB_T_MS] = uptimeMs();\n    if (IODeviceMemory *m = IODeviceMemory::withRange(0x0c440000ull, 0x1000)) m->release();\n'),
    ('a store through a window pointer in frameLoop',
     '        bump(TB_LOOPS);\n', '        bump(TB_LOOPS);\n        { volatile uint32_t *q = reinterpret_cast<volatile uint32_t *>(gWin[THOR_BTM_W_SE3].va); q[0x180] = 0; }\n'),
    ('GeniI2c write callback straight to the page (no guard)',
     'void seWrite(void *, uint32_t reg, uint32_t value) {st(THOR_BTM_W_SE3, reg, value);}',
     'void seWrite(void *, uint32_t reg, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(gWin[THOR_BTM_W_SE3].va + (reg & 0xffcu)) = value;}'),
]
fails = 0
with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    for h in ('ThorBtm.h', 'GeniI2c.h'):
        (d / h).write_text((board / 'package' / h).read_text())
    for name, old, new in MUT:
        src = base if old is None else base.replace(old, new)
        if old is not None and src == base:
            print(f'NOT APPLIED: {name}'); fails += 1; continue
        (d / 'ThorBtm.cpp').write_text(src)
        c = compile_cpp(d / 'ThorBtm.cpp', d / 'ThorBtm.o')
        if c.returncode:
            print(f'DOES NOT COMPILE (not counted as caught): {name}\n    {c.stderr.strip().splitlines()[0][:300] if c.stderr.strip() else ""}'); fails += 1; continue
        p = subprocess.run(['python3', str(board / 'tools/thor-btm-no-write.py'), '--objdump', objdump, str(d / 'ThorBtm.o'), str(d / 'ThorBtm.cpp'),
                            str(d / 'ThorBtm.h')], capture_output=True, text=True)
        failed = [l for l in p.stdout.splitlines() if l.startswith('FAIL')]
        if os.environ.get('KEEP'): shutil.copy(d / 'ThorBtm.o', Path(os.environ['KEEP']) / (name[:20].replace(' ', '_') + '.o'))
        if old is None:
            ok = p.returncode == 0
            print(f'{"PASS" if ok else "FAIL"}: {name} rc={p.returncode}')
            if not ok: print(p.stdout[-3000:])
        else:
            ok = p.returncode != 0
            print(f'{"caught" if ok else "SURVIVED"}: {name} rc={p.returncode} {[f[:100] for f in failed]}')
            if ok and not any(re.match(r'FAIL: (1|2|3b|4) ', f) for f in failed):
                print(f'    object checks did not see it (source check only): {name}'); fails += 1
        fails += not ok
print('BREAKS ALL CAUGHT' if not fails else f'{fails} PROBLEMS')
sys.exit(1 if fails else 0)
