#!/usr/bin/env python3
"""T27 break tests for tools/thor-keys-no-write.py: compile mutated copies of package/ThorKeys.cpp with the exact kernel C++ flags the
board build uses (build-gop-legacy-display-27.py compile_cpp: IOPlatformExpert.cpo.json, minus -W*, plus its -W list), run the proof on
each object, and require it to FAIL. The unmutated source must PASS. Run on the Mac build host from the build directory:
  python3 board/tools/thor-keys-breaks.py out/thor/macos-27.3-26C5035r/thor_macos/tree
"""
import json, re, subprocess, sys, tempfile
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
base = (board / 'package/ThorKeys.cpp').read_text()
MUT = [
    ('baseline (must PASS)', None, None),
    ('observer page mapped read-only too: a second rw site (TLMM 17 page writable)',
     'if (mapWin(thor_fan_tlmm_page(THOR_KEYS_LID_PIN), 0x1000, false, pin))', 'if (mapWin(thor_fan_tlmm_page(THOR_KEYS_LID_PIN), 0x1000, true, pin))'),
    ('chnls window requested (window check widened to 3)',
     'if (!thor_keys_win_ok(which) || !thor_fan_arb_phys) return 0;', 'if (which > 3u || !thor_fan_arb_phys) return 0;'),
    ('window check removed', 'if (!thor_keys_win_ok(which) || !thor_fan_arb_phys) return 0;', 'if (!thor_fan_arb_phys) return 0;'),
    ('arbiter base literal in this file (core)',
     'const uint64_t core = thor_keys_arb_phys(0), cnfg', 'const uint64_t core = 0x0c400000ull + 0 * thor_keys_arb_phys(0), cnfg'),
    ('thor_fan_arb_phys called directly from arbOpen',
     'const uint64_t core = thor_keys_arb_phys(0), cnfg', 'const uint64_t core = thor_fan_arb_phys(0), cnfg'),
    ('a write command on the observer channel (EXT_WRITEL)',
     'const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_READL, off, 0);', 'const uint32_t cmd = thor_fan_arb_cmd(THOR_FAN_ARB_OP_WRITEL, off, 0);'),
    ('a WDATA0 store beside the command',
     '    ch[THOR_FAN_ARB_CMD / 4] = cmd;\n', '    ch[THOR_FAN_ARB_WDATA0 / 4] = 0;\n    ch[THOR_FAN_ARB_CMD / 4] = cmd;\n'),
]
fails = 0
with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    for hdr in ('ThorKeys.h', 'ThorFan.h'):
        (d / hdr).write_text((board / 'package' / hdr).read_text())
    for name, old, new in MUT:
        src = base if old is None else base.replace(old, new)
        if old is not None and src == base:
            print(f'NOT APPLIED: {name}'); fails += 1; continue
        (d / 'ThorKeys.cpp').write_text(src)
        c = compile_cpp(d / 'ThorKeys.cpp', d / 'ThorKeys.o')
        if c.returncode:
            print(f'DOES NOT COMPILE (not counted as caught): {name}\n    {c.stderr.strip().splitlines()[0][:200] if c.stderr.strip() else ""}'); fails += 1; continue
        p = subprocess.run(['python3', str(board / 'tools/thor-keys-no-write.py'), '--objdump', objdump, str(d / 'ThorKeys.o'), str(d / 'ThorKeys.cpp')],
                           capture_output=True, text=True)
        failed = [l for l in p.stdout.splitlines() if l.startswith('FAIL')]
        if old is None:
            ok = p.returncode == 0
            print(f'{"PASS" if ok else "FAIL"}: {name} rc={p.returncode}')
        else:
            ok = p.returncode != 0
            print(f'{"caught" if ok else "SURVIVED"}: {name} rc={p.returncode} {[f[:90] for f in failed]}')
        fails += not ok
print('BREAKS ALL CAUGHT' if not fails else f'{fails} PROBLEMS')
sys.exit(1 if fails else 0)
