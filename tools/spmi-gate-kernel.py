#!/usr/bin/env python3
"""C4: spmi-gate.py's immediate rule on a linked XNU executable, over every executable __text section. Fails closed.

spmi-gate.py runs `llvm-objdump --macho -d`, which disassembles only (__TEXT,__text). Kernel objects keep their code there, but the
linked XNU executable puts it in (__TEXT_EXEC,__text), and the prelinked kernel.macho is an MH_FILESET, so on those two inputs
spmi-gate.py reports `0 immediates` without having disassembled anything. This tool uses `llvm-objdump -d` (all executable sections)
and the same IMM pattern.

`llvm-objdump -d` on an MH_FILESET still disassembles only (__PRELINK_TEXT,__text) (3446917 instructions on the Thor C4 kernel.macho),
never __TEXT_EXEC where XNU and the kexts live, so a fileset input gave a false `GATE PASS`. The right input is the unstripped linked
XNU: tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf.

A file FAILs (counted as bad) when
  - its Mach-O filetype is MH_FILESET (0xc), checked before objdump runs;
  - fewer than --min-insns instructions were disassembled (an empty disassembly is not a pass);
  - a --require-section NAME is not a substring of any disassembled section name;
  - it has immediates outside the --allow functions (or, with --expect-hits, none);
  - objdump exits non-zero (the tool exits 1 at once).
Hits in an --allow function (exact symbol name as printed by objdump) are printed as `allowed` and not counted. An --allow function
with zero hits in a file prints a WARN (the allow-list is stale); the WARN alone does not fail the gate.
--allow FUNC=IMM[,IMM...] (T20, thor-fan) allows only those immediates in FUNC; any other arbiter immediate there still counts. It is
for _thor_fan_arb_phys (package/ThorFan.cpp), the one function of the thor-fan PWM (approved by the device owner 2026-12-15 for the fan alone)
that names the arbiter windows: 0xc400000 core, movk 0xc42 (cnfg 0xc42d000), 0xc440000 obsrvr, 0xc500000 chnls.

  spmi-gate-kernel.py [--objdump llvm-objdump] [--expect-hits] [--min-insns N] [--require-section NAME]... [--allow FUNC[=IMM,...]]... FILE...
"""
import argparse, re, struct, subprocess, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
IMM = re.compile(r'\b(mov|movz)\s+[wx]\d+, #0xc[4-8][0-9a-f]{5}\b|\bmovk\s+[wx]\d+, #0xc[4-8][0-9a-f], lsl #16\b', re.I)
MH_MAGIC_64, MH_FILESET = 0xfeedfacf, 0xc
RIGHT_INPUT = 'tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf'
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump'); p.add_argument('--expect-hits', action='store_true')
p.add_argument('--min-insns', type=int, default=100000)
p.add_argument('--require-section', action='append', default=[], metavar='NAME')
p.add_argument('--allow', action='append', default=[], metavar='FUNC')
p.add_argument('files', nargs='+', type=Path)
a = p.parse_args(); bad = 0
ALLOW_IMM = {}   # FUNC -> allowed immediates (None: any)
for spec in a.allow:
    fn, _, imms = spec.partition('=')
    ALLOW_IMM[fn] = {int(x, 16) for x in imms.split(',')} if imms else None
allow = sorted(ALLOW_IMM)
def imm_of(text): return int(re.search(r'#(0x[0-9a-f]+)', IMM.search(text).group(0), re.I).group(1), 16)
def allowed(where, text): return where in ALLOW_IMM and (ALLOW_IMM[where] is None or imm_of(text) in ALLOW_IMM[where])
for path in a.files:
    head = b''
    if path.is_file():
        with open(path, 'rb') as fh: head = fh.read(16)
    if len(head) == 16 and struct.unpack_from('<II', head, 0)[0] == MH_MAGIC_64 and struct.unpack_from('<I', head, 12)[0] == MH_FILESET:
        print(f'FAIL {path}: Mach-O MH_FILESET; llvm-objdump -d covers only __PRELINK_TEXT here, not __TEXT_EXEC (XNU, kexts). '
              f'Gate the unstripped linked XNU instead: <build out>/{RIGHT_INPUT}'); bad += 1; continue
    proc = subprocess.Popen([a.objdump, '-d', '--no-show-raw-insn', str(path)], stdout=subprocess.PIPE, text=True)
    where, hits, n, sections = '?', [], 0, set()
    for line in proc.stdout:
        if line.startswith('Disassembly of section '):
            sections.add(line.strip()[23:-1]); continue
        m = re.match(r'^[0-9a-f]+ <(.*)>:$', line)
        if m: where = m.group(1); continue
        if re.match(r'^\s*[0-9a-f]+:\s', line):
            n += 1
            if IMM.search(line): hits.append((where, line.strip()))
    if proc.wait(): raise SystemExit(f'{path}: objdump failed')
    if n < a.min_insns:
        print(f'FAIL {path}: only {n} instructions disassembled ({sorted(sections)}); not a valid gate input'); bad += 1; continue
    missing = [r for r in a.require_section if not any(r in s for s in sections)]
    if missing:
        print(f'FAIL {path}: required section {missing} not among disassembled sections {sorted(sections)}'); bad += 1; continue
    counted = [w for w, t in hits if not allowed(w, t)]
    hit = bool(counted); bad += hit != a.expect_hits
    funcs = sorted(set(counted))
    print(f'{"HIT " if hit else "none"} {path}: {n} instructions in {sorted(sections)}; {len(counted)} immediates in {len(funcs)} functions')
    for f in funcs: print(f'    {f}: {counted.count(f)}')
    for f in allow:
        k = sum(1 for w, t in hits if w == f and allowed(w, t))
        print(f'    allowed {f}: {k}' if k else f'    WARN allowed {f}: 0 hits (stale allow-list entry)')
print('GATE PASS' if not bad else f'GATE FAIL ({bad} file(s))')
raise SystemExit(1 if bad else 0)
