#!/usr/bin/env python3
"""T23: with SHENG_UFS_NO_PMIC=1, the s9u_poff_lowbat path in ShengUfs NativeUfs.cpp makes no SPMI access.
Preprocesses NativeUfs.cpp (system includes dropped, as tests/check_no_pmic.py does) with the macro 1 and 0, cuts the functions on the
path and prints their Thor bodies. PASS when, in the Thor preprocessed text:
  - sdamOpen's body is exactly `return false;` (no map), sdamPut8's body stores nothing,
  - gSdamChn is assigned nowhere (so it stays 0 and poffBegin/poffMark skip every sdamPut*),
  - no SPMI arbiter constant (0xc4xxxxx..0xc8xxxxx) appears anywhere in the translation unit,
  - the path functions contain no mapPhys / ml_io_map / IOMemoryDescriptor call other than through sdamOpen.
Also shows that with the macro 0 (S9U) sdamOpen maps the arbiter (the control).
  usage: poff_no_spmi_proof.py NATIVEUFS_DIR"""
import re, subprocess, sys, tempfile
from pathlib import Path

src = Path(sys.argv[1]).resolve()
SPMI = re.compile(r'0x0*c4[0-9a-f]{5}\b|0x0*c[5-8][0-9a-f]{5}\b', re.I)
FUNCS = ['sdamOpen', 'sdamPut8', 'sdamPut32', 'poffSync', 'poffBegin', 'poffMark', 'poffPsci', 'poffLowbatThread', 's9u_poff_lowbat',
         'pwrRecClaim']
fails = 0


def pp(macro):
    d = Path(tempfile.mkdtemp())
    for f in list(src.glob('*.h')) + [src / 'NativeUfs.cpp']:
        (d / f.name).write_text(re.sub(r'^\s*#\s*include\s*<[^>]*>.*$', '', f.read_text(errors='replace'), flags=re.M))
    # headers from outside the driver (verified_root.h, ...) get empty stand-ins, as tests/check_no_pmic.py does
    for _ in range(40):
        r = subprocess.run(['cpp', '-x', 'c++', '-std=gnu++17', '-nostdinc', '-undef', '-P', f'-DSHENG_UFS_NO_PMIC={macro}',
                            '-DNATIVE_UFS_SOURCE_API=1', '-DNATIVE_VERIFIED_BLOCK=1', '-I', str(d), str(d / 'NativeUfs.cpp')],
                           capture_output=True, text=True)
        missing = re.search(r'fatal error: ([\w./-]+): ', r.stderr)
        if r.returncode and missing and not (d / missing.group(1)).exists():
            (d / missing.group(1)).parent.mkdir(parents=True, exist_ok=True)
            (d / missing.group(1)).write_text('')
            print(f'  (macro {macro}: empty stand-in for {missing.group(1)})')
            continue
        break
    if r.returncode:
        raise SystemExit(r.stderr[-2000:])
    return r.stdout


def body(text, name):
    m = re.search(r'(?m)^[^\n;{}]*\b' + re.escape(name) + r' ?\([^;{]*\)\s*\{', text)
    if not m:
        return None
    i, depth = m.end() - 1, 0
    for j in range(i, len(text)):
        depth += {'{': 1, '}': -1}.get(text[j], 0)
        if depth == 0:
            return ' '.join(text[m.start():j + 1].split())
    return None


def report(ok, what):
    global fails
    fails += not ok
    print(('PASS ' if ok else 'FAIL ') + what)


thor, s9u = pp(1), pp(0)
for f in FUNCS:
    b = body(thor, f)
    print(f'--- Thor {f}: {b}')
    report(b is not None, f'{f} found')
so = body(thor, 'sdamOpen')
report(so is not None and re.fullmatch(r'static bool sdamOpen \( ?void ?\) \{ return false; \}', so) is not None, 'sdamOpen = return false')
s8 = body(thor, 'sdamPut8')
report(s8 is not None and 'write32' not in s8 and 'gSdamChn' not in s8, 'sdamPut8 stores nothing')
assigns = re.findall(r'gSdamChn\s*=[^=]', thor)
report(not assigns, f'gSdamChn assigned nowhere in the Thor translation unit ({len(assigns)})')
consts = sorted(set(SPMI.findall(thor)))
report(not consts, f'no SPMI arbiter constant in the Thor translation unit: {consts}')
for f in ['poffSync', 'poffBegin', 'poffMark', 'poffPsci', 'poffLowbatThread', 's9u_poff_lowbat']:
    b = body(thor, f) or ''
    report(not re.search(r'mapPhys|ml_io_map|IOMemoryDescriptor|IODeviceMemory|write32', b), f'{f}: no map or MMIO store')
pb = body(thor, 'poffBegin') or ''
report('if (gSdamChn && gPoffRec) sdamPut32' in pb, 'poffBegin: SDAM write only behind gSdamChn')
pm = body(thor, 'poffMark') or ''
report('if (!gSdamChn || !gPoffRec) return;' in pm, 'poffMark: returns first when gSdamChn is 0')
pp_ = body(thor, 'poffPsci') or ''
report('smc #0' in pp_, 'poffPsci: the one smc (PSCI) of the path')
ctl = body(s9u, 'sdamOpen') or ''
report('0x0C400000ULL' in ctl and 'gSdamChn = mapPhys' in ctl, 'control: S9U (macro 0) sdamOpen maps the arbiter')
print('POFF_NO_SPMI ' + ('PASS' if not fails else f'FAIL {fails}'))
sys.exit(1 if fails else 0)
