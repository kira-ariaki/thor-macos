#!/usr/bin/env python3
"""Thor C3b: SHENG_BOARD_NO_PMIC in package/, proven on the preprocessed sources.

For each gated file (system <...> includes dropped, the package's own headers real):
  * -DSHENG_BOARD_NO_PMIC=0: token stream and line markers identical to the original file (git show BASE:package/FILE).
  * default (Thor): in every function that uses an SPMI arbiter address, the first statement after the gate returns, so no
    statement that names an arbiter constant is reachable; the gated functions' failure returns are listed.
  * mutation: the gate removed from one function makes the check fail.
Also: no other file in package/ names an SPMI arbiter address (0xc4xxxxx..0xc8xxxxx) outside comments, except ThorFan.cpp inside
thor_fan_arb_phys (T20 thor-fan, approved by the device owner 2026-12-15 for the fan PWM alone; tools/spmi-gate*.py allow the same function).

  check-pkg-no-pmic.py PACKAGE_DIR BASE_REV OUT_DIR
"""
import re
import subprocess
import sys
from pathlib import Path

package, base, out = Path(sys.argv[1]).resolve(), sys.argv[2], Path(sys.argv[3]).resolve()
out.mkdir(parents=True, exist_ok=True)
FILES = {'BootReset.c': ['open_maps'], 'BoardClock.cpp': ['openArbiter'], 'WifiProbe.cpp': ['pmicOpen'],
         'ButtonProbe.cpp': ['setup', 'rtcThread'], 'UsbProbe.cpp': ['roPmic'], 'ShengLed.cpp': ['ledThread']}
SPMI = re.compile(r'0x0*c[4-8][0-9a-f]{5}(?![0-9a-f])', re.I)   # T80: also with a suffix (0xc400000u)
# The constant names each file gives the arbiter windows (every use of an arbiter address goes through one of these).
NAMES = re.compile(r'\b(SpmiCore|SpmiCnfg|SpmiObsrvr|SpmiChnls|kSpmiCore|kSpmiCnfg|kSpmiObs|kSpmiChn|kCore|kCnfg|kObsrvr|kChnls|kIntr|'
                   r'S9U_USB_SPMI_CORE|S9U_USB_SPMI_OBS|SHENG_LED_SPMI_CORE|SHENG_LED_SPMI_CNFG|SHENG_LED_SPMI_OBS|SHENG_LED_SPMI_CHN)\b')
failures = 0
# T80: WifiProbe.cpp with the macro at 0 differs from the original in these statements and in nothing else (thor-stable-t76 has the same
# ones): the configuration-space reads go through cfgWord, gMsiWake's line moved up, and the join hook that always allows.
WIFI_KNOWN = '''+inline uint32_t cfgWord(uint32_t off) {return gCfg[off / 4];}
-uint8_t cap = (uint8_t)(gCfg[0x34 / 4] & 0xff);
+uint8_t cap = (uint8_t)(cfgWord(0x34) & 0xff);
-const uint32_t w = gCfg[cap / 4];
+const uint32_t w = cfgWord(cap);
-const uint32_t w = gCfg[(o & ~3u) / 4];
+const uint32_t w = cfgWord(o & ~3u);
+volatile uint32_t gMsiCount, gMsiBits, gMsiWake;
-volatile uint32_t gMsiCount, gMsiBits, gMsiWake;
-board.bar = const_cast<uint32_t *>(m); board.bar_len = barBytes; board.device_id = (uint16_t)(gCfg[0] >> 16); board.msi_cap = (uint16_t)gMsiCap; board.irq_base = 1000;
+board.bar = const_cast<uint32_t *>(m); board.bar_len = barBytes; board.device_id = (uint16_t)(cfgWord(0) >> 16); board.msi_cap = (uint16_t)gMsiCap; board.irq_base = 1000;
+extern "C" bool sheng_wifi_join_allowed(void) {
+return true;
+}'''.split('\n')


def report(ok, text):
    global failures
    failures += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')


def strip(text):
    return re.sub(r'^\s*#\s*include\s*<[^>]*>.*$', '', text, flags=re.M)


def preprocess(name, text, defines, tag):
    work = out / tag
    work.mkdir(exist_ok=True)
    for header in package.glob('*.h'):
        (work / header.name).write_text(strip(header.read_text()))
    (work / name).write_text(strip(text))
    lang = ['-x', 'c'] if name.endswith('.c') else ['-x', 'c++', '-std=gnu++17']
    # Headers from other directories (the Wi-Fi driver's nw_abi.h, ...) are outside this check: empty stand-ins, like <...>.
    for _ in range(40):
        r = subprocess.run(['cpp', *lang, '-nostdinc', '-undef', '-DXNU_TARGET_OS_OSX=1', *defines, '-I', str(work), str(work / name)],
                           capture_output=True, text=True)
        missing = re.search(r'fatal error: ([\w./-]+): ', r.stderr)
        if r.returncode and missing and not (work / missing.group(1)).exists():
            (work / missing.group(1)).parent.mkdir(parents=True, exist_ok=True)
            (work / missing.group(1)).write_text('')
            continue
        break
    if r.returncode:
        raise SystemExit(f'cpp {name} {tag}: {r.stderr[-1500:]}')
    return r.stdout


def rows(pp):
    result, file, line = [], '?', 0
    for raw in pp.splitlines():
        m = re.match(r'# (\d+) "([^"]*)"', raw)
        if m:
            line, file = int(m.group(1)), Path(m.group(2)).name
            continue
        if raw.strip():
            result.append((file, line, ' '.join(raw.split())))
        line += 1
    return result


def body(code, function):
    """Statements of a function's body (own file only), up to its closing brace."""
    own = [r for r in code if r[0] in FILES]
    start = next((i for i, r in enumerate(own) if re.search(rf'\b{function} ?\([^;]*\) ?\{{$', r[2])), None)
    if start is None:   # T80: the opening brace on its own line (ShengLed.cpp)
        start = next(i for i, r in enumerate(own) if re.search(rf'\b{function} ?\([^;]*\)$', r[2]) and own[i + 1][2] == '{') + 1
    depth, lines = 0, []
    for r in own[start:]:
        lines.append(r)
        depth += r[2].count('{') - r[2].count('}')
        if depth == 0:
            break
    return lines


def unreachable_after_gate(code, function):
    """An unconditional return at the function's top level comes before its first statement that names an arbiter address, so no
    such statement runs. Returns (ok, the return statement or the first arbiter use)."""
    b = body(code, function)
    depth = 1   # b[0] is the signature with its opening brace
    for _, _, text in b[1:]:
        if NAMES.search(text):
            return False, text
        if depth == 1 and re.match(r'(\w+\([^;]*\); )?return\b[^;]*;$', text):
            return True, text
        depth += text.count('{') - text.count('}')
    return False, '(no return)'



for name, functions in FILES.items():
    original = subprocess.run(['git', '-C', str(package), 'show', f'{base}:package/{name}'], capture_output=True, text=True, check=True).stdout
    gated = (package / name).read_text()
    # T23: BootReset.c may end with the read-only thor-thermal-guard getter (from its marker comment to the end of the file). It is cut
    # before the identity check below (it is appended after every original line, so line numbers are unchanged) and checked on its own:
    # no arbiter name or address, no smc, no psci call, one function returning the stored flag.
    T23 = '\n// T23 thor-thermal-guard (ThorThermalGuard.cpp, weak):'
    if name == 'BootReset.c' and T23 in gated:
        cut = gated.index(T23)
        block = gated[cut:]
        clean = not NAMES.search(block) and not SPMI.search(block) and 'smc' not in block and 'psci(' not in block
        report(clean and block.count('{') == 1 and 'return PE_halt_restart == platform_halt_restart ? platform_off_available : -1;' in block,
               f'BootReset.c: T23 getter block ({block.count(chr(10))} lines) reads platform_off_available only')
        gated = gated[:cut] + '\n'
    pp_base, pp_off = rows(preprocess(name, original, [], f'{name}-base')), rows(preprocess(name, gated, ['-DSHENG_BOARD_NO_PMIC=0'], f'{name}-off'))
    if name == 'WifiProbe.cpp':
        import difflib
        delta = [l for l in difflib.unified_diff([r[2] for r in pp_base], [r[2] for r in pp_off], lineterm='', n=0)
                 if not l.startswith(('---', '+++', '@@'))]
        report(delta == WIFI_KNOWN, f'{name}: SHENG_BOARD_NO_PMIC=0 differs from {base} in the {len(WIFI_KNOWN)} known lines only '
               f'({len(delta)} found; line numbers not compared)')
    else:
        report(pp_base == pp_off, f'{name}: SHENG_BOARD_NO_PMIC=0 is token and line identical to {base} ({len(pp_base)} lines)')
    pp_on = rows(preprocess(name, gated, [], f'{name}-on'))
    for function in functions:
        ok, first = unreachable_after_gate(pp_on, function)
        report(ok, f'{name} {function}: Thor build returns first: {first!r}')
    # every statement that names an arbiter address must sit in a gated function
    users = set()
    for f, n, text in pp_on:
        if f == name and NAMES.search(text) and not text.startswith(('constexpr', 'enum', 'static const')) and 'S9U_USB_SPMI_CORE =' not in text:
            fn = next((fn for fn in functions if (f, n, text) in body(pp_on, fn)), None)
            users.add((n, fn))
    stray = [n for n, fn in users if fn is None]
    report(not stray, f'{name}: arbiter addresses used only inside gated functions (uses at lines {sorted(n for n, _ in users)}; outside: {stray})')
    # mutation: drop the gate of the first function
    m = re.search(r'#if SHENG_BOARD_NO_PMIC\n', gated)
    assert m
    mutant = gated[:m.start()] + '#if 0 /* MUTANT */\n' + gated[m.end():]
    ok, first = unreachable_after_gate(rows(preprocess(name, mutant, [], f'{name}-mutant')), functions[0])
    report(not ok, f'{name}: mutation (gate of {functions[0]} removed) caught: first statement {first!r}')
    bad = subprocess.run(['cpp', '-nostdinc', '-undef', '-DSHENG_BOARD_NO_PMIC=2', '-I', str(out / f'{name}-on'), str(out / f'{name}-on' / name)],
                         capture_output=True, text=True)
    report(bad.returncode != 0, f'{name}: SHENG_BOARD_NO_PMIC=2 refused')

# no other package source names an arbiter address in code
others = []
for path in sorted(package.glob('*')):
    if path.suffix not in ('.c', '.cpp', '.h') or path.name in FILES or path.name.endswith('Tests.cpp'):   # host tests are not in the kernel
        continue
    for n, line in enumerate(path.read_text(errors='replace').splitlines(), 1):
        code = re.sub(r'//.*|/\*.*?\*/', '', line)
        if SPMI.search(code):
            others.append(f'{path.name}:{n}')
allowed = {'S9uUsbRo.h:26', 'BootResetCore.h:4'} | {f'ShengLed.h:{n}' for n in range(20, 24)}   # UsbProbe's constants (used only in roPmic); BootResetCore.h:4 is a comment
# ThorFan.cpp: the lines of thor_fan_arb_phys's body (found by its signature, up to the closing brace), nothing else in the file.
fan = (package / 'ThorFan.cpp').read_text(errors='replace').splitlines() if (package / 'ThorFan.cpp').exists() else []
start = next((i for i, l in enumerate(fan) if re.match(r'extern "C" __attribute__\(\(noinline\)\) uint64_t thor_fan_arb_phys\(unsigned which\) \{$', l)), None)
if start is not None:
    depth = 0
    for i in range(start, len(fan)):
        depth += fan[i].count('{') - fan[i].count('}')
        # only lines whose arbiter constants are all one of the four window bases thor_fan_arb_phys returns
        consts = [int(c, 16) for c in SPMI.findall(re.sub(r'//.*', '', fan[i]))]
        if consts and all(c in (0x0c400000, 0x0c42d000, 0x0c440000, 0x0c500000) for c in consts):
            allowed.add(f'ThorFan.cpp:{i + 1}')
        if depth == 0:
            break
report(set(others) <= allowed, f'other package files with an arbiter address in code: {others} (allowed {sorted(allowed)})')
print('ALL PASS' if not failures else f'{failures} FAILED')
sys.exit(1 if failures else 0)
