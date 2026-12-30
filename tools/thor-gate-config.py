#!/usr/bin/env python3
"""gate5, T80: the board's configuration and source facts that must never change by accident on the AYN Thor. Reads files only.

  thor-gate-config.py --board DIR [--ufs DIR] [--drivers DIR]... [--config .config] [--command NativeUfs.command.json]
                      [--line unixnu.toml] [--metal NativeBridgeMetalFrontend.mm]

  1  storage target: the GPT name is MACOS and nothing else, in the defconfig, the built .config and the recorded compile command;
     the LBA range of board.toml is sda22's (hw/thor/carveB.log); "userdata" is Android's data on Thor and is refused by name
  2  built-in arguments: none of the switches Thor must not have (dpu-scanout first of all), here and on the final boot line
  3  WB-IS (thor-ufs-wbis) and AH8 (thor-ufs-ah8) are off unless a round asks: source of ufsCoherenceWanted, list, board line
  4  CPU pages are 4 KiB in the defconfig, board.toml and the built .config
  5  PMIC: every file with an SPMI arbiter address is on the list below, and each function that would map one returns first
  6  the final boot line is at most 900 bytes
Exit 1 on any failure. Deliberate breaks: tools/thor-gate-config-breaks.py."""
import argparse
import json
import re
import sys
import tomllib
from pathlib import Path

OS = 'macos-27.3-26C5035r'
FIRST_LBA, LAST_LBA = 90578688, 123871226
LINE_MAX = 900
FORBIDDEN = ('dpu-scanout dpu9 dpu dpu-vblank dpu-ubwc disp-standby dp gop-timed-present keyboard keyboard-lone keyboard-auth s9pogo '
             'backlight s9oled s9disp s9tear audio adsp s9adsp s9aud s9aup s9amp s9aus s9play s9ramp s9mic bluetooth bt buttons s9pwr '
             's9tap platform-sleep platform-sleep-psci usb s9usb s9udev cpufreq cpufreq-boost gpu-dcvs gpu-ifpc gpu-acd gpu-llcc '
             'gpu-fence-clear uefi-watchdog fg battery fingerprint cam thor-ufs-wbis thor-ufs-ah8 native-ufs-ah8 native-ufs-coherent '
             'kernel_stack_pages').split()
OFF_ONLY = ('memfreq', 'ddrpin', 'board-clock', 'gpu-pool', 'sheng-video',
            'cpufreq-mem-bcm', 'cpufreq-panel-off-park', 'edge-gold-lmh-shed')   # in the built-in list only with the value 0
ARBITER = re.compile(r'0x0*c[4-8][0-9a-f]{5}(?![0-9a-f])', re.I)
# File -> functions that must return before anything else on Thor. None: the file is the approved user (ThorFan.cpp: fan PWM, keys and the
# five gpio3 bytes go through its one window function; PPIDs are checked by thor-spmi-lock.py and thor-wcn-no-write.py) or holds
# constants only.
GATED = {'package/BootReset.c': ['open_maps'], 'package/BoardClock.cpp': ['openArbiter'], 'package/WifiProbe.cpp': ['pmicOpen'],
         'package/ButtonProbe.cpp': ['setup', 'rtcThread'], 'package/UsbProbe.cpp': ['roPmic', 'sheng_usb_probe'],
         'package/ShengLed.cpp': ['ledThread', 'sheng_led_probe'], 'QcomDwc3/QcomDwc3.cpp': ['repeater', 's9uGpio4'],
         'package/ThorFan.cpp': None, 'package/ShengLed.h': None, 'package/S9uUsbRo.h': None, 'package/BootResetCore.h': None,
         'ShengUfs/NativeUfs.cpp': None}   # NativeUfs.cpp: SHENG_UFS_NO_PMIC, check 1 and ShengUfs tests/check_no_pmic.py

p = argparse.ArgumentParser()
p.add_argument('--board', type=Path, required=True)
p.add_argument('--ufs', type=Path)
p.add_argument('--drivers', type=Path, action='append', default=[])
p.add_argument('--config', type=Path)
p.add_argument('--command', type=Path)
p.add_argument('--line', type=Path)
p.add_argument('--metal', type=Path)
a = p.parse_args()
bad = 0


def check(ok, what, seen: object = ''):
    global bad
    bad += not ok
    print(('PASS: ' if ok else 'FAIL: ') + what + (f' [{seen}]' if seen != '' and not ok else ''))


def config(path):
    out = {}
    for line in path.read_text().splitlines():
        m = re.fullmatch(r'CONFIG_(\w+)=(.*)', line.strip())
        if m:
            out[m.group(1)] = m.group(2).strip('"')
    return out


def code(text):
    """C source without comments, lines kept."""
    return re.sub(r'/\*.*?\*/|//[^\n]*', lambda m: '\n' * m.group(0).count('\n'), text, flags=re.S)


def body(text, name):
    m = list(re.finditer(rf'^(?!\s)(?!#)[^\n;=]*\b{name} ?\([^;{{}}]*\)\s*\{{', text, re.M))
    return text[m[-1].end():] if m else None


def gated(text, name):
    """The function's first statement is a return (after stats stores) inside #if SHENG_BOARD_NO_PMIC, and the macro's default is 1."""
    b = body(code(text), name)
    if b is None:
        return False
    b = re.sub(r'^\s*#ifndef SHENG_BOARD_NO_PMIC\s*#define SHENG_BOARD_NO_PMIC 1\s*#endif\s*(?:#if[^\n]*!= 0 &&[^\n]*\s*#error[^\n]*\s*#endif)?', '', b)
    m = re.match(r'(.*?)#if SHENG_BOARD_NO_PMIC[ \t]*\n(.*?)#(?:endif|else)', b, re.S)
    if not m or not re.search(r'\breturn\b[^;]*;\s*$', m.group(2)):
        return False
    before = m.group(1) + m.group(2)
    return not ARBITER.search(before) and not re.search(r'\b(map\w*|roMap|mapWindow|mapRegion|kernel_thread_start\w*|S9U_USB_SPMI\w*|SHENG_LED_SPMI\w*)\s*\(', before)


board = tomllib.loads((a.board / 'board.toml').read_text())
over = board['os_overrides'][OS]
name = over['kernel']['defconfig']
sources = {'defconfig ' + name: config(a.board / 'configs' / name)}
if a.config:
    sources['built .config'] = config(a.config)
check(name == 'thor_macos_defconfig' and board['package']['defconfig'][OS] == name, 'board.toml selects thor_macos_defconfig twice', name)
for what, c in sources.items():
    part = c.get('XNU_SHENG_UFS_ROOT_PARTITION')
    check(part == 'MACOS', f'1 {what}: the storage target is MACOS', part)
    check((part or 'userdata').lower() != 'userdata', f'1 {what}: the storage target is not userdata (unset means userdata)', part)
    check(c.get('XNU_SHENG_UFS_NO_PMIC') == 'y', f'1 {what}: SHENG_UFS_NO_PMIC=y', c.get('XNU_SHENG_UFS_NO_PMIC'))
    check(c.get('XNU_ARM64_16K_PAGES') == 'n', f'4 {what}: 4 KiB CPU pages', c.get('XNU_ARM64_16K_PAGES'))
check((board['userdata']['first_lba'], board['userdata']['last_lba'], board['userdata']['lba_bytes']) == (FIRST_LBA, LAST_LBA, 4096),
      '1 board.toml: the LBA range is the MACOS partition', board['userdata'])
page = over.get('arch', {}).get('page_size', board['arch'].get('page_size'))
check(page == 4096, '4 board.toml: page_size 4096', page)
if a.command:
    argv = json.loads(a.command.read_text())
    roots = [x for x in argv if x.startswith('-DSHENG_UFS_ROOT_PARTITION')]
    check(roots == ['-DSHENG_UFS_ROOT_PARTITION="MACOS"'], '1 NativeUfs.cpp was compiled for MACOS', roots)
    check([x for x in argv if x.startswith('-DSHENG_UFS_NO_PMIC')] == ['-DSHENG_UFS_NO_PMIC=1'], '1 NativeUfs.cpp was compiled with SHENG_UFS_NO_PMIC=1')
    check(not [x for x in argv if 'SHENG_UFS_HW_GATES' in x], '3 NativeUfs.cpp: SHENG_UFS_HW_GATES is not overridden')

policy = (a.board / 'package/BootWatchdogPolicy.c').read_text()
m = re.search(r'char PE_builtin_boot_args\[\]\s*=(.*?)\n\s*;', policy, re.S)
tokens = ' '.join(re.findall(r'"([^"]*)"', m.group(1))).split() if m else []
check(len(tokens) > 10, '2 the built-in list was found', len(tokens))
built = {t.partition('=')[0]: t.partition('=')[2] for t in tokens}
check('dpu-scanout' not in built, '2 dpu-scanout is not built in')
hits = [t for t in tokens if t.partition('=')[0] in FORBIDDEN]
check(not hits, '2 no forbidden switch is built in', hits)
hits = [t for t in tokens if t.partition('=')[0] in OFF_ONLY and t.partition('=')[2] != '0']
check(not hits, '2 ' + ', '.join(OFF_ONLY) + ' are built in only as 0', hits)
# These three default to on in the driver, so a missing one is as bad as a 1.
hits = [n for n in ('cpufreq-mem-bcm', 'cpufreq-panel-off-park', 'edge-gold-lmh-shed') if built.get(n) != '0']
check(not hits, '2 the cpufreq extras that default to on are built in as 0', hits)
lines = {'board.toml kernel_args': over['payload']['kernel_args']}
if a.line:
    lines['final boot line'] = re.search(r'^args = "(.*)"', a.line.read_text(), re.M).group(1).split()
for what, args in lines.items():
    hits = [t for t in args if t.partition('=')[0] in FORBIDDEN and t.partition('=')[2] != '0']
    check(not hits, f'2 {what}: no forbidden switch', hits)
    check(len(' '.join(args)) <= LINE_MAX, f'6 {what}: at most {LINE_MAX} bytes', len(' '.join(args)))

if a.ufs:
    s = code((a.ufs / 'NativeUfs.cpp').read_text())
    b = body(s, 'ufsCoherenceWanted') or ''
    want = '#if SHENG_UFS_HW_GATES uint32_t wbis = 0; return thorUfsArg ("thor-ufs-wbis", &wbis) && wbis == 1; #else return false; #endif }'
    check(' '.join(b.split()).startswith(want), '3 WB-IS: off unless thor-ufs-wbis=1', ' '.join(b.split())[:200])
    check(re.search(r'#ifndef SHENG_UFS_HW_GATES\s*#define SHENG_UFS_HW_GATES SHENG_UFS_NO_PMIC\s*#endif', s) is not None,
          '3 the Thor gates follow SHENG_UFS_NO_PMIC')
    at = s.find('PE_parse_boot_argn ("dpu-scanout"')
    stack = []
    for line in s[:at].splitlines() if at >= 0 else []:
        d = line.strip()
        if re.match(r'#if', d):
            stack.append(d)
        elif d.startswith('#else') and stack:
            stack[-1] = 'else ' + stack[-1]
        elif d.startswith('#endif') and stack:
            stack.pop()
    check(at < 0 or (s.count('"dpu-scanout"') == 1 and '#if !SHENG_UFS_HW_GATES' in stack), '2 ShengUfs does not read dpu-scanout on Thor', stack)

seen = {}
files = [f for f in sorted((a.board / 'package').iterdir()) if f.suffix in ('.c', '.cpp', '.h') and not f.name.endswith('Tests.cpp')]
for root in a.drivers + ([a.ufs] if a.ufs else []):
    files += [f for f in sorted(root.rglob('*')) if f.suffix in ('.c', '.cpp', '.h', '.mm') and
              not {'tests', 'test', 'Test', '.git'} & set(f.relative_to(root).parts)]
def key_of(f):
    if f.parent.name == 'package':
        return 'package/' + f.name
    return {'QcomDwc3.cpp': 'QcomDwc3/', 'NativeUfs.cpp': 'ShengUfs/'}.get(f.name, f.parent.name + '/') + f.name


for f in files:
    text = f.read_text(errors='replace')
    if ARBITER.search(code(text)):
        seen[key_of(f)] = text
extra = sorted(set(seen) - set(GATED))
check(not extra, '5 no other file holds an SPMI arbiter address', extra)
for key, functions in GATED.items():
    if functions is None:
        continue
    text = seen.get(key)
    if text is None and key.startswith('package/'):   # the address may live in a header this file includes
        text = (a.board / key).read_text()
    if text is None:
        check(not a.drivers, f'5 {key} was not found under --drivers')
        continue
    check('#define SHENG_BOARD_NO_PMIC 1' in text and '#define SHENG_BOARD_NO_PMIC 0' not in text, f'5 {key}: SHENG_BOARD_NO_PMIC is 1 by default')
    for fn in functions:
        check(gated(text, fn), f'5 {key} {fn}: returns before any arbiter map')
fan = (a.board / 'package/ThorFan.cpp').read_text()
check(len(re.findall(r'^extern "C"[^\n;=]*\bthor_fan_arb_phys\([^;{]*\) ?\{', code(fan), re.M)) == 1 and
      len(ARBITER.findall(code(fan))) == len(ARBITER.findall((body(code(fan), 'thor_fan_arb_phys') or '').split('\n}\n')[0])) == 4, '5 ThorFan.cpp: the four arbiter bases are in thor_fan_arb_phys and nowhere else')
if a.metal:
    b = body(a.metal.read_text().replace('- (BOOL)commitAndWaitUntilSubmitted {', 'x commitAndWaitUntilSubmitted() {'), 'commitAndWaitUntilSubmitted') or ''
    check('[self waitUntilScheduled];' in b.split('\n')[0], 'Metal (m2v): commitAndWaitUntilSubmitted always waits (T76)')
print('thor-gate-config:', 'FAIL' if bad else 'PASS')
sys.exit(1 if bad else 0)
