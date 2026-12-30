#!/usr/bin/env python3
"""Deliberate breaks for thor-gate-config.py: each one is made in a copy and must fail with the named check, and only when tampered.
  thor-gate-config-breaks.py BOARD UFS QCOMDWC3 [ADRENOMETAL_FRONTEND]"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
BOARD, UFS, DWC = (Path(x).resolve() for x in sys.argv[1:4])
METAL = Path(sys.argv[4]).resolve() if len(sys.argv) > 4 else None
CMD = ['clang++', '-DSHENG_UFS_ROOT_PARTITION="MACOS"', '-DSHENG_UFS_NO_PMIC=1', '-c', 'NativeUfs.cpp']
DEF, POL, TOML = 'b/configs/thor_macos_defconfig', 'b/package/BootWatchdogPolicy.c', 'b/board.toml'
LIST = 'char PE_builtin_boot_args[]="owner-staged-apps=1 '
ARGS = '"kernel_args" = ["debug=0x14e", '


def swap(old, new, count=1):
    def edit(s):
        assert s.count(old) >= 1, f'not found: {old}'
        return s.replace(old, new, count)
    return edit


def macos_args(s):
    at = s.index('["os_overrides"."macos-27.3-26C5035r"')
    return s[:at] + swap(ARGS, ARGS + '"dpu-scanout=2", ')(s[at:])


def long_line(s):
    at = s.index('["os_overrides"."macos-27.3-26C5035r"')
    return s[:at] + swap(ARGS, ARGS + '"pad=' + 'x' * 500 + '", ')(s[at:])


def nogate(function):
    """Drop the early return of one gated function: its #if SHENG_BOARD_NO_PMIC block becomes #if 0."""
    def edit(s):
        at = [m.start() for m in re.finditer(rf'^(?![ \t#/])[^\n;=]*\b{function} ?\([^;{{}}]*\)\s*\{{', s, re.M)][-1]   # the definition, not a call
        k = s.index('#if SHENG_BOARD_NO_PMIC\n', at) if '#if SHENG_BOARD_NO_PMIC\n' in s[at:] else s.index('#if SHENG_BOARD_NO_PMIC', at)
        return s[:k] + '#if 0' + s[k + len('#if SHENG_BOARD_NO_PMIC'):]
    return edit


BREAKS = [
    ('storage target userdata', DEF, swap('ROOT_PARTITION="MACOS"', 'ROOT_PARTITION="userdata"'), 'the storage target is not userdata'),
    ('storage target unset', DEF, swap('CONFIG_XNU_SHENG_UFS_ROOT_PARTITION="MACOS"\n', ''), 'the storage target is not userdata'),
    ('storage target other', DEF, swap('ROOT_PARTITION="MACOS"', 'ROOT_PARTITION="super"'), 'the storage target is MACOS'),
    ('storage target in .config', 'config', swap('ROOT_PARTITION="MACOS"', 'ROOT_PARTITION="userdata"'), '1 built .config: the storage target is not userdata'),
    ('storage target compiled', 'cmd.json', swap('MACOS', 'userdata'), 'was compiled for MACOS'),
    ('storage target not compiled in', 'cmd.json', swap('"-DSHENG_UFS_ROOT_PARTITION=\\"MACOS\\"", ', ''), 'was compiled for MACOS'),
    ('board LBAs of userdata', TOML, swap('"first_lba" = 90578688', '"first_lba" = 3626496'), 'the LBA range is the MACOS partition'),
    ('NO_PMIC off in defconfig', DEF, swap('CONFIG_XNU_SHENG_UFS_NO_PMIC=y', 'CONFIG_XNU_SHENG_UFS_NO_PMIC=n'), 'SHENG_UFS_NO_PMIC=y'),
    ('dpu-scanout built in', POL, swap(LIST, LIST + 'dpu-scanout=2 '), '2 dpu-scanout is not built in'),
    ('dpu-scanout=0 built in', POL, swap(LIST, LIST + 'dpu-scanout=0 '), '2 dpu-scanout is not built in'),
    ('dpu-scanout on the board line', TOML, macos_args, 'board.toml kernel_args: no forbidden switch'),
    ('dpu-scanout read by ShengUfs', 'u/NativeUfs.cpp', swap('#if !SHENG_UFS_HW_GATES   // T80', '#if 1   // T80'), 'ShengUfs does not read dpu-scanout'),
    ('S9U cover built in', POL, swap(LIST, LIST + 's9pogo=1 '), 'no forbidden switch is built in'),
    ('memfreq=3 built in', POL, swap('memfreq=0', 'memfreq=3'), 'are built in only as 0'),
    ('cpufreq-mem-bcm=1 built in', POL, swap('cpufreq-mem-bcm=0', 'cpufreq-mem-bcm=1'), 'are built in only as 0'),
    ('edge-gold-lmh-shed not built in', POL, swap(' edge-gold-lmh-shed=0', ''), 'default to on are built in as 0'),
    ('WB-IS built in', POL, swap(LIST, LIST + 'thor-ufs-wbis=1 '), 'no forbidden switch is built in'),
    ('WB-IS default on', 'u/NativeUfs.cpp', swap('uint32_t wbis = 0;', 'uint32_t wbis = 1;'), '3 WB-IS'),
    ('WB-IS without the argument', 'u/NativeUfs.cpp', swap('return thorUfsArg ("thor-ufs-wbis", &wbis) && wbis == 1;', 'return true;'), '3 WB-IS'),
    ('Thor gates cut loose', 'u/NativeUfs.cpp', swap('#define SHENG_UFS_HW_GATES SHENG_UFS_NO_PMIC', '#define SHENG_UFS_HW_GATES 0'), 'the Thor gates follow'),
    ('16 KiB in defconfig', DEF, swap('16K_PAGES=n', '16K_PAGES=y'), '4 defconfig'),
    ('page size line missing', DEF, swap('CONFIG_XNU_ARM64_16K_PAGES=n\n', ''), '4 defconfig'),
    ('16 KiB in board.toml', TOML, swap('"page_size" = 4096', '"page_size" = 16384'), '4 board.toml'),
    ('16 KiB in .config', 'config', swap('16K_PAGES=n', '16K_PAGES=y'), '4 built .config'),
    ('S9U defconfig selected', TOML, swap('"defconfig" = "thor_macos_defconfig"', '"defconfig" = "sheng_macos_4k_defconfig"'), 'selects thor_macos_defconfig'),
    ('LED worker runs', 'b/package/ShengLed.cpp', nogate('ledThread'), '5 package/ShengLed.cpp ledThread'),
    ('LED probe runs', 'b/package/ShengLed.cpp', nogate('sheng_led_probe'), '5 package/ShengLed.cpp sheng_led_probe'),
    ('LED macro 0', 'b/package/ShengLed.cpp', swap('#define SHENG_BOARD_NO_PMIC 1', '#define SHENG_BOARD_NO_PMIC 0'), '5 package/ShengLed.cpp: SHENG_BOARD_NO_PMIC'),
    ('reset maps', 'b/package/BootReset.c', nogate('open_maps'), '5 package/BootReset.c open_maps'),
    ('clock maps', 'b/package/BoardClock.cpp', nogate('openArbiter'), '5 package/BoardClock.cpp openArbiter'),
    ('Wi-Fi PMIC maps', 'b/package/WifiProbe.cpp', nogate('pmicOpen'), '5 package/WifiProbe.cpp pmicOpen'),
    ('button maps', 'b/package/ButtonProbe.cpp', nogate('setup'), '5 package/ButtonProbe.cpp setup'),
    ('USB probe runs', 'b/package/UsbProbe.cpp', nogate('sheng_usb_probe'), '5 package/UsbProbe.cpp sheng_usb_probe'),
    ('USB repeater maps', 'd/QcomDwc3.cpp', nogate('repeater'), '5 QcomDwc3/QcomDwc3.cpp repeater'),
    ('USB gpio4 maps', 'd/QcomDwc3.cpp', nogate('s9uGpio4'), '5 QcomDwc3/QcomDwc3.cpp s9uGpio4'),
    ('new arbiter user', 'b/package/ThermalProbe.cpp', lambda s: s + '\nstatic const unsigned long long kNew = 0x0c500000;\n', '5 no other file holds'),
    ('fan file, second user', 'b/package/ThorFan.cpp', lambda s: s + '\nunsigned long long other() {return 0x0c500000;}\n', '5 ThorFan.cpp'),
    ('boot line too long', TOML, long_line, '6 board.toml kernel_args'),
    ('final line too long', 'line.toml', swap('args = "', 'args = "pad=' + 'x' * 900 + ' '), '6 final boot line'),
    ('dpu-scanout on the final line', 'line.toml', swap('args = "', 'args = "dpu-scanout=1 '), '2 final boot line'),
]
if METAL:
    BREAKS.append(('Metal commit does not wait', 'm.mm', swap('[(id<MTLCommandBuffer>)self commit];[self waitUntilScheduled];return', '[(id<MTLCommandBuffer>)self commit];return'),
                   'commitAndWaitUntilSubmitted always waits'))


def run(root):
    cmd = [sys.executable, str(HERE / 'thor-gate-config.py'), '--board', root / 'b', '--ufs', root / 'u', '--drivers', root / 'd',
           '--config', root / 'config', '--command', root / 'cmd.json', '--line', root / 'line.toml']
    r = subprocess.run([*map(str, cmd), *(['--metal', str(root / 'm.mm')] if METAL else [])], capture_output=True, text=True)
    return r.returncode, [x for x in r.stdout.splitlines() if x.startswith('FAIL: ')], r.stderr


bad = 0
with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    (root / 'b').mkdir()
    shutil.copy(BOARD / 'board.toml', root / 'b')
    for d in ('configs', 'package'):
        shutil.copytree(BOARD / d, root / 'b' / d, ignore=shutil.ignore_patterns('tests', '*.o'))
    shutil.copytree(UFS, root / 'u', ignore=shutil.ignore_patterns('.git', 'tests'))
    shutil.copytree(DWC, root / 'd', ignore=shutil.ignore_patterns('.git', 'tests'))
    shutil.copy(root / DEF, root / 'config')
    (root / 'cmd.json').write_text(json.dumps(CMD))
    (root / 'line.toml').write_text('args = "debug=0x14e native-ufs-root=1"\n')
    if METAL:
        shutil.copy(METAL, root / 'm.mm')
    code, fails, err = run(root)
    print('clean copy:', 'PASS' if code == 0 else 'FAIL', *fails, err[-400:])
    bad += code != 0
    for label, name, edit, want in BREAKS:
        f = root / name
        keep = f.read_text()
        changed = edit(keep)
        assert changed != keep, label
        f.write_text(changed)
        code, fails, err = run(root)
        f.write_text(keep)
        ok = code == 1 and any(want in x for x in fails) and not err
        bad += not ok
        print(('caught ' if ok else 'MISSED ') + label + ': ' + (fails[0][:130] if fails else f'rc={code} {err[-200:]}'))
    code, _, _ = run(root)
    bad += code != 0
    print('restored copy:', 'PASS' if code == 0 else 'FAIL')
print(f'thor-gate-config-breaks: {len(BREAKS)} breaks, {bad} problems')
sys.exit(1 if bad else 0)
