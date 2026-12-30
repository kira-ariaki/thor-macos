#!/usr/bin/env python3
"""Thor C3b: the final boot-argument set of a Thor macOS boot and every gate argument's effective value.

Precedence (patches/xnu-12377/zzzz-sheng-ipados27-bringup.patch, pexpert/gen/bootargs.c PE_parse_boot_argn and
PE_parse_boot_arg_str): the command line (PE_boot_args(): board.toml kernel_args) is searched first; only an argument absent from
it is looked up in PE_builtin_boot_args (package/BootWatchdogPolicy.c). name=0 on the command line therefore turns a built-in off.

  final-args.py BOARD_TOML BOOTWATCHDOGPOLICY_C [OS_PROFILE]
"""
import re
import sys
import tomllib
from pathlib import Path

board = tomllib.loads(Path(sys.argv[1]).read_text())
os_name = sys.argv[3] if len(sys.argv) > 3 else board['board']['os_profile']
cmdline = board.get('os_overrides', {}).get(os_name, {}).get('payload', {}).get('kernel_args') or board['payload']['kernel_args']
source = Path(sys.argv[2]).read_text()
m = re.search(r'char PE_builtin_boot_args\[\]\s*=\s*((?:"[^"]*"\s*|#if XNU_TARGET_OS_OSX\s*|#endif\s*)+);', source)
if not m:
    raise SystemExit('PE_builtin_boot_args not found')
builtin = ' '.join(re.findall(r'"([^"]*)"', m.group(1))).split()   # macOS build: the #if XNU_TARGET_OS_OSX part is included


def parse(tokens):
    d = {}
    for t in tokens:
        name, _, value = t.partition('=')
        d.setdefault(name, value if _ else '(flag)')
    return d


cmd, built = parse(cmdline), parse(builtin)
print(f'command line ({os_name}): {len(cmdline)} arguments, {len(" ".join(cmdline))} bytes; built-in: {len(builtin)} arguments')


def effective(name):
    if name in cmd:
        return cmd[name], 'cmdline'
    if name in built:
        return built[name], 'builtin'
    return None, 'unset'


GATES = ['autoreset', 'log', 'ufs-bench', 'native-ufs-probe', 'native-ufs-root', 'native-source-storage', 'bs48', 'wifi', 'dpu',
         'dpu-scanout', 'offline-keystore', 'offline-key-events', 'fg', 'cpufreq', 'thermal', 'memfreq', 'ddrpin', 'thermal-level',
         'board-clock', 'gpu-pool', 'gpu-power', 'sheng-video', 'gt9916', 'touch', 'bluetooth', 'log-bluetooth', 'usb', 's9usb', 's9udev',
         'ethernet', 's9aus', 's9play', 's9ramp', 'adsp', 's9adsp', 's9aud', 's9aup', 's9amp', 'battery', 'audio', 'rtc-off', 'buttons',
         's9pwr', 'backlight', 's9oled', 's9disp', 'keyboard', 'keyboard-lone', 's9tap', 's9pogo', 'offline-hid-input', 'lite']
for name in GATES:
    value, where = effective(name)
    shadow = f'  (built-in {built[name]} overridden)' if where == 'cmdline' and name in built else ''
    print(f'  {name:22} = {value if value is not None else "-":8} [{where}]{shadow}')
