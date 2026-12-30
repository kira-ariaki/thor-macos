#!/usr/bin/env python3
"""Step 1 of Thor C3a: turn the S9U board.toml into the Thor one. Every edit replaces an anchor that must occur exactly once."""
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text()


def sub(old, new):
    global text
    count = text.count(old)
    if count != 1:
        raise SystemExit(f'anchor occurs {count} times: {old[:80]!r}')
    text = text.replace(old, new)


# [board]
sub('"name" = "sheng"\n', '"name" = "thor"\n')
sub('"description" = "Xiaomi Pad 6S Pro"\n', '"description" = "AYN Thor (QCS8550 / SM8550), 16 GiB; S9U macOS layers on the sheng board"\n')
sub('"os_profile" = "ipados-27.0.1-24A446"\n', '"os_profile" = "macos-27.3-26C5035r"\n')

# [userdata]: sda22 MACOS (hw/thor/carveB.log:37, 4096-byte LBAs)
sub('"first_lba" = 3626496\n"last_lba" = 15355903\n', '"first_lba" = 90578688\n"last_lba" = 123871226\n')

# [payload]: UniXNU.efi loads DarwinBoot.efi as a driver (payload.py:224); no Mu-Silicium firmware on Thor
sub('"loader" = "firmware"\n"title" = "Boot"\n', '"loader" = "driver"\n"title" = "UniXNU Thor"\n')

# [device_tree]
sub('"source" = "device:dts/sheng.dts"\n', '"source" = "device:dts/thor.dts"\n')

# macOS kernel arguments (thor-c2-board.md section 2, plus the additions listed in docs/thor-c3-tree.md section 1)
old_args = [line for line in text.splitlines() if line.startswith('"kernel_args" = ["debug=0x14e", "kt_fixed_zones=120", "vm_max_num_swap_files=1"')]
if len(old_args) != 1:
    raise SystemExit('macOS kernel_args line not found exactly once')
thor_args = ['debug=0x14e', 'kt_fixed_zones=120', 'vm_max_num_swap_files=1', '-no_slto_panic', 'use_contiguous_hint=0',
             'native-source-storage=1', 'native-ufs-root=1', 'offline-legacy-gop=1', 'smp=1', 'cpus=7', 'armcpu-spi-ipi=1',
             'armcpu-self-ipi=1', 'vc-text=1', 'exec-log=1', 'log=1', 'data-persist=2', 'data-reset=1', 'apfs-boot-shim=1',
             'timebase-hz=24000000', 'disable-watchdogd=1', 'sheng-video=0',
             's9usb=0', 's9udev=0', 's9aud=0', 's9adsp=0', 's9aus=0', 'backlight=0', 'thermal=0',
             'memfreq=0', 's9play=0', 's9aup=0']   # C3b: children of switches already off, set so none depends on its parent
sub(old_args[0] + '\n', '"kernel_args" = [' + ', '.join(f'"{a}"' for a in thor_args) + ']\n')

# macOS payload.adt: 9.78 GiB window, Thor kept list
sub('"owned_memory_size" = "0x274400000"\n', '"owned_memory_size" = "0x272000000"\n')
kept_old = [line for line in text.splitlines() if line.startswith('"owned_memory_outside_reserved" = ["0xd0000000:0x10000"')]
if len(kept_old) != 1:
    raise SystemExit('S9U outside_reserved line not found exactly once')
kept = Path(sys.argv[2]).read_text().strip()
if not kept.startswith('"owned_memory_outside_reserved" = ['):
    raise SystemExit('kept list file malformed')
# The high-bank strip below the window head: the loader puts the window at 0x8c0004000 (tools/thor-window-check.py),
# so 0x880000000..0x8c0000000 lies outside it, 30 GiB above the low bank; the kernel adopts nothing when its runs span more than 4 GiB.
kept = kept[:-1] + ', "0x880000000:0x40000000"]'
sub(kept_old[0] + '\n', '# Thor: the complement of Linux System RAM in the low bank (b0-recon.out iomem), the splash region, and the high-bank strip\n'
    '# below the window head (tools/thor-outside-kept.py; docs/thor-c3-tree.md section 1).\n' + kept + '\n')

# macOS runtime: no GPU addon (the boot shims addon instead, build-boot-runtime.py:279)
sub('"gpu_addon" = true\n', '"gpu_addon" = false\n')

# macOS components: no AdrenoMetal (payload-stage Metal plugin, only for the GPU addon), no ShengPreflight (Mu-Silicium firmware stage)
sub('"include" = ["ArmDTPlatform", "ArmCpu", "XnuPrelink", "DarwinBoot", "ShengPreflight", "ShengUfs", "RamBlock", "GopFramebuffer", "AppleKeyStoreState", "Adreno740", "AdrenoMetal", "SoftwareAES"]\n',
    '"include" = ["ArmDTPlatform", "ArmCpu", "XnuPrelink", "DarwinBoot", "ShengUfs", "RamBlock", "GopFramebuffer", "AppleKeyStoreState", "Adreno740", "SoftwareAES"]\n')

path.write_text(text)
print('board.toml: Thor edits applied')
