#!/usr/bin/env python3
"""Make the file set for the MACOS_ESP partition from a payload build. Writes a directory, never a device.

usage: pack-thor-esp.py [--first-start] [--pocketdeck DIR] PAYLOAD_DIR UNIXNU_EFI DARWINBOOT_EFI OUT

PAYLOAD_DIR holds EFI/UniXNU as copied out of payload.img. The build's own boot line erases Data at every
start and leaves the Thor drivers off; this replaces it with configs/thor-boot-args.txt. The addon gains the
ADSP firmware (battery and charging) and two start jobs (no sleep, Bluetooth).
--first-start adds data-reset=1, which creates the Data store and ERASES an existing one at every start. Use that
set for one start only, then install the set made without it. Without a store of this seed, Data is not writable.
--pocketdeck adds the on-screen keyboard and trackpad for the bottom screen; DIR is the output of
scripts/build-pocketdeck.sh.
OUT contains Apple and vendor files: keep it local.
"""
import hashlib
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import zlib

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = {'adsp.mbn': 'e771ab967310bc210147d5d0f9e455802c35564584d1ed26e64a2eb4e9c2470c',
            'adsp_dtb.mbn': '660fd8f2051bd2dd8694d1b36b70bc339faf6d86b0f80462395e8d229f376477'}
JOBS = {'thor/nosleep.sh': 'nosleep.sh', 'thor/btstart.sh': 'btstart.sh',
        'Library/LaunchDaemons/org.thor.nosleep.plist': 'org.thor.nosleep.plist',
        'Library/LaunchDaemons/org.thor.btstart.plist': 'org.thor.btstart.plist'}
NEEDED = ('thor-fan=3', 'thor-thermal-guard=1', 'thor-wd=2', 'data-persist=2')
LIMIT = 986     # the loader appends 37 bytes for thor-wd=2 to a 1024-byte line


def sha(data):
    return hashlib.sha256(data).hexdigest()


def pad(data):
    return data + bytes(-len(data) % 8)


def names(addon):
    if addon[:8] != b'NGPUADD2' or struct.unpack_from('<Q', addon, 16)[0] != len(addon):
        raise SystemExit('REFUSE addon header')
    at, found = 24, []
    for _ in range(struct.unpack_from('<I', addon, 8)[0]):
        length, _mode, size, packed = struct.unpack_from('<IIQQ', addon, at)
        at += 24
        found.append(addon[at:at + length - 1].decode())
        at += (length + 7) & ~7
        if len(zlib.decompress(addon[at:at + packed])) != size:
            raise SystemExit('REFUSE addon entry ' + found[-1])
        at += (packed + 7) & ~7
    if at != len(addon):
        raise SystemExit('REFUSE addon length')
    return found


def pocketdeck(base):
    """name -> (mode, body). Kept out of the trust cache: macOS never offers Accessibility to a platform binary."""
    listed = dict(reversed(line.split('  ', 1)) for line in (base / 'SHA256SUMS').read_text().splitlines())
    found = {p.relative_to(base).as_posix(): p for d in ('PocketDeck', 'LaunchAgents') for p in (base / d).rglob('*') if p.is_file()}
    if not found or set(found) != set(listed) or any(sha(p.read_bytes()) != listed[n] for n, p in found.items()):
        raise SystemExit(f'REFUSE {base}: files and SHA256SUMS differ')
    if any(len('Library/' + n) >= 160 for n in found):
        raise SystemExit('REFUSE a PocketDeck path is too long')
    return {'Library/' + n: (0o755 if os.access(p, os.X_OK) else 0o644, p.read_bytes()) for n, p in found.items()}


def append(addon, files):
    old, tail = names(addon), b''
    if set(old) & set(files):
        raise SystemExit('REFUSE already packed')
    for name, (mode, body) in files.items():
        raw, packed = name.encode() + b'\0', zlib.compress(body, 9)
        tail += struct.pack('<IIQQ', len(raw), mode, len(body), len(packed)) + pad(raw) + pad(packed)
    total = len(addon) + len(tail)
    if total >= 64 << 20:
        raise SystemExit('REFUSE addon size')
    return addon[:8] + struct.pack('<IIQ', len(old) + len(files), 0, total) + addon[24:] + tail


def main():
    argv = sys.argv[1:]
    first = argv[:1] == ['--first-start']
    argv = argv[first:]
    deck = Path(argv[1]) if argv[:1] == ['--pocketdeck'] and len(argv) > 1 else None
    argv = argv[2:] if deck else argv
    if len(argv) != 4:
        raise SystemExit(__doc__)
    source, unixnu, loader, out = map(Path, argv)
    if out.exists():
        raise SystemExit(f'REFUSE {out} exists')
    args = (ROOT / 'configs/thor-boot-args.txt').read_text().strip()
    words = args.split()
    if len(args) > LIMIT or '"' in args or any(word not in words for word in NEEDED) or any(w.startswith('data-reset') for w in words):
        raise SystemExit('REFUSE boot arguments: too long, a safety argument is missing, or data-reset is set')
    if first:
        # log=1 makes room: the line is close to the loader's limit.
        args = ' '.join([w for w in words if w not in ('log=1', 'log-audio=1')] + ['data-reset=1'])
        if len(args) > LIMIT:
            raise SystemExit('REFUSE the first-start line is too long')
    if b'ThorBatterySource' not in (source / 'EFI/UniXNU/Payloads/kernel.macho').read_bytes():
        raise SystemExit('REFUSE the kernel has no battery code: source scripts/thor-env.sh and build again')
    files = {}
    for name, digest in FIRMWARE.items():
        path = ROOT / '.cache/firmware/qcom/sm8550/thor' / name
        if not path.is_file() or sha(path.read_bytes()) != digest:
            raise SystemExit(f'REFUSE {name}: run scripts/fetch-thor-firmware.py')
        files['fw/' + name] = path.read_bytes()
    files.update({name: (ROOT / 'package/thor-boot' / src).read_bytes() for name, src in JOBS.items()})
    files = {name: (0o644, body) for name, body in files.items()}
    if deck:
        files.update(pocketdeck(deck))
    for image in (unixnu, loader):
        if image.read_bytes()[:2] != b'MZ':
            raise SystemExit(f'REFUSE {image} is not an EFI program')
    shutil.copytree(source / 'EFI/UniXNU', out / 'EFI/UniXNU')
    shutil.copyfile(unixnu, out / 'UNIXNU.EFI')
    pay = out / 'EFI/UniXNU/Payloads'
    shutil.copyfile(loader, pay / 'DarwinBoot.efi')
    addon = pay / 'kernel.macho.gpuaddon'
    addon.write_bytes(append(addon.read_bytes(), files))
    names(addon.read_bytes())
    toml = out / 'EFI/UniXNU/unixnu.toml'
    text, count = re.subn(r'(?m)^args = "[^"]*"$', lambda _: f'args = "{args}"', toml.read_text())
    if count != 1:
        raise SystemExit(f'REFUSE unixnu.toml has {count} args lines')
    toml.write_text(text)
    trust, new = pay / 'kernel.macho.trustcache', out / 'trustcache.new'
    tool = [sys.executable, str(ROOT / 'tools/thor-bt-trust.py')]
    subprocess.run(tool + ['set', addon, trust, pay / 'kernel.macho', toml, new], check=True)
    new.replace(trust)
    subprocess.run(tool + ['check', addon, trust, pay / 'kernel.macho', toml], check=True)
    rows = [f'{sha(p.read_bytes())}  ./{p.relative_to(out)}' for p in sorted(out.rglob('*')) if p.is_file()]
    (out / 'SUMS').write_text('\n'.join(rows) + '\n')
    print(f'PACK_OK {"FIRST START, ERASES DATA" if first else "normal"} {out}: {len(rows)} files, PocketDeck {"yes" if deck else "no"}, boot line {len(args)} bytes')


if __name__ == '__main__':
    main()
