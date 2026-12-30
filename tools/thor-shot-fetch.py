#!/usr/bin/env python3
"""kern.thor_shot_top / kern.thor_shot_bottom (package/ThorShot.h) to upright landscape PNG files. Standard library only.

  ssh root@HOST 'sysctl -b kern.thor_shot_top; sysctl -b kern.thor_shot_bottom' | tools/thor-shot-fetch.py -o shot -
  tools/thor-shot-fetch.py -o shot top.raw bottom.raw        -> shot-top.png shot-bottom.png

Input: any number of records, one after the other, from files or stdin (-). The names need root (an ssh account without it: sudo).
Do not go by the exit status of sysctl(8): when the kernel refuses the read (no root, that screen not running, another read in progress) it
prints nothing and, by its source (system_cmds sysctl.c parse, show_var), still exits 0. Without thor-shot=1 the name is unknown (exit 1).

Rotation, from GopFramebuffer NativeLegacyRequest.h native_legacy_rotate_pixels: the driver puts pixel (x, y) of the W x H picture at
(H-1-y, x) for sheng-fb-rotate=3 and at (y, W-1-x) for 1. Undone here: row y of the upright picture is the memory's column H-1-y read downwards
for 3, and column y read upwards for 1. tools/thor-shot-fetch-test.py runs this against the driver's own code.
The bottom picture is the one before its final turn into the panel's scanout buffer."""
import argparse
import array
import struct
import sys
import zlib
from pathlib import Path

HEADER = struct.Struct('<10I3Q')
NAMES = {0: 'top', 1: 'bottom'}


def records(data):
    at = 0
    while at < len(data):
        if len(data) - at < HEADER.size:
            raise ValueError(f'{len(data) - at} bytes left at offset {at}, a header has {HEADER.size}')
        magic, version, head, screen, w, h, stride, fmt, rotation, flags, size, count, uptime = HEADER.unpack_from(data, at)
        if magic != 0x544f4853:
            raise ValueError(f'no SHOT header at offset {at}')
        if version != 1 or head < HEADER.size or fmt != 0x41524742 or rotation not in (0, 1, 3) or screen not in NAMES:
            raise ValueError(f'unknown record: version {version} header {head} format {fmt:#x} rotation {rotation} screen {screen}')
        if not 0 < w <= 16384 or not 0 < h <= 16384 or stride < 4 * w or size != stride * h:
            raise ValueError(f'bad shape: {w} x {h} stride {stride} data {size}')
        if len(data) - at - head < size:
            raise ValueError(f'{NAMES[screen]}: {len(data) - at - head} of {size} picture bytes')
        yield dict(screen=screen, width=w, height=h, stride=stride, rotation=rotation, flags=flags, count=count,
                   uptime_ms=uptime), data[at + head:at + head + size]
        at += head + size


def upright(info, rows):
    """(width, height, BGRA bytes without padding), turned back."""
    w, h, stride = info['width'], info['height'], info['stride']
    packed = b''.join(rows[y * stride:y * stride + 4 * w] for y in range(h))
    if info['rotation'] == 0:
        return w, h, packed
    pixels = array.array('I')
    if pixels.itemsize != 4:
        raise SystemExit('array type I is not 4 bytes here')
    pixels.frombytes(packed)
    out = array.array('I')
    for y in range(w):   # the upright picture is h wide and w high
        out.extend(pixels[w - 1 - y::w] if info['rotation'] == 3 else pixels[y::w][::-1])
    return h, w, out.tobytes()


def png(w, h, bgra):
    rgb = bytearray(3 * w * h)
    rgb[0::3], rgb[1::3], rgb[2::3] = bgra[2::4], bgra[1::4], bgra[0::4]
    raw = b''.join(b'\0' + rgb[3 * w * y:3 * w * (y + 1)] for y in range(h))

    def chunk(kind, body):
        return struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body))
    return b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b'')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('-o', '--out', default='thor-shot', help='prefix of the PNG names')
    p.add_argument('inputs', nargs='+', help='files, or - for stdin')
    a = p.parse_args()
    seen = {}
    for name in a.inputs:
        data = sys.stdin.buffer.read() if name == '-' else Path(name).read_bytes()
        if not data:
            print(f'{name}: empty. sysctl prints nothing on an error: root? thor-shot=1? screen running?', file=sys.stderr)
            return 1
        try:
            for info, rows in records(data):
                w, h, picture = upright(info, rows)
                screen = NAMES[info['screen']]
                seen[screen] = seen.get(screen, 0) + 1
                path = Path(f'{a.out}-{screen}' + (f'-{seen[screen]}' if seen[screen] > 1 else '') + '.png')
                path.write_bytes(png(w, h, picture))
                print(f'{path}: {w} x {h}, copy {info["count"]}, uptime {info["uptime_ms"] / 1000:.1f} s, rotation {info["rotation"]} undone'
                      + (', before the final turn' if info['flags'] & 1 else ''))
        except ValueError as e:
            print(f'{name}: {e}', file=sys.stderr)
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
