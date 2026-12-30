#!/usr/bin/env python3
"""Host test of tools/thor-shot-fetch.py: an asymmetric landscape picture is turned by the display driver's own C code (the plain routine and the
banded one that fb-rot=4 runs), stored as the kernel stores it, and must come back upright. argv: [--gop GopFramebuffer dir] [--cc cc]
With --gop the applied NativeLegacyRequest.h is compiled; without it the three functions are taken from patches-external/GopFramebuffer.patch."""
import argparse, importlib.util, re, struct, subprocess, sys, tempfile, zlib
from pathlib import Path
here = Path(__file__).resolve().parent
p = argparse.ArgumentParser(); p.add_argument('--gop', type=Path); p.add_argument('--cc', default='cc'); a = p.parse_args()
spec = importlib.util.spec_from_file_location('fetch', here / 'thor-shot-fetch.py'); fetch = importlib.util.module_from_spec(spec); sys.dont_write_bytecode = True
spec.loader.exec_module(fetch)
bad = n = 0


def check(ok, what):
    global bad, n
    n += 1; bad += not ok
    if not ok: print('FAIL:', what)


def unpng(b):
    at, body = 8, b''
    while at < len(b):
        size, kind = struct.unpack_from('>I4s', b, at); part = b[at + 8:at + 8 + size]
        if struct.unpack_from('>I', b, at + 8 + size)[0] != zlib.crc32(kind + part): raise ValueError('crc')
        if kind == b'IHDR': w, h = struct.unpack_from('>II', part)
        if kind == b'IDAT': body += part
        at += 12 + size
    raw = zlib.decompress(body); row = 3 * w + 1
    return w, h, [[tuple(raw[y * row + 1 + 3 * x:y * row + 4 + 3 * x]) for x in range(w)] for y in range(h)]


def rec(screen, w, h, stride, rotation, rows, head=64):
    return fetch.HEADER.pack(0x544f4853, 1, head, screen, w, h, stride, 0x41524742, rotation, screen, stride * h, 7, 61000) + b'x' * (head - 64) + rows


with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    if a.gop:
        code = f'#include "{(a.gop / "NativeLegacyRequest.h").resolve()}"\n'
    else:
        added = '\n'.join(l[1:] for l in (here.parent / 'patches-external/GopFramebuffer.patch').read_text().splitlines()
                          if l.startswith('+') and not l.startswith('+++'))
        code = '#define native_legacy_surface_bounds(w,h,s,a,b) ((w) && (h) && (s)>=(uint64_t)(w)*4 && (uint64_t)(s)*(h)<=(b))\n'
        for name in ('native_legacy_rotate_pixels', 'native_legacy_rot3_range_ok', 'native_legacy_rotate3_bands_range'):
            code += re.search(rf'^static inline int {name}\(.*?^}}\n', added, re.M | re.S).group(0)
    (d / 't.c').write_text('#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n' + code + r"""
int main(int c, char **v) {
    const uint32_t w = atoi(v[1]), h = atoi(v[2]), mode = atoi(v[3]), out = atoi(v[4]);   /* out: the scanout's stride */
    unsigned char *s = malloc((size_t)w * h * 4), *t = aligned_alloc(64, ((size_t)w * h * 4 + 63) / 64 * 64), *pad = calloc(1, out); (void)c;
    if (fread(s, 4, (size_t)w * h, stdin) != (size_t)w * h) return 2;
    if (mode == 33) {for (uint32_t x = 0; x < w; x += 32) if (!native_legacy_rotate3_bands_range(t, (uint64_t)w * h * 4, s, (uint64_t)w * h * 4, w * 4, w, h, 256, x, x + 32 < w ? x + 32 : w)) return 3;}
    else if (!native_legacy_rotate_pixels(t, (uint64_t)w * h * 4, s, (uint64_t)w * h * 4, w * 4, w, h, mode)) return 3;
    for (uint32_t y = 0; y < w; ++y) {fwrite(t + (size_t)y * h * 4, 4, h, stdout); fwrite(pad, 1, out - h * 4, stdout);}   /* the store loop: w rows of h pixels */
    return 0;
}""")
    subprocess.run([a.cc, '-O1', '-w', '-o', d / 't', d / 't.c'], check=True)
    for w, h in ((96, 54), (70, 34), (1920, 1080)):
        # top left red, a green bar on the top edge, a blue bar on the left edge, everything else its own position
        want = [[(255, 0, 0) if x < 8 and y < 4 else (0, 255, 0) if y == 0 else (0, 0, 255) if x == 0 else (x & 255, y & 255, (x >> 8) << 4 | y >> 8) for x in range(w)] for y in range(h)]
        source = b''.join(bytes((b, g, r, 0xff)) for row in want for r, g, b in row)
        for mode, value in ((3, 3), (33, 3), (1, 1)):
            for stride in (h * 4, h * 4 + 32):
                panel = subprocess.run([d / 't', str(w), str(h), str(mode), str(stride)], input=source, capture_output=True, check=True).stdout
                r = rec(0, h, w, stride, value, panel)
                (d / 'in').write_bytes(r)
                run = subprocess.run([sys.executable, here / 'thor-shot-fetch.py', '-o', d / 'o', d / 'in'], capture_output=True, text=True)
                check(run.returncode == 0 and unpng((d / 'o-top.png').read_bytes()) == (w, h, want), f'top {w}x{h} mode {mode} stride {stride} {run.stderr}')
        wrong = 1 if h < 1000 else 3   # the test sees a wrong direction
        info, rows = next(fetch.records(rec(0, h, w, h * 4, wrong, subprocess.run([d / 't', str(w), str(h), '3', str(h * 4)], input=source, capture_output=True, check=True).stdout)))
        check((unpng(fetch.png(*fetch.upright(info, rows)))[2] == want) == (wrong == 3), f'direction {w}x{h}')
    # the bottom screen: no turn, padding dropped; both records on stdin, a longer header skipped
    want = [[(x, y, x ^ y) for x in range(20)] for y in range(12)]
    rows = b''.join(b''.join(bytes((b, g, r, 0)) for r, g, b in row) + b'\xaa' * 16 for row in want)
    two = r + rec(1, 20, 12, 96, 0, rows, head=80)
    run = subprocess.run([sys.executable, here / 'thor-shot-fetch.py', '-o', d / 's', '-'], input=two, capture_output=True)
    check(run.returncode == 0 and unpng((d / 's-bottom.png').read_bytes()) == (20, 12, want) and (d / 's-top.png').exists(), 'both on stdin')
    for what, data in (('empty', b''), ('cut', two[:-1]), ('header cut', two[:40]), ('magic', b'x' + two[1:]), ('tail', two + b'junk')):
        run = subprocess.run([sys.executable, here / 'thor-shot-fetch.py', '-o', d / 'x', '-'], input=data, capture_output=True)
        check(run.returncode == 1 and run.stderr and b'Traceback' not in run.stderr, f'refuses: {what}')
print(f'thor-shot-fetch-test: {n} checks, {bad} failures')
sys.exit(1 if bad else 0)
