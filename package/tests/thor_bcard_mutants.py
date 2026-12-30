#!/usr/bin/env python3
"""Mutation check for package/ThorBcardTests.cpp: each mutant is one literal edit of package/ThorBcard.h; the tests must fail on each.
  package/tests/thor_bcard_mutants.py [c++]
"""
import os, shutil, subprocess, sys, tempfile
CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
H = 'ThorBcard.h'
MUTANTS = [
    ('red is XRGB red (byte order wrong)', '#define THOR_BCARD_RED 0x000000ffu', '#define THOR_BCARD_RED 0x00ff0000u'),
    ('blue is XRGB blue', '#define THOR_BCARD_BLUE 0x00ff0000u', '#define THOR_BCARD_BLUE 0x000000ffu'),
    ('green half', '#define THOR_BCARD_GREEN 0x0000ff00u', '#define THOR_BCARD_GREEN 0x00008000u'),
    ('quadrants swapped top/bottom', 'return bottom ? (right ? THOR_BCARD_WHITE : THOR_BCARD_BLUE) : (right ? THOR_BCARD_GREEN : THOR_BCARD_RED);',
     'return !bottom ? (right ? THOR_BCARD_WHITE : THOR_BCARD_BLUE) : (right ? THOR_BCARD_GREEN : THOR_BCARD_RED);'),
    ('quadrants swapped left/right', 'const int right = vx >= THOR_BCARD_VIEW_W / 2u,', 'const int right = vx < THOR_BCARD_VIEW_W / 2u,'),
    ('quadrants red/green swapped', '(right ? THOR_BCARD_GREEN : THOR_BCARD_RED);', '(right ? THOR_BCARD_RED : THOR_BCARD_GREEN);'),
    ('quadrants blue/white swapped', 'return bottom ? (right ? THOR_BCARD_WHITE : THOR_BCARD_BLUE)', 'return bottom ? (right ? THOR_BCARD_BLUE : THOR_BCARD_WHITE)'),
    ('quadrant split on native width (540)', 'const int right = vx >= THOR_BCARD_VIEW_W / 2u,', 'const int right = vx >= THOR_BCARD_W / 2u,'),
    ('border 8 px', '#define THOR_BCARD_BORDER 16u', '#define THOR_BCARD_BORDER 8u'),
    ('border 17 px', '#define THOR_BCARD_BORDER 16u', '#define THOR_BCARD_BORDER 17u'),
    ('no right border', ' || vx >= THOR_BCARD_VIEW_W - THOR_BCARD_BORDER ||', ' ||'),
    ('no left border', 'if (vx < THOR_BCARD_BORDER || vy < THOR_BCARD_BORDER', 'if (vy < THOR_BCARD_BORDER'),
    ('no top border', 'vx < THOR_BCARD_BORDER || vy < THOR_BCARD_BORDER ||', 'vx < THOR_BCARD_BORDER ||'),
    ('no bottom border', ' || vy >= THOR_BCARD_VIEW_H - THOR_BCARD_BORDER)', ')'),
    ('right border on native width', 'vx >= THOR_BCARD_VIEW_W - THOR_BCARD_BORDER', 'vx >= THOR_BCARD_W - THOR_BCARD_BORDER'),
    ('bottom border 32 px', 'vy >= THOR_BCARD_VIEW_H - THOR_BCARD_BORDER)', 'vy >= THOR_BCARD_VIEW_H - 2u * THOR_BCARD_BORDER)'),
    ('map CW instead of CCW', '    *vx = y;\n    *vy = THOR_BCARD_W - 1u - x;', '    *vx = THOR_BCARD_H - 1u - y;\n    *vy = x;'),
    ('map transpose without flip', '    *vy = THOR_BCARD_W - 1u - x;', '    *vy = x;'),
    ('map flip without transpose', '    *vx = y;\n    *vy = THOR_BCARD_W - 1u - x;', '    *vx = THOR_BCARD_W - 1u - x;\n    *vy = y;'),
    ('map 180 instead (old native card mirrored both ways)', '    *vx = y;\n    *vy = THOR_BCARD_W - 1u - x;', '    *vx = THOR_BCARD_W - 1u - x;\n    *vy = THOR_BCARD_H - 1u - y;'),
    ('map identity (the T46 card)', '    *vx = y;\n    *vy = THOR_BCARD_W - 1u - x;', '    *vx = x;\n    *vy = y;'),
    ('map transpose + flip of the other axis', '    *vx = y;\n    *vy = THOR_BCARD_W - 1u - x;', '    *vx = THOR_BCARD_H - 1u - y;\n    *vy = THOR_BCARD_W - 1u - x;'),
    ('map off by one', '    *vy = THOR_BCARD_W - 1u - x;', '    *vy = THOR_BCARD_W - x;'),
    ('fill bypasses the mapping', '    thor_bcard_native_to_view(x, y, &vx, &vy);\n    return thor_bcard_view_pixel(vx, vy);', '    (void)vx; (void)vy;\n    return thor_bcard_view_pixel(x, y);'),
    ('view width = native width', '#define THOR_BCARD_VIEW_W THOR_BCARD_H', '#define THOR_BCARD_VIEW_W THOR_BCARD_W'),
    ('arrow points down', 'const uint32_t half = (vy - THOR_BCARD_ARROW_TOP) *', 'const uint32_t half = (THOR_BCARD_ARROW_BASE - 1u - vy) *'),
    ('arrow stem into the blue quadrant', '#define THOR_BCARD_STEM_END 480u', '#define THOR_BCARD_STEM_END 600u'),
    ('arrow missing', '    if (thor_bcard_arrow(vx, vy)) return THOR_BCARD_BLACK;\n', ''),
    ('arrow reaches the border', '#define THOR_BCARD_ARROW_TOP 60u', '#define THOR_BCARD_ARROW_TOP 4u'),
    ('arrow in the green quadrant', '#define THOR_BCARD_ARROW_CX 200u', '#define THOR_BCARD_ARROW_CX 700u'),
    ('stride ignored by fill', 'buf[y * stride_words + x]', 'buf[y * THOR_BCARD_W + x]'),
    ('format XRGB8888 unpack', '#define THOR_B5_UNPACK 0x03010002u', '#define THOR_B5_UNPACK 0x03020001u'),
    ('format with SRCC3_EN', '#define THOR_B5_SRC_FORMAT 0x000236ffu', '#define THOR_B5_SRC_FORMAT 0x000237ffu'),
    ('format not tight', '#define THOR_B5_SRC_FORMAT 0x000236ffu', '#define THOR_B5_SRC_FORMAT 0x000036ffu'),
    ('DMA0 at stage 0 mix 1', '#define THOR_B5_CTL_LAYER 0x01080000u', '#define THOR_B5_CTL_LAYER 0x01040000u'),
    ('no BORDER_OUT', '#define THOR_B5_CTL_LAYER 0x01080000u', '#define THOR_B5_CTL_LAYER 0x00080000u'),
    ('flush without CTL bit', '#define THOR_B5_CTL_FLUSH 0x80020900u', '#define THOR_B5_CTL_FLUSH 0x80000900u'),
    ('flush LM_0 instead of LM_2', '#define THOR_B5_CTL_FLUSH 0x80020900u', '#define THOR_B5_CTL_FLUSH 0x80020840u'),
    ('flush DMA1', '#define THOR_B5_CTL_FLUSH 0x80020900u', '#define THOR_B5_CTL_FLUSH 0x80021100u'),
    ('INTF_ACTIVE INTF_2', '#define THOR_B5_CTL_INTF_ACTIVE 0x2u', '#define THOR_B5_CTL_INTF_ACTIVE 0x4u'),
    ('CTL_TOP command mode', '#define THOR_B5_CTL_TOP 0xf0000000u', '#define THOR_B5_CTL_TOP 0xf0020000u'),
    ('INTF_MUX pingpong 0', '#define THOR_B5_INTF_MUX 0x000f0002u', '#define THOR_B5_INTF_MUX 0x000f0000u'),
    ('prog fetch off by a line', '#define THOR_B5_PROG_FETCH 0x00160061u', '#define THOR_B5_PROG_FETCH 0x0015fbe5u'),
    ('LM blend coverage (B0 0x600)', '#define THOR_B5_LM_BLEND_OP 0x100u', '#define THOR_B5_LM_BLEND_OP 0x600u'),
    ('LM op mode base stage', '#define THOR_B5_LM_OP_MODE 0x2u', '#define THOR_B5_LM_OP_MODE 0x1u'),
    ('DMA0 base = VIG0', '#define THOR_B5_DMA0 0x0ae25000u', '#define THOR_B5_DMA0 0x0ae05000u'),
    ('CTL base = CTL_0', '#define THOR_B5_CTL1 0x0ae17000u', '#define THOR_B5_CTL1 0x0ae16000u'),
    ('LM base = LM_0', '#define THOR_B5_LM2 0x0ae47000u', '#define THOR_B5_LM2 0x0ae45000u'),
    ('buffer over the GOP', '#define THOR_BCARD_PHYS 0xB8800000ull', '#define THOR_BCARD_PHYS 0xB8700000ull'),
    ('buffer outside splash', '#define THOR_BCARD_PHYS 0xB8800000ull', '#define THOR_BCARD_PHYS 0xBA800000ull'),
    ('map bytes not page-rounded', '#define THOR_BCARD_MAP_BYTES ((THOR_BCARD_BYTES + 0xfffu) & ~0xfffu)', '#define THOR_BCARD_MAP_BYTES THOR_BCARD_BYTES'),
]
def main():
    work = tempfile.mkdtemp(prefix='tbcmut.', dir=os.environ.get('TMPDIR'))
    try:
        def run(d):
            exe = os.path.join(d, 't')
            if subprocess.run([CXX, '-std=c++17', '-O1', '-w', '-I', d, '-o', exe, os.path.join(d, 'ThorBcardTests.cpp')], capture_output=True).returncode:
                return 1
            return subprocess.run([exe], capture_output=True).returncode
        base = os.path.join(work, 'base'); os.makedirs(base)
        for f in (H, 'ThorBcardTests.cpp'): shutil.copy(os.path.join(root, 'package', f), base)
        if run(base): print('BASELINE FAILS'); return 2
        killed = bad = 0
        for name, old, new in MUTANTS:
            d = os.path.join(work, 'm'); shutil.rmtree(d, ignore_errors=True); shutil.copytree(base, d)
            p = os.path.join(d, H); t = open(p).read()
            if t.count(old) != 1: print(f'NOT APPLIED ({t.count(old)}): {name}'); bad += 1; continue
            open(p, 'w').write(t.replace(old, new))
            if run(d) == 0: print(f'SURVIVED: {name}'); bad += 1
            else: print(f'killed:   {name}'); killed += 1
        print(f'mutants: {killed} killed, {bad} survived or not applied, of {len(MUTANTS)}')
        return 1 if bad else 0
    finally:
        shutil.rmtree(work, ignore_errors=True)
if __name__ == '__main__':
    sys.exit(main())
