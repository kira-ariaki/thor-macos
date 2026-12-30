#!/usr/bin/env python3
"""Thor C3a: run the tree's own ADT path (payload.py:194-198 -> devicetree.compile_hardware + devicetree.generate) on Linux for a
board, without the kernel or payload steps, and print what the generated ADT holds. Negative controls with --mutate.

  python3 adt-check.py UNIXNU_DIR BOARD_DIR SOC_DIR OUT_DIR [--mutate NAME]
"""
import argparse
import struct
import sys
from copy import deepcopy
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('unixnu')
p.add_argument('board')
p.add_argument('soc')
p.add_argument('out')
p.add_argument('--mutate', choices=['none', 'size-over-cap', 'size-not-2m', 'dram-size', 'two-memory', 'memory-two-regs'], default='none')
a = p.parse_args()
sys.path.insert(0, str(Path(a.unixnu) / 'scripts'))
from unixnu.cli import parser  # noqa: E402
from unixnu.config import Context  # noqa: E402
from unixnu.devicetree import compile_hardware, generate  # noqa: E402
from unixnu.util import Error  # noqa: E402

args = parser().parse_args(['status', '-D', a.board, '--os', 'macos-27', '--out', a.out,
                            '--local-module', f'soc:sm8550={a.soc}'])
ctx = Context(args)
ctx.logs.mkdir(parents=True, exist_ok=True)
board = deepcopy(ctx.board)
print(f'board {ctx.name}: os {board["board"]["os_profile"]}, device_tree {board["device_tree"]}, work {ctx.work}')

if a.mutate == 'two-memory':
    src = Path(a.board) / 'dts/thor.dts'
    text = src.read_text().replace('    reserved-memory {', '    memory@880000000 {\n        device_type = "memory";\n'
                                   '        reg = <0x8 0x80000000 0x1 0x0>;\n    };\n\n    reserved-memory {', 1)
    mutated = Path(a.out) / 'thor-two-memory.dts'
    mutated.write_text(text)
    board['device_tree'] = dict(board['device_tree'], source=str(mutated.resolve()))
    ctx.board = board
if a.mutate == 'memory-two-regs':
    src = Path(a.board) / 'dts/thor.dts'
    text = src.read_text().replace('reg = <0 0x80000000 0 0x80000000>;', 'reg = <0 0x80000000 0 0x80000000>, <0x8 0x80000000 0x2 0x0>;', 1)
    mutated = Path(a.out) / 'thor-memory-two-regs.dts'
    mutated.write_text(text)
    board['device_tree'] = dict(board['device_tree'], source=str(mutated.resolve()))
    ctx.board = board
adt_opts = board['payload']['adt']
if a.mutate == 'size-over-cap':
    adt_opts['owned_memory_size'] = '0x300200000'
if a.mutate == 'size-not-2m':
    adt_opts['owned_memory_size'] = '0x200100000'
if a.mutate == 'dram-size':
    board['payload']['dram_size'] = '0x100000000'

try:
    dtb = compile_hardware(ctx)
    # The payload's inputs for a macOS build: Data seed, trust cache, the boot-shims addon (gpu_addon false), root policies.
    blob = generate(dtb, board, unique_chip_id='0123456789abcdef', data=True, trust=True, addon=True, root_policies=True)
except Error as error:
    print(f'RESULT: Error: {error}')
    sys.exit(3)
out = Path(a.out) / f'{ctx.name}-{a.mutate}.adt'
out.write_bytes(blob)
print(f'hardware.dtb {dtb} ({dtb.stat().st_size} B); ADT {out} ({len(blob)} B)')


def parse(data, at=0):
    nprops, nchildren = struct.unpack_from('<II', data, at)
    at += 8
    props = {}
    for _ in range(nprops):
        name, length = struct.unpack_from('<32sI', data, at)
        at += 36
        props[name.rstrip(b'\0').decode()] = data[at:at + length]
        at += length + (-length % 4)
    children = []
    for _ in range(nchildren):
        child, at = parse(data, at)
        children.append(child)
    return (props, children), at


(root, end) = parse(blob)
assert end == len(blob), (end, len(blob))
props, children = root


def name(node):
    return node[0]['name'].rstrip(b'\0').decode()


kids = {name(c): c for c in children}
chosen = kids['chosen'][0]
u64 = lambda b: struct.unpack('<Q', b)[0]  # noqa: E731
print('root compatible', [s.decode() for s in props['compatible'].split(b'\0') if s], 'model', props['model'].rstrip(b'\0').decode())
print(f'chosen dram-base {u64(chosen["dram-base"]):#x} dram-size {u64(chosen["dram-size"]):#x} '
      f'darwinboot-memory-size {u64(chosen["darwinboot-memory-size"]):#x}')
print('chosen tables: excluded', len(chosen['darwinboot-memory-excluded']) // 16, 'outside', len(chosen['darwinboot-memory-outside']) // 16,
      'loader-inputs', len(chosen['darwinboot-loader-inputs']), 'B')
kept = chosen['darwinboot-memory-outside-kept']
pairs = [struct.unpack_from('<QQ', kept, i) for i in range(0, len(kept), 16)]
print(f'outside-kept {len(pairs)} ranges, {sum(s for _, s in pairs) / 2**20:.1f} MiB; first {pairs[0][0]:#x}+{pairs[0][1]:#x}, '
      f'last {pairs[-1][0]:#x}+{pairs[-1][1]:#x}')
mm = kids['chosen'][1][0]
print('memory-map', sorted(k for k in mm[0] if k != 'name'))
print('chip-id', hex(struct.unpack('<I', chosen['chip-id'])[0]), 'root-matching' in chosen and chosen['root-matching'][:120])
for c in kids['cpus'][1]:
    pr = c[0]
    print(f'  {name(c)} reg {struct.unpack("<I", pr["reg"])[0]:#x} {pr["compatible"].rstrip(bytes(1)).decode()} '
          f'{pr["state"].rstrip(bytes(1)).decode()} cluster {chr(struct.unpack("<I", pr["cluster-type"])[0])} '
          f'timebase {struct.unpack("<I", pr["timebase-frequency"])[0]}')
armio = kids['arm-io']
print('arm-io ranges', [hex(v) for v in struct.unpack('<QQQ', armio[0]['ranges'])], 'children', [name(c) for c in armio[1]])
for c in armio[1]:
    print(f'  {name(c)} reg {c[0].get("reg", b"").hex()} compatible {c[0].get("compatible", b"").split(bytes(1))[0].decode()}')
print('top-level', [name(c) for c in children])
print('RESULT: OK')
