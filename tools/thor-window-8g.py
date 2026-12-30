#!/usr/bin/env python3
"""Where DarwinBoot puts an 8 GiB window on Thor: tools/window_model.py (a model of MemoryWindow.h DarwinWindowStart, Thor C1) on R01 MEMMAP.TXT."""
import contextlib, importlib.util, io, sys
from pathlib import Path
spec = importlib.util.spec_from_file_location('wm', Path(__file__).with_name('window_model.py'))
wm = importlib.util.module_from_spec(spec)
sys.argv = [sys.argv[0]] + sys.argv[1:]
with contextlib.redirect_stdout(io.StringIO()):
    spec.loader.exec_module(wm)
G = 1 << 30
size = 0x200000000
head = 0x10000000 + max(size // 64, 0x2000000)
start, usable = wm.window_start(wm.D, head, size)
print(f'window {size:#x}: DarwinWindowStart picks {start:#x}..{start + size:#x}, usable {usable / G:.3f} GiB')
for c in (0x880004000, 0x8c0004000):
    print(f'  candidate {c:#x}: usable {wm.window_usable(wm.D, c, size) / G:.4f} GiB')
low = sum(e - s for t, _, s, e in wm.D if t == 7 and e <= 1 << 32)
strip = sum(max(0, min(e, start) - max(s, 0x880000000)) for t, _, s, e in wm.D if t == 7)
print(f'free (Conventional) outside the window: low bank {low / 2**20:.1f} MiB, high strip below the window {strip / 2**20:.1f} MiB')
