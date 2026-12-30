#!/usr/bin/env python3
"""Thor C3b: board macro SHENG_BOARD_NO_PMIC for the package's SPMI arbiter users (line-preserving, like make-ufs-gates.py).

With SHENG_BOARD_NO_PMIC (default 1 here) each function that maps the SPMI arbiter returns its own failure before any map:
  BootReset.c open_maps (boot_reset_probe/_mark_bootloader/_bootloader), BoardClock.cpp openArbiter, WifiProbe.cpp pmicOpen,
  ButtonProbe.cpp setup and rtcThread, UsbProbe.cpp roPmic.
Every inserted block ends with `#line N` (N = original number of the next line), so without the macro every token keeps its line.
Each anchor must occur exactly once; nothing is written until all anchors matched.

  python3 make-pkg-gates.py PACKAGE_DIR
"""
import sys
from pathlib import Path

root = Path(sys.argv[1])
# Default ON: this package directory is AYN Thor's own copy, built by three scripts (build-sheng-source-storage.py: BootReset.c;
# build-sheng-source-drivers.py: ButtonProbe.cpp; build-gop-legacy-display-27.py: BoardClock, WifiProbe, UsbProbe), so the gate does
# not depend on a flag reaching each of them. -DSHENG_BOARD_NO_PMIC=0 gives the S9U code back (the identity check uses it).
ON = ('#ifndef SHENG_BOARD_NO_PMIC\n#define SHENG_BOARD_NO_PMIC 1   /* AYN Thor: no PMIC/SPMI access */\n#endif\n'
      '#if SHENG_BOARD_NO_PMIC != 0 && SHENG_BOARD_NO_PMIC != 1\n#error "SHENG_BOARD_NO_PMIC must be 0 or 1"\n#endif\n'
      '#if SHENG_BOARD_NO_PMIC\n')
# (file, anchor: the gate goes right after it, failure statement)
GATES = [
    ('BootReset.c', '  memset(m, 0, sizeof *m);\n  m->find = -1;\n', '  return 1;   /* Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC) */\n'),
    ('BoardClock.cpp', 'bool openArbiter() {\n    if (gOpened) return gRtc >= 0;\n    gOpened = true;\n',
     '    flag(kNoArbiter); return false;   // Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC)\n'),
    ('WifiProbe.cpp', 'bool pmicOpen(Pmic &p) {\n', '    return false;   // Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC)\n'),
    ('ButtonProbe.cpp', 'bool setup() {\n', '    fail(1, -12); return false;   // Thor: no SPMI arbiter or PDC map (SHENG_BOARD_NO_PMIC)\n'),
    ('ButtonProbe.cpp', 'void rtcThread(void *, wait_result_t) {\n', '    rtcFail(1, -1); return;   // Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC)\n'),
    ('UsbProbe.cpp', 'void roPmic() {\n', '    return;   // Thor: no SPMI arbiter map (SHENG_BOARD_NO_PMIC)\n'),
]
pending = {}
for name, anchor, failure in GATES:
    text = pending.get(name, (root / name).read_text())
    original = (root / name).read_text()
    if text.count(anchor) != 1 or original.count(anchor) != 1:
        raise SystemExit(f'{name}: anchor occurs {text.count(anchor)} times: {anchor[:70]!r}')
    # the original line number of the line after the anchor
    next_line = original[:original.index(anchor) + len(anchor)].count('\n') + 1
    pending[name] = text.replace(anchor, anchor + ON + failure + '#endif\n' + f'#line {next_line}\n')
for name, text in pending.items():
    (root / name).write_text(text)
print('gated:', ', '.join(f'{n}' for n, _, _ in GATES))
