#!/usr/bin/env python3
"""Thor C3a: which driver directories tree.assemble links into <work>/tree/drivers (components.resolve, the set assemble walks),
for the Thor include list and for it plus AdrenoMetal. Adreno740/NativeAdrenoAccelerator.cpp:9 includes
"../AdrenoMetal/OriginalAcceleratorABI.h", which resolves through tree/drivers/.

  python3 tree-links-check.py UNIXNU_DIR SOC_DIR OUT_DIR BOARD
"""
import sys
from pathlib import Path
unixnu, soc, out, board = Path(sys.argv[1]).resolve(), sys.argv[2], sys.argv[3], sys.argv[4]
sys.path.insert(0, str(unixnu / 'scripts'))
from unixnu import components  # noqa: E402
from unixnu.cli import parser  # noqa: E402
from unixnu.config import Context  # noqa: E402
for label, add in (('thor board.toml', []), ('thor + AdrenoMetal', ['AdrenoMetal'])):
    ctx = Context(parser().parse_args(['status', '-D', board, '--os', 'macos-27', '--out', out, '--local-module', f'soc:sm8550={soc}']))
    ctx.board['components']['include'] = ctx.board['components']['include'] + add
    linked = sorted(name for (kind, name) in components.resolve(ctx, {}) if kind == 'driver')
    print(f'{label}: tree/drivers gets {linked}; AdrenoMetal linked: {"AdrenoMetal" in linked}')
