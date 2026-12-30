#!/usr/bin/env python3
"""Thor C3a: the kernel archive plan (kernel.archive_plan, what 'unixnu build kernel' runs in order) and the component set for
the Thor board, through the tree's own Context/components code; plus the same with Adreno740 also removed (c2 section 2 as
written), which must fail.

  python3 plan-check.py UNIXNU_DIR SOC_DIR OUT_DIR BOARD
"""
import sys
from pathlib import Path

unixnu, soc, out, board = Path(sys.argv[1]).resolve(), sys.argv[2], sys.argv[3], sys.argv[4]
sys.path.insert(0, str(unixnu / 'scripts'))
from unixnu import components  # noqa: E402
from unixnu.cli import parser  # noqa: E402
from unixnu.config import Context  # noqa: E402
from unixnu.kernel import archive_plan  # noqa: E402
from unixnu.util import Error  # noqa: E402

for label, drop in (('thor board.toml', []), ('thor without Adreno740 too', ['Adreno740'])):
    ctx = Context(parser().parse_args(['status', '-D', board, '--os', 'macos-27', '--out', out, '--local-module', f'soc:sm8550={soc}']))
    include = [c for c in ctx.board['components']['include'] if c not in drop]
    ctx.board['components']['include'] = include
    print(f'== {label}: include {include}')
    try:
        ctx.component_specs = components.selected(ctx)
        print('  selected (with dependencies):', [s['id'] for s in ctx.component_specs])
        plan = archive_plan(ctx)
        print('  archive plan:', [entry['id'] if kind == 'component' else entry for kind, entry in plan])
        print('  RESULT: OK')
    except Error as error:
        print(f'  RESULT: Error: {error}')
