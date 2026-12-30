#!/usr/bin/env python3
"""Thor C3a: the ShengUfs root-name flag from the board's defconfig to the NativeUfs.cpp compile command, through the tree's
own code: cmd_defconfig writes <work>/.config from the board's config_fragments + defconfig; kernel.xnu_env turns CONFIG_XNU_*
into XNU_* (the environment build_archives passes to every archive script, kernel.py:192,219); build-sheng-source-storage.py's
ufs_root_flags turns XNU_SHENG_UFS_ROOT_PARTITION into the -D. Also the S9U board, which must get no flag.

  python3 flag-path-check.py UNIXNU_DIR SOC_DIR OUT_DIR BOARD_DIR...
"""
import importlib.util
import sys
from pathlib import Path

unixnu, soc, out, boards = Path(sys.argv[1]).resolve(), sys.argv[2], Path(sys.argv[3]).resolve(), sys.argv[4:]
sys.path.insert(0, str(unixnu / 'scripts'))
from unixnu.cli import cmd_defconfig, parser  # noqa: E402
from unixnu.config import Context  # noqa: E402
from unixnu.kernel import xnu_env  # noqa: E402

spec = importlib.util.spec_from_file_location('storage', unixnu / 'scripts/build-sheng-source-storage.py')
storage = importlib.util.module_from_spec(spec)
spec.loader.exec_module(storage)
for board in boards:
    common = ['-D', board, '--os', 'macos-27', '--out', str(out), '--local-module', f'soc:sm8550={soc}']
    ctx = Context(parser().parse_args(['defconfig', *common]))
    name = ctx.config_name
    ctx = Context(parser().parse_args(['defconfig', *common, name]))
    cmd_defconfig(ctx)
    env = xnu_env(ctx)
    flags = storage.ufs_root_flags(env) + storage.ufs_no_pmic_flags(env)
    print(f'{ctx.name}: defconfig {name}, .config {ctx.config_path}')
    print(f'  XNU_SHENG_UFS_ROOT_PARTITION={env.get("XNU_SHENG_UFS_ROOT_PARTITION")!r} '
          f'XNU_SHENG_UFS_NO_PMIC={env.get("XNU_SHENG_UFS_NO_PMIC")!r} -> NativeUfs.cpp extra flags {flags}')
for bad in ('2', 'yes'):
    try:
        storage.ufs_no_pmic_flags({'XNU_SHENG_UFS_NO_PMIC': bad})
        print(f'  NO_PMIC value {bad!r}: ACCEPTED (wrong)')
    except SystemExit as error:
        print(f'  NO_PMIC value {bad!r}: refused: {error}')
for bad in ('MACOS"; rm', '', 'X' * 36):
    try:
        storage.ufs_root_flags({'XNU_SHENG_UFS_ROOT_PARTITION': bad})
        print(f'  value {bad!r}: ACCEPTED (wrong)')
    except SystemExit as error:
        print(f'  value {bad!r}: refused: {error}')
