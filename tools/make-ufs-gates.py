#!/usr/bin/env python3
"""Thor C3b: line-preserving board macros for the S9U ShengUfs (57f031c + thor-drv-ShengUfs.diff).

Every inserted preprocessor block is followed by `#line N` (N = the original number of the next line), so with the macros
at their defaults the preprocessor maps every token to the same source line as before: same code, same DWARF line table.
Each edit asserts its anchor occurs exactly once.

  python3 make-ufs-gates.py SHENGUFS_DIR
"""
import sys
from pathlib import Path

root = Path(sys.argv[1])


PENDING = {}


def edit(name, pairs):
    """Stage the edits in memory; nothing is written until every file's anchors have matched (commit())."""
    text = PENDING.get(name, (root / name).read_text())
    for old, new in pairs:
        count = text.count(old)
        if count != 1:
            raise SystemExit(f'{name}: anchor occurs {count} times: {old[:90]!r}')
        text = text.replace(old, new)
    PENDING[name] = text


def commit():
    for name, text in PENDING.items():
        (root / name).write_text(text)


def line_of(name, anchor):
    text = (root / name).read_text()
    if text.count(anchor) != 1:
        raise SystemExit(f'{name}: line anchor occurs {text.count(anchor)} times: {anchor[:90]!r}')
    return text[:text.index(anchor)].count('\n') + 1


# ---- RootLayout.h: SHENG_UFS_ROOT_PARTITION -------------------------------------------------------------------------------
n_comment = line_of('RootLayout.h', '// Find the partition named "userdata" in LUN 0')
n_wanted = line_of('RootLayout.h', '  static const char wanted[] = "userdata";')
edit('RootLayout.h', [
    ('// Find the partition named "userdata" in LUN 0',
     '// The GPT name of the root partition on LUN 0 (board macro; AYN Thor: -DSHENG_UFS_ROOT_PARTITION="MACOS", sda22, because its\n'
     '// LUN 0 also has Android\'s "userdata" and a duplicate is fatal). Exact, case-sensitive, terminator included.\n'
     '#ifndef SHENG_UFS_ROOT_PARTITION\n'
     '#define SHENG_UFS_ROOT_PARTITION "userdata"\n'
     '#else\n'
     '#define SHENG_UFS_ROOT_PARTITION_BOARD 1\n'
     '#endif\n'
     f'#line {n_comment}\n'
     '// Find the partition named SHENG_UFS_ROOT_PARTITION (default "userdata") in LUN 0'),
    ('  static const char wanted[] = "userdata";\n',
     '  static const char wanted[] = SHENG_UFS_ROOT_PARTITION;\n'
     '#ifdef SHENG_UFS_ROOT_PARTITION_BOARD\n'
     '  static_assert (sizeof (wanted) >= 2 && sizeof (wanted) <= 36, "SHENG_UFS_ROOT_PARTITION must be 1 to 35 characters");\n'
     '#endif\n'
     f'#line {n_wanted + 1}\n'),
])

# ---- NativeUfs.cpp: SHENG_UFS_NO_PMIC ---------------------------------------------------------------------------------------
N = 'NativeUfs.cpp'
n_map_comment = line_of(N, '// Read-only inspection (native-ufs-probe=2): reports what firmware left behind.')
n_map_body = line_of(N, '  IODeviceMemory *memory = IODeviceMemory::withRange (phys, length);')
n_chn = line_of(N, 'static uintptr_t gSdamChn;\n')
n_open_body = line_of(N, '  if (gSdamChn) return true;\n')
n_open_close = line_of(N, '    gSdamChn = mapPhys (0x0C500000ULL') + 4   # the closing brace of sdamOpen
n_put_body = line_of(N, '  write32 (gSdamChn, 0x10, value & 0xff);') - 1
n_put_close = n_put_body + 6

edit(N, [
    # The macro, its static check, and the board's allowed windows, before mapPhys.
    ('// Read-only inspection (native-ufs-probe=2): reports what firmware left behind.\n',
     '// SHENG_UFS_NO_PMIC (board macro, default 0; AYN Thor 1): no SPMI arbiter / PMIC SDAM access at all. Choke points: sdamOpen\n'
     '// fails before mapping anything, sdamPut8 stores nothing, and mapPhys maps only the UFS host and the apps SMMU (every other\n'
     '// physical window, the GCC UFS branch reads included, fails closed). tests/check_no_pmic.py checks the preprocessed source and\n'
     '// a host build of these functions.\n'
     '#ifndef SHENG_UFS_NO_PMIC\n'
     '#define SHENG_UFS_NO_PMIC 0\n'
     '#endif\n'
     '#if SHENG_UFS_NO_PMIC != 0 && SHENG_UFS_NO_PMIC != 1\n'
     '#error "SHENG_UFS_NO_PMIC must be 0 or 1"\n'
     '#endif\n'
     f'#line {n_map_comment}\n'
     '// Read-only inspection (native-ufs-probe=2): reports what firmware left behind.\n'),
    ('  IODeviceMemory *memory = IODeviceMemory::withRange (phys, length);\n',
     '#if SHENG_UFS_NO_PMIC\n'
     '  const bool hostWindow = phys >= UFS_HC_BASE && length <= UFS_HC_SIZE && phys + length <= UFS_HC_BASE + UFS_HC_SIZE;\n'

     '  const bool smmuWindow = phys >= 0x15000000ULL && length <= 0xd0000 && phys + length <= 0x150d0000ULL;\n'
     '  if (!hostWindow && !smmuWindow) {\n'
     '    return 0;\n'
     '  }\n'
     '#endif\n'
     f'#line {n_map_body}\n'
     '  IODeviceMemory *memory = IODeviceMemory::withRange (phys, length);\n'),
    ('static uintptr_t gSdamChn;\nstatic OSSharedPtr<IOMemoryMap> gSdamMap;\n',
     'static uintptr_t gSdamChn;\n'
     '#if !SHENG_UFS_NO_PMIC\n'
     f'#line {n_chn + 1}\n'
     'static OSSharedPtr<IOMemoryMap> gSdamMap;\n'
     '#endif\n'
     f'#line {n_chn + 2}\n'),
    ('  if (gSdamChn) return true;\n',
     '#if SHENG_UFS_NO_PMIC\n'
     '  return false;   // Thor: no SPMI map, no SDAM record\n'
     '#else\n'
     f'#line {n_open_body}\n'
     '  if (gSdamChn) return true;\n'),
    ('    return gSdamChn != 0;\n  }\n  return false;\n}\n',
     '    return gSdamChn != 0;\n  }\n  return false;\n'
     '#endif\n'
     f'#line {n_open_close}\n'
     '}\n'),
    ('{\n  __asm__ volatile ("dsb sy" ::: "memory");\n  write32 (gSdamChn, 0x10, value & 0xff);\n',
     '{\n'
     '#if SHENG_UFS_NO_PMIC\n'
     '  (void) off; (void) value;   // Thor: stores nothing\n'
     '#else\n'
     f'#line {n_put_body}\n'
     '  __asm__ volatile ("dsb sy" ::: "memory");\n  write32 (gSdamChn, 0x10, value & 0xff);\n'),
    ('  for (unsigned n = 0; n < 20000; ++n) if (read32 (gSdamChn, 0x8) & 1) break;\n}\n',
     '  for (unsigned n = 0; n < 20000; ++n) if (read32 (gSdamChn, 0x8) & 1) break;\n'
     '#endif\n'
     f'#line {n_put_close}\n'
     '}\n'),
])
commit()
print(f'gates: RootLayout.h comment {n_comment}; NativeUfs.cpp mapPhys {n_map_comment}/{n_map_body}, gSdamChn {n_chn}, '
      f'sdamOpen {n_open_body}..{n_open_close}, sdamPut8 {n_put_body}..{n_put_close}')
