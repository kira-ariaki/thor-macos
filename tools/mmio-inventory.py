#!/usr/bin/env python3
"""Thor C3b: inventory of every MMIO map, SMC and raw register store in package/ (and ShengUfs), with the enclosing function, so each
can be traced to an entry point and its gate. Prints file:line  function  kind  text.

  python3 mmio-inventory.py PACKAGE_DIR [MORE_DIRS...]
"""
import re
import sys
from pathlib import Path

KINDS = [
    ('map', re.compile(r'IODeviceMemory::withRange|ml_io_map\w*\s*\(|mapPhys\s*\(|mapWindow\s*\(|withPhysicalAddress\s*\(|\bmap\s*\(\s*(?:Spmi|k|0x)')),
    ('smc', re.compile(r'"smc #0"|"hvc #0"')),
]
FUNC = re.compile(r'^(?:static\s+|extern\s+"C"\s+|inline\s+|template\s*<[^>]*>\s*)*[\w:<>\*&\s]+?\b([A-Za-z_]\w*)\s*\([^;]*\)\s*(?:const\s*)?(?:override\s*)?\{?\s*$')
skip = {'if', 'for', 'while', 'switch', 'return', 'sizeof', 'else'}
for directory in sys.argv[1:]:
    for path in sorted(Path(directory).glob('*.c*')) + sorted(Path(directory).glob('*.h')):
        if path.suffix not in ('.c', '.cpp', '.h'):
            continue
        current = '?'
        depth = 0
        for number, line in enumerate(path.read_text(errors='replace').splitlines(), 1):
            stripped = line.strip()
            if depth == 0:
                m = FUNC.match(line)
                if m and m.group(1) not in skip and not stripped.startswith('//'):
                    current = m.group(1)
            code = line.split('//')[0]
            for kind, pattern in KINDS:
                if pattern.search(code) and not re.match(r'\s*(static\s+)?(volatile\s+)?\w[\w\s\*]*\bmapWindow\s*\(\s*Window', code):
                    print(f'{path.name}:{number}\t{current}\t{kind}\t{stripped[:150]}')
            depth += code.count('{') - code.count('}')
            if depth < 0:
                depth = 0
