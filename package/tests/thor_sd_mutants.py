#!/usr/bin/env python3
"""Break package/ThorSd.h on purpose; package/ThorSdTests.cpp must fail each time. Usage: thor_sd_mutants.py [c++]"""
import subprocess, sys, tempfile
from pathlib import Path
P = Path(__file__).resolve().parents[1]
CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
M = [
 ('write command allowed', "        case 0x113a: return mode == 0x12u;", "        case 0x113a: case 0x183a: return mode == 0x12u;"),
 ('erase allowed', "        case 0x101a: return arg == 512u;", "        case 0x101a: return arg == 512u; case 0x261b: return 1;"),
 ('transfer mode unchecked', "if (data ? !(mode & 0x10u) : mode != 0) return 0;", ""),
 ('data port writable', "        case SDR_ARG: case SDR_INT: return 1;", "        case SDR_ARG: case SDR_INT: case SDR_DATA: return 1;"),
 ('1.8 V requested', "return arg == 0x40ff8000u; ", "return (arg | 1u << 24) == 0x41ff8000u; "),
 ('level 1 stores', "if (level < 2 || level > 3) return 0;", "if (level > 3) return 0;"),
 ('Odin clock offsets', "SDG_AHB = 0x10, SDG_CMD = 0x18, SDG_CFG = 0x1c, SDG_M = 0x20, SDG_N = 0x24, SDG_D = 0x28",
  "SDG_AHB = 0x14, SDG_CMD = 0x1c, SDG_CFG = 0x20, SDG_M = 0x24, SDG_N = 0x28, SDG_D = 0x2c"),
 ('50 MHz', "{37500u, 15u | 6u << 8}", "{50000u, 11u | 6u << 8}"),
 ('rail 3.3 V', "value == 2960u", "(value == 2960u || value == 3300u)"),
 ('any rail', "if (base != l8 && base != l9) return 0;", ""),
 ('TCS 3', "base = l->tcs_stride * 2u;", "base = l->tcs_stride * 3u;"),
 ('pads: other bits lost', "v == ((ctx & ~THOR_SD_PIN_MASK) | THOR_SD_PIN_VALUE)", "v == THOR_SD_PIN_VALUE"),
 ('no stop after an error', "            command(0x0cdb, 0, 0, 100); ", "            "),
 ('no retry', "attempt < 3", "attempt < 1"),
 ('read past the end', "count > blocks - lba) return false;", "false) return false;"),
 ('byte address on SDHC', "high ? lba : lba * 512u", "lba * 512u"),
 ('CSD v2 size', "(r1 >> 8 & 0x3fffffu) + 1u) * 1024u", "(r1 >> 8 & 0x3fffffu) + 1u) * 512u"),
 ('CSD v1 size', "+ 2u + (r2 >> 8 & 15u)", "+ 1u + (r2 >> 8 & 15u)"),
 ('high speed not compared', "same = before[i] == now[i];", "same = true;"),
 ('high speed not confirmed', "            (s[16] & 15u) == 1u) {", "            true) {"),
 ('power change not acknowledged', "        power(20);\n", ""),
 ('pads stay at 1.8 V', "3u << 8 | 1u << 16 | 1u << 18", "3u << 8 | 1u << 18"),
]
src, bad = (P / 'ThorSd.h').read_text(), 0
with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    for f in ('QcomRpmh.h', 'QcomRpmh.c', 'ThorSdTests.cpp'): (d / f).write_bytes((P / f).read_bytes())
    subprocess.run([CXX.replace('++', 'c') if CXX == 'g++' else 'cc', '-c', d / 'QcomRpmh.c', '-o', d / 'r.o'], check=True)
    def caught(text):
        (d / 'ThorSd.h').write_text(text)
        c = subprocess.run([CXX, '-std=c++17', '-O1', '-w', d / 'ThorSdTests.cpp', d / 'r.o', '-o', d / 't'], capture_output=True, text=True)
        if c.returncode: raise SystemExit('does not compile:\n' + c.stderr[:1500])
        try: return subprocess.run([d / 't'], capture_output=True, timeout=60).returncode != 0
        except subprocess.TimeoutExpired: return True
    if caught(src): raise SystemExit('BASELINE FAILS')
    for name, a, b in M:
        if src.count(a) != 1: raise SystemExit(f'{name}: pattern found {src.count(a)} times')
        ok = caught(src.replace(a, b)); bad += not ok
        print('caught ' if ok else 'MISSED ', name)
print(f'{len(M) - bad}/{len(M)} caught'); sys.exit(bad != 0)
