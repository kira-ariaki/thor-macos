#!/usr/bin/env python3
"""Read an ath12k board-2.bin and pick the board data the way the Linux driver does (drivers/net/wireless/ath/ath12k/core.c).

  thor-board2.py show FILE                      every entry: kind, names, offset, length, sha16
  thor-board2.py pick FILE [--board-bin FILE]   the lookup in the driver's order for the AYN Thor (or --sub, --chip, --board, --variant)
  thor-board2.py extract FILE OUT               the picked entry's bytes to OUT, read back and compared with the source range
  thor-board2.py check DIR [MANIFEST]           DIR's files against firmware/wcn7850/manifest.json, and board-2.bin must hold the Thor entry

Order (ath12k_core_fetch_bdf): the full name in board-2.bin, the fallback name (no variant) in board-2.bin, then the file board.bin.
A name matches on equal length and bytes; the first data element after a match inside one board element is taken."""
import argparse, hashlib, json, struct, sys
from pathlib import Path

MAGIC = b'QCA-ATH12K-BOARD\0'
BOARD, REGDB = 0, 1      # enum ath12k_bd_ie_type; inside either one: name 0, data 1
KIND = {BOARD: 'board', REGDB: 'regdb'}


class Bad(Exception):
    pass


def align4(n): return (n + 3) & ~3


def sha(b): return hashlib.sha256(b).hexdigest()


def elements(data, at, end, strict):
    """(id, offset, length) of each element in data[at:end], as the driver walks them."""
    while end - at > 8:
        ident, length = struct.unpack_from('<II', data, at); at += 8
        if end - at < align4(length) if strict else end - at < length:
            raise Bad(f'element of {length} bytes at {at}, {end - at} left')
        yield ident, at, length
        at += align4(length)


def parse(data):
    """[(kind, [names], data offset, data length)] of every data element."""
    if len(data) < len(MAGIC) or data[:len(MAGIC)] != MAGIC: raise Bad('magic')
    out = []
    for kind, at, length in elements(data, align4(len(MAGIC)), len(data), False):
        names = []
        if kind not in KIND: continue
        for ident, a, n in elements(data, at, at + length, True):
            if ident == 0: names.append(data[a:a + n].decode('ascii', 'replace'))
            elif ident == 1: out.append((KIND[kind], list(names), a, n))
    return out


def board_name(sub, chip, board, variant=''):
    vendor, device = sub
    return (f'bus=pci,vendor=17cb,device=1107,subsystem-vendor={vendor:04x},subsystem-device={device:04x},'
            f'qmi-chip-id={chip},qmi-board-id={board}' + (f',variant={variant}' if variant else ''))


def pick(data, kind, names):
    """(step, name, offset, length) of the first name found, or None. A matched entry without bytes counts as absent, as in the driver."""
    entries = parse(data)
    for step, name in enumerate(names, 1):
        for k, have, at, length in entries:
            if k == kind and name in have:
                if length: return step, name, at, length
                break
    return None


def names_for(a):
    s = tuple(int(x, 16) for x in a.sub.split(':'))
    full, plain = board_name(s, a.chip, a.board, a.variant), board_name(s, a.chip, a.board)
    return [full, plain], [full, 'bus=pci']


def report(data, a):
    bdf, reg = names_for(a)
    got = pick(data, 'board', bdf); r = pick(data, 'regdb', reg)
    if got: print(f'board data: lookup {got[0]} (board-2.bin) {got[1]}\n  offset {got[2]} length {got[3]} sha256 {sha(data[got[2]:got[2] + got[3]])}')
    else: print(f'board data: no entry in board-2.bin for {bdf[0]}; the driver goes on to board.bin')
    if r: print(f'regdb: lookup {r[0]} (board-2.bin) {r[1]} offset {r[2]} length {r[3]} sha256 {sha(data[r[2]:r[2] + r[3]])}')
    else: print('regdb: no entry in board-2.bin; the driver goes on to regdb.bin')
    return got


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=('show', 'pick', 'extract', 'check')); p.add_argument('path', type=Path); p.add_argument('out', type=Path, nargs='?')
    p.add_argument('--sub', default='17cb:1107'); p.add_argument('--chip', type=int, default=2); p.add_argument('--board', type=int, default=255)
    p.add_argument('--variant', default=''); p.add_argument('--board-bin', type=Path)
    a = p.parse_args()
    if a.mode == 'check':
        manifest = json.loads((a.out or Path(__file__).resolve().parents[1] / 'firmware/wcn7850/manifest.json').read_text())
        for name, want in manifest['files'].items():
            b = (a.path / name).read_bytes()
            if len(b) != want['bytes'] or sha(b) != want['sha256']: raise Bad(f'{name} differs from the manifest')
            print(f'{name} {len(b)} {sha(b)[:16]} ok')
        data = (a.path / 'board-2.bin').read_bytes(); got = report(data, a)
        want = manifest['board_entry']
        if not got or (got[1], got[3], sha(data[got[2]:got[2] + got[3]])) != (want['name'], want['bytes'], want['sha256']):
            raise Bad('the picked entry is not the manifest\'s board_entry')
        print('THOR_WIFI_FW_OK'); return 0
    data = a.path.read_bytes()
    if a.mode == 'show':
        for kind, names, at, length in parse(data): print(f'{kind} offset {at} length {length} sha16 {sha(data[at:at + length])[:16]} {names}')
        return 0
    got = report(data, a)
    if a.mode == 'pick':
        if not got and a.board_bin: b = a.board_bin.read_bytes(); print(f'board data: lookup 3 (board.bin) length {len(b)} sha256 {sha(b)}')
        return 0 if got or a.board_bin else 1
    if not got or not a.out: raise Bad('nothing to extract' if not got else 'OUT missing')
    a.out.write_bytes(data[got[2]:got[2] + got[3]])
    if a.out.read_bytes() != data[got[2]:got[2] + got[3]]: raise Bad('read back differs')
    print(f'EXTRACT_OK {a.out} {got[3]} bytes == board-2.bin[{got[2]}:{got[2] + got[3]}]'); return 0


if __name__ == '__main__':
    try: sys.exit(main())
    except (Bad, OSError, KeyError) as e: sys.exit(f'THOR_BOARD2_BAD: {e}')
