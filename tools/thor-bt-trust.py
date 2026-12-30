#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Launch constraint category of the addon's bluetoothd and BlueTool in the Thor's trust cache. Run while packing, after the last addon change.
  bt-trust.py set   ADDON TRUSTCACHE KERNEL UNIXNU_TOML OUT
  bt-trust.py check ADDON TRUSTCACHE KERNEL UNIXNU_TOML
AMFI lets launchd start a system service only when the program satisfies a constraint category. trust-append-module.py writes category 0 (none);
AMFI then applies category 6, which wants the file on the system volume, and kills the daemon (T186F). Category 5 wants validation category 1
(platform code by trust cache) and launchd as the parent, on any volume. The category belongs to one CDHash, so no other program gets it, and
AMFI and the code signature checks run unchanged.
With tbt level 3 in the default entry's boot line both programs get category 5; with any other line they must have 0. The CDHashes are computed
from the addon, so a rebuilt daemon is followed; one that is missing in our trust module is refused. KERNEL is the packed kernel.macho: its AMFI
must hold the rules this was read from."""
import hashlib, struct, sys, tomllib, zlib
from pathlib import Path
NAMES = ('bt-sbin/bluetoothd', 'bt-sbin/BlueTool')
CATEGORY = 5
AMFI = 'com.apple.driver.AppleMobileFileIntegrity'
# 26C5035r. Self: validation-category == 1. Parent: is-init-proc, or com.apple.mbfloagent on the system volume.
RULES = {
    '__ZL25kConstraintCategory5_Self': '701f020101b01a30180c1376616c69646174696f6e2d63617465676f7279020101',
    '__ZL27kConstraintCategory5_Parent':
        '70818a020101b081843081810c03246f72b07a30650c0424616e64b05d30150c106f6e2d73797374656d2d766f6c756d650101ff302a0c127369676e696e672d6964656e'
        '7469666965720c14636f6d2e6170706c652e6d62666c6f6167656e7430180c1376616c69646174696f6e2d63617465676f727902010130110c0c69732d696e69742d7072'
        '6f630101ff',
    # accepts categories 1 3 4 5 7 12 15 19 (mask 0x890ba)
    '__ZN29LaunchTypeSystemServicePolicy33constraintCategorySatisfiesPolicyE20ConstraintCategory_t':
        '5f2403d53f500071e8279f1a491792520901a0722925c11a0001090ac0035fd6',
    # bti c; ldrb w0, [x0, #0x16]; ret: byte 22 of a version-2 entry
    '_module2EntryConstraintCategory': '5f2403d500584039c0035fd6'}


class Refuse(Exception):
    pass


def addon_entries(a):
    if a[:8] != b'NGPUADD2' or struct.unpack_from('<Q', a, 16)[0] != len(a): raise Refuse('addon header')
    at = 24
    for _ in range(struct.unpack_from('<I', a, 8)[0]):
        plen, _mode, size, packed = struct.unpack_from('<IIQQ', a, at); at += 24
        name = a[at:at + plen - 1].decode(); at += (plen + 7) & ~7
        if name in NAMES:
            body = zlib.decompress(a[at:at + packed])
            if len(body) != size: raise Refuse('addon entry size')
            yield name, body
        at += (packed + 7) & ~7
    if at != len(a): raise Refuse('addon trailing bytes')


def cdhash(name, m):
    """CDHash of a thin, signed Mach-O with one SHA-256 code directory, after comparing every page with it."""
    if m[:4] != b'\xcf\xfa\xed\xfe': raise Refuse(f'{name}: not a thin 64-bit Mach-O')
    at, sig = 32, None
    for _ in range(struct.unpack_from('<I', m, 16)[0]):
        cmd, size = struct.unpack_from('<II', m, at)
        if cmd == 0x1d: sig = struct.unpack_from('<I', m, at + 8)[0]
        at += size
    if sig is None: raise Refuse(f'{name}: no signature')
    if struct.unpack_from('>I', m, sig)[0] != 0xfade0cc0: raise Refuse(f'{name}: no signature blob')
    dirs = []
    for i in range(struct.unpack_from('>I', m, sig + 8)[0]):
        slot, off = struct.unpack_from('>II', m, sig + 12 + 8 * i)
        if struct.unpack_from('>I', m, sig + off)[0] == 0xfade0c02: dirs.append(sig + off)
        # An embedded launch constraint would be applied on top of the category; ours have none.
        if slot in (8, 9, 10, 11): raise Refuse(f'{name}: embedded launch constraint in slot {slot}')
    if len(dirs) != 1: raise Refuse(f'{name}: {len(dirs)} code directories')
    c = dirs[0]; length, = struct.unpack_from('>I', m, c + 4); hashes, = struct.unpack_from('>I', m, c + 16)
    slots, limit = struct.unpack_from('>II', m, c + 28); hsize, htype, _, shift = m[c + 36:c + 40]
    if (hsize, htype) != (32, 2) or limit != sig or slots != (limit + (1 << shift) - 1) >> shift: raise Refuse(f'{name}: code directory form')
    for i in range(slots):
        page = m[i << shift:min((i + 1) << shift, limit)]
        if hashlib.sha256(page).digest() != m[c + hashes + 32 * i:c + hashes + 32 * i + 32]: raise Refuse(f'{name}: page {i} is not the signed one')
    return hashlib.sha256(m[c:c + length]).digest()[:20]


def rules(k):
    """The rules above, by symbol, from AMFI in the kernel's fileset."""
    at, found = 32, None
    for _ in range(struct.unpack_from('<I', k, 16)[0]):
        cmd, size = struct.unpack_from('<II', k, at)
        if cmd == 0x80000035:
            off, name = struct.unpack_from('<QI', k, at + 16)
            if k[at + name:k.index(b'\0', at + name)].decode() == AMFI: found = off
        at += size
    if found is None: raise Refuse('kernel: no AMFI')
    at, segs, tab = found + 32, [], None
    for _ in range(struct.unpack_from('<I', k, found + 16)[0]):
        cmd, size = struct.unpack_from('<II', k, at)
        if cmd == 0x19: segs.append(struct.unpack_from('<QQQ', k, at + 24))
        if cmd == 2: tab = struct.unpack_from('<IIII', k, at + 8)
        at += size
    seen = {}
    for i in range(tab[1] if tab else 0):
        name, kind, _, _, value = struct.unpack_from('<IBBHQ', k, tab[0] + 16 * i)
        if value and not kind & 0xe0:
            s = k[tab[2] + name:k.index(b'\0', tab[2] + name)].decode()
            if s in RULES: seen[s] = value
    for s, want in RULES.items():
        want = bytes.fromhex(want)
        off = [f + seen[s] - v for v, n, f in segs if s in seen and v <= seen[s] < v + n]
        if not off or k[off[0]:off[0] + len(want)] != want: raise Refuse(f'kernel: AMFI rule changed or missing: {s}')


def level3(toml):
    """As the kernel overlay reads it: tbt % 10 == 3."""
    t = tomllib.loads(toml); e = [x for x in t['entry'] if x['id'] == t['boot']['default']]
    if len(e) != 1: raise Refuse('boot line: default entry')
    v = [a[4:] for a in e[0]['args'].split() if a.startswith('tbt=')]
    if len(v) > 1 or (v and not v[0].isdigit()): raise Refuse('boot line: tbt')
    if any(a.split('=')[0] == 'no-lc' for a in e[0]['args'].split()): raise Refuse('boot line: no-lc switches the check off for every program')
    return bool(v) and int(v[0]) % 10 == 3


def places(cache, hashes):
    """Offset of each program's entry; each must be once in our module, the last one, and in no module of Apple's."""
    n, = struct.unpack_from('<I', cache); starts = [*struct.unpack_from(f'<{n}I', cache, 4), len(cache)]; out = {}
    if n < 2: raise Refuse('trust cache: no module of ours')
    if len(set(hashes.values())) != len(hashes): raise Refuse('addon: the same program under both names')
    for m, (a, b) in enumerate(zip(starts, starts[1:])):
        version, count = struct.unpack_from('<I16xI', cache, a)
        if version != 2 or b - a != 24 + 24 * count: raise Refuse('trust cache: module form')
        for at in range(a + 24, b, 24):
            for name, h in hashes.items():
                if cache[at:at + 20] == h:
                    if m != n - 1 or name in out: raise Refuse(f'{name}: hash in module {m} of {n}')
                    out[name] = at
    for name in hashes:
        if name not in out: raise Refuse(f'{name}: CDHash is not in our trust module (addon and trust cache of different builds?)')
    return out


def run(mode, addon, cache, kernel, toml):
    """The new trust cache (set) or the same one (check)."""
    want = CATEGORY if level3(toml) else 0
    found = list(addon_entries(addon))
    if sorted(n for n, _ in found) != sorted(NAMES): raise Refuse('addon: not exactly one of each program')
    if want: rules(kernel)
    new = bytearray(cache)
    for name, at in places(cache, {n: cdhash(n, b) for n, b in found}).items():
        if cache[at + 20:at + 22] != b'\2\0' or cache[at + 23]: raise Refuse(f'{name}: entry form')
        if mode == 'check' and cache[at + 22] != want: raise Refuse(f'{name}: category {cache[at + 22]}, boot line wants {want}')
        if cache[at + 22] not in (0, CATEGORY): raise Refuse(f'{name}: category {cache[at + 22]}')
        new[at + 22] = want
    return bytes(new), want


def main():
    if len(sys.argv) != {'set': 7, 'check': 6}.get(sys.argv[1] if len(sys.argv) > 1 else ''): sys.exit(__doc__)
    addon, cache, kernel = (Path(p).read_bytes() for p in sys.argv[2:5])
    new, want = run(sys.argv[1], addon, cache, kernel, Path(sys.argv[5]).read_text())
    if sys.argv[1] == 'set':
        out = Path(sys.argv[6])
        if out.exists(): raise Refuse('the output exists')
        out.write_bytes(new)
    print(f'BT_TRUST_OK {sys.argv[1]} category={want} bytes changed={sum(a != b for a, b in zip(new, cache))}')


if __name__ == '__main__':
    try: main()
    except (Refuse, struct.error, zlib.error, KeyError, IndexError, ValueError, OSError) as e: print('BT_TRUST_BAD', e); sys.exit(1)
