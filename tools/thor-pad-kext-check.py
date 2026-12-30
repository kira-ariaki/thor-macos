#!/usr/bin/env python3
"""thor-pad=4 reaches games only when AppleGameControllerPersonality is in the kernel with its personalities.
  --board board.toml   the macOS override adds the kext as a prelink root (run by build-gop-legacy-display-27.py)
  kernel.macho         the finished collection: kext with code, the personality that takes our pad, the one that sets GameControllerSupport,
                       and no new driver on the interface of the bottom touch screen, the keys or the thor-pad=3 pad
Read only. Exit 0 or a message."""
import plistlib, re, sys, tomllib
from pathlib import Path
KEXT = 'com.apple.driver.AppleGameControllerPersonality'
HEADER = Path(__file__).resolve().parents[1] / 'package/ThorPad.h'


def need(ok, why):
    if not ok: raise SystemExit('thor-pad kext: ' + why)


def board(data):
    args = data['os_overrides']['macos-27.3-26C5035r']['kernel'].get('prelink', {}).get('extra_args', [])
    need(any(a == '--root' and b == KEXT for a, b in zip(args, args[1:])), f'board.toml does not prelink {KEXT}')


def ids(text):
    return tuple(int(re.search(rf'#define THOR_PAD_XBOX_{n} (0x[0-9a-f]+)u', text)[1], 16) for n in ('VID', 'PID'))


def takes(p, dev):
    """Personality p against an IOHIDInterface with vendor, product, usage pairs (the keys these personalities use)."""
    if p.get('IOProviderClass') != 'IOHIDInterface' or 'IOParentMatch' in p: return False   # the parent key needs IOGameControllerFamily
    pairs = p.get('DeviceUsagePairs')
    return (p.get('VendorID', dev[0]) == dev[0] and p.get('ProductID', dev[1]) == dev[1] and dev[1] in p.get('ProductIDArray', [dev[1]]) and
            (not pairs or any((q['DeviceUsagePage'], q['DeviceUsage']) in dev[2] for q in pairs)))


def collection(entries, pad):
    e = {k['CFBundleIdentifier']: k for k in entries}
    need(KEXT in e, f'{KEXT} is not in the collection')
    need('com.apple.iokit.IOHIDFamily' in e, 'IOHIDFamily is not in the collection')
    k = e[KEXT]
    need(k.get('_PrelinkExecutableSize', 0) and k.get('_PrelinkKmodInfo', 0), 'the kext has no code')
    ps = k.get('IOKitPersonalities') or {}
    hit = [p for p in ps.values() if takes(p, (*pad, {(1, 5), (1, 1)}))]
    need(len(hit) == 1, f'{len(hit)} personalities take {pad[0]:04x}:{pad[1]:04x}')
    need((hit[0].get('IOClass'), hit[0].get('GameControllerCategory')) == ('AppleGCHIDUserEventDriver', 'xbox') and hit[0].get('IOProbeScore', 0) > 1,
         'the personality of the pad is not the Xbox one, or does not outrank AppleUserHIDEventDriver (score 1)')
    need(any(p.get('IOProviderClass') == 'AppleGCHIDUserEventDriver' and p.get('IOProviderMergeProperties', {}).get('GameControllerSupport') is True and
             p['IOProviderMergeProperties'].get('HIDServiceSupport') is True for p in ps.values()), 'nothing sets GameControllerSupport')
    for name, dev in (('touch screen', (0x2020, 0x3002, {(13, 4)})), ('thor-pad=3', (0x2020, 0x3001, {(1, 5)})), ('keys', (0, 0, {(1, 6), (12, 1)}))):
        need(not [n for n, p in ps.items() if takes(p, dev)], f'the kext also takes the {name}')


def entries(path):
    raw = Path(path).read_bytes()
    at = raw.find(b'<key>_PrelinkInfoDictionary</key>')
    need(at > 0, 'no prelink dictionary')
    begin, end = raw.rfind(b'<?xml', 0, at), raw.find(b'</plist>', at) + 8
    return plistlib.loads(raw[begin:end])['_PrelinkInfoDictionary']


def main(argv):
    if len(argv) == 2 and argv[0] == '--board': board(tomllib.loads(Path(argv[1]).read_text()))
    elif len(argv) == 1: collection(entries(argv[0]), ids(HEADER.read_text()))
    else: raise SystemExit(__doc__)
    print('thor-pad kext: PASS')


if __name__ == '__main__': main(sys.argv[1:])
