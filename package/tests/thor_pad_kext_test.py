#!/usr/bin/env python3
"""tools/thor-pad-kext-check.py must refuse each broken input. Usage: thor_pad_kext_test.py [kernel.macho]  (a collection that passes)"""
import copy, importlib.util, sys, tomllib
from pathlib import Path
R = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('c', R / 'tools/thor-pad-kext-check.py'); c = importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
pad = c.ids(c.HEADER.read_text()); assert pad == (0x45e, 0x28e)
H = {'CFBundleIdentifier': 'com.apple.iokit.IOHIDFamily'}
X = {'IOClass': 'AppleGCHIDUserEventDriver', 'IOProviderClass': 'IOHIDInterface', 'VendorID': 1118, 'ProductID': 654, 'IOProbeScore': 1000, 'GameControllerCategory': 'xbox'}
G = {'IOProviderClass': 'AppleGCHIDUserEventDriver', 'IOProviderMergeProperties': {'GameControllerSupport': True, 'HIDServiceSupport': True}}
good = [H, {'CFBundleIdentifier': c.KEXT, '_PrelinkExecutableSize': 1, '_PrelinkKmodInfo': 1, 'IOKitPersonalities': {'x': X, 'g': G}}]
if len(sys.argv) > 1: good = c.entries(sys.argv[1])
def refused(f, *a):
    try: f(*a)
    except SystemExit: return True
    return False
c.collection(good, pad)
def broken(edit):
    e = copy.deepcopy(good); k = next(x for x in e if x['CFBundleIdentifier'] == c.KEXT); edit(e, k, k['IOKitPersonalities']); return e
name = next(n for n, p in next(x for x in good if x['CFBundleIdentifier'] == c.KEXT)['IOKitPersonalities'].items() if p.get('ProductID') == 654)
cases = {
 'kext missing': lambda e, k, p: e.remove(k),
 'personalities dropped': lambda e, k, p: k.pop('IOKitPersonalities'),
 'no code': lambda e, k, p: k.update(_PrelinkExecutableSize=0),
 'pad personality missing': lambda e, k, p: p.pop(name),
 'other category': lambda e, k, p: p[name].update(GameControllerCategory='mfi'),
 'score below the dext': lambda e, k, p: p[name].update(IOProbeScore=0),
 'GameControllerSupport missing': lambda e, k, p: [p.pop(n) for n in [n for n, v in p.items() if v.get('IOProviderClass') == 'AppleGCHIDUserEventDriver']],
 'takes every HID interface': lambda e, k, p: p.update(z={'IOProviderClass': 'IOHIDInterface', 'DeviceUsagePairs': [{'DeviceUsagePage': 13, 'DeviceUsage': 4}]}),
}
bad = [n for n, f in cases.items() if not refused(c.collection, broken(f), pad)]
if not refused(c.collection, good, (0x45e, 0x9999)): bad.append('other product id')
b = tomllib.loads((R / 'board.toml').read_text()); c.board(b)
b['os_overrides']['macos-27.3-26C5035r']['kernel']['prelink']['extra_args'] = ['--root']
if not refused(c.board, b): bad.append('board without the root')
print('MISSED: ' + ', '.join(bad) if bad else f'thor_pad_kext_test: {len(cases) + 2} broken inputs refused'); sys.exit(bool(bad))
