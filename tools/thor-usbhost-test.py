#!/usr/bin/env python3
"""Host test of kern.thor_usbhost (package/UsbProbe.cpp, QcomDwc3 patch 0002), then deliberate breaks that must fail.
  thor-usbhost-test.py QCOMDWC3_DIR [--no-breaks]"""
import subprocess as sp, sys, tempfile
from pathlib import Path
B = Path(__file__).resolve().parents[1]; P = B / 'package'
SRC = {'d': (Path(sys.argv[1]) / 'QcomDwc3.cpp').read_text(), 'u': (P / 'UsbProbe.cpp').read_text(), 'h': (P / 'S9uUsbHost.h').read_text()}
def cut(s, a, b):
    assert s.count(a) == 1, (s.count(a), a)
    i = s.index(a); return s[i:s.index(b, i)]
def run(src):
    with tempfile.TemporaryDirectory() as t:
        t = Path(t)
        d = cut(src['d'], 'bool powerRails() {', 'bool gdsc(') + cut(src['d'], 'bool bringUpThor(bool full) {', '}  // namespace')
        (t / 'driver.inc').write_text(d)
        w = cut(src['u'], 'volatile uint32_t native_thor_usbh[5];', '}\nnamespace {') + cut(src['u'], 'unsigned thorUsbLevel', '}  // namespace') + \
            cut(src['u'], 'extern "C" int thor_usbhost_get', 'extern "C" void sheng_usb_probe')
        (t / 'worker.inc').write_text(w); (t / 'S9uUsbHost.h').write_text(src['h'])
        sp.run(['gcc', '-c', P / 'QcomRpmh.c', '-I', P, '-o', t / 'r.o'], check=True)
        c = sp.run(['g++', '-std=c++20', '-O1', '-g', '-fsanitize=address,undefined', '-Wall', '-Wno-address', '-Wno-unused-function', '-Wno-unused-variable', '-I', t, '-I', P,
                    P / 'tests/thor_usbhost_host.cpp', t / 'r.o', '-o', t / 't'], capture_output=True, text=True)
        if c.returncode: return None, c.stderr[-3000:]
        r = sp.run([t / 't'], capture_output=True, text=True, timeout=120); return r.returncode, r.stdout + r.stderr[-1500:]
rc, out = run(SRC); print(out, end='')
if rc != 0: sys.exit(1)
if '--no-breaks' in sys.argv: sys.exit(0)
M = [('d', 'level 1 goes on', 'if (!full) {stage(0); return true;}', ''),
     ('d', 'votes before the SMMU look', 'if (!s9uSmmuLook()) {stage(-5); return false;}\n    if (!full)', 'if (!full)'),
     ('d', 'L3F voted too', 'if (gThorHost && !gThorDp && i == 4) break;', ''),
     ('d', 'L5B above its value', '{"ldob5", 3104}', '{"ldob5", 3304}'),
     ('d', 'TCS owner not looked at', ' || rd(base + layout.cmd_enable)) return fail(3);', ') return fail(3);'),
     ('d', 'no answer accepted', '!steady(base + 0x40, 0x10100u) ? 9 : 0', '0'),
     ('d', 'clock failure ignored', 'if (!clocksAndResets()) {stage(-4); return false;}\n    stage(5);\n    if (!s9uSmmuIdentity()) {stage(-5); return false;}\n    stage(7);', 'clocksAndResets(); s9uSmmuIdentity();'),
     ('u', 'level 2 loads the classes', 'level >= 3 && reached < 3', 'level >= 2 && reached < 3'),
     ('u', 'host without power', 's9u_host_step(&h, level >= 3, known, online, online, device)', 's9u_host_step(&h, level >= 3, 1, 1, 1, device)'),
     ('u', 'port not needed', 'if (level == 3 && (!&native_thor_batt || !native_thor_batt[TBAT_COMPLETE])) return 45;', ''),
     ('u', 'two USB users', '(PE_parse_boot_argn("usb", &v, sizeof v) && v) || ', ''),
     ('u', 'goes on after a failure', 'if (r) {native_thor_usbh[0] = (uint32_t)r; break;}', 'if (r) r = 0;'),
     ('h', 'never gives up', 'h->state = S9uHostGaveUp;', ';')]
bad = 0
for f, name, a, b in M:
    s = dict(SRC); assert s[f].count(a) == 1, (name, s[f].count(a)); s[f] = s[f].replace(a, b)
    r, o = run(s); ok = r not in (0, None); bad += not ok
    print('CAUGHT  ' if ok else 'SURVIVED' if r == 0 else 'NOT BUILT', name)
print(f'{len(M) - bad} of {len(M)} breaks caught'); sys.exit(bad != 0)
