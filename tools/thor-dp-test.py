#!/usr/bin/env python3
"""Host test of thor-dp (package/ShengDp.cpp, ThorDp.h): the real source over simulated registers, then deliberate breaks that must fail."""
import subprocess as sp, sys, tempfile
from pathlib import Path
P = Path(__file__).resolve().parents[1] / 'package'
SRC = {'d': (P / 'ShengDp.cpp').read_text(), 'h': (P / 'ThorDp.h').read_text()}
RUNS = [(0, 0), (1, 0), (2, 0), (2, 3), (2, 4), (2, 5), (3, 0), (3, 1), (3, 6), (4, 0), (4, 1), (4, 2)]
def run(src):
    with tempfile.TemporaryDirectory() as t:
        t = Path(t); d = src['d']
        for a, b in (('return *reinterpret_cast<volatile uint32_t *>(base + off);', 'return simRd(base + off);'),
                     ('*reinterpret_cast<volatile uint32_t *>(base + off) = v;\n    __asm__ volatile("dsb sy" ::: "memory");', 'simWr(base + off, v);'),):
            assert d.count(a) == 1, a
            d = d.replace(a, b)
        (t / 'dp.inc').write_text(d.replace('__asm__ volatile("dsb sy" ::: "memory");', '')); (t / 'ThorDp.h').write_text(src['h'])
        for n in ('IOKit/IODeviceMemory.h', 'IOKit/IOLib.h', 'IOKit/IOLocks.h', 'kern/thread.h', 'pexpert/pexpert.h'):
            (t / n).parent.mkdir(exist_ok=True); (t / n).write_text('')
        c = sp.run(['g++', '-std=c++20', '-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined', '-Wno-attributes', '-Dweak_import=weak', '-w', '-I', t, '-I', P,
                    P / 'tests/thor_dp_host.cpp', '-o', t / 't'], capture_output=True, text=True)
        if c.returncode: return None, c.stderr[-3000:]
        out, bad = '', 0
        for l, v in RUNS:
            r = sp.run([t / 't', str(l), str(v)], capture_output=True, text=True, timeout=120, env={'ASAN_OPTIONS': 'detect_leaks=0'})
            out += r.stdout[-1500:] + r.stderr[-1500:]; bad += r.returncode != 0
        return bad, out
rc, out = run(SRC); print(out, end='')
if rc != 0: sys.exit(1)
if '--no-breaks' in sys.argv: sys.exit(0)
M = [('d', 'the bottom panel\'s CTL_1', 'gThor ? THOR_DP_CTL2 : SHENG_DPU_CTL1', 'SHENG_DPU_CTL1'),
     ('d', 'DPU path not looked at', 'if (busy) {IOLog', 'if (false) {IOLog'),
     ('d', 'GDSC switched', '(1u << 31)) && !gThor)', '(1u << 31)))'),
     ('d', 'pins not looked at', 'bool ok = thor_dp_pin_ok(gThorSeen[1] >> 4) && thor_dp_pin_ok(gThorSeen[2] >> 4) &&', 'bool ok ='),
     ('d', 'select not turned', 'reverse ? 1 : 0) && thorPin', '0) && thorPin'),
     ('d', 'works without the rails', 'if (on && (!&native_thor_usbh', 'if (false && (!&native_thor_usbh'),
     ('d', 'level 1 starts the port', 'if (thor_dp_level() == 1) {', 'if (false) {'),
     ('d', 'modes over the limit', '    e->mode_count = static_cast<uint8_t>(n);', ''),
     ('d', 'link rate not limited', 'st->snap.dpcd.max_link_rate_khz = THOR_DP_MAX_LINK_KHZ;', ';'),
     ('d', 'redriver asked', '    if (&qcom_ps5169_set_mode && !gThor) {\n        psOk', '    if (&qcom_ps5169_set_mode) {\n        psOk'),
     ('h', 'kernel memory drawn into', 'if (!thor_dp_inside(kept, kept_len)) return 2;', ''),
     ('h', 'bottom panel buffer drawn into', 'if (thor_dp_hits(bdisp, bdisp + bdisp_size)) return 3;', ''),
     ('h', 'busy retry', 'p->wait = p->tries < 3 ? 5 : 30;', 'p->wait = 0;')]
bad = 0
for f, name, a, b in M:
    s = dict(SRC); assert s[f].count(a) == 1, (name, s[f].count(a)); s[f] = s[f].replace(a, b)
    r, o = run(s); ok = r not in (0, None); bad += not ok
    print('CAUGHT  ' if ok else 'SURVIVED' if r == 0 else 'NOT BUILT ' + o[-300:], name)
print(f'{len(M) - bad} of {len(M)} breaks caught'); sys.exit(bad != 0)
