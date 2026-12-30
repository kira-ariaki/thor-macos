#!/usr/bin/env python3
"""Host test of package/BluetoothProbe.cpp for the AYN Thor, then the same test against deliberately broken copies."""
import argparse
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--qca', type=Path, default=root/'drivers/QcaBluetooth', help='QcaBluetooth checkout (headers only)')
p.add_argument('--soc', type=Path, default=root.parent/'UniXNU-sm8550-common/kits/Sm8550Platform')
p.add_argument('--cxx', default='g++')
a = p.parse_args()
probe = root/'package/BluetoothProbe.cpp'
text = probe.read_text()
BREAKS = [
    ('supplies used without the loan', 'e=sheng_wcn_power_get(SHENG_WCN_BLUETOOTH);if(e)return -e;', 'e=0;'),
    ('recall ignored by the pump', 'if(bt.powered && thor_wcn_loan()==THOR_WCN_LOAN_RECALLED)qbt_fail(bt.core,-ENETDOWN);', ''),
    ('recall ignored in sleep', 'waitUntil(nullptr, nowNs(nullptr) + 1000000000ULL);   // to see a recall', 'waitUntil(nullptr, nowNs(nullptr) + 1000000000ULL); if (true) {while (bt.sleep_requested) IOSleep(100);}'),
    ('loan returned with BT_EN high', '!=kBtEnableCfg)return -EIO;', '!=kBtEnableCfg){}'),
    ('no wait for the gamepad vote', 'while(nowNs(nullptr)<40000000000ULL)IOSleep(500);', ''),
    ('no wait for Wi-Fi', 'while(thor_wcn_loan()!=THOR_WCN_LOAN_OPEN)IOSleep(500);', ''),
    ('level 2 enables the chip', 'if(bt.level==2)return (native_bluetooth_stats[30]>>17)&1?0:-EIO;', ''),
    ('level 1 maps for writing', '0xf100000,0x60000,true)', '0xf100000,0x60000)'),
    ('WLAN_EN driven', 'constexpr unsigned kRx=79,kBtEnable=81', 'constexpr unsigned kRx=79,kBtEnable=80'),
    ('slot 9 taken', '!(v>>31) ? 0x80007fffu : v', 'false ? 0x80007fffu : v'),
    ('address printed', 'chosen->release();return published;', 'printf("%02x:%02x:%02x",bt.address[3],bt.address[4],bt.address[5]);chosen->release();return published;'),
    ('address changed', '"unixnu-bluetooth"', '"unixnu-bluetootH"'),
    ('signal without a daemon', 'if(found[0]>1) {', 'if(true) {'),
    ('living daemon left alone', 'proc_signal(found[0],9);', ''),
    ('daemon killed at every start', 'if(command==1 && !e && !restarted)', 'if(command==1 && !e)'),
]
with tempfile.TemporaryDirectory() as d:
    def run(source, name):
        exe = Path(d)/'t'
        c = [a.cxx, '-std=c++17', '-O1', '-w', f'-DBLUETOOTH_PROBE="{source}"']
        for i in (root/'package/tests/thor-bt-host', root/'package', a.qca/'include', a.soc):
            c += ['-I', str(i)]
        b = subprocess.run(c+[str(root/'package/tests/thor_bluetooth_host.cpp'), '-o', str(exe)], capture_output=True, text=True)
        if b.returncode:
            raise SystemExit(f'{name}: does not compile\n{b.stderr[:4000]}')
        return subprocess.run([str(exe)], capture_output=True, text=True)
    good = run(probe, 'the tree')
    print(good.stdout+good.stderr, end='')
    if good.returncode:
        raise SystemExit(1)
    missed = 0
    for name, old, new in BREAKS:
        if text.count(old) != 1:
            raise SystemExit(f'break "{name}": text found {text.count(old)} times')
        f = Path(d)/'BluetoothProbe.cpp'
        f.write_text(text.replace(old, new))
        r = run(f, name)
        if not r.returncode:
            missed += 1
            print('NOT CAUGHT:', name)
    print(f'breaks caught: {len(BREAKS)-missed}/{len(BREAKS)}')
    raise SystemExit(missed != 0)
