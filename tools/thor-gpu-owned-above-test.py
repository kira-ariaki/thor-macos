#!/usr/bin/env python3
"""Host test of patches-external/Adreno740.patch: the GPU driver's owned-page map with memory above the kernel's range.

  thor-gpu-owned-above-test.py --driver DIR     DIR: drivers/Adreno740 without the patch. Reads only.

The patched driver must pass the driver's own test_owned_below_window.cpp (no memory above) and the test below; then faults on purpose.
"""
import argparse, os, shutil, subprocess, sys, tempfile
from pathlib import Path
PATCH = Path(__file__).resolve().parents[1] / 'patches-external/Adreno740.patch'
ap = argparse.ArgumentParser(); ap.add_argument('--driver', required=True); a = ap.parse_args()
tmp = tempfile.TemporaryDirectory(); T = Path(tmp.name); D = T / 'd'
shutil.copytree(a.driver, D, ignore=shutil.ignore_patterns('hostsim'))
subprocess.run(['patch', '-s', '-p1', '-F0', '-i', str(PATCH)], cwd=D, check=True)
for n in ('IOKit/IOTypes.h', 'IOKit/IOReturn.h', 'IOKit/IOBufferMemoryDescriptor.h', 'IOKit/IOLib.h', 'kern/task.h'):
    (T / 'inc' / n).parent.mkdir(parents=True, exist_ok=True); (T / 'inc' / n).write_text('#include "XnuMemoryFixture.h"\n')
(T / 'inc/sys').mkdir(); (T / 'inc/sys/resource_private.h').write_text('#define PRIO_DARWIN_GPU_BACKGROUND 3\n#define PRIO_DARWIN_GPU_UTILITY 4\n')
below = (D / 'tests/test_owned_below_window.cpp').read_text()
head = below[:below.index('int main()')].replace('kBase=UINT64_C(0x980000000),kSize=UINT64_C(0x180000000)', 'kBase=UINT64_C(0x8c0004000),kSize=UINT64_C(0x2de000000)')
assert '0x2de000000' in head
above = head + r'''
extern "C" {uint64_t arm_vm_above_end=UINT64_C(0xc00000000);extern volatile uint32_t native_adreno_owned_above;}
int main()
{
    gPhysBase=kBase;gPhysSize=kSize;
    CHECK(native_adreno_owned_above==1);
    const uint64_t end=kBase+kSize,top=UINT64_C(0xc00000000);
    NativeAdrenoMemory window,strip,low,firstAbove,lastAbove,middle;
    bufferAt(window,end-kBytes);bufferAt(strip,UINT64_C(0x880000000));bufferAt(low,UINT64_C(0xc8000000));
    bufferAt(firstAbove,UINT64_C(0xb9e200000));bufferAt(middle,UINT64_C(0xbc0000000));bufferAt(lastAbove,top-kBytes);
    for(uint64_t at:{end-kBytes,UINT64_C(0x880000000),UINT64_C(0xc8000000),UINT64_C(0xb9e200000),UINT64_C(0xbc0000000),top-kBytes})
        for(uint64_t p=at;p<at+kBytes;p+=4096)CHECK(owned(p));
    /* A bit of its own for every page: exactly the pages of the six buffers are owned in the whole address range. */
    uint64_t count=0;for(uint64_t p=0;p<UINT64_C(1)<<36;p+=4096)count+=owned(p);
    CHECK(count==6*kBytes/4096);
    CHECK(!owned(top) && !owned(UINT64_C(1)<<40));
    CHECK(!middle.release() && !owned(UINT64_C(0xbc0000000)) && owned(UINT64_C(0xb9e200000)));
    CHECK(!window.release() && !strip.release() && !low.release() && !firstAbove.release() && !lastAbove.release());
    count=0;for(uint64_t p=0;p<UINT64_C(1)<<36;p+=4096)count+=owned(p);
    CHECK(!count && fixture.live.empty());
    std::puts("PASS: owned-page map with memory above the window");
}
'''
(T / 'above.cpp').write_text(above)
SRC = (D / 'NativeAdrenoMemory.cpp').read_text()

def run(source, test, extra=''):
    (D / 'NativeAdrenoMemory.cpp').write_text(source)
    (T / 'e.cpp').write_text(extra); exe = T / 't'
    c = subprocess.run(['g++', '-std=c++23', '-O1', '-w', '-Dweak_import=weak', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-I', str(T / 'inc'), '-I', str(D / 'tests'),
                        '-I', str(D), str(D / 'NativeAdrenoMemory.cpp'), str(D / 'tests/HostKernelHooks.cpp'), str(test), str(T / 'e.cpp'), '-o', str(exe)], capture_output=True, text=True)
    if c.returncode: sys.exit('does not compile: ' + c.stderr[:3000])
    r = subprocess.run([str(exe)], capture_output=True, text=True, env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
    return r.returncode, (r.stdout + r.stderr).strip().splitlines()[-1:] or ['']

BELOW = D / 'tests/test_owned_below_window.cpp'
bad = 0
for name, test, extra in (('no memory above, symbol absent', BELOW, ''), ('no memory above, symbol 0', BELOW, 'extern "C" {unsigned long arm_vm_above_end=0;}'), ('memory above', T / 'above.cpp', '')):
    rc, out = run(SRC, test, extra); bad += rc != 0; print('ok  ' if not rc else 'FAIL', name + ':', out[0][:160])
if bad: sys.exit(1)
missed = 0
for name, old, new in (('map ends at the window', 'const uint64_t end=&arm_vm_above_end?arm_vm_above_end:0;', 'const uint64_t end=0;'),
                       ('map too short', '(ownedReach()/4096+gPhysBase/4096+63)', '(gPhysSize/4096+gPhysBase/4096+63)'),
                       ('pages above refused', 'if(page-gPhysBase>=ownedReach())return false;', 'if(page-gPhysBase>=gPhysSize)return false;'),
                       ('low pages share bits with those above', '*at=ownedReach()/4096+page/4096;', '*at=gPhysSize/4096+page/4096;')):
    assert SRC.count(old) == 1, name
    rc, out = run(SRC.replace(old, new), T / 'above.cpp'); missed += not rc; print('caught' if rc else 'MISSED', name)
print(f'faults: {4 - missed} of 4 caught'); sys.exit(bool(missed))
