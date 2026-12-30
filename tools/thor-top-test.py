#!/usr/bin/env python3
"""Build and run package/ThorTopTests.cpp with the top display's own fence-wait methods cut out of NativeLegacyDisplay.cpp, and check in the source
where the driver calls them.
  tools/thor-top-test.py --gop <GopFramebuffer dir> [--board .] [--cxx c++] [--std c++17] [--san]"""
import argparse, os, re, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--gop', required=True); ap.add_argument('--board', default='.')
ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17'); ap.add_argument('--san', action='store_true')
a = ap.parse_args()
s = open(os.path.join(a.gop, 'NativeLegacyDisplay.cpp')).read()


def cut(start, end, text=s):
    i = text.index(start); return text[i:text.index(end, i)]


def bare(text):
    return re.sub(r'//[^\n]*', '', text)


def order(text, *parts):
    at = [text.find(p) for p in parts]
    return -1 not in at and at == sorted(at)


inc = cut("    // ---- The top display's fence wait (", "    // ---- The top display's fence wait, end") + cut('    static unsigned secondFences(', '    // The swap arrived: its fence. Kicks')
kick, val = bare(cut('    void kickOnce() {', '    // The GPU client reported')), bare(cut('    bool validateSwap(', '    // The original slot-188'))
cancel, stop = bare(cut('    bool cancelSwapsAfterTimeout()', '#if defined(NATIVE_LEGACY_MACOS)')), bare(cut('    void stop(IOService *provider)', '    void pmObserved('))
start = bare(cut('    bool start(IOService *provider) override {', '    void publishOneLayer()'))
READY = 'if(turn && !directOn && !readyTop(request))return;'
blank, frame = kick[:kick.find('const unsigned turn=rotateMode();')], kick[kick.find('const unsigned turn=rotateMode();'):]
before = frame[:frame.find(READY)]
copied = [m.start() for m in re.finditer(re.escape('topCopied(request);'), frame)]
probe = bare(open(os.path.join(a.board, 'package/LegacyDisplayProbe.cpp')).read())
checks = {
    'kickOnce asks once, in the surface path, before the frame is mapped, flushed, counted, offered or stored':
        kick.count('readyTop(') == 1 and READY in frame and 'readyTop' not in blank and
        not re.search(r'->map\(|flush_dcache|prepare_scanout|countFormat|noteSurface|noteScanTaken|stat\(|gpu_offer|transferred=|gpuWrote', before),
    'each of the three CPU copies is reported once, after its stores and before the swap retires':
        len(copied) == 3 and frame.count('finishTransfer(') == 3 and
        len(re.findall(r'transferred=true;[^{}]*native_legacy_transfer_observed\(kIOReturnSuccess,request,length\);\s*topCopied\(request\);\s*finishTransfer\(', frame)) == 3,
    'an accepted top swap with a surface takes its fence, after it is registered':
        val.count('captureTop(') == 1 and re.search(r'native_legacy_swapstat\[15\]=depth;\s*if\(reason==0\)captureTop\(request\);\}\s*else removeValidated\(request\);', val) is not None and
        order(val, 'if(accepted && !nls_top_only(secondary)) {', '} else if(accepted){', 'addValidated(request);stat(0);', 'captureTop(request)'),
    'the 5 s cancellation drops the wait, for the top display only': cancel.count('cancelTop();') == 1 and order(cancel, 'if(secondary)cancelSecond();', 'else {', 'cancelTop();'),
    'stop drops the wait on the work loop, then removes the timer, before the mapping goes':
        stop.count('cancelTop();') == 1 and stop.count('stopTopWait();') == 1 and
        order(stop, 'auto revoke=', 'd->cancelTop();', 'runAction(revoke,this)', 'if(secondary)stopSecondKick();', 'else stopTopWait();', 'OSSafeReleaseNULL(bootMapping)'),
    'the wait is made at the start of the top display only': start.count('startTopWait()') == 1 and 'if(nls_top_only(secondary))startTopWait();' in start,
    'nothing else calls it': {n: bare(s).count(n + '(') for n in ('startTopWait', 'captureTop', 'readyTop', 'topCopied', 'cancelTop', 'stopTopWait')} ==
        {'startTopWait': 2, 'captureTop': 2, 'readyTop': 3, 'topCopied': 4, 'cancelTop': 3, 'stopTopWait': 2},
    'the board half starts once, at stage 10, ahead of the second display':
        probe.count('if(thor_top_probe)thor_top_probe(native_legacy_stage);') == 1 and
        order(probe, 'native_legacy_stage=10;', 'if(thor_top_probe)thor_top_probe(native_legacy_stage);', 'if(thor_second_probe)thor_second_probe(native_legacy_stage);'),
}
fail = 0
for n, ok in checks.items():
    print('PASS:' if ok else 'FAIL:', n); fail += not ok
with tempfile.TemporaryDirectory() as d:
    open(os.path.join(d, 'top-methods.inc'), 'w').write(inc)
    exe = os.path.join(d, 't')
    san = ['-fsanitize=address,undefined', '-fno-sanitize-recover=all'] if a.san else []
    c = subprocess.run([a.cxx, '-std=' + a.std, '-O1', '-Wall', '-Wextra', '-Werror', '-Wno-address', *san, '-I', d, '-I', os.path.join(a.board, 'package'), '-I', a.gop,
                        os.path.join(a.board, 'package/ThorTopTests.cpp'), '-o', exe], capture_output=True, text=True)
    if c.returncode:
        print(c.stderr[-3500:]); print('thor-top-test: COMPILE FAIL'); sys.exit(2)
    t = subprocess.run([exe], capture_output=True, text=True, timeout=60)
    print(t.stdout, end=''); print(t.stderr[-1500:], end=''); fail += t.returncode != 0
print('thor-top-test:', 'FAIL' if fail else 'PASS'); sys.exit(1 if fail else 0)
