#!/usr/bin/env python3
"""T75, T76: host test of the Metal plugin's submit-ahead switch and its default (patches-external/AdrenoMetal.patch). Cuts the switch core, its file reader, SwSig and
commitAndWaitUntilSubmitted out of NativeBridgeMetalFrontend.mm, turns the method's few Objective-C forms into C++ and runs them with threads.
  tools/thor-ahead-test.py --plugin <AdrenoMetal dir> [--cxx g++] [--std c++17] [--tsan]"""
import argparse, os, re, subprocess, sys, tempfile
ap = argparse.ArgumentParser(); ap.add_argument('--plugin', required=True); ap.add_argument('--cxx', default=os.environ.get('CXX', 'c++')); ap.add_argument('--std', default='c++17'); ap.add_argument('--tsan', action='store_true')
a = ap.parse_args()
here = os.path.dirname(os.path.abspath(__file__))
s = open(os.path.join(a.plugin, 'NativeBridgeMetalFrontend.mm')).read(); pl = open(os.path.join(a.plugin, 'NativeAdrenoMetalPlugin.mm')).read()


def cut(start, end):
    i = s.index(start); return s[i:s.index(end, i)]


core = cut('// ==== t75 sa core begin ====', '// ==== t75 sa core end ====')
sig = cut('struct SwSig {', 'enum : uint32_t {kSwMagic') + cut('static SwSig swSigOf(const char *path) {', 'static const char *')
sig = sig[:sig.index('\n}\n', sig.index('swSigOfFd(int fd)')) + 3]
io = cut('// ==== t75 sa io begin ====', '// ==== t75 sa io end ====')
m = cut('- (BOOL)commitAndWaitUntilSubmitted {', '\n}\n') + '\n}\n'
for x, y in (('- (BOOL)commitAndWaitUntilSubmitted {', 'BOOL NBCommandBuffer::commitAndWaitUntilSubmitted() {NBCommandBuffer *const self = this;'), ('[(id<MTLCommandBuffer>)self commit];', 'commit();'),
             ('[self waitUntilScheduled];', 'waitUntilScheduled();'), ('self.failedLocally', 'failedLocally')):
    assert x in m, x
    m = m.replace(x, y)
args = pl[pl.index('static const char *bootArgToken('):pl.index('// Any token starting with `prefix`')]
for start in ('static bool bootArgSet(', 'static bool scanoutClientServed('):
    i = pl.index(start); args += pl[i:pl.index('\n}\n', i) + 3]
i = pl.index('static id deviceForPort('); dev = re.sub(r'//[^\n]*', '', pl[i:pl.index('}  // namespace publish', i)])
opens = [x.start() for x in re.finditer(r'native_bridge_metal_open\(|clientDevice\(|firstMoveTelemetry|serveScanout\(', dev)]
said = re.search(r'#if TARGET_OS_OSX\s*NBAheadDefault\(scanoutClientServed\(\)\);\s*#endif', dev)
code = re.sub(r'//[^\n]*', '', s)
checks = {
    'the plugin sets the default once, before it opens a device or starts the tick and scanout threads': said is not None and len(opens) >= 5 and said.start() < min(opens) and dev[:said.start()].count('return') == 1 and re.sub(r'//[^\n]*', '', pl).count('NBAheadDefault(') == 2,
    'every commit is counted once': code.count('saCount(saSizes,kSaCommit);') == 1 and 0 < code.find('- (void)commit {') < code.find('saCount(saSizes,kSaCommit);') < code.find('if(aheadEligible)wsPlaceSample('),
    'the sizes are noted beside both cwWrote calls of a render pass': code.count('saNote(saSizes,') == 2 and len(re.findall(r'cwWrote\(self,(texture|resolve)\);\s*if\(IOSurfaceRef wrote=\1\.surface\?\1\.surface:\1\.ubwcTruth\.surface\)saNote\(', code)) == 2,
    'gAheadLast is used in commitAndWaitUntilSubmitted alone': code.count('gAheadLast') == 1 + re.sub(r'//[^\n]*', '', m).count('gAheadLast') == 5,
    'the plugin polls once a second beside epTick, macOS only': re.search(r'sleep\(1\);\s*#if TARGET_OS_OSX\s*epTick\(\);[^\n]*\n\s*NBAheadTick\(\);[^\n]*\n#endif', pl) is not None and pl.count('NBAheadTick(') == 2,
}
fail = 0
for n, ok in checks.items():
    print('PASS:' if ok else 'FAIL:', n); fail += not ok
with tempfile.TemporaryDirectory() as d:
    for n, t in (('sa-core.inc', core), ('sa-io.inc', sig + io), ('sa-method.inc', m), ('sa-plugin.inc', args)):
        open(os.path.join(d, n), 'w').write(t)
    exe = os.path.join(d, 't')
    c = subprocess.run([a.cxx, '-std=' + a.std, '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-pthread', '-I', d, os.path.join(here, '../patches-external/AdrenoMetal/tests/ThorAheadTests.cpp'), '-o', exe] +
                       (['-fsanitize=thread'] if a.tsan else []), capture_output=True, text=True)
    if c.returncode:
        print(c.stderr[-3500:]); print('thor-ahead-test: COMPILE FAIL'); sys.exit(2)
    try:
        for mode in ([], ['client']):   # without and with the GPU scanout client, each a process of its own
            with tempfile.TemporaryDirectory() as e:
                t = subprocess.run((['setarch', '-R'] if a.tsan else []) + [exe, e] + mode, capture_output=True, text=True, timeout=60)
            print('--', 'with' if mode else 'without', 'the scanout client'); print(t.stdout, end=''); print(t.stderr[-1500:], end=''); fail += t.returncode != 0
        with tempfile.TemporaryDirectory() as e:
            other = subprocess.run((['setarch', '-R'] if a.tsan else []) + [exe, e, 'other'], timeout=60).returncode
        print('PASS:' if not other else 'FAIL:', 'a process other than WindowServer neither reads the switch nor writes counts'); fail += other != 0
    except subprocess.TimeoutExpired:
        print('TIMEOUT (a wait that never ends)'); fail += 1
print('thor-ahead-test:', 'FAIL' if fail else 'PASS'); sys.exit(1 if fail else 0)
