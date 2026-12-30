#!/usr/bin/env python3
"""T60 loader check (Linux; needs unicorn). Compares two THOR builds of DarwinBoot.efi made in the same directory and runs the new one's code.
  thor-wd-loader-check.py OLD.efi OLD.map NEW.efi NEW.map DARWINBOOT_C THORWD_H [OLD_S9U.efi NEW_S9U.efi]
  1  DbWdCore (the default core) has the same bytes in both; executed: SYSTEM_RESET at beat 75, not before, the same trace in both
  2  DbWdHbCore executed against ThorWd.h's thor_wd_beat (host build) on 9 heartbeat patterns, in a page of either DRAM bank; it stores only to page+0x8C0..0x8CB
  3  the thor-wd block of DarwinBoot.c, compiled on the host with stubs: which core starts and what the kernel is told, per argument
  4  the S9U builds differ only in the PDB GUID of the debug record
"""
import ctypes, pathlib, re, struct, subprocess, sys, tempfile
from unicorn import Uc, UC_ARCH_ARM64, UC_MODE_ARM, UC_HOOK_CODE, UC_HOOK_MEM_WRITE, UC_HOOK_MEM_READ
from unicorn.arm64_const import UC_ARM64_REG_PC, UC_ARM64_REG_X0

fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print('PASS' if ok else 'FAIL', text)

def func(efi, mapf, name):
    b = pathlib.Path(efi).read_bytes()
    m = re.search(rf'^([0-9a-f]{{8}}) ([0-9a-f]{{8}}) +\d+ +\S+Entry\.obj:\(\.text\${name}\)', pathlib.Path(mapf).read_text(), re.M)
    rva, size = int(m[1], 16), int(m[2], 16)
    pe = struct.unpack_from('<I', b, 0x3c)[0]
    n, o = struct.unpack_from('<H', b, pe + 6)[0], struct.unpack_from('<H', b, pe + 20)[0]
    for i in range(n):
        vs, va, rs, rp = struct.unpack_from('<IIII', b, pe + 24 + o + 40 * i + 8)
        if va <= rva < va + rs:
            return b[rp + rva - va:rp + rva - va + size]
    raise SystemExit('section not found')

HIGH, LOW, FREQ = 0x8c0003000, 0xc38fd000, 19200000   # LOW: the page the firmware gave in round T60
def run(code, hb, beats, PAGE=HIGH):
    """Run a core from its page with a simulated counter. hb(n): the heartbeat word at beat n. Returns (beat at the first smc or 0, smc ids, stores)."""
    uc = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
    uc.mem_map(PAGE, 0x1000)
    uc.mem_write(PAGE, code)
    uc.mem_write(PAGE + 0x800, struct.pack('<Q', 8 * FREQ))
    t0 = 123456789
    st = {'t': t0, 'smc': [], 'at': 0, 'stores': set()}
    def step(u, addr, size, _):
        w = struct.unpack('<I', u.mem_read(addr, 4))[0]
        if w & 0xffffffe0 == 0xd53be020:   # mrs xN, cntpct_el0
            u.reg_write(UC_ARM64_REG_X0 + (w & 31), st['t'])
            n = (st['t'] - t0) // (8 * FREQ)
            if n > beats: u.emu_stop(); return
            u.mem_write(PAGE + 0x880, struct.pack('<I', hb(n)))
            st['t'] += FREQ
            u.reg_write(UC_ARM64_REG_PC, addr + 4)
        elif w == 0xd4000003:
            st['smc'].append(u.reg_read(UC_ARM64_REG_X0) & 0xffffffff)
            st['at'] = st['at'] or (st['t'] - t0) // (8 * FREQ)
            u.reg_write(UC_ARM64_REG_PC, addr + 4)
        elif w == 0xd503205f: u.emu_stop()   # wfe
    uc.hook_add(UC_HOOK_CODE, step)
    uc.hook_add(UC_HOOK_MEM_WRITE, lambda u, a, addr, size, v, d: st['stores'].add(addr - PAGE))
    uc.emu_start(PAGE, PAGE + 0x7f0)
    return st['at'], st['smc'], st['stores']

old, oldmap, new, newmap, src, hdr = sys.argv[1:7]
a, b = func(old, oldmap, 'DbWdCore'), func(new, newmap, 'DbWdCore')
report(a == b and len(a) > 100, f'1a DbWdCore identical, {len(a)} bytes')
ra, rb = run(a, lambda n: 0, 80), run(b, lambda n: 0, 80)
report(ra == rb == run(b, lambda n: 0, 80, LOW) and ra[0] == 75 and ra[1] == [0x84000009, 0xc4000012] and not ra[2], f'1b default core resets at beat {rb[0]}, smc {[hex(x) for x in rb[1]]}, stores {rb[2]}')

core = func(new, newmap, 'DbWdHbCore')
tmp = pathlib.Path(tempfile.mkdtemp())
(tmp / 'm.c').write_text(f'#include "{pathlib.Path(hdr).resolve()}"\nint beat(struct thor_wd_core *c, unsigned hb) {{return thor_wd_beat(c, hb);}}\n')
subprocess.run(['gcc', '-shared', '-fPIC', '-o', tmp / 'm.so', tmp / 'm.c'], check=True)
lib = ctypes.CDLL(str(tmp / 'm.so'))
def model(hb, beats):
    c = (ctypes.c_uint * 3)()
    return next((n for n in range(1, beats + 1) if lib.beat(c, ctypes.c_uint(hb(n)))), 0)
wrap = lambda n: (0xfffffff0 + n) % 0x100000000 or 1
pats = {'never': (lambda n: 0, 100), 'steady': (lambda n: n if n > 4 else 0, 300), 'stops at 200': (lambda n: min(n, 200), 300),
        'first at 75': (lambda n: 1 if n >= 75 else 0, 200), 'first at 76': (lambda n: n if n >= 76 else 0, 200), 'wrap': (lambda n: wrap(n), 200),
        'back to 0 at 50': (lambda n: n if n < 50 else 0, 200), 'every 14 beats': (lambda n: 1 + n // 14, 300), 'every 16 beats': (lambda n: 1 + n // 16, 300)}
for name, (hb, beats) in pats.items():
    at, smc, stores = run(core, hb, beats)
    want = model(hb, beats)
    ok = run(core, hb, beats, LOW) == (at, smc, stores) and at == want and stores <= {0x8c0, 0x8c4, 0x8c8} and (smc == [0x84000009, 0xc4000012] if want else not smc)
    report(ok, f'2 {name}: core {at or "no reset"}, model {want or "no reset"} (of {beats} beats)')

text = pathlib.Path(src).read_text()
i = text.index('#if DB_BOARD_THOR\n  {   // T60 thor-wd'); block = text[i + len('#if DB_BOARD_THOR\n'):text.index('#else\n', i)]
(tmp / 'g.c').write_text('''#include <stdio.h>
#include <string.h>
#include "%s"
typedef unsigned UINT32; typedef unsigned char BOOLEAN; typedef unsigned long long EFI_PHYSICAL_ADDRESS, UINT64;
#define TRUE 1
#define CopyMem memcpy
static struct {char CommandLine[1024];} A, *Args = &A;
static int hbok; static const char *ran;
static EFI_PHYSICAL_ADDRESS DbStartHeartbeatCore(UINT64 a, UINT64 s, UINT32 *n) {if (!hbok) return 0; ran = "hb"; *n = 0xabcdef01; return 0x8c0003000ull;}
static void DbStartWatchdogCore(UINT64 a, UINT64 b, UINT64 c, UINT64 d) {ran = "default";}
int main(int argc, char **argv) {
  static char CommandLine[1024]; UINT64 Video[6] = {0}, Address = 0, WindowSize = 0;
  strcpy(CommandLine, argv[1]); hbok = argv[2][0] == '1'; memcpy(A.CommandLine, CommandLine, 1024); ran = "none";
%s
  printf("%%s|%%s", ran, A.CommandLine); return 0;
}
''' % (pathlib.Path(hdr).resolve(), block))
subprocess.run(['gcc', '-w', '-o', tmp / 'g', tmp / 'g.c'], check=True)
glue = lambda args, ok='1': subprocess.run([tmp / 'g', args, ok], capture_output=True, text=True).stdout
hbt = ' thor-wdl=2:00000008c0003000:abcdef01'
pad = lambda n, tail: 'x' * (n - len(tail) - 1) + ' ' + tail
cases = [('a=1', '1', 'default|a=1'), ('thor-wd=1', '1', 'default|thor-wd=1'), ('thor-wd=0', '1', 'none|thor-wd=0 thor-wdl=0'), ('thor-wd=2', '1', 'hb|thor-wd=2' + hbt),
         ('thor-wd=2', '0', 'default|thor-wd=2'), ('thor-wd=7', '1', 'default|thor-wd=7'), ('thor-wdx=0', '1', 'default|thor-wdx=0'), ('thor-wd=0 thor-wd=0', '1', 'default|thor-wd=0 thor-wd=0'),
         ('thor-wd=', '1', 'default|thor-wd='), ('thor-wd=1 thor-wdl=0', '1', 'default|thor-wd=1 xhor-wdl=0'),
         (pad(1012, 'thor-wd=0'), '1', 'none|' + pad(1012, 'thor-wd=0') + ' thor-wdl=0'), (pad(1013, 'thor-wd=0'), '1', 'default|' + pad(1013, 'thor-wd=0')),
         (pad(986, 'thor-wd=2'), '1', 'hb|' + pad(986, 'thor-wd=2') + hbt), (pad(987, 'thor-wd=2'), '1', 'hb|' + pad(987, 'thor-wd=2'))]
for args, ok, want in cases:
    got = glue(args, ok)
    report(got == want, f'3 {args[-24:]!r} ({len(args)} bytes, heartbeat core {"starts" if ok == "1" else "refused"}): {got.split("|")[0]}, told {got[-38:]!r}')

if len(sys.argv) > 8:
    x, y = (pathlib.Path(p).read_bytes() for p in sys.argv[7:9])
    g = x.index(b'RSDS') + 4
    d = [i for i in range(max(len(x), len(y))) if x[i:i + 1] != y[i:i + 1]]
    report(all(g <= i < g + 16 for i in d), f'4 S9U builds: {len(d)} bytes differ, all in the PDB GUID at {g:#x}')
print('thor-wd-loader-check:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
sys.exit(1 if fails else 0)
