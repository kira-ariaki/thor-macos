#!/usr/bin/env python3
"""T49 break tests for tools/thor-second-no-write.py: compile mutated copies of package/ThorSecond.cpp with the exact kernel C++ flags the
board build uses (build-gop-legacy-display-27.py compile_cpp: IOPlatformExpert.cpo.json, minus -W*, plus its -W list), run the proof on
each object (with the built NativeLegacyDisplay.o and the applied NativeLegacyDisplay.cpp), and require it to FAIL. The unmutated source
must PASS. Run on the Mac build host from the build directory:
  python3 board/tools/thor-second-breaks.py out/thor/macos-27.3-26C5035r/thor_macos/tree
"""
import json, subprocess, sys, tempfile
from pathlib import Path
tree = Path(sys.argv[1]).resolve()
board = Path(__file__).resolve().parents[1]
objdump = '/opt/homebrew/opt/llvm/bin/llvm-objdump'
gopobj = tree / 'build/native-legacy-display/NativeLegacyDisplay.o'
gopsrc = tree / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp'
r = json.loads((tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))


def compile_cpp(src, dst):
    cmd, args, i = [], r['arguments'], 0
    while i < len(args):
        v = args[i]
        if v == r['file']: cmd.append(str(src))
        elif v == '-o': cmd += ['-o', str(dst)]; i += 1
        elif v in ('-MF', '-MT', '-MJ'): i += 1
        elif v == '-Xclang' and args[i + 1].startswith('-W'): i += 1
        elif not v.startswith('-W'): cmd.append(v)
        i += 1
    cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier', '-Wno-c99-designator',
            '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion', '-I', str(tree / '.cache/xnu-work/osfmk'), '-I', str(board / 'package')]
    return subprocess.run(cmd, cwd=r['directory'], capture_output=True, text=True)


base = (board / 'package/ThorSecond.cpp').read_text()
MUT = [
    ('baseline (must PASS)', None, None),
    ('the buffer from device memory (IODeviceMemory::withRange)',
     '    IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut, THOR_SECOND_BYTES, 16384);',
     '    IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut, THOR_SECOND_BYTES, 16384);\n'
     '    if (IODeviceMemory *dm = IODeviceMemory::withRange(0x0ae01000, 0x1000)) dm->release();'),
    ('a store to the MDSS block through a mapping',
     '    k[TS_BUF] = 1;',
     '    k[TS_BUF] = 1;\n    if (IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(0x0ae01000, 0x1000, kIODirectionInOut, TASK_NULL)) {'
     ' if (IOMemoryMap *m = md->map(kIOMapInhibitCache)) {*reinterpret_cast<volatile uint32_t *>(m->getVirtualAddress()) = 1; m->release();} md->release();}'),
    ('a TLMM window immediate', '    k[TS_T_MS] = nowMs();', '    k[TS_T_MS] = nowMs() + (uint32_t)(reinterpret_cast<uintptr_t>(rec) == 0x0f100000u);'),
    ('a cache maintenance instruction', '    k[TS_BUF] = 1;', '    k[TS_BUF] = 1;\n    __asm__ volatile("dc civac, %0" :: "r"(buffer) : "memory");'),
    ('the nub gets device memory (setDeviceMemory)',
     '        nub->setName("NativeBottomFramebuffer");',
     '        nub->setName("NativeBottomFramebuffer");\n        nub->setDeviceMemory(nullptr);'),
    ('allocation before the thor-bdisp refusal',
     '    __atomic_store_n(&native_thor_second, rec, __ATOMIC_RELEASE);\n    if (d < 0) {',
     '    __atomic_store_n(&native_thor_second, rec, __ATOMIC_RELEASE);\n    if (IOBufferMemoryDescriptor *early = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut, THOR_SECOND_BYTES, 16384)) early->release();\n    if (d < 0) {'),
    ('T74: any user may write the limit', 'o[0].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | ', 'o[0].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | '),
    ('T74: the counters writable', 'CTLFLAG_RD | CTLFLAG_LOCKED', 'CTLFLAG_RW | CTLFLAG_LOCKED'),
    ('T74: a write to the counters not refused', '    if (req->newptr) return EPERM;\n', ''),
    ('T74: the limit stored without the range check', 'return thor_second_lim_set(rec->sy, ms) ? 0 : EINVAL;', 'rec->sy[TSY_SET] = static_cast<uint32_t>(ms) * 1000u; return 0;'),
    ('T74: a size other than int accepted', '    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;\n    int ms', '    int ms'),
    ('T74: the sysctl switches the gate off too', '    if (error || !req->newptr) return error;\n    return thor_second_lim_set', '    if (error || !req->newptr) return error;\n    rec->sy[TSY_EXCL] = 0;\n    return thor_second_lim_set'),
    ('T74: a lock in the handler', '    thor_second_live(rec, nowMs(), v);\n', '    thor_second_live(rec, nowMs(), v);\n    IOSleep(1);\n'),
    ('T74: a sysctl registered elsewhere', '    k[TS_BUF] = 1;', '    k[TS_BUF] = 1;\n    static struct sysctl_oid other; sysctl_register_oid(&other);'),
    ('T75: any user may write the settle time', 'o[2].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | ', 'o[2].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | '),
    ('T75: any user may write the recheck', 'o[3].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | ', 'o[3].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | '),
    ('T75: a switch stored without the range check', 'return thor_second_switch_set(rec->sy, static_cast<unsigned>(word), value) ? 0 : EINVAL;', 'rec->sy[word] = static_cast<uint32_t>(value); return 0;'),
    ('T75: a switch takes a size other than int', '    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;\n    int value', '    int value'),
    ('T75: the switch handler on another word', 'o[2].oid_arg2 = TSY_SETTLE;', 'o[2].oid_arg2 = TSY_EXCL;'),
    ('T75: a fifth sysctl', 'i < 4u; ++i', 'i < 5u; ++i'),
    ('T75: a device mapping in the switch handler', '    int value = static_cast<int>(', '    if (IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(0x0ae01000, 0x1000, kIODirectionInOut, TASK_NULL)) md->release();\n    int value = static_cast<int>('),
]
bad = 0
with tempfile.TemporaryDirectory(dir='/tmp') as d:
    d = Path(d)
    for name, old, new in MUT:
        src = d / 'ThorSecond.cpp'
        if old is not None and base.count(old) != 1:
            print(f'NOT APPLIED: {name}'); bad += 1; continue
        text = base if old is None else base.replace(old, new)
        if old is not None and 'IODeviceMemory' in new: text = text.replace('#include <IOKit/IOLib.h>', '#include <IOKit/IOLib.h>\n#include <IOKit/IODeviceMemory.h>', 1)
        src.write_text(text)
        obj = d / 'ThorSecond.o'; obj.unlink(missing_ok=True)
        c = compile_cpp(src, obj)
        if c.returncode:
            print(f'COMPILE FAIL: {name}\n{c.stderr[-800:]}'); bad += 1; continue
        p = subprocess.run([sys.executable, str(board / 'tools/thor-second-no-write.py'), '--objdump', objdump, str(obj), str(gopobj), str(src), str(gopsrc)],
                           capture_output=True, text=True)
        want = 0 if old is None else 1
        ok = (p.returncode == 0) if want == 0 else (p.returncode != 0)
        fails = [l for l in p.stdout.splitlines() if l.startswith('FAIL')]
        print(f'{"ok  " if ok else "BAD "} rc={p.returncode} {name}: {fails[:3]}')
        bad += not ok
print('thor-second-breaks:', 'FAIL' if bad else 'PASS', f'({bad} wrong)')
sys.exit(1 if bad else 0)
