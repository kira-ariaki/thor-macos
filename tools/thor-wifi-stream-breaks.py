#!/usr/bin/env python3
"""T67 break tests for tools/thor-wifi-stream-check.py: each edit in a copy of the sources must be refused by the named check, the unedited
copy must pass. Source checks only (gate5 runs this); with --cc 'CMD {src} {dst} {inc}' --objdump PATH also the object check, on
NativeUfs.cpp compiled as delivered, with the storage side raised to 5, and with two breaks.
  thor-wifi-stream-breaks.py SHENGUFS_DIR PACKAGE_DIR [--cc CMD --objdump PATH] [--tmp DIR]"""
import argparse, re, shutil, subprocess, sys, tempfile
from pathlib import Path
p = argparse.ArgumentParser(); p.add_argument('ufs'); p.add_argument('package'); p.add_argument('--cc'); p.add_argument('--objdump'); p.add_argument('--tmp')
a = p.parse_args(); check = Path(__file__).with_name('thor-wifi-stream-check.py')
H, G, N, W, F, L = 'ThorWifiStream.h', 'ThorUfsGate.h', 'NativeUfs.cpp', 'ThorWcn.h', 'WifiProbe.cpp', 'BootLog.c'
C, A = 'ThorWcnUp.cpp', 'ThorWcn.cpp'
DOWN = (G, r're:kThorUfsWcnBuilt = \d+u', 'kThorUfsWcnBuilt = 1u')
KDOWN = (W, r're:#define THOR_WCN_BUILT \d+u', '#define THOR_WCN_BUILT 4u')
UP = (G, r're:kThorUfsWcnBuilt = \d+u', 'kThorUfsWcnBuilt = 5u')
KUP = (W, r're:#define THOR_WCN_BUILT \d+u', '#define THOR_WCN_BUILT 5u')
MUT = [
    ('storage side alone raised to 5', '1', [UP, KDOWN]),
    ('kernel side alone raised to 5', '1', [DOWN, KUP]),
    ('kernel side at 6, storage side at 5', '1', [UP, (W, r're:#define THOR_WCN_BUILT \d+u', '#define THOR_WCN_BUILT 6u')]),
    ('stream from level 4', '1', [(G, 'kThorUfsWcnStream = 5u;', 'kThorUfsWcnStream = 4u;')]),
    ('register list: RESUME 0x8 added', '2', [(H, 'case 0x0: case 0x10:', 'case 0x0: case 0x8: case 0x10:')]),
    ('register list: every register of the bank', '2', [(H, 'default: return false;', 'default: return true;')]),
    ('register list: sCR0', '2', [(H, 'if (off == 0x800u + 4u * p.slot ||', 'if (off == 0u || off == 0x800u + 4u * p.slot ||')]),
    ('SCTLR with stall (CFCFG)', '3', [(H, 'kThorWifiSctlr = 1u | (1u << 5) | (1u << 6);', 'kThorWifiSctlr = 1u | (1u << 5) | (1u << 6) | (1u << 7);')]),
    ('another stream', '3', [(H, 'kThorWifiSid = 0x1401u;', 'kThorWifiSid = 0x1400u;')]),
    ('a panic in the sequence', '3', [(H, '  if (!bytes) return refuse (TWY_BUFFER, true);', '  if (!bytes) panic ("no buffer");')]),
    ('the register check removed from the store', '4', [(N, '  if (!thorWifiRegOk (plan, off)) return false;\n', '')]),
    ('a second store', '4', [(N, '  void clean () { cacheCivac', '  void clean () { write32 (smmu, 0, 0); cacheCivac')]),
    ('the bypass path back on Thor', '4', [(N, '    thorWifiStream (report[0]);', '    smmuBypassStream (0x1401, gHost.smmuMap, report, 0, 8, 1);')]),
    ('the stream after the queue runs again', '4', [(N, '    thorWifiStream (report[0]);', '    if (!hostStartQueue (why)) return false; thorWifiStream (report[0]);')]),
    ('contiguous memory asked for again', '4', [(N, 'static_cast<IOOptionBits> (kIODirectionInOut) | static_cast<IOOptionBits> (kIOMemoryMapperNone) | cache, bytes, 4096);', 'static_cast<IOOptionBits> (kIODirectionInOut) | static_cast<IOOptionBits> (kIOMemoryMapperNone) | static_cast<IOOptionBits> (kIOMemoryPhysicallyContiguous) | cache, bytes, 4096);')]),
    ('memory asked for without looking at the free pages', '4', [(N, 'return TWM_LOW;', 'bytes += 0;')]),
    ('the mapper asked for the physical address', '4', [(N, 'getPhysicalSegment (offset, &length, kIOMemoryMapperNone)', 'getPhysicalSegment (offset, &length, 0)')]),
    ('every address counts as DRAM', '4', [(N, 'return pmap_valid_address (pa) != 0;', 'return pa != 0;')]),
    ('the memory released after the setup', '4', [(N, '  thorWifiSetup (env, ufs, attr == 1, t->smr, t->s2cr, t->wifi);\n', '  thorWifiSetup (env, ufs, attr == 1, t->smr, t->s2cr, t->wifi); env.release ();\n')]),
    ('a wrong walk goes on', '5', [(H, '  if (w[TWR_WALK_BAD] || w[TWR_WALK] != bytes / 4096u) return refuse (TWY_WALK, true);\n', '')]),
    ('tables cleaned after the plan', '5', [(H, '  e.clean ();\n', ''), (H, '  w[TWR_SLOT] = p.slot;', '  e.clean (); w[TWR_SLOT] = p.slot;')]),
    ('a third, larger tier', '3', [(H, 'tier == 0u ? 64u << 20', 'tier == 0u ? 128u << 20')]),
    ('SMR before S2CR', '5', [(H, '!put (0xc00u + 4u * p.slot, p.bank)', '!put (0x800u + 4u * p.slot, 0x80000000u | kThorWifiSid)'),
                              (H, '!put (0x800u + 4u * p.slot, 0x80000000u | kThorWifiSid)) return TWY_WRITE;   // 13', '!put (0xc00u + 4u * p.slot, p.bank)) return TWY_WRITE;   // 13')]),
    ('the timed reset not asked', '5', [(H, 'if (!e.timedReset ()) return refuse (TWY_WD, true);', '')]),
    ('storage: thor-wd=2 without a report', '8', [(G, 'return mode == 2u && reports == 1u && beats == 1u;', 'return mode == 2u;')]),
    ('storage: a malformed report is enough', '8', [(G, 'return mode == 2u && reports == 1u && beats == 1u;', 'return mode == 2u && reports == 1u;')]),
    ('storage: two reports', '8', [(G, 'return mode == 2u && reports == 1u && beats == 1u;', 'return mode == 2u && beats >= 1u;')]),
    ('storage: thor-wd=0 accepted', '8', [(G, "(q[1] != '1' && q[1] != '2')", "(q[1] != '0' && q[1] != '1' && q[1] != '2')")]),
    ('storage: the report ignored with thor-wd=1', '8', [(G, 'if (!requests || mode == 1u) return !reports;', 'if (!requests || mode == 1u) return 1;')]),
    ('storage: a repeated request', '8', [(G, '  if (requests > 1u) return 0;\n', '')]),
    ('storage: a cut nonce', '8', [(G, 'i < 25u; ++i, ++q', 'i < 24u; ++i, ++q')]),
    ('storage: text after the report', '8', [(G, 'return thor_ufs_arg_end(*q) && page', 'return page')]),
    ('storage: the rule bypassed', '8', [(N, 'return thor_ufs_timed_reset (PE_boot_args ()) != 0;', 'return thor_ufs_timed_reset (PE_boot_args ()) != 0 || gHost.smmu;')]),
    ('kernel: a refused page accepted', '8', [(W, 'loader != THOR_WD_HB || bad) return 0;', 'loader != THOR_WD_HB) return 0;')]),
    ('kernel: a heartbeat nobody has seen', '8', [(W, 'st != 2u ? 0 : seen ? 1 : -1;', 'st != 2u ? 0 : 1;')]),
    ('kernel: thor-wd=2 without a report', '8', [(W, 'why != THOR_WD_WHY_OK || loader != THOR_WD_HB ||', 'why != THOR_WD_WHY_OK ||')]),
    ('kernel: endless wait', '8', [(A, 'if (r >= 0 || s >= THOR_WCN_BEAT_S) return r > 0;', 'if (r >= 0) return r > 0;')]),
    ('kernel: goes on after the wait', '8', [(A, 'if (r >= 0 || s >= THOR_WCN_BEAT_S) return r > 0;', 'if (r >= 0 || s >= THOR_WCN_BEAT_S) return r != 0;')]),
    ('kernel: the rule bypassed', '8', [(A, 'const bool timed = resetArmed(wd);', 'const bool timed = resetArmed(wd) || wd.loader == THOR_WD_HB;')]),
    ('kernel: refused without a row', '8', [(A, 'if (why) {w[TWU_STATE] = static_cast<uint32_t>(-1); return;}', 'if (why) return;')]),
    ('the grant without level 4', '6', [(N, '  if (failed) return 0;\n', '')]),
    ('the DMA window at level 5', '6', [(N, 'if (thor_ufs_wifi_window_ok (thorUfsArg ("thor-wcn", &wcn), wcn)) {', 'if (thorUfsArg ("thor-wcn", &wcn)) {')]),
    ('level 5 goes on without the grant', '6', [(C, 'if (!&native_ufs_thor_wifi_grant || !native_ufs_thor_wifi_grant(', 'if (&native_ufs_thor_wifi_grant && !native_ufs_thor_wifi_grant(')]),
    ('level 5 stores before the grant', '6', [(C, '    note(u, TWE_ST, 1);\n', '    note(u, TWE_ST, 1); if (!steps(u, THOR_WCN_S_SID, THOR_WCN_S_SID + 1u)) return false;\n')]),
    ('level 5 after a failed level 4', '6', [(C, 'if (level >= 5u && (w[TWU_OK] & (1u << 4)) && endpoint(u))', 'if (level >= 5u && endpoint(u))')]),
    ('an argument above the built level sets the stream up', '1', [(G, 'const uint32_t level = !present ? 0u : wcn > kThorUfsWcnBuilt ? 1u : wcn;', 'const uint32_t level = !present ? 0u : wcn > kThorUfsWcnBuilt ? kThorUfsWcnBuilt : wcn;')]),
]
problems = 0
def edit(d, edits):
    for f, old, new in edits:
        q = d / f; s = q.read_text()
        n = len(re.findall(old[3:], s)) if old.startswith('re:') else s.count(old)
        if n != 1: return f'{f}: {n} matches of {old[:50]!r}'
        q.write_text(re.sub(old[3:], new, s) if old.startswith('re:') else s.replace(old, new))
    return ''
def run(d, obj=None):
    r = subprocess.run([sys.executable, str(check)] + (['--objdump', a.objdump, '--obj', str(obj)] if obj else []) + [str(d), str(d)], capture_output=True, text=True)
    return r.returncode, [l.split()[1] for l in r.stdout.splitlines() if l.startswith('FAIL')], r.stdout + r.stderr
with tempfile.TemporaryDirectory(dir=a.tmp) as tmp:
    def fresh(name):
        d = Path(tmp) / name; d.mkdir()
        for q in Path(a.ufs).glob('*.h'): shutil.copy(q, d)
        shutil.copy(Path(a.ufs) / N, d)
        for f in (W, F, L, C, A): shutil.copy(Path(a.package) / f, d)
        return d
    rc, f, out = run(fresh('base')); print(f'baseline (must PASS): rc={rc}'); problems += rc != 0
    if rc: print(out)
    d = fresh('both'); e = edit(d, [UP, KUP]); rc, f, out = run(d); print(f'both sides at 5 (must PASS): rc={rc} {f} {e}'); problems += rc != 0 or bool(e)
    for k, (name, want, edits) in enumerate(MUT, 1):
        d = fresh(f'm{k}'); e = edit(d, edits)
        if e: print(f'B{k:02d} NOT APPLIED: {name}: {e}'); problems += 1; continue
        rc, f, out = run(d); hit = rc != 0 and want in f; problems += not hit
        print(f'B{k:02d} {"caught" if hit else "SURVIVED"}: {name}: checks {f}, expected {want}')
    if a.cc:
        for name, want, edits in [('object as delivered', '', []), ('object, both sides below 5', '', [DOWN, KDOWN]),
                                  ('object: stream code reachable below level 5', '7', [DOWN, KDOWN, (G, 'return wifi >= 2u && level >= kThorUfsWcnStream;', 'return wifi >= 2u || level > 99u;')]),
                                  ('object: a panic on the path', '7', [UP, KUP, (N, '  uint32_t attr = 0;\n  thorUfsArg ("wifi-attr", &attr);', '  uint32_t attr = 0;\n  if (!gHost.smmu) panic ("x");\n  thorUfsArg ("wifi-attr", &attr);')])]:
            d = fresh('o' + str(abs(hash(name)))); e = edit(d, edits); o = d / 'o.o'
            c = subprocess.run(a.cc.format(src=d / N, dst=o, inc=d), shell=True, capture_output=True, text=True)
            if e or not o.exists(): print(f'{name}: PROBLEM {e} {c.stdout[-300:]}'); problems += 1; continue
            rc, f, out = run(d, o); hit = (want in f) if want else rc == 0; problems += not hit
            print(f'{"ok" if hit else "WRONG"}: {name}: rc={rc} checks {f}, expected {want or "PASS"}')
print(f'{len(MUT)} breaks: ALL CAUGHT' if not problems else f'{problems} PROBLEMS')
sys.exit(1 if problems else 0)
