#!/usr/bin/env python3
"""T67 thor-wcn=5: the SMMU stream 0x1401 of the Wi-Fi endpoint (ShengUfs patch 0020). Fails closed. Blocking step of gate5.

Sources (ShengUfs ThorWifiStream.h, ThorUfsGate.h, NativeUfs.cpp; package ThorWcn.h, WifiProbe.cpp, BootLog.c):
  1. the built level: THOR_WCN_BUILT (kernel side) and kThorUfsWcnBuilt (storage side) agree on every level from 5 up. Below 5 the storage
     side has nothing to do, so 1..4 count as the same.
  2. thorWifiRegOk admits the group's SMR and S2CR, the bank's CBAR and CBA2R, and 0x0 0x10 0x20 0x24 0x30 0x38 0x618 0x7f0 of the bank only.
  3. ThorWifiStream.h touches no device itself (no volatile, cast to a pointer, asm or panic) and its constants are the reviewed ones.
  4. NativeUfs.cpp's Thor block has one write32, behind thorWifiRegOk, and no panic; it is entered once, from hostBringUp, between
     hostStopQueue and hostStartQueue and after the UFS stream; the bypass path for 0x1401 is on the #else side. T70: the block asks for no
     physically contiguous memory, asks only while enough pages are free, takes physical addresses with the mapper off, and once the setup is
     over nothing releases the memory.
  5. thorWifiSetup: timed reset, buffer, tables, list, fill, check, clean, plan, enable, in that order; a refused address or a wrong walk ends it
     before the plan; the SMR is the last write of thorWifiEnable.
  6. native_ufs_thor_wifi_grant: READY and level 4 first; the DMA window only behind thor_ufs_wifi_window_ok. ThorWcnUp.cpp (T69) asks it with
     what level 4 recorded and the live DEBUG0, before the first store of level 5; WifiProbe.cpp does not. BootLog.c prints the six rows.
  8. T73, which reset must be armed: thor_ufs_timed_reset accepts thor-wd absent or 1 without a loader report, and thor-wd=2 with exactly one
     complete heartbeat report; ThorWifiEnv asks it and nothing else. ThorWcn.cpp (level 2 and up) asks thor_wcn_timed, which for thor-wd=2 also
     wants a running heartbeat the loader's core has seen, waits a bounded time, and says why=6 when it refuses after a good report.
Object (NativeUfs.late.o), with --objdump:
  7. built level below 5: no thorWifiStream / ThorWifiEnv code and no constant 0x1401. From 5 up: ThorWifiEnv::write has one store and no
     function of the path calls panic or a ubsan handler.

  thor-wifi-stream-check.py [--objdump llvm-objdump --obj NativeUfs.late.o] SHENGUFS_DIR PACKAGE_DIR
"""
import argparse, re, subprocess, sys
from pathlib import Path
p = argparse.ArgumentParser()
p.add_argument('--objdump'); p.add_argument('--obj'); p.add_argument('ufs'); p.add_argument('package')
a = p.parse_args(); fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"} {text}')
strip = lambda s: re.sub(r'//[^\n]*', '', s)
load = lambda d, n: strip((Path(d) / n).read_text())
hdr, gate, ufs = load(a.ufs, 'ThorWifiStream.h'), load(a.ufs, 'ThorUfsGate.h'), load(a.ufs, 'NativeUfs.cpp')
up, kern = load(a.package, 'ThorWcnUp.cpp'), load(a.package, 'ThorWcn.cpp')
wcn, probe, log = load(a.package, 'ThorWcn.h'), load(a.package, 'WifiProbe.cpp'), load(a.package, 'BootLog.c')
def body(text, name):
    m = re.search(r'^[^\n;]*\b' + name + r' ?\([^;{]*\)\s*\{', text, re.M)
    if not m: return ''
    i, d = m.end(), 1
    while d and i < len(text): d += {'{': 1, '}': -1}.get(text[i], 0); i += 1
    return text[m.start():i]
def ordered(text, *keys):
    at = -1
    for k in keys:
        at = text.find(k, at + 1)
        if at < 0: return False
    return True

ks = [int(x) for x in re.findall(r'^#define THOR_WCN_BUILT (\d+)u', wcn, re.M)]
us = [int(x) for x in re.findall(r'\bkThorUfsWcnBuilt = (\d+)u', gate)]
built = us[0] if len(us) == 1 else 99
report(len(ks) == 1 and len(us) == 1 and max(ks[0], 4) == max(us[0], 4) and 'kThorUfsWcnStream = 5u;' in gate and 'kThorUfsWcnFirmware = 6u;' in gate and
       'return wifi >= 2u && level >= kThorUfsWcnStream;' in gate and gate.count('wcn > kThorUfsWcnBuilt ? 1u : wcn') == 2, f'1 built level: THOR_WCN_BUILT {ks}, kThorUfsWcnBuilt {us}')

ok = body(hdr, 'thorWifiRegOk')
cases = sorted(int(x, 16) for x in re.findall(r'case (0x[0-9a-f]+):', ok))
report(cases == [0, 0x10, 0x20, 0x24, 0x30, 0x38, 0x618, 0x7f0] and ok.count('return true') == 2 and ok.count('return false') == 2 and ok.count('||') == 3 and
       'if (off == 0x800u + 4u * p.slot || off == 0xc00u + 4u * p.slot || off == 0x1000u + 4u * p.bank || off == 0x1800u + 4u * p.bank) return true;' in ok and
       'if (off < cb) return false;' in ok and 'switch (off - cb)' in ok and 'default: return false;' in ok, f'2 register list: bank {[hex(x) for x in cases]}')

bad = re.findall(r'\bvolatile\b|reinterpret_cast|__asm__|\bpanic\b|write32|\(uint32_t \*\)', hdr)
want = ['kThorWifiSid = 0x1401u;', 'kThorWifiIova = 0x10000000u;', 'kThorWifiTables = 2u + 32u;', 'tier == 0u ? 64u << 20 : tier == 1u ? 32u << 20 : 0u;', 'kThorWifiTcr = 32u | (1u << 23);',
        'kThorWifiSctlr = 1u | (1u << 5) | (1u << 6);', 'kThorWifiFaults = 0xc00001feu;']
report(not bad and all(x in hdr for x in want), f'3 ThorWifiStream.h: device access {bad}; constants {[x for x in want if x not in hdr] or "as reviewed"}')

i = ufs.find('struct ThorWifiEnv {'); j = ufs.find('static bool hostBringUp (', i); blk = ufs[i:j] if 0 <= i < j else ''
wr, bring = body(blk, 'ThorWifiEnv::write'), body(ufs, 'hostBringUp')
mem = ('Contiguous' not in blk and blk.count('inTaskWithOptions') == 1 and ordered(body(blk, 'ordinary'), 'vm_page_free_count', 'return TWM_LOW;', 'inTaskWithOptions') and
       blk.count('getPhysicalSegment (offset, &length, kIOMemoryMapperNone)') == 1 and blk.count('getPhysicalSegment') == 1 and 'return pmap_valid_address (pa) != 0;' in blk and
       blk.count('memory->release ()') == 1 and 'release' not in body(blk, 'thorWifiStream') + body(blk, 'native_ufs_thor_wifi_grant'))
report(mem and blk.count('write32') == 1 and ordered(wr, 'if (!thorWifiRegOk (plan, off)) return false;', 'write32 (smmu, off, value);') and 'panic' not in blk and
       'volatile uint32_t *' not in blk and ufs.count('thorWifiStream (') == 2 and bring.count('thorWifiStream (report[0]);') == 1 and
       ordered(bring, 'hostStopQueue (why)', 'smmuBypassStream (0x60', 'thor_ufs_wifi_stream_ok (wifi, thorUfsArg ("thor-wcn", &wcn), wcn);', 'if (wifiStream) {',
               '#if SHENG_UFS_HW_GATES', 'thorWifiStream (report[0]);', '#else', 'smmuBypassStream (0x1401', '#endif', 'hostStartQueue (why)') and
       bring.count('smmuBypassStream (0x1401') == 1 and bring.count('hostStartQueue (why)') == 1, f'4 NativeUfs.cpp: {blk.count("write32")} SMMU store in the Thor block; one call, queue stopped; memory {"as reviewed" if mem else "CHANGED"}')

su, en = body(hdr, 'thorWifiSetup'), body(hdr, 'thorWifiEnable')
puts = re.findall(r'!put \(([^,]+),', en)
report(ordered(su, 'e.timedReset ()', 'e.buffer (', 'e.tables (', 'e.scratch (', 'thorWifiFill (', 'if (w[TWR_PHYS]) return refuse (TWY_PHYS, true);', 'thorWifiCheck (',
               'if (w[TWR_PHYS]) return refuse (TWY_PHYS, true);', 'if (w[TWR_WALK_BAD] || w[TWR_WALK] != bytes / 4096u) return refuse (TWY_WALK, true);', 'e.clean ();', 'thorWifiPlan (', 'thorWifiEnable (', 'thorWifiNeighbours (',
               'thorWifiUndo (') and len(puts) == 11 and puts[-1] == '0x800u + 4u * p.slot' and puts[-2] == '0xc00u + 4u * p.slot' and puts[0] == 'cb' and
       ordered(en, 'thorWifiFlush (', '!put (cb, kThorWifiSctlr)', '!put (0xc00u', '!put (0x800u'), f'5 order: allocations, walk, plan, {len(puts)} writes + 2 TLB, SMR last')

gr = body(ufs, 'native_ufs_thor_wifi_grant')
report(ordered(gr, '!= TWS_READY', 'return 0;', 'thorWifiLevel4 (step, root, endpoint, debug0)', 'if (failed) return 0;', 'thor_ufs_wifi_window_ok (thorUfsArg ("thor-wcn", &wcn), wcn)',
               '__atomic_store_n (&native_ufs_extra_va') and blk.count('native_ufs_extra_va') == 1 and
       ordered(body(up, 'endpoint'), 'const uint32_t dbg0 = thor_wcn_up_read(&u, THOR_WCN_W_DBI, THOR_WCN_DEBUG0);',
               'if (!&native_ufs_thor_wifi_grant || !native_ufs_thor_wifi_grant(u.w[TWL_ST], u.w[TWL_ID], u.w[TWL_EP], dbg0)) return fail(', 'if (!faults(u, 0)) return fail(', 'steps(') and
       not re.search(r'\bsteps?\(|mapWindow\(|thor_wcn_up_store|thor_wcn_up_shared|THOR_WCN_POKE', body(up, 'endpoint').split('native_ufs_thor_wifi_grant')[0]) and
       up.count('endpoint(u)') == 1 and 'if (level >= 5u && (w[TWU_OK] & (1u << 4)) && endpoint(u)) passed(u, 5);' in up and 'native_ufs_thor_wifi_grant' not in probe and 'native_ufs_thor_wifi_row && k < 6;' in log, '6 level 4 before the grant, the grant before level 5\'s stores; the DMA window from level 6; rows')

flat = lambda s: re.sub(r'\s+', ' ', s)
rule, rep, timed, armed = (flat(body(*x)) for x in ((gate, 'thor_ufs_timed_reset'), (gate, 'thor_ufs_heartbeat_report'), (wcn, 'thor_wcn_timed'), (kern, 'resetArmed')))
st2 = ordered(rule, 'if (!args) return 0;', "if (q[0] == '=' || thor_ufs_arg_end(q[0])) { ++requests;", "mode = q[0] != '=' || (q[1] != '1' && q[1] != '2') || !thor_ufs_arg_end(q[2]) ? 0u : q[1] == '1' ? 1u : 2u;",
              "else if (q[0] == 'l' && (q[1] == '=' || thor_ufs_arg_end(q[1]))) { ++reports; if (q[1] == '=' && thor_ufs_heartbeat_report(q + 2)) ++beats; }",
              'if (requests > 1u) return 0; if (!requests || mode == 1u) return !reports; return mode == 2u && reports == 1u && beats == 1u; }') and rule.count('return') == 4
st2 = st2 and ordered(rep, "if (q[0] != '2' || q[1] != ':') return 0;", 'i < 25u;', "if (c != ':') return 0;", 'if (digit > 15u) return 0;', 'return thor_ufs_arg_end(*q) && page && !(page & 4095u) && nonce; }') and rep.count('return') == 4
st2 = st2 and flat(blk).count('bool timedReset () { return thor_ufs_timed_reset (PE_boot_args ()) != 0; }') == 1 and ufs.count('thor_ufs_timed_reset') == 1 and hdr.count('timedReset') == 1
st1 = ordered(timed, 'if (req == THOR_WD_ON && loader == THOR_WD_ON) return why == THOR_WD_WHY_ABSENT || why == THOR_WD_WHY_OK;',
              'if (req != THOR_WD_HB || why != THOR_WD_WHY_OK || loader != THOR_WD_HB || bad) return 0;', 'return st == 1u ? -1 : st != 2u ? 0 : seen ? 1 : -1; }') and timed.count('return') == 3
st1 = st1 and 'thor_wcn_timed(b.req, b.why, b.loader, d[TW_ST], d[TW_BAD], d[TW_SEEN]); if (r >= 0 || s >= THOR_WCN_BEAT_S) return r > 0;' in armed and armed.count('return') == 1 and '#define THOR_WCN_BEAT_S 20u' in wcn
st1 = st1 and ordered(flat(kern), 'thor_wd_read(PE_boot_args(), &wd); const bool timed = resetArmed(wd);', 'timed, set);', 'if (why == THOR_WCN_WHY_WD && wd.loader == THOR_WD_HB) why = THOR_WCN_WHY_BEAT;', 'if (why) {w[TWU_STATE] = static_cast<uint32_t>(-1); return;}')
st1 = st1 and kern.count('timed') == 3 and ': !wd_ok ? THOR_WCN_WHY_WD :' in wcn
report(st2 and st1, f'8 reset armed: storage side {"as reviewed" if st2 else "CHANGED"}, kernel side {"as reviewed" if st1 else "CHANGED"}')

if a.obj:
    r = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', a.obj], capture_output=True, text=True)
    F, rel, fn, inrel = {}, {}, None, False
    for l in r.stdout.splitlines():
        if l.startswith('Relocation information'): inrel = '(__TEXT,__text)' in l; fn = None; continue
        if inrel:
            m = re.match(r'^([0-9a-f]{8}) \S+ +\S+ +\S+ +BR26 +\S+ +(\S+)', l)
            if m: rel[int(m[1], 16)] = m[2]
            continue
        m = re.match(r'^([_A-Za-z$.][\w$.]*):$', l)
        if m: fn = m[1]; F[fn] = []; continue
        m = re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', l)
        if m and fn: F[fn].append((int(m[1], 16), m[2], m[3]))
    path = [f for f in F if 'thorWifi' in f or 'ThorWifiEnv' in f]
    sane = r.returncode == 0 and sum(map(len, F.values())) > 10000 and any('hostBringUp' in f for f in F)
    imm = sum('#0x1401' in x or '#5121' in x for v in F.values() for _, _, x in v)
    if built < 5:
        report(sane and not path and not imm, f'7 object, level {built}: stream code {path}, constant 0x1401 {imm}')
    else:
        w = [f for f in path if 'ThorWifiEnv5write' in f]
        st = [x for f in w for _, op, x in F[f] if op.startswith('st') and not re.search(r'\[(sp|x29)', x)]
        calls = {rel.get(ad, x) for f in path for ad, op, x in F[f] if op == 'bl'}
        no = sorted(c for c in calls if 'panic' in c or 'ubsan' in c)
        report(sane and len(w) == 1 and len(st) == 1 and imm > 0 and not no, f'7 object, level {built}: stores in ThorWifiEnv::write {st}, forbidden calls {no}')
print('thor-wifi-stream-check: ' + ('PASS' if not fails else f'FAIL ({fails})'))
sys.exit(1 if fails else 0)
