#!/usr/bin/env python3
"""T61, T66 thor-wcn: proof that the Thor build has no WCN rail vote outside ThorWcnUp.o, that thor-wcn=1 only reads, and that ThorWcnUp.o
(thor-wcn=2 and up) stores exactly the lists below. Fails closed. Blocking step of gate5. docs/thor-wifi-remote-design.md section 3.0.

Objects (llvm-objdump --macho -d -r, llvm-objdump -s for strings):
  1. ThorWcn.o: no constant in the device ranges (0x00100000..0x1fffffff, 0x60000000..0x6fffffff) but 0x8000000, the READL opcode bit, and the command
     database magic 0x0c0330db; so no
     TLMM, GCC, RSC, display, SMMU, PCIe or arbiter address. Constants are rebuilt from mov / movk pairs.
  2. ThorWcn.o: relocated symbols all on an allow-list (no RPMh request, no other board code).
  2b. ThorWcn.o (T73): _native_thor_wd, the heartbeat's words, is named only in resetArmed, which stores to nothing but its stack and calls only IOSleep;
     the source takes it once, through a pointer to const.
  3. ThorWcn.o: _thor_fan_arb_phys is called only in _thor_wcn_arb_phys on the which <= 2 side of its compare: window 3 (chnls) unreachable.
  4. ThorWcn.o: IODeviceMemory::withRange only in mapRead (map options 0x1101, read-only) and mapObserver (0x101; address from
     _thor_wcn_arb_phys(2)).
  5. ThorWcn.o obsRead: one device store, the command word at offset 0, its value built from 0x8000000 (READL; a write is opcode 0); under
     the lock on every path (flow() of thor-spmi-lock.py), no sleep with it.
  6. ThorWcn.o _thor_wcn_power_get / _put reach only record() and the allocator.
  7. No string smpe4, smpg4 or smpg6 in the four objects; no rail or bus clock name at all in WifiProbe.o and BluetoothProbe.o.
  8. WifiProbe.o: no RPMh or command database symbol, no RSC address, no powerRails / pmicPrepare; _sheng_wcn_power_get / _put call only
     _thor_wcn_power_get / _put; wifiThread is started only from _sheng_wifi_probe, and never for wifi >= 2 (T69). Its own bring-up,
     endpoint probe and stream grant are not compiled.
  9. BluetoothProbe.o: no RPMh or command database symbol, no RSC address.
Sources:
  10. ThorWcn.h: the approved PPIDs and offsets (device owner 2026-12-21), written out below, and nothing else; THOR_WCN_BUILT as below.
  11. ThorWcn.cpp: one assignment through a channel pointer, one non-const volatile cast.
  12. NativeUfs.cpp / ThorUfsGate.h: stream 0x1401 only behind thor_ufs_wifi_stream_ok, same built level.
ThorWcnUp.o:
  13. symbols on an allow-list (no SPMI, arbiter, SMMU, firmware or display symbol, no ubsan call); no __DATA but the two weak function pointers; no device address constant.
  13b. at most one compiler jump table, in thor_wcn_reg_bits (no store; at most one call, to the read-only thor_wcn_phy_listed), bounded and landing inside that function.
  14. every store has a stack or argument base, except the one in _thor_wcn_up_store; that one is 32 bits wide and lies on the accepted side of
      the branch on _thor_wcn_up_guard's result, and nothing else stores through a window.
  14b. the shared GCC vote words: sm8550_gcc_update32 is called once, in _thor_wcn_up_shared, and only after the guard accepted.
  15. IODeviceMemory::withRange only in mapWindow, options 0x101 or 0x1101.
  16. ThorWcnUp.h, compiled and printed (--cxx): windows, votes, register steps, the bits that may change, and every request the rule admits, equal to the lists written out here.
  18. T72a: SPI 141 (INTID 173, thor-live.dts pcie@1c00000 msi0) is the only line attached or masked, attached level-triggered from one place; what the
      interrupt handler can reach ends at the guarded access functions, the mask, the wake and the clock; the callers of _thor_wcn_up_store.
ThorWcnClk.o (T72b, w32k=1, the sleep clock; NOT APPROVED when written). A build that contains the source fails without --clk, so it cannot pass a gate
that has not been told of it:
  19. symbols on an allow-list, no __DATA, no device address constant; _thor_fan_arb_phys only in clkMap; command stores only in clkRead (one word per
      command, READL) and clkWrite (data, command), each under the lock on every path (flow() of thor-spmi-lock.py); clkWrite called only from clkRun; every other store to the stack or an argument.
  20. ThorWcnClk.h, compiled and run (--cxx): over every PPID, owner, TYPE / SUBTYPE, offset, opcode, length, value and register state, the writes and
      reads it admits equal the lists written out here.
  21. sources: one thor_spmi_write_once, in clkWrite after thor_wcn_clk_write_ok, no unverified read; one call, in ThorWcnUp.cpp, at level 6 with the
      argument and before link(); no other file of the Wi-Fi code writes.
  17. ThorWcnUp.cpp: no address literal, one POKE, one PEEK, no switch (13b allows a jump table in thor_wcn_reg_bits only).

  thor-wcn-no-write.py --objdump llvm-objdump [--cxx clang++] [--clk ThorWcnClk.o] ThorWcn.o ThorWcnUp.o WifiProbe.o BluetoothProbe.o PACKAGE_DIR SHENGUFS_DIR
"""
import argparse, re, subprocess, sys, tempfile
from pathlib import Path
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('--cxx', default='clang++')
p.add_argument('--clk', help='ThorWcnClk.o')
for n in ('wcn_o', 'up_o', 'wifi_o', 'bt_o', 'package', 'ufs'): p.add_argument(n)
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

# load(), callee(), target(), base_kind() and flow() of thor-spmi-lock.py (that file is a script: only its definitions are taken).
lock_src = (Path(__file__).resolve().parent / 'thor-spmi-lock.py').read_text()
lo, hi = lock_src.find("INSN = re.compile("), lock_src.find('def check_object(')
if not 0 < lo < hi: raise SystemExit('FAIL: thor-spmi-lock.py has changed: no definitions block')
exec(lock_src[lo:hi])

def constants(ins):
    """(address, value) of every constant built by mov / movz and following movk of the same register."""
    out, live = [], {}
    for ad, op, args in ins:
        m = re.match(r'[wx](\d+), #(-?(?:0x)?[0-9a-f]+)(?:, lsl #(\d+))?$', args)
        if op in ('mov', 'movz') and m: live[m[1]] = (int(m[2], 0) << int(m[3] or 0)) & (1 << 64) - 1; out.append((ad, m[1], live[m[1]]))
        elif op == 'movk' and m:
            s = int(m[3] or 0); v = live.get(m[1], 0) & ~(0xffff << s) | int(m[2], 0) << s
            out = [x for x in out if not (x[1] == m[1] and x[2] == live.get(m[1]))]
            live[m[1]] = v; out.append((ad, m[1], v))
        else:
            d = re.match(r'[wx](\d+)\b', args)
            if d and not op.startswith(('st', 'cmp', 'cb', 'tb')): live.pop(d[1], None)
            if op.startswith(('add', 'orr', 'sub', 'and')):
                q = re.search(r'#(0x[0-9a-f]+)(?:, lsl #(\d+))?$', args)
                if q: out.append((ad, 'imm', int(q[1], 16) << int(q[2] or 0)))
    return [(ad, v) for ad, _, v in out]
_callee = callee
def callee(ad, args, relocs):
    # objdump prints the symbol in the operand and in the relocation: one name, or both when they differ.
    names = list(dict.fromkeys(_callee(ad, args, relocs).split()))
    return ' '.join(names)
def hits(ins, i, name, relocs):
    """True when a path from instruction i reaches a call (or tail call) of name."""
    idx, seen, todo = {ad: k for k, (ad, _, _) in enumerate(ins)}, set(), [i]
    while todo:
        i = todo.pop()
        if i is None or i in seen or i >= len(ins): continue
        seen.add(i); ad, op, args = ins[i]
        t = target(args) if op == 'b' or op.startswith('b.') or op in ('cbz', 'cbnz', 'tbz', 'tbnz') else None
        if (op.startswith('bl') or op == 'b' and t is None) and callee(ad, args, relocs) == name: return True
        if op.startswith('ret') or op == 'brk': continue
        if t is not None: todo.append(idx.get(t))
        if op != 'b': todo.append(i + 1)
    return False
def sides(ins, i):
    """(taken, fall-through) instruction indexes of the branch at i."""
    return {ad: k for k, (ad, _, _) in enumerate(ins)}.get(target(ins[i][2])), i + 1
DB_MAGIC = 0x0c0330db    # QCOM_CMD_DB_MAGIC, compared with DRAM; not an address used by this file
def device(v): return 0x100000 <= v < 0x20000000 or 0x60000000 <= v < 0x70000000
def syms(funcs, relocs):
    s = {r for rs in relocs.values() for r in rs}
    return s | {x for ins in funcs.values() for _, op, args in ins if op in ('b', 'bl') for x in re.findall(r'(_\w+)$', args)}
def strings(obj):
    r = subprocess.run([a.objdump, '--macho', '--section=__TEXT,__cstring', obj], capture_output=True, text=True)
    if r.returncode: raise SystemExit(f'objdump strings failed: {r.stderr[-300:]}')
    c = subprocess.run([a.objdump, '--macho', '--section=__DATA_CONST,__const', obj], capture_output=True, text=True)
    raw = Path(obj).read_bytes()
    return r.stdout + c.stdout, raw
def calls(ins, relocs): return [(i, callee(ad, args, relocs)) for i, (ad, op, args) in enumerate(ins) if op.startswith('bl') or op == 'b' and target(args) is None]
def named(funcs, key):
    f = [x for x in funcs if key in x]
    return f[0] if len(f) == 1 else None

W, Wr = load(a.wcn_o); F, Fr = load(a.wifi_o); B, Br = load(a.bt_o)
size = [sum(map(len, x.values())) for x in (W, F, B)]
report(size[0] > 300 and size[1] > 1000 and size[2] > 1000 and len(Wr) > 40 and len(Fr) > 150 and len(Br) > 100, f'0 instructions {size}, relocated addresses {[len(x) for x in (Wr, Fr, Br)]}')

bad = [(f, hex(ad), hex(v)) for f, ins in W.items() for ad, v in constants(ins) if device(v) and v not in (0x8000000, DB_MAGIC)]
report(not bad, f'1 ThorWcn.o: no device address constant: {bad[:6]}')
ALLOW = re.compile(r'^(_IODelay|_IOSleep|_IOFree|_IOFreeData|_IOMalloc\w*|_KHEAP_\w+|_kalloc\w*|_kfree\w*|_PE_parse_boot_argn|__ZN14IODeviceMemory9withRangeEyy|'
                   r'___stack_chk_(fail|guard)|_absolutetime_to_nanoseconds|_current_thread|_kernel_thread_start|_mach_absolute_time|_bzero|_memset|_memcpy|'
                   r'_native_thor_(fan|wcn|wd)|_PE_boot_args|_qcom_cmd_db_find|_thor_fan_arb_phys|_thor_spmi_(lock|lock_init|unlock)|_thread_deallocate|_thread_set_thread_name|'
                   r'_thor_wcn_\w+|__ZN12_GLOBAL__N_1\w+|__ZZL12thor_wcn_regjjE\w+|l_\S+|l__ZN12_GLOBAL__N_1\S+|lCPI\S+|ltmp\d+|\d+ \(\S+\)|__(TEXT|DATA)\S*)$')
bad = sorted(s for s in syms(W, Wr) if not ALLOW.match(s))
report(not bad, f'2 ThorWcn.o: symbols on the allow-list; refused: {bad}')

names = lambda ad, args: re.search(r'_native_thor_wd\b', ' '.join([args] + Wr.get(ad, [])))
wdu = sorted(f for f, ins in W.items() if any(names(ad, args) for ad, _, args in ins)); ra = named(W, 'resetArmed')
wst = [f'{op} {x}' for _, op, x in W.get(ra, []) if op.startswith(('st', 'swp', 'cas', 'ldadd', 'ldclr', 'ldset', 'ldeor')) and not re.search(r'\[(sp|x29)\b', x)]
wca = sorted({x for _, x in calls(W.get(ra, []), Wr)})
wsr = re.sub(r'//[^\n]*', '', (Path(a.package) / 'ThorWcn.cpp').read_text())
report(bool(ra) and wdu == [ra] and not wst and wca == ['_IOSleep'] and len(re.findall(r'\bnative_thor_wd\b', wsr)) == 2 and 'const volatile uint32_t *const d = native_thor_wd;' in wsr,
       f'2b _native_thor_wd read only, in {wdu}; stores {wst}, calls {wca}')

users = sorted(f for f, ins in W.items() if any('thor_fan_arb_phys' in args or any('thor_fan_arb_phys' in r for r in Wr.get(ad, [])) for ad, _, args in ins))
g = W.get('_thor_wcn_arb_phys', [])
c = next((i for i, (_, op, x) in enumerate(g) if op == 'cmp' and x.startswith('w0, ')), None)
ok = False
if c is not None and c + 1 < len(g):
    lim, cc = int(g[c][2].split('#')[1], 0), g[c + 1][1]
    allow = {('b.hi', 2): 1, ('b.hs', 3): 1, ('b.ls', 2): 0, ('b.lo', 3): 0}.get((cc, lim))      # which side may call
    if allow is not None:
        sd = sides(g, c + 1)
        ok = hits(g, sd[allow], '_thor_fan_arb_phys', Wr) and not hits(g, sd[1 - allow], '_thor_fan_arb_phys', Wr) and \
             not any('_thor_fan_arb_phys' in x for _, _, x in g[:c]) and not any(op == 'mov' and re.match(r'[wx]0,', x) for _, op, x in g[:c])
report(users == ['_thor_wcn_arb_phys'] and ok, f'3 _thor_fan_arb_phys only in _thor_wcn_arb_phys, which <= 2: {users}, compare {g[c][2] if c is not None else None}')

maps = {}
for f, ins in W.items():
    n = sum('IODeviceMemory9withRange' in x for _, x in calls(ins, Wr))
    opts = [int(m[1], 16) for _, op, x in ins if op == 'mov' for m in [re.match(r'w1, #(0x[0-9a-f]+)$', x)] if m and int(m[1], 16) & 0x101 == 0x101]
    if n: maps[f] = (n, opts)
mr, mo = named(W, 'mapRead'), named(W, 'mapObserver')
two = False
if mo:
    i = next((i for i, x in calls(W[mo], Wr) if x == '_thor_wcn_arb_phys'), None)
    two = i is not None and any(op == 'mov' and re.match(r'w0, #(0x)?2$', x) for _, op, x in W[mo][max(0, i - 4):i])
report(bool(mr and mo) and maps == {mr: (1, [0x1101]), mo: (1, [0x101])} and two, f'4 ThorWcn.o maps: {maps}; observer page from window 2: {two}')

ob = named(W, 'obsRead')
if ob:
    stores, bad, locks = flow(ob, W, Wr)
    val = [re.match(r'str (w\d+), \[x\d+\]$', s) for s in stores.values()]
    built = [r for r in (m[1] for m in val if m) if any(re.match(rf'{r}, (w\d+, )?#0x8000000$', x) for _, op, x in W[ob] if op in ('mov', 'movz', 'orr'))]
    raw = [x for _, op, x in W[ob] if op in ('stp', 'stlr', 'swp', 'stxr') and '[sp' not in x and '[x29' not in x]
    report(not bad and len(stores) >= 1 and len(built) == len(stores) == len(val) and locks and not raw,
           f'5 obsRead: command stores {sorted(stores.values())}, READL value {built}, locks {len(locks)}; problems {bad[:5]}{raw}')
else: report(False, '5 obsRead missing')

def reach(funcs, relocs, start):
    seen, todo = set(), [start]
    while todo:
        f = todo.pop()
        if f in seen: continue
        seen.add(f)
        if f in funcs: todo += [x for _, x in calls(funcs[f], relocs)]
    return seen - {start}
for f in ('_thor_wcn_power_get', '_thor_wcn_power_put'):
    r = reach(W, Wr, f)
    bad = [x for x in r if not re.match(r'^(__ZN12_GLOBAL__N_1(6record|5count)\w*|_IOMalloc\w*|_IOFree|_kalloc\w*|_kfree\w*|_bzero|_memset|___stack_chk_fail)$', x)]
    report(f in W and not bad, f'6 {f} reaches only the record: {sorted(r)}; refused {bad}')

RAIL = re.compile(rb'(?<![\w])(smp|ldo)[a-n]\d{1,2}(?![\w])|(?<![\w])SN\d(?![\w])')
raw = [Path(x).read_bytes() for x in (a.wcn_o, a.wifi_o, a.bt_o, a.up_o)]
bad = [s.decode() for r in raw for s in (b'smpe4', b'smpg4', b'smpg6') if s in r]
other = [m.group().decode() for r in raw[1:3] for m in RAIL.finditer(r)]
report(not bad and not other, f'7 shared rail names: {bad}; rail names in WifiProbe.o / BluetoothProbe.o: {other}')

def vote(funcs, relocs):
    s = [x for x in syms(funcs, relocs) if re.search(r'rpmh|cmd_db', x)]
    c = [(f, hex(v)) for f, ins in funcs.items() for _, v in constants(ins) if 0x17a00000 <= v < 0x17b00000]
    return s + c + [f for f in funcs if re.search(r'powerRails|pmicPrepare', f)]
v = vote(F, Fr)
gp = {f: [x for _, x in calls(F.get(f, []), Fr)] for f in ('_sheng_wcn_power_get', '_sheng_wcn_power_put')}
report(not v and gp == {'_sheng_wcn_power_get': ['_thor_wcn_power_get'], '_sheng_wcn_power_put': ['_thor_wcn_power_put']}, f'8a WifiProbe.o: vote code {v}; {gp}')
starters = sorted(f for f, ins in F.items() if any('wifiThread' in x or any('wifiThread' in r for r in Fr.get(ad, [])) for ad, _, x in ins) and 'wifiThread' not in f)
pr = F.get('_sheng_wifi_probe', [])
al = [i for i, x in calls(pr, Fr) if x == '_thor_wcn_wifi_allowed']
ok = False
if len(al) == 1:
    # T69: whatever the answer, wifi >= 2 never starts the thread; the compare that skips the question must be wifi < 2.
    pre = [x for _, op, x in pr[:al[0]] if op == 'cmp']
    ok = not hits(pr, al[0] + 1, '_kernel_thread_start', Fr) and hits(pr, 0, '_kernel_thread_start', Fr) and any(re.match(r'w\d+, #(0x)?[12]$', x) for x in pre)
report(starters == ['_sheng_wifi_probe'] and ok, f'8b wifiThread started from {starters}; wifi >= 2 never starts it: {ok}')
gone = sorted(x for x in set(F) | syms(F, Fr) if re.search(r'bringUp|endpointProbe|mapTlmm|native_ufs_thor_wifi_grant|msiIrq|msiAttach|rddmScan|chipPowerUp|chipWrite|mhiBring|endpointLinkSetup|linkRecover|setPin|pulseReset|armcpu_spi_attach|boot_log_export_put', x))
report(not gone, f'8c WifiProbe.o: its own bring-up, endpoint probe, grant, chip setup, MSI receiver and dump reader are not in this build: {gone}')
# T69 level 6: the driver thread only from sheng_wifi_thor_start, configuration stores only from pCfgWrite.
who = lambda name: sorted(f for f, ins in F.items() if name not in f and any(name in x or any(name in r for r in Fr.get(ad, [])) for ad, _, x in ins))
ts, cw = who('thorThread'), who('_thor_wcn_cfg_write')
report(ts == ['_sheng_wifi_thor_start'] and len(cw) == 1 and 'pCfgWrite' in cw[0], f'8d WifiProbe.o: driver thread from {ts}; configuration stores from {cw}')
v = vote(B, Br)
report(not v, f'9 BluetoothProbe.o: vote code {v}')

BUILT = 6
pkg, ufs = Path(a.package), Path(a.ufs)
strip = lambda s: re.sub(r'//[^\n]*', '', s)
h, cpp = strip((pkg / 'ThorWcn.h').read_text()), strip((pkg / 'ThorWcn.cpp').read_text())
PPIDS = {'GPIO3': 0x0ba, 'S4E': 0x4a4, 'S4G': 0x6a4, 'S6G': 0x6aa, 'S2G': 0x69e, 'S5G': 0x6a7}
GPIO, SMPS = [4, 5, 0x40, 0x41, 0x42, 0x44, 0x46], [4, 5, 8, 0x40, 0x41, 0x46]
got = {m[1]: int(m[2], 16) for m in re.finditer(r'#define THOR_WCN_PPID_(\w+) (0x[0-9a-f]+)u', h)}
rows = [[int(x, 16) for x in m.split(',')] for m in re.findall(r'\{((?:0x[0-9a-f]+(?:, )?)+)\}', h[h.find('regs[2][THOR_WCN_NREG]'):h.find('regs[kind != ')])]
okf = h[h.find('int thor_wcn_off_ok('):]; okf = okf[:okf.find('\n}')]
lists = [[int(x, 16) for x in re.findall(r'off == (0x[0-9a-f]+)u', l)] for l in okf.splitlines() if 'return off' in l]
clean = [re.sub(r'off == 0x[0-9a-f]+u( \|\| )?', '', l).split('return', 1)[1].strip() for l in okf.splitlines() if 'return off' in l]
report(got == PPIDS and rows == [GPIO, SMPS + [0x100]] and lists == [GPIO, SMPS] and clean == [';', ';'] and okf.count('return') == 3 and
       h.count(f'#define THOR_WCN_BUILT {BUILT}u') == 1, f'10 allow-list: PPIDs {({k: hex(v) for k, v in got.items()})}, offsets {[[hex(x) for x in r] for r in lists]}')
dev = re.findall(r'\bch\[[^\]]*\]\s*[-+|&^]?=[^=][^;]*;', cpp)
casts = re.findall(r'reinterpret_cast<volatile[^>]*>', cpp)
report(dev == ['ch[THOR_FAN_ARB_CMD / 4] = cmd;'] and len(casts) == 1 and cpp.count('kIOMapReadOnly') == 1 and 'ReadWrite' not in cpp and 'thor_spmi_write_once' not in cpp and
       cpp.count('thor_spmi_read_verified(') == 1 and cpp.count('ObsIo io') == 1, f'11 ThorWcn.cpp: channel stores {dev}, volatile casts {len(casts)}')
u, ug = strip((ufs / 'NativeUfs.cpp').read_text()), strip((ufs / 'ThorUfsGate.h').read_text())
i = u.find('uint32_t wifi = 0;'); blk = u[i:u.find('smmuBypassStream (0x1401', i)]
on = blk[blk.find('#if SHENG_UFS_HW_GATES'):blk.find('#else')]
report(i > 0 and u.count('0x1401,') == 1 and 'thor_ufs_wifi_stream_ok (wifi, thorUfsArg ("thor-wcn", &wcn), wcn);' in on and 'if (wifiStream) {' in blk[blk.find('#endif'):] and
       f'kThorUfsWcnBuilt = {BUILT}u, kThorUfsWcnStream = 5u;' in ug and 'wcn > kThorUfsWcnBuilt ? 1u : wcn;' in ug and 'return wifi >= 2u && level >= kThorUfsWcnStream;' in ug, f'12 NativeUfs.cpp: stream 0x1401 needs thor-wcn level 5; built level {BUILT}')
# ---- ThorWcnUp.o ----
V, Vr = load(a.up_o)
report(sum(map(len, V.values())) > 500 and len(Vr) > 40, f'13a ThorWcnUp.o: {sum(map(len, V.values()))} instructions, {len(Vr)} relocated addresses')
UP = re.compile(r'^(_IODelay|_IOSleep|_IOFree|_IOFreeData|_armcpu_spi_(attach|mask)|_thor_wcn_msi_irq|_thor_wcn_sleep_clock|_IOMalloc\w*|_KHEAP_\w+|_kalloc\w*|_kfree\w*|__ZN14IODeviceMemory9withRangeEyy|___stack_chk_(fail|guard)|'
                r'_absolutetime_to_nanoseconds|_mach_absolute_time|_bzero|_memset|_memcpy|_qcom_cmd_db_find|_qcom_rpmh_(active_request|finish)|_qcom_rsc_layout|'
                r'_sm8550_apps_smmu_(un)?lock|_sm8550_gcc_update32|_native_thor_btm|_native_ufs_thor_wifi_grant|_native_ufs_extra_fault|_sheng_wifi_thor_(prepare|start|stop|state|irq)|_thor_wcn_cfg_(read|write)|_thor_wcn_rails|_thor_wcn_pcie_open|_thor_wcn_up_\w+|__ZN12_GLOBAL__N_1\w+|__ZL?\w*thor_wcn_\w+|__ZN8wifi_phyL\w+|l_\S+|l__Z\S+|lCPI\S+|ltmp\d+|'
                r'\d+ \(\S+\)|__(TEXT|DATA_CONST)\S*)$')
def jump_table(name):
    """The one switch the compiler may turn into a table: thor_wcn_reg_bits, which stores nothing and calls at most thor_wcn_phy_listed. Its only indirect branch is bounded by
    the table's length and every entry lands on a bti j of the same function. Anything else is refused."""
    users = [f for f, ins in V.items() if any(name in r for ad, _, _ in ins for r in Vr.get(ad, []))]
    if users != ['__ZL17thor_wcn_reg_bitsjj'] or name not in V: return False
    ins, tab = V[users[0]], V[name]
    if not tab or any(op != 'udf' for _, op, _ in tab): return False
    leaf, acts = '__ZL19thor_wcn_phy_listedj', ('st', 'bl', 'swp', 'cas', 'ldadd', 'ldclr', 'ldset', 'ldeor')
    act = [(ad, op, args) for ad, op, args in ins if op.startswith(acts)]
    if act:      # the PHY table lookup, when the compiler keeps it out of line: one frame push, one direct call, and the callee only reads
        if [x[1] for x in act] != ['stp', 'bl'] or act[0][2] != 'x29, x30, [sp, #-0x10]!' or callee(act[1][0], act[1][2], Vr) != leaf or not V.get(leaf): return False
        if any(op.startswith(acts + ('br',)) or op == 'b' and target(args) is None for _, op, args in V[leaf]): return False
    br = [i for i, (_, op, _) in enumerate(ins) if op.startswith('br')]
    if len(br) != 1 or br[0] < 7: return False
    w = ins[br[0] - 7:br[0] + 1]
    if [x[1] for x in w] != ['cmp', 'csel', 'adrp', 'add', 'ldrsw', 'adr', 'add', 'br'] or w[0][2] != f'x16, #{len(tab) - 1:#x}' or \
       w[1][2] != 'x16, x16, xzr, ls' or w[4][2] != 'x16, [x17, x16, lsl #2]' or w[6][2] != 'x16, x17, x16' or w[7][2] != 'x16': return False
    if w[5][2].split(';')[0].strip() not in ('x17, #0', 'x17, #0x0', f'x17, {w[5][0]:#x}', f'x17, #{w[5][0]:#x}'): return False
    if not all(any(name in r for r in Vr.get(w[k][0], [])) for k in (2, 3)): return False
    land = {ad for ad, op, args in ins if (op, args.strip()) in (('bti', 'j'), ('hint', '#0x24'))}    # llvm-objdump without +bti prints the hint
    return all(w[5][0] + int(args.lstrip('#'), 0) in land for _, _, args in tab)
tables = sorted(s for s in syms(V, Vr) if re.match(r'lJTI\d+_\d+$', s))
tables_ok = len(tables) <= 1 and all(jump_table(s) for s in tables)
report(tables_ok, f'13b ThorWcnUp.o: jump tables {tables}, only inside thor_wcn_reg_bits, bounded, every entry on a bti j of it')
bad = sorted(s for s in syms(V, Vr) if not UP.match(s) and not (tables_ok and s in tables))
sec = subprocess.run([a.objdump, '--macho', '--private-headers', a.up_o], capture_output=True, text=True).stdout
data = [m[1] for m in re.finditer(r'sectname (\S+)\n\s+segname __DATA\n', sec)]
# Values, not addresses: the TCS trigger and its mask; SN7's commit | valid bits, the same with vote 1; 2000000 kB/s * 1000 / 16;
# PCIe0's bits of 0x52000; the bus number mask; the ids 17cb:0113 and 17cb:1107; the requester table entry; BAR0's value.
CTRL = {0xffffff, 0x11317cb, 0x110717cb, 0x481000, 0x1000000, 0x1000100, 0x1010000, 0x60400004, 0x60000000, 0x60004001, 0x7735940}
# Level 6, by function: the MSI address the driver may program (first page of the endpoint's buffer); the divisor 10; the length of BAR0.
CTRL6 = {('thor_wcn_cfg_ok', 0x10000000), ('_thor_wcn_up_run', 0x1999999a), ('_thor_wcn_up_run', 0x200000), ('driver', 0x1999999a), ('driver', 0x200000)}
const = [(f, hex(ad), hex(v)) for f, ins in V.items() for ad, v in constants(ins) if device(v) and v not in CTRL and not any(n in f and v == c for n, c in CTRL6)]
# T69: the two weak functions of NativeUfs.cpp are compared with 0 before the call: two signed pointers, nothing else.
sizes = {m[1]: int(m[2], 16) for m in re.finditer(r'sectname (\S+)\n\s+segname __DATA\n\s+addr \S+\n\s+size (\S+)', sec)}
data = [f'{s}={sizes.get(s)}' for s in data if s != '__auth_ptr' or sizes.get(s, 99) > 16]
report(not bad and not data and 'sectname __text' in sec and not const, f'13 ThorWcnUp.o: refused symbols {bad}, __DATA sections {data}, device constants {const[:6]}')

def epilogue(ins, j):
    """The load at j only restores callee-saved registers: straight on to the return."""
    for _, op, args in ins[j:j + 14]:
        if op.startswith('ret') or op == 'b' and target(args) is None: return True
        if not (op in ('ldp', 'ldr') and '[sp' in args or op in ('add', 'mov') or op.startswith('aut')): return False
    return False
def origin(ins, i, reg, seen=()):
    """Where the address in reg at i comes from: stack, arg, data, call (a call result) or load."""
    if reg in ('sp', 'x29'): return 'stack'
    if len(seen) > 40: return 'load'
    for j in range(i - 1, -1, -1):
        _, op, args = ins[j]
        if op.startswith('bl') and reg in {f'x{n}' for n in range(18)}: return 'call'
        dst = args.split(',')[0].strip()
        two = args.split(',')[1].strip() if op.startswith('ldp') else ''
        if op.startswith(('st', 'cmp', 'cmn', 'tst', 'cb', 'tb', 'b', 'ccmp', 'prfm')): continue
        if reg not in (dst, two, 'x' + dst[1:], 'x' + two[1:] if two else ''): continue
        if op in ('ldp', 'ldr') and '[sp' in args and epilogue(ins, j): continue
        if op in ('adrp', 'adr'): return 'data'
        regs = re.findall(r'\b(x\d+|sp)\b', args.split(',', 1)[1])
        if op == 'mov' and not regs: return 'load'
        if op in ('mov', 'add', 'sub') and regs: return origin(ins, j, regs[0], seen + (j,))
        if op in ('madd', 'umaddl', 'smaddl') and regs: return origin(ins, j, regs[-1], seen + (j,))
        return 'load'
    return 'arg' if reg in {f'x{n}' for n in range(8)} else 'load'
SF, GF = '_thor_wcn_up_store', '_thor_wcn_up_guard'
odd, dev = [], []
for f, ins in V.items():
    for i, (ad, op, args) in enumerate(ins):
        if not re.match(r'(st(?!g)|swp|cas|ld(add|set|clr|eor|smax|umax|smin|umin|xr|axr))', op) or '[' not in args: continue
        o = origin(ins, i, re.search(r'\[(\w+)', args)[1])
        # x8 on entry is the caller's buffer for a structure returned by value (AAPCS64); only thor_wcn_reg_at returns one.
        if o == 'load' and 'thor_wcn_reg_at' in f and re.search(r'\[x8\b', args) and not any(re.match(r'[wx]8\b', x) and not p.startswith(('st', 'cmp', 'cb', 'tb')) for _, p, x in ins): o = 'arg'
        if f == SF and o != 'stack': dev.append(i)
        elif o not in ('stack', 'arg'): odd.append((f, hex(ad), op, args, o))
st = V.get(SF, [])
g = [i for i, x in calls(st, Vr) if x == GF]
ok = False
if len(dev) == 1 and len(g) == 1 and re.match(r'str$', st[dev[0]][1]) and re.match(r'w\d+, \[x\d+', st[dev[0]][2]):
    b = next((i for i in range(g[0] + 1, len(st)) if st[i][1] in ('cbz', 'cbnz', 'tbz', 'tbnz') and re.match(r'w0,', st[i][2])), None)
    if b is not None and all(st[k][1] not in ('b', 'bl') for k in range(g[0] + 1, b)):
        tk, fl = sides(st, b); no, yes = (tk, fl) if st[b][1] in ('cbz', 'tbz') else (fl, tk)
        idx = {ad: k for k, (ad, _, _) in enumerate(st)}
        def reaches(i):
            seen, todo = set(), [i]
            while todo:
                k = todo.pop()
                if k is None or k in seen or k >= len(st): continue
                seen.add(k)
                if k == dev[0]: return True
                op = st[k][1]
                if op.startswith('ret') or op == 'brk': continue
                if op == 'b' or op.startswith('b.') or op in ('cbz', 'cbnz', 'tbz', 'tbnz'): todo.append(idx.get(target(st[k][2])))
                if op != 'b': todo.append(k + 1)
            return False
        ok = dev[0] > g[0] and reaches(yes) and not reaches(no)
report(ok and not odd, f'14 one device store, in {SF} behind the guard: {[st[i][1:] for i in dev]}; other stores through a loaded pointer: {odd[:5]}')
# The shared GCC vote words: one update call, in _thor_wcn_up_shared, unreachable once the accepted side of every guard answer is cut.
HF, UF = '_thor_wcn_up_shared', '_sm8550_gcc_update32'
who = sorted(f for f, ins in V.items() for _, x in calls(ins, Vr) if x == UF)
sh = V.get(HF, [])
idx = {ad: k for k, (ad, _, _) in enumerate(sh)}
cut, plain = set(), True
for i, x in calls(sh, Vr):
    if x != GF: continue
    b = next((k for k in range(i + 1, min(i + 4, len(sh))) if sh[k][1] in ('cbz', 'cbnz', 'tbz', 'tbnz') and sh[k][2].startswith('w0,')), None)
    if b is None: plain = False; continue
    tk, fl = sides(sh, b); cut.add((b, fl if sh[b][1] in ('cbz', 'tbz') else tk))
def arrives(cut):
    seen, todo = set(), [0]
    while todo:
        k = todo.pop()
        if k is None or k in seen or k >= len(sh): continue
        seen.add(k); op, args = sh[k][1], sh[k][2]
        if (op.startswith('bl') or op == 'b' and target(args) is None) and callee(sh[k][0], args, Vr) == UF: return True
        if op.startswith('ret') or op == 'brk' or op == 'b' and target(args) is None: continue
        nxt = [k + 1] if op != 'b' else []
        if op == 'b' or op.startswith('b.') or op in ('cbz', 'cbnz', 'tbz', 'tbnz'): nxt.append(idx.get(target(args)))
        todo += [n for n in nxt if (k, n) not in cut]
    return False
report(who == [HF] and plain and bool(cut) and arrives(set()) and not arrives(cut), f'14b shared vote words: {UF} called from {who}, only after the guard accepted: {bool(cut) and not arrives(cut)}')
IRQ = '_thor_wcn_msi_irq'
def first_args(f, i, regs):
    # the constants in regs at the call at i, from the straight code before it
    out = {}
    for _, op, x in reversed(V[f][max(0, i - 24):i]):
        if op.startswith(('bl', 'ret')) or op == 'b': break
        d = x.split(',')[0].strip(); n = d[1:]
        if op == 'mov' and f'w{n}' in regs and f'w{n}' not in out:
            m = re.match(r'[wx]\d+, #(-?\w+)$', x); out[f'w{n}'] = int(m[1], 0) if m else ('zr' if x.endswith('zr') else x)
        elif f'w{n}' in regs and d[:1] in 'wx' and f'w{n}' not in out: out[f'w{n}'] = f'{op} {x}'
    return {k: 0 if v == 'zr' else v for k, v in out.items()}
spi = [(f, x, first_args(f, i, ('w0', 'w1'))) for f, ins in V.items() for i, x in calls(ins, Vr) if x.startswith('_armcpu_spi_')]
att = [s for s in spi if s[1] == '_armcpu_spi_attach']
r = reach(V, Vr, IRQ)
far = sorted(x for x in r if not re.match(r'^(__ZL7msiTake\w*|_thor_wcn_up_(guard|store|read)|_thor_wcn_pcie_open|_armcpu_spi_mask|_sheng_wifi_thor_irq|_mach_absolute_time|_absolutetime_to_nanoseconds|'
                                          r'___stack_chk_fail|__ZL\w*(thor_wcn_(reg_at|reg_bits|phy_listed|reg_set|cfg_ok|msi_ack_ok|request_ok|rsc_store_ok|win_pcie|vote_data|shared_own))\w*|_bzero|_memset)$', x))
storers = sorted({f for f, ins in V.items() for _, x in calls(ins, Vr) if x == SF})
known = [f for f in storers if f == '_thor_wcn_cfg_write' or re.search(r'msiTake|\d(step|steps|request|vote|st)(E|R)', f)]
report(len(att) == 1 and att[0][2] == {'w0': 173, 'w1': 0} and len(spi) >= 3 and all(s[2].get('w0') == 173 for s in spi) and IRQ in V and not far and storers == known and any('msiTake' in f for f in storers),
       f'18 interrupt line: {[(s[0], s[1], s[2]) for s in spi]}; the handler reaches beyond the list: {far}; callers of {SF}: {storers}')
mapper = {f: [int(m[1], 16) for _, op, x in ins for m in [re.search(r'#(0x[0-9a-f]+)$', x)] if m and int(m[1], 16) & 0x101 == 0x101 and int(m[1], 16) < 0x10000]
          for f, ins in V.items() if any('IODeviceMemory9withRange' in x for _, x in calls(ins, Vr))}
n = sum('IODeviceMemory9withRange' in x for ins in V.values() for _, x in calls(ins, Vr))
report(n == 1 and list(mapper) == [named(V, 'mapWindow')] and set(mapper[named(V, 'mapWindow')]) <= {0x101, 0x1101} and mapper[named(V, 'mapWindow')], f'15 windows: {n} withRange, {mapper}')

DUMP = r'''
#include <stdio.h>
#include "ThorWcnUp.h"
int main() {
    for (const auto &w : thor_wcn_windows) printf("W %llx %x %u %u\n", (unsigned long long)w.phys, w.bytes, w.rw, w.level);
    const uint32_t bcm = 0x60000000u | 0xebeu << 14 | 0xebeu;
    for (unsigned s = 0; s < THOR_WCN_SETS; ++s)
        for (unsigned i = 0; i < THOR_WCN_NVOTE; ++i)
            printf("V %u %s %x %x %d\n", s, thor_wcn_res_name[thor_wcn_votes[i].res], thor_wcn_res_addr[thor_wcn_votes[i].res] + thor_wcn_votes[i].off, thor_wcn_vote_data(i, s, bcm), thor_wcn_votes[i].needs);
    for (unsigned i = 0; i < THOR_WCN_NREGS; ++i) {
        const thor_wcn_step e = thor_wcn_reg_at(i);
        printf("S %u L%u %llx clear=%x set=%x save=%d back=%d need=%d check=%u\n", i, e.level, (unsigned long long)thor_wcn_windows[e.win].phys + e.off, e.clear, e.set,
               e.save == THOR_WCN_NOSV ? -1 : e.save, e.back == THOR_WCN_NOSV ? -1 : e.back, e.need, e.check);
    }
    for (unsigned w = 0; w < THOR_WCN_NWIN; ++w)
        for (uint32_t off = 0; w != THOR_WCN_W_DB && w != THOR_WCN_W_RSC && off < thor_wcn_windows[w].bytes; off += 4)
            if (thor_wcn_reg_bits(w, off)) printf("B %llx %x\n", (unsigned long long)thor_wcn_windows[w].phys + off, thor_wcn_reg_bits(w, off));
    // The driver's own configuration stores: from which word to which, over every offset and a walking bit, with capabilities at 0x70 and 0x50.
    // G: the 32-bit MSI layout (the Thor's endpoint), H: the 64-bit one.
    thor_wcn_up u = {}; u.cap = 0x70; u.msi = 0x50;
    for (int wide = 0; wide < 2; ++wide) for (uint32_t off = 0; off < 0x1000; off += 4) {
        u.msi64 = wide != 0;
        uint32_t may = 0;
        for (unsigned b = 0; b < 32; ++b) if (thor_wcn_cfg_ok(&u, off, 0, 1u << b)) may |= 1u << b;
        if (may || thor_wcn_cfg_ok(&u, off, 0, 0) || thor_wcn_cfg_ok(&u, off, 0, 0x10000000u)) printf("%c %x %x %d %d\n", wide ? 'H' : 'G', off, may, thor_wcn_cfg_ok(&u, off, 0, 0), thor_wcn_cfg_ok(&u, off, 0, 0x10000000u));
    }
    // The interrupt handler's store: status bits it may write when all, some and none are set; before the receiver is on; after an undo began.
    thor_wcn_up q = {};
    for (unsigned k = 0; k < 5; ++k) {
        q.up = k == 3 ? THOR_WCN_S_MSI_ON : THOR_WCN_NUP; q.down = k == 4 ? THOR_WCN_NUP : 0;
        const uint32_t live = k == 1 ? 5u : k == 2 ? 0u : ~0u; uint32_t may = 0;
        for (unsigned b = 0; b < 32; ++b) if (thor_wcn_msi_ack_ok(&q, live, 1u << b)) may |= 1u << b;
        printf("M %x %x %d\n", live, may, thor_wcn_msi_ack_ok(&q, live, 0));
    }
    printf("I %u %x\n", THOR_WCN_MSI_INTID, THOR_WCN_MSI_STATUS);
    for (const auto &b : thor_wcn_branches) printf("C %llx\n", (unsigned long long)thor_wcn_windows[b.win].phys + b.off);
    unsigned lo = 0, n = 0; uint32_t at = 0;
    for (uint32_t a = 0x30000; a < 0x60000; a += 4) {
        n = 0;
        for (uint32_t v = 0; v < 4096; ++v) if (thor_wcn_request_ok(thor_wcn_res_addr, bcm, a, v)) {if (!n) {lo = v; at = a;} ++n;}
        if (n) printf("R %x %u %u\n", at, lo, n);
        if (thor_wcn_request_ok(thor_wcn_res_addr, bcm, a, bcm)) printf("R %x bcm\n", a);
    }
}
'''
# physical address, bytes, writable from level (0 never), mapped from level
WINDOWS = ['17a20000 10000 2 2', '81c60000 20000 0 2', '152000 1000 3 3', '16b000 1000 3 3', '16c000 1000 3 3', '110000 1000 0 3', '1fd5000 1000 3 3', '1c00000 2000 4 3',
           'f150000 1000 4 4', 'f15e000 1000 4 4', 'f15f000 1000 4 4', '1c06000 2000 4 4', '60000000 1000 4 4', '60001000 1000 4 4', '60100000 1000 5 4', '60400000 200000 6 5', '1c02000 1000 5 5']
# Register steps in order: level, address, bits cleared, bits set, slot saved, slot put back, up step it undoes (-1: an up step), read back.
ALL = 0xffffffff
STEPS = [(3, 0x152020, 9, 0, 0, -1, -1, 1), (3, 0x16b078, ALL, 0, 1, -1, -1, 1), (3, 0x16b074, 0, 1, -1, -1, -1, 0), (3, 0x16b05c, ALL, 0x605, 2, -1, -1, 1),
         (3, 0x16b058, 0, 1, -1, -1, -1, 0), (3, 0x16b070, 3, 2, 3, -1, -1, 1), (3, 0x152008, 0, 0x7f, 4, -1, -1, 1), (3, 0x152000, 0, 0x481000, 5, -1, -1, 1),
         (3, 0x1fd5100, 0, 1, 6, -1, -1, 1), (3, 0x16b000, 0, 1, -1, -1, -1, 1), (3, 0x16b000, 1, 0, -1, -1, -1, 1), (3, 0x16c01c, 0, 1, -1, -1, -1, 1), (3, 0x16c01c, 1, 0, -1, -1, -1, 1)]
# Level 4. The PHY tables are Linux v6.12's sm8550_qmp_gen3x2_pcie_*_tbl with the block offsets added.
SERDES = [
    (0xc0, 0x01), (0xcc, 0x62), (0xd0, 0x02), (0x60, 0xf8), (0x64, 0x01), (0x0, 0x93), (0x4, 0x01), (0xe0, 0x90), (0xe4, 0x82), (0xf4, 0x07), (0x70, 0x02),
    (0x10, 0x02), (0x74, 0x16), (0x14, 0x16), (0x78, 0x36), (0x18, 0x36), (0x110, 0x08), (0xbc, 0x0a), (0x120, 0x42), (0x80, 0x04), (0x84, 0x0d), (0x20, 0x0a),
    (0x24, 0x1a), (0x88, 0x41), (0x28, 0x34), (0x90, 0xab), (0x94, 0xaa), (0x98, 0x01), (0x30, 0x55), (0x34, 0x55), (0x38, 0x01), (0x140, 0x14), (0x164, 0x34),
    (0x3c, 0x01), (0x1c, 0x04), (0x174, 0x16), (0x1bc, 0x0f), (0x170, 0xa0)]
TX = [(0xe84, 0x15), (0xe90, 0x3f), (0xee4, 0x02), (0xe40, 0x06), (0xe3c, 0x18)]
RX = [
    (0x11a4, 0x38), (0x10dc, 0x11), (0x1160, 0xbf), (0x1164, 0xbf), (0x1168, 0xb7), (0x116c, 0xea), (0x115c, 0x3f), (0x1174, 0x5c), (0x1178, 0x9c), (0x117c, 0x1a), (0x1180, 0x89),
    (0x1170, 0xdc), (0x1188, 0x94), (0x118c, 0x5b), (0x1190, 0x1a), (0x1194, 0x89), (0x10cc, 0x00), (0x1008, 0x09), (0x1014, 0x05), (0x104c, 0x08), (0x1050, 0x08), (0x10d8, 0x0f),
    (0x1118, 0x1c), (0x10f8, 0x07), (0x11f8, 0x08)]
PCS = [(0x2dc, 0x05), (0x388, 0x77), (0x398, 0x0b), (0x3e0, 0x0f), (0x3d0, 0x8c),
    (0x6a4, 0x1e), (0x6f4, 0x27), (0x60c, 0x1d), (0x614, 0x07), (0x620, 0xc1), (0x694, 0x00)]
F, D, A, P, PIN = 0x1c00000, 0x60000000, 0x60001000, 0x1c06000, 0x3ff
TABLES = SERDES + [(o + l, v) for t in (TX, RX) for o, v in t for l in (0, 0x800)] + PCS
STEPS += [(4, 0xf15e004, 2, 0, -1, -1, -1, 1), (4, 0xf15e000, PIN, 0x201, 7, -1, -1, 1), (4, 0xf15f000, PIN, 7, 8, -1, -1, 1), (4, 0xf150004, 2, 0, -1, -1, -1, 1),
          (4, 0xf150000, PIN, 0x2c1, 9, -1, -1, 1), (4, 0xf150004, 0, 2, -1, -1, -1, 1)]
STEPS += [(4, ad, c, v, -1, -1, -1, 2) for ad, c, v in [
    (F + 0x1000, ALL, 4), (F + 0x40, 1, 0), (F + 0x350, ALL, D), (F + 0x354, ALL, 0), (F + 0x634, ALL, A), (F + 0x638, ALL, 0), (F + 0x358, ALL, 0), (F + 0x35c, ALL, 0x80000000),
    (F, 1 << 29, 0), (F + 0x174, 0, 16), (F + 0x20, 32, 0), (F + 0x1a8, 0, 1 << 31), (P + 0x240, 0, 3)] + [(P + o, ALL, v) for o, v in TABLES]]
STEPS += [(4, 0x16b070, 3, 0, -1, -1, -1, 1)] + [(4, ad, c, v, -1, -1, -1, 2) for ad, c, v in [(P + 0x200, 1, 0), (P + 0x244, 0, 3), (D + 0x18, 0xffffff, 0x10100), (D + 4, 0, 2)]]
STEPS += [(4, 0xf15e004, 0, 2, -1, -1, -1, 1)] + [(4, ad, c, v, -1, -1, -1, 2) for ad, c, v in [(F + 0x1b0, 0, 256), (A + 8, ALL, 0x60100000), (A + 12, ALL, 0), (A + 16, ALL, 0x601fffff),
    (A + 32, ALL, 0), (A + 20, ALL, 1 << 24), (A + 24, ALL, 0), (A, ALL, 4), (A + 4, ALL, 1 << 31)]]
# Level 5: requester table (0x100 at CRC-8 0x15 gives stream offset 1), its bypass off, root port memory window, iATU region 1, BAR0. No bus master.
C, T = 0x60100000, 0x1c02000
STEPS += [(5, T + 4 * i, ALL, 0x01000100 if i == 0x15 else 0, -1, -1, -1, 1) for i in range(256)] + [(5, T + 0xc00, 1, 0, 10, -1, -1, 1), (5, D + 0x20, ALL, 0x63f06030, -1, -1, -1, 1)]
STEPS += [(5, A + 0x200 + o, ALL, v, -1, -1, -1, 2) for o, v in [(8, 0x60300000), (12, 0), (16, 0x63ffffff), (32, 0), (20, 0x60300000), (24, 0), (0, 0), (4, 1 << 31)]]
STEPS += [(5, C + 0x10, ALL, ALL, -1, -1, -1, 0), (5, C + 0x10, ALL, 0x60400004, -1, -1, -1, 1), (5, C + 0x14, ALL, 0, -1, -1, -1, 1), (5, C + 4, 0, 2, -1, -1, -1, 1)]
STEPS += [(6, D + 4, 0, 4, -1, -1, -1, 1), (6, C + 4, 0, 4, -1, -1, -1, 1)]     # bus masters: root port, endpoint
# T72a: the root port's MSI receiver: the address the endpoint writes to, no vector masked, 16 on; undone first.
STEPS += [(6, D + o, ALL, v, -1, -1, -1, 1) for o, v in ((0x820, 0x10000000), (0x824, 0), (0x82c, 0), (0x828, 0xffff))]
UNDO6 = [(6, D + 0x828, ALL, 0, -1, -1, 431, 1), (6, C + 4, 4, 0, -1, -1, 427, 1), (6, D + 4, 4, 0, -1, -1, 426, 1), (6, 0xf15e004, 2, 0, -1, -1, 426, 1)]
UNDO5 = [(5, A + 0x204, 1 << 31, 0, -1, -1, 421, 2), (5, T + 0xc00, 1, 0, -1, 10, 412, 2)]
UNDO4 = [(4, A + 4, 1 << 31, 0, -1, -1, 155, 2), (4, F + 0x1b0, 256, 0, -1, -1, 147, 2), (4, 0xf15e004, 2, 0, -1, -1, 146, 1), (4, 0x16b070, 3, 2, -1, -1, 141, 1),
         (4, P + 0x200, 0, 1, -1, -1, 142, 2), (4, P + 0x244, 3, 0, -1, -1, 143, 2), (4, P + 0x240, 3, 0, -1, -1, 31, 2), (4, 0x16b000, 0, 1, -1, -1, 19, 1), (4, 0x16b000, 1, 0, -1, -1, 19, 1),
         (4, 0x16c01c, 0, 1, -1, -1, 31, 1), (4, 0x16c01c, 1, 0, -1, -1, 31, 1), (4, 0xf150004, 2, 0, -1, -1, 18, 1), (4, 0xf150000, PIN, 0, -1, 9, 17, 1),
         (4, 0xf15f000, PIN, 0, -1, 8, 15, 1), (4, 0xf15e000, PIN, 0, -1, 7, 14, 1)]
UNDO = [(3, 0x16c01c, 1, 0, -1, -1, 11, 1), (3, 0x16b000, 1, 0, -1, -1, 9, 1), (3, 0x1fd5100, 1, 0, -1, 6, 8, 1), (3, 0x152000, 0x481000, 0, -1, 5, 7, 1), (3, 0x152008, 0x7f, 0, -1, 4, 6, 1),
        (3, 0x16b070, 3, 0, -1, 3, 5, 1), (3, 0x16b05c, ALL, 0, -1, 2, 3, 1), (3, 0x16b058, 0, 1, -1, -1, 3, 0), (3, 0x16b078, ALL, 0, -1, 1, 1, 1), (3, 0x16b074, 0, 1, -1, -1, 1, 0),
        (3, 0x152020, 9, 0, -1, 0, 0, 1)]
# Bits that may change, per register; nothing else in any window.
BITS = [(0x152000, 0x481000), (0x152008, 0x7f), (0x152020, 9), (0x16b000, 1), (0x16b058, 1), (0x16b05c, ALL), (0x16b070, 3), (0x16b074, 1), (0x16b078, ALL), (0x16c01c, 1), (0x1fd5100, 1)]
BITS += [(F, 1 << 29), (F + 0x20, 32), (F + 0x40, 1), (F + 0x174, 16), (F + 0x1a8, 1 << 31), (F + 0x1b0, 256)] + [(F + o, ALL) for o in (0x350, 0x354, 0x358, 0x35c, 0x634, 0x638, 0x1000)]
BITS += [(0xf150000, PIN), (0xf150004, 2), (0xf15e000, PIN), (0xf15e004, 2), (0xf15f000, PIN)]
BITS += sorted([(P + o, ALL) for o, _ in TABLES] + [(P + 0x200, 1), (P + 0x240, 3), (P + 0x244, 3)])
BITS += [(D + 4, 6), (D + 0x18, 0xffffff), (D + 0x20, ALL)] + [(D + o, ALL) for o in (0x820, 0x824, 0x828, 0x82c)] + [(A + r + o, ALL) for r in (0, 0x200) for o in (0, 4, 8, 12, 16, 20, 24, 32)]
BITS += [(C + 4, 6), (C + 0x10, ALL), (C + 0x14, ALL)] + [(T + 4 * i, ALL) for i in range(256)] + [(T + 0xc00, 1)]
BRANCHES = [0x16b020, 0x16b02c, 0x16b038, 0x16b03c, 0x16b048, 0x16b01c, 0x110030, 0x11003c, 0x11004c, 0x16b054]
def votes(s5g, s2g):
    return [('ldob15', 0x40b08, 7, -1), ('ldob15', 0x40b00, 1800, -1), ('ldob15', 0x40b04, 1, -1), ('smpg5', 0x44008, 7, -1), ('smpg5', 0x44000, s5g, -1), ('smpg5', 0x44004, 1, -1),
            ('smpg2', 0x40408, 7, -1), ('smpg2', 0x40400, s2g, -1), ('smpg2', 0x40404, 1, -1), ('SN7', 0x5002c, 0x63af8ebe, -1), ('smpg2', 0x40404, 0, 8), ('smpg5', 0x44004, 0, 5)]
WANT = [f'W {w}' for w in WINDOWS] + [f'V {s} {n} {ad:x} {v:x} {k}' for s, mv in enumerate(((500, 800), (852, 852), (1000, 980))) for n, ad, v, k in votes(*mv)] + \
       [f'S {i} L{l} {ad:x} clear={c:x} set={v:x} save={sv} back={bk} need={nd} check={ck}' for i, (l, ad, c, v, sv, bk, nd, ck) in enumerate(STEPS + UNDO6 + UNDO5 + UNDO4 + UNDO)] + \
       [f'B {ad:x} {b:x}' for ad, b in BITS] + [f'{k} {x}' for k, l in (('G', []), ('H', ['5c 0 1 0'])) for x in ['50 710000 1 0', '54 10000000 0 1', '58 0 1 0', *l, '78 7000 1 0', '80 3 1 0']] + ['M ffffffff ffff 0', 'M 5 5 0', 'M 0 0 0', 'M ffffffff 0 0', 'M ffffffff 0 0', 'I 173 830'] + [f'C {ad:x}' for ad in BRANCHES] + \
       ['R 40400 800 201', 'R 40404 0 2', 'R 40408 7 1', 'R 40b00 1800 1', 'R 40b04 1 1', 'R 40b08 7 1', 'R 44000 500 505', 'R 44004 0 2', 'R 44008 7 1', 'R 5002c bcm']
with tempfile.TemporaryDirectory() as tmp:
    (Path(tmp) / 'd.cpp').write_text(DUMP)
    c = subprocess.run([a.cxx, '-std=c++17', '-I', str(pkg), str(Path(tmp) / 'd.cpp'), '-o', str(Path(tmp) / 'd')], capture_output=True, text=True)
    got = subprocess.run([str(Path(tmp) / 'd')], capture_output=True, text=True).stdout.splitlines() if not c.returncode else [c.stderr[-300:]]
diff = [x for x in got if x not in WANT][:4] + ['missing: ' + x for x in WANT if x not in got][:4]
report(got == WANT, f'16 ThorWcnUp.h prints the {len(WANT)} approved lines; different: {diff}')
up = strip((pkg / 'ThorWcnUp.cpp').read_text())
body = up[up.find('extern "C" {'):]
lit = re.findall(r'\b0x[0-9a-fA-F]{5,}', body)          # no \b at the end: a u suffix follows
report(not lit and not re.search(r'\bswitch\b', body) and body.count('THOR_WCN_POKE(') == 1 and body.count('THOR_WCN_PEEK(') == 1 and body.count('volatile uint32_t *>') == 1 and
       body.count('sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(u->win[THOR_WCN_W_VOTE].va + off), clear, set)') == 1 and not re.search(r'native_thor_btm\[[^\]]*\]\s*[-+|&^]?=[^=]', body), f'17 ThorWcnUp.cpp: address literals {lit}, one POKE, one PEEK')

# ---- ThorWcnClk.o ----
CLK = r'''
#include <initializer_list>
#include <stdio.h>
#include "ThorWcnClk.h"
int main() {
    const unsigned idents[6][2] = {{0x10, 0x12}, {0x10, 0x10}, {0x10, 0x11}, {0x10, 0x13}, {0x11, 0x12}, {0x110, 0x12}};
    for (unsigned ppid = 0; ppid < 4096; ++ppid) for (unsigned own = 0; own < 8; ++own) {
        const bool near = ppid == 0x0ba;
        for (const auto &id : idents) for (unsigned i = 0; i < 8; ++i) for (unsigned live = 0; live < (near ? 0x120u : 1u); ++live)
            for (unsigned off = 0; off < (near && !own ? 256u : 1u); ++off) for (unsigned op = 0; op < 4; ++op) for (unsigned len = 0; len < 2; ++len) {
                const unsigned o = near && !own ? off : i < THOR_WCN_CLK_N ? thor_wcn_clk_steps[i].off : 0, v0 = i < THOR_WCN_CLK_N ? thor_wcn_clk_steps[i].value : 0;
                for (unsigned v : {v0, v0 ^ 1u, v0 | 0x100u, 0u, 0x80u, 0xffu}) if (thor_wcn_clk_write_ok(575, 768, ppid << 8, own, id[0], id[1], i, live, op << 27 | o << 4 | len, v))
                    printf("%x %u %x/%x live=%x %x=%x op=%u len=%u\n", ppid, own, id[0], id[1], live, o, v, op, len);
            }
        for (unsigned off = 0; !own && off < 0x200; ++off) if (thor_wcn_clk_read_ok(575, 768, ppid << 8, off)) printf("r %x %x\n", ppid, off);
    }
    printf("apid %d%d%d%d\n", thor_wcn_clk_apid_ok(768, 768, 0xba00, 0), thor_wcn_clk_apid_ok(1, 1025, 0xba00, 0), thor_wcn_clk_read_ok(768, 768, 0xba00, 4), thor_wcn_clk_apid_ok(767, 768, 0xba00, 0));
}
'''
FIVE = [(0x42, 5, 4), (0x41, 0, 0), (0x44, 2, 0), (0x40, 1, 0), (0x46, 0x80, 0x80)]     # register, value, W1's value on the Thor
has = (pkg / 'ThorWcnClk.cpp').exists()
report(has == bool(a.clk), f'19a ThorWcnClk: in this tree: {has}, object given: {bool(a.clk)}')
if has and a.clk:
    C, Cr = load(a.clk)
    ok_sym = re.compile(r'^(_IODelay|_IOSleep|__ZN14IODeviceMemory9withRangeEyy|___stack_chk_(fail|guard)|_bzero|_memset|_thor_fan_arb_phys|_thor_spmi_(un)?lock|_thor_wcn_sleep_clock|__ZN12thor_wcn_clk\w+|'
                        r'__ZL18thor_wcn_clk_steps|l_\S+|lCPI\S+|ltmp\d+|\d+ \(\S+\)|__(TEXT)\S*)$')
    bad = sorted(s for s in syms(C, Cr) if not ok_sym.match(s))
    sec = subprocess.run([a.objdump, '--macho', '--private-headers', a.clk], capture_output=True, text=True).stdout
    data = re.findall(r'sectname (\S+)\n\s+segname __DATA\w*\n', sec)
    const = [(f, hex(ad), hex(v)) for f, ins in C.items() for ad, v in constants(ins) if device(v) and v != 0x8000000]
    who = lambda n: sorted({f for f, ins in C.items() for _, x in calls(ins, Cr) if n in x})
    phys, wr, maps = who('_thor_fan_arb_phys'), who('clkWrite'), who('withRange')
    rd_f, wr_f, map_f, run_f = (named(C, 'clk_7clkRead') or named(C, 'clkRead'), named(C, 'clkWrite'), named(C, 'clkMap'), named(C, 'clkRun'))
    got = {}
    for f in (rd_f, wr_f):
        if f: st, probs, locks = flow(f, C, Cr); got[f] = (sorted(set(re.sub(r'^str w\d+, \[x\d+', 'str [', s) for s in st.values())), probs, len(locks))
    lockers = sorted({f for f, ins in C.items() for _, x in calls(ins, Cr) if '_thor_spmi_' in x})
    # As check 14: outside the two command functions a store goes to the stack or to an address that is plainly an argument (the record, at, Pin).
    stray = [(f, hex(ad), op, args, o) for f, ins in C.items() for i, (ad, op, args) in enumerate(ins)
             if re.match(r'(st(?!g)|swp|cas|ld(add|set|clr|eor|smax|umax|smin|umin|xr|axr))', op) and '[' in args
             for o in [origin(ins, i, re.search(r'\[(\w+)', args)[1])] if o not in ('stack', 'arg') and f not in (rd_f, wr_f)]
    ok = not bad and not data and not stray and 'sectname __text' in sec and not const and None not in (rd_f, wr_f, map_f, run_f) and phys == [map_f] and maps == [map_f] and wr == [run_f] and lockers == sorted([rd_f, wr_f]) and \
         got[rd_f][0] == ['str []'] and not got[rd_f][1] and got[wr_f][0] == ['str [, #0x10]', 'str []'] and not got[wr_f][1] and got[wr_f][2] == 1
    report(ok, f'19 ThorWcnClk.o: refused symbols {bad}, data sections {data}, device constants {const}; arbiter windows in {phys}; writer called from {wr}; stores {got}; other stores through a loaded pointer: {stray[:3]}')
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / 'c.cpp').write_text(CLK)
        c = subprocess.run([a.cxx, '-std=c++17', '-O2', '-I', str(pkg), str(Path(tmp) / 'c.cpp'), '-o', str(Path(tmp) / 'c')], capture_output=True, text=True)
        got = subprocess.run([str(Path(tmp) / 'c')], capture_output=True, text=True).stdout.splitlines() if not c.returncode else [c.stderr[-300:]]
    # Where the value is also one of the tried bytes (0, 0x80) the line comes twice.
    want = {f'ba 0 10/12 live={live:x} {off:x}={v:x} op=0 len=0' for off, v, w1 in FIVE for live in (v, w1)} | {f'r ba {o:x}' for o in (4, 5, 0x40, 0x41, 0x42, 0x44, 0x46)} | {'apid 0001'}
    report(set(got) == want, f'20 ThorWcnClk.h admits {len(set(got))} of the {len(want)} approved lines; different: {sorted(set(got) ^ want)[:4]}')
    ch, cc = strip((pkg / 'ThorWcnClk.h').read_text()), strip((pkg / 'ThorWcnClk.cpp').read_text())
    wb = cc[cc.find('int clkWrite('):]; wb = wb[:wb.find('\n}')]
    order = [wb.find(x) for x in ('\n    if (!thor_wcn_clk_write_ok(p.apid, p.apids, word(', 'return THOR_SPMI_RC_REFUSED;\n    Io io', 'thor_spmi_write_once(')]
    call = 'if (ok && level >= 6u && w[TWC_ARG] && thor_wcn_sleep_clock(w)) ok = fail(u, 6, THOR_WCN_E_W32K, w[TWC_WHY]);\n    if (ok && level >= 4u) {ok = link(u);'
    others = [f for f in ('ThorWcn.cpp', 'ThorWcnUp.cpp', 'WifiProbe.cpp', 'BluetoothProbe.cpp') if 'thor_spmi_write_once' in strip((pkg / f).read_text())]
    ok = cc.count('thor_spmi_write_once(') == 1 and -1 not in order and order == sorted(order) and 'thor_spmi_read_once' not in cc and cc.count('thor_spmi_read_verified(') == 1 and \
         cc.count('kIOMapReadOnly') == 1 and cc.count('Io io = {') == 2 and cc.count('volatile uint32_t *ch;') == 1 and cc.count('ch[') == 4 and up.count('thor_wcn_sleep_clock(w)') == 1 and call in up and not others and \
         cpp.count('w[TWC_ARG] = PE_parse_boot_argn("w32k", &clk, sizeof clk) && clk == 1u ? 1u : 0u;') == 1 and 'OP_WRITEL' in ch
    report(ok, f'21 sources: one guarded write in clkWrite, one call before level 4 with w32k=1; other writers: {others}')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
