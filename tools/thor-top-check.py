#!/usr/bin/env python3
"""kern.thor_top_fence_ms / kern.thor_top: the top display's fence wait touches memory only and is on (40 ms) at boot. kern.thor_top_flush /
thor_top_time / thor_top_reset: the cache flush before the copy (0 = whole allocation at boot) and the frame timeline. kern.thor_top_gpu /
thor_top_gpu_stat: the GPU turn (0 at boot). Fails closed. Blocking step of gate5.

On ThorTop.o (llvm-objdump --macho -d -r):
  1. no system instruction, no MMIO-window immediate; every relocated external symbol is on the allow-list;
On NativeLegacyDisplay.o:
  2. startTopWait, captureTop, takeTop, readyTop and cancelTop are out of line and hold no system instruction, no MMIO-window immediate and no
     call to a device, cache, mapping, console, scanout or sleep function; the hook to the board is imported;
On the sources:
  3. ThorTop.cpp / ThorTop.h: no device identifier, lock, sleep or cache call, no other boot argument; one read-write sysctl for root and one
     read-only one, OID2 with oid_descr and oid_version; the limit is stored by thor_top_lim_set alone (0..250 ms), which the probe calls once with
     THOR_TOP_LIM_BOOT = 40 before the record is published;
  4. the driver's block: no register, cache, mapping, sleep or lock call, only the two fence values are asked of the GPU driver; every wait ends
     through the one-shot timer;
  5. the flush and the timeline: kickOnce looks at the fence, maps, flushes (mode 0: the one call it always made), then turns; the split posts, waits
     and takes back through native_legacy_rot_handoff_run only; no dc instruction in the driver, only flush_dcache64; the switch is 0 at boot, 0..2.
     On NativeLegacyDisplay.o: no dc/ic/tlbi/msr in topFlush, topTimeKick and topArrive, and they call no device, mapping or sleep function;
  6. the GPU turn: off at boot, one writer, refused without the hand-off service; frames are held back before anything else looks at them and offered
     after the fence and before the map; the CPU paints only after the GPU's fences; the presenter gives a turned frame to a client that can turn only.
     On NativeLegacyDisplay.o: only paintTurn maps, flushes or asks for the console;
  7. the pacing: kern.thor_top_pace is read only; kern.thor_top_grid is 0 at boot, 0 and 1 only. The driver's block stamps and changes one number, the
     time in the swap info, never to a later one; the relbuf time, the tick's timer and the retirement are as before. On NativeLegacyDisplay.o: topTick
     and topReport call no device, cache, mapping, sleep or timer function. Mach times are converted to counter ticks before the board sees them.
  thor-top-check.py --objdump llvm-objdump THORTOP_O NATIVELEGACYDISPLAY_O PACKAGE_DIR GOP_DIR      (--source-only PACKAGE_DIR GOP_DIR: 3 and 4)"""
import argparse, pathlib, re, subprocess
p = argparse.ArgumentParser(); p.add_argument('--objdump', default='llvm-objdump'); p.add_argument('--source-only', action='store_true'); p.add_argument('paths', nargs='+')
a = p.parse_args()
if len(a.paths) != (2 if a.source_only else 4):
    raise SystemExit('usage: THORTOP_O NATIVELEGACYDISPLAY_O PACKAGE_DIR GOP_DIR | --source-only PACKAGE_DIR GOP_DIR')
fails = 0


def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')


def disasm(path):
    d = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', path], capture_output=True, text=True)
    if d.returncode:
        raise SystemExit(f'objdump failed on {path}: {d.stderr[-400:]}')
    funcs, relocs, cur, rel = {}, {}, None, False
    for line in d.stdout.splitlines():
        if line.startswith('Relocation information'):
            rel = True
        elif rel:
            m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
            if m and m.group(4) != 'ADDEND': relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
        elif m := re.match(r'^([_A-Za-z$.][\w$.]*):$', line):
            cur = funcs.setdefault(m.group(1), [])
        elif (m := re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)) and cur is not None:
            cur.append((int(m.group(1), 16), m.group(2), m.group(3)))
    return funcs, relocs


def names(relocs, keep=None):
    out = set()
    for at, syms in relocs.items():
        if keep is None or at in keep:
            for s in syms:
                m = re.match(r'^l_(\w+)\$auth_ptr\$', s); out.add('_' + m.group(1) if m else s)
    return {s for s in out if not re.match(r'^(ltmp\d+|l_\.str(\.\d+)?|lCPI\d+_\d+|l_\w*|\d+ \(.*\)|\(__\w+,__\w+\))$', s)}


SYS = ('msr', 'mrs', 'dc', 'ic', 'at', 'tlbi', 'sys', 'sysl', 'smc', 'hvc')
# As thor-shot-no-access.py
IMM = re.compile(r'#0x(c[4-8][0-9a-f]|ae[0-9a-f]|af[0-9a-f]|f1[0-9a-f]|150[0-9a-f]|17a[0-9a-f]|3d[0-9a-f]|1[0-2]), lsl #16\b|'
                 r'#0x(c[4-8][0-9a-f]{5}|ae[0-9a-f]{5}|af[0-9a-f]{5}|f1[0-9a-f]{5}|150[0-9a-f]{5}|17a[0-9a-f]{5}|3d[0-9a-f]{5}|1[0-2][0-9a-f]{4})\b')


def dirty(insns):
    return [(o, x) for _, o, x in insns if o in SYS or o in ('mov', 'movz', 'movk', 'movn') and IMM.search(x)][:4]


DENY = re.compile(r'IODeviceMemory|MemoryDescriptor|MemoryMap|mapDevice|withPhysical|withAddressRange|ml_io|ml_phys|pmap|dcache|PE_current_console|prepare_scanout|gpu_offer|_dpu_|'
                  r'spmi|pmic|rpmh|tlmm|thor_fan|IOSleep|IODelay|IOLock|lck_|assert_wait|thread_block|panic|surface_fence|4flip|12directToBoot|8gpuWrote', re.I)
if not a.source_only:
    funcs, relocs = disasm(a.paths[0])
    insns = [i for f in funcs.values() for i in f]
    ALLOW = {'_' + s for s in ('PE_parse_boot_argn absolutetime_to_nanoseconds mach_absolute_time IOMalloc_internal KHEAP_DEFAULT bzero memset memcpy __stack_chk_fail __stack_chk_guard '
                               'snprintf sysctl_handle_int sysctl_register_oid sysctl__kern_children thor_top_probe native_legacy_top_observed native_gop_gpu_turn_state').split()}
    ext = {s for s in names(relocs) if not re.match(r'^(__ZN12_GLOBAL__N_1\w*|__ZZN12_GLOBAL__N_1(11count|10time|7gpuStat|12gpuStat|13gpuStat|10pace)Sysctl\w+|__ZZN12_GLOBAL__N_18paceListE\w+|__ZZ14thor_top_probeE\w+)$', s)}
    report(len(insns) > 100 and {'_sysctl_register_oid', '_sysctl_handle_int'} <= ext, f'1a {a.paths[0]}: {len(insns)} instructions')
    report(not dirty(insns), f'1b no system instruction, no window immediate: {dirty(insns)}')
    report(not ext - ALLOW, f'1c symbols all allow-listed; refused: {sorted(ext - ALLOW)}')
    funcs, relocs = disasm(a.paths[1])
    for n in ('12startTopWait', '10captureTop', '7takeTop', '8readyTop', '9cancelTop'):
        f = [x for x in funcs if x.startswith('__ZN19NativeLegacyDisplay' + n)]
        body = funcs[f[0]] if len(f) == 1 else []
        bad = sorted(s for s in names(relocs, {at for at, _, _ in body}) if DENY.search(s))
        report(len(body) > 10 and not dirty(body) and not bad, f'2 {n}: {len(body)} instructions, memory only: {dirty(body)} {bad}')
    report('_native_legacy_top_observed' in names(relocs), '2 the hook to the board is imported')
    DEV = re.compile(DENY.pattern.replace('dcache|', '').replace('|assert_wait|thread_block', ''), re.I)
    for n in ('8topFlushE', '11topTimeKick', '9topArrive'):
        f = [x for x in funcs if x.startswith('__ZN19NativeLegacyDisplay' + n)]
        body = funcs[f[0]] if len(f) == 1 else []
        used = names(relocs, {at for at, _, _ in body})
        bad = sorted(s for s in used if DEV.search(s)) + [(o, x) for o, x in dirty(body) if o != 'mrs' or not re.search(r'CNTPCT_EL0|CNTFRQ_EL0|CTR_EL0|MPIDR_EL1|TPIDR_EL1', x, re.I)]
        report(len(body) > 10 and not bad and ('_flush_dcache64' in used) == (n == '8topFlushE'), f'5 {n}: {len(body)} instructions: {bad}')
    for n in ('9startTurn', '9turnHolds', '11offerTurned', '8turnDone', '8tickTurn', '9paintTurn'):
        f = [x for x in funcs if x.startswith('__ZN19NativeLegacyDisplay' + n)]
        body = funcs[f[0]] if len(f) == 1 else []
        used = names(relocs, {at for at, _, _ in body})
        ok = {'11offerTurned': '_native_legacy_gpu_offer', '9paintTurn': '_flush_dcache64 _PE_current_console _native_legacy_prepare_scanout __ZN11IOMemoryMap18getPhysicalAddressEv'}.get(n, '').split()
        bad = sorted(s for s in used if DENY.search(s) and s not in ok) + [(o, x) for o, x in dirty(body) if o != 'mrs' or not re.search(r'CNTPCT_EL0|CNTFRQ_EL0|CTR_EL0|MPIDR_EL1|TPIDR_EL1', x, re.I)]
        report(len(body) > 10 and not bad and set(ok) <= used, f'6 {n}: {len(body)} instructions: {bad}')
    for n in ('7topTick', '9topReport'):
        f = [x for x in funcs if x.startswith('__ZN19NativeLegacyDisplay' + n)]
        body = funcs[f[0]] if len(f) == 1 else []
        bad = sorted(s for s in names(relocs, {at for at, _, _ in body}) if DENY.search(s) or re.search('wakeAt|setTimeout', s)) + [(o, x) for o, x in dirty(body) if o != 'mrs' or not re.search(r'CNTPCT_EL0|CNTFRQ_EL0', x, re.I)]
        report(len(body) > 10 and not bad, f'7 {n}: {len(body)} instructions: {bad}')
    dc = [(o, x) for f in funcs.values() for _, o, x in f if o in ('dc', 'ic', 'tlbi', 'sys', 'sysl')]
    report(not dc, f'5 no cache instruction of its own in the driver: {dc[:4]}')

strip = lambda s: re.sub(r'//[^\n]*', '', s)
pkg, gop = (pathlib.Path(x) for x in a.paths[-2:])
cpp, head, top = strip((pkg / 'ThorTop.cpp').read_text()), strip((pkg / 'ThorTop.h').read_text()) + strip((pkg / 'ThorTopTime.h').read_text()) + strip((pkg / 'ThorTopGpu.h').read_text()) + strip((pkg / 'ThorTopPace.h').read_text()), strip((gop / 'NativeLegacyTop.h').read_text())
code = cpp + head
words = ('IODevice', 'IOMemory', 'mapDevice', 'withPhysical', 'ml_io', 'ml_phys', 'pmap', 'phystokv', 'read32', 'write32', 'spmi', 'pmic', 'rpmh', 'tlmm', 'regulator', 'dispcc', 'mdss',
         'asm', 'dcache', 'IOLock', 'lck_', 'Sleep', 'IODelay', 'thread', 'copyout', '%p', 'IOLog', 'panic', 'volatile')
hits = [w for w in words if w.lower() in code.lower().replace('__atomic_thread_fence', '')]
report(not hits and not re.findall(r'0x[0-9a-fA-F]{5,}', code), f'3a no device identifier, lock, sleep or cache call: {hits}')
report(re.findall(r'PE_parse_boot_argn\("([^"]*)"', cpp) == ['sheng-fb-rotate'] and cpp.count('PE_parse_boot_argn(') == 1, '3b no boot argument of its own')
kinds = re.findall(r'oid_kind = static_cast<int>\(([^)]*)\)', cpp)
INT, STR = 'CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2', 'CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2'
report(kinds == [INT, STR, INT, STR, INT, INT, STR, STR, INT] and
       re.findall(r'oid_name = TS_STR\("([^"]*)"\)', cpp) == ['thor_top_fence_ms', 'thor_top', 'thor_top_flush', 'thor_top_time', 'thor_top_reset', 'thor_top_gpu', 'thor_top_gpu_stat', 'thor_top_pace', 'thor_top_grid'] and
       cpp.count('oid_descr = TS_STR(') == 9 and cpp.count('oid_fmt = TS_STR(') == 9 and
       cpp.count('oid_version = SYSCTL_OID_VERSION') == 1 and cpp.count('sysctl_register_oid(') == 1 and 'i < 9u' in cpp and 'ANYBODY' not in cpp, f'3c nine sysctls, five written by root: {kinds}')
fence = ' '.join(cpp[cpp.find('int fenceSysctl('):cpp.find('int countSysctl(')].split())
report('if (req->newptr && req->newlen != sizeof(int)) return EINVAL;' in fence and
       fence.endswith('if (error || !req->newptr) return error; return thor_top_lim_set(&state->rec, ms) ? 0 : EINVAL; }') and
       cpp.count('if (req->newptr) return EPERM;') == 4 and '__atomic_store_n' not in fence, '3d the switch takes one int through thor_top_lim_set; the counters refuse writes')
probe = cpp[cpp.find('void thor_top_probe(uint32_t top_stage) {'):]
boot = '(void)thor_top_lim_set(&state->rec, THOR_TOP_LIM_BOOT);'
report(code.count('thor_top_lim_set(') == 3 and probe.count(boot) == 1 and probe.count('rec') == 1 and
       0 < probe.find('if (!state) return;') < probe.find(boot) < probe.find('__atomic_store_n(&gState, state, __ATOMIC_RELEASE)') and
       re.findall(r'#define THOR_TOP_LIM_BOOT (\S+)', head) == ['40'] and code.count('TTP_LIM]') == 4 and '&r->w[TTP_LIM], (uint32_t)ms * 1000u' in head and
       'if (ms < 0 || ms > THOR_TOP_LIM_MAX) return 0;' in head and '#define THOR_TOP_LIM_MAX 250' in head and cpp.count('IOMallocZero(sizeof(State))') == 1,
       '3e the limit is 40 ms at boot, 0..250 ms, with one writer')
flush = ' '.join(cpp[cpp.find('int flushSysctl('):cpp.find('int resetSysctl(')].split())
reset = ' '.join(cpp[cpp.find('int resetSysctl('):cpp.find('int timeSysctl(')].split())
SIZE = 'if (req->newptr && req->newlen != sizeof(int)) return EINVAL;'
report(SIZE in flush and flush.endswith('if (error || !req->newptr) return error; return thor_tt_mode_set(&state->time, mode) ? 0 : EINVAL; }') and SIZE in reset and
       'if (error || !req->newptr) return error; if (value != 1) return EINVAL; __atomic_fetch_add(&state->time.reset, 1u, __ATOMIC_RELEASE);' in reset and
       code.count('thor_tt_mode_set(') == 2 and code.count('thor_tt_put(&r->mode') == 1 and 'if (mode < 0 || mode >= static_cast<int>(THOR_TT_MODES)) return 0;' in head and
       '#define THOR_TT_MODES 3u' in head and 'time' not in probe[:probe.find('sysctl_oid *o')], '3f the flush switch: 0 at boot (zeroed record, one writer), 0..2; the reset takes 1 only')
g = (gop / 'NativeLegacyDisplay.cpp').read_text()
b0, b1 = g.find("    // ---- The top display's fence wait ("), g.find("    // ---- The top display's fence wait, end")
block = strip(g[b0:b1]) if 0 < b0 < b1 else ''
ban = ('mdp', 'flip(', 'IODevice', 'IOMemory', '->map(', 'dcache', 'asm', 'PE_', 'prepare_scanout', 'gpu_offer', 'dpu', 'directToBoot', 'gpuWrote', 'native_adreno', 'native_legacy_', 'IOLock', 'Sleep',
       'IODelay', 'thread_', 'panic', 'secondSync', 'secondWaitTimer', 'secondObserved', 'transferred')
hits = [w for w in ban if w in block]
report(len(block) > 3000 and not hits, f'4a the driver block ({len(block)} chars) has no register, cache, mapping, sleep or second-display use: {hits}')
report(block.count('secondFences(') == 2 and block.count('setTimeoutUS(') == 1 and 'topWaitTimer->setTimeoutUS(NLS_POLL_US);return false;' in block and block.count('return false;') == 1,
       '4b two looks at the fences; the only way to hold a copy back arms the timer')
report('if(!primary || !rotateMode() || !loop || topSync)return;' in block and block.count('nlt_limit(us)') == 1 and 'us > NLS_FENCE_MS_MAX * 1000u ? NLS_FENCE_MS_MAX * 1000u : us' in top,
       '4c the turned top display only; the limit is bounded in the driver too')
b2, b3 = g.find("    // ---- The top display's timeline and flush switch ("), g.find("    // ---- The top display's timeline and flush switch, end")
tb = strip(g[b2:b3]) if 0 < b2 < b3 else ''
hits = [w for w in ban if w in tb and w not in ('dcache', 'transferred')] + [w for w in ('wait', 'Lock', 'setTimeoutUS', 'return false') if w in tb]
report(len(tb) > 2500 and not hits and tb.count('flush_dcache64(') == 2, f'5a the timeline block ({len(tb)} chars): no register, mapping, wait or lock: {hits}')
body = strip(g); kick = body[body.find('    void kickOnce() {'):body.find('    void finishGpuSwap(int status) {')]
at = [kick.find(x) for x in ('if(turn && !directOn)topTimeKick(request);', 'if(turn && !directOn && !readyTop(request))return;', 'topMark(NLT_T_READY);', 'topMark(NLT_T_MAP0);',
                             'memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache)', 'topMark(NLT_T_MAP1);', 'const unsigned flushMode=turn?topFlushMode():NLT_FL_ALL;', 'flush_dcache64(',
                             'topFlush((uint64_t)', 'topMark(NLT_T_FLUSH);', 'native_legacy_blit_scaled(', 'convertHalfRows(', 'turnToScanoutWorkers(', 'topMark(NLT_T_ROT,',
                             'topMark(NLT_T_STORE);', 'topMark(NLT_T_FIN);', 'topTimeEnd();')]
report(-1 not in at and at == sorted(at) and kick.count('flush_dcache64(') == 1 and kick.count('topFlush(') == 1 and kick.count('source->getVirtualAddress()') == 12 and
       'if(flushMode==NLT_FL_ALL) {\n            flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);\n' in kick and
       'width,height,nativeFull && !half,flushMode);' in kick, f'5b fence, map, flush, then every read of the frame; mode 0 is the one old call {kick.count("source->getVirtualAddress()")}')
span = body[body.find('static bool rotFlushSpans('):body.find('#define NLR_ROT_WORKERS 0')]
report(span.count('native_legacy_rot_handoff_run(&handoff,&back,&late,&watchdog);') == 1 and span.count('return true;') == 1 and span.count('__ATOMIC_ACQ_REL') == 1 and
       'handoff.wait=rotWaitBound;' in span and 'flush_dcache64' not in span and -1 < span.find('native_legacy_rot_handoff_run(') < span.find('__atomic_store_n(&gRot.busy,0u,__ATOMIC_RELEASE);') < span.find('return true;') and
       not re.search(r'thread_block|IOSleep|while\(|for\(;;\)', span), '5c the split uses the bands\' hand-off with its bound, and returns after it')
report(len(re.findall(r'\bdc\s+[a-z]+', body)) == 0 and 'invalidate' not in body.replace('clean+invalidate', '').lower().replace('invalidated', ''), '5d no cache instruction in the driver source')
gs = ' '.join(cpp[cpp.find('int gpuSysctl('):cpp.find('int gpuStatSysctl(')].split())
report(SIZE in gs and gs.endswith('if (error || !req->newptr) return error; if (on == 1 && !native_gop_gpu_turn_state()) return ENXIO; return thor_tg_set(&state->gpu, on) ? 0 : EINVAL; }') and
       'if (on != 0 && on != 1) return 0;' in head and code.count('thor_tg_set(') == 2 and code.count('&r->on, ') == 3 and code.count('&r->on)') == 0 and 'gpu' not in probe[:probe.find('sysctl_oid *o')] and
       '#define THOR_TG_STRIKES 3u' in head, '6a the GPU switch: 0 at boot (zeroed record), 0 and 1 only, refused without the service; only it and the strikes write it')
b4, b5 = g.find("    // ---- The top display's GPU turn ("), g.find("    // ---- The top display's GPU turn, end")
gb = strip(g[b4:b5]) if 0 < b4 < b5 else ''
paint = gb[gb.find('bool paintTurn() {'):]; rest = gb[:gb.find('bool paintTurn() {')]
hits = [w for w in ban if w in rest and w not in ('IOMemory', 'native_legacy_', 'gpu_offer', 'transferred')] + [w for w in ('mdp', 'flip(', 'IOLock', 'Sleep', 'IODelay', 'thread_', 'panic', 'directToBoot') if w in paint]
report(len(gb) > 6000 and not hits and gb.count('paintTurn()') == 2 and gb.count('native_legacy_gpu_offer(') == 1, f'6b the turn block ({len(gb)} chars): only paintTurn touches the frame or the scanout: {hits}')
look = gb[gb.find('void lookTurn() {'):gb.find('static void turnFired(')]
report(-1 < look.find('secondFences(') < look.find('if(q==NLS_FQ_BUSY || (q==NLS_FQ_KNOWN && left && left<0x80000000u)) {') < look.find('return;') < look.find('paintTurn()') and
       'turnPhase=NLT_P_DRAIN;turnFenced=false;' in gb and gb.count('dropTurn();') == 1 and gb.count('endTurn();') == 2 and '#define NLT_GPU_TAKE_US (NLS_FENCE_MS * 1000u)' in top and '#define NLT_GPU_HOLD_US (NLS_FENCE_MS_MAX * 1000u)' in top,
       "6c the CPU paints after the GPU's fences only; the limits are the fence wait's")
at = [kick.find(x) for x in ('if(turnHolds(request))return;', 'if(!surface)', 'topTimeKick(request);', '!readyTop(request))return;', 'topMark(NLT_T_READY);', 'if(turn && offerTurned(request,memory,sourceStride,allocation,width,height,turn,nativeFull,half))return;',
                             'const bool offerGpu=nativeFull && !gpuBypass && !turn;', 'topMark(NLT_T_MAP0);', '->map(')]
report(-1 not in at and at == sorted(at) and kick.count('turnHolds(') == 1 and kick.count('offerTurned(') == 1, f'6d held back first; offered after the fence, before the map; the unturned offer as before {at}')
finish = body[body.find('    void finishGpuSwapNow(int status) {'):body.find('    bool retirementEnabled(')]
cancel = body[body.find('    bool cancelSwapsAfterTimeout()'):body.find('#if defined(NATIVE_LEGACY_MACOS)', body.find('    bool cancelSwapsAfterTimeout()'))]
report(len(cancel) > 500 and not re.search(r'turnPhase|dropTurn|endTurn|keepTurn', cancel) and body.count('if(!a->display->turnDone(a->status,a->agoUs))a->display->finishGpuSwap(a->status);') == 1 and body.count('d->cancelTop();d->dropTurn();') == 1 and
       body.count('if(nls_top_only(secondary))startTurn();') == 1 and body.count('stopTurn();') == 1, '6e the cancellation leaves a turn alone; completion, start and stop are wired once, for the top display')
n = strip((gop / 'NativeGOPPresenter.cpp').read_text()); w = strip((gop / 'NativeGOPWire.h').read_text())
report('bool accepted=online && gpuClient && !swap.offered && (!ngp_turn(format) || (gpuCaps&NGP_CAP_TURN));' in n and 'if(ngp_turn(swap.format) && !taker){IOLockUnlock(gate);return kIOReturnTimeout;}' in n and
       'if(delivered && processId(pid)==id)return NGP_RECLAIM_TAKEN;' in n and 'NGP_BGRX8888_TURN1=5,NGP_BGRX8888_TURN3=7,NGP_CAP_SHIFT=32,NGP_CAP_TURN=1' in w and
       'struct NGPWait {uint64_t timeout_ms;};' in w, '6f a turned frame only for a client that says it can turn; a taken one stays with its living process; the records are as before')
gr = ' '.join(cpp[cpp.find('int gridSysctl('):cpp.find('bool paceList(')].split())
report(SIZE in gr and gr.endswith('if (error || !req->newptr) return error; return thor_tp_grid_set(&state->pace, on) ? 0 : EINVAL; }') and code.count('thor_tp_grid_set(') == 2 and
       code.count('thor_tt_put(&r->grid') == 1 and 'pace' not in probe[:probe.find('sysctl_oid *o')], '7a the grid switch: 0 at boot (zeroed record, one writer), 0 and 1 only')
b6, b7 = g.find("    // ---- The top display's pacing ("), g.find("    // ---- The top display's pacing, end")
pb = strip(g[b6:b7]) if 0 < b6 < b7 else ''
hits = [w for w in ban if w in pb and w != 'native_legacy_'] + [w for w in ('wait', 'Lock', 'setTimeoutUS', 'wakeAt', 'return false', 'vsyncNext=', 'vsyncNext+', 'kick', 'pendingSwap') if w in pb]
report(len(pb) > 900 and not hits and pb.count('if(!topSync)') == 2 and pb.count('native_legacy_') == 2 and pb.count('native_legacy_c2_stats[') == 2 and pb.count('return shown;') == 1 and
       'if(on!=1)topGrid=0;' in pb and 'uint64_t shown=at;' in pb, f'7b the pacing block ({len(pb)} chars) stamps only: {hits}')
ret = body[body.find('    bool retireSwap('):body.find('    void finishTransfer(const')]; tick = body[body.find('    void vsyncTick() {'):body.find('    void startVsync() {')]
report('pendingSwapAbsTime=confirmedTime?confirmedTime:nowAbs;' in ret and ret.count('topReport(') == 1 and 'pendingSwapTime=native_timed_present::continuousTime(topReport(confirmedTime,nowAbs),nowAbs,nowCont);' in ret and
       body.count('topReport(') == 2 and body.count('topTick(') == 2 and tick.count('topTick(now);') == 1 and -1 < tick.find('native_legacy_vsync_notify(') < tick.find('topTick(now);') < tick.find('vsyncNext+=vsyncInterval;') and
       'return period && t >= anchor ? t - (t - anchor) % period : t;' in top, '7c only the time in the swap info passes the switch; the tick is stamped after it was sent')
report(pb.count('topCounter(') == 5 and pb.count('vsyncInterval') == 3 and pb.count('topCounter(vsyncInterval)') == 2 and 'topCounter(now>vsyncNext?now-vsyncNext:0)' in pb and
       'rotTicks()-topCounter(now>shown?now-shown:0)' in pb and 'absolutetime_to_nanoseconds(mach,&ns);const uint64_t hz=rotHz();' in pb and not re.search(r'24000000|19200000', pb + code),
       '7d mach times reach the board as counter ticks, through one conversion that names no frequency')
print('thor-top-check:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
raise SystemExit(1 if fails else 0)
