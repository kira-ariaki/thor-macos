#!/usr/bin/env python3
"""Deliberate breaks that tools/thor-top-check.py (c) or the source checks of tools/thor-top-test.py (t) must refuse; the unchanged files must pass.
  thor-top-breaks.py BOARD GOP_DIR                                 the source breaks (in gate5)
  thor-top-breaks.py BOARD GOP_DIR --objects COMPILE_SH [--objdump F]   the object breaks by hand: COMPILE_SH SOURCE OBJECT compiles with the kernel's flags"""
import argparse, os, pathlib, shutil, subprocess, sys, tempfile
p = argparse.ArgumentParser(); p.add_argument('board', type=pathlib.Path); p.add_argument('gop', type=pathlib.Path); p.add_argument('--objects'); p.add_argument('--cxx', default=os.environ.get('CXX', 'c++'))
p.add_argument('--objdump', default='/opt/homebrew/opt/llvm/bin/llvm-objdump'); a = p.parse_args()
board, gop = a.board.resolve(), a.gop.resolve()
T, H, L, D = 'b/package/ThorTop.cpp', 'b/package/ThorTop.h', 'b/package/LegacyDisplayProbe.cpp', 'g/NativeLegacyDisplay.cpp'
N = 'b/package/ThorTopTime.h'
U, P, V = 'b/package/ThorTopGpu.h', 'g/NativeGOPPresenter.cpp', 'g/NativeLegacyTop.h'
READY = '        if(turn && !directOn && !readyTop(request))return;\n'
SOURCE = [
    ('c', 'any user may set the limit', T, 'o[0].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW |', 'o[0].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY |'),
    ('c', 'counters writable', T, 'o[1].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD |', 'o[1].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RW |'),
    ('c', 'a write to the counters not refused', T, None, lambda s: s.replace('    if (req->newptr) return EPERM;\n', '', 1)),
    ('c', 'any size taken', T, None, lambda s: s.replace('    if (req->newptr && req->newlen != sizeof(int)) return EINVAL;\n', '', 1)),
    ('c', 'stored without the range check', T, 'return thor_top_lim_set(&state->rec, ms) ? 0 : EINVAL;', '__atomic_store_n(&state->rec.w[TTP_LIM], static_cast<uint32_t>(ms) * 1000u, __ATOMIC_RELAXED); return 0;'),
    ('c', 'off at boot', T, '    (void)thor_top_lim_set(&state->rec, THOR_TOP_LIM_BOOT);\n', ''),
    ('c', 'another limit at boot', H, '#define THOR_TOP_LIM_BOOT 40', '#define THOR_TOP_LIM_BOOT 0'),
    ('c', 'the limit set after the record is published', T, None, lambda s: s.replace('    (void)thor_top_lim_set(&state->rec, THOR_TOP_LIM_BOOT);\n', '').replace('    __atomic_store_n(&gState, state, __ATOMIC_RELEASE);\n', '    __atomic_store_n(&gState, state, __ATOMIC_RELEASE);\n    (void)thor_top_lim_set(&state->rec, THOR_TOP_LIM_BOOT);\n')),
    ('c', 'a boot argument', T, '    sysctl_oid *o = state->oid;\n', '    sysctl_oid *o = state->oid;\n    PE_parse_boot_argn("thor-top", &turn, sizeof turn);\n'),
    ('c', 'a longer limit', H, '#define THOR_TOP_LIM_MAX 250', '#define THOR_TOP_LIM_MAX 5000'),
    ('c', 'no oid_version', T, ' o[i].oid_version = SYSCTL_OID_VERSION;', ''),
    ('c', 'a tenth sysctl', T, 'i < 9u; ++i', 'i < 10u; ++i'),
    ('c', 'a sleep in the hook', T, '    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {\n        thor', '    IOSleep(1);\n    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {\n        thor'),
    ('c', 'the work loop sleeps', D, 'topWaitTimer->setTimeoutUS(NLS_POLL_US);return false;', 'IOSleep(1);topWaitTimer->setTimeoutUS(NLS_POLL_US);return false;'),
    ('c', 'held back without a timer', D, 'topWaitTimer->setTimeoutUS(NLS_POLL_US);return false;', 'return false;'),
    ('c', 'cache maintenance in the wait', D, '        if(e->done)return true;\n        uint32_t', '        if(e->done)return true;\n        flush_dcache64(0,64,false);\n        uint32_t'),
    ('c', "the second display's timer", D, 'if(!topSync || !topWaitTimer)return true;', 'if(!topSync || !secondWaitTimer)return true;'),
    ('c', 'made while not turned', D, 'if(!primary || !rotateMode() || !loop || topSync)return;', 'if(!primary || !loop || topSync)return;'),
    ('c', 'any user may set the flush', T, 'o[2].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW |', 'o[2].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY |'),
    ('c', 'another flush at boot', T, '    sysctl_oid *o = state->oid;\n', '    state->time.mode = 2u;\n    sysctl_oid *o = state->oid;\n'),
    ('c', 'a fourth flush mode', N, '#define THOR_TT_MODES 3u', '#define THOR_TT_MODES 4u'),
    ('c', 'the reset takes any number', T, '    if (value != 1) return EINVAL;\n', ''),
    ('c', 'the frame read before the flush', D, '        const unsigned flushMode=turn?', '        convertHalfRows(nullptr,0,0,reinterpret_cast<const void *>(source->getVirtualAddress()),0,0,0,0);\n        const unsigned flushMode=turn?'),
    ('c', 'the flush before the fence', D, None, lambda s: s.replace(READY, '').replace('        if(rotStats)rotStamp[1]=rotTicks();\n', '        if(rotStats)rotStamp[1]=rotTicks();\n' + READY)),
    ('c', 'mode 0 flushes less', D, 'flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);\n            if(turn)', 'flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)(sourceStride*height),false);\n            if(turn)'),
    ('c', 'partial flush of half-float frames', D, 'width,height,nativeFull && !half,flushMode);', 'width,height,nativeFull,flushMode);'),
    ('c', 'the split does not wait', D, '    native_legacy_rot_handoff_run(&handoff,&back,&late,&watchdog);\n    for(unsigned k=0;k<n;++k)ticks', '    for(unsigned k=0;k<n;++k){native_legacy_rot_band_post(handoff.state[k],handoff.generation);rotWake(&context,k);}\n    for(unsigned k=0;k<n;++k)ticks'),
    ('c', 'a wait of its own', D, '    uint32_t back=0,late=0,watchdog=0;\n    native_legacy_rot_handoff_run(&handoff,&back,&late,&watchdog);\n    for', '    uint32_t back=0,late=0,watchdog=0;\n    while(!native_legacy_rot_settled(&handoff)){}\n    native_legacy_rot_handoff_run(&handoff,&back,&late,&watchdog);\n    for'),
    ('c', 'a plain invalidate', D, '        flush_dcache64((addr64_t)j->flushAt,(unsigned)j->flushBytes,false);', '        for(uint64_t a=j->flushAt;a<j->flushAt+j->flushBytes;a+=64)__asm__ volatile("dc ivac, %0"::"r"(a));flush_dcache64((addr64_t)j->flushAt,(unsigned)j->flushBytes,false);'),
    ('c', 'a sleep in the timeline', D, '        for(auto &t: topT)t=0;\n', '        IOSleep(1);for(auto &t: topT)t=0;\n'),
    ('c', 'retire not stamped', D, None, lambda s: s.replace('        topTimeEnd();\n', '', 1)),
    ('c', 'any user may set the GPU turn', T, 'o[5].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW |', 'o[5].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY |'),
    ('c', 'the GPU turn on at boot', T, '    sysctl_oid *o = state->oid;\n', '    state->gpu.on = 1u;\n    sysctl_oid *o = state->oid;\n'),
    ('c', 'taken without the service', T, '    if (on == 1 && !native_gop_gpu_turn_state()) return ENXIO;\n', ''),
    ('c', 'never turns itself off', U, '#define THOR_TG_STRIKES 3u', '#define THOR_TG_STRIKES 3000000000u'),
    ('c', 'a frame looked at while a turn is out', D, None, lambda s: s.replace('        if(turnHolds(request))return;', '').replace('        topMark(NLT_T_READY);\n', '        if(turnHolds(request))return;\n        topMark(NLT_T_READY);\n', 1)),
    ('c', 'offered before the fence', D, None, lambda s: s.replace('        if(turn && offerTurned(request,memory,sourceStride,allocation,width,height,turn,nativeFull,half))return;\n', '').replace(READY, '        if(turn && offerTurned(request,memory,sourceStride,allocation,width,height,turn,nativeFull,half))return;\n' + READY)),
    ('c', 'painted beside the GPU', D, '            return;\n        }\n        const bool painted', '        }\n        const bool painted'),
    ('c', 'the cancellation forgets a turn', D, '        tearCancel();   // tear1\n        cancelTop();\n', '        tearCancel();   // tear1\n        cancelTop();dropTurn();\n'),
    ('c', 'a longer hold', V, '#define NLT_GPU_HOLD_US (NLS_FENCE_MS_MAX * 1000u)', '#define NLT_GPU_HOLD_US (NLS_FENCE_MS_MAX * 9000u)'),
    ('c', 'unturned offers for turned frames', D, 'const bool offerGpu=nativeFull && !gpuBypass && !turn;', 'const bool offerGpu=nativeFull && !gpuBypass;'),
    ('c', 'a turned frame for an old client', P, ' && (!ngp_turn(format) || (gpuCaps&NGP_CAP_TURN));', ';'),
    ('c', 'a taken frame reclaimed', P, 'if(delivered && processId(pid)==id)return NGP_RECLAIM_TAKEN;', ''),
    ('c', 'a sleep in the turn', D, '        if(turnPhase==NLT_P_DRAIN){lookTurn();return;}\n', '        IOSleep(1);if(turnPhase==NLT_P_DRAIN){lookTurn();return;}\n'),
    ('c', 'any user may set the grid', T, 'o[8].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW |', 'o[8].oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY |'),
    ('c', 'the pacing row writable', T, 'o[7].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD |', 'o[7].oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RW |'),
    ('c', 'the grid on at boot', T, '    sysctl_oid *o = state->oid;\n', '    state->pace.grid = 1u;\n    sysctl_oid *o = state->oid;\n'),
    ('c', 'the grid without the switch', D, 'if(on!=1)topGrid=0;', 'if(on>1)topGrid=0;'),
    ('c', 'a later time than the retire', V, 't - (t - anchor) % period : t;', 't - (t - anchor) % period + period : t;'),
    ('c', 'the relbuf time on the grid too', D, 'pendingSwapAbsTime=confirmedTime?confirmedTime:nowAbs;', 'pendingSwapAbsTime=confirmedTime?topReport(confirmedTime,nowAbs):nowAbs;'),
    ('c', 'the pacing moves the tick', D, '        uint64_t k[NLT_K_WORDS]=', '        vsyncNext+=1;uint64_t k[NLT_K_WORDS]='),
    ('c', 'the period in mach ticks', D, 'topCounter(vsyncInterval),native', 'vsyncInterval,native'),
    ('c', 'the lateness in mach ticks', D, 'topCounter(now>vsyncNext?now-vsyncNext:0)', '(now>vsyncNext?now-vsyncNext:0)'),
    ('c', 'the reported time in mach ticks', D, 'rotTicks()-topCounter(now>shown?now-shown:0)', 'rotTicks()-(now>shown?now-shown:0)'),
    ('c', 'a fixed counter rate', D, '&ns);const uint64_t hz=rotHz();', '&ns);const uint64_t hz=19200000;'),
    ('c', 'a sleep in the report', D, '        uint32_t on=0;topObserved(NLT_EV_GRID,', '        IOSleep(1);uint32_t on=0;topObserved(NLT_EV_GRID,'),
    ('c', 'the tick stamped before it is sent', D, None, lambda s: s.replace('        topTick(now);\n', '').replace('        native_legacy_vsync_notify(this,now,mach_continuous_time(),vsyncInterval);\n        native_legacy_vsync_observed(1,vsyncHz);\n        vsyncNext+=', '        topTick(now);native_legacy_vsync_notify(this,now,mach_continuous_time(),vsyncInterval);\n        native_legacy_vsync_observed(1,vsyncHz);\n        vsyncNext+=')),
    ('t', 'no wait before the copy', D, READY, ''),
    ('t', 'the wait on the direct scanout path too', D, READY, READY.replace('turn && !directOn && ', '')),
    ('t', 'the wait after the cache flush', D, None, lambda s: s.replace(READY, '').replace('        if(rotStats)rotStamp[1]=rotTicks();\n', '        if(rotStats)rotStamp[1]=rotTicks();\n' + READY)),
    ('t', 'fence taken for refused swaps too', D, 'if(reason==0)captureTop(request);}', '}\n        captureTop(request);if(accepted){}'),
    ('t', 'fence taken before registration', D, None, lambda s: s.replace('            if(reason==0)captureTop(request);}', '}').replace('            addValidated(request);stat(0);', '            if(reason==0)captureTop(request);\n            addValidated(request);stat(0);')),
    ('t', 'one copy not counted', D, None, lambda s: s.replace('            topCopied(request);\n', '', 1)),
    ('t', 'cancellation keeps the wait', D, '        tearCancel();   // tear1\n        cancelTop();\n', '        tearCancel();   // tear1\n'),
    ('t', 'stop keeps the entries', D, 'd->cancelTop();d->dropTurn();', 'd->dropTurn();'),
    ('t', 'stop keeps the timer', D, '        else stopTopWait();\n', ''),
    ('t', 'made for the second display', D, 'if(nls_top_only(secondary))startTopWait();', 'startTopWait();'),
    ('t', 'board half not started', L, '                        if(thor_top_probe)thor_top_probe(native_legacy_stage);\n', ''),
]
OBJECT = [
    ('system instruction in the hook', T, '    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {\n        thor', '    __asm__ volatile("dc civac, %0" :: "r"(a));\n    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {\n        thor'),
    ('a sleep in the hook', T, '    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {\n        thor', '    IOSleep(1);\n    if (State *state = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) {\n        thor'),
    ('a window immediate', T, '    if (!state) return;\n', '    if (!state || reinterpret_cast<uintptr_t>(state) == 0x0ae01000u) return;\n'),
    ('cache maintenance in the wait', D, '        if(e->done)return true;\n        uint32_t', '        if(e->done)return true;\n        flush_dcache64((addr64_t)(uintptr_t)e,64,false);\n        uint32_t'),
    ('a sleep in the wait', D, 'topWaitTimer->setTimeoutUS(NLS_POLL_US);return false;', 'IOSleep(1);topWaitTimer->setTimeoutUS(NLS_POLL_US);return false;'),
    ('a plain invalidate in the flush', D, '        const uint64_t from=rotTicks();\n', '        const uint64_t from=rotTicks();__asm__ volatile("dc ivac, %0"::"r"(va));\n'),
    ('a sleep in the timeline', D, '        for(auto &t: topT)t=0;\n', '        IOSleep(1);for(auto &t: topT)t=0;\n'),
    ('a sleep in the report', D, '        uint32_t on=0;topObserved(NLT_EV_GRID,', '        IOSleep(1);uint32_t on=0;topObserved(NLT_EV_GRID,'),
    ('a system instruction in the tick', D, '        uint64_t k[NLT_K_WORDS]=', '        __asm__ volatile("isb\\n\\tmsr tpidrro_el0, xzr");uint64_t k[NLT_K_WORDS]='),
    ('a system instruction in the capture', D, '        topObserved(NLT_EV_SWAP,0,0);\n', '        topObserved(NLT_EV_SWAP,0,0);__asm__ volatile("isb\\n\\tmsr tpidrro_el0, xzr");\n'),
]
bad = 0
with tempfile.TemporaryDirectory() as d:
    d = pathlib.Path(d); ig = shutil.ignore_patterns('.git', '__pycache__', '*.pyc')
    (d / 'b').mkdir(); shutil.copytree(board / 'package', d / 'b/package', ignore=ig); shutil.copytree(gop, d / 'g', ignore=ig)
    objs = {T: d / 'ThorTop.o', D: d / 'NativeLegacyDisplay.o'}

    def tool(kind):
        if kind == 'c': cmd = ['tools/thor-top-check.py', '--source-only', d / 'b/package', d / 'g']
        elif kind == 't': cmd = ['tools/thor-top-test.py', '--gop', d / 'g', '--board', d / 'b', '--cxx', 'true']   # the source checks; nothing to run
        else: cmd = ['tools/thor-top-check.py', '--objdump', a.objdump, objs[T], objs[D], board / 'package', gop]
        out = subprocess.run([sys.executable, str(board / cmd[0]), *map(str, cmd[1:])], capture_output=True, text=True)
        return [l for l in out.stdout.splitlines() if l.startswith('FAIL')], 'PASS:' in out.stdout

    def build(f):
        c = subprocess.run([a.objects, str(d / f), str(objs[f])], capture_output=True, text=True)
        if c.returncode: raise SystemExit(f'compile failed: {f}\n{c.stderr[-1500:]}')
    if a.objects:
        for f in objs: build(f)
    cases = [('o', *x) for x in OBJECT] if a.objects else SOURCE
    for kind in sorted({c[0] for c in cases}):
        f, ran = tool(kind); ok = ran and not f; bad += not ok; print('ok  ' if ok else 'BAD ', f'unchanged ({kind}) passes {f[:2]}')
    for kind, name, f, old, new in cases:
        path = d / f; text = path.read_text(); now = new(text) if old is None else text.replace(old, new)
        if now == text or old is not None and text.count(old) != 1: print('BAD  not applied:', name); bad += 1; continue
        path.write_text(now)
        if a.objects: build(f)
        hit, ran = tool(kind); path.write_text(text)
        if a.objects: build(f)
        ok = ran and bool(hit); bad += not ok; print('ok  ' if ok else 'BAD ', f'{name}: {[h[:70] for h in hit[:2]]}')
print('thor-top-breaks:', 'FAIL' if bad else 'PASS', f'({len(cases)} breaks, {bad} wrong)'); sys.exit(1 if bad else 0)
