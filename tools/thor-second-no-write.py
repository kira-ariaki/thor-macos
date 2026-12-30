#!/usr/bin/env python3
"""T49 legacy-second (B7a): proof that the second NativeLegacyDisplay instance's code touches no device. Fails closed. Blocking step of gate5.

The second instance (ThorSecond.cpp + the secondary path of NativeLegacyDisplay.cpp, GopFramebuffer patch 0004) uses an
IOBufferMemoryDescriptor of ordinary kernel memory and the compositor's IOSurfaces only. No device memory, no display controller, DSI,
panel power, PMIC/SPMI, regulator, GCC, RPMh, TLMM or SMMU.

Checks on ThorSecond.o (llvm-objdump --macho -d -r):
  1. no SPMI arbiter immediate and no MMIO-window immediate of the display/clock/pin blocks (0xae0xxxx MDSS, 0xaf0xxxx DISPCC,
     0x0f1xxxx TLMM, 0x010xxxx/0x011xxxx/0x012xxxx GCC, 0x0b2xxxx RSC, 0x150xxxx SMMU); no msr/dc/ic/at/tlbi/sys;
  2. every relocated external symbol is on the allow-list: no IODeviceMemory, mapDeviceMemory, setDeviceMemory, withPhysicalAddress,
     withAddressRange, ml_io_map, ml_phys_*, pmap_enter, IOMapPages, thor_fan_arb_phys, SPMI/PMIC/RPMh/TLMM/GENI symbol; the buffer is
     IOBufferMemoryDescriptor::withOptions (referenced: the probe is built);
Checks on NativeLegacyDisplay.o (the second instance's own functions, kept out of line by noinline):
  3. configureSecond, startSecondHardware, registerSecond, kickSecondQueue, kickSecond, cancelSecond, (T50) validateSecondSurface and
     (T54) validateSecondRequest exist; none calls a deny-listed
     symbol (IODeviceMemory, mapDeviceMemoryWithIndex, PE_current_console, native_legacy_prepare_scanout, native_ufs_dpu_map,
     native_legacy_gpu_offer, the top display's single-object hooks) and none holds msr/dc/ic/at/tlbi/sys or an MMIO-window immediate;
Checks on the sources:
  4. ThorSecond.cpp: no device identifier (IODeviceMemory, mapDeviceMemory, setDeviceMemory, withPhysicalAddress, withAddressRange,
     ml_io_map, volatile pointer store, hex literal of 5+ digits); refuses with thor-bdisp before allocating; T52: the frame statistics
     and the L thread only read the buffer (thor_second_f_stats is the only reader, no store through buf_va), the thread runs at priority
     31 (kernel_thread_start_priority, never kernel_thread_start); the only mrs reads are cntpct_el0 / cntfrq_el0;
  T74 (4f-4h): kern.thor_fence_ms (root writes, range-checked, one atomic word) and kern.thor_second (read only); T75: kern.thor_settle_ms and
     kern.thor_recheck (root writes, through thor_second_switch_set) and nothing else;
  5. NativeLegacyDisplay.cpp, the second-instance block (from "---- T49 / B7a" to newUserClient): no mdp, flip(, directSlot, IODeviceMemory,
     mapDeviceMemory, PE_current_console, prepare_scanout, gpu_offer, dpu; startHardware dispatches to startSecondHardware before the
     console and device-memory code; kickSwapQueue dispatches to kickSecondQueue before the top display's kick.
  thor-second-no-write.py --objdump llvm-objdump THORSECOND_O NATIVELEGACYDISPLAY_O THORSECOND_CPP NATIVELEGACYDISPLAY_CPP
"""
import argparse, re, subprocess
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('obj'); p.add_argument('gopobj'); p.add_argument('src'); p.add_argument('gopsrc')
a = p.parse_args()
fails = 0


def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')


def disasm(path):
    dis = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', path], capture_output=True, text=True)
    if dis.returncode:
        raise SystemExit(f'objdump failed on {path}: {dis.stderr[-400:]}')
    funcs, where, relocs, in_rel = {}, None, {}, False
    for line in dis.stdout.splitlines():
        if line.startswith('Relocation information'):
            in_rel = True; continue
        if in_rel:
            m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
            if m and m.group(4) != 'ADDEND':
                relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
            continue
        m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
        if m:
            where = m.group(1); funcs[where] = []; continue
        m = re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)
        if m and where:
            funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
    return funcs, relocs


SYS = ('msr', 'dc', 'ic', 'at', 'tlbi', 'sys', 'sysl')
# The upper halves (movz/movk ..., lsl #16) and whole immediates of the MMIO windows: SPMI arbiter 0x0c400000-0x0c8fffff, MDSS
# 0x0ae00000, DISPCC 0x0af00000, TLMM 0x0f100000, GCC 0x00100000-0x0012ffff, apps SMMU 0x15000000, apps RSC 0x17a00000.
IMM = re.compile(r'#0x(c[4-8][0-9a-f]|ae[0-9a-f]|af[0-9a-f]|f1[0-9a-f]|150[0-9a-f]|17a[0-9a-f]|1[0-2]), lsl #16\b|'
                 r'#0x(c[4-8][0-9a-f]{5}|ae[0-9a-f]{5}|af[0-9a-f]{5}|f1[0-9a-f]{5}|150[0-9a-f]{5}|17a[0-9a-f]{5}|1[0-2][0-9a-f]{4})\b')


def mmio_imms(insns):
    return [(op, ar) for _, op, ar in insns if op in ('mov', 'movz', 'movk', 'movn') and IMM.search(ar)]


def externs(relocs, keep=None):
    syms = sorted({r for ad, rs in relocs.items() if keep is None or ad in keep for r in rs})
    syms = [s for s in syms if not re.match(r'^(ltmp\d+|l_\.str(\.\d+)?)$', s)]
    return sorted({('_' + m.group(1)) if (m := re.match(r'^l_(\w+)\$auth_ptr\$', s)) else s for s in syms})


DEVICE = re.compile(r'IODeviceMemory|mapDeviceMemory|setDeviceMemory|withPhysicalAddress|withAddressRange|ml_io|ml_phys|pmap_enter|'
                    r'IOMapPages|thor_fan|spmi|pmic|rpmh|tlmm|geni|regulator|dispcc|mdss', re.I)

# ---- ThorSecond.o
funcs, relocs = disasm(a.obj)
n_insn = sum(len(v) for v in funcs.values())
report(n_insn > 150 and len(relocs) > 10, f'{a.obj}: {n_insn} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')
imms = [(f, x) for f, ins in funcs.items() for x in mmio_imms(ins)]
report(not imms, f'1a no SPMI/MDSS/DISPCC/TLMM/GCC/RSC/SMMU window immediate ({imms[:4]})')
sysw = [(f, op, ar) for f, ins in funcs.items() for _, op, ar in ins if op in SYS]
report(not sysw, f'1b no msr/dc/ic/at/tlbi/sys ({sysw[:4]})')
ALLOW = re.compile(r'^(_PE_parse_boot_argn|_IOLog|_absolutetime_to_nanoseconds|_mach_absolute_time|_bzero|_memset|_memcpy|___stack_chk_fail|'
                   r'___stack_chk_guard|_gIODTPlane|_proc_selfname|_proc_selfpid|_IOSleep|_kernel_thread_start_priority|_thread_deallocate|_thread_set_thread_name|_current_thread|_native_legacy_display_allocate|'
                   r'_native_legacy_display_set_secondary|_native_thor_second|_thor_bmem_b7_notify|_thor_second_probe|_native_legacy_second_observed|_IOMalloc_internal|_KHEAP_DEFAULT|__ZN9IOServicenwEm|__ZZ17thor_second_probeE\w+|lJTI\d+_\d+|'
                   r'__ZN24IOBufferMemoryDescriptor11withOptionsEjmm|__ZN24IOBufferMemoryDescriptor14getBytesNoCopyEv|__ZNK18IOMemoryDescriptor9getLengthEv|__ZN9IOService18getResourceServiceEv|__ZN9IOServiceC1Ev|'
                   r'__ZN9IOService9metaClassE|__ZTV9IOService|__ZN15IORegistryEntry8fromPath\w*|__ZnwmPK\w*|__Znwm|__ZdlPv\w*|'
                   r'__ZN6OSData9withBytesEPKvj|__ZN15OSMetaClassBase12safeMetaCast\w*|__ZN12_GLOBAL__N_1\w*|__ZL\w+|ltmp\d+|l_\w+|'
                   r'_snprintf|_sysctl_handle_int|_sysctl_register_oid|_sysctl__kern_children|__ZZN12_GLOBAL__N_1(?:10liveSysctl|15registerSysctls)\w+E2s_(?:_\d|__\d\d_)?|lCPI\d+_\d+|'   # T74: 4f
                   r'__ZN\d+OS\w*|__ZNK\d+OS\w*|__ZN\d+IO\w*(release|retain)\w*)$')
ext = externs(relocs)
bad = [s for s in ext if not ALLOW.match(s) or DEVICE.search(s)]
report(not bad and any('IOBufferMemoryDescriptor11withOptions' in s for s in ext), f'2 relocated symbols all allow-listed ({len(ext)}); refused: {bad}')
print('      symbols:', ' '.join(ext))

# ---- NativeLegacyDisplay.o: the second instance's functions
gfuncs, grelocs = disasm(a.gopobj)
NAMES = ('15configureSecond', '19startSecondHardware', '14registerSecond', '15kickSecondQueue', '10kickSecond', '12cancelSecond',
         '21validateSecondSurface', '21validateSecondRequest', '16startSecondVsync',   # T54: the request plan
         '15startSecondWait', '13captureSecond', '11readySecond',   # T63: the fence wait and the buffer's gate
         '10armRecheck', '10holdSecond', '13finishRecheck', '12retireSecond')   # T75: the second look at the source
DENY = re.compile(r'IODeviceMemory|mapDeviceMemoryWithIndex|PE_current_console|native_legacy_prepare_scanout|native_ufs_dpu_map|'
                  r'native_legacy_gpu_offer|native_legacy_transfer_observed|native_legacy_swap_validation_observed|native_legacy_retirement_observed|'
                  r'native_legacy_pm_observed|native_legacy_registration_observed|native_legacy_gop_mapping_observed|native_legacy_client_|'
                  r'native_legacy_df_|native_legacy_ft_mark|withPhysicalAddress|withAddressRange|ml_io|thor_fan|spmi|pmic|rpmh|tlmm|'
                  r'NativeLegacyDisplay4flip|10directSlot|8gpuWrote|13startDirect', re.I)
found = {n: [f for f in gfuncs if f.startswith('__ZN19NativeLegacyDisplay' + n)] for n in NAMES}
report(all(len(v) == 1 for v in found.values()), f'3a the {len(NAMES)} second-instance functions are out of line: {found}')
for n, fs in found.items():
    for f in fs:
        ins = gfuncs[f]
        addrs = {ad for ad, _, _ in ins}
        called = externs(grelocs, addrs)
        badc = [s for s in called if DENY.search(s)]
        sysg = [(op, ar) for _, op, ar in ins if op in SYS]
        report(not badc and not sysg and not mmio_imms(ins) and len(ins) > 3,
               f'3b {n}: {len(ins)} instructions, no deny-listed call ({badc}), no system instruction ({sysg[:3]}), no window immediate')

# ---- sources
code = re.sub(r'//[^\n]*', '', open(a.src).read())
forbidden = [w for w in ('IODeviceMemory', 'mapDeviceMemory', 'setDeviceMemory', 'withPhysicalAddress', 'withAddressRange', 'ml_io_map',
                         'ml_phys', 'thor_fan_arb_phys', 'spmi', 'pmic', 'rpmh', 'tlmm', 'geni', 'regulator', 'dispcc', 'mdss')
             if w.lower() in code.lower()]
report(not forbidden, f'4a ThorSecond.cpp: no device identifiers: {forbidden}')
vstores = [l.strip() for l in code.splitlines() if re.search(r'\*\s*reinterpret_cast<volatile|reinterpret_cast<volatile [^>]*\*>\([^)]*\)\s*\[', l)]
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', code)))
report(not vstores and not lits, f'4b no volatile pointer store, no 5+ digit hex literal: {vstores} {lits}')
refuse, alloc = code.find('if (d < 0) {'), code.find('IOBufferMemoryDescriptor::withOptions')
report('PE_parse_boot_argn("thor-bdisp"' in code and 0 <= refuse < alloc and code.count('IOBufferMemoryDescriptor::withOptions') == 1,
       '4c thor-bdisp read, refusal before the one buffer allocation')
# T52
fs = re.sub(r'\s+', ' ', code)
report(code.count('kernel_thread_start_priority(') == 2 and code.count('kern_return_t kernel_thread_start_priority(') == 1 and 'kernel_thread_start(' not in code and 'kernel_thread_start_priority(lastThread, rec, 31, &last)' in code and
       not re.search(r'buf_va\)?\)?\s*\[|\*\s*\(?\s*buf_va', code) and code.count('thor_second_f_stats(') == 1 and
       set(re.findall(r'mrs %0, (\w+)', code)) <= {'cntpct_el0', 'cntfrq_el0'},
       '4d T52: frame statistics read the buffer only via thor_second_f_stats; the L thread at priority 31; mrs only of the counter')
mrs = sorted({ar.split(',')[-1].strip() for f, ins in funcs.items() for _, op, ar in ins if op == 'mrs'})
report(set(mrs) <= {'CNTPCT_EL0', 'CNTFRQ_EL0', 'cntpct_el0', 'cntfrq_el0'}, f'4e T52: ThorSecond.o reads only the counter with mrs: {mrs}')
# T74: the two sysctls. One int written by root only and only through thor_second_lim_set (range, one atomic word), one read-only line; the text
# between the T74 marks holds no other store to the record, no lock and no device call.
raw = open(a.src).read()
i0, i1 = raw.find('// ---- T74: two sysctls'), raw.find('// ---- T74 end')
t74 = re.sub(r'//[^\n]*', '', raw[i0:i1]) if 0 <= i0 < i1 else ''
rest = code.replace(t74, '') if t74 else code
kinds = re.findall(r'oid_kind = static_cast<int>\(([^)]*)\)', t74)
report(kinds == ['CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2', 'CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2'] +
       ['CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2'] * 2 and
       re.findall(r'oid_name = TS_STR\("([^"]*)"\)', t74) == ['thor_fence_ms', 'thor_second', 'thor_settle_ms', 'thor_recheck'] and t74.count('sysctl_register_oid(') == 1 and
       t74.count('oid_descr = ') == 4 and re.findall(r'oid_arg2 = (\w+)', t74) == ['TSY_SETTLE', 'TSY_RECHECK'] and t74.count('oid_version = SYSCTL_OID_VERSION') == 1 and 'i < 4u' in t74, f'4f T74, T75: four sysctls, write by root only: {kinds}')
stores = re.findall(r'(?:rec->|__atomic_(?!load_n)|\*\s*\w+\s*=(?!=)|reinterpret_cast|asm|Lock|Sleep|panic)[^;]*;', re.sub(r'thor_second_rec \*rec = [^;]*;|sysctl_oid \*o = [^;]*;', '', t74))
want = ['rec->sy) / 1000u);', 'rec->sy, ms) ? 0 : EINVAL;', 'rec->sy, static_cast<unsigned>(word)));',
        'rec->sy, static_cast<unsigned>(word), value) ? 0 : EINVAL;', 'rec->sy)) return;']
report([re.sub(r'\s+', ' ', s) for s in stores] == want and t74.count('if (req->newptr) return EPERM;') == 1 and t74.count('newptr') == 5 and
       t74.count('if (req->newptr && req->newlen != sizeof(int)) return EINVAL;') == 2 and t74.count('if (error || !req->newptr) return error;') == 2 and
       t74.count('return thor_second_switch_set(rec->sy, static_cast<unsigned>(word), value) ? 0 : EINVAL;') == 1,
       f'4g T74: the record is written through thor_second_lim_set and thor_second_switch_set alone, no lock, no pointer cast: {stores}')
report('sysctl' not in rest.replace('registerSysctls(rec);', '').replace('#include <sys/sysctl.h>', '') and rest.count('registerSysctls(rec);') == 1 and 'snprintf' not in rest,
       '4h T74: no sysctl or formatting outside that text')
g = open(a.gopsrc).read()
b0 = g.find('// ---- T49 / B7a: the second instance (secondary).')
b1 = g.find('    IOReturn newUserClient(task_t task', b0)
block = re.sub(r'//[^\n]*', '', g[b0:b1]) if b0 >= 0 and b1 > b0 else ''
hits = [w for w in ('mdp', 'flip(', 'directSlot', 'IODeviceMemory', 'mapDeviceMemory', 'PE_current_console', 'prepare_scanout', 'gpu_offer',
                    'dpu', 'directToBoot', 'gpuWrote', 'native_legacy_transfer_observed') if w in block]
report(len(block) > 2000 and not hits, f'5a second-instance block ({len(block)} chars): no display-controller or console path: {hits}')
sh = g.find('    bool startHardware() override {')
report(sh >= 0 and 0 < g.find('if(secondary)return startSecondHardware();', sh) < g.find('PE_Video video={};IOService *provider=getProvider();', sh),
       '5b startHardware dispatches the second instance before the console and device-memory code')
kq = g.find('    void kickSwapQueue() override {')
report(kq >= 0 and 0 < g.find('if(secondary){kickSecondQueue();return;}', kq) < g.find('kicking=true;native_legacy_ft_mark(1);', kq),
       '5c kickSwapQueue dispatches the second instance before the top display\'s kick')
print('thor-second-no-write:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
raise SystemExit(1 if fails else 0)
