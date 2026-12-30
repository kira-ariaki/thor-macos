#!/usr/bin/env python3
"""T62: proof that the Thor build cannot start or stop the audio DSP and that the thor-adsp=1 survey only reads. Fails closed. Blocking
step of gate5.

Objects (llvm-objdump --macho -d -r):
  1. AdspProbe.o: no smc / hvc; none of the functions a DSP start needs is referenced (firmware reader, MDT, SMEM allocation, SMP2P out,
     QMP, RPMh, cmd-db, GLINK link, interrupt attach, the message router); thor_adsp_probe and thor_adsp_refuse are; sheng_adsp_send holds
     the owner number 32778 of the allow-list.
  2. BatteryProbe.o: no reference to the ShengBattery static initializer; sheng_battery_probe calls only the argument parser and
     thor_adsp_refuse.
  3. ThorAdsp.o: referenced symbols are on an allow-list without any writer; no smc / hvc / msr / sys / dc / ic; every store has a base
     that is the stack or native_thor_adsp on every path; exactly three IODeviceMemory::withRange calls with the three windows of
     ThorAdsp.h, each followed by map options 0x1101 (anywhere, uncached, read-only).
  4. No given object builds the PAS_SHUTDOWN function number 0x42000206.
Sources, as the preprocessor sees them with THOR_ADSP_LOCK 1 and THOR_ADSP_START not defined (the default in the three files; nothing in scripts, configs or board.toml sets it):
  5. AdspProbe.cpp: no asm smc; scm, wr and shutdownDsp touch nothing; start, startGlink and adspThread return first; sheng_adsp_probe
     returns before the first thread or channel of the DSP; the carve-out is Thor's; sheng_adsp_send checks the queue's copy.
  6. No file under package/ or drivers/ names PAS_SHUTDOWN or its number (tests and QcomScm.h's definition excepted); the files with an
     smc are the known ones, by path. In the driver submodules (the Mac build host tree): NativeUfs.cpp's are PSCI off / reset, arm-smccc.h is unused.
  7. ThorAdsp.h: windows, carve-outs, the policy and the allow-list masks are the approved values; ThorAdsp.cpp has one withRange and one
     map, read-only.

With --start the objects must be those of a start build (THOR_ADSP_START=1): secure call instructions in one function only, the one behind the
allow-list (the source has one, 6e); the start sequence is referenced; ThorAdsp.o may also call thor_adsp_bringup and store its gBatt; ThorBattery.o is there and
sends through sheng_adsp_send only. Every source check stays. Objects of the other build fail in either mode.

  thor-adsp-lock.py [--start] --objdump llvm-objdump --root BOARD_ROOT --objects DIR [MORE.o ...]      (DIR holds AdspProbe.o, BatteryProbe.o, ThorAdsp.o)
"""
import argparse, re, subprocess
from pathlib import Path
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('--start', action='store_true')
p.add_argument('--root', required=True); p.add_argument('--objects', required=True); p.add_argument('more', nargs='*')
a = p.parse_args()
root, objects = Path(a.root), Path(a.objects)
fails = 0


def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')


class Obj:
    def __init__(self, path):
        r = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', str(path)], capture_output=True, text=True)
        if r.returncode:
            raise SystemExit(f'objdump {path}: {r.stderr[-300:]}')
        t = subprocess.run([a.objdump, '--macho', '--syms', str(path)], capture_output=True, text=True, check=True).stdout
        self.undefined = {l.split()[-1] for l in t.splitlines() if '*UND*' in l}
        self.funcs, self.relocs, where, rel = {}, {}, None, False
        for line in r.stdout.splitlines():
            if line.startswith('Relocation information'):
                rel = True; continue
            if rel:
                m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
                if m and m.group(4) != 'ADDEND':
                    self.relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
                continue
            m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
            if m:
                where = m.group(1); self.funcs[where] = []; continue
            m = re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)
            if m and where:
                self.funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
        self.count = sum(map(len, self.funcs.values()))

    def ops(self):
        return ((f, op, args) for f, ins in self.funcs.items() for _, op, args in ins)


SECURE = ('smc', 'hvc')
probe, battery, survey = (Obj(objects / n) for n in ('AdspProbe.o', 'BatteryProbe.o', 'ThorAdsp.o'))

# 1
report(probe.count > 1000, f'1a AdspProbe.o: {probe.count} instructions')
secure = [f for f, op, _ in probe.ops() if op in SECURE]
if a.start: report(len(set(secure)) == 1 and re.search(r'thorSmc|3scm', secure[0]) is not None, f'1b start build, AdspProbe.o: secure call instructions only in thorSmc or scm ({secure[:4]})')   # the compiler may copy the one of the source (6e)
else: report(not secure, f'1b AdspProbe.o: no secure call instruction ({secure[:4]})')
START = re.compile(r'^_(qcom_(mdt|qmp|rpmh|rsc|cmd_db|glink)\w*|qcom_smem_alloc|qcom_smp2p_(init_out|add_entry|service|set\w*)|sheng_fw_\w+|sheng_qrtr_\w+|armcpu_spi_\w+)$')
hits = sorted(s for s in probe.undefined if START.match(s))
if a.start: report({'_qcom_mdt_metadata', '_qcom_rpmh_active_request', '_qcom_smem_alloc', '_thor_battery_start'} <= probe.undefined and '_thor_adsp_bringup' in probe.funcs, f'1c start build, AdspProbe.o: holds the start sequence ({len(hits)} references)')
else: report(not hits, f'1c AdspProbe.o: nothing of the start sequence is referenced ({hits[:6]})')
report({'_thor_adsp_probe', '_thor_adsp_refuse'} <= probe.undefined, '1d AdspProbe.o: asks thor_adsp_probe, counts through thor_adsp_refuse')
report('_sheng_adsp_send' in probe.funcs and any(re.search(r'#(0x800a|32778)\b', x) for _, _, x in probe.ops()), '1e the battery manager owner 32778 of the send allow-list is compared')

# 2
report('__GLOBAL__sub_I_ShengBattery.cpp' not in battery.undefined, '2a BatteryProbe.o: ShengBattery is not initialized from here')
calls = {n for at, op, _ in battery.funcs.get('_sheng_battery_probe', []) if op in ('bl', 'b') for n in battery.relocs.get(at, [])}
report('_sheng_battery_probe' in battery.funcs and calls <= {'_PE_parse_boot_argn', '_thor_adsp_refuse', '___stack_chk_fail'}, f'2b sheng_battery_probe calls {sorted(calls)}')

# 3
ALLOW = {'_IOLog', '_IOSleep', '_PE_parse_boot_argn', '__ZN14IODeviceMemory9withRangeEyy', '_absolutetime_to_nanoseconds', '_arm_vm_outside_range',
         '_current_thread', '_gPhysBase', '_gPhysSize', '_kernel_thread_start', '_mach_absolute_time', '_native_thor_input_keys', '_native_thor_keys',
         '_qcom_smem_find', '_qcom_smem_partition', '_qcom_smp2p_check_in', '_qcom_smp2p_find_in', '_qcom_smp2p_in_value', '_thread_deallocate',
         '_thread_set_thread_name', '___stack_chk_fail', '___stack_chk_guard', '_memset', '_bzero'}
if a.start: ALLOW |= {'_thor_adsp_bringup'}
# arm64e: l_<symbol>.ptrauth is the signed pointer of a function taken by address.
signed = {m.group(1): s for s in survey.undefined if (m := re.fullmatch(r'l(_\S+)\.ptrauth', s))}
extra = sorted({s for s in survey.undefined - set(signed.values()) if s not in ALLOW} | {s for n, s in signed.items() if n not in ALLOW and n not in survey.funcs})
report(survey.count > 200 and not extra, f'3a ThorAdsp.o: {survey.count} instructions, {len(survey.undefined)} referenced symbols, outside the allow-list: {extra}')
system = [(f, op) for f, op, _ in survey.ops() if op in SECURE + ('msr', 'sys', 'sysl', 'dc', 'ic', 'at', 'tlbi')]
report(not system, f'3b ThorAdsp.o: no secure call, system register write or cache instruction ({system[:4]})')
STORE = re.compile(r'^(st(?!g)\w+|swp\w*|cas\w*|ldadd\w*|ldset\w*|ldclr\w*|ldeor\w*|lds(max|min)\w*|ldu(max|min)\w*)$')
CALL = ('bl', 'blr', 'blraa', 'blraaz', 'blrab', 'blrabz')
OWN = {'_native_thor_adsp'} | ({'__ZN12_GLOBAL__N_1L5gBattE', '__ZN12_GLOBAL__N_15gBattE'} if a.start else set())


def xr(r):
    return 'x' + r[1:] if r[:1] == 'w' and r[1:].isdigit() else r


def stores(obj, name):
    """Stores of a function whose base is not the stack and not, on every path, an address inside native_thor_adsp."""
    ins = obj.funcs[name]
    index = {at: i for i, (at, _, _) in enumerate(ins)}
    state, bad, n, work = {0: frozenset()}, {}, set(), [0]
    while work:
        i = work.pop()
        own = set(state[i])
        at, op, args = ins[i]
        regs = [xr(r) for r in re.findall(r'\b([wx]\d+|sp|x29)\b', args)]
        if STORE.match(op):
            m = re.search(r'\[(\w+)', args)
            n.add(at)
            base = xr(m.group(1)) if m else None
            if base in ('sp', 'x29') or base in own: bad.pop(at, None)
            else: bad[at] = f'{name}+{at - ins[0][0]:x}: {op} {args}'
            # A pre / post-indexed base stays inside the array; atomics and exclusives write their result register.
            if not op.startswith('st') and len(regs) > 1: own.discard(regs[1])
        elif op in CALL:
            own -= {f'x{r}' for r in range(19)}
        elif op == 'adrp':
            (own.add if OWN & set(obj.relocs.get(at, [])) and 'GOT' not in args else own.discard)(regs[0])
        elif op in ('add', 'mov') and len(regs) > 1 and regs[1] in own and (op == 'mov' or len(regs) == 2):
            own.add(regs[0])
        elif regs and not op.startswith(('cmp', 'cmn', 'tst', 'ccm', 'cb', 'tb', 'b')):
            own.discard(regs[0])
            if op.startswith('ldp') and len(regs) > 1: own.discard(regs[1])
        nexts = []
        if op not in ('b', 'ret', 'retab', 'retaa', 'br', 'braa', 'brk'): nexts.append(i + 1)
        if op == 'b' or op.startswith(('b.', 'cb', 'tb')):
            t = re.search(r'0x([0-9a-f]+)\s*$', args)
            if t and int(t.group(1), 16) in index: nexts.append(index[int(t.group(1), 16)])
        for j in nexts:
            if j >= len(ins): continue
            new = frozenset(own) if j not in state else state[j] & own
            if j not in state or new != state[j]:
                state[j] = new; work.append(j)
    return len(n), list(bad.values())


total, wrong = 0, []
for f in survey.funcs:
    if not survey.funcs[f]: continue
    c, b = stores(survey, f)
    total += c; wrong += b
report(('_thor_adsp_bringup' in survey.undefined) == a.start, f'3g ThorAdsp.o: {"calls" if a.start else "does not call"} thor_adsp_bringup')
report(total > 10 and not wrong, f'3c ThorAdsp.o: {total} stores, all to the stack or native_thor_adsp (others: {wrong[:4]})')
WINDOWS = [(0x81d00000, 0x200000), (0xc300000, 0x400), (0x17a20000, 0x1000)]
found, options = [], []
for f, ins in survey.funcs.items():
    imm = {}
    for i, (at, op, args) in enumerate(ins):
        m = re.match(r'(\w+), #(-?0x[0-9a-f]+|-?\d+)(?:, lsl #(\d+))?$', args)
        if m and op in ('mov', 'movz', 'movk'):
            r, v, s = xr(m.group(1)), int(m.group(2), 0), int(m.group(3) or 0)
            mask = 0xffffffff if m.group(1)[0] == 'w' else (1 << 64) - 1
            imm[r] = (imm.get(r, 0) & ~(0xffff << s) | v << s) & mask if op == 'movk' else (v << s) & mask
        if op == 'bl' and any('withRange' in n for n in survey.relocs.get(at, [])):
            found.append((imm.get('x0'), imm.get('x1')))
            rest = [x for _, o, x in ins[i + 1:i + 14] if o in ('mov', 'movz') and re.match(r'w1, #', x)]
            options.append(rest[0].split('#')[1] if rest else None)
report(sorted(found, key=str) == sorted(WINDOWS, key=str), f'3d ThorAdsp.o: windows {[(hex(x or 0), hex(y or 0)) for x, y in found]}')
report(len(options) == 3 and all(o is not None and int(o, 0) == 0x1101 for o in options), f'3e ThorAdsp.o: map options {options}')

if a.start:
    client = Obj(objects / 'ThorBattery.o')
    outside = sorted(s for s in client.undefined if re.search(r'ucsi|battmgr|qrtr|glink|qcom_|IODeviceMemory|scm|rpmh', s))
    report('_sheng_adsp_send' in client.undefined and not outside and not [1 for _, op, _ in client.ops() if op in SECURE],
           f'3f start build, ThorBattery.o: sends through sheng_adsp_send, maps nothing, no secure call ({outside})')
else: report(not (objects / 'ThorBattery.o').exists(), '3f no ThorBattery.o in the default build')

# 4
bad = []
extra_objects = [Path(m) for m in a.more]
for path in sorted(set(objects.glob('*.o')) | set(extra_objects)):
    o = Obj(path)
    for f, ins in o.funcs.items():
        low = {}
        for _, op, args in ins:
            m = re.match(r'(\w+), #(0x[0-9a-f]+)(?:, lsl #(\d+))?$', args)
            if not m: continue
            r, v, s = xr(m.group(1)), int(m.group(2), 16), int(m.group(3) or 0)
            if op in ('mov', 'movz'): low[r] = v << s
            elif op == 'movk': low[r] = low.get(r, 0) & ~(0xffff << s) | v << s
            if low.get(r) in (0x42000206, 0x02000206, 0xc2000206): bad.append(f'{path.name}:{f}')
report(not bad, f'4 no object builds the PAS_SHUTDOWN number ({bad[:4]})')


# 5..7: sources with the THOR_ADSP_LOCK conditionals resolved to 1, comments and strings' contents out
def resolved(path, start=False):
    text = path.read_text(errors='replace')
    text = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group(0).count('\n'), text, flags=re.S)
    out, stack = [], []   # stack: [ours, taken]
    for line in text.splitlines():
        line = re.sub(r'(?<!:)//.*$', '', line)
        m = re.match(r'\s*#\s*(ifdef|ifndef|if|elif|else|endif)\b\s*(.*)', line)
        if m:
            d, c = m.group(1), m.group(2).strip()
            if d in ('if', 'ifdef', 'ifndef'):
                stack.append([True, (d == 'ifndef') != start] if d != 'if' and c == 'THOR_ADSP_START' else [True, c == 'THOR_ADSP_LOCK'] if d == 'if' and c in ('THOR_ADSP_LOCK', '!THOR_ADSP_LOCK') else [False, True])
            elif d == 'elif' and stack[-1][0]: raise SystemExit(f'{path.name}: #elif on THOR_ADSP_LOCK')
            elif d == 'else' and stack[-1][0]: stack[-1][1] = not stack[-1][1]
            elif d == 'endif': stack.pop()
            continue
        if all(t for _, t in stack): out.append(line)
    return '\n'.join(out)


def body(text, head):
    if text.count(head) != 1: return None
    i = text.index(head) + len(head)
    depth, j = 1, i
    while depth:
        depth += {'{': 1, '}': -1}.get(text[j], 0); j += 1
    return re.sub(r'\s+', ' ', text[i:j - 1]).strip()


pkg = root / 'package'
DEFAULT = '#ifndef THOR_ADSP_LOCK\n#define THOR_ADSP_LOCK 1\n#endif\n#if THOR_ADSP_LOCK != 0 && THOR_ADSP_LOCK != 1\n#error'
gates = ('AdspProbe.cpp', 'BatteryProbe.cpp', 'VideoProbe.cpp', 'FingerprintProbe.cpp', 'QcomDevAuth.cpp', 'ShengDevauthProbe.cpp')
report(all((pkg / n).read_text().count(DEFAULT) == 1 and (pkg / n).read_text().count('define THOR_ADSP_LOCK') == 1 for n in gates), f'5a THOR_ADSP_LOCK is 1 by default in {gates}')
setters = [str(f.relative_to(root)) for d in ('scripts', 'configs', 'c4', 'board.toml', 'porting.toml', 'package', 'drivers') if (root / d).exists()
           for f in ([root / d] if (root / d).is_file() else sorted((root / d).rglob('*')))
           if f.is_file() and f.suffix in ('.py', '.sh', '.toml', '.config', '.h', '.c', '.cpp', '.json', '.mk') and f.name not in gates
           and re.search(r'(-D\s*|define\s+|undef\s+)THOR_ADSP_LOCK', f.read_text(errors='replace'))]
report(not setters, f'5b nothing else sets THOR_ADSP_LOCK ({setters})')
# THOR_ADSP_START: defined by no source; passed only by the two build scripts, and there only when their environment has THOR_ADSP_START=1.
# (Objects of such a build fail 1b and 1c.)
GUARD = "THOR_START = ['-DTHOR_ADSP_START=1'] if os.environ.get('THOR_ADSP_START') == '1' else []"
# gate5.sh hands it to its host tests, by this one line and only when its own environment has it.
GATE = 'ADSP_MODE=; ADSP_DEF=; [ "${THOR_ADSP_START:-}" = 1 ] && { ADSP_MODE=--start; ADSP_DEF=-DTHOR_ADSP_START=1; }'
starters = []
for d in ('scripts', 'configs', 'c4', 'board.toml', 'porting.toml', 'package', 'drivers'):
    for f in ([root / d] if (root / d).is_file() else sorted((root / d).rglob('*'))):
        if not f.is_file() or f.suffix not in ('.py', '.sh', '.toml', '.config', '.h', '.c', '.cpp', '.json', '.mk') or 'tests' in f.parts: continue
        t = f.read_text(errors='replace')
        if f.name in ('build-gop-legacy-display.py', 'build-gop-legacy-display-27.py'): t = t.replace(GUARD, '')
        if f.relative_to(root).as_posix() == 'c4/gate5.sh': t = t.replace(GATE, '', 1)
        if re.search(r'(-D\s*|define\s+|undef\s+)THOR_ADSP_START\b', t): starters.append(str(f.relative_to(root)))
report(not starters, f'5l THOR_ADSP_START is set only by the guarded line of the build scripts ({starters})')
src = resolved(pkg / 'AdspProbe.cpp')
report('smc #0' not in src and 'hvc #0' not in src, '5c AdspProbe.cpp: no smc on Thor')
R = 'thorRefuse(THOR_ADSP_KIND_START, '
for head, want in (('ScmResult scm(uint32_t command, uint32_t, uint64_t, uint64_t, uint64_t) {', R + 'command); return {-1, 0};'),
                   ('void wr(const Window &, uint64_t, uint32_t) {', ''), ('void shutdownDsp(bool, bool) {', R + '0);')):
    report(body(src, head) == want, f'5d {head.split("(")[0]}: {body(src, head)!r}')
for head, want in (('bool start() {', R + '0); return false;'), ('bool startGlink() {', 'return false;'),
                   ('void adspThread(void *arg, wait_result_t) {', R + '0); return;')):
    report((body(src, head) or '').startswith(want), f'5e {head.split("(")[0]} returns first')
entry = body(src, 'extern "C" void sheng_adsp_probe(void) {') or ''
cut = entry.find('s9u_aud_start(); return; ')
live = entry[:cut] if cut >= 0 else entry
report(cut > 0 and live.startswith('if (thor_adsp_probe()) return;') and live.count('{') == live.count('}') and
       not re.search(r'kernel_thread_start|adspThread|gS9u|gClientLock|sheng_qrtr|sheng_adsp_channel', live), '5f sheng_adsp_probe asks thor_adsp_probe first and never reaches the DSP thread')
report(len(re.findall(r'\badspThread\b', src)) == entry.count('adspThread') + 1, '5g adspThread is started nowhere else')
report('kAdspBase = THOR_ADSP_BASE, kAdspSize = THOR_ADSP_SIZE,' in src and '0x4680000' not in src and 'gAdspBytes = S9U_ADSP_SIZE' not in src and
       re.search(r'gAdspBytes = kAdspSize;', src) is not None, '5h the carve-out is THOR_ADSP_SIZE')
s = re.sub(r'\s+', ' ', src)
i, j, k = (s.find(x) for x in ('memcpy(m.data, data, length);', 'if (!thor_adsp_send_ok(c->name, m.data, length)) {', 'c->count++;'))
report(0 < i < j < k and 'return THOR_ADSP_SEND_REFUSED;' in s[j:k] and s.count('c->count++') == 1, '5i sheng_adsp_send checks the queued copy before it counts it')
b = body(resolved(pkg / 'BatteryProbe.cpp'), 'extern "C" void sheng_battery_probe(void) {') or ''
report(re.match(r'unsigned asked = 0; if \(PE_parse_boot_argn\("battery", [^;]*\) thor_adsp_refuse\([^;]*\); return;', b) is not None, '5j sheng_battery_probe returns before ShengBattery')
e = body(resolved(pkg / 'BatteryProbe.cpp'), 'extern "C" void sheng_battery_probe_early(void) {') or ''
report(e.startswith('if (thor_adsp_claims()) return;'), '5k sheng_battery_probe_early returns when thor-adsp is set')

named, smc = [], set()
for d in ('package', 'drivers'):
    for f in sorted((root / d).rglob('*')):
        if f.suffix not in ('.c', '.cpp', '.h', '.S', '.inc') or 'tests' in f.parts or 'Tests' in f.name or 'Test' in f.parts: continue
        t = resolved(f)
        if f.name == 'QcomScm.h': t = re.sub(r'#define QCOM_SCM_PAS_SHUTDOWN 0x06u', '', t)
        if re.search(r'PAS_SHUTDOWN|0x[4c]?2000206\b|0x02000206\b|kScmPil\((0x0?6|6)u?\)', t): named.append(f.name)
        if re.search(r'"\s*(smc|hvc)\b', t): smc.add(f.relative_to(root).as_posix())
report(not named, f'6a PAS_SHUTDOWN is named nowhere on Thor ({named})')
# The same for the sources of a start build, which has one more secure call site: ThorAdspRun.inc, behind thor_adsp_scm_ok.
named, more = [], set()
for f in sorted(pkg.rglob('*')):
    if f.suffix not in ('.c', '.cpp', '.h', '.S', '.inc') or 'tests' in f.parts or 'Tests' in f.name: continue
    t = resolved(f, True)
    if f.name == 'QcomScm.h': t = re.sub(r'#define QCOM_SCM_PAS_SHUTDOWN 0x06u', '', t)
    if re.search(r'PAS_SHUTDOWN|0x[4c]?2000206\b|0x02000206\b|kScmPil\((0x0?6|6)u?\)', t): named.append(f.name)
    if re.search(r'"\s*(smc|hvc)\b', t): more.add(f.relative_to(root).as_posix())
run = resolved(pkg / 'ThorAdspRun.inc', True)
report(not named and more - smc == {'package/ThorAdspRun.inc'} and run.count('"smc #0"') == 1 and run.count('thorSmc(') == 2 and
       'if (!gThorRun || gThorHold || !thor_adsp_scm_ok(command, arginfo, a, b, c)) {thorRefuse(THOR_ADSP_KIND_START, command); return {-1, 0};}' in run,
       f'6e start build: PAS_SHUTDOWN named nowhere ({named}), one more secure call, behind its allow-list ({sorted(more - smc)})')
probe_src = resolved(pkg / 'AdspProbe.cpp', True)
report(body(probe_src, 'void shutdownDsp(bool, bool) {') == 'native_thor_adsp[TA_SHUT] = native_thor_adsp[TA_SHUT] + 1;' and
       (body(probe_src, 'void wr(const Window &w, uint64_t at, uint32_t value) {') or '').startswith('if (!gThorRun) return;'),
       '6f start build: shutdownDsp only counts, nothing is stored before every check passed')
UFS, SMCCC = 'drivers/ShengUfs/NativeUfs.cpp', 'drivers/Ath12kWifi/deps/linux/include/linux/arm-smccc.h'   # submodules: only in the Mac build host's tree
report(smc <= {'package/BootReset.c', 'package/GpuPowerProbe.cpp', 'package/VideoProbe.cpp', UFS, SMCCC}, f'6b files with a secure call: {sorted(smc)}')
if UFS in smc:   # PSCI SYSTEM_OFF / SYSTEM_RESET only: every smc has its own x0, a constant or poffPsci's argument, which BootPoff.h alone gives
    u, b = resolved(root / UFS), resolved((root / UFS).with_name('BootPoff.h'))
    x0 = re.findall(r'x0 __asm__ \("x0"\) = (\w+)', u)
    ok = len(x0) == len(re.findall(r'"\s*(?:smc|hvc)\b', u)) and set(x0) <= {'0x84000009ULL', 'fid'} and x0.count('fid') <= 1
    if 'fid' in x0:
        ok = ok and re.findall(r'\bpoffPsci\b[^;{]*[;{]', u) == ['poffPsci (uint32_t fid)\n{', 'poffPsci};'] and 'gPoffOps = {poffSync, poffBegin, poffMark, poffPsci};' in u
        ok = ok and re.findall(r'S9uPoff(?:Off|Reset) = (\w+)', b) == ['0x84000008u', '0x84000009u'] and set(re.findall(r'->psci\((\w+)\)', b)) == {'S9uPoffOff', 'S9uPoffReset'} and b.count('->psci') == 2 and u.count('psci (') == 0
    report(ok, f'6c NativeUfs.cpp: its {len(x0)} secure calls are PSCI off / reset ({sorted(set(x0))})')
if SMCCC in smc:
    users = [f.relative_to(root).as_posix() for d in ('package', 'drivers') for f in (root / d).rglob('*') if f.suffix in ('.c', '.cpp', '.h', '.S', '.inc') and
             f != root / SMCCC and re.search(r'\barm_smccc_|SMCCC_SMC_INST', f.read_text(errors='replace'))]
    report(not users, f'6d the macros of arm-smccc.h are used nowhere ({users[:3]})')
h = resolved(pkg / 'ThorAdsp.h')
VALUES = {'THOR_ADSP_DTB_BASE': '0x9e980000ull', 'THOR_ADSP_DTB_SIZE': '0x80000ull', 'THOR_ADSP_BASE': '0x9ea00000ull', 'THOR_ADSP_SIZE': '0x4080000ull',
          'THOR_ADSP_SMEM_PHYS': '0x81d00000ull', 'THOR_ADSP_SMEM_BYTES': '0x200000u', 'THOR_ADSP_AOSS_PHYS': '0xc300000ull', 'THOR_ADSP_AOSS_BYTES': '0x400u',
          'THOR_ADSP_RSC_PHYS': '0x17a20000ull', 'THOR_ADSP_RSC_BYTES': '0x1000u', 'THOR_ADSP_BM_BYTES': '24u', 'THOR_ADSP_BM_OWNER': '32778u',
          'THOR_ADSP_BM_BATTERY_GET': '0x30u', 'THOR_ADSP_BM_USB_GET': '0x32u',
          'THOR_ADSP_BM_BATTERY_PROPS': hex(sum(1 << x for x in (0, 2, 3, 4, 7, 9, 10, 12, 14, 15, 16, 17))) + 'u',
          'THOR_ADSP_BM_USB_PROPS': hex(sum(1 << x for x in (0, 1, 3, 5, 6, 7))) + 'u'}
wrong = [n for n, v in VALUES.items() if re.findall(rf'#define {n} (\S+)', h) != [v]]
report(not wrong, f'7a ThorAdsp.h: {len(VALUES)} approved values (wrong: {wrong})')
report('{return !level ? THOR_ADSP_OFF : level == 1u ? THOR_ADSP_SURVEY : THOR_ADSP_REFUSED;}' in h, '7b only thor-adsp=1 is the survey; every other non-zero value is refused')
c = resolved(pkg / 'ThorAdsp.cpp')
report(c.count('withRange(') == 1 and re.findall(r'->map\(([^)]*)\)', c) == ['kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly'], '7c ThorAdsp.cpp: one mapper, read-only')
print(f'thor-adsp-lock{" (start build)" if a.start else ""}: {"PASS" if not fails else f"{fails} FAIL"}')
raise SystemExit(1 if fails else 0)
