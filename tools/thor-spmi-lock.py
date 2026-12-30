#!/usr/bin/env python3
"""T57: proof that every SPMI arbiter command of ThorFan.o and ThorKeys.o runs under the one lock, and that no PMIC write is made from an
unverified read. Fails closed. Blocking step of gate5.

Object checks (llvm-objdump --macho -d -r), for the three functions that hold a channel pointer (ThorFan spmiReadV and spmiWrite, ThorKeys
obsRead), over the control flow graph with the lock state (free, asked, held) on every path:
  1. a command store (32-bit str to [xN] or [xN, #0x10], the CMD and WDATA0 words, xN not the stack and not object data) happens only
     while the lock is held; `asked` becomes held only on the taken side of the test of thor_spmi_lock's result;
  2. _thor_spmi_unlock is called only while held, the function returns only while free, IOSleep (and any call but IODelay and the two lock
     functions) is made only while free;
  3. each function takes the lock at least once and stores at least once; the command stores are counted.
  4. _thor_spmi_lock / _unlock are called nowhere else in the two objects; _thor_spmi_lock calls lck_mtx_try_lock and lck_mtx_lock
     (what IOLockTryLock / IOLockLock expand to).
Source checks:
  5. ThorFan.cpp: the only stores through a channel pointer are ChanIo::command and ChanIo::wdata; ChanIo is built only in spmiReadV
     (observer page) and spmiWrite (channel page); no register value comes from anywhere but spmiReadV; thor_spmi_read_once is not used;
  6. spmiWrite refuses without gIdent and thor_fan_seen_ok before its command and clears the seen bits; gSeen is set only in spmiReadV
     after rc 0; gIdent is set only from thor_fan_ident_ok; pmicConfigure returns before any plan without gIdent;
  7. ThorKeys.cpp: obsRead goes through thor_spmi_read_once; probe refuses to start without the lock.
  8. ThorFan.h: thor_spmi_read_verified returns 0 only from `if (same)`, bounds THOR_SPMI_GROUP 3, THOR_SPMI_GROUPS 4, THOR_FAN_RETRIES 12,
     THOR_FAN_RETRY_MS 5000.

  thor-spmi-lock.py --objdump llvm-objdump ThorFan.o ThorKeys.o ThorFan.cpp ThorKeys.cpp ThorFan.h
"""
import argparse, re, subprocess, sys
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
for n in ('fan_o', 'keys_o', 'fan_c', 'keys_c', 'fan_h'): p.add_argument(n)
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

INSN = re.compile(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$')
def load(obj):
    r = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', obj], capture_output=True, text=True)
    if r.returncode: raise SystemExit(f'objdump failed: {r.stderr[-400:]}')
    funcs, relocs, where, in_rel = {}, {}, None, False
    for line in r.stdout.splitlines():
        if line.startswith('Relocation information'): in_rel = True; continue
        if in_rel:
            m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
            if m and m.group(4) != 'ADDEND': relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
            continue
        m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
        if m: where = m.group(1); funcs[where] = []; continue
        m = INSN.match(line)
        if m and where: funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
    return funcs, relocs

FREE, ASKED, HELD = 'free', 'asked', 'held'
def target(args):
    m = re.search(r'0x([0-9a-f]+)$', args.split(';')[0].strip())
    return int(m.group(1), 16) if m else None
def callee(addr, args, relocs):
    text = args + ' ' + ' '.join(relocs.get(addr, []))
    for s in ('_thor_spmi_unlock', '_thor_spmi_lock_init', '_thor_spmi_lock', '_IOSleep', '_IODelay'):
        if s in text: return s
    return text.strip()

def base_kind(ins, i, reg, relocs):
    """stack, data (adrp in this function), arg (a pointer argument register or its copy) or chan."""
    if reg in ('sp', 'x29'): return 'stack'
    for j in range(i - 1, -1, -1):
        _, op, args = ins[j]
        dst = args.split(',')[0].strip()
        if dst not in (reg, 'w' + reg[1:]) or re.match(r'st|cmp|cb|tb|b$|b\.|bl', op): continue
        if op in ('adrp', 'adr'): return 'data'
        m = re.match(r'x\d+, (x\d+|sp)$', args)
        if op == 'mov' and m: return base_kind(ins, j, m.group(1), relocs)
        m = re.match(r'x\d+, (x\d+|sp|x29), #', args)
        if op in ('add', 'sub') and m: return base_kind(ins, j, m.group(1), relocs)
        return 'chan'
    return 'arg'

def flow(name, funcs, relocs):
    """Walks every path. Returns (command stores {addr: text}, problems, lock calls)."""
    ins = funcs[name]
    index = {ad: i for i, (ad, _, _) in enumerate(ins)}
    bad, stores, locks, seen = [], {}, set(), set()
    work = [(0, FREE, False)]   # index, lock state, w0 still holds thor_spmi_lock's result
    while work:
        i, st, fresh = work.pop()
        while True:
            if i >= len(ins): bad.append(f'path runs off the end after {ins[-1][0]:x}'); break
            if (i, st, fresh) in seen: break
            seen.add((i, st, fresh))
            ad, op, args = ins[i]
            m = re.match(r'(w\d+|x\d+|wzr), \[(x\d+|sp)(?:, #(0x[0-9a-f]+|\d+))?\]$', args)
            if op in ('str', 'stur') and m and base_kind(ins, i, m.group(2), relocs) == 'chan' and m.group(1)[0] == 'w':
                off = int(m.group(3), 0) if m.group(3) else 0
                if off not in (0, 0x10): bad.append(f'{ad:x}: store at channel offset {off:#x}')
                stores[ad] = f'{op} {args}'
                if st != HELD: bad.append(f'{ad:x}: {op} {args} with the lock {st}')
            elif re.match(r'st[prlu]', op) and op not in ('stp',) and '[' in args:
                b = args.split('[', 1)[1].split(',')[0].rstrip(']!')
                if base_kind(ins, i, b, relocs) == 'chan' and not (op in ('strb', 'sturb')) :
                    bad.append(f'{ad:x}: unclassified store {op} {args}')
            if op in ('ret', 'retab', 'retaa'):
                if st != FREE: bad.append(f'{ad:x}: returns with the lock {st}')
                break
            if op.startswith('bl'):
                c = callee(ad, args, relocs)
                if c == '_thor_spmi_lock':
                    if st != FREE: bad.append(f'{ad:x}: lock taken while {st}')
                    st, fresh = ASKED, True; locks.add(ad); i += 1; continue
                if c == '_thor_spmi_unlock':
                    if st != HELD: bad.append(f'{ad:x}: unlock while {st}')
                    st = FREE
                elif c != '_IODelay' and st != FREE: bad.append(f'{ad:x}: call {c[:60]} with the lock {st}')
                fresh = False; i += 1; continue
            if op == 'brk': break
            if op == 'b':
                t = target(args)
                if t is None or t not in index: bad.append(f'{ad:x}: tail call {args} with the lock {st}') if st != FREE else None; break
                i = index[t]; continue
            if op.startswith('b.') or op in ('cbz', 'cbnz', 'tbz', 'tbnz'):
                t = target(args)
                if t not in index: bad.append(f'{ad:x}: branch out {op} {args}'); break
                taken = fall = st
                if fresh and st == ASKED and re.match(r'[wx]0, ', args) and op[0] in 'ct':
                    zero, one = FREE, HELD
                    taken, fall = (zero, one) if op in ('cbz', 'tbz') else (one, zero)
                work.append((index[t], taken, False))
                st, fresh = fall, False; i += 1; continue
            if fresh and args.split(',')[0].strip() in ('w0', 'x0') and not op.startswith('st') and op not in ('cmp', 'tst'):
                fresh = False
            i += 1
    return stores, sorted(set(bad)), locks

def check_object(obj, want):
    funcs, relocs = load(obj)
    report(sum(map(len, funcs.values())) > 200, f'{obj}: {sum(map(len, funcs.values()))} instructions in {len(funcs)} functions')
    names = {}
    for key, nstores in want.items():
        name = next((f for f in funcs if key in f), None)
        report(name is not None, f'function {key} present: {name}')
        if not name: continue
        names[name] = 1
        stores, bad, locks = flow(name, funcs, relocs)
        report(not bad and len(stores) >= nstores and len(locks) >= 1,
               f'1-3 {key}: {len(stores)} command stores {sorted(stores.values())}, {len(locks)} lock sites, all held; problems {bad[:6]}')
    users = sorted(f for f in funcs for ad, op, args in funcs[f] if op.startswith('bl') and
                   callee(ad, args, relocs) in ('_thor_spmi_lock', '_thor_spmi_unlock') and f not in names)
    report(not users, f'4 the lock is taken nowhere else in {obj.split("/")[-1]}: {users}')
    return funcs, relocs

funcs, relocs = check_object(a.fan_o, {'spmiReadV': 1, 'spmiWrite': 2})
lk = ' '.join(args + ' ' + ' '.join(relocs.get(ad, [])) for ad, op, args in funcs.get('_thor_spmi_lock', []))
report('_lck_mtx_try_lock' in lk and '_lck_mtx_lock' in lk, '4 _thor_spmi_lock takes the IOLock (IOLocks.h: lck_mtx_try_lock, then lck_mtx_lock)')
check_object(a.keys_o, {'obsRead': 1})

strip = lambda s: re.sub(r'//[^\n]*', '', s)
fan, keys, hdr = (strip(open(f).read()) for f in (a.fan_c, a.keys_c, a.fan_h))
def body(src, head):
    i = src.find(head)
    if i < 0: return ''
    j = src.index('{', i); d = 0
    for k in range(j, len(src)):
        d += (src[k] == '{') - (src[k] == '}')
        if not d: return src[j:k + 1]
    return ''
asg = re.findall(r'\bch\[[^\]]*\]\s*=[^=][^;]*;', fan)
rv, wr, pc = body(fan, 'int spmiReadV('), body(fan, 'int spmiWrite('), body(fan, 'void pmicConfigure(')
report(asg == ['ch[THOR_FAN_ARB_CMD / 4] = cmd;', 'ch[THOR_FAN_ARB_WDATA0 / 4] = value;'] and len(re.findall(r'\bChanIo io\b', fan)) == 2 and
       'ChanIo io = {reinterpret_cast<volatile uint32_t *>(gArb.obs[kind].va' in rv and 'ChanIo io = {reinterpret_cast<volatile uint32_t *>(gArb.chn[kind].va' in wr and
       'thor_spmi_read_once' not in fan and fan.count('thor_spmi_read_verified(') == 1 and fan.count('thor_spmi_write_once(') == 1 and
       'thor_fan_obs_cmd_ok(' in rv and 'spmiRead(' not in fan, f'5 ThorFan.cpp: channel stores {asg}, one verified read path, one write path')
g = wr.find('if (!gIdent || !thor_fan_seen_ok(gSeen[kind], off, len)) {bump(TF_REF_SPMI); return 8;}')
c = wr.find('gSeen[kind] = static_cast<uint8_t>(gSeen[kind] & ~thor_fan_seen_bits(off, len));')
w = wr.find('thor_spmi_write_once(')
o = wr.find('thor_fan_spmi_store_ok(')
sets = re.findall(r'gSeen\[\w+\] = [^;]*;', fan)
idents = re.findall(r'gIdent = [^;]*;', fan)
report(0 < o < g < c < w and len(sets) == 3 and 'if (!rc) gSeen[kind] = static_cast<uint8_t>(gSeen[kind] | thor_fan_seen_bits(off, 1));' in rv and
       idents == ['gIdent = false;', 'gIdent = thor_fan_ident_ok(gReg[THOR_FAN_LPG], gReg[THOR_FAN_GPIO]) != 0;'],
       f'6 spmiWrite: allow-list, then identity and verified read, then the command; gSeen writers {len(sets)}, gIdent writers {len(idents)}')
i1, i2 = pc.find('if (!gIdent) {'), pc.find('thor_fan_gpio_plan(')
report(0 < i1 < i2 and 'return;' in pc[i1:pc.find('}', i1)], '6 pmicConfigure returns before the first plan without the identity bytes')
ob, pr = body(keys, 'int obsRead('), body(keys, 'void thor_keys_probe(void) {')
report('return thor_spmi_read_once(io, cmd, value, &note);' in ob and keys.count('ObsIo io') == 1 and '!thor_spmi_lock_init()' in pr and
       pr.find('!thor_spmi_lock_init()') < pr.find('kernel_thread_start'), '7 ThorKeys.cpp: obsRead through thor_spmi_read_once; no thread without the lock')
vb = body(hdr, 'inline int thor_spmi_read_verified(')
defs = {n: ' '.join(re.findall(rf'#define {n} (\d+)u', hdr))
        for n in ('THOR_SPMI_GROUP', 'THOR_SPMI_GROUPS', 'THOR_FAN_RETRIES', 'THOR_FAN_RETRY_MS')}
report(vb.count('return 0;') == 1 and 'if (same) {*value = v; return 0;}' in vb and vb.count('*value') == 1 and
       vb.count('io.lock()') == 1 and vb.count('io.unlock();') == 1 and list(defs.values()) == ['3', '4', '12', '5000'],
       f'8 verified read returns a value only from two equal reads; bounds {defs}')
print('ALL PASS' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
