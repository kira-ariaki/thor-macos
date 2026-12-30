#!/usr/bin/env python3
"""T44 thor-bdisp=7 (round B5): proof that B5's writes are exactly its static allow-list, that its scanout source is only the buffer
DarwinBoot handed over (validated and sealed by ThorBmem), and that nothing else changed for modes 3/6. Fails closed. Blocking step of gate5
(next to thor-bdsi-no-write.py and thor-bmem-no-write.py, which keep checking the one guarded store site and the one buffer map site).

Checks on the compiled objects (llvm-objdump --macho -d -r):
  1. ThorBdsi.o and ThorBmem.o form no fixed buffer address: no immediate 0xb880 / 0xa800 in the high half (0xb8800000 is splash BSData,
     0xa8000000 is where T43's DarwinBoot happened to put the buffer; both must come from the record, never a literal);
  2. ThorBdsi.o maps no memory descriptor (no withAddressRange / withPhysicalAddress / IOMemoryDescriptor relocation): the buffer is
     only mapped in ThorBmem.o; ThorBdsi.o reaches it only through _thor_bmem_b5_prepare / _thor_bmem_b5_sealed_pa;
  3. ThorBdsi.o defines _thor_bdsi5_pre and _thor_bdsi5_hold; ThorBmem.o defines _thor_bmem_b5_prepare and _thor_bmem_b5_sealed_pa.
Checks on the sources:
  4. ThorBdsi.h thor_bdsi5_regs is exactly the 24 (window, offset, on, off) entries below (T46: DMA0 +0x134 off 0xf, measured T45; 4h: the
     only values for that offset are 0x9 and 0xf); SRC0 has on = off = 0 and thor_bdsi5_reg_ok
     refuses it before the table; no CTL_1 +0xe0/+0xe4, INTF_1 0x08c/0x094/0x0b8, TPG, INTF_2, PINGPONG_2 or MDP top entry; the read-write
     windows are dispcc/DSI0/PHY0/INTF_1/DMA0/CTL_1/LM_2 and the B5 ones exist only in mode 7; unknown modes have no window;
     thor_bdsi_addr_mode admits thor_bdsi5_reg_ok only in mode 7;
  5. thor_bdsi5_admit: mode 7 only; SRC0 only at step THOR_BDSI5_UP with value == the armed pa == the buffer sealed now, once; its undo
     only after it was issued; thor_bdsi5_arm takes the pa only through thor_bmem_map_ok; the up order and the undo slot list are the
     fixed ones below (TE off before the CTL_1 clear, a fresh INTF_FLUSH/FLUSH pair, SRC0 = 0 last of the pipe, then B4c's teardown);
  6. thor_bdsi5_plan: every undo slot is attempted (no break in the undo loop), the plan never writes the buffer and never unmaps it;
     thor_bdsi5_begin refuses on any buffer why or a pa that is not the sealed one, and runs the precheck before allowing power-up;
  7. ThorBdsi.cpp: the guard sends mode 7 to thor_bdsi5_admit with sealedPa(); thor_bdsi5_pre runs thor_bmem_b5_prepare and then
     thor_bdsi5_begin, and unmaps every window when it refuses; no physical address literal; ThorBdisp.cpp powers the panel in mode 7 only
     when thor_bdsi5_pre returned 1; modes 1..3, 6 and 7 only;
  8. ThorBmem: the B5 path maps only through mapBuf(gValidated, THOR_BMEM_SIZE); store() and unmapBuf() refuse once sealed; thor-bmem=1
     and thor-bdisp=7 exclude each other (claim); thor_bmem_b5_run order: validate, cacheable map, fill, clean, cacheable unmap, uncached
     map, verify, seal last;
  9. the B5 rows: S carries why, step, lit_ms, pa and the readback, U each undo group's result; BootLog.c includes ThorBdsi.h's rows.
 11. T48 thor-bdisp=8 (round B6): ThorBdsi.cpp maps mode 8 onto mode 7 (record TBD_MODE 7, the same guard, list and values) and refuses
     it with thor-b5-dry or thor-bmem before any map; the B6 functions of ThorBdsi.h never reach the buffer (no thor_bmem / thor_bcard /
     map / unmap) and the snapshot and the lit loop make no store; the undo runs once (compare-exchange on TB6_ONCE) and through
     thor_bdsi5_finish, the same undo loop as mode 7 (no break); thor_bdsi5_plan (mode 7) is lit(capped 1) + finish; the cap is removed
     only where capped is 0; the hook only asks for the undo and runs it itself only from the lit loop's state; the trigger reads only the
     thermal guard's published words (no sensor); ThorBdisp / ThorBpwr / ThorBmem take mode 8 exactly as 7.
 12. T52 thor-bdisp=9 (round B7b): mode 9 is mode 8 (record TB6_MODE 9, TBD_MODE 7, same guard / list / values / deadline / hook /
     thermal undo), refused with thor-b5-dry, thor-bmem, or without legacy-second=1 (before any map); its only addition is ThorBmem's blit,
     started by THOR_BDSI7_START once lit (after the lit phase's last store, before the lit loop) and stopped by THOR_BDSI7_STOP inside
     the undo after the TB6_ONCE claim and before thor_bdsi5_finish; both run only in mode 9; ThorBdsi.o reaches ThorBmem only through
     its B5 / B7 entries (no map, no clean); the B7 row (THOR_BDSI7_FMT) prints only in mode 9; ThorBdisp / ThorBpwr / ThorBmem take
     mode 9 as 8.
 10. T45 thor-b5-dry: ThorBdsi.cpp reads the boot arg only into gDry; thor_bdsi5_pre returns 1 only when begin passed and gDry is 0 (so
     ThorBdisp never runs B2), the guard refuses every store while gDry, thor_bdsi5_hold returns at once while gDry; thor_bdsi5_begin
     adds THOR_BDSI5_WHY_DRY, disarms the guard and never returns 1 when dry; the precheck's every read goes through thor_bdsi5_rr (one
     device read, raw value into the record), thor_bdsi5_raw_map is exactly the 65 (window, offset) reads in check order, derived here
     from the same tables (no new offset, no new window); the R / M row formats are present; ThorBdsi.o carries the boot-arg string.
  thor-b5-no-write.py --objdump llvm-objdump BDSI_OBJ BMEM_OBJ BOARD_DIR
"""
import argparse, re, subprocess, sys
p = argparse.ArgumentParser()
p.add_argument('--objdump', default='llvm-objdump')
p.add_argument('--source-only', action='store_true', help='skip the object checks (host use without llvm-objdump)')
p.add_argument('bdsi_obj'); p.add_argument('bmem_obj'); p.add_argument('board')
a = p.parse_args()
fails = 0
def report(ok, text):
    global fails
    fails += not ok
    print(f'{"PASS" if ok else "FAIL"}: {text}')

def disasm(obj):
    d = subprocess.run([a.objdump, '--macho', '-d', '-r', '--no-show-raw-insn', obj], capture_output=True, text=True)
    if d.returncode: raise SystemExit(f'objdump failed on {obj}: {d.stderr[-400:]}')
    funcs, where, relocs, in_rel = {}, None, {}, False
    for line in d.stdout.splitlines():
        if line.startswith('Relocation information'): in_rel = True; continue
        if in_rel:
            m = re.match(r'^([0-9a-f]{8}) (True|False) +\S+ +(True|False) +(\S+) +\S+ +(.*)$', line)
            if m and m.group(4) != 'ADDEND': relocs.setdefault(int(m.group(1), 16), []).append(m.group(5).strip())
            continue
        m = re.match(r'^([_A-Za-z$.][\w$.]*):$', line)
        if m: where = m.group(1); funcs[where] = []; continue
        m = re.match(r'^\s+([0-9a-f]+):\t(\S+)\t?(.*)$', line)
        if m and where: funcs[where].append((int(m.group(1), 16), m.group(2), m.group(3)))
    return funcs, relocs

if not a.source_only:
    objs = {}
    for name, obj in (('ThorBdsi.o', a.bdsi_obj), ('ThorBmem.o', a.bmem_obj)):
        funcs, relocs = disasm(obj)
        objs[name] = (funcs, relocs)
        n = sum(len(v) for v in funcs.values())
        report(n > 150, f'{name}: {n} instructions in {len(funcs)} functions, {len(relocs)} relocated addresses')
        lit = [(f, op, ar) for f, ins in funcs.items() for _, op, ar in ins
               if (op in ('mov', 'movz', 'movk') and re.search(r'#0x(b880|a800)(, lsl #16)?$', ar) and ('lsl #16' in ar or op != 'movk'))
               or (op in ('mov', 'movz') and re.search(r'#0x(b8800000|a8000000)\b', ar))]
        report(not lit, f'1 {name}: no fixed buffer address (0xb8800000 / 0xa8000000) formed: {lit[:4]}')
    funcs, relocs = objs['ThorBdsi.o']
    syms = sorted({r for rs in relocs.values() for r in rs})
    mappers = [s for s in syms if re.search(r'withAddressRange|withPhysicalAddress|IOMemoryDescriptor|ml_io_map|ml_phys|pmap_enter|IOMapPages|clean_dcache', s)]
    report(not mappers, f'2 ThorBdsi.o maps no memory descriptor and cleans nothing (the buffer is ThorBmem.o\'s): {mappers}')
    reach = [s for s in syms if 'thor_bmem' in s]
    report(any('thor_bmem_b5_prepare' in s for s in reach) and any('thor_bmem_b5_sealed_pa' in s for s in reach) and
           all(re.search(r'thor_bmem_(b5_prepare|b5_sealed_pa|b7_start|b7_stop)', s) for s in reach) and
           any('thor_bmem_b7_start' in s for s in reach) and any('thor_bmem_b7_stop' in s for s in reach),
           f'2b ThorBdsi.o reaches the buffer only through ThorBmem\'s B5 entries and the B7 start / stop: {reach}')
    report('_thor_bdsi5_pre' in funcs and '_thor_bdsi5_hold' in funcs, '3a ThorBdsi.o defines _thor_bdsi5_pre and _thor_bdsi5_hold')
    cs = subprocess.run(['strings', '-a', a.bdsi_obj], capture_output=True, text=True).stdout.splitlines()
    report(cs.count('thor-b5-dry') == 1, f'10a ThorBdsi.o carries the thor-b5-dry boot-arg string once ({cs.count("thor-b5-dry")})')
    bf, _ = objs['ThorBmem.o']
    report('_thor_bmem_b5_prepare' in bf and '_thor_bmem_b5_sealed_pa' in bf, '3b ThorBmem.o defines _thor_bmem_b5_prepare and _thor_bmem_b5_sealed_pa')

B = a.board.rstrip('/') + '/package/'
def src(name, strip=True):
    t = open(B + name).read()
    return re.sub(r'//[^\n]*', '', t) if strip else t
hdr_full, hdr = src('ThorBdsi.h', False), src('ThorBdsi.h')
cpp, bdisp, bmem_cpp, bmem_h, bootlog = src('ThorBdsi.cpp'), src('ThorBdisp.cpp'), src('ThorBmem.cpp'), src('ThorBmem.h'), src('BootLog.c', False)
def body(text, sig):
    m = re.search(re.escape(sig) + r'[^{]*\{(.*?)\n\}', text, re.S)
    return m.group(1) if m else ''

# 4 the table
W = {'THOR_BDSI_W_DMA0': 'D', 'THOR_BDSI_W_CTL1': 'C', 'THOR_BDSI_W_LM2': 'L', 'THOR_BDSI_W_I1': 'I'}
EXPECT = [('D', 0x014, 0, 0), ('D', 0x024, 0x10e0, 0), ('D', 0x000, 0x04d80438, 0), ('D', 0x00c, 0x04d80438, 0), ('D', 0x108, 0x04d80438, 0),
          ('D', 0x118, 0x04d80438, 0), ('D', 0x128, 0x04d80438, 0), ('D', 0x030, 0x000236ff, 0), ('D', 0x034, 0x03010002, 0),
          ('D', 0x038, 0x80000000, 0x80000000), ('D', 0x138, 0x80000000, 0x80000000), ('D', 0x134, 0x9, 0xf), ('L', 0x004, 0x04d80438, 0),
          ('L', 0x024, 0x00ff0000, 0), ('L', 0x020, 0x100, 0), ('L', 0x000, 0x2, 0), ('C', 0x0fc, 0x1, 0), ('C', 0x008, 0x01080000, 0),
          ('C', 0x014, 0xf0000000, 0xf0000000), ('C', 0x0f4, 0x2, 0), ('C', 0x110, 0x2, 0x2), ('C', 0x018, 0x80020900, 0x80020900),
          ('I', 0x25c, 0x000f0002, 0x000f000f), ('I', 0x170, 0x00160061, 0)]
m = re.search(r'thor_bdsi5_regs\[THOR_BDSI5_NREG\]\[4\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
rows = re.findall(r'\{(THOR_BDSI_W_\w+), 0x([0-9a-f]+)u, (0x[0-9a-f]+u|0u), (0x[0-9a-f]+u|0u)\}', m.group(1) if m else '')
got = [(W.get(w) or w, int(o, 16), int(on.rstrip('u'), 0), int(off.rstrip('u'), 0)) for w, o, on, off in rows]
report(got == EXPECT and '#define THOR_BDSI5_NREG 24u' in hdr and '#define THOR_BDSI5_SRC0 0x014u' in hdr,
       f'4a thor_bdsi5_regs is exactly the 24 B5 entries (SRC0 on = off = 0): {len(got)} {[e for e in got if e not in EXPECT][:3]}')
rok = body(hdr, 'static inline int thor_bdsi5_reg_ok(unsigned w, uint32_t off, uint32_t value)')
cdp = [(on, off) for w, o, on, off in got if w == 'D' and o == 0x134]
report(cdp == [(0x9, 0xf)], f'4h T46 DMA0 +0x134 CDP_CNTL: exactly one entry, on 0x9 (PRELOAD_AHEAD_64 | ENABLE), off 0xf (T45 measured idle); '
       f'the only values B5 may store there: {cdp}')
report(rok.strip().startswith('if (w == THOR_BDSI_W_DMA0 && off == THOR_BDSI5_SRC0) return 0;'), '4b thor_bdsi5_reg_ok refuses SRC0 before the table')
never = [e for e in got if (e[0] == 'C' and e[1] in (0xe0, 0xe4)) or (e[0] == 'I' and (e[1] in (0x08c, 0x094, 0x0b8) or 0x100 <= e[1] < 0x120))]
others = [w for w, *_ in rows if w not in W]
report(not never and not others, f'4c no CTL_1 +0xe0/+0xe4, INTF_1 0x08c/0x094/0x0b8 or TPG, and no other window (INTF_2/PINGPONG_2/MDP top) in the B5 table: {never} {others}')
report('enum {THOR_BDSI_W_CC, THOR_BDSI_W_DSI, THOR_BDSI_W_PHY, THOR_BDSI_W_I1, THOR_BDSI_W_DMA0, THOR_BDSI_W_CTL1, THOR_BDSI_W_LM2,\n'
       '      THOR_BDSI_W_RW, THOR_BDSI_W_INTF2 = THOR_BDSI_W_RW, THOR_BDSI_W_PP2, THOR_BDSI_W_TOP, THOR_BDSI_NWIN};' in hdr and
       'static inline int thor_bdsi_win_rw(unsigned w) {return w < THOR_BDSI_W_RW;}' in hdr,
       '4d read-write windows: dispcc, DSI0, PHY0, INTF_1, DMA0, CTL_1, LM_2; INTF_2, PINGPONG_2 and MDP top read-only')
wm = body(hdr, 'static inline int thor_bdsi_win_mode(unsigned w, unsigned mode)')
w5 = body(hdr, 'static inline int thor_bdsi5_win(unsigned w)')
report(re.sub(r'\s+', ' ', wm).strip() == 'if (w >= THOR_BDSI_NWIN || (mode != 3u && mode != 6u && mode != 7u)) return 0; if (w == THOR_BDSI_W_I1) '
       'return mode == 6u || mode == 7u; return !thor_bdsi5_win(w) || mode == 7u;' and all(x in w5 for x in ('THOR_BDSI_W_DMA0', 'THOR_BDSI_W_CTL1',
       'THOR_BDSI_W_LM2', 'THOR_BDSI_W_PP2', 'THOR_BDSI_W_TOP')), '4e windows per mode: B5 windows mode 7 only, INTF_1 6/7, unknown modes none')
am = body(hdr, 'static inline int thor_bdsi_addr_mode(unsigned w, uint32_t off, uint32_t value, unsigned mode)')
report('!thor_bdsi_win_mode(w, mode) || !thor_bdsi_win_rw(w)' in am and 'off >= thor_bdsi_win_limit[w]' in am and
       'return mode == 7u && thor_bdsi5_reg_ok(w, off, value);' in am, '4f thor_bdsi_addr_mode: the mode\'s read-write windows and limits; the B5 table only in mode 7')
lim = re.search(r'thor_bdsi_win_limit\[THOR_BDSI_W_RW\] THOR_BDSI_CONST = \{(.*?)\};', hdr)
report(lim is not None and lim.group(1).replace(' ', '') == '0x1000u,0x400u,0x800u,0x300u,0x344u,0x290u,0x400u' and
       all(o + 4 <= {'D': 0x344, 'C': 0x290, 'L': 0x400, 'I': 0x300}[w] for w, o, *_ in got), '4g every B5 offset under its window\'s catalog length')

# 5 the guard
ad = body(hdr, 'static inline int thor_bdsi5_admit(')
report(ad.strip().startswith('if (mode != 7u) return 0;') and
       'if (src && (step != THOR_BDSI5_UP && step != THOR_BDSI5_DOWN)) return 0;' in ad and
       'if (!g->pa || g->src || value != g->pa || cur != (uint64_t)g->pa) return 0;' in ad and 'g->src = 1;' in ad and
       'if (src && !g->src) return 0;' in ad and 'if (!src && !thor_bdsi_addr_mode(w, off, value, 7u)) return 0;' in ad and
       'else if (value != thor_bdsi5_regs[i][2]) return 0;' in ad,
       '5a thor_bdsi5_admit: mode 7; SRC0 only at UP (= the armed pa = the sealed buffer, once) or DOWN (after it was issued); the rest the allow-list')
arm = body(hdr, 'static inline void thor_bdsi5_arm(struct thor_bdsi5_g *g, uint64_t pa)')
report('g->pa = thor_bmem_map_ok(pa, THOR_BMEM_SIZE, pa, 0u) ? (uint32_t)pa : 0u;' in arm, '5b thor_bdsi5_arm takes the pa only through thor_bmem_map_ok')
uo = re.search(r'thor_bdsi5_up_order\[THOR_BDSI5_NUP\] THOR_BDSI_CONST = \{(.*?)\};', hdr, re.S)
report(uo is not None and [int(x) for x in re.findall(r'\d+', uo.group(1))] == list(range(20)) [:18] + [18, 19, 22, 23, 20, 21] and
       '#define THOR_BDSI5_NUP1 18u' in hdr,
       '5c up order: SRC0 first, DMA0 / LM_2 / CTL_1 layer before INTF_1\'s setup; CTL top, INTF_ACTIVE, MUX, PROG_FETCH, INTF_FLUSH, FLUSH before TE')
dn = re.search(r'thor_bdsi5_down\[THOR_BDSI5_NDOWN\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
slots = [(int(k), x) for k, x in re.findall(r'\{(\d), ([\w]+), \d+\}', dn.group(1) if dn else '')]
EXP_DOWN = [(0, '35'), (0, '36'), (0, '40'), (1, 'THOR_BDSI5_R_LAYER'), (1, 'THOR_BDSI5_R_FETCH'), (1, 'THOR_BDSI5_R_ACTIVE'), (1, 'THOR_BDSI5_R_TOP'),
            (2, 'THOR_BDSI5_R_IFLUSH'), (2, 'THOR_BDSI5_R_FLUSH'), (1, 'THOR_BDSI5_R_MUX'), (1, 'THOR_BDSI5_R_PROG'), (1, '15'), (1, '14'), (1, '13'),
            (1, '12'), (1, '11'), (1, '9'), (1, '8'), (1, '7'), (1, '6'), (1, '5'), (1, '4'), (1, '3'), (1, '2'), (1, '1'), (1, '0')] + \
           [(0, str(i)) for i in range(37, 40)] + [(0, str(i)) for i in range(41, 62)]
report(slots == EXP_DOWN and '#define THOR_BDSI5_NDOWN 50u' in hdr and '#define THOR_BDSI5_DOWN_B4 26u' in hdr,
       f'5d undo: CTRL 0x1f7, 28, TE off, CTL_1 clear, fresh INTF_FLUSH / FLUSH, MUX / PROG_FETCH, LM_2, DMA0, SRC0 = 0, then B4c\'s teardown ({len(slots)} slots)')
cl = body(hdr, 'static inline int thor_bdsi5_closed(const struct thor_bdsi_gs *s, const struct thor_bdsi5_g *g)')
report('j < THOR_BDSI5_DOWN_B4; ++j) if (thor_bdsi5_slot_due(s, g, j)) return 0;' in cl, '5e B3\'s teardown only once no pipe / 28 / TE undo slot is still due')

# 6 the plan
pl = body(hdr, 'static inline int thor_bdsi5_lit(') + body(hdr, 'static inline int thor_bdsi5_finish(')   # T48: mode 7's plan = lit + finish (11e)
undo = pl[pl.find('for (unsigned j = 0; j < THOR_BDSI5_NDOWN; ++j) {'):pl.find('if (lit0 && k[TB4_D + THOR_BDSI_D_WORDS])')]
report(undo and 'break' not in undo and 'if (!ok) ++terr;' in undo and 'thor_bdsi5_regs[d->arg][3]' in undo and
       'if (r == 0u) up5[0] = 1;' in pl, '6a every due undo slot is attempted (no break), restore words are the T34 ones, a refused SRC0 store still gets its undo')
report(not re.search(r'thor_bcard_fill|\bunmap|IOMemory|thor_bmem_b5_run', pl) and 'thor_bmem_map_ok(pa, THOR_BMEM_SIZE, pa, 0u)' in pl,
       '6b the plan never fills, maps or unmaps the buffer; it only writes its (re-checked) pa into SRC0')
bg = body(hdr, 'static inline int thor_bdsi5_begin(')
report('if (!why && (bwhy || !pa || pa != sealed)) why |= THOR_BDSI5_WHY_BUF;' in bg and 'if (!why && !thor_bdsi5_check(o, ctx, k) && !dry) {k[TB5_STATE] = 2; return 1;}' in bg
       and bg.find('thor_bdsi5_arm(g, 0u);') < bg.find('thor_bdsi5_arm(g, pa);'),
       '6c thor_bdsi5_begin: any buffer why or a pa that is not the sealed one refuses; the read-only precheck decides power-up')
ck = body(hdr, 'static inline uint32_t thor_bdsi5_check(')
report('store' not in ck, '6d the precheck stores nothing')

# 7 ThorBdsi.cpp / ThorBdisp.cpp
gd = body(cpp, 'extern "C" __attribute__((noinline)) bool thor_bdsi_guard(unsigned step, unsigned w, uint32_t off, uint32_t value)')
report('if (gMode == 7u) return thor_bdsi5_admit(&gGs, &gG5, step, w, off, value, gMode, sealedPa()) != 0;' in gd and '!thor_bdsi_win_mode(w, gMode)' in gd,
       '7a the guard: mode 7 -> thor_bdsi5_admit with the buffer sealed now; every mode only its own windows')
pre = body(cpp, 'extern "C" int thor_bdsi5_pre(uint32_t gates)')
report('(mode != 7u && mode != 8u && mode != 9u) || k) return 0;' in pre and 0 <= pre.find('thor_bmem_b5_prepare(st, &pa)') < pre.find('thor_bdsi5_begin(') and
       re.sub(r'\s+', ' ', pre).rstrip().endswith('for (unsigned w = 0; w < THOR_BDSI_NWIN; ++w) unmapWindow(w); return 0;') and
       not re.search(r'thor_bdsi_store|->store\(', pre),
       '7b thor_bdsi5_pre: mode 7 once; buffer first, then begin; refusal unmaps every window and stores nothing')
lits = sorted(set(re.findall(r'0x[0-9a-fA-F]{5,}', cpp)))
report(not lits and 'withAddressRange' not in cpp and 'IOMemoryDescriptor::with' not in cpp, f'7c no address literal and no memory mapping of the buffer in ThorBdsi.cpp: {lits}')
report("== 1))\n            thor_bpwr_run(snapshotHold);" in bdisp and
       'mode < 1 || mode > 9 || mode == 4 || mode == 5' in bdisp and 'if (gMode == 7u && thor_bdsi5_hold) thor_bdsi5_hold();' in bdisp and
       "if ((gMode != 7u && gMode != 8u && gMode != 9u) || (thor_bdsi5_pre && thor_bdsi5_hold &&" in bdisp,
       '7d ThorBdisp: modes 7, 8 and 9 power the panel only when thor_bdsi5_pre returned 1; modes 1-3, 6-9 only')
run = body(cpp, 'extern "C" void thor_bdsi_run(uint32_t gates)')
report('(mode != 3u && mode != 6u)' in run, '7e thor_bdsi_run (modes 3/6) unchanged in its mode gate')

# 8 ThorBmem
calls = re.findall(r'mapBuf\((\w+), ([^,\n()]+), ([^,\n()]+), (\w+)\)', bmem_cpp)
report(sorted(c[1:] for c in calls) == sorted([('gValidated', 'THOR_BMEM_SIZE', 'kIOMapCopybackCache'), ('gValidated', 'THOR_BMEM_SIZE', 'kIOMapInhibitCache')] * 2),
       f'8a every mapBuf (probe and B5) on the validated record at its size: {calls}')
st = body(bmem_cpp, 'bool store(const Buf &b, uint64_t off, uint32_t value)')
um = body(bmem_cpp, 'void unmapBuf(Buf &b, uint32_t bit)')
report('__atomic_load_n(&gSealed, __ATOMIC_ACQUIRE)) return false;' in st and um.strip().startswith('if (__atomic_load_n(&gSealed, __ATOMIC_ACQUIRE)) return;'),
       '8b once sealed, store() and unmapBuf() refuse (no write, no unmap, no release until reboot)')
prep = body(bmem_cpp, 'extern "C" uint32_t thor_bmem_b5_prepare(uint32_t *st, uint64_t *pa)')
probe = body(bmem_cpp, 'extern "C" void thor_bmem_probe(void)')
report('(bdisp != 7u && bdisp != 8u && bdisp != 9u)) return THOR_BMEM_B5_WHY_AGAIN;' in prep and 'if (!claim(2u)) return THOR_BMEM_B5_WHY_AGAIN;' in prep and
       'THOR_BMEM_B5_WHY_EXCL' in prep and '(bdisp == 7u || bdisp == 8u || bdisp == 9u)) || !claim(1u))' in probe and 'thor_bmem_validate(&in)' in prep,
       '8c thor-bmem=1 and thor-bdisp=7 exclude each other; B5 runs once and validates as the probe does')
rn = body(bmem_h, 'static inline uint32_t thor_bmem_b5_run(')
order = [rn.find(x) for x in ('thor_bmem_validate(in)', 'o->map(ctx, 1)', 'o->store(ctx,', 'o->clean(ctx)', '    o->unmap(ctx, 1);   ', 'o->map(ctx, 0)',
                              'o->load(ctx, 0, off)', 'o->seal(ctx);')]
report(all(x >= 0 for x in order) and order == sorted(order) and rn.count('o->seal(ctx);') == 1,
       f'8d thor_bmem_b5_run order: validate, cacheable map, fill, clean, cacheable unmap, uncached map, verify, seal last ({order})')

# 9 rows
need = ['#define THOR_BDSI5_S_FMT "[thor bdisp] B5 S st=%d why=%x bwhy=%x step=%x lit_ms=%u pa=%x%08x rb=%u/%u/%u holds=%u terr=%u fl=%x"',
        '#define THOR_BDSI5_U_FMT "[thor bdisp] B5 U cmd=%u 28=%u te=%u ctl=%u flush=%u mux=%u lm=%u dma=%u src0=%u 10=%u 0a=%u vid=%u i1=%u dsi=%u dsiv=%u']
report(all(n in hdr_full for n in need) and '#define THOR_BDSI_ROWS\n#include "ThorBdsi.h"' in bootlog, '9 B5 S / U row formats (why, step, lit_ms, pa, readback, each undo step) and BootLog.c includes them')

# 10 T45 dry mode
rep10 = []
gdm = re.findall(r'\bgDry\b[^;\n]*', cpp)
report('unsigned gDry;' in cpp and 'if (PE_parse_boot_argn("thor-b5-dry", &dry, sizeof dry) && dry) gDry = 1u;' in pre and
       len(re.findall(r'\bgDry = ', cpp)) == 2 and 'if (r6) {gDry = 1u;' in cpp and cpp.count('"thor-b5-dry"') == 1,
       '10b the boot arg thor-b5-dry is read once, in thor_bdsi5_pre, and only sets gDry (T48: B6\'s refusal also sets it: refuse all)')
report('if (thor_bdsi5_begin(&kOps, nullptr, k, &gG5, why, bwhy, pa, sealedPa(), st, gDry) && !gDry) return 1;' in pre and pre.count('return 1;') == 1,
       '10c thor_bdsi5_pre returns 1 (B2 may power the panel) only when begin passed and gDry is 0')
report('(gMode != 3u && gMode != 6u && gMode != 7u) || gDry ||' in gd, '10d the guard refuses every device store while gDry')
hold = body(cpp, 'extern "C" void thor_bdsi5_hold(void)')
report(hold.strip().startswith('if (!k || gMode != 7u || gDry || k[TB5_STATE] != 2u) return;'), '10e thor_bdsi5_hold returns at once while gDry (no plan)')
report('if (dry) {k[TB5_WHY] = k[TB5_WHY] | THOR_BDSI5_WHY_DRY; thor_bdsi5_arm(g, 0u);}' in bg and '#define THOR_BDSI5_WHY_DRY 0x1000000u' in hdr and
       bg.count('return 1;') == 1, '10f thor_bdsi5_begin: dry adds WHY_DRY, disarms the guard, never returns 1')
rr = body(hdr, 'static inline uint32_t thor_bdsi5_rr(')
report(re.sub(r'\s+', ' ', rr).strip() == 'const uint32_t v = o->read(ctx, w, off); const uint32_t n = k[TB5_RN]; if (n < THOR_BDSI5_NRAW) '
       '{k[TB5_RAW + n] = v; k[TB5_RN] = n + 1u;} return v;' and 'o->read(' not in ck and ck.count('thor_bdsi5_rr(o, ctx, k, ') == 20 and
       'k[TB5_RN] = 0;' in ck, '10g every precheck read goes through thor_bdsi5_rr: one device read, raw value into the record (20 read sites)')
# the map, derived independently from the check's own tables
WN = {'THOR_BDSI_W_CC': 0, 'THOR_BDSI_W_DSI': 1, 'THOR_BDSI_W_PHY': 2, 'THOR_BDSI_W_I1': 3, 'THOR_BDSI_W_DMA0': 4, 'THOR_BDSI_W_CTL1': 5,
      'THOR_BDSI_W_LM2': 6, 'THOR_BDSI_W_PP2': 8}
LET = dict(zip(['A', 'S', 'P', 'I', 'D', 'C', 'L', 'N', 'Q', 'T'], range(10)))
order = [(0, 0xa4), (0, 0x0c), (1, 0), (1, 4), (1, 0x110), (2, 0x24), (2, 0x3c), (0, 0xac), (0, 0x10c), (3, 0), (3, 0x26c), (3, 0x100), (3, 0x60),
         (3, 4), (3, 0x90)]
ir = re.search(r'thor_bdsi_i1_regs\[THOR_BDSI_NI1\]\[3\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
order += [(3, int(o, 16)) for o in re.findall(r'\{0x([0-9a-f]+)u,', ir.group(1) if ir else '') if int(o, 16) not in (0, 4, 0x60, 0x90)]
for i, (w, o, on, off) in enumerate(got):
    if i not in (10, 20, 21): order.append(({'D': 4, 'C': 5, 'L': 6, 'I': 3}[w], o))
cz = re.search(r'thor_bdsi5_ctl_zero\[10\] THOR_BDSI_CONST = \{(.*?)\};', hdr); dz = re.search(r'thor_bdsi5_dma_zero\[9\] THOR_BDSI_CONST = \{(.*?)\};', hdr)
order += [(5, int(x, 16)) for x in re.findall(r'0x([0-9a-f]+)', cz.group(1) if cz else '')]
order += [(4, int(x, 16)) for x in re.findall(r'0x([0-9a-f]+)', dz.group(1) if dz else '')]
order.append((8, 0xe0))
mp = re.search(r'thor_bdsi5_raw_map\[THOR_BDSI5_NRAW\]\[2\] THOR_BDSI_CONST = \{(.*?)\n\};', hdr, re.S)
rmap = [(WN.get(w, -1), int(o, 16)) for w, o in re.findall(r'\{(THOR_BDSI_W_\w+), 0x([0-9a-f]+)\}', mp.group(1) if mp else '')]
# no new offset / window: every map entry is a (window, offset) the T44 check already read (the derived list is that set)
report(len(order) == 65 and rmap == order and '#define THOR_BDSI5_NRAW 65u' in hdr and 'thor_bdsi5_raw_letter[THOR_BDSI_NWIN + 1u] THOR_BDSI_CONST = "ASPIDCLNQT";' in hdr,
       f'10h thor_bdsi5_raw_map = the 65 precheck reads in check order, derived from the check\'s tables ({len(rmap)}/{len(order)}; first diff '
       f'{next((i for i, (x, y) in enumerate(zip(rmap, order)) if x != y), None)})')
need10 = ['#define THOR_BDSI5_R_FMT "[thor bdisp] B5 R i=%u/%u%s"', '#define THOR_BDSI5_R_VAL " %08x"', '#define THOR_BDSI5_M_FMT "[thor bdisp] B5 M n=%u"',
          '#define THOR_BDSI5_M_VAL " %u=%c%03x:%08x"']
report(all(n in hdr_full for n in need10) and hdr.count('THOR_BDSI5_R_FMT,') == 1 and hdr.count('THOR_BDSI5_M_FMT,') == 1,
       '10i R / M row formats present, one call site each')
# 11 T48 round B6 (thor-bdisp=8)
p8 = re.sub(r'\s+', ' ', pre)
report("(mode != 7u && mode != 8u && mode != 9u) || k) return 0;" in p8 and "const unsigned b6 = mode == 8u || mode == 9u ? 1u : 0u;" in p8 and "mode = 7u;" in p8 and
       p8.find("mode = 7u;") < p8.find("gMode = mode;") and
       'const uint32_t r6 = (gDry ? 1u : 0u) | (PE_parse_boot_argn("thor-bmem", &bmem, sizeof bmem) && bmem ? 2u : 0u) |' in p8 and
       'if (r6) {gDry = 1u; k[TB6_WHY] = r6; k[TB6_STATE] = static_cast<uint32_t>(-1); k[TB5_STATE] = static_cast<uint32_t>(-1); return 0;}' in p8 and
       p8.find('if (r6)') < p8.find('mapWindow(w)') and len(re.findall(r'\bgB6 = ', cpp)) == 1,
       '11a mode 8 runs as mode 7 (record and guard); with thor-b5-dry or thor-bmem it refuses before any window map, the guard then refuses all')
B6F = ['static inline int thor_bdsi6_plan(', 'static inline int thor_bdsi6_undo(', 'static inline int thor_bdsi6_hook(', 'static inline uint32_t thor_bdsi6_wait(',
       'static inline uint32_t thor_bdsi6_snap(', 'static inline uint32_t thor_bdsi6_why(', 'static inline uint32_t thor_bdsi6_guard_why(',
       'static inline int thor_bdsi5_finish(', 'static inline int thor_bdsi5_lit(']
bodies = {f: body(hdr, f) for f in B6F}
bad = [f for f, b in bodies.items() if not b or re.search(r'thor_bmem_(?!map_ok)|thor_bcard|unmap|IOMemory|->map\(', b)]
report(not bad, f'11b the B6 / shared run functions never reach the buffer (only thor_bmem_map_ok on the pa): {bad}')
sn, wt, gw, wy = bodies['static inline uint32_t thor_bdsi6_snap('], bodies['static inline uint32_t thor_bdsi6_wait('], \
    bodies['static inline uint32_t thor_bdsi6_guard_why('], bodies['static inline uint32_t thor_bdsi6_why(']
report('store' not in sn and 'store' not in wt and sn.count('o->read(ctx, ') == 8 and 'thor_bdsi6_snap(o, ctx, k, ' in wt,
       '11c the 60 s snapshot and the lit loop make no store; the snapshot is 8 reads (H0..H2\'s FLUSH, INTR, UBWC, MISR_CTRL/MISR, STATUS, frames, FIFO)')
un = bodies['static inline int thor_bdsi6_undo(']
report('__atomic_compare_exchange_n((uint32_t *)(uintptr_t)thor_bdsi6_word(k, TB6_ONCE), &zero, 1u' in un and un.count('thor_bdsi5_finish(r, k);') == 1 and
       un.find('__atomic_compare_exchange_n') < un.find('thor_bdsi5_finish'), '11d the undo runs once (compare-exchange on TB6_ONCE before thor_bdsi5_finish)')
fin = bodies['static inline int thor_bdsi5_finish(']
uloop = fin[fin.find('for (unsigned j = 0; j < THOR_BDSI5_NDOWN; ++j) {'):fin.find('if (lit0 && k[TB4_D + THOR_BDSI_D_WORDS])')]
pl5 = re.sub(r'\s+', ' ', body(hdr, 'static inline int thor_bdsi5_plan('))
report(uloop and 'break' not in uloop and 'if (!ok) ++terr;' in uloop and 'thor_bdsi5_regs[d->arg][3]' in uloop and
       pl5.strip() == 'struct thor_bdsi5_run r; r.stop = 0; r.sctx = 0; if (thor_bdsi5_lit(&r, io, ioctx, k, pa, 1u) < 0) return -1; return thor_bdsi5_finish(&r, k);',
       '11e mode 7 = lit (capped 1) + finish; the shared undo loop attempts every due slot (no break)')
lt = bodies['static inline int thor_bdsi5_lit(']
caps = [m.start() for m in re.finditer(r'THOR_BDSI4_LIT_CAP_US|THOR_BDSI4_HOLD_US', lt)]
guarded = all(lt.rfind('if (capped', 0, c) > max(lt.rfind('} else {', 0, c), lt.rfind('thor_bdsi5_nap', 0, c)) for c in caps)
report(len(caps) >= 5 and guarded and 'thor_bdsi6_plan' not in lt and 'thor_bdsi5_lit(r, io, ioctx, k, pa, 0u)' in bodies['static inline int thor_bdsi6_plan('],
       f'11f the 30 s hold / 55 s cap are under capped (mode 7) and only B6 passes capped 0 ({len(caps)} cap/hold uses)')
hk = bodies['static inline int thor_bdsi6_hook(']
report(hk.count('thor_bdsi6_undo(') == 1 and 'if (!thor_bdsi6_once(k) && thor_bdsi6_state(k) == 2u) thor_bdsi6_undo(' in re.sub(r'\s+', ' ', hk) and
       '6000u' in hk and '4000u' in hk and '3000u' in hk and '5000u' in hk and 'store' not in hk,
       '11g the hook asks; it runs the undo itself only from the lit loop (state 2), bounded waits (6 + 4 + 3 + 5 s), no store of its own')
report('TGW_FIRED' in gw and 'TGW_HOT' in gw and 'TGW_MC' in gw and 'read' not in gw and 'thermal' not in wy.lower(),
       '11h the thermal trigger reads only the guard\'s published words (TGW_FIRED / TGW_STATE / TGW_HOT / TGW_MC), no sensor')
report('registerPrioritySleepWakeInterest(b6Message, nullptr, nullptr)' in cpp and cpp.count('registerPrioritySleepWakeInterest(') == 1 and
       'if (gB6) {b6Run(); return;}' in hold and 'native_thor_bpwr[0]' in cpp and not re.search(r'native_thor_(bpwr|guard)\[[^\]]*\]\s*=[^=]', cpp),
       '11i the hook is one priority sleep/wake interest; B2\'s and the guard\'s words are read, never written')
report('(mode != 2u && mode != 3u && mode != 6u && mode != 7u && mode != 8u && mode != 9u) || k[TBP_STATE]) return 0;' in src('ThorBpwr.cpp') and
       'if (gMode == 8u && thor_bdsi5_hold) thor_bdsi5_hold();' in bdisp,
       '11j ThorBpwr runs the same B2 list for mode 8; ThorBdisp calls thor_bdsi5_hold in mode 8')
# 12 T52 round B7b (thor-bdisp=9)
report("const unsigned b7 = mode == 9u ? 1u : 0u;" in p8 and "k[TB6_MODE] = b7 ? 9u : 8u;" in p8 and
       '(b7 && !(PE_parse_boot_argn("legacy-second", &second, sizeof second) && second == 1u) ? THOR_BDSI6_WHY_B7ARG : 0u);' in p8 and
       p8.find('if (r6)') < p8.find('mapWindow(w)'),
       '12a mode 9 enters as mode 8 (TB6_MODE 9); refused with thor-b5-dry, thor-bmem or without legacy-second=1, before any window map')
cpp_full = open(B + 'ThorBdsi.cpp').read()
d7s = '#define THOR_BDSI7_START(k) do {if (thor_bmem_b7_start) thor_bmem_b7_start((k) + TB7);} while (0)'
d7p = '#define THOR_BDSI7_STOP(k) do {if (thor_bmem_b7_stop) thor_bmem_b7_stop((k) + TB7);} while (0)'
inc = cpp_full.find('#include "ThorBdsi.h"')
report(0 <= cpp_full.find(d7s) < inc and 0 <= cpp_full.find(d7p) < inc and cpp.count('THOR_BDSI7_') == 2,
       '12b ThorBdsi.cpp maps the two B7 hooks onto ThorBmem\'s entries (weak) on the record\'s TB7 words, nothing else')
ln = re.sub(r'\s+', ' ', bodies['static inline int thor_bdsi6_plan('])
unn = re.sub(r'\s+', ' ', un)
hdr7 = [m.start() for m in re.finditer(r'\) THOR_BDSI7_(START|STOP)\(k\);', hdr)]   # the two call sites (the defaults are #defines)
report('if (lit && k[TB6_MODE] == 9u) THOR_BDSI7_START(k);' in ln and
       ln.find('if (lit && k[TB6_MODE] == 9u) THOR_BDSI7_START(k);') < ln.find('thor_bdsi6_wait(r, k, why, wctx, max_polls)') and
       ln.find('thor_bdsi5_lit(r, io, ioctx, k, pa, 0u)') < ln.find('THOR_BDSI7_START(k)') and
       'if (k[TB6_MODE] == 9u) THOR_BDSI7_STOP(k);' in unn and
       unn.find('__atomic_compare_exchange_n') < unn.find('THOR_BDSI7_STOP(k)') < unn.find('thor_bdsi5_finish(r, k);') and len(hdr7) == 2,
       '12c the blit starts once lit (after the lit phase, before the lit loop) and stops inside the undo after its claim, before its first store; mode 9 only')
report('#define THOR_BDSI7_FMT' in hdr_full and hdr.count('THOR_BDSI7_FMT,') == 1 and 'if (k[TB6_MODE] == 9u) {' in hdr and
       "if (gMode == 9u && thor_bdsi5_hold) thor_bdsi5_hold();" in bdisp,
       '12d the B7 row prints in mode 9 only; ThorBdisp holds mode 9 as mode 8')
print('thor-b5-no-write:', 'FAIL' if fails else 'PASS', f'({fails} failed)')
sys.exit(1 if fails else 0)
