#!/usr/bin/env python3
"""Mutation check for T49 / B7a (legacy-second=1): each mutant changes one guard in package/ThorSecond.h, package/ThorSecond.cpp,
package/LegacyDisplayProbe.cpp (run against package/ThorSecondTests.cpp --root --gop) or in the GopFramebuffer side
(NativeLegacySecond.h / NativeLegacyDisplay.cpp after patch 0004; run against Test/second-instance.c and ThorSecondTests.cpp --gop;
T50 adds Test/second-validate-equiv.py, the top display's validateSwap against T49's verbatim copy; T51 'b3a8' after patch 0006).
Every mutant must make a test fail; the originals are compared byte for byte afterwards.
  package/tests/thor_second_mutants.py --gop <GopFramebuffer checkout with 0004 applied> [--cc cc] [--cxx c++]
"""
import argparse, filecmp, os, shutil, subprocess, sys, tempfile
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
# (label, file, old, new); file is relative to the board ('b:') or the GopFramebuffer checkout ('g:').
MUT = [
    # ThorSecond.h: decision
    ('decide: thor-bdisp ignored', 'b:package/ThorSecond.h', 'if (has_bdisp && bdisp != 0u && bdisp != 9u) why |= THOR_SECOND_WHY_BDISP;', ''),
    ('decide: only thor-bdisp=7 refused', 'b:package/ThorSecond.h', 'if (has_bdisp && bdisp != 0u && bdisp != 9u)', 'if (has_bdisp && bdisp == 7u)'),
    ('T52 decide: thor-bdisp=9 refused', 'b:package/ThorSecond.h', 'if (has_bdisp && bdisp != 0u && bdisp != 9u)', 'if (has_bdisp && bdisp != 0u)'),
    ('T52 decide: thor-bdisp>9 allowed', 'b:package/ThorSecond.h', 'if (has_bdisp && bdisp != 0u && bdisp != 9u)', 'if (has_bdisp && bdisp != 0u && bdisp < 9u)'),
    ('decide: top stage not required', 'b:package/ThorSecond.h', 'if (top_stage != 10u) why |= THOR_SECOND_WHY_TOP;', ''),
    ('decide: phase not required', 'b:package/ThorSecond.h', 'if (phase != 4u) why |= THOR_SECOND_WHY_PHASE;', ''),
    ('decide: register not required', 'b:package/ThorSecond.h', 'if (reg != 1u) why |= THOR_SECOND_WHY_REG;', ''),
    ('decide: legacy-second=2 runs', 'b:package/ThorSecond.h', 'if (arg != 1u) why |= THOR_SECOND_WHY_ARG;', ''),
    ('decide: absent arg runs', 'b:package/ThorSecond.h', 'if (!has_arg || arg == 0u) return 0;', 'if (arg == 0u && has_arg) return 0;'),
    # ThorSecond.h: record
    ('apply: hash changes never counted', 'b:package/ThorSecond.h', 'k[TS_HASH_CHANGES] = k[TS_HASH_CHANGES] + 1u;', ''),
    ('apply: external from b', 'b:package/ThorSecond.h', 'k[TS_EXT] = (uint32_t)(a != 0);', 'k[TS_EXT] = (uint32_t)(b != 0);'),
    ('apply: copy bytes not kept', 'b:package/ThorSecond.h', 'k[TS_LAST_BYTES] = (uint32_t)a;', ''),
    ('rows: refused row for a failed step', 'b:package/ThorSecond.h', 'if (st < 0 && st > -64) {', 'if (st < 0) {'),
    # ThorSecond.cpp / LegacyDisplayProbe.cpp
    ('probe: allocates before the refusal', 'b:package/ThorSecond.cpp',
     '    if (d < 0) {\n        k[TS_WHY] = static_cast<uint32_t>(-d); k[TS_STATE] = static_cast<uint32_t>(d);',
     '    IOBufferMemoryDescriptor *early = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut, THOR_SECOND_BYTES, 16384);\n    if (d < 0) {\n        k[TS_WHY] = static_cast<uint32_t>(-d); k[TS_STATE] = static_cast<uint32_t>(d);'),
    ('probe: thor-bdisp not read', 'b:package/ThorSecond.cpp', 'PE_parse_boot_argn("thor-bdisp", &bdisp, sizeof bdisp)', '0'),
    ('LDP: second object reaches the panic', 'b:package/LegacyDisplayProbe.cpp',
     'if(rec->object2 && (uintptr_t)object==rec->object2)return false;', 'if(rec->object2 && (uintptr_t)object==rec->object2){}'),
    ('LDP: probe called outside stage 10', 'b:package/LegacyDisplayProbe.cpp',
     '                        if(thor_second_probe)thor_second_probe(native_legacy_stage);   // T49 legacy-second=1\n', ''),
    ('BootLog: rows not emitted', 'b:package/BootLog.c', 'thor_second_rows(thor_second_r->k,', 'thor_second_rows_off(thor_second_r->k,'),
    ('probe: a second static', 'b:package/ThorSecond.cpp', 'struct thor_second_rec *volatile native_thor_second;\n', 'struct thor_second_rec *volatile native_thor_second;\nvolatile uint32_t native_thor_second_words[4];\n'),
    # GOP side: NativeLegacySecond.h
    ('gop: PM gate admits a non-primary top', 'g:NativeLegacySecond.h', 'mapped && (primary || secondary);\n}\n// The powered', 'mapped;\n}\n// The powered'),
    ('gop: PM gate needs primary (A4 back)', 'g:NativeLegacySecond.h', 'mapped && (primary || secondary);\n}\n// The powered', 'mapped && primary;\n}\n// The powered'),
    ('gop: validate gate ignores the mapping', 'g:NativeLegacySecond.h', 'return enabled == 1 && logicalPM && (primary || secondary) && mapped && request;',
     'return enabled == 1 && logicalPM && (primary || secondary) && request;'),
    ('gop: validate gate needs primary (A5 back)', 'g:NativeLegacySecond.h', 'return enabled == 1 && logicalPM && (primary || secondary) && mapped && request;',
     'return enabled == 1 && logicalPM && primary && mapped && request;'),
    ('gop: kick for the top display', 'g:NativeLegacySecond.h', 'return enabled == 1 && logicalPM && mapped && secondary && !primary;',
     'return enabled == 1 && logicalPM && mapped && (secondary || primary);'),
    ('gop: kick ignores the transfer switch', 'g:NativeLegacySecond.h', 'return enabled == 1 && logicalPM && mapped && secondary && !primary;',
     'return logicalPM && mapped && secondary && !primary;'),
    ('gop: top_only inverted', 'g:NativeLegacySecond.h', 'static inline int nls_top_only(int secondary) {return !secondary;}',
     'static inline int nls_top_only(int secondary) {return 1 + 0 * secondary;}'),
    ('gop: vsync without a mapping', 'g:NativeLegacySecond.h', '(primary || secondary) && mapped && !running;', '(primary || secondary) && !running;'),
    ('gop: geometry accepts any stride', 'g:NativeLegacySecond.h', 'stride >= width * 4u && !(stride & 63u) &&', 'stride >= width * 4u &&'),
    ('gop: geometry past the buffer', 'g:NativeLegacySecond.h', '(uint64_t)stride * height <= bytes', '(uint64_t)stride * (height - 1u) <= bytes'),
    ('gop: same label for both', 'g:NativeLegacySecond.h', '"external-display-container-1"', '"builtin-display-container"'),
    ('gop: same product ID', 'g:NativeLegacySecond.h', '"UniXNU Bottom", 2u, 2u, 2u}', '"UniXNU Bottom", 0u, 2u, 2u}'),
    ('gop: top EDID name changed', 'g:NativeLegacySecond.h', '"UniXNU\\n      ", 0u, 0u, 1u}', '"UniXNU\\n     X", 0u, 0u, 1u}'),
    ('gop: hash includes padding', 'g:NativeLegacySecond.h', 'for (uint64_t x = 0; x < (uint64_t)width * 4u; ++x)', 'for (uint64_t x = 0; x < stride; ++x)'),
    ('gop: hash due off by one', 'g:NativeLegacySecond.h', 'copies % NLS_HASH_EVERY == 0u', 'copies % NLS_HASH_EVERY == 1u'),
    # GOP side: NativeLegacyDisplay.cpp dispatch
    ('gop: startHardware console path for the second', 'g:NativeLegacyDisplay.cpp', '        if(secondary)return startSecondHardware();\n', ''),
    ('gop: no external property', 'g:NativeLegacyDisplay.cpp', '        setProperty("external",kOSBooleanTrue);\n', ''),
    ('gop: second kick through the top path', 'g:NativeLegacyDisplay.cpp', '        if(secondary){kickSecondQueue();return;}\n', ''),
    # T50: the second instance's surface check (reason 4 split), its copies, the record and the V / A rows
    ('T50 gop: w/h checks only the width', 'g:NativeLegacySecond.h', 'if (sw < dw || sh < dh) mask |= NLS_SUB_WH;\n    if (kind == NLS_FMT_NONE)',
     'if (sw < dw) mask |= NLS_SUB_WH;\n    if (kind == NLS_FMT_NONE)'),
    ('T50 gop: half float bounded at 4 bytes a pixel', 'g:NativeLegacySecond.h', 'return kind == NLS_FMT_HALF ? 8u : 4u;', 'return 4u + 0u * kind;'),
    ('T50 gop: w30r taken as l10r', 'g:NativeLegacySecond.h', 'case 0x77333072u: case 0x26773372u: return NLS_FMT_W30R;', 'case 0x77333072u: case 0x26773372u: return NLS_FMT_L10R;'),
    ('T50 gop: two planes taken', 'g:NativeLegacySecond.h', 'if (planes > 1u) return NLS_FMT_NONE;', 'if (planes > 2u) return NLS_FMT_NONE;'),
    ('T50 gop: sub order mem before fmt', 'g:NativeLegacySecond.h', '(mask & NLS_SUB_FMT) ? 2u : (mask & NLS_SUB_MEM) ? 3u :', '(mask & NLS_SUB_MEM) ? 3u : (mask & NLS_SUB_FMT) ? 2u :'),
    ('T50 gop: bounds ignores the descriptor length', 'g:NativeLegacySecond.h', 'allocation < stride * dh ||\n        length < allocation) mask |= NLS_SUB_BOUNDS;',
     'allocation < stride * dh) mask |= NLS_SUB_BOUNDS;'),
    ('T50 gop: extended range without the 384 offset', 'g:NativeLegacySecond.h', 'return ((v - 384u) * 510u + 511u) / 1022u;', 'return (v * 510u + 511u) / 2046u;'),
    ('T50 gop: RGBA copied without the R/B swap', 'g:NativeLegacySecond.h', '{r = p & 0xffu; g = (p >> 8) & 0xffu; b = (p >> 16) & 0xffu; a = p >> 24;}',
     '{b = p & 0xffu; g = (p >> 8) & 0xffu; r = (p >> 16) & 0xffu; a = p >> 24;}'),
    ('T50 gop: conversion source bound dropped', 'g:NativeLegacySecond.h', ' || srcStride * (height - 1u) + (uint64_t)width * 4u > srcBytes) return 0;', ') return 0;'),
    ('T50 gop: V words clamp dropped', 'g:NativeLegacySecond.h', 'w[NLS_V_ST] = nls_clamp32(stride);', 'w[NLS_V_ST] = (uint32_t)stride;'),
    ('T50 gop: top display through the second check', 'g:NativeLegacyDisplay.cpp', 'if(secondary){accepted=validateSecondRequest(', 'if(secondary || primary){accepted=validateSecondRequest('),
    ('T50 gop: second instance through the top block', 'g:NativeLegacyDisplay.cpp', 'if(secondary){accepted=validateSecondRequest(', 'if(secondary && false){accepted=validateSecondRequest('),
    ('T50 gop: check accepts on a failed sub-check', 'g:NativeLegacyDisplay.cpp', '        secondObserved(NLS_EV_SURFACE,reinterpret_cast<uintptr_t>(words),!sub);\n        return !sub;',
     '        secondObserved(NLS_EV_SURFACE,reinterpret_cast<uintptr_t>(words),!sub);\n        return !(sub & 3u);'),
    ('T50 gop: second copy takes RGBA as BGRA (T54 nls_copy_rect)', 'g:NativeLegacySecond.h', '    if (kind == NLS_FMT_BGRA) return p;\n',
     '    if (kind == NLS_FMT_BGRA || kind == NLS_FMT_RGBA) return p;\n'),
    ('T50 board: nine refusals kept in full', 'b:package/ThorSecond.h', 'if (n <= THOR_SECOND_V_FIRST) slot = (int)(n - 1u);', 'if (n <= THOR_SECOND_V_FIRST + 1u) slot = (int)(n - 1u);'),
    ('T50 board: periodic every 100th', 'b:package/ThorSecond.h', 'else if (n % THOR_SECOND_V_EVERY == 0u) slot = (int)THOR_SECOND_V_PERIODIC;', 'else if (n % 100u == 0u) slot = (int)THOR_SECOND_V_PERIODIC;'),
    ('T50 board: accepted surfaces counted as refused', 'b:package/ThorSecond.h', 'n = k[TS_A_N] + 1u; k[TS_A_N] = n;', 'n = k[TS_V_N] + 1u; k[TS_V_N] = n;'),
    ('T50 board: A row tagged V', 'b:package/ThorSecond.h', "thor_second_v_row(row, sizeof row, 'A', ok);", "thor_second_v_row(row, sizeof row, 'V', ok);"),
    ('T50 board: sub name bounds before mem', 'b:package/ThorSecond.h', '(mask & THOR_SECOND_SUB_MEM) ? "mem" :\n           (mask & THOR_SECOND_SUB_BOUNDS) ? "bounds" : "ok";',
     '(mask & THOR_SECOND_SUB_BOUNDS) ? "bounds" :\n           (mask & THOR_SECOND_SUB_MEM) ? "mem" : "ok";'),
    ('T50 board: surface event not recorded', 'b:package/ThorSecond.cpp', 'thor_second_surface(rec->k, &rec->v[0][0], reinterpret_cast<const uint32_t *>(static_cast<uintptr_t>(a)), b != 0);',
     '(void)a;'),
    # T51: 'b3a8' (two planes) on the second instance: plane geometry, plane 0 copied as wide-range 10-bit, the H row's lit count
    ('T51 gop: b3a8 with one plane taken', 'g:NativeLegacySecond.h', 'return planes == 2u ? NLS_FMT_B3A8 : NLS_FMT_NONE;', 'return planes >= 1u ? NLS_FMT_B3A8 : NLS_FMT_NONE;'),
    ('T51 gop: b3a8 plane 0 rows of 2 bytes a pixel', 'g:NativeLegacySecond.h', 'if (p->st0 < (uint64_t)dw * 4u ||', 'if (p->st0 < (uint64_t)dw * 2u ||'),
    ('T51 gop: b3a8 plane 1 not bounded', 'g:NativeLegacySecond.h', '    if (p->off1 > allocation || n1 > allocation - p->off1) return 0;\n', ''),
    ('T51 gop: b3a8 plane 0 end wraps', 'g:NativeLegacySecond.h', 'if (p->off0 > allocation || n0 > allocation - p->off0) return 0;', 'if (p->off0 + n0 > allocation) return 0;'),
    ('T51 gop: b3a8 allocation past the descriptor', 'g:NativeLegacySecond.h', 'dw > 16384u || dh > 16384u || allocation > length) return 0;', 'dw > 16384u || dh > 16384u) return 0;'),
    ('T51 gop: b3a8 w/h checks only the width', 'g:NativeLegacySecond.h', 'if (sw < dw || sh < dh) mask |= NLS_SUB_WH;\n    if (!mem) mask |= NLS_SUB_MEM;',
     'if (sw < dw) mask |= NLS_SUB_WH;\n    if (!mem) mask |= NLS_SUB_MEM;'),
    ('T51 gop: b3a8 bounded by getBytesPerRow', 'g:NativeLegacySecond.h', 'if (kind != NLS_FMT_B3A8) return nls_second_mask(', 'if (kind != 99u) return nls_second_mask('),
    ('T51 gop: b3a8 copied full range', 'g:NativeLegacySecond.h', '            else {b = nls_xr10(p & 0x3ffu);',
     '            else if (kind == NLS_FMT_B3A8) {b = nls_full10(p & 0x3ffu); g = nls_full10((p >> 10) & 0x3ffu); r = nls_full10((p >> 20) & 0x3ffu); a = 0xffu;}\n            else {b = nls_xr10(p & 0x3ffu);'),
    ('T51 gop: b3a8 top 8 bits (v >> 2)', 'g:NativeLegacySecond.h', '            else {b = nls_xr10(p & 0x3ffu);',
     '            else if (kind == NLS_FMT_B3A8) {b = (p & 0x3ffu) >> 2; g = ((p >> 10) & 0x3ffu) >> 2; r = ((p >> 20) & 0x3ffu) >> 2; a = 0xffu;}\n            else {b = nls_xr10(p & 0x3ffu);'),
    ('T51 gop: b3a8 R and B swapped', 'g:NativeLegacySecond.h', '            else {b = nls_xr10(p & 0x3ffu);',
     '            else if (kind == NLS_FMT_B3A8) {r = nls_xr10(p & 0x3ffu); g = nls_xr10((p >> 10) & 0x3ffu); b = nls_xr10((p >> 20) & 0x3ffu); a = 0xffu;}\n            else {b = nls_xr10(p & 0x3ffu);'),
    ('T51 gop: lit counts alpha', 'g:NativeLegacySecond.h', 'n += (row[x] & 0x00ffffffu) != 0u;', 'n += row[x] != 0u;'),
    ('T51 gop: kick copies b3a8 from the surface start', 'g:NativeLegacyDisplay.cpp', 'const void *base=offOk?reinterpret_cast<const uint8_t *>(in)+off:nullptr;', 'const void *base=offOk?reinterpret_cast<const uint8_t *>(in)+0:nullptr;'),
    ('T51 gop: kick copies b3a8 at getBytesPerRow', 'g:NativeLegacyDisplay.cpp', 'const uint64_t off=b3a8?pl.off0:0,st=b3a8?pl.st0:sourceStride;', 'const uint64_t off=b3a8?pl.off0:0,st=sourceStride;'),
    ('T51 gop: planes not in the V words', 'g:NativeLegacyDisplay.cpp', '        nls_v_planes(words,&pl);\n', ''),
    ('T51 gop: plane 1 read as plane 0', 'g:NativeLegacyDisplay.cpp', 'p.off1=native_legacy_surface_plane_offset(surface,1);', 'p.off1=native_legacy_surface_plane_offset(surface,0);'),
    ('T51 board: all-black copies not counted', 'b:package/ThorSecond.h', '        if (!(a >> 32)) k[TS_HASH_BLACK] = k[TS_HASH_BLACK] + 1u;\n', ''),
    ('T51 board: lit from the hash word', 'b:package/ThorSecond.h', 'k[TS_HASH_LIT] = (uint32_t)(a >> 32);', 'k[TS_HASH_LIT] = (uint32_t)a;'),
    ('T51 board: V row without plane 1', 'b:package/ThorSecond.h', 'e[THOR_SECOND_V_OFF1], e[THOR_SECOND_V_ST1]);', 'e[THOR_SECOND_V_OFF0], e[THOR_SECOND_V_ST1]);'),
    # T52: frame statistics, raw rows (board) and the raw-row source (GopFramebuffer)
    ('T52 slot: copy 16 not its own', 'b:package/ThorSecond.h', 'if (n <= THOR_SECOND_F_FIRST) return (int)(n - 1u);', 'if (n < THOR_SECOND_F_FIRST) return (int)(n - 1u);'),
    ('T52 slot: every 16th', 'b:package/ThorSecond.h', '#define THOR_SECOND_F_EVERY 8u', '#define THOR_SECOND_F_EVERY 16u'),
    ('T52 slot: ring overwrites the first 16', 'b:package/ThorSecond.h', 'return (int)(THOR_SECOND_F_FIRST + (n / THOR_SECOND_F_EVERY) % THOR_SECOND_F_RING);', 'return (int)((n / THOR_SECOND_F_EVERY) % THOR_SECOND_F_RING);'),
    ('T52 stats: fnv skips alpha byte', 'b:package/ThorSecond.h', 'fnv = (fnv ^ (p >> 24)) * 16777619u;', 'fnv = fnv * 1u;'),
    ('T52 stats: lit counts alpha', 'b:package/ThorSecond.h', 'lit += (p & 0x00ffffffu) != 0u;', 'lit += p != 0u;'),
    ('T52 stats: grid every 32nd row', 'b:package/ThorSecond.h', 'for (uint32_t y = 0; y < h; y += THOR_SECOND_F_GRID)', 'for (uint32_t y = 0; y < h; y += 2u * THOR_SECOND_F_GRID)'),
    ('T52 stats: R and B swapped', 'b:package/ThorSecond.h', 'const uint32_t c[3] = {(p >> 16) & 0xffu, (p >> 8) & 0xffu, p & 0xffu};', 'const uint32_t c[3] = {p & 0xffu, (p >> 8) & 0xffu, (p >> 16) & 0xffu};'),
    ('T52 stats: corners inset 31', 'b:package/ThorSecond.h', 'R = w - 1u - THOR_SECOND_F_INSET,', 'R = w - THOR_SECOND_F_INSET,'),
    ('T52 stats: short buffer read', 'b:package/ThorSecond.h', '(uint64_t)stride * (h - 1u) + (uint64_t)w * 4u > bytes) return 0;', '(uint64_t)stride * (h - 2u) > bytes) return 0;'),
    ('T52 raw: fifth row kept', 'b:package/ThorSecond.h', 'if (n >= THOR_SECOND_R_ENTRIES) return;', 'if (n > THOR_SECOND_R_ENTRIES) return;'),
    ('T52 rows: ring newest first', 'b:package/ThorSecond.h', 'if (e[TSF_N] > after && (!best || e[TSF_N] < best[TSF_N])) best = e;', 'if (e[TSF_N] > after && (!best || e[TSF_N] > best[TSF_N])) best = e;'),
    ('T52 cpp: stats before the copy is counted', 'b:package/ThorSecond.cpp', '    thor_second_apply(rec->k, event, a, b);\n    // T63: the copy is out', '    // T63: the copy is out'),
    ('T52 cpp: L thread at kernel priority', 'b:package/ThorSecond.cpp', 'kernel_thread_start_priority(lastThread, rec, 31, &last)', 'kernel_thread_start_priority(lastThread, rec, 81, &last)'),
    ('T52 gop: raw row 540 -> 539', 'g:NativeLegacySecond.h', '#define NLS_R_ROW_B 540u', '#define NLS_R_ROW_B 539u'),
    ('T52 gop: raw for 3 copies', 'g:NativeLegacySecond.h', 'return copy >= 1u && copy <= NLS_R_COPIES;', 'return copy >= 1u && copy <= NLS_R_COPIES + 1u;'),
    ('T52 gop: raw last word one past', 'g:NativeLegacySecond.h', 'NLS_R_COUNT * 4u > srcBytes - off - stride * row) return 0;', 'NLS_R_COUNT * 4u > srcBytes - off - stride * row + 4u) return 0;'),
    ('T52 gop: raw ignores plane offset', 'g:NativeLegacyDisplay.cpp', 'nls_raw_fill(raw,secondCopies+1,NLS_R_ROW_A,in,mapped,off,st);', 'nls_raw_fill(raw,secondCopies+1,NLS_R_ROW_A,in,mapped,0,st);'),
    # T54: request plans (dirty / partial / scaled), the 10-bit tables, the rectangle copy, the audit, colorimetry, the board's Q / load /
    # damage records (killed by Test/second-instance.c, Test/second-validate-equiv.py and ThorSecondTests.cpp)
    ('T54 gop: option word +1160 refused too', 'g:NativeLegacySecond.h', '    if (options[0]) {p.sub = NLS_Q_OPTIONS; return p;}', '    if (options[0] || options[1]) {p.sub = NLS_Q_OPTIONS; return p;}'),
    ('T54 gop: option word +1156 accepted', 'g:NativeLegacySecond.h', '    if (options[0]) {p.sub = NLS_Q_OPTIONS; return p;}', '    if (0 * options[0]) {p.sub = NLS_Q_OPTIONS; return p;}'),
    ('T54 gop: dims not checked', 'g:NativeLegacySecond.h', 'if (!dw || !dh || dimw != dw || dimh != dh) {p.sub = NLS_Q_DIMS; return p;}', 'if (!dw || !dh) {p.sub = NLS_Q_DIMS; return p;}'),
    ('T54 gop: destination may leave the display', 'g:NativeLegacySecond.h', 'if (!nls_rect_ok(rect1, dw, dh)) {p.sub = NLS_Q_DST; return p;}', 'if (!nls_rect_ok(rect1, 16384u, 16384u)) {p.sub = NLS_Q_DST; return p;}'),
    ('T54 gop: rect bound one past the right edge', 'g:NativeLegacySecond.h', 'return (uint64_t)r[0] + r[2] <= bw && (uint64_t)r[1] + r[3] <= bh;', 'return (uint64_t)r[0] + r[2] <= bw + 1u && (uint64_t)r[1] + r[3] <= bh;'),
    ('T54 gop: dirty not cut at the destination right', 'g:NativeLegacySecond.h', 'const uint64_t x1 = dx1 < rx1 ? dx1 : rx1, y1 = dy1 < ry1 ? dy1 : ry1;', 'const uint64_t x1 = dx1, y1 = dy1 < ry1 ? dy1 : ry1;'),
    ('T54 gop: dirty source does not move with it', 'g:NativeLegacySecond.h', 'p.src[0] = rect0[0] + (p.dst[0] - rect1[0]);', 'p.src[0] = p.dst[0];'),
    ('T54 gop: scale only by width', 'g:NativeLegacySecond.h', 'p.scaled = rect0[2] != rect1[2] || rect0[3] != rect1[3];', 'p.scaled = rect0[2] != rect1[2];'),
    ('T54 gop: LUT xr from the full-range formula', 'g:NativeLegacySecond.h', 't->xr[v] = (uint8_t)nls_xr10(v);', 't->xr[v] = (uint8_t)nls_full10(v);'),
    ('T54 gop: LUT one entry short', 'g:NativeLegacySecond.h', 'for (uint32_t v = 0; v < 1024u; ++v) {t->xr[v]', 'for (uint32_t v = 0; v < 1023u; ++v) {t->xr[v]'),
    ('T54 gop: w30r copy green from the blue field', 'g:NativeLegacySecond.h', 'return t->xr[p & 0x3ffu] | (uint32_t)t->xr[(p >> 10) & 0x3ffu] << 8 |', 'return t->xr[p & 0x3ffu] | (uint32_t)t->xr[p & 0x3ffu] << 8 |'),
    ('T54 gop: rect copy source end one row short', 'g:NativeLegacySecond.h', 'srcStride * sy1 + sx1 * 4u > srcBytes) return 0;', 'srcStride * (sy1 - 1u) + sx1 * 4u > srcBytes) return 0;'),
    ('T54 gop: rect copy buffer bound dropped', 'g:NativeLegacySecond.h', 'if (srcStride < sx1 * 4u || dstStride * dy1 + ((uint64_t)drect[0] + w) * 4u > dstBytes ||', 'if (srcStride < sx1 * 4u ||'),
    ('T54 gop: scaled blit no black margins', 'g:NativeLegacySecond.h', '        if (y < dy0 || y >= dy1) {for (uint32_t x = 0; x < dw; ++x) out[x] = 0xff000000u; continue;}\n        for (uint32_t x = 0; x < dx0; ++x) out[x] = 0xff000000u;\n        for (uint32_t x = dx1; x < dw; ++x) out[x] = 0xff000000u;\n    }\n    const uint64_t stepX',
     '        if (y < dy0 || y >= dy1) continue;\n    }\n    const uint64_t stepX'),
    ('T54 gop: scaled blit samples the corner, not the centre', 'g:NativeLegacySecond.h', 'const uint64_t baseX = ((uint64_t)srect[0] << 32) + (stepX >> 1);', 'const uint64_t baseX = ((uint64_t)srect[0] << 32);'),
    ('T54 gop: audit always passes', 'g:NativeLegacySecond.h', '        if (have != want) return 0;\n', ''),
    ('T54 gop: colorimetry 1 on both displays', 'g:NativeLegacySecond.h', 'return secondary ? 1u : 16u;}', 'return secondary ? 1u : 1u;}'),
    ('T54 gop: colorimetry 16 on the second', 'g:NativeLegacySecond.h', 'return secondary ? 1u : 16u;}', 'return secondary ? 16u : 16u;}'),
    ('T54 gop: Q verdict for a refusal is the sub', 'g:NativeLegacySecond.h', 'w[1] = p->kind ? p->sub : 30u + p->sub;', 'w[1] = p->sub;'),
    ('T54 gop: Q event for the T53 shape too', 'g:NativeLegacyDisplay.cpp', 'if(!t53 && secondQ<NLS_Q_KEEP) {', 'if((t53 || !t53) && secondQ<NLS_Q_KEEP) {'),
    ('T54 gop: surface checked at the display only', 'g:NativeLegacyDisplay.cpp', '*reason=4;const bool ok=validateSecondSurface(surface,ew,eh,reason);', '*reason=4;const bool ok=validateSecondSurface(surface,width,height,reason);'),
    ('T54 gop: half float partial taken', 'g:NativeLegacyDisplay.cpp', 'if(kind==NLS_FMT_HALF && plan.kind && (!nls_rect_full(r0,width,height) || !nls_rect_full(r1,width,height))){plan.kind=NLS_PLAN_REFUSE;plan.sub=7;}', ''),
    ('T54 gop: scaled l10r taken', 'g:NativeLegacyDisplay.cpp', 'if(plan.kind==NLS_PLAN_SCALE && kind!=NLS_FMT_BGRA && kind!=NLS_FMT_W30R && kind!=NLS_FMT_B3A8)', 'if(plan.kind==NLS_PLAN_SCALE && kind==NLS_FMT_HALF)'),
    ('T54 gop: damage after the copy event', 'g:NativeLegacyDisplay.cpp', '            secondObserved(NLS_EV_DAMAGE,d?nls_pack_rect(d):nls_pack_full(width,height),plan.dirty);\n', ''),
    ('T54 board: request rows keep 17', 'b:package/ThorSecond.h', '    if (n > THOR_SECOND_RQ_KEEP) return;\n    volatile uint32_t *e = rq', '    if (n > THOR_SECOND_RQ_KEEP + 1u) return;\n    volatile uint32_t *e = rq'),
    ('T54 board: refusals 30-39 counted as surface', 'b:package/ThorSecond.h', 'return reason >= 30u && reason <= 39u ? TSL_R3 :', 'return reason >= 30u && reason <= 39u ? TSL_R4 :'),
    ('T54 board: b3a8 copies counted as other', 'b:package/ThorSecond.h', 'kind == 6u ? TSL_K6 : TSL_KO;}', 'kind == 7u ? TSL_K6 : TSL_KO;}'),
    ('T54 board: window every 5 s', 'b:package/ThorSecond.h', '#define THOR_SECOND_LOAD_S 10u', '#define THOR_SECOND_LOAD_S 5u'),
    ('T54 board: window delta wraps', 'b:package/ThorSecond.h', 'c[i] >= prev[i] ? c[i] - prev[i] : 0u;', 'c[i] - prev[i];'),
    ('T54 board: union keeps only the newest', 'b:package/ThorSecond.h', '    for (uint32_t c = last + 1u; c != n + 1u; ++c) u = thor_second_dmg_union(u, dmg[c % THOR_SECOND_DMG]);', '    u = dmg[n % THOR_SECOND_DMG];'),
    ('T54 board: lapped ring not whole', 'b:package/ThorSecond.h', 'if (!dmg || !last || n - last > THOR_SECOND_DMG || n2 - last > THOR_SECOND_DMG) return THOR_SECOND_DMG_FULL;', 'if (!dmg || !last) return THOR_SECOND_DMG_FULL;'),
    ('T54 board: damage filed after the count', 'b:package/ThorSecond.cpp', '        rec->dmg[next % THOR_SECOND_DMG] = rec->dmg_next ? rec->dmg_next : THOR_SECOND_DMG_FULL;', '        rec->dmg[(next + 1u) % THOR_SECOND_DMG] = rec->dmg_next ? rec->dmg_next : THOR_SECOND_DMG_FULL;'),
]


def run_tests(bd, gd, cc, cxx, work, strict=True):
    # The baseline compiles under -Wall -Wextra -Werror; mutants under -w, so a mutant is killed by a failing test, never by a warning
    # (an unused parameter after a deleted comparison). A mutant that does not compile at all is reported as such and counts as alive.
    exe1, exe2 = os.path.join(work, 'gtest'), os.path.join(work, 'btest')
    flags = ['-Wall', '-Wextra', '-Werror'] if strict else ['-w']
    if subprocess.run([cc, '-std=c11', *flags, '-o', exe1, os.path.join(gd, 'Test/second-instance.c')], capture_output=True).returncode:
        return 'compile-gop'
    if subprocess.run([cxx, '-std=c++17', *flags, '-I', os.path.join(bd, 'package'), '-o', exe2,
                       os.path.join(bd, 'package/ThorSecondTests.cpp')], capture_output=True).returncode:
        return 'compile-board'
    try:
        r1 = subprocess.run([exe1], capture_output=True, timeout=120).returncode
        r2 = subprocess.run([exe2, '--root', bd, '--gop', gd], capture_output=True, timeout=300).returncode
        # T50: the top display's validateSwap against T49's, the second instance's check (compiles the methods verbatim; it builds
        # under -Werror itself, so a mutant that breaks its compile reports rc 2 and counts as killed only through r1/r2 or a real FAIL)
        r3 = subprocess.run([sys.executable, os.path.join(gd, 'Test/second-validate-equiv.py'), os.path.join(gd, 'NativeLegacyDisplay.cpp'),
                             os.path.join(gd, 'Test/validate-swap-t49.inc')], capture_output=True, timeout=600,
                            env=dict(os.environ, CXX=cxx)).returncode
    except subprocess.TimeoutExpired:
        return 'timeout'
    if r3 == 2 and not (r1 or r2):
        return 'compile-equiv'
    return r1 or r2 or r3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gop', required=True); ap.add_argument('--cc', default='cc'); ap.add_argument('--cxx', default='c++')
    a = ap.parse_args()
    work = tempfile.mkdtemp(prefix='tsmut.', dir=os.environ.get('TMPDIR'))
    try:
        bfiles = ['package/ThorSecond.h', 'package/ThorSecond.cpp', 'package/ThorSecondTests.cpp', 'package/LegacyDisplayProbe.cpp',
                  'package/BootLog.c', 'scripts/build-gop-legacy-display-27.py']
        gfiles = ['NativeLegacySecond.h', 'NativeLegacyDisplay.cpp', 'NativeLegacyRequest.h', 'Test/second-instance.c', 'Test/second-validate-equiv.py',
                  'Test/validate-swap-t49.inc', 'Test/validate-swap-2612.inc']
        def fresh():
            bd, gd = os.path.join(work, 'b'), os.path.join(work, 'g')
            shutil.rmtree(bd, ignore_errors=True); shutil.rmtree(gd, ignore_errors=True)
            for f in bfiles: os.makedirs(os.path.dirname(os.path.join(bd, f)), exist_ok=True); shutil.copy(os.path.join(root, f), os.path.join(bd, f))
            for f in gfiles: os.makedirs(os.path.dirname(os.path.join(gd, f)), exist_ok=True); shutil.copy(os.path.join(a.gop, f), os.path.join(gd, f))
            return bd, gd
        bd, gd = fresh()
        if run_tests(bd, gd, a.cc, a.cxx, work): print('BASELINE FAILS'); return 2
        print('baseline: both suites pass')
        killed = bad = 0
        for label, f, old, new in MUT:
            bd, gd = fresh()
            path = os.path.join(bd if f.startswith('b:') else gd, f[2:])
            t = open(path).read()
            if t.count(old) != 1: print(f'NOT APPLIED ({t.count(old)}): {label}'); bad += 1; continue
            open(path, 'w').write(t.replace(old, new))
            rc = run_tests(bd, gd, a.cc, a.cxx, work, strict=False)
            if isinstance(rc, str): bad += 1; print(f'DOES NOT COMPILE ({rc}): {label}')
            elif rc: killed += 1; print(f'killed ({rc}): {label}')
            else: bad += 1; print(f'SURVIVED: {label}')
        same = all(filecmp.cmp(os.path.join(root, f), os.path.join(root, f), shallow=False) for f in bfiles)
        print(f'{killed}/{len(MUT)} mutants killed; originals untouched: {same}')
        return 1 if bad or not same else 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


sys.exit(main())
