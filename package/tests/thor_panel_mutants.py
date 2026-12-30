#!/usr/bin/env python3
"""Deliberate faults in ThorPanel.h; each must make ThorPanelTests fail. Run from anywhere: python3 package/tests/thor_panel_mutants.py"""
import subprocess as sp, tempfile, sys
from pathlib import Path
P = Path(__file__).resolve().parents[1]; src = (P / 'ThorPanel.h').read_text()
M = [('s->dark |= 1u << p;\n', ';\n'), ('s->slept |= 1u << p;\n', ';\n'),
     ('if (thor_panel_dcs(s, io, p, 0x28u)) {s->disabled = 1; return 0;}', 'thor_panel_dcs(s, io, p, 0x28u);'),
     ('if (woke) io->sleep_us(io->ctx, 120000u);', ''), ('if (s->dark || s->rf_off || s->clk_off) {++s->retries; return 0;}', 's->dark = 0;'),
     ('else io->wr(c, p, TPN_CTRL, TPN_CTRL_BOT);', ''), ('io->wr(c, p, TPN_TPG_CTRL, 0u);', ''),
     ('{s->bad |= bit; continue;}', '{}'), ('if (s->level < 2u || s->disabled) return 0;', ''),
     ('{s->disabled = 1; return 0;}   // the bottom', '{}   // the bottom'),
     ('else if (w->lid_open_seen) {w->dark', 'else {w->dark'), ('if (w->swallow) {w->swallow = 0; return;}', ''),
     ('cmd == 0x28u || cmd == 0x10u);', '1);'), ('return w == THOR_PANEL_W_BOT && (v', 'return (v'),
     ('(s->dark >> p & 1u) || !v ||', '!v ||'), ('(v >> 8) << 8 | (v & 0xffu) << 16', 'v << 8'), ('s->bl_sent[THOR_PANEL_TOP] = s->bl_sent[THOR_PANEL_BOT] = 0;', ''),
     ('if (!*was == !dark) return;', ''), ('level >= 6u && (want & THOR_WANT_USER)', 'level >= 6u && want'),
     ('    s->clk_off = 1;\n', ''), ('    s->rf_off = 1;\n', ''), ('if (n >= 100u || io->rd(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1) != 0u) return thor_panel_no_gate(s, io, THOR_CLK_LANES);', ''),
     ('    io->wr(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1, 0u);   // both', '    // both'),
     ('    io->wr(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1, TPP_CLK_CONT);\n', ''),
     ('    if (io->rd(c, THOR_PANEL_W_PHY, TPP_LANE_CTRL1) != TPP_CLK_CONT) {s->clk_why = THOR_CLK_ON; ++s->clk_retry; return 0;}\n', ''),
     ('        {THOR_PANEL_W_PHY, TPP_LANE_CTRL1, TPP_CLK_CONT},\n', ''),
     ('return off == TPP_LANE_CTRL1 && (v == 0u || v == TPP_CLK_CONT);', 'return off == TPP_LANE_CTRL1;'),
     ('    io->wr(c, THOR_PANEL_W_TOP, TPN_LANE_CTRL, TPN_LANE_FORCE);\n', ''), ('if (p == THOR_PANEL_TOP && s->clk_off) return THOR_PANEL_E_ID;', ''),
     ('if (!s->dark && !s->rf_off && !s->clk_off) return 1;', 'if (!s->dark) return 1;'), ('if (s->level < 5u || s->clk_why ||', 'if (s->level < 5u ||'),
     ('    io->wr(c, THOR_PANEL_W_INTF, TPI_AUTO, 0u);\n', ''), ('if (!idle || io->rd', 'if (io->rd'),
     ('    (void)thor_panel_clk_on(s, io);   // a stopped', '    // a stopped'), ('    (void)thor_panel_clk_on(s, io);   // not on', '    // not on'),
     ('if ((avail & ~s->had) >> p & 1u) s->bl_sent[p] = 0;', ';'), ('s->slept == 3u && dark_ms', 'dark_ms'), ('return !want && !(s->dark', 'return !(s->dark'),
     ('if (s->level < 4u || io->lit(io->ctx)) return 1;', 'if (s->level < 4u) return 1;')]
missed = 0
with tempfile.TemporaryDirectory() as t:
    for i, (a, b) in enumerate([('', '')] + M):
        assert not a or src.count(a) == 1, a
        (Path(t) / 'ThorPanel.h').write_text(src.replace(a, b) if a else src); (Path(t) / 't.cpp').write_text((P / 'ThorPanelTests.cpp').read_text())
        c = sp.run(['c++', '-std=c++17', '-O1', '-w', 't.cpp', '-o', 't'], cwd=t)
        rc = 1 if c.returncode else sp.run(['timeout', '100', './t'], cwd=t, stdout=sp.DEVNULL).returncode
        if (rc != 0) != bool(a): missed += 1; print('MISSED' if a else 'BASE FAILS', a)
print(f'{len(M)} faults, {missed} missed'); sys.exit(bool(missed))
