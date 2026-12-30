#!/usr/bin/env python3
"""Mutation check for package/ThorBdispTests.cpp: each mutant is a copy of package/ThorBdisp.h (or BootLog.c) with one literal edit
(old text must occur exactly once); the tests must FAIL on every mutant. Not in gate5 (about 40 s).
  package/tests/thor_bdisp_mutants.py [c++]
"""
import os, shutil, subprocess, sys, tempfile

CXX = sys.argv[1] if len(sys.argv) > 1 else 'c++'
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
H, B = 'ThorBdisp.h', 'BootLog.c'
MUTANTS = [
    # windows and spans
    (H, 'DISPCC window two pages (GDSC page mapped)', '0x1000u, 0x1000u, 0x8f000u', '0x1000u, 0x2000u, 0x8f000u'),
    (H, 'GDSC read', '    {0x0af082e8u,  2u, THOR_BDISP_C_DISPCC},', '    {0x0af082e8u,  1u, THOR_BDISP_C_DISPCC},\n    {0x0af09000u,  1u, THOR_BDISP_C_DISPCC},'),
    (H, 'DSI0 span in the MDP class', '    {0x0ae940a8u, 10u, THOR_BDISP_C_DSI0},', '    {0x0ae940a8u, 10u, THOR_BDISP_C_MDP},'),
    (H, 'PLL0 span in the PHY0 class', '    {0x0ae9569cu,  8u, THOR_BDISP_C_PLL0},', '    {0x0ae9569cu,  8u, THOR_BDISP_C_PHY0},'),
    (H, 'DSI0 span past the 0x400 DT range', '    {0x0ae942a0u,  4u, THOR_BDISP_C_DSI0},', '    {0x0ae943fcu,  4u, THOR_BDISP_C_DSI0},'),
    (H, 'NWORDS off by one', '#define THOR_BDISP_NWORDS 1004u', '#define THOR_BDISP_NWORDS 1003u'),
    # gates
    (H, 'DSI0 without mdss_ahb', 'if (okA && thor_bdisp_branch_on(ahb)) g |=', 'if (okA) g |='),
    (H, 'PLL0 without PLL_SHUTDOWNB', 'if ((g & THOR_BDISP_G_DSI0) && ok0 && (c0 & THOR_BDISP_PLL_SHUTDOWNB))', 'if ((g & THOR_BDISP_G_DSI0) && ok0)'),
    (H, 'PLL1 gated by PHY0', 'if ((g & THOR_BDISP_G_DSI1) && ok1 && (c1 & THOR_BDISP_PLL_SHUTDOWNB))', 'if ((g & THOR_BDISP_G_DSI1) && ok0 && (c0 & THOR_BDISP_PLL_SHUTDOWNB))'),
    (H, 'assumed path opens DSI1', 'g = THOR_BDISP_G_MDP | THOR_BDISP_G_ASSUMED;', 'g = THOR_BDISP_G_MDP | THOR_BDISP_G_DSI1 | THOR_BDISP_G_ASSUMED;'),
    (H, 'MDP without the mdp CBCR', 'if ((g & THOR_BDISP_G_AHB) && (g & THOR_BDISP_G_MDPCLK)) g |= THOR_BDISP_G_MDP;', 'if (g & THOR_BDISP_G_AHB) g |= THOR_BDISP_G_MDP;'),
    (H, 'gcc disp_ahb EN ignored', 'return thor_bdisp_branch_on(cbcr) || (cbcr & THOR_BDISP_CBCR_EN);', 'return thor_bdisp_branch_on(cbcr);'),
    (H, 'gate computed once', 'if (p->cls != cls) {cls = p->cls;', 'if (cls == THOR_BDISP_NCLASS) {cls = p->cls;'),
    (H, 'PLL skip reason always clk off', 'state[s] = pll && phyRead ? THOR_BDISP_S_PLLOFF : THOR_BDISP_S_CLKOFF;', 'state[s] = THOR_BDISP_S_CLKOFF; (void)pll; (void)phyRead;'),
    # smmu
    (H, 'SMR valid bit ignored', 'int valid = (smr & 0x80000000u) != 0;', 'int valid = 1;'),
    (H, 'SMR mask ignored', 'return ((sid ^ id) & ~mask & width) == 0;', 'return ((sid ^ id) & width) == 0 && mask == mask;'),
    (H, 'bypass is type 2', 'if (type == 1u) cls = THOR_BDISP_SMMU_BYPASS;', 'if (type == 2u) cls = THOR_BDISP_SMMU_BYPASS;'),
    (H, 'SCTLR M ignored', 'if (a && !(out[TSM_SCTLR] & 1u)) cls = THOR_BDISP_SMMU_XLATE_OFF;', 'if (a) cls = THOR_BDISP_SMMU_XLATE_OFF;'),
    (H, 'bank page past the DT range', 'if (off < 0x2000u || off + 0x1000u > THOR_BDISP_SMMU_BYTES) return 0;', 'if (off < 0x2000u) return 0;'),
    (H, 'USFCFG bit 9', 'cls = (out[TSM_SCR0] >> 10) & 1u ?', 'cls = (out[TSM_SCR0] >> 9) & 1u ?'),
    (H, 'bank page read for bypass', 'if (type == 1u) cls = THOR_BDISP_SMMU_BYPASS;', 'if (type == 1u) {cls = THOR_BDISP_SMMU_BYPASS; int z = 0; (void)cbrd(ctx, thor_bdisp_cb_phys(out[TSM_IDR1], 0), 0, &z);}'),
    # verdict
    (H, 'top = INTF_1', 'if ((intf & 4u) && v[TV_TOPCTL] == 0xfu)', 'if ((intf & 2u) && v[TV_TOPCTL] == 0xfu)'),
    (H, 'command mode bit 16', '#define THOR_BDISP_CTL_CMD 0x20000u', '#define THOR_BDISP_CTL_CMD 0x10000u'),
    (H, 'DMA0 layer bits as RGB0', 'if (((l[0] >> 18) & 7u)', 'if (((l[0] >> 9) & 7u)'),
    (H, 'VIG3 layer bits as RGB3', 'if (((l[0] >> 26) & 7u)', 'if (((l[0] >> 29) & 7u)'),
    (H, 'LM_5 layer at 0x14', 'case 0: return lm == 5u ? 0x24u : 4u * lm;', 'case 0: return 4u * lm;'),
    (H, 'INTF_1 free ignores the mux', 'else if (v[TV_INTF1TG] == 0 && (v[TV_INTF1MUX] & 0xfu) == 0xfu && !intf1Used)', 'else if (v[TV_INTF1TG] == 0 && !intf1Used)'),
    (H, 'INTF base off by a block', '#define THOR_BDISP_INTF(n) (0x0ae35000u + 0x1000u * (n))', '#define THOR_BDISP_INTF(n) (0x0ae34000u + 0x1000u * (n))'),
    (H, 'DSI0 free when CTRL nonzero', 'else if (v[TV_DSI0CTRL] == 0) v[TV_FREE] |= THOR_BDISP_F_DSI0;', 'else v[TV_FREE] |= THOR_BDISP_F_DSI0;'),
    (H, 'unread CTLs count as free', 'if (!mdp) v[TV_UNKNOWN] |= THOR_BDISP_F_CTL1;\n    else if', 'if (0) v[TV_UNKNOWN] |= THOR_BDISP_F_CTL1;\n    else if'),
    (H, 'DMA0 free though staged', 'else if (!(anyFetch & 1u) && !(anyPipe & (1u << 8)) && dmaSize == 0', 'else if (!(anyFetch & 1u) && dmaSize == 0'),
    (H, 'rate without wrap', '(uint64_t)(uint32_t)(f1 - f0) * 1000000000ull', '(uint64_t)(f1 > f0 ? f1 - f0 : 0u) * 1000000000ull'),
    (H, 'frame count listed as a change', 'return o == 0x0acu || o == 0x0b0u', 'return o == 0x0b0u'),
    # rows
    (H, 'D rows 32 words', '#define THOR_BDISP_ROW_WORDS 16u', '#define THOR_BDISP_ROW_WORDS 32u'),
    (H, 'page always 0', 'const unsigned page = slot % pages;', 'const unsigned page = 0; (void)slot;'),
    (H, 'pages one short', 'pages = (total + THOR_BDISP_PAGE_ROWS - 1u) / THOR_BDISP_PAGE_ROWS;', 'pages = total / THOR_BDISP_PAGE_ROWS;'),
    (H, 'page 80 rows (slot budget)', '#define THOR_BDISP_PAGE_ROWS 40u', '#define THOR_BDISP_PAGE_ROWS 80u'),
    (H, 'G row wider than 240', '#define THOR_BDISP_G_FMT "[thor bdisp] G%c t=', '#define THOR_BDISP_G_FMT "[thor bdisp] G%c gate-and-clock-readings-of-the-snapshot t='),
    (H, 'skip text dropped', '" clk off", " pll off", " --"}', '"", "", ""}'),
    (B, 'tag missing', '{"thor bdisp", LogPower}, ', ''),
    (B, 'tables not in __DATA_CONST', '#define THOR_BDISP_CONST __attribute__((section("__DATA_CONST,__const")))', '#define THOR_BDISP_CONST'),
]


def build(d, exe):
    return subprocess.run([CXX, '-std=c++17', '-O1', '-w', '-I', d, '-o', exe, os.path.join(d, 'ThorBdispTests.cpp')],
                          capture_output=True).returncode == 0


def main():
    work = tempfile.mkdtemp(prefix='tbdmut.', dir=os.environ.get('TMPDIR'))
    try:
        base = os.path.join(work, 'base')
        os.makedirs(os.path.join(base, 'tests'))
        for f in (H, B, 'ThorBdispTests.cpp'):
            shutil.copy(os.path.join(root, 'package', f), base)
        shutil.copytree(os.path.join(root, 'package', 'tests', 'thor-bdisp'), os.path.join(base, 'tests', 'thor-bdisp'))
        if not build(base, os.path.join(work, 't0')) or subprocess.run([os.path.join(work, 't0')], capture_output=True).returncode:
            print('BASELINE FAILS'); return 2
        print('baseline passes')
        killed = bad = 0
        for f, name, old, new in MUTANTS:
            d = os.path.join(work, 'm')
            shutil.rmtree(d, ignore_errors=True)
            shutil.copytree(base, d)
            text = open(os.path.join(d, f)).read()
            if text.count(old) != 1:
                print(f'NOT APPLIED ({text.count(old)} matches): {name}'); bad += 1; continue
            open(os.path.join(d, f), 'w').write(text.replace(old, new))
            exe = os.path.join(d, 't')
            if build(d, exe) and subprocess.run([exe], capture_output=True).returncode == 0:
                print(f'SURVIVED: {name}'); bad += 1
            else:
                print(f'killed:   {name}'); killed += 1
        print(f'mutants: {killed} killed, {bad} survived or not applied, of {len(MUTANTS)}')
        return 1 if bad else 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
