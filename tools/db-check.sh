#!/bin/bash
# Disassemble a DarwinBoot.efi in docker (llvm-objdump-18) and repeat the C1 checks: SPMI base constants, smc count and the x0 function id before each.
set -euo pipefail
F=$(readlink -f "$1"); D=$(dirname "$F"); B=$(basename "$F")
docker run --rm -u "$(id -u):$(id -g)" -v "$D:/in:ro" thor-uefi-build:latest bash -c "llvm-objdump-18 -d --no-show-raw-insn /in/$B" > "$2"
python3 - "$2" <<'PY'
import re, sys
lines = open(sys.argv[1]).read().splitlines()
ins = [l for l in lines if re.match(r'^\s+[0-9a-f]+:\s', l)]
# C1 definition: an SPMI arbiter base built by mov/movz (#0xc4xxxxx/#0xc5xxxxx) or movk (#0xc4x/#0xc5x, lsl #16). Not add/sub (adrp page offsets).
spmi = [l.strip() for l in ins if re.search(r'\bmov[zk]?\s+[wx]\d+, #0xc[45][0-9a-f]{5}\b|\bmovk\s+[wx]\d+, #0xc[45][0-9a-f], lsl #16\b', l)]
geni = [l.strip() for l in ins if re.search(r'\bmov[zk]?\s+[wx]\d+, #0x(a9|9a)[0-9a-f]{4}\b|\bmovk\s+[wx]\d+, #0x(a9|9a)[0-9a-f]?, lsl #16\b', l)]
smmu = [l.strip() for l in ins if re.search(r'\bmov[zk]?\s+[wx]\d+, #0x150[0-9a-f]{5}\b|\bmovk\s+[wx]\d+, #0x150[0-9a-f], lsl #16\b', l)]
print(f'instructions {len(ins)}; SPMI-base immediates {len(spmi)}; GENI {len(geni)}; SMMU 0x1500 {len(smmu)}')
for l in spmi + geni + smmu: print('   ', l)
smc = [i for i, l in enumerate(ins) if re.search(r'\bsmc\s', l)]
print(f'smc: {len(smc)}')
for i in smc:
    # the x0/w0 function id: nearest preceding mov/movk into w0/x0 within 12 instructions
    ctx = ins[max(0, i - 12):i]
    val = None; parts = {}
    for l in ctx:
        m = re.search(r'\bmov[zk]?\s+[wx]0, #(0x[0-9a-f]+)(?:, lsl #(\d+))?', l)
        if m:
            v, sh = int(m.group(1), 16), int(m.group(2) or 0)
            if 'movk' in l: parts[sh] = v
            else: parts = {sh: v}
    val = sum(v << s for s, v in parts.items()) if parts else None
    print(f'   {ins[i].strip()}   x0={val:#x}' if val is not None else f'   {ins[i].strip()}   x0=?')
cmp = [l.strip() for l in ins if re.search(r'cmp\s+x17, #0x(4b|fff)\b', l)]
print('watchdog beats compare:', cmp)
PY
