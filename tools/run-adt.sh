#!/bin/sh
# Runs inside thor-uefi-build: /w = thor-c3, /soc = thor-c2/sm8550 (read-only)
export PYTHONDONTWRITEBYTECODE=1
cd /w
for m in none size-over-cap size-not-2m dram-size two-memory memory-two-regs; do
  echo "=== mutate=$m"
  python3 thor/tools/adt-check.py unixnu thor /soc adt --mutate $m 2>&1 | grep -v '^unixnu: on Linux'
  echo "rc=$?"
done
echo "=== S9U board (sheng-s9u copy) through the same path"
python3 thor/tools/adt-check.py unixnu /s9u /soc adt-s9u 2>&1 | grep -v '^unixnu: on Linux' | sed -n '1,4p;/RESULT/p'
