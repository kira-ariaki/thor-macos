#!/bin/bash
# Mutation check for package/tests/thor_rot_report_host.c: each mutant is a copy of package/ThorRotReport.h with one edit; the test must FAIL.
#   package/tests/thor_rot_report_mutants.sh [cc] [NativeLegacyRequest.h]   (from the repository root)
set -u
CC=${1:-cc}; NLR=${2:-}
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/rrmut.XXXXXX")
trap 'rm -rf "$work"' EXIT
extra=(); [ -n "$NLR" ] && extra=(-DNLR_HEADER="\"$NLR\"")
build() { $CC -O1 -w -I "$1" "${extra[@]}" -o "$2" "$root/package/tests/thor_rot_report_host.c"; }
build "$root/package" "$work/t0" && "$work/t0" >"$work/out0" 2>&1 || { echo "BASELINE FAILS"; cat "$work/out0"; exit 2; }
echo "baseline passes"
mutants=(
  'p90 read as p50|s/p90\[p\]=trr_pct\(w\+p\*25,24,90\)/p90[p]=trr_pct(w+p*25,24,50)/'
  'percentile rounds down|s/const uint64_t need=\(total\*q\+99\)\/100;/const uint64_t need=total*q\/100;/'
  'cpu counts from the sum words|s/trr_sat\(c\[0\]\),trr_sat\(c\[2\]\)/trr_sat(c[1]),trr_sat(c[2])/'
  'interval row from the wrong offset|s/const volatile uint32_t \*i=w\+122;/const volatile uint32_t *i=w+121;/'
  'migrations from the total>16.7 word|s/trr_sat\(w\[117\]\)\);/trr_sat(w[121]));/'
  'row length limit dropped|s/if\(n<=0 \|\| n>=TRR_ROW \|\| at\+\(unsigned\)n\+2>cap\)return at;/if(n<=0)return at;/'
  'magic not checked|s/ \|\| s\[0\]!=TRR_MAGIC//'
  'variant stride off|s/s\+TRR_HEAD\+v\*TRR_V;/s+TRR_HEAD+v*(TRR_V-1);/'
  'refusals on both rows|s/v\?0u:trr_sat\(s\[3\]\)/trr_sat(s[3])/'
  'four variants in a T24 block|s/const unsigned nv=s\[5\]==TRR_NV\?\(unsigned\)TRR_NV:2u;/const unsigned nv=TRR_NV;/'
  'empty variants printed|s/if\(nv>2 && !w\[116\]\)continue;//'
  'worker slot stride off|s/k\[8\]&15,k\[9\]/k[7]\&15,k[9]/'
  'worker block at the wrong offset|s/\*k=s\+TRR_W,\*g=s\+TRR_W\+TRR_WG;/*k=s+TRR_W+1,*g=s+TRR_W+TRR_WG;/'
  'late read from the back word|s/trr_sat\(g\[3\]\),trr_sat\(g\[4\]\),trr_sat\(g\[5\]\)/trr_sat(g[3]),trr_sat(g[3]),trr_sat(g[5])/'
  'worst wait from the mean sum|s/trr_sat\(g\[5\]\),trr_sat\(g\[6\]\),/trr_sat(g[5]),trr_sat(g[7]),/'
)
caught=0; total=0
for m in "${mutants[@]}"; do
  name=${m%%|*}; expr=${m#*|}; total=$((total+1))
  mkdir -p "$work/m"; perl -0pe "$expr" "$root/package/ThorRotReport.h" > "$work/m/ThorRotReport.h"
  if cmp -s "$work/m/ThorRotReport.h" "$root/package/ThorRotReport.h"; then echo "MUTANT NOT APPLIED: $name"; continue; fi
  if ! build "$work/m" "$work/t" 2>"$work/err"; then echo "SURVIVED (does not compile, not counted): $name"; head -3 "$work/err"; continue; fi
  if "$work/t" >"$work/out" 2>&1; then echo "SURVIVED: $name"; else echo "caught: $name ($(grep -c '^FAIL' "$work/out") checks fail)"; caught=$((caught+1)); fi
done
echo "mutants caught $caught/$total"
[ "$caught" = "$total" ]
