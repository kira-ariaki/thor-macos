#!/bin/bash
# Host test of ThorLed.h, then the same test on deliberately broken copies (each must fail).   package/tests/thor_led_host.sh [CXX CC]
set -eu
CXX=${1:-g++}; CC=${2:-gcc}; PKG=$(cd "$(dirname "$0")/.." && pwd); OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
F="-O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all"
$CC -std=c11 $F -c "$PKG/GeniI2c.c" -o "$OUT/g.o"
echo '#include "ThorLed.h"' > "$OUT/c.c"; $CC -std=c11 $F -I "$PKG" -fsyntax-only "$OUT/c.c"   # BootLog.c includes it as C
$CXX -std=c++17 $F "$PKG/tests/thor_led_host.cpp" "$OUT/g.o" -o "$OUT/t"; "$OUT/t"
mkdir -p "$OUT/p/tests"; cp "$PKG/GeniI2c.h" "$OUT/p/"; cp "$PKG/tests/thor_led_host.cpp" "$OUT/p/tests/"
caught=0; total=0
while IFS='|' read -r name expr; do
  [ -n "$name" ] || continue
  total=$((total+1)); perl -0pe "$expr" "$PKG/ThorLed.h" > "$OUT/p/ThorLed.h"
  if cmp -s "$PKG/ThorLed.h" "$OUT/p/ThorLed.h"; then echo "NOT APPLIED: $name"; continue; fi
  if ! $CXX -std=c++17 -O1 -w "$OUT/p/tests/thor_led_host.cpp" "$OUT/g.o" -fsanitize=address,undefined -o "$OUT/m" 2>"$OUT/err"; then echo "DOES NOT COMPILE: $name"; continue; fi
  if timeout 120 "$OUT/m" >/dev/null 2>&1; then echo "SURVIVED: $name"; else caught=$((caught+1)); fi
done <<'EOF'
rail not checked|s/if \(s->k\[TL_RAIL_CTL\] != 0x201u[^;]*;/;/
engine read before its clock|s/int rc = tl_clocks\(s, side\);/tl_rd(s, d->se, 0x68u); int rc = tl_clocks(s, side);/
stuck line accepted|s/if \(!\(t\[TLS_PIN \+ 7\][^;]*;/;/
missing chip accepted|s/if \(tl_send\(s, side, 0x00u, 0u\)\) return -43;/tl_send(s, side, 0x00u, 0u);/
firmware not checked|s/if \(\(\(t\[TLS_FW\][^;]*;/;/
clock source not checked|s/if \(t\[TLS_DFSR\] & 1u \?[^;]*;/;/
left vote takes S1|s/0x00700000u/0x00b00000u/
right bus is the left engine|s/0x00890000ull/0x00a80000ull/
SDB at level 2|s/return s->level == 3u && s->answered/return s->answered/
full current|s/return val == 3u;/return val == 1u;/
address 0x3d|s/#define TL_ADDR 0x3cu/#define TL_ADDR 0x3du/
lights stay on in the dark|s/if \(dark\) value = 0;//
no switch-off after failures|s/\{tl_off\(s, i\); t\[TLS_STATE\] = \(uint32_t\)-61;\}/{}/
white at start|s/tl_show\(s, side, 0u\)/tl_show(s, side, 0x64ffffffu)/
red and blue swapped|s/16u - 8u \* \(channel % 3u\)/8u * (channel % 3u)/
setup allowed after setup|s/if \(s->ready\[side\]\) return 0;//
EOF
echo "broken copies caught $caught/$total"
[ "$caught" = "$total" ]
