#!/bin/bash
# Mutation check for package/ThorKeysTests.cpp: each mutant is a copy of package/ThorKeys.h (or BootLog.c) with one edit; the tests must FAIL.
#   package/tests/thor_keys_mutants.sh [c++]   (from anywhere; uses the repository the script sits in)
set -u
CXX=${1:-c++}
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/tkmut.XXXXXX")
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/base"
cp "$root/package/ThorKeys.h" "$root/package/ThorFan.h" "$root/package/ThorKeysTests.cpp" "$root/package/BootLog.c" "$work/base/"
build() { $CXX -std=c++17 -O1 -w -I "$1" -o "$2" "$1/ThorKeysTests.cpp"; }
build "$work/base" "$work/t0" && "$work/t0" >"$work/out0" 2>&1 || { echo "BASELINE FAILS"; cat "$work/out0"; exit 2; }
echo "baseline passes"
mutants=(
  'ThorKeys.h|power read from bit 6|s/#define THOR_KEYS_PON_PWR 0x80u/#define THOR_KEYS_PON_PWR 0x40u/'
  'ThorKeys.h|volume down read from bit 5|s/#define THOR_KEYS_PON_RESIN 0x40u/#define THOR_KEYS_PON_RESIN 0x20u/'
  'ThorKeys.h|volume up active high|s/return \(gpio & THOR_KEYS_GPIO_IN\) == 0;/return (gpio \& THOR_KEYS_GPIO_IN) != 0;/'
  'ThorKeys.h|debounce of 1 sample|s/#define THOR_KEYS_DEBOUNCE 2u/#define THOR_KEYS_DEBOUNCE 1u/'
  'ThorKeys.h|debounce of 3 samples|s/#define THOR_KEYS_DEBOUNCE 2u/#define THOR_KEYS_DEBOUNCE 3u/'
  'ThorKeys.h|first stable state counted|s/if \(before < 0\) return THOR_KEYS_EV_NONE;//'
  'ThorKeys.h|raw edges not counted|s/if \(\*raw_edge\) \+\+d->edges;//'
  'ThorKeys.h|PON SET_TYPE 0x11 on the read list|s/return off == 0x04u \|\| off == 0x05u \|\| off == THOR_KEYS_RT_STS;/return off == 0x04u || off == 0x05u || off == THOR_KEYS_RT_STS || off == 0x11u;/'
  'ThorKeys.h|LDO VSET 0x40 on the read list|s/off == 0x09u \|\| off == 0x46u;/off == 0x09u || off == 0x46u || off == 0x40u;/'
  'ThorKeys.h|LDO read table gains 0x40|s/\{0x04, 0x05, 0x08, 0x09, 0x46\};/{0x04, 0x05, 0x08, 0x40, 0x46};/'
  'ThorKeys.h|cnfg owner not checked|s/ \|\| \(owner & 7u\) != THOR_FAN_ARB_EE\) return 0;\n    if \(\(cmd/) return 0;\n    if ((cmd/'
  'ThorKeys.h|map PPID not checked|s/if \(thor_fan_map_ppid\(map\) != thor_keys_ppid\(kind\) \|\| /if (/'
  'ThorKeys.h|opcode not checked (a write command passes)|s/if \(\(cmd >> 27\) != THOR_FAN_ARB_OP_READL \|\| /if (/'
  'ThorKeys.h|byte count and stray fields not checked|s/ \|\| \(cmd & 0x07fff00fu\) != 0\) return 0;/) return 0;/'
  'ThorKeys.h|APID range not checked|s/ \|\| apid >= apids\) return 0;\n    if \(thor_fan_map_ppid/) return 0;\n    if (thor_fan_map_ppid/'
  'ThorKeys.h|chnls window allowed|s/return which <= 2u;/return which <= 3u;/'
  'ThorKeys.h|long press at 1000 ms counts as short|s/if \(held < THOR_KEYS_LONG_MS\)/if (held <= THOR_KEYS_LONG_MS)/'
  'ThorKeys.h|long press threshold 1500 ms|s/#define THOR_KEYS_LONG_MS 1000u/#define THOR_KEYS_LONG_MS 1500u/'
  'ThorKeys.h|mode 1 publishes|s/if \(mode != 2u\) return 0;/if (mode != 2u \&\& mode != 1u) return 0;/'
  'ThorKeys.h|long power press published|s/ev == THOR_KEYS_EV_RELEASE && pwr_short\)/ev == THOR_KEYS_EV_RELEASE)/'
  'ThorKeys.h|power published at press|s/key == THOR_KEYS_KPWR && ev == THOR_KEYS_EV_RELEASE && pwr_short/key == THOR_KEYS_KPWR \&\& ev == THOR_KEYS_EV_PRESS \&\& pwr_short/'
  'ThorKeys.h|volume published at release|s/\(key == THOR_KEYS_KUP \|\| key == THOR_KEYS_KDN\) && ev == THOR_KEYS_EV_PRESS/(key == THOR_KEYS_KUP || key == THOR_KEYS_KDN) \&\& ev == THOR_KEYS_EV_RELEASE/'
  'ThorKeys.h|volume up and down swapped in HID|s/key == THOR_KEYS_KUP \? THOR_KEYS_HID_VOLUP : key == THOR_KEYS_KDN \? THOR_KEYS_HID_VOLDN/key == THOR_KEYS_KUP ? THOR_KEYS_HID_VOLDN : key == THOR_KEYS_KDN ? THOR_KEYS_HID_VOLUP/'
  'ThorKeys.h|power press 300 ms (under loginwindow debounce)|s/#define THOR_KEYS_PWR_PRESS_MS 500u/#define THOR_KEYS_PWR_PRESS_MS 300u/'
  'ThorKeys.h|GPIO6 PPID off by one (GPIO 7)|s/#define THOR_KEYS_PPID_GPIO6 0x18du/#define THOR_KEYS_PPID_GPIO6 0x18eu/'
  'ThorKeys.h|L16 PPID as 0x150|s/#define THOR_KEYS_PPID_L16 0x14fu/#define THOR_KEYS_PPID_L16 0x150u/'
  'ThorKeys.h|PON on SID 1|s/#define THOR_KEYS_PPID_PON 0x013u/#define THOR_KEYS_PPID_PON 0x113u/'
  'ThorKeys.h|edge pressed bit dropped|s/\(pressed \? 1u : 0u\) << 29/0u << 29/'
  'ThorKeys.h|S row widened past 240|s/gap=%u"/gap=%u ...............................................................%u"/'
  'BootLog.c|K row text printed twice|s/(    at = put\(out, at, cap, row, sizeof row\);\n    \{\n      const uint32_t en = t\[TK_EN\];)/    BL_SN(row, sizeof row, THOR_KEYS_K_FMT, 0u, 0u, 0u, 0, 0u, 0u, 0u, 0, 0u, 0u, 0u, 0, 0u, 0u, 0u);\n$1/'
  'BootLog.c|thor keys tag missing from log_tags|s/ \{"thor keys", LogPower\},//'
)
caught=0; total=0
for m in "${mutants[@]}"; do
  file=${m%%|*}; rest=${m#*|}; name=${rest%%|*}; expr=${rest#*|}; total=$((total+1))
  rm -rf "$work/m"; cp -r "$work/base" "$work/m"
  perl -0pe "$expr" "$work/base/$file" > "$work/m/$file"
  if cmp -s "$work/m/$file" "$work/base/$file"; then echo "MUTANT NOT APPLIED: $name"; continue; fi
  if ! build "$work/m" "$work/t" 2>"$work/err"; then echo "SURVIVED (does not compile, not counted): $name"; head -3 "$work/err"; continue; fi
  if "$work/t" >"$work/out" 2>&1; then echo "SURVIVED: $name"; else echo "caught: $name ($(grep -c '^FAIL' "$work/out") checks fail)"; caught=$((caught+1)); fi
done
echo "mutants caught $caught/$total"
[ "$caught" = "$total" ]
