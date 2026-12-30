#!/bin/bash
# Host tests of the start build (THOR_ADSP_START): ThorAdspTests.cpp with the define, and the whole start over a simulated board
# (thor_adsp_start_host.cpp). Linux.
#   package/tests/thor_adsp_start_host.sh [CXX CC [PACKAGE_DIR]]       THOR_BOOTS_ONLY=1: without the tests before the boots (for the mutants)
set -eu
CXX=${1:-g++}; CC=${2:-gcc}; PKG=$(cd "${3:-$(dirname "$0")/..}" && pwd); OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
W="-O2 -Wall -Wextra -Werror -DTHOR_ADSP_START=1"
G="$W -Wno-unused-parameter -Wno-missing-field-initializers -Dweak_import=weak -I $PKG/tests/thor-adsp-host -I $PKG"
case $($CXX --version | head -1) in *clang*) G="$G -Wno-c99-designator -Wno-reorder-init-list -Wno-missing-designated-field-initializers";;
  *) G="$G -Wno-subobject-linkage -Wno-error=volatile -Wno-clobbered";; esac
for c in QcomSmem QcomSmp2p QcomGlink QcomQmp QcomRpmh QcomMdt QcomQrtr ShengQrtr ShengBattmgr GeniI2c ShengAudioReach ShengGpr; do $CC -std=c11 $W -Wno-implicit-fallthrough -Dweak_import=weak -c "$PKG/$c.c" -o "$OUT/$c.o"; done
for std in ${STDS:-c++17 gnu++2b}; do
  if [ -z "${THOR_BOOTS_ONLY:-}" ]; then
  $CXX -std=$std $W -I "$PKG" "$PKG/ThorAdspTests.cpp" "$OUT/QcomSmem.o" "$OUT/QcomSmp2p.o" "$OUT/ShengBattmgr.o" -o "$OUT/pure"
  echo "== start build, pure $std"; "$OUT/pure"
  $CXX -std=$std $W -I "$PKG" "$PKG/ThorBattTests.cpp" -o "$OUT/batt"
  echo "== start build, battery $std"; "$OUT/batt"
  for x in "" -DTHOR_LOWBAT_NO_POFF; do $CXX -std=$std $G $x "$PKG/tests/thor_lowbat_alone.cpp" -o "$OUT/alone"; "$OUT/alone"; done
  fi
  for f in ThorAdsp BatteryProbe ThorBattery ThorLowBat; do $CXX -std=$std $G -c "$PKG/$f.cpp" -o "$OUT/$f.o"; done
  # design section 5, stage 2: the client reaches the DSP only through the filtered send, and nothing of UCSI, the other battery client or a shutdown
  if nm -u "$OUT/ThorBattery.o" | grep -E 'ucsi|sheng_battmgr|sheng_qrtr|glink|receivePowerNotification|s9u_poff|PEHaltRestart'; then echo "FAIL ThorBattery.o references the above"; exit 1; fi
  if nm -u "$OUT/ThorLowBat.o" | grep -E 'sheng_adsp|IODeviceMemory|ucsi|battmgr|glink'; then echo "FAIL ThorLowBat.o references the above"; exit 1; fi   # it decides, and asks the DSP nothing
  $CXX -std=$std $G -ffunction-sections -Wl,--gc-sections "$PKG/tests/thor_adsp_start_host.cpp" "$OUT"/*.o -o "$OUT/start"
  echo "== start build, boots $std"; "$OUT/start"
done
