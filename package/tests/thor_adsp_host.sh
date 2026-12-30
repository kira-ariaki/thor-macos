#!/bin/bash
# T62 host tests of ThorAdsp.h (pure) and the kernel glue, in c++17 and gnu++2b, C parts in c11. Linux (the glue test needs ELF weak references).
#   package/tests/thor_adsp_host.sh [CXX CC [PACKAGE_DIR]]
set -eu
CXX=${1:-g++}; CC=${2:-gcc}; PKG=$(cd "${3:-$(dirname "$0")/..}" && pwd); OUT=$(mktemp -d); OLD=; trap 'rm -rf "$OUT"' EXIT
W="-O2 -Wall -Wextra -Werror"
# AdspProbe.cpp as the kernel build takes it: designated initializers and unused parameters are not errors there.
G="$W -Wno-unused-parameter -Wno-missing-field-initializers -Dweak_import=weak -I $PKG/tests/thor-adsp-host -I $PKG"
case $($CXX --version | head -1) in *clang*) G="$G -Wno-c99-designator -Wno-reorder-init-list -Wno-missing-designated-field-initializers";;
  *) G="$G -Wno-subobject-linkage"   # AdspProbe.cpp is included, not the main file
     # g++ 11 rejects four older volatile "+=" lines in gnu++2b: AdspProbe.cpp native_s9u_play[5], [44], native_s9u_audpw[33] and
     # S9uAus.h *s->out_frames. Only for the file that includes AdspProbe.cpp; the warnings are still printed.
     OLD="-Wno-error=volatile";; esac
for c in QcomSmem QcomSmp2p ShengBattmgr GeniI2c ShengAudioReach ShengGpr; do $CC -std=c11 $W -c "$PKG/$c.c" -o "$OUT/$c.o"; done
sed -n '/^  if (&native_thor_adsp) {$/,/^  }$/p' "$PKG/BootLog.c" > "$OUT/rows.inc"
sed -n '/^  if (&native_thor_batt && /,/^  }$/p' "$PKG/BootLog.c" >> "$OUT/rows.inc"
sed -n '/^  if (&native_thor_lowbat && /,/^  }$/p' "$PKG/BootLog.c" >> "$OUT/rows.inc"
grep -q '{"thor lowbat", LogPower}' "$PKG/BootLog.c"
# BootLog.c's word for the row: the number is read before the round takes messages and rows, and given back after its sync, only when all went well and the slot had the row.
awk '/^static int log_groups|^static void writer|^static void .*wait_result_t/ {s = 0} /thor_lowbat_log_begin\(native_thor_lowbat\)/ && !s {s = 1} /msg_stream_round\(&h.msg_resyncs\)/ && s == 1 {s = 2}
  /log_groups_filter\(\(char \*\)boot_log_buffer, compose/ && s == 2 {s = 3} /lowbat_row = lowbat_seq && thor_lowbat_log_has\(\(const char \*\)boot_log_buffer, text, lowbat_seq\) \? lowbat_seq : 0;/ && s == 3 {s = 4}
  /ok &= native_ufs_log_write\(LogSlotFirst/ && s == 4 {s = 5} /ok &= native_ufs_log_sync\(\);/ && s == 5 {s = 6}
  /if \(ok && &native_thor_lowbat\) thor_lowbat_log_end\(native_thor_lowbat, lowbat_row\);/ && s == 6 {s = 7} END {exit s != 7}' "$PKG/BootLog.c" || { echo "FAIL BootLog.c: the round's word for the lowbat row"; exit 1; }
$CC -std=c11 $W -Wno-address -I "$OUT" -I "$PKG" "$PKG/tests/thor_adsp_rows.c" -o "$OUT/rows"; "$OUT/rows"
for std in ${STDS:-c++17 gnu++2b}; do
  $CXX -std=$std $W -I "$PKG" "$PKG/ThorAdspTests.cpp" "$OUT"/Qcom*.o "$OUT/ShengBattmgr.o" -o "$OUT/pure"
  echo "== pure $std"; "$OUT/pure"
  $CXX -std=$std $W -I "$PKG" "$PKG/ThorBattTests.cpp" -o "$OUT/batt"
  echo "== battery $std"; "$OUT/batt"
  for f in ThorAdsp BatteryProbe; do $CXX -std=$std $G -c "$PKG/$f.cpp" -o "$OUT/$f.o"; done
  $CXX -std=$std $G $OLD -ffunction-sections -Wl,--gc-sections "$PKG/ThorAdspGlueTests.cpp" "$OUT/ThorAdsp.o" "$OUT/BatteryProbe.o" "$OUT"/Qcom*.o "$OUT/GeniI2c.o" "$OUT/ShengAudioReach.o" "$OUT/ShengGpr.o" -o "$OUT/glue"
  echo "== glue $std"; "$OUT/glue"
done
