#!/bin/bash
# Host tests of the Thor audio code. Linux.   package/tests/thor_aud_host.sh [CXX CC [PACKAGE_DIR]]
set -eu
CXX=${1:-g++}; CC=${2:-gcc}; PKG=$(cd "${3:-$(dirname "$0")/..}" && pwd); OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
W="-O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -DTHOR_ADSP_START=1 -I $PKG"
for c in ShengAudioReach ShengGpr QcomSmem QcomSmp2p QcomRpmh GeniI2c; do $CC -std=c11 $W -c "$PKG/$c.c" -o "$OUT/$c.o"; done
for t in "$PKG"/tests/thor_aud_*_host.cpp; do
  G=; case $t in *glue*|*spk*) G="-Dweak_import=weak -Wno-unused-parameter -Wno-missing-field-initializers -I $PKG/tests/thor-adsp-host"; export ASAN_OPTIONS=detect_leaks=0;; esac   # the kernel's declarations; maps are kept on purpose
  n=$(basename "$t" .cpp)
  for std in c++17 gnu++2b; do $CXX -std=$std $W $G "$t" "$OUT"/*.o -o "$OUT/$n"; echo "== $n $std"; "$OUT/$n"; done
done
