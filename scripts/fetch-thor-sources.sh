#!/bin/bash
# Clones UniXNU and the Thor loader (thor-loader) beside this repository, checks out every driver at its pinned commit and applies patches-external/.
# usage: scripts/fetch-thor-sources.sh [UNIXNU_DIR]   (default: ../unixnu). Refuses a directory that already exists.
set -euo pipefail
B=$(cd "$(dirname "$0")/.." && pwd); U=${1:-$B/../unixnu}; P=$B/patches-external
L=$(dirname "$U")/thor-loader
for d in "$U" "$L"; do [ -e "$d" ] && { echo "REFUSE: $d exists"; exit 1; }; done
[ -d "$B/.git" ] || { echo "REFUSE: $B is not a git clone"; exit 1; }
pin() { awk -v n="$1" '$1==n{print $2}' "$P/pins.txt"; }
git clone -q "$(awk '$1=="unixnu"{print $3}' "$P/pins.txt")" "$U"
U=$(cd "$U" && pwd)
git -C "$U" checkout -q --detach "$(pin unixnu)"
git -C "$U" submodule --quiet update --init
git -C "$B" submodule --quiet update --init
git clone -q "$(awk '$1=="ThorLoader"{print $3}' "$P/pins.txt")" "$L"; L=$(cd "$L" && pwd)
git -C "$L" checkout -q --detach "$(pin ThorLoader)"
for f in "$P"/*.patch; do
  n=$(basename "$f" .patch); t=
  if [ "$n" = ThorLoader ]; then t=$L; elif [ "$n" = unixnu ]; then t=$U; else for c in "$U/drivers/$n" "$U/kits/$n" "$B/drivers/$n"; do [ -e "$c/.git" ] && t=$c; done; fi
  [ -n "$t" ] || { echo "FAIL $n: no source directory"; exit 1; }
  h=$(git -C "$t" rev-parse HEAD); [ "$h" = "$(pin "$n")" ] || { echo "FAIL $n: at $h, pins.txt says $(pin "$n")"; exit 1; }
  [ -z "$(git -C "$t" status --porcelain --ignore-submodules=all)" ] || { echo "FAIL $n: $t has local changes"; exit 1; }
  git -C "$t" apply --whitespace=nowarn "$f"; echo "patched $n"
done
# The runtime step builds the Wi-Fi supplicant before the kernel step would fetch these pinned sources.
python3 "$B/drivers/Ath12kWifi/tools/fetch-sources.py"
# The panic screen and boot progress need one font table (BSD) from the UniXNU UEFI tree.
F="$(dirname "$U")/uefi-font/Silicon/Silicium/SiliciumPkg/Library/FrameBufferSerialPortLib/Font.h"
mkdir -p "$(dirname "$F")"
curl -fsSL --retry 3 -o "$F" https://raw.githubusercontent.com/UniXNU/uefi-sheng/f8cd5789f33614fabee0901fbb512b050efbaa58/Silicon/Silicium/SiliciumPkg/Library/FrameBufferSerialPortLib/Font.h
python3 - "$F" <<'P'
import hashlib, sys
if hashlib.sha256(open(sys.argv[1], 'rb').read()).hexdigest() != 'd2a3687db67b069f4e34a961e17fd28b0242986e3fa8dd8a7545cab70834fa8e':
    raise SystemExit('Font.h: wrong SHA-256')
P
echo "SOURCES_OK unixnu=$U loader=$L"
