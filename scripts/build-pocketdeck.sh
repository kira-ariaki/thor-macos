#!/bin/bash
# Mac only. Clones PocketDeck at the commit in patches-external/pins.txt, builds it and prints the package directory.
# usage: scripts/build-pocketdeck.sh [DIR]   (default: ../pocketdeck). POCKETDECK_URL overrides the clone URL.
set -euo pipefail
B=$(cd "$(dirname "$0")/.." && pwd); D=${1:-$B/../pocketdeck}
read -r PIN URL < <(awk '$1=="PocketDeck"{print $2, $3}' "$B/patches-external/pins.txt")
[ -e "$D" ] || git clone -q "${POCKETDECK_URL:-$URL}" "$D"
[ -z "$(git -C "$D" status --porcelain)" ] || { echo "REFUSE: $D has local changes"; exit 1; }
git -C "$D" checkout -q --detach "$PIN"
"$D/thor/pack.sh"
echo "POCKETDECK_OK $(cd "$D/thor/build/pack" && pwd)"
