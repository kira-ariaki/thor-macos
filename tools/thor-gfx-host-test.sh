#!/bin/bash
# On the Mac build host: hosttest.sh <am.tgz>. Compiles the plugin's real sources in a new directory, runs every gfx level, then deliberate faults.
D=$(mktemp -d /tmp/gfxlane.XXXX); trap 'cd /; rm -rf "$D"' EXIT; mv "$1" "$D/a.tgz"; cd "$D" || exit 2; tar xzf a.tgz
for t in photos-view-format flutter-view-format angle-prefer-metal; do
 xcrun clang++ -std=c++17 -fobjc-arc -Wall -Wextra -Werror -fsanitize=address,undefined -framework Foundation -framework CoreFoundation -framework IOKit tools/test-$t.mm -o t-$t || continue
 ./t-$t > o 2>&1; echo "$t rc=$?"; tail -1 o; done
F="-std=c++17 -fobjc-arc -g -O1 -Wall -Wextra -Wno-unused-parameter -Wno-deprecated-declarations -fsanitize=address,undefined -I. -Ibridge"
L="-framework Foundation -framework Metal -framework IOSurface -framework CoreFoundation"
xcrun clang++ $F -c bridge/m48_wave1_host.mm -o test.o || exit 2
build() { xcrun clang++ $F -c NativeBridgeMetalFrontend.mm -o f.o 2> e && xcrun clang++ -fsanitize=address,undefined test.o f.o $L -o m48 2>> e || { echo "BUILD FAILED"; grep -E 'error|Undefined' e | head; return 1; }; mkdir -p ws; cp m48 ws/WindowServer; }
run() { for g in $2; do for b in m48 ws/WindowServer; do NATIVE_METAL_GFX=$g ./$b > o 2>&1; rc=$?; echo "$1 gfx=$g ${b##*/} rc=$rc $(grep -E 'FAIL|PASS|ERROR' o | head -1 | cut -c1-130)"; done; done; }
build && run real "0 1 2 3 9"; cp NativeBridgeMetalFrontend.mm keep.mm
mut() { perl -0pe "$2" keep.mm > NativeBridgeMetalFrontend.mm; cmp -s keep.mm NativeBridgeMetalFrontend.mm && { echo "$1 NOT APPLIED"; return; }; build && run "MUST FAIL $1" "$3"; }
mut always-on 's/return value && value\[0\]>=.1. && value\[0\]<=.3. && !value\[1\]\?value\[0\]-.0.:0;/return 3;/' 0
mut seed-on-at-1 's/!bumpSeed \|\| gfxLevel\(\)<2/!bumpSeed || gfxLevel()<1/' 1
mut signal-lost 's/if\(self\.failedLocally\) \{\n  for\(const Signaled/if(false) {\n  for(const Signaled/' 1
mut methods-always 's/if\(gfxLevel\(\)<1 \|\| !cls\)return;/if(!cls)return;/' 0
mut capture-nowait 's/if\(capture && !self\.failedLocally/if(false \&\& capture \&\& !self.failedLocally/' 2
