#!/bin/bash
# The GPU turn's kernels against the CPU turn, every byte, on this Mac's Metal device (drivers/AdrenoMetal/bridge/turn_host.mm), and the hand-off
# presenter's own test on the same device. Needs LLVM's llvm-as and Xcode's metallib. Not an Adreno run.
#   thor-top-gpu-pixels.sh ADRENOMETAL_DIR GOPFRAMEBUFFER_DIR
set -u
AM=$(cd "$1" && pwd) && GOP=$(cd "$2" && pwd) || exit 2
W=$(mktemp -d /tmp/thor-gpu-pixels.XXXXXX) || exit 2
trap 'rm -r "$W"' EXIT
mkdir "$W/d" && ln -s "$AM" "$W/d/AdrenoMetal" && ln -s "$GOP" "$W/d/GopFramebuffer" || exit 2
AS=/opt/homebrew/opt/llvm/bin/llvm-as; [ -x "$AS" ] || AS=llvm-as
"$AS" -o "$W/s.air" "$AM/shaders/scanout_convert.ll" && xcrun metallib -o "$W/s.metallib" "$W/s.air" || exit 1
xcrun clang++ -std=c++17 -fobjc-arc -O1 -Wall -Wextra -Werror -Wno-deprecated-declarations -I "$W/d/AdrenoMetal/bridge" -framework Metal -framework Foundation \
    "$AM/bridge/turn_host.mm" -o "$W/t" || exit 1
perl -e 'alarm 300; exec @ARGV' "$W/t" "$W/s.metallib" | tail -8
exit ${PIPESTATUS[0]}
