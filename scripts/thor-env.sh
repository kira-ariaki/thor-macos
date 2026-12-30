# SPDX-License-Identifier: BSD-2-Clause-Patent
# Source this from the directory that holds board/ and unixnu/, before every build command. Set UNIXNU_IPSW yourself.
[ -d "$PWD/board" ] && [ -d "$PWD/unixnu" ] || echo "thor-env.sh: go to the directory with board/ and unixnu/ first" >&2
export UNIXNU_ROOT="$PWD/unixnu" UNIXNU_OUT="$PWD/out" UNIXNU_UEFI="$PWD/uefi-font"
export UNIXNU_UNIQUE_CHIP_ID="${UNIXNU_UNIQUE_CHIP_ID:-00000001}"
# Without this the build succeeds, but the kernel has no battery, charging or speaker code.
export THOR_ADSP_START=1
