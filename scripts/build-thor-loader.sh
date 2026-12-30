#!/bin/bash
# Builds DarwinBoot.efi for the Thor from the patched loader source, in an edk2 build environment on Linux.
# usage: EDK2=<Mu_Basecore with built BaseTools> UNIXNU=<unixnu checkout> scripts/build-thor-loader.sh LOADER_DIR OUT_DIR
# Known good: Mu_Basecore release/202608 3138bde6, UniXNU 0e2fb2bc for the package directory, clang with lld-link.
set -euo pipefail
: "${EDK2:?set EDK2}" "${UNIXNU:?set UNIXNU}"
S=$(cd "$1" && pwd); mkdir -p "$2"; O=$(cd "$2" && pwd); EDK2=$(cd "$EDK2" && pwd); UNIXNU=$(cd "$UNIXNU" && pwd); T=$EDK2/BaseTools
[ -x "$T/Source/C/bin/GenFw" ] || { echo "REFUSE: BaseTools are not built in $T"; exit 1; }
mkdir -p "$O/ws/Conf"; for f in target tools_def build_rule; do cp -f "$T/Conf/$f.template" "$O/ws/Conf/$f.txt"; done
export WORKSPACE=$O/ws CONF_PATH=$O/ws/Conf EDK_TOOLS_PATH=$T PYTHON_COMMAND=python3 PACKAGES_PATH=$S:$UNIXNU/package:$EDK2
export CLANG_BIN=${CLANG_BIN:-/usr/bin/} PATH=$T/BinWrappers/PosixLike:$T/Source/C/bin:$PATH
cd "$O/ws"; build -p DarwinBootPkg/DarwinBoot.dsc -a AARCH64 -b DEBUG -t CLANGPDB -n "$(nproc)" -D DB_BOARD=THOR
cp -f build/DarwinBoot/DEBUG_CLANGPDB/AARCH64/DarwinBoot.efi "$O/DarwinBoot.efi"; sha256sum "$O/DarwinBoot.efi"
