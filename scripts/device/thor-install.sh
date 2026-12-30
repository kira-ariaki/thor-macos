#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Runs ON THE THOR, in Armada, as root, after thor-partition.sh and a restart. Writes only MACOS and MACOS_ESP.
#   thor-install.sh root IMAGE SHA256   writes userdata-root.img to MACOS and reads it back
#   thor-install.sh esp DIR             installs a set made by pack-thor-esp.py on MACOS_ESP, with a boot entry
#   thor-install.sh remove-entry        takes the boot entry away; Armada is then the only system OpenABL offers
# The entry is on MACOS_ESP. Nothing is written to Armada's own partitions.
# Host rehearsal only: THOR_DISK.
set -uo pipefail
D=${THOR_DISK:-/dev/sda}
case $D in *[0-9]) P=${D}p ;; *) P=$D ;; esac
ESP=${P}21; MAC=${P}22; M=
fail() { echo "REFUSE: $*"; exit 9; }
stop() { echo "FAILED: $*"; exit 10; }
finish() { [ -n "$M" ] && { umount "$M" 2>/dev/null; rmdir "$M" 2>/dev/null; }; }
trap finish EXIT
[ "$(id -u)" = 0 ] || fail "not root"
part() { # number name first last
  local i; i=$(sgdisk -i "$1" "$D") || fail "partition $1"
  echo "$i" | grep -q "Partition name: '$2'" && echo "$i" | grep -q "First sector: $3 " && echo "$i" | grep -q "Last sector: $4 " ||
    fail "partition $1 is not $2 at the expected place"
}
[ "$(blockdev --getss "$D")" = 4096 ] || fail "sector size"
part 21 MACOS_ESP 90316544 90578687
part 22 MACOS 90578688 123871226
for p in "$ESP" "$MAC"; do
  [ -b "$p" ] || fail "$p is missing: restart Armada once"
  findmnt -rn -S "$p" >/dev/null && fail "$p is mounted"
done
[ "$(blockdev --getsize64 "$ESP")" = 1073741824 ] && [ "$(blockdev --getsize64 "$MAC")" = 136366239744 ] || fail "partition size"
mnt() { M=$(mktemp -d /run/thor-esp.XXXX) && mount -t vfat -o "$1" "$ESP" "$M" || stop "mount $ESP"; }
unmnt() { sync; umount "$M" || stop "umount"; rmdir "$M"; M=; }

case ${1:-} in
root)
  I=${2:-}; W=${3:-}
  [ -f "$I" ] && [ ${#W} = 64 ] || fail "usage: root IMAGE SHA256"
  S=$(stat -c %s "$I"); [ "$S" -lt $((100 * 1024 * 1024 * 1024)) ] || fail "image too large"
  [ "$(head -c 8 "$I")" = SHNGROOT ] || fail "not a userdata-root.img"
  [ "$(sha256sum < "$I" | cut -d' ' -f1)" = "$W" ] || fail "the image has another SHA-256"
  dd if="$I" of="$MAC" bs=4M conv=fsync status=none || stop "dd"
  blockdev --flushbufs "$MAC"; echo 3 > /proc/sys/vm/drop_caches
  [ "$(head -c "$S" "$MAC" | sha256sum | cut -d' ' -f1)" = "$W" ] || stop "read back differs"
  echo "ROOT_OK $S bytes" ;;
esp)
  S=${2:-}; [ -f "$S/SUMS" ] && [ -f "$S/UNIXNU.EFI" ] || fail "usage: esp DIR (made by pack-thor-esp.py)"
  (cd "$S" && sha256sum -c --quiet SUMS) || fail "the set is damaged"
  [ "$(head -c 8 "$MAC")" = SHNGROOT ] || fail "MACOS holds no system: run root first"
  mnt rw
  # The entry goes first and comes back last, so a half-written set is never offered.
  rm -f "$M/loader/entries/thor-macos.conf"; sync
  rm -rf "$M/EFI/UniXNU" "$M/UNIXNU.EFI"; sync
  mkdir -p "$M/EFI" "$M/loader/entries"
  cp -r "$S/EFI/UniXNU" "$M/EFI/UniXNU" && cp "$S/UNIXNU.EFI" "$M/UNIXNU.EFI" || stop "copy"
  unmnt; echo 3 > /proc/sys/vm/drop_caches
  mnt rw
  (cd "$M" && sha256sum -c --quiet "$(cd "$OLDPWD" && realpath "$S")/SUMS") || stop "read back differs; no boot entry was made"
  printf 'title macOS (Thor)\nlinux \\UNIXNU.EFI\n' > "$M/loader/entries/thor-macos.tmp"; sync
  mv "$M/loader/entries/thor-macos.tmp" "$M/loader/entries/thor-macos.conf" || stop "entry"
  erase=no; grep -q 'data-reset=1' "$M/EFI/UniXNU/unixnu.toml" && erase=YES
  unmnt; echo "ESP_OK erases Data at every start: $erase" ;;
remove-entry)
  mnt rw; rm -f "$M/loader/entries/thor-macos.conf"; unmnt; echo "ENTRY_REMOVED" ;;
*) sed -n 3,8p "$0"; exit 2 ;;
esac
