#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Runs ON THE THOR, in Armada, as root. Shrinks ARMADA_ROOT and adds MACOS_ESP (FAT32, 1 GiB) and MACOS (raw, 127 GiB) behind it.
#   thor-partition.sh check BACKUP_DIR            reads only; saves the partition table to BACKUP_DIR and prints the planned table
#   thor-partition.sh write BACKUP_DIR ERASE-RISK does it; needs the backup made by "check" in the same state
# Only for the layout this was made on: 4096-byte sectors, 123871232 sectors, 20 partitions, ARMADA_ROOT last. Anything else is refused:
# the sector numbers below are also compiled into the macOS board files. Copy BACKUP_DIR to another machine before "write".
# Host rehearsal only: THOR_DISK, THOR_MOUNT.
set -uo pipefail
D=${THOR_DISK:-/dev/sda}; MNT=${THOR_MOUNT:-/var/home}
case $D in *[0-9]) P=${D}p ;; *) P=$D ;; esac
SECTORS=123871232; OLD_END=123870975
S20=6545408; E20=90316543; S21=90316544; E21=90578687; S22=90578688; E22=123871226
FS=$((318 * 1024 * 1024 * 1024))
fail() { echo "REFUSE: $*"; exit 9; }
stop() { echo "FAILED: $*"; echo "Do not restart. The old table is in $B/gpt-before.bin; see docs/install.md, Recovery."; exit 10; }
MODE=${1:-}; B=${2:-}
[ "$MODE" = check ] || [ "$MODE" = write ] || { sed -n 3,9p "$0"; exit 2; }
[ -n "$B" ] || fail "no BACKUP_DIR"
[ "$(id -u)" = 0 ] || fail "not root"
for t in sgdisk sfdisk btrfs mkfs.vfat partx resizepart blockdev findmnt; do command -v $t >/dev/null || fail "$t is missing"; done
[ "$(blockdev --getss $D)" = 4096 ] || fail "sector size"
[ "$(blockdev --getsz $D)" = $((SECTORS * 8)) ] || fail "another disk size: this script does not fit this Thor"
info=$(sgdisk -i 20 $D)
echo "$info" | grep -q "First sector: $S20 " && echo "$info" | grep -q "Last sector: $OLD_END " &&
  echo "$info" | grep -q "Partition name: 'ARMADA_ROOT'" || fail "partition 20 is not the untouched ARMADA_ROOT"
[ "$(sgdisk -p $D | grep -cE '^ +[0-9]+ ')" = 20 ] || fail "not exactly 20 partitions"
sgdisk -v $D | grep -q 'No problems found' || fail "sgdisk -v reports problems"
GUID=$(echo "$info" | sed -n 's/^Partition unique GUID: //p'); [ ${#GUID} = 36 ] || fail "GUID of partition 20"
[ "$(findmnt -nro FSTYPE "$MNT" | head -1)" = btrfs ] || fail "$MNT is not btrfs"
[ "$(findmnt -nro SOURCE "$MNT" | head -1 | sed 's/\[.*//')" = "${P}20" ] || fail "$MNT is not on ${P}20"
used=$(btrfs filesystem usage -b "$MNT" | awk '$1=="Used:"{print $2; exit}')
[ -n "$used" ] && [ "$used" -lt $((FS - 20 * 1024 * 1024 * 1024)) ] || fail "too much data: at most 298 GiB may be in use"
btrfs balance status "$MNT" | grep -q 'No balance' || fail "a btrfs balance is running"
PLAN=(-a 256 -d 20 -n 20:$S20:$E20 -t 20:8300 -u 20:$GUID -c 20:ARMADA_ROOT -n 21:$S21:$E21 -t 21:0700 -c 21:MACOS_ESP -n 22:$S22:$E22 -t 22:8300 -c 22:MACOS)
first19() { grep -E '^ +([1-9]|1[0-9]) '; }

if [ "$MODE" = check ]; then
  [ -e "$B/gpt-before.bin" ] && fail "$B already holds a backup"
  mkdir -p "$B" && sgdisk --backup="$B/gpt-before.bin" $D >/dev/null && sfdisk -d $D > "$B/sfdisk-before.txt" || fail "backup"
  sgdisk -P "${PLAN[@]}" -p $D > "$B/plan.txt" 2>&1 || fail "the pretend run failed, see $B/plan.txt"
  cmp <(sgdisk -p $D | first19) <(first19 < "$B/plan.txt") || fail "partitions 1 to 19 would change"
  grep -E '^ +(1|18|19|20|21|22) ' "$B/plan.txt"
  (cd "$B" && sha256sum gpt-before.bin sfdisk-before.txt > SHA256SUMS && sync)
  echo "CHECK_OK nothing written to the disk. Copy $B to another machine now."
  exit 0
fi

[ "${3:-}" = ERASE-RISK ] || fail "the third argument must be ERASE-RISK"
(cd "$B" && sha256sum -c --quiet SHA256SUMS) || fail "no valid backup in $B: run check first"
cmp "$B/sfdisk-before.txt" <(sfdisk -d $D) || fail "the table changed since the backup"
btrfs filesystem resize 1:$FS "$MNT" || fail "btrfs did not shrink; the partition table is untouched"
btrfs filesystem sync "$MNT"
now=$(btrfs filesystem show --raw "$MNT" | awk '/devid +1 /{print $4}')
[ "$now" = $FS ] || fail "btrfs size is $now; the partition table is untouched"
sgdisk "${PLAN[@]}" $D || stop "sgdisk"
sgdisk -v $D | grep -q 'No problems found' || stop "sgdisk -v"
cmp <(grep -E "^${P}([1-9]|1[0-9]) " "$B/sfdisk-before.txt") <(sfdisk -d $D 2>/dev/null | grep -E "^${P}([1-9]|1[0-9]) ") || stop "partitions 1 to 19 changed"
sgdisk -i 20 $D | grep -q "Partition unique GUID: $GUID" || stop "GUID of partition 20"
resizepart $D 20 $(((E20 - S20 + 1) * 8)) || echo "note: the kernel takes the new size of partition 20 at the next restart"
partx -a --nr 21:22 $D 2>/dev/null; command -v udevadm >/dev/null && udevadm settle
[ -b ${P}21 ] && [ -b ${P}22 ] || stop "the new partitions are not visible"
[ "$(blockdev --getsize64 ${P}21)" = $(((E21 - S21 + 1) * 4096)) ] && [ "$(blockdev --getsize64 ${P}22)" = $(((E22 - S22 + 1) * 4096)) ] || stop "size of the new partitions"
mkfs.vfat -F 32 -S 4096 -n MACOS_ESP ${P}21 >/dev/null || stop "mkfs.vfat"
sync; sgdisk -p $D | tail -5
echo "WRITE_OK restart into Armada once before going on"
