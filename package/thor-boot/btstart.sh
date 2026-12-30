#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# AYN Thor (LaunchDaemon org.thor.btstart, root, once per boot): starts the system's bluetoothd when the controller runs and no daemon is alive.
# The kernel (BluetoothProbe.cpp restartDaemon) can only signal a living daemon. Only with tbt level 3; every other boot exits at once.
# At most 3 starts per boot, then it ends. It never kills a process and changes no setting. Off: /private/var/ngpu/debug/no-btstart.
# Rows "btstart: ..." in /private/var/log/thor-btstart.log. Host tests only: BTS_PATH, BTS_ROOT.
PATH=/usr/bin:/bin:/usr/sbin:/sbin; [ -n "$BTS_PATH" ] && PATH=$BTS_PATH:$PATH; export PATH
tbt=
for a in $(sysctl -n kern.bootargs 2>/dev/null); do case $a in tbt=*) tbt=${a#tbt=}; break;; esac; done
case $tbt in ''|*[!0-9]*) exit 0;; *3) ;; *) exit 0;; esac
[ -e "$BTS_ROOT/private/var/ngpu/debug/no-btstart" ] && { echo "btstart: switched off by file"; exit 0; }
J=system/com.apple.bluetoothd
alive() { pgrep -x bluetoothd >/dev/null 2>&1; }
# kern.qbt_boot: 0 the controller runs, else an errno; the read itself waits up to 30 s while the first start is pending.
up() { [ "$(sysctl -n kern.qbt_boot 2>/dev/null)" = 0 ]; }
i=0
until up; do i=$((i + 1)); [ $i -ge 60 ] && { echo "btstart: controller not up, nothing started"; exit 0; }; sleep 5; done
echo "btstart: controller up"
# The kernel may just have killed a living daemon, and launchd holds a new start back for 10 s.
sleep 12
n=0; good=0
while [ $good -lt 12 ]; do
  if alive; then good=$((good + 1)); sleep 5; continue; fi
  [ $n -ge 3 ] && { echo "btstart: GAVE UP, bluetoothd not alive after $n starts"; exit 0; }
  up || { echo "btstart: controller went down, stopped after $n starts"; exit 0; }
  n=$((n + 1)); good=0
  out=$(launchctl kickstart $J 2>&1); echo "btstart: start $n rc=$? $out"
  sleep 12
done
echo "btstart: bluetoothd alive for 60 s after $n starts"
