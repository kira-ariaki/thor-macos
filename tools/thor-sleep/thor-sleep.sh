#!/bin/sh
# AYN Thor light sleep, userland half (LaunchDaemon org.thor.sleep, root). The kernel half is thor-pwr=6 (package/ThorPanel.h).
# Panels dark by the power key or the lid for DELAY seconds: pmset displaysleepnow, so macOS stops drawing. Lit again: caffeinate -u,
# and caffeinate -d held until the next dark: the lock screen's own 30 s timer would turn the display off again (measured in T199B).
# Reads kern.thor_panel ("[thor pwr] v1 st=2 lv=6 want=<bits> ..."; want bit 0: the user, bit 1: macOS). Below level 6 it exits 0 and
# launchd leaves it stopped. Settings, read at every change: /private/var/db/thor-sleep.conf, one line DELAY=<0..3600>; "DELAY=off" does nothing.
PATH=/usr/bin:/bin:/usr/sbin:/sbin:${THOR_SLEEP_PATH:-}; [ -n "${THOR_SLEEP_PATH:-}" ] && PATH=$THOR_SLEEP_PATH:$PATH; export PATH
CONF=${THOR_SLEEP_CONF:-/private/var/db/thor-sleep.conf}
field() { for f in $ROW; do case $f in "$1"=*) echo "${f#*=}"; return;; esac; done; }
delay() { D=$(sed -n 's/^DELAY=//p' "$CONF" 2>/dev/null | head -1); case $D in off) ;; ''|*[!0-9]*) D=5;; *) [ "$D" -le 3600 ] || D=5;; esac; }
n=0
while :; do   # the kernel's thread starts 45 s after boot
  ROW=$(sysctl -n kern.thor_panel 2>/dev/null)
  [ "$(field st)" = 2 ] && break
  n=$((n + 1)); [ $n -lt 60 ] || { echo "no kern.thor_panel st=2: exit"; exit 0; }
  sleep 2
done
[ "$(field lv)" -ge 6 ] || { echo "level $(field lv): exit"; exit 0; }
asleep=0; dark=0; hold=
letgo() { [ -z "$hold" ] || kill "$hold" 2>/dev/null; hold=; }
while :; do
  ROW=$(sysctl -n kern.thor_panel 2>/dev/null)
  case $(field want) in
  1|3)
    if [ $dark = 0 ]; then dark=1; since=$(date +%s); delay; fi
    if [ $asleep = 0 ] && [ "$D" != off ] && [ $(($(date +%s) - since)) -ge "$D" ]; then
      letgo; pmset displaysleepnow > /dev/null 2>&1; echo "$(date +%s) display sleep rc=$?"; asleep=1
    fi;;
  0|2)
    dark=0
    if [ $asleep = 1 ]; then letgo; caffeinate -d -w $$ > /dev/null 2>&1 & hold=$!; caffeinate -u -t 2 > /dev/null 2>&1; echo "$(date +%s) display wake rc=$?"; asleep=0; fi;;
  esac
  sleep 2
done
