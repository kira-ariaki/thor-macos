#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# AYN Thor (LaunchDaemon org.thor.nosleep, root, once per boot):
# 1. display sleep and system sleep off for every power source, because waking is not tested yet. The battery source appears minutes after the
#    start, so the settings are looked at for 10 minutes and set again when needed.
# 2. loginwindow's kept "was locked" flag back to false, all the time: a lock from one boot would otherwise come back after every auto-login.
# 3. once per install, for the auto-login user: no idle screen saver and no password after it. The Thor has no keyboard, and the lock screen
#    offers none, so an idle lock could not be left. Later changes by the user are kept. Lock Screen in the Apple menu still locks.
# 4. once, with the default password only: a text file with it on the desktop. The Accessibility permission of the on-screen keyboard asks for the
#    password before that keyboard can type; it can be copied from the file.
# Switched off by /private/var/ngpu/debug/no-nosleep; the settings then stay as they are. No password is changed.
PATH=/usr/bin:/bin:/usr/sbin:/sbin; [ -n "$NOSLEEP_PATH" ] && PATH=$NOSLEEP_PATH:$PATH; export PATH
[ -e /private/var/ngpu/debug/no-nosleep ] && { echo "nosleep: switched off by file"; exit 0; }
L=/Library/Preferences/com.apple.loginwindow
good() { pmset -g custom 2>/dev/null | awk '$1=="sleep"||$1=="displaysleep"{n++; if ($2!="0") b=1} END{exit !(n>=2 && !b)}'; }
flag() { [ "$(defaults read $L autoLoginUserScreenLocked 2>/dev/null)" = 1 ] || return 0
  defaults write $L autoLoginUserScreenLocked -bool false; echo "nosleep: lock flag cleared at look $i"; }
MARK=${NOSLEEP_MARK:-/private/var/db/.thor-idle-lock-set}
idle() { [ -e "$MARK" ] && return 0
  u=$(defaults read $L autoLoginUser 2>/dev/null) && n=$(id -u "$u" 2>/dev/null) && launchctl print "gui/$n" >/dev/null 2>&1 || return 0
  as() { launchctl asuser "$n" sudo -n -u "$u" defaults "$@" 2>/dev/null; }
  as -currentHost write com.apple.screensaver idleTime -int 0
  as write com.apple.screensaver askForPassword -int 0
  if [ "$(as -currentHost read com.apple.screensaver idleTime)" = 0 ] && [ "$(as read com.apple.screensaver askForPassword)" = 0 ]; then
    : > "$MARK"; echo "nosleep: idle lock off, set at look $i"
  else echo "nosleep: idle lock NOT set at look $i"; fi; }
note() { [ -e "$MARK.note" ] && return 0
  u=$(defaults read $L autoLoginUser 2>/dev/null) && h=$(dscl . -read "/Users/$u" NFSHomeDirectory 2>/dev/null | awk '{print $2}') || return 0
  [ -d "$h/Desktop" ] && n=$(id -u "$u" 2>/dev/null) && launchctl print "gui/$n" >/dev/null 2>&1 || return 0
  if dscl . -authonly "$u" admin >/dev/null 2>&1; then
    launchctl asuser "$n" sudo -n -u "$u" sh -c 'printf admin > "$1"' sh "$h/Desktop/password.txt" || return 0
    echo "nosleep: password.txt on the desktop"; fi
  : > "$MARK.note"; }
i=0; sets=0
while [ $i -lt ${NOSLEEP_LOOKS:-40} ]; do
  flag; idle; note
  good || { pmset -a displaysleep 0 sleep 0 >/dev/null 2>&1; sets=$((sets+1)); good && echo "nosleep: set at look $i" || echo "nosleep: NOT set at look $i"; }
  i=$((i+1)); sleep ${NOSLEEP_WAIT:-15}
done
good && echo "nosleep: on, set $sets times" || echo "nosleep: FAILED, set $sets times"
while [ $i -lt ${NOSLEEP_END:-1000000000} ]; do flag; idle; note; i=$((i+1)); sleep ${NOSLEEP_LATE:-60}; done
