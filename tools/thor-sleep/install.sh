#!/bin/sh
# As root on the Thor's macOS. Places two files; launchd loads the daemon at the next boot.
set -eu; cd "$(dirname "$0")"; [ "$(id -u)" = 0 ] || { echo "needs root"; exit 1; }
mkdir -p /usr/local/libexec
install -m 755 thor-sleep.sh /usr/local/libexec/thor-sleep.sh
install -o root -g wheel -m 644 org.thor.sleep.plist /Library/LaunchDaemons/org.thor.sleep.plist
sync; echo "INSTALLED, active from the next boot with thor-pwr=6"
