#!/bin/sh
# As root on the Thor's macOS. A daemon that still runs is gone after the next boot.
[ "$(id -u)" = 0 ] || { echo "needs root"; exit 1; }
rm -f /Library/LaunchDaemons/org.thor.sleep.plist /usr/local/libexec/thor-sleep.sh /private/var/db/thor-sleep.conf
sync; echo REMOVED
