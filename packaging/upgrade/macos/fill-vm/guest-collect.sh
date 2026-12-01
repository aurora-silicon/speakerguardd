#!/bin/sh
# SPDX-License-Identifier: MIT
# Runs INSIDE the fill-vm guest (the pinned macOS), as root: at boot from the
# LaunchDaemon collect-lsm2-fill-vm seeds, or by hand after a manual Setup
# Assistant:  sudo sh "/Volumes/My Shared Files/guest-collect.sh"
# Reads the share the host prepared (identity.json, python.tar.gz,
# collector.tar.gz), writes share/out/{manifest.json,lsm2-param-fill.bin} and
# share/DONE, then powers the guest off. Never prints parameter values.
set -u
S="/Volumes/My Shared Files"
if [ ! -f "$S/identity.json" ]; then
  S=/private/var/aurora-fill/share
  mkdir -p "$S"
  n=0   # at boot the share device may come up after launchd starts us
  until /sbin/mount | grep -q " on $S " || /sbin/mount_virtiofs com.apple.virtio-fs.automount "$S"; do
    n=$((n + 1)); [ $n -gt 60 ] && exit 1; sleep 2
  done
fi
[ -e "$S/DONE" ] && exit 0
exec >"$S/guest.log" 2>&1
echo "guest: macOS $(sw_vers -productVersion) $(sysctl -n kern.osversion) $(date -u +%FT%TZ)"
W=/private/var/aurora-fill/work
rm -rf "$W"; mkdir -p -m 700 "$W"
tar -xzf "$S/python.tar.gz" -C "$W" && tar -xzf "$S/collector.tar.gz" -C "$W" || { echo "rc=90 unpack" > "$S/DONE"; exit 1; }
"$W/python/bin/python3" -I -B "$W/upgrade/macos/collect-lsm2-fill" --identity "$S/identity.json" "$W/out"
rc=$?
[ $rc = 0 ] && [ -d "$W/out" ] && { rm -rf "$S/out"; cp -R "$W/out" "$S/out"; }
echo "rc=$rc build=$(sysctl -n kern.osversion)" > "$S/DONE"
rm -rf "$W"
sync
[ -e "$S/KEEP-RUNNING" ] || /sbin/shutdown -h now
