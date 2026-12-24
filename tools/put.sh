#!/bin/bash
# put.sh DIR DEST: a directory's contents into DEST on the running phone, over the USB cable, owned by root.
# (iOS has no tar or mkdir: the package manager's tar goes first, over scp, when it is not there yet)
set -e -o pipefail
R=$(cd "$(dirname "$0")/.." && pwd); D=$(realpath "$1"); T=$2; J=$R/hakios/components/tweaks/jb/root/var/jb
scpp() { scp -r -O -q -o ProxyCommand="$R/tools/usbmux-ssh.py" -i "$R/ssh/id_phone" -o StrictHostKeyChecking=no -o UserKnownHostsFile="$R/ssh/known_hosts" -o LogLevel=ERROR "$@"; }
if ! "$R/tools/p.sh" '/private/var/jb/usr/bin/tar --version > /dev/null 2>&1' < /dev/null; then
	W=$(mktemp -d); trap 'rm -rf "$W"' EXIT; mkdir -p "$W/jb/usr/bin" "$W/jb/usr/lib"
	cp "$J/usr/bin/tar" "$W/jb/usr/bin/"; cp -L "$J/usr/lib/libiosexec.1.dylib" "$J/usr/lib/libintl.8.dylib" "$W/jb/usr/lib/"
	scpp "$W/jb" root@phone:/private/var/
fi
tar -C "$D" --owner=0 --group=0 --numeric-owner -cf - . | "$R/tools/p.sh" "/private/var/jb/usr/bin/tar -C $T -xpf -"
