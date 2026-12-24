#!/bin/bash
# put.sh DIR DEST: a directory's contents into DEST on the running phone, over the USB cable, owned by root.
# (iOS has no tar: Procursus' does it, which the phone installs by itself with Sileo at its first network connection)
set -e -o pipefail
R=$(cd "$(dirname "$0")/.." && pwd); D=$(realpath "$1"); T=$2
"$R/tools/p.sh" '/private/var/jb/usr/bin/tar --version > /dev/null 2>&1' < /dev/null || { echo "put.sh: no tar on the phone yet: connect it to Wi-Fi and wait for Sileo" >&2; exit 1; }
tar -C "$D" --owner=0 --group=0 --numeric-owner -cf - . | "$R/tools/p.sh" "/private/var/jb/usr/bin/tar -C $T -xpf -"
