#!/bin/bash
# gnssfw.sh: Broadcom's GNSS programs (firmware/gnss, tools/firmware.sh) into /private/var/hakios-gnss of the running phone, where
# hgnss (hakios/components/location/broadcom) looks for them. Once per data partition, over the USB cable.
set -e
R=$(cd "$(dirname "$0")/.." && pwd); [ -s "$R/firmware/gnss/gpsd" ] || { echo "gnssfw.sh: run tools/firmware.sh first" >&2; exit 1; }
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT; cp -r "$R/firmware/gnss" "$W/hakios-gnss"
scp -r -O -o ProxyCommand="$R/tools/usbmux-ssh.py" -i "$R/ssh/id_phone" -o StrictHostKeyChecking=no -o UserKnownHostsFile="$R/ssh/known_hosts" \
	-o LogLevel=ERROR "$W/hakios-gnss" root@phone:/private/var/
echo "gnssfw.sh: done; the receiver starts with the next boot"
