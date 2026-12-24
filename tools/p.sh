#!/bin/bash
# p.sh CMD...: a command on the phone, as root. Over the USB cable (usbmuxd -> the phone's 127.0.0.1:22), or on Wi-Fi with
# P_ADDR=ADDRESS. The key is ssh/id_phone (tools/keys.sh).
R=$(cd "$(dirname "$0")/.." && pwd); K=$R/ssh
O=(-i "$K/id_phone" -o StrictHostKeyChecking=no -o UserKnownHostsFile="$K/known_hosts" -o ConnectTimeout=8 -o LogLevel=ERROR)
[ -n "${P_ADDR:-}" ] && exec ssh "${O[@]}" "root@$P_ADDR" "$@"
exec ssh -o ProxyCommand="$R/tools/usbmux-ssh.py" "${O[@]}" root@phone "$@"
