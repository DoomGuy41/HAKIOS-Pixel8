#!/bin/bash
# keys.sh: this phone's SSH keys, made once into ssh/ (never committed): id_phone lets you in, ssh_host_ed25519_key is the phone's own.
set -e
K=$(cd "$(dirname "$0")/.." && pwd)/ssh; mkdir -p "$K"; chmod 700 "$K"
[ -f "$K/id_phone" ] || ssh-keygen -q -t ed25519 -N '' -C phone -f "$K/id_phone"
[ -f "$K/ssh_host_ed25519_key" ] || ssh-keygen -q -t ed25519 -N '' -C phone-host -f "$K/ssh_host_ed25519_key"
[ -f "$K/authorized_keys" ] || cp "$K/id_phone.pub" "$K/authorized_keys"
