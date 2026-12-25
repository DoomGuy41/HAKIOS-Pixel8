# net.sh: the SIM's code (from standard input, not kept anywhere), the operator's settings, the access point, radio on, and the network found.
# Private values may come from ~/.config/p8-modem.conf (MANIFEST=, APN=).
# MANIFEST: the operator's entry in the modem image's cfg.db (confmap); APN: its access point.  usage: read -s C; echo $C | MANIFEST=... APN=... net.sh
cd "$(dirname "$0")/../.."; export P_USB=1; [ -f ~/.config/p8-modem.conf ] && . ~/.config/p8-modem.conf; : ${MANIFEST:?} ${APN:?}
CC=$(python3 -c "
m=bytearray(532); d=b'/vendor/firmware/carrierconfig'; m[12:16]=len(d).to_bytes(4,'little'); m[16:16+len(d)]=d
m[0x110:0x114]=(20).to_bytes(4,'little'); m[0x114:0x128]=bytes.fromhex('$MANIFEST'); print(m[12:].hex())")
AP=$(python3 -c "
m=bytearray(251); a='$APN'.encode(); m[0xc]=1; m[0xd]=14; m[0x10:0x10+len(a)]=a; m[0xda]=3; m[0xf8]=3; print(m[12:].hex())")
O=$(mktemp); trap 'rm -f "$O"' EXIT
[ -n "$NOPIN" ] || timeout 20 tools/p.sh '/private/var/root/mdm pin 1' 2>/dev/null | grep -v "^slot 2"
timeout 60 tools/p.sh "M=/private/var/root/mdm; export ALL=1; \$M 3 245=4600:$CC; \$M 1 245=800:010000000000; \$M 1 245=603:$AP; \$M ${WAIT:-25} 245=800:020000000000; \$M 1 245=700 245=701 245=702" > "$O" 2>/dev/null < /dev/null
python3 -I tools/modem/rd.py < "$O" | awk '{k=$0; sub(/^[0-9.]+ /,"",k); if (k!=p) print; p=k}' | tail -12
