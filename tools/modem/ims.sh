# ims.sh SECONDS [TAG=VALUE...]: once registered (net.sh), the IMS connection and the modem's IMS side; then listens. Captures (private) go to $OUT (a directory).
cd "$(dirname "$0")/../.."; export P_USB=1; : ${OUT:?}; T=tools/modem
{ echo 'export ALL=1; M=/private/var/root/mdm'; echo "\$M 1 245=91a:01000000 245=92f:03000000"; echo "\$M 5 $(python3 $T/dc.py 2 ims 1 3 3)"; } | timeout 20 tools/p.sh 'sh -s' > $OUT/pdn.txt 2>/dev/null
python3 -I $T/dcrd.py < $OUT/pdn.txt | grep status
X=$(python3 - "${@:2}" <<'P'
import struct,sys
b=b''.join(struct.pack('<HI',int(t),int(v)) for t,v in (a.split('=') for a in sys.argv[1:]))
print('245=d07:'+(struct.pack('<BH',0,len(b))+b).hex() if b else '')
P
)
A=$(python3 $T/volte.py pdn $OUT/pdn.txt 2) || exit 1
{ echo 'export ALL=1; M=/private/var/root/mdm'; echo "\$M 2 245=d39:0101 $(python3 $T/volte.py time)"; [ -f "$SETTINGS" ] && echo "\$M 1 $(cat $SETTINGS)"; [ -n "$X" ] && echo "\$M 1 $X"; echo "\$M ${1:-30} $A"; } | timeout $((${1:-30} + 15)) tools/p.sh 'sh -s' > $OUT/ims.txt 2>/dev/null
python3 -I $T/volte.py read < $OUT/ims.txt
