# vcall.sh NUMBER SECONDS: a VoLTE call, then hung up whatever happened; captures (private) in $OUT
cd "$(dirname "$0")/../.."; export P_USB=1; : ${OUT:?}; T=tools/modem
{ echo 'export ALL=1; M=/private/var/root/mdm'; echo "\$M ${2:-20} $(python3 $T/volte.py dial $1)"; } | timeout $((${2:-20} + 8)) tools/p.sh 'sh -s' > $OUT/call.txt 2>/dev/null
python3 -I $T/volte.py read < $OUT/call.txt
ID=$(python3 -I $T/volte.py read < $OUT/call.txt | sed -n 's/.*CALL_STATUS.* call \([0-9]*\) .*/\1/p' | tail -1)
echo "hang up ${ID:-1}"
{ echo 'export ALL=1; M=/private/var/root/mdm'; echo "\$M ${3:-15} $(python3 $T/volte.py hang ${ID:-1})"; echo "\$M 1 245=0"; } | timeout $((${3:-15} + 10)) tools/p.sh 'sh -s' > $OUT/hang.txt 2>/dev/null
python3 -I $T/volte.py read < $OUT/hang.txt
