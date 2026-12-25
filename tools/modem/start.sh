# start.sh: registered (net.sh; the card's code on standard input, or NOPIN=1), internet as en1, then VoLTE. $OUT: a private directory for the captures;
# ~/.config/p8-modem.conf (or the environment) also: SETTINGS, a file with Android's settings for the modem's IMS side.  up.sh comes first.
cd "$(dirname "$0")/../.."; export P_USB=1; : ${OUT:?}; T=tools/modem; [ -f ~/.config/p8-modem.conf ] && B0="$BANDS" && . ~/.config/p8-modem.conf; export BANDS="${B0:-$BANDS}" SETTINGS
bash $T/net.sh || exit 1
{ echo 'export ALL=1; M=/private/var/root/mdm'; echo "\$M 3 $(python3 $T/dc.py 1 $APN 0 3 0)"; } | timeout 20 tools/p.sh 'sh -s' > $OUT/net1.txt 2>/dev/null
python3 -I $T/dcrd.py < $OUT/net1.txt | grep -m1 "  status" | cut -c1-50
bash $T/en1.sh $OUT/net1.txt 1
[ -n "$NOIMS" ] || bash $T/ims.sh 4 1083=0 1049=0 1058=15000 | grep REGIS
