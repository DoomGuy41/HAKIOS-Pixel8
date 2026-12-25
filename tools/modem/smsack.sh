# smsack.sh SECONDS: every SMS that comes over IMS is acknowledged (result 1: received); the capture (private) goes to $OUT/sms.txt
cd "$(dirname "$0")/../.."; export P_USB=1; : ${OUT:?}
timeout $((${1:-60} + 8)) tools/p.sh 'sh -s' > $OUT/sms.txt 2>/dev/null <<P
export ALL=1; M=/private/var/root/mdm; B=/var/jb/usr/bin; L=/private/var/root/sms.now; : > \$L
\$M ${1:-60} > \$L & n=0
while kill -0 \$! 2>/dev/null; do c=\$(\$B/grep -c ': 02001e0d' \$L); while [ "\$n" -lt "\$c" ]; do n=\$((n+1)); \$M 1 245=d1d:${RESULT:-01000000}0100000000; done; \$B/sleep 0.3; done
\$B/cat \$L; \$B/rm -f \$L
P
