# en1.sh CAPTURE CID | off: that connection's IPv4 side as iOS's interface en1 (addresses go to the phone by standard input, not shown)
cd "$(dirname "$0")/../.."; export P_USB=1
[ "$1" = off ] && V=0 || V=$(python3 -I - "$1" "$2" <<'P'
import re,sys
for l in open(sys.argv[1]):
    m=re.match(r'\s*([\d.]+) < 245 cfg \w+, (\d+): ?(.*)',l)
    if m:
        b=bytes.fromhex(m[3].replace(' ','').replace('...',''))
        if b[0]==1 and b[2:4]==b'\0\6' and len(b)>0x90 and b[14]==int(sys.argv[2]): v='%d %s %s %s %d'%(180+b[14],b[0x11:0x15].hex(),b[0x26:0x2a].hex(),b[0x3a:0x3e].hex(),b[0x8b]|b[0x8c]<<8)
print(v)
P
)
echo "/private/var/root/sctl 'kern.hakios.modem_net=$V' > /dev/null && echo set" | timeout 10 tools/p.sh 'sh -s' 2>/dev/null
