# bands.sh all | BAND... | -BAND... (all but these): LTE bands the modem may use (0x731: a byte 1 = by hand, then 43 bytes, LTE first, bit N-1 = band N)
cd "$(dirname "$0")/../.."; export P_USB=1
H=$(python3 - "$@" <<'P'
import sys
allb=0xa3e0bb9f38df|0x42<<64
a=sys.argv[1:]; bits=lambda l: sum(1<<abs(int(b))-1 for b in l)
v=allb if a[0]=='all' else allb&~bits(a) if a[0][0]=='-' else allb&bits(a)
print(('00' if sys.argv[1]=='all' else '01')+v.to_bytes(32,'little').hex()+'bb000400420000000f0000')
P
)
timeout 15 tools/p.sh "export ALL=1; M=/private/var/root/mdm; \$M 2 245=731:$H; \$M 2 245=730" 2>/dev/null | python3 -I -c '
import re,sys
for l in sys.stdin:
    m=re.match(r"\s*([\d.]+) < 245 cfg \w+, (\d+): ?(.*)",l)
    b=bytes.fromhex(m[3].replace(" ","").replace("...","")) if m else b""
    if b[:1]==b"\1" and b[2:4]==b"\x30\7": v=int.from_bytes(b[56:88],"little"); print("by hand" if b[12] else "automatic","LTE bands",[i+1 for i in range(256) if v>>i&1], b[88:].hex())
    if b[:1]==b"\1" and b[2:4]==b"\x31\7": print("set: error",b[10])'
