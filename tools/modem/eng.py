#!/usr/bin/env python3
# the modem's service-mode screens (requests 0x908 MODE[KEY], 0x909 LINE; message 0x90a) out of a capture of ALL=1 mdm
import re,sys
last=None
for l in sys.stdin:
    m=re.match(r'\s*([\d.]+) < 245 cfg \w+, (\d+): ?(.*)',l)
    if not m: continue
    b=bytes.fromhex(m[3].replace(' ','').replace('...',''))
    if len(b)>12 and b[2:4]==b'\x0a\x09':
        t=[x.decode('latin1').rstrip() for x in re.findall(rb'[ -~]{3,}',b[8:])]
        if t!=last or '-a' in sys.argv: print(m[1],b[8:14].hex(),' | '.join(t))
        last=t
