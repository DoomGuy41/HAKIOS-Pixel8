#!/usr/bin/env python3
"""usfpack.py IN.h OUT: the sensor hub's setup, recorded from Android on the phone itself (registry, factory calibration:
docs/BUILDING.md, "Sensors"), as one local file, fw/usf.bin, for zuma_usf.c. It is that one phone's: never committed. Records: u16 length, u8 channel (0 com.google.usf,
1 .non_wake_up), u8 kind (0 setup, 1 setup with an answer to wait for, 2 is it set up already?, 3 a start request (continuous), 4 one that answers on change, 6 the display's state)."""
import re, struct, sys
s = open(sys.argv[1]).read()
def arr(n):
    m = re.search(re.escape(n) + r'\[\d+\] = \{(.*?)\n\};', s, re.S)
    return bytes(int(x, 16) for x in re.findall(r'0x([0-9A-Fa-f]{2})', m[1]))
blob = arr('g_usf_blob')
out = b'USF1'
def rec(ch, kind, d):
    global out
    out += struct.pack('<HBB', len(d), ch, kind) + d
rec(0, 2, arr('g_usf_probe_reg'))
for c, w, l, o in re.findall(r'\{ (\d+), (\d+), (\d+), (\d+) \}', s):
    rec(int(c), 1 if int(w) else 0, blob[int(o):int(o) + int(l)])
rec(1, 3, arr('g_usf_start_accel'))
rec(1, 4, arr('g_usf_start_light'))
rec(0, 6, arr('g_usf_disp_info'))
open(sys.argv[2], 'wb').write(out)
