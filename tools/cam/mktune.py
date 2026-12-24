#!/usr/bin/env python3
"""Colour tuning of the Pixel 8's cameras for libhakios-capture (camera_isp.c, isp_load_tuning, "RWCISP02").

usage: mktune.py OUTDIR      writes OUTDIR/camera-<sensor>.isp

Sources, vendor data out of Google's camera HAL apex (firmware/camera/, tools/firmware.sh; never commit):
  ghawb_para_lut_*.binarypb  white points per sensor name: field 7 = { 1: colour temperature (Google's own scale), 2: R/G, 3: B/G }
  libg3a.so                  .rodata, protobuf { 1: id { platform, sensor, type, 2 = colour }, 2: { 1: matrices } }:
                             light { 1: brightness from, to; 3: { 1: temperature to, from; 2: { 1: nine floats by rows } } }
The front sensor's entry was found by measuring it with the phone's screen as red, green and blue lamp.
The ultra-wide's is a middle one of the entries of the same platform: its number is not known.
"""
import os, struct, sys
V = os.path.dirname(os.path.abspath(__file__)) + '/../../firmware/camera/'
SENSORS = {'sandworm': ('rear_wide', 0x15bfc6), 'dokkaebi': ('front_normal', 0x29925b), 'boitata': ('rear', 0x1509b9)}

def var(b, i):
    v = s = 0
    while True:
        c = b[i]; i += 1; v |= (c & 127) << s; s += 7
        if c < 128: return v, i

def fields(b):
    i = 0; out = []
    while i < len(b):
        t, i = var(b, i); w = t & 7
        if w == 0: v, i = var(b, i)
        elif w == 5: v = struct.unpack_from('<f', b, i)[0]; i += 4
        elif w == 2: n, i = var(b, i); v = b[i:i + n]; i += n
        else: raise ValueError(w)
        out.append((t >> 3, v))
    return out

def sub(b, f): return [v for g, v in fields(b) if g == f]

def message(b, at):
    """the length-delimited field at `at`"""
    n, i = var(b, at + 1); return b[i:i + n], i + n

def lights(name):
    d = open(V + 'ghawb_para_lut_%s.binarypb' % name, 'rb').read(); out = []
    for p in sub(sub(d, 3)[0], 7):
        k, r, b = (sub(p, f)[0] for f in (1, 2, 3))
        if k <= 15000: out.append((r, b, float(k)))         # (above, blue runs away: no light people have)
    return out

def matrices(at):
    d = open(V + 'libg3a.so', 'rb').read(); _, at = message(d, at); tuning, _ = message(d, at)
    out = []
    for light in sub(sub(sub(tuning, 1)[0], 1)[0], 2):
        lo = sub(sub(light, 1)[0], 2)[0]
        if lo != 1800: continue                               # (the middle brightness; the others differ little)
        for t in sub(light, 3):
            hi, lo = (sub(sub(t, 1)[0], f)[0] for f in (1, 2)); m = struct.unpack('<9f', sub(sub(t, 2)[0], 1)[0])
            assert all(abs(sum(m[i:i + 3]) - 1) < 0.01 for i in (0, 3, 6)); out.append([float(lo), float(hi), m])
    out.sort(key=lambda x: x[0]); assert len(out) == 5
    for a, b in zip(out, out[1:]):
        if a[1] > b[0]: a[1] = b[0] = (a[1] + b[0]) / 2       # (ranges overlap: meet half way)
    return out

for sensor, (name, at) in SENSORS.items():
    m, r = matrices(at), lights(name)
    f = b'RWCISP02' + struct.pack('<I2fI', 1, 0.0, 10000.0, len(m)) + b''.join(struct.pack('<11f', a, b, *v) for a, b, v in m)
    f += struct.pack('<I', 0) + struct.pack('<I', len(r)) + b''.join(struct.pack('<3f', *x) for x in r)
    p = os.path.join(sys.argv[1], 'camera-%s.isp' % sensor); open(p, 'wb').write(f); os.chmod(p, 0o644)
    print(sensor, len(f), 'bytes,', len(r), 'lights', ['%.0f-%.0f: %.2f %.2f %.2f' % (a, b, v[0], v[4], v[8]) for a, b, v in m])
