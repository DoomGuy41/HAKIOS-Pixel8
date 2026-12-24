#!/usr/bin/env python3
"""usbmux-ssh.py [PORT]: stdin/stdout joined to the phone's 127.0.0.1:PORT (22: dropbear) over the USB cable, through
usbmuxd and the kernel's usbmux (zusb=3). For ssh/scp as a ProxyCommand, with no Wi-Fi:
    ssh -o ProxyCommand='tools/usbmux-ssh.py' -i ssh/id_phone root@phone      (tools/p.sh does this with P_USB=1)
"""
import importlib.util
import os
import select
import sys

spec = importlib.util.spec_from_file_location('ml', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'usbmux-log.py'))
port = int(sys.argv[1]) if sys.argv[1:] else 22
sys.argv = [sys.argv[0], '--import-only']
src = open(spec.origin).read().split('\nargs = sys.argv[1:]')[0]      # (its helpers, not its main part)
ml = {}
exec(compile(src, spec.origin, 'exec'), ml)
s = ml['mux_connect'](port)
fin, fout = sys.stdin.buffer.raw, sys.stdout.buffer.raw
while True:
    r, _, _ = select.select([s, fin], [], [])
    if s in r:
        d = s.recv(65536)
        if not d:
            break
        fout.write(d)
    if fin in r:
        d = os.read(fin.fileno(), 65536)
        if not d:
            break
        s.sendall(d)
