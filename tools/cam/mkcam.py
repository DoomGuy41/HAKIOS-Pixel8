#!/usr/bin/env python3
"""mkcam.py OUT.bin [name=value ...]: the camera programs zuma_camera_fe.c runs (its struct file, prog, ev, tab).

Sources: firmware/camera/*.bin (the sensors' registers, which tools/firmware.sh gets out of Google's camera library with h.c) and the
tables of the Pixel 8a port's camera driver (hakios.akita_camera.c beside this file, Martin Valba: Android's own front-end writes and
command lists, recorded there), re-sized for the Pixel 8's sensors. The result holds vendor data: never commit it.
Options: uw_settle= uw_link= ...; scan=1 adds the link/settle test programs (see scan()).
"""
import re, struct, sys, os
H = os.path.dirname(os.path.abspath(__file__))
A = open(H + '/hakios.akita_camera.c').read()
opt = dict(a.split('=') for a in sys.argv[2:])
num = lambda k, d: int(opt.get(k, str(d)), 0)
REG, I8, I16, SET, CLR, SAY, ISAY, BURST, COMMIT, NOTE = range(10)

def body(pat):
    i = A.index(pat); i = A.index('{', i + len(pat)); j = re.compile(r'\n\t?\};').search(A, i).start()
    return re.sub(r'/\*.*?\*/', '', A[i:j], flags=re.S)
def words(p): return [int(x, 0) for x in re.findall(r'0x[0-9a-fA-F]+|\b\d+\b', body(p))]
def rows(p): return [tuple(int(x, 0) for x in re.split(r'\s*,\s*', m.strip().strip(','))) for m in re.findall(r'\{([^{}]*)\}', body(p)[1:])]

AR = 0x5000000000
class Dump:
    """h.c's output: the arena a builder filled"""
    def __init__(self, f):
        d = open(H + '/../../firmware/camera/' + f, 'rb').read(); self.ra, _, n, na = struct.unpack_from('<4Q', d); self.m = d[32 + 16 * na:][:n]
    def q(self, a): return struct.unpack_from('<Q', self.m, a - AR)[0]
    def vec(self, a):
        s, e = self.q(a), self.q(a + 8); return [(self.q(x), self.q(x + 8)) for x in range(s, e, 16)]
    def modes(self, n=0):
        if n: return [self.ra + i * 0x590 for i in range(n)]            # (an array in place, not a vector)
        s, e = self.q(self.ra), self.q(self.ra + 8); return list(range(s, e, 0x590))

def bursts(regs, wide, blob):
    """register writes as I2C writes, runs of consecutive registers in one"""
    out = []; step = 2 if wide else 1; i = 0
    while i < len(regs):
        j = i + 1
        while j < len(regs) and regs[j][0] == regs[j - 1][0] + step and (j - i) * step < 64: j += 1
        # (Samsung's 0x6f12 is a window: what is written to it in one transfer goes to the places after the one 0x602a names)
        while regs[i][0] == 0x6f12 and j < len(regs) and regs[j][0] == 0x6f12 and (j - i) * step < 128: j += 1
        if j - i > 2:
            data = b''.join(struct.pack('>H' if wide else 'B', v & (0xffff if wide else 0xff)) for _, v in regs[i:j])
            out.append((BURST, regs[i][0] | len(data) << 16, blob.add(data), 0))
        else:
            out += [(I16 if wide else I8, a, v, 0) for a, v in regs[i:j]]
        i = j
    return out

class File:
    def __init__(self): self.b = bytearray(4 + 4 + 64); self.at = []
    def add(self, d):
        while len(self.b) % 4: self.b.append(0)
        o = len(self.b); self.b += d; return o
    def prog(self, camera, w, h, stride, events, unit=None, lst=(), tabs=(), blob=b'', exp=None, post=(), close=()):
        u = dict(blocks=0, phy=0, blk=0, pch=0, lmp=0, unit=0, two=0); u.update(unit or {})
        x = dict(bayer=0, black=64, line_ns=10000, fll_min=3000, fll_max=6000, margin=20, unity=64, gmax=1024, lines=1000, gain=64, fll=3000, kind=0, bus=233000, mif=0); x.update(exp or {})
        po = self.add(b''.join(struct.pack('<4I', *y) for y in post)); cl = self.add(b''.join(struct.pack('<4I', *y) for y in close)); e = self.add(b''.join(struct.pack('<4I', *y) for y in events)); l = self.add(struct.pack('<%dI' % len(lst), *lst))
        t = self.add(b''.join(struct.pack('<3I', *y) for y in tabs)); b = self.add(blob)
        self.at.append(self.add(struct.pack('<41I', camera, w, h, stride, u['blocks'], u['phy'], u['blk'], u['pch'], u['lmp'], u['unit'], u['two'],
            e, len(events), l, len(lst) * 4, t, len(tabs), b, len(blob), x['bayer'], x['black'], x['line_ns'], x['fll_min'], x['fll_max'], x['margin'],
            x['unity'], x['gmax'], x['lines'], x['gain'], x['fll'], x['kind'], x['bus'], x['mif'], po, len(post), num('flags', 0), cl, len(close), num('turned%d' % camera, x.get('turned', 0)), 0, 0)))
    def none(self): self.at.append(0)
    def save(self, p):
        self.b += bytes(64); struct.pack_into('<2I16I', self.b, 0, 0x314d435a, len(self.at), *(self.at + [0] * (16 - len(self.at))))
        open(p, 'wb').write(self.b); os.chmod(p, 0o600)

# ---- the 8a's front-end programs, re-sized ---------------------------------------------------------------------------------
UNIT = {
    'uw': dict(blocks=2, phy=1, blk=0x400, pch=0x1000, lmp=0x500b8, unit=0x35300),
    'front': dict(blocks=1, phy=0x60, blk=0, pch=0, lmp=0x500e8, unit=0x37300),
    'main': dict(blocks=0x81, phy=2, blk=0, pch=0, lmp=0x500e8, unit=0x37300, two=1),
}
SRC = {'uw': ('uw_pdma_list[1551] =', 'uw_tab_idx[] =', 'uw_tab[2927] =', 4208, 3120), 'front': ('front_pdma_list[1546] =', 'front_pdma_tab_idx[] =', 'front_pdma_tab[2863] =', 4208, 3072),
       'main': ('main_pdma_list[1660] =', 'main_tab_idx[] =', 'main_tab[3112] =', 4624, 3472)}
stride = lambda w: (w * 10 // 8 + 63) // 64 * 64

def resize(v, w0, h0, w, h):
    t = {h0 << 16 | w0: h << 16 | w, w0 << 16 | h0: w << 16 | h, w0 << 16: w << 16, stride(w0): stride(w), 1 << 16 | w0: 1 << 16 | w, 2 << 16 | w0: 2 << 16 | w}
    return t.get(v, v)
def pyramid(w, h, pitch, rows_):
    """0x54ed0..0x54ef8: where the six levels of a w x h picture lie (after a block of pitch x rows) and their strides, packed in halves"""
    st = [-(-(-(-w >> i)) // 32) * 32 for i in range(6)]; hs = [-(-h >> i) for i in range(6)]
    at = [pitch * rows_]
    for i in range(5): at.append(at[-1] + st[i] * hs[i])
    q = [0]
    for o in at[:5] + [at[5] + 32, at[5]]: q += [o & 0xffff, o >> 16]
    q += [st[0], 0] + st[1:]
    return {0x54ed0 + 2 * i: q[i + 1] << 16 | q[i] for i in range(0, 22, 2)}
for w_, h_, p_, r_, x_ in ((1040, 780, 0x220, 98, (0xd0400000, 0x61c00000, 0x9e80000d, 0x79e00010, 0xb7200011, 0xc9a00011, 0xc9800011, 0x4200011, 0x2200000, 0xa00120, 0x400060)),
                           (1156, 868, 0x260, 109, (0x2e00000, 0xb1600001, 0xb8200010, 0xc7600014, 0xb800015, 0x20400016, 0x20200016, 0x4a00016, 0x2600000, 0xa00140, 0x400060))):
    assert tuple(v for _, v in sorted(pyramid(w_, h_, p_, r_).items())) == x_, (w_, [hex(v) for _, v in sorted(pyramid(w_, h_, p_, r_).items())])       # (the 8a's)
def grids(w, h):
    """The processing units' sizes for a w x h picture, by block 0's addresses. The rules were worked out from the 8a's three cameras
    (4208x3120, 4208x3072, 4624x3472): a grid of 64 x 48 cells, each side as large as fits, even, centred; its half and quarter sizes."""
    up = lambda a, b: -(-a // b); al = lambda a, b: up(a, b) * b
    c, e = w // 64 & ~1, h // 48 & ~1
    c, e = num('cw', c), num('ch', e)            # (tests)
    if num('square', 0): c = e = min(c, e)
    W, H = 64 * c, 48 * e; x, y = (w - W) // 2, (h - H) // 2
    gx, gy = up(w, 64), up(h, 48); r = lambda n: (65536 * 2 + n) // (2 * n)
    S_ = min(w, h * 4 // 3) // 128 * 128        # (128 x 96 square cells: one row past the picture's end and no frame ends any more)
    f = {0x54788: gy << 16 | gx, 0x5478c: r(gy) << 16 | r(gx),
         0x547b8: y << 16 | x, 0x547c0: e << 16 | c, 0x547ec: y << 16 | x, 0x547f4: e << 16 | c,
         0x54820: y << 16 | x, 0x54824: H << 16 | W, 0x54828: x << 16 | 8, 0x5482c: W << 16 | y, 0x54830: 8 << 16 | H, 0x54834: y << 16 | x, 0x54838: H << 16 | W,
         0x5484c: al(up(H, 128), 4) << 16 | al(up(W, 128), 4), 0x54874: y << 16 | x, 0x5487c: e << 16 | c, 0x54a50: S_ + 1, 0x54a54: (h - S_ * 3 // 4) // 2 << 16 | (w - S_) // 2,
         0x54aac: h << 16 | 4 * w, 0x54b78: ((w // 8 - 4) * 8 << 16) // 64, 0x54b7c: (h << 16) // 48, 0x54b80: 0x20002, 0x54b88: (h // 8) << 16 | w // 8, 0x54b94: 0,
         0x54b9c: 0x60006, 0x54ba0: 0, 0x54ba4: 0x60006, 0x54ba8: 0, 0x54bac: (h // 4) << 16 | w // 4,
         0x54e38: (x // 2) << 16 | 0x404, 0x54e3c: (W // 2) << 16 | y // 2, 0x54e40: (W // 2) << 16 | H // 2, 0x54e44: 0x80000000 | H // 2, 0x54e50: (W // 4) << 16 | 1, 0x54e54: H // 4,
         0x54e5c: 7 << 16 | al(up(W, 32), 8) * 4, 0x54e64: (y // 2) << 16 | x // 2, 0x54e68: (H // 2) << 16 | W // 2, 0x54e6c: up(H, 32) << 16 | al(up(W, 32), 8),
         0x54eb0: (H // 4) << 16 | W // 4, 0x54f48: al(w // 16, 16)}
    if num('pyr', 0):           # the pyramid over the whole picture, not cropped (the main camera's form)
        f.update({0x54e50: (w // 4) << 16, 0x54e54: h // 4, 0x54e5c: 7 << 16 | al(up(w, 32), 8) * 4, 0x54e6c: up(h, 32) << 16 | al(up(w, 32), 8), 0x54eb0: (h // 4) << 16 | w // 4})
    # the 640 x 480 pictures' scale: input (a quarter of the picture) over output, times 32, across and down, three times
    f.update({0x54bbc + 8 * i + 4 * j: v for i in range(3) for j, v in enumerate(((w // 4 << 21) // 640, (h // 4 << 21) // 480))})
    # the pyramid's strides and places in its buffer: the front camera's (64-pixel cells, at least as large)
    f.update(pyramid(f[0x54eb0] & 0xffff, f[0x54eb0] >> 16, f[0x54e5c] & 0xffff, f[0x54e6c] >> 16))
    f.update({int(k[1:], 16): int(v, 0) for k, v in opt.items() if re.fullmatch(r'R5[0-9a-f]{4}', k)})        # (tests: R54a54=0x...)
    return f
def regs(L):
    i = 0; o = {}
    while i < len(L):
        n_ = L[i] >> 14; op = L[i] & 0x3fff
        if op == 2: o.update({L[k]: L[k + 1] for k in range(i + 1, i + 1 + n_, 2)})
        elif op == 1: o.update({L[i + 1] + 4 * (k - 1): L[i + 1 + k] for k in range(1, n_)})
        i += 1 + n_
    return o
def patch(L, sizes, shift):
    """the list with those registers' values, wherever a burst or a pair writes them"""
    L = list(L); i = 0; left = set(sizes)
    def put(reg, k):
        a = reg + shift
        if a in sizes: L[k] = sizes[a]; left.discard(a)
    while i < len(L):
        n_ = L[i] >> 14; op = L[i] & 0x3fff
        if op == 2:
            for k in range(i + 1, i + 1 + n_, 2): put(L[k], k + 1)
        elif op == 1:
            for k in range(1, n_): put(L[i + 1] + 4 * (k - 1), i + 1 + k)
        i += 1 + n_
    assert not left, [hex(x) for x in left]
    return L
def fe_list(n, w, h):
    if n == 'front' and not num('own', 0):  # the ultra-wide's list on the front camera's units (its own is made for a crop of the 8a's)
        L, T, B = fe_list('uw', w, h); i = 0
        m = lambda r: r + 0x3ae8 if r >= 0x60000 else r + 0x1698 if r >= 0x50000 else r + 0x2000 if r >= 0x35000 else r - 0x400
        while i < len(L):
            n_ = L[i] >> 14; op = L[i] & 0x3fff
            if op == 2:
                for k in range(i + 1, i + 1 + n_, 2): L[k] = m(L[k])
            elif op == 1: L[i + 1] = m(L[i + 1])
            elif op == 9: L[i + 4] = m(L[i + 4])
            i += 1 + n_
        return L, T, B
    l, ti, tb, w0, h0 = SRC[n]
    L = words(l); L = [resize(v, w0, h0, w, h) if i > 3 else v for i, v in enumerate(L)]
    if not num('nogrid', 0): L = patch(L, grids(w, h), 0x1698 if n == 'uw' else 0)
    if n == 'front':            # (its list holds Android's buffer addresses: the ultra-wide's, already our scratch, by register)
        U = regs(words(SRC['uw'][0])); S = {}
        for r, v in U.items():
            if 0xa2800000 <= v < 0xa2c00000 or v == 0xa08cb000: S[r + 0x3ae8 if r >= 0x60000 else r + 0x1698 if r >= 0x50000 else r + 0x2000 if r >= 0x35000 else r - 0x400] = v
        L = patch(L, S, 0)
    T = [(a, c, d) for a, b, c, d in rows(ti)]
    if num('noproc', 0):        # the raw path alone: the processing units' writes and tables out of the list
        out = []; tb2 = []; i = 0
        while i < len(L):
            n_ = L[i] >> 14; op = L[i] & 0x3fff; seg = L[i:i + 1 + n_]
            if op == 2:
                p = [(seg[k], seg[k + 1]) for k in range(1, 1 + n_, 2) if seg[k] < 0x50000 or num('noproc', 0) & 2]
                seg = [len(p) * 2 << 14 | 2] + [x for y in p for x in y]
            elif op in (1, 9) and seg[1 if op == 1 else 4] >= 0x50000: seg = []
            out += seg; i += 1 + n_
        L = out; T = []
    return L, T, struct.pack('<%dI' % len(words(tb)), *words(tb))
def fe_events(n, w, h, phy=None):
    """(before the sensor streams, after): Android's writes without the sensor's"""
    _, _, _, w0, h0 = SRC[n]; pre = []; post = []; out = pre
    pre.append((REG, 0x1c020104, 0x3ffffff, 0))
    for k, a, v, us in rows(n + '_replay[] ='):
        if k == 1:
            if a == 0x100 and v == 1: out = post
            continue
        if phy is not None and 0x1c101000 <= a < 0x1c104000: v = phy(a, v)
        v = resize(v, w0, h0, w, h)
        if v == (h0 // 4 << 16 | w0) and n == 'main': v = h // 4 << 16 | w         # (the focus pixels' stream)
        if a == 0x1c330100: v = stride(w) // 64
        if a == 0x1c390004 + UNIT[n]['pch']: v = 0x0c008000
        v = num('E%x' % (a - 0x1c300000), v) if a >= 0x1c300000 else v        # (tests: E28804=1)
        if 0x1c040000 <= a < 0x1c100000: v = num('C%x' % (a & 0xffff), v) if v != 0x5002 else v        # (tests: C54=0x20f00, the receiver's)
        if a == 0x1c32008c: out.append((COMMIT, 0, 0, 0))
        out.append((SET if a == 0x1c020500 else REG, a, v, us))
    return pre, post

def fe_close(n):
    """Android's closing of the front end (the 8a driver's table; the front camera's: the main one's without the main one's units)"""
    out = []
    for where, off, v, us in rows({'uw': 'uw_close_seq[] =', 'main': 'main_close_seq[] =', 'front': 'main_close_seq[] ='}[n]):
        if n == 'front' and (where == 1 or where == 0 and (0x22000 <= off < 0x23000 or 0x3b000 <= off < 0x3c000 or off == 0x50150 or off == 0x200a4 and v == 0x80)): continue
        if where == 3: out += [(REG, 0x1c040004 + l * 0x10000, 0x5002, 0) for l in range(12)]
        else: out.append((REG, (0x1c300000, 0x1c040000, 0x1c020000)[where] + off, v, 0))
        out.append((REG, 0x1c320110, 0, us)) if us else None
    return out

# ---- the sensors --------------------------------------------------------------------------------------------------------------
def sandworm(f, mode=0):
    d = Dump('sand4.bin'); s = Dump('d0e9a0.bin'); m = d.modes()[mode]
    st = s.vec(s.ra); regs = st + d.vec(m + 0x1e0)
    w, h = struct.unpack_from('<II', d.m, m + 8 - AR); fll, llp = struct.unpack_from('<II', d.m, m + 0x130 - AR)
    return bursts(regs, False, f), w, h, fll, llp

SO = open(H + '/../../firmware/camera/liblyric_hwl.so', 'rb').read()
def table(at, n): return [struct.unpack_from('<QQ', SO, at + 16 * i) for i in range(n)]
def samsung(regs, f):
    """Samsung's lists: 16-bit values; register ~0 is a wait in us. The wait goes into the next write"""
    out = []; run = []; wait = 0
    def flush():
        nonlocal wait
        b = bursts(run, True, f)
        if b and wait: b[0] = b[0][:3] + (wait,); wait = 0
        out.extend(b); run.clear()
    for a, v in regs:
        if a == 0xffffffffffffffff: flush(); wait = v
        else:
            if a == 0x6f12:                 # (a run of these is one transfer after another: see bursts())
                if run and run[-1][0] != 0x6f12: flush()
                run.append((a, v))
            elif a in (0x6028, 0x602a, 0xfcfc): flush(); run.append((a, v)); flush()
            else:
                if run and run[-1][0] == 0x6f12: flush()
                run.append((a, v))
    flush(); return out
def dokkaebi(f, mode=0):
    d = Dump('d15480.bin'); m = d.modes(6)[num('fmode', mode)]
    w, h = struct.unpack_from('<II', d.m, m + 8 - AR); fll, llp = struct.unpack_from('<II', d.m, m + 0x130 - AR)
    return samsung(table(0x1fcae0, 371) + d.vec(m + 0x1e0) + d.vec(m + 0x380), f), w, h, fll, llp

def boitata(f, mode=0):
    """the main camera: Samsung, C-PHY, three trios. Its start-up by module version: bv=1 the long list, bv=2 the short one"""
    d = Dump('d09810.bin'); m = d.modes(13)[num('bmode', mode)]
    w, h = struct.unpack_from('<II', d.m, m + 8 - AR); fll, llp = struct.unpack_from('<II', d.m, m + 0x130 - AR)
    st = table(0x1be9b0, 11287) if num('bv', 1) == 1 else table(0x1eab20, 3416)
    return samsung(st + d.vec(m + 0x1e0) + d.vec(m + 0x380), f), w, h, fll, llp
def boitata_events(w, h):
    """the 8a's receiver for its main camera (link 1, PHY 2, C-PHY as here), and the front camera's units fed by link 1"""
    csis = lambda e: 0x1c040000 <= e[1] < 0x1c300000 and e[0] != COMMIT
    out = []
    for a, b in zip(fe_events('main', w, h), fe_events('front', w, h)):
        at = next((i for i, e in enumerate(b) if csis(e) and e[1] >= 0x1c100000), len(b))     # (the link and the PHY where Android set them)
        out.append([e for e in b[:at] if not csis(e)] + [e for e in a if csis(e)] + [e for e in b[at:] if not csis(e)])
    # 0x600 lrte_config: bit 31 = the sensor's packets come back to back (EPD, no low-power state between them): without it only the short ones are seen
    out = [[(e[0], e[1], num('C600', 0xffff7fff), e[3]) if e[1] == 0x1c050600 else e for e in x] for x in out]
    # the lanes' equaliser as this phone's own settings have it (out/cam/csis_phy_link_phy_settings.binarypb: rout 1, nc 31, cap 9, rsel 10,
    # bias 61; register 8 = nc << 4 | rout, 0xc = bias << 10 | on << 9 | rsel << 4 | cap): the 8a's rout is 3, its cap 11
    lane = {8: num('P8', 0x1f1), 0xc: num('Pc', 0xf6a9)}
    for x in range(0, 0x100, 4):            # (tests: P30=0x.. sets that register in all three lanes)
        if 'P%x' % x in opt: lane[x] = num('P%x' % x, 0)
    out = [[(e[0], e[1], lane[e[1] & 0xff], e[3]) if 0x1c101800 <= e[1] < 0x1c101b00 and (e[1] & 0xff) in lane else e for e in x] for x in out]
    # 0x60, the lane's clock recovery: 1 | code << 4, the code this phone's settings give for its rate (rx_eq 6 up to 6500 Mbit/s); the 8a leaves it
    if num('P60', 0x61):
        out = [[y for e in x for y in ([(REG, e[1] - 4, num('P60', 0x61), 0), e] if 0x1c101800 <= e[1] < 0x1c101b00 and e[1] & 0xff == 0x64 else [e])] for x in out]
    link = lambda e: (e[0], e[1], 0x1000200, e[3]) if e[1] == 0x1c32048c else (e[0], e[1], UNIT['main']['phy'], e[3]) if e[1] == 0x1c020500 else e
    return [[link(e) for e in x] for x in out]

def settle(n):
    s = num(n + '_settle', -1)
    if s < 0: return None
    return lambda a, v: (v & ~0x1ff) | s if (a & 0xff) == 0x30 and v & 0xff == 0x37 else v

def lanes_say(link): return [(SAY, 0x1c040000 + link * 0x10000 + o, 0, 0) for o in (0x14, 0x1c, 0x500, 0x614, 0x61c, 0x624, 0x62c)]

if __name__ == '__main__':
    f = File()
    if num('main', 1) and SO:
        ms, mw, mh, mfll, mllp = boitata(f); mpre, mpost = boitata_events(mw, mh); ML, MT, MB = fe_list('front', mw, mh)
        mexp = dict(turned=1, bayer=num('main_bayer', 1), line_ns=int(1e9 / 30 / mfll), fll_min=mfll, fll_max=mfll * 2, margin=20, lines=mfll - 40, gain=64 * 4, fll=mfll, mif=num('mmif', 1014000), kind=1, gmax=1024, bus=num('mbus', 533000))
        mstart = [(I16, 0xfcfc, 0x4000, 0), (I16, 0x340, mfll, 0), (I16, 0x202, mfll - 40, 0), (I16, 0x204, 0x80, 0)]
        msay = [(SAY, 0x1c050000 + o, 0, 0) for o in (4, 0x14, 0x1c, 0x24, 0x2c, 0x40, 0x44, 0x500, 0x504, 0x614, 0x61c, 0x624, 0x62c)] + [(SAY, 0x1c300000 + o, 0, 0) for o in (0x20110, 0x2008c, 0x20420, 0x20424, 0x20428)] + [(ISAY, r, 0, 0) for r in (0, 2, 4, 0x100, 0x112, 0x114, 0x136, 0x202, 0x300, 0x302, 0x304, 0x306, 0x308, 0x30a, 0x30e, 0x310, 0x312, 0x340, 0x342, 0x34c, 0x34e, 0x900, 0xb30)]
        f.prog(0, mw, mh, stride(mw), ms + mstart + mpre + [(I16, 0x100, 0x100, 100)] + mpost, dict(UNIT['front'], phy=UNIT['main']['phy']), ML, MT, MB, mexp, msay if num('flags', 0) else (), fe_close('front'))
        print('main %dx%d fll %d' % (mw, mh, mfll), len(ms), 'sensor writes')
    else: f.none()
    fs, fw_, fh, ffll, fllp = dokkaebi(f); ffll = num('ffll', ffll)
    hsphy = lambda a, v: (num('front_settle', 8) if (a & 0xff) == 0x30 and v & 0xff == 0x37 else num('front_con2', 0x202) if a & 0xff == 0x10 and v == 0x302 else v)
    fpre, fpost = fe_events('front', fw_, fh, hsphy); FL, FT, FB = fe_list('front', fw_, fh)
    fu = 'uw' if num('via', 0) else 'front'
    if fu == 'uw':              # the front sensor (link 6) through the ultra-wide's units (block 1): 0x2088c's top byte is the link
        FE_ = lambda e: e[0] in (REG, SET) and e[1] >= 0x1c300000 or e[0] == COMMIT
        upre, upost = fe_events('uw', fw_, fh); FL, FT, FB = fe_list('uw', fw_, fh)
        upre = [(e[0], e[1], 0x6000200, e[3]) if e[1] == 0x1c32088c else e for e in upre]
        mix = lambda u, c: [e for e in u[:next((i for i, e in enumerate(u) if not FE_(e)), 0)]] + [e for e in c if not FE_(e)] + [e for e in u[next((i for i, e in enumerate(u) if not FE_(e)), 0):] if FE_(e)]
        fpre, fpost = mix(upre, fpre), mix(upost, fpost)
    fexp = dict(bayer=num('front_bayer', 1), line_ns=int(1e9 / 30 / ffll), fll_min=ffll, fll_max=ffll * 2, margin=8, lines=ffll - 40, gain=64 * 4, fll=ffll, mif=1014000, kind=1, gmax=1024, bus=num('fbus', 533000))
    fs = fs + [(I16, 0xfcfc, 0x4000, 0)] + [(I16, int(k[1:], 16), int(v, 0), 0) for k, v in opt.items() if re.fullmatch(r'S[0-9a-f]{3,4}', k)]        # (tests: Sb04=0, the sensor's)
    fstart = [(I16, 0xfcfc, 0x4000, 0), (I16, 0x340, ffll, 0), (I16, 0x202, ffll - 40, 0), (I16, 0x204, 0x80, 0)]
    FEREG = lambda blk, unit, pch: [(SAY, 0x1c300000 + o, 0, 0) for o in [0x20110, 0x2008c] + [0x20400 + blk + x for x in (0x20, 0x24, 0x28, 0x38, 0x3c, 0xa0, 0x108, 0x154, 0x1c0)] + [unit, 0x90010 + pch, 0x90014 + pch]]
    LINK = lambda l: [(SAY, 0x1c040000 + l * 0x10000 + o, 0, 0) for o in (4, 0x14, 0x1c, 0x24, 0x2c, 0x40, 0x44, 0x500, 0x504, 0x614, 0x61c, 0x624, 0x62c)]
    def dumpregs(blk, uw):      # (tests: dump=FILE: the registers in FILE, by the front camera's addresses, said after a session)
        back = lambda r: r if 0x50000 <= r < 0x51000 else r - 0x3ae8 if r >= 0x60000 + 0x3ae8 else r - 0x1698 if r >= 0x51698 else r - 0x2000 if 0x37000 <= r < 0x38000 else r + 0x400 if r < 0x20800 else r
        return [(SAY, 0x1c300000 + (back(r) if uw else r), 0, 0) for r in (int(x, 16) for x in open(opt['dump']).read().split())]
    if 'cw' not in opt and 'ch' not in opt: f.prog(1, fw_, fh, stride(fw_), fs + fstart + fpre + [(I16, 0x100, 0x100, 100)] + fpost, dict(UNIT[fu], phy=UNIT['front']['phy']), FL, FT, FB, fexp, dumpregs(0, fu == 'uw') if 'dump' in opt else FEREG(0, 0x37300, 0) + LINK(6) if num('flags', 0) else (), fe_close(fu))
    s, w, h, fll, llp = sandworm(f); fll = num('fll', fll)
    if 'uww' in opt:            # (tests: the ultra-wide cropped to another size)
        w, h = num('uww', w), num('uwh', h)
        s = s + [(I8, r + i, b, 0) for r, v in ((0x34c, w), (0x34e, h), (0x40c, w), (0x40e, h)) for i, b in enumerate((v >> 8, v & 255))]
    pre, post = fe_events('uw', w, h, settle('uw')); L, T, B = fe_list('uw', w, h)
    exp = dict(bayer=num('uw_bayer', 0), line_ns=int(1e9 / 30 / fll), fll_min=fll, fll_max=fll * 2, margin=20, lines=fll - 40, gain=64 * 4, fll=fll, mif=1014000)
    start = [(I8, 0x340, fll >> 8, 0), (I8, 0x341, fll & 255, 0), (I8, 0x202, (fll - 40) >> 8, 0), (I8, 0x203, (fll - 40) & 255, 0), (I8, 0x204, 3, 0), (I8, 0x205, 0, 0)]
    if num('noproc', 0): UNIT['uw']['lmp'] = 0x2084c
    say = [(SAY, 0x1c300000 + o, 0, 0) for o in [0x20110, 0x20114, 0x2008c] + [0x20800 + x for x in (0x20, 0x24, 0x28, 0x38, 0x3c, 0xa0, 0xac, 0xbc, 0xc0, 0xc4, 0x100, 0x108, 0x140, 0x150, 0x154, 0x1b0, 0x1b4, 0x1c0, 0x308)] +
        [0x35300, 0x35304, 0x90000, 0x91000, 0x91010, 0x91014]] + [(SAY, 0x1c040000 + o, 0, 0) for o in (4, 0x14, 0x1c, 0x24, 0x2c, 0x40, 0x44, 0x500, 0x504, 0x614, 0x61c, 0x624, 0x62c)]
    f.prog(2, w, h, stride(w), s + start + pre + [(I8, 0x100, 1, 100)] + post, UNIT['uw'], L, T, B, exp, dumpregs(0, 1) if 'dump' in opt else say if num('flags', 0) else (), fe_close('uw'))
    # 3: which link sees the ultra-wide: its stream into D-PHY 0/link 0 as the 8a has it, the settle time stepped, the link asked each time
    csis = [e for e in fe_events('uw', w, h)[0] if e[1] == 0x1c020104 or 0x1c040000 <= e[1] < 0x1c300000]
    csis = [(REG, 0x1c320008, 0xf, 0), (REG, 0x1c320010, 1, 0), (REG, 0x1c330f00, 1, 1500), (REG, 0x1c330c00, 1, 0), (REG, 0x1c330c04, 1, 0), (REG, 0x1c330c08, 0x1a, 0)] + csis
    sc = [(ISAY, 0x136, 0, 0), (I8, 0x100, 1, 1000), (NOTE, 0, 0, 100000), (ISAY, 0x100, 0, 0), (ISAY, 0x5, 0, 0)] + lanes_say(0)
    for t in range(num('from', 2), num('to', 64), num('step', 2)):
        sc += [(REG, 0x1c040000 + 0x14, 0xffffffff, 0), (REG, 0x1c04001c, 0xffffffff, 0)]
        for l in (0x1300, 0x1400, 0x1500, 0x1600): sc += [(REG, 0x1c100000 + l + 0x30, t, 0)]
        sc += [(NOTE, 0, t, 90000)] + lanes_say(0)
    f.prog(2, w, h, stride(w), s + start + csis + sc + [(I8, 0x100, 0, 0)], UNIT['uw'])
    # 4: every receiver and every link at once: where does the sensor arrive (settle time stepped in all of them)
    CLK = (0x1200, 0x1700, 0x2200, 0x2700, 0x2c00, 0x3100, 0x3600, 0x3700, 0x3c00); LANES = [x for c in (0x1200, 0x1700, 0x2200, 0x2700, 0x2c00, 0x3100, 0x3700) for x in range(c + 0x100, c + 0x500, 0x100)]
    sw, sh = (fw_, fh) if num('who', 3) == 2 else (w, h); base = csis[:6]; al = [(REG, 0x1c101000 + o, v, 0) for o, v in ((0, 0x10), (4, 0x110), (8, 0x3223), (0xc, 0), (0x10, 0x200), (0x14, 0))]
    for c in CLK: al += [(REG, 0x1c100000 + c + o, v, 0) for o, v in ((4, 0x1334), (8, 5), (0xc, 0xf0ae), (0x10, 2), (0x14, 0x8600), (0x18, 0x4000), (0x30, 0x103), (0x40, 1), (0, 3))]
    for c in LANES: al += [(REG, 0x1c100000 + c + o, v, 0) for o, v in ((4, 0x1334), (8, 0xd), (0xc, 0x20ae), (0x10, num('con2', 0x302)), (0x14, 0x8600), (0x18, 0x4000), (0x30, num('first', 0x137)), (0x34, 3), (0x40, num('skew', 1)), (0x50, 0x81a), (0, 1))]
    for l in range(12): al += [(REG, 0x1c040000 + l * 0x10000 + o, v, 0) for o, v in ((0x690, 0), (0x40, 0x30ac), (0x44, sh << 16 | sw), (0x50, 0xb048), (0x54, 0x10000 | sw), (0x600, 0x7fff7fff), (4, 0x5f01), (0xc, 0xf), (0x20, 0), (0x28, 0))]
    al += [(SET, 0x1c020500, num('phy', 0x1ff), 0)]
    for l in range(12): al += [(REG, 0x1c040000 + l * 0x10000 + o, v, 183 if o == 0x10 and l == 0 else 0) for o, v in ((0x10, 0x1fff1ff), (0x18, 0x7e))]
    say = lambda: [(SAY, 0x1c040000 + l * 0x10000 + o, 0, 0) for l in ([num('link', 0)] if 'link' in opt else range(12)) for o in ((0x14, 0x1c, 0x500, 0x614, 0x61c, 0x624, 0x62c) if num('src', 0) else (0x500,))]
    def allscan(sensor, sel, stop):
        sc = [sel, (NOTE, 0, 0xfff, 100000)] + say()
        for t in range(num('from', 2), num('to', 0 if 'phy' in opt and 'to' not in opt else 64), num('step', 4)):
            sc += [(REG, 0x1c040000 + l * 0x10000 + 0x14, 0xffffffff, 0) for l in range(12)] + [(REG, 0x1c100000 + c + 0x30, t | num('clk', 0) << 8, 0) for c in LANES] + [(NOTE, 0, t, 90000)] + say()
        return sensor + base + al + sc + [stop]
    f.prog(2, w, h, stride(w), allscan(s + start, (I8, 0x100, 1, 1000), (I8, 0x100, 0, 0)), UNIT['uw'])
    f.prog(1, fw_, fh, stride(fw_), allscan(fs + fstart, (I16, 0x100, 0x100, 1000), (I16, 0x100, 0, 0)), UNIT['front'])      # 5: the same for the front camera
    f.save(sys.argv[1]); print(len(f.b), 'bytes; ultra-wide %dx%d stride %#x fll %d' % (w, h, stride(w), fll))
