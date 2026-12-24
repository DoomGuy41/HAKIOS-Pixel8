#!/usr/bin/python3 -I
# ampfw.py OUT.bin: the cs35l41 DSP firmware writes the Linux driver makes, as a list of raw blocks.
# Follows google-modules/amplifiers/snd_soc_wm_adsp/wm_adsp.c wm_adsp_load (wmfw regions -> wm_halo_region_to_reg)
# and wm_adsp_load_coeff (WMDR blocks: algorithm-relative, base from the DSP's algorithm list), with cs35l41.c's
# region bases. Algorithm list: from the kernel log Android writes: "DSP1: 0: ID cd ... XM@94
# YM@e", "1: ID f20b ... XM@17c YM@0". Amp 0 (spi19.0) loads cs35l41-dsp1-spk-prot.{wmfw,bin}, amp 1 (spi19.1, prefix
# "R") the same wmfw and R-cs35l41-dsp1-spk-prot.bin.
# Output: "AMPF", u32 count, then per block: u32 amp mask (1 = amp 0, 2 = amp 1), u32 reg, u32 len, data (4-aligned).
import os, struct, sys
FW = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/firmware/vendor/'
PM_PACKED, XM_PACKED, YM_PACKED, XM, YM = 0x10, 0x11, 0x12, 5, 6
BASE = {PM_PACKED: 0x3800000, XM_PACKED: 0x2000000, YM_PACKED: 0x2C00000, XM: 0x2800000, YM: 0x3400000}
ALGS = {0xcd: {XM: 0x94, YM: 0xe}, 0xf20b: {XM: 0x17c, YM: 0x0}}


def to_reg(t, off):
    if t in (XM, YM): return BASE[t] + off * 4
    if t in (XM_PACKED, YM_PACKED): return (BASE[t] + off * 3) & ~3
    if t == PM_PACKED: return BASE[t] + off * 5
    raise ValueError(t)


def alg_type(t):  # packed and unpacked share the algorithm's base (wm_adsp_find_alg_region by region type)
    return {XM_PACKED: XM, YM_PACKED: YM}.get(t, t)


def wmfw(name):
    d = open(FW + name, 'rb').read()
    assert d[:4] == b'WMFW'
    hlen, rev, core, ver = struct.unpack_from('<IHBB', d, 4)
    assert core == 4, core                       # WMFW_HALO
    pos = hlen
    out = []
    while pos < len(d) and len(d) - pos > 8:
        w0, ln = struct.unpack_from('<II', d, pos)
        off, t = w0 & 0xffffff, w0 >> 24
        data = d[pos + 8:pos + 8 + ln]
        if t in BASE:
            out.append((to_reg(t, off), data))
        elif t == 0xf0:
            out.append((off, data))
        pos += 8 + ln
    return out


def coeff(name):
    d = open(FW + name, 'rb').read()
    assert d[:4] == b'WMDR'
    hlen, = struct.unpack_from('<I', d, 4)
    assert struct.unpack_from('>I', d, 8)[0] & 0xff == 1
    pos = hlen
    out = []
    while pos < len(d) and len(d) - pos > 20:            # struct wmfw_coeff_item: 20 bytes
        off, t, aid, ver, sr, ln = struct.unpack_from('<HHIIII', d, pos)
        data = d[pos + 20:pos + 20 + ln]
        if t in (0xf0 << 8,):
            out.append((off, data))
        elif t in BASE:
            base = ALGS[aid][alg_type(t)]
            out.append((to_reg(t, base) + off, data))
        elif t not in (0xfe << 8, 0xff << 8, 0xfc << 8):
            raise ValueError('block type %x' % t)
        pos += (ln + 20 + 3) & ~3
    return out


fw = wmfw('cs35l41-dsp1-spk-prot.wmfw')
blocks = [(3, r, b) for r, b in fw]
blocks += [(1, r, b) for r, b in coeff('cs35l41-dsp1-spk-prot.bin')]
blocks += [(2, r, b) for r, b in coeff('R-cs35l41-dsp1-spk-prot.bin')]
with open(sys.argv[1], 'wb') as f:
    f.write(b'AMPF' + struct.pack('<I', len(blocks)))
    for m, r, b in blocks:
        f.write(struct.pack('<III', m, r, len(b)) + b + b'\0' * (-len(b) % 4))
for m, r, b in blocks:
    print('amp%d reg %08x len %d' % (m, r, len(b)))
