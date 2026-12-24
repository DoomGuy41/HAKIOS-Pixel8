#!/usr/bin/env python3
"""mkdarwin.py OUT.simg NAME=IMAGE[:MB] [NAME=IMAGE[:MB] ...] [--blocks N]

An Android sparse image of the Pixel 8's userdata partition (4096-byte blocks) holding a GPT of its own, one
partition (type APFS) per NAME, each starting with its IMAGE and at least MB MiB long (default: the image's size,
rounded up to 64 MiB). IMAGE "-" keeps a partition as it is on the phone: its entry is written, its blocks are not
(give its MB, the same as when it was made). IMAGE "new" is an empty one (its first MiB zeroes: init makes the volume, its
/etc/var-apfs.tmpl of exactly the partition's blocks, which this prints). MB "rest": all that is left (the last one). Flash it with `fastboot flash userdata OUT.simg`. The UEFI's PartitionDxe finds the nested GPT
and HakiOS' loader reads "darwin" by its name (payload entry rdpart); the kernel's zuma_ufs.c makes /dev/zufs_NAME of
each. Only userdata is written: the phone's own GPT is not touched.

Old form, still taken: mkdarwin.py IMAGE OUT.simg  (one partition "darwin" of 8 GiB).
"""
import argparse, os, struct, uuid, zlib

BS = 4096
ap = argparse.ArgumentParser()
ap.add_argument('args', nargs='+')
ap.add_argument('--blocks', type=int, default=229404840 // 8, help='userdata size in 4096-byte blocks')
a = ap.parse_args()

if len(a.args) == 2 and '=' not in a.args[0] and '=' not in a.args[1]:
    out_path, specs = a.args[1], [('darwin', a.args[0], 8192)]
else:
    out_path, specs = a.args[0], []
    for s in a.args[1:]:
        name, rest = s.split('=', 1)
        path, _, mb = rest.partition(':')
        specs.append((name, path, 'rest' if mb == 'rest' else int(mb) if mb else 0))

N = a.blocks
ENTRY_BLOCKS = 4                                # 128 entries x 128 bytes
last_usable = N - 2 - ENTRY_BLOCKS
APFS = uuid.UUID('7c3457ef-0000-11aa-aa11-00306543ecac')
disk_guid = uuid.uuid5(uuid.NAMESPACE_URL, 'hakios-shiba-userdata')

parts = []                                      # (name, path, first, last)
first = 256                                     # 1 MiB
for name, path, mb in specs:
    if mb == 'rest':
        parts.append((name, path, first, last_usable))
        first = last_usable + 1
        continue
    size = 0 if path in ('-', 'new') else os.path.getsize(path)
    blocks = max(mb * 256, (size + BS - 1) // BS)
    blocks = (blocks + 16383) // 16384 * 16384   # 64 MiB
    parts.append((name, path, first, first + blocks - 1))
    first += blocks
assert parts[-1][3] <= last_usable, 'partitions do not fit'

entries = b''
for name, path, f, l in parts:
    guid = uuid.uuid5(uuid.NAMESPACE_URL, 'hakios-shiba-' + name)
    entries += struct.pack('<16s16sQQQ72s', APFS.bytes_le, guid.bytes_le, f, l, 0, name.encode('utf-16-le'))
entries += b'\0' * (128 * 128 - len(entries))
ecrc = zlib.crc32(entries) & 0xffffffff


def header(my_lba, alt_lba, entries_lba):
    h = struct.pack('<8sIIIIQQQQ16sQIII', b'EFI PART', 0x10000, 92, 0, 0, my_lba, alt_lba, 2 + ENTRY_BLOCKS,
                    last_usable, disk_guid.bytes_le, entries_lba, 128, 128, ecrc)
    h = h[:16] + struct.pack('<I', zlib.crc32(h) & 0xffffffff) + h[20:]
    return h + b'\0' * (BS - len(h))


mbr = bytearray(BS)
mbr[446:462] = struct.pack('<BBBBBBBBII', 0, 0, 2, 0, 0xEE, 0xFF, 0xFF, 0xFF, 1, min(N - 1, 0xFFFFFFFF))
mbr[510:512] = b'\x55\xaa'
head = bytes(mbr) + header(1, N - 1, 2) + entries
head += b'\0' * ((parts[0][2] * BS) - len(head))
tail = entries + header(N - 1, 1, N - 1 - ENTRY_BLOCKS)

out = open(out_path, 'wb')
out.write(b'\0' * 28)
nchunks = 0


def raw(data):
    global nchunks
    assert len(data) % BS == 0
    out.write(struct.pack('<HHII', 0xCAC1, 0, len(data) // BS, 12 + len(data)))
    out.write(data)
    nchunks += 1


def skip(blocks):
    global nchunks
    if blocks:
        out.write(struct.pack('<HHII', 0xCAC3, 0, blocks, 12))
        nchunks += 1


raw(head)
done = parts[0][2]
for name, path, f, l in parts:
    if path == '-':
        print(f'{out_path}: {name} at block {f}..{l} ({(l - f + 1) * BS >> 20} MiB), kept as it is')
        continue
    skip(f - done)
    done = f
    if path == 'new':
        raw(b'\0' * (256 * BS))
        done += 256
        print(f'{out_path}: {name} at block {f}..{l} ({(l - f + 1) * BS >> 20} MiB), empty: {l - f + 1} blocks')
        continue
    with open(path, 'rb') as fh:
        while True:
            d = fh.read(64 << 20)
            if not d:
                break
            d += b'\0' * (-len(d) % BS)
            raw(d)
            done += len(d) // BS
    print(f'{out_path}: {name} at block {f}..{l} ({(l - f + 1) * BS >> 20} MiB), {path} ({os.path.getsize(path)} bytes)')
skip(N - 1 - ENTRY_BLOCKS - done)
raw(tail)
out.seek(0)
out.write(struct.pack('<IHHHHIIII', 0xED26FF3A, 1, 0, 28, 12, BS, N, nchunks, 0))
out.close()
