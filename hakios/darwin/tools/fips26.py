#!/usr/bin/env python3
"""corecrypto's FIPS self test passing again on the rewritten dyld shared cache.

usage: [PACSTRIP=FILE] fips26.py CACHE_DIR [STORED COMPUTED]   (darwin26/dyld-strip, after pacstrip cache)

At boot launchd runs /usr/libexec/cc_fips_test (boot task "fips", RequireSuccess: a failure stops the
system). Its integrity test computes an HMAC over corecrypto's code and compares it with the value
stored in the library. pacstrip rewrote PAC instructions in that code, so the computed value differs,
and the boot ends with "FIPS_POST failed!". The rewrite is deterministic: the value corecrypto
computes from the rewritten code is printed by the test ("MAC generated: ..."), and put here in place
of the stored one ("In variable: ..."); then the file's page hashes are made again (pacstrip resign).

Both values are worked out here (2026-12-22): the HMAC is HMAC-SHA256 with a key of one zero byte over libcorecrypto's
__TEXT,__text, the one stored in __TEXT,__fips_hmacs. The original cache beside CACHE_DIR ("dyld" where CACHE_DIR is "dyld-strip",
or CACHE_DIR's ORIGINAL=DIR) proves it for the build at hand: its code's HMAC must be the stored one, else nothing is written.
STORED COMPUTED, given as arguments, are taken instead (from a boot's log: "In variable", "MAC generated").

PACSTRIP: the pacstrip that resigns, by default arch/arm64/tools/pacstrip (darwin/userland/env.sh builds it).
Run again over a cache that already has the computed value, it makes the page hashes of those files again:
a run that stopped between the two steps is finished, not taken for done.
"""
import glob
import hashlib
import hmac
import mmap
import os
import struct
import subprocess
import sys

STORED = COMPUTED = b''
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PACSTRIP = os.environ.get('PACSTRIP') or os.path.join(REPO, 'arch/arm64/tools/pacstrip')


def corecrypto(directory):
    """(__TEXT,__text, __TEXT,__fips_hmacs) of the libcorecrypto.dylib in the cache in DIRECTORY"""
    maps = []
    for path in sorted(glob.glob(os.path.join(directory, 'dyld_shared_cache_arm64e*'))):
        if path.endswith(('.symbols', '.atlas')) or os.path.getsize(path) < 4096:
            continue
        with open(path, 'rb') as f:
            m = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
        if m[:7] == b'dyld_v1':
            at, count = struct.unpack_from('<II', m, 16)
            maps += [struct.unpack_from('<QQQ', m, at + 32 * i) + (m,) for i in range(count)]

    def read(address, size):
        for start, length, offset, m in maps:
            if start <= address < start + length:
                return m[offset + address - start:offset + address - start + size]
        sys.exit(f'fips26: {address:#x} is not in the cache of {directory}')

    # the section's name is in one Mach-O header of the whole cache: corecrypto's
    for start, length, offset, m in maps:
        at = m.find(b'__fips_hmacs\0\0\0\0__TEXT\0', offset, offset + length)
        if at >= 0:
            address, size = struct.unpack_from('<QQ', m, at + 32)
            text = m.rfind(b'__text\0\0\0\0\0\0\0\0\0\0__TEXT\0', max(offset, at - 4096), at)
            return read(*struct.unpack_from('<QQ', m, text + 32)), read(address, size)
    sys.exit(f'fips26: no __fips_hmacs section in the cache of {directory}')


def values(directory):
    """(the stored value, the one the rewritten code gives)"""
    original = os.environ.get('ORIGINAL') or os.path.join(os.path.dirname(os.path.abspath(directory)), 'dyld')
    text, stored = corecrypto(original)
    if hmac.new(b'\0', text, hashlib.sha256).digest() != stored:
        sys.exit(f"fips26: the HMAC of {original}'s corecrypto is not the stored one: this build works it out differently")
    return stored, hmac.new(b'\0', corecrypto(directory)[0], hashlib.sha256).digest()


def main():
    global STORED, COMPUTED
    if len(sys.argv) not in (2, 4):
        sys.exit(__doc__)
    directory = sys.argv[1]
    if len(sys.argv) == 4:
        STORED, COMPUTED = bytes.fromhex(sys.argv[2]), bytes.fromhex(sys.argv[3])
    else:
        STORED, COMPUTED = values(directory)
    # (before a byte is written: a value replaced and its pages not hashed again is a cache dyld refuses)
    if not os.access(PACSTRIP, os.X_OK):
        sys.exit(f'fips26: no pacstrip at {PACSTRIP} (darwin/userland/env.sh builds it; or PACSTRIP=FILE)')
    changed = []
    for name in sorted(os.listdir(directory)):
        path = os.path.join(directory, name)
        with open(path, 'r+b') as f:
            data = f.read()
            at = data.find(STORED)
            if at < 0:
                continue
            if data.find(STORED, at + 1) >= 0:
                sys.exit(f'fips26: {name}: the stored value is there more than once')
            f.seek(at)
            f.write(COMPUTED)
            changed.append(path)
            print(f'fips26: {name} at {at:#x}: stored HMAC replaced')
    if not changed:
        # replaced by an earlier run, which may have stopped before its resign: those files are resigned again
        # (it makes the same hashes of the same pages)
        for name in sorted(os.listdir(directory)):
            with open(os.path.join(directory, name), 'rb') as f:
                if COMPUTED in f.read():
                    changed.append(os.path.join(directory, name))
        if not changed:
            sys.exit('fips26: the stored value is not in this cache')
        print(f'fips26: the computed value is there already ({len(changed)} files): their page hashes made again')
    subprocess.run([PACSTRIP, 'resign'] + changed, check=True)


if __name__ == '__main__':
    main()
