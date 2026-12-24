#!/bin/bash
# build.sh PAYLOAD.bin OUT.img: the Pixel 8's UEFI (ShibaPkg, on upstream EDK2) with HakiOS' loader in it, and the boot image
# ABL starts: [ boot shim ][ UEFI, 7 MB ][ payload: kernel, small image, boot-args ], with the AVB footer ABL asks for.
# The first run fetches EDK2 and avbtool and builds EDK2's tools (about a minute).
set -e -o pipefail
[ $# = 2 ] || { sed -n '2,4p' "$0"; exit 1; }
PAY=$(realpath "$1"); OUT=$(realpath "$2")
W=$(cd "$(dirname "$0")" && pwd); R=$(dirname "$W"); O=$W/out; mkdir -p "$O"
EDK2=2970e5699ba6267f3384ffab20f96647578aebc8       # edk2-stable202608
AVB=https://android.googlesource.com/platform/external/avb/+/refs/tags/android-16.0.0_r1/avbtool.py?format=TEXT
AVB_SHA256=e5a664a38db623da00f080219bc0ee60a640a9dc4a872803616fae4938ac749b
cd "$W"
if [ ! -d edk2/BaseTools ]; then
	rm -rf edk2; git init -q edk2
	git -C edk2 fetch -q --depth 1 https://github.com/tianocore/edk2.git $EDK2
	git -C edk2 checkout -q FETCH_HEAD
	git -C edk2 submodule -q update --init --depth 1 BaseTools/Source/C/BrotliCompress/brotli \
		MdeModulePkg/Library/BrotliCustomDecompressLib/brotli MdePkg/Library/MipiSysTLib/mipisyst SecurityPkg/DeviceSecurity/SpdmLib/libspdm
fi
[ -s avbtool ] || curl -fsS "$AVB" | base64 -d > avbtool
echo "$AVB_SHA256  avbtool" | sha256sum -c --quiet -

# --- the UEFI
mkdir -p ShibaPkg/Hakios; cp "$R/hakios/arch/arm64/boot/loader.efi" ShibaPkg/Hakios/loader.efi
export WORKSPACE=$W PACKAGES_PATH=$W/edk2:$W GCC_AARCH64_PREFIX=aarch64-linux-gnu-
[ -x edk2/BaseTools/Source/C/bin/LzmaCompress ] || make -C edk2/BaseTools -j"$(nproc)" > "$O/basetools.log" 2>&1 || { tail -20 "$O/basetools.log"; exit 1; }
set +e; . edk2/edksetup.sh BaseTools > /dev/null; set -e
# (the clock's libraries keep the time of the build: made again each time)
rm -rf Build/ShibaPkg/DEBUG_GCC/AARCH64/EmbeddedPkg/Library/VirtualRealTimeClockLib Build/ShibaPkg/DEBUG_GCC/AARCH64/ShibaPkg/Library/ShibaRealTimeClockLib
build -a AARCH64 -t GCC -b DEBUG -p ShibaPkg/ShibaPkg.dsc -n "$(nproc)" -s -D UFS_NATIVE=1 -D GPU_DISPLAY=0 -D HAKIOS=1 > "$O/uefi.log" 2>&1 ||
	{ grep -E "error|Error" "$O/uefi.log" | head -30; tail -5 "$O/uefi.log"; exit 1; }
FD=Build/ShibaPkg/DEBUG_GCC/FV/SHIBA_UEFI.fd
[ "$(stat -c %s $FD)" = $((0x700000)) ] || { echo "build.sh: the UEFI is not 7 MB"; exit 1; }

# --- the boot image
aarch64-linux-gnu-gcc -DHAKIOS_PAYLOAD_BASE=0xEB000000 -nostdlib -static -Wl,-Ttext=0 -Wl,--build-id=none -o "$O/bootshim.elf" ShibaPkg/Tools/bootshim.S
aarch64-linux-gnu-objcopy -O binary "$O/bootshim.elf" "$O/bootshim.bin"
[ "$(stat -c %s "$O/bootshim.bin")" = 4096 ] || { echo "build.sh: the shim is not 4 KB"; exit 1; }
umask 077                # (the small image in the payload holds the phone's SSH host key)
python3 -I - "$O/Image" "$O/bootshim.bin" "$FD" "$PAY" <<'PY'
import struct, sys
out, shim, fd, pay = sys.argv[1:]
d = open(pay, 'rb').read()
image = bytearray(open(shim, 'rb').read() + open(fd, 'rb').read())
image += b'P8FW' + struct.pack('<III', 8, len(d), 0) + d          # (type 8: HakiOS' payload; the shim copies it into place)
image += b'\0' * (-len(image) % 4096)
struct.pack_into('<Q', image, 16, (len(image) + 0x1FFFFF) & ~0x1FFFFF)   # image_size: ABL puts nothing over it
open(out, 'wb').write(image)
PY
mkbootimg --header_version 4 --kernel "$O/Image" --os_version 17.0.0 --os_patch_level 2026-05 --output "$OUT"
rm "$O/Image"
python3 avbtool add_hash_footer --image "$OUT" --partition_name boot --partition_size 67108864 --salt 00
echo "uefi/build.sh: $OUT ($(stat -c %s "$OUT") bytes)"
