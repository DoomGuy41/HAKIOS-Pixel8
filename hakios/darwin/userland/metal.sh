#!/bin/bash
# The Metal plug-in for iOS 26, arm64e, into $OBJ (darwin/userland/env.sh): $OBJ/HakiosMetal, the executable of
# HakiosMetal.bundle, which root26-darwin.sh puts into the small image and the system image links into
# /System/Library/Extensions (mkimage26.py). Metal loads it in every program that asks for a device once the kernel names
# it (boot-arg metal=1).
#
# The front is components/metal/plugin/plugin/HakiosMetalCA.m; the driver is components/metal/native: Metal on the
# Mali-G715 (Valhall v11, CSF) with no OpenGL or Vulkan between, on Mesa's shader compiler and descriptor code.
# components/metal/plugin/tools/mk-mesa-pan.sh builds those Mesa archives first.
set -e
RN=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=env.sh
source "$RN/userland/env.sh"
export IOS_ARCH=arm64e
M=$IOS_REPO/components/metal/plugin
N=$IOS_REPO/components/metal/native
ON=$OBJ/metal-native
mkdir -p "$ON"
MP=$XNUDEPS/build/mesa-pan; MS=$MP/src; MB=$MP/build-arm64e
[ -s "$MP/archives-arm64e.txt" ] || "$M/tools/mk-mesa-pan.sh"
DEFS=$(grep -m1 -A3 "build src/panfrost/lib/libpan-arch-v11.a.p/pan_desc.c.o" "$MB/build.ninja" | grep -o -- "-D[A-Za-z_0-9]*\(=[0-9A-Za-z_]*\)\?" | grep -v "^-DPAN_ARCH" | sort -u | tr '\n' ' ')
INC="-I$N -I$M/include -I$IOS_REPO/components/mali -I$IOS_REPO/components/mali/compat -I$MS/include -I$MS/src -I$MS/src/panfrost -I$MS/src/panfrost/lib -I$MS/src/panfrost/model -I$MS/src/compiler -I$MS/src/compiler/nir -I$MS/src/compiler/air -I$MB/src -I$MB/src/panfrost -I$MB/src/util -I$MB/src/compiler -I$MB/src/compiler/nir -D_DARWIN_C_SOURCE"
$DYN -c -I"$IOS_REPO/components/mali" -o "$ON/kbshim.o" "$IOS_REPO/components/mali/kbshim.c"
for src in mn_device.c mn_shader.c mn_cmd.c; do
	# shellcheck disable=SC2086
	$DYN -c -std=gnu11 -O2 -Wall -Wno-unused-parameter -Wno-missing-field-initializers -Wno-unused-function $DEFS $INC -o "$ON/${src%.c}.o" "$N/$src"
done
# shellcheck disable=SC2046
$DYN -bundle -framework Foundation -framework IOKit -framework IOSurface -framework Metal -lobjc -DHM_GALLIUM=1 \
	-I"$M/include" -I"$M/plugin" -o "$OBJ/HakiosMetal" "$M/plugin/HakiosMetalCA.m" "$M/plugin/ca_paths.c" \
	"$ON/mn_device.o" "$ON/mn_shader.o" "$ON/mn_cmd.o" "$ON/kbshim.o" \
	$(sed "s|^|$MB/|" "$MP/archives-arm64e.txt") -lc++ -lz \
	$(for f in open first_problem status formats variant_hook; do echo "-Wl,-U,_native_bridge_metal_$f"; done)
pac_strip "$OBJ/HakiosMetal"
cp "$OBJ/HakiosMetal" "$OBJ/HakiosMetal.sym"   # (unstripped: names for crash addresses)
"$THEOS/toolchain/linux/iphone/bin/strip" -x "$OBJ/HakiosMetal" 2>/dev/null
"$LDID" -S "$OBJ/HakiosMetal"
echo "  HakiosMetal: $(stat -c %s "$OBJ/HakiosMetal") bytes"
