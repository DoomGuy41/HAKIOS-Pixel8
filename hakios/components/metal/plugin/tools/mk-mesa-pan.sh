#!/bin/bash
# The parts of Mesa the Metal driver of the Mali-G715 links (components/metal/native), cross-built for iOS as archives: the
# AIR front end (tools/mesa/air), NIR, and panfrost's shader compiler, descriptor, format and kbase code.
#
#   tools/mk-mesa-pan.sh        into $XNUDEPS/build/mesa-pan: src/ (a copy) and build-$IOS_ARCH/ (the archives)
#
#   MESA_PAN_SRC  the Mesa tree to copy: mesa/src beside this directory (mesa/fetch.sh makes it)
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=../../../../kernel/env.sh
source "$HERE/../../../../kernel/env.sh"
SRC=${MESA_PAN_SRC:-$HAKIOS/../mesa/src}
[ -f "$SRC/meson.build" ] || { echo "mk-mesa-pan.sh: no Mesa in $SRC: run mesa/fetch.sh" >&2; exit 1; }
IOS_ARCH=${IOS_ARCH:-arm64e}
CC=$XNUDEPS/host/bin/xnu-clang
SDK=${DARWIN_SDK:-$THEOS/sdks/iPhoneOS16.5.sdk}
AIR=$HERE/mesa/air
COMPAT=$(cd "$HERE/../../../mali/compat" && pwd)   # xf86drm.h, linux/*.h: what Gallium panfrost and the kbase kmod include
B=$XNUDEPS/build/mesa-pan
mkdir -p "$B"
cd "$B"

# the copy: everything but git's objects and build directories; again whenever the tree changes
rsync -a --delete --exclude=.git --exclude='/build*' "$SRC/" src/
rm -rf src/src/compiler/air
cp -r "$AIR" src/src/compiler/air
grep -q "subdir('air')" src/src/compiler/meson.build ||
	sed -i "s/^subdir('spirv')$/subdir('spirv')\n\nsubdir('air')/" src/src/compiler/meson.build
grep -q "subdir('air')" src/src/compiler/meson.build || { echo "mk-mesa-pan.sh: no place for subdir('air')" >&2; exit 1; }
# HakiOS changes to the copy (host-pointer import for IOSurfaces), see that script
python3 "$HERE/../../../mali/mesa-hakios.py" src || exit 1

if [ ! -x venv/bin/python3 ]; then
	python3 -m venv venv
	venv/bin/pip -q install mako pyyaml packaging
fi
export PATH=$B/venv/bin:$PATH
# the host's tools of the build, from the same sources: mesa_clc and panfrost_compile (panfrost's internal kernels are
# OpenCL C, compiled when Mesa is built; LLVM 21, libclang and SPIRV-LLVM of this machine)
if [ ! -x host/bin/panfrost_compile ]; then
	[ -f build-host/build.ninja ] || CC=gcc CXX=g++ meson setup build-host src --prefix="$B/host" --wrap-mode=nofallback \
		--buildtype=release -Dplatforms= -Dgallium-drivers=panfrost -Dvulkan-drivers= -Dglx=disabled -Degl=disabled \
		-Dgbm=disabled -Dopengl=false -Dgles1=disabled -Dgles2=disabled -Dllvm=enabled -Dmesa-clc=enabled \
		-Dinstall-mesa-clc=true -Dprecomp-compiler=enabled -Dinstall-precomp-compiler=true -Dxmlconfig=disabled \
		-Dzstd=disabled -Dvalgrind=disabled -Dlibunwind=disabled -Dglvnd=disabled -Dvideo-codecs= -Dtools= \
		-Dlmsensors=disabled -Dbuild-tests=false -Dshader-cache=disabled > meson-setup-host.log 2>&1 ||
		{ tail -30 meson-setup-host.log >&2; exit 1; }
	ninja -C build-host src/compiler/clc/mesa_clc src/panfrost/clc/panfrost_compile src/compiler/spirv/vtn_bindgen2 \
		> ninja-host.log 2>&1 || { tail -30 ninja-host.log >&2; exit 1; }
	mkdir -p host/bin
	cp build-host/src/compiler/clc/mesa_clc build-host/src/panfrost/clc/panfrost_compile \
		build-host/src/compiler/spirv/vtn_bindgen2 host/bin/
fi
export PATH=$B/host/bin:$PATH
cat > cross-$IOS_ARCH.ini <<INI
[binaries]
c = ['$CC', '-arch', '$IOS_ARCH', '-isysroot', '$SDK', '-D_DARWIN_C_SOURCE', '-I$COMPAT', '-mios-version-min=16.0']
cpp = ['$CC++', '-arch', '$IOS_ARCH', '-isysroot', '$SDK', '-D_DARWIN_C_SOURCE', '-I$COMPAT', '-fuse-cxa-atexit', '-mios-version-min=16.0']
objc = ['$CC', '-arch', '$IOS_ARCH', '-isysroot', '$SDK', '-D_DARWIN_C_SOURCE', '-I$COMPAT', '-mios-version-min=16.0']
ar = 'llvm-ar'
ranlib = 'llvm-ranlib'
strip = 'llvm-strip'
pkg-config = 'false'

[host_machine]
system = 'darwin'
subsystem = 'ios'
cpu_family = 'aarch64'
cpu = '$IOS_ARCH'
endian = 'little'

[properties]
needs_exe_wrapper = true
INI
BUILD=build-$IOS_ARCH
[ -f $BUILD/build.ninja ] || meson setup $BUILD src --cross-file cross-$IOS_ARCH.ini --wrap-mode=nofallback \
	--prefix=/hakios --libdir=lib --buildtype=release -Db_ndebug=true \
	-Dplatforms= -Dgallium-drivers=panfrost -Dpanfrost-kmds=kbase,panthor -Dvulkan-drivers= -Dglx=disabled -Degl=disabled -Dgbm=disabled \
	-Dllvm=disabled -Dmesa-clc=system -Dprecomp-compiler=system -Dgles1=disabled -Dgles2=disabled -Dopengl=true -Dzstd=disabled -Dxmlconfig=disabled \
	-Dexpat=disabled -Dshader-cache=enabled -Dvalgrind=disabled -Dlibunwind=disabled -Dglvnd=disabled \
	-Dvideo-codecs= -Dtools= -Dgallium-va=disabled -Dlmsensors=disabled -Dbuild-tests=false \
	> meson-setup-$IOS_ARCH.log 2>&1 || { tail -30 meson-setup-$IOS_ARCH.log >&2; exit 1; }
meson configure $BUILD -Dshader-cache=enabled -Dpanfrost-kmds=kbase,panthor > /dev/null
# (OpenGL on only so that NIR is built whole: with no API Mesa makes NIR a stub; nothing of OpenGL is built here)
ARCHIVES="src/panfrost/lib/libpan-arch-v11.a src/panfrost/lib/libpan-format-v11.a src/panfrost/lib/libpanfrost_lib.a
	src/panfrost/lib/kmod/libpankmod_lib.a src/panfrost/model/libpanfrost_model_lib.a src/panfrost/compiler/libpanfrost_compiler.a
	src/panfrost/compiler/bifrost/libpanfrost_bifrost.a src/panfrost/compiler/bifrost/libpanfrost_bifrost_disasm.a
	src/panfrost/compiler/bifrost/valhall/libpanfrost_valhall_disasm.a src/panfrost/compiler/midgard/libpanfrost_midgard.a
	src/panfrost/compiler/midgard/libpanfrost_midgard_disasm.a src/compiler/air/libair.a src/compiler/nir/libnir.a
	src/compiler/libcompiler.a src/util/libmesa_util.a src/util/blake3/libblake3.a src/c11/impl/libmesa_util_c11.a"
ninja -C $BUILD $ARCHIVES > ninja-$IOS_ARCH.log 2>&1 || { grep -m10 "error" ninja-$IOS_ARCH.log >&2; exit 1; }
echo $ARCHIVES | tr ' ' '\n' > archives-$IOS_ARCH.txt      # (in the order the plug-in links them: metal.sh)
echo "mk-mesa-pan.sh: Mesa $(cat src/VERSION) for $IOS_ARCH iOS: $(echo $ARCHIVES | wc -w) archives in $B/$BUILD"
