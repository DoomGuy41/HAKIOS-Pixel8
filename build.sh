#!/bin/bash
# build.sh STEP ...: iOS 26 for the Pixel 8, step by step (docs/BUILDING.md has what each needs).
#   unpack IPSW   the iPhone's IPSW (a file, or Apple's https address) into ios26/
#   kernel        Apple's XNU with HakiOS and the Pixel 8's drivers
#   dyld          the IPSW's shared cache without pointer authentication (ios26/dyld-strip)
#   loader        the UEFI program that starts the kernel
#   mesa, metal   Mesa's Mali compiler for iOS, then the Metal driver
#   user          our libraries and programs for iOS, and the SSH server
#   signer        the App Store's and Weather's request signer (hakios/tools/sapd; needs Go 1.25)
#   small         the small image /hakios (ios26/root26-darwin.apfs) with the phone's firmware
#   system        the system image (ios26/system26-full.apfs, 11 GB)
#   userdata      out/userdata.simg: system image and an empty /private/var. KEEP_VAR=1: the phone's /private/var stays
#   boot          out/boot.img
#   all           kernel to boot, in this order (after `unpack` and tools/firmware.sh)
# And, with the phone in fastboot:
#   flash-userdata   ERASES the phone's userdata partition (KEEP_VAR=1: all but /private/var)
#   flash            out/boot.img to boot_a, then restart into iOS
# USERDATA_BLOCKS: userdata's size in 4096-byte blocks (`fastboot getvar partition-size:userdata`, divided by 4096); default: 128 GB model.
set -e -o pipefail
R=$(cd "$(dirname "$0")" && pwd); H=$R/hakios; export IOS=$R/ios26 OBJ=$R/ios26/obj THEOS=${THEOS:-$HOME/theos} METAL=1
export PATH=$PATH:/usr/sbin:$THEOS/toolchain/linux/iphone/bin       # (mkapfs, ldid)
FB=${FASTBOOT:-fastboot}; N=${USERDATA_BLOCKS:-28675605}
export VAR_BLOCKS=$((N - 2900229))                                 # (what darwin, 64 MiB, and darwinfull, 11264 MiB, leave: tools/mkdarwin.py)
mkdir -p "$R/out" "$IOS"
say() { echo "== $*"; }
[ $# -gt 0 ] || { sed -n '2,21p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }

do_unpack() { "$H/darwin/tools/unpack.sh" "$1" "$IOS"; }
do_kernel() { "$H/kernel/build.sh"; }
do_dyld() {
	(source "$H/darwin/userland/env.sh"
	rm -rf "$IOS/dyld-strip"; "$PACSTRIP" cache "$IOS/dyld-strip" "$IOS"/dyld/dyld_shared_cache_arm64e{,.[0-9]*}
	PACSTRIP=$PACSTRIP python3 "$H/darwin/tools/fips26.py" "$IOS/dyld-strip")
}
do_loader() { "$H/arch/arm64/boot/build.sh"; }
do_mesa() { "$R/mesa/fetch.sh"; IOS_ARCH=arm64e "$H/components/metal/plugin/tools/mk-mesa-pan.sh"; }
do_metal() { "$H/darwin/userland/metal.sh"; }
do_user() { "$R/tools/keys.sh"; "$H/darwin/userland/inj26.sh"; "$H/darwin/userland/ssh.sh"; }
do_signer() {
	[ -x "$IOS/sapd/sapd-ios" ] || PATH=/usr/lib/go-1.25/bin:$PATH NO_ASSETS=1 SDK=$THEOS/sdks/iPhoneOS16.5.sdk LD64=$THEOS/toolchain/linux/iphone/bin/ld \
		sh "$H/tools/sapd/build-ios.sh" "$IOS/sapd"
}
do_small() { "$H/darwin/userland/root26-darwin.sh"; }
do_system() {
	(source "$H/darwin/userland/env.sh"
	LAUNCHDAEMONS=$IOS/jobs26 WORK=$IOS/image-tree-full python3 "$H/darwin/tools/mkimage26.py" --full "$IOS/system26-full.apfs")
}
do_userdata() {
	local v=darwinvar=new:rest; [ -z "${KEEP_VAR:-}" ] || v=darwinvar=-:rest
	python3 "$R/tools/mkdarwin.py" "$R/out/userdata.simg" "darwin=$IOS/flashboot.apfs:64" "darwinfull=$IOS/system26-full.apfs:11264" $v --blocks "$N"
}
do_boot() {
	. "$R/tools/features.sh"
	python3 "$R/tools/jobs.py"                         # (launchd's list with the jobs the system image was made without)
	(cd "$H" && umask 077 && python3 tools/apfs/mkapfs.py -z --plain fw -o "$IOS/root26-darwin.apfs" "hakios=$IOS/root26-darwin-tree" | tail -1)
	# identity=: this phone's own seed (~/.config/hakios/identity/shiba, made once): the same serial number and addresses at every boot
	local id; id=$(python3 -I -c 'import sys; sys.path.insert(0, sys.argv[1]); import identity; print("%016x" % identity.seed_of("shiba"))' "$H/tools")
	(umask 077; python3 "$H/arch/arm64/boot/mkpayload.py" -o "$R/out/payload.bin" "kernel=$R/xnu-12377-hakios/BUILD/obj/mach.development.bcm2837" \
		"ramdisk=$IOS/root26-darwin.apfs" --rdpart "$(printf '%x' "$(stat -c %s "$IOS/flashboot.apfs")")" \
		--cmdline "$BASE epoch=$(date +%s) $FEATURES identity=$id $EXTRA_ARGS" > /dev/null)
	"$R/uefi/build.sh" "$R/out/payload.bin" "$R/out/boot.img"
}
in_fastboot() {
	timeout 5 "$FB" devices | grep -q fastboot || { "$R/tools/p.sh" '/hakios/bin/rb fastboot' > /dev/null 2>&1 < /dev/null & sleep 25; }
	timeout 5 "$FB" devices | grep -q fastboot || { echo "build.sh: no phone in fastboot (hold volume down and power)" >&2; exit 1; }
}
do_flash-userdata() { in_fastboot; "$FB" flash userdata "$R/out/userdata.simg"; }
do_flash() { in_fastboot; "$FB" flash boot_a "$R/out/boot.img"; "$FB" --set-active=a; "$FB" reboot; }
do_all() { for s in kernel dyld loader mesa metal user signer small system userdata boot; do say $s; do_$s; done; }

while [ $# -gt 0 ]; do
	s=$1; shift
	declare -F "do_$s" > /dev/null || { echo "build.sh: no step $s" >&2; exit 1; }
	if [ "$s" = unpack ]; then do_unpack "${1:?unpack needs the IPSW}"; shift; else [ "$s" = all ] || say "$s"; "do_$s"; fi
done
