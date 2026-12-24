#!/bin/bash
# firmware.sh VENDOR.img SYSTEM.img: the Pixel 8's own firmware out of Google's (or GrapheneOS') image for shiba, for this phone's
# use alone: firmware/ is never committed. Both files are plain ext4 images (simg2img makes one of a sparse image).
#   firmware/vendor/   the files as they are in the vendor partition
#   firmware/camera/   the sensors' tables, taken from the camera library
#   firmware/gnss/     Broadcom's GNSS programs (tools/gnssfw.sh copies them to the phone)
#   firmware/fw/       what goes into the small image as /hakios/fw
set -e -o pipefail
[ $# = 2 ] || { sed -n '2,7p' "$0"; exit 1; }
R=$(cd "$(dirname "$0")/.." && pwd); VI=$(realpath "$1"); SI=$(realpath "$2")
F=$R/firmware; V=$F/vendor; C=$F/camera; G=$F/gnss; T=$F/fw
mkdir -p "$V" "$C" "$G/data" "$T"
get() { # get IMAGE PATH OUT
	debugfs -R "dump $2 $3" "$1" 2> /dev/null; [ -s "$3" ] || { echo "firmware.sh: no $2 in $1" >&2; exit 1; }
}
for f in mali_csffw-r54p3.bin mfc_fw.bin cs40l26.wmfw cs40l26.bin cs40l26-svc.bin cs40l26-dvl.bin brcm/BCM.hcd fw_bcmdhd.bin_4398_d0 \
	bcmdhd.cal_ROW bcmdhd_clm.blob_4398_d0 bcmdhd_txcap.blob_4398_d0 aoc.bin cs35l41-dsp1-spk-prot.wmfw cs35l41-dsp1-spk-prot.bin \
	R-cs35l41-dsp1-spk-prot.bin; do
	get "$VI" "/firmware/$f" "$V/$(basename $f)"
done

# --- the small image's /hakios/fw
cp "$V"/cs40l26* "$V/BCM.hcd" "$V/mfc_fw.bin" "$V/fw_bcmdhd.bin_4398_d0" "$V/bcmdhd_clm.blob_4398_d0" "$V/bcmdhd_txcap.blob_4398_d0" "$T/"
cp "$V/mali_csffw-r54p3.bin" "$T/mali_csffw.bin"
cp "$V/bcmdhd.cal_ROW" "$T/bcmdhd.cal_4398"
# (compressed, 29 to 9 MB: the boot image is limited to 64 MiB; zuma_aoc.c inflates it)
python3 -I -c "import sys, zlib; open(sys.argv[2], 'wb').write(zlib.compress(open(sys.argv[1], 'rb').read(), 9))" "$V/aoc.bin" "$T/aoc.bin.z"
python3 -I "$R/tools/ampfw.py" "$T/ampfw.bin" > /dev/null

# --- cameras: the library is Google's CP3A.261005.005; its tables are found by address, so no other build will do
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
get "$VI" /apex/com.google.pixel.camera.hal.apex "$W/cam.apex"
unzip -qo "$W/cam.apex" apex_payload.img -d "$W"; rm "$W/cam.apex"
for f in /lib64/liblyric_hwl.so /lib64/libg3a.so; do get "$W/apex_payload.img" $f "$C/$(basename $f)"; done
for f in rear front_normal rear_wide; do
	get "$W/apex_payload.img" /etc/camera/ghawb_para_lut_$f.binarypb "$C/ghawb_para_lut_$f.binarypb"
done
if [ "$(sha256sum "$C/liblyric_hwl.so" | cut -d' ' -f1)" = bd3722fe21c9d021faf2fff99a40f17c9999978b48a41867e417a9d55af5da81 ]; then
	(cd "$W" && python3 -I "$R/tools/cam/prep.py" "$C/liblyric_hwl.so" > /dev/null && aarch64-linux-gnu-gcc -O1 -w -static -o h "$R/tools/cam/h.c" &&
		for x in "d0ffa0 sand4 4" "d0e9a0 d0e9a0 0" "d15480 d15480 0" "d09810 d09810 0"; do
			set -- $x; REV=$3 qemu-aarch64 -cpu max,sve-max-vq=1 ./h $1 "$C/$2.bin" > /dev/null
		done)
	python3 -I "$R/tools/cam/mkcam.py" "$T/cam.bin" > /dev/null
	python3 -I "$R/tools/cam/mktune.py" "$T" > /dev/null
else
	echo "firmware.sh: another build of the camera library than CP3A.261005.005's: no cameras" >&2
fi

# --- the satellite receiver
get "$VI" /bin/hw/lhd "$G/lhd"; get "$VI" /bin/hw/gpsd "$G/gpsd"; get "$VI" /lib64/hw/gps.default.so "$G/gps.default.so"
get "$VI" /etc/gnss/lhd.conf "$G/lhd.conf"; get "$VI" /firmware/SensorHub.patch "$G/SensorHub.patch"
get "$SI" /system/lib64/libc++.so "$G/libc++.so"
get "$VI" /etc/gnss/gps.xml "$G/gps.xml"
# (no Android sensors to ask, and the system's time taken as a first guess)
sed -i -e 's/SuplSslMethod="TLSv1_2"/SuplSslMethod="SSLv23"/' -e 's/IgnoreInjectedSystemTime="true"/IgnoreInjectedSystemTime="false"/' \
	-e 's/SensorsMask="0x244"/SensorsMask="0x0"/' "$G/gps.xml"

# --- sensors: Google's registry for the sensor hub. The phone's own calibration is not taken: the driver reads it from the phone
for f in shiba_common shiba_proto_1_1 shiba_proto_1_0 shiba_evt shiba_evt_win shiba_dvt append/motion_state append/power; do
	mkdir -p "$V/registry/append"; get "$VI" "/etc/sensors/registry/$f.reg" "$V/registry/$f.reg"
done
python3 -I "$R/tools/usfgen.py" "$V/registry" "$T/usf.bin"
chmod -R u=rwX,go=rX "$F"
echo "firmware.sh: $(ls "$T" | wc -l) files in firmware/fw ($(du -sh "$T" | cut -f1)), $(ls "$G" | wc -l) in firmware/gnss"
