# Building

On a Linux PC, from nothing to a running phone. Made on Ubuntu 26.04 with LLVM 21 (6 cores, 30 GB of RAM); no other system has been tried.
Keep 80 GB of disk free.

**What was checked from a fresh copy of this repository:** the firmware step, `kernel`, `loader`, `mesa`, `metal`, `user`, `small` and `boot`; the results
match the image the phone runs. `unpack`, `dyld`, `system` and `userdata` were not run again from here, nor was this copy's `boot.img` started on a
phone. The scripts of part 5 are new and have not been run on the phone in this form.

## 1. What you need

**The phone.** A Pixel 8 (`shiba`) with its bootloader unlocked. The step `flash-userdata` erases it: save what matters first, the
photos, the eSIM's codes. Keep Google's [factory image](https://developers.google.com/android/images) at hand to go back.

**Packages:**

```sh
sudo apt install build-essential git curl python3 python3-venv perl rsync xz-utils zstd unzip 7zip flex bison m4 gawk \
  autoconf automake pkg-config clang lld llvm llvm-21-dev libclang-21-dev libclang-cpp21-dev libclc-21-dev libllvmspirvlib-21-dev \
  spirv-tools glslang-tools libdrm-dev zlib1g-dev libssl-dev uuid-dev meson ninja-build cmake gcc-aarch64-linux-gnu acpica-tools nasm \
  qemu-user apfsprogs e2fsprogs mkbootimg android-sdk-libsparse-utils fastboot openssh-client usbmuxd
```

**Two more tools:**

- [theos](https://theos.dev/docs/installation-linux) in `~/theos` (or `THEOS=DIR`), with its Linux toolchain and `sdks/iPhoneOS16.5.sdk`
  from [theos/sdks](https://github.com/theos/sdks).
- [ipsw](https://github.com/blacktop/ipsw) (3.1.761 was used) on the `PATH`.

Everything else is fetched by the scripts, at fixed versions: XNU 12377.121.6 and Apple's open sources, a macOS SDK for its headers, EDK2
`edk2-stable202608`, Mesa at `5a07217f`, avbtool, dropbear and mksh.

**Two images** you download yourself:

| What | Which |
|---|---|
| iOS | The IPSW of the **iPhone 15 Pro (iPhone16,1), iOS 26.6.2, build 23G90**. Libraries are patched at this build's addresses: no other will do |
| Android | The Pixel 8's image, build **CP3A.261005.005**, for its `vendor` and `system` partitions. The camera tables are found by address in this build's library; with another build all but the cameras should work |

## 2. The phone's firmware

`tools/firmware.sh` needs the two partitions as plain ext4 images. In Google's factory image they are `vendor.img` and `system.img` in the inner
zip (`simg2img vendor.img vendor.raw` if `file` calls them sparse). Ours came out of GrapheneOS' image of the same build.

```sh
tools/firmware.sh vendor.img system.img
```

This fills `firmware/`, which git ignores. Never publish it.

### Sensors

The motion, compass, light, proximity and step sensors sit behind Google's sensor hub, which has to be given its settings and **your phone's own
factory calibration**. We recorded what Android sends it and replay that. The recording belongs to one phone, so there is none here, and there is **no
ready-made tool** for yours yet:

- Record under Android, with root: [`usftrace.c`](https://github.com/DoomGuy41/WindowsPixel8/tree/main/de/src/usf) preloaded into the sensor
  service writes down what goes through `/dev/acd-com.google.usf` and `/dev/acd-com.google.usf.non_wake_up`.
- Turn it into `firmware/sensors/p8usf_data.h`; `tools/usfpack.py` shows the arrays it reads. Run `tools/firmware.sh` again.

Without that file everything else works, but the screen does not rotate, dim or wake when lifted.

## 3. The build

```sh
./build.sh unpack iPhone16,1_26.6.2_23G90_Restore.ipsw    # or Apple's https address: only the parts needed are fetched
./build.sh all
```

`all` is these steps, which also run alone, in this order:

| Step | Makes |
|---|---|
| `kernel` | The kernel: Apple's sources with `hakios/` applied |
| `dyld` | iOS' shared cache without Apple's pointer authentication, with corecrypto's self-test value to match |
| `loader` | `loader.efi`, with the iPhone's identity from the IPSW's device tree |
| `mesa`, `metal` | Mesa's Mali code for iOS; the Metal driver |
| `user` | Our libraries and programs for iOS; the SSH server, with keys made for you in `ssh/` |
| `small` | The small image `/hakios` |
| `system` | The system image, 11 GB |
| `userdata` | `out/userdata.simg` |
| `boot` | `out/boot.img`, 64 MB |

**256 GB model:** the partition is larger. Ask with `fastboot getvar partition-size:userdata`, divide by 4096 and set it for every step, e.g.
`export USERDATA_BLOCKS=$((0x... / 4096))`. Only the 128 GB model has been tried.

`out/boot.img` holds your SSH host key and your sensors' calibration, and `out/userdata.simg` Apple's system: keep both to yourself.

## 4. Flashing

Hold volume down and power until the bootloader shows, connect the cable, then:

```sh
./build.sh flash-userdata     # ERASES the phone
./build.sh flash              # boot_a, then restart into iOS
```

The first start takes a few minutes. `boot_a` and `userdata` are the only partitions written.

**Back to Android:** flash the factory image as Google describes. **Do not lock the bootloader before that**, and never run
`fastboot oem fuse` or `fastboot oem gsc`.

## 5. After the first start

With the phone on the cable (`usbmuxd` running):

```sh
tools/p.sh "echo hello"             # a command on the phone, as root
tools/gnssfw.sh                     # GPS: Broadcom's programs, once
tools/sileo.sh                      # Sileo, apt and ElleKit, once
tools/store.sh                      # App Store signer, once (needs golang-1.25-go in front on the PATH; see the README for how far it gets)
tools/p.sh /hakios/bin/rb           # restart ("rb fastboot": into the bootloader)
```

## 6. Changing something

| Changed | Then |
|---|---|
| A kernel driver, in `hakios/drivers/` | `./build.sh kernel boot flash` |
| A library for iOS | `./build.sh user small boot flash` |
| The Metal driver | `./build.sh metal small boot flash` |
| Boot-args, in `tools/features.sh` | `./build.sh boot flash` |
| The system image | `KEEP_VAR=1 ./build.sh small system userdata flash-userdata`, then `boot flash`: `/private/var` stays |

When a boot fails, start Linux or Android from the other slot or from RAM: the kernel's messages are in
`/sys/fs/pstore/console-ramoops-0`. If iOS itself runs, `tools/usbmux-log.py -k` prints them over the cable, and after a crash the last ones are in
`/private/var/root/lastlog` on the phone.
