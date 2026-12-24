# Building

On a Linux PC, from nothing to a running phone. Made on Ubuntu 26.04 with LLVM 21 (6 cores, 30 GB of RAM); no other system has been tried.
Keep 80 GB of disk free.

**What was checked from a fresh copy of this repository:** `kernel`, `loader`, `mesa`, `metal`, `user`, `signer` and `small`: they make the compiled parts
the [installer](https://github.com/DoomGuy41/Pixel8-ios-flasher) puts on phones. The steps that need the IPSW (`unpack`, `dyld`, `system`, `userdata`)
were not run again from here; the installer does their work in its own way, and that is what was tried on a phone from start to end.

## 1. What you need

**The phone.** A Pixel 8 (`shiba`) with its bootloader unlocked. The step `flash-userdata` erases it: save what matters first, the
photos, the eSIM's codes. Keep Google's [factory image](https://developers.google.com/android/images) at hand to go back.

**Packages:**

```sh
sudo apt install build-essential git curl python3 python3-venv perl rsync xz-utils zstd unzip 7zip flex bison m4 gawk \
  autoconf automake pkg-config clang lld llvm llvm-21-dev libclang-21-dev libclang-cpp21-dev libclc-21-dev libllvmspirvlib-21-dev \
  spirv-tools spirv-tools-dev glslang-tools libdrm-dev libexpat1-dev zlib1g-dev libssl-dev uuid-dev meson ninja-build cmake gcc-aarch64-linux-gnu acpica-tools nasm \
  golang-1.25-go qemu-user apfsprogs e2fsprogs mkbootimg android-sdk-libsparse-utils fastboot openssh-client usbmuxd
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

The motion, compass, light, proximity and step sensors sit behind Google's sensor hub. It is given Google's registry (which chip is where;
`tools/usfgen.py` makes `usf.bin` of it, the same for every Pixel 8) and **your phone's own factory calibration**, which the driver reads by itself at every
start from the phone's `persist` partition (`/sensors/registry`, F2FS or ext4, never written). Nothing has to be recorded, and Android need not be rooted.

`sctl kern.hakios.usf` shows what the sensors say; the kernel's log has `usf: the phone's calibration: 0, 7 files, 0 not taken`. With another number than 0, or no
files, the sensors work without calibration. **Never erase `persist`**: no factory image brings that calibration back.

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
| `signer` | The App Store's and Weather's request signer (`hakios/tools/sapd`) |
| `small` | The small image `/hakios` |
| `system` | The system image, 11 GB |
| `userdata` | `out/userdata.simg` |
| `boot` | `out/boot.img`, 64 MB |

**256 GB model:** the partition is larger. Ask with `fastboot getvar partition-size:userdata`, divide by 4096 and set it for every step, e.g.
`export USERDATA_BLOCKS=$((0x... / 4096))`. Only the 128 GB model has been tried.

`out/boot.img` holds your SSH host key, and `out/userdata.simg` Apple's system: keep both to yourself.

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
tools/p.sh /hakios/bin/rb           # restart ("rb fastboot": into the bootloader)
```

Sileo (with Procursus' `apt` and ElleKit) and the parts of Apple's that the App Store's and Weather's signer needs are fetched by the phone itself,
from their own servers, at its first network connection: about 25 MB and one minute. Sileo's log is `/private/var/hakios/sileo_setup.log`; an empty
file `/private/var/hakios/no-sileo` made before that keeps Sileo away.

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
