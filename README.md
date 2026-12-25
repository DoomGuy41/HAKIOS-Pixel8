# HAKIOS-Pixel8: iOS 26 on the Google Pixel 8

iOS 26.6.2 (the iPhone 15 Pro's, build 23G90) running natively on a Google Pixel 8 (`shiba`, Tensor G3): no virtual machine, no
emulator. Apple's open-source XNU kernel, ported by [HakiOS](https://github.com/oosexgang/hakios-xnu-kernel) and given drivers for the
Pixel's hardware here, starts Apple's own system from the phone's storage: launchd, SpringBoard, the apps.

This branch holds **source code only**. Apple's system, Google's firmware and Broadcom's programs are not in it: you take them from
your own IPSW and your phone's factory image, with the scripts here. How to build: **[docs/BUILDING.md](docs/BUILDING.md)**.

**An installer with a window**, one file for Windows, macOS or Linux, with nothing to build: [Pixel8-ios-flasher](https://github.com/DoomGuy41/Pixel8-ios-flasher) ([download](https://github.com/DoomGuy41/Pixel8-ios-flasher/releases),
experimental): a whole installation with it, from stock Android on Windows, has been done on one phone. It fetches our compiled kernel, drivers and
libraries from the [`prebuilt`](https://github.com/DoomGuy41/HAKIOS-Pixel8/tree/prebuilt) branch of this repository.

[![The installer](https://raw.githubusercontent.com/DoomGuy41/Pixel8-ios-flasher/main/docs/prepare.png)](https://github.com/DoomGuy41/Pixel8-ios-flasher)

> **Read this first.** It is an experiment, for people who can recover a phone with `fastboot`. It needs an unlocked bootloader and
> **erases everything on the phone** (`userdata`). Only `boot_a` and `userdata` are written, so going back to Android is flashing the
> factory image. Never flash bootloader partitions, and never lock the bootloader with this installed: that can brick the phone.
> Charging, clocks and temperatures are driven by code written here. Don't use it as your only phone: **there are no calls.**

## What works

Checked on one phone, a Pixel 8 with 128 GB.

| Part | State | How |
|---|---|---|
| Boot | Works: storage to Lock Screen, no PC | Own UEFI, HakiOS' loader, XNU at EL1; nothing stays at EL2 |
| Processor | Works: all 9 cores, clocks, heat control, idle and system sleep | `zuma_acpm.c`, `psci_smp.c` |
| Display | Works: 120 Hz, brightness, auto-brightness | `zuma_display.c` |
| Touch, buttons | Works | `zuma_touch.c`, `zuma_buttons.c` |
| Graphics | Works: every app draws with the GPU | Metal driver for the Mali-G715 (`hakios/components/metal/native`) over Mesa's shader compiler |
| Storage | Works: all of the flash, settings and data kept | `zuma_ufs.c`, writable APFS |
| Wi-Fi | Works: 2.4, 5 and 6 GHz, WPA2 and WPA3 | `zuma_wlan.c` (BCM4398) |
| Bluetooth | Works: found and connected AirPods (with a "cannot verify" notice); little tested beyond that | `zuma_bt.c` |
| Speakers, microphones | Works | `zuma_aoc.c`, `zuma_audio.c` |
| Vibration | Works, with iOS' own waveforms | `zuma_haptic.c` (CS40L26) |
| Flashlight | Works | `zuma_torch.c` |
| Cameras | Works: photo, Live Photo, film to 4K at 30 fps; main, ultra-wide, front; autofocus | `zuma_camera*.c`, `components/camera` |
| Video | Works: H.264, HEVC, VP9 decoded, H.264 and HEVC encoded in hardware; AV1 in software | `zuma_mfc.c`, `components/video` |
| Battery | Works: charging, USB Power Delivery, battery page in Settings | `zuma_battery.c` |
| Motion, compass, light, lift to wake | Works, with the phone's own calibration, [read from its `persist` partition](docs/BUILDING.md#sensors) | `zuma_usf.c`, `persist_core.h` |
| USB | Works: pairing, photos to a PC, SSH over the cable | `zuma_usbmux*.c`, `zuma_ptp.c` |
| Safari with its downloads, Files, YouTube, screen recording | Works | `apfs_rw.c` (what Files asks of the file system) |
| Sileo and tweaks | Works: the phone installs Sileo by itself at its first network connection (rootless Procursus, ElleKit; [how to refuse it](docs/BUILDING.md#5-after-the-first-start)); settings pages, safe mode. Many tweaks refuse iOS 26 themselves | `components/tweaks` |

## Written, not proven

| Part | What is known | How |
|---|---|---|
| GPS | The receiver starts and searches, and test positions reach the apps; **no real position outdoors yet** | Broadcom's own Android programs, run by a small loader (`components/location/broadcom`) |
| NFC | The chip polls, and simulated tags show up in iOS; **no real tag tried** | `zuma_nfc.c` (ST54L), `components/nfc` |
| Step counter, proximity sensor | The sensors answer; no real walk and no call to try them with | `zuma_usf.c` |
| 256 GB model | Never tried | |

## What doesn't

| Part | State |
|---|---|
| Calls, SMS, mobile data | **Not usable in iOS yet; works by hand from the PC** (`tools/modem/start.sh`, not started by the installed system). The modem takes the SIM's code and registers on 4G; **4G data reaches iOS as an interface (61-73 Mbit/s, IPv4)**; VoLTE registers, test calls connect and SMS arrive, but the call's sound, the Phone and Messages apps and the signal bars are not there. LTE band 7 fails from idle on the one network tried and is excluded; 5G not seen yet |
| Apple ID, App Store | The store has opened and shown its pages; Apple has since refused them (HTTP 429). **Signing in fails**, so nothing can be installed from it, and apps protected by FairPlay would not start. iMessage and FaceTime need the sign-in too |
| Face ID, fingerprint, Secure Enclave, Apple Pay | None: that hardware is Apple's. The fingerprint reader is not driven |
| Always-on display | Written, switched off: buggy |
| HEIC | Photos are written in software |
| Camera | No 60 fps, no night mode, no laser focus; focus takes about 5 s in dim light; the front camera has frozen a few times, cause unknown |
| Fast charging above USB PD (27 W charge pump) | Written, never tried with a charger; off (`zpps=2`) |
| USB-C as host (keyboards, drives) | Written, untested; off |
| Deep sleep of the whole chip | Written; off, it disturbs Wi-Fi |
| Updating a package with Sileo's own button | Not tried (`apt` works) |

**Speed.** The interface runs at 120 Hz. Of the refreshes with something moving, this share had a new picture (three rounds each, on the published build): opening
Control Center 97 %, closing it 95 %, opening the notifications 93 %, closing them 98 %, opening Spotlight 90 %, closing it 79 %, closing an app 89 %, scrolling in
an app just opened 78 %. Going to the next Home Screen page gives 46 %, back 84 %: the swipe itself has every refresh, the fade after it runs at 30 frames a second in iOS itself.
Safari scrolls at 99 %, also after the screen was off; it used to stick at 79 % after some wake-ups. The Lock Screen's wallpaper gallery runs at about 84 frames a second, its picker at 73-105.
Some frames are still lost while an app opens (71 %, part of it iOS' own slower fades). The first minute or two after a boot are busy.

Speedometer 3.1 in Safari gives 12 to 13, with a fix taken over from a newer WebKit than iOS 26.6.2 has. A real iPhone 15 Pro gave 45, very probably with iOS 27.

## How it fits together

```
ABL (Google's bootloader)
 └─ boot_a: boot shim ─ UEFI (uefi/) ─ HakiOS' loader ─ XNU (hakios/)
                                                         ├─ small image /hakios: our libraries, Metal driver, phone's firmware
                                                         └─ userdata, a partition table of its own:
                                                              darwin      the first root
                                                              darwinfull  iOS, read only
                                                              darwinvar   /private/var, kept
```

- The kernel is plain arm64: the Tensor's cores have ARM's pointer authentication, not Apple's, so the system's arm64e code is
  rewritten without it (`arch/arm64/tools/pacstrip.c`).
- Apple's closed kernel parts (IOSurface, the framebuffer, the keystore, ...) are replaced by small versions (`hakios/drivers/iokit`).
- What iOS expects of iPhone hardware is answered by libraries the kernel puts into a few system programs
  (`darwin/userland/root26-darwin.sh` lists them, one reason each).

| Directory | What |
|---|---|
| `build.sh` | The whole build, step by step |
| `hakios/` | HakiOS with the Pixel 8's drivers (`drivers/board/zuma_*`) and iOS parts (`components/`), without what this phone does not need. From HakiOS commit `f9ef8c6d` |
| `uefi/` | The Pixel 8's UEFI, from [WindowsPixel8](https://github.com/DoomGuy41/WindowsPixel8) |
| `mesa/` | Our changes to Mesa as one patch |
| `tools/` | Firmware extraction, boot-args, phone access |

## Credits

This stands on other people's work.

- **[HakiOS](https://github.com/oosexgang/hakios-xnu-kernel)**: the port of XNU this is built on, its loader, APFS, the replacements for Apple's closed
  parts and most of the iOS side. Its page names oodze, netusd, [chainarb](https://github.com/chainarb), [wryzzew](https://github.com/wryzzew), hxfuxyyXD and
  [hualuo520](https://github.com/hualuo520) (Rhaenja Hun); shimoku74, vcvkk, hxfuxyy, wannqn, asahi0416 and advnpzn are among its commits' authors.
- **Martin Valba** ([Martinvlba](https://github.com/Martinvlba/hakios-devices-akita)): the Pixel 8a port. The Wi-Fi, PCIe, Bluetooth, vibration,
  flashlight, camera, USB and PTP drivers here started as his, and the camera's front-end tables are his recordings.
- **[3kierz](https://github.com/3kierz/hackios-devices-shiba)**: the first Pixel 8 package from that port.
- **[frxncyyy](https://github.com/frxncyyy/ios-denniz)** (OnePlus Nord 2) and **dipa-studio's ios-sweet**: findings about iOS' daemons, credited in
  `hakios/NOTICE.md`.
- **[Wiktor Wdowiak](https://github.com/WiktorWdowiak/scion-crownlte)** (scion-crownlte): the App Store and anisette notes.
- **[Mesa](https://mesa3d.org)**, its Panfrost and PanVK developers above all; **abhay-byte** and zenithblue-oss
  ([panvk-kbase-android](https://github.com/zenithblue-oss/panvk-kbase-android)): Mesa on Arm's kernel interface.
- **[TianoCore EDK2](https://github.com/tianocore/edk2)**; exynos9810-woa, edk2-msm and edk2-exynos: the boot shim's design.
- **Google's** open kernel modules for the Tensor, the reference for the hardware, and the UFS calibration code; **GrapheneOS**: images.
- **Apple**: XNU and its open-source releases.
- **blacktop** ([ipsw](https://github.com/blacktop/ipsw)); **[theos](https://github.com/theos/theos)**; **eafer** (apfsprogs, libzbitmap); **Eric Biggers** (libdeflate); **majd**
  ([ipatool](https://github.com/majd/ipatool), MIT) and the **[Unicorn](https://github.com/unicorn-engine/unicorn)** engine (GPLv2), the request signer; **dropbear** and **mksh**; **libimobiledevice** (usbmuxd).
- **Procursus**, **Sileo** (coolstar and the Sileo team), **ElleKit** (evelyneee): fetched by the phone from their own servers, not included. **zstd**'s small decoder (Meta, BSD) unpacks them.
- **DoomGuy41**: the UEFI and the Pixel 8 port. Written with [Claude Code](https://claude.com/claude-code).

Something of yours without your name, or not as you want it? Open an issue and it will be put right.

## Licence

What was written for this project is under the **GNU Affero General Public License v3.0** ([LICENSE](LICENSE)). That is the build script,
`tools/`, `docs/`, the native Metal driver, and the Pixel 8 drivers and components not named below. The rest keeps its authors' licence, which the AGPL does
not change:

| What | Licence |
|---|---|
| `hakios/`, what came from HakiOS, our changes to its files included | MIT for its own work, APSL-2.0 for what extends Apple's kernel (`hakios/NOTICE.md`, `hakios/LICENSES/`); a file's own header comes first |
| `zuma_wlan.c`, `zuma_wlan_pcie.c`, `zuma_bt.c`, `zuma_haptic.c`, `zuma_torch.c`, `zuma_camera.c`, `zuma_camera_fe.c`, `zuma_usbmux.c`, `zuma_usbmux_proto.c`, `zuma_ptp.c`, `ZumaUSBMux.cpp`, `tools/usbmux-log.py`, `tools/cam/hakios.akita_camera.c` | **None stated** by the Pixel 8a and Pixel 8 packages they come from. Martin Valba and 3kierz, their authors, allowed this repository to hold them, changed, and to give them out compiled (December 2026). They keep all other rights: for another use, ask them |
| `zuma_battery_models.h`, `zuma_aoc_script.h` | Data: from Google's GPL-2.0 device tree, and recorded from its Linux audio driver |
| `uefi/ShibaPkg` | BSD-2-Clause-Patent; `Drivers/ShibaUfsHcDxe/cal` and the driver that links it: GPL-2.0-only (Google, Samsung) |
| `mesa/hakios-mesa.patch` | MIT, as Mesa |

Not affiliated with Apple, Google or HakiOS. iOS, iPhone and Metal are Apple's trademarks; Pixel and Tensor are Google's.
