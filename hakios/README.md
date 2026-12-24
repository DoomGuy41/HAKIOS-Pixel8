# HakiOS, cut down for the Pixel 8

This is [HakiOS](https://github.com/oosexgang/hakios-xnu-kernel) from commit `f9ef8c6d` (and its Metal archive fix of `e10c46ac`), with:

- **added:** the Pixel 8 (`arch/arm64/boot/dts/shiba`), its drivers (`drivers/board/zuma_*`, `drivers/iokit/Board*.cpp`, `ZumaUSBMux.cpp`), the native Metal
  driver for the Mali-G715 (`components/metal/native`), hardware video (`components/video`), cameras (`components/camera`), GPS
  (`components/location/broadcom`), NFC (`components/nfc`), tweaks (`components/tweaks`), and what iOS 26.6.2 for the iPhone 15 Pro needs;
- **changed:** the kernel overlay and patches (`kernel/`), the loader, the user libraries;
- **left out:** other phones, QEMU, tests, the documentation. Comments that name `Documentation/`, `workbench/`, `scripts/` or `bench` mean HakiOS' own repository.

Build it from the top of this repository: [docs/BUILDING.md](../docs/BUILDING.md). Licences: [NOTICE.md](NOTICE.md) and [LICENSES/](LICENSES), and
[the list in the main README](../README.md#licence).
