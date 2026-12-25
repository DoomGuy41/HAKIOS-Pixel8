# Compiled parts

What [the installer](https://github.com/DoomGuy41/Pixel8-ios-flasher) fetches: the kernel with its drivers, UEFI, and the small image's programs and
libraries, compiled from [`088e535`](https://github.com/DoomGuy41/HAKIOS-Pixel8/tree/088e535) of this repository on 2026-12-25. No file of Apple's or
Google's is in it. The sources, the authors and the licences are on the [main branch](https://github.com/DoomGuy41/HAKIOS-Pixel8).

`kit.json` names the current file and its SHA-256. The file is a zlib stream of: length of the name (u32), of the data (u64), name, data.
