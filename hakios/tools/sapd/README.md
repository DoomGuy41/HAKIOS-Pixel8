# sapd: the App Store's signature, made on the phone

Some requests of Apple's media services carry an `X-Apple-ActionSignature` header: the App Store's
storefront token and its amp-api catalog pages (Today among them), Weather's forecasts, and the token
WeatherKit asks for to show the weather badge in Maps. AppleMediaServices (AMS) makes that header with
FairPlay SAP, which Apple calls Mescal. On this phone that path cannot work: Apple's own CoreFP fails
(`-42184`, `SAPInit` `-42605`) and `fairplayd` does not serve. Without the header Apple sends back
nothing useful, so the App Store stays empty and Weather shows no data.

`sapd` makes the signature instead. It is a small HTTP service around the SAP engine of
[ipatool](https://github.com/majd/ipatool) v2.7.0. The engine runs the x86-64 CoreFP from a macOS
update in the [Unicorn](https://www.unicorn-engine.org/) emulator, which translates it to arm64 while
it runs. It does SAP's setup handshake with Apple once, and from then on signs whatever it is given.
The signature comes from Apple's software, not from a Secure Enclave, so this phone can make one that
Apple accepts. Signing does not sign anybody in: the catalog is browsed without an Apple ID.

```
App Store, Weather, store daemons (AMS)
  |  libhakios-mescal.dylib (components/apple-id/src/inject_mescal.m) replaces AMS's Mescal signing
  v
POST http://127.0.0.1:8099/sign      body: the bytes AMS wants signed
  v
sapd, on the phone                    once: certificate from s.mzstatic.com, setup at fpinit.itunes.apple.com
  |
  v  the signature, which AMS puts into X-Apple-ActionSignature; the request then goes to Apple as usual
```

The library replaces `-[AMSMescalSession signData:bag:error:]`, `+[AMSMescal
signaturePromiseFromData:type:bag:]` and `-[AMSMescalFairPlay signData:error:]`. When sapd does not
answer, the request goes unsigned, or by the phone's own path, which fails as it did before. sapd listens on
the loopback address only and is not meant to be reached from another machine.

## Where it comes from

There is no ready-made sapd to download, and none should be published: what the build produces
contains Apple's code (CoreFP and three frameworks from a macOS update). You build it yourself from
four pinned sources:

| Piece | Where it comes from | Pinned by |
| --- | --- | --- |
| The service, `main.go` | This directory | The repository |
| The SAP engine | The Go module `github.com/majd/ipatool/v2@v2.7.0`: its `internal/sap` package and its Unicorn patch for iOS, `unicorn-ios.patch` | The version, through Go's checksum database |
| Unicorn 2.1.4 | The release archive on GitHub (`UNICORN_TARBALL` for a copy you already have) | Its SHA-256 in `build-ios.sh` |
| `CommerceKit`, `CommerceCore`, `CoreFP`, `CoreFP.icxs` | Apple's OS X 10.9 update package on `swcdn.apple.com`. ipatool reads only the byte ranges it needs, not the whole package | ipatool's own checks |

Go lets only the ipatool module itself import `internal/sap`, so the build copies the module into a
temporary directory and adds the service to it as `cmd/sapd`. Nothing from ipatool is kept in this
repository.

## What the build needs

On Linux:
- Go 1.25 or newer (ipatool's `go.mod`);
- `clang`, `clang++`, `llvm-ar`, `llvm-ranlib` and `llvm-install-name-tool` in `/usr/bin` (the script
  calls them by that path);
- CMake, Ninja, curl, patch and `ldid`;
- the iPhoneOS 16.5 SDK and cctools `ld64`, both from [theos](https://theos.dev) on Linux
  (`$THEOS/sdks/iPhoneOS16.5.sdk`, `$THEOS/toolchain/linux/iphone/bin/ld`). `darwin/userland/env.sh`
  uses the same two;
- network access the first time, for the Go module, Unicorn and Apple's package.

## Build

From the repository root:

```sh
export SDK="$THEOS/sdks/iPhoneOS16.5.sdk"
export LD64="$THEOS/toolchain/linux/iphone/bin/ld"
export SAPD_DIR="$HOME/hakios-build/sapd"     # a directory that does not exist yet
tools/sapd/build-ios.sh "$SAPD_DIR"
file "$SAPD_DIR/sapd-ios"                     # Mach-O 64-bit arm64 executable
```

`build-ios.sh` does the following:
1. downloads ipatool v2.7.0 through the Go module proxy, copies it to a temporary directory and adds
   `main.go` to it as `cmd/sapd`;
2. has ipatool load the four Apple files into
   `${XDG_CACHE_HOME:-$HOME/.cache}/ipatool/sap/apple-assets-v2`. Files already there are checked,
   missing or bad ones are fetched again;
3. downloads Unicorn 2.1.4, checks its SHA-256 and applies ipatool's iOS patch. Under the patch the
   emulator's code buffer is switched between writable and executable instead of using `MAP_JIT`. The
   script then builds Unicorn as a static arm64 library for the x86 target;
4. builds sapd for `ios/arm64` with cgo. Unicorn is linked in whole and its symbols are exported,
   because the engine finds `uc_*` at run time through `dlsym`;
5. signs sapd with `ldid` and `sapd-ent.plist`. `dynamic-codesigning` is for the emulator's generated
   code, `get-task-allow` and `no-container` let it run as a plain program;
6. moves the result into `SAPD_DIR` only if every step succeeded.

`JOBS=N` limits how many compiles run at once (by default, one per CPU). If Go's caches and the Apple
files are already there, a repeat build takes about 15 seconds. The first build spends most of its
time on downloads and on Go's first compile. The result is about 45 MB:

```
$SAPD_DIR/sapd-ios                       the signer, about 9 MB
$SAPD_DIR/sap-cache/apple-assets-v2/     CommerceKit  CommerceCore  CoreFP  CoreFP.icxs   (37 MB)
```

Keep it on your machine. The SDK, Apple's files and the build output do not belong in a repository.

## Into the phone's images

The program goes into the small image (`/hakios/bin/sapd`, `./build.sh signer small`) and a line of `rc.jobs` starts it at boot. Apple's four files
are in no image: with `NO_ASSETS=1` the build leaves them out, and sapd fetches them on the phone from Apple's own server the first time it has a
network, into `/private/var/hakios/sapd-home` (about 20 seconds on Wi-Fi). With `sapd-home/Library/Caches/ipatool/sap` beside the program it uses
that instead. Without a network it tries again, every 10 seconds at first and every 10 minutes in the end.

The signing library (`libhakios-mescal.dylib`) is in the programs `etc/inject.conf` names. The store library (`components/apple-id/src/inject_store.c`)
takes its switches from `/var/hakios-store.conf`, one per line, read once by each process:

| Switch | Why it is needed |
| --- | --- |
| `HAKIOS_MAKE_TYPES=1` | accountsd builds its default content: 55 account types, the iTunes Store among them. Without them AMS has no account and no client is allowed one. |
| `HAKIOS_NO_APPSSO=1` | CFNetwork's AppSSO check fails here (`-1000`), and jetpackassetd then never fetches the Today packs. The library tells every request in the processes it is loaded into to skip that check. |
| `HAKIOS_FIX_ICONS=1` | amp-api sometimes answers with a placeholder `iconArtwork` next to a real `artwork`. The library points the placeholder at the real picture. |

## Check it on the phone

Its messages go nowhere by default (`>> /dev/null` in `rc.jobs`). Run by hand it says:

```
sapd: listening on 127.0.0.1:8099        right after boot
sapd: signer ready                       once Wi-Fi is up and the setup handshake has finished
sign(47 bytes) -> signature 485 bytes    one line per signature asked for
```

Before Wi-Fi connects it logs `warning: signer setup failed (again in ...)`. This is normal. In the boot log, the
signing library adds lines like `hakios: mescal: … -> sapd … bytes`. The App Store then opens on Today
with its stories, and Weather shows the forecast.

## When it does not work

| What you see | What to check |
| --- | --- |
| `listening`, but no `signer ready`, and `sign(…) failed` lines | Whether the phone can reach `s.mzstatic.com` `fpinit.itunes.apple.com` and `swcdn.apple.com`, and whether the four files are in `/private/var/hakios/sapd-home/Library/Caches/ipatool/sap/apple-assets-v2/`. |
| `hakios: mescal: … sapd gave nothing, falling back` | sapd is not running or does not answer on `127.0.0.1:8099`. |
| Signatures are made, but the App Store stays on Loading or Today is empty | `STORE_PROCS` and the switches above, and the contents of `/var/hakios-store.conf` on the phone. |
| Apple answers 429 after many App Store restarts in a row | Apple's rate limit. Wait about 15 minutes. |
