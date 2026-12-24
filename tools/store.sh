#!/bin/bash
# store.sh: the App Store's request signer (hakios/tools/sapd) built and put on the running phone, once per data partition. It
# fetches Apple's own parts from Apple. Optional: see README.md for how far the App Store gets. Needs Go 1.25, cmake, ninja; and
# tools/sileo.sh first (for its tar).
set -e
R=$(cd "$(dirname "$0")/.." && pwd); T=${THEOS:-$HOME/theos}; O=$R/ios26/sapd
[ -x "$O/sapd-ios" ] || PATH=$T/toolchain/linux/iphone/bin:$PATH SDK=$T/sdks/iPhoneOS16.5.sdk LD64=$T/toolchain/linux/iphone/bin/ld sh "$R/hakios/tools/sapd/build-ios.sh" "$O"
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT; H=$W/hakios/sapd-home/Library/Caches/ipatool/sap; mkdir -p "$H"
cp "$O/sapd-ios" "$W/hakios/sapd"; cp -r "$O/sap-cache/apple-assets-v2" "$H/"
"$R/tools/put.sh" "$W" /private/var
echo "store.sh: starts with the phone's next boot"
