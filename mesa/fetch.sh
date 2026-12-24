#!/bin/bash
# fetch.sh: mesa/src = upstream Mesa at the commit below with hakios-mesa.patch: panfrost on Arm's own kernel interface
# (kbase, CSF), and what the Pixel 8's Mali-G715 needed. The kbase part began as the series of
# github.com/zenithblue-oss/panvk-kbase-android (abhay-byte). MIT, as Mesa.
set -e
H=$(cd "$(dirname "$0")" && pwd); cd "$H"
COMMIT=5a07217f034b3e50d8c7c7794f97a2df1742613b
URL=${MESA_URL:-https://gitlab.freedesktop.org/mesa/mesa.git}
[ ! -e src ] || { echo "fetch.sh: mesa/src is there already"; exit 0; }
git init -q src.new
git -C src.new fetch -q --depth 1 "$URL" $COMMIT
git -C src.new checkout -q FETCH_HEAD
git -C src.new apply --whitespace=nowarn "$H/hakios-mesa.patch"
mv src.new src
echo "fetch.sh: mesa/src ready ($(cat src/VERSION))"
