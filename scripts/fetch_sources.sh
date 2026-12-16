#!/bin/sh
# Fetch the upstream sources into src/ at the exact commits this package was built and tested with.
# After this, scripts/build.sh builds without touching the network.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/src"
mkdir -p "$SRC"

clone_at() {  # dir url commit
  if [ -d "$SRC/$1/.git" ]; then echo "$1: already present"; return; fi
  git init -q "$SRC/$1"
  git -C "$SRC/$1" remote add origin "$2"
  git -C "$SRC/$1" fetch -q --depth 1 origin "$3"
  git -C "$SRC/$1" -c advice.detachedHead=false checkout -q FETCH_HEAD
  echo "$1: $3"
}

clone_at mac-kinect https://github.com/zapplebee/mac-kinect.git d1cbb10bacd8ce28194368a0fafdfc3f37adaff0
clone_at OpenK4A    https://github.com/LukeSchoen/OpenK4A.git   f192ef34b3df2845d944c7065ce6d1ec4b7bdb7a
clone_at k4a-sdk    https://github.com/djpiper28/Azure-Kinect-Sensor-SDK.git 59047d3ca78fddde8b3844a50aa3fbb22d7e1f6f
# only the submodules mac-kinect's build uses (and theirs), at the commits the SDK pins
git -C "$SRC/k4a-sdk" submodule update -q --init --recursive --depth 1 \
  extern/azure_c_shared/src extern/cjson/src extern/libjpeg-turbo/src extern/libuvc/src extern/spdlog/src
if [ ! -d "$SRC/libusb/.git" ]; then
  git -c advice.detachedHead=false clone -q --depth 1 --branch v1.0.30 https://github.com/libusb/libusb.git "$SRC/libusb"
  echo "libusb: v1.0.30"
fi
echo "sources ready in $SRC"
