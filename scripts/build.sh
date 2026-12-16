#!/bin/sh
# Configure and build mac-kinect from the sources in src/ (scripts/fetch_sources.sh), then kinect_colord; no downloads.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export PATH="$ROOT/venv/bin:$PATH"
export PKG_CONFIG_PATH="$ROOT/deps/libusb/lib/pkgconfig"
[ -f "$ROOT/deps/libusb/lib/libusb-1.0.a" ] || sh "$ROOT/scripts/build_libusb.sh"
cmake -S "$ROOT/src/mac-kinect" -B "$ROOT/build/mac-kinect" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES=arm64 \
  -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
  -DFETCHCONTENT_SOURCE_DIR_K4A_SOURCE="$ROOT/src/k4a-sdk" \
  -DFETCHCONTENT_SOURCE_DIR_OPENK4A_CPU="$ROOT/src/OpenK4A" \
  -DPython3_EXECUTABLE="$ROOT/venv/bin/python"
nice -n 19 cmake --build "$ROOT/build/mac-kinect" --parallel "${JOBS:-4}" "$@"
sh "$ROOT/scripts/build_color.sh"
