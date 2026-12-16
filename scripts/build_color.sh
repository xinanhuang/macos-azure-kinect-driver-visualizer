#!/bin/sh
# Build kinect_colord (the optional colour-camera streamer) with the system clang; no other dependencies.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/build/mac-kinect/bin"
mkdir -p "$OUT"
nice -n 19 clang -O2 -Wall -fobjc-arc -arch arm64 \
  -framework AVFoundation -framework CoreMedia -framework CoreVideo -framework Foundation \
  "$ROOT/tools/kinect_colord.m" -o "$OUT/kinect_colord"
echo "built: $OUT/kinect_colord"
