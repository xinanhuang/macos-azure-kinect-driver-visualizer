#!/bin/sh
# Build libusb 1.0.30 (arm64, static) into deps/libusb.
# Static and arm64-only, so a Homebrew or x86_64 libusb elsewhere on the system is never picked up.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/src/libusb"
OUT="$ROOT/deps/libusb"
OBJ="$ROOT/build/libusb-obj"
rm -rf "$OBJ"; mkdir -p "$OBJ" "$OUT/lib" "$OUT/include/libusb-1.0" "$OUT/lib/pkgconfig"
for f in core descriptor hotplug io strerror sync os/darwin_usb os/events_posix os/threads_posix; do
  o="$OBJ/$(echo "$f" | tr / _).o"
  nice -n 19 clang -O2 -arch arm64 -mmacosx-version-min=11.0 -fvisibility=hidden -std=gnu11 \
    -I"$SRC/Xcode" -I"$SRC/libusb" -I"$SRC/libusb/os" -c "$SRC/libusb/$f.c" -o "$o"
done
rm -f "$OUT/lib/libusb-1.0.a"
ar rcs "$OUT/lib/libusb-1.0.a" "$OBJ"/*.o
cp "$SRC/libusb/libusb.h" "$OUT/include/libusb-1.0/"
cat > "$OUT/lib/pkgconfig/libusb-1.0.pc" <<PC
prefix=$OUT
libdir=\${prefix}/lib
includedir=\${prefix}/include

Name: libusb-1.0
Description: C API for USB device access (local static arm64 build)
Version: 1.0.30
Libs: -L\${libdir} -lusb-1.0 -lobjc -Wl,-framework,IOKit -Wl,-framework,CoreFoundation -Wl,-framework,Security
Cflags: -I\${includedir}/libusb-1.0
PC
echo "libusb built: $OUT/lib/libusb-1.0.a"
