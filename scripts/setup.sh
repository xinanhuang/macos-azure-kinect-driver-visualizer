#!/bin/sh
# One-time setup: build tools in a private venv, upstream sources, local patch, build, tests.
# Needs: Apple Silicon Mac, Xcode command line tools (clang, git), python3. No Homebrew, no sudo.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
if [ ! -x "$ROOT/venv/bin/cmake" ]; then
  python3 -m venv "$ROOT/venv"
  "$ROOT/venv/bin/pip" install -q --upgrade pip
  "$ROOT/venv/bin/pip" install -q "cmake>=3.24" ninja pkgconf numpy
fi
sh "$ROOT/scripts/fetch_sources.sh"
sh "$ROOT/scripts/apply_local_patch.sh"
sh "$ROOT/scripts/build.sh"
"$ROOT/venv/bin/ctest" --test-dir "$ROOT/build/mac-kinect" --output-on-failure
echo "built: $ROOT/build/mac-kinect/bin/kinect_depthd. Next: scripts/kinectctl.sh start"
