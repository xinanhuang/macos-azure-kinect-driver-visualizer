#!/bin/sh
# Add this package's tools to the mac-kinect tree (idempotent).
# Upstream files touched: src/depth/accelerated.c, accelerated.h, CMakeLists.txt (appends only).
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
D="$ROOT/src/mac-kinect/src/depth"
grep -q "armlab local additions" "$D/accelerated.c" || cat "$ROOT/tools/accelerated_extra.inc" >> "$D/accelerated.c"
grep -q "accelerated_depth_decode_ir" "$D/accelerated.h" || sed -i '' 's|^#endif$|bool accelerated_depth_decode_ir(accelerated_depth *decoder, openk4a_depth_model_t *model, const uint8_t *raw, size_t size, uint16_t *depth, uint16_t *ir, openk4a_depth_times_t *times);\
bool accelerated_depth_export_tables(const openk4a_depth_model_t *model, const char *path, const uint16_t *radial_to_z_override, int flags_override);\
#endif|' "$D/accelerated.h"
grep -q "armlab local additions" "$D/CMakeLists.txt" || cat "$ROOT/tools/CMakeLists.addon.txt" >> "$D/CMakeLists.txt"
for f in kinect_depthd.c export_tables.c decode_raw.c; do cp "$ROOT/tools/$f" "$D/$f"; done
echo "local patch applied"
