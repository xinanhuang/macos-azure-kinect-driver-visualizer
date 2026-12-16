# kinect-macos

Azure Kinect DK depth on an Apple Silicon Mac, natively: no VM, no Linux box,
and no Microsoft depth engine. NFOV_UNBINNED depth plus IR (640×576, 30 fps)
comes in over libusb and is decoded on the CPU plus Metal with
[OpenK4A](https://github.com/LukeSchoen/OpenK4A)'s open depth model. The ToF
tables are built from **your own camera's calibration block**, not borrowed
from another unit.

It builds on [zapplebee/mac-kinect](https://github.com/zapplebee/mac-kinect).
This repository adds:
- a streaming daemon with a local socket;
- a Python reader;
- per-unit tables and corrections;
- a self-contained build: no Homebrew, no sudo.

Microsoft's Azure Kinect SDK has no macOS build, and its depth engine is closed
and Linux/Windows only.

## Status

Measured on one camera, an M2 Max with macOS 15.7:

| | |
|---|---|
| Streaming | 10 minutes: 29.99 fps average, 18,373 frames; 2 USB frames dropped, both in the first seconds |
| Decode | about 15.9 ms per frame with Metal, using about 48% of one core. CPU only: 67–70 ms, about 14.5 fps. Metal and CPU output identical |
| Noise | 1.1–1.3 mm frame-to-frame per pixel; 82% of pixels valid |
| Reader | 30.2 fps through the Python reader, frames 30–40 ms old |
| Accuracy | A published raw frame with Microsoft's engine output (dk-link's camera) was decoded and compared. OpenK4A's builtin tables, which come from another unit: 6.6 mm RMS off the engine. Per-unit tables and corrections: 0.65 mm spread around a 1.6 mm offset. **Not yet compared with the engine on a second camera.** |

Only NFOV_UNBINNED depth is supported. There is no colour camera, no IMU, and
no other depth mode. It has been tested on one Mac and one camera.

## Build

You need an Apple Silicon Mac with Xcode command line tools (`clang`, `git`)
and `python3`:

```sh
git clone https://github.com/xinanhuang/kinect-macos.git
cd kinect-macos
scripts/setup.sh
```

`setup.sh` does the following:
- creates `venv/` with cmake, ninja, pkgconf and numpy;
- fetches the upstream sources into `src/` at pinned commits (`scripts/fetch_sources.sh`);
- builds a static arm64 libusb 1.0.30;
- applies the local additions to mac-kinect (`scripts/apply_local_patch.sh`);
- builds everything and runs mac-kinect's tests.

After that, rebuilding (`scripts/build.sh`) needs no network.

| source | pinned at |
|---|---|
| zapplebee/mac-kinect | d1cbb10bacd8ce28194368a0fafdfc3f37adaff0 |
| LukeSchoen/OpenK4A | f192ef34b3df2845d944c7065ce6d1ec4b7bdb7a |
| djpiper28/Azure-Kinect-Sensor-SDK (the SDK port mac-kinect uses) | 59047d3ca78fddde8b3844a50aa3fbb22d7e1f6f |
| libusb | v1.0.30 |

## Start, stop, read

```sh
scripts/kinectctl.sh start      # background daemon; the first start also runs `calibrate`
scripts/kinectctl.sh status     # pid + live stats (fps, decode ms, CPU %, temperatures)
scripts/kinectctl.sh stop       # stops streaming and releases the camera
scripts/kinectctl.sh calibrate  # re-read the device calibration, rebuild calib/tables_unit.bin
```

From Python (numpy only; use `venv/bin/python` or add `python/` to the path):

```python
import sys; sys.path.insert(0, 'path/to/kinect-macos/python')
from kinect_reader import KinectDepth
cam = KinectDepth()
f = cam.latest()          # newest frame
f.depth_mm                # uint16 [576, 640], millimetres (Z along the optical axis), 0 = invalid
f.ir                      # uint16 [576, 640], active IR amplitude
f.seq, f.unix_time, f.age_s, f.sensor_ticks   # counter, host receipt time, age, device clock (90 kHz)
cam.intrinsics            # fx, fy, cx, cy, k1..k6, p1, p2 (the device's factory calibration)
xyz = cam.points(f.depth_mm)   # [576, 640, 3] mm, camera frame: x right, y down, z forward
f2 = cam.next_frame(f)    # blocks until a newer frame
```

Command-line check: `venv/bin/python python/kinect_reader.py --n 60 --save frame.npz`.

Rules of thumb:
- check `f.age_s`, which should be under 0.1 s while streaming;
- use the median over a masked region, never one pixel;
- treat 0 as unknown, not as far away;
- let the camera warm up (20–30 minutes) before anything that needs absolute accuracy.

## What the daemon does

`build/mac-kinect/bin/kinect_depthd` opens only the Kinect depth MCU (USB
045e:097c), never the colour camera or any other camera. It writes into `run/`:

| file | content |
|---|---|
| `kinect.sock` | the frame endpoint: a Unix-domain socket, mode 0700, owner only. **No TCP/UDP port is opened** (checked with `lsof -i`). |
| `status.json` | rewritten every second: fps, decode time, CPU %, sensor/laser temperature, USB frames dropped |
| `camera-calibration.json`, `intrinsics.json`, `rays.bin` | the device's factory calibration, parsed intrinsics, per-pixel rays (x/z, y/z as float32) |
| `tof-calibration.bin` | the depth sensor's ToF calibration block (506,240 bytes) |
| `kinect_depthd.log` | stderr |

Socket protocol (for non-Python clients): send `'F'` + uint64 min_sequence;
the reply is a 72-byte header (uint64 magic `0x3152495044344b4b`, seq,
host monotonic ns, host unix ns, sensor ticks, decode ns; uint32 width, height;
float32 sensor °C, laser °C ×2; uint32 flags) then uint16 depth[576][640] then
uint16 IR[576][640], little-endian. `'C'` returns uint32 length + intrinsics JSON.

Options: `kinect_depthd OUTDIR [--fps 30|15|5] [--cpu] [--frames N] [--record N FILE] [--save-raw N] [--no-socket]`.
`--cpu` disables Metal (CPU decode is about 68 ms/frame, so about 14.5 fps).
`--record` appends depth+IR records (same layout as the socket reply);
`--save-raw` keeps raw 5.3 MB sensor frames in `OUTDIR/raw/` for offline decoding
(`bin/decode_raw`, `bin/decode_depth`).

## Calibration: what is applied

* **This unit's ToF tables** (`calib/tables_unit.bin`, OpenK4A table format,
  loaded through `OPENK4A_DEPTH_TABLES`): per-pixel P0 phase offsets and the
  spatial temperature model from the block, radial-to-Z from the device
  intrinsics, the laser-temperature phase folded in at 31 °C. Built by
  `python/make_unit_tables.py` (block layout per dk-link's
  `docs/calibration-block.md`). `KINECT_TABLES=builtin scripts/kinectctl.sh start`
  runs with OpenK4A's builtin tables instead (from another camera; on this unit
  they read about 17 mm long).
* **In the reader** (`corrected=True`, the default): the laser-temperature drift
  relative to 31 °C, the illuminator-to-sensor baseline (−14, 0, 1 mm, from the
  block) and the field-of-illumination mask. `KinectDepth(corrected=False)` gives the
  decoder output unchanged.

Checked against Microsoft's engine on one other camera only (see Status); not yet on a second unit.

## Layout

```
scripts/   setup.sh, fetch_sources.sh, build_libusb.sh, apply_local_patch.sh, build.sh, kinectctl.sh
tools/     additions to mac-kinect: kinect_depthd.c, decode_raw.c, export_tables.c, accelerated_extra.inc
python/    kinect_reader.py, k4a_tables.py, make_unit_tables.py
```

Created by the scripts and git-ignored:

| folder | contents |
|---|---|
| `src/` | upstream sources |
| `venv/` | build tools |
| `deps/` | static libusb |
| `build/` | binaries, in `build/mac-kinect/bin` |
| `calib/` | your camera's calibration and tables |
| `run/` | socket, status, log |

`calib/` holds your camera's factory calibration, so don't commit it or share it
by accident.

## Credits and licence

MIT, see [LICENSE](LICENSE). Upstream projects and their licences are listed in
[THIRD_PARTY.md](THIRD_PARTY.md). The calibration-block layout used by
`python/k4a_tables.py` comes from the documentation of
[fcjr/dk-link](https://github.com/fcjr/dk-link) (MIT). The code here is an
independent implementation, and no dk-link code was copied.

Not affiliated with or endorsed by Microsoft. "Azure Kinect" is used only to
name the hardware this works with.
