# macOS Azure Kinect driver + visualizer

A driver and a live 3D visualizer for the Azure Kinect DK on Apple Silicon Macs.
It runs natively: no VM, no Linux box, and no Microsoft depth engine.
NFOV_UNBINNED depth plus IR (640×576, 30 fps) comes in over libusb and is
decoded on the CPU plus Metal with
[OpenK4A](https://github.com/LukeSchoen/OpenK4A)'s open depth model. The ToF
tables are built from **your own camera's calibration block**, not borrowed
from another unit. The colour camera can be added through macOS's own camera
stack. A local web page shows it all as a point cloud you can orbit and zoom,
next to the depth, IR and colour images.

![The viewer on a synthetic demo scene: RGB point cloud, depth, IR and colour panels](docs/viewer-demo.png)

*The demo scene (`scripts/view.sh --demo`), which is synthetic. With a camera, the same page shows live data.*

It builds on [zapplebee/mac-kinect](https://github.com/zapplebee/mac-kinect).
This repository adds:
- a streaming daemon with a local socket;
- a Python reader;
- per-unit tables and corrections;
- an optional colour-camera streamer, registered to depth with the factory calibration;
- a browser viewer, served on 127.0.0.1 only;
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
| Viewer | 30 fps in Safari 26 and in Chrome (Metal), with or without colour. Frames are about 25 ms old when drawn, measured from USB receipt; about 23 ms of that is spent before the viewer server has the frame (decode and the reader's corrections). The browser gets exactly the reader's corrected depth |
| Colour | 1280×720 at 30 fps. Factory registration to depth checked against image edges. Not hardware-synchronised with depth: the viewer pairs frames by host time, and the colour frame is typically one or two frames (35–70 ms) older |

Depth is NFOV_UNBINNED only. There is no IMU and no other depth mode, and
colour is 720p only. It has been tested on one Mac and one camera.

## Build

You need an Apple Silicon Mac with Xcode command line tools (`clang`, `git`)
and `python3`:

```sh
git clone https://github.com/xinanhuang/macos-azure-kinect-driver-visualizer.git
cd macos-azure-kinect-driver-visualizer
scripts/setup.sh
```

`setup.sh` does the following:
- creates `venv/` with cmake, ninja, pkgconf and numpy;
- fetches the upstream sources into `src/` at pinned commits (`scripts/fetch_sources.sh`);
- builds a static arm64 libusb 1.0.30;
- applies the local additions to mac-kinect (`scripts/apply_local_patch.sh`);
- builds everything, including `kinect_colord` (`scripts/build_color.sh`), and runs mac-kinect's tests.

After that, rebuilding (`scripts/build.sh`) needs no network.

| source | pinned at |
|---|---|
| zapplebee/mac-kinect | d1cbb10bacd8ce28194368a0fafdfc3f37adaff0 |
| LukeSchoen/OpenK4A | f192ef34b3df2845d944c7065ce6d1ec4b7bdb7a |
| djpiper28/Azure-Kinect-Sensor-SDK (the SDK port mac-kinect uses) | 59047d3ca78fddde8b3844a50aa3fbb22d7e1f6f |
| libusb | v1.0.30 |

## Viewer

```sh
scripts/view.sh              # depth + IR; starts the depth stream if needed and opens the browser
scripts/view.sh --rgb        # also the colour camera (run it from Terminal; see below)
scripts/view.sh --demo       # synthetic scene, no camera needed
scripts/view.sh status
scripts/view.sh stop         # stops the viewer and the colour stream, and the depth stream if view.sh started it
```

`scripts/kinectctl.sh view …` does the same as `scripts/view.sh …`. The page is
`http://127.0.0.1:8770/`; pick another port with `--port N` or
`KINECT_VIEW_PORT`. `--no-browser` starts everything without opening the page.
Settings can go in the URL, for example
`http://127.0.0.1:8770/?color=rgb&layout=only3d&size=3&near=300&far=2500`
(`color` is `depth`, `ir`, `rgb` or `white`; `near` and `far` are in mm).

On the page:
- **3D view**: drag to orbit, right-drag or shift-drag to pan, and use the wheel or a pinch to zoom.
  - **Reset view** (or R, or 1) looks along the camera's axis. **Top** (2) and **Side** (3) look from above and from the right.
  - The red, green and blue lines are the camera's x, y and z axes, 0.2 m long. The grey pyramid is the depth camera's field of view.
- **2D panels**: the depth image (with the same colour scale), the IR image and the colour image.
  - Hover over the depth or IR panel to read a pixel's depth, XYZ in millimetres and IR value.
  - **Layout** switches between 3D with panels, 3D only and panels only. The checkboxes show or hide each panel.
- **Colour by**: depth, IR, RGB (from the colour camera) or white.
  - In RGB mode, points the colour camera can't see are dark grey. Points hidden from it behind something nearer are dark violet, so they don't take the colour of whatever hides them.
- **Point size**, **Near** and **Far** (points outside are not drawn; the depth panel dims them), and **IR gain**.
- **Pause** (or Space) freezes the frame. You can still orbit and zoom.
- The readout at the bottom shows:
  - the stream and draw rates;
  - the frame age, from USB receipt to the browser and to the viewer server;
  - frames skipped and valid points;
  - the colour-to-depth time offset;
  - the sensor and laser temperatures.

How it works:
- `python/kinect_viewer.py` reads frames from `run/kinect.sock` (and `run/kinect_color.sock`) and sends them to the page as raw binary.
  - Depth and IR go as uint16, and colour as NV12.
  - The per-pixel rays (`calib/rays.bin`) and the calibration are sent once.
- The page unprojects and colours the points on the GPU, with plain WebGL2. No library is used and nothing is fetched from the internet.
- The server listens on 127.0.0.1 only and answers only requests addressed to `127.0.0.1` or `localhost`.
- It reads from the camera sockets only while a page is open, and disconnects 3 s after the last page closes.

## Start, stop, read

```sh
scripts/kinectctl.sh start      # background daemon; the first start also runs `calibrate`
scripts/kinectctl.sh status     # pid + live stats (fps, decode ms, CPU %, temperatures)
scripts/kinectctl.sh stop       # stops streaming (and the viewer and colour stream) and releases the camera
scripts/kinectctl.sh calibrate  # re-read the device calibration, rebuild calib/tables_unit.bin
```

From Python (numpy only; use `venv/bin/python` or add `python/` to the path):

```python
import sys; sys.path.insert(0, 'path/to/macos-azure-kinect-driver-visualizer/python')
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

Several programs can read at once, for example the viewer and your own code.

Rules of thumb:
- check `f.age_s`, which should be under 0.1 s while streaming;
- use the median over a masked region, never one pixel;
- treat 0 as unknown, not as far away;
- let the camera warm up (20–30 minutes) before anything that needs absolute accuracy.

## Colour camera

The colour camera (USB 045e:097d) is a standard UVC camera, so it goes through
macOS's AVFoundation, not libusb. `build/mac-kinect/bin/kinect_colord` streams
it at 1280×720, 30 fps, to `run/kinect_color.sock`. `scripts/view.sh --rgb`
starts it; `scripts/view.sh stop` or `scripts/kinectctl.sh stop` stops it.

- **Only the Kinect's camera.** The camera is chosen by its USB IDs (AVFoundation model ID
  `UVC Camera VendorID_1118 ProductID_2429`). If it isn't there, `kinect_colord` exits; it never
  falls back to another camera. `kinect_colord --list` prints the cameras it can see, without
  opening any.
- **Camera permission.** macOS asks for camera access per app. Start `--rgb` from Terminal (or
  another terminal app), allow Camera when asked, or enable it in System Settings › Privacy &
  Security › Camera.
  - Over SSH, macOS refuses access: `kinect_colord` exits with code 10.
  - `view.sh` then carries on with depth and IR only.
- **Registration.** The page maps each depth point into the colour image with the factory
  depth-to-colour extrinsics and the 720p intrinsics (Brown–Conrady rational model) from
  `calib/intrinsics.json`. That is the same model as the Azure Kinect SDK, and it handles occlusion
  with a depth test from the colour camera's view.
- **Timing.** Depth and colour are separate devices here, with no hardware sync. Each colour frame
  carries its capture time on the host clock, and the viewer pairs each depth frame with the
  nearest colour frame it has. Expect colour to lag by about one to two frames when things move.

From Python:

```python
from kinect_color import KinectColor    # continuing the example above (cam, f)
col = KinectColor()
c = col.latest()
rgb = c.rgb()                         # uint8 [720, 1280, 3]
uv, ok = col.project(cam.points(f.depth_mm))   # colour pixel (u, v) for every depth pixel, and a mask
```

`col.project()` doesn't test for occlusion. Command-line check:
`venv/bin/python python/kinect_color.py --n 60`.

## What the daemon does

`build/mac-kinect/bin/kinect_depthd` opens only the Kinect depth MCU (USB
045e:097c), never the colour camera or any other camera. It writes into `run/`:

| file | content |
|---|---|
| `kinect.sock` | the frame endpoint: a Unix-domain socket, mode 0700, owner only, up to 8 clients at once. **No TCP/UDP port is opened** (checked with `lsof -i`). macOS limits socket paths to 103 bytes; if the folder's path is longer, the socket is created in your private temporary folder (`getconf DARWIN_USER_TEMP_DIR`) and `kinect.sock` is a symlink to it. The readers handle both. |
| `status.json` | rewritten every second: fps, decode time, CPU %, sensor/laser temperature, USB frames dropped |
| `camera-calibration.json`, `intrinsics.json`, `rays.bin` | the device's factory calibration, parsed intrinsics (depth, colour 720p, depth-to-colour), per-pixel rays (x/z, y/z as float32) |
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

`kinect_colord OUTDIR [--fps 30|15|5]` writes `kinect_color.sock` (the same
request, `'F'` + uint64 min_sequence; the reply is a 48-byte header: uint64 magic
`0x31304c4f43344b4b`, seq, host monotonic ns, host unix ns of capture; uint32
width, height, format `'NV12'`, flags; then Y[720][1280] and interleaved
CbCr[360][1280], video range, BT.709) and `color_status.json`. The viewer
scripts keep its log in `run/kinect_colord.log`.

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
  decoder output unchanged. The viewer shows the corrected depth.

Checked against Microsoft's engine on one other camera only (see Status); not yet on a second unit.

## Layout

```
scripts/   setup.sh, fetch_sources.sh, build_libusb.sh, apply_local_patch.sh, build.sh, build_color.sh,
           kinectctl.sh, view.sh
tools/     additions to mac-kinect: kinect_depthd.c, decode_raw.c, export_tables.c, accelerated_extra.inc;
           kinect_colord.m (colour camera, AVFoundation)
python/    kinect_reader.py, kinect_color.py, kinect_viewer.py, demo_scene.py, k4a_tables.py, make_unit_tables.py
viewer/    index.html, viewer.js (the page; plain WebGL2)
docs/      viewer-demo.png (rendered from the synthetic demo scene)
```

Created by the scripts and git-ignored:

| folder | contents |
|---|---|
| `src/` | upstream sources |
| `venv/` | build tools |
| `deps/` | static libusb |
| `build/` | binaries, in `build/mac-kinect/bin` |
| `calib/` | your camera's calibration and tables |
| `run/` | sockets, status, logs, pid files |

`calib/` holds your camera's factory calibration, so don't commit it or share it
by accident. The viewer shows your room: it's served to this Mac only, and it
records nothing.

## Credits and licence

MIT, see [LICENSE](LICENSE). Upstream projects and their licences are listed in
[THIRD_PARTY.md](THIRD_PARTY.md). The calibration-block layout used by
`python/k4a_tables.py` comes from the documentation of
[fcjr/dk-link](https://github.com/fcjr/dk-link) (MIT). The code here is an
independent implementation, and no dk-link code was copied.

Not affiliated with or endorsed by Microsoft. "Azure Kinect" is used only to
name the hardware this works with.
