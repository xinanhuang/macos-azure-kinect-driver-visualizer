# Third-party sources

None of these are included in this repository. `scripts/fetch_sources.sh`
downloads each one at a pinned commit into `src/`, and each keeps its own
licence.

| project | licence | used for |
|---|---|---|
| [zapplebee/mac-kinect](https://github.com/zapplebee/mac-kinect) | MIT | libusb capture, Metal/CPU depth pipeline. `tools/accelerated_extra.inc` is appended to its `src/depth/accelerated.c` and follows that file's code. |
| [LukeSchoen/OpenK4A](https://github.com/LukeSchoen/OpenK4A) | MIT; parts reproduce arithmetic from the Azure Kinect Sensor SDK (MIT) | open depth model and table-file format |
| [djpiper28/Azure-Kinect-Sensor-SDK](https://github.com/djpiper28/Azure-Kinect-Sensor-SDK), a fork of microsoft/Azure-Kinect-Sensor-SDK | MIT (Microsoft), plus its submodules' licences | USB depth MCU protocol, calibration parsing |
| [libusb](https://github.com/libusb/libusb) | LGPL-2.1-or-later | USB access, built from source as a static library. If you redistribute built binaries, follow the LGPL's terms for static linking. |
| [fcjr/dk-link](https://github.com/fcjr/dk-link) | MIT | documentation of the ToF calibration-block layout only. No code is used. |

The Microsoft depth engine (`libdepthengine`) is not used, needed or included.

The viewer (`viewer/`, `python/kinect_viewer.py`) uses no third-party code: the
page is plain WebGL2 and loads nothing from the internet. `tools/kinect_colord.m`
uses only Apple's system frameworks (AVFoundation, Core Media, Core Video).
