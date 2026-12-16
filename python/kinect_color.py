#!/usr/bin/env python3
"""Read Azure Kinect colour frames from kinect_colord (local Unix socket only), and
map depth-camera points into the colour image with the factory calibration.

    from kinect_color import KinectColor
    col = KinectColor()                 # <this repo>/run/kinect_color.sock
    c = col.latest()                    # newest frame
    c.rgb()                             # uint8 [720, 1280, 3]
    c.y, c.uv                           # NV12 planes: uint8 [720, 1280] and [360, 640, 2]
    c.seq, c.unix_time, c.age_s         # counter, host capture time (s), age

    uv, ok = col.project(xyz_mm)        # depth-camera points [..., 3] mm -> colour pixels [..., 2]

The colour camera is not hardware-synchronised with depth here: pair frames
by `unix_time` (kinect_depthd: USB receipt; kinect_colord: capture time).
Python 3.9+, numpy only.
"""
import json
import os
import socket
import struct
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CW, CH = 1280, 720
HDR = 48
REC = HDR + CW * CH * 3 // 2
MAGIC = 0x31304c4f43344b4b
_HDR = struct.Struct('<4Q4I')


class ColorFrame:
    __slots__ = ('seq', 'mono_ns', 'unix_ns', 'y', 'uv')

    @property
    def unix_time(self):
        return self.unix_ns / 1e9

    @property
    def age_s(self):
        return time.time() - self.unix_ns / 1e9

    def rgb(self):
        """uint8 [720, 1280, 3] RGB (video-range BT.709, as AVFoundation delivers 720p)."""
        y = (self.y.astype(np.float32) - 16.0) * (255.0 / 219.0)
        uv = (self.uv.astype(np.float32) - 128.0) * (255.0 / 224.0)
        u = np.repeat(np.repeat(uv[..., 0], 2, 0), 2, 1)
        v = np.repeat(np.repeat(uv[..., 1], 2, 0), 2, 1)
        out = np.stack([y + 1.5748 * v, y - 0.1873 * u - 0.4681 * v, y + 1.8556 * u], -1)
        return np.clip(out + 0.5, 0, 255).astype(np.uint8)

    def __repr__(self):
        return 'ColorFrame(seq=%d, age=%.3fs)' % (self.seq, self.age_s)


def load_color_calibration(calib_dir=None):
    """(depth_to_color R [3,3], t [3] mm, colour 720p intrinsics dict) from intrinsics.json."""
    calib_dir = calib_dir or os.path.join(ROOT, 'calib')
    j = json.load(open(os.path.join(calib_dir, 'intrinsics.json')))
    e = j['depth_to_color']
    return np.array(e['rotation'], float).reshape(3, 3), np.array(e['translation_mm'], float), j['color_720p']


def project_to_color(xyz_mm, R, t, K):
    """Depth-camera points [..., 3] (mm) -> colour pixel coordinates [..., 2] (0 = centre of the first pixel)
    and a validity mask. Brown-Conrady rational model, as in the Azure Kinect SDK."""
    p = np.asarray(xyz_mm, np.float64) @ R.T + t
    z = p[..., 2]
    ok = np.isfinite(z) & (z > 0)
    with np.errstate(invalid='ignore', divide='ignore'):
        x, y = p[..., 0] / z, p[..., 1] / z
    r2 = x * x + y * y
    a = 1 + r2 * (K['k1'] + r2 * (K['k2'] + r2 * K['k3']))
    b = 1 + r2 * (K['k4'] + r2 * (K['k5'] + r2 * K['k6']))
    with np.errstate(invalid='ignore', divide='ignore'):
        d = np.where(b != 0, a / b, 1.0)
    xd = x * d + 2 * K['p1'] * x * y + K['p2'] * (r2 + 2 * x * x)
    yd = y * d + 2 * K['p2'] * x * y + K['p1'] * (r2 + 2 * y * y)
    uv = np.stack([xd * K['fx'] + K['cx'], yd * K['fy'] + K['cy']], -1)
    ok &= (uv[..., 0] > -0.5) & (uv[..., 0] < CW - 0.5) & (uv[..., 1] > -0.5) & (uv[..., 1] < CH - 0.5)
    return uv, ok


class KinectColor:
    def __init__(self, sock_path=None, calib_dir=None, timeout=5.0):
        self.sock_path = sock_path or os.path.join(ROOT, 'run', 'kinect_color.sock')
        self.calib_dir = calib_dir or os.path.join(ROOT, 'calib')
        self.timeout = timeout
        self._sock = None
        self._cal = None

    def _connect(self):
        if self._sock is None:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.settimeout(self.timeout)
            path = self.sock_path
            if len(os.fsencode(path)) > 103:  # macOS socket path limit: the daemon left a symlink to a short path
                path = os.path.realpath(path)
            s.connect(path)
            self._sock = s
        return self._sock

    def close(self):
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def _recv(self, n):
        buf = bytearray(n)
        view = memoryview(buf)
        got = 0
        while got < n:
            k = self._sock.recv_into(view[got:], n - got)
            if k == 0:
                raise ConnectionError('kinect_colord closed the connection')
            got += k
        return buf

    def _request(self, min_seq):
        for attempt in (0, 1):
            try:
                s = self._connect()
                s.sendall(b'F' + struct.pack('<Q', min_seq))
                head = self._recv(8)
                if struct.unpack('<Q', head)[0] == 0:
                    return None
                return head + self._recv(REC - 8)
            except (OSError, ConnectionError):
                self.close()
                if attempt:
                    raise
        return None

    def latest(self, min_seq=0):
        """Newest frame with seq >= min_seq."""
        deadline = time.monotonic() + self.timeout
        while True:
            data = self._request(min_seq)
            if data is not None:
                f = self.parse(data)
                if f.seq >= min_seq:
                    return f
            if time.monotonic() > deadline:
                raise TimeoutError('no colour frame from kinect_colord (is it running? scripts/view.sh status)')

    def next_frame(self, after):
        seq = after.seq if isinstance(after, ColorFrame) else int(after)
        return self.latest(seq + 1)

    @staticmethod
    def parse(data):
        v = _HDR.unpack_from(data, 0)
        if v[0] != MAGIC or v[4] != CW or v[5] != CH:
            raise ValueError('bad colour frame header')
        f = ColorFrame()
        f.seq, f.mono_ns, f.unix_ns = v[1:4]
        f.y = np.frombuffer(data, np.uint8, CW * CH, HDR).reshape(CH, CW)
        f.uv = np.frombuffer(data, np.uint8, CW * CH // 2, HDR + CW * CH).reshape(CH // 2, CW // 2, 2)
        return f

    def project(self, xyz_mm):
        """Depth-camera points (mm) -> colour pixels [..., 2] and a mask, with this unit's factory calibration."""
        if self._cal is None:
            self._cal = load_color_calibration(self.calib_dir)
        return project_to_color(xyz_mm, *self._cal)


def main():
    import argparse
    ap = argparse.ArgumentParser(description='Print Kinect colour frame stats from kinect_colord')
    ap.add_argument('--n', type=int, default=30, help='frames to read')
    a = ap.parse_args()
    col = KinectColor()
    f = col.latest()
    t0, first = time.monotonic(), f.seq
    for _ in range(a.n - 1):
        f = col.next_frame(f)
    dt = time.monotonic() - t0
    print('%s; %d frames in %.2f s (%.1f fps), seq %d..%d' % (f, a.n, dt, (a.n - 1) / max(dt, 1e-9), first, f.seq))
    col.close()


if __name__ == '__main__':
    main()
