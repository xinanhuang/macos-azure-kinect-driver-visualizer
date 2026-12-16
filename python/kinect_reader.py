#!/usr/bin/env python3
"""Read Azure Kinect depth frames from kinect_depthd (local Unix socket only).

    from kinect_reader import KinectDepth
    cam = KinectDepth()                 # <this repo>/run/kinect.sock
    f = cam.latest()                    # newest frame (waits up to 2 s for the first)
    f.depth_mm                          # uint16 [576, 640], millimetres, 0 = invalid
    f.ir                                # uint16 [576, 640] active IR amplitude
    f.unix_time, f.seq, f.sensor_ticks  # host receipt time (s), frame counter, 90 kHz device clock
    K = cam.intrinsics                  # dict: fx, fy, cx, cy, k1..k6, p1, p2 (Brown-Conrady rational)
    xyz = cam.points(f.depth_mm)        # float32 [576, 640, 3] in mm, camera frame (x right, y down, z fwd)
    f2 = cam.next_frame(f)              # block until a frame newer than f

Depth is Z (along the optical axis), the convention of the Microsoft SDK.
Corrections (on by default when calib/tables_unit.json exists; see README):
the laser-temperature phase drift (per frame), the illuminator-to-sensor
baseline, and the field-of-illumination mask, all from this unit's own
calibration block. Pass corrected=False for the decoder's raw output.

Command line:  kinect_reader.py [--save out.npz] [--n N]   prints a summary.
Python 3.9+, numpy only.
"""
import json
import os
import socket
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
W, H = 640, 576
HDR = 72
REC = HDR + 2 * W * H * 2
MAGIC = 0x3152495044344b4b
_HDR = struct.Struct('<6Q2I3fI')


class Frame:
    __slots__ = ('seq', 'mono_ns', 'unix_ns', 'sensor_ticks', 'decode_ns', 'sensor_temp_c', 'laser_temp_c',
                 'metal', 'depth_mm', 'ir')

    @property
    def unix_time(self):
        return self.unix_ns / 1e9

    @property
    def age_s(self):
        return time.time() - self.unix_ns / 1e9

    def __repr__(self):
        v = int((self.depth_mm > 0).sum())
        return 'Frame(seq=%d, age=%.3fs, valid=%d/%d, sensor=%.1fC, laser=%.1fC)' % (
            self.seq, self.age_s, v, W * H, self.sensor_temp_c, self.laser_temp_c)


class KinectDepth:
    def __init__(self, sock_path=None, calib_dir=None, corrected=True, timeout=5.0):
        self.sock_path = sock_path or os.path.join(ROOT, 'run', 'kinect.sock')
        self.calib_dir = calib_dir or os.path.join(ROOT, 'calib')
        self.timeout = timeout
        self._sock = None
        rays_path = os.path.join(self.calib_dir, 'rays.bin')
        r = np.fromfile(rays_path, '<f4').reshape(H, W, 2)
        self.rays_x, self.rays_y = r[..., 0].astype(np.float64), r[..., 1].astype(np.float64)
        self.intrinsics = json.load(open(os.path.join(self.calib_dir, 'intrinsics.json')))['depth']
        self._corr = None
        notes = os.path.join(self.calib_dir, 'tables_unit.json')
        if corrected and os.path.exists(notes):
            import k4a_tables as kt
            n = json.load(open(notes))
            blob = open(os.path.join(self.calib_dir, 'tof-calibration.bin'), 'rb').read()
            t = kt.read_tables(os.path.join(self.calib_dir, 'tables_unit.bin'))
            fold = n['laser_fold']['laser_c']
            self._corr = dict(kt=kt, blob=blob, rz=t['radial_to_z'], alpha=np.array(t['hdr']['alpha']),
                              t_fold=kt.laser_turns(blob, fold), L=np.array(n['illuminator_offset_mm'], float),
                              foi=kt.foi_mask(blob))
        self.corrected = self._corr is not None

    # -- transport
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
                raise ConnectionError('kinect_depthd closed the connection')
            got += k
        return bytes(buf)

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

    # -- frames
    def latest(self, min_seq=0):
        """Newest frame with seq >= min_seq (the daemon waits up to 2 s for it)."""
        deadline = time.monotonic() + self.timeout
        while True:
            data = self._request(min_seq)
            if data is not None:
                f = self._parse(data)
                if f.seq >= min_seq:
                    return f
            if time.monotonic() > deadline:
                raise TimeoutError('no depth frame from kinect_depthd (is it running? kinectctl.sh status)')

    def next_frame(self, after):
        """First frame newer than `after` (a Frame or a sequence number)."""
        seq = after.seq if isinstance(after, Frame) else int(after)
        return self.latest(seq + 1)

    def _parse(self, data):
        v = _HDR.unpack_from(data, 0)
        if v[0] != MAGIC or v[6] != W or v[7] != H:
            raise ValueError('bad frame header')
        f = Frame()
        f.seq, f.mono_ns, f.unix_ns, f.sensor_ticks, f.decode_ns = v[1:6]
        f.sensor_temp_c, f.laser_temp_c = v[8], v[9]
        f.metal = bool(v[11] & 1)
        f.depth_mm = np.frombuffer(data, '<u2', W * H, HDR).reshape(H, W).copy()
        f.ir = np.frombuffer(data, '<u2', W * H, HDR + W * H * 2).reshape(H, W).copy()
        if self._corr is not None:
            c = self._corr
            dt = c['kt'].laser_turns(c['blob'], f.laser_temp_c) - c['t_fold']
            dr = -float(c['alpha'] @ dt)
            z = c['kt'].post_correct(f.depth_mm, c['rz'], self.rays_x, self.rays_y, L=c['L'], dr_mm=dr)
            z[~c['foi']] = 0
            f.depth_mm = np.clip(np.rint(z), 0, 65535).astype(np.uint16)
        return f

    # -- geometry
    def points(self, depth_mm):
        """Camera-frame points in mm, [576, 640, 3] float32; NaN where depth is 0 or no ray."""
        z = depth_mm.astype(np.float32)
        z[z == 0] = np.nan
        return np.stack([z * self.rays_x.astype(np.float32), z * self.rays_y.astype(np.float32), z], -1)


def main():
    import argparse
    ap = argparse.ArgumentParser(description='Print or save Kinect depth frames from kinect_depthd')
    ap.add_argument('--n', type=int, default=1, help='frames to read')
    ap.add_argument('--save', help='write the last frame (depth, ir, intrinsics) to this .npz')
    ap.add_argument('--raw', action='store_true', help='skip the per-unit corrections')
    a = ap.parse_args()
    cam = KinectDepth(corrected=not a.raw)
    f = cam.latest()
    print('corrected:', cam.corrected, f)
    t0 = time.monotonic(); first = f.seq
    for _ in range(a.n - 1):
        f = cam.next_frame(f)
    if a.n > 1:
        dt = time.monotonic() - t0
        print('%d frames in %.2f s (%.1f fps), seq %d..%d' % (a.n, dt, (a.n - 1) / dt, first, f.seq))
    d = f.depth_mm
    v = d[d > 0]
    print('valid %.1f%%, depth p5/p50/p95 = %s mm' % (100.0 * v.size / d.size, np.percentile(v, [5, 50, 95]).round(0)))
    if a.save:
        np.savez_compressed(a.save, depth_mm=d, ir=f.ir, seq=f.seq, unix_time=f.unix_time,
                            rays_x=cam.rays_x.astype(np.float32), rays_y=cam.rays_y.astype(np.float32),
                            intrinsics=json.dumps(cam.intrinsics))
        print('saved', a.save)
    cam.close()


if __name__ == '__main__':
    main()
