#!/usr/bin/env python3
"""Live 3D viewer for the Azure Kinect: a small local web server.

Reads depth + IR from kinect_depthd (run/kinect.sock) and, if it is running,
colour from kinect_colord (run/kinect_color.sock), and serves them to a WebGL
page (viewer/index.html) as raw binary frames. The browser unprojects the depth
with the device's own per-pixel rays and maps colour with the factory
depth-to-colour calibration, so the server does almost no work per frame.

    venv/bin/python python/kinect_viewer.py [--port 8770] [--demo]
    then open http://127.0.0.1:8770/   (scripts/view.sh does both)

Binds 127.0.0.1 only; no external port, no files fetched from the internet.
--demo serves a synthetic scene and needs no camera.
Python 3.9+, numpy only.
"""
import argparse
import json
import os
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
WEB = os.path.join(ROOT, 'viewer')
W, H = 640, 576
CW, CH = 1280, 720
IDLE_S = 3.0          # close the camera sockets when no page has asked for this long
COLOR_RING = 6        # recent colour frames kept for pairing with depth by time


class Packet:
    """One depth frame ready to send: metadata and raw little-endian bytes."""
    __slots__ = ('gen', 'meta', 'depth', 'ir')


class Hub:
    """Background readers for depth and colour; they run only while a page is asking."""

    def __init__(self, root, demo=False):
        self.root, self.demo = root, demo
        self.cond = threading.Condition()
        self.packet = None
        self.gen = 0                # counts published packets; pages long-poll on it (daemon seq can restart)
        self.colors = []            # [(unix_ns, seq, nv12 bytes)], newest last
        self.last_ask = 0.0
        self.depth_state = 'idle'
        self.color_state = 'idle'
        self.page_stats = {}
        self.info = None
        self.rays = None
        if demo:
            import demo_scene
            self.scene = demo_scene.Scene()
            self.info, self.rays = self.scene.info, self.scene.rays_bytes
        else:
            self._load_calibration()
        threading.Thread(target=self._depth_loop, daemon=True).start()
        threading.Thread(target=self._color_loop, daemon=True).start()

    # ---- calibration
    def _load_calibration(self):
        cal = os.path.join(self.root, 'calib')
        j = json.load(open(os.path.join(cal, 'intrinsics.json')))
        self.rays = open(os.path.join(cal, 'rays.bin'), 'rb').read()
        if len(self.rays) != W * H * 8:
            raise ValueError('calib/rays.bin has the wrong size')
        self.info = dict(width=W, height=H, demo=False, depth=j['depth'], color_720p=j.get('color_720p'),
                         depth_to_color=j.get('depth_to_color'))

    def touch(self):
        with self.cond:
            self.last_ask = time.monotonic()
            self.cond.notify_all()

    def _wait_active(self):
        with self.cond:
            if time.monotonic() - self.last_ask > IDLE_S:
                self.packet, self.colors = None, []   # stale by the time a page asks again
            while time.monotonic() - self.last_ask > IDLE_S:
                self.cond.wait(1.0)

    def _active(self):
        return time.monotonic() - self.last_ask <= IDLE_S

    # ---- depth
    def _publish(self, seq, unix_ns, depth, ir, extra):
        p = Packet()
        p.depth = depth.astype('<u2', copy=False).tobytes()
        p.ir = ir.astype('<u2', copy=False).tobytes()
        ds, irs = depth[::4, ::4], ir[::4, ::4]
        z = ds[ds > 0]
        p.meta = dict(seq=seq, unix_ms=unix_ns / 1e6, valid=int(np.count_nonzero(depth)),
                      z_median=float(np.median(z)) if z.size else 0.0,
                      ir_p99=float(np.percentile(irs[ds > 0], 99)) if z.size else 0.0, **extra)
        with self.cond:
            self.gen += 1
            p.gen = p.meta['gen'] = self.gen
            self.packet = p
            self.cond.notify_all()

    def _depth_loop(self):
        if self.demo:
            seq, t_next = 0, time.monotonic()
            while True:
                self._wait_active()
                t_next = max(t_next + 1 / 30, time.monotonic() - 0.1)
                time.sleep(max(0.0, t_next - time.monotonic()))
                seq += 1
                d, ir = self.scene.depth_frame()
                self._publish(seq, time.time_ns(), d, ir, dict(sensor_c=0.0, laser_c=0.0))
                self.depth_state = 'demo'
        from kinect_reader import KinectDepth
        sock = os.path.join(self.root, 'run', 'kinect.sock')
        while True:
            self._wait_active()
            if not os.path.exists(sock):
                self.depth_state = 'no depth stream: run scripts/kinectctl.sh start'
                time.sleep(0.5)
                continue
            cam = None
            try:
                cam = KinectDepth(sock_path=sock, calib_dir=os.path.join(self.root, 'calib'))
                f = cam.latest()
                while self._active():
                    self.depth_state = 'streaming' + ('' if cam.corrected else ' (uncorrected)')
                    self._publish(f.seq, f.unix_ns, f.depth_mm, f.ir,
                                  dict(sensor_c=round(f.sensor_temp_c, 2), laser_c=round(f.laser_temp_c, 2)))
                    f = cam.next_frame(f)
            except Exception as e:  # daemon stopped or restarted: report and retry
                self.depth_state = 'depth stream error: %s' % e
                time.sleep(0.5)
            finally:
                if cam is not None:
                    cam.close()

    # ---- colour
    def _push_color(self, unix_ns, seq, nv12):
        with self.cond:
            self.colors.append((unix_ns, seq, nv12))
            del self.colors[:-COLOR_RING]

    def _color_loop(self):
        if self.demo:
            seq = 0
            while True:
                self._wait_active()
                seq += 1
                self._push_color(time.time_ns(), seq, self.scene.color_nv12)
                self.color_state = 'demo'
                time.sleep(1 / 30)
        from kinect_color import KinectColor, HDR
        sock = os.path.join(self.root, 'run', 'kinect_color.sock')
        while True:
            self._wait_active()
            if not os.path.exists(sock):
                self.color_state = 'off'
                with self.cond:
                    self.colors = []
                time.sleep(0.5)
                continue
            col = None
            try:
                col = KinectColor(sock_path=sock)
                seq = 0
                while self._active():
                    data = col._request(seq + 1)
                    if data is None:
                        continue
                    f = KinectColor.parse(data)
                    seq = f.seq
                    self._push_color(f.unix_ns, f.seq, bytes(data[HDR:]))
                    self.color_state = 'streaming'
            except Exception as e:
                self.color_state = 'colour stream error: %s' % e
                with self.cond:
                    self.colors = []
                time.sleep(0.5)
            finally:
                if col is not None:
                    col.close()

    # ---- requests
    def frame(self, after, want_ir, want_color, timeout=2.0):
        """Body for /frame: u32 JSON length, JSON (padded to 8 bytes), depth u16, [IR u16], [NV12].
        `after` is the last `gen` the page has; a page older than this server starts again from 0."""
        self.touch()
        deadline = time.monotonic() + timeout
        with self.cond:
            if after > self.gen:
                after = 0
            while self.packet is None or self.packet.gen <= after:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)
            p = self.packet
            color = None
            if want_color and self.colors:
                t = p.meta['unix_ms'] * 1e6
                color = min(self.colors, key=lambda c: abs(c[0] - t))
        meta = dict(p.meta, has_ir=bool(want_ir), has_color=color is not None,
                    server_ms=time.time() * 1e3, depth_state=self.depth_state, color_state=self.color_state)
        if color is not None:
            meta.update(color_seq=color[1], color_unix_ms=color[0] / 1e6)
        js = json.dumps(meta).encode()
        js += b' ' * ((-(4 + len(js))) % 8)
        parts = [struct.pack('<I', len(js)), js, p.depth]
        if want_ir:
            parts.append(p.ir)
        if color is not None:
            parts.append(color[2])
        return b''.join(parts)

    def status(self):
        out = dict(depth=self.depth_state, color=self.color_state, demo=self.demo, page=self.page_stats)
        for name in ('status.json', 'color_status.json'):
            try:
                out[name] = json.load(open(os.path.join(self.root, 'run', name)))
            except (OSError, ValueError):
                pass
        return out


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], (ConnectionError, TimeoutError)):  # a closed tab is not an error
            super().handle_error(request, client_address)


def make_handler(hub, port):
    allowed_hosts = {'127.0.0.1:%d' % port, 'localhost:%d' % port}
    static = {'/': ('index.html', 'text/html; charset=utf-8'),
              '/index.html': ('index.html', 'text/html; charset=utf-8'),
              '/viewer.js': ('viewer.js', 'text/javascript; charset=utf-8')}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'kinect-viewer'

        def log_message(self, fmt, *args):
            pass

        def _send(self, code, body, ctype='application/octet-stream'):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj).encode(), 'application/json')

        def _host_ok(self):
            # only pages served from this server (guards against DNS rebinding)
            if self.headers.get('Host', '') not in allowed_hosts:
                self._send(403, b'forbidden', 'text/plain')
                return False
            return True

        def do_GET(self):
            if not self._host_ok():
                return
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path in static:
                name, ctype = static[u.path]
                with open(os.path.join(WEB, name), 'rb') as fh:
                    self._send(200, fh.read(), ctype)
            elif u.path == '/frame':
                body = hub.frame(int(q.get('after', ['0'])[0]), q.get('ir', ['0'])[0] == '1',
                                 q.get('color', ['0'])[0] == '1')
                if body is None:
                    self._json(dict(waiting=True, depth_state=hub.depth_state), 503)
                else:
                    self._send(200, body)
            elif u.path == '/info':
                hub.touch()
                self._json(dict(hub.info, color_state=hub.color_state, depth_state=hub.depth_state))
            elif u.path == '/rays':
                self._send(200, hub.rays)
            elif u.path == '/status':
                self._json(hub.status())
            else:
                self._send(404, b'not found', 'text/plain')

        def do_POST(self):
            if not self._host_ok():
                return
            n = int(self.headers.get('Content-Length', '0'))
            body = self.rfile.read(min(n, 65536))
            if urlparse(self.path).path == '/stats':
                try:
                    hub.page_stats = dict(json.loads(body), received_unix=time.time())
                except ValueError:
                    pass
                self._send(204, b'')
            else:
                self._send(404, b'not found', 'text/plain')

    return Handler


def main():
    ap = argparse.ArgumentParser(description='Local web viewer for kinect_depthd (and kinect_colord)')
    ap.add_argument('--port', type=int, default=8770, help='port on 127.0.0.1 (default 8770)')
    ap.add_argument('--root', default=ROOT, help='package folder with calib/ and run/ (default: this one)')
    ap.add_argument('--demo', action='store_true', help='serve a synthetic scene; no camera needed')
    a = ap.parse_args()
    hub = Hub(os.path.abspath(a.root), demo=a.demo)
    srv = Server(('127.0.0.1', a.port), make_handler(hub, a.port))
    print('kinect viewer: http://127.0.0.1:%d/%s' % (a.port, '  (demo scene)' if a.demo else ''), flush=True)
    try:
        srv.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
