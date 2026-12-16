"""A synthetic Kinect-like scene for kinect_viewer.py --demo (no camera needed).

A room with a floor, three walls, two boxes and a ball, seen by a pinhole depth
camera (640x576) and a distorted colour camera (1280x720) offset and tilted the
way the Azure Kinect's are. Depth, IR and colour are ray-cast from the same
geometry, so the depth-to-colour mapping can be checked against it.
Coordinates: depth camera frame, mm, x right, y down, z forward.
"""
import numpy as np

W, H = 640, 576
CW, CH = 1280, 720
DEPTH_K = dict(fx=504.0, fy=504.0, cx=319.5, cy=287.5)
COLOR_K = dict(fx=605.0, fy=605.0, cx=639.5, cy=359.5, k1=0.08, k2=-0.05, k3=0.01, k4=0.0, k5=0.0, k6=0.0,
               p1=0.0005, p2=-0.0003)
TILT = np.radians(6.0)   # the colour camera looks slightly down relative to depth
R_D2C = np.array([[1, 0, 0], [0, np.cos(TILT), -np.sin(TILT)], [0, np.sin(TILT), np.cos(TILT)]])
T_D2C = np.array([-32.0, -2.0, 4.0])

# (kind, params, albedo rgb 0..1, checker)
PLANES = [((0, -1, 0), 800.0, (0.75, 0.72, 0.68), True),     # floor y = 800  (normal points up, -y)
          ((0, 0, -1), 3000.0, (0.62, 0.70, 0.80), False),   # back wall z = 3000
          ((1, 0, 0), 1500.0, (0.80, 0.74, 0.62), False),    # left wall x = -1500
          ((-1, 0, 0), 1700.0, (0.66, 0.78, 0.66), False)]   # right wall x = 1700
BOXES = [((-500, 400, 1500), (-100, 800, 1900), (0.85, 0.25, 0.20)),
         ((250, 600, 1100), (650, 800, 1400), (0.20, 0.40, 0.85))]
SPHERE = ((250, 450, 2200), 350.0, (0.95, 0.80, 0.20))
LIGHT = np.array([300.0, -1200.0, 600.0])


def raycast(o, d):
    """o, d: [N, 3] (d need not be unit). Returns t [N], normal [N, 3], albedo [N, 3]."""
    n = d.shape[0]
    t = np.full(n, np.inf)
    nor = np.zeros((n, 3))
    alb = np.zeros((n, 3))
    for normal, off, rgb, checker in PLANES:
        nv = np.array(normal, float)
        den = d @ nv
        with np.errstate(divide='ignore', invalid='ignore'):
            tt = -(o @ nv + off) / den
        hit = (den < 0) & (tt > 0) & (tt < t)
        t[hit], nor[hit] = tt[hit], nv
        a = np.array(rgb)
        if checker:
            p = o[hit] + d[hit] * tt[hit, None]
            c = ((np.floor(p[:, 0] / 500) + np.floor(p[:, 2] / 500)) % 2)[:, None]
            alb[hit] = a * (0.75 + 0.25 * c)
        else:
            alb[hit] = a
    for lo, hi, rgb in BOXES:
        lo, hi = np.array(lo, float), np.array(hi, float)
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - o) / d, (hi - o) / d
        tn = np.nanmax(np.minimum(t1, t2), 1)
        tf = np.nanmin(np.maximum(t1, t2), 1)
        hit = (tn <= tf) & (tn > 0) & (tn < t)
        axis = np.argmax(np.minimum(t1, t2)[hit], 1)
        nn = np.zeros((hit.sum(), 3))
        nn[np.arange(len(axis)), axis] = -np.sign(d[hit][np.arange(len(axis)), axis])
        t[hit], nor[hit], alb[hit] = tn[hit], nn, rgb
    c, r, rgb = SPHERE
    c = np.array(c, float)
    oc = o - c
    a = (d * d).sum(1)
    b = (oc * d).sum(1)
    disc = b * b - a * ((oc * oc).sum(1) - r * r)
    with np.errstate(invalid='ignore'):
        tt = (-b - np.sqrt(disc)) / a
    hit = (disc > 0) & (tt > 0) & (tt < t)
    p = o[hit] + d[hit] * tt[hit, None]
    t[hit], nor[hit] = tt[hit], (p - c) / r
    stripe = (np.floor((p[:, 1] - c[1]) / 70) % 2)[:, None]
    alb[hit] = np.array(rgb) * (0.7 + 0.3 * stripe)
    return t, nor, alb


def shade(o, d, t, nor, alb):
    p = o + d * t[:, None]
    lv = LIGHT - p
    lv /= np.linalg.norm(lv, axis=1, keepdims=True)
    lam = np.clip((nor * lv).sum(1), 0, 1)
    return alb * (0.35 + 0.65 * lam)[:, None]


def undistort(u, v, K, iters=20):
    """Colour pixel -> normalised (x, y), inverting the Brown-Conrady rational model by fixed-point iteration."""
    xd, yd = (u - K['cx']) / K['fx'], (v - K['cy']) / K['fy']
    x, y = xd.copy(), yd.copy()
    for _ in range(iters):
        r2 = x * x + y * y
        a = 1 + r2 * (K['k1'] + r2 * (K['k2'] + r2 * K['k3']))
        b = 1 + r2 * (K['k4'] + r2 * (K['k5'] + r2 * K['k6']))
        dx = 2 * K['p1'] * x * y + K['p2'] * (r2 + 2 * x * x)
        dy = 2 * K['p2'] * x * y + K['p1'] * (r2 + 2 * y * y)
        x, y = (xd - dx) * b / a, (yd - dy) * b / a
    return x, y


def rgb_to_nv12(rgb):
    """float RGB [H, W, 3] in 0..1 -> NV12 bytes, video range BT.709."""
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    y = 0.2126 * r + 0.7152 * g + 0.0722 * b
    cb, cr = (b - y) / 1.8556, (r - y) / 1.5748
    Y = np.clip(16 + 219 * y + 0.5, 0, 255).astype(np.uint8)
    sub = lambda c: c.reshape(c.shape[0] // 2, 2, c.shape[1] // 2, 2).mean((1, 3))  # noqa: E731
    UV = np.stack([128 + 224 * sub(cb), 128 + 224 * sub(cr)], -1)
    return Y.tobytes() + np.clip(UV + 0.5, 0, 255).astype(np.uint8).tobytes()


class Scene:
    def __init__(self):
        u, v = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
        rx, ry = (u - DEPTH_K['cx']) / DEPTH_K['fx'], (v - DEPTH_K['cy']) / DEPTH_K['fy']
        # a rough stand-in for NFOV's illuminated hexagon: no rays in the corners
        out = (np.abs(rx) / 0.62 + np.abs(ry) / 0.95 > 1.35) | (np.abs(ry) > 0.62)
        rx[out], ry[out] = np.nan, np.nan
        self.rays_bytes = np.stack([rx, ry], -1).astype('<f4').tobytes()
        d = np.stack([rx.ravel(), ry.ravel(), np.ones(W * H)], 1)
        ok = np.isfinite(d[:, 0])
        o = np.zeros_like(d)
        t, nor, alb = raycast(o[ok], d[ok])
        z = np.zeros(W * H)
        z[ok] = np.where(np.isfinite(t), t, 0)        # d has z = 1, so t is Z
        self.z = z.reshape(H, W)
        ir = np.zeros(W * H)
        p = d[ok] * t[:, None]
        rng = np.linalg.norm(p, axis=1)
        cosi = np.clip(-(nor * d[ok]).sum(1) / np.linalg.norm(d[ok], axis=1), 0, 1)
        with np.errstate(invalid='ignore', divide='ignore'):
            ir[ok] = np.nan_to_num(alb.mean(1) * cosi * 900.0 / (rng / 1000.0) ** 2)
        self.ir = np.clip(ir, 0, 65535).astype(np.uint16).reshape(H, W)
        rs = np.random.default_rng(1)
        self.noise = [rs.normal(0, 1.2, (H, W)) for _ in range(8)]
        self.n = 0
        # colour camera: rays from undistorted pixels, moved into the depth frame
        cu, cv = np.meshgrid(np.arange(CW, dtype=float), np.arange(CH, dtype=float))
        x, y = undistort(cu.ravel(), cv.ravel(), COLOR_K)
        dc = np.stack([x, y, np.ones_like(x)], 1) @ R_D2C       # R^T applied to row vectors
        oc = np.broadcast_to(-R_D2C.T @ T_D2C, dc.shape)
        t, nor, alb = raycast(oc, dc)
        rgb = np.where(np.isfinite(t)[:, None], shade(oc, dc, np.where(np.isfinite(t), t, 0), nor, alb), 0.1)
        self.color_rgb = rgb.reshape(CH, CW, 3)
        self.color_nv12 = rgb_to_nv12(self.color_rgb)
        self.info = dict(width=W, height=H, demo=True,
                         depth=dict(width=W, height=H, **DEPTH_K, k1=0, k2=0, k3=0, k4=0, k5=0, k6=0, p1=0, p2=0),
                         color_720p=dict(width=CW, height=CH, **COLOR_K),
                         depth_to_color=dict(rotation=R_D2C.ravel().tolist(), translation_mm=T_D2C.tolist()))

    def depth_frame(self):
        self.n += 1
        z = self.z + self.noise[self.n % len(self.noise)]
        z[self.z <= 0] = 0
        return np.clip(np.rint(z), 0, 65535).astype(np.uint16), self.ir
