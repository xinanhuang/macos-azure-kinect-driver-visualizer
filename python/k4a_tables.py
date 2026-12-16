"""Per-device OpenK4A depth tables from the Azure Kinect's own ToF calibration block.

Reads the IR-sensor calibration block (NV tag 2, saved by kinect_depthd as
tof-calibration.bin) and writes an OpenK4A table file (magic OK4ADPTH, the
format openk4a_depth_model.c's model_from_file() reads; select it with
OPENK4A_DEPTH_TABLES=path).

Block layout: from dk-link's docs/calibration-block.md (MIT, fcjr/dk-link,
2026-11), which read it from the depth engine's DWARF type information. This is
an independent re-implementation for OpenK4A's table-file format; no dk-link code
is copied.

What comes from where:
  per-pixel P0 phase offsets         this unit's block (P0 records, block mode 4)
  spatial temperature model          this unit's block (0x53), folded exactly into
                                     OpenK4A's fixed temperature line
  laser temperature phase offset     this unit's block (0x54, first tap per
                                     frequency), folded in at ONE laser temperature
                                     (OpenK4A's file format has no laser model)
  radial-to-Z                        this unit's intrinsics (rays.bin)
  thresholds, de-alias LUT, demod    OpenK4A builtin (engine constants, same for
  matrices, alpha                    every unit per dk-link's analysis)
Not representable in the file (applied later in Python if wanted):
  illuminator baseline (0x49 SensorToLSOffset)  -> see light_source_correct()
"""
import struct
import numpy as np

W, H = 640, 576
PIX = W * H
TEMP_SLOPE = 0.0099913086      # OpenK4A file-load constants (openk4a_depth_model.c)
TEMP_INTERCEPT = -0.2786280954
HDR_FMT = '<4I24f3f3f3f6f3f9f9f'
HDR_SIZE = struct.calcsize(HDR_FMT)   # 256


# ---------------------------------------------------------------- block parser
def parse_block(blob):
    """Return (info, records) where records is a list of (id, offset, size)."""
    if len(blob) < 256:
        raise ValueError('block too short')
    file_size = struct.unpack_from('<I', blob, 8)[0]
    if file_size != len(blob):
        raise ValueError(f'block says {file_size} bytes, have {len(blob)}')
    hdr = 16
    if blob[hdr] != 0xFF or struct.unpack_from('<I', blob, hdr + 4)[0] != 240:
        raise ValueError('header record not found')
    nrec, chip, rows, cols = struct.unpack_from('<4H', blob, hdr + 24)
    cfg = blob[hdr + 32:hdr + 160].split(b'\0')[0].decode('ascii', 'replace')
    serial = blob[hdr + 160:hdr + 192].split(b'\0')[0].decode('ascii', 'replace')
    recs = []
    off = hdr + 240
    while off + 24 <= len(blob):
        rid = blob[off]
        size = struct.unpack_from('<I', blob, off + 4)[0]
        if size < 24 or off + size > len(blob):
            raise ValueError(f'bad record at {off}: id {rid:#x} size {size}')
        recs.append((rid, off, size))
        off += size
    info = dict(file_size=file_size, records_declared=nrec, records_found=len(recs), sensor_rows=rows,
                sensor_cols=cols, config_version=cfg, serial=serial, tiles_exactly=(off == len(blob)))
    return info, recs


def p0_records(blob, recs, mode):
    out = {}
    for rid, off, size in recs:
        if rid != 0x50 or blob[off + 24] != mode:
            continue
        fidx = blob[off + 25]
        freq, = struct.unpack_from('<H', blob, off + 26)
        rcc, ccc = blob[off + 30], blob[off + 31]
        rows, cols, orow, ocol = struct.unpack_from('<4H', blob, off + 40)
        p = off + 48
        rowc = np.frombuffer(blob, '<f4', rows * rcc, p).reshape(rows, rcc)
        colc = np.frombuffer(blob, '<f4', cols * ccc, p + 4 * rows * rcc).reshape(cols, ccc)
        out[fidx] = dict(freq_10khz=freq, rows=rows, cols=cols, offset_rows=orow, offset_cols=ocol,
                         row=rowc.astype(np.float64), col=colc.astype(np.float64))
    return out


def spatial_records(blob, recs, mode):
    out = {}
    for rid, off, size in recs:
        if rid != 0x53 or blob[off + 24] != mode:
            continue
        fidx = blob[off + 25]                     # 0-based here
        freq, = struct.unpack_from('<H', blob, off + 26)
        rows, cols, orow, ocol = struct.unpack_from('<4H', blob, off + 32)
        rowt = np.array(struct.unpack_from('<4f', blob, off + 72))
        colt = np.array(struct.unpack_from('<10f', blob, off + 88))
        base = np.array(struct.unpack_from('<3f', blob, off + 128))
        out[fidx] = dict(freq_10khz=freq, rows=rows, cols=cols, row_t=rowt, col_t=colt, base_c=base)
    return out


def global_records(blob, recs, mode):
    out = {}
    for rid, off, size in recs:
        if rid != 0x54 or blob[off + 24] != mode:
            continue
        fidx, cap, laser = blob[off + 25], blob[off + 26], blob[off + 27]
        amp = np.array(struct.unpack_from('<8f', blob, off + 32))
        ph = np.array(struct.unpack_from('<8f', blob, off + 64))
        out[cap] = dict(freq_index=fidx, laser=laser, amp=amp, phase=ph)
    return out


def illum_offset(blob, recs, mode):
    for rid, off, size in recs:
        if rid == 0x49 and blob[off + 24] == mode:
            return np.array(struct.unpack_from('<3h', blob, off + 40), dtype=float)
    return None


# ---------------------------------------------------------------- table file
def read_tables(path):
    b = open(path, 'rb').read()
    if b[:8] not in (b'OK4ADPTH', b'AK2DPTH2', b'AK64DPTH', b'AK2DPTH1'):
        raise ValueError('not an OpenK4A table file')
    v = struct.unpack_from(HDR_FMT, b, 8)
    mode, w, h, flags = v[:4]
    s = list(v[4:28])
    rest = list(v[28:])
    hdr = dict(mode=mode, width=w, height=h, flags=flags, scalars=s,
               alpha=rest[0:3], c_m=rest[3:6], c_md=rest[6:9], c_t=rest[9:15], row_coeffs=rest[15:18],
               inverse_r=rest[18:27], inverse_i=rest[27:36])
    p = 8 + HDR_SIZE
    pix = w * h
    col_coeffs = np.frombuffer(b, '<f4', h * 3, p).reshape(h, 3).copy(); p += h * 3 * 4
    lut = np.frombuffer(b, '<f4', 128 * 3, p).copy(); p += 128 * 3 * 4
    phase = np.frombuffer(b, '<u2', 3 * pix, p).reshape(3, h, w).copy(); p += 3 * pix * 2
    rz = np.frombuffer(b, '<u2', pix, p).reshape(h, w).copy(); p += pix * 2
    assert p == len(b), (p, len(b))
    return dict(hdr=hdr, col_coeffs=col_coeffs, lut=lut, phase_u16=phase, radial_to_z=rz)


def write_tables(path, t):
    hd = t['hdr']
    vals = [hd['mode'], hd['width'], hd['height'], hd['flags']] + list(hd['scalars']) + list(hd['alpha']) + \
        list(hd['c_m']) + list(hd['c_md']) + list(hd['c_t']) + list(hd['row_coeffs']) + \
        list(hd['inverse_r']) + list(hd['inverse_i'])
    with open(path, 'wb') as f:
        f.write(b'OK4ADPTH')
        f.write(struct.pack(HDR_FMT, *vals))
        f.write(np.ascontiguousarray(t['col_coeffs'], '<f4').tobytes())
        f.write(np.ascontiguousarray(t['lut'], '<f4').tobytes())
        f.write(np.ascontiguousarray(t['phase_u16'], '<u2').tobytes())
        f.write(np.ascontiguousarray(t['radial_to_z'], '<u2').tobytes())


def radial_to_z_from_rays(rx, ry):
    c = 65535.0 / np.sqrt(1.0 + rx.astype(np.float64) ** 2 + ry.astype(np.float64) ** 2) + 0.5
    c = np.where(np.isfinite(c), np.minimum(c, 65535.0), 0.0)
    return c.astype(np.uint16)


def device_tables(builtin, blob, rx=None, ry=None, laser_c=None, use_p0=True, use_spatial=True, mode=4):
    """Build a table dict for NFOV_UNBINNED from the builtin tables + this unit's block.

    laser_c: laser temperature (deg C) at which the 0x54 laser phase correction is
             folded in; None leaves it out.
    """
    info, recs = parse_block(blob)
    t = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in builtin.items()}
    t['hdr'] = dict(builtin['hdr'])
    p0conv = t['hdr']['scalars'][1]
    rows = np.arange(H, dtype=np.float64)[:, None]
    cols = np.arange(W, dtype=np.float64)[None, :]
    theta = (builtin['phase_u16'].astype(np.float64) / 65535.0) * p0conv  # radians
    notes = dict(block=info)
    if use_p0:
        p0 = p0_records(blob, recs, mode)
        if sorted(p0) != [1, 2, 3]:
            raise ValueError(f'P0 records for mode {mode}: {sorted(p0)}')
        theta = np.empty((3, H, W))
        for f in range(3):
            r = p0[f + 1]
            if (r['rows'], r['cols']) != (H, W) or r['row'].shape[1] != 1:
                raise ValueError('unexpected P0 grid')
            if np.any(r['col'][:, :-1] != 0):
                raise ValueError('P0 column coefficients use an unknown term')
            theta[f] = r['row'][:, 0][:, None] + r['col'][:, -1][None, :]
        notes['p0_freqs_10khz'] = [p0[f + 1]['freq_10khz'] for f in range(3)]
    if use_spatial:
        sp = spatial_records(blob, recs, mode)
        if sorted(sp) != [0, 1, 2]:
            raise ValueError('spatial temperature records missing')
        k = 0.01 / TEMP_SLOPE
        tb = sp[0]['base_c'][0]
        const = 0.01 * (-TEMP_INTERCEPT / TEMP_SLOPE - tb)
        colc = np.empty((H, 3)); rowc = np.empty(3)
        for f in range(3):
            s = sp[f]
            v = rows[:, 0] / s['rows']
            colb = sum(s['col_t'][5 + i] * v ** i for i in range(5)) + s['row_t'][1]
            rowb = s['row_t'][3] / s['cols']
            colc[:, f] = k * colb
            rowc[f] = k * rowb
            theta[f] += const * (colb[:, None] + rowb * cols)
        t['col_coeffs'] = colc.astype(np.float32)
        t['hdr']['row_coeffs'] = list(rowc.astype(np.float32))
        notes['spatial_base_c'] = float(tb)
    if laser_c is not None:
        g = global_records(blob, recs, mode)
        sp = spatial_records(blob, recs, mode)
        x, x0 = laser_c / 100.0, sp[0]['base_c'][0] / 100.0
        offs = []
        for f in range(3):
            c = g[3 * f + 1]['phase']
            turns = sum(c[i] * x ** i for i in range(8)) - sum(c[i] * x0 ** i for i in range(8))
            theta[f] += -turns * 2 * np.pi
            offs.append(float(turns))
        notes['laser_fold'] = dict(laser_c=laser_c, turns=offs)
    turns = np.mod(theta / p0conv, 1.0)
    u = np.rint(turns * 65535.0)
    u[u > 65535] = 0
    t['phase_u16'] = u.astype(np.uint16)
    if rx is not None:
        t['radial_to_z'] = radial_to_z_from_rays(rx, ry)
        t['hdr']['flags'] = 1
    L = illum_offset(blob, recs, mode)
    notes['illuminator_offset_mm'] = None if L is None else L.tolist()
    return t, notes


def light_source_correct(z_mm, rx, ry, L, rz_u16=None):
    """Apply the illuminator-baseline inversion to Z depth (float mm, 0/NaN invalid).

    p = Z / cos (half round trip, radial); d = (p^2 - |L|^2/4) / (p - u.L/2); Z' = d * cos.
    cos is taken from the same radial-to-Z table the decoder used when given.
    """
    nrm = np.sqrt(1.0 + rx ** 2 + ry ** 2)
    cos = (rz_u16.astype(np.float64) / 65535.0) if rz_u16 is not None else 1.0 / nrm
    ux, uy, uz = rx / nrm, ry / nrm, 1.0 / nrm
    half_dot = 0.5 * (ux * L[0] + uy * L[1] + uz * L[2])
    q = 0.25 * float(L @ L)
    z = np.asarray(z_mm, dtype=np.float64)
    with np.errstate(divide='ignore', invalid='ignore'):
        p = z / cos
        d = (p * p - q) / (p - half_dot)
        out = d * cos
    return np.where((z > 0) & np.isfinite(out), out, 0.0)


def foi_mask(blob, mode=4):
    """Field-of-illumination mask (record 0x46) for a block mode, as a bool [rows, cols] array."""
    info, recs = parse_block(blob)
    for rid, off, size in recs:
        if rid == 0x46 and blob[off + 24] == mode:
            rows, cols = struct.unpack_from('<2H', blob, off + 32)
            se = np.frombuffer(blob, '<u2', rows * 2, off + 40).reshape(rows, 2)
            m = np.zeros((rows, cols), bool)
            for r, (a, b) in enumerate(se):
                if a != 0xFFFF and b != 0xFFFF:
                    m[r, a:min(b, cols - 1) + 1] = True
            return m
    return None


def laser_turns(blob, laser_c, mode=4):
    """Per-frequency laser phase (turns) relative to the block's base temperature (0x54, first tap)."""
    info, recs = parse_block(blob)
    g = global_records(blob, recs, mode)
    sp = spatial_records(blob, recs, mode)
    x, x0 = laser_c / 100.0, sp[0]['base_c'][0] / 100.0
    out = []
    for f in range(3):
        c = g[3 * f + 1]['phase']
        out.append(sum(c[i] * x ** i for i in range(8)) - sum(c[i] * x0 ** i for i in range(8)))
    return np.array(out)


def post_correct(z_mm, rz_u16, rx, ry, L=None, dr_mm=0.0):
    """Radial-domain corrections on decoded Z: add dr_mm to the half round trip, then
    invert the illuminator baseline L (mm). Returns float Z (0 where invalid)."""
    nrm = np.sqrt(1.0 + rx ** 2 + ry ** 2)
    cos = rz_u16.astype(np.float64) / 65535.0
    z = np.asarray(z_mm, dtype=np.float64)
    with np.errstate(divide='ignore', invalid='ignore'):
        p = z / cos + dr_mm
        if L is not None:
            half_dot = 0.5 * (rx * L[0] + ry * L[1] + L[2]) / nrm
            p = (p * p - 0.25 * float(L @ L)) / (p - half_dot)
        out = p * cos
    return np.where((z > 0) & np.isfinite(out) & (cos > 0), out, 0.0)
