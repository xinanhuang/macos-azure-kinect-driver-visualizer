#!/usr/bin/env python3
"""Build this Kinect's own OpenK4A depth tables (calib/tables_unit.bin).

Inputs (written by `kinectctl.sh calibrate`): calib/tof-calibration.bin (the
device's ToF calibration block), calib/rays.bin (from the device's intrinsics),
calib/tables_builtin.bin (OpenK4A's compiled-in tables, from export_tables).
Usage: make_unit_tables.py CALIB_DIR [--laser-fold 31.0]
"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k4a_tables as kt

ap = argparse.ArgumentParser()
ap.add_argument('calib')
ap.add_argument('--laser-fold', type=float, default=31.0,
                help='laser temperature (C) folded into the tables; the reader corrects the rest per frame')
a = ap.parse_args()
c = a.calib
b = kt.read_tables(os.path.join(c, 'tables_builtin.bin'))
blob = open(os.path.join(c, 'tof-calibration.bin'), 'rb').read()
r = np.fromfile(os.path.join(c, 'rays.bin'), '<f4').reshape(576, 640, 2)
t, notes = kt.device_tables(b, blob, rx=r[..., 0], ry=r[..., 1], laser_c=a.laser_fold)
kt.write_tables(os.path.join(c, 'tables_unit.bin'), t)
notes['block'].pop('serial', None)
notes['alpha'] = [float(x) for x in t['hdr']['alpha']]
json.dump(notes, open(os.path.join(c, 'tables_unit.json'), 'w'), indent=1, default=float)
print('wrote', os.path.join(c, 'tables_unit.bin'), json.dumps(notes, default=float))
