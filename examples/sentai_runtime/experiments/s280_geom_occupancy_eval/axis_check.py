#!/usr/bin/env python3
"""EXP-s280: does the nadir camera model in sentai_geom.cc (C0_TX_*, C0_TY_*) predict the image shift
that the real 80x60 frames show between waypoints with known displacement?  Brute-force global shift
(mean-removed SAD over the overlap, +/-38 x +/-28 px) vs the model's (tx, ty).  Also reports the
shift predicted if the image axes were swapped (90 deg), and the AirSim-truth displacement."""
import json, math, sys, numpy as np
sys.argv = sys.argv[:1]; import eval_occupancy as E
d = np.load('lowalt_crowd_7m_dataset.npz', allow_pickle=True); meta = json.loads(str(d['meta']))
TXF, TXR, TYF, TYR = 2.8022, 0.0348, -0.1945, 3.3499
def hp(img):
    f = img.astype(np.float32); k = 5; pad = np.pad(f, 2, mode='edge'); m = sum(pad[i:i + 60, j:j + 80] for i in range(k) for j in range(k)) / 25.0
    return f - m
def best_shift(a, b):
    out = []
    for dy in range(-28, 29):
        for dx in range(-38, 39):
            ya0, ya1 = max(0, -dy), min(60, 60 - dy); xa0, xa1 = max(0, -dx), min(80, 80 - dx)
            if (ya1 - ya0) * (xa1 - xa0) < 900: continue
            A = a[ya0:ya1, xa0:xa1]; B = b[ya0 + dy:ya1 + dy, xa0 + dx:xa1 + dx]
            out.append((float(np.abs(A - B).mean()), dx, dy))
    out.sort(); s0 = out[0]; s2 = next(o for o in out if abs(o[1] - s0[1]) > 3 or abs(o[2] - s0[2]) > 3)
    return s0[1], s0[2], s0[0], s2[0], float(np.median([o[0] for o in out]))
print('pair   PX4 d(N,E) m  yaw   | AirSim d(N,E) m | model shift (tx,ty) | if axes swapped | MEASURED (dx,dy)  sad best/2nd/median')
for i in range(len(meta) - 1):
    a, b = meta[i]['telem'], meta[i + 1]['telem']
    dn, de = b['x'] - a['x'], b['y'] - a['y']; yaw = math.radians(a['yaw_deg']); alt = 0.5 * (a['alt_rel'] + b['alt_rel'])
    df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
    tx = (TXF * df + TXR * dr) / alt * 40; ty = (TYF * df + TYR * dr) / alt * 30
    ga = np.load(E.GT_DIR + '/lowalt_gt_w%d.npz' % i)['gt_pos']; gb = np.load(E.GT_DIR + '/lowalt_gt_w%d.npz' % (i + 1))['gt_pos']
    A = hp(np.asarray(d['w%d_c0' % i], np.uint8).reshape(60, 80)); B = hp(np.asarray(d['w%d_c0' % (i + 1)], np.uint8).reshape(60, 80))
    dx, dy, s0, s2, sm = best_shift(A, B)
    print('w%d->w%d  (%+.2f,%+.2f) %5.1f | (%+.2f,%+.2f)   | (%+6.1f,%+6.1f)     | (%+6.1f,%+6.1f) | (%+3d,%+3d)   %.2f / %.2f / %.2f' % (i, i + 1, dn, de, a['yaw_deg'], gb[0] - ga[0], gb[1] - ga[1], tx, ty, ty * 40 / 30, tx * 30 / 40, dx, dy, s0, s2, sm))
