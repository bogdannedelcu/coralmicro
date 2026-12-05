#!/usr/bin/env python3
"""EXP-s280: which AirSim view does each recorded camera stream show?  For every waypoint, the real
80x60 frame of c0 and of c1 is compared with the AirSim nadir render (bot) and the 45 deg front render
(frt): best zero-mean normalised correlation over 4 rotations x 2 flips x crop scale x crop offset."""
import json, sys, numpy as np
from PIL import Image
sys.argv = sys.argv[:1]; import eval_occupancy as E
d = np.load('lowalt_crowd_7m_dataset.npz', allow_pickle=True); meta = json.loads(str(d['meta']))
def zn(a): a = a.astype(np.float32); a = a - a.mean(); return a / (np.sqrt((a * a).sum()) + 1e-6)
def best(real, ref):
    r = zn(real); out = (-2, None)
    G = Image.fromarray(ref).convert('L')
    for rot in (0, 90, 180, 270):
        for flip in (0, 1):
            im = G.rotate(rot, expand=True)
            if flip: im = im.transpose(Image.FLIP_LEFT_RIGHT)
            W, H = im.size
            for sc in (1.0, 0.8, 0.65, 0.5, 0.4, 0.3):
                cw = int(min(W, H * 80 / 60) * sc); ch = int(cw * 60 / 80)
                for fx in np.linspace(0, 1, 5 if sc < 1 else 1):
                    for fy in np.linspace(0, 1, 7):
                        x0 = int((W - cw) * fx); y0 = int((H - ch) * fy)
                        c = np.asarray(im.crop((x0, y0, x0 + cw, y0 + ch)).resize((80, 60), Image.BILINEAR))
                        s = float((r * zn(c)).sum())
                        if s > out[0]: out = (s, (rot, flip, sc, round(float(fx), 2), round(float(fy), 2)))
    return out
print('wp   stream | corr vs NADIR render (rot,flip,scale,fx,fy)      | corr vs FRONT-45 render                  | verdict')
tot = {'c0': [0, 0], 'c1': [0, 0]}
for i in range(len(meta)):
    g = np.load(E.GT_DIR + '/lowalt_gt_w%d.npz' % i)
    for cam in ('c0', 'c1'):
        real = np.asarray(d['w%d_%s' % (i, cam)], np.uint8).reshape(60, 80)
        b = best(real, g['bot_rgb']); f = best(real, g['frt_rgb'])
        tot[cam][0] += b[0] > f[0]; tot[cam][1] += f[0] > b[0]
        print('w%d   %s     | %.3f %-34s | %.3f %-34s | %s' % (i, cam, b[0], b[1], f[0], f[1], 'NADIR' if b[0] > f[0] else 'FRONT-45'))
print('\nc0 (code: nadir)     -> matched nadir %d times, front-45 %d times' % tuple(tot['c0']))
print('c1 (code: oblique)   -> matched nadir %d times, front-45 %d times' % tuple(tot['c1']))
