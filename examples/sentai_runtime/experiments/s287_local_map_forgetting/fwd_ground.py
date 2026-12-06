#!/usr/bin/env python3
"""EXP-s287: does the forward (45 deg) camera model put the ground where the nadir camera sees it?
Each forward frame is spread on the ground plane (inverse perspective mapping, firmware model of cam1 in
sentai_geom.cc) on a 0.25 m world grid and compared with the nadir ortho mosaic of the same flight
(mvs_<tag>.npz, field grey): correlation and remaining shift (phase correlation), per frame.
Writes fwd_ground_<tag>.png: rows = sample frames; left nadir mosaic, right forward camera on the ground.
Usage: fwd_ground.py <sd tag> [lag_s=0.25]   (~/.colosseum_venv/bin/python)"""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import sd_load
TAG = sys.argv[1]; LAG = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
A00, A01, B0, A10, A11, B1 = 0.02893, 0.44620, 0.00332, -0.60183, 0.02236, -0.01764
I00, I01, I10, I11 = 0.08306, -1.65755, 2.23566, 0.10747; C45 = 0.70710678; W, H = 320, 240
P, IMG, TH, INFO = sd_load.load(TAG, LAG, 1); ALT = P[:, 10]
M = np.load(os.path.join(HERE, "mvs_%s.npz" % TAG)); G = M["grey"].astype(np.float32); n0, e0, GC = float(M["n0"]), float(M["e0"]), float(M["cell"])
GN, GE = G.shape; nn, ee = np.meshgrid(n0 + (np.arange(GN) + 0.5) * GC, e0 + (np.arange(GE) + 0.5) * GC, indexing="ij")

def on_ground(i, fmax=14.0):
    """Forward frame i resampled on the world grid (ground plane), and the mask of cells it covers."""
    c, s = math.cos(P[i, 9]), math.sin(P[i, 9]); dn, de = nn - P[i, 1], ee - P[i, 2]; f = dn * c + de * s; r = -dn * s + de * c; d = ALT[i]
    zc = C45 * (f + d); ok = (zc > 0.5) & (f < fmax); zc = np.where(ok, zc, 1.0)
    dx = r / zc - B0; dy = C45 * (d - f) / zc - B1
    x = (W / 2) + (W / 2) * (I00 * dx + I01 * dy); y = (H / 2) + (H / 2) * (I10 * dx + I11 * dy)
    ok &= (x > 4) & (x < W - 5) & (y > 4) & (y < H - 5)
    return cv2.remap(IMG[i].astype(np.float32), x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR), ok

def norm(a):
    a = a - cv2.GaussianBlur(a, (0, 0), 4.0); return a / (np.sqrt(cv2.GaussianBlur(a * a, (0, 0), 6.0)) + 2.0)

def main():
    have = M["valid"] if "valid" in M else G > 0; Gn = norm(G); rows = []; pics = []
    idx = [i for i in range(0, len(P), 25) if ALT[i] > 3.0]
    for i in idx:
        F, ok = on_ground(i); m = ok & (G > 0)
        if m.sum() < 400: continue
        a0, a1 = np.where(m.any(1))[0][[0, -1]]; b0, b1 = np.where(m.any(0))[0][[0, -1]]
        Fn = norm(F)[a0:a1 + 1, b0:b1 + 1] * m[a0:a1 + 1, b0:b1 + 1]; Gs = Gn[a0:a1 + 1, b0:b1 + 1] * m[a0:a1 + 1, b0:b1 + 1]
        ncc = float((Fn * Gs).sum() / (np.sqrt((Fn ** 2).sum() * (Gs ** 2).sum()) + 1e-6))
        (sx, sy), resp = cv2.phaseCorrelate(Gs.astype(np.float32), Fn.astype(np.float32))
        rows.append((i, ncc, sy * GC, sx * GC, resp, m.sum() * GC * GC, ALT[i]))
        pics.append((i, G[a0:a1 + 1, b0:b1 + 1] * m[a0:a1 + 1, b0:b1 + 1], F[a0:a1 + 1, b0:b1 + 1] * m[a0:a1 + 1, b0:b1 + 1]))
    R = np.array(rows)
    print("%s: %d forward frames compared with the nadir mosaic (%.0f m2 overlap median, height %.1f m median)" % (TAG, len(R), np.median(R[:, 5]), np.median(R[:, 6])))
    print("correlation of ground texture: median %.2f (25th %.2f, 75th %.2f); remaining shift north %+.2f m, east %+.2f m (median), spread %.2f / %.2f m (IQR)" %
          (np.median(R[:, 1]), *np.quantile(R[:, 1], [0.25, 0.75]), np.median(R[:, 2]), np.median(R[:, 3]), np.subtract(*np.quantile(R[:, 2], [0.75, 0.25])), np.subtract(*np.quantile(R[:, 3], [0.75, 0.25]))))
    sel = [pics[k] for k in np.linspace(0, len(pics) - 1, 4).round().astype(int)]; S = 120; out = []
    for i, g, f in sel:
        def box(a):
            a = cv2.resize(a[::-1], None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST); c = np.zeros((S * 4, S * 4), np.float32)
            hh, ww = min(a.shape[0], S * 4), min(a.shape[1], S * 4); c[:hh, :ww] = a[:hh, :ww]; return c
        out.append(np.hstack([box(g), np.full((S * 4, 6), 255, np.float32), box(f)]))
    cv2.imwrite(os.path.join(HERE, "fwd_ground_%s.png" % TAG), np.clip(np.vstack(out), 0, 255).astype(np.uint8))

if __name__ == "__main__":
    main()
