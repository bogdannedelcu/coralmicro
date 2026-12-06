#!/usr/bin/env python3
"""EXP-s289: both cameras in one map (host test): the height histograms of a nadir run (relief_run.py) and a
forward-camera run (relief_run_cam1.py), made with the same ORIGIN, are added cell by cell, as two solvers
writing into one histogram would do.  Scores each and the sum against the flight snapshots and the plaza scan.
Usage (OpenCV python): fuse_cams.py <tag> <hist_cam0.bin> <hist_cam1.bin> <n0> <e0>"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import score_grid as SG
tag, f0, f1 = sys.argv[1:4]; n0, e0 = float(sys.argv[4]), float(sys.argv[5])
GRID, BINS, CELL, H_LO, BIN = 128, 44, 0.5, -0.8, 0.1
T = np.load(os.path.join(HERE, "truth_plaza.npz")); TH = T["h"]; tn0, te0 = float(T["n0"]), float(T["e0"])
di, dj = int(round((n0 - tn0) / CELL)), int(round((e0 - te0) / CELL))
def grid(hist, q):
    tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2); g = np.full((GRID, GRID), np.nan, np.float32); m = tot >= 2
    b = np.argmax(cdf >= ((tot * q + 99) // 100).clip(1)[:, :, None], axis=2); g[m] = H_LO + (b[m] + 0.5) * BIN; return g
def plaza(g):
    i, j = np.where(np.isfinite(g)); ok = (i + di >= 0) & (i + di < TH.shape[0]) & (j + dj >= 0) & (j + dj < TH.shape[1]); i, j = i[ok], j[ok]
    t = TH[i + di, j + dj]; k = np.isfinite(t); t = t[k]; b = g[i[k], j[k]]; to = t >= 0.4; bo = b >= 0.4
    return "plaza scan: %4d cells | found %2.0f %% | free flagged %4.1f %%" % (k.sum(), 100.0 * (to & bo).sum() / max(1, to.sum()), 100.0 * (~to & bo).sum() / max(1, (~to).sum()))
H0 = np.fromfile(f0, np.uint8).reshape(GRID, GRID, BINS).astype(np.int32); H1 = np.fromfile(f1, np.uint8).reshape(GRID, GRID, BINS).astype(np.int32)
for name, h in (("cam0", H0), ("cam1", H1), ("both", H0 + H1)):
    for q in (85,):
        g = grid(h, q); p = os.path.join(HERE, "grid_%s_fuse_%s_q%d.npz" % (tag, name, q)); np.savez_compressed(p, h=g, n0=n0, e0=e0, cell=CELL)
        print(SG.score(tag, p)[:200].replace("found at 20/10/5 % false: ", "")); print("    " + plaza(g))
