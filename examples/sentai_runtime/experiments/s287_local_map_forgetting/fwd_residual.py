#!/usr/bin/env python3
"""EXP-s287: forward (45 deg) camera against the nadir camera on the ground plane (inverse perspective
mapping obstacle detection, Mallot 1991; Bertozzi & Broggi 1998).
Every forward frame is spread on the ground and compared with the nadir mosaic of the same place.  Ground
agrees; an object of height h is smeared away from the camera over about h * tan(view angle).  The smear
points away from wherever the drone was, so over an orbit only the foot of the object disagrees every time:
per cell the LOW quantile over the frames keeps the foot, the mean keeps foot + smear.
Output: grid_<tag>_fwdresidual_{q25,mean}.npz for score_grid.py (scores, not heights).
Usage: fwd_residual.py <sd tag> [lag_s=0.25] [step=3]"""
import os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
STEP = int(sys.argv[3]) if len(sys.argv) > 3 else 3; sys.argv = sys.argv[:3]
import fwd_ground as FG
G, P, ALT = FG.G, FG.P, FG.ALT; NB = 24; TOP = 3.0

def main():
    Gn = FG.norm(G); have = G > 0; hist = np.zeros(G.shape + (NB,), np.float32); used = 0
    for i in range(0, len(P), STEP):
        if ALT[i] < 3.0: continue
        F, ok = FG.on_ground(i); m = ok & have
        if m.sum() < 400: continue
        r = cv2.GaussianBlur(np.abs(FG.norm(F) - Gn), (0, 0), 1.0); b = np.clip((r / TOP * NB).astype(int), 0, NB - 1)
        a, c = np.where(m); np.add.at(hist, (a, c, b[m]), 1.0); used += 1
    tot = hist.sum(2); cum = np.cumsum(hist, 2) / np.maximum(tot, 1)[..., None]; centres = (np.arange(NB) + 0.5) * TOP / NB
    valid = tot >= 20
    print("%s: %d forward frames used; cells with at least 20 views: %d; views per cell median %d" % (FG.TAG, used, valid.sum(), np.median(tot[valid])))
    grids = {"q25": centres[(cum >= 0.25).argmax(2)], "q50": centres[(cum >= 0.5).argmax(2)], "mean": (hist * centres).sum(2) / np.maximum(tot, 1)}
    for k, g in grids.items():
        np.savez_compressed(os.path.join(HERE, "grid_%s_fwdresidual_%s.npz" % (FG.TAG, k)), h=np.where(valid, g, np.nan), n0=FG.n0, e0=FG.e0, cell=FG.GC)

if __name__ == "__main__":
    main()
