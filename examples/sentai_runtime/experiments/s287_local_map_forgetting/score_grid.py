#!/usr/bin/env python3
"""EXP-s287: one scorer for every 3D method tried on the host.
Input: a height grid file <name>.npz with  h (GN x GE, metres above ground, NaN = no estimate), n0, e0 (world
coordinates of the grid corner, north / east), cell (m), and optionally conf (same shape).
Truth: aligned snapshots of the static scene (truth_aligned.py), 0.5 m cells.
A 0.5 m truth cell takes the highest estimate of the grid cells inside it (at least half of them present).
Usage: score_grid.py <tag> <name.npz> [<name2.npz> ...]     (~/.colosseum_venv/bin/python)"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import truth_aligned as TA

def auc(y, s):
    o = np.argsort(s + 1e-7 * np.random.RandomState(0).rand(len(s))); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1); n1 = y.sum()
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * (len(y) - n1))

def score(tag, path):
    HEIGHT = 'residual' not in path
    z = np.load(path); h = z["h"].astype(float); n0, e0, c = float(z["n0"]), float(z["e0"]), float(z["cell"]); k = max(1, int(round(0.5 / c)))
    occ, free, top, flip = TA.consolidated(tag, True); rows = []
    for cell in list(occ) + list(free):
        a = int(round((cell[0] * 0.5 - n0) / c)); b = int(round((cell[1] * 0.5 - e0) / c))
        if a < 0 or b < 0 or a + k > h.shape[0] or b + k > h.shape[1]: continue
        v = h[a:a + k, b:b + k]; ok = np.isfinite(v)
        if ok.sum() * 2 < k * k: continue
        rows.append((cell in occ, float(np.nanmax(v)), top[cell], cell))
    if len(rows) < 30: return "%-26s too few cells (%d)" % (os.path.basename(path), len(rows))
    Y = np.array([r[0] for r in rows]); S = np.array([r[1] for r in rows]); HT = np.array([r[2] for r in rows]); C = [r[3] for r in rows]
    near = np.array([any((c[0] + a, c[1] + b) in occ for a in (-1, 0, 1) for b in (-1, 0, 1)) for c in C])   # touches a true obstacle
    out = "%-26s cells %4d (%2.0f %%) | AUC %.3f | found at 20/10/5 %% false: %2.0f/%2.0f/%2.0f %%" % ((os.path.basename(path)[:-4], len(Y), 100 * len(Y) / (len(occ) + len(free)), auc(Y, S)) +
          tuple(100 * (S[Y] > np.quantile(S[~Y], q)).mean() for q in (0.80, 0.90, 0.95)))
    if not HEIGHT: return out
    far = ~Y & ~near
    for thr in (0.4, 0.8):
        out += " | >= %.1f m: found %2.0f %%, false %4.1f %% (away from obstacles %4.1f %%)" % (thr, 100 * (S[Y] >= thr).mean(), 100 * (S[~Y] >= thr).mean(), 100 * (S[far] >= thr).mean())
    hit = Y & (S >= 0.4)
    return out + " | height error %+.2f m" % (np.median(S[hit] - HT[hit]) if hit.sum() else float("nan"))

if __name__ == "__main__":
    for p in sys.argv[2:]: print(score(sys.argv[1], p))
