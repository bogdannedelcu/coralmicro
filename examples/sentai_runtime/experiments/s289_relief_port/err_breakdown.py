#!/usr/bin/env python3
"""EXP-s289: where a height map is wrong, for the landing use.  Per grid: AUC over all cells, AUC without the
free cells that touch a true obstacle (a flag there costs no landing space), missed obstacle cells by true
height, false flags by distance to the nearest obstacle, and the landing test: of the 2 x 2 m squares the
map calls free (all cells seen, all below THR), how many hold a true obstacle.
Usage (OpenCV python): err_breakdown.py <tag> <grid.npz> [thr=0.4]"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import truth_aligned as TA, score_grid as SG
tag, path = sys.argv[1], sys.argv[2]; THR = float(sys.argv[3]) if len(sys.argv) > 3 else 0.4
z = np.load(path); h = z["h"].astype(float); n0, e0 = float(z["n0"]), float(z["e0"])
occ, free, top, flip = TA.consolidated(tag, True)
M = {}
for cell in list(occ) + list(free):
    a = int(round((cell[0] * 0.5 - n0) / 0.5)); b = int(round((cell[1] * 0.5 - e0) / 0.5))
    if 0 <= a < h.shape[0] and 0 <= b < h.shape[1] and np.isfinite(h[a, b]): M[cell] = h[a, b]
C = list(M); Y = np.array([c in occ for c in C]); S = np.array([M[c] for c in C]); HT = np.array([top[c] for c in C])
dist = np.array([min([max(abs(a), abs(b)) for a in range(-3, 4) for b in range(-3, 4) if (c[0] + a, c[1] + b) in occ] or [9]) for c in C])
print("%s: %d cells, %d obstacle | AUC %.3f | AUC without free cells touching an obstacle %.3f" % (os.path.basename(path), len(C), Y.sum(), SG.auc(Y, S), SG.auc(Y[Y | (dist > 1)], S[Y | (dist > 1)])))
for lo, hi in ((0.0, 0.8), (0.8, 1.4), (1.4, 2.2), (2.2, 99)):
    m = Y & (HT >= lo) & (HT < hi)
    if m.sum(): print("  obstacles %.1f-%.1f m: %3d cells, found %3.0f %% (map median %.2f m)" % (lo, hi, m.sum(), 100 * (S[m] >= THR).mean(), np.median(S[m])))
for d in (1, 2, 3, 9):
    m = ~Y & (dist == d)
    if m.sum(): print("  free cells %s cell(s) from an obstacle: %4d, flagged %4.1f %%" % (str(d) if d < 9 else "> 3", m.sum(), 100 * (S[m] >= THR).mean()))
known = set(occ) | set(free)
for k in (2, 3, 4):                                         # squares of k x k cells
    sq = bad = tsq = hit = 0
    for c in C:
        blk = [(c[0] + a, c[1] + b) for a in range(k) for b in range(k)]
        if not all(q in known for q in blk): continue
        tfree = not any(q in occ for q in blk); mfree = all(q in M and M[q] < THR for q in blk)
        tsq += tfree; sq += mfree; bad += mfree and not tfree; hit += mfree and tfree
    print("  landing squares %.1f m: truly free %4d, map calls free %4d: %4d right (%.0f %% of the truly free), %d with an obstacle inside (%.1f %% of the calls)" % (k * 0.5, tsq, sq, hit, 100.0 * hit / max(1, tsq), bad, 100.0 * bad / max(1, sq)))
