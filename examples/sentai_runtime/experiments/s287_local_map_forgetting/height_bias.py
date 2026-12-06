#!/usr/bin/env python3
"""EXP-s287: is the 'heights 0.5 m low' figure of score_grid.py a geometric error or a statistics mismatch?
score_grid.py compares the 85th percentile of the points in a 0.5 m cell with the HIGHEST truth point of the
cell (top of the head).  Here each reconstructed point is compared with the truth surface at its own place:
truth height = highest truth point in the 0.1 m cell of the point (and within one cell around it).
Usage: height_bias.py <tag> <points npz> [...]   (points: N, E, h in the first three columns)"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TAG = sys.argv[1]; C = 0.1
T = np.load(os.path.join(HERE, "truth_points_%s.npz" % TAG)); tn, te, th = T["n"], T["e"], T["h"]
a0, b0 = np.floor(tn.min() / C), np.floor(te.min() / C); A = (np.floor(tn / C) - a0).astype(int); B = (np.floor(te / C) - b0).astype(int)
top = np.full((A.max() + 3, B.max() + 3), np.nan); o = np.argsort(th); top[A[o] + 1, B[o] + 1] = th[o]          # last write = highest
for p in sys.argv[2:]:
    X = np.load(os.path.join(HERE, p))["pts"]; a = (np.floor(X[:, 0] / C) - a0).astype(int) + 1; b = (np.floor(X[:, 1] / C) - b0).astype(int) + 1
    ok = (a >= 1) & (a < top.shape[0] - 1) & (b >= 1) & (b < top.shape[1] - 1); X = X[ok]; a = a[ok]; b = b[ok]
    here = top[a, b]; near = np.nanmax(np.stack([top[a + i, b + j] for i in (-1, 0, 1) for j in (-1, 0, 1)]), 0); h = X[:, 2]; k = np.isfinite(here)
    print("%s: %d points with truth under them" % (p, k.sum()))
    g = k & (here < 0.2) & (near < 0.2); print("  truth says ground (and around): %5d points, estimate median %+.2f m, 10th %+.2f, 90th %+.2f" % (g.sum(), np.median(h[g]), *np.quantile(h[g], [0.1, 0.9])))
    for lo, hi in ((0.4, 0.8), (0.8, 1.2), (1.2, 1.6), (1.6, 2.2)):
        m = k & (here >= lo) & (here < hi)
        if m.sum() >= 20: print("  truth %.1f-%.1f m: %5d points, truth median %.2f, estimate median %.2f (ratio %.2f), estimate 25th %.2f, 75th %.2f; estimated below 0.3 m: %2.0f %%" %
                                (lo, hi, m.sum(), np.median(here[m]), np.median(h[m]), np.median(h[m]) / np.median(here[m]), *np.quantile(h[m], [0.25, 0.75]), 100 * (h[m] < 0.3).mean()))
    m = k & (h >= 0.8); print("  estimate >= 0.8 m: %d points; truth under them median %.2f m, truth within 0.1 m around %.2f m; truth says ground around: %.0f %%" % (m.sum(), np.median(here[m]), np.nanmedian(near[m]), 100 * (near[m] < 0.2).mean()))
