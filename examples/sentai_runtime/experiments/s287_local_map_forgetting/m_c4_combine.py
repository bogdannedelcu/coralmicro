#!/usr/bin/env python3
"""EXP-s287: one height grid from the plane + parallax points of both cameras (m_c3_ground.py).
Variants: union (all points together), fill (nadir cells where the nadir camera has points, forward elsewhere),
fwd08 (union, forward points count only as 'obstacle' evidence above 0.8 m, else as ground).
Usage: m_c4_combine.py <tag> <nadir points npz> <forward points npz>"""
import math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TAG = sys.argv[1]
A = np.load(sys.argv[2])["pts"][:, :3]; B = np.load(sys.argv[3])["pts"][:, :3]; c = 0.5; Q = 0.85
allp = np.vstack([A, B]); n0 = math.floor(allp[:, 0].min() / c) * c - 1; e0 = math.floor(allp[:, 1].min() / c) * c - 1
GN = int((allp[:, 0].max() - n0) / c) + 3; GE = int((allp[:, 1].max() - e0) / c) + 3

def cells(p):
    d = {}
    for N, E, h in p: d.setdefault((int(round((N - n0) / c - 0.5)), int(round((E - e0) / c - 0.5))), []).append(h)
    return d

def grid(d, name):
    h = np.full((GN, GE), np.nan)
    for (a, b), v in d.items():
        if len(v) >= 2: h[a, b] = np.quantile(v, Q)
    np.savez_compressed(os.path.join(HERE, "grid_%s_both_%s.npz" % (TAG, name)), h=h, n0=n0, e0=e0, cell=c); return int(np.isfinite(h).sum())

ca, cb = cells(A), cells(B)
print("nadir points %d in %d cells; forward points %d in %d cells; cells only the forward camera has: %d" % (len(A), len(ca), len(B), len(cb), len(set(cb) - set(ca))))
print("union:", grid(cells(allp), "union"), "cells")
d = dict(ca); d.update({k: v for k, v in cb.items() if k not in ca or len(ca[k]) < 2}); print("fill:", grid(d, "fill"), "cells")
B2 = B.copy(); B2[B2[:, 2] < 0.8, 2] = 0.0; print("fwd08:", grid(cells(np.vstack([A, B2])), "fwd08"), "cells")
d = {k: v for k, v in cb.items() if k not in ca or len(ca[k]) < 2}; print("forward-only cells:", grid(d, "fwdonly"), "cells")
