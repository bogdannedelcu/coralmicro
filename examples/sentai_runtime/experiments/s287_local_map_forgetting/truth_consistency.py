#!/usr/bin/env python3
"""EXP-s287: are the truth snapshots consistent with each other?  (Static scene on this rig.)
For every pair of snapshots that overlap, the obstacle points (>= 0.5 m above ground) are rasterised at
0.1 m and the shift that best aligns the two rasters is searched within +-1.5 m.
A shift that grows with the distance between the two drone positions means a scale / geometry error in
the truth projection; a constant shift means a pose error; no shift means the truth is consistent.
Usage: truth_consistency.py <tag>"""
import glob, os, sys
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s280_geom_occupancy_eval")); sys.path.insert(0, HERE)
os.environ["DENSE"] = sys.argv[1]
import eval_occupancy as E
V = []
for fn in sorted(glob.glob(os.path.join(HERE, "dense_%s_gt_[0-9]*.npz" % sys.argv[1])), key=lambda f: int(f.split("_")[-1][:-4])):
    g = np.load(fn); pos = np.asarray(g["bot_pos"], float)
    n, e, h = E.depth_points(g["bot_dep"], pos, g["bot_q"], np.ravel(g["bot_fov"])[0]); h = h - float(np.median(h))
    q = np.asarray(g["bot_q"], float).ravel()
    V.append((pos, n[h >= 0.5], e[h >= 0.5], n, e, q, g["bot_dep"].shape, float(np.ravel(g["bot_fov"])[0])))
print("snapshots: %d; depth image %s, fov %.1f; first camera position %s, quaternion %s" % (len(V), V[0][6], V[0][7], np.round(V[0][0], 2), np.round(V[0][5], 3)))
R = 0.1; rows = []
for i in range(len(V)):
    for j in range(i + 1, len(V)):
        pi, ni, ei, an, ae = V[i][:5]; pj, nj, ej, bn, be = V[j][:5]
        lo_n, hi_n = max(an.min(), bn.min()), min(an.max(), bn.max()); lo_e, hi_e = max(ae.min(), be.min()), min(ae.max(), be.max())
        if hi_n - lo_n < 4 or hi_e - lo_e < 4: continue
        def ras(n, e):
            m = (n > lo_n) & (n < hi_n) & (e > lo_e) & (e < hi_e)
            a = np.zeros((int((hi_n - lo_n) / R) + 1, int((hi_e - lo_e) / R) + 1), np.float32)
            np.add.at(a, (((n[m] - lo_n) / R).astype(int), ((e[m] - lo_e) / R).astype(int)), 1); return cv2.GaussianBlur(np.minimum(a, 1), (0, 0), 1.5)
        A, B = ras(ni, ei), ras(nj, ej)
        if A.sum() < 30 or B.sum() < 30: continue
        K = 15; Ap = cv2.copyMakeBorder(A, K, K, K, K, cv2.BORDER_CONSTANT)
        c = cv2.matchTemplate(Ap, B, cv2.TM_CCORR_NORMED); _, mx, _, loc = cv2.minMaxLoc(c)
        dn, de = (loc[1] - K) * R, (loc[0] - K) * R            # shift of j's obstacles needed to land on i's
        rows.append((i, j, pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2], dn, de, mx, c[K, K]))
rows = np.array(rows)
print(" i  j | camera moved N, E, down (m) | obstacle shift N, E (m) | match at best shift / at zero shift")
for r in rows[:40]: print("%2d %2d | %+5.1f %+5.1f %+5.1f | %+5.1f %+5.1f | %.2f / %.2f" % tuple(r))
good = rows[rows[:, 7] > 0.5]
if len(good) > 3:
    for name, a, b in (("N", good[:, 2], good[:, 5]), ("E", good[:, 3], good[:, 6])):
        k = np.polyfit(a, b, 1); print("shift %s = %+.3f x camera move %s %+.2f m   (correlation %.2f, %d pairs)" % (name, k[0], name, k[1], np.corrcoef(a, b)[0, 1], len(good)))
    print("median |shift| %.2f m; pairs with |shift| >= 0.3 m: %d of %d" % (np.median(np.hypot(good[:, 5], good[:, 6])), (np.hypot(good[:, 5], good[:, 6]) >= 0.3).sum(), len(good)))
