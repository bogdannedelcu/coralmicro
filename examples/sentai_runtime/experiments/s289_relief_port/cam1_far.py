#!/usr/bin/env python3
"""EXP-s289 feasibility: can the forward camera place FAR structure (buildings, 10-40 m away) at all?

Not plane + parallax: corners of the raw cam-1 image are tracked between two frames 0.8-3 m apart (OpenCV
pyramid LK, both ways), each pixel is turned into a world ray with AgentNeon's cam-1 model and the frame's
PX4 pose, and the two rays are intersected (least squares).  Kept: rays that pass within GAP of each other
and meet at an angle above MINANG.  The points are compared with the simulator's plaza scan
(truth_plaza.npz): a point counts as "on structure" when a truth cell within 1.5 m has about its height.
Usage (OpenCV python): cam1_far.py <tag>   -> far_<tag>.npz (n, e, h, range) and a table per range band."""
import json, math, os, sys
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(HERE, "..", "s287_local_map_forgetting"); A2 = os.path.join(S287, "agent2")
tag = sys.argv[1]; sys.path.insert(0, S287); sys.path.insert(0, A2); sys.argv = [sys.argv[0], tag]
import sd_load, m4_cam1_fullcalib as M
M.FAR = 1e9
p = json.load(open(os.path.join(A2, "cam1_fullmodel_s4.json")))["p"]
P, IMG, TH, info = sd_load.load(tag, 0.25, 1)
GAP, MINANG = float(os.environ.get("GAP", "0.25")), math.radians(float(os.environ.get("MINANG", "1.5")))
def rays(pts, q):                                          # world direction (north, east, up) per pixel, down component 1
    un = (pts[:, 0] - 159.5) / 160.0; vn = (pts[:, 1] - 119.5) / 120.0
    n, e, f, ok = M.cam1_ground(p, un, vn, 0.0, 0.0, 1.0, q[7], q[8], q[9])
    return np.stack([n, e, -np.ones(len(n))], 1), ok
out = []
for i in range(0, len(P) - 5, 5):
    if P[i, 10] < 3.5: continue
    j = None
    for k in range(i + 2, min(len(P), i + 60)):
        b = math.hypot(P[k, 1] - P[i, 1], P[k, 2] - P[i, 2])
        if b >= 1.0 and abs(P[k, 10] - P[i, 10]) < 0.5 and abs(P[k, 9] - P[i, 9]) < 0.6: j = k; break
        if b > 3.0: break
    if j is None: continue
    c = cv2.goodFeaturesToTrack(IMG[i], 250, 0.01, 6)
    if c is None: continue
    c = c.reshape(-1, 2).astype(np.float32)
    q1, st, _ = cv2.calcOpticalFlowPyrLK(IMG[i], IMG[j], c, None, winSize=(15, 15), maxLevel=4)
    q0, st2, _ = cv2.calcOpticalFlowPyrLK(IMG[j], IMG[i], q1, None, winSize=(15, 15), maxLevel=4)
    ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.abs(q0 - c).max(axis=1) < 0.4)
    d1, k1 = rays(c[ok], P[i]); d2, k2 = rays(q1[ok], P[j])
    C1 = np.array([P[i, 1], P[i, 2], P[i, 10]]); C2 = np.array([P[j, 1], P[j, 2], P[j, 10]]); w = C2 - C1
    for a, b_, good in zip(d1, d2, k1 & k2):
        if not good: continue
        A = np.array([[a @ a, -(a @ b_)], [a @ b_, -(b_ @ b_)]]); r = np.array([a @ w, b_ @ w])
        if abs(np.linalg.det(A)) < 1e-9: continue
        t1, t2 = np.linalg.solve(A, r)
        if t1 <= 0 or t2 <= 0: continue
        X1 = C1 + t1 * a; X2 = C2 + t2 * b_; gap = np.linalg.norm(X1 - X2)
        ang = math.acos(max(-1.0, min(1.0, (a @ b_) / (np.linalg.norm(a) * np.linalg.norm(b_)))))
        X = 0.5 * (X1 + X2); rng = math.hypot(X[0] - C1[0], X[1] - C1[1])
        if ang < MINANG or gap > GAP * max(1.0, rng / 10.0): continue
        out.append((X[0], X[1], X[2], rng))
O = np.array(out); np.savez_compressed(os.path.join(HERE, "far_%s.npz" % tag), pts=O)
T = np.load(os.path.join(HERE, "truth_plaza.npz")); TH_ = T["h"]; tn0, te0, c_ = float(T["n0"]), float(T["e0"]), float(T["cell"])
gi = np.floor((O[:, 0] - tn0) / c_).astype(int); gj = np.floor((O[:, 1] - te0) / c_).astype(int)
inside = (gi >= 3) & (gi < TH_.shape[0] - 3) & (gj >= 3) & (gj < TH_.shape[1] - 3)
print("%s: %d points triangulated, %d inside the plaza scan" % (tag, len(O), inside.sum()))
for lo, hi in ((0, 6), (6, 12), (12, 20), (20, 40)):
    m = inside & (O[:, 3] >= lo) & (O[:, 3] < hi)
    if m.sum() < 10: print("  range %2d-%2d m: %d points" % (lo, hi, m.sum())); continue
    h = O[m, 2]; tl = np.array([np.nanmax(TH_[a - 3:a + 4, b - 3:b + 4]) for a, b in zip(gi[m], gj[m])]); tc = TH_[gi[m], gj[m]]
    high = h > 1.5; low = h < 0.5
    print("  range %2d-%2d m: %5d points | est. height median %.2f m | est. > 1.5 m: %4d, of them %.0f %% have a truth cell >= 1.5 m within 1.5 m | est. < 0.5 m: %4d, of them %.0f %% on truth ground (< 0.5 m)" % (
        lo, hi, m.sum(), np.median(h), high.sum(), 100.0 * (tl[high] >= 1.5).mean() if high.sum() else 0, low.sum(), 100.0 * (np.nan_to_num(tc[low], nan=9) < 0.5).mean() if low.sum() else 0))
