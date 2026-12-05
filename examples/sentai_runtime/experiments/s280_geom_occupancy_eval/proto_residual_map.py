#!/usr/bin/env python3
"""EXP-s280 step 11: prototype of the proposed 0.5 m layer (host, numpy/OpenCV), scored like the C++ map.

For pairs of cam0 frames 0.6-1.6 m apart: register the ground from the images (pose + tilt as first guess,
then phase correlation), compute a dense residual, project every pixel to its 0.5 m ground cell with the
pinhole model and accumulate the evidence over all pairs.  Cell-level ROC AUC against the AirSim truth
(0.5 = chance), by distance from the flight path, for: motion residual, one-frame texture, and both.
"""
import math, os, sys
import cv2
import numpy as np

TAG = sys.argv[1] if len(sys.argv) > 1 else "d1"
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402

KU, KV, PXR = 0.5607, 0.4205, 71.34
z = np.load(f"dense_{TAG}.npz", allow_pickle=True)
P = z["pose"].astype(float); c0 = z["c0"].astype(np.float32); n = len(P)
win = cv2.createHanningWindow((80, 60), cv2.CV_32F)
hp = lambda a, s=3.0: a - cv2.GaussianBlur(a, (0, 0), s)
u, v = np.meshgrid(np.arange(80), np.arange(60))
un, vn = (u - 39.5) / 40.0, (v - 29.5) / 30.0
inside = (un ** 2 + vn ** 2) < 0.9


def auc(y, s):
    o = np.argsort(s); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)


acc = {}        # cell -> [sum motion, sum texture, count]
pairs = 0; reg_err = []
for i in range(n):
    for j in range(i + 1, min(i + 10, n)):
        b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
        if not (0.6 <= b <= 1.6) or abs(P[j, 12] - P[i, 12]) > 0.12 or abs(P[j, 9] - P[i, 9]) > 0.03: continue
        alt, yaw = P[i, 12], P[i, 9]
        dn, de = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]
        df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
        px = 40 / KU * df / alt + PXR * (P[j, 8] - P[i, 8]); py = 30 / KV * dr / alt - PXR * (P[j, 7] - P[i, 7])
        A, B = c0[i], c0[j]
        M = np.float32([[1, 0, -px], [0, 1, -py]])           # bring B onto A with the pose guess
        Bw = cv2.warpAffine(B, M, (80, 60), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        (sx, sy), r = cv2.phaseCorrelate(hp(A, 6), hp(Bw, 6), win)
        if math.hypot(sx, sy) > 8: continue
        reg_err.append(math.hypot(sx, sy))
        M = np.float32([[1, 0, -(px + sx)], [0, 1, -(py + sy)]])
        Bw = cv2.warpAffine(B, M, (80, 60), flags=cv2.INTER_LINEAR, borderValue=-1)
        ok = inside & (cv2.erode((Bw >= 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0)
        a_h, b_h = hp(A), hp(Bw)
        res = cv2.blur(np.abs(a_h - b_h), (3, 3)); tex = cv2.blur(np.abs(a_h), (3, 3))
        res = res / (np.median(res[ok]) + 1e-3); tex = tex / (np.median(tex[ok]) + 1e-3)
        fwd, rgt = -KU * un * alt, -KV * vn * alt
        wn = P[i, 1] + fwd * math.cos(yaw) - rgt * math.sin(yaw); we = P[i, 2] + fwd * math.sin(yaw) + rgt * math.cos(yaw)
        ca, cb = np.floor(wn / 0.5).astype(int), np.floor(we / 0.5).astype(int)
        for a_, b_, m_, t_ in zip(ca[ok], cb[ok], res[ok], tex[ok]):
            e = acc.setdefault((int(a_), int(b_)), [0.0, 0.0, 0]); e[0] += m_; e[1] += t_; e[2] += 1
        pairs += 1

occ, free, drone = E.build_gt(0)
print(f"pairs used {pairs}, median image correction to the pose guess {np.median(reg_err):.2f} px (90th pct {np.percentile(reg_err, 90):.2f})")
cells = [c for c in acc if acc[c][2] >= 8 and (c in occ or c in free)]
y = np.array([c in occ for c in cells]); mo = np.array([acc[c][0] / acc[c][2] for c in cells]); te = np.array([acc[c][1] / acc[c][2] for c in cells])
dist = np.array([np.min(np.hypot(*(drone - (np.array(c) + 0.5) * 0.5).T)) for c in cells])
path = P[:, 1:3]
dpath = np.array([np.min(np.hypot(*(path - (np.array(c) + 0.5) * 0.5).T)) for c in cells])
print("band (distance from flight path) | cells | occupied % | AUC motion | AUC texture | AUC motion - texture ratio")
for lo, hi in ((0, 99), (0, 2), (2, 4), (4, 99)):
    k = (dpath >= lo) & (dpath < hi)
    if k.sum() < 20 or y[k].sum() < 5: continue
    print(f"  {lo}-{hi} m | {k.sum():4d} | {100*y[k].mean():4.1f} | {auc(y[k], mo[k]):.3f} | {auc(y[k], te[k]):.3f} | {auc(y[k], mo[k] / (te[k] + 0.3)):.3f}")
np.save(f"proto_{TAG}_cells.npy", np.array([(c[0], c[1], int(c in occ), acc[c][0] / acc[c][2], acc[c][1] / acc[c][2]) for c in cells]))
