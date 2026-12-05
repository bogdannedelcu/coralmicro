#!/usr/bin/env python3
"""EXP-s280 step 12: prototype with height from parallax (host).

As proto_residual_map.py, plus a plane sweep: after the ground is registered, every pixel of A is matched in B
at the extra shift an object of height h would have (h/(alt-h) times the baseline), h in a short list.  The
best h places the pixel at its true ground position ((alt-h)/alt of the ray) and votes "obstacle" for that
cell with a confidence; pixels that match best on the ground vote "flat".  Cell score = obstacle votes /
all votes.  Cell-level ROC AUC against AirSim truth by distance from the flight path.
"""
import math, os, sys
import cv2
import numpy as np

TAG = sys.argv[1] if len(sys.argv) > 1 else "d1"
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402

KU, KV, PXR = 0.5607, 0.4205, 71.34
HS = [0.0, 0.4, 0.8, 1.2, 1.6, 2.0, 2.6]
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


def warp(B, dx, dy):
    return cv2.warpAffine(B, np.float32([[1, 0, -dx], [0, 1, -dy]]), (80, 60), flags=cv2.INTER_LINEAR, borderValue=-1)


acc = {}     # cell -> [obstacle votes, flat votes, sum height*vote]
pairs = 0
for i in range(n):
    for j in range(i + 1, min(i + 12, n)):
        b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
        if not (0.7 <= b <= 2.0) or abs(P[j, 12] - P[i, 12]) > 0.12 or abs(P[j, 9] - P[i, 9]) > 0.03: continue
        alt, yaw = P[i, 12], P[i, 9]
        dn, de = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]
        df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
        ax, ay = PXR * (P[j, 8] - P[i, 8]), -PXR * (P[j, 7] - P[i, 7])
        tx, ty = 40 / KU * df / alt, 30 / KV * dr / alt
        A, B = c0[i], c0[j]
        Bw = cv2.warpAffine(B, np.float32([[1, 0, -(tx + ax)], [0, 1, -(ty + ay)]]), (80, 60), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        (sx, sy), _ = cv2.phaseCorrelate(hp(A, 6), hp(Bw, 6), win)
        if math.hypot(sx, sy) > 8: continue
        gx, gy = tx + ax + sx, ty + ay + sy                 # registered ground shift
        bx, by = gx - ax, gy - ay                           # translation part = baseline in px
        if math.hypot(bx, by) < 5: continue
        a_h = hp(A); tex = cv2.blur(np.abs(a_h), (5, 5))
        costs = []; valid = inside.copy()
        for h in HS:
            al = h / (alt - h)
            Bh = warp(B, gx + al * bx, gy + al * by)
            valid &= cv2.erode((Bh >= 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
            costs.append(cv2.blur(np.abs(a_h - hp(Bh)), (5, 5)))
        C = np.stack(costs); k = np.argmin(C, 0); cmin = np.min(C, 0); c0g = C[0]
        hbest = np.array(HS)[k]
        conf = np.clip((c0g - cmin) / (c0g + 2.0), 0, 1) * np.clip(tex / (np.median(tex[valid]) + 1e-3), 0, 2)
        obst = valid & (hbest >= 0.8) & (conf > 0.25)
        flat = valid & ~obst
        scale = (alt - hbest) / alt
        fwd, rgt = -KU * un * alt * scale, -KV * vn * alt * scale
        wn = P[i, 1] + fwd * math.cos(yaw) - rgt * math.sin(yaw); we = P[i, 2] + fwd * math.sin(yaw) + rgt * math.cos(yaw)
        ca, cb = np.floor(wn / 0.5).astype(int), np.floor(we / 0.5).astype(int)
        for a_, b_, o_, w_, h_ in zip(ca[valid], cb[valid], obst[valid], conf[valid], hbest[valid]):
            e = acc.setdefault((int(a_), int(b_)), [0.0, 0.0, 0.0])
            if o_: e[0] += w_; e[2] += w_ * h_
            else: e[1] += 1.0
        pairs += 1

occ, free, drone = E.build_gt(0)
cells = [c for c in acc if acc[c][0] + acc[c][1] >= 6 and (c in occ or c in free)]
y = np.array([c in occ for c in cells]); sc = np.array([acc[c][0] / (acc[c][0] + 0.25 * acc[c][1] + 1.0) for c in cells])
path = P[:, 1:3]; dpath = np.array([np.min(np.hypot(*(path - (np.array(c) + 0.5) * 0.5).T)) for c in cells])
print(f"pairs used {pairs}; cells scored {len(cells)}")
print("band | cells | occupied % | AUC | precision / false-pos at recall 46 % | at recall 70 %")
for lo, hi in ((0, 99), (0, 2), (0, 3), (2, 4), (3, 6)):
    kk = (dpath >= lo) & (dpath < hi)
    if kk.sum() < 20 or y[kk].sum() < 5: continue
    out = []
    for rec in (0.46, 0.70):
        thr = np.quantile(sc[kk][y[kk]], 1 - rec); pr = sc[kk] >= thr
        out.append("%2.0f %% / %2.0f %%" % (100 * (pr & y[kk]).sum() / max(1, pr.sum()), 100 * (pr & ~y[kk]).sum() / max(1, (~y[kk]).sum())))
    print(f"  {lo}-{hi} m | {kk.sum():4d} | {100*y[kk].mean():4.1f} | {auc(y[kk], sc[kk]):.3f} | {out[0]} | {out[1]}")
hh = [(acc[c][2] / acc[c][0], occ[c]) for c in cells if c in occ and acc[c][0] > 2]
if hh: print("height on occupied cells with votes (n=%d): median |est - truth| = %.2f m" % (len(hh), np.median([abs(a - b) for a, b in hh])))
np.save(f"protoh_{TAG}_cells.npy", np.array([(c[0], c[1], int(c in occ), s_) for c, s_ in zip(cells, sc)]))
