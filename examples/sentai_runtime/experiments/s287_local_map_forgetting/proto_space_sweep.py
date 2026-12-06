#!/usr/bin/env python3
"""EXP-s287 step 3 prototype (host): multi-view space sweep on the 0.5 m grid.

s280/proto_height_map.py decided a height per pixel per PAIR (argmin over 7 hypotheses) and voted; it scored
below the plain residual.  Here nothing is decided per pair: for every pair, pixel and height hypothesis h the
matching gain  g_h = cost(ground) - cost(h)  is accumulated in the cell where the pixel would stand if it
were h high ((alt-h)/alt of the ray), layer h.  The cell score is the best mean gain over h >= H_MIN, i.e. the
evidence of many pairs is summed before any decision (Collins 1996 space sweep; Forster 2015 fuses 6-10
frames per depth map).  Same pairs, registration and scoring as proto_height_map.py, so the numbers compare.
Usage: proto_space_sweep.py <tag>     AirSim truth, offline only."""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S280 = os.path.join(HERE, "..", "s280_geom_occupancy_eval")
sys.path.insert(0, S280); os.chdir(S280)
TAG = sys.argv[1] if len(sys.argv) > 1 else "d2"
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402

KU, KV, PXR = 0.5607, 0.4205, 71.34
HS = np.array([0.0, 0.4, 0.8, 1.2, 1.6, 2.0, 2.6]); H_MIN = 0.8
z = np.load(f"dense_{TAG}.npz", allow_pickle=True)
P = z["pose"].astype(float); c0 = z["c0"].astype(np.float32); n = len(P)
win = cv2.createHanningWindow((80, 60), cv2.CV_32F)
hp = lambda a, s=3.0: a - cv2.GaussianBlur(a, (0, 0), s)
u, v = np.meshgrid(np.arange(80), np.arange(60)); un, vn = (u - 39.5) / 40.0, (v - 29.5) / 30.0
inside = (un ** 2 + vn ** 2) < 0.9
G = 400; OFF = G // 2                                   # grid of cells around the first pose
o_n, o_e = int(np.floor(P[0, 1] / 0.5)), int(np.floor(P[0, 2] / 0.5))
gain = np.zeros((len(HS), G, G)); wsum = np.zeros((len(HS), G, G)); res = np.zeros((G, G)); resn = np.zeros((G, G))

def auc(y, s):
    o = np.argsort(s); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)
def warp(B, dx, dy):
    return cv2.warpAffine(B, np.float32([[1, 0, -dx], [0, 1, -dy]]), (80, 60), flags=cv2.INTER_LINEAR, borderValue=-1)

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
        gx, gy = tx + ax + sx, ty + ay + sy; bx, by = gx - ax, gy - ay
        if math.hypot(bx, by) < 5: continue
        a_h = hp(A); costs = []; valid = inside.copy()
        for h in HS:
            al = h / (alt - h); Bh = warp(B, gx + al * bx, gy + al * by)
            valid &= cv2.erode((Bh >= 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
            costs.append(cv2.blur(np.abs(a_h - hp(Bh)), (5, 5)))
        C = np.stack(costs); med = np.median(C[0][valid]) + 0.5
        for k, h in enumerate(HS):
            sc = (alt - h) / alt
            fwd, rgt = -KU * un * alt * sc, -KV * vn * alt * sc
            wn = P[i, 1] + fwd * math.cos(yaw) - rgt * math.sin(yaw); we = P[i, 2] + fwd * math.sin(yaw) + rgt * math.cos(yaw)
            ca = np.floor(wn / 0.5).astype(int) - o_n + OFF; cb = np.floor(we / 0.5).astype(int) - o_e + OFF
            m = valid & (ca >= 0) & (ca < G) & (cb >= 0) & (cb < G)
            np.add.at(gain[k], (ca[m], cb[m]), ((C[0] - C[k]) / med)[m]); np.add.at(wsum[k], (ca[m], cb[m]), 1.0)
            if k == 0: np.add.at(res, (ca[m], cb[m]), (C[0] / med)[m]); np.add.at(resn, (ca[m], cb[m]), 1.0)
        pairs += 1

occ, free, drone = E.build_gt(0)
mg = np.where(wsum >= 24, gain / np.maximum(wsum, 1), -9.0)
hi = HS >= H_MIN
s_sweep = mg[hi].max(0); h_best = HS[hi][mg[hi].argmax(0)]
s_res = res / np.maximum(resn, 1)
cells = [(a, b) for a in range(G) for b in range(G) if resn[a, b] >= 24 and s_sweep[a, b] > -8 and ((a - OFF + o_n, b - OFF + o_e) in occ or (a - OFF + o_n, b - OFF + o_e) in free)]
wc = [(a - OFF + o_n, b - OFF + o_e) for a, b in cells]
y = np.array([c in occ for c in wc]); idx = tuple(np.array(cells).T)
path = P[:, 1:3]; dpath = np.array([np.min(np.hypot(*(path - (np.array(c) + 0.5) * 0.5).T)) for c in wc])
print(f"{TAG}: pairs {pairs}, cells scored {len(cells)}")
for name, sc in (("residual at ground (as today)", s_res[idx]), ("space sweep, best gain h>=%.1f" % H_MIN, s_sweep[idx]),
                 ("sum of both (z-scored)", (s_res[idx] - s_res[idx].mean()) / s_res[idx].std() + (s_sweep[idx] - s_sweep[idx].mean()) / s_sweep[idx].std())):
    row = []
    for lo, hi_ in ((0, 2), (2, 4), (3, 6)):
        kk = (dpath >= lo) & (dpath < hi_)
        if kk.sum() < 20 or y[kk].sum() < 5: row.append("   -  "); continue
        thr = np.quantile(sc[kk][y[kk]], 1 - 0.46); pr = sc[kk] >= thr
        row.append("AUC %.3f prec %2.0f %% fp %2.0f %%" % (auc(y[kk], sc[kk]), 100 * (pr & y[kk]).sum() / max(1, pr.sum()), 100 * (pr & ~y[kk]).sum() / max(1, (~y[kk]).sum())))
    print("  %-32s | 0-2 m: %s | 2-4 m: %s | 3-6 m: %s" % (name, *row))
hh = [abs(h_best[a, b] - occ[c]) for (a, b), c in zip(cells, wc) if c in occ and s_sweep[a, b] > 0.15]
if hh: print("  height on occupied cells with gain > 0.15 (n=%d): median |est - truth| %.2f m" % (len(hh), np.median(hh)))
