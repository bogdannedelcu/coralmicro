#!/usr/bin/env python3
"""EXP-s287: does resolution lift the scores?  The residual and the multi-view space sweep of
proto_space_sweep.py, run on the SAME frames of a 320x240 capture (capture_hi.py) reduced to 80x60, 160x120
and 320x240 by area averaging.  cam0 only, pairs with fixed yaw and altitude (legs A and circle B).
Truth = union of the nadir depth snapshots (as s280).  AUC per distance band from the path.
Usage: proto_res_sweep.py <tag> [cell_m=0.5]      run with ~/.colosseum_venv/bin/python (OpenCV)."""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S280 = os.path.join(HERE, "..", "s280_geom_occupancy_eval")
sys.path.insert(0, S280)
TAG = sys.argv[1]; CELL = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402
E.HERE = HERE; E.DENSE = TAG; E.CELL = CELL
KU, KV, PXR80 = 0.5607, 0.4205, 71.34
HS = np.array([0.0, 0.4, 0.8, 1.2, 1.6, 2.0, 2.6]); H_MIN = 0.8
z = np.load(os.path.join(HERE, "hi_%s.npz" % TAG), allow_pickle=True)
P = z["pose0"].astype(float); IMG = z["img0"]; n = len(P); ALT = P[:, 10]

def auc(y, s):
    o = np.argsort(s); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)

pairs_idx = []
for i in range(0, n, 2):
    for j in (i + 3, i + 5, i + 8):
        if j >= n: continue
        b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
        if not (0.7 <= b <= 2.0) or abs(ALT[j] - ALT[i]) > 0.12 or abs(P[j, 9] - P[i, 9]) > 0.03 or not (6.5 < ALT[i] < 8.5): continue
        pairs_idx.append((i, j))
occ, free, _ = E.build_gt(0)
print("%s: %d cam0 frames, %d pairs, truth cells occ %d free %d (cell %.2f m)" % (TAG, n, len(pairs_idx), len(occ), len(free), CELL))

def run(R):
    W, H = 80 * R, 60 * R; PXR = PXR80 * R; k5 = (5, 5)
    red = lambda a: a.reshape(H, 240 // H, W, 320 // W).mean((1, 3)).astype(np.float32)
    win = cv2.createHanningWindow((W, H), cv2.CV_32F)
    hp = lambda a, s=3.0: a - cv2.GaussianBlur(a, (0, 0), s)
    u, v = np.meshgrid(np.arange(W), np.arange(H)); un, vn = (u - (W - 1) / 2) / (W / 2), (v - (H - 1) / 2) / (H / 2)
    inside = (un ** 2 + vn ** 2) < 0.9
    warp = lambda B, dx, dy: cv2.warpAffine(B, np.float32([[1, 0, -dx], [0, 1, -dy]]), (W, H), flags=cv2.INTER_LINEAR, borderValue=-1)
    G = int(200 / CELL); OFF = G // 2
    o_n, o_e = int(np.floor(P[0, 1] / CELL)), int(np.floor(P[0, 2] / CELL))
    gain = np.zeros((len(HS), G * G)); wsum = np.zeros((len(HS), G * G)); res = np.zeros(G * G); resn = np.zeros(G * G); used = 0; corr = []
    for i, j in pairs_idx:
        alt, yaw = ALT[i], P[i, 9]
        dn, de = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]
        df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
        ax, ay = PXR * (P[j, 8] - P[i, 8]), -PXR * (P[j, 7] - P[i, 7])
        tx, ty = (W / 2) / KU * df / alt, (H / 2) / KV * dr / alt
        A, B = red(IMG[i]), red(IMG[j])
        Bw = cv2.warpAffine(B, np.float32([[1, 0, -(tx + ax)], [0, 1, -(ty + ay)]]), (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        (sx, sy), _ = cv2.phaseCorrelate(hp(A, 6 * R), hp(Bw, 6 * R), win)
        if math.hypot(sx, sy) > 8 * R: continue
        corr.append(math.hypot(sx, sy) / R)
        gx, gy = tx + ax + sx, ty + ay + sy; bx, by = gx - ax, gy - ay
        if math.hypot(bx, by) < 5 * R: continue
        a_h = hp(A); costs = []; valid = inside.copy()
        for h in HS:
            al = h / (alt - h); Bh = warp(B, gx + al * bx, gy + al * by)
            valid &= cv2.erode((Bh >= 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
            costs.append(cv2.blur(np.abs(a_h - hp(Bh)), k5))
        C = np.stack(costs); med = np.median(C[0][valid]) + 0.5
        for k, h in enumerate(HS):
            sc = (alt - h) / alt
            fwd, rgt = -KU * un * alt * sc, -KV * vn * alt * sc
            wn = P[i, 1] + fwd * math.cos(yaw) - rgt * math.sin(yaw); we = P[i, 2] + fwd * math.sin(yaw) + rgt * math.cos(yaw)
            ca = np.floor(wn / CELL).astype(int) - o_n + OFF; cb = np.floor(we / CELL).astype(int) - o_e + OFF
            m = valid & (ca >= 0) & (ca < G) & (cb >= 0) & (cb < G); idx = (ca * G + cb)[m]
            gain[k] += np.bincount(idx, ((C[0] - C[k]) / med)[m], G * G); wsum[k] += np.bincount(idx, None, G * G)
            if k == 0: res += np.bincount(idx, (C[0] / med)[m], G * G); resn += np.bincount(idx, None, G * G)
        used += 1
    minn = 24 * R * R * (CELL / 0.5) ** 2
    mg = np.where(wsum >= minn, gain / np.maximum(wsum, 1), -9.0); hi = HS >= H_MIN
    s_sweep = mg[hi].max(0); h_best = HS[hi][mg[hi].argmax(0)]; s_res = res / np.maximum(resn, 1)
    cells = [c for c in np.nonzero((resn >= minn) & (s_sweep > -8))[0]]
    wc = [(c // G - OFF + o_n, c % G - OFF + o_e) for c in cells]
    keep = [k for k, c in enumerate(wc) if c in occ or c in free]
    cells = np.array(cells)[keep]; wc = [wc[k] for k in keep]; y = np.array([c in occ for c in wc])
    path = P[:, 1:3]; dpath = np.array([np.min(np.hypot(*(path - (np.array(c) + 0.5) * CELL).T)) for c in wc])
    print("== %dx%d: pairs used %d, registration correction median %.2f px (80x60 units), cells scored %d, occupied %.0f %%" %
          (W, H, used, np.median(corr), len(cells), 100 * y.mean()))
    zs = lambda a: (a - a.mean()) / (a.std() + 1e-9)
    for name, sc in (("residual at ground", s_res[cells]), ("space sweep", s_sweep[cells]), ("both", zs(s_res[cells]) + zs(s_sweep[cells]))):
        row = []
        for lo, hi_ in ((0, 2), (2, 4), (0, 4)):
            kk = (dpath >= lo) & (dpath < hi_)
            if kk.sum() < 20 or y[kk].sum() < 5: row.append("  -  "); continue
            thr = np.quantile(sc[kk][y[kk]], 0.5); pr = sc[kk] >= thr          # threshold at recall 50 %
            row.append("AUC %.3f | at recall 50 %%: precision %2.0f %%, false-pos %4.1f %%" % (auc(y[kk], sc[kk]), 100 * (pr & y[kk]).sum() / max(1, pr.sum()), 100 * (pr & ~y[kk]).sum() / max(1, (~y[kk]).sum())))
        print("   %-18s 0-2 m: %s\n   %-18s 2-4 m: %s" % (name, row[0], "", row[1]))
    hh = [abs(h_best[c] - occ[w]) for c, w in zip(cells, wc) if w in occ and s_sweep[c] > 0.15]
    if hh: print("   height on occupied cells with gain > 0.15 (n=%d): median |est - truth| %.2f m" % (len(hh), np.median(hh)))

for R in (1, 2, 4): run(R)
