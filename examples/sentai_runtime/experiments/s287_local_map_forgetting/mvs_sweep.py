#!/usr/bin/env python3
"""EXP-s287: dense 3D from the nadir images by multi-view plane sweep with known poses (Collins 1996; the
depth-from-many-frames idea behind REMODE, Pizzoli 2014).  Host prototype at 320x240, no board limits.

For a reference frame and N neighbour frames taken from other positions (any yaw, height within 15 %):
  for each candidate height h, every neighbour is resampled as if the whole scene were a plane at height h
  (from both poses); where the scene really is at h the images agree.  Per pixel the height with the lowest
  matching cost over all neighbours wins.  The pixel is then placed in the world WITH its height, so tall
  objects off the image centre land where they stand.  All reference frames are fused in a 0.25 m grid.
Output: mvs_<tag>.npz (height grid, grey ortho image, counts) and scores against the aligned truth.
Usage: mvs_sweep.py <sd tag> [lag_s=0.25] [ref_step=8] [neighbours=8]     (~/.colosseum_venv/bin/python)"""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import sd_load, truth_aligned as TA
TAG = sys.argv[1]; LAG = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
RSTEP = int(sys.argv[3]) if len(sys.argv) > 3 else 8; NNB = int(sys.argv[4]) if len(sys.argv) > 4 else 8
KU, KV, PXR80 = 0.5607, 0.4205, 71.34; W, H = 320, 240; PXR = PXR80 * 4
HS = np.arange(0.0, 3.01, 0.15); GC = 0.25
BMIN, BMAX = float(os.environ.get("BMIN", "0.02")), float(os.environ.get("BMAX", "0.15"))   # baseline / height
AGG = int(os.environ.get("AGG", "13")); PRIOR = float(os.environ.get("PRIOR", "0.03"))        # window px, cost per metre
P, IMG, TH, INFO = sd_load.load(TAG, LAG); n = len(P); ALT = P[:, 10]
u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32)); un, vn = (u - (W - 1) / 2) / (W / 2), (v - (H - 1) / 2) / (H / 2)
# Only the central part of the reference image is used: the dark rim of the picture (monitor frame, lens
# vignette) is a pattern fixed in the image, it does not move with the scene and wins at wrong heights.
RIN = float(os.environ.get("RIN", "0.6"))
inside = (un ** 2 + vn ** 2) < RIN ** 2
win = cv2.createHanningWindow((W, H), cv2.CV_32F)

def prep(a):
    a = a.astype(np.float32); a = a - cv2.GaussianBlur(a, (0, 0), 6.0)
    return a / (np.sqrt(cv2.GaussianBlur(a * a, (0, 0), 8.0)) + 2.0)        # local contrast normalisation

def plane_map(i, j, h, sx=0.0, sy=0.0):
    """Pixel of frame j showing the point that pixel of frame i sees if the scene is a plane at height h."""
    yi, yj = P[i, 9], P[j, 9]
    f, r = -KU * un * (ALT[i] - h), -KV * vn * (ALT[i] - h)
    N = f * math.cos(yi) - r * math.sin(yi) - (P[j, 1] - P[i, 1]); Ee = f * math.sin(yi) + r * math.cos(yi) - (P[j, 2] - P[i, 2])
    fj = N * math.cos(yj) + Ee * math.sin(yj); rj = -N * math.sin(yj) + Ee * math.cos(yj)
    mx = (-fj / (KU * (ALT[j] - h))) * (W / 2) + (W - 1) / 2 + PXR * (P[j, 8] - P[i, 8]) + sx
    my = (-rj / (KV * (ALT[j] - h))) * (H / 2) + (H - 1) / 2 - PXR * (P[j, 7] - P[i, 7]) + sy
    return mx.astype(np.float32), my.astype(np.float32)

def neighbours(i):
    """Neighbours with baselines spread from short to long (multi-baseline stereo, Okutomi & Kanade 1993):
    the pavement repeats every ~0.4 m, so a long baseline alone matches a tile with its neighbour tile;
    short baselines have no such ambiguity over the height range, long ones give the precision."""
    c = []
    for j in range(max(0, i - 70), min(n, i + 71)):
        b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
        if BMIN * ALT[i] <= b <= BMAX * ALT[i] and abs(ALT[j] - ALT[i]) <= 0.15 * ALT[i] and abs(P[j, 9] - P[i, 9]) <= 0.6: c.append((b, j))
    c.sort()
    if len(c) <= NNB: return [j for _, j in c]
    return [c[k][1] for k in np.linspace(0, len(c) - 1, NNB).round().astype(int)]

def main():
    xs = P[ALT > 3.0, 1]; ys = P[ALT > 3.0, 2]
    n0, e0 = xs.min() - 8, ys.min() - 8; GN, GE = int((xs.max() - xs.min() + 16) / GC) + 1, int((ys.max() - ys.min() + 16) / GC) + 1
    BINS = len(HS); hist = np.zeros((GN * GE, BINS), np.float32); gsum = np.zeros(GN * GE); gcnt = np.zeros(GN * GE)
    refs = [i for i in range(0, n, RSTEP) if ALT[i] > 3.0]; used = 0
    for i in refs:
        nb = neighbours(i)
        if len(nb) < 3: continue
        A = prep(IMG[i]); cost = np.zeros((BINS, H, W), np.float32); cnt = np.zeros((BINS, H, W), np.float32); ok = 0
        for j in nb:
            B = prep(IMG[j]); mx, my = plane_map(i, j, 0.0)
            (sx, sy), _ = cv2.phaseCorrelate(A, cv2.remap(B, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT), win)
            if math.hypot(sx, sy) > 24: continue                              # ground registration failed for this neighbour
            ok += 1
            for k, h in enumerate(HS):
                mx, my = plane_map(i, j, h, sx, sy)
                Bw = cv2.remap(B, mx, my, cv2.INTER_LINEAR, borderValue=99.0)
                m = (Bw < 50).astype(np.float32)
                cost[k] += cv2.blur(np.abs(A - Bw) * m, (AGG, AGG)); cnt[k] += cv2.blur(m, (AGG, AGG))
        if ok < 3: continue
        C = np.where(cnt > 0.5 * ok, cost / np.maximum(cnt, 1e-3), 9.0) + (PRIOR * HS)[:, None, None]   # ties go to the ground
        best = C.argmin(0); cb = C.min(0); c0 = C[0]
        conf = (np.sort(C, 0)[1] - cb) / (C.mean(0) + 1e-6)                    # how distinct the winner is
        good = inside & (cb < 8.0) & (conf > 0.02)
        hh = HS[best]
        f, r = -KU * un * (ALT[i] - hh), -KV * vn * (ALT[i] - hh); yaw = P[i, 9]   # placed with its own height
        wn = P[i, 1] + f * math.cos(yaw) - r * math.sin(yaw); we = P[i, 2] + f * math.sin(yaw) + r * math.cos(yaw)
        ca = ((wn - n0) / GC).astype(int); cbx = ((we - e0) / GC).astype(int)
        m = good & (ca >= 0) & (ca < GN) & (cbx >= 0) & (cbx < GE); idx = (ca * GE + cbx)[m]
        np.add.at(hist, (idx, best[m]), 1.0)
        gsum += np.bincount(idx, IMG[i][m].astype(float), GN * GE); gcnt += np.bincount(idx, None, GN * GE); used += 1
    tot = hist.sum(1); cum = np.cumsum(hist, 1) / np.maximum(tot, 1)[:, None]
    h_med = HS[(cum >= 0.5).argmax(1)]; h_hi = HS[(cum >= 0.85).argmax(1)]
    valid = tot >= 40
    np.savez_compressed(os.path.join(HERE, "mvs_%s%s.npz" % (TAG, os.environ.get("OUT", ""))), h_med=h_med.reshape(GN, GE), h_hi=h_hi.reshape(GN, GE), valid=valid.reshape(GN, GE),
                        grey=(gsum / np.maximum(gcnt, 1)).reshape(GN, GE), n0=n0, e0=e0, cell=GC)
    print("%s: %d reference frames used of %d, %d neighbours each, %d height planes; grid %dx%d of %.2f m, %d cells with data" % (TAG, used, len(refs), NNB, BINS, GN, GE, GC, valid.sum()))
    # score on the 0.5 m truth cells: highest estimated surface among the four 0.25 m cells
    occ, free, top, flip = TA.consolidated(TAG, True)
    def auc(y, sc):
        o = np.argsort(sc + 1e-6 * np.random.rand(len(sc))); rk = np.empty(len(sc)); rk[o] = np.arange(1, len(sc) + 1); n1 = y.sum()
        return (rk[y].sum() - n1 * (n1 + 1) / 2) / (n1 * (len(y) - n1))
    for name, grid in (("median height", h_med), ("85th percentile height", h_hi)):
        def est(c):
            a = int(round((c[0] * 0.5 - n0) / GC)); b = int(round((c[1] * 0.5 - e0) / GC)); vals = []
            for da in (0, 1):
                for db in (0, 1):
                    if 0 <= a + da < GN and 0 <= b + db < GE and valid[(a + da) * GE + b + db]: vals.append(grid[(a + da) * GE + b + db])
            return max(vals) if len(vals) >= 2 else None
        cells = [(c, est(c)) for c in list(occ) + list(free)]; cells = [(c, x) for c, x in cells if x is not None]
        Y = np.array([c in occ for c, _ in cells]); S = np.array([x for _, x in cells]); HT = np.array([top[c] for c, _ in cells])
        print("%s per cell, against the aligned truth: %d cells (%.0f %% obstacle), %.0f %% of the truth covered | AUC %.3f" % (name, len(Y), 100 * Y.mean(), 100 * len(Y) / (len(occ) + len(free)), auc(Y, S)))
        print("   obstacle if height >= 0.45 m: found %.0f %%, free flagged %.1f %% | >= 0.75 m: found %.0f %%, free flagged %.1f %% | true obstacles: truth median %.2f m, estimate %.2f m; free cells: estimate %.2f m" %
              (100 * (S[Y] >= 0.45).mean(), 100 * (S[~Y] >= 0.45).mean(), 100 * (S[Y] >= 0.75).mean(), 100 * (S[~Y] >= 0.75).mean(), np.median(HT[Y]), np.median(S[Y]), np.median(S[~Y])))


if __name__ == "__main__":
    main()
