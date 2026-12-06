#!/usr/bin/env python3
"""EXP-s287 method A: pair stereo with a standard matcher (Domnik 2021 / Schoppmann 2021 pipeline shape).

For a reference frame and a partner frame at a chosen baseline:
  1. the partner is resampled onto the reference through the ground plane, from both poses, and the remaining
     shift is removed by phase correlation (their pose refinement step, here image based);
     after this the ground has zero disparity and anything above it is displaced along the baseline;
  2. both images are rotated so that the baseline is horizontal (rectification);
  3. OpenCV semi-global block matching gives the disparity; height = z * d / (b_px + d);
  4. every pixel is placed in the world with its height and votes in a 0.25 m grid.
Output: grid_<tag>_stereo.npz (h = upper height per cell) and grid_<tag>_stereo_med.npz (median).
Usage: m_a_stereo.py <sd tag> [lag_s=0.25] [ref_step=8]   env: BASES (baseline/height list), BLOCK, RIN"""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
TAG = sys.argv[1]; LAG = sys.argv[2] if len(sys.argv) > 2 else "0.25"; RSTEP = int(sys.argv[3]) if len(sys.argv) > 3 else 8
sys.argv = [sys.argv[0], TAG, LAG]
import mvs_sweep as M
P, ALT, IMG, n, W, H = M.P, M.ALT, M.IMG, M.n, M.W, M.H
BASES = [float(x) for x in os.environ.get("BASES", "0.06,0.10,0.14").split(",")]
BLOCK = int(os.environ.get("BLOCK", "7")); NDISP = 32; DMIN = -4; GC = 0.25
HB = np.arange(-0.3, 3.31, 0.15)                 # height bins of the votes
sgbm = cv2.StereoSGBM_create(minDisparity=DMIN, numDisparities=NDISP, blockSize=BLOCK, P1=8 * BLOCK * BLOCK, P2=32 * BLOCK * BLOCK,
                             disp12MaxDiff=1, uniquenessRatio=10, speckleWindowSize=60, speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)

def to8(a): return np.clip(128 + 48 * a, 0, 255).astype(np.uint8)

def partner(i, ratio):
    best = None
    for j in range(max(0, i - 80), min(n, i + 81)):
        b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
        if abs(ALT[j] - ALT[i]) > 0.05 * ALT[i] or abs(P[j, 9] - P[i, 9]) > 0.5: continue
        e = abs(b - ratio * ALT[i])
        if e < 0.015 * ALT[i] and (best is None or e < best[0]): best = (e, j)
    return None if best is None else best[1]

def pair_height(i, j, stats):
    A = M.prep(IMG[i]); B = M.prep(IMG[j]); mx, my = M.plane_map(i, j, 0.0)
    (sx, sy), resp = cv2.phaseCorrelate(A, cv2.remap(B, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT), M.win)
    if math.hypot(sx, sy) > 24: return None
    Bw = cv2.remap(B, mx + np.float32(sx), my + np.float32(sy), cv2.INTER_LINEAR, borderValue=0.0)
    okB = cv2.remap(np.ones((H, W), np.float32), mx + np.float32(sx), my + np.float32(sy), cv2.INTER_NEAREST, borderValue=0.0)
    # displacement in the (warped) partner of a point 1 m above ground at the image centre, per unit h/(z-h)
    m1x, m1y = M.plane_map(i, j, 1.0, sx, sy); m0x, m0y = M.plane_map(i, j, 0.0, sx, sy); cy, cx = H // 2, W // 2
    D = np.array([m1x[cy, cx] - m0x[cy, cx], m1y[cy, cx] - m0y[cy, cx]]) * (ALT[i] - 1.0)     # = b_px vector
    bpx = float(np.hypot(*D))
    if bpx < 6: return None
    ang = math.degrees(math.atan2(D[1], D[0])) - 180.0          # rotate so that D points to -x (OpenCV: xR = xL - d)
    Rm = cv2.getRotationMatrix2D(((W - 1) / 2, (H - 1) / 2), ang, 1.0)
    L = cv2.warpAffine(to8(A), Rm, (W, H), flags=cv2.INTER_LINEAR, borderValue=128)
    Rr = cv2.warpAffine(to8(Bw), Rm, (W, H), flags=cv2.INTER_LINEAR, borderValue=128)
    d = sgbm.compute(L, Rr).astype(np.float32) / 16.0
    d = cv2.warpAffine(d, Rm, (W, H), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=-99.0)   # back to the reference frame
    good = M.inside & (okB > 0.5) & (d > DMIN - 0.5) & (d < DMIN + NDISP - 1)
    h = ALT[i] * d / (bpx + d)
    stats.append((bpx, float(np.median(d[good])) if good.any() else np.nan, float(good.mean() / M.inside.mean())))
    return h, good

def main():
    xs = P[ALT > 3.0, 1]; ys = P[ALT > 3.0, 2]
    n0, e0 = xs.min() - 8, ys.min() - 8; GN, GE = int((xs.max() - xs.min() + 16) / GC) + 1, int((ys.max() - ys.min() + 16) / GC) + 1
    hist = np.zeros((GN * GE, len(HB)), np.float32); stats = []; npairs = 0
    for i in [k for k in range(0, n, RSTEP) if ALT[k] > 3.0]:
        for ratio in BASES:
            j = partner(i, ratio)
            if j is None: continue
            r = pair_height(i, j, stats)
            if r is None: continue
            h, good = r; npairs += 1
            f, rr = -M.KU * M.un * (ALT[i] - h), -M.KV * M.vn * (ALT[i] - h); yaw = P[i, 9]
            wn = P[i, 1] + f * math.cos(yaw) - rr * math.sin(yaw); we = P[i, 2] + f * math.sin(yaw) + rr * math.cos(yaw)
            ca = ((wn - n0) / GC).astype(int); cb = ((we - e0) / GC).astype(int); hb = np.clip(np.round((h - HB[0]) / 0.15), 0, len(HB) - 1).astype(int)
            m = good & (ca >= 0) & (ca < GN) & (cb >= 0) & (cb < GE)
            np.add.at(hist, ((ca * GE + cb)[m], hb[m]), 1.0)
    tot = hist.sum(1); cum = np.cumsum(hist, 1) / np.maximum(tot, 1)[:, None]; valid = tot >= 40
    S = np.array(stats)
    print("%s: %d stereo pairs; baseline %.0f px median; ground disparity median %+.2f px (should be 0); pixels with a disparity %.0f %%" %
          (TAG, npairs, np.median(S[:, 0]), np.nanmedian(S[:, 1]), 100 * np.nanmedian(S[:, 2])))
    for name, q in (("stereo", 0.85), ("stereo_med", 0.5)):
        h = np.where(valid, HB[(cum >= q).argmax(1)], np.nan).reshape(GN, GE)
        np.savez_compressed(os.path.join(HERE, "grid_%s_%s%s.npz" % (TAG, name, os.environ.get("OUT", ""))), h=h, n0=n0, e0=e0, cell=GC)

if __name__ == "__main__":
    main()
