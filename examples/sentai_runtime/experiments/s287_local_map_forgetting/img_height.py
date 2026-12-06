#!/usr/bin/env python3
"""EXP-s287: height above the ground under the drone from the nadir image, two ways, against the simulator.
Between frame i and frame i+K a similarity (rotation, scale, shift) is fitted to tracked corners (RANSAC):
  lateral:    z = horizontal move of the drone (PX4) / ground shift in the image       (needs sideways motion)
  divergence: z = -vertical move (PX4) / ln(scale)                                    (needs climb or descent;
              the dz/z relation the firmware flow module already computes, flow_phase_corr.cc)
Truth for the audit: simulator height above the take-off point + the plaza offset is NOT applied (0.19 m).
Usage: img_height.py <sd tag> [lag_s=0.25] [K=7]   (K frames apart, about 1 s)"""
import json, math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import sd_load
TAG = sys.argv[1]; LAG = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25; K = int(sys.argv[3]) if len(sys.argv) > 3 else 7
KU, KV, PXR, W, H = 0.5607, 0.4205, 285.36, 320, 240
P, IMG, TH, INFO = sd_load.load(TAG, LAG, 0); n = len(P)
g = np.array([json.loads(l)[:4] for l in open(os.path.join(HERE, "dense_%s_gtpoll.jsonl" % TAG)) if l.startswith("[")]); SIM = -(np.interp(TH, g[:, 0], g[:, 3]) - g[0, 3])
lk = dict(winSize=(15, 15), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03)); rows = []
for i in range(0, n - K, 3):
    j = i + K; c = cv2.goodFeaturesToTrack(IMG[i], 200, 0.01, 8, blockSize=5)
    if c is None or len(c) < 30: continue
    q, st, _ = cv2.calcOpticalFlowPyrLK(IMG[i], IMG[j], c, None, **lk); b, st2, _ = cv2.calcOpticalFlowPyrLK(IMG[j], IMG[i], q, None, **lk)
    ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.hypot(*(b - c).reshape(-1, 2).T) < 0.7)
    if ok.sum() < 30: continue
    ctr = np.float32([(W - 1) / 2, (H - 1) / 2]); M, mask = cv2.estimateAffinePartial2D(c[ok].reshape(-1, 2) - ctr, q[ok].reshape(-1, 2) - ctr, method=cv2.RANSAC, ransacReprojThreshold=1.0)
    if M is None or mask.mean() < 0.4: continue
    s = math.hypot(M[0, 0], M[1, 0]); du = M[0, 2] - PXR * (P[j, 8] - P[i, 8]); dv = M[1, 2] + PXR * (P[j, 7] - P[i, 7])
    dn, de = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]; cy, sy = math.cos(P[i, 9]), math.sin(P[i, 9]); df, dr = dn * cy + de * sy, -dn * sy + de * cy
    # a ground point moves by (+df (W/2) / (KU z), +dr (H/2) / (KV z)) px when the drone moves by (df, dr)
    a = np.array([df * (W / 2) / KU, dr * (H / 2) / KV]); m = np.array([du, dv]); zl = float(a @ a / (a @ m)) if abs(a @ m) > 1e-6 else np.nan
    dz = P[j, 10] - P[i, 10]; zd = -dz / math.log(s) if abs(math.log(s)) > 1e-4 else np.nan       # height at the middle of the pair
    rows.append((0.5 * (SIM[i] + SIM[j]), 0.5 * (P[i, 10] + P[j, 10]), zl, math.hypot(du, dv), math.hypot(df, dr), zd, abs(dz), mask.mean()))
R = np.array(rows); print("%s: %d frame pairs %d frames apart (%.1f s)" % (TAG, len(R), K, np.median(np.diff(TH)) * K))
print("PX4 height against the simulator: median error %+.2f m" % np.median(R[:, 1] - R[:, 0]))
for lo, hi in ((0.3, 1), (1, 2), (2, 4), (4, 6.5), (6.5, 9), (9, 15)):
    b = (R[:, 0] >= lo) & (R[:, 0] < hi); out = "simulator height %4.1f-%4.1f m: %4d pairs" % (lo, hi, b.sum())
    L = b & (R[:, 3] > 4) & np.isfinite(R[:, 2])
    if L.sum() >= 8: e = R[L, 2] / R[L, 0]; out += " | lateral (shift > 4 px, %4d pairs): image / true height median %.3f, spread (IQR) %.3f" % (L.sum(), np.median(e), np.subtract(*np.quantile(e, [0.75, 0.25])))
    D = b & (R[:, 6] > 0.04 * R[:, 0]) & np.isfinite(R[:, 5])
    if D.sum() >= 8: e = R[D, 5] / R[D, 0]; out += " | divergence (%4d pairs): median %.3f, spread %.3f" % (D.sum(), np.median(e), np.subtract(*np.quantile(e, [0.75, 0.25])))
    print(out)
