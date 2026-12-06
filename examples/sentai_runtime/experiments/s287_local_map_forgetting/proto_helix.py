#!/usr/bin/env python3
"""EXP-s287: ground registration predicted from the pose for ANY pair of frames (yaw and height may differ),
refined by an image shift, so that frames from a rotating / descending helix can be used.

For a pair (i, j) every pixel of frame i is mapped through the ground plane into frame j using both poses
(position, yaw, height, roll / pitch as a shift), frame j is resampled, the remaining shift is found by
phase correlation and the residual |i - j'| is accumulated per 0.5 m ground cell (the "residual" score of
proto_decide.py).  Two gate sets are compared on the same data and the same decision-time scoring:
  fixed : yaw within 0.03 rad and height within 2 %     (what the on-board layer accepts today)
  free  : yaw within YAW_MAX rad and height within 15 %
Usage: proto_helix.py <sd tag> [win_s=20] [lag_s=0.25] [yaw_max=0.6]    (~/.colosseum_venv/bin/python)"""
import glob, math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S280 = os.path.join(HERE, "..", "s280_geom_occupancy_eval")
sys.path.insert(0, S280); sys.path.insert(0, HERE)
TAG = sys.argv[1]; WIN = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
LAG = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25; YAW_MAX = float(sys.argv[4]) if len(sys.argv) > 4 else 0.6
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402
import eval_time as T        # noqa: E402
import sd_load               # noqa: E402
CELL = 0.5; KU, KV, PXR80 = 0.5607, 0.4205, 71.34; STEP = 4
R = int(os.environ.get("RES", "1")); W, H = 80 * R, 60 * R; PXR = PXR80 * R
P, IMG, TH, INFO = sd_load.load(TAG, LAG); n = len(P); ALT = P[:, 10]
red = lambda a: a.reshape(H, 240 // H, W, 320 // W).mean((1, 3)).astype(np.float32)
hp = lambda a, s=3.0: a - cv2.GaussianBlur(a, (0, 0), s)
win = cv2.createHanningWindow((W, H), cv2.CV_32F)
u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32)); un, vn = (u - (W - 1) / 2) / (W / 2), (v - (H - 1) / 2) / (H / 2)
# RIN: only pixels within this normalised radius of the image centre are written into the map.  Away from
# the centre an object of height h at ground distance d from the point below the drone is drawn on the
# ground d*h/(z-h) further out (1.7 m person, 3 m off centre, 8 m up: 0.8 m).
RIN = float(os.environ.get("RIN", "0.95"))
inside = (un ** 2 + vn ** 2) < RIN ** 2

def auc(y, s):
    o = np.argsort(s); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)

def pairs_in(t0, t1, yaw_max, alt_tol):
    out = []
    for i in range(0, n, STEP):
        if not (t0 <= TH[i] <= t1) or ALT[i] < 3.0: continue
        for j in range(i + 2 * STEP, min(i + 14 * STEP, n), STEP):
            if TH[j] > t1: break
            b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
            if not (0.10 * ALT[i] <= b <= 0.30 * ALT[i]) or abs(ALT[j] - ALT[i]) > alt_tol * ALT[i] or abs(P[j, 9] - P[i, 9]) > yaw_max: continue
            out.append((i, j))
    while len(out) > 120: out = out[::2]
    return out

def ground_map(i, j):
    """Pixel of frame j that shows the same ground point as each pixel of frame i."""
    yi, yj = P[i, 9], P[j, 9]
    f, r = -KU * un * ALT[i], -KV * vn * ALT[i]
    N = f * math.cos(yi) - r * math.sin(yi) - (P[j, 1] - P[i, 1]); Ee = f * math.sin(yi) + r * math.cos(yi) - (P[j, 2] - P[i, 2])
    fj = N * math.cos(yj) + Ee * math.sin(yj); rj = -N * math.sin(yj) + Ee * math.cos(yj)
    mx = (-fj / (KU * ALT[j])) * (W / 2) + (W - 1) / 2 + PXR * (P[j, 8] - P[i, 8])
    my = (-rj / (KV * ALT[j])) * (H / 2) + (H - 1) / 2 - PXR * (P[j, 7] - P[i, 7])
    return mx.astype(np.float32), my.astype(np.float32)

def build(pairs):
    G = 400; OFF = G // 2; o_n, o_e = int(np.floor(P[0, 1] / CELL)), int(np.floor(P[0, 2] / CELL))
    res = np.zeros(G * G); resn = np.zeros(G * G); used = 0; shifts = []
    for i, j in pairs:
        A, B = red(IMG[i]), red(IMG[j]); mx, my = ground_map(i, j)
        Bw = cv2.remap(B, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        (sx, sy), _ = cv2.phaseCorrelate(hp(A, 6 * R), hp(Bw, 6 * R), win)
        if math.hypot(sx, sy) > 8 * R: continue
        Bw = cv2.remap(B, mx + np.float32(sx), my + np.float32(sy), cv2.INTER_LINEAR, borderValue=-1)
        valid = inside & (cv2.erode((Bw >= 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0)
        if valid.sum() < 0.3 * inside.sum(): continue
        C = cv2.blur(np.abs(hp(A) - hp(Bw)), (5, 5)); med = np.median(C[valid]) + 0.5
        yaw = P[i, 9]; fwd, rgt = -KU * un * ALT[i], -KV * vn * ALT[i]
        wn = P[i, 1] + fwd * math.cos(yaw) - rgt * math.sin(yaw); we = P[i, 2] + fwd * math.sin(yaw) + rgt * math.cos(yaw)
        ca = np.floor(wn / CELL).astype(int) - o_n + OFF; cb = np.floor(we / CELL).astype(int) - o_e + OFF
        m = valid & (ca >= 0) & (ca < G) & (cb >= 0) & (cb < G); idx = (ca * G + cb)[m]
        res += np.bincount(idx, (C / med)[m], G * G); resn += np.bincount(idx, None, G * G); used += 1; shifts.append(math.hypot(sx, sy) / R)
    s = res / np.maximum(resn, 1)
    return {(c // G - OFF + o_n, c % G - OFF + o_e): s[c] for c in np.nonzero(resn >= 24 * R * R)[0]}, used, shifts

import truth_aligned as TA   # noqa: E402
RAW = os.environ.get("TRUTH", "aligned") == "raw"      # TRUTH=raw: snapshots as captured (they disagree by ~0.2 m)
views = sorted(TA.views(TAG, not RAW), key=lambda v: v[0])
print("%s at %dx%d, window %.0f s, lag %.2f s, %d snapshots, truth %s" % (TAG, W, H, WIN, LAG, len(views), "raw" if RAW else "aligned"))
for name, ymax, atol in (("fixed", 0.03, 0.02), ("free", YAW_MAX, 0.15)):
    Y = []; S = []; rows = []; SH = []
    for k, (t, occ, free) in enumerate(views):
        pr = pairs_in(t - WIN, t, ymax, atol)
        if len(pr) < 4: rows.append("%d:-" % k); continue
        m, used, sh = build(pr); cells = [c for c in m if c in occ or c in free]; SH += sh
        if len(cells) < 20: rows.append("%d:-" % k); continue
        a = np.array([m[c] for c in cells]); y = np.array([c in occ for c in cells])
        Y += list(y); S += list((a - a.mean()) / (a.std() + 1e-9))
        rows.append("%d:%d/%.2f" % (k, used, auc(y, a)) if 0 < y.sum() < len(y) else "%d:%d/na" % (k, used))
    Y = np.array(Y); S = np.array(S); thr = np.quantile(S[~Y], 0.80)
    print("== %-5s gates: %2d of %d snapshots scored, %5d cells (%.0f %% occupied) | AUC %.3f, recall at 20 %% false-pos %2.0f %% | median refinement shift %.1f px (80x60 scale)" %
          (name, sum(":-" not in r for r in rows), len(views), len(Y), 100 * Y.mean(), auc(Y, S), 100 * (S[Y] >= thr).mean(), np.median(SH)))
    print("   per snapshot (pairs used / AUC):", " ".join(rows))
