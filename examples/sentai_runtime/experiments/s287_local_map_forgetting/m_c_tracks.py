#!/usr/bin/env python3
"""EXP-s287 method C: follow corners from frame to frame and triangulate each track with the known poses
(the FAST + pyramidal Lucas-Kanade front end of MSCKF-type pipelines such as TinyVIO, with the pose taken
from PX4 instead of a filter).

Per frame: corners (Shi-Tomasi here; FAST on the board) are added where there are none, all are followed with
pyramidal Lucas-Kanade (forward-backward check).  A track that ends, or is long enough, gives one 3D point:
for every observation k a point at height h seen in pixel (u, v) lies at
    N = x_k + a_k (z_k - h),  E = y_k + b_k (z_k - h)        (a_k, b_k from the pixel, yaw, roll, pitch)
which is linear in (N, E, h); least squares over the track.
Optional ground lock: per frame, the median reprojection error of the tracks that came out near the ground
is removed (image-based pose refinement, as the dense methods do with phase correlation) and the fit repeated.
Output: grid_<tag>_tracks.npz (0.5 m cells, upper height of the points in the cell), tracks_<tag>.npz (points).
Usage: m_c_tracks.py <sd tag> [lag_s=0.25]     env: MAXC (corners), MINB (min baseline / height), LOCK (0/1)"""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import sd_load
TAG = sys.argv[1]; LAG = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
MAXC = int(os.environ.get("MAXC", "300")); MINB = float(os.environ.get("MINB", "0.06")); LOCK = int(os.environ.get("LOCK", "1"))
KU, KV, PXR = 0.5607, 0.4205, 71.34 * 4; W, H = 320, 240; MINOBS = 6
CAM = int(os.environ.get("CAM", "0")); RIM = float(os.environ.get("RIM", "0.85")); MAXLEN = int(os.environ.get("MAXLEN", "60"))
P, IMG, TH, INFO = sd_load.load(TAG, LAG, CAM); n = len(P); ALT = P[:, 10]
WIN = int(os.environ.get("WIN", "15"))     # Lucas-Kanade window, px
lk = dict(winSize=(WIN, WIN), maxLevel=2, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
yy, xx = np.mgrid[0:H, 0:W]; RIMMASK = ((((xx - (W - 1) / 2) / (W / 2)) ** 2 + ((yy - (H - 1) / 2) / (H / 2)) ** 2) < RIM ** 2).astype(np.uint8) * 255

def ab(k, u, v, corr):
    """Ground offset per metre of height above the point, north and east, for pixel (u, v) of frame k."""
    uc = u - PXR * P[k, 8] - corr[k, 0]; vc = v + PXR * P[k, 7] - corr[k, 1]
    f = -KU * (uc - (W - 1) / 2) / (W / 2); r = -KV * (vc - (H - 1) / 2) / (H / 2); c, s = math.cos(P[k, 9]), math.sin(P[k, 9])
    return f * c - r * s, f * s + r * c

def solve(tr, corr):
    A = []; b = []
    for k, u, v in tr:
        a_, b_ = ab(k, u, v, corr)
        A.append([1, 0, a_]); b.append(P[k, 1] + a_ * ALT[k]); A.append([0, 1, b_]); b.append(P[k, 2] + b_ * ALT[k])
    A = np.array(A); b = np.array(b); x, *_ = np.linalg.lstsq(A, b, rcond=None)
    return x, float(np.sqrt(np.mean((A @ x - b) ** 2)))

def track_all():
    tracks = []; live = []; prev = None
    for k in range(n):
        g = IMG[k]
        if ALT[k] < 3.0:
            tracks += [t for t in live if len(t) >= MINOBS]; live = []; prev = None; continue
        if prev is not None and live:
            p0 = np.float32([[t[-1][1], t[-1][2]] for t in live]).reshape(-1, 1, 2)
            p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, **lk); pb, st2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, **lk)
            keep = []
            for t, a, b0, s1, s2, q in zip(live, p1.reshape(-1, 2), pb.reshape(-1, 2), st.ravel(), st2.ravel(), p0.reshape(-1, 2)):
                ok = s1 and s2 and np.hypot(*(b0 - q)) < 0.7 and 2 <= a[0] < W - 2 and 2 <= a[1] < H - 2 and RIMMASK[int(a[1]), int(a[0])]
                if ok and len(t) < MAXLEN: t.append((k, float(a[0]), float(a[1]))); keep.append(t)
                elif len(t) >= MINOBS: tracks.append(t)
            live = keep
        if len(live) < MAXC:
            mask = RIMMASK.copy()
            for t in live: cv2.circle(mask, (int(t[-1][1]), int(t[-1][2])), 8, 0, -1)
            c = cv2.goodFeaturesToTrack(g, MAXC - len(live), 0.01, 8, mask=mask, blockSize=5)
            if c is not None: live += [[(k, float(x), float(y))] for x, y in c.reshape(-1, 2)]
        prev = g
    tracks += [t for t in live if len(t) >= MINOBS]
    return [t for t in tracks if base(t) >= MINB * ALT[t[0][0]]]

def base(t): return math.hypot(P[t[-1][0], 1] - P[t[0][0], 1], P[t[-1][0], 2] - P[t[0][0], 2])

def main():
    tracks = track_all()
    corr = np.zeros((n, 2))
    for it in range(1 + 2 * LOCK):
        pts = np.array([list(solve(t, corr)[0]) + [solve(t, corr)[1], len(t), base(t)] for t in tracks])
        if it == 2 * LOCK: break
        # ground lock: per frame, median pixel error of the tracks near the ground, with the heights just found
        ex = [[] for _ in range(n)]; ey = [[] for _ in range(n)]
        for t, p in zip(tracks, pts):
            if abs(p[2] - np.median(pts[:, 2])) > 0.3: continue
            for k, u, v in t:
                dn, de = p[0] - P[k, 1], p[1] - P[k, 2]; c, s = math.cos(P[k, 9]), math.sin(P[k, 9]); f = dn * c + de * s; r = -dn * s + de * c; z = ALT[k] - p[2]
                up = (-f / (KU * z)) * (W / 2) + (W - 1) / 2 + PXR * P[k, 8]; vp = (-r / (KV * z)) * (H / 2) + (H - 1) / 2 - PXR * P[k, 7]
                ex[k].append(u - corr[k, 0] - up + corr[k, 0]); ey[k].append(v - vp)
        for k in range(n):
            if len(ex[k]) >= 8: corr[k] = (np.median(ex[k]), np.median(ey[k]))
    h0 = np.median(pts[:, 2]); pts[:, 2] -= h0
    good = (pts[:, 3] < 0.25) & (pts[:, 2] > -1.0) & (pts[:, 2] < 4.0)
    print("%s: %d tracks with enough baseline (median length %d frames, baseline %.2f m); ground level offset %+.2f m; fit residual median %.3f m; kept %d points; median |pixel correction| %.1f px" %
          (TAG, len(tracks), np.median(pts[:, 4]), np.median(pts[:, 5]), h0, np.median(pts[:, 3]), good.sum(), np.median(np.hypot(corr[:, 0], corr[:, 1])[np.abs(corr).sum(1) > 0]) if LOCK else 0.0))
    pts = pts[good]; np.savez_compressed(os.path.join(HERE, "tracks_%s.npz" % TAG), pts=pts)
    c = 0.5; n0 = math.floor(pts[:, 0].min() / c) * c - 1; e0 = math.floor(pts[:, 1].min() / c) * c - 1
    GN = int((pts[:, 0].max() - n0) / c) + 3; GE = int((pts[:, 1].max() - e0) / c) + 3; cells = {}
    for N, E, hh in pts[:, :3]: cells.setdefault((int(round((N - n0) / c - 0.5)), int(round((E - e0) / c - 0.5))), []).append(hh)
    for name, q, mn in (("tracks", 0.85, 2), ("tracks_max", 1.0, 2)):
        h = np.full((GN, GE), np.nan)
        for (a, b), v in cells.items():
            if len(v) >= mn: h[a, b] = np.quantile(v, q)
        np.savez_compressed(os.path.join(HERE, "grid_%s_%s%s.npz" % (TAG, name, os.environ.get("OUT", ""))), h=h, n0=n0, e0=e0, cell=c)
    print("points per 0.5 m cell with data: median %d; heights: 5th %.2f, 50th %.2f, 95th %.2f m" % (np.median([len(v) for v in cells.values()]), *np.quantile(pts[:, 2], [0.05, 0.5, 0.95])))

if __name__ == "__main__":
    main()
