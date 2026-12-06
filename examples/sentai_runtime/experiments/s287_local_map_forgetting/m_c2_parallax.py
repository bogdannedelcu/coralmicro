#!/usr/bin/env python3
"""EXP-s287 method C2: plane + parallax on corner tracks (Sawhney 1994; Irani & Anandan 1996).

Same corner tracks as m_c_tracks.py.  For a track that starts in frame s and is seen in frame k:
  1. a homography s -> k is fitted with RANSAC to ALL tracks seen in both frames; the dominant plane is the
     ground, so the homography absorbs every pose error (delay, roll, pitch, yaw, position noise);
  2. the track's own position in k minus the homography prediction is its parallax r_k;
  3. for a camera looking down, r_k = g * B_k with g = h / (z - h) and B_k the camera translation between the
     two frames expressed in pixels at ground distance (the only thing taken from the PX4 pose);
     g is the least-squares slope over the frames of the track, h = z g / (1 + g).
Output: grid_<tag>_parallax.npz (0.5 m cells, upper height of the points in the cell), parallax_<tag>.npz.
Usage: m_c2_parallax.py <sd tag> [lag_s=0.25]     env: STEP (frames between uses of a track), MINPX, MAXC"""
import math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import m_c_tracks as T
P, ALT, W, H, KU, KV = T.P, T.ALT, T.W, T.H, T.KU, T.KV
STEP = int(os.environ.get("STEP", "6")); MINPX = float(os.environ.get("MINPX", "12")); Q = float(os.environ.get("Q", "0.85"))

def main():
    tracks = T.track_all(); n = len(P); obs = [dict() for _ in range(n)]
    for tid, t in enumerate(tracks):
        for k, u, v in t: obs[k][tid] = (u, v)
    cache = {}; inl = []
    def hom(s, k):
        if (s, k) not in cache:
            ids = [i for i in obs[s] if i in obs[k]]; Hm = None
            if len(ids) >= 16:
                Hm, mask = cv2.findHomography(np.float32([obs[s][i] for i in ids]), np.float32([obs[k][i] for i in ids]), cv2.RANSAC, 1.0)
                if Hm is not None:
                    inl.append(float(mask.mean()))
                    if mask.mean() < 0.5: Hm = None
            cache[(s, k)] = Hm
        return cache[(s, k)]
    pts = []
    for t in tracks:
        s, us, vs = t[0]; num = den = 0.0; rs = []; Bs = []
        for m in range(STEP, len(t), STEP):
            k, uk, vk = t[m]
            if abs(ALT[k] - ALT[s]) > 0.3: continue
            Hm = hom(s, k)
            if Hm is None: continue
            q = Hm @ np.array([us, vs, 1.0]); r = np.array([uk - q[0] / q[2], vk - q[1] / q[2]])
            tn, te = P[k, 1] - P[s, 1], P[k, 2] - P[s, 2]; c, sn = math.cos(P[k, 9]), math.sin(P[k, 9])
            B = np.array([(W / 2) * (tn * c + te * sn) / (KU * ALT[k]), (H / 2) * (-tn * sn + te * c) / (KV * ALT[k])])
            rs.append(r); Bs.append(B); num += float(r @ B); den += float(B @ B)
        if len(rs) < 2 or math.sqrt(den / len(rs)) < MINPX: continue
        g = num / den; rms = float(np.sqrt(np.mean([(r - g * B) @ (r - g * B) for r, B in zip(rs, Bs)])))
        if g <= -0.5: continue
        h = ALT[s] * g / (1 + g); a, b = T.ab(s, us, vs, np.zeros((n, 2)))
        pts.append((P[s, 1] + a * (ALT[s] - h), P[s, 2] + b * (ALT[s] - h), h, rms, len(rs), math.sqrt(den / len(rs))))
    pts = np.array(pts); good = (pts[:, 3] < 1.5) & (pts[:, 2] > -1.0) & (pts[:, 2] < 4.0)
    print("%s: %d tracks, %d homographies (inlier share median %.0f %%), %d points, kept %d; parallax fit residual median %.2f px; baseline %.0f px median" %
          (T.TAG, len(tracks), len(cache), 100 * np.median(inl), len(pts), good.sum(), np.median(pts[:, 3]), np.median(pts[:, 5])))
    pts = pts[good]; np.savez_compressed(os.path.join(HERE, "parallax_%s.npz" % T.TAG), pts=pts)
    print("heights: 5th %.2f, 25th %.2f, 50th %.2f, 75th %.2f, 95th %.2f m" % tuple(np.quantile(pts[:, 2], [0.05, 0.25, 0.5, 0.75, 0.95])))
    c = 0.5; n0 = math.floor(pts[:, 0].min() / c) * c - 1; e0 = math.floor(pts[:, 1].min() / c) * c - 1
    GN = int((pts[:, 0].max() - n0) / c) + 3; GE = int((pts[:, 1].max() - e0) / c) + 3; cells = {}
    for N, E, hh in pts[:, :3]: cells.setdefault((int(round((N - n0) / c - 0.5)), int(round((E - e0) / c - 0.5))), []).append(hh)
    h = np.full((GN, GE), np.nan)
    for (a, b), v in cells.items():
        if len(v) >= 2: h[a, b] = np.quantile(v, Q)
    np.savez_compressed(os.path.join(HERE, "grid_%s_parallax%s.npz" % (T.TAG, os.environ.get("OUT", ""))), h=h, n0=n0, e0=e0, cell=c)

if __name__ == "__main__":
    main()
