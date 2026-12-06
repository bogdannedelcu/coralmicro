#!/usr/bin/env python3
"""EXP-s287 method C3: plane + parallax in ground coordinates, the same code for the nadir camera (CAM=0)
and the forward 45 deg camera (CAM=1).

Every observation of a corner track is put on the ground plane with the camera model and the PX4 pose
("where would this pixel be if it lay on the ground").  For a point at height h seen from a camera at
horizontal position C and height z, that ground position is  G = X + g (X - C),  g = h / (z - h):
it slides against the camera motion, by g times the motion, whatever the camera tilt.
  1. between the first frame s of a track and a later frame k, an affine map is fitted with RANSAC to the
     ground positions of all tracks seen in both (the ground is the dominant plane): it absorbs pose errors;
  2. the track's leftover displacement r_k is fitted as r_k = -g (C_k - C_s) over its frames;
  3. h = z g / (1 + g), and the point stands at X = (G_s + g C_s) / (1 + g).
Output: grid_<tag>_ground<CAM>.npz (0.5 m cells, upper height of the points), ground<CAM>_<tag>.npz (points).
Usage: CAM=1 MAXLEN=150 m_c3_ground.py <sd tag> [lag_s=0.25]   env: STEP, MINB (m), FAR (m, forward camera)"""
import json, math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import m_c_tracks as T
P, ALT, W, H, CAM = T.P, T.ALT, T.W, T.H, T.CAM
STEP = int(os.environ.get("STEP", "6")); MINB = float(os.environ.get("MINB", "0.5")); Q = float(os.environ.get("Q", "0.85")); FAR = float(os.environ.get("FAR", "12"))
A00, A01, B0, A10, A11, B1 = 0.02893, 0.44620, 0.00332, -0.60183, 0.02236, -0.01764; C45 = 0.70710678
MODEL = json.load(open(os.environ["MODEL"])) if os.environ.get("MODEL") else None     # fitted forward camera model (cam1_fit.py)
SC = 30.0                                            # ground metres -> units of about one nadir pixel, for the RANSAC threshold

def ground(k, u, v):
    """World (north, east) of pixel (u, v) of frame k if it lies on the ground; None if too far / above horizon."""
    un = (u - (W - 1) / 2) / (W / 2); vn = (v - (H - 1) / 2) / (H / 2); z = ALT[k]
    if CAM == 0:
        un -= T.PXR * P[k, 8] / (W / 2); vn += T.PXR * P[k, 7] / (H / 2); f, r = -T.KU * un * z, -T.KV * vn * z
    elif MODEL is not None:
        import cam1_fit
        n_, e_, f = cam1_fit.ground(MODEL["p"], un, vn, P[k, 1], P[k, 2], z, P[k, 7], P[k, 8], P[k, 9], MODEL["att"])
        return None if f > FAR else (float(n_), float(e_))
    else:
        rx = A00 * un + A01 * vn + B0; ry = A10 * un + A11 * vn + B1; d = C45 * (1 + ry)
        if d < 0.2: return None
        zc = z / d; f, r = zc * C45 * (1 - ry), zc * rx
        if f > FAR: return None
    c, s = math.cos(P[k, 9]), math.sin(P[k, 9]); return P[k, 1] + f * c - r * s, P[k, 2] + f * s + r * c

def main():
    tracks = T.track_all(); n = len(P); obs = [dict() for _ in range(n)]
    for tid, t in enumerate(tracks):
        for k, u, v in t:
            g = ground(k, u, v)
            if g is not None: obs[k][tid] = g
    cache = {}; inl = []
    def fit(s, k):
        if (s, k) not in cache:
            ids = [i for i in obs[s] if i in obs[k]]; M = None
            if len(ids) >= 16:
                a = np.float32([obs[s][i] for i in ids]); b = np.float32([obs[k][i] for i in ids]); o = a.mean(0)
                M, mask = cv2.estimateAffine2D((a - o) * SC, (b - o) * SC, method=cv2.RANSAC, ransacReprojThreshold=2.0 if CAM == 0 else 4.0)
                if M is not None:
                    inl.append(float(mask.mean())); M = (M, o) if mask.mean() >= 0.4 else None
            cache[(s, k)] = M
        return cache[(s, k)]
    pts = []
    for tid, t in enumerate(tracks):
        s = t[0][0]
        if tid not in obs[s]: continue
        Gs = np.array(obs[s][tid]); num = den = 0.0; rs = []; Bs = []
        for m in range(STEP, len(t), STEP):
            k = t[m][0]
            if tid not in obs[k] or abs(ALT[k] - ALT[s]) > 0.3: continue
            M = fit(s, k)
            if M is None: continue
            pred = (M[0][:, :2] @ ((Gs - M[1]) * SC) + M[0][:, 2]) / SC + M[1]
            r = np.array(obs[k][tid]) - pred; B = -np.array([P[k, 1] - P[s, 1], P[k, 2] - P[s, 2]])
            rs.append(r); Bs.append(B); num += float(r @ B); den += float(B @ B)
        if len(rs) < 2 or math.sqrt(max(B @ B for B in Bs)) < MINB: continue
        g = num / den
        if g <= -0.5: continue
        rms = float(np.sqrt(np.mean([(r - g * B) @ (r - g * B) for r, B in zip(rs, Bs)])))
        z = ALT[s]; X = (Gs + g * np.array([P[s, 1], P[s, 2]])) / (1 + g)
        pts.append((X[0], X[1], z * g / (1 + g), rms, len(rs), math.sqrt(max(B @ B for B in Bs))))
    pts = np.array(pts); good = (pts[:, 3] < (0.05 if CAM == 0 else 0.12)) & (pts[:, 2] > -1.0) & (pts[:, 2] < 4.0)
    print("%s cam %d: %d tracks (median %d frames), %d ground fits (inlier share median %.0f %%), %d points, kept %d; fit residual median %.3f m; longest baseline median %.2f m" %
          (T.TAG, CAM, len(tracks), np.median([len(t) for t in tracks]), len(cache), 100 * np.median(inl), len(pts), good.sum(), np.median(pts[:, 3]), np.median(pts[:, 5])))
    pts = pts[good]; np.savez_compressed(os.path.join(HERE, "ground%d_%s.npz" % (CAM, T.TAG)), pts=pts)
    print("heights: 5th %.2f, 25th %.2f, 50th %.2f, 75th %.2f, 95th %.2f m" % tuple(np.quantile(pts[:, 2], [0.05, 0.25, 0.5, 0.75, 0.95])))
    c = 0.5; n0 = math.floor(pts[:, 0].min() / c) * c - 1; e0 = math.floor(pts[:, 1].min() / c) * c - 1
    GN = int((pts[:, 0].max() - n0) / c) + 3; GE = int((pts[:, 1].max() - e0) / c) + 3; cells = {}
    for N, E, hh in pts[:, :3]: cells.setdefault((int(round((N - n0) / c - 0.5)), int(round((E - e0) / c - 0.5))), []).append(hh)
    h = np.full((GN, GE), np.nan)
    for (a, b), v in cells.items():
        if len(v) >= 2: h[a, b] = np.quantile(v, Q)
    np.savez_compressed(os.path.join(HERE, "grid_%s_ground%d%s.npz" % (T.TAG, CAM, os.environ.get("OUT", ""))), h=h, n0=n0, e0=e0, cell=c)

if __name__ == "__main__":
    main()
