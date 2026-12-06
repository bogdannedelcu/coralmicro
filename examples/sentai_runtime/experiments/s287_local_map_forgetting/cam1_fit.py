#!/usr/bin/env python3
"""EXP-s287: fit the forward (45 deg) camera model from a recorded flight, without any target.
Model: pixel (un, vn in -1..1) -> ray in the camera (rx, ry, 1) by an affine map (6 numbers, as in
sentai_geom.cc), camera tilted 45 deg down in the body, body turned by the PX4 roll / pitch / yaw.
Data: corner tracks of the forward camera (m_c_tracks.py, CAM=1).  Most tracked corners lie on the ground,
and a ground point must fall on the same ground position from every frame of its track.
Cost: distance of each observation's ground position from its track's median position (robust loss, so the
corners on people, which do slide, weigh little).  Variants: with / without roll and pitch, image delay.
Output: cam1_model_<tag>.json.  Usage: CAM=1 RIM=1.2 MAXLEN=150 cam1_fit.py <sd tag> [lag_s=0.25]"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
FW = np.array([0.02893, 0.44620, 0.00332, -0.60183, 0.02236, -0.01764])       # firmware A00 A01 B0 A10 A11 B1
C45 = 0.70710678

def ground(p, un, vn, x, y, z, roll, pitch, yaw, use_att=1.0):
    """Ground position (north, east) of pixels, and the forward distance in the body (for gating)."""
    rx = p[0] * un + p[1] * vn + p[2]; ry = p[3] * un + p[4] * vn + p[5]
    f = C45 * (1 - ry); r = rx; d = C45 * (1 + ry)                            # body: forward, right, down
    ro, pi = roll * use_att, pitch * use_att
    cr, sr, cp, sp = np.cos(ro), np.sin(ro), np.cos(pi), np.sin(pi)
    f1 = cp * f + sp * (sr * r + cr * d); r1 = cr * r - sr * d; d1 = -sp * f + cp * (sr * r + cr * d)   # levelled body
    d1 = np.maximum(d1, 0.15); s = z / d1; cy, sy = np.cos(yaw), np.sin(yaw)
    return x + s * (f1 * cy - r1 * sy), y + s * (f1 * sy + r1 * cy), s * f1

class _Sol:
    pass

def fit(fun, p0, iters=25, scale=0.1):
    """Gauss-Newton with a numerical Jacobian and Cauchy weights (no scipy in this environment). Bounded."""
    p = np.array(p0, float); lam = 1e-3
    for _ in range(iters):
        r = fun(p); w = 1.0 / (1.0 + (r / scale) ** 2); J = np.empty((len(r), len(p)))
        for j in range(len(p)):
            q = p.copy(); q[j] += 1e-4; J[:, j] = (fun(q) - r) / 1e-4
        A = J.T @ (J * w[:, None]) + lam * np.eye(len(p)); step = -np.linalg.solve(A, J.T @ (w * r))
        c0 = np.sum(np.log1p((r / scale) ** 2)); c1 = np.sum(np.log1p((fun(p + step) / scale) ** 2))
        if c1 < c0: p = p + step; lam = max(lam / 3, 1e-6)
        else: lam *= 10
        if np.abs(step).max() < 1e-5: break
    s = _Sol(); s.x = p; return s

def main():
    import m_c_tracks as T
    P, W, H = T.P, T.W, T.H; tracks = [t for t in T.track_all() if len(t) >= 30]
    rng = np.random.RandomState(1); tracks = [tracks[i] for i in rng.permutation(len(tracks))[:2500]]
    K = []; U = []; V = []; TID = []
    for tid, t in enumerate(tracks):
        for k, u, v in t[::5]: K.append(k); U.append(u); V.append(v); TID.append(tid)
    K = np.array(K); TID = np.array(TID); un = (np.array(U) - (W - 1) / 2) / (W / 2); vn = (np.array(V) - (H - 1) / 2) / (H / 2)
    def res(p, att):
        n, e, f = ground(p, un, vn, P[K, 1], P[K, 2], P[K, 10], P[K, 7], P[K, 8], P[K, 9], att)
        out = np.zeros((len(K), 2))
        for tid in range(len(tracks)):
            m = TID == tid; out[m, 0] = n[m] - np.median(n[m]); out[m, 1] = e[m] - np.median(e[m])
        return out
    def cost(p, att): r = res(p, att); return float(np.median(np.hypot(r[:, 0], r[:, 1])))
    print("%s: %d tracks, %d observations" % (T.TAG, len(tracks), len(K)))
    best = None
    for att in (0.0, 1.0, -1.0):
        c0 = cost(FW, att)
        sol = fit(lambda p: res(p, att).ravel(), FW)
        c1 = cost(sol.x, att)
        print("roll/pitch %+.0f: median distance from the track's own ground position: firmware model %.3f m -> fitted %.3f m | fitted: %s" % (att, c0, c1, np.round(sol.x, 4).tolist()))
        if best is None or c1 < best[0]: best = (c1, att, sol.x)
    json.dump(dict(tag=T.TAG, lag=T.LAG, att=best[1], p=best[2].tolist(), median_m=best[0]), open(os.path.join(HERE, "cam1_model_%s.json" % T.TAG), "w"))

if __name__ == "__main__":
    main()
