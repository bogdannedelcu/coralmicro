#!/usr/bin/env python3
"""EXP-s280 step 14: does the cam1 (45 deg) model of sentai_geom.cc predict the ground motion?

For cam1 frame pairs 0.5-1.5 m apart on a dense capture: warp frame B onto A with the firmware's ground
prediction (same formulas as cam1_proj_rigid, zc = ground), then measure the remaining global shift by phase
correlation and the correlation of the high-passed frames before / after.  A good model leaves < 1 px.
A scale factor K on the affine model can be scanned (K = 1 is the firmware).
"""
import math, sys
import cv2
import numpy as np

TAG = sys.argv[1] if len(sys.argv) > 1 else "d1"
A = np.array([[0.02893, 0.44620], [-0.60183, 0.02236]]); Bv = np.array([0.00332, -0.01764])
C45 = math.sqrt(0.5)
z = np.load(f"dense_{TAG}.npz", allow_pickle=True)
P = z["pose"].astype(float); c1 = z["c1"].astype(np.float32); n = len(P)
u, v = np.meshgrid(np.arange(80, dtype=np.float32), np.arange(60, dtype=np.float32))
hp = lambda a, s=3.0: a - cv2.GaussianBlur(a, (0, 0), s)
win = cv2.createHanningWindow((80, 60), cv2.CV_32F)


def ground_map(alt, df, dr, dz, dyaw, dp, drl, K=1.0, pitch_cam=None):
    Ak = A * K; Ai = np.linalg.inv(Ak)
    un, vn = (u - 40) * 0.025, (v - 30) / 30.0
    rx = Ak[0, 0] * un + Ak[0, 1] * vn + Bv[0]; ry = Ak[1, 0] * un + Ak[1, 1] * vn + Bv[1]
    den = np.maximum(C45 * (1 + ry), 0.08); zc = np.clip(alt / den, 4, 80)
    pf, pr, pd = zc * C45 * (1 - ry), zc * rx, zc * C45 * (1 + ry)
    qf, qr, qd = pf - df, pr - dr, pd + dz
    ct, st = math.cos(dyaw), math.sin(dyaw)
    f2, r2, d2 = qf * ct + qr * st, -qf * st + qr * ct, qd
    f3 = f2 - dp * d2; d3 = d2 + dp * f2 - drl * r2; r3 = r2 + drl * d2
    zc2 = C45 * (f3 + d3)
    rx2, ry2 = r3 / zc2, C45 * (d3 - f3) / zc2
    dx, dy = rx2 - Bv[0], ry2 - Bv[1]
    return (40 + 40 * (Ai[0, 0] * dx + Ai[0, 1] * dy)).astype(np.float32), (30 + 30 * (Ai[1, 0] * dx + Ai[1, 1] * dy)).astype(np.float32), pf


def run(K):
    rs = []
    for i in range(n):
        for j in range(i + 1, min(i + 8, n)):
            dn, de = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]; b = math.hypot(dn, de)
            if not (0.5 <= b <= 1.5) or abs(P[j, 12] - P[i, 12]) > 0.15 or abs(P[j, 9] - P[i, 9]) > 0.03: continue
            yaw = P[i, 9]; df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
            mx, my, pf = ground_map(P[i, 12], df, dr, P[j, 12] - P[i, 12], P[j, 9] - P[i, 9], P[j, 8] - P[i, 8], P[j, 7] - P[i, 7], K)
            Bw = cv2.remap(c1[j], mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            near = (pf < 14).astype(np.float32)
            a_h, b_h, raw = hp(c1[i]) * near, hp(Bw) * near, hp(c1[j]) * near
            (sx, sy), _ = cv2.phaseCorrelate(a_h, b_h, win)
            rs.append((np.corrcoef(a_h.ravel(), raw.ravel())[0, 1], np.corrcoef(a_h.ravel(), b_h.ravel())[0, 1], sx, sy, df, dr))
    r = np.array(rs)
    fw = np.abs(r[:, 4]) > np.abs(r[:, 5])
    return len(r), r[:, 0].mean(), r[:, 1].mean(), np.median(np.hypot(r[:, 2], r[:, 3])), np.median(np.hypot(r[fw, 2], r[fw, 3])), np.median(np.hypot(r[~fw, 2], r[~fw, 3]))


print("K     pairs  corr unwarped  corr ground-warped  median residual shift px (all / forward moves / sideways moves)")
for K in (0.7, 0.8, 0.9, 1.0, 1.1, 1.2):
    print("%.2f  %4d   %.3f          %.3f               %.2f / %.2f / %.2f" % ((K,) + run(K)))
