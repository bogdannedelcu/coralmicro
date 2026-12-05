#!/usr/bin/env python3
"""EXP-s280 step 8: does the board's pose predict the image motion of the ground?

For consecutive cam0 frames of a dense capture: measure the image shift (phase
correlation on the 80x60 frames) and fit   shift_px = A @ (d_fwd, d_right)/alt
+ B @ (d_pitch, d_roll), trying several pose time lags.  Compares A with the
constants in sentai_geom.cc and reports the residual, which is what the on-board
ground search has to absorb.  Needs OpenCV.
"""
import json, math, sys
import cv2
import numpy as np

z = np.load(sys.argv[1], allow_pickle=True)
t = z["t_board"].astype(np.float64) / 1000.0
P = z["pose"].astype(np.float64)   # valid,x,y,z,vx,vy,vz,roll,pitch,yaw,rel_alt,amsl,agl
c0 = z["c0"].astype(np.float32)
print("samples", len(t), "span %.1f s" % (t[-1] - t[0]), "median dt %.2f s" % np.median(np.diff(t)),
      "seq0 step median", int(np.median(np.diff(z["seq0"]))))

# ground truth vs board pose (host clock)
gt = np.array([json.loads(l) for l in open(sys.argv[1].replace(".npz", "_gtpoll.jsonl"))])
th = z["t_host"]
gx = np.interp(th, gt[:, 0], gt[:, 1]); gy = np.interp(th, gt[:, 0], gt[:, 2]); gz = np.interp(th, gt[:, 0], gt[:, 3])
dxb, dyb = P[:, 1] - P[0, 1], P[:, 2] - P[0, 2]
dxg, dyg = gx - gx[0], gy - gy[0]
ang = math.degrees(math.atan2(np.sum(dxb * dyg - dyb * dxg), np.sum(dxb * dxg + dyb * dyg)))
print("board-vs-AirSim track rotation %.2f deg, xy rms after removing offset %.2f m, agl-vs-(-z_gt) mean diff %.2f m"
      % (ang, math.sqrt(np.mean((dxb - dxg) ** 2 + (dyb - dyg) ** 2)), np.mean(P[:, 12] + gz)))

win = cv2.createHanningWindow((80, 60), cv2.CV_32F)
def hp(a): return a - cv2.GaussianBlur(a, (0, 0), 6.0)
meas, resp = [], []
for i in range(len(t) - 1):
    (sx, sy), r = cv2.phaseCorrelate(hp(c0[i]), hp(c0[i + 1]), win)
    meas.append((sx, sy)); resp.append(r)
meas = np.array(meas); resp = np.array(resp)

def feats(lag):
    tt = t + lag
    I = lambda k: np.interp(tt, t, P[:, k])
    x, y, alt, roll, pitch, yaw = I(1), I(2), I(12), I(7), I(8), np.unwrap(P[:, 9])
    yaw = np.interp(tt, t, yaw)
    dn, de = np.diff(x), np.diff(y)
    ym = 0.5 * (yaw[1:] + yaw[:-1]); am = 0.5 * (alt[1:] + alt[:-1])
    df = dn * np.cos(ym) + de * np.sin(ym); dr = -dn * np.sin(ym) + de * np.cos(ym)
    return df / am, dr / am, np.diff(pitch), np.diff(roll), np.diff(alt), np.diff(yaw), am

df, dr, dp, drl, dalt, dyaw, am = feats(0.0)
ok = (resp > 0.08) & (np.abs(dalt) < 0.12) & (np.abs(dyaw) < 0.03) & (np.hypot(meas[:, 0], meas[:, 1]) < 25)
print("usable pairs", int(ok.sum()), "of", len(ok), " median |shift| %.1f px" % np.median(np.hypot(*meas[ok].T)))

def fit(lag, use_att):
    df, dr, dp, drl, *_ = feats(lag)
    X = np.stack([df, dr] + ([dp, drl] if use_att else []), 1)[ok]
    Y = meas[ok]
    C, *_ = np.linalg.lstsq(X, Y, rcond=None)
    res = Y - X @ C
    return C, math.sqrt(np.mean(np.sum(res ** 2, 1))), res

code = np.array([[2.8022 * 40, 0.0348 * 40], [-0.1945 * 30, 3.3499 * 30]])   # px per (df/alt, dr/alt): tx row, ty row
df0, dr0, *_ = feats(0.0)
pred = np.stack([df0, dr0], 1)[ok] @ code.T
for sgn in ((1, 1), (-1, -1), (1, -1), (-1, 1)):
    e = meas[ok] - pred * np.array(sgn)
    print("  code model with sign", sgn, "rms residual %.2f px" % math.sqrt(np.mean(np.sum(e ** 2, 1))))
print("no-model rms (shift itself) %.2f px" % math.sqrt(np.mean(np.sum(meas[ok] ** 2, 1))))
for use_att in (False, True):
    best = min(((fit(l, use_att)[1], l) for l in np.arange(-1.0, 1.01, 0.05)))
    C, rms, res = fit(best[1], use_att)
    C0, rms0, _ = fit(0.0, use_att)
    print("fit attitude=%s: lag 0 -> rms %.2f px | best lag %+.2f s -> rms %.2f px, 90th pct %.2f px" %
          (use_att, rms0, best[1], rms, np.percentile(np.hypot(*res.T), 90)))
    print("   px per (fwd/alt, right/alt):  u: %+.1f %+.1f   v: %+.1f %+.1f   (code u: +112.1 +1.4  v: -5.8 +100.5 ; scene-homography model 104.7 / 104.9)"
          % (C[0, 0], C[1, 0], C[0, 1], C[1, 1]))
    if use_att:
        print("   px per rad (pitch, roll):     u: %+.0f %+.0f   v: %+.0f %+.0f   (geometry expects about 105 px/rad)" % (C[2, 0], C[3, 0], C[2, 1], C[3, 1]))
