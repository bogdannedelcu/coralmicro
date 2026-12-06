#!/usr/bin/env python3
"""EXP-s287/s288: delay between what the camera shows and the PX4 pose the board holds, from an SD capture.
Image side (no pose used): rotation and shift between consecutive frames of the nadir camera (ECC, Euclidean
model, 160x120).  Pose side: yaw rate and body-frame horizontal velocity x f / height from the poses stamped
into the records, on the board's clock.
For every candidate lag the pose curves are read at (frame time - lag) and compared with the image curves:
  yaw   : correlation of image rotation rate with yaw rate (sign free)
  shift : R^2 of a least-squares 2x2 map from body velocity to image shift rate (camera mounting free)
The lag with the best score is the delay of the image relative to the pose (positive = the image is late).
Usage: sync_lag.py <tag> [cam=0] [t_from_s t_to_s]"""
import glob, os, sys
import numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hirec as HR
tag = sys.argv[1]; cam = int(sys.argv[2]) if len(sys.argv) > 2 else 0
D = HR.parse(sorted(glob.glob("sd_%s/*.bin" % tag)))
# pose time line from the records of both cameras (attitude and position as held at each frame)
o = np.argsort(D["tick"]); T = D["tick"][o] / 1000.0; P = D["pose"][o]
yaw = np.unwrap(P[:, 8]); vb_x = P[:, 3] * np.cos(P[:, 8]) + P[:, 4] * np.sin(P[:, 8]); vb_y = -P[:, 3] * np.sin(P[:, 8]) + P[:, 4] * np.cos(P[:, 8])
h = np.maximum(P[:, 9], 1.0); F = 70.7 * 2.0                      # focal length in px at 160x120
k = D["cam"] == cam; img = D["img"][k]; t = D["tick"][k] / 1000.0
if len(sys.argv) > 4: t0 = t[0]; m = (t - t0 >= float(sys.argv[3])) & (t - t0 <= float(sys.argv[4])); img = img[m]; t = t[m]
small = [cv2.GaussianBlur(cv2.resize(f, (160, 120), interpolation=cv2.INTER_AREA), (5, 5), 0).astype(np.float32) for f in img]
crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-4)
rot = []; sh = []; tm = []; dts = []
for i in range(1, len(small)):
    dt = t[i] - t[i - 1]
    if not 0.05 < dt < 0.4: continue
    try:
        cc, W = cv2.findTransformECC(small[i - 1], small[i], np.eye(2, 3, dtype=np.float32), cv2.MOTION_EUCLIDEAN, crit, None, 5)
    except cv2.error:
        continue
    if cc < 0.5: continue
    a = np.arctan2(W[1, 0], W[0, 0])
    c = np.array([79.5, 59.5]); d = W[:, :2] @ c + W[:, 2] - c    # shift of the image centre
    rot.append(a / dt); sh.append(d / dt); tm.append(0.5 * (t[i] + t[i - 1])); dts.append(dt)
rot = np.array(rot); sh = np.array(sh); tm = np.array(tm)
fly = np.interp(tm, T, h) > 3.0
rot, sh, tm = rot[fly], sh[fly], tm[fly]
print("cam %d: %d frame pairs registered in flight above 3 m; frame spacing median %.0f ms" % (cam, len(tm), 1000 * np.median(dts)))
lags = np.arange(-0.30, 0.801, 0.01)
def yaw_rate(tq, w=0.07): return (np.interp(tq + w, T, yaw) - np.interp(tq - w, T, yaw)) / (2 * w)
Cy = []; Cs = []
for L in lags:
    q = tm - L
    Cy.append(abs(np.corrcoef(rot, yaw_rate(q))[0, 1]))
    X = np.stack([np.interp(q, T, vb_x) * F / np.interp(q, T, h), np.interp(q, T, vb_y) * F / np.interp(q, T, h)], 1)
    still = np.abs(yaw_rate(q)) < 0.05                           # shift test on frames without rotation
    A, res, _, _ = np.linalg.lstsq(X[still], sh[still], rcond=None)
    Cs.append(1.0 - ((sh[still] - X[still] @ A) ** 2).sum() / ((sh[still] - sh[still].mean(0)) ** 2).sum())
Cy = np.array(Cy); Cs = np.array(Cs)
for name, C in (("yaw rotation", Cy), ("ground shift", Cs)):
    b = int(np.argmax(C)); near = np.where(C > C[b] - 0.01)[0]
    print("%s: best lag %+.2f s (score %.3f; at lag 0: %.3f); scores within 0.01 of the best: %+.2f .. %+.2f s" %
          (name, lags[b], C[b], C[np.argmin(np.abs(lags))], lags[near[0]], lags[near[-1]]))
    print("   score by lag:", " ".join("%+.1f:%.2f" % (l, c) for l, c in zip(lags[::10], C[::10])))
    for qn, part in enumerate(np.array_split(np.arange(len(tm)), 3)):   # stability over three thirds
        if name == "yaw rotation": Cq = [abs(np.corrcoef(rot[part], yaw_rate(tm[part] - L))[0, 1]) for L in lags]
        else:
            Cq = []
            for L in lags:
                q = tm[part] - L; X = np.stack([np.interp(q, T, vb_x) * F / np.interp(q, T, h), np.interp(q, T, vb_y) * F / np.interp(q, T, h)], 1)
                A, *_ = np.linalg.lstsq(X, sh[part], rcond=None); Cq.append(1.0 - ((sh[part] - X @ A) ** 2).sum() / ((sh[part] - sh[part].mean(0)) ** 2).sum())
        print("   third %d: best lag %+.2f s (score %.2f)" % (qn, lags[int(np.nanargmax(Cq))], np.nanmax(Cq)))
