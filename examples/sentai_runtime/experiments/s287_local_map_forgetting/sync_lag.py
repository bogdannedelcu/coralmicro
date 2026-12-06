#!/usr/bin/env python3
"""EXP-s287/s288: delay between what the camera shows and the PX4 pose the board holds, from an SD capture.
Image side: ground speed in the image from the shift between consecutive frames (phase correlation, no pose).
Pose side: horizontal speed reported by PX4 times f / height, at the tick the board received it.
The two curves are slid against each other; the lag with the highest correlation is the delay of the image
relative to the pose as received on the board (positive = the image is late).
Usage: sync_lag.py <tag> [cam=0]"""
import glob, os, sys
import numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hirec as HR
tag = sys.argv[1]; cam = int(sys.argv[2]) if len(sys.argv) > 2 else 0
D = HR.parse(sorted(glob.glob("sd_%s/*.bin" % tag)))
k = D["cam"] == cam
img = D["img"][k]; t = D["tick"][k] / 1000.0; P = D["pose"][k]; pt = D["pose_t"][k] / 1000.0
win = cv2.createHanningWindow((320, 240), cv2.CV_32F)
sp = np.zeros(len(img) - 1); resp = np.zeros(len(img) - 1)
prev = img[0].astype(np.float32)
for i in range(1, len(img)):
    cur = img[i].astype(np.float32)
    (dx, dy), r = cv2.phaseCorrelate(prev, cur, win)
    dt = t[i] - t[i - 1]
    sp[i - 1] = np.hypot(dx, dy) / dt if 0.05 < dt < 0.4 else np.nan; resp[i - 1] = r
    prev = cur
tm = 0.5 * (t[1:] + t[:-1])
# pose-side speed curve on its own time base (tick of reception), one sample per distinct message
u, ui = np.unique(pt, return_index=True)
v = np.hypot(P[ui, 3], P[ui, 4]); h = np.maximum(P[ui, 9], 1.0)
pred = v * (70.7 * 4.0) / h                      # px/s at 320x240, nadir
fly = (np.interp(tm, u, h) > 3.0) & np.isfinite(sp) & (resp > 0.05)
print("cam %d: %d frame pairs, %d usable in flight above 3 m; image speed median %.1f px/s, predicted %.1f px/s" %
      (cam, len(sp), fly.sum(), np.nanmedian(sp[fly]), np.median(np.interp(tm[fly], u, pred))))
lags = np.arange(-0.4, 1.21, 0.02); C = []
for L in lags:
    q = np.interp(tm[fly] - L, u, pred)
    C.append(np.corrcoef(sp[fly], q)[0, 1])
C = np.array(C); b = int(np.argmax(C))
print("correlation by lag (s):", " ".join("%.1f:%.2f" % (l, c) for l, c in zip(lags[::5], C[::5])))
print("best lag %.2f s (correlation %.3f); at lag 0 the correlation is %.3f" % (lags[b], C[b], C[np.argmin(np.abs(lags))]))
half = np.where(C > C[b] - 0.01)[0]
print("lags within 0.01 of the best correlation: %.2f .. %.2f s" % (lags[half[0]], lags[half[-1]]))
# stability: the same estimate on four quarters of the flight
idx = np.where(fly)[0]
for qn, part in enumerate(np.array_split(idx, 4)):
    Cq = [np.corrcoef(sp[part], np.interp(tm[part] - L, u, pred))[0, 1] for L in lags]
    print("  quarter %d: best lag %.2f s (correlation %.2f)" % (qn, lags[int(np.argmax(Cq))], max(Cq)))
