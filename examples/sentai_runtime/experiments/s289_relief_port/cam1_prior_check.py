#!/usr/bin/env python3
"""EXP-s289: how far is the pose prior off in the rectified cam-1 view?  For keyframe / neighbour pairs the
neighbour is warped by the prior exactly as sentai_relief does, then tracked with OpenCV pyramidal LK; the
residual shift of the good tracks is what the board's single-level 9x9 LK has to absorb (basin about 3 px).
Usage: cam1_prior_check.py <tag>   env F0 F1 KV as relief_run_cam1.py; CAM0=1 does the same on the nadir camera."""
import math, os, sys
import numpy as np, cv2
os.environ["SHOW"] = "0"; HERE = os.path.dirname(os.path.abspath(__file__))
tag = sys.argv[1]; CAM0 = os.environ.get("CAM0") == "1"
src = open(os.path.join(HERE, "relief_run_cam1.py")).read().split("air = P[:, 10] > 2.0")[0]
if CAM0: src = src.replace("sd_load.load(tag, LAG, 1)", "sd_load.load(tag, LAG, 0)")
exec(src)
if CAM0: KU, KV, U_OFF = 0.5607, 0.4205, 0.0
W, H = 160, 120; R = []; shares = []; DY = []
for s in range(60, len(P) - 1, 7):
    zs = P[s, 10]
    if zs < 3.5: continue
    for k in range(s - 1, max(0, s - 31), -1):
        tn, te = P[k, 1] - P[s, 1], P[k, 2] - P[s, 2]; b = math.hypot(tn, te)
        if abs(P[k, 10] - zs) > 0.35 or b < 0.08 * zs: continue
        if b > 0.18 * zs: break
        ims = cv2.resize(IMG[s], (W, H), interpolation=cv2.INTER_AREA) if CAM0 else rectify(cv2.GaussianBlur(IMG[s], (0, 0), 0.8), P[s, 7], P[s, 8])[0]
        imk = cv2.resize(IMG[k], (W, H), interpolation=cv2.INTER_AREA) if CAM0 else rectify(cv2.GaussianBlur(IMG[k], (0, 0), 0.8), P[k, 7], P[k, 8])[0]
        dyaw = P[k, 9] - P[s, 9]; cyk, syk = math.cos(P[k, 9]), math.sin(P[k, 9])
        du = (W / 2) * (tn * cyk + te * syk) / (KU * zs); dv = (H / 2) * (-tn * syk + te * cyk) / (KV * zs)
        if CAM0: du += 285.36 / 2 * (P[k, 8] - P[s, 8]); dv -= 285.36 / 2 * (P[k, 7] - P[s, 7])
        c, sn = math.cos(-dyaw), math.sin(-dyaw); pcx, pcy = W / 2 + 0.5 * U_OFF, H / 2
        M = np.array([[c, -sn, pcx - c * pcx + sn * pcy + du], [sn, c, pcy - sn * pcx - c * pcy + dv]], np.float32)   # dst(x) = src(M x)
        wk = cv2.warpAffine(imk, M, (W, H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        p0 = cv2.goodFeaturesToTrack(ims, 220, 0.01, 5)
        if p0 is None: break
        p0 = p0.reshape(-1, 2)
        p1, st, _ = cv2.calcOpticalFlowPyrLK(ims, wk, p0, None, winSize=(11, 11), maxLevel=3)
        pb, st2, _ = cv2.calcOpticalFlowPyrLK(wk, ims, p1, None, winSize=(11, 11), maxLevel=3)
        ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.abs(pb - p0).max(axis=1) < 0.5)
        shares.append(ok.mean())
        if ok.sum() >= 20: DY.append(abs(dyaw)); R.append((np.median(np.hypot(*(p1[ok] - p0[ok]).T)), np.percentile(np.hypot(*(p1[ok] - p0[ok]).T), 90), np.median((p1[ok] - p0[ok])[:, 0]), np.median((p1[ok] - p0[ok])[:, 1])))
        break
R = np.array(R)
print("%s %s: %d pairs | tracks kept by pyramid LK: median %.0f %% | residual shift after the prior: median of pair medians %.1f px, 90th pct of pairs %.1f px | within a pair 90th pct: %.1f px | mean along u %.1f px, along v %.1f px" % (
    tag, "cam 0" if CAM0 else "cam 1 rectified", len(R), 100 * np.median(shares), np.median(R[:, 0]), np.percentile(R[:, 0], 90), np.median(R[:, 1]), R[:, 2].mean(), R[:, 3].mean()))
DY = np.array(DY)
for lo, hi in ((0, 0.03), (0.03, 0.1), (0.1, 0.3), (0.3, 9)):
    m = (DY >= lo) & (DY < hi)
    if m.sum() > 3: print("  |yaw change| %.2f-%.2f rad: %3d pairs | residual median %.1f px, 90th pct %.1f px | mean u %.1f, v %.1f px" % (lo, hi, m.sum(), np.median(R[m, 0]), np.percentile(R[m, 0], 90), R[m, 2].mean(), R[m, 3].mean()))
