#!/usr/bin/env python3
"""EXP-s289: independent check of the forward-camera (cam 1) ground model before porting anything.

Model and parameters: AgentNeon's 9-parameter self-calibration (s287.../agent2/m4_cam1_fullcalib.py,
cam1_fullmodel_s4.json), imported unchanged.  Test: corners tracked between two cam-1 frames 0.5-2 m apart
are projected onto the ground with each frame's pose; on the ground plane both must land on the same spot.
Reported: median disagreement in metres and as a share of the baseline, per distance band ahead.
Usage (OpenCV python): cam1_check.py <tag> [model_tag=s4]"""
import json, os, sys
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(HERE, "..", "s287_local_map_forgetting"); A2 = os.path.join(S287, "agent2")
tag = sys.argv[1]; mtag = sys.argv[2] if len(sys.argv) > 2 else "s4"
sys.path.insert(0, S287); sys.path.insert(0, A2); sys.argv = [sys.argv[0], tag]
import sd_load, m4_cam1_fullcalib as M
p = json.load(open(os.path.join(A2, "cam1_fullmodel_%s.json" % mtag)))["p"]
CAM = int(os.environ.get("CAM", "1"))                  # CAM=0: same test on the nadir camera with its calibrated model (reference bar)
P, IMG, TH, info = sd_load.load(tag, 0.25, CAM)
def ground(pts, q):
    if CAM == 0:                                       # nadir pinhole as in s287 m_c_tracks.ab(): tilt shifts the image by 285.4 px/rad
        uc = pts[:, 0] - 285.4 * q[8]; vc = pts[:, 1] + 285.4 * q[7]
        f = -0.5607 * (uc - 159.5) / 160.0 * q[10]; r = -0.4205 * (vc - 119.5) / 120.0 * q[10]
        cy, sy = np.cos(q[9]), np.sin(q[9])
        return q[1] + f * cy - r * sy, q[2] + f * sy + r * cy, np.full(len(pts), 3.0), np.ones(len(pts), bool)
    un = (pts[:, 0] - 159.5) / 160.0; vn = (pts[:, 1] - 119.5) / 120.0
    return M.cam1_ground(p, un, vn, q[1], q[2], q[10], q[7], q[8], q[9])
rows = []
for i in range(0, len(P) - 12, 6):
    if P[i, 10] < 3.0: continue
    for j in range(i + 3, min(len(P), i + 40), 3):
        b = float(np.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]))
        if b < 0.5: continue
        if b > 2.0 or abs(P[j, 10] - P[i, 10]) > 0.4: break
        c = cv2.goodFeaturesToTrack(IMG[i], 150, 0.01, 6)
        if c is None: break
        c = c.reshape(-1, 2).astype(np.float32)
        q1, st, _ = cv2.calcOpticalFlowPyrLK(IMG[i], IMG[j], c, None, winSize=(15, 15), maxLevel=3)
        q0, st2, _ = cv2.calcOpticalFlowPyrLK(IMG[j], IMG[i], q1, None, winSize=(15, 15), maxLevel=3)
        ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.abs(q0 - c).max(axis=1) < 0.7)
        if ok.sum() < 10: break
        n0, e0, f0, k0 = ground(c[ok], P[i]); n1, e1, f1, k1 = ground(q1[ok], P[j]); k = k0 & k1
        for a in np.where(k)[0]: rows.append((f0[a], float(np.hypot(n1[a] - n0[a], e1[a] - e0[a])), b))
        break
R = np.array(rows); print("%s cam %d, model" % (tag, CAM)) if False else print("%s cam, model fitted on %s: %d tracks" % (tag, mtag, len(R)))
for lo, hi in ((0.5, 3), (3, 6), (6, 9), (9, 13)):
    m = (R[:, 0] >= lo) & (R[:, 0] < hi)
    if m.sum() > 20: print("  ahead %4.1f-%4.1f m: %6d tracks | median disagreement %.3f m = %4.1f %% of the baseline | 80th percentile %.3f m" % (lo, hi, m.sum(), np.median(R[m, 1]), 100 * np.median(R[m, 1] / R[m, 2]), np.percentile(R[m, 1], 80)))
