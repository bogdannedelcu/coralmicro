#!/usr/bin/env python3
"""EXP-s280 step 10: how much resolution does the motion-stereo obstacle signal need?

Neon's validated benchmark (depth_bench/eval_safe_landing.py, 640x480 cam0 pairs at 20 / 12 / 6 m with AirSim
height truth) re-run with the two frames reduced to 320x240, 160x120 and 80x60 before the residual is computed.
Ground alignment is the full-resolution SIFT homography in every case, so this isolates the resolution of the
residual from the quality of the alignment.  Also prints the one-frame texture baseline.  Needs OpenCV.
"""
import sys
import cv2
import numpy as np

S = "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch"
sys.path.insert(0, S + "/depth_bench")
import eval_safe_landing as E   # noqa: E402

D = S + "/flatness_dataset"
print("rows: altitude | columns: AUC of obstacle (>0.25 m) vs flat (<=0.15 m) pixels")
print("%-6s %-9s " % ("alt", "obst %") + " ".join("%-22s" % ("%dx%d  motion / texture" % (640 // k, 480 // k)) for k in (1, 2, 4, 8)))
for a, b in (("alt20_A", "alt20_B"), ("alt12_A", "alt12_B"), ("alt06_A", "alt06_B")):
    A = cv2.rotate(cv2.imread(f"{D}/{a}_ov_cam0.jpg"), cv2.ROTATE_90_CLOCKWISE)
    B = cv2.rotate(cv2.imread(f"{D}/{b}_ov_cam0.jpg"), cv2.ROTATE_90_CLOCKWISE)
    dp, v_gt, _ = E.align_gt_depth_to_ov(A, np.load(f"{D}/{a}_gt_cam0_rgb.npy"), np.load(f"{D}/{a}_gt_cam0_depth.npy"))
    h = E.fit_ground_plane_residual(dp, v_gt, invert=False)
    obs, flat = h > 0.25, h <= 0.15
    gA, gB = cv2.cvtColor(A, cv2.COLOR_BGR2GRAY), cv2.cvtColor(B, cv2.COLOR_BGR2GRAY)
    cl = cv2.createCLAHE(2.5, (8, 8)); sift = cv2.SIFT_create(1200)
    kA, dA = sift.detectAndCompute(cl.apply(gA), None); kB, dB = sift.detectAndCompute(cl.apply(gB), None)
    good = [m for m, n in cv2.BFMatcher().knnMatch(dB, dA, k=2) if m.distance < 0.72 * n.distance]
    Hm, _ = cv2.findHomography(np.float32([kB[m.queryIdx].pt for m in good]), np.float32([kA[m.trainIdx].pt for m in good]), cv2.RANSAC, 2.0)
    Hh, Ww = gA.shape
    wB = cv2.warpPerspective(gB, Hm, (Ww, Hh))
    wm = cv2.erode((cv2.warpPerspective(np.full((Hh, Ww), 255, np.uint8), Hm, (Ww, Hh)) > 128).astype(np.uint8), np.ones((21, 21), np.uint8)) > 0
    cells = []
    for k in (1, 2, 4, 8):
        sz = (Ww // k, Hh // k)
        a_s = cv2.resize(gA, sz, interpolation=cv2.INTER_AREA); b_s = cv2.resize(wB, sz, interpolation=cv2.INTER_AREA)
        m_s = cv2.resize(wm.astype(np.uint8), sz, interpolation=cv2.INTER_NEAREST) > 0
        win = max(3, (15 // k) | 1)
        fa = a_s.astype(np.float32) - cv2.GaussianBlur(a_s.astype(np.float32), (0, 0), max(1.0, 3.0 / k * 1.0 + 0.5))
        fb = b_s.astype(np.float32) - cv2.GaussianBlur(b_s.astype(np.float32), (0, 0), max(1.0, 3.0 / k * 1.0 + 0.5))
        sc = cv2.boxFilter(np.abs(fa - fb), -1, (win, win)); tx = cv2.boxFilter(np.abs(fa), -1, (win, win))
        sc = cv2.resize(sc, (Ww, Hh), interpolation=cv2.INTER_NEAREST); tx = cv2.resize(tx, (Ww, Hh), interpolation=cv2.INTER_NEAREST)
        ev = v_gt & wm & (obs | flat)
        cells.append("%.3f / %.3f" % (E.roc_auc(obs[ev], sc[ev]), E.roc_auc(obs[ev], tx[ev])))
    print("%-6s %-9.1f " % (a[3:5] + " m", 100 * obs[ev].mean()) + " ".join("%-22s" % c for c in cells))
