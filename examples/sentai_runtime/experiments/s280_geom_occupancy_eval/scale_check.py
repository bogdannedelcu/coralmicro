#!/usr/bin/env python3
"""EXP-s280 step 5: which nadir camera scale is right?

Measures the real image shift of the ground between two cam0 frames taken at
known PX4 positions (Neon's flatness_dataset, 640x480 JPEG, 3 altitudes) and
compares it with (a) the "Step 1" affine that sentai_geom.cc uses and (b) the
ChArUco rig calibration combined with an Unreal horizontal FOV of 115 deg.
Run with an interpreter that has OpenCV (e.g. ~/.venv/bin/python).
"""
import json, math, sys
import cv2
import numpy as np

D = sys.argv[1] if len(sys.argv) > 1 else (
    "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch/flatness_dataset")
STEP1 = np.array([[-0.3566, 0.0037], [-0.0207, -0.2983]])   # (df,dr)/h = STEP1 @ (un,vn)


def main():
    meta = {m["tag"]: m for m in json.load(open(D + "/meta.json"))}
    print("meta keys:", sorted(meta["alt06_A"].keys()))
    rows = []
    for tag in ("alt20", "alt12", "alt06"):
        A, B = meta[tag + "_A"], meta[tag + "_B"]
        dn, de = B["actual_dn"] - A["actual_dn"], B["actual_de"] - A["actual_de"]
        yaw = A["yaw_rad"]
        df = dn * math.cos(yaw) + de * math.sin(yaw)
        dr = -dn * math.sin(yaw) + de * math.cos(yaw)
        alt = 0.5 * (A["rel_m"] + B["rel_m"])
        a = cv2.imread(f"{D}/{tag}_A_ov_cam0.jpg", 0)
        b = cv2.imread(f"{D}/{tag}_B_ov_cam0.jpg", 0)
        s = cv2.SIFT_create(2000)
        ka, da = s.detectAndCompute(a, None)
        kb, db = s.detectAndCompute(b, None)
        g = [m for m, n in cv2.BFMatcher().knnMatch(da, db, k=2) if m.distance < 0.72 * n.distance]
        pa = np.float32([ka[m.queryIdx].pt for m in g])
        pb = np.float32([kb[m.trainIdx].pt for m in g])
        _, mask = cv2.findHomography(pa, pb, cv2.RANSAC, 2.0)
        inl = mask.ravel() > 0
        d = np.median(pb[inl] - pa[inl], axis=0)
        un, vn = d[0] / 320.0, d[1] / 240.0
        # a ground point moves by -(df,dr) relative to the drone
        p1 = np.linalg.solve(STEP1, np.array([-df / alt, -dr / alt]))
        rows.append((tag, alt, df, dr, math.degrees(B["yaw_rad"] - A["yaw_rad"]), int(inl.sum()), un, vn, p1))
        # implied scale (ground metres per altitude per normalised unit), dominant axis only
        print(f"{tag}: alt={alt:5.2f} m  move fwd={df:+.2f} right={dr:+.2f} m  dyaw={rows[-1][4]:+.2f} deg  inliers={inl.sum()}")
        print(f"   measured shift (un,vn)=({un:+.3f},{vn:+.3f})   Step-1 model predicts ({p1[0]:+.3f},{p1[1]:+.3f})")
        if abs(un) > 0.02:
            print(f"   implied |fwd/h per un| = {abs(df / alt / un):.3f}   (Step-1 0.357, ChArUco+115deg 1.94)")
        if abs(vn) > 0.02:
            print(f"   implied |right/h per vn| = {abs(dr / alt / vn):.3f}   (Step-1 0.298, ChArUco+115deg 1.46)")


if __name__ == "__main__":
    main()
