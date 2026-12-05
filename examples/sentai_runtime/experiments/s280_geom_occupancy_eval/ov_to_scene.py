#!/usr/bin/env python3
"""EXP-s280 step 5b: nadir camera model from one frame, no motion needed.

SIFT homography between the 640x480 cam0 frame and the AirSim bottom_center
Scene image saved at the same pose (Neon's flatness_dataset).  Gives the zoom,
centre and rotation of what the board sees inside the AirSim image.  Offline
use of AirSim only.  Needs OpenCV (~/.venv/bin/python).
"""
import math, sys
import cv2
import numpy as np

D = "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch/flatness_dataset"
SCENE_FOV_DEG = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0   # not recorded in this dataset; later ones record 90


def homography(a, b):
    cl = cv2.createCLAHE(2.5, (8, 8))
    s = cv2.SIFT_create(1500)
    k1, d1 = s.detectAndCompute(cl.apply(a), None)
    k2, d2 = s.detectAndCompute(cl.apply(b), None)
    g = [m for m, n in cv2.BFMatcher().knnMatch(d1, d2, k=2) if m.distance < 0.72 * n.distance]
    p1 = np.float32([k1[m.queryIdx].pt for m in g]).reshape(-1, 1, 2)
    p2 = np.float32([k2[m.trainIdx].pt for m in g]).reshape(-1, 1, 2)
    H, mask = cv2.findHomography(p1, p2, cv2.RANSAC, 4.0)
    return H, int(mask.sum())


for tag in ("alt20_A", "alt12_A", "alt06_A"):
    scene = cv2.cvtColor(np.load(f"{D}/{tag}_gt_cam0_rgb.npy")[:, :, :3], cv2.COLOR_BGR2GRAY)
    up = cv2.rotate(cv2.imread(f"{D}/{tag}_ov_cam0.jpg", 0), cv2.ROTATE_90_CLOCKWISE)   # 480 wide x 640 tall
    H, inl = homography(up, scene)
    c = cv2.perspectiveTransform(np.float32([[[240, 320]], [[240, 0]], [[240, 640]], [[0, 320]], [[480, 320]]]), H).reshape(-1, 2)
    s_long, s_short = np.linalg.norm(c[2] - c[1]) / 640, np.linalg.norm(c[4] - c[3]) / 480
    tilt = math.degrees(math.atan2(c[2, 0] - c[1, 0], c[2, 1] - c[1, 1]))
    f = (scene.shape[1] * 0.5) / math.tan(math.radians(SCENE_FOV_DEG * 0.5))
    print(f"{tag}: inliers={inl} zoom long={s_long:.3f} short={s_short:.3f} scene px per board px, "
          f"centre=({c[0,0]-scene.shape[1]/2:+.0f},{c[0,1]-scene.shape[0]/2:+.0f}) px, tilt={tilt:+.1f} deg -> "
          f"ground/height per un={320*s_long/f:.3f} per vn={240*s_short/f:.3f}  (code: 0.357 / 0.298)")
