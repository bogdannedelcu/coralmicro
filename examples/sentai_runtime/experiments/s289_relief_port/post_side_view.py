#!/usr/bin/env python3
"""EXP-s289: what stands near the pad at flight height (audit, pre-flight only).  The simulated nadir camera is
put at the pad, level, at several heights and headings; planar depth -> world points; prints the points
within RANGE m by height band, as a 0.25 m map.  Camera restored at the end.  Usage: post_side_view.py"""
import math, os, sys, time
import numpy as np, colosseum as airsim
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s280_geom_occupancy_eval"))
os.environ.setdefault("DENSE", "r5"); import eval_occupancy as E
RANGE = 5.0
c = airsim.MultirotorClient(); c.confirmConnection()
k = c.simGetGroundTruthKinematics(); p0 = k.position
if abs(p0.z_val) > 0.5: sys.exit("drone not on the ground")
N, Ee, Hh = [], [], []
try:
    for z in (3.0, 5.0, 7.0):
        for yaw in range(0, 360, 60):
            c.simSetCameraPose("bottom_center", airsim.Pose(airsim.Vector3r(0, 0, -z), airsim.to_quaternion(0.0, 0.0, math.radians(yaw))))
            time.sleep(0.4)
            r = c.simGetImages([airsim.ImageRequest("bottom_center", airsim.ImageType.DepthPlanar, True, False)])[0]
            ci = c.simGetCameraInfo("bottom_center")
            dep = np.array(r.image_data_float, np.float32).reshape(r.height, r.width)
            pos = np.array([ci.pose.position.x_val, ci.pose.position.y_val, ci.pose.position.z_val]); q = ci.pose.orientation
            n, e, h = E.depth_points(dep, pos, [q.w_val, q.x_val, q.y_val, q.z_val], ci.fov)
            N.append(n); Ee.append(e); Hh.append(h)
finally:
    c.simSetCameraPose("bottom_center", airsim.Pose(airsim.Vector3r(0, 0, 0.1), airsim.to_quaternion(math.radians(-89.5), 0.0, 0.0)))
    print("camera restored")
n = np.concatenate(N); e = np.concatenate(Ee); h = np.concatenate(Hh)
T = np.load(os.path.join(HERE, "truth_plaza.npz")); h = h - float(T["ground"])
pn, pe = p0.x_val, p0.y_val; near = np.hypot(n - pn, e - pe) < RANGE
np.savez_compressed(os.path.join(HERE, "post_side_points.npz"), n=n[near], e=e[near], h=h[near])
for lo, hi in ((2.5, 4.0), (4.0, 5.5), (5.5, 8.0)):
    m = near & (h >= lo) & (h < hi)
    print("height %.1f-%.1f m: %d points within %.0f m of the pad (%.2f, %.2f)" % (lo, hi, m.sum(), RANGE, pn, pe))
    if m.sum() == 0: continue
    g = np.zeros((40, 40), int); np.add.at(g, (np.clip(((n[m] - pn + RANGE) / 0.25).astype(int), 0, 39), np.clip(((e[m] - pe + RANGE) / 0.25).astype(int), 0, 39)), 1)
    for i in range(39, -1, -1): print("".join("#" if v > 3 else ("+" if v else ("O" if (i, j) == (20, 20) else ".")) for j, v in enumerate(g[i])))
