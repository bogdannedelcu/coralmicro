#!/usr/bin/env python3
"""EXP-s289: height map of the whole plaza from the simulator (audit only, never fed to the board).

With the drone on the ground, the simulated nadir camera is moved over a grid of positions at HEIGHT m and
its planar depth is turned into world points; each 0.5 m cell keeps the highest point.  The camera is put
back (x 0, y 0, z 0.1, pitch -89.5) at the end, as check_hil_prereqs.py --fix-nadir-gimbal does.
Usage (OpenCV python, PYTHONPATH = Colosseum PythonClient): truth_heightmap.py [half_m=24] [step_m=8]
  -> truth_plaza.npz: h (north, east; NaN = not seen), n0, e0, cell, ground (world up of the ground level)"""
import math, os, sys, time
import numpy as np, colosseum as airsim
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s280_geom_occupancy_eval"))
os.environ.setdefault("DENSE", "r5"); import eval_occupancy as E
HALF = float(sys.argv[1]) if len(sys.argv) > 1 else 24.0; STEP = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
HEIGHT, CELL = 14.0, 0.5
c = airsim.MultirotorClient(); c.confirmConnection()
k = c.simGetGroundTruthKinematics(); p0 = k.position; o = k.orientation
if abs(p0.z_val) > 0.5: sys.exit("drone not on the ground (z %.2f): not moving the camera" % p0.z_val)
yaw = math.atan2(2 * (o.w_val * o.z_val + o.x_val * o.y_val), 1 - 2 * (o.y_val ** 2 + o.z_val ** 2))
N, Ee, Hh = [], [], []
try:
    for dn in np.arange(-HALF, HALF + 0.1, STEP):
        for de in np.arange(-HALF, HALF + 0.1, STEP):
            bx = dn * math.cos(yaw) + de * math.sin(yaw); by = -dn * math.sin(yaw) + de * math.cos(yaw)
            c.simSetCameraPose("bottom_center", airsim.Pose(airsim.Vector3r(bx, by, -HEIGHT), airsim.to_quaternion(math.radians(-89.5), 0.0, 0.0)))
            time.sleep(0.4)
            r = c.simGetImages([airsim.ImageRequest("bottom_center", airsim.ImageType.DepthPlanar, True, False)])[0]
            ci = c.simGetCameraInfo("bottom_center")
            dep = np.array(r.image_data_float, np.float32).reshape(r.height, r.width)
            pos = np.array([ci.pose.position.x_val, ci.pose.position.y_val, ci.pose.position.z_val]); q = ci.pose.orientation
            n, e, h = E.depth_points(dep, pos, [q.w_val, q.x_val, q.y_val, q.z_val], ci.fov)
            N.append(n); Ee.append(e); Hh.append(h)
            print("camera at world (%.1f, %.1f, %.1f): %d points, fov %.0f, %dx%d" % (pos[0], pos[1], pos[2], len(n), ci.fov, r.width, r.height), flush=True)
finally:
    c.simSetCameraPose("bottom_center", airsim.Pose(airsim.Vector3r(0, 0, 0.1), airsim.to_quaternion(math.radians(-89.5), 0.0, 0.0)))
    print("camera restored", flush=True)
n = np.concatenate(N); e = np.concatenate(Ee); h = np.concatenate(Hh)
n0 = math.floor(n.min() / CELL) * CELL; e0 = math.floor(e.min() / CELL) * CELL
gi = ((n - n0) / CELL).astype(int); gj = ((e - e0) / CELL).astype(int)
g = np.full((gi.max() + 1, gj.max() + 1), -np.inf); np.maximum.at(g, (gi, gj), h)
cnt = np.zeros(g.shape); np.add.at(cnt, (gi, gj), 1); g[cnt < 4] = np.nan
ground = float(np.nanmedian(g)); g -= ground
np.savez_compressed(os.path.join(HERE, "truth_plaza.npz"), h=g.astype(np.float32), n0=n0, e0=e0, cell=CELL, ground=ground)
print("cells %d of %d | ground level %.2f m | >= 0.4 m: %d cells | max %.1f m" % (np.isfinite(g).sum(), g.size, ground, (g >= 0.4).sum(), np.nanmax(g)))
