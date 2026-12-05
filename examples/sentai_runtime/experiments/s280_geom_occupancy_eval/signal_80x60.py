#!/usr/bin/env python3
"""EXP-s280 step 9: is there enough obstacle signal in two 80x60 nadir frames at all?

Image-space test, independent of the voxel map: at every stop of a dense capture take the frame A at the
stop and a frame B about 1 m earlier, align the ground (image-based: phase correlation; or pose-based: the
firmware model), and score each pixel of A by how badly B matches it.  Ground truth per pixel = height above
ground from the AirSim nadir DepthPlanar taken at the stop.  Reports ROC AUC (0.5 = chance) for several scores.
Needs OpenCV.  AirSim is used offline only.
"""
import glob, json, math, sys
import cv2
import numpy as np

TAG = sys.argv[1] if len(sys.argv) > 1 else "d1"
z = np.load(f"dense_{TAG}.npz", allow_pickle=True)
P = z["pose"].astype(float); th = z["t_host"]; c0 = z["c0"].astype(np.float32)
KU, KV = 0.5607, 0.4205            # tan half-FOV along u (80 px) and v (60 px)


def auc(y, s):
    o = np.argsort(s); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)


def gt_height(g):
    dep = g["bot_dep"]; H, W = dep.shape
    fd = (W / 2) / math.tan(math.radians(float(np.ravel(g["bot_fov"])[0]) / 2))
    gnd = np.percentile(dep[dep < 60], 90)
    hgt = gnd - dep
    u, v = np.meshgrid(np.arange(80), np.arange(60))
    un, vn = (u - 39.5) / 40.0, (v - 29.5) / 30.0
    fwd, rgt = -KU * un, -KV * vn                  # -u = forward, -v = right
    xd = np.clip(np.round(W / 2 - 0.5 + rgt * fd), 0, W - 1).astype(int)
    yd = np.clip(np.round(H / 2 - 0.5 - fwd * fd), 0, H - 1).astype(int)
    return hgt[yd, xd], gnd


def hp(a, s=3.0): return a - cv2.GaussianBlur(a, (0, 0), s)


def shift(img, dx, dy):
    M = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(img, M, (80, 60), flags=cv2.INTER_LINEAR, borderValue=np.nan)


win = cv2.createHanningWindow((80, 60), cv2.CV_32F)
res = []
for fn in sorted(glob.glob(f"dense_{TAG}_gt_[0-9]*.npz")):
    g = np.load(fn); tk = float(g["t"])
    ia = int(np.argmin(np.abs(th - tk)))
    h, gnd = gt_height(g)
    for ib in range(ia - 1, max(ia - 14, -1), -1):
        b = math.hypot(P[ia, 1] - P[ib, 1], P[ia, 2] - P[ib, 2])
        if abs(P[ia, 12] - P[ib, 12]) < 0.15 and 0.8 <= b <= 1.8 and abs(P[ia, 9] - P[ib, 9]) < 0.03: break
    else:
        continue
    A, B = c0[ia], c0[ib]
    (sx, sy), r = cv2.phaseCorrelate(hp(A, 6), hp(B, 6), win)       # B(x + s) ~ A(x) on the ground
    yaw = P[ia, 9]; dn, de = P[ib, 1] - P[ia, 1], P[ib, 2] - P[ia, 2]; alt = P[ia, 12]
    df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
    px, py = 40 / KU * df / alt, 30 / KV * dr / alt                   # pose-predicted shift (model)
    out = {}
    for name, (dx, dy) in (("image-aligned", (sx, sy)), ("pose-aligned", (px, py))):
        Bw = shift(B, -dx, -dy)
        d = np.abs(hp(A) - hp(Bw)); d = cv2.blur(np.nan_to_num(d, nan=0.0), (3, 3))
        valid = ~np.isnan(Bw) & (np.abs(h) < 4)
        obs = valid & (h > 0.5); flat = valid & (h < 0.15); ev = obs | flat
        out[name] = auc(obs[ev], d[ev])
    tex = cv2.blur(np.abs(hp(A)), (3, 3))
    out["texture only (1 frame)"] = auc(obs[ev], tex[ev])
    res.append(out)
    print(f"{fn[-9:-4]} agl={alt:.1f} baseline={b:.2f} m ({math.hypot(px,py):.1f} px) image shift=({sx:+.1f},{sy:+.1f}) pose shift=({px:+.1f},{py:+.1f}) "
          f"obstacle px={int(obs.sum())} flat px={int(flat.sum())} | AUC " + "  ".join(f"{k}: {v:.3f}" for k, v in out.items()))
if res:
    print("MEAN AUC  " + "  ".join(f"{k}: {np.mean([r[k] for r in res]):.3f}" for k in res[0]))
