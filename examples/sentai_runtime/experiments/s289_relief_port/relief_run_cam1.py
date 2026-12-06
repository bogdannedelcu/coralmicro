#!/usr/bin/env python3
"""EXP-s289: the forward camera (cam 1, about 40 deg down) through the SAME solver as the nadir camera.

Idea: resample each cam-1 frame into the view a nadir pinhole camera at the same position would have of the
ground AHEAD (ground-plane rectification with the frame's roll / pitch).  In such a view a point at height h
moves against the ground by h / (z - h) times the baseline exactly as in a real nadir view (plane +
parallax does not depend on the tilt of the camera), so sentai_relief runs unchanged with other camera
constants: KU, KV (ground span per unit height) and a principal point U_OFF pixels behind the image.
Camera model: AgentNeon's 9-parameter cam-1 self-calibration (cam1_fullmodel_s4.json), inverted here.
Usage (OpenCV python): relief_run_cam1.py <tag>      env: F0 F1 (forward range per unit height), SHOW=1
  -> grid_<tag>_cam1_q85/q90.npz, hist_<tag>_cam1.bin; scores against the flight truth."""
import json, math, os, struct, subprocess, sys
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(HERE, "..", "s287_local_map_forgetting"); sys.path.insert(0, S287)
import sd_load, score_grid as SG
tag = sys.argv[1]
F0, F1 = float(os.environ.get("F0", "0.36")), float(os.environ.get("F1", "1.96"))   # forward of the nearest / farthest image row, per metre of height
KU = (F1 - F0) / 2.0 * 160.0 / 159.5; KV = 0.75 * KU * float(os.environ.get("WIDE", "1"));   # square ground pixels (WIDE=1): the solver turns the image rigidly for a yaw change
U_OFF = F1 * 160.0 / KU - 159.5               # f = -KU (u - U_OFF - 159.5) / 160
SKU, SKV = float(os.environ.get("SKU", "1")), float(os.environ.get("SKV", "1"))   # test: tell the solver a ground scale other than the one the view was built with
GRID, BINS, CELL, H_LO, BIN = 128, 44, 0.5, -0.8, 0.1
sx, sy, cx, cy, k1, p_cam, r_cam, y_cam, att = json.load(open(os.path.join(S287, "agent2", "cam1_fullmodel_%s.json" % os.environ.get("MODEL", "s4"))))["p"]
LAG = float(os.environ.get("LAG", "0.25")); SUF = os.environ.get("SUF", "cam1")
P, IMG, TH, info = sd_load.load(tag, LAG, 1)
U, V = np.meshgrid(np.arange(160), np.arange(120)); u = (U + 0.5) * 2 - 0.5; v = (V + 0.5) * 2 - 0.5
Fv = -KU * (u - U_OFF - 159.5) / 160.0; Rv = -KV * (v - 119.5) / 120.0               # ground forward / right per unit height, level frame
def rectify(img, roll, pitch):
    ro, pi = roll * att, pitch * att; cr, sr, cp, sp = math.cos(ro), math.sin(ro), math.cos(pi), math.sin(pi)
    f1, r1, d1 = Fv, Rv, 1.0                                                           # level ray -> body ray (inverse of the attitude step)
    f = cp * f1 - sp * d1; m = sp * f1 + cp * d1; r = cr * r1 + sr * m; d = -sr * r1 + cr * m
    cyc, syc = math.cos(y_cam), math.sin(y_cam); f0 = cyc * f + syc * r; r0 = -syc * f + cyc * r   # mounting yaw
    ct, st = math.cos(p_cam), math.sin(p_cam); rz = ct * f0 + st * d; ry1 = -st * f0 + ct * d; rx1 = r0   # tilt
    crc, src = math.cos(r_cam), math.sin(r_cam); rx = crc * rx1 + src * ry1; ry = -src * rx1 + crc * ry1  # roll about the axis
    ok = rz > 0.05; rx = rx / np.maximum(rz, 0.05); ry = ry / np.maximum(rz, 0.05)
    dv = rx / sx; du = -ry / sy
    for _ in range(2):                                                                 # radial term (tiny): fixed point
        rad = 1.0 + k1 * (du * du + dv * dv); dv = rx / (sx * rad); du = -ry / (sy * rad)
    mx = ((du + cx) * 160.0 + 159.5).astype(np.float32); my = ((dv + cy) * 120.0 + 119.5).astype(np.float32)
    out = cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return out, ok & (mx >= 0) & (mx <= 319) & (my >= 0) & (my <= 239)
if os.environ.get("SHOW") == "1":
    k = int(np.argmax(P[:, 10] > 4.5)) + 40; o, ok = rectify(cv2.GaussianBlur(IMG[k], (0, 0), 0.8), P[k, 7], P[k, 8]); o = o.copy(); o[~ok] = 0
    cv2.imwrite(os.path.join(HERE, "cam1_rect_%s.png" % tag), np.hstack([cv2.resize(IMG[k], (160, 120)), o])); print("valid share %.0f %%" % (100 * ok.mean())); sys.exit(0)
air = P[:, 10] > 2.0
n0 = math.floor(P[air, 1].min() / CELL) * CELL - 16.0; e0 = math.floor(P[air, 2].min() / CELL) * CELL - 16.0
if "ORIGIN" in os.environ: n0, e0 = [float(v) for v in os.environ["ORIGIN"].split(",")]
binf = os.path.join(HERE, "in_%s_%s.bin" % (tag, SUF)); outf = os.path.join(HERE, "hist_%s_%s.bin" % (tag, SUF))
with open(binf, "wb") as f:
    f.write(struct.pack("<iff", len(P), n0, e0))
    for p, im in zip(P, IMG):
        o, _ = rectify(cv2.GaussianBlur(im, (0, 0), 0.8), p[7], p[8])
        f.write(struct.pack("<6f", p[1], p[2], p[10], 0.0, 0.0, p[9])); f.write(o.tobytes())   # roll / pitch are already taken out
print(subprocess.run([os.environ.get("EXE", os.path.join(HERE, "relief_host")), binf, outf, "%.5f" % (KU * SKU), "%.5f" % (KV * SKV), "%.2f" % ((U_OFF + 159.5) / SKU - 159.5), "0"], capture_output=True, text=True).stdout.strip(), flush=True)
os.remove(binf)
hist = np.fromfile(outf, np.uint8).reshape(GRID, GRID, BINS).astype(np.int32); tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2)
for q in (85, 90):
    g = np.full((GRID, GRID), np.nan, np.float32); m = tot >= 2
    b = np.argmax(cdf >= ((tot * q + 99) // 100).clip(1)[:, :, None], axis=2); g[m] = H_LO + (b[m] + 0.5) * BIN
    pth = os.path.join(HERE, "grid_%s_%s_q%d.npz" % (tag, SUF, q)); np.savez_compressed(pth, h=g, n0=n0, e0=e0, cell=CELL); print(" ", SG.score(tag, pth), flush=True)
