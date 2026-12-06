#!/usr/bin/env python3
"""EXP-s289: both cameras through the firmware solver on the host (relief_host2), one map.
Usage (OpenCV python): relief_run2.py <tag> [ku kv u_off v_off of cam 0]    env: F0 F1 MAXDYAW MODEL
Scores cam 0 alone, cam 1 alone and both, against the flight snapshots and the plaza scan."""
import json, math, os, struct, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(HERE, "..", "s287_local_map_forgetting"); sys.path.insert(0, S287)
import sd_load, score_grid as SG
tag = sys.argv[1]; cam0 = [float(v) for v in sys.argv[2:6]] if len(sys.argv) >= 6 else [0.5607, 0.4205, 0.0, 0.0]
F0, F1, MAXDYAW = float(os.environ.get("F0", "0.36")), float(os.environ.get("F1", "1.30")), float(os.environ.get("MAXDYAW", "0.21"))
GRID, BINS, CELL, H_LO, BIN = 128, 44, 0.5, -0.8, 0.1
SUF = os.environ.get("SUF", "")
YAW0 = math.radians(float(os.environ.get("YAW0", "0")))    # added to the yaw of the cam-0 poses (PX4 yaw bias test)
m = json.load(open(os.path.join(S287, "agent2", "cam1_fullmodel_%s.json" % os.environ.get("MODEL", "s4"))))["p"]
model = [m[0], m[1], m[2], m[3], m[5], m[6], m[7], m[8]]                      # without the radial term m[4]
LAG = float(os.environ.get("LAG", "0.25"))
P0, I0, T0, _ = sd_load.load(tag, LAG, 0); P1, I1, T1, _ = sd_load.load(tag, LAG, 1)
n0 = e0 = -32.0
order = sorted([(t, 0, k) for k, t in enumerate(T0[:len(P0) - 25])] + [(t, 1, k) for k, t in enumerate(T1[:len(P1) - 25])])
binf = os.path.join(HERE, "in2_%s.bin" % tag)
if os.environ.get("KEEP") and os.path.exists(binf): order = []          # reuse the packed input of an earlier KEEP=1 run
with open(binf, "wb") if order else open(os.devnull, "wb") as f:
    f.write(struct.pack("<i17f", len(order), n0, e0, *model, F0, F1, *cam0, MAXDYAW))
    for t, cam, k in order:
        p = (P0 if cam == 0 else P1)[k]; f.write(struct.pack("<B6f", cam, p[1], p[2], p[10], p[7], p[8], p[9] + (YAW0 if cam == 0 else 0.0)))
        if cam == 0: f.write(I0[k].reshape(120, 2, 160, 2).astype(np.uint16).sum(axis=(1, 3)).__add__(2).__floordiv__(4).astype(np.uint8).tobytes())
        else: f.write(I1[k].tobytes())
T = np.load(os.path.join(HERE, "truth_plaza.npz")); TH = T["h"]; di, dj = int(round((n0 - float(T["n0"])) / CELL)), int(round((e0 - float(T["e0"])) / CELL))
def plaza(g):
    i, j = np.where(np.isfinite(g)); ok = (i + di >= 0) & (i + di < TH.shape[0]) & (j + dj >= 0) & (j + dj < TH.shape[1]); i, j = i[ok], j[ok]
    t = TH[i + di, j + dj]; k = np.isfinite(t); t = t[k]; b = g[i[k], j[k]]; to = t >= 0.4; bo = b >= 0.4
    return "plaza scan: %4d cells | found %2.0f %% | free flagged %4.1f %%" % (k.sum(), 100.0 * (to & bo).sum() / max(1, to.sum()), 100.0 * (~to & bo).sum() / max(1, (~to).sum()))
for use, name in ((0, "cam0"), (1, "cam1"), (2, "both")):
    outf = os.path.join(HERE, "hist2_%s_%s%s.bin" % (tag, name, SUF))
    r = subprocess.run([os.path.join(HERE, os.environ.get("EXE", "relief_host2")), binf, outf, str(use)], capture_output=True, text=True); print(r.stdout.strip() if use == 2 else "", end="\n" if use == 2 else "", flush=True)
    res = np.fromfile(outf + ".res", np.float32).reshape(GRID, GRID, 2); os.remove(outf + ".res")
    if use != 1 and res[:, :, 1].max() > 0:                    # dense ground-consistency evidence (cam 0): its own score
        gr = np.where(res[:, :, 1] >= 20, res[:, :, 0], np.nan).astype(np.float32); pr = os.path.join(HERE, "grid2_%s_%s%s_residual.npz" % (tag, name, SUF))
        np.savez_compressed(pr, h=gr, n0=n0, e0=e0, cell=CELL, n=res[:, :, 1]); print(" ", SG.score(tag, pr)[:120], flush=True)
    hist = np.fromfile(outf, np.uint8).reshape(GRID, GRID, BINS).astype(np.int32); tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2)
    for q in (85, 90):
        g = np.full((GRID, GRID), np.nan, np.float32); mk = tot >= 2
        b = np.argmax(cdf >= ((tot * q + 99) // 100).clip(1)[:, :, None], axis=2); g[mk] = H_LO + (b[mk] + 0.5) * BIN
        pth = os.path.join(HERE, "grid2_%s_%s%s_q%d.npz" % (tag, name, SUF, q)); np.savez_compressed(pth, h=g, n0=n0, e0=e0, cell=CELL)
        print(" ", SG.score(tag, pth)[:205].replace("found at 20/10/5 % false: ", ""), "|", plaza(g), flush=True)
if not os.environ.get("KEEP"): os.remove(binf)
