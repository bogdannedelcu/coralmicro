#!/usr/bin/env python3
"""EXP-s289: run the C++ module sentai_relief on a recorded flight on the host and score its map with the
EXP-s287 scorer.  Exports the frames (160x120, 2x2 mean) and the poses, runs ./relief_host, converts the
histogram to grids at the 85th / 90th percentile.   Usage: relief_run.py <tag> [ku kv u_off v_off]"""
import math, os, struct, subprocess, sys
import cv2, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(os.path.dirname(HERE), "s287_local_map_forgetting"); sys.path.insert(0, S287)
import sd_load, score_grid as SG
GRID, BINS, CELL, H_LO, BIN = 128, 44, 0.5, -0.8, 0.1
tag = sys.argv[1]; cam = sys.argv[2:6]
P, IMG, _, _ = sd_load.load(tag, 0.25, cam=0); air = (P[:, 10] > 3.0) & (P[:, 10] < 15.0)
n0 = math.floor(P[air, 1].min() / CELL) * CELL - 6.0; e0 = math.floor(P[air, 2].min() / CELL) * CELL - 6.0
if "ORIGIN" in os.environ: n0, e0 = [float(v) for v in os.environ["ORIGIN"].split(",")]   # e.g. the origin the board used
SUF0 = os.environ.get("SUF", "relief"); binf = os.path.join(HERE, "in_%s_%s.bin" % (tag, SUF0)); outf = os.path.join(HERE, "hist_%s_%s.bin" % (tag, SUF0))
with open(binf, "wb") as f:
    f.write(struct.pack("<iff", len(P), n0, e0))
    for p, im in zip(P, IMG):
        f.write(struct.pack("<6f", p[1], p[2], p[10], p[7], p[8], p[9]))
        f.write(im.reshape(120, 2, 160, 2).astype(np.uint16).sum(axis=(1, 3)).__add__(2).__floordiv__(4).astype(np.uint8).tobytes())
EXE = os.environ.get("EXE", os.path.join(HERE, "relief_host")); SUF = os.environ.get("SUF", "relief")
print(subprocess.run([EXE, binf, outf] + cam, capture_output=True, text=True).stdout.strip(), flush=True)
os.remove(binf)
hist = np.fromfile(outf, np.uint8).reshape(GRID, GRID, BINS).astype(np.int32); tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2)
for q in (85, 90):
    g = np.full((GRID, GRID), np.nan, np.float32); m = tot >= int(os.environ.get("MINC", "2"))
    b = np.argmax(cdf >= ((tot * q + 99) // 100).clip(1)[:, :, None], axis=2); g[m] = H_LO + (b[m] + 0.5) * BIN
    p = os.path.join(HERE, "grid_%s_%s_q%d.npz" % (tag, SUF, q)); np.savez_compressed(p, h=g, n0=n0, e0=e0, cell=CELL); print(" ", SG.score(tag, p), flush=True)
