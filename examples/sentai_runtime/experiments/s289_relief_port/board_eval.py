#!/usr/bin/env python3
"""EXP-s289: judge the map the board made in a flight (fly_relief.py), for landing.
Reads grid_<tag>_board_q85.npz (heights at the 85th percentile, the board's safe-cell flags, the board's
landing pad and heading correction) and prints: the common score, the error breakdown, how many of the 1 x 1 m
squares of board-safe cells hold a true obstacle, and what the simulator's plaza scan has under the pad.
Usage (OpenCV python): board_eval.py <tag>"""
import os, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(HERE, "..", "s287_local_map_forgetting"); sys.path.insert(0, S287)
import truth_aligned as TA, score_grid as SG
tag = sys.argv[1]; p85 = os.path.join(HERE, "grid_%s_board_q85.npz" % tag)
z = np.load(p85); n0, e0 = float(z["n0"]), float(z["e0"]); safe = z["safe"].astype(bool); pad = z["pad"]; G = safe.shape[0]
print("board %s: heading correction %.2f deg, error left %.2f deg | %d cells, %d safe" % (tag, z["yaw"][0], z["yaw"][1], int(np.isfinite(z["h"]).sum()), int(safe.sum())))
print(SG.score(tag, p85)); print(SG.score(tag, os.path.join(HERE, "grid_%s_board_q90.npz" % tag)))
if "dense" in z and (z["dense"] >= 0).any():        # dense obstacle evidence was on: the map with its veto (cells it flags count as 0.6 m)
    d = z["dense"]; pf = os.path.join(HERE, "grid_%s_board_fused.npz" % tag)
    np.savez_compressed(pf, h=np.where(np.isfinite(z["h"]) & (d >= 0.045), np.maximum(z["h"], 0.6), z["h"]), n0=n0, e0=e0, cell=0.5)
    print("dense evidence: %d cells seen, %d flagged | map with the dense veto:" % (int((d >= 0).sum()), int((d >= 0.045).sum()))); print(SG.score(tag, pf)); p85 = pf
print(subprocess.run([sys.executable, os.path.join(HERE, "err_breakdown.py"), tag, p85], capture_output=True, text=True).stdout.strip())
occ, free, top, flip = TA.consolidated(tag, True)
T = np.full((G, G), -1, np.int8)
for c, v in [(c, 0) for c in free] + [(c, 1) for c in occ]:
    i, j = int(round((c[0] * 0.5 - n0) / 0.5)), int(round((c[1] * 0.5 - e0) / 0.5))
    if 0 <= i < G and 0 <= j < G: T[i, j] = v
for k in (2, 3):
    calls = wrong = 0
    for i in range(G - k):
        for j in range(G - k):
            if safe[i:i + k, j:j + k].all() and (T[i:i + k, j:j + k] >= 0).all(): calls += 1; wrong += bool((T[i:i + k, j:j + k] == 1).any())
    print("  squares %.1f m of board-safe cells: %d, with a true obstacle inside: %d (%.1f %%)" % (k * 0.5, calls, wrong, 100.0 * wrong / max(1, calls)))
P = np.load(os.path.join(HERE, "truth_plaza.npz")); ph = P["h"]; pn0, pe0 = float(P["n0"]), float(P["e0"])
PL = np.full((G, G), np.nan)                        # the plaza scan on the board grid: also covers what the flight snapshots did not
for i in range(G):
    for j in range(G):
        pi, pj = int(np.floor((n0 + (i + 0.5) * 0.5 - pn0) / 0.5)), int(np.floor((e0 + (j + 0.5) * 0.5 - pe0) / 0.5))
        if 0 <= pi < ph.shape[0] and 0 <= pj < ph.shape[1]: PL[i, j] = ph[pi, pj]
for k in (2, 3):
    calls = wrong = 0
    for i in range(G - k):
        for j in range(G - k):
            if safe[i:i + k, j:j + k].all() and np.isfinite(PL[i:i + k, j:j + k]).all(): calls += 1; wrong += bool(PL[i:i + k, j:j + k].max() >= 0.4)
    print("  squares %.1f m of board-safe cells against the plaza scan: %d, with an obstacle (>= 0.4 m) inside: %d (%.1f %%)" % (k * 0.5, calls, wrong, 100.0 * wrong / max(1, calls)))
if pad[2] > 0:
    half = pad[2] / 2.0
    def box(h2):
        i0, i1 = int(np.floor((pad[0] - h2 - pn0) / 0.5)), int(np.ceil((pad[0] + h2 - pn0) / 0.5)); j0, j1 = int(np.floor((pad[1] - h2 - pe0) / 0.5)), int(np.ceil((pad[1] + h2 - pe0) / 0.5))
        return ph[max(0, i0):i1, max(0, j0):j1]
    ii, jj = np.where(ph >= 0.4); clr = np.hypot(pn0 + (ii + 0.5) * 0.5 - pad[0], pe0 + (jj + 0.5) * 0.5 - pad[1]).min()
    b = box(half); c = box(0.5)
    print("  board landing pad: side %.1f m at north %.2f east %.2f | plaza scan: highest inside the pad %.2f m, inside the central 1 m %.2f m, nearest obstacle (>= 0.4 m) %.1f m from the centre -> %s" % (
        pad[2], pad[0], pad[1], np.nanmax(b) if np.isfinite(b).any() else float("nan"), np.nanmax(c) if np.isfinite(c).any() else float("nan"), clr, "PAD OK" if np.isfinite(c).any() and np.nanmax(c) < 0.4 else "PAD NOT CLEAR"))
else:
    print("  board landing pad: none")
