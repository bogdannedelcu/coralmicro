#!/usr/bin/env python3
"""EXP-s289: the simulator truth as 0.5 m cubes, next to the map the board built in the same flight.
Usage: (OpenCV python)  truth_cubes.py dump <tag>     -> truth_cells_<tag>.npz  (audit only, never fed to the board)
       (system python3) truth_cubes.py draw <tag>     -> cubes_<tag>.png"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(HERE, "..", "s287_local_map_forgetting")
mode, tag = sys.argv[1], sys.argv[2]
if mode == "dump":
    sys.path.insert(0, S287); import truth_aligned as T
    occ, free, top, _ = T.consolidated(tag, True)
    rows = [(a, b, max(0.0, top[(a, b)]), 1) for a, b in occ] + [(a, b, 0.0, 0) for a, b in free]
    np.savez(os.path.join(HERE, "truth_cells_%s.npz" % tag), cells=np.array(rows, float), cell=T.CELL)
    print("truth: %d obstacle cells, %d free cells" % (len(occ), len(free))); sys.exit(0)
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
t = np.load(os.path.join(HERE, "truth_cells_%s.npz" % tag)); c = float(t["cell"]); tc = t["cells"]
g = np.load(os.path.join(HERE, "grid_%s_board_q90.npz" % tag)); h = g["h"]; n0, e0 = float(g["n0"]), float(g["e0"])
gi, gj = np.where(np.isfinite(h)); bn = n0 + gi * c; be = e0 + gj * c; bh = h[gi, gj]
tn, te, th, to = tc[:, 0] * c, tc[:, 1] * c, tc[:, 2], tc[:, 3] > 0
lim = (min(tn.min(), bn.min()), max(tn.max(), bn.max()) + c, min(te.min(), be.min()), max(te.max(), be.max()) + c)
fig = plt.figure(figsize=(17, 8))
def draw(k, n, e, hh, obst, title):
    ax = fig.add_subplot(1, 2, k, projection="3d")
    f = ~obst; ax.bar3d(e[f], n[f], 0, c, c, 0.05, color="#2e9e78", shade=True)
    hc = np.minimum(hh[obst], 6.0)                          # buildings are cut at 6 m to keep people visible
    ax.bar3d(e[obst], n[obst], 0, c, c, hc, color="#ff8a2a", shade=True)
    ax.set_xlim(lim[2], lim[3]); ax.set_ylim(lim[0], lim[1]); ax.set_zlim(0, 12); ax.set_box_aspect((lim[3] - lim[2], lim[1] - lim[0], 12))
    ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)"); ax.set_zlabel("height (m)"); ax.view_init(38, -115)
    ax.set_title("%s\n%d obstacle cells, %d free cells" % (title, obst.sum(), f.sum()))
draw(1, tn, te, th, to, "Simulator truth (depth of both cameras, %s snapshots; tall cells cut at 6 m)" % tag)
draw(2, bn, be, bh, bh >= 0.4, "Map built on the board (nadir camera only), flight %s" % tag)
plt.tight_layout(); out = os.path.join(HERE, "cubes_%s.png" % tag); plt.savefig(out, dpi=80); print(out)
