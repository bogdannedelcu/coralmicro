#!/usr/bin/env python3
"""EXP-s289: the simulator's plaza height map (truth_heightmap.py) against the map a flight built on the board.
Usage (system python3): plaza_compare.py <tag>   -> plaza_<tag>.png and the cell-by-cell agreement."""
import os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); tag = sys.argv[1]
t = np.load(os.path.join(HERE, "truth_plaza.npz")); T = t["h"]; tn0, te0, c = float(t["n0"]), float(t["e0"]), float(t["cell"])
g = np.load(os.path.join(HERE, "grid_%s_board_q90.npz" % tag)); B = g["h"]; bn0, be0 = float(g["n0"]), float(g["e0"])
di, dj = int(round((bn0 - tn0) / c)), int(round((be0 - te0) / c))          # board cell (i, j) = truth cell (i + di, j + dj)
Bt = np.full(T.shape, np.nan); i, j = np.where(np.isfinite(B)); ok = (i + di >= 0) & (i + di < T.shape[0]) & (j + dj >= 0) & (j + dj < T.shape[1])
Bt[i[ok] + di, j[ok] + dj] = B[i[ok], j[ok]]
both = np.isfinite(Bt) & np.isfinite(T)
for thr in (0.4, 0.8):
    to, bo = T[both] >= thr, Bt[both] >= thr
    print(">= %.1f m: %d common cells | truth obstacles %d, found %d (%.0f %%) | truth free %d, flagged %d (%.0f %%)" % (thr, both.sum(), to.sum(), (to & bo).sum(), 100.0 * (to & bo).sum() / max(1, to.sum()), (~to).sum(), (~to & bo).sum(), 100.0 * (~to & bo).sum() / max(1, (~to).sum())))
print("plaza cells seen by the simulator scan: %d | cells mapped by the board: %d (%.1f %%)" % (np.isfinite(T).sum(), both.sum(), 100.0 * both.sum() / np.isfinite(T).sum()))
ext = (te0, te0 + T.shape[1] * c, tn0, tn0 + T.shape[0] * c)
fig, ax = plt.subplots(1, 3, figsize=(21, 7.5))
im = ax[0].imshow(np.clip(T, 0, 6), origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=6); ax[0].set_title("Simulator: height map of the plaza (0.5 m cells, cut at 6 m)")
ii, jj = np.where(both); r = (tn0 + ii.min() * c - 2, tn0 + ii.max() * c + 2, te0 + jj.min() * c - 2, te0 + jj.max() * c + 2)
ax[0].plot([r[2], r[3], r[3], r[2], r[2]], [r[0], r[0], r[1], r[1], r[0]], "r-", lw=1.5, label="area mapped by the board")
ax[0].legend(loc="upper right")
Tz = np.where(both, T, np.nan)
ax[1].imshow(np.clip(Tz, 0, 2.5), origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=2.5); ax[1].set_title("Simulator, cells the board mapped (cut at 2.5 m)")
ax[2].imshow(np.clip(Bt, 0, 2.5), origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=2.5); ax[2].set_title("Board map, flight %s (nadir camera only)" % tag)
for a in ax[1:]: a.set_xlim(r[2], r[3]); a.set_ylim(r[0], r[1])
for a in ax: a.set_xlabel("east (m)"); a.set_ylabel("north (m)")
fig.colorbar(im, ax=ax[0], label="height (m)", shrink=0.8)
plt.tight_layout(); out = os.path.join(HERE, "plaza_%s.png" % tag); plt.savefig(out, dpi=75); print(out)
