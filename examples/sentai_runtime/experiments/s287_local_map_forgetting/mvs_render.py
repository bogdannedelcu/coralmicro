#!/usr/bin/env python3
"""EXP-s287: pictures of the reconstruction written by mvs_sweep.py.
Usage: mvs_render.py <tag> [suffix]   (system python3 with matplotlib)  -> mvs_<tag><suffix>_3d.png"""
import os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import cm
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
tag = sys.argv[1]; suf = sys.argv[2] if len(sys.argv) > 2 else ""
z = np.load(os.path.join(HERE, "mvs_%s%s.npz" % (tag, suf)))
# FIELD: h_hi = 85th percentile of the height votes in the cell, h_med = median
h = z[os.environ.get("FIELD", "h_hi")].astype(float); valid = z["valid"]; grey = z["grey"]; n0, e0, c = float(z["n0"]), float(z["e0"]), float(z["cell"])
rows = np.where(valid.any(1))[0]; cols = np.where(valid.any(0))[0]
r0, r1, c0, c1 = rows[0], rows[-1] + 1, cols[0], cols[-1] + 1
h, valid, grey = h[r0:r1, c0:c1], valid[r0:r1, c0:c1], grey[r0:r1, c0:c1]
N = n0 + (np.arange(r0, r1) + 0.5) * c; E = e0 + (np.arange(c0, c1) + 0.5) * c
truth = None
tp = os.path.join(HERE, "truth_points_%s.npz" % tag)       # written once with the OpenCV python (truth_aligned)
if os.path.exists(tp):
    q = np.load(tp); a = ((q["n"] - N[0] + c / 2) / c).astype(int); b = ((q["e"] - E[0] + c / 2) / c).astype(int)
    m = (a >= 0) & (a < h.shape[0]) & (b >= 0) & (b < h.shape[1])
    cnt = np.zeros(h.shape); np.add.at(cnt, (a[m], b[m]), 1)
    # 85th percentile of the truth points in each cell (the top of what stands there, without single stray points)
    order = np.lexsort((q["h"][m], a[m] * h.shape[1] + b[m])); key = (a[m] * h.shape[1] + b[m])[order]; hv = q["h"][m][order]
    start = np.r_[0, np.where(np.diff(key))[0] + 1]; end = np.r_[start[1:], len(key)]
    truth = np.full(h.size, np.nan); truth[key[start]] = hv[(start + 0.85 * (end - start - 1)).astype(int)]
    truth = np.clip(truth.reshape(h.shape), 0, 3); truth[cnt < 4] = np.nan
fig = plt.figure(figsize=(15, 10)); ext = [E[0], E[-1], N[0], N[-1]]
ax = fig.add_subplot(2, 2, 1); ax.imshow(np.where(valid, grey, np.nan), origin="lower", extent=ext, cmap="gray"); ax.set_title("What the bottom camera saw (mosaic, 0.25 m cells)"); ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)")
ax = fig.add_subplot(2, 2, 2); im = ax.imshow(np.where(valid, h, np.nan), origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=2.5); ax.set_title("Height reconstructed from the images (m)"); ax.set_xlabel("east (m)"); fig.colorbar(im, ax=ax, shrink=0.8)
if truth is not None:
    ax = fig.add_subplot(2, 2, 4); im = ax.imshow(np.where(valid, truth, np.nan), origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=2.5); ax.set_title("Height in the simulator (truth, m)"); ax.set_xlabel("east (m)"); fig.colorbar(im, ax=ax, shrink=0.8)
ax = fig.add_subplot(2, 2, 3, projection="3d")
EE, NN = np.meshgrid(E, N); hz = np.where(valid, h, np.nan); g = np.where(valid, grey, 0.0); g = (g - np.nanmin(g)) / max(1e-6, np.nanmax(g) - np.nanmin(g))
col = cm.gray(0.25 + 0.75 * g); tall = np.nan_to_num(hz) >= 0.6; col[tall] = cm.autumn(1.0 - np.clip(np.nan_to_num(hz)[tall] / 2.5, 0, 1))
ax.plot_surface(EE, NN, hz, facecolors=col, rstride=1, cstride=1, linewidth=0, antialiased=False, shade=False)
ax.set_zlim(0, 6); ax.set_box_aspect((E[-1] - E[0], N[-1] - N[0], 6)); ax.view_init(elev=38, azim=-60)
ax.set_title("3D view: ground in grey, reconstructed objects >= 0.6 m coloured by height"); ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)"); ax.set_zlabel("m")
fig.tight_layout(); out = os.path.join(HERE, "mvs_%s%s_3d.png" % (tag, suf)); fig.savefig(out, dpi=110); print(out)
