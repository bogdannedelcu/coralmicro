#!/usr/bin/env python3
"""EXP-s287: the whole-flight residual map (proto_helix.py, free gates) written as a grid for score_grid.py.
The value is a residual score, not a height: only the threshold-free columns of the scorer apply.
Usage: RIN=0.6 grid_residual.py <sd tag> [lag_s=0.25]"""
import contextlib, io, os, sys
import numpy as np
sys.argv = [sys.argv[0], sys.argv[1], "20", sys.argv[2] if len(sys.argv) > 2 else "0.25"]
with contextlib.redirect_stdout(io.StringIO()):
    import proto_helix as PH
pairs = []
for t0 in np.arange(PH.TH[0], PH.TH[-1], 20.0): pairs += PH.pairs_in(t0, t0 + 20.0, PH.YAW_MAX, 0.15)
m, used, sh = PH.build(pairs)
a0 = min(k[0] for k in m); b0 = min(k[1] for k in m); h = np.full((max(k[0] for k in m) - a0 + 1, max(k[1] for k in m) - b0 + 1), np.nan)
for k, v in m.items(): h[k[0] - a0, k[1] - b0] = v
np.savez_compressed(os.path.join(PH.HERE, "grid_%s_residual.npz" % PH.TAG), h=h, n0=a0 * 0.5, e0=b0 * 0.5, cell=0.5)
print("%s: residual map, %d pairs, %d cells" % (PH.TAG, used, len(m)))
