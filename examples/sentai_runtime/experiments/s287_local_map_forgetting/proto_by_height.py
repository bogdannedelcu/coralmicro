#!/usr/bin/env python3
"""EXP-s287: where the residual score fails -- recall by the height of the truth obstacle in the cell.
Same map and scoring as proto_helix.py (free gates); the threshold marks 20 % of the truly free cells.
Usage: proto_by_height.py <sd tag> [win_s=20] [lag_s=0.25]"""
import glob, os, sys
import numpy as np
sys.argv = sys.argv[:4] if len(sys.argv) > 3 else sys.argv + ["20", "0.25"][len(sys.argv) - 2:]
import proto_helix as PH
E, T = PH.E, PH.T
def view_h(fn):
    g = np.load(fn)
    n, e, h = E.depth_points(g["bot_dep"], np.asarray(g["bot_pos"], float), g["bot_q"], np.ravel(g["bot_fov"])[0])
    h = h - float(np.median(h)); top = {}
    for a, b, hh in zip(np.floor(n / T.CELL).astype(int), np.floor(e / T.CELL).astype(int), h):
        top[(int(a), int(b))] = max(top.get((int(a), int(b)), -9.0), hh)
    return float(g["t"]), top
Y = []; S = []; HT = []
for fn in sorted(glob.glob(os.path.join(PH.HERE, "dense_%s_gt_[0-9]*.npz" % PH.TAG))):
    t, occ, free = T.view_truth(fn, E); _, top = view_h(fn)
    pr = PH.pairs_in(t - PH.WIN, t, PH.YAW_MAX, 0.15)
    if len(pr) < 4: continue
    m, used, sh = PH.build(pr); cells = [c for c in m if c in occ or c in free]
    if len(cells) < 20: continue
    a = np.array([m[c] for c in cells])
    Y += [c in occ for c in cells]; S += list((a - a.mean()) / (a.std() + 1e-9)); HT += [top[c] for c in cells]
Y = np.array(Y); S = np.array(S); HT = np.array(HT); thr = np.quantile(S[~Y], 0.80)
print("truth: obstacle if >= 3 depth points in the cell are %.2f m above ground (H_OBST); free if all below %.2f m" % (T.H_OBST, T.H_FREE))
print("occupied cells %d, recall overall %.0f %% at 20 %% false positives" % (Y.sum(), 100 * (S[Y] >= thr).mean()))
for lo, hi in ((0, 0.5), (0.5, 1.0), (1.0, 1.5), (1.5, 2.2), (2.2, 99)):
    k = Y & (HT >= lo) & (HT < hi)
    if k.sum(): print("  top of obstacle %.1f-%.1f m: %4d cells (%2.0f %% of occupied), recall %3.0f %%" % (lo, hi, k.sum(), 100 * k.sum() / Y.sum(), 100 * (S[k] >= thr).mean()))
