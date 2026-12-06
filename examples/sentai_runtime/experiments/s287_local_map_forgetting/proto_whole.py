#!/usr/bin/env python3
"""EXP-s287: whole-flight map against the union of all truth snapshots (the scene is static on this rig:
the pedestrians of the current Unreal map do not move).
Map: residual score of proto_helix.py (free gates) accumulated over every 20 s stretch of the flight.
Reports AUC, recall by obstacle height and by number of image samples per cell, and writes a picture:
left = truth (white obstacle, grey free, black unknown), right = score (bright = high residual).
Usage: proto_whole.py <sd tag> [lag_s=0.25]     (~/.colosseum_venv/bin/python)"""
import glob, os, sys
import numpy as np, cv2
sys.argv = [sys.argv[0], sys.argv[1], "20", sys.argv[2] if len(sys.argv) > 2 else "0.25"]
import io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    import proto_helix as PH
E, T = PH.E, PH.T
top = {}; seen = {}
for fn in sorted(glob.glob(os.path.join(PH.HERE, "dense_%s_gt_[0-9]*.npz" % PH.TAG))):
    g = np.load(fn)
    n, e, h = E.depth_points(g["bot_dep"], np.asarray(g["bot_pos"], float), g["bot_q"], np.ravel(g["bot_fov"])[0])
    h = h - float(np.median(h)); loc = {}
    for a, b, hh in zip(np.floor(n / T.CELL).astype(int), np.floor(e / T.CELL).astype(int), h):
        c = loc.setdefault((int(a), int(b)), [0, 0, -9.0]); c[0] += 1; c[1] += hh >= T.H_OBST; c[2] = max(c[2], hh)
    for k, (m, nob, hm) in loc.items():
        if m < 6: continue
        cls = 1 if nob >= 3 else (0 if hm < T.H_FREE else -1)
        if cls < 0: continue
        seen.setdefault(k, []).append(cls); top[k] = max(top.get(k, -9.0), hm)
occ = {k for k, v in seen.items() if max(v) == 1}; free = {k for k, v in seen.items() if max(v) == 0}
flip = sum(1 for v in seen.values() if len(v) > 1 and min(v) != max(v))
print("union truth: %d obstacle cells, %d free cells; %d cells seen as both in different snapshots" % (len(occ), len(free), flip))
pairs = []
for t0 in np.arange(PH.TH[0], PH.TH[-1], 20.0): pairs += PH.pairs_in(t0, t0 + 20.0, PH.YAW_MAX, 0.15)
G = 400
# PH.build keeps only the mean; redo the accumulation here to keep the sample count per cell as well
m, used, sh = PH.build(pairs)
cells = [c for c in m if c in occ or c in free]
S = np.array([m[c] for c in cells]); Y = np.array([c in occ for c in cells]); HT = np.array([top[c] for c in cells])
thr = np.quantile(S[~Y], 0.80)
print("whole flight: %d pairs used of %d, %d cells scored (%.0f %% obstacle), %.0f %% of the truth cells covered" %
      (used, len(pairs), len(cells), 100 * Y.mean(), 100 * len(cells) / max(1, len(occ) + len(free))))
print("AUC %.3f | recall at 20 %% false positives %.0f %% | at 10 %%: %.0f %% | at 5 %%: %.0f %%" %
      (PH.auc(Y, S), 100 * (S[Y] >= thr).mean(), 100 * (S[Y] >= np.quantile(S[~Y], 0.90)).mean(), 100 * (S[Y] >= np.quantile(S[~Y], 0.95)).mean()))
for lo, hi in ((0.5, 1.0), (1.0, 1.5), (1.5, 2.2), (2.2, 99)):
    k = Y & (HT >= lo) & (HT < hi)
    if k.sum(): print("  top of obstacle %.1f-%.1f m: %4d cells, recall %3.0f %%" % (lo, hi, k.sum(), 100 * (S[k] >= thr).mean()))
# neighbourhood: an obstacle cell counts as found if it or one of its 8 neighbours is above the threshold
hot = {c for c in m if m[c] >= thr}
near = np.array([any((c[0] + a, c[1] + b) in hot for a in (-1, 0, 1) for b in (-1, 0, 1)) for c in cells])
nocc = {c for c in occ}
fnear = np.array([any((c[0] + a, c[1] + b) in nocc for a in (-1, 0, 1) for b in (-1, 0, 1)) for c in cells])
print("with one cell (0.5 m) of tolerance: recall %.0f %%; free cells above threshold that touch a true obstacle: %.0f %% of the false positives" %
      (100 * near[Y].mean(), 100 * fnear[(~Y) & (S >= thr)].mean()))
ks = list(seen.keys()) + list(m.keys()); a0 = min(k[0] for k in ks); b0 = min(k[1] for k in ks); a1 = max(k[0] for k in ks); b1 = max(k[1] for k in ks)
Tm = np.zeros((a1 - a0 + 1, b1 - b0 + 1), np.uint8); Sm = np.zeros_like(Tm)
for k in free: Tm[k[0] - a0, k[1] - b0] = 110
for k in occ: Tm[k[0] - a0, k[1] - b0] = 255
lo, hi = np.quantile(S, 0.02), np.quantile(S, 0.99)
for k, v in m.items(): Sm[k[0] - a0, k[1] - b0] = int(np.clip(40 + 215 * (v - lo) / (hi - lo), 40, 255))
img = np.hstack([Tm, np.full((Tm.shape[0], 2), 60, np.uint8), Sm])[::-1]            # north up
out = os.path.join(PH.HERE, "whole_%s.png" % PH.TAG); cv2.imwrite(out, cv2.resize(img, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)); print("picture:", out)
