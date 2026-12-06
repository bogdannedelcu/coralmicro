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
import truth_aligned as TA
RAW = os.environ.get("TRUTH", "aligned") == "raw"
occ, free, top, flip = TA.consolidated(PH.TAG, not RAW)
print("%s truth, all snapshots together: %d obstacle cells, %d free cells; %d cells seen as both in different snapshots" % ("raw" if RAW else "aligned", len(occ), len(free), flip))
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
ks = list(occ) + list(free) + list(m.keys()); a0 = min(k[0] for k in ks); b0 = min(k[1] for k in ks); a1 = max(k[0] for k in ks); b1 = max(k[1] for k in ks)
Tm = np.zeros((a1 - a0 + 1, b1 - b0 + 1), np.uint8); Sm = np.zeros_like(Tm)
for k in free: Tm[k[0] - a0, k[1] - b0] = 110
for k in occ: Tm[k[0] - a0, k[1] - b0] = 255
lo, hi = np.quantile(S, 0.02), np.quantile(S, 0.99)
for k, v in m.items(): Sm[k[0] - a0, k[1] - b0] = int(np.clip(40 + 215 * (v - lo) / (hi - lo), 40, 255))
img = np.hstack([Tm, np.full((Tm.shape[0], 2), 60, np.uint8), Sm])[::-1]            # north up
out = os.path.join(PH.HERE, "whole_%s.png" % PH.TAG); cv2.imwrite(out, cv2.resize(img, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)); print("picture:", out)
