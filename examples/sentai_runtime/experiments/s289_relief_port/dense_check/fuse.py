#!/usr/bin/env python3
"""EXP-s289: independent check of AgentNeon's dense plane sweep (agent2/dense_v3) with my inputs and my scorer.
Runs his host program on in2_<tag>.bin (both cameras), builds the sparse map at the 85th percentile and the
fused map (a cell is also an obstacle when at least 20 dense pixels saw it and their mean margin is >= THR),
and prints the landing breakdown of both.
Usage (OpenCV python): fuse.py <tag> [pairs=3] [thr=0.045] [dcams=0]"""
import os, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); UP = os.path.dirname(HERE)
tag = sys.argv[1]; pairs = sys.argv[2] if len(sys.argv) > 2 else "3"; thr = float(sys.argv[3]) if len(sys.argv) > 3 else 0.045; dc = sys.argv[4] if len(sys.argv) > 4 else "0"
G, B = 128, 44
pref = os.path.join(HERE, "o_%s_%sp_d%s" % (tag, pairs, dc))
MINE = os.environ.get("MINE", "0") == "1"          # MINE=1: the firmware solver (../relief_host2 with DENSE=1) instead of the reference
if MINE:
    pref += "_fw"; r = subprocess.run([os.path.join(UP, os.environ.get("EXE", "relief_host2")), os.path.join(UP, "in2_%s.bin" % os.environ.get("IN", tag)), pref + "_hist.bin", "2"], capture_output=True, text=True, env=dict(os.environ, DENSE="1"))
    os.replace(pref + "_hist.bin.res", pref + "_res.bin")
else:
    r = subprocess.run([os.path.join(HERE, "host_dense_v3"), os.path.join(UP, "in2_%s.bin" % os.environ.get("IN", tag)), pref, "2", "--mode", "m4", "--pairs", pairs, "--patch", "9", "--neg", "1", "--mthr", "0.06", "--dcams", dc], capture_output=True, text=True)
hd = np.fromfile(os.path.join(UP, "in2_%s.bin" % os.environ.get("IN", tag)), np.float32, 3, offset=4); n0, e0 = float(hd[0]), float(hd[1])
h = np.fromfile(pref + "_hist.bin", np.uint8).reshape(G, G, B).astype(int); tot = h.sum(2); cdf = np.cumsum(h, 2)
q85 = -0.8 + (np.argmax(cdf >= ((tot * 85 + 99) // 100).clip(1)[:, :, None], axis=2) + 0.5) * 0.1
res = np.fromfile(pref + "_res.bin", np.float32).reshape(G, G, 2); veto = (res[:, :, 1] >= 20) & (res[:, :, 0] >= thr)
base = np.where(tot >= 2, q85, np.nan).astype(np.float32); fused = np.where(veto & np.isfinite(base), np.maximum(base, 0.6), base)
union = np.where(np.isfinite(base), fused, np.where(res[:, :, 1] >= 20, np.where(veto, 0.6, 0.0), np.nan)).astype(np.float32)
safe = np.zeros((G, G), bool)                      # the firmware's safe-cell rule, with and without the dense veto
q90 = -0.8 + (np.argmax(cdf >= ((tot * 90 + 99) // 100).clip(1)[:, :, None], axis=2) + 0.5) * 0.1
seen = tot >= 2; bad = seen & (q85 >= 0.5); nb = np.zeros_like(bad); nb[1:] |= bad[:-1]; nb[:-1] |= bad[1:]; nb[:, 1:] |= bad[:, :-1]; nb[:, :-1] |= bad[:, 1:]
safe0 = seen & (q90 < 0.3) & ~nb; safe1 = safe0 & ~veto
sys.path.insert(0, os.path.join(UP, "..", "s287_local_map_forgetting")); import truth_aligned as TA
occ, free, top, flip = TA.consolidated(tag, True); T = np.full((G, G), -1, np.int8)
for c, v in [(c, 0) for c in free] + [(c, 1) for c in occ]:
    i, j = int(round((c[0] * 0.5 - n0) / 0.5)), int(round((c[1] * 0.5 - e0) / 0.5))
    if 0 <= i < G and 0 <= j < G: T[i, j] = v
for nm, sf in (("safe rule", safe0), ("safe rule + dense veto", safe1)):
    o = "  %-24s %4d cells:" % (nm, sf.sum())
    for k in (2, 3):
        calls = wrong = 0
        for i in range(G - k):
            for j in range(G - k):
                if sf[i:i + k, j:j + k].all() and (T[i:i + k, j:j + k] >= 0).all(): calls += 1; wrong += bool((T[i:i + k, j:j + k] == 1).any())
        o += " %.1f m squares %d, wrong %d (%.1f %%) |" % (k * 0.5, calls, wrong, 100.0 * wrong / max(1, calls))
    print(o)
for name, g in (("sparse", base), ("veto", fused), ("union", union)):
    p = pref + "_%s.npz" % name; np.savez_compressed(p, h=g, n0=n0, e0=e0, cell=0.5)
    out = subprocess.run([sys.executable, os.path.join(UP, "err_breakdown.py"), tag, p], capture_output=True, text=True).stdout
    print("\n".join(l for l in out.splitlines() if "AUC" in l or "1.4-2.2" in l or "0.8-1.4" in l or "> 3" in l or "squares 1.0" in l or "squares 1.5" in l))
for f in (pref + "_hist.bin", pref + "_res.bin"): os.remove(f)
