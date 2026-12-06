#!/usr/bin/env python3
"""EXP-s287: (1) pick_pad / fwd_hazard per frame, old source vs new;  (2) window-move test: from the middle
of the flight the pose jumps north by <jump> m, so every old cell leaves the window; after the jump the map
must contain no cell from before and must match a replay of the second half alone, shifted.
Usage: window_checks.py <old_src_dir> <tag> [jump_m=96]"""
import os, struct, subprocess, sys, tempfile
import numpy as np
import eval_time as T
old, tag = sys.argv[1], sys.argv[2]; jump = float(sys.argv[3]) if len(sys.argv) > 3 else 96.0
d = np.load(os.path.join(T.S280, "dense_%s.npz" % tag), allow_pickle=True); P = d["pose"]; n = len(P)
def write(lo, hi):
    f = tempfile.NamedTemporaryFile(suffix=".bin", delete=False); f.write(struct.pack("<i", hi - lo))
    for i in range(lo, hi):
        f.write(struct.pack("<6f", P[i, 12], P[i, 1], P[i, 2], P[i, 9], P[i, 8], P[i, 7]))
        f.write(d["c0"][i].astype(np.uint8).tobytes()); f.write(d["c1"][i].astype(np.uint8).tobytes())
    f.close(); return f.name
def out(binp, fb, *a): return subprocess.check_output([binp, fb, "830"] + [str(x) for x in a], text=True).splitlines()
def last_cells(L):
    i = max(k for k, l in enumerate(L) if l.startswith("FRAME")); return {tuple(map(int, l.split()[1:3])): l.split()[3:] for l in L[i:] if l.startswith("CELL")}
bn, bo = T.build(T.RT, ""), T.build(old, "")
full = write(0, n); A = out(bo, full); B = out(bn, full)
pa = [l for l in A if l.startswith("PAD")]; pb = [l for l in B if l.startswith("PAD")]
print("%s: pick_pad + fwd_hazard lines identical old vs new: %d of %d" % (tag, sum(x == y for x, y in zip(pa, pb)), len(pa)))
for x, y in list((x, y) for x, y in zip(pa, pb) if x != y)[:3]: print("   old", x, "| new", y)
h = n // 2; J = out(bn, full, h, jump); cj = last_cells(J)
half = write(h, n); H = out(bn, half); ch = last_cells(H); sh = int(round(jump / 0.5))
old_left = sum(1 for (a, b) in cj if a < sh - 64)
same = sum(1 for (a, b), v in ch.items() if cj.get((a + sh, b)) == v)
print("%s: jump %.0f m at frame %d: cells after the jump %d, cells surviving from before the jump %d, "
      "second-half-alone cells reproduced %d of %d" % (tag, jump, h, len(cj), old_left, same, len(ch)))
