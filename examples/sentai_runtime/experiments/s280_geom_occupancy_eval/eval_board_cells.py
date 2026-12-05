#!/usr/bin/env python3
"""EXP-s280 step 15: score the 0.5 m map built ON THE BOARD during a flight (dense_<tag>_board_cells.npy,
dumped over USB by capture_dense.py ... geom) against the AirSim truth of the same flight, by distance from
the flight path, next to the random-map baseline (precision of a random map = share of occupied cells).
Usage: eval_board_cells.py <tag>
"""
import os, sys
import numpy as np

TAG = sys.argv[1]
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402

c = np.load(f"dense_{TAG}_board_cells.npy")
occ, free, _ = E.build_gt(0)
P = np.load(f"dense_{TAG}.npz")["pose"][:, 1:3]
keep = np.array([((a, b) in occ or (a, b) in free) for a, b in c[:, :2]])
print(f"board cells {len(c)} (obstacle {(c[:, 2] == 1).sum()}, flat {(c[:, 2] == 2).sum()}); inside the truth area {keep.sum()}")
c = c[keep]; y = np.array([(a, b) in occ for a, b in c[:, :2]])
d = np.array([np.min(np.hypot(*(P - (r[:2] + 0.5) * 0.5).T)) for r in c])
for lo, hi in ((0, 2), (2, 4), (0, 3), (3, 6), (6, 10)):
    k = (d >= lo) & (d < hi)
    if k.sum() < 15: continue
    haz, flat, yy = c[k, 2] == 1, c[k, 2] == 2, y[k]
    print(f"  {lo}-{hi} m: classified cells {k.sum():4d}, truly occupied {100*yy.mean():4.1f} % (= precision of a random map) | "
          f"obstacle cells {haz.sum():3d}: precision {100*(haz & yy).sum()/max(1,haz.sum()):5.1f} % | recall {100*(haz & yy).sum()/max(1,yy.sum()):5.1f} % | "
          f"false-pos {100*(haz & ~yy).sum()/max(1,(~yy).sum()):4.1f} % | flat cells {flat.sum():3d}, of which occupied {100*(flat & yy).sum()/max(1,flat.sum()):4.1f} %")
