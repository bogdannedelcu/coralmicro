#!/usr/bin/env python3
"""EXP-s280 step 13: score the C++ residual layer (sentai_geom.cc, host replay) cell by cell.

Usage: eval_resid.py <tag> [<tag> ...]     (dense captures of capture_dense.py)
Prints, per distance band from the flight path: ROC AUC of the cell's mean residual, and the recall /
false-positive / precision of the firmware's own classification (class 1 = obstacle, 2 = flat) with the
random-map baseline for the same number of obstacle cells.  AirSim truth, offline only.
"""
import os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def auc(y, s):
    o = np.argsort(s, kind="stable"); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    for v in np.unique(s):                      # average ranks on ties
        k = s == v
        if k.sum() > 1: r[k] = r[k].mean()
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)


def run(tag, verbose=True):
    os.environ["DENSE"] = tag
    import importlib, eval_occupancy as E
    E = importlib.reload(E)
    E.run_replay()                               # builds the binary and writes replay_lowalt.bin
    out = subprocess.check_output([E.BIN, "lowalt", os.path.join(HERE, "replay_lowalt.bin"), "830"], text=True)
    cells = np.array([[int(v) for v in l.split()[1:]] for l in out.splitlines() if l.startswith("CELL ")])
    pairs = [l for l in out.splitlines() if l.startswith("RESPAIRS")][0]
    occ, free, _ = E.build_gt(0)
    P = np.load(os.path.join(HERE, f"dense_{tag}.npz"))["pose"][:, 1:3]
    keep = np.array([((a, b) in occ or (a, b) in free) for a, b in cells[:, :2]])
    c = cells[keep]
    y = np.array([(a, b) in occ for a, b in c[:, :2]])
    d = np.array([np.min(np.hypot(*(P - (r[:2] + 0.5) * 0.5).T)) for r in c])
    res = {}
    if verbose: print(f"== {tag}: {pairs}, cells in the observed area {len(c)} (with residual samples {(c[:, 3] > 0).sum()})")
    for lo, hi in ((0, 2), (2, 4), (3, 6), (6, 10)):
        k = (d >= lo) & (d < hi) & (c[:, 3] >= 24)
        if k.sum() < 20 or y[k].sum() < 5 or (~y[k]).sum() < 5: continue
        yy = y[k]; cls = c[k, 2]; haz = cls == 1; flat = cls == 2
        rec = (haz & yy).sum() / yy.sum(); fp = (haz & ~yy).sum() / (~yy).sum(); prec = (haz & yy).sum() / max(1, haz.sum())
        a = auc(yy, c[k, 4].astype(float))
        res[(lo, hi)] = (a, rec, fp, prec, yy.mean(), (flat & yy).sum() / max(1, flat.sum()))
        if verbose:
            print(f"  {lo}-{hi} m: {k.sum():4d} cells, occupied {100*yy.mean():4.1f} % | AUC {a:.3f} | firmware class: recall {100*rec:4.1f} %  "
                  f"false-pos {100*fp:4.1f} %  precision {100*prec:4.1f} % (random map: {100*yy.mean():4.1f} %) | 'flat' cells that are occupied {100*res[(lo,hi)][5]:4.1f} %")
    return res


if __name__ == "__main__":
    for t in (sys.argv[1:] or ["d1", "d2"]): run(t)
