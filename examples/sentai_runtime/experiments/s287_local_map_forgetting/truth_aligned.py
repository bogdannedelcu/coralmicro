#!/usr/bin/env python3
"""EXP-s287: truth snapshots of a static scene, aligned to each other.

The raw snapshots disagree by 0.2 m (median) in the position of the same obstacles (truth_consistency.py).
Here a horizontal offset per snapshot is solved from the pairwise obstacle shifts (least squares, offsets
sum to zero so that the set as a whole does not move), applied to the points, and the result is offered as
  views(tag)        -> [(t, occ, free)] per snapshot, as eval_time.view_truth, with the offset applied
  consolidated(tag) -> occ, free, top  cells from all aligned snapshots together (obstacle if any snapshot
                       sees one, free only if every snapshot that sees the cell sees it free)
Usage: truth_aligned.py <tag>     prints the offsets and the agreement between snapshots before / after."""
import glob, os, sys
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s280_geom_occupancy_eval")); sys.path.insert(0, HERE)
CELL, H_OBST, H_FREE, R, K = 0.5, 0.5, 0.25, 0.1, 15
_c = {}

def _points(tag):
    if ("p", tag) in _c: return _c[("p", tag)]
    os.environ["DENSE"] = tag
    import eval_occupancy as E
    V = []
    for fn in sorted(glob.glob(os.path.join(HERE, "dense_%s_gt_[0-9]*.npz" % tag)), key=lambda f: int(f.split("_")[-1][:-4])):
        g = np.load(fn)
        n, e, h = E.depth_points(g["bot_dep"], np.asarray(g["bot_pos"], float), g["bot_q"], np.ravel(g["bot_fov"])[0])
        V.append((float(g["t"]), n, e, h - float(np.median(h))))
    _c[("p", tag)] = V; return V

def _shift(a, b):
    """Shift (dn, de) to add to b's obstacle points so that they land on a's, and the match quality."""
    _, an, ae, ah = a; _, bn, be, bh = b
    if len(an) == 0 or len(bn) == 0: return None           # a snapshot with no depth points (drone on the ground)
    lo_n, hi_n = max(an.min(), bn.min()), min(an.max(), bn.max()); lo_e, hi_e = max(ae.min(), be.min()), min(ae.max(), be.max())
    if hi_n - lo_n < 4 or hi_e - lo_e < 4: return None
    def ras(n, e, h):
        m = (h >= H_OBST) & (n > lo_n) & (n < hi_n) & (e > lo_e) & (e < hi_e)
        r = np.zeros((int((hi_n - lo_n) / R) + 1, int((hi_e - lo_e) / R) + 1), np.float32)
        np.add.at(r, (((n[m] - lo_n) / R).astype(int), ((e[m] - lo_e) / R).astype(int)), 1); return cv2.GaussianBlur(np.minimum(r, 1), (0, 0), 1.5)
    A, B = ras(an, ae, ah), ras(bn, be, bh)
    if A.sum() < 30 or B.sum() < 30: return None
    c = cv2.matchTemplate(cv2.copyMakeBorder(A, K, K, K, K, cv2.BORDER_CONSTANT), B, cv2.TM_CCORR_NORMED); _, mx, _, loc = cv2.minMaxLoc(c)
    return (loc[1] - K) * R, (loc[0] - K) * R, mx

def offsets(tag):
    if ("o", tag) in _c: return _c[("o", tag)]
    V = _points(tag); n = len(V); rows = []; rhs = []; w = []
    for i in range(n):
        for j in range(i + 1, n):
            s = _shift(V[i], V[j])
            if s is None or s[2] < 0.5: continue
            r = np.zeros(n); r[j] = 1; r[i] = -1                  # o_j - o_i = shift
            rows.append(r); rhs.append(s[:2]); w.append(s[2])
    A = np.array(rows) * np.array(w)[:, None]; b = np.array(rhs) * np.array(w)[:, None]
    A = np.vstack([A, np.ones(n)]); b = np.vstack([b, np.zeros(2)])
    o, *_ = np.linalg.lstsq(A, b, rcond=None)
    linked = np.abs(np.array(rows)).sum(0) > 0; o[~linked] = 0.0   # a snapshot with no overlap stays where it is
    res = np.array(rows) @ o - np.array(rhs)
    _c[("o", tag)] = (o, len(rows), float(np.sqrt((res ** 2).sum(1)).mean())); return _c[("o", tag)]

def _cells(n, e, h):
    c = {}
    for a, b, hh in zip(np.floor(n / CELL).astype(int), np.floor(e / CELL).astype(int), h):
        x = c.setdefault((int(a), int(b)), [0, 0, -9.0]); x[0] += 1; x[1] += hh >= H_OBST; x[2] = max(x[2], hh)
    occ = {k for k, (m, nob, hm) in c.items() if m >= 6 and nob >= 3}
    free = {k for k, (m, nob, hm) in c.items() if m >= 6 and nob < 3 and hm < H_FREE}
    return occ, free, {k: v[2] for k, v in c.items()}

def views(tag, aligned=True):
    o = offsets(tag)[0] if aligned else np.zeros((len(_points(tag)), 2))
    return [(t,) + _cells(n + o[k, 0], e + o[k, 1], h)[:2] for k, (t, n, e, h) in enumerate(_points(tag))]

def consolidated(tag, aligned=True):
    o = offsets(tag)[0] if aligned else np.zeros((len(_points(tag)), 2))
    seen = {}; top = {}
    for k, (t, n, e, h) in enumerate(_points(tag)):
        occ, free, tp = _cells(n + o[k, 0], e + o[k, 1], h)
        for c in occ: seen.setdefault(c, []).append(1)
        for c in free: seen.setdefault(c, []).append(0)
        for c in occ | free: top[c] = max(top.get(c, -9.0), tp[c])
    return {c for c, v in seen.items() if max(v) == 1}, {c for c, v in seen.items() if max(v) == 0}, top, sum(1 for v in seen.values() if min(v) != max(v))

def agreement(V):
    oo = of = fo = ff = 0
    for i in range(len(V)):
        for j in range(len(V)):
            if i == j: continue
            oo += len(V[i][1] & V[j][1]); of += len(V[i][1] & V[j][2]); fo += len(V[i][2] & V[j][1]); ff += len(V[i][2] & V[j][2])
    return 100 * oo / max(1, oo + of), 100 * fo / max(1, fo + ff)

if __name__ == "__main__":
    tag = sys.argv[1]; o, npairs, res = offsets(tag)
    print("%d pairwise shifts, mean residual after the fit %.2f m" % (npairs, res))
    print("offsets N, E per snapshot (m):", " ".join("%d:(%+.2f,%+.2f)" % (k, a, b) for k, (a, b) in enumerate(o)))
    for name, al in (("raw", False), ("aligned", True)):
        a, f = agreement(views(tag, al)); occ, free, top, flip = consolidated(tag, al)
        print("%-8s: obstacle cells of one snapshot confirmed by another %.0f %%, free cells contradicted %.1f %% | consolidated: %d obstacle, %d free, %d seen as both" % (name, a, f, len(occ), len(free), flip))
