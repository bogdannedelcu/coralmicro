#!/usr/bin/env python3
"""EXP-s287: time-resolved version of proto_res_sweep.py (the situation at decision time).

For every truth snapshot k the map is built ONLY from cam0 pairs whose two frames lie in the WIN seconds
before the snapshot, and is scored on the cells that snapshot saw (people who moved earlier do not count).
Scores per cell: residual at ground, multi-view space sweep, both.  Pooled over the snapshots: AUC, and at the
threshold that marks 20 % of the truly free cells as obstacle: recall on occupied cells.
Tags without hi_<tag>.npz are SD captures (sd_<tag>/, see sd_load.py): the pose is then taken lag_s before
each frame (image-to-pose delay compensation) and every 4th frame is used, to keep the pair density of the
earlier captures.  RES limits the resolutions tried (default 1,2,4 = 80x60, 160x120, 320x240).
Usage: proto_decide.py <tag> [win_s=20] [lag_s=0]     run with ~/.colosseum_venv/bin/python (OpenCV).  Offline only."""
import glob, math, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S280 = os.path.join(HERE, "..", "s280_geom_occupancy_eval")
sys.path.insert(0, S280); sys.path.insert(0, HERE)
TAG = sys.argv[1]; WIN = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
os.environ["DENSE"] = TAG
import eval_occupancy as E   # noqa: E402
import eval_time as T        # noqa: E402
CELL = 0.5; KU, KV, PXR80 = 0.5607, 0.4205, 71.34
HS = np.array([0.0, 0.4, 0.8, 1.2, 1.6, 2.0, 2.6]); H_MIN = 0.8
LAG = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0; STEP = 1
if os.path.exists(os.path.join(HERE, "hi_%s.npz" % TAG)):
    z = np.load(os.path.join(HERE, "hi_%s.npz" % TAG), allow_pickle=True)
    P = z["pose0"].astype(float); IMG = z["img0"]; TH = z["t_host0"]
else:
    import sd_load
    P, IMG, TH, INFO = sd_load.load(TAG, LAG); STEP = 4
    print("SD capture %s, lag %.2f s: %s" % (TAG, LAG, {k: round(v, 3) for k, v in INFO.items()}))
n = len(P); ALT = P[:, 10]

def auc(y, s):
    o = np.argsort(s); r = np.empty(len(s)); r[o] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return (r[y].sum() - n1 * (n1 + 1) / 2) / max(1, n1 * n0)

def pairs_in(t0, t1):
    out = []
    for i in range(0, n, STEP):
        if not (t0 <= TH[i] <= t1): continue
        for j in range(i + 2 * STEP, min(i + 14 * STEP, n), STEP):
            if TH[j] > t1: break
            b = math.hypot(P[j, 1] - P[i, 1], P[j, 2] - P[i, 2])
            if not (0.10 * ALT[i] <= b <= 0.30 * ALT[i]) or abs(ALT[j] - ALT[i]) > 0.02 * ALT[i] or abs(P[j, 9] - P[i, 9]) > 0.03 or ALT[i] < 3.0: continue
            out.append((i, j))
    return out[::2] if len(out) > 60 else out

def build(pairs, R):
    W, H = 80 * R, 60 * R; PXR = PXR80 * R
    red = lambda a: a.reshape(H, 240 // H, W, 320 // W).mean((1, 3)).astype(np.float32)
    win = cv2.createHanningWindow((W, H), cv2.CV_32F)
    hp = lambda a, s=3.0: a - cv2.GaussianBlur(a, (0, 0), s)
    u, v = np.meshgrid(np.arange(W), np.arange(H)); un, vn = (u - (W - 1) / 2) / (W / 2), (v - (H - 1) / 2) / (H / 2)
    inside = (un ** 2 + vn ** 2) < 0.9
    G = 400; OFF = G // 2; o_n, o_e = int(np.floor(P[0, 1] / CELL)), int(np.floor(P[0, 2] / CELL))
    gain = np.zeros((len(HS), G * G)); wsum = np.zeros((len(HS), G * G)); res = np.zeros(G * G); resn = np.zeros(G * G)
    for i, j in pairs:
        alt, yaw = ALT[i], P[i, 9]
        dn, de = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]
        df = dn * math.cos(yaw) + de * math.sin(yaw); dr = -dn * math.sin(yaw) + de * math.cos(yaw)
        ax, ay = PXR * (P[j, 8] - P[i, 8]), -PXR * (P[j, 7] - P[i, 7])
        tx, ty = (W / 2) / KU * df / alt, (H / 2) / KV * dr / alt
        A, B = red(IMG[i]), red(IMG[j])
        Bw = cv2.warpAffine(B, np.float32([[1, 0, -(tx + ax)], [0, 1, -(ty + ay)]]), (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        (sx, sy), _ = cv2.phaseCorrelate(hp(A, 6 * R), hp(Bw, 6 * R), win)
        if math.hypot(sx, sy) > 8 * R: continue
        gx, gy = tx + ax + sx, ty + ay + sy; bx, by = gx - ax, gy - ay
        if math.hypot(bx, by) < 5 * R: continue
        a_h = hp(A); costs = []; valid = inside.copy()
        for h in HS:
            al = h / (alt - h)
            Bh = cv2.warpAffine(B, np.float32([[1, 0, -(gx + al * bx)], [0, 1, -(gy + al * by)]]), (W, H), flags=cv2.INTER_LINEAR, borderValue=-1)
            valid &= cv2.erode((Bh >= 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
            costs.append(cv2.blur(np.abs(a_h - hp(Bh)), (5, 5)))
        C = np.stack(costs); med = np.median(C[0][valid]) + 0.5
        for k, h in enumerate(HS):
            sc = (alt - h) / alt
            fwd, rgt = -KU * un * alt * sc, -KV * vn * alt * sc
            wn = P[i, 1] + fwd * math.cos(yaw) - rgt * math.sin(yaw); we = P[i, 2] + fwd * math.sin(yaw) + rgt * math.cos(yaw)
            ca = np.floor(wn / CELL).astype(int) - o_n + OFF; cb = np.floor(we / CELL).astype(int) - o_e + OFF
            m = valid & (ca >= 0) & (ca < G) & (cb >= 0) & (cb < G); idx = (ca * G + cb)[m]
            gain[k] += np.bincount(idx, ((C[0] - C[k]) / med)[m], G * G); wsum[k] += np.bincount(idx, None, G * G)
            if k == 0: res += np.bincount(idx, (C[0] / med)[m], G * G); resn += np.bincount(idx, None, G * G)
    minn = 24 * R * R
    mg = np.where(wsum >= minn, gain / np.maximum(wsum, 1), -9.0); hi = HS >= H_MIN
    s_sweep = mg[hi].max(0); s_res = res / np.maximum(resn, 1); out = {}
    for c in np.nonzero((resn >= minn) & (s_sweep > -8))[0]:
        out[(c // G - OFF + o_n, c % G - OFF + o_e)] = (s_res[c], s_sweep[c])
    return out

import truth_aligned as TA   # noqa: E402
RAW = os.environ.get("TRUTH", "aligned") == "raw"      # TRUTH=raw: snapshots as captured (they disagree by ~0.2 m)
views = sorted(TA.views(TAG, not RAW), key=lambda v: v[0])
print("truth:", "raw" if RAW else "aligned (truth_aligned.py)")
PAIRS = [pairs_in(t - WIN, t) for t, _, _ in views]
print("%s: %d snapshots, window %.0f s, pairs per snapshot: %s" % (TAG, len(views), WIN, [len(p) for p in PAIRS]))
for R in [int(x) for x in os.environ.get("RES", "1,2,4").split(",")]:
    Y = []; SR = []; SS = []; nview = 0; cov = []
    for (t, occ, free), pr in zip(views, PAIRS):
        if len(pr) < 4: continue
        m = build(pr, R); cells = [c for c in m if c in occ or c in free]
        if len(cells) < 20: continue
        nview += 1; cov.append(len(cells) / max(1, len(occ) + len(free)))
        a = np.array([m[c] for c in cells]); zs = lambda x: (x - x.mean()) / (x.std() + 1e-9)
        Y += [c in occ for c in cells]; SR += list(zs(a[:, 0])); SS += list(zs(a[:, 1]))
    Y = np.array(Y); SR = np.array(SR); SS = np.array(SS)
    line = "== %3dx%-3d %2d snapshots, %5d cells (%.0f %% occupied, %.0f %% of the truth view covered)" % (80 * R, 60 * R, nview, len(Y), 100 * Y.mean(), 100 * np.mean(cov))
    for name, s in (("residual", SR), ("sweep", SS), ("both", SR + SS)):
        thr = np.quantile(s[~Y], 0.80)
        line += " | %s AUC %.3f, recall at 20 %% false-pos %2.0f %%" % (name, auc(Y, s), 100 * (s[Y] >= thr).mean())
    print(line)
