#!/usr/bin/env python3
"""EXP-s287 method 17: streaming (causal) form of AgentNeon's m16 "free sparse" plane + parallax, as the host
reference for the M7 port.  Same maths as neon/m16_m15_plus_free_sparse.py without the dense-flow branch:
keyframe corners at 160x120, pose-prior warp of each neighbour, pyramid LK both ways, 4-point RANSAC residual
homography, parallax along the baseline, Huber fit of one height per corner over the neighbours.
What changes for the board:
  FWD=0   neighbours come only from frames BEFORE the keyframe (a ring of the last BACK frames), so a keyframe
          is finished when it arrives.  FWD=55 BACK=55 reproduces m16 (check).
  per-cell height histogram (0.1 m bins) instead of an unbounded list per cell.
Env: BACK=55 FWD=0 NNB=10 RSTEP=4 MAXC=220 OUT=<suffix> MODEL=<cam0 json>.   Usage: m17_stream.py <tag>"""
import json, math, os, sys, time
import cv2, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "neon"))
import sd_load, score_grid as SG
from m8_hybrid_onecmd import ab_cam0
KU0, KV0, PXR0 = 0.5607, 0.4205, 285.36
BACK, FWD, NNB, RSTEP, MAXC = (int(os.environ.get(k, d)) for k, d in (("BACK", 55), ("FWD", 0), ("NNB", 10), ("RSTEP", 4), ("MAXC", 220)))
OUT = os.environ.get("OUT", "b%df%dn%d" % (BACK, FWD, NNB)); MODEL = os.environ.get("MODEL")
W, H = 160, 120
H_LO, H_BIN, NB = -0.8, 0.1, 44                                  # histogram -0.8 .. 3.6 m


def run(tag):
    t0 = time.time(); P, IMG0, _, _ = sd_load.load(tag, 0.25, cam=0); ALT = P[:, 10]; n = len(P)
    model_p = json.load(open(MODEL))["p"] if MODEL else None
    IMG = np.array([cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA) for im in IMG0])
    yy, xx = np.mgrid[0:H, 0:W]
    rim = ((((xx - (W - 1) / 2.0) / (W / 2.0)) ** 2 + ((yy - (H - 1) / 2.0) / (H / 2.0)) ** 2) < 0.82 ** 2).astype(np.uint8) * 255
    lk = dict(winSize=(11, 11), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
    air = (ALT > 3.0) & (ALT < 15.0); gc = 0.5
    n0 = math.floor(P[air, 1].min() / gc) * gc - 6.0; e0 = math.floor(P[air, 2].min() / gc) * gc - 6.0
    GN = int(math.ceil((P[air, 1].max() - n0 + 6.0) / gc)) + 1; GE = int(math.ceil((P[air, 2].max() - e0 + 6.0) / gc)) + 1
    hist = np.zeros((GN, GE, NB), np.uint16); npts = nkey = npair = npair_try = 0
    for s in range(25, n - 25, RSTEP):
        zs = float(ALT[s])
        if not 3.5 <= zs <= 14.5: continue
        before, after = [], []
        for k in range(max(0, s - BACK), min(n, s + FWD + 1)):
            if k == s or not (3.0 <= ALT[k] <= 14.5) or abs(ALT[k] - zs) > 0.35: continue
            b = math.hypot(P[k, 1] - P[s, 1], P[k, 2] - P[s, 2])
            if 0.04 * zs <= b <= 0.18 * zs: (before if k < s else after).append((b, k))
        before.sort(); after.sort(); nbs = []
        quota = ((before, NNB // 2), (after, NNB - NNB // 2)) if FWD > 0 else ((before, NNB),)
        for lst, q in quota:
            nbs += [k for _, k in lst] if len(lst) <= q else [lst[i][1] for i in np.linspace(0, len(lst) - 1, q).round().astype(int)]
        if len(nbs) < 4: continue
        g_s = IMG[s]; pts = cv2.goodFeaturesToTrack(g_s, MAXC, 0.01, 5, mask=rim, blockSize=3)
        if pts is None or len(pts) < 25: continue
        p0 = pts.reshape(-1, 2); nc = len(p0); R = [[] for _ in range(nc)]; B = [[] for _ in range(nc)]; used = 0
        cys, sys_ = math.cos(P[s, 9]), math.sin(P[s, 9])
        for k in nbs:
            npair_try += 1
            tn, te = P[k, 1] - P[s, 1], P[k, 2] - P[s, 2]
            df, dr = tn * cys + te * sys_, -tn * sys_ + te * cys
            Bp = np.array([(W / 4.0) * df / (KU0 * zs), (H / 4.0) * dr / (KV0 * zs)])            # baseline in 80x60 px (m16 units)
            if np.linalg.norm(Bp) < 2.2: continue
            dyaw = P[k, 9] - P[s, 9]; cyk, syk = math.cos(P[k, 9]), math.sin(P[k, 9])
            dfk, drk = tn * cyk + te * syk, -tn * syk + te * cyk
            du = (W / 2.0) * dfk / (KU0 * zs) + (PXR0 / 2.0) * (P[k, 8] - P[s, 8]); dv = (H / 2.0) * drk / (KV0 * zs) - (PXR0 / 2.0) * (P[k, 7] - P[s, 7])
            c, sn = math.cos(-dyaw), math.sin(-dyaw); cx, cy = W / 2.0, H / 2.0
            Hsk = np.array([[c, -sn, cx - c * cx + sn * cy + du], [sn, c, cy - sn * cx - c * cy + dv], [0, 0, 1.0]]); Hks = np.linalg.inv(Hsk)
            g_k = cv2.warpAffine(IMG[k], Hks[:2].astype(np.float32), (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            p1, st, _ = cv2.calcOpticalFlowPyrLK(g_s, g_k, pts, None, **lk); p0b, st2, _ = cv2.calcOpticalFlowPyrLK(g_k, g_s, p1, None, **lk)
            a = p1.reshape(-1, 2)
            ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.linalg.norm(p0b - pts, axis=2).ravel() < 0.5) & (a[:, 0] >= 4) & (a[:, 0] < W - 4) & (a[:, 1] >= 4) & (a[:, 1] < H - 4)
            if ok.sum() < 20: continue
            Hr, mask = cv2.findHomography(a[ok], p0[ok], cv2.RANSAC, 0.7)
            if Hr is None or float(mask.mean()) < 0.42: continue
            H80 = np.diag([0.5, 0.5, 1.0]) @ (Hr @ Hks) @ np.diag([2.0, 2.0, 1.0]); c80 = np.array([(W / 2 - 1) / 2.0, (H / 2 - 1) / 2.0])
            q = H80 @ np.array([c80[0], c80[1], 1.0]); hs = q[:2] / q[2] - c80
            Bi = -(hs - np.array([PXR0 / 4.0 * (P[s, 8] - P[k, 8]), -PXR0 / 4.0 * (P[s, 7] - P[k, 7])]))
            sc = float(Bi @ Bp / (Bp @ Bp + 1e-6))
            if not 0.72 <= sc <= 1.25: continue
            B160 = 2.0 * sc * Bp; idx = np.flatnonzero(ok); ao = a[idx]
            den = Hr[2, 0] * ao[:, 0] + Hr[2, 1] * ao[:, 1] + Hr[2, 2]
            rx = (Hr[0, 0] * ao[:, 0] + Hr[0, 1] * ao[:, 1] + Hr[0, 2]) / den - p0[idx, 0]; ry = (Hr[1, 0] * ao[:, 0] + Hr[1, 1] * ao[:, 1] + Hr[1, 2]) / den - p0[idx, 1]
            inl = mask.ravel() > 0
            if inl.sum() >= 10: rx -= np.median(rx[inl]); ry -= np.median(ry[inl])
            for j, cid in enumerate(idx): R[cid].append((rx[j], ry[j])); B[cid].append((B160[0], B160[1]))
            used += 1; npair += 1
        if used < 4: continue
        nkey += 1
        for cid in range(nc):
            if len(R[cid]) < 4: continue
            Ra, Ba = np.array(R[cid]), np.array(B[cid])
            if math.sqrt(float(np.mean(np.sum(Ba * Ba, axis=1)))) < 5.0: continue
            g = float(np.sum(Ra * Ba) / max(1e-9, np.sum(Ba * Ba)))
            for _ in range(3):
                res = np.linalg.norm(Ra - g * Ba, axis=1); w = np.where(res <= 0.4, 1.0, 0.4 / np.maximum(res, 1e-6))
                g = float(np.sum(w[:, None] * Ra * Ba) / max(1e-9, np.sum(w[:, None] * Ba * Ba)))
            if float(np.median(np.linalg.norm(Ra - g * Ba, axis=1))) >= 0.55 or g <= -0.35 or g >= 0.75: continue
            h = zs * g / (1.0 + g)
            if not -0.8 < h < 3.5: continue
            aw, bw = ab_cam0(P, s, (p0[cid, 0] + 0.5) * 2.0 - 0.5, (p0[cid, 1] + 0.5) * 2.0 - 0.5, model_p)
            ci = int(math.floor((P[s, 1] + aw * (zs - h) - n0) / gc)); cj = int(math.floor((P[s, 2] + bw * (zs - h) - e0) / gc)); npts += 1
            if 0 <= ci < GN and 0 <= cj < GE: hist[ci, cj, min(NB - 1, int((h - H_LO) / H_BIN))] += 1
    tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2); out = []
    for qn, q in (("q85", 0.85), ("q90", 0.90)):
        g = np.full((GN, GE), np.nan, np.float32); m = tot >= 2
        b = np.argmax(cdf >= np.ceil(q * tot)[:, :, None].clip(1), axis=2); g[m] = H_LO + (b[m] + 0.5) * H_BIN
        p = os.path.join(HERE, "grid_%s_m17_%s_%s.npz" % (tag, OUT, qn)); np.savez_compressed(p, h=g, n0=n0, e0=e0, cell=gc); out.append(SG.score(tag, p))
    print("%s BACK=%d FWD=%d NNB=%d RSTEP=%d: %d keyframes, %d pairs used of %d tried, %d points, %.0f s" % (tag, BACK, FWD, NNB, RSTEP, nkey, npair, npair_try, npts, time.time() - t0), flush=True)
    for o in out: print(" ", o, flush=True)


if __name__ == "__main__":
    run(sys.argv[1])
