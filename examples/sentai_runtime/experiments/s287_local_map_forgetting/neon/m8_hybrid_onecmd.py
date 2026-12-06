#!/usr/bin/env python3
"""EXP-s287 agent2: One-command, self-contained reproduction of m8_hybrid_cam0
(Sparse Plane+Parallax + Dense DIS Optical Flow & Forster/Pizzoli REMODE Bayesian Depth Filter).

References:
  - Irani & Anandan, ECCV 1996 / Sawhney 1994 (Plane + Parallax)
  - Kroeger et al., ECCV 2016 (DIS Optical Flow)
  - Vogiatzis & Hernandez, IVC 2011 / Pizzoli & Forster et al., ICRA 2014/2015 (REMODE Bayesian Depth Filter)

Zero dependency on pre-computed parent .npz grids; strictly reads raw sd_<tag> via sd_load.
Optional env vars:
  LAG=0.25         image-to-pose lag in seconds
  SCALE_DIV=1      dense DIS resolution divisor (1 -> 320x240 [default, AUC 0.878], 2 -> 160x120, 4 -> 80x60)
  CAM0_MODEL=...   optional JSON path from diag_cam0_mount.py to apply self-calibrated (pitch0, roll0, KU, KV)
  USE_BIMG=0       if 1, use homography self-scale B_img in sparse branch too (default 0 = exact m8_hybrid_cam0)

Usage:
  /home/bogdan/.colosseum_venv/bin/python agent2/m8_hybrid_onecmd.py <tag> [out_name]
"""
import json, math, os, sys, time
import cv2
import numpy as np

AGENT2 = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(AGENT2)
sys.path.insert(0, EXP)
sys.path.insert(0, AGENT2)
import sd_load
import homog_cache as HC
import score_grid as SG

W0, H0 = 320, 240
KU0, KV0, PXR0 = 0.5607, 0.4205, 71.34 * 4.0


def remode_update(mu, var, a, b, z_meas, tau2, z_min, z_max, valid_mask):
    """Exact vectorized Vogiatzis & Hernandez (2011) / Pizzoli & Forster (ICRA 2014/2015)
    Gaussian + Uniform mixture Bayesian depth filter update on parallax ratio gamma = h / (z - h)."""
    inv_rng = 1.0 / (z_max - z_min)
    s2 = var + tau2
    norm_pdf = np.exp(-0.5 * ((z_meas - mu) ** 2) / np.maximum(s2, 1e-8)) / np.sqrt(2.0 * math.pi * np.maximum(s2, 1e-8))
    c1 = (a / (a + b)) * norm_pdf
    c2 = (b / (a + b)) * inv_rng
    norm = c1 + c2 + 1e-12
    c1, c2 = c1 / norm, c2 / norm
    s2_new = 1.0 / (1.0 / np.maximum(var, 1e-8) + 1.0 / np.maximum(tau2, 1e-8))
    m_new = s2_new * (mu / np.maximum(var, 1e-8) + z_meas / np.maximum(tau2, 1e-8))
    mu_post = c1 * m_new + c2 * mu
    var_post = np.clip(c1 * (s2_new + m_new * m_new) + c2 * (var + mu * mu) - mu_post * mu_post, 1e-5, 0.25)
    f = c1 * (a + 1.0) / (a + b + 1.0) + c2 * a / (a + b + 1.0)
    e = c1 * (a + 1.0) * (a + 2.0) / ((a + b + 1.0) * (a + b + 2.0)) + \
        c2 * a * (a + 1.0) / ((a + b + 1.0) * (a + b + 2.0))
    denom = np.maximum(e - f * f, 1e-6)
    num_ab = np.maximum(f - e, 1e-6)
    a_post = np.clip(f * num_ab / denom, 1.0, 200.0)
    b_post = np.clip((1.0 - f) * num_ab / denom, 1.0, 200.0)
    return (np.where(valid_mask, mu_post, mu), np.where(valid_mask, var_post, var),
            np.where(valid_mask, a_post, a), np.where(valid_mask, b_post, b))


def pick_neighbors(P, ALT, ok_step, s, nnb=10):
    n, zs = len(P), ALT[s]
    before, after = [], []
    lo = s
    while lo > max(0, s - 55) and ok_step[lo - 1]:
        lo -= 1
    hi = s
    while hi < min(n - 1, s + 55) and ok_step[hi]:
        hi += 1
    for k in range(lo, hi + 1):
        if k == s or ALT[k] < 3.0 or abs(ALT[k] - zs) > 0.35:
            continue
        b = math.hypot(P[k, 1] - P[s, 1], P[k, 2] - P[s, 2])
        if 0.04 * zs <= b <= 0.18 * zs:
            (before if k < s else after).append((b, k))
    before.sort(); after.sort()
    half = nnb // 2
    sel = []
    for lst, quota in ((before, half), (after, nnb - half)):
        if len(lst) <= quota:
            sel += [k for _, k in lst]
        else:
            idxs = np.linspace(0, len(lst) - 1, quota).round().astype(int)
            sel += [lst[i][1] for i in idxs]
    if len(sel) < nnb:
        pool = [k for _, k in (before + after) if k not in sel]
        sel += pool[:nnb - len(sel)]
    return sel


def ab_cam0(P, k, u, v, model_p=None):
    """Ray ground-slope (a_N, b_E) per metre of height above point, optional 6-param self-calibrated mount model."""
    if model_p is None:
        uc = u - PXR0 * P[k, 8]
        vc = v + PXR0 * P[k, 7]
        f = -KU0 * (uc - (W0 - 1) / 2.0) / (W0 / 2.0)
        r = -KV0 * (vc - (H0 - 1) / 2.0) / (H0 / 2.0)
        c, s = math.cos(P[k, 9]), math.sin(P[k, 9])
        return f * c - r * s, f * s + r * c
    ku, kv, p0, r0, att, y0 = model_p
    un = (u - (W0 - 1) / 2.0) / (W0 / 2.0)
    vn = (v - (H0 - 1) / 2.0) / (H0 / 2.0)
    f0, r0_c, d0 = -ku * un, -kv * vn, 1.0
    cy0, sy0 = math.cos(y0), math.sin(y0)
    f = cy0 * f0 - sy0 * r0_c
    r = sy0 * f0 + cy0 * r0_c
    d = d0
    ro = P[k, 7] * att + r0
    pi = P[k, 8] * att + p0
    cr, sr = math.cos(ro), math.sin(ro)
    cp, sp = math.cos(pi), math.sin(pi)
    f1 = cp * f + sp * (sr * r + cr * d)
    r1 = cr * r - sr * d
    d1 = np.maximum(-sp * f + cp * (sr * r + cr * d), 0.2)
    cyw, syw = math.cos(P[k, 9]), math.sin(P[k, 9])
    return (f1 * cyw - r1 * syw) / d1, (f1 * syw + r1 * cyw) / d1


def run_sparse_branch(P, IMG, use_bimg=False, model_p=None, step=6, minpx=12.0, q=0.85):
    """Sparse Shi-Tomasi + Pyramidal LK Plane+Parallax (matches m_c2_parallax.py)."""
    ALT = P[:, 10]
    n = len(P)
    lk = dict(winSize=(15, 15), maxLevel=2,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
    yy, xx = np.mgrid[0:H0, 0:W0]
    rimmask = ((((xx - (W0 - 1) / 2.0) / (W0 / 2.0)) ** 2 +
                ((yy - (H0 - 1) / 2.0) / (H0 / 2.0)) ** 2) < 0.85 ** 2).astype(np.uint8) * 255

    tracks, live, prev = [], [], None
    for k in range(n):
        g = IMG[k]
        if ALT[k] < 3.0:
            tracks += [t for t in live if len(t) >= 6]
            live, prev = [], None
            continue
        if prev is not None and live:
            p0 = np.float32([[t[-1][1], t[-1][2]] for t in live]).reshape(-1, 1, 2)
            p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, **lk)
            pb, st2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, **lk)
            keep = []
            for t, a, b0, s1, s2, q0 in zip(live, p1.reshape(-1, 2), pb.reshape(-1, 2),
                                            st.ravel(), st2.ravel(), p0.reshape(-1, 2)):
                ok = (s1 and s2 and math.hypot(b0[0] - q0[0], b0[1] - q0[1]) < 0.7 and
                      2 <= a[0] < W0 - 2 and 2 <= a[1] < H0 - 2 and rimmask[int(a[1]), int(a[0])])
                if ok and len(t) < 60:
                    t.append((k, float(a[0]), float(a[1])))
                    keep.append(t)
                elif len(t) >= 6:
                    tracks.append(t)
            live = keep
        if len(live) < 300:
            mask = rimmask.copy()
            for t in live:
                cv2.circle(mask, (int(t[-1][1]), int(t[-1][2])), 8, 0, -1)
            c = cv2.goodFeaturesToTrack(g, 300 - len(live), 0.01, 8, mask=mask, blockSize=5)
            if c is not None:
                live += [[(k, float(x), float(y))] for x, y in c.reshape(-1, 2)]
        prev = g
    tracks += [t for t in live if len(t) >= 6]
    tracks = [t for t in tracks
              if math.hypot(P[t[-1][0], 1] - P[t[0][0], 1],
                            P[t[-1][0], 2] - P[t[0][0], 2]) >= 0.06 * ALT[t[0][0]]]

    obs = [dict() for _ in range(n)]
    for tid, t in enumerate(tracks):
        for k, u, v in t:
            obs[k][tid] = (u, v)
    cache = {}

    def hom(s, k):
        if (s, k) not in cache:
            ids = [i for i in obs[s] if i in obs[k]]
            Hm = None
            if len(ids) >= 16:
                Hm, mask = cv2.findHomography(
                    np.float32([obs[s][i] for i in ids]),
                    np.float32([obs[k][i] for i in ids]),
                    cv2.RANSAC, 1.0
                )
                if Hm is not None and mask.mean() < 0.5:
                    Hm = None
            cache[(s, k)] = Hm
        return cache[(s, k)]

    pxr_u = (W0 / 2.0) / model_p[0] if model_p is not None else PXR0
    pxr_v = (H0 / 2.0) / model_p[1] if model_p is not None else PXR0
    att_g = model_p[4] if model_p is not None else 1.0

    pts = []
    for t in tracks:
        s, us, vs = t[0]
        rs, Bs = [], []
        for m in range(step, len(t), step):
            k, uk, vk = t[m]
            if abs(ALT[k] - ALT[s]) > 0.3:
                continue
            Hm = hom(s, k)
            if Hm is None:
                continue
            qpt = Hm @ np.array([us, vs, 1.0])
            r = np.array([uk - qpt[0] / qpt[2], vk - qpt[1] / qpt[2]])
            tn, te = P[k, 1] - P[s, 1], P[k, 2] - P[s, 2]
            c, sn = math.cos(P[k, 9]), math.sin(P[k, 9])
            B_px4 = np.array([(W0 / 2.0) * (tn * c + te * sn) / (KU0 * ALT[k]),
                              (H0 / 2.0) * (-tn * sn + te * c) / (KV0 * ALT[k])])
            if use_bimg:
                qc = Hm @ np.array([W0 / 2.0, H0 / 2.0, 1.0])
                du = qc[0] / qc[2] - W0 / 2.0
                dv = qc[1] / qc[2] - H0 / 2.0
                dp = (P[k, 8] - P[s, 8]) * att_g
                dr = (P[k, 7] - P[s, 7]) * att_g
                B_im = np.array([du - pxr_u * dp, dv + pxr_v * dr])
                bn, binorm = float(np.linalg.norm(B_px4)), float(np.linalg.norm(B_im))
                if bn > 4.0 and binorm > 4.0:
                    cos_a = float(B_im @ B_px4) / (bn * binorm)
                    B = B_im if (cos_a > 0.90 and 0.72 <= binorm / bn <= 1.15) else 0.91 * B_px4
                else:
                    B = 0.91 * B_px4
            else:
                B = B_px4
            rs.append(r)
            Bs.append(B)

        if len(rs) < 2:
            continue
        R_arr, B_arr = np.array(rs), np.array(Bs)
        den_mean = float(np.mean(np.sum(B_arr * B_arr, axis=1)))
        if math.sqrt(den_mean) < minpx:
            continue
        g = float(np.sum(R_arr * B_arr) / np.sum(B_arr * B_arr))
        rms = float(np.sqrt(np.mean(np.sum((R_arr - g * B_arr) ** 2, axis=1))))
        if g <= -0.5 or rms >= 1.5:
            continue
        h = ALT[s] * g / (1.0 + g)
        if not (-1.0 < h < 4.0):
            continue
        a, b = ab_cam0(P, s, us, vs, model_p)
        pts.append((P[s, 1] + a * (ALT[s] - h), P[s, 2] + b * (ALT[s] - h), h))

    pts = np.array(pts, dtype=np.float64)
    c = 0.5
    n0 = math.floor(pts[:, 0].min() / c) * c - 1.0
    e0 = math.floor(pts[:, 1].min() / c) * c - 1.0
    GN = int((pts[:, 0].max() - n0) / c) + 3
    GE = int((pts[:, 1].max() - e0) / c) + 3
    cells = {}
    for N, E, hh in pts:
        cells.setdefault((int(round((N - n0) / c - 0.5)), int(round((E - e0) / c - 0.5))), []).append(hh)
    hgrid = np.full((GN, GE), np.nan, dtype=np.float32)
    for (a, b), v in cells.items():
        if len(v) >= 2:
            hgrid[a, b] = float(np.quantile(v, q))
    return hgrid, n0, e0, c, pts


def run_dense_dis_remode(tag, P, IMG0, H_step, ok_step, scale_div=1, model_p=None, rstep=6, nnb=10):
    """Exact m3_dense_parallax_remode.py (DIS Optical Flow + Forster/Pizzoli REMODE Bayesian Depth Filter)
    with optional self-calibrated cam0 mount model (model_p) and resolution divisor (scale_div)."""
    ALT = P[:, 10]
    n = len(P)
    W, H = W0 // scale_div, H0 // scale_div
    S_down = np.diag([1.0 / scale_div, 1.0 / scale_div, 1.0])
    S_up = np.diag([float(scale_div), float(scale_div), 1.0])
    IMG = IMG0 if scale_div == 1 else np.array([cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA) for im in IMG0])

    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    if scale_div == 1:
        dis.setFinestScale(1); dis.setPatchSize(8); dis.setPatchStride(3)
    elif scale_div == 2:
        dis.setFinestScale(0); dis.setPatchSize(8); dis.setPatchStride(3)
        dis.setGradientDescentIterations(10); dis.setVariationalRefinementIterations(3)
    else:  # 80x60
        dis.setFinestScale(0); dis.setPatchSize(6); dis.setPatchStride(3)
        dis.setGradientDescentIterations(8); dis.setVariationalRefinementIterations(2)

    u_grid, v_grid = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    un = (u_grid - (W - 1) / 2.0) / (W / 2.0)
    vn = (v_grid - (H - 1) / 2.0) / (H / 2.0)
    inside = (un ** 2 + vn ** 2) < (0.68 ** 2)
    win_c = cv2.createHanningWindow((W, H), cv2.CV_32F) * inside.astype(np.float32)
    cx, cy = (W - 1) / 2.0, (H - 1) / 2.0

    gc = 0.25 if scale_div == 1 else 0.5
    xs_air = P[ALT > 3.0, 1]
    ys_air = P[ALT > 3.0, 2]
    n0 = math.floor(xs_air.min() / gc) * gc - 6.0
    e0 = math.floor(ys_air.min() / gc) * gc - 6.0
    GN = int(math.ceil((xs_air.max() - n0 + 6.0) / gc)) + 1
    GE = int(math.ceil((ys_air.max() - e0 + 6.0) / gc)) + 1

    HB = np.arange(-0.2, 2.81, 0.10, dtype=np.float32)
    NHB = len(HB)
    hist = np.zeros((GN * GE, NHB), np.float32)
    G_MIN, G_MAX = -0.10, 0.70

    refs = [s for s in range(25, n - 25, rstep) if ALT[s] >= 3.5]
    for s in refs:
        nbs = pick_neighbors(P, ALT, ok_step, s, nnb)
        if len(nbs) < 4:
            continue
        img_s = IMG[s]
        img_sf = img_s.astype(np.float32)
        zs = float(ALT[s])
        cys, sys_ = math.cos(P[s, 9]), math.sin(P[s, 9])

        mu = np.full((H, W), 0.04, dtype=np.float32)
        var = np.full((H, W), 0.045, dtype=np.float32)
        a_beta = np.full((H, W), 2.0, dtype=np.float32)
        b_beta = np.full((H, W), 2.0, dtype=np.float32)
        n_obs = np.zeros((H, W), dtype=np.int16)
        m_used = 0

        for k in nbs:
            H_ks0 = HC.chain_H(H_step, ok_step, s, k)
            if H_ks0 is None:
                continue
            H_ks = (S_down @ H_ks0 @ S_up) if scale_div > 1 else H_ks0
            if scale_div == 1:
                H_ks, resp = HC.refine_ground_homog_ecc(img_sf, IMG[k].astype(np.float32), H_ks, win_c)
                if resp < 0.08:
                    continue

            tn, te = P[k, 1] - P[s, 1], P[k, 2] - P[s, 2]
            df = tn * cys + te * sys_
            dr = -tn * sys_ + te * cys
            B_px4 = np.array([(W / 2.0) * df / (KU0 * zs), (H / 2.0) * dr / (KV0 * zs)], dtype=np.float32)
            b_norm = float(np.linalg.norm(B_px4))
            if b_norm < (8.0 / scale_div):
                continue

            q = H_ks @ np.array([cx, cy, 1.0])
            hs_img = np.array([q[0] / q[2] - cx, q[1] / q[2] - cy], dtype=np.float32)
            dp, drl = P[s, 8] - P[k, 8], P[s, 7] - P[k, 7]
            pxr_s = PXR0 / scale_div
            B_img = -(hs_img - np.array([pxr_s * dp, -pxr_s * drl], dtype=np.float32))
            sc = float(np.dot(B_img, B_px4) / (np.dot(B_px4, B_px4) + 1e-6))
            if not (0.72 <= sc <= 1.25):
                continue
            B_use = sc * B_px4
            bu = float(np.linalg.norm(B_use))

            w_k = cv2.warpPerspective(IMG[k], H_ks.astype(np.float32), (W, H),
                                      flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            w_m = cv2.warpPerspective(np.ones((H, W), np.uint8) * 255, H_ks.astype(np.float32), (W, H),
                                      flags=cv2.INTER_NEAREST, borderValue=0) > 128

            flow = dis.calc(img_s, w_k, None)
            flow_b = dis.calc(w_k, img_s, None)
            fx = np.clip(u_grid + flow[:, :, 0], 0, W - 1).astype(np.float32)
            fy = np.clip(v_grid + flow[:, :, 1], 0, H - 1).astype(np.float32)
            fb_u = flow[:, :, 0] + cv2.remap(flow_b[:, :, 0], fx, fy, cv2.INTER_LINEAR)
            fb_v = flow[:, :, 1] + cv2.remap(flow_b[:, :, 1], fx, fy, cv2.INTER_LINEAR)
            fb_err = np.hypot(fb_u, fb_v)

            g_mask = inside & w_m & (fb_err < (0.8 / max(1.0, scale_div / 2.0)))
            if g_mask.sum() > 100:
                du0 = float(np.median(flow[:, :, 0][g_mask]))
                dv0 = float(np.median(flow[:, :, 1][g_mask]))
                if math.hypot(du0, dv0) < 2.5:
                    flow[:, :, 0] -= du0
                    flow[:, :, 1] -= dv0

            bx, by = float(B_use[0]), float(B_use[1])
            g_meas = (flow[:, :, 0] * bx + flow[:, :, 1] * by) / (bu * bu)
            e_perp = np.abs(flow[:, :, 0] * by - flow[:, :, 1] * bx) / bu
            sig_px = (0.85 / scale_div) + 0.6 * fb_err + 0.5 * e_perp
            tau2 = np.clip((sig_px / bu) ** 2, 0.0008, 0.05).astype(np.float32)
            obs_ok = inside & w_m & (fb_err < (1.2 / max(1.0, scale_div / 2.0))) & (e_perp < max(0.8, 1.8 / scale_div)) & (g_meas >= G_MIN) & (g_meas <= G_MAX)
            mu, var, a_beta, b_beta = remode_update(mu, var, a_beta, b_beta, g_meas, tau2, G_MIN, G_MAX, obs_ok)
            n_obs += obs_ok.astype(np.int16)
            m_used += 1

        if m_used < 4:
            continue
        p_in = a_beta / (a_beta + b_beta)
        sig_g = np.sqrt(var)
        h_est = zs * mu / np.maximum(1.0 + mu, 0.5)
        sig_h = zs * sig_g / np.maximum((1.0 + mu) ** 2, 0.25)
        conv = inside & (n_obs >= 4) & (p_in >= 0.62) & (sig_h <= 0.35) & (h_est >= -0.3) & (h_est <= 2.8)
        if conv.sum() < 20:
            continue

        ys, xs = np.nonzero(conv)
        hv = h_est[ys, xs]
        wv = (1.0 / np.maximum(sig_h[ys, xs] ** 2, 0.02)).astype(np.float32)
        u_full = (xs + 0.5) * scale_div - 0.5
        v_full = (ys + 0.5) * scale_div - 0.5
        a_w, b_w = ab_cam0(P, s, u_full, v_full, model_p)
        z_eff = zs - np.clip(hv, 0.0, 2.5)
        wn = P[s, 1] + a_w * z_eff
        we = P[s, 2] + b_w * z_eff
        gi = np.floor((wn - n0) / gc).astype(np.int32)
        gj = np.floor((we - e0) / gc).astype(np.int32)
        ok_g = (gi >= 0) & (gi < GN) & (gj >= 0) & (gj < GE)
        cell_id = gi[ok_g] * GE + gj[ok_g]
        bi = np.clip(np.round((hv[ok_g] - HB[0]) / 0.10).astype(np.int32), 0, NHB - 1)
        np.add.at(hist, (cell_id, bi), wv[ok_g])

    tot = hist.sum(axis=1)
    valid_c = tot >= (20.0 if gc == 0.25 else 50.0)
    cdf = np.cumsum(hist[valid_c], axis=1) / np.maximum(tot[valid_c, None], 1e-6)
    h_q92 = np.full(GN * GE, np.nan, dtype=np.float32)
    h_q92[valid_c] = HB[np.argmax(cdf >= 0.92, axis=1)]
    return h_q92.reshape(GN, GE), n0, e0, gc


def fuse_grids_05m(g1, g2, w1=0.5, w2=0.5):
    """Exact m8_hybrid_cam0 fusion rule on common 0.5 m lattice:
      - Where both sparse and dense have estimates: w1*sparse + w2*dense
      - Where only one has an estimate: keep it (union coverage)"""
    (h1, n01, e01, c1), (h2, n02, e02, c2) = g1, g2
    n0 = math.floor(min(n01, n02) * 2.0) / 2.0
    e0 = math.floor(min(e01, e02) * 2.0) / 2.0
    n1 = max(n01 + h1.shape[0] * c1, n02 + h2.shape[0] * c2)
    e1 = max(e01 + h1.shape[1] * c1, e02 + h2.shape[1] * c2)
    GN = int(math.ceil((n1 - n0) / 0.5)) + 2
    GE = int(math.ceil((e1 - e0) / 0.5)) + 2

    def samp(h, zn0, ze0, zc):
        k = max(1, int(round(0.5 / zc)))
        out = np.full((GN, GE), np.nan, dtype=np.float32)
        for ia in range(GN):
            a = int(round((n0 + ia * 0.5 - zn0) / zc))
            if a < 0 or a + k > h.shape[0]:
                continue
            for ib in range(GE):
                b = int(round((e0 + ib * 0.5 - ze0) / zc))
                if b < 0 or b + k > h.shape[1]:
                    continue
                v = h[a:a + k, b:b + k]
                if np.isfinite(v).sum() * 2 >= k * k:
                    out[ia, ib] = float(np.nanmax(v))
        return out

    A, B = samp(h1, n01, e01, c1), samp(h2, n02, e02, c2)
    both = np.isfinite(A) & np.isfinite(B)
    out = np.full((GN, GE), np.nan, dtype=np.float32)
    out[both] = w1 * A[both] + w2 * B[both]
    out[np.isfinite(A) & ~np.isfinite(B)] = A[np.isfinite(A) & ~np.isfinite(B)]
    out[~np.isfinite(A) & np.isfinite(B)] = B[~np.isfinite(A) & np.isfinite(B)]
    return out, n0, e0, 0.5


def main():
    t0 = time.time()
    tag = sys.argv[1] if len(sys.argv) > 1 else "s2"
    out_name = sys.argv[2] if len(sys.argv) > 2 else f"grid_{tag}_m8_onecmd.npz"
    lag = float(os.environ.get("LAG", "0.25"))
    scale_div = int(os.environ.get("SCALE_DIV", "1"))
    use_bimg = int(os.environ.get("USE_BIMG", "0")) > 0
    model_path = os.environ.get("CAM0_MODEL", "")
    model_p = json.load(open(model_path))["p"] if model_path and os.path.exists(model_path) else None

    P, IMG, _, _ = sd_load.load(tag, lag, cam=0)
    ALT = P[:, 10]
    air = ALT > 3.0
    assert 3.0 <= ALT[air].min() and ALT[air].max() <= 15.0, f"Unexpected altitude range: {ALT[air].min()}..{ALT[air].max()}"
    print(f"[m8_onecmd] tag={tag}, lag={lag}, scale_div={scale_div}, use_bimg={use_bimg}, model={os.path.basename(model_path) if model_p else 'nominal'}, "
          f"alt_range={ALT[air].min():.2f}..{ALT[air].max():.2f} m (med {np.median(ALT[air]):.2f} m)")

    H_step, ok_step, _ = HC.compute_step_homographies(tag, lag, cam=0)
    t1 = time.time()
    hs, ns0, es0, cs, pts = run_sparse_branch(P, IMG, use_bimg=use_bimg, model_p=model_p)
    print(f"  Sparse branch: {len(pts)} pts in {time.time()-t1:.1f}s")
    t2 = time.time()
    hd, nd0, ed0, cd = run_dense_dis_remode(tag, P, IMG, H_step, ok_step, scale_div=scale_div, model_p=model_p)
    print(f"  Dense DIS+REMODE ({W0//scale_div}x{H0//scale_div}): done in {time.time()-t2:.1f}s")

    hf, n0, e0, c = fuse_grids_05m((hs, ns0, es0, cs), (hd, nd0, ed0, cd), 0.5, 0.5)
    out_p = os.path.join(AGENT2, out_name)
    np.savez_compressed(out_p, h=hf, n0=n0, e0=e0, cell=c)
    p_sp = os.path.join(AGENT2, f"_tmp_sp_{out_name}")
    p_dn = os.path.join(AGENT2, f"_tmp_dn_{out_name}")
    np.savez_compressed(p_sp, h=hs, n0=ns0, e0=es0, cell=cs)
    np.savez_compressed(p_dn, h=hd, n0=nd0, e0=ed0, cell=cd)
    print(f"  Total runtime: {time.time()-t0:.1f}s")
    print("  SPARSE:", SG.score(tag, p_sp))
    print("  DENSE :", SG.score(tag, p_dn))
    print("  HYBRID:", SG.score(tag, out_p))
    os.remove(p_sp); os.remove(p_dn)


if __name__ == "__main__":
    main()
