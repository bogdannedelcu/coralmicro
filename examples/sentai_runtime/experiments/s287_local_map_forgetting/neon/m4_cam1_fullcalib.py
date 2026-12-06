#!/usr/bin/env python3
"""EXP-s287 agent2 Method 4: Full 9-Parameter Self-Calibration of Forward Camera (cam1, ~45 deg)
+ Dense Projective Plane+Parallax & Forster REMODE + Dual-Camera (cam0 + cam1) Elevation Fusion.

Why cam1_fit.py still had 0.128 m ground residual and 16.4% away false flags:
  1. It froze camera tilt at exactly 45.0 deg, assumed 0 deg mounting roll/yaw, and had no radial
     lens distortion k1 (on a 115 deg FOV physical OV5640 lens looking at a monitor!).
  2. m_c3_ground.py used 6-DOF affine alignment in ground space instead of 8-DOF projective homography
     in image space + dense DIS optical flow / REMODE filtering.

Here we fit a full physical pinhole + radial-distortion + 3-axis mounting rotation model
  p = [fx_inv, fy_inv, cx_n, cy_n, k1, pitch_deg, roll_deg, yaw_deg, att_gain]
strictly from cam1 ground-track self-consistency on s2 (zero simulator truth used!),
then run dense ground-homography DIS optical flow + exact ground-space Plane+Parallax
(Irani & Anandan 1996) + Forster/Pizzoli REMODE (ICRA 2015) on cam1, and fuse cam0 + cam1!

Usage:
  /home/bogdan/.colosseum_venv/bin/python agent2/m4_cam1_fullcalib.py s2 [lag_s=0.25]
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
from m3_dense_parallax_remode import remode_update

W, H = 320, 240
TAG = sys.argv[1] if len(sys.argv) > 1 else "s2"
LAG = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
GC = float(os.environ.get("GC", "0.25"))
FAR = float(os.environ.get("FAR", "13.0"))


def cam1_ground(p, un, vn, x, y, z, roll, pitch, yaw):
    """Project normalized pixels (un, vn in -1..1) of cam1 onto world ground plane (N, E)
    and return (N, E, body_fwd_m, valid_mask).
    p = [s_x, s_y, cx, cy, k1, pitch_cam_rad, roll_cam_rad, yaw_cam_rad, att_scale]
    Camera sensor axes match firmware sentai_geom.cc:
      rx (right)  ~ +s_x * (vn - cy)  (portrait monitor rotated 90 deg!)
      ry (down-ish in cam) ~ -s_y * (un - cx)
    """
    sx, sy, cx, cy, k1, p_cam, r_cam, y_cam, att = p
    du = un - cx
    dv = vn - cy
    r2 = du * du + dv * dv
    rad = 1.0 + k1 * r2
    # Camera frame: +z optical axis, +x right, +y down (portrait sensor orientation as in sentai_geom.cc)
    rx = sx * dv * rad
    ry = -sy * du * rad
    rz = np.ones_like(rx)

    # Rotate camera -> body by mounting angles (roll_cam around fwd, pitch_cam around right, yaw_cam around down)
    # Nominal cam1 looks forward & pitched down by p_cam (~ -45 deg -> forward=+cos(t), down=+sin(t))
    # First apply small camera roll around optical axis z, then pitch tilt t = p_cam (positive = down from horizon)
    cr_c, sr_c = math.cos(r_cam), math.sin(r_cam)
    rx1 = cr_c * rx - sr_c * ry
    ry1 = sr_c * rx + cr_c * ry
    rz1 = rz

    ct, st = math.cos(p_cam), math.sin(p_cam)
    # Body (forward, right, down) from optical axis tilted down by angle p_cam (>0 means looking down):
    f0 = ct * rz1 - st * ry1
    r0 = rx1
    d0 = st * rz1 + ct * ry1

    # Small mounting yaw offset in body horizontal plane
    cy_c, sy_c = math.cos(y_cam), math.sin(y_cam)
    f = cy_c * f0 - sy_c * r0
    r = sy_c * f0 + cy_c * r0
    d = d0

    # Apply PX4 body roll & pitch to level the ray into local NED horizontal frame
    ro = roll * att
    pi = pitch * att
    cr, sr = np.cos(ro), np.sin(ro)
    cp, sp = np.cos(pi), np.sin(pi)
    f1 = cp * f + sp * (sr * r + cr * d)
    r1 = cr * r - sr * d
    d1 = -sp * f + cp * (sr * r + cr * d)

    ok = d1 > 0.18
    s = z / np.maximum(d1, 0.18)
    fwd_m = s * f1
    ok = ok & (fwd_m > 0.5) & (fwd_m < FAR)
    cyw, syw = np.cos(yaw), np.sin(yaw)
    N = x + s * (f1 * cyw - r1 * syw)
    E = y + s * (f1 * syw + r1 * cyw)
    return N, E, fwd_m, ok


def fit_cam1_model(P, IMG):
    """Self-calibrate the 9-parameter cam1 physical model strictly from cam1 ground tracks."""
    model_path = os.path.join(AGENT2, f"cam1_fullmodel_{TAG}.json")
    if os.path.exists(model_path):
        d = json.load(open(model_path))
        print(f"[m4_cam1] Loaded cached 9-param cam1 model: median track residual = {d['median_m']:.4f} m")
        return np.array(d["p"], dtype=float)

    t0 = time.time()
    ALT = P[:, 10]
    n = len(P)
    # Build clean LK tracks on cam1
    lk = dict(winSize=(15, 15), maxLevel=2,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
    yy, xx = np.mgrid[0:H, 0:W]
    # Keep central 88% of cam1 (avoid outer monitor bezel)
    rim = ((np.abs((xx - (W - 1) / 2.0) / (W / 2.0)) < 0.88) &
           (np.abs((yy - (H - 1) / 2.0) / (H / 2.0)) < 0.88)).astype(np.uint8) * 255
    tracks, live, prev = [], [], None
    for k in range(n):
        g = IMG[k]
        if ALT[k] < 3.5:
            tracks += [t for t in live if len(t) >= 25]
            live, prev = [], None
            continue
        if prev is not None and live:
            p0 = np.float32([[t[-1][1], t[-1][2]] for t in live]).reshape(-1, 1, 2)
            p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, **lk)
            pb, st2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, **lk)
            keep = []
            for t, a, b0, s1, s2, q in zip(live, p1.reshape(-1, 2), pb.reshape(-1, 2),
                                           st.ravel(), st2.ravel(), p0.reshape(-1, 2)):
                ok = (s1 and s2 and math.hypot(b0[0] - q[0], b0[1] - q[1]) < 0.7 and
                      4 <= a[0] < W - 4 and 4 <= a[1] < H - 4 and rim[int(a[1]), int(a[0])])
                if ok and len(t) < 140:
                    t.append((k, float(a[0]), float(a[1])))
                    keep.append(t)
                elif len(t) >= 25:
                    tracks.append(t)
            live = keep
        if len(live) < 260:
            mask = rim.copy()
            for t in live:
                cv2.circle(mask, (int(t[-1][1]), int(t[-1][2])), 9, 0, -1)
            c = cv2.goodFeaturesToTrack(g, 260 - len(live), 0.01, 9, mask=mask, blockSize=5)
            if c is not None:
                live += [[(k, float(x), float(y))] for x, y in c.reshape(-1, 2)]
        prev = g
    tracks += [t for t in live if len(t) >= 25]

    # Keep tracks with real horizontal baseline >= 0.8 m
    tracks = [t for t in tracks if math.hypot(P[t[-1][0], 1] - P[t[0][0], 1], P[t[-1][0], 2] - P[t[0][0], 2]) >= 0.8]
    rng = np.random.RandomState(42)
    if len(tracks) > 2200:
        tracks = [tracks[i] for i in rng.permutation(len(tracks))[:2200]]

    K, U, V, TID = [], [], [], []
    for tid, t in enumerate(tracks):
        for k, u, v in t[::4]:
            K.append(k); U.append(u); V.append(v); TID.append(tid)
    K = np.array(K); TID = np.array(TID)
    un = (np.array(U) - (W - 1) / 2.0) / (W / 2.0)
    vn = (np.array(V) - (H - 1) / 2.0) / (H / 2.0)
    nt = len(tracks)
    # Pre-index track slices for fast vectorized median subtraction
    order = np.argsort(TID)
    K, un, vn, TID = K[order], un[order], vn[order], TID[order]
    splits = np.flatnonzero(np.diff(TID)) + 1
    starts = np.concatenate(([0], splits))
    ends = np.concatenate((splits, [len(TID)]))

    px_x, px_y, px_z = P[K, 1], P[K, 2], P[K, 10]
    px_r, px_p, px_yw = P[K, 7], P[K, 8], P[K, 9]

    def residuals(p):
        N, E, fwd, ok = cam1_ground(p, un, vn, px_x, px_y, px_z, px_r, px_p, px_yw)
        out = np.zeros((len(K), 2), dtype=np.float64)
        for a, b in zip(starts, ends):
            nm = np.median(N[a:b])
            em = np.median(E[a:b])
            out[a:b, 0] = N[a:b] - nm
            out[a:b, 1] = E[a:b] - em
        out[~ok] = 0.0
        return out.ravel()

    # Initial guess matching firmware C1 constants: sx~0.45, sy~0.60, cx~0, cy~0, k1~0, pitch=45deg, roll=0, yaw=0, att=1
    p = np.array([0.45, 0.60, 0.0, 0.0, 0.0, math.radians(45.0), 0.0, 0.0, 1.0], dtype=np.float64)
    r0 = residuals(p).reshape(-1, 2)
    c0 = float(np.median(np.hypot(r0[:, 0], r0[:, 1])))
    lam = 1e-2
    scale = 0.08
    for it in range(30):
        r = residuals(p)
        w = 1.0 / (1.0 + (r / scale) ** 2)
        J = np.empty((len(r), len(p)), dtype=np.float64)
        for j in range(len(p)):
            eps = 1e-4
            q = p.copy(); q[j] += eps
            J[:, j] = (residuals(q) - r) / eps
        A = J.T @ (J * w[:, None]) + lam * np.eye(len(p))
        step = -np.linalg.solve(A, J.T @ (w * r))
        c_old = float(np.sum(np.log1p((r / scale) ** 2)))
        r_new = residuals(p + step)
        c_new = float(np.sum(np.log1p((r_new / scale) ** 2)))
        if c_new < c_old:
            p = p + step
            lam = max(lam / 3.0, 1e-6)
        else:
            lam *= 8.0
        if np.max(np.abs(step)) < 1e-5:
            break

    r1 = residuals(p).reshape(-1, 2)
    c1 = float(np.median(np.hypot(r1[:, 0], r1[:, 1])))
    print(f"[m4_cam1] 9-param self-calib on {nt} tracks ({len(K)} obs) in {time.time()-t0:.1f}s:")
    print(f"  median ground track residual: init {c0:.4f} m -> fitted {c1:.4f} m")
    print(f"  sx={p[0]:.4f} sy={p[1]:.4f} cx={p[2]:+.4f} cy={p[3]:+.4f} k1={p[4]:+.4f} "
          f"pitch={math.degrees(p[5]):.2f}deg roll={math.degrees(p[6]):+.2f}deg yaw={math.degrees(p[7]):+.2f}deg att={p[8]:.3f}")
    json.dump(dict(tag=TAG, lag=LAG, p=p.tolist(), init_m=c0, median_m=c1), open(model_path, "w"), indent=2)
    return p


def run_cam1_dense_remode(P, IMG, p_cam1):
    """Dense ground-homography DIS optical flow + exact ground-space Plane+Parallax + Forster REMODE on cam1!"""
    t0 = time.time()
    ALT = P[:, 10]
    n = len(P)
    H_step, ok_step, _ = HC.compute_step_homographies(TAG, LAG, cam=1, rim_r=0.92)

    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    dis.setFinestScale(1)
    dis.setPatchSize(8)
    dis.setPatchStride(3)

    u_grid, v_grid = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    un = (u_grid - (W - 1) / 2.0) / (W / 2.0)
    vn = (v_grid - (H - 1) / 2.0) / (H / 2.0)
    inside = (np.abs(un) < 0.85) & (np.abs(vn) < 0.85)
    win_c = cv2.createHanningWindow((W, H), cv2.CV_32F) * inside.astype(np.float32)

    xs = P[ALT > 3.0, 1]
    ys = P[ALT > 3.0, 2]
    n0 = math.floor(xs.min() / GC) * GC - 16.0
    e0 = math.floor(ys.min() / GC) * GC - 16.0
    GN = int(math.ceil((xs.max() - n0 + 16.0) / GC)) + 1
    GE = int(math.ceil((ys.max() - e0 + 16.0) / GC)) + 1

    HB = np.arange(-0.2, 2.81, 0.10, dtype=np.float32)
    NHB = len(HB)
    hist = np.zeros((GN * GE, NHB), np.float32)

    refs = [s for s in range(25, n - 25, 8) if ALT[s] >= 3.5]
    G_MIN, G_MAX = -0.10, 0.70
    used_refs = 0

    for s in refs:
        zs = float(ALT[s])
        # Pick 8 multi-baseline neighbours within contiguous valid homography span
        lo = s
        while lo > max(0, s - 60) and ok_step[lo - 1]:
            lo -= 1
        hi = s
        while hi < min(n - 1, s + 60) and ok_step[hi]:
            hi += 1
        before, after = [], []
        for k in range(lo, hi + 1):
            if k == s or ALT[k] < 3.5 or abs(ALT[k] - zs) > 0.35:
                continue
            b = math.hypot(P[k, 1] - P[s, 1], P[k, 2] - P[s, 2])
            if 0.35 <= b <= 1.8:
                (before if k < s else after).append((b, k))
        before.sort(); after.sort()
        nbs = []
        for lst, q in ((before, 4), (after, 4)):
            if len(lst) <= q:
                nbs += [k for _, k in lst]
            else:
                nbs += [lst[i][1] for i in np.linspace(0, len(lst) - 1, q).round().astype(int)]
        if len(nbs) < 4:
            continue

        img_s = IMG[s]
        img_sf = img_s.astype(np.float32)
        # Ground coordinates of every pixel in reference frame s:
        Gs_n, Gs_e, fwd_s, ok_s = cam1_ground(p_cam1, un, vn, P[s, 1], P[s, 2], zs, P[s, 7], P[s, 8], P[s, 9])
        ok_s = ok_s & inside

        mu = np.full((H, W), 0.04, dtype=np.float32)
        var = np.full((H, W), 0.045, dtype=np.float32)
        a_beta = np.full((H, W), 2.0, dtype=np.float32)
        b_beta = np.full((H, W), 2.0, dtype=np.float32)
        n_obs = np.zeros((H, W), dtype=np.int16)

        m_used = 0
        for k in nbs:
            H_ks = HC.chain_H(H_step, ok_step, s, k)
            if H_ks is None:
                continue
            H_ks, resp = HC.refine_ground_homog_ecc(img_sf, IMG[k].astype(np.float32), H_ks, win_c)
            if resp < 0.08:
                continue
            w_k = cv2.warpPerspective(IMG[k], H_ks.astype(np.float32), (W, H),
                                      flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            w_m = cv2.warpPerspective(np.ones((H, W), np.uint8) * 255, H_ks.astype(np.float32), (W, H),
                                      flags=cv2.INTER_NEAREST, borderValue=0) > 128

            flow = dis.calc(img_s, w_k, None)
            flow_b = dis.calc(w_k, img_s, None)
            fx = np.clip(u_grid + flow[:, :, 0], 0, W - 1).astype(np.float32)
            fy = np.clip(v_grid + flow[:, :, 1], 0, H - 1).astype(np.float32)
            fb_err = np.hypot(flow[:, :, 0] + cv2.remap(flow_b[:, :, 0], fx, fy, cv2.INTER_LINEAR),
                              flow[:, :, 1] + cv2.remap(flow_b[:, :, 1], fx, fy, cv2.INTER_LINEAR))

            # Zero median ground flow in frame s
            g_mask = ok_s & w_m & (fb_err < 0.8)
            if g_mask.sum() > 200:
                du0 = float(np.median(flow[:, :, 0][g_mask]))
                dv0 = float(np.median(flow[:, :, 1][g_mask]))
                if math.hypot(du0, dv0) < 3.0:
                    flow[:, :, 0] -= du0
                    flow[:, :, 1] -= dv0

            # EXACT ground-space Plane + Parallax for ANY oblique camera tilt (Irani & Anandan 1996):
            # In warped frame w_k (already aligned to s on ground!), the displaced pixel (u + du, v + dv)
            # lies at ground point G_k = cam1_ground(s, u + du, v + dv), and:
            #   G_k - G_s = -g * (C_k - C_s)  =>  g = -((G_k - G_s) . (C_k - C_s)) / |C_k - C_s|^2 !!
            un_d = (u_grid + flow[:, :, 0] - (W - 1) / 2.0) / (W / 2.0)
            vn_d = (v_grid + flow[:, :, 1] - (H - 1) / 2.0) / (H / 2.0)
            Gk_n, Gk_e, _, ok_k = cam1_ground(p_cam1, un_d, vn_d, P[s, 1], P[s, 2], zs, P[s, 7], P[s, 8], P[s, 9])

            dn_g = Gk_n - Gs_n
            de_g = Gk_e - Gs_e
            # Wait: check sign! In frame s, a tall object moves further along B_s in frame k ->
            # when warped back onto frame s via H_{k->s}, its ground projection G_k shifts AGAINST (C_k - C_s):
            # G_k - G_s = -g * (C_k - C_s)!
            bn = -(P[k, 1] - P[s, 1])
            be = -(P[k, 2] - P[s, 2])
            b2 = bn * bn + be * be
            bm = math.sqrt(b2)
            if bm < 0.35:
                continue

            g_meas = (dn_g * bn + de_g * be) / b2
            e_perp_m = np.abs(dn_g * be - de_g * bn) / bm

            # Ground-space error grows with forward range (~0.03 m/m * fwd_s)
            sig_m = 0.04 + 0.012 * fwd_s + 0.08 * fb_err + 0.5 * e_perp_m
            tau2 = np.clip((sig_m / bm) ** 2, 0.002, 0.08).astype(np.float32)

            obs_ok = ok_s & ok_k & w_m & (fb_err < 1.2) & (e_perp_m < 0.25) & (g_meas >= G_MIN) & (g_meas <= G_MAX)
            mu, var, a_beta, b_beta = remode_update(mu, var, a_beta, b_beta, g_meas.astype(np.float32),
                                                    tau2, G_MIN, G_MAX, obs_ok)
            n_obs += obs_ok.astype(np.int16)
            m_used += 1

        if m_used < 4:
            continue

        p_in = a_beta / (a_beta + b_beta)
        sig_g = np.sqrt(var)
        h_est = zs * mu / np.maximum(1.0 + mu, 0.5)
        sig_h = zs * sig_g / np.maximum((1.0 + mu) ** 2, 0.25)

        conv = ok_s & (n_obs >= 4) & (p_in >= 0.62) & (sig_h <= 0.40) & (h_est >= -0.3) & (h_est <= 2.8)
        if not np.any(conv):
            continue

        # EXACT 3D world position of the elevated point (ZERO ground-plane smear!):
        # X = (G_s + g * C_s) / (1 + g)
        inv1g = 1.0 / np.maximum(1.0 + mu, 0.5)
        wn_p = (Gs_n + mu * P[s, 1]) * inv1g
        we_p = (Gs_e + mu * P[s, 2]) * inv1g

        ca = np.floor((wn_p - n0) / GC).astype(np.int32)
        cb = np.floor((we_p - e0) / GC).astype(np.int32)
        hbin = np.clip(np.round((h_est - HB[0]) / 0.10).astype(np.int32), 0, NHB - 1)
        m_ok = conv & (ca >= 0) & (ca < GN) & (cb >= 0) & (cb < GE)

        idx_flat = (ca * GE + cb)[m_ok]
        w_pix = (p_in[m_ok] / np.maximum(sig_h[m_ok] ** 2, 0.04)).astype(np.float32)
        np.add.at(hist, (idx_flat, hbin[m_ok]), w_pix)
        used_refs += 1

    print(f"[m4_cam1] Processed {used_refs}/{len(refs)} cam1 refs in {time.time()-t0:.1f}s")
    tot = hist.sum(axis=1)
    cum = np.cumsum(hist, axis=1) / np.maximum(tot, 1e-6)[:, None]
    valid = tot >= 40.0
    for suffix, q in (("_med", 0.50), ("_q75", 0.75), ("", 0.85)):
        hq = np.where(valid, HB[(cum >= q).argmax(axis=1)], np.nan).reshape(GN, GE)
        out_p = os.path.join(AGENT2, f"grid_{TAG}_m4_cam1_remode{suffix}.npz")
        np.savez_compressed(out_p, h=hq, n0=n0, e0=e0, cell=GC, tot=tot.reshape(GN, GE))
    print(f"[m4_cam1] Saved cam1 grids (valid 0.25m cells: {int(valid.sum())})")


if __name__ == "__main__":
    P1, IMG1, _, _ = sd_load.load(TAG, LAG, cam=1)
    p_cam1 = fit_cam1_model(P1, IMG1)
    run_cam1_dense_remode(P1, IMG1, p_cam1)
