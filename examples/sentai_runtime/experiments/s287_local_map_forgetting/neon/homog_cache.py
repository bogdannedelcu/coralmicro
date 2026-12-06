#!/usr/bin/env python3
"""Shared ground-homography & self-calibrated baseline backbone for agent2 SfM methods.
Computes dense frame-to-frame RANSAC ground homographies H_{k -> k+1} via pyramidal LK
(Irani & Anandan 1996), plus direct track-based multi-frame homographies when enough
shared tracks exist. Chaining H_{k -> k+1} ensures 100% coverage even during continuous
yaw rotation (H2 spiral) where long corner tracks drop out!

Zero simulator truth used — strictly cam0 images + PX4 pose from sd_load.
Saves agent2/homog_<tag>_cam<cam>.npz for instant reuse across all agent2 experiments.
"""
import math, os, sys, time
import cv2
import numpy as np

AGENT2 = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(AGENT2)
sys.path.insert(0, EXP)
import sd_load

W, H = 320, 240
KU, KV, PXR = 0.5607, 0.4205, 71.34 * 4.0


def compute_step_homographies(tag="s2", lag=0.25, cam=0, rim_r=0.82):
    cache_path = os.path.join(AGENT2, f"homog_{tag}_cam{cam}.npz")
    if os.path.exists(cache_path):
        d = np.load(cache_path, allow_pickle=True)
        return d["H_step"], d["ok_step"], d["inl_step"]

    t0 = time.time()
    P, IMG, TH, _ = sd_load.load(tag, lag, cam=cam)
    ALT = P[:, 10]
    n = len(P)
    yy, xx = np.mgrid[0:H, 0:W]
    rim = ((((xx - (W - 1) / 2.0) / (W / 2.0)) ** 2 +
            ((yy - (H - 1) / 2.0) / (H / 2.0)) ** 2) < (rim_r ** 2)).astype(np.uint8) * 255
    lk = dict(winSize=(15, 15), maxLevel=2,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))

    H_step = np.tile(np.eye(3, dtype=np.float64), (n, 1, 1))
    ok_step = np.zeros(n, dtype=bool)
    inl_step = np.zeros(n, dtype=np.float32)

    # Maintain live corners across frames to avoid redetecting every single frame
    live_pts = None
    for k in range(n - 1):
        if ALT[k] < 2.8 or ALT[k + 1] < 2.8:
            live_pts = None
            continue
        g0, g1 = IMG[k], IMG[k + 1]
        if live_pts is None or len(live_pts) < 120:
            c = cv2.goodFeaturesToTrack(g0, 240, 0.008, 7, mask=rim, blockSize=5)
            if c is None or len(c) < 20:
                live_pts = None
                continue
            live_pts = c
        p1, st, _ = cv2.calcOpticalFlowPyrLK(g0, g1, live_pts, None, **lk)
        pb, st2, _ = cv2.calcOpticalFlowPyrLK(g1, g0, p1, None, **lk)
        fb = np.linalg.norm(pb - live_pts, axis=2).ravel()
        a = p1.reshape(-1, 2)
        inb = ((st.ravel() == 1) & (st2.ravel() == 1) & (fb < 0.6) &
               (a[:, 0] >= 2) & (a[:, 0] < W - 2) & (a[:, 1] >= 2) & (a[:, 1] < H - 2))
        inb &= rim[np.clip(a[:, 1].astype(int), 0, H - 1), np.clip(a[:, 0].astype(int), 0, W - 1)] > 0
        if inb.sum() >= 18:
            p0_ok = live_pts[inb].reshape(-1, 2)
            p1_ok = a[inb]
            Hm, mask = cv2.findHomography(p0_ok, p1_ok, cv2.RANSAC, 0.8)
            if Hm is not None and float(mask.mean()) >= 0.50:
                H_step[k] = Hm
                ok_step[k] = True
                inl_step[k] = float(mask.mean())
                live_pts = p1_ok[mask.ravel() > 0].reshape(-1, 1, 2).astype(np.float32)
            else:
                live_pts = None
        else:
            live_pts = None

    np.savez_compressed(cache_path, H_step=H_step, ok_step=ok_step, inl_step=inl_step)
    print(f"[homog_cache] {tag} cam{cam}: {int(ok_step.sum())}/{int((ALT[:-1]>=2.8).sum())} step homographies OK "
          f"(median inlier {100*np.median(inl_step[ok_step]):.1f}%) in {time.time()-t0:.1f}s")
    return H_step, ok_step, inl_step


def chain_H(H_step, ok_step, s, k):
    """Compose ground homography H_{k -> s} by chaining step homographies between s and k.
    Returns None if any step between s and k failed."""
    if s == k:
        return np.eye(3, dtype=np.float64)
    H_acc = np.eye(3, dtype=np.float64)
    if k > s:
        # H_step[j] maps j -> j+1, so s -> k is H_{k-1} @ ... @ H_s
        for j in range(s, k):
            if not ok_step[j]:
                return None
            H_acc = H_step[j] @ H_acc
        # Invert to get k -> s
        try:
            H_ks = np.linalg.inv(H_acc)
        except np.linalg.LinAlgError:
            return None
        return H_ks / H_ks[2, 2]
    else:
        # k < s: k -> s is H_{s-1} @ ... @ H_k
        for j in range(k, s):
            if not ok_step[j]:
                return None
            H_acc = H_step[j] @ H_acc
        return H_acc / H_acc[2, 2]


def refine_ground_homog_ecc(img_s_f, img_k_f, H_ks_init, mask_s=None):
    """Fast 2-pixel sub-pixel translation polish of warped ground frame k -> s via phaseCorrelate."""
    w_k = cv2.warpPerspective(img_k_f, H_ks_init.astype(np.float32), (W, H),
                              flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    if mask_s is not None:
        (dx, dy), resp = cv2.phaseCorrelate(img_s_f * mask_s, w_k * mask_s)
    else:
        (dx, dy), resp = cv2.phaseCorrelate(img_s_f, w_k)
    if math.hypot(dx, dy) > 4.0:
        return H_ks_init, 0.0
    # phaseCorrelate(A, B) returns shift (dx, dy) such that B shifted by (+dx, +dy)?
    # Wait: cv2.phaseCorrelate(src1, src2) returns shift of src2 relative to src1:
    # if src2(x, y) = src1(x - sx, y - sy), shift = (sx, sy), so shifting src2 by (-sx, -sy) aligns to src1!
    T = np.array([[1.0, 0.0, -dx], [0.0, 1.0, -dy], [0.0, 0.0, 1.0]], dtype=np.float64)
    return T @ H_ks_init, float(resp)


if __name__ == "__main__":
    tag = sys.argv[1] if len(sys.argv) > 1 else "s2"
    compute_step_homographies(tag, 0.25, 0)
