#!/usr/bin/env python3
"""EXP-s287: load an SD capture (sd_<tag>/*.bin) in the layout the prototypes use, with the pose taken
`lag` seconds before each frame's tick (image-to-pose delay compensation, see sync_lag.py).
load(tag, lag, cam) -> P (n x 13, board pose tuple layout: 1 x, 2 y, 7 roll, 8 pitch, 9 yaw, 10 height),
                       IMG (n x 240 x 320), TH (host time of each frame), info (dict)
Height is taken from the local position (z at start minus z, 44 Hz), not from GLOBAL_POSITION_INT.
Host time: the board's x, y track is slid against the simulator track (dense_<tag>_gtpoll.jsonl)."""
import glob, json, os
import numpy as np
import hirec as HR
HERE = os.path.dirname(os.path.abspath(__file__))
_cache = {}

def _raw(tag):
    if tag not in _cache: _cache[tag] = HR.parse(sorted(glob.glob(os.path.join(HERE, "sd_%s" % tag, "*.bin"))))
    return _cache[tag]

def clock_offset(tag, T, x, y):
    g = np.array([json.loads(l)[:3] for l in open(os.path.join(HERE, "dense_%s_gtpoll.jsonl" % tag)) if l.startswith("[")])
    tg = np.arange(T[0] + 20, T[-1] - 20, 0.2); xb, yb = np.interp(tg, T, x), np.interp(tg, T, y)
    best = (1e9, 0.0)
    for step, span in ((0.5, None), (0.02, 1.0)):
        cands = np.arange(g[0, 0] - T[-1], g[-1, 0] - T[0], step) if span is None else np.arange(best[1] - span, best[1] + span, step)
        for off in cands:
            q = tg + off
            if q[0] < g[0, 0] or q[-1] > g[-1, 0]: continue
            e = np.mean(np.abs(np.interp(q, g[:, 0], g[:, 1]) - xb) + np.abs(np.interp(q, g[:, 0], g[:, 2]) - yb))
            if e < best[0]: best = (e, off)
    return best[1], best[0]

def load(tag, lag=0.0, cam=0):
    D = _raw(tag)
    o = np.argsort(D["tick"], kind="stable"); T = D["tick"][o] / 1000.0; Q = D["pose"][o].astype(float)
    _, u = np.unique(T, return_index=True); T = T[u]; Q = Q[u]
    yaw = np.unwrap(Q[:, 8]); zg = float(np.median(Q[:20, 2]))
    off, err = clock_offset(tag, T, Q[:, 0], Q[:, 1])
    k = D["cam"] == cam; t = D["tick"][k] / 1000.0; q = t - lag
    P = np.zeros((k.sum(), 13))
    P[:, 1] = np.interp(q, T, Q[:, 0]); P[:, 2] = np.interp(q, T, Q[:, 1]); P[:, 7] = np.interp(q, T, Q[:, 6]); P[:, 8] = np.interp(q, T, Q[:, 7])
    P[:, 9] = np.interp(q, T, yaw); P[:, 10] = zg - np.interp(q, T, Q[:, 2])
    info = dict(clock_offset=off, track_error_m=err, rel_alt_minus_local_height_median=float(np.median(Q[:, 9] - (zg - Q[:, 2]))))
    return P, D["img"][k], t + off, info
