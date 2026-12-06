#!/usr/bin/env python3
"""EXP-s289: landing-pad choice from the height histograms (the map's real use).  A cell is "confirmed free"
when it has at least MINC points and its PCT-th percentile height is below THR; the pad is the centre of the
largest square of confirmed-free cells (Chebyshev distance transform; hazard-map site selection as in Johnson
et al. 2002 and Schoppmann et al. 2021).  Truth check per pad: true obstacle inside the central 1 x 1 m, and the
true clearance (distance from the pad centre to the nearest true obstacle cell).
Usage (OpenCV python): pad_pick.py <suffix> <tag> [...]     env: MINC PCT THR TOP"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import truth_aligned as TA
suf, tags = sys.argv[1], sys.argv[2:]
MINC, PCT, THR, TOP = int(os.environ.get("MINC", "4")), int(os.environ.get("PCT", "95")), float(os.environ.get("THR", "0.4")), int(os.environ.get("TOP", "5"))
RULE = os.environ.get("RULE", "plain"); VMIN = int(os.environ.get("VMIN", "2"))
G, B = 128, 44
def pads(hist, top=TOP):
    tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2)
    def pct(q): return -0.8 + (np.argmax(cdf >= ((tot * q + 99) // 100).clip(1)[:, :, None], axis=2) + 0.5) * 0.1
    if RULE == "plain": free = (tot >= MINC) & (pct(PCT) < THR)
    else:                                                    # AgentNeon's safe cell: 90th percentile below 0.3 m and the 4 neighbours ...
        seen = tot >= 2; free = seen & (pct(90) < 0.3); h85 = pct(85)
        bad = seen & (h85 >= 0.5) if RULE == "g7" else (~seen | (h85 >= 0.4))    # g7: ... not flagged at 0.5 m; g19: ... all seen and below 0.4 m
        nb = np.zeros_like(bad); nb[1:] |= bad[:-1]; nb[:-1] |= bad[1:]; nb[:, 1:] |= bad[:, :-1]; nb[:, :-1] |= bad[:, 1:]
        free &= ~nb
    d = free.astype(np.int32)                               # d = half-size (cells) of the free square centred on the cell
    for k in range(1, 12):
        e = np.zeros_like(free); e[1:-1, 1:-1] = True
        for a in (-1, 0, 1):
            for bb in (-1, 0, 1): e[1:-1, 1:-1] &= (d >= k)[1 + a:G - 1 + a, 1 + bb:G - 1 + bb]
        if not e.any(): break
        d[e] = k + 1
    out = []; dd = d.copy()
    for _ in range(top):
        i, j = np.unravel_index(np.argmax(dd), dd.shape); v = dd[i, j]
        if v < VMIN: break                                   # VMIN 2: at least 3 x 3 cells (1.5 m) confirmed free
        out.append((i, j, v)); dd[max(0, i - 2 * v):i + 2 * v + 1, max(0, j - 2 * v):j + 2 * v + 1] = 0
    return out
if __name__ == "__main__":
    n = bad = 0
    for t in tags:
        hist = np.fromfile(os.path.join(HERE, "hist2_%s_both%s.bin" % (t, suf)), np.uint8).reshape(G, G, B).astype(np.int32)
        occ, free, top, flip = TA.consolidated(t, True); occs = np.array(sorted(occ)) if occ else np.zeros((0, 2))
        line = []
        for i, j, v in pads(hist):
            c = (i - 64, j - 64); known = all((c[0] + a, c[1] + b) in occ or (c[0] + a, c[1] + b) in free for a in (-1, 0, 1) for b in (-1, 0, 1))
            hit = any((c[0] + a, c[1] + b) in occ for a in (-1, 0, 1) for b in (-1, 0, 1))      # 1.5 x 1.5 m around the centre cell
            clr = 0.5 * np.hypot(occs[:, 0] - c[0], occs[:, 1] - c[1]).min() if len(occs) else 9.9
            line.append("%.1f m sq %s clr %.1f m" % ((2 * v - 1) * 0.5, "UNKNOWN" if not known else ("OBSTACLE" if hit else "ok"), clr))
            if known: n += 1; bad += hit
        print("%-3s %s" % (t, " | ".join(line) if line else "no pad of 1.5 m"))
    print("pads with truth: %d, with an obstacle in the central 1.5 m: %d   (rule %s; min points %d, percentile %d, limit %.1f m)" % (n, bad, RULE, MINC, PCT, THR))
