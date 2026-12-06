#!/usr/bin/env python3
"""EXP-s289: which per-cell rule makes "free landing square" calls safe.  Reads the height histograms written
by relief_run2.py (hist2_<tag>_both<suf>.bin) and tries: minimum number of points per cell, percentile, height
limit, and how many cells of the square may be unseen.  Per rule, summed over the flights: squares called free,
share with a true obstacle inside, share of the truly free squares found.
Usage (OpenCV python): landing_rules.py <suffix> <square cells: 2|3> <tag> [<tag> ...]"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import truth_aligned as TA
suf, K, tags = sys.argv[1], int(sys.argv[2]), sys.argv[3:]
G, B = 128, 44
data = []
for t in tags:
    hist = np.fromfile(os.path.join(HERE, "hist2_%s_both%s.bin" % (t, suf)), np.uint8).reshape(G, G, B).astype(np.int32)
    occ, free, top, flip = TA.consolidated(t, True)
    T = np.full((G, G), -1, np.int8)                          # -1 unknown, 0 free, 1 obstacle
    for c in free: T[c[0] + 64, c[1] + 64] = 0
    for c in occ: T[c[0] + 64, c[1] + 64] = 1
    data.append((hist, T))
def squares(m):                                             # sum over K x K windows
    s = np.zeros((G - K + 1, G - K + 1), np.int32)
    for a in range(K):
        for b in range(K): s += m[a:G - K + 1 + a, b:G - K + 1 + b]
    return s
rows = []
for minc in (2, 4, 8, 16):
    for pct in (85, 95, 100):
        for thr in (0.3, 0.4, 0.6):
            for ring in (0, 1):                             # ring 1: the cells around the square must not be flagged either
                calls = wrong = truefree = hit = 0
                for hist, T in data:
                    tot = hist.sum(axis=2); cdf = np.cumsum(hist, axis=2)
                    b = np.argmax(cdf >= ((tot * pct + 99) // 100).clip(1)[:, :, None], axis=2); hq = -0.8 + (b + 0.5) * 0.1
                    low = (tot >= minc) & (hq < thr); high = (tot >= 2) & (hq >= thr)
                    ok = squares(low.astype(np.int32)) == K * K
                    if ring:
                        hp = np.pad(high, 1); big = np.zeros((G - K + 1, G - K + 1), np.int32)
                        for a in range(K + 2):
                            for bb in range(K + 2): big += hp[a:a + G - K + 1, bb:bb + G - K + 1]
                        ok &= big == 0
                    known = squares((T >= 0).astype(np.int32)) == K * K; tf = known & (squares((T == 1).astype(np.int32)) == 0)
                    seen = squares((tot >= 2).astype(np.int32)) == K * K
                    calls += (ok & known).sum(); wrong += (ok & known & ~tf).sum(); truefree += (tf & seen).sum(); hit += (ok & tf).sum()
                rows.append((wrong / max(1, calls), minc, pct, thr, ring, calls, wrong, hit / max(1, truefree)))
print("square %.1f m, flights %s, model %s" % (K * 0.5, " ".join(tags), suf))
for r in sorted(rows)[:14]: print("  wrong %4.1f %% | min points %2d, percentile %3d, limit %.1f m, ring %d | calls %4d (wrong %3d) | free squares found %2.0f %%" % (100 * r[0], r[1], r[2], r[3], r[4], r[5], r[6], 100 * r[7]))
base = [r for r in rows if r[1:5] == (2, 85, 0.4, 0)][0]
print("  today's rule: wrong %4.1f %% | calls %d | found %2.0f %%" % (100 * base[0], base[5], 100 * base[7]))
