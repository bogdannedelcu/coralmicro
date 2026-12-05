#!/usr/bin/env python3
"""EXP-s280: is the map in the wrong frame?  Apply each of the 8 axis flips / swaps about the centre of
the flight path plus a shift of up to +/-3 m to the map cells and score the agreement with the ground
truth: score = (obstacle cells on GT-occupied + flat cells on GT-free) - (obstacle on free + flat on
occupied).  Identity with zero shift should win if the frame is right."""
import sys, numpy as np
sys.argv = sys.argv[:1]
import eval_occupancy as E
m_obst, m_flat, stats, n = E.run_replay()
occ, free, drone = E.build_gt(n)
occ = set(occ); c0 = np.round(drone.mean(axis=0) / E.CELL)
T = {'identity': ((1, 0), (0, 1)), 'flip N': ((-1, 0), (0, 1)), 'flip E': ((1, 0), (0, -1)), 'rot 180': ((-1, 0), (0, -1)),
     'swap N<->E': ((0, 1), (1, 0)), 'rot +90': ((0, -1), (1, 0)), 'rot -90': ((0, 1), (-1, 0)), 'anti-transpose': ((0, -1), (-1, 0))}
def xf(cells, M, s):
    out = set()
    for a, b in cells:
        da, db = a - c0[0], b - c0[1]
        out.add((int(round(c0[0] + M[0][0] * da + M[0][1] * db + s[0])), int(round(c0[1] + M[1][0] * da + M[1][1] * db + s[1]))))
    return out
res = []
for name, M in T.items():
    for sa in range(-6, 7):
        for sb in range(-6, 7):
            o = xf(m_obst, M, (sa, sb)); f = xf(m_flat, M, (sa, sb))
            good = len(o & occ) + len(f & free); bad = len(o & free) + len(f & occ)
            res.append((good - bad, good, bad, name, sa * E.CELL, sb * E.CELL))
res.sort(reverse=True)
idn = [r for r in res if r[3] == 'identity' and r[4] == 0 and r[5] == 0][0]
print('map cells: %d obstacle, %d flat | GT: %d occupied, %d free' % (len(m_obst), len(m_flat), len(occ), len(free)))
print('as is (identity, no shift): score %d  (agree %d, disagree %d)  rank %d of %d' % (idn[0], idn[1], idn[2], res.index(idn) + 1, len(res)))
print('best 8:'); [print('  score %4d  agree %3d  disagree %3d  %-15s shift N %+.1f m  E %+.1f m' % r) for r in res[:8]]
print('best per transform:')
for name in T: r = max(x for x in res if x[3] == name); print('  %-15s score %4d (agree %3d, disagree %3d) at shift N %+.1f E %+.1f' % (name, r[0], r[1], r[2], r[4], r[5]))
sc = np.array([r[0] for r in res]); print('all %d hypotheses: score mean %.1f, std %.1f, max %d' % (len(sc), sc.mean(), sc.std(), sc.max()))
