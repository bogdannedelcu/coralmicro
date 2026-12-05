#!/usr/bin/env python3
"""EXP-s280 (OP-S10-W28-T2): occupancy evaluation of sentai_geom against AirSim depth ground truth.

Why: the replay metric used so far ("box within 1 m of any GT point") scores RANDOM boxes at 95 %.
Here the map and the ground truth are both rasterised on the same grid and compared cell by cell, only
where the ground truth actually observed the world, and every number is printed next to three
baselines that a useful map must beat: empty map, random map with the same number of cells, and
"everything occupied".

  recall     = GT-occupied cells the map marks as obstacle / GT-occupied cells
  false-pos  = GT-free cells the map marks as obstacle     / GT-free cells
  precision  = map obstacle cells that are GT-occupied     / map obstacle cells (inside the observed area)
tol = 0 or 1 cell of slack (a map cell counts if a GT-occupied cell is within tol cells, and vice versa).

Usage: eval_occupancy.py [GT_DIR]   (GT_DIR holds lowalt_gt_w{i}.npz; default = the capture folder)
"""
import json, math, os, struct, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
RT = os.path.join(HERE, '..', '..')
GT_DIR = sys.argv[1] if len(sys.argv) > 1 else '/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch'
BIN = os.path.join(HERE, 'host_geom_replay')
CELL = 0.5
DENSE = os.environ.get('DENSE')          # e.g. DENSE=d1 -> dense_d1.npz + dense_d1_gt_<k>.npz in this folder
H_OBST, H_FREE = 0.45, 0.25      # GT: a cell is occupied if it holds points above 0.45 m, free if all below 0.25 m

def q2R(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def depth_points(dep, pos, q, fov_deg):
    Rb = q2R(q); H, W = dep.shape
    fx = (W / 2.0) / math.tan(math.radians(float(fov_deg) / 2.0))
    us, vs = np.meshgrid(np.arange(W), np.arange(H))
    P = np.stack([dep, ((us - W / 2.0) / fx) * dep, ((vs - H / 2.0) / fx) * dep], axis=-1).reshape(-1, 3)
    N = pos[None, :] + P @ Rb.T
    d = dep.ravel(); m = (d > 0.3) & (d < 60.0)
    return N[m, 0], N[m, 1], -N[m, 2]

def build_gt(n_views):
    """Ground truth from the NADIR depth maps only (clean top-down view, +/-7.5 m around the drone at
    7.5 m).  The front camera's grazing points were dropped: they smear along the ground and made 40-78 %
    of the plaza look occupied.  Heights are relative to each view's own ground level = median height of
    the view (the plaza is at about -0.27 m, not 0; ground is the majority of every nadir view)."""
    cells = {}; drone = []
    import glob
    files = sorted(glob.glob(os.path.join(HERE, 'dense_%s_gt_[0-9]*.npz' % DENSE))) if DENSE else [os.path.join(GT_DIR, 'lowalt_gt_w%d.npz' % i) for i in range(n_views)]
    for fn in files:
        g = np.load(fn); drone.append(np.asarray(g['gt_pos'], float)[:2])
        n, e, h = depth_points(g['bot_dep'], np.asarray(g['bot_pos'], float), g['bot_q'], np.ravel(g['bot_fov'])[0])
        h = h - float(np.median(h))
        for a, b, hh in zip(np.floor(n / CELL).astype(int), np.floor(e / CELL).astype(int), h):
            c = cells.setdefault((int(a), int(b)), [0, 0, -9.0]); c[0] += 1; c[1] += hh >= H_OBST; c[2] = max(c[2], hh)
    occ, free = {}, set()
    for k, (n, nob, hmax) in cells.items():
        if n < 6: continue                       # barely seen: not part of the evaluation
        if nob >= 3: occ[k] = hmax
        elif hmax < H_FREE: free.add(k)
    return occ, free, np.array(drone)

def run_replay():
    subprocess.check_call(['g++', '-O2', '-std=c++17', '-I' + RT] + os.environ.get('GEOM_DEFS', '').split() + [ os.path.join(HERE, 'host_geom_replay.cc'), os.path.join(RT, 'sentai_geom.cc'), '-o', BIN, '-lm'])
    binp = os.path.join(HERE, 'replay_lowalt.bin')
    if DENSE:
        d = np.load(os.path.join(HERE, 'dense_%s.npz' % DENSE), allow_pickle=True); P = d['pose']; meta = list(range(len(P)))
        with open(binp, 'wb') as f:
            f.write(struct.pack('<i', len(P)))
            for i in meta:      # board pose tuple: valid,x,y,z,vx,vy,vz,roll,pitch,yaw,rel_alt,amsl,agl
                f.write(struct.pack('<6f', P[i, 12], P[i, 1], P[i, 2], P[i, 9], P[i, 8], P[i, 7]))
                f.write(d['c0'][i].astype(np.uint8).tobytes()); f.write(d['c1'][i].astype(np.uint8).tobytes())
    else:
      d = np.load(os.path.join(HERE, 'lowalt_crowd_7m_dataset.npz'), allow_pickle=True); meta = json.loads(str(d['meta']))
      with open(binp, 'wb') as f:
        f.write(struct.pack('<i', len(meta)))
        for i, m in enumerate(meta):
            t = m['telem']
            f.write(struct.pack('<6f', t['alt_rel'], t['x'], t['y'], math.radians(t['yaw_deg']), math.radians(t['pitch_deg']), math.radians(t['roll_deg'])))
            f.write(np.asarray(d['w%d_c0' % i], np.uint8).reshape(4800).tobytes()); f.write(np.asarray(d['w%d_c1' % i], np.uint8).reshape(4800).tobytes())
    out = subprocess.check_output([BIN, 'lowalt', binp], text=True)
    obst, flat, stats = {}, set(), ''
    for line in out.splitlines():
        if line.startswith('STATS'): stats = line
        if not line.startswith('BOX '): continue
        p = line.split(); x0, y0, z0, dx, dy, dz = map(float, p[2:8]); cls = int(p[8])
        for a in range(int(math.floor(x0 / CELL + 1e-6)), int(math.ceil((x0 + dx) / CELL - 1e-6))):
            for b in range(int(math.floor(y0 / CELL + 1e-6)), int(math.ceil((y0 + dy) / CELL - 1e-6))):
                if cls == 0: flat.add((a, b))
                else: obst[(a, b)] = max(obst.get((a, b), -9), z0 + dz)
    return obst, flat, stats, len(meta)

def dilate(s, t):
    if t == 0: return set(s)
    return {(a + i, b + j) for (a, b) in s for i in range(-t, t + 1) for j in range(-t, t + 1)}

def score(m_obst, occ, free, tol):
    occ_s = set(occ); md = dilate(m_obst, tol); od = dilate(occ_s, tol)
    obs = occ_s | free
    m_in = set(m_obst) & (dilate(obs, tol))
    rec = len(occ_s & md) / max(1, len(occ_s)); fpr = len(free & set(m_obst) - od) / max(1, len(free))
    prec = len(m_in & od) / max(1, len(m_in)) if m_in else float('nan')
    return rec, fpr, prec, len(m_in)

def main():
    m_obst, m_flat, stats, n = run_replay()
    occ, free, drone = build_gt(n)
    obs = list(set(occ) | free)
    print('replay:', stats); print('frames %d | map: %d obstacle cells, %d flat cells (0.5 m) | GT observed: %d occupied, %d free cells' % (n, len(m_obst), len(m_flat), len(occ), len(free)))
    rng = np.random.default_rng(1)
    def band(lo, hi):
        def inb(c):
            p = (np.array(c) + 0.5) * CELL; r = np.min(np.hypot(*(drone - p).T)); return lo <= r < hi
        return {c: h for c, h in occ.items() if inb(c)}, {c for c in free if inb(c)}
    for name, (lo, hi) in (('all', (0, 999)), ('0-3 m', (0, 3)), ('3-6 m', (3, 6)), ('6+ m', (6, 999))):
        o, f = band(lo, hi)
        if len(o) + len(f) == 0: continue
        print('\n== distance from the flight path: %s  (GT %d occupied / %d free)' % (name, len(o), len(f)))
        pool = list(set(o) | f); k = len(set(m_obst) & set(pool))
        for tol in (0, 1):
            r = score(m_obst, o, f, tol)
            rr = np.mean([score({pool[i]: 1 for i in rng.choice(len(pool), size=min(k, len(pool)), replace=False)} if k else {}, o, f, tol)[:3] for _ in range(30)], axis=0) if k else (0, 0, float('nan'))
            ra = score({c: 1 for c in pool}, o, f, tol)
            print('  tol %d cell | MAP   recall %5.1f %%  false-pos %5.1f %%  precision %5.1f %%  (%d map cells here)' % (tol, 100 * r[0], 100 * r[1], 100 * r[2], r[3]))
            print('             | random recall %5.1f %%  false-pos %5.1f %%  precision %5.1f %%   | empty: recall 0, false-pos 0 | all-occupied: recall 100, false-pos %.0f %%, precision %.1f %%' % (100 * rr[0], 100 * rr[1], 100 * rr[2], 100 * ra[1], 100 * ra[2]))
    # flat claims: how many "verified flat" cells are GT-occupied
    ff = m_flat & (set(occ) | free)
    print('\n"verified flat" cells inside the observed area: %d, of which GT-occupied: %d (%.1f %%); GT-occupied share of the area: %.1f %%' % (len(ff), len(ff & set(occ)), 100 * len(ff & set(occ)) / max(1, len(ff)), 100 * len(occ) / max(1, len(occ) + len(free))))
    tp = [(m_obst[c], occ[c]) for c in set(m_obst) & set(occ)]
    if tp: print('height on exactly matching cells (n=%d): median |map top - GT top| = %.2f m' % (len(tp), float(np.median([abs(a - b) for a, b in tp]))))

if __name__ == '__main__':
    main()
