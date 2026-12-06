#!/usr/bin/env python3
"""EXP-s287: is the landing point chosen by sentai_geom_pick_pad really free?  (primary metric for "safe
landing": false-safe rate.)  For every AirSim truth snapshot the pad the firmware would pick at that moment
(pose of the last frame before the snapshot, max_r 6 m) is checked against that snapshot's truth cells
within <radius> of the pad: 'unsafe' = at least one cell with something >= 0.5 m high, 'safe' = none and
at least 80 % of the disc seen by the truth camera, else 'unknown'.  Baseline: every truth-covered cell centre
within 6 m of the drone as a pad (what a blind choice would get).
Usage: eval_pad.py <tag> [...] [--src dir] [--defs "..."] [--safe <min verified clearance m>]  (--safe: pick_pad_safe)      AirSim truth, offline only."""
import glob, os, struct, subprocess, sys, tempfile
import numpy as np
import eval_time as T
SAFE = False; MINCLR = 0.0

def disc(occ, free, x, y, r):
    n_occ = n_seen = n_all = 0
    c0n, c0e = int(np.floor(x / 0.5)), int(np.floor(y / 0.5)); h = int(r / 0.5) + 2
    for a in range(c0n - h, c0n + h + 1):
        for b in range(c0e - h, c0e + h + 1):
            if np.hypot((a + 0.5) * 0.5 - x, (b + 0.5) * 0.5 - y) > r + 0.25: continue
            n_all += 1; n_occ += (a, b) in occ; n_seen += ((a, b) in occ or (a, b) in free)
    return "unsafe" if n_occ else ("safe" if n_seen >= 0.8 * n_all else "unknown")

def run(tag, binp):
    import eval_occupancy as E
    d = np.load(os.path.join(T.S280, "dense_%s.npz" % tag), allow_pickle=True); P = d["pose"]; th = d["t_host"]
    f = tempfile.NamedTemporaryFile(suffix=".bin", delete=False); f.write(struct.pack("<i", len(P)))
    for i in range(len(P)):
        f.write(struct.pack("<6f", P[i, 12], P[i, 1], P[i, 2], P[i, 9], P[i, 8], P[i, 7]))
        f.write(d["c0"][i].astype(np.uint8).tobytes()); f.write(d["c1"][i].astype(np.uint8).tobytes())
    f.close()
    L = subprocess.check_output([binp, f.name, "830"], text=True).splitlines()
    if SAFE:   # (x, y, clr) or None when declined / verified clearance below MINCLR
        pads = [(lambda v: (float(v[2]), float(v[3]), float(v[4])) if v[1] == "1" and float(v[4]) >= MINCLR else None)(l.split()) for l in L if l.startswith("PAD2")]
    else:
        pads = [tuple(map(float, l.split()[1:4])) for l in L if l.startswith("PAD ")]
    os.unlink(f.name); res = {}
    views = sorted((T.view_truth(fn, E) for fn in glob.glob(os.path.join(T.S280, "dense_%s_gt_[0-9]*.npz" % tag))), key=lambda v: v[0])
    for r in (0.75, 1.5):
        cnt = dict(safe=0, unsafe=0, unknown=0); base = dict(safe=0, unsafe=0, unknown=0)
        for t, occ, free in views:
            i = int(np.searchsorted(th, t, side="right")) - 1
            if i < 0: continue
            pd = pads[min(i, len(pads) - 1)]
            if pd is None: cnt["declined"] = cnt.get("declined", 0) + 1
            else: cnt[disc(occ, free, pd[0], pd[1], r)] += 1
            for (a, b) in (free | occ):
                x, y = (a + 0.5) * 0.5, (b + 0.5) * 0.5
                if np.hypot(x - P[i, 1], y - P[i, 2]) <= 6.0: base[disc(occ, free, x, y, r)] += 1
        nb = max(1, sum(base.values())); res[r] = (cnt, base["unsafe"] / nb, base["safe"] / nb)
        print("%s r=%.2f m: chosen pad safe %d  UNSAFE %d  unknown %d  declined %d  (of %d snapshots) | blind choice: unsafe %.0f %%, safe %.0f %%" %
              (tag, r, cnt["safe"], cnt["unsafe"], cnt["unknown"], cnt.get("declined", 0), sum(cnt.values()), 100 * res[r][1], 100 * res[r][2]))
    return res

if __name__ == "__main__":
    a = sys.argv[1:]; src = T.RT; defs = ""
    if "--src" in a: i = a.index("--src"); src = a[i + 1]; del a[i:i + 2]
    if "--defs" in a: i = a.index("--defs"); defs = a[i + 1]; del a[i:i + 2]
    if "--safe" in a: i = a.index("--safe"); SAFE = True; MINCLR = float(a[i + 1]); del a[i:i + 2]; defs += " -DREPLAY_PAD_SAFE"
    b = T.build(src, defs)
    for t in (a or ["d3", "d5", "d2"]): run(t, b)
