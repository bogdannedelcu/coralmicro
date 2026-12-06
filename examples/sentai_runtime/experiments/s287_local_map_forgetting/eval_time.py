#!/usr/bin/env python3
"""EXP-s287: time-resolved score of the 0.5 m land layer on the s280 dense captures.

For every AirSim truth snapshot k (taken at time t_k from the nadir depth camera) the map is taken as it was
after the last frame captured before t_k, and compared ONLY on the cells that snapshot saw (what is under the
drone at that moment).  Besides recall / false positives it counts "echo" cells: marked obstacle now, free
in this snapshot, but occupied in an earlier snapshot (a pedestrian that has left).
Usage: eval_time.py <tag> [<tag> ...] [--src <dir with sentai_geom.cc>] [--defs "-DX=1 ..."]
AirSim truth, offline only."""
import glob, os, struct, subprocess, sys, tempfile
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
S280 = os.path.join(HERE, "..", "s280_geom_occupancy_eval")
RT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, S280)
CELL, H_OBST, H_FREE = 0.5, 0.5, 0.25
AGES = {"echo": [], "other_fp": [], "true": []}

def view_truth(fn, E):
    g = np.load(fn)
    n, e, h = E.depth_points(g["bot_dep"], np.asarray(g["bot_pos"], float), g["bot_q"], np.ravel(g["bot_fov"])[0])
    h = h - float(np.median(h)); cells = {}
    for a, b, hh in zip(np.floor(n / CELL).astype(int), np.floor(e / CELL).astype(int), h):
        c = cells.setdefault((int(a), int(b)), [0, 0, -9.0]); c[0] += 1; c[1] += hh >= H_OBST; c[2] = max(c[2], hh)
    occ = {k for k, (m, nob, hm) in cells.items() if m >= 6 and nob >= 3}
    free = {k for k, (m, nob, hm) in cells.items() if m >= 6 and nob < 3 and hm < H_FREE}
    return float(g["t"]), occ, free

def build(src, defs):
    out = os.path.join(tempfile.gettempdir(), "s287_replay_%d" % (abs(hash((src, defs))) % 10**8))
    subprocess.check_call(["g++", "-O2", "-std=c++17", "-I" + src, "-I" + RT] + defs.split() +
                          [os.path.join(HERE, "replay_snap.cc"), os.path.join(src, "sentai_geom.cc"), "-lm", "-o", out])
    return out

def run(tag, binp, quiet=False):
    import eval_occupancy as E
    d = np.load(os.path.join(S280, "dense_%s.npz" % tag), allow_pickle=True); P = d["pose"]; th = d["t_host"]
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        f.write(struct.pack("<i", len(P)))
        for i in range(len(P)):
            f.write(struct.pack("<6f", P[i, 12], P[i, 1], P[i, 2], P[i, 9], P[i, 8], P[i, 7]))
            f.write(d["c0"][i].astype(np.uint8).tobytes()); f.write(d["c1"][i].astype(np.uint8).tobytes())
        fb = f.name
    frames = []; last_seen = {}                 # per frame: {cell: class};  cell -> last frame its sample count changed
    prev_n = {}; seen_at = []
    for l in subprocess.check_output([binp, fb, "830"], text=True).splitlines():
        p = l.split()
        if p[0] == "FRAME": frames.append({}); seen_at.append({})
        elif p[0] == "CELL":
            k = (int(p[1]), int(p[2])); frames[-1][k] = int(p[3]); rn = int(p[4])
            if prev_n.get(k) != rn: last_seen[k] = len(frames) - 1
            prev_n[k] = rn; seen_at[-1][k] = last_seen.get(k, len(frames) - 1)
    os.unlink(fb)
    views = sorted((view_truth(fn, E) for fn in glob.glob(os.path.join(S280, "dense_%s_gt_[0-9]*.npz" % tag))), key=lambda v: v[0])
    tot = dict(occ=0, free=0, tp=0, fp=0, echo=0, was_occ=0, flat_wrong=0, flat=0, cells=0, stale_haz=0, haz=0)
    ever_occ = set()
    for t, occ, free in views:
        i = int(np.searchsorted(th, t, side="right")) - 1
        if i < 0: ever_occ |= occ; continue
        m = frames[min(i, len(frames) - 1)]; sa = seen_at[min(i, len(frames) - 1)]
        haz = {k for k, c in m.items() if c == 1}; flat = {k for k, c in m.items() if c == 2}
        tp = len(haz & occ); fp = len(haz & free); echo = len(haz & free & ever_occ)
        stale = sum(1 for k in haz if (th[min(i, len(th) - 1)] - th[sa[k]]) > 10.0)
        age = lambda k: th[min(i, len(th) - 1)] - th[sa[k]]
        for k in haz & free:
            AGES["echo" if k in ever_occ else "other_fp"].append(age(k))
        for k in haz & occ: AGES["true"].append(age(k))
        if not quiet:
            print("  t=%5.1f s frame %3d: view occ %3d free %3d | map haz in view: true %3d false %3d (echo %2d of %2d cells that were occupied before) | "
                  "flat-but-occupied %2d of %3d | whole map: haz %3d, not observed for >10 s: %3d" %
                  (t - th[0], i, len(occ), len(free), tp, fp, echo, len(free & ever_occ), len(flat & occ), len(flat & (occ | free)), len(haz), stale))
        for k, v in dict(occ=len(occ), free=len(free), tp=tp, fp=fp, echo=echo, was_occ=len(free & ever_occ), flat_wrong=len(flat & occ),
                         flat=len(flat & (occ | free)), cells=len(m), stale_haz=stale, haz=len(haz)).items(): tot[k] += v
        ever_occ |= occ
    r = dict(tag=tag, views=len(views), recall=tot["tp"] / max(1, tot["occ"]), false_pos=tot["fp"] / max(1, tot["free"]),
             precision=tot["tp"] / max(1, tot["tp"] + tot["fp"]), echo=tot["echo"], was_occ=tot["was_occ"],
             flat_wrong=tot["flat_wrong"] / max(1, tot["flat"]), final_cells=len(frames[-1]), stale_share=tot["stale_haz"] / max(1, tot["haz"]))
    print("%s: recall %.1f %%  false-pos %.1f %%  precision %.1f %% | echo %d of %d formerly occupied, now free cells (%.0f %%) | "
          "flat-but-occupied %.1f %% | cells in table at the end %d | obstacle cells not observed for >10 s: %.0f %%" %
          (tag, 100 * r["recall"], 100 * r["false_pos"], 100 * r["precision"], r["echo"], r["was_occ"], 100 * r["echo"] / max(1, r["was_occ"]),
           100 * r["flat_wrong"], r["final_cells"], 100 * r["stale_share"]))
    return r

if __name__ == "__main__":
    a = sys.argv[1:]; src = RT; defs = ""
    if "--src" in a: i = a.index("--src"); src = a[i + 1]; del a[i:i + 2]
    if "--defs" in a: i = a.index("--defs"); defs = a[i + 1]; del a[i:i + 2]
    quiet = "-q" in a; a = [x for x in a if x != "-q"]
    b = build(src, defs)
    for t in (a or ["d3", "d5"]): run(t, b, quiet)
    for k, v in AGES.items():
        v = np.array(v); print("age since last observation, %-8s: n %4d | <=2 s %4.0f %% | 2-10 s %4.0f %% | >10 s %4.0f %%" %
                               (k, len(v), 100 * (v <= 2).mean(), 100 * ((v > 2) & (v <= 10)).mean(), 100 * (v > 10).mean()))
