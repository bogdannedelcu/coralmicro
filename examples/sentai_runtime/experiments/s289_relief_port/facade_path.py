#!/usr/bin/env python3
"""EXP-s289: path of the facade capture (forward camera looking at buildings from 8-15 m), checked against
the simulator's plaza scan (truth_plaza.npz) before it is flown.  Shark rule: legs and arcs only, nose along
the path.  The start heading is whatever the drone has on the pad, so the two opening turns (climb lap,
turn to north-east) are tried in both senses and the variant with the largest clearance is taken;
facade_points() raises when no variant is clear.  The scan is used for this pre-flight check only.
facade_points(x0, y0, yaw0) -> turtle points as capture_sd.shark_points.   Run directly: facade_path.py [yaw_deg]"""
import math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ALT = 11.0                                            # 3.6 m above the two 7.4 m posts near the pad
MIN_SIDE, MIN_OVER, MIN_TALL = 1.5, 2.5, 7.0          # m: anything within MIN_SIDE must be MIN_OVER below the path; cells >= 9 m stay MIN_TALL away
HOME_ALT = 10.0                                       # m, height of the hop back to the pad
POSTS = ((-2.75, 1.25), (7.25, -2.25))                # the two 7.4 m posts near the pad (north, east)
YAW_BIAS = math.radians(7.6)                          # PX4 yaw reads this much more than the simulator: the path is checked both ways

def _turtle():
    src = open(os.path.join(HERE, "..", "s287_local_map_forgetting", "capture_sd.py")).read()   # the path builder only: the module itself parses argv
    ns = {"math": math}; exec(src[src.index("class _Turtle:"):src.index("def shark_points")], ns); return ns["_Turtle"]

def _build(x0, y0, yaw0, lap, ne, down, start, back):
    t = _turtle()(x0, y0, yaw0, start)                    # height after the vertical take-off
    t.turn(2.5, 360.0 * lap, max(8.0, start), "climb")    # one lap, climbing to 8 m when it starts lower
    d = ((math.degrees(yaw0) - 50.0) * -ne) % 360.0       # turn that brings the nose to 50 deg (north-east)
    d = d if d >= 20.0 else d + 360.0
    t.turn(4.0, ne * round(d / 10.0) * 10.0, ALT, "to_ne")
    t.fwd(7.0, ALT, "approach_east", snap=True)           # oblique approach to the south face of the east block
    t.turn(4.0, 130.0, ALT, "peel_east", snaps=(6,))      # peel off to the right, heading about south
    t.fwd(3.0, ALT, "south_leg")
    t.turn(4.0, 90.0, ALT, "to_west")                     # heading about west
    t.fwd(14.0, ALT, "west_leg", snap=True)               # across the plaza
    t.turn(4.0, 80.0, ALT, "to_north", snaps=(4,))        # heading about north: the central north block ahead
    t.fwd(5.0, ALT, "approach_north", snap=True)
    t.turn(3.0, 180.0, ALT, "peel_north", snaps=(9,))     # U-turn to the right
    t.fwd(back, ALT, "back_leg", snap=True)
    # ends at ALT: the caller flies back over the pad at HOME_ALT and comes down vertically where it took off
    # (the post 2.4 m from the pad leaves no room for a descent spiral there)
    return t.P

def clearance(P, pivot=(0.0, 0.0), rot=0.0, skip=2, min_over=MIN_OVER, min_side=MIN_SIDE, thin=()):
    """(worst margin of the rules above in m, text).  Positive = clear."""
    T = np.load(os.path.join(HERE, "truth_plaza.npz")); h = np.nan_to_num(T["h"], nan=99.0); n0, e0, c = float(T["n0"]), float(T["e0"]), float(T["cell"])
    hl = h.copy()                                         # below 5 m a post is thin (post_side_view.py: 0.5 m wide up to 5.5 m, head 1.5 m wide above)
    for pn, pe in thin:
        ci, cj = int((pn - n0) / c), int((pe - e0) / c); top = hl[ci, cj]; hl[ci - 2:ci + 3, cj - 2:cj + 3] = np.minimum(hl[ci - 2:ci + 3, cj - 2:cj + 3], 2.0); hl[ci, cj] = top
    ti, tj = np.where(h >= 9.0); tn, te = n0 + (ti + 0.5) * c, e0 + (tj + 0.5) * c
    k = int(math.ceil(min_side / c)); worst = 99.0; txt = ""; cr, sr = math.cos(rot), math.sin(rot)
    for x, y, alt, hd, snap, name in P[skip:]:
        dx, dy = x - pivot[0], y - pivot[1]; x, y = pivot[0] + cr * dx - sr * dy, pivot[1] + sr * dx + cr * dy
        i, j = int((x - n0) / c), int((y - e0) / c)
        if i - k < 0 or j - k < 0 or i + k >= h.shape[0] or j + k >= h.shape[1]: return -99.0, "%s leaves the scanned area" % name
        over = alt - min_over - float((hl if alt <= 5.0 else h)[i - k:i + k + 1, j - k:j + k + 1].max())
        tall = float(np.hypot(tn - x, te - y).min()) - MIN_TALL
        m = min(over, tall)
        if m < worst: worst = m; txt = "%s at (%.1f, %.1f) alt %.1f: %.1f m over what stands within %.1f m, tall structure %.1f m away" % (name, x, y, alt, over + min_over, min_side, tall + MIN_TALL)
    return worst, txt

def facade_points(x0, y0, yaw0, show=print):
    best = None
    for start in (5.0, 10.0):                             # 10 m: above the post next to the pad, when the low spiral is not clear
      if best is not None and best[0] >= 0.0: break
      for lap in (-1.0, 1.0):
        for ne in (-1.0, 1.0):
            for down in (-1.0, 1.0):
              for back in (2.0, 5.0, 8.0):
                P = _build(x0, y0, yaw0, lap, ne, down, start, back)
                w, txt = min(clearance(P, (x0, y0), 0.0), clearance(P, (x0, y0), -YAW_BIAS))
                hop = [(P[-1][0] + (x0 - P[-1][0]) * q / 20.0, P[-1][1] + (y0 - P[-1][1]) * q / 20.0, HOME_ALT, 0.0, False, "hop_home") for q in range(21)]
                w2, txt2 = min(clearance(hop, (x0, y0), 0.0, 0), clearance(hop, (x0, y0), -YAW_BIAS, 0))   # the hop back to the pad
                if w2 < w: w, txt = w2, txt2
                if best is None or w > best[0]: best = (w, P, "start %.0f m, climb lap %+d, turn to north-east %+d, descent lap %+d (+ = right): worst margin %+.1f m (%s)" % (start, lap, ne, down, w, txt), start)
    show("  [path] " + best[2])
    if best[0] < 0.0: raise RuntimeError("no clear facade path from this pad position and heading")
    return best[1], best[3]

if __name__ == "__main__":
    P, _ = facade_points(-0.40, 0.02, math.radians(float(sys.argv[1]) if len(sys.argv) > 1 else 170.0))
    for x, y, alt, hd, snap, name in P:
        if snap or name.endswith("_1"): print("%-16s n %6.1f e %6.1f alt %4.1f hdg %4.0f%s" % (name, x, y, alt, math.degrees(hd) % 360, "  [snapshot]" if snap else ""))
    print("END n %.1f e %.1f | %d points, length about %.0f m" % (P[-1][0], P[-1][1], len(P), sum(math.hypot(P[k][0] - P[k - 1][0], P[k][1] - P[k - 1][1]) for k in range(1, len(P)))))
