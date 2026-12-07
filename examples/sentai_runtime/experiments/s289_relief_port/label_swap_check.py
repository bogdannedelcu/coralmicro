#!/usr/bin/env python3
"""EXP-s289: test of the camera label detector on recorded flights (AgentNeon's D2 idea, own implementation).
Each frame is cut down to 20 x 15 samples (2 x 2 mean).  A frame labelled c is compared with the last frame
labelled c and with the last frame labelled 1 - c; when the labels have just been exchanged the frame looks
like the other camera's last frame.  Prints every frame pair where both cameras say so (ratio above THR).
Usage (colosseum venv python): label_swap_check.py <tag> [thr=2.0]"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import sd_load
tag = sys.argv[1]; THR = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
D = sd_load._raw(tag)
o = np.argsort(D["tick"], kind="stable")
cam = D["cam"][o]; tick = D["tick"][o].astype(np.int64); img = D["img"] if "img" in D else None
if img is None: raise SystemExit("no images in the raw set: keys %s" % list(D.keys()))
def thumb(a):
    a = a.astype(np.float32)
    return 0.25 * (a[6::16, 6::16] + a[7::16, 6::16] + a[6::16, 7::16] + a[7::16, 7::16])
prev = [None, None]; cand = [None, None]; susp = [False, False]; rsus = [0.0, 0.0]; swapped = 0; events = []; rmax_clean = 0.0; n = 0; lone = 0
for k in o:
    c = int(D["cam"][k]) ^ swapped
    t = thumb(D["img"][k])
    if prev[0] is None or prev[1] is None:
        prev[c] = t; continue
    own = float(np.abs(t - prev[c]).mean()); other = float(np.abs(t - prev[1 - c]).mean())
    r = own / max(other, 1e-3); n += 1
    if r > THR:
        if susp[1 - c]:                      # both cameras in turn look like each other's last frame: labels exchanged
            swapped ^= 1; events.append((int(D["tick"][k]), min(r, rsus[1 - c])))
            prev[1 - c] = t; prev[c] = cand[1 - c]; susp = [False, False]
        else:
            susp[c] = True; cand[c] = t; rsus[c] = r
    else:
        rmax_clean = max(rmax_clean, r)
        if susp[1 - c]: prev[1 - c] = cand[1 - c]; susp[1 - c] = False; lone += 1   # the other one was alone: not a change
        if susp[c]: susp[c] = False; lone += 1
        prev[c] = t
t0 = int(tick[0])
print("%s: %d frames, %d label changes at %s | largest ratio otherwise %.2f, single suspicious frames %d" % (tag, n, len(events), ["%.1f s (%.1f)" % ((e - t0) / 1000.0, r) for e, r in events], rmax_clean, lone))
