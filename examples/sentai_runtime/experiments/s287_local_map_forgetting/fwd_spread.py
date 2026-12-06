#!/usr/bin/env python3
"""EXP-s287: forward (45 deg) camera alone, spread on the ground from many positions of the flight.
A ground cell looks the same from every side; a cell holding an object, or crossed by its smear, does not.
Score per 0.25 m cell: spread of the (locally normalised) grey value over all forward frames that saw it.
The nadir camera is not used.  Output: grid_<tag>_fwdresidual_spread.npz (score, not a height).
Usage: fwd_spread.py <sd tag> [lag_s=0.25] [step=3]     env: FMAX (max forward distance used, m)"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
STEP = int(sys.argv[3]) if len(sys.argv) > 3 else 3; sys.argv = sys.argv[:3]
import fwd_ground as FG
FMAX = float(os.environ.get("FMAX", "14"))

def main():
    s1 = np.zeros(FG.G.shape); s2 = np.zeros(FG.G.shape); sa = np.zeros(FG.G.shape); n = np.zeros(FG.G.shape); used = 0
    for i in range(0, len(FG.P), STEP):
        if FG.ALT[i] < 3.0: continue
        F, ok = FG.on_ground(i, FMAX)
        if ok.sum() < 400: continue
        Fn = FG.norm(F); s1 += Fn * ok; s2 += Fn * Fn * ok; sa += np.abs(Fn) * ok; n += ok; used += 1
    v = n >= 20; mean = s1 / np.maximum(n, 1); sd = np.sqrt(np.maximum(s2 / np.maximum(n, 1) - mean ** 2, 0))
    print("%s: %d forward frames; %d cells with 20+ views (median %d views)" % (FG.TAG, used, v.sum(), np.median(n[v])))
    for name, g in (("spread", sd), ("energy", sa / np.maximum(n, 1)), ("absmean", np.abs(mean))):
        np.savez_compressed(os.path.join(HERE, "grid_%s_fwdresidual_%s%s.npz" % (FG.TAG, name, os.environ.get("OUT", ""))), h=np.where(v, g, np.nan), n0=FG.n0, e0=FG.e0, cell=FG.GC)

if __name__ == "__main__":
    main()
