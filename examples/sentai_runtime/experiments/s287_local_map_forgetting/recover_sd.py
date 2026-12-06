#!/usr/bin/env python3
"""EXP-s289: fetch a recording that is still on the card after a failed download (board reset first, card
not cleaned).  Usage (system python3): recover_sd.py <tag> [clean]"""
import glob, os, subprocess, sys, time
import numpy as np
tag = sys.argv[1]; clean = len(sys.argv) > 2 and sys.argv[2] == "clean"
sys.argv = [sys.argv[0], tag, "5.0", "3", "facade"]
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import capture_hi as CH, hirec as HR
CD = CH.CD
def port():
    for _ in range(40):
        g = glob.glob('/dev/serial/by-id/*SentAI*')
        if g: return g[0]
        time.sleep(1.0)
    raise RuntimeError("board did not come back")
r = CD.SR.SentaiREPL(port()); time.sleep(1.0)
try: r.reset_board()
finally: r.close()
time.sleep(8.0)
r = CD.SR.SentaiREPL(port()); time.sleep(1.0)
try:
    # NOT HR.board_prep(): it empties /log/hr (that is how the first f1 recording was lost)
    out = os.path.join(HERE, "sd_%s" % tag)
    D = HR.parse(HR.download(r, out, print)); HR.report(D, print)
    np.savez_compressed(os.path.join(HERE, "sd_%s_index.npz" % tag), **{k: v for k, v in D.items() if k != "img"})
    n = int(r.run("print('N', len(sentai.fs.ls('/log/hr')))", wait=30.0).split("N ")[-1].split()[0])
    print("files on the card %d, downloaded %d" % (n, len(glob.glob(os.path.join(out, "*.bin")))))
    if clean and getattr(HR.download, "complete", False) and len(glob.glob(os.path.join(out, "*.bin"))) >= n: r.run(HR.CLEAN, wait=300.0); print("card cleaned")
finally:
    try: r.reset_board()
    finally: r.close()
print("DONE, board reset to its mission script, USB closed")
