#!/usr/bin/env python3
"""EXP-s289: 20 s check on the ground that the relief task starts and receives frames (no keyframe is solved
below 3.5 m).  Leaves the board on its mission script (reset) with USB closed."""
import glob, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(os.path.dirname(HERE), "s287_local_map_forgetting")
sys.argv = [sys.argv[0], "g0", "5.0"]; sys.path.insert(0, S287)
import capture_hi as CH, hirec as HR
CD = CH.CD
r = CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
try:
    HR.board_prep(r, print)
    def q(cmd, wait=4.0):
        return [x.strip() for x in r.run("print('RLF', %s)" % cmd, wait=wait).splitlines() if x.startswith("RLF")]
    print(q("sentai.flow.gray_snap(3, 1, 7)"), flush=True)
    for i in range(4):
        time.sleep(5.0); print(q("sentai.flow.gray_snap(0, 1, 9)"), flush=True)
    print(q("sentai.flow.gray_snap(0, 1, 8)"), q("sentai.rtos.heap_free() if hasattr(sentai.rtos, 'heap_free') else 0"), flush=True)
finally:
    try: r.reset_board()
    finally: r.close()
print("board reset to its mission script, USB closed")
