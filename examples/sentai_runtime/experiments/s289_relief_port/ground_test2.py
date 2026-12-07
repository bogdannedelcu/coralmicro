#!/usr/bin/env python3
"""EXP-s289: ground test of the two-camera map task (no flight): start code (memory), frame counters and the
cost of resampling the forward view on the board.  Usage (system python3): ground_test2.py [seconds=20]"""
import glob, os, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
sys.argv = [sys.argv[0], "g", "5.0", "3", "path"]
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import capture_hi as CH, hirec as HR
r = CH.CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
q = lambda cmd, wait=5.0: [x.strip() for x in r.run("print('RLF', %s)" % cmd, wait=wait).splitlines() if x.startswith("RLF")]
try:
    HR.board_prep(r, print)
    print("heap before:", q("sentai.rtos.heap_free() if hasattr(sentai.rtos,'heap_free') else -1"))
    print("start (3 + 16*3):", q("sentai.flow.gray_snap(3 + 16 * 3, 1, 7)"))
    t0 = time.time()
    while time.time() - t0 < secs:
        time.sleep(5.0)
        print("t=%2.0f cam0 %s\n     cam1 %s" % (time.time() - t0, q("sentai.flow.gray_snap(0, 1, 9)"), q("sentai.flow.gray_snap(1, 1, 9)")))
        print("     picture change x100 / frames < 1.5, 2.5, 4 levels / frames:", q("[sentai.flow.gray_snap(16390 + k, 1, 10) for k in range(18, 28)]"))
    print("cpu:", str(q("sentai.rtos.cpu_usage()", 6.0))[:900])
    print("heap during:", q("sentai.rtos.heap_free() if hasattr(sentai.rtos,'heap_free') else -1"))
    print("stop:", q("sentai.flow.gray_snap(0, 1, 8)"))
finally:
    try: r.reset_board()
    finally: r.close()
print("DONE, board reset to its mission script, USB closed")
