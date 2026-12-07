#!/usr/bin/env python3
"""EXP-s289: camera label soak on the ground.  The map task runs; every 2 s print the label guard state
(exchanges seen in the pictures, exchanged now) next to the camera driver counters: frames whose queue label
equals / differs from the MUX owner at push, frames pushed, sensor frames.  Shows which label is right when
the guard says the labels are exchanged.  Usage (system python3): cam_label_soak.py [seconds=120]"""
import glob, os, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
sys.argv = [sys.argv[0], "g", "5.0", "3", "path"]
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import capture_hi as CH, hirec as HR
r = CH.CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
q = lambda cmd, wait=5.0: [x.strip() for x in r.run("print('RLF', %s)" % cmd, wait=wait).splitlines() if x.startswith("RLF")]
try:
    HR.board_prep(r, print)
    print("start:", q("sentai.flow.gray_snap(3 + 16 * 3, 1, 7)"))
    t0 = time.time(); last = None
    print("   t | swaps seen now | label same  diff | pushed sensor | per 2 s: same diff pushed sensor")
    while time.time() - t0 < secs:
        time.sleep(2.0)
        v = q("[sentai.flow.gray_snap(16390 + k, 1, 10) for k in (23, 27, 24, 28, 29, 30, 31)]")
        try: a = [int(x) for x in v[0][5:-1].split(",")]
        except Exception: print("     ?", v); continue
        d = [a[i] - last[i] for i in (3, 4, 5, 6)] if last else [0, 0, 0, 0]; last = a
        if a[0] and os.environ.get("STOP_ON_SWAP", "1") == "1": secs = min(secs, time.time() - t0 + 3.0)
        print("%4.0f | %3d %3d %d | %7d %7d | %7d %7d | %4d %4d %4d %4d" % (time.time() - t0, a[0], a[1], a[2], a[3], a[4], a[5], a[6], d[0], d[1], d[2], d[3]), flush=True)
    def trace():
        head = int(q("sentai.flow.gray_snap(16390 + 32, 1, 10)")[0][4:]); stop = int(q("sentai.flow.gray_snap(16390 + 33, 1, 10)")[0][4:])
        print("trace: head %d, frozen at %d" % (head, stop)); rows = []
        for b in range(0, 128, 16):
            v = q("[sentai.flow.gray_snap(16390 + 200 + k, 1, 10) & 0xFFFFFFFF for k in range(%d, %d)]" % (2 * b, 2 * b + 32), 8.0)
            a = [int(x) for x in v[0][5:-1].split(",")]; rows += [(a[2 * k], a[2 * k + 1]) for k in range(16)]
        end = (stop if stop >= 0 else head); order = [(end - 128 + k) % 128 for k in range(128)] if end >= 128 else list(range(end))
        prev = None
        for i in order:
            ts, w = rows[i]; dt = ((ts - prev) & 0xFFFFFFFF) if prev is not None else 0; prev = ts
            if w >> 31: print("TR %3d  +%6d us  FLIP to %d            pin latch %d pad %d  frames %3d" % (i, dt, (w >> 2) & 1, (w >> 3) & 1, (w >> 4) & 1, (w >> 16) & 255))
            else: print("TR %3d  +%6d us  CSI fb1 %d fb2 %d owner %d pin latch %d pad %d  frames %3d pushed %2d pending %2d armed %2d dirty %d" % (i, dt, w & 1, (w >> 1) & 1, (w >> 2) & 1, (w >> 3) & 1, (w >> 4) & 1, (w >> 16) & 255, (w >> 24) & 63, ((w >> 5) & 3) - 1, ((w >> 7) & 3) - 1, (w >> 9) & 3))
    if os.environ.get("TRACE", "1") == "1": trace()
    print("camera:", str(q("sentai.camera.stats()"))[:700])
    print("stop:", q("sentai.flow.gray_snap(0, 1, 8)"))
finally:
    try: r.reset_board()
    finally: r.close()
print("DONE, board reset to its mission script, USB closed")
