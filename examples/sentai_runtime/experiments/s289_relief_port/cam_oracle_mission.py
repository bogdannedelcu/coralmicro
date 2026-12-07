#!/usr/bin/env python3
"""EXP-s289: camera label against content at the INPUT OF THE MAP TASK, with the whole mission pipeline running
(PrepTask, flow, map task) and the EXP-s251 test patterns on the sensors (rolling bars, cam1 negative).
Every 2 s: frames judged, mixed, label wrong, changes between right and wrong; and the label guard's count.
LOAD=1 also polls the board like fly_relief.py does in flight (stats and read-outs every few seconds).
SHIFT=<lines>: after 20 s, hold cam1's frame length + lines for one frame (EXP-s251 genlock step, delays cam1 by
lines x 22.64 us, raises the phase).  FLIP_US=<us>: MUX flip delay after the frame interrupt (default 40).
Usage (system python3): [LOAD=1] [SHIFT=2] [FLIP_US=120] cam_oracle_mission.py [seconds=120]"""
import glob, os, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
sys.argv = [sys.argv[0], "g", "5.0", "3", "path"]
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import capture_hi as CH, hirec as HR
r = CH.CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
q = lambda cmd, wait=5.0: [x.strip() for x in r.run("print('RLF', %s)" % cmd, wait=wait).splitlines() if x.startswith("RLF")]
try:
    HR.board_prep(r, print)
    r.run("sentai.camera.reg_write(0, 0x503D, 0xC0); sentai.camera.reg_write(1, 0x503D, 0xC0); e=sentai.camera.reg_read(1, 0x5001); v=sentai.camera.reg_read(1, 0x5580) & ~0x40; "
          "sentai.camera.reg_write(1, 0x5001, e | 0x80); sentai.camera.reg_write(1, 0x5580, v | 0x40)", wait=5.0)
    if os.environ.get("FLIP_US"): print("flip delay:", q("sentai.camera.flip_delay_us(%d)" % int(os.environ["FLIP_US"])))
    print("flip delay now:", q("sentai.camera.flip_delay_us()"))
    print("start:", q("sentai.flow.gray_snap(3 + 16 * 3, 1, 7)"), "oracle:", q("sentai.flow.gray_snap(16390 + 39, 1, 10)"))
    SHIFT = int(os.environ.get("SHIFT", "0")); SC = int(os.environ.get("SHIFT_CAM", "1")); shifted = False
    t0 = time.time(); last = None; k = 0
    print("   t | judged mixed wrong changes | guard swaps | per 2 s: judged wrong | unit")
    while time.time() - t0 < secs:
        time.sleep(2.0); k += 1
        if SHIFT and not shifted and time.time() - t0 > 20.0:
            shifted = True
            print("shift:", q("(lambda v: (sentai.camera.reg_write(%d, 0x380E, (v + %d) >> 8), sentai.camera.reg_write(%d, 0x380F, (v + %d) & 255), sentai.rtos.sleep_ms(30), "
                              "sentai.camera.reg_write(%d, 0x380E, v >> 8), sentai.camera.reg_write(%d, 0x380F, v & 255), v))((sentai.camera.reg_read(%d, 0x380E) << 8) | sentai.camera.reg_read(%d, 0x380F))" % ((SC, SHIFT) * 2 + (SC,) * 4)))
        v = q("[sentai.flow.gray_snap(16390 + c, 1, 10) for c in (35, 36, 37, 38, 23)] + [sentai.camera.ratio_unit(), sentai.camera.stats()['phase_us']]")
        try: a = [int(x) for x in v[0][5:-1].split(",")[:6]]
        except Exception: print("     ?", v); continue
        d = [a[0] - last[0], a[2] - last[2]] if last else [0, 0]; last = a
        print("%4.0f | %6d %4d %6d %3d | %2d | %3d %3d | %d | phase %s" % (time.time() - t0, a[0], a[1], a[2], a[3], a[4], d[0], d[1], a[5], v[0][5:-1].split(",")[-1].strip()), flush=True)
        if os.environ.get("LOAD") == "1" and k % 3 == 0:
            q("sentai.flow.gray_snap(0, 1, 9)"); q("sentai.flow.gray_snap(1, 1, 9)"); q("sentai.camera.stats()"); q("[sentai.flow.gray_snap(16390 + c, 1, 10) for c in range(9, 28)]")
    print("stop:", q("sentai.flow.gray_snap(0, 1, 8)"))
finally:
    try: r.reset_board()
    finally: r.close()
print("DONE, board reset to its mission script, USB closed")
