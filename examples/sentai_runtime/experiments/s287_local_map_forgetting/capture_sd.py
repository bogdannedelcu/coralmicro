#!/usr/bin/env python3
"""EXP-s287: dense capture recorded on the SD card (sentai_hirec.cc, build >= 1952), downloaded after landing.

Board: 320x240 luma of both cameras at about 7 per second each, every record stamped on the board with the
tick, the PX4 pose held at that moment and the tick of that pose (so the pose age is known per frame).
Host: PX4 telemetry from the ground console at ~10 Hz, AirSim kinematics at ~30 Hz, truth snapshots at the
marked points (offline audit only).  USB debug mode, no TPU.
Flight (0.3 m/s): A plaza + zebra legs at alt; H1 helix r = 3 m, two turns, descending 3 m, fixed yaw;
H2 the same helix facing its centre (about 6 deg/s of yaw).
Output: sd_<tag>/*.bin (raw records), sd_<tag>_index.npz (headers), dense_<tag>_gt_<k>.npz,
dense_<tag>_gtpoll.jsonl, dense_<tag>_px4telem.jsonl
Usage: capture_sd.py <tag> [alt_m=8.0] [div=3]     (rig up, pre-flight checks of thesis/AGENTS.md passed)"""
import glob, json, math, os, subprocess, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
TAG = sys.argv[1]; ALT = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0; DIV = int(sys.argv[3]) if len(sys.argv) > 3 else 3
sys.path.insert(0, HERE)
sys.argv = [sys.argv[0], TAG, str(ALT)]
import capture_hi as CH                       # noqa: E402  (fly_path, telem_logger, CD = capture_dense helpers)
import hirec as HR                            # noqa: E402
CD = CH.CD
CEN, RAD, DROP, TURNS, NPT = (-5.0, -5.0), 3.0, 3.0, 2, 16


def path_points():
    P = []
    for k, (x, y) in enumerate([(-8.0, -6.0), (-13.0, -6.0), (-13.0, -3.5), (-8.0, -3.5), (-3.0, -3.5), (-2.0, -5.0)]):
        P.append((x, y, ALT, 0.0, True, "A%d" % k))
    for phase in ("H1", "H2"):
        n = TURNS * NPT
        for i in range(n + 1):
            a = 2 * math.pi * i / NPT
            x, y = CEN[0] + RAD * math.cos(a), CEN[1] + RAD * math.sin(a)
            yaw = 0.0 if phase == "H1" else math.atan2(CEN[1] - y, CEN[0] - x)
            P.append((x, y, ALT - DROP * i / n, yaw, i % 8 == 0, "%s_%d" % (phase, i)))
        P.append((CEN[0] + RAD, CEN[1], ALT, 0.0, False, phase + "_up"))
    return P


def main():
    px4 = CD.MavPX4()
    r = CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
    poll = subprocess.Popen([CD.VPY, "-c", CD.GT_POLL, os.path.join(HERE, "dense_%s_gtpoll.jsonl" % TAG)], env=CD.env())
    stop_evt = threading.Event(); landed = threading.Event(); tl_stop = threading.Event(); log = []
    threading.Thread(target=CH.telem_logger, args=(os.path.join(HERE, "dense_%s_px4telem.jsonl" % TAG), tl_stop), daemon=True).start()
    show = lambda s: print(s, flush=True)
    try:
        HR.board_prep(r, show)
        show("  [58eb pose] " + r.run("print(sentai.link.pose()[:13])", wait=2.0).strip().splitlines()[-2][:150])

        def flight():
            px4.fly_to(-2.0, -5.0, 10.0, yaw_deg=0.0, hold_s=0.4)
            log.append((time.time(), "takeoff_done"))
            px4.fly_to(-3.0, -6.0, ALT, yaw_deg=0.0, hold_s=0.8)
            CH.fly_path(px4, path_points(), stop_evt, log)
            px4.fly_to(0.0, -6.0, 8.0, yaw_deg=0.0, hold_s=0.5)
            log.append((time.time(), "pre_land"))
            px4.land(); landed.set()
        t_rec = time.time(); show("  " + str(HR.rec_start(r, DIV)))
        fl = threading.Thread(target=flight); fl.start()
        while fl.is_alive():
            fl.join(timeout=15.0)
            st = CD.RS.get_state()["telem"]
            show("  t=%3.0f s %s | x=%.1f y=%.1f alt=%.1f yaw=%.0f %s" % (time.time() - t_rec, HR.rec_stats(r), st["x"], st["y"], st["alt_rel"], st["yaw_deg"], st["mode"]))
    finally:
        stop_evt.set()
        try:
            if not landed.is_set():              # the flight thread did not finish: bring the drone down here
                px4.fly_to(0.0, -6.0, 8.0, yaw_deg=0.0, hold_s=0.5); px4.land()
        finally:
            tl_stop.set(); poll.terminate()
            json.dump(log, open(os.path.join(HERE, "sd_%s_legs.json" % TAG), "w"))
            try:
                show("  " + str(HR.rec_stop(r)))
                out = os.path.join(HERE, "sd_%s" % TAG)
                D = HR.parse(HR.download(r, out, show)); HR.report(D, show)
                np.savez_compressed(os.path.join(HERE, "sd_%s_index.npz" % TAG), **{k: v for k, v in D.items() if k != "img"})
                if len(D["cam"]) > 100: r.run(HR.CLEAN, wait=300.0)      # card cleaned only when the download worked
            finally:
                try: r.reset_board()
                finally: r.close()
    print("DONE sd_%s" % TAG, flush=True)


if __name__ == "__main__":
    main()
