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
Mode "cal" (EXP-s288): hover at alt, then abrupt set-point steps (+-1.5 m north, +-1.5 m east, +-40 deg
yaw, 4 s each, 4 times) for the image-to-pose delay calibration (sync_lag.py).
Env: CEN="n,e" helix centre, DIR=-1 reverse turning sense.
Usage: capture_sd.py <tag> [alt_m=8.0] [div=3] [path|cal]     (rig up, pre-flight checks of thesis/AGENTS.md passed)"""
import glob, json, math, os, subprocess, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
MODE = sys.argv[4] if len(sys.argv) > 4 else "path"
TAG = sys.argv[1]; ALT = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0; DIV = int(sys.argv[3]) if len(sys.argv) > 3 else 3
sys.path.insert(0, HERE)
sys.argv = [sys.argv[0], TAG, str(ALT)]
import capture_hi as CH                       # noqa: E402  (fly_path, telem_logger, CD = capture_dense helpers)
import hirec as HR                            # noqa: E402
CD = CH.CD
CEN, RAD, DROP, TURNS, NPT = (-5.0, -5.0), 3.0, 3.0, 2, 16
if os.environ.get("CEN"): CEN = tuple(float(v) for v in os.environ["CEN"].split(","))      # helix centre (local N, E)
DIR = -1.0 if os.environ.get("DIR", "1").startswith("-") else 1.0                                  # -1: helix turns the other way


def path_points():
    P = []
    for k, (x, y) in enumerate([(-8.0, -6.0), (-13.0, -6.0), (-13.0, -3.5), (-8.0, -3.5), (-3.0, -3.5), (-2.0, -5.0)]):
        P.append((x, y, ALT, 0.0, True, "A%d" % k))
    for phase in ("H1", "H2"):
        n = TURNS * NPT
        for i in range(n + 1):
            a = DIR * 2 * math.pi * i / NPT
            x, y = CEN[0] + RAD * math.cos(a), CEN[1] + RAD * math.sin(a)
            yaw = 0.0 if phase == "H1" else math.atan2(CEN[1] - y, CEN[0] - x)
            P.append((x, y, ALT - DROP * i / n, yaw, i % 8 == 0, "%s_%d" % (phase, i)))
        P.append((CEN[0] + RAD, CEN[1], ALT, 0.0, False, phase + "_up"))
    return P


def cal_steps(px4, stop_evt, log):
    """Abrupt set-point steps around the current position; PX4 does the accelerating."""
    RS = CD.RS
    st = RS.get_state()["telem"]; zg = st["z"] + st["alt_rel"]
    x0, y0, z0 = st["x"], st["y"], zg - ALT
    for _ in range(12): px4.sp_ned(x0, y0, z0, 0.0); time.sleep(0.05)
    ok = False
    for _ in range(6):
        px4.cmd_long(176, 1, 6, 0)
        for _ in range(15): px4.sp_ned(x0, y0, z0, 0.0); time.sleep(0.08)
        if RS.get_state()["telem"].get("mode") == "OFFBOARD": ok = True; break
    print("  [cal] OFFBOARD", "engaged" if ok else "NOT engaged -> steps skipped", flush=True)
    if not ok: return
    seq = []
    for _ in range(4): seq += [(1.5, 0, 0), (-1.5, 0, 0)]
    for _ in range(4): seq += [(0, 1.5, 0), (0, -1.5, 0)]
    for _ in range(4): seq += [(0, 0, math.radians(40)), (0, 0, math.radians(-40))]
    seq.append((0, 0, 0))
    for (dx, dy, yaw) in seq:
        log.append((time.time(), "step", dx, dy, yaw))
        for _ in range(50):
            if stop_evt.is_set(): return
            px4.sp_ned(x0 + dx, y0 + dy, z0, yaw); time.sleep(0.08)
    px4.cmd_long(176, 1, 4, 3)                   # AUTO.LOITER


def main():
    px4 = CD.MavPX4()
    r = CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
    poll = subprocess.Popen([CD.VPY, "-c", CD.GT_POLL, os.path.join(HERE, "dense_%s_gtpoll.jsonl" % TAG)], env=CD.env())
    stop_evt = threading.Event(); landed = threading.Event(); tl_stop = threading.Event(); log = []
    threading.Thread(target=CH.telem_logger, args=(os.path.join(HERE, "dense_%s_px4telem.jsonl" % TAG), tl_stop), daemon=True).start()
    show = lambda s: print(s, flush=True)
    try:
        HR.board_prep(r, show)
        rates = [x.strip() for x in r.run("print('RATES', sentai.link.pose(1), sentai.link.pose(2))", wait=3.0).splitlines() if x.startswith("RATES")]
        show("  [58eb pose stream] " + str(rates))
        if not rates or not rates[0].startswith("RATES (1,"):    # same rule as the board's own arming gate (EXP-s288)
            raise RuntimeError("pose stream too slow or stale: not arming")
        show("  [58eb pose] " + r.run("print(sentai.link.pose()[:13])", wait=2.0).strip().splitlines()[-2][:150])

        def flight():
            px4.fly_to(-2.0, -5.0, 10.0, yaw_deg=0.0, hold_s=0.4)
            log.append((time.time(), "takeoff_done"))
            px4.fly_to(-3.0, -6.0, ALT, yaw_deg=0.0, hold_s=0.8)
            if MODE == "cal": cal_steps(px4, stop_evt, log)
            else: CH.fly_path(px4, path_points(), stop_evt, log)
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
            if not landed.is_set() and CD.RS.get_state()["telem"].get("armed"):              # the flight thread did not finish: bring the drone down here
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
