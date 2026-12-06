#!/usr/bin/env python3
"""EXP-s289: short "shark" flight with the relief task running on the board: measures the real solve time per
keyframe on the M7, then reads the board's height map and scores it against simulator truth snapshots.
The recorder (SD) is off.  Usage: fly_relief.py <tag> [div=3]
Leaves the board reset to its mission script with USB closed."""
import glob, json, math, os, subprocess, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(os.path.dirname(HERE), "s287_local_map_forgetting")
TAG = sys.argv[1]; DIV = int(sys.argv[2]) if len(sys.argv) > 2 else 3
REC = os.environ.get("REC", "0") == "1"      # also record the frames to SD (EXP-s287 recorder) for a host run on the same flight
sys.argv = [sys.argv[0], TAG, "5.0", str(DIV), "shark"]; sys.path.insert(0, S287)
import capture_sd as CS
CH, CD, HR = CS.CH, CS.CD, CS.HR
GRID, CELL = 128, 0.5
HOME = (-0.41, -0.06)                          # landing point of capture s4 (clear ground)


def path(x0, y0, yaw0):
    t = CS._Turtle(x0, y0, yaw0, 5.0)
    left = (0.0 - yaw0 + math.pi) % (2 * math.pi) - math.pi          # turn onto north on a circle, never in place
    if abs(math.degrees(left)) >= 10.0: t.turn(2.0, round(math.degrees(left) / 10.0) * 10.0, 5.0, "to_north")
    t.turn(2.0, -540.0, 6.0, "climb")
    t.fwd(4.0, 7.5, "ramp"); t.fwd(4.0, 7.5, "flat", snap=True)
    t.turn(1.5, 180.0, 7.5, "uturn"); t.fwd(2.0, 7.5, "to_eight", snap=True)
    t.turn(2.5, 360.0, 7.5, "A", snaps=(18,)); t.turn(2.5, -360.0, 7.5, "B", snaps=(18,))
    t.fwd(0.5, 7.5, "leave"); t.turn(4.0, 90.0, 7.5, "home_turn"); t.fwd(3.0, 7.5, "home_leg", snap=True)
    t.turn(1.5, -360.0, 4.0, "descent")
    return t.P


def main():
    px4 = CD.MavPX4(); show = lambda s: print(s, flush=True)
    r = CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
    q = lambda cmd, wait=4.0: [x.strip() for x in r.run("print('RLF', %s)" % cmd, wait=wait).splitlines() if x.startswith("RLF")]
    stop_evt = threading.Event(); log = []; origin = None; tl_stop = threading.Event(); poll = None
    if REC:
        poll = subprocess.Popen([CD.VPY, "-c", CD.GT_POLL, os.path.join(S287, "dense_%s_gtpoll.jsonl" % TAG)], env=CD.env())
        threading.Thread(target=CH.telem_logger, args=(os.path.join(S287, "dense_%s_px4telem.jsonl" % TAG), tl_stop), daemon=True).start()
    try:
        HR.board_prep(r, show)
        rates = q("sentai.link.pose(1)"); show("  [58eb pose stream] " + str(rates))
        if not rates or not rates[0].startswith("RLF (1,"): raise RuntimeError("pose stream too slow or stale: not arming")
        st = CD.RS.get_state()["telem"]; x0, y0, yaw0 = st["x"], st["y"], math.radians(st["yaw_deg"])
        def flight():
            px4.fly_to(x0, y0, 5.0, yaw_deg=st["yaw_deg"], hold_s=0.4)
            pts = path(x0, y0, yaw0); CH.fly_path(px4, pts, stop_evt, log, yaw0=yaw0)
            ok = CS.goto_checked(px4, HOME[0], HOME[1], 4.0, pts[-1][3], show, tol=0.2)   # fixed clear spot: landings were creeping 0.35 m each towards a post
            if not ok: show("  [land] take-off point NOT reached; landing where the drone is")
            CS.land_checked(px4, show)
        pose = q("sentai.link.pose()[:4]"); show("  [58eb pose at start] " + str(pose))
        origin = [float(v) for v in pose[0][5:].strip("()").split(",")[1:3]]
        if REC: show("  recorder: " + str(HR.rec_start(r, DIV)))
        show("  start: " + str(q("sentai.flow.gray_snap(%d, 1, 7)" % DIV))); t0 = time.time()
        fl = threading.Thread(target=flight); fl.start(); ncpu = 0
        while fl.is_alive():
            fl.join(timeout=15.0); s = CD.RS.get_state()["telem"]; ncpu += 1
            if ncpu == 8: show("  cpu in flight: " + str(q("sentai.rtos.cpu_usage()", 6.0))[:900])
            show("  t=%3.0f s %s | x=%.1f y=%.1f alt=%.1f yaw=%.0f %s" % (time.time() - t0, q("sentai.flow.gray_snap(0, 1, 9)"), s["x"], s["y"], s["alt_rel"], s["yaw_deg"], s["mode"]))
        show("  cpu: " + str(q("sentai.rtos.cpu_usage()", 6.0))[:900])
        show("  stop: " + str(q("sentai.flow.gray_snap(0, 1, 8)")) + " final " + str(q("sentai.flow.gray_snap(0, 1, 9)")))
        out = r.run("exec(\"for c in range(16384):\\n h=sentai.flow.gray_snap(c,1,10)\\n if h is not None: print('C',c,h)\")", wait=120.0)
        g = np.full((GRID, GRID), np.nan, np.float32)
        for line in out.splitlines():
            a = line.split()
            if len(a) == 3 and a[0] == "C": g[int(a[1]) // GRID, int(a[1]) % GRID] = int(a[2]) / 100.0
        p = os.path.join(HERE, "grid_%s_board_q90.npz" % TAG)
        corner = [int(q("sentai.flow.gray_snap(%d, 1, 10)" % c)[0].split()[1]) / 100.0 for c in (16384, 16385)]   # as the board holds it
        np.savez_compressed(p, h=g, n0=corner[0], e0=corner[1], cell=CELL)
        show("  board map: %d cells, grid corner (%.2f, %.2f)" % (int(np.isfinite(g).sum()), corner[0], corner[1]))
        json.dump(log, open(os.path.join(HERE, "legs_%s.json" % TAG), "w"))
        if REC:
            show("  recorder: " + str(HR.rec_stats(r)) + " " + str(HR.rec_stop(r)))
            D = HR.parse(HR.download(r, os.path.join(S287, "sd_%s" % TAG), show)); HR.report(D, show)
            if getattr(HR.download, "complete", False): r.run(HR.CLEAN, wait=300.0)   # only when every file arrived
    finally:
        stop_evt.set(); tl_stop.set()
        if poll is not None: poll.terminate()
        try:
            if CD.RS.get_state()["telem"].get("armed"): CS.land_checked(px4, show)
        finally:
            try: r.reset_board()
            finally: r.close()
    print("DONE, board reset to its mission script, USB closed", flush=True)
    print(subprocess.run([CD.VPY, os.path.join(S287, "score_grid.py"), TAG, p], capture_output=True, text=True).stdout.strip()[-400:], flush=True)


if __name__ == "__main__":
    main()
