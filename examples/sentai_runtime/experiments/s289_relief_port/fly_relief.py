#!/usr/bin/env python3
"""EXP-s289: short "shark" flight with the relief task running on the board: measures the real solve time per
keyframe on the M7, then reads the board's height map and scores it against simulator truth snapshots.
The recorder (SD) is off.  Usage: fly_relief.py <tag> [div=3]
Leaves the board reset to its mission script with USB closed."""
import glob, json, math, os, subprocess, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); S287 = os.path.join(os.path.dirname(HERE), "s287_local_map_forgetting")
TAG = sys.argv[1]; DIV = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[1] != "check" else 3
# A tag is used once: a second flight under the same tag overwrites the truth snapshots, the board map and the
# log of the first (it happened on 2026-12-07 with r1 .. r7, see README).
if TAG != "check" and (os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "fly_%s.log" % TAG)) and os.environ.get("TAG_REUSE", "0") != "1"
                       and os.path.getsize(os.path.join(os.path.dirname(os.path.abspath(__file__)), "fly_%s.log" % TAG)) > 200):
    sys.exit("tag %s was already flown (fly_%s.log exists): choose a new tag" % (TAG, TAG))
CHECK_YAW = float(sys.argv[2]) if TAG == "check" and len(sys.argv) > 2 else 170.0   # fly_relief.py check <heading deg>: path check only
LOOP_ALT = float(os.environ.get("LOOP_ALT", "7.0"))
PATH = os.environ.get("PATH_KIND", "eight")     # eight: short figure-eight at 5-7.5 m; shark: spirals and double laps, 5-9 m; wide: the facade path at 11 m
FWD = int(os.environ.get("FWD", "0"))        # every FWD-th forward-camera frame also goes into the map (0 = off)
REC = os.environ.get("REC", "0") == "1"      # also record the frames to SD (EXP-s287 recorder) for a host run on the same flight
sys.argv = [sys.argv[0], TAG, "5.0", str(DIV), "shark"]; sys.path.insert(0, S287)
import capture_sd as CS
CH, CD, HR = CS.CH, CS.CD, CS.HR
if os.environ.get("SPEED"): CH.SPEED = float(os.environ["SPEED"])      # m/s along the path (default 0.3); the solver picks its frames by distance flown
GRID, CELL = 128, 0.5
HOME = (-0.41, -0.06)                          # landing point of capture s4 (clear ground)


def path(x0, y0, yaw0, long_way=False, home_leg=3.0, high=False):
    """high: start at 10 m (above the post beside the pad), spiral down to 6 m, no descent lap at the end."""
    a0 = 10.0 if high else 5.0
    t = CS._Turtle(x0, y0, yaw0, a0)
    if PATH == "shark":                                              # the s4 capture path, shifted 2 m north of the lamp post
        t.fwd(2.0, a0, "clear_post"); t.turn(2.0, -540.0, 6.0, "climb"); t.fwd(2.0, 6.0, "flat6"); t.fwd(4.0, 9.0, "ramp"); t.fwd(2.0, 9.0, "flat9", snap=True)
        t.turn(1.5, 180.0, 7.5, "uturn"); t.fwd(2.0, 7.5, "to_eight", snap=True)
        t.turn(2.5, 720.0, 7.5, "A", snaps=(18, 36, 54)); t.turn(2.5, -720.0, 7.5, "B", snaps=(18, 36, 54))
        t.fwd(0.5, 7.5, "leave"); t.turn(4.0, 90.0, 7.5, "home_turn", snaps=(9,)); t.fwd(home_leg, 7.5, "home_leg")
        if not high: t.turn(1.5, -360.0, 4.0, "descent")
        return t.P
    if PATH == "rings":                                              # three circles of growing radius through one point, east of the pad
        t.fwd(2.0, a0, "clear_post"); t.turn(2.0, 90.0, a0, "to_east"); t.fwd(3.0, LOOP_ALT, "ramp")
        t.turn(2.0, -360.0, LOOP_ALT, "ring_a", snaps=(18,)); t.turn(2.75, -360.0, LOOP_ALT, "ring_b", snaps=(18,)); t.turn(3.5, -360.0, LOOP_ALT, "ring_c", snaps=(9, 27))
        t.turn(2.0, -360.0, LOOP_ALT, "ring_d", snaps=(18,))
        t.turn(1.5, 180.0, LOOP_ALT, "home_turn"); t.fwd(home_leg, 5.5, "home_leg", snap=True)
        return t.P
    if PATH == "loop":                                               # survey: two rounded rectangles east of the pad, 7 m
        t.fwd(2.0, a0, "clear_post"); t.turn(2.0, 90.0, a0, "to_east"); t.fwd(3.0, LOOP_ALT, "ramp")
        t.fwd(5.0, LOOP_ALT, "a1", snap=True); t.turn(2.0, 180.0, LOOP_ALT, "a2"); t.fwd(5.0, LOOP_ALT, "a3", snap=True); t.turn(2.0, 180.0, LOOP_ALT, "a4")
        t.fwd(9.0, LOOP_ALT, "b1"); t.turn(2.0, 180.0, LOOP_ALT, "b2", snaps=(9,)); t.fwd(9.0, LOOP_ALT, "b3", snap=True); t.turn(2.0, 180.0, LOOP_ALT, "b4")
        t.turn(1.5, 180.0, LOOP_ALT, "home_turn"); t.fwd(home_leg, 5.5, "home_leg", snap=True)
        return t.P
    left = (0.0 - yaw0 + math.pi) % (2 * math.pi) - math.pi          # turn onto north on a circle, never in place
    if long_way: left -= math.copysign(2 * math.pi, left)            # the other way round
    if abs(math.degrees(left)) >= 10.0: t.turn(2.0, round(math.degrees(left) / 10.0) * 10.0, a0, "to_north")
    t.fwd(2.0, a0, "clear_post")                                    # the climb lap then stays north of the lamp head (5.5-8 m, 2.5 m south of the pad)
    t.turn(2.0, -540.0, 6.0, "climb")
    t.fwd(4.0, 7.5, "ramp"); t.fwd(4.0, 7.5, "flat", snap=True)
    t.turn(1.5, 180.0, 7.5, "uturn"); t.fwd(2.0, 7.5, "to_eight", snap=True)
    t.turn(2.5, 360.0, 7.5, "A", snaps=(18,)); t.turn(2.5, -360.0, 7.5, "B", snaps=(18,))
    t.fwd(0.5, 7.5, "leave"); t.turn(4.0, 90.0, 7.5, "home_turn"); t.fwd(home_leg, 7.5, "home_leg", snap=True)
    if not high: t.turn(1.5, -360.0, 4.0, "descent")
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
        ZG = st["z"] + st["alt_rel"]                       # ground level in PX4's local frame, read at rest (see capture_hi.fly_path)
        show("  [ground] local z of the ground %.2f m (z %.2f, alt_rel %.2f)" % (ZG, st["z"], st["alt_rel"]))
        # The path is checked for a start heading near north.  From any other heading (the lamp post is 2.5 m
        # south of the pad) the drone first climbs to 10 m, turns to north over the pad and comes down to 5 m:
        # a lead-in outside the mapped path, the one place where it turns on the spot.
        lead_in = abs((yaw0 + math.pi) % (2 * math.pi) - math.pi) > math.radians(10.0)
        if lead_in: yaw0 = 0.0
        pts, high = checked_path(x0, y0, yaw0, show)           # before arming; high: start and return at 10 m
        def flight():
            for attempt in range(3):                           # the take-off command can be lost on the radio
                px4.fly_to(x0, y0, 10.0 if (high or lead_in) else 5.0, yaw_deg=st["yaw_deg"], hold_s=0.4)
                if CD.RS.get_state()["telem"]["alt_rel"] > 3.0: break
                show("  [takeoff] attempt %d: still on the ground" % (attempt + 1)); time.sleep(12.0)
            else:
                show("  [takeoff] did not happen: path not flown"); return
            if lead_in:
                ok = CS.goto_checked(px4, x0, y0, 10.0, 0.0, show, tol=0.3, zg=ZG); t1 = time.time(); z10 = ZG - 10.0
                while ok and time.time() - t1 < 40.0:              # hold over the pad until the nose is on north
                    s1 = CD.RS.get_state()["telem"]
                    px4.sp_ned(x0, y0, z10, 0.0); time.sleep(0.08)
                    if abs((s1["yaw_deg"] + 180.0) % 360.0 - 180.0) < 6.0: break
                else: ok = False
                show("  [lead-in] heading %.0f deg at 10 m" % CD.RS.get_state()["telem"]["yaw_deg"])
                if not (ok and (high or CS.goto_checked(px4, x0, y0, 5.0, 0.0, show, tol=0.3, zg=ZG))):
                    show("  [lead-in] not completed: path not flown"); return
            CH.fly_path(px4, pts, stop_evt, log, yaw0=yaw0, zg=ZG)
            ok = (not high or CS.goto_checked(px4, HOME[0], HOME[1], 10.0, pts[-1][3], show, tol=0.4, zg=ZG)) and CS.goto_checked(px4, HOME[0], HOME[1], 4.0, pts[-1][3], show, tol=0.2, zg=ZG)   # fixed clear spot: landings were creeping 0.35 m each towards a post
            if not ok: show("  [land] take-off point NOT reached; landing where the drone is")
            CS.land_checked(px4, show)
        pose = q("sentai.link.pose()[:4]"); show("  [58eb pose at start] " + str(pose))
        origin = [float(v) for v in pose[0][5:].strip("()").split(",")[1:3]]
        if REC: show("  recorder: " + str(HR.rec_start(r, DIV)))
        show("  start: " + str(q("sentai.flow.gray_snap(%d, 1, 7)" % (DIV + 16 * FWD)))); t0 = time.time()
        fl = threading.Thread(target=flight); fl.start(); ncpu = 0
        while fl.is_alive():
            fl.join(timeout=15.0); s = CD.RS.get_state()["telem"]; ncpu += 1
            if ncpu == 8: show("  cpu in flight: " + str(q("sentai.rtos.cpu_usage()", 6.0))[:900])
            if ncpu in (8, 16): show("  dense evidence, last keyframe (us): " + str(q("sentai.flow.gray_snap(16395, 1, 10)", 6.0))[:60])
            show("  t=%3.0f s %s | x=%.1f y=%.1f alt=%.1f yaw=%.0f %s" % (time.time() - t0, q("sentai.flow.gray_snap(0, 1, 9)"), s["x"], s["y"], s["alt_rel"], s["yaw_deg"], s["mode"]))
            show("      58eb pose %s | pairs dropped lk/plane/scale/neg, frames skipped, solver pose n e alt cm yaw cdeg, picture change x100 / frames < 1.5, 2.5, 4 levels / frames, label guard swaps / swapped now / failed keys 0, 1 / swaps seen in the pictures: %s" % (str(q("sentai.link.pose()[:4]"))[:70], str(q("[sentai.flow.gray_snap(16390 + k, 1, 10) for k in range(9, 28)]"))[:170] + " | host load " + open("/proc/loadavg").read()[:14]))
            show("      camera " + str(q("(lambda d: [(k, d[k]) for k in ('phase_us', 'stale_skips', 'phase_drift', 'csi_queue_faults', 'flips_deferred', 'flips_executed', 'switch_fallback', 'grab_retry', 'stall_count', 'autotrims', 'genlock_ok', 'pretrim_lines')])(sentai.camera.stats())"))[:420])
        show("  cpu: " + str(q("sentai.rtos.cpu_usage()", 6.0))[:900])
        if FWD: show("  forward camera: " + str(q("sentai.flow.gray_snap(1, 1, 9)")))
        try:
            import cam_trace; cam_trace.dump(q, show)
            if os.environ.get('ORACLE') == '1': cam_trace.dump_offers(q, show)
        except Exception as e: show("  [trace] not read: %r" % (e,))
        show("  stop: " + str(q("sentai.flow.gray_snap(0, 1, 8)")) + " final " + str(q("sentai.flow.gray_snap(0, 1, 9)")))
        info = [int(q("sentai.flow.gray_snap(%d, 1, 10)" % (16390 + k))[0].split()[1]) for k in range(5)]     # heading correction, error left, pad n / e / side
        show("  heading correction %.2f deg (error left %.2f deg) | landing pad: side %.1f m at north %.2f east %.2f" % (info[0] / 100.0, info[1] / 100.0, info[4] / 100.0, info[2] / 100.0, info[3] / 100.0))
        out = r.run("exec(\"G=sentai.flow.gray_snap\\nfor c in range(16384):\\n h=G(c,1,10)\\n if h is not None: print('C',c,h,G(c+85*65536,1,10),G(c+101*65536,1,10),G(17390+c,1,10))\")", wait=240.0)
        g = np.full((GRID, GRID), np.nan, np.float32); g85 = g.copy(); safe = np.zeros((GRID, GRID), np.uint8); dense = np.full((GRID, GRID), -1.0, np.float32)
        for line in out.splitlines():
            a = line.split()
            if len(a) == 6 and a[0] == "C":
                i, j = int(a[1]) // GRID, int(a[1]) % GRID; g[i, j] = int(a[2]) / 100.0; g85[i, j] = int(a[3]) / 100.0; safe[i, j] = int(a[4]); dense[i, j] = int(a[5]) / 1000.0 if int(a[5]) >= 0 else -1.0
        p = os.path.join(HERE, "grid_%s_board_q90.npz" % TAG)
        corner = [int(q("sentai.flow.gray_snap(%d, 1, 10)" % c)[0].split()[1]) / 100.0 for c in (16384, 16385)]   # as the board holds it
        np.savez_compressed(p, h=g, n0=corner[0], e0=corner[1], cell=CELL)
        np.savez_compressed(os.path.join(HERE, "grid_%s_board_q85.npz" % TAG), h=g85, n0=corner[0], e0=corner[1], cell=CELL, safe=safe, dense=dense, pad=np.array([info[2] / 100.0, info[3] / 100.0, info[4] / 100.0]), yaw=np.array(info[:2]) / 100.0)
        show("  board map: %d cells (%d safe), grid corner (%.2f, %.2f)" % (int(np.isfinite(g).sum()), int(safe.sum()), corner[0], corner[1]))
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
    print(subprocess.run([CD.VPY, os.path.join(HERE, "board_eval.py"), TAG], capture_output=True, text=True).stdout.strip()[-2400:], flush=True)


def checked_path(x0, y0, yaw0, show=print):
    """The path variant with the larger clearance on the plaza scan (pre-flight check only); raises when none is clear."""
    import facade_path as FP
    if PATH == "wide":                                               # facade_path chooses and checks its own variant
        P, start = FP.facade_points(x0, y0, yaw0, show); return P, True
    best = None
    for high in (False, True):
        if best is not None and best[0] >= 0.0: break
        for lw, hl in ((a, b) for a in (False, True) for b in (3.0, 1.5, 0.5, 4.5, 6.0)):
            P = path(x0, y0, yaw0, lw, hl, high)
            hop = [(P[-1][0] + (HOME[0] - P[-1][0]) * k / 10.0, P[-1][1] + (HOME[1] - P[-1][1]) * k / 10.0, 10.0 if high else 4.0, 0.0, False, "hop_home") for k in range(11)]
            w, txt = min(FP.clearance(P + hop, (x0, y0), rot, 2, 1.5, 1.0, FP.POSTS) for rot in (0.0, -FP.YAW_BIAS))   # the pad itself is 1.6 m from the post: 1 m to the side, 1.5 m over
            if best is None or w > best[0]: best = (w, P, "%s start, to north the %s way, home leg %.1f m: worst margin %+.1f m (%s)" % ("high" if high else "low", "long" if lw else "short", hl, w, txt), high)
    show("  [path] " + best[2])
    if best[0] < 0.0: raise RuntimeError("no clear path from this pad position and heading")
    return best[1], best[3]


if __name__ == "__main__":
    if TAG == "check": checked_path(-0.39, 0.08, math.radians(CHECK_YAW)); sys.exit(0)
    main()
