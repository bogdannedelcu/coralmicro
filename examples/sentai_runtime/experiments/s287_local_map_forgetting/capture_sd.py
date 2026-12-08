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
Mode "shark" (s4): climbing spiral, straight altitude ramp, figure-eight, descending spiral; nose on the path.
Usage: capture_sd.py <tag> [alt_m=8.0] [div=3] [path|cal|shark]     (rig up, pre-flight checks of thesis/AGENTS.md passed)"""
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


class _Turtle:
    """Path made of straight legs and circle arcs joined end to end, nose always on the path (EXP-s287 "shark" rule)."""
    def __init__(self, x, y, heading, alt):
        self.x, self.y, self.h, self.alt = x, y, heading, alt; self.P = [(x, y, alt, heading, False, "start")]

    def fwd(self, d, alt1, name, snap=False, step=1.0):
        n = max(1, int(round(d / step))); a0 = self.alt
        for i in range(1, n + 1):
            self.x += d / n * math.cos(self.h); self.y += d / n * math.sin(self.h); self.alt = a0 + (alt1 - a0) * i / n
            self.P.append((self.x, self.y, self.alt, self.h, snap and i == n, "%s_%d" % (name, i)))

    def turn(self, r, deg, alt1, name, snaps=(), step_deg=10.0):
        """deg > 0: to the right (towards east when heading north)."""
        sg = 1.0 if deg > 0 else -1.0; n = int(round(abs(deg) / step_deg)); a0 = self.alt
        cx, cy = self.x - sg * r * math.sin(self.h), self.y + sg * r * math.cos(self.h)
        for i in range(1, n + 1):
            self.h += sg * math.radians(step_deg)
            self.x, self.y = cx + sg * r * math.sin(self.h), cy - sg * r * math.cos(self.h); self.alt = a0 + (alt1 - a0) * i / n
            self.P.append((self.x, self.y, self.alt, self.h, i in snaps, "%s_%d" % (name, i)))


def shark_points(x0, y0, yaw0):
    """Capture s4: climbing spiral, straight altitude ramp, figure-eight (one circle each sense), descending spiral."""
    t = _Turtle(x0, y0, yaw0, 5.0)
    t.turn(2.0, -540.0, 6.0, "climb")                     # one and a half turns to the left, 5 -> 6 m, ends heading back
    t.fwd(2.0, 6.0, "flat6")                              # level stretch at 6 m (second agent's request)
    t.fwd(4.0, 9.0, "ramp")                               # 6 -> 9 m while cruising straight
    t.fwd(2.0, 9.0, "flat9", snap=True)                   # level stretch at 9 m
    t.turn(1.5, 180.0, 7.5, "uturn")
    t.fwd(2.0, 7.5, "to_eight", snap=True)
    t.turn(2.5, 720.0, 7.5, "A", snaps=(18, 36, 54))      # two laps to the right
    t.turn(2.5, -720.0, 7.5, "B", snaps=(18, 36, 54))     # two laps to the left
    t.fwd(0.5, 7.5, "leave")
    t.turn(4.0, 90.0, 7.5, "home_turn", snaps=(9,))
    t.fwd(3.0, 7.5, "home_leg")
    t.turn(1.5, -720.0, 4.0, "descent")                   # two laps down to 4 m around the take-off point
    return t.P


def takeoff_checked(px4, alt_m, show, zg=None, max_attempts=3):
    """Arm and climb to alt_m with radio-loss retries, COM_DISARM_PRFLT recovery, and zero yaw-in-place."""
    RS = CD.RS
    st0 = RS.get_state()["telem"]
    x0, y0, yaw0 = st0["x"], st0["y"], math.radians(st0["yaw_deg"])
    if zg is None: zg = st0["z"] + st0["alt_rel"]     # ground level taken at rest
    amsl = st0["alt_amsl"] + alt_m if st0.get("alt_amsl", 0.0) > 1.0 else float("nan")
    if st0.get("armed") and st0["alt_rel"] >= alt_m - 0.8:
        show("  [takeoff] already airborne at alt=%.2f m (mode=%s)" % (st0["alt_rel"], st0.get("mode")))
        return True

    def _arm_loop(tag, tries=6):
        for k in range(tries):
            st = RS.get_state()["telem"]
            if st.get("armed"): return True
            px4.cmd_long(176, 1, 4, 3)                # AUTO.LOITER
            time.sleep(0.25)
            px4.cmd_long(400, 1, 0)                   # ARM
            t0 = time.time()
            while time.time() - t0 < 2.0:
                if RS.get_state()["telem"].get("armed"): return True
                time.sleep(0.15)
            show("  [takeoff] %s arm try %d/%d: still disarmed (mode=%s)" % (tag, k + 1, tries, RS.get_state()["telem"].get("mode")))
        return bool(RS.get_state()["telem"].get("armed"))

    for attempt in range(max_attempts):
        tag = "attempt %d/%d" % (attempt + 1, max_attempts)
        if not _arm_loop(tag):
            show("  [takeoff] %s: failed to arm" % tag)
            if attempt + 1 < max_attempts: time.sleep(2.0)
            continue

        # Send MAV_CMD_NAV_TAKEOFF (p4=nan keeps resting heading; no yaw in place) with retry until airborne
        t_start = time.time(); t_cmd = 0.0; rearms = 0; stalled = 0
        while time.time() - t_start < 30.0:
            st = RS.get_state()["telem"]
            if not st.get("armed"):
                if st["alt_rel"] > 1.0:
                    show("  [takeoff] %s: disarmed in air (alt=%.2f m)" % (tag, st["alt_rel"]))
                    return False
                rearms += 1
                if rearms > 3:
                    show("  [takeoff] %s: repeated pre-flight disarm, aborting attempt" % tag)
                    break
                show("  [takeoff] %s: disarmed before lift-off (COM_DISARM_PRFLT?), re-arming (%d/3)" % (tag, rearms))
                if not _arm_loop(tag + " rearm", tries=3): break
                t_cmd = 0.0; continue
            if st["alt_rel"] >= alt_m - 0.8 and abs(st["vz"]) < 0.5:
                show("  [takeoff] reached alt=%.2f m (mode=%s, yaw=%.0f deg)" % (st["alt_rel"], st.get("mode"), st["yaw_deg"]))
                return True
            if st["alt_rel"] > 1.5 and st["alt_rel"] < alt_m - 0.8 and abs(st["vz"]) < 0.25:
                stalled += 1
                if stalled >= 10:                     # airborne hover below alt_m (e.g. MIS_TAKEOFF_ALT < alt_m): finish in OFFBOARD at yaw0
                    show("  [takeoff] airborne at alt=%.2f m (< %.1f m): climbing via OFFBOARD at yaw=%.0f deg" % (st["alt_rel"], alt_m, math.degrees(yaw0)))
                    return goto_checked(px4, x0, y0, alt_m, yaw0, show, tol=0.5, zg=zg)
            else:
                stalled = 0
            if (time.time() - t_cmd > 3.0) and st["alt_rel"] < 1.0:
                px4.cmd_long(22, 0, 0, 0, float("nan"), float("nan"), float("nan"), amsl)
                t_cmd = time.time()
            time.sleep(0.25)

        st = RS.get_state()["telem"]
        if st.get("armed") and st["alt_rel"] > 1.5:
            if st["alt_rel"] >= alt_m - 0.8:
                show("  [takeoff] reached alt=%.2f m (mode=%s)" % (st["alt_rel"], st.get("mode")))
                return True
            show("  [takeoff] %s timeout while airborne (alt=%.2f m): finishing climb at yaw=%.0f deg" % (tag, st["alt_rel"], math.degrees(yaw0)))
            return goto_checked(px4, x0, y0, alt_m, yaw0, show, tol=0.5, zg=zg)
        show("  [takeoff] %s timeout on ground (alt=%.2f m armed=%s mode=%s)" % (tag, st["alt_rel"], st.get("armed"), st.get("mode")))
        if attempt + 1 < max_attempts: time.sleep(2.0)

    st = RS.get_state()["telem"]
    show("  [takeoff] FAILED after %d attempts (alt=%.2f m armed=%s mode=%s)" % (max_attempts, st["alt_rel"], st.get("armed"), st.get("mode")))
    return False


def goto_checked(px4, x, y, alt, yaw, show, tries=4, tol=0.5, zg=None):
    """Set-point stream to a point with OFFBOARD re-requested until PX4 really is in it; True when reached."""
    RS = CD.RS
    for k in range(tries):
        st = RS.get_state()["telem"]; z = (st["z"] + st["alt_rel"] if zg is None else zg) - alt   # zg: ground level taken at rest
        for _ in range(12): px4.sp_ned(st["x"], st["y"], st["z"], yaw); time.sleep(0.05)
        px4.cmd_long(176, 1, 6, 0); t0 = time.time()
        while time.time() - t0 < 25.0:
            st = RS.get_state()["telem"]; d = math.hypot(x - st["x"], y - st["y"]); f = min(1.0, 0.4 / max(d, 1e-3))
            px4.sp_ned(st["x"] + (x - st["x"]) * f, st["y"] + (y - st["y"]) * f, z, yaw); time.sleep(0.08)
            if st.get("mode") != "OFFBOARD" and time.time() - t0 > 2.0: break
            if d < tol and abs(st["alt_rel"] - alt) < 0.6 and st.get("mode") == "OFFBOARD": show("  [goto] reached (%.2f, %.2f) alt %.2f" % (st["x"], st["y"], st["alt_rel"])); return True
        show("  [goto] try %d: at (%.2f, %.2f), mode %s" % (k + 1, st["x"], st["y"], st.get("mode")))
    return False


def land_checked(px4, show):
    """Land; PX4's height is not trusted (EXP-s287 s3): if it goes below -1 m the drone is resting on something
    and PX4 is dead-reckoning, so disarm."""
    RS = CD.RS; px4.cmd_long(21); t0 = time.time(); st = RS.get_state()["telem"]; still = 0; t_cmd = t0; a_cmd = st["alt_rel"]
    while time.time() - t0 < 60.0:
        st = RS.get_state()["telem"]
        if not st["armed"]: break
        if time.time() - t_cmd > 6.0 and st["alt_rel"] > a_cmd - 0.5 and st.get("mode") != "AUTO.LAND":   # command lost on the radio (r2)
            show("  [land] not descending, mode %s: land command sent again" % st.get("mode")); px4.cmd_long(21); t_cmd = time.time(); a_cmd = st["alt_rel"]
        still = still + 1 if (st["alt_rel"] < 0.6 and abs(st["vz"]) < 0.25) else 0
        if st["alt_rel"] < -1.0 or still >= 20:          # 20 x 0.3 s at rest near the ground: PX4 did not disarm by itself (s4)
            show("  [land] PX4 height %.1f m, at rest %d polls: forced disarm" % (st["alt_rel"], still))
            for _ in range(3): px4.cmd_long(400, 0, 21196); time.sleep(0.4)
            break
        time.sleep(0.3)
    st = RS.get_state()["telem"]; show("  [land] armed=%s PX4 height %.2f m at (%.2f, %.2f)" % (st["armed"], st["alt_rel"], st["x"], st["y"]))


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
        HR.snapshot_cfg(r, HERE, TAG, show)
        show("  [58eb pose] " + r.run("print(sentai.link.pose()[:13])", wait=2.0).strip().splitlines()[-2][:150])

        def flight():
            if MODE == "shark":
                st = CD.RS.get_state()["telem"]; x0, y0 = st["x"], st["y"]
                px4.fly_to(x0, y0, 5.0, yaw_deg=st["yaw_deg"], hold_s=0.4)                  # automatic vertical take-off only
                log.append((time.time(), "takeoff_done"))
                pts = shark_points(x0, y0, 0.0)                                # fly_path starts with yaw 0 (north); the drone stands facing north
                CH.fly_path(px4, pts, stop_evt, log)
                ok = goto_checked(px4, x0, y0, 4.0, pts[-1][3], show)                    # land where the drone stood before take-off
                log.append((time.time(), "pre_land", ok))
                if not ok: show("  [land] landing point NOT reached; landing refused there, see position above")
                land_checked(px4, show); landed.set(); return
            if MODE == "facade":                                               # EXP-s289: forward camera at the facades, path checked on the plaza scan
                sys.path.insert(0, os.path.join(HERE, "..", "s289_relief_port")); import facade_path
                st = CD.RS.get_state()["telem"]; x0, y0, yaw0 = st["x"], st["y"], math.radians(st["yaw_deg"])
                if math.hypot(x0 + 0.41, y0 + 0.03) > 0.6: raise RuntimeError("not on the pad the path was checked for: (%.2f, %.2f)" % (x0, y0))
                pts, start_alt = facade_path.facade_points(x0, y0, yaw0, show)     # raises when no variant is clear: nothing armed yet
                for attempt in range(3):                                       # the take-off command travels over the radio and can be lost
                    px4.fly_to(x0, y0, start_alt, yaw_deg=st["yaw_deg"], hold_s=0.4)        # automatic vertical take-off only
                    if CD.RS.get_state()["telem"]["alt_rel"] > 3.0: break
                    show("  [takeoff] attempt %d: still on the ground (alt %.1f m)" % (attempt + 1, CD.RS.get_state()["telem"]["alt_rel"])); time.sleep(12.0)
                else:
                    raise RuntimeError("take-off did not happen: path not flown")
                log.append((time.time(), "takeoff_done"))
                CH.fly_path(px4, pts, stop_evt, log, yaw0=yaw0)
                ok = goto_checked(px4, x0, y0, facade_path.HOME_ALT, pts[-1][3], show, tol=0.4) and goto_checked(px4, x0, y0, 5.0, pts[-1][3], show, tol=0.25)   # back over the pad high, then straight down
                log.append((time.time(), "pre_land", ok))
                if not ok: show("  [land] landing point NOT reached; landing refused there, see position above")
                land_checked(px4, show); landed.set(); return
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
                if getattr(HR.download, "complete", False): r.run(HR.CLEAN, wait=300.0)   # card cleaned only when EVERY file arrived (flight f1 lost its files otherwise)
                else: show("  download incomplete: the card is NOT cleaned; fetch it with recover_sd.py")
            finally:
                try: r.reset_board()
                finally: r.close()
    print("DONE sd_%s" % TAG, flush=True)


if __name__ == "__main__":
    main()
