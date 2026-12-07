#!/usr/bin/env python3
"""EXP-s287: dense capture at 320x240 per camera (debug mission, USB allowed, no TPU).

Board side (USB REPL): per camera, the pose the board holds (sentai.link.pose()), the board tick and the
320x240 grey snapshot (sentai.flow.gray_snap(cam, 1, 2), build >= 1950) with the frame sequence number.
Host side: AirSim kinematics at ~30 Hz and nadir/front Scene + DepthPlanar snapshots at the marked points
(offline audit only, never sent to the board).
Flight (alt_m, 0.3 m/s): A plaza + zebra legs, fixed yaw; B circle r = 3 m, fixed yaw; C the same circle
facing its centre (about 6 deg/s of yaw); D slow descent by 3.5 m over the centre.
Output here: hi_<tag>.npz + dense_<tag>_gt_<k>.npz + dense_<tag>_gtpoll.jsonl
Usage: capture_hi.py <tag> [alt_m=7.5]   (also writes dense_<tag>_px4telem.jsonl, PX4 telemetry at ~10 Hz; rig up, pre-flight checks of thesis/AGENTS.md passed)"""
import glob, json, math, os, subprocess, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
TAG = sys.argv[1]
ALT_ARG = float(sys.argv[2]) if len(sys.argv) > 2 else 7.5
sys.path.insert(0, os.path.join(HERE, "..", "s280_geom_occupancy_eval"))
sys.argv = [sys.argv[0], TAG, "7.5", "zebra"]
import capture_dense as CD                    # noqa: E402  (snap, GT_POLL, MavPX4, RS, SR)
CD.HERE = HERE; CD.TAG = TAG
ALT, SPEED = ALT_ARG, 0.3
CEN = (-5.0, -5.0); RAD = 3.0

BOARD_INIT = [
    "import sentai", "sentai.pipeline.stop() if sentai.pipeline.running() else None", "sentai.pipeline.prep_stop()",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    "print('PREP_START', sentai.pipeline.prep_start()); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
    "sentai.rtos.sleep_ms(600); sentai.flow.gray_snap(0,1,2); sentai.rtos.sleep_ms(300); print('VER', sentai.version())",
]
BOARD_CAP = (
    "def _cap(n):\n"
    "    for i in range(n):\n"
    "        for c in (0, 1):\n"
    "            p=sentai.link.pose(); t=sentai.rtos.ticks_ms()\n"
    "            print('P|%d|%d|%s' % (c, t, ','.join('%.4f' % v for v in p[:13])))\n"
    "            sentai.flow.gray_snap(c, 1, 2)\n"
)


def path_points():
    """(x, y, alt, yaw_rad, truth snapshot?) in PX4 local NED."""
    P = []
    for k, (x, y) in enumerate([(-8.0, -6.0), (-13.0, -6.0), (-13.0, -3.5), (-8.0, -3.5), (-3.0, -3.5), (-3.0, -6.0)]):
        P.append((x, y, ALT, 0.0, True, "A%d" % k))
    for phase in ("B", "C"):
        for i in range(17):
            a = 2 * math.pi * i / 16
            x, y = CEN[0] + RAD * math.cos(a), CEN[1] + RAD * math.sin(a)
            yaw = 0.0 if phase == "B" else math.atan2(CEN[1] - y, CEN[0] - x)
            P.append((x, y, ALT, yaw, i % 4 == 0, "%s%d" % (phase, i)))
    P.append((CEN[0], CEN[1], ALT, 0.0, True, "D0"))
    P.append((CEN[0], CEN[1], max(3.0, ALT - 3.5), 0.0, True, "D1"))
    return P


def fly_path(px4, pts, stop_evt, log, yaw0=0.0, zg=None, keep_offboard=False):
    RS = CD.RS
    st = RS.get_state()["telem"]
    # Ground level in PX4's local frame.  "z" and "alt_rel" come from different telemetry messages; read while
    # the drone still moves vertically they are not of the same age and their sum is off by metres (flights of
    # 2026-12-06/07 flew the same path with its top anywhere between 7.4 and 12.2 m).  Pass zg, taken at rest.
    if zg is None: zg = st["z"] + st["alt_rel"]
    x, y, z, yaw = st["x"], st["y"], zg - (pts[0][2] if pts else ALT), yaw0      # yaw0: the heading the drone has now (no turn in place)
    ok = (RS.get_state()["telem"].get("mode") == "OFFBOARD")
    if not ok:
        for _ in range(12): px4.sp_ned(x, y, z, yaw); time.sleep(0.05)
        for _ in range(6):                           # the mode command travels over the radio and can be lost
            px4.cmd_long(176, 1, 6, 0)
            for _ in range(15): px4.sp_ned(x, y, z, yaw); time.sleep(0.08)
            if RS.get_state()["telem"].get("mode") == "OFFBOARD": ok = True; break
    print("  [path] OFFBOARD", "engaged" if ok else "NOT engaged -> path skipped", flush=True)
    if not ok: return False
    nsnap = 0
    for (tx, ty, talt, tyaw, do_snap, name) in pts:
        tz = zg - talt; dyaw = (tyaw - yaw + math.pi) % (2 * math.pi) - math.pi
        n = max(1, int(max(math.hypot(tx - x, ty - y) / SPEED, abs(tz - z) / 0.25, abs(dyaw) / math.radians(8.0)) / 0.08))
        log.append((time.time(), "leg_start", name, tx, ty, talt, tyaw))
        for i in range(1, n + 1):
            if stop_evt.is_set(): return False
            px4.sp_ned(x + (tx - x) * i / n, y + (ty - y) * i / n, z + (tz - z) * i / n, yaw + dyaw * i / n); time.sleep(0.08)
        x, y, z, yaw = tx, ty, tz, tyaw
        log.append((time.time(), "leg_end", name, tx, ty, talt, tyaw))
        if do_snap:
            for _ in range(15): px4.sp_ned(x, y, z, yaw); time.sleep(0.08)
            t = threading.Thread(target=CD.snap, args=(nsnap,)); t.start(); log.append((time.time(), "snap", name, nsnap)); nsnap += 1
            while t.is_alive(): px4.sp_ned(x, y, z, yaw); time.sleep(0.08)
    if not keep_offboard:
        px4.cmd_long(176, 1, 4, 3)                   # AUTO.LOITER
    return True


def telem_logger(path, stop_evt):
    """PX4 telemetry as the ground console has it (radio link), ~10 Hz, with host time."""
    with open(path, "w") as f:
        while not stop_evt.is_set():
            try:
                t = CD.RS.get_state()["telem"]; f.write(json.dumps([time.time(), t]) + "\n"); f.flush()
            except Exception as e:                 # console busy: skip this sample, keep the flight going
                f.write(json.dumps([time.time(), {"error": str(e)[:80]}]) + "\n")
            time.sleep(0.1)


def save(recs, log):
    if not recs[0] and not recs[1]: return
    out = dict(legs=json.dumps(log))
    for c in (0, 1):
        out["t_host%d" % c] = np.array([r[0] for r in recs[c]]); out["t_board%d" % c] = np.array([r[1] for r in recs[c]])
        out["pose%d" % c] = np.array([r[2] for r in recs[c]], np.float32); out["seq%d" % c] = np.array([r[3] for r in recs[c]])
        out["img%d" % c] = np.stack([r[4] for r in recs[c]]) if recs[c] else np.zeros((0, 240, 320), np.uint8)
    np.savez_compressed(os.path.join(HERE, "hi_%s.npz" % TAG), **out)


def main():
    px4 = CD.MavPX4()
    r = CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
    poll = subprocess.Popen([CD.VPY, "-c", CD.GT_POLL, os.path.join(HERE, "dense_%s_gtpoll.jsonl" % TAG)], env=CD.env())
    stop_evt = threading.Event(); landed = threading.Event(); log = []; recs = [[], []]
    tl_stop = threading.Event()
    threading.Thread(target=telem_logger, args=(os.path.join(HERE, "dense_%s_px4telem.jsonl" % TAG), tl_stop), daemon=True).start()
    try:
        for line in BOARD_INIT:
            for l in r.run(line, wait=10.0).splitlines():
                if any(s in l for s in ("INIT45", "PREP_START", "VER ", "Traceback", "Error")) and "print(" not in l: print("  [58eb]", l.strip()[:120], flush=True)
        r.run(BOARD_CAP, wait=2.0)
        print("  [58eb pose]", r.run("print(sentai.link.pose()[:13])", wait=2.0).strip().splitlines()[-2][:150], flush=True)

        def flight():
            px4.fly_to(-2.0, -5.0, 10.0, yaw_deg=0.0, hold_s=0.4)
            log.append((time.time(), "takeoff_done"))
            px4.fly_to(-3.0, -6.0, ALT, yaw_deg=0.0, hold_s=0.8)
            fly_path(px4, path_points(), stop_evt, log)
            px4.fly_to(0.0, -6.0, 8.0, yaw_deg=0.0, hold_s=0.5)
            log.append((time.time(), "pre_land"))
            px4.land(); landed.set()
        fl = threading.Thread(target=flight); fl.start()
        r.ser.reset_input_buffer(); r.ser.write(b"_cap(100000)\r\n")
        buf = b""; pend = None; rows = None; hdr = None; bad = 0
        while fl.is_alive():
            chunk = r.ser.read(65536)
            if not chunk: continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1); line = line.strip()
                if line.startswith(b"P|"):
                    f = line.split(b"|")
                    try: pend = (time.time(), int(f[1]), int(f[2]), [float(v) for v in f[3].split(b",")])
                    except (ValueError, IndexError): pend = None
                    rows = None
                elif line.startswith(b"H|"):
                    f = line.split(b"|"); hdr = (int(f[1]), int(f[2])); rows = []
                elif rows is not None:
                    if len(line) != 640: bad += 1; rows = None; continue
                    rows.append(line)
                    if len(rows) == 240:
                        if pend and pend[1] == hdr[0]:
                            try:
                                img = np.frombuffer(bytes.fromhex(b"".join(rows).decode()), np.uint8).reshape(240, 320)
                                recs[hdr[0]].append((pend[0], pend[2], pend[3], hdr[1], img))
                            except ValueError: bad += 1
                        rows = None
                        if hdr[0] == 1 and len(recs[1]) % 20 == 0 and recs[1]:
                            p = recs[1][-1][2]
                            print("  samples=%d/%d bad=%d board x=%.2f y=%.2f agl=%.2f yaw=%+.0f" % (len(recs[0]), len(recs[1]), bad, p[1], p[2], p[12], math.degrees(p[9])), flush=True)
        r.ser.write(b"\x03"); time.sleep(0.3)
        r.run("sentai.flow.gray_snap(0,1,3)", wait=2.0)
    finally:
        stop_evt.set()
        save(recs, log)                          # first: keep what was recorded, whatever happens next
        poll.terminate()
        try:
            if not landed.is_set():              # the flight thread did not finish: bring the drone down here
                px4.fly_to(0.0, -6.0, 8.0, yaw_deg=0.0, hold_s=0.5); px4.land()
        finally:
            tl_stop.set()
            try: r.reset_board()
            finally: r.close()
    print("SAVED hi_%s.npz samples cam0=%d cam1=%d" % (TAG, len(recs[0]), len(recs[1])), flush=True)


if __name__ == "__main__":
    main()
