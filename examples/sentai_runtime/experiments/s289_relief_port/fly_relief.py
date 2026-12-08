#!/usr/bin/env python3
"""EXP-s289: "shark" / traffic-circuit flight with the relief task running on the board: measures the real solve
time per keyframe on the M7, queries the board's picked landing pad in flight, flies a 360-deg verification
circuit over the pad (or HOME fallback), then reads the board's height map and scores it against truth snapshots.
The recorder (SD) is off.
Usage:
  fly_relief.py <tag> [div=3]
  fly_relief.py check [yaw_deg|all]   (offline clearance check against truth_plaza.npz, no board/PX4)
Env:
  PATH_KIND   = eight | shark | rings | loop | wide  (default: eight)
  LAND_ON_PAD = 0 (default: verify board pad circuit, then return via HOME tangent circuit for repeatable spawn)
              | 1 (commit touchdown directly on the verified board-picked pad if still safe after circuit)
  LAND_HOME   = 0 (default) | 1 (skip board-pad circuit and fly only the HOME tangent circuit)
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
CHECK_ALL = (TAG == "check" and len(sys.argv) > 2 and sys.argv[2] == "all")
CHECK_YAW = 170.0 if CHECK_ALL else (float(sys.argv[2]) if TAG == "check" and len(sys.argv) > 2 else 170.0)
LOOP_ALT = float(os.environ.get("LOOP_ALT", "7.0"))
PATH = os.environ.get("PATH_KIND", "eight")     # eight: short figure-eight at 5-7.5 m; shark: spirals and double laps, 5-9 m; wide: the facade path at 11 m
FWD = int(os.environ.get("FWD", "0"))        # every FWD-th forward-camera frame also goes into the map (0 = off)
REC = os.environ.get("REC", "0") == "1"      # also record the frames to SD (EXP-s287 recorder) for a host run on the same flight
LAND_ON_PAD = os.environ.get("LAND_ON_PAD", "0") == "1"
LAND_HOME = os.environ.get("LAND_HOME", "0") == "1"
sys.argv = [sys.argv[0], TAG, "5.0", str(DIV), "shark"]; sys.path.insert(0, S287)
import capture_sd as CS
CH, CD, HR = CS.CH, CS.CD, CS.HR
if os.environ.get("SPEED"): CH.SPEED = float(os.environ["SPEED"])      # m/s along the path (default 0.3); the solver picks its frames by distance flown
GRID, CELL = 128, 0.5
HOME = (-0.41, -0.06)                          # landing point of capture s4 (clear ground)


def _turn_exact(t, r, deg, alt1, name, snaps=(), max_step=10.0):
    """Exact-angle wrapper around _Turtle.turn so non-multiples of 10 deg hit 0.0000 m endpoint error."""
    if abs(deg) < 1e-4:
        return
    n = max(1, int(math.ceil(abs(deg) / max_step)))
    t.turn(r, deg, alt1, name, snaps=snaps, step_deg=abs(deg) / n)


def _dubins_csc(x0, y0, h0, x1, y1, h1, r, s1, s2):
    """Exact NED CSC Dubins join (s1, s2 in {-1 left, +1 right}). Returns (deg1, L, deg2) or None."""
    c1x, c1y = x0 - s1 * r * math.sin(h0), y0 + s1 * r * math.cos(h0)
    c2x, c2y = x1 - s2 * r * math.sin(h1), y1 + s2 * r * math.cos(h1)
    dx, dy = c2x - c1x, c2y - c1y
    D = math.hypot(dx, dy)
    if s1 == s2:
        if D < 1e-6:
            return None
        th, L = math.atan2(dy, dx), D
    else:
        if D < 2.0 * r + 1e-6:
            return None
        th = math.atan2(dy, dx) + s1 * math.asin(2.0 * r / D)
        L = math.sqrt(max(0.0, D * D - 4.0 * r * r))
    a1 = ((th - h0) * s1) % (2.0 * math.pi)
    if a1 > 2.0 * math.pi - 1e-6: a1 = 0.0
    a2 = ((h1 - th) * s2) % (2.0 * math.pi)
    if a2 > 2.0 * math.pi - 1e-6: a2 = 0.0
    return (s1 * math.degrees(a1), L, s2 * math.degrees(a2))


def _dubins_len(r, d1, L, d2):
    return r * abs(math.radians(d1)) + L + r * abs(math.radians(d2))


def _append_dubins(t, r, d1, L, d2, alt1, prefix):
    """Append CSC Dubins segments to turtle t with linear altitude ramp by arc length."""
    l1, l2 = r * abs(math.radians(d1)), r * abs(math.radians(d2))
    tot = max(l1 + L + l2, 1e-6)
    a0 = t.alt
    if abs(d1) >= 1e-4:
        _turn_exact(t, r, d1, a0 + (alt1 - a0) * (l1 / tot), prefix + "_c1")
    if L >= 1e-4:
        t.fwd(L, a0 + (alt1 - a0) * ((l1 + L) / tot), prefix + "_s")
    if abs(d2) >= 1e-4:
        _turn_exact(t, r, d2, alt1, prefix + "_c2")
    else:
        t.alt = alt1


def _path_len(P):
    return sum(math.hypot(P[k][0] - P[k - 1][0], P[k][1] - P[k - 1][1]) for k in range(1, len(P)))


def path(x0, y0, yaw0, join=None, home_leg=3.0):
    """Shark survey path at 5.0 m start: Dubins climb-out join to gate (x0+2, y0, 0 deg, 5.0 m) + survey body."""
    a0 = 5.0
    t = CS._Turtle(x0, y0, yaw0, a0)
    if join is not None:
        r, d1, L, d2 = join
        _append_dubins(t, r, d1, L, d2, a0, "join")
    else:
        t.fwd(2.0, a0, "clear_post")
    if PATH == "shark":                                              # the s4 capture path, shifted 2 m north of the lamp post
        t.turn(2.0, -540.0, 6.0, "climb"); t.fwd(2.0, 6.0, "flat6"); t.fwd(4.0, 9.0, "ramp"); t.fwd(2.0, 9.0, "flat9", snap=True)
        t.turn(1.5, 180.0, 7.5, "uturn"); t.fwd(2.0, 7.5, "to_eight", snap=True)
        t.turn(2.5, 720.0, 7.5, "A", snaps=(18, 36, 54)); t.turn(2.5, -720.0, 7.5, "B", snaps=(18, 36, 54))
        t.fwd(0.5, 7.5, "leave"); t.turn(4.0, 90.0, 7.5, "home_turn", snaps=(9,)); t.fwd(home_leg, 7.5, "home_leg")
        return t.P
    if PATH == "rings":                                              # three circles of growing radius through one point, east of the pad
        t.turn(2.0, 90.0, a0, "to_east"); t.fwd(3.0, LOOP_ALT, "ramp")
        t.turn(2.0, -360.0, LOOP_ALT, "ring_a", snaps=(18,)); t.turn(2.75, -360.0, LOOP_ALT, "ring_b", snaps=(18,)); t.turn(3.5, -360.0, LOOP_ALT, "ring_c", snaps=(9, 27))
        t.turn(2.0, -360.0, LOOP_ALT, "ring_d", snaps=(18,))
        t.turn(1.5, 180.0, LOOP_ALT, "home_turn"); t.fwd(home_leg, 5.5, "home_leg", snap=True)
        return t.P
    if PATH == "loop":                                               # survey: two rounded rectangles east of the pad, 7 m
        t.turn(2.0, 90.0, a0, "to_east"); t.fwd(3.0, LOOP_ALT, "ramp")
        t.fwd(5.0, LOOP_ALT, "a1", snap=True); t.turn(2.0, 180.0, LOOP_ALT, "a2"); t.fwd(5.0, LOOP_ALT, "a3", snap=True); t.turn(2.0, 180.0, LOOP_ALT, "a4")
        t.fwd(9.0, LOOP_ALT, "b1"); t.turn(2.0, 180.0, LOOP_ALT, "b2", snaps=(9,)); t.fwd(9.0, LOOP_ALT, "b3", snap=True); t.turn(2.0, 180.0, LOOP_ALT, "b4")
        t.turn(1.5, 180.0, LOOP_ALT, "home_turn"); t.fwd(home_leg, 5.5, "home_leg", snap=True)
        return t.P
    # default: eight
    t.turn(2.0, -540.0, 6.0, "climb")
    t.fwd(4.0, 7.5, "ramp"); t.fwd(4.0, 7.5, "flat", snap=True)
    t.turn(1.5, 180.0, 7.5, "uturn"); t.fwd(2.0, 7.5, "to_eight", snap=True)
    t.turn(2.5, 360.0, 7.5, "A", snaps=(18,)); t.turn(2.5, -360.0, 7.5, "B", snaps=(18,))
    t.fwd(0.5, 7.5, "leave"); t.turn(4.0, 90.0, 7.5, "home_turn"); t.fwd(home_leg, 7.5, "home_leg", snap=True)
    return t.P


def landing_circuit(cur_pose, target_n, target_e, mode="auto", pivot=None, r_pad=1.6, alt_orbit=5.0, alt_end=4.5):
    """Build a nose-tangent 360-deg verification circuit ending exactly at (target_n, target_e, alt_end).
    cur_pose: (x, y, alt, heading_rad) (matches _Turtle waypoint prefix pts[-1][:4]).
    mode:
      'centered': Mode A — 360-deg orbit centered on target + r_pad/2 180-deg tangent final to target center.
      'tangent' : Mode B — Dubins join to target + 360-deg tangent-touch orbit passing over target on clear side.
      'auto'    : Try Mode A first (preferred when clearance >= +0.8 m), else Mode B.
    Returns (pts, margin_m, used_mode, summary_str) checked against FP.clearance for rot in (0, -FP.YAW_BIAS)."""
    import facade_path as FP
    sx, sy, salt, sh = cur_pose[:4]
    if pivot is None:
        pivot = (sx, sy)

    def _search(kind):
        cands = []
        for eh_deg in range(0, 360, 45):
            eh = math.radians(eh_deg)
            for sg in (-1.0, 1.0):
                if kind == "centered":
                    ex = target_n + sg * r_pad * math.sin(eh)
                    ey = target_e - sg * r_pad * math.cos(eh)
                else:
                    ex, ey = target_n, target_e
                for r_join in (1.4, 1.6, 1.8, 2.0, 2.2):
                    for s1 in (-1.0, 1.0):
                        for s2 in (-1.0, 1.0):
                            sol = _dubins_csc(sx, sy, sh, ex, ey, eh, r_join, s1, s2)
                            if sol is None:
                                continue
                            jlen = _dubins_len(r_join, *sol)
                            if jlen > 25.0:
                                continue
                            cands.append((jlen, eh_deg, sg, r_join, sol))
        cands.sort(key=lambda c: c[0])
        best = None
        for jlen, eh_deg, sg, r_join, sol in cands:
            t = CS._Turtle(sx, sy, sh, salt)
            _append_dubins(t, r_join, sol[0], sol[1], sol[2], alt_orbit, "pad_join")
            if kind == "centered":
                _turn_exact(t, r_pad, sg * 360.0, alt_orbit - 0.35, "pad_orbit")
                _turn_exact(t, r_pad * 0.5, sg * 180.0, alt_end, "pad_final")
            else:
                _turn_exact(t, r_pad, sg * 360.0, alt_end, "pad_orbit")
            P = t.P
            w, txt = min(FP.clearance(P, pivot, rot, 0, 1.5, 1.0, FP.POSTS) for rot in (0.0, -FP.YAW_BIAS))
            plen = _path_len(P)
            desc = "mode=%s tgt=(%.2f,%.2f) az=%d sg=%+d rj=%.1f len=%.1f m margin=%+.2f m (%s)" % (
                kind, target_n, target_e, eh_deg, int(sg), r_join, plen, w, txt)
            if best is None or w > best[1]:
                best = (P, w, kind, desc)
            if w >= 0.8:
                return (P, w, kind, desc)
        return best

    if mode == "centered":
        res = _search("centered")
        return res if res is not None else (None, -99.0, None, "no centered circuit found")
    if mode == "tangent":
        res = _search("tangent")
        return res if res is not None else (None, -99.0, None, "no tangent circuit found")
    res_a = _search("centered")
    if res_a is not None and res_a[1] >= 0.8:
        return res_a
    res_b = _search("tangent")
    if res_b is not None and (res_a is None or res_b[1] >= max(0.5, res_a[1])):
        return res_b
    return res_a if res_a is not None else (None, -99.0, None, "no clear landing circuit found")


def _hold_offboard_call(px4, x, y, z, yaw, fn):
    """Run fn() in a worker thread while streaming OFFBOARD setpoints at 12.5 Hz (zero mode drop)."""
    res = [None]; err = [None]
    def _w():
        try: res[0] = fn()
        except Exception as e: err[0] = e
    th = threading.Thread(target=_w, daemon=True); th.start()
    while th.is_alive():
        px4.sp_ned(x, y, z, yaw); time.sleep(0.08)
    if err[0] is not None:
        raise err[0]
    return res[0]


def main():
    px4 = CD.MavPX4(); show = lambda s: print(s, flush=True)
    r = CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
    repl_lock = threading.Lock()
    def q(cmd, wait=4.0):
        with repl_lock:
            return [x.strip() for x in r.run("print('RLF', %s)" % cmd, wait=wait).splitlines() if x.startswith("RLF")]
    def query_pad():
        """Read (n0, e0, pad_n, pad_e, pad_side) in metres atomically via gray_snap."""
        lines = q("[sentai.flow.gray_snap(c, 1, 10) for c in (16384, 16385, 16392, 16393, 16394)]", wait=6.0)
        if not lines: return None
        try:
            vals = [int(v.strip()) for v in lines[0][4:].strip().strip("[]()").split(",")]
            if len(vals) != 5: return None
            return tuple(v / 100.0 for v in vals)
        except Exception:
            return None
    def verify_pad_cells(n0, e0, pn, pe):
        """Verify all 2x2 cells centered on (pn, pe) are still marked safe on the board."""
        i0 = int(math.floor((pn - n0) / CELL - 0.5))
        j0 = int(math.floor((pe - e0) / CELL - 0.5))
        cells = [ci * GRID + cj for ci in (i0, i0 + 1) for cj in (j0, j0 + 1) if 0 <= ci < GRID and 0 <= cj < GRID]
        if len(cells) != 4: return False
        lines = q("[sentai.flow.gray_snap(c + 101 * 65536, 1, 10) for c in %r]" % (cells,), wait=6.0)
        if not lines: return False
        try:
            vals = [int(v.strip()) for v in lines[0][4:].strip().strip("[]()").split(",")]
            return len(vals) == 4 and all(v == 1 for v in vals)
        except Exception:
            return False

    stop_evt = threading.Event(); log = []; origin = None; tl_stop = threading.Event(); poll = None
    if REC:
        poll = subprocess.Popen([CD.VPY, "-c", CD.GT_POLL, os.path.join(S287, "dense_%s_gtpoll.jsonl" % TAG)], env=CD.env())
        threading.Thread(target=CH.telem_logger, args=(os.path.join(S287, "dense_%s_px4telem.jsonl" % TAG), tl_stop), daemon=True).start()
    try:
        HR.board_prep(r, show)
        rates = q("sentai.link.pose(1)"); show("  [58eb pose stream] " + str(rates))
        if not rates or not rates[0].startswith("RLF (1,"): raise RuntimeError("pose stream too slow or stale: not arming")
        with repl_lock:
            HR.snapshot_cfg(r, HERE, TAG, show)
        st = CD.RS.get_state()["telem"]; x0, y0, yaw0 = st["x"], st["y"], math.radians(st["yaw_deg"])
        ZG = st["z"] + st["alt_rel"]                       # ground level in PX4's local frame, read at rest (see capture_hi.fly_path)
        show("  [ground] local z of the ground %.2f m (z %.2f, alt_rel %.2f, yaw %.1f deg)" % (ZG, st["z"], st["alt_rel"], st["yaw_deg"]))
        pts, start_alt = checked_path(x0, y0, yaw0, show)      # before arming; Dubins climb-out preserves yaw0 (zero yaw in place)

        def flight():
            if not CS.takeoff_checked(px4, start_alt, show, zg=ZG):
                show("  [takeoff] did not happen: path not flown"); return
            if not CH.fly_path(px4, pts, stop_evt, log, yaw0=yaw0, zg=ZG, keep_offboard=True):
                show("  [path] survey aborted; landing"); CS.land_checked(px4, show); return
            cur = pts[-1][:4]                                  # (x, y, alt, heading_rad)
            pad = _hold_offboard_call(px4, cur[0], cur[1], ZG - cur[2], cur[3], query_pad)
            landed_on_pad = False
            if pad is not None:
                n0, e0, pn, pe, pside = pad
                show("  [pad-query] board pad: side %.2f m at (%.2f, %.2f)" % (pside, pn, pe))
                if (not LAND_HOME) and pside >= 1.0:
                    c_pts, c_w, c_mode, c_txt = landing_circuit(cur, pn, pe, mode="auto", pivot=(x0, y0))
                    if c_pts is not None and c_w >= 0.0:
                        show("  [pad-circuit] " + c_txt)
                        if CH.fly_path(px4, c_pts, stop_evt, log, yaw0=cur[3], zg=ZG, keep_offboard=True):
                            cur = c_pts[-1][:4]
                            def _recheck():
                                p2 = query_pad()
                                ok2 = verify_pad_cells(p2[0], p2[1], pn, pe) if p2 is not None else False
                                return p2, ok2
                            pad2, cells_ok = _hold_offboard_call(px4, cur[0], cur[1], ZG - cur[2], cur[3], _recheck)
                            show("  [pad-verify] re-query=%s | 2x2 cells safe=%s" % (
                                ("side %.2f m at (%.2f, %.2f)" % (pad2[4], pad2[2], pad2[3])) if pad2 else "none", cells_ok))
                            if LAND_ON_PAD and cells_ok and pad2 is not None and pad2[4] >= 1.0:
                                show("  [land] pad verified safe (LAND_ON_PAD=1): landing at (%.2f, %.2f)" % (pn, pe))
                                landed_on_pad = True
                            else:
                                show("  [land] returning to HOME (%s)" % ("LAND_ON_PAD=0" if not LAND_ON_PAD else "pad invalidated during circuit"))
                    else:
                        show("  [pad-circuit] no clear circuit to board pad (%.2f, %.2f): %s" % (pn, pe, c_txt))
            else:
                show("  [pad-query] board pad read failed; falling back to HOME")

            if not landed_on_pad:
                h_pts, h_w, h_mode, h_txt = landing_circuit(cur, HOME[0], HOME[1], mode="tangent", pivot=(x0, y0))
                if h_pts is not None and h_w >= 0.0:
                    show("  [home-circuit] " + h_txt)
                    CH.fly_path(px4, h_pts, stop_evt, log, yaw0=cur[3], zg=ZG, keep_offboard=False)
                else:
                    show("  [home-circuit] no clear circuit (%s); fallback goto HOME" % h_txt)
                    if not CS.goto_checked(px4, HOME[0], HOME[1], 4.5, cur[3], show, tol=0.25, zg=ZG):
                        show("  [land] HOME not reached; landing where the drone is")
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
        with repl_lock:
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
    """Build and validate the Dubins climb-out + survey path and HOME fallback circuit; raises when none is clear."""
    import facade_path as FP
    if PATH == "wide":                                               # facade_path starts from any yaw0 without yawing in place
        P, start_alt = FP.facade_points(x0, y0, yaw0, show)
        h_pts, h_w, _, h_txt = landing_circuit(P[-1][:4], HOME[0], HOME[1], mode="tangent", pivot=(x0, y0))
        show("  [home-circuit] " + h_txt)
        if h_pts is None or h_w < 0.0:
            raise RuntimeError("no clear HOME verification circuit after wide path")
        return P, start_alt

    gx, gy, gh = x0 + 2.0, y0, 0.0
    best = None
    seen_straight = False
    for r in (1.4, 1.6, 1.8, 2.0, 2.2):
        for s1 in (-1.0, 1.0):
            for s2 in (-1.0, 1.0):
                sol = _dubins_csc(x0, y0, yaw0, gx, gy, gh, r, s1, s2)
                if sol is None:
                    continue
                jlen = _dubins_len(r, *sol)
                if jlen > 25.0:
                    continue
                if abs(sol[0]) < 1e-4 and abs(sol[2]) < 1e-4:
                    if seen_straight: continue
                    seen_straight = True
                P = path(x0, y0, yaw0, join=(r, sol[0], sol[1], sol[2]), home_leg=3.0)
                w, txt = min(FP.clearance(P, (x0, y0), rot, 2, 1.5, 1.0, FP.POSTS) for rot in (0.0, -FP.YAW_BIAS))
                if best is None or w > best[0] + 1e-3 or (abs(w - best[0]) <= 1e-3 and jlen < best[1]):
                    desc = "5.0 m start, Dubins %s%s r=%.1f m (join %.1f m): worst margin %+.2f m (%s)" % (
                        "R" if s1 > 0 else "L", "R" if s2 > 0 else "L", r, jlen, w, txt)
                    best = (w, jlen, P, desc)
    if best is None:
        raise RuntimeError("no valid Dubins climb-out join from this pad position and heading")
    show("  [path] " + best[3])
    if best[0] < 0.0:
        raise RuntimeError("no clear path from this pad position and heading")
    h_pts, h_w, _, h_txt = landing_circuit(best[2][-1][:4], HOME[0], HOME[1], mode="tangent", pivot=(x0, y0))
    show("  [home-circuit] " + h_txt)
    if h_pts is None or h_w < 0.0:
        raise RuntimeError("no clear HOME verification circuit from survey endpoint")
    return best[2], 5.0


if __name__ == "__main__":
    if TAG == "check":
        if CHECK_ALL:
            for y in range(0, 360, 10):
                print("=== PATH_KIND=%s yaw=%3d deg ===" % (PATH, y), flush=True)
                checked_path(-0.39, 0.08, math.radians(y))
        else:
            checked_path(-0.39, 0.08, math.radians(CHECK_YAW))
        sys.exit(0)
    main()
