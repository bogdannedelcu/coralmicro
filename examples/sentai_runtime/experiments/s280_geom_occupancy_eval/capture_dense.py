#!/usr/bin/env python3
"""EXP-s280 step 7: dense capture for the pure-3D work (debug mission, USB allowed).

Records, while the drone flies a slow pattern over the crowded plaza:
  * board side (USB REPL): every sample = board tick, the pose the board itself
    holds (sentai.link.pose(), the one GeomTask uses), and the 80x60 grey
    frames of cam0 and cam1 with their sequence numbers;
  * host side: AirSim ground-truth kinematics at ~30 Hz with host time, and
    bottom/front Scene + DepthPlanar at every stop (offline audit only, never
    sent to the board).
Output: dense_<tag>.npz + dense_<tag>_gt_<k>.npz in this folder.

Usage: capture_dense.py <tag> [alt_m]      (rig up, pre-flight checks passed)
"""
import binascii, json, math, os, subprocess, sys, threading, time
import numpy as np

SCR = "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch"
sys.path.insert(0, SCR)
import sentai_repl as SR                      # noqa: E402
import run_robustness_suite as RS             # noqa: E402
from usb_debug_3d_xray import MavPX4          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = sys.argv[1] if len(sys.argv) > 1 else "run"
ALT = float(sys.argv[2]) if len(sys.argv) > 2 else 7.5
PATTERN = sys.argv[3] if len(sys.argv) > 3 else "square"
GEOM = len(sys.argv) > 4 and sys.argv[4] == "geom"   # also run the on-board GeomTask and dump its 0.5 m cells
SPEED = 0.5                                   # m/s carrot speed
PYC = "/home/bogdan/work/unreal/Colosseum/PythonClient"
VPY = "/home/bogdan/.colosseum_venv/bin/python"

GT_POLL = r'''
import json, sys, time, colosseum as airsim
c = airsim.MultirotorClient(); c.confirmConnection()
f = open(sys.argv[1], "w")
while True:
    k = c.simGetGroundTruthKinematics(); p, q, v = k.position, k.orientation, k.linear_velocity
    f.write(json.dumps([time.time(), p.x_val, p.y_val, p.z_val, q.w_val, q.x_val, q.y_val, q.z_val,
                        v.x_val, v.y_val, v.z_val]) + "\n"); f.flush()
    time.sleep(0.02)
'''

GT_SNAP = r'''
import sys, time, numpy as np, colosseum as airsim
c = airsim.MultirotorClient(); c.confirmConnection()
t = time.time(); gt = c.simGetGroundTruthKinematics()
rs = c.simGetImages([airsim.ImageRequest("bottom_center", airsim.ImageType.Scene, False, False),
                     airsim.ImageRequest("bottom_center", airsim.ImageType.DepthPlanar, True, False),
                     airsim.ImageRequest("front_center", airsim.ImageType.Scene, False, False),
                     airsim.ImageRequest("front_center", airsim.ImageType.DepthPlanar, True, False)])
cb, cf = c.simGetCameraInfo("bottom_center"), c.simGetCameraInfo("front_center")
rgb = lambda r: np.frombuffer(r.image_data_uint8, dtype=np.uint8).reshape(r.height, r.width, 3)[:, :, ::-1].copy()
dep = lambda r: np.array(r.image_data_float, dtype=np.float32).reshape(r.height, r.width)
ql = lambda q: [q.w_val, q.x_val, q.y_val, q.z_val]; pl = lambda p: [p.x_val, p.y_val, p.z_val]
np.savez_compressed(sys.argv[1], t=t, bot_rgb=rgb(rs[0]), bot_dep=dep(rs[1]), frt_rgb=rgb(rs[2]), frt_dep=dep(rs[3]),
    bot_fov=cb.fov, frt_fov=cf.fov, bot_pos=pl(cb.pose.position), bot_q=ql(cb.pose.orientation),
    frt_pos=pl(cf.pose.position), frt_q=ql(cf.pose.orientation), gt_pos=pl(gt.position), gt_q=ql(gt.orientation))
print("GT", [round(v, 2) for v in pl(gt.position)])
'''

import os
NOTPU = os.environ.get("NOTPU", "0") == "1"
BOARD_INIT = [
    "import sentai",
    "from sen_link import MODEL_YUV",
    "sentai.pipeline.stop() if sentai.pipeline.running() else None", "sentai.pipeline.prep_stop()",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    # NOTPU=1: frames are prepared without loading a model or running inference (pipeline.prep_start),
    # which keeps the Edge TPU USB path out of the map experiments.
    "pass" if NOTPU else "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    ("print('PREP_START', sentai.pipeline.prep_start())" if NOTPU else "sentai.pipeline.start(0.30)") + "; sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
    "sentai.rtos.sleep_ms(600); print('PIPE_OK', sentai.pipeline.stats())",
]
BOARD_CAP = (
    "def _cap(n):\n"
    "    for i in range(n):\n"
    "        p=sentai.link.pose(); t=sentai.rtos.ticks_ms(); a0=sentai.flow.gray_snap(0,1); a1=sentai.flow.gray_snap(1,1)\n"
    "        if not (a0 and a1 and a0[0] and a1[0]): continue\n"
    "        print('D|%d|%s|%d|%d|%s|%s' % (t, ','.join('%.4f' % v for v in p[:13]), a0[1], a1[1], "
    "''.join(['%02x' % b for b in a0[0]]), ''.join(['%02x' % b for b in a1[0]])))\n"
)


def env():
    e = os.environ.copy(); e["PYTHONPATH"] = PYC
    return e


def snap(k):
    path = f"{HERE}/dense_{TAG}_gt_{k}.npz"
    out = subprocess.check_output([VPY, "-c", GT_SNAP, path], env=env(), text=True, timeout=40)
    print("  [snap", k, "]", out.strip().splitlines()[-1], flush=True)


def carrot(px4, pts, alt, yaw_deg, stop_evt, log):
    """Offboard position carrot at SPEED m/s through pts (local NED x,y); logs legs with host time."""
    st = RS.get_state()["telem"]
    z_tgt = (st["z"] + st["alt_rel"]) - alt
    yaw = math.radians(yaw_deg)
    x, y = st["x"], st["y"]
    for _ in range(12):
        px4.sp_ned(x, y, z_tgt, yaw); time.sleep(0.05)
    ok = False
    for attempt in range(6):                    # the mode command travels over the radio and can be lost
        px4.cmd_long(176, 1, 6, 0)             # OFFBOARD
        for _ in range(15):
            px4.sp_ned(x, y, z_tgt, yaw); time.sleep(0.08)
        if RS.get_state()["telem"].get("mode") == "OFFBOARD": ok = True; break
    print("  [carrot] OFFBOARD", "engaged" if ok else "NOT engaged -> pattern skipped", flush=True)
    if not ok: return
    for k, (tx, ty, talt) in enumerate(pts):
        zt = (st["z"] + st["alt_rel"]) - talt
        d = math.hypot(tx - x, ty - y); dz = zt - z_tgt
        n = max(1, int(max(d, abs(dz)) / SPEED / 0.08))
        log.append((time.time(), "leg_start", k, tx, ty, talt))
        for i in range(1, n + 1):
            if stop_evt.is_set(): return
            px4.sp_ned(x + (tx - x) * i / n, y + (ty - y) * i / n, z_tgt + dz * i / n, yaw); time.sleep(0.08)
        x, y, z_tgt = tx, ty, zt
        for _ in range(25):                    # 2 s settle, keep streaming
            px4.sp_ned(x, y, z_tgt, yaw); time.sleep(0.08)
        log.append((time.time(), "leg_end", k, tx, ty, talt))
        t = threading.Thread(target=snap, args=(k,)); t.start()
        while t.is_alive():
            px4.sp_ned(x, y, z_tgt, yaw); time.sleep(0.08)
    px4.cmd_long(176, 1, 4, 3)                 # AUTO.LOITER


def save(recs, log):
    if not recs: return
    np.savez_compressed(f"{HERE}/dense_{TAG}.npz",
                        t_host=np.array([x[0] for x in recs]), t_board=np.array([x[1] for x in recs]),
                        pose=np.array([x[2] for x in recs], np.float32),
                        seq0=np.array([x[3] for x in recs]), seq1=np.array([x[4] for x in recs]),
                        c0=np.stack([x[5] for x in recs]), c1=np.stack([x[6] for x in recs]),
                        legs=json.dumps(log))


def main():
    px4 = MavPX4()
    import glob
    ports = glob.glob('/dev/serial/by-id/*SentAI*')
    r = SR.SentaiREPL(ports[0]) if ports else SR.SentaiREPL()
    gt_path = f"{HERE}/dense_{TAG}_gtpoll.jsonl"
    poll = subprocess.Popen([VPY, "-c", GT_POLL, gt_path], env=env())
    stop_evt = threading.Event(); landed = threading.Event(); log = []
    recs = []
    try:
        for line in BOARD_INIT:
            out = r.run(line, wait=10.0)
            for l in out.splitlines():
                if any(s in l for s in ("INIT45", "PIPE_OK", "Traceback", "Error")):
                    print("  [58eb]", l.strip(), flush=True)
        r.run(BOARD_CAP, wait=2.0)
        if GEOM:
            print("  [58eb geom]", r.run("print(sentai.version()); sentai.geom.stop(); sentai.geom.clear(); print('GEOM_START', sentai.geom.start(3))", wait=3.0).strip().splitlines()[-2:], flush=True)
        print("  [58eb pose]", r.run("print(sentai.link.pose()[:13])", wait=2.0).strip().splitlines()[-1], flush=True)

        def flight():                       # whole flight in one thread so that recording covers all of it
            px4.fly_to(-2.0, -5.0, 10.0, yaw_deg=0.0, hold_s=0.4)
            log.append((time.time(), "takeoff_done", -1, -2.0, -5.0, 10.0)); snap(90)
            if PATTERN == "zebra":      # plaza with people (x > -8) and the zebra crossing south of it (x -8 .. -14)
                x0, y0 = -3.0, -6.0
                px4.fly_to(x0, y0, ALT, yaw_deg=0.0, hold_s=0.8)
                pts = [(-8.0, y0, ALT), (-13.0, y0, ALT), (-13.0, y0 + 2.5, ALT), (-8.0, y0 + 2.5, ALT), (x0, y0 + 2.5, ALT), (x0, y0, ALT)]
            else:
                px4.fly_to(-2.0, -5.0, ALT, yaw_deg=0.0, hold_s=0.8)
                x0, y0 = -2.0, -5.0
                pts = [(x0 - 4.0, y0, ALT), (x0 - 4.0, y0 + 4.0, ALT), (x0, y0 + 4.0, ALT), (x0, y0, ALT),
                       (x0, y0, ALT + 5.0), (x0, y0, ALT - 2.5), (x0, y0, ALT)]
            carrot(px4, pts, ALT, 0.0, stop_evt, log)
            px4.fly_to(0.0, -6.0, 8.0, yaw_deg=0.0, hold_s=0.5)
            log.append((time.time(), "pre_land", -1, 0.0, -6.0, 8.0)); snap(91)
            px4.land()
            landed.set()
        fl = threading.Thread(target=flight); fl.start()

        r.ser.reset_input_buffer()
        r.ser.write(b"_cap(100000)\r\n")
        buf = b""
        while fl.is_alive():
            chunk = r.ser.read(65536)
            if not chunk: continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if not line.startswith(b"D|"): continue
                th = time.time()
                f = line.strip().split(b"|")
                if len(f) != 7 or len(f[5]) != 9600 or len(f[6]) != 9600: continue
                recs.append((th, int(f[1]), [float(v) for v in f[2].split(b",")], int(f[3]), int(f[4]),
                             np.frombuffer(binascii.unhexlify(f[5]), np.uint8).reshape(60, 80),
                             np.frombuffer(binascii.unhexlify(f[6]), np.uint8).reshape(60, 80)))
                if len(recs) % 50 == 0:
                    p = recs[-1][2]
                    print(f"  samples={len(recs)} board x={p[1]:.2f} y={p[2]:.2f} agl={p[12]:.2f} pitch={math.degrees(p[8]):+.1f}", flush=True)
        r.ser.write(b"\x03"); time.sleep(0.3)
        if GEOM:
            r.ser.reset_input_buffer()
            st = r.run("print('GEOM_STATUS', sentai.geom.status()); print('GEOM_STATS', sentai.geom.stats()); sentai.geom.stop()", wait=3.0)
            cells = []
            for _ in range(80):                  # bounded: 80 x 64 cells > table capacity
                out = r.run("_h,_f=sentai.geom.pop_land(64,64); print('LAND|'+';'.join('%d,%d' % (c[0],c[1]) for c in _h)+'|'+';'.join('%d,%d' % (c[0],c[1]) for c in _f))", wait=2.0)
                ln = [l for l in out.splitlines() if l.startswith("LAND|")]
                if not ln: break
                h, f = ln[-1].strip().split("|")[1:3]
                if not h and not f: break
                cells += [(int(a), int(b), 1) for a, b in (c.split(",") for c in h.split(";") if c)]
                cells += [(int(a), int(b), 2) for a, b in (c.split(",") for c in f.split(";") if c)]
            np.save(f"{HERE}/dense_{TAG}_board_cells.npy", np.array(cells, dtype=np.int32).reshape(-1, 3))
            print("  [58eb]", [l.strip() for l in st.splitlines() if "GEOM_" in l], "board cells:", len(cells), flush=True)
    finally:
        stop_evt.set()
        save(recs, log)                         # first: keep what was recorded, whatever happens next
        poll.terminate()
        try:
            if not landed.is_set():             # the flight thread did not finish: bring the drone down here
                px4.fly_to(0.0, -6.0, 8.0, yaw_deg=0.0, hold_s=0.5)
                px4.land()
        finally:
            try: r.reset_board()
            finally: r.close()
    print(f"SAVED dense_{TAG}.npz samples={len(recs)}", flush=True)


if __name__ == "__main__":
    main()
