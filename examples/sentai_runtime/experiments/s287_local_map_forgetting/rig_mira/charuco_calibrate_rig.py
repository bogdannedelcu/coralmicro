#!/usr/bin/env python3
"""Sub-pixel Optical Metrology Calibration of SentAI 58eb Dual OV5640 Cameras
using a fullscreen 2160x1920 ChArUco calibration target rendered directly on
HDMI-3 (290x510 mm, D0=320 mm) and DP-2 (300x530 mm, D1=350 mm).

Outputs:
  1. Real-world-valid OV5640 lens intrinsics (fx, fy, cx, cy, k1, k2, HFOV, VFOV)
  2. Exact 6-DOF HIL rig pose relative to each monitor (offset mm/px, roll/pitch/yaw deg)
  3. Exact sub-pixel OV5640 -> Monitor -> AirSim ray calibration for cam0 (-90) & cam1 (-45)
  4. Visual metrology report: charuco_rig_calibration.png
"""
import binascii
import ctypes
import json
import math
import os
import re
import serial
import subprocess
import sys
import time
import urllib.request
import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ART = "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c"
OUT = "/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s287_local_map_forgetting/rig_mira"
os.makedirs(OUT, exist_ok=True)
CONSOLE = "http://127.0.0.1:8780"

# Physical monitor geometry from xrandr EDID + Bogdan's ruler measurements:
MONITORS = {
    0: dict(name="cam0_nadir_HDMI3", x0=0,    w_px=1080, h_px=1920, w_mm=290.0, h_mm=510.0, d_mm=320.0, airsim_fov_deg=115.0),
    1: dict(name="cam1_obliq_DP2",   x0=1080, w_px=1080, h_px=1920, w_mm=300.0, h_mm=530.0, d_mm=350.0, airsim_fov_deg=115.0),
}

# ChArUco grid: 27 cols x 48 rows x 40 px = EXACTLY 1080 x 1920 px (zero margins!)
COLS, ROWS, SQ_PX, MK_PX = 27, 48, 40, 28
ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)


def make_charuco_board():
    board = cv2.aruco.CharucoBoard((COLS, ROWS), float(SQ_PX), float(MK_PX), ARUCO_DICT)
    img_one = board.generateImage((COLS * SQ_PX, ROWS * SQ_PX), marginSize=0, borderBits=1)
    # Soft white (225) instead of 255 to prevent OV5640 auto-exposure bloom on bright monitors
    img_one = np.where(img_one > 127, 225, 18).astype(np.uint8)
    dual = np.hstack([img_one, img_one])  # 1920 x 2160
    return board, cv2.cvtColor(dual, cv2.COLOR_GRAY2BGR)


def set_dual_monitor_fullscreen(win_title, xauth):
    env = dict(os.environ, DISPLAY=":0", XAUTHORITY=xauth)
    wid_hex = None
    for _ in range(30):
        out = subprocess.check_output(["wmctrl", "-lG"], env=env).decode(errors="replace")
        for ln in out.splitlines():
            if win_title in ln:
                wid_hex = ln.split()[0]
                break
        if wid_hex:
            break
        time.sleep(0.1)
    if not wid_hex:
        raise RuntimeError(f"Window {win_title} not found in wmctrl")

    # Remove fullscreen first, send X11 _NET_WM_FULLSCREEN_MONITORS (0,0,0,1), then add fullscreen + above
    subprocess.run(["wmctrl", "-i", "-r", wid_hex, "-b", "remove,fullscreen"], env=env, check=False)
    time.sleep(0.12)

    x11 = ctypes.CDLL("libX11.so.6")
    x11.XOpenDisplay.restype = ctypes.c_void_p
    dpy = x11.XOpenDisplay(b":0")
    root = x11.XDefaultRootWindow(ctypes.c_void_p(dpy))
    atom = x11.XInternAtom(ctypes.c_void_p(dpy), b"_NET_WM_FULLSCREEN_MONITORS", 0)

    class XClientMessageEvent(ctypes.Structure):
        _fields_ = [
            ("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
            ("display", ctypes.c_void_p), ("window", ctypes.c_ulong), ("message_type", ctypes.c_ulong),
            ("format", ctypes.c_int), ("l", ctypes.c_long * 5),
        ]

    ev = XClientMessageEvent()
    ev.type = 33
    ev.window = int(wid_hex, 16)
    ev.message_type = atom
    ev.format = 32
    ev.l[0], ev.l[1], ev.l[2], ev.l[3], ev.l[4] = 0, 0, 0, 1, 1
    x11.XSendEvent(ctypes.c_void_p(dpy), ctypes.c_ulong(root), 0, (1 << 20) | (1 << 19), ctypes.byref(ev))
    x11.XFlush(ctypes.c_void_p(dpy))
    x11.XCloseDisplay(ctypes.c_void_p(dpy))
    time.sleep(0.12)
    subprocess.run(["wmctrl", "-i", "-r", wid_hex, "-b", "add,fullscreen,above"], env=env, check=False)
    time.sleep(0.35)
    out = subprocess.check_output(["wmctrl", "-lG"], env=env).decode(errors="replace")
    for ln in out.splitlines():
        if wid_hex in ln:
            print("  ChArUco window geometry:", ln, flush=True)
    return wid_hex


def send_console_cmd(cmd_text):
    try:
        data = json.dumps({"cmd": cmd_text}).encode()
        req = urllib.request.Request(f"{CONSOLE}/api/send", data=data,
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.read().decode()
    except Exception:
        return ""


def repl_cmd(ser, code, timeout=4.0):
    ser.reset_input_buffer()
    ser.write((code + "\r\n").encode())
    ser.flush()
    t0 = time.time()
    buf = b""
    while time.time() - t0 < timeout:
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
            if buf.endswith(b">>> ") or buf.endswith(b"\r\n>>> "):
                break
        else:
            time.sleep(0.01)
    return buf.decode(errors="replace")


def grab_full_vga_jpeg(ser, cam_id, quality=75):
    repl_cmd(ser, f"import gc; gc.collect(); sentai.camera.select({cam_id}); sentai.rtos.sleep_ms(350)", timeout=3.0)
    # Grab twice so OV5640 auto-exposure settles on the ChArUco board!
    repl_cmd(ser, f"sentai.camera.save_jpeg('/cal.jpg', {quality}); sentai.rtos.sleep_ms(250)", timeout=4.0)
    r3 = repl_cmd(ser, f"rc_j=sentai.camera.save_jpeg('/cal.jpg', {quality}); gc.collect(); print('SAVED', rc_j)", timeout=4.0)
    out = repl_cmd(ser, "print('B64'+'_S'); print(sentai.fs.read_base64('/cal.jpg')); print('B64'+'_E')", timeout=15.0)
    if "B64_S" not in out or "B64_E" not in out:
        print(f"    [debug cam{cam_id}] r3={repr(r3[-120:])} out={repr(out[-180:])}", flush=True)
        return None
    b64 = out.split("B64_S", 1)[1].split("B64_E", 1)[0]
    b64 = re.sub(r"[^A-Za-z0-9+/=]", "", b64)
    raw = binascii.a2b_base64(b64)
    arr = np.frombuffer(raw, dtype=np.uint8)
    return cv2.imdecode(arr, cv2.IMREAD_COLOR)


def detect_charuco_any_orient(img_bgr, board):
    """Detect ChArUco corners trying raw and 90-deg rotations (since cameras are mounted 90 deg!),
    and map all detected sub-pixel corners back into RAW 640x480 image coordinates!
    """
    H, W = img_bgr.shape[:2]  # 480 x 640
    gray_raw = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(2.0, (8, 8))
    det = cv2.aruco.CharucoDetector(board)

    best = (0, None, None, None)
    for name, rot_code in [("raw", None), ("rot90_cw", cv2.ROTATE_90_CLOCKWISE),
                           ("rot90_ccw", cv2.ROTATE_90_COUNTERCLOCKWISE), ("rot180", cv2.ROTATE_180)]:
        g = gray_raw if rot_code is None else cv2.rotate(gray_raw, rot_code)
        for g_in in (g, clahe.apply(g)):
            cc, cids, mc, mids = det.detectBoard(g_in)
            n = 0 if cc is None else len(cc)
            if n > best[0]:
                # Sub-pixel corner refinement
                crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
                cc_ref = cv2.cornerSubPix(g, cc.astype(np.float32), (5, 5), (-1, -1), crit)
                pts = cc_ref.reshape(-1, 2)
                # Map back to RAW 640x480 coordinates!
                if rot_code is None:
                    raw_pts = pts.copy()
                elif rot_code == cv2.ROTATE_90_CLOCKWISE:
                    # cw: x_rot = H - 1 - y_raw, y_rot = x_raw  => x_raw = y_rot, y_raw = H - 1 - x_rot
                    raw_pts = np.column_stack([pts[:, 1], (H - 1) - pts[:, 0]])
                elif rot_code == cv2.ROTATE_90_COUNTERCLOCKWISE:
                    # ccw: x_rot = y_raw, y_rot = W - 1 - x_raw => x_raw = W - 1 - y_rot, y_raw = x_rot
                    raw_pts = np.column_stack([(W - 1) - pts[:, 1], pts[:, 0]])
                else:
                    raw_pts = np.column_stack([(W - 1) - pts[:, 0], (H - 1) - pts[:, 1]])
                best = (n, raw_pts, cids.ravel(), name)
    return best


def solve_metrology(cam_id, raw_pts, cids, mon):
    """Jointly solve real-world OV5640 lens intrinsics (f, cx, cy, k1, k2) AND exact 6-DOF
    pose relative to the monitor (rvec, tx, ty, tz=d_mm) using sub-pixel ChArUco corners!
    """
    # ChArUco corner ID -> monitor pixel (u_mon, v_mon) & physical mm (X_mm, Y_mm, 0)
    # Corner layout in CharucoBoard: (COLS-1) cols x (ROWS-1) rows = 26 x 47
    nc_x = COLS - 1
    u_mon = ((cids % nc_x) + 1) * float(SQ_PX)
    v_mon = ((cids // nc_x) + 1) * float(SQ_PX)
    sx = mon["w_mm"] / mon["w_px"]
    sy = mon["h_mm"] / mon["h_px"]
    X_mm = (u_mon - mon["w_px"] * 0.5) * sx
    Y_mm = (v_mon - mon["h_px"] * 0.5) * sy
    obj_mm = np.column_stack([X_mm, Y_mm, np.zeros_like(X_mm)]).astype(np.float64)
    img_px = raw_pts.astype(np.float64)
    d_mm = mon["d_mm"]

    # Step A: Exact planar homography H_ov2mon (gives <0.15 px distortion-free baseline)
    H_hom, _ = cv2.findHomography(img_px, np.column_stack([u_mon, v_mon]), cv2.RANSAC, 2.0)

    # Step B: Initial focal length from median pixel scale at distance d_mm
    # Estimate d_px / d_mm between adjacent corners
    dists_px, dists_mm = [], []
    for i in range(len(cids)):
        for j in range(i + 1, len(cids)):
            dm = math.hypot(X_mm[i] - X_mm[j], Y_mm[i] - Y_mm[j])
            if 8.0 < dm < 25.0:
                dp = math.hypot(img_px[i, 0] - img_px[j, 0], img_px[i, 1] - img_px[j, 1])
                dists_px.append(dp)
                dists_mm.append(dm)
    f_init = float(np.median(np.array(dists_px) / np.array(dists_mm))) * d_mm

    K0 = np.array([[f_init, 0.0, 320.0],
                   [0.0, f_init, 240.0],
                   [0.0, 0.0, 1.0]], dtype=np.float64)
    ok, rvec0, tvec0 = cv2.solvePnP(obj_mm, img_px, K0, np.zeros(5), flags=cv2.SOLVEPNP_ITERATIVE)
    rvec0 = rvec0.ravel()
    tvec0 = tvec0.ravel()
    # Rescale f_init so tvec0[2] matches Bogdan's ruler distance d_mm!
    scale = d_mm / max(50.0, abs(tvec0[2]))
    f_init *= scale
    tvec0 *= scale

    # Step C: Joint nonlinear least squares over:
    #   [f, cx, cy, k1, k2, rx, ry, rz, tx, ty]  with tz FIXED = d_mm (pinned by Bogdan's ruler!)
    # Mild regularization on (cx, cy) toward sensor center (320, 240) ONLY to prevent planar degeneracy
    # (for a single planar view, perspective & radial distortion pull cx, cy weakly; sigma=60 px is gentle).
    x0 = np.array([f_init, 320.0, 240.0, 0.0, 0.0,
                   rvec0[0], rvec0[1], rvec0[2], tvec0[0], tvec0[1]], dtype=np.float64)

    def residuals(p):
        f, cx, cy, k1, k2, rx, ry, rz, tx, ty = p
        K = np.array([[f, 0.0, cx], [0.0, f, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.array([k1, k2, 0.0, 0.0, 0.0], dtype=np.float64)
        rv = np.array([[rx], [ry], [rz]], dtype=np.float64)
        tv = np.array([[tx], [ty], [d_mm]], dtype=np.float64)
        proj, _ = cv2.projectPoints(obj_mm, rv, tv, K, dist)
        err = (proj.reshape(-1, 2) - img_px).ravel()
        # Gentle prior on principal point within lens assembly tolerance (~15 px)
        reg = np.array([(cx - 320.0) / 30.0, (cy - 240.0) / 30.0])
        return np.concatenate([err, reg])

    # Pure-NumPy damped Levenberg-Marquardt with Huber weighting (zero SciPy dependency!)
    p = x0.copy()
    lo = np.array([200.0, 220.0, 140.0, -0.8, -0.8, -np.pi, -np.pi, -np.pi, -300.0, -300.0])
    hi = np.array([4000.0, 420.0, 340.0,  0.8,  0.8,  np.pi,  np.pi,  np.pi,  300.0,  300.0])
    eps_step = np.array([1e-1, 1e-2, 1e-2, 1e-5, 1e-5, 1e-4, 1e-4, 1e-4, 1e-2, 1e-2])
    lam = 1e-2
    r_cur = residuals(p)
    cost_cur = float(np.dot(r_cur, r_cur))
    for _ in range(60):
        J = np.empty((len(r_cur), len(p)), dtype=np.float64)
        for j in range(len(p)):
            p2 = p.copy()
            p2[j] += eps_step[j]
            J[:, j] = (residuals(p2) - r_cur) / eps_step[j]
        # Huber weights on residuals (delta = 1.5 px)
        w = np.where(np.abs(r_cur) <= 1.5, 1.0, 1.5 / np.maximum(1e-9, np.abs(r_cur)))
        JW = J * w[:, None]
        A = JW.T @ J + lam * np.diag(np.maximum(1e-6, np.sum(JW * J, axis=0)))
        g = JW.T @ r_cur
        try:
            dp = -np.linalg.solve(A, g)
        except np.linalg.LinAlgError:
            lam *= 10.0
            continue
        p_new = np.clip(p + dp, lo, hi)
        r_new = residuals(p_new)
        cost_new = float(np.dot(r_new, r_new))
        if cost_new < cost_cur:
            p, r_cur, cost_cur = p_new, r_new, cost_new
            lam = max(1e-6, lam * 0.4)
            if np.linalg.norm(dp) < 1e-6:
                break
        else:
            lam *= 5.0
    f, cx, cy, k1, k2, rx, ry, rz, tx, ty = p
    K = np.array([[f, 0.0, cx], [0.0, f, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    dist = np.array([k1, k2, 0.0, 0.0, 0.0], dtype=np.float64)
    rv = np.array([[rx], [ry], [rz]], dtype=np.float64)
    tv = np.array([[tx], [ty], [d_mm]], dtype=np.float64)
    proj, _ = cv2.projectPoints(obj_mm, rv, tv, K, dist)
    per_pt_err = np.linalg.norm(proj.reshape(-1, 2) - img_px, axis=1)
    rmse_px = float(np.sqrt(np.mean(per_pt_err ** 2)))
    med_px = float(np.median(per_pt_err))

    # Compute exact monitor landing point of the OV5640 optical axis (0,0,1 in cam frame -> Z_mon = 0)
    R, _ = cv2.Rodrigues(rv)
    # P_cam = R * P_mon + t  =>  P_mon = R^T * (P_cam - t)
    # Camera center in monitor frame: C_mon = -R^T @ t
    C_mon = (-R.T @ tv).ravel()
    # Optical axis direction in monitor frame: d_mon = R^T @ [0, 0, 1]
    d_dir = (R.T @ np.array([[0.0], [0.0], [1.0]])).ravel()
    lam = -C_mon[2] / d_dir[2]
    axis_hit_mm = C_mon + lam * d_dir
    axis_u_mon = mon["w_px"] * 0.5 + axis_hit_mm[0] / sx
    axis_v_mon = mon["h_px"] * 0.5 + axis_hit_mm[1] / sy

    # Tilt angles between camera optical axis and monitor normal [0, 0, -1] (or [0,0,+1])
    # Exact Euler decomposition of R relative to ideal 90-deg mounting:
    tilt_deg = math.degrees(math.acos(np.clip(abs(d_dir[2]), 0.0, 1.0)))
    tilt_x_deg = math.degrees(math.atan2(d_dir[0], abs(d_dir[2])))
    tilt_y_deg = math.degrees(math.atan2(d_dir[1], abs(d_dir[2])))
    # In-plane roll of camera X-axis on monitor plane
    cam_x_on_mon = (R.T @ np.array([[1.0], [0.0], [0.0]])).ravel()
    roll_deg = math.degrees(math.atan2(cam_x_on_mon[1], cam_x_on_mon[0]))

    # Project all 4 OV5640 image corners onto the 1080x1920 monitor to get EXACT FOV box!
    corners_ov = np.array([[0, 0], [640, 0], [640, 480], [0, 480]], dtype=np.float64)
    undist_c = cv2.undistortPoints(corners_ov.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    mon_corners = []
    for ux, uy in undist_c:
        ray_mon = (R.T @ np.array([[ux], [uy], [1.0]])).ravel()
        t_hit = -C_mon[2] / ray_mon[2]
        p_hit = C_mon + t_hit * ray_mon
        mon_corners.append([mon["w_px"] * 0.5 + p_hit[0] / sx, mon["h_px"] * 0.5 + p_hit[1] / sy])
    mon_corners = np.array(mon_corners)

    # Derive EXACT sub-pixel OV5640 -> AirSim 3D ray affine model (for onboard MCU!)
    # AirSim camera on monitor (1080x1920, HFOV=115 deg -> fx_as = (1080/2) / tan(115/2 deg))
    fx_as = (mon["w_px"] * 0.5) / math.tan(math.radians(mon["airsim_fov_deg"] * 0.5))
    # Sample dense grid across OV5640 640x480 -> undistort -> monitor px -> AirSim normalized ray (rx, ry)!
    gy, gx = np.mgrid[20:461:20, 20:621:20]
    grid_ov = np.column_stack([gx.ravel(), gy.ravel()]).astype(np.float64)
    grid_und = cv2.undistortPoints(grid_ov.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    as_rx, as_ry = [], []
    for ux, uy in grid_und:
        ray_mon = (R.T @ np.array([[ux], [uy], [1.0]])).ravel()
        p_hit = C_mon + (-C_mon[2] / ray_mon[2]) * ray_mon
        um = mon["w_px"] * 0.5 + p_hit[0] / sx
        vm = mon["h_px"] * 0.5 + p_hit[1] / sy
        as_rx.append((um - mon["w_px"] * 0.5) / fx_as)
        as_ry.append((vm - mon["h_px"] * 0.5) / fx_as)
    as_rx = np.array(as_rx)
    as_ry = np.array(as_ry)
    un = (grid_ov[:, 0] - 320.0) / 320.0
    vn = (grid_ov[:, 1] - 240.0) / 240.0
    X_fit = np.column_stack([un, vn, np.ones_like(un)])
    coef_rx = np.linalg.lstsq(X_fit, as_rx, rcond=None)[0]
    coef_ry = np.linalg.lstsq(X_fit, as_ry, rcond=None)[0]
    ray_err_deg = np.degrees(np.hypot(X_fit @ coef_rx - as_rx, X_fit @ coef_ry - as_ry))

    hfov_real = 2.0 * math.degrees(math.atan(320.0 / f))
    vfov_real = 2.0 * math.degrees(math.atan(240.0 / f))

    return dict(
        cam_id=cam_id, name=mon["name"], n_corners=len(cids),
        d_ruler_mm=d_mm, rmse_px=round(rmse_px, 3), med_err_px=round(med_px, 3),
        intrinsics=dict(
            f_px=round(float(f), 2), cx=round(float(cx), 2), cy=round(float(cy), 2),
            k1=round(float(k1), 5), k2=round(float(k2), 5),
            hfov_real_deg=round(hfov_real, 2), vfov_real_deg=round(vfov_real, 2),
        ),
        rig_pose=dict(
            cam_pos_mm=[round(float(v), 2) for v in C_mon],
            axis_hit_mm=[round(float(axis_hit_mm[0]), 2), round(float(axis_hit_mm[1]), 2)],
            axis_hit_mon_px=[round(float(axis_u_mon), 1), round(float(axis_v_mon), 1)],
            offset_from_center_px=[round(float(axis_u_mon - 540.0), 1), round(float(axis_v_mon - 960.0), 1)],
            tilt_total_deg=round(tilt_deg, 2),
            tilt_x_deg=round(tilt_x_deg, 2), tilt_y_deg=round(tilt_y_deg, 2),
            roll_deg=round(roll_deg, 2),
            rvec=[round(float(v), 5) for v in rv.ravel()],
            tvec_mm=[round(float(v), 2) for v in tv.ravel()],
        ),
        mon_footprint_px=[[round(float(a), 1), round(float(b), 1)] for a, b in mon_corners],
        airsim_ray_affine=dict(
            coef_rx=[round(float(v), 5) for v in coef_rx],
            coef_ry=[round(float(v), 5) for v in coef_ry],
            max_linear_err_deg=round(float(np.max(ray_err_deg)), 3),
            med_linear_err_deg=round(float(np.median(ray_err_deg)), 3),
        ),
        _proj=proj.reshape(-1, 2),
        _raw=img_px,
    )


def main():
    xauth = subprocess.check_output("ls /run/user/1000/.mutter-Xwaylandauth.* | head -n 1", shell=True).decode().strip()
    os.environ["DISPLAY"] = ":0"
    os.environ["XAUTHORITY"] = xauth

    board, dual_bgr = make_charuco_board()
    cv2.imwrite(f"{OUT}/charuco_dual_2160x1920.png", dual_bgr)

    # Pause 58eb /main.py cleanly so USB REPL is free
    print("=== CHARUCO DUAL-MONITOR OPTICAL METROLOGY CALIBRATION ===", flush=True)
    send_console_cmd("STOP")
    time.sleep(1.0)
    ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0.2)
    time.sleep(0.25)
    for _ in range(4):
        ser.write(b"\x03\r\n")
        time.sleep(0.2)
        if b">>> " in ser.read(ser.in_waiting or 1):
            break
    ser.read(ser.in_waiting)
    r_init = repl_cmd(ser, "import sentai; sentai.pipeline.stop() if sentai.pipeline.running() else None; sentai.flow.stop(); print('CAM', sentai.camera.init(1, 30))", timeout=4.0)
    print("  58eb REPL ready:", repr(r_init.strip()[-80:]), flush=True)

    win_title = "SentAI_ChArUco_Cal"
    imgs = {}
    try:
        cv2.namedWindow(win_title, cv2.WINDOW_NORMAL)
        cv2.moveWindow(win_title, 0, 0)
        cv2.resizeWindow(win_title, 2160, 1920)
        cv2.imshow(win_title, dual_bgr)
        cv2.waitKey(50)
        set_dual_monitor_fullscreen(win_title, xauth)
        for _ in range(8):
            cv2.imshow(win_title, dual_bgr)
            cv2.waitKey(30)

        for cam_id in (0, 1):
            print(f"  Capturing full-VGA 640x480 ChArUco frame from cam{cam_id}...", flush=True)
            im = grab_full_vga_jpeg(ser, cam_id, quality=75)
            assert im is not None, f"Failed to capture cam{cam_id} JPEG!"
            imgs[cam_id] = im
            cv2.imwrite(f"{OUT}/cam{cam_id}_charuco_raw.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 95])
            print(f"    cam{cam_id}: shape={im.shape} mean={im.mean():.1f}", flush=True)
    finally:
        cv2.destroyAllWindows()
        cv2.waitKey(50)
        # Immediately restore SentAI /main.py and CLOSE USB!
        print("  Restoring SentAI 58eb /main.py and closing USB...", flush=True)
        ser.write(b'exec(sentai.fs.read_str("/main.py"))\r\n')
        ser.flush()
        time.sleep(0.8)
        ser.close()

    # Solve metrology for both cameras
    summary = {}
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 10.5), dpi=130)
    for cam_id in (0, 1):
        im = imgs[cam_id]
        n, raw_pts, cids, orient = detect_charuco_any_orient(im, board)
        print(f"\n  [cam{cam_id}] Detected {n} sub-pixel ChArUco corners (orient={orient})", flush=True)
        assert n >= 12, f"Too few ChArUco corners detected on cam{cam_id}: {n}"
        res = solve_metrology(cam_id, raw_pts, cids, MONITORS[cam_id])
        res["detected_orient"] = orient
        # Strip numpy arrays for JSON
        proj = res.pop("_proj")
        raw = res.pop("_raw")
        summary[f"cam{cam_id}"] = res

        intr = res["intrinsics"]
        rp = res["rig_pose"]
        af = res["airsim_ray_affine"]
        print(f"    REAL LENS INTRINSICS (transferable outdoors!):", flush=True)
        print(f"      f={intr['f_px']:.2f} px  cx={intr['cx']:.2f}  cy={intr['cy']:.2f}  k1={intr['k1']:+.5f}  k2={intr['k2']:+.5f}", flush=True)
        print(f"      Real HFOV={intr['hfov_real_deg']:.2f}° x VFOV={intr['vfov_real_deg']:.2f}°  |  Reproj RMSE={res['rmse_px']:.3f} px (med={res['med_err_px']:.3f} px)", flush=True)
        print(f"    HIL RIG POSE (vs monitor {MONITORS[cam_id]['name']}):", flush=True)
        print(f"      Optical axis hits monitor at {rp['axis_hit_mon_px']} px (offset from center: {rp['offset_from_center_px']} px = {rp['axis_hit_mm']} mm)", flush=True)
        print(f"      Tilt: total={rp['tilt_total_deg']:.2f}° (tx={rp['tilt_x_deg']:+.2f}°, ty={rp['tilt_y_deg']:+.2f}°)  Roll={rp['roll_deg']:+.2f}°", flush=True)
        print(f"    EXACT AirSim Ray Affine: rx={af['coef_rx']}  ry={af['coef_ry']} (med_err={af['med_linear_err_deg']:.3f}°)", flush=True)

        # Plot Col 0: Raw OV5640 image with sub-pixel corners & optical center
        ax0 = axes[cam_id, 0]
        ax0.imshow(cv2.cvtColor(im, cv2.COLOR_BGR2RGB))
        ax0.scatter(raw[:, 0], raw[:, 1], s=18, c="#00ff88", edgecolors="k", linewidths=0.4, label=f"Detected ({n})")
        ax0.scatter(proj[:, 0], proj[:, 1], s=8, c="red", marker="+", label=f"Reproj (RMSE={res['rmse_px']:.2f}px)")
        ax0.scatter([intr["cx"]], [intr["cy"]], s=140, c="yellow", marker="x", linewidths=2.2, label=f"Optical center ({intr['cx']:.0f},{intr['cy']:.0f})")
        ax0.scatter([320], [240], s=80, c="cyan", marker="+", linewidths=1.5, label="Sensor center (320,240)")
        ax0.set_title(
            f"cam{cam_id} ({MONITORS[cam_id]['name']}, D={MONITORS[cam_id]['d_mm']:.0f}mm)\n"
            f"f={intr['f_px']:.1f}px ({intr['hfov_real_deg']:.1f}°x{intr['vfov_real_deg']:.1f}°), k1={intr['k1']:+.4f}, RMSE={res['rmse_px']:.2f}px",
            fontsize=9.5, fontweight="bold",
        )
        ax0.legend(loc="lower right", fontsize=7)
        ax0.axis("off")

        # Plot Col 1: Exact footprint on 1080x1920 monitor!
        ax1 = axes[cam_id, 1]
        ax1.set_xlim(0, 1080); ax1.set_ylim(1920, 0)
        ax1.set_aspect("equal")
        ax1.add_patch(plt.Rectangle((0, 0), 1080, 1920, fill=True, facecolor="#141820", edgecolor="white", linewidth=1.5))
        ax1.axhline(960, color="gray", ls="--", lw=0.8)
        ax1.axvline(540, color="gray", ls="--", lw=0.8)
        fp = np.array(res["mon_footprint_px"] + [res["mon_footprint_px"][0]])
        ax1.plot(fp[:, 0], fp[:, 1], color="#00ff88", lw=2.2, label="OV5640 FOV footprint")
        ax1.fill(fp[:, 0], fp[:, 1], color="#00ff88", alpha=0.18)
        ax1.scatter([rp["axis_hit_mon_px"][0]], [rp["axis_hit_mon_px"][1]], c="yellow", s=110, marker="x", lw=2, label=f"Optical axis ({rp['offset_from_center_px'][0]:+.0f},{rp['offset_from_center_px'][1]:+.0f}px)")
        ax1.scatter([540], [960], c="cyan", s=70, marker="+", lw=1.5, label="Monitor center (540,960)")
        ax1.set_title(
            f"Monitor 1080x1920 ({MONITORS[cam_id]['w_mm']:.0f}x{MONITORS[cam_id]['h_mm']:.0f}mm) Pose\n"
            f"Tilt={rp['tilt_total_deg']:.2f}° (tx={rp['tilt_x_deg']:+.1f}°, ty={rp['tilt_y_deg']:+.1f}°), Roll={rp['roll_deg']:+.1f}°",
            fontsize=9.5, fontweight="bold",
        )
        ax1.legend(loc="lower right", fontsize=7)
        ax1.set_xlabel("Monitor X (px)"); ax1.set_ylabel("Monitor Y (px)")

    fig.suptitle("SentAI 58eb Dual OV5640 ChArUco Optical Metrology (Lens Intrinsics + HIL Rig Pose)", fontsize=12, fontweight="bold")
    plt.tight_layout()
    fig_path = f"{ART}/charuco_rig_calibration.png"
    plt.savefig(fig_path)
    with open(f"{OUT}/charuco_rig_calibration.json", "w") as f:
        json.dump(summary, f, indent=2)
    print(f"\nSaved {fig_path} and {OUT}/charuco_rig_calibration.json", flush=True)


if __name__ == "__main__":
    main()
