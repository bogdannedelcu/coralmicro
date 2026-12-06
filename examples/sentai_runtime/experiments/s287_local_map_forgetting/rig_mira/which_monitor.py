#!/usr/bin/env python3
"""EXP-s287: which board camera looks at which monitor, and the lens focal length under both distance
assignments.  The ChArUco target is shown on ONE monitor at a time (the other half mid-grey); a camera that
detects corners is looking at that monitor.  Uses the functions of charuco_calibrate_rig.py (copy in this
folder).  Unreal must be stopped.  The board's /main.py is restarted at the end and the USB port closed.
Usage: PYTHONPATH=pyserial_only ~/.venv/bin/python3 which_monitor.py"""
import os, subprocess, time
import cv2, numpy as np, serial
import charuco_calibrate_rig as C
xauth = subprocess.check_output("ls /run/user/1000/.mutter-Xwaylandauth.* | head -n 1", shell=True).decode().strip()
os.environ["DISPLAY"] = ":0"; os.environ["XAUTHORITY"] = xauth
board, dual = C.make_charuco_board(); half = dual.shape[1] // 2
ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0.2); time.sleep(0.25)
for _ in range(4):
    ser.write(b"\x03\r\n"); time.sleep(0.2)
    if b">>> " in ser.read(ser.in_waiting or 1): break
ser.read(ser.in_waiting)
print(C.repl_cmd(ser, "import sentai; sentai.pipeline.stop() if sentai.pipeline.running() else None; sentai.flow.stop(); print('CAM', sentai.camera.init(1, 30))", timeout=6.0).strip()[-40:], flush=True)
win = "SentAI_which_monitor"
try:
    cv2.namedWindow(win, cv2.WINDOW_NORMAL); cv2.moveWindow(win, 0, 0); cv2.resizeWindow(win, 2160, 1920)
    first = True
    for side, name in ((0, "LEFT monitor (x 0..1079, shows the nadir view in flight)"), (1, "RIGHT monitor (x 1080..2159, shows the forward view in flight)")):
        img = np.full_like(dual, 110); img[:, side * half:(side + 1) * half] = dual[:, side * half:(side + 1) * half]
        cv2.imshow(win, img); cv2.waitKey(50)
        if first: C.set_dual_monitor_fullscreen(win, xauth); first = False
        for _ in range(10): cv2.imshow(win, img); cv2.waitKey(40)
        time.sleep(1.0)
        for cam in (0, 1):
            im = C.grab_full_vga_jpeg(ser, cam, quality=75); n = 0
            if im is not None:
                cv2.imwrite("which_%s_cam%d.jpg" % ("left" if side == 0 else "right", cam), im)
                r = C.detect_charuco_any_orient(im, board); n = int(r[0])
            print("pattern on %s: board cam%d detects %d corners" % (name, cam, n), flush=True)
finally:
    cv2.destroyAllWindows(); cv2.waitKey(50)
    ser.write(b'exec(sentai.fs.read_str("/main.py"))\r\n'); ser.flush(); time.sleep(0.3); ser.close()
    print("board /main.py restarted, USB closed", flush=True)
