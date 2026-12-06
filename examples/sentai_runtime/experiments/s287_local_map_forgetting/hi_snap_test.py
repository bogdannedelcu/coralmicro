#!/usr/bin/env python3
"""EXP-s287: check the 320x240 debug snapshot (sentai.flow.gray_snap(cam, 1, 2)): transfer time per camera,
agreement with the 80x60 snapshot of the same frame, pipeline rate with the producer on.  Saves PNGs.
Usage: hi_snap_test.py <tag>      (board on USB; no flight; frames are prepared without the TPU)"""
import glob, sys, time
import numpy as np
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
from PIL import Image
tag = sys.argv[1]
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
for l in ("import sentai", "sentai.pipeline.stop() if sentai.pipeline.running() else None", "sentai.pipeline.prep_stop()",
          "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
          "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
          "print('PREP_START', sentai.pipeline.prep_start()); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
          "sentai.rtos.sleep_ms(800); print('S0', sentai.pipeline.stats())", "sentai.flow.gray_snap(0,1,2)", "sentai.rtos.sleep_ms(300)"):
    o = r.run(l, wait=8.0)
    for x in o.splitlines():
        if any(k in x for k in ("INIT45", "PREP_START", "S0", "Traceback", "Error")): print(" ", x.strip()[:150])
def grab(cam):
    r.ser.reset_input_buffer(); t0 = time.time()
    r.ser.write(("a=sentai.flow.gray_snap(%d,1); s=sentai.flow.gray_snap(%d,1,2); print('L|%%d|%%s' %% (a[1], ''.join(['%%02x' %% b for b in a[0]])))\r\n" % (cam, cam)).encode())
    buf = b""
    while time.time() - t0 < 12 and not buf.rstrip().endswith(b">>>"):
        buf += r.ser.read(65536)
    dt = time.time() - t0; L = buf.decode(errors="replace").splitlines()
    hi = [i for i, l in enumerate(L) if l.startswith("H|")]; lo = [l for l in L if l.startswith("L|")]
    if not hi or not lo: return None
    rows = [l.strip() for l in L[hi[0] + 1: hi[0] + 241]]
    ok = all(len(x) == 640 for x in rows) and len(rows) == 240
    H = np.frombuffer(bytes.fromhex("".join(rows)), np.uint8).reshape(240, 320) if ok else None
    lo_seq, lo_hex = lo[0].split("|")[1:3]
    return dt, int(L[hi[0]].split("|")[2]), H, int(lo_seq), np.frombuffer(bytes.fromhex(lo_hex.strip()), np.uint8).reshape(60, 80)
for cam in (0, 1):
    for k in range(2):
        g = grab(cam)
        if g is None or g[2] is None: print("cam", cam, "try", k, "FAILED / incomplete"); continue
        dt, hseq, H, lseq, Lo = g
        down = H.reshape(60, 4, 80, 4).mean((1, 3))
        print("cam %d: %.2f s for both snapshots | hi seq %d lo seq %d | hi mean %.1f std %.1f | corr(hi downsampled, 80x60) %.3f, mean abs diff %.1f" %
              (cam, dt, hseq, lseq, H.mean(), H.std(), np.corrcoef(down.ravel(), Lo.ravel())[0, 1], np.abs(down - Lo).mean()))
        Image.fromarray(H).save("hi_%s_cam%d.png" % (tag, cam)); Image.fromarray(Lo).resize((320, 240), Image.NEAREST).save("lo_%s_cam%d.png" % (tag, cam))
print(" ", [x.strip()[:150] for x in r.run("print('S1', sentai.pipeline.stats(), sentai.sys.console_drops() if hasattr(sentai.sys,'console_drops') else '')", wait=3.0).splitlines() if "S1" in x])
r.run("sentai.flow.gray_snap(0,1,3)", wait=2.0)
r.reset_board(); r.close()
