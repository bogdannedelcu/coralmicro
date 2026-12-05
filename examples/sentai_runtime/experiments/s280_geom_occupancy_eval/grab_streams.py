#!/usr/bin/env python3
"""EXP-s280 rig check: read the 80x60 grey snapshot of camera id 0 and 1 through
sentai.flow.gray_snap(cam, 1) (same sentai_prep_copy_cam_gray() that GeomTask uses) over the USB REPL
and save them enlarged.  Usage: grab_streams.py TAG"""
import sys, time, numpy as np
from PIL import Image
sys.path.insert(0, '/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch')
import sentai_repl as SR
tag = sys.argv[1]
r = SR.SentaiREPL()
print(r.run('import sentai; print("VER", sentai.version())', 3).strip().splitlines()[-2:])
if len(sys.argv) > 2 and sys.argv[2] == 'init':   # same start-up as the dataset capture (capture_lowalt_crowd_dataset.py)
    for line in ("from sen_link import MODEL_YUV",
                 "sentai.pipeline.stop() if sentai.pipeline.running() else None",
                 "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
                 "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
                 "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
                 "sentai.pipeline.start(0.30); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
                 "sentai.rtos.sleep_ms(1500); print('PIPE_OK', sentai.pipeline.stats())"):
        o = r.run(line, 12.0)
        for l in o.splitlines():
            if any(k in l for k in ('INIT45', 'PIPE_OK', 'Traceback', 'Error')): print('  [58eb]', l.strip()[:160])
r.run("def _dh(t,b):\n    print(t+'_B')\n    for i in range(0,len(b),80):\n        print('X:'+''.join('%02x'%x for x in b[i:i+80]))\n    print(t+'_E')\n", 2)
r.run('', 1)
for cam in (0, 1):
    seqs = []
    for k in range(2):
        o = r.run("a=sentai.flow.gray_snap(%d,1); print('S', a[1] if a else -1, len(a[0]) if a else 0)" % cam, 3)
        seqs += [l.split() for l in o.splitlines() if l.strip().startswith('S ')]
        time.sleep(0.4)
    o = r.run("_dh('H', a[0]) if a else print('H_EMPTY')", 10)
    hx = ''.join(l.strip()[2:] for l in o.splitlines() if l.strip().startswith('X:'))
    print('cam', cam, 'seq/len', seqs, 'hex bytes', len(hx) // 2)
    if len(hx) == 9600:
        a = np.frombuffer(bytes.fromhex(hx), np.uint8).reshape(60, 80)
        np.save('rig_%s_cam%d.npy' % (tag, cam), a)
        lo, hi = np.percentile(a, [1, 99]); v = np.clip((a.astype(np.float32) - lo) / max(1, hi - lo) * 255, 0, 255).astype(np.uint8)
        Image.fromarray(v).resize((320, 240), Image.NEAREST).save('view_rig_%s_cam%d.png' % (tag, cam))
        print('   mean %.1f std %.1f min %d max %d' % (a.mean(), a.std(), a.min(), a.max()))
r.ser.close()
