"""Reproduce the board reset without flying: force Edge TPU invoke failures while the detection pipeline runs.

A short URB timeout makes invokes fail; after 5 consecutive failures InferTask power-cycles the TPU
(pipeline auto-recovery, W24-T7), which detaches it from USB.  Usage: tpu_recover_repro.py <timeout_ms> <secs> [geom]
"""
import sys, time, glob, os
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
TMO = int(sys.argv[1]); SECS = int(sys.argv[2])
INIT = ["import sentai", "from sen_link import MODEL_YUV",
    "sentai.pipeline.stop() if sentai.pipeline.running() else None", "sentai.pipeline.prep_stop()",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    "sentai.pipeline.start(0.30); sentai.rtos.sleep_ms(1500); print('PIPE_OK', sentai.pipeline.stats(), sentai.pipeline.auto_recover(), sentai.tpu.urb_timeout_ms())"]
LOOP = ("def _l(n):\n"
        "    for i in range(n):\n"
        "        t0 = sentai.rtos.ticks_ms(); k = 0\n"
        "        while sentai.rtos.ticks_ms() - t0 < 500:\n"
        "            k += 1\n"
        "            if GEOM: sentai.geom.step(7.5, 0.547*(i*8+k), 0.0, 0.0, -0.0729*(k&1), 0.0, sentai.rtos.ticks_ms(), 3)\n"
        "            else: sentai.rtos.sleep_ms(50)\n"
        "        s = sentai.tpu.urb_sync_stats(); f = sentai.pipeline.infer_stats()\n"
        "        print('S|%d|%s|att=%s det=%s|%s' % (i, sentai.pipeline.stats(), s.get('usb_attach'), s.get('usb_detach'),\n"
        "              [(k, s[k]) for k in s if k not in ('urb_events','urb_max_wait') and s[k]] + [(k, f[k]) for k in f if ('recover' in k or k == 'fail') and f[k]]))\n")
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
t0 = time.time(); last = ""; ok = True; n = 0
try:
    for l in INIT:
        out = r.run(l, wait=10.0)
        for x in out.splitlines():
            if "PIPE_OK" in x or "Error" in x: print("  ", x.strip()[:200], flush=True)
    r.run("GEOM=%d; sentai.geom.stop(); sentai.geom.clear()" % (1 if len(sys.argv) > 3 and sys.argv[3] == "geom" else 0), wait=2.0)
    r.run(LOOP, wait=2.0)
    if TMO >= 5: r.run("print('TMO', sentai.tpu.urb_timeout_ms(%d))" % TMO, wait=2.0)
    else: r.run("sentai.sys.poke32(0x%s, %d)" % (os.environ["TMO_ADDR"], TMO), wait=2.0)   # below the binding's 5 ms clamp
    r.ser.write(("_l(%d)\r\n" % (SECS * 2)).encode()); t0 = time.time()
    while time.time() - t0 < SECS + 5:
        line = r.ser.readline()
        cur = line.decode(errors="replace").strip()
        if cur.startswith("S|"):
            n += 1
            if n % 6 == 1 or cur.split("|att=")[-1] != last.split("|att=")[-1]: print("  ", cur[:260], flush=True)
            last = cur
        elif cur and not cur.startswith(">>>") and "_l(" not in cur: print("  !", cur[:200], flush=True)
    print("SURVIVED %d s" % SECS)
except Exception as e:
    ok = False; print("BOARD LOST after %.0f s: %s | last: %s" % (time.time() - t0, type(e).__name__, last[:200]))
finally:
    try:
        if ok: r.run("sentai.tpu.urb_timeout_ms(200)", wait=2.0); r.reset_board()
        r.close()
    except Exception: pass
