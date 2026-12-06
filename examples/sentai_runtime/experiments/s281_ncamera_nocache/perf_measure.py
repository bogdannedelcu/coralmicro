"""EXP-s281: pipeline timing and per-task CPU over a fixed window (board on USB REPL, on the ground).
Usage: perf_measure.py <label> [secs=20] [cam=vga|sxga]
Prints one JSON line: fps, per-frame prep stage times, invoke time, CPU share per task over the window."""
import sys, time, glob, json, ast
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
label = sys.argv[1]; secs = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
INIT = ["import sentai", "from sen_link import MODEL_YUV",
    "sentai.pipeline.stop() if sentai.pipeline.running() else None",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    "sentai.pipeline.start(0.30); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
    "sentai.rtos.sleep_ms(3000); print('PIPE_OK', sentai.pipeline.stats())"]
if len(sys.argv) > 3 and sys.argv[3] == "sxga":   # 1280x960 legacy 4 B/px at a true 15 fps, dual-input YUV420 model
    INIT = ["import sentai", "sentai.pipeline.stop() if sentai.pipeline.running() else None",
        "sentai.camera.yuv_mode(1); print('HW', sentai.camera.set_hw(1280, 960))",
        "rc=sentai.camera.init(1, 15); sentai.rtos.sleep_ms(1500); print('INIT15', rc)",
        "print('LOAD', sentai.tpu.load('/models/c2f_yuv420_sxga_relu_int8_edgetpu.tflite')); sentai.tpu.invoke()",
        "print('START', sentai.pipeline.start(0.5)); sentai.rtos.sleep_ms(8000); print('PIPE_OK', sentai.pipeline.stats())"]
SNAP = "print('Q|' + repr((sentai.rtos.ticks_ms(), sentai.pipeline.stats(), sentai.pipeline.prep_stats(), sentai.pipeline.infer_stats(), sentai.rtos.cpu_usage(1))))"
def snap(r):
    out = r.run(SNAP, wait=4.0)
    for l in out.splitlines():
        if l.startswith("Q|"): return ast.literal_eval(l[2:])
    raise RuntimeError("no snapshot: " + out[-200:])
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
try:
    for l in INIT:
        o = r.run(l, wait=30.0)
        for t in o.splitlines():
            if t[:4] in ("HW 0", "INIT", "LOAD", "STAR", "PIPE"): print("#", t[:80], file=sys.stderr)
    a = snap(r); time.sleep(secs); b = snap(r)
    dt = (b[0] - a[0]) / 1000.0
    res = {"label": label, "secs": round(dt, 2), "fps": round((b[1][0] - a[1][0]) / dt, 2), "dropped": b[1][1] - a[1][1]}
    for name, i in (("prep", 2), ("infer", 3)):
        da, db = a[i], b[i]
        if isinstance(da, dict):
            fk = "frames" if "frames" in db else ("invoke_ok" if "invoke_ok" in db else None)
            n = max(1, (db[fk] - da[fk]) if fk else res.get("prep_frames", 1)); res[name + "_frames"] = n
            for k in db:
                if k.endswith("_ms_sum"): res[name + "_" + k[:-7] + "_ms"] = round((db[k] - da[k]) / n, 3)
        else:
            res[name + "_raw"] = [db, da]
    ca = {t[0]: t[2] for t in a[4]}; cb = {t[0]: t[2] for t in b[4]}
    tot = ((cb["_total"] - ca["_total"]) & 0xFFFFFFFF) or 1
    cpu = {k: round(100.0 * ((cb[k] - ca.get(k, 0)) & 0xFFFFFFFF) / tot, 1) for k in cb if k != "_total"}
    res["cpu_pct"] = dict(sorted(((k, v) for k, v in cpu.items() if v >= 0.3), key=lambda kv: -kv[1]))
    print(json.dumps(res))
finally:
    r.reset_board(); r.close()
