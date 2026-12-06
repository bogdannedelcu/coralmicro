"""EXP-s285: time of one sentai.geom.step() on the board with the detection pipeline running (TPU on, no flow).
GeomTask is started in IDLE mode only to hold the grey-image slot; the mapper is stepped from the REPL with a
synthetic pose (7.5 m, 0.547 m forward per step, pitch toggling) for about 20 s.
Usage: geom_step_time.py <label>   -> one JSON line."""
import sys, glob, json, ast
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
INIT = ["import sentai", "from sen_link import MODEL_YUV", "sentai.pipeline.stop() if sentai.pipeline.running() else None",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1)",
    "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    "sentai.pipeline.start(0.30); sentai.rtos.sleep_ms(3000)",
    "sentai.geom.stop(); sentai.geom.clear(); sentai.geom.start(3); sentai.geom.set_mode(0, 3)"]
LOOP = ("def _g():\n    k=0; ran=0; us=0; mx=0\n    t0=sentai.rtos.ticks_ms()\n    while sentai.rtos.ticks_ms()-t0 < 20000:\n"
        "        t=sentai.rtos.ticks_ms(); k+=1\n        a=sentai.rtos.micros()\n"
        "        r=sentai.geom.step(7.5, 0.547*k, 0.0, 0.0, -0.0729*(k&1), 0.0, t, 3)\n        d=sentai.rtos.micros()-a\n"
        "        if d>3000:\n            ran+=1; us+=d\n            if d>mx: mx=d\n"
        "        sentai.rtos.sleep_ms(30)\n"
        "    print('R|' + repr((k, ran, us, mx, sentai.geom.stats(), sentai.pipeline.stats())))\n")
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
try:
    for l in INIT: r.run(l, wait=30.0)
    r.run(LOOP, wait=3.0)
    out = r.run("_g()", wait=26.0)
    for l in out.splitlines():
        if l.startswith("R|"):
            k, ran, us, mx, gs, ps = ast.literal_eval(l[2:])
            print(json.dumps({"label": sys.argv[1], "steps": k, "working_steps": ran, "mean_ms": round(us / max(1, ran) / 1000.0, 2),
                              "max_ms": round(mx / 1000.0, 2), "geom_stats": gs, "pipeline": ps}))
finally:
    r.reset_board(); r.close()
