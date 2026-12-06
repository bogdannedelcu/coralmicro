"""EXP-s286: start the detection pipeline right after a boot and print every return code.
Usage: start_diag.py <label> [reset|- [wait_s|- [urb] [csr]]]   (reset = soft reset first, then wait wait_s, default 8;
urb / csr append sentai.tpu.urb_stats() / csr_errors() while the pipeline runs)"""
import sys, time, glob
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
def port():
    for _ in range(60):
        g = glob.glob('/dev/serial/by-id/*SentAI*')
        if g: return g[0]
        time.sleep(0.5)
    raise RuntimeError("no SentAI port")
label = sys.argv[1]
if len(sys.argv) > 2 and sys.argv[2] == "reset":
    r = SR.SentaiREPL(port()); r.reset_board(); time.sleep(float(sys.argv[3]) if len(sys.argv) > 3 else 8.0)
r = SR.SentaiREPL(port())
STEPS = ["import sentai", "from sen_link import MODEL_YUV",
    "print('D|up_ms', sentai.rtos.ticks_ms(), 'ver', sentai.version())",
    "print('D|pre', 'running', sentai.pipeline.running(), 'tpu_ready', sentai.tpu.ready(), 'slot0', sentai.tpu.slot_ready(0), 'slots', sentai.tpu.slot_count())",
    "sentai.pipeline.stop() if sentai.pipeline.running() else None",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); print('D|cam_init', rc, 'ratio', sentai.camera.ratio(1, 1))",
    "print('D|load', sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else 'already', 'slot0', sentai.tpu.slot_ready(0), 'tpu_ready', sentai.tpu.ready())",
    "print('D|start', sentai.pipeline.start(0.30), 'flow', sentai.flow.enable(), sentai.flow.use_prep_slot(1), sentai.flow.slot_div(1), sentai.flow.start(0))",
    "sentai.rtos.sleep_ms(3000); print('D|t+3', sentai.pipeline.running(), sentai.pipeline.stats(), sentai.flow.pub_stats())",
    "sentai.rtos.sleep_ms(3000); print('D|t+6', sentai.pipeline.running(), sentai.pipeline.stats(), sentai.pipeline.prep_stats())",
    "print('D|infer', sentai.pipeline.infer_stats())"]
EXTRA = {"urb": "print('D|urb', sentai.tpu.urb_stats())", "csr": "print('D|csr', sentai.tpu.csr_errors())"}
for k in sys.argv[4:]:
    STEPS.append(EXTRA[k])
STEPS.append("print('D|end')")
try:
    for c in STEPS:
        for l in r.run(c, wait=30.0).splitlines():
            if l.startswith("D|") or "Error" in l or "Traceback" in l: print(label, l[:330])
finally:
    r.reset_board(); r.close()
