import sys, time, glob
sys.path.insert(0,"/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
sys.path.insert(0,"/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s280_geom_occupancy_eval")
import sentai_repl as SR
MODE = sys.argv[1]; SECS = int(sys.argv[2])
# Optional register overrides applied before the pipeline starts (EXP-s280 section 13):
#   BMCR1=0x4060FFFF  restore the SEMC queue B weights that lose cache-line write-backs (the "before" case)
#   SDRAM_WT=1        make the SDRAM MPU region write-through
import os
_PRE = []
if os.environ.get("BMCR1"):
    _PRE.append("sentai.sys.poke32(0x400D400C, %s); print('BMCR1', hex(sentai.sys.peek32(0x400D400C)))" % os.environ["BMCR1"])
if os.environ.get("SDRAM_WT") == "1":
    _PRE.append("sentai.sys.poke32(0xE000ED98, 9); sentai.sys.poke32(0xE000EDA0, 0x03020033)")
INIT = ["import sentai", ] + _PRE + ["from sen_link import MODEL_YUV",
    "sentai.pipeline.stop() if sentai.pipeline.running() else None",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    "sentai.pipeline.start(0.30); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
    "sentai.rtos.sleep_ms(600); print('PIPE_OK', sentai.pipeline.stats())", "sentai.geom.stop(); sentai.geom.clear()"]
LOOP = ("def _st(n, mask, cap):\n"
        "    k=0\n"
        "    for i in range(n):\n"
        "        k+=1; t=sentai.rtos.ticks_ms()\n"
        "        r=sentai.geom.step(7.5, 0.547*k, 0.0, 0.0, -0.0729*(k&1), 0.0, t, mask) if mask>=0 else 0\n"
        "        if cap:\n"
        "            a0=sentai.flow.gray_snap(0,1); a1=sentai.flow.gray_snap(1,1)\n"
        "            if a0 and a1 and a0[0] and a1[0]: print('D|%d|%s|%s' % (t, ''.join(['%02x' % b for b in a0[0]]), ''.join(['%02x' % b for b in a1[0]])))\n"
        "        if (i % 40)==0: print('S|%d|%s|%s|%s' % (i, r, sentai.geom.stats(), sentai.pipeline.stats()))\n"
        "        sentai.rtos.sleep_ms(50)\n")
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
ok = True; last = ""
try:
    for l in INIT: r.run(l, wait=8.0)
    r.run(LOOP, wait=2.0)
    mask, cap = {"both": (3, 0), "cam0": (1, 0), "cam1": (2, 0), "none": (0, 0), "bothcap": (3, 1), "nonecap": (0, 1), "idle": (-1, 0), "idlecap": (-1, 1)}[MODE]
    r.ser.reset_input_buffer(); r.ser.write(b"_st(100000, %d, %d)\r\n" % (mask, cap))
    t0 = time.time(); buf = b""
    while time.time() - t0 < SECS:
        c = r.ser.read(65536)
        if not c: continue
        buf += c
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            if line.startswith(b"S|"): last = line.decode(errors="replace").strip()
            if not line.startswith(b"D|"): open("stress_%s.log" % MODE, "ab").write(line + b"\n")
    r.ser.write(b"\x03"); time.sleep(0.3)
    print(MODE, "SURVIVED", SECS, "s | last:", last[:200])
except Exception as e:
    ok = False; print(MODE, "BOARD LOST after %.0f s:" % (time.time() - t0), type(e).__name__, "| last:", last[:200])
finally:
    try:
        if ok: r.reset_board()
        r.close()
    except Exception: pass
