import sys, time, glob
sys.path.insert(0,"/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
sys.path.insert(0,"/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s280_geom_occupancy_eval")
import sentai_repl as SR
MODE = sys.argv[1]; SECS = int(sys.argv[2])
import os
NOTPU = os.environ.get("NOTPU", "0") == "1"
INIT = ["import sentai", "from sen_link import MODEL_YUV",
    "sentai.pipeline.stop() if sentai.pipeline.running() else None", "sentai.pipeline.prep_stop()",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    # NOTPU=1: frames are prepared without loading a model or running inference (pipeline.prep_start),
    # which keeps the Edge TPU USB path out of the map experiments.
    "pass" if NOTPU else "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    ("print('PREP_START', sentai.pipeline.prep_start())" if NOTPU else "sentai.pipeline.start(0.30)") + "; sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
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
        "        if TASKS and (i % 100)==0: print('T|%d|%s' % (i, sentai.rtos.tasks()))\n"
        "        if GC and (i % GC)==0: gc.collect()\n"
        "        if (i % 40)==0: print('G|%d|%d' % (i, gc.mem_free()))\n"
        "        sentai.rtos.sleep_ms(50)\n")
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
ok = True; last = ""; lastg = ""
try:
    for l in INIT: r.run(l, wait=8.0)
    import os
    r.run("import gc; TASKS=%d; GC=%d" % (int(os.environ.get("TASKS", "0")), int(os.environ.get("GC", "0"))), wait=1.0)
    r.run(LOOP, wait=2.0)
    if len(sys.argv) > 3 and sys.argv[3] == "watch":
        # DWT write watchpoint on the first word (hostHandle) of the Edge TPU USB class instance, whose pointer
        # is the second word of the EdgeTpuManager singleton (address from the ELF: nm | grep GetSingleton).
        MGR = int(sys.argv[4], 16) if len(sys.argv) > 4 else 0x20008560
        out = r.run("a=sentai.sys.peek32(%d); print('INST %%x %%x' %% (a, sentai.sys.peek32(a)))" % (MGR + 4), wait=2.0)
        print([l for l in out.splitlines() if l.startswith("INST")], flush=True)
        for cmd in ("sentai.sys.poke32(0xE000EDFC, sentai.sys.peek32(0xE000EDFC) | 0x01010000)",   # TRCENA | MON_EN
                    "sentai.sys.poke32(0xE0001FB0, 0xC5ACCE55)",                                  # DWT unlock
                    "sentai.sys.poke32(0xE0001020, a); sentai.sys.poke32(0xE0001024, 2); sentai.sys.poke32(0xE0001028, 6)",
                    # 4th comparator: any address given in WATCH_ADDR (e.g. the TPU USB detach counter)
                    ("sentai.sys.poke32(0xE0001050, %d); sentai.sys.poke32(0xE0001054, 2); sentai.sys.poke32(0xE0001058, 6)" % int(os.environ["WATCH_ADDR"], 16)) if os.environ.get("WATCH_ADDR") else "pass",
                    "sentai.sys.poke32(0xE0001030, %d); sentai.sys.poke32(0xE0001034, 2); sentai.sys.poke32(0xE0001038, 6)" % (MGR + 4),      # manager.usb_instance_
                    "sentai.sys.poke32(0xE0001040, %d); sentai.sys.poke32(0xE0001044, 2); sentai.sys.poke32(0xE0001048, 6)" % (MGR + 0x30),   # tpu_driver_.usb_instance_
                    "print('DWT %x %x %x %x' % (sentai.sys.peek32(0xE0001020), sentai.sys.peek32(0xE0001024), sentai.sys.peek32(0xE0001028), sentai.sys.peek32(0xE000EDFC)))"):
            out = r.run(cmd, wait=2.0)
        print([l for l in out.splitlines() if l.startswith("DWT") or "Error" in l], flush=True)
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
            if line.startswith(b"T|"): open("tasks_%s.log" % MODE, "ab").write(line + b"\n")
            if line.startswith(b"G|"): lastg = line.decode(errors="replace").strip()
            if not line.startswith(b"D|"): open("stress_%s.log" % MODE, "ab").write(line + b"\n")
    r.ser.write(b"\x03"); time.sleep(0.3)
    print(MODE, "SURVIVED", SECS, "s | last:", last[:200])
except Exception as e:
    ok = False; print(MODE, "BOARD LOST after %.0f s:" % (time.time() - t0), type(e).__name__, "| last:", last[:120], lastg)
finally:
    try:
        if ok: r.reset_board()
        r.close()
    except Exception: pass
