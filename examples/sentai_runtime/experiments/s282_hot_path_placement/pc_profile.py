"""EXP-s282: program-counter sampling profile of the running firmware (board on USB REPL, on the ground).
Needs the diagnostic build with the GPT1 output-compare-3 sampler (pc_sampler.patch): 32768 samples, 487 us apart.
Usage: pc_profile.py <label> [vga|sxga|geom|full|fullnoflow]   (full = detection + flow + GeomTask)     -> <label>.json (raw samples) and a text report on stdout."""
import sys, time, glob, json, subprocess, bisect, collections
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
CM = "/home/bogdan/work/coralmicro"
ELF = CM + "/build/examples/sentai_runtime/sentai_runtime"
NM = CM + "/third_party/toolchain-linux/gcc-arm-none-eabi-9-2020-q2-update/bin/arm-none-eabi-nm"
label = sys.argv[1]; mode = sys.argv[2] if len(sys.argv) > 2 else "vga"
N = 32768; GPT1 = 0x400EC000

def region(a):
    if a < 0x40000: return "ITCM"
    if 0x20000000 <= a < 0x20040000: return "DTCM"
    if 0x20200000 <= a < 0x20400000: return "OCRAM"
    if 0x80000000 <= a < 0x82000000: return "SDRAM"
    return "other"

def symbols():
    out = subprocess.run([NM, "-n", "-S", "-C", ELF], capture_output=True, text=True).stdout
    syms = []; glob_ = {}
    for l in out.splitlines():
        p = l.split(None, 3)
        if len(p) == 4 and p[2] in "tTwW":
            syms.append((int(p[0], 16) & ~1, int(p[1], 16), p[3]))
        if len(p) >= 3 and p[-1] in ("g_pcs_count", "g_pcs_pc", "g_pcs_tcb", "g_pcs_lr"):
            glob_[p[-1]] = int(p[0], 16)
    syms.sort()
    return syms, glob_

def lookup(syms, starts, pc):
    i = bisect.bisect_right(starts, pc & ~1) - 1
    if i >= 0 and (pc & ~1) < syms[i][0] + max(syms[i][1], 2): return syms[i][2]
    return "?%08x" % pc

LEAF = ("memcpy", "memset", "memmove", "DCACHE_CleanByRange", "DCACHE_InvalidateByRange", "DCACHE_CleanInvalidateByRange",
        "vPortExitCritical", "expf", "sinf", "cosf")

def report(d, syms):
    starts = [s[0] for s in syms]
    names = {int(k): v for k, v in d["tasks"].items()}
    per = collections.defaultdict(list)
    lrs = d.get("lr") or [0] * len(d["pc"])
    for pc, tcb, lr in zip(d["pc"], d["tcb"], lrs): per[names.get(tcb, "%08x" % tcb)].append((pc, lr))
    n = len(d["pc"])
    print("== %s (%s): %d samples, %.1f s ==" % (d["label"], d["mode"], n, n * 487e-6))
    tot_reg = collections.Counter()
    for task, pcs in sorted(per.items(), key=lambda kv: -len(kv[1])):
        reg = collections.Counter(); fn = collections.Counter()
        callers = collections.defaultdict(collections.Counter)
        for pc, lr in pcs:
            if (pc >> 16) == 0xFFFE:
                what = ("IRQ %d" % (pc & 0xFFF)) if (pc & 0x1000) else ("system handler, SHCSR 0x%03x" % (pc & 0xFFF))
                reg["in-handler"] += 1; fn[("handlr", what)] += 1; continue
            r = region(pc); f = lookup(syms, starts, pc); reg[r] += 1; fn[(r, f)] += 1
            if f in LEAF: callers[f][lookup(syms, starts, lr)] += 1
        if task != "IDLE": tot_reg.update(reg)
        print("\n%-20s %5.1f %% of time | %s" % (task, 100.0 * len(pcs) / n,
              "  ".join("%s %.0f%%" % (k, 100.0 * v / len(pcs)) for k, v in reg.most_common())))
        if len(pcs) < n * 0.004: continue
        for (r, f), c in fn.most_common(14):
            if c < max(3, len(pcs) * 0.01): break
            print("    %5.1f %%  %-6s %s" % (100.0 * c / len(pcs), r, f[:84]))
            for cf, cc in callers.get(f, collections.Counter()).most_common(4):
                if cc >= c * 0.08: print("               <- %4.0f %% called from %s" % (100.0 * cc / c, cf[:70]))
    busy = sum(tot_reg.values()) or 1
    print("\nALL TASKS EXCEPT IDLE, by code region: " + "  ".join("%s %.1f%%" % (k, 100.0 * v / busy) for k, v in tot_reg.most_common()))

if mode == "report":
    import gzip, os
    f = gzip.open(label + ".json.gz", "rt") if os.path.exists(label + ".json.gz") else open(label + ".json")
    report(json.load(f), symbols()[0]); sys.exit(0)   # symbols come from the CURRENT ELF: rebuild the sampled build first

syms, g = symbols()
INIT = ["from sen_link import MODEL_YUV", "sentai.pipeline.stop() if sentai.pipeline.running() else None",
    "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
    "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
    "sentai.tpu.load_slot(0, MODEL_YUV) if not sentai.tpu.slot_ready(0) else None",
    "sentai.pipeline.start(0.30); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
    "sentai.rtos.sleep_ms(3000); print('PIPE_OK', sentai.pipeline.stats())"]
if mode in ("fullnoflow", "geomnoflow"):   # detection + GeomTask, flow never started
    INIT[5] = "sentai.pipeline.start(0.30)"
if mode in ("full", "fullnoflow"):
    INIT.append("sentai.geom.stop(); sentai.geom.clear(); print('GEOM_START', sentai.geom.start(3)); sentai.rtos.sleep_ms(1500)")
if mode == "sxga":
    INIT = ["sentai.pipeline.stop() if sentai.pipeline.running() else None",
        "sentai.camera.yuv_mode(1); print('HW', sentai.camera.set_hw(1280, 960))",
        "rc=sentai.camera.init(1, 15); sentai.rtos.sleep_ms(1500); print('INIT15', rc)",
        "print('LOAD', sentai.tpu.load('/models/c2f_yuv420_sxga_relu_int8_edgetpu.tflite')); sentai.tpu.invoke()",
        "print('START', sentai.pipeline.start(0.5)); sentai.rtos.sleep_ms(8000); print('PIPE_OK', sentai.pipeline.stats())"]
GEOM_LOOP = ("def _g():\n    k=0\n    t0=sentai.rtos.ticks_ms()\n    while sentai.rtos.ticks_ms()-t0 < 16500:\n"
             "        t=sentai.rtos.ticks_ms(); k+=1\n"
             "        sentai.geom.step(7.5, 0.547*k, 0.0, 0.0, -0.0729*(k&1), 0.0, t, 3)\n"
             "        sentai.rtos.sleep_ms(30)\n    print('GEOM_STEPS', k)\n")
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
def val(expr, wait=4.0):
    for l in r.run("print('V|' + repr(%s))" % expr, wait=wait).splitlines():
        if l.startswith("V|"): return eval(l[2:])
    raise RuntimeError("no value for " + expr)
try:
    r.run("import sentai", wait=5.0)
    # Arm the sampler in its idle state (count = N) before the camera can share GPT1->IR.
    r.run("sentai.sys.poke32(%d, %d)" % (g["g_pcs_count"], N), wait=2.0)
    r.run("sentai.sys.poke32(%d, sentai.sys.peek32(%d) + 2000); sentai.sys.poke32(%d, sentai.sys.peek32(%d) | 4)"
          % (GPT1 + 0x18, GPT1 + 0x24, GPT1 + 0x0C, GPT1 + 0x0C), wait=2.0)
    for l in INIT:
        for t in r.run(l, wait=30.0).splitlines():
            if t[:4] in ("HW 0", "INIT", "LOAD", "STAR", "PIPE", "GEOM"): print("#", t[:90], file=sys.stderr)
    if mode in ("geom", "geomnoflow"):
        r.run("sentai.geom.stop(); sentai.geom.clear()", wait=3.0); r.run(GEOM_LOOP, wait=3.0)
        if mode == "geomnoflow":   # GeomTask idle: it only holds the grey-image slot; the mapper is stepped from the REPL
            print("#", r.run("print('GEOM_IDLE', sentai.geom.start(3), sentai.geom.set_mode(0, 3))", wait=4.0).strip().splitlines()[-2][:60], file=sys.stderr)
        r.run("sentai.sys.poke32(%d, 0); _g()" % g["g_pcs_count"], wait=20.0)
    else:
        r.run("sentai.sys.poke32(%d, 0)" % g["g_pcs_count"], wait=2.0); time.sleep(17.0)
    cnt = val("sentai.sys.peek32(%d)" % g["g_pcs_count"])
    stats = val("sentai.pipeline.stats()")
    if mode in ("full", "fullnoflow", "geom", "geomnoflow"):
        print("# geom", val("(sentai.geom.status(), sentai.geom.stats())"), file=sys.stderr); r.run("sentai.geom.stop()", wait=3.0)
    print("# samples", cnt, "pipeline", stats, file=sys.stderr)
    r.run("sentai.pipeline.stop()", wait=5.0)
    def dump(base):
        out = []
        for off in range(0, cnt, 1024):
            m = min(1024, cnt - off)
            v = val("[sentai.sys.peek32(%d + 4*i) for i in range(%d)]" % (base + 4 * off, m), wait=15.0)
            assert len(v) == m; out += v
        return out
    pcs = dump(g["g_pcs_pc"]); tcbs = dump(g["g_pcs_tcb"]); lrs = dump(g["g_pcs_lr"])
    tasks = {}
    for t in sorted(set(tcbs)):
        w = val("[sentai.sys.peek32(%d + 4*i) for i in range(4)]" % (t + 52))
        tasks[t] = b"".join(x.to_bytes(4, "little") for x in w).split(b"\0")[0].decode("ascii", "replace")
    d = {"label": label, "mode": mode, "pipeline": stats, "tasks": tasks, "pc": pcs, "tcb": tcbs, "lr": lrs}
    json.dump(d, open(label + ".json", "w"))
    report(json.loads(json.dumps(d)), syms)
finally:
    r.reset_board(); r.close()
