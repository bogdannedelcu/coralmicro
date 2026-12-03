#!/usr/bin/env python3
"""EXP-s277: where the time of one invoke goes, per USB leg, on the running 60 fps pipeline.
Reads the firmware's DWT cycle accumulators in EdgeTpuExecutable::Invoke (g_sentai_tpu_cyc_*,
800 MHz core clock) with sys.peek32 at the build-1782 nm addresses, over 2 s windows (the 32-bit
sums wrap at 5.4 s).  Arms: loop off / loop 1000, throttle off, fresh boot each."""
import json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder'))
import run_ladder as R  # noqa: E402
R.OUT = HERE
SYM = {  # nm build/examples/sentai_runtime/sentai_runtime (build 1782)
    'by_input': 0x200244cc, 'by_ins': 0x200244d0, 'by_output': 0x200244d4,
    'cyc_event': 0x200244dc, 'cyc_input': 0x200244e0, 'cyc_ins': 0x200244e4, 'cyc_output': 0x200244e8,
    'n_event': 0x20024548, 'n_input': 0x2002454c, 'n_ins': 0x20024550, 'n_output': 0x20024554}
F = 800e6


KEYS = list(SYM)


def snap(bd):
    """All counters in ONE REPL line (one round trip), so they belong to the same instant."""
    expr = 'tuple(sentai.sys.peek32(a) & 0xFFFFFFFF for a in (%s))' % ', '.join('0x%X' % SYM[k] for k in KEYS)
    vals = eval(bd.val(expr, 5, 'P'))
    return dict(zip(KEYS, vals)), time.time()


def arm(loop, log, reps=3):
    bd = R.fresh_boot(log)
    ver = bd.val('sentai.version()')[:60]
    assert 'build 1782' in ver, ver
    bd.q('sentai.camera.yuv_mode(1)', 5)
    assert bd.val('sentai.camera.init(1, 60)', 90, 'INIT').strip() == '0'
    assert bd.val('sentai.tpu.load("/models/%s")' % R.MODEL, 90, 'LOAD').strip() == '0'
    bd.q('sentai.tpu.invoke()', 30)
    if loop:
        blob = '/models/%s.loop%d.bin' % (R.MODEL.replace('_edgetpu.tflite', ''), loop)
        assert bd.val('sentai.tpu.loop("%s", %d)' % (blob, loop), 15, 'LP').strip() == '0'
    bd.q('sentai.pipeline.target_fps(0)', 5)
    bd.q('print("START", sentai.pipeline.start(0.5))', 30); time.sleep(5)
    out = []
    for _ in range(reps):
        a, t0 = snap(bd)
        time.sleep(1.5)                      # < 5.4 s of summed DWT cycles per accumulator
        b, t1 = snap(bd)
        d = {k: (b[k] - a[k]) & 0xFFFFFFFF for k in SYM}
        fr = d['n_output'] / 2.0             # two output tensors per invoke (out0, out1)
        ist = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS'))
        inv_us = ist['us_invoke'] / max(1, ist['us_frames'])   # run mean, for reference
        seg = {k: d['cyc_' + k] / F * 1e3 / fr for k in ('ins', 'input', 'output', 'event')}
        out.append({'frames': fr, 'fps': fr / (t1 - t0), 'invoke_ms': inv_us / 1000, 'seg_ms': seg,
                    'bytes_per_frame': {k: d['by_' + k] / fr for k in ('ins', 'input', 'output')},
                    'n': {k: d['n_' + k] for k in ('ins', 'input', 'output', 'event')}})
        s = out[-1]
        print('  loop %4d | %5.1f inf/s | invoke %.2f ms = instr %.2f + input %.2f + output %.2f + event %.2f '
              '(+ other %.2f) | B/frame ins %.0f in %.0f out %.0f' % (
                  loop, s['fps'], s['invoke_ms'], seg['ins'], seg['input'], seg['output'], seg['event'],
                  s['invoke_ms'] - sum(seg.values()), s['bytes_per_frame']['ins'], s['bytes_per_frame']['input'],
                  s['bytes_per_frame']['output']), flush=True)
    bd.q('print("STOP", sentai.pipeline.stop())', 30); bd.close()
    return {'loop': loop, 'build': ver, 'windows': out}


log = open(os.path.join(HERE, 'segments.log'), 'w')
res = [arm(0, log), arm(1000, log)]
json.dump(res, open(os.path.join(HERE, 'segments.json'), 'w'), indent=1)
