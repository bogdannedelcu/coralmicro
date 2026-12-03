#!/usr/bin/env python3
"""EXP-s278: camera in RGB mode vs YUV420 mode, same champion architecture (c2f_thick), and what
the PXP stage costs in each.  Thesis configuration (Appendix A17): 640x480, camera 45 fps, loop
off, InferTask throttle 45.  Build >= 1783 (PrepTask stages in GPT1 us: prep_stats()['us_*']).
Per arm, fresh boot:
  phase P  PrepTask only (pipeline.prep_start): grab + PXP (+ int8 quant in RGB), no inference
  phase F  full pipeline: det/s, invoke, PrepTask stages, power
Power: FNB48S logger (ch569w/tools/fnirsi_power.py) jsonl, host epoch windows.
Usage: rgb_vs_yuv.py --power-log PATH [--order rgb,yuv,rgb,yuv]"""
import argparse, json, os, statistics, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's276_power_breakdown'))
import power_ladder as L  # noqa: E402
R = L.R
R.OUT = HERE
# RGB = the ReLU export used by the thesis benchmark (s241, MLflow sentai_revision_relu_v1, 26.2 det/s at
# build 1590); YUV420 = the champion on the card.  (The SiLU RGB export runs a 57 ms invoke: not comparable.)
MODELS = {'rgb': 'c2f_thick_rgb_relu_int8_edgetpu.tflite', 'yuv': 'c2f_thick_yuv420_int8_edgetpu.tflite'}
IN_BYTES = {'rgb': 640 * 480 * 3, 'yuv': 640 * 480 + 320 * 240 * 2}


def per_frame(pst):
    n = max(1, pst.get('us_frames', 0))
    return {k[3:]: pst.get(k, 0) / n / 1000.0 for k in ('us_sem', 'us_grab', 'us_pxp', 'us_quant', 'us_total')}


def arm(mode, cam_fps, plog, log):
    bd = R.fresh_boot(log)
    ver = bd.val('sentai.version()')[:60]
    print('\n=== %s | %s' % (mode.upper(), ver), flush=True)
    bd.q('sentai.camera.yuv_mode(%d)' % (1 if mode == 'yuv' else 0), 5)
    assert bd.val('sentai.camera.init(1, %d)' % cam_fps, 90, 'INIT').strip() == '0'
    bd.q('sentai.camera.select(0)', 5)
    cam = bd.val('sentai.camera.current_id()')
    nm = int(bd.val('sentai.camera.reg_read(%s, 0x3A00)' % cam))
    bd.q('sentai.camera.reg_write(%s, 0x3A00, %d)' % (cam, nm & ~0x04), 5)
    res = {'mode': mode, 'build': ver, 'model': MODELS[mode], 'in_bytes': IN_BYTES[mode], 'cam_fps_key': cam_fps}
    res['scene'] = R.snapshot(bd, cam_fps, cam)
    ld = bd.val('sentai.tpu.load("/models/%s")' % MODELS[mode], 90, 'LOAD')
    assert ld.strip() == '0', ld
    bd.q('sentai.tpu.invoke()', 30)
    res['n_inputs'] = bd.val('len(sentai.tpu.input_shapes()) if hasattr(sentai.tpu, "input_shapes") else -1', 5, 'NI')
    bd.q('sentai.pipeline.target_fps(45)', 5)
    # phase P: PrepTask only
    bd.q('sentai.pipeline.prep_start()', 10); time.sleep(3)
    bd.q('sentai.pipeline.prep_reset()', 5)
    L.mark('%s_prep_start' % mode); t0 = time.time(); time.sleep(12); t1 = time.time(); L.mark('%s_prep_end' % mode)
    pst = R.kv(bd.val('sentai.pipeline.prep_stats()', 10, 'PS'))
    bd.q('sentai.pipeline.prep_stop()', 10)
    # prep_start() runs the PrepTask branch without the us counters; with no invoke running SysTick is not
    # starved, so the tick (ms) sums are valid here.
    nf = max(1, pst.get('frames', 0))
    res['prep_only'] = dict(grab=pst.get('cam_grab_ms_sum', 0) / nf, pxp=pst.get('pxp_ms_sum', 0) / nf,
                            quant=pst.get('quant_ms_sum', 0) / nf, total=pst.get('total_ms_sum', 0) / nf,
                            sem=0.0, frames_s=pst.get('frames', 0) / (t1 - t0), t0=t0, t1=t1)
    # phase F: full pipeline
    bd.q('sentai.pipeline.infer_reset()', 5)
    bd.q('print("START", sentai.pipeline.start(0.5))', 30); time.sleep(5)
    bd.q('sentai.pipeline.prep_reset()', 5); bd.q('sentai.pipeline.infer_reset()', 5)
    # Rate window (fix after review R5, 2 Dec): read the 'ok' counter AT the window edges and time the
    # window between those two reads; the run-1 rates divided a reset-to-read count by a 20 s sleep (+~4 %).
    ta0 = time.time(); ok0 = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS')).get('ok', 0); ta1 = time.time()
    L.mark('%s_full_start' % mode); t0 = time.time(); time.sleep(20); t1 = time.time(); L.mark('%s_full_end' % mode)
    tb0 = time.time(); ist = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS')); tb1 = time.time()
    pst = R.kv(bd.val('sentai.pipeline.prep_stats()', 10, 'PS'))
    rate_window = ((tb0 + tb1) / 2) - ((ta0 + ta1) / 2)
    bd.q('print("STOP", sentai.pipeline.stop())', 30)
    bd.close()
    nf = max(1, ist.get('us_frames', 0))
    res['full'] = dict(per_frame(pst), det_s=(ist.get('ok', 0) - ok0) / rate_window, fail=ist.get('fail', -1),
                       rate_window_s=rate_window,
                       invoke_ms=ist.get('us_invoke', 0) / nf / 1000, nms_ms=ist.get('us_nms', 0) / nf / 1000,
                       t0=t0, t1=t1)
    time.sleep(1)
    for ph in ('prep_only', 'full'):
        res[ph]['p_w'], res[ph]['p_sd'], _ = L.integrate(plog, res[ph]['t0'], res[ph]['t1'])
    po, fu = res['prep_only'], res['full']
    print('  prep only : %.1f fr/s | grab %.2f  PXP %.2f  quant %.2f  total %.2f ms | %.3f W' % (
        po['frames_s'], po['grab'], po['pxp'], po['quant'], po['total'], po['p_w']), flush=True)
    print('  full      : %.1f det/s | invoke %.2f  NMS %.2f | PXP %.2f  quant %.2f ms | %.3f W | fail %d | %d B in' % (
        fu['det_s'], fu['invoke_ms'], fu['nms_ms'], fu['pxp'], fu['quant'], fu['p_w'], fu['fail'], res['in_bytes']), flush=True)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--power-log', required=True)
    ap.add_argument('--order', default='rgb,yuv,rgb,yuv')
    ap.add_argument('--cam-fps', type=int, default=45)
    ap.add_argument('--tag', default='run1')
    a = ap.parse_args()
    log = open(os.path.join(HERE, 'rgb_vs_yuv_%s.log' % a.tag), 'w')
    rows = []
    for m in a.order.split(','):
        for attempt in range(2):
            try:
                rows.append(arm(m, a.cam_fps, a.power_log, log)); break
            except Exception as e:
                print('  !!! %s attempt %d: %s -- fresh boot and retry' % (m, attempt, e), flush=True)
                for _ in range(60):
                    time.sleep(1)
                    if os.path.exists('/dev/ttyACM0'): break
                time.sleep(5)
        json.dump(rows, open(os.path.join(HERE, 'rgb_vs_yuv_%s.json' % a.tag), 'w'), indent=1)
    print('\n=== summary (camera %d fps, thesis config)' % a.cam_fps)
    for m in ('rgb', 'yuv'):
        rs = [r for r in rows if r['mode'] == m]
        if not rs: continue
        f = lambda ph, k: statistics.mean(r[ph][k] for r in rs)
        print(' %s (n=%d): prep-only PXP %.2f ms + quant %.2f ms | full %.1f det/s, invoke %.2f ms, PXP %.2f ms, '
              'quant %.2f ms, %.3f W, %d B/frame' % (m.upper(), len(rs), f('prep_only', 'pxp'), f('prep_only', 'quant'),
              f('full', 'det_s'), f('full', 'invoke_ms'), f('full', 'pxp'), f('full', 'quant'), f('full', 'p_w'), rs[0]['in_bytes']))


if __name__ == '__main__':
    main()
