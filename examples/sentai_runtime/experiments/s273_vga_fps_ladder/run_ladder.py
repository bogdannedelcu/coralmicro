#!/usr/bin/env python3
"""EXP-s273 -- VGA 640x480 fps ladder with the thesis champion on board rev 1.1.

Operator question (2026-12-02): with the camera at 30, then 45, then 60 fps (VGA, native YUV,
one camera), how many frames per second does the Edge TPU process with c2f_thick_yuv420?
Climb only while the previous rung is clean (0 invoke fails, 0 URB timeouts, REPL alive).

Per rung: fresh boot (sentai.sys.reset), yuv_mode(1), camera.init(1, fps), AEC night mode off,
CSI frame counter (CR3.FRMCNT) idle rate, tpu.load(champion), one invoke (parameter upload),
a discarded warm-up run, then a steady-state window (s264 method): with the pipeline running,
the CSI frame counter and the InferTask ok count are read in ONE REPL statement at t0 and t1.
processed / captured = how many camera frames reach the TPU.

Usage: python3 run_ladder.py [--fps 30,45,60] [--seconds 30] [--model NAME] [--tag x]
"""
import argparse, base64, glob, os, re, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's236_model_speed_sweep_640x480'))
import board_serial as B  # noqa: E402

CR3 = 0x40800008
MODEL = 'c2f_thick_yuv420_int8_edgetpu.tflite'
OUT = HERE


def kv(s):
    return {k: int(v) for k, v in re.findall(r"'(\w+)': (-?\d+)", s)}


class Board:
    def __init__(self, log):
        self.log = log
        B.PORT = (sorted(glob.glob('/dev/ttyACM*')) or ['/dev/ttyACM0'])[0]
        self.ser = B.open_repl(); self.q('import sentai', 5)

    def q(self, line, t=20):
        out = B.cmd(self.ser, line, t)
        self.log.write('>>> %s\n%s\n' % (line, out)); self.log.flush(); return out

    def val(self, expr, t=10, tag='V'):
        out = self.q('print("%s", %s)' % (tag, expr), t)
        for l in out.split('\n'):
            if l.strip().startswith(tag + ' '):
                return l.strip()[len(tag) + 1:]
        return ''

    def close(self):
        try: self.ser.close()
        except Exception: pass


def fresh_boot(log):
    bd = Board(log)
    bd.ser.write(b'sentai.sys.reset()\r\n'); time.sleep(0.5); bd.close()
    for _ in range(60):                      # wait for the CDC console to come back
        time.sleep(1.0)
        if glob.glob('/dev/ttyACM*'):
            time.sleep(4.0); break
    return Board(log)


def snapshot(bd, fps, cam):
    """Scene JPEG at the start of every rung, kept next to the results (operator rule 2026-12-02)."""
    build = bd.val('sentai.version()').split('build')[1].split()[0]
    remote = '/diags/s273_b%s_k%d_cam%s.jpg' % (build, fps, cam)
    n = bd.val('sentai.camera.save_jpeg("%s", 85)' % remote, 30, 'SJ')
    out = bd.q('print("B64", sentai.fs.read_base64("%s"))' % remote, 60)
    m = re.search(r"B64 (?:b')?([A-Za-z0-9+/=]+)", out)
    if not m:
        print('   scene snapshot FAILED (%s)' % n); return None
    local = os.path.join(OUT, 'scene_b%s_k%d_cam%s.jpg' % (build, fps, cam))
    open(local, 'wb').write(base64.b64decode(m.group(1)))
    print('   scene snapshot ->', os.path.basename(local)); return os.path.basename(local)


def rung(fps, seconds, model, log, loop=0, target_fps=None, async_post=None):
    print('\n=== VGA 640x480 @ %d fps, %s' % (fps, model))
    res = {'fps_cam_key': fps}
    bd = fresh_boot(log)
    try:
        print('  ', bd.val('sentai.version()')[:60])
        bd.q('sentai.camera.yuv_mode(1)', 5)
        init = bd.val('sentai.camera.init(1, %d)' % fps, 90, 'INIT')
        print('   camera.init ->', init)
        if init.strip() != '0':
            res['error'] = 'init %s' % init; return res
        time.sleep(1.0)
        cam = bd.val('sentai.camera.current_id()')
        nm = int(bd.val('sentai.camera.reg_read(%s, 0x3A00)' % cam))
        bd.q('sentai.camera.reg_write(%s, 0x3A00, %d)' % (cam, nm & ~0x04), 5)   # AEC night mode off
        time.sleep(2.0)
        res['scene'] = snapshot(bd, fps, cam)
        f0 = int(bd.val('sentai.sys.peek32(0x%X) >> 16' % CR3)) & 0xFFFF; t0 = time.time()
        time.sleep(4.0)
        f1 = int(bd.val('sentai.sys.peek32(0x%X) >> 16' % CR3)) & 0xFFFF
        res['csi_idle'] = ((f1 - f0) & 0xFFFF) / (time.time() - t0)
        print('   camera alone (CSI FRMCNT): %.2f frames/s' % res['csi_idle'])
        ld = bd.val('sentai.tpu.load("/models/%s")' % model, 90, 'LOAD')
        if ld.strip() != '0':
            res['error'] = 'load %s' % ld; return res
        bd.q('sentai.tpu.invoke()', 30)       # parameter upload
        if loop:                              # EXP-s274: instructions once, N = loop
            blob = '/models/%s.loop%d.bin' % (model.replace('_edgetpu.tflite', ''), loop)
            a = bd.val('sentai.tpu.loop("%s", %d)' % (blob, loop), 15, 'LP')
            print('   tpu.loop(%s, %d) -> %s' % (blob, loop, a))
            if a.strip() != '0':
                res['error'] = 'loop arm %s' % a; return res
            res['loop'] = loop
        if target_fps is not None:            # InferTask FPS throttle (firmware default 45)
            res['target_fps'] = bd.val('sentai.pipeline.target_fps(%d)' % target_fps, 5, 'TF')
        res['target_fps_now'] = bd.val('sentai.pipeline.target_fps()', 5, 'TF')
        if async_post is not None:            # EXP-s274 b2 PostTask knob (build >= 1774)
            res['async_post'] = bd.val('sentai.pipeline.async_post(%d)' % async_post, 5, 'AP')
            print('   async_post set ->', res['async_post'])
        print('   InferTask throttle target_fps =', res['target_fps_now'])
        bd.q('sentai.pipeline.infer_reset()', 5)
        bd.q('print("START", sentai.pipeline.start(0.5))', 30); time.sleep(6.0)
        bd.q('print("STOP", sentai.pipeline.stop())', 30)    # warm-up run, discarded
        bd.q('sentai.pipeline.infer_reset()', 5); bd.q('sentai.pipeline.prep_reset()', 5)
        bd.q('print("START", sentai.pipeline.start(0.5))', 30); time.sleep(3.0)

        def snap():
            s = bd.val('sentai.sys.peek32(0x%X) >> 16, sentai.pipeline.infer_stats()["ok"], '
                       'sentai.pipeline.infer_stats()["fail"]' % CR3, 8, 'SN').split()
            return int(s[0]) & 0xFFFF, int(s[1]), int(s[2])
        c0, k0, e0 = snap(); t0 = time.time(); time.sleep(seconds); c1, k1, e1 = snap(); dt = time.time() - t0
        ist = kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS'))
        pst = kv(bd.val('sentai.pipeline.prep_stats()', 10, 'PS'))
        st = kv(bd.val('sentai.pipeline.stats()', 10, 'ST'))
        bd.q('print("STOP", sentai.pipeline.stop())', 30)
        csi = (c1 - c0) & 0xFFFF; done = k1 - k0; ok = ist.get('ok', 0) or 1; pf = pst.get('frames', 0) or 1
        res.update(csi_rate=csi / dt, tpu_fps=done / dt, ratio=done / csi if csi else 0, wall=dt,
                   fails_window=e1 - e0, fails_total=ist.get('fail', 0),
                   invoke_ms=ist.get('ms_sum', 0) / ok, cycle_ms=ist.get('cycle_ms_sum', 0) / ok,
                   pxp_ms=pst.get('pxp_ms_sum', 0) / pf, grab_ms=pst.get('cam_grab_ms_sum', 0) / pf,
                   dets=st.get('detections_total', -1))
        if ist.get('us_frames'):
            nfr = ist['us_frames']
            res['us_per_frame'] = {k[3:]: round(ist[k] / nfr / 1000.0, 2) for k in
                                   ('us_wait', 'us_pre', 'us_invoke', 'us_nms', 'us_post', 'us_throttle')}
            if 'post_jobs' in ist:
                res['post'] = {k: ist[k] for k in ('post_async', 'post_jobs', 'post_done', 'post_fallback', 'post_us')}
                print('   PostTask:', res['post'], ' per job %.2f ms' % (ist['post_us'] / max(1, ist['post_done']) / 1000.0))
            print('   InferTask per frame (GPT1 ms):', res['us_per_frame'],
                  ' sum %.2f' % sum(res['us_per_frame'].values()))
        res['urb'] = bd.val('sentai.tpu.urb_sync_stats()', 10, 'URB')
        res['cam'] = {k: v for k, v in kv(bd.val('sentai.camera.stats()', 10, 'CS')).items()
                      if k in ('stale_skips', 'grab_retry', 'grab_fatal', 'producer_overruns', 'period_us')}
        res['health'] = bd.val('sentai.sys.health()', 8, 'H')
        res['loop_stats'] = bd.val('sentai.tpu.loop()', 8, 'LS')
        print('   steady %.1f s: camera %.2f/s | TPU processed %.2f/s | processed/captured %.3f'
              % (dt, res['csi_rate'], res['tpu_fps'], res['ratio']))
        print('   invoke %.1f ms | cycle %.1f ms | PXP %.1f ms | grab wait %.1f ms | fails %d (window %d)'
              % (res['invoke_ms'], res['cycle_ms'], res['pxp_ms'], res['grab_ms'], res['fails_total'], res['fails_window']))
        print('   URB', res['urb'][:160]); print('   cam', res['cam']); print('   health', res['health'][:120])
        print('   loop (n,size,batches,frames,ins_kb_skip,ev_skip,disarms,dirty,k,fail):', res['loop_stats'])
    except Exception as e:                    # REPL silent / board gone: stop the ladder
        res['error'] = 'exception %r' % e
    finally:
        bd.close()
    return res


def clean(r):
    if 'error' in r: return False
    timeouts = re.findall(r"'(\w*timeout\w*)': (\d+)", r.get('urb', ''))
    return r['fails_total'] == 0 and all(int(v) == 0 for _, v in timeouts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fps', default='30,45,60')
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--model', default=MODEL)
    ap.add_argument('--tag', default=time.strftime('%Y%m%d_%H%M%S'))
    ap.add_argument('--loop', type=int, default=0, help='EXP-s274: arm tpu.loop with N (0 = off)')
    ap.add_argument('--async-post', type=int, default=None, help='sentai.pipeline.async_post (build >= 1774)')
    ap.add_argument('--target-fps', type=int, default=None, help='sentai.pipeline.target_fps (default: leave firmware 45)')
    ap.add_argument('--out', default=HERE, help='folder for logs/results/scene (EXP-s274 writes its own)')
    a = ap.parse_args()
    global OUT
    OUT = a.out
    rows = []
    with open(os.path.join(a.out, 'run_%s.log' % a.tag), 'w') as log:
        for f in [int(x) for x in a.fps.split(',') if x.strip()]:
            r = rung(f, a.seconds, a.model, log, a.loop, a.target_fps, a.async_post); rows.append(r)
            if not clean(r):
                print('\n   rung %d fps NOT clean -> ladder stops here (%s)' % (f, r.get('error', 'fails/URB timeouts')))
                break
    print('\n=== summary %s (%s)' % (a.tag, a.model))
    print('%-6s %9s %9s %8s %8s %8s %7s %6s' % ('camera', 'cam/s', 'TPU fps', 'ratio', 'invoke', 'cycle', 'PXP', 'fails'))
    for r in rows:
        if 'error' in r: print('%-6d ERROR %s' % (r['fps_cam_key'], r['error'])); continue
        print('%-6d %9.2f %9.2f %8.3f %8.1f %8.1f %7.1f %6d' % (r['fps_cam_key'], r['csi_rate'], r['tpu_fps'], r['ratio'],
              r['invoke_ms'], r['cycle_ms'], r['pxp_ms'], r['fails_total']))
    with open(os.path.join(a.out, 'results_%s.txt' % a.tag), 'w') as fo:
        for r in rows: fo.write(repr(r) + '\n')


if __name__ == '__main__':
    main()
