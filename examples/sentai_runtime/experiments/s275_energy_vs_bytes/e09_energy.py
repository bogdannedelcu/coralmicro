#!/usr/bin/env python3
"""EXP-s275 (defence backlog E09): is the per-frame energy set by the USB transfer volume?

Causal A/B on the same model, camera and board: the instructions-once loop (EXP-s274) removes
~126 KB of USB OUT per frame and changes nothing else.  Arms (fresh boot each):
  A loop off / throttle 45   B loop on / throttle 45   (same frame rate -> dP = transfer cost)
  C loop off / throttle off  D loop on / throttle off  (flat out)
Phases per arm: P0 board idle (no camera, no model), P_cam camera streaming + model loaded
(no inference), P_run steady inference.  Power: FNIRSI FNB48S at 100 SPS through
ch569w/tools/fnirsi_power.py (POWER_LOG jsonl, host epoch timestamps); this script only
records host time windows and the frame counters, then integrates the log.

Usage: e09_energy.py --power-log PATH [--arms ABCD] [--reps 1]
"""
import argparse, json, os, sys, time, statistics, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder'))
import run_ladder as R  # noqa: E402
R.OUT = HERE   # scene snapshots next to the results

ARMS = {'A': (0, 45), 'B': (1000, 45), 'C': (0, 0), 'D': (1000, 0)}
# USB bytes per frame for c2f_thick_yuv420 (EXP-s274 hint table): instr 126 304 (loop: 126 368
# once per N=1000 frames), Y 307 200 + UV 153 600 OUT, out0 38 400 + out1 9 600 IN.
BYTES = {0: 126304 + 307200 + 153600 + 38400 + 9600,
         1000: 126368 / 1000.0 + 307200 + 153600 + 38400 + 9600}


def mark(label):
    try:
        urllib.request.urlopen(urllib.request.Request(
            'http://localhost:8081/mark?label=' + label, method='POST'), timeout=2).read()
    except Exception:
        pass


def window(bd, name, secs, settle, res):
    time.sleep(settle)
    mark(name + '_start'); t0 = time.time()
    ok0 = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS')).get('ok', 0)
    time.sleep(secs)
    ok1 = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS')).get('ok', 0)
    t1 = time.time(); mark(name + '_end')
    res[name] = {'t0': t0, 't1': t1, 'frames': ok1 - ok0}


def arm(letter, log):
    loop, tf = ARMS[letter]
    res = {'arm': letter, 'loop': loop, 'target_fps': tf}
    bd = R.fresh_boot(log)
    res['build'] = bd.val('sentai.version()')[:60]
    print('\n=== arm %s: loop %d, throttle %d | %s' % (letter, loop, tf, res['build']), flush=True)
    window(bd, '%s_P0' % letter, 20, 3, res)                       # board idle
    bd.q('sentai.camera.yuv_mode(1)', 5)
    assert bd.val('sentai.camera.init(1, 60)', 90, 'INIT').strip() == '0'
    cam = bd.val('sentai.camera.current_id()')
    nm = int(bd.val('sentai.camera.reg_read(%s, 0x3A00)' % cam))
    bd.q('sentai.camera.reg_write(%s, 0x3A00, %d)' % (cam, nm & ~0x04), 5)
    res['scene'] = R.snapshot(bd, 60, cam)
    assert bd.val('sentai.tpu.load("/models/%s")' % R.MODEL, 90, 'LOAD').strip() == '0'
    bd.q('sentai.tpu.invoke()', 30)
    if loop:
        blob = '/models/%s.loop%d.bin' % (R.MODEL.replace('_edgetpu.tflite', ''), loop)
        assert bd.val('sentai.tpu.loop("%s", %d)' % (blob, loop), 15, 'LP').strip() == '0'
    bd.q('sentai.pipeline.target_fps(%d)' % tf, 5)
    window(bd, '%s_Pcam' % letter, 20, 3, res)                     # camera + model, no inference
    bd.q('sentai.pipeline.infer_reset()', 5)
    bd.q('print("START", sentai.pipeline.start(0.5))', 30)
    window(bd, '%s_Prun' % letter, 40, 8, res)                     # steady inference
    ist = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS'))
    res['fail'] = ist.get('fail', -1)
    res['invoke_ms'] = ist.get('ms_sum', 0) / max(1, ist.get('ok', 1))
    bd.q('print("STOP", sentai.pipeline.stop())', 30)
    bd.close()
    return res


def integrate(path, t0, t1):
    ps = []
    with open(path) as f:
        for line in f:
            if '"p"' not in line: continue
            d = json.loads(line)
            if t0 <= d['t'] <= t1: ps.append((d['p'], d['v'], d['i']))
    if not ps: return None
    return {'n': len(ps), 'p': statistics.mean(x[0] for x in ps),
            'p_sd': statistics.pstdev(x[0] for x in ps),
            'v': statistics.mean(x[1] for x in ps), 'i': statistics.mean(x[2] for x in ps)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--power-log', required=True)
    ap.add_argument('--arms', default='ABCD')
    ap.add_argument('--reps', type=int, default=1)
    ap.add_argument('--tag', default='run1')
    a = ap.parse_args()
    log = open(os.path.join(HERE, 'e09_%s.log' % a.tag), 'w')
    rows = []
    crashes = []
    for rep in range(a.reps):
        for L in a.arms:
            r = None
            for attempt in range(3):                 # board loss (open crash bug, s274 README) -> retry arm
                try:
                    r = arm(L, log); r['rep'] = rep; r['attempt'] = attempt; break
                except Exception as e:
                    print('   !!! arm %s attempt %d: board lost (%s) -- retrying on a fresh boot' % (L, attempt, e), flush=True)
                    crashes.append({'arm': L, 'attempt': attempt, 't': time.time(), 'err': str(e)})
                    json.dump(crashes, open(os.path.join(HERE, 'e09_%s_crashes.json' % a.tag), 'w'), indent=1)
                    for _ in range(60):
                        time.sleep(1.0)
                        if os.path.exists('/dev/ttyACM0'): break
                    time.sleep(5.0)
            if r is None:
                continue
            time.sleep(1.0)
            for ph in ('P0', 'Pcam', 'Prun'):
                w = r['%s_%s' % (L, ph)]
                w['power'] = integrate(a.power_log, w['t0'], w['t1'])
            run = r['%s_Prun' % L]; fps = run['frames'] / (run['t1'] - run['t0'])
            p0, pc, pr = (r['%s_%s' % (L, ph)]['power']['p'] for ph in ('P0', 'Pcam', 'Prun'))
            r.update(fps=fps, p0=p0, pcam=pc, prun=pr,
                     e_frame_mj=1000 * pr / fps, e_marg_mj=1000 * (pr - pc) / fps,
                     bytes_frame=BYTES[r['loop']])
            print('   P0 %.3f W | Pcam %.3f W | Prun %.3f W | %.2f inf/s | E_frame %.1f mJ | '
                  'marginal %.1f mJ | %d B/frame | fail %d' % (p0, pc, pr, fps, r['e_frame_mj'],
                  r['e_marg_mj'], r['bytes_frame'], r['fail']), flush=True)
            rows.append(r)
            json.dump(rows, open(os.path.join(HERE, 'e09_%s.json' % a.tag), 'w'), indent=1)
    print('\n=== summary')
    print('arm loop thr  inf/s   P0     Pcam   Prun   E_frame  marginal  B/frame')
    for r in rows:
        print(' %s  %4d %3d  %6.2f  %.3f  %.3f  %.3f  %6.1f   %6.1f   %7.0f' % (
            r['arm'], r['loop'], r['target_fps'], r['fps'], r['p0'], r['pcam'], r['prun'],
            r['e_frame_mj'], r['e_marg_mj'], r['bytes_frame']))
    by = {r['arm']: r for r in rows}
    if 'A' in by and 'B' in by:
        dE = by['A']['e_marg_mj'] - by['B']['e_marg_mj']
        dB = by['A']['bytes_frame'] - by['B']['bytes_frame']
        print('\nA-B (same rate): dE_marginal %.2f mJ for %.0f B -> %.2f nJ/byte (%.2f mJ/MB)'
              % (dE, dB, 1e6 * dE / dB, dE / dB * 1e6))


if __name__ == '__main__':
    main()
