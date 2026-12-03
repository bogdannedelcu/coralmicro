#!/usr/bin/env python3
"""EXP-s276: per-component power ladder on board rev 1.1 (after the thesis).

One fresh boot per pass, then components are switched on ONE AT A TIME; each step holds
--hold s (power averaged over the window after --settle s).  The step-to-step difference
is the cost of the component switched on.  Each step also records what actually ran
(CSI frame rate from CR3 FRMCNT, active camera, ratio, inference count) so a step that did
not take effect is visible.  Power: FNIRSI FNB48S via ch569w/tools/fnirsi_power.py (jsonl,
host epoch time), marks posted to its /mark endpoint.

Usage: power_ladder.py --power-log PATH [--passes 2] [--hold 15]
"""
import argparse, json, os, sys, time, statistics, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder'))
import run_ladder as R  # noqa: E402
R.OUT = HERE
CR3 = 0x40800008
LOOP_BLOB = '/models/%s.loop1000.bin' % R.MODEL.replace('_edgetpu.tflite', '')


def mark(label):
    try:
        urllib.request.urlopen(urllib.request.Request(
            'http://localhost:8081/mark?label=' + label, method='POST'), timeout=2).read()
    except Exception:
        pass


def csi_rate(bd, secs=2.0):
    f0 = int(bd.val('sentai.sys.peek32(0x%X) >> 16' % CR3)) & 0xFFFF; t0 = time.time()
    time.sleep(secs)
    f1 = int(bd.val('sentai.sys.peek32(0x%X) >> 16' % CR3)) & 0xFFFF
    return ((f1 - f0) & 0xFFFF) / (time.time() - t0)


def integrate(path, t0, t1):
    ps = []
    with open(path) as f:
        for line in f:
            if '"p"' not in line: continue
            d = json.loads(line)
            if t0 <= d['t'] <= t1: ps.append(d['p'])
    return (statistics.mean(ps), statistics.pstdev(ps), len(ps)) if ps else (float('nan'), 0, 0)


def run_pass(pidx, a, log, rows):
    bd = R.fresh_boot(log)
    build = bd.val('sentai.version()')[:60]
    print('\n=== pass %d | %s' % (pidx, build), flush=True)
    st = {'cam': False, 'pipe': False}

    def step(name, cmds, note=''):
        for c in cmds:
            out = bd.q(c, 90)
            if 'Error' in out or 'Traceback' in out:
                print('   !! %s: %s' % (c, out.strip().splitlines()[-1][:120]), flush=True)
        time.sleep(a.settle)
        csi = csi_rate(bd) if st['cam'] else 0.0
        ok0 = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS')).get('ok', 0)
        mark('p%d_%s_start' % (pidx, name)); t0 = time.time()
        time.sleep(a.hold)
        t1 = time.time(); mark('p%d_%s_end' % (pidx, name))
        ok1 = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS')).get('ok', 0)
        cam = bd.val('sentai.camera.current_id()', 5, 'CI') if st['cam'] else '-'
        ratio = bd.val('sentai.camera.ratio()', 5, 'RA') if st['cam'] else '-'
        r = {'pass': pidx, 'step': name, 'note': note, 't0': t0, 't1': t1, 'csi_fps': round(csi, 2),
             'cam': cam, 'ratio': ratio, 'inf_s': round((ok1 - ok0) / (t1 - t0), 2), 'build': build}
        rows.append(r)
        json.dump(rows, open(os.path.join(HERE, 'ladder_%s.json' % a.tag), 'w'), indent=1)
        print('   %-24s csi %5.1f/s cam %s ratio %s inf %5.1f/s' % (name, csi, cam, ratio, r['inf_s']), flush=True)

    step('00_boot_idle', [], 'after boot: TPU enumerated, no camera')
    # Camera initialised, then BOTH sensors in OV5640 software standby (0x3008 bit 6): camera.init()
    # powers and streams both sensors and the MUX only picks one (libs/camera/camera.cc), so the
    # sensors are woken one at a time to measure each (EXP-s276b).
    bd.q('sentai.camera.yuv_mode(1)', 5)
    st['cam'] = True
    out = bd.val('sentai.camera.init(1, 60)', 90, 'INIT')
    bd.q('sentai.camera.select(0)', 5)
    v0 = int(bd.val('sentai.camera.reg_read(0, 0x3008)')); v1 = int(bd.val('sentai.camera.reg_read(1, 0x3008)'))
    step('01_sensors_standby', ['sentai.camera.reg_write(0, 0x3008, %d); sentai.camera.reg_write(1, 0x3008, %d)'
                                % (v0 | 0x40, v1 | 0x40)], 'camera initialised (init rc %s), both sensors in standby' % out)
    step('02_sensor0_60fps', ['sentai.camera.reg_write(0, 0x3008, %d)' % v0], 'sensor 0 streaming 60 fps, selected')
    step('03_sensor1_60fps', ['sentai.camera.reg_write(1, 0x3008, %d)' % v1], 'sensor 1 streaming too (not selected)')
    step('04_tpu_model', ['print("LOAD", sentai.tpu.load("/models/%s"))' % R.MODEL, 'sentai.tpu.invoke()'],
         'model loaded, parameters uploaded to the TPU, idle')
    step('05_pxp_prep_only', ['sentai.pipeline.prep_start()'], 'PrepTask: PXP repack of every frame, no inference')
    step('06_infer_t45_noloop', ['sentai.pipeline.prep_stop()', 'sentai.pipeline.target_fps(45)', 'sentai.pipeline.infer_reset()',
                                 'print("START", sentai.pipeline.start(0.5))'], 'full pipeline, thesis config (loop off, throttle 45)')
    step('07_infer_t0_loop', ['print("STOP", sentai.pipeline.stop())', 'print("LP", sentai.tpu.loop("%s", 1000))' % LOOP_BLOB,
                              'sentai.pipeline.target_fps(0)', 'print("START", sentai.pipeline.start(0.5))'],
         'full pipeline, loop on, throttle off (after the thesis)')
    step('08_sensor1_standby', ['sentai.camera.reg_write(1, 0x3008, %d)' % (v1 | 0x40)],
         'same pipeline, unused sensor 1 back in standby (one-camera flight)')
    step('09_cam_off_tpu_loaded', ['print("STOP", sentai.pipeline.stop())', 'sentai.tpu.loop(0)',
                                   'sentai.camera.reg_write(1, 0x3008, %d)' % v1, 'sentai.camera.stop()'],
         'camera stopped, model still loaded')
    st['cam'] = False
    bd.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--power-log', required=True)
    ap.add_argument('--passes', type=int, default=2)
    ap.add_argument('--hold', type=float, default=15.0)
    ap.add_argument('--settle', type=float, default=4.0)
    ap.add_argument('--tag', default='run1')
    a = ap.parse_args()
    log = open(os.path.join(HERE, 'ladder_%s.log' % a.tag), 'w')
    rows = []
    for p in range(a.passes):
        try:
            run_pass(p, a, log, rows)
        except Exception as e:
            print('   !!! pass %d: board lost (%s)' % (p, e), flush=True)
            for _ in range(60):
                time.sleep(1)
                if os.path.exists('/dev/ttyACM0'): break
            time.sleep(5)
    time.sleep(1.0)
    for r in rows:
        r['p_w'], r['p_sd'], r['n'] = integrate(a.power_log, r['t0'], r['t1'])
    json.dump(rows, open(os.path.join(HERE, 'ladder_%s.json' % a.tag), 'w'), indent=1)
    print('\n=== power ladder (W, mean over %.0f s; delta vs previous step)' % a.hold)
    steps = sorted({r['step'] for r in rows})
    print('%-24s %s' % ('step', '  '.join('pass%d   d' % p for p in range(a.passes))))
    prev = {}
    for s in steps:
        cells = []
        for p in range(a.passes):
            r = next((x for x in rows if x['pass'] == p and x['step'] == s), None)
            if r is None: cells.append('   -       -  '); continue
            d = r['p_w'] - prev[p] if p in prev else float('nan')
            prev[p] = r['p_w']
            cells.append('%6.3f %+6.3f' % (r['p_w'], d))
        print('%-24s %s' % (s, '  '.join(cells)))


if __name__ == '__main__':
    main()
