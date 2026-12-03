#!/usr/bin/env python3
"""EXP-s276b: cost of ONE OV5640 sensor.  camera.init() powers and streams both sensors (the
MUX only picks which reaches the CSI), so the 'second camera' step of the ladder is 0 W.
Here the unselected sensor is put in software standby (OV5640 SYSTEM_CTROL0 0x3008 bit 6)
and restored, then the selected one, with the power averaged per step (FNB48S jsonl)."""
import json, os, statistics, sys, time, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import power_ladder as L  # noqa: E402
R = L.R
PLOG = sys.argv[1]
FPS = int(sys.argv[2]) if len(sys.argv) > 2 else 60
log = open(os.path.join(HERE, 'sensors_%d.log' % FPS), 'w')
bd = R.fresh_boot(log)
print(bd.val('sentai.version()')[:60])
bd.q('sentai.camera.yuv_mode(1)', 5)
print('init', bd.val('sentai.camera.init(1, %d)' % FPS, 90, 'INIT'))
bd.q('sentai.camera.select(0)', 5)
v0 = int(bd.val('sentai.camera.reg_read(0, 0x3008)')); v1 = int(bd.val('sentai.camera.reg_read(1, 0x3008)'))
print('0x3008: cam0 0x%02X cam1 0x%02X' % (v0, v1))
rows = []


def step(name, cmd=None):
    if cmd: bd.q(cmd, 10)
    time.sleep(4)
    csi = L.csi_rate(bd)
    L.mark('sens_%s_start' % name); t0 = time.time(); time.sleep(15); t1 = time.time(); L.mark('sens_%s_end' % name)
    rows.append((name, t0, t1, csi))
    print('  %-28s csi %5.1f/s' % (name, csi), flush=True)


step('both_streaming_sel0')
step('cam1_standby', 'sentai.camera.reg_write(1, 0x3008, %d)' % (v1 | 0x40))
step('cam1_restored', 'sentai.camera.reg_write(1, 0x3008, %d)' % v1)
step('cam0_standby_sel0', 'sentai.camera.reg_write(0, 0x3008, %d)' % (v0 | 0x40))
step('both_standby', 'sentai.camera.reg_write(1, 0x3008, %d)' % (v1 | 0x40))
step('both_restored', 'sentai.camera.reg_write(0, 0x3008, %d); sentai.camera.reg_write(1, 0x3008, %d)' % (v0, v1))
step('camera_stop', 'sentai.camera.stop()')
bd.close()
time.sleep(1)
smp = [json.loads(l) for l in open(PLOG) if '"p"' in l]
prev = None
print('\n=== %d fps: power per step' % FPS)
for name, t0, t1, csi in rows:
    ps = [d['p'] for d in smp if t0 <= d['t'] <= t1]
    m = statistics.mean(ps)
    print('  %-28s %.3f W  %s  csi %.1f/s' % (name, m, ('%+.3f' % (m - prev)) if prev else '      ', csi))
    prev = m
json.dump(rows, open(os.path.join(HERE, 'sensors_%d.json' % FPS), 'w'))
