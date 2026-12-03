#!/usr/bin/env python3
"""EXP-s279 iter4: L2 low-power run between captures (no SNVS power-down; see README).
Phase A, power states (12 s each):  A0 boot idle | A1 camera streaming 30 fps + model loaded |
  A2 both sensors in OV5640 standby | A3 + Edge TPU rail off (TPU_POW_EN=GPIO8.25, RESET=GPIO8.24)
Phase B, duty cycle every --period s: wake sensor, tpu.recover() (rail on + enumerate + model reload),
  to_tensor, invoke, detect, JPEG to SD, then sensor standby + TPU rail off.  Average power over
  whole cycles from the FNB48S log; per-cycle wake timings.
Usage: l2_cycle.py --power-log PATH [--period 10] [--cycles 6]"""
import argparse, json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's276_power_breakdown'))
import power_ladder as L
R = L.R
GPIO8_DR = 0x40C60000
MODEL = 'c2f_thick_rgb_relu_int8_edgetpu.tflite'
ap = argparse.ArgumentParser(); ap.add_argument('--power-log', required=True)
ap.add_argument('--period', type=float, default=10.0); ap.add_argument('--cycles', type=int, default=6)
ap.add_argument('--hold', type=float, default=12.0); ap.add_argument('--tag', default='iter4')
a = ap.parse_args()
log = open(os.path.join(HERE, 'l2_%s.log' % a.tag), 'w')
res = {'states': [], 'cycles': []}
bd = R.fresh_boot(log)
res['build'] = bd.val('sentai.version()')[:60]; print(res['build'], flush=True)

def hold(name):
    time.sleep(3); L.mark(name + '_start'); t0 = time.time(); time.sleep(a.hold); t1 = time.time(); L.mark(name + '_end')
    res['states'].append({'state': name, 't0': t0, 't1': t1}); print('  state', name, flush=True)

def tpu_off():
    d = int(bd.val('sentai.sys.peek32(0x%X)' % GPIO8_DR))
    bd.q('sentai.sys.poke32(0x%X, 0x%X)' % (GPIO8_DR, d & ~((1 << 24) | (1 << 25))), 5)

hold('A0_boot_idle')
bd.q('sentai.camera.yuv_mode(0)', 5)
assert bd.val('sentai.camera.init(1, 30)', 90, 'INIT').strip() == '0'
bd.q('sentai.camera.select(0)', 5)
v0 = int(bd.val('sentai.camera.reg_read(0, 0x3008)')); v1 = int(bd.val('sentai.camera.reg_read(1, 0x3008)'))
assert bd.val('sentai.tpu.load("/models/%s")' % MODEL, 90, 'LOAD').strip() == '0'
bd.q('sentai.tpu.invoke()', 30)
hold('A1_cams_30fps_model_loaded')
bd.q('sentai.camera.reg_write(0, 0x3008, %d); sentai.camera.reg_write(1, 0x3008, %d)' % (v0 | 0x40, v1 | 0x40), 5)
hold('A2_sensors_standby')
tpu_off()
hold('A3_plus_tpu_rail_off')

# Phase B
L.mark('B_start'); tB0 = time.time()
for k in range(a.cycles):
    tc = tB0 + k * a.period
    while time.time() < tc: time.sleep(0.01)
    c = {'k': k, 't0': time.time()}
    bd.q('sentai.camera.reg_write(0, 0x3008, %d)' % v0, 5)
    t = time.time(); rc = bd.val('sentai.tpu.recover()', 60, 'RC'); c['recover_s'] = time.time() - t; c['recover_rc'] = rc
    time.sleep(0.25)                                   # a few frames for AEC after standby
    t = time.time()
    c['to_tensor'] = bd.val('sentai.camera.to_tensor()', 10, 'TT')
    c['invoke_ms'] = bd.val('sentai.tpu.invoke()', 10, 'IV')
    c['dets'] = bd.val('len(sentai.tpu.detect(0.5))', 10, 'DT')
    c['jpeg'] = bd.val('sentai.camera.save_jpeg("/diags/s279_c%02d.jpg", 80)' % k, 30, 'SJ')
    c['capture_s'] = time.time() - t
    bd.q('sentai.camera.reg_write(0, 0x3008, %d)' % (v0 | 0x40), 5); tpu_off()
    c['awake_s'] = time.time() - c['t0']
    res['cycles'].append(c); print('  cycle', k, {x: c[x] for x in c if x != 't0'}, flush=True)
tB1 = tB0 + a.cycles * a.period
while time.time() < tB1: time.sleep(0.05)
L.mark('B_end')
bd.close(); time.sleep(1.5)
for s in res['states']:
    s['p_w'], s['p_sd'], s['n'] = L.integrate(a.power_log, s['t0'], s['t1'])
res['B'] = {'t0': tB0, 't1': tB1, 'period': a.period}
res['B']['p_w'], res['B']['p_sd'], res['B']['n'] = L.integrate(a.power_log, tB0, tB1)
json.dump(res, open(os.path.join(HERE, 'l2_%s.json' % a.tag), 'w'), indent=1)
print('\n=== power states (W)')
for s in res['states']: print('  %-28s %.3f  (sd %.3f, n %d)' % (s['state'], s['p_w'], s['p_sd'], s['n']))
print('=== duty cycle: 1 capture / %.0f s, %d cycles -> mean %.3f W' % (a.period, a.cycles, res['B']['p_w']))
