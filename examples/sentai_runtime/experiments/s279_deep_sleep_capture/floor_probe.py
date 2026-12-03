#!/usr/bin/env python3
"""EXP-s279 iter5: what makes the 0.675 W floor?  From the A3 state (sensors standby, TPU rail off):
CPU usage per task, then switch further things off one at a time (12 s holds)."""
import argparse, json, os, sys, time, ast
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's276_power_breakdown'))
import power_ladder as L
R = L.R
GPIO8_DR = 0x40C60000
ap = argparse.ArgumentParser(); ap.add_argument('--power-log', required=True); ap.add_argument('--tag', default='iter5')
ap.add_argument('--hold', type=float, default=12.0)
a = ap.parse_args()
log = open(os.path.join(HERE, 'floor_%s.log' % a.tag), 'w')
res = {'states': []}
bd = R.fresh_boot(log)
res['build'] = bd.val('sentai.version()')[:60]

def hold(name, cmds=()):
    for c in cmds:
        o = bd.q(c, 30)
        if 'Error' in o or 'Traceback' in o: print('   !!', c, o.strip().splitlines()[-1][:100])
    time.sleep(3); L.mark(name + '_s'); t0 = time.time(); time.sleep(a.hold); t1 = time.time(); L.mark(name + '_e')
    res['states'].append({'state': name, 't0': t0, 't1': t1}); print('  state', name, flush=True)

def cpu(label, secs=5):
    u0 = bd.val('sentai.rtos.cpu_usage(1)', 10, 'CU'); time.sleep(secs); u1 = bd.val('sentai.rtos.cpu_usage(1)', 10, 'CU')
    try:
        d0 = {n: t for n, p, t in ast.literal_eval(u0)}; d1 = {n: t for n, p, t in ast.literal_eval(u1)}
        tot = d1['_total'] - d0['_total']
        top = sorted(((d1[n] - d0.get(n, 0)) / tot * 100, n) for n in d1 if n != '_total')[::-1][:8]
        res['cpu_' + label] = top; print('  cpu', label, ', '.join('%s %.1f%%' % (n, p) for p, n in top), flush=True)
    except Exception as e:
        print('  cpu parse failed', e, u1[:200])

bd.q('sentai.camera.yuv_mode(0)', 5)
assert bd.val('sentai.camera.init(1, 30)', 90, 'INIT').strip() == '0'
v0 = int(bd.val('sentai.camera.reg_read(0, 0x3008)')); v1 = int(bd.val('sentai.camera.reg_read(1, 0x3008)'))
bd.q('sentai.camera.reg_write(0, 0x3008, %d); sentai.camera.reg_write(1, 0x3008, %d)' % (v0 | 0x40, v1 | 0x40), 5)
d = int(bd.val('sentai.sys.peek32(0x%X)' % GPIO8_DR))
bd.q('sentai.sys.poke32(0x%X, 0x%X)' % (GPIO8_DR, d & ~((1 << 24) | (1 << 25))), 5)
hold('F0_A3')
cpu('F0')
hold('F1_camera_stop', ['sentai.camera.stop()'])
hold('F2_camera_rails_off', ['print("RAILS", sentai.camera.power_rails(0))'])
cpu('F2')
hold('F3_suspend_all', ['print("SUSP", sentai.rtos.suspend_all())'])
cpu('F3')
bd.q('sentai.rtos.resume_all()', 10)
bd.close(); time.sleep(1.5)
for s in res['states']:
    s['p_w'], s['p_sd'], s['n'] = L.integrate(a.power_log, s['t0'], s['t1'])
json.dump(res, open(os.path.join(HERE, 'floor_%s.json' % a.tag), 'w'), indent=1)
prev = None
for s in res['states']:
    print('  %-22s %.3f W  %s' % (s['state'], s['p_w'], '' if prev is None else '%+.3f' % (s['p_w'] - prev))); prev = s['p_w']
