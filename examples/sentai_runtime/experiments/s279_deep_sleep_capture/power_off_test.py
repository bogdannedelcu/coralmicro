#!/usr/bin/env python3
"""EXP-s279: call sentai.sys.power_off(N) (build >= 1789) and record USB gone/back + power (min per 1 s)."""
import collections, glob, json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's276_power_breakdown'))
import power_ladder as L
R = L.R
plog, wake, tag = sys.argv[1], int(sys.argv[2]), sys.argv[3]
log = open(os.path.join(HERE, 'poweroff_%s.log' % tag), 'w')
bd = R.Board(log); ev = {'build': bd.val('sentai.version()')[:60]}
print(ev, flush=True)
if len(sys.argv) > 4 and sys.argv[4] == 'tpuoff':
    d = int(bd.val('sentai.sys.peek32(0x40C60000)'))
    bd.q('sentai.sys.poke32(0x40C60000, 0x%X)' % (d & ~((1 << 24) | (1 << 25))), 5); ev['tpu_off'] = 1
time.sleep(3)
L.mark('top'); ev['t_top'] = time.time()
bd.ser.write(b'sentai.sys.power_off(%d)\r\n' % wake); time.sleep(0.3); bd.close()
while time.time() < ev['t_top'] + wake + 40:
    p = bool(glob.glob('/dev/ttyACM*'))
    if not p and 't_gone' not in ev: ev['t_gone'] = time.time(); L.mark('usb_gone')
    if p and 't_gone' in ev: ev['t_back'] = time.time(); L.mark('usb_back'); break
    time.sleep(0.05)
time.sleep(6)
b = collections.defaultdict(list)
for l in open(plog):
    if '"p"' in l:
        d = json.loads(l)
        if ev['t_top'] - 2 <= d['t'] <= time.time(): b[int((d['t'] - ev['t_top']) // 1)].append(d['p'])
ev['min_1s'] = {k: round(min(v), 3) for k, v in sorted(b.items())}
json.dump(ev, open(os.path.join(HERE, 'poweroff_%s.json' % tag), 'w'), indent=1)
print({k: round(v - ev['t_top'], 2) for k, v in ev.items() if k in ('t_gone', 't_back')})
print(' '.join('%d:%.3f' % (k, v) for k, v in ev['min_1s'].items()))
