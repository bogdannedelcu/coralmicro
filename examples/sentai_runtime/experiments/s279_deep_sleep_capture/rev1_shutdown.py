#!/usr/bin/env python3
"""EXP-s279 iter6: board rev 1 (vendor camera_streaming_http, 18d1:9308) -> GET /command/shutdown
(SNVS DP_EN+TOP, SRTC wake +60 s).  Logs USB gone/back, power trace 0.5 s bins."""
import glob, json, os, sys, time, urllib.request, collections
HERE = os.path.dirname(os.path.abspath(__file__))
PLOG = sys.argv[1]
present = lambda: os.path.exists('/sys/bus/usb/devices/1-3/idProduct')
ev = {}
time.sleep(5)
ev['t_cmd'] = time.time()
try: urllib.request.urlopen('http://10.10.10.1/command/shutdown', timeout=3).read()
except Exception as e: ev['cmd_err'] = str(e)
while time.time() < ev['t_cmd'] + 120:
    p = present()
    if not p and 't_gone' not in ev: ev['t_gone'] = time.time()
    if p and 't_gone' in ev: ev['t_back'] = time.time(); break
    time.sleep(0.05)
time.sleep(8)
t0, t1 = ev['t_cmd'] - 5, time.time()
b = collections.defaultdict(list)
for l in open(PLOG):
    if '"p"' not in l: continue
    d = json.loads(l)
    if t0 <= d['t'] <= t1: b[int((d['t'] - ev['t_cmd']) // 1)].append(d['p'])
ev['trace_1s'] = {k: round(sum(v) / len(v), 3) for k, v in sorted(b.items())}
json.dump(ev, open(os.path.join(HERE, 'rev1_%s.json' % (sys.argv[2] if len(sys.argv) > 2 else 'iter6')), 'w'), indent=1)
print({k: (round(v - ev['t_cmd'], 2) if k.startswith('t_') else v) for k, v in ev.items() if k != 'trace_1s'})
print(' '.join('%d:%.3f' % (k, v) for k, v in ev['trace_1s'].items()))
