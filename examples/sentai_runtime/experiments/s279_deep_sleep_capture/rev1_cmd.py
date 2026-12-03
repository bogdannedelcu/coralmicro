#!/usr/bin/env python3
"""EXP-s279: GET /command/<cmd> on the vendor app (rev 1), then follow USB devnum (re-enumeration) and
power (min per 1 s).  Usage: rev1_cmd.py POWERLOG TAG CMD"""
import collections, json, os, sys, time, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
P, tag, cmd = sys.argv[1], sys.argv[2], sys.argv[3]
dev = lambda: open('/sys/bus/usb/devices/1-3/devnum').read().strip() if os.path.exists('/sys/bus/usb/devices/1-3/devnum') else None
ev = {'cmd': cmd, 'dev0': dev()}
time.sleep(3); t = time.time()
try: urllib.request.urlopen('http://%s/command/' % os.environ.get('BOARD_IP', '10.10.10.1') + cmd, timeout=3).read(); ev['http'] = 'ok'
except Exception as e: ev['http'] = str(e)[:40]
seen = []
while time.time() < t + float(os.environ.get("WIN", 75)):
    d = dev()
    if not seen or seen[-1][1] != d: seen.append((round(time.time() - t, 2), d))
    time.sleep(0.02)
ev['usb'] = seen
b = collections.defaultdict(list)
for l in open(P):
    if '"p"' in l:
        x = json.loads(l)
        if t - 3 <= x["t"] <= t + float(os.environ.get("WIN", 75)): b[int((x['t'] - t) // 1)].append(x['p'])
ev['min_1s'] = {k: round(min(v), 3) for k, v in sorted(b.items())}
json.dump(ev, open(os.path.join(HERE, 'rev1_%s.json' % tag), 'w'), indent=1)
print({k: v for k, v in ev.items() if k != 'min_1s'})
print(' '.join('%d:%.3f' % (k, v) for k, v in ev['min_1s'].items()))
