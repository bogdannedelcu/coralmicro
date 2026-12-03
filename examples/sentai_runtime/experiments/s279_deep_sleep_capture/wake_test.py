#!/usr/bin/env python3
"""EXP-s279: sentai.sys.power_off(<args>) on the FLASHED build (>= 1799), then wake_reason() after the
wake.  Records USB devnum changes and power (FNB48S log).  Usage: wake_test.py TAG WINDOW_S ARGS
e.g.  wake_test.py rtc10 30 "10"      wake_test.py motion 60 "0, 300"      wake_test.py sound 60 "0, 0, 70" """
import sys, time, os, json, collections
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's276_power_breakdown'))
import power_ladder as L; R = L.R
P = '/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s274_tpu_instruction_loop/power/power_b1782.jsonl'
tag, win, args = sys.argv[1], float(sys.argv[2]), sys.argv[3]
dev = lambda: open('/sys/bus/usb/devices/1-3/devnum').read().strip() if os.path.exists('/sys/bus/usb/devices/1-3/devnum') else None
log = open(os.path.join(HERE, 'wake_%s.log' % tag), 'w')
bd = R.Board(log); res = {'build': bd.val('sentai.version()')[:60], 'args': args}
time.sleep(1); L.mark('off_' + tag); t = time.time()
bd.ser.write(('print("PO", sentai.sys.power_off(%s))\r\n' % args).encode()); time.sleep(1.2)
try: res['immediate'] = bd.ser.read(4096).decode(errors='replace').strip()[-120:]
except Exception as e: res['immediate'] = 'port gone (%s)' % type(e).__name__
bd.close()
seen = []
while time.time() < t + win:
    d = dev()
    if not seen or seen[-1][1] != d: seen.append((round(time.time() - t, 2), d))
    if len(seen) >= 4 and seen[-1][1] is not None and time.time() - t - seen[-1][0] > 5: break
    time.sleep(0.02)
res['usb'] = seen
if seen and seen[-1][1] is not None and len(seen) > 1:
    for _ in range(20):
        try:
            b2 = R.Board(log); res['wake_reason'] = b2.val('sentai.sys.wake_info()', 5); res['repl_at'] = round(time.time() - t, 2)
            res['build_after'] = b2.val('sentai.version()', 5)[:40]; b2.close(); break
        except Exception: time.sleep(0.5)
time.sleep(0.5); b = collections.defaultdict(list)
for l in open(P):
    if '"p"' in l:
        x = json.loads(l)
        if t - 2 <= x['t'] <= time.time(): b[int((x['t'] - t) // 1)].append(x['p'])
m = {k: round(min(v), 3) for k, v in sorted(b.items())}
off = [k for k, v in m.items() if v < 0.1]
res.update(off_s=len(off), off_from=min(off) if off else None, off_min_w=min(m.values()) if m else None, min_1s=m)
json.dump(res, open(os.path.join(HERE, 'wake_%s.json' % tag), 'w'), indent=1)
print({k: v for k, v in res.items() if k != 'min_1s'})
