#!/usr/bin/env python3
"""EXP-s279: sentai.sys.power_off(N) on a RAM-loaded SentAI; USB devnum + power (min per 1 s)."""
import sys, time, os, json, collections
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 's276_power_breakdown'))
import power_ladder as L; R = L.R
P = '/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s274_tpu_instruction_loop/power/power_b1782.jsonl'
N, tag, win = int(sys.argv[1]), sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 60
dev = lambda: open('/sys/bus/usb/devices/1-3/devnum').read().strip() if os.path.exists('/sys/bus/usb/devices/1-3/devnum') else None
bd = R.Board(open('poweroff_%s.log' % tag, 'w')); v = bd.val('sentai.version()')[:60]; print(v)
time.sleep(2); L.mark('top'); t = time.time()
bd.ser.write(b'sentai.sys.power_off(%d)\r\n' % N); time.sleep(0.5); bd.close()
seen = []
while time.time() < t + win:
    d = dev()
    if not seen or seen[-1][1] != d: seen.append((round(time.time() - t, 2), d))
    time.sleep(0.02)
b = collections.defaultdict(list)
for l in open(P):
    if '"p"' in l:
        x = json.loads(l)
        if t - 2 <= x['t'] <= t + win: b[int((x['t'] - t) // 1)].append(x['p'])
m = {k: min(v) for k, v in sorted(b.items())}
off = [k for k, v in m.items() if v < 0.1]; on = [k for k, v in m.items() if off and k > min(off) and v > 0.3]
res = {'build': v, 'wake_s': N, 'usb': seen, 'off_from': min(off) if off else None, 'back_at': min(on) if on else None, 'min_w': min(m.values()), 'min_1s': m}
json.dump(res, open('poweroff_%s.json' % tag, 'w'), indent=1)
print('usb', seen); print('off from', res['off_from'], 's (min %.3f W); back at' % res['min_w'], res['back_at'], 's')
