#!/usr/bin/env python3
"""EXP-s279 iter1: one deep power-down cycle (SNVS DP_EN+TOP) with SRTC alarm wake, from the REPL
(poke32, no new build).  Logs host times of: TOP written, USB gone, USB back, REPL answering.
Power: FNB48S jsonl.  Usage: dpd_once.py --power-log PATH [--sleep 20]"""
import argparse, glob, json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's276_power_breakdown'))
import power_ladder as L
R = L.R
S = 0x40C90000; LPCR = S + 0x38; LPSR = S + 0x4C; MR = S + 0x50; LR = S + 0x54; LPTAR = S + 0x58
ap = argparse.ArgumentParser(); ap.add_argument('--power-log', required=True)
ap.add_argument('--sleep', type=int, default=20); ap.add_argument('--tamper', type=int, default=0); ap.add_argument('--suspend', type=int, default=0); ap.add_argument('--onreq_pad', type=int, default=-1); ap.add_argument('--tag', default='iter1')
a = ap.parse_args()
log = open(os.path.join(HERE, 'dpd_%s.log' % a.tag), 'w')
ev = {}
bd = R.Board(log)
rd = lambda addr: int(bd.val('sentai.sys.peek32(0x%X)' % addr))
wr = lambda addr, v: bd.q('sentai.sys.poke32(0x%X, 0x%X)' % (addr, v), 5)
ev['build'] = bd.val('sentai.version()')[:60]
L.mark('idle_start'); ev['idle_t0'] = time.time(); time.sleep(10); ev['idle_t1'] = time.time(); L.mark('idle_end')
# 1. start the SRTC
wr(LPCR, rd(LPCR) | 0x1)
for _ in range(50):
    if rd(LPCR) & 0x1: break
time.sleep(1.2)
sec = lambda: (rd(MR) << 17) | (rd(LR) >> 15)
s0 = sec(); ev['srtc_s0'] = s0
# 2. alarm: disable LPTA_EN, write LPTAR, clear LPTA flag, enable LPTA_EN + LPWUI_EN
wr(LPCR, rd(LPCR) & ~0x2)
for _ in range(50):
    if not rd(LPCR) & 0x2: break
wr(S + 0x64, 0x41736166); wr(LPTAR, s0 + a.sleep); wr(LPSR, 0x9); ev["lpsr_cleared"] = hex(rd(LPSR))
wr(LPCR, rd(LPCR) | 0x2 | 0x8)
ev['lpcr_armed'] = hex(rd(LPCR)); ev['lptar'] = rd(LPTAR); ev['srtc_now'] = sec()
print('armed:', ev, flush=True)
if a.tamper:   # vendor-exact: GPIO_SNVS_00 -> SNVS_TAMPER0 (ALT0), pad 0x0C pull-up, clear ET1D
    wr(0x40C9400C, 0x0); wr(0x40C9404C, 0x0C); wr(LPSR, 0x200); ev['tamper'] = 1
if a.onreq_pad >= 0:   # vendor boot: PMIC_ON_REQ mux ALT0, pad config (vendor 0x00)
    ev['onreq_before'] = (hex(rd(0x40C94004)), hex(rd(0x40C94044)))
    wr(0x40C94004, 0x0); wr(0x40C94044, a.onreq_pad); ev['onreq_after'] = hex(rd(0x40C94044))
if a.suspend:
    ev['suspended'] = bd.val('sentai.rtos.suspend_all()', 10, 'SU')
# 3. DP_EN + TOP: fire and forget
L.mark('top'); ev['t_top'] = time.time()
bd.ser.write(b'sentai.sys.poke32(0x%X, 0x%X)\r\n' % (LPCR, rd(LPCR) | 0x20 | 0x40)); time.sleep(0.3)
bd.close()
t_end = time.time() + a.sleep + 60
while time.time() < t_end:
    present = bool(glob.glob('/dev/ttyACM*'))
    if not present and 't_gone' not in ev: ev['t_gone'] = time.time(); L.mark('usb_gone')
    if present and 't_gone' in ev and 't_back' not in ev: ev['t_back'] = time.time(); L.mark('usb_back'); break
    time.sleep(0.05)
if 't_back' in ev:
    for _ in range(6):
        try:
            time.sleep(0.5); bd = R.Board(log); v = bd.val('sentai.version()', 5)
            if 'build' in v: ev['t_repl'] = time.time(); ev['build_after'] = v[:60]; break
        except Exception: pass
        finally:
            try: bd.close()
            except Exception: pass
    L.mark('repl_ok')
    time.sleep(10); ev['after_t1'] = time.time()
time.sleep(1)
P = lambda t0, t1: L.integrate(a.power_log, t0, t1)
ev['p_idle'] = P(ev['idle_t0'], ev['idle_t1'])
if 't_gone' in ev:
    off_end = ev.get('t_back', time.time())
    ev['p_off'] = P(ev['t_gone'] + 1, off_end - 1)
if 't_repl' in ev: ev['p_boot'] = P(ev['t_back'], ev['t_repl']); ev['p_after'] = P(ev['t_repl'], ev['after_t1'])
json.dump(ev, open(os.path.join(HERE, 'dpd_%s.json' % a.tag), 'w'), indent=1)
print(json.dumps(ev, indent=1))
