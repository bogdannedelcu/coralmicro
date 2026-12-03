#!/usr/bin/env python3
"""EXP-s279: full boot timeline (loader + main() + app_main) from sentai.sys.wake_info()/boot_stamps().
Usage: boot_timeline.py TAG [reset|none]   (reset = sys.reset() first; none = read the current boot)"""
import sys, time, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder')); import run_ladder as R
tag = sys.argv[1]; mode = sys.argv[2] if len(sys.argv) > 2 else 'reset'
log = open(os.path.join(HERE, 'boot_timeline_%s.log' % tag), 'w')
if mode == 'reset':
    bd = R.Board(log); bd.ser.write(b'sentai.sys.reset()\r\n'); time.sleep(0.3); bd.close(); time.sleep(5)
bd = R.Board(log); bd.val('sentai.sys.fs_wait(20000)')
wi = eval(bd.val('sentai.sys.wake_info()')); st = eval(bd.val('sentai.sys.boot_stamps()')); v = bd.val('sentai.version()')[:28]; bd.close()
ev = [('loader starts', wi[1]), ('loader: LittleFS mounted', st[15]), ('loader: ELF read starts', st[16]), ('loader: ELF read done', st[17]),
      ('loader jumps into the app', wi[2]), ('main() entered', st[9]), ('main: BOARD_InitHardware done', st[10]),
      ('main: LittleFS mounted', st[11]), ('main: USB device+host up', st[12]), ('main: EdgeTpuTask up', st[13]),
      ('main: scheduler starts', st[14]), ('app_main entered', wi[3]), ('boot log init', st[0]), ('REPL task created', st[6]),
      ('IMU probed', st[7]), ('BOOT COMPLETE', wi[4]), ('SD mounted (own task)', st[2]), ('card steps done', st[8])]
ev = sorted([(t, n) for n, t in ev if t >= 0])
print('%s  reason %s  (ms after %s)' % (v, wi[0], 'the alarm' if wi[0] == 'rtc' else 'loader start'))
prev = ev[0][0]
for t, n in ev:
    print('  %5d  +%-4d %s' % (t, t - prev, n)); prev = t
