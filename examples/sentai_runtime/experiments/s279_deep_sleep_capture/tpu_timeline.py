#!/usr/bin/env python3
"""EXP-s279: Edge TPU bring-up timeline (g_tpu_boot_ticks, SRTC) of the current boot, in ms after the
loader start.  Usage: tpu_timeline.py ADDR_HEX [reset]"""
import sys, time, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder')); import run_ladder as R
A = int(sys.argv[1], 16)
log = open(os.path.join(HERE, 'tpu_timeline.log'), 'a')
if len(sys.argv) > 2:
    bd = R.Board(log); bd.ser.write(b'sentai.sys.reset()\r\n'); time.sleep(0.3); bd.close(); time.sleep(7)
bd = R.Board(log)
rd = lambda a: int(bd.val('sentai.sys.peek32(0x%X)' % a))
t = [rd(A + 4 * i) for i in range(13)]; loader = rd(0x40C90104); wi = eval(bd.val('sentai.sys.wake_info()')); v = bd.val('sentai.version()')[:28]; bd.close()
ms = lambda x: ((x - loader) & 0xFFFFFFFF) * 1000 / 32768
names = ['OpenDevice entered', 'rail on, reset released', 'DFU device attached (host)', 'firmware download finished', 'read-back verify finished',
         'DFU complete', 'runtime device attached (host)', 'USB instance published', 'OpenDevice saw the instance', 'driver initialised (TPU usable)',
         'PORT: first connect (TPU ROM is up)', 'PORT: disconnect after DFU detach', 'PORT: second connect (TPU firmware is up)']
ev = sorted((ms(x), n) for n, x in zip(names, t) if x != 0)
print('%s  boot complete at %d ms; Edge TPU bring-up (ms after loader start):' % (v, wi[4]))
prev = None
for m_, n in ev:
    print('  %6.0f  %s  %s' % (m_, ('+%-5.0f' % (m_ - prev)) if prev is not None else '      ', n)); prev = m_
