#!/usr/bin/env python3
"""EXP-s279: mount profile after a flash (unclean) and after sys.reset() (clean dismount), with a file
written before the reset and read back after it.  Usage: cleanbit_test.py TAG [N_RESETS]"""
import sys, time, re, base64, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder')); import run_ladder as R
tag = sys.argv[1]; n = int(sys.argv[2]) if len(sys.argv) > 2 else 3
log = open(os.path.join(HERE, 'cleanbit_%s.log' % tag), 'w')
def report(label):
    bd = R.Board(log); bd.val('sentai.sys.fs_wait(20000)'); wi = eval(bd.val('sentai.sys.wake_info()')); st = eval(bd.val('sentai.sys.boot_stamps()'))
    out = bd.q('print("B64", sentai.fs.read_base64("/log/boot.log"))', 40)
    m = re.search(r"B64 (?:b')?([A-Za-z0-9+/=]+)", out); t = base64.b64decode(m.group(1)).decode(errors='replace')
    print('%-22s boot complete %4d | SD mounted %4d | card steps done %4d ms' % (label, wi[4], st[2], st[8]))
    for l in t.splitlines():
        if 'mount profile' in l or 'SD init' in l: print('      ' + l[10:175])
    return bd
bd = report('first boot')
for i in range(n):
    payload = 's279 clean-bit test %d' % int(time.time())
    w = bd.val('sentai.fs.write("/log/s279_probe.txt", "%s")' % payload, 10)
    bd.ser.write(b'sentai.sys.reset()\r\n'); time.sleep(0.3); bd.close(); time.sleep(5)
    bd = report('after sys.reset() #%d' % (i + 1))
    out = bd.q('print("RD", sentai.fs.read("/log/s279_probe.txt"))', 10)
    print('      file written before the reset (%s) reads back: %s' % (w, payload in out))
bd.close()
