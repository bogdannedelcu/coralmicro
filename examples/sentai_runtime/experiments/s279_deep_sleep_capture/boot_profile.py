#!/usr/bin/env python3
"""EXP-s279: reset the board N times and print the boot profile (wake_info, boot_stamps) plus the
[fx_user]/[SDCard] lines of boot.log.  Usage: boot_profile.py TAG [N]"""
import sys, time, re, base64, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's273_vga_fps_ladder')); import run_ladder as R
tag = sys.argv[1]; n = int(sys.argv[2]) if len(sys.argv) > 2 else 2
log = open(os.path.join(HERE, 'boot_profile_%s.log' % tag), 'w')
for i in range(n):
    bd = R.Board(log); bd.ser.write(b'sentai.sys.reset()\r\n'); time.sleep(0.3); bd.close(); time.sleep(5)
    bd = R.Board(log); v = bd.val('sentai.version()')[:28]
    fs = bd.val('sentai.sys.fs_wait(20000)'); wi = eval(bd.val('sentai.sys.wake_info()')); st = eval(bd.val('sentai.sys.boot_stamps()'))
    print('%s #%d: app_main %d | boot complete %d | SD mounted %d | card steps done %d ms | fs %s | sd %s' % (
        v, i + 1, wi[3], wi[4], st[2], st[8], fs, 'True' in bd.val('sentai.sys.health()').split("'sd':")[1][:6]))
    if i == n - 1:
        out = bd.q('print("B64", sentai.fs.read_base64("/log/boot.log"))', 40)
        m = re.search(r"B64 (?:b')?([A-Za-z0-9+/=]+)", out); t = base64.b64decode(m.group(1)).decode(errors='replace')
        print('\n'.join('    ' + l[:170] for l in t.splitlines() if 'fx_user' in l or 'SDCard' in l or 'fx_sd' in l))
    bd.close()
