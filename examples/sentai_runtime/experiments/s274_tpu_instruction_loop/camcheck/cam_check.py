#!/usr/bin/env python3
"""EXP-s274 side check (operator 2026-12-02: "is the camera initialised OK? there are 2 cameras").
Per capture mode (yuv_mode 1, then 0): fresh boot, camera.init(1, 30), /cam/*.regs presence,
dmesg 0A13/0A14 (register set applied / failed), then for cam 0 and cam 1: select, settle,
save_jpeg -> camcheck/<mode>_cam<N>.jpg.  Every REPL call bounded (<= 30 s)."""
import base64, glob, os, re, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 's236_model_speed_sweep_640x480'))
import board_serial as B  # noqa: E402


def repl():
    B.PORT = (sorted(glob.glob('/dev/ttyACM*')) or ['/dev/ttyACM0'])[0]
    s = B.open_repl(); B.cmd(s, 'import sentai', 5); return s


def v(s, e, t=10):
    out = B.cmd(s, 'print("@@", %s)' % e, t); log.write('>>> %s\n%s\n' % (e, out))
    m = [l[3:] for l in out.replace('\r', '').split('\n') if l.startswith('@@ ')]
    return m[-1] if m else out.strip()[-200:]


def fresh():
    s = repl(); s.write(b'sentai.sys.reset()\r\n'); time.sleep(0.5); s.close()
    for _ in range(30):
        time.sleep(1)
        if glob.glob('/dev/ttyACM*'): break
    time.sleep(4); return repl()


log = open(os.path.join(HERE, 'cam_check_%s.log' % time.strftime('%H%M%S')), 'w')
for mode in (1, 0):
    s = fresh(); tag = 'yuv' if mode else 'rgb'
    print('\n=== %s capture  %s' % (tag, v(s, 'sentai.version()')))
    print('  /cam:', v(s, 'sentai.fs.ls("/cam")'))
    v(s, 'sentai.camera.yuv_mode(%d)' % mode)
    print('  init:', v(s, 'sentai.camera.init(1, 30)', 60), ' current_id:', v(s, 'sentai.camera.current_id()'))
    print('  health:', v(s, 'sentai.sys.health()'))
    d = v(s, 'sentai.rtos.dmesg()', 15)
    print('  dmesg regs applied/failed:', re.findall(r'E:0A1[34]:\d+', d))
    for cam in (0, 1):
        print('  select(%d) -> %s' % (cam, v(s, 'sentai.camera.select(%d)' % cam, 10))); time.sleep(1.5)
        print('    current_id', v(s, 'sentai.camera.current_id()'),
              ' AWB 0x3406=%s  AEC 0x3503=%s' % (v(s, 'hex(sentai.camera.reg_read(%d, 0x3406))' % cam),
                                                 v(s, 'hex(sentai.camera.reg_read(%d, 0x3503))' % cam)))
        n = v(s, 'sentai.camera.save_jpeg("/diags/camcheck_%s_cam%d.jpg", 85)' % (tag, cam), 20)
        out = B.cmd(s, 'print("@@", sentai.fs.read_base64("/diags/camcheck_%s_cam%d.jpg"))' % (tag, cam), 30)
        m = re.search(r"@@ (?:b')?([A-Za-z0-9+/=]+)", out)
        if m:
            f = os.path.join(HERE, '%s_cam%d.jpg' % (tag, cam)); open(f, 'wb').write(base64.b64decode(m.group(1)))
            print('    jpeg %s B -> %s' % (n, os.path.basename(f)))
    s.close()
