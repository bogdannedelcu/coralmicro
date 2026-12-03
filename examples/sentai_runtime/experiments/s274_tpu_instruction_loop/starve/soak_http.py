#!/usr/bin/env python3
"""EXP-s274 soak: pipeline at 60 fps camera, loop on, throttle off, one HTTP /api/ls/ every
--http-period s, infer_stats + NULL-dma_hints guard diag every 30 s.  Stops on the first guard
hit, a board loss (then prints the last crash entry) or after --minutes."""
import argparse, os, subprocess, sys, time, io
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import starve_check as S  # noqa: E402
R = S.R

ap = argparse.ArgumentParser()
ap.add_argument('--minutes', type=float, default=10)
ap.add_argument('--http-period', type=float, default=2.0)
ap.add_argument('--target-fps', type=int, default=0)
ap.add_argument('--loop', type=int, default=1000)
ap.add_argument('--diag-addr', type=lambda x: int(x, 0), default=0x2002455c)
ap.add_argument('--tag', default='soak')
ap.add_argument('--no-http', action='store_true', help='no HTTP at all (flight config: usb.ip stays off)')
ap.add_argument('--sd-write', action='store_true', help='append 4 KB to /diags/soak_log.bin every period, sync every 10 s')
a = ap.parse_args()
log = open(os.path.join(HERE, 'soak_%s.log' % a.tag), 'w')
try:
    bd = R.fresh_boot(log)
    print(bd.val('sentai.version()')[:60], flush=True)
    if not a.no_http:
        bd.val('sentai.usb.ip(1)', 15, 'IP'); time.sleep(3)
    bd.q('sentai.camera.yuv_mode(1)', 5)
    assert bd.val('sentai.camera.init(1, 60)', 90, 'INIT').strip() == '0'
    cam = bd.val('sentai.camera.current_id()')
    nm = int(bd.val('sentai.camera.reg_read(%s, 0x3A00)' % cam))
    bd.q('sentai.camera.reg_write(%s, 0x3A00, %d)' % (cam, nm & ~0x04), 5)
    assert bd.val('sentai.tpu.load("/models/%s")' % R.MODEL, 90, 'LOAD').strip() == '0'
    bd.q('sentai.tpu.invoke()', 30)
    if a.loop:
        blob = '/models/%s.loop%d.bin' % (R.MODEL.replace('_edgetpu.tflite', ''), a.loop)
        assert bd.val('sentai.tpu.loop("%s", %d)' % (blob, a.loop), 15, 'LP').strip() == '0'
    bd.q('sentai.pipeline.target_fps(%d)' % a.target_fps, 5)
    if a.sd_write:
        bd.q('sentai.fs.write("/diags/soak_log.bin", b"")', 10)
        bd.q('blk = bytes(range(256)) * 16', 5)
    bd.q('print("START", sentai.pipeline.start(0.5))', 30)
    nw = 0
    t0 = time.time(); nreq = nok = 0; last = 0
    while time.time() - t0 < a.minutes * 60:
        if not a.no_http:
            rc = subprocess.run(['curl', '-s', '-o', '/dev/null', '-m', '3', '-w', '%{http_code}',
                                 'http://10.0.0.1/api/ls/'], capture_output=True, text=True).stdout
            nreq += 1; nok += (rc == '200')
        if a.sd_write:
            nw += 1
            bd.q('sentai.fs.append("/diags/soak_log.bin", blk)' + ('; sentai.fs.sync()' if nw % 5 == 0 else ''), 10)
        if time.time() - last > 30:
            last = time.time()
            ist = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS'))
            hit = int(bd.val('sentai.sys.peek32(0x%X)' % a.diag_addr, 5, 'D')) if a.diag_addr else 0
            sz = bd.val('sentai.fs.size("/diags/soak_log.bin")', 10, 'SZ') if a.sd_write else '-'
            print('t=%4.0fs infer ok %d fail %d | http %d/%d | sd file %s B | guard hits %d' %
                  (time.time() - t0, ist.get('ok', -1), ist.get('fail', -1), nok, nreq, sz, hit), flush=True)
            if hit:
                dg = [int(bd.val('sentai.sys.peek32(0x%X)' % (a.diag_addr + 4 * i), 5, 'D')) & 0xFFFFFFFF for i in range(16)]
                name = b''.join(w.to_bytes(4, 'little') for w in dg[8:12]).split(b'\0')[0].decode('latin1')
                print('GUARD HIT: this 0x%08X exe 0x%08X type %d nbs %d loop %d k %d frames %d cache_exe 0x%08X task %r raw %08X %08X'
                      % (dg[1], dg[2], dg[3], dg[4], dg[5] & 0xFF, dg[5] >> 8, dg[6], dg[7], name, dg[12], dg[13]), flush=True)
                break
        time.sleep(a.http_period)
    bd.q('print("STOP", sentai.pipeline.stop())', 30)
    print('done: %.1f min, http %d/%d' % ((time.time() - t0) / 60, nok, nreq))
except Exception as e:
    print('!!! board lost (%s: %s)' % (type(e).__name__, e), flush=True)
    print('last crash:', S.last_crash(), flush=True)
