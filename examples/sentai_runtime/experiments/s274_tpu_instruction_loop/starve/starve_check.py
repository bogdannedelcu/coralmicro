#!/usr/bin/env python3
"""EXP-s274 starvation check: are lower-priority FreeRTOS tasks still served while the
detection pipeline runs at 60 fps camera with the InferTask throttle off?

Per arm (fresh boot): CPU share per task over a 20 s window from raw GPT1 runtime
counters (sentai.rtos.cpu_usage(1), build >= 1775), stack high-water marks, REPL and
HTTP round-trip latency during the run, and dmesg after the run.

Usage: starve_check.py --target-fps 0 [--loop 1000] [--tag NAME]
"""
import argparse, os, re, statistics, subprocess, sys, time, ast
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 's273_vga_fps_ladder'))
import run_ladder as R  # noqa: E402

MODEL = R.MODEL


def cpu_raw(bd):
    s = bd.val('sentai.rtos.cpu_usage(1)', 10, 'CPU')
    return {name: (prio, us) for name, prio, us in ast.literal_eval(s)}


def lat_repl(bd, n=10):
    out = []
    for _ in range(n):
        t = time.time(); bd.val('1', 5, 'L'); out.append((time.time() - t) * 1000)
    return out


def lat_http(n=10):
    out = []
    for _ in range(n):
        t = time.time()
        rc = subprocess.run(['curl', '-s', '-o', '/dev/null', '-m', '3', '-w', '%{http_code}',
                             'http://10.0.0.1/api/ls/'], capture_output=True, text=True)
        out.append(((time.time() - t) * 1000, rc.stdout))
        time.sleep(0.2)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target-fps', type=int, default=0)
    ap.add_argument('--loop', type=int, default=1000)
    ap.add_argument('--fps', type=int, default=60)
    ap.add_argument('--window', type=float, default=20.0)
    ap.add_argument('--tag', default=None)
    ap.add_argument('--no-http', action='store_true', help='skip HTTP requests during the run')
    ap.add_argument('--http-n', type=int, default=10)
    ap.add_argument('--diag-addr', type=lambda x: int(x, 0), default=0x2002455c, help='&g_sentai_tpu_nohint_diag (nm)')
    a = ap.parse_args()
    tag = a.tag or 'tf%d' % a.target_fps
    log = open(os.path.join(HERE, 'starve_%s.log' % tag), 'w')
    bd = R.fresh_boot(log)
    print(bd.val('sentai.version()')[:60])
    print('usb.ip ->', bd.val('sentai.usb.ip(1)', 15, 'IP')); time.sleep(3.0)
    idle = {}
    # idle baseline (no pipeline): 5 s, plus REPL/HTTP latency on the idle board
    c0 = cpu_raw(bd); idle['rl'] = lat_repl(bd); idle['hl'] = lat_http(); c1 = cpu_raw(bd)
    idle['cpu'] = c0, c1
    bd.q('sentai.camera.yuv_mode(1)', 5)
    assert bd.val('sentai.camera.init(1, %d)' % a.fps, 90, 'INIT').strip() == '0'
    cam = bd.val('sentai.camera.current_id()')
    nm = int(bd.val('sentai.camera.reg_read(%s, 0x3A00)' % cam))
    bd.q('sentai.camera.reg_write(%s, 0x3A00, %d)' % (cam, nm & ~0x04), 5)
    assert bd.val('sentai.tpu.load("/models/%s")' % MODEL, 90, 'LOAD').strip() == '0'
    bd.q('sentai.tpu.invoke()', 30)
    if a.loop:
        blob = '/models/%s.loop%d.bin' % (MODEL.replace('_edgetpu.tflite', ''), a.loop)
        assert bd.val('sentai.tpu.loop("%s", %d)' % (blob, a.loop), 15, 'LP').strip() == '0'
    bd.q('sentai.pipeline.target_fps(%d)' % a.target_fps, 5)
    print('target_fps =', bd.val('sentai.pipeline.target_fps()', 5, 'TF'), ' loop =', a.loop)
    bd.q('sentai.rtos.dmesg_clear()', 5)
    bd.q('sentai.pipeline.infer_reset()', 5)
    bd.q('print("START", sentai.pipeline.start(0.5))', 30); time.sleep(5.0)
    s0 = cpu_raw(bd); t0 = time.time()
    rl = lat_repl(bd)
    hl = [] if a.no_http else lat_http(a.http_n)
    print('  run phase: REPL %d, HTTP %d done, board alive' % (len(rl), len(hl)))
    rem = a.window - (time.time() - t0)
    if rem > 0: time.sleep(rem)
    s1 = cpu_raw(bd)
    ist = R.kv(bd.val('sentai.pipeline.infer_stats()', 10, 'IS'))
    tasks = bd.val('sentai.rtos.tasks()', 10, 'TK')
    if a.diag_addr:
        dg = [int(bd.val('sentai.sys.peek32(0x%X)' % (a.diag_addr + 4 * i), 5, 'D')) & 0xFFFFFFFF for i in range(16)]
        name = b''.join(w.to_bytes(4, 'little') for w in dg[8:12]).split(b'\0')[0].decode('latin1')
        print('NOHINT diag: count %d this 0x%08X exe 0x%08X type %d nbitstreams %d loop_on %d k %d frames %d cache_exe 0x%08X task %r raw %08X %08X'
              % (dg[0], dg[1], dg[2], dg[3], dg[4], dg[5] & 0xFF, dg[5] >> 8, dg[6], dg[7], name, dg[12], dg[13]))
    bd.q('print("STOP", sentai.pipeline.stop())', 30)
    dm = bd.q('print(sentai.rtos.dmesg())', 20)
    bd.close()

    def share(c0, c1):
        tot = (c1['_total'][1] - c0['_total'][1]) & 0xFFFFFFFF
        rows = []
        for k in c1:
            if k == '_total' or k not in c0: continue
            d = c1[k][1] - c0[k][1]
            if d < 0: continue          # task recreated inside the window
            rows.append((k, c1[k][0], 100.0 * d / tot))
        return tot, sorted(rows, key=lambda r: -r[2])

    print('\n-- idle board (no pipeline), 5 s --')
    tot, rows = share(*idle['cpu'])
    print('  ' + ', '.join('%s(p%d) %.1f%%' % r for r in rows if r[2] >= 0.1))
    print('\n-- pipeline running, %.1f s window --' % a.window)
    tot, rows = share(s0, s1)
    for r in rows:
        print('  %-14s prio %d  %6.2f %%' % r)
    newc = [k for k in s1 if k not in s0]
    if newc: print('  (tasks created inside the window, not counted:', newc, ')')
    for lbl, r_, h_ in (('idle   ', idle['rl'], idle['hl']), ('running', rl, hl)):
        hv = [h for h, c in h_ if c == '200']
        print('%s REPL round trip ms: median %.1f max %.1f | HTTP /api/ls/ %d/%d ok, median %s max %s' % (
            lbl, statistics.median(r_), max(r_), len(hv), len(h_) or 0,
            '%.1f' % statistics.median(hv) if hv else '-', '%.1f' % max(hv) if hv else '-'))
    print('infer ok', ist.get('ok'), 'fail', ist.get('fail'))
    print('\nstack high-water (words) during run:')
    for name, st, prio, hwm in ast.literal_eval(tasks):
        print('  %-14s %-9s p%d hwm %d' % (name, st, prio, hwm))
    warn = [l for l in dm.split('\n') if re.search(r'(?i)warn|starv|wdt|watchdog|timeout|overflow|fail', l)]
    print('\ndmesg suspicious lines: %d' % len(warn))
    for l in warn[:15]: print('  ', l[:150])


def last_crash():
    import glob, io
    for _ in range(40):
        time.sleep(1.0)
        if glob.glob('/dev/ttyACM*'): break
    time.sleep(5.0)
    bd = R.Board(io.StringIO())
    names = bd.val('sorted([x[0] for x in sentai.fs.ls("/log") if x[0].startswith("crash_") and x[0].endswith(".log")])[-1]', 10, 'CN')
    s = bd.q('print(sentai.fs.read("/log/%s")[-700:])' % names.strip(), 15)
    bd.close()
    s = s.replace('\\r\\n', '\n')
    i = s.rfind('*** CRASH')
    return names, (s[i:i + 400] if i >= 0 else '(no CRASH entry at the end of %s)' % names)


if __name__ == '__main__':
    try:
        main()
    except (OSError, Exception) as e:   # serial vanished = board reset mid-run
        print('\n!!! board lost during the run (%s: %s)' % (type(e).__name__, e))
        n, c = last_crash()
        print('last crash log', n, ':\n', c)
        sys.exit(2)
