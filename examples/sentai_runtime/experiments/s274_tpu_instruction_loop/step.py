#!/usr/bin/env python3
"""EXP-s274 -- small steps with a host-side watchdog (operator 2026-12-02: no minutes-long hangs).

Every REPL call has a short timeout; a step aborts on the first silent call and prints what to do.
Board-side the USB reads are bounded by tpu.urb_timeout_ms (set short here) and any failed invoke
while armed disarms the loop (firmware fail-safe, stats[6] / dirty flag).

  probe            version, loop stats, URB timeout                       (~2 s)
  upload           POST blobs/*.loopN.bin to /models over USB-NCM HTTP     (~10 s)
  t1 [N]           ONE fixed input: normal invoke hash, then N looped      (~10 s)
                   invokes, hashes must be identical; verbose(1)
  t2 N K           K batches of N looped invokes, per-invoke ms vs normal  (~20 s)

Usage: python3 step.py <step> [args]   -- each step logs to logs/<step>_<time>.log
"""
import glob, os, re, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 's236_model_speed_sweep_640x480'))
import board_serial as B  # noqa: E402

MODEL = '/models/c2f_thick_yuv420_int8_edgetpu.tflite'
BLOB = '/models/c2f_thick_yuv420_int8.loop%d.bin'
URB_MS = 200          # board-side bound on every TPU bulk read (firmware default)


class Silent(Exception):
    pass


class Repl:
    def __init__(self, tag):
        os.makedirs(os.path.join(HERE, 'logs'), exist_ok=True)
        self.log = open(os.path.join(HERE, 'logs', '%s_%s.log' % (tag, time.strftime('%H%M%S'))), 'w')
        B.PORT = (sorted(glob.glob('/dev/ttyACM*')) or ['/dev/ttyACM0'])[0]
        self.ser = B.open_repl(); self.q('import sentai', 5)

    def q(self, line, t=8):
        out = B.cmd(self.ser, line, t)
        self.log.write('>>> %s\n%s\n' % (line, out)); self.log.flush()
        if '>>> ' not in out[-6:] and not out.rstrip().endswith('>>>'):
            raise Silent('no prompt within %.0f s after: %s' % (t, line))
        if 'Traceback' in out:
            raise RuntimeError(out.strip()[-300:])
        return out

    def v(self, expr, t=8):
        out = self.q('print("@@", %s)' % expr, t)
        for l in out.split('\n'):
            if l.strip().startswith('@@ '):
                return l.strip()[3:]
        return ''


def loop_stats(r):
    keys = ('n', 'size', 'batches', 'frames', 'ins_kb_skip', 'ev_skip', 'disarms', 'dirty', 'k', 'fail')
    return dict(zip(keys, eval(r.v('sentai.tpu.loop()'))))


def probe():
    r = Repl('probe')
    print(r.v('sentai.version()'))
    print('loop', loop_stats(r)); print('urb_timeout_ms', r.v('sentai.tpu.urb_timeout_ms()'))
    print('blobs', [x for x in eval(r.v('sentai.fs.ls("/models")', 15)) if 'loop' in x[0]])


def upload():
    r = Repl('upload')
    print('ip', r.v('sentai.usb.ip(1)', 10)); time.sleep(4)
    for f in sorted(glob.glob(os.path.join(HERE, 'blobs', '*.loop*.bin'))):
        name = os.path.basename(f)
        p = subprocess.run(['curl', '-s', '-m', '30', '-X', 'POST', '--data-binary', '@' + f,
                            'http://10.0.0.1/api/write/models/' + name], capture_output=True, text=True)
        print('upload %-40s %7d B -> %s' % (name, os.path.getsize(f), (p.stdout or p.stderr).strip()[:60]))
    r.q('sentai.fs.sync()', 15)
    print([x for x in eval(r.v('sentai.fs.ls("/models")', 15)) if 'loop' in x[0]])


def prepare(r):
    print(r.v('sentai.version()'))
    st = loop_stats(r)
    if st['k'] or st['dirty']:
        print('loop state not clean %s: fresh boot first (sentai.sys.reset())' % st); sys.exit(2)
    r.v('sentai.tpu.urb_timeout_ms(%d)' % URB_MS)
    ld = r.v('sentai.tpu.load("%s")' % MODEL, 30)
    if ld != '0':
        print('load ->', ld); sys.exit(2)


def t1(n=2):
    r = Repl('t1_n%d' % n)
    r.v('sentai.verbose(1)')
    prepare(r)
    rc = r.v('sentai.tpu.invoke()', 10); h0 = r.v('sentai.tpu.output_hash(0)')
    print('normal invoke rc=%s hash=%s' % (rc, h0))
    rc = r.v('sentai.tpu.invoke()', 10); h1 = r.v('sentai.tpu.output_hash(0)')
    print('normal invoke rc=%s hash=%s (repeat)' % (rc, h1))
    arm = r.v('sentai.tpu.loop("%s", %d)' % (BLOB % n, n), 15)
    print('arm loop N=%d -> %s   %s' % (n, arm, loop_stats(r)))
    if arm != '0':
        return
    hs = []
    for i in range(n):
        rc = r.v('sentai.tpu.invoke()', 6); h = r.v('sentai.tpu.output_hash(0)')
        st = loop_stats(r); hs.append(h)
        print('  looped invoke %d rc=%s hash=%s  k=%d batches=%d ev_skip=%d disarms=%d dirty=%d fail=%#x'
              % (i, rc, h, st['k'], st['batches'], st['ev_skip'], st['disarms'], st['dirty'], st['fail']))
        if st['disarms'] or st['dirty']:
            print('  DISARMED by the fail-safe -> stop'); break
    print('VERDICT t1 N=%d: %s' % (n, 'BIT-EXACT' if hs and all(h == h0 for h in hs) and len(hs) == n
                                   else 'MISMATCH/FAIL'))
    print('urb', r.v('sentai.tpu.urb_sync_stats()')[:160])


def t2(n, k):
    r = Repl('t2_n%d_k%d' % (n, k))
    prepare(r)
    r.v('sentai.tpu.invoke()', 10); h0 = r.v('sentai.tpu.output_hash(0)')
    # normal: n*k invokes timed on the board (ticks_us via time module in one statement)
    tn = float(r.v('(lambda t0: ([sentai.tpu.invoke() for _ in range(%d)], (__import__("time").ticks_diff(__import__("time").ticks_us(), t0))/%d/1000)[1])(__import__("time").ticks_us())' % (n * k, n * k), 30))
    print('normal  : %.2f ms/invoke over %d invokes' % (tn, n * k))
    arm = r.v('sentai.tpu.loop("%s", %d)' % (BLOB % n, n), 15)
    if arm != '0':
        print('arm ->', arm); return
    tl = float(r.v('(lambda t0: ([sentai.tpu.invoke() for _ in range(%d)], (__import__("time").ticks_diff(__import__("time").ticks_us(), t0))/%d/1000)[1])(__import__("time").ticks_us())' % (n * k, n * k), 30))
    h = r.v('sentai.tpu.output_hash(0)'); st = loop_stats(r)
    print('looped  : %.2f ms/invoke over %d invokes (N=%d, %d batches) | last hash %s (%s) | %s'
          % (tl, n * k, n, k, h, 'same' if h == h0 else 'DIFFERENT', st))
    print('saving  : %.2f ms/invoke (%.1f%%)' % (tn - tl, 100 * (tn - tl) / tn))


def t1b(n=2):
    """Varying inputs on slot 1: for each seed, a normal invoke and a looped invoke on the SAME input
    must give the same FNV-1a output hash, and different seeds must give different hashes."""
    r = Repl('t1b_n%d' % n)
    r.v('sentai.verbose(1)')
    print(r.v('sentai.version()'))
    st = loop_stats(r)
    if st['k'] or st['dirty']:
        print('loop state not clean %s: fresh boot first' % st); sys.exit(2)
    ld = r.v('sentai.tpu.load_slot(1, "%s")' % MODEL, 40)
    print('load_slot ->', ld)
    if ld != '0':
        sys.exit(2)
    r.q('_b = bytes(range(256))', 5)
    seeds = list(range(1, n + 1))
    def set_input(seed):     # 256-periodic ramp rotated by 37*seed; Y plane = 1200 x 256 B
        return r.v('sentai.tpu.set_input_slot(1, (_b[(37*%d)%%256:] + _b[:(37*%d)%%256]) * 1200)' % (seed, seed), 10)
    ref = {}
    for sd in seeds:          # normal path first
        rc = set_input(sd)
        if rc != '0':
            # input 0 may be the UV plane (153600 B = 600 x 256)
            rc = r.v('sentai.tpu.set_input_slot(1, (_b[(37*%d)%%256:] + _b[:(37*%d)%%256]) * 600)' % (sd, sd), 10)
        inv = r.v('sentai.tpu.invoke_slot(1)', 6); ref[sd] = r.v('sentai.tpu.output_hash(1)')
        print('normal seed %d: set_input rc=%s invoke rc=%s hash=%s' % (sd, rc, inv, ref[sd]))
    print('distinct normal hashes:', len(set(ref.values())), 'of', len(ref))
    arm = r.v('sentai.tpu.loop("%s", %d)' % (BLOB % n, n), 15)
    print('arm loop N=%d -> %s' % (n, arm))
    if arm != '0':
        return
    ok = True
    for sd in seeds:
        rc = set_input(sd)
        if rc != '0':
            r.v('sentai.tpu.set_input_slot(1, (_b[(37*%d)%%256:] + _b[:(37*%d)%%256]) * 600)' % (sd, sd), 10)
        inv = r.v('sentai.tpu.invoke_slot(1)', 6); h = r.v('sentai.tpu.output_hash(1)'); st = loop_stats(r)
        print('looped seed %d: invoke rc=%s hash=%s %s  k=%d batches=%d ev_skip=%d disarms=%d fail=%#x'
              % (sd, inv, h, 'OK' if h == ref[sd] else 'MISMATCH', st['k'], st['batches'], st['ev_skip'], st['disarms'], st['fail']))
        ok = ok and h == ref[sd]
        if st['disarms'] or st['dirty']:
            print('DISARMED by the fail-safe -> stop'); ok = False; break
    print('VERDICT t1b N=%d: %s' % (n, 'BIT-EXACT on %d distinct inputs' % n if ok and len(set(ref.values())) == n else 'FAIL'))


def t3(n=16, fps=30, secs=2):
    """Pipeline (camera path, the one that feeds the TPU) on deterministic sensor test patterns:
    fingerprints of output(0)/output(1) with the loop OFF, then armed, must match per pattern and
    differ between patterns.  Patterns: 1 = colour bars, 2 = HBAND.  Loop stays armed to the end
    (a stop mid-batch leaves the TPU inside the loop: never disarm or reload with k != 0)."""
    r = Repl('t3_n%d_k%d' % (n, fps))
    r.v('sentai.verbose(1)')
    print(r.v('sentai.version()'))
    if loop_stats(r)['k']:
        print('k != 0: fresh boot first'); sys.exit(2)
    r.q('sentai.camera.yuv_mode(1)', 5)
    print('init', r.v('sentai.camera.init(1, %d)' % fps, 60))
    print('load', r.v('sentai.tpu.load("%s")' % MODEL, 40))
    cam = r.v('sentai.camera.current_id()')
    snap = os.path.join(HERE, 'scene_b1771_cam%s.jpg' % cam)
    n_jpg = r.v('sentai.camera.save_jpeg("/diags/s274_scene.jpg", 85)', 20)
    import base64, re
    m = re.search(r"@@ (?:b')?([A-Za-z0-9+/=]+)", r.q('print("@@", sentai.fs.read_base64("/diags/s274_scene.jpg"))', 30))
    if m:
        open(snap, 'wb').write(base64.b64decode(m.group(1))); print('scene ->', os.path.basename(snap), n_jpg, 'B')

    def run(pattern):
        r.q('sentai.camera.test_pattern(%s, %d)' % (cam, pattern), 5); time.sleep(0.8)
        r.q('sentai.pipeline.infer_reset()', 5)
        r.q('print("START", sentai.pipeline.start(0.5))', 15); time.sleep(secs)
        r.q('print("STOP", sentai.pipeline.stop())', 15)
        ist = r.v('sentai.pipeline.infer_stats()')
        fp = r.v('(lambda a, b: (len(a), sum(a), sum(a[:4000]), sum(b), list(a[100:108])))'
                 '(sentai.tpu.output(0), sentai.tpu.output(1))', 15)
        ok = int(re.search(r"'ok': (\d+)", ist).group(1)); ms = int(re.search(r"'ms_sum': (\d+)", ist).group(1))
        fail = int(re.search(r"'fail': (\d+)", ist).group(1))
        return fp, ok, fail, ms / max(ok, 1)

    res = {}
    for arm in (False, True):
        if arm:
            a = r.v('sentai.tpu.loop("%s", %d)' % (BLOB % n, n), 15)
            print('arm loop N=%d -> %s' % (n, a))
            if a != '0':
                return
        for pat, name in (((1, 'bars'), (2, 'hband'), (2, 'hband2')) if not arm else ((1, 'bars'), (2, 'hband'))):
            fp, ok, fail, ms = run(pat)
            res[(arm, name)] = fp
            st = loop_stats(r)
            print('%-6s loop=%-3s frames %4d fail %d invoke %.1f ms | fp %s | loop k=%d batches=%d disarms=%d dirty=%d fail=%#x'
                  % (name, 'on' if arm else 'off', ok, fail, ms, fp, st['k'], st['batches'], st['disarms'], st['dirty'], st['fail']))
            if st['disarms'] or st['dirty'] or fail:
                print('STOP: fail-safe or invoke failures'); return
    r.q('sentai.camera.test_pattern(%s, 0)' % cam, 5)
    same = res[(False, 'bars')] == res[(True, 'bars')]
    diff = res[(False, 'bars')] != res[(False, 'hband')]
    drift = res[(False, 'hband')] != res[(False, 'hband2')]
    print('hband loop off vs off: %s (ISP drift reference, s262)' % ('DIFFER' if drift else 'same'))
    print('VERDICT t3 N=%d: %s' % (n, 'BIT-EXACT on colour bars (patterns differ)' if same and diff
                                   else 'FAIL bars_same=%s patterns_differ=%s' % (same, diff)))


if __name__ == '__main__':
    step, args = sys.argv[1], [int(x) for x in sys.argv[2:]]
    try:
        {'probe': probe, 'upload': upload, 't1': t1, 't1b': t1b, 't2': t2, 't3': t3}[step](*args)
    except Silent as e:
        print('WATCHDOG: board silent (%s).\n  -> wait 30 s (board WDOG) or: python3 scripts/flashtool.py -e sentai_runtime --ram' % e)
        sys.exit(3)
