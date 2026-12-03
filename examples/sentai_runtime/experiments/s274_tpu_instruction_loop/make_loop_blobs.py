#!/usr/bin/env python3
"""EXP-s274 step A (host only): build the looped execution bitstream of a model with tinycoral's
coral/loop.py and check it offline (control-flow simulation). Writes blobs/<model>.loopN.bin.

Usage: python3 make_loop_blobs.py [--model PATH] [--n 2,4,16,1000]
"""
import argparse, hashlib, os, sys
sys.path.insert(0, os.path.expanduser('~/work/edgetpu/tinycoral'))
from coral.executable import load_edgetpu_tflite  # noqa: E402
from coral.loop import looped, check  # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__))
DEF = os.path.expanduser('~/work/ch569w/experiments/exp021_yolov5_640_board/models/c2f_thick_yuv420_int8_edgetpu.tflite')

ap = argparse.ArgumentParser(); ap.add_argument('--model', default=DEF); ap.add_argument('--n', default='2,4,16,1000')
a = ap.parse_args()
exe = next(e for e in load_edgetpu_tflite(a.model) if e.type == 'EXECUTION_ONLY')
assert len(exe.bitstreams) == 1 and exe.scratch_size == 0, 'not loopable: chunks/scratch'
assert not any(h.kind == 'dma' and h.desc not in ('INPUT', 'OUTPUT') for h in exe.hints), 'streamed params/scratch'
raw = exe.bitstreams[0].data
stem = os.path.basename(a.model).replace('_edgetpu.tflite', '')
print('%s: original %d B = %d words, sha1 %s' % (stem, len(raw), len(raw) // 16, hashlib.sha1(raw).hexdigest()[:12]))
print('hints:', exe.hints)
for n in [int(x) for x in a.n.split(',')]:
    prog, info = looped(raw, n)
    c = check(prog, n, info)
    out = os.path.join(HERE, 'blobs', '%s.loop%d.bin' % (stem, n))
    open(out, 'wb').write(prog)
    print('N=%-5d %d B = %d words (%.1f%% of 16384) | body %d words, counter s%d, branch %d | sim: body ran %d x, counter %d | %s'
          % (n, len(prog), len(prog) // 16, 100 * len(prog) / 16 / 16384, info['body_words'], info['counter_reg'],
             info['branch_off'], c['body_runs'], c['counter_final'], os.path.basename(out)))
