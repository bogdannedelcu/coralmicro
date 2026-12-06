#!/usr/bin/env python3
"""EXP-s288: read the pose stream rates the board measures (build >= 1954) and the loss on the wire.
Usage: rate_check.py [secs=6]"""
import ast, glob, sys, time
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1); r.run("import sentai", wait=2)
def q(cmd):
    o = r.run("print('T|', %s)" % cmd, wait=5); l = [x for x in o.splitlines() if x.startswith("T|")]
    return ast.literal_eval(l[-1][2:].strip())
print("build:", q("repr(sentai.version())"))
a = q("sentai.link.pose(2)"); t0 = time.time()
R = []
while time.time() - t0 < secs:
    time.sleep(1.0); R.append(q("sentai.link.pose(1)"))
b = q("sentai.link.pose(2)"); dt = time.time() - t0
for x in R: print("  arming allowed %d | attitude %.1f Hz, local position %.1f Hz, global position %.1f Hz | newest message age %d / %d / %d ms | rate requests %d, stream-off commands %d" % (x[:7] + (x[7] & 0xFFFF, x[7] >> 16)))
fr, lost, by = b[0] - a[0], b[1] - a[1], b[2] - a[2]
print("wire: %.0f PX4 frames/s decoded, %.0f/s lost (%.1f %%), %.0f B/s" % (fr / dt, lost / dt, 100.0 * lost / max(1, fr + lost), by / dt))
print("arm command now returns:", q("sentai.link.command(1, 1, 400, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)"), "(disarm, always allowed)")
r.close()
