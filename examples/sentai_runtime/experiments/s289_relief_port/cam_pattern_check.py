#!/usr/bin/env python3
"""EXP-s289: camera label against picture content in the mode that is flown (ratio(1,1), one flip per sensor
frame), with the EXP-s251 oracle v2: both sensors show the OV5640 rolling colour bars, cam1 also the SDE
negative, so column 40 of a frame is a plateau of 255 (cam0) or 0 (cam1).  sentai.camera.peek_col(40) gives
one dequeued buffer with its two tags: the task tag (what every consumer gets; since 2026-12-05 the label
queued in the CSI driver = MUX owner one interrupt earlier) and the ISR tag (MUX owner at the interrupt that
completed the buffer; the tag EXP-s251 validated, in pairs mode).  EXP-s251 never checked content in
per-frame mode (T14 looked at the owner sequence only).  One consumer: the REPL.
Counts per block: content cam0 / cam1 / mixed, and for each tag how often it disagrees with the content.
STALL_MS=<ms>: a second series where the consumer pauses that long before each block.
Usage (system python3): [STALL_MS=500] cam_pattern_check.py [blocks=10] [frames per block=300]"""
import glob, os, sys, time
blocks = int(sys.argv[1]) if len(sys.argv) > 1 else 10; nper = int(sys.argv[2]) if len(sys.argv) > 2 else 300
sys.argv = [sys.argv[0], "g", "5.0", "3", "path"]
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "s287_local_map_forgetting"))
import capture_hi as CH
r = CH.CD.SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
def run(cmd, wait=8.0, raw=False):
    out = r.run(cmd, wait=wait)
    return out if raw else [x.strip() for x in out.splitlines() if x.startswith("PAT")]
try:
    print(run("import sentai; print('PAT init', sentai.camera.init(1, 45), sentai.version())", 60.0))
    print(run("sentai.camera.reg_write(0, 0x503D, 0xC0); sentai.camera.reg_write(1, 0x503D, 0xC0); e=sentai.camera.reg_read(1, 0x5001); v=sentai.camera.reg_read(1, 0x5580) & ~0x40; "
              "sentai.camera.reg_write(1, 0x5001, e | 0x80); sentai.camera.reg_write(1, 0x5580, v | 0x40); print('PAT oracle on', e, v)"))
    code = ("def blk(n):\\n t=[0]*7\\n for i in range(n):\\n  a,b,col,idx,ts,now=sentai.camera.peek_col(40)\\n  hi=0; lo=0\\n  for k in range(0,480,4):\\n   x=col[k]\\n   if x>200: hi+=1\\n   elif x<55: lo+=1\\n"
            "  c=0 if hi>100 else (1 if lo>100 else 2)\\n  t[c]+=1\\n  if c<2:\\n   if a!=c: t[3]+=1\\n   if b!=c: t[4]+=1\\n   t[5+c]=ts\\n return t\\n")
    out = run('exec("%s")' % code, 3.0, raw=True)
    if "Error" in out: print("definition failed:", out[-400:])
    print(run("sentai.camera.ratio(1, 1); x=blk(250); s=sentai.camera.stats(); print('PAT start', x[:5], 'unit', sentai.camera.ratio_unit(), 'phase', s['phase_us'], 'genlock', s['genlock_ok'], 'pretrim', s['pretrim_lines'])", 30.0))
    print("block: [content cam0, cam1, mixed, task tag wrong, ISR tag wrong] unit")
    for b in range(blocks):
        print(b, run("x=blk(%d); print('PAT', x[:5], sentai.camera.ratio_unit())" % nper, 8.0 + nper * 0.1), flush=True)
    if os.environ.get("STALL_MS"):                     # consumer pauses (frames queue up, the driver runs out of buffers), then a block
        ms = int(os.environ["STALL_MS"])
        print("after a consumer pause of %d ms: [content cam0, cam1, mixed, task tag wrong, ISR tag wrong] unit" % ms)
        for b in range(blocks):
            print(b, run("sentai.rtos.sleep_ms(%d); x=blk(%d); print('PAT', x[:5], sentai.camera.ratio_unit())" % (ms, nper), 10.0 + nper * 0.1), flush=True)
    print(run("print('PAT end', sentai.camera.stats())")[0][:900])
finally:
    try: r.reset_board()
    finally: r.close()
print("DONE, board reset to its mission script, USB closed")
