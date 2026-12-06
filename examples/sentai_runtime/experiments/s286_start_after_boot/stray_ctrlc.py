"""EXP-s286: does a Ctrl-C sent near the END of one REPL line abort the NEXT line?
Each trial: run `sentai.rtos.sleep_ms(100)`, send 0x03 at a chosen offset, wait for the prompt, then run a
harmless probe line and look for KeyboardInterrupt in ITS output.  Usage: stray_ctrlc.py <trials> [double]"""
import sys, time, glob
sys.path.insert(0, "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch")
import sentai_repl as SR
n = int(sys.argv[1]) if len(sys.argv) > 1 else 60
double = len(sys.argv) > 2 and sys.argv[2] == "double"
r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0])
time.sleep(1.5); r.run("import sentai", wait=3.0); r.run("", wait=1.0)
hit_first = hit_next = 0; offs = []
for i in range(n):
    off = 0.085 + 0.002 * (i % 30)          # 85 .. 143 ms after sending the line
    r.ser.reset_input_buffer(); r.ser.write(b"sentai.rtos.sleep_ms(100)\r\n"); r.ser.flush()
    if double:   # first Ctrl-C aborts the line at once; the second arrives while the monitor task is in its 200 ms hold-off
        time.sleep(0.03); r.ser.write(b"\x03"); r.ser.flush(); time.sleep(0.02 + 0.005 * (i % 30)); r.ser.write(b"\x03"); r.ser.flush()
    else:
        time.sleep(off); r.ser.write(b"\x03"); r.ser.flush()
    time.sleep(0.5); first = r.ser.read(r.ser.in_waiting or 1).decode(errors="replace")
    probe = r.run("print('PROBE', %d)" % i, wait=2.0)
    a = "KeyboardInterrupt" in first; b = "KeyboardInterrupt" in probe or ("PROBE %d" % i) not in probe.replace("print('PROBE', %d)" % i, "")
    hit_first += a; hit_next += b
    if b: offs.append(round(off * 1000))
print("trials", n, "| interrupt landed in the sleeping line:", hit_first, "| NEXT line aborted:", hit_next, "| at offsets ms:", offs)
r.close()
