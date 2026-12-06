# EXP-s286: "pipeline does not start after boot" and a hung console  (2026-12-06)

Trigger: three one-off anomalies seen today on the first pipeline start after a flash or reset (0 fps on
build 1946, flow publisher not running on 1942, `LOAD -1` at SXGA), then a board with a dead console.

## Found: `sentai.tpu.csr_errors()` hangs the REPL task while the pipeline runs  -- fixed, build 1948

`EdgeTpuManager::DumpTpuErrorCsrs()` took the manager mutex with an unbounded `MutexLock`; with the detection
pipeline running it never gets it.  The REPL task blocks for good: ping, link heartbeat and USB enumeration
stay alive, the console is dead, no watchdog fires (it only watches the scheduler).  Reproduced 3 of 3 with
`start_diag.py <label> - - csr`; `urb` alone does not hang.  The function dates from 2026-06-26, so this is
not a regression of today's work; my new diagnostic script was the first to call it under load.

Fix: wait at most 200 ms, print "TPU busy" and return.  Check on build 1948: the call returns and the
script reaches its end.  Five other `MutexLock lock(mutex_)` sites in `edgetpu_manager.cc` still wait
without bound (not changed).

Recovery without a replug worked every time: `flashtool.py -e sentai_runtime` over USB.

## Boot and reset

`reset_loop.sh` (start pipeline + flow, `sentai.sys.reset()`, wait 14 s, repeat): 12 of 12 cycles good
(`loop2.log`, `loop3.log`), pipeline started 8.5 to 17 s after boot.  The reset path itself did not hang.

## Not explained

The three anomalies did not reproduce.  Hypothesis tested and not supported: a stray Ctrl-C from the test
helper's burst aborting the next REPL line (`stray_ctrlc.py`: 0 of 60 single, 0 of 30 double).
`/log/crash_prev.txt` holds a DACCVIOL in det_infer in the extended fault format (added in the night of
5 to 6 December); it looks like the SEMC queue-B defect but the file carries no date.
