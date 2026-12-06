# EXP-s283: fixes for the waste found by the EXP-s282 profile  (2026-12-06)

Board 58eb on USB, on the ground.  Each step measured with `../s281_ncamera_nocache/perf_measure.py`
(20 s windows, two runs; all in `results.jsonl`).  CPU shares are percent of total.

| step | build | change | effect |
|---|---|---|---|
| 1 | 1941 | PXP wait blocks on the completion interrupt (was a `taskYIELD` poll) | VGA: det_prep 6.8 -> 2.5 %.  SXGA: det_prep 53 -> 1.2 %, idle 30 -> 74.7 %, 12.65 -> 14.3 fps |
| 2b | 1942 | flow: pointer swap instead of 32 KB spectrum copies; pass-through averaging compiled out | flow_pub 42.7 -> 35.0 %, idle 32.8 -> 40.5 % |
| 2a | 1943 | raw TPU output buffers from a 60 KB OCRAM pool (heap fallback) | det_infer 15.3 -> 13.1 %, 36.8 -> 38.2 fps |
| 4 | 1944 | link_tx builds the geom status only when the pair counter moved | link_tx 2.8 -> 0.3-0.5 % |

End state, build 1944: VGA45 + flow idle 43 % (was 28 %), about 39 fps (was 33.4); SXGA15 idle 87 % (was 30 %),
15.6 fps (was 12.65).

Step 4 was a logic defect: the "every 1.8 s" heartbeat refreshed its timestamp only when the pair count
changed, so with the mapper idle the three table scans ran on every pass of the task loop.

Checks: `host_flow_equiv/run.sh <old-rev>` (old vs new flow source on a moving synthetic scene: 966 results,
790 with motion, identical); `stress_b1944.log` (s280 geom stress under TCP load, 4 x 90 s, all survived,
600-640 iterations per run against 440 on build 1934).  Not flown.

Not done -- step 3, `.tpu_input` non-cacheable (about 1.5 % CPU at VGA in YUV mode): needs three MPU
regions, merging the peripheral regions, a fixed address for the buffer, and it would slow the RGB and
legacy modes where the CPU writes the buffer (in-place quantisation of 921 KB).  Left for a decision.

Rule added to `agent/embeded.md` (11, "Event first, never spin").  The other yield/poll loops were reviewed:
`sentai_prep.cc` polls only in the SIM build; the chase loops have no interrupt to wait on (commented,
opt-in mode); `camera.cc` and `aruco_bench.cc` PXP polls are a legacy helper and a benchmark.

Seen once, not reproduced: right after flashing build 1942 the flow publisher reported not running in one
check; two later checks and all measurements were normal.
