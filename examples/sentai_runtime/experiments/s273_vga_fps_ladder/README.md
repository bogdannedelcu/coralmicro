# EXP-s273 — VGA fps ladder 30 → 45 → 60 with the thesis champion on board rev 1.1

**Board** 58eb (rev 1.1, SD card), **build** 1770 (flash), **date** 2026-12-02, one camera
(cam0), native YUV (`camera.yuv_mode(1)`), 640×480, model `c2f_thick_yuv420_int8_edgetpu.tflite`
(951 136 B, from `/models` on the SD card). **After the thesis** (thesis cut-off 31 Aug 2026).

**Question** (operator): what detection rate does the champion reach with the camera at 30, then
45, then 60 fps? Climb only while the previous rung is clean.

## Method

`run_ladder.py`: per rung a fresh boot (`sentai.sys.reset()`), `yuv_mode(1)`, `camera.init(1, fps)`,
AEC night mode off, CSI frame counter (`CR3.FRMCNT`) idle rate over 4 s, `tpu.load`, one invoke
(parameter upload), a discarded 6 s warm-up run, then the s264 steady-state window: with the
pipeline running, CSI FRMCNT and the InferTask `ok` count are read in one REPL statement at t0 and
t1 (30 s apart). Clean = 0 invoke fails and 0 URB timeouts.

## Results (`results_b1770_k30/k45/k60.txt`, logs `run_b1770_k*.log`)

| camera key | camera (CSI) | **TPU processed** | processed / captured | invoke ms | PXP ms | grab wait ms | fails | URB desync / stale |
|---|---|---|---|---|---|---|---|---|
| 30 | 30.00 /s | **30.00 /s** | **1.000** | 20.0 | 5.0 | 12.4 | 0 | 0 / 0 |
| 45 | 45.05 /s | **42.87 /s** | 0.952 | 21.0 | 7.4 | 0.1 | 0 | 0 / 0 |
| 60 | 60.03 /s | **41.45 /s** | 0.690 | 21.0 | 7.9 | 0.5 | 0 | 0 / 0 |

All three rungs clean: 0 invoke fails, 0 URB desync, health all True.

## Reading

- **30 fps: lockstep.** Every camera frame reaches the TPU; PrepTask idles 12.4 ms per frame waiting
  for the next one.
- **45 → 60 fps: invoke-bound plateau at ~41–43 det/s.** The invoke is 20–21 ms (≈ 1000/21 = 47.6/s
  ceiling) plus the prep hand-off. A faster camera adds nothing: at 60 fps the TPU rate drops slightly
  (42.9 → 41.5) and PXP grows 7.4 → 7.9 ms, consistent with more CSI traffic on the shared bus
  (hidden gems class A).
- vs s257 (build 1705, rev 1.0, 2026-10-31): c2f_thick_yuv420 was 23.0 ms / 39.4 fps at 45 fps; now
  21.0 ms / 42.9 fps. vs thesis (Drones paper): 40.5 det/s.
- **Next lever: instructions once (E14 / OP-S10-W24-T13).** The invoke re-sends ≈126 KB of instructions
  (7 898 words). At ≈35 MB/s that is ≈3.6 ms of the 21 ms (our estimate, not measured). Removing it would
  bring the invoke to ≈17.4 ms, a ≈57/s ceiling; the 60 fps rung is the one that would show it.

## Scene snapshot

`scene_cam1_b1770_after_runs.jpg` was taken on 2026-12-02 right **after** the three rungs (the runner
did not take one yet), on the camera the pipeline used (`current_id()` = 1). It shows the lab room
(shelves, wall, ceiling light), no person and no target, and a strong teal/magenta cast: the s265
colour register sets are not re-applied after `sys.reset()`, and cam1 has the known field-position
colour anomaly. Throughput does not depend on scene content; detection counts from this run mean
nothing. From now on `run_ladder.py` saves `scene_b<build>_k<fps>_cam<id>.jpg` at the start of every
rung (after `camera.init`, before `tpu.load`).
