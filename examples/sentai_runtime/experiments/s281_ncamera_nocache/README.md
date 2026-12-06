# EXP-s281: non-cacheable camera region, and memory-access / instruction anti-patterns  (2026-12-06)

Board 58eb on USB REPL, on the ground.  `perf_measure.py <label> [secs] [sxga]` starts the detection
pipeline (TPU on; VGA45 with flow, or SXGA at 15 fps) and prints fps, per-frame prep stage times and the
CPU share of every task over a 20 s window.  All runs are in `results.jsonl`; two runs per variant, the
two always agree to 0.1-0.3 points.

## 1. Camera region without cache  ✅ adopted (build 1934)

`m_ncamera` (0x82000000, frame buffers and the SXGA TPU staging) was called non-cacheable but MPU region 9
mapped all 64 MB of SDRAM write-back, so every frame paid an invalidate at get and a clean+invalidate at
return over the whole frame (1.23 MB at VGA, 4.9 MB at SXGA).  Now region 9 covers the lower 32 MB only
and region 1 (the 512 MB SEMC background, was Device) is normal non-cacheable; `camera.cc` skips the
maintenance for buffers at or above 0x82000000 (`nc_region.patch` is the change as first measured).

| | VGA45 cached | VGA45 no cache | SXGA15 cached | SXGA15 no cache |
|---|---|---|---|---|
| pipeline fps | 33.3 | 33.9 | 12.7 | 12.65 |
| frame get (ms) | 0.72 | 0.10 | 2.42 | 0.07 |
| camera_task CPU % | 3.1 | < 0.3 | 4.1 | < 0.3 |
| idle CPU % | 21.9 | 23.7 | 26.9 | 30.3 |
| PXP stage (ms) | 11.7 | 12.2 | 57.5 | 57.3 |

Small but free: 2-3 points of CPU; no fps at SXGA (the limit is elsewhere).  The +0.5 ms on the VGA PXP
stage is not explained.  CPU readers of a frame still work (`camera.save_jpeg` 165 ms, `peek_row`); their
speed before the change was not measured.

## 2. Fixes measured on the board (VGA45 + flow, same script)

| build | change | flow_pub CPU % | idle CPU % | fps |
|---|---|---|---|---|
| 1927/1929 | baseline | 46.3 | 21.9 | 33.3 |
| 1930 | A: word-wise `memcpy`/`memset`/`memmove` in ITCM (`sentai_memfast.c`) | 41.6 | 26.8 | 33.5 |
| 1931 | + C: `sqrtf`/`fabsf`/`floorf`/`roundf` as FPU instructions (`sentai_fastmath.h`) | 41.3 | 27.0 | 33.5 |
| 1932 | + B (quant tail fix) + camera region without cache | 42.6 | 28.6 | 34.5 |
| 1933 | + CMSIS FFT kernels moved from SDRAM to ITCM | 42.8 | 28.5 | 34.4 |

- **A.** The linked libc copy routines were the newlib-nano byte loops (4 instructions per byte).  Host
  test: 221 692 cases against libc, guard pages, ASan/UBSan.
- **B.** `sentai_quant_uint8_to_int8` wrote up to 28 bytes past the buffer and left the tail unconverted
  when the length was not a multiple of 32 (latent: 921 600 and 460 800 are).  Host test fails on the old
  code from length 4, passes on the new.
- **C.** With `-fno-builtin` these were real libm calls (libm is linked into SDRAM).  Host replay of
  `sentai_geom.cc` on all s280 datasets is byte-identical before and after.  The geom stress loop
  (`s280/reset_repro_runs.sh`) went from 360 to 440 iterations per 90 s with A+B+C, 4 of 4 runs survived.
- **FFT kernels in ITCM: no effect** (build 1933), reverted.  A small hot loop in SDRAM runs from the
  32 KB I-cache; moving code to ITCM is worth it only for code that does not stay cached.

## 3. Found, not fixed (ranked by expected gain; V = verified in code or binary, R = reported by the code survey only)

1. V `sentai_pxp_wait_complete` (`sentai_runtime.cc`) busy-polls the PXP with `taskYIELD`: det_prep shows
   53 % CPU at SXGA while the PXP hardware does the work, and lower-priority tasks get nothing meanwhile.
   Use the PXP completion interrupt and a semaphore.
2. V All hot files are built `-Os -fno-builtin`; per-pixel helpers in `sentai_geom.cc` are real calls.
   Try `-O2` on the hot files.
3. V flow_pub is still 42 % CPU at VGA: `flow_phase_corr.cc` does four 32 KB transposes per frame, three
   32 KB copies that a pointer swap removes (`ALPHA = 1.0` makes the averaging a pass-through), pushes
   real data through a complex FFT, and its 64 KB working set in SDRAM is twice the D-cache.
4. R int8 RGB models: two XOR-0x80 passes over 921 KB that cancel (quantisation, then
   `TransformSignedDataType` in `Invoke`).
5. R PXP -> USB staging buffers get three cache maintenance passes per frame the CPU never needs.
6. R No invalidate after a USB bulk-IN completes (correctness, cacheable destination).
7. R Geom SAD searches are scalar with per-pixel branches (`USADA8` applies); one hash lookup per pixel in
   the residual accumulation.
8. R Hot task stacks in SDRAM while DTCM holds about 120 KB of cold data.
9. V ITCM holds about 20 KB of run-once code (`real_main`, `app_main`, clock/pin/SEMC init, TPU and camera
   init, `scanf` family, two TPU debug tables); given the FFT result this matters only if ITCM runs out.
