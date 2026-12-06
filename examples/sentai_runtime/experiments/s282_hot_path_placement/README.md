# EXP-s282: where the fast tasks run and what they touch -- sampling profile  (2026-12-06)

Question: is the code and data of the high-rate tasks placed in the right memory, with the right cache setting?

Method: a diagnostic build (`pc_sampler.patch`, not in the release code) samples the program counter, the
caller (stacked LR) and the running task every 487 us from GPT1 output compare 3, 32 768 samples = 16 s.
`pc_profile.py <label> vga|geom|sxga` runs a scenario, dumps the samples over the REPL and prints the share
of time per task, per function and per code region.  Board on USB, on the ground.  Limits: the sampler runs at
interrupt priority 5, so critical sections and handlers at priority 0..4 are seen only at their exit; the
`.txt` reports were made with the ELF of the sampled build (the `.json.gz` raw samples need that same ELF).

## Memory map and cache setting (read back from the MPU, build 1934)

| region | address | cache | what is there |
|---|---|---|---|
| ITCM 256 KB | 0x00000000 | none needed (single cycle) | 246 KB code, 11 KB free |
| DTCM 256 KB | 0x20000000 | none needed | 227 KB data, about 26 KB free |
| OCRAM 1 MB | 0x20240000 | write-back cached | USB host code 13 KB, `.tpu_input` 921 600 B, `.ocram_bss` 19 KB, 78 KB free |
| rpmsg shared | 0x2033C000 | Device | M7/M4 shared flow frame |
| SDRAM low 32 MB | 0x80000000 | write-back cached | heap 13 MB, code 1.3 MB, `.sdram_bss` 6.4 MB, `.sdram_noinit` 11.6 MB |
| SDRAM high 32 MB | 0x82000000 | not cached (EXP-s281) | camera frame buffers, SXGA TPU staging |

`.tpu_input` is one 921 600 B buffer; in YUV420 mode it is used as two 460 800 B slots (PXP fills one while
USB sends the other), in RGB mode as one frame.  At SXGA it is idle (the staging pair is in SDRAM high).

## Where the time goes (share of total CPU)

VGA 45 fps camera, detection 33 fps, flow on (`vga_b1937.txt`):

| task | CPU % | rate | code | hot data | finding |
|---|---|---|---|---|---|
| flow_pub | 42.7 | 33 Hz | ITCM 73 %, SDRAM 26 % (CMSIS FFT) | 64 KB+ of float buffers in cached SDRAM | 7.6 % in three 32 KB `memcpy`; 13.2 % `compute_at`; 10.5 % `fft2d` (transposes); FFT kernels 11 % |
| det_infer | 15.5 | 33 Hz | ITCM 95 % | TPU output on the SDRAM heap, tensors in the SDRAM arena | 9.2 % is `OutputLayer::Relayout` copying 36 KB; 0.6 % cache clean of `.tpu_input` in `USB_HostSend` |
| det_prep | 6.8 | 33 Hz | ITCM | `.tpu_input` (OCRAM), camera frame (not cached) | 3.6 % in PendSV + 0.7 % in the PXP wait loop (yield spin); 0.9 % cache maintenance on `.tpu_input` |
| link_tx | 2.8 | telemetry | SDRAM 98 % | geom tables in SDRAM | 2.5 % is `sentai_geom_stats` scanning three whole tables, with the mapper idle |
| console, link_rx, UsbHostTask | 3.3 | | ITCM / OCRAM | | nothing notable |
| IDLE | 28.4 | | | | |

Busy time by code region: ITCM 72.5 %, SDRAM 21.1 %, in a handler 6.2 %, OCRAM 0.2 %.

SXGA 15 fps (`sxga_b1937.txt`): det_prep 53.0 %, of which 41.3 % in PendSV and 9.2 % in
`sentai_pxp_wait_complete` -- the task spins on `taskYIELD` while the PXP hardware works.  det_infer 11.2 %
(Relayout 6.8 %).

VGA + mapper stepped at about 30 Hz (`geom_b1937.txt`): the geom code takes 15.4 % CPU, 98 % of it running
from SDRAM (`sentai_geom_step` 25 %, `solve_cam0_resid` 24 %, `land_get_or_create` 15 %, `res_accumulate` 8 %).

## Experiments

- `OutputLayer::Relayout` with an inline loop instead of a `memcpy` call per cell (build 1938): no change
  (10.7 % vs 9.2 %).  The cost is the memory traffic, not the call.  Reverted.
- Raw TPU output buffers in OCRAM instead of the SDRAM heap (`tpu_output_in_ocram.patch`, build 1939, pool
  use read back = 48 000 B): Relayout 9.2 -> 6.0 % CPU, det_infer 15.5 -> 13.7 %.  One run; not adopted yet.
- (EXP-s281) CMSIS FFT kernels SDRAM -> ITCM: no change.

## Reading

1. Code placement is not the problem: 72 % of busy time already runs from ITCM, and moving a small hot
   SDRAM loop to ITCM measured nothing.  The geom code is the one large hot block still in SDRAM; not yet
   tested in ITCM (needs about 12 KB, ITCM has 11 KB free).
2. Data placement is: copying 36 KB of TPU output costs about 2.8 ms per frame when both ends are in SDRAM,
   far more than the instruction count explains.  The same applies to the flow buffers (64 KB working set
   against a 32 KB D-cache) and the geom tables.  The note in `flow_phase_corr.cc` that OCRAM made resets
   worse (s240) predates the SEMC queue-B fix and should be re-tested.
3. Cache maintenance on `.tpu_input` costs about 1.5 % CPU at VGA for a buffer the CPU never touches in
   YUV mode.  Making it non-cacheable needs a free MPU region (regions 11-14 can be merged) and an aligned
   layout; in RGB int8 mode the CPU does touch it (quantisation in place).
4. The PXP wait is the largest single waste: 4.3 % CPU at VGA, 50 % at SXGA.

## Not done

- No direct per-region memory speed benchmark under pipeline load (would turn point 2 into numbers).
- Task stacks and DTCM contents were not profiled (data addresses are not sampled).
- Only the ground scenario; NavTask and GeomTask in flight were not sampled.

## Second pass after the EXP-s283 fixes, TPU active (build 1945 = 1944 + sampler + GeomTask slot reference)

The mapper works only above 2.6 m, so on the ground GeomTask idles (`full_b1945.txt`, `fullnoflow_b1945.txt`:
geom 0.0 %).  To load it, `geom` / `geomnoflow` step the same C++ code from the REPL with synthetic poses
(it then shows under `mp_repl`).

| scenario | idle | flow_pub | det_infer | det_prep | mapper | fps |
|---|---|---|---|---|---|---|
| detection + flow, mapper idle (`full`) | 42.7 | 37.0 | 13.8 | 2.6 | 0 | 37.2 |
| detection, no flow, mapper idle (`fullnoflow`) | 81.6 | - | 11.7 | 3.2 | 0 | 40.7 |
| detection + flow + mapper stepped (`geom`) | 20.3 | 36.8 | 13.4 | 2.6 | 23.1 | 34.2 |
| detection + mapper stepped, no flow (`geomnoflow`) | 41.9 | - | 11.4 | 3.1 | 39.3 | 39.4 |

(The stepped mapper runs as fast as the loop allows, so it did 133 pairs without flow against 91 with it;
its share is not a fixed cost per pair.)

- The mapper does not use the flow result.  It only needed the 80x60 grey slot, which nothing but
  `flow.start()` enabled.  GeomTask now holds its own reference (EXP-s284), so mapping runs with flow off:
  133 pairs processed in `geomnoflow`.
- The mapper is now the largest consumer and runs 96 % from SDRAM: `land_get_or_create` 27.5 % of its time
  (a hash lookup per pixel), `sentai_geom_step` 22 %, `solve_cam0_resid` 18 %.
- det_infer: Relayout is still 37 % of the task (4.2 % CPU).
- A real GeomTask profile needs a flight (pose above 2.6 m); not done.
