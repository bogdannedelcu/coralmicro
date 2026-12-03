# EXP-s274 — Instructions once on the board: loop the champion on the TPU scalar core (OP-S10-W24-T13)

**Status:** 🟢 steps A–D PASS on the board (2026-12-02, build 1771). Soak (E14a) and energy open. **Board** 58eb rev 1.1. **After the thesis.**

## Claim to test

The Edge TPU instruction stream (c2f_thick_yuv420: 7 898 words = 126 368 B) is re-sent on every invoke.
Wrapping the compiled program in a scalar-core loop (tinycoral `coral/loop.py`, oracle_lab
`INSTRUCTIONS_ONCE.md`: 4 extra words, `sync_init` + `scsync_init` inside the loop, bit-exact on the USB
stick for all six VGA YUV420 detectors) lets the board send it once per N frames. The per-frame USB
traffic drops from ≈635 KB to ≈509 KB.

## Prior work (checked 2026-12-02, not a duplicate)

- Stick, PC host (Oct 2026): 9.28 → 8.53 ms per frame for c2f_thick_yuv420 (−0.75 ms = the 126 KB at the
  stick's link rate, i.e. the instruction upload is fully serial with the rest of the invoke).
- Board: never run. `paper/coral_hostside.md` "Update 2026-11-01": "tracked as OP-S10-W24-T13 (not
  started)". No commit or experiment after 2026-11-02 touches it.
- Baseline on this board and build: EXP-s273 (build 1770): 30 fps → 30.00/s, 45 → 42.87/s, 60 → 41.45/s,
  invoke 20.0–21.0 ms.

## Prediction (written before the measurement)

Bytes per invoke (c2f_thick_yuv420): instructions 126.4 KB + input Y 307.2 KB + UV 153.6 KB + output
≈48 KB (c2f value from ch569w exp021; same detection head assumed) ≈ 635 KB. At the ≈35 MB/s measured
USB 2.0 bulk plateau (s258) that is ≈18.2 ms of the 21.0 ms invoke, leaving ≈2.8 ms compute + sync.

| | invoke | pipeline (camera 60 fps) | camera 45 fps |
|---|---|---|---|
| now (s273) | 21.0 ms | 41.5 /s | 42.9 /s |
| instructions once (predicted) | ≈17.4 ms (−3.6 ms) | **≈49–51 /s** (+2.3…3.1 ms prep overhead as in s273) | ≈45 /s (lockstep) |
| ceiling if the prep overhead were hidden | 17.4 ms | ≈57 /s | |

Falsified if the invoke drops by less than ~2 ms (instruction upload overlapped with compute on the
board, unlike on the stick) or if outputs are not bit-identical to the normal path.

## Plan

1. **Firmware (behind a knob, default off):** `sentai.tpu.loop(n)` — at load, patch the execution
   executable's instruction bitstream with the loop prologue/epilogue (port of `coral/loop.py`), refuse
   if > 15 800 words, multi-chunk or scratch. Upload instructions once; per frame send only the input
   tags (Y, UV) and read the output; re-send the program every n frames (completion interrupt).
   New error codes in `sentai_error.h` + `error_codes.csv`.
2. **Single verbose trial first** (agent.md rule 7): one camera frame, loop n = 4, compare each output
   with the normal invoke on the same frame (bit-exact).
3. **Speed:** the s273 ladder (`run_ladder.py`, scene snapshot at every rung) at 30 / 45 / 60 fps with
   loop off and on, fresh boot per rung, same build.
4. **Soak (E14a):** n = 1000, 100 000 frames at 45 fps, bit-exact spot checks every 1000 frames.
5. **Energy:** per-frame energy with the Applied Sciences protocol (FNB48P) at a fixed rate, loop off/on.

## Risks

- Wrong sync placement wedges the TPU (stick: frame 1 correct, then ~72 % wrong bytes); recovery on the
  board = PMIC power cycle (s257 `tpu.recover`).
- A wedged run poisons later runs: reflash/fresh boot between A/B arms (agent.md rule 9).


## Results (2026-12-02, build 1771, board 58eb rev 1.1)

### Firmware (uncommitted working tree)

- `libs/tpu/edgetpu_executable.cc`: `s_loop_prog` (256 KiB, `.sdram_bss`), size-keyed arming (chunk 0
  size + 64 B == looped size), frame 0 of a batch sends the looped program, frames 1..N-1 skip the
  instruction hint, `ReadEvent` only on frame N-1. Fail-safe: an invoke that fails while armed disarms
  the loop at the next entry and sets `dirty`; model load / recover (`sentai_tpu_desc_cache_invalidate`)
  disarms too. Default OFF.
- `bindings/modsentai_tpu.c`: `sentai.tpu.loop()` stats, `loop(path, n)` arm, `loop(0)` disarm,
  `loop(-1)` stats reset. QSTR regenerated (agent.md §6).
- Build note: `cmake -S . -B build` fails at `apply_sdk_patches.sh` since build 1756 (patch 0001's
  reverse check no longer matches after 0007 rewrote its context; every 0001 line except a 5-line
  comment block replaced by 0007 is present in the SDK tree, checked line by line). Configured with
  `-DSENTAI_SKIP_SDK_PATCHES=ON` (now cached in `build/CMakeCache.txt`). Pre-existing, not caused here.

### Steps (each bounded by a host timeout ≤ 150 s, REPL calls ≤ 15 s; no hang, no WDOG, no replug)

| step | what | result |
|---|---|---|
| A | `make_loop_blobs.py`: looped program offline + control-flow simulation | 7 894 → 7 898 words (48.2 % of imem), body 7 875, counter s23, body runs exactly N (2/4/16/1000) |
| t1 | N = 2 on the arena input (fixed) | no hang, events skipped as planned; hash check invalid (`output_hash` is slot-only → 0) |
| t1b | slot path with varying inputs | not possible: slots accept single-input models only (-4) |
| t3 N=2 | camera pipeline, sensor colour bars + HBAND, loop off then on | colour bars fingerprint **identical** off/on; invoke 20.0–20.4 → 18.5 ms |
| t3 N=16 | same | colour bars **identical** off/on, patterns differ; HBAND differs even off vs off (ISP drift, as s262) → **bit-exact on the deterministic pattern**; invoke 20.0–20.4 → **17.2 ms**; pipeline stop/start mid-batch (k = 4 → 8) continues correctly |

Input for the bit-exact check had to come through the camera: `tpu.load_image` does not feed the TPU
(s269 bug 2) and the slot API is single-input.

### Speed ladder with the loop (N = 1000), s273 method (`run_ladder.py --loop 1000 --out .`)

| camera | baseline s273 (b1770, loop off) | **loop on (b1771)** | invoke off → on | gain |
|---|---|---|---|---|
| 30 fps | 30.00 /s, 20.0 ms | **30.03 /s** (lockstep) | 20.0 → 17.0 ms | idle +3 ms per frame |
| 45 fps | 42.87 /s (95 %), 21.0 ms | **45.02 /s (100 %, every frame)** | 21.0 → 17.9 ms | +5.0 % (camera-bound now) |
| 60 fps | 41.45 /s (69 %), 21.0 ms | **47.26 /s (79 %)** | 21.0 → 18.0 ms | **+14.0 %** |

0 invoke fails, 0 URB desync, 0 disarms in every rung; each 45/60 rung crossed a batch boundary
(batches = 2: the program re-upload at frame 1000 works). Scene JPEGs at the start of every rung
(`scene_b1771_k*_cam*.jpg`): lab room, no person, teal cast (colour sets not re-applied after reset);
the 60 fps rung booted on **cam0**, the others on cam1 (throughput is scene/camera independent here).

### Against the prediction (written before the measurement)

- Invoke: predicted ≈17.4 ms (−3.6 ms); measured 17.0–18.0 ms (−3.0 to −3.4 ms). ✅
- Pipeline at 60 fps: predicted ≈49–51 /s; measured 47.3 /s. Lower than predicted: the prep overhead
  per frame grew (PXP 7.9 → 8.0 ms, cycle 21.2 ms = 1000/47.3) — the next limit is PrepTask + the shared
  bus, not the TPU invoke.
- The transfer model holds: the saved time equals the instruction bytes at the USB 2.0 rate.

## Open

- E14a soak: 100 000 frames at 45 fps with periodic colour-bar fingerprint checks.
- E14b imem edge (stick only).
- Energy per frame loop off/on (Applied Sciences protocol).
- Commit (operator decides), experiment.md / WBS T13 / diary entries.

## Step a/b: what limits 60 fps after the loop (builds 1772–1774, 2026-12-02)

All runs: 640x480 YUV420 dual-input, `c2f_thick_yuv420_int8`, loop N=1000, camera 60 fps,
InferTask throttle OFF (`target_fps(0)`; the firmware default 45 caps the TPU at 45/s), fresh
boot per run, 30 s steady window. Logs: `run_b177*_k60*.log`.

**a) InferTask breakdown (build 1772, GPT1 µs counters, `infer_stats()['us_*']`)**

| per frame | wait for prep | pre | invoke | NMS/decode | publish | sum |
|---|---:|---:|---:|---:|---:|---:|
| ms | 1.10 | 0.00 | 18.46 | 1.04 | 0.07 | 20.67 |

The "unexplained 2.1 ms" of the earlier tick-based estimate was the throttle (45 fps cap) plus
1.1 ms of InferTask waiting for PrepTask: with a single OCRAM input buffer, PrepTask could only
start the PXP repack of frame k+1 after SendInputs of frame k.

**b1) Real OCRAM ping-pong for VGA YUV420 (build 1773).** A VGA YUV420 frame (460 800 B) is
exactly half of the 921 600 B OCRAM `.tpu_input` buffer (sized for RGB), so the two ping-pong
slots are now two real buffers in OCRAM (no SDRAM involvement). `t3` on colour bars: BIT-EXACT,
loop on and off. Wait for prep drops 1.10 → 0.03 ms.

**b2) Decode/NMS in a separate PostTask on an output snapshot (build 1774, knob
`sentai.pipeline.async_post(1)`, default OFF).** Works (1636 jobs, 0 fallbacks) but is slower: the
48 KB output snapshot costs 1.87 ms (more than the 1.04 ms inline decode that reads the same bytes
once), and on the single Cortex-M7 the PostTask competes with PXP setup and the USB host (PXP
7.9 → 9.3 ms). Negative result, left OFF.

| build | change | TPU processed/s @ 60 fps camera | invoke (GPT1) | InferTask sum |
|---|---|---:|---:|---:|
| 1771 | loop only, throttle 45 | 47.26 | 18.0 | – |
| 1771 | loop, throttle off | 48.61 | 18.0 | – |
| 1772 | + µs counters | 48.61 | 18.46 | 20.67 |
| 1773/1774 | + OCRAM input ping-pong | **51.15 / 51.19** | 18.48 | 19.55 |
| 1774 | + async post (PostTask) | 48.32 | 18.89 | 20.80 |

**Conclusion.** InferTask is now 94% invoke (18.5 of 19.55 ms). 60/s needs invoke ≤ ~15.6 ms,
i.e. overlapping the input transfer of frame k+1 with the compute of frame k on the TPU (E1
double-buffer, own codegen); no further CPU-side reshuffling can reach it. Bus floor:
509 KB / 35 MB/s ≈ 14.5 ms → ~69/s.

## Task starvation check (builds 1775–1779, 2026-12-02)

Operator concern: with the throttle off, do the pipeline tasks (det_prep, det_infer, both
prio 2, `configUSE_TIME_SLICING 0`) starve the rest of FreeRTOS? Script:
`starve/starve_check.py` (fresh boot, 20 s window, raw GPT1 runtime counters via
`sentai.rtos.cpu_usage(1)`, REPL + HTTP `/api/ls/` round trips during the run, stack HWM, dmesg).
Logs: `starve/starve_*.log`.

| config (60 fps camera) | IDLE | det_infer | det_prep | camera_task | HTTP /api/ls/ median (idle → run) | crash |
|---|---:|---:|---:|---:|---|---|
| loop 1000, throttle off, no HTTP | 53.5 % | 21.4 % | 20.2 % | 4.1 % | – | no |
| loop off, throttle 45 | 59.1 % | 18.4 % | 17.5 % | – | 11.8 → 12.1 ms | no |
| loop off, throttle off | 59.1 % | 18.4 % | – | – | 12.2 ms | no |
| loop 1000, throttle 45 | 56.4 % | 19.6 % | – | – | 11.8 ms | no |
| loop 1000, throttle off (b1777–1779, 5 runs, 10–30 HTTP each) | 53.6 % | 21.2 % | – | – | 11.6–12.9 ms | no |
| loop 1000, throttle off (**b1776, 2 runs**) | – | – | – | – | – | **2/2 MemManage** |

**No starvation:** the CPU is idle more than half of the time even flat out; REPL (p1), health_led
(p1), lfs_task (p2) and the network stack are served and HTTP latency is unchanged. Stack HWM of
the pipeline tasks ≥ 439 words. The REPL round trip (~300 ms) is the host helper's poll period,
identical idle and running.

**Open bug (intermittent):** two MemManage faults on build 1776 with the same signature
(`PC=0x00023244` `flatbuffers::Table::GetOptionalFieldOffset`, LR in
`EdgeTpuExecutable::Invoke`, `BFAR=0xFFFE3E00`, `CFSR=0x82` DACCVIOL), at up = 33.8 s and 28.8 s,
during or right after the HTTP phase with the pipeline at 60 fps, loop on, throttle off. Disassembly:
`executable_->dma_hints()` returned NULL and `->hints()` was taken on it (0 − 0x1C200). Not
reproduced in the next 5 identical runs (1777 ×3, 1778 ×2; 1778 has the same layout as 1776).
Root cause unknown. Build 1777+ carries a guard: a NULL `dma_hints()` fails the invoke and records
task name, `this`, executable pointer, type, loop state and the first table words in
`g_sentai_tpu_nohint_diag[16]` (read with `sys.peek32`, address from `nm`). Next step: soak
(E14a) with HTTP traffic and the guard armed. Until then: keep the firmware default throttle
(45) and the loop OFF by default; the loop + throttle-off combination is an experiment only.

Also fixed on the way: `sentai.rtos.cpu_usage()` returned an empty list whenever the pipeline
ran (24-entry buffer < 27 tasks → `uxTaskGetSystemState` returns 0) and its percentages overflowed
32 bits after ~43 s of task runtime (µs × 100); now 32 entries and 64-bit math.

## Open crash: evidence that it is NOT loop-specific (added 2026-12-02 evening, after review R6)

The README above records the build-1776 faults (loop on, throttle off, HTTP). Two later faults with the
same mechanism happened with the loop OFF; they were only in logs until now:

| when | build | config | where it stopped | crash record (`/log/crash_655.log`, copy in `starve/crash_655.log`) |
|---|---|---|---|---|
| 14:2x soak `starve/soak_b1779_12min_loop0.log` | 1779 | loop OFF, throttle off, HTTP every 2 s, 60 fps | after 1,341 frames (~30–60 s) | `MEMMANAGE PC=0x00026A2A DACCVIOL BFAR=0xA5A5A5A9 up=33812ms r0=0` (TpuDriver::BulkOutTransferInternal, `this`=0xA5A5A5A5) |
| E09 trial `../s275_energy_vs_bytes/e09_try1.log`, arm A | 1782 | **thesis config: loop OFF, throttle 45, no HTTP**, 60 fps | ~8 s after pipeline start | `MEMMANAGE PC=0x00026A2A DACCVIOL BFAR=0xA5A5A5A9 up=63811ms r0=0` (same signature) |

Also in `crash_655.log`: a `USAGE_FAULT UNALIGNED PC=0x000232A0` (flatbuffers::Table::GetOptionalFieldOffset,
r0=0x630007F5, up=348811 ms by the tick clock) from the 12-min loop-ON soak on build 1779; loop state at the
fault was not recorded.

Reading: the corrupted values are the FreeRTOS stack-fill pattern (0xA5) in registers restored for
InferTask (this pointers, r0 = 0, LR = 0), i.e. a stack/context overwrite, independent of the instruction
loop. Not reproduced on demand: clean runs on the same builds include 36,124 frames / 12 min (loop on, no
HTTP, b1782), E09 arms A–D, the s276 ladders and s278. Root cause unknown; needs a hardware watchpoint
(J-Link not available). Whether the thesis firmware (build 1590) is affected is untested.
