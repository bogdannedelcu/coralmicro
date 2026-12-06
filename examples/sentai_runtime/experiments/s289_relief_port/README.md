# EXP-s289: `sentai_relief`, the plane + parallax height map as a C++ module (host parity first)

Port of the method selected in EXP-s287 (README 10.8 to 10.12; AgentNeon's `m16` "free sparse", in my
streaming form `s287_local_map_forgetting/m17_stream.py`) to plain C++ for the RT1176 M7:
`examples/sentai_runtime/sentai_relief.{h,cc}`. Objective unchanged: a height map of the ground with the
obstacles on it, from geometry only (no TPU), to choose a safe landing area.

State (2026-12-06): the module is written and runs on the host. **Not yet in the firmware build, no task, no
MicroPython binding, nothing on the board.**

## What the module is

- No OS, no heap, no I/O. All state in one caller-supplied arena of 1 519 732 bytes (SDRAM on the board):
  ring of 32 frames at 160x120 (614 kB), height histogram 128 x 128 cells x 44 bins of 0.1 m (721 kB), work
  buffers. Stack use of the solving call about 16 kB (arrays of 220 corners).
- No OpenCV: own Shi-Tomasi corners (up to 220, 5 px apart), rigid warp by the pose prior, 3-level pyramid
  Lucas-Kanade 11x11 both ways, 4-point RANSAC homography (100 fixed iterations, then two least-squares
  refits), Huber fit of one height per corner over up to 10 neighbours.
- Causal: neighbours are only frames before the keyframe (the ring). Every 4th frame is a keyframe.
- Every loop bounded by the `SENTAI_RELIEF_*` constants; every skipped pair / keyframe counted in the stats.

## Host parity (`relief_run.py <tag>`, scorer of EXP-s287, 90th percentile per cell; `parity.log`)

| Flight | camera constants | Python reference `m17` (ring 30) | C++ module |
|---|---|---|---|
| s4 (blind for the method) | nominal | 0.876 | 0.868 with 3 pyramid levels; **0.877 with 2** (found 84 % / away-false 2.5 % at 0.4 m; 68 % / 0.6 % at 0.8 m) |
| s3 | pixel offsets (4.00, -10.69) from `neon/cam0_tilt_c1.json` | 0.863 | 0.869; **0.865 with 2** |
| s2 | same | 0.890 (0.875 with a ring of 31, AgentNeon's run) | 0.854; **0.877 with 2** |

Host cost (x86, `-O2`, one core): 12 to 19 ms per solved keyframe, maximum 33 ms. The M7 cost is not known;
it must be measured on the board.

## Findings on the way

- AgentNeon's memory figure (88 kB) left out the frame store: his neighbours came from 55 frames before AND
  after the keyframe. With past frames only and a ring of 30 the score holds (s2 / s3 / s4: 0.890 / 0.863 /
  0.876 against 0.893 / 0.868 / 0.873 with 55); with 6 neighbours instead of 10 it drops by about 0.03.

## Next

1. Board task (FreeRTOS, C++), fed by the nadir frames at 320x240 (2x2 mean) with the pose 0.25 s before the
   frame tick; MicroPython binding only start / stop / stats / cell query; error codes appended to
   `error_codes.csv`; SIM stub. Needs the operator's agreement before flashing.
2. Measure milliseconds per keyframe on the M7; then choose corners / neighbours / keyframe step.
3. Done: the s2 gap was the third pyramid level (40x30), found by AgentNeon (`agent2/cpp_audit/`) and
   reproduced here; the tracker now uses 2 levels. His other measured cuts, not rerun by me: 160 corners costs
   almost nothing, 8 neighbours costs about 0.02 on s3.

## Files

`relief_host.cc` (harness), `relief_run.py` (export, run, score), `parity.log`.
Build: `g++ -O2 -Wall -Wextra -Werror -std=c++17 -o relief_host relief_host.cc ../../sentai_relief.cc`.
