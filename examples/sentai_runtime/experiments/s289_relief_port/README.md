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

## Fast form and console export (2026-12-06, builds 1963-1965)

Speed-up variants were measured by AgentNeon (`s287.../agent2/cpp_opt`) and reproduced here from an
unchanged copy (`neon_opt/`, log `neon_opt/verify.log`). Adopted preset "C3": no image warp and no pyramid
(the neighbour is sampled on a grid rotated by the pose prior), keyframe templates computed once, 9x9
window, at most 8 iterations, backward pass warm-started, RANSAC 60 iterations with early stop. The first
form is kept as `sentai_relief_v1_warp_lk2.cc.txt`. The solver file is built with -O2 (-O3 does not fit
the OCRAM section).

| q90 AUC | s2 | s3 | s4 (blind) | r4 (short path) |
|---|---|---|---|---|
| first form (warp, 2 levels, 11x11, 20 iterations) | 0.879 | 0.850 | 0.870 | 0.829 |
| fast form C3 (firmware file) | 0.883 | 0.872 | 0.867 | 0.850 |

Board, same short path (logs `fly_r4.log`, `fly_r5.log`, `r4_host_vs_board.log`):

| Flight | Build | Wall / CPU per keyframe | Frames dropped | Board map AUC |
|---|---|---|---|---|
| r3 | 1962 first form | 0.69 s / 0.31 s | 20 % | 0.776 |
| r4 | 1962 first form + SD recorder | 0.92 s / 0.32 s | 61 % | 0.786 (host on the same frames: 0.829) |
| r5 | 1965 fast form | 0.34 s / 0.15 s | 0 | 0.812 |

Open: the board map is about 0.04 below the host on the same flight; the short path itself scores
0.83-0.85 on the host, below the long flights.

Console export: `sentai_relief_pop_dirty_chunk()` cuts the grid into 8 x 8 cell (4 x 4 m) chunks; the link
task sends a changed chunk at most every 2.5 s as chunk ids 1000.. in the existing `#0 EVT C` / `#0 EVT V`
protocol (obstacle boxes from 0.4 m, ground slabs for free cells), only when the old voxel engine has
nothing to send. Flight r5: the web console held 371 boxes (210 obstacles) in 22 chunks at landing.

## Board-vs-host gap explained, plaza reference (2026-12-06, build 1966)

AgentNeon's audit, reproduced: the board centred the grid on the raw take-off position, so its cells were
offset against the 0.5 m truth grid (host C3 on r4: 0.752 with the board's origin, 0.850 with a snapped
one). Fixed: origin snapped to the cell size; the pose attached to a frame is interpolated in a history
stamped with the pose time. Flight r6: board map 0.835, no frames dropped (`fly_r6.log`).
Console export uses the 85th percentile (false obstacle cells 25.5 -> 19.8 % on r4 at the same AUC).

`truth_heightmap.py` scans the simulator's nadir depth camera over the plaza with the drone on the ground
(camera restored afterwards) -> `truth_plaza.npz`; `plaza_compare.py <tag>` compares a board map with it
(`plaza_r6.png`): 81 % of obstacle cells found, 24 % of free cells flagged at 0.4 m; the board maps 3.6 %
of the scanned plaza (nadir camera only). `truth_cubes.py` draws the flight-snapshot truth as cubes.

## Forward camera, first prototype (2026-12-06)

`cam1_check.py`: AgentNeon's cam-1 ground model is as self-consistent as the nadir model (ground tracks
13-23 % of the baseline apart on r4 / s2 / s3; nadir 14-19 % in the same test, limited by the pose).
`relief_run_cam1.py`: cam-1 frames are resampled into a nadir view of the ground ahead and go through the
unchanged solver with other camera constants. Solver change: the yaw prior turns about the principal
point. Untuned: r4 AUC 0.731 (769 cells; nadir 0.850, 623 cells), s3 0.744; false obstacle cells away from
obstacles 20-32 % at 0.4 m. Most frame pairs are still rejected (tracking, plane fit, scale gate). Not on
the board yet.

### Forward camera, findings so far (host only)

- Ground pixels of the rectified view must be square (KV = 0.75 KU): the solver turns the image rigidly.
- Scale check corrected (AgentNeon): it assumed the image centre is the pivot of a yaw turn.
- `cam1_prior_check.py`: after the pose prior the residual shift is 1.6 px in the rectified view (nadir
  2.2 px), also in turns.
- Frame pairs with a large yaw change spoil the cam-1 map. cam 1 alone, forward 0.2-1.3 heights, q90:
  r4 0.784 without a limit, 0.860 with |yaw change| <= 0.10 rad; long flights with that limit: s2 0.798,
  s3 0.754, s4 0.787 (nadir: 0.886 / 0.877 / 0.868). Looking further ahead (1.5-1.96 heights) is worse.
- Not done: both cameras in one map.

### Both cameras in one map (host, `fuse_cams.py`, log `fuse_cams.log`)

Histograms of the nadir run and of the cam-1 run (forward 0.2-1.3 heights, |yaw change| <= 0.10 rad,
corner mask off) added cell by cell; 85th percentile; snapshot truth.

| Flight | nadir: cells, AUC | cam 1: cells, AUC | both: cells, AUC |
|---|---|---|---|
| r4 | 623, 0.842 | 375, 0.860 | 814 (+31 %), 0.858 |
| s2 | 508, 0.877 | 430, 0.799 | 631 (+24 %), 0.860 |
| s3 | 539, 0.875 | 533, 0.751 | 700 (+30 %), 0.840 |
| s4 | 688, 0.864 | 286, 0.783 | 796 (+16 %), 0.857 |

More map for a small loss of quality on the long flights; cam 1 is the weaker source there.

### Far structure with the forward camera (feasibility, `cam1_far.py`)

AgentNeon's raw-image cam-1 solver scored below the rectified route (his own comparison), so the rectified
route is kept for the ground ahead. For buildings: cam 1 sees only 74-12 deg below the horizon (ground
0.3-4.6 heights ahead); 90 % of the plaza cells >= 6 m are more than 23 m from the take-off point, so no
recorded flight has facades in view. Two-ray intersection with PX4 poses reaches 20-40 m but heights drift
down with range (about 1.5 deg pitch bias) and no tall point is found beyond 20 m. Needed: a recorded flight
8-15 m from the facades. Accepting tall points in the solver (gain up to 3) changed no score.

## Two cameras through the firmware solver; facade flight f1 (2026-12-06, build 1968)

Solver: second context for the forward camera (`sentai_relief_add_camera`, `_select`, `_set_max_yaw_change`,
`_fwd_view`, `_rectify_fwd`), one map. Host harness `relief_host2.cc` / `relief_run2.py` (log `run2.log`),
forward view 0.36-1.30 heights ahead, |yaw change| <= 0.21 rad, s4 camera model, 85th percentile:

| Flight | cam 0: cells, AUC | both: cells, AUC |
|---|---|---|
| r4 | 632, 0.849 | 829, 0.861 |
| s2 | 490, 0.887 | 620, 0.888 |
| s3 | 528, 0.886 | 677, 0.906 |
| s4 | 673, 0.865 | 826, 0.843 |
| f1 (10.7 m, facade path) | 1109, 0.740 | 1623, 0.754 |

Board task (`sentai_relief_task.cc`): start argument `d0 + 16 * d1`, raw cam-1 frames in a queue of 4, the
solver task resamples and pushes them; `gray_snap(1, 1, 9)` returns 10 forward-camera counters. Ground test
`ground_test2.py` (log `ground_test2.log`): start code 0 (memory fits), no drops in 20 s, resampling 10-15 ms
per frame (wall), IDLE 64 %. Not flown yet.

Facade flight f1 (`facade_path.py`, `capture_sd.py f1 5.0 3 facade`, data `s287.../sd_f1`, 2864 frames per
camera, 7 truth snapshots): 11 m, legs towards the east and north blocks, closest 10-12 m. The path is
checked against `truth_plaza.npz` for the pad position and heading (opening turns chosen by clearance, PX4
yaw bias included, refuses when nothing is clear). Finding: at 10-12 m from a facade the forward camera
still shows mostly ground; kiosks and the base of the buildings fill only the far 10-15 % of the frame
(visible facade height = altitude - distance * tan 12 deg). Mapping the ground from 10.7 m scores lower
(0.74-0.75) than from 5-8 m.

Incidents: the first attempt stayed on the ground (take-off command lost on the radio; the mode now checks
and repeats it). The second flight's recording was lost: the USB network link of the board died after 59 of
496 files and the recovery script emptied the card (`HR.board_prep`). `hirec.download` now stops at the
first dead file and re-raises the link; the card is cleaned only after a complete download; `recover_sd.py`
fetches a recording without touching the card. The USB network drop itself is not explained.
