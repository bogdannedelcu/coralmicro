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

## Landing map on the board: night of 2026-12-06/07 (builds 1969-1987)

Goal of the night: a map made on the board that is good enough to choose a landing place, on at least three
different flights. Both cameras, recorder off, the board scored against the simulator (truth for scoring
only). Second agent (AgentNeon, host only, `s287.../agent2/`) proposed several of the methods below; each was
reproduced with the harness of this folder before it went into the firmware.

### What changed in the solver (`sentai_relief.cc`), in the order it was found

| Change | Source | Effect (host, both cameras, 85th percentile, unless said) |
|---|---|---|
| Ground model with 4 parameters (similarity, 2-point RANSAC) instead of the 8-parameter homography | AgentNeon, reproduced | better on all six recordings: r4 0.886 -> 0.893, f1 0.757 -> 0.807, s3 0.910 -> 0.921 |
| Heading error of the pose estimated from the image (nadir camera only) | this folder | the pose heading is 7.1-7.4 deg off (PX4 yaw bias 7.6 deg in the simulator); nadir alone r4 0.863 -> 0.902, r7 0.825 -> 0.884. On the forward view the same correction hurts (s2 0.893 -> 0.841) |
| Stripe test on corners (largest / smallest eigenvalue <= 20) | AgentNeon, reproduced | small gain, fewer false points on pavement joints |
| Dense obstacle evidence: plane sweep along the baseline on top of the ground model (Collins 1996, Gallup 2007), 3 pairs, 9 taps, heights -0.5 .. 2.2 m | AgentNeon (M4), ported and rewritten pixel by pixel | people without corners are found: s4 0.894 -> 0.911, r4 0.913 -> 0.921; people 1.4-2.2 m found 91 -> 96 % |
| Frame selection by distance flown (`STEP_MIN` 0.5 % of the height) | this folder (same cause found by AgentNeon) | in high flight the ring of 32 frames spanned too little baseline: f1 0.813 -> 0.853; r4 0.913 -> 0.922 |
| Ground fit prefers the plane with nothing below it (`NEG_WEIGHT` 2) | AgentNeon (F3), reproduced | over a dense crowd the fit settled on heads and shoulders (11 m, f2): 0.764 -> 0.798; s4 0.899 -> 0.918 |
| Dropping pairs with many corners below the ground (`NEG_GATE`) | AgentNeon (F2), reproduced on the recordings | f2 0.833 on the host; by his later count it also drops 26 % of the pairs over empty ground. Not judged on the board (flights m3 and n4 were spoiled by exchanged camera labels, see below). OFF; his safer variant G1_B5 is reproduced on the host (f2 0.823, others unchanged) and not flown |

Not adopted: my first dense test (difference after the ground warp at height 0: at chance, AUC 0.45-0.63),
heading self-calibration on the forward camera, keyframes twice as dense (more cells, same quality),
`STEP_MIN` 0.8 % (hurts low flights).

### Landing rule (`sentai_relief_cell_safe`, `sentai_relief_pick_pad`)

A cell is safe when it has at least 5 points, its 90th percentile is below 0.3 m, the dense evidence does
not flag it, and each of its 4 neighbours was seen and is below 0.5 m (85th percentile). The pad is the
largest square of safe cells (dynamic programme), the nearest to the drone among equals.

- 5 points: cells with fewer are near chance (s4 by points per cell: 2-5 0.646, 5-10 0.640, 10-20 0.875,
  20-40 0.926, 40+ 0.958).
- Neighbours seen ("unknown is not free"): board flight z1 chose a 1.5 m pad whose corner touched an unseen
  cell with a person in it, the only wrong pad of the night. On seven board maps, 1 m squares of safe cells
  that hold an obstacle in the plaza scan: 35 of 252 without the condition, 2 of 83 with it.
- The flight snapshots do not cover everything the map covers; `board_eval.py` therefore also checks the
  safe squares and the pad against the plaza scan (`truth_plaza.npz`).

### Cost on the board

Dense evidence: 290 ms per keyframe as first ported (whole image per height, 6 MB of SDRAM traffic), 75-130 ms
after the rewrite (all pairs and heights of one pixel together, work area 213 KB), same result bit for bit.
Moving its code from SDRAM text to OCRAM did not change the time. Frame drops with it: 0-7 % on camera 0.
The host-to-board time ratio for this code is about 120 (the second agent's estimates assumed 10-15).
His faster variant (stride 3, 2 pairs, early exit; `agent2/s3p2_rebase/`) is not in yet.

### Board flights (recorder off unless said; AUC of the map with the dense flags, in brackets without the
free cells that touch an obstacle)

| flight | build | path | cells | AUC | people 1.4-2.2 m found | pad chosen by the board vs plaza scan |
|---|---|---|---:|---|---:|---|
| v1 | 1972 | figure-eight 5-7.5 m | 991 | 0.867 (0.919), no dense | 91 % | 1.5 m, clear, nearest obstacle 1.1 m |
| v2 | 1972 | spirals 5-9 m | 1023 | 0.821 (0.889), no dense | 86 % | 1.0 m, clear, 0.8 m |
| v3 | 1972 | wide 11 m at 0.6 m/s | 1410 | (truth of this flight misaligned, not scored) | - | 1.5 m, clear, 1.1 m |
| w1 | 1973 | figure-eight | 862 | 0.901 (0.953) | 96 % | 1.5 m, clear, 1.1 m (25 % of frames dropped) |
| w2 | 1974 | figure-eight | 999 | 0.868 (0.945) | 95 % | 1.5 m, clear, 1.4 m |
| x2 | 1975 | spirals | 922 | 0.885 (0.935) | 95 % | 1.0 m, clear, 1.3 m |
| x3 | 1976 | wide 11 m | 1252 | 0.769 (0.869) | 83 % | 1.0 m, clear, 1.1 m |
| f2 | 1976 | wide 11 m, recorded | 1272 | 0.793; host on the same frames 0.764 | - | 1.0 m, clear, 0.8 m |
| y1 | 1976 | survey loop 7 m, straight passes | 623 | 0.794 (0.914) | 89 % | 1.5 m, clear, 1.1 m |
| z1 | 1977 | rings 7 m | 684 | 0.859 (0.921) | 82 % | **1.5 m, NOT clear** (person at its corner) |
| q1 | 1978 | rings 7 m | 620 | 0.819 (0.898) | 89 % | 1.0 m, clear, 1.3 m |
| k1 | 1979 | figure-eight | 843 | 0.865 (0.945) | 94 % | 1.0 m, clear, 0.8 m |
| m3 | 1980 | wide 11 m, pair gate | 492 | 0.840 (0.962) | 96 % | 0.5 m only (no 1 m square; camera labels exchanged from 196 s on) |
| n3 | 1981 | wide 11 m | 1202 | 0.807 (0.921) | 92 % | 0.5 m only, clear |
| n1 | 1981 | figure-eight | 782 | 0.901 (0.938) | 94 % | 1.5 m, clear, 1.1 m; 21 safe 1 m squares, 0 wrong |
| n2 | 1981 | spirals | 805 | 0.888 (0.954) | 96 % | 1.0 m, clear, 0.8 m; 8 safe squares, 0 wrong |
| n4 | 1981 | rings 7 m | 196 | 0.793 (0.875) | 83 % | 1.0 m, clear, 1.1 m (camera labels exchanged from 110 s on) |
| p4 | 1982 | rings 7 m | 515 | 0.867 (0.952) | 96 % | 1.0 m, clear, 1.3 m |
| p1 | 1982 | figure-eight | 0 | no map: camera labels exchanged for the whole flight | - | none |
| h1 | 1983 | figure-eight | 794 | 0.906 (0.957) | 97 % | 1.5 m, clear, 1.1 m; 14 safe squares, 0 wrong |
| h2 | 1983 | spirals | 512 | 0.908 (0.965) | 95 % | 1.0 m, clear, 1.1 m (labels exchanged before 100 s and after 320 s) |
| g1 | 1984 | figure-eight, recorded | 822 | 0.866 | 94 % | 1.0 m, clear, 0.8 m; 7 safe squares, 0 wrong |
| h3 | 1985 | figure-eight | 791 | 0.883 | 96 % | 1.0 m, clear, 1.1 m; 15 safe squares, 0 wrong |
| r4b | 1985 | spirals | 640 | 0.854 | 93 % | **0.5 m, NOT clear** (labels exchanged 50-280 s; no 1 m square found) |
| g2 | 1985 | spirals, recorded | 627 | 0.901 | 94 % | 1.0 m, clear; labels exchanged 30-75 s and 450-495 s: the evidence flight |
| h5 | 1985 | spirals | 813 | 0.909 | 95 % | 1.5 m, clear, 1.1 m; 17 safe squares, 0 wrong |
| h6 | 1986 | spirals | - | not flown: OFFBOARD did not engage, script landed | - | - |
| h7 | 1986 | spirals, label guard | 801 | 0.914 (0.950) | 95 % | 1.5 m, clear, 1.4 m; 23 safe squares, 0 wrong; 3 exchanges handled |
| u1 | 1986 | rings 7 m, label guard | 624 | 0.846 (0.922) | 93 % | 1.5 m, clear, 1.5 m; 18 safe squares, 2 wrong; 2 exchanges at the start (false: turn on the spot) |
| u2 | 1987 | figure-eight | - | not flown: OFFBOARD did not engage, script landed | - | - |
| u3 | 1987 | figure-eight, label guard | 781 | 0.897 (0.956) | 96 % | 1.5 m, clear, 1.4 m; 14 safe squares, 2 wrong; 1 exchange handled |
| u4 | 1987 | wide 11 m, label guard | 1235 | 0.788 (0.896) | 86 % | 1.0 m, clear, 1.1 m; 1 exchange handled |
| t1 | 1988 | spirals | 852 | 0.874 (0.938) | 94 % | 1.0 m, clear, 0.8 m; 5 safe squares, 0 wrong; no exchange in this flight |
| t2 | 1988 | figure-eight, flown with its top at 12.2 m (script defect below) | 888 | 0.812 (0.944) | 96 % | **1.0 m, NOT clear** (0.87 m obstacle inside); 1 exchange caught on its frame |
| t3 | 1988 | figure-eight | - | not flown: OFFBOARD did not engage, script landed | - | - |
| t4 | 1988 | figure-eight, both script defects repaired | 792 | 0.900 (0.936) | 96 % | 1.5 m, clear, 1.4 m; 25 safe squares, 0 wrong; 2 exchanges caught on their frame |
| t5 | 1988 | spirals, top 9.0 m | 775 | 0.915 (0.957) | 97 % | 1.5 m, clear, 1.4 m; 18 safe squares, 0 wrong; 2 exchanges caught on their frame |
| t6 | 1988 | rings 7 m | 626 | 0.882 (0.943) | 90 % | 1.0 m, clear, 0.8 m; 22 safe squares, 1 wrong against the plaza scan (0 against the flight's own truth); 2 exchanges caught |

**Final state (build 1988), three different paths in a row: t4 0.900, t5 0.915, t6 0.882, every pad clear.**
Open on these flights: 225, 218 and 52 frames were dropped at the solver's input (0-7 in earlier flights);
at the repaired, lower height more frames pass the motion test and the solver does not keep up. Not
looked into.

(h1 .. h7 were flown under the tags r1 .. r7, see the incident below.)

### Camera labels exchanged in flight (found 2026-12-07, builds 1980-1985)

Six of fourteen flights lost all pairs of both cameras for minutes (m3 from 196 s, n4 from 110 s, p1 the
whole flight, h2, r4b, g2). First blamed on the pair gate (wrong), then on the host load (not it). The
recorded flight g2 shows the cause: **the frames of the forward camera arrive labelled camera 0 and the nadir
frames labelled camera 1**, for minutes, then back.

- Pose is right in those windows: PX4 and the simulator agree on height, speed and attitude
  (`dense_g2_gtpoll.jsonl` against `dense_g2_px4telem.jsonl`).
- Under label 0 the picture turns 0.63-0.72 deg per frame where the pose turns 1.02-1.13 (ratio cos 45 deg)
  and slides sideways 3.6 px instead of forward 1.5 px; outside the windows picture and pose agree
  (`../s287_local_map_forgetting/g2_frame_motion.npz`, `g2_frame_sim.npz`).
- `g2_label_swap_views.png`: both streams at 50, 70, 80, 200 and 470 s. The vignette of each lens moves with
  the picture, so it is the label on the board, not the monitors.
- The camera health counters stay clean during it (`sentai.camera.stats()`: phase 32 us, no drift, no stale
  skips, flips deferred = executed). Same family as EXP-s246 / EXP-s251 (label and content at the
  multiplexer), but whole minutes, not single frames. **Not repaired**: it belongs to the camera driver and
  every consumer of the two streams is exposed to it.

Second agent's audit of g2 (`../s287_local_map_forgetting/agent2/g2_mux_audit/SUMMARY.md`, his work, times
confirmed by my detector below): five changes (1.3, 4.3, 25.2, 77.3, 432.3 s), 27 % of the records under the
wrong label, no record missing and no frame repeated at a change; one camera is exposed twice 65-69 ms apart
and the other has a 1.5x gap, i.e. the multiplexer made one flip that the label did not follow. Yesterday's
recording s2 has the same (8.4 to 75.3 s), so the defect is older than tonight.

Two guards in `sentai_relief_task.cc`:
- `label_guard_frame` (build 1988, idea of the second agent, own implementation): every frame is cut to
  20 x 15 samples and compared with the last frame of its own label and of the other label; just after a
  change it looks like the other camera's last frame; when both cameras say so in turn the labels are
  exchanged from that frame on. `label_swap_check.py <tag>` runs the same rule on a recording: all 5 changes
  of g2 and both of s2 found on their frame, none in six clean recordings (38 000 frames; largest ratio 1.5
  against 3.0 for the weakest real change, threshold 2).
- `swap_guard` (builds 1986-1987, kept as the slow path for labels that are wrong from the start, as in
  flight p1): 10 keyframes of camera 0 in a row whose pairs all fail in the tracking, and 3 of the forward
  camera, exchange the labels. With 6 and 2 keyframes it reacted in about 15 s but also fired falsely in a
  turn on the spot (u1) and, by the second agent's replay, on two clean recordings. Counted (`sentai_relief_task_info(23)`), printed every 15 s by `fly_relief.py` together with the
reasons pairs were dropped, the pose given to the solver, the picture change between frames, the camera
counters and the host load. With it: h7 0.914 through three exchanges, u3 0.897 through one.

### Incidents of 2026-12-07

- **Tags flown twice.** r1, r2, r3, r5, r6, r7 were used again; the truth snapshots
  `dense_<tag>_gt_*.npz` and the board maps of yesterday's flights under those tags were overwritten (not in
  git), among them the truth of the recorded flight r7. Tonight's files were moved to h1 .. h7, yesterday's
  logs restored from git. `fly_relief.py` now refuses a tag that has a log.
- **OFFBOARD not engaged** twice (h6, u2): PX4 stayed in AUTO.LOITER after take-off, the lead-in timed out
  and the script landed. No path flown, no damage.
- **Path flown at the wrong height (flight script, found after t2).** `fly_path` and `goto_checked` took the
  ground level as `z + alt_rel` at the moment they started; the two values come from different telemetry
  messages and, read while the drone still climbs or sinks, are not of the same age. The same figure-eight
  was flown with its top at 7.4 m (n1), 8.2-8.7 m (h1, h3, u3), 9.4-9.6 m (k1, g1) and 12.2 m (t2); spirals
  9.1-11.1 m. So the flights of one path in the table above are not at one height, and t2 at 12.2 m is the
  high-flight weakness, not a new defect of build 1988. Repaired: the ground level is read once on the
  ground and passed down (`zg`); `[ground]` line in the log.
- **"OFFBOARD not engaged" explained (h6, u2, t3).** After take-off the drone already is on the spot at
  10 m, so `goto_checked` said "reached" before PX4 had accepted OFFBOARD; when the request was lost the
  heading turn then timed out. Repaired: reached only counts in OFFBOARD (the request is repeated).
- Two wrong readings on the way, kept here because they cost flights: "the pair gate threw away the pairs"
  (n4) and "the host load makes the simulator stutter" (r4b, g2).

### Findings

- The board equals the host: on the recorded flight f2 the board map scores 0.793 and the host on the same
  frames 0.764. Differences between flights are differences between flights.
- Paths that circle over the same ground (figure-eight, spirals) give 0.87-0.90 with 94-96 % of the people
  found. Single straight passes (survey loop) and the 11 m flight give 0.79-0.81: fewer points per cell and
  one baseline direction. This supports the "shark" rule: look at the landing area on a small circle.
- From 11 m the board does not certify a 1 m pad with the present rule (0.5 m only). It finds 92 % of the
  people there; the landing decision needs a lower look.
- The flight snapshots and the plaza scan disagree by half a cell in places (z1 pad). Open.
- Incident: the download of recording f2 stopped at file 233 of 512 (USB network link, same as for f1); the
  card kept the files and `recover_sd.py` fetched all 545. Cause still unknown.

### Files added

`board_eval.py` (score of a board map for landing, incl. plaza scan), `err_breakdown.py`, `landing_rules.py`,
`pad_pick.py`, `label_swap_check.py`, `cam_health.py`, `dense_check/fuse.py` (independent check of the dense evidence and of solver variants on the
recordings), `fly_relief.py` paths `eight / shark / wide / loop / rings` (each checked against the plaza scan
before arming), logs `fly_*.log`.

### Root cause of the camera label exchange and repair (2026-12-07, builds 1989-1995)

- **Cause (AgentNeon's correlation, my ground reproduction).** The MUX flipped 40 us (measured 44) after the
  frame interrupt. When the other sensor ends its frame more than that later (phase > 44 us, either sign),
  the flip lands on its last lines. The receiver then hands over whole, clean frames of the other sensor
  under the expected label (0 mixed frames). Flights with phase 53-70 us all had exchanges, flights at 24-38 us
  none (12 runs). Interrupt trace frozen on an in-flight change (`cam_trace.py`, flight v1): every interrupt
  and flip on time, pin = software owner, nothing lost, so it is not a missed flip in software.
- **Ground oracle** (`cam_oracle_mission.py`: EXP-s251 test patterns on the sensors, mission pipeline
  running, label checked at the map task's input; `SHIFT_CAM` / `SHIFT` move the phase, `FLIP_US` the flip):

| phase | flip delay | wrong labels |
|---|---|---|
| +31 us | 44 us | 0 of 9 500 |
| +120 us | 44 us | ~75 %, dozens of changes per second |
| -110 us | 44 us | ~75 % |
| +152 / -116 / -248 us | 271 us (new default) | 0 |

- **Repair (build 1995, `sentai_runtime.cc` `cam_flip_delay_apply`).** Flip in the middle of the blanking:
  VBLANK / 2 (271 us at VGA45, 407 at VGA30, 203 at VGA60), set at camera init and at every phase note; a
  value set by `sentai.camera.flip_delay_us()` holds until the next init.
- **Flight dl1 (figure-eight, phase 67-68 us, which always exchanged before):** 0 exchanges, AUC 0.911
  (0.946), 96 % of people found, 1.5 m pad clear (1.4 m), 21 safe squares 0 wrong.
- **Open.** (1) Once, after a large phase step (5 lines) and the monitor's trim with its pairs / per-frame
  mode switch, the labels stayed inverted at phase 3 us (flip set by hand to 250 us); not repeated in two
  more steps. (2) The label still travels through two scalar globals (`g_csi_last_popped_cam_id`,
  `g_cam_grabbed_id`): to be returned with the buffer. (3) The RT1176 MIPI receiver only filters one virtual
  channel, it does not report it per frame: no hardware label. (4) Diagnostics left in: interrupt trace in
  the CSI / flip interrupts (2 stores and a compare each), label counters in the frame hook, content oracle
  in the map task (off unless task_info(39)).

**Drift monitor (build 1997, AgentNeon's audit `agent2/cam_label_root/trim_restore_audit.md`, reproduced).**
The warning came at VBLANK/2, i.e. only once the flips already hit the other sensor's lines; pairs mode hid
that for 5-10 s and one restore left the labels inverted. Now: warn at VBLANK/4, clear at VBLANK/8, a severe
excursion (> VBLANK/2 - 40 us) asks for the trim at once, a phase stuck between clear and warn while protecting
is trimmed, mode switches are written in one critical section, flip delay VBLANK/2 - 4 us (pin moves ~4 us
after the compare). Ground: six steps of 5-6 lines (phase to +226..+230 / -214..-273 us): 0 wrong labels in
~15 000 frames, phase back to 0-11 us within 10 s each time; the boot phase (62-75 us) is now trimmed to < 10 us.
- 2026-12-07: MIS_TAKEOFF_ALT 15.0 -> 5.0 (operator approved; drones climbed to 14.2 m at every take-off). Restore: px4_param_radio.py set MIS_TAKEOFF_ALT 15
