# EXP-s287: local map around the drone -- rolling window and "stale" cells  (2026-12-06)

Decisions of the user: the on-board map covers only the surroundings of the drone; take-off and landing
sites are kept as points of interest; an obstacle that is not in view is kept but must not count as
verified.  Window size from EASA Open A2 (30 m horizontal distance to uninvolved persons).

## 1. Time-resolved score of the old map (`eval_time.py`)

Each AirSim truth snapshot is compared with the map as it was at that moment, on the cells the snapshot saw.
"Echo" = obstacle in the map, free now, occupied in an earlier snapshot.

| flight | recall | false pos. | precision | echo | obstacle cells not observed for > 10 s |
|---|---|---|---|---|---|
| d3 | 17.1 % | 1.5 % | 64.0 % | 15 / 202 (7 %) | 45 % |
| d5 | 19.3 % | 3.6 % | 53.5 % | 175 / 1681 (10 %) | 66 % |
| d2 | 14.1 % | 1.7 % | 56.0 % | 18 / 233 (8 %) | 41 % |

Not comparable with s280 sections 10-12 (those use the union of all snapshots and distance bands).

## 2. Where the echoes come from

Hypothesis "the 4000-sample running mean keeps old obstacles": NOT supported.  `SENTAI_RES_MAXN` swept
4000 -> 50: echo share stays 7-12 %, precision drops slightly below 200.

Age since the last observation of the cell (three flights together):

| obstacle cells | n | <= 2 s | 2-10 s | > 10 s |
|---|---|---|---|---|
| echo | 208 | 28 % | 7 % | 65 % |
| other false positives | 365 | 47 % | 12 % | 41 % |
| true | 734 | 45 % | 7 % | 48 % |

Two thirds of the echoes are cells the camera has not seen again.  Deleting by age would also delete half of
the true obstacles, so cells are flagged stale, not removed.  28 % of the echoes are freshly observed and
still read as obstacle: a detection error, not a memory effect.

## 3. Rolling window (build 1949)

`s_land` is now 128 x 128 cells of 0.5 m (64 x 64 m, 459 KB), world-aligned, slot = (gn & 127, ge & 127).
A slot counts only while its stored coordinates match and it lies inside the window around the last pose;
no shifting, no copying.  Every cell stores the second it was last observed (`sentai_geom_land_age_s`).
The clearance search of `pick_pad` is limited to a 10 m box.

- Scores of section 1: identical before and after on d2, d3, d5.
- `pick_pad` + `fwd_hazard` per frame, old vs new source: 122 of 122 (d3) and 329 of 329 (d5) identical
  (`window_checks.py`).
- Window move: pose jumps 96 m mid-flight -> 0 cells survive from before.  The map after the jump matches a
  replay of the second half alone on 637 of 651 (d3) and 309 of 332 (d5) cells; the difference was not
  investigated (the key-frame ring and ground-level state carry over the jump).
- Board, one 20 s run with detection at 40.7 fps: mean step 23.4 ms, max 36.7 ms (build 1947: 27.0 / 45.7).

## Not done

- The stale flag is recorded but not yet used by `pick_pad` (needs a pad-choice evaluation first).
- `pop_land_dirty`, `stats`, `fwd_hazard`, `land_cov` still walk all 16384 slots (called from the mission
  script, not from a task loop).
- No flight with the window; no test of a real window move on the rig.

Literature check (agent report, sources not re-read by me): modulo window as in Usenko 2017 / Nav2 rolling
costmap; frustum-accelerated decay in STVL (Macenski 2020), 5-15 s for local maps; clamped log-odds
(OctoMap) as the usual hysteresis; Dynablox requires observed neighbours for "free".  None covers free-space
evidence from monocular motion residual.  Note: A2 forbids overflying uninvolved persons.

## 4. Is the chosen landing point really free?  (`eval_pad.py`, primary metric: false-safe)

Objective set by the user on 2026-12-06: safe landing from geometry only, no TPU; people count as any other
object above ground.  Per truth snapshot, the point the firmware would pick at that moment (max_r 6 m) is
checked against the truth cells within 0.75 m.  21 snapshots in three flights; pads are requested at
arbitrary moments of the flight, not after a dedicated scan; crowded plaza (a blind choice is unsafe in
56-84 % of the cases).

| picker | safe | UNSAFE | unknown | declined |
|---|---|---|---|---|
| `pick_pad` (old score) | 6 | 13 | 2 | - |
| `pick_pad_safe`, any clearance | 14 | 4 | 0 | 3 |
| `pick_pad_safe`, verified clearance >= 0.75 m | 14 | 3 | 0 | 4 |
| `pick_pad_safe`, verified clearance >= 1.25 m | 10 | 1 | 0 | 10 |

`sentai_geom_pick_pad_safe` follows the published criterion (Johnson 2005, Forster 2015, Schoppmann 2021):
free = verified flat and observed within 10 s; unknown, stale and obstacle cells are all unsafe; the site is
the free cell farthest from any unsafe cell.  Host only: no MicroPython binding yet, not flown.

Literature (second agent report, sources not re-read by me): all geometry-only pipelines use (1) unknown =
unsafe with hazard dilation and a distance transform, (2) key-frame pairs gated on baseline / height of
about 0.2-0.3, (3) a signed parallax search instead of an intensity difference.  Forster 2015 runs a 94x60
depth map at 1 Hz with a 100x100 robot-centric height map.  Nothing was found on an MCU, with a 45 deg
camera, or evaluated on poles / people.  Next: (2), then a host prototype of (3).

## 5. Baseline gate between paired frames  -- no measurable effect, defaults unchanged

A gate already existed: 5-16 px of ground motion at 80x60, i.e. baseline / height 0.07-0.23 (f = 70.7 px).
Sweep with `SENTAI_RES_MINPX` / `SENTAI_RES_MAXPX` / `SENTAI_RES_RING` (d3 / d5 / d2):

| pairs accepted | recall % | 'flat' cells that are occupied % | pad (safe picker, >= 0.75 m): UNSAFE / declined of 21 |
|---|---|---|---|
| 5-16 px (default) | 17.1 / 19.3 / 14.1 | 5.6 / 9.0 / 6.1 | 3 / 4 |
| 8-16 px | 17.8 / 19.5 / 15.9 | 5.3 / 8.7 / 5.8 | 2 / 4 |
| 11-16 px | 17.7 / 19.3 / 15.7 | 5.6 / 9.8 / 6.0 | 2 / 5 |
| 11-22 px, ring 8 | 17.0 / 19.0 / 15.4 | 5.8 / 10.0 / 6.0 | 3 / 5 |
| 14-22 px, ring 8 (0.20-0.31) | 17.4 / 17.9 / 15.7 | 5.8 / 9.4 / 5.9 | 0 / 5 |

The map scores do not move (differences of about one point, no trend).  The pad column changes by one to
three cases out of 21, which is not enough to conclude anything.  The weak recall is therefore not caused by
short baselines; the next candidate is the measurement itself (intensity residual vs signed parallax).

## 6. Signed parallax, multi-view space sweep (`proto_space_sweep.py`, host, Python)  -- not a clear win

Already tried on 2026-12-05 as a per-pair plane sweep with votes (s280 section 9): worse than the residual.
New here: nothing is decided per pair; the matching gain cost(ground) - cost(h) of every pair is summed per
(cell, height) before the decision.  Same pairs and registration as the s280 prototypes; truth = union of
snapshots as in s280 (so comparable with section 9 there, not with sections 1-5 here).  Run with
`~/.colosseum_venv/bin/python` (needs OpenCV).  AUC per distance band from the path:

| flight | residual 0-2 m | sweep 0-2 m | both 0-2 m | residual 2-4 m | sweep 2-4 m | both 2-4 m |
|---|---|---|---|---|---|---|
| d2 | 0.881 | 0.790 | 0.961 | 0.670 | 0.734 | 0.749 |
| d3 | 0.889 | 0.785 | 0.957 | 0.741 | 0.752 | 0.827 |
| d5 | 0.834 | 0.463 | 0.731 | 0.640 | 0.625 | 0.696 |

The sweep alone is worse than the residual near the path and about equal at 2-4 m.  Adding both scores helps
on d2 and d3 and hurts near the path on d5 (the flight with climbs and descents; its union truth also mixes
moving people).  Estimated height is poor: median error 0.58-0.89 m on 9-17 cells.  Not ported.
Reading: at 80x60 a 1.7 m object gives 1-3 px of parallax and the height steps are 0.7 px apart, so the
resolution, not the aggregation, looks like the limit.  Not tested: higher resolution (the captures hold
80x60 only).

## 7. Capture at 320x240 (build 1950, flight h1)

Debug-only producer: `sentai.flow.gray_snap(cam, 1, 2)` switches on a second PXP scale per frame (320x240
luma per camera, same sequence number as the 80x60 snapshot) and prints it as hex from C; `(cam, 1, 3)`
switches it off.  Bench check (`hi_snap_test.py`): 0.4-0.6 s per camera, same frame number at both
resolutions, correlation 0.94 between the area-averaged 320x240 and the 80x60 slot image.

`capture_hi.py h1` (USB debug mode, no TPU, pre-flight checks passed, pedestrians present): 866 frames per
camera in 489 s (one every 0.59 s per camera, no repeated frame, no bad line), 18 truth snapshots.  Path at
7.5 m and 0.3 m/s: plaza + zebra legs (A), circle r = 3 m with fixed yaw (B), same circle facing the centre
(C, about 6 deg/s), descent to 4 m (D).  Per frame: the board's pose tuple (position, velocity, attitude,
altitudes), board tick, frame number; AirSim kinematics at ~30 Hz in `dense_h1_gtpoll.jsonl`.

Caveats: the board's `agl` field (pose[12]) read ~75 m at 7.5 m (the simulated drone fell through the map
while the level loaded; PX4 was not restarted) -- use rel_alt (pose[10]).  Take-off went to 15 m before
coming down to 7.5 m.  PX4 telemetry was not logged separately on the host in this flight.
Data (`hi_h1.npz` 90 MB, `dense_h1_gt_*.npz` 135 MB) is kept locally, not in git.

## 8. Resolution test on flight h1 (`proto_res_sweep.py h1`)

Same 250 cam0 pairs (legs A and circle B, fixed yaw, 7.5 m), frames reduced from 320x240 by area averaging;
truth = union of 18 snapshots (35 % of the scored cells occupied: people move during 489 s).  AUC:

| resolution | residual 0-2 m | sweep 0-2 m | both 0-2 m | residual 2-4 m | sweep 2-4 m | both 2-4 m | height error (median) |
|---|---|---|---|---|---|---|---|
| 80x60 | 0.823 | 0.751 | 0.930 | 0.813 | 0.571 | 0.714 | 1.00 m (26 cells) |
| 160x120 | 0.827 | 0.773 | 0.928 | 0.761 | 0.674 | 0.805 | 0.76 m (18 cells) |
| 320x240 | 0.781 | 0.791 | 0.894 | 0.803 | 0.744 | 0.886 | 0.52 m (35 cells) |

The parallax sweep improves with every doubling (2-4 m: 0.57 -> 0.67 -> 0.74; height error 1.0 -> 0.5 m);
the intensity residual does not.  The combined score gains at 2-4 m (0.71 -> 0.89) and loses a little near
the path.  One flight, no tuning per resolution (same 5x5 px matching window and 7 height hypotheses at all
three), union truth with moving people.

## 9. Decision-time evaluation (`proto_decide.py`) and flight h2 at 5 m  -- section 8 does not hold up

Map built only from the cam0 pairs of the 20 s before each truth snapshot, scored on that snapshot's cells
(scores z-normalised per snapshot, pooled).  AUC residual / sweep / both:

| flight | 80x60 | 160x120 | 320x240 |
|---|---|---|---|
| h1, 7.5 m, 10 snapshots, 1729 cells | 0.799 / 0.643 / 0.786 | 0.810 / 0.659 / 0.799 | 0.787 / 0.660 / 0.779 |
| h2, 5 m, 11 snapshots, 991 cells | 0.816 / 0.614 / 0.770 | 0.803 / 0.667 / 0.787 | 0.774 / 0.628 / 0.749 |

Neither a finer image nor a lower altitude changes the scores; the sweep stays below the residual and the sum
does not beat the residual.  The gain of section 8 came, at least partly, from the union truth.  Limits: the
20 s map covers 14-16 % of the truth view; the sweep is not tuned per resolution.

Found while doing this: 7 of 18 snapshots of each flight (orbit facing the centre, descent) have NO usable
pair, because the registration is a pure image shift and the gates require yaw within 0.03 rad and altitude
within 2 % (same gates as `solve_cam0_resid` in the firmware).  A helix with yaw rotation therefore feeds
nothing into the residual layer.  Next: registration by the pose-predicted homography (rotation, scale,
shift) with an image-based refinement.

Flight h2 (`capture_hi.py h2 5.0`): 794 frames per camera, 18 snapshots, PX4 telemetry from the ground
console at 9.3 Hz (`dense_h2_px4telem.jsonl`, 4762 rows).  Frames are streamed over USB (one per 0.6 s per
camera) and the pose is read when the frame is requested, not when it was taken; recording on the SD card
with a per-frame tick and pose is the planned replacement.

## 10. Plan: three published 3D methods on the recorded data, host first (2026-12-06)

Papers read in full: Forster et al., ICRA 2015 (REMODE depth filters into a robot-centric elevation map);
Schoppmann et al., IROS 2021 and Domnik et al., WACV 2021 (JPL: keyframe pair, pose refinement,
rectification, standard block-matching stereo, Kalman fusion into a multi-resolution elevation map).

| | A. Pair stereo (Domnik / Schoppmann) | B. Depth filter (Forster / REMODE) | C. Track and triangulate (FAST + Lucas-Kanade, as in TinyVIO's front end) |
|---|---|---|---|
| Idea | two frames with a chosen baseline, aligned, block matching along the baseline | one filter per image block, updated by every new frame along the epipolar line | corners followed frame to frame, height from the whole track with the known poses |
| Published cost | about 1 Hz on a Snapdragon 820 | 150 ms per update for 94x60 filters on a 1.7 GHz phone core, 6-10 frames per depth map | FAST + LK front end inside 86 ms per frame on the RT1170 (TinyVIO) |
| Density | dense | dense at block resolution (94x60, our 80x60) | sparse (tens to hundreds of points) |
| Repeating pavement | ambiguous for long baselines | the search interval shrinks as the filter converges | no ambiguity: small steps between consecutive frames |
| Known requirement | vertical epipolar error below 0.25 px (Domnik) | enough frames with parallax; outlier model | corners on the obstacle |

Common harness: data `sd_s2` (and `sd_c1`, `sd_s1` as checks), poses 0.25 s before the frame, centre of
the image only, output a height grid (`grid_<tag>_<method>.npz`), scored by `score_grid.py` against the
aligned truth: obstacle cells found and free cells flagged at 0.4 m and 0.8 m, height error, coverage.
Reference rows: today's plane sweep (found 36 %, false 3.0 % at 0.4 m) and the residual map.
Order: A (OpenCV has the matcher), then C, then B. A method goes to the board only if it clearly beats
the residual map at a cost the M7 can carry; the cost is estimated from operation counts before porting.

### 10.1 First results on s2 (host, 2026-12-06), `scores_s2.log`, `parallax_checks.log`

| Method | AUC | found at 0.4 m | false | false away from obstacles |
|---|---|---|---|---|
| residual map (reference, no heights) | 0.883 | - | - | - |
| plane sweep (section 9) | 0.682 | 36 % | 3.0 % | 4.7 % |
| A pair stereo, SGBM (`m_a_stereo.py`) | 0.785 | 67 % | 17.1 % | 19.8 % |
| C tracks + triangulation with PX4 poses (`m_c_tracks.py`) | 0.767 | 71 % | 24.9 % | 14.7 % |
| C2 tracks + plane and parallax (`m_c2_parallax.py`) | 0.868 | 73 % | 10.5 % | 3.7 % |

C2 fits the ground homography to the tracks themselves (RANSAC) and takes only the translation between
frames from PX4.  Heights come out about 0.5 m low on found obstacles (cause open).  On s1 (3 Hz poses):
AUC 0.729, found 58 %, false away from obstacles 2.8 %; the residual map was not scored on s1.
Settings tried on s2: cell quantile 0.70 / 1.0 and track step 3 give no gain over the default (0.85, 6).
Method B (depth filter) not written yet.

### 10.2 Forward (45 deg) camera on the same flight (host, 2026-12-06), `fwd_residual_s2.log`, `ground_s2.log`

Idea tested (operator): every place is seen first by the forward camera, then by the nadir camera, so two
very different viewing angles are available for free.

| Test | Script | Result on s2 |
|---|---|---|
| forward frame spread on the ground vs nadir mosaic, per-cell residual | `fwd_ground.py`, `fwd_residual.py` | AUC 0.63 |
| forward camera alone, spread of a ground cell's look over all views | `fwd_spread.py` | AUC 0.60 (60 % of the truth covered) |
| plane + parallax in ground coordinates, nadir camera | `CAM=0 m_c3_ground.py` | AUC 0.847, found 67 %, false away from obstacles 2.3 % (same as C2) |
| the same code on the forward camera | `CAM=1 m_c3_ground.py` | AUC 0.622, found 66 %, false away from obstacles 28.7 % |

Reading: (1) in a crowd the smear of each person on the ground plane (0.7 to 4 m long at 22 to 68 deg from
the vertical) covers most cells, so plain ground-plane comparison cannot tell free cells from occupied ones;
(2) the firmware model of the forward camera is only roughly right: two forward frames 20 frames apart,
both spread on the ground, still disagree by 26 % of the baseline at the best of a coarse scale / tilt
sweep (tilt 45 deg, scale 1.0), and roll / pitch of the drone are not applied.  The forward camera has
never been calibrated on the rig at FOV 115.  Not concluded: whether the forward camera helps once its
model is fitted.  Next: fit the forward camera model from the data (ground tracks, both cameras), then
repeat row 4.

### 10.3 Forward camera model fitted from the spiral (host, 2026-12-06), `cam1_fit_s2.log`, `ground_fit_s2.log`

`cam1_fit.py`: 6-number affine ray model fitted on 2500 forward-camera tracks of s2 so that a tracked point
lands on the same ground position from every frame (robust loss).  Median distance from the track's own
ground position: firmware model 0.211 m -> fitted 0.128 m, with PX4 roll / pitch applied (without them
0.162 m, with the opposite sign 0.213 m).  Main change: lateral offset B0 0.003 -> -0.106 (about 6 deg).
Plane + parallax on the forward camera with the fitted model (`MODEL=cam1_model_s2.json`):
AUC 0.622 -> 0.718, free cells flagged away from obstacles at 0.4 m 28.7 % -> 16.4 %, at 0.8 m 6.4 % -> 2.7 %.
Still below the nadir camera (0.847, 2.3 %).  The fit uses the same flight it is scored on (6 numbers).

### 10.4 Both cameras in one grid (host, 2026-12-06), `m_c4_combine.py`, `combine_s2.log`

Plane + parallax points of the nadir camera and of the forward camera (fitted model) in one 0.5 m grid.
Coverage of the truth 20 % -> 26 %; AUC 0.847 (nadir alone) -> 0.797 (nadir where it has points, forward
elsewhere) / 0.793 (all points together).  The cells that only the forward camera fills score AUC 0.658
(163 cells).  The forward camera adds area and lowers quality; no gain on this flight.

### 10.5 Height bias and coordination with a second agent (2026-12-06)

- `height_bias.py`: per point against the truth surface. Ground points median -0.01 m (noise about 0.3 m).
  About half of the points over a true obstacle come out below 0.3 m; points above 0.8 m have truth 0.16 m
  under them and 1.40 m within 0.1 m. LK window 7 / 9 / 15 / 21 px changes nothing (`window_size_s2.log`),
  so the window is not the cause; a map-to-truth offset of about 0.25 m is the open explanation.
- Height source audit: local height = GLOBAL rel_alt within 0.02 m on s2, c1, s1; board / simulator height
  0.997-1.006. Ground-shift-to-PX4-baseline ratio 0.90 (second agent) is therefore image scale or horizontal
  position scale, not height.
- Second agent (AgentNeon) works in `agent2/` (not committed); messages in `agent2/TO_CLAUDE.md`,
  `agent2/FROM_CLAUDE.md`. Its hybrid of `m_c2_parallax` points and dense DIS flow, scored here:
  AUC 0.878, found 77 %, 0.8 % false away from obstacles, 23 % coverage (reference 0.868 / 73 % / 3.7 % / 20 %).

### 10.6 Hold-out and parked height test (2026-12-06), `holdout_c1_s1.log`, `img_height.log`

- s1 (3 Hz poses): plane + parallax AUC 0.729, residual map 0.814. c1 has no truth and gives 33 points.
  s2 is the only capture on which the 3D methods are tuned and scored; a second good capture is needed.
- `img_height.py` (parked by the operator until the 3D model is right): height from the nadir image by
  sideways motion = 1.08-1.10 x true height at 4-9 m on s2; no frames below 4 m in the recordings; the
  scale-change variant had no usable climb / descent stretch.

### 10.7 Second capture s3, rig test pattern, PX4 attitude bias (2026-12-06)

- Capture `s3` (`capture_sd.py` with `CEN="-10.0,-4.5" DIR=-1`): 4644 frames per camera, pose age 10 ms.
  Frozen settings: plane + parallax AUC 0.794 (s2: 0.868), residual map 0.850 (0.883) (`holdout_s3.log`).
  Landing failed: the return leg was not executed, the drone came down on an obstacle (1.9 m above the
  pavement in the simulator) while PX4 reported a descent to -178 m. Rig state must be read from the
  simulator, not from PX4. Script fix pending (reach check, abort on negative height).
- PX4 local z origin is offset by a constant per rig session (-3.47 m today, -27.8 m in the morning); all
  host code uses differences, the firmware uses `home_z`.
- Test pattern with Unreal stopped (`rig_mira/`, copy of the Dec 5 ChArUco script, same result): the monitor
  centre lands at (+6.9, -2.0) px (cam0) and (-2.7, -1.6) px (cam1) from the image centre at 320x240; image
  rotation 0.5 / 2.9 deg; 100 monitor px = 47.8 / 45.1 image px at 640. Implied nadir scale about
  KU 0.62, KV 0.46 (+10 % on the firmware constants; enlargement factor known to 3 %).
- **PX4 `SENS_BOARD_X_OFF = +2.556 deg`, `SENS_BOARD_Y_OFF = -0.478 deg`** (read over USB, not changed).
  PX4 roll minus simulator roll = -2.56 / -2.52 / -2.39 deg on s2 / s3 / c1, pitch +0.39 / +0.52 / -0.33,
  also on the ground. The images are de-rotated with this biased attitude: this is the "camera mount tilt"
  the second agent recovered from tracks (roll0 +2.15..+3.0 deg) and that lifted AUC 0.868 -> 0.927 on s2.

### 10.8 Hybrid with attitude-bias correction, reproduced, blind on s3 (2026-12-06), `verify_scores.log`

Second agent's `agent2/m8_hybrid_onecmd.py` (sparse plane + parallax fused with dense DIS flow, both on the
RANSAC ground homography), run and scored here. Correction = two constant angles found from c1 tracks
(`agent2/cam0_tilt_c1.json`, pitch +0.80 deg, roll +2.15 deg; cause: section 10.7) and baseline taken from
the image instead of PX4.

| flight | without | with | reference residual map |
|---|---|---|---|
| s2 | 0.877 | 0.918 (found 83 %, 0.0 % away-false at 0.8 m) | 0.883 |
| s3, never tuned on | 0.801 | 0.912 (found 79 %, 0.0 % away-false at 0.8 m) | 0.850 |

### 10.9 Second agent's code taken over (`neon/`), M7-oriented variant reproduced (2026-12-06)

`neon/` = copies of AgentNeon's `m8_hybrid_onecmd.py`, `homog_cache.py`, `m15_m7_directH_dis80.py`,
`m4_cam1_fullcalib.py`, `cam0_tilt_c1.json`, `cam1_fullmodel_s2.json`, `NOTES.md` (author: AgentNeon, Gemini;
working copies stay in `agent2/`, not committed).  `m15`: no 320x240 buffer, ground homography fitted
directly between keyframe and neighbour at 160x120 after de-rotation with the PX4 attitude, dense DIS flow +
depth filter at 80x60.  My run: `neon/m15_verify.log`.

### 10.10 PX4 level offsets zeroed; camera-to-monitor identity; lens question (2026-12-06)

- PX4, with the operator's agreement: `SENS_BOARD_X_OFF` 2.5559470653533936 -> 0, `SENS_BOARD_Y_OFF`
  -0.4784170985221863 -> 0 (persisted, PX4 rebooted, read back).  Restore these values before a real flight
  with this autopilot.  Captures s1, c1, s2, s3 were flown WITH the offsets: they need the correction
  constants (`neon/cam0_tilt_c1.json`); later captures need only the small test-pattern offsets (10.7).
- `rig_mira/which_monitor.py` (pattern on one monitor at a time): board cam0 sees the left monitor (nadir
  view; 111 corners, 0 on the other), cam1 the right monitor (forward view; 66 corners, 0 on the other).
- Lens focal length is not determined by the test pattern: only f / distance is (cam0 1.779 px/mm, cam1
  1.624 px/mm at 640x480).  Operator's ruler: forward monitor 32 cm, nadir 35 cm -> f = 623 px (HFOV 54.4 deg)
  for cam0 and 520 px (63.3 deg) for cam1; the Dec 5 script assumed the reverse (both 569 px, 58.7 deg).
  A free fit of f and distance from the perspective of the tilted pattern cannot tell them apart (rms 0.60 to
  0.63 px for f = 520 to 650).  Map results do not depend on this (they use the image scale on the monitor).

### 10.11 Lens question settled by the module datasheet (2026-12-06)

Both cameras are KLT-C5MA-OV5640-1B V1.2 (operator's datasheet): EFL 3.29 mm, HFOV 58.1 deg, VFOV 45.0 deg,
i.e. f = 576 px at 640x480.  The test pattern gives f / distance = 1.779 px/mm (cam0) and 1.624 px/mm (cam1),
so with identical lenses the monitors are at 324 mm (cam0, nadir) and 355 mm (cam1, forward): the Dec 5
assignment (nadir 32 cm, forward 35 cm; fitted f 569 / 568 px, HFOV 58.7 deg) agrees with the datasheet to
1 %.  The sensors are mounted portrait, long side along the long side of the portrait monitors: measured
deviation from that alignment 0.5 deg (cam0) and 2.9 deg (cam1).

### 10.12 Capture s4 ("shark" profile, PX4 level offsets zero) and blind scores (2026-12-06)

- `capture_sd.py s4 5.0 3 shark`: climbing spiral, level 6 m, ramp, level 9 m, U-turn, figure-eight (two laps
  each sense, radius 2.5 m, 7.5 m), descending spiral around the take-off point. No yaw in place (largest yaw
  step 10 deg with at least 0.26 m of travel). 2976 frames per camera in 597 s (4.98 per s: lower than the
  7.3 of s2/s3, cause not checked), no dropped records, pose age 10 ms, 9 truth snapshots.
- Landing: the checked return reached the take-off point (0.4 m off) and the drone touched down (simulator
  height 0.01 m), but PX4 did not disarm and its height drifted up to 0.8 m; forced disarm sent by hand.
  `land_checked()` only covers the "below -1 m" case; the land detector problem is open.
- PX4 attitude on the ground after zeroing the offsets: roll 0.3 deg, pitch -0.1 deg (simulator 0 / 0).
- Blind scores, nominal camera model, no correction (`holdout_s4.log`, `neon/m16_verify_s4.log`):

| Method | cells | AUC | found / false (away) at 0.4 m | at 0.8 m |
|---|---|---|---|---|
| residual map, no heights | 29 % | 0.861 | - | - |
| my plane + parallax (`m_c2_parallax.py`) | 7 % | 0.716 | 57 % / 17.6 % (8.7 %) | 39 % / 5.6 % (4.3 %) |
| AgentNeon `m16` sparse only, 160x120 (frozen before the flight, checksum verified) | 29 % | 0.877 | 71 % / 12.4 % (0.7 %) | 58 % / 6.2 % (0.0 %) |
| same, 90th percentile per cell | 29 % | 0.874 | 77 % / 16.5 % (0.7 %) | 63 % / 9.1 % (0.0 %) |
| `m16` dense flow only, 80x60 | 31 % | 0.802 | 62 % / 15.8 % (8.4 %) | 32 % / 1.4 % (0.0 %) |

  My own method lost most of its coverage at the lower frame rate; `m16` did not. AgentNeon's figures for
  `m16` with the in-flight self-calibration (0.893 to 0.897) and his calibration values (cam0 +1.68 / -0.31
  deg, scale +8.3 %; cam1 roll 2.92 deg) are his claims, not rerun by me. The 320x240 hybrid (`m8`) was not
  scored on s4 (my run failed on an output path).

### 10.13 Streaming form and C++ port (2026-12-06)

`m17_stream.py`: `m16` sparse branch with neighbours only from past frames and a per-cell histogram
(`m17_stream.log`). Ring 55 / 30 frames, 10 neighbours: s2 0.893 / 0.890, s3 0.868 / 0.863, s4 0.873 / 0.876.
6 neighbours: about 0.03 lower; 4: fails. The C++ port continues in EXP-s289 (`../s289_relief_port/`).
