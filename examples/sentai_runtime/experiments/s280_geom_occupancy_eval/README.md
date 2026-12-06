# s280 — is the sentai_geom voxel map right?  An evaluation that a random map fails

**WBS**: `OP-S10-W28-T2` · **Started** 2026-12-05 · build 1892 source (commit 1d6e1180), host replay, no board.
Operator: "the 3D module does not really work"; the hand-over reported "Micro XY precision 100 %,
median error 0.00 m" from `replay_precision_recall.py` (other agent's scratch folder).

Data: `lowalt_crowd_7m_dataset.npz` (7 waypoints at 7.5 m over the crowded Paris plaza, 80x60 grey
frames of both cameras + PX4 telemetry) and the AirSim ground truth `lowalt_gt_w{0..6}.npz` (7 MB each,
NOT in git; path at the top of `eval_occupancy.py`).  `host_geom_replay.cc` is the other agent's host
harness, copied here so that it is under version control.

## 1. The old metric is at chance level  ✅ established

Rule of `eval_boxes_vs_gt`: a box is a true positive if any ground-truth point is within 1 m of its
footprint.  Ground truth = 70 k depth points over a crowded plaza.  Random 0.5 m boxes score:
95.1 % (within 6 m of the path), 78.4 % (10 m), 64.7 % (15 m).  The 100 % therefore says nothing, and
every threshold tuned against it was tuned blind.

## 2. Occupancy evaluation with baselines (`eval_occupancy.py`)  ✅ map ≈ random

Map boxes and ground truth rasterised on the same 0.5 m grid, compared only where the nadir depth
maps observed the world; every number printed next to an empty map, a random map with the same number
of cells, and an all-occupied map.  Result, exact cell match:

| band from the path | map recall | random | map false-pos | random | map precision | random |
|---|---:|---:|---:|---:|---:|---:|
| 0–3 m | 27.4 % | 24.9 % | 22.6 % | 26.2 % | 63.9 % | 58.2 % |
| 3–6 m | 0.8 % | 10.6 % | 15.6 % | 10.8 % | 2.4 % | 32.4 % |

"Verified flat" cells: 22 of 28 lie on ground-truth obstacles (79 %; base rate 35 %).  Height error on
matching cells: median 0.92 m.

Caveat on my own ground truth: it took three attempts.  A fixed height threshold labelled ground as
obstacle (plaza at -0.27 m), a local-ground estimate made 78 % of the plaza "occupied", the final one
uses the nadir depth only with each view's median as ground (35 % occupied, plausible for this crowd,
not verified by eye cell by cell).  All three gave "map ≈ random" and "flat cells on obstacles ≈ 79 %".

## 3. Looking for the cause  ⚠️ leads, nothing proven

- `frame_search.py`: the map as it is scores -35 (agree 53, disagree 88; rank 1125 of 1352 flips /
  rotations / shifts).  Rotated 90 deg it scores +74 (mean of all hypotheses -13, std 25).  Suggestive,
  not proof: 194 cells, 1352 hypotheses.
- `axis_check.py`: the frames labelled cam0 do not show the image shift the camera model predicts for
  the logged displacement; the global-shift matcher finds no clear minimum at all (best 10.9, second
  10.9, median 13.3).  By eye (`view_all_frames.png`) w0→w1→w2 move by about 15 and 7 px along x where
  the model predicts 23 and 16.
- PX4 yaw vs AirSim truth: telemetry says 359.9 deg, the AirSim pose of the same instant has yaw about
  -7 deg (`gt_q`).  7 deg is 0.6 m sideways at 5 m, 3.7 m at 30 m.  Not investigated (declination?).
- `view_all_frames.png`: the stream labelled c1 ("45 deg oblique") looks like a top-down view (compact
  blobs on tiles), the one labelled c0 ("nadir") shows elongated figures all pointing the same way.
  `camera_setup.json` says cam0 = nadir.  `which_camera.py` (correlation of each stream with both
  AirSim renders over rotations / flips / crops) is INCONCLUSIVE: correlations 0.3–0.5 and a different
  best transform at every waypoint.  So: a suspicion from looking, no measurement.
- No timestamps: GeomTask pairs "latest PX4 pose" with "latest frame".

## 4. Rig check: which camera sees which monitor, and how  ✅ matches `camera_setup.json`

`pattern_F_2160x1920.png` shown as a spanned wallpaper (black F on white on the left monitor HDMI-3,
white F on black on the right monitor DP-2), both streams read with `grab_streams.py` through
`sentai.flow.gray_snap(cam, 1)` = `sentai_prep_copy_cam_gray()`, build 1890, sequence numbers advancing.
Result in `view_rig_F_both.png` (`rig_F_cam{0,1}.npy`):

| stream | sees | monitor top appears at | monitor right appears at | mirrored |
|---|---|---|---|---|
| cam 0 | left monitor (HDMI-3) | image left | image top | no |
| cam 1 | right monitor (DP-2) | image right | image bottom | no |

This is what `camera_setup.json` documents (cam0 = nadir monitor, left edge = drone forward, top = drone
right; cam1 = front-45 monitor, right edge = far / up).  **The "streams swapped" suspicion of section 3
is refuted at the camera-to-monitor level**, and so is a 90 deg error in the camera mounting model.
cam0 covers about 69 % of the monitor's long side and 86 % of its short side.
Not checked (Unreal was not running): which view Unreal puts on which monitor, in which orientation and
with which field of view.

Mistakes in this step: the first two grabs returned stale frames (sequence number not advancing, the
pipeline was stopped) and then the desktop wallpaper (an alignment target) instead of the pattern,
because the pattern window never opened (no tkinter).  Check the sequence number and look at the frame.

## 5. Nadir camera scale, from Neon's saved data (no flight)  — scale is roughly right, alignment is not

Read first: Neon already verified camera identity and orientation three ways and calibrated the lenses with
ChArUco (`~/.gemini/antigravity-cli/brain/0604e200-.../camera_orientation_check.md`,
`scratch/charuco_cal/charuco_rig_calibration.json`).  Section 4 only repeated that.

`ov_to_scene.py` (SIFT homography, 640x480 cam0 frame -> AirSim bottom Scene image at the same pose, 3 poses):

| pose | inliers | zoom long / short | centre offset | tilt | ground/height per un / per vn at scene FOV 90 |
|---|---|---|---|---|---|
| 20 m | 40 | 0.322 / 0.321 | +3, -3 px | -0.6 deg | 0.382 / 0.286 |
| 12 m | 39 | 0.329 / 0.324 | +3, -2 px | -0.8 deg | 0.390 / 0.288 |
| 6 m  | 18 | 0.322 / 0.321 | +2, +0 px | -1.0 deg | 0.382 / 0.285 |

- The view is isotropic, centred and upright with the documented rotation.  The constants in `sentai_geom.cc`
  (0.357 / 0.298, from the "Step 1" fit) are off by about -7 % and +4 %: their ratio is 1.20 where an isotropic
  lens gives 320/240 = 1.33.  Assumption: scene FOV 90 deg (not recorded in this dataset; the later
  `lowalt_gt_*.npz` record 90).  Cross-check by motion (`scale_check.py`, the one pair without yaw change):
  lateral axis 0.281.
- The "ChArUco + Unreal FOV 115 deg" chain (1.94 / 1.46) is refuted: the monitors do not show a 115 deg view
  (they show about 34 deg across the short side).
- `scale_check.py`: on the same clean pair the forward shift is 0.65 of the prediction, a 5 px (of 80)
  discrepancy that the recorded attitude change (0.7 deg) does not explain -> pose and frame are not
  simultaneous, or attitude lags.
- `solve_cam0_step()` ignores pitch/roll changes below 0.08 rad and searches the ground shift only +-7 px
  around the pose prediction.  1 deg of tilt moves the ground 1.8 px at 80x60, so 4.6 deg is 8.4 px: outside
  the window.  A person's whole parallax signal at 7.5 m is of the same size.
- The 7-frame low-altitude set has 1.5 m steps = about 22 px shift at 80x60 and one frame taken while moving
  (pitch -3.8 deg): not representative of the 20 Hz live loop.  Registration of the 80x60 frames against the
  AirSim image failed (NCC <= 0.22), so nothing is concluded from them.

## 6. Root cause found: the rig's field of view changed under the firmware  (dense capture d1, 2026-12-05 evening)

`capture_dense.py d1 7.5` (debug mission, board on USB REPL, PX4 commanded through the radio router because
PX4's USB belongs to Unreal HIL; pre-flight PASS with 3250 active pedestrians): 151 samples of board pose
(`sentai.link.pose()`), cam0 + cam1 80x60 frames, AirSim kinematics at 30 Hz and 7 depth snapshots.
Slow 0.5 m/s square at 7.5 m plus a climb to 12.5 m and a descent to 5 m.  Landed, disarmed.

`dense_analyze.py dense_d1.npz` (image shift by phase correlation vs board pose, 269 pairs with 6-20 px shift):

| quantity | measured | firmware constant | real lens (ChArUco) |
|---|---|---|---|
| px of ground shift per (forward move / height), 80 px axis | 70 +- 2 | 112.1 | 71.3 |
| px per (right move / height), 60 px axis | 70 +- 2 | 100.5 | 71.3 |
| cross terms | < 1.5 | 1.4 / -5.8 | 0 |
| px per rad of pitch / roll change | about 70-95 | ignored below 0.08 rad | 71 |
| image lags the pose by | about 0.25 s (best fit) | 0 | - |

Cause: every saved AirSim file up to 16:44 records camera FOV 89.9 deg, every file from 17:18 on records
115 deg (`paris_hil_settings.json`, changed at 17:12).  The monitors follow that setting.  Both camera models in
`sentai_geom.cc` were fitted and validated at 90 deg (Step 1 at 09:32, X-ray check at 14:18), and the whole C++
engine (builds 1881-1892, from 17:54) flew at 115 deg: predicted ground motion 1.6x / 1.43x too large.  With the
ground search limited to +-7 px and heights derived from the predicted baseline this explains the "two ground
levels" (the plaza looked sunk by half the flight height) and the misplaced boxes.  115 deg is the right rig
setting: it reproduces the real lens to 2 %.

Fix in `sentai_geom.cc` (host-compiled, not flashed): cam0 constants from the ChArUco focal length; cam1
affine rescaled by tan(57.5)/tan(44.95) = 1.5723 (rig-specific).  Score on d1 (`DENSE=d1 eval_occupancy.py`,
0-3 m from the flight path, exact 0.5 m cells):

| | recall | false-pos | precision | random map: recall / precision |
|---|---|---|---|---|
| as flown (build 1892 constants) | 41.0 % | 33.2 % | 46.3 % | 36.9 % / 41.7 % |
| cam0 fixed | 48.2 % | 31.7 % | 51.5 % | 37.9 % / 40.5 % |
| cam0 + cam1 fixed | 46.0 % | 27.1 % | 54.2 % | 35.9 % / 42.3 % |

First result clearly above chance, still far from usable.  Open: only 15 of 150 frame pairs pass the gates
of `sentai_geom_step()`; tilt is not compensated for cam0; pose is 0.25 s ahead of the image; beyond 3 m the
map is still at chance.  The pre-flight check must also assert FOV 115.
Note: `launch_paris_hil.sh` needs `MAP=/Game/Demo/Maps/Paris_Demo` (the default map has no pedestrian slots).

## 7. Where the signal is lost: alignment, not resolution

- "Only 15 of 150 pairs" is by design, not a gate bug: a pair is formed every `clamp(0.12*alt, 0.65, 1.5)` m
  of travel (0.9 m at 7.5 m = 8.6 px baseline).
- Tilt compensation added to `solve_cam0_step()` (ground search centre moves by `C0_PX_RAD` * tilt change, the
  baseline does not).  Neutral on d1 (slow flight, tilt changes below 1 deg); cam1 already had it.
- `map_vs_gt_d1.png`: the 0.5 m obstacle layer is one blob covering the area the drone flew over, plus a
  column of 2 m boxes ahead of the nose; the truth is scattered pedestrians.  The map says "obstacle" wherever
  it looked.
- `resolution_sweep.py` (Neon's validated benchmark and truth, residual computed at reduced resolution, ground
  aligned by the full-resolution SIFT homography).  AUC motion / one-frame texture:

  | altitude | 640x480 | 320x240 | 160x120 | 80x60 |
  |---|---|---|---|---|
  | 20 m | 0.939 / 0.917 | 0.933 / 0.910 | 0.913 / 0.890 | 0.865 / 0.859 |
  | 12 m | 0.959 / 0.926 | 0.959 / 0.923 | 0.954 / 0.912 | 0.936 / 0.901 |
  | 6 m  | 0.971 / 0.885 | 0.971 / 0.890 | 0.967 / 0.894 | 0.973 / 0.919 |

  With a good ground alignment 80x60 is enough at 6-12 m.  Caution: on this plaza texture alone already
  scores 0.86-0.92 (smooth pavement, people are the only texture), so the benchmark flatters every method.
- `signal_80x60.py d1` (same idea on the dense capture, ground aligned by one global shift): AUC 0.67 image-
  aligned, 0.69 pose-aligned, 0.69 texture only -> one global shift per pair is not a good enough alignment,
  and the image shift exceeds the pose shift by 1-3.5 px when one frame is taken in motion (pose leads image).

Conclusion: keep 80x60, replace the pose-driven patch matcher of the 0.5 m layer by (1) ground registration
estimated from the two images (pose + tilt as the initial guess, sub-pixel, with rotation and scale),
(2) a dense residual score, (3) evidence accumulated per cell over many pairs instead of one-shot decisions.

## 8. Prototype of the replacement for the 0.5 m layer (host only)

`proto_residual_map.py d1`: 185 cam0 pairs 0.6-1.6 m apart; ground registered from the images (pose + tilt as
first guess, phase correlation on top: median correction 0.86 px, 90th percentile 2.2 px); dense residual;
every pixel projected to its 0.5 m cell with the pinhole model; evidence averaged per cell.

| same recall 46 %, 0-3 m from the path | precision | false-pos |
|---|---|---|
| firmware map, camera models fixed (section 6) | 54 % | 27 % |
| prototype | 81 % | 7 % |
| random map | 42 % | 34 % |

Cell-level AUC: 0.865 within 2 m of the path, 0.61 at 2-4 m.  Limits, stated plainly:
- a one-frame texture score reaches 0.852 / 0.60 on the same cells: on this smooth plaza "textured" and
  "obstacle" are almost the same thing, so this scene cannot show what the second frame adds.  A scene with
  flat texture (zebra crossing, shadows, manhole covers) is needed for that.
- at 2-4 m the tops of people are seen obliquely and land in the wrong cell; placing them needs the height
  from the size of the parallax, which the prototype does not estimate yet.

## 9. Second capture (plaza + road with zebra crossing) and a check of what the monitors show

`capture_dense.py d2 7.5 zebra`: 127 samples, 6 truth snapshots, path from the plaza (x -3) to the road (x -13).
Cell scores at recall 46 % (`proto_residual_map.py d2`, `proto_height_map.py d2`, picture `proto_vs_gt_d2.png`):

| score | plaza precision | plaza false-pos | road + zebra false-pos (246 free cells) |
|---|---|---|---|
| motion residual, accumulated | 87 % | 4.6 % | 5.3 % |
| texture of one frame | 78 % | 9.2 % | 6.5 % |
| height from parallax (plane sweep) | 69 % | 13.9 % | 6.8 % |

AUC within 2 m of the path: motion 0.865, texture 0.763, plane sweep 0.783.  At 2-4 m: 0.63 / 0.81 / 0.67.
The zebra crossing is not reported as an obstacle by any of them at 80x60.  The plain residual is the
candidate to port; the plane sweep as written is worse and its height (median error 0.46-0.55 m) is only
useful for placing a cell.  The 2-4 m band is still the weak point.

Rig facts measured after the user noticed that the AirSim picture does not look like the monitor:
- The monitor does NOT show the AirSim `Scene` image.  It shows its central part enlarged 3.2x (template match
  NCC 0.79, centre on centre): horizontal tan half-FOV 0.49, vertical 0.87, against 1.57 / 2.79 for the
  1080x1920 API image at `FOV_Degrees` 115.  3.2 is (16/9)^2.  The board therefore sees about 85 % of the
  monitor width and 63 % of its height.  The camera model in `sentai_geom.cc` is not affected (it was
  measured end to end, pose against image shift), but "FOV 115 reproduces the lens" only holds through this
  crop, and AirSim pictures must not be used to judge what the board sees.
- The AirSim depth image is 256x144 (no `CaptureSettings` for depth) with the same 115 deg across its width
  (edge match against the colour image on 8 snapshots: best scale 4.25 = 4.22 expected, FOV 90 gives 0).
  The truth grid built from it is therefore correctly scaled; it reaches +-11.8 m sideways but only +-6.7 m
  forward at 7.5 m.

## Next
1. (done, section 4) With Unreal running: the same check on what Unreal renders to each monitor
   (a marker drawn on the ground in front of the drone), orientation and field of view.
2. A capture with 100+ frames, each with the pose that belongs to it and the AirSim depth, including a
   pure translation at constant height (checks scale and axis of the nadir model).
3. Pose-to-frame latency on the rig; PX4 vs AirSim yaw.
4. Only then the algorithm, scored with `eval_occupancy.py`.

## 10. Residual layer in C++ (`sentai_geom.cc`, "Solver 4") and first on-board flight (d3, build 1894)

The prototype of section 9 was ported to `sentai_geom.cc`: image-based ground registration per camera,
dense residual normalised by its median, accumulated per 0.5 m cell over a ring of 5 key-frames; a cell is
an obstacle at mean >= 30 (Q4, 16 = median), flat at <= 22, with at least 24 samples.  cam0 now also
compensates tilt (71.34 px/rad).  Host replay of the C++ code on d1/d2/d3: AUC 0.88-0.91 within 2 m and
0.80-0.87 at 3-6 m (`resid_cpp_d1_d2.txt`, `resid_cpp_vs_gt.png`); the zebra crossing is classified flat.

Flight d3 (plaza + zebra, GeomTask on the board, USB debug mode), `board_d3_score.txt`:

| distance from path | obstacle precision | random map | recall | false positives |
|---|---|---|---|---|
| 0-3 m | 93.9 % | 22 % | 62.6 % | 1.1 % |
| 3-6 m | 64.7 % | 20 % | 66.7 % | 9.2 % |

Board and host replay give the same class on 99.4 % of 628 common cells.

## 11. Board resets with the detection pipeline running (root cause and fix: section 13)

Two of three attempts at the next flight (d4) ended in a board reset in the air (the drone landed by itself).
Every reset left a CPU fault record, not a watchdog reset: mostly `USAGE_FAULT UNALIGNED` at
`USB_HostSend` called from `USB_HostEdgeTpuBulkOutSend` with `hostHandle = 0x04FB0121`, twice `INVSTATE`
with the PC inside the heap.  The fault is in the Edge TPU USB path of the detection pipeline, which the
capture script starts only because its PrepTask produces the 80x60 grey frames the map consumes.

What was established:
- `ground_stress.py` reproduced it on the ground in 28-96 s (6 of 7 runs), later not at all (12 runs of
  140-170 s on build 1895 without a reset).  What differs between the two periods is unknown.
- `sentai_geom.cc` is clean under ASan/UBSan on the host (`host_stress.cc`, replays d1-d3).
- Task stack headroom is constant over a 150 s run (29 tasks logged); the "up=" time in the fault record is
  the 5 s watchdog tick, not the fault time.
- A real use-after-free exists: on a USB detach `USB_HostEdgeTpuDeinit` frees the class instance while
  `TpuDriver::usb_instance_` keeps the pointer.  A DWT watchpoint on the detach counter never fired, so
  it is not proven to be the cause.
- Build 1895 adds `DebugMon_Handler` + `SERR_SYS_WATCHPOINT` so a DWT comparator armed from the REPL
  (`ground_stress.py ... watch`) records the PC of the write.
- Separate observation: in one stress run cam1 stopped delivering frames half-way (counter stuck at 180).

## 12. Flight d5 without the TPU (`NOTPU=1`, build 1895): whole flight recorded

`NOTPU=1` makes `capture_dense.py` / `ground_stress.py` use `sentai.pipeline.prep_start()` (frames are
prepared, no model loaded, no inference).  Flight d5 (takeoff to 10 m, square at 7.5 m, climb to 12.5 m,
descent to 5 m, return, landing) completed without a reset.  All cells the board produced during the whole
flight, `board_d5_score.txt`:

| distance from path | obstacle precision | random map | recall | false positives |
|---|---|---|---|---|
| 0-3 m | 94.9 % | 52 % | 40.5 % | 2.4 % |
| 3-6 m | 78.2 % | 56 % | 68.3 % | 24.0 % |
| 6-10 m | 33.3 % (6 cells) | 24 % | 50 % | 30.8 % |

The truth here is the union of nine snapshots, which is why the base rate is 52-56 % instead of ~21 %
(moving pedestrians accumulate); recall and the "flat but occupied" share (40 %) are depressed by the same
effect and are not comparable with d3.  One flight, not repeated.

## 13. Board reset root cause: SEMC queue B reordering loses D-cache line write-backs  (2026-12-06, fix in build 1927)

Done on the ground, without Unreal and without flying.

**Reproduction.** `reset_repro_runs.sh <log> 90 <runs> tcp` starts the detection pipeline (TPU on), flow
and geom steps for 90 s while `reset_repro_netload.py` floods the board over USB-Ethernet with TCP
connects.  On the unfixed firmware a run ends in a reset in 30-60 % of the cases, depending on the build
(the rate moves with the memory layout: 0 of 12 on one diagnostic build, 4 of 8 on the next).

**What the fault records show.** Never the same code location, always the same pattern: a function pops a
wrong return address from a task stack in SDRAM (det_infer, UsbHostTask, link_rx, tcpip_thread).  The raw
stack dump added to the fault record shows that one 32-byte cache line of the stack holds the content it
had before the task was last switched out; the stores made after the task resumed are gone, the lines
next to it are current.  The earlier symptoms (garbage `hostHandle`, garbage qTD list head) are the same
thing hitting a heap object.

**Ruled out by test** (each with the reproduction above): FreeRTOS port / BASEPRI erratum (CPU is r1p2),
lazy FP stacking, tickless idle, D-cache invalidate by address over the victims (inventory: none), a
runtime cache disable (only at boot), EHCI qTD list handling, orphaned URBs after a timeout, a stack
pointer shift, a context-switch mismatch.  Moving the two usual victim stacks to DTCM only moved the fault
to the next task with a stack in SDRAM.

**What decided it** (`reset_repro_semc_bisect.log`):

| change, everything else equal | result |
|---|---|
| SDRAM MPU region write-through instead of write-back | 0 lost of 26 over three builds; on build 1925, alternating, write-back lost 4 of 8 and write-through 0 of 8; loop rate drops from 360 to 200 |
| amplifier task (stores to and reads 128 SDRAM lines every tick) | write-back: reset within 1-5 s on every run, with or without network load; write-through: 3 of 3 survive 60 s |
| amplifier, SDK typical `BMCR1` instead of the W24-T12 weights | no difference: with either set 5 of 6 runs reset within 1-5 s and the sixth died during pipeline start |
| amplifier, `BMCR0 = 0` only | resets (3 of 3) |
| amplifier, `BMCR1 = 0` | survives 60 s (3 of 3; 4 of 4 with `BMCR0 = 0` as well) |
| amplifier, one `BMCR1` field at a time | WPH (page hit) alone resets, WBR (bank rotation) alone resets; WQOS, WAGE, WRWS alone survive 2 of 2 each |

So the SEMC's SDRAM command queue B, with a page-hit or bank-rotation weight, now and then returns a
cache line with the content of its previous write-back.  This fits a linefill served ahead of the queued
eviction write of the same line; the reordering was not observed on the bus, it is inferred.  It is not
specific to the W24-T12 tuning of 2026-10-31: the SDK default weights fail as well.  The Cortex-M7 errata
notice has no open erratum that matches (1313001 needs a write-through store).

**Fix.** `BOARD_InitSEMC` (`libs/nxp/rt1176-sdk/board_hardware.c`) leaves queue B off
(`queueWeight.queuebEnable = false`, `SEMC->BMCR1 = 0`) and no longer overrides the weights afterwards.
Read back on the board: `BMCR0 = 0x00104085`, `BMCR1 = 0`.  Cost: the 5 ms on the SXGA Edge TPU transfer
that W24-T12 had gained; the VGA45 loop rate is unchanged (360 iterations per 90 s run).

**Proof on the clean build 1927.**
- `reset_repro_ab_b1927.log`: 20 alternating runs, 90 s + TCP load, same binary.  Old weights poked back
  at start (`BMCR1=0x4060FFFF`): 3 of 10 reset (30, 32, 38 s).  Fix as built: 0 of 10.
- `reset_repro_fixed_b1927.log`: 20 more runs on the fix alone: 20 survived, 0 reset.
  Together 30 of 30 runs of 90 s without a reset where the old setting loses about one in three.

**Kept from the hunt.** The fault record now carries `EXC_RETURN`, xPSR, r12, SP, the task name and 32 raw
words around the exception frame (`sentai_fault.cc`); without them this class of fault cannot be read.

**Not fixed here** (found on the way, each still a real defect): `USB_HostEdgeTpuDeinit` frees the class
instance while `TpuDriver::usb_instance_` keeps the pointer; the EHCI driver links a transfer into the
pipe list outside the lock; the Edge TPU driver sends 8-byte headers from stack buffers and never cancels
a timed-out URB; static tasks (geom/nav/link_tx) can be re-created before the idle task reaped them.

