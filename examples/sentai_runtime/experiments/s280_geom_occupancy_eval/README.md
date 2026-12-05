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

## Next
1. (done, section 4) With Unreal running: the same check on what Unreal renders to each monitor
   (a marker drawn on the ground in front of the drone), orientation and field of view.
2. A capture with 100+ frames, each with the pose that belongs to it and the AirSim depth, including a
   pure translation at constant height (checks scale and axis of the nadir model).
3. Pose-to-frame latency on the rig; PX4 vs AirSim yaw.
4. Only then the algorithm, scored with `eval_occupancy.py`.
