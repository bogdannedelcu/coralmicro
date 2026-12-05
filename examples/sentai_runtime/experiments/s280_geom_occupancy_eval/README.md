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

## Next
1. On the rig, with the drone on the ground: one solid test image per monitor (different on each),
   read both streams through `sentai_prep_copy_cam_gray` → which camera id sees which monitor, in which
   orientation.  Settles the label question in minutes.
2. A capture with 100+ frames, each with the pose that belongs to it and the AirSim depth, including a
   pure translation at constant height (checks scale and axis of the nadir model).
3. Pose-to-frame latency on the rig; PX4 vs AirSim yaw.
4. Only then the algorithm, scored with `eval_occupancy.py`.
