# Handover: structure from motion on the spiral flight (EXP-s287, 2026-12-06)

For a second agent working in parallel. Everything you need is on this machine. Work on the host only.

## The task

Recover the 3D structure of the scene (a height map of the ground with the obstacles on it) from the
images recorded by the SentAI board during a spiral (helix) flight, well enough to pick a safe landing
area. Geometry and mathematics only: no neural network, no Edge TPU, no person detector. People are
static props on this rig and count as obstacles like any street furniture.

The spiral is the hardest trajectory we have (slow, 0.3 m/s, yaw changing, short baselines, repetitive
pavement, a crowd of about 144 static pedestrians). If a method works here it works on the easier paths.

Final target is an NXP RT1176 Cortex-M7 (no GPU, about 13 MB heap, images 320x240 grey at about 7 frames
per second per camera, firmware works at 80x60 today). A host prototype in Python comes first; say what
its cost would be on the M7, do not port anything.

Preference of the operator: adopt and tune a published method before inventing one. Name the paper.

## Hard rules

- Host only. Do not touch the board (USB REPL), PX4, the radio, Unreal / AirSim, or fly anything.
- Simulator truth (AirSim depth, poses) is for scoring only. Never feed it to the method.
- Write your files in a new sub-folder `agent2/` of this experiment folder. Do not edit the existing
  scripts (import them). Do not commit or push; the operator's main agent does that.
- No scratch files in `/tmp`.
- Report to the operator in Romanian; code, comments and notes in English.
- Report honestly: a score at chance level is a result; say so.

## Where things are

Experiment folder (all paths below are relative to it):
`/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s287_local_map_forgetting/`

Read first: `README.md` sections 9, 10, 10.1, 10.2 (what was tried today and the numbers).

Python with OpenCV and numpy (no scipy, no matplotlib): `/home/bogdan/.colosseum_venv/bin/python`.
System `python3` has matplotlib but no OpenCV.

### Recorded flights (local, git-ignored)

| Tag | Folder | What | Pose quality |
|---|---|---|---|
| `s2` | `sd_s2/` (657 files, 580 MB) | 548 s, two spirals at about 7-8 m: H1 fixed yaw, H2 facing the centre. 3938 frames per camera. **Use this one.** | 50 Hz, pose age 11 ms |
| `c1` | `sd_c1/` | 151 s calibration manoeuvre (steps of +-1.5 m north / east, +-40 deg yaw) | same as s2 |
| `s1` | `sd_s1/` | 619 s morning flight | poor: position at 3 Hz |

Both cameras are in the same files: cam 0 looks straight down (nadir), cam 1 looks forward, tilted 45
degrees down. Frames are 320x240, 8-bit luma.

Record format (`hirec.py`, `parse()`): 96-byte header + 76800 bytes of luma, 12 records per file.
Header struct `"<IHBBIIHH14fII12x"`: magic 'HREC', version, cam, pose_ok, seq, tick_ms, w, h,
pose[14] = x y z vx vy vz roll pitch yaw rel_alt amsl home_x home_y home_z (PX4 local NED, radians),
pose_t_ms, frame_no.

Loader: `sd_load.load(tag, lag_s, cam)` returns `P, IMG, TH, info`.
`P[:, 1]` north, `P[:, 2]` east (m), `P[:, 7]` roll, `P[:, 8]` pitch, `P[:, 9]` yaw (rad, unwrapped),
`P[:, 10]` height above the take-off ground (m). `IMG` is n x 240 x 320 uint8. `TH` is host time.
The image is 0.2 to 0.3 s older than the pose with the same tick; pass `lag_s=0.25`.

### Camera models

- Nadir (cam 0), pinhole from a ChArUco calibration: with `un = (u - 159.5) / 160`, `vn = (v - 119.5) / 120`,
  a ground point under the pixel is `forward = -0.5607 * un * z`, `right = -0.4205 * vn * z` (z = height).
  Roll / pitch shift the image by 285.4 px per radian (see `plane_map` in `mvs_sweep.py`, `ab` in
  `m_c_tracks.py`). Use the central part of the image: the rim (radius above 0.6 of the half-size)
  carries a fixed dark pattern of the rig (monitor frame, vignette) that produces false heights.
- Forward (cam 1): affine ray model copied from the firmware (`sentai_geom.cc`, constants `C1_*`), see
  `fwd_ground.py` and `ground()` in `m_c3_ground.py`. **Only roughly right, never calibrated at the
  current rig setting.** Two forward frames spread on the ground still disagree by about 26 % of the
  baseline. `cam1_fit.py` is an unfinished attempt to fit it from ground tracks (written, never run to
  the end).

The rig: the cameras look at two monitors that show the simulator. Do not judge what the board sees from
the AirSim API images in `dense_*_gt_*.npz` (`bot_rgb`, `frt_rgb`); the monitor shows only their central
part, enlarged.

### Truth and scoring

- `dense_s2_gt_0..15.npz`: 16 simulator snapshots during the flight (depth 256x144 for both cameras,
  camera pose). `truth_aligned.py` turns them into 0.5 m ground cells: obstacle / free, with the top
  height (`consolidated(tag, True)`). Snapshots are aligned to each other first (they were 0.2 m apart).
- `truth_points_s2.npz`: the truth as points (n, e, h), for pictures.
- `dense_s2_gtpoll.jsonl`: simulator pose track, used only to align the clocks (`sd_load.clock_offset`).
- **Scorer: `score_grid.py <tag> <grid.npz> ...`**. Your method writes a file with `h` (2D array of heights
  above ground in metres, NaN where unknown; first axis north, second east), `n0`, `e0` (world position
  of the corner) and `cell` (m). It prints: cells covered, AUC, obstacle cells found and free cells
  flagged at 0.4 m and 0.8 m, the share of false flags away from any true obstacle, height error.
  A file whose name contains `residual` is treated as a score without heights.
- Picture of a result in 3D: `mvs_render.py` (system python3).

## What exists and how it scored on s2

| Method | Script | AUC | found at 0.4 m | free flagged (away from obstacles) |
|---|---|---|---|---|
| ground-registered residual map, no heights (reference) | `proto_helix.py`, `grid_residual.py` | 0.883 | - | - |
| plane sweep with known poses, 8 neighbours | `mvs_sweep.py` | 0.682 | 36 % | 3.0 % (4.7 %) |
| pair stereo, OpenCV SGBM after ground alignment | `m_a_stereo.py` | 0.785 | 67 % | 17.1 % (19.8 %) |
| corner tracks triangulated with PX4 poses | `m_c_tracks.py` | 0.767 | 71 % | 24.9 % (14.7 %) |
| corner tracks, plane + parallax (ground homography by RANSAC) | `m_c2_parallax.py` | **0.868** | 73 % | 10.5 % (**3.7 %**) |
| same in ground coordinates, either camera, nadir | `CAM=0 m_c3_ground.py` | 0.847 | 67 % | 10.5 % (2.3 %) |
| same, forward camera | `CAM=1 RIM=1.2 MAXLEN=150 m_c3_ground.py` | 0.622 | 66 % | 43.1 % (28.7 %) |
| forward camera on the ground plane vs nadir mosaic | `fwd_residual.py` | 0.63 | - | - |

All of these cover only about 20 % of the truth cells (centre of the nadir image along the path).

## Open problems (pick any)

1. **Heights are about 0.5 m too low** on found obstacles in every method. Cause unknown.
2. **One third of the obstacle cells are missed** by the best method. Sparse corners: no corner on a
   person, no point. A dense or semi-dense method on top of the same ground alignment may do better.
3. **The forward camera is unused.** It sees 60 % of the truth cells (three times the nadir coverage) and
   every place is seen by it first, then by the nadir camera, from a very different angle. It needs a
   correct camera model first (fit it from the data: ground points must land on the same ground position
   from every frame, and on what the nadir camera sees). On the ground plane a standing person is smeared
   over 0.7 to 4 m, so plain ground-plane differencing fails in a crowd.
4. **Depth filter per image block** (Forster et al., ICRA 2015, REMODE on a phone CPU: one filter per 8x8
   block, 6-10 frames to converge) was planned as method B and not written.
5. Pose errors: PX4 position drifts by decimetres over tens of seconds. Methods that align the ground from
   the image (phase correlation, homography on tracks) work; methods that trust the pose do not.
6. Anything better you find in the literature for monocular or two-camera structure from motion with
   approximately known poses at low resolution.

Papers already read: Forster 2015 (elevation mapping with REMODE), Schoppmann 2021 and Domnik 2021 (JPL,
keyframe pair + block matching + Kalman elevation map), Collins 1996 (plane sweep), Okutomi and Kanade
1993 (multi-baseline), Irani and Anandan 1996 (plane + parallax), TinyVIO (FAST + LK on the RT1170).

## What to deliver

In `agent2/`: your scripts, a `grid_s2_<name>.npz` per method, the `score_grid.py` lines in a log, and a
short `NOTES.md` with what you tried, the numbers, what failed and why, and what it would cost on the M7.
Beat this to matter: AUC above 0.87 with heights, or clearly more coverage at the same false-flag rate.
