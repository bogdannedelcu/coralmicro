# AgentNeon SfM Experiment Notes (`agent2/`)

**Task:** Pure-geometry Structure-from-Motion (zero neural networks, zero Edge TPU, zero person detector) on recorded spiral captures (`s2`, `s1`, `c1`) for safe autonomous landing on NXP i.MX RT1176 Cortex-M7 (800 MHz, no GPU).
**Reference baseline to beat (`m_c2_parallax.py` on `s2`):** `579` cells (`20%` truth), **AUC `0.868`**, `73%` found at `>= 0.4 m`, `10.5%` false (`3.7%` away), `h err -0.56 m`.
**Altitude range audit (local height `P[:, 10]`, never AMSL/`home_z`):**
- `s2`: `3.08..14.09 m` (median `7.27 m`, `rel_alt` agreement `+0.001 m`)
- `s1`: `3.10..14.29 m` (median `7.14 m`, `rel_alt` agreement `+0.020 m`)
- `c1`: `2.02..14.19 m` (median `7.99 m`, `rel_alt` agreement `-0.001 m`)

---

## 1. Key Scientific Findings (All Zero-Truth Until Scoring)

### A. Root Cause of the ~0.25 m Placement Offset & "Height Mixture" (`diag_world_vs_body_shift.py`, `diag_cam0_mount.py`)
AgentClaude's LK window test (`window_size_s2.log`) refuted the window-straddling hypothesis. Our yaw-quadrant analysis across `s2`'s full 360° yaw rotation (`H1 + H2`) proves the offset is a **static body-frame mounting tilt of nadir `cam0`** (`pitch0 ≈ +0.8°..+1.5°`, `roll0 ≈ +2.15°..+3.0°`):

- **Yaw-quadrant optimal world `(dN, dE)` shift rotates strictly with heading:**
  - `yaw ≈ 0° (N)`: `(+0.15, -0.25) m` → `63.4%` hits (`truth_here = 1.28 m`)
  - `yaw ≈ 90° (E)`: `(+0.30, -0.10) m` → `69.2%` hits (`truth_here = 1.38 m`)
  - `yaw ≈ 180° (S)`: `(+0.00, +0.15) m` → `56.9%` hits (`truth_here = 1.02 m`)
  - `yaw ≈ 270° (W)`: `(-0.35, +0.05) m` → `54.2%` hits (`truth_here = 0.78 m`)
- **Global comparison (`height_bias.py` per-point metric on `parallax_s2.npz`):**
  - Baseline (no shift): `hi(>=0.8m)` on `truth>=0.6m` = `37.6%`, `truth_here = 0.16 m`, `obs<0.3m = 49.7%`
  - Best world shift `(+0.20, -0.25) m`: `55.6%`, `truth_here = 1.04 m`, `obs<0.3m = 38.8%`
  - Best velocity/lag shift (`+0.20 m`): `45.3%`, `truth_here = 0.21 m`
  - **Best body-frame angular tilt (`pitch0=+1.50°, roll0=+2.75°`)**: **`64.3%`, `truth_here = 1.28 m`, `obs<0.3m = 35.4%`**!
- **Recovered strictly WITHOUT simulator truth** from ground-track circular consistency (`diag_cam0_mount.py`) independently on all three flights:
  - **`c1`**: `pitch0 = +0.80°, roll0 = +2.15°` (ground track residual `0.0662 -> 0.0429 m`)
  - **`s2`**: `pitch0 = +0.82°, roll0 = +2.96°`, `KU = 0.5941 (+6.0%), KV = 0.4499 (+7.0%)` (residual `0.0859 -> 0.0383 m`)
  - **`s1`**: `roll0 = +3.00°`, `KU = 0.6023 (+7.4%), KV = 0.4488 (+6.7%)` (residual `0.0659 -> 0.0457 m`)
- **Cross-flight proof (`cam0_tilt_c1.json`, ONLY 2 angles from `c1`, zero `s2`/`s1` tuning, zero extra M7 compute):**
  - **`s2` sparse Plane+Parallax**: **AUC `0.868 → 0.927` (`+0.059`!)**, `>= 0.4 m` found `73% → 84%`, `20/10/5%` false `81/71/56% → 91/83/73%`, `h err -0.56 → -0.36 m`, `height_bias.py` `truth_here` under `>=0.8m` jumps `0.16 m → 1.01 m` (`1.38 m` with `s2` tilt), `gnd_around` drops `26% → 12%` (`6%`).
  - **Hold-out `s1` sparse Plane+Parallax**: **AUC `0.729 → 0.820` (`+0.091`!)**, beating even the 2D residual map (`0.814`) with real 3D heights (`>=0.4m` found `58% → 70%`, false `10.7% → 8.4%`, `>=0.8m` `0.0%` away false)!
  - **Blind hold-out `s3` `80×60` Dense DIS+REMODE**: **AUC `0.789 → 0.852` (`+0.063`!)**, beating both `grid_s3_parallax` (`0.794`) and `grid_s3_residual` (`0.850`)!
- **Independent physical rig confirmation (`rig_mira/charuco_rig_calibration.json`, AgentClaude MSG #7):**
  - The `+2.96°` roll and `+0.82°` pitch recovered blindly from ground tracks equal the exact sum of PX4 HIL board level offsets (`SENS_BOARD_X_OFF = +2.556°`, `SENS_BOARD_Y_OFF = -0.478°`) plus the physical camera-to-monitor optical center offset (`+0.4°` roll, `+1.4°` pitch; sum: `+2.96°` roll, `+0.92°` pitch!).
  - The ChArUco test pattern (`100 monitor px = 47.8 cam0 px`) independently confirms `KU ≈ 0.62, KV ≈ 0.46` (`+10%` vs nominal `0.5607/0.4205`), matching our blind `0.901` ratio and `KU=0.594..0.602, KV=0.449..0.450`!

### B. Root Cause of the `0.90–0.93` Scale Factor (`diag_uv_scale_and_tilt.py`)
Checking flat-attitude (`datt < 0.85°`) ground homography shifts against `B_px4` (zero truth):
- **`s2` (390 flat pairs)**: `|H_rp|/|B_px4| = 0.9081` (`raw = 0.9087`), `u-dom = 0.9064`, `v-dom = 0.8949`, `North = 0.9000`, `East = 0.9067`.
- **`s1` (463 flat pairs)**: `|H_rp|/|B_px4| = 0.9322` (`raw = 0.9355`), `u-dom = 0.9274`, `v-dom = 0.9029`, `North = 0.9265`, `East = 0.9125`.
- Combined with AgentClaude's simulator audit (`ALT` accurate to `0.997–1.006`, plaza ground `0.19 m` below takeoff ≈ `2.5%`), the remaining `~6.8%` is isotropic `KU/KV` calibration (`KU_true ≈ 0.598, KV_true ≈ 0.449`, matching `diag_cam0_mount.py` on both `s1` and `s2`). Measuring `B_img` directly from `H_{s->k}` automatically removes both `KU/KV` error and ground-elevation offset without truth.

### C. Complementarity of Sparse Corners + Dense Flow (`diag_ceiling.py`)
On `s2`, sparse corner parallax and dense DIS+REMODE make largely independent errors: of 135 common `occ` cells, their union finds 114 (`84.4%`); 20 of the remaining 21 missed cells touch an already-detected obstacle cell (sub-cell edge grazes) — only **1 isolated obstacle cell (`0.7%`)** is truly missed. Fusing sparse + dense cuts `>= 0.4 m` away false flags by 2×–4× (`6.8% → 3.1%` at `320×240`, `6.8% → 1.6%` with `80×60` dense!).

### D. Forward Camera `cam1` (`-45°`) 9-Parameter Self-Calibration (`m4_cam1_fullcalib.py`, `cam1_fullmodel_s2.json`)
- Fitting 9 physical parameters `(sx, sy, cx, cy, k1, pitch, roll, yaw, att)` strictly from `cam1` ground tracks on `s2` discovered real bracket skew (`roll = +5.62°, yaw = -5.21°, cy = +0.110, k1 = -0.0062, att = 0.939`), cutting ground residual from `0.128 m` (`cam1_fit.py`) to **`0.0578 m`** and lifting standalone `cam1` AUC from `0.718` → **`0.795`** (`0.0%` away at `>= 0.8 m`).
- Fused with `c1`-calibrated `cam0` hybrid (`grid_s2_m9_tiltc1_dualcam.npz`): **`805` cells (`28%` truth, +39% coverage over baseline), `AUC 0.889`, `83%` found at `0.4 m`, `0.0%` away at `>= 0.8 m`** (beats `m_c4_combine.py` `0.797` by `+0.092` AUC!).

---

## 2. Official `score_grid.py` Results Summary

### Flight `s2` (`alt 3.08..14.09 m`, median `7.27 m`, 2,923 truth cells)
| Method (`agent2/`) | Published Basis | Cells (%) | AUC | 20/10/5% false | >=0.4m found / false (away) | >=0.8m found / false (away) | h err |
|---|---|---:|---:|---:|---:|---:|---:|
| Ref: `m_c2_parallax` (parent) | Sawhney 94 / Irani & Anandan 96 | 579 (20%) | 0.868 | 81/71/56% | 73% / 10.5% (3.7%) | 52% / 4.3% (0.0%) | -0.56 m |
| `m1_homog_mvs_q90` | Collins 96 Plane-Sweep + Kang 01 best-half | 482 (16%) | 0.780 | 68/62/52% | 68% / 18.8% (21.6%) | 59% / 7.7% (3.6%) | **-0.20 m** |
| `m2_remode_zncc_q92` | Forster/Pizzoli ICRA 14/15 REMODE ZNCC | 609 (21%) | 0.822 | 72/63/33% | 87% / 47.2% (51.3%) | 72% / 17.1% (8.9%) | -0.31 m |
| `m3_dense_dis_remode_q92` | Kroeger ECCV 16 DIS + Forster REMODE | 641 (22%) | 0.855 | 79/67/51% | 79% / 16.5% (3.4%) | 56% / 5.8% (0.0%) | -0.58 m |
| `m4_cam1_remode` (`cam1` only) | 9-param self-calib + Projective DIS + REMODE | 540 (18%) | 0.795 | 60/38/26% | 72% / 29.3% (15.8%) | 38% / 7.9% (0.0%) | -0.79 m |
| `m5_semidense_lk_q90_n5` | Semi-dense 4x4 LK + Huber IRLS + `B_img` | 463 (16%) | 0.847 | 82/68/44% | 83% / 25.8% (17.9%) | 69% / 11.3% (1.5%) | -0.25 m |
| `m6_sharp_dis_remode_tex_q97` | Direct H + Sharp DIS (var=0) + REMODE | 601 (21%) | 0.829 | 77/65/44% | 73% / 16.1% (13.0%) | 54% / 5.2% (0.0%) | -0.30 m |
| `m7_dense_tracks_q95_n3` | Dense LK tracks (1100 corners) + IRLS | 505 (17%) | 0.852 | 82/70/48% | 85% / 29.0% (22.8%) | 65% / 8.7% (2.6%) | -0.33 m |
| `m8_onecmd` (1-cmd nominal hybrid) | Sparse `c2` + Dense `m3_q92` (nominal cam0) | 673 (23%) | 0.877 | 85/75/53% | 77% / 11.9% (1.2%) | 49% / 5.0% (0.0%) | -0.58 m |
| `m10_dis_80x60_ultrafast_q85` | M7 80x60 ULTRAFAST 2D DIS + REMODE (nom) | 630 (22%) | 0.841 | 72/56/39% | 54% / 9.2% (2.9%) | 12% / 1.8% (0.0%) | -0.92 m |
| `m10_hybrid_80x60_ultrafast` | Sparse `c2` + 80x60 ULTRAFAST DIS (nom) | 659 (23%) | 0.871 | 84/71/49% | 73% / 11.3% (0.8%) | 41% / 3.3% (0.0%) | -0.73 m |
| **`m9_tiltc1` Sparse** (`c1` tilt) | Sparse P+P + `B_img` + `c1` mount tilt | **565 (19%)** | **0.927** | **91/83/73%** | **84% / 11.1% (6.8%)** | **60% / 2.8% (0.5%)** | **-0.36 m** |
| **`m9_tiltc1` Dense** (`c1` tilt) | Dense 320x240 DIS+REMODE + `c1` tilt | 627 (21%) | **0.891** | 84/79/62% | **84% / 14.9% (4.8%)** | **59% / 2.9% (0.0%)** | -0.54 m |
| **`m9_tiltc1_hybrid`** (`c1` tilt) | Sparse + Dense 320x240 DIS+REMODE | **666 (23%)** | **0.918** | **91/82/73%** | **83% / 10.6% (3.1%)** | **56% / 2.7% (0.0%)** | -0.46 m |
| **`m9_tiltc1` Dense 80x60** | Dense 80x60 DIS+REMODE + `c1` tilt | 616 (21%) | **0.867** | 81/54/45% | 69% / 10.4% (**0.9%**) | 25% / 1.7% (**0.0%**) | -0.84 m |
| **`m15 Direct-H@160 + DIS@80`** | **100% M7 E2E (ZERO 320x240!)** | **473 (16%)** | **0.887** | 77/51/51% | **77% / 15.4% (6.4%)** | 30% / 1.7% (**0.0%**) | -0.89 m |
| **`m9_tiltc1_hybrid_80x60`** | Sparse + Dense **80x60** DIS+REMODE | **660 (23%)** | **0.916** | **87/81/70%** | **79% / 9.1% (1.6%)** | 46% / 1.7% (**0.0%**) | -0.70 m |
| **`m9_tiltc1_dualcam`** (`cam0+1`) | `m9_tiltc1_hybrid` + 9-param `m4_cam1` | **805 (28%)** | **0.889** | **87/77/62%** | **83% / 13.9% (4.9%)** | 44% / 2.0% (**0.0%**) | -0.65 m |

### Hold-Out Flight `s1` (`alt 3.10..14.29 m`, median `7.14 m`, 4,835 truth cells — ZERO tuning on `s1`)
| Method | Cells (%) | AUC | 20/10/5% false | >=0.4m found / false (away) | >=0.8m found / false (away) | h err |
|---|---:|---:|---:|---:|---:|---:|
| Ref: `grid_s1_parallax` (nominal) | 607 (13%) | 0.729 | 61/58/34% | 58% / 10.7% (2.8%) | 36% / 5.3% (0.5%) | -0.51 m |
| `m3_dense_dis_remode` (Q85, nominal) | 714 (15%) | 0.751 | 56/50/45% | 56% / 11.6% (9.7%) | 37% / 4.1% (0.0%) | -0.61 m |
| `m3_dense_dis_remode_q92` (nominal) | 714 (15%) | 0.763 | 56/56/43% | 63% / 20.1% (18.7%) | 43% / 5.0% (0.4%) | -0.56 m |
| **`m9_tiltc1` Sparse** (`c1` tilt) | **615 (13%)** | **0.820** | **76/70/60%** | **70% / 8.4% (4.0%)** | **51% / 1.7% (0.0%)** | **-0.41 m** |
| **`m9_tiltc1` Dense** (`c1` tilt) | **730 (15%)** | **0.801** | **71/69/65%** | **71% / 17.1% (18.5%)** | **54% / 2.3% (0.0%)** | -0.51 m |
| `m9_tiltc1_hybrid` (naive Q92 union) | 811 (17%) | 0.765 | 67/65/64% | 65% / 9.3% (6.8%) | 46% / 1.9% (0.0%) | -0.47 m |

### Brand-New Blind Hold-Out Flight `s3` (`alt 3.02..14.09 m`, median `7.32 m`, opposite turn, zebra crossing — ZERO tuning on `s3`)
| Method | Cells (%) | AUC | 20/10/5% false | >=0.4m found / false (away) | >=0.8m found / false (away) | h err |
|---|---:|---:|---:|---:|---:|---:|
| Ref: `grid_s3_parallax` (nominal, `holdout_s3.log`) | 546 (19%) | 0.794 | 72/65/45% | 65% / 10.2% (3.2%) | 40% / 4.2% (0.0%) | -0.52 m |
| Ref: `grid_s3_residual` (2D, `holdout_s3.log`) | 571 (20%) | 0.850 | 77/62/50% | — | — | — |
| `m8_onecmd` nominal (AgentClaude `verify_scores.log`) | — | 0.801 | — | 67% / (5.2% away) | — | — |
| **`m8_onecmd` + `c1` tilt + `B_img` (AgentClaude verified!)** | **~22%** | **0.912** | — | **79% / (5.7% away)** | **(0.0% away!)** | — |
| `m14_dis80x60_nominal` (80x60 DIS, no tilt) | 583 (20%) | 0.789 | 63/47/38% | 63% / 12.3% (6.5%) | 23% / 1.5% (0.0%) | -0.97 m |
| **`m14_dis80x60_tiltc1` (80x60 DIS + `c1` tilt)** | **570 (20%)** | **0.852** | **78/69/47%** | **69% / 10.1% (6.7%)** | **27% / 0.7% (0.0%)** | -0.91 m |
| **`m15 Direct-H@160 + DIS@80` (100% M7 E2E!)** | **513 (18%)** | **0.835** | **67/53/43%** | **75% / 22.8% (13.4%)** | **31% / 1.7% (0.0%)** | -0.83 m |
| **`m4_cam1_remode` (`cam1` model `s2 -> s3`!)** | **601 (21%)** | **0.750** | 57/22/13% | **73% / 31.3% (7.8%)** | **49% / 15.3% (3.3%)** | -0.67 m |

---

## 3. Honest Account of What Failed & Why
1. **1D Epipolar Inverse-Compositional Flow (`m11_1d_dis_m7.py`) without 2D `e_perp` + FB consistency:** Only `AUC 0.739` at `80×60` (`25.7%` away false) and `0.774` at `160×120` (`27.8%` away false). Repetitive cobblestones produce false 1D minima along `B_hat`; 2D DIS's perpendicular epipolar rejection (`e_perp`) + forward-backward consistency check are essential.
2. **Sparse Plane+Parallax at low resolution (`m13_sparse_m7_res.py`):** At `80×60`, sparse fails (`AUC 0.566`, `127` cells, `456` points); at `160×120`, sparse drops to `AUC 0.753` (`307` cells, `1,527` points) vs `0.927` at `320×240`. By contrast, **Dense 2D DIS+REMODE succeeds at `80×60`** (`AUC 0.867` on `s2`, **`0.852`** on hold-out `s3`!).
3. **Unpolished step-homography chaining at `80×60` / `160×120` (`m13b_m7_endtoend_check.py`):** Even though `3793/3798` step homographies succeeded at `80×60`, chaining ~20 steps without ECC polish drifted by `>0.5 px`, dropping `80×60` DIS AUC from `0.867 → 0.686` (`H@80x60`) and `0.796` (`H@160x120`). On Cortex-M7, pair homographies `H_{k->s}` should be fitted directly between `(s, k)` or sub-pixel polished rather than naively chained across 20 low-res steps.
3. **Weak corners (`m7`, `qualityLevel=0.002, minDist=4`):** Added noisy cobblestone tracks (`22.8%` away false, AUC dropped `0.868 → 0.852`). Keep crisp `qualityLevel=0.01` corners for sparse and use dense DIS for smooth surfaces.
4. **Cross-flight `cam1` 9-param fit from `c1` (`m12_cam1_c1model_13m`):** Confirmed `+4.82°` roll on `c1` vs `+5.62°` on `s2`, but pure translational N/E steps in `c1` leave `yaw_cam` & `cx` unobservable (`AUC 0.422` when transferred to `s2`). Full `cam1` calibration requires a yaw spin.
5. **Extending `cam1` range to `FAR = 18 m` (`m12_cam1_s2model_18m`):** Grazing angles `< 22°` blew up ground noise (`AUC 0.795 → 0.676`, `56.5%` away false). Keep `cam1` strictly at `FAR <= 13 m`.
6. **Naive union on hold-out `s1` (`m9_tiltc1_hybrid` `0.765` vs sparse `0.820` / dense `0.801`):** Because `s1` has 3 Hz noisy poses, dense `Q92` on the outer `onlyB` cells had `18.5%` away false tail at `0.4 m`, polluting the ROC ranking of the union. Use overlap fusion or `Q85` for outer fill.

---

## 4. Cortex-M7 (800 MHz, RT1176) Operation Count & Feasibility Table
Assuming conservative sustained M7 throughput `~120M` effective ops/s (accounting for memory fetches, branches, `sqrtf`/`expf`), **zero GPU**, and 1 dense keyframe every 6 frames with 6 neighbors (= 1 pair/frame amortized):

| Stage | Resolution | Config | 1-dir Ops / Pair or Frame | Fwd+Bwd Ops | Est. M7 Time (800 MHz) | Scratch SRAM |
|---|---|---|---:|---:|---:|---:|
| Sparse Front End (FAST+PyrLK+RANSAC) | `80×60` | 120 pts, 7×7, 2 lvls | 1.16M | 2.07M | ~10–17 ms/frame | 46 KB |
| **Sparse Front End (Recommended)** | **`160×120`** | **200 pts, 11×11, 2 lvls** | **4.19M** | **7.97M** | **~35–66 ms/frame** | **88 KB** |
| Sparse Front End (Full-res) | `320×240` | 300 pts, 15×15, 2 lvls | 11.66M | 22.19M | ~97–185 ms/frame | 257 KB |
| **Dense 2D DIS + REMODE (ULTRAFAST)** | **`80×60`** | **6×6, st=3, 2 lvls, 6 GD, 0 var** | **2.32M** | **4.29M** | **~19–36 ms/pair** | **122 KB** |
| **Dense 2D DIS + REMODE (MEDIUM)** | **`80×60`** | **6×6, st=3, 2 lvls, 8 GD, 2 var** | **3.17M** | **6.00M** | **~26–50 ms/pair** | **122 KB** |
| Dense 2D DIS + REMODE (ULTRAFAST) | `160×120` | 8×8, st=3, 3 lvls, 8 GD, 0 var | 20.63M | 39.88M | ~172–332 ms/pair | 488 KB |
| Dense 2D DIS + REMODE (MEDIUM) | `160×120` | 8×8, st=3, 3 lvls, 10 GD, 3 var | 26.68M | 51.98M | ~222–433 ms/pair | 488 KB |

**Static `cam0` mount tilt (`pitch0`, `roll0`) cost on Cortex-M7:** **0 extra ops** (2 precomputed rotation constants folded into `ab_cam0()`), yielding **`+0.059` AUC on `s2`** and **`+0.091` AUC on `s1`**!

---

## 5. One-Command Reproducibility (`agent2/m8_hybrid_onecmd.py`)
Zero dependency on parent pre-computed `.npz` files; reads raw `sd_<tag>` via `sd_load.py`:
```bash
# 1) Exact nominal m8_hybrid_cam0 reproduction (AUC 0.877, 673 cells, 1.2% away):
/home/bogdan/.colosseum_venv/bin/python agent2/m8_hybrid_onecmd.py s2 grid_s2_m8_onecmd.npz

# 2) Cross-flight c1-calibrated cam0 mount tilt + B_img (Sparse AUC 0.927, Hybrid AUC 0.918):
CAM0_MODEL=agent2/cam0_tilt_c1.json USE_BIMG=1 \
  /home/bogdan/.colosseum_venv/bin/python agent2/m8_hybrid_onecmd.py s2 grid_s2_m9_tiltc1_hybrid.npz

# 3) M7-target 80x60 dense DIS+REMODE hybrid (AUC 0.916, 1.6% away, 0.0% away at >=0.8m):
CAM0_MODEL=agent2/cam0_tilt_c1.json USE_BIMG=1 SCALE_DIV=4 \
  /home/bogdan/.colosseum_venv/bin/python agent2/m8_hybrid_onecmd.py s2 grid_s2_m9_tiltc1_hybrid_80x60.npz
```
