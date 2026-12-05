# WBS — ObjectsPlan Work Breakdown Structure (PMP-style)

**Status**: canonical numbering scheme, frozen 2026-05-17. Operator-approved.

**Why**: prior to this doc the project mixed Stage 1-10, A1-A8, W1-W4,
L1-L7, Track A/B, §N.M, sNNN and ad-hoc letters (Stage 4.A, Stage 1.A/B/C)
across `objects_plan.md`, `next_steps_*.md`, memory files, and commit
messages.  No single hierarchy.  This doc replaces that with PMP-aligned
codes.

**Hard rule**: every plan artifact (doc edit, commit subject line,
experiment folder name, memory entry, task tracker entry) MUST reference
its canonical WBS code from this doc.  New planning items append the
next code; never reorder existing codes (they are stable identifiers
like ticket IDs).  Codes are append-only; renames break cross-references.

## 1. The five canonical axes

### 1.1 Primary axis — WBS (deliverable hierarchy)

| Code | Level | PMP equivalent | Granularity |
|---|---|---|---|
| `OP` | Project | Project | The whole thesis. There is one. |
| `OP-S{N}` | Stage | Phase | Deliverable-bounded chunk. 1-10 mapped to §3 roadmap. FROZEN — adding a new stage requires explicit operator approval. |
| `OP-S{N}-W{M}` | Work Package | Work Package | Deliverable-level unit *inside* a stage.  ~1 week of owner-hours. |
| `OP-S{N}-W{M}-T{K}` | Task | Activity | Atomic action ≤ 1 day owner-hours.  Trackable in TaskCreate. |
| `OP-M{N}` | Milestone | Milestone | Cross-stage gate (e.g., "thesis defense ready"). |

Examples:
- `OP-S6-W1` — Stage 6 (loop-closure + calib), Work Package 1 (`sentai.calib` MP binding).
- `OP-S6-W1-T4` — Task: ship `EXP-s157` smoke (perturb ±5°, recover < 0.5°).
- `OP-M3` — Indoor demo L7, 20-run validation campaign.

### 1.2 Orthogonal axes (not WBS — different dimensions)

| Code | Meaning | Frozen? |
|---|---|---|
| `ARCH-L{n}` | Architecture layer (code module hierarchy). L1 ego-motion → L7 demo. | Yes — 7 layers fixed. |
| `EXP-s{NNN}` | Experiment / validation run. Sequential, append-only.  Latest at time of writing: s156. | Append-only; never renumber. |
| `FW-{NN}` | FutureWork item (deferred from ObjectsPlan).  Already in use as FW1..FW17 in `FutureWork.md`. | Append-only. |
| `RISK-{NN}` | Risk register entry (was §4 in objects_plan.md). | Append-only. |
| `F-AC-{NN}` | Feature/Anti-Cheat audit ID (already in use). | Append-only. |
| `§{N.M}` | objects_plan.md doc-section reference.  Stable markdown anchor across the split into chapter files. | Stable globally even after chapter split. |

### 1.3 Time axis (separate from WBS — scheduling layer)

- `W{N}` for calendar weeks in short-term plans is OK to keep — but **only as a scheduling tag, not a deliverable code**.  A "W1" cell in a Gantt-style table must always be paired with one or more WBS codes.

## 2. Canonical WBS for ObjectsPlan (2026-05-17 baseline)

The 10-stage roadmap from `objects_plan.md` §3 is the primary axis.
Sub-Work-Packages are listed where currently planned.

```
OP — ObjectsPlan thesis
│   Goal: Autonomous Object-Driven Drone Navigation on RT1176
│
├── OP-S1 — Data layer (sentai.objects.*)                       ✅ SHIPPED
│
├── OP-S2 — TPU model task-specific (DNN red_cube)              ⏸ DEFERRED to §24 chapter
│
├── OP-S3 — Mission FSM (sentai.explore / sentai.mission)       ✅ SHIPPED
│   └── L6 skeleton + EXP-s133..s138 SIM PASS
│
├── OP-S4 — Action layer (sentai.servo.*)                       ✅ SHIPPED
│   └── Stage 4.A backend dispatch (CF2 + PX4) shipped 2026-05-17
│
├── OP-S4.5 — Multi-marker constellation localization           ✅ SHIPPED
│   └── EXP-s130 image-only nav PASS
│
├── OP-S5 — Object lifter (inverse-depth EKF)                   ✅ SHIPPED
│   └── EXP-s131 math + EXP-s132 Gazebo PASS
│
├── OP-S6 — Loop closure + camera-mount calibration             🟡 IN PROGRESS
│   ├── OP-S6-W1 — sentai.calib MP binding                        🟡 active (this week)
│   │   ├── T1 — Port Kabsch from _shared/camera_calibration.py → C++ (sentai_calib.{cc,h})
│   │   ├── T2 — bindings/modsentai_calib.c (run_takeoff_pad, get_R_cam_to_body, is_calibrated)
│   │   ├── T3 — Persist via FxUser to /system/cam_calib.json
│   │   ├── T4 — EXP-s157 smoke (perturb ±5°, recover < 0.5°)
│   │   ├── T5 — EXP-s158 mission_s153 integration
│   │   └── T6 — ARM build + size delta < 8 KB
│   └── OP-S6-W2 — Multi-object Yaw-Wahba (§12.3)                  ⏸ deferred (FW candidate)
│
├── OP-S7 — Full SM3 (COAST/ALIGN track health)                 ⏸ DEFERRED → FW-12
│
├── OP-S8 — End-to-end SITL integration (cf2 + PX4)             🟡 partial
│   ├── cf2 SITL working (EXP-s153..s156)
│   ├── PX4 SITL pending OP-S9 ARM bring-up
│   │
│   └── OP-S8-W1 — cf2 SITL anti-cheat + honest vision-anchored validation
│       │   🚨 CRISIS-OPENED 2026-05-17.  Discovery: every cf2-side drift
│       │   number ever published in this project (s127 FlowBaseline 7.4 cm,
│       │   s130 1.2 cm, s142 1.8 cm closure, s147+ closures, etc.) was
│       │   masked by the `gz-sim-odometry-publisher-system` Gazebo plugin
│       │   injecting GT pose directly into cf2 EKF as `CrtpExtPose`.  With
│       │   the plugin disabled, cf2 has NO honest absolute reference until
│       │   we wire ArUco PnP → cf2 via VPE (`cf.extpos.send_extpos`).  See
│       │   [[cf2-sitl-cheat-odom-gt]] + [[op-s8-w1-cf2-sim-honest]] for
│       │   the full forensic log.
│       │
│       │   Until this WP is GREEN, NO new cf2-side flight test produces a
│       │   trustworthy drift number.  Hard freeze on quoting cf2 drift in
│       │   thesis text until OP-S8-W1 closes.
│       │
│       ├── T1 — Disable `gz-sim-odometry-publisher-system` in
│       │       `model.sdf.jinja`                                  ✅ SHIPPED 2026-05-17
│       ├── T2 — Update `aruco_detector.py` KNOWN_POSITIONS_M +
│       │       MARKER_SIZE_M to match current world SDF            ✅ SHIPPED 2026-05-17
│       ├── T3 — Add VPE forwarder in `aruco_hover.py`
│       │       (`cf.extpos.send_extpos` from PnP, gated)           ✅ SHIPPED 2026-05-17
│       ├── T4 — Switch FlowBaseline hover from velocity setpoint
│       │       to POSITION setpoint @ origin                       ✅ SHIPPED 2026-05-17
│       ├── T5 — Retune cf2 position-PID (Kp 3→1, VelMax 2.5→0.5)
│       │       + VPE rate 20→5 Hz to stop noise-chasing            ✅ SHIPPED 2026-05-17
│       ├── T6 — Enforce reproducible cf2 spawn at origin BEFORE every
│       │       trial (rule [[experiments-start-from-origin]] —
│       │       current run.sh respawn is racy)                     ⬜ TODO (tomorrow)
│       ├── T7 — Add GT recorder + verdict gate ON cf2-side
│       │       FlowBaseline (current verdict trusts EKF belief
│       │       which lies without anchor)                          ⬜ TODO (tomorrow)
│       ├── T8 — Run new FlowBaseline canonical (3 trials, σ),
│       │       publish as `[[flowbaseline-canonical-2-no-cheat]]`  ⬜ TODO (tomorrow)
│       ├── T9 — Document discovery in Sim.md + agent.md +
│       │       objects_plan.md risk register update                ⬜ TODO (tomorrow)
│       ├── T10 — Audit ALL prior cf2 drift claims; re-run any
│       │       experiment whose conclusions depended on a drift
│       │       number (s127, s130, s142, s147..s150)                ⬜ TODO (later)
│       └── T11 — Revisit OP-S10-W11-T5.A (1m square) with the new
│                 honest baseline — open question whether to keep
│                 EXP-s164 as a documented invalid trial or rerun    ⬜ TODO (later)
│
├── OP-S9 — ARM bring-up + DWT timing budget                    ⬜ TODO
│   ├── OP-S9-W1 — Generic LOG-channel RX FIFO in sentai_crazy.cc
│   ├── OP-S9-W2 — Radio bridge LOG forwarding verify
│   ├── OP-S9-W3 — ARM flash + radio smoke
│   ├── OP-S9-W4 — DWT cycle counter instrumentation per pipeline stage
│   └── OP-S9-W5 — 60s pipeline capture for thesis eval chapter
│
├── OP-S10 — Hardening / docs / paper-grade evidence            ⬜ TODO
│   (was: track A places + L1 tracker per next_steps.md A3+A2;
│    folded into Stage 10 since these are deliverables shipping
│    before paper writeup)
│   ├── OP-S10-W1 — PHOG descriptor                              ✅ SHIPPED (EXP-s139)
│   ├── OP-S10-W2 — GIST-lite descriptor                         ✅ SHIPPED (EXP-s140)
│   ├── OP-S10-W3 — DescriptorBaseline anti-regression           ✅ SHIPPED (EXP-s141)
│   ├── OP-S10-W4 — HSV descriptor                               ✅ SHIPPED (EXP-s161, 2026-05-17)
│   ├── OP-S10-W5 — FFT-mag log-polar descriptor                 ⬜ TODO (calendar W3)
│   ├── OP-S10-W6 — Opposite-direction recall ≥ 80% (§14)        ⬜ TODO (calendar W3)
│   ├── OP-S10-W7 — L1 tracker minimal w/ ArUco shim             ⬜ TODO (calendar W4)
│   ├── OP-S10-W8 — L7 indoor integrated demo (§23.1 north star) ⬜ TODO
│   ├── OP-S10-W9 — Outdoor PX4 experiments (2-3 runs)           ⬜ TODO
│   ├── OP-S10-W10 — Evaluation chapter writeup                  ⬜ TODO
│   │   ├── OP-S10-W10-T1 — Positioning vs ROS2                  ⬜ TODO (defense narrative, 2026-05-21)
│   │   │   Frame the thesis engineering against ROS2 (rclcpp / DDS /
│   │   │   nav2 / message_filters / TF2 / launch).  Defense committee
│   │   │   will ask "why not just ROS2?" — we must answer crisply.
│   │   │   Angles:
│   │   │     (a) MCU-class target (RT1176, 800 MHz, 32 MB SDRAM, no
│   │   │         MMU, no Linux) — ROS2 client libs need a POSIX OS
│   │   │         with shared memory + DDS discovery; closest fit is
│   │   │         micro-ROS, which still pulls in 200 KB+ rmw / XRCE-
│   │   │         DDS and gives no compute primitives (PXP, CMSIS-DSP,
│   │   │         CSI ISR routing, etc).  We're an order of magnitude
│   │   │         below micro-ROS's bring-up footprint.
│   │   │     (b) Air-gap discipline ([[sentai-sim-air-gapped-from-truth]])
│   │   │         — ROS2 conflates "topic" + "service" + "GT replay"
│   │   │         on the same bus; our SIM and ARM share zero IPC, so
│   │   │         GT poisoning is structurally impossible.  Defensible
│   │   │         claim against a ROS-trained committee.
│   │   │     (c) Hot-path discipline (.ramfunc + ITCM placement, SIMD
│   │   │         inner loops, cycle-counted SLOT pipeline) — ROS2's
│   │   │         executor / callback queue / DDS heap allocation
│   │   │         pattern is incompatible with hard-real-time CSI ISR
│   │   │         hooks.  Numbers: flow SAD 1 ms M7 SIMD vs ROS2 pub-
│   │   │         sub round-trip 100 µs+ on Linux x86.
│   │   │     (d) Where we DID adopt ROS conventions: REP-103 frame
│   │   │         IDs (body / camera_link / world), Rodrigues / quat
│   │   │         conventions, sentai.markers tvec_body semantics.
│   │   │         Defensive — committee can map our work onto their
│   │   │         mental model without translation tax.
│   │   │   Output: 1-2 page subsection in evaluation chapter +
│   │   │   single-slide table for defense.  Cite micro-ROS papers (Belsare
│   │   │   et al. 2023, Casini et al. 2022 executor analysis).
│   │   │   Drives discussion of FW item "ROS2 bridge over CRTP" if any.
│   ├── OP-S10-W11 — sentai_prep frame slot pipeline              🟡 IN PROGRESS (2026-05-17)
│   │                Spec: ideas/objects_plan/OP-S10-W11_sentai_prep.md
│   │                (cadence, refcount, ARM/SIM differences, design
│   │                invariants, full task contract).
│   │   │   Cross-cutting frame producer (PrepTask fan-out) + SlamTask
│   │   │   InferTask-style consumer.  Foundation for places.compute_*
│   │   │   _from_camera variants per [[no-heavy-data-through-mp]].
│   │   ├── OP-S10-W11-T1 — sentai_prep.{h,cc} foundation        ✅ SHIPPED (commit b104d77e — retroactively-labeled "Phase 1a")
│   │   ├── OP-S10-W11-T2 — PrepTask SLOT_GRAY_NATIVE + grab_gray refactor  ✅ SHIPPED (commit 90b0523b — retroactively-labeled "Phase 1b")
│   │   ├── OP-S10-W11-T3 — slam_task.cc (perception loop)        ⬜ TODO (Phase 1c)
│   │   ├── OP-S10-W11-T4 — SIM mirror in camera_bridge_recv.c    ⬜ TODO (Phase 1d)
│   │   │                   Design decision 2026-05-19 (operator-
│   │   │                   approved): SLOT_GRAY_64 is DERIVED from
│   │   │                   SLOT_RGB_64 via RGB→Y luma cast (~7 µs
│   │   │                   NEON on 4096 px), NOT produced by a
│   │   │                   second independent PXP pass.  Rationale:
│   │   │                     (a) pixel-perfect consistency — both
│   │   │                         64×64 slots refer to the SAME
│   │   │                         source frame (no PXP race window);
│   │   │                     (b) one PXP setup per frame instead of
│   │   │                         two — saves SEMC bandwidth;
│   │   │                     (c) simpler producer code on both ARM
│   │   │                         (PrepTask) and SIM (camera_bridge_
│   │   │                         recv).
│   │   │                   Implementation note: when consumer enables
│   │   │                   SLOT_GRAY_64, producer first writes
│   │   │                   SLOT_RGB_64 (PXP HW), then luma-casts
│   │   │                   into SLOT_GRAY_64 (scalar / NEON), then
│   │   │                   commits both.  Document the invariant in
│   │   │                   sentai_prep.h header: "GRAY_64 corresponds
│   │   │                   to the same source frame as RGB_64 (luma
│   │   │                   downcast, not an independent capture)".
│   │   │                   Re-evaluate IF a future consumer needs
│   │   │                   gray-only AND wants to skip the RGB pass
│   │   │                   entirely — then a separate slot is the
│   │   │                   right answer.  Not the case for the
│   │   │                   thesis-MVP consumer set (HSV on RGB_64 +
│   │   │                   FFT-log-polar on GRAY_64 via W5).
│   │   └── OP-S10-W11-T5 — EXP-s162 live scene-discrimination    ⬜ TODO (Phase 1e)
│   │
│   ├── OP-S10-W12 — sentai.safety (firmware-side mission safety) 🟡 IN PROGRESS (opened 2026-05-18)
│   │   │   Continuous in-firmware mission-safety monitor per CLAUDE.md
│   │   │   compute-in-C principle + [[no-safety-logic-in-explore]].
│   │   │   Mission MP arms checks (ArUco first) and polls `aborted()`;
│   │   │   SafetyTask worker drives detection at camera FPS using the
│   │   │   EXISTING sentai.aruco + sentai.camera (no pipeline duplication).
│   │   │   Replaces interim host-side SafetyMonitor from s167.  See
│   │   │   Safety.md for full architecture.
│   │   ├── OP-S10-W12-T1 — sentai_safety.h API contract           ✅ SHIPPED
│   │   ├── OP-S10-W12-T2 — sentai_safety.cc state machine        ✅ SHIPPED
│   │   ├── OP-S10-W12-T3 — sentai_safety_task.cc worker          ✅ SHIPPED
│   │   ├── OP-S10-W12-T4 — bindings/modsentai_safety.c MP API    ✅ SHIPPED (minimal: 8 fns, no dicts)
│   │   ├── OP-S10-W12-T5 — SIM CMake + dispatch + QSTR regen     ✅ SHIPPED
│   │   ├── OP-S10-W12-T6 — EXP-s170 SecurityArucoBaseline smoke  🟡 IN PROGRESS (operator-named)
│   │   ├── OP-S10-W12-T7 — Migrate FlowBaseline2 mission to MP   ⬜ TODO (depends on FlightRecorder)
│   │   ├── OP-S10-W12-T8 — agent.md + Safety.md complete         ⬜ TODO
│   │   ├── OP-S10-W12-T9 — ARM build + ITCM budget + s127 gate   ⬜ TODO
│   │   ├── OP-S10-W12-T10 — Migrate in-place PGM journal from
│   │   │                     SafetyTask to sentai.fr (depends W13)  ⬜ TODO
│   │   └── OP-S10-W12-T11 — sentai_aruco frame_seq memoisation   ⬜ TODO (T-future)
│   │
│   └── OP-S10-W13 — sentai.fr (Flight Recorder subsystem)        🟡 IN PROGRESS (opened 2026-05-18)
│       │   Independent NASA/JPL-style flight data recorder per
│       │   embeded.md §3.1 (strict layer separation) + §7.2
│       │   (structured event log).  Multi-channel (frames / events /
│       │   scalars / kernel), bounded-queue producers, single drain
│       │   task → disk.  Producers (SafetyTask, mission, flow_task,
│       │   future health) push items O(1) non-blocking; recorder
│       │   thread does the I/O.  SIM-only initially; ARM port (FxUser
│       │   sinks) deferred.  Operator analogy: avionics FDR/CVR.
│       │   Format minimal per operator 2026-05-18 ("nu vreau mai
│       │   complicat de atat, vezi cum face PX4"): per-channel CSV
│       │   text, no JSON in MP path.
│       ├── OP-S10-W13-T1 — sentai_fr.h API contract              ✅ SHIPPED
│       ├── OP-S10-W13-T2 — sentai_fr.cc state + recorder task    ✅ SHIPPED
│       ├── OP-S10-W13-T3 — bindings/modsentai_fr.c MP API +
│       │                    `sentai.fs.record_image(source)` helper
│       │                    (caller picks rgb/gray/resized)         ⬜ TODO
│       ├── OP-S10-W13-T4 — SIM CMake + dispatch + QSTR regen      ⬜ TODO
│       ├── OP-S10-W13-T5 — Migrate sentai_safety_task PGM dump
│       │                    to sentai_fr_push_frame                ⬜ TODO
│       ├── OP-S10-W13-T6 — Migrate sentai_dmesg → fr "kernel" ch  ⬜ TODO (T-future)
│       ├── OP-S10-W13-T7 — EXP-s171 FlightRecorder smoke
│       │                    (writes + drops + queue depths)        ⬜ TODO
│       ├── OP-S10-W13-T8 — ARM port (FxUser sinks)                 ⬜ TODO (T-future)
│       └── OP-S10-W13-T9 — Migrate sim/modsentai_sim_journal.c
│                            (sentai.sim.journal_*) → sentai.fr
│                            events channel                          ⬜ TODO (T-future)
│
│   └── OP-S10-W14 — sentai.calib autotune (Flow loop Kp via relay) 🟢 ALGORITHM DEMONSTRATED (opened + algo proven 2026-05-18)
│       │   IDENTIFICATION RESULT: Kp_flow_x = 0.39 ± 0.04 (4 trials,
│       │   σ=0.043, 100% convergence success rate).  T_u ~9.5 s,
│       │   a_y ~100 mm.  Method: Åström-Hägglund relay + Ziegler-
│       │   Nichols P-only + 20 mm hysteresis + VPE forwarder
│       │   (PnP→cf2 ExtPos @ 30 Hz).  ~30 s flight per trial.
│       │   In-flight auto-calibration of the perception → control
│       │   loop, NOT drone-physics sysID.  Operator-narrowed
│       │   2026-05-18: cf2's inner attitude PID is fine; what we need
│       │   is the gain that converts drift (PnP) → velocity setpoint
│       │   smoothly (no oscillation, no lag) post-cheat removal.
│       │   Algorithm: Åström-Hägglund relay + Ziegler-Nichols.
│       │   Velocity-only excitation via sentai_crazy_hover (no
│       │   world-frame go_to — operator: "nu avem inca un sistem
│       │   reliable de coordonate").  sentai.calib promoted from
│       │   one-shot library to long-running C++ task (mirrors
│       │   sentai.safety + sentai_safety_task split).
│       ├── OP-S10-W14-T1 — Design doc + math + API
│       │                    (ideas/objects_plan/16_*.md)             ✅ SHIPPED
│       ├── OP-S10-W14-T2 — wbs.md OP-S10-W14 row (this section)      ✅ SHIPPED
│       ├── OP-S10-W14-T3 — sentai_calib_autotune.{h,cc} + task
│       │                    split (sentai_calib_task.{h,cc})         ✅ SHIPPED
│       ├── OP-S10-W14-T4 — bindings/modsentai_calib.c extension
│       │                    (set_context + task_start/stop + is_done
│       │                    + get_kp + get_td_ms; minimal MP)         ✅ SHIPPED
│       ├── OP-S10-W14-T5 — SIM CMake wiring + QSTR regen             ✅ SHIPPED
│       ├── OP-S10-W14-T6 — EXP-s172 FlowAutotuneBaseline smoke      ✅ SHIPPED
│       │                    4-trial X-axis: Kp_x=0.39 ± 0.04 (σ=0.043,
│       │                    100% convergence).  Lateral drift at land
│       │                    17-27 cm — incompatible with [[sim-test-
│       │                    must-return-home]] ≤10 cm rule at current
│       │                    parameters; algorithm itself succeeded.
│       ├── OP-S10-W14-T7 — flow_gains.txt (key=value) persist via   ⬜ TODO
│       │                    FxUser.  Operator-mandated 2026-05-18:
│       │                    "nu prea vreau sa tinem configurari in
│       │                    json, un format mai simplu cheie-valoare
│       │                    e mai potrivit pentru MCU".  One line
│       │                    per setting, ~20-line parser, no JSON
│       │                    library on ARM.
│       ├── OP-S10-W14-T8 — Y-axis autotune (mirror X)                ✅ SHIPPED
│       │                    3 trials Kp_y=0.39 ± 0.10 (median 0.336,
│       │                    σ=0.10).  Confirms cf2 X/Y symmetry.
│       │                    Higher variance than X (one outlier
│       │                    0.509 trial); 6 trials total would tighten
│       │                    the band but not change the answer.
│       ├── OP-S10-W14-T9 — Online td estimation via gyro × PnP
│       │                    cross-correlation (CMSIS-DSP)              ⬜ TODO (phase 2)
│       ├── OP-S10-W14-T10 — Active PnP-based altitude hold during
│       │                    autotune.  VPE forwarder (iter #13-15)
│       │                    achieves passive altitude stabilization
│       │                    via cf2 EKF (z stable ±5 cm).  Active
│       │                    PID closing on z_pnp deferred — only
│       │                    needed if baro drift exceeds VPE
│       │                    correction.                                ⬜ TODO (phase 2)
│       ├── OP-S10-W14-T17 — Abstract hover() / yaw_rate through      ⬜ TODO (FW)
│       │   `sentai.servo` instead of `sentai.crazy` directly.
│       │   Operator-noted 2026-05-18 ("daca are si PX4 le bagam in
│       │   sentai.servo... si folosim de acolo").  cf2 has hover.
│       │   yaw_rate via Generic Setpoint type 5; PX4 has it via
│       │   MAVLink SET_POSITION_TARGET_LOCAL_NED (type_mask) or
│       │   ATTITUDE_TARGET.body_yaw_rate.  Sentai.servo.hover(vx,
│       │   vy, yaw_rate, z) should dispatch to either backend.
│       │   Refactor target: sentai_calib_task.cc + any other caller.
│       │   Effort: ~1 h after sentai.servo has PX4 backend mapped.
│       ├── OP-S10-W14-T16 — YawArucoBaseline experiment.            ⬜ TODO (phase 2)
│       │   Operator-proposed 2026-05-18.  Drone hovers at z_hold,
│       │   rotates 360° at ~30°/s while holding (x,y), markers stay
│       │   in FOV throughout.  Profile: pre-hold 3 s → rotation
│       │   12 s → post-hold 3 s → land.
│       │
│       │   Validates 5 independent claims:
│       │     1. Yaw control: hover.yaw_rate actually rotates cf2
│       │     2. Position hold under rotation: x,y drift < 5 cm
│       │        even as body axes rotate beneath the relay
│       │     3. PnP rotation invariance: n_dets ≥ 4 for ≥ 95 % of
│       │        rotation window (markers move in image, still detect)
│       │     4. VPE quaternion correctness: cf2 yaw (via CRTP LOG)
│       │        matches GT yaw within 10°
│       │     5. Smooth motion: measured yaw_rate = ~30°/s ±5°/s
│       │
│       │   Prereq: replace T13's identity quaternion with PnP-derived
│       │   quaternion (rvec_cam aggregate → R_drone_world → yaw → qz,qw).
│       │   ~50 LoC extension to sentai_calib_task VPE forwarder.
│       │
│       │   Effort: ~3 h (PnP-quat ~1 h, HOLD yaw_rate arg ~0.5 h,
│       │   s174 experiment ~0.5 h, trials + analysis ~1 h).
│       ├── OP-S10-W14-T19 — VPE positive-feedback investigation    ✅ SHIPPED option A (2026-05-18)
│       │   After T18 detection jumped to 90 %, s174 yaw mission
│       │   showed positive-feedback loop between ExtPose quaternion
│       │   (open-loop integrated commanded yaw rate) and cf2's
│       │   yaw setpoint controller.  Commanded −3°/s → drone rotated
│       │   559° in 14 s (peak 103°/s).  Tested 3 options:
│       │     A. VPE position-only (ExtPos canal 0)  → STABLE,
│       │        14° rotation, 7 cm land drift, no abort.
│       │     B. PnP-derived REAL yaw quaternion     → CRASH
│       │        (resonance, 91 cm drift, abort + visual crash).
│       │     C. Identity quat always                 → similar to B.
│       │   Shipped option A.  Commit c226571d.
│       │
│       ├── OP-S10-W14-T20 — yaw rate authority + 360° rotation     ⬜ DEFERRED (research done, T21 is path)
│       │
│       │   Problem: with T19 option A, cf2 SITL only tracks ~17 %
│       │   of commanded yaw_rate (−3 cmd → 0.5°/s actual; −90 cmd →
│       │   18.5°/s actual but mission aborts via position drift).
│       │   No setting of cmd magnitude alone gives a clean 360° in
│       │   the 24 s mission window.
│       │
│       │   Trials run (all FAIL):
│       │     YAW_RATE | rotation | land drift | safety abort
│       │       −3°/s  |   14°    |    7 cm    | none ✓
│       │       −45°/s |   88°    |   173 cm   | yes
│       │       −90°/s |  432°    |   153 cm   | yes
│       │       −3 + auto-stop@360 (re-enable quat): 61°, 51 cm drift, abort
│       │
│       │   Research summary (cf2 firmware + literature):
│       │     • cf2 cascade: yaw POSITION PID → yaw RATE PID → motor diff
│       │     • Hover packet (Generic Setpoint type 5) sets
│       │       attitudeRate.yaw = -arg (cf2 negates).  modeVelocity
│       │       internally integrates this to maintain a yaw POSITION
│       │       setpoint.  Stop = send yaw_rate=0 → cf2 decelerates.
│       │     • ExtPose quat fused into EKF as a yaw MEASUREMENT.
│       │       If measurement disagrees with internal setpoint, the
│       │       yaw POSITION controller fights → motor output spikes.
│       │     • Our open-loop integrated quat lies behind the real
│       │       drone yaw (model = cmd × t, reality = cmd × t × 7.8
│       │       for our SIM).  Controller sees ESTIMATE < SETPOINT,
│       │       drives motors harder → drone over-rotates.
│       │     • Mocap-grade vision (200 Hz, <1° error) doesn't show
│       │       this — our 30 Hz PnP with 1-2° noise resonates.
│       │
│       │   SOTA approaches for vision-guided yaw rotation:
│       │     1. cf2 HL go_to(yaw=target) — minimum-jerk trajectory
│       │        between current and target yaw.  Smooth, stops
│       │        automatically.  But HL mode locks out hover() so
│       │        we'd need to combine position-hold into the go_to
│       │        call (x=0, y=0, z=z_hold, yaw=target).
│       │     2. Trapezoidal velocity profile generator (extern) —
│       │        ramp up rate, plateau, ramp down to reach target.
│       │     3. Step-wise (operator-proposed 2026-05-18) — small
│       │        target increments (22.5° × 16 steps = 360°) with
│       │        dwell between.  Robust, slow.  See T21.
│       │     4. PID on yaw ERROR with low-pass-filtered PnP yaw —
│       │        target yaw_rate = Kp × (target_yaw − measured_yaw).
│       │        Filter cuts the resonance frequency.
│       │
│       │   T20 conclusion: yaw rate tracking via hover() + ExtPose
│       │   is fundamentally NOT robust in our setup.  Time-tuning
│       │   the cmd magnitude doesn't converge to a clean 360 + safe
│       │   position hold.  Path forward = T21 step-wise.
│       │
│       ├── OP-S10-W14-T21 — step-wise yaw rotation (the path)      ⬜ TODO (next session priority)
│       │
│       │   Operator-proposed 2026-05-18: rotate in N steps of
│       │   360°/N (e.g., 22.5° × 16 = 360°).  Each step: command
│       │   target → wait for cf2 to settle (within ε of target) →
│       │   check markers in FOV → next step.  Total time ~30-60 s.
│       │
│       │   Two implementation paths:
│       │     (a) cf2 HL go_to(x=0, y=0, z=z_hold, yaw=cur+22.5°)
│       │         — uses cf2's trajectory generator.  Smooth motion,
│       │         stops automatically.  Requires exiting our
│       │         hover()-based HOLD mode for the rotation.
│       │     (b) hover(yaw_rate=±k) for short burst then yaw_rate=0
│       │         + 1 s settle, repeat.  Stays in HOLD mode but is
│       │         essentially open-loop bang-bang.
│       │
│       │   Recommendation: try (a) first.  cf2 HL handles position
│       │   hold + yaw target simultaneously; minimum-jerk profile
│       │   is the SOTA standard.  Effort ~3-4 h.
│       │
│       ├── OP-S10-W14-T18 — ArUco detector cv2 1:1 port           🟢 ALGORITHM PORTED (2026-05-18)
│       │
│       │   Operator-driven 2026-05-18: align sentai_aruco with
│       │   cv2.aruco at every pipeline stage, byte-for-byte where
│       │   feasible.  Starting state: 0-40 % 4/4 detection rate on
│       │   real s174 yaw-mission frame set (cv2: 92 %).  After T18:
│       │   90 % 4/4 — effective cv2 parity within 2 pp.
│       │
│       │   ├── T18-A — IPPE 2-solution disambiguation              ❌ REVERTED (no-op in our scene)
│       │   ├── T18-B — VPE median+outlier reject                   ⬜ ARM-build-blocked
│       │   ├── T18-C — Förstner subpix refinement                  ❌ DROPPED at ablation
│       │   │   (validated 0.0000 px vs cv2.cornerSubPix but
│       │   │   regressed real-flight detection by 1 pp; code
│       │   │   retained as static function for future use with
│       │   │   findContours port)
│       │   ├── T18-D/E — Moore-Neighbor + Douglas-Peucker          ✅ KEPT (essential)
│       │   ├── T18-F — Perspective warp + Otsu + cell decode       ✅ KEPT (essential)
│       │   ├── T18-G — Multi-scale threshold loop                   ❌ DROPPED at ablation
│       │   │   (6× scales [3,13,23,51,101,201]: only 1 pp gain vs
│       │   │   single block=201; massive CPU cost not worth it)
│       │   ├── T18-H — 8-connectivity flood fill                    ✅ KEPT (critical: fixed rot45 0→3 of 4)
│       │   ├── T18-I/J — Investigation + side-by-side diff           ✅ Done
│       │   ├── T18-K — Explicit CW corner winding                    ✅ KEPT (defensive)
│       │   ├── T18-M — IPPE_SQUARE PnP (~250 LoC port from cv2)     ✅ KEPT (essential, +10 pp on its own)
│       │   ├── T18-O — cv2 filter pipeline (borderErrors, convex,
│       │   │   minCornerDist, minDistToBorder, perim gates,
│       │   │   DP init_iters=3)                                    ✅ KEPT (init_iters=3 was worth +18 pp)
│       │   ├── T18-Q — Ablation + early-exit on n_ids==4            ✅ DONE (~25 % wall-time saved)
│       │   └── T18-P — findContours Suzuki-Abe port                 ⬜ TODO (final 2 pp gap)
│       │
│       │   Ablation results (s174 frame set, 356 frames):
│       │     Full T18 stack                                    90 % 4/4
│       │     − multi-scale (single block=201)                  89 %  (−1 pp)
│       │     − subpix (T18-C)                                  90 %  (+0 pp, +1 frame)
│       │     − IPPE_SQUARE (revert to DLT)                     80 %  (−10 pp)
│       │     + early-exit on all 4 ids found                   90 %  (+0 pp)
│       │   cv2.aruco oracle baseline                           92 % 4/4
│       │
│       │   Cumulative gains by component:
│       │     init_iters=3 (cv2 DP seed)             +18 pp  (5 lines of code)
│       │     IPPE_SQUARE PnP                        +10 pp
│       │     8-conn flood fill                       +3 pp  (critical for rot45)
│       │     cv2 multi-scale (now dropped)           +1 pp
│       │     border/convex/dist/perim gates          +0-2 pp combined
│       │     Förstner subpix (now dropped)           -1 pp  (regression!)
│       │
│       │   Compute saved by dropping unhelpful components:
│       │     − multi-scale → −83 % threshold + flood-fill work
│       │     − subpix       → −110 µs/frame (Förstner saddle, 30 iter)
│       │     + early-exit   → −25 % wall-time when 4 markers found early
│       │
│       │   Final ARM-side footprint (cf [[arm-hw-primitives-first]]):
│       │     - 8-conn flood fill (4-conn was the rot45 bug)
│       │     - Moore-Neighbor + DP with cv2 init_iters=3 seed selection
│       │     - Perspective warp + Otsu + cell-majority bit decoder
│       │     - _getBorderErrors + isContourConvex + perim gates
│       │     - IPPE_SQUARE PnP (~250 LoC math, ~50 µs/marker)
│       │     - Early-exit short-circuit on n_known_ids == 4
│       │
│       │   Commits: 6d22b295 (T18-C/D/E/F/G/H), ed4ff640 (T18-M),
│       │   0fb5bcb7 (T18-O steps 1-6), a89245c1 (T18-O step 7
│       │   init_iters=3), 5abe1df5 (T18-Q ablation).
│       │
│       │   Lesson learned: empirical ablation > intuition.  Most
│       │   compute-heavy "obvious wins" (multi-scale, subpix)
│       │   actually regressed or made no difference on real frames.
│       │   The 5-line DP seed loop fix delivered the biggest single
│       │   gain (+18 pp).  Always measure before keeping complexity.
│       │
│       │   Reference marker frames (raw PGM from real flight):
│       │     - examples/sentai_runtime/experiments/s175_pnp_planar_ambiguity/
│       │         frame_original.pgm     — axis-aligned 4 markers
│       │         frame_rot35.pgm        — same scene bilinear-rotated
│       │                                  35° (synthetic artefact;
│       │                                  not used for real measure)
│       │     - examples/sentai_runtime/experiments/s177_corner_subpix_prototype/
│       │         frame_horiz_n4.pgm     — real capture, axis-aligned,
│       │                                  4 markers, easy case
│       │         frame_rot45_n1.pgm     — real capture, ~45° in-plane
│       │                                  rotation, the WORST case
│       │                                  (pre-T18: 0 of 4 detected;
│       │                                  post-T18: 4 of 4)
│       │     - examples/sentai_runtime/experiments/s178_cv2_vs_ours_dump/
│       │         frame_133.pgm          — the SMOKING GUN frame from
│       │                                  s174 yaw mission: cv2 sees
│       │                                  ids 0,1,2,3 at z≈1.10 m,
│       │                                  pre-T18-M our pipeline saw
│       │                                  only id=3.  Used to isolate
│       │                                  the DLT-PnP-instability bug
│       │                                  → IPPE_SQUARE port.
│       │
│       └── OP-S10-W14-T11 — STEP RESPONSE identification alternative
│                            to ZN-relay (operator-noted 2026-05-18:
│                            relay produces ±6-10 cm lateral oscillation
│                            inherently, plus trial-to-trial variance
│                            high — iter #15 converged Kp=1.58, iter
│                            #17 same params landed 36 cm out + safety
│                            abort).  Step response: ONE 5 cm position
│                            step + 5 s record + 1st-order fit
│                            y(t)=K·(1-e^(-t/τ)).  Single trial, no
│                            oscillation, deterministic.  Implement
│                            via sentai_crazy_go_to(rel=0) absolute
│                            position step using PnP anchor.            ⬜ TODO (phase 2)
│
├── OP-S10-W15 — ARM memory allocation + task-priority budget       🟢 SHIPPED core (2026-10-31, build 1688): agent/arm_memory_budget.md + scripts/mem_budget.py; ITCM 2 KB → 36 KB free, DTCM 0 → 34 KB, OCRAM 1.5 KB → 78 KB free (cold buffers → SDRAM, CMSIS-NN + newlib float → SDRAM); TPU/USB placements untouched; s249 15/15
│                operator-requested 2026-05-19, not scheduled yet)
│   │
│   │  Motivation:
│   │
│   │  The ARM build broke silently across W12+W13+W14 because every
│   │  new subsystem (sentai.safety, sentai.fr pools, calib autotune
│   │  task) added static buffers to the default DTCM .bss and new
│   │  cold-path code to ITCM, without any global view of what the
│   │  budget actually IS.  T22 (commit 3a89466f, 2026-05-18) restored
│   │  the build reactively: shrunk HEAP_SIZE 16→14 MB, routed new
│   │  pools to .sdram_bss, parked cold-path code in .sentai_slow.
│   │  That fix is one-shot — the next subsystem (S6-W2 / S6-W3 / W11
│   │  prep pipeline expansion / DNN if ever) WILL repeat the same
│   │  break unless the project owns a documented allocation policy.
│   │
│   │  Scope:
│   │
│   │  Produce a Memory Allocation + Task Priority design document
│   │  (paper/arm_memory_budget.md) that fixes, for the SentAI
│   │  firmware on RT1176-M7:
│   │
│   │    1. The MEMORY MAP intent: which static buffer / pool goes
│   │       into which region (ITCM .ramfunc / DTCM m_data / OCRAM
│   │       m_ocram / SDRAM m_sdram / m_ncamera / m_heap), with
│   │       explicit rationale per category (DMA reach, cache
│   │       coherence, latency budget, contention class).
│   │
│   │    2. The TASK PRIORITY table: every FreeRTOS task in the
│   │       firmware (CameraTask, ArucoDetectTask, FlowTask, FR drain,
│   │       SafetyTask, CalibTask, MicroPython REPL, HTTPServer, ...)
│   │       with its (priority, stack size, stack location, periodic
│   │       deadline, justification).
│   │
│   │    3. The "WHERE DOES THIS GO?" decision flowchart for new
│   │       subsystems — 5-step checklist (Is it ISR? Is it
│   │       DMA-touched? Is it >1 KB? Is it per-frame? etc.) that
│   │       resolves to a region + section attribute name + linker
│   │       snippet.
│   │
│   │    4. A budget table with current (post-T22) consumption per
│   │       region + remaining headroom + soft alarm thresholds (e.g.,
│   │       "m_data ≥ 80 % full → file a W-future for offload").
│   │
│   │    5. Rules of engagement: when a new feature is allowed to
│   │       expand the budget (and how) vs when it must reuse / shrink
│   │       existing allocation.
│   │    6. CACHE-LINE ALIGNMENT POLICY (operator-emphasised 2026-05-19):
│   │       hot / frequently-used buffers (camera ring, TPU staging,
│   │       SLOT_GRAY_NATIVE, SLOT_RGB_64, SLOT_GRAY_64, flow
│   │       phase-corr buffers, aruco preprocessing, FR pool slots)
│   │       MUST be aligned to 32 bytes on M7 (one D-cache line).
│   │       Standardise a SENTAI_HOT_BUF_ALIGN macro expanding to
│   │       __attribute__((aligned(32))) and apply to every new
│   │       hot-path static buffer; T5 retrofits the existing scattered
│   │       __attribute__((aligned(...))) uses.  Audit script flags any
│   │       .sdram_bss / .ocram / m_data buffer ≥ 256 B not on a 32 B
│   │       boundary.
│   │
│   │  Why "not scheduled yet":
│   │
│   │  T22 bought us margin (m_sdram has ~3 MB free, m_data ~30 KB
│   │  free, m_text ~7 KB free post-routing).  Not urgent before the
│   │  next big subsystem lands.  But CRITICAL before the thesis
│   │  defense — committee will ask "how does this scale on a real
│   │  embedded target?" and the right answer is a documented memory
│   │  + scheduling policy, not "we route things to .sentai_slow when
│   │  it breaks."
│   │
│   │  Trigger to promote to scheduled status:
│   │
│   │  Either (a) the next subsystem (any one of S6-W2, S10-W5-W7,
│   │  DNN-on-TPU revisit, ARM port of W12/W13/W14) breaks the build
│   │  again, OR (b) thesis writing reaches the embedded-engineering
│   │  chapter — whichever comes first.
│   │
│   │  Tentative task breakdown (when promoted):
│   │
│   │    ├── OP-S10-W15-T1 — Memory map audit script: parse the .map
│   │    │                   output + dump per-region top consumers,
│   │    │                   per-region utilisation, post-link
│   │    │                   summary.  Auto-run in CI for both ARM
│   │    │                   and SIM builds.
│   │    │
│   │    ├── OP-S10-W15-T2 — Task priority + stack audit script:
│   │    │                   parse xTaskCreate/xTaskCreateStatic call
│   │    │                   sites, emit a table; compare against
│   │    │                   FreeRTOSConfig priorities + reservation.
│   │    │
│   │    ├── OP-S10-W15-T3 — paper/arm_memory_budget.md design doc
│   │    │                   (the 5 scope items above).
│   │    │
│   │    ├── OP-S10-W15-T4 — Per-region "soft alarm" assertions in
│   │    │                   CMake post-build: warn at 80 % / 90 %,
│   │    │                   error at 95 % to fail fast in CI.
│   │    │
│   │    └── OP-S10-W15-T5 — Retrofit existing subsystems to declare
│   │                        their memory class in a single header
│   │                        (e.g., SENTAI_MEM_COLD_PATH macro that
│   │                        expands to the right section attribute).
│   │                        Removes copy-paste of the
│   │                        __attribute__((section(...))) idiom
│   │                        scattered across ~15 files today.
│   │
│   │  Anti-scope:  This is a DESIGN + AUDIT WP, not a refactor.  No
│   │  functional changes; if any allocation moves, document the
│   │  before/after.  Lifetime: 1-2 days when actually pulled in.
│   │
├── OP-S10-W16 — Multi-core architecture (M7 + M4) clarification + replay  ⬜ TODO
│   │
│   │  Why: RT1176 has Cortex-M7 (800 MHz) + Cortex-M4 (400 MHz, with
│   │  single-precision FPU per NXP datasheet).  Build #1130+ removed
│   │  the M4 build target because flow_task_m4 had "unreliable SysTick
│   │  + freeze under load" (CMakeLists comment, 2026-05-05).  That
│   │  investigation predated the J-Link / SWD debugger now wired to
│   │  the board, so root-cause was guess-driven.  With the debugger
│   │  attached we can finally answer:
│   │    - Is M4 SysTick genuinely buggy on RT1176, or was it a
│   │      configuration mistake (clock root, ISR priority, FreeRTOS
│   │      tick handler placement)?
│   │    - What's the actual freeze mode (deadlock on RPMSG, WDOG
│   │      reset, SEMC bus contention, cache coherency)?
│   │    - Can ArUco run on M4 cleanly if SysTick is fixed?  ArUco
│   │      uses FPU only inside the PnP path (small).
│   │    - Same question for any future heavy task (TPU pre-process,
│   │      flow phase-corr).
│   │
│   │  Today's effective allocation (per code review 2026-05-19):
│   │     M7: camera ISR, PrepTask (PXP DMA), InferTask (TPU
│   │          orchestration via USB), Flow SAD (flow_task.cc),
│   │          ArUco (sentai_aruco_detect via SafetyTask),
│   │          Safety state machine, FR drain (FxUser writes),
│   │          Crazy radio bridge (UART2), REPL + MicroPython,
│   │          USB CDC-ACM + CDC-NCM stack, lwIP HTTP,
│   │          health/dmesg/calib/places/servo helpers.
│   │     M4: idle — flow_task_m4.cc kept as historical reference,
│   │          NOT compiled.
│   │
│   │    ├── OP-S10-W16-T1 — Document current core allocation in
│   │    │                   paper/multi_core_arch.md: per-task
│   │    │                   placement, period, priority, stack size,
│   │    │                   memory class.  Source: code review +
│   │    │                   FreeRTOS task list dump from on-board
│   │    │                   diag (uxTaskGetSystemState).
│   │    │
│   │    ├── OP-S10-W16-T2 — Wire J-Link/SWD investigation harness:
│   │    │                   tiny M4 "hello world" with FreeRTOS
│   │    │                   scheduler, vTaskDelay(100), GPIO toggle.
│   │    │                   Trace via OpenOCD/PyOCD; identify whether
│   │    │                   SysTick fires reliably under no load,
│   │    │                   under M7-heavy load, under SEMC pressure.
│   │    │
│   │    ├── OP-S10-W16-T3 — Reproduce the build-#1130 freeze: revive
│   │    │                   flow_task_m4.cc (or simpler kernel),
│   │    │                   capture exactly the failure mode + JTAG
│   │    │                   memory dump at freeze.  Compare to
│   │    │                   FreeRTOS internal state (xTickCount,
│   │    │                   pxReadyTasksLists, current task TCB).
│   │    │
│   │    ├── OP-S10-W16-T4 — Decision matrix: with root-cause in hand,
│   │    │                   document which workloads CAN move to M4
│   │    │                   safely.  Candidates ranked by M7 budget
│   │    │                   pressure: ArUco detect (22 ms × 30 Hz =
│   │    │                   66% M7), TPU pre-process if grow, future
│   │    │                   descriptor compute.
│   │    │
│   │    └── OP-S10-W16-T5 — Architecture freeze: paper/multi_core_
│   │                        final.md with the validated split (or
│   │                        "M4 stays unused, here's why" if M4 root-
│   │                        cause is fundamental NXP silicon bug).
│   │                        Tasks > T5 (actual offload work, if
│   │                        chosen) get their own per-subsystem WPs.
│   │
│   │  Anti-scope: This is INVESTIGATE + DECIDE.  Actual code moves
│   │  (e.g., ArUco on M4) get their own WP based on T4's verdict.
│   │  Promotion trigger: M7 budget squeeze that the W15 audit or a
│   │  s179-style HW bench shows is real (current SafetyTask 30 Hz
│   │  load is the immediate motivator).  Lifetime: ~1 week
│   │  investigation + 1 week design doc when actually pulled in.
│   │
│   ├── OP-S10-W17 — WhyCon-lite circular-marker detection         ✅ SHIPPED
│   │    │ (2026-05-19/20) M7 6.00 ms / 4-marker frame, 5.3× faster
│   │    │ than ArUco.  Spec: ideas/objects_plan/OP-S10-W17_whycon.md
│   │    │
│   │    ├── OP-S10-W17-T1 — WhyCon-lite implementation + M7 bench  ✅ SHIPPED
│   │    ├── OP-S10-W17-T2 — OCRAM + SIMD + inline 2nd moments       ✅ SHIPPED
│   │    ├── OP-S10-W17-T2.1 — Per-stage timing breakdown             ✅ SHIPPED
│   │    ├── OP-S10-W17-T4 — Flow SAD M7 vs M4 ablation               ✅ SHIPPED
│   │    ├── OP-S10-W17-T5 — Phase W3 concentric inner-disc check    ✅ SHIPPED (2026-05-20)
│   │    │   Auto-enabled on `sentai.markers.init('whycon')`.  Was the
│   │    │   root cause of "9 detections / frame" instead of expected 6 —
│   │    │   without W3, the centre dark dot and the outer dark annulus
│   │    │   both pass W1 fill-ratio, giving duplicate detections.
│   │    ├── OP-S10-W17-T6 — ArUco per-stage timing instrumentation  ✅ SHIPPED
│   │    ├── OP-S10-W17-T7 — Apples-to-apples bench + §4 fair table  ✅ SHIPPED
│   │    ├── OP-S10-W17-T8 — Fix W3 sample geometry + W1 selection   ✅ SHIPPED
│   │    ├── OP-S10-W17-T9 — BUG #74 (synth detect returns 0 post-T18) ⬜ TODO
│   │    └── OP-S10-W17-T10 — Synth perception bench + OpenCV-parity port ✅ SHIPPED (2026-05-23)
│   │        Air-gapped Gazebo dataset bench (todo/TD-S10-A1/A2 specs,
│   │        sim/scripts/generate_whycon_synthetic_dataset.py +
│   │        validate_whycon_synthetic_dataset.py +
│   │        run_sentai_sim_whycon_dataset.py).  Frame-by-frame OpenCV
│   │        ↔ sentai_sim ablation over 368 frames, 7-marker asymmetric
│   │        pad.  Replaced sentai_aruco.cc WhyCon path with OpenCV-
│   │        parity port (threshold sweep + 8-CC + concentric dot
│   │        pairing, W3 retired).  New `SentaiMarkersDetection` ABI
│   │        + `sentai.markers.detect_pgm` / `get_detection_tuple` /
│   │        `set_marker_world` bindings.  Headline numbers on
│   │        368-frame run: OpenCV recall 1.000, sentai recall 0.998,
│   │        centroid Δ p95 0.36 px, sentai pose translation RMSE
│   │        16 mm, yaw p95 0.22°.  Closes T9 (detect-0 post-T18
│   │        bug — the parity port fixed the underlying CC pairing
│   │        semantic).
│   │
│   ├── OP-S10-W18 — Diamond search Flow (M7 + M4) + WhyCon M4 bench ✅ SHIPPED
│   │    │ (2026-05-19/20)
│   │    │
│   │    ├── OP-S10-W18-T1 — Diamond search Flow option              ✅ SHIPPED
│   │    └── OP-S10-W18-T2 — Define-ify + M4 WhyCon FULL bench       ✅ SHIPPED
│   │
│   ├── OP-S10-W19 — sentai.markers unified namespace + Gazebo eval  🟡 T1-T6 mostly SHIPPED
│   │    │ (2026-05-20).  Spec: ideas/objects_plan/OP-S10-W19_markers_unified.md
│   │    │ Final s183 numbers: X MAE 2.0 mm, Y MAE 2.1 mm, Z MAE 6.6 mm
│   │    │ (WhyCon beats cf2 EKF on all axes by 4-10×).
│   │    │
│   │    ├── OP-S10-W19-T1 — sentai.markers hard rename + struct ABI ✅ SHIPPED
│   │    │   Commit b36280b0.  No dicts; struct-based caller-allocated
│   │    │   bytearray; sentai_aruco/sentai_whycon namespaces deleted.
│   │    ├── OP-S10-W19-T2 — WhyCon closed-form PnP-z                 ✅ SHIPPED
│   │    │   Commit 89061cef.  tz = fx·D/(2·a)·ANNULUS_FACTOR;
│   │    │   ANNULUS_FACTOR=1.166 = √(1+0.6²) per analytic Krajník.
│   │    ├── OP-S10-W19-T3 — Multi-marker constellation pose          ⬜ TODO
│   │    │   (next session candidate).  Conic-section pose recovery
│   │    │   (Faugeras-Toscani 1986) or full PnP4P with marker IDs.
│   │    │   Yaw recovery from constellation.
│   │    ├── OP-S10-W19-T4 — SIM eval with thesis-quality X/Y/Z plots ✅ SHIPPED
│   │    │   s182 + s183 experiments.  Anti-cheat compliant
│   │    │   (sentai_sim consumes only camera + CRTP telemetry).
│   │    ├── OP-S10-W19-T5 — Cam extrinsics in sentai_markers         ✅ SHIPPED
│   │    │   Commit e52883e8.  set_cam_extrinsics(tx, ty, tz, roll,
│   │    │   pitch, yaw) → tvec auto-transformed to body frame.
│   │    │   Operator architectural directive 2026-05-20.
│   │    ├── OP-S10-W19-T6a — Yaw-anchor mirror picker (host)        ✅ SHIPPED (eod)
│   │    │   verdict_sota.py disambiguates the square-pad 4-fold
│   │    │   Kabsch ambiguity by checking sign of R[0,0]/R[1,1] vs
│   │    │   cos(cf2_yaw).  X/Y MAE went from ~4 cm → 2 mm.
│   │    └── OP-S10-W19-T6b — Yaw-anchor picker runtime port (C)     ✅ SHIPPED (2026-05-21 eve)
│   │        C-side `sentai_markers_get_drone_pose` on top of
│   │        [[op-s10-w20]]'s sentai_kabsch_align.  Handles 3 SVD
│   │        ambiguities on coplanar + 180-Z-symmetric pads:
│   │          (1) permutation assignment search over P(N,K),
│   │          (2) Z-plane reflection (drone-above-pad assumption),
│   │          (3) yaw-anchored X/Y mirror flip via sign(R diagonal)
│   │              vs cos(cf2_yaw), with flip-aware atan2 yaw extract.
│   │        ARM build #1421 + SIM build clean.  s184 smoke 6/6 PASS
│   │        (mirror-deployment T6 = 6-marker symmetric + scramble).
│   │        Dead code `cache_from_aruco_` removed (NASA discipline).
│   │        Memory entry [[yaw-anchor-mirror-picker]] already captures
│   │        the algorithm; runtime port references it.
│   │
│   ├── OP-S10-W20 — SVD/Kabsch shared module refactor               ✅ SHIPPED (2026-05-21)
│   │    │ Commit f1bc9850.  jacobi_sym3 + svd3 + reflection-safe
│   │    │ Kabsch composition extracted from sentai_calib.cc into
│   │    │ sentai_svd3.{h,cc} + new sentai_kabsch_align (full SE(3)
│   │    │ 3D-3D Procrustes).  sentai_calib.cc shrank 677->451 LoC,
│   │    │ public API unchanged.  s157 calib smoke 6/6 PASS pre- and
│   │    │ post-commit (Kabsch numerics bit-identical).  Unblocks
│   │    │ W19-T6b and W19-T3.
│   │
│   ├── OP-S10-W21 — Unified calib bringup (extrinsics+PID+INI)      ⬜ DESIGN (2026-05-21)
│   │    │ Spec: ideas/objects_plan/OP-S10-W21_calib_unified_bringup.md
│   │    │ Operator request 2026-05-21: sentai.calib is the PRODUCTION
│   │    │ BRINGUP method for every shipped drone — auto-discovers
│   │    │ R_cam_to_body + cam_offset + Kp_x/y/yaw (+ future intrinsics)
│   │    │ and persists to /system/calib.ini.  One C-side orchestrator
│   │    │ `sentai_calib_run_bringup(ctx)` callable from REPL ONE-LINER;
│   │    │ never autoruns at boot (anti-brick).  Validated in Gazebo
│   │    │ as digital twin of bench bringup (s187).  See memory entry
│   │    │ [[sentai-calib-is-production-bringup]] for framing.
│   │    ├── OP-S10-W21-T1 — sentai.markers refactor in calib_task    ✅ SHIPPED (2026-05-21, commit 13b6d7be)
│   │    │   Discovery: code was already using sentai_markers_*;
│   │    │   only doc comments were stale.  4-comment refactor.
│   │    ├── OP-S10-W21-T2 — INI persistence (replaces cam_calib.json) ✅ SHIPPED (2026-05-21 eve)
│   │    │   Schema v1 JSON -> v2 INI.  Path /system/cam_calib.json
│   │    │   -> /system/calib.ini.  format_json/parse_json swapped
│   │    │   for format_ini/parse_ini.  Forward-compat parser
│   │    │   (unknown keys silently ignored).  s157 + s186 regress
│   │    │   green; new s188 5/5 PASS (on-disk format, schema reject,
│   │    │   forward-compat, corruption handling, comment tolerance).
│   │    │   ARM build #1424 + SIM build clean.
│   │    ├── OP-S10-W21-T3 — Schema v2 + Kp persist in calib.ini      ✅ SHIPPED (2026-05-21 eve)
│   │    │   SENTAI_CALIB_AXIS_YAW=2 added; s_kp_persisted[3] state;
│   │    │   commit_kp/get_persisted_kp API; format_ini/parse_ini
│   │    │   include kp_x, kp_y, kp_yaw lines.  MP bindings:
│   │    │   sentai.calib.commit_kp(axis, kp), get_persisted_kp(axis).
│   │    │   Axis parser accepts "x", "y", "yaw", or int 0/1/2.
│   │    │   Smokes 4/4: s157, s186, s188 regress green + new s189
│   │    │   5/5 PASS (round-trip, defaults, invalid reject, sentinel
│   │    │   accept, on-disk format).  ARM #1425 clean.
│   │    ├── OP-S10-W21-T4 — `sentai_calib_run_bringup()` orchestrator ✅ SHIPPED (2026-05-21, 29a9f92f)
│   │    │   ~350 LoC FreeRTOS task.  Phase FSM SAMPLE → KABSCH →
│   │    │   AUTOTUNE_X → AUTOTUNE_Y → HOLD → SAVE.  T4a-d phases
│   │    │   chased Gazebo end-to-end on original WhyCon pad —
│   │    │   reached reproducible PASS via clear() + THRESH_C=30 +
│   │    │   autotune VPE/canal fixes + soft-fallback Kp.  Phase-2
│   │    │   on smaller 0.5× pad blocked by cf2 SITL no-baro
│   │    │   positioning → superseded by T7 (clean rewrite).
│   │    ├── OP-S10-W21-T5 — Camera intrinsics auto-cal (DEFERRED)    ⬜ FW
│   │    ├── OP-S10-W21-T6 — SUBSYS_CALIB state + REPL-only trigger   ✅ SHIPPED (2026-05-21, 8454b713)
│   │    │   sentai.calib.assert_calibrated() takeoff-refusal guard.
│   │    ├── OP-S10-W21-T7 — Calib bringup via RPYT→HL handoff       ⚠️ SUPERSEDED-BY-T12 (2026-05-22)
│   │    │   Clean rewrite of T4 phase-2 path.  Operator-stated:
│   │    │   we DO NOT inject GT into cf2 SITL.  Instead:
│   │    │     1. pre-airborne + climb via Classic Commander RPYT
│   │    │        (CRTP port 3 ch 0, IMU-stabilized attitude+thrust,
│   │    │        no positioning needed) — same as XBox controller
│   │    │        flight per UART_RPYT_AGENT_PROMPT.md
│   │    │     2. ramp thrust gradually until markers visible (n≥4
│   │    │        + valid PnP stable 5 frames)
│   │    │     3. switch to ExtPos (port 6 ch 0) via
│   │    │        crtp_localization_service with PnP-derived (x,y,z)
│   │    │        — HW-parity, vision-only, anti-cheat clean
│   │    │     4. relax commander priority via meta-cmd
│   │    │        `notifySetpointsStop` (port 7 ch 1, byte 0)
│   │    │     5. transition to HL `go_to` (priority=HIGHLEVEL=1)
│   │    │     6. run sentai_calib_run_bringup() as normal
│   │    │   Pre-work: backout iter-85+ SENSOR_TOF_SIM cheat patches
│   │    │   (done); FR + journal auto-start at sentai_sim boot
│   │    │   (done as T10); gt_recorder auto-start via
│   │    │   sim/scripts/launch_sim.sh (done as T11).
│   │    │   Iter sweep: T_BASE / T_MAX / RAMP_S tuning per
│   │    │   drone mass — future FW-C: auto-learn ramp.
│   │    ├── OP-S10-W21-T8 — coplanar multi-marker PnP (vision Z)    ⬜ FW
│   │    │   Replace single-marker Krajník depth-from-ring (perspective
│   │    │   biased) with DLT/homography-on-plane PnP using all 6
│   │    │   pixel positions + marker_world.  Unblocks: unbiased Z →
│   │    │   ExtPos doesn't poison cf2 EKF (iter-13 positive-feedback
│   │    │   crash).  Sized at ~100-200 LoC C++.
│   │    ├── OP-S10-W21-T9 — sentai.flow Z-from-vision rewrite       ⬜ FW
│   │    │   Current sentai.flow assumes cf2 EKF provides altitude
│   │    │   for metric scaling — circular dependency.  Rewrite to
│   │    │   estimate Z from image scale (object size change) or
│   │    │   monocular SLAM-lite.  Required if we want flow as the
│   │    │   real-HW XY anchor independently of vision PnP.
│   │    ├── OP-S10-W21-T10 — sentai.fr + journal auto-start at boot ✅ SHIPPED (2026-05-22)
│   │    │   sim/main_sim.c: events.csv + scalars.csv auto-opened at
│   │    │   $SENTAI_FR_DIR or $SENTAI_SIM_ROOT/fr/.
│   │    │   Journal_open via mp_embed_exec_str("...").
│   │    │   Missions can still re-open with per-experiment paths.
│   │    ├── OP-S10-W21-T11 — gt_recorder auto-start in launch       ✅ SHIPPED (2026-05-22)
│   │    │   sim/scripts/launch_sim.sh — host-side wrapper that calls
│   │    │   launch_hybrid_cf2.sh (distrobox) + camera bridge +
│   │    │   gt_recorder.  Companion launch_sim_cleanup.sh.
│   │    └── OP-S10-W21-T12 — Calib RPYT-only cascaded PD            ⬜ IN-PROGRESS (2026-05-22, s191)
│   │        Replaces T7.  T7's RPYT→HL handoff bug was solved
│   │        (commit e0d5a67b) but bringup orchestrator's
│   │        hover()/HL commands still cause HELICAL DRIFT (operator
│   │        visual: 'incepe un drift ciudat elicoidal') because cf2
│   │        without mag/lighthouse has ~1°/s yaw drift — over 7s
│   │        bringup that's ~7° spiral.
│   │        New approach: STAY ON CLASSIC COMMANDER (CRTP 3/0) for
│   │        the entire calibration.  Mission-side cascaded PD on
│   │        X/Y/Z/Yaw using PnP feedback.  YAW LOCK eliminates
│   │        helical drift.  Implementation strategy: MP-FIRST then
│   │        promote to C++ in sentai.calib namespace once tuned.
│   │        Pre-condition: T7's PD takeoff (iter-21 GT peak 0.91m
│   │        stable) is REUSED — only the post-handoff path changes.
│   │        Reuses existing primitives: sentai.calib.commit_R,
│   │        commit_kp, save.  Adds: X-PD, Y-PD, Yaw-PD in mission.
│
│
│   ├── OP-S10-W22 — New board rev 2026-10 bring-up                  🟡 IN-PROGRESS (2026-10-30)
│   │    │ Hardware: schematic 2026-10-30 (electronics colleague).  CAM1
│   │    │ moved to LPI2C1 (FlexPWM1 PWM0_A must be held low — U9/Q7 I2C
│   │    │ isolation switch), LIS2DUX12 accelerometer (replaces LIS2DU12),
│   │    │ microSD on USDHC1 (SD_PWREN_B / VSELECT GPIOs), T5838 PDM mic
│   │    │ pins moved, debug SWD shared with DMIC pads.  Memory:
│   │    │ project_new_board_rev_2026_10_open_items.md.
│   │    ├── OP-S10-W22-T1 — microSD on USDHC1 + user FS on SD       ✅ DONE (EXP-s247, build 1608/1622)
│   │    │   libs/sdcard rewrite (no FatFs dependency), libs/base/
│   │    │   fx_sd_driver.{cc,h} FileX media driver (512 B LBAs, no
│   │    │   LevelX), sentai.sdcard.* bindings, MSC exposes the raw card.
│   │    │   Decision: SD is the ONLY user FS; LittleFS system partition
│   │    │   stays on NAND (memory project_fs_moves_to_sdcard_decision.md).
│   │    ├── OP-S10-W22-T2 — LIS2DUX12 driver (ST lis2dux12-pid)     ✅ DONE (build 1622)
│   │    │   libs/lis2dux12 + third_party/st/lis2dux12-pid; WHO_AM_I 0x47.
│   │    ├── OP-S10-W22-T3 — CAM1 on LPI2C1 + FlexPWM1 pad guard     ✅ DONE (build 1622)
│   │    │   main_freertos_m7.cc: LPI2C1 handle for cam 0, GPIO_AD_00/01
│   │    │   pull-down + low before camera init; sentai.camera.power_rails.
│   │    ├── OP-S10-W22-T4 — Flash-boot probe (SRC_SBMR via peek32)  ✅ DONE (EXP-s248, build 1609)
│   │    │   Root cause: BOOT_MODE[1:0] = 00 + BT_FUSE_SEL = 0 → ROM falls
│   │    │   to Serial Downloader.  Missing pull-up on BOOT_MODE1
│   │    │   (GPIO_LPSR_03).  Hardware fix pending (colleague); fuse
│   │    │   programming is operator-only (irreversible).
│   │    ├── OP-S10-W22-T5 — T5838 mic pin remap (THSEL = GPIO_AD_18 per sheet 12; AD_19 is tied to MIC_CLK) ✅ DONE (build 1642)
│   │    ├── OP-S10-W22-T6 — VDD_1V8_INT_EN polarity verification    ✅ DONE (sheet 4: TCR2LN18 CONTROL active-high; rail fed by PMIC via R13, pin held LOW on purpose)
│   │    ├── OP-S10-W22-T7 — Persistent-flash boot + MSC storage mode re-test 🟢 DONE (2026-10-31, 58eb fused: drive(1) → warm reset → boots from NAND into CDC+MSC, host sees the 64 GB FAT32 card; drive(0) → default mode, FS mounted again)
│   │    ├── OP-S10-W22-T8 — EMU (Renode) storage targets vs the SD backend ⬜ TODO
│   │        emu/CMakeLists.txt still pairs fx_user_fs.cc with
│   │        fx_nand_driver.cc (Renode nand_bridge host image) in 5
│   │        targets (fx_storage, fs_stage_assets, fs_repl*, gazebo_flow
│   │        _whycon_repl, flow_tpu_parallel); since T1 the user FS needs
│   │        FxSd*/fx_sd_driver, so these fail to link (found 2026-10-31
│   │        while verifying the detection_task.cc guard — that guard
│   │        itself compiles).  Options: host-backed SD block bridge in
│   │        Renode (keeps persistence), or a RAM-disk FxSd* stub (loses
│   │        the host image).  Decide with the operator; EMU is a dev
│   │        tool, not a deliverable.
│   │    └── OP-S10-W22-T9 — Hardware vs firmware init audit (schematic + BOM) 🟡 PROPOSAL (2026-10-31)
│   │        examples/sentai_runtime/agent/board_rev_2026_10_init_audit.md:
│   │        F1 boot straps inverted + SW1/R163/R164 DNP (BLOCKER, HW);
│   │        F2 SDK debug console on LPUART6 = PILOT connector; F3
│   │        VDD_1V8_INT_EN inverted by Q9 (0 = rail ON, R13 DNP); F4
│   │        PwmInit re-muxes AD_00/01 (CAM1 I2C switch); F5 legacy
│   │        pin_mux; F6 IRQ table gaps; F7 WAKEUP pad unhandled; F8 TPU
│   │        PGOOD unbounded; F9-F13 hygiene/info.  Sleep levels L1-L3
│   │        (L3 = SNVS power-down, wake on mic AAD / IMU INT1 via
│   │        WAKEUP) blocked by F1.  2026-10-31 operator decision:
│   │        F1-F10 POSTPONED (ToDo, not scheduled); first compare with
│   │        the reference board that boots from flash (EXP-s252).
│   │
│   └── OP-S10-W23 — Firmware hardening audit (races, hangs, OOM)   🟡 IN-PROGRESS (2026-10-30)
│        │ Operator request 2026-10-30: exhaustive audit of the SentAI
│        │ firmware for race conditions, hangs, unbounded waits, OOM
│        │ risks; fix and re-test on the board after each batch (RAM
│        │ loads).  Discipline: agent/embeded.md (NASA/JPL), §14 review
│        │ by the embeded-reviewer agent per batch.  Memory:
│        │ project_todo_exhaustive_code_audit.md.
│        ├── OP-S10-W23-T1 — Audit reports (camera/pipeline, base/boot/USB/health, MP/FS/httpd) ✅ DONE
│        ├── OP-S10-W23-T2 — Watchdog idle behaviour + boot/console fixes ✅ DONE (builds 1623-1628)
│        │   No idle reset; console printf non-blocking pre-scheduler/ISR;
│        │   USB product-string overflow; CHECK() no longer suspends all
│        │   tasks; BOARD_InitMipiCsi returns status instead of while(1).
│        ├── OP-S10-W23-T3 — MicroPython REPL + parser hardening     ✅ DONE (builds 1628-1633)
│        │   patches/micropython/0001 (objint_longlong strtoll on a
│        │   non-terminated buffer), CRLF paste, over-long line cancel,
│        │   dead 1 MB gc_heap removed.
│        ├── OP-S10-W23-T4 — FS lock discipline (no alloc under lock, owner reclaim) ✅ DONE (build 1637, SERR 0x0D38)
│        ├── OP-S10-W23-T5 — CDC-NCM TX path (in-flight gate, queue 64, ZLP) ✅ DONE (build 1640, 17 KB/s → 5.2 MB/s)
│        ├── OP-S10-W23-T6 — Batch-3 audit fixes                      ✅ DONE (builds 1629-1640)
│        │   dmesg chunked copy + SERR_LOG feed, rtos.suspend protected
│        │   list, PMIC retry without printf, crazy semaphore lifecycle,
│        │   lfs_task stack 512→1536, camera frame-hold cap (SERR 0x0A09),
│        │   I2C pin-low timeout, CDC-ACM reconfig latch reset.
│        ├── OP-S10-W23-T7 — Regression + benchmark harnesses         ✅ DONE (EXP-s249 15/15, EXP-s250)
│        ├── OP-S10-W23-T8 — Remaining audit items                    🟡 MOSTLY DONE (build 1642, 2026-10-31)
│        │   DONE: camera liveness in the watchdog (camera M5, SERR
│        │   0x0A0A/0x0A0B, report only); fault hooks without printf
│        │   (base M1, record into the .sdram_boot_log ring); fs_task
│        │   slot FSM (MP M4, fast path only when IDLE + compare-and-
│        │   publish); SIM link shims; rtos.dmesg single copy; W22-T5
│        │   (THRS on USDHC1_DATA1 removed, THSEL -> GPIO_AD_18) and
│        │   W22-T6 (1V8_INT_EN held LOW, documented) folded in.
│        │   s249 R1-R15 18/18 PASS.  Build 1644: sentai.fr lock bounded
│        │   (MP M12, SERR 0x0F10), PmicTask CHECK() on rail requests ->
│        │   report+skip, g_network_healthy = NCM TX drops in the last
│        │   kick interval (base M10), rtos.http_stats() registered.
│        │   Builds 1645-1646: §14 review of batch 4 applied (crash-text
│        │   slot moved to DTCM after SDRAM proved volatile through the
│        │   ROM SDP wait; CFSR decode table fixed; FSM publish order).
│        │   crash_text_probe.py PASS.  OPEN: g_cam_current_id single
│        │   writer (-> T9), MP M13/M14 (fs_cache sync), mic pvPortMalloc
│        │   (M9, accepted), EMU target link unverified.
│        ├── OP-S10-W23-T9 — Dual-camera alternation: frame identity + full-rate 1:1 🟢 SHIPPED (EXP-s251, 2026-10-31, build 1664: deferred MUX flip on GPT1 OCR2 fixes the CSI wedge F16 (flip raced the Frame-End packet); init pre-trim + cam_tune on-the-fly re-alignment + genlock()/phase() + stale guard + phase monitor + SDK patch 0005/F15)
│        ├── OP-S10-W23-T11 — Evaluate genlock_auto mode 2 (pre-trim + measured verify at every init, default since 2026-10-31): 5-min then 10-min dual-camera soak with autotune on 🟢 PASSED (builds 1683/1684 booted from flash: phase 27-28 us then 4-6 us constant, 44 fps, 0 drift/stall)
│        ├── OP-S10-W23-T12 — Bounded SD init (audit F14): worker task + 5 s deadline, SERR 0x0D39, sentai.sdcard.init(deadline_ms)/init_stage() 🟢 SHIPPED (build 1675, 2026-10-31); F17 microSD unresponsive after persistent-flash session ⬜ OPEN (reseat pending)
│        ├── OP-S10-W23-T13 — Dual-camera tests at VGA30 and VGA60: alternation stability + drift over 2-3 min, all phase/VBLANK constants derived from the measured period and VTS 🟢 SHIPPED (EXP-s254, build 1678: full rate at 30/45/60, phase ±1 µs over 2.5 min, VBLANK 815/543/407 µs; drift thresholds = VBLANK/2, /4)
│        ├── OP-S10-W22-T10 — Boot eFuses (BT_FUSE_SEL + BOOT_CFG 0x4C0) so BOOT_MODE 00 boots the serial NAND: EXP-s255 rehearsal on rev-1.0 unit 42a9 🟢 PASSED (boots from fuses, SBMR2 0x02000019); 85b1 + 58eb 🟢 DONE (both boot from NAND in mode 00; s249 15/15 from flash on 58eb)
│        ├── OP-S10-W22-T11 — Rev-1.1 hardware support as a SentAI-free package for the camera colleague (branch from his last commit 6448b25d; port, not cherry-pick: SD/USDHC1, CAM1 on LPI2C1 + FlexPWM1 pad guard, LIS2DUX12, T5838 remap, eFuse tool, camera SDK patches) 🟢 DONE 2026-11-09 (branch `lucian/board-rev-1.1`, 9 commits from 6448b25d; EXP-s272 on 58eb: SD block path, LIS2DUX12, both cameras detected, cam0 JPEG over USB HTTP; FatFs file path pending a FAT32 card) — plan `ideas/OP-S10-W22_rev1_1_port_plan_for_lucian.md`
│        ├── OP-S10-W23-T16 — Peripheral-presence health + STAT-LED error code (1 SD, 2 cam0, 3 cam1, 4 IMU, 5 TPU; 60 s after boot / after a late failure), sentai.sys.health(), SERR 0x0F11 🟢 SHIPPED (build 1681, verified on unit 85b1 without SD/cameras)
│        ├── OP-S10-W23-T15 — IMU LIS2DUX12 cold-power-up fix (audit F18): deep-power-down wake + address 0x19/0x18 fallback, sentai.imu.scan/reg_read/reg_write; rail polarity GPIO9.20 0=ON confirmed 🟢 SHIPPED (build 1678); SA0 strap question to the electronics colleague ⬜ OPEN
│        ├── OP-S10-W23-T14 — ratio() per-frame alternation (count sensor frames, not FB2 pairs) now that flips are deferred and phase-aligned 🟢 SHIPPED (build 1684: 31/31 per-frame transitions at 44 fps; monitor degrades to pairs while drifting)
│        ├── OP-S10-W24 — Camera → SD recorder + YUV pipeline (operator 2026-10-31) 🟡 IN-PROGRESS
│        │    ├── OP-S10-W24-T1 — EXP-s256 camera→SD chain: fps vs save period, SD mode (SDR25 50 MHz 4-bit), stability 🟢 DONE (2026-10-31: 10-min alt/every-15 soak 0 errors/0 stalls/0 CSI faults; SD SDR25 49.5 MHz 4-bit confirmed; write 14–29 ms per 13–40 KB JPEG; the JPEG encode, not the card, bounds the save rate)
│        │    ├── OP-S10-W24-T2 — JPEG encode speed: libjpeg -O2 + JDCT_IFAST (build 1689); native YUV capture → PXP repack → raw_data_in 🟢 SHIPPED (build 1694 in flash on 58eb: 116 → 108 ms RGB path, 68 ms YUV path = jpeg 30 + drain 23 + PXP 10 + split 5; IJG-9 raw_data_in needs do_fancy_downsampling=FALSE, stripes reproduced + fixed on host; colour verified against the RGB path per camera, s256/ab_rgb_vs_yuv_2x2.jpg; phase estimator no longer doubles T when the consumer blocks > T)
│        │    ├── OP-S10-W24-T5 — Camera 1 AWB gains (0x3400–0x3405) stuck at unity once after a warm sys.reset() out of a YUV-mode session (yellow-green frames; 0x3406 1→0 toggle restarted it; clean cold init OK on both sensors): reproduce, decide on a sensor soft-reset (0x3008) or AWB kick at init ⬜ OPEN
│        │    ├── OP-S10-W24-T3 — Edge TPU inference on YUV420 models (dual-input Y + UV, s240 lineage): fetch the latest models (MLflow mlflow.autonomous.ro:5443 / ../edgetpu/oracle_lab), run on the board, compare invoke time vs RGB (RGB 35 ms vs YUV420 22 ms noted 2026-07) 🟢 DONE (EXP-s257, build 1694: all 6 on-disk YUV420 models run from native camera YUV, 20–23 ms invoke, 39–41.5 fps, 0 fails; c2f 38.1 → 20.5 ms vs RGB; c2f_thick runs (23 ms) where the RGB export fails 0B62; MLflow copies not fetched — TLS cert unverifiable from this host)
│        │    ├── OP-S10-W24-T6 — s257 pass 1: after a 2.4 MB HTTP/NCM model upload in the same boot, the 3rd pipeline run dropped to 12 fps and the REPL went silent after the 4th tpu.load while HTTP stayed alive (recovered by flashtool --ram); clean on a fresh boot without the upload — reproduce deliberately, then apply the per-invoke deadline from [[tpu-usb-wedge-mechanism]] 🟢 FIXED (builds 1695–1702, 2026-10-31): reproduced = HardFault PRECISERR in caam_in_job_ring_add 20 s after a 0B62 URB timeout (crash record). Root cause: URB completion metadata on the caller's stack + no-cancel-on-timeout → late completion wrote a dead stack frame. Fix: static per-pipe URB slots + sequence token (bulk, event, CSR control), per-model package unregister, assert breadcrumb names file+expr, sentai.tpu.urb_sync_stats(). Fault injection (1 ms URB timeout, 160 KB chunks): pre-fix = configASSERT in queue.c (freed CSR semaphore given late) → reset; post-fix = frames dropped, board alive, tpu.recover() restores invokes. 3 upload+sweep runs clean.
│        │    ├── OP-S10-W24-T7 — Pipeline auto-recovery: after K consecutive invoke failures (0B6x) InferTask calls sentai_tpu_recover_in_pipeline() itself; bounded (default 5 failures, 3 attempts/run, 250 ms × attempt back-off), SERR 0x0421/0x0422/0x0423, give-up = pipeline stops + TPU reported missing (LED code 5); sentai.pipeline.auto_recover(k, n), counters in infer_stats() 🟢 SHIPPED (build 1705 in flash, 2026-10-31: transient 1.5 s flood → 1 attempt, self-healed, run continued 0 further fails; sustained flood → 3 attempts, give-up 0x0423 at 7 s, pipeline stopped, health tpu=False/LED 5, REPL responsive; tpu.recover() 1.8 s clears it). On the way the 1704 test hung in EdgeTpuManager::OpenDevice (unbounded wait for the USB instance while holding the manager mutex → REPL dead): now bounded 3 s × 4 tries (SERR 0x0B75), PGOOD wait bounded 200 ms
│        │    ├── OP-S10-W24-T8 — J-Link SWD attach to the rev-1.1 board "times out" in headless mode: the J-Link EDU Mini pops a Terms-of-Use dialog that needs a physical Accept on the host display at every connect (operator, 2026-10-31); not wiring, not fuses (VTref 1.8 V seen). Live debug needs someone at the screen to click Accept once per session, or a non-EDU probe (J-Link PLUS was used earlier). The crash-record + assert/CHECK breadcrumb path (sentai_fault.cc) covered this session ⬜ OPEN (tooling)
│        │    ├── OP-S10-W24-T9 — Natural TPU wedge = model switch after a desynchronised invoke (operator hypothesis 2026-10-31, confirmed by s257 model_switch_stress: 2 wedges / 36 switches on 1705; controlled repro with one injected 1 ms timeout). Fix: desync latch + sentai_load_model() power-cycles the Edge TPU before loading while latched (SERR 0x0B76); tpu.recover() package-leak fix; evidence = tpu.urb_sync_stats() desync/attach/detach/max_wait_us/events ring + ehci qTD error bits (SDK patch 0006) + infer_stats() first_fail_idx/ms 🟢 FIXED (2026-10-31, builds 1706–1708: the natural trigger was caught by the ring — one bulk-OUT chunk completing kStatus_USB_TransferFailed (EHCI qTD Data Buffer Error = host memory underrun, or XactErr), then the next invoke's instruction URB times out; root cause and cure in W24-T12)
│        │    ├── OP-S10-W24-T10 — Fewer URBs per invoke: sweep tpu.chunk_size 36→160 KB 🟢 DONE (2026-10-31, s257 chunk_sweep on 1708: 36/64/96/128 KB identical — 19/21 ms invoke, 45/42.5 fps — EHCI pipelines the qTDs; 160 KB fails every invoke with qTD Halted+XactErr after 76 KB → setter clamped at 128 KB; bulk OUT is a flat 35 MB/s = the Edge TPU's USB2 intake rate, cross-checked with the Coral Dev Board Mini numbers)
│        │    ├── OP-S10-W24-T11 — Edge TPU speed at 1280×960 YUV420 (operator 2026-10-31) 🟢 DONE (EXP-s258, builds 1711–1722: Keras replica of the YUV420 YOLOv5n from the yaml, ReLU required (SiLU = 4.5× slower on TPU; replica 20 ms vs trained 19 ms), stride-2 stem SXGA model 65 ms isolated = 99 % USB transfer (297 KB instr + 1.87 MB in @ 35 MB/s); camera.set_hw(1280,960) + runtime-geometry YUV pipeline + SDRAM staging pair + m_ncamera 32 MB + virtual camera out of the board build; end to end 13.0 fps at camera 30 fps, 11.2 at 15 fps (camera-phase bound), 0 failures; ceilings: USB 16–18 fps, SDRAM (16-bit, 4 BPP CSI frames) ~20 fps)
│        │    ├── OP-S10-W24-T12 — SDRAM contention on the Edge TPU input path (operator 2026-10-31 "caută soluții creative, profilează tot"): pipeline timeline trace (sentai.pipeline.trace), per-tag URB rates, EHCI qTD error bits; root cause = EHCI TX FIFO underrun (Data Buffer Error) when CSI + PXP + EHCI share the 16-bit SEMC; fix = SBUSCFG AHBBRST INCR16 + TXFILLTUNING TXFIFOTHRES 16 (SDK defaults INCR8 / 10) in usb_host_task.cc, plus SEMC BMCR1 QoS/age/page-hit weights at max in board_hardware.c; two frames in flight for the SXGA staging pair (semaphores sized to the cap, old start() re-primed one token) 🟢 SHIPPED (build 1722 in flash: SXGA 30 fps camera from total collapse (32 buffer errors / 12 s) to 13.0 fps with 0 errors; VGA45 unchanged 42.5 / 40.6 fps; EHCI threshold 8 worse, 24/31 no gain, fixed BURSTSIZE 3× slower, SEMC bank-rotation / RW-switch weights worse)
│        │    ├── OP-S10-W24-T14 — Camera frames at 2 bytes/pixel despite ERR051248 (operator 2026-11-01 "sigur nu există workaround? poate un format RAW") 🟢 DONE (EXP-s259, builds 1723–1732: the errata only blocks RAW / YUV422-10bit; the CSICR18 "data from MIPI" bits, 0x4814 data-type override, 8-bit receiver, CSI gray-scale converter and OV5640 Y8 are dead ends; the 16-bit receiver stores {U,V} only. WORKS: OV5640 "YUV420 for MIPI only" (0x4300=0x5F) + 24-bit receiver at half width = [C,Y1,Y2,0] per pixel pair (U rows / V rows) = exact 4:2:0 content at 2 B/px, pixel-exact on colour bars at VGA30/45/60 and SXGA15/30; SXGA rows need 0x460C=0x22 + 0x3824=0x01 (manual DVP PCLK divider), otherwise byte-scrambled. Hooks camera.csi_mode/csi_geom/csi_settle/save_raw shipped, default off)
│        │    ├── OP-S10-W24-T15 — PXP repack inside the frame (operator idea 2026-11-01 "repack live, nu aștepta cadrul plin"): step 1 = chase the CSI writer slice by slice (EXP-s261, builds 1735–1741: camera.chase_test(n) syncs on CSI FRMCNT, finds the in-flight buffer via DMASA_FB1/FB2 + padding-byte markers, PXP per slice; bit-exact 64/64 runs; latency EOF→TPU-input-ready SXGA30 option B 26.9 → 3.4 ms, VGA45 3.0 → 0.4 ms; throughput unchanged by design; found that CPU polls of camera buffers need D-cache invalidate, and that the staging-buffer choice was model-dependent (SXGA bus fault without a model, fixed)) 🟢 STEP 1 DONE — step 3 **OCRAM input ring 🟢 DONE** (EXP-s262, builds 1749–1752: 3 × 245 760 B slots in the idle `.tpu_input` OCRAM buffer, PrepTask produces packed rows slice by slice, the TPU driver's SendInputs consumes them per URB and releases slots, one frame in flight; SXGA option B 13.0 → **15.6 fps**, invoke 74 → 61 ms (= the TPU's 35 MB/s intake), 0 errors, outputs byte-identical to staging; `pipeline.ocram_ring(1)`) — step 4 CSI line ring into OCRAM ⬛ DEAD END (s261 `csi_slice_rate.py`: with IMAG_PARA height 128/480 the CSI DMA done rate stays 30/s = SOF-gated, no mid-frame FB1/FB2 restart), step 2 PrepTask mid-frame start 🟢 DONE as a knob (EXP-s263, builds 1753–1754, `pipeline.chase_prep(1)`: chase producer feeds the OCRAM ring slice by slice while the CSI writes; last line → TPU input on the wire 75 → 20 ms (−55 ms), but fps 15.9 → 13.2 because the USB consumer is paced by the camera with a single-frame ring; default off, use for latency-critical loops). W24-T13 note from tinycoral `oracle_lab/INSTRUCTIONS_ONCE.md`: instruction re-send can be avoided by looping the program on the scalar core, only if it fits the 256 KB instruction memory (≤16 384 words) — the six VGA YUV420 detectors fit (5–8 k words, −8…−16 % per frame on the stick), the SXGA model (297 KB) does not
│        │    ├── OP-S10-W24-T16 — Packed YUV420 capture into the TPU pipeline: option B speed test 🟢 DONE (EXP-s260, build 1733–1735: camera.packed420(1) + PXP RGB888→RGB888P byte-drop in PrepTask; VGA45 41.7 → 44.0 fps, PXP 7.0 → 3.6 ms; SXGA30 12.7 → 13.8 fps, PXP 61.6 → 25.2 ms, invoke 76 → 70 ms, now purely USB-bound at 70 ms/invoke; camera + PXP alone (no TPU): SXGA 17.5 → 22.5 prepared fps, VGA 45/45; SDRAM 13.5 → 8.6 MB per SXGA frame). FOUND that the "SXGA 30 fps" sensor row really delivers 22.6 fps (CSI FRMCNT; cloned from 720P/30 with 984 lines) — a true-30 row (PLL 112x, fps key 36, SDK patch 0007, build 1742) gives camera + PXP 28.6 prepared fps in option B, hangs the board in legacy (147 MB/s CSI), TPU pipeline 13.6 fps either way. PXP 16x16 processing blocks (knob camera.pxp_block16, default OFF) cut the repack 30–40 % under CSI load without the TPU (true-30 byte-drop 32.5 → 19.6 ms → 30/30 frames prepared, no drops; legacy 62 → 44 ms) but with the TPU streaming they starve the EHCI reads (invoke 70 → 77 ms, pipeline 13.8 → 12.5 fps, VGA 44 → 42.5) — camera-only workloads only. **BUG FOUND + FIXED 2026-11-01 (build 1751):** the direct-tensor path (default since Step 4) never fed the TPU — patching `input_tensor(k)->data` does not reach the EvalTensor the Edge TPU op reads (TFLM copies the pointer at allocation); output was scene-independent and equal to a bare invoke on the arena. Invoke wrappers now publish `g_sentai_tpu_input_override[k]`, consumed in `EdgeTpuExecutable::Invoke`; verified scene-dependent output in direct mode (s262 `input_path_check2.py`). Speed numbers unaffected. Production integration still ⬜ TODO: 3-channel H×W/2 stem on [C,Y1,Y2] — likely an exact re-indexing of the existing stem weights (packed layout = space-to-depth of Y along x + U/V row interleave), not a retrain (or 4-channel zero-copy variant: +33 % USB bytes, −10 % fps), sensor row with 0x5F (+0x460C/0x3824 on SXGA) from init, frame-layout flag for JPEG/flow/markers; next fps lever at SXGA is bytes per invoke (W24-T13 instruction caching), not memory
│        │    ├── OP-S10-W24-T17 — SXGA camera at the pipeline's own rate: lockstep check 🟢 DONE (EXP-s264, build 1755). Question: with the pipeline at ~15.6 fps on a 30 fps sensor (every other frame dropped), does a 15 fps sensor row make the TPU process EVERY frame? Found the stock "SXGA 15" row is 11.2 fps (sysdiv 4 on the 22.6 fps PLL); added a true-15 row, fps key 18 (PLL 0x70, sysdiv 4, SDK patch 0008, settle 0x13). Steady-state counters (CSI FRMCNT vs InferTask ok, read in one REPL statement): key 18 → 14.98 captured / 14.98 processed, ratio 1.000 (454/454 in 30 s; 1805/1806 in 120 s), invoke 60.0 ms in a 66.7 ms period, 0 stale skips, 0 failures; key 15 → 11.25/11.25 lockstep too (wastes 25 % of the TPU); key 36 → 30.0 captured / 16.3 processed (0.543). chase_prep + key 18 = broken (CSI writes a frame in ~44 ms → ring consumer timeouts → URB desync x10, 7.3 fps): chase stays a key-36 knob. Operator's choice: deterministic lockstep (camera-switch safe) vs +9 % throughput with slip. **Re-keyed (build 1756, SDK patch 0007 rewritten as 0007-ov5640-sxga-true-fps-rows):** operator found keys that do not mean the frame rate confusing → SXGA keys = measured fps: 15 = 15.0 (was 18), 30 = 30.0 (was 36), 22 = 22.6 (old "30" row, legacy 4 B/px only; legacy init(1, 30) → -12 since it hung the board in s260), 11.2 row dropped; verified on the board (rekey_check.py, run_b1756_rekey.out: key 15 ratio 0.997, key 22 0.716, key 30 0.544)
│        │    ├── OP-S10-W24-T18 — Camera colour calibration against a monitor, both OV5640 modules 🟡 IN PROGRESS (EXP-s265, build 1756, no firmware change). Goal (operator): each camera as close as possible to the real sRGB colours, every step journaled so the procedure replays on other modules of the same model. Shipped: Gray-code structured-light localisation (monitor→camera homography per camera, residual < 1 px), 24-patch ColorChecker grid in the common screen rect, closed-loop register tuning stages (manual AGC, manual AWB on mid greys, 15-knot gamma by measured-Jacobian Gauss-Newton on a grey ramp, CMX/SDE Jacobian, analytic CCM), replayable 47-register JSON per camera verified after sys.reset(): cam0 dE76 17.7 → 8.7, cam1 41.4 → 17.4 (replay 8.7 / 19.6). cam1 keeps a field-position-dependent colour error (centre green / edges pink; ColorChecker yellow and moderate red render orange at the centre) that no ISP register fixes → hardware suspicion (IR-cut filter / module optics); operator physical checks pending. Dead ends: gamma-2.2 AWB model, GNOME keyring dialog over the pattern (visibility guard added), X-forwarded DISPLAY, window restarts per patch, UV-adjust auto vs fixed, glare. LENC done with a paper diffuser on the white monitor (measured Jacobian over the 86 LENC registers, colour shading → ±4 % on both; most of cam1's ring was the LCD viewing angle); grid dE after LENC + AWB 8.4 / 19.6 → cam1 residual = RAW-domain G/B crosstalk, not correctable after the sensor's pre-matrix gamma. Open: ΔE2000 + hold-out validation, physical ColorChecker, production apply of the 109-register sets, cam1 module check. Later the same night: Kamvas 16 (sRGB) as reference, centre-mode stages → cam0 ΔE00 4.5 / cam1 7.8; cam1 root cause proven (RAW-gamma-off: a 3x3 matrix fixes it, rms 13.4 → 2.5; the OV5640 gamma-before-CMX order blocks it in normal operation); OTP empty on both modules
│        │    ├── OP-S10-W24-T19 — Frame-exact camera alternation validated against a monitor at VGA 30 fps 🟢 iter1 PASS (EXP-s266, 2026-11-01 23:45: 960 frames / 30 s, 33.43 ms interval = 29.9 fps, tags 0101, 960/960 codes decoded, 0 stale / duplicated frames on either camera, per-camera step 4 display frames; residual jitter is the display's 59.2 Hz ± 1.8 ms; cam1 reads one display frame later than cam0 = rolling-shutter geometry of the rotated module. Open: 60 s soak, VGA45, select() switching, display at a locked 60.00 Hz). Mode sweep 00:30: **VGA45 PASS** (1440 frames, 22.38 ms, 0 broken codes, own locate needed — a mode change shifts the image ~20 rows); **VGA60 inconclusive** (134/1800 frames split between two display frames: display tearing at camera period = display period, or camera mix — needs a redundant two-copy code to decide; 1 % dequeues missed by the Python loop); SXGA: two firmware bugs found and fixed (builds 1757–1760): `capture_jpeg` used the compile-time VGA source size (every SXGA JPEG failed with -5; now runtime size, SXGA encoded at 640x480, packed refused with -7) and `peek_col` used the VGA pitch/bounds (two interleaved columns at SXGA; now runtime geometry + packed pitch + `byte` argument). SXGA15 legacy: cadence 66.86 ms sd 0.01, cam1 240/240 decoded, 0 stale (PASS); cam0 column 40 ambiguous at SXGA (geometry, open). SXGA30 packed: the REPL peek loop keeps up with every other frame only → cadence must come from `frame_log(64)`; cam1 packed codes garbage (Y1 sampling / band table, open). Code-review agent launched for the "compile-time VGA constants in runtime-geometry paths" bug class. Operator (2026-11-01): show a simple time-coded pattern on the monitor (frame counter at the display refresh), alternate the cameras with ratio(1,1) / select(), and prove that every captured frame carries the counter expected for its time slot AND comes from the camera it is attributed to (cam0 / cam1 views differ by the s265 homographies, so the code position identifies the camera); also confirm the 30 fps VGA capture rate against the display clock. Pass: 0 misattributed frames, 0 stale frames, counter step consistent with 30 fps over ≥ 60 s **2026-11-02 (build 1764): SXGA30 packed 2:2 ROOT-CAUSED AND FIXED** — the sensor-period estimate was sanity-checked against the previous estimate (boot default 22288 us = VGA45) and halved anything above 1.5x of it, so the first SXGA30 measurement (33.4 ms, 2 us over the limit) folded to 16.7 ms; every VTS trim was then computed for half the period, genlock reported 0x0A0D val 40 and the drift monitor forced ratio_unit 2 (tags 1001). VGA30 passed by 2 us. Fix: plausibility window from the NOMINAL period of the current fps key, estimate reset at init (`cam_nominal_period_us`). frame_log_check.py with a consumer: SXGA30 packed tags 0101, 33.43 ms sd 0.00, genlock ok; VGA30 idem; SXGA15 1:1 at 66.85 ms (EXP-s266 iter8)
│        │    ├── OP-S10-W24-T20 — Runtime-geometry audit fixes (SXGA / packed YUV420) 🟡 FIXED, verifying (2026-11-02, builds 1762–1763, EXP-s267). Audit report `agent/audit_runtime_geometry_2026-11-02.md`: 9 class-A bugs where compile-time VGA constants were used as the SOURCE geometry: (1) D-cache invalidate/clean in `libs/camera/camera.cc` sized 640x480x4 → rows ≥ 240 of an SXGA frame read stale by every CPU consumer (m_ncamera is NOT an MPU non-cacheable region) → `LiveFrameBytes()` from the runtime geometry; (2) `publish_aux_slots_from_raw` PXP pitch 2560 at SXGA → runtime dims, producers skipped in packed mode (SERR 0x0448); (3) RGB single-input model prep → runtime dims, packed refused at start (-9); (4) standalone flow publisher → runtime dims, packed refused (-4, SERR 0x0E21); (5) `capture_rgb` / `to_tensor_ex` / `aifes_capture_camera` → runtime dims, -7 packed; (6) `capture_jpeg_yuv` → -5 outside VGA, -7 packed; (7) `peek5_b40` / `peek5_tags` / `yuv420_extract_test` → runtime rows + pitch, refusals; (8) `native_res()` → sensor geometry; (9) `set_resolution()` is OUTPUT-only (`sentai_cam_get_out_width/height`), `sentai_cam_get_width/height` = source geometry. Smoke EXP-s267 at VGA30 / SXGA15 / SXGA30 packed; cache fix exercised by the s266 SXGA time code
│        │    ├── OP-S10-W24-T21 — SIM link restored after the W24 ARM-only additions 🔴 TODO (found 2026-11-02 while building both targets for T20): `sentai_sim` fails to link on ~26 symbols that exist only in the ARM runtime (`sentai_cam_get_width/height`, `g_sentai_cam_packed420`, `sentai_pxp_pack420_drop`, `sentai_get_input_bytes`, `sentai_cam_chase_*`, `sentai_tpu_recover_in_pipeline`, `g_sentai_tpu_*` URB stats, `sentai_sysfs_*`, `sentai_imu_*`, `sentai_health_periph*`, `sentai_health_led_remaining_ms`); the `"%nobits @"` section attribute on `s_tpu_input_buf_sxga` also broke the SIM compile (guarded in T20). Needs SIM stubs / a camera-geometry shim in `sim/` and the CI two-target rule re-armed
│        │    ├── OP-S10-W24-T22 — Camera module identity + register database 🟢 DONE (2026-11-02; OTP programming analysed and DECLINED by the operator the same day — identity = connector + AWB fingerprint; operator decision: assign a unique ID per OV5640 module, write it into the sensor OTP, keep the list of assigned IDs + register sets + characterisation in the source tree as the project database). `examples/sentai_runtime/camera_modules/` (README + modules.json + regs/): SAI-CAM-0001 (board 58eb cam0, AWB fingerprint R 1.282 / B 1.314, Kamvas ΔE00 4.5) and SAI-CAM-0002 (cam1, rotated 180°, R 1.092 / B 1.198, ΔE00 7.8, RAW crosstalk), UUIDs assigned, Kamvas + Philips register sets copied. OTP NOT programmed: the datasheet (§4.11) requires AVDD 2.1 V ± 5 % during programming (Arducam note: 2.5 V) and the board AVDD is the MCP16701 LDO2/LDO3 rail fixed at 2.8 V (firmware only switches it); the LDOs are programmable 0.6–3.8 V so a programming mode is possible after the PMIC register map is confirmed and the rail measured. Planned OTP layout: 0x3D05.. = "SA" + UUID(16) + CRC-8 (0x3D00–04 reserved by OmniVision). Identification meanwhile: connector + AWB fingerprint **Production integration (build 1765, 2026-11-02):** `make_regs.py --upload` exports the production set per connector to /cam/cam0.regs + /cam/cam1.regs (96 registers each: AEC/AGC freeze and manual AWB dropped by default), the firmware applies them at the end of every camera.init() in group-hold batches (`sentai_cam_apply_regs_file`, refused address classes, `E:0A13`/`E:0A14`), `sentai.camera.load_regs(cam[, path])` on demand; verified on 58eb: both sets applied at init, read-back 96/96 on each camera, refused test -4. **Measured policy (build 1766, measure_variants.sh on the Kamvas grid):** auto exposure + tuned AWB gains ΔE00 8.7 / 12.4 (= the s265 calibration) vs sensor auto AWB 17.9 / 17.8 → production default = keep the AWB gains (103 regs), drop only the AEC/AGC freeze; the first loader used 0x3212 group-hold batches which read back fine but left part of the ISP set ineffective (ΔE76 21.8 / 35.7 vs 15.2 / 21.9 direct) → direct writes
│        │    ├── OP-S10-W24-T23 — Colour auto-tuning on the M7 at zero FPS cost 🔴 TODO (operator 2026-11-02: "if you can do some auto-tuning on the M7 it would be perfect, just do not eat FPS"). Motivation: the OV5640 AWB loop fails on these modules (ΔE00 17.9 / 17.8 vs 8.7 / 12.4 with the tuned manual gains) and the manual gains describe one illuminant. Plan: (a) white balance on the M7 from statistics the hardware already produces (sensor AWB/AVG blocks 0x519x / 0x56A1, or the PXP-scaled prep slot already computed for flow/places — no extra full-frame pass), grey-world / white-patch with the per-module correction from camera_modules/ applied on top, written to 0x3400–0x3405 at ~1 Hz with hysteresis; (b) optionally the AEC target window (0x3A0F/0x3A10) steered from the Y histogram of the prep slot so greys land on the right Y for the detector; (c) metric = detection score on reference images shown on the display (not ΔE). Constraints: no per-pixel work on the full frame on the M7 (statistics only), register writes outside the capture path, measured FPS unchanged at VGA30 / SXGA15 / SXGA30 packed. Depends on EXP-s268 (YUV-domain check of range + colour) **EXP-s269 (2026-11-02) prerequisite findings:** the detector metric is not usable yet — (1) FIXED build 1769: `sentai_tpu_detect` could not decode the headless two-head p3p4 exports every current model uses (pipeline published 0 detections since they were adopted); (2) OPEN: `tpu.load_image`+`tpu.invoke` arena path never feeds the TPU (pipeline direct path does), virtual camera compiled out → no camera-independent baseline on the board; display recall 0 on all EDAPA frames at 45 cm (scale ~0.4x, candidates never on people)
│        │    └── OP-S10-W24-T4 — C recorder task (encode the held frame, double buffer, no journal) if T1/T2 show the MicroPython loop is the limit ⬜ NOT NEEDED (operator 2026-10-31: 12 saves/s is enough)
│        ├── OP-S10-W25 — SentAI namespace gap research: inventory of sentai.* vs unused RT1176 blocks (PXP/CAAM/TRNG/ENET-1588/FlexIO/M4/eDMA/SAI-PDM/ADC...), OV5640 / PDM mic / IMU features not driven, and a literature survey of on-device AI functions for micro-drones that fit this board; output = ranked candidate tasks (operator 2026-10-31) 🟡 IN-PROGRESS (research agent; deliverable ideas/objects_plan/22_sentai_namespace_gap_research.md)
│        ├── OP-S10-W26 — Pilot follow-me: continuous tracking of a walking person from the drone and following at a safe distance in the horizontal plane (operator 2026-11-02) 🟡 IN-PROGRESS (design: ideas/objects_plan/23_pilot_follow_tracking_research.md + memos 23a/23b)
│        │    ├── OP-S10-W26-T1 — Oblique-view one-class person detector (COCO person + VisDrone + own frames), 320x240 export, miss profile vs person height in px 🟡 IN-PROGRESS (operator)
│        │    ├── OP-S10-W26-T2 — Research: continuous single-target tracking + target-state fusion (box + pilot GNSS/UWB + drone pose), attitude-error and FOV budget, controller stack 🟢 DONE (2026-11-02; one TPU model + M7 bridge/lock/estimator recommended; no SOT tracker compiles for the Edge TPU)
│        │    ├── OP-S10-W26-T0 — Baseline: SentAI vision estimate → FOLLOW_TARGET → PX4 Follow Me mode, scored with the W26 metrics (distance-hold RMS, FOV retention, d_min violations); PX4 constraints: FLW_TGT_HT ≥ 8 m, position fused every 500 ms, vel=0 fused as real, no PX4 watchdog on target loss (ideas/objects_plan/OP-S10-W26_px4_docs_summary.md) ⬜ TODO (autopilot is PX4; VISION ONLY, no phone GNSS/UWB — operator 2026-11-03, chapter 23 §0)
│        │    ├── OP-S10-W26-T3 — Camera–pose chain audit on PX4: MAVLink TIMESYNC + attitude/angular-rate streams interpolated to the frame exposure (optional OV5640 STROBE → camera_capture pin), R_CB vs flow body-frame convention ⬜ TODO
│        │    ├── OP-S10-W26-T4 — M7 bridge trackers between detections: MOSSE (CMSIS rFFT 64x64) and NCC/block-SAD in .ramfunc, ms/frame + PSR gate on recorded sequences ⬜ TODO
│        │    ├── OP-S10-W26-T5 — PILOT lock FSM in SentAI-SORT: OC-SORT re-update, growing re-acquisition gate, upper/lower HSV part histograms, height+width distance veto; SIL metrics on UAV123 person / DTB70 / D-PTUAC ⬜ TODO
│        │    ├── OP-S10-W26-T6 — sentai_target estimator in C: 4-state CV in the PX4 local frame (vision only), pose-ring interpolation at the frame exposure, NIS gating, host unit tests with injected latency ⬜ TODO
│        │    ├── OP-S10-W26-T7 — Gazebo world with walking actor(s) incl. FOV-exit 2/5/10 s and two-actor crossings + post-mortem scorer (vision only: camera frames + PX4 telemetry, no emulated pilot sensor) ⬜ TODO
│        │    ├── OP-S10-W26-T8 — Controller: LQR + disturbance observer + CBF (d_min, FOV retention) over PX4 Offboard TRAJECTORY_SETPOINT (SITL first); MPC_TILTMAX_AIR / MPC_JERK_MAX as the pitch-swing levers; standoff heading vs line-of-sight A/B; brake-manoeuvre test of the pitch-swing budget ⬜ TODO
│        │    ├── OP-S10-W26-T9 — Residual RL policy (small MLP, AIfES on M7, bounded ±30 % of the LQR command) ⬜ TODO
│        │    ├── OP-S10-W26-T10 — Two-tilt camera alternation for vertical FOV coverage (W24 scheduler) + cf2 max-pitch limit ⬜ TODO
│        │    ├── OP-S10-W26-T11 — Outdoor hardware walk with RTK post-mortem truth on the pilot ⬜ TODO
│        │    ├── OP-S10-W26-T12 — PX4 bench and wiring: TELEM2 ↔ LPUART6 (deck pads), SER_TEL2_BAUD 921600, MAV_1_* params, Crazyflie auto-init off on this vehicle; EXP-s270 ARM link ping with 0 RX drops under pipeline load ⬜ TODO (review: ideas/objects_plan/OP-S10-W26_sentai_link_px4_review.md)
│        │    ├── OP-S10-W26-T13 — sentai.link core on ARM: C RX dispatcher (no per-message MicroPython), time-stamped pose ring + pose_at(t_us), peer state, auto heartbeat, MESSAGE_INTERVAL at init, real stats(), SERR_LINK_RX_* logging, crazy exclusivity, RX ring/priority fix; ODOMETRY (331) at 100 Hz as the primary attitude source (µs timestamp_sample), heartbeat sysid 1 / compid 191 / type 18, COMMAND_ACK + ESTIMATOR_STATUS gate ⬜ TODO
│        │    ├── OP-S10-W26-T14 — Clock sync: TIMESYNC client (GPT1 µs ↔ PX4 clock), camera frame stamps on the PX4 clock via g_cam_buf_ts_us; EXP-s271 offset jitter + pose latency (STROBE dropped: no free wires, operator 2026-11-03) ⬜ TODO
│        │    ├── OP-S10-W26-T15 — Offboard TX in C: port cmd_move/pose/arm/mode from the SIM bridge, 50 Hz setpoint task (SET_POSITION_TARGET_LOCAL_NED in LOCAL_NED only — PX4 rejects the SIM bridge's LOCAL_OFFSET_NED frame 7 — type_mask 0x807 vel+accel+yaw, own jerk limit), FOLLOW_TARGET helper for T0 (2–5 Hz, AMSL alt, pilot velocity mandatory), NAMED_VALUE_FLOAT for ulog; sentai.servo PX4 backend functional on hardware ⬜ TODO
│        │    ├── OP-S10-W26-T16 — Safety glue: heartbeat-age watchdog → sentai.safety LINK_LOST → setpoints stop ≤ 200 ms; PX4 COM_OBL_RC_ACT / COM_OF_LOSS_T / geofence tested by pulling the UART ⬜ TODO
│        │    └── OP-S10-W26-T17 — Docs + parity: SENTAI_API.md link section, appendix 13 update, SIM-only functions marked, shared dispatcher refactor planned with W24-T21 ⬜ TODO
│        ├── OP-S10-W27 — Sleep / wake and fast boot for a stimulus-driven capture node: SNVS deep power-down, wake on SRTC / IMU / microphone, boot in the 100-300 ms range (operator 2026-12-03) 🟡 IN-PROGRESS (EXP-s279; contract: ideas/objects_plan/OP-S10-W27_sleep_wake_fast_boot.md)
│        │    ├── OP-S10-W27-T1 — Deep power-down from SentAI: root causes (GPIO13 SNVS-domain pin interrupts left enabled; ENABLE_TEMP_SENSOR=0 made the wake ignore the alarm) + sentai.sys.power_off 🟢 DONE (2026-12-03; 0.03 W at the USB input on 58eb, wake on the alarm)
│        │    ├── OP-S10-W27-T2 — Wake sources and wake record: SRTC alarm, LIS2DUX12 wake-up on INT1, T5838 AAD; wake_reason / wake_info; a sleep on motion/sound alone is bounded by a 1 h alarm 🟡 IN-PROGRESS (alarm wake tested; quiet-room runs with IMU + mic armed tested; a real motion wake and a real sound wake NOT tested)
│        │    ├── OP-S10-W27-T3 — Boot time before the application: loader fast path (one-shot marker in SNVS LPGPR0, no USB, WDOG1 20 s), SPI NAND quad read with self-test, USB init delay 50 -> 5 ms, .sdram_noinit for scratch buffers, SRTC boot stamps 🟢 DONE (2026-12-04; boot complete 345 ms after loader start, was ~2.9 s; 298 ms with T6)
│        │    ├── OP-S10-W27-T4 — SD card and FileX mount time: SDK power-on delay, card-detect debounce without a switch, FX_MAX_SECTOR_CACHE 8 -> 256, FAT32 clean-shutdown bit so a clean volume skips the FAT recount, mount in its own task 🟢 DONE (2026-12-03; mount ~105 ms warm, 1.6 s before)
│        │    ├── OP-S10-W27-T5 — Edge TPU bring-up time: timeline with the host port state; rail on early in main(), EHCI connect debounce 101 -> 10 ms (SDK patch 0011), OpenDevice poll 100 -> 2 ms, 4-byte 8051 firmware busy-wait patch 300k -> 10k (613 -> 209 ms reconnect) + post-DFU error-11 race fix 🟢 DONE (2026-12-04, build 1854; TPU usable 1465 -> 634 ms after loader start, 716 ms from RTC alarm)
│        │    ├── OP-S10-W27-T6 — Remaining boot + camera init time: crystal-locked FlexSPI1 48 MHz (`SYS_PLL3/10`) with self-test, 64-bit aligned copy/zero (ELF 33 -> 1 ms, `.sdram_bss` 26 -> 3 ms), single PLL init (−34 ms), `CLOCK_GetRootClockFreq` (−32 ms), async IMU in `fs_boot` (−29 ms), parallel 100 kHz dual-bus camera init (`1500+ -> 238 ms`, native −8 µs phase, safe-start `genlock_auto=1`) 🟢 DONE (2026-12-04, build 1854; boot complete 181 ms after loader / 263 ms from RTC alarm; RTC wake to dual-cam detection 1.19 s seq / 0.95 s overlapped)
│        │    ├── OP-S10-W27-T7 — Conformance with agent/embeded.md + independent NASA/JPL boot review (C1–C6, M1–M2, M7, M10): power-module contract, no auto-format `LfsInit`, ELF bounds validation & reset-on-fault in `elf_loader`, clean loader->app handoff (quiesce/cache/MSP, 13 MB heap), early WDOG1 + immediate refresh, SRTC rollover guard + 24 h cap, SEMC 3x retry + 32 ms refresh, PMIC NVM-template self-heal, SDK patches 0010–0013 + filex 0001; SIM target deferred by operator 🟢 DONE (2026-12-04, build 1854)
│        │    ├── OP-S10-W27-T8 — Capture-node state machine in C (wake on stimulus, detect, log to SD, sleep when quiet); MicroPython only configures it ⬜ TODO (operator 2026-12-03: infrastructure first)
│        │    └── OP-S10-W27-T9 — UHS-I signalling on the SD card (bus is SDR25 at 49.5 MHz; SD1_VSELECT exists) ⚪ OPTIONAL
│        ├── OP-S10-W28 — Pure-3D geometric perception without the TPU (dual OV5640: nadir + 45 deg oblique): motion-stereo voxel map, obstacle braking, pad selection, compact chunk streaming over the 57.6 k radio (operator 2026-12-05) 🔴 BLOCKED (operator 2026-12-05: "the 3D module does not really work"; handover thesis/HANDOVER_2026-12-05_B1892_PURE3D.md)
│        │    ├── OP-S10-W28-T1 — Snapshot of the work tree at build 1892 (sentai_geom, sentai_nav, sentai_link TX task, bindings); built, NOT flashed, NOT flown 🟢 DONE (2026-12-05)
│        │    ├── OP-S10-W28-T2 — Independent review of the 3D module 🟡 IN-PROGRESS (EXP-s280, 2026-12-05): the replay metric scores random boxes at 95 %; on an occupancy grid the map is indistinguishable from a random one (0-3 m) and worse than random at 3-6 m; cause not found (leads: camera identity / orientation, pose-frame pairing, PX4 vs AirSim yaw 7 deg)
│        │    └── OP-S10-W28-T3 — Rig checks before any algorithm work: which camera id sees which monitor and in which orientation (solid test images), 100+ frame capture with matching poses and depth, pose-to-frame latency ⬜ TODO
│        └── OP-S10-W23-T10 — Optional: flip-free phase measurement from the OV5640 STROBE pads (GPT capture); CSI-wedge recovery experiments if F16 ever recurs ⚪ OPTIONAL (2026-10-31, no longer needed for safety)
│            EXP-s251 iter6: software genlock (one-frame VTS tweak) brings
│            the sensors to phi = 4 us -> ratio(1,1) with drain=0/dirty=0
│            runs at 44.7 fps, 0 mixed, 0 mislabelled (was 22.4 fps or 29 %
│            mismatch).  Mechanism: flip clean only if the new sensor's
│            frame start is inside the old one's VBLANK (543 us); as-found
│            phi = +411 us left 132 us margin.  Per-boot calibration needed
│            (phi set by sensor start order).  Next: sentai.camera.genlock()
│            in C at init (proposal A-D in the s251 README).  Also found:
│            first grab after idle returns a buffer up to 1 s old.
│            Review of the s243-s246 tagging work (operator ask).  Findings:
│            (a) HandleFrameRequest tags from the SCALAR g_cam_last_completed_id,
│            wrong whenever >= 2 frames are queued at dequeue -> copy the ISR
│            per-buffer tag g_cam_buf_id[idx] instead (buffer is held, no re-arm
│            race; no ISR change); (b) BASEADDR_SWITCH arms the buffer filled at
│            k+2, so arm-time tagging cannot work (fix the fsl_csi.c comment);
│            (c) ratio scheduler keys on the half-rate FB2 counter; (d) the
│            BARS/HBAND oracle is roll-blind: 0x80 and 0x88 are both constant
│            along rows, so a frame made of two consecutive frames of the SAME
│            camera (vertical roll after a MUX flip into a sensor mid-frame)
│            reads as "clean"; the 44.8 fps / 0-dropped result means the CSI
│            does not wait for the new sensor's SOF, so post-flip frames are
│            probably rolled.  Hardware: both sensors share one 24 MHz XCLK
│            (frequency-locked, phase random per boot, no FSIN on the DF30
│            connector).  Plan EXP-s251: (1) roll-sensitive oracle with the
│            vertical-gradient patterns 0x84/0x8C; (2) per-frame dequeue
│            timestamps to measure dead time / phase; (3) software genlock —
│            one-frame TIMING_VTS (0x380E/F) adjust on cam1 with AEC
│            frame-length extension disabled, then re-run drain=0/dirty=0;
│            (4) only then switch the consumer tag source and guard the ISR
│            flip on fb1_done||fb2_done.  Goal: 1:1 alternation at the full
│            sensor rate with 0 mixed frames and 0 tag mismatches.

└── Milestones
    ├── OP-M1 — Thesis MVP (SIM): 4 descriptors + L1 + calib working end-to-end
    ├── OP-M2 — ARM bring-up done: same source compiles + runs on RT1176 over radio
    ├── OP-M3 — Indoor L7 demo: 20-run validation, drift < 15 cm, ≥ 95% success
    ├── OP-M4 — Outdoor demo: 2 PX4 flights w/ GPS ground truth
    └── OP-M5 — Defense ready: evaluation chapter + writeup complete
```

## 3. Legacy → canonical mapping

For every legacy code still appearing in repo/memory, the canonical
WBS replacement:

| Legacy | Canonical | Where it appeared |
|---|---|---|
| `Stage 1` | `OP-S1` | objects_plan.md §3 |
| `Stage 1.A`, `1.B`, `1.C` | `OP-S1-W1` (smoke harness) etc. | objects_plan.md §10 |
| `Stage 4.A` | `OP-S4-W2` (backend dispatch) | objects_plan.md, commit 58f47bd4 |
| `Stage 4.5` | `OP-S4.5` | objects_plan.md §3 |
| `Stage 6` (calib + loop closure) | `OP-S6` | objects_plan.md §3 + §23.2 |
| `Stage 9` (ARM bring-up) | `OP-S9` | objects_plan.md §3 |
| `Stage 10` (hardening) | `OP-S10` | objects_plan.md §3 |
| `Stage 11` (places, §13.6 + §15.x) | folded into `OP-S10-W{1..6}` | research-addendum naming; no separate stage |
| `A1` (servo paradigm migration) | `OP-S4-W3-T{1..4}` (4 missions migrated) | next_steps_2026_05_17.md |
| `A2` (L1 tracker) | `OP-S10-W7` | next_steps_2026_05_17.md |
| `A3` (Track A descriptors HSV+FFT) | `OP-S10-W4`, `OP-S10-W5` | next_steps_2026_05_17.md |
| `A4` (calib) | `OP-S6-W1` | next_steps_2026_05_17.md |
| `A5` (ARM bring-up) | `OP-S9` | next_steps_2026_05_17.md |
| `A6` (L7 indoor demo) | `OP-S10-W8` (also `OP-M3` milestone) | next_steps_2026_05_17.md |
| `A7` (outdoor PX4) | `OP-S10-W9` (also `OP-M4`) | next_steps_2026_05_17.md |
| `A8` (evaluation chapter) | `OP-S10-W10` (also `OP-M5`) | next_steps_2026_05_17.md |
| `W1` (calendar) | tag, paired with `OP-S6-W1` | short_term_plan |
| `W2` (calendar) | tag, paired with `OP-S10-W4` | short_term_plan |
| `W3` (calendar) | tag, paired with `OP-S10-W5` + `OP-S10-W6` | short_term_plan |
| `W4` (calendar) | tag, paired with `OP-S10-W7` | short_term_plan |
| `L1 ego-motion` (code layer) | `ARCH-L1` | gap-analysis tables |
| `L2 detector` | `ARCH-L2` | gap-analysis tables |
| `L3 tracker` | `ARCH-L3` | gap-analysis tables |
| `L4 map EKF` | `ARCH-L4` | gap-analysis tables |
| `L5 state machine` | `ARCH-L5` | gap-analysis tables |
| `L6 controller` | `ARCH-L6` | gap-analysis tables |
| `L7 demo` | `ARCH-L7` (whole-system integration) | objects_plan.md §23.1 |
| `Track A` (no-DNN places) | tag (descriptor family); WPs go under `OP-S10-W{1..6}` | objects_plan.md §22 |
| `Track B` (DNN places) | tag; maps to `FW-1` per §23.3 | objects_plan.md §22 + FutureWork.md |
| `F-AC-1`, `F-AC-2` | keep `F-AC-{NN}` shape | sim/ANTI_CHEAT.md |
| `FW1..FW17` | keep `FW-{NN}` shape | FutureWork.md |
| `s100..s163` | keep as `EXP-s{NNN}` shape (folder name unchanged) | experiments/ |
| `Phase 1a/1b` (sentai_prep) | retroactively `OP-S10-W11-T1` / `T2` | commits `b104d77e` / `90b0523b` lacked the WBS prefix — flagged 2026-05-17 audit, going forward Phase 1c+ use OP-S10-W11-T{K} prefixes |

## 4. Hard rule (write into CLAUDE.md)

> Every plan artifact in this repo (markdown docs in `ideas/`,
> commit subject lines, experiment folder READMEs, memory entries,
> task tracker entries, PR descriptions) MUST reference its canonical
> WBS code from `ideas/wbs.md`.
>
> **Append-only**: never renumber, rename, or reorder existing WBS
> codes — they are stable identifiers like JIRA tickets.  New planning
> items append the next available code.  Adding a new Stage
> (`OP-S11+`) requires explicit operator approval since the 10-stage
> roadmap is frozen per `objects_plan.md` §3.
>
> **No ad-hoc letters**: do not invent `Stage X.A`, `A9`, `W5` etc.
> If you need finer granularity than what `wbs.md` provides today,
> append the next `OP-S{N}-W{M}-T{K}` code.
>
> **Experiments**: keep the `sNNN_<name>/` folder convention.  Their
> README headers must list which `OP-S{N}-W{M}` work package they
> validate.  Memory entries that capture experiment outcomes get the
> WBS code in their description: front-load it.
>
> **Commit subject convention**:
> `OP-S6-W1-T4: EXP-s157 calib smoke — perturb ±5° → recover 0.3°`
> i.e. `<WBS-code>: <one-line summary>`.  Multi-WBS commits list
> primary first, then `+ OP-S?-W?` etc.

## 5. Cross-references

- `objects_plan.md` §3 — the 10-stage roadmap (anchor for OP-S{N})
- `objects_plan.md` §23 — thesis MVP scope (anchor for what's in/out)
- `objects_plan.md` §4 — risk register (anchor for RISK-{NN})
- `FutureWork.md` — FW-{NN} entries
- `sim/ANTI_CHEAT.md` — F-AC-{NN} features
- `experiments/README.md` — EXP-s{NNN} convention
- `CLAUDE.md` — hard rule lives in top of file
- Memory: [[wbs-pmp-2026-05-17]]
