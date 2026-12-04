# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo is

A fork of `coralmicro` (Coral Dev Board Micro firmware — NXP i.MX RT1176, Cortex-M7 @ 800 MHz + Cortex-M4 + EdgeTPU + dual OV5640 cameras). Upstream is a generic FreeRTOS+TFLite-Micro SDK; this fork's active deliverable is the **SentAI firmware** under `examples/sentai_runtime/`, which adds MicroPython REPL over USB CDC-ACM, an HTTP server over USB CDC-NCM, EdgeTPU pipelines, optical-flow on M7, FileX/LevelX user partition, and a Crazyflie radio bridge over UART2.

## Local LLM distillation tool

`scripts/ai_distill.sh <file> "<question>"` — distill a file through
local Ollama on `hpc.lan` (qwen3.5:35b-a3b, MoE 3B active) and return
a focused answer to stdout.  Use this when you need information out
of a long .md / source file but don't want to burn the agent's context
reading the whole thing.  Wrapper enforces a hard 100 KB input limit
(model ctx is 32K tokens; larger inputs silently truncate + hallucinate).
For large files: `sed -n 'A,Bp' file > /tmp/section.md` first, then
distill.  Override `OLLAMA_MODEL` / `OLLAMA_CTX` via env if needed.
Returns ~40 tok/s, sub-10s wallclock for typical doc-summary tasks.

## Language hard rule — English everywhere except chat

Operator-stated 2026-05-17.  **All documentation, plans, code,
comments, commit messages, READMEs, PR descriptions, memory entries,
and anything else written to disk MUST be in English.**  The final
thesis paper is in English; the project artefacts must match.

Only allowed Romanian: live chat between operator and assistant
during a session.  Anything that gets committed, logged, persisted
to memory, or rendered in a published artefact: English.

If you encounter Romanian text in existing files, translate it on
your next pass through that file — do not write new Romanian or copy
Romanian fragments into new artefacts.

## Project plan numbering — WBS hard rule (PMP-style)

Canonical scheme lives in `ideas/wbs.md`.  Every plan artifact (markdown
in `ideas/`, commit subject lines, experiment READMEs, memory entries,
task tracker entries, PR descriptions) MUST reference its canonical
WBS code.  The hierarchy:

- `OP` — project (ObjectsPlan thesis)
- `OP-S{N}` — Stage (1..10, FROZEN per `objects_plan.md` §3)
- `OP-S{N}-W{M}` — Work Package (deliverable, ~1 week)
- `OP-S{N}-W{M}-T{K}` — Task (atomic, ≤ 1 day)
- `OP-M{N}` — Milestone (cross-stage gate)

Orthogonal axes (NOT WBS): `ARCH-L{n}` (code layer), `EXP-s{NNN}`
(experiment, append-only), `FW-{NN}` (FutureWork item), `RISK-{NN}`,
`F-AC-{NN}` (anti-cheat feature), `§{N.M}` (doc-section ref).

**Append-only**: codes are stable IDs (like ticket IDs); never
renumber, rename, or reorder.  New work appends the next available
code.  Adding a Stage (`OP-S11+`) needs explicit operator approval.
**No ad-hoc letters** (`Stage X.A`, `A9`, `W5` etc.) — append a proper
`OP-S{N}-W{M}-T{K}` instead.  Commit subject convention:
`OP-S6-W1-T4: <one-line>`.

See `ideas/wbs.md` §3 for the full legacy→canonical mapping table
(maps old Stage 4.A / A1-A8 / W1-W4 / Stage 11 references to the
canonical codes).

## Anti-cheat rule — `sentai_sim` is AIR-GAPPED from ground truth

Operator-stated 2026-05-17.  **`sentai_sim` may NOT consume Gazebo
ground-truth state, ever.**  SentAI sensors are fed only by:

- Camera frames (via `gz_to_uds_bridge` → `/tmp/sentai_cam.sock`; the
  bridge hard-rejects any non-camera topic at startup)
- Drone telemetry over CRTP LOG (`sentai.crazy.pose_*`,
  `sentai.servo.pose()`)

Ground truth (`/world/.../dynamic_pose/info`, model poses, etc.) may be
used **only on the host side, downstream**, for post-mortem comparison
in verdict scripts (e.g. compare SentAI's estimate against gz truth to
measure error).  Never inject ground truth into `sentai_sim` via files,
sockets, or pre-populated MP state.

Enforcement: `bash sim/scripts/audit_anti_cheat.sh` greps the tree for
forbidden patterns; the bridge itself allowlists camera topics by
substring (`/image` or `_cam`).  Legacy PX4 mock experiments (s100-s109)
are documented exemptions in `sim/ANTI_CHEAT.md` — do NOT pattern after
them.  Exceptions require explicit operator approval recorded in the
test's README.

## Core SentAI design principle

**Compute-intensive work lives in C/C++; MicroPython is for logic, control, and simple glue.** Hot paths (camera ISR, PXP scaling, FFT phase correlation, TPU invocation, NAND I/O, optical flow SAD/USADA8 inner loops) are written in C/C++ with cycle-counted `__attribute__((section(".ramfunc")))` placement and SIMD intrinsics where applicable. MicroPython on top exposes those primitives as `sentai.*` bindings and is used for orchestration, mission scripts (`/main.py`), experiment drivers, and REPL diagnostics — never for tight loops over pixel data or per-frame math. When adding a new feature, ask: is this <1 ms inner-loop work? then C++. Is this scripting / decision logic / sequencing? then MicroPython.

## Authoritative project guide — READ THIS FIRST

`examples/sentai_runtime/agent/agent.md` (~2800 lines) is the canonical handoff doc for the SentAI firmware.

## SIL plan (x86/Linux build of SentAI)

[Sim.md](Sim.md) describes the plan to bring up SentAI on x86 Linux using the FreeRTOS POSIX/Linux port (already vendored at `third_party/freertos_kernel/portable/ThirdParty/GCC/Posix/`). Goal: same source code, two build targets — ARM remains the deliverable, SIM is a tool for CI/regression/no-hardware development. Phase 1 deliverable: `./build-sim/sentai_sim` boots, MicroPython REPL on stdin/stdout, `>>> 1+1 → 2`. Future phases add NAND→file, UART→CrazySim socket, camera→Gazebo bridge. Hard rule: **the ARM build must never regress** — every PR builds both targets in CI. It supersedes anything generic in this file: load-bearing rules (anti-brick, ISR discipline, error codes), recovery recipes, REPL upload protocol, architecture map, error-code registry, and a full chronology of dead-ends to avoid. Companion docs in the same `agent/` dir: `embeded.md` (NASA/JPL discipline rules), `experiment.md` (chronological session log), `ov5640registers.md`. Long-form lab notes per subsystem live in `examples/sentai_runtime/paper/`.

Persistent cross-session memory built up over prior sessions lives in `/home/bogdan/.claude/projects/-home-bogdan-work-coralmicro/memory/` — `MEMORY.md` is the index, individual `.md` files cover specific decisions, dead-ends, and conventions. The harness auto-loads `MEMORY.md` into context at session start; the per-topic files can be read on demand. Past session transcripts (`.jsonl`) live alongside the memory dir but are not auto-loaded.

## Build & flash

```bash
# Full build (CMake → arm-none-eabi-gcc; toolchain auto-fetched on first configure)
bash build.sh                                          # writes to ./build
bash build.sh -n                                       # ninja generator → ./build-ninja

# Incremental rebuild of just the SentAI firmware
cmake --build build --target sentai_runtime

# Persistent flash (survives power cycle).  When the board is alive on USB
# (lsusb shows 1fc9:c0a1), flashtool auto-resets it into SDP via HID — NO
# manual USER+RESET button press needed.  Only ask the user for a physical
# button if the board is truly bricked (no enum at all and no 1fc9:013d).
# flashtool's deps (progress, hid, pyusb, hexformat) live in ./venv-flash —
# the system python3 lacks them.
venv-flash/bin/python scripts/flashtool.py -e sentai_runtime

# RAM-only flash (fast unwedge; lost on power cycle; ALSO lost on sys.reset() —
# NVIC reset returns to ROM bootloader which runs whatever is in persistent flash)
venv-flash/bin/python scripts/flashtool.py -e sentai_runtime --ram
```

`apps/CMakeLists.txt` has only `elf_loader` enabled — `mfg_test`, `multicore_model_cascade`, `rack_test`, `usb_drive`, and `my_project` are commented out (`.bss` overflows `m_data` once UMS is on). The vendor `examples/` tree builds independently.

`build.sh -a -s` wraps the Arduino sketch build via `arduino/package.py`; only needed when shipping the Arduino library archive, not for SentAI work.

## SDK patches (load-bearing)

`third_party/nxp/rt1176-sdk` is upstream-clean + 7 patches applied **at CMake configure time** by `scripts/apply_sdk_patches.sh` (idempotent). Patches live under `patches/coralmicro-rt1176-sdk/`:

| Patch | Symptom if missing |
|---|---|
| `0001-ov5640-vga-30fps-pclkperiod.patch` | D-PHY loses sync after frame 1; CSI timeouts |
| `0002-ehci-queue-depth-16.patch` | TPU USB transfer stalls under high pipeline load |
| `0003-fsl-csi-coralmicro-irq-hooks.patch` | flow / pipeline can't tag per-buffer cam_id |
| `0004-lwip-httpd-empty-body-post.patch` | `/api/write` HTTP returns 500 on empty body |
| `0005-fsl-csi-empty-list-side-array-f15.patch` | CSI empty-buffer list lives inside the frame buffers → BusFault in the CSI ISR after a sensor restart / full queue (audit F15) |
| `0006-ehci-transfer-error-hook.patch` | Edge TPU URB failures all read `kStatus_USB_TransferFailed`; without the hook the qTD error bits (XactErr vs Data Buffer Error vs Babble) are lost and `sentai.tpu.urb_sync_stats()['ehci']` stays zero (W24-T9 wedge forensics) |
| `0007-ov5640-sxga-true-fps-rows.patch` | SXGA fps keys mean the measured frame rate: `camera.init(1, 15)` = 15.0 fps, `(1, 22)` = 22.6 fps (legacy 4 B/px row), `(1, 30)` = 30.0 fps (packed YUV420 only; legacy at 30 → -12). Without it the stock "SXGA 30"/"SXGA 15" rows deliver 22.6 / 11.2 fps and key 22 returns -10 (EXP-s260/s264) |
| `0010-flexspi-nand-quad-read.patch` | Boot loader reads the application from the SPI NAND on one data line (3 MB/s): +300 ms per boot (OP-S10-W27-T3). Numbers 0008/0009 are not used |
| `0011-ehci-connect-debounce-overridable.patch` | EHCI connect debounce fixed at 101 ms, paid twice per Edge TPU bring-up; SentAI sets 10 ms in `usb_host_config.h` (OP-S10-W27-T5) |

The same script also applies `patches/filex/` onto `third_party/eclipse-threadx/filex` (`0001-fault-tolerant-enable-trust-clean-fsinfo.patch` — without it every SD mount re-reads the whole FAT, +0.5 s, OP-S10-W27-T4) and `patches/micropython/` onto `third_party/micropython` (currently `0001-objint-longlong-from-str-len-honour-len.patch` — without it any int literal > 2^30 fails to parse when a longer token precedes it on the line). The ARM build compiles the embed copy under `examples/sentai_runtime/micropython_embed/py/`, which `/qstr-regen` regenerates from the patched submodule — keep both in sync.

`git status` ALWAYS shows the SDK and MicroPython submodules as dirty (` m third_party/nxp/rt1176-sdk`, ` m third_party/micropython`) — **this is intentional**, the dirty state means patches are live. After any `git submodule update --init --recursive`, re-run `bash scripts/apply_sdk_patches.sh` (or just re-run cmake configure). Bypass with `-DSENTAI_SKIP_SDK_PATCHES=ON` only for CI sanity checks.

The other knob in the top-level `CMakeLists.txt` is `-DSENTAI_TPU_MULTI_EP=ON` to select the experimental multi-endpoint EdgeTPU firmware blob (default OFF = single-EP).

## Architecture map (where to look)

- `apps/elf_loader/` — bootstrap; the only currently-built app under `apps/`.
- `examples/sentai_runtime/` — the SentAI firmware. Top file: `sentai_runtime.cc:app_main`. MicroPython bindings live in `modsentai_*.c` (one per subsystem: `camera`, `tpu`, `flow`, `crazy`, `fs`, `pipeline`, `diag`, …); regen QSTRs after touching them (recipe in `agent/agent.md` §6). Linker script: `MIMXRT1176xxxxx_cm7_ram_mp.ld`.
- `libs/base/` — shared M7 platform: `main_freertos_m7.cc` (boot path), `filesystem.{cc,h}` (`LfsUser*` compat shims), `fx_user_fs.{cc,h}` (typed FileX API — preferred for new C++ code), `http_server.cc`, `ipc*.cc`. New code that writes the user partition should use `FxUser*`, not `LfsUser*` (raw `LfsUser()` accessor returns nullptr post-Phase-2).
- `libs/camera/` — OV5640 driver, CSI ISR (in `camera_support.c`), MUX glue (`cam_mux.h` is the polarity single-source-of-truth). ISR code is `__attribute__((section(".ramfunc")))` and MUST stay in ITCM — verify via `arm-none-eabi-objdump -h <elf> | grep ramfunc`.
- `libs/tpu/` — EdgeTPU driver + DFU + libedgetpu blobs. Apex firmware is `apex_latest_single_ep_bin.c` / `apex_latest_multi_ep_bin.c`.
- `libs/filex/`, `libs/levelx/` — Eclipse ThreadX FileX/LevelX (vendored 2026-04-27, replaces LittleFS on the user partition; system partition stays on LittleFS — see `agent/agent.md` §11 "Filesystem layout").
- `third_party/micropython/` — vendored MicroPython, embedded via the embed port. Embed sources are regenerated under `examples/sentai_runtime/micropython_embed/` by the QSTR regen recipe.
- `third_party/nxp/rt1176-sdk/` — vendor SDK; treat as read-only upstream + the 4 patches above.

## Where experiments live (DO NOT use `/tmp`)

Every host-side test, smoke check, or one-off experiment script goes
under `examples/sentai_runtime/experiments/sNNN_<name>/` (next free
number; latest at time of writing is `s086`). Each session folder is
self-contained: `README.md` (what it proves + how to run + pass
criteria), the script(s) themselves, and any captured outputs (CSVs,
JPEGs, logs).

**Why not `/tmp`**: `/tmp` is wiped on reboot, invisible to git, and
makes prior sessions unreproducible — every run becomes a fresh
discovery. Operator wants experiments to accumulate as durable lab
notes alongside the code, the way `s001`..`s085` already do (see
`examples/sentai_runtime/experiments/README.md` for the convention).
Anything previously living under `/tmp/test_*.py` should be moved into
a new `sNNN_<name>/` folder before being re-run.

For ON-BOARD diag drivers (the `_t_*.py` files pushed to `/lib/diag/`
via the chunked REPL uploader), the convention is `diag/_t_<name>.py`
under `examples/sentai_runtime/`. Host-only helpers live in
`diag/_host_*.py` and are never pushed to the board (the `_host_`
prefix is recognised by the uploader's exclusion rule).

## Working with the board (live HW)

Default boot exposes USB CDC-ACM at `/dev/ttyACM0` (REPL) and CDC-NCM at `10.0.0.1` (HTTP). `lsusb` should show NXP `1fc9:c0a1`; if it shows Google Coral `18d1:9307` the firmware is dead and only a physical button press (USER held during plug-in / reset) recovers it. See `agent/agent.md` §2 (rule 1 — "Never brick the board") and §4 (unwedge recipes) before touching boot/USB code.

Build counter on the board: `sentai.version()` returns `SentAI v1.1 build NNN (...) board XXXX` (v1.1 = microSD-FS line since 2026-10-31). After flashing, verify the build # incremented vs expected — mismatch means stale firmware.

## Environment quirks

- The repo carries multiple Python venvs (`venv/`, `venv-coral/`, `venv_coral/`, `venv_edgetpu/`) for host-side EdgeTPU testing — see `reference_host_coral_testing.md` in user memory if you need to run pycoral locally.
- `setup.sh` installs Linux apt deps + the udev rule from `scripts/99-coral-micro.rules` (needed for non-root `flashtool.py`).
- `error.log` at the repo root is a build artifact and can be ignored.

## Claude project memory is tracked in this repo

`.claude/memory/` holds the persistent cross-session memory (`MEMORY.md` index + per-topic `*.md` files). It is checked in so a fresh clone on a new machine recovers the full memory context.

Claude Code loads memory from `~/.claude/projects/<slug>/memory/`, where `<slug>` is the repo's absolute path with `/` replaced by `-` (so `/home/bogdan/work/coralmicro` becomes `-home-bogdan-work-coralmicro`). That slug is host-specific, so the symlink from `~/.claude/projects/...` into the in-repo `.claude/memory/` is NOT checked in.

**On a fresh clone (or a new machine), run once:**

```bash
bash scripts/setup_claude_memory.sh
```

The script derives the correct slug from `$PWD`, creates `~/.claude/projects/<slug>/memory` as a symlink to `<repo>/.claude/memory`, and is idempotent. After running it, Claude will read/write memory directly into the tracked tree — new memories show up as regular file changes in `git status` and can be committed alongside code.

If `~/.claude/projects/<slug>/memory/` already exists as a real directory (e.g. from a prior session that ran before the symlink was set up), the script refuses to clobber it — merge its contents into `.claude/memory/` manually first, then remove the original and re-run.
