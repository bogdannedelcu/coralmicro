---
name: project_sleep_wake_fast_boot_w27
description: OP-S10-W27 (EXP-s279) -- SNVS deep power-down with RTC / IMU / mic wake and boot complete in 345 ms; root causes, how to test the loader fast path, what is still open (2026-12-04)
metadata:
  type: project
---

OP-S10-W27, EXP-s279 (`experiments/s279_deep_sleep_capture/README.md`), contract in
`ideas/objects_plan/OP-S10-W27_sleep_wake_fast_boot.md`. Build 1854 on 58eb.

`sentai.sys.power_off(wake_s, motion_mg, sound_db, dry)`: 0.03 W at the USB input, cold boot on wake.
`wake_reason()`, `wake_info()`, `boot_stamps()`, `fs_wait()`. Boot complete **181 ms** after loader start
(**263 ms** after the RTC alarm), Edge TPU usable **634 ms** (**716 ms** from alarm, 4-byte 8051 firmware patch
cuts reconnect 613 → 209 ms), SD mounted **739 ms**, `camera.init(1, 30)` **238 ms** (parallel 100 kHz SCCB,
native −6..−8 µs phase, safe-start `genlock_auto=1`), `tpu.load` **50 ms**, `cam0` detect **119 ms**, `cam1` **45 ms**
(total RTC wake → both cameras detected: **1.19 s** sequential / **0.95 s** with camera init overlapped).

Root causes (all firmware): GPIO13 is in the SNVS domain and its enabled pin interrupts restart the PMIC
at once; `ENABLE_TEMP_SENSOR=0` made the wake ignore the alarm (mechanism unknown); loader 1 s USB wait;
SD: 400 ms SDK power-on delay + 100 ms debounce for a switch that is not there; `FX_MAX_SECTOR_CACHE` 8 from
the NAND era + FileX recounting the FAT each mount (now FAT32 clean-shutdown bit); SPI NAND on one line.

**Why:** operator wants a stimulus-driven capture node (sleep, wake on sound / vibration / timer, a few
frames, log to SD, sleep) with boot in the 100-300 ms range.
**How to apply:** the loader fast path has no USB and is NOT exercised by `flashtool --ram`; only a boot
from flash proves a loader change, and WDOG1 (20 s) on that path is the only thing between a mistake and a
hand on the plug (three replugs happened before it existed). Every `power_off` must keep an SRTC alarm
armed. Check `agent/embeded.md` s.14 before committing; commit subjects carry `OP-S10-W27-T{k}`.
The SIM target does not link (28 undefined references, not from W27). Related:
[[feedback_vtaskdelay_pre_scheduler]], [[reference_board_usb_wedge_needs_physical_por]].
