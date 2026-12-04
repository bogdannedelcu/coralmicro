---
name: project_sleep_wake_fast_boot_w27
description: OP-S10-W27 (EXP-s279) -- SNVS deep power-down with RTC / IMU / mic wake and boot complete in 345 ms; root causes, how to test the loader fast path, what is still open (2026-12-04)
metadata:
  type: project
---

OP-S10-W27, EXP-s279 (`experiments/s279_deep_sleep_capture/README.md`), contract in
`ideas/objects_plan/OP-S10-W27_sleep_wake_fast_boot.md`. Build 1832 on 58eb.

`sentai.sys.power_off(wake_s, motion_mg, sound_db, dry)`: 0.03 W at the USB input, cold boot on wake.
`wake_reason()`, `wake_info()`, `boot_stamps()`, `fs_wait()`. Boot complete 298 ms after loader start
(379 ms after the alarm), SD mounted ~455 ms, Edge TPU usable ~1.16 s (~0.79 s is the TPU's own boot).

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
