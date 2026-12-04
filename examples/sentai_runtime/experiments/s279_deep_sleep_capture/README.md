# s279 — sleep between captures (one capture every 10 s), board rev 1.1 unit 58eb, build 1783

**WBS**: `OP-S10-W27` (tasks T1–T9 in `ideas/wbs.md`) · contract and anomaly list: `ideas/objects_plan/OP-S10-W27_sleep_wake_fast_boot.md`

**Started** 2026-12-03 · operator request: put the board to sleep between captures and check on the
FNB48S that power really drops.  No new build: everything through `sentai.sys.peek32/poke32` and the
existing REPL API.  Power log: `../s274_tpu_instruction_loop/power/power_b1782.jsonl` (5 V USB input).

## RESULT (2026-12-03, end of day) — SentAI deep power-down WORKS ✅

`sentai.sys.power_off(wake_s)` (new, `sentai_power.cc`), SentAI build 1797 RAM-loaded on 58eb (rev 1.1):

| call | off power (USB input) | back on USB |
|---|---:|---|
| `power_off(19)` (iter35) | 0.032 W | 19.1 s |
| `power_off(10)` (iter36) | 0.031 W | 10.4 s (SentAI from flash enumerates at 12.1 s) |

Two separate causes, both in our firmware; the hardware of both revisions is fine:

1. **GPIO13 pin interrupts left enabled → immediate POR restart, rails never drop.**  GPIO13 is in the
   SNVS domain.  SentAI 1783 runs with `GPIO13->IMR = 0x109` (IO00 WAKEUP falling, IO03 USER button
   falling, IO08 rising).  With all three masked and the flags cleared before TOP the board stays off
   (iter35/36); with only IO03 masked it restarted at once (iter33), `Reset reason 0x00010001`
   (IPP_RESET_B) in boot.log.  The colleague's app gets away with it because it re-muxes the button
   away from GPIO13 and configures the IMU / mic thresholds, so its WAKEUP line is quiet.
2. **`ENABLE_TEMP_SENSOR` = 0 in `libs/base/main_freertos_m7.cc` (our commit cd0a5114, 2025-10-12)
   → the board powers down but wakes after 40–60 s whatever the alarm says.**  Found by diffing the
   two builds of the same app (clean 6448b25d vs our tree): the only SNVS/ANADIG-domain difference
   was `TMPSNS_Init`.  With it back on, our-tree build wakes at 19.4 s (iter31).  Mechanism not
   understood (the temperature sensor sits in ANADIG).

Reference points: colleague's code, worktree `~/work/coralmicro-lucian-6448` at 6448b25d with only
`wakeup_secs = 19`: rev 1 (42a9) 0.036 W / 19 s (iter26), rev 1.1 (58eb) 0.031 W / 19.5 s (iter27).

**Superseded below:** the "does not stay off" verdict of iter1–3, the hardware suspicion (SYS_EN / R7),
and the "ruled out" list of iter6–12.  Those single-factor tests were run while one of the two causes
above was still present, so they did not exclude anything.  WDOG1, the TPU rail, the M4 image and the
PMIC_ON_REQ pad config were never shown to matter; the M4 test was not conclusive.

Open:
- Not flashed persistently anywhere; 58eb still has 1783 in flash, so after a wake it boots 1783.
  A capture cycle needs the new build in flash.
- Wake is a cold boot: alarm → first USB enumeration ≈ 0.4 s, SentAI on USB ≈ 2 s after the alarm
  (iter36), plus camera / TPU init.  Not yet measured as energy per cycle against the 0.85 W of iter4.
- Idle-power cost of `ENABLE_TEMP_SENSOR=1` not measured (it was switched off to save power).
- Wake on motion / sound (GPIO13 IO00) is now masked on purpose; enabling it needs the IMU and mic
  configured first, as the colleague's app does.
- Test scaffolding left in the tree (uncommitted): `examples/camera_streaming_http` re-enabled with
  `/command/s279_off`, linker override and `wakeup_secs = 19`; `S279_PROBE` boot-stage probes and the
  CMake options `SENTAI_HW_WDOG`, `SENTAI_S279_PWROFF_STAGE` in `sentai_runtime`.

## Wake infrastructure (2026-12-03 evening, builds 1799–1805) — state: PARTLY TESTED (board was stuck; recovered, see update below)

API (`sentai_power.cc`, `bindings/modsentai_sys.c`, `modsentai_hal.cc`):
`sentai.sys.power_off(wake_s=10, motion_mg=0, sound_db=0, dry=0)`, `sentai.sys.wake_reason()`,
`sentai.sys.wake_info()` -> (reason, loader_ms, jump_ms, app_ms, ready_ms, now_ms).
Wake record in SNVS LPGPR0 (needs LPCR.GPR_Z_DIS: LPGPR reads 0 while LPSR.PGD is set).

Measured on 58eb, flashed build 1803 (`wake_*_b1803.json`):

| test | result |
|---|---|
| `power_off(10)` | off 10 s at 0.030 W, `wake_info` = ('rtc', 80, 862, ...): loader starts 80 ms after the alarm, app_main at 862 ms |
| loader USB window | 1.27 s (1799) → 0.28 s (1803): `apps/elf_loader` skips its 1 s wait when LPGPR0 carries the marker |
| `power_off(20, 0, 95)`, quiet room | stays off 20 s, wakes 'rtc' |
| `power_off(25, 300, 95)`, board still | stays off 25 s at 0.03 W, wakes 'rtc' |
| `power_off(40, 300, 0)` (mic NOT in AAD mode) | wakes at once, reason 'unknown' → mic must be in AAD mode whenever the WAKEUP pin is armed (1804 parks it at 95 dB) |

Bugs made and fixed on the way:
- 1800 never woke: two LPCR read-modify-writes in a row dropped LPTA_EN (32 kHz sync).  1802+: every
  LPCR update waits for the read-back, and power_off refuses to power down if the alarm is not armed.
- LPSR.LPTA is 0 after an alarm wake; an alarm wake is recognised by SRTC >= LPTAR.

NOT tested yet: a real motion wake and a real sound wake (operator away), `wake_reason` = 'motion' /
'sound', build 1804/1805 (boot-ok marker = fast boot after every healthy boot, jump/ready timestamps).

**Board state at the end: 58eb is stuck (USB shows the loader, 1fc9:9307, MCU not answering) and
needs a USB replug.**  Sequence: persistent flash of 1804 → flashtool's "reset to flash" → board in
ROM serial downloader (1fc9:013d) instead of the app → RAM load from there reported complete but the
app never came up.  Working explanation (not verified): `ResetToFlash()` was `LPCR |= TOP`, a PMIC
power cycle that only acted as a reset because the floating mic WAKE line woke the PMIC at once;
with the mic left in AAD mode by the previous test the rails partly collapsed first (boot straps on
a PMIC rail, audit F1; SD card, audit F17).  1805 changes `ResetToFlash()` to `NVIC_SystemReset()`;
untested.  Whether the 1804 image in flash is good is unknown until the board is power-cycled.

### Update after the replug (builds 1804–1807, 58eb) — board recovered, 1807 in flash

- The 1804 image in flash was good (booted after the replug); the stuck state was the reset path.
- `ResetToFlash()` = `NVIC_SystemReset()` (libs/base/reset.cc): persistent flashes of 1806 and 1807
  both ended with the application running.
- Fast boot after every healthy boot (boot-ok marker in LPGPR0): loader on USB 0.28–0.31 s after
  `sentai.sys.reset()` too.
- Bisection probes (`S279_PROBE`, `SENTAI_S279_PWROFF_STAGE`) removed; one of them carried a 3 s
  delay that showed up as "boot complete at 5.5 s" on 1806.
- Boot timeline, build 1807, `wake_info()` (ms, `boot_times_b1807.log`, `wake_rtc10_b1807.json`):

| stage | after `power_off(10)` (ref = alarm) | after `sys.reset()` (ref = loader start) |
|---|---:|---:|
| loader starts | 80 | 0 |
| loader jumps into the app | 630 | 550 |
| app_main entered | 862 | 783 |
| boot complete | 2756 | 2405 |

  Of the ~1.9 s (wake) / ~1.6 s (reset) between app_main and boot complete, boot.log accounts for
  SD init 822 ms + mount 223 ms; the rest is not broken down yet.  Off power 0.03 W.

### Boot under one second: SD mount in parallel and three fixes in the card path (builds 1809–1815)

Profile with SRTC stamps (`sentai.sys.boot_stamps()`, `boot_profile.py`, `cleanbit_test.py`).  On 1809
the SD mount was 1579 ms of the 1652 ms between app_main and boot complete; everything else 73 ms.
(The tick clock under-counts while the SD host is busy: boot.log said 1.05 s.  The mount is now timed
with GPT1 microseconds.)

| change | effect |
|---|---|
| SD mount + card-dependent boot steps in their own task (`fs_boot`); main.py waits (`sentai_fs_boot_wait`) | boot complete 2435 → 815 ms after loader start, 894 ms after the alarm |
| `powerOnDelayMS` 5 instead of the SDK default 400 ms (supply is already on 30 ms earlier) | SD init ~770 → 371 ms |
| `cdDebounce_ms` 0 instead of 100: there is no card-detect switch, detect always returns true | SD init 371 → 101 ms (warm), 362 ms after a real power-down |
| `FX_MAX_SECTOR_CACHE` 8 → 256 (8 was sized for the old 2 KB-sector NAND backend = 4 KB reads on SD) | FileX fault-tolerant enable 1174 → 476..650 ms |
| FAT32 clean-shutdown bit (FAT[1] bit 27) + FSINFO trusted when clean; `third_party/modified/filex/fx_fault_tolerant_enable.c` skips the full FAT recount in that case | fault-tolerant enable 2.3 ms after a clean dismount |

Why the recount existed: with the fault-tolerant module FileX re-reads the whole first FAT (7.8 MB on
the 64 GB card) at every mount to recompute the free-cluster count, because FSINFO is only written at
flush/close.  The count only feeds free-space reporting and the disk-full decision; file integrity
comes from the journal.  Now: clean dismount (`FxUserUnmountClean`, called by `power_off` and
`sys.reset`) sets the bit; the mount clears it; a session that ends without it gets the recount.

Measured on 1815 (58eb):

| case | clean bit | FAT recount | SD mounted |
|---|---|---|---:|
| `sys.reset()` | 1 | skipped | 893 ms after loader start |
| abrupt reset (AIRCR, no dismount) | 0 | done, 642 ms | 1529 ms |
| wake from `power_off(10)` | 1 | skipped | 1238 ms after the alarm (SD init 362 ms after power-up) |

A file written before each reset read back correctly in all three cases.  `power_off` did not sync
the card before these builds; it now flushes the boot log and dismounts cleanly.

Still to look at: the loader (550 ms) and main() before app_main (233 ms); the 362 ms cold SD init
(not broken down: card-internal power-up vs our delays); the real motion and sound wake tests.

### Where the remaining boot time goes (build 1817, `boot_timeline.py`, ms after loader start)

| at | step | what |
|---:|---:|---|
| 9 | 9 | loader: LittleFS (NAND) mounted |
| 61 | 52 | loader: USB init (fixed `SDK_DelayAtLeastUs(50000)` in `UsbDeviceTask::Init`) + 2 ms timer |
| 521 | **460** | loader: `/default.elf` (1.4 MB) read from LittleFS on NAND = ~3 MB/s |
| 551 | 30 | loader: ELF segments copied |
| 667 | 115 | main(): `BOARD_InitHardware` (clocks, SEMC, memset of the 17.2 MB `.sdram_bss`) |
| 686 | 19 | main(): LittleFS mounted again |
| 742 | 56 | main(): USB device + host (same 50 ms delay) |
| 782 | 40 | main(): I2C, camera / PMIC task init |
| 815 | 32 | app_main to boot complete (IMU probe 30 ms) |
| 892 | 77 | SD mounted (own task) |

Not yet examined: the FlexSPI NAND read mode / clock behind the 3 MB/s, how the 115 ms of
`BOARD_InitHardware` splits, and what the 40 ms before the scheduler does.

### Boot complete at 407 ms (build 1824, `boot_timeline_b1824.log`, ms after loader start)

| at | step | what | was (1817) |
|---:|---:|---|---:|
| 2 | 2 | loader: LittleFS mounted | 9 |
| 4 | 2 | loader: no USB on a fast boot | 52 |
| 161 | 157 | loader: ELF read, NAND on four data lines (self-tested against the single-line read) | 460 |
| 194 | 33 | loader: ELF segments copied | 30 |
| 310 | 115 | main(): BOARD_InitHardware = clocks 34 + zeroing 17.2 MB of `.sdram_bss` 79 | 115 |
| 323 | 13 | main(): LittleFS mounted again | 19 |
| 330 | 7 | main(): USB device + host (5 ms delay instead of 50) | 56 |
| 375 | 45 | main(): I2C, camera / PMIC task init, scheduler start | 40 |
| 407 | 32 | app_main to boot complete (IMU probe 30) | 32 |
| 485 | 78 | SD mounted (own task) | 77 |

What is in the zeroed 16.5 MB (nm): `s_buf` 4.0 MB, `tensor_arena` 2.0, `g_draw_rgb` 1.17, MicroPython
`gc_heap` 1.0, `g_resp_buf` 1.0, `g_post_buf` 1.0, `s_jpeg_rgb_buf` 0.88, `s_buf_tpu_rgb` 0.88, ... 246
symbols.  Most are scratch buffers; none has been moved out of the zeroed region yet.

Not done: FlexSPI1 clock still 24 MHz (JEDEC ID of the NAND not read); the build is `-Os
-fno-builtin` with newlib-nano, so memcpy/memset are the small byte-loop versions (segment copy
1.4 MB in 33 ms, zeroing 218 MB/s); clocks are initialised twice (loader and application).
Safety: the fast-boot path has no USB; WDOG1 (20 s) is armed there, and it did bring the board back
on its own in the one case it was needed (1823).

### Builds 1825–1827: scratch buffers out of the zeroed region, Edge TPU bring-up timeline

- `.sdram_noinit`: 11.6 MB of scratch buffers no longer cleared at boot (`.sdram_bss` 17.2 → 5.6 MB,
  zeroing 79 → 26 ms).  Boot complete 407 → **345 ms** after loader start, 426 ms after the alarm on a
  wake from `power_off(10)`.
- SD card bus, read on the board: 49.5 MHz, 4 bit, "SDR25 high-speed" (≤ 25 MB/s).  UHS-I is disabled in
  `sdcard.cc` (`ioVoltage = nullptr`); the board has the `SD1_VSELECT` I/O-rail switch.  Not tried.
- Model load, TPU already up: `tpu.load()` of the 951 KB c2f_thick_yuv420 = 115 ms (card read not
  separated from the interpreter build), first invoke 45 ms, next 22 ms.
- Edge TPU bring-up (`tpu_timeline.py`, `g_tpu_boot_ticks`), ms after loader start, build 1826:

| at | step | stage |
|---:|---:|---|
| 346 | | OpenDevice entered (right after boot complete) |
| 360 | 14 | rail on, PGOOD, reset released |
| 651 | 291 | DFU device attached |
| 675 | 24 | firmware download |
| 698 | 23 | read-back verify |
| 1463 | 765 | runtime device attached |
| 1565 | 102 | OpenDevice noticed (it polled every 100 ms) → 1 ms on build 1827 (2 ms poll) |
| 1570 | 4 | driver initialised |

  TPU usable at 1465 ms on 1827.  Known fixed delay inside the two attach phases:
  `USB_HOST_EHCI_PORT_CONNECT_DEBOUNCE_DELAY` = 101 ms per attach (SDK `usb_host_ehci.h`).  How the
  291 ms and the 765 ms split between the TPU itself and the host stack is not measured yet.

### Edge TPU bring-up: where the time is, and 1465 → 1201 ms (builds 1830–1831, OP-S10-W27-T5)

Host port state (`USB_OTG2 PORTSC1.CCS`) sampled every 2 ms in the OpenDevice wait loop (the loop is
starved while the EHCI debounce busy-waits, so "connect" and "attached" land together; the host share
is the known 101 ms debounce + 11 ms port reset):

| phase | 1830 | who |
|---|---:|---|
| reset released → TPU ROM on the bus | ~175 ms | Edge TPU |
| debounce + reset + enumeration (DFU device) | ~115 ms | host stack |
| firmware download / read-back verify | 23 / 22 ms | ours |
| TPU detaches after DFU | 57 ms | Edge TPU |
| TPU firmware boots and reconnects | ~590–613 ms | Edge TPU |
| debounce + reset + enumeration (runtime device) | ~115 ms | host stack |

Changes on 1831: rail on right after `GpioInit` in `main()` and reset released after the USB stacks are
up (`sentai_early_tpu_power`, weak hook, no waiting); EHCI connect debounce 101 → 10 ms (SDK patch
0011 + `usb_host_config.h`).  TPU usable 1465 → **1201 ms** after loader start; `tpu.load` + invoke
(44 / 22 ms) unchanged.  The read-back verify is kept.  About 790 ms is the TPU's own boot.

The two modified vendor copies became patches (rule 6.2): `patches/coralmicro-rt1176-sdk/0010` (NAND
quad read), `0011` (debounce), `patches/filex/0001` (clean-volume FSINFO).  `apply_sdk_patches.sh`
reports `0001-ov5640-vga-30fps-pclkperiod.patch` as "does not apply cleanly"; that patch touches a file
none of these do, so the failure predates them.  Not investigated.

### Boot complete at 298 ms: NAND clock 24 → 50 MHz (build 1832, OP-S10-W27-T6)

`BOARD_NandSelectClock()`: FlexSPI1 root from OSC_RC_48M/2 (24 MHz) to OSC_RC_400M/8 (50 MHz, inside
the 60 MHz limit of the internally looped-back sample clock), kept only if page 0 reads back identical
to the 24 MHz single-line reference three times in a row.  Passed on 58eb.

`boot_timeline_b1832.log`, ms after loader start: ELF read done 118 (115 ms, was 157: the per-page
command / wait / ECC overhead now outweighs the transfer), jump 151, BOARD_InitHardware done 214,
app_main 265, **boot complete 298**, SD mounted 455, Edge TPU usable 1157.  After `power_off(10)`:
boot complete 379 ms after the alarm.

Still in the 298 ms: ELF read 115, segment copy 33, clocks 34, `.sdram_bss` zeroing 26, LittleFS 12,
USB 6, I2C / task init before the scheduler 33, IMU probe 29.

### Build 1854: 181 ms boot, 634 ms Edge TPU, 238 ms dual-camera init, field robustness (OP-S10-W27-T5/T6/T7)

Four coordinated improvements verified on persistent flash on 58eb (`boot_timeline_b1854_reset.log`,
`tpu_timeline.log`, real `sentai.sys.power_off(5)` RTC wake):

1. **Edge TPU 8051 firmware 4-byte patch (`libs/tpu/apex_latest_single_ep_bin.c`, `edgetpu_dfu_task.cc`)**:
   - Disassembled the Keil C51 8051 binary (`review_tpu_boot_agent.md`); `single_ep` (10,783 B) and
     `multi_ep` (12,117 B) share identical boot code including a 300,000-iteration busy-wait loop
     at `0x24CC` (`~1.40 ms / 1,000 iters`). Patched loop limit `0x000493E0` (300,000) → `0x00002710`
     (10,000) preserving ~14 ms USB soft-disconnect pulse.
   - Reconnect after DFU detach: **613 ms → 209 ms (−404 ms)**. Fixed post-DFU `kStatus_USB_TransferFailed`
     (11) race when `class_handle() == nullptr` and reset DFU state cleanly on all transitions.
   - Edge TPU usable: **1157 ms → 634 ms** after loader start (**716 ms** from RTC alarm).
2. **Remaining MCU boot cuts (`OP-S10-W27-T6`)**:
   - `libs/base/i2c.cc`: `CLOCK_GetFreqFromObs()` (~31.25 ms hardware frequency counter) → `CLOCK_GetRootClockFreq()` (**−32 ms**).
   - `libs/nxp/rt1176-sdk/board_hardware.c` + `apps/elf_loader/elf_loader.cc`: 64-bit unrolled copy/zero
     for ELF `PT_LOAD` segments (`33 ms → 1 ms`) and `.sdram_bss` (`26 ms → ~3 ms`).
   - `libs/nxp/rt1176-sdk/clock_config.c`: skip redundant 24 MHz drop + 5× PLL re-lock when `elf_loader`
     already locked all 5 PLLs at target (**−34 ms**; `BOARD_InitHardware` 85 → **27 ms**).
   - `examples/sentai_runtime/sentai_runtime.cc`: moved `sentai_imu_init()` (~29 ms) into `fs_boot`.
   - `apps/elf_loader/elf_loader.cc` + `libs/base/gpio.cc`: early TPU rail-on on `fast_boot` with HIGH preservation in `GpioInit()`.
   - **Boot complete: 298 ms → 181 ms** after loader start (**263 ms** after RTC alarm).
3. **Dual-camera init optimization (`libs/camera/camera.cc`, `sentai_runtime.cc`, `libs/pmic/pmic.cc`)**:
   - Removed blocking 1,000 ms `sensor_fps` delay and dead 100 ms `0x3008` read loop in `HandleEnableRequest`.
   - Parallelized `PwrDn`/`Reset` for both OV5640 sensors (`84 → 22 ms`) and silenced per-register `printf` on success in `WriteToCam`.
   - Parallelized `CameraTask::Write()` across independent `LPI2C1` and `LPI2C6` buses at rock-solid 100 kHz
     (bounded 50 ms waits): halves `OV5640_Init` SCCB time and aligns `0x3008=0x02` start edges to **−6..−8 µs**
     native phase (0 genlock steps needed).
   - Set default `g_cam_genlock_auto = 1` with safe-start `dirty_consecutive_n = 1` / `ratio_unit = 2`
     (zero corrupted frames from frame 0; background phase monitor auto-promotes to 1:1 full-rate on first flips).
   - Fixed `PmicTask::HandleRailRequest()` / `Write()` to template from immutable NVM (`reg - 0x200`) with
     2 ms settle + 1 retry on dummy-read mismatch, and dump PMIC LDO1..4 status when a sensor fails to answer.
   - **`sentai.camera.init(1, 30)` (both cameras + 218 colour regs): ~1,500–5,000 ms → 238 ms.**
4. **Field-robustness audit fixes (`review_boot_path_agent.md`: C1–C6, M1–M2, M7, M10)**:
   - **C1**: No auto-format in `LfsInit()`; 3× mount retry with 24 MHz 1-bit `BOARD_NandFallbackSafe()`, non-fatal `SERR_FS_MOUNT_FAIL` (`0x0722`).
   - **C2**: Full ELF32 header/bounds/RAM-range validation before suspending USB; fault/OOM/stack-overflow reset handlers in `elf_loader`.
   - **C3 / M10**: Bounded SRTC rollover-safe read (`srtc_now_s_checked`), 24 h max explicit sleep, post-write `LPTAR` verification, pre-TOP wake-pending check, bounded LP-domain `LPGPR0` sync.
   - **C4**: Arm WDOG1 (20 s) before `BOARD_InitHardware` on flash boots (refreshed in `elfloader_recv`); remove 3 s delay and call `WDOG_Refresh` right after `WDOG_Init` in `CombinedWatchdogTask`; check `xTaskCreate`.
   - **C5**: Shrink `elf_loader` `HEAP_SIZE` 16 → 13 MB (eliminates 2 MB overlap with `sentai_runtime` `m_sdram`); quiesce USB/SysTick/GPT2/NVIC, clean/disable D-Cache & I-Cache, switch PSP → MSP before jumping.
   - **C6**: Retry `BOARD_InitSEMC()` 3× then reset on failure; SDK patches `0012-sd-polling-busy-bound.patch` and `0013-flexspi-nand-wait-busy-timeout.patch`.
   - **M1 / M2**: SDRAM refresh 64 → 32 ms (>85 °C spec); FlexSPI1 NAND fast clock moved from uncalibrated `OSC_RC_400M/8` to crystal-locked `SYS_PLL3/10 = 48.0 MHz`.

**Live RTC deep-sleep wake (`sentai.sys.power_off(5)`) → dual-camera detection (`c2f_thick`, 951 KB from SD) on build #1854:**
- RTC alarm → `elf_loader` **82 ms** → jump **197 ms** → **`BOOT COMPLETE` 263 ms** → TPU usable **716 ms** → SD mounted **739 ms**.
- `camera.init(1, 30)` **238 ms** → `tpu.load` **50 ms** → `cam0` capture+invoke+detect **119 ms** → `cam1` switch+capture+invoke+detect **45 ms**.
- Total from RTC alarm to both cameras detected: **1.19 s sequential** (or **0.95 s** when `camera.init` overlaps TPU DFU).

## iter1–3: SNVS deep power-down (L3) — did not stay off (cause found later, see RESULT)

Same register sequence as `examples/camera_streaming_http` `shutdown_system()`: SRTC on, LPTAR = now+N,
LPTA_EN + LPWUI_EN, then LPCR |= DP_EN | TOP (`dpd_once.py`).

| iter | change | result |
|---|---|---|
| 1 | alarm +20 s | USB gone 0.6 s after TOP, **back after 1.9 s**, REPL at 5.4 s; power 1.71 → 0.81 W, never near 0 |
| 2 | + clear LPSR LPTA/PGD (W1C) | PGD stays set; same 2 s restart |
| 3 | + LPPGDR key 0x41736166 → PGD cleared (LPSR 0x40000000) | same 2 s restart |

- PMIC_ON_REQ pad is in ALT0 (SNVS function, mux 0x40C94004 = 0); SNVS state survives (LPCR 0x2B after
  the restart) → only the SoC reset, the SNVS domain did not.
- The 0.81 W during the "off" window is the boot power: the PMIC rails most likely never dropped.
- Not a pending wake flag (iter3).  Likely hardware: MCP16701 SYS_EN (R6/R7 100 k to 1V8_INT, R9 1 M)
  or the PMIC's response to SYS_EN low → question for the electronics colleague (audit §3, "L3").
- Flash boot after the reset works on 58eb (build 1783 came back each time).

## iter6–12: board rev 1 (unit 42a9) — the vendor firmware powers down, SentAI does not

| iter | firmware | what | result |
|---|---|---|---|
| 6 | vendor `camera_streaming_http` (flash) | `GET /command/shutdown` | **1.05 W → 0.035 W** for ~49 s, SRTC wake, 1.05 W again ~3 s later ✅ |
| 7 | SentAI 1783 (`--ram`) | `dpd_once.py`, same as 58eb | reset after ~0.3 s, no power drop (min 0.50 W) ❌ |
| 8, 9 | SentAI 1783 | + GPIO_SNVS_00 muxed to TAMPER0 (vendor) | **the mux write itself resets the board** (script never reached TOP) |
| 10 | SentAI 1783 | + PMIC_ON_REQ mux 0 / pad 0x00 (vendor boot) | same reset ❌ |
| 11 | SentAI **1789**, `-DSENTAI_HW_WDOG=OFF` | `sentai.sys.power_off(30)` (new, C, IRQs masked) | same reset ❌ → WDOG1 is not the cause |
| 12 | SentAI 1789 | + Edge TPU rail off first (GPIO8.24/25) | same reset ❌ → TPU back-powering is not the cause |

**Interim conclusion (kept as log; see RESULT for the causes): the 58eb failure is firmware (SentAI), not the rev 1.1 hardware.**  Same register sequence,
same board: vendor firmware → off at 35 mW, SentAI → immediate SoC reset with no rail drop.
Ruled out: pending LP flags (PGD/LPTA), PMIC_ON_REQ pad config, WDOG1, TPU rail, REPL timing,
SNVS security config (HPSVCR/LPSVCR/LPTDCR all 0), PMIC rail writes (SentAI does none at boot),
M4 (not started at boot), WAKEUP pin (high while running).
Open lead: under SentAI, muxing GPIO_SNVS_00 to TAMPER0 resets the chip — the same symptom as TOP.

Firmware added (uncommitted): `sentai_power.cc` + `sentai.sys.power_off(wake_s)`, CMake option
`SENTAI_HW_WDOG` (default ON; `build/` was rebuilt ON = build 1790).

## iter4: low-power run between captures (L2) — WORKS ✅  (`l2_cycle.py`, `l2_iter4.json`)

| state | W |
|---|---:|
| A0 boot idle (TPU enumerated, no camera) | 0.726 |
| A1 both cameras 30 fps + model loaded ("always ready") | 1.452 |
| A2 both sensors in OV5640 standby (0x3008 bit 6) | 0.773 |
| A3 + Edge TPU rail off (GPIO8.25 TPU_POW_EN = 0, GPIO8.24 RESET = 0) | **0.675** |
| **1 capture / 10 s, 6 cycles** (wake sensor, `tpu.recover()`, to_tensor, invoke, detect, JPEG to SD, back to A3) | **0.852** |

- Per cycle: `tpu.recover()` 1.84 s (rail on + USB enumerate + model reload), capture+invoke+detect+JPEG
  1.20 s, awake 4.5 s in total (includes REPL round trips from the host), 0/6 failures.
- Cycle profile (0.5 s bins): ~1.18 W while awake, 0.68 W asleep.
- vs always ready (A1): **−41 %**.  Floor 0.675 W = M7 at full clock + SDRAM + USB device + rails:
  the TPU (~0.10 W idle) and the sensors (~0.68 W for two at 30 fps) are already gone.
- First frame after standby is dark (AEC not settled after 0.25 s) → keep ~0.5–1 s or freeze the
  exposure before standby.

## Next (not done)
1. Lower the floor: M7 clock down / GPC WAIT-STOP between captures, SDRAM self-refresh, USB device
   off when not tethered → needs firmware (`sentai.sys.sleep("l2", s)`), timer wake from GPT/SNVS.
2. Cut wake time: on-board loop instead of host REPL round trips; TPU reload 1.8 s dominates.
3. L3 (true off, mW) only after the PMIC/SYS_EN question is answered on hardware.
