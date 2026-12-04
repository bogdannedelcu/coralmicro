# Independent Boot Path Review — SentAI Firmware (i.MX RT1176, Rev 1.1)

- **Repository**: `/home/bogdan/work/coralmicro`
- **Branch / Commit**: `integration/from-180bbb5f` (HEAD `febf4557`, build 1832)
- **Target Hardware**: NXP i.MX RT1176 (Cortex-M7 @ 792 MHz, 64 MB SDRAM, SPI NAND on FlexSPI1, microSD on USDHC1, Edge TPU on USB_OTG2 EHCI, USB CDC/NCM/MSC on USB_OTG1)
- **Operational Envelope**: Unattended outdoor, harsh weather (wide temperature range, condensation/thermal cycling, vibration, brown-outs, battery power), stimulus-driven SNVS deep power-down / wake-capture-log-sleep node.
- **Review Standard**: NASA/JPL Power-of-Ten, ISO 26262 / DO-178C defensive mindset, binding project rules (`CLAUDE.md`, `examples/sentai_runtime/agent/embeded.md`, `.claude/agents/embeded-reviewer.md`).
- **Scope**: Read-only static audit of the complete execution path from reset vector through `elf_loader`, `real_main` / `BOARD_InitHardware` / drivers, `sentai_runtime` (`app_main`, watchdog, recovery, power-off/wake, storage/FileX, MicroPython `main.py` gate), linker scripts, and SDK patches.
- **Known Open Items Respected**: Items W27-A1..A11 in `OP-S10-W27_sleep_wake_fast_boot.md`, SIM target link failure, `apply_sdk_patches.sh` patch 0001 warning, and untested motion/sound wake are not re-reported as discoveries; deeper unaddressed implications (notably around W27-A9) are called out explicitly.

---

## Executive Summary & Field Risk Posture

The codebase shows substantial maturity in several areas — particularly the SD/FileX safe-mode philosophy, DTCM crash-text preservation, `BootPersist` dual-magic storage-mode loop breaker, and the `sentai_power.cc` pre-teardown refusal checks. However, for **long-term unattended outdoor deployment with zero physical access**, the current boot path contains **6 CRITICAL** and **11 MAJOR** defects that can permanently brick a board, corrupt the sole application image, leave the node in a multi-day sleep coma, or lock it awake until battery exhaustion.

The highest-impact field risks are:
1. **Single-glitch permanent brick of `/default.elf` (`C1`)**: `LfsInit()` still unconditionally calls `lfs_format()` on *any* `lfs_mount()` error — the exact anti-pattern already fixed on the microSD/FileX partition. One cold-temp or brown-out SPI NAND read error wipes the only copy of `sentai_runtime`.
2. **Corrupt ELF / OOM / fault permanent brick in `elf_loader` (`C2`)**: Zero integrity check (no CRC/hash), unvalidated ELF headers, `assert()` compiled active in Release (`-DNDEBUG` missing) *after* USB suspension and *without* WDOG1 on normal boot, plus default `while (1) {}` fault/malloc hooks.
3. **36.4-hour / multi-year deep-sleep coma (`C3`)**: `srtc_now_s()` performs a single unsynchronized read across `LPSRTCMR`/`LPSRTCLR` instead of NXP's required consecutive-identical-read loop; a rollover or CDC glitch arms `LPTAR` far in the future and passes the post-arm check.
4. **Watchdog coverage holes & blind kicking (`C4`)**: Normal boot runs with **no WDOG1** until 3 s *after* `app_main` spawns `CombinedWatchdogTask`; `BOARD_InitHardware` is unprotected on *all* paths; `WDOG_Init` on fast boot omits `WDOG_Refresh`; and `CombinedWatchdogTask` kicks unconditionally even when `main.py`, SD, or TPU are permanently wedged.
5. **Architectural violation at the `elf_loader` → `sentai_runtime` handoff (`C5`)**: `sentai_runtime` boots on `elf_loader`'s SDRAM PSP (`CONTROL.SPSEL=1`) right through `SEMC_Init` (`BR[0]=0`, `MCR=SWRST`), with no D-Cache clean / I-Cache invalidate, live USB/GPT IRQs across `memcpy` and `cpsie i`, and a 2 MB linker overlap between loader `m_heap` and app `m_sdram`.
6. **True infinite loop in `SD_PollingCardStatusBusy()` (`C6`)**: When DAT0 is high (card bounce/dropout under vibration) and `SD_SendCardStatus` fails, `statusTimeoutUs` is never decremented — locking `card->lock` and `g_fx_mutex` forever and defeating `reap_stuck_mount`.

Findings below are ordered by **Severity (`CRITICAL` → `MAJOR` → `MINOR`)**, and within each severity by **cheapest fix first**.

---

## Summary Table

| ID | Severity | Area | Short Title | Fix Cost | Tag |
|---|---|---|---|---|---|
| C1 | CRITICAL | System NAND / LFS | `LfsInit()` unconditionally formats NAND (wipes `/default.elf`) on any mount error | ~15 LOC | VERIFIED |
| C3 | CRITICAL | Deep Sleep / SRTC | Unsynchronized single-read `srtc_now_s()` + unbounded `wake_s` + teardown overrun race | ~25 LOC | VERIFIED |
| C2 | CRITICAL | Bootloader | No ELF integrity/bounds check, active `assert()` post-USB-suspend, `while(1)` fault/OOM hooks | ~60 LOC | VERIFIED |
| C4 | CRITICAL | Watchdog | Normal boot & `BOARD_InitHardware` unprotected; missing `WDOG_Refresh`; blind kick; unchecked `xTaskCreate` | ~70 LOC | VERIFIED |
| C5 | CRITICAL | Loader Handoff | SDRAM PSP across `SEMC_Init`; no cache maint; live USB/GPT IRQs; 2 MB heap/SDRAM overlap | ~80 LOC | VERIFIED |
| C6 | CRITICAL | Storage / Drivers | Infinite loop in `SD_PollingCardStatusBusy()`; unbounded NAND/SEMC/PLL loops; ignored `BOARD_InitSEMC` fail | ~90 LOC | VERIFIED |
| M2 | MAJOR | Thermal / SDRAM | SDRAM refresh fixed at 64 ms (requires 32 ms above +85 °C) | 1 LOC | VERIFIED |
| M4 | MAJOR | Boot Ordering | `Main()` reads `/tpu_mode` before async `fs_boot` mounts SD; `mark_boot_ok()` runs pre-`fs_boot` | ~10 LOC | VERIFIED |
| M3 | MAJOR | Recovery Mode | Recovery mode loses crash logs, stalls REPL 25 s, and opens Edge TPU | ~15 LOC | VERIFIED |
| M6 | MAJOR | MicroPython Boot | Unbounded `m_new` outside NLR + unsynced `.boot_pending` defeated by brown-out | ~15 LOC | VERIFIED |
| M9 | MAJOR | Timebase | `TimerMicros()` non-atomic 64-bit rollover race + uncalibrated RC clock | ~15 LOC | VERIFIED |
| M1 | MAJOR | Thermal / NAND | FlexSPI1 50 MHz from uncalibrated gated `OSC_RC_400M`; one-shot self-test; PD on CS#/WP#/HOLD# | ~25 LOC | VERIFIED / INFERENCE |
| M5 | MAJOR | Diagnostics | `BootLogPersist` clobbered by new boot's `printf` before/during async `boot_log_fs_init()` | ~25 LOC | VERIFIED |
| M10 | MAJOR | Bit-Flip Hardening | `SRC_GPR1`, `SRC_GPR2..8`, and `SNVS->LPGPR[0]` lack CRC/complement & LP-domain sync | ~30 LOC | VERIFIED |
| M11 | MAJOR | SD Card Bring-Up | `SDCard::InitBounded()` permanently leaks worker & locks out retries on timeout; cold power-on margin | ~35 LOC | VERIFIED / INFERENCE |
| M7 | MAJOR | Edge TPU / USB | DFU stale offset on retry, unchecked `malloc` & leak, `NotifyConnected` on error, null `host_handle_` spin, 10 ms debounce | ~45 LOC | VERIFIED |
| M8 | MAJOR | I2C Buses | No 9-clock SCL bus recovery on I2C1/5/6; unchecked `LPI2C_RTOS_Init`; `portMAX_DELAY` transfer | ~50 LOC | VERIFIED |
| m1 | MINOR | Edge TPU | Precedence bug masks `USB_HostRemoveDevice` error status | 1 LOC | VERIFIED |
| m3 | MINOR | NAND Driver | `memset(handle, 0, sizeof(handle))` zeroes 4 bytes instead of `sizeof(*handle)` | 1 LOC | VERIFIED |
| m5 | MINOR | Early Init | `BOARD_INIT_TICK(0)` reads `SNVS->LPSRTCLR` before `CLOCK_EnableClock(kCLOCK_Snvs)` | 1 LOC | VERIFIED |
| m2 | MINOR | Edge TPU USB | `controlTransferStatus` set to `BUSY` instead of `READY` on completion/error | 2 LOC | VERIFIED |
| m9 | MINOR | SD DMA | `dma_safe()` checks 32 B alignment only, not non-DMA TCM address range | 2 LOC | VERIFIED |
| m4 | MINOR | Button ISR | Unchecked `xTaskCreate` for `s_btn_task` -> null-handle `vTaskNotifyGiveFromISR` | 3 LOC | VERIFIED |
| m6 | MINOR | USB Device | `UsbDeviceTask::AddDevice()` has no bounds check against `composite_descriptor_` | 3 LOC | VERIFIED |
| m8 | MINOR | FAT32 Clean Bit | `fat32_clean_bit()` silently ignores FAT2 write failure | 3 LOC | VERIFIED |
| m7 | MINOR | SD Clocks | `BOARD_USDHC1ClockConfiguration()` re-runs `CLOCK_InitSysPll2`/`InitPfd` post-scheduler unlocked | 5 LOC | VERIFIED |
| m10 | MINOR | Console Logging | `ConsoleM7::Write()` does unchecked `new uint8_t[size]` on every `printf` | ~40 LOC | VERIFIED |

---

## CRITICAL Findings

### C1. `LfsInit()` unconditionally formats the system SPI NAND (destroying `/default.elf`) on any `lfs_mount()` error
- **Severity**: CRITICAL
- **Location**: `libs/base/filesystem.cc:142-156` (called by `apps/elf_loader/elf_loader.cc:332` and `libs/base/main_freertos_m7.cc:429`)
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: High over multi-month outdoor deployment)**:
  On every boot, both `elf_loader` and `sentai_runtime` call `LfsInit()`. If `lfs_mount()` returns *any* negative error — a single transient SPI NAND read/ECC glitch, a temperature-induced timing error on the newly enabled 50 MHz quad read (`M1`), a brown-out during wake, or an unseated clock — `LfsInit()` immediately executes `lfs_format(&g_lfs, &g_lfs_config)`. That erases the system LittleFS partition, permanently deleting `/default.elf` (the only application binary; there is no A/B fallback). On the next boot, `elf_loader` finds no `/default.elf` and sits suspended in USB loader mode forever until a human physically connects a host PC and reflashes it. This directly violates `embeded.md` §10 and `agent.md` §15 (FS-2), which already banned auto-format on the microSD partition (`fx_user_fs.cc:588-597`) but left system NAND unprotected.
- **Evidence**:
  ```cpp
  // libs/base/filesystem.cc:142-156
  int ret = lfs_mount(&g_lfs, &g_lfs_config);
  if (ret < 0) {
    // No filesystem detected, go ahead and format.
    ret = lfs_format(&g_lfs, &g_lfs_config);
    if (ret < 0) {
      return false;
    }
    ret = lfs_mount(&g_lfs, &g_lfs_config);
    if (ret < 0) {
      return false;
    }
  }
  ```
- **Concrete Fix**:
  1. Remove the automatic `lfs_format()` on `lfs_mount() < 0` in `LfsInit()`. Format ONLY when `force_format == true` (explicit `flashtool` / operator action).
  2. On `lfs_mount() < 0`: immediately downgrade FlexSPI1 to safe 24 MHz single-line mode (`Nand_Flash_Set_Quad_Read(false)` + `24 MHz` root clock), reset FlexSPI1, and retry `lfs_mount()` up to 3 times with short delays.
  3. In `elf_loader.cc`, if `LfsInit()` still fails on fast boot, reset into normal boot (with WDOG1 active so a transient glitch can still recover on next reboot) instead of formatting; in `main_freertos_m7.cc:429`, replace `CHECK(coralmicro::LfsInit())` with a logged degraded flag (`sentai_runtime` does not require system NAND once loaded into RAM).
  4. Longer-term anti-brick: store a backup `/fallback.elf` (or A/B slot) on NAND so an unrecoverable ECC block in `/default.elf` still boots a known-good image.

---

### C3. Unsynchronized single-read `srtc_now_s()` can arm a corrupt future `LPTAR` (36.4 h+ deep-sleep coma); unbounded `wake_s` and teardown-overrun alarm race
- **Severity**: CRITICAL
- **Location**: `examples/sentai_runtime/sentai_power.cc:56, 79, 154-161, 189-194, 213-229` (contrast with NXP SDK `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_snvs_lp.c:349-363`)
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Medium-High over thousands of sleep cycles)**:
  1. **Torn/glitched SRTC read**: `LPSRTCMR` and `LPSRTCLR` live in the asynchronous 32.768 kHz LP clock domain. Reading them once across the IPG/32 kHz CDC boundary without NXP's consecutive-identical-read loop can capture a mid-increment value or a 32-bit rollover mismatch between `MR` and `LR` (every 2^17 s = 36.4 hours). If `LPSRTCMR` has incremented before `LPSRTCLR` wraps to 0, `srtc_now_s()` returns `now + 131072 s` (+36.4 hours). `arm_alarm()` writes `LPTAR = srtc_now_s() + after_s`; the verification at line 160 (`SNVS->LPTAR > srtc_now_s()`) then reads the true `now`, sees `LPTAR > now` (**passes!**), and `sentai_power_off()` cuts the rails. The board stays dead for 36.4 hours (or years on a CDC bit-skew glitch).
  2. **Unbounded `wake_s`**: `kMaxSleepS` (3600 s) is enforced only when `wake_s == 0`. A caller bug (e.g. `main.py` passing milliseconds instead of seconds, or an integer underflow) arms `LPTAR` months or years ahead with zero guard.
  3. **Teardown-overrun alarm race**: `arm_alarm(alarm_s)` runs at line 193 *before* `sentai_detection_stop()`, `sentai_fs_prepare_poweroff()` (which waits on `g_fx_mutex` up to 2 s and flushes/unmounts SD — easily >2 s on a slow/cold card), and `vTaskDelay(300)` (line 217). If `wake_s` is short (e.g. 2–5 s) and teardown exceeds `alarm_s`, SRTC passes `LPTAR` *before* `LPWUI_EN` is set (`quiesce_snvs_pins()`) and before `DP_EN | TOP` (`:227`). `wake_pending` (`:225`) checks only `GPIO13->PSR`, not whether `srtc_now_s() >= SNVS->LPTAR` or `SNVS->LPSR & SNVS_LPSR_LPTA_MASK`.
- **Evidence**:
  ```cpp
  // examples/sentai_runtime/sentai_power.cc:56, 158-160
  uint32_t srtc_now_s() { return (SNVS->LPSRTCMR << 17) | (SNVS->LPSRTCLR >> 15); }
  ...
  SNVS->LPTAR = srtc_now_s() + after_s;
  if (!lpcr_update(0, SNVS_LPCR_LPTA_EN_MASK)) return false;
  return (SNVS->LPCR & SNVS_LPCR_LPTA_EN_MASK) != 0u && SNVS->LPTAR > srtc_now_s();
  ```
  Compare NXP's mandatory implementation in `fsl_snvs_lp.c:354-360`:
  ```c
  /* Do consecutive reads until value is correct */
  do {
      seconds = tmp;
      tmp     = (base->LPSRTCMR << 17U);
      tmp |= (base->LPSRTCLR >> 15U);
  } while (tmp != seconds);
  ```
- **Concrete Fix**:
  1. Replace `srtc_now_s()` with a bounded consecutive-identical-read loop (matching `SNVS_LP_SRTC_GetSeconds`, bounded to e.g. 16 iterations, returning error if unstable). Do the same for `LPSRTCLR` reads in `sentai_power_boot_snapshot()` if used for timing decisions.
  2. Enforce an explicit ceiling on `wake_s` (e.g. `if (alarm_s > kMaxExplicitSleepS) return kPwrAlarm;`, or clamp to a configured ceiling) and verify `LPTAR - now <= alarm_s + 2` in `arm_alarm()` to catch any residual corruption.
  3. Right before line 227 (`DP_EN | TOP`), re-check `const bool rtc_expired = (srtc_now_s() >= SNVS->LPTAR) || ((SNVS->LPSR & SNVS_LPSR_LPTA_MASK) != 0u);` and include `rtc_expired` in `wake_pending` so an alarm that fired during teardown triggers `NVIC_SystemReset()` cleanly rather than powering down with an expired alarm.

---

### C2. Zero ELF integrity check, unvalidated ELF headers, active `assert()` after USB suspend, and `while(1)` fault/OOM hooks in `elf_loader`
- **Severity**: CRITICAL
- **Location**: `apps/elf_loader/elf_loader.cc:208-264`, `cmake/toolchain-arm-none-eabi-gcc.cmake:109-112`, `libs/FreeRTOS/app_callbacks.c:42-56`, `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/gcc/startup_MIMXRT1176_cm7.S:455`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Medium — any bit flip in NAND or power loss during `/default.elf` write)**:
  1. **No integrity check**: `/default.elf` is loaded and executed with zero CRC32/SHA-256 verification. A single flipped bit in NAND outside ECC correction (or a truncated write) silently executes corrupt instructions in `sentai_runtime`.
  2. **Unvalidated ELF parsing**: `elf_loader` never checks ELF magic (`\x7fELF`), `e_type`, `e_machine`, `e_phoff + e_phnum * sizeof(Elf32_Phdr) <= elf_size`, `p_offset + p_filesz <= elf_size`, `p_paddr` within valid RAM (`ITCM` / `m_sdram`), or `e_entry` alignment/range. A corrupted header triggers out-of-bounds `memcpy` into peripheral/invalid space -> `HardFault`.
  3. **Active `assert()` bricks normal boot**: `toolchain-arm-none-eabi-gcc.cmake:109-112` sets Release flags to `-O3 -fno-builtin` **without `-DNDEBUG`**. Thus `assert()` at `elf_loader.cc:235-236` is compiled in and calls `abort()` (infinite halt) **after** line 230 has already suspended `usb_device_task` (`vTaskSuspend(...)`) and **without** WDOG1 armed on normal boot -> permanent brick.
  4. **Unchecked `make_unique` + `while(1)` hooks**: `elf_loader` does not override `HardFault_Handler`, `vApplicationMallocFailedHook`, or `vApplicationStackOverflowHook`. All three fall back to infinite `while (1) {}` loops (`startup_MIMXRT1176_cm7.S:455`, `app_callbacks.c:42-56`). A corrupt `elf_size` or failed allocation hangs forever on normal boot.
- **Evidence**:
  ```cpp
  // apps/elf_loader/elf_loader.cc:210, 230-250
  application_elf = std::make_unique<uint8_t[]>(elf_size);
  ...
  vTaskSuspend(reinterpret_cast<TaskHandle_t>(pvTimerGetTimerID(usb_timer)));
  ...
  assert(EF_ARM_EABI_VERSION(elf_header->e_flags) == EF_ARM_EABI_VER5);
  assert(elf_header->e_phentsize == sizeof(Elf32_Phdr));
  for (int i = 0; i < elf_header->e_phnum; ++i) {
    Elf32_Phdr *program_header = reinterpret_cast<Elf32_Phdr *>(
        application_elf.get() + elf_header->e_phoff + sizeof(Elf32_Phdr) * i);
    ...
    memcpy(reinterpret_cast<void *>(program_header->p_paddr),
           application_elf.get() + program_header->p_offset,
           program_header->p_filesz);
  }
  ```
- **Concrete Fix**:
  1. Replace `assert()` with explicit validation *before* suspending `usb_device_task`: check `elf_size` bounds (`sizeof(Elf32_Ehdr) .. kMaxElfSize`), `e_ident[0..3] == "\x7fELF"`, `e_machine == EM_ARM`, `e_phentsize == sizeof(Elf32_Phdr)`, `e_phoff + e_phnum * sizeof(Elf32_Phdr) <= elf_size`, every `PT_LOAD` segment's `p_offset + p_filesz <= elf_size`, non-overflowing `p_paddr + p_filesz` inside an explicit allow-list of target RAM windows (disjoint from `elf_loader` code/stack/heap), and `e_entry` inside ITCM.
  2. Add a CRC32 sidecar (or embedded ELF note/trailer) verified before `memcpy`; on failure, retry once at 24 MHz single-line NAND, then try `/fallback.elf`, and only if both fail fall back to USB loader mode (keeping `usb_device_task` alive).
  3. Replace `std::make_unique` with `new (std::nothrow) uint8_t[elf_size]` (or a static buffer) and install `HardFault_Handler`, `vApplicationMallocFailedHook`, and `vApplicationStackOverflowHook` in `elf_loader` that clear the fast-boot marker and trigger `NVIC_SystemReset()`.

---

### C4. Watchdog coverage gaps: normal boot and `BOARD_InitHardware` are unprotected; missing `WDOG_Refresh` on fast-boot handoff; blind kicking violates `embeded.md` §3.2
- **Severity**: CRITICAL
- **Location**: `apps/elf_loader/elf_loader.cc:286, 301-315`, `examples/sentai_runtime/sentai_runtime.cc:774, 783, 899, 906-959, 988, 1283, 1544-1598`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: High)**:
  1. **Zero WDOG1 on normal boot until T+3 s post-`app_main`**: `elf_loader.cc:301` arms WDOG1 *only* `if (fast_boot)`. On every cold power-up, brown-out recovery, or reboot after a crash/WDOG reset (where `fast_boot` was cleared), WDOG1 is **disabled** throughout `elf_loader`, `real_main()`, `BOARD_InitHardware()`, `LfsInit()`, `UsbDeviceTask::Init()`, `I2C5/6/1`, `app_main`, and the **3-second `vTaskDelay`** at `sentai_runtime.cc:774`. Any hang anywhere in that window requires a human power cycle.
  2. **`BOARD_InitHardware(false)` unprotected on ALL paths**: Even on fast boot, `BOARD_InitHardware(false)` (`elf_loader.cc:286`) — which contains unbounded crystal, PLL, SEMC, and FlexSPI NAND busy-wait loops (`C6`) — runs *before* `WDOG_Init` at line 314.
  3. **Deeper implication of W27-A9 (missing `WDOG_Refresh` after `WDOG_Init`)**: On fast boot, `elf_loader` arms WDOG1 for 20 s (`WDOG_Init` sets `WCR.WT = 39`). When `CombinedWatchdogTask` runs at `sentai_runtime.cc:783`, it calls `WDOG_Init(WDOG1, &wdog_config)` **without** calling `WDOG_Refresh(WDOG1)`. Per `fsl_wdog.c` and the i.MX RT1176 RM, writing `WCR.WT` when WDOG1 is already enabled does *not* reload the live down-counter until the next `WSR` service sequence (`0x5555`/`0xAAAA`). Thus the loader's 20 s timer keeps counting down through boot (~0.5 s) + `3 s` delay (`:774`) + `5 s` first loop delay (`:796`) + `FxUserMaybeIdleSync()` (`:899`, up to 2 s mutex wait + SD flush) — leaving narrow margin if a slow/cold SD mount or sync blocks `CombinedWatchdogTask`.
  4. **Blind watchdog kicking**: `CombinedWatchdogTask` kicks WDOG1 unconditionally in every code path (`:907`, `:921`, `:948`), explicitly contradicting `embeded.md` §3.2 ("Watchdog kicked only from a path that proves the system is healthy (no blind timer kick)"). In an unattended field capture node, if `main.py` deadlocks on a wedged `SD_PollingCardStatusBusy`, `EdgeTpuManager`, or `CameraTask`, `CombinedWatchdogTask` (priority `configMAX_PRIORITIES - 2`) keeps kicking WDOG1 forever — keeping the board awake at ~1 W until the battery dies completely.
  5. **Unchecked `xTaskCreate` for watchdog tasks**: Return values of `xTaskCreate` at `sentai_runtime.cc:988` (`hw_wdog`), `:1283` (`rcv_wdog`), and `:1597` (`stg_wdog`) are ignored; if allocation fails, the firmware silently runs without a hardware watchdog. Also on storage-mode boot (`:1544-1598`), `fs_boot_steps()` (`FxUserOpenBlockOnly`, up to 5 s) runs before `RecoveryWatchdogTask` is created.
- **Evidence**:
  ```cpp
  // apps/elf_loader/elf_loader.cc:286, 301
  BOARD_InitHardware(false);
  ...
  if (fast_boot) {
    ...
    WDOG_Init(WDOG1, &wdog);
  }
  ```
  ```cpp
  // examples/sentai_runtime/sentai_runtime.cc:774-784, 948
  vTaskDelay(pdMS_TO_TICKS(3000));
  ...
  WDOG_Init(WDOG1, &wdog_config);   // no WDOG_Refresh(WDOG1) here!
  ...
  WDOG_Refresh(WDOG1);              // unconditional kick in LONG IDLE branch
  ```
- **Concrete Fix**:
  1. Arm WDOG1 (e.g. 20 s) as the **very first step** in `elf_loader::main()` *before* `BOARD_InitHardware(false)` on **both** normal and fast boot (skipping only when `SRC_GetBootMode(SRC) == kSerialDownloader || disable_usb_timeout == 0xffffffff` for interactive `flashtool` sessions; or even better, arm WDOG1 and service it from `usb_device_task` while in SDP/flashtool).
  2. In `CombinedWatchdogTask`, remove the 3 s pre-init `vTaskDelay`, call `WDOG_Init()` + `WDOG_Refresh(WDOG1)` immediately on task entry, and assert/reset if `xTaskCreateStatic` (prefer static allocation so creation can never fail!) is not used.
  3. Add a lightweight application heartbeat / mission deadline (e.g., `sentai_mission_heartbeat()` / `sentai_wdog_set_deadline_s(N)` called by `main.py` or a default unattended-mode awake ceiling) so a wedged capture script cannot drain the battery while `hw_wdog` blindly kicks WDOG1.

---

### C5. Unsafe `elf_loader` → `sentai_runtime` handoff: active SDRAM PSP across `SEMC_Init`, missing cache maintenance, live USB/GPT interrupts, and 2 MB heap/SDRAM overlap
- **Severity**: CRITICAL
- **Location**: `apps/elf_loader/elf_loader.cc:238-264`, `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/gcc/startup_MIMXRT1176_cm7.S:296-425`, `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_semc.c:301-310`, `libs/nxp/rt1176-sdk/board_hardware.c:251-268`, `libs/nxp/rt1176-sdk/MIMXRT1176xxxxx_cm7_elfloader.ld:31, 52-53` vs `examples/sentai_runtime/MIMXRT1176xxxxx_cm7_ram_mp.ld:36, 72-73`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Medium — latent time-bomb sensitive to code layout, cache eviction, USB packet arrival timing, or image growth)**:
  Four distinct defects compound at the loader-to-app boundary:
  1. **Active stack stays on `elf_loader`'s SDRAM PSP right through `SEMC_Init` (`BR[0]=0`, `SWRST`)**: `elfloader_main` is a FreeRTOS task (`CONTROL.SPSEL = 1`), whose stack is allocated from `elf_loader`'s `m_heap` in SDRAM (`0x8000xxxx`). When `elfloader_main` calls `entry_point_fn()` (`sentai_runtime::Reset_Handler`), `Reset_Handler` executes `msr msp, r2` (`startup_MIMXRT1176_cm7.S:307`), **never clearing `CONTROL.SPSEL` to 0**. Consequently, `Reset_Handler`, `SystemInit`, `__libc_init_array`, `main()`, `real_main()`, `BOARD_ConfigMPU()`, and `BOARD_InitSEMC()` ALL execute using `elf_loader`'s old SDRAM PSP! Inside `SEMC_Init()` (`fsl_semc.c:301-310`), the hardware executes `SEMC->BR[0] = 0` (unmapping SDRAM!) and `SEMC->MCR = SWRST` (resetting the SDRAM controller!) while `SP` points into SDRAM! Today it only avoids an immediate BusFault by luck when active stack lines happen to sit in write-back L1 D-Cache (and right before `BOARD_InitSEMC`, `BOARD_ConfigMPU` disabled and invalidated D-Cache, then re-enabled it!). Any cache miss or stack spill during `SEMC_Init` crashes with a BusFault before WDOG1 is armed.
  2. **No D-Cache clean / I-Cache invalidate before jump; `.sdram_bss` zeroed *after* `__libc_init_array`**: `elf_loader` runs with write-back D-Cache and I-Cache enabled (`board.c:165-166`). After `memcpy` of ELF segments into ITCM/SDRAM/OCRAM, `elf_loader.cc:264` jumps directly to `entry_point_fn()` without `SCB_CleanDCache()` or `SCB_InvalidateICache()`. `Reset_Handler` invokes `_start` → `__libc_init_array()` **before** `main()` → `BOARD_ConfigMPU()`. Any C++ static constructor or startup code residing in SDRAM/OCRAM can fetch stale I-Cache or miss dirty D-Cache lines. Furthermore, `BOARD_InitHardware()` runs `memcpy(.sdram_data, ...)` and `memset(.sdram_bss, 0)` (`board_hardware.c:265-267`) **after** `__libc_init_array()` has already run, silently wiping any `.sdram_bss` state written by static C++ constructors.
  3. **Interrupts and USB_OTG1 left live across `memcpy` and jump**: `elf_loader` suspends `usb_device_task` (`:230`) but never calls `USB_DeviceStop`/`USB_DeviceDeinit`, never disables NVIC IRQs (`USB_OTG1_IRQn`, `GPT2_IRQn`, `SysTick`), and never masks interrupts (`__disable_irq()`) before `memcpy`ing the new image and updating `SCB->VTOR`. `Reset_Handler` unconditionally executes `cpsie i` at `startup_MIMXRT1176_cm7.S:418` **before** `main()`. On a normal boot (where USB was active in `elf_loader`), any pending/arriving `USB_OTG1` packet between `cpsie i` and `UsbDeviceTask::Init()` fires `sentai_runtime::USB_OTG1_IRQHandler` → `UsbDeviceTask::GetSingleton()->device_handle()` before `BOARD_InitHardware()`, constructing `UsbDeviceTask` (with `std::string`/SDRAM heap allocation) inside an ISR and passing `nullptr` to `USB_DeviceEhciIsrFunction()`!
  4. **2 MB linker overlap (`elf_loader` `m_heap` vs `sentai_runtime` `m_sdram`)**: `MIMXRT1176xxxxx_cm7_elfloader.ld:31,52` gives `m_heap` `0x80000000..0x81000000` (16 MB), while `MIMXRT1176xxxxx_cm7_ram_mp.ld:36,73` places `sentai_runtime`'s `m_sdram` (`PT_LOAD` segments!) starting at `0x80E00000` (2 MB inside `elf_loader`'s heap). Also `sentai_runtime` `m_ocram` (`0x20240000..0x2033C000`) encompasses `elf_loader`'s own code (`0x202C0800..0x202E0800`) — safe today only because `.ocram_bss` is `NOLOAD` (`p_filesz == 0`), but any future initialized OCRAM data will cause `elf_loader` to overwrite itself mid-`memcpy`.
- **Evidence**:
  ```asm
  // startup_MIMXRT1176_cm7.S:296-308, 418
  Reset_Handler:
      cpsid   i
      ...
      ldr     r2, =__StackTop
      msr     msp, r2            /* CONTROL.SPSEL is NEVER cleared to 0! */
      ...
      cpsie   i                  /* IRQs unmasked BEFORE main()/BOARD_InitHardware() */
      bl      _start             /* runs __libc_init_array() BEFORE BOARD_ConfigMPU() */
  ```
  ```cpp
  // apps/elf_loader/elf_loader.cc:247-264 (no IRQ disable, no USB stop, no cache clean/inval, no SPSEL=0)
  memcpy(reinterpret_cast<void *>(program_header->p_paddr), ...);
  ...
  entry_point_fn();
  ```
- **Concrete Fix**:
  1. Before `memcpy`ing the validated ELF in `elf_loader.cc`:
     - Stop USB device (`USB_DeviceStop` + `USB_DeviceDeinit` if `s_usb_started`), stop `GPT2`/SysTick (`SysTick->CTRL = 0`).
     - `__disable_irq()`, disable and clear all NVIC ICER/ICPR registers (`for (i = 0; i < 8; ++i) { NVIC->ICER[i] = 0xFFFFFFFFu; NVIC->ICPR[i] = 0xFFFFFFFFu; }`).
  2. After `memcpy` of all `PT_LOAD` segments and before jumping to `entry_point_fn`:
     - Clean D-Cache (`SCB_CleanDCache()`), disable D-Cache & I-Cache (`SCB_DisableDCache()`, `SCB_DisableICache()`), invalidate I-Cache (`SCB_InvalidateICache()`), `__DSB(); __ISB();`.
     - Switch to MSP (`__set_CONTROL(0); __ISB();`) and load the app's initial MSP from its vector table (`*(uint32_t*)0x00000800`, or DTCM stack top) before branching to `entry_point_fn()`.
  3. Also clear `CONTROL.SPSEL` (`mov r0, #0; msr control, r0; isb`) in `Reset_Handler` as defense-in-depth, and shrink `elf_loader`'s `HEAP_SIZE` in `MIMXRT1176xxxxx_cm7_elfloader.ld` to `<= 0x00E00000` (e.g., `0x00800000` = 8 MB) so it never overlaps `sentai_runtime`'s `m_sdram`.

---

### C6. Infinite loop in `SD_PollingCardStatusBusy()` on card dropout/error + unbounded hardware waits in FlexSPI NAND, SEMC, and clock drivers + ignored `BOARD_InitSEMC()` failure
- **Severity**: CRITICAL
- **Location**:
  - `third_party/nxp/rt1176-sdk/middleware/sdmmc/sd/fsl_sd.c:589-618`
  - `third_party/nxp/rt1176-sdk/components/flash/nand/flexspi/fsl_flexspi_nand_flash.c:64-82`
  - `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_flexspi.c:808`
  - `libs/nxp/rt1176-sdk/clock_config.c:351-354`, `fsl_clock.c:165, 256, 347, 485, 699, 1038, 1751, 1857`
  - `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_semc.c:219, 308, 350`
  - `libs/nxp/rt1176-sdk/board_hardware.c:251-268`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: High under vibration / brown-out / aging card)**:
  1. **True infinite loop in `SD_PollingCardStatusBusy()` (`fsl_sd.c:589-618`)**: Every SD write (`SD_Write`, `SD_Erase`, and `SD_Transfer` error-recovery) calls `SD_PollingCardStatusBusy(card, 600)`. Look at lines 597-615: `statusTimeoutUs` is **only decremented in the `else` branch** (when `DAT0` is held low = `cardBusy == true`). If the SD card loses contact under vibration, browns out, or returns a CMD13 transfer/R1-busy error while `DAT0` is high (`cardBusy == false`), `SD_SendCardStatus()` fails or returns `CardStatusBusy`, `statusTimeoutUs` is **never decremented**, and the loop spins forever holding both `card->lock` and `g_fx_mutex`! During boot mount, `reap_stuck_mount` aborts one transfer, `SD_PollingCardStatusBusy` immediately retries forever, `reap_stuck_mount` gives up after 2 s, and `mount_task` leaks permanently holding `g_fx_mutex`. At runtime, `CombinedWatchdogTask` times out on `FxUserMaybeIdleSync()` and keeps kicking WDOG1 (`C4`) — permanently wedging storage.
  2. **Unbounded FlexSPI NAND busy wait (`fsl_flexspi_nand_flash.c:64-82`)**: `flexspi_nand_wait_bus_busy()` loops `do { ... } while (isBusy);` with no iteration/time cap. It executes during `BOARD_InitNAND()` (before WDOG1 on *all* paths) and on every `LfsRead`/`LfsProg`/`LfsErase`. A brown-out glitch leaving the NAND status register stuck busy (or MISO pulled high) hangs forever.
  3. **Unbounded oscillator, PLL, USBPHY PLL, and SEMC polling**: `clock_config.c:351` (`OSC_24M_STABLE`), `fsl_clock.c` (all PLL/PFD/USBPHY lock loops), and `fsl_semc.c:219, 308, 350` (`SWRST`, `SEMC_IsIPCommandDone`) have no timeouts and execute before WDOG1.
  4. **Ignored `BOARD_InitSEMC()` failure (`board_hardware.c:251-268`)**: If `BOARD_InitSEMC()` returns `false`, `BOARD_InitHardware()` prints an error and immediately executes `memcpy(sdram_data, ...)` and `memset(sdram_bss, 0, ...)` — guaranteed BusFault into unmapped SDRAM.
- **Evidence**:
  ```c
  // third_party/nxp/rt1176-sdk/middleware/sdmmc/sd/fsl_sd.c:597-615
  do {
      cardBusy = SDMMCHOST_IsCardBusy(card->host);
      if (cardBusy == false) {
          error = SD_SendCardStatus(card);
          if (error == kStatus_SDMMC_CardStatusIdle) {
              break;
          }
      } else {
          statusTimeoutUs -= SDMMC_OSADelayUs(125U);
      }
  } while (statusTimeoutUs != 0U);
  ```
  ```c
  // third_party/nxp/rt1176-sdk/components/flash/nand/flexspi/fsl_flexspi_nand_flash.c:64-82
  do {
      status = FLEXSPI_TransferBlocking(base, &flashXfer);
      if (status != kStatus_Success) { return status; }
      ...
  } while (isBusy);
  ```
- **Concrete Fix**:
  1. Add an SDK patch (`patches/coralmicro-rt1176-sdk/`) to `fsl_sd.c:SD_PollingCardStatusBusy()`:
     - Break immediately on any `error` other than `kStatus_SDMMC_CardStatusBusy` (a CMD13 transfer failure means the card is gone/dead).
     - Track elapsed time using a monotonic tick/deadline (`int32_t` or `uint32_t elapsed >= timeoutMs`) and decrement/delay on *both* branches so `statusTimeoutUs` can neither stall nor underflow.
  2. Patch `flexspi_nand_wait_bus_busy()` with a bounded iteration/microsecond ceiling (e.g. 50 ms — >10× max NAND block-erase time `tBERS`), returning `kStatus_Timeout`.
  3. Combine with `C4` (arming WDOG1 before `BOARD_InitHardware`) so any hardware oscillator/PLL/SEMC lock failure resets cleanly, and on `!BOARD_InitSEMC()` retry once then trigger `NVIC_SystemReset()` instead of dereferencing unmapped SDRAM.

---

## MAJOR Findings

### M2. SDRAM refresh period hardcoded to 64 ms — violates 32 ms high-temperature (>85 °C) SDRAM specification
- **Severity**: MAJOR
- **Location**: `libs/nxp/rt1176-sdk/board_hardware.c:93`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: High in direct-sunlight / enclosed outdoor summer deployments)**:
  Standard commercial/industrial SDRAM specifies 64 ms / 8192 rows only up to `T_case <= +85 °C`. Above `+85 °C` (easily reached inside a sealed weatherproof enclosure in summer sun alongside an active 792 MHz RT1176 and Edge TPU), DRAM cell leakage doubles and requires **32 ms / 8192 rows** (2× refresh rate). Running at 64 ms causes silent bit flips in SDRAM — which holds `.sdram_text` (executable code), MicroPython heap, FileX caches, TFLM weights, and `m_heap`.
- **Evidence**:
  ```c
  // libs/nxp/rt1176-sdk/board_hardware.c:93-94
  sdramconfig.refreshPeriod_nsPerRow = 64 * 1000000 / 8192; /* 64ms/8192 */
  sdramconfig.refreshUrgThreshold = sdramconfig.refreshPeriod_nsPerRow;
  ```
- **Concrete Fix**:
  Change line 93 to `32 * 1000000 / 8192` (`3906 ns/row`) unconditionally (costs <2% SDRAM bandwidth and buys full automotive/high-temp retention margin across the entire operating envelope), or dynamically switch to 32 ms when `TempSensor` exceeds 70 °C (unconditional 32 ms is simpler and safer).

---

### M4. Boot-time race: `Main()` reads `/tpu_mode` before async `fs_boot` mounts the SD card, and `sentai_power_mark_boot_ok()` runs before `fs_boot` finishes
- **Severity**: MAJOR
- **Location**: `examples/sentai_runtime/sentai_runtime.cc:1220-1231, 1547-1555, 1631-1632`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Certain — 100% reproducible on every fast boot)**:
  1. `app_main` spawns `fs_boot` asynchronously (`:1547`), runs `sentai_imu_init()` (~60 ms), and immediately enters `coralmicro::Main()` (`:1645`, around T+298 ms on build 1832). `Main()` calls `FxUserReadFile("/tpu_mode", ...)` (`:1222`) **without** waiting for `sentai_fs_boot_wait()`, while `fs_boot` does not finish mounting SD until ~T+455 ms. `FxUserReadFile` sees `g_mounted == false`, returns 0, and `/tpu_mode` is silently ignored on every boot — forcing `PerformanceMode::kMax` even when a battery-powered field node was explicitly configured for `kLow`/`kMedium` thermal/power throttling!
  2. `sentai_power_mark_boot_ok()` (`:1632`) sets the `LPGPR0` fast-boot bit *before* `fs_boot` finishes. If `fs_boot` crashes or wedges on SD mount/log replay, the fast-boot marker has already been armed for the next boot.
- **Evidence**:
  ```cpp
  // examples/sentai_runtime/sentai_runtime.cc:1222
  if (::FxUserReadFile("/tpu_mode", mb, sizeof(mb)) > 0) { ... }
  // examples/sentai_runtime/sentai_runtime.cc:1631-1632 (fs_boot still running!)
  sentai_health_boot_complete();
  if (sentai_health_system_mode() == SYS_MODE_NORMAL) sentai_power_mark_boot_ok();
  ```
- **Concrete Fix**:
  1. Either store the 1-byte `tpu_mode` preference in a small persistent register / system config readable before SD mount (so TPU opening stays overlapped with SD mount — zero boot-time penalty!), OR wait on `sentai_fs_boot_wait(2000)` before reading `/tpu_mode`.
  2. Move `sentai_power_mark_boot_ok()` (or gate it on a latch set once *both* `app_main` and `fs_boot` complete cleanly).

---

### M3. Recovery mode (`enter_recovery_mode`) fails to save crash/boot logs, stalls REPL for 25 s, and opens Edge TPU
- **Severity**: MAJOR
- **Location**: `examples/sentai_runtime/sentai_runtime.cc:1255-1299`, `examples/sentai_runtime/micropython_task.c:566`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Certain whenever 3-crash recovery mode triggers)**:
  1. `enter_recovery_mode()` calls `boot_log_fs_init()` (`:1274`) and `crash_log_write("RECOVERY_MODE", ...)` (`:1277`) with a stale comment claiming LFS is already mounted. Since the SD/FileX migration, `FxUserIsMounted()` is `false` in recovery mode — so `/log/boot_prev.log`, `/log/crash_prev.txt`, and `RECOVERY_MODE` are silently dropped, destroying post-mortem forensics for the very boot loop that caused recovery!
  2. `enter_recovery_mode()` starts `micropython_repl_task` (`:1280`) without setting `g_sentai_fs_boot_done = 1`, causing `micropython_task.c:566` (`sentai_fs_boot_wait(25000u)`) to stall REPL startup for **25 full seconds**!
  3. Line 1297 calls `coralmicro::Main()`, which calls `EdgeTpuManager::GetSingleton()->OpenDevice(tpu_mode)`! If a failing Edge TPU or USB_OTG2 fault caused the 3 consecutive boot crashes, recovery mode re-triggers the exact same TPU bring-up, violating its minimal "USB + REPL only" anti-brick contract.
- **Evidence**:
  ```cpp
  // examples/sentai_runtime/sentai_runtime.cc:1273-1298
  // Mount LFS + open /log/boot.log (LFS already mounted by main_freertos)
  boot_log_fs_init();
  crash_log_write("RECOVERY_MODE", "Boot loop: 3+ consecutive crashes");
  micropython_start_repl_task(16384, tskIDLE_PRIORITY + 1);
  ...
  coralmicro::Main();   // opens Edge TPU!
  ```
- **Concrete Fix**:
  In `enter_recovery_mode()`: (a) set `g_sentai_fs_boot_done = 1;` before starting REPL (and optionally skip `/main.py` in recovery mode via `s_in_recovery_mode`), (b) replace `coralmicro::Main();` with `vTaskSuspend(nullptr);` so Edge TPU is never touched in recovery mode, and (c) either do a short bounded `FxUserBootMount(3000u)` strictly for flushing crash logs (or leave logs in DTCM/RAM and print them directly to the recovery console).

---

### M6. Unbounded `m_new(byte, size + 1)` outside NLR handler + unsynced `/log/.boot_pending` in `micropython_task.c`
- **Severity**: MAJOR
- **Location**: `examples/sentai_runtime/micropython_task.c:572-607`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Medium)**:
  1. Line 589 allocates `m_new(byte, size + 1)` from the MicroPython GC heap with **no upper bound on `size`** and **outside any `nlr_push()` frame**. If `/main.py` is oversized or a corrupt FAT directory entry reports a large `size`, `m_new` raises `MemoryError` → `nlr_jump_fail()` → hard abort/reset, crashing before `mp_exec_mainpy()` can catch it!
  2. `safe_boot_check()` writes `/log/.boot_pending` via FileX without calling `FxUserSync()`. Dirty FileX sectors are only flushed up to 5 s later by `FxUserMaybeIdleSync()` in `CombinedWatchdogTask`. If `/main.py` triggers a **power brown-out** within <5 s (e.g., turning on camera + Edge TPU simultaneously on a cold/weak battery), `.boot_pending` never reaches the SD card, so the 3-failure safe-boot counter never increments and the board brown-out-loops forever.
- **Evidence**:
  ```c
  // examples/sentai_runtime/micropython_task.c:587-591
  int size = sentai_fs_size("/main.py");
  if (size > 0) {
      uint8_t* buf = (uint8_t*)m_new(byte, size + 1);
      int n = sentai_fs_read("/main.py", buf, size);
  ```
- **Concrete Fix**:
  1. Cap `size` (e.g. `kMaxMainPySize = 128 * 1024`) and use `m_new_maybe(byte, size + 1)` (which returns `NULL` instead of throwing outside NLR), logging an error and falling through cleanly to REPL on OOM or oversized file.
  2. Call `FxUserSync()` inside `safe_boot_check()` right after updating `/log/.boot_pending` so the crash-loop counter is durable on media *before* `/main.py` executes a single line.

---

### M9. `TimerMicros()` non-atomic 64-bit rollover race and RC oscillator clock source
- **Severity**: MAJOR
- **Location**: `libs/base/timer.cc:32-52, 76-79, 129-132`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Medium on any uptime >71.58 min or across 32-bit wrap)**:
  1. `g_micros_rollover` is a non-`volatile` `uint64_t` incremented in `GPT1_IRQHandler` (`:131`) and read unlocked in `TimerMicros()` (`:77-78`) alongside `GPT1->CNT`. Because Cortex-M7 performs two 32-bit loads for `uint64_t` and reads `g_micros_rollover` and `GPT1->CNT` non-atomically, an interrupt or counter wrap between the two reads causes `TimerMicros()` to jump backwards or forwards by **~4295 seconds** (2^32 µs) or tear across the 32-bit boundary. This corrupts elapsed-time checks (`now_us() - t0`) and GPIO debounce logic (`libs/base/gpio.cc`).
  2. GPT1 is clocked from `OSC_RC_48M_DIV2` (uncalibrated RC oscillator), which drifts several percent over outdoor temperature extremes — whereas crystal-locked `kCLOCK_GPT1_ClockRoot_MuxOsc24MOut` (24 MHz XTAL) is directly available on `kCLOCK_Root_Gpt1` (`fsl_clock.h:1114`).
- **Evidence**:
  ```cpp
  // libs/base/timer.cc:76-79
  uint64_t TimerMicros() {
    return g_micros_rollover * (uint64_t{1} << 32) +
           static_cast<uint64_t>(GPT_GetCurrentTimerCount(GPT1));
  }
  ```
- **Concrete Fix**:
  Read `g_micros_rollover` (`volatile uint32_t` high word is sufficient for 584,000 years!) using a retry loop (or `__disable_irq()` / `PRIMASK` save-restore) that also checks `GPT1->SR & GPT_SR_ROV_MASK` so pending-but-masked rollovers never produce a backwards jump. Switch `kCLOCK_Root_Gpt1` to `kCLOCK_GPT1_ClockRoot_MuxOsc24MOut` (24 MHz crystal) in `clock_config.c`.

---

### M1. SPI NAND 50 MHz clock sourced from uncalibrated, gated `OSC_RC_400M / 8`, one-shot room-temp self-test with no runtime fallback, and pull-down pad config on CS#/WP#/HOLD#
- **Severity**: MAJOR
- **Location**: `libs/nxp/rt1176-sdk/board_hardware.c:135-187`, `libs/nxp/rt1176-sdk/clock_config.c:340-342`, `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_clock.h:1173-1180`, `third_party/modified/nxp/rt1176-sdk/pin_mux.c:436-471`
- **Tag**: `VERIFIED` (clock source, gate, one-shot test, pad `0x0A` bitfield); `INFERENCE` (thermal drift past 60 MHz loopback limit & external pull-up contention)
- **What can go wrong in the field (Likelihood: High across -40 °C..+85 °C)**:
  1. **Uncalibrated RC oscillator**: `BOARD_NandSelectClock()` switches `kCLOCK_Root_Flexspi1` to `kCLOCK_FLEXSPI1_ClockRoot_MuxOscRc400M / 8` (nominal 50 MHz). `OSC_RC_400M` is an uncalibrated internal RC oscillator (never trimmed via `CLOCK_OSC_EnableOscRc400MTuneLogic()`, and in fact explicitly gated at `clock_config.c:342` via `CLOCK_OSC_GateOscRc400M(true)`!). Over temperature and supply voltage, an RC oscillator can drift ±15–25%, pushing FlexSPI1 above the **60 MHz internal-loopback SDR sample-clock limit** (`board_hardware.c:155`). Yet **three crystal-locked PLL sources** are directly available on `kCLOCK_Root_Flexspi1` (`fsl_clock.h:1177-1180`):
     - `kCLOCK_FLEXSPI1_ClockRoot_MuxSysPll2Pfd2` (396 MHz / 8 = **49.5 MHz** exact, already enabled by `clock_config.c:392`)
     - `kCLOCK_FLEXSPI1_ClockRoot_MuxSysPll3Out` (480 MHz / 10 = **48.0 MHz** exact)
     - `kCLOCK_FLEXSPI1_ClockRoot_MuxSysPll2Out` (528 MHz / 11 = **48.0 MHz** exact)
  2. **One-shot page-0 self-test with no runtime fallback & no QE check**: `BOARD_NandSelectReadMode()` and `BOARD_NandSelectClock()` test page 0 once at boot temperature and assume quad 50 MHz works forever across all blocks and all future temperatures. Neither `LfsRead` nor `Nand_Flash_Read_Page` retries or downgrades to 24 MHz 1-bit on ECC/read failure, and `BOARD_InitNAND()` never explicitly verifies/sets the NAND Quad Enable (`QE`) bit in feature register `0xB0` (relying on power-on default of whichever NAND vendor/lot is populated).
  3. **Internal pull-down (`0x0AU`) on `SS0_B` (CS#), `DATA02` (WP#), `DATA03` (HOLD#)**: In `pin_mux.c:436-471`, all 6 FlexSPI1 pads are configured with `0x0AU` (`PDRV=1`, `PULL=2` = **pull-down**). Active-low `SS0_B`, `WP#`, and `HOLD#` should never have internal pull-downs enabled (if external pull-ups exist, the internal PD fights them, wasting current and reducing logic-high noise margin at 50 MHz; if not, `WP#`/`HOLD#` are pulled active during 1-bit SPI mode).
- **Evidence**:
  ```c
  // libs/nxp/rt1176-sdk/clock_config.c:340-342
  CLOCK_OSC_EnableOscRc400M();
  CLOCK_OSC_GateOscRc400M(true);
  // libs/nxp/rt1176-sdk/board_hardware.c:175
  BOARD_NandSetRootClock(dev, kCLOCK_FLEXSPI1_ClockRoot_MuxOscRc400M, BOARD_NAND_FAST_CLOCK_DIV);
  // third_party/modified/nxp/rt1176-sdk/pin_mux.c:436-471
  IOMUXC_SetPinConfig(IOMUXC_GPIO_SD_B2_06_FLEXSPI1_A_SS0_B, 0x0AU); /* Pull Down */
  IOMUXC_SetPinConfig(IOMUXC_GPIO_SD_B2_10_FLEXSPI1_A_DATA02, 0x0AU); /* Pull Down */
  IOMUXC_SetPinConfig(IOMUXC_GPIO_SD_B2_11_FLEXSPI1_A_DATA03, 0x0AU); /* Pull Down */
  ```
- **Concrete Fix**:
  1. Switch `BOARD_NandSelectClock()` to crystal-locked `kCLOCK_FLEXSPI1_ClockRoot_MuxSysPll2Pfd2` with `div = 8` (49.5 MHz) or `kCLOCK_FLEXSPI1_ClockRoot_MuxSysPll3Out` with `div = 10` (48.0 MHz).
  2. Explicitly check/set the SPI NAND `QE` bit (`0xB0` bit 0) before enabling quad read, and change `pin_mux.c` pad config on `SS0_B`, `DATA02`, `DATA03` to pull-up (`0x06U`) or no-pull (`0x0EU`, if external pull-ups are populated).
  3. In `LfsRead()` (`libs/base/filesystem.cc`), on any `Nand_Flash_Read_Page` failure: downgrade to 24 MHz 1-bit mode, reset FlexSPI1, log a diagnostic counter, and retry the page read once before returning `LFS_ERR_IO`.

---

### M5. `BootLogPersist` pre-crash trace is clobbered by current boot's `printf` before and during async `boot_log_fs_init()`
- **Severity**: MAJOR
- **Location**: `examples/sentai_runtime/sentai_runtime.cc:233-313, 399-418`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Certain on every crash recovery)**:
  `boot_log_init()` snapshots `g_prev_boot_log_len`, then immediately resets `g_boot_log_persist.len = 0` and sets `g_boot_log_active = true` (`:272-274`). Every subsequent `printf` in `app_main`, `mp_repl`, `EdgeTpu`, and `IMU` calls `boot_log_write()`, which `memcpy`s into `g_boot_log_persist.buf[0..]` — **directly overwriting the start of the previous boot's trace** despite the misleading comment at `:305-307` ("the data bytes after offset 16 were NOT touched yet"). Worse, because `boot_log_fs_init()` now runs asynchronously in `fs_boot` (`:1462, 1548`), `FxUserWriteFile("/log/boot_prev.log", g_boot_log_persist.buf, g_prev_boot_log_len)` reads `g_boot_log_persist.buf` *concurrently* while `app_main`/`mp_repl` write to it — corrupting `/log/boot_prev.log` with interleaved bytes from the new boot.
- **Evidence**:
  ```cpp
  // examples/sentai_runtime/sentai_runtime.cc:272-274, 310-312, 405-410
  g_boot_log_persist.len   = 0;
  g_boot_log_active = true;
  ...
  FxUserWriteFile("/log/boot_prev.log", (const uint8_t*)g_boot_log_persist.buf, g_prev_boot_log_len);
  ...
  memcpy((void*)(g_boot_log_persist.buf + pos), data, to_copy); // writes at pos=0 BEFORE rescue!
  ```
- **Concrete Fix**:
  Copy the previous boot's `g_prev_boot_log_len` bytes into a separate `.sdram_noinit` rescue buffer (16 KB) inside `boot_log_init()` *before* setting `g_boot_log_persist.len = 0` and `g_boot_log_active = true` (exactly the pattern already used for `s_prev_crash_text` at lines 257-259!), and have `boot_log_fs_init()` flush from that immutable snapshot.

---

### M10. Persistent markers (`SRC_GPR1`, `SRC_GPR2..8`, `SNVS->LPGPR[0]`) lack CRC/complement bit-flip protection, and `LPGPR[0]` writes omit LP-domain sync
- **Severity**: MAJOR
- **Location**: `examples/sentai_runtime/sentai_runtime.cc:1368-1373`, `examples/sentai_runtime/sentai_fault.cc`, `examples/sentai_runtime/sentai_power.cc:120, 213`, `apps/elf_loader/elf_loader.cc:300`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Low-Medium under brown-out / cosmic/thermal upset)**:
  1. `SRC_GPR1` stores raw `boot_attempts` with no magic, complement, or checksum (`sentai_runtime.cc:1368-1373`). A single bit flip anywhere in bits `[2..31]` turns `0` into `>= 4` → `boot_attempts >= 3` → the node spuriously enters `enter_recovery_mode()` on a healthy boot and sits in recovery mode forever until battery depletion!
  2. `SNVS->LPGPR[0]` packs `magic (16b) | fast_boot (1b) | armed (3b)` with no checksum/complement on the lower 16 bits, AND writes at `elf_loader.cc:300` and `sentai_power.cc:120, 213` do **not** read back `SNVS->LPGPR[0]` to ensure 32 kHz LP-domain write synchronization (unlike `lpcr_update()`). If a reset or power-down happens immediately after clearing `kFastBoot` (`elf_loader.cc:300`), the cleared value may not have latched in the LP domain yet, defeating the one-shot anti-brick contract.
  3. `sentai_fault.cc` (`SRC_GPR2..8`) validates only an 8-bit magic (`0xFAxxxxxx`) with no CRC, allowing a partial brown-out write to emit garbage crash records.
- **Evidence**:
  ```cpp
  // examples/sentai_runtime/sentai_runtime.cc:1368-1372
  uint32_t boot_attempts = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister1);
  SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister1, boot_attempts + 1);
  if (boot_attempts >= 3) { enter_recovery_mode(boot_attempts); }
  // apps/elf_loader/elf_loader.cc:300
  if (fast_boot) SNVS->LPGPR[0] = wake_word & ~0x100u; // no LP-domain read-back sync
  ```
- **Concrete Fix**:
  1. Encode `SRC_GPR1` as `(magic16 << 16) | ((count & 0xFF) << 8) | (~count & 0xFF)` (invalid encoding → treat as `0` and log `SERR_SYS_BITFLIP`), so a single bit flip can never falsely trigger recovery mode.
  2. Add a bounded read-back sync helper `lpgpr0_write(uint32_t val)` (same pattern as `lpcr_update()`) in both `elf_loader.cc` and `sentai_power.cc`, and store the inverted copy of `armed | fast_boot` in bits `[15:8]` of `LPGPR[0]` (or a CRC-8 over `LPGPR[0]`).
  3. Add a simple XOR/CRC checksum to `SRC_GPR2..8` fault breadcrumbs.

---

### M11. `SDCard::InitBounded()` permanently leaks worker task and locks out all future SD retries on timeout; aggressive SD power-on delay margin at cold temp
- **Severity**: MAJOR
- **Location**: `libs/sdcard/sdcard.cc:184-196, 259-281`
- **Tag**: `VERIFIED` (worker leak & permanent lockout); `INFERENCE` (cold-temperature VSD_3V3 ramp margin)
- **What can go wrong in the field (Likelihood: Medium at cold temperatures or with aging cards)**:
  1. **Permanent SD lockout after one slow init**: If `SD_Init()` exceeds `kInitDeadlineMs` (5 s), `SDCard::InitBounded()` returns `-1` while leaving `s_initTask` alive on static `s_initTaskStack` (`s_initTask != nullptr`). Every subsequent `SDCard::InitBounded()` call immediately returns `-2` forever until a full CPU reset — no USDHC reset or card power-cycle is ever attempted to unstick the worker!
  2. **Cold-temperature power-on margin**: `powerOnDelayMS` was reduced from 400 ms to `5U` (`sdcard.cc:184`), relying on `vTaskDelay(30)` after `SdBoardPower(true)` (`:195`). The P-FET soft-start capacitor (`C78`) and industrial microSD internal charge pumps slow significantly at -20 °C..-40 °C; a card needing >35 ms to finish internal power-up fails CMD8/ACMD41 on the first attempt.
- **Evidence**:
  ```cpp
  // libs/sdcard/sdcard.cc:261, 275-280
  if (s_initTask != nullptr) return -2; // previous attempt still inside SD_Init()
  ...
  if (xSemaphoreTake(s_initDone, pdMS_TO_TICKS(deadline_ms)) == pdTRUE) {
    return s_initResult ? 1 : 0;
  }
  return -1; // worker left running forever; all future calls return -2
  ```
- **Concrete Fix**:
  1. On `InitBounded` timeout, perform a controlled abort: disable `USDHC1_IRQn`, issue USDHC software reset (`USDHC_Reset(USDHC1, kUSDHC_ResetAll, 100U)`), cut card power (`SdBoardPower(false)`), wake the SDMMC OSA event so `SD_Init` exits cleanly, wait briefly for `s_initDone`, and only then allow retry.
  2. In `FxSdInit()`, if the first `SDCard::InitBounded()` returns `0` (clean failure, e.g. slow cold card), perform one power-cycle retry with a longer settle delay (e.g. 100 ms) so cold-temp cards recover automatically while keeping nominal warm-boot speed unchanged.

---

### M7. Edge TPU DFU & USB Host error-recovery defects: stale DFU offset on retry, unchecked `malloc` & leak, `NotifyConnected` on failed `SetInterface`, stale detach handles, null `host_handle_` spin, and 10 ms EHCI debounce
- **Severity**: MAJOR
- **Location**: `libs/tpu/edgetpu_dfu_task.cc:234-335`, `libs/tpu/edgetpu_task.cc:83-99, 143-178, 197-207`, `libs/usb/usb_host_task.cc:111-116`, `third_party/modified/nxp/rt1176-sdk/usb_host_config.h:30`, `examples/sentai_runtime/sentai_power.cc:243-250`
- **Tag**: `VERIFIED` (all software bugs); `INFERENCE` (10 ms EHCI debounce cold-temp risk)
- **What can go wrong in the field (Likelihood: Medium-High on any USB glitch, brown-out, or cold TPU boot)**:
  1. **Stale DFU progress permanently breaks retries (`edgetpu_dfu_task.cc:234-335`)**: `EdgeTpuDfuTask` never resets `bytes_transferred_` or `current_block_number_` on `kAttached`, `kError`, or `kUnattached`. If a single USB glitch interrupts DFU mid-transfer (e.g. cold boot or marginal 10 ms debounce), the TPU re-enumerates in DFU mode and the retry starts at stale `bytes_transferred_` — permanently failing DFU until reboot!
  2. **Unchecked `malloc` + memory leak (`edgetpu_dfu_task.cc:281-294, 329-331`)**: `malloc(apex_firmware_bin_len)` is unchecked (NULL dereference in `USB_HostDfuUpload`), and `read_back_data_` is leaked on `kError` or `kUnattached`.
  3. **`NotifyConnected` called even on failed `SetInterface` (`edgetpu_task.cc:198-207`)**: If `USB_HostEdgeTpuSetInterface` returns an error, `HandleNextState` still calls `EdgeTpuManager::GetSingleton()->NotifyConnected(class_handle())`, handing `EdgeTpuManager` an unconfigured/broken TPU handle!
  4. **Stale handles on detach (`edgetpu_task.cc:83-99`)**: `kUSB_HostEventDetach` calls `USB_HostEdgeTpuDeinit` and `USB_HostRemoveDevice` without clearing `device_handle_` / `class_handle_` — a second detach/error risks double-deinit / use-after-free.
  5. **Null `host_handle_` tight loop (`usb_host_task.cc:111-116`)**: If `USB_HostInit` fails, `UsbHostTask::Init()` still spawns `UsbHostTask`, calling `USB_HostEhciTaskFunction(nullptr)` in an infinite loop.
  6. **Early TPU power / 10 ms EHCI debounce interaction**: `sentai_early_tpu_power(0/1)` (`sentai_power.cc:243-250`) invokes `GpioSet`/`GpioGet` (which takes FreeRTOS `g_mutex` pre-scheduler!) and leaves `EdgeTpuTask::enabled_count_ == 0`, while `HandleSetPowerRequest` (`edgetpu_task.cc:167-177`) releases reset even after a 200 ms PGOOD timeout. Meanwhile `USB_HOST_EHCI_PORT_CONNECT_DEBOUNCE_DELAY` was cut 10× (101 ms → 10 ms, `usb_host_config.h:30`); while soldered on-board, a slow cold-temp TPU supply ramp or crystal start can glitch D+/D- within 10 ms, triggering the broken DFU retry path above.
- **Evidence**:
  ```cpp
  // libs/tpu/edgetpu_task.cc:198-206
  ret = USB_HostEdgeTpuSetInterface(class_handle(), interface_handle(), 0,
                                    SetInterfaceCallback, this);
  if (ret != kStatus_USB_Success) {
    SetNextState(EdgeTpuState::kError);
  }
  EdgeTpuManager::GetSingleton()->NotifyConnected(
      reinterpret_cast<usb_host_edgetpu_instance_t *>(class_handle())); // called even on error!
  ```
  ```cpp
  // libs/tpu/edgetpu_dfu_task.cc:281-284
  if (!read_back_data()) {
    SetReadBackData(static_cast<uint8_t *>(malloc(apex_firmware_bin_len)));
  }
  ```
- **Concrete Fix**:
  1. In `EdgeTpuDfuTask`: reset `bytes_transferred_ = 0`, `current_block_number_ = 0`, and `free()` + null `read_back_data_` in `kAttached`, `kUnattached`, and `kError`; check `malloc` return (or use a static buffer) and transition to `kError` on null.
  2. In `EdgeTpuTask::HandleNextState(kSetInterface)`: move `NotifyConnected()` into the `else` branch (or `GetStatusCallback` on `kConnected`), and clear `device_handle_`/`class_handle_` on detach.
  3. In `UsbHostTask::Init()`: abort task creation and log an error if `host_handle_ == nullptr`.
  4. In `sentai_early_tpu_power()`, write the GPIO registers directly (no pre-scheduler mutex) or guard `GpioSet` against pre-scheduler mutex use, and add a retry power-cycle in `EdgeTpuManager::OpenDevice()` if enumeration/DFU fails (handling cold-temp 10 ms debounce misses gracefully).

---

### M8. No I2C bus recovery (9-clock SCL toggle) on I2C1, I2C5, I2C6; unchecked `LPI2C_RTOS_Init`; `portMAX_DELAY` transfer wait
- **Severity**: MAJOR
- **Location**: `libs/base/main_freertos_m7.cc:505-600`, `third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_lpi2c_freertos.c:118`
- **Tag**: `VERIFIED`
- **What can go wrong in the field (Likelihood: Medium — any WDOG reset or brown-out mid-I2C read)**:
  1. If a watchdog reset, fault reset, or brown-out interrupts an I2C read from the IMU (I2C5), PMIC (I2C6), or OV5640 camera (I2C1) while the slave is driving an ACK or `0` data bit, the slave holds SDA low indefinitely across the MCU reset. Setting `pinLowTimeout_ns = 20000000U` (`main_freertos_m7.cc:509, 549`) bounds each transfer from hanging, **but never recovers the bus** — every subsequent IMU/PMIC/camera I2C transaction fails until a full power cut removes VDD from the slave. (Note: I2C5's IMU rail is `VDD_1V8_AON` from the PMIC, which stays powered across warm resets!)
  2. Return values of `LPI2C_RTOS_Init()` for I2C5 (`:510`) and I2C6 (`:550`) are ignored. If init fails (e.g. semaphore creation failure) or an LPI2C IRQ ever fails to complete, `LPI2C_RTOS_Transfer()` (`fsl_lpi2c_freertos.c:118`) blocks on `xSemaphoreTake(handle->semaphore, portMAX_DELAY)` indefinitely.
- **Evidence**:
  ```cpp
  // libs/base/main_freertos_m7.cc:510-511, 550-551
  LPI2C_RTOS_Init(&g_i2c5_handle, reinterpret_cast<LPI2C_Type*>(LPI2C5_BASE),
                  &config, CLOCK_GetFreq(kCLOCK_OscRc48MDiv2));
  ...
  LPI2C_RTOS_Init(&g_i2c6_handle, reinterpret_cast<LPI2C_Type*>(LPI2C6_BASE),
                  &config6, CLOCK_GetFreq(kCLOCK_OscRc48MDiv2));
  ```
- **Concrete Fix**:
  1. Add an `I2cBusRecover(scl_pin, sda_pin)` helper called at boot (before muxing pads to LPI2C) and on `kStatus_LPI2C_PinLowTimeout`: temporarily configure SCL/SDA as open-drain GPIO, check if SDA is low, toggle SCL up to 9 cycles at ≤100 kHz until SDA releases, issue a STOP condition, then restore LPI2C mux.
  2. Check `LPI2C_RTOS_Init()` returns for I2C5/I2C6 (log and mark bus unavailable on failure) and patch `fsl_lpi2c_freertos.c:118` to use a bounded semaphore timeout (e.g. `pdMS_TO_TICKS(100)`), aborting the master transfer on timeout.

---

## MINOR Findings

### m1. Operator precedence bug in `EdgeTpuTask::USBHostEvent` masks `USB_HostRemoveDevice` error code
- **Severity**: MINOR | **Location**: `libs/tpu/edgetpu_task.cc:94-98` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low — diagnostics loss)**: `if (auto status = USB_HostRemoveDevice(host_handle, this->device_handle()) != kStatus_USB_Success)` parses as `status = (USB_HostRemoveDevice(...) != kStatus_USB_Success)`, assigning `bool` (`1`) to `status` and printing `error: 1` instead of the real `usb_status_t`.
- **Evidence**: `libs/tpu/edgetpu_task.cc:94-97`.
- **Fix**: `if (auto status = USB_HostRemoveDevice(host_handle, this->device_handle()); status != kStatus_USB_Success)`.

### m3. Vendor SDK `memset(handle, 0, sizeof(handle))` zeroes only 4 bytes instead of `sizeof(*handle)`
- **Severity**: MINOR | **Location**: `third_party/nxp/rt1176-sdk/components/flash/nand/flexspi/fsl_flexspi_nand_flash.c:164` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low — `nand_handle` is global BSS today)**: `sizeof(handle)` is the pointer size (4 bytes), not `sizeof(*handle)`. Any future stack-allocated or re-initialized `nand_handle_t` retains uninitialized fields (`bytesInPageDataArea`, etc.).
- **Evidence**: `memset(handle, 0, sizeof(handle));` at line 164.
- **Fix**: Patch to `memset(handle, 0, sizeof(*handle));`.

### m5. `BOARD_INIT_TICK(0)` reads `SNVS->LPSRTCLR` before `CLOCK_EnableClock(kCLOCK_Snvs)`
- **Severity**: MINOR | **Location**: `libs/nxp/rt1176-sdk/board_hardware.c:237` vs `apps/elf_loader/elf_loader.cc:292` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low — Boot ROM currently leaves SNVS clock ungated)**: Reading `SNVS->LPSRTCLR` before explicitly enabling `kCLOCK_Snvs` would BusFault if any boot path left the SNVS LPCG gated.
- **Evidence**: `BOARD_INIT_TICK(0);` (`board_hardware.c:237`) runs inside `BOARD_InitHardware(false)` (`elf_loader.cc:286`) before `CLOCK_EnableClock(kCLOCK_Snvs);` (`elf_loader.cc:292`).
- **Fix**: Call `CLOCK_EnableClock(kCLOCK_Snvs);` as the first line of `BOARD_InitHardware()`.

### m2. `USB_HostEdgeTpuControl` sets `controlTransferStatus` to `USB_EDGETPU_TRANSFER_BUSY` instead of `READY` on completion and error
- **Severity**: MINOR | **Location**: `libs/tpu/usb_host_edgetpu.c:711, 743` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low today — flag is not currently checked before submit, but latent hazard)**: Both `USB_HostEdgeTpuControlPipeCallback` (`:711`) and the `USB_HostSendSetup` error path (`:743`) set `controlTransferStatus = USB_EDGETPU_TRANSFER_BUSY` instead of `USB_EDGETPU_TRANSFER_READY`.
- **Fix**: Set `USB_EDGETPU_TRANSFER_READY` at lines 711 and 743.

### m9. `fx_sd_driver::dma_safe()` checks 32-byte alignment only, not non-DMA-accessible M7 TCM range
- **Severity**: MINOR | **Location**: `libs/base/fx_sd_driver.cc:57-59` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low today — FileX media buffers and FreeRTOS stacks live in SDRAM; latent if any caller passes a 32-byte-aligned static DTCM buffer)**: On i.MX RT1176, USDHC1 ADMA2 cannot access M7-private ITCM (`0x00000000..0x0003FFFF`) or DTCM (`0x20000000..0x2003FFFF`), as documented in `MIMXRT1176xxxxx_cm7_ram_mp.ld:62-63`.
- **Evidence**: `return (reinterpret_cast<uintptr_t>(p) & 31u) == 0u;` (`fx_sd_driver.cc:58`).
- **Fix**: Require `const uintptr_t a = reinterpret_cast<uintptr_t>(p); return (a & 31u) == 0u && a >= 0x20200000u;` so TCM pointers automatically use the non-cacheable bounce buffer.

### m4. Unchecked `xTaskCreate` for `s_btn_task` risks null-handle `vTaskNotifyGiveFromISR` crash
- **Severity**: MINOR | **Location**: `examples/sentai_runtime/sentai_runtime.cc:1563-1582` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low)**: If `xTaskCreate` fails, `s_btn_task` stays `nullptr`, yet `GpioConfigureInterrupt` is still registered and a button press calls `vTaskNotifyGiveFromISR(nullptr, &woken)` → `configASSERT` crash.
- **Fix**: Register `GpioConfigureInterrupt` only if `xTaskCreate(...) == pdPASS && s_btn_task != nullptr` (and guard `if (s_btn_task)` inside the ISR).

### m6. `UsbDeviceTask::AddDevice()` writes into `composite_descriptor_` without bounds checking
- **Severity**: MINOR | **Location**: `libs/usb/usb_device_task.cc:191-194` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low — static descriptor set today; latent heap/BSS corruption if descriptors grow)**: `composite_descriptor_size_ += descriptor_data_size; memcpy(composite_descriptor_.data() + old_size, ...)` never verifies `composite_descriptor_size_ <= composite_descriptor_.size()`.
- **Fix**: Check `old_size + descriptor_data_size <= composite_descriptor_.size()` before copying and return `bool` / log error on overflow.

### m8. `fat32_clean_bit()` silently ignores FAT2 write failure
- **Severity**: MINOR | **Location**: `libs/base/fx_user_fs.cc:363-369` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low)**: `(void)FxSdWrite(fat0 + spf, ...)` ignores a failure updating FAT copy 2, leaving FAT1 and FAT2 clean-shutdown bits inconsistent after a write error.
- **Fix**: Check the return value and log `SERR_LFX_CLEAN_BIT_IO` / return `-1` on failure.

### m7. `BOARD_USDHC1ClockConfiguration()` re-runs `CLOCK_InitSysPll2()` and `CLOCK_InitPfd()` post-scheduler without locking
- **Severity**: MINOR | **Location**: `third_party/modified/nxp/rt1176-sdk/sdmmc_config.c:67-68` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low today — `CLOCK_InitSysPll2` early-returns when `ssEnable == false` and PLL2 is already up; fragile because SEMC/SDRAM runs off `SYS_PLL2_PFD1`)**: Calling PLL2/PFD2 init from `sd_init` task while SDRAM and other tasks are live is unnecessary since `clock_config.c:383, 392` already initialized `SYS_PLL2` and `SYS_PLL2_PFD2`.
- **Fix**: Configure only `kCLOCK_Root_Usdhc1` in `BOARD_USDHC1ClockConfiguration()` when PLL2/PFD2 is already enabled.

### m10. `ConsoleM7::Write()` performs unchecked `new uint8_t[size]` on every `printf`
- **Severity**: MINOR | **Location**: `libs/base/console_m7.cc:103-110` | **Tag**: `VERIFIED`
- **Field Impact (Likelihood: Low-Medium under heap fragmentation/OOM)**: Every `printf` allocates from SDRAM heap via `new uint8_t[size]` without null-check (`-fno-exceptions`), violating `embeded.md` §3.1 (zero dynamic allocation in drivers/logging) and risking `memcpy(nullptr, ...)` or `abort()` during low-memory fault reporting.
- **Fix**: Replace per-message heap allocation with a static ring buffer (e.g. 8–16 KB) protected by a critical section, dropping newest/oldest bytes cleanly when full.

---

## Boot-Time Optimization Ideas (Zero Robustness Compromise)

The following optimizations cut wake-to-ready latency without reducing timing margins, integrity checks, or watchdog protection:

1. **Skip redundant PLL + SEMC + NAND re-initialization in `sentai_runtime::BOARD_InitHardware()` when handed off from `elf_loader`** (~30–60 ms saved):
   - Today both `elf_loader` and `sentai_runtime` run full `BOARD_InitBootClocks()`, `BOARD_InitSEMC()`, and `BOARD_InitNAND()` (including the 4× page-0 NAND self-tests!).
   - Once `C5` (clean loader handoff) is fixed, `sentai_runtime` can verify that `ARM_PLL` / `SYS_PLL2` / `SEMC->BR[0]` are already configured to the expected frequencies/values and skip re-resetting SEMC and re-probing NAND (also removing the dangerous SDRAM-reset-while-running-from-SDRAM hazard). Fall back to full init on cold/JTAG/SDP direct-RAM launch.
2. **Replace byte-at-a-time `-fno-builtin` `memcpy`/`memset` for 1.4 MB ELF copy and 5.6 MB `.sdram_bss` zeroing with 32-bit/64-bit word or eDMA loops** (~25–50 ms saved):
   - `toolchain-arm-none-eabi-gcc.cmake` passes `-fno-builtin`, and `.sdram_bss` zeroing (`board_hardware.c:267`) plus ELF segment loading (`elf_loader.cc:247`) copy/zero ~7 MB of SDRAM. An aligned 32-byte burst (`stmia`/4-word unrolled `uint64_t`) or eDMA mem-to-mem transfer saturates the 16-bit 166 MHz SEMC bus (~300 MB/s vs byte-loop bottlenecks) with identical determinism.
3. **Skip redundant `LfsInit()` in `sentai_runtime::real_main()` (or defer it lazily)** (~15–30 ms saved + reduces NAND wear/failure exposure):
   - `elf_loader` already mounted system LittleFS and loaded `/default.elf`. `sentai_runtime` uses FileX on microSD for all user files and logs; mounting system LittleFS synchronously in `real_main()` (`main_freertos_m7.cc:429`) before the scheduler only burns boot time and exposes the board to `C1`. Defer `LfsInit()` until an API explicitly accesses system NAND.
4. **Move `sentai_imu_init()` (~60 ms) off `app_main`'s critical path (run in parallel with `fs_boot` or lazily when needed)** (~60 ms saved to `Main()` / `boot_complete`):
   - `sentai_runtime.cc:1626` blocks `app_main` for ~60 ms probing the IMU solely to drive the 60 s diagnostic STAT LED blink code — delaying `coralmicro::Main()` (`OpenDevice()`). Moving the IMU probe into `fs_boot` (or after `Main()` starts opening the TPU) overlaps that 60 ms completely with TPU DFU/boot!
5. **Increase Edge TPU DFU chunk size from hardcoded 256 B to the device's `wTransferSize` (up to 4 KB) while keeping read-back verify** (~40–80 ms saved):
   - `edgetpu_dfu_task.cc:262, 286` hardcodes `256U /* get from descriptor */`, requiring ~320+ control-transfer round-trips for the ~80 KB Apex firmware download + read-back. Using the descriptor's actual `wTransferSize` (e.g. 1024–4096 B) cuts USB control-stage overhead dramatically while preserving full firmware read-back verification.
6. **Keep `/tpu_mode` cached in a small checksummed SNVS/RTC/NAND slot or read early** (eliminates `M4` without stalling `Main()` on SD mount):
   - Lets `Main()` open the TPU at the exact configured performance mode immediately without waiting ~150+ ms for `fs_boot` to finish mounting the microSD card.
7. **On fast wake boots (battery / no USB host), skip `BOARD_InitCAAM()` if unused at boot and defer `sentai_crazy_init` / HTTP server until needed**:
   - Check whether `BOARD_InitCAAM()` (`board_hardware.c:270`) or `tcpip_init` / `DnsInit` are needed on battery-only stimulus-wake captures (where USB VBUS is absent or no host is attached); deferring non-essential subsystems on unattended battery wakes saves both boot milliseconds and active mW without weakening USB recovery on normal/plugged boots.

---

## Areas Checked and Found Clean

The following boot-path mechanisms were reviewed in detail and verified to be well-engineered:

- **Fault handler architecture (`examples/sentai_runtime/sentai_fault.cc`)**: Naked Cortex-M7 `HardFault`/`BusFault`/`MemManage`/`UsageFault` entry handlers capture the exact stacked frame (`PC`, `LR`, `CFSR`, `BFAR`, `r0`) without corrupting registers, write into a dedicated DTCM `.noinit.$crash_text` slot (surviving warm reset without SDRAM refresh), and reset via `AIRCR.SYSRESETREQ`. `vApplicationStackOverflowHook` (`sentai_runtime.cc:1302-1320`) correctly avoids RTOS/printf calls in PendSV handler context.
- **Storage-mode loop breaker (`libs/base/main_freertos_m7.cc:380-426`)**: Uses DTCM `BootPersist` with `magic` + `~magic` complement validation and `kMaxStorageAttempts = 3` so a broken storage-mode boot automatically falls back to default mode without requiring a physical reset.
- **FileX user partition safety & boot-mount bounding (`libs/base/fx_user_fs.cc`)**:
  - `validate_boot_sector()` rejects corrupt/foreign BPBs before calling `fx_media_open`.
  - Auto-format is strictly gated to `is_blank_card()` (no `0x55AA` MBR/VBR signature AND sector 0 readable); foreign/damaged volumes drop cleanly to SAFE MODE instead of wiping user data.
  - `try_mount_existing()` clears the FAT32 clean-shutdown bit *before* `fx_media_open` so a crash during mount forces a full FAT recount on the next boot; `FxUserUnmountClean()` flushes, closes media, and sets the bit only on clean shutdown.
  - `FxUserBootMount(20000u)` bounds mount time with `FxSdAbortSet(1)` + `reap_stuck_mount` (note: will work reliably once `C6` in `SD_PollingCardStatusBusy` is fixed).
- **SD block driver bounds & alignment (`libs/base/fx_sd_driver.cc`)**: Explicit `lba_range_ok()` prevents out-of-range sectors from triggering hardware data timeouts; consecutive error threshold (`FX_SD_MAX_CONSECUTIVE_ERRORS`) marks a lost card not-ready; unaligned transfers are cleanly chunked through a 32-byte-aligned non-cacheable bounce buffer; `BOARD_USDHC_Errata()` applies NXP ERR050396.
- **Power-off pre-teardown refusal & LPCR synchronization (`examples/sentai_runtime/sentai_power.cc`)**:
  - `sentai_power_off()` validates sensor arming, SRTC alarm, `GPR_Z_DIS`, and `WAKEUP` pin level *before* tearing down detection or unmounting the SD card — refusing cleanly with `SERR_SYS_PWR_ARM_FAIL` on any error.
  - `lpcr_update()` waits (bounded) for 32 kHz LP-domain read-back sync on every `SNVS->LPCR` write, preventing lost RMWs (W27-A5).
  - `GPIO13->IMR = 0` + `ISR = 0xFFFFFFFFu` cleanly quiesces SNVS pin interrupts, and `kMaxSleepS = 3600u` guarantees a periodic wake fallback when `wake_s == 0`.
- **`.sdram_noinit` placements (`sentai_fs_cache.cc`, `sentai_httpd.cc`, `sentai_fs_task.cc`)**: Checked `s_buf` (4 MB), `g_post_buf` (1 MB), and `g_resp_buf` (1 MB); all three are pure scratch buffers gated by zero-initialized length/state variables (`s_len`/`s_open`, `g_post_buf_len`, `s_slot_state`) and are never read before being written.
- **CameraTask boot init (`libs/camera/camera.cc:703-720, 829-836`)**: `CameraTask::Init()` and `TaskInit()` only configure GPIOs and explicitly power sensors OFF at boot without blocking on I2C; `GetFrame()` and `VideoConvert()` have bounded waits.
- **Reset path (`libs/base/reset.cc`)**: `ResetToFlash()` cleanly uses `NVIC_SystemReset()` without entering ROM SDP.
