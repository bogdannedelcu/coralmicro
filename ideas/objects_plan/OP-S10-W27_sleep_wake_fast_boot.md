# OP-S10-W27 — Sleep / wake and fast boot: module contract

Scope: `examples/sentai_runtime/sentai_power.cc` (`sentai.sys.power_off`, wake record, boot stamps),
the fast path of `apps/elf_loader`, the clean dismount in `libs/base/fx_user_fs.cc`.
Measurements and the full history, mistakes included: `examples/sentai_runtime/experiments/s279_deep_sleep_capture/README.md`.
Rules applied: `examples/sentai_runtime/agent/embeded.md` (section numbers below refer to it).

## 1. Fault model (s.1.1)

| Fault | Worst consequence | Detection | Reaction |
|---|---|---|---|
| Wake source cannot be armed (IMU / mic do not answer, SRTC alarm does not read back, LPCR write does not synchronise) | board powers off with nothing to wake it = hand on the plug (s.10 violation) | every step checked before any teardown | refuse, `E:0F21`, negative return, nothing changed |
| WAKEUP pin already low when arming | immediate wake loop, or a missed edge and a sleep until the alarm | pin level read before teardown and again before the rails are cut | before: refuse (`E:0F21:5`); after teardown: reset instead of power-off, boot reports the wake |
| PMIC does not cut the rails after TOP | task stuck with the card dismounted and GPIO13 masked | bounded wait 2 s | `E:0F22`, controlled reset |
| Sensor never fires during a motion/sound-only sleep | board off for good | none possible while off | every sleep carries an SRTC alarm (1 h when none was asked) |
| GPIO13 pin interrupt left enabled (WAKEUP, USER button, IO08) | PMIC restarts at once: POR, rails never drop | was the original failure (`Reset reason 0x00010001`) | all GPIO13 interrupts masked, only IO00 re-enabled on request |
| Power lost without a clean dismount | FSINFO free count stale | FAT32 clean-shutdown bit absent at mount | FileX recounts the FAT (0.5-0.65 s), files protected by the FileX journal |
| Clean-shutdown bit cannot be read / written | recount skipped wrongly | I/O status | treated as dirty, `E:0D3A` |
| Loader or application hangs on the fast path (no USB there) | no USB, no way to reflash | WDOG1 20 s armed by the loader on that path | reset; the one-shot marker is already cleared, next boot has the 1 s USB window |
| Application dies before boot-complete | fast path taken again with a bad image | marker is set only at boot-complete | next boot takes the normal path |
| Quad NAND read returns wrong data | corrupted application image | page 0 read both ways at every init, compared | stay on the single-line read |

## 2. Execution model (s.1.2)

- `sentai_power_off` runs in the caller's task (REPL today). No ISR is involved. It blocks: IMU / mic
  configuration (I2C, bounded by the bus timeout), pipeline stop, card dismount, 300 ms settle, then at
  most 2 s waiting for the rails.
- `sentai_power_boot_snapshot` runs first in `app_main` (post-scheduler), before `sentai_imu_init`,
  because it reads the IMU's latched wake flag with a raw register read.
- Loader fast path: `main()` before the scheduler reads SNVS LPGPR0, clears the one-shot bit, arms WDOG1,
  leaves USB down; the USB task suspends itself; `elfloader_main` loads `/default.elf`.
- SD mount: task `fs_boot` (priority of `app_main`) runs the mount and the card-dependent boot steps;
  `main.py` waits on `sentai_fs_boot_wait` (25 s bound).
- Shared state: SNVS LPGPR0 (marker + armed sources) written by the application and by the loader, never
  concurrently (different boot phases). GPIO13 IMR/ISR written only in `sentai_power_off`.

## 3. Recovery model (s.1.3)

1. Refuse before teardown (levels 1-2 do not apply: nothing is retried, the caller decides).
2. After the point of no return there are two exits only: rails off, or controlled reset (level 6) with
   `E:0F22` when the PMIC did not switch off, or without an error code when a wake was already pending.
3. Fast-path hang: WDOG1 reset, then the normal boot path with USB.
4. Unclean power loss: FAT recount on the next mount.

## 4. Safe state (s.1.4)

"Powered off, alarm armed": pipeline stopped, boot log flushed, FileX media closed and the volume marked
clean, GPIO13 interrupts masked except the requested WAKEUP pin, USER button pad on its SNVS pull-up,
PMIC rails off. Reached from a running system in about 0.4 s plus the pipeline stop. If it cannot be
reached the system resets within 2 s; it never stays half torn down.

## 5. Anomalies found and their disposition (s.6.4)

| ID | Anomaly | Disposition |
|---|---|---|
| W27-A1 | GPIO13 (SNVS domain) pin interrupts stay enabled across a power-off request | fixed in `sentai_power.cc` |
| W27-A2 | `ENABLE_TEMP_SENSOR` 0 (cd0a5114): wake comes 40-60 s late whatever the alarm | set back to 1; mechanism NOT understood, idle-power cost not measured |
| W27-A3 | `ResetToFlash()` was an SNVS TOP power cycle; left the board in the ROM serial downloader once the WAKEUP line was quiet | now `NVIC_SystemReset()` |
| W27-A4 | `FX_MAX_SECTOR_CACHE` 8, sized for the retired 2 KB-sector NAND backend | 256 |
| W27-A5 | SD init slept 400 ms (SDK power-on default) + 100 ms (debounce of a card-detect switch the board does not have) | 5 ms / 0 ms |
| W27-A6 | FileX fault-tolerant enable recounts the whole FAT at every mount | skipped on a clean volume (FAT32 clean-shutdown bit) |
| W27-A7 | SPI NAND read on one data line at 24 MHz | quad read + crystal-locked 48 MHz (`SYS_PLL3/10`), self-tested with 24 MHz 1-bit fallback |
| W27-A8 | `UsbDeviceTask::Init` slept 50 ms; `EdgeTpuManager::OpenDevice` polled every 100 ms | 5 ms; 2 ms |
| W27-A9 | The tick clock loses time while the SD host is busy (1.05 s reported for 1.58 s) | mount timed with GPT1; cause not investigated |
| W27-A10 | `power_off` did not sync the card | clean dismount added |
| W27-A11 | SIM target does not link (28 undefined references, none from W27) | OPEN, OP-S10-W27-T7 |

## 6. SOUP impact (s.6.2)

Five idempotent patches, applied at configure by `scripts/apply_sdk_patches.sh`, each documented in
the README of its patch directory: `patches/coralmicro-rt1176-sdk/0010-flexspi-nand-quad-read.patch`,
`0011-ehci-connect-debounce-overridable.patch`, `0012-sd-polling-busy-bound.patch`,
`0013-flexspi-nand-wait-busy-timeout.patch`, `patches/filex/0001-fault-tolerant-enable-trust-clean-fsinfo.patch`
(submodules pinned at rt1176-sdk c1e45c83 and filex bb6e295).  No new SOUP component.

## 7. Residual risks and what is not covered

- A real motion wake and a real sound wake have not been exercised; `wake_reason` = "motion" / "sound" is
  untested code.
- The fast path cannot be exercised by a RAM load; a loader change is only proven by a boot from flash.
  Three loader mistakes needed a hand on the plug before WDOG1 was armed on that path.
- `power_off` is not supervised (no deadline supervision entry) and the pipeline stop is not bounded here.
- Subsystems are not shut down in strict reverse-init order (s.9): camera and TPU are left to the rail cut.
- Diagnostic coverage is not quantified.
