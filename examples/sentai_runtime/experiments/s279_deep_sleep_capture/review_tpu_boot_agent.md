# Edge TPU Bring-Up Latency Analysis (EXP-s279)

**Scope:** Read-only root-cause investigation of why the on-board Google Coral Edge TPU ("Beagle" / Apex) takes ~0.8 s after power-up (1,157 ms from loader start on build 1832) to become usable on the NXP i.MX RT1176 SentAI board, whether `apex_latest_multi_ep_bin.c` differs from `apex_latest_single_ep_bin.c`, whether the 8051 firmware blob can be patched, and what host-controlled levers can shorten bring-up.

**Notation:** Every claim below is labeled as a **Verified fact** (backed by `file:line` or byte-exact disassembly of the local binaries) or an **Inference** (clearly marked, with a falsifiable hardware experiment).

---

## Executive Summary

1. **The ~0.6 s firmware boot is NOT PLL lock, memory init, or USB 3.0 link training — it is a hardcoded 300,000-iteration software busy-wait loop inside the downloaded 8051 USB firmware (`apex_latest_single_ep_bin.c:803-810`).**
   - Immediately after soft-disconnecting USB (`XDATA[0x8000] = 0x00008000`) in `main()`, the 8051 firmware calls subroutine `0x24CC`, which executes `for (volatile uint32_t xdata i = 0; i < 300000; i++);` (`0x000493E0` at offsets `0x24D6..0x24DD`, `apex_latest_single_ep_bin.c:803-804`) before writing `0x00004000` (USB soft-connect) to `0x8000`.
   - With `CKCON (0x8E) = 1` (1-cycle `MOVX` stretch, set at `0x25DB`) and the default 250 MHz 8051 clock (`ScuCtrl3` reset value `0x80050410`, bit 31 `rg_8051_clk_250m = 1`, `beagle_csr_helper.h:440,545`), 300,000 iterations of the 114-machine-cycle XDATA loop on a 4-clock/MC DW8051 core take **547 ms** — matching the host-subtracted silicon measurement (**541–542 ms** across builds 1830, 1831, and 1832).
2. **Host-side EHCI port reset adds ~194 ms of hidden busy-wait across three `PORTSC1.PR` (~50 ms each) pulses.**
   - Earlier estimates assumed the host attach share was ~21 ms (10 ms debounce + 11 ms reset delay). Reading `usb_host_ehci.c:3891-3972` reveals `USB_HostEhciPortChange` also spins on `while (PORTSC1 & USBHS_PORTSC1_PR_MASK)` (~50 ms USB 2.0 root-hub reset) + 1 ms CSC clear = **~72 ms per attach** (paid twice: DFU attach and runtime attach), plus a third **~50 ms** `PORTSC1.PR` spin inside `USB_HostEhciResetBus` (`edgetpu_dfu_task.cc:320`, `usb_host_ehci.c:3535-3543`) that accounts for ~50 ms of the measured 57.3 ms `[5] -> [11]` detach interval.
   - Subtracting 72 ms (build 1831/1832) or 163 ms (build 1830, 101 ms debounce) from the raw `tpu_timeline.log` measurements yields invariant chip-internal times: **~125–126 ms** (TPU Boot ROM cold boot) and **~541–542 ms** (8051 firmware boot).
3. **`apex_latest_multi_ep_bin.c` vs `apex_latest_single_ep_bin.c`: NO boot-time advantage (actually ~5 ms slower).**
   - Disassembly of both blobs proves their startup (`main()`), SCU reset pulse, USB controller init, USB 2.0/3.0 descriptor tables (256 B byte-for-byte identical), and the exact `300,000`-iteration (`0x000493E0`) connect delay loop (`apex_latest_multi_ep_bin.c:914-922`) are **instruction-for-instruction identical**. `multi_ep` is 1,334 bytes larger (48 vs 43 blocks of 256 B), making DFU download + verify ~5 ms slower.
4. **Firmware blob patching looks feasible and safe to test.**
   - Both `.bin` blobs are raw Keil C51 8051 images from offset `0x0000` (`LJMP`) to the final instruction byte (`CLR bit_0x20; RET`). There is no file header, no DFU 1.1 suffix, no CRC32, and no cryptographic signature. Because the firmware lives only in volatile 8051 RAM (`tinycoral/NOTES.md:6`), testing a 4-byte patch of `0x000493E0` -> `0x00002710` (10,000 ≈ 18 ms) is non-destructive and immediately reversible.
5. **Combined bring-up target:** Patching the 8051 delay loop (~520 ms) + moving TPU power-on/reset-release into `apps/elf_loader` to hide the 126 ms ROM boot behind the 151 ms NAND ELF read (~126 ms) + skipping DFU read-back (~22 ms) + trimming soldered-board debounce 10 → 1 ms (~18 ms) projects **~1,157 ms → ~470 ms** after loader start (TPU ready right alongside SD mount at 455 ms).

---

## 1. Verified Facts (with `file:line` citations)

### 1.1 Exact Build 1830–1832 Timeline Breakdown (Correcting Host vs. Chip Attribution)

From `/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s279_deep_sleep_capture/tpu_timeline.log:117-323`, `boot_timeline_b1832.log:15-17`, and `libs/tpu/edgetpu_manager.cc:43-59,113-160`:

In `OpenDevice()` (`edgetpu_manager.cc:129-149`), the host polls `USB_OTG2->PORTSC1.CCS` every 2 ms from the application task (`kAppTaskPriority = configMAX_PRIORITIES - 2`, `libs/base/tasks.h:39`). However, `UsbHostTask` runs at higher priority (`kUsbHostTaskPriority = configMAX_PRIORITIES - 1`, `libs/base/tasks.h:41`) and executes `USB_HostEhciPortChange` (`usb_host_ehci.c:3891-3972`) using **polling busy-waits** (`USB_HostEhciDelay` on `FRINDEX`, `usb_host_ehci.c:1833-1840`, plus `while (PORTSC1 & USBHS_PORTSC1_PR_MASK)` at `:3953-3955`). Therefore, `OpenDevice()` is starved for the entire duration of `USB_HostEhciPortChange` and records `[10]` (`PORT: first connect`) and `[12]` (`PORT: second connect`) **after** the host port-change busy-wait completes:

- CSC clear busy-wait: **1 ms** (`usb_host_ehci.c:3916`)
- Connect debounce loop: **101 ms** on build 1830 (`usb_host_ehci.h:125`), **10 ms** on builds 1831–1832 (`third_party/modified/nxp/rt1176-sdk/usb_host_config.h:30`, `patches/coralmicro-rt1176-sdk/0011-ehci-connect-debounce-overridable.patch:1-16`)
- Hardware USB 2.0 root-port reset `PORTSC1.PR`: **~50 ms** (`usb_host_ehci.c:3952-3955`; standard USB 2.0 `T_DRSTR` hardware-timed reset on i.MX USBHS)
- Post-reset recovery delay `USB_HOST_EHCI_PORT_RESET_DELAY`: **11 ms** (`usb_host_ehci.h:128`, `usb_host_ehci.c:3965`)
- **Total `USB_HostEhciPortChange` busy-wait per attach:** **~163 ms** (build 1830) / **~72 ms** (builds 1831–1832).

In addition, on builds 1831–1832:
- `sentai_early_tpu_power(0)` turns `kEdgeTpuPmic` on right after `GpioInit()` (`main_freertos_m7.cc:361`, `sentai_power.cc:243-245`, `boot_timeline_b1832.log:17` stamp 10 = **214 ms**).
- `sentai_early_tpu_power(1)` releases `kEdgeTpuReset` right after `UsbHostTask::Init()` (`main_freertos_m7.cc:496`, `sentai_power.cc:246-248`, `boot_timeline_b1832.log:17` stamp 12 = **232 ms**), recording `g_tpu_boot_ticks[1]`.
- **Minor profiling/delay bug found:** When `OpenDevice()` runs later at 298.37 ms (`edgetpu_manager.cc:113-115`), `std::make_shared<EdgeTpuContext>()` calls `EdgeTpuTask::SetPower(true)` (`edgetpu_manager.cc:65`), which **unconditionally** sleeps `vTaskDelay(pdMS_TO_TICKS(10))` (`edgetpu_task.cc:175`, because `enabled_count_` was still 0), and then `edgetpu_manager.cc:115` **overwrites** `g_tpu_boot_ticks[1]` with 307.53 ms! That is why `tpu_timeline.log` appeared to show `123 ms` from `[1]` to `[10]` on build 1832 when reset was actually released 75.5 ms earlier at 232 ms.

With that corrected, builds 1830, 1831, and 1832 agree to **within 1 ms**:

| Phase | Build 1830 (101 ms deb., late pwr) | Build 1832 (10 ms deb., early pwr) | True Owner & Breakdown |
|---|---:|---:|---|
| Reset released -> `[10]` first connect | 288.36 ms (359.8 -> 648.1) | 198.60 ms (232 -> 430.6) | **~125–126 ms TPU Boot ROM** + **163 / 72 ms host EHCI** |
| `[10]` -> `[2]` DFU attached | 2.66 ms | 2.69 ms | Host USB enumeration (`GetDes8..SetCfg`) |
| `[2]` -> `[3]` FW download | 23.35 ms | 23.28 ms | Host DFU (`edgetpu_dfu_task.cc:252-279`) |
| `[3]` -> `[4]` Read-back verify | 21.61 ms | 21.73 ms | Host DFU (`edgetpu_dfu_task.cc:280-303`) |
| `[4]` -> `[5]` DFU_DETACH cb | 0.06 ms | 0.06 ms | Host `DFU_DETACH` control transfer (`:304-310`) |
| `[5]` -> `[11]` PORT disconnect | 57.31 ms | 57.25 ms | **~50 ms host `USB_HostEhciResetBus` (`PORTSC1.PR`)** (`:320`) + ~7 ms TPU jump & `0x8000=0x8000` + poll |
| `[11]` -> `[12]` PORT second connect | 705.05 ms | 614.01 ms | **~541–542 ms TPU 8051 `300,000` delay loop** + **163 / 72 ms host EHCI** |
| `[12]` -> `[6]` Runtime attached | 2.44 ms | 2.47 ms | Host USB enumeration |
| `[6]` -> `[7]` -> `[8]` Published & noticed | 0.88 ms | 1.06 ms | `EdgeTpuTask` + 2 ms poll (`edgetpu_manager.cc:148`) |
| `[8]` -> `[9]` `TpuDriver::Initialize` | 3.66 ms | 3.66 ms | Host CSR init (~35 control xfers + 100 µs delay) |
| **Total from loader start** | **1,465.15 ms** | **1,156.83 ms** | |

---

### 1.2 DFU Protocol Comparison: `coralmicro` vs `tinycoral` vs `libedgetpu` vs `edgetpuxray`

| Aspect | `coralmicro` (`libs/tpu/edgetpu_dfu_task.cc`) | `libedgetpu` (`driver/usb/usb_dfu_commands.cc`, `usb_dfu_util.cc`, `usb_driver.cc`) | `tinycoral` (`coral/dfu.py`) | `edgetpuxray` (`connect.py`) |
|---|---|---|---|---|
| **Block size** | Hardcoded `256U /* get from descriptor */` (`edgetpu_dfu_task.cc:262,286`) | Parsed from DFU functional descriptor `wTransferSize` (`usb_dfu_commands.cc:175-176,428`) | Parsed from DFU functional descriptor `wTransferSize` (`dfu.py:16,27`; `NOTES.md:6` states 256 B) | Hardcoded `0x100` (`connect.py:119`) |
| **Pre-download GETSTATUS** | Yes, 1 extra `DFU_GETSTATUS` before block 0 (`edgetpu_dfu_task.cc:95,252-259`) | No (`usb_dfu_commands.cc:426-445`) | No (`dfu.py:27-29`) | No (`connect.py:119-121`) |
| **Per-block download** | `DFU_DNLOAD` (256 B) + `DFU_GETSTATUS` (`:260-271,132`); **ignores** `bStatus`, `bState`, and `bwPollTimeout` (`:98-113`) | `DFU_DNLOAD` + `DFU_GETSTATUS`; checks `bStatus==0`, `bState==dfuDNLOAD-IDLE` (`:440-466`); does **not** sleep `bwPollTimeout` | `DFU_DNLOAD` + `DFU_GETSTATUS`; asserts `status[0]==0` and `status[4]==5` (`:28-31`); no sleep | `DFU_DNLOAD` + `DFU_GETSTATUS` (`:120-122`); no sleep |
| **Zero-length final DNLOAD** | Sent (`:272-279`), **NO `DFU_GETSTATUS` after it** — jumps straight to `kReadBack` (`:145-147`) | Sent (`:431-443`) + **`DFU_GETSTATUS`** confirming `bState==dfuIDLE` (`:457-462`) | Sent (`:27-31`) + **`DFU_GETSTATUS`** confirming `status[4]==2` (`DFU_STATE_IDLE`) | Sent (`:124-126`) + `DFU_GETSTATUS` |
| **Read-back verify (`DFU_UPLOAD`)** | Always on (`:280-303`); calls **`DFU_GETSTATUS` after EVERY 256 B upload block** (`:167,296-303`) — doubles read-back control transfers! | Optional `skip_verify` flag (`usb_dfu_util.cc:59,88-92`; `usb_driver.cc:1474` passes `false`); **NO `DFU_GETSTATUS`** during upload (`usb_dfu_commands.cc:491-513`) | Optional `verify=True` (`dfu.py:21,32-36`); **NO `DFU_GETSTATUS`** during upload | Always reads 0x81 blocks, no compare, **NO `DFU_GETSTATUS`** (`connect.py:128-129`) |
| **`DFU_DETACH` after DFU download?** | **YES:** sends `USB_HostDfuDetach(handle, 1000)` (`edgetpu_dfu_task.cc:305`) — **truncated to `232` (`0xE8`) by NXP SDK bug!** (`usb_host_dfu.c:224` takes `uint8_t wvalue`!) | **NO!** `DfuDetach` is ONLY sent when device is already in app mode `18d1:9302` with `usb_always_dfu=true` (`usb_driver.cc:1399-1406`). After DFU download: **only USB port reset** (`usb_driver.cc:1478-1480`, `usb_dfu_util.cc:130-131`) | **NO!** Only `dev.reset()` (`dfu.py:38`) | **NO!** Only `dev.reset()` (`connect.py:131`) |
| **Post-DFU reset & re-enum** | `USB_HostEhciResetBus` (50 ms `PORTSC1.PR` spin) + `USB_HostDfuDeinit` + `USB_HostTriggerReEnumeration` (`edgetpu_dfu_task.cc:319-328`) | `libusb_reset_device` (`local_usb_device.cc:286-293`), then retry-open `18d1:9302` (or `Sleep(4)` in `usb_dfu_util.cc:36,138`) | `dev.reset()`, then `wait_for(0x18d1, 0x9302)` (`dfu.py:38-44`) | `dev.reset()`, `time.sleep(3)` (`connect.py:131-135`) |

Key bugs/inefficiencies found in `coralmicro`'s DFU & NXP host code:
1. **NXP SDK truncation bug (`third_party/nxp/rt1176-sdk/middleware/usb/host/class/usb_host_dfu.c:224,256`):** `USB_HostDfuControl` declares `uint8_t wvalue` (and `USB_HostDfuUpload` declares `uint8_t blockNum` at `:329`), silently truncating `uint16_t timeout = 1000` (`0x03E8`) passed by `edgetpu_dfu_task.cc:305` to `0xE8` (232 ms), and capping block numbers at 255 (harmless at 43–48 blocks, would break >64 KB blobs).
2. **Spurious `kGetStatusRead` (`edgetpu_dfu_task.cc:167,296-303`):** Adds 43 unnecessary `DFU_GETSTATUS` control transfers (~11 ms) during read-back.
3. **Spurious `DFU_DETACH` (`edgetpu_dfu_task.cc:304-310`):** Not sent by `libedgetpu` or `tinycoral` after DFU download, followed immediately by `USB_HostEhciResetBus` (`:320`).
4. **Questionable `USB_HostTriggerReEnumeration` (`edgetpu_dfu_task.cc:327`, `usb_host_devices.c:1188-1192`):** Immediately after `USB_HostEhciResetBus` returns, it restarts `kStatus_DEV_GetDes8` on the *existing* `device_handle` (whose control pipe still targets the old USB address, not address 0), right as the TPU executes soft-disconnect (`0x8000 = 0x8000`) and triggers a full `USB_HostDetachDevice` (`usb_host_ehci.c:4812-4818`) followed by fresh `USB_HostAttachDevice` (`:4822-4832`).

---

### 1.3 Offline 8051 Disassembly of `apex_latest_single_ep_bin.c` & `apex_latest_multi_ep_bin.c`

Verified byte-exact match between `coralmicro/libs/tpu/apex_latest_*_bin.c` and `/home/bogdan/work/ch569w/libedgetpu/driver/usb/apex_latest_*.bin`:
- `apex_latest_single_ep_bin.c`: **10,783 bytes** (`sha256: 3b07311b174b81fd...`), version string `"GUC-Ver:\x18\x09\x10\x05:END"` at offset `0x189B` (`apex_latest_single_ep_bin.c:542-543`), Keil C51 8051 image.
- `apex_latest_multi_ep_bin.c`: **12,117 bytes** (`sha256: f95e0b348e3a38e1...`), version string `"GUC-Ver:\x18\x09\x10\x03:END"` at offset `0x1DD1`, Keil C51 8051 image.

#### Decoded Startup Sequence of `apex_latest_single_ep.bin` (`0x0000` -> `main()` -> USB Connect)

1. **Reset vector (`0x0000`, `apex_latest_single_ep_bin.c:18`):** `02 1e 57` = `LJMP 0x1E57`.
2. **Keil C51 startup (`0x1E57..0x1EE2`):** Clears 128 B internal RAM (`0x00..0x7F`), sets `SP = 0xAE`, initializes Keil `?C_INITSEG` variables (a few microseconds), then `0x1E63: LJMP 0x25DB` (`main()`).
3. **`main()` (`0x25DB..0x262E`, `apex_latest_single_ep_bin.c:825-832`):**
   - `0x25DB`: `MOV 0x8E, #0x01` — sets DW8051 `CKCON` = 1 (`MOVX` stretch = 1 extra machine cycle).
   - `0x25DE..0x25EE`: writes `0x18091005` (`GUC-Ver`) to XDATA `0xA340` (`beagle_csr_offsets.h:1021-1030` shows `0x1A3xx` is the Beagle SCU CSR bank mapped at 8051 XDATA `0xA3xx`).
   - `0x25F1..0x25FC`: reads `XDATA[0xA30E]` bit 3 (= `scu_ctrl_0` bit 19 = `bt_bus_pwr_`, `beagle_csr_helper.h:372`) into `bit_0x21`.
   - `0x25FE`: `LCALL 0x2676` — pulses `XDATA[0xA314]` (`scu_ctrl_2`, `beagle_csr_offsets.h:1024`): writes `0x00008004` (`rg_rst_gcb | rg_rst_brg`), then `0x00000004` (releases bridge reset), then `0x00000000` (releases GCB reset) (`beagle_csr_helper.h:395,407`). Instantaneous (microseconds).
   - `0x2603`: `LCALL 0x2586` (`apex_latest_single_ep_bin.c:818-825`, USB controller init):
     - `0x2586..0x258A`: polls `XDATA[0x8005]` bit 2 until 1 (USB controller ready).
     - `0x2593..0x25A0`: writes `0x00008000` to `XDATA[0x8000]` — **USB soft-disconnect** (drops D+ pull-up -> host sees `CCS = 0` at `[11]`).
     - `0x25AB..0x25B9`: writes `0x0A4A0100` to `XDATA[0x8000]` (USB controller mode/PHY config).
     - `0x25C4..0x25D5`: writes `0x07370BFF` to `XDATA[0x8014]` (USB interrupt enable mask).
   - `0x2606`: `LCALL 0x262F` (`apex_latest_single_ep_bin.c:832-836`) — zeroes 256 B of XDATA (`0x0018..0x0117`) and initializes descriptor pointers. Instantaneous (~10 µs).
   - `0x260B`: **`LCALL 0x24CC` (`apex_latest_single_ep_bin.c:803-810`) — THE 540 ms BUSY-WAIT LOOP:**
     ```asm
     24CC: 90 01 bc  MOV DPTR,#0x01BC       ; XDATA 32-bit counter at 0x01BC
     24CF: 12 1a 80  LCALL 0x1A80           ; *(uint32_t xdata *)0x01BC = 0
     24D2: 00 00 00 00
     24D6: 7f e0     MOV R7,#0xE0           ; 32-bit limit = 0x000493E0 = 300,000 (decimal!)
     24D8: 7e 93     MOV R6,#0x93           ;   lines 803-804 of apex_latest_single_ep_bin.c
     24DA: 7d 04     MOV R5,#0x04
     24DC: 7c 00     MOV R4,#0x00
     24DE..24F0:     ; load *(uint32_t xdata *)0x01BC, LCALL 0x1A25 (u32 compare < 300000), JNC 0x2513
     24F2..2511:     ; load, add 1, store back to XDATA 0x01BC, SJMP 0x24D6
     2513..252B:     ; REG32(0x8000) = 0x00004000  <-- USB SOFT-CONNECT (asserts D+ pull-up!)
     ```
   - `0x260E`: `MOV IE, #0x84` (enables global + `EX1` USB interrupt) and enters the main polling loop (`0x2611..0x262C`).
   - Also in the main loop (`0x1EE3..0x1F68`): if `XDATA[0x8004]` bits `[6:4]` (link speed/state) stay 0 for `900,000` (`0x000DBBA0`) iterations (~1.5 s), the firmware writes `0x8000 = 0x00008000` (soft-disconnect) and calls `0x24CC` again (wait `300,000`, then soft-connect). That is the only other caller of `0x24CC`.
   - Also in the `EXT1` USB ISR (`0x0033..0x00CA`, `apex_latest_single_ep_bin.c:21-34`): on USB reset after runtime `DFU_DETACH` (`bit_0x33` & `bit_0x22`), it writes `0x8000 = 0x00008000`, busy-waits `900,000` (`0x000DBBA0`) iterations, then calls `0x28E0` (sets `scu_ctrl_4[1:0] = 2` at `XDATA[0xA31C]` to reboot into the DFU Boot ROM).

#### Cycle-Exact Verification of the 300,000-Iteration Loop (**Verified disassembly + cycle model**)
- One iteration of `0x24D6..0x2511` (including `LCALL 0x1A25` and `LCALL 0x1A5B`) executes 68 instructions = **102 classic-8051 machine cycles** + **12 `MOVX` stretch cycles** (`CKCON=1` at `0x25DB`) = **114 machine cycles/iteration**.
- At the chip's power-on reset 8051 clock of **250 MHz** (`ScuCtrl3` reset default `0x80050410`, bit 31 `rg_8051_clk_250m = 1`, `beagle_csr_helper.h:440,545`) on a standard 4-clock/MC ASIC 8051 (e.g. Synopsys DW8051):
  `300,000 × 114 × 4 / 250,000,000 Hz = 547.2 ms`.
- **Measured on board** (`[11] -> [12]` minus host `USB_HostEhciPortChange` busy-wait):
  - Build 1830: `705.05 − 163 = 542 ms`
  - Build 1831: `613.04 − 72 = 541 ms`
  - Build 1832: `614.01 − 72 = 542 ms`
- **Conclusion:** Virtually **100%** of the measured ~542 ms post-detach chip boot time is this single hardcoded software delay loop (`0x24CC`), written conservatively by GUC so desktop OS USB hub drivers reliably detect SE0 disconnect between `1a6e:089a` and `18d1:9302`.

#### Explicit Comparison: `apex_latest_multi_ep_bin.c` vs `apex_latest_single_ep_bin.c`

| Property | `apex_latest_single_ep_bin.c` | `apex_latest_multi_ep_bin.c` | Boot-time effect |
|---|---|---|---|
| Size | **10,783 B** (43 × 256 B DFU blocks) | **12,117 B** (48 × 256 B DFU blocks) | `multi_ep` adds +5 blocks (+10 control xfers download, +10 read-back) ≈ **+5.2 ms slower** DFU |
| `GUC-Ver` string | `18091005` (`0x189B`) | `18091003` (`0x1DD1`) | None |
| USB 2.0 & 3.0 descriptor block (256 B after `:END`) | `0x18AB..0x19AA` (6 EPs: OUT 1/2/3, IN 1/2, INT IN 3) | `0x1DE1..0x1EE0` (**byte-for-byte identical** to `single_ep`) | None |
| `main()` & USB init (`CKCON`, `0xA314`, `0x8000`, `0x8014`) | `0x25DB`, `0x2676`, `0x2586`, `0x262F` | `0x2B11`, `0x2BAC`, `0x2ABC`, `0x2B65` (**instruction-for-instruction identical**) | None |
| Connect delay loop | `0x24CC`: **300,000** (`0x000493E0`) at `apex_latest_single_ep_bin.c:803-804` | `0x2A02`: **300,000** (`0x000493E0`) at `apex_latest_multi_ep_bin.c:914-922` | **Identical (~542 ms)** |
| Reconnect watchdog / DFU_DETACH delay | `900,000` (`0x000DBBA0`) at `0x1F27` and `0x008A` | `900,000` (`0x000DBBA0`) at `0x245D` and `0x008A` | Identical |

**Answer to operator's question:** `apex_latest_multi_ep_bin.c` has **zero boot/re-enumeration speedup** over `single_ep`; its startup and delay constants are identical, its USB descriptors are byte-identical (consistent with `edgetpu_driver.cc:57-61`), and it is ~5 ms slower to DFU solely because it is 1,334 bytes larger.

#### Feasibility of Patching the 8051 Firmware Blob (Signature / Checksum Analysis)

- **Verified facts:**
  - `apex_latest_single_ep.bin` (10,783 B) starts directly with the 8051 reset vector `02 1e 57` (`LJMP 0x1E57`, `apex_latest_single_ep_bin.c:18`) and ends directly with executable 8051 code `12 28 74 22 c2 20 22` (`LCALL 0x2874; RET; CLR bit_0x20; RET`, `apex_latest_single_ep_bin.c:916`).
  - `apex_latest_multi_ep.bin` (12,117 B) likewise starts with `02 23 8d` (`LJMP 0x238D`) and ends with `12 2d aa 22 c2 20 22`.
  - Neither file contains a header, a DFU 1.1 16-byte suffix (`"UFD"` + CRC32), a trailing signature, an embedded CRC32 of the image, or any ≥8-byte padding block where a hidden signature could reside.
  - Neither `libedgetpu` (`usb_dfu_commands.cc:409-480`), `coralmicro` (`edgetpu_dfu_task.cc:260-279`), nor `tinycoral` (`coral/dfu.py:27-31`) sends any external hash/signature metadata during DFU.
  - The 8051 firmware lives purely in volatile RAM (`tinycoral/NOTES.md:6`); nothing is flashed to OTP/NVM on the TPU.
- **Inference:** Because there is no header, trailer, CRC, or signature anywhere in the two different-sized official binaries, the Edge TPU Boot ROM almost certainly does **not** verify a cryptographic signature or image checksum on DFU upload — it copies the raw bytes into 8051 code RAM and jumps to `0x0000` on reset. Patching the 4 immediate bytes of the `300,000` constant in `apex_latest_single_ep_bin.c:803-804` (`0x24D7, 0x24D9, 0x24DB, 0x24DD`: `0xe0, 0x93, 0x04, 0x00`) is therefore feasible and completely safe to test (if rejected, a power cycle restores stock behavior).
- **Important constraint on the minimum delay:** The delay between `0x8000 = 0x00008000` (soft-disconnect) and `0x8000 = 0x00004000` (soft-connect) must remain long enough for the RT1176 EHCI (`USB_HostEhciPortChange`, `usb_host_ehci.c:3899-3989`) to observe `CCS = 0`, wait its 1 ms CSC clear loop (`:3916`), run `USB_HostDetachDevice` (`:4812-4818`), and re-enable port-change interrupts (`usb_host_devices.c:769`). A count of `10,000` (`0x00002710` ≈ **18 ms**) or `5,000` (`0x00001388` ≈ **9 ms**) is well above the ~2 ms host detach path while saving **~524–533 ms**.

---

### 1.4 What the Chip Does During the ~125 ms ROM Cold Boot & Can Host Straps/CSRs Affect It?

- **Verified facts:**
  - Between `kEdgeTpuReset` release (`GPIO8.24 = 1`) and `1a6e:089a` D+ pull-up, the chip takes **~125–126 ms** (build 1830: `288.4 − 163 = 125.4 ms`; build 1832: `198.6 − 72 = 126.6 ms`).
  - The board exposes only three active control signals to the TPU (`board_rev_2026_10_init_audit.md:56-61`): `TPU_POW_EN` (`GPIO8.25` -> U21 EN, 4.7 kΩ PD R39), `TPU_RST_L` (`GPIO8.24`), and read-only inputs `MCM PGOOD` (`GPIO8.26`), `TPU_BOOT_FAIL` (`GPIO8.23`), `MCM_SD_ALARM` (`GPIO13.8`), plus `I2C5` via U10 (`:68`). There are **no host-controlled boot-mode straps** wired to the RT1176.
  - Beagle SCU/eFuse registers show that ROM boot handles PLL lock and USB interface selection (`scu_ctr_7`: `pll_lock_failure`, `usb_sel_failure`, `beagle_csr_helper.h:620-621`), eFuse configuration (`efuse_00`: `ef_8051_rom_500m_`, `ef_mbist_dis_`, `ef_pll_M_`, `beagle_csr_helper.h:308,314-315`), and USB Boot ROM enumeration.
  - Because no CSR can be written until *after* USB enumerates, the host **cannot** shorten the ~125 ms inside the mask Boot ROM.
  - **However, the host can completely hide all ~125 ms** by powering on `kEdgeTpuPmic` and releasing `kEdgeTpuReset` inside `apps/elf_loader/elf_loader.cc` at t ≈ 1–15 ms (right where the loader already parks SD GPIOs at `elf_loader.cc:324-331`), instead of waiting until `main()` at t = 214–232 ms (`main_freertos_m7.cc:361,496`).
  - **Crucial detail verified in `libs/base/gpio.cc:124-135,634-645`:** `GpioInit()` currently calls `GPIO_PinInit` with `.outputLogic = 0` on `kEdgeTpuReset` and `kEdgeTpuPmic`! If the loader powers up the TPU, `GpioInit()` in `main()` MUST preserve existing high outputs on `GPIO8.24`/`GPIO8.25` (read `GPIO8->DR` before `GPIO_PinInit`), otherwise `main()` will glitch/reset the TPU at t = 214 ms. (`third_party/modified/nxp/rt1176-sdk/pin_mux.c:64-66` only sets the IOMUXC mux, not GPIO DR.)

---

### 1.5 Warm Path (Keeping TPU Rail On) vs. Cutting Rail / Internal Low-Power States

- **Verified facts:**
  - **Does firmware survive if the TPU rail stays on?** **Yes.** The 8051 firmware lives in TPU RAM (`tinycoral/NOTES.md:6,36`), and `libedgetpu` explicitly supports skipping DFU when the chip is already in `18d1:9302` mode (`usb_driver.cc:1397-1412`).
  - **Why it does NOT survive today:**
    1. Across **L3 SNVS deep power-down** (`sentai.sys.power_off`, 0.030 W off power, `s279/README.md:15-16`, `sentai_power.cc:1-12`): `PMIC_ON_REQ` cuts all main PMIC rails, so TPU power is physically lost. Every L3 wake is inherently a cold DFU boot.
    2. Across **`sentai.sys.reset()` (`NVIC_SystemReset`)**: `TPU_POW_EN` has a 4.7 kΩ pull-down (`R39`, `board_rev_2026_10_init_audit.md:56`) which pulls `U21 EN` low when MCU pads revert to Hi-Z on SoC reset, AND `GpioInit()` drives `kEdgeTpuPmic` and `kEdgeTpuReset` to `0` (`gpio.cc:127,133,644`).
  - **Idle power cost of keeping the TPU rail on (L2 mode):**
    - Measured in `s279/README.md:295-296,303`: sensors standby with TPU on (`A2`) = **0.773 W**; sensors standby with TPU rail off (`A3`) = **0.675 W** -> **~98 mW** TPU idle draw.
    - That ~98 mW is *already* with `idleRegister` (`edgetpu_driver.cc:707-710`), tile `deepSleep` (`:732-736`), and hardware clock gating `scu_ctrl_2.rg_gated_gcb = 1` (`:740-743`) enabled, while `scu_ctrl_0.rg_usb_inact_phy_mode = 0` (`:599`).
  - **Unused deeper on-chip TPU sleep modes (L2 only, not L3):**
    - `ScuCtrl3::rg_force_sleep = 0x3` (`beagle_csr_helper.h:446-450,539`; `beagle_top_level_handler.cc:183-224`) puts the entire GCB (compute tiles + SRAMs) into power state 2 (`cur_pwr_state == 0x2`) while keeping the 8051 USB bridge enumerated (`18d1:9302`). Waking back up takes only `QuitReset` (~3 ms, no DFU). Additional unexplored SCU sleep fields exist in `beagle_csr_helper.h:365-367,530-539` (`rg_usb_slp_phy_mode`, `rg_usb_inact_phy_mode`, `rg_force_ram_dslp`, `rg_force_ram_sd`, `rg_slp_mode_req`).
    - NXP EHCI already has `USB_HOST_CONFIG_LOW_POWER_MODE = 1` (`usb_host_config.h:113`) and `kUSB_HostBusSuspend` / `kUSB_HostBusResume` (`usb_host_ehci.c:3561-3606`).
  - **Bottom line for L3 sleep (`power_off`):** Because L3 deep power-down targets 30 mW with all main rails off, keeping the TPU rail on is incompatible with L3; speeding up the cold DFU boot is the right path for L3. For short-interval L2 cycles (<2 s), `rg_force_sleep = 3` + USB suspend could avoid DFU completely (power unmeasured).

---

### 1.6 Driver Initialization Audit (`edgetpu_driver.cc`)

- **Verified fact (`tpu_timeline.log:292-298`):** `TpuDriver::Initialize` (`[8] -> [9]`) takes only **3.66 ms** on build 1832.
- **Verified code audit (`libs/tpu/edgetpu_driver.cc:560-806,2210-2295`):**
  - Only **one** fixed delay exists: `SDK_DelayAtLeastUs(100, ...)` = **0.10 ms** (`edgetpu_driver.cc:791`) before enabling tempsense (`omc0_dc`).
  - Four register poll loops (`cur_pwr_state == 2` at `:630-639`, `cur_pwr_state == 0` at `:679-687`, `scalarCoreRunControl == 0` at `:695-703`, `tileconfig0` at `:721-728` and `:2235-2242`) are tight USB control-transfer polls with no sleeps.
  - Note: lines `625-642` (enter reset if `rg_force_sleep != 3`) may execute 1–2 extra CSR writes/reads if the chip exits boot out of sleep, costing <0.3 ms.
- **Verdict:** No meaningful latency remains in `TpuDriver::Initialize` (already 3.66 ms).

---

## 2. Ranked List of Hypotheses to Shorten Edge TPU Bring-Up

Baseline: **1,157 ms** from loader start to TPU usable on build 1832 (boot complete = 298 ms, SD mounted = 455 ms).

| Rank | Hypothesis | Expected Gain | Risk | Exact Board Experiment to Confirm / Refute |
|---|---|---:|---|---|
| **1** | **Patch the 8051 `300,000`-iteration connect-delay loop (`0x000493E0`) in `apex_latest_single_ep_bin.c:803-804`** (`0x24D7, 0x24D9, 0x24DB, 0x24DD`: `0xe0, 0x93, 0x04, 0x00`) down to `10,000` (`0x10, 0x27, 0x00, 0x00` ≈ 18 ms) or `5,000` (~9 ms). | **~520–530 ms** | **Low–Medium** (RAM-only firmware, zero brick risk. Two failure modes to test: (a) Boot ROM rejects modified image — falsifies "unsigned" inference immediately; (b) too-short disconnect prevents EHCI from seeing `CCS=0` detach before reconnect.) | First test `100,000` (`0xA0, 0x86, 0x01, 0x00`): confirms both unsigned boot acceptance AND linear scaling (`[11]->[12]` should drop from 614 ms to ~252 ms = 180 ms + 72 ms). Then step to `30,000` (~54 ms), `10,000` (~18 ms), `5,000` (~9 ms). Validate 20× `power_off(3)` + `tpu.load` + bit-exact invoke on colour bars. |
| **2** | **Power on TPU rail & release reset inside `apps/elf_loader/elf_loader.cc` at t ≈ 1–15 ms** (on `fast_boot`, right next to SD pin parking at `:324-331`), AND update `libs/base/gpio.cc:GpioInit()` (`:634-645`) to preserve existing high state of `GPIO8.24`/`GPIO8.25`, AND skip `vTaskDelay(10)` in `edgetpu_task.cc:175` if `kEdgeTpuReset` is already high. | **~126 ms** (hides entire TPU ROM cold boot behind 151 ms ELF read + 62 ms `BOARD_InitHardware`) | **Low** (must ensure `GpioInit()` never glitches GPIO8.24/25 low; must not turn on TPU during SDP/flashtool mode — gate on `fast_boot`.) | Instrument `tpu_timeline.py`: verify `[10]` (`PORT: first connect`) drops from **430.6 ms** to **~304 ms** (`232 ms` USB host init + `72 ms` EHCI port-change, meaning `CCS` was already 1 when `UsbHostTask` came up!). Verify `sys.reset()`, `power_off(10)`, and flashtool SDP mode. |
| **3** | **Check DFU functional descriptor `bitWillDetach` / `wDetachTimeOut` / `wTransferSize`; test dropping `USB_HostEhciResetBus` (50 ms) OR dropping spurious `DFU_DETACH`.** Call `USB_HostDfuGetFunctionalDescriptor` (`usb_host_dfu.c:275`) once at attach and log all 9 bytes. Also fix `uint8_t wvalue` truncation (`usb_host_dfu.c:224`). | **0–50 ms** (if `bitWillDetach=1` allows self-detach with `wValue=0` without 50 ms `PORTSC1.PR`; otherwise ~0 ms) | **Low** (diagnostic read first; if Boot ROM requires USB reset like `libedgetpu`/`tinycoral`, keep `USB_HostEhciResetBus` and drop unused `kDetach` + `USB_HostTriggerReEnumeration` for cleanliness.) | Step 1: Log the 9-byte DFU functional descriptor from `1a6e:089a` (plus `DFU_GETSTATUS` 6 bytes after block 0 and zero-length block). Step 2: If `bitWillDetach==1`, test `DFU_DETACH(wValue=0)` *without* `USB_HostEhciResetBus`, measuring `[5] -> [11]` (should drop from 57 ms to <10 ms). If `bitWillDetach==0` (or chip doesn't detach), drop `kDetach` and add `DFU_GETSTATUS` after zero-length `DNLOAD` to match `libedgetpu`. |
| **4** | **Skip DFU read-back verify (`kReadBack` + `kGetStatusRead`, `edgetpu_dfu_task.cc:147,280-303`)** (or, conservatively, drop only the redundant per-block `kGetStatusRead` `:167,296-303`). | **~22 ms** (skip verify) or **~11 ms** (drop `kGetStatusRead` only) | **Low** (USB 2.0 High-Speed bulk/control transfers are hardware CRC16-protected + ACKed on a short soldered trace; if corrupted, `18d1:9302` fails to enumerate and WDOG/retry recovers; `libedgetpu` explicitly has `skip_verify` at `usb_dfu_util.cc:59,88`.) | Transition `ZeroLengthTransferCallback` (`edgetpu_dfu_task.cc:147`) directly to `kComplete` (or `kGetStatus` -> `kComplete`). Confirm `[3] -> [5]` drops from 21.8 ms to <0.5 ms and 20/20 cold wakes pass `tpu.load` + bit-exact invoke. |
| **5** | **Trim `USB_HOST_EHCI_PORT_CONNECT_DEBOUNCE_DELAY` (`10 → 1 ms` in `usb_host_config.h:30`)** (and optionally test `USB_HOST_EHCI_PORT_RESET_DELAY` `11 → 2 ms` in `usb_host_ehci.h:128`, though 10 ms is USB 2.0 `T_RSTRCY`). | **~18 ms** (debounce `10→1 ms` × 2 attaches) + optional **~18 ms** (reset delay `11→2 ms` × 2) | **Low** for debounce (soldered chip, no mechanical bounce); **Medium** for `PORT_RESET_DELAY < 10 ms` (out of USB 2.0 spec `T_RSTRCY`). | Change `USB_HOST_EHCI_PORT_CONNECT_DEBOUNCE_DELAY` to `1U` first, measure `[10]` and `[12]` (each should drop 9 ms). Run 20× `power_off` + `sys.reset()` soak. Test `PORT_RESET_DELAY` separately only if another 18 ms is needed. |
| **6** | **Investigate whether `wTransferSize > 256` in the DFU descriptor OR pipelining `DFU_DNLOAD` without extra pre-block `GETSTATUS`.** | **~0.5 ms** (pre-block `GETSTATUS`), or **~10–15 ms** ONLY if `wTransferSize > 256` (unlikely: `NOTES.md:6` says 256 B) | **Low** | Check `wTransferSize` from Experiment #3's DFU functional descriptor dump; if `== 256`, skip. |
| **7** | *(Bonus, hardware-dependent)* **Check if i.MX RT1176 `PORTSC1.PR` can be cleared early by software** (USB 2.0 `T_DRST` for non-root-hub is 10 ms; ChipIdea/i.MX EHCI root-port hardware typically auto-times `PR` to 50 ms). | **0 ms** (if HW ignores SW clear) or up to **~90–120 ms** (if SW can clear `PR` at 10–15 ms across all 3 resets) | **Medium–High** (out of USB 2.0 root-port `T_DRSTR = 50 ms` spec; may break HS chirp negotiation.) | Check i.MX RT1176 RM section on `USBHS_PORTSC1[PR]`; if software-clearable, test clearing `PR` after 15 ms on `USB_HostEhciResetBus` first (DFU->app transition doesn't even need HS chirp since TPU immediately soft-disconnects!) before touching the two attach resets. |

### Projected Combined Gain (Conservative, High-Confidence Subset: #1 + #2 + #4 + #5a)

| Stage | Build 1832 (Measured) | Projected (#1 + #2 + #4 + #5a) | Savings |
|---|---:|---:|---:|
| Loader + `main()` up to USB host ready | 232 ms | 232 ms (TPU ROM boot already done at ~140 ms!) | 0 ms (overlapped) |
| Reset -> DFU attach (`[2]`) | 201 ms (232 -> 433 ms) | ~66 ms (1 ms CSC + 1 ms deb + 50 ms PR + 11 ms rst + 3 ms enum) | **−135 ms** |
| DFU download (`[2] -> [3]`) | 23.3 ms | ~23 ms | 0 ms |
| DFU read-back verify (`[3] -> [4]`) | 21.7 ms | 0 ms (skipped) | **−22 ms** |
| Post-DFU reset -> disconnect (`[5] -> [11]`) | 57.3 ms | ~57 ms (or ~10 ms if #3/#7 works) | 0 ms |
| 8051 FW boot + runtime attach (`[11] -> [6]`) | 616.5 ms | ~84 ms (~18 ms patched loop + 63 ms EHCI + 3 ms enum) | **−532 ms** |
| Driver init (`[6] -> [9]`) | 4.7 ms | ~4.7 ms | 0 ms |
| **Total (loader start -> TPU usable)** | **1,157 ms** | **~467 ms** (or **~420 ms** if #3 works) | **−690 ms (~2.5× faster)** |

---

## 3. What We Looked For and Did Not Find

1. **The live `1a6e:089a` Boot ROM's 9-byte DFU functional descriptor (`bmAttributes`: `bitWillDetach`, `bitManifestationTolerant`, `wDetachTimeOut`, `wTransferSize`, `bcdDFUVersion`) and `DFU_GETSTATUS` `bwPollTimeout` values:**
   - Searched both `/home/bogdan/work/coralmicro`, `/home/bogdan/work/edgetpu`, and `/home/bogdan/work/ch569w/libedgetpu`. No captured `lsusb -v` dump or log of `1a6e:089a`'s DFU functional descriptor exists in either tree. (Only `tinycoral/NOTES.md:6` indirectly records that `wTransferSize` is 256 bytes.) This must be printed once on the board via `USB_HostDfuGetFunctionalDescriptor` (`usb_host_dfu.c:275`).
2. **Edge TPU Boot ROM binary or disassembly:**
   - Not present in any local repo (only the RAM-loaded 8051 runtime firmware `apex_latest_{single,multi}_ep.bin` is present). Thus the internal breakdown of the ~125 ms mask-ROM cold boot (crystal/PLL lock vs. MBIST vs. USB PHY/SS Rx.Detect vs. any ROM delay loop) cannot be inspected offline — though it becomes irrelevant if hidden inside `apps/elf_loader`.
3. **Explicit documentation confirming whether the Edge TPU Boot ROM checks any image CRC/signature:**
   - No note in `edgetpu/`, `coralmicro/`, or `libedgetpu/` explicitly states "unsigned" or "signed" for the 8051 DFU image. Our conclusion that patching is feasible is an **inference** from the verified absence of any header, DFU suffix, CRC32, or signature bytes in both `10,783`-byte and `12,117`-byte raw Keil C51 binaries.
4. **Power measurements of the TPU in `rg_force_sleep = 3` (`cur_pwr_state = 2`) + USB bus suspend:**
   - Only full idle (`A2` = 0.773 W) vs. rail off (`A3` = 0.675 W) is recorded (`s279/README.md:295-296`).
5. **Whether i.MX RT1176 `USBHS_PORTSC1[PR]` supports software early-clear in host mode:**
   - `MIMXRT1176_cm7.h:93396-93400` contains only the bit mask (`0x100U`), not the RM behavioral description. Needs a quick check in the RT1176 Reference Manual or a 1-line test on the board.
