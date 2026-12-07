# Vendored: NXP MCUXpresso SDK for the RT1176 (used part only)

What is here: the files of the RT1176 SDK that the board build reads (compiler dependency files, every SDK
file a CMake target names, licence files, files our changes touch): 864 of the 45 708 files of the
upstream tree, same paths as upstream.  Everything else (other boards' examples, docs, unused middleware)
was left out on purpose; take it from upstream if a new target needs it.

- Upstream: https://github.com/google-coral/coralmicro-rt1176-sdk commit 329f062f ("Remove extra errno
  definition in lwip port").
- Until 2026-12-07 this was a git submodule pointing at the fork bogdannedelcu/coralmicro-rt1176-sdk
  (branch sentai-patches, commit c1e45c83) plus patches/coralmicro-rt1176-sdk/*.patch applied at CMake
  configure time.  Both are now ordinary commits in this repo: `git log -- third_party/nxp/rt1176-sdk`
  lists the upstream import first, then one commit per change.  Our changes are marked `sentai` in the code.
- Check of the import: the firmware built from this tree produced the same object code as the submodule +
  patches build (all objects identical without debug information, except the four that embed the build
  number and date).
- Licences: BSD-3-Clause (COPYING-BSD-3), NXP LA_OPT_NXP_Software_License.htm, third-party notices in
  THIRD_PARTY_NOTICES.txt.

Rules: change these files like our own code (commit with a WBS subject, mark the change `sentai` with the
reason), never reformat them, never add an upstream file without a reason in the commit.

## Notes of the former patches (kept for the reasons and measurements)


### `0001-ov5640-vga-30fps-pclkperiod.patch`

OV5640 VGA @ 30 fps `pclkPeriod` register was cloned verbatim from the
15 fps row in `s_ov5640MipiClockConfigs` (`pclkPeriod = 0x0a`).  At the
actual 30 fps pixel rate, that under-estimates the MIPI T-HSSETTLE
window → the D-PHY receiver on the RT1176 side loses sync on the second
and subsequent frames → `CAMERA_RECEIVER_GetFullBuffer` times out.
First frame gets through clean because the D-PHY starts idle; later
frames are mis-sampled.

Doubling `pclkPeriod` to `0x14` matches Linux's `drivers/media/i2c/ov5640.c`
VGA/30 table and the guidance in OV5640 Application Notes §1.3.  The
fix delivers:
- stable continuous VGA streaming (0/10 dropped frames over 60 s)
- E15 pipeline: 17.0 → 24.4 fps (+45 %)
- PXP per-frame: 28 ms → 12 ms (3× at 5.6× smaller input)

See `paper/camera.md` — section "Update 2026-04-21" for the full story.

### `0002-ehci-queue-depth-16.patch`

EHCI queue head + queue transfer descriptor pool sizes bumped from 8 to
16.  At 8, a single EdgeTPU YOLO 512×512 inference (≈38 chunked bulk-out
URBs) forces the USB host into strict serialisation.  Raising the pool
lets more URBs be in flight concurrently so the TPU's DMA side doesn't
block on the host's URB descriptor shortage.  Extra RAM cost: ≈640 B in
SRAM, negligible on this target.

### `0003-fsl-csi-coralmicro-irq-hooks.patch`

Two coralmicro-side hook calls injected into `CSI_TransferHandleIRQ`
(`devices/MIMXRT1176/drivers/fsl_csi.c`):

1. `coralmicro_csi_on_frame_complete(bufferAddr)` — called at the
   exact point the NXP driver moves a freshly-filled DMA buffer into
   the user-visible queue.  This is the only place where a
   non-spurious frame is confirmed to have landed; the coralmicro
   side records the active `cam_id` per buffer slot here so the
   downstream consumer can validate which sensor produced the
   frame (used by the camera-id correctness work, build #953+).
2. `coralmicro_csi_on_buffer_arm(bufferAddr)` — called when an
   empty buffer is freshly submitted to CSI hardware, i.e. the slot
   that will be filled NEXT.  At this exact moment
   `g_cam_current_id` reflects the camera that will fill it (no
   MUX flip racing in between since CSI ISR runs in VBLANK).
   The hook writes that cam_id into a per-slot tag array, providing
   a synthetic per-buffer fingerprint independent of scene content.

Both hooks have weak default no-op implementations defined on the
SDK side (so non-coralmicro consumers of this submodule still build),
and strong overrides in [`libs/camera/camera_support.c`](../../libs/camera/camera_support.c)
that drive the dual-camera tagging machinery.

The patch is INTENTIONALLY narrow — only adds two `extern` calls
plus the `uint32_t emptyBuf` local needed to pass the address to
the second hook (the upstream driver passes
`CSI_TransferGetEmptyBuffer(handle)` directly to
`CSI_SetRxBufferAddr`; we hoist it to a local so we can also pass
it to the hook).  No control-flow changes, no new error paths, no
new branching — minimal surface for upstream merges to drift over.

### `0004-lwip-httpd-nagle-and-empty-post` (commit `c1e4aa59`)

**Why:** Two lwIP `httpd.c` (`middleware/lwip/src/apps/http/httpd.c`) fixes
carried from the `sentai-patches` fork commit `c1e45c83`:
1. `http_send()` disables Nagle (`altcp_nagle_disable(pcb)`) while transmitting
   a response.  With Nagle enabled, TCP segment pacing interacted with Linux
   delayed-ACK (200 ms) and throttled 64 KB GET responses to ~3 KB/s.
2. `http_post_request()` accepts POST requests without an explicit
   `Content-Length` header as zero-body requests (common with `curl -X POST`
   and `fetch()` against `/api/rm` and `/api/mkdir`).  Truncated/malformed
   `Content-Length` headers still follow the original rejection path.

### `0005-fsl-csi-empty-list-side-array-f15` (commit `baeda1bd`)

**Why (audit F15):** Upstream `fsl_csi.c` threaded its free empty-buffer list
intrusively through the first 4 bytes of each DMA frame buffer.  With DCache
enabled on Cortex-M7, writing linked-list pointers into DMA buffers aliases
with cached/uncached CSI writes and risks corrupting frame headers.

**What:** Stores the empty-buffer queue in a dedicated side array inside
`csi_handle_t` (`devices/MIMXRT1176/drivers/fsl_csi.{c,h}`), keeping DMA
frame buffers completely untouched by the driver's queue bookkeeping.

### `0006-ehci-transfer-error-hook.patch`

**Why (OP-S10-W24-T9, 2026-10-31):** the natural Edge TPU wedge starts with
one bulk-OUT chunk completing `kStatus_USB_TransferFailed` (seen on the last
12 KB of a Y plane after 401 µs).  The NXP host stack maps every qTD error
bit except Halted-alone to that single status, so the application cannot
tell a **Transaction Error** (bit 3: wire / device not responding, 3 retries
exhausted) from a **Data Buffer Error** (bit 5: the EHCI could not fetch the
OUT data from memory in time — SDRAM contention with CSI/PXP DMA) or Babble
(bit 4) / Missed micro-frame (bit 2).  Those call for different fixes
(signal / device power vs. buffer placement / bus arbitration).

**What:** before each of the two `kStatus_USB_TransferFailed` callbacks in
`USB_HostEhciTransactionDone` the stack now calls
`sentai_ehci_transfer_error_hook(qtd_status, transfer_sofar, transfer_length)`.
The SDK side defines it `__attribute__((weak))` as a no-op; SentAI overrides
it in `libs/tpu/edgetpu_driver.cc` with per-bit counters and a last-error
record exposed through `sentai.tpu.urb_sync_stats()['ehci']`.  No control-flow
change, no new error path.

### `0007-ov5640-sxga-true-fps-rows.patch`

**Why (OP-S10-W24-T16/T17, 2026-11-01, EXP-s260 + EXP-s264):** the 1280x960
clock rows of patch 0001 were cloned from the SDK's 720P/30 row (PLL 84x,
sysdiv 2, MIPI div 1).  A 720p frame has ~740 lines, the SXGA frame 984, so
the "SXGA 30 fps" row streamed **22.6 frames/s** and the "SXGA 15 fps" row
**11.2 frames/s** (CSI `CR3.FRMCNT`; the firmware's `sensor_frames()` counter
over-counts by ~15 %, hence the belief).  Frame rate scales with PLL
multiplier / (sysdiv x mipi_div).  A key that does not mean the frame rate
is confusing (operator, 2026-11-01), so the keys now mean the measured rate.

**What:** the SXGA rows of `s_ov5640MipiClockConfigs` become
15 → PLL 0x70 (112x, 896 MHz, the PLL the VGA/60 row uses) with sysdiv 4
(`pllCtrl1` 0x41), `pclkPeriod` 0x10, measured 15.0 frames/s;
30 → PLL 0x70 with sysdiv 2, `pclkPeriod` 0x08, measured 30.0 frames/s;
22 → the old 84x row, measured 22.6 frames/s, kept because the legacy
XYUV8888 capture (4 B/px, 147 MB/s at 30 fps) starves the SDRAM and hung the
board under the full pipeline — `sentai_cam_init_full` refuses legacy SXGA at
key 30 with -12; the packed YUV420 capture (`camera.packed420(1)`, 2 B/px)
runs it.  The 11.2 fps row is gone.  D-PHY settle rows in `camera_support.c`:
15 → 0x13, 22 → 0x12, 30 → 0x12; `sentai.camera.csi_settle()` overrides.
History: between builds 1742 and 1755 the true rows were keyed 36 and 18
(files 0007-ov5640-sxga-true30-row / 0008-ov5640-sxga-true15-row); the s260,
s261, s263 and s264 logs of those builds use the old keys.

## Modifying vendored SDK files

The SDK tree under `third_party/nxp/rt1176-sdk/` is vendored directly in this
repository (the legacy external submodule and patch-apply script were retired
in `7323717a`).  To make a new SDK change:

1. Edit the file directly under `third_party/nxp/rt1176-sdk/` and mark the
   change with a `sentai` comment explaining why it is needed.
2. Do not reformat untouched upstream code, and do not import new upstream
   files without documenting the reason in the commit message.
3. Validate the fix (clean ARM build + empirical / hardware verification).
4. Commit with a `WBS-<id>: SDK: <summary>` subject and add a section below
   recording the rationale, commit hash, and measured effect.

### `0010-flexspi-nand-quad-read.patch`

(Numbers 0008 and 0009 are not used: an earlier 0008 was dropped on 2026-11-01 and patch numbers are
not reused.)

**Why (OP-S10-W27-T3, 2026-12-03, EXP-s279):** the SDK driver reads the SPI NAND page cache with
command 0x03 on one data line.  At the 24 MHz FlexSPI1 root clock that is 3 MB/s: the boot loader
needed 460 ms to load the 1.4 MB application at every boot.  The board has all four data lines wired
(the ROM boots it as QSPI NAND).

**What:** a second read-from-cache sequence in LUT slot 13 (0x6B, column address on one line, 8 dummy
clocks, data on four lines) and `Nand_Flash_Set_Quad_Read(bool)` to select it.  The default stays the
upstream single-line read.  `libs/nxp/rt1176-sdk/board_hardware.c:BOARD_NandSelectReadMode()` turns
the quad read on only after reading page 0 both ways and getting identical, non-blank data.

**Measured:** ELF read 460 → 157 ms (58eb, build 1819).

### `0011-ehci-connect-debounce-overridable.patch`

**Why (OP-S10-W27-T5, 2026-12-04, EXP-s279):** `USB_HOST_EHCI_PORT_CONNECT_DEBOUNCE_DELAY` is a fixed
101 ms in `usb_host_ehci.h`.  The only device on the host port is the Edge TPU, soldered to the board,
and it attaches twice per bring-up (DFU device, then the runtime device).

**What:** an `#ifndef` around the define, nothing else.  The value used by SentAI is set in
`third_party/modified/nxp/rt1176-sdk/usb_host_config.h`.

### `0012-sd-polling-busy-bound.patch`

**Why (audit C6, 2026-12-04, EXP-s279):** `SD_PollingCardStatusBusy()` in
`middleware/sdmmc/sd/fsl_sd.c` only decrements `statusTimeoutUs` in the `else` branch (when DAT0 is
held low).  On microSD card bounce, vibration dropout, or brown-out with DAT0 high, `SD_SendCardStatus`
returns a CMD13 transfer error or `kStatus_SDMMC_CardStatusBusy` without ever advancing the timeout,
spinning forever while holding `card->lock` and `g_fx_mutex`.  In addition, `SDMMC_OSADelayUs(125U)`
rounds up to 1000 us under FreeRTOS, so an unguarded subtraction can underflow `uint32_t`.

**What:** guards `timeoutMs * 1000U` against `uint32_t` overflow, breaks immediately on any CMD13
return other than `kStatus_SDMMC_CardStatusBusy`, and advances `statusTimeoutUs` on both DAT0-high
and DAT0-low branches with underflow clamping.  Normal idle-card hot path returns on the first CMD13
with zero added delay.

### `0013-flexspi-nand-wait-busy-timeout.patch`

**Why (audit C6, 2026-12-04, EXP-s279):** `flexspi_nand_wait_bus_busy()` in
`components/flash/nand/flexspi/fsl_flexspi_nand_flash.c` polls the SPI NAND status register in an
unbounded `do { ... } while (isBusy);` loop.  A stuck status bit or bus glitch during `BOARD_InitNAND()`
(before WDOG1 is armed) or runtime NAND I/O hangs indefinitely.

**What:** adds a bounded poll ceiling (`FLEXSPI_NAND_WAIT_BUSY_MAX_POLLS = 100000U`, ~100-250 ms at
24-50 MHz SPI, >10x worst-case `tBERS` block erase) and returns `kStatus_Timeout` if the NAND stays
busy past the bound.  Touches lines 47-85 only, cleanly disjoint from patch `0010`.

### `0014-fsl-csi-label-with-buffer` (commit `80d684e7`)

**Why (EXP-s289):** Two cameras share one CSI interface behind a hardware MUX.
Passing the popped camera id through a separate global raced when frames
arrived back-to-back across a MUX switch.

**What:** Records the label returned by `coralmicro_csi_capture_cam_id()` in a
parallel `frameCamQueue[]` array indexed alongside `frameBufferQueue[]` in
`devices/MIMXRT1176/drivers/fsl_csi.{c,h}`, and adds
`CSI_TransferGetFullBufferCam()` to pop both the buffer address and its camera
id atomically under the same interrupt mask.  The stock
`CSI_TransferGetFullBuffer()` API is preserved (dropping the label).
