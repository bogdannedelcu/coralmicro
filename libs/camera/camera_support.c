/*
 * Copyright  2019 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "camera_support.h"
#include "fsl_gpio.h"
#include "fsl_csi.h"
#include "fsl_csi_camera_adapter.h"
#include "fsl_ov5640.h"
#include "fsl_mipi_csi2rx.h"
#include "board.h"
#include "fsl_debug_console.h"
#include "fsl_pxp.h"
/* DWT->CYCCNT for CSI ISR latency measurement (build #924) is
 * already available — the NXP SDK pulls in the device's CMSIS core
 * header transitively via the fsl_*.h chain.  An explicit
 * `#include "core_cm7.h"` here causes a duplicate-type-definitions
 * conflict because the device file (MIMXRT1176_cm7.h) already
 * imports the same CMSIS core types under different guards. */

/*******************************************************************************
 * Definitions
 ******************************************************************************/
#define DEMO_CSI_CLK_FREQ          (CLOCK_GetRootClockFreq(kCLOCK_Root_Bus))
#define DEMO_MIPI_CSI2_UI_CLK_FREQ (CLOCK_GetRootClockFreq(kCLOCK_Root_Csi2_Ui))

/*******************************************************************************
 * Prototypes
 ******************************************************************************/
static status_t BOARD_VerifyCameraClockSource(void);

/*******************************************************************************
 * Variables
 ******************************************************************************/
/* Camera connect to CSI. */
static csi_resource_t csiResource = {
    .csiBase = CSI,
    .dataBus = kCSI_DataBus24Bit,
};

static csi_private_data_t csiPrivateData;

/* EXP-s289: one full buffer and the label queued with it (SDK patch 0013).  The label travels with the
 * buffer from the CSI queue; no global in between.  Returns the CSI status; *cam = 0/1. */
status_t sentai_csi_get_full_buffer_cam(uint32_t *buffer, uint8_t *cam) {
    return CSI_TransferGetFullBufferCam(csiResource.csiBase, &csiPrivateData.csiHandle, buffer, cam);
}

camera_receiver_handle_t cameraReceiver = {
    .resource    = &csiResource,
    .ops         = &csi_ops,
    .privateData = &csiPrivateData,
};

static ov5640_resource_t ov5640Resource = {
    .i2cSendFunc      = BOARD_Camera_I2C_SendSCCB,
    .i2cReceiveFunc   = BOARD_Camera_I2C_ReceiveSCCB,
    .pullResetPin     = BOARD_PullCameraResetPin,
    .pullPowerDownPin = BOARD_PullCameraPowerDownPin,
};

camera_device_handle_t cameraDevice = {
    .resource = &ov5640Resource,
    .ops      = &ov5640_ops,
};

#ifdef CPU_MIMXRT1176CVM8A_cm4
__attribute__((section(".sdram_bss,\"aw\",%nobits @")))
__attribute__((aligned(DEMO_CAMERA_BUFFER_ALIGN)))
uint8_t
    framebuffers[DEMO_CAMERA_BUFFER_COUNT][DEMO_CAMERA_HEIGHT][(DEMO_CAMERA_WIDTH + LINE_PADDING) * DEMO_CAMERA_BUFFER_BPP];
#else
__attribute__((section("NonCacheableCamera,\"aw\",%nobits @")))
__attribute__((aligned(DEMO_CAMERA_BUFFER_ALIGN)))
uint8_t
    framebuffers[DEMO_CAMERA_BUFFER_COUNT]
        [(CAM_MAX_HEIGHT) * (CAM_MAX_WIDTH + LINE_PADDING) * CAM_MAX_BUFFER_BPP];
#endif

/* W24-T11 (2026-10-31): RUNTIME sensor geometry.  Defaults to the VGA
 * compile-time constants; sentai_cam_set_hw() may set SXGA 1280x960 before
 * the first camera init.  Every place below that configures the receiver,
 * the sensor or the D-PHY settle time keys on these, not on
 * DEMO_CAMERA_WIDTH/HEIGHT.  The frame buffers above are sized for the
 * maximum (4 x 4.9 MB in m_ncamera). */
volatile uint32_t g_runtime_cam_w = DEMO_CAMERA_WIDTH;
volatile uint32_t g_runtime_cam_h = DEMO_CAMERA_HEIGHT;

/* Monotonic frame counter — incremented by CSI ISR on each DMA frame
 * completion.  Never reset (stays monotonic across camera switches).
 * Read freely from any context (aligned uint32_t read is atomic on
 * Cortex-M7).  Wraps at 2^32 (~9 years at 15fps). */
volatile uint32_t g_camera_frame_seq = 0;

/* True sensor frame counter — increments on (fb1_done || fb2_done) in
 * CSI ISR, i.e. once per actual sensor frame (whichever buffer it
 * completed into).  Use this for fps measurements; g_camera_frame_seq
 * above gates on FB2 only and ticks at half the sensor rate (intentional
 * for downstream consumers that want "one tick per 2 sensor frames"
 * cadence — drain logic, ratio scheduler).  Atomic 32-bit read. */
volatile uint32_t g_camera_sensor_frames = 0;

/* sentai 2026-04-25 source tagging: snapshot of g_cam_current_id at the
 * moment the most recent buffer COMPLETED filling.  Captured BEFORE the
 * MUX flip in CSI ISR, so it reflects the camera that actually wrote
 * the just-completed buffer.  Differs from g_cam_current_id which
 * reflects the MUX state for the NEXT capture.
 * Reader: sentai.camera.last_capture_id(); writer: CSI ISR (single store
 * per FB2-done, atomic on Cortex-M7).
 */
volatile int g_cam_last_completed_id = 0;

/* Per-buffer source tagging — DEPRECATED ISR-side path.
 *
 * Visual A/B (build #885) revealed this array carries shuffled tags
 * because in BASEADDR_SWITCH mode `DMASA_FBn` may be advanced by
 * hardware to the next slot before the IRQ samples it, so the ISR
 * write `g_cam_buf_id[FramebufferPtrToIndex(fb_addr)] = active_cam`
 * lands on the WRONG slot ~half the time.  Kept for diagnostics,
 * NOT trusted by consumers.  See `g_cam_buf_id_task[]` below. */
volatile uint8_t g_cam_buf_id[DEMO_CAMERA_BUFFER_COUNT] = {
    0xFF, 0xFF, 0xFF, 0xFF};

/* Authoritative per-buffer source tagging — task-context (build #886+).
 *
 * Written by `HandleFrameRequest` (CameraTask, in libs/camera/camera.cc)
 * AFTER `CAMERA_RECEIVER_GetFullBuffer` succeeds: `(idx, source)` are
 * both known reliably at that point — `idx` from the actual buffer
 * pointer the driver dequeued, `source` from `g_cam_last_completed_id`
 * (set by ISR at FB-done with the camera that filled the buffer that
 * just completed).  No DMASA snapshot dependency.
 *
 * Read by `sentai_cam_get_raw_with_recovery` to populate
 * `g_cam_grabbed_id`.  Single writer (CameraTask) + multiple readers
 * (sentai_runtime.cc, MP bindings) — single-store atomic on
 * Cortex-M7, no lock needed.  0xFF = never tagged.  */
volatile uint8_t g_cam_buf_id_task[DEMO_CAMERA_BUFFER_COUNT] = {
    0xFF, 0xFF, 0xFF, 0xFF};

/* Tag of the most recently grabbed buffer; updated by
 * sentai_cam_get_raw_with_recovery when it returns. */
volatile int g_cam_grabbed_id = -1;

/* Build #958 — runtime fps.  Replaces compile-time
 * DEMO_CAMERA_FRAME_RATE in BOARD_InitCamera so sentai_cam_set_fps
 * can re-init at a different rate without rebuild + reflash. */
volatile uint32_t g_runtime_fps = DEMO_CAMERA_FRAME_RATE;

/* sentai YUV420 path (2026-07-02): runtime-selectable camera output color
 * space, so we can A/B XRGB (RGB detection models) vs native-YUV (YUV420
 * models) without a rebuild.  0 = XRGB8888 (default, legacy RGB path).
 * 1 = capture the sensor's native YUV: OV5640 outputs YUYV (YUV422), the
 * MIPI->CSI bridge upconverts to XYUV8888 (still 4 BPP — MIPI capture is
 * always 24/32-bit on this SoC, per NXP csi_mipi_yuv + the RGB565 dead-end;
 * the win is matching the model's training color space + a YUV420 TPU input,
 * NOT a smaller camera DMA).  Set via sentai.camera.yuv_mode(1) BEFORE
 * camera.init().  Read only inside BOARD_InitCamera. */
volatile int g_sentai_camera_yuv_mode = 0;

void sentai_camera_set_yuv_mode(int on) { g_sentai_camera_yuv_mode = on ? 1 : 0; }
int  sentai_camera_get_yuv_mode(void)   { return g_sentai_camera_yuv_mode; }

/* EXP-s259 / OP-S10-W24-T14 (2026-11-01): CSI receiver bus-width hook.
 * The MIPI->VIDEO_MUX pixel link always delivers 24-bit pixels, so the
 * legacy receiver (24-bit bus + PARALLEL24_EN) stores 4 bytes/pixel.  The
 * CSI block itself documents a MIPI-aware packing path in CSICR18
 * (DATA_FROM_MIPI, MIPI_DATA_FORMAT, MIPI_DOUBLE_CMPNT, MIPI_YU_SWAP; RM
 * Rev.3 §45.6.16) that the SDK never programs.  This hook lets an
 * experiment select the 16-bit (or 8-bit) bus with 2 bytes/pixel and OR
 * arbitrary CR18 bits in after CSI_Init() (which rewrites CR18) and
 * before CSI_Start() (which preserves everything but MASK_OPTION).
 *   bus:      24 (default, legacy XRGB/XYUV 4 BPP), 16 or 8 (YUYV 2 BPP)
 *   cr18_or:  raw CSICR18 bits OR'd in, 0 = none
 * Only YUV mode is meaningful with bus != 24.  Set BEFORE camera.init();
 * read only inside BOARD_InitCamera().  Downstream consumers (PXP, JPEG,
 * flow) still assume 4 BPP -- this is a capture-layer probe, nothing else. */
volatile uint32_t g_sentai_csi_bus_bits = 24;
volatile uint32_t g_sentai_csi_cr18_or  = 0;
volatile uint32_t g_sentai_csi_cr20_or  = 0;   /* CSICR20 bits OR'd in (gray-scale mode, 10BIT_NEW_EN) */
volatile uint32_t g_sentai_csi_wdiv     = 1;   /* receiver width = sensor width / wdiv (pixel-link cycles per line) */
volatile uint32_t g_sentai_csi_cr1_last = 0, g_sentai_csi_cr3_last = 0,
                  g_sentai_csi_cr18_last = 0;

int sentai_camera_set_csi_mode(uint32_t bus, uint32_t cr18_or, uint32_t cr20_or, uint32_t wdiv) {
    if (bus != 24 && bus != 16 && bus != 8) return -1;
    if (wdiv != 1 && wdiv != 2) return -2;
    g_sentai_csi_bus_bits = bus;
    g_sentai_csi_cr18_or  = cr18_or;
    g_sentai_csi_cr20_or  = cr20_or;
    g_sentai_csi_wdiv     = wdiv;
    return 0;
}
void sentai_camera_get_csi_mode(uint32_t* out7) {
    out7[0] = g_sentai_csi_bus_bits;
    out7[1] = g_sentai_csi_cr18_or;
    out7[2] = g_sentai_csi_cr1_last;
    out7[3] = g_sentai_csi_cr3_last;
    out7[4] = g_sentai_csi_cr18_last;
    out7[5] = g_sentai_csi_cr20_or;
    out7[6] = g_sentai_csi_wdiv;
}
/* Receiver-only geometry override (pixel-link cycles per line, lines per
 * frame); 0 = derive from the sensor geometry / wdiv.  Lets an experiment
 * re-size the OV5640 ISP output (0x3808..0x380B) after init and still have
 * the CSI DMA expect the new line length. */
volatile uint32_t g_sentai_csi_rx_w = 0, g_sentai_csi_rx_h = 0;
int sentai_camera_set_csi_geom(uint32_t w, uint32_t h) {
    if (w > 1280u || h > 960u) return -1;   /* CAM_MAX_WIDTH/HEIGHT; literal for the cm4 TU */
    g_sentai_csi_rx_w = w; g_sentai_csi_rx_h = h;
    return 0;
}
/* D-PHY T-HSSETTLE override for the next init (0 = table lookup), so an
 * experiment can re-clock the sensor's MIPI PLL after init and still have
 * the receiver sample the new lane rate. */
volatile uint32_t g_sentai_csi_hs_settle = 0;
int sentai_camera_set_csi_settle(uint32_t v) {
    if (v > 0xFF) return -1;
    g_sentai_csi_hs_settle = v;
    return 0;
}
/* Bytes per stored pixel for the probe receiver: 24-bit bus 4, 16-bit 2, 8-bit 1. */
uint32_t sentai_camera_csi_probe_bpp(void) {
    return g_sentai_csi_bus_bits == 24 ? 4u : (g_sentai_csi_bus_bits == 16 ? 2u : 1u);
}

/* Build #942 — IN-FLIGHT-AT-FLIP dirty-buffer marker.
 *
 * When the CSI ISR flips the MUX, the buffer currently being filled
 * by the CSI receiver carries a mid-frame mix: top rows from old
 * camera (recorded before the flip), bottom rows from new camera
 * (continued after the flip).  This buffer is unrecoverable — the
 * consumer must skip it and read the NEXT one (the first one that
 * starts cleanly at the new camera's SOF after the flip).
 *
 *  - g_cam_dirty_pending: set true by the post-flip block of
 *    CSI_IRQHandler.  Consumed (mark + clear) by the next FB-done
 *    block in the SAME or following IRQ.
 *  - g_cam_buf_dirty[i]:  per-slot dirty bit.  Set by the IRQ at
 *    FB-done time for the buffer that was in-flight at flip.
 *    Cleared by sentai_cam_get_raw_with_recovery when it discards
 *    the buffer.
 *  - g_cam_buf_dirty_marks: total times we set a dirty bit (one
 *    per MUX flip in steady state).
 *  - g_cam_buf_dirty_skips: total times consumer discarded a dirty
 *    buffer (matches dirty_marks if no buffers leaked). */
/* Build #944 — extended to a COUNTDOWN.  Set to N at MUX flip to
 * mark the next N FB-done buffers as dirty (covers second-order
 * CSI re-sync transients beyond the immediate in-flight buffer).
 * Decremented per FB-done that consumes a mark.  Default kCamDirtyConsecutive
 * is 2 (one for the in-flight buffer at flip + one for the
 * post-flip re-sync buffer).  bool semantics preserved by treating
 * non-zero as "pending". */
volatile uint32_t g_cam_dirty_pending_count = 0u;
/* Build #952 — runtime-settable.  Pattern_31 sweep N=1..6 to find
 * the sweet spot at the user's ratio.  Default N=1 keeps the
 * baseline behaviour. */
volatile uint32_t g_cam_dirty_consecutive_n = 1u;
/* Deferred MUX flip (EXP-s251 iter18, audit F16 root cause, 2026-10-31).
 * A flip executed inside the CSI FB-done ISR races the OLD sensor's
 * MIPI Frame-End packet: DMA-done fires when the last line is written,
 * the FE short packet follows within a few us, and whether the flip
 * lands before or after it depends on the ISR's own latency (a few
 * hundred ns of driver change -- SDK patch 0005 -- turned 1-in-8 wedges
 * into 8-in-9; s246's "an XOR in the ISR broke alternation" was the same
 * race).  A flip that cuts the FE burst leaves the CSI2RX/D-PHY in an
 * error state that neither a sensor restart nor CSI2RX_Init() clears.
 * The CSI ISR therefore only ARMS GPT1 output-compare channel 2 at
 * CNT + g_cam_flip_delay_us; the flip itself runs in GPT1_IRQHandler
 * (sentai_cam_deferred_flip_isr) -- deterministic, no wait in any ISR.
 * 40 us: >10x the measured race margin, still far inside the 543 us
 * VBLANK even at the as-found +400 us phase (cam0 SOF at ~+143 us).
 * Validated: 20 us hold -> 3/3 clean boots, 0 us -> 2/2 wedged. */
/* Ratio scheduler granularity (OP-S10-W23-T14, 2026-10-31): 2 = legacy,
 * quotas advance on FB2-done only (one quota = a PAIR of sensor frames, so
 * ratio(1,1) gives cam0,cam0,cam1,cam1,...); 1 = per sensor frame
 * (cam0,cam1,cam0,cam1,... = true frame interleave).  Per-frame is only
 * meaningful in the phase-aligned regime: with dirty-skip armed every frame
 * would be the "first after a flip", so the drift monitor switches back to
 * 2 while it protects and returns to 1 when the phase is back. */
volatile uint32_t g_cam_ratio_unit     = 2u;
volatile uint32_t g_cam_flip_delay_us  = 40u;
volatile uint32_t g_cam_flips_executed = 0u;   /* GPT1 OF2 flips; arms are counted in g_cam_flips_deferred below */
static volatile int g_cam_flip_armed_id = -1;  /* target cam while the timer runs */
volatile uint8_t  g_cam_buf_dirty[DEMO_CAMERA_BUFFER_COUNT] = {0, 0, 0, 0};
volatile uint32_t g_cam_buf_dirty_marks    = 0;
volatile uint32_t g_cam_buf_dirty_skips    = 0;
/* DIAGNOSTIC counters for cam_id tagging path (build #881+).
 * Bumped from CSI ISR when an FB-done event is observed.
 *  - g_cam_buf_tag_writes   : successful writes to g_cam_buf_id[idx]
 *  - g_cam_buf_tag_idx_miss : FramebufferPtrToIndex returned -1 or OOB
 * Single-store atomics; safe ISR observability.  Confirms whether the
 * tag path is reached at all. */
volatile uint32_t g_cam_buf_tag_writes   = 0;
volatile uint32_t g_cam_buf_tag_idx_miss = 0;
/* Task-side counters for the authoritative tag path (build #886+).
 *  - g_cam_buf_task_writes  : HandleFrameRequest tagged a slot
 *  - g_cam_buf_task_unknown : g_cam_last_completed_id was -1 at tag time */
volatile uint32_t g_cam_buf_task_writes  = 0;
volatile uint32_t g_cam_buf_task_unknown = 0;
/* Counter for ambiguous-IRQ case (both FB1+FB2 done flags set).
 * NXP driver skips both buffers; we skip tag writes.  Bumped per
 * such event for diagnostic visibility. */
volatile uint32_t g_cam_buf_tag_skip_both = 0;

/* VBLANK-gated MUX flip diagnostics (build #905+).
 * g_cam_vblank_flips      : MUX flips committed inside VBLANK
 *                           (sof_seen_pre==false && SR_SOF_INT==0).
 * g_cam_flips_deferred    : (re-purposed 2026-10-31) GPT1 OCR2 arms of the
 *                           deferred MUX flip; equals g_cam_flips_executed
 *                           in steady state.  Historic meaning (build
 *                           #919-#925 VBLANK gate): IRQ events where the flip was
 *                           deferred because the gate detected an
 *                           SOF in/before the ISR.
 * g_cam_flips_deferred_streak : consecutive deferrals for the
 *                           currently-pending flip; bounded by
 *                           kVblankGateMaxDefer (=3 IRQs).
 * g_cam_flips_forced      : flips committed because the streak
 *                           exceeded kVblankGateMaxDefer despite
 *                           SOF being set — diagnostic-only counter,
 *                           a non-zero value means VBLANK gate is
 *                           starving and we degraded to the legacy
 *                           "flip anyway" behaviour for safety. */
volatile uint32_t g_cam_vblank_flips         = 0;
volatile uint32_t g_cam_flips_deferred       = 0;
volatile uint32_t g_cam_flips_deferred_streak = 0;
volatile uint32_t g_cam_flips_forced         = 0;

/* Build #924 — CSI ISR latency instrumentation (M7 @ 800 MHz).
 * Sampled via DWT->CYCCNT at ISR entry and exit; (exit - entry)
 * converted to microseconds via /800.  Goal: measure whether our
 * ISR runs inside the sensor's VBLANK or sometimes leaks into the
 * next active frame (which would explain the 10 % residual mistag
 * rate at alt 3:1 — see agent.md §9.2).
 *
 * Expose to MicroPython via sentai.camera.flip_stats() so a host
 * test can dump distribution after a pattern_31 run, no extra
 * driver-side timing needed. */
volatile uint32_t g_csi_isr_count        = 0;
volatile uint32_t g_csi_isr_dur_us_last  = 0;
volatile uint32_t g_csi_isr_dur_us_max   = 0;
volatile uint32_t g_csi_isr_dur_us_sum   = 0;  /* /count = avg us */
/* 6-bucket histogram of ISR durations (microseconds):
 *   [0]: 0..49        [1]: 50..99
 *   [2]: 100..199     [3]: 200..499
 *   [4]: 500..999     [5]: 1000+   (likely > VBLANK at VGA45) */
volatile uint32_t g_csi_isr_hist[6]      = {0, 0, 0, 0, 0, 0};

/* Counter for the authoritative NXP-CSI-driver hook firings.
 * Bumped from inside fsl_csi.c only when the driver decides a frame
 * is real and inserts it into the user-visible queue (line 888).
 * If this matches the actual sensor frame count, our tag writes are
 * landing on EXACTLY the buffers the consumer will dequeue. */
volatile uint32_t g_cam_csi_hook_fires = 0;

/* DEAD ARRAY — never written, always 0xFF.  Kept only because
 * sentai.camera.buf_id_dump() still reports it.
 *
 * It was documented as the "AUTHORITATIVE" per-buffer source tag, written
 * from coralmicro_csi_on_frame_complete() at frame-queued time.  Build #944
 * reduced that hook to a bare counter which discards bufferAddr, so no write
 * has happened since — measured csi_untagged = 120/120 (EXP-s246 iter4).
 * The claim that sentai_cam_get_raw_with_recovery reads it was stale too:
 * nothing reads it.
 *
 * EXP-s246 iter7 tried populating it at BUFFER ARM time instead; that scored
 * far worse than the existing completion-time tags and was reverted — see the
 * note in coralmicro_csi_on_buffer_arm() below.
 *
 * Candidate for deletion: it currently only misleads. */
volatile uint8_t g_cam_buf_id_csi[DEMO_CAMERA_BUFFER_COUNT] = {
    0xFF, 0xFF, 0xFF, 0xFF};

/* NXP CSI driver hook — invoked from fsl_csi.c with the address of
 * the buffer that was JUST validated as a real frame and inserted
 * into the user-visible queue.  This is the single
 * point where (slot, frame_done_event) are guaranteed to align.
 * Single-store atomic; no locks needed (CSI ISR context only).  */
#ifndef CPU_MIMXRT1176CVM8A_cm4
extern volatile int g_cam_current_id;
extern int FramebufferPtrToIndex(const uint8_t* framebuffer_ptr);

/* Build #944: counter-only hooks, placed in ITCM (.ramfunc) per
 * agent.md §2.2 — these are called from inside the NXP CSI ISR
 * and are now on the hot path. */
/* EXP-s251 frame log.  Written here, in the NXP driver's FB-done path
 * (CSI ISR context, the same hook EXP-s246 iter7 showed tolerates one
 * store without any measurable effect on fps), read by sentai.camera.
 * frame_log() / peek_col().  Per completed buffer: GPT1 time (1 MHz),
 * buffer slot, MUX owner at completion and the FB2-gated sequence.
 * Purpose: (1) exact FB-done cadence around a MUX flip -- is there dead
 * time, which buffer completes first after the flip; (2) a per-buffer
 * timestamp so a consumer can tell a STALE frame (queued while nobody
 * consumed, see s251 "first grab after idle is old") from a fresh one.
 * Single writer (this hook); readers copy under a critical section. */
#define CAM_FRAME_LOG_N 64u
volatile uint32_t g_cam_buf_ts_us[DEMO_CAMERA_BUFFER_COUNT];
volatile uint32_t g_cam_flog_ts[CAM_FRAME_LOG_N];
volatile uint8_t  g_cam_flog_idx[CAM_FRAME_LOG_N];
volatile uint8_t  g_cam_flog_cam[CAM_FRAME_LOG_N];
volatile uint16_t g_cam_flog_seq[CAM_FRAME_LOG_N];
volatile uint32_t g_cam_flog_head = 0;   /* total entries written */

/* EXP-s289 diagnostic: trace of the CSI and flip interrupts, frozen shortly after a consumer saw the two
 * camera labels change places (sentai_relief_task: label_guard_frame).  One entry per CSI interrupt and per
 * executed flip: GPT1 time (1 MHz) and a packed word:
 *   bit 0 FB1 done, 1 FB2 done, 2 MUX owner (software), 3 MUX pin latch (DR), 4 MUX pin pad (PSR),
 *   5-6 pending id + 1, 7-8 armed id + 1, 9-10 dirty count (max 3), 16-23 sensor frames (low 8),
 *   24-29 frames pushed (low 6), 31 = entry written by the flip interrupt.
 * Writers: the CSI and GPT1 interrupts (same priority, never nested).  Two stores and one compare each. */
#define CAM_ISRLOG_N 128u
volatile uint32_t g_cam_isrlog_ts[CAM_ISRLOG_N], g_cam_isrlog_info[CAM_ISRLOG_N];
volatile uint32_t g_cam_isrlog_head = 0, g_cam_isrlog_stop_at = 0xFFFFFFFFu;
extern volatile uint32_t g_cam_csi_hook_fires;

/* EXP-s289 diagnostic (camera labels exchanged in flight): per pushed frame, does the label put in
 * frameCamQueue (s_csi_in_flight_cam_id: the MUX owner at the previous FB-done) equal the MUX owner now
 * (the tag EXP-s251 validated against picture content)?  Two counters, one store each, same hook. */
static volatile int s_csi_in_flight_cam_id;
volatile uint32_t g_cam_lbl_same = 0, g_cam_lbl_diff = 0;

__attribute__((section(".ramfunc")))
void coralmicro_csi_on_frame_complete(uint32_t bufferAddr) {
    g_cam_csi_hook_fires++;
    if (s_csi_in_flight_cam_id == g_cam_current_id) { g_cam_lbl_same++; } else { g_cam_lbl_diff++; }
    uint32_t now = GPT1->CNT;                       /* 1 MHz free-running */
    int slot = FramebufferPtrToIndex((const uint8_t*)bufferAddr);
    uint32_t h = g_cam_flog_head;
    uint32_t i = h % CAM_FRAME_LOG_N;
    g_cam_flog_ts[i]  = now;
    g_cam_flog_idx[i] = (uint8_t)(slot < 0 ? 0xFF : slot);
    g_cam_flog_cam[i] = (uint8_t)g_cam_current_id;
    g_cam_flog_seq[i] = (uint16_t)g_camera_frame_seq;
    g_cam_flog_head = h + 1u;
    if (slot >= 0 && slot < (int)DEMO_CAMERA_BUFFER_COUNT) {
        g_cam_buf_ts_us[slot] = now;
    }
}

volatile uint32_t g_cam_buf_arm_writes  = 0;
volatile uint32_t g_cam_buf_arm_idx_miss = 0;
/* EXP-s246 iter7 — ARM-TIME per-buffer source tag.
 *
 * Every previous tag was written at or AFTER frame completion:
 *   g_cam_buf_id[]      CSI ISR at that buffer's FB-done, from active_cam
 *                       sampled at ISR entry;
 *   g_cam_buf_id_task[] at dequeue, from the scalar g_cam_last_completed_id.
 * By completion time the association is already ambiguous, which is why the
 * two score IDENTICALLY against pattern content (22/22, 18/18, 24/24 mismatches
 * at ratio(1,1)) and why no relabelling of a completed buffer recovers it.
 * Measured mismatch is also unstable run to run (11..35 of 120 over six runs,
 * against exactly 60 transitions every time) — a race, not an off-by-one.  All
 * three constant corrections (lag-1, lead-1, lag-1-at-flips) scored WORSE than
 * doing nothing.  See experiments/s246_alternation_full_speed/.
 *
 * ARM time is the only unambiguous instant: whichever camera the MUX selects
 * when a buffer is armed is, by construction, the camera that will fill it.
 * This hook is called from inside the NXP CSI driver at exactly that moment.
 *
 * Cost: ONE 8-bit store.  No new branch — the slot-validity test already
 * existed for the counter.  That restraint is deliberate:
 * [[csi-isr-is-timing-sensitive]] records that merely adding an XOR + store to
 * CSI_IRQHandler once broke alternation outright (90 %+ TPU invoke failures),
 * so anything added in CSI ISR context has to be cross-ratio A/B tested before
 * it is trusted.
 *
 * This also retires the dead-code problem: g_cam_buf_id_csi[] was documented as
 * "AUTHORITATIVE" but build #944 reduced on_frame_complete() to a bare counter
 * that discarded bufferAddr, leaving every slot 0xFF forever (measured:
 * csi_untagged = 120/120).  It is now genuinely written — at the right instant.
 *
 * Consumers are NOT switched over yet.  sentai.camera.peek5_tags() already
 * reports this array, so it can be scored against content first; only if it
 * wins does sentai_cam_get_raw_with_recovery start reading it. */
__attribute__((section(".ramfunc")))
void coralmicro_csi_on_buffer_arm(uint32_t bufferAddr) {
    int slot = FramebufferPtrToIndex((const uint8_t*)bufferAddr);
    if (slot >= 0 && slot < (int)DEMO_CAMERA_BUFFER_COUNT) {
        /* MEASURED AND REVERTED (EXP-s246 iter7, build 1600).  Writing
         *     g_cam_buf_id_csi[slot] = (uint8_t)g_cam_current_id;
         * here scored FAR WORSE than the existing completion-time tags:
         *
         *     config            mism_task  mism_isr  mism_csi(arm)
         *     drain0/dirty0        18         18        100 /120
         *     drain0/dirty1         0          0        117 /118
         *     drain1/dirty0        22         22         93 /117
         *
         * At drain0/dirty1, where both existing tags are perfect, the
         * arm-time tag is wrong on essentially every frame.
         *
         * Why the idea was wrong: CSI arms a buffer BEFORE it starts
         * filling it, so g_cam_current_id at arm time is not the camera
         * that will actually write that buffer — arm time is not the
         * unambiguous instant it looks like.  Do not retry this without
         * a different source for "which camera will fill this slot".
         *
         * Reverted rather than left in place: a populated-but-wrong tag
         * array is a worse trap than an unwritten one, which at least
         * announces itself as 0xFF.
         *
         * The added store did NOT regress anything measurable (fps, and
         * both existing tag scores, were unchanged), so the ISR-cost
         * concern from [[csi-isr-is-timing-sensitive]] did not
         * materialise for a single store here. */
        g_cam_buf_arm_writes++;
    } else {
        g_cam_buf_arm_idx_miss++;
    }
    (void)bufferAddr;
}

/* SDK patch 0005 (audit F15): the CSI driver reports an empty-list
 * underflow (kind 1) or overflow (kind 2) here instead of faulting.
 * ISR context: counters only; CombinedWatchdogTask turns a change into
 * SERR_CAM_CSI_QUEUE_FAULT. */
volatile uint32_t g_cam_csi_queue_faults = 0;
volatile uint32_t g_cam_csi_queue_fault_kind = 0;
__attribute__((section(".ramfunc")))
void coralmicro_csi_on_queue_fault(uint32_t kind) {
    g_cam_csi_queue_faults++;
    g_cam_csi_queue_fault_kind = kind;
}
/* Sensor ID of the frame currently in flight in CSI DMA.
 * Because sentai_cam_deferred_flip_isr() flips the analog MUX and updates
 * g_cam_current_id ~40 us after DMA_TSF_DONE (after the next frame's SOF has
 * already started on the previous sensor), the frame completing in the NEXT
 * CSI_IRQHandler belongs to the PREVIOUS g_cam_current_id.  Updated right after
 * CSI_DriverIRQHandler() pushes the finished buffer, so frameCamQueue[] gets
 * the exact physical source sensor on ALL modes: single-cam, ratio(1,1) u=2/u=1,
 * ratio(2,2), ratio(3,1), and ratio(1,3). */
static volatile int s_csi_in_flight_cam_id = 0;

__attribute__((section(".ramfunc")))
int coralmicro_csi_capture_cam_id(void) {
    return s_csi_in_flight_cam_id;
}
#else
/* M4 stub: g_cam_current_id is M7-only.  M4 doesn't drive cameras
 * directly; provide no-ops so fsl_csi.c links cleanly on M4 too. */
void coralmicro_csi_on_frame_complete(uint32_t bufferAddr) {
    (void)bufferAddr;
}
void coralmicro_csi_on_buffer_arm(uint32_t bufferAddr) {
    (void)bufferAddr;
}
void coralmicro_csi_on_queue_fault(uint32_t kind) {
    (void)kind;
}
int coralmicro_csi_capture_cam_id(void) {
    return 0;
}
#endif

/* ---------------------------------------------------------------------------
 * Glitch-free dual-camera switching — "flip on EOF"
 *
 * Armed from sentai_cam_switch() (task context) as an int in {-1, 0, 1}.
 * The CSI ISR below consumes it immediately after g_camera_frame_seq++,
 * which is the exact moment a DMA buffer has just finished filling and
 * the MIPI lane is idle until the next SOF — i.e. we are in VBLANK.
 * Flipping the analogue MUX here guarantees the next DMA buffer is
 * filled 100% by the new sensor; no mid-buffer seam.
 *
 * - g_cam_pending_mux_id : -1 when no switch pending, 0/1 = target cam
 * - g_cam_switch_seq     : written here right after the flip; used by
 *                          sentai_cam_get_raw_with_recovery to detect
 *                          fresh frames from the new sensor
 * - g_cam_switch_pending : set here; cleared by the recovery path after
 *                          the drain completes
 *
 * Owned by sentai_runtime.cc (extern below) — ISR is writer, task-side
 * cam_switch is reader/arm-er.  All three are aligned volatile and
 * single-word, so updates are atomic on Cortex-M7; no lock needed.
 * --------------------------------------------------------------------------- */
extern volatile int      g_cam_pending_mux_id;
extern volatile uint32_t g_cam_switch_seq;
extern volatile bool     g_cam_switch_pending;
extern volatile int      g_cam_current_id;
/* Stateless ratio-alternate scheduler.  Single packed 32-bit word so
 * the ISR gets an atomic snapshot of (a, b) — see sentai_runtime.cc.
 * Layout: high 16 bits = a (cam0 quota), low 16 = b (cam1 quota). */
extern volatile uint32_t g_cam_ratio_packed;

/* Dedicated ISR-safe MUX-flip helper provided by libs/base/gpio.cc —
 * uses atomic DR_SET / DR_CLEAR registers instead of taking g_mutex.
 * MUX polarity shared with camera.cc via cam_mux.h (single source of
 * truth — flipping that header flips both call sites consistently). */
#include "cam_mux.h"
extern void SentaiCamMuxSetFromIsr(bool enable);

/* FreeRTOS notify-from-ISR for flow_task publisher.  Single writer
 * (flow_task.cc) of the handle pointer; ISR reads atomically. */
#include "FreeRTOS.h"
#include "task.h"
extern volatile TaskHandle_t g_flow_pub_isr_task;

/*******************************************************************************
 * Code
 ******************************************************************************/
extern void CSI_DriverIRQHandler(void);

#ifndef CPU_MIMXRT1176CVM8A_cm4
/* CSI_IRQHandler is M7-only — references globals defined in
 * sentai_runtime.cc (M7 binary).  M4 doesn't drive the camera.
 *
 * Section .ramfunc => placed in ITCM (m_text) by linker — single-
 * cycle instruction fetch, no SEMC bus traffic.  Critical because
 * this ISR fires at sensor rate (30-90 Hz) AND contains the early-
 * VBLANK MUX flip whose latency directly affects whether the flip
 * lands in the brief VBLANK window.  Previous default placement
 * (SDRAM via .camera section in linker script) added ~200 ns
 * instruction-fetch latency per branch + bus contention with CSI
 * DMA itself.  See git log for the empirical mid-frame mix bug
 * (build #904 visual A/B i6) that motivated this move. */
__attribute__((section(".ramfunc")))
void CSI_IRQHandler(void)
{
    /* 2026-04-22: gate the counter on the FB2-done flag only.
     *
     * NXP's CSI in BASEADDR_SWITCH mode alternates whole sensor
     * frames between FB1 and FB2 (fsl_csi.c:692-702).  Each IRQ
     * carries one flag.  But under active buffer drain the re-arm
     * path (fsl_csi.c:910-917) causes IRQs to fire about twice per
     * sensor period — we measured 87 Hz with the sensor at 45 Hz.
     *
     * Since FB1-done and FB2-done alternate 1:1 with true sensor
     * frames, gating the counter on either ONE of them gives a
     * stable "one tick per 2 sensor frames" rhythm if we pick FB2,
     * or we match sensor rate exactly if both flags always pair up.
     *
     * Concrete consumers of g_camera_frame_seq:
     *   - post-MUX-switch drain loop  (wants 2 fresh sensor frames)
     *   - ratio-alternate scheduler   (wants uniform cadence)
     *   - PrepTask label s_stg_frame_seq (wants monotonic label)
     *   - flow_task.cc frame_seq stamp (dedup motion samples)
     * None care about raw IRQ count — they all want "per sensor
     * frame" cadence.  Gating solves the drain-threshold off-by-2
     * bug latent in the old code. */
    uint32_t isr_t0 = DWT->CYCCNT;
    uint32_t sr_at_entry = CSI_REG_SR(CSI);
    bool fb2_done = (0U != (sr_at_entry & CSI_SR_DMA_TSF_DONE_FB2_MASK));
    bool fb1_done = (0U != (sr_at_entry & CSI_SR_DMA_TSF_DONE_FB1_MASK));
    /* Build #919-#925 had a SOF-based VBLANK gate here that deferred
     * the MUX flip when SOF fired during the ISR.  Build #932 removed
     * the gate logic — empirical measurement (DWT->CYCCNT histogram
     * over 218 IRQs across two runs) showed ISR latency caps at 2 µs
     * vs ~3000 µs of VBLANK at VGA45.  The gate never deferred a
     * single flip, so it was pure complexity per embeded.md §J.
     * The `g_cam_flips_deferred` / _streak / _forced counters are
     * retained as dead-zero diagnostics for future profiling, in
     * case a future workload extends the ISR. */
    uint32_t fb1_addr = CSI_REG_DMASA_FB1(CSI);
    uint32_t fb2_addr = CSI_REG_DMASA_FB2(CSI);

    /* ITCM-resident ISR (build #905+) — function placed in
     * .ramfunc → m_text (ITCM) for single-cycle instruction fetch.
     * SDRAM placement caused ~200 ns latency per branch; ITCM
     * eliminates that.  ISR ordering kept identical to the
     * stable build #904: NXP driver first, tag writes, then MUX
     * flip last.  Reorg attempts to flip earlier destabilised the
     * board (NXP CSI driver assumes MUX state stable for its
     * queue logic). */
    /* Diagnostic — IRQ delivery jitter signal.  NXP's
     * CSI_DriverIRQHandler (line 864 of fsl_csi.c) skips both
     * buffers when BOTH FB1+FB2 done flags are set at entry — that
     * happens only when our ISR was so delayed that two sensor
     * frames completed before we got serviced.  Counting these
     * tells us whether USB / TPU / other higher-priority ISRs are
     * preempting CSI for a duration > 1 sensor frame (~22 ms at
     * VGA45). Counter writeable from this ISR only — no race. */
    if (fb1_done && fb2_done) {
        g_cam_buf_tag_skip_both++;
    }
    {   /* EXP-s289 interrupt trace (see g_cam_isrlog_ts). */
        uint32_t h = g_cam_isrlog_head;
        if (h < g_cam_isrlog_stop_at) {
            uint32_t dc = g_cam_dirty_pending_count;
            uint32_t i = h & (CAM_ISRLOG_N - 1u);
            g_cam_isrlog_ts[i] = GPT1->CNT;
            g_cam_isrlog_info[i] = (fb1_done ? 1u : 0u) | (fb2_done ? 2u : 0u) | ((uint32_t)(g_cam_current_id & 1) << 2)
                | (((GPIO11->DR >> 8) & 1u) << 3) | (((GPIO11->PSR >> 8) & 1u) << 4)
                | (((uint32_t)(g_cam_pending_mux_id + 1) & 3u) << 5) | (((uint32_t)(g_cam_flip_armed_id + 1) & 3u) << 7)
                | ((dc > 3u ? 3u : dc) << 9) | ((g_camera_sensor_frames & 0xFFu) << 16) | ((g_cam_csi_hook_fires & 0x3Fu) << 24);
            g_cam_isrlog_head = h + 1u;
        }
    }

    CSI_DriverIRQHandler();
    __DSB();

    if (fb1_done || fb2_done) {
        s_csi_in_flight_cam_id = g_cam_current_id;
    }

    /* Build #944 — countdown of pending dirty marks.  Set to N at
     * MUX flip; decremented per FB-done that consumes a mark.
     * NASA §11: ISR is the single writer (this site + post-flip),
     * single read here, atomic 32-bit store. */
    uint32_t pend_in = g_cam_dirty_pending_count;
    bool dirty_now = (pend_in > 0u);
    int active_cam = g_cam_current_id;
    if (fb2_done) g_camera_frame_seq++;
    if (fb1_done || fb2_done) {
        g_camera_sensor_frames++;
        /* ISR-paced rendezvous with flow_task publisher.  embeded.md §C:
         * ISR captures the event, defers ALL work to task context.
         * Notify on every sensor frame (fb1_done OR fb2_done) so Flow
         * runs at full sensor rate.  Trajectory quality at this rate
         * is reproducibility-checked per session vs the FB2-only
         * cadence; offline replay validation can be re-run on demand.
         *
         * Single-writer (flow_task only) of g_flow_pub_isr_task; ISR
         * reads atomically (32-bit aligned ptr on M7).  When NULL the
         * publisher is not running -- no notify, zero ISR cost. */
        TaskHandle_t pub = (TaskHandle_t)g_flow_pub_isr_task;
        if (pub != NULL) {
            BaseType_t hpw = pdFALSE;
            vTaskNotifyGiveFromISR(pub, &hpw);
            portYIELD_FROM_ISR(hpw);
        }
    }
    /* Bounded 2-iteration loop (NASA §1, §2). */
    uint32_t pend_consumed = 0u;
    for (int k = 0; k < 2; ++k) {
        bool done   = (k == 0) ? fb1_done : fb2_done;
        uint32_t a  = (k == 0) ? fb1_addr : fb2_addr;
        if (!done) continue;
        g_cam_last_completed_id = active_cam;
        int idx = FramebufferPtrToIndex((const uint8_t*)a);
        if (idx < 0 || idx >= (int)DEMO_CAMERA_BUFFER_COUNT) {
            g_cam_buf_tag_idx_miss++;
            continue;
        }
        g_cam_buf_id[idx] = (uint8_t)active_cam;
        g_cam_buf_tag_writes++;
        if (dirty_now && pend_in - pend_consumed > 0u) {
            g_cam_buf_dirty[idx] = 1u;
            g_cam_buf_dirty_marks++;
            pend_consumed++;
        } else {
            /* Build #953 — clear stale dirty bit on a fresh fill.
             * Without this, a dirty mark from an earlier flip
             * lingers across buffer reuse cycles and makes the
             * consumer skip CLEAN data; the consumer then falls
             * through to the blocking-grab path that never checked
             * dirty, returning a different buffer that might have
             * BEEN dirty (the in-flight at THIS flip).  Net effect:
             * scrambled buffers slip through despite the marker.
             * Clearing here is safe: we are in the FB-done IRQ for
             * THIS slot, holding the only writer of g_cam_buf_dirty
             * for this slot in this instant. */
            g_cam_buf_dirty[idx] = 0u;
        }
    }
    if (pend_consumed > 0u) {
        g_cam_dirty_pending_count = pend_in - pend_consumed;
    }

    /* Stateless ratio scheduler. */
    uint32_t packed = g_cam_ratio_packed;
    uint32_t ra = (packed >> 16) & 0xFFFFu;
    uint32_t rb = packed & 0xFFFFu;
    uint32_t total = ra + rb;
    if (total > 0u && g_cam_pending_mux_id < 0) {
        uint32_t pos = ((g_cam_ratio_unit == 1u) ? g_camera_sensor_frames : g_camera_frame_seq) % total;
        int target = (pos < ra) ? 0 : 1;
        if (target != g_cam_current_id) {
            g_cam_pending_mux_id = target;
        }
    }

    /* Consume pending MUX flip in VBLANK (build #932 simplified).
     *
     * No software VBLANK gate — empirical CSI ISR latency is 2 µs
     * peak, ~0 µs avg (DWT cycle counter, build #925 measurement).
     * That's a 1500× margin against the ~3 ms sensor VBLANK at
     * VGA45, so the flip ALWAYS lands in VBLANK as long as the ISR
     * gets serviced (NVIC priority + ITCM placement guarantees).
     * Keeping the post-flip re-tag — empirically load-bearing for
     * the multi-writer architecture (build #911 vs #912 diff). */
    int pending = g_cam_pending_mux_id;
    if (pending >= 0) {
        bool level = (CAM_MUX_LEVEL_FOR_ID(pending) != 0);
        (void)level;
        if (g_cam_flip_delay_us == 0u) {
            /* Legacy immediate flip (diagnostics only; races the FE packet). */
            SentaiCamMuxSetFromIsr(CAM_MUX_LEVEL_FOR_ID(pending) != 0);
            g_cam_switch_seq     = g_camera_frame_seq;
            g_cam_switch_pending = true;
            g_cam_current_id     = pending;
            g_cam_pending_mux_id = -1;
            g_cam_vblank_flips++;
            g_cam_dirty_pending_count = g_cam_dirty_consecutive_n;
        } else if (g_cam_flip_armed_id < 0) {
            /* Arm GPT1 OCR2; the flip executes in sentai_cam_deferred_flip_isr.
             * g_cam_pending_mux_id stays >= 0 until then so the ratio
             * scheduler does not re-arm and the 2nd IRQ of this frame
             * (re-arm path) is ignored by the armed check. */
            g_cam_flip_armed_id = pending;
            GPT1->OCR[1] = GPT1->CNT + g_cam_flip_delay_us;
            GPT1->SR = GPT_SR_OF2_MASK;
            GPT1->IR |= GPT_IR_OF2IE_MASK;
            g_cam_flips_deferred++;
        }
    }

    /* Build #942: ISR-exit timing instrumentation removed (#925
     * established peak = 2 µs across thousands of IRQs; the 1500×
     * margin vs the ~3 ms VBLANK at VGA45 settled the question, so
     * the histogram pays no further cost).  The DWT->CYCCNT read
     * stays in case future profiling needs it. */
    (void)isr_t0;
}
/* GPT1 output-compare 2 handler (called from GPT1_IRQHandler, libs/base/
 * timer.cc, M7 only).  Executes the MUX flip armed by CSI_IRQHandler.
 * Shares the flip-state globals with the CSI ISR: GPT1_IRQn is set to the
 * CSI priority (5) in BOARD_InitCamera so the two never preempt each
 * other and there is one writer at a time. */
__attribute__((section(".ramfunc")))
void sentai_cam_deferred_flip_isr(void)
{
    int pending = g_cam_flip_armed_id;
    if (pending < 0) return;
    SentaiCamMuxSetFromIsr(CAM_MUX_LEVEL_FOR_ID(pending) != 0);
    {   /* EXP-s289 interrupt trace: the flip, after the pin write. */
        uint32_t h = g_cam_isrlog_head;
        if (h < g_cam_isrlog_stop_at) {
            uint32_t i = h & (CAM_ISRLOG_N - 1u);
            g_cam_isrlog_ts[i] = GPT1->CNT;
            g_cam_isrlog_info[i] = 0x80000000u | ((uint32_t)(pending & 1) << 2) | (((GPIO11->DR >> 8) & 1u) << 3)
                | (((GPIO11->PSR >> 8) & 1u) << 4) | ((g_camera_sensor_frames & 0xFFu) << 16);
            g_cam_isrlog_head = h + 1u;
        }
    }
    g_cam_switch_seq     = g_camera_frame_seq;
    g_cam_switch_pending = true;
    g_cam_current_id     = pending;
    g_cam_pending_mux_id = -1;
    g_cam_flip_armed_id  = -1;
    g_cam_vblank_flips++;
    g_cam_flips_executed++;
    /* Build #952 — runtime-settable via g_cam_dirty_consecutive_n. */
    g_cam_dirty_pending_count = g_cam_dirty_consecutive_n;
}
/* Weak fallbacks so the camera library links into vendor examples (blink_led
 * etc.) that do not carry the SentAI runtime; sentai_runtime.cc / flow_task.cc
 * provide the strong definitions.  2026-10-31. */
__attribute__((weak)) volatile int      g_cam_current_id     = 0;
__attribute__((weak)) volatile uint32_t g_cam_switch_seq     = 0;
__attribute__((weak)) volatile bool     g_cam_switch_pending = false;
__attribute__((weak)) volatile int      g_cam_pending_mux_id = -1;
__attribute__((weak)) volatile uint32_t g_cam_ratio_packed   = 0;
__attribute__((weak)) volatile TaskHandle_t g_flow_pub_isr_task = NULL;
#endif /* !CPU_MIMXRT1176CVM8A_cm4 */

void BOARD_EarlyInitCamera(void)
{
    /* If the camera I2C bus should be released by sending I2C sequence,
     * add the code here.
     */
}

void BOARD_InitCameraResource(void)
{
    // BOARD_Camera_I2C_Init();

    /* CSI MCLK is connect to dedicated 24M OSC, so don't need to configure it. */
}

status_t BOARD_InitMipiCsi(void)
{
    csi2rx_config_t csi2rxConfig = {0};

    /* This clock should be equal or faster than the receive byte clock,
     * D0_HS_BYTE_CLKD, from the RX DPHY. For this board, there are two
     * data lanes, the MIPI CSI pixel format is 16-bit per pixel, the
     * max resolution supported is 720*1280@30Hz, so the MIPI CSI2 clock
     * should be faster than 720*1280*30 = 27.6MHz, choose 60MHz here.
     */
    const clock_root_config_t csi2ClockConfig = {
        .clockOff = false,
        .mux      = 5,
        .div      = 8,
    };

    /* ESC clock should be in the range of 60~80 MHz */
    const clock_root_config_t csi2EscClockConfig = {
        .clockOff = false,
        .mux      = 5,
        .div      = 8,
    };

    /* UI clock should be equal or faster than the input pixel clock.
     * The camera max resolution supported is 720*1280@30Hz, so this clock
     * should be faster than 720*1280*30 = 27.6MHz, choose 60MHz here.
     */
    const clock_root_config_t csi2UiClockConfig = {
        .clockOff = false,
        .mux      = 5,
        .div      = 8,
    };

    if (kStatus_Success != BOARD_VerifyCameraClockSource())
    {
        /* 2026-10-30: was `while (1) {}` in camera_task at priority 4 —
         * starved USB and the watchdog kicker.  Report instead. */
        PRINTF("MIPI CSI clock source not valid\r\n");
        return kStatus_Fail;
    }

    /* MIPI CSI2 connect to CSI. */
    CLOCK_EnableClock(kCLOCK_Video_Mux);
    VIDEO_MUX->VID_MUX_CTRL.SET = (VIDEO_MUX_VID_MUX_CTRL_CSI_SEL_MASK);

    CLOCK_SetRootClock(kCLOCK_Root_Csi2, &csi2ClockConfig);
    CLOCK_SetRootClock(kCLOCK_Root_Csi2_Esc, &csi2EscClockConfig);
    CLOCK_SetRootClock(kCLOCK_Root_Csi2_Ui, &csi2UiClockConfig);

    /* The CSI clock should be faster than MIPI CSI2 clk_ui. The CSI clock
     * is bus clock.
     */
    if (DEMO_CSI_CLK_FREQ < DEMO_MIPI_CSI2_UI_CLK_FREQ)
    {
        PRINTF("CSI clock should be faster than MIPI CSI2 ui clock.\r\n");
        return kStatus_Fail;
    }

    /* MIPI DPHY power on and isolation off. */
    PGMC_BPC4->BPC_POWER_CTRL |= (PGMC_BPC_BPC_POWER_CTRL_PSW_ON_SOFT_MASK | PGMC_BPC_BPC_POWER_CTRL_ISO_OFF_SOFT_MASK);

    /*
     * Initialize the MIPI CSI2
     *
     * From D-PHY specification, the T-HSSETTLE should in the range of 85ns+6*UI to 145ns+10*UI
     * UI is Unit Interval, equal to the duration of any HS state on the Clock Lane
     *
     * T-HSSETTLE = csi2rxConfig.tHsSettle_EscClk * (Tperiod of RxClkInEsc)
     *
     * csi2rxConfig.tHsSettle_EscClk setting for camera:
     *
     *    Resolution  |  frame rate  |  T_HS_SETTLE
     *  =============================================
     *     720P       |     30       |     0x12
     *  ---------------------------------------------
     *     720P       |     15       |     0x17
     *  ---------------------------------------------
     *      VGA       |     30       |     0x1F
     *  ---------------------------------------------
     *      VGA       |     15       |     0x24
     *  ---------------------------------------------
     *     QVGA       |     30       |     0x1F
     *  ---------------------------------------------
     *     QVGA       |     15       |     0x24
     *  ---------------------------------------------
     */
    static const uint32_t csi2rxHsSettle[][3] = {
        {
            /* sentai 2026-04-25: VGA 640x480 @ 90 fps.  Pixel rate
             * 27.6 MP/s = identical to 720P/30 lane rate -> use 0x12
             * (same as 720P/30 entry below). */
            kVIDEO_ResolutionVGA,
            90,
            0x12,
        },
        {
            /* sentai 2026-04-25: VGA 640x480 @ 60 fps.  Pixel rate
             * 18.4 MP/s, between VGA45 (13.8) and VGA90 (27.6) ->
             * use 0x16 (between VGA45's 0x18 and 720P/30's 0x12). */
            kVIDEO_ResolutionVGA,
            60,
            0x16,
        },
        {
            /* SXGA 1280x960 @ 15 fps (fsl_ov5640.c: PLL 896 MHz, sysdiv 4;
             * EXP-s264).  Lane rate 2/3 of the 22-fps row's -> between that
             * row's old 0x14 (sysdiv 4 on PLL 672) and 0x12. */
            FSL_VIDEO_RESOLUTION(1280, 960),
            15,
            0x13,
        },
        {
            /* sentai 2026-04-25: SXGA 1280x960 at 22.6 fps (PLL 672 MHz, the
             * pre-2026-11-01 "30" row, legacy 4 B/px capture).  Pixel rate
             * 27.7 MP/s ~ 720P/30 -> 0x12. */
            FSL_VIDEO_RESOLUTION(1280, 960),
            22,
            0x12,
        },
        {
            /* SXGA 1280x960 @ 30 fps (PLL 896 MHz, sysdiv 2; EXP-s260).  Lane
             * rate 4/3 of the 22-fps row's; 0x12 measured fine (s260/s262/s264);
             * sentai.camera.csi_settle() overrides for tuning. */
            FSL_VIDEO_RESOLUTION(1280, 960),
            30,
            0x12,
        },
        {
            kVIDEO_Resolution1080P,
            15,
            0x12,
        },
        {
            kVIDEO_Resolution720P,
            30,
            0x12,
        },
        {
            kVIDEO_Resolution720P,
            15,
            0x17,
        },
        {
            kVIDEO_ResolutionVGA,
            30,
            0x1F,
        },
        {
            /* sentai VGA @ 45 fps (2nd attempt) — paired with the
             * VGA/45 row in fsl_ov5640.c (pllCtrl2=0x54 PLL mult 84,
             * 1.5× VGA/30's mult 56).  T-HSSETTLE shorter because
             * lane rate scales with PLL; 0x18 = 3/4 of VGA/30's
             * 0x1F. Tune down to 0x15 / 0x12 if lane-sync is robust. */
            kVIDEO_ResolutionVGA,
            45,
            0x18,
        },
        {
            /* sentai VGA @ 60 fps — lane rate 2× VGA/30; T-HSSETTLE
             * interpolated downward: 0x1F × 1/2 ≈ 0x10.  Start at 0x12
             * (same as 720p/30 which worked).  Paired with VGA/60 row
             * in fsl_ov5640.c. */
            kVIDEO_ResolutionVGA,
            60,
            0x12,
        },
        {
            kVIDEO_ResolutionVGA,
            15,
            0x24,
        },
        {
            kVIDEO_ResolutionQVGA,
            30,
            0x1F,
        },
        {
            kVIDEO_ResolutionQVGA,
            15,
            0x24,
        },
    };

    csi2rxConfig.laneNum          = DEMO_CAMERA_MIPI_CSI_LANE;
    csi2rxConfig.tHsSettle_EscClk = 0x12;

    /* Lookup keyed on the RUNTIME fps (g_runtime_fps), not the
     * compile-time DEMO_CAMERA_FRAME_RATE.  When sentai_cam_init_fps()
     * boots the camera at a non-default rate (e.g. 45 fps), the MIPI
     * D-PHY lane rate scales with the OV5640 PLL and the receiver
     * needs the matching T-HSSETTLE — otherwise the first MIPI sync
     * lands outside the lane-settling window, the receiver mis-samples,
     * and the warm-up `select(); select(); select()` sequence dead-
     * locks (CSI ISR never sees a clean EOF, drain timeout fires,
     * fallback path takes the mutex while ISR is mid-recovery →
     * REPL wedge).  Caught 2026-04-26 build #986 retro by diffing
     * `80d574c9 "45 fps stabil si switch"` against current tree:
     * stable build paired the table row with the macro by setting
     * DEMO_CAMERA_FRAME_RATE=45 at compile time. */
    for (uint8_t i = 0; i < ARRAY_SIZE(csi2rxHsSettle); i++)
    {
        if ((FSL_VIDEO_RESOLUTION(g_runtime_cam_w, g_runtime_cam_h) == csi2rxHsSettle[i][0]) &&
            (csi2rxHsSettle[i][1] == g_runtime_fps))
        {
            csi2rxConfig.tHsSettle_EscClk = csi2rxHsSettle[i][2];
            break;
        }
    }
    if (g_sentai_csi_hs_settle != 0) {
        csi2rxConfig.tHsSettle_EscClk = (uint8_t)g_sentai_csi_hs_settle;   /* EXP-s259 override */
        printf("CSI2RX: T-HSSETTLE override 0x%02lX\r\n", g_sentai_csi_hs_settle);
    }

    CSI2RX_Init(MIPI_CSI2RX, &csi2rxConfig);
    return kStatus_Success;
}

static status_t BOARD_VerifyCameraClockSource(void)
{
    status_t status;
    uint32_t srcClkFreq;
    /*
     * The MIPI CSI clk_ui, clk_esc, and core_clk are all from
     * System PLL3 (PLL_480M). Verify the clock source to ensure
     * it is ready to use.
     */
    srcClkFreq = CLOCK_GetPllFreq(kCLOCK_PllSys3);

    if (480 != (srcClkFreq / 1000000))
    {
        status = kStatus_Fail;
    }
    else
    {
        status = kStatus_Success;
    }

    return status;
}

void BOARD_InitPxp(void)
{
    /*
     * Configure the PXP for rotate and scale.
     */
    PXP_Init(DEMO_PXP);

    PXP_SetProcessSurfaceBackGroundColor(DEMO_PXP, 0U);

#if DEMO_ROTATE_FRAME
    PXP_SetProcessSurfacePosition(DEMO_PXP, 0U, 0U, DEMO_BUFFER_HEIGHT - 1U, DEMO_BUFFER_WIDTH - 1U);
#else
    PXP_SetProcessSurfacePosition(DEMO_PXP, 0U, 0U, DEMO_BUFFER_WIDTH - 1U, DEMO_BUFFER_HEIGHT - 1U);
#endif

    /* Disable AS. */
    PXP_SetAlphaSurfacePosition(DEMO_PXP, 0xFFFFU, 0xFFFFU, 0U, 0U);

    PXP_EnableCsc1(DEMO_PXP, false);
}

status_t BOARD_InitCamera(void)
{
    status_t status;
    status_t result = kStatus_Success;
    camera_config_t cameraConfig;

    memset(&cameraConfig, 0, sizeof(cameraConfig));

    BOARD_InitCameraResource();

    /* CSI receiver stores XRGB8888 (32-bit per pixel).  Required for
     * fsl_csi.c CSI_Init() to enable CR18.PARALLEL24_EN — the 24-bit
     * parallel data path that matches MIPI CSI2RX's default RGB888
     * output (after sensor RGB565 -> upconversion in MIPI pipeline).
     * RGB565 receiver attempted 2026-04-25 but produced 2x2-tile
     * garbage; see header comment for details. */
    /* CSI receiver format: XYUV8888 in YUV mode, XRGB8888 otherwise.  Both
     * are 4 BPP (the MIPI bridge upconverts the sensor's 16-bit stream to
     * 32-bit either way), so the buffer/pitch math is identical. */
    cameraConfig.pixelFormat                = g_sentai_camera_yuv_mode
                                                  ? kVIDEO_PixelFormatXYUV
                                                  : kVIDEO_PixelFormatXRGB8888;
    cameraConfig.bytesPerPixel              = DEMO_CAMERA_BUFFER_BPP;
    cameraConfig.resolution                 = FSL_VIDEO_RESOLUTION(g_runtime_cam_w, g_runtime_cam_h);
    cameraConfig.frameBufferLinePitch_Bytes = g_runtime_cam_w * DEMO_CAMERA_BUFFER_BPP;
    cameraConfig.interface                  = kCAMERA_InterfaceGatedClock;
    cameraConfig.controlFlags               = DEMO_CAMERA_CONTROL_FLAGS;
    cameraConfig.framePerSec                = g_runtime_fps;

    /* EXP-s259: 2 bytes/pixel receiver probe (see g_sentai_csi_bus_bits). */
    csiResource.dataBus = kCSI_DataBus24Bit;
    {
        /* The receiver counts pixel-link cycles per line; wdiv=2 declares half
         * the sensor width (for stream formats that carry two pixels per cycle,
         * e.g. legacy YUV420).  The stored row is then (w/wdiv)*bpp bytes. */
        uint32_t rw  = g_runtime_cam_w / g_sentai_csi_wdiv;
        uint32_t rh  = g_runtime_cam_h;
        uint32_t bpp = sentai_camera_csi_probe_bpp();
        if (g_sentai_csi_rx_w && g_sentai_csi_rx_h) { rw = g_sentai_csi_rx_w; rh = g_sentai_csi_rx_h; }
        if (g_sentai_csi_bus_bits == 16) {
            csiResource.dataBus      = kCSI_DataBus16Bit;
            cameraConfig.pixelFormat = kVIDEO_PixelFormatYUYV;
        } else if (g_sentai_csi_bus_bits == 8) {
            csiResource.dataBus      = kCSI_DataBus8Bit;
            cameraConfig.pixelFormat = kVIDEO_PixelFormatRAW8;
        }
        if (g_sentai_csi_bus_bits != 24 || g_sentai_csi_wdiv != 1 || g_sentai_csi_rx_w) {
            cameraConfig.bytesPerPixel              = bpp;
            cameraConfig.resolution                 = FSL_VIDEO_RESOLUTION(rw, rh);
            cameraConfig.frameBufferLinePitch_Bytes = rw * bpp;
        }
    }

    status = CAMERA_RECEIVER_Init(&cameraReceiver, &cameraConfig, NULL, NULL);
    printf("CAMERA_RECEIVER_Init = %ld\r\n", status);

    if (g_sentai_csi_cr18_or != 0) {
        /* CSI_Init() just rewrote CR18 (AHB_HPROT only); CSI_Start() later
         * preserves all bits except MASK_OPTION, so OR ours in here. */
        CSI->CR18 |= g_sentai_csi_cr18_or;
    }
    if (g_sentai_csi_cr20_or != 0) {
        CSI->CR20 |= g_sentai_csi_cr20_or;
    }
    g_sentai_csi_cr1_last  = CSI->CR1;
    g_sentai_csi_cr3_last  = CSI->CR3;
    g_sentai_csi_cr18_last = CSI->CR18;
    if (g_sentai_csi_bus_bits != 24 || g_sentai_csi_cr18_or != 0 ||
        g_sentai_csi_cr20_or != 0 || g_sentai_csi_wdiv != 1 || g_sentai_csi_rx_w) {
        printf("CSI probe: bus=%lu wdiv=%lu CR1=%08lX CR3=%08lX CR18=%08lX CR20=%08lX IMAG=%08lX FBUF=%08lX\r\n",
               g_sentai_csi_bus_bits, g_sentai_csi_wdiv, CSI->CR1, CSI->CR3, CSI->CR18,
               CSI->CR20, CSI->IMAG_PARA, CSI->FBUF_PARA);
    }

    /* sentai TPU-pipeline fix (2026-04-22): CSI_IRQHandler runs at
     * the ARM NVIC default priority = 0 = HIGHER than USB_OTG2
     * (which is at configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 2).
     * At 45 fps + a few µs of ISR work, CSI steadily preempts
     * USB_OTG2 completion handling, causing ~43% of bulk URBs to
     * miss their 50 ms sema timeout under pipeline load.  The CSI
     * handler does NOT call FreeRTOS APIs (only GPIO + atomic
     * counter increments), so it is safe to move BELOW the FreeRTOS
     * syscall priority boundary.  Priority 5 puts CSI below USB
     * (2) so USB IOC handling is never preempted by the camera. */
    NVIC_SetPriority(CSI_IRQn, 5);
    /* The deferred MUX flip runs in GPT1_IRQHandler (output compare 2):
     * same priority as the CSI ISR so the two never preempt each other
     * and the flip-state globals keep a single writer at a time. */
    NVIC_SetPriority(GPT1_IRQn, 5);

    if (BOARD_InitMipiCsi() != kStatus_Success) {
        return kStatus_Fail;
    }

    /* Sensor output format: YUYV (YUV422) in YUV mode so the OV5640's CMX
     * matrix does RGB->YUV on-sensor; RGB565 otherwise.  Both 16-bit/pixel. */
    cameraConfig.pixelFormat   = g_sentai_camera_yuv_mode
                                     ? kVIDEO_PixelFormatYUYV
                                     : kVIDEO_PixelFormatRGB565;
    cameraConfig.bytesPerPixel = 2;
    cameraConfig.resolution    = FSL_VIDEO_RESOLUTION(g_runtime_cam_w, g_runtime_cam_h);
    cameraConfig.interface     = kCAMERA_InterfaceMIPI;
    cameraConfig.controlFlags  = DEMO_CAMERA_CONTROL_FLAGS;
    cameraConfig.framePerSec   = g_runtime_fps;
    cameraConfig.csiLanes      = DEMO_CAMERA_MIPI_CSI_LANE;

    status = CAMERA_DEVICE_Init(&cameraDevice, &cameraConfig);
    printf("CAMERA_DEVICE_Init = %ld\n", status);
    if (status != kStatus_Success) result = status;

    status = CAMERA_DEVICE_Start(&cameraDevice);
    printf("CAMERA_DEVICE_Start = %ld\n", status);
    if (status != kStatus_Success && result == kStatus_Success) result = status;

    /* Submit the empty frame buffers to buffer queue. */
    for (uint32_t i = 0; i < DEMO_CAMERA_BUFFER_COUNT; i++)
    {
        status = CAMERA_RECEIVER_SubmitEmptyBuffer(&cameraReceiver, (uint32_t)(framebuffers[i]));
        // printf("CAMERA_RECEIVER_SubmitEmptyBuffer (%08lX) = %ld\n", (uint32_t)framebuffers[i], status);
    }
    return result;
}

void BOARD_PxpConfig(void)
{
    PXP_SetProcessSurfaceBackGroundColor(DEMO_PXP, 0);
    /* Rotate and scale the camera input to fit display output. */
#if DEMO_ROTATE_FRAME
    /* The PS rotate and scale could not work at the same time, so rotate the output. */
    PXP_SetRotateConfig(DEMO_PXP, kPXP_RotateOutputBuffer, kPXP_Rotate90, kPXP_FlipDisable);
    PXP_SetProcessSurfaceScaler(DEMO_PXP, DEMO_CAMERA_WIDTH, DEMO_CAMERA_HEIGHT, DEMO_BUFFER_HEIGHT, DEMO_BUFFER_WIDTH);
#else
    PXP_SetProcessSurfaceScaler(DEMO_PXP, DEMO_CAMERA_WIDTH, DEMO_CAMERA_HEIGHT, DEMO_BUFFER_WIDTH, DEMO_BUFFER_HEIGHT);
#endif
}

uint8_t* IndexToFramebufferPtr(int index) {
  if (index < 0 || index >= DEMO_CAMERA_BUFFER_COUNT) {
    return NULL;
  }
  return (uint8_t*)(framebuffers[index]);
}

/* Build #925 — kept in SDRAM (m_text full from base CSI ISR + fsl_csi
 * driver already in ITCM).  Moving this here was tried in #922 and
 * gave no measurable accuracy improvement; reverted to free m_text
 * for the timing instrumentation.  If a future profiling round
 * shows the SEMC fetch is on the hot path, revisit by also moving
 * something else OUT of ITCM. */
int FramebufferPtrToIndex(const uint8_t* framebuffer_ptr) {
  for (int i = 0; i < DEMO_CAMERA_BUFFER_COUNT; ++i) {
    if ((uint8_t*)(framebuffers[i]) == framebuffer_ptr) {
      return i;
    }
  }
  return -1;
}

typedef struct {
	uint16_t start;
	uint16_t end;
} reg_range_t;

void CamDumpRegistersOnly(void)
{
    uint8_t val;
    reg_range_t ov5640_regs[] = {
            {0x3000, 0x3052},
            {0x3100, 0x3108},
            {0x3200, 0x3211},
            {0x3400, 0x3406},
            {0x3500, 0x350D},
            {0x3600, 0x3606},
            {0x3800, 0x3821},
            {0x3A00, 0x3A25},
            {0x3B00, 0x3B0C},
            {0x3c00, 0x3c1e},
            {0x3d00, 0x3d21},
            {0x3f00, 0x3f02},
            {0x4000, 0x4033},
            {0x4201, 0x4202},
            {0x4300, 0x430d},
            {0x4400, 0x4431},
            {0x4600, 0x460d},
            {0x4709, 0x4745},
            {0x4800, 0x4837},
            {0x4900, 0x4902},
            {0x5000, 0x5063},
            {0x5180, 0x51d0},
            {0x5300, 0x530f},
            {0x5380, 0x538d},
            {0x5480, 0x5490},
            {0x5580, 0x558c},
            {0x5600, 0x5606},
            {0x5680, 0x56a2},
            {0x5800, 0x5849},
            {0x6000, 0x603f}
    };

    printf("Camera %ux%u@%d %d bits per pixel\n",
    (unsigned)g_runtime_cam_w, (unsigned)g_runtime_cam_h, (int)g_runtime_fps, DEMO_CAMERA_BUFFER_BPP * 8);

    for (int n=0; n<sizeof(ov5640_regs)/sizeof(ov5640_regs[0]); n++)
    {
        for (uint16_t reg = ov5640_regs[n].start; reg <= ov5640_regs[n].end; reg++)
        {
            status_t ret = BOARD_Camera_I2C_ReceiveSCCB(0x3c, reg, 2, &val, sizeof(val));
            printf ("0x%04X = 0x%02X (err: %ld)\n", reg, val, ret);
        }
    }
}

void CamDumpRegisters(void)
{
    uint16_t ov5640_regs[] = {
        0x3034, 0x3035, 0x3036, 0x3037, 0x4837, 0x3108
    };
    uint8_t val;

    printf("Camera %ux%u@%d %d bits per pixel\n",
    (unsigned)g_runtime_cam_w, (unsigned)g_runtime_cam_h, (int)g_runtime_fps, DEMO_CAMERA_BUFFER_BPP * 8);

    for (int n=0; n<sizeof(ov5640_regs)/sizeof(ov5640_regs[0]); n++)
    {
        status_t ret = BOARD_Camera_I2C_ReceiveSCCB(0x3c, ov5640_regs[n], 2, &val, sizeof(val));
        printf ("0x%04X = 0x%02X (err: %ld)\n", ov5640_regs[n], val, ret);
    }

    uint32_t base1 = 0x40CC0000;
    uint16_t offset1[] = {0x2480, 0x2580, 0x2500};

    for (int n=0; n<sizeof(offset1)/sizeof(offset1[0]); n++)
    {
        printf ("0x%08lX=%08lX\n", base1 + offset1[n], *(uint32_t*)(base1 + offset1[n]));
    }

    uint32_t base2 = 0x400E4000;
    uint16_t offset2[] = {0x00EC};

    for (int n=0; n<sizeof(offset2)/sizeof(offset2[0]); n++)
    {
        printf ("0x%08lX=%08lX\n", base2 + offset2[n], *(uint32_t*)(base2 + offset2[n]));
    }

    for (int n=0; n<14; n++)
    {
        printf ("40810%03X=%08lX\n",0x100 + (n * 4),
            *(uint32_t*)(0x40810000 + 0x100 + (n * 4)));
    }
}
