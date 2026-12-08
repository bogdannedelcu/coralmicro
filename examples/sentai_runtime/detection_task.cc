// detection_task.cc — Pipelined camera→PXP→TPU detection engine
//
// Architecture (double-buffered staging):
//
//   PrepTask (prio 2)                InferTask (prio 3)
//   ──────────────────               ──────────────────────────
//   wait(staging_free)               wait(prep_done)
//   cam_get_raw()                    memcpy staging→tensor  ~0.5ms
//   PXP → staging_buf   ~2ms        give(staging_free)     ← PrepTask can start next
//   int8 quant staging   ~1ms       Invoke()               ~30ms (USB blocks→PrepTask runs)
//   give(prep_done)                  NMS + push to queue
//   ↑ loop                           ↑ loop
//
// Memory safety:
//   - staging_buf: only PrepTask writes (via PXP+quant), only InferTask reads (memcpy)
//   - tensor_buf:  only InferTask writes (memcpy), only Invoke reads (USB bounce copy)
//   - Semaphores enforce strict handoff — never concurrent access.
//   - PXP hardware: only used by PrepTask (InferTask never touches PXP).

#include "detection_task.h"
#include "sentai_tracker.h"
#include "sentai_error.h"
#include "sentai_health.h"
#include "sentai_prep.h"        // Phase 1b: aux slot fan-out
#include "sentai_log.h"
#include "slam_task.h"          // Phase 1c: signal SlamTask after SLOT_RGB_64

// Forward decl — defined in sentai_runtime.cc (.sdram_text).  PXP HW
// path for XRGB→Y8 conversion (kPXP_OutputPixelFormatY8) used by the
// aux slot publishing block in prep_task_fn.
extern "C" int sentai_pxp_xrgb_to_y8(const uint8_t* src, int src_w, int src_h,
                                      uint8_t* dst, int dst_w, int dst_h);

#include <cmath>
#include <cstdio>
#include <cstring>

#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
#ifndef SENTAI_RUNTIME_CAMERA_W
#define SENTAI_RUNTIME_CAMERA_W 640
#endif
#ifndef SENTAI_RUNTIME_CAMERA_H
#define SENTAI_RUNTIME_CAMERA_H 480
#endif
#define DEMO_CAMERA_WIDTH  SENTAI_RUNTIME_CAMERA_W
#define DEMO_CAMERA_HEIGHT SENTAI_RUNTIME_CAMERA_H
#else
#include "libs/camera/camera.h"
#include "libs/camera/camera_support.h"
#include "libs/base/timer.h"
#endif
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"
#include "third_party/freertos_kernel/include/queue.h"
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU)
#if (__CORTEX_M == 7)
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/cm7/fsl_cache.h"
#endif
#include "fsl_pxp.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_edma.h"
#endif

// ---------------------------------------------------------------------------
// External C functions from sentai_runtime.cc (thin wrappers)
// ---------------------------------------------------------------------------
extern "C" {
    int sentai_tpu_is_ready(void);
    int sentai_tpu_invoke_internal(void);  // no pipeline guard
    int sentai_tpu_invoke_with_input(uint8_t* input_buf);  // Step 4 direct path
    int sentai_tpu_invoke_slot_with_input(int slot, uint8_t* buf);  // Phase 2 multi-slot
    /* Stateless ratio-alternate scheduler word, OWNED by sentai_runtime.cc.
     * Hi 16 = a (cam0 quota), lo 16 = b (cam1 quota); zero = inactive.
     * Read here as the override key for force_parity (see PrepTask body). */
    extern volatile uint32_t g_cam_ratio_packed;
    // Cale 1 HYBRID fine-grained sync (2026-04-25): arms SendInputs to
    // xSemaphoreGive(sema) at the END of its USB bulk-OUT phase, which
    // lets PrepTask start writing the next .tpu_input the instant USB
    // is done reading the current one -- not after the full invoke
    // (compute + output) finishes.  Pass nullptr to disarm.
    void sentai_tpu_set_input_done_sema(SemaphoreHandle_t sema);
    // s240/YUV420: byte-target variant -- fire the release sema only after
    // `byte_target` input bytes are transferred (after the LAST plane of a
    // multi-input model), not the first.  See edgetpu_driver.cc.
    void sentai_tpu_set_input_done_sema2(SemaphoreHandle_t sema,
                                         uint32_t byte_target);
    SemaphoreHandle_t sentai_tpu_take_input_done_sema(void);
    void CoralMicroEdma0InitOnce(void);
    int sentai_camera_wait_frame(int timeout_ms) __attribute__((weak));
    int sentai_detection_is_running(void);  // used by direct_tensor_set guard
    int sentai_tpu_detect(int conf_permil, int iou_permil, int max_dets,
                          int16_t* out_buf, int* out_count);
    void sentai_quant_uint8_to_int8(uint8_t* buf, int count, int zp);
    // Wrappers added for pipeline access:
    int  sentai_pxp_scale(const uint8_t* src, int sw, int sh,
                          uint8_t* dst, int dw, int dh);
    // s240/YUV420 dual-input pipeline: split the XYUV camera frame into Y+UV
    // (one PXP pass) and invoke the 2-input model with both planes.
    int  sentai_pxp_xyuv_to_yuv420(const uint8_t* src, int sw, int sh,
                                   uint8_t* y_dst, uint8_t* uv_dst);
    // EXP-s260 option B: packed YUV420 camera buffer -> 1.5 B/px byte-drop.
    int  sentai_pxp_pack420_drop(const uint8_t* src, int w2, int h, uint8_t* dst);
    extern volatile int g_sentai_cam_packed420;
    // EXP-s262: OCRAM input ring (libs/tpu/edgetpu_driver.cc).
    int      sentai_tpu_ring_setup(uint8_t* base, uint32_t slot_bytes, uint32_t nslots);
    void     sentai_tpu_ring_enable(int on);
    int      sentai_tpu_ring_enabled(void);
    uint32_t sentai_tpu_ring_slot_bytes(void);
    int      sentai_tpu_ring_begin_frame(const uint8_t* stream_base, uint32_t total);
    int      sentai_tpu_ring_produce_wait(uint32_t timeout_ms);
    uint8_t* sentai_tpu_ring_slot_ptr(void);
    void     sentai_tpu_ring_produced(void);
    // EXP-s263: chase producer (sentai_runtime.cc) — repack while the CSI writes.
    int  sentai_cam_chase_begin(int rows_per_slice, int wait_sync, uint8_t** out_buf, uint32_t* t_sync_us);
    int  sentai_cam_chase_wait_slice(int k, uint32_t timeout_us);
    void sentai_cam_chase_end(void);
    int  sentai_tpu_invoke_with_inputs2(uint8_t* uv_buf, uint8_t* y_buf);
    int  sentai_tpu_input_quant(float* scale, int32_t* zero_point) __attribute__((weak));
    extern volatile int g_sentai_yuv_dual;   // set by the loader (>=2 inputs)
    // s240: per-invoke timing telemetry via the flight recorder.  Fast
    // mutex-guarded ring enqueue (no inline I/O); a silent no-op unless the
    // "scalars" channel is opened, so it's free on the production hot path.
    int  sentai_fr_push_scalar(const char* label, double value, uint32_t ts_ms);
    // GPT1 hardware µs counter (same source as sentai.rtos.micros()).  NOT
    // ISR-dependent, so unlike xTaskGetTickCount it does NOT under-count
    // during the USB-heavy TPU invoke.  Used by the InferTask FPS throttle.
    uint32_t vPortGetRunTimeCounterValue(void);
    int  sentai_get_tensor_info(int* w, int* h, int* ch,
                                uint8_t** buf, int* type, int* zp);
    int  sentai_cam_grab_latest_cam(uint8_t** raw, int* cam);   // label of the grabbed buffer, no global (EXP-s289)
    int  sentai_cam_grab_latest_rgb888(uint8_t** raw, uint32_t* seq,
                                       int* cam_id) __attribute__((weak));
    void sentai_cam_return_rgb888(int idx) __attribute__((weak));
    int  sentai_camera_backend_publish_prep_slots_rgb888(
            const uint8_t* rgb) __attribute__((weak));
    // Flow-offload hook (flow_task.cc).  Early-returns cheaply when the
    // M4 publish flag is off; otherwise CPU-decimates a 80×60 gray frame
    // into shared OCRAM for the M4 to consume.
    void sentai_flow_m4_publish_frame(const uint8_t* raw,
                                      int raw_w, int raw_h,
                                      int cam_id);
    int  sentai_cam_current_id(void);
    void sentai_cam_return_raw(int idx);
    uint32_t sentai_cam_get_frame_seq(void);
    int  sentai_cam_is_initialized(void);
    int  sentai_imu_read_accel(float* x_mg, float* y_mg, float* z_mg, float* temp_c);
    void sentai_pipeline_detection_event(uint32_t event_count,
                                         uint32_t frame_seq,
                                         uint32_t det_count,
                                         int cam_id) __attribute__((weak));
}

// ---------------------------------------------------------------------------
// Pipeline state
// ---------------------------------------------------------------------------
namespace {

// Tensor-input ping-pong buffers.  Two 64-byte aligned buffers in SDRAM:
//   s_tpu_input_buf[0] — also acts as the LEGACY path's staging buffer so
//                        we don't double-allocate.  PrepTask writes here
//                        when feature flag is OFF.
//   s_tpu_input_buf[1] — second ping-pong buffer, used only in DIRECT mode.
//
// Sized to accommodate up to 640×480×3 = 921 600 bytes — the OV5640
// camera's native 4:3 crop and the largest model input we realistically
// plan to feed the TPU.  Square 512×512 fits with 135 KB headroom per
// buffer.  Total SDRAM footprint of the pair: 2 × 921 600 = 1.76 MB.
// Raise this only if a larger model is introduced; note the SDRAM region
// has ~400 KB of slack beyond this layout, so any further growth needs a
// linker-script check.
// Single OCRAM buffer.  Attempted asymmetric double-buffer (slot 0
// OCRAM + slot 1 SDRAM) 2026-04-22: every other invoke read from
// SDRAM wedged the TPU (SEMC bus contention with CSI) — 0 ok / 175
// fail in 5 s.  Hard lesson: partial SDRAM involvement = full wedge.
static constexpr int kMaxStagingSize = 640 * 480 * 3;  // 921 600 B (iarna 640x480) — also fits 512x512
static uint8_t s_tpu_input_buf_single[kMaxStagingSize]
    __attribute__((aligned(64), section(".tpu_input")));
static uint8_t* const s_tpu_input_buf[2] = {
    s_tpu_input_buf_single, s_tpu_input_buf_single
};
// s_staging_buf kept as an alias of s_tpu_input_buf[0] for legacy code
// paths that pre-date the ping-pong refactor (they write here and then
// memcpy → tensor_buf).  No memory cost — same bytes.
#define s_staging_buf (s_tpu_input_buf[0])

// W24-T11 (2026-10-31): SXGA 1280x960 YUV420 dual-input staging.  Y+UV at
// SXGA is 1 843 200 B, twice the OCRAM .tpu_input buffer and more than the
// whole 1 MB OCRAM, so it lives in SDRAM -- in the non-cacheable camera
// region (m_ncamera, 24 MB, ~11 MB free after the 4 SXGA frame buffers;
// .sdram_bss is full: +1.8 MB there overflows m_sdram by 738 KB).  Both
// producers/consumers are DMA masters (PXP writes, EHCI reads), so the
// non-cacheable placement also needs no cache maintenance.  Single buffer
// (both ping-pong slots alias it, like the VGA buffer).  Used only when the
// camera is larger than VGA and the model is dual-input YUV420; VGA keeps
// OCRAM.  SDRAM-sourced bulk OUT is already exercised every boot by
// tpu.invoke() on the SDRAM tensor arena (W24-T3 probes), so this is not a
// new path for the USB host, only a bigger one.
// Two buffers (3.7 MB): unlike the OCRAM VGA pair, which aliases one buffer,
// SDRAM can afford a real ping-pong so the 42 ms PXP repack of the next frame
// overlaps the 67 ms invoke of the current one (first SXGA run, build 1712:
// one buffer serialised them -> 9.5 fps with the camera at 15 fps).
static constexpr int kSxgaYuvStagingSize = 1280 * 960 * 3 / 2;  // 1 843 200 B
#if defined(SENTAI_PLATFORM_SIM)
#define SENTAI_SXGA_STAGING_BSS __attribute__((aligned(64)))   // GAS on x86 rejects the "%nobits @" trick
#else
#define SENTAI_SXGA_STAGING_BSS \
    __attribute__((aligned(64), section("NonCacheableCamera,\"aw\",%nobits @")))
#endif
static uint8_t s_tpu_input_buf_sxga[2][kSxgaYuvStagingSize] SENTAI_SXGA_STAGING_BSS;
extern "C" int sentai_cam_get_width(void);
extern "C" int sentai_cam_get_height(void);
extern "C" int sentai_get_input_bytes(int idx);
// Runtime SOURCE geometry of the camera frame buffers (640x480 or 1280x960).
// W24-T20: sentai_cam_get_width/height() return the sensor geometry (never the
// set_resolution() output size any more) and every PXP source argument in
// this file comes from here -- the compile-time VGA constants described a
// 2560-byte pitch for a 5120-byte SXGA row (interleaved half-row images, rc 0).
static inline int yuv_cam_w(void) { return sentai_cam_get_width(); }
static inline int yuv_cam_h(void) { return sentai_cam_get_height(); }
static inline int cam_src_w(void) { return sentai_cam_get_width(); }
static inline int cam_src_h(void) { return sentai_cam_get_height(); }
static inline int yuv_y_bytes(void) { return yuv_cam_w() * yuv_cam_h(); }
static inline int yuv_total_bytes(void) {
    return yuv_y_bytes() + (yuv_cam_w() / 2) * (yuv_cam_h() / 2) * 2;
}
// The ONE place that decides which staging buffer a ping-pong slot maps to:
// PrepTask (writer) and InferTask (reader) must agree, or the TPU reads a
// buffer nobody filled (the first SXGA run on 1712 did exactly that).
// EXP-s274 step b1 (build 1773): a VGA YUV420 frame (Y 307 200 + UV 153 600 =
// 460 800 B) is exactly half of the 921 600 B OCRAM .tpu_input buffer (sized
// for RGB 640x480x3), so the two ping-pong slots become two REAL buffers in
// OCRAM: PrepTask's PXP repack of frame k+1 overlaps the whole invoke of frame
// k instead of waiting for the end of SendInputs.  OCRAM only (the April
// OCRAM+SDRAM split wedged the TPU).  Both halves are 64-byte aligned
// (460 800 = 64 x 7 200).
static inline bool yuv_vga_pingpong(void) {
    return g_sentai_yuv_dual && 2 * yuv_total_bytes() <= kMaxStagingSize;
}
static inline uint8_t* yuv_in_buf(unsigned slot) {
    if (g_sentai_yuv_dual && yuv_total_bytes() > kMaxStagingSize)
        return s_tpu_input_buf_sxga[slot & 1u];
    if (yuv_vga_pingpong())
        return s_tpu_input_buf_single + (slot & 1u) * (unsigned)yuv_total_bytes();
    return s_tpu_input_buf[slot & 1u];
}

// ---------------------------------------------------------------------------
// Direct-to-tensor ping-pong state (Step 4 — feature-flagged, default OFF)
// ---------------------------------------------------------------------------
// Safety envelope (embeded.md §A7 + §F):
//   - Counting semaphore `s_sem_bufs_free` enforces a hard cap of 2
//     in-flight frames; PrepTask blocks (bounded 100 ms take) when both
//     buffers are owned by InferTask.
//   - Counting semaphore `s_sem_prep_done_c` carries one permit per ready
//     frame (max 2); replaces the binary `s_sem_prep_done` only when the
//     flag is ON.
//   - PrepTask and InferTask each keep a monotonic counter so buffer
//     ownership = (count & 1); no shared "current index" variable to race.
//   - Per-frame rollback: every Invoke restores the input tensor's arena
//     pointer (see sentai_tpu_invoke_with_input), so toggling the flag
//     OFF at runtime leaves TFLite in its original state.
//   - Flag mutation is refused while the pipeline is running (see
//     sentai_pipeline_direct_tensor_set) — prevents mid-frame mode flip.
// Default ON — validated at +31% FPS on E15 (513×513 model) with zero
// drops and zero swap failures across repeated trials.  Can still be
// toggled OFF at runtime via sentai.pipeline.direct_tensor(0) for A/B.
static volatile int s_direct_tensor_enabled = 1;
static SemaphoreHandle_t s_sem_bufs_free   = nullptr;  // counting, max 2, init 2
static SemaphoreHandle_t s_sem_prep_done_c = nullptr;  // counting, max 2, init 0
static uint32_t s_prep_count_dt  = 0;  // monotonic, PrepTask sole writer
static uint32_t s_infer_count_dt = 0;  // monotonic, InferTask sole writer
// Supervision counters (embeded.md §I).  Read via sentai.diag.pipeline_stats().
static volatile uint32_t s_dt_frames            = 0;  // direct-path frames completed
static volatile uint32_t s_dt_prep_buf_timeout  = 0;  // PrepTask take bufs_free timeout
static volatile uint32_t s_dt_infer_wait_timeout= 0;  // InferTask take prep_done timeout
static volatile uint32_t s_dt_pointer_swap_fail = 0;  // input_tensor(0) returned null

// PrepTask per-stage cumulative timings (ms).  Divide by s_prep_stage_frames
// for average.  Populated on every iteration with xTaskGetTickCount deltas
// (1 ms resolution) so the hot path overhead is just four uint32 adds.
static volatile uint32_t s_prep_stage_frames       = 0;
static volatile uint32_t s_prep_stage_sem_wait_ms  = 0;  // block on sem_input_free
static volatile uint32_t s_prep_stage_cam_grab_ms  = 0;  // sentai_cam_grab_latest
static volatile uint32_t s_prep_stage_pxp_ms       = 0;  // sentai_pxp_scale
// EXP-s278 (build 1783): the same PrepTask stages in GPT1 microseconds.  The tick sums
// above under-count while SysTick is starved by the USB host task during an invoke.
// [0] sem wait  [1] camera grab  [2] PXP  [3] int8 quant  [4] iteration total  [5] frames
static volatile uint32_t s_prep_us[6] = {0, 0, 0, 0, 0, 0};
extern "C" void sentai_prep_us_stats(uint32_t* out) { for (int i = 0; i < 6; ++i) out[i] = s_prep_us[i]; }
static volatile uint32_t s_prep_stage_quant_ms     = 0;  // in-place int8 quant
static volatile uint32_t s_prep_stage_total_ms     = 0;  // full iter wall time
extern "C" void sentai_prep_stage_stats(uint32_t* frames,
                                        uint32_t* sem_wait, uint32_t* cam_grab,
                                        uint32_t* pxp, uint32_t* quant,
                                        uint32_t* total) {
    if (frames)    *frames    = s_prep_stage_frames;
    if (sem_wait)  *sem_wait  = s_prep_stage_sem_wait_ms;
    if (cam_grab)  *cam_grab  = s_prep_stage_cam_grab_ms;
    if (pxp)       *pxp       = s_prep_stage_pxp_ms;
    if (quant)     *quant     = s_prep_stage_quant_ms;
    if (total)     *total     = s_prep_stage_total_ms;
}
extern "C" void sentai_prep_stage_reset(void) {
    s_prep_stage_frames      = 0;
    s_prep_stage_sem_wait_ms = 0;
    s_prep_stage_cam_grab_ms = 0;
    s_prep_stage_pxp_ms      = 0;
    for (int i = 0; i < 6; ++i) s_prep_us[i] = 0;
    s_prep_stage_quant_ms    = 0;
    s_prep_stage_total_ms    = 0;
}
extern "C" int  sentai_pipeline_direct_tensor_get(void) { return s_direct_tensor_enabled; }
extern "C" int  sentai_pipeline_direct_tensor_set(int v) {
    // Only allow toggling when the pipeline is STOPPED — switching modes
    // mid-flight would leave a half-consumed buffer and a stale tensor
    // pointer.  Return -1 if the caller tries.  Upper layers propagate this
    // as a ValueError to Python.
    if (sentai_detection_is_running()) return -1;
    s_direct_tensor_enabled = v ? 1 : 0;
    return 0;
}
extern "C" void sentai_pipeline_direct_tensor_stats(uint32_t* frames,
                                                    uint32_t* prep_to,
                                                    uint32_t* infer_to,
                                                    uint32_t* swap_fail) {
    if (frames)   *frames   = s_dt_frames;
    if (prep_to)  *prep_to  = s_dt_prep_buf_timeout;
    if (infer_to) *infer_to = s_dt_infer_wait_timeout;
    if (swap_fail)*swap_fail= s_dt_pointer_swap_fail;
}

// Pipeline configuration (set by start, read by tasks)
static int s_conf_permil = 500;
static int s_iou_permil  = 450;
static int s_max_dets    = DETECTION_MAX_DETS;

// FPS throttle for InferTask.  0 = unthrottled (run as fast as TPU
// can); >0 = cap at this rate.  Default 45 to match camera, so the
// TPU doesn't outrun the frame source and doesn't sustain peak
// current draw (user theory: 75 FPS unthrottled = brown-out).
// Runtime-tunable via sentai.pipeline.target_fps(n).
static volatile int s_target_fps = 45;

extern "C" int  sentai_pipeline_target_fps_get(void) { return s_target_fps; }
extern "C" void sentai_pipeline_target_fps_set(int v) {
    if (v < 0) v = 0;
    if (v > 120) v = 120;
    s_target_fps = v;
}

// Per-iteration sleep injected at the END of PrepTask.  Conceptually
// sibling to `prep_target_fps` but expressed as raw milliseconds so
// the user can sweep the alternation sweet-spot in fine 1-ms steps
// (via calibrate(delay_ms=N) or the standalone runtime knob).  0 =
// no extra sleep.  Clamped [0, 200].
static volatile int s_pipeline_loop_delay_ms = 0;
extern "C" int  sentai_pipeline_loop_delay_get(void) { return s_pipeline_loop_delay_ms; }
extern "C" void sentai_pipeline_loop_delay_set(int v) {
    if (v < 0)   v = 0;
    if (v > 200) v = 200;
    s_pipeline_loop_delay_ms = v;
}

// Throttle PrepTask (cam_grab + PXP + quant).  0 = unthrottled.
// User convention (2026-04-22): set prep_fps and target_fps in a
// rational ratio (e.g. prep=15, tpu=30) so the two tasks don't
// over-subscribe SDRAM bus bandwidth simultaneously.  Camera is
// capped at 45 fps by the sensor — anything over that is clipped.
static volatile int s_prep_target_fps = 0;
extern "C" int  sentai_pipeline_prep_fps_get(void) { return s_prep_target_fps; }
extern "C" void sentai_pipeline_prep_fps_set(int v) {
    if (v < 0) v = 0;
    if (v > 120) v = 120;
    s_prep_target_fps = v;
}

// Incremental-isolation diagnostics (2026-04-22 session).
// When s_debug_no_invoke == 1, InferTask skips sentai_tpu_invoke_* and
// pretends success.  This isolates whether PrepTask's cam_grab + PXP +
// quant + InferTask's memcpy (but no TPU USB traffic) is enough to
// wedge the TPU.  Toggle via sentai.pipeline.debug_no_invoke(1).
static volatile int      s_debug_no_invoke = 0;

// Simulate "multi-patch per frame" workloads: run N TPU invokes per
// PrepTask iteration, all on the same input buffer.  User-facing:
// sentai.pipeline.invokes_per_frame(n).  Default 1 = baseline.
static volatile int      s_debug_invokes_per_frame = 1;
extern "C" int  sentai_pipeline_invokes_per_frame_get(void) {
    return s_debug_invokes_per_frame;
}
extern "C" void sentai_pipeline_invokes_per_frame_set(int v) {
    if (v < 1) v = 1;
    if (v > 8) v = 8;
    s_debug_invokes_per_frame = v;
}

// Multi-invoke fine-grained sync strategy (matters only when
// invokes_per_frame > 1).  Choose how InferTask coordinates with
// PrepTask across the N invoke calls on the SAME .tpu_input buffer:
//
//   0 = LEGACY (default, race-prone for N>1):
//       arm sema once at top.  First SendInputs of invoke #1 atomic-
//       exchanges + gives sem_free → PrepTask starts writing the next
//       frame.  Invokes 2..N race against PrepTask's overwrite.
//       Identical to N=1 behaviour; for N=1 there is NO race because
//       only one invoke happens.
//
//   1 = DEFER  (variant A, safe-no-race):
//       Run invokes 1..N-1 with sema = nullptr (PrepTask stays
//       blocked).  Arm sema right before invoke N.  Invoke N's first
//       SendInputs releases PrepTask, but no further reads of
//       .tpu_input happen.  PrepTask gets the buffer back exactly
//       when it would have under N=1.  Cost: PrepTask waits the full
//       multi-invoke duration.
//
//   2 = REARM  (variant B, race-window-per-invoke):
//       Re-arm sema before each invoke.  PrepTask wakes up at the
//       end of each invoke's first SendInputs, may start writing the
//       next frame, but the very next invoke immediately re-reads
//       .tpu_input and races.  Empirically interesting only as a
//       race-tolerance bound: how often does corruption manifest?
//
// Toggle via sentai.diag.multi_invoke_mode([n]).
static volatile int s_multi_invoke_sync_mode = 0;
extern "C" int  sentai_pipeline_multi_invoke_mode_get(void) {
    return s_multi_invoke_sync_mode;
}
extern "C" void sentai_pipeline_multi_invoke_mode_set(int v) {
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_multi_invoke_sync_mode = v;
}


// PrepTask staged mock — builds up the pipeline piece by piece to
// find which SDRAM/bus activity wedges the TPU.  Runtime-tunable via
// sentai.pipeline.debug_prep_mode(n):
//   0 = FULL  (default — cam_grab + PXP + quant)
//   1 = MOCK  (vTaskDelay only, no HW activity)
//   2 = CAM   (cam_grab + return; no PXP, no quant; zero dst)
//   3 = PXP   (cam_grab + PXP; no quant)
//   4 = FULL  (same as 0)
static volatile int      s_debug_prep_mode = 0;
extern "C" int  sentai_pipeline_debug_prep_mode_get(void) {
    return s_debug_prep_mode;
}
extern "C" void sentai_pipeline_debug_prep_mode_set(int v) {
    if (v < 0) v = 0;
    if (v > 4) v = 4;
    s_debug_prep_mode = v;
}
// Per-invoke outcome counters observable from REPL while the pipeline
// runs.  sentai.pipeline.infer_stats() returns a dict with these +
// cumulative invoke_ms_sum + last_invoke_rc for diagnosing WHEN
// InferTask starts failing during a sustained run.
static volatile uint32_t s_infer_ok_count    = 0;
static volatile uint32_t s_infer_fail_count  = 0;
static volatile uint32_t s_infer_ms_sum      = 0;
static volatile int32_t  s_infer_last_rc     = 0;
// s240 profiling: cumulative NMS (sentai_tpu_detect) ms and full InferTask
// cycle ms, to quantify the serial post-invoke tail vs the invoke itself.
static volatile uint32_t s_nms_ms_sum        = 0;
static volatile uint32_t s_cycle_ms_sum      = 0;
// s240: cumulative ms InferTask spends BLOCKED on prep_done (i.e. waiting
// for PrepTask).  Large => InferTask is the pole (prep hidden).  Near-zero
// => prep is NOT overlapping the invoke (scheduling/serialization), so a
// deeper input buffer would not help.
static volatile uint32_t s_infer_wait_ms_sum = 0;
// EXP-s274 step a: InferTask phase sums in GPT1 microseconds (real time; the
// tick-based ms sums above under-count while SysTick is starved by the USB
// host task during the invoke).  [0] wait prep  [1] pre-invoke  [2] invoke
// [3] nms  [4] post (result build, tracker, publish, queue)  [5] throttle
// [6] frames (successful iterations)
static volatile uint32_t s_us_phase[7] = {0, 0, 0, 0, 0, 0, 0};
extern "C" void sentai_pipeline_us_stats(uint32_t* out) {
    for (int i = 0; i < 7; ++i) out[i] = s_us_phase[i];
}

// ---- W24-T7: in-pipeline TPU auto-recovery -------------------------------
// After an orphaned URB (0B6x timeout) the Edge TPU stays wedged: every later
// invoke fails until the rail is power-cycled and the model re-uploaded
// (sentai_tpu_recover).  Until 2026-10-31 that needed a REPL tpu.recover().
// Now InferTask does it itself after s_recover_after_k CONSECUTIVE failures,
// at most s_recover_max_attempts times per run, with a back-off of
// 250 ms x attempt between attempts; when exhausted it stops the pipeline
// (safe state: no more invokes) and reports the TPU missing to health.
// after_k = 0 disables.  Defaults: 5 failures (~125 ms at 40 fps), 3 attempts.
static volatile int      s_recover_after_k      = 5;
static volatile int      s_recover_max_attempts = 3;
static volatile uint32_t s_recover_consec_fail  = 0;   // consecutive invoke failures
static volatile uint32_t s_recover_attempts     = 0;   // this run
static volatile uint32_t s_recover_ok_total     = 0;   // since boot
static volatile uint32_t s_recover_fail_total   = 0;
static volatile uint32_t s_recover_giveup_total = 0;
extern "C" int sentai_tpu_recover_in_pipeline(void);
extern "C" void sentai_pipeline_auto_recover_get(int* after_k, int* max_attempts) {
    if (after_k)      *after_k      = s_recover_after_k;
    if (max_attempts) *max_attempts = s_recover_max_attempts;
}
extern "C" void sentai_pipeline_auto_recover_set(int after_k, int max_attempts) {
    if (after_k < 0)  after_k = 0;
    if (after_k > 1000) after_k = 1000;
    if (max_attempts < 0) max_attempts = 0;
    if (max_attempts > 10) max_attempts = 10;
    s_recover_after_k      = after_k;
    s_recover_max_attempts = max_attempts;
}
extern "C" void sentai_pipeline_recover_stats(uint32_t* attempts, uint32_t* ok,
                                              uint32_t* fail, uint32_t* giveup) {
    if (attempts) *attempts = s_recover_attempts;
    if (ok)       *ok       = s_recover_ok_total;
    if (fail)     *fail     = s_recover_fail_total;
    if (giveup)   *giveup   = s_recover_giveup_total;
}

extern "C" int  sentai_pipeline_debug_no_invoke_get(void) {
    return s_debug_no_invoke;
}
extern "C" void sentai_pipeline_debug_no_invoke_set(int v) {
    s_debug_no_invoke = v ? 1 : 0;
}
extern "C" void sentai_pipeline_infer_stats(uint32_t* ok, uint32_t* fail,
                                            uint32_t* ms_sum,
                                            int32_t*  last_rc) {
    if (ok)      *ok      = s_infer_ok_count;
    if (fail)    *fail    = s_infer_fail_count;
    if (ms_sum)  *ms_sum  = s_infer_ms_sum;
    if (last_rc) *last_rc = s_infer_last_rc;
}

// W24-T12 pipeline timeline trace (GPT1 us).  128-entry ring, written by
// PrepTask / InferTask only (plain stores), read by sentai.pipeline.trace().
// kinds: 1 P_WAIT_BUF 2 P_GOT_BUF 3 P_GRAB_OK 4 P_PXP_START 5 P_PXP_END
//        6 P_GIVE_DONE 10 I_WAIT_PREP 11 I_GOT_PREP 12 I_INVOKE_START
//        13 I_INPUT_DONE(t from driver) 14 I_INVOKE_END 15 I_GIVE_BUF
struct PipeEv { uint32_t t_us; uint16_t kind; uint16_t slot; uint32_t seq; };
static PipeEv s_pipe_ev[128];
static volatile uint32_t s_pipe_ev_n = 0;
static inline void pipe_trace(uint16_t kind, uint16_t slot, uint32_t seq, uint32_t t_us = 0) {
    uint32_t n = __atomic_fetch_add(&s_pipe_ev_n, 1u, __ATOMIC_RELAXED);
    PipeEv& e = s_pipe_ev[n & 127u];
    e.t_us = t_us ? t_us : vPortGetRunTimeCounterValue(); e.kind = kind; e.slot = slot; e.seq = seq;
}
extern "C" uint32_t sentai_pipeline_trace(uint32_t* out, uint32_t max_ev) {
    if (!out) return 0;
    uint32_t n = s_pipe_ev_n; uint32_t cnt = n < 128u ? n : 128u;
    uint32_t first = n - cnt; uint32_t k = 0;
    for (uint32_t i = first; i < n && k < max_ev; ++i) {
        const PipeEv& e = s_pipe_ev[i & 127u];
        out[k*4+0] = e.t_us; out[k*4+1] = e.kind; out[k*4+2] = e.slot; out[k*4+3] = e.seq; k++;
    }
    return k;
}
extern "C" void sentai_pipeline_trace_reset(void) { s_pipe_ev_n = 0; }
static int s_bufs_free_cap = 0;   // W24-T12: in-flight frame cap chosen at start()
static int s_prep_done_cap = 0;
// EXP-s260: dump the first `nbytes` of staging slot `slot` (the last frame
// PrepTask produced for the TPU) to the user partition, so the host can
// verify the layout the PXP wrote.  Diagnostics; call with the pipeline
// stopped.  Returns bytes written or negative.
extern "C" int sentai_fs_write(const char* path, const uint8_t* data, int size);
extern "C" int sentai_pipeline_dump_staging(const char* path, int slot, uint32_t nbytes) {
    if (!path || slot < 0 || slot > 1) return -1;
    const uint32_t cap = (uint32_t)yuv_total_bytes();
    if (nbytes == 0 || nbytes > cap) nbytes = cap;
    const uint8_t* buf = yuv_in_buf((unsigned)slot);
    if (!buf) return -2;
    return sentai_fs_write(path, buf, (int)nbytes) ? (int)nbytes : -3;
}

// EXP-s262: OCRAM input ring for the packed-YUV420 SXGA path.  Reuses the
// 921 KB OCRAM `.tpu_input` buffer (idle at SXGA, where the staging pair is
// in SDRAM) as 3 slots of 128 packed rows (128 x 640 x 3 = 245 760 B each,
// 737 280 B total).  128 rows x 5 = the 1 228 800-byte "Y" tensor exactly, so
// the Y/UV tensor boundary falls on a slot boundary.
static int s_ring_rows = 128;
// EXP-s263 (W24-T15 step 2): with the ring on, produce from the frame the CSI
// is currently writing (slice by slice, padding-byte markers) instead of the
// completed frame GetRawFrame() returned; that frame is returned immediately.
static volatile int s_chase_prep = 0;
extern "C" int  sentai_pipeline_chase_prep_get(void) { return s_chase_prep; }
extern "C" void sentai_pipeline_chase_prep_set(int on) { s_chase_prep = on ? 1 : 0; }
extern "C" int sentai_pipeline_ocram_ring_set(int on) {
    if (!on) { sentai_tpu_ring_enable(0); return 0; }
    const int cw = yuv_cam_w(), chh = yuv_cam_h();
    if (cw <= 0 || chh <= 0) return -1;
    const uint32_t slot = (uint32_t)s_ring_rows * (uint32_t)(cw / 2) * 3u;
    if (3u * slot > (uint32_t)kMaxStagingSize) return -2;
    int rc = sentai_tpu_ring_setup(s_tpu_input_buf_single, slot, 3u);
    if (rc) return rc;
    sentai_tpu_ring_enable(1);
    return 0;
}
extern "C" int sentai_pipeline_ocram_ring_get(void) { return sentai_tpu_ring_enabled(); }

// EXP-s261: staging buffer pointer for out-of-pipeline PXP experiments (the
// pipeline must be stopped; the caller owns the PXP).  Slot 0/1.
extern "C" uint8_t* sentai_pipeline_staging_buf(int slot) {
    if (slot < 0 || slot > 1) return nullptr;
    // Size-based, NOT model-based: with no 2-input model loaded g_sentai_yuv_dual
    // is 0 and yuv_in_buf() would hand out the 921 KB OCRAM buffer for a 1.84 MB
    // SXGA frame (build 1740 crash: precise bus error at the end of OCRAM).
    if (yuv_total_bytes() > kMaxStagingSize) return s_tpu_input_buf_sxga[slot & 1];
    return yuv_in_buf((unsigned)slot);
}
extern "C" int sentai_pipeline_staging_bytes(void) { return yuv_total_bytes(); }

extern "C" void sentai_pipeline_bufs(int* cap, int* free_now) {
    if (cap) *cap = s_bufs_free_cap;
    if (free_now) *free_now = s_sem_bufs_free ? (int)uxSemaphoreGetCount(s_sem_bufs_free) : -1;
}
extern "C" volatile uint32_t g_sentai_tpu_input_done_us;

// W24-T9: where in the run the FIRST invoke failure happened — ok-count at
// that moment and ms since infer_reset().  Distinguishes "fails on the first
// frame after a model switch" from "fails at a random frame".
static uint32_t s_first_fail_idx = 0xFFFFFFFFu;
static uint32_t s_first_fail_ms  = 0;
static uint32_t s_infer_reset_us = 0;
extern "C" uint32_t vPortGetRunTimeCounterValue(void);
extern "C" void sentai_pipeline_first_fail(uint32_t* idx, uint32_t* ms) {
    if (idx) *idx = s_first_fail_idx;
    if (ms)  *ms  = s_first_fail_ms;
}
extern "C" void sentai_pipeline_infer_reset(void) {
    s_infer_ok_count   = 0;
    s_infer_fail_count = 0;
    s_infer_ms_sum     = 0;
    s_infer_last_rc    = 0;
    s_nms_ms_sum       = 0;
    s_cycle_ms_sum     = 0;
    s_infer_wait_ms_sum = 0;
    for (int i = 0; i < 7; ++i) s_us_phase[i] = 0;
    s_first_fail_idx   = 0xFFFFFFFFu;
    s_first_fail_ms    = 0;
    s_infer_reset_us   = vPortGetRunTimeCounterValue();
}
// s240: NMS + full-cycle + infer-wait sums (frames = s_infer_ok_count).
// Separate getter so the existing 4-arg infer_stats callers stay unchanged.
extern "C" void sentai_pipeline_extra_stats(uint32_t* nms_sum,
                                            uint32_t* cycle_sum,
                                            uint32_t* wait_sum) {
    if (nms_sum)   *nms_sum   = s_nms_ms_sum;
    if (cycle_sum) *cycle_sum = s_cycle_ms_sum;
    if (wait_sum)  *wait_sum  = s_infer_wait_ms_sum;
}

// Synchronization
static SemaphoreHandle_t s_sem_staging_free = nullptr;  // staging available for PrepTask
static SemaphoreHandle_t s_sem_prep_done    = nullptr;  // staging has new prepped frame
static QueueHandle_t     s_det_queue        = nullptr;  // detection results → consumer
static SemaphoreHandle_t s_det_event_sem    = nullptr;  // detection event wakeup
static DetectionFrame    s_latest_frame;
static volatile uint32_t s_latest_word      = 0;
static volatile uint32_t s_event_count      = 0;

// Task handles + static exit join barriers (PIP-C1)
static TaskHandle_t s_prep_task  = nullptr;
static TaskHandle_t s_infer_task = nullptr;
static StaticSemaphore_t s_prep_exit_sem_buf;
static StaticSemaphore_t s_infer_exit_sem_buf;
static StaticSemaphore_t s_post_exit_sem_buf;
static SemaphoreHandle_t s_prep_exit_sem  = nullptr;
static SemaphoreHandle_t s_infer_exit_sem = nullptr;
static SemaphoreHandle_t s_post_exit_sem  = nullptr;
static volatile bool s_prep_alive  = false;
static volatile bool s_infer_alive = false;
static volatile bool s_post_alive  = false;

static void ensure_exit_sems(void) {
    if (!s_prep_exit_sem) {
        s_prep_exit_sem = xSemaphoreCreateBinaryStatic(&s_prep_exit_sem_buf);
    }
    if (!s_infer_exit_sem) {
        s_infer_exit_sem = xSemaphoreCreateBinaryStatic(&s_infer_exit_sem_buf);
    }
    if (!s_post_exit_sem) {
        s_post_exit_sem = xSemaphoreCreateBinaryStatic(&s_post_exit_sem_buf);
    }
}

static bool join_task_until(volatile bool* alive_flag,
                            SemaphoreHandle_t exit_sem,
                            TickType_t deadline) {
    while (__atomic_load_n(alive_flag, __ATOMIC_ACQUIRE)) {
        const TickType_t now = xTaskGetTickCount();
        if ((int32_t)(now - deadline) >= 0) {
            return !__atomic_load_n(alive_flag, __ATOMIC_ACQUIRE);
        }
        TickType_t rem = deadline - now;
        if (rem > pdMS_TO_TICKS(50)) rem = pdMS_TO_TICKS(50);
        if (exit_sem) {
            (void)xSemaphoreTake(exit_sem, rem);
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    return true;
}

// sentai: preallocated TCB + stack for PrepTask and InferTask.
// User hypothesis 2026-04-22: xTaskCreate (dynamic heap allocation
// from FreeRTOS heap) may fragment a region that is subsequently
// touched by USB.  Static allocation eliminates heap churn at
// pipeline.start and puts task structures in predictable memory.
// Task stacks live in SDRAM (.sdram_bss) to keep DTCM free for
// the USB staging buffer and other hot-path DMA targets.  TCBs are
// small (~100 bytes) and can live in default BSS (DTCM).
static StaticTask_t s_prep_tcb;
static StaticTask_t s_infer_tcb;
static constexpr unsigned kPrepStackWords  = configMINIMAL_STACK_SIZE * 8;
static constexpr unsigned kInferStackWords = configMINIMAL_STACK_SIZE * 32;
static StackType_t s_prep_stack [kPrepStackWords]
    __attribute__((aligned(8), section(".sdram_bss")));
static StackType_t s_infer_stack[kInferStackWords]
    __attribute__((aligned(8), section(".sdram_bss")));
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
static constexpr UBaseType_t kDetectionTaskPriority = tskIDLE_PRIORITY + 3;
#else
static constexpr UBaseType_t kDetectionTaskPriority = tskIDLE_PRIORITY + 2;
#endif

// Control
static volatile bool s_running = false;
static volatile bool s_start_one_shot_request = false;
static volatile bool s_stop_after_one_result = false;

static void publish_latest_result(const DetectionFrame& result) {
    __atomic_add_fetch(&s_latest_word, 1u, __ATOMIC_RELEASE);
    s_latest_frame = result;
    __atomic_add_fetch(&s_latest_word, 1u, __ATOMIC_RELEASE);
    uint32_t event_count =
        __atomic_add_fetch(&s_event_count, 1u, __ATOMIC_RELEASE);
    if (sentai_pipeline_detection_event) {
        sentai_pipeline_detection_event(event_count, result.frame_seq,
                                        (uint32_t)result.count,
                                        (int)result.cam_id);
    }
    if (s_det_event_sem) {
        xSemaphoreGive(s_det_event_sem);
    }
}

static int read_latest_result(DetectionFrame* frame) {
    for (int i = 0; i < 4; ++i) {
        uint32_t before = __atomic_load_n(&s_latest_word, __ATOMIC_ACQUIRE);
        if (before == 0 || (before & 1u)) {
            return -1;
        }
        *frame = s_latest_frame;
        uint32_t after = __atomic_load_n(&s_latest_word, __ATOMIC_ACQUIRE);
        if (before == after && !(after & 1u)) {
            return frame->count;
        }
    }
    return -1;
}

static int read_latest_result_after(DetectionFrame* frame,
                                    uint32_t after_frame_seq) {
    // NASA JPL stack hygiene: peek sequence lock-free before reading directly into caller's *frame
    // (eliminates 640+ byte local DetectionFrame copy on stack!).
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint32_t before = __atomic_load_n(&s_latest_word, __ATOMIC_ACQUIRE);
        if (before == 0 || (before & 1u)) {
            return -1;
        }
        if (s_latest_frame.frame_seq == after_frame_seq) {
            return -1;
        }
        *frame = s_latest_frame;
        uint32_t after = __atomic_load_n(&s_latest_word, __ATOMIC_ACQUIRE);
        if (before == after && !(after & 1u)) {
            return (frame->frame_seq == after_frame_seq) ? -1 : frame->count;
        }
    }
    return -1;
}

// Statistics (P3 FIX: use atomic operations for thread safety)
static uint32_t s_frames_processed = 0;  // accessed via __atomic
static uint32_t s_frames_dropped   = 0;  // accessed via __atomic
// GPT1 wall-clock start timestamp (µs).  xTaskGetTickCount() under-counts by
// ~6-8% during USB-heavy TPU invokes, which falsely inflated reported FPS.
static uint64_t s_start_us         = 0;

static inline uint64_t det_now_us() {
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    return static_cast<uint64_t>(vPortGetRunTimeCounterValue());
#else
    return coralmicro::TimerMicros();
#endif
}

// Per-task liveness timestamps — tick when each stage last completed a frame.
// PrepTask updates after xSemaphoreGive(s_sem_prep_done).
// InferTask updates after sentai_health_success().
// Zero means the stage has not yet completed a single frame since start.
// Allows external callers to detect which pipeline stage is stuck.
static volatile TickType_t s_last_prep_frame_tick  = 0;
static volatile TickType_t s_last_infer_frame_tick = 0;

// Staging metadata (ping-pong [2] indexed by direct ? (count & 1u) : 0u).
// With s_bufs_free_cap == 2 (VGA/SXGA YUV420 ping-pong), PrepTask can prepare
// slot 0 while InferTask is still finishing slot 0 and about to dequeue slot 1;
// per-slot metadata prevents PrepTask from overwriting slot 1's cam_id/seq.
struct StagingMeta {
    int      w;
    int      h;
    int      ch;
    int      total;
    int      cam_id;
    uint32_t frame_seq;
};
static StagingMeta s_stg[2] = {
    {0, 0, 0, 0, -1, 0u},
    {0, 0, 0, 0, -1, 0u},
};
static uint32_t s_mock_frame_seq = 0;

// Force-parity flag.  When ON (default 0), PrepTask enforces strict
// alternation of the per-buffer cam_id tag: if the freshly-grabbed
// buffer carries the SAME cam_id as the previous accepted frame, the
// buffer is returned and a new grab is attempted (bounded retries).
// The "parity" is whatever cam_id was first observed -- subsequent
// frames are required to flip on every accepted handoff to InferTask.
// Useful for the calibrate path where the user wants strict 50/50
// distribution and any duplicated camera frame is a propagation bug.
//
// Skip is best-effort: if no fresh frame with the expected parity
// arrives within the retry budget, we accept whatever we have and
// bump s_force_parity_timeout (the pipeline keeps making progress).
static volatile int s_force_parity = 0;
static int          s_last_grabbed_cam_id = -1;
extern "C" int  sentai_pipeline_force_parity_get(void) { return s_force_parity; }
extern "C" void sentai_pipeline_force_parity_set(int v) { s_force_parity = v ? 1 : 0; }

// ---- Phase 2: per-camera slot dispatch ----
//
// `s_slot_for_cam[cam_id]` tells InferTask which TPU slot to invoke for
// a frame tagged with that camera.  Default {0, 0} = both cameras
// invoke slot 0 (legacy single-slot behaviour).  REPL API:
//   sentai.pipeline.set_slot_for_cam(cam_id, slot)
//
// NMS / detection_task output handling stays on slot 0 in Phase 2a —
// per-slot detection result publication is Phase 2b.  Until then, a
// camera mapped to slot != 0 will still TRIGGER its model (visible in
// per-slot invoke counters), but its detections won't surface in the
// normal `pipeline.calibrate` / `detection_get_latest` flow.
static volatile int8_t s_slot_for_cam[2] = { 0, 0 };
static volatile uint32_t s_slot_invokes[3] = { 0, 0, 0 };
extern "C" int  sentai_pipeline_get_slot_for_cam(int cam_id) {
    if (cam_id < 0 || cam_id >= 2) return -1;
    return (int)s_slot_for_cam[cam_id];
}
extern "C" int sentai_tpu_slot_ready(int slot);
extern "C" int  sentai_pipeline_set_slot_for_cam(int cam_id, int slot) {
    if (cam_id < 0 || cam_id >= 2) return -1;
    if (slot < 0 || slot >= 3) return -2;
    // Reject routing to an unloaded slot — InferTask would otherwise
    // fire `invoke_slot` repeatedly on a null interpreter and spam
    // SERR_TPU_NOT_READY for every frame.  Caller must call
    // `tpu.load_slot(slot, path)` BEFORE binding it to a camera.
    // Slot 0 is allowed unconditionally (legacy back-compat path,
    // many callers set cam→slot 0 before any model is loaded).
    if (slot != 0 && !sentai_tpu_slot_ready(slot)) {
        SERR_LOG(SERR_TPU_SLOT_NOT_READY,
                 (uint32_t)((cam_id << 4) | slot));
        return -3;
    }
    s_slot_for_cam[cam_id] = (int8_t)slot;
    return 0;
}
extern "C" void sentai_pipeline_slot_stats(uint32_t* per_slot, int n) {
    for (int i = 0; i < n && i < 3; i++) per_slot[i] = s_slot_invokes[i];
}
extern "C" void sentai_pipeline_slot_stats_reset(void) {
    s_slot_invokes[0] = s_slot_invokes[1] = s_slot_invokes[2] = 0;
}
static volatile uint32_t s_force_parity_skipped = 0;
static volatile uint32_t s_force_parity_timeout = 0;
extern "C" void sentai_pipeline_force_parity_stats(uint32_t* skipped, uint32_t* timeout) {
    if (skipped) *skipped = s_force_parity_skipped;
    if (timeout) *timeout = s_force_parity_timeout;
}
extern "C" void sentai_pipeline_force_parity_reset(void) {
    s_force_parity_skipped = 0;
    s_force_parity_timeout = 0;
    s_last_grabbed_cam_id = -1;
}

/* Schedule-aware grab considered (2026-04-27) and DROPPED.
 *
 * The VGA60+2:1 aliasing (cam1 always discarded by grab_latest because
 * its cycle is exactly the pipeline-iteration period) is a real
 * artefact, but the consumer-side workarounds (schedule-tracking grab,
 * FIFO grab) either duplicate the producer's schedule into a second
 * source of truth or trade significant latency.  Decision: keep the
 * single-source-of-truth (ISR scheduler is authoritative) and avoid
 * ratio cycles that alias with the pipeline iteration period.
 * Practical guidance for the diag drivers:
 *   - 1:1 always works (cycle = 2 sensor periods).
 *   - 3:1 always works (cycle = 4 sensor periods, cam1 distinct).
 *   - 2:1 at VGA60 aliases (cycle 50 ms ≈ 2× pipeline iter 22 ms);
 *     skip it from the test matrix and use 3:1 instead.
 * Documented in agent/experiment.md.  No code added.
 */

static volatile bool s_prep_only_mode = false;

extern "C" int sentai_camera_get_yuv_mode(void);

// Per-camera ping-pong [cam][2] tear-free 80x60 pure-Y snapshots populated
// directly from PrepTask.  Published bank is (seq & 1u); producer writes bank
// ((seq + 1u) & 1u) after publishing wr_seq = seq + 1u + release fence.
static uint8_t  s_prep_gray_cam[2][2][80 * 60]
    __attribute__((aligned(32), section(".sdram_bss")));
static volatile uint32_t s_prep_gray_cam_seq[2]    = {0, 0};
static volatile uint32_t s_prep_gray_cam_wr_seq[2] = {0, 0};

// EXP-s287 (debug capture / relief / hirec): per-camera ping-pong [cam][2]
// 320x240 pure-Y snapshot of the SAME frame as the 80x60 one, produced only
// while enabled via direct PXP YUV1P444->Y8 (Option B, yuv_mode=1 only;
// 32-byte aligned and 76,800 B = 2400 cache lines for M7 PXP DMA safety).
#define SENTAI_GRAY_HI_W 320
#define SENTAI_GRAY_HI_H 240
static uint8_t  s_prep_gray_hi[2][2][SENTAI_GRAY_HI_W * SENTAI_GRAY_HI_H]
    __attribute__((aligned(32), section(".sdram_bss")));
static volatile uint32_t s_prep_gray_hi_seq[2]      = {0, 0};          // monotonic; pub bank = seq & 1u
static volatile uint32_t s_prep_gray_hi_wr_seq[2]   = {0, 0};          // seq + 1 set before writing next bank
static volatile uint32_t s_prep_gray_hi_frame[2][2] = {{0, 0}, {0, 0}}; // 80x60 seq per [cam][bank]
static volatile uint32_t s_prep_gray_hi_on = 0;

// Recorder hook (sentai_hirec.cc, board build only; weak so that SIM / emulator builds link without it).
extern "C" void sentai_hirec_offer(int cam, uint32_t seq, const uint8_t* luma) __attribute__((weak));
extern "C" void sentai_relief_offer(int cam, uint32_t seq, const uint8_t* luma) __attribute__((weak));  // EXP-s289

extern "C" void sentai_prep_gray_hi_enable(int on) {
    __atomic_store_n(&s_prep_gray_hi_on, on ? 1u : 0u, __ATOMIC_RELEASE);
}

// 0 = copied (dst holds 320x240 bytes), -1 bad argument, -2 no stable snapshot yet.
extern "C" int sentai_prep_copy_cam_gray_hi(int cam_id, uint8_t* dst, uint32_t* out_seq) {
    if (cam_id < 0 || cam_id > 1 || !dst) return -1;
    for (int tries = 0; tries < 6; ++tries) {
        const uint32_t s1 = __atomic_load_n(&s_prep_gray_hi_seq[cam_id], __ATOMIC_ACQUIRE);
        if (s1 == 0u) return -2;
        const uint32_t rd = s1 & 1u;
        memcpy(dst, s_prep_gray_hi[cam_id][rd], SENTAI_GRAY_HI_W * SENTAI_GRAY_HI_H);
        const uint32_t fr = __atomic_load_n(&s_prep_gray_hi_frame[cam_id][rd], __ATOMIC_ACQUIRE);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t w2 = __atomic_load_n(&s_prep_gray_hi_wr_seq[cam_id], __ATOMIC_ACQUIRE);
        if ((w2 - s1) < 2u) {
            if (out_seq) *out_seq = fr;
            return 0;
        }
    }
    return -2;
}

extern "C" int sentai_prep_copy_cam_gray(int cam_id, uint8_t* dst, uint32_t* out_seq) {
    if (cam_id < 0 || cam_id > 1 || !dst) return -1;
    for (int tries = 0; tries < 6; ++tries) {
        const uint32_t s1 = __atomic_load_n(&s_prep_gray_cam_seq[cam_id], __ATOMIC_ACQUIRE);
        if (s1 == 0u) return -2;
        const uint32_t rd = s1 & 1u;
        memcpy(dst, s_prep_gray_cam[cam_id][rd], 80 * 60);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t w2 = __atomic_load_n(&s_prep_gray_cam_wr_seq[cam_id], __ATOMIC_ACQUIRE);
        if ((w2 - s1) < 2u) {
            if (out_seq) *out_seq = s1;
            return 0;
        }
    }
    return -2;
}

extern "C" uint32_t sentai_prep_cam_gray_seq(int cam_id) {
    if (cam_id < 0 || cam_id > 1) return 0u;
    return __atomic_load_n(&s_prep_gray_cam_seq[cam_id], __ATOMIC_ACQUIRE);
}

static uint32_t publish_aux_slots_from_raw(uint8_t* raw, int cam_id) {
    const uint32_t fire_mask = sentai_prep_tick_frame();
    // W24-T20: source geometry at runtime; packed YUV420 frames are not XRGB,
    // so the producers would publish garbage with rc 0 -- skip them and say so
    // once (the slots keep their previous content and sequence).
    const int cw = cam_src_w(), chh = cam_src_h();
    if (g_sentai_cam_packed420) {
        static bool s_packed_reported = false;
        if (fire_mask && !s_packed_reported) {
            s_packed_reported = true;
            SERR_LOG(SERR_DET_CAM_FORMAT, 2);
        }
        return fire_mask;
    }
    if (fire_mask & (1u << SENTAI_PREP_SLOT_GRAY_NATIVE)) {
        int sw = 0, sh = 0;
        uint8_t* sbuf = sentai_prep_slot_begin_write(
            SENTAI_PREP_SLOT_GRAY_NATIVE, &sw, &sh);
        if (sbuf) {
            if (sentai_pxp_xrgb_to_y8(raw, cw, chh, sbuf, sw, sh) == 0) {
                sentai_prep_slot_commit(SENTAI_PREP_SLOT_GRAY_NATIVE);
            }
        }
    }
    if (fire_mask & (1u << SENTAI_PREP_SLOT_RGB_64)) {
        sentai_prep_publish_slot_rgb_64(raw, cw, chh);
    }
    if (fire_mask & (1u << SENTAI_PREP_SLOT_FLOW_GRAY_80x60)) {
        int sw = 0, sh = 0;
        uint8_t* sbuf = sentai_prep_slot_begin_write(
            SENTAI_PREP_SLOT_FLOW_GRAY_80x60, &sw, &sh);
        if (sbuf && sw > 0 && sh > 0 && (sw * sh) <= (80 * 60)) {
            // Produce FLOW_GRAY via the PROVEN path used by standalone flow:
            // PXP XRGB->RGB888 downscale (works at this 8:1 ratio) into a
            // scratch, then software RGB->Y.  The Y8-OUTPUT PXP variant
            // (sentai_pxp_xrgb_to_y8) HANGS the PXP at 8:1 -- its complete flag
            // never rises, so the driver's unbounded busy-wait stalls PrepTask
            // -> watchdog reset (build 1562 root cause; sentai_pxp_scale RGB888
            // at the same 8:1 is fine, cf. sentai_flow_publish_frame).
            static uint8_t s_flow_rgb_scratch[2][80 * 60 * 3]
                __attribute__((aligned(32), section(".sdram_bss")));
            static uint32_t s_flow_rgb_idx = 0;
            uint8_t* flow_rgb = s_flow_rgb_scratch[s_flow_rgb_idx++ & 1u];
            if (sentai_pxp_scale(raw, cw, chh, flow_rgb, sw, sh) == 0) {
                const uint8_t* p = flow_rgb;
                const int n = sw * sh;
                if (sentai_camera_get_yuv_mode()) {
                    // XYUV8888 -> RGB888P preserves bytes [0=V, 1=U, 2=Y]: extract pure luma Y directly!
                    for (int i = 0; i < n; ++i) {
                        sbuf[i] = p[3 * i + 2];
                    }
                } else {
                    for (int i = 0; i < n; ++i) {
                        uint32_t r = p[3 * i + 0];
                        uint32_t g = p[3 * i + 1];
                        uint32_t b = p[3 * i + 2];
                        sbuf[i] = (uint8_t)((r + (g << 1) + b) >> 2);  // Rec.601 approx
                    }
                }
                uint32_t cam_seq = 0u;
                if (cam_id == 0 || cam_id == 1) {
                    const uint32_t next_seq = __atomic_load_n(&s_prep_gray_cam_seq[cam_id], __ATOMIC_RELAXED) + 1u;
                    const uint32_t wr = next_seq & 1u;
                    __atomic_store_n(&s_prep_gray_cam_wr_seq[cam_id], next_seq, __ATOMIC_RELEASE);
                    __atomic_thread_fence(__ATOMIC_RELEASE);
                    memcpy(s_prep_gray_cam[cam_id][wr], sbuf, (size_t)n);
                    __atomic_thread_fence(__ATOMIC_RELEASE);
                    __atomic_store_n(&s_prep_gray_cam_seq[cam_id], next_seq, __ATOMIC_RELEASE);
                    cam_seq = next_seq;
                }
                if ((cam_id == 0 || cam_id == 1) && sentai_camera_get_yuv_mode() &&
                    __atomic_load_n(&s_prep_gray_hi_on, __ATOMIC_ACQUIRE) != 0u) {
                    // Option B: direct PXP YUV1P444->Y8 (2:1 VGA / 4:1 SXGA, never 8:1) into
                    // the inactive ping-pong bank.  Announce wr_seq BEFORE PXP DMA + cache
                    // clean/invalidate so concurrent seqlock readers never observe a half-DMA
                    // or invalidated bank.
                    const uint32_t next_hs = __atomic_load_n(&s_prep_gray_hi_seq[cam_id], __ATOMIC_RELAXED) + 1u;
                    const uint32_t wr = next_hs & 1u;
                    uint8_t* d = s_prep_gray_hi[cam_id][wr];
                    __atomic_store_n(&s_prep_gray_hi_wr_seq[cam_id], next_hs, __ATOMIC_RELEASE);
                    __atomic_thread_fence(__ATOMIC_RELEASE);
                    if (sentai_pxp_xrgb_to_y8(raw, cw, chh, d, SENTAI_GRAY_HI_W, SENTAI_GRAY_HI_H) == 0) {
                        __atomic_store_n(&s_prep_gray_hi_frame[cam_id][wr], cam_seq, __ATOMIC_RELEASE);
                        __atomic_thread_fence(__ATOMIC_RELEASE);
                        __atomic_store_n(&s_prep_gray_hi_seq[cam_id], next_hs, __ATOMIC_RELEASE);
                        if (sentai_hirec_offer) {
                            sentai_hirec_offer(cam_id, cam_seq, d);
                        }
                        if (sentai_relief_offer) {
                            sentai_relief_offer(cam_id, cam_seq, d);
                        }
                    }
                }
                sentai_prep_slot_commit(SENTAI_PREP_SLOT_FLOW_GRAY_80x60);
            }
        }
    }
    return fire_mask;
}

// ARM definition.  SIM / EMU builds compile sentai_camera_frame_backend.c,
// which provides the virtual-camera version of this entry point (W23-T8:
// both were linked into sentai_sim -> duplicate symbol).
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU)
extern "C" int sentai_camera_backend_publish_prep_once(void) {
    if (sentai_detection_is_running()) return -10;  // PrepTask owns PXP and aux buffers
    if (!sentai_cam_is_initialized()) return -1;
    uint8_t* raw = nullptr;
    int cam = -1;
    const int idx = sentai_cam_grab_latest_cam(&raw, &cam);
    if (idx < 0 || !raw) return -2;
    (void)publish_aux_slots_from_raw(raw, cam);
    sentai_cam_return_raw(idx);
    return 0;
}
#endif

static int publish_aux_slots_from_rgb888(uint8_t* rgb) {
    if (!rgb || !sentai_camera_backend_publish_prep_slots_rgb888) return -1;
    return sentai_camera_backend_publish_prep_slots_rgb888(rgb);
}

// ---------------------------------------------------------------------------
// PrepTask: Camera → PXP → int8 quant → staging buffer
// ---------------------------------------------------------------------------
static void prep_task_fn(void* /*param*/) {
    // PrepTask started
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    sentai_logf("det_prep", "start");
#endif

    // Rate-limit camera-miss health reports: report every 10th consecutive miss.
    // Normal transient misses (camera busy) do not pollute the health record.
    int cam_miss_streak = 0;

    while (s_running) {
        if (s_prep_only_mode) {
            TickType_t t_iter_start = xTaskGetTickCount();
            uint32_t t_iter_start_us = vPortGetRunTimeCounterValue();  // throttle uses µs
            TickType_t t_cam_start = t_iter_start;
            uint8_t* raw = nullptr;
            uint32_t rgb_seq = 0;
            int prep_cam_id = -1;
            int rgb_idx = -1;
            if (sentai_cam_grab_latest_rgb888) {
                rgb_idx = sentai_cam_grab_latest_rgb888(&raw, &rgb_seq,
                                                        &prep_cam_id);
            }
            int idx = rgb_idx;
            if (idx < 0 || !raw) {
                raw = nullptr;
                idx = sentai_cam_grab_latest_cam(&raw, &prep_cam_id);
            }
            TickType_t t_cam_end = xTaskGetTickCount();

            if (idx < 0 || !raw) {
                if (++cam_miss_streak >= 10) {
                    sentai_health_fail(SUBSYS_DETECT);
                    cam_miss_streak = 0;
                }
                if (sentai_camera_wait_frame) {
                    sentai_camera_wait_frame(100);
                } else {
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
                continue;
            }
            cam_miss_streak = 0;

            const int used_rgb_fast_path = (rgb_idx >= 0);
            if (used_rgb_fast_path) {
                (void)publish_aux_slots_from_rgb888(raw);
                sentai_cam_return_rgb888(idx);
            } else {
                publish_aux_slots_from_raw(raw, prep_cam_id);
                sentai_cam_return_raw(idx);
            }

            s_prep_stage_frames++;
            s_prep_stage_cam_grab_ms += (uint32_t)(t_cam_end - t_cam_start);
            s_prep_stage_total_ms +=
                (uint32_t)(xTaskGetTickCount() - t_iter_start);
            s_stg[0].w = cam_src_w();          // runtime geometry (W24-T20)
            s_stg[0].h = cam_src_h();
            s_stg[0].ch = used_rgb_fast_path ? 3 : 4;
            s_stg[0].total = s_stg[0].w * s_stg[0].h * s_stg[0].ch;
            s_stg[0].frame_seq = used_rgb_fast_path ? rgb_seq :
                                 sentai_cam_get_frame_seq();
            s_stg[0].cam_id = prep_cam_id;
            s_last_grabbed_cam_id = prep_cam_id;
            s_last_prep_frame_tick = xTaskGetTickCount();

            if (s_prep_target_fps > 0) {
                const uint32_t min_period_us =
                    1000000u / (uint32_t)s_prep_target_fps;
                const uint32_t elapsed_us =
                    vPortGetRunTimeCounterValue() - t_iter_start_us;
                if (elapsed_us < min_period_us) {
                    uint32_t delay_ms = (min_period_us - elapsed_us) / 1000u;
                    if (delay_ms > 0) {
                        vTaskDelay(pdMS_TO_TICKS(delay_ms));
                    }
                }
            }
            if (s_pipeline_loop_delay_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(s_pipeline_loop_delay_ms));
            }
            continue;
        }

        // -------------------------------------------------------------
        // Pick the destination buffer based on the active path:
        //   legacy  → single s_staging_buf, gated by s_sem_staging_free
        //   direct  → one of s_tpu_input_buf[0..1], gated by
        //             s_sem_bufs_free (counting, max 2).  Index is
        //             (s_prep_count_dt & 1) so the two tasks stay in
        //             lockstep without sharing a mutable "current" var.
        // The choice is latched per-iteration (not re-checked mid-frame)
        // so toggling the flag only affects the NEXT frame, avoiding a
        // half-direct / half-legacy frame that would confuse InferTask.
        // -------------------------------------------------------------
        const int direct = s_direct_tensor_enabled;
        SemaphoreHandle_t sem_input_free =
            direct ? s_sem_bufs_free : s_sem_staging_free;
        if (!sem_input_free) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }

        TickType_t t_iter_start = xTaskGetTickCount();
        // GPT1 µs stamp for the prep FPS throttle: this iteration overlaps
        // InferTask's invoke, during which SysTick is starved, so a
        // tick-based elapsed would under-count and the throttle would inject
        // a spurious delay (same bug fixed in the InferTask throttle).
        uint32_t t_iter_start_us = vPortGetRunTimeCounterValue();
        TickType_t t_sem_start  = t_iter_start;
        pipe_trace(1, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt);
        if (xSemaphoreTake(sem_input_free, pdMS_TO_TICKS(100)) != pdTRUE) {
            if (direct) s_dt_prep_buf_timeout++;
            continue;  // timeout — recheck s_running (normal when pipeline just started)
        }
        pipe_trace(2, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt);
        TickType_t t_sem_end = xTaskGetTickCount();
        const uint32_t u_sem_end = vPortGetRunTimeCounterValue();
        if (!s_running) break;

        uint8_t* dst_buf = direct
            ? s_tpu_input_buf[s_prep_count_dt & 1u]
            : s_staging_buf;
        // W24-T11: a YUV420 dual-input frame larger than the OCRAM buffer
        // (SXGA) is staged in SDRAM instead.
        if (g_sentai_yuv_dual) {
            dst_buf = yuv_in_buf(direct ? (s_prep_count_dt & 1u) : 0u);
        }

        // MOCK mode — simulate prep cadence with zero bus traffic.
        // Sleep ~20 ms (approx full-pipeline iteration), fill metadata,
        // signal InferTask.  Lets us test InferTask in isolation with
        // no camera/PXP/quant load on SDRAM.
        const int prep_mode = s_debug_prep_mode;
        if (prep_mode == 1) {
            int mw, mh, mch, mtype, mzp;
            uint8_t* mtbuf;
            if (sentai_get_tensor_info(&mw, &mh, &mch, &mtbuf, &mtype, &mzp) != 0) {
                xSemaphoreGive(sem_input_free);
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            int mtotal = mw * mh * mch;
            memset(dst_buf, 0, mtotal);
            vTaskDelay(pdMS_TO_TICKS(20));
            s_prep_stage_frames++;
            s_prep_stage_total_ms += 20;
            const uint32_t stg_idx = direct ? (s_prep_count_dt & 1u) : 0u;
            s_stg[stg_idx].w = mw; s_stg[stg_idx].h = mh; s_stg[stg_idx].ch = mch;
            s_stg[stg_idx].total = mtotal;
            s_stg[stg_idx].frame_seq = ++s_mock_frame_seq;
            s_stg[stg_idx].cam_id = -1;  // mock mode: no real camera
            __atomic_thread_fence(__ATOMIC_RELEASE);
            s_last_prep_frame_tick = xTaskGetTickCount();
            pipe_trace(6, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt);
            if (direct) { s_prep_count_dt++; xSemaphoreGive(s_sem_prep_done_c); }
            else        { xSemaphoreGive(s_sem_prep_done); }
            continue;
        }

        // Get model tensor dimensions (for PXP target size)
        int w = 0, h = 0, ch = 0, type = 0, zp = 0;
        uint8_t* tensor_buf = nullptr;
        if (sentai_get_tensor_info(&w, &h, &ch, &tensor_buf, &type, &zp) != 0) {
            sentai_health_fail(SUBSYS_DETECT);
            xSemaphoreGive(sem_input_free);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int total = w * h * ch;
        if (total > kMaxStagingSize) {
            SERR_LOG(SERR_DET_TENSOR_SIZE, total);
            sentai_health_fail(SUBSYS_DETECT);
            xSemaphoreGive(sem_input_free);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        // Get latest camera frame (drains stale ones).
        TickType_t t_cam_start = xTaskGetTickCount();
        const uint32_t u_cam_start = vPortGetRunTimeCounterValue();
        uint8_t* raw = nullptr;
        int prep_cam_id = -1;
        int idx = sentai_cam_grab_latest_cam(&raw, &prep_cam_id);
        pipe_trace(3, (uint16_t)(prep_cam_id & 0xFFFF), sentai_cam_get_frame_seq());  // slot = cam id, seq = camera frame seq
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        static int s_sim_prep_grab_logs = 0;
        if (s_sim_prep_grab_logs < 8) {
            sentai_logf("det_prep", "grab idx=%d raw=%p", idx, (void*)raw);
            s_sim_prep_grab_logs++;
        }
#endif
        // prep_cam_id: label of THIS buffer, returned with it (EXP-s289).

        // force_parity: if this buffer matches the last accepted cam_id,
        // discard and retry (bounded).  Best-effort -- on timeout we
        // accept whatever we have so the pipeline keeps making progress.
        //
        // RATIO OVERRIDE (build #98x, 2026-04-27): when sentai.camera.ratio(a,b)
        // is active (g_cam_ratio_packed != 0) the CSI ISR is already
        // running an authoritative auto-alternate schedule.  force_parity
        // would then DISCARD frames the ISR scheduled on purpose — at
        // VGA60 with ratio(2,1) the 22 ms force_parity sleep is longer
        // than the 16.7 ms sensor period, so every "second cam0" the
        // schedule emits gets thrown away → captured distribution
        // collapses to 50:50 and the user-requested 2:1 parity is lost.
        // The ratio is the source of truth; force_parity is meaningful
        // ONLY when the ISR is NOT alternating.  Bypass when ratio is
        // packed-active.  Symbol declared at file scope above (extern "C").
        const bool ratio_active = (g_cam_ratio_packed != 0u);
        if (s_force_parity && !ratio_active && idx >= 0 && raw &&
            prep_cam_id == s_last_grabbed_cam_id && prep_cam_id >= 0) {
            // Hard wall-clock cap so a wedged camera at force_parity
            // ON cannot stretch a single PrepTask iteration past 200 ms
            // (embeded.md §B, §F).  Same effect as kMaxParityRetries
            // but enforced in time domain — defends against the case
            // where vTaskDelay returns immediately due to scheduler
            // anomalies and the loop iterates faster than expected.
            const TickType_t t_par_start = xTaskGetTickCount();
            const TickType_t kMaxParityWallMs = pdMS_TO_TICKS(200);
            const int kMaxParityRetries = 6;
            int retries = 0;
            while (retries < kMaxParityRetries &&
                   prep_cam_id == s_last_grabbed_cam_id &&
                   (xTaskGetTickCount() - t_par_start) < kMaxParityWallMs) {
                sentai_cam_return_raw(idx);
                s_force_parity_skipped++;
                // Tick-aligned to ~1 sensor frame at VGA45 (22 ms) so the
                // CSI ISR has had a chance to fill a fresh slot with the
                // OTHER camera's data before we re-grab.
                vTaskDelay(pdMS_TO_TICKS(22));
                idx = sentai_cam_grab_latest_cam(&raw, &prep_cam_id);
                if (idx < 0 || !raw) break;
                retries++;
            }
            if (idx >= 0 && raw &&
                prep_cam_id == s_last_grabbed_cam_id) {
                s_force_parity_timeout++;
            }
        }
        TickType_t t_cam_end = xTaskGetTickCount();
        const uint32_t u_cam_end = vPortGetRunTimeCounterValue();
        if (idx < 0 || !raw) {
            // Rate-limit: only report to health after 10 consecutive camera misses.
            // A single miss is normal (no frame available yet); sustained misses
            // indicate a camera hardware or driver failure.
            if (++cam_miss_streak >= 10) {
                sentai_health_fail(SUBSYS_DETECT);
                cam_miss_streak = 0;
            }
            xSemaphoreGive(sem_input_free);
            if (sentai_camera_wait_frame) {
                // PIP-C1: bounded wait so PrepTask always re-checks s_running on stop.
                sentai_camera_wait_frame(100);
            } else {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            continue;
        }
        cam_miss_streak = 0;  // reset on successful frame grab

        // ── sentai_prep Phase 1b: aux slot fan-out ──────────────────
        // After cam_grab succeeded + force_parity passed, publish
        // enabled aux slots from the same `raw` XRGB8888 frame.
        //
        // NON-BLOCKING by design (no semaphore on this path) — slot
        // consumers tolerate last-frame-wins per [[no-heavy-data-
        // through-mp]] / continuous-publish discipline.  ISR-ready
        // (no FreeRTOS blocking primitives invoked).
        //
        // Cost: only fires for slots whose refcount > 0 AND whose
        // frame_div counter aligned this frame (today always 1).
        // Disabled slots are a single mask test — zero PXP work when
        // no consumer is active.
        {
            const uint32_t fire_mask = publish_aux_slots_from_raw(raw, prep_cam_id);
            (void)fire_mask;  // only logged on SIM/EMU below
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
            if (s_sim_prep_grab_logs <= 8) {
                sentai_logf("det_prep", "fire_mask=0x%08lx",
                            (unsigned long)fire_mask);
            }
#endif
            // SLOT_GRAY_64 — added when a consumer (e.g. a future PHOG
            // task) needs it.  Until then, refcount stays 0 and the
            // producer never fires.
        }

        // MODE 2 (CAM): skip PXP + quant.  Return raw buffer immediately
        // and zero the tensor destination.  Tests if camera traffic alone
        // (CSI DMA into SDRAM) wedges the TPU.
        if (prep_mode == 2) {
            sentai_flow_m4_publish_frame(raw, cam_src_w(), cam_src_h(),
                                         prep_cam_id);
            sentai_cam_return_raw(idx);
            memset(dst_buf, 0, total);
            s_prep_stage_frames++;
            s_prep_stage_cam_grab_ms += (uint32_t)(t_cam_end - t_cam_start);
            s_prep_stage_total_ms    += (uint32_t)(xTaskGetTickCount() - t_iter_start);
            const uint32_t stg_idx = direct ? (s_prep_count_dt & 1u) : 0u;
            s_stg[stg_idx].w = w; s_stg[stg_idx].h = h; s_stg[stg_idx].ch = ch;
            s_stg[stg_idx].total = total;
            s_stg[stg_idx].frame_seq = sentai_cam_get_frame_seq();
            s_stg[stg_idx].cam_id = prep_cam_id;  // CAM mode: source from per-buffer tag
            __atomic_thread_fence(__ATOMIC_RELEASE);
            s_last_grabbed_cam_id = prep_cam_id;  // for force_parity tracking
            s_last_prep_frame_tick = xTaskGetTickCount();
            pipe_trace(6, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt);
            if (direct) { s_prep_count_dt++; xSemaphoreGive(s_sem_prep_done_c); }
            else        { xSemaphoreGive(s_sem_prep_done); }
            continue;
        }

        // PXP hardware: XRGB8888 → RGB888P, scaled to model input size
        // In direct mode, dst_buf IS one of the tensor ping-pong buffers so
        // InferTask can read directly with a pointer swap (no memcpy).
        TickType_t t_pxp_start = xTaskGetTickCount();
        const uint32_t u_pxp_start = vPortGetRunTimeCounterValue();
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        if (s_sim_prep_grab_logs <= 8) {
            sentai_logf("det_prep", "pxp begin %dx%d", w, h);
        }
#endif
        int rc;
        bool ring_streamed = false;   // EXP-s262: frame already signalled to InferTask
        bool raw_returned  = false;   // EXP-s263: chase producer returned `raw` early
        if (g_sentai_yuv_dual) {
            // s240/YUV420: one PXP pass splits the XYUV frame into Y (dst_buf[0],
            // W x H) + UV (dst_buf[Y_SIZE], W/2 x H/2 x 2).  `raw` MUST be XYUV
            // (camera in yuv_mode).  No int8 quant — the model is uint8.
            // W24-T11: geometry is the RUNTIME camera size (VGA or SXGA); the
            // model's Y tensor must match it exactly or the TPU would read
            // past the staged planes.
            const int cw = yuv_cam_w(), chh = yuv_cam_h();
            const int Y_SIZE = cw * chh;
            if (sentai_get_input_bytes(1) != Y_SIZE ||
                sentai_get_input_bytes(0) != (cw / 2) * (chh / 2) * 2) {
                SERR_LOG(SERR_DET_TENSOR_SIZE, (uint32_t)Y_SIZE);
                sentai_health_fail(SUBSYS_DETECT);
                sentai_cam_return_raw(idx);
                xSemaphoreGive(sem_input_free);
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            pipe_trace(4, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt);
            if (g_sentai_cam_packed420 && sentai_tpu_ring_enabled() &&
                yuv_total_bytes() > kMaxStagingSize) {
                // EXP-s262: STREAMING prep.  Publish the frame to InferTask
                // right away (the driver maps the staging pointer to the OCRAM
                // ring), then produce the packed rows slice by slice into ring
                // slots while the USB transfer consumes them.  The metadata /
                // signal block further down is skipped for this frame.
                ring_streamed = true;
                sentai_tpu_ring_begin_frame(dst_buf, (uint32_t)yuv_total_bytes());
                const uint32_t stg_idx = direct ? (s_prep_count_dt & 1u) : 0u;
                s_stg[stg_idx].w = w; s_stg[stg_idx].h = h; s_stg[stg_idx].ch = ch;
                s_stg[stg_idx].total = total;
                s_stg[stg_idx].frame_seq = sentai_cam_get_frame_seq();
                s_stg[stg_idx].cam_id = prep_cam_id;
                __atomic_thread_fence(__ATOMIC_RELEASE);
                s_last_grabbed_cam_id = prep_cam_id;
                s_last_prep_frame_tick = xTaskGetTickCount();
                s_prep_count_dt++;
                if (direct) { xSemaphoreGive(s_sem_prep_done_c); }
                else        { s_prep_count_dt--; xSemaphoreGive(s_sem_prep_done); }
                rc = 0;
                const int w2 = cw / 2;
                const uint32_t src_pitch = (uint32_t)w2 * 4u;
                const uint8_t* src_frame = raw;
                bool chasing = false;
                if (s_chase_prep) {
                    // EXP-s263: hand the completed frame straight back and chase
                    // the one being written now (we are inside its vertical blank).
                    sentai_cam_return_raw(idx);
                    raw_returned = true;
                    uint8_t* live = nullptr; uint32_t t_sync = 0;
                    if (sentai_cam_chase_begin(s_ring_rows, 0, &live, &t_sync) == 0) {
                        src_frame = live; chasing = true;
                        pipe_trace(7, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt - 1u, t_sync);
                    } else {
                        rc = -21;   // could not identify the in-flight buffer this frame
                    }
                }
                for (int r = 0; r < chh && rc == 0; r += s_ring_rows) {
                    const int rows = (chh - r) < s_ring_rows ? (chh - r) : s_ring_rows;
                    if (chasing && sentai_cam_chase_wait_slice(r / s_ring_rows, 120000u) != 0) { rc = -22; break; }
                    if (chasing) pipe_trace(8, (uint16_t)(r / s_ring_rows), s_prep_count_dt - 1u);
                    if (sentai_tpu_ring_produce_wait(800) != 0) { rc = -20; break; }
                    rc = sentai_pxp_pack420_drop(src_frame + (uint32_t)r * src_pitch, w2, rows,
                                                 sentai_tpu_ring_slot_ptr());
                    if (rc != 0) {
                        break;
                    }
                    sentai_tpu_ring_produced();
                }
                if (chasing) sentai_cam_chase_end();
            } else if (g_sentai_cam_packed420) {
                // EXP-s260 option B: camera frame is packed YUV420 (2 B/px,
                // [C,Y1,Y2,0] per pixel pair); the PXP drops the zero byte
                // -> [C,Y1,Y2] = 1.5 B/px, same byte count as Y + UV, into
                // the same staging buffer.  Model-layout mismatch is accepted
                // for the SPEED test (the 2-input model reads the same bytes).
                rc = sentai_pxp_pack420_drop(raw, cw / 2, chh, dst_buf);
            } else {
                rc = sentai_pxp_xyuv_to_yuv420(raw, cw, chh, dst_buf, dst_buf + Y_SIZE);
                // Dual-input YUV420 models often have in[0] (UV) calibrated to a tighter
                // [0, max_uv] range (e.g. scale=0.003262 instead of 1/255=0.003922).
                // Remap raw camera UV uint8 [0..255] via a cached 256-byte LUT so neutral
                // chroma (0.5) lands on the model's exact quantized value (~0.3 ms on M7).
                if (rc == 0 && sentai_tpu_input_quant) {
                    float uv_sc = 0.0f;
                    int32_t uv_zp = 0;
                    if (sentai_tpu_input_quant(&uv_sc, &uv_zp) == 0 && uv_sc > 1e-6f) {
                        const float kStdScale = 1.0f / 255.0f;
                        const float diff = (uv_sc > kStdScale) ? (uv_sc - kStdScale) : (kStdScale - uv_sc);
                        if (diff > 1e-4f || uv_zp != 0) {
                            static float   s_lut_sc = -1.0f;
                            static int32_t s_lut_zp = 0x7fffffff;
                            static uint8_t s_uv_lut[256];
                            if (uv_sc != s_lut_sc || uv_zp != s_lut_zp) {
                                const float ratio = kStdScale / uv_sc;
                                for (int v = 0; v < 256; ++v) {
                                    int q = (int)(v * ratio + 0.5f) + (int)uv_zp;
                                    if (q < 0) q = 0;
                                    if (q > 255) q = 255;
                                    s_uv_lut[v] = (uint8_t)q;
                                }
                                s_lut_sc = uv_sc;
                                s_lut_zp = uv_zp;
                            }
                            uint8_t* uv_p = dst_buf + Y_SIZE;
                            const int uv_bytes = (cw / 2) * (chh / 2) * 2;
                            const uint8_t* lut = s_uv_lut;
                            for (int i = 0; i < uv_bytes; i += 4) {
                                uv_p[i]     = lut[uv_p[i]];
                                uv_p[i + 1] = lut[uv_p[i + 1]];
                                uv_p[i + 2] = lut[uv_p[i + 2]];
                                uv_p[i + 3] = lut[uv_p[i + 3]];
                            }
#if (__CORTEX_M == 7)
                            DCACHE_CleanByRange((uint32_t)uv_p, (uint32_t)uv_bytes);
#endif
                        }
                    }
                }
            }
            pipe_trace(5, (uint16_t)(s_prep_count_dt & 1u), s_prep_count_dt);
        } else if (g_sentai_cam_packed420) {
            // Refused at start(); kept as a belt-and-braces guard so a packed
            // frame can never be scaled as XRGB into the tensor (W24-T20).
            rc = -23;
        } else {
            // Single-input RGB model: PXP XRGB -> RGB888 scale from the RUNTIME
            // source geometry (W24-T20; the VGA constants gave garbage at SXGA).
            rc = sentai_pxp_scale(raw, cam_src_w(), cam_src_h(), dst_buf, w, h);
        }
        TickType_t t_pxp_end = xTaskGetTickCount();
        const uint32_t u_pxp_end = vPortGetRunTimeCounterValue();
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        if (s_sim_prep_grab_logs <= 8) {
            sentai_logf("det_prep", "pxp rc=%d ms=%lu", rc,
                        (unsigned long)(t_pxp_end - t_pxp_start));
        }
#endif
        // Publish a downsampled frame to the M4 flow task (no-op when
        // sentai_flow.m4_start() hasn't been called).  Must happen
        // BEFORE sentai_cam_return_raw — `raw` goes invalid after.
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        if (s_sim_prep_grab_logs <= 8) {
            sentai_logf("det_prep", "flow publish begin");
        }
#endif
        if (!raw_returned) {
        sentai_flow_m4_publish_frame(raw, cam_src_w(), cam_src_h(),
                                     prep_cam_id);
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        if (s_sim_prep_grab_logs <= 8) {
            sentai_logf("det_prep", "flow publish done");
        }
#endif
        sentai_cam_return_raw(idx);
        }   // !raw_returned (EXP-s263)

        if (rc != 0) {
            // PXP failure is always reportable — hardware error, not a transient miss.
            SERR_LOG(SERR_DET_INVOKE_FAIL, (uint32_t)rc);  // reuse invoke-fail code for PXP
            sentai_health_fail(SUBSYS_DETECT);
            // PIP-H1: when ring_streamed is true, ownership of sem_input_free
            // was already transferred to InferTask via s_sem_prep_done[_c];
            // giving it here would double-give on a 2-in-flight semaphore.
            if (!ring_streamed) {
                xSemaphoreGive(sem_input_free);
            }
            continue;
        }

        // Int8 quantization in-place on the same buffer we just wrote.
        // Skipped in MODE 3 (PXP-only isolation).
        TickType_t t_quant_start = xTaskGetTickCount();
        if (prep_mode != 3 && type == 9 /* kTfLiteInt8 */ && !g_sentai_yuv_dual) {
            sentai_quant_uint8_to_int8(dst_buf, total, zp);
        }
        TickType_t t_quant_end = xTaskGetTickCount();
        const uint32_t u_quant_end = vPortGetRunTimeCounterValue();
        s_prep_us[0] += u_sem_end - t_iter_start_us;
        s_prep_us[1] += u_cam_end - u_cam_start;
        s_prep_us[2] += u_pxp_end - u_pxp_start;
        s_prep_us[3] += u_quant_end - u_pxp_end;
        s_prep_us[4] += u_quant_end - t_iter_start_us;
        s_prep_us[5] += 1;

        // Accumulate per-stage timings.  Ticks are portTICK_PERIOD_MS = 1 ms on
        // this target so subtraction == milliseconds directly.
        s_prep_stage_frames++;
        s_prep_stage_sem_wait_ms += (uint32_t)(t_sem_end   - t_sem_start);
        s_prep_stage_cam_grab_ms += (uint32_t)(t_cam_end   - t_cam_start);
        s_prep_stage_pxp_ms      += (uint32_t)(t_pxp_end   - t_pxp_start);
        s_prep_stage_quant_ms    += (uint32_t)(t_quant_end - t_quant_start);
        s_prep_stage_total_ms    += (uint32_t)(t_quant_end - t_iter_start);

        uint32_t signaled_seq = 0u;
        if (!ring_streamed) {
        // Publish per-slot metadata before signalling InferTask (safe with
        // s_bufs_free_cap == 2 ping-pong: slot index matches dst_buf).
        const uint32_t stg_idx = direct ? (s_prep_count_dt & 1u) : 0u;
        signaled_seq = sentai_cam_get_frame_seq();
        s_stg[stg_idx].w         = w;
        s_stg[stg_idx].h         = h;
        s_stg[stg_idx].ch        = ch;
        s_stg[stg_idx].total     = total;
        s_stg[stg_idx].frame_seq = signaled_seq;
        // Propagate per-buffer camera tag (full FULL/PXP path).
        s_stg[stg_idx].cam_id    = prep_cam_id;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        s_last_grabbed_cam_id = prep_cam_id;  // for force_parity tracking

        // Signal next stage: a buffer has a new prepared frame.
        //   direct → frame is in OCRAM .tpu_input directly; InferTask invokes
        //   legacy → frame is in staging; InferTask memcpys to arena
        s_last_prep_frame_tick = xTaskGetTickCount();
        s_prep_count_dt++;
        if (direct) {
            xSemaphoreGive(s_sem_prep_done_c);
        } else {
            // Legacy path doesn't increment s_prep_count_dt; revert to keep
            // direct/legacy bookkeeping unchanged.
            s_prep_count_dt--;
            xSemaphoreGive(s_sem_prep_done);
        }
        }   // !ring_streamed (EXP-s262: already signalled before producing)
        (void)signaled_seq;
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        if (s_sim_prep_grab_logs <= 8) {
            sentai_logf("det_prep", "frame signaled seq=%lu",
                        (unsigned long)signaled_seq);
        }
#endif

        // PrepTask FPS throttle — match user-set cadence.  Runs after
        // the give() so the next iteration's sem_free take starts
        // counting from the throttle boundary, not from cam_grab.
        // Uses GPT1 µs (not ticks) — the iteration overlaps the invoke where
        // SysTick is starved; see t_iter_start_us note above.
        if (s_prep_target_fps > 0) {
            const uint32_t min_period_us = 1000000u / (uint32_t)s_prep_target_fps;
            const uint32_t elapsed_us =
                vPortGetRunTimeCounterValue() - t_iter_start_us;
            if (elapsed_us < min_period_us) {
                uint32_t delay_ms = (min_period_us - elapsed_us) / 1000u;
                if (delay_ms > 0) vTaskDelay(pdMS_TO_TICKS(delay_ms));
            }
        }
        // Raw post-iteration sleep (sweet-spot exploration).  Applied
        // ON TOP of any prep_fps throttle.
        if (s_pipeline_loop_delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(s_pipeline_loop_delay_ms));
        }
    }

    // PrepTask exiting — signal join barrier before self-delete (PIP-C1).
    s_prep_task = nullptr;
    __atomic_store_n(&s_prep_alive, false, __ATOMIC_RELEASE);
    if (s_prep_exit_sem) xSemaphoreGive(s_prep_exit_sem);
    vTaskDelete(nullptr);
}

// ---------------------------------------------------------------------------
// eDMA-accelerated memcpy (SDRAM → SDRAM)
// ---------------------------------------------------------------------------
// The CPU memcpy for staging_buf → TFLite input tensor takes ~24 ms for
// 786 KB because every 32-byte line read+write goes through the SEMC bus
// and the D-cache's write-allocate policy double-traffics the destination.
// The RT1176 eDMA can stream the same buffer at back-to-back SDRAM bursts
// while the CPU is free to run NMS or yield to PrepTask.  Expected ~3-5 ms.
//
// Channel choice: DMA0 ch31 (audio uses ch0; camera/other drivers don't
// use eDMA).  Polled completion — no ISR, no FreeRTOS semaphore needed —
// so the helper is usable from any task without scheduler coupling.
static constexpr uint32_t kSentaiDmaChannel = 31;
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU)
static edma_handle_t s_dma_memcpy_handle;
static bool          s_dma_memcpy_inited = false;
#endif

// Runtime toggle so benchmarks can A/B the same firmware image.  Default ON
// (optimised path).  Exposed to Python as sentai.pipeline.dma_memcpy([flag]).
static volatile int s_dma_memcpy_enabled = 1;
extern "C" int  sentai_dma_memcpy_get(void) { return s_dma_memcpy_enabled; }
extern "C" void sentai_dma_memcpy_set(int v) { s_dma_memcpy_enabled = v ? 1 : 0; }

#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
static bool sentai_dma_memcpy(void* dst, const void* src, uint32_t size) {
    (void)dst; (void)src; (void)size;
    return false;
}
#else
static void sentai_dma_init_once() {
    if (s_dma_memcpy_inited) return;
    // PIP-H1: initialize DMA0 global controller registers at most once per
    // boot so AudioDriver DMA0 ch0 is never clobbered by EDMA_Init(DMA0).
    CoralMicroEdma0InitOnce();
    EDMA_CreateHandle(&s_dma_memcpy_handle, DMA0, kSentaiDmaChannel);
    s_dma_memcpy_inited = true;
}

// Bounded, polled DMA memcpy. Returns true on success.
// Both pointers must be 4-byte aligned and `size` must be a multiple of 4.
// Cache management: clean src (flush any pending CPU writes such as in-place
// int8 quantization in cacheable OCRAM) before DMA read; invalidate dst after
// DMA write (so subsequent CPU reads see DMA output).
static bool sentai_dma_memcpy(void* dst, const void* src, uint32_t size) {
    if (!s_dma_memcpy_inited) sentai_dma_init_once();

#if (__CORTEX_M == 7)
    // PIP-H1: PrepTask quantizes s_staging_buf in-place on the CPU in
    // cacheable OCRAM (.tpu_input); flush dirty lines before eDMA reads src.
    DCACHE_CleanByRange((uint32_t)src, size);
#endif

    edma_transfer_config_t tcfg;
    // Use 32-byte transfer width so each eDMA request becomes an 8-beat
    // AXI burst to SEMC (SDRAM's efficient access size per AN12437).
    // Falls back to 4-byte width if buffers aren't 32-byte aligned or size
    // isn't a multiple of 32.  Word-by-word transfers defeat the burst logic
    // and deliver only ~10 MB/s — we need ~200 MB/s.
    uint32_t width = 4;
    if ((((uintptr_t)src | (uintptr_t)dst | size) & 0x1Fu) == 0u) {
        width = 32;
    } else if ((((uintptr_t)src | (uintptr_t)dst | size) & 0x7u) == 0u) {
        width = 8;
    }
    EDMA_PrepareTransfer(&tcfg,
                         const_cast<void*>(src), width,
                         dst,                    width,
                         /*bytesEachRequest=*/size,
                         /*transferBytes=*/size,
                         kEDMA_MemoryToMemory);

    if (EDMA_SubmitTransfer(&s_dma_memcpy_handle, &tcfg) != kStatus_Success) {
        return false;
    }
    EDMA_StartTransfer(&s_dma_memcpy_handle);
    // Mem-to-mem transfers have no peripheral request line to trigger the
    // minor loop — EDMA_StartTransfer only sets SERQ (the request-enable
    // bit).  We must also software-fire the first (and only) minor loop
    // via SSRT, otherwise the channel sits armed but idle and we time out.
    EDMA_TriggerChannelStart(DMA0, kSentaiDmaChannel);

    // Poll the channel DONE flag — interrupts aren't enabled on this channel.
    // Bounded to 50 ms — 786 KB at 32-byte SDRAM bursts is ~15 ms in steady
    // state, so 50 ms leaves large headroom for SEMC contention.
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(50);
    while ((EDMA_GetChannelStatusFlags(DMA0, kSentaiDmaChannel)
            & kEDMA_DoneFlag) == 0) {
        if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
            // PIP-H1: abort DMA0 ch31 cleanly on timeout so it cannot keep
            // writing dst concurrently with the caller's CPU memcpy fallback.
            EDMA_AbortTransfer(&s_dma_memcpy_handle);
            for (int spin = 0; spin < 1000 &&
                 (DMA0->TCD[kSentaiDmaChannel].CSR & DMA_CSR_ACTIVE_MASK) != 0;
                 ++spin) {
                __NOP();
            }
            EDMA_ClearChannelStatusFlags(
                DMA0, kSentaiDmaChannel,
                kEDMA_InterruptFlag | kEDMA_DoneFlag | kEDMA_ErrorFlag);
            return false;  // timeout — caller falls back to CPU memcpy
        }
    }
    EDMA_ClearChannelStatusFlags(DMA0, kSentaiDmaChannel,
                                 kEDMA_InterruptFlag | kEDMA_DoneFlag);

#if (__CORTEX_M == 7)
    DCACHE_InvalidateByRange((uint32_t)dst, size);
#endif
    return true;
}
#endif

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// EXP-s274 step b2: async post-processing (PostTask).  OFF by default
// (sentai.pipeline.async_post(1) before start()).
// ---------------------------------------------------------------------------
extern "C" int sentai_tpu_snapshot_outputs(uint8_t* dst, int cap,
                                           const uint8_t** srcs, int max_srcs);
extern "C" int sentai_tpu_detect_from(const uint8_t* const* srcs, int n,
                                      int conf_permil, int iou_permil, int max_dets,
                                      int16_t* out_buf, int* out_count);
struct PostJob {
    uint32_t slot;
    const uint8_t* srcs[4];
    int n_srcs;
    int invoke_ms;
    uint32_t frame_seq;
    int cam_id;
    TickType_t t0, t_memcpy_start, t_memcpy_end;
    int w, h, ch, zp;
};
static volatile int s_async_post = 0;
static uint8_t s_post_snap[2][64 * 1024] __attribute__((aligned(32), section(".sdram_bss")));
static uint32_t s_post_next = 0;
static QueueHandle_t     s_post_q    = nullptr;   // InferTask -> PostTask jobs (len 2)
static SemaphoreHandle_t s_post_free = nullptr;   // counting 2: free snapshot slots
static TaskHandle_t      s_post_task = nullptr;
static StaticTask_t      s_post_tcb;
static constexpr unsigned kPostStackWords = configMINIMAL_STACK_SIZE * 32;
static StackType_t s_post_stack[kPostStackWords]
    __attribute__((aligned(8), section(".sdram_bss")));
static volatile uint32_t s_post_jobs = 0, s_post_done = 0, s_post_fallback = 0, s_post_us = 0;

// PIP-C1: Drain all in-flight PostTask jobs (called only by InferTask, the
// sole producer of s_post_q / taker of s_post_free).  Holding both tokens of
// s_post_free guarantees PostTask is idle and not inside finish_frame() or
// referencing g_interpreter metadata.
static bool drain_post_task(uint32_t timeout_ms) {
    if (!__atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE) || !s_post_free) {
        return true;
    }
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    int acquired = 0;
    while (acquired < 2) {
        if (!__atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE)) break;
        const TickType_t now = xTaskGetTickCount();
        if ((int32_t)(now - deadline) >= 0) break;
        TickType_t rem = deadline - now;
        if (rem > pdMS_TO_TICKS(50)) rem = pdMS_TO_TICKS(50);
        if (xSemaphoreTake(s_post_free, rem) == pdTRUE) {
            acquired++;
        }
    }
    const bool drained = (acquired == 2) ||
                         !__atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE);
    for (int i = 0; i < acquired; ++i) {
        xSemaphoreGive(s_post_free);
    }
    return drained;
}

// EXP-s274 step b2: everything InferTask did after a successful invoke (NMS,
// result frame, tracker, publish, queue, counters), as one function so it can
// run inline (srcs == nullptr: live output tensors) or in PostTask on an output
// snapshot (srcs != nullptr) while InferTask is already in the next invoke.
static void finish_frame(int invoke_ms, uint32_t frame_seq, int frame_cam_id,
                         TickType_t t0, TickType_t t_memcpy_start,
                         TickType_t t_memcpy_end, uint8_t* tensor_buf,
                         int w, int h, int ch, int zp,
                         const uint8_t* const* srcs, int n_srcs,
                         uint32_t* nms_us) {
    // NMS post-processing on output tensors
    TickType_t t_nms_start = xTaskGetTickCount();
    const uint32_t t_nms0_us = vPortGetRunTimeCounterValue();
    int16_t det_buf[DETECTION_MAX_DETS * 6];
    int det_count = 0;
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    if (srcs) {
        sentai_tpu_detect_from(srcs, n_srcs, s_conf_permil, s_iou_permil,
                               s_max_dets, det_buf, &det_count);
    } else {
        sentai_tpu_detect(s_conf_permil, s_iou_permil, s_max_dets,
                          det_buf, &det_count);
    }
#else
    sentai_tpu_detect_from(srcs, srcs ? n_srcs : 0, s_conf_permil, s_iou_permil,
                           s_max_dets, det_buf, &det_count);
#endif
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    static int s_sim_after_nms_logs = 0;
    if (s_sim_after_nms_logs < 8) {
        sentai_logf("det_infer", "nms det_count=%d", det_count);
        s_sim_after_nms_logs++;
    }
#endif
    TickType_t t_nms_end = xTaskGetTickCount();
    if (nms_us) *nms_us = vPortGetRunTimeCounterValue() - t_nms0_us;

    TickType_t t_end = xTaskGetTickCount();

    // Build result frame in static BSS (NASA JPL stack hygiene: saves ~1.3 KB off InferTask/PostTask stack;
    // finish_frame() is strictly serialized on the single active post-processing task).
    static DetectionFrame result;
    static DetectionFrame discard;
    result.count        = det_count;
    result.frame_seq    = frame_seq;
    result.cam_id       = (int8_t)frame_cam_id;
    result.inference_ms = static_cast<uint32_t>(invoke_ms);
    result.total_ms     = static_cast<uint32_t>((t_end - t0) * portTICK_PERIOD_MS);
    result.memcpy_ms    = static_cast<uint32_t>((t_memcpy_end - t_memcpy_start) * portTICK_PERIOD_MS);
    result.nms_ms       = static_cast<uint32_t>((t_nms_end - t_nms_start) * portTICK_PERIOD_MS);
    s_nms_ms_sum   += result.nms_ms;
    s_cycle_ms_sum += result.total_ms;

    for (int i = 0; i < det_count && i < DETECTION_MAX_DETS; i++) {
        result.dets[i].x1          = det_buf[i * 6 + 0];
        result.dets[i].y1          = det_buf[i * 6 + 1];
        result.dets[i].x2          = det_buf[i * 6 + 2];
        result.dets[i].y2          = det_buf[i * 6 + 3];
        result.dets[i].conf_permil = det_buf[i * 6 + 4];
        result.dets[i].class_id    = det_buf[i * 6 + 5];
    }

    // --- Tracker update (if enabled) ---
    if (sentai_tracker_is_enabled()) {
        // Read IMU for camera motion compensation
        float xm, ym, zm, tc;
        if (sentai_imu_read_accel(&xm, &ym, &zm, &tc) == 0) {
            float pitch = atan2f(xm, sqrtf(ym * ym + zm * zm)) * 57.2957795f;
            float roll  = atan2f(ym, sqrtf(xm * xm + zm * zm)) * 57.2957795f;
            sentai_tracker_set_imu(pitch, roll);
        }
        sentai_tracker_update(result.dets, result.count,
                              tensor_buf, w, h, ch, zp, frame_seq);
    }

    publish_latest_result(result);

    // Push to consumer queue (overwrite oldest if full)
    if (xQueueSend(s_det_queue, &result, 0) != pdTRUE) {
        if (xQueueReceive(s_det_queue, &discard, 0) == pdTRUE) {
            if (xQueueSend(s_det_queue, &result, 0) != pdTRUE) {
                SERR_LOG(SERR_DET_QUEUE_FULL, s_frames_dropped);
            }
        } else {
            SERR_LOG(SERR_DET_QUEUE_CORRUPT, s_frames_processed);
        }
        __atomic_fetch_add(&s_frames_dropped, 1, __ATOMIC_RELAXED);
    }
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    static int s_sim_after_queue_logs = 0;
    if (s_sim_after_queue_logs < 8) {
        sentai_logf("det_infer", "queued frame=%lu dets=%d",
                    (unsigned long)frame_seq, det_count);
        s_sim_after_queue_logs++;
    }
#endif

    __atomic_fetch_add(&s_frames_processed, 1, __ATOMIC_RELAXED);
    sentai_health_success(SUBSYS_DETECT);
    // Record liveness timestamp: when InferTask last completed a full inference.
    s_last_infer_frame_tick = xTaskGetTickCount();
}

static void post_task_fn(void* /*param*/) {
    // Drain jobs while running; after stop, finish what is queued (bounded).
    while (s_running || (s_post_q && uxQueueMessagesWaiting(s_post_q) > 0)) {
        PostJob job;
        if (xQueueReceive(s_post_q, &job, pdMS_TO_TICKS(20)) != pdTRUE) continue;
        const uint32_t t_a = vPortGetRunTimeCounterValue();
        uint32_t nms_us = 0;
        uint8_t* tensor_buf = nullptr;   // tracker excluded on the async path
        finish_frame(job.invoke_ms, job.frame_seq, job.cam_id, job.t0,
                     job.t_memcpy_start, job.t_memcpy_end, tensor_buf,
                     job.w, job.h, job.ch, job.zp, job.srcs, job.n_srcs, &nms_us);
        s_post_us += vPortGetRunTimeCounterValue() - t_a;
        s_post_done++;
        xSemaphoreGive(s_post_free);
    }
    s_post_task = nullptr;
    __atomic_store_n(&s_post_alive, false, __ATOMIC_RELEASE);
    if (s_post_exit_sem) xSemaphoreGive(s_post_exit_sem);
    vTaskDelete(nullptr);
}

extern "C" int sentai_pipeline_async_post_get(void) { return s_async_post; }
extern "C" int sentai_pipeline_async_post_set(int on) {
    if (sentai_detection_is_running()) return -1;  // decided per start()
    s_async_post = on ? 1 : 0;
    return 0;
}
extern "C" void sentai_pipeline_async_post_stats(uint32_t* out) {
    out[0] = (uint32_t)s_async_post; out[1] = s_post_jobs; out[2] = s_post_done;
    out[3] = s_post_fallback; out[4] = s_post_us;
}

// InferTask: memcpy staging→tensor → Invoke → NMS → queue
// ---------------------------------------------------------------------------
static void infer_task_fn(void* /*param*/) {
    // InferTask started
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    sentai_logf("det_infer", "start");
#endif

    while (s_running) {
        // Latch the path for this iteration — same reasoning as PrepTask
        // (direct/legacy never interleaves mid-frame).  The flag is
        // guaranteed stable because direct_tensor_set() refuses to mutate
        // it while the pipeline is running.
        const int direct = s_direct_tensor_enabled;
        SemaphoreHandle_t sem_prep = direct ? s_sem_prep_done_c : s_sem_prep_done;
        SemaphoreHandle_t sem_free = direct ? s_sem_bufs_free   : s_sem_staging_free;
        if (!sem_prep || !sem_free) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }

        // Wait for PrepTask to deliver a new frame (bounded so stop always wakes <= 100 ms)
        const TickType_t prep_wait_ticks = pdMS_TO_TICKS(100);
        TickType_t t_iwait_start = xTaskGetTickCount();
        const uint32_t t_iwait_us = vPortGetRunTimeCounterValue();
        pipe_trace(10, (uint16_t)(s_infer_count_dt & 1u), s_infer_count_dt);
        if (xSemaphoreTake(sem_prep, prep_wait_ticks) != pdTRUE) {
            if (direct) s_dt_infer_wait_timeout++;
            continue;  // timeout — recheck s_running
        }
        pipe_trace(11, (uint16_t)(s_infer_count_dt & 1u), s_infer_count_dt);
        s_infer_wait_ms_sum +=
            (uint32_t)((xTaskGetTickCount() - t_iwait_start) * portTICK_PERIOD_MS);
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        static int s_sim_infer_logs = 0;
        if (s_sim_infer_logs < 8) {
            sentai_logf("det_infer", "frame ready direct=%d", direct);
            s_sim_infer_logs++;
        }
#endif
        if (!s_running) break;

        TickType_t t0 = xTaskGetTickCount();
        // GPT1 µs stamp for the FPS throttle: xTaskGetTickCount() under-counts
        // during the invoke (SysTick starved by the USB host task), so a
        // tick-based elapsed reads ~13 ms for a real 23 ms frame and the
        // throttle then injects a spurious ~9 ms vTaskDelay every frame
        // (measured: 30 fps vs 40 fps unthrottled).  Real µs fixes it.
        uint32_t t0_us = vPortGetRunTimeCounterValue();
        const uint32_t us_wait = t0_us - t_iwait_us;
        uint32_t t_inv0_us = t0_us;

        // Read per-slot staging metadata matching this ping-pong bank.
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t stg_idx = direct ? (s_infer_count_dt & 1u) : 0u;
        int total = s_stg[stg_idx].total;
        uint32_t frame_seq = s_stg[stg_idx].frame_seq;
        int frame_cam_id = s_stg[stg_idx].cam_id;  // source camera tag (-1 if unknown)

        // Get tensor buffer pointer (legacy path memcpy target; direct path
        // only uses it for dimension validation).
        int w = 0, h = 0, ch = 0, type = 0, zp = 0;
        uint8_t* tensor_buf = nullptr;
        if (sentai_get_tensor_info(&w, &h, &ch, &tensor_buf, &type, &zp) != 0) {
            if (direct) {
                s_dt_pointer_swap_fail++;
                s_infer_count_dt++;
            }
            xSemaphoreGive(sem_free);
            continue;
        }

        TickType_t t_memcpy_start = xTaskGetTickCount();
        TickType_t t_memcpy_end;
        int invoke_ms;
        t_inv0_us = vPortGetRunTimeCounterValue();

        if (direct) {
            // Direct mode: PrepTask wrote into s_tpu_input_buf[index] in
            // OCRAM; InferTask hands the same pointer to invoke.  Zero-copy.
            uint8_t* buf = g_sentai_yuv_dual ? yuv_in_buf(s_infer_count_dt & 1u)
                                             : s_tpu_input_buf[s_infer_count_dt & 1u];
            s_infer_count_dt++;
            t_memcpy_end = t_memcpy_start;
            // Fine-grained pipeline sync (2026-04-25): instead of
            // giving sem_free BEFORE invoke (which lets PrepTask
            // overwrite .tpu_input concurrent with USB read), we arm
            // the driver to give sem_free at the END of SendInputs --
            // i.e. the exact moment USB no longer needs the buffer.
            // PrepTask gets unblocked at that point and can write the
            // NEXT frame while InferTask continues with compute +
            // output (which don't touch .tpu_input).
            // invokes_per_frame: run tpu_invoke_with_input N times on
            // the SAME input buffer per PrepTask frame.  Sync strategy
            // selected by s_multi_invoke_sync_mode (see decl).
            const int n_calls = (s_debug_invokes_per_frame > 0)
                                ? s_debug_invokes_per_frame : 1;

            // Phase 2: pick TPU slot from cam_id mapping.  Slot 0 is
            // the legacy interpreter (`g_interpreter`) so the slot==0
            // fast path uses `_with_input` directly to keep the V22
            // OCRAM pointer-patch optimization byte-for-byte
            // identical.  Slots 1+ go through the general `_slot_with_input`.
            int active_slot = 0;
            if (frame_cam_id >= 0 && frame_cam_id < 2) {
                active_slot = (int)s_slot_for_cam[frame_cam_id];
            }
            if (active_slot < 0 || active_slot >= 3) active_slot = 0;
            s_slot_invokes[active_slot]++;
            // s240/YUV420: dual-input model binds UV (buf[Y_SIZE]) + Y (buf[0]);
            // single-input models use the legacy per-slot direct invoke.
            #define INVOKE_DT(buf_ptr) (g_sentai_yuv_dual \
                ? sentai_tpu_invoke_with_inputs2( \
                      (buf_ptr) + yuv_y_bytes(), (buf_ptr)) \
                : ((active_slot == 0) \
                   ? sentai_tpu_invoke_with_input(buf_ptr) \
                   : sentai_tpu_invoke_slot_with_input(active_slot, buf_ptr)))

#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
            // SIM keeps the same PrepTask/InferTask separation as ARM, but
            // does not use ARM's fine-grained SendInputs callback.  The POSIX
            // TPU backend may be a synchronous host helper, so release the
            // single direct buffer only after invoke returns.  This removes a
            // fragile cross-task semaphore handoff from the simulator path.
            invoke_ms = s_debug_no_invoke ? 0 : INVOKE_DT(buf);
            for (int k = 1; k < n_calls && invoke_ms >= 0; k++) {
                int extra_ms = INVOKE_DT(buf);
                if (extra_ms < 0) { invoke_ms = extra_ms; break; }
                s_infer_ok_count++;
                s_infer_ms_sum += (uint32_t)extra_ms;
            }
            sentai_tpu_set_input_done_sema(nullptr);
            xSemaphoreGive(sem_free);
#else
            const int sync_mode = s_multi_invoke_sync_mode;
            bool sema_armed = false;
            if (g_sentai_yuv_dual) {
                // s240/YUV420 dual-input: the invoke issues TWO SendInputs --
                // Y (640*480 = 307200 B) then UV (320*240*2 = 153600 B), both
                // living in the same `buf` (Y at buf[0], UV at buf[Y_SIZE]).
                // Use the byte-target arm so the driver gives sem_free only after
                // BOTH planes are out (>= yuv_in_bytes).
                const uint32_t yuv_in_bytes = (uint32_t)yuv_total_bytes();  // Y + UV, runtime geometry (W24-T11)
                if (n_calls <= 1) {
                    sentai_tpu_set_input_done_sema2(sem_free, yuv_in_bytes);
                    sema_armed = true;
                    const uint32_t trace_seq = s_infer_count_dt - 1u;
                    pipe_trace(12, (uint16_t)(trace_seq & 1u), trace_seq);
                    g_sentai_tpu_input_done_us = 0;
                    invoke_ms = s_debug_no_invoke ? 0 : INVOKE_DT(buf);
                    pipe_trace(14, (uint16_t)(trace_seq & 1u), trace_seq);
                    if (g_sentai_tpu_input_done_us)
                        pipe_trace(13, (uint16_t)(trace_seq & 1u), trace_seq, g_sentai_tpu_input_done_us);
                } else {
                    // Multi-invoke: 1..N-1 run disarmed so `buf` stays owned;
                    // arm the byte-target only before the LAST invoke.
                    sentai_tpu_set_input_done_sema(nullptr);
                    invoke_ms = s_debug_no_invoke ? 0 : INVOKE_DT(buf);
                    for (int k = 1; k < n_calls - 1 && invoke_ms >= 0; k++) {
                        int extra_ms = INVOKE_DT(buf);
                        if (extra_ms < 0) { invoke_ms = extra_ms; break; }
                        s_infer_ok_count++;
                        s_infer_ms_sum += (uint32_t)extra_ms;
                    }
                    if (invoke_ms >= 0) {
                        sentai_tpu_set_input_done_sema2(sem_free, yuv_in_bytes);
                        sema_armed = true;
                        int last_ms = INVOKE_DT(buf);
                        if (last_ms < 0) {
                            invoke_ms = last_ms;
                        } else {
                            s_infer_ok_count++;
                            s_infer_ms_sum += (uint32_t)last_ms;
                        }
                    }
                }
            } else if (n_calls == 1 || sync_mode == 0) {
                // Legacy / single-invoke: arm once at the top; first
                // SendInputs releases PrepTask.  For n=1 this is the
                // race-free fast path.
                sentai_tpu_set_input_done_sema(sem_free);
                sema_armed = true;
                invoke_ms = s_debug_no_invoke ? 0 : INVOKE_DT(buf);
                for (int k = 1; k < n_calls && invoke_ms >= 0; k++) {
                    int extra_ms = INVOKE_DT(buf);
                    if (extra_ms < 0) { invoke_ms = extra_ms; break; }
                    s_infer_ok_count++;
                    s_infer_ms_sum += (uint32_t)extra_ms;
                }
            } else if (sync_mode == 1) {
                // DEFER: invokes 1..N-1 run with sema disarmed
                // (PrepTask stays blocked, no buffer overwrite).
                // Arm before invoke N so PrepTask is released exactly
                // at the same point as in the N=1 case.
                invoke_ms = s_debug_no_invoke ? 0 : INVOKE_DT(buf);
                for (int k = 1; k < n_calls - 1 && invoke_ms >= 0; k++) {
                    int extra_ms = INVOKE_DT(buf);
                    if (extra_ms < 0) { invoke_ms = extra_ms; break; }
                    s_infer_ok_count++;
                    s_infer_ms_sum += (uint32_t)extra_ms;
                }
                if (invoke_ms >= 0 && n_calls > 1) {
                    sentai_tpu_set_input_done_sema(sem_free);
                    sema_armed = true;
                    int last_ms = INVOKE_DT(buf);
                    if (last_ms < 0) {
                        invoke_ms = last_ms;
                    } else {
                        s_infer_ok_count++;
                        s_infer_ms_sum += (uint32_t)last_ms;
                    }
                }
            } else {
                // REARM (sync_mode==2): arm before each invoke (single-buffer
                // diagnostic mode only).
                sentai_tpu_set_input_done_sema(sem_free);
                sema_armed = true;
                invoke_ms = s_debug_no_invoke ? 0 : INVOKE_DT(buf);
                for (int k = 1; k < n_calls && invoke_ms >= 0; k++) {
                    if (s_bufs_free_cap == 1) {
                        sentai_tpu_set_input_done_sema(sem_free);
                    }
                    int extra_ms = INVOKE_DT(buf);
                    if (extra_ms < 0) { invoke_ms = extra_ms; break; }
                    s_infer_ok_count++;
                    s_infer_ms_sum += (uint32_t)extra_ms;
                }
            }
            // PIP-H1: Atomic ownership handoff of input_done_sema.
            //   - If we never armed (e.g. early multi-invoke failure), give sem_free once.
            //   - If armed and still unfired (e.g. SendInputs failed or s_debug_no_invoke),
            //     give the returned handle once.
            //   - If armed and already fired (unfired == nullptr), the driver ALREADY gave
            //     sem_free — never double-give on a 2-in-flight counting semaphore!
            SemaphoreHandle_t unfired = sentai_tpu_take_input_done_sema();
            if (!sema_armed) {
                xSemaphoreGive(sem_free);
            } else if (unfired != nullptr) {
                xSemaphoreGive(unfired);
            }
#endif
            #undef INVOKE_DT
        } else {
            bool dma_ok = false;
            if (s_dma_memcpy_enabled
                && ((((uintptr_t)tensor_buf | (uintptr_t)s_staging_buf
                      | (uint32_t)total) & 0x3u) == 0u)) {
                dma_ok = sentai_dma_memcpy(tensor_buf, s_staging_buf, total);
            }
            if (!dma_ok) {
                memcpy(tensor_buf, s_staging_buf, total);
            }
            t_memcpy_end = xTaskGetTickCount();
            xSemaphoreGive(sem_free);
            invoke_ms = s_debug_no_invoke ? 0 : sentai_tpu_invoke_internal();
        }
        const uint32_t t_inv1_us = vPortGetRunTimeCounterValue();
        s_infer_last_rc = invoke_ms;
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        static int s_sim_after_invoke_logs = 0;
        if (s_sim_after_invoke_logs < 8) {
            sentai_logf("det_infer", "invoke_ms=%d", invoke_ms);
            s_sim_after_invoke_logs++;
        }
#endif
        if (invoke_ms >= 0) {
            s_infer_ok_count++;
            s_infer_ms_sum += (uint32_t)invoke_ms;
            // s240: record per-frame invoke cost with an auto (now) ms
            // stamp.  Post-mortem: consecutive stamps give the true frame
            // period (instantaneous FPS) with zero REPL polling overhead
            // during the run.  No-op unless fr "scalars" channel is open.
            sentai_fr_push_scalar("infer_ms", (double)invoke_ms, 0);
        } else {
            s_infer_fail_count++;
            if (s_first_fail_idx == 0xFFFFFFFFu) {   // W24-T9 evidence
                s_first_fail_idx = s_infer_ok_count;
                s_first_fail_ms  = (vPortGetRunTimeCounterValue() - s_infer_reset_us) / 1000u;
            }
        }

        if (invoke_ms < 0) {
            // Rate-limited SERR: log first failure, then every 100th.
            // Rate-limit even though SERR_LOG now goes through sentai.fr:
            // sustained failures should remain readable telemetry, not a
            // debug-channel flood that hides the root cause.
            static uint32_t s_fail_seen = 0;
            if ((s_fail_seen % 100) == 0) {
                SERR_LOG(SERR_DET_INVOKE_FAIL, (uint32_t)(-invoke_ms));
            }
            s_fail_seen++;
            sentai_health_fail(SUBSYS_DETECT);
            // W24-T7 auto-recovery (see s_recover_* above).
            s_recover_consec_fail++;
            if (s_recover_after_k > 0 &&
                s_recover_consec_fail >= (uint32_t)s_recover_after_k) {
                if ((int)s_recover_attempts < s_recover_max_attempts) {
                    s_recover_attempts++;
                    SERR_LOG(SERR_DET_AUTO_RECOVER, s_recover_attempts);
                    // Back-off: a transient USB stall clears on its own; do
                    // not hammer the rail.  Bounded: <= 250 ms x 10.
                    vTaskDelay(pdMS_TO_TICKS(250u * s_recover_attempts));
                    if (!s_running) break;
                    // PIP-C1: drain PostTask completely before deleting and
                    // rebuilding g_interpreter inside TPU recovery.
                    if (!drain_post_task(500u)) {
                        s_recover_fail_total++;
                        SERR_LOG(SERR_DET_AUTO_RECOVER_FAIL, 99u);
                        continue;
                    }
                    int rrc = sentai_tpu_recover_in_pipeline();
                    if (rrc == 0) {
                        s_recover_ok_total++;
                        s_recover_consec_fail = 0;
                    } else {
                        s_recover_fail_total++;
                        SERR_LOG(SERR_DET_AUTO_RECOVER_FAIL, (uint32_t)(-rrc));
                    }
                } else {
                    // Exhausted: safe state = stop invoking, tell health.
                    s_recover_giveup_total++;
                    SERR_LOG(SERR_DET_AUTO_RECOVER_GIVEUP, s_recover_consec_fail);
                    sentai_health_periph(PERIPH_TPU, 0);
                    s_running = false;
                    if (s_sem_staging_free) xSemaphoreGive(s_sem_staging_free);
                    if (s_sem_prep_done)    xSemaphoreGive(s_sem_prep_done);
                    if (s_sem_bufs_free)    xSemaphoreGive(s_sem_bufs_free);
                    if (s_sem_prep_done_c)  xSemaphoreGive(s_sem_prep_done_c);
                    break;
                }
            }
            continue;
        }
        s_recover_consec_fail = 0;
        if (direct) s_dt_frames++;

        uint32_t us_nms_frame = 0;
        bool posted = false;
        if (s_async_post && s_post_task && s_post_q && s_post_free &&
            !sentai_tracker_is_enabled() && !s_stop_after_one_result) {
            // Async post (EXP-s274 b2): snapshot the outputs (~48 KB) into a free
            // slot and hand the frame to PostTask; fall back to inline if no slot
            // frees within 50 ms (PostTask behind) or the model is not heads-type.
            const uint32_t t_snap0 = vPortGetRunTimeCounterValue();
            if (xSemaphoreTake(s_post_free, pdMS_TO_TICKS(50)) == pdTRUE) {
                PostJob job;
                job.slot = s_post_next & 1u;
                const int n = sentai_tpu_snapshot_outputs(s_post_snap[job.slot],
                                                          (int)sizeof(s_post_snap[0]),
                                                          job.srcs, 4);
                if (n > 0) {
                    s_post_next++;
                    job.n_srcs = n; job.invoke_ms = invoke_ms; job.frame_seq = frame_seq;
                    job.cam_id = frame_cam_id; job.t0 = t0;
                    job.t_memcpy_start = t_memcpy_start; job.t_memcpy_end = t_memcpy_end;
                    job.w = w; job.h = h; job.ch = ch; job.zp = zp;
                    if (xQueueSend(s_post_q, &job, 0) == pdTRUE) {
                        posted = true;
                        s_post_jobs++;
                    }
                }
                if (!posted) { xSemaphoreGive(s_post_free); s_post_fallback++; }
            } else {
                s_post_fallback++;
            }
            us_nms_frame = vPortGetRunTimeCounterValue() - t_snap0;
        }
        if (!posted) {
            // PIP-C1: if PostTask is active, drain it before running
            // finish_frame() inline so we never race on s_latest_frame
            // seqlock or s_det_queue.
            if (!__atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE) ||
                drain_post_task(200u)) {
                uint32_t nms_inline = 0;
                finish_frame(invoke_ms, frame_seq, frame_cam_id, t0, t_memcpy_start,
                             t_memcpy_end, tensor_buf, w, h, ch, zp, nullptr, 0,
                             &nms_inline);
                us_nms_frame += nms_inline;
            } else {
                __atomic_fetch_add(&s_frames_dropped, 1, __ATOMIC_RELAXED);
            }
        }
        const uint32_t t_nms1_us = vPortGetRunTimeCounterValue();
        const uint32_t t_nms0_us = t_nms1_us - us_nms_frame;

        if (s_stop_after_one_result) {
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
            sentai_logf("det_infer", "one-shot stopping");
#endif
            s_stop_after_one_result = false;
            s_running = false;
            if (s_sem_staging_free) xSemaphoreGive(s_sem_staging_free);
            if (s_sem_prep_done)    xSemaphoreGive(s_sem_prep_done);
            if (s_sem_bufs_free)    xSemaphoreGive(s_sem_bufs_free);
            if (s_sem_prep_done_c)  xSemaphoreGive(s_sem_prep_done_c);
        }

        const uint32_t t_post1_us = vPortGetRunTimeCounterValue();
        s_us_phase[0] += us_wait;
        s_us_phase[1] += t_inv0_us - t0_us;
        s_us_phase[2] += t_inv1_us - t_inv0_us;
        s_us_phase[3] += t_nms1_us - t_nms0_us;
        s_us_phase[4] += t_post1_us - t_nms1_us;
        s_us_phase[6] += 1;
        // FPS throttle — run TPU no faster than `s_target_fps` frames
        // per second.  User theory: unthrottled 75 FPS draws too much
        // current → TPU brown-outs during sustained pipeline runs,
        // corrupting its USB state machine.  Camera is capped at
        // 45 fps anyway, so pacing TPU to match avoids wasted work
        // and lowers peak power draw.  Runtime-tunable via
        // sentai.pipeline.target_fps(n); 0 disables (run flat out).
        if (s_target_fps > 0) {
            // Measure the elapsed frame time in GPT1 µs (real time), NOT
            // FreeRTOS ticks: SysTick is starved during the invoke so a
            // tick delta reads far short and the throttle would inject a
            // spurious delay (see t0_us note above).  At 23 ms invoke this
            // now correctly adds ZERO delay (already over the 45-fps period)
            // yet still caps a faster model at exactly s_target_fps.
            const uint32_t min_period_us = 1000000u / (uint32_t)s_target_fps;
            const uint32_t elapsed_us = vPortGetRunTimeCounterValue() - t0_us;
            if (elapsed_us < min_period_us) {
                uint32_t delay_ms = (min_period_us - elapsed_us) / 1000u;
                if (delay_ms > 0) vTaskDelay(pdMS_TO_TICKS(delay_ms));
            }
        }
    }

    // InferTask exiting -- clear the fine-grained sync hook so stray
    // SendInputs calls from REPL tpu.invoke() don't touch a stale
    // semaphore that will no longer be attended to.
    (void)sentai_tpu_take_input_done_sema();
    s_infer_task = nullptr;
    __atomic_store_n(&s_infer_alive, false, __ATOMIC_RELEASE);
    if (s_infer_exit_sem) xSemaphoreGive(s_infer_exit_sem);
    vTaskDelete(nullptr);
}

}  // anonymous namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

extern "C" int sentai_detection_start(int conf_permil, int iou_permil, int max_dets) {
    if (s_running) {
        SERR_LOG(SERR_DET_ALREADY_RUN, 0);
        return -1;
    }
    if (s_prep_task || s_infer_task || s_post_task ||
        __atomic_load_n(&s_prep_alive, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&s_infer_alive, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE)) {
        SERR_LOG(SERR_DET_ALREADY_RUN, 1);
        return -8;
    }
    if (!sentai_tpu_is_ready()) {
        SERR_LOG(SERR_DET_MODEL_NONE, 0);
        return -2;
    }
    if (!sentai_cam_is_initialized()) {
        SERR_LOG(SERR_DET_CAM_NONE, 0);
        return -5;
    }
    // W24-T20: a single-input (RGB) model needs XRGB frames for the PXP
    // scaler; packed YUV420 capture only feeds the dual-input YUV path.
    if (!g_sentai_yuv_dual && g_sentai_cam_packed420) {
        SERR_LOG(SERR_DET_CAM_FORMAT, 1);
        return -9;
    }

    // Validate tensor fits staging buffer
    {
        int w, h, ch, type, zp;
        uint8_t* buf;
        if (sentai_get_tensor_info(&w, &h, &ch, &buf, &type, &zp) != 0) {
            SERR_LOG(SERR_DET_TENSOR_INFO, 0);
            return -3;
        }
        if (w * h * ch > kMaxStagingSize) {
            SERR_LOG(SERR_DET_TENSOR_SIZE, w * h * ch);
            return -4;
        }
    }

    // Store config
    s_conf_permil = conf_permil;
    s_iou_permil  = iou_permil;
    s_max_dets    = (max_dets > DETECTION_MAX_DETS) ? DETECTION_MAX_DETS :
                    (max_dets < 1) ? 1 : max_dets;

    // Create sync primitives (once, reusable across start/stop cycles)
    if (!s_sem_staging_free)
        s_sem_staging_free = xSemaphoreCreateBinary();
    if (!s_sem_prep_done)
        s_sem_prep_done = xSemaphoreCreateBinary();
    // Single OCRAM tensor → counting sem max=1 for strict serial.
    //   s_sem_bufs_free   : counting, max 1, init 1 — buffer is free
    //   s_sem_prep_done_c : counting, max 1, init 0 — no frame ready yet
    // W24-T11: the SXGA YUV420 staging pair in SDRAM is two REAL buffers, so
    // two frames may be in flight (PXP of frame k+1 overlaps the invoke of
    // frame k).  The cap is decided per start() from the model + camera
    // geometry (fixed per boot) and the semaphore is recreated if it changes;
    // the pipeline is stopped here, so nobody holds it.
    {
        const int cap = ((g_sentai_yuv_dual && yuv_total_bytes() > kMaxStagingSize) ||
                         yuv_vga_pingpong()) ? 2 : 1;
        if (s_sem_bufs_free && s_bufs_free_cap != cap) {
            vSemaphoreDelete(s_sem_bufs_free);
            s_sem_bufs_free = nullptr;
        }
        if (!s_sem_bufs_free) {
            s_sem_bufs_free = xSemaphoreCreateCounting((UBaseType_t)cap, (UBaseType_t)cap);
            s_bufs_free_cap = cap;
        }
        // PIP-H1: prep_done_c must hold as many "frame ready" tokens as frames
        // in flight.  Always recreate when cap changes (the pipeline is stopped
        // here; stop() leaves a wakeup token in s_sem_prep_done_c so checking
        // uxSemaphoreGetCount == 0 prevented cap 1 -> 2 recreation on RGB->YUV).
        if (s_sem_prep_done_c && s_prep_done_cap != cap) {
            vSemaphoreDelete(s_sem_prep_done_c);
            s_sem_prep_done_c = nullptr;
        }
        if (!s_sem_prep_done_c) {
            s_sem_prep_done_c = xSemaphoreCreateCounting((UBaseType_t)cap, 0);
            s_prep_done_cap = cap;
        }
    }
    if (!s_det_queue)
        s_det_queue = xQueueCreate(4, sizeof(DetectionFrame));
    if (!s_det_event_sem)
        s_det_event_sem = xSemaphoreCreateBinary();

    if (!s_sem_staging_free || !s_sem_prep_done ||
        !s_sem_bufs_free   || !s_sem_prep_done_c ||
        !s_det_queue || !s_det_event_sem) {
        SERR_LOG(SERR_DET_SYNC_FAIL, 0);
        return -6;
    }

    // Reset state
    xQueueReset(s_det_queue);
    s_latest_word = 0;
    s_event_count = 0;
    xSemaphoreTake(s_det_event_sem, 0);
    // Drain stale semaphore state from previous stop() (binary sem max=1)
    xSemaphoreTake(s_sem_staging_free, 0);
    xSemaphoreTake(s_sem_prep_done, 0);
    xSemaphoreGive(s_sem_staging_free);  // staging starts as "free"
    // s_sem_prep_done starts empty (not given) → InferTask waits for first frame

    // Drain + re-prime the counting sems so a second start() has the
    // same initial-state invariant (bufs_free=1, prep_done_c=0).
    while (xSemaphoreTake(s_sem_bufs_free,   0) == pdTRUE) { }
    while (xSemaphoreTake(s_sem_prep_done_c, 0) == pdTRUE) { }
    // W24-T12: one token per in-flight buffer (1 for the aliased OCRAM VGA
    // pair, 2 for the SXGA SDRAM pair).  A single give here silently capped
    // the SXGA pipeline at one frame in flight (9.5 fps, trace on 1718/1719).
    for (int k = 0; k < s_bufs_free_cap; ++k) xSemaphoreGive(s_sem_bufs_free);
    s_prep_count_dt  = 0;
    s_infer_count_dt = 0;
    s_stg[0] = {0, 0, 0, 0, -1, 0u};
    s_stg[1] = {0, 0, 0, 0, -1, 0u};

    s_frames_processed = 0;
    s_frames_dropped   = 0;
    s_start_us         = det_now_us();
    // force_parity bookkeeping: clear "last accepted cam_id" so the first
    // grab of the new run can never trigger a same-id skip.  Counters are
    // left intact (REPL can call force_parity_reset to clear them).
    s_last_grabbed_cam_id = -1;
    s_recover_consec_fail = 0;      // W24-T7: per-run auto-recovery budget
    s_recover_attempts    = 0;
    s_running          = true;
    s_stop_after_one_result = s_start_one_shot_request;
    s_start_one_shot_request = false;

    ensure_exit_sems();
    if (s_prep_exit_sem)  (void)xSemaphoreTake(s_prep_exit_sem, 0);
    if (s_infer_exit_sem) (void)xSemaphoreTake(s_infer_exit_sem, 0);
    if (s_post_exit_sem)  (void)xSemaphoreTake(s_post_exit_sem, 0);

    // Create tasks using STATIC allocation.  Both at prio 2 —
    // above REPL (1) so they run when REPL blocks, but equal to
    // each other so InferTask can't preempt PrepTask.
    __atomic_store_n(&s_prep_alive, true, __ATOMIC_RELEASE);
    s_prep_task = xTaskCreateStatic(prep_task_fn, "det_prep",
                                    kPrepStackWords, nullptr,
                                    kDetectionTaskPriority,
                                    s_prep_stack, &s_prep_tcb);
    if (!s_prep_task) {
        __atomic_store_n(&s_prep_alive, false, __ATOMIC_RELEASE);
    }
    s_infer_task = nullptr;
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    const UBaseType_t infer_prio = kDetectionTaskPriority + 1;
#else
    const UBaseType_t infer_prio = kDetectionTaskPriority;
#endif
    if (s_prep_task != nullptr) {
        __atomic_store_n(&s_infer_alive, true, __ATOMIC_RELEASE);
        s_infer_task = xTaskCreateStatic(infer_task_fn, "det_infer",
                                         kInferStackWords, nullptr,
                                         infer_prio,
                                         s_infer_stack, &s_infer_tcb);
        if (!s_infer_task) {
            __atomic_store_n(&s_infer_alive, false, __ATOMIC_RELEASE);
        }
    }

    // EXP-s274 b2: PostTask (async post-processing), same priority as the
    // other two; created only when the knob is on and both tasks exist.
    if (s_prep_task && s_infer_task && s_async_post) {
        if (!s_post_q)    s_post_q    = xQueueCreate(2, sizeof(PostJob));
        if (!s_post_free) s_post_free = xSemaphoreCreateCounting(2, 2);
        if (s_post_q) xQueueReset(s_post_q);
        while (s_post_free && uxSemaphoreGetCount(s_post_free) < 2) xSemaphoreGive(s_post_free);
        s_post_jobs = s_post_done = s_post_fallback = s_post_us = 0;
        if (s_post_q && s_post_free && !s_post_task) {
            __atomic_store_n(&s_post_alive, true, __ATOMIC_RELEASE);
            s_post_task = xTaskCreateStatic(post_task_fn, "det_post",
                                            kPostStackWords, nullptr,
                                            infer_prio, s_post_stack, &s_post_tcb);
            if (!s_post_task) {
                __atomic_store_n(&s_post_alive, false, __ATOMIC_RELEASE);
            }
        }
    }

    if (s_prep_task == nullptr || s_infer_task == nullptr) {
        SERR_LOG(SERR_DET_TASK_FAIL,
                 ((s_prep_task  ? 1u : 0u) << 16) |
                 ((s_infer_task ? 1u : 0u) <<  8));
        s_running = false;
        if (s_sem_staging_free) xSemaphoreGive(s_sem_staging_free);
        if (s_sem_prep_done)    xSemaphoreGive(s_sem_prep_done);
        if (s_sem_bufs_free)    xSemaphoreGive(s_sem_bufs_free);
        if (s_sem_prep_done_c)  xSemaphoreGive(s_sem_prep_done_c);
        const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
        (void)join_task_until(&s_prep_alive, s_prep_exit_sem, deadline);
        (void)join_task_until(&s_infer_alive, s_infer_exit_sem, deadline);
        (void)join_task_until(&s_post_alive, s_post_exit_sem, deadline);
        return -7;
    }

    SERR_LOG(SERR_DET_STARTED, conf_permil);
    return 0;
}

extern "C" int sentai_prep_task_start_only(void) {
    if (s_running) {
        SERR_LOG(SERR_DET_ALREADY_RUN, 0);
        return -1;
    }
    if (s_prep_task || s_infer_task || s_post_task ||
        __atomic_load_n(&s_prep_alive, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&s_infer_alive, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE)) {
        SERR_LOG(SERR_DET_ALREADY_RUN, 1);
        return -8;
    }
    if (!sentai_cam_is_initialized()) {
        SERR_LOG(SERR_DET_CAM_NONE, 0);
        return -5;
    }

    ensure_exit_sems();
    if (s_prep_exit_sem) (void)xSemaphoreTake(s_prep_exit_sem, 0);

    s_frames_processed = 0;
    s_frames_dropped = 0;
    s_start_us = det_now_us();
    s_last_grabbed_cam_id = -1;
    s_stop_after_one_result = false;
    s_start_one_shot_request = false;
    s_prep_only_mode = true;
    s_running = true;

    __atomic_store_n(&s_prep_alive, true, __ATOMIC_RELEASE);
    s_prep_task = xTaskCreateStatic(prep_task_fn, "det_prep",
                                    kPrepStackWords, nullptr,
                                    kDetectionTaskPriority,
                                    s_prep_stack, &s_prep_tcb);
    if (s_prep_task == nullptr) {
        __atomic_store_n(&s_prep_alive, false, __ATOMIC_RELEASE);
        s_running = false;
        s_prep_only_mode = false;
        SERR_LOG(SERR_DET_TASK_FAIL, 0);
        return -7;
    }

#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    sentai_logf("det_prep", "start_only");
#endif
    SERR_LOG(SERR_DET_STARTED, 0);
    return 0;
}

extern "C" int sentai_prep_task_stop_only(void) {
    if (!s_prep_only_mode && !s_prep_task &&
        !__atomic_load_n(&s_prep_alive, __ATOMIC_ACQUIRE)) {
        return 0;
    }
    s_running = false;
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
    (void)join_task_until(&s_prep_alive, s_prep_exit_sem, deadline);
    const bool dirty = __atomic_load_n(&s_prep_alive, __ATOMIC_ACQUIRE) ||
                       s_prep_task != nullptr;
    if (dirty) {
        SERR_LOG(SERR_DET_EXIT_DIRTY, 1u);
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    s_prep_only_mode = false;
    SERR_LOG(SERR_DET_STOPPED, s_prep_stage_frames);
    return 0;
}

extern "C" int sentai_detection_start_one_shot(int conf_permil,
                                                int iou_permil,
                                                int max_dets) {
    if (s_running) {
        SERR_LOG(SERR_DET_ALREADY_RUN, 0);
        return -1;
    }
    s_start_one_shot_request = true;
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
    sentai_logf("det", "start_one_shot request");
#endif
    int rc = sentai_detection_start(conf_permil, iou_permil, max_dets);
    if (rc != 0) {
        s_start_one_shot_request = false;
        s_stop_after_one_result = false;
    }
    return rc;
}

extern "C" int sentai_detection_stop(void) {
    if (!s_running && !s_prep_task && !s_infer_task && !s_post_task &&
        !__atomic_load_n(&s_prep_alive, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&s_infer_alive, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&s_post_alive, __ATOMIC_ACQUIRE)) {
        return 0;
    }

    s_running = false;
    s_prep_only_mode = false;

    // Unblock tasks that may be waiting on semaphores (both paths).
    if (s_sem_staging_free) xSemaphoreGive(s_sem_staging_free);
    if (s_sem_prep_done)    xSemaphoreGive(s_sem_prep_done);
    if (s_sem_bufs_free)    xSemaphoreGive(s_sem_bufs_free);
    if (s_sem_prep_done_c)  xSemaphoreGive(s_sem_prep_done_c);
    if (s_det_event_sem)    xSemaphoreGive(s_det_event_sem);

    // PIP-C1: Bounded join via static binary exit barriers (Prep, Infer, Post).
    // PostTask drains its <= 2 queued jobs before exiting.  If ANY task fails
    // to exit within the deadline, NEVER clear its alive flag or allow static
    // TCB/stack reuse — return -1 (dirty stop).
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(2500);
    (void)join_task_until(&s_prep_alive,  s_prep_exit_sem,  deadline);
    (void)join_task_until(&s_infer_alive, s_infer_exit_sem, deadline);
    (void)join_task_until(&s_post_alive,  s_post_exit_sem,  deadline);

    const uint32_t still_alive =
        ((__atomic_load_n(&s_prep_alive,  __ATOMIC_ACQUIRE) || s_prep_task  != nullptr) ? 1u : 0u) |
        ((__atomic_load_n(&s_infer_alive, __ATOMIC_ACQUIRE) || s_infer_task != nullptr) ? 2u : 0u) |
        ((__atomic_load_n(&s_post_alive,  __ATOMIC_ACQUIRE) || s_post_task  != nullptr) ? 4u : 0u);
    if (still_alive != 0u) {
        SERR_LOG(SERR_DET_EXIT_DIRTY, still_alive);
        return -1;
    }

    // Allow self-deleting tasks to finish vTaskDelete(nullptr) and Idle task
    // to flush xTasksWaitingTermination before static TCBs/stacks are reused.
    vTaskDelay(pdMS_TO_TICKS(10));

    SERR_LOG(SERR_DET_STOPPED, s_frames_processed);
    return 0;
}

extern "C" int sentai_detection_get(DetectionFrame* frame, int timeout_ms) {
    if (!s_det_queue) return -2;
    if (!s_running && uxQueueMessagesWaiting(s_det_queue) == 0) return -2;

    if (timeout_ms == 0) {
        return read_latest_result(frame);
    }

    TickType_t ticks = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    if (xQueueReceive(s_det_queue, frame, ticks) == pdTRUE) {
        return frame->count;
    }
    return -1;  // timeout
}

extern "C" int sentai_detection_get_after(DetectionFrame* frame,
                                           int timeout_ms,
                                           uint32_t after_frame_seq) {
    if (timeout_ms == 0) {
        int rc = read_latest_result_after(frame, after_frame_seq);
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU)
        static int s_sim_get_after_logs = 0;
        if (s_sim_get_after_logs < 24 && (rc >= 0 || (s_sim_get_after_logs < 8))) {
            sentai_logf("det_get_after",
                        "after=%lu rc=%d latest_seq=%lu word=%lu",
                        (unsigned long)after_frame_seq, rc,
                        (unsigned long)s_latest_frame.frame_seq,
                        (unsigned long)__atomic_load_n(&s_latest_word,
                                                        __ATOMIC_RELAXED));
            s_sim_get_after_logs++;
        }
#endif
        return rc;
    }
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    do {
        int rc = read_latest_result_after(frame, after_frame_seq);
        if (rc >= 0) {
            return rc;
        }
        vTaskDelay(1);
    } while (timeout_ms < 0 || (int32_t)(xTaskGetTickCount() - deadline) < 0);
    return -1;
}

extern "C" uint32_t sentai_detection_event_count(void) {
    return __atomic_load_n(&s_event_count, __ATOMIC_ACQUIRE);
}

extern "C" int sentai_detection_wait_event(uint32_t after_count,
                                            int timeout_ms) {
    uint32_t current = sentai_detection_event_count();
    if (current > after_count) {
        return (int)current;
    }
    if (!s_running) {
        return -2;
    }
    if (!s_det_event_sem) {
        return -2;
    }
    if (timeout_ms == 0) {
        return -1;
    }

    const TickType_t start = xTaskGetTickCount();
    const TickType_t timeout_ticks =
        (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    for (;;) {
        TickType_t wait_ticks = timeout_ticks;
        if (timeout_ms >= 0) {
            TickType_t elapsed = xTaskGetTickCount() - start;
            if (elapsed >= timeout_ticks) {
                return -1;
            }
            wait_ticks = timeout_ticks - elapsed;
        }
        if (xSemaphoreTake(s_det_event_sem, wait_ticks) != pdTRUE) {
            return -1;
        }
        current = sentai_detection_event_count();
        if (current > after_count) {
            return (int)current;
        }
        if (!s_running) {
            return -2;
        }
    }
}

extern "C" int sentai_detection_is_running(void) {
    return (s_running ||
            __atomic_load_n(&s_prep_alive,  __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&s_infer_alive, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&s_post_alive,  __ATOMIC_ACQUIRE)) ? 1 : 0;
}

extern "C" void sentai_detection_task_stall_ms(uint32_t* prep_stall_ms,
                                               uint32_t* infer_stall_ms) {
    // Return elapsed ms since PrepTask / InferTask last completed a frame.
    // Returns 0xFFFFFFFFUL when not running or before the first frame.
    if (!s_running) {
        if (prep_stall_ms)  *prep_stall_ms  = 0xFFFFFFFFUL;
        if (infer_stall_ms) *infer_stall_ms = 0xFFFFFFFFUL;
        return;
    }
    TickType_t now = xTaskGetTickCount();
    if (prep_stall_ms) {
        TickType_t last = s_last_prep_frame_tick;
        *prep_stall_ms = last ? (uint32_t)((now - last) * portTICK_PERIOD_MS)
                              : 0xFFFFFFFFUL;
    }
    if (infer_stall_ms) {
        TickType_t last = s_last_infer_frame_tick;
        *infer_stall_ms = last ? (uint32_t)((now - last) * portTICK_PERIOD_MS)
                               : 0xFFFFFFFFUL;
    }
}

extern "C" void sentai_detection_stats(uint32_t* frames_processed,
                                       uint32_t* frames_dropped,
                                       uint32_t* avg_fps_x10) {
    // P3 FIX: Use atomic loads for thread-safe reads
    uint32_t processed = __atomic_load_n(&s_frames_processed, __ATOMIC_RELAXED);
    uint32_t dropped   = __atomic_load_n(&s_frames_dropped, __ATOMIC_RELAXED);
    
    if (frames_processed) *frames_processed = processed;
    if (frames_dropped)   *frames_dropped   = dropped;
    if (avg_fps_x10) {
        uint64_t now_us = det_now_us();
        uint64_t elapsed_us = (now_us > s_start_us) ? (now_us - s_start_us) : 0ULL;
        if (elapsed_us >= 1000ULL && processed > 0)
            *avg_fps_x10 = static_cast<uint32_t>(
                (static_cast<uint64_t>(processed) * 10000000ULL) / elapsed_us);
        else
            *avg_fps_x10 = 0;
    }
}
