// Camera core runtime: init/stop/rails, raw frame grab/recovery, MUX switch &
// ratio scheduler, debug peek/frame-log, and CSI-chasing slice helpers.
// Extracted from sentai_runtime.cc (WBS-s289).

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "examples/sentai_runtime/sentai_sleep_state.h"
#include "libs/base/fx_user_fs.h"
#include "libs/camera/camera.h"
#include "libs/camera/camera_support.h"
#include "libs/pmic/pmic.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"

extern "C" {
#include "sentai_tracker.h"
uint32_t vPortGetRunTimeCounterValue(void);
}

#include "sentai_error.h"
#include "sentai_health.h"
#include "sentai_virtual_camera.h"
#include "sentai_runtime_internal.h"

// Forward declaration (defined below).
static int sentai_cam_get_raw_with_recovery(uint8_t** raw_out, int* cam_out);

extern "C" int sentai_cam_grab_latest(uint8_t** raw) {
  return sentai_cam_get_raw_with_recovery(raw, nullptr);
}

// Grab and return the label of THAT buffer atomically via cam out-param (EXP-s289).
// No shared global scalar; *cam = -1 when unknown.
extern "C" int sentai_cam_grab_latest_cam(uint8_t** raw, int* cam) {
  return sentai_cam_get_raw_with_recovery(raw, cam);
}

// Peek the first `len` bytes of the most-recent camera framebuffer.
// Used by visual-A/B / embedded-data probes to inspect raw XRGB8888
// pixels (and any sensor-injected metadata in the first lines).
// `dst` must be sized >= len (caller-supplied).  Returns bytes copied
// or negative on failure.
extern "C" int sentai_cam_peek_first_row(uint8_t* dst, int len) {
  if (!dst || len <= 0) return -1;
  uint8_t* raw = nullptr;
  int idx = sentai_cam_get_raw_with_recovery(&raw, nullptr);
  if (idx < 0 || !raw) return -2;
  // Buffer is XRGB8888 row layout: pitch =
  // (DEMO_CAMERA_WIDTH + LINE_PADDING) * DEMO_CAMERA_BUFFER_BPP.
  // We just copy len bytes starting at byte 0 — that's the first
  // pixels of line 0, which is where OV5640 puts embedded data when
  // 0x501F bit 7 is set.
  if (len > 4096) len = 4096;  // sanity cap
  memcpy(dst, raw, (size_t)len);
  if (sentai_virtual_camera_is_frame_idx(idx)) {
    sentai_virtual_camera_return_raw(idx);
    return len;
  }
  auto* cam = coralmicro::CameraTask::GetSingleton();
  cam->ReturnRawFrame(idx);
  return len;
}

// EXP-s259 / W24-T14: dump `nbytes` of the most-recent camera framebuffer,
// starting at `offset`, to a file on the user partition -- whatever the CSI
// receiver stored (XYUV, packed YUV420, Y8 ...).  The host reconstructs the
// image.  The slot is held during the SD write (~1 s/MB; the camera has four
// buffers).  Returns bytes written or negative.
extern "C" int sentai_cam_save_raw(const char* path, uint32_t offset, uint32_t nbytes) {
  if (!path || nbytes == 0) return -1;
  const uint32_t cap = (uint32_t)CAM_MAX_WIDTH * (uint32_t)CAM_MAX_HEIGHT * 4u;
  if (offset >= cap) return -3;
  if (offset + nbytes > cap) nbytes = cap - offset;
  uint8_t* raw = nullptr;
  int idx = sentai_cam_get_raw_with_recovery(&raw, nullptr);
  if (idx < 0 || !raw) return -2;
  int ok = FxUserWriteFile(path, raw + offset, (size_t)nbytes);
  if (sentai_virtual_camera_is_frame_idx(idx)) {
    sentai_virtual_camera_return_raw(idx);
  } else {
    coralmicro::CameraTask::GetSingleton()->ReturnRawFrame(idx);
  }
  return ok ? (int)nbytes : -4;
}

// Build #935 — single-grab 5-row B-channel sample @ col 40.
// Returns the B byte at col 40 from rows {0, H/4, H/2, 3H/4, H-1}
// of the SAME framebuffer (single dequeue/return).  This is the
// scramble-detection primitive for diag/_t_pattern_31.py PHASE B:
// 5 different rows of ONE buffer, so any inconsistency means the
// MUX flip landed during sensor active rows (true mid-frame mix),
// not "5 different buffers from 5 different cameras".
//
// Also returns the cam_id of the buffer it sampled (via the existing
// per-buffer task tag), so the caller can stitch (frame_idx, cam_tag,
// 5 b40 samples) into one record per dequeue without re-grabbing.
//
// dst5: 5 bytes (caller-allocated) for the B-channel samples.
// Returns: cam_tag (0/1/-1 unknown) on success, negative on error.
extern "C" int sentai_cam_peek5_b40(uint8_t* dst5) {
  if (!dst5) return -1;
  uint8_t* raw = nullptr;
  int tag = -1;
  int idx = sentai_cam_get_raw_with_recovery(&raw, &tag);
  if (idx < 0 || !raw) return -2;
  // Runtime geometry (W24-T20): rows spread over the live frame height and the
  // live row pitch (packed YUV420: byte 160 of the row is the C byte of pixel
  // pair 40, still one fixed byte per row, which is all this oracle needs).
  const size_t pitch = cam_src_pitch();
  const int fh = cam_src_h();
  const int kRows[5] = {0, fh / 4, fh / 2, (3 * fh) / 4, fh - 1};
  for (int i = 0; i < 5; ++i) {
    dst5[i] = raw[(size_t)kRows[i] * pitch + (size_t)40 * 4];
  }
  if (sentai_virtual_camera_is_frame_idx(idx)) {
    sentai_virtual_camera_return_raw(idx);
    return tag;
  }
  auto* cam = coralmicro::CameraTask::GetSingleton();
  cam->ReturnRawFrame(idx);
  return tag;
}

// EXP-s246 iter4 — same single-dequeue sampling as peek5_b40, but ALSO
// reports every per-buffer tag source for the buffer actually grabbed, so
// content can be scored against each one instead of trusting a comment.
//
// Three arrays exist and they do not agree:
//   g_cam_buf_id_task[]  written at dequeue in CameraTask::HandleFrameRequest
//                        from the SCALAR g_cam_last_completed_id -- i.e. from
//                        whichever camera finished a frame most recently, not
//                        necessarily the one that filled THIS buffer.  This is
//                        what the consumer currently believes.
//   g_cam_buf_id[]       written per-buffer by the CSI ISR at that buffer's
//                        own FB-done, from the pre-flip active_cam.
//   g_cam_buf_id_csi[]   documented "AUTHORITATIVE" but NEVER WRITTEN: build
//                        #944 reduced coralmicro_csi_on_frame_complete() to a
//                        bare counter that discards bufferAddr, so every slot
//                        stays 0xFF.  Reported here to make that visible.
//
// Tags are read BEFORE ReturnRawFrame -- once the slot is returned it can be
// re-armed and re-tagged, which would corrupt the comparison.
//
// out4 = { idx, tag_task, tag_isr, tag_csi }.
extern "C" int sentai_cam_peek5_tags(uint8_t* dst5, int32_t* out4) {
  extern volatile uint8_t g_cam_buf_id[];
  extern volatile uint8_t g_cam_buf_id_csi[];
  if (!dst5 || !out4) return -1;
  uint8_t* raw = nullptr;
  int tag = -1;
  int idx = sentai_cam_get_raw_with_recovery(&raw, &tag);
  if (idx < 0 || !raw) return -2;
  const size_t pitch = cam_src_pitch();   // runtime geometry (W24-T20), see peek5_b40
  const int fh = cam_src_h();
  const int kRows[5] = {0, fh / 4, fh / 2, (3 * fh) / 4, fh - 1};
  for (int i = 0; i < 5; ++i) {
    dst5[i] = raw[(size_t)kRows[i] * pitch + (size_t)40 * 4];
  }
  out4[0] = idx;
  out4[1] = tag;                               // per-buffer task tag (returned atomically)
  out4[2] = (idx < (int)DEMO_CAMERA_BUFFER_COUNT)
                ? (int32_t)g_cam_buf_id[idx] : -1;
  out4[3] = (idx < (int)DEMO_CAMERA_BUFFER_COUNT)
                ? (int32_t)g_cam_buf_id_csi[idx] : -1;
  if (sentai_virtual_camera_is_frame_idx(idx)) {
    sentai_virtual_camera_return_raw(idx);
    return 0;
  }
  auto* cam = coralmicro::CameraTask::GetSingleton();
  cam->ReturnRawFrame(idx);
  return 0;
}

// EXP-s251 — full-column profile of ONE buffer.  dst[r] = B byte of pixel
// (x, r) for r in [0, rows).  With the OV5640 vertical-gradient test
// patterns (0x503D = 0x84 / 0x8C) the profile is a known ramp, so a frame
// made of two sensor frames (vertical roll / seam after a MUX flip) shows as
// a discontinuity, which the 5-row oracle of EXP-s246 could not see.
// out3 = { idx, tag_task, tag_isr }, read before the buffer is returned.
// `byte` selects which byte of the 4-byte pixel is sampled: 0 = B (XYUV: X) in the
// legacy layout, 1 = Y1 in packed YUV420 ([C,Y1,Y2,0] per pixel pair) -- EXP-s266.
extern "C" int sentai_cam_peek_col_byte(int x, int byte, uint8_t* dst, int rows, int32_t* out3);
extern "C" int sentai_cam_peek_col(int x, uint8_t* dst, int rows, int32_t* out3) {
  return sentai_cam_peek_col_byte(x, 0, dst, rows, out3);
}
extern "C" int sentai_cam_peek_col_byte(int x, int byte, uint8_t* dst, int rows, int32_t* out3) {
  extern volatile uint8_t g_cam_buf_id[];
  extern volatile uint32_t g_cam_buf_ts_us[];
  if (byte < 0 || byte > 3) return -1;
  // Runtime geometry (EXP-s266): at SXGA the frame is 1280x960 and the row pitch
  // 1280*4 (640*4 in packed YUV420 mode), not the compile-time VGA constants --
  // with those this function read two columns interleaved over half the frame.
  const int fw = cam_src_w(), fh = cam_src_h();
  if (!dst || !out3 || x < 0 || x >= fw || rows <= 0 || rows > fh) return -1;
  uint8_t* raw = nullptr;
  int tag = -1;
  int idx = sentai_cam_get_raw_with_recovery(&raw, &tag);
  if (idx < 0 || !raw) return -2;
  const size_t pitch = cam_src_pitch();
  const uint8_t* p = raw + (size_t)x * DEMO_CAMERA_BUFFER_BPP + (size_t)byte;
  for (int r = 0; r < rows; ++r) dst[r] = p[(size_t)r * pitch];
  out3[0] = idx;
  out3[1] = tag;
  out3[2] = (idx < (int)DEMO_CAMERA_BUFFER_COUNT) ? (int32_t)g_cam_buf_id[idx] : -1;
  // out3[3] = FB-done time of this buffer (GPT1 us), out3[4] = now (us):
  // age = now - ts tells a stale queued frame from a fresh one.
  out3[3] = (idx < (int)DEMO_CAMERA_BUFFER_COUNT) ? (int32_t)g_cam_buf_ts_us[idx] : 0;
  out3[4] = (int32_t)GPT1->CNT;
  if (sentai_virtual_camera_is_frame_idx(idx)) {
    sentai_virtual_camera_return_raw(idx);
    return 0;
  }
  auto* cam = coralmicro::CameraTask::GetSingleton();
  cam->ReturnRawFrame(idx);
  return 0;
}

// EXP-s251 frame log read-out: copies the last `n` FB-done entries
// (oldest first) under a short critical section.  Returns the count.
extern "C" int sentai_cam_frame_log(int n, uint32_t* ts, uint8_t* idx,
                                    uint8_t* cam, uint16_t* seq) {
  extern volatile uint32_t g_cam_flog_ts[];
  extern volatile uint8_t  g_cam_flog_idx[];
  extern volatile uint8_t  g_cam_flog_cam[];
  extern volatile uint16_t g_cam_flog_seq[];
  const int kN = 64;
  if (n > kN) n = kN;
  taskENTER_CRITICAL();
  uint32_t head = g_cam_flog_head;
  int avail = (head < (uint32_t)kN) ? (int)head : kN;
  if (n > avail) n = avail;
  for (int k = 0; k < n; ++k) {
    uint32_t i = (head - (uint32_t)n + (uint32_t)k) % (uint32_t)kN;
    ts[k] = g_cam_flog_ts[i]; idx[k] = g_cam_flog_idx[i];
    cam[k] = g_cam_flog_cam[i]; seq[k] = g_cam_flog_seq[i];
  }
  taskEXIT_CRITICAL();
  return n;
}

extern "C" void sentai_cam_return_raw(int idx) {
  if (sentai_virtual_camera_is_frame_idx(idx)) {
    sentai_virtual_camera_return_raw(idx);
    return;
  }
  coralmicro::CameraTask::GetSingleton()->ReturnRawFrame(idx);
}

// ===================== Camera bridge for MicroPython =====================

static volatile bool g_cam_initialized = false;
static int g_cam_width = DEMO_CAMERA_WIDTH;
static int g_cam_height = DEMO_CAMERA_HEIGHT;
// Logical camera id — 0=front, 1=back.  Written by sentai_cam_switch
// (task context) when arming a switch, and by the CSI ISR when the
// auto-alternate scheduler (future) triggers a flip.  Single 32-bit
// aligned write → atomic on Cortex-M7; no lock needed.
volatile int g_cam_current_id = 0;
extern "C" int sentai_cam_current_id(void) {
  if (sentai_virtual_camera_active()) return sentai_virtual_camera_current_id();
  return g_cam_current_id;
}

/* Source camera that wrote the most recently COMPLETED buffer (NOT the
 * current MUX state).  Set by CSI ISR at FB2-done before the MUX flip.
 * Use this to label captures correctly during alt-mode switching. */
extern volatile int g_cam_last_completed_id;
extern "C" int sentai_cam_last_capture_id(void) { return g_cam_last_completed_id; }

extern volatile uint8_t g_cam_buf_id[];
extern volatile uint8_t g_cam_buf_id_task[];  // build #886 attempt
extern volatile uint8_t g_cam_buf_id_csi[];   // build #893 NXP-driver-hook (authoritative)
// g_camera_frame_seq snapshot at MUX switch time.  Now written by the CSI
// ISR in libs/camera/camera_support.c immediately after the atomic GPIO
// flip that selects the new sensor.  Because the ISR fires when a DMA
// buffer has just completed (we are in VBLANK — the MIPI lane is idle
// until the next SOF), the flip lands in a dead window and the next
// DMA buffer is guaranteed to contain pixels from the new sensor only.
// This is the glitch-free path that removes the mid-buffer seam seen
// visually in E17 threshold=1 frames (paper/cam_switch.md).
volatile uint32_t g_cam_switch_seq = 0;
// Set by the CSI ISR when it consumes a pending MUX flip, cleared by
// the first subsequent get-raw call in sentai_cam_get_raw_with_recovery
// after the drain threshold is reached.
volatile bool g_cam_switch_pending = false;
// Armed by sentai_cam_switch (task context, 0 or 1) and consumed by the
// CSI ISR on the next EOF.  -1 means "no switch armed".  Sentinel is the
// ONLY valid idle value; any 0/1 observed is a request to flip.  Atomic
// 32-bit write.  A bounded timeout in sentai_cam_switch falls back to
// the legacy synchronous flip path if the ISR does not consume the arm
// within ~3 frame intervals (CSI stuck, no EOF firing).
volatile int g_cam_pending_mux_id = -1;

// ---------------------------------------------------------------------
// Camera-switch fault counters (embeded.md §F, §I).
// Written only by sentai_cam_switch / sentai_cam_get_raw_with_recovery.
// Single aligned 32-bit counters — read safely from any context.
// Exposed to MicroPython via `sentai.diag.cam_stats()` so an operator
// can see degraded paths accumulating even when the system appears OK.
// ---------------------------------------------------------------------
static volatile uint32_t g_cam_switch_ok_eof_count    = 0; // ISR consumed arm, glitch-free path
static volatile uint32_t g_cam_switch_fallback_count  = 0; // ISR did not consume within 150 ms
static volatile uint32_t g_cam_drain_timeout_count    = 0; // drain wait_iters hit 300 ms ceiling
static volatile uint32_t g_cam_grab_retry_count       = 0; // GetRawFrame failed, toggling
static volatile uint32_t g_cam_grab_fatal_count       = 0; // GetRawFrame failed after all recoveries

extern "C" void sentai_cam_stats_get(uint32_t* ok_eof,
                                     uint32_t* fallback,
                                     uint32_t* drain_timeout,
                                     uint32_t* grab_retry,
                                     uint32_t* grab_fatal) {
  if (ok_eof)        *ok_eof        = g_cam_switch_ok_eof_count;
  if (fallback)      *fallback      = g_cam_switch_fallback_count;
  if (drain_timeout) *drain_timeout = g_cam_drain_timeout_count;
  if (grab_retry)    *grab_retry    = g_cam_grab_retry_count;
  if (grab_fatal)    *grab_fatal    = g_cam_grab_fatal_count;
}

// Stateless ratio-alternate scheduler.  When both quotas are > 0, the
// CSI ISR decides which camera should own frame N via a pure modulo of
// the monotonic frame counter (seq % (ratio_a + ratio_b)) < ratio_a →
// cam0, else cam1.  No mutable counter state in ISR context; the policy
// is a function of (seq, ratio_a, ratio_b) only.
//
// The two quotas are packed into a SINGLE 32-bit volatile so that task-
// context updates are atomic from the ISR's point of view (the ISR
// reads the packed value once, then unpacks).  Previously the two
// fields were separate volatiles and a task-context update could leave
// the ISR seeing (new_a, old_b) for one frame, producing a transient
// wrong flip.  See paper/cam_switch.md §"A2 race fix".
//
// Layout: high 16 bits = a (cam0 quota), low 16 bits = b (cam1 quota).
// Bounded to [0, 1000] per quota by sentai_cam_ratio_set, so 16 bits
// each is ample.
volatile uint32_t g_cam_ratio_packed = 0;

// Post-switch drain threshold (number of fresh ISR frames required after a
// MUX flip before a frame is considered clean).  Default 2 (one mixed
// post-flip frame + one fully-new frame).  Runtime-settable via
// `sentai.camera.switch_drain(n)` for A/B measurement — see E17
// experiment.  Bounded to [1, 10] at the setter to preserve
// analyzability: threshold=0 would return a pre-flip frame, threshold
// beyond 10 is not a sensible operating point on this 15 FPS pipeline.
// Non-static: the CSI ISR (libs/camera/camera_support.c) reads this when
// arming the post-switch countdown.
// 2026-04-22: default dropped 2→1 after switching the ISR counter to
// FB2-gated semantics.  Before the gate each ISR entry ticked the
// counter (~2× sensor rate), so threshold=2 historically meant "wait
// 1 real sensor frame".  Post-gate each tick is one sensor frame, so
// threshold=1 restores the historical per-sensor-frame-wait that
// delivered ~20 FPS/cam under continuous 1:1 alternation.  CSI MUX
// flip happens in VBLANK (see camera_support.c:148-157) so the very
// next DMA buffer is already from the new sensor → one frame wait is
// correct, not overcautious.
volatile uint32_t g_cam_switch_drain_threshold = 1;

extern "C" uint32_t sentai_cam_switch_drain_get(void) {
  return g_cam_switch_drain_threshold;
}

extern "C" int sentai_cam_switch_drain_set(uint32_t n) {
  // 2026-04-25: lower bound relaxed 1→0 for the "no drain wait" A/B.
  // threshold=0 = always fast path (take whatever's in queue).
  if (n > 10) return -1;
  g_cam_switch_drain_threshold = n;
  return 0;
}

// Set the auto-alternate ratio.  Both zero disables auto-alternation.
// Bounds [0, 1000] — max practical quota is well under 1000 frames; we
// reject larger values to avoid surprise wraparound semantics when
// (a+b) is used as a modulus against a 32-bit frame counter, and to
// keep each quota inside 16 bits for the packed atomic update.
//
// Single 32-bit store: atomic on Cortex-M7; the ISR either sees the
// old pair or the new pair, never a mix.
extern "C" int sentai_cam_ratio_set(uint32_t a, uint32_t b) {
  if (a > 1000u || b > 1000u) return -1;
  g_cam_ratio_packed = (a << 16) | (b & 0xFFFFu);
  return 0;
}

extern "C" void sentai_cam_ratio_get(uint32_t* a, uint32_t* b) {
  uint32_t packed = g_cam_ratio_packed;  // single atomic read
  if (a) *a = (packed >> 16) & 0xFFFFu;
  if (b) *b = packed & 0xFFFFu;
}

extern "C" int sentai_cam_hw_is_initialized(void) {
  return g_cam_initialized ? 1 : 0;
}

extern "C" int sentai_cam_is_initialized(void) {
  if (sentai_virtual_camera_active()) return 1;
  return g_cam_initialized ? 1 : 0;
}

// camera.set_resolution(): OUTPUT size of the JPEG / RGB capture helpers only
// (W24-T20).  g_cam_width/height never describe the frame buffers: the source
// geometry is g_runtime_cam_w/h (sentai_cam_get_width/height below).  Before
// this the YUV pipeline and the zero-copy grey grab used g_cam_width as the
// source pitch, so set_resolution(320, 240) silently corrupted them.
extern "C" int sentai_cam_set_res(int w, int h) {
  if (w <= 0 || h <= 0 || w > (int)g_runtime_cam_w || h > (int)g_runtime_cam_h) return -1;
  g_cam_width = w;
  g_cam_height = h;
  return 0;
}

// W24-T11 (2026-10-31): select the SENSOR geometry before the first camera
// init.  Only the two modes with receiver + D-PHY + OV5640 PLL table rows:
// VGA 640x480 (15/30/45/60/90 fps) and SXGA 1280x960 (15/30 fps, 2x2 binned
// full-sensor readout, XYUV 4.9 MB per frame buffer).  Refused once the
// camera is initialised (the receiver cannot be re-initialised; sys.reset()).
// Returns 0, -1 bad geometry, -2 camera already initialised.
extern "C" int sentai_cam_set_hw(int w, int h) {
  sentai_sleep_wait_camera(5000u);
  if (!((w == 640 && h == 480) || (w == 1280 && h == 960))) return -1;
  if (g_cam_initialized) {
    return (g_runtime_cam_w == (uint32_t)w && g_runtime_cam_h == (uint32_t)h) ? 0 : -2;
  }
  g_runtime_cam_w = (uint32_t)w;
  g_runtime_cam_h = (uint32_t)h;
  g_cam_width = w;
  g_cam_height = h;
  g_sentai_pxp_deadline_ms = (w * h > 640 * 480) ? 200u : 50u;
  return 0;
}

// EXP-s261 / W24-T15 step 1: PXP repack that CHASES the CSI writer inside the
// frame instead of waiting for the full frame.  Self-contained test (pipeline
// stopped, caller owns the PXP):
//   1. dequeue one full frame (so we are at the start of the next one) and
//      return it;
//   2. the CSI has two armed buffers (DMASA_FB1/FB2); poison the padding byte
//      (byte 3, always written as 0 by the receiver) of the last pixel of a
//      detector row in both, and see which one the CSI clears -> that is the
//      buffer being written right now;
//   3. poison the same byte at the last row of every slice, and for each slice
//      wait until the CSI clears it, then run the PXP on that slice only
//      (packed420 -> byte-drop, legacy -> XYUV->YUV420) into staging slot 0;
//   4. when the frame is done, dequeue it (must be the chased buffer), run the
//      full-frame PXP into staging slot 1 and memcmp the two outputs.
// out[]: ok, n_slices, detect_us (after the dequeue), eof_us (after detect),
//        done_after_eof_us, cmp_equal, same_buffer, then per slice
//        (ready_us after detect, pxp_us).  Returns the number of words written
//        or a negative code.
extern "C" uint8_t* sentai_pipeline_staging_buf(int slot);
extern "C" int sentai_pipeline_staging_bytes(void);
extern "C" __attribute__((section(".sdram_text")))
int sentai_pxp_chase_test(int n_slices, uint32_t* out, int out_max) {
  if (!g_cam_initialized) return -1;
  if (sentai_detection_is_running()) return -2;
  if (n_slices < 1 || n_slices > 16 || !out || out_max < 8 + 2 * n_slices) return -3;
  const int w = (int)g_runtime_cam_w, h = (int)g_runtime_cam_h;
  const int packed = g_sentai_cam_packed420;
  const uint32_t pitch = packed ? (uint32_t)(w / 2) * 4u : (uint32_t)w * 4u;
  const int rows = h / n_slices;                   /* even for all our geometries */
  if (rows * n_slices != h || (rows & 1)) return -4;
  uint8_t* dst0 = sentai_pipeline_staging_buf(0);
  uint8_t* dst1 = sentai_pipeline_staging_buf(1);
  const int total = sentai_pipeline_staging_bytes();
  if (!dst0 || !dst1 || total != w * h * 3 / 2) return -5;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  auto now_us = []() { return (uint32_t)vPortGetRunTimeCounterValue(); };
  /* The marker byte is read by the CPU while the CSI DMA writes the same
   * line: invalidate the 32-byte cache line before every read and clean it
   * after every write, so the poll never sees a stale cached value (if the
   * region is non-cacheable these are no-ops). */
  auto marker = [&](uint8_t* buf, int row) -> volatile uint8_t* {
    return (volatile uint8_t*)(buf + (uint32_t)row * pitch + pitch - 1u);
  };
  auto rd = [&](volatile uint8_t* p) -> uint8_t {
    SCB_InvalidateDCache_by_Addr((uint32_t*)((uint32_t)p & ~31u), 32);
    return *p;
  };
  auto wr = [&](volatile uint8_t* p, uint8_t v) {
    *p = v;
    SCB_CleanDCache_by_Addr((uint32_t*)((uint32_t)p & ~31u), 32);
  };

  /* 1. prime the stream (frames only flow while somebody dequeues them), then
   *    sync to a frame boundary */
  uint8_t* raw = nullptr;
  int idx = -1;
  for (int p = 0; p < 4; p++) {
    idx = cam->GetRawFrame(&raw);
    if (idx < 0 || !raw) return -6;
    cam->ReturnRawFrame(idx);
  }
  const uint32_t t0 = now_us();

  /* 2. which buffer is being written now?  The camera task hands the CSI one
   *    buffer at a time, so the driver programs BOTH DMASA registers with the
   *    same address (SDK: "if there is only one active buffer ... both set");
   *    that address is the in-flight buffer and the CSI keeps re-using it
   *    every frame until a new empty buffer is submitted.  Sync on the CSI
   *    frame counter (CR3.FRMCNT increments at frame done) so the slice
   *    markers are poisoned during the vertical blank, before row 0. */
  /*    With two empties available the two registers hold two different
   *    buffers and the hardware alternates them.  So: sync on the frame
   *    counter, let the ISR re-arm (~150 us), poison the slice markers in BOTH
   *    candidates during the vertical blank, and the candidate whose first
   *    slice marker clears is the in-flight buffer. */
  const uint32_t fc0 = (CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT;
  uint32_t t_sync = 0;
  while (now_us() - t0 < 100000u) {
    if (((CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT) != fc0) { t_sync = now_us(); break; }
    taskYIELD();
  }
  if (!t_sync) return -7;
  while (now_us() - t_sync < 150u) { }
  uint8_t* cand[2] = { (uint8_t*)CSI->DMASA_FB1, (uint8_t*)CSI->DMASA_FB2 };
  const int ncand = (cand[0] == cand[1]) ? 1 : 2;
  for (int c = 0; c < ncand; c++) {
    if (FramebufferPtrToIndex(cand[c]) < 0) {
      int n = 0;
      out[n++] = 0u; out[n++] = 1u; out[n++] = (uint32_t)cand[0]; out[n++] = (uint32_t)cand[1];
      return n;
    }
    for (int k = 0; k < n_slices; k++) wr(marker(cand[c], (k + 1) * rows - 1), 0xFF);
  }
  uint8_t* cur = nullptr;
  uint32_t t_det = 0;
  while (now_us() - t_sync < 120000u) {
    for (int c = 0; c < ncand; c++) {
      if (rd(marker(cand[c], rows - 1)) == 0) { cur = cand[c]; break; }
    }
    if (cur) { t_det = now_us(); break; }
    taskYIELD();
  }
  for (int c = 0; c < ncand; c++) {
    if (cand[c] != cur) for (int k = 0; k < n_slices; k++) wr(marker(cand[c], (k + 1) * rows - 1), 0);
  }
  if (!cur) {
    int n = 0;
    out[n++] = 0u; out[n++] = 3u; out[n++] = (uint32_t)cand[0]; out[n++] = (uint32_t)cand[1];
    out[n++] = (CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT; out[n++] = fc0;
    return n;
  }
  /* t_det is the moment slice 0 was complete; the frame started ~one slice
   * earlier.  Report detect latency relative to the frame-counter sync. */
  t_det = t_sync;

  /* 3. chase the slices (slice 0 is already complete) */
  const uint32_t frmcnt_det = (CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT;
  uint32_t ready_us[16], pxp_us[16];
  int rc = 0;
  for (int k = 0; k < n_slices && rc == 0; k++) {
    volatile uint8_t* m = marker(cur, (k + 1) * rows - 1);
    const uint32_t tw = now_us();
    while (rd(m) != 0) {
      if (now_us() - tw > 120000u) { rc = -8; break; }
      taskYIELD();
    }
    if (rc) {
      /* diagnostics: ok=0, tag 2, detect latency, failing slice, CSI frame
       * counter at detect / now, how many slice markers are still poisoned,
       * which framebuffer index we chased, DMASA regs now */
      int n = 0;
      uint32_t still = 0;
      for (int j = 0; j < n_slices; j++) if (rd(marker(cur, (j + 1) * rows - 1)) == 0xFF) still++;
      for (int j = 0; j < n_slices; j++) wr(marker(cur, (j + 1) * rows - 1), 0);
      out[n++] = 0u; out[n++] = 2u; out[n++] = t_det - t0; out[n++] = (uint32_t)k;
      out[n++] = frmcnt_det; out[n++] = (CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT;
      out[n++] = still; out[n++] = (uint32_t)FramebufferPtrToIndex(cur);
      out[n++] = (uint32_t)CSI->DMASA_FB1; out[n++] = (uint32_t)CSI->DMASA_FB2;
      return n;
    }
    ready_us[k] = now_us() - t_det;
    const uint32_t tp = now_us();
    const uint8_t* src = cur + (uint32_t)k * rows * pitch;
    if (packed) {
      rc = sentai_pxp_pack420_drop(src, w / 2, rows, dst0 + (uint32_t)k * rows * (uint32_t)(w / 2) * 3u);
    } else {
      rc = sentai_pxp_xyuv_to_yuv420(src, w, rows, dst0 + (uint32_t)k * rows * (uint32_t)w,
                                     dst0 + (uint32_t)w * h + (uint32_t)(k * rows / 2) * (uint32_t)w);
    }
    pxp_us[k] = now_us() - tp;
  }
  for (int k = 0; k < n_slices; k++) wr(marker(cur, (k + 1) * rows - 1), 0);   /* restore */
  if (rc) return rc < -8 ? rc : -9 + (rc == -8 ? -1 : 0);
  const uint32_t t_eof = t_det + ready_us[n_slices - 1];
  const uint32_t t_done = now_us();

  /* 4. reference: the frame we chased must now come out of the queue */
  uint8_t* raw2 = nullptr;
  int idx2 = cam->GetRawFrame(&raw2);
  if (idx2 < 0 || !raw2) return -11;
  const int same = (raw2 == cur);
  int rc2 = packed ? sentai_pxp_pack420_drop(raw2, w / 2, h, dst1)
                   : sentai_pxp_xyuv_to_yuv420(raw2, w, h, dst1, dst1 + (uint32_t)w * h);
  cam->ReturnRawFrame(idx2);
  if (rc2) return -12;
  const int equal = (memcmp(dst0, dst1, (size_t)total) == 0);

  int n = 0;
  out[n++] = 1u; out[n++] = (uint32_t)n_slices; out[n++] = t_det - t0; out[n++] = t_eof - t_det;
  out[n++] = t_done - t_eof; out[n++] = (uint32_t)equal; out[n++] = (uint32_t)same; out[n++] = (uint32_t)rows;
  for (int k = 0; k < n_slices; k++) { out[n++] = ready_us[k]; out[n++] = pxp_us[k]; }
  return n;
}

// ===========================================================================
// EXP-s263 / W24-T15 step 2: chase producer for PrepTask.  Same mechanics as
// sentai_pxp_chase_test (CSI frame-counter sync, DMASA_FB1/FB2 candidates,
// padding-byte markers with D-cache maintenance) packaged as begin / wait /
// end so the OCRAM-ring producer can start repacking a frame while the CSI
// is still writing it, instead of after GetRawFrame() returns the complete
// frame.  Packed-YUV420 geometry only (byte 3 of every pixel pair is written
// as 0).  One chase at a time (static state, PrepTask only).
// ===========================================================================
namespace {
struct ChaseState { uint8_t* buf; uint32_t pitch; int rows; int nslices; int h; };
ChaseState s_chase = {nullptr, 0, 0, 0, 0};
inline int chase_last_row(const ChaseState& c, int k) { int r = (k + 1) * c.rows; return (r < c.h ? r : c.h) - 1; }
inline volatile uint8_t* chase_marker(uint8_t* buf, uint32_t pitch, int row) {
  return (volatile uint8_t*)(buf + (uint32_t)row * pitch + pitch - 1u);
}
inline uint8_t chase_rd(volatile uint8_t* p) {
  SCB_InvalidateDCache_by_Addr((uint32_t*)((uint32_t)p & ~31u), 32);
  return *p;
}
inline void chase_wr(volatile uint8_t* p, uint8_t v) {
  *p = v;
  SCB_CleanDCache_by_Addr((uint32_t*)((uint32_t)p & ~31u), 32);
}
}  // namespace
extern "C" {
volatile uint32_t g_sentai_chase_begin_fail = 0, g_sentai_chase_slice_fail = 0, g_sentai_chase_ok = 0;
}

// Returns 0 and the in-flight buffer; <0 on timeout.  `wait_sync` = wait for the
// next CSI frame boundary first (PrepTask calls it right after returning the
// previous frame, i.e. already inside the vertical blank: wait_sync = 0).
extern "C" __attribute__((section(".sdram_text")))
int sentai_cam_chase_begin(int rows_per_slice, int wait_sync, uint8_t** out_buf, uint32_t* t_sync_us) {
  const int w = (int)g_runtime_cam_w, h = (int)g_runtime_cam_h;
  if (!g_sentai_cam_packed420 || rows_per_slice <= 0) return -1;
  const uint32_t pitch = (uint32_t)(w / 2) * 4u;
  const int n = (h + rows_per_slice - 1) / rows_per_slice;   // last slice may be partial (960 = 7.5 x 128)
  auto last_row = [&](int k) { int r = (k + 1) * rows_per_slice; return (r < h ? r : h) - 1; };
  auto now_us = []() { return (uint32_t)vPortGetRunTimeCounterValue(); };
  uint32_t t0 = now_us();
  if (wait_sync) {
    const uint32_t fc0 = (CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT;
    uint32_t ts = 0;
    while (now_us() - t0 < 100000u) {
      if (((CSI->CR3 & CSI_CR3_FRMCNT_MASK) >> CSI_CR3_FRMCNT_SHIFT) != fc0) { ts = now_us(); break; }
      taskYIELD();
    }
    if (!ts) { g_sentai_chase_begin_fail++; return -2; }
    t0 = ts;
    while (now_us() - t0 < 150u) { }
  }
  uint8_t* cand[2] = { (uint8_t*)CSI->DMASA_FB1, (uint8_t*)CSI->DMASA_FB2 };
  const int ncand = (cand[0] == cand[1]) ? 1 : 2;
  for (int c = 0; c < ncand; c++) {
    if (FramebufferPtrToIndex(cand[c]) < 0) { g_sentai_chase_begin_fail++; return -3; }
    for (int k = 0; k < n; k++) chase_wr(chase_marker(cand[c], pitch, last_row(k)), 0xFF);
  }
  uint8_t* cur = nullptr;
  while (now_us() - t0 < 120000u) {
    for (int c = 0; c < ncand; c++) {
      if (chase_rd(chase_marker(cand[c], pitch, rows_per_slice - 1)) == 0) { cur = cand[c]; break; }
    }
    if (cur) break;
    taskYIELD();
  }
  for (int c = 0; c < ncand; c++) {
    if (cand[c] != cur) for (int k = 0; k < n; k++) chase_wr(chase_marker(cand[c], pitch, last_row(k)), 0);
  }
  if (!cur) { g_sentai_chase_begin_fail++; return -4; }
  s_chase.buf = cur; s_chase.pitch = pitch; s_chase.rows = rows_per_slice; s_chase.nslices = n; s_chase.h = h;
  if (out_buf) *out_buf = cur;
  if (t_sync_us) *t_sync_us = t0;
  return 0;
}
extern "C" __attribute__((section(".sdram_text")))
// Polling by necessity (embeded.md rule 11, case c): the event is "the CSI
// DMA has overwritten the marker of slice k" and the CSI has no interrupt
// for a row position.  Bounded by timeout_us.  The loop yields instead of
// sleeping because a slice lasts well under one tick; the cost is that the
// caller stays runnable for the whole frame, so chase mode (opt-in,
// sentai_pipeline_chase_prep_set) must be re-profiled before it becomes a
// default.  The same applies to the frame-counter wait in
// sentai_cam_chase_begin and to sentai_pxp_chase_test.
int sentai_cam_chase_wait_slice(int k, uint32_t timeout_us) {
  if (!s_chase.buf || k < 0 || k >= s_chase.nslices) return -1;
  volatile uint8_t* m = chase_marker(s_chase.buf, s_chase.pitch, chase_last_row(s_chase, k));
  const uint32_t tw = (uint32_t)vPortGetRunTimeCounterValue();
  while (chase_rd(m) != 0) {
    if ((uint32_t)vPortGetRunTimeCounterValue() - tw > timeout_us) { g_sentai_chase_slice_fail++; return -2; }
    taskYIELD();
  }
  return 0;
}
extern "C" void sentai_cam_chase_end(void) {
  if (s_chase.buf) {
    for (int k = 0; k < s_chase.nslices; k++) chase_wr(chase_marker(s_chase.buf, s_chase.pitch, chase_last_row(s_chase, k)), 0);
    g_sentai_chase_ok++;
  }
  s_chase.buf = nullptr;
}
extern "C" void sentai_cam_chase_stats(uint32_t* out3) {
  out3[0] = g_sentai_chase_ok; out3[1] = g_sentai_chase_begin_fail; out3[2] = g_sentai_chase_slice_fail;
}

// EXP-s260 option B capture mode: sensor "YUV420 for MIPI only" + CSI receiver
// at half width (2 B/px, see EXP-s259).  Set before camera.init(); the init
// path writes the sensor registers to the ACTIVE camera after the OV5640
// driver init.  PrepTask then uses sentai_pxp_pack420_drop() instead of the
// XYUV -> YUV420 repack.  Everything else still assumes XYUV: diagnostics only.
volatile int g_sentai_cam_packed420 = 0;
extern "C" int sentai_camera_set_csi_mode(uint32_t bus, uint32_t cr18_or, uint32_t cr20_or, uint32_t wdiv);
extern "C" int sentai_cam_set_packed420(int on) {
  sentai_sleep_wait_camera(5000u);
  const int want = on ? 1 : 0;
  if (g_cam_initialized) return (g_sentai_cam_packed420 == want) ? 0 : -2;
  g_sentai_cam_packed420 = want;
  return sentai_camera_set_csi_mode(24u, 0u, 0u, want ? 2u : 1u);
}
extern "C" int sentai_cam_get_packed420(void) { return g_sentai_cam_packed420; }

/* Build #980 — accept fps as the second arg to sentai.camera.init().
 * Backward-compatible: callers passing only `streaming` get the
 * previous behaviour (g_runtime_fps stays at its boot default = 30).
 * BOARD_InitCamera reads g_runtime_fps inside HandleEnableRequest,
 * so as long as we set it BEFORE cam->Enable() the OV5640 driver
 * picks up the new clock-config table entry on first init.
 *
 * Limitation (per memory/project_runtime_fps_switch_blocked.md):
 * a SECOND call with a different fps will wedge — CAMERA_RECEIVER_Init
 * is not re-entrant in this NXP HAL.  For a clean fps switch the
 * caller must reboot (sentai.sys.reset()) and call init() again
 * with the new fps.  This is still a strict win over rebuild +
 * reflash. */
/* Map (hflip, vflip) -> SetCameraRotation degrees code.
 *   (false,false) = no mirror, no flip   -> degrees=0
 *   (true,false)  = mirror only          -> degrees=90
 *   (true,true)   = mirror + flip        -> degrees=180
 *   (false,true)  = flip only            -> degrees=270
 * The OV5640 NXP init driver leaves H-mirror ON by default (so text
 * reads correctly when displayed); callers that want raw sensor
 * orientation must explicitly request hflip=0/vflip=0 here. */
static int sentai_flip_to_degrees(int hflip, int vflip) {
  if (hflip && !vflip) return 90;
  if (hflip && vflip)  return 180;
  if (!hflip && vflip) return 270;
  return 0;
}

extern volatile uint32_t g_cam_csi_queue_faults;  // libs/camera/camera_support.c
extern "C" uint32_t sentai_cam_csi_queue_faults(void) {
  return g_cam_csi_queue_faults;
}

static volatile int g_cam_last_streaming = 1;
static volatile int g_cam_last_hflip     = 0;
static volatile int g_cam_last_vflip     = 1;

extern "C" void sentai_cam_get_init_params(int* streaming, int* hflip, int* vflip) {
  if (streaming) *streaming = g_cam_last_streaming;
  if (hflip)     *hflip     = g_cam_last_hflip;
  if (vflip)     *vflip     = g_cam_last_vflip;
}

/* Full init entry point.  hflip/vflip override the OV5640 mirror/flip
 * registers (0x3820/0x3821 bits 1+2) post-SwitchCamera so both cameras
 * land in the same configured orientation.  -1 (default for both)
 * means "leave whatever the OV5640 init driver programmed", which is
 * H-mirror ON, V-flip OFF.  Pass 0/0 explicitly to clear both. */
extern "C" __attribute__((section(".sdram_text"))) int sentai_cam_init_full(
    int streaming, int fps, int hflip, int vflip) {
  sentai_sleep_wait_camera(5000u);
  /* Validate fps against the patched fsl_ov5640.c VGA table. */
  if (fps != 15 && fps != 30 && fps != 45 && fps != 60 && fps != 90 &&
      fps != 22 /* SXGA only: the 22.6 fps PLL-672 row (legacy 4 B/px capture) */) {
    return -10;
  }
  /* SXGA at a true 30 fps with the legacy XYUV8888 capture (4 B/px, 147 MB/s
   * of CSI writes) starves the SDRAM: the full pipeline hung the board (REPL
   * silent, no crash log; EXP-s260).  Only the packed YUV420 capture
   * (camera.packed420(1), 2 B/px) may run that row; legacy SXGA uses 22. */
  if (g_runtime_cam_w == 1280u && fps == 30 && !g_sentai_cam_packed420) return -12;
  if (g_cam_initialized) {
    /* Refuse second init at a different fps — it would wedge.
     * Caller must sentai.sys.reset() first. */
    if ((uint32_t)fps != g_runtime_fps) return -11;
    return 0;  /* already initialized at the same fps */
  }
  /* NASA/JPL fault containment: snapshot the previous runtime fps so
   * we can roll it back on a SetPower / Enable failure.  Without this
   * a failed init would leave g_runtime_fps mutated to the requested
   * value while g_cam_initialized stayed false — the next caller would
   * inherit a half-applied state with no recourse but reboot. */
  const uint32_t prev_fps = g_runtime_fps;
  g_runtime_fps = (uint32_t)fps;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  if (!cam->SetPower(true)) {
    g_runtime_fps = prev_fps;
    sentai_health_periph(PERIPH_CAM0, (cam->DetectedMask() & 1u) ? 1 : 0);
    sentai_health_periph(PERIPH_CAM1, (cam->DetectedMask() & 2u) ? 1 : 0);
    return -1;
  }
  auto mode = streaming ? coralmicro::CameraMode::kStreaming
                        : coralmicro::CameraMode::kTrigger;
  if (!cam->Enable(mode)) {
    /* Power was raised but Enable failed — bring power back down so
     * the OV5640 isn't left in an indeterminate streaming state, then
     * roll back the runtime fps. */
    (void)cam->SetPower(false);
    g_runtime_fps = prev_fps;
    sentai_health_periph(PERIPH_CAM0, (cam->DetectedMask() & 1u) ? 1 : 0);
    sentai_health_periph(PERIPH_CAM1, (cam->DetectedMask() & 2u) ? 1 : 0);
    return -2;
  }
  g_cam_initialized = true;
  g_cam_last_streaming = streaming ? 1 : 0;
  g_cam_last_hflip = hflip;
  g_cam_last_vflip = vflip;
  {
    const uint8_t dm = cam->DetectedMask();
    // Apply optional orientation override only on detected sensors; end with
    // the MUX on cam0 when present, or cam1 in degraded single-camera mode.
    if (dm & 2u) {
      cam->SwitchCamera(coralmicro::SwitchCameraId::kCameraBack);
      g_cam_current_id = 1;
      if (hflip >= 0 && vflip >= 0) {
        int deg = sentai_flip_to_degrees(hflip, vflip);
        (void)cam->SetCameraRotation(1, deg);   /* best-effort; logs on failure */
      }
    }
    if (dm & 1u) {
      cam->SwitchCamera(coralmicro::SwitchCameraId::kCameraFront);
      g_cam_current_id = 0;
      if (hflip >= 0 && vflip >= 0) {
        int deg = sentai_flip_to_degrees(hflip, vflip);
        (void)cam->SetCameraRotation(0, deg);
      }
    }
    sentai_health_periph(PERIPH_CAM0, (dm & 1u) ? 1 : 0);
    sentai_health_periph(PERIPH_CAM1, (dm & 2u) ? 1 : 0);
  }
  if (g_sentai_cam_packed420) {
    /* EXP-s260 option B: switch the ACTIVE sensor (cam 0) to "YUV420 for
     * MIPI only" (0x4300=0x5F).  The SXGA rows also need the DVP PCLK
     * divider forced to manual /1 (0x460C bit1 + 0x3824), otherwise the
     * bytes arrive scrambled (EXP-s259).  VGA rows already run 0x22/0x02. */
    bool ok = cam->WriteToCam(0, 0x4300, 0x5F);
    if (g_runtime_cam_w == 1280u) {
      ok &= cam->WriteToCam(0, 0x460C, 0x22);
      ok &= cam->WriteToCam(0, 0x3824, 0x01);
    }
    printf("[cam] packed420 capture: sensor format 0x5F%s -> %s\r\n",
           g_runtime_cam_w == 1280u ? " + PCLK div manual/1" : "", ok ? "ok" : "I2C FAIL");
    vTaskDelay(pdMS_TO_TICKS(80));   /* two frames for the format to settle */
  }
  // EXP-s251 proposal A: bring the two sensors in phase so ratio(a,b)
  // alternation is clean at the full sensor rate.  Typically 2-3 s, bounded
  // (worst case ~20 s, see sentai_cam_genlock); failure is logged
  // (SERR_CAM_GENLOCK_FAIL) and leaves the conservative drain/dirty defaults
  // in place.  Measurement only (no standby restart) at init: the restart
  // path is available via sentai.camera.genlock(1).  Streaming mode only.
  if (streaming && cam->DetectedMask() == 0x3) {
    sentai_cam_genlock_on_init();
  }
  // W24-T22: per-module colour register sets from the user partition.
  if (streaming) sentai_cam_apply_module_regs();
  return 0;
}

/* Backward-compat: no orientation override, leave OV5640 defaults. */
extern "C" int sentai_cam_init_fps(int streaming, int fps) {
  return sentai_cam_init_full(streaming, fps, -1, -1);
}

/* Existing entry point — preserved for any caller that doesn't
 * want to pick fps explicitly.  Uses the runtime default (30 unless
 * overridden by a prior init_fps call before stop). */
extern "C" int sentai_cam_init(int streaming) {
  return sentai_cam_init_fps(streaming, (int)g_runtime_fps);
}

extern "C" volatile int g_cam_flip_armed_id;

extern "C" int sentai_cam_stop(void) {
  if (sentai_detection_is_running()) {
    return -10;  // pipeline owns CSI/camera; stop detection pipeline first
  }
  // Disarm ratio scheduler and any pending/armed deferred MUX flip under
  // critical section so no stale GPT1 OF2 flip fires during or after stop.
  taskENTER_CRITICAL();
  g_cam_ratio_packed = 0u;
  g_cam_pending_mux_id = -1;
  g_cam_flip_armed_id = -1;
  GPT1->IR &= ~GPT_IR_OF2IE_MASK;
  GPT1->SR = GPT_SR_OF2_MASK;
  taskEXIT_CRITICAL();

  auto* cam = coralmicro::CameraTask::GetSingleton();
  cam->Disable();
  cam->SetPower(false);
  g_cam_initialized = false;

  // Re-clear after Disable() in case CSI ISR ran right before Disable().
  taskENTER_CRITICAL();
  g_cam_pending_mux_id = -1;
  g_cam_flip_armed_id = -1;
  GPT1->IR &= ~GPT_IR_OF2IE_MASK;
  GPT1->SR = GPT_SR_OF2_MASK;
  taskEXIT_CRITICAL();
  return 0;
}

/* Board rev 2026-10 bring-up: the camera LDO rails (PMIC LDO1..4 =
 * VDD_1V8/2V8 for CAM1 and CAM2) are not switched by the camera driver
 * (its PMIC sequence is compiled out, "PMIC is not working well").  On
 * the new board the CAM1 I2C isolation switch (U9) is enabled BY the
 * VDD_1V8_CAM1 rail, so without it camera 1 NAKs on LPI2C1.  REPL knob:
 * sentai.camera.power_rails(1).  2V8 first, then 1V8 (OV5640 sequence). */
extern "C" int sentai_cam_rails_set(int on) {
  auto* pmic = coralmicro::PmicTask::GetSingleton();
  using coralmicro::PmicRail;
  if (on) {
    pmic->SetRailState(PmicRail::kCam1_2V8, true);
    pmic->SetRailState(PmicRail::kCam2_2V8, true);
    vTaskDelay(pdMS_TO_TICKS(20));
    pmic->SetRailState(PmicRail::kCam1_1V8, true);
    pmic->SetRailState(PmicRail::kCam2_1V8, true);
  } else {
    pmic->SetRailState(PmicRail::kCam1_1V8, false);
    pmic->SetRailState(PmicRail::kCam2_1V8, false);
    vTaskDelay(pdMS_TO_TICKS(20));
    pmic->SetRailState(PmicRail::kCam1_2V8, false);
    pmic->SetRailState(PmicRail::kCam2_2V8, false);
  }
  vTaskDelay(pdMS_TO_TICKS(50));  // rail + isolation-switch settle
  return 0;
}

// Try to get a raw frame with recovery.
// Drains stale buffered frames first so the caller always gets the LATEST frame.
// NOTE: TryGetRawFrame is NOT truly non-blocking — inside the camera task,
// HandleFrameRequest polls GetFullBuffer up to 40×100ms = 4 seconds.
// So each call either succeeds quickly (~1ms) or blocks up to 4s.
// We try ONCE per attempt, then do recovery if it fails.
static int sentai_cam_get_raw_with_recovery(uint8_t** raw_out, int* cam_out) {
  if (cam_out) *cam_out = -1;
  if (sentai_virtual_camera_active()) {
    int idx = sentai_virtual_camera_grab_xrgb_cam(raw_out, cam_out);
    if (idx >= 0) {
      return idx;
    }
  }

  auto* cam = coralmicro::CameraTask::GetSingleton();
  const int kMaxRecoveries = 2;

  // After a camera switch, we need >= 2 fresh ISR frames from the new
  // camera before the image is guaranteed clean (the first frame after MUX
  // flip may be mixed, the second is fully captured by the new sensor).
  // g_cam_switch_seq is written by HandleSwitchCameraRequest in camera.cc
  // atomically with the GpioSet() that flips the mux, so
  // (g_camera_frame_seq - g_cam_switch_seq >= 2) reliably counts only
  // post-flip frames.  Previously the snapshot lived in this file, taken
  // *before* the MUX-flip request was dispatched through the CameraTask
  // queue — a 1–10 ms window during which ISR ticks were counted as
  // post-flip.  That race produced the 65 ms cam1-vs-cam0 asymmetry
  // documented in paper/cam_switch.md before this fix.
  if (g_cam_switch_pending) {
    g_cam_switch_pending = false;
    uint32_t seq_at_switch = g_cam_switch_seq;  // snapshot (usually 0)
    uint32_t seq_now = g_camera_frame_seq;
    uint32_t elapsed = seq_now - seq_at_switch;

    // Snapshot the runtime threshold ONCE per entry: the caller might
    // legitimately change it mid-run (A/B experiments), but each
    // decision in this function must use a single consistent value.
    uint32_t threshold = g_cam_switch_drain_threshold;
    // 2026-04-25: threshold==0 now allowed → always fast path
    if (threshold > 10) threshold = 10;

    if (elapsed >= threshold) {
      // Fast path: enough ISR frames have already arrived since MUX
      // flip.  Drain stale queued buffers and keep the latest — no
      // blocking.  No log: the fast path is the common case and would
      // spam CDC-ACM during any sustained switching loop.
      // Fall through to normal drain-and-keep-last below.
    } else {
      // Slow path: switch was very recent, not enough frames yet.
      // Drain whatever is queued (stale/mixed), then block for fresh.
      int drained = 0;
      for (int i = 0; i < DEMO_CAMERA_BUFFER_COUNT; ++i) {
        uint8_t* tmp = nullptr;
        int idx = cam->TryGetRawFrame(&tmp);
        if (idx < 0 || !tmp) break;
        cam->ReturnRawFrame(idx);
        drained++;
      }
      // kDrainWaitMaxIters = 300 iterations × 1 ms = 300 ms ceiling.
      // Rationale (embeded.md §A7 bounded behaviour): even if CSI
      // stops firing ISRs entirely, the task wakes up every ~33 ms
      // (worst case) so 300 ms > 9 frame intervals at 30 fps — enough
      // margin that a real frame arrives, but low enough that a
      // genuine driver fault falls through to the recovery path in
      // sub-second time.  Hitting this ceiling increments
      // g_cam_drain_timeout_count.
      const int kDrainWaitMaxIters = 300;
      int wait_iters = 0;
      while ((g_camera_frame_seq - seq_at_switch) < threshold
             && wait_iters < kDrainWaitMaxIters) {
        vTaskDelay(pdMS_TO_TICKS(1));
        wait_iters++;
      }
      if (wait_iters >= kDrainWaitMaxIters) {
        g_cam_drain_timeout_count++;
        SERR_LOG(SERR_CAM_DRAIN_TIMEOUT, (uint32_t)wait_iters);
      }
      // Grab one fresh frame (blocking, up to 4 s worst case per
      // cam->GetRawFrame's internal poll; acceptable since we reach
      // here only on the slow path right after a switch).
      uint8_t* frame = nullptr;
      int idx = cam->GetRawFrame(&frame);
      if (idx >= 0 && frame) {
        // Build #953 — slow-path dirty check.  Was missing before:
        // a buffer dequeued via the slow blocking grab could carry
        // a mid-frame-mix from a recent flip, get returned to the
        // caller without skipping.  Now we drop and fall through.
        extern volatile uint8_t g_cam_buf_dirty[];
        extern volatile uint32_t g_cam_buf_dirty_skips;
        if (g_cam_buf_dirty[idx]) {
          g_cam_buf_dirty[idx] = 0u;
          g_cam_buf_dirty_skips++;
          cam->ReturnRawFrame(idx);
          // Fall through to recovery loop below.
        } else {
          if (cam_out) *cam_out = (int)g_cam_buf_id_task[idx];
          *raw_out = frame;
          return idx;
        }
      }
      // Fresh frame failed (or was dirty) — fall through to recovery.
    }
  }

  int stale_skips_here = 0;
  for (int recovery = 0; recovery <= kMaxRecoveries; ++recovery) {
    // Drain the FIFO queue non-blockingly and keep only the most recent frame.
    // TryGetRawFrame is now truly non-blocking (single GetFullBuffer probe, no
    // 4-second poll), so the drain loop takes microseconds.  With N DMA
    // buffers the loop tops out at N-1 iterations.  We never wait here — the
    // caller decides whether to bounded-wait for a fresh frame below.
    uint8_t* kept_frame = nullptr;
    int kept_idx = -1;
    int drained = 0;
    static_assert(DEMO_CAMERA_BUFFER_COUNT <= 8, "stale-skip bound assumes a small pool");
    for (int i = 0; i < DEMO_CAMERA_BUFFER_COUNT - 1; ++i) {
      uint8_t* tmp = nullptr;
      int idx = cam->TryGetRawFrame(&tmp);
      if (idx < 0 || !tmp) break;  // queue empty — stop draining
      if (kept_idx >= 0) cam->ReturnRawFrame(kept_idx);
      kept_idx = idx;
      kept_frame = tmp;
      drained++;
    }

    if (kept_idx >= 0) {
      // Snapshot the AUTHORITATIVE task-context tag (build #886+).
      // CameraTask::HandleFrameRequest tagged g_cam_buf_id_task[kept_idx]
      // when it dequeued this buffer — guaranteed (idx, source) pair.
      // The legacy ISR-side g_cam_buf_id[] is shuffled by multiple
      // FB-done IRQs per sensor frame (re-arm path generates extras,
      // active_cam stale by one IRQ).
      //
      // Build #911 fix: actually consult g_cam_buf_id_task[] — earlier
      // builds had this comment but still read g_cam_buf_id[], which
      // gave ~90% pattern↔tag match at alt 3:1.  Single replacement
      // here lifts that to ~100% (verified by diag/_t_pattern_31.py
      // PHASE B).
      // Build #942 — skip dirty buffers (mid-frame mix from MUX
      // flip).  Bit is set by CSI ISR at FB-done after the flip;
      // we consume-and-clear via a single store; ReturnRawFrame
      // recycles the buffer and the for(recovery) loop iterates
      // (bounded by kMaxRecoveries+1).  NASA §1: explicit FSM-style
      // skip; §11: single-writer (ISR) / single-clearer (here).
      {
        extern volatile uint8_t g_cam_buf_dirty[];
        extern volatile uint32_t g_cam_buf_dirty_skips;
        if (g_cam_buf_dirty[kept_idx]) {
          g_cam_buf_dirty[kept_idx] = 0u;
          g_cam_buf_dirty_skips++;
          cam->ReturnRawFrame(kept_idx);
          continue;
        }
      }
      // EXP-s251 proposal C: a buffer that sat in the queue while nobody
      // consumed is OLD (measured 0.5-1 s after an idle second: three full
      // buffers wait in the queue while the CSI overwrites the fourth).
      // Drop anything older than two frame periods and let the blocking
      // grab below return a fresh one.  ts == 0 means never queued through
      // the frame-complete hook (e.g. before the first frame): no opinion.
      {
        extern volatile uint32_t g_cam_buf_ts_us[];
        uint32_t ts = (kept_idx < (int)DEMO_CAMERA_BUFFER_COUNT) ? g_cam_buf_ts_us[kept_idx] : 0u;
        if (ts != 0u) {
          uint32_t age_us = GPT1->CNT - ts;
          uint32_t fps = g_runtime_fps ? g_runtime_fps : 30u;
          uint32_t stale_us = 2000000u / fps;
          if (age_us > stale_us && stale_skips_here < DEMO_CAMERA_BUFFER_COUNT) {
            // Bounded by the pool size and does not consume the recovery
            // budget: a stale buffer is not a CSI failure.
            sentai_cam_note_stale_skip();
            stale_skips_here++;
            cam->ReturnRawFrame(kept_idx);
            --recovery;
            continue;
          }
        }
      }
      if (cam_out) *cam_out = (int)g_cam_buf_id_task[kept_idx];  // build #911 baseline
      *raw_out = kept_frame;
      return kept_idx;
    }

    // Queue is empty right now.  Bounded blocking grab so PrepTask can
    // make forward progress — at 30 fps the next frame arrives in ≤ 33
    // ms, well within the 4-second internal poll ceiling of
    // cam->GetRawFrame.  If that fails, fall through to the toggle-
    // to-recover path below.
    uint8_t* frame = nullptr;
    int idx = cam->GetRawFrame(&frame);
    if (idx >= 0 && frame) {
      // Build #953 — blocking-path dirty check (was missing).
      extern volatile uint8_t g_cam_buf_dirty[];
      extern volatile uint32_t g_cam_buf_dirty_skips;
      if (g_cam_buf_dirty[idx]) {
        g_cam_buf_dirty[idx] = 0u;
        g_cam_buf_dirty_skips++;
        cam->ReturnRawFrame(idx);
        continue;
      }
      if (cam_out) *cam_out = (int)g_cam_buf_id_task[idx];  // build #911 baseline
      *raw_out = frame;
      return idx;
    }

    // No frames at all — try toggling camera to kick CSI/MIPI.
    if (recovery < kMaxRecoveries) {
      g_cam_grab_retry_count++;
      SERR_LOG(SERR_CAM_GRAB_RETRY, (uint32_t)recovery);
      const int orig_cam = g_cam_current_id;
      const int other = (orig_cam == 0) ? 1 : 0;
      cam->SwitchCamera(other == 0 ? coralmicro::SwitchCameraId::kCameraFront
                                   : coralmicro::SwitchCameraId::kCameraBack);
      vTaskDelay(pdMS_TO_TICKS(100));
      cam->SwitchCamera(orig_cam == 0 ? coralmicro::SwitchCameraId::kCameraFront
                                      : coralmicro::SwitchCameraId::kCameraBack);
      vTaskDelay(pdMS_TO_TICKS(100));
    }
  }

  // All recoveries exhausted.  Fatal from the caller's perspective but
  // bounded (we return an error, not hang).
  g_cam_grab_fatal_count++;
  SERR_LOG(SERR_CAM_GRAB_FAIL, (uint32_t)g_cam_current_id);
  *raw_out = nullptr;
  return -2;
}

// Switch between front and back cameras. id: 0=front, 1=back.
//
// Glitch-free switching is implemented by arming `g_cam_pending_mux_id`
// and letting the CSI EOF ISR (libs/camera/camera_support.c) perform
// the actual GPIO flip the next time a DMA buffer completes.  That
// window is the MIPI VBLANK interval — both sensors are between frame
// transmissions — so the switch never lands mid-buffer and the
// following frame is guaranteed to be 100 % from the new sensor.
//
// Bounded behaviour (embeded.md §B):
//   - Arm is non-blocking from the caller's perspective.
//   - We then poll for ISR consumption using DELTA-based deadline
//     arithmetic (survives TickType_t wrap at 49.7 d uptime).
//   - Timeout = 3 × frame interval at 30 fps (100 ms) + 50 ms margin
//     for jitter = 150 ms.  Source: embeded.md §A7 (bounded behaviour
//     must be measurable and traceable).
//   - If the arm has not been consumed by then, the CSI is either not
//     firing EOF (driver stuck) or we missed a frame cycle — we fall
//     back to the legacy synchronous path which flips the GPIO in task
//     context.  This path re-introduces the mid-buffer seam; the
//     operator sees both a log line (when verbose is on) and a
//     persistent `g_cam_switch_fallback_count` increment.
//
// Ownership (embeded.md §E):
//   - `g_cam_current_id`:   WRITTEN BY ISR on nominal path, written by
//                           this function only on the fallback path.
//                           Readers must assume either writer.
//   - `g_cam_switch_seq`:   Written by ISR (VBLANK flip) or by
//                           HandleSwitchCameraRequest (sync fallback).
//   - `g_cam_switch_pending`: set by the writer that actually flipped
//                             the GPIO, cleared by the drain path.
//   - `sentai_tracker_set_active_camera`: called AFTER the MUX flip
//                                         has actually happened so
//                                         tracker state follows
//                                         hardware reality.
extern "C" int sentai_cam_switch(int id) {
  if (!g_cam_initialized) return -1;
  if (id != 0 && id != 1) return -2;
  if (id == g_cam_current_id && !g_cam_switch_pending) return 0;

  const TickType_t ts0 = xTaskGetTickCount();

  /* Arm-budget covers worst-case sensor-period × 3 + 50 ms jitter.
   * 250 ms is safe across the entire validated runtime fps range
   * {15, 30, 45, 60, 90} — VGA15 worst case is 200 ms (3 × 66.7),
   * VGA60 fits comfortably (100 ms).  Was 150 ms literal keyed on
   * the unwritten DEMO_CAMERA_FRAME_RATE == 30 assumption — fixed
   * during the build #98x runtime-fps audit.  A constant ceiling
   * is preferred over runtime division to keep this hot REPL path
   * branch-free and ITCM-friendly. */
  const TickType_t kArmTimeoutTicks = pdMS_TO_TICKS(250);

  // Arm the ISR.
  g_cam_pending_mux_id = id;

  // Bounded wait, DELTA-subtraction (A3): `now - ts0` is the same 32-bit
  // unsigned subtraction regardless of any tick-counter wrap, whereas
  // `now < deadline` fails if the deadline straddles 0.  vTaskDelay(1)
  // grants other tasks the rest of the current tick slice.
  while (g_cam_pending_mux_id >= 0 &&
         (xTaskGetTickCount() - ts0) < kArmTimeoutTicks) {
    vTaskDelay(pdMS_TO_TICKS(1));
  }

  if (g_cam_pending_mux_id >= 0) {
    // ----- Fallback: ISR did not consume the arm within the budget ---
    // Disarm first so a late ISR does not double-flip, then do the
    // synchronous flip through CameraTask.  Snapshot of
    // g_cam_switch_seq is taken inside HandleSwitchCameraRequest
    // (libs/camera/camera.cc) which runs to completion before
    // cam->SwitchCamera returns (SendRequest blocks on its semaphore).
    g_cam_pending_mux_id = -1;
    g_cam_switch_fallback_count++;  // persistent breadcrumb (embeded.md §F)

    auto* cam = coralmicro::CameraTask::GetSingleton();
    if (id == 0) {
      cam->SwitchCamera(coralmicro::SwitchCameraId::kCameraFront);
    } else {
      cam->SwitchCamera(coralmicro::SwitchCameraId::kCameraBack);
    }
    g_cam_switch_pending = true;
    g_cam_current_id = id;                          // sync path sole writer
    sentai_tracker_set_active_camera(id);           // A5: after actual flip
    if (sentai_verbose_get()) {                     // B4: gate on verbose flag
      SERR_LOG(SERR_CAM_SWITCH_FALLBACK, (uint32_t)id);
    }
    return 0;
  }

  // ----- Nominal path: ISR already consumed the arm.  ---------------
  // g_cam_current_id, g_cam_switch_seq, g_cam_switch_pending were all
  // written by the ISR in VBLANK context — no need to touch them here
  // (A4: removed the redundant task-side write).
  g_cam_switch_ok_eof_count++;
  sentai_tracker_set_active_camera(id);             // A5: after actual flip
  if (sentai_verbose_get()) {                       // B4: gate on verbose flag
    SERR_LOG(SERR_CAM_SWITCH_EOF, (uint32_t)id);
  }
  return 0;
}

// Rotate camera image. cam_id: 0=front, 1=back. degrees: 0, 90, 180, 270.
extern "C" int sentai_cam_rotate(int cam_id, int degrees) {
  if (!g_cam_initialized) return -1;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  bool ok = cam->SetCameraRotation(cam_id, degrees);
  return ok ? 0 : -2;
}

// SOURCE geometry of the frame buffers (W24-T20): what every reader of a raw
// frame must use as width / height.  Until build 1760 this returned the
// set_resolution() output size, which several paths used as the source pitch.
extern "C" int sentai_cam_get_width(void)  { return cam_src_w(); }
extern "C" int sentai_cam_get_height(void) { return cam_src_h(); }

// OUTPUT size chosen with camera.set_resolution() (defaults to the sensor
// geometry; camera.jpeg() / save_jpeg() / resolution() use it).
extern "C" int sentai_cam_get_out_width(void) {
  if (sentai_virtual_camera_active()) return sentai_virtual_camera_width();
  return g_cam_width;
}

extern "C" int sentai_cam_get_out_height(void) {
  if (sentai_virtual_camera_active()) return sentai_virtual_camera_height();
  return g_cam_height;
}

extern "C" uint32_t sentai_cam_get_frame_seq(void) {
  if (sentai_virtual_camera_active()) return sentai_virtual_camera_seq();
  return g_camera_frame_seq;
}

extern "C" uint32_t sentai_cam_get_sensor_frames(void) {
  return g_camera_sensor_frames;
}

// camera.native_res(): the sensor geometry selected with set_hw() (640x480 or
// 1280x960), not the compile-time CameraTask::kWidth/kHeight (W24-T20).
extern "C" int sentai_cam_get_native_width(void)  { return cam_src_w(); }
extern "C" int sentai_cam_get_native_height(void) { return cam_src_h(); }
