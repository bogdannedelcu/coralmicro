// Dual-camera genlock, phase monitor, CamAutotuneTask, and OV5640 ISP /
// per-module SCCB register sets.
// Extracted from sentai_runtime.cc (WBS-s289).

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "libs/base/fx_user_fs.h"
#include "libs/camera/camera.h"
#include "libs/camera/camera_support.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"

#include "sentai_error.h"
#include "sentai_runtime_internal.h"

// =====================================================================
// Dual-camera genlock (EXP-s251, OP-S10-W23-T9) -- C implementation.
//
// Facts (s251): both OV5640s share one 24 MHz XCLK, so their frame phase is
// fixed for the session; it is set by the order in which the sensors are
// started (one SCCB write apart ~ +411 us with cam0 first).  A MUX flip at
// FB-done of the old sensor is clean only if the new sensor's frame start
// lies inside the old one's vertical blanking (VTS - 2*480 lines ~ 24 lines
// ~ 543 us at VGA45); margins are VBLANK -/+ phi, so the optimum is phi = 0.
// Writing TIMING_VTS + d to one sensor for a single frame delays it by
// exactly d lines.  With phi within +/- 60 us, ratio(1,1) runs at the full
// sensor rate with drain=0 / dirty=0 and 0 mislabelled frames (iter6).
//
// Phase measurement uses the FB-done log written by the CSI frame-complete
// hook: at ratio(1,1) the interval of the first frame after a flip TO cam1
// is T + phi and after a flip TO cam0 it is T - phi (reduced mod T when the
// CSI had to wait a frame).  The hook only runs when the driver queues a
// frame, so the measurement loop DEQUEUES while it measures.
//
// Everything here is task context (REPL / init), bounded (<= 3 corrections,
// <= 4 s per measurement), no heap, no ISR changes.
// =====================================================================

static volatile int32_t  g_cam_phase_us        = 0;   // last measured phi (cam1 - cam0), us
static volatile uint32_t g_cam_phase_valid     = 0;
static volatile uint32_t g_cam_genlock_ok      = 0;
static volatile uint32_t g_cam_genlock_steps   = 0;
static volatile uint32_t g_cam_stale_skips     = 0;   // proposal C: old queued frames dropped
static volatile uint32_t g_cam_phase_drift_cnt = 0;   // proposal D: excursions reported
static volatile uint32_t g_cam_phase_drifting  = 0;
static volatile uint32_t g_cam_genlock_busy    = 0;   // monitor must not judge the genlock's own alternation
// Run the genlock automatically at camera.init()?  Default OFF (2026-10-31):
// the measurement alternates the MUX at the as-found phase (~+400 us, cam0
// margin ~130 us) and 2 of 10 cold boots ended with the CSI input wedged
// (audit F16: FRMCNT frozen, CSI2RX SoT/ECC errors, only a SoC reset
// recovers).  Until the flip-free phase measurement (STROBE pads, W23-T10)
// exists, the operator enables it per mission: sentai.camera.genlock_auto(1).
// 0 = nothing at init; 1 (default) = safe-start fullrate (parallel SCCB starts
// sensors ~-8 us apart; arms dirty-skip protection until background phase
// monitor confirms |phi| < clear_us and auto-promotes to 1:1 fullrate);
// 2 = pre-trim + upfront measured genlock verify (+2.1 s blocking).
static volatile uint32_t g_cam_genlock_auto    = 1;   // operator strategy 2026-12-04: fast init, zero corrupt frames, adapt on the fly
// On-the-fly closed loop (operator goal 2026-10-31: "self-calibrate while
// running, no initial calibration").  The watchdog phase monitor derives
// phi from the production flips; two consecutive excursions wake the
// cam_tune task, which applies one blind frame-synchronised VTS trim to the
// leading sensor, rate-limited.  While drifting, the dirty-skip protection
// is re-armed so mixed frames cannot reach a consumer.
static volatile uint32_t g_cam_autotune_enabled = 1;
static volatile uint32_t g_cam_autotune_trims   = 0;
static volatile uint32_t g_cam_pretrim_lines    = 0;   // lines applied by the init pre-trim (0 = none)
static volatile uint32_t g_cam_fullrate         = 0;   // drain=0/dirty=0 regime armed by pretrim/genlock
static volatile int32_t  g_cam_autotune_req_phi = 0;
static volatile uint32_t g_cam_phase_T_us       = 22288;  // last measured sensor period
static volatile uint32_t g_cam_phase_excursions = 0;
static TaskHandle_t      s_cam_autotune_task    = nullptr;
static constexpr uint32_t kAutotuneMinGapMs     = 10000;
// As-found phase after camera.init(): CameraTask::Write() now drives LPI2C1
// and LPI2C6 concurrently, so 0x3008=0x02 hits both OV5640 sensors within a
// few microseconds (measured -6 us on 58eb build #1851; was ~410 us serial).
static constexpr uint32_t kSccbStartGapUs       = 0;
static constexpr int32_t  kGenlockTolUs       = 60;
static constexpr uint32_t kGenlockMaxSteps    = 3;
static constexpr uint32_t kGenlockMaxLines    = 200;  // one correction < 1/4 frame
// Drift thresholds are derived at runtime from the sensor geometry:
// VBLANK_us = (VTS - 960 active rows) * T / VTS, warn at VBLANK/4, clear at
// VBLANK/8 (543 us -> 135/67 at VGA45; 814 -> 203/101 at VGA30; 407 ->
// 101/50 at VGA60; EXP-s289, was VBLANK/2 and /4).  T = measured period when available, else 1e6/fps.
static volatile uint32_t g_cam_vts_lines = 984;   // last TIMING_VTS read from a sensor
static constexpr uint32_t kActiveRows      = 960; // 2x480 binned rows at VGA
static constexpr uint32_t kDefaultBlankRows = 24;
// Nominal sensor period from the fps key (SXGA key 22 = 22.6 fps real, 2.7 % off:
// fine for a plausibility window).  The measured period is only trusted within
// +-25 % of it (W24-T19 follow-up, 2026-11-02): the old check compared a fresh
// measurement with the PREVIOUS estimate (boot default 22288 us = VGA45) and
// halved anything above 1.5x of it, so the first SXGA30 measurement (33.4 ms,
// 2 us above 1.5 x 22288) folded to 16.7 ms and stayed there, every VTS trim was
// computed for half the real period, genlock reported "not converged" (0x0A0D
// val 40) and the drift monitor fell back to pair-granularity alternation
// (ratio_unit 2 -> tags 1001, EXP-s266 iter7).  VGA30 passed by 2 us of margin.
static uint32_t cam_nominal_period_us(void) {
  return g_runtime_fps ? 1000000u / g_runtime_fps : 22222u;
}
static uint32_t cam_period_us(void) {
  const uint32_t Tn = cam_nominal_period_us();
  uint32_t T = g_cam_phase_T_us;
  if (T < Tn - Tn / 4u || T > Tn + Tn / 4u) T = Tn;
  return T;
}
extern "C" uint32_t sentai_cam_vblank_us(void) {
  uint32_t vts = g_cam_vts_lines ? g_cam_vts_lines : 984u;
  uint32_t blank = (vts > kActiveRows) ? (vts - kActiveRows) : kDefaultBlankRows;
  return (blank * cam_period_us()) / vts;
}

// MUX flip delay after the frame interrupt (EXP-s289, 2026-12-07).  The flip must come after the OTHER sensor
// has sent its last line (it ends |phase| after this one) and before that sensor's next frame start (VBLANK
// after its end).  A fixed 40 us was inside that window only for |phase| < 40 us: in flight the phase sat at
// 53-70 us and the camera labels changed places for minutes; on the ground a phase of +120 / -110 us made
// three frames in four carry the wrong label (cam_oracle_mission.py, sensor test patterns).  The middle of the
// blanking leaves VBLANK/2 - |phase| of margin on both sides for every |phase| the drift monitor accepts
// (warn at VBLANK/2), and follows the frame rate: 271 us at VGA45, 407 at VGA30, 203 at VGA60.
// Applied at camera init and at every phase note; sentai.camera.flip_delay_us(x) overrides until next init.
static volatile uint32_t g_cam_flip_delay_manual = 0u;
static void cam_flip_delay_apply(void) {
  if (g_cam_flip_delay_manual) return;
  uint32_t d = sentai_cam_vblank_us() / 2u;
  d = (d > 44u) ? d - 4u : 40u;                    // the pin moves ~4 us after the compare (GPT1 interrupt entry)                            // never earlier than the measured-safe Frame-End margin (EXP-s251)
  g_cam_flip_delay_us = d;
}

static int32_t cam_median_i32(int32_t* v, int n) {
  // insertion sort, n <= 64
  for (int i = 1; i < n; ++i) {
    int32_t x = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; --j; }
    v[j + 1] = x;
  }
  return v[n / 2];
}

// phi from the last 64 FB-done events.  0 = ok, -1 = not enough data,
// -2 = no flips in the window, -3 = inconsistent (cam1/cam0 estimates differ).
extern "C" int sentai_cam_phase_from_log(int32_t* phi_us, uint32_t* T_us) {
  uint32_t ts[64]; uint8_t idx[64]; uint8_t cam[64]; uint16_t seq[64];
  // NOTE: also records T for the autotune task (single 32-bit store).
  int n = sentai_cam_frame_log(64, ts, idx, cam, seq);
  if (n < 16) return -1;
  int32_t steady[64], to1[64], to0[64];
  int ns = 0, n1 = 0, n0 = 0;
  for (int k = 1; k < n; ++k) {
    uint32_t dt = ts[k] - ts[k - 1];           // unsigned wrap-safe
    if (dt > 200000u) continue;                // gap: log not continuous
    if (cam[k] != cam[k - 1]) {
      if (cam[k] == 1) { if (n1 < 64) to1[n1++] = (int32_t)dt; }
      else             { if (n0 < 64) to0[n0++] = (int32_t)dt; }
    } else if (ns < 64) {
      steady[ns++] = (int32_t)dt;
    }
  }
  if (n1 < 2 && n0 < 2) return -2;
  // Period estimate.  Per-frame alternation (ratio_unit 1): every interval is
  // a flip interval, but two consecutive ones sum to (T + phi) + (T - phi) =
  // 2T exactly, so flip pairs give T regardless of phi.  Pair-granularity
  // alternation (ratio_unit 2) has no 0-1-0 triples, so fall back to the
  // same-camera intervals (= T there).  The pairs estimate is tried FIRST:
  // in the per-frame regime a consumer that blocks for > T (JPEG encode,
  // EXP-s256) leaves same-camera entries 2T apart in the log, and judging
  // the regime by their count made T = 2T_real and phi = T_real - 4 us, a
  // spurious PHASE_DRIFT (build 1693 run log).
  int32_t T = 0;
  {
    int32_t pairs[64]; int np = 0;
    for (int k = 2; k < n && np < 64; ++k) {
      uint32_t d1 = ts[k - 1] - ts[k - 2], d2 = ts[k] - ts[k - 1];
      if (d1 > 200000u || d2 > 200000u) continue;
      if (cam[k] == cam[k - 1] || cam[k - 1] == cam[k - 2]) continue;
      pairs[np++] = (int32_t)((d1 + d2) / 2u);
    }
    if (np >= 4)       T = cam_median_i32(pairs, np);
    else if (ns >= 4)  T = cam_median_i32(steady, ns);
    else return -2;
  }
  // Sanity against the NOMINAL period of the current mode (never against the
  // previous estimate, see cam_period_us): a log that mixes regimes can fold to
  // a multiple of it.
  {
    uint32_t Tn = cam_nominal_period_us();
    if (Tn > 1000u) {
      while (T > (int32_t)(Tn + Tn / 2u)) T /= 2;
      if (T < (int32_t)(Tn - Tn / 4u) || T > (int32_t)(Tn + Tn / 4u)) return -4;
    }
  }
  if (T <= 0) return -1;
  int32_t phi = 0, phi0 = 0; bool have1 = false, have0 = false;
  if (n1 >= 2) {
    int32_t e = ((cam_median_i32(to1, n1) - T) % T + T) % T;   // 0..T-1
    phi = (e <= T / 2) ? e : e - T; have1 = true;
  }
  if (n0 >= 2) {
    int32_t e = ((cam_median_i32(to0, n0) - T) % T + T) % T;
    phi0 = -((e <= T / 2) ? e : e - T); have0 = true;
  }
  if (have1 && have0 && (phi - phi0 > 300 || phi0 - phi > 300)) return -3;
  *phi_us = have1 ? phi : phi0;
  *T_us = (uint32_t)T;
  g_cam_phase_T_us = (uint32_t)T;
  return 0;
}

extern "C" void sentai_cam_phase_monitor_note(int32_t phi_us) {
  if (g_cam_genlock_busy) return;
  cam_flip_delay_apply();
  g_cam_phase_us = phi_us;
  g_cam_phase_valid = 1;
  int32_t a = phi_us < 0 ? -phi_us : phi_us;
  // EXP-s289 (AgentNeon's audit, 2026-12-07): with the flip in the middle of the blanking the labels stay right
  // for |phase| < VBLANK/2 minus a few us.  Warning at VBLANK/2 therefore came only after the flips had begun
  // to hit the other sensor's lines, and 5-10 s of such flips (pairs mode hides them) once left the labels
  // inverted after the restore.  Warn at VBLANK/4 (135 us at VGA45: 5 lines of margin), clear at VBLANK/8, and
  // a severe excursion (> VBLANK/2 - 40 us) asks for the trim at once.
  const int32_t vb = (int32_t)sentai_cam_vblank_us();
  const int32_t warn_us  = vb / 4;
  const int32_t clear_us = vb / 8;
  const bool severe = (a > vb / 2 - 40);
  if (a > warn_us) {
    g_cam_phase_excursions++;
    if (!g_cam_phase_drifting) {
      g_cam_phase_drifting = 1;
      g_cam_phase_drift_cnt++;
      // Protect consumers until the phase is back: re-arm the dirty skip.
      if (g_cam_fullrate) {                        // dirty skip on before pairs mode, both seen by the CSI interrupt together
        taskENTER_CRITICAL(); g_cam_dirty_consecutive_n = 1; g_cam_ratio_unit = 2; taskEXIT_CRITICAL();
      }
      SERR_LOG(SERR_CAM_PHASE_DRIFT, (uint32_t)phi_us);
    }
    // Two consecutive excursions (or one severe) -> ask cam_tune for one blind trim.
    if ((g_cam_phase_excursions >= 2u || severe) && g_cam_autotune_enabled && s_cam_autotune_task) {
      g_cam_autotune_req_phi = phi_us;
      xTaskNotifyGive(s_cam_autotune_task);
    }
  } else {
    g_cam_phase_excursions = 0;
    if (a >= clear_us && g_cam_phase_drifting && g_cam_autotune_enabled && s_cam_autotune_task) {
      g_cam_autotune_req_phi = phi_us;             // between clear and warn while protecting: trim, else it never restores
      xTaskNotifyGive(s_cam_autotune_task);
    }
    if (a < clear_us && g_cam_phase_drifting) {
      g_cam_phase_drifting = 0;
      if (g_cam_fullrate) { taskENTER_CRITICAL(); g_cam_dirty_consecutive_n = 0; g_cam_ratio_unit = 1; taskEXIT_CRITICAL(); }
      SERR_LOG(SERR_CAM_PHASE_DRIFT_END, (uint32_t)phi_us);
    }
  }
}

// Dequeue (and immediately return) frames until `nframes` distinct sensor
// frames have passed or `budget_ms` elapsed.  Keeps the CSI queue from
// filling so the FB-done hook keeps logging.
static void cam_consume_frames(int nframes, uint32_t budget_ms) {
  auto* cam = coralmicro::CameraTask::GetSingleton();
  TickType_t t0 = xTaskGetTickCount();
  uint32_t last = g_camera_sensor_frames;
  int seen = 0;
  while (seen < nframes &&
         (xTaskGetTickCount() - t0) < pdMS_TO_TICKS(budget_ms)) {
    uint32_t q = g_camera_sensor_frames;
    if (q == last) { vTaskDelay(pdMS_TO_TICKS(1)); continue; }
    last = q; ++seen;
    uint8_t* tmp = nullptr;
    int idx = cam->TryGetRawFrame(&tmp);
    if (idx >= 0) cam->ReturnRawFrame(idx);
  }
}

static void cam_drain_queue(void) {
  auto* cam = coralmicro::CameraTask::GetSingleton();
  for (int i = 0; i < DEMO_CAMERA_BUFFER_COUNT; ++i) {
    uint8_t* tmp = nullptr;
    int idx = cam->TryGetRawFrame(&tmp);
    if (idx < 0) break;
    cam->ReturnRawFrame(idx);
  }
}

// Measure phi by alternating 1:1 for ~70 frames while consuming.  Leaves
// ratio(0,0) on cam0.  Returns 0 or a negative code.
// Returns 0, -1 camera off, -10 detection pipeline owns the frames, -30 not
// measurable (fewer than 32 fresh FB-done entries, or no usable flips).
// Restores the caller's ratio and MUX camera; drain/dirty are restored too.
extern "C" int sentai_cam_phase_measure(int32_t* phi_us, uint32_t* T_us) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (sentai_detection_is_running()) return -10;
  uint32_t drain_prev = g_cam_switch_drain_threshold;
  uint32_t dirty_prev = g_cam_dirty_consecutive_n;
  uint32_t ratio_prev = g_cam_ratio_packed;
  uint32_t unit_prev = g_cam_ratio_unit;
  int cam_prev = g_cam_current_id;
  g_cam_ratio_unit = 2;                      // measure on pair granularity (steady intervals)
  sentai_cam_ratio_set(0, 0);
  (void)sentai_cam_switch(0);
  vTaskDelay(pdMS_TO_TICKS(150));
  g_cam_switch_drain_threshold = 0;
  g_cam_dirty_consecutive_n = 0;
  cam_drain_queue();
  uint32_t head0 = g_cam_flog_head;
  sentai_cam_ratio_set(1, 1);
  vTaskDelay(pdMS_TO_TICKS(250));
  // 48 frames = 12 flips: enough for >= 32 fresh log entries (4 steady
  // intervals + >= 2 flips per direction) while keeping the exposure to the
  // F16 flip hazard as short as possible.
  cam_consume_frames(48, 3000);
  int rc = (g_cam_flog_head - head0 >= 32u) ? sentai_cam_phase_from_log(phi_us, T_us) : -1;
  sentai_cam_ratio_set(0, 0);
  vTaskDelay(pdMS_TO_TICKS(100));
  cam_drain_queue();
  g_cam_switch_drain_threshold = drain_prev;
  g_cam_dirty_consecutive_n = dirty_prev;
  if (cam_prev == 1) (void)sentai_cam_switch(1);
  g_cam_ratio_unit = unit_prev;
  g_cam_ratio_packed = ratio_prev;
  if (rc == 0) { g_cam_phase_us = *phi_us; g_cam_phase_valid = 1; }
  return rc == 0 ? 0 : -30;
}

static bool cam_vts_read(int cam_id, uint16_t* vts) {
  auto* cam = coralmicro::CameraTask::GetSingleton();
  uint8_t h = 0, l = 0;
  if (!cam->ReadFromCam(cam_id, 0x380E, &h) || !cam->ReadFromCam(cam_id, 0x380F, &l)) return false;
  *vts = (uint16_t)((h << 8) | l);
  if (*vts > kActiveRows) g_cam_vts_lines = *vts;   // feeds the fps-independent VBLANK estimate
  return true;
}
static bool cam_vts_write(int cam_id, uint16_t vts) {
  auto* cam = coralmicro::CameraTask::GetSingleton();
  return cam->WriteToCam(cam_id, 0x380E, (uint8_t)(vts >> 8)) &&
         cam->WriteToCam(cam_id, 0x380F, (uint8_t)(vts & 0xFF));
}

// Wait for the next FB-done edge of the sensor currently on the MUX.
// Returns false if no frame arrived within budget_ms.
static bool cam_wait_frame_edge(uint32_t budget_ms) {
  TickType_t t0 = xTaskGetTickCount();
  uint32_t q0 = g_camera_sensor_frames;
  while (g_camera_sensor_frames == q0) {
    if ((xTaskGetTickCount() - t0) >= pdMS_TO_TICKS(budget_ms)) return false;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return true;
}

// Delay sensor `cam_id` by exactly `lines` lines (one frame of VTS+lines).
// OV5640 timing registers latch at the frame start, so an unsynchronised
// write/restore pair holds the long VTS for one OR two frames depending on
// where in the frame the write landed (iter8: every 19-line tweak moved the
// phase by 2 x 19 lines and the loop oscillated).  Here the sensor is put
// on the MUX so g_camera_sensor_frames follows ITS frame edges; the write
// goes out 5 ms after an edge (latches at the next edge, ~0.75 T later;
// the long frame then spans [0.75 T, 1.75 T + d]) and the restore 1.25 T
// after the write, i.e. mid long frame with +/- 0.5 T of margin.
// Returns 0, -20 no frame edge, -50 SCCB write failed (sensor unchanged),
// -51 the RESTORE failed after 3 attempts: the sensor is left at VTS+lines
// (slower frame) -- reported, the caller must treat the genlock as failed.
// Always leaves the MUX on cam0.
static int cam_vts_tweak_one_frame(int cam_id, uint16_t vts, uint32_t lines, uint32_t T_us) {
  int rc = 0;
  if (sentai_cam_switch(cam_id) < 0) return -50;
  vTaskDelay(pdMS_TO_TICKS(60));
  cam_drain_queue();
  if (!cam_wait_frame_edge(200)) { rc = -20; goto out; }
  vTaskDelay(pdMS_TO_TICKS(T_us / 4000u));                     // 0.25 T after the edge
  {
    TickType_t t_write = xTaskGetTickCount();
    if (!cam_vts_write(cam_id, (uint16_t)(vts + lines))) { rc = -50; goto out; }
    // Restore 1.25 T after the write, anchored to the tick taken before the
    // write so the SCCB/printf cost inside WriteToCam does not eat the margin.
    vTaskDelayUntil(&t_write, pdMS_TO_TICKS((T_us * 5u) / 4000u));
    bool restored = false;
    for (int attempt = 0; attempt < 3 && !restored; ++attempt) {
      restored = cam_vts_write(cam_id, vts);
      if (!restored) vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (!restored) {
      uint16_t rb = 0;
      (void)cam_vts_read(cam_id, &rb);
      SERR_LOG(SERR_CAM_GENLOCK_FAIL, 51u);
      printf("[cam] genlock: VTS restore FAILED on cam%d (readback 0x%04X, wanted 0x%04X)\r\n",
             cam_id, (unsigned)rb, (unsigned)vts);
      rc = -51;
      goto out;
    }
  }
  vTaskDelay(pdMS_TO_TICKS(60));
out:
  if (cam_id != 0) (void)sentai_cam_switch(0);
  return rc;
}

// Genlock.  sync_start != 0: first put both sensors in software standby and
// release them back-to-back (phi ~ one SCCB write apart, cam0 first), then
// trim; 0: trim only.  Returns the residual phase in us on success (|phi| <=
// kGenlockTolUs), or a negative code: -1 camera off, -10 detection pipeline
// running (owns the frames), -20 sensors did not restart / no frame edge,
// -30 phase not measurable, -40 did not converge, -50 SCCB write failed
// (sensor unchanged), -51 VTS restore failed (sensor left slower; reported).
// Duration: typically 2-3 s (one measurement + one trim); worst case ~20 s
// (4 measurements of up to 4.5 s + 3 trims).  SERR_CAM_GENLOCK_FAIL val =
// |code|.  Premise: AEC frame-length extension (0x3A00 bit 2, "night
// mode") stays off in the init table, otherwise low light would move the
// phase and trip the drift monitor.
// Wait (1 ms steps) until GPT1 reaches `t_us`; false if it is further than
// `max_us` away or already more than one period in the past.
static bool cam_wait_until_us(uint32_t t_us, uint32_t max_us) {
  for (;;) {
    int32_t d = (int32_t)(t_us - GPT1->CNT);
    if (d <= 0) return (uint32_t)(-d) < max_us;   // not hopelessly late
    if ((uint32_t)d > max_us) return false;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// BLIND one-frame VTS trim of `cam_id`: the sensor is NOT put on the MUX;
// its frame edges are predicted from its last FB-done entry in the frame
// log (ts + k*T, T known to ~1 us).  Same timing as cam_vts_tweak_one_frame
// (write at edge + 0.25 T, restore 1.25 T after the write).  Returns 0, -20
// no recent edge of that sensor in the log, -50/-51 as the sync tweak.
static int cam_vts_trim_blind(int cam_id, uint32_t lines, uint32_t T_us) {
  uint32_t ts[64]; uint8_t idx[64]; uint8_t cam[64]; uint16_t seq[64];
  int n = sentai_cam_frame_log(64, ts, idx, cam, seq);
  int last = -1;
  for (int k = n - 1; k >= 0; --k) if (cam[k] == cam_id) { last = k; break; }
  if (last < 0 || T_us < 5000u) return -20;
  uint32_t now = GPT1->CNT;
  uint32_t age = now - ts[last];
  if (age > 60u * T_us) return -20;                       // > ~1.3 s old: not trusted
  uint32_t k = age / T_us + 1u;                            // next predicted edge after now
  uint32_t edge = ts[last] + k * T_us;
  if ((int32_t)(edge - now) < 2000) edge += T_us;         // leave >= 2 ms to get there
  uint16_t vts = 0;
  if (!cam_vts_read(cam_id, &vts) || vts == 0) return -50;
  if (!cam_wait_until_us(edge + T_us / 4u, 3u * T_us)) return -20;
  uint32_t t_write = GPT1->CNT;
  if (!cam_vts_write(cam_id, (uint16_t)(vts + lines))) return -50;
  (void)cam_wait_until_us(t_write + (T_us * 5u) / 4u, 3u * T_us);
  bool restored = false;
  for (int attempt = 0; attempt < 3 && !restored; ++attempt) {
    restored = cam_vts_write(cam_id, vts);
    if (!restored) vTaskDelay(pdMS_TO_TICKS(2));
  }
  if (!restored) { SERR_LOG(SERR_CAM_GENLOCK_FAIL, 51u); return -51; }
  return 0;
}

// cam_tune task: sleeps until the phase monitor notifies, then applies one
// blind trim to the leading sensor.  Rate-limited; never touches the MUX or
// the frame queue, so it is safe while the detection pipeline runs.
static void CamAutotuneTask(void*) {
  TickType_t last = 0;
  for (;;) {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (!sentai_cam_hw_is_initialized() || !g_cam_autotune_enabled) continue;
    TickType_t now = xTaskGetTickCount();
    if (last != 0 && (now - last) < pdMS_TO_TICKS(kAutotuneMinGapMs)) continue;
    int32_t phi = g_cam_autotune_req_phi;
    uint32_t T = g_cam_phase_T_us;
    int32_t a = phi < 0 ? -phi : phi;
    if (a <= kGenlockTolUs || T < 5000u) continue;
    int cam_id = (phi > 0) ? 0 : 1;                        // delaying cam0 lowers phi
    uint16_t vts = 0;
    if (!cam_vts_read(cam_id, &vts) || vts == 0) continue;
    uint32_t line_ns = (T * 1000u) / vts;
    uint32_t lines = ((uint32_t)a * 1000u + line_ns / 2u) / line_ns;
    if (lines == 0) lines = 1;
    if (lines > kGenlockMaxLines) lines = kGenlockMaxLines;
    int rc = cam_vts_trim_blind(cam_id, lines, T);
    last = xTaskGetTickCount();
    g_cam_phase_excursions = 0;
    if (rc == 0) {
      g_cam_autotune_trims++;
      SERR_LOG(SERR_CAM_PHASE_TRIM, ((uint32_t)cam_id << 16) | lines);
    } else {
      SERR_LOG(SERR_CAM_GENLOCK_FAIL, (uint32_t)(-rc));
    }
  }
}

static void cam_autotune_task_start(void) {
  if (s_cam_autotune_task) return;
  (void)xTaskCreate(CamAutotuneTask, "cam_tune", 1024, nullptr,
                    tskIDLE_PRIORITY + 2, &s_cam_autotune_task);
}

// Open-loop pre-trim at camera.init(): remove the deterministic start-order
// offset (cam0 leads by one SCCB write, kSccbStartGapUs) with a single
// frame-synchronised VTS tweak on cam0 -- the sensor already on the MUX, so
// NO MUX flip happens before the sensors are aligned (audit F16).  Returns
// the lines applied (> 0) or a negative tweak code.
extern "C" int sentai_cam_pretrim(void) {
  if (!sentai_cam_hw_is_initialized() || g_runtime_fps == 0) return -1;
  uint16_t vts0 = 0;
  if (!cam_vts_read(0, &vts0) || vts0 == 0) return -50;
  uint32_t T_us = 1000000u / g_runtime_fps;                // nominal period
  uint32_t line_ns = (T_us * 1000u) / vts0;
  uint32_t lines = (kSccbStartGapUs * 1000u + line_ns / 2u) / line_ns;
  if (lines > kGenlockMaxLines) return -30;
  if (lines > 0) {
    g_cam_genlock_busy = 1;
    int rc = cam_vts_tweak_one_frame(0, vts0, lines, T_us);
    g_cam_genlock_busy = 0;
    if (rc != 0) { SERR_LOG(SERR_CAM_GENLOCK_FAIL, (uint32_t)(-rc)); return rc; }
  }
  g_cam_pretrim_lines = lines;
  g_cam_fullrate = 1;
  g_cam_switch_drain_threshold = 0;
  // Safe-start: keep dirty-skip protection armed (zero corrupted/mixed frames)
  // until sentai_cam_phase_monitor_note() observes |phi| < clear_us on real
  // production flips and auto-promotes to dirty=0 / ratio_unit=1 (or triggers
  // cam_tune if out of phase).  Single-camera capture has no MUX flips and
  // pays zero overhead.
  g_cam_phase_drifting = 1;
  g_cam_dirty_consecutive_n = 1;
  g_cam_ratio_unit = 2;
  SERR_LOG(SERR_CAM_PRETRIM, lines);
  if (lines > 0) {
    printf("[cam] pre-trim: cam0 delayed %lu lines (%lu us) -> safe-start autotune\r\n",
           (unsigned long)lines, (unsigned long)((lines * line_ns) / 1000u));
  } else {
    printf("[cam] pre-trim: parallel SCCB start (0 lines) -> safe-start autotune\r\n");
  }
  return (int)lines;
}

static int sentai_cam_genlock_run(coralmicro::CameraTask* cam, int sync_start);
extern "C" int sentai_cam_genlock(int sync_start) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (sentai_detection_is_running()) return -10;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  g_cam_genlock_ok = 0;
  g_cam_genlock_steps = 0;
  g_cam_genlock_busy = 1;
  int rc = sentai_cam_genlock_run(cam, sync_start);
  g_cam_genlock_busy = 0;
  return rc;
}

static int sentai_cam_genlock_run(coralmicro::CameraTask* cam, int sync_start) {

  if (sync_start) {
    // F15 hazard: never leave the CSI queue full across the restart.
    sentai_cam_ratio_set(0, 0);
    (void)sentai_cam_switch(0);
    vTaskDelay(pdMS_TO_TICKS(100));
    cam_drain_queue();
    uint32_t q0 = g_camera_sensor_frames;
    bool sb0 = cam->WriteToCam(0, 0x3008, 0x42);
    bool sb1 = sb0 && cam->WriteToCam(1, 0x3008, 0x42);
    bool ok0 = false, ok1 = false;
    if (sb1) {
      vTaskDelay(pdMS_TO_TICKS(60));
      cam_drain_queue();
      // back-to-back release: cam0 then cam1 -> phi ~ +(one write time)
      ok0 = cam->WriteToCam(0, 0x3008, 0x02);
      ok1 = cam->WriteToCam(1, 0x3008, 0x02);
    }
    if (!sb1 || !ok0 || !ok1) {
      // Never leave a sensor in standby: best-effort release of both.
      (void)cam->WriteToCam(0, 0x3008, 0x02);
      (void)cam->WriteToCam(1, 0x3008, 0x02);
      SERR_LOG(SERR_CAM_GENLOCK_FAIL, 50u);
      return -50;
    }
    vTaskDelay(pdMS_TO_TICKS(400));
    if (g_camera_sensor_frames - q0 < 5u) {
      SERR_LOG(SERR_CAM_GENLOCK_FAIL, 20u);
      return -20;
    }
    cam_drain_queue();
  }

  uint16_t vts0 = 0, vts1 = 0;
  if (!cam_vts_read(0, &vts0) || !cam_vts_read(1, &vts1) || vts0 == 0 || vts1 == 0) return -50;

  int32_t phi = 0; uint32_t T = 0;
  for (uint32_t step = 0; step <= kGenlockMaxSteps; ++step) {
    int rc = sentai_cam_phase_measure(&phi, &T);
    if (rc != 0) {
      SERR_LOG(SERR_CAM_GENLOCK_FAIL, (uint32_t)(-rc));
      return rc;
    }
    int32_t a = phi < 0 ? -phi : phi;
    if (a <= kGenlockTolUs) {
      g_cam_genlock_ok = 1;
      g_cam_genlock_steps = step;
      // Proposal B: with the sensors verified in phase, clear safe-start
      // protection so alternation runs at the full sensor rate immediately.
      g_cam_fullrate = 1;
      g_cam_phase_drifting = 0;
      g_cam_switch_drain_threshold = 0;
      g_cam_dirty_consecutive_n = 0;
      g_cam_ratio_unit = 1;                  // T14: true frame interleave
      SERR_LOG(SERR_CAM_GENLOCK, (step << 16) | ((uint32_t)phi & 0xFFFFu));
      printf("[cam] genlock: phase %ld us after %lu step(s) (T=%lu us)\r\n",
             (long)phi, (unsigned long)step, (unsigned long)T);
      return (int)phi;
    }
    if (step == kGenlockMaxSteps) break;
    // one-frame VTS tweak: delaying cam0 lowers phi, delaying cam1 raises it
    uint32_t line_ns = (T * 1000u) / (uint32_t)vts0;
    if (line_ns == 0) return -30;
    uint32_t lines = ((uint32_t)a * 1000u + line_ns / 2u) / line_ns;
    if (lines == 0) lines = 1;
    if (lines > kGenlockMaxLines) lines = kGenlockMaxLines;
    int cam_id = (phi > 0) ? 0 : 1;
    uint16_t vts = (cam_id == 0) ? vts0 : vts1;
    printf("[cam] genlock step %lu: phase %ld us -> cam%d VTS %u+%lu for one frame\r\n",
           (unsigned long)step, (long)phi, cam_id, (unsigned)vts, (unsigned long)lines);
    int trc = cam_vts_tweak_one_frame(cam_id, vts, lines, T);
    if (trc != 0) {
      if (trc != -51) SERR_LOG(SERR_CAM_GENLOCK_FAIL, (uint32_t)(-trc));  // -51 already logged
      return trc;
    }
    g_cam_genlock_steps = step + 1;
  }
  SERR_LOG(SERR_CAM_GENLOCK_FAIL, 40u);
  printf("[cam] genlock FAILED: residual phase %ld us\r\n", (long)phi);
  return -40;
}

extern "C" void sentai_cam_genlock_on_init(void) {
  g_cam_phase_T_us = cam_nominal_period_us();   // no stale estimate from another mode
  g_cam_flip_delay_manual = 0u;
  cam_flip_delay_apply();
  cam_autotune_task_start();
  if (g_cam_genlock_auto >= 1u) (void)sentai_cam_pretrim();      // no flips
  if (g_cam_genlock_auto >= 2u) (void)sentai_cam_genlock(0);     // measured verify (flips)
}

extern "C" void sentai_cam_note_stale_skip(void) {
  g_cam_stale_skips++;
}

extern "C" int sentai_cam_genlock_auto(int set) {   // set < 0: query; 0/1/2
  if (set >= 0) g_cam_genlock_auto = (set > 2) ? 2u : (uint32_t)set;
  return (int)g_cam_genlock_auto;
}

extern "C" int sentai_cam_autotune(int set) {       // set < 0: query
  if (set >= 0) g_cam_autotune_enabled = set ? 1u : 0u;
  return (int)g_cam_autotune_enabled;
}

extern "C" int sentai_cam_ratio_unit(int set) {       // set < 0: query; 1 or 2
  if (set == 1 || set == 2) g_cam_ratio_unit = (uint32_t)set;
  return (int)g_cam_ratio_unit;
}
extern "C" int sentai_cam_flip_delay_us(int set) {   // set < 0: query; 0 = legacy immediate flip
  if (set >= 0) { g_cam_flip_delay_us = (set > 1000) ? 1000u : (uint32_t)set; g_cam_flip_delay_manual = 1u; }
  return (int)g_cam_flip_delay_us;
}
extern "C" void sentai_cam_flip_stats(uint32_t* deferred, uint32_t* executed) {
  if (deferred) *deferred = g_cam_flips_deferred;
  if (executed) *executed = g_cam_flips_executed;
}

extern "C" void sentai_cam_autotune_stats(uint32_t* pretrim_lines, uint32_t* trims) {
  if (pretrim_lines) *pretrim_lines = g_cam_pretrim_lines;
  if (trims) *trims = g_cam_autotune_trims;
}
extern "C" void sentai_cam_timing_stats(uint32_t* vblank_us, uint32_t* period_us, uint32_t* vts) {
  if (vblank_us) *vblank_us = sentai_cam_vblank_us();
  if (period_us) *period_us = cam_period_us();
  if (vts) *vts = g_cam_vts_lines;
}

extern "C" void sentai_cam_genlock_stats(int32_t* phase_us, uint32_t* valid,
                                         uint32_t* ok, uint32_t* steps,
                                         uint32_t* stale_skips, uint32_t* drift) {
  if (phase_us) *phase_us = g_cam_phase_us;
  if (valid) *valid = g_cam_phase_valid;
  if (ok) *ok = g_cam_genlock_ok;
  if (steps) *steps = g_cam_genlock_steps;
  if (stale_skips) *stale_skips = g_cam_stale_skips;
  if (drift) *drift = g_cam_phase_drift_cnt;
}

// Tune the OV5640 auto-exposure target luminance.
// Writes the "stable range" + "fast zone" AEC regs for the chosen
// camera.  Higher `high` → brighter target image.  Typical ranges:
//   NXP default  : high=0x30 low=0x28  (≈ 18% target — dark indoors)
//   OmniVision AN: high=0x78 low=0x68  (≈ 45% target — general)
// Returns 0 on success, negative on error.
extern "C" int sentai_cam_aec_set(int cam_id, int high, int low) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (cam_id != 0 && cam_id != 1) return -2;
  if (high < 0x10 || high > 0xF0) return -3;
  if (low  < 0x10 || low  > high) return -4;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  bool ok = true;
  ok &= cam->WriteToCam(cam_id, 0x3A0F, (uint8_t)high);
  ok &= cam->WriteToCam(cam_id, 0x3A10, (uint8_t)low);
  ok &= cam->WriteToCam(cam_id, 0x3A1B, (uint8_t)high);
  ok &= cam->WriteToCam(cam_id, 0x3A1E, (uint8_t)low);
  // Fast zone widened proportionally so the AEC acts quickly when
  // the scene changes.  Typical AN ratio: fast_high = ~1.1× stable.
  ok &= cam->WriteToCam(cam_id, 0x3A11, (uint8_t)(high + 0x40 > 0xFF
                                                   ? 0xFF : high + 0x40));
  ok &= cam->WriteToCam(cam_id, 0x3A1F, (uint8_t)(low  > 0x20
                                                   ? (low - 0x20) : 0));
  return ok ? 0 : -5;
}

// Tune the OV5640 auto-gain ceiling.  The AEC uses gain to reach
// the target luminance when exposure time alone can't do it (dark
// scenes).  NXP default is 0x007C (15.5× max gain) — too low for
// dimly-lit indoor shots.  OmniVision AN suggests 0x00F8 (31×)
// for low-light scenes; the trade-off is more noise.
//
// Register layout: 0x3A18[1:0] = high 2 bits, 0x3A19[7:0] = low 8 bits
// → 10-bit value in units of 1/16 gain.  Pass `ceiling` as the
// full 10-bit integer (0..1023).
extern "C" int sentai_cam_gain_ceiling_set(int cam_id, int ceiling) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (cam_id != 0 && cam_id != 1) return -2;
  if (ceiling < 0x010 || ceiling > 0x3FF) return -3;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  bool ok = true;
  ok &= cam->WriteToCam(cam_id, 0x3A18, (uint8_t)((ceiling >> 8) & 0x03));
  ok &= cam->WriteToCam(cam_id, 0x3A19, (uint8_t)(ceiling & 0xFF));
  return ok ? 0 : -4;
}

// ===== Synthetic test pattern (used during sentai.pipeline.calibrate)
//
// Activates OV5640 hardware test pattern via reg 0x503D.  The
// sensor injects DETERMINISTIC pixels into the data stream BEFORE
// the ISP pipeline (AWB / CMX / Gamma) which then scales them.
// Absolute byte values are therefore NOT predictable, but the
// SPATIAL STRUCTURE of each pattern is unique and ISP-scaling-
// invariant.  Discriminator is structural, not value-based.
//
// reg 0x503D layout (per OV5640 datasheet table 4-3):
//   bit 7    = enable test pattern (1 = synthetic, 0 = real scene)
//   bit[3:2] = pattern style:
//              00 = standard 8 vertical color bars
//                   (WHITE, YELLOW, CYAN, GREEN, MAGENTA, RED,
//                    BLUE, BLACK; tranzitii brute la fiecare W/8)
//              01 = gradual change at vertical mode 1
//              10 = gradual change at horizontal
//                   (each row = uniform color; gradient down)
//              11 = gradual change at vertical mode 2
//
// mode:
//   0 = OFF      (0x503D = 0x00) real scene, ISP auto
//   1 = BARS     (0x503D = 0x80) vertical bars — row 0 has 7-8
//                 abrupt B-channel transitions across width
//   2 = HBAND    (0x503D = 0x88) horizontal bands — row 0 is
//                 NEAR-UNIFORM (gradient is row-to-row only)
//
// These two are mutually exclusive in spatial signature:
//   BARS:  count_transitions(row0) ≈ 7  (uniform-uniform-... 7 jumps)
//   HBAND: count_transitions(row0) ≈ 0  (no jumps within a row)
//
// Returns 0 ok, negative on error.
extern "C" int sentai_cam_test_pattern(int cam_id, int mode) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (cam_id != 0 && cam_id != 1) return -2;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  bool ok = true;
  uint8_t v = 0x00;
  if      (mode == 0) v = 0x00;  // disable
  else if (mode == 1) v = 0x80;  // bit 7 enable, bit[3:2]=00 → BARS
  else if (mode == 2) v = 0x88;  // bit 7 enable, bit[3:2]=10 → HBAND
  else return -4;
  ok &= cam->WriteToCam(cam_id, 0x503D, v);
  // Make sure manual AEC/AGC isn't sticky from prior experiments
  // — the test pattern is injected BEFORE AEC, but ISP downstream
  // still reads AEC settings; resetting them to auto avoids
  // unrelated brightness drift between runs.
  if (mode == 0) {
    ok &= cam->WriteToCam(cam_id, 0x3503, 0x00);
  }
  return ok ? 0 : -5;
}

// ISP preset bundle — writes a coordinated set of OV5640 ISP
// registers in one call.  Presets are designed to be drop-in
// replacements for NXP's stock init for specific scene types.
//
// Each preset sets:
//   • gamma LUT (0x5480-0x548F)  — tone-curve reshape
//   • SDE ctrl   (0x5580)        — enable brightness/contrast block
//   • SDE bright (0x5585)        — Y offset (0..255 = -128..+127 signed)
//   • SDE contr  (0x5586)        — Y gain   (0x20=unity, higher=boost)
//   • AEC target (0x3A0F..0x3A1F)— auto-exposure luminance target
//   • gain ceil  (0x3A18/0x3A19) — max AGC gain (0x007C=15.5×, 0x1F0=31×)
//
// Presets:
//   "nxp_stock"    : restore NXP defaults (S-curve gamma, tame AEC)
//   "bright_indoor": mild boost (sRGB gamma, +10% contrast, AEC 0x60)
//   "daylight"     : outdoor / well-lit (sRGB gamma, AEC 0x78, std gain)
//   "low_light"    : dim indoor (strong gamma, +30% contrast, max gain)
extern "C" int sentai_cam_isp_preset(int cam_id, const char* name) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (cam_id != 0 && cam_id != 1) return -2;
  if (!name) return -3;
  auto* cam = coralmicro::CameraTask::GetSingleton();

  // Gamma LUTs indexed by preset.  Values are Y outputs at OV5640
  // internal x-points (8, 16, 32, 64, 96, 128, 160, 192, 208, 224,
  // 240, 248, 252, 254) plus the slope byte at 0x548F.
  // NXP stock is an S-curve (contrast-leaning); sRGB γ=2.2 is a
  // convex shadow-lift curve; "strong" is γ≈2.8 for very dim scenes.
  static const uint8_t k_gamma_nxp[15] = {
    0x08, 0x14, 0x28, 0x51, 0x65, 0x71, 0x7d, 0x87,
    0x91, 0x9a, 0xaa, 0xb8, 0xcd, 0xdd, 0xea };
  static const uint8_t k_gamma_srgb[15] = {
    0x35, 0x49, 0x63, 0x88, 0xa4, 0xba, 0xce, 0xe0,
    0xe8, 0xf0, 0xf8, 0xfc, 0xfe, 0xfe, 0xfe };
  static const uint8_t k_gamma_strong[15] = {
    0x50, 0x6a, 0x85, 0xa5, 0xbb, 0xcc, 0xda, 0xe6,
    0xec, 0xf2, 0xf8, 0xfc, 0xfe, 0xfe, 0xfe };

  const uint8_t* gamma = k_gamma_nxp;
  uint8_t sde_ctrl  = 0x02;     // NXP default (only base SDE enable)
  uint8_t sde_bright = 0x00;    // no bias
  uint8_t sde_contr  = 0x20;    // unity gain
  uint8_t aec_high  = 0x30, aec_low = 0x28;   // NXP stock
  uint16_t gain_ceiling = 0x007C;              // 15.5×

  if (strcmp(name, "nxp_stock") == 0) {
    // leave defaults
  } else if (strcmp(name, "bright_indoor") == 0) {
    gamma = k_gamma_srgb;
    sde_ctrl  = 0x06;    // enable brightness + contrast blocks
    sde_bright = 0x08;
    sde_contr  = 0x26;   // +20%
    aec_high = 0x60; aec_low = 0x50;
    gain_ceiling = 0x00F8;   // 31×
  } else if (strcmp(name, "daylight") == 0) {
    gamma = k_gamma_srgb;
    sde_ctrl  = 0x06;
    sde_bright = 0x00;
    sde_contr  = 0x24;
    aec_high = 0x78; aec_low = 0x68;
    gain_ceiling = 0x00F8;
  } else if (strcmp(name, "low_light") == 0) {
    gamma = k_gamma_strong;
    sde_ctrl  = 0x06;
    sde_bright = 0x10;
    sde_contr  = 0x2A;   // +30%
    aec_high = 0x60; aec_low = 0x50;   // AEC same as bright_indoor;
                                       // the work is done by gain+gamma
    gain_ceiling = 0x01F0;   // 62.9×
  } else {
    return -4;  // unknown preset
  }

  bool ok = true;

  // Group-write sequence per OV5640 Application Notes: all register
  // writes between "start group" and "end group" are buffered in an
  // internal staging area and applied atomically at the next VSYNC
  // by the "launch" command.  Without this, individual writes take
  // effect on different VSYNC boundaries and the image may show a
  // partial preset for one or more frames (which is what was
  // observed in E38: barely-visible preset differences because AEC
  // was already compensating mid-apply).  Protocol:
  //   0x3212 = 0x03 → enter group 3 (start buffering)
  //   <all register writes>
  //   0x3212 = 0x13 → exit group 3 (stop buffering)
  //   0x3212 = 0xA3 → launch group 3 at next VSYNC
  ok &= cam->WriteToCam(cam_id, 0x3212, 0x03);

  // Gamma curve — 15 bytes from 0x5481 to 0x548F.
  for (int i = 0; i < 15; ++i) {
    ok &= cam->WriteToCam(cam_id, 0x5481 + i, gamma[i]);
  }
  // SDE
  ok &= cam->WriteToCam(cam_id, 0x5580, sde_ctrl);
  ok &= cam->WriteToCam(cam_id, 0x5585, sde_bright);
  ok &= cam->WriteToCam(cam_id, 0x5586, sde_contr);
  // AEC target + fast zone (match the shape sentai_cam_aec_set uses)
  ok &= cam->WriteToCam(cam_id, 0x3A0F, aec_high);
  ok &= cam->WriteToCam(cam_id, 0x3A10, aec_low);
  ok &= cam->WriteToCam(cam_id, 0x3A1B, aec_high);
  ok &= cam->WriteToCam(cam_id, 0x3A1E, aec_low);
  ok &= cam->WriteToCam(cam_id, 0x3A11, (uint8_t)(aec_high + 0x40 > 0xFF
                                                  ? 0xFF : aec_high + 0x40));
  ok &= cam->WriteToCam(cam_id, 0x3A1F, (uint8_t)(aec_low > 0x20
                                                  ? aec_low - 0x20 : 0));
  // Gain ceiling — 10-bit across two regs
  ok &= cam->WriteToCam(cam_id, 0x3A18, (uint8_t)((gain_ceiling >> 8) & 0x03));
  ok &= cam->WriteToCam(cam_id, 0x3A19, (uint8_t)(gain_ceiling & 0xFF));

  // Close the group and launch it atomically.
  ok &= cam->WriteToCam(cam_id, 0x3212, 0x13);
  ok &= cam->WriteToCam(cam_id, 0x3212, 0xA3);
  return ok ? 0 : -5;
}

// Raw SCCB register read/write — exposed for runtime debug so we
// can verify that writes stuck after applying a preset.  Returns
// register value (0..255) on read success, -1 on bus failure.
extern "C" int sentai_cam_reg_read(int cam_id, int reg) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (cam_id != 0 && cam_id != 1) return -1;
  if (reg < 0 || reg > 0xFFFF) return -1;
  uint8_t v = 0;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  if (!cam->ReadFromCam(cam_id, (uint16_t)reg, &v)) return -1;
  return (int)v;
}

extern "C" int sentai_cam_reg_write(int cam_id, int reg, int val) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (cam_id != 0 && cam_id != 1) return -2;
  if (reg < 0 || reg > 0xFFFF) return -3;
  if (val < 0 || val > 0xFF)   return -4;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  return cam->WriteToCam(cam_id, (uint16_t)reg, (uint8_t)val) ? 0 : -5;
}

// ===================== Per-module register sets (W24-T22, production) ========
// The two OV5640 modules need different colour registers (EXP-s265: AWB gains,
// gamma, CMX, SDE, LENC).  The sets live in the project registry
// (camera_modules/modules.json) and are exported by camera_modules/make_regs.py
// to the user partition as /cam/cam0.regs and /cam/cam1.regs: text, one
// "ADDR VAL" hex pair per line, '#' comments.  Sensor registers are volatile
// and camera.init() re-initialises the sensors, so the file of each detected
// connector is applied at the end of every init (and on demand with
// sentai.camera.load_regs()).  Writes go in group-hold batches (0x3212: 0x03
// start, 0x13 end, 0xA3 launch at the next VSYNC) of at most 32 registers,
// one frame apart, so no frame carries a half-applied set.
//
// Refused addresses (a register file must never change the capture mode the
// firmware negotiated): system/PLL/reset 0x3000-0x303F, group control 0x3212,
// timing/window 0x3800-0x383F, OTP 0x3D00-0x3D21, format 0x4300, 0x460C,
// MIPI 0x4800-0x483F.  Returns registers written (> 0), 0 if the file does not
// exist, -1 camera off, -2 bad args, -3 read error, -4 refused address,
// -5 SCCB write failed, -6 parse error.
static bool cam_regs_addr_allowed(unsigned a) {
  if (a <= 0x303F) return false;
  if (a == 0x3212) return false;
  if (a >= 0x3800 && a <= 0x383F) return false;
  if (a >= 0x3D00 && a <= 0x3D21) return false;
  if (a == 0x4300 || a == 0x460C) return false;
  if (a >= 0x4800 && a <= 0x483F) return false;
  return a <= 0xFFFF;
}
struct CamParsedRegs {
  uint16_t addrs[256];
  uint8_t  vals[256];
  int      count;  // >0 parsed regs, 0 absent/empty, <0 error (-3/-4/-6)
};
static CamParsedRegs s_cam_regs_parsed[2] __attribute__((section(".sdram_bss")));
static uint8_t s_regs_file_buf[4096] __attribute__((section(".sdram_bss")));   // 109 regs ~ 1 KB

// Parse + validate a register file from microSD without touching the sensors.
static int cam_parse_regs_file(const char* path, CamParsedRegs* out) {
  out->count = 0;
  if (!FxUserFileExists(path)) return 0;
  size_t n = FxUserReadFile(path, s_regs_file_buf, sizeof(s_regs_file_buf) - 1);
  if (n == 0 || n >= sizeof(s_regs_file_buf) - 1) return -3;
  s_regs_file_buf[n] = 0;
  int count = 0;
  const char* p = (const char*)s_regs_file_buf;
  while (*p) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    if (!*p) break;
    if (*p == '#') { while (*p && *p != '\n') ++p; continue; }
    char* e1 = nullptr; unsigned long a = strtoul(p, &e1, 16);
    if (e1 == p) return -6;
    char* e2 = nullptr; unsigned long v = strtoul(e1, &e2, 16);
    if (e2 == e1 || v > 0xFFul) return -6;
    if (!cam_regs_addr_allowed((unsigned)a)) return -4;
    if (count >= 256) return -6;
    out->addrs[count] = (uint16_t)a;
    out->vals[count]  = (uint8_t)v;
    ++count;
    p = e2;
    while (*p && *p != '\n') ++p;   // ignore trailing comment
  }
  out->count = count;
  return count;
}

extern "C" int sentai_cam_apply_regs_file(int cam_id, const char* path) {
  if (!sentai_cam_hw_is_initialized()) return -1;
  if ((cam_id != 0 && cam_id != 1) || !path || !path[0]) return -2;
  static CamParsedRegs s_single_regs __attribute__((section(".sdram_bss")));
  int count = cam_parse_regs_file(path, &s_single_regs);
  if (count <= 0) return count;
  // Direct SCCB writes in file order (OV5640 group-hold skips some ISP regs).
  auto* cam = coralmicro::CameraTask::GetSingleton();
  for (int k = 0; k < count; ++k) {
    if (!cam->WriteToCam(cam_id, s_single_regs.addrs[k], s_single_regs.vals[k])) return -5;
  }
  return count;
}

// Parse /cam/cam0.regs and /cam/cam1.regs from microSD into static buffers
// (synchronous, ~1 ms, zero I2C traffic).  Returns bitmask of cameras with
// valid registers ready to write (bit 0 = cam0, bit 1 = cam1).
extern "C" int sentai_cam_preload_module_regs(void) {
  s_cam_regs_parsed[0].count = 0;
  s_cam_regs_parsed[1].count = 0;
  if (!sentai_cam_hw_is_initialized() || !FxUserIsMounted()) return 0;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  int mask = 0;
  for (int c = 0; c < 2; ++c) {
    if (!(cam->DetectedMask() & (1u << c))) continue;
    char path[20];
    snprintf(path, sizeof(path), "/cam/cam%d.regs", c);
    int rc = cam_parse_regs_file(path, &s_cam_regs_parsed[c]);
    if (rc > 0) {
      mask |= (1 << c);
    } else if (rc < 0) {
      s_cam_regs_parsed[c].count = 0;
      SERR_LOG(SERR_CAM_REGS_FAIL, ((uint32_t)c << 16) | (uint32_t)(-rc));
      printf("[cam] cam%d: register set %s NOT applied (%d)\r\n", c, path, rc);
    }
  }
  return mask;
}

// Write preloaded /cam/cam*.regs to sensors using concurrent dual-bus I2C
// (LPI2C1 + LPI2C6 via WriteBothDiff) for overlapping indices, then WriteToCam
// for any remaining tail.  Does ZERO FileX I/O — safe to run concurrently with
// SD reads (e.g. Wave-2 Edge TPU model loading).
extern "C" void sentai_cam_write_preloaded_module_regs(void) {
  if (!sentai_cam_hw_is_initialized()) return;
  auto* cam = coralmicro::CameraTask::GetSingleton();
  const int n0 = s_cam_regs_parsed[0].count;
  const int n1 = s_cam_regs_parsed[1].count;
  if (n0 <= 0 && n1 <= 0) return;

  bool ok0 = (n0 > 0);
  bool ok1 = (n1 > 0);
  int common = (n0 > 0 && n1 > 0) ? ((n0 < n1) ? n0 : n1) : 0;

  for (int k = 0; k < common; ++k) {
    if (!cam->WriteBothDiff(s_cam_regs_parsed[0].addrs[k], s_cam_regs_parsed[0].vals[k],
                            s_cam_regs_parsed[1].addrs[k], s_cam_regs_parsed[1].vals[k])) {
      ok0 = false;
      ok1 = false;
      break;
    }
  }
  if (ok0) {
    for (int k = common; k < n0; ++k) {
      if (!cam->WriteToCam(0, s_cam_regs_parsed[0].addrs[k], s_cam_regs_parsed[0].vals[k])) {
        ok0 = false;
        break;
      }
    }
  }
  if (ok1) {
    for (int k = common; k < n1; ++k) {
      if (!cam->WriteToCam(1, s_cam_regs_parsed[1].addrs[k], s_cam_regs_parsed[1].vals[k])) {
        ok1 = false;
        break;
      }
    }
  }

  for (int c = 0; c < 2; ++c) {
    const int n = s_cam_regs_parsed[c].count;
    if (n <= 0) continue;
    const bool ok = (c == 0) ? ok0 : ok1;
    if (ok) {
      SERR_LOG(SERR_CAM_REGS_APPLIED, ((uint32_t)c << 16) | (uint32_t)n);
      printf("[cam] cam%d: %d registers applied from /cam/cam%d.regs\r\n", c, n, c);
    } else {
      SERR_LOG(SERR_CAM_REGS_FAIL, ((uint32_t)c << 16) | 5u);
      printf("[cam] cam%d: register set /cam/cam%d.regs NOT applied (-5)\r\n", c, c);
    }
  }
}

// Called at the end of camera init for every detected connector.
extern "C" void sentai_cam_apply_module_regs(void) {
  if (!FxUserIsMounted()) return;   // Wave-1 wakeup runs before SD mount; Wave 2 reapplies
  if (sentai_cam_preload_module_regs() != 0) {
    sentai_cam_write_preloaded_module_regs();
  }
}

extern "C" void sentai_cam_reapply_module_regs(void) {
  if (!sentai_cam_hw_is_initialized()) return;
  sentai_cam_apply_module_regs();
}
