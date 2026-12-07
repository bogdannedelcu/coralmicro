// Internal cross-TU declarations for the modularized sentai_runtime sources.
// NOT included by bindings/modsentai_*.c, sim/, or emu/.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "libs/camera/camera_support.h"
#include "libs/tpu/edgetpu_manager.h"
#include "sentai_virtual_camera.h"

namespace coralmicro {
extern std::shared_ptr<EdgeTpuContext> g_tpu_context;
extern PerformanceMode g_tpu_mode;
}  // namespace coralmicro

extern volatile int g_sentai_cam_packed420;
extern volatile int g_cam_current_id;
extern volatile uint32_t g_cam_ratio_packed;
extern volatile uint32_t g_cam_switch_drain_threshold;

extern "C" {
extern volatile uint32_t g_sentai_pxp_deadline_ms;
extern volatile uint32_t g_runtime_cam_w;
extern volatile uint32_t g_runtime_cam_h;
extern volatile uint32_t g_cam_flog_head;
extern volatile uint32_t g_cam_ratio_unit;
extern volatile uint32_t g_cam_dirty_consecutive_n;
extern volatile uint32_t g_cam_flip_delay_us;
extern volatile uint32_t g_cam_flips_deferred;
extern volatile uint32_t g_cam_flips_executed;
extern volatile uint32_t g_cam_csi_queue_faults;
extern volatile uint32_t g_cam_csi_queue_fault_kind;

int sentai_verbose_get(void);

// Internal hooks into sentai_watchdog.cc (called from sentai_runtime.cc).
void sentai_boot_log_init(void);
void sentai_boot_log_fs_init(void);
void sentai_set_recovery_mode(int on);
void sentai_start_network_watchdog(void);
void sentai_start_recovery_watchdog(const char* task_name);
void sentai_crash_log(const char* event, const char* details);
bool sentai_is_recovery_mode(void);
void sentai_fs_prepare_poweroff(void);

int sentai_pxp_scale(const uint8_t* src, int sw, int sh, uint8_t* dst, int dw, int dh);
int sentai_pxp_xrgb_to_y8(const uint8_t* src, int src_w, int src_h,
                          uint8_t* dst, int dst_w, int dst_h);
int sentai_pxp_xyuv_to_yuv420(const uint8_t* src, int src_w, int src_h,
                              uint8_t* y_dst, uint8_t* uv_dst);
int sentai_pxp_pack420_drop(const uint8_t* src, int w2, int h, uint8_t* dst);
int sentai_camera_get_yuv_mode(void);

int sentai_cam_hw_is_initialized(void);
int sentai_cam_is_initialized(void);
int sentai_cam_grab_latest(uint8_t** raw);
int sentai_cam_grab_latest_cam(uint8_t** raw, int* cam);
void sentai_cam_return_raw(int idx);
int sentai_cam_frame_log(int n, uint32_t* ts, uint8_t* idx,
                         uint8_t* cam, uint16_t* seq);
int sentai_cam_switch(int id);
int sentai_cam_ratio_set(uint32_t a, uint32_t b);
int sentai_detection_is_running(void);

// Internal hooks into sentai_cam_tuning.cc (called from sentai_cam_runtime.cc).
void sentai_cam_genlock_on_init(void);
void sentai_cam_apply_module_regs(void);
void sentai_cam_note_stale_skip(void);
int sentai_cam_phase_from_log(int32_t* phi_us, uint32_t* T_us);
void sentai_cam_phase_monitor_note(int32_t phi_us);

int sentai_get_tensor_info(int* w, int* h, int* ch,
                           uint8_t** buf, int* type, int* zp);
void sentai_quant_uint8_to_int8(uint8_t* data, int size, int zero_point);
int sentai_fs_write(const char* path, const uint8_t* data, int size);
}

// ===================== Runtime SOURCE geometry of the camera frames =========
// W24-T20 (audit agent/audit_runtime_geometry_2026-11-02.md).  The sensor
// geometry is a runtime property since W24-T11: libs/camera/camera_support.c
// owns g_runtime_cam_w/h (640x480 or 1280x960, camera.set_hw() before init())
// and the capture layout is either XRGB/XYUV 4 B/px (row pitch w*4) or packed
// YUV420 (CSI stores [C,Y1,Y2,0] per pixel pair, row pitch (w/2)*4).  Every
// CPU or PXP reader of a raw frame buffer MUST take width / height / pitch from
// these helpers; the compile-time DEMO_CAMERA_* constants describe only the
// VGA default and produced interleaved half-row images (rc 0) at SXGA.
static inline int cam_src_w(void) {
  return sentai_virtual_camera_active() ? sentai_virtual_camera_width() : (int)g_runtime_cam_w;
}
static inline int cam_src_h(void) {
  return sentai_virtual_camera_active() ? sentai_virtual_camera_height() : (int)g_runtime_cam_h;
}
// Packed YUV420 frames are not XRGB/XYUV: the PXP scaler paths cannot read them.
static inline bool cam_src_packed(void) {
  return g_sentai_cam_packed420 != 0 && !sentai_virtual_camera_active();
}
static inline size_t cam_src_pitch(void) {
  return cam_src_packed() ? (size_t)(cam_src_w() / 2) * (size_t)DEMO_CAMERA_BUFFER_BPP
                          : (size_t)(cam_src_w() + LINE_PADDING) * (size_t)DEMO_CAMERA_BUFFER_BPP;
}
