// sentai_sim_link_shims.c — SIM (x86 Linux) stand-ins for ARM-only symbols
// that shared sources reference (OP-S10-W23-T8, 2026-10-31).
//
// Between July and October 2026 the ARM tree gained a handful of entry
// points (TPU clock mode + wedge recovery, YUV420 dual-input invoke, PXP
// YUV conversion, the camera-trigger pin probe, the MicroPython exec
// guard, the FreeRTOS run-time counter) that the SIM never got, so
// `cmake --build build-sim --target sentai_sim` failed at link time.  The
// SIM has no EdgeTPU clock, no PXP, no CSI pin and no run-time stats, so
// each shim returns the documented "not available" value and nothing else.
//
// Rule: a shim here MUST match the ARM signature exactly (grep the ARM
// definition before editing) and MUST NOT fake success for hardware that
// does not exist in SIM.

#include <errno.h>
#include <stdint.h>
#include <stddef.h>
#include <time.h>

// --- TPU (ARM: sentai_slow_bridge.cc / modsentai_tpu.c) -------------------

// Runtime Edge TPU clock mode (0 low / 1 high).  No TPU clock in SIM.
int sentai_tpu_set_mode(int mode) {
    (void)mode;
    return -1;
}

// Power-cycle + re-upload after a USB wedge.  Nothing to recover in SIM.
int sentai_tpu_recover(void) {
    return -1;
}

int sentai_tpu_recover_in_pipeline(void) {
    return -1;
}

// Async 4-D head snapshot / decode (ARM sentai_runtime.cc).  Not applicable in SIM.
int sentai_tpu_snapshot_outputs(uint8_t* dst, int cap,
                                const uint8_t** srcs, int max_srcs) {
    (void)dst; (void)cap; (void)srcs; (void)max_srcs;
    return -3;
}

int sentai_tpu_detect_from(const uint8_t* const* srcs, int n,
                           int conf_permil, int iou_permil, int max_dets,
                           int16_t* out_buf, int* out_count) {
    (void)srcs; (void)n; (void)conf_permil; (void)iou_permil;
    (void)max_dets; (void)out_buf;
    if (out_count) *out_count = 0;
    return -1;
}

// TPU URB / USB attach-detach forensic counters (ARM edgetpu_driver/task.cc).
volatile uint32_t g_sentai_tpu_csr_timeouts = 0u;
volatile uint32_t g_sentai_tpu_csr_mutex_timeouts = 0u;
volatile uint32_t g_sentai_tpu_stale_completions = 0u;
volatile uint32_t g_sentai_tpu_usb_attach = 0u;
volatile uint32_t g_sentai_tpu_usb_detach = 0u;

// Dual-input (UV + Y planes) invoke for YUV420 models.  The SIM TPU
// backend (sentai_tpu_posix_backend.cc) exposes single-input invoke only.
int sentai_tpu_invoke_with_inputs2(uint8_t* uv_buf, uint8_t* y_buf) {
    (void)uv_buf;
    (void)y_buf;
    return -1;
}

// Set to 1 by the ARM model loader when the model has two inputs.
volatile int g_sentai_yuv_dual = 0;

// --- PXP (ARM: sentai_runtime.cc) ----------------------------------------

// Hardware XYUV -> planar YUV420 conversion.  No PXP in SIM.
int sentai_pxp_xyuv_to_yuv420(const uint8_t* src, int src_w, int src_h,
                              uint8_t* y_dst, uint8_t* uv_dst) {
    (void)src; (void)src_w; (void)src_h; (void)y_dst; (void)uv_dst;
    return -1;
}

// Hardware CSI packed-420 drop-chroma PXP pass.  No PXP/CSI in SIM.
int sentai_pxp_pack420_drop(const uint8_t* src, int w2, int h, uint8_t* dst) {
    (void)src; (void)w2; (void)h; (void)dst;
    return -ENOSYS;
}

// --- Camera geometry & CSI chase-the-beam (ARM: sentai_runtime.cc) -------
// SIM camera frame backend is fixed 640x480 RGB/XRGB (never CSI packed-420
// or hardware OV5640 YUV mode).
volatile int g_sentai_cam_packed420 = 0;

int sentai_cam_get_width(void) { return 640; }
int sentai_cam_get_height(void) { return 480; }
int sentai_camera_get_yuv_mode(void) { return 0; }

int sentai_cam_chase_begin(int rows_per_slice, int wait_sync,
                           uint8_t** out_buf, uint32_t* t_sync_us) {
    (void)rows_per_slice; (void)wait_sync;
    if (out_buf) *out_buf = NULL;
    if (t_sync_us) *t_sync_us = 0u;
    return -ENOSYS;
}

int sentai_cam_chase_wait_slice(int k, uint32_t timeout_us) {
    (void)k; (void)timeout_us;
    return -ENOSYS;
}

void sentai_cam_chase_end(void) {
}

void sentai_cam_chase_stats(uint32_t* out3) {
    if (!out3) return;
    out3[0] = 0u;
    out3[1] = 0u;
    out3[2] = 0u;
}

// --- Camera trigger pin probe (ARM: sentai_runtime.cc, EXP-s245) ---------

int sentai_pin_probe_cam_trigger(int32_t* out, int n, int park_input) {
    (void)out; (void)n; (void)park_input;
    return -1;
}

// --- MicroPython exec guard (ARM: micropython_task.c) --------------------
// On ARM these arm/disarm the ctrl-c monitor deadline around a long
// native call.  SIM has no monitor task; no-ops keep the call sites
// identical.

void sentai_mp_exec_guard_begin(int timeout_ms) {
    (void)timeout_ms;
}

void sentai_mp_exec_guard_end(void) {
}

// --- FreeRTOS run-time counter (ARM: GPT1 microseconds) ------------------
// sim/FreeRTOSConfig.h has configGENERATE_RUN_TIME_STATS 0, so the kernel
// does not provide this symbol; detection_task.cc uses it as a free-running
// microsecond clock for throttling.  Monotonic host clock, wraps at 2^32 us.

uint32_t vPortGetRunTimeCounterValue(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000ull +
                      (uint64_t)ts.tv_nsec / 1000ull);
}

// --- HTTP file-API slot FSM counters (ARM: sentai_fs_task.cc) -----------
// The shared bindings/modsentai_fs.c exposes sentai.fs.stats(); the SIM
// serves files through POSIX, so there is no slot FSM and every counter
// reads 0.

void sentai_fs_stats_get(uint32_t* out, int max_fields) {
    if (!out) return;
    for (int i = 0; i < max_fields; i++) out[i] = 0;
}

// --- HTTP / network health counters (ARM: sentai_runtime.cc watchdog) -----
// sentai.rtos.http_stats() is registered since build 1644; the SIM has no
// CDC-NCM path, so it reports no requests, no hangs, healthy.

uint32_t sentai_get_http_requests(void) { return 0; }
uint32_t sentai_get_http_hangs(void) { return 0; }
int sentai_get_network_healthy(void) { return 1; }

// --- On-board QSPI SysFS & poweroff hooks (ARM: sentai_runtime.cc) -------
// SIM has no QSPI LittleFS sysfs partition or hardware poweroff sequence.
uint8_t g_sysfs_read_buf[512];

int sentai_sysfs_size(const char* path) {
    (void)path;
    return -ENOSYS;
}

int sentai_sysfs_read(const char* path, uint32_t off, uint8_t* buf, uint32_t n) {
    (void)path; (void)off; (void)buf; (void)n;
    return -ENOSYS;
}

int sentai_sysfs_find(const char* path, const uint8_t* needle,
                      uint32_t nlen, uint32_t start) {
    (void)path; (void)needle; (void)nlen; (void)start;
    return -ENOSYS;
}

void sentai_fs_prepare_poweroff(void) {
}

void sentai_safe_boot_clear(void) {
}
