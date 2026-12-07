// PXP hardware scaler, format converter, and IRQ-driven completion wait.
// Extracted from sentai_runtime.cc (WBS-s289).

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "fsl_pxp.h"
#if (__CORTEX_M == 7)
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/cm7/fsl_cache.h"
#endif
#include "libs/camera/camera_support.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"

#include "sentai_error.h"
#include "sentai_pxp_shim.h"
#include "sentai_runtime_internal.h"

#define SENTAI_DBG_COLOR_ORDER 0  // verified — R channel is ch0

// PXP hardware scale+convert: XRGB8888 (native cam) -> RGB888 (scaled output).
// src must be in non-cacheable memory (camera framebuffer).
// dst must be 64-byte aligned for best results.
// Returns 0 on success.

// W24-T11: PXP completion deadline.  50 ms is sized for a VGA frame (repack
// 7-8 ms, scale ~5 ms); an SXGA XYUV frame is 4x the pixels and the repack
// measured 42 ms at a 15 fps camera on the 16-bit SDRAM, so the deadline is
// scaled with the sensor geometry in sentai_cam_set_hw().
extern "C" {
volatile uint32_t g_sentai_pxp_deadline_ms = 50;
}

/* Bounded PXP completion wait (2026-10-30 audit M7).  The Y8 output path
 * is documented to hang the PXP at 8:1 scaling (build 1562), and every
 * caller used to spin on the complete flag with no deadline.  50 ms is
 * >10x the longest legitimate VGA conversion.  On timeout the PXP is reset
 * so the next conversion starts clean; the caller must fail the frame. */
// EXP-s283 (2026-12-06): wait on the PXP completion interrupt instead of
// polling.  The poll loop with taskYIELD() kept the calling task runnable
// for the whole conversion: measured 4.3 % CPU at VGA and 50 % at SXGA
// spent in PendSV and in this loop (EXP-s282), time taken from every task
// of lower priority.
//
// Execution model: the interrupt is enabled only for the duration of one
// wait.  The ISR does NOT clear the complete flag; it masks its own source
// (CTRL_CLR, atomic) and gives the semaphore, so the other PXP users that
// poll the flag (libs/camera/camera.cc, aruco_bench.cc) are unaffected.
// PXP conversions are serialised by their callers, so one semaphore is
// enough.  Before the scheduler runs, or if the semaphore cannot be
// created, the old bounded poll is used.
static StaticSemaphore_t s_pxp_done_storage;
static SemaphoreHandle_t s_pxp_done = nullptr;
static StaticSemaphore_t s_pxp_hw_mu_buf;
static SemaphoreHandle_t s_pxp_hw_mu = nullptr;
static bool s_pxp_irq_enabled = false;

extern "C" {
volatile uint32_t g_sentai_pxp_irq_waits = 0;   // conversions completed through the interrupt
volatile uint32_t g_sentai_pxp_poll_waits = 0;  // conversions that used the poll fallback
volatile uint32_t g_sentai_pxp_lock_timeouts = 0;
}

static void sentai_pxp_ensure_sync_init(void) {
  if (__atomic_load_n(&s_pxp_hw_mu, __ATOMIC_ACQUIRE) != nullptr) {
    return;
  }
  taskENTER_CRITICAL();
  if (s_pxp_done == nullptr) {
    s_pxp_done = xSemaphoreCreateBinaryStatic(&s_pxp_done_storage);
  }
  if (!s_pxp_irq_enabled && s_pxp_done != nullptr) {
    // Must not preempt FreeRTOS critical sections (FromISR API in the handler).
    NVIC_SetPriority(PXP_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 3);
    NVIC_EnableIRQ(PXP_IRQn);
    s_pxp_irq_enabled = true;
  }
  if (s_pxp_hw_mu == nullptr) {
    SemaphoreHandle_t m = xSemaphoreCreateMutexStatic(&s_pxp_hw_mu_buf);
    __atomic_store_n(&s_pxp_hw_mu, m, __ATOMIC_RELEASE);
  }
  taskEXIT_CRITICAL();
}

// Unified hardware mutex guarding all DEMO_PXP register programming, start,
// and completion waits across tasks (PrepTask, FlowTask, REPL/HTTP media).
// Uncontended take/give costs < 0.5 us; bounded timeout prevents deadlock.
struct PxpHwGuard {
  bool locked;
  bool took_mutex;
  PxpHwGuard() : locked(false), took_mutex(false) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
      locked = true;
      return;
    }
    sentai_pxp_ensure_sync_init();
    SemaphoreHandle_t mu = __atomic_load_n(&s_pxp_hw_mu, __ATOMIC_ACQUIRE);
    if (mu == nullptr) {
      return;
    }
    const uint32_t wait_ms =
        (g_sentai_pxp_deadline_ms > 150u) ? (g_sentai_pxp_deadline_ms + 50u) : 200u;
    if (xSemaphoreTake(mu, pdMS_TO_TICKS(wait_ms)) == pdTRUE) {
      locked = true;
      took_mutex = true;
    } else {
      g_sentai_pxp_lock_timeouts = g_sentai_pxp_lock_timeouts + 1u;
    }
  }
  ~PxpHwGuard() {
    if (took_mutex) {
      SemaphoreHandle_t mu = __atomic_load_n(&s_pxp_hw_mu, __ATOMIC_ACQUIRE);
      if (mu != nullptr) {
        (void)xSemaphoreGive(mu);
      }
    }
  }
  PxpHwGuard(const PxpHwGuard&) = delete;
  PxpHwGuard& operator=(const PxpHwGuard&) = delete;
};

extern "C" void PXP_IRQHandler(void) {
  BaseType_t woken = pdFALSE;
  PXP_DisableInterrupts(DEMO_PXP, kPXP_CompleteInterruptEnable);
  if (s_pxp_done != nullptr) {
    (void)xSemaphoreGiveFromISR(s_pxp_done, &woken);  // pdFAIL = already given, harmless
  }
  portYIELD_FROM_ISR(woken);
}

static bool sentai_pxp_wait_poll(void) {
  const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(g_sentai_pxp_deadline_ms);
  while (!(kPXP_CompleteFlag & PXP_GetStatusFlags(DEMO_PXP))) {
    taskYIELD();
    if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
      PXP_Reset(DEMO_PXP);
      return false;
    }
    taskYIELD();
  }
  PXP_ClearStatusFlags(DEMO_PXP, kPXP_CompleteFlag);
  g_sentai_pxp_poll_waits = g_sentai_pxp_poll_waits + 1u;
  return true;
}

static bool sentai_pxp_wait_complete(void) {
  if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
    return sentai_pxp_wait_poll();
  }
  sentai_pxp_ensure_sync_init();
  if (s_pxp_done == nullptr) {
    return sentai_pxp_wait_poll();
  }
  (void)xSemaphoreTake(s_pxp_done, 0);  // drop a stale give from a timed-out wait
  // Level interrupt on the complete flag: fires at once if the PXP is already done.
  PXP_EnableInterrupts(DEMO_PXP, kPXP_CompleteInterruptEnable);
  const BaseType_t got = xSemaphoreTake(s_pxp_done, pdMS_TO_TICKS(g_sentai_pxp_deadline_ms));
  PXP_DisableInterrupts(DEMO_PXP, kPXP_CompleteInterruptEnable);
  if ((got != pdTRUE) || !(kPXP_CompleteFlag & PXP_GetStatusFlags(DEMO_PXP))) {
    PXP_Reset(DEMO_PXP);
    return false;
  }
  PXP_ClearStatusFlags(DEMO_PXP, kPXP_CompleteFlag);
  g_sentai_pxp_irq_waits = g_sentai_pxp_irq_waits + 1u;
  return true;
}

static int pxp_scale_xrgb_to_rgb(const uint8_t* src, int src_w, int src_h,
                                  uint8_t* dst, int dst_w, int dst_h) {
  PxpHwGuard hw_guard;
  if (!hw_guard.locked) {
    return -11;
  }

  // Warn once if dst not 32-byte aligned (cache ops may touch adjacent data).
  {
    static bool s_align_warned = false;
    if (!s_align_warned && ((uintptr_t)dst & 31u)) {
      printf("WARN: tensor_buf %p not 32-byte aligned (cache line boundary risk)\r\n", dst);
      s_align_warned = true;
    }
  }

  pxp_ps_buffer_config_t ps_cfg;
  memset(&ps_cfg, 0, sizeof(ps_cfg));
  // kPXP_PsPixelFormatRGB888 = 0x4 = "32-bit pixels without alpha" = XRGB8888.
  // Matches CSI's BPP=4 receiver setup (required for CR18.PARALLEL24_EN).
  // RGB565 attempt reverted 2026-04-25 — see camera_support.h comment.
  ps_cfg.pixelFormat = kPXP_PsPixelFormatRGB888;
  ps_cfg.swapByte    = false;
  ps_cfg.bufferAddr  = (uint32_t)src;
  ps_cfg.bufferAddrU = 0;
  ps_cfg.bufferAddrV = 0;
  ps_cfg.pitchBytes  = (src_w + LINE_PADDING) * DEMO_CAMERA_BUFFER_BPP;

  pxp_output_buffer_config_t out_cfg;
  memset(&out_cfg, 0, sizeof(out_cfg));
  out_cfg.pixelFormat    = kPXP_OutputPixelFormatRGB888P;
  out_cfg.interlacedMode = kPXP_OutputProgressive;
  out_cfg.buffer0Addr    = (uint32_t)dst;
  out_cfg.buffer1Addr    = 0;
  out_cfg.pitchBytes     = dst_w * 3;
  out_cfg.width          = dst_w;
  out_cfg.height         = dst_h;

  const uint32_t dst_size = dst_w * dst_h * 3;

  // Evict dirty cache lines from previous int8 quantization (XOR) BEFORE PXP
  // DMA writes.  A dirty line evicted after PXP writes would clobber DMA data.
  // CleanInvalidate (writeback then discard) is used instead of plain Invalidate
  // because TFLite arena alignment is 16 bytes, not 32 (the cache line size).
  // If tensor_buf isn't 32-byte aligned, the first/last cache line may contain
  // data from adjacent TFLite tensors — plain Invalidate would silently lose
  // any dirty data in those shared boundary lines.
  // Cost: ~0.1ms more than plain Invalidate (only boundary lines write back).
#if (__CORTEX_M == 7)
  DCACHE_CleanInvalidateByRange((uint32_t)dst, dst_size);
#endif

  PXP_SetProcessSurfaceBufferConfig(DEMO_PXP, &ps_cfg);
  PXP_SetProcessSurfaceScaler(DEMO_PXP, src_w, src_h, dst_w, dst_h);
  PXP_SetProcessSurfacePosition(DEMO_PXP, 0, 0, dst_w - 1, dst_h - 1);
  PXP_SetAlphaSurfacePosition(DEMO_PXP, 0xFFFFU, 0xFFFFU, 0U, 0U);
  PXP_EnableCsc1(DEMO_PXP, false);
  PXP_SetOutputBufferConfig(DEMO_PXP, &out_cfg);

  PXP_Start(DEMO_PXP);

  // Yield CPU while PXP works instead of busy-waiting
  if (!sentai_pxp_wait_complete()) {
    SERR_LOG(SERR_CAM_PXP_TIMEOUT, __LINE__);
    return -7;
  }

  // Invalidate cache so CPU sees PXP DMA output.
  // Plain Invalidate (without writeback) is safe here because:
  //   (a) CleanInvalidate above left all tensor lines INVALID — no dirty data.
  //   (b) Between CleanInvalidate and here, NO CPU writes touch the tensor or
  //       its boundary cache lines. (PXP setup writes go to peripheral regs,
  //       taskYIELD runs other tasks but none access the TFLite arena.)
  //   (c) Speculative prefetch may reload CLEAN lines — Invalidate discards
  //       these correctly so the next read fetches fresh PXP data from SDRAM.
  // NOTE: CleanInvalidate here would be WRONG if a boundary line were dirtied
  // during PXP — it would write back stale tensor bytes over PXP output.
#if (__CORTEX_M == 7)
  DCACHE_InvalidateByRange((uint32_t)dst, dst_size);
#endif

#if SENTAI_DBG_COLOR_ORDER
  // Print first 4 pixels every 100th frame to verify channel order.
  {
    static uint32_t s_color_cnt = 0;
    if ((s_color_cnt++ % 100) == 0) {
      printf("[COLOR_DBG] frame#%lu  first 4 px (ch0,ch1,ch2):", s_color_cnt - 1);
      for (int p = 0; p < 4 && p * 3 + 2 < (int)dst_size; p++) {
        printf("  (%u,%u,%u)", dst[p*3+0], dst[p*3+1], dst[p*3+2]);
      }
      printf("\r\n");
    }
  }
#endif
  return 0;
}

extern "C" int sentai_pxp_scale(const uint8_t* src, int sw, int sh,
                                 uint8_t* dst, int dw, int dh) {
  return pxp_scale_xrgb_to_rgb(src, sw, sh, dst, dw, dh);
}

extern "C" int sentai_pxp_transform(const uint8_t* src, int src_w, int src_h,
                                     sentai_pxp_format_t src_format,
                                     uint8_t* dst, int dst_w, int dst_h,
                                     sentai_pxp_format_t dst_format) {
  if (src_format == SENTAI_PXP_FORMAT_XRGB8888 &&
      dst_format == SENTAI_PXP_FORMAT_RGB888) {
    return sentai_pxp_scale(src, src_w, src_h, dst, dst_w, dst_h);
  }
  if (src_format == SENTAI_PXP_FORMAT_XRGB8888 &&
      dst_format == SENTAI_PXP_FORMAT_Y8) {
    return sentai_pxp_xrgb_to_y8(src, src_w, src_h, dst, dst_w, dst_h);
  }
  return -3;
}

extern "C" int sentai_pxp_rgb888_scale(const uint8_t* src, int src_w,
                                        int src_h, uint8_t* dst,
                                        int dst_w, int dst_h) {
  return sentai_pxp_transform(src, src_w, src_h, SENTAI_PXP_FORMAT_RGB888,
                              dst, dst_w, dst_h, SENTAI_PXP_FORMAT_RGB888);
}

extern "C" int sentai_pxp_rgb888_to_y8(const uint8_t* src, int src_w,
                                        int src_h, uint8_t* dst,
                                        int dst_w, int dst_h) {
  return sentai_pxp_transform(src, src_w, src_h, SENTAI_PXP_FORMAT_RGB888,
                              dst, dst_w, dst_h, SENTAI_PXP_FORMAT_Y8);
}

// ---------------------------------------------------------------------
// PXP HW path: XRGB8888 (camera native) → Y8 luma (single-plane).
// Mirrors pxp_scale_xrgb_to_rgb but outputs kPXP_OutputPixelFormatY8 —
// the PXP computes the BT.601 luma internally so we do NOT write any
// scalar RGB→Y loop ourselves (see [[arm-hw-primitives-first]]).
// Used by sentai.aruco / sentai.calib (OP-S6-W1, OP-S6-W3) to feed the
// detector a Y8 buffer directly from the camera, no MP copy.
// Returns 0 on success.
// ---------------------------------------------------------------------
extern "C"
__attribute__((section(".sdram_text")))
int sentai_pxp_xrgb_to_y8(const uint8_t* src, int src_w, int src_h,
                          uint8_t* dst, int dst_w, int dst_h) {
  PxpHwGuard hw_guard;
  if (!hw_guard.locked) {
    return -11;
  }

  const bool yuv_mode = (sentai_camera_get_yuv_mode() != 0);
  pxp_ps_buffer_config_t ps_cfg;
  memset(&ps_cfg, 0, sizeof(ps_cfg));
  ps_cfg.pixelFormat = yuv_mode ? kPXP_PsPixelFormatYUV1P444
                                : kPXP_PsPixelFormatRGB888;
  ps_cfg.swapByte    = false;
  ps_cfg.bufferAddr  = (uint32_t)src;
  ps_cfg.bufferAddrU = 0;
  ps_cfg.bufferAddrV = 0;
  ps_cfg.pitchBytes  = (src_w + LINE_PADDING) * DEMO_CAMERA_BUFFER_BPP;

  pxp_output_buffer_config_t out_cfg;
  memset(&out_cfg, 0, sizeof(out_cfg));
  out_cfg.pixelFormat    = kPXP_OutputPixelFormatY8;   /* 8 bpp luma */
  out_cfg.interlacedMode = kPXP_OutputProgressive;
  out_cfg.buffer0Addr    = (uint32_t)dst;
  out_cfg.buffer1Addr    = 0;
  out_cfg.pitchBytes     = dst_w;                       /* 1 byte / px */
  out_cfg.width          = dst_w;
  out_cfg.height         = dst_h;

  const uint32_t dst_size = (uint32_t)(dst_w * dst_h);

#if (__CORTEX_M == 7)
  DCACHE_CleanInvalidateByRange((uint32_t)dst, dst_size);
#endif

  PXP_SetProcessSurfaceBufferConfig(DEMO_PXP, &ps_cfg);
  PXP_SetProcessSurfaceScaler(DEMO_PXP, src_w, src_h, dst_w, dst_h);
  PXP_SetProcessSurfacePosition(DEMO_PXP, 0, 0, dst_w - 1, dst_h - 1);
  PXP_SetAlphaSurfacePosition(DEMO_PXP, 0xFFFFU, 0xFFFFU, 0U, 0U);
  if (yuv_mode) {
    PXP_SetProcessSurfaceYUVFormat(DEMO_PXP, kPXP_PsYUVFormatYUV);
  }
  /* CSC1 is YUV->RGB only and RT1176 has no CSC2 (FSL_FEATURE_PXP_HAS_NO_CSC2):
   * in yuv_mode=1, YUV1P444->Y8 scales and outputs native Y straight through
   * with zero color math.  In yuv_mode=0 (XRGB8888), hardware BT.601 RGB->Y
   * is NOT supported (OUT=Y8 extracts channel [23:16] = R only). */
  PXP_EnableCsc1(DEMO_PXP, false);
  PXP_SetOutputBufferConfig(DEMO_PXP, &out_cfg);
  PXP_Start(DEMO_PXP);

  if (!sentai_pxp_wait_complete()) {
    SERR_LOG(SERR_CAM_PXP_TIMEOUT, __LINE__);
    return -7;
  }

#if (__CORTEX_M == 7)
  DCACHE_InvalidateByRange((uint32_t)dst, dst_size);
#endif
  return 0;
}

// ---------------------------------------------------------------------
extern volatile int g_sentai_pxp_block16;   /* defined with sentai_pxp_pack420_drop below */
// sentai_pxp_xyuv_to_yuv420 (s240/YUV420):  ONE PXP pass that splits the
// camera's native XYUV8888 frame into the two planes the dual-input
// YUV420 model wants:
//   y_dst  = Y  plane, src_w x src_h,     1 byte/px  -> model input[1]
//   uv_dst = UV plane, src_w/2 x src_h/2, 2 bytes/px -> model input[0]
// No CSC: the OV5640 already emitted YUV (the model's training color
// space), so we just repack + 2x2-subsample the chroma.  This replaces
// the 900 KB RGB tensor with a 460 KB YUV420 pair (Y 307 KB + UV 153 KB),
// which is HALF the TPU input transfer AND frees ~460 KB of OCRAM.
// Returns 0 on success.  dst dims are implied: Y = src, UV = src/2.
// ---------------------------------------------------------------------
extern "C"
__attribute__((section(".sdram_text")))
int sentai_pxp_xyuv_to_yuv420(const uint8_t* src, int src_w, int src_h,
                              uint8_t* y_dst, uint8_t* uv_dst) {
  PxpHwGuard hw_guard;
  if (!hw_guard.locked) {
    return -11;
  }

  pxp_ps_buffer_config_t ps_cfg;
  memset(&ps_cfg, 0, sizeof(ps_cfg));
  ps_cfg.pixelFormat = kPXP_PsPixelFormatYUV1P444;  /* 32-bit XYUV unpacked */
  ps_cfg.swapByte    = false;
  ps_cfg.bufferAddr  = (uint32_t)src;
  ps_cfg.bufferAddrU = 0;
  ps_cfg.bufferAddrV = 0;
  ps_cfg.pitchBytes  = (src_w + LINE_PADDING) * DEMO_CAMERA_BUFFER_BPP;

  pxp_output_buffer_config_t out_cfg;
  memset(&out_cfg, 0, sizeof(out_cfg));
  out_cfg.pixelFormat    = kPXP_OutputPixelFormatYUV2P420;  /* Y + interleaved UV */
  out_cfg.interlacedMode = kPXP_OutputProgressive;
  out_cfg.buffer0Addr    = (uint32_t)y_dst;    /* Y  plane */
  out_cfg.buffer1Addr    = (uint32_t)uv_dst;   /* UV plane (2x2 subsampled) */
  out_cfg.pitchBytes     = src_w;              /* Y pitch; UV derives internally */
  out_cfg.width          = src_w;
  out_cfg.height         = src_h;

  const uint32_t y_size  = (uint32_t)(src_w * src_h);
  const uint32_t uv_size = (uint32_t)((src_w / 2) * (src_h / 2) * 2);

#if (__CORTEX_M == 7)
  DCACHE_CleanInvalidateByRange((uint32_t)y_dst, y_size);
  DCACHE_CleanInvalidateByRange((uint32_t)uv_dst, uv_size);
#endif

  PXP_SetProcessSurfaceBufferConfig(DEMO_PXP, &ps_cfg);
  PXP_SetProcessSurfaceScaler(DEMO_PXP, src_w, src_h, src_w, src_h);  /* Y 1:1 */
  PXP_SetProcessSurfacePosition(DEMO_PXP, 0, 0, src_w - 1, src_h - 1);
  PXP_SetAlphaSurfacePosition(DEMO_PXP, 0xFFFFU, 0xFFFFU, 0U, 0U);
  /* Input is already YUV — no color-space conversion, just subsample. */
  PXP_SetProcessSurfaceYUVFormat(DEMO_PXP, kPXP_PsYUVFormatYUV);
  PXP_EnableCsc1(DEMO_PXP, false);
  PXP_SetOutputBufferConfig(DEMO_PXP, &out_cfg);
  /* EXP-s260: 16x16 processing blocks (see sentai_pxp_pack420_drop). */
  if (g_sentai_pxp_block16) PXP_SetProcessBlockSize(DEMO_PXP, kPXP_BlockSize16);
  PXP_Start(DEMO_PXP);

  const bool ok = sentai_pxp_wait_complete();
  if (g_sentai_pxp_block16) PXP_SetProcessBlockSize(DEMO_PXP, kPXP_BlockSize8);
  if (!ok) {
    SERR_LOG(SERR_CAM_PXP_TIMEOUT, __LINE__);
    return -7;
  }

#if (__CORTEX_M == 7)
  DCACHE_InvalidateByRange((uint32_t)y_dst, y_size);
  DCACHE_InvalidateByRange((uint32_t)uv_dst, uv_size);
#endif
  return 0;
}

// EXP-s260 / W24-T16 option B: the packed YUV420 camera buffer (EXP-s259:
// [C,Y1,Y2,0] per pixel pair, C = U on even rows / V on odd rows, i.e. a
// W/2 x H image of 32-bit pixels) is copied by the PXP as RGB888 (32-bit
// unpacked) -> RGB888P (24-bit packed), which simply drops the zero byte:
// dst = [C,Y1,Y2] per pixel pair = 1.5 bytes per camera pixel, the same byte
// count as the model's Y + UV planes.  No scaler, no CSC.  `w2` is the
// camera width / 2.  Returns 0 on success.
/* EXP-s260: PXP 16x16 processing blocks for the two camera repack passes.
 * Without the TPU running they cut the repack 30-40 % under CSI load (SXGA
 * true-30 byte-drop 32.5 -> 19.6 ms, legacy 62 -> 44 ms) with identical
 * output -- but WITH the Edge TPU streaming over USB the longer PXP bursts
 * starve the EHCI reads instead (build 1746: invoke 70 -> 77 ms, SXGA pipeline
 * 13.8 -> 12.5 fps, VGA 44 -> 42.5).  Default OFF (SDK 8x8); the knob
 * sentai.camera.pxp_block16(1) is for camera-only workloads / tests. */
volatile int g_sentai_pxp_block16 = 0;
extern "C" int sentai_pxp_set_block16(int on) { g_sentai_pxp_block16 = on ? 1 : 0; return g_sentai_pxp_block16; }
extern "C"
__attribute__((section(".sdram_text")))
int sentai_pxp_pack420_drop(const uint8_t* src, int w2, int h, uint8_t* dst) {
  PxpHwGuard hw_guard;
  if (!hw_guard.locked) {
    return -11;
  }

  pxp_ps_buffer_config_t ps_cfg;
  memset(&ps_cfg, 0, sizeof(ps_cfg));
  ps_cfg.pixelFormat = kPXP_PsPixelFormatRGB888;   /* 32-bit unpacked: B=C, G=Y1, R=Y2, X=0 */
  ps_cfg.swapByte    = false;
  ps_cfg.bufferAddr  = (uint32_t)src;
  ps_cfg.pitchBytes  = (uint32_t)w2 * 4u;

  pxp_output_buffer_config_t out_cfg;
  memset(&out_cfg, 0, sizeof(out_cfg));
  out_cfg.pixelFormat    = kPXP_OutputPixelFormatRGB888P;   /* 24-bit packed */
  out_cfg.interlacedMode = kPXP_OutputProgressive;
  out_cfg.buffer0Addr    = (uint32_t)dst;
  out_cfg.pitchBytes     = (uint32_t)w2 * 3u;
  out_cfg.width          = (uint16_t)w2;
  out_cfg.height         = (uint16_t)h;

  const uint32_t dst_size = (uint32_t)w2 * (uint32_t)h * 3u;
#if (__CORTEX_M == 7)
  DCACHE_CleanInvalidateByRange((uint32_t)dst, dst_size);
#endif
  PXP_SetProcessSurfaceBufferConfig(DEMO_PXP, &ps_cfg);
  PXP_SetProcessSurfaceScaler(DEMO_PXP, w2, h, w2, h);
  PXP_SetProcessSurfacePosition(DEMO_PXP, 0, 0, w2 - 1, h - 1);
  PXP_SetAlphaSurfacePosition(DEMO_PXP, 0xFFFFU, 0xFFFFU, 0U, 0U);
  PXP_EnableCsc1(DEMO_PXP, false);
  PXP_SetOutputBufferConfig(DEMO_PXP, &out_cfg);
  /* EXP-s260: 16x16 blocks = 16 source rows per block instead of 8 -> fewer
   * SDRAM page switches per byte while the CSI is writing at the same time.
   * Restored to 8x8 afterwards so the other PXP users keep their behaviour. */
  if (g_sentai_pxp_block16) PXP_SetProcessBlockSize(DEMO_PXP, kPXP_BlockSize16);
  PXP_Start(DEMO_PXP);
  const bool ok = sentai_pxp_wait_complete();
  if (g_sentai_pxp_block16) PXP_SetProcessBlockSize(DEMO_PXP, kPXP_BlockSize8);
  if (!ok) {
    SERR_LOG(SERR_CAM_PXP_TIMEOUT, __LINE__);
    return -7;
  }
#if (__CORTEX_M == 7)
  DCACHE_InvalidateByRange((uint32_t)dst, dst_size);
#endif
  return 0;
}
