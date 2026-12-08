// Cold-path media helpers: JPEG/RGB capture, detection overlay draw,
// cam_to_tensor, YUV420 diagnostic extract, and AIfES camera capture.
// Extracted from sentai_runtime.cc (WBS-s289).

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

extern "C" {
#include "third_party/nxp/rt1176-sdk/middleware/libjpeg/inc/jpeglib.h"
}
#undef FAR  // jpeglib defines FAR as empty, conflicts with NXP SDK struct field

#include "libs/base/filesystem.h"
#include "libs/libjpeg/jpeg.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"
#include "third_party/tflite-micro/tensorflow/lite/c/common.h"

#include "sentai_runtime_internal.h"

namespace {

// ---------------------------------------------------------------------------
// Draw buffer — stores last to_tensor RGB frame (before int8 quant)
// Max 640×640×3 = 1.2 MB in SDRAM
// Only populated when g_draw_capture_pending is set (by draw() call).
// This avoids a ~2-3ms memcpy on every frame in the critical inference path.
// ---------------------------------------------------------------------------
static constexpr int kMaxDrawPixels = 640 * 640 * 3;
static uint8_t g_draw_rgb[kMaxDrawPixels]
    __attribute__((section(".sdram_noinit")));   // EXP-s279: pixel scratch, not zeroed at boot
static int g_draw_w = 0, g_draw_h = 0;
static volatile bool g_draw_capture_pending = false;

// COCO 80 class names
static const char* const kCocoNames[80] = {
  "person","bicycle","car","motorcycle","airplane","bus","train","truck","boat",
  "traffic light","fire hydrant","stop sign","parking meter","bench","bird","cat",
  "dog","horse","sheep","cow","elephant","bear","zebra","giraffe","backpack",
  "umbrella","handbag","tie","suitcase","frisbee","skis","snowboard","sports ball",
  "kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket",
  "bottle","wine glass","cup","fork","knife","spoon","bowl","banana","apple",
  "sandwich","orange","broccoli","carrot","hot dog","pizza","donut","cake","chair",
  "couch","potted plant","bed","dining table","toilet","tv","laptop","mouse",
  "remote","keyboard","cell phone","microwave","oven","toaster","sink",
  "refrigerator","book","clock","vase","scissors","teddy bear","hair drier",
  "toothbrush"
};

// 10 distinct box colors (R, G, B)
static const uint8_t kBoxColors[10][3] = {
  {255,  56,  56}, { 56, 255,  56}, { 56,  56, 255},
  {255, 255,  56}, {255,  56, 255}, { 56, 255, 255},
  {255, 128,   0}, {  0, 128, 255}, {255,   0, 128},
  {128, 255,   0}
};

// 5×7 bitmap font — printable ASCII 32..126 (95 glyphs)
// Each glyph = 5 bytes (columns). Each byte: bit0 = top row, bit6 = bottom.
static const uint8_t kFont5x7[95][5] = {
  {0x00,0x00,0x00,0x00,0x00}, // 32 ' '
  {0x00,0x00,0x5F,0x00,0x00}, // 33 !
  {0x00,0x07,0x00,0x07,0x00}, // 34 "
  {0x14,0x7F,0x14,0x7F,0x14}, // 35 #
  {0x24,0x2A,0x7F,0x2A,0x12}, // 36 $
  {0x23,0x13,0x08,0x64,0x62}, // 37 %
  {0x36,0x49,0x55,0x22,0x50}, // 38 &
  {0x00,0x05,0x03,0x00,0x00}, // 39 '
  {0x00,0x1C,0x22,0x41,0x00}, // 40 (
  {0x00,0x41,0x22,0x1C,0x00}, // 41 )
  {0x08,0x2A,0x1C,0x2A,0x08}, // 42 *
  {0x08,0x08,0x3E,0x08,0x08}, // 43 +
  {0x00,0x50,0x30,0x00,0x00}, // 44 ,
  {0x08,0x08,0x08,0x08,0x08}, // 45 -
  {0x00,0x60,0x60,0x00,0x00}, // 46 .
  {0x20,0x10,0x08,0x04,0x02}, // 47 /
  {0x3E,0x51,0x49,0x45,0x3E}, // 48 0
  {0x00,0x42,0x7F,0x40,0x00}, // 49 1
  {0x42,0x61,0x51,0x49,0x46}, // 50 2
  {0x21,0x41,0x45,0x4B,0x31}, // 51 3
  {0x18,0x14,0x12,0x7F,0x10}, // 52 4
  {0x27,0x45,0x45,0x45,0x39}, // 53 5
  {0x3C,0x4A,0x49,0x49,0x30}, // 54 6
  {0x01,0x71,0x09,0x05,0x03}, // 55 7
  {0x36,0x49,0x49,0x49,0x36}, // 56 8
  {0x06,0x49,0x49,0x29,0x1E}, // 57 9
  {0x00,0x36,0x36,0x00,0x00}, // 58 :
  {0x00,0x56,0x36,0x00,0x00}, // 59 ;
  {0x00,0x08,0x14,0x22,0x41}, // 60 <
  {0x14,0x14,0x14,0x14,0x14}, // 61 =
  {0x41,0x22,0x14,0x08,0x00}, // 62 >
  {0x02,0x01,0x51,0x09,0x06}, // 63 ?
  {0x32,0x49,0x79,0x41,0x3E}, // 64 @
  {0x7E,0x11,0x11,0x11,0x7E}, // 65 A
  {0x7F,0x49,0x49,0x49,0x36}, // 66 B
  {0x3E,0x41,0x41,0x41,0x22}, // 67 C
  {0x7F,0x41,0x41,0x22,0x1C}, // 68 D
  {0x7F,0x49,0x49,0x49,0x41}, // 69 E
  {0x7F,0x09,0x09,0x01,0x01}, // 70 F
  {0x3E,0x41,0x41,0x51,0x32}, // 71 G
  {0x7F,0x08,0x08,0x08,0x7F}, // 72 H
  {0x00,0x41,0x7F,0x41,0x00}, // 73 I
  {0x20,0x40,0x41,0x3F,0x01}, // 74 J
  {0x7F,0x08,0x14,0x22,0x41}, // 75 K
  {0x7F,0x40,0x40,0x40,0x40}, // 76 L
  {0x7F,0x02,0x04,0x02,0x7F}, // 77 M
  {0x7F,0x04,0x08,0x10,0x7F}, // 78 N
  {0x3E,0x41,0x41,0x41,0x3E}, // 79 O
  {0x7F,0x09,0x09,0x09,0x06}, // 80 P
  {0x3E,0x41,0x51,0x21,0x5E}, // 81 Q
  {0x7F,0x09,0x19,0x29,0x46}, // 82 R
  {0x46,0x49,0x49,0x49,0x31}, // 83 S
  {0x01,0x01,0x7F,0x01,0x01}, // 84 T
  {0x3F,0x40,0x40,0x40,0x3F}, // 85 U
  {0x1F,0x20,0x40,0x20,0x1F}, // 86 V
  {0x7F,0x20,0x18,0x20,0x7F}, // 87 W
  {0x63,0x14,0x08,0x14,0x63}, // 88 X
  {0x03,0x04,0x78,0x04,0x03}, // 89 Y
  {0x61,0x51,0x49,0x45,0x43}, // 90 Z
  {0x00,0x00,0x7F,0x41,0x41}, // 91 [
  {0x02,0x04,0x08,0x10,0x20}, // 92 backslash
  {0x41,0x41,0x7F,0x00,0x00}, // 93 ]
  {0x04,0x02,0x01,0x02,0x04}, // 94 ^
  {0x40,0x40,0x40,0x40,0x40}, // 95 _
  {0x00,0x01,0x02,0x04,0x00}, // 96 `
  {0x20,0x54,0x54,0x54,0x78}, // 97 a
  {0x7F,0x48,0x44,0x44,0x38}, // 98 b
  {0x38,0x44,0x44,0x44,0x20}, // 99 c
  {0x38,0x44,0x44,0x48,0x7F}, //100 d
  {0x38,0x54,0x54,0x54,0x18}, //101 e
  {0x08,0x7E,0x09,0x01,0x02}, //102 f
  {0x08,0x14,0x54,0x54,0x3C}, //103 g
  {0x7F,0x08,0x04,0x04,0x78}, //104 h
  {0x00,0x44,0x7D,0x40,0x00}, //105 i
  {0x20,0x40,0x44,0x3D,0x00}, //106 j
  {0x00,0x7F,0x10,0x28,0x44}, //107 k
  {0x00,0x41,0x7F,0x40,0x00}, //108 l
  {0x7C,0x04,0x18,0x04,0x78}, //109 m
  {0x7C,0x08,0x04,0x04,0x78}, //110 n
  {0x38,0x44,0x44,0x44,0x38}, //111 o
  {0x7C,0x14,0x14,0x14,0x08}, //112 p
  {0x08,0x14,0x14,0x18,0x7C}, //113 q
  {0x7C,0x08,0x04,0x04,0x08}, //114 r
  {0x48,0x54,0x54,0x54,0x20}, //115 s
  {0x04,0x3F,0x44,0x40,0x20}, //116 t
  {0x3C,0x40,0x40,0x20,0x7C}, //117 u
  {0x1C,0x20,0x40,0x20,0x1C}, //118 v
  {0x3C,0x40,0x30,0x40,0x3C}, //119 w
  {0x44,0x28,0x10,0x28,0x44}, //120 x
  {0x0C,0x50,0x50,0x50,0x3C}, //121 y
  {0x44,0x64,0x54,0x4C,0x44}, //122 z
  {0x00,0x08,0x36,0x41,0x00}, //123 {
  {0x00,0x00,0x7F,0x00,0x00}, //124 |
  {0x00,0x41,0x36,0x08,0x00}, //125 }
  {0x10,0x08,0x08,0x10,0x08}, //126 ~
};

// Drawing helpers (operate on RGB888 buffer)
static inline void draw_pixel(uint8_t* buf, int bw, int bh,
                               int x, int y, uint8_t r, uint8_t g, uint8_t b) {
  if (x >= 0 && x < bw && y >= 0 && y < bh) {
    int off = (y * bw + x) * 3;
    buf[off] = r; buf[off+1] = g; buf[off+2] = b;
  }
}

static void draw_rect(uint8_t* buf, int bw, int bh,
                       int x1, int y1, int x2, int y2, int thick,
                       uint8_t r, uint8_t g, uint8_t b) {
  for (int t = 0; t < thick; t++) {
    for (int x = x1 - t; x <= x2 + t; x++) {
      draw_pixel(buf, bw, bh, x, y1 - t, r, g, b);
      draw_pixel(buf, bw, bh, x, y2 + t, r, g, b);
    }
    for (int y = y1 - t + 1; y < y2 + t; y++) {
      draw_pixel(buf, bw, bh, x1 - t, y, r, g, b);
      draw_pixel(buf, bw, bh, x2 + t, y, r, g, b);
    }
  }
}

static void draw_filled_rect(uint8_t* buf, int bw, int bh,
                               int x1, int y1, int x2, int y2,
                               uint8_t r, uint8_t g, uint8_t b) {
  for (int y = (y1 < 0 ? 0 : y1); y <= y2 && y < bh; y++)
    for (int x = (x1 < 0 ? 0 : x1); x <= x2 && x < bw; x++) {
      int off = (y * bw + x) * 3;
      buf[off] = r; buf[off+1] = g; buf[off+2] = b;
    }
}

static void draw_char(uint8_t* buf, int bw, int bh, int cx, int cy, char ch,
                       uint8_t r, uint8_t g, uint8_t b) {
  int idx = (int)ch - 32;
  if (idx < 0 || idx >= 95) idx = '?' - 32;
  const uint8_t* glyph = kFont5x7[idx];
  for (int col = 0; col < 5; col++) {
    uint8_t bits = glyph[col];
    for (int row = 0; row < 7; row++) {
      if (bits & (1 << row))
        draw_pixel(buf, bw, bh, cx + col, cy + row, r, g, b);
    }
  }
}

static void draw_string(uint8_t* buf, int bw, int bh, int sx, int sy,
                          const char* str, uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; str[i]; i++)
    draw_char(buf, bw, bh, sx + i * 6, sy, str[i], r, g, b);
}

}  // namespace

// ---------------------------------------------------------------------------
// Draw bounding boxes + labels on the last to_tensor() RGB frame, save JPEG.
// dets: flat array of n_dets × 6 int16: [x1,y1,x2,y2,conf_permil,class_id]
// ---------------------------------------------------------------------------
extern "C" int sentai_tpu_draw(const char* path,
                                const int16_t* dets, int n_dets,
                                int quality) {
  // Always request capture for the next cam_to_tensor frame.
  g_draw_capture_pending = true;
  if (g_draw_w == 0 || g_draw_h == 0) return -1;  // no frame saved yet

  int sz = g_draw_w * g_draw_h * 3;

  // Work on a copy so original is preserved for multiple draw() calls
  uint8_t* rgb = (uint8_t*)malloc(sz);
  if (!rgb) return -2;
  memcpy(rgb, g_draw_rgb, sz);

  for (int i = 0; i < n_dets; i++) {
    int x1   = dets[i*6 + 0];
    int y1   = dets[i*6 + 1];
    int x2   = dets[i*6 + 2];
    int y2   = dets[i*6 + 3];
    int conf = dets[i*6 + 4];
    int cls  = dets[i*6 + 5];

    int ci = cls % 10;
    uint8_t cr = kBoxColors[ci][0];
    uint8_t cg = kBoxColors[ci][1];
    uint8_t cb = kBoxColors[ci][2];

    // Draw bounding box (2px thick)
    draw_rect(rgb, g_draw_w, g_draw_h, x1, y1, x2, y2, 2, cr, cg, cb);

    // Build label: "class_name NN%"
    char label[40];
    const char* name = (cls >= 0 && cls < 80) ? kCocoNames[cls] : "?";
    snprintf(label, sizeof(label), "%s %d%%", name, conf / 10);

    int lw = (int)strlen(label) * 6 + 3;
    int lh = 10;
    int ly = (y1 - lh - 1 >= 0) ? y1 - lh - 1 : y1;  // above box, or inside

    // Colored background for label
    draw_filled_rect(rgb, g_draw_w, g_draw_h, x1, ly, x1 + lw, ly + lh,
                     cr, cg, cb);
    // Black text on colored background
    draw_string(rgb, g_draw_w, g_draw_h, x1 + 2, ly + 2, label, 0, 0, 0);
  }

  // JPEG compress and save
  int jpeg_buf_size = sz;
  if (jpeg_buf_size < 64 * 1024) jpeg_buf_size = 64 * 1024;
  uint8_t* jpeg_buf = (uint8_t*)malloc(jpeg_buf_size);
  int rc = -3;
  if (jpeg_buf) {
    unsigned long jpeg_size = coralmicro::JpegCompressRgb(
        rgb, g_draw_w, g_draw_h, quality,
        jpeg_buf, (unsigned long)jpeg_buf_size);
    if (jpeg_size > 0) {
      std::string data((const char*)jpeg_buf, jpeg_size);
      if (coralmicro::LfsUserWriteFile(path, data)) {
        printf("Draw: %dx%d saved %s (%lu bytes, %d dets)\r\n",
               g_draw_w, g_draw_h, path, jpeg_size, n_dets);
        rc = 0;
      }
    }
    free(jpeg_buf);
  }
  free(rgb);
  return rc;
}

/* REPL-only last-grabbed camera tag: updated exclusively by the 4
 * REPL-serialized capture functions (capture_rgb, capture_jpeg_yuv,
 * capture_jpeg, to_tensor_ex — all guarded by !sentai_detection_is_running()).
 * Never written by PrepTask, FlowTask, or any multi-task grabber. */
static int s_repl_last_grab_cam_id = -1;
extern "C" int sentai_cam_grabbed_id(void) { return s_repl_last_grab_cam_id; }

// Cold-path PXP mutex: serialises REPL/HTTP/AIfES callers of DEMO_PXP and
// shared cold-path scratch buffers (s_jpeg_rgb_buf, s_jpeg_*) when the
// detection pipeline is idle.
static StaticSemaphore_t s_cold_pxp_mutex_buf;
static SemaphoreHandle_t s_cold_pxp_mutex = nullptr;

static bool cold_pxp_try_lock(void) {
  if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) return true;
  if (!s_cold_pxp_mutex) {
    vTaskSuspendAll();
    if (!s_cold_pxp_mutex) {
      s_cold_pxp_mutex = xSemaphoreCreateMutexStatic(&s_cold_pxp_mutex_buf);
    }
    xTaskResumeAll();
  }
  if (!s_cold_pxp_mutex) return false;
  return xSemaphoreTake(s_cold_pxp_mutex, pdMS_TO_TICKS(500)) == pdTRUE;
}

static void cold_pxp_unlock(void) {
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && s_cold_pxp_mutex) {
    xSemaphoreGive(s_cold_pxp_mutex);
  }
}

struct ColdPxpGuard {
  bool locked;
  ColdPxpGuard() : locked(cold_pxp_try_lock()) {}
  ~ColdPxpGuard() {
    if (locked) cold_pxp_unlock();
  }
};

// s240/YUV420 Phase-3 diagnostic: grab the current (XYUV, yuv_mode=1) camera
// frame, split it into Y + UV planes via the PXP, and dump both raw to FS so
// the host can reconstruct grayscale/chroma images and confirm the extraction
// is clean.  Test buffers live in SDRAM (OCRAM is full); the production
// placement is Phase 4.  Returns 0 ok, <0 on grab/PXP/write failure.
extern "C" int sentai_yuv420_extract_test(const char* y_path, const char* uv_path) {
  static uint8_t s_y[640 * 480]      __attribute__((section(".sdram_bss"), aligned(32)));
  static uint8_t s_uv[320 * 240 * 2] __attribute__((section(".sdram_bss"), aligned(32)));
  if (sentai_detection_is_running()) return -10;  // pipeline owns PXP
  // The plane buffers are VGA-sized and the PXP pass needs XYUV rows: refuse
  // any other source geometry instead of dumping interleaved half rows (W24-T20).
  if (cam_src_w() != 640 || cam_src_h() != 480) return -5;
  if (cam_src_packed()) return -7;
  ColdPxpGuard pxp_guard;
  if (!pxp_guard.locked) return -11;
  if (sentai_detection_is_running()) return -10;
  uint8_t* raw = 0;
  int idx = sentai_cam_grab_latest(&raw);
  if (idx < 0 || !raw) return -1;
  int rc = sentai_pxp_xyuv_to_yuv420(raw, 640, 480, s_y, s_uv);
  sentai_cam_return_raw(idx);
  if (rc) return -2;
  if (y_path  && !sentai_fs_write(y_path,  s_y,  (int)sizeof(s_y)))  return -3;
  if (uv_path && !sentai_fs_write(uv_path, s_uv, (int)sizeof(s_uv))) return -4;
  return 0;
}

// Capture RGB frame via PXP hardware scaler. Returns 0 on success.
extern "C" int sentai_cam_capture_rgb(uint8_t* buf, int width, int height) {
  if (sentai_detection_is_running()) return -10;  // pipeline owns PXP
  if (!sentai_cam_is_initialized()) return -1;
  if (cam_src_packed()) return -7;   // frame is not XRGB (W24-T20)
  const int src_w = cam_src_w(), src_h = cam_src_h();   // runtime geometry
  if (width > src_w || height > src_h) return -5;
  ColdPxpGuard pxp_guard;
  if (!pxp_guard.locked) return -11;
  if (sentai_detection_is_running()) return -10;
  uint8_t* raw = nullptr;
  int cam_id = -1;
  TickType_t t0 = xTaskGetTickCount();
  int idx = sentai_cam_grab_latest_cam(&raw, &cam_id);
  TickType_t t1 = xTaskGetTickCount();
  if (idx < 0 || !raw) return -2;
  s_repl_last_grab_cam_id = cam_id;

  int rc = sentai_pxp_scale(raw, src_w, src_h,
                            buf, width, height);
  TickType_t t2 = xTaskGetTickCount();
  sentai_cam_return_raw(idx);
  printf("  [capture_rgb] drain=%ldms pxp=%ldms\r\n",
         (long)(t1 - t0), (long)(t2 - t1));
  return rc;
}

// Persistent RGB buffer in SDRAM — avoids allocating 2.7MB on every call.
// 32-byte aligned for Cortex-M7 PXP DMA cache-line safety.
static uint8_t s_jpeg_rgb_buf[DEMO_CAMERA_WIDTH * DEMO_CAMERA_HEIGHT * 3]
    __attribute__((section(".sdram_noinit"), aligned(32)));   // EXP-s279: pixel scratch, not zeroed at boot

// ---- EXP-s256: YUV 4:2:0 path -------------------------------------------
// The RT1176 PXP has no CSC2 (FSL_FEATURE_PXP_HAS_NO_CSC2), so RGB -> YCbCr
// cannot be done in hardware.  Instead the camera itself runs in native YUV
// (sentai.camera.yuv_mode(1) before init: OV5640 YUV 4:2:2 -> CSI stores
// XYUV8888) and the existing s240 PXP pass repacks that into a Y plane plus
// an interleaved UV plane with 2x2 chroma decimation -- no colour math at
// all.  A short integer pass splits UV into the Cb/Cr planes libjpeg's
// raw_data_in wants.  Same buffer family the Edge TPU YUV420 models use.
static uint8_t s_jpeg_y[DEMO_CAMERA_WIDTH * DEMO_CAMERA_HEIGHT]
    __attribute__((section(".sdram_bss"), aligned(32)));
static uint8_t s_jpeg_cbcr[DEMO_CAMERA_WIDTH * DEMO_CAMERA_HEIGHT / 2]
    __attribute__((section(".sdram_bss"), aligned(32)));
static uint8_t s_jpeg_cb[DEMO_CAMERA_WIDTH * DEMO_CAMERA_HEIGHT / 4]
    __attribute__((section(".sdram_bss"), aligned(32)));
static uint8_t s_jpeg_cr[DEMO_CAMERA_WIDTH * DEMO_CAMERA_HEIGHT / 4]
    __attribute__((section(".sdram_bss"), aligned(32)));

// Split interleaved CbCr (w/2 x h/2 pairs) into two planes: 4 pairs per
// 64-bit step, pure integer, ~1 ms for 640x480 on the M7.
static void cbcr_deinterleave(const uint8_t* cbcr, uint8_t* cb, uint8_t* cr, int pairs) {
  const uint32_t* s = (const uint32_t*)cbcr;
  int i = 0;
  for (; i + 2 <= pairs; i += 2) {
    uint32_t v = *s++;                        // Cb0 Cr0 Cb1 Cr1
    cb[i]     = (uint8_t)(v);
    cr[i]     = (uint8_t)(v >> 8);
    cb[i + 1] = (uint8_t)(v >> 16);
    cr[i + 1] = (uint8_t)(v >> 24);
  }
  for (; i < pairs; ++i) { cb[i] = cbcr[2 * i]; cr[i] = cbcr[2 * i + 1]; }
}

// Capture + JPEG through the YUV path (VGA XYUV frames only: the plane buffers
// above are 640x480 and the PXP split pass reads XYUV rows).
// Returns the JPEG size, or -1 camera off, -2 no frame, -5 source geometry is
// not 640x480, -6 frames are XRGB (use the RGB path), -7 packed YUV420 frames,
// -10 pipeline running.
extern "C" int sentai_cam_capture_jpeg_yuv(uint8_t* jpeg_buf, int jpeg_buf_size, int quality) {
  if (sentai_detection_is_running()) return -10;
  if (!sentai_cam_hw_is_initialized()) return -1;
  if (!sentai_camera_get_yuv_mode()) return -6;   // frames are XRGB: use the RGB path
  if (g_sentai_cam_packed420) return -7;          // W24-T20: [C,Y1,Y2,0] pairs, not XYUV
  const int w = DEMO_CAMERA_WIDTH, h = DEMO_CAMERA_HEIGHT;   // = sizeof the plane buffers
  if ((int)g_runtime_cam_w != w || (int)g_runtime_cam_h != h) return -5;   // SXGA: planes too small
  ColdPxpGuard pxp_guard;
  if (!pxp_guard.locked) return -11;
  if (sentai_detection_is_running()) return -10;
  uint8_t* raw = nullptr;
  int cam_id = -1;
  TickType_t t0 = xTaskGetTickCount();
  int idx = sentai_cam_grab_latest_cam(&raw, &cam_id);
  TickType_t t1 = xTaskGetTickCount();
  if (idx < 0 || !raw) return -2;
  s_repl_last_grab_cam_id = cam_id;
  int rc = sentai_pxp_xyuv_to_yuv420(raw, w, h, s_jpeg_y, s_jpeg_cbcr);
  sentai_cam_return_raw(idx);
  if (rc != 0) return rc;
  TickType_t t2 = xTaskGetTickCount();
  cbcr_deinterleave(s_jpeg_cbcr, s_jpeg_cb, s_jpeg_cr, (w / 2) * (h / 2));
  TickType_t t3 = xTaskGetTickCount();
  unsigned long used = coralmicro::JpegCompressYuv420(s_jpeg_y, s_jpeg_cb, s_jpeg_cr, w, h, quality,
                                                      (unsigned char*)jpeg_buf, (unsigned long)jpeg_buf_size);
  TickType_t t4 = xTaskGetTickCount();
  printf("  [capture_jpeg_yuv] drain=%ldms pxp=%ldms split=%ldms jpeg=%ldms total=%ldms\r\n",
         (long)(t1 - t0), (long)(t2 - t1), (long)(t3 - t2), (long)(t4 - t3), (long)(t4 - t0));
  return (int)used;
}

// Capture + JPEG compress. Returns JPEG size or negative error.
// Uses PXP hardware for XRGB8888→RGB888 conversion (+ optional scaling),
// then JpegCompressRgb for JPEG encoding.
extern "C" int sentai_cam_capture_jpeg(uint8_t* jpeg_buf, int jpeg_buf_size,
                                      int width, int height, int quality) {
  if (sentai_detection_is_running()) return -10;  // pipeline owns PXP
  if (!sentai_cam_is_initialized()) return -1;
  // Auto-route XYUV frames to the native YUV420 JPEG encoder so callers
  // (save_jpeg, jpeg(q), or C/C++ helpers) never encode XYUV bytes as green RGB.
  if (sentai_camera_get_yuv_mode() && sentai_cam_hw_is_initialized()) {
    return sentai_cam_capture_jpeg_yuv(jpeg_buf, jpeg_buf_size, quality);
  }
  // Source = the runtime sensor geometry (640x480 or 1280x960, W24-T11), not the
  // compile-time VGA constants: with those every SXGA capture failed with -5
  // (EXP-s266).  The RGB staging buffer holds 640x480x3, so the caller asks for
  // an output no larger than that (the MicroPython binding halves SXGA to VGA).
  const int src_w = cam_src_w();
  const int src_h = cam_src_h();
  if (width > src_w || height > src_h) return -5;
  if ((size_t)width * (size_t)height * 3u > sizeof(s_jpeg_rgb_buf)) return -6;
  if (cam_src_packed()) return -7;  // frame is not XRGB

  ColdPxpGuard pxp_guard;
  if (!pxp_guard.locked) return -11;
  if (sentai_detection_is_running()) return -10;
  uint8_t* raw = nullptr;
  int cam_id = -1;
  TickType_t t0 = xTaskGetTickCount();
  int idx = sentai_cam_grab_latest_cam(&raw, &cam_id);
  TickType_t t1 = xTaskGetTickCount();
  if (idx < 0 || !raw) return -2;
  s_repl_last_grab_cam_id = cam_id;

  // PXP hardware: XRGB8888 → packed RGB888 (with optional scaling)
  int rc = sentai_pxp_scale(raw, src_w, src_h,
                            s_jpeg_rgb_buf, width, height);
  TickType_t t2 = xTaskGetTickCount();
  sentai_cam_return_raw(idx);
  if (rc != 0) return rc;

  // JPEG encode the RGB888 buffer
  unsigned long used = coralmicro::JpegCompressRgb(
      s_jpeg_rgb_buf, width, height, quality,
      (unsigned char*)jpeg_buf, (unsigned long)jpeg_buf_size);
  TickType_t t3 = xTaskGetTickCount();

  printf("  [capture_jpeg] drain=%ldms pxp=%ldms jpeg=%ldms total=%ldms (%dx%d)\r\n",
         (long)(t1 - t0), (long)(t2 - t1), (long)(t3 - t2), (long)(t3 - t0),
         width, height);
  return (int)used;
}

// Capture RGB via PXP and feed directly into TPU input tensor.
// If save_path is non-NULL, save a JPEG of the scaled frame before int8 quant.
extern "C" int sentai_cam_to_tensor_ex(const char* save_path, int quality) {
  if (sentai_detection_is_running()) return -10;  // pipeline owns PXP+tensor
  if (!sentai_cam_is_initialized()) return -1;
  int w = 0, h = 0, ch = 0, input_type = 0, input_zp = 0;
  uint8_t* tensor_buf = nullptr;
  const int info_rc = sentai_get_tensor_info(&w, &h, &ch, &tensor_buf, &input_type, &input_zp);
  if (info_rc == -1) return -3;
  if (info_rc < 0) return -4;
  int total_pixels = h * w * ch;

  if (cam_src_packed()) return -7;   // frame is not XRGB (W24-T20)
  const int src_w = cam_src_w(), src_h = cam_src_h();   // runtime geometry
  TickType_t t_start = xTaskGetTickCount();
  TickType_t t_frame = t_start;
  TickType_t t_pxp = t_start;
  {
    ColdPxpGuard pxp_guard;
    if (!pxp_guard.locked) return -11;
    if (sentai_detection_is_running()) return -10;
    uint8_t* raw = nullptr;
    int cam_id = -1;
    int idx = sentai_cam_grab_latest_cam(&raw, &cam_id);
    t_frame = xTaskGetTickCount();
    if (idx < 0 || !raw) return -2;
    s_repl_last_grab_cam_id = cam_id;
    int rc = sentai_pxp_scale(raw, src_w, src_h,
                              tensor_buf, w, h);
    sentai_cam_return_raw(idx);
    t_pxp = xTaskGetTickCount();
    if (rc != 0) return rc;
  }

  // Save RGB frame for draw() BEFORE int8 quantization destroys the data.
  // Only copy when draw() has been called (sets g_draw_capture_pending).
  // Skipping this saves ~2-3ms per frame on the critical inference path.
  if (g_draw_capture_pending && total_pixels <= kMaxDrawPixels) {
    memcpy(g_draw_rgb, tensor_buf, total_pixels);
    g_draw_w = w;
    g_draw_h = h;
    g_draw_capture_pending = false;
  }

  // Optionally save JPEG of the scaled RGB frame (before int8 quantization)
  if (save_path && save_path[0]) {
    int jpeg_buf_size = w * h * ch;  // worst-case size
    if (jpeg_buf_size < 64 * 1024) jpeg_buf_size = 64 * 1024;
    uint8_t* jpeg_buf = (uint8_t*)malloc(jpeg_buf_size);
    if (jpeg_buf) {
      unsigned long jpeg_size = coralmicro::JpegCompressRgb(
          tensor_buf, w, h, quality,
          jpeg_buf, (unsigned long)jpeg_buf_size);
      if (jpeg_size > 0) {
        std::string jpeg_data((const char*)jpeg_buf, jpeg_size);
        if (coralmicro::LfsUserWriteFile(save_path, jpeg_data)) {
          printf("Saved %dx%d JPEG to %s (%lu bytes)\r\n", w, h, save_path, jpeg_size);
        } else {
          printf("JPEG save failed: %s\r\n", save_path);
        }
      }
      free(jpeg_buf);
    }
  }

  // If model expects int8 input, apply quantization offset.
  TickType_t t_quant_start = xTaskGetTickCount();
  if (input_type == kTfLiteInt8) {
    sentai_quant_uint8_to_int8(tensor_buf, total_pixels, input_zp);
  }
  TickType_t t_end = xTaskGetTickCount();
  printf("[to_tensor] frame=%ldms pxp=%ldms quant=%ldms total=%ldms (%dx%d)\r\n",
         (long)(t_frame - t_start), (long)(t_pxp - t_frame),
         (long)(t_end - t_quant_start), (long)(t_end - t_start), w, h);
  return 0;
}

extern "C" int sentai_cam_to_tensor(void) {
  return sentai_cam_to_tensor_ex(NULL, 75);
}

// ===================== AIfES sensor capture functions =====================

// Capture camera frame for AIfES, resize to w×h, output as RGB or grayscale.
// Uses static 32-byte-aligned s_jpeg_rgb_buf under ColdPxpGuard (zero heap,
// DMA cache-line safe) and refuses while the detection pipeline owns PXP.
// Returns: bytes written, or negative on error.
extern "C" int sentai_aifes_capture_camera(uint8_t* out, int w, int h, int grayscale) {
  if (sentai_detection_is_running()) return -10;  // pipeline owns PXP
  if (!sentai_cam_is_initialized()) return -1;
  if (!out || w <= 0 || h <= 0) return -3;
  if (cam_src_packed()) return -7;   // frame is not XRGB (W24-T20)
  const int src_w = cam_src_w(), src_h = cam_src_h();   // runtime geometry
  if (w > src_w || h > src_h) return -5;
  const size_t rgb_bytes = (size_t)w * (size_t)h * 3u;
  if (rgb_bytes > sizeof(s_jpeg_rgb_buf)) return -6;

  ColdPxpGuard pxp_guard;
  if (!pxp_guard.locked) return -11;
  if (sentai_detection_is_running()) return -10;

  // Capture raw frame
  uint8_t* raw = nullptr;
  int idx = sentai_cam_grab_latest(&raw);
  if (idx < 0 || !raw) return -2;

  // Always scale into 32-byte-aligned static s_jpeg_rgb_buf so PXP DMA cache
  // maintenance never touches caller's adjacent cache lines and uses zero heap.
  int rc = sentai_pxp_scale(raw, src_w, src_h,
                            s_jpeg_rgb_buf, w, h);
  sentai_cam_return_raw(idx);
  if (rc != 0) return rc;

  if (grayscale) {
    // Convert RGB to grayscale: Y = 0.299R + 0.587G + 0.114B
    const int n = w * h;
    for (int i = 0; i < n; i++) {
      int r = s_jpeg_rgb_buf[i * 3];
      int g = s_jpeg_rgb_buf[i * 3 + 1];
      int b = s_jpeg_rgb_buf[i * 3 + 2];
      out[i] = (uint8_t)((r * 77 + g * 150 + b * 29) >> 8);
    }
    return n;
  } else {
    memcpy(out, s_jpeg_rgb_buf, rgb_bytes);
    return (int)rgb_bytes;
  }
}
