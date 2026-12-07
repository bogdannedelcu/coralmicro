/*
 * Copyright 2022 Google LLC
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "libs/camera/camera.h"
#include "examples/sentai_runtime/sentai_error.h"

#include "camera.h"
#include "libs/base/check.h"
#include "libs/base/gpio.h"
#include "libs/pmic/pmic.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_csi.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_lpi2c.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_lpi2c_freertos.h"

#include "fsl_gpio.h"
#include "fsl_csi.h"
#include "fsl_mipi_csi2rx.h"
#include "fsl_camera.h"
#include "camera_support.h"
#include "fsl_camera_receiver.h"
#include "fsl_camera_device.h"
#include "fsl_csi_camera_adapter.h"
#include "fsl_ov5640.h"

// C-linkage globals owned by camera_support.c — referenced from
// HandleFrameRequest below.  Declared at file scope (outside the
// coralmicro namespace) so the linker matches them in C linkage.
extern "C" {
    extern volatile uint8_t  g_cam_buf_id[];        // ISR-side per-buffer tag
    extern volatile uint8_t  g_cam_buf_id_task[];
    extern volatile int      g_cam_last_completed_id;
    status_t sentai_csi_get_full_buffer_cam(uint32_t* buffer, uint8_t* cam);   // camera_support.c, SDK patch 0014
    extern volatile uint32_t g_cam_buf_task_writes;
    extern volatile uint32_t g_cam_buf_task_unknown;
    extern volatile int      g_cam_current_id;       // build #946 — sync from task ctx
    // W24-T20: runtime sensor geometry + receiver width divisor (camera_support.c).
    // EXP-s281 (2026-12-06): m_ncamera (0x82000000..0x83FFFFFF) is now a real
    // non-cacheable region (board.c: MPU region 9 covers only the lower 32 MB,
    // the upper half falls to region 1, normal non-cacheable), so buffers there
    // get no cache maintenance.  A frame buffer below 0x82000000 (none today)
    // still gets it, and then it must cover the whole live frame: g_runtime_cam_h rows of (g_runtime_cam_w / g_sentai_csi_wdiv) * 4 B.
    // Sized by the compile-time VGA constants it covered only rows 0..239 of an
    // SXGA frame and every CPU reader of the rows above could see stale lines.
    extern volatile uint32_t g_runtime_cam_w;
    extern volatile uint32_t g_runtime_cam_h;
    extern volatile uint32_t g_sentai_csi_wdiv;
}
#include "fsl_pxp.h"

// Bytes the CSI writes per frame in the current mode (W24-T20).  Bounded by the
// CAM_MAX slot so a bad divisor cannot make the cache loop run past the buffer.
static inline uint32_t LiveFrameBytes(void) {
  const uint32_t wdiv = (g_sentai_csi_wdiv == 0u) ? 1u : g_sentai_csi_wdiv;
  uint32_t bytes = g_runtime_cam_h * ((g_runtime_cam_w / wdiv) + LINE_PADDING) * DEMO_CAMERA_BUFFER_BPP;
#if defined(CAM_MAX_HEIGHT)
  const uint32_t slot = CAM_MAX_HEIGHT * (CAM_MAX_WIDTH + LINE_PADDING) * CAM_MAX_BUFFER_BPP;
#else
  const uint32_t slot = 960u * (1280u + LINE_PADDING) * 4u;   // cm4 TU: camera_support.h has no CAM_MAX_*
#endif
  if (bytes == 0u || bytes > slot) bytes = slot;
  return bytes;
}

/*******************************************************************************
 * Definitions
 ******************************************************************************/

#ifdef CPU_MIMXRT1176CVM8A_cm4
#undef DEMO_CAMERA_BUFFER_COUNT
#define DEMO_CAMERA_BUFFER_COUNT 1

#undef DEMO_CAMERA_BUFFER_BPP
#define DEMO_CAMERA_BUFFER_BPP 1
#endif

// #define DBG_OUTPUT(...)  printf(__VA_ARGS__)
#define DBG_OUTPUT(...)

// #define DEBUG_LINE()  printf("D:%s:%d\n", __FILE__, __LINE__)

#ifdef CPU_MIMXRT1176CVM8A_cm4
uint8_t pxp_buffer[1];
#else
// __attribute__((section("NonCacheableCamera,\"aw\",%nobits @")))
// __attribute__((aligned(DEMO_CAMERA_BUFFER_ALIGN)))
// uint8_t
//     pxp_buffer[DEMO_CAMERA_HEIGHT][(DEMO_CAMERA_WIDTH + LINE_PADDING) * 3];
uint8_t pxp_buffer[1];
#endif

#if (__CORTEX_M == 7)
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/cm7/fsl_cache.h"
#elif (__CORTEX_M == 4)
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/cm4/fsl_cache.h"
#endif

// Camera MUX
// TODO: Interchange these values when the enclosure details are clear
#include "cam_mux.h"
/* Local aliases kept only for the existing call sites below; all new
 * code should use the CAM_MUX_LEVEL_* names from cam_mux.h directly. */
#define MUX_BACK_CAMERA  CAM_MUX_LEVEL_BACK
#define MUX_FRONT_CAMERA CAM_MUX_LEVEL_FRONT

#include <cstring>
#include <memory>

status_t BOARD_Camera_I2C_SendSCCB(
    uint8_t deviceAddress, uint32_t subAddress, uint8_t subAddressSize, const uint8_t *txBuff, uint8_t txBuffSize)
{
  return coralmicro::CameraTask::GetSingleton()->Write(
        subAddress, txBuff, txBuffSize) ? kStatus_Success : !kStatus_Success;
}

status_t BOARD_Camera_I2C_ReceiveSCCB(
    uint8_t deviceAddress, uint32_t subAddress, uint8_t subAddressSize, uint8_t *rxBuff, uint8_t rxBuffSize)
{
  return coralmicro::CameraTask::GetSingleton()->Read(subAddress, &rxBuff[0]) ? kStatus_Success : !kStatus_Success;
}

void BOARD_PullCameraResetPin(bool pullUp)
{
  printf("BOARD_PullCameraResetPin:%d\n", pullUp);
  coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kCamReset, pullUp);
  coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kCamReset2, pullUp);
}

void BOARD_PullCameraPowerDownPin(bool pullUp)
{
  printf("BOARD_PullCameraPowerDownPin:%d\n", pullUp);
  coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kCamPwrDn, pullUp);
  coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kCamPwrDn2, pullUp);
}

namespace coralmicro {
namespace {
constexpr uint8_t kCameraAddress = 0x3c;
constexpr int kFramebufferCount = DEMO_CAMERA_BUFFER_COUNT;
constexpr uint8_t kModelIdHExpected = 0x56;
constexpr uint8_t kModelIdLExpected = 0x40;

constexpr float kRedCoefficient = .2126;
constexpr float kGreenCoefficient = .7152;
constexpr float kBlueCoefficient = .0722;
constexpr float kUint8Max = 255.0;

// Control whether the camera driver toggles board LEDs for status/debug.
// Set both to false to prevent any LED changes from the camera task.
static constexpr bool kCameraUseStatusLed = false;
static constexpr bool kCameraUseUserLed = false;

static void Rgb8888ToRgb(const uint8_t* in, uint8_t* out, int width, int height, int line_padding=LINE_PADDING) {
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
  // BGRA to RGB: swap red and blue channels
  out[(x * 3) + (y * width * 3) + 0] = in[(x * 4) + (y * (width + line_padding) * 4) + 2]; // R
  out[(x * 3) + (y * width * 3) + 1] = in[(x * 4) + (y * (width + line_padding) * 4) + 1]; // G
  out[(x * 3) + (y * width * 3) + 2] = in[(x * 4) + (y * (width + line_padding) * 4) + 0]; // B
    }
  }
}

__attribute__((unused))  // legacy software path; PXP does this conversion now
static void Rgb888ToRgb(const uint8_t* in, uint8_t* out, int width, int height, int line_padding=LINE_PADDING) {
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      // BGRA - BGR
      out[(x * 3) + (y * width * 3) + 0] = in[(x * 3) + (y * (width + line_padding) * 3) + 0];
      out[(x * 3) + (y * width * 3) + 1] = in[(x * 3) + (y * (width + line_padding) * 3) + 1];
      out[(x * 3) + (y * width * 3) + 2] = in[(x * 3) + (y * (width + line_padding) * 3) + 2];
    }
  }
}

} // namespace

int CameraFormatBpp(CameraFormat fmt) {
  switch (fmt) {
    case CameraFormat::kRgb:
      return 3;
    case CameraFormat::kRaw:
    case CameraFormat::kY8:
      return 1;
  }
  return 0;
}

void ResizeNearestNeighbor(const uint8_t* src, int src_w, int src_h,
                           uint8_t* dst, int dst_w, int dst_h, int comps,
                           bool preserve_aspect) {
  int src_p = src_w * comps;
  int dst_p = dst_w * comps;
  float ratio_src = (float)src_w / src_h;
  float ratio_dst = (float)dst_w / dst_h;
  int scaled_w =
      preserve_aspect
          ? (ratio_dst > ratio_src ? src_w * (float)dst_h / src_h : dst_w)
          : dst_w;
  int scaled_h =
      preserve_aspect
          ? (ratio_dst > ratio_src ? dst_h : src_h * (float)dst_w / src_w)
          : dst_h;
  float ratio_x = (float)src_w / scaled_w;
  float ratio_y = (float)src_h / scaled_h;

  for (int y = 0; y < dst_h; y++) {
    if (y >= scaled_h) {
      std::memset(dst, 0, dst_p);
      dst += dst_p;
      continue;
    }

    int offset_y = static_cast<int>(y * ratio_y) * src_p;
    for (int x = 0; x < dst_w; x++) {
      int offset_x = static_cast<int>(x * ratio_x) * comps;
      const uint8_t* src_y = src + offset_y;
      for (int i = 0; i < comps; i++) {
        *dst++ = x < scaled_w ? src_y[offset_x + i] : 0;
      }
    }
  }
}

template <typename Callback>
void BayerInternal(const uint8_t* camera_raw, int width, int height,
                   CameraFilterMethod filter, Callback callback) {
  if (filter == CameraFilterMethod::kNearestNeighbor) {
    bool blue = true, green = false;
    for (int y = 2; y < height - 2; y++) {
      int start = green ? 3 : 2;
      for (int x = start; x < width - 2; x += 2) {
        int g1x = x + 1, g1y = y;
        int g2x = x + 2, g2y = y + 1;
        int r1x, r1y, r2x, r2y;
        int b1x, b1y, b2x, b2y;
        if (blue) {
          r1x = r2x = x + 1;
          r1y = r2y = y + 1;
          b1x = x;
          b1y = y;
          b2x = x + 2;
          b2y = y;
        } else {
          r1x = x;
          r1y = y;
          r2x = x + 2;
          r2y = y;
          b1x = b2x = x + 1;
          b1y = b2y = y + 1;
        }
        uint8_t r1 = camera_raw[r1x + (r1y * width)];
        uint8_t g1 = camera_raw[g1x + (g1y * width)];
        uint8_t b1 = camera_raw[b1x + (b1y * width)];
        uint8_t r2 = camera_raw[r2x + (r2y * width)];
        uint8_t g2 = camera_raw[g2x + (g2y * width)];
        uint8_t b2 = camera_raw[b2x + (b2y * width)];
        callback(x, y, r1, g1, b1);
        callback(x + 1, y, r2, g2, b2);
      }
      blue = !blue;
      green = !green;
    }
  } else if (filter == CameraFilterMethod::kBilinear) {
    int bayer_stride = width;

    size_t bayer_offset = 0;
    for (int y = 2; y < height - 2; y++) {
      bool odd_row = y & 1;
      int x = 1;
      size_t bayer_end = bayer_offset + (width - 2);

      if (odd_row) {
        uint8_t r = (static_cast<uint32_t>(camera_raw[bayer_offset + 1]) +
                     static_cast<uint32_t>(
                         camera_raw[bayer_offset + (bayer_stride * 2 + 1)]) +
                     1) >>
                    1;
        uint8_t b =
            (static_cast<uint32_t>(camera_raw[bayer_offset + bayer_stride]) +
             static_cast<uint32_t>(
                 camera_raw[bayer_offset + (bayer_stride + 2)]) +
             1) >>
            1;
        uint8_t g = camera_raw[bayer_offset + (bayer_stride + 1)];
        callback(x, y, r, g, b);
        bayer_offset += 1;
        ++x;
      }

      while (bayer_offset <= (bayer_end - 2)) {
        uint8_t r1 = 0, g1 = 0, b1 = 0, r2 = 0, g2 = 0, b2 = 0;
        uint8_t t0 = (static_cast<uint32_t>(camera_raw[bayer_offset]) +
                      static_cast<uint32_t>(camera_raw[bayer_offset + 2]) +
                      static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride * 2)]) +
                      static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride * 2 + 2)]) +
                      2) >>
                     2;
        g1 = (static_cast<uint32_t>(camera_raw[bayer_offset + 1]) +
              static_cast<uint32_t>(camera_raw[bayer_offset + bayer_stride]) +
              static_cast<uint32_t>(
                  camera_raw[bayer_offset + (bayer_stride + 2)]) +
              static_cast<uint32_t>(
                  camera_raw[bayer_offset + (bayer_stride * 2 + 1)]) +
              2) >>
             2;
        uint8_t t1 = (static_cast<uint32_t>(camera_raw[bayer_offset + 2]) +
                      static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride * 2 + 2)]) +
                      1) >>
                     1;
        uint8_t t2 = (static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride + 1)]) +
                      static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride + 3)]) +
                      1) >>
                     1;
        uint8_t t3 = camera_raw[bayer_offset + (bayer_stride + 1)];
        g2 = camera_raw[bayer_offset + (bayer_stride + 2)];
        if (odd_row) {
          r1 = t0;
          b1 = t3;

          r2 = t1;
          b2 = t2;
        } else {
          b1 = t0;
          r1 = t3;

          b2 = t1;
          r2 = t2;
        }
        callback(x, y, r1, g1, b1);
        callback(x + 1, y, r2, g2, b2);
        bayer_offset += 2;
        x += 2;
      }

      while (bayer_offset < bayer_end) {
        uint8_t t0 = (static_cast<uint32_t>(camera_raw[bayer_offset]) +
                      static_cast<uint32_t>(camera_raw[bayer_offset + 2]) +
                      static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride * 2)]) +
                      static_cast<uint32_t>(
                          camera_raw[bayer_offset + (bayer_stride * 2 + 2)]) +
                      2) >>
                     2;
        uint8_t g =
            (static_cast<uint32_t>(camera_raw[bayer_offset + 1]) +
             static_cast<uint32_t>(camera_raw[bayer_offset + bayer_stride]) +
             static_cast<uint32_t>(
                 camera_raw[bayer_offset + (bayer_stride + 2)]) +
             static_cast<uint32_t>(
                 camera_raw[bayer_offset + (bayer_stride * 2 + 1)]) +
             2) >>
            2;
        uint8_t t1 = camera_raw[bayer_offset + bayer_stride + 1];
        if (odd_row) {
          callback(x, y, t0, g, t1);
        } else {
          callback(x, y, t1, g, t0);
        }
        bayer_offset += 1;
        ++x;
      }

      bayer_offset += 2;
    }
  }
}

void RotateXY(CameraRotation rotation, int in_x, int in_y, int* out_x,
              int* out_y) {
  CHECK(out_x);
  CHECK(out_y);

  // Short-circuit for no rotation
  if (rotation == CameraRotation::k0) {
    *out_x = in_x;
    *out_y = in_y;
    return;
  }

  // Shift our coordinates so that the center of the image is 0,0
  in_x = in_x - (CameraTask::kWidth / 2);
  in_y = in_y - (CameraTask::kHeight / 2);

  // Simple rotation around origin
  switch (rotation) {
    case CameraRotation::k90:
      *out_x = -in_y;
      *out_y = in_x;
      break;
    case CameraRotation::k180:
      *out_x = -in_x;
      *out_y = -in_y;
      break;
    case CameraRotation::k270:
      *out_x = in_y;
      *out_y = -in_x;
      break;
    case CameraRotation::k0:
    default:
      CHECK(false);
  }

  // Undo coordinate space shift
  *out_x = *out_x + (CameraTask::kWidth / 2);
  *out_y = *out_y + (CameraTask::kHeight / 2);
  CHECK(*out_x >= 0);
  CHECK(*out_x < static_cast<int>(CameraTask::kWidth));
  CHECK(*out_y >= 0);
  CHECK(*out_y < static_cast<int>(CameraTask::kHeight));
}

void BayerToRgb(const uint8_t* camera_raw, uint8_t* camera_rgb, int width,
                int height, CameraFilterMethod filter,
                CameraRotation rotation) {
  std::memset(camera_rgb, 0, width * height * 3);
  BayerInternal(camera_raw, width, height, filter,
                [camera_rgb, width, height, rotation](int x, int y, uint8_t r,
                                                      uint8_t g, uint8_t b) {
                  int rot_x, rot_y;
                  RotateXY(rotation, x, y, &rot_x, &rot_y);
                  camera_rgb[(rot_x * 3) + (rot_y * width * 3) + 0] = r;
                  camera_rgb[(rot_x * 3) + (rot_y * width * 3) + 1] = g;
                  camera_rgb[(rot_x * 3) + (rot_y * width * 3) + 2] = b;
                });
}

void BayerToGrayscale(const uint8_t* camera_raw, uint8_t* camera_grayscale,
                      int width, int height, CameraFilterMethod filter,
                      CameraRotation rotation) {
  BayerInternal(camera_raw, width, height, filter,
                [camera_grayscale, width, height, rotation](
                    int x, int y, uint8_t r, uint8_t g, uint8_t b) {
                  int rot_x, rot_y;
                  RotateXY(rotation, x, y, &rot_x, &rot_y);
                  float r_f = static_cast<float>(r) / kUint8Max;
                  float g_f = static_cast<float>(g) / kUint8Max;
                  float b_f = static_cast<float>(b) / kUint8Max;
                  camera_grayscale[rot_x + (rot_y * width)] =
                      static_cast<uint8_t>(((kRedCoefficient * r_f * r_f) +
                                            (kGreenCoefficient * g_f * g_f) +
                                            (kBlueCoefficient * b_f * b_f)) *
                                           kUint8Max);
                });
}

void RgbToGrayscale(const uint8_t* camera_rgb, uint8_t* camera_grayscale,
                    int width, int height) {
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      float r_f =
          static_cast<float>(camera_rgb[(x * 3) + (y * width * 3) + 0]) /
          kUint8Max;
      float g_f =
          static_cast<float>(camera_rgb[(x * 3) + (y * width * 3) + 1]) /
          kUint8Max;
      float b_f =
          static_cast<float>(camera_rgb[(x * 3) + (y * width * 3) + 2]) /
          kUint8Max;
      camera_grayscale[x + (y * width)] = static_cast<uint8_t>(
          ((kRedCoefficient * r_f * r_f) + (kGreenCoefficient * g_f * g_f) +
           (kBlueCoefficient * b_f * b_f)) *
          kUint8Max);
    }
  }
}

int CameraTask::GetRawFrame(uint8_t** buffer) {
  if (!enabled_) {
    *buffer = nullptr;
    return -1;
  }
  int index = GetFrame(buffer, true);
  if (!*buffer) return -1;
  return index;
}

int CameraTask::TryGetRawFrame(uint8_t** buffer) {
  if (!enabled_) {
    *buffer = nullptr;
    return -1;
  }
  int index = GetFrame(buffer, false);
  if (index < 0 || !*buffer) {
    *buffer = nullptr;
    return -1;
  }
  return index;
}

void CameraTask::ReturnRawFrame(int index) {
  ReturnFrame(index);
}

bool CameraTask::GetFrame(const std::vector<CameraFrameFormat>& fmts) {
  if (!enabled_) {
    printf("Camera is not enabled, cannot capture frame.\r\n");
    return false;
  }

  // if (mode_ == CameraMode::kTrigger && !GpioGet(Gpio::kCameraTrigger)) {
  //   printf("Camera is in trigger mode but was never triggered\r\n");
  //   return false;
  // }

  bool ret = true;
  static uint8_t* raw = nullptr;
  int index = 0;

  // if (raw == nullptr)

  // GpioSet(Gpio::kCameraTrigger, false);
  index = GetFrame(&raw, true);

  if (!raw) {
    printf("No frame!!!\r\n");
    return false;
  }

  // if (mode_ == CameraMode::kTrigger) {
  //   GpioSet(Gpio::kCameraTrigger, false);
  // }

  for (const CameraFrameFormat& fmt : fmts) {
    DBG_OUTPUT("F%d:%dx%d\n", index, kWidth, kHeight);
    // std::memcpy(fmt.buffer, raw, kWidth * kHeight * 4);
    Rgb8888ToRgb(raw, fmt.buffer, fmt.width, fmt.height);

    ret = true;
    break;
  }

  GetSingleton()->ReturnFrame(index);
  return ret;
}

bool CameraTask::Read(uint16_t reg, uint8_t* val) {
  lpi2c_master_transfer_t transfer;
  transfer.flags = kLPI2C_TransferDefaultFlag;
  transfer.slaveAddress = kCameraAddress;
  transfer.direction = kLPI2C_Read;
  transfer.subaddress = static_cast<uint16_t>(reg);
  transfer.subaddressSize = sizeof(reg);
  transfer.data = val;
  transfer.dataSize = sizeof(*val);

  // Read from the detected camera(s); cam0's value wins when both answer
  // (same sensor type, same register map).  A bus whose camera was not
  // detected at power-on is skipped so it cannot mask the live one.
  const uint8_t mask = detected_mask_ ? detected_mask_ : 0x3u;
  status_t status2 = (mask & 2u) ? LPI2C_RTOS_Transfer(i2c_handle2_, &transfer)
                                 : kStatus_Success;
  status_t status1 = (mask & 1u) ? LPI2C_RTOS_Transfer(i2c_handle_, &transfer)
                                 : kStatus_Success;

  DBG_OUTPUT("Rx|0x%04X=0x%02X|(s1: %ld)(s2:%ld)\n", reg, val[0], status1, status2);
  if (status1 != kStatus_Success || status2 != kStatus_Success) {
    // Cold path (failures only): names the register + per-bus LPI2C status
    // so a NACK on one camera bus is visible without the DBG build.
    printf("[CAM] R 0x%04X FAIL s1=%ld s2=%ld\r\n", reg, (long)status1,
           (long)status2);
    SERR_LOG(SERR_CAM_I2C_FAIL,
             ((status1 != kStatus_Success ? 1u : 2u) << 8) | (reg >> 8));
  }

  return status1 == kStatus_Success && status2 == kStatus_Success;
}

bool CameraTask::Write(uint16_t reg, uint8_t val) {
  return Write(reg, &val, sizeof(val));
}

bool CameraTask::Write(uint16_t reg, const uint8_t *val, int size) {
  lpi2c_master_transfer_t transfer1{};
  transfer1.flags = kLPI2C_TransferDefaultFlag;
  transfer1.slaveAddress = kCameraAddress;
  transfer1.direction = kLPI2C_Write;
  transfer1.subaddress = static_cast<uint16_t>(reg);
  transfer1.subaddressSize = sizeof(reg);
  transfer1.data = (void *)val;
  transfer1.dataSize = size;

  // Write to every detected camera; success requires each of them to ACK
  // (2026-10-30 audit M2).  When both cameras are present, drive LPI2C1 and
  // LPI2C6 concurrently: they are independent hardware buses, so this halves
  // OV5640_Init SCCB time at rock-solid 100 kHz and aligns 0x3008=0x02 start
  // edges between cam0 and cam1 to within a few microseconds.
  const uint8_t mask = detected_mask_ ? detected_mask_ : 0x3u;
  const bool do1 = (mask & 1u) && (i2c_handle_ != nullptr);
  const bool do2 = (mask & 2u) && (i2c_handle2_ != nullptr);

  status_t status1 = kStatus_Success;
  status_t status2 = kStatus_Success;

  if (do1 && do2) {
    lpi2c_master_transfer_t transfer2 = transfer1;
    // Consistent lock order (handle1 then handle2) prevents deadlock.
    if (LPI2C_RTOS_Lock(i2c_handle_) != pdTRUE) {
      status1 = kStatus_LPI2C_Busy;
    } else if (LPI2C_RTOS_Lock(i2c_handle2_) != pdTRUE) {
      (void)LPI2C_RTOS_Unlock(i2c_handle_);
      status2 = kStatus_LPI2C_Busy;
    } else {
      status1 = LPI2C_MasterTransferNonBlocking(
          i2c_handle_->base, &i2c_handle_->drv_handle, &transfer1);
      status2 = LPI2C_MasterTransferNonBlocking(
          i2c_handle2_->base, &i2c_handle2_->drv_handle, &transfer2);

      const TickType_t kTimeout = pdMS_TO_TICKS(50);
      if (status1 == kStatus_Success) {
        if (xSemaphoreTake(i2c_handle_->semaphore, kTimeout) == pdTRUE) {
          status1 = i2c_handle_->async_status;
        } else {
          LPI2C_MasterTransferAbort(i2c_handle_->base, &i2c_handle_->drv_handle);
          status1 = kStatus_LPI2C_Timeout;
        }
      }
      if (status2 == kStatus_Success) {
        if (xSemaphoreTake(i2c_handle2_->semaphore, kTimeout) == pdTRUE) {
          status2 = i2c_handle2_->async_status;
        } else {
          LPI2C_MasterTransferAbort(i2c_handle2_->base, &i2c_handle2_->drv_handle);
          status2 = kStatus_LPI2C_Timeout;
        }
      }

      (void)LPI2C_RTOS_Unlock(i2c_handle2_);
      (void)LPI2C_RTOS_Unlock(i2c_handle_);
    }
  } else {
    if (do1) status1 = LPI2C_RTOS_Transfer(i2c_handle_, &transfer1);
    if (do2) status2 = LPI2C_RTOS_Transfer(i2c_handle2_, &transfer1);
  }

  DBG_OUTPUT("Tx|0x%04X=0x%02X|(s1: %ld)(s2:%ld)\n", reg, val[0], status1, status2);
  if (status1 != kStatus_Success || status2 != kStatus_Success) {
    printf("[CAM] W 0x%04X=0x%02X FAIL s1=%ld s2=%ld\r\n", reg, val[0],
           (long)status1, (long)status2);
    SERR_LOG(SERR_CAM_I2C_FAIL,
             ((status1 != kStatus_Success ? 1u : 2u) << 8) | (reg >> 8));
  }

  return status1 == kStatus_Success && status2 == kStatus_Success;
}

bool CameraTask::WriteToCam(int cam_id, uint16_t reg, uint8_t val) {
  lpi2c_rtos_handle_t* handle = (cam_id == 0) ? i2c_handle_ : i2c_handle2_;
  if (!handle) return false;

  lpi2c_master_transfer_t transfer;
  transfer.flags = kLPI2C_TransferDefaultFlag;
  transfer.slaveAddress = kCameraAddress;
  transfer.direction = kLPI2C_Write;
  transfer.subaddress = static_cast<uint16_t>(reg);
  transfer.subaddressSize = sizeof(reg);
  transfer.data = &val;
  transfer.dataSize = 1;

  status_t status = LPI2C_RTOS_Transfer(handle, &transfer);
  if (status != kStatus_Success) {
    printf("[CAM%d] W 0x%04X=0x%02X FAIL (%ld)\r\n", cam_id, reg, val,
           (long)status);
  }
  return status == kStatus_Success;
}

bool CameraTask::WriteBothDiff(uint16_t reg0, uint8_t val0,
                               uint16_t reg1, uint8_t val1) {
  if (!i2c_handle_ || !i2c_handle2_) return false;

  lpi2c_master_transfer_t transfer1{};
  transfer1.flags = kLPI2C_TransferDefaultFlag;
  transfer1.slaveAddress = kCameraAddress;
  transfer1.direction = kLPI2C_Write;
  transfer1.subaddress = static_cast<uint16_t>(reg0);
  transfer1.subaddressSize = sizeof(reg0);
  transfer1.data = &val0;
  transfer1.dataSize = sizeof(val0);

  lpi2c_master_transfer_t transfer2{};
  transfer2.flags = kLPI2C_TransferDefaultFlag;
  transfer2.slaveAddress = kCameraAddress;
  transfer2.direction = kLPI2C_Write;
  transfer2.subaddress = static_cast<uint16_t>(reg1);
  transfer2.subaddressSize = sizeof(reg1);
  transfer2.data = &val1;
  transfer2.dataSize = sizeof(val1);

  status_t status1 = kStatus_Success;
  status_t status2 = kStatus_Success;

  // Consistent lock order (handle1 then handle2) prevents deadlock.
  if (LPI2C_RTOS_Lock(i2c_handle_) != pdTRUE) {
    status1 = kStatus_LPI2C_Busy;
  } else if (LPI2C_RTOS_Lock(i2c_handle2_) != pdTRUE) {
    (void)LPI2C_RTOS_Unlock(i2c_handle_);
    status2 = kStatus_LPI2C_Busy;
  } else {
    status1 = LPI2C_MasterTransferNonBlocking(
        i2c_handle_->base, &i2c_handle_->drv_handle, &transfer1);
    status2 = LPI2C_MasterTransferNonBlocking(
        i2c_handle2_->base, &i2c_handle2_->drv_handle, &transfer2);

    const TickType_t kTimeout = pdMS_TO_TICKS(50);
    if (status1 == kStatus_Success) {
      if (xSemaphoreTake(i2c_handle_->semaphore, kTimeout) == pdTRUE) {
        status1 = i2c_handle_->async_status;
      } else {
        LPI2C_MasterTransferAbort(i2c_handle_->base, &i2c_handle_->drv_handle);
        status1 = kStatus_LPI2C_Timeout;
      }
    }
    if (status2 == kStatus_Success) {
      if (xSemaphoreTake(i2c_handle2_->semaphore, kTimeout) == pdTRUE) {
        status2 = i2c_handle2_->async_status;
      } else {
        LPI2C_MasterTransferAbort(i2c_handle2_->base, &i2c_handle2_->drv_handle);
        status2 = kStatus_LPI2C_Timeout;
      }
    }

    (void)LPI2C_RTOS_Unlock(i2c_handle2_);
    (void)LPI2C_RTOS_Unlock(i2c_handle_);
  }

  if (status1 != kStatus_Success || status2 != kStatus_Success) {
    printf("[CAM] W2 c0:0x%04X=0x%02X(s1=%ld) c1:0x%04X=0x%02X(s2=%ld) FAIL\r\n",
           reg0, val0, (long)status1, reg1, val1, (long)status2);
    SERR_LOG(SERR_CAM_I2C_FAIL,
             ((status1 != kStatus_Success ? 1u : 2u) << 8) |
             ((status1 != kStatus_Success ? reg0 : reg1) >> 8));
  }

  return status1 == kStatus_Success && status2 == kStatus_Success;
}

bool CameraTask::ReadFromCam(int cam_id, uint16_t reg, uint8_t* val) {
  lpi2c_rtos_handle_t* handle = (cam_id == 0) ? i2c_handle_ : i2c_handle2_;
  if (!handle) return false;

  lpi2c_master_transfer_t transfer;
  transfer.flags = kLPI2C_TransferDefaultFlag;
  transfer.slaveAddress = kCameraAddress;
  transfer.direction = kLPI2C_Read;
  transfer.subaddress = static_cast<uint16_t>(reg);
  transfer.subaddressSize = sizeof(reg);
  transfer.data = val;
  transfer.dataSize = 1;

  status_t status = LPI2C_RTOS_Transfer(handle, &transfer);
  return status == kStatus_Success;
}

bool CameraTask::SetCameraRotation(int cam_id, int degrees) {
  // OV5640 rotation via mirror/flip registers:
  //   0x3820 bit[2]=ISP vflip,  bit[1]=sensor vflip
  //   0x3821 bit[2]=ISP mirror, bit[1]=sensor mirror
  //
  // We read-modify-write to preserve other bits (bit0, bit6, etc.)
  //   0°   = no mirror, no flip
  //   90°  = mirror only (horizontal flip)
  //   180° = mirror + flip
  //   270° = flip only (vertical flip)

  bool do_mirror = false, do_flip = false;
  switch (degrees) {
    case 0:   do_mirror = false; do_flip = false; break;
    case 90:  do_mirror = true;  do_flip = false; break;
    case 180: do_mirror = true;  do_flip = true;  break;
    case 270: do_mirror = false; do_flip = true;  break;
    default:
      printf("[CAM%d] SetCameraRotation: invalid degrees %d\r\n", cam_id, degrees);
      return false;
  }

  uint8_t reg20 = 0, reg21 = 0;
  if (!ReadFromCam(cam_id, 0x3820, &reg20)) return false;
  if (!ReadFromCam(cam_id, 0x3821, &reg21)) return false;

  printf("[CAM%d] Rotation %d° (mirror=%d flip=%d) reg20=0x%02X reg21=0x%02X ->",
         cam_id, degrees, do_mirror, do_flip, reg20, reg21);

  // Set/clear vflip bits (bit1 + bit2) in 0x3820
  if (do_flip) {
    reg20 |=  0x06;  // set bits 1,2
  } else {
    reg20 &= ~0x06;  // clear bits 1,2
  }

  // Set/clear mirror bits (bit1 + bit2) in 0x3821
  if (do_mirror) {
    reg21 |=  0x06;  // set bits 1,2
  } else {
    reg21 &= ~0x06;  // clear bits 1,2
  }

  printf(" reg20=0x%02X reg21=0x%02X\r\n", reg20, reg21);

  if (!WriteToCam(cam_id, 0x3820, reg20)) return false;
  if (!WriteToCam(cam_id, 0x3821, reg21)) return false;

  return true;
}

void CameraTask::Init(lpi2c_rtos_handle_t* i2c_handle, lpi2c_rtos_handle_t* i2c_handle2) {
  QueueTask::Init();
  i2c_handle_ = i2c_handle;
  i2c_handle2_ = i2c_handle2;
  enabled_ = false;
  GetMotionDetectionConfigDefault(md_config_);
  md_config_.enable = false;

  // Init GPIO used by camera
  GpioSetMode(Gpio::kCamReset, GpioMode::kOutput);
  GpioSetMode(Gpio::kCamReset2, GpioMode::kOutput);
  GpioSetMode(Gpio::kCamPwrDn, GpioMode::kOutput);
  GpioSetMode(Gpio::kCamPwrDn2, GpioMode::kOutput);
  GpioSetMode(Gpio::kCamMux, GpioMode::kOutput);

  printf ("%s: i2c_Handle: %p, i2c_handle2: %p\r\n", __func__,
          static_cast<void*>(i2c_handle), static_cast<void*>(i2c_handle2));
}

void CameraTask::SwitchCamera(SwitchCameraId cameraId) {
  camera::Request req;
  req.type = camera::RequestType::kSwitchCamera;
  req.request.switchCameraId = cameraId;
  SendRequest(req);
}

int CameraTask::GetFrame(uint8_t** buffer, bool block) {
  camera::Request req;
  req.type = camera::RequestType::kFrame;
  req.request.frame.index = -1;
  // Non-blocking callers (TryGetRawFrame) must NOT stall inside the camera
  // task's 4-second polling loop.  Blocking callers get exactly ONE pass of
  // that bounded poll (2026-10-30 audit C1: the old `do { } while (index ==
  // -1)` re-sent the request forever, so a sensor that produced no frames
  // parked the REPL in SendRequest() with no supervisor escape).  The
  // documented contract — "-1 on failure" — now actually holds and the
  // callers' recovery paths become reachable.
  req.request.frame.try_only = !block;
  camera::Response resp = SendRequest(req);
  if (resp.response.frame.index == -1) {
    if (block) SERR_LOG(SERR_CAM_GRAB_TIMEOUT, g_cam_current_id);
    *buffer = nullptr;
    return -1;
  }
  *buffer = IndexToFramebufferPtr(resp.response.frame.index);
  return resp.response.frame.index;
}

void CameraTask::ReturnFrame(int index) {
  camera::Request req;
  req.type = camera::RequestType::kFrame;
  req.request.frame.index = index;
  req.request.frame.try_only = false;  // RETURN path — flag unused, explicit
  SendRequest(req);
}

bool CameraTask::Enable(CameraMode mode) {
  camera::Request req;
  req.type = camera::RequestType::kEnable;
  req.request.mode = mode;
  auto resp = SendRequest(req);
  enabled_ = resp.response.enable.success;
  return enabled_;
}

void CameraTask::Disable() {
  camera::Request req;
  req.type = camera::RequestType::kDisable;
  SendRequest(req);
}

bool CameraTask::SetPower(bool enable) {
  camera::Request req;
  req.type = camera::RequestType::kPower;
  req.request.power.enable = enable;
  camera::Response resp = SendRequest(req);
  return resp.response.power.success;
}

void CameraTask::ChangePattern(void)
{
  CameraTestPattern val = CameraTestPattern::kNone;

  if (test_pattern_ == CameraTestPattern::kNone)
    val = CameraTestPattern::kColorBar;
  else if (test_pattern_ == CameraTestPattern::kColorBar)
    val = CameraTestPattern::kWalkingOnes;
  else
    val = CameraTestPattern::kNone;

  SetTestPattern(val);
}

void CameraTask::SetTestPattern(CameraTestPattern pattern) {
  camera::Request req;
  req.type = camera::RequestType::kTestPattern;
  req.request.test_pattern.pattern = pattern;
  SendRequest(req);
}

void CameraTask::Trigger() {}

void CameraTask::DiscardFrames(int count) {
  camera::Request req;
  req.type = camera::RequestType::kDiscard;
  req.request.discard.count = count;
  SendRequest(req);
}

int CameraTask::DiscardOldFrames() {
  int discarded = 0;
  const int max_attempts = kFramebufferCount * 2;
  for (int i = 0; i < kFramebufferCount - 1 && discarded < max_attempts; ++i) {
    uint8_t* tmp = nullptr;
    int idx = GetFrame(&tmp, false);
    if (idx >= 0) {
      ReturnFrame(idx);
      ++discarded;
    } else {
      break;
    }
  }
  // Optionally: printf("Discarded %d old frames\n", discarded);
  return discarded;
}

void CameraTask::TaskInit() {
  printf("Camera %dx%d@%d %d bits per pixel\r\n",
    DEMO_CAMERA_WIDTH, DEMO_CAMERA_HEIGHT, DEMO_CAMERA_FRAME_RATE, DEMO_CAMERA_BUFFER_BPP * 8);

  camera::PowerRequest req;
  req.enable = false;
  HandlePowerRequest(req);
}

void CameraTask::SetMotionDetectionRegisters() {
  if (md_config_.enable) {
  } else {
  }
}

bool CameraTask::VideoConvert(uint32_t in)
{
      pxp_ps_buffer_config_t psBufferConfig = {
#if (!(defined(FSL_FEATURE_PXP_HAS_NO_EXTEND_PIXEL_FORMAT) && FSL_FEATURE_PXP_HAS_NO_EXTEND_PIXEL_FORMAT)) || \
    (!(defined(FSL_FEATURE_PXP_V3) && FSL_FEATURE_PXP_V3))
        .pixelFormat = kPXP_PsPixelFormatRGB888, //kPXP_PsPixelFormatARGB8888,
#else
        .pixelFormat = kPXP_PsPixelFormatRGB888, /* Note: This is 32-bit per pixel */
#endif
        .swapByte    = false,
        .bufferAddrU = 0U,
        .bufferAddrV = 0U,
        .pitchBytes  = DEMO_CAMERA_WIDTH * DEMO_CAMERA_BUFFER_BPP,
    };

    /* Output config. */
    pxp_output_buffer_config_t outputBufferConfig = {
        .pixelFormat    = kPXP_OutputPixelFormatRGB888P,
        .interlacedMode = kPXP_OutputProgressive,
        .buffer1Addr    = 0U,
        .pitchBytes     = DEMO_BUFFER_WIDTH * 3,
#if DEMO_ROTATE_FRAME
        .width  = DEMO_BUFFER_HEIGHT,
        .height = DEMO_BUFFER_WIDTH,
#else
        .width       = DEMO_BUFFER_WIDTH,
        .height      = DEMO_BUFFER_HEIGHT,
#endif
    };

  /* Convert the camera input picture to RGB format. */
  psBufferConfig.bufferAddr = in;
  PXP_SetProcessSurfaceBufferConfig(DEMO_PXP, &psBufferConfig);

  outputBufferConfig.buffer0Addr = (uint32_t)pxp_buffer;
  PXP_SetOutputBufferConfig(DEMO_PXP, &outputBufferConfig);

  printf("pxp starting ...\r\n");

  PXP_Start(DEMO_PXP);

  printf("pxp waiting to complete ...\r\n");

  /* Wait for PXP process complete — bounded (legacy helper, unused by
   * SentAI; kept compiling, never spin forever). */
  uint32_t spins = 0;
  for (; !(kPXP_CompleteFlag & PXP_GetStatusFlags(DEMO_PXP)) && spins < 2000000u;
       ++spins) {
  }
  const bool completed = (kPXP_CompleteFlag & PXP_GetStatusFlags(DEMO_PXP)) != 0;

  printf("pxp %s\r\n", completed ? "done" : "TIMEOUT");

  PXP_ClearStatusFlags(DEMO_PXP, kPXP_CompleteFlag);
  return completed;  // was falling off the end of a bool function (UB)
}

// Owned by sentai_runtime.cc.  We write it here, atomically with the
// GpioSet() that flips the analogue MUX, so the frame-sequence snapshot
// used by the post-switch drain logic cannot count frames that completed
// while the switch request was still in-flight through CameraTask's
// queue.  See sentai_runtime.cc:sentai_cam_switch and
// paper/cam_switch.md for the rationale.
extern "C" volatile uint32_t g_cam_switch_seq;

void CameraTask::HandleSwitchCameraRequest(const SwitchCameraId cameraId) {

  // Minimal switch: just flip the MUX GPIO.
  // CSI/MIPI keeps running — do NOT stop it.
  // g_camera_frame_seq is NOT reset here — it stays monotonic.
  // The drain logic in sentai_cam_get_raw_with_recovery checks
  // (g_camera_frame_seq - g_cam_switch_seq >= 2) to know when two fresh
  // frames from the new camera have arrived.  Monotonic avoids an
  // ISR-vs-task race that a reset to 0 would introduce.
  //
  // The snapshot (g_cam_switch_seq = g_camera_frame_seq) is taken here,
  // immediately before GpioSet, in the same task context.  The only race
  // left is between the two statements — a 1-2 instruction window during
  // which the CSI ISR could increment g_camera_frame_seq.  That is
  // ~10 ns at 800 MHz; the resulting single-frame miscount is bounded
  // (at worst we return one frame earlier than intended, still from the
  // new camera because GpioSet had already run for the second statement
  // of the pair in that scenario).

  /* Build #946 — keep g_cam_current_id in sync with the GPIO.
   * Without this, any cam->SwitchCamera() from task context (init,
   * recovery toggle, manual select fallback) would flip the analog
   * MUX while leaving the firmware-level current_id stale.  The CSI
   * ISR's tag block then writes the *stale* current_id into
   * g_cam_buf_id[], producing clusters of buffers with content from
   * one cam but tags claiming the other.  Single-store atomic on
   * Cortex-M7; the CSI ISR only ever reads this value at IRQ entry,
   * never writes during a task-context update window. */
  switch(cameraId) {
    case coralmicro::SwitchCameraId::kCameraBack:
        g_cam_switch_seq = g_camera_frame_seq;
        coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamMux, MUX_BACK_CAMERA);
        ::g_cam_current_id = 1;
        DBG_OUTPUT("BACK camera selected\n");
        break;

    case coralmicro::SwitchCameraId::kCameraFront:
        g_cam_switch_seq = g_camera_frame_seq;
        coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamMux, MUX_FRONT_CAMERA);
        ::g_cam_current_id = 0;
        DBG_OUTPUT("FRONT camera selected\n");
        break;

    default:
        printf("Invalid switchCameraId: %d\n", static_cast<int>(cameraId));
        return;
  }
}


camera::EnableResponse CameraTask::HandleEnableRequest(const CameraMode& mode) {
  camera::EnableResponse resp;
  status_t status;

  // vTaskDelay(pdMS_TO_TICKS(1000));

  BOARD_InitPxp();
  {
    // MIPI clock sanity + OV5640 Init/Start now return status instead of
    // spinning forever / printing only (2026-10-30 audit C2 + M2).
    status_t init_st = BOARD_InitCamera();
    if (init_st != kStatus_Success) {
      SERR_LOG(SERR_CAM_DEV_INIT_FAIL, (uint32_t)init_st);
      printf("[CAM] BOARD_InitCamera failed: %ld -> camera stays disabled\r\n",
             (long)init_st);
      resp.success = false;
      return resp;
    }
  }
  // BOARD_InitCamera re-armed every framebuffer: nothing is held any more.
  frames_held_ = 0;

  BOARD_PxpConfig();

  // Leave 0x3820 / 0x3821 at whatever the NXP OV5640 init driver
  // programmed:  reg20=0x41, reg21=0x07 (H-mirror bits set).
  // Empirically (E29), the H-mirror is REQUIRED for text to read
  // correctly.  The 90° sensor rotation is a hardware mount choice
  // (not reversible via OV5640 registers); callers that need a
  // "natural" orientation must apply a PXP 90° rotation.

  // AEC target tune is NOT hardcoded here — it's exposed at runtime
  // via sentai.camera.aec_set(target, ...) so we can empirically
  // pick the right value for each deployment lighting.  The NXP
  // init table in third_party/nxp/rt1176-sdk/.../fsl_ov5640.c sets
  // 0x3A0F/0x3A10 = 0x30/0x28 (≈ 18% target luminance) which on
  // indoor floor shots is visibly under-exposed; 0x78/0x68 (≈ 45%)
  // is the OmniVision AN default for general-purpose scenes.
  // Experiment E36 sweeps this range so the operator can judge by
  // eye what suits the use case.

  if (kCameraUseUserLed) {
    coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kUserLed, 1);
  }

  status = CAMERA_RECEIVER_Start(&cameraReceiver);
  printf("CAMERA_RECEIVER_Start = %ld\r\n", status);

  resp.success = (status == kStatus_Success);

  if (status == kStatus_Success) {
    // Removed blocking 1000 ms fps-sampling delay from init hot path;
    // CSI liveness is monitored continuously by CombinedWatchdogTask and
    // queryable via sentai.camera.sensor_frames().
    printf("[CAM] streaming started (target=%d fps)\r\n",
           DEMO_CAMERA_FRAME_RATE);
  }

  return resp;
}

bool CameraTask::Detect(int cam_id)
{
  // Status-checked, single-bus detect.  Bounded: 10 attempts.
  for (int i = 0; i < 10; ++i) {
    uint8_t h = 0xff, l = 0xff;
    if (ReadFromCam(cam_id, 0x300A, &h) && ReadFromCam(cam_id, 0x300B, &l) &&
        h == kModelIdHExpected && l == kModelIdLExpected) {
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return false;
}

bool CameraTask::Detect(void)
{
  uint8_t model_id_h = 0xff, model_id_l = 0xff;

  for (int i = 0; i < 10; ++i) {
      Read(0x300A, &model_id_h);
      Read(0x300B, &model_id_l);
      if (model_id_h == kModelIdHExpected && model_id_l == kModelIdLExpected) {
        return true;
      }
  }

  if (model_id_h != kModelIdHExpected || model_id_l != kModelIdLExpected) {
    printf("Camera model id not as expected!!!!!: 0x%02x%02x\r\n", model_id_h,
            model_id_l);
  }

  return false;
}

void CameraTask::HandleDisableRequest() {
  enabled_ = false;

  status_t status = CAMERA_RECEIVER_Stop(&cameraReceiver);
  printf("CAMERA_RECEIVER_Stop = %ld\r\n", status);
}

camera::PowerResponse CameraTask::HandlePowerRequest(
    const camera::PowerRequest& power) {
  camera::PowerResponse resp;
  resp.success = true;

#if 0 // PMIC is not working well
  // power off the 1v8 first / power on the 2v8 first
  if (power.enable) {
    printf("Powering on camera\n");
    
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam2_2V8, true);
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam1_2V8, true);
    vTaskDelay(pdMS_TO_TICKS(200));
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam2_1V8, true);
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam1_1V8, true);
  } 
  else {
    printf("Powering off camera\n");
    
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam2_1V8, false);
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam1_1V8, false);
    vTaskDelay(pdMS_TO_TICKS(200));
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam2_2V8, false);
    PmicTask::GetSingleton()->SetRailState(PmicRail::kCam1_2V8, false);
  }
#endif


  if (power.enable) {
    // Release both OV5640 sensors in parallel per datasheet power-up timing
    // (t2 >= 1 ms PWDN->RESET, t3 >= 20 ms RESET->SCCB ready).
    coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamMux, 0);
    coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamPwrDn, 0);
    coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamPwrDn2, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamReset, 1);
    coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamReset2, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    // Set MUX on front camera by default
    coralmicro::GpioSet((coralmicro::Gpio) Gpio::kCamMux, MUX_FRONT_CAMERA);
    // Per-bus, status-checked detect (2026-10-30 audit M1).  The legacy
    // swap-the-handle probe reported cam1's answer for both buses.
    const bool cam0_ok = Detect(0);
    const bool cam1_ok = (i2c_handle2_ != nullptr) && Detect(1);
    detected_mask_ = (cam0_ok ? 1u : 0u) | (cam1_ok ? 2u : 0u);
    printf("%s: cam0 (bus 1): %s, cam1 (bus 2): %s\n", __func__,
           cam0_ok ? "OK" : "NO ANSWER", cam1_ok ? "OK" : "NO ANSWER");
    if (detected_mask_ != 0x3u) {
      PmicTask::GetSingleton()->DumpStatus();
    }
    SERR_LOG(SERR_CAM_DETECT, detected_mask_);
    resp.success = (detected_mask_ != 0u);  // at least one sensor present
  } else {
    // Power down both sensors in parallel.
    coralmicro::GpioSet((coralmicro::Gpio)Gpio::kCamPwrDn, 1);
    coralmicro::GpioSet((coralmicro::Gpio)Gpio::kCamPwrDn2, 1);
    vTaskDelay(pdMS_TO_TICKS(2));
    coralmicro::GpioSet((coralmicro::Gpio)Gpio::kCamReset, 0);
    coralmicro::GpioSet((coralmicro::Gpio)Gpio::kCamReset2, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
  }

  return resp;
}

camera::FrameResponse CameraTask::HandleFrameRequest(
    const camera::FrameRequest& frame) {
  camera::FrameResponse resp = {
    .index = -1
  };
  status_t status;
  uint32_t buffer;
  uint8_t popped_cam = 0xFFu;                         // label queued with the buffer
  if (kCameraUseStatusLed) {
    coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kStatusLed, 0);
  }

  if (frame.index == -1) {  // GET
    if (frame.try_only) {
      // Non-blocking path: one DMA probe, return immediately if not ready.
      // Used by TryGetRawFrame() so the pipeline PrepTask can drain the queue
      // without stalling inside the camera task's 4-second polling loop.
      status = ::sentai_csi_get_full_buffer_cam(&buffer, &popped_cam);
      if (status != kStatus_Success) {
        resp.index = -1;
        return resp;
      }
    } else {
      // Blocking path: poll every 5ms (was 100ms — too coarse for 15fps /
      // 67ms frames). Total timeout: 800 × 5ms = 4 seconds.  Used by
      // GetRawFrame() when the caller accepts a bounded wait.
      int n = 800;
      bool state = true;

      DBG_OUTPUT ("CAMERA_RECEIVER_GetFullBuffer:waiting...\r\n");

      while (n--) {
        status = ::sentai_csi_get_full_buffer_cam(&buffer, &popped_cam);
        if (status == kStatus_Success) break;
        vTaskDelay(pdMS_TO_TICKS(5));
        if (kCameraUseStatusLed) {
          coralmicro::GpioSet((coralmicro::Gpio)coralmicro::Gpio::kStatusLed, state);
          state = !state;
        }
      }
    }

    DBG_OUTPUT("CAMERA_RECEIVER_GetFullBuffer = %ld\r\n", status);

    if (status == kStatus_Success) {
      // Snapshot the per-frame cam_id popped atomically with `buffer` inside
      // CSI_TransferGetFullBuffer BEFORE 1.23 MB D-cache invalidation (zero race,
      // immune to dropped frames and FIFO depth 0/1/2 under camera.ratio(1,1)!).
      const int popped_cam_id = (int)popped_cam;      // label popped with this buffer (SDK patch 0014)
      DBG_OUTPUT ("CAMERA_RECEIVER_GetFullBuffer:status = OK, invalidate %u bytes\r\n",
                  (unsigned)LiveFrameBytes());
#if (__CORTEX_M == 7) || (__CORTEX_M == 4)
      if (buffer < 0x82000000u) {  // cacheable SDRAM only (EXP-s281)
        DCACHE_InvalidateByRange(buffer, LiveFrameBytes());
      }
#if defined(__DSB)
  __DSB();
#else
  __asm volatile ("dsb 0xF" ::: "memory");
#endif
#if defined(__ISB)
  __ISB();
#else
  __asm volatile ("isb 0xF" ::: "memory");
#endif
#endif

      if (kCameraUseStatusLed) {
        coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kStatusLed, 0);
      }

      // Holder cap (audit 2026-10-30, camera M4).  The CSI driver needs two
      // buffers armed to keep streaming; with kFramebufferCount buffers a
      // consumer set that holds kFramebufferCount-1 of them and then waits
      // for a new frame waits forever.  Refuse the hand-out instead: re-arm
      // this buffer and report -1, which every caller already treats as
      // "no frame" (same path as a grab timeout).
      // Cap = kFramebufferCount-1: with one buffer left armed the CSI
      // stalls (it needs two) but recovers as soon as any holder returns;
      // only "all buffers held" is a true deadlock.  A cap of -2 (first
      // attempt, build 1632) fired on the legitimate transient of
      // sentai_cam_grab_latest() (probe N+1 before returning N) whenever a
      // second consumer held a frame -- at frame rate, flooding the logs
      // (§14 review MAJOR 1).  Log rate-limited: first hit, then every 256th.
      if (frames_held_ >= kFramebufferCount - 1) {
        static uint32_t hold_limit_hits = 0;
        if ((hold_limit_hits++ & 0xFFu) == 0u) {
          SERR_LOG(SERR_CAM_HOLD_LIMIT, hold_limit_hits);
        }
        (void)CAMERA_RECEIVER_SubmitEmptyBuffer(&cameraReceiver, buffer);
        resp.index = -1;
        return resp;
      }
      resp.index = FramebufferPtrToIndex(reinterpret_cast<uint8_t*>(buffer));
      if (resp.index < 0) {
        // Unknown framebuffer pointer: re-arm without incrementing frames_held_.
        (void)CAMERA_RECEIVER_SubmitEmptyBuffer(&cameraReceiver, buffer);
        return resp;
      }
      frames_held_++;

      // Authoritative per-frame FIFO cam_id captured atomically at CSI push
      // and popped alongside `buffer` in CSI_TransferGetFullBuffer (replaces
      // racy scalar g_cam_last_completed_id that inverted cam0<->cam1 under ratio(1,1)).
      if (resp.index >= 0 && resp.index < (int)DEMO_CAMERA_BUFFER_COUNT) {
        int src = popped_cam_id;
        if (src == 0 || src == 1) {
          ::g_cam_buf_id_task[resp.index] = (uint8_t)src;
          ::g_cam_buf_task_writes++;
        } else {
          ::g_cam_buf_task_unknown++;
        }
      }
    }
    else {
      //printf ("CAMERA_RECEIVER_GetFullBuffer:status = %ld\n", status);
      if (kCameraUseStatusLed) {
        coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kStatusLed, 1);
      }
    }
  } else {  // RETURN
    buffer = reinterpret_cast<uint32_t>(IndexToFramebufferPtr(frame.index));

    if (buffer) {
#if (__CORTEX_M == 7) || (__CORTEX_M == 4)
      if (buffer < 0x82000000u) {  // cacheable SDRAM only (EXP-s281)
        DCACHE_CleanInvalidateByRange(buffer, LiveFrameBytes());
      }
#endif
      status = CAMERA_RECEIVER_SubmitEmptyBuffer(&cameraReceiver, (uint32_t)buffer);
      DBG_OUTPUT ("CAMERA_RECEIVER_SubmitEmptyBuffer:status = %ld\r\n", status);
      if (status == kStatus_Success) {
        if (frames_held_ > 0) frames_held_--;
      } else {
        SERR_LOG(SERR_CAM_GRAB_RETRY, (uint32_t)status);
      }
    }
  }

  if (kCameraUseStatusLed) {
    coralmicro::GpioSet((coralmicro::Gpio) coralmicro::Gpio::kStatusLed, 0);
  }

  // CamDumpRegistersOnly();

  // uint32_t reg1 = 0x40810108;
  // uint32_t reg2 = 0x4081010c;
  // if (*(uint32_t*)reg1)
  //   printf ("%08lX=%08lX\n",reg1, *(uint32_t*)reg1);

  // if (*(uint32_t*)reg2)
  //   printf ("%08lX=%08lX\n",reg2, *(uint32_t*)reg2);

  return resp;
}

void CameraTask::HandleTestPatternRequest(
  const camera::TestPatternRequest& test_pattern) {
  Write(0x503D, (uint8_t)test_pattern.pattern);
  test_pattern_ = test_pattern.pattern;
}

void CameraTask::HandleDiscardRequest(const camera::DiscardRequest& discard) {
  int discarded = 0;
  // Bounded: each failed poll costs up to 4 s inside the camera task and
  // blocks every other camera request, so give up after count+2 misses
  // (2026-10-30 audit C3).
  int attempts = 0;
  const int max_attempts = discard.count + 2;
  while (discarded < discard.count && attempts++ < max_attempts) {
    camera::FrameRequest request = {};
    request.index = -1;
    request.try_only = false;
    camera::FrameResponse resp = HandleFrameRequest(request);
    if (resp.index != -1) {
      // Return the frame, and increment the discard counter.
      discarded++;
      request.index = resp.index;
      HandleFrameRequest(request);
    }
  }
}

void CameraTask::GetMotionDetectionConfigDefault(
    CameraMotionDetectionConfig& config) {
  config.cb = nullptr;
  config.cb_param = nullptr;
  config.enable = true;
  config.x0 = 0;
  config.y0 = 0;
  config.x1 = kWidth - 1;
  config.y1 = kHeight - 1;
}

void CameraTask::SetMotionDetectionConfig(
    const CameraMotionDetectionConfig& config) {
  camera::Request req;
  req.type = camera::RequestType::kMotionDetectionConfig;
  req.request.motion_detection_config = config;
  SendRequest(req);
}

void CameraTask::HandleMotionDetectionConfig(
    const CameraMotionDetectionConfig& config) {
  md_config_ = config;
  SetMotionDetectionRegisters();
}

void CameraTask::HandleMotionDetectionInterrupt() {
  if (md_config_.cb) {
    // md_config_.cb(md_config_.cb_param);
  }
}

void CameraTask::SetMode(const CameraMode& mode) {
  mode_ = mode;
}

void CameraTask::RequestHandler(camera::Request* req) {
  camera::Response resp;
  resp.type = req->type;
  switch (req->type) {
    case camera::RequestType::kEnable:
      resp.response.enable = HandleEnableRequest(req->request.mode);
      break;
    case camera::RequestType::kDisable:
      HandleDisableRequest();
      break;
    case camera::RequestType::kPower:
      resp.response.power = HandlePowerRequest(req->request.power);
      break;
    case camera::RequestType::kFrame:
      resp.response.frame = HandleFrameRequest(req->request.frame);
      break;
    case camera::RequestType::kTestPattern:
      HandleTestPatternRequest(req->request.test_pattern);
      break;
    case camera::RequestType::kDiscard:
      HandleDiscardRequest(req->request.discard);
      break;
    case camera::RequestType::kMotionDetectionInterrupt:
      HandleMotionDetectionInterrupt();
      break;
    case camera::RequestType::kMotionDetectionConfig:
      HandleMotionDetectionConfig(req->request.motion_detection_config);
      break;
    case camera::RequestType::kSwitchCamera:
      HandleSwitchCameraRequest(req->request.switchCameraId);
      break;
  }
  if (req->callback) req->callback(resp);
}

}  // namespace coralmicro
