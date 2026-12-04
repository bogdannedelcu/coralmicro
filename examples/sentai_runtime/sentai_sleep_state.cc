// OP-S10-W27 — Persist-on-Sleep Peripheral Snapshot & Two-Wave Wakeup Restore.

#include "examples/sentai_runtime/sentai_sleep_state.h"

#include <cstddef>
#include <cstdio>
#include <cstring>

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "examples/sentai_runtime/sentai_error.h"
#include "libs/base/fx_user_fs.h"

// External C hooks across runtime peripheral modules.
extern "C" {
// Timing (GPT1 1 MHz hardware counter — accurate even under USB/I2C bursts).
uint32_t vPortGetRunTimeCounterValue(void);

// Camera state & control (sentai_runtime.cc, camera_support.c).
int  sentai_cam_is_initialized(void);
void sentai_cam_get_init_params(int* streaming, int* hflip, int* vflip);
int  sentai_cam_get_width(void);
int  sentai_cam_get_height(void);
int  sentai_cam_get_out_width(void);
int  sentai_cam_get_out_height(void);
int  sentai_cam_current_id(void);
void sentai_cam_ratio_get(uint32_t* a, uint32_t* b);
int  sentai_cam_ratio_set(uint32_t a, uint32_t b);
int  sentai_cam_set_hw(int w, int h);
int  sentai_cam_set_res(int w, int h);
int  sentai_cam_init_full(int streaming, int fps, int hflip, int vflip);
int  sentai_cam_switch(int id);
int  sentai_cam_genlock_auto(int set);
int  sentai_cam_set_packed420(int on);
int  sentai_cam_get_packed420(void);
void sentai_camera_set_yuv_mode(int on);
int  sentai_camera_get_yuv_mode(void);
void sentai_cam_reapply_module_regs(void);
int  sentai_cam_preload_module_regs(void);
void sentai_cam_write_preloaded_module_regs(void);
extern volatile uint32_t g_runtime_fps;

// Edge TPU state & control (sentai_runtime.cc, sentai_slow_bridge.cc).
int  sentai_tpu_wait_open_done(uint32_t timeout_ms);
int  sentai_tpu_get_mode(void);
int  sentai_tpu_set_mode(int m);
int  sentai_tpu_slot_is_ready(int slot);
int  sentai_tpu_get_slot_path(int slot, char* out, int max_len);
int  sentai_load_model_slot(int slot, const char* path);

// UART2 owners (mutually exclusive on LPUART6).
int      sentai_crazy_is_running(void);
uint32_t sentai_crazy_get_baudrate(void);
int      sentai_crazy_init(uint32_t baudrate);

int      sentai_link_is_running(void);
void     sentai_link_get_params(uint32_t* baud, uint8_t* sysid, uint8_t* compid, int* debug);
int      sentai_link_init(uint32_t baudrate, uint8_t sysid, uint8_t compid);
void     sentai_link_set_debug(int level);

int      sentai_mesh_is_running(void);
uint32_t sentai_mesh_get_baudrate(void);
int      sentai_mesh_init(uint32_t baudrate);

int      sentai_uart_serial_is_open(void);
uint32_t sentai_uart_get_baudrate(void);
void     sentai_uart_set_baudrate(uint32_t baudrate);
void     sentai_uart_restore_baudrate(void);
int      sentai_uart_serial_open(void);
int      sentai_uart_claim(int owner);
void     sentai_uart_release(int owner);
int      sentai_console_get_target(void);

// IMU / USB HTTP / LED / Verbose.
int  sentai_imu_tap_is_running(void);
int  sentai_imu_tap_start(void);
int  sentai_httpd_is_started(void);
int  sentai_usb_ip_set(int on);
void sentai_httpd_start(void);
int  sentai_led_get(void);
void sentai_led_set(int on);
int  sentai_verbose_get(void);
void sentai_verbose_set(int v);
}  // extern "C"

namespace {

constexpr const char* kSleepDir  = "/sys";
constexpr const char* kSleepPath = "/sys/sleep_state.bin";
constexpr const char* kSleepTmp  = "/sys/sleep_state.tmp";

// Boot-latched LPGPR0 word (only set on a real sleep wake with kRestoreSnapshot).
uint32_t s_latched_gpr0 = 0;
bool     s_restore_pending = false;

// Wave-1 background camera init state.
volatile int      s_wave1_running = 0;
volatile int      s_wave1_done    = 0;
volatile int      s_wave1_cam_rc  = -99;
TaskHandle_t      s_wave1_task    = nullptr;
SemaphoreHandle_t s_wave1_sem     = nullptr;

// Wave-2 static helper task for concurrent dual-bus /cam/cam*.regs I2C writes
// (overlapped with TPU model loading; SD parsing completes BEFORE launch so
// there is zero FileX mutex contention).
static constexpr uint32_t kRegsTaskStackWords = 1024u;
static StaticTask_t      s_regs_tcb;
static StackType_t       s_regs_stack[kRegsTaskStackWords] __attribute__((section(".sdram_bss,\"aw\",%nobits @")));
static StaticSemaphore_t s_regs_sem_buf;
static SemaphoreHandle_t s_regs_sem = nullptr;

void wave2_regs_task(void* arg) {
  (void)arg;
  sentai_cam_write_preloaded_module_regs();
  if (s_regs_sem) xSemaphoreGive(s_regs_sem);
  vTaskDelete(nullptr);
}

// Result summary exposed via sentai.sys.sleep_restored() and SLEEP_RESTORED.
sentai_sleep_restored_t s_restored = {};

// Write-on-change RAM cache (avoids redundant microSD writes on identical sleeps).
sentai_sleep_state_t s_cached_state = {};
bool                 s_cached_valid = false;

// Standard IEEE 802.3 CRC32 (tableless: 528 bytes takes < 50 us on 1 GHz CM7).
uint32_t crc32_ieee(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return ~crc;
}

uint32_t state_crc(const sentai_sleep_state_t* st) {
  return crc32_ieee(reinterpret_cast<const uint8_t*>(st),
                    offsetof(sentai_sleep_state_t, crc32));
}

bool validate_state(const sentai_sleep_state_t* st) {
  if (!st) return false;
  if (st->magic != SENTAI_SLEEP_STATE_MAGIC) return false;
  if (st->version != SENTAI_SLEEP_STATE_VERSION) return false;
  if (st->struct_size != sizeof(sentai_sleep_state_t)) return false;
  return st->crc32 == state_crc(st);
}

// Encode (hw_w, fps) into 3-bit index 0..7. Returns -1 if unsupported.
int encode_cam_mode(uint16_t w, uint16_t fps) {
  if (w == 640u) {
    switch (fps) {
      case 15u: return 0;
      case 30u: return 1;
      case 45u: return 2;
      case 60u: return 3;
      case 90u: return 4;
      default:  return -1;
    }
  }
  if (w == 1280u) {
    switch (fps) {
      case 15u: return 5;
      case 22u: return 6;
      case 30u: return 7;
      default:  return -1;
    }
  }
  return -1;
}

void decode_cam_mode(uint32_t mode, int* w, int* h, int* fps) {
  static constexpr uint16_t kW[8]   = {640, 640, 640, 640, 640, 1280, 1280, 1280};
  static constexpr uint16_t kH[8]   = {480, 480, 480, 480, 480,  960,  960,  960};
  static constexpr uint16_t kFps[8] = { 15,  30,  45,  60,  90,   15,   22,   30};
  const uint32_t idx = mode & 7u;
  *w = kW[idx];
  *h = kH[idx];
  *fps = kFps[idx];
}

struct CamHint {
  bool enabled;
  int  w;
  int  h;
  int  fps;
  int  streaming;
  int  yuv_mode;
  int  packed420;
  int  hflip;
  int  vflip;
  int  genlock_auto;
};

CamHint unpack_cam_hint(uint32_t gpr0) {
  CamHint h{};
  h.enabled = ((gpr0 >> 10) & 1u) != 0u;
  decode_cam_mode((gpr0 >> 11) & 7u, &h.w, &h.h, &h.fps);
  h.streaming    = (int)((gpr0 >> 14) & 1u);
  h.yuv_mode     = (int)((gpr0 >> 15) & 1u);
  h.packed420    = (int)((gpr0 >> 3) & 1u);
  const uint32_t flip = (gpr0 >> 4) & 3u;
  h.hflip        = (int)((flip >> 1) & 1u);
  h.vflip        = (int)(flip & 1u);
  h.genlock_auto = (int)((gpr0 >> 6) & 3u);
  if (h.genlock_auto > 2) h.genlock_auto = 1;
  return h;
}

// Wait-free check whether any non-default peripheral is worth persisting.
bool state_has_anything(const sentai_sleep_state_t* st) {
  if (st->cam_initialized) return true;
  if (st->tpu_slots_mask != 0u) return true;
  if (st->tpu_mode != 3u) return true;  // non-default TPU clock
  if (st->uart_owner != SENTAI_UART_OWNER_NONE) return true;
  if (st->imu_tap_active) return true;
  if (st->usb_httpd_active) return true;
  if (st->io_led_on) return true;
  if (st->sys_verbose == 0u) return true;  // boot default is 1
  return false;
}

void wave1_cam_task(void* arg) {
  (void)arg;
  const CamHint h = unpack_cam_hint(s_latched_gpr0);
  const uint32_t t0_us = vPortGetRunTimeCounterValue();

  (void)sentai_cam_set_hw(h.w, h.h);
  sentai_camera_set_yuv_mode(h.yuv_mode);
  (void)sentai_cam_set_packed420(h.packed420);
  (void)sentai_cam_genlock_auto(h.genlock_auto);

  const int rc = sentai_cam_init_full(h.streaming, h.fps, h.hflip, h.vflip);
  const uint32_t dt_ms = (vPortGetRunTimeCounterValue() - t0_us) / 1000u;

  s_wave1_cam_rc = rc;
  s_restored.from_lp = 1;
  if (rc == 0) {
    s_restored.camera_ok = 1;
    printf("[sleep] wave1 cam ready: %dx%d@%d yuv=%d p420=%d flip=%d/%d (%lu ms)\r\n",
           h.w, h.h, h.fps, h.yuv_mode, h.packed420, h.hflip, h.vflip,
           (unsigned long)dt_ms);
  } else {
    SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (2u << 8) | (uint32_t)(rc < 0 ? -rc : rc));
    printf("[sleep] wave1 cam failed: rc=%d (%lu ms)\r\n", rc, (unsigned long)dt_ms);
  }

  s_wave1_done = 1;
  s_wave1_running = 0;
  s_wave1_task = nullptr;
  if (s_wave1_sem) xSemaphoreGive(s_wave1_sem);
  vTaskDelete(nullptr);
}

void restore_uart_owner(const sentai_sleep_state_t* st) {
  const uint8_t owner = st->uart_owner;
  int rc = 0;
  switch (owner) {
    case SENTAI_UART_OWNER_CRAZY: {
      const uint32_t baud = st->uart_baudrate ? st->uart_baudrate : 576000u;
      rc = sentai_crazy_init(baud);
      if (rc == 0) s_restored.uart_owner = SENTAI_UART_OWNER_CRAZY;
      break;
    }
    case SENTAI_UART_OWNER_LINK: {
      if (sentai_console_get_target() == 0) {
        const uint32_t baud = st->uart_baudrate ? st->uart_baudrate : 57600u;
        rc = sentai_link_init(baud, st->link_sysid, st->link_compid);
        if (rc == 0) {
          if (st->link_debug > 0) sentai_link_set_debug(st->link_debug);
          s_restored.uart_owner = SENTAI_UART_OWNER_LINK;
        }
      } else {
        rc = -9;
      }
      break;
    }
    case SENTAI_UART_OWNER_MESH: {
      if (sentai_console_get_target() == 0) {
        const uint32_t baud = st->uart_baudrate ? st->uart_baudrate : 38400u;
        rc = sentai_mesh_init(baud);
        if (rc == 0) s_restored.uart_owner = SENTAI_UART_OWNER_MESH;
      } else {
        rc = -9;
      }
      break;
    }
    case SENTAI_UART_OWNER_RAW: {
      if (sentai_console_get_target() == 0) {
        if (sentai_uart_claim(1) == 0) {
          const uint32_t baud = st->uart_baudrate ? st->uart_baudrate : 38400u;
          if (baud != 115200u) sentai_uart_set_baudrate(baud);
          rc = sentai_uart_serial_open() ? 0 : -1;
          if (rc == 0) {
            s_restored.uart_owner = SENTAI_UART_OWNER_RAW;
          } else {
            sentai_uart_restore_baudrate();
            sentai_uart_release(1);
          }
        } else {
          rc = -16;
        }
      } else {
        rc = -9;
      }
      break;
    }
    case SENTAI_UART_OWNER_NONE:
    default:
      s_restored.uart_owner = SENTAI_UART_OWNER_NONE;
      return;
  }
  if (rc != 0) {
    SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (4u << 8) | (uint32_t)(rc < 0 ? -rc : rc));
    printf("[sleep] uart owner '%s' restore failed (%d)\r\n",
           sentai_sleep_uart_owner_name(owner), rc);
  }
}

}  // namespace

extern "C" const char* sentai_sleep_uart_owner_name(uint8_t owner) {
  switch (owner) {
    case SENTAI_UART_OWNER_CRAZY: return "crazy";
    case SENTAI_UART_OWNER_LINK:  return "link";
    case SENTAI_UART_OWNER_MESH:  return "mesh";
    case SENTAI_UART_OWNER_RAW:   return "uart";
    case SENTAI_UART_OWNER_NONE:
    default:                      return "none";
  }
}

extern "C" void sentai_sleep_boot_latch(uint32_t boot_gpr0) {
  memset(&s_restored, 0, sizeof(s_restored));
  s_latched_gpr0 = 0;
  s_restore_pending = false;
  if ((boot_gpr0 & SENTAI_LPGPR_RESTORE_BIT) != 0u) {
    s_latched_gpr0 = boot_gpr0;
    s_restore_pending = true;
    s_restored.active = 1;
  }
}

extern "C" int sentai_sleep_restore_pending(void) {
  return s_restore_pending ? 1 : 0;
}

extern "C" void sentai_sleep_start_wave1(void) {
  if (!s_restore_pending) return;
  const CamHint h = unpack_cam_hint(s_latched_gpr0);
  if (!h.enabled) return;

  if (!s_wave1_sem) {
    s_wave1_sem = xSemaphoreCreateBinary();
  }
  s_wave1_done = 0;
  s_wave1_running = 1;
  BaseType_t ok = xTaskCreate(
      wave1_cam_task, "slp_cam", 4096, nullptr,
      tskIDLE_PRIORITY + 2, &s_wave1_task);
  if (ok != pdPASS) {
    s_wave1_running = 0;
    s_wave1_done = 1;
    s_wave1_task = nullptr;
    SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (2u << 8) | 99u);
  }
}

extern "C" int sentai_sleep_wait_camera(uint32_t timeout_ms) {
  if (!s_wave1_running || s_wave1_done) return 1;
  // Never deadlock if Wave 1 itself calls camera setters/init.
  if (s_wave1_task != nullptr && xTaskGetCurrentTaskHandle() == s_wave1_task) return 1;
  if (s_wave1_sem) {
    if (xSemaphoreTake(s_wave1_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
      xSemaphoreGive(s_wave1_sem);  // keep signalled for any subsequent waiters
      return 1;
    }
    return (s_wave1_done || !s_wave1_running) ? 1 : 0;
  } else {
    // Fallback bounded poll if semaphore wasn't created.
    for (uint32_t waited = 0; s_wave1_running && !s_wave1_done && waited < timeout_ms; waited += 5u) {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    return (s_wave1_done || !s_wave1_running) ? 1 : 0;
  }
}

static bool read_and_validate_snapshot(const char* path, sentai_sleep_state_t* out) {
  if (!FxUserFileExists(path)) return false;
  sentai_sleep_state_t tmp{};
  const size_t got = FxUserReadFile(path, reinterpret_cast<uint8_t*>(&tmp), sizeof(tmp));
  if (got != sizeof(tmp)) return false;
  if (!validate_state(&tmp)) return false;
  *out = tmp;
  return true;
}

extern "C" int sentai_sleep_read_persisted(sentai_sleep_state_t* out) {
  if (!out || !FxUserIsMounted()) return 0;
  if (read_and_validate_snapshot(kSleepPath, out)) return 1;
  // Fallback to kSleepTmp if power dropped between Remove(kSleepPath) and Rename(kSleepTmp).
  if (read_and_validate_snapshot(kSleepTmp, out)) return 1;
  return 0;
}

extern "C" void sentai_sleep_run_wave2(void) {
  if (!s_restore_pending) return;

  const uint32_t t0_us = vPortGetRunTimeCounterValue();
  // Ensure Wave-1 camera task (usually already finished at ~501 ms) has completed.
  const bool wave1_cam_done = (sentai_sleep_wait_camera(5000u) != 0);
  if (!wave1_cam_done) {
    SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (2u << 8) | 0xFEu);
    printf("[sleep] wave2: Wave-1 camera wait timed out; skipping camera ops\r\n");
  }

  sentai_sleep_state_t snap{};
  if (!sentai_sleep_read_persisted(&snap)) {
    SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (1u << 8) | (FxUserIsMounted() ? 2u : 1u));
    printf("[sleep] wave2: no valid %s on SD (mounted=%d); falling back to default radio\r\n",
           kSleepPath, FxUserIsMounted());
    // Anti-brick radio fallback (matches micropython_task cold-boot policy).
    if (sentai_crazy_init(576000u) == 0) {
      s_restored.uart_owner = SENTAI_UART_OWNER_CRAZY;
    }
    s_restored.restore_ms = (vPortGetRunTimeCounterValue() - t0_us) / 1000u;
    return;
  }

  s_cached_state = snap;
  s_cached_valid = true;
  s_restored.crc_ok = 1;
  s_restored.from_sd = 1;

  // 1. Camera post-SD preparation.
  // When Wave 1 already brought the sensors up before SD mounted, parse
  // /cam/cam0.regs and /cam/cam1.regs synchronously (~1 ms, zero contention)
  // and launch the pure-I2C "slp_regs" task so dual-bus SCCB writes (~125 ms)
  // overlap in parallel with TPU model loads from SD!
  bool regs_async = false;
  bool regs_join_ok = true;
  if (wave1_cam_done && snap.cam_initialized) {
    if (!sentai_cam_is_initialized()) {
      (void)sentai_cam_set_hw(snap.cam_hw_w, snap.cam_hw_h);
      sentai_camera_set_yuv_mode(snap.cam_yuv_mode);
      (void)sentai_cam_set_packed420(snap.cam_packed420);
      (void)sentai_cam_genlock_auto(snap.cam_genlock_auto);
      int rc = sentai_cam_init_full(snap.cam_streaming, snap.cam_fps,
                                    snap.cam_hflip, snap.cam_vflip);
      if (rc == 0) {
        s_restored.camera_ok = 1;
      } else {
        SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (2u << 8) | (uint32_t)(rc < 0 ? -rc : rc));
      }
    } else {
      s_restored.camera_ok = 1;
      if (snap.cam_streaming) {
        const int preload_mask = sentai_cam_preload_module_regs();
        if (preload_mask != 0) {
          if (!s_regs_sem) {
            s_regs_sem = xSemaphoreCreateBinaryStatic(&s_regs_sem_buf);
          }
          while (xSemaphoreTake(s_regs_sem, 0) == pdTRUE) {}
          TaskHandle_t h = xTaskCreateStatic(
              wave2_regs_task, "slp_regs", kRegsTaskStackWords, nullptr,
              tskIDLE_PRIORITY + 2, s_regs_stack, &s_regs_tcb);
          if (h != nullptr) {
            regs_async = true;
          } else {
            sentai_cam_write_preloaded_module_regs();
          }
        }
      }
    }
  }

  // 2. Lightweight local state: verbose (default 1), LED, IMU tap (I2C5), USB HTTP.
  sentai_verbose_set(snap.sys_verbose ? 1 : 0);
  s_restored.verbose = snap.sys_verbose ? 1 : 0;
  if (snap.io_led_on) {
    sentai_led_set(1);
    s_restored.led_on = 1;
  }
  if (snap.imu_tap_active) {
    int rc = sentai_imu_tap_start();
    if (rc == 0) {
      s_restored.imu_tap_ok = 1;
    } else {
      SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (5u << 8) | (uint32_t)(rc < 0 ? -rc : rc));
    }
  }
  if (snap.usb_httpd_active) {
    if (sentai_usb_ip_set(1) >= 0) {
      sentai_httpd_start();
      s_restored.usb_ip_ok = 1;
    } else {
      SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (6u << 8) | 1u);
    }
  }

  // 3. Mutually exclusive UART2 owner (crazy / link / mesh / uart / none).
  restore_uart_owner(&snap);

  // 4. Edge TPU clock mode + ALL loaded model slots (0..SENTAI_SLEEP_TPU_SLOTS-1).
  s_restored.tpu_mode = (uint8_t)sentai_tpu_get_mode();
  const bool need_tpu = (snap.tpu_slots_mask != 0u) || (snap.tpu_mode != s_restored.tpu_mode);
  if (need_tpu) {
    // coralmicro::Main() opens the Edge TPU concurrently (usually done at ~716 ms).
    if (sentai_tpu_wait_open_done(3000u) == 0) {
      SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (3u << 8) | 0xFEu);
      printf("[sleep] wave2: TPU open wait timed out; skipping TPU ops\r\n");
    } else {
      if (snap.tpu_mode <= 3u && snap.tpu_mode != (uint8_t)sentai_tpu_get_mode()) {
        int mrc = sentai_tpu_set_mode(snap.tpu_mode);
        if (mrc == 0) {
          s_restored.tpu_mode = snap.tpu_mode;
        } else {
          SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (3u << 8) | 0x80u | (uint32_t)(mrc < 0 ? -mrc : mrc));
        }
      }
      for (int slot = 0; slot < SENTAI_SLEEP_TPU_SLOTS; ++slot) {
        if (!(snap.tpu_slots_mask & (1u << slot))) continue;
        char path[SENTAI_SLEEP_PATH_MAX];
        memcpy(path, snap.tpu_slot_path[slot], sizeof(path));
        path[SENTAI_SLEEP_PATH_MAX - 1] = '\0';
        if (path[0] == '\0') continue;
        int rc = sentai_load_model_slot(slot, path);
        if (rc == 0) {
          s_restored.tpu_slots_mask |= (uint8_t)(1u << slot);
        } else {
          SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL,
                   (3u << 8) | ((uint32_t)slot << 4) | (uint32_t)((rc < 0 ? -rc : rc) & 0x0Fu));
          printf("[sleep] wave2 tpu slot %d load(%s) failed: %d\r\n", slot, path, rc);
        }
      }
    }
  }

  // 5. Join async "slp_regs" task (bounded) BEFORE sentai_cam_switch() and Wave-2 exit.
  if (regs_async) {
    if (xSemaphoreTake(s_regs_sem, pdMS_TO_TICKS(3000u)) != pdTRUE) {
      regs_join_ok = false;
      SERR_LOG(SERR_SYS_SLEEP_RESTORE_FAIL, (2u << 8) | 0xFDu);
      printf("[sleep] wave2: slp_regs join timed out\r\n");
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));  // let slp_regs finish vTaskDelete(nullptr)
    }
  }

  // 6. Camera post-regs finalization (resolution, ratio, active camera switch).
  if (wave1_cam_done && snap.cam_initialized && sentai_cam_is_initialized()) {
    if (snap.cam_out_w > 0 && snap.cam_out_h > 0) {
      (void)sentai_cam_set_res(snap.cam_out_w, snap.cam_out_h);
    }
    if (snap.cam_ratio_a <= 1000u && snap.cam_ratio_b <= 1000u) {
      (void)sentai_cam_ratio_set(snap.cam_ratio_a, snap.cam_ratio_b);
    }
    if (regs_join_ok && snap.cam_active_id <= 1u &&
        sentai_cam_current_id() != (int)snap.cam_active_id) {
      (void)sentai_cam_switch(snap.cam_active_id);
    }
  }

  s_restored.restore_ms = (vPortGetRunTimeCounterValue() - t0_us) / 1000u;
  printf("[sleep] restored: cam=%u tpu_slots=0x%X mode=%u uart=%s tap=%u httpd=%u (%lu ms wave2)\r\n",
         (unsigned)s_restored.camera_ok,
         (unsigned)s_restored.tpu_slots_mask,
         (unsigned)s_restored.tpu_mode,
         sentai_sleep_uart_owner_name(s_restored.uart_owner),
         (unsigned)s_restored.imu_tap_ok,
         (unsigned)s_restored.usb_ip_ok,
         (unsigned long)s_restored.restore_ms);
}

extern "C" void sentai_sleep_capture_live(sentai_sleep_state_t* out) {
  memset(out, 0, sizeof(*out));
  out->magic = SENTAI_SLEEP_STATE_MAGIC;
  out->version = SENTAI_SLEEP_STATE_VERSION;
  out->struct_size = sizeof(sentai_sleep_state_t);

  // Camera
  out->cam_initialized = sentai_cam_is_initialized() ? 1u : 0u;
  int streaming = 1, hflip = 0, vflip = 1;
  sentai_cam_get_init_params(&streaming, &hflip, &vflip);
  out->cam_streaming = streaming ? 1u : 0u;
  out->cam_yuv_mode = sentai_camera_get_yuv_mode() ? 1u : 0u;
  out->cam_packed420 = sentai_cam_get_packed420() ? 1u : 0u;
  out->cam_hflip = (int8_t)hflip;
  out->cam_vflip = (int8_t)vflip;
  out->cam_genlock_auto = (uint8_t)sentai_cam_genlock_auto(-1);
  out->cam_active_id = (uint8_t)(sentai_cam_current_id() & 1);
  out->cam_hw_w = (uint16_t)sentai_cam_get_width();
  out->cam_hw_h = (uint16_t)sentai_cam_get_height();
  out->cam_out_w = (uint16_t)sentai_cam_get_out_width();
  out->cam_out_h = (uint16_t)sentai_cam_get_out_height();
  out->cam_fps = (uint16_t)g_runtime_fps;
  uint32_t ra = 0, rb = 0;
  sentai_cam_ratio_get(&ra, &rb);
  out->cam_ratio_a = (uint16_t)(ra <= 1000u ? ra : 0u);
  out->cam_ratio_b = (uint16_t)(rb <= 1000u ? rb : 0u);

  // Edge TPU (all slots)
  out->tpu_mode = (uint8_t)sentai_tpu_get_mode();
  for (int slot = 0; slot < SENTAI_SLEEP_TPU_SLOTS; ++slot) {
    if (sentai_tpu_slot_is_ready(slot)) {
      if (sentai_tpu_get_slot_path(slot, out->tpu_slot_path[slot], SENTAI_SLEEP_PATH_MAX) > 0) {
        out->tpu_slots_mask |= (uint8_t)(1u << slot);
      }
    }
  }

  // UART2 mutually exclusive owner
  if (sentai_crazy_is_running()) {
    out->uart_owner = SENTAI_UART_OWNER_CRAZY;
    out->uart_baudrate = sentai_crazy_get_baudrate();
  } else if (sentai_link_is_running()) {
    int dbg = 0;
    out->uart_owner = SENTAI_UART_OWNER_LINK;
    sentai_link_get_params(&out->uart_baudrate, &out->link_sysid, &out->link_compid, &dbg);
    out->link_debug = (uint8_t)(dbg > 0 ? dbg : 0);
  } else if (sentai_mesh_is_running()) {
    out->uart_owner = SENTAI_UART_OWNER_MESH;
    out->uart_baudrate = sentai_mesh_get_baudrate();
  } else if (sentai_uart_serial_is_open()) {
    out->uart_owner = SENTAI_UART_OWNER_RAW;
    out->uart_baudrate = sentai_uart_get_baudrate();
  } else {
    out->uart_owner = SENTAI_UART_OWNER_NONE;
    out->uart_baudrate = 0;
  }

  // IMU / USB HTTP / IO / System
  out->imu_tap_active = sentai_imu_tap_is_running() ? 1u : 0u;
  out->usb_httpd_active = sentai_httpd_is_started() ? 1u : 0u;
  out->io_led_on = sentai_led_get() ? 1u : 0u;
  out->sys_verbose = sentai_verbose_get() ? 1u : 0u;

  out->crc32 = state_crc(out);
}

extern "C" uint32_t sentai_sleep_pack_lpgpr_hint(const sentai_sleep_state_t* st) {
  if (!st || !state_has_anything(st)) return 0u;
  uint32_t bits = SENTAI_LPGPR_RESTORE_BIT;
  if (st->cam_initialized) {
    const int mode = encode_cam_mode(st->cam_hw_w, st->cam_fps);
    if (mode >= 0) {
      // OV5640 driver default (-1/-1) corresponds to hflip=1, vflip=0.
      const uint32_t hf = (st->cam_hflip < 0) ? 1u : (st->cam_hflip ? 1u : 0u);
      const uint32_t vf = (st->cam_vflip < 0) ? 0u : (st->cam_vflip ? 1u : 0u);
      const uint32_t flip = (hf << 1) | vf;
      const uint32_t gl = (st->cam_genlock_auto <= 2u) ? st->cam_genlock_auto : 1u;

      bits |= (1u << 10);
      bits |= ((uint32_t)mode & 7u) << 11;
      if (st->cam_streaming) bits |= (1u << 14);
      if (st->cam_yuv_mode)  bits |= (1u << 15);
      if (st->cam_packed420) bits |= (1u << 3);
      bits |= (flip & 3u) << 4;
      bits |= (gl & 3u) << 6;
    }
  }
  return bits & SENTAI_LPGPR_HINT_MASK;
}

extern "C" uint32_t sentai_sleep_save_before_poweroff(int dry) {
  sentai_sleep_state_t snap{};
  sentai_sleep_capture_live(&snap);
  const uint32_t hint = sentai_sleep_pack_lpgpr_hint(&snap);

  if (dry) {
    printf("[sleep] dry persist: hint=0x%04lX cam=%u(%ux%u@%u yuv=%u p420=%u) "
           "tpu=0x%X(mode=%u) uart=%s(%lu) tap=%u httpd=%u led=%u verb=%u\r\n",
           (unsigned long)hint,
           (unsigned)snap.cam_initialized,
           (unsigned)snap.cam_hw_w, (unsigned)snap.cam_hw_h, (unsigned)snap.cam_fps,
           (unsigned)snap.cam_yuv_mode, (unsigned)snap.cam_packed420,
           (unsigned)snap.tpu_slots_mask, (unsigned)snap.tpu_mode,
           sentai_sleep_uart_owner_name(snap.uart_owner), (unsigned long)snap.uart_baudrate,
           (unsigned)snap.imu_tap_active, (unsigned)snap.usb_httpd_active,
           (unsigned)snap.io_led_on, (unsigned)snap.sys_verbose);
    return hint;
  }

  if (hint == 0u) {
    // Nothing active to persist — avoid writing an empty snapshot.
    return 0u;
  }

  if (!FxUserIsMounted()) {
    SERR_LOG(SERR_SYS_SLEEP_SAVE_FAIL, 1u);
    printf("[sleep] SD not mounted; clearing restore bit so Wave 2 cannot load stale state\r\n");
    return 0u;
  }

  // Lazy-load existing SD snapshot once on cold boot so write-on-change skips
  // rewriting identical state even on the first sleep after cold boot.
  if (!s_cached_valid) {
    sentai_sleep_state_t existing{};
    if (sentai_sleep_read_persisted(&existing)) {
      s_cached_state = existing;
      s_cached_valid = true;
    }
  }

  if (s_cached_valid && memcmp(&snap, &s_cached_state, sizeof(snap)) == 0) {
    printf("[sleep] state unchanged (0 SD writes), LP hint=0x%04lX\r\n",
           (unsigned long)hint);
    return hint;
  }

  // Atomic save on microSD (FileX fault-tolerant journal): mkdir -> write tmp -> sync -> rename -> sync.
  // On any failure, return 0u (clear SENTAI_LPGPR_RESTORE_BIT) so Wave 2 never
  // restores a stale snapshot from an earlier sleep (SYS-H0).
  if (!FxUserDirExists(kSleepDir) && !FxUserMakeDir(kSleepDir)) {
    SERR_LOG(SERR_SYS_SLEEP_SAVE_FAIL, 2u);
    return 0u;
  }
  if (!FxUserWriteFile(kSleepTmp, reinterpret_cast<const uint8_t*>(&snap), sizeof(snap))) {
    SERR_LOG(SERR_SYS_SLEEP_SAVE_FAIL, 3u);
    return 0u;
  }
  if (!FxUserSync()) {
    SERR_LOG(SERR_SYS_SLEEP_SAVE_FAIL, 4u);
    return 0u;
  }
  s_cached_valid = false;
  if (FxUserFileExists(kSleepPath)) {
    (void)FxUserRemove(kSleepPath);
  }
  if (FxUserRename(kSleepTmp, kSleepPath) != 0) {
    SERR_LOG(SERR_SYS_SLEEP_SAVE_FAIL, 5u);
    return 0u;
  }
  if (!FxUserSync()) {
    SERR_LOG(SERR_SYS_SLEEP_SAVE_FAIL, 6u);
    return 0u;
  }

  s_cached_state = snap;
  s_cached_valid = true;
  printf("[sleep] persisted %u B to %s (crc=0x%08lX, LP hint=0x%04lX)\r\n",
         (unsigned)sizeof(snap), kSleepPath, (unsigned long)snap.crc32,
         (unsigned long)hint);
  return hint;
}

extern "C" void sentai_sleep_get_restored(sentai_sleep_restored_t* out) {
  if (out) *out = s_restored;
}

extern "C" int sentai_sleep_clear_persisted(void) {
  s_cached_valid = false;
  memset(&s_cached_state, 0, sizeof(s_cached_state));
  if (!FxUserIsMounted()) return 0;
  if (!FxUserFileExists(kSleepPath)) return 1;
  return (FxUserRemove(kSleepPath) == 0 && FxUserSync()) ? 1 : 0;
}
