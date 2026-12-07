// Copyright 2022 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <vector>
#include "build_version.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_soc_src.h"

#include "libs/base/filesystem.h"
// applsci energy sweep: read persisted Edge TPU clock in Main() (see below).
extern "C" size_t FxUserReadFile(const char* path, uint8_t* buf, size_t size);
#include "libs/base/fx_user_fs.h"
#include "libs/base/gpio.h"
#include "libs/base/ipc_m7.h"
#include "libs/base/led.h"
#include "examples/sentai_runtime/flow_shared.h"
#include "examples/sentai_runtime/sentai_sleep_state.h"
#include "libs/base/reset.h"
#include "libs/camera/camera_support.h"
#include "libs/base/utils.h"   // GetSerialNumber (board UID)
#if (__CORTEX_M == 7)
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/cm7/fsl_cache.h"
#endif
#include "libs/tpu/edgetpu_manager.h"
#include "libs/tpu/edgetpu_task.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"

extern "C" {
#include "micropython_task.h"
#include "detection_task.h"

// Boot diagnostic getters defined in libs/base/main_freertos_m7.cc.
uint32_t sentai_boot_prev_progress(void);
uint32_t sentai_boot_storage_attempts(void);
uint32_t sentai_boot_sram_magic(void);
uint32_t sentai_boot_sram_check(void);
uint32_t sentai_boot_gpr_snap(int);
void     sentai_boot_progress_mark(uint32_t);
void     sentai_storage_boot_succeeded(void);
int      sentai_storage_mode_active(void);
}

#include "sentai_vision_common.h"
#include "sentai_error.h"
#include "sentai_fault.h"
#include "sentai_health.h"
#include "sentai_fs_task.h"
#include "sentai_pxp_shim.h"
#include "sentai_fr.h"
#include "sentai_fr_task.h"
#include "sentai_runtime_internal.h"

// ===================== Camera pipeline optimizations ========================
// Set to 1 to enable, 0 to disable (safe revert).  Build #197+
//
// SENTAI_OPT_FAST_POLL   — reduce GetRawFrame poll from 50ms to 5ms (~22ms less latency)
// SENTAI_DBG_COLOR_ORDER — print first 4 pixels after PXP (once) to verify R/G/B order
// ============================================================================
#define SENTAI_OPT_FAST_POLL    1
#define SENTAI_DBG_COLOR_ORDER  0   // verified — R channel is ch0

// Performs object detection with SSD MobileNet, running on the Edge TPU,
// using a local bitmap file as input.
//
// To build and flash from coralmicro root:
//    bash build.sh
//    python3 scripts/flashtool.py -e detect_image

// [start-sphinx-snippet:detect-image]

// Strong override of the weak default in libs/usb/usb_device_task.cc.
// The string is published as the USB Product descriptor so that
// `lsusb -v -d 1fc9:c0a1` (or just `lsusb`) shows the running build
// number — quick visual confirmation that flashtool succeeded.
// Board serial = the 64-bit OCOTP UNIQUE_ID (fuse words 0x900/0x910), as 16
// lower-case hex digits -- the same string the USB iSerial descriptor
// carries (coralmicro::GetSerialNumber).  Stable per chip, so hosts can
// target one board with /dev/serial/by-id even with several plugged in.
extern "C" const char *sentai_board_serial(void) {
    static char s[17];
    static bool init = false;
    if (!init) {
        std::string ser = coralmicro::GetSerialNumber();
        snprintf(s, sizeof(s), "%s", ser.c_str());
        init = true;
    }
    return s;
}

// Short board id = last 4 hex digits of the serial (enough to tell the
// bench boards apart at a glance); shown in sentai.version() and in the
// USB product string so plain `lsusb` lists build AND board.
extern "C" const char *sentai_board_id_short(void) {
    const char *ser = sentai_board_serial();
    size_t n = strlen(ser);
    return (n >= 4) ? ser + n - 4 : ser;
}

extern "C" const char *sentai_build_version_string(void) {
    static char s[96];
    static bool init = false;
    if (!init) {
        snprintf(s, sizeof(s),
                 "autonomous.ro SentAI v1.1 build #%d board %s", BUILD_VERSION,
                 sentai_board_id_short());
        init = true;
    }
    return s;
}

namespace coralmicro {

namespace {

static TickType_t app_start_tick = 0;

void logf(const char* fmt, ...) {
  TickType_t now = xTaskGetTickCount();
  uint32_t elapsed_ms = (now - app_start_tick) * portTICK_PERIOD_MS;
  uint32_t mins = elapsed_ms / 60000;
  uint32_t secs = (elapsed_ms % 60000) / 1000;
  uint32_t ms   = elapsed_ms % 1000;
  printf("[%02lu:%02lu:%03lu] ", (unsigned long)mins, (unsigned long)secs, (unsigned long)ms);
  va_list args;
  va_start(args, fmt);
  vprintf(fmt, args);
  va_end(args);
}

extern "C" int  sentai_fs_boot_wait(uint32_t timeout_ms);
extern "C" void sentai_power_mark_boot_ok(void);

volatile int g_sentai_tpu_open_done = 0;

void Main() {
  logf("SentAI MicroPython Runtime\r\n");

  // applsci energy sweep (WS0): persist the Edge TPU clock across reboots via a
  // one-char file "/tpu_mode" ('0'=kLow '1'=kMedium '2'=kHigh '3'=kMax).  Read
  // here so the device is opened ONCE, cleanly, at the requested clock — no
  // runtime set_mode() reopen (which can wedge the USB/TPU).  Missing/invalid
  // file => keep the compile-time default (kMax).
  {
    uint8_t mb[4] = {0};
    if (::FxUserReadFile("/tpu_mode", mb, sizeof(mb)) > 0) {
      switch (mb[0]) {
        case '0': g_tpu_mode = PerformanceMode::kLow;    break;
        case '1': g_tpu_mode = PerformanceMode::kMedium; break;
        case '2': g_tpu_mode = PerformanceMode::kHigh;   break;
        case '3': g_tpu_mode = PerformanceMode::kMax;    break;
        default: break;
      }
    }
  }

  // Open EdgeTPU on this task (not app_main) to avoid interfering with USB init
  coralmicro::PerformanceMode tpu_mode = g_tpu_mode;
  g_tpu_context = EdgeTpuManager::GetSingleton()->OpenDevice(tpu_mode);
  sentai_health_periph(PERIPH_TPU, g_tpu_context ? 1 : 0);
  if (!g_tpu_context) {
    logf("ERROR: Failed to get EdgeTpu context\r\n");
  } else {
    logf("Edge TPU opened (mode %d)\r\n", static_cast<int>(tpu_mode));
  }
  g_sentai_tpu_open_done = 1;

  // SYS-C4: Defer boot_complete() (which clears SRC_GPR1) and kFastBoot until
  // BOTH Edge TPU OpenDevice() AND fs_boot (SD mount + IMU + Wave-2) finish.
  // g_sentai_tpu_open_done is already set above so Wave-2 never deadlocks.
  (void)sentai_fs_boot_wait(25000u);
  sentai_health_boot_complete();
  if (sentai_health_system_mode() == SYS_MODE_NORMAL) {
    sentai_power_mark_boot_ok();   // fast next boot (EXP-s279)
  }
  logf("Boot complete, system mode: %s\r\n",
       sentai_health_system_mode() == SYS_MODE_NORMAL ? "NORMAL" :
       sentai_health_system_mode() == SYS_MODE_DEGRADED ? "DEGRADED" :
       sentai_health_system_mode() == SYS_MODE_SAFE ? "SAFE" :
       sentai_health_system_mode() == SYS_MODE_RECOVERY ? "RECOVERY" : "?");

  // Park this task forever - model loading happens from Python.
  // Loop ensures an accidental vTaskResume can never return out of app_main.
  for (;;) {
    vTaskSuspend(NULL);
  }
}

}  // namespace
}  // namespace coralmicro

extern "C" int sentai_tpu_wait_open_done(uint32_t timeout_ms) {
  for (uint32_t waited = 0; !coralmicro::g_sentai_tpu_open_done && waited < timeout_ms; waited += 5u) {
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return coralmicro::g_sentai_tpu_open_done;
}

// EXP-s279: 1 once the SD mount and the boot steps that depend on it have finished (mounted or not).
static volatile int g_sentai_fs_boot_done = 0;
extern "C" int sentai_fs_boot_wait(uint32_t timeout_ms) {
  for (uint32_t waited = 0; !g_sentai_fs_boot_done && waited < timeout_ms; waited += 10) vTaskDelay(pdMS_TO_TICKS(10));
  return g_sentai_fs_boot_done;
}

// Enter RECOVERY MODE: minimal USB + REPL only, no application code.
// Called when boot_attempts >= 3 (consecutive crash/hang loop detected).
// USB CDC is already up (initialized by main_freertos before app_main),
// so the board is ALWAYS reflashable without button press.
// NEVER returns — skips coralmicro::Main() / TPU / crazy / main.py (SYS-C4).
[[noreturn]] static void enter_recovery_mode(uint32_t attempts) {
    sentai_set_recovery_mode(1);
    // Unblock mp_repl immediately (fs_boot task is not spawned in recovery, SYS-C4).
    g_sentai_fs_boot_done = 1;

    // Minimal subsystem init — only what REPL needs
    sentai_health_init();
    // Latch sticky RECOVERY mode before any health updates (HLT-H1).
    sentai_health_set_recovery_mode();
    sentai_boot_log_init();
    coralmicro::app_start_tick = xTaskGetTickCount();

    // Log to UART and boot log RAM buffer
    SERR_LOG(SERR_SYS_RECOVERY_MODE, attempts);
    coralmicro::logf("\r\n*** RECOVERY MODE *** boot loop after %lu attempts\r\n",
                     (unsigned long)attempts);
    coralmicro::logf("[recovery] last_progress=0x%02lX storage_attempts=%lu sram_magic=%08lX\r\n",
                     (unsigned long)::sentai_boot_prev_progress(),
                     (unsigned long)::sentai_boot_storage_attempts(),
                     (unsigned long)::sentai_boot_sram_magic());
    coralmicro::logf("Reflash: .venv-flash/bin/python3 scripts/flashtool.py -e sentai_runtime\r\n");

    // Start MicroPython REPL — user can inspect status and reflash
    micropython_start_repl_task(16384, tskIDLE_PRIORITY + 1);

    // Start recovery watchdog (unconditionally kicks — recovery mode never crashes)
    sentai_start_recovery_watchdog("rcv_wdog");

    // Clear SRC_GPR1 boot counter (RECOVERY mode stays sticky per HLT-H1).
    sentai_health_boot_complete();

    coralmicro::logf("Recovery: REPL active, boot counter cleared (TPU/crazy/main.py skipped).\r\n");

    // Park cleanly without calling coralmicro::Main() / OpenDevice() (SYS-C4).
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// FreeRTOS hook: Called when stack overflow is detected
extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask,
                                              char* pcTaskName) {
    (void)xTask;
    __asm volatile("cpsid i" ::: "memory");
    // Pack first 4 chars of task name into a uint32 for the breadcrumb
    uint32_t name_hash = 0;
    for (int i = 0; i < 4 && pcTaskName[i]; i++) {
        name_hash = (name_hash << 8) | (uint8_t)pcTaskName[i];
    }
    // This hook runs from vTaskSwitchContext inside PendSV (handler mode):
    // printf / SERR_LOG / dmesg take task-level critical sections there
    // and trip configASSERT, which re-entered the reset path and lost the
    // record (2026-10-31 audit base-M1).  Breadcrumb + text go through the
    // fault-safe path instead; the text surfaces in /log/crash_prev.txt.
    sentai_fault_stack_overflow_record(pcTaskName, name_hash,
                                       (uint32_t)__builtin_return_address(0));
    // Reset immediately preserving PRIGROUP + DSB (FLT-H2)
    __asm volatile("dsb 0xF" ::: "memory");
    volatile uint32_t* aircr = (volatile uint32_t*)0xE000ED0CUL;
    uint32_t prigroup = (*aircr) & 0x00000700UL;
    *aircr = (0x5FAUL << 16U) | prigroup | (1UL << 2U);
    __asm volatile("dsb 0xF" ::: "memory");
    for (;;) {}
}

// SD-card user FS entry points used by app_main (libs/base/fx_user_fs.cc,
// libs/base/main_freertos_m7.cc).  Linkage specs must be at file scope.
extern "C" int  FxUserBootMount(uint32_t deadline_ms);
extern "C" int  FxUserOpenBlockOnly(void);
extern "C" int  sentai_storage_log_flush_to_fs(void);
extern "C" void sentai_msc_set_unit_ready(int on);

// EXP-s279: deep power-down support (sentai_power.cc).
extern "C" void sentai_power_boot_snapshot(void);
extern "C" void sentai_power_mark_boot_ok(void);
extern "C" void sentai_boot_stamp(int i);   // SRTC stamps, sentai.sys.boot_stamps()

extern "C" void app_main(void* param) {
  (void)param;

  // Diagnostic checkpoint: app_main reached.
  sentai_boot_progress_mark(0x10);

  // === PHASE 8: BOOT LOOP DETECTION — MUST BE FIRST ===
  // SRC_GPR[kSRC_GeneralPurposeRegister1] survives warm reset (WDOG / SW reset)
  // but is cleared on cold boot (power cycle). Provides automatic anti-brick:
  //   - Increment counter on every boot attempt
  //   - If >= 3 consecutive failed boots → automatic RECOVERY MODE (no user action)
  //   - Counter cleared by sentai_health_boot_complete() after healthy boot
  // USB CDC is already up (init'd in main_freertos before vTaskStartScheduler),
  // so NXP USB ID is visible even in recovery mode — board can ALWAYS be reflashed.
  //
  // Also reads and immediately clears any crash breadcrumb left in GPR2-8 by a
  // previous fault handler (HardFault, stack overflow, malloc fail, assert).
  // The record is written to /log/crash.log below, after LFS mounts.

  // Read crash record from previous boot BEFORE clearing GPRs.
  static sentai_crash_record_t s_prev_crash;   // static: used by the fs_boot task below
  static bool s_has_prev_crash;
  s_has_prev_crash = sentai_fault_read(&s_prev_crash);
  sentai_fault_clear();  // clear immediately so fresh crashes get their own slot

  {
    uint32_t boot_attempts = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister1);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister1, boot_attempts + 1);
    SERR_LOG(SERR_SYS_BOOT_ATTEMPT, boot_attempts + 1);
    if (boot_attempts >= 3) {
      enter_recovery_mode(boot_attempts);  // [[noreturn]]
    }
  }

  // Record wake reason after the 3-strike recovery gate so an I2C5 IMU fault
  // during boot_snapshot() can never bypass anti-brick recovery (Slice 1).
  sentai_power_boot_snapshot();   // why are we up: rtc / motion / sound / power (EXP-s279)

  // Initialize health monitoring FIRST
  sentai_health_init();

  // Initialize the sentai_prep slot table (refcounts=0, frame_div=1,
  // counters=0).  BSS-zero is defensive (sentai_prep_tick_frame
  // treats frame_div==0 as 1), but an explicit init keeps the
  // contract clean per [[op-s10-w11-prep-pipeline]] and avoids
  // surprise if BSS layout ever changes.
  extern void sentai_prep_init(void);
  sentai_prep_init();

  // Initialize Flight Recorder per-channel mutexes and state deterministically
  // at single-threaded boot before any printf/worker threads start (FR-C2).
  (void)sentai_fr_init();

  // Initialize boot logging FIRST (before any printf)
  sentai_boot_log_init();
  sentai_boot_stamp(0);   // boot log initialised
  sentai_boot_progress_mark(0x11);
  
  coralmicro::app_start_tick = xTaskGetTickCount();
  coralmicro::logf("\r\nSentAI build #%d (%s)\r\n", BUILD_VERSION, BUILD_TIMESTAMP);

  // ArUco benchmark exposed via sentai.diag.aruco_bench() from REPL.

  // Check and log previous reset reason
  coralmicro::ResetStats stats = coralmicro::ResetGetStats();
  if (stats.reset_reason != 0) {
    coralmicro::logf("Reset reason: 0x%08lX ", (unsigned long)stats.reset_reason);
    if (stats.reset_reason & kSRC_M7CoreWdogResetFlag) {
      coralmicro::logf("[WATCHDOG#%lu] ", (unsigned long)stats.watchdog_resets);
      // Log watchdog reset to crash log
      sentai_crash_log("BOOT_AFTER_WATCHDOG", "Previous reset was watchdog timeout");
    }
    if (stats.reset_reason & kSRC_M7CoreM7LockUpResetFlag) {
      coralmicro::logf("[LOCKUP#%lu] ", (unsigned long)stats.lockup_resets);
      sentai_crash_log("BOOT_AFTER_LOCKUP", "Previous reset was CPU lockup");
    }
    coralmicro::logf("\r\n");
  }

  // Dump phase-corr breadcrumbs from previous run if any.  Survives
  // CPU reset / WDOG via .sdram_bss persistence.  Ring is
  // self-clearing on first use, so nominal boot prints "no prior".
  extern void sentai_flow_phase_corr_dump_bc(void);
  sentai_flow_phase_corr_dump_bc();

  // EXP-s279: the SD mount takes ~1.6 s of the ~1.65 s app boot (boot_stamps, build 1809).  It and
  // the steps that need the card (boot log file, storage log, crash record) run in their own task;
  // app_main goes on to the REPL, the watchdog and boot-complete.  main.py waits for
  // sentai_fs_boot_wait() (micropython_task.c).  Storage mode keeps the old synchronous order.
  static auto fs_boot_steps = []() {
  sentai_boot_stamp(1);   // before the SD mount
  // === User filesystem: microSD card (2026-10-30) ===
  // FileX over fx_sd_driver, mounted HERE (post-scheduler) because the
  // USDHC host blocks on FreeRTOS events.  Outcomes:
  //   mounted      -> boot_log_fs_init() below writes /log/* to the card
  //   no/bad card  -> SAFE MODE: FxUserIsMounted()==0, every FxUser* call
  //                   returns a clean error, logs stay in the SDRAM ring,
  //                   USB CDC + REPL + radio are unaffected (anti-brick §M).
  // Storage mode opens only the block layer and then tells MSC the medium
  // is present, so the host mounts the raw card like a USB card reader.
  {
    if (!sentai_storage_mode_active()) {
      /* Bounded: 20 s covers a 64 GB FAT32 free-cluster scan with margin;
       * a corrupt volume that never returns leaves us in SAFE MODE. */
      (void)FxUserBootMount(20000u);
      sentai_health_periph(PERIPH_SD, FxUserIsMounted() ? 1 : 0);
      if (FxUserIsMounted()) {
        /* A previous storage-mode session may have left a debug log in
         * SDRAM; persist it now that the volume is mounted. */
        int storage_log_bytes = sentai_storage_log_flush_to_fs();
        if (storage_log_bytes > 0) {
          coralmicro::logf("[storage] flushed %d bytes of debug log to /log/storage_debug.log\r\n",
                           storage_log_bytes);
        }
      } else {
        coralmicro::logf("[fs] SD card not mounted -- SAFE MODE (logs stay in RAM)\r\n");
      }
    } else {
      if (FxUserOpenBlockOnly()) {
        sentai_msc_set_unit_ready(1);
      } else {
        coralmicro::logf("[storage] SD block layer unavailable -- MSC reports no medium\r\n");
      }
    }
  }

  sentai_boot_stamp(2);   // SD mounted
  // Initialize boot log file on the (now mounted) user FS
  sentai_boot_log_fs_init();
  sentai_boot_progress_mark(0x12);
  coralmicro::logf("Boot logging to /log/boot.log\r\n");
  sentai_boot_stamp(3);   // boot log on the card

  // Log the boot-mode flag so we can diagnose if drive(1) actually wrote
  // the magic and survived the warm reset.  We log ALL persistence signals
  // (DTC-RAM struct + GPR9/10/11/12/15/16) to learn empirically which ones
  // survive NVIC_SystemReset on this silicon.  SRAM is authoritative.
  // (declarations now at file scope inside extern "C" block above)
  coralmicro::logf("[boot-mode] storage=%d attempts=%lu prev_progress=0x%02lX "
                   "sram=%08lX/%08lX GPR9=%08lX GPR10=%08lX GPR11=%08lX "
                   "GPR12=%08lX GPR15=%08lX GPR16=%08lX\r\n",
                   sentai_storage_mode_active(),
                   (unsigned long)sentai_boot_storage_attempts(),
                   (unsigned long)sentai_boot_prev_progress(),
                   (unsigned long)sentai_boot_sram_magic(),
                   (unsigned long)sentai_boot_sram_check(),
                   (unsigned long)sentai_boot_gpr_snap(0),
                   (unsigned long)sentai_boot_gpr_snap(1),
                   (unsigned long)sentai_boot_gpr_snap(2),
                   (unsigned long)sentai_boot_gpr_snap(3),
                   (unsigned long)sentai_boot_gpr_snap(4),
                   (unsigned long)sentai_boot_gpr_snap(5));

  // Write crash breadcrumb from previous boot to /log/crash.log (LFS now ready)
  if (s_has_prev_crash) {
    // Map error code to a short name
    const char* fault_name;
    switch (s_prev_crash.code) {
      case SERR_SYS_HARDFAULT:   fault_name = "HARDFAULT";   break;
      case SERR_SYS_STACK_OVF:   fault_name = "STACK_OVF";   break;
      case SERR_SYS_MALLOC_FAIL: fault_name = "MALLOC_FAIL"; break;
      case SERR_SYS_ASSERT:      fault_name = "ASSERT";       break;
      case SERR_SYS_BUS_FAULT:   fault_name = "BUS_FAULT";   break;
      case SERR_SYS_USAGE_FAULT: fault_name = "USAGE_FAULT"; break;
      case SERR_SYS_WATCHPOINT:  fault_name = "WATCHPOINT"; break;
      case SERR_SYS_MEMMANAGE:   fault_name = "MEMMANAGE";   break;
      default:                   fault_name = "UNKNOWN_FAULT"; break;
    }
    // Decode CFSR into a short readable flag string
    char cfsr_flags[128] = "";
    uint32_t cf = s_prev_crash.cfsr;
    // Bit positions per ARM DDI0403 (CFSR = MMFSR[7:0] | BFSR[15:8] |
    // UFSR[31:16]).  The previous table was shifted (0x200 was labelled
    // INVSTATE, 0x1000 PRECISERR ...) and mislabelled every bus fault
    // (found on the EXP-s249 crash probe, build 1645).  VECTTBL lives in
    // HFSR, not CFSR, and is not recorded in the breadcrumb.
    if (cf & 0x00000001UL) strncat(cfsr_flags, "IACCVIOL ",   sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000002UL) strncat(cfsr_flags, "DACCVIOL ",   sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000008UL) strncat(cfsr_flags, "MUNSTKERR ",  sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000010UL) strncat(cfsr_flags, "MSTKERR ",    sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000100UL) strncat(cfsr_flags, "IBUSERR ",    sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000200UL) strncat(cfsr_flags, "PRECISERR ",  sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000400UL) strncat(cfsr_flags, "IMPRECISERR ", sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00000800UL) strncat(cfsr_flags, "BUNSTKERR ",  sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00001000UL) strncat(cfsr_flags, "BSTKERR ",    sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00010000UL) strncat(cfsr_flags, "UNDEFINSTR ", sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00020000UL) strncat(cfsr_flags, "INVSTATE ",   sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00040000UL) strncat(cfsr_flags, "INVPC ",      sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x00080000UL) strncat(cfsr_flags, "NOCP ",       sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x01000000UL) strncat(cfsr_flags, "UNALIGNED ",  sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cf & 0x02000000UL) strncat(cfsr_flags, "DIVBYZERO ",  sizeof(cfsr_flags)-strlen(cfsr_flags)-1);
    if (cfsr_flags[0] == '\0') strncat(cfsr_flags, "-", sizeof(cfsr_flags)-1);

    char details[220];
    snprintf(details, sizeof(details),
             "code=0x%04X PC=0x%08lX LR=0x%08lX "
             "CFSR=0x%08lX[%s] BFAR=0x%08lX up=%lums r0=0x%08lX",
             (unsigned)s_prev_crash.code,
             (unsigned long)s_prev_crash.pc,
             (unsigned long)s_prev_crash.lr,
             (unsigned long)s_prev_crash.cfsr,
             cfsr_flags,
             (unsigned long)s_prev_crash.fault_addr,
             (unsigned long)s_prev_crash.uptime_ms,
             (unsigned long)s_prev_crash.r0);
    sentai_crash_log(fault_name, details);
    coralmicro::logf("Prev crash recovered: %s %s\r\n", fault_name, details);
  }

  sentai_boot_stamp(4);   // crash record handled
  // OP-S10-W27-T6: probe the IMU (~29 ms exit-deep-power-down delay) inside
  // fs_boot so it overlaps with TPU bring-up and REPL startup instead of
  // sitting on the app_main critical path.
  if (!sentai_storage_mode_active()) {
    extern int sentai_imu_init(void);
    sentai_health_periph(PERIPH_IMU, sentai_imu_init() == 0 ? 1 : 0);
    sentai_boot_stamp(7);   // IMU probed
    sentai_health_led_start();
    // OP-S10-W27: Wave-2 sleep wakeup restore (SD snapshot -> cam regs/switch/ratio,
    // UART2 owner, IMU tap, USB HTTP, LED, verbose, TPU clock + all model slots).
    // Runs before g_sentai_fs_boot_done = 1 so peripherals are ready before /main.py.
    if (sentai_sleep_restore_pending() && !sentai_is_recovery_mode()) {
      sentai_sleep_run_wave2();
    }
  }
  };
  if (sentai_storage_mode_active()) {
    fs_boot_steps();
    g_sentai_fs_boot_done = 1;
  } else if (xTaskCreate([](void*) {
                 fs_boot_steps();
                 sentai_boot_stamp(8);   // card-dependent boot steps finished
                 g_sentai_fs_boot_done = 1;
                 vTaskDelete(nullptr);
               }, "fs_boot", 4096, nullptr, uxTaskPriorityGet(nullptr), nullptr) != pdPASS) {
    fs_boot_steps();                      // no task: fall back to the synchronous boot
    g_sentai_fs_boot_done = 1;
  }
  // User button task: waits for notification from ISR, then enters
  // storage mode by calling sentai_usb_drive_set(1).  That writes the
  // SRC_GPR15 magic and warm-resets the CPU; on the next boot the
  // composite descriptor exposes only ACM + MSC and /dev/sda comes up.
  // Pressing the physical RESET button (HW POR) clears SRC_GPR15 and
  // returns the board to default REPL+IP mode.
  static TaskHandle_t s_btn_task = nullptr;
  xTaskCreate([](void*) {
    for (;;) {
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      if (sentai_storage_mode_active()) continue;
      extern int sentai_usb_drive_set(int on);
      extern void sentai_safe_boot_clear(void);
      printf("\r\n[btn] User button -> storage mode\r\n");
      sentai_safe_boot_clear();
      sentai_fs_prepare_poweroff();
      sentai_usb_drive_set(1);  // never returns (warm reset)
    }
  }, "btn_usb", configMINIMAL_STACK_SIZE * 4, nullptr,
     tskIDLE_PRIORITY + 1, &s_btn_task);

  // ISR only sends a notification — no flash/LFS work in interrupt context.
  coralmicro::GpioConfigureInterrupt(
      coralmicro::Gpio::kUserButton,
      coralmicro::GpioInterruptMode::kIntModeFalling,
      [&]() {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_btn_task, &woken);
        portYIELD_FROM_ISR(woken);
      },
      /*debounce_interval_us=*/200 * 1000);
  coralmicro::logf("User button -> sentai.usb.drive(1)  [enter STORAGE mode]\r\n");

  // ---- STORAGE mode short-circuit ----
  // In storage mode the host owns the NAND volume through MSC. Keep the
  // CDC REPL alive so the operator can explicitly call sentai.usb.drive(0)
  // after unmounting the host drive, but do not start HTTP, FileX tasks, or
  // the sensing pipeline. Filesystem-facing Python APIs reject access while
  // sentai_usb_drive_get() is true.
  if (sentai_storage_mode_active()) {
    sentai_boot_progress_mark(0x13);
    coralmicro::logf(
        "** STORAGE MODE active — MSC + REPL enabled, IP/pipeline disabled.\r\n"
        "** Unmount/eject the host drive, then run sentai.usb.drive(0)\r\n"
        "** from REPL to return to default mode.\r\n");
    sentai_start_recovery_watchdog("stg_wdog");
    sentai_health_boot_complete();
    // Reaching here means storage-mode boot survived all early init (USB
    // descriptor registration, MSC class init, FreeRTOS scheduler).  Clear
    // the crash-loop counter so the next drive(1) gets a fresh budget.
    sentai_storage_boot_succeeded();

    coralmicro::logf("Starting MicroPython REPL task in storage mode...\r\n");
    micropython_start_repl_task(16384, tskIDLE_PRIORITY + 1);
    for (;;) {
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
  }

  // OP-S10-W27: Wave-1 wakeup restore (from SNVS->LPGPR[0] hint) launches
  // camera init immediately at ~263 ms in parallel with Edge TPU DFU and SD mount.
  if (sentai_sleep_restore_pending() && !sentai_is_recovery_mode()) {
    sentai_sleep_start_wave1();
  }

  sentai_boot_stamp(5);   // before the REPL task
  // Launch MicroPython REPL task (interactive Python over serial)
  coralmicro::logf("Starting MicroPython REPL task...\r\n");
  micropython_start_repl_task(16384, tskIDLE_PRIORITY + 1);

  sentai_boot_stamp(6);   // REPL task created
  // Start combined watchdog (monitors HTTP + REPL, auto-resets if both dead)
  sentai_start_network_watchdog();
  coralmicro::logf("Watchdog started (WDOG1 30 s; resets only if the scheduler stalls — idle is not a fault)\r\n");

  // M4 offload DISABLED 2026-05-05 (build #1130+): SAD moved to M7
  // entirely (see flow_task.cc header).  M4 had unreliable SysTick
  // calibration without BOARD_InitBootClocks (would have reset M7's
  // camera/I2C if called).  M7 has cycles to spare and avoids the
  // cross-core sync + watchdog complications.
  coralmicro::logf("M4 offload: disabled (flow runs on M7).\r\n");

  // SYS-C4: coralmicro::Main() opens EdgeTPU, waits for fs_boot, then calls
  // sentai_health_boot_complete() + sentai_power_mark_boot_ok() before parking.
  coralmicro::Main();
  // Main() parks itself in an infinite vTaskSuspend loop - never returns
}

// Runtime opt-in for the M4 core.  Called by MicroPython via
// sentai.flow.m4_enable().  Once started, the M4 cannot be stopped
// without a full system reset.
//
// Liveness is determined via the shared-memory magic the M4 writes
// in flow_task_m4.cc::app_main — the RPMsg-based `M4IsAlive()` path
// is not wired up on our build (we skip IpcM4::Init on purpose to
// avoid re-initialising the M7-owned pins/clocks), so it always
// times out even though the M4 is perfectly healthy.
//
// Return codes:
//    0  : already running, or just started successfully
//   -1  : no M4 image linked into this firmware
//   -3  : M4 did not publish its magic within 2 s of StartM4 — fatal
//         for the flow feature but does NOT touch M7 operation.
// (sentai_flow_m4_enable / sentai_flow_enable now defined in
// flow_task.cc -- M4 stack retired 2026-05-05.)

// ---- System LittleFS (NAND) raw access for diagnostics -------------------
// Bounded, static-buffer readers over the NAND system partition (the one
// the ROM/elf_loader boots from: /default.elf).  Used to confirm what a
// persistent flashtool run actually left on the NAND when the board cannot
// boot from flash (board rev 2026-10 boot straps, EXP-s248/s253).
// (lfs.h and coralmicro::Lfs() come from libs/base/filesystem.h)
// DTCM (m_data) is full to the byte: cold diagnostic buffers go to SDRAM.
__attribute__((section(".sdram_bss"))) static uint8_t g_sysfs_scan_buf[4096 + 64];
__attribute__((section(".sdram_bss"))) uint8_t g_sysfs_read_buf[512];

extern "C" int sentai_sysfs_size(const char* path) {
  lfs_t* lfs = coralmicro::Lfs();
  if (!lfs) return -1;
  lfs_file_t f;
  if (lfs_file_open(lfs, &f, path, LFS_O_RDONLY) < 0) return -2;
  lfs_soff_t sz = lfs_file_size(lfs, &f);
  lfs_file_close(lfs, &f);
  return (int)sz;
}

extern "C" int sentai_sysfs_read(const char* path, uint32_t off, uint8_t* buf, uint32_t n) {
  lfs_t* lfs = coralmicro::Lfs();
  if (!lfs) return -1;
  lfs_file_t f;
  if (lfs_file_open(lfs, &f, path, LFS_O_RDONLY) < 0) return -2;
  int rc = -3;
  if (lfs_file_seek(lfs, &f, (lfs_soff_t)off, LFS_SEEK_SET) >= 0) {
    lfs_ssize_t r = lfs_file_read(lfs, &f, buf, n);
    rc = (r < 0) ? -3 : (int)r;
  }
  lfs_file_close(lfs, &f);
  return rc;
}

// First offset >= start where `needle` (nlen <= 64) occurs, or -1.  Scans in
// 4 KB chunks with a (nlen-1) overlap; bounded by the file size.
extern "C" int sentai_sysfs_find(const char* path, const uint8_t* needle, uint32_t nlen, uint32_t start) {
  if (nlen == 0 || nlen > 64) return -4;
  lfs_t* lfs = coralmicro::Lfs();
  if (!lfs) return -1;
  lfs_file_t f;
  if (lfs_file_open(lfs, &f, path, LFS_O_RDONLY) < 0) return -2;
  lfs_soff_t size = lfs_file_size(lfs, &f);
  int found = -1;
  uint32_t pos = start;
  while (size > 0 && pos + nlen <= (uint32_t)size) {
    if (lfs_file_seek(lfs, &f, (lfs_soff_t)pos, LFS_SEEK_SET) < 0) break;
    lfs_ssize_t r = lfs_file_read(lfs, &f, g_sysfs_scan_buf, sizeof(g_sysfs_scan_buf));
    if (r < (lfs_ssize_t)nlen) break;
    for (uint32_t i = 0; i + nlen <= (uint32_t)r; ++i) {
      if (g_sysfs_scan_buf[i] == needle[0] && memcmp(g_sysfs_scan_buf + i, needle, nlen) == 0) {
        found = (int)(pos + i);
        break;
      }
    }
    if (found >= 0) break;
    pos += 4096;
  }
  lfs_file_close(lfs, &f);
  return found;
}

// ───────────────────────────────────────────────────────────────────
// EXP-s245 iter2 (TD-S10-A10) — pin-routing probe.
//
// Question: is Gpio::kCameraTrigger (GPIO8_IO27, pad GPIO_EMC_B2_17)
// physically routed to anything on the SentAI board?  The name is
// inherited from upstream coralmicro (single-camera Dev Board Micro)
// and NO code in this firmware ever drives it — see the audit in
// experiments/s245_camera_trigger_hw_probe/README.md.
//
// Method — weak-pull flip test.  Configure the pad as an input and
// read it under the internal pull-up, then under the internal
// pull-down.  A pad with nothing on it follows whichever pull is
// applied (1 then 0).  A pad tied to a rail, or driven by another
// device, ignores the ~50 kΩ internal pull and reads the same both
// times.
//
// KNOWN LIMITATION (stated up front so the result is not overread):
// a high-impedance INPUT on the far end — which is exactly what an
// OV5640 FREX trigger input would be — also follows the internal
// pull.  So "follows the pulls" means FLOATING-OR-HIGH-Z-LOAD and
// canNOT by itself prove the trace is absent.  Only the TIED/DRIVEN
// outcome is conclusive.  A conclusive positive needs the functional
// test (enable the sensor FREX pad, toggle, observe the sensor).
//
// Methodology control: the same measurement is run on
// Gpio::kEdgeTpuPgood (GPIO8_IO26, pad GPIO_EMC_B2_16) — the
// physically ADJACENT pad in the same bank, known to be routed to the
// EdgeTPU power-good signal.  If the control reads as driven while
// the pin under test follows the pulls, the method is working and the
// difference is real rather than an artefact of the test itself.
//
// SDRAM safety: GPIO_EMC_B2_17's alternate function is SEMC_DM03,
// data mask 3 of a 32-bit SDRAM port.  This board runs the SDRAM at
// kSEMC_PortSize16Bit (board_hardware.c:76), so DM03 is unused and
// re-muxing the pad cannot disturb memory.  We verify that claim
// rather than trusting it: a pattern is written to an SDRAM buffer
// before the probe and checked after.
//
// Restores the boot pad configuration (output, logic 0) on every exit
// path.
//
// out[] layout, 5 entries per pin, pin 0 = kCameraTrigger (under
// test), pin 1 = kEdgeTpuPgood (control):
//   [0] read as plain input, no pull
//   [1] read with internal pull-up
//   [2] read with internal pull-down
//   [3] cycles for the pad to reach logic 1 after being driven low
//       and released to the pull-up (capacitance hint; -1 = never
//       reached within the bound)
//   [4] 1 if the pin followed both pulls (floating-or-high-Z),
//       0 if it ignored them (tied/driven)
// out[10] = SDRAM integrity, 0 = pattern intact.
// Returns the number of entries written, or negative on error.
// ───────────────────────────────────────────────────────────────────
// park_input (EXP-s245 iter3): when non-zero, kCameraTrigger is left
// configured as an INPUT with a pull-down instead of being restored to
// its boot state (output driving 0).
//
// This exists for the strobe-reversal test.  iter3 makes the OV5640
// drive its STROBE pad and re-runs this probe: if GPIO8_IO27 stops
// following the internal pulls, the pad IS routed to the sensor.  But
// an MCU output driving 0 against a sensor output driving 1 is a short
// through both drivers — so the pin MUST be parked as an input for the
// whole window in which any sensor output pad is enabled.
extern "C" int sentai_pin_probe_cam_trigger(int32_t* out, int n,
                                            int park_input) {
  if (!out || n < 11) return -1;
  for (int i = 0; i < n; ++i) out[i] = -1;

  // SDRAM canary.  Region rationale (section-decision): this must live
  // in SDRAM — it is checking SDRAM — but it deliberately does NOT go
  // in .sdram_bss.  Adding a static buffer there shifts the FileX /
  // LevelX state and silently breaks NAND I/O (see the warning above
  // g_slot_arena and project_filex_layout_fragility.md).  malloc from
  // m_heap is the sanctioned alternative and is SDRAM-backed:
  // m_heap ORIGIN = 0x80000000 in MIMXRT1176xxxxx_cm7_ram_mp.ld.
  // Cold path, freed on every exit, so it costs nothing when unused.
  //
  // Scope honesty: this samples 1 KB of a 64 MB SDRAM — a sanity check
  // that the pad re-mux did not disturb memory, not a proof that no
  // byte anywhere moved.
  const int kCanaryWords = 256;
  uint32_t* canary = (uint32_t*)malloc(kCanaryWords * sizeof(uint32_t));
  if (!canary) return -2;
  if (((uintptr_t)canary >> 24) != 0x80u) {   // must be SDRAM to be meaningful
    free(canary);
    return -3;
  }
  for (int i = 0; i < kCanaryWords; ++i) canary[i] = 0xA5A50000u + (uint32_t)i;
  __DSB();

  const coralmicro::Gpio pins[2] = { coralmicro::Gpio::kCameraTrigger,
                                     coralmicro::Gpio::kEdgeTpuPgood };

  for (int p = 0; p < 2; ++p) {
    const coralmicro::Gpio g = pins[p];
    int32_t* o = &out[p * 5];

    // Settle time for a ~50 kΩ internal pull against pad + trace
    // capacitance.  1 tick (1 ms) is ~1000× the RC of even a long
    // board trace, so the reading is the steady state, not a
    // transient.
    coralmicro::GpioSetMode(g, coralmicro::GpioMode::kInput);
    vTaskDelay(pdMS_TO_TICKS(2));
    o[0] = coralmicro::GpioGet(g) ? 1 : 0;

    coralmicro::GpioSetMode(g, coralmicro::GpioMode::kInputPullUp);
    vTaskDelay(pdMS_TO_TICKS(2));
    o[1] = coralmicro::GpioGet(g) ? 1 : 0;

    coralmicro::GpioSetMode(g, coralmicro::GpioMode::kInputPullDown);
    vTaskDelay(pdMS_TO_TICKS(2));
    o[2] = coralmicro::GpioGet(g) ? 1 : 0;

    // Followed both pulls → floating or a high-Z load on the far end.
    o[4] = (o[1] == 1 && o[2] == 0) ? 1 : 0;

    // Capacitance hint: drive the pad low, release it to the internal
    // pull-up, and count DWT cycles until it reads high.  More
    // capacitance (a real trace with a device pin on the end) charges
    // more slowly, so this separates a bare pad from a routed one.
    //
    // DRIVE SAFETY: only run this when the pull test just showed the
    // pad follows the internal pulls.  If anything on the board were
    // actively driving the net, turning our pad into an output would
    // put two push-pull drivers in contention — a direct short
    // through both.  kEdgeTpuPgood is the TPU PMIC's power-good
    // OUTPUT, so the control pin must never be driven; the gate below
    // excludes it for free whenever the PMIC is holding the line.
    o[3] = -1;
    if (o[4] == 1) {
      coralmicro::GpioSetMode(g, coralmicro::GpioMode::kOutput);
      coralmicro::GpioSet(g, false);
      vTaskDelay(pdMS_TO_TICKS(2));
      // Bounded loop (NASA §2): 8e6 cycles ≈ 10 ms at 800 MHz, far
      // beyond any RC on this board.
      const uint32_t kMaxCycles = 8000000u;
      const uint32_t t0 = DWT->CYCCNT;
      coralmicro::GpioSetMode(g, coralmicro::GpioMode::kInputPullUp);
      int32_t measured = -1;
      for (;;) {
        const uint32_t dt = DWT->CYCCNT - t0;
        if (coralmicro::GpioGet(g)) { measured = (int32_t)dt; break; }
        if (dt > kMaxCycles) break;         // never reached 1
      }
      o[3] = measured;
    }

    // Restore.  kEdgeTpuPgood boots as an input and must stay one — it
    // is the TPU PMIC's output and we must never drive it.
    // kCameraTrigger boots as an output driving 0, unless the caller
    // asked for it to be parked as a safe high-impedance input.
    if (g == coralmicro::Gpio::kEdgeTpuPgood) {
      coralmicro::GpioSetMode(g, coralmicro::GpioMode::kInput);
    } else if (park_input) {
      coralmicro::GpioSetMode(g, coralmicro::GpioMode::kInputPullDown);
    } else {
      coralmicro::GpioSetMode(g, coralmicro::GpioMode::kOutput);
      coralmicro::GpioSet(g, false);
    }
  }

  int bad = 0;
  for (int i = 0; i < kCanaryWords; ++i) {
    if (canary[i] != 0xA5A50000u + (uint32_t)i) bad++;
  }
  free(canary);
  out[10] = bad;
  return 11;
}
// [end-sphinx-snippet:detect-image]
