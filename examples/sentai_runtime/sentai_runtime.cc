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
#include <unistd.h>
#include "build_version.h"
#include "libs/base/watchdog.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_soc_src.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_wdog.h"

#include "libs/base/console_m7.h"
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

// =============================================================================
// Boot Logging System
// =============================================================================
// Captures ALL printf/driver output to /log/boot.log until REPL starts.
// On boot: /log/boot.log → /log/boot_old.log, then fresh boot.log created.
// Uses a RAM buffer that's flushed periodically and at REPL start.

// Defined in the camera section below (global scope); the watchdog task in
// the anonymous namespace reads it for the CAM_STALL crash-log line.
extern volatile int g_cam_current_id;
extern volatile uint32_t g_cam_ratio_packed;   // defined in the camera section (file scope)
extern volatile uint32_t g_cam_csi_queue_faults, g_cam_csi_queue_fault_kind;  // libs/camera/camera_support.c (SDK patch 0005)
extern volatile uint32_t g_cam_flog_head;                                     // libs/camera/camera_support.c (FB-done log)
extern volatile uint32_t g_cam_ratio_unit;                                    // libs/camera/camera_support.c (1 = per frame, 2 = FB2 pairs)

namespace {

// Boot log state.  Refactored 2026-04-29:
//   1. raw lfs_file_open/write/close → FxUserAppendFile (FileX migration
//      had broken the path because LfsUser() returns nullptr).
//   2. SDRAM .sdram_bss → SDRAM .sdram_boot_log NOLOAD.  The buffer is
//      now preserved across warm-reset / WDOG / hard-fault.  A header
//      carries magic + ~magic + length so the NEXT boot can detect
//      a valid pre-crash trace and flush it to /log/boot_prev.log
//      before starting a fresh trace.  Cleared only by POR.
//
// Layout of g_boot_log_persist (in .sdram_boot_log NOLOAD):
//   [magic:u32][check:u32][len:u32][reserved:u32][bytes:16K-16]
//
// magic == kBootLogMagic AND check == ~magic ⇒ buffer holds a valid
// pre-crash trace of `len` bytes that we should rescue on this boot.
static constexpr uint32_t kBootLogMagic = 0xB00710B0UL;     /* 'BOOT LOG' marker */
static constexpr size_t   kBootLogTotalSize = 16 * 1024;
static constexpr size_t   kBootLogHdrSize   = 16;
static constexpr size_t   kBootLogBufSize   = kBootLogTotalSize - kBootLogHdrSize;
struct BootLogPersist {
    volatile uint32_t magic;
    volatile uint32_t check;
    volatile uint32_t len;
    volatile uint32_t _rsvd;
    char              buf[kBootLogBufSize];
};
__attribute__((aligned(32), section(".sdram_boot_log"))) __attribute__((used))
static volatile BootLogPersist g_boot_log_persist;

static inline void boot_log_cache_clean_range(size_t payload_off, size_t len) {
#if (__CORTEX_M == 7)
    // Clean header cache line (magic/check/len) + newly written payload lines.
    DCACHE_CleanByRange(reinterpret_cast<uint32_t>(&g_boot_log_persist), 32u);
    if (len > 0) {
        uintptr_t base = reinterpret_cast<uintptr_t>(g_boot_log_persist.buf + payload_off);
        uintptr_t start = base & ~31u;
        uintptr_t end = (base + len + 31u) & ~31u;
        DCACHE_CleanByRange(static_cast<uint32_t>(start),
                            static_cast<uint32_t>(end - start));
    }
#else
    (void)payload_off; (void)len;
#endif
}

// Crash-text slot (2026-10-31, audit base-M1 / §14 review MAJOR 1).  The
// fault handlers write their decoded record here, NOT into the live boot
// log: after boot_log_stop() the live buffer is re-used from offset 0 by
// the next boot's printf before boot_log_fs_init() can rescue it, which
// overwrote the record.  This slot is separate NOLOAD storage, snapshotted
// by boot_log_init() before the first printf of the new boot, and
// written to /log/crash_prev.txt (+ echoed to the console) once the card
// is mounted.
//
// Placement: DTCM (.noinit.$crash_text, linker puts it above the stack at
// the top of m_data), NOT SDRAM.  SDRAM needs refresh: on a board that
// returns to the ROM serial downloader after a reset (BOOT_MODE straps,
// EXP-s248) the seconds until flashtool reloads the image decay the SDRAM
// slot (measured build 1645: record lost).  DTCM holds without refresh
// through the warm reset, the ROM and the elf_loader (whose own DTCM use
// ends at 0x2000A5B0).  Cleared only by POR.
static constexpr uint32_t kCrashTextMagic = 0xC5A5E7E0UL;
static constexpr size_t   kCrashTextSize  = 1008;
struct CrashTextPersist {
    volatile uint32_t magic;
    volatile uint32_t check;      // ~magic
    volatile uint32_t len;        // bytes valid in text[]
    volatile uint32_t truncated;  // 1 = record did not fit
    char              text[kCrashTextSize];
};
__attribute__((section(".noinit.$crash_text"))) __attribute__((used))
static volatile CrashTextPersist g_crash_text_persist;
// Snapshot taken by boot_log_init (before any printf of this boot).
__attribute__((section(".sdram_bss")))
static char     s_prev_crash_text[kCrashTextSize];
static uint32_t s_prev_crash_len = 0;
static uint32_t s_prev_crash_truncated = 0;
// Separate rescue buffer for the previous boot's .sdram_boot_log payload
// (SYS-H1): copied in boot_log_init() BEFORE resetting g_boot_log_persist.len
// so this boot's early printf output never overwrites /log/boot_prev.log.
__attribute__((section(".sdram_bss")))
static char     s_prev_boot_log_buf[kBootLogBufSize];
// Captured at real_main entry — IF the previous boot crashed mid-log,
// these hold the magic + payload length we observed before zeroing
// the header for the current boot's writes.  flushed to
// /log/boot_prev.log by boot_log_fs_init when the FileX volume mounts.
static uint32_t g_prev_boot_log_magic_at_entry = 0;
static uint32_t g_prev_boot_log_len = 0;
static volatile bool g_boot_log_active = false;
static volatile bool g_boot_log_fs_ready = false;
// Guards boot_log_flush_to_file() against concurrent flush from multiple tasks.
// Uses GCC atomic test-and-set (lock-free, no RTOS dependency).
static volatile uint32_t g_boot_log_flush_busy = 0;

// Forward declare - flush buffer to file
static void boot_log_flush_to_file();

// Initialize boot logging.  Called EARLY in app_main, BEFORE FileX is
// mounted.  Snapshots the pre-existing SDRAM header (which may carry a
// valid trace from a previous boot that crashed) so boot_log_fs_init
// can rescue it later, then resets the live buffer for this boot.
static void boot_log_init() {
    // Snapshot the previous boot's residual header BEFORE we clobber it.
    g_prev_boot_log_magic_at_entry = g_boot_log_persist.magic;
    uint32_t prev_check = g_boot_log_persist.check;
    uint32_t prev_len   = g_boot_log_persist.len;
    if (g_prev_boot_log_magic_at_entry == kBootLogMagic &&
        prev_check == ~kBootLogMagic &&
        prev_len > 0 && prev_len <= kBootLogBufSize) {
        g_prev_boot_log_len = prev_len;
        // Copy previous boot's log into the separate rescue buffer BEFORE
        // resetting g_boot_log_persist.len = 0 for this boot (SYS-H1).
        for (uint32_t i = 0; i < prev_len; i++) {
            s_prev_boot_log_buf[i] = g_boot_log_persist.buf[i];
        }
    } else {
        g_prev_boot_log_len = 0;
    }

    // Rescue the previous boot's crash-text record (fault handler output)
    // before anything else can touch SDRAM state.  Cleared right away so
    // a clean boot after the rescue shows nothing stale.
    s_prev_crash_len = 0;
    s_prev_crash_truncated = 0;
    if (g_crash_text_persist.magic == kCrashTextMagic &&
        g_crash_text_persist.check == ~kCrashTextMagic &&
        g_crash_text_persist.len > 0 &&
        g_crash_text_persist.len <= kCrashTextSize) {
        s_prev_crash_len = g_crash_text_persist.len;
        s_prev_crash_truncated = g_crash_text_persist.truncated;
        for (uint32_t i = 0; i < s_prev_crash_len; i++) {
            s_prev_crash_text[i] = g_crash_text_persist.text[i];
        }
    }
    g_crash_text_persist.magic = 0;
    g_crash_text_persist.check = 0;
    g_crash_text_persist.len   = 0;
    g_crash_text_persist.truncated = 0;

    // Reset header for THIS boot's trace.  Magic remains valid only
    // while we're actively logging — boot_log_stop() also keeps it set
    // so a crash AFTER REPL came up still surfaces the boot.log on the
    // next boot.
    g_boot_log_persist.magic = kBootLogMagic;
    g_boot_log_persist.check = ~kBootLogMagic;
    g_boot_log_persist.len   = 0;
    g_boot_log_persist._rsvd = 0;
    boot_log_cache_clean_range(0, 0);
    g_boot_log_active = true;
    g_boot_log_fs_ready = false;
}

// Called after FileX user volume is mounted to set up the boot.log
// rotation (boot.log -> boot_old.log) and stream subsequent printf bytes
// to FAT via FxUserAppendFile in boot_log_flush_to_file.
//
// Phase 2 of crash-survivable logging (2026-04-29): if the SDRAM
// .sdram_boot_log header indicated a valid pre-crash trace (`g_prev_boot_log_len`
// captured at boot_log_init time), rescue it to /log/boot_prev.log
// here BEFORE starting any normal rotation.  This recovers boot
// traces from firmware that crashed before reaching FxUserInit.
static void boot_log_fs_init() {
    if (!g_boot_log_active) return;
    if (!FxUserIsMounted()) return;

    // Create /log directory if it doesn't exist
    FxUserMakeDirs("/log");

    // Rescue any pre-crash trace from the previous boot's rescue snapshot
    // captured in boot_log_init() before this boot started logging (SYS-H1).
    if (g_prev_boot_log_len > 0 &&
        g_prev_boot_log_len <= kBootLogBufSize) {
        FxUserRemove("/log/boot_prev.log");   // best-effort discard older
        FxUserWriteFile("/log/boot_prev.log",
                        (const uint8_t*)s_prev_boot_log_buf,
                        g_prev_boot_log_len);
    }

    // Crash-text record from the previous boot (HardFault / stack overflow
    // / malloc-failed handler output, see sentai_fault.cc).  Written to
    // its own file and echoed to the console so it is visible on the
    // first REPL screen after a crash.
    if (s_prev_crash_len > 0) {
        FxUserWriteFile("/log/crash_prev.txt",
                        (const uint8_t*)s_prev_crash_text, s_prev_crash_len);
        if (s_prev_crash_truncated) {
            static const char trunc[] = "[record truncated]\r\n";
            FxUserAppendFile("/log/crash_prev.txt", (const uint8_t*)trunc,
                             sizeof(trunc) - 1);
        }
        printf("[boot] previous crash record (/log/crash_prev.txt):\r\n%.*s\r\n",
               (int)s_prev_crash_len, s_prev_crash_text);
    }

    // Rotate boot.log -> boot_old.log if a previous boot left one behind.
    if (FxUserFileExists("/log/boot.log")) {
        // Best-effort: ignore errors on the rename target (might not exist).
        FxUserRemove("/log/boot_old.log");
        FxUserRename("/log/boot.log", "/log/boot_old.log");
    }

    // Truncate any pre-existing /log/boot.log so this boot starts at offset 0.
    // FxUserAppendFile auto-creates the file on first append, so we just
    // remove a stale one if present.
    if (FxUserFileExists("/log/boot.log")) {
        FxUserRemove("/log/boot.log");
    }

    g_boot_log_fs_ready = true;
    boot_log_flush_to_file();   // drain whatever's accumulated pre-FS-up
}

// Flush RAM buffer to file.
// Re-entrant-safe: if another task/call is already flushing, returns immediately
// (data is still in the RAM buffer and will be picked up on the next flush).
// Must only be called from task context (not ISR) — enforced by callers.
static void boot_log_flush_to_file() {
    if (!g_boot_log_fs_ready) return;
    if (g_boot_log_persist.len == 0) return;

    // Acquire flush lock — non-blocking (return if another flush is in progress)
    if (__sync_lock_test_and_set(&g_boot_log_flush_busy, 1u) != 0u) return;

    // Snapshot the current byte count inside a critical section so we
    // don't race with boot_log_write() appending new bytes.
    taskENTER_CRITICAL();
    size_t count = g_boot_log_persist.len;
    taskEXIT_CRITICAL();

    if (count > 0) {
        // FxUserAppendFile is internally serialized via the FileX mutex;
        // no need to hold sentai_fs_lock() too.  Failure (NAND error,
        // OOM) returns 0 — we drop the chunk and keep going.  Cast
        // away `volatile` to feed FxUserAppendFile's plain pointer;
        // the buffer doesn't change during the call because we hold
        // the flush lock and ENTER_CRITICAL'd around the count read.
        FxUserAppendFile("/log/boot.log",
                         (const uint8_t*)(const char*)g_boot_log_persist.buf,
                         count);

        // Reset only the bytes we already wrote; bytes appended during the
        // write remain at the front of the buffer for the next flush.
        taskENTER_CRITICAL();
        if (g_boot_log_persist.len >= count) {
            size_t remaining = g_boot_log_persist.len - count;
            if (remaining > 0)
                memmove((void*)g_boot_log_persist.buf,
                        (const void*)(g_boot_log_persist.buf + count),
                        remaining);
            g_boot_log_persist.len = remaining;
        } else {
            g_boot_log_persist.len = 0;
        }
        taskEXIT_CRITICAL();
    }

    __sync_lock_release(&g_boot_log_flush_busy);
}

// Add data to boot log (from _write override)
// Called from any context (task, ISR) via printf -> _write.
// Uses critical section to protect shared buffer from concurrent access.
static void boot_log_write(const char* data, size_t len) {
    if (!g_boot_log_active) return;

    UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();

    // Add to SDRAM persistent buffer (.sdram_boot_log NOLOAD).
    size_t pos = g_boot_log_persist.len;
    size_t space = (pos < kBootLogBufSize) ? (kBootLogBufSize - pos) : 0;
    size_t to_copy = (len < space) ? len : space;
    if (to_copy > 0) {
        memcpy((void*)(g_boot_log_persist.buf + pos), data, to_copy);
        g_boot_log_persist.len = pos + to_copy;
        boot_log_cache_clean_range(pos, to_copy);
    }

    // If buffer is getting full and FS ready, flush.
    // NOTE: flush does LFS I/O which is slow — only in non-ISR context.
    bool need_flush = g_boot_log_fs_ready &&
                      g_boot_log_persist.len > kBootLogBufSize - 512;

    taskEXIT_CRITICAL_FROM_ISR(saved);

    if (need_flush && xPortIsInsideInterrupt() == pdFALSE) {
        boot_log_flush_to_file();
    }
}

// Stop boot logging (called when REPL starts)
void boot_log_stop() {
    if (!g_boot_log_active) return;

    g_boot_log_active = false;

    // Final flush — append-based, no file handle to close.  Refactored
    // 2026-04-29 to use FxUserAppendFile (was lfs_file_close on
    // LfsUser() which returns nullptr post-FileX migration).  After
    // the final append, force a FAT sync so the boot.log row is
    // durable on NAND — Phase 3.2 dropped the per-call sync from
    // FxUserAppendFile for steady-state perf, so callers at
    // checkpoints (REPL-up, planned reset) MUST explicitly sync.
    if (g_boot_log_fs_ready) {
        boot_log_flush_to_file();
        FxUserSync();
    }

    // Invalidate the SDRAM crash-survivable header now that the boot
    // trace is durable on /log/boot.log.  A subsequent crash that
    // happens AFTER REPL-up no longer needs to be rescued from SDRAM
    // — boot.log already has its bytes — and we don't want a stale
    // (now-empty) buffer to be re-flushed as boot_prev.log on the
    // next boot.
    g_boot_log_persist.magic = 0;
    g_boot_log_persist.check = 0;
    g_boot_log_persist.len   = 0;
    boot_log_cache_clean_range(0, 0);
}

// =============================================================================
// Crash/Hang Logging System + Hardware Watchdog
// =============================================================================
// Saves crash/hang info to /log/crash_NNN.log for post-mortem analysis.
// Keeps multiple crash logs (kCrashLogMaxFiles) with automatic rotation.
// Hardware watchdog (WDOG1, 30 s) is kicked unconditionally by
// CombinedWatchdogTask every 5 s; it only fires if that task itself stops
// running (scheduler wedge, hard fault without reset, priority inversion).
// Idle is NOT a fault (changed 2026-10-30): a quiet board stays up and only
// logs a task snapshot every 10 min.

static constexpr size_t kCrashLogMaxSize = 8 * 1024;   // Max size per crash log file
static constexpr int kCrashLogMaxFiles = 10;           // Keep last N crash logs

// Verbose per-frame console prints (frame-grab, PXP/quant timing, NMS summary,
// cam_switch info).  Default 1 for interactive debugging; disable while the
// background detection pipeline is running so the ~200 lines/sec of per-frame
// output cannot saturate the CDC-ACM TX endpoint and stall printf.
static volatile int g_sentai_frame_verbose = 1;

extern "C" int sentai_verbose_get(void) { return g_sentai_frame_verbose; }
extern "C" void sentai_verbose_set(int v) {
    g_sentai_frame_verbose = v ? 1 : 0;
}

// Activity tracking - HTTP and REPL
static volatile uint32_t g_http_last_activity = 0;    // Last HTTP activity tick
static volatile uint32_t g_http_request_count = 0;    // Total HTTP requests
static volatile uint32_t g_http_hang_count = 0;       // Detected hangs
// Network health flag (audit base-M10, 2026-10-31).  Meaning: the USB-NCM
// TX path dropped nothing during the last watchdog interval.  Set true by
// a successful HTTP request, false by an HTTP hang report or by NCM TX
// drops advancing between two kicks; it used to be forced true on every
// kick and therefore carried no information.
static volatile bool g_network_healthy = true;
extern "C" uint32_t sentai_ncm_tx_drops(void);   // libs/base/main_freertos_m7.cc

static volatile uint32_t g_repl_last_activity = 0;    // Last REPL activity tick
static volatile uint32_t g_repl_input_count = 0;      // Total REPL inputs

// Camera liveness (2026-10-31 audit camera-M5).  Observed by the watchdog
// task every kick: while the camera is initialised and streaming the CSI
// ISR must advance g_camera_sensor_frames.  A stall is REPORTED (SERR +
// dmesg + crash log + counter), never acted on -- recovery stays with the
// grab path (SERR_CAM_GRAB_RETRY) and the operator.  Written by the
// watchdog task only; read from MP via sentai.camera.stats().
static volatile uint32_t g_cam_stall_count    = 0;   // stalls seen since boot
static volatile bool     g_cam_stalled        = false;
static volatile uint32_t g_cam_stall_start_ms = 0;
extern "C" int sentai_cam_is_initialized(void);
// Dual-camera phase monitor (EXP-s251, proposal D): defined in the camera
// section below; the watchdog samples it once per kick while alternating.
extern "C" int sentai_cam_phase_from_log(int32_t* phi_us, uint32_t* T_us);
extern "C" void sentai_cam_phase_monitor_note(int32_t phi_us);

// Hardware watchdog control
static volatile bool g_hw_watchdog_enabled = false;
static volatile bool g_force_reset_pending = false;

// Handle for the normal-mode watchdog task (saved so it can be monitored).
static TaskHandle_t s_wdog_task_handle = nullptr;

// Anti-brick recovery mode flag (set when boot_attempts >= 3)
static volatile bool s_in_recovery_mode = false;

// Current crash log number (persisted across rotations)
static int g_crash_log_num = -1;  // -1 = not initialized

// Helper for FxUserListDir: track max NNN in crash_NNN.log filenames.
struct CrashLogScan {
    int max_num;
};
static int crash_log_scan_cb(const FxDirEntry* e, void* user) {
    CrashLogScan* s = (CrashLogScan*)user;
    // Look for crash_NNN.log (13 chars: crash_NNN.log).  e->is_dir==0 = file.
    if (!e->is_dir && strncmp(e->name, "crash_", 6) == 0 &&
        strlen(e->name) == 13) {
        int num = atoi(e->name + 6);
        if (num > s->max_num) s->max_num = num;
    }
    return 0;  // continue
}

// Find highest existing crash log number and set g_crash_log_num.
// Refactored 2026-04-29 from raw lfs_dir_open/read/close to FxUserListDir.
static void crash_log_init(void) {
    if (g_crash_log_num >= 0) return;  // Already initialized
    if (!FxUserIsMounted()) { g_crash_log_num = 0; return; }

    CrashLogScan s = { -1 };
    int n = FxUserListDir("/log", crash_log_scan_cb, &s);
    if (n < 0) { g_crash_log_num = 0; return; }
    g_crash_log_num = (s.max_num >= 0) ? s.max_num : 0;
}

// Get current crash log path, rotate if needed.
static void crash_log_get_path(char* path, size_t path_len) {
    crash_log_init();

    snprintf(path, path_len, "/log/crash_%03d.log", g_crash_log_num);

    FxStat st;
    if (FxUserStat(path, &st) == 1 && st.exists && !st.is_dir) {
        if (st.size > kCrashLogMaxSize - 640) {
            // Rotate to next file
            g_crash_log_num++;
            snprintf(path, path_len, "/log/crash_%03d.log", g_crash_log_num);

            // Delete oldest if we have too many
            if (g_crash_log_num >= kCrashLogMaxFiles) {
                char old_path[32];
                snprintf(old_path, sizeof(old_path), "/log/crash_%03d.log",
                         g_crash_log_num - kCrashLogMaxFiles);
                FxUserRemove(old_path);
            }
        }
    }
}

// sentai_fs_lock/unlock are defined in sentai_fs_task.cc — kept for callers
// outside crash-log path.  FxUserAppendFile is internally serialized so
// we no longer need the explicit lock here.

// Append a compact FreeRTOS task dump to the current crash log.
// Useful on watchdog warnings to see which task is blocked and on what.
// Format: one line per task: name | state | prio | hwm(bytes)
static void crash_log_task_dump(const char* why) {
    if (!FxUserIsMounted()) return;

    FxUserMakeDirs("/log");

    constexpr UBaseType_t kMaxTasks = 32;
    TaskStatus_t tasks[kMaxTasks];
    UBaseType_t n = uxTaskGetSystemState(tasks, kMaxTasks, nullptr);

    uint32_t up = xTaskGetTickCount() * portTICK_PERIOD_MS;
    char hdr[160];
    int hl = snprintf(hdr, sizeof(hdr),
        "  TASK_DUMP (%s, t=%lums, n=%u):\r\n",
        why ? why : "?", (unsigned long)up, (unsigned)n);

    char path[32];
    crash_log_get_path(path, sizeof(path));

    if (hl > 0) {
        FxUserAppendFile(path, (const uint8_t*)hdr, (size_t)hl);
    }
    static const char* state_names[] = {"Run","Rdy","Blk","Sus","Del","Inv"};
    for (UBaseType_t i = 0; i < n; i++) {
        const char* sn = (tasks[i].eCurrentState < 6)
            ? state_names[tasks[i].eCurrentState] : "?";
        char line[128];
        int ll = snprintf(line, sizeof(line),
            "    %-18s %s prio=%lu hwm=%lu\r\n",
            tasks[i].pcTaskName, sn,
            (unsigned long)tasks[i].uxCurrentPriority,
            (unsigned long)(tasks[i].usStackHighWaterMark * sizeof(StackType_t)));
        if (ll > 0) {
            FxUserAppendFile(path, (const uint8_t*)line, (size_t)ll);
        }
    }
}

// Write crash entry to /log/crash_NNN.log
static void crash_log_write(const char* event, const char* details) {
    if (!FxUserIsMounted()) return;

    FxUserMakeDirs("/log");

    // Build timestamp (uptime in ms)
    uint32_t uptime_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    uint32_t secs = uptime_ms / 1000;
    uint32_t mins = secs / 60;
    uint32_t hours = mins / 60;

    uint32_t http_idle = uptime_ms - g_http_last_activity;
    uint32_t repl_idle = uptime_ms - g_repl_last_activity;

    // Format entry with both HTTP and REPL status
    char entry[640];
    int len = snprintf(entry, sizeof(entry),
        "[%02lu:%02lu:%02lu.%03lu] %s: %s\r\n"
        "  HTTP: reqs=%lu hangs=%lu idle=%lums\r\n"
        "  REPL: inputs=%lu idle=%lums\r\n"
        "  Network=%d FreeHeap=%lu\r\n\r\n",
        hours, mins % 60, secs % 60, uptime_ms % 1000,
        event, details ? details : "",
        (unsigned long)g_http_request_count,
        (unsigned long)g_http_hang_count,
        (unsigned long)http_idle,
        (unsigned long)g_repl_input_count,
        (unsigned long)repl_idle,
        g_network_healthy ? 1 : 0,
        (unsigned long)xPortGetFreeHeapSize());

    char path[32];
    crash_log_get_path(path, sizeof(path));

    if (len > 0) {
        FxUserAppendFile(path, (const uint8_t*)entry, (size_t)len);
    }
}

// Called from HTTP handler on each request
extern "C" void sentai_http_activity(void) {
    g_http_last_activity = xTaskGetTickCount() * portTICK_PERIOD_MS;
    g_http_request_count++;
    g_network_healthy = true;
}

// Called from REPL when user types input
extern "C" void sentai_repl_activity(void) {
    g_repl_last_activity = xTaskGetTickCount() * portTICK_PERIOD_MS;
    g_repl_input_count++;
}

// Called when HTTP hang is detected
extern "C" void sentai_http_hang_detected(const char* details) {
    g_http_hang_count++;
    g_network_healthy = false;
    crash_log_write("HTTP_HANG", details);
}

// Called on any crash/error condition
extern "C" void sentai_crash_log(const char* event, const char* details) {
    crash_log_write(event, details);
}

// Returns the path of the most recent crash log file, or "" if none.
// Safe to call from any task context.  Refactored 2026-04-29 from raw
// lfs_dir_open/read/close to FxUserListDir.
extern "C" void sentai_get_last_crash_log_path(char* out, size_t out_len) {
    if (!out || out_len == 0) return;
    out[0] = '\0';
    if (!FxUserIsMounted()) return;

    CrashLogScan s = { -1 };
    int n = FxUserListDir("/log", crash_log_scan_cb, &s);
    if (n < 0) return;
    if (s.max_num >= 0) {
        snprintf(out, out_len, "/log/crash_%03d.log", s.max_num);
    }
}

// ===================== Anti-Brick C-API (called from modsentai_sys.c) =====================

extern "C" bool sentai_is_recovery_mode(void) {
    return s_in_recovery_mode;
}

extern "C" uint32_t sentai_get_boot_attempts(void) {
    return SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister1);
}

// Planned power-off or reset: stop Flight Recorder worker (draining queues),
// flush boot log to the card, then cleanly dismount (media closed, FAT32
// clean-shutdown bit set) so the next mount skips the FAT recount.  The card
// is unusable afterwards.
extern "C" void sentai_fs_prepare_poweroff(void) {
    (void)sentai_fr_task_stop();
    if (g_boot_log_fs_ready) boot_log_flush_to_file();
    g_boot_log_fs_ready = false;
    if (FxUserIsMounted()) (void)FxUserUnmountClean();
}

extern "C" void sentai_sys_do_reset(void) {
    extern void sentai_safe_boot_clear(void);
    sentai_safe_boot_clear();
    crash_log_write("SYS_RESET", "User-requested software reset from REPL");
    // FxUserAppendFile does NOT auto-flush (Phase 3.2 perf trade-off);
    // we MUST FxUserSync() before reset or the FAT table never lands on
    // NAND and the crash log row is lost.  Same applies to boot_log
    // entries written this boot.
    sentai_fs_prepare_poweroff();
    // Clean D-cache on persistent NOLOAD SDRAM logs before warm reset (FS-H1).
    sentai_storage_log_cache_clean();
#if (__CORTEX_M == 7)
    DCACHE_CleanByRange(reinterpret_cast<uint32_t>(&g_boot_log_persist),
                        sizeof(g_boot_log_persist));
#endif
    vTaskDelay(pdMS_TO_TICKS(50));
    NVIC_SystemReset();
}

// Getter functions for REPL access
extern "C" uint32_t sentai_get_http_requests(void) {
    return g_http_request_count;
}
extern "C" uint32_t sentai_get_http_hangs(void) {
    return g_http_hang_count;
}
extern "C" int sentai_get_network_healthy(void) {
    return g_network_healthy ? 1 : 0;
}
extern "C" uint32_t sentai_get_repl_inputs(void) {
    return g_repl_input_count;
}

// Combined watchdog task - monitors BOTH HTTP and REPL activity
// Uses HARDWARE WATCHDOG (WDOG1) which resets CPU even if scheduler is blocked!
// Strategy:
// - WDOG1 timeout = 30s (hardware, independent of CPU)
// - Task kicks WDOG1 every 5s IF system is healthy
// - If task doesn't run (CPU blocked) -> WDOG1 resets automatically
// - If this task cannot run (scheduler hung) -> we don't kick -> WDOG1 resets
// - Idle (no REPL/HTTP traffic) is NOT treated as a hang (2026-10-30)
static void CombinedWatchdogTask(void* param) {
    (void)param;
    
    // === Hardware Watchdog Configuration ===
    // Timeout = 30 seconds, kick every 5 seconds
    // WDOG1 runs on 32kHz clock, independent of CPU
    constexpr uint32_t kWdogTimeoutSec = 30;
    constexpr uint32_t kKickIntervalMs = 5000;    // Kick every 5 seconds
    constexpr uint32_t kWarningThresholdMs = 60000; // 60 seconds = start warning (still kicks)
    constexpr uint32_t kDeadThresholdMs = 120000;   // 120 seconds = "long idle" diagnostics tier (still kicks; see below)
    
    // Initialize WDOG1 directly (not using coralmicro API which uses timers)
    wdog_config_t wdog_config;
    WDOG_GetDefaultConfig(&wdog_config);
    wdog_config.timeoutValue = (kWdogTimeoutSec * 2) - 1;  // Register value = (timeout_s * 2) - 1
    wdog_config.enableWdog = true;
    wdog_config.workMode.enableWait = false;   // WDW=0: keep WDOG1 counting during WFI/WAIT (SYS-C3)
    wdog_config.workMode.enableStop = false;
    wdog_config.workMode.enableDebug = false;  // IMPORTANT: Don't stop in debugger
    wdog_config.enableInterrupt = false;       // No interrupt, just reset
    
    // Audit C4: arm/re-arm WDOG1 immediately without a 3 s unwatched startup
    // gap, and refresh right after WDOG_Init (RT1176 RM: writing WCR.WT when
    // WDOG1 is already enabled from elf_loader does not reload the counter
    // until the next service sequence).
    uint32_t boot_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
    g_http_last_activity = boot_time;
    g_repl_last_activity = boot_time;
    
    // Enable hardware watchdog (EXP-s279: -DSENTAI_HW_WDOG=OFF test builds skip it)
#if SENTAI_HW_WDOG
    WDOG_Init(WDOG1, &wdog_config);
    WDOG_Refresh(WDOG1);
    g_hw_watchdog_enabled = true;
#else
    printf("WDOG1 NOT started (SENTAI_HW_WDOG=OFF test build)\r\n");
#endif
    
    // WDG initialized: timeout, kick interval, dead threshold
    SERR_LOG(SERR_WDG_KICK, kWdogTimeoutSec);
    
    uint32_t last_warning_time = 0;
    uint32_t consecutive_kicks = 0;
    
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(kKickIntervalMs));

        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
        sentai_fault_set_uptime(now);  // update crash timestamp hint for fault handler

        // --- Network path health (base-M10) ------------------------------
        // NCM TX drops advancing since the previous kick = unhealthy; a
        // quiet interval restores the flag.  Observed only, logged once per
        // transition so a lossy link leaves a trace in dmesg.
        {
            static uint32_t last_drops = 0;
            uint32_t drops = sentai_ncm_tx_drops();
            bool ok = (drops == last_drops);
            if (ok != g_network_healthy) {
                SERR_LOG(ok ? SERR_WDG_KICK : SERR_WDG_WARN, drops);
            }
            g_network_healthy = ok;
            last_drops = drops;
        }

        // --- Dual-camera phase monitor (EXP-s251 D) ----------------------
        // Only meaningful while the ratio scheduler alternates (both quotas
        // > 0) and only from the FB-done log, which advances while frames
        // are consumed.  Report-only: SERR_CAM_PHASE_DRIFT on an excursion.
        if (sentai_cam_is_initialized()) {
            uint32_t rp = g_cam_ratio_packed;
            static uint32_t last_flog_head = 0;
            uint32_t fh = g_cam_flog_head;
            // The log only advances while frames are consumed; do not re-judge
            // the same 64 entries kick after kick.
            if ((rp >> 16) != 0u && (rp & 0xFFFFu) != 0u && fh != last_flog_head) {
                int32_t phi = 0; uint32_t T = 0;
                if (sentai_cam_phase_from_log(&phi, &T) == 0) {
                    sentai_cam_phase_monitor_note(phi);
                }
            }
            last_flog_head = fh;
        }

        // --- CSI queue-fault observer (SDK patch 0005 / audit F15) --------
        {
            static uint32_t last_qf = 0;
            uint32_t qf = g_cam_csi_queue_faults;
            if (qf != last_qf) {
                last_qf = qf;
                SERR_LOG(SERR_CAM_CSI_QUEUE_FAULT, (g_cam_csi_queue_fault_kind << 16) | (qf & 0xFFFFu));
            }
        }

        // --- Camera liveness (camera-M5) ---------------------------------
        // Two consecutive kicks (10 s) without a new sensor frame while the
        // camera is initialised = stall.  kCamStallKicks=2 so one slow kick
        // (SD sync, USB burst) cannot raise a false alarm.  camera.init(0)
        // ("trigger mode") is not a false-positive source: HandleEnableRequest
        // ignores the mode and always starts the CSI receiver (EXP-s245).
        // The SD write below (crash_log_write) is bounded by the FileX lock
        // timeout and fires once per stall edge, inside the 30 s WDOG window.
        {
            constexpr uint32_t kCamStallKicks = 2;
            static uint32_t last_frames = 0;
            static uint32_t idle_kicks  = 0;
            if (sentai_cam_is_initialized()) {
                uint32_t frames = g_camera_sensor_frames;
                if (frames == last_frames) {
                    if (idle_kicks < 0xFFFFu) idle_kicks++;
                } else {
                    if (g_cam_stalled) {
                        g_cam_stalled = false;
                        uint32_t dur = now - g_cam_stall_start_ms;
                        SERR_LOG(SERR_CAM_STALL_END, dur / 1000u);
                        char buf[64];
                        snprintf(buf, sizeof(buf), "frames resumed after %lus (n=%lu)",
                                 (unsigned long)(dur / 1000u), (unsigned long)frames);
                        crash_log_write("CAM_STALL_END", buf);
                    }
                    idle_kicks = 0;
                }
                last_frames = frames;
                if (idle_kicks >= kCamStallKicks && !g_cam_stalled) {
                    g_cam_stalled = true;
                    g_cam_stall_count++;
                    g_cam_stall_start_ms = now - idle_kicks * kKickIntervalMs;
                    SERR_LOG(SERR_CAM_STALL, frames);
                    char buf[64];
                    snprintf(buf, sizeof(buf), "no sensor frame for %lus (n=%lu, cam=%d)",
                             (unsigned long)(idle_kicks * kKickIntervalMs / 1000u),
                             (unsigned long)frames, (int)g_cam_current_id);
                    crash_log_write("CAM_STALL", buf);
                }
            } else {
                // Camera off: nothing to observe; clear any stall state.
                idle_kicks = 0;
                last_frames = g_camera_sensor_frames;
                g_cam_stalled = false;
            }
        }

        // Idle-driven auto-sync: bound the unflushed-data window so a
        // USB→battery brownout doesn't catch a NAND program in-flight.
        // No-op when nothing's pending or when writes are still hot;
        // costs ~200-500 ms only when actually flushing.  See
        // libs/base/fx_user_fs.cc note_write/FxUserMaybeIdleSync (Pas 2,
        // build #1226+).
        FxUserMaybeIdleSync();

        // === STORAGE MODE: REPL/HTTP are intentionally off, no activity
        // signal is possible.  Keep the hardware watchdog alive (protects
        // against CPU lockup) but skip the dead/warn logic entirely — the
        // user is working with the board as a USB disk and expects no
        // auto-reset until they exit storage mode themselves.
        if (sentai_storage_mode_active()) {
            if (g_hw_watchdog_enabled) WDOG_Refresh(WDOG1);
            consecutive_kicks = 0;
            continue;
        }

        uint32_t http_idle = now - g_http_last_activity;
        uint32_t repl_idle = now - g_repl_last_activity;

        // Find the most recent activity (either HTTP or REPL)
        uint32_t min_idle = (http_idle < repl_idle) ? http_idle : repl_idle;

        // === HEALTHY: At least one interface active recently ===
        if (min_idle < kWarningThresholdMs) {
            // All good - kick the watchdog
            if (g_hw_watchdog_enabled) WDOG_Refresh(WDOG1);
            consecutive_kicks++;
            
            // Log periodic status (every 60 kicks = ~5 minutes)
            if (consecutive_kicks % 60 == 0) {
                SERR_LOG(SERR_WDG_KICK, now / 1000);
            }
            continue;
        }
        
        // (The former 60-120 s "WARNING ZONE" that wrote a WDG_WARN entry
        // plus a task dump to the card every 10 s was removed 2026-10-31:
        // six SD writes per coffee break, no diagnostic value once idle is
        // not a fault.  kDeadThresholdMs is kept only as the tier boundary.)
        (void)kDeadThresholdMs;
        consecutive_kicks = 0;

        // === LONG IDLE (>= kWarningThresholdMs without REPL/HTTP traffic) ===
        // 2026-10-30 hardening: this used to be the "DEAD ZONE" — stop
        // kicking WDOG1 and force a reset.  That reset a perfectly healthy
        // board that simply had no host talking to it (every idle pause
        // on a RAM-loaded image dropped the board to ROM SDP).  Idle is
        // NOT a fault: a hung scheduler is already caught by the hardware
        // (this task stops running -> WDOG1 fires), and a hung MicroPython
        // script is bounded by the ctrl-c monitor / main.py timeout.  So we
        // keep kicking, keep the diagnostics (one task snapshot per
        // 10 minutes of idle), and never reset on idleness alone.
        if (g_hw_watchdog_enabled) WDOG_Refresh(WDOG1);
        if (now - last_warning_time > 600000u) {
            last_warning_time = now;
            char buf[64];
            snprintf(buf, sizeof(buf), "idle=%lu H=%lu R=%lu",
                min_idle / 1000, http_idle / 1000, repl_idle / 1000);
            crash_log_write("WDG_IDLE", buf);
            SERR_LOG(SERR_WDG_WARN, min_idle / 1000);
            crash_log_task_dump("WDG_IDLE");
        }
        consecutive_kicks = 0;
    }
}

// ===================== Recovery Mode (Anti-Brick) =====================

// Watchdog task for recovery mode: always kicks WDOG1.
// Recovery mode is minimal and stable — no risk of crashes.
static void RecoveryWatchdogTask(void* param) {
    (void)param;
    wdog_config_t wdog_config;
    WDOG_GetDefaultConfig(&wdog_config);
    wdog_config.timeoutValue  = (30 * 2) - 1; // 30-second timeout
    wdog_config.enableWdog    = true;
    wdog_config.workMode.enableWait  = false;  // WDW=0: keep WDOG1 counting in WFI/WAIT (SYS-C3)
    wdog_config.workMode.enableStop  = false;
    wdog_config.workMode.enableDebug = false;
    wdog_config.enableInterrupt      = false;
#if SENTAI_HW_WDOG
    WDOG_Init(WDOG1, &wdog_config);
    WDOG_Refresh(WDOG1);
    g_hw_watchdog_enabled = true;
#endif
    for (;;) {
        sentai_fault_set_uptime(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (g_hw_watchdog_enabled) WDOG_Refresh(WDOG1);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

// Start the hardware watchdog task at HIGH PRIORITY
// Priority should be just below ISRs (configMAX_PRIORITIES - 2)
// This ensures the task runs even if other tasks are starved
static void start_network_watchdog(void) {
    if (xTaskCreate(CombinedWatchdogTask, "hw_wdog", 2048, nullptr,
                    configMAX_PRIORITIES - 2, &s_wdog_task_handle) != pdPASS) {
        printf("FATAL: failed to create hw_wdog task; resetting\r\n");
        NVIC_SystemReset();
    }
}

}  // anonymous namespace

// Override _write to capture all printf output
// This replaces the version in libs/base/console_m7.cc
// One slice of console output: converts bare \n to \r\n into a stack
// buffer and forwards it.  `size` <= 256 so the patched copy (<= 512)
// always fits — the old single-buffer version silently TRUNCATED any
// chunk whose patched length exceeded 511 bytes (audit M11: "prints
// > ~1 KB lose data").
// NASA JPL stack hygiene: stream in 32-byte chunks using a tiny 64-byte stack buffer
// instead of allocating char stack_buf[512] on every task that calls printf()!
static void write_slice(const char* buffer, int size) {
    char small_buf[64];
    int offset = 0;
    while (offset < size) {
        int chunk = size - offset;
        if (chunk > 32) chunk = 32;
        const char* src = buffer + offset;
        const char* out = src;
        int out_len = chunk;

        bool needs_patch = false;
        for (int i = 0; i < chunk; ++i) {
            bool prev_cr = (offset + i > 0) && (buffer[offset + i - 1] == '\r');
            if (src[i] == '\n' && !prev_cr) {
                needs_patch = true;
                break;
            }
        }
        if (needs_patch) {
            int j = 0;
            for (int i = 0; i < chunk; ++i) {
                bool prev_cr = (offset + i > 0) && (buffer[offset + i - 1] == '\r');
                if (src[i] == '\n' && !prev_cr) {
                    small_buf[j++] = '\r';
                }
                small_buf[j++] = src[i];
            }
            out = small_buf;
            out_len = j;
        }

        sentai_fr_push_debug(out, out_len);
        if (g_sentai_frame_verbose) {
            coralmicro::ConsoleM7::GetSingleton()->Write(const_cast<char*>(out), out_len);
            boot_log_write(const_cast<char*>(out), out_len);
        }
        offset += chunk;
    }
}

extern "C" int _write(int handle, char* buffer, int size) {
    if ((handle != STDOUT_FILENO) && (handle != STDERR_FILENO)) {
        return -1;
    }
    // Fault / ISR context (HardFault handlers, stack-overflow and malloc
    // hooks, PendSV): the console path takes RTOS locks and allocates —
    // illegal there and the cause of nested faults that clobbered the
    // breadcrumb (audit M1).  Those paths already saved their breadcrumb
    // with sentai_fault_save(); drop the text.
    if (xPortIsInsideInterrupt()) return size;

    for (int off = 0; off < size; off += 256) {
        int n = size - off;
        if (n > 256) n = 256;
        write_slice(buffer + off, n);
    }
    return size;
}

// Fault-context append into the crash-text slot (2026-10-31 audit
// base-M1).  Called from sentai_fault.cc while the core is in a fault
// handler, PendSV (stack-overflow hook) or with the scheduler suspended
// (malloc-failed hook): no locks, no libc, no RTOS calls -- nothing else
// runs at that point and a reset follows.  Linear slot, 1008 bytes; an
// overflow sets `truncated` instead of wrapping so the head of the record
// (code / PC / LR / CFSR) always survives.
extern "C" void sentai_fault_text(const char* s, size_t len) {
    if (!s || len == 0) return;
    if (g_crash_text_persist.magic != kCrashTextMagic ||
        g_crash_text_persist.check != ~kCrashTextMagic ||
        g_crash_text_persist.len > kCrashTextSize) {
        g_crash_text_persist.magic = kCrashTextMagic;
        g_crash_text_persist.check = ~kCrashTextMagic;
        g_crash_text_persist.len   = 0;
        g_crash_text_persist.truncated = 0;
    }
    size_t pos = g_crash_text_persist.len;
    size_t space = kCrashTextSize - pos;
    if (len > space) { len = space; g_crash_text_persist.truncated = 1; }
    for (size_t i = 0; i < len; i++) g_crash_text_persist.text[pos + i] = s[i];
    g_crash_text_persist.len = pos + len;
}

// Export for micropython_task.c to call when REPL starts
extern "C" void sentai_boot_log_stop(void) {
    boot_log_stop();
}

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
    s_in_recovery_mode = true;
    // Unblock mp_repl immediately (fs_boot task is not spawned in recovery, SYS-C4).
    g_sentai_fs_boot_done = 1;

    // Minimal subsystem init — only what REPL needs
    sentai_health_init();
    // Latch sticky RECOVERY mode before any health updates (HLT-H1).
    sentai_health_set_recovery_mode();
    boot_log_init();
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
    xTaskCreate(RecoveryWatchdogTask, "rcv_wdog", 512, nullptr,
                configMAX_PRIORITIES - 2, nullptr);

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
  sentai_power_boot_snapshot();   // why are we up: rtc / motion / sound / power (EXP-s279)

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
  boot_log_init();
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
  boot_log_fs_init();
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
    xTaskCreate(RecoveryWatchdogTask, "stg_wdog", 512, nullptr,
                configMAX_PRIORITIES - 2, nullptr);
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
  start_network_watchdog();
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

// Camera liveness snapshot (watchdog observer, see CombinedWatchdogTask).
extern "C" void sentai_cam_stall_get(uint32_t* count, uint32_t* stalled) {
  if (count)   *count   = g_cam_stall_count;
  if (stalled) *stalled = g_cam_stalled ? 1u : 0u;
}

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
