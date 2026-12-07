// Boot log persistence, crash-text / crash-log rotation, _write console hook,
// verbose flag, and CombinedWatchdogTask / RecoveryWatchdogTask.
// Extracted from sentai_runtime.cc (WBS-s289).

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_soc_src.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_wdog.h"
#if (__CORTEX_M == 7)
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/cm7/fsl_cache.h"
#endif

#include "libs/base/console_m7.h"
#include "libs/base/fx_user_fs.h"
#include "libs/camera/camera_support.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"

#include "sentai_error.h"
#include "sentai_fault.h"
#include "sentai_fr.h"
#include "sentai_fr_task.h"
#include "sentai_runtime_internal.h"

extern "C" {
int sentai_storage_mode_active(void);
uint32_t sentai_ncm_tx_drops(void);   // libs/base/main_freertos_m7.cc
}

// =============================================================================
// Boot Logging System
// =============================================================================
// Captures ALL printf/driver output to /log/boot.log until REPL starts.
// On boot: /log/boot.log → /log/boot_old.log, then fresh boot.log created.
// Uses a RAM buffer that's flushed periodically and at REPL start.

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

// Internal hooks called from sentai_runtime.cc (app_main / enter_recovery_mode)
extern "C" void sentai_boot_log_init(void) {
    boot_log_init();
}

extern "C" void sentai_boot_log_fs_init(void) {
    boot_log_fs_init();
}

extern "C" void sentai_set_recovery_mode(int on) {
    s_in_recovery_mode = (on != 0);
}

extern "C" void sentai_start_network_watchdog(void) {
    start_network_watchdog();
}

extern "C" void sentai_start_recovery_watchdog(const char* task_name) {
    xTaskCreate(RecoveryWatchdogTask, task_name, 512, nullptr,
                configMAX_PRIORITIES - 2, nullptr);
}

// Camera liveness snapshot (watchdog observer, see CombinedWatchdogTask).
extern "C" void sentai_cam_stall_get(uint32_t* count, uint32_t* stalled) {
    if (count)   *count   = g_cam_stall_count;
    if (stalled) *stalled = g_cam_stalled ? 1u : 0u;
}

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
